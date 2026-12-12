#include "vehicle.hpp"

namespace dyn {

Vehicle::Vehicle(const VehicleParams& params, Fidelity f) : p(params), fid(f) {
  derive();
  Plane flat;
  reset(0, 0, 0, flat);
}

// Split the car into sprung body and four unsprung wheels, and find where everything sits at rest.
void Vehicle::derive() {
  const double g = 9.80665, L = p.wheelbase;
  const double mu = 2 * p.unsprung[0] + 2 * p.unsprung[1];
  sprungMass = p.mass - mu;
  // Whole-car centre of mass: a behind the front axle, cgHeight up. Take the wheels out
  // (they sit on the axle lines at hub height) to find the body's own.
  double a = (1 - p.frontWeight) * L;
  double as = (p.mass * a - 2 * p.unsprung[1] * L) / sprungMass;
  double hubs = 2 * p.unsprung[0] * p.tire[0].radius + 2 * p.unsprung[1] * p.tire[1].radius;
  sprungHeight = (p.mass * p.cgHeight - hubs) / sprungMass;
  for (int i = 0; i < 4; ++i) {
    int ax = axleOf(i);
    staticSpring[i] = sprungMass * g * (ax == 0 ? L - as : as) / L / 2;
    staticLoad[i] = staticSpring[i] + p.unsprung[ax] * g;
    double hub = p.tire[ax].radius - staticLoad[i] / p.tire[ax].rate;  // the tyre squashes a little
    mount[i] = {ax == 0 ? as : as - L, (i % 2 == 0 ? 0.5 : -0.5) * p.track[ax], hub - sprungHeight};
  }
}

void Vehicle::reset(double x, double y, double yaw, const Terrain& ground, double speed) {
  s = VehicleState{};
  Ground g = ground.at(x, y);
  // Face `yaw`, then lean so the body's up is the ground's normal.
  Quat qy = axisAngle({0, 0, 1}, yaw);
  Vec3 up{0, 0, 1}, axis = cross(up, g.n);
  double tilt = std::asin(clampd(norm(axis), 0, 1));
  s.q = tilt > 1e-9 ? normalized(axisAngle(axis, tilt) * qy) : qy;
  s.pos = Vec3{x, y, g.h} + g.n * sprungHeight;
  s.vel = rot(s.q, {speed, 0, 0});
  startEngine(p.powertrain, s.pt);
  for (int i = 0; i < 4; ++i) s.wheel[i].spin = speed / radius(i), s.wheel[i].normal = g.n;
  double w[4] = {s.wheel[0].spin, s.wheel[1].spin, s.wheel[2].spin, s.wheel[3].spin};
  if (speed > 0.5 && p.powertrain.gearbox != Gearbox::Direct) {
    // Already rolling: pick the gear an automatic would be in at this speed.
    PowertrainState& pt = s.pt;
    for (pt.gear = 1; pt.gear < (int)p.powertrain.ratios.size(); ++pt.gear)
      if (w[2] * gearRatio(p.powertrain, pt) * 30 / PI < 0.55 * p.powertrain.upHi) break;
    pt.nextGear = pt.gear, pt.clutch = 1, pt.coupling = Coupling::Locked;
    pt.ratio = gearRatio(p.powertrain, pt);
    pt.engineW = pt.ratio * w[2];
  } else if (p.powertrain.gearbox == Gearbox::Direct) {
    s.pt.gear = 1, s.pt.ratio = gearRatio(p.powertrain, s.pt);
    s.pt.engineW = s.pt.ratio * w[2];
  }
  toYawPitchRoll(s.q, s.yaw, s.pitch, s.roll);
  s.pitch = -s.pitch, s.speed = speed;
}

void Vehicle::advance(const Controls& u, const Terrain& ground, const Environment& env, double seconds) {
  int n = std::max(1, (int)std::lround(seconds / fid.dt));
  for (int i = 0; i < n; ++i) step(u, ground, env);
}

void Vehicle::step(const Controls& u, const Terrain& ground, const Environment& env) {
  const double dt = fid.dt;
  const Vec3 ez{0, 0, 1};
  const Vec3 gW{0, 0, -env.gravity}, gB = rotInv(s.q, gW);
  const Vec3 wW = rot(s.q, s.omega);

  // ---- pedals and steering wheel reach the car through actuators
  double steerAsk = clampd(u.steer, -1, 1) * p.maxSteer;
  s.steer += clampd(steerAsk - s.steer, -p.steerRate * dt, p.steerRate * dt);
  s.brake += (clampd(u.brake, 0, 1) - s.brake) * (1 - std::exp(-dt / p.brakeTau));

  // ---- each wheel: where it is, what it stands on, what the tyre makes of it
  Vec3 rho[4], tireB[4], patchB[4], alongB[4];  // wheel centre, tyre force, contact point, rolling direction: body frame
  double loadTorque[4], frictionTorque[4], wheelI[4], wheelW[4], spinGain[4];
  const double tanS = std::tan(s.steer);
  for (int i = 0; i < 4; ++i) {
    WheelState& w = s.wheel[i];
    const int ax = axleOf(i);
    const TireParams& t = p.tire[ax];
    rho[i] = mount[i] + ez * w.travel;
    Vec3 c = s.pos + rot(s.q, rho[i]);
    Vec3 vc = s.vel + rot(s.q, cross(s.omega, rho[i]) + ez * w.travelRate);
    w.centre = c;

    // Ackermann: the inner wheel turns tighter, so both roll about the same centre.
    w.steer = 0;
    if (ax == 0) {
      double half = (i == FL ? 0.5 : -0.5) * p.track[0] * p.ackermann;
      w.steer = std::atan(p.wheelbase * tanS / (p.wheelbase - half * tanS));
    }
    Vec3 fw = rot(s.q, {std::cos(w.steer), std::sin(w.steer), 0});
    Vec3 axle = rot(s.q, {-std::sin(w.steer), std::cos(w.steer), 0});

    // Contact. The wheel is a thin disc. The part of its rim that reaches deepest into the
    // ground lies along the ground's normal, taken within the wheel's own plane (the normal is
    // the one found last step). A few rim points either side are checked as well, so a kerb
    // or a rock is felt before the axle is over it. Depth is measured square to the ground:
    // (h - z) n_z is how far a point is below the ground's tangent plane.
    Vec3 down = axle * dot(w.normal, axle) - w.normal;
    down = norm(down) > 1e-6 ? unit(down) : rot(s.q, {0, 0, -1});
    Vec3 ahead = cross(down, axle);
    Ground gr;
    Vec3 rim;
    double deepest = -1e9;
    const int ns = fid.contactSamples;
    for (int k = 0; k < ns; ++k) {
      double sn = ns == 1 ? 0 : (2.0 * k / (ns - 1) - 1) * 0.6, cs = std::sqrt(1 - sn * sn);
      Vec3 r = c + (down * cs + ahead * sn) * t.radius;
      Ground gk = ground.at(r.x, r.y);
      double pen = (gk.h - r.z) * gk.n.z;
      if (pen > deepest) deepest = pen, gr = gk, rim = r;
    }
    w.normal = gr.n;
    Grip grip = gripOf(gr.surface, gr.water, env);
    w.surface = gr.surface;
    // Soft ground gives way under the wheel: it rides lower by the sinkage its load earns.
    double squash = deepest - w.sink;                // tyre deflection along the normal
    double closing = -dot(vc, gr.n);                 // how fast it is being squashed
    double fz = squash > 0 ? std::max(0.0, t.rate * squash + t.damp * closing) : 0;
    w.contact = fz > 0, w.load = fz;

    Vec3 tx = unit(fw - gr.n * dot(fw, gr.n)), ty = cross(gr.n, tx);
    Vec3 patch = rim + gr.n * std::max(0.0, squash);
    w.patch = patch;
    Vec3 vp = vc + cross(wW, patch - c);
    double vx = dot(vp, tx), vy = dot(vp, ty);
    double rEff = t.radius - std::max(0.0, squash) / 3, rLoaded = t.radius - std::max(0.0, squash);
    double vsx = w.spin * rEff - vx, vsy = -vy;      // slip velocities
    w.vx = vx, w.slipSpeed = fz > 0 ? vsx : w.spin * t.radius - dot(s.vel, fw);
    w.slipRatio = vsx / std::max(std::abs(vx), 0.5);
    w.slipAngle = std::atan2(vsy, std::max(std::abs(vx), 0.5));

    Vec3 force;
    TireOut o;
    double dampX = 0;
    if (fz > 0) {
      // Relaxation: a tyre needs to roll about a relaxation length to build its force.
      // d(kappa)/dt = (vsx - |vx| kappa) / sigma. At a standstill this is a spring wound up
      // by slip distance, which is what holds a parked car on a hill.
      auto relax = [&](double& slip, double vs, double sigma, double limit) {
        double a = std::abs(vx) * dt / sigma;
        if (a > 1e-6) {
          double steady = vs / std::abs(vx);
          slip = steady + (slip - steady) * std::exp(-a);
        } else {
          slip += vs * dt / sigma;
        }
        slip = clampd(slip, -limit, limit);
      };
      // The relaxed slip stands for carcass deflection, and a carcass can only wind up as far
      // as friction holds it (about 2 D / K). At speed the state must also be able to follow
      // a locked or spinning wheel out to large slip, so the limit opens up with speed.
      double open = clampd(std::abs(vx), 0, 1);
      double holdX = w.kxN > 0 ? 2 * w.mu * fz / w.kxN : 0.1, holdY = w.kyN > 0 ? 2 * w.mu * fz / w.kyN : 0.1;
      relax(w.kappa, vsx, t.relaxX, lerp(holdX, 3, open));
      relax(w.tanAlpha, vsy, t.relaxY, lerp(holdY, 6, open));
      o = tireForces(t, grip, fz, w.kappa, w.tanAlpha, vx, ax == 1 && std::abs(s.steer) < 0.1);
      // Low-speed damping (the idea is Pacejka 2012, sec. 8.6): below 2.5 m/s add slip in
      // proportion to slip velocity, or the car rings on its wound-up tyres like a mass on
      // an undamped spring. The rate is 0.7 of critical for a quarter of the car on this
      // tyre's stiffness K / sigma.
      double fade = std::abs(vx) < 2.5 ? 0.5 * (1 + std::cos(PI * std::abs(vx) / 2.5)) : 0;
      if (fade > 0) {
        double cx = fade * 1.4 * std::sqrt(o.kxN / t.relaxX * p.mass / 4);
        double cy = fade * 1.4 * std::sqrt(o.kyN / t.relaxY * p.mass / 4);
        TireOut d = tireForces(t, grip, fz, w.kappa + cx * vsx / std::max(o.kxN, 1.0),
                               w.tanAlpha + cy * vsy / std::max(o.kyN, 1.0), vx, false);
        // What that added, per m/s of slip: all of cx on a gripping tyre, next to nothing on
        // one already sliding at its limit.
        dampX = std::abs(vsx) > 1e-4 ? clampd((d.fx - o.fx) / vsx, 0, cx) : cx;
        o.fx = d.fx, o.fy = d.fy;
      }
      // Soil compaction and water drag push straight back on the contact patch.
      double drag = o.resist;
      if (gr.water > 0) drag += 0.5 * 1000 * 1.0 * t.width * std::min(gr.water, 2 * t.radius) * vx * vx;
      double along = o.fx - drag * std::tanh(vx / 0.3);
      force = gr.n * fz + tx * along + ty * o.fy;
      // Sinkage follows the load, but soil takes a moment to give way.
      double target = o.sink;
      w.sink += (target - w.sink) * (1 - std::exp(-dt / 0.05));
    } else {
      w.kappa *= std::exp(-dt / 0.02), w.tanAlpha *= std::exp(-dt / 0.02);
      w.sink *= std::exp(-dt / 0.05);
    }
    w.fx = o.fx, w.fy = o.fy, w.hydro = o.hydro;
    if (fz > 0) w.mu = o.mu, w.kxN = o.kxN, w.kyN = o.kyN, w.peakSlip = o.peakSlip, w.peakSlipY = o.peakSlipY;
    tireB[i] = rotInv(s.q, force);
    patchB[i] = rotInv(s.q, patch - s.pos);
    alongB[i] = rotInv(s.q, tx);

    // ABS: let go of a wheel that is locking, squeeze again once it rolls. It works each
    // wheel around the slip where its tyre grips hardest (0.12 on dry asphalt, 0.07 on
    // packed snow, 0.03 on ice). A real controller has to estimate that from wheel speeds;
    // this one is told.
    double grounded = std::abs(vx) > 1 && fz > 0 ? w.slipRatio : 0;  // below walking pace ABS lets go
    if (p.abs && grounded < -1.33 * w.peakSlip) w.absCut = std::max(0.02, w.absCut - 25 * dt);
    else if (!p.abs || grounded > -0.75 * w.peakSlip) w.absCut = std::min(1.0, w.absCut + 6 * dt);
    double brake = p.brakeTorque[ax] * s.brake * w.absCut;
    if (ax == 1) brake += p.handbrakeTorque * clampd(u.handbrake, 0, 1);
    w.brakeTorque = brake;
    // That damping force depends on the wheel's own speed, and a wheel is light: it is
    // taken implicitly, F(w + dw) = F(w) + c r dw. To the wheel that is extra inertia
    // dt c r^2; the body gets the same c r dw once the wheel has moved (below).
    spinGain[i] = dampX * rEff;
    wheelI[i] = p.wheelInertia[ax] + dt * spinGain[i] * rLoaded, wheelW[i] = w.spin;
    frictionTorque[i] = brake + o.rollRes * fz * rLoaded;  // both only ever oppose rotation
    loadTorque[i] = o.fx * rLoaded;                        // the road's reaction on the wheel

    // Traction control's brake: a driven wheel is allowed the slip where its tyre grips
    // hardest (plus 0.03 m/s at a crawl), less when it is also cornering. Beyond that its own brake pulls it back, stiffly,
    // with up to twice the torque a full pedal gives (the pump's pressure, not the driver's
    // foot, is the limit). Across an open differential that also sends torque
    // to the wheel that still has grip. As with the ABS, the controller is told the peak.
    // The pull is taken implicitly (extra inertia dt k r), so it holds the wheel at the
    // limit instead of chattering about it.
    w.tcsBrake = w.tcsSlip = 0;
    const double dir = sgn(s.pt.driveTorque);
    if (p.tcs && s.pt.weight[i] > 0 && dir * w.spin > 0) {
      // A tyre that is cornering has less to give, and spending it on thrust lets the car
      // slide. So the allowance shrinks with the slip angle: all of it in a straight line,
      // a fifth once the tyre is at 0.4 of the slip angle where its side grip peaks.
      double room = std::sqrt(std::max(0.04, 1 - sq(2.5 * w.tanAlpha / w.peakSlipY)));
      double allowed = w.peakSlip * room * std::max(std::abs(w.vx), 0.5) + 0.03, over = dir * w.slipSpeed - allowed;
      w.tcsSlip = dir * w.slipSpeed / allowed;
      if (over > 0) {
        const double k = 40000;  // N m per m/s of tread speed over the limit
        const double cap = 2 * p.brakeTorque[ax];
        if (k * over < cap) wheelI[i] += dt * k * rEff;
        w.tcsBrake = std::min(k * over, cap);
        loadTorque[i] += dir * w.tcsBrake;
      }
    }
  }

  // ---- engine, gearbox, differentials, wheel spin
  // Traction control's engine side. The brakes (above) hold each wheel at its limit within
  // a step; the engine follows more slowly. While every driven wheel is at its limit and the
  // brakes are burning off more than 5% of the drive torque, the throttle is cut, faster
  // the more they burn; it comes back once every wheel is below three quarters of its
  // limit. One wheel spinning on ice is left to its brake alone: the other can use the torque.
  double least = 1e9, most = 0, burnt = 0;
  for (int i = 0; i < 4; ++i) {
    if (!p.tcs || s.pt.weight[i] <= 0) continue;
    least = std::min(least, s.wheel[i].tcsSlip), most = std::max(most, s.wheel[i].tcsSlip);
    burnt += s.wheel[i].tcsBrake;
  }
  if (!p.tcs || u.throttle < 0.02) s.tcsCut = 1;
  else if (least < 1e8 && least > 0.9)
    s.tcsCut = std::max(0.0, s.tcsCut - clampd(4 * (burnt / std::max(std::abs(s.pt.driveTorque), 200.0) - 0.05), 0, 6) * dt);
  else if (most < 0.75) s.tcsCut = std::min(1.0, s.tcsCut + (most < 0.4 ? 4.0 : 1.5) * dt);

  // Drag-torque control, the other half of ABS: engine braking or regeneration that drags a
  // driven wheel past the slip where its tyre grips hardest is eased off, quickly, and let
  // back slowly. Without it, lifting off on ice locks the driven axle.
  {
    bool dragged = false;
    for (int i = 0; i < 4; ++i) {
      const WheelState& w = s.wheel[i];
      if (s.pt.weight[i] > 0 && w.load > 0 && w.vx > 1 && w.slipRatio < -1.33 * w.peakSlip) dragged = true;
    }
    s.dragEase = !p.abs ? 0 : dragged ? std::min(1.0, s.dragEase + 20 * dt) : std::max(0.0, s.dragEase - 1.5 * dt);
  }
  DriveIn in;
  in.dragEase = s.dragEase;
  for (int i = 0; i < 4; ++i) {
    in.wheelW[i] = wheelW[i], in.inertia[i] = wheelI[i];
    in.load[i] = loadTorque[i] + frictionTorque[i] * std::tanh(wheelW[i] / 0.5);
  }
  in.pedal = clampd(u.throttle, 0, 1);
  in.throttle = in.pedal * (p.tcs ? s.tcsCut : 1);
  in.clutchPedal = u.clutch, in.selector = u.selector, in.shift = u.shift, in.lowRange = u.lowRange;
  in.speed = dot(s.vel, forward());
  in.groundW = in.speed / radius(p.powertrain.drive == Drive::FWD ? FL : RL);
  double drive[4];
  stepPowertrain(p.powertrain, s.pt, in, dt, drive);
  for (int i = 0; i < 4; ++i) {
    // Drive and road torque first; then friction (brake, rolling resistance) takes speed off
    // but never reverses the wheel within a step, so a held wheel stays exactly still.
    double free = wheelW[i] + (drive[i] - loadTorque[i]) / wheelI[i] * dt;
    double most = frictionTorque[i] / wheelI[i] * dt;
    wheelW[i] = std::abs(free) <= most ? 0 : free - sgn(free) * most;
    s.wheel[i].driveTorque = drive[i];
  }
  applyDiffs(p.powertrain, s.pt, wheelW, wheelI, dt);
  syncPowertrain(p.powertrain, s.pt, wheelW);
  for (int i = 0; i < 4; ++i) {
    double more = spinGain[i] * (wheelW[i] - s.wheel[i].spin);  // N: the implicit part of the tyre's push
    tireB[i] += alongB[i] * more, s.wheel[i].fx += more;
    s.wheel[i].spin = wheelW[i];
  }

  // ---- suspension: F = F_static + k x + c v, anti-roll bars, bump and rebound stops
  double fs[4];
  s.hardestHit = 0;
  for (int i = 0; i < 4; ++i) {
    const WheelState& w = s.wheel[i];
    const int ax = axleOf(i), other = i ^ 1;
    double f = std::max(0.0, staticSpring[i] + p.spring[ax] * w.travel);
    f += (w.travelRate > 0 ? p.bump[ax] : p.rebound[ax]) * w.travelRate;
    f += p.antiRoll[ax] * (w.travel - s.wheel[other].travel);
    double over = w.travel - p.travelBump[ax], under = w.travel + p.travelDroop[ax];
    if (over > 0) {
      double hit = p.stopRate * over + (w.travelRate > 0 ? 2 * p.bump[ax] * w.travelRate : 0);
      f += hit, s.hardestHit = std::max(s.hardestHit, hit);
    }
    if (under < 0) f += p.stopRate * under + (w.travelRate < 0 ? 2 * p.rebound[ax] * w.travelRate : 0);
    fs[i] = f;
  }

  // ---- the body: forces and torques in its own frame
  Vec3 F = gB * sprungMass, T = -1.0 * cross(s.omega, {p.inertia.x * s.omega.x, p.inertia.y * s.omega.y, p.inertia.z * s.omega.z});
  // Air: drag along the body, side force and yaw moment from any crosswind, lift.
  {
    Vec3 air = rotInv(s.q, s.vel - env.wind);
    double q = 0.5 * env.airDensity * norm(air);
    Vec3 fa{-q * p.dragArea * air.x, -q * p.sideArea * air.y, -0.5 * env.airDensity * p.liftArea * air.x * air.x};
    F += fa;
    T += cross({p.pressureAhead, 0, 0}, fa);
  }
  // The shell: corners and belly push back if they reach the ground (a rollover, a crest).
  // Looked at every step while anything touches or the car is well tipped, otherwise every
  // eighth (twelve ground look-ups are a third of a step's cost, and nearly always find nothing).
  const bool look = s.bodyContact || rot(s.q, ez).z < 0.85 || --s.shellWait <= 0;
  if (look) s.shellWait = 8;
  s.bodyContact = false;
  for (int k = 0; look && k < 12; ++k) {
    Vec3 b = k < 8 ? Vec3{(k & 1 ? 1 : -1) * p.halfLength, (k & 2 ? 1 : -1) * p.halfWidth,
                          (k & 4 ? p.roofHeight : p.clearance) - sprungHeight}
                   : Vec3{(k - 9.5) * p.wheelbase / 3, 0, p.clearance - sprungHeight};
    Vec3 pw = s.pos + rot(s.q, b);
    Ground gr = ground.at(pw.x, pw.y);
    double pen = (gr.h - pw.z) * gr.n.z;
    if (pen <= 0) continue;
    s.bodyContact = true;
    Vec3 v = s.vel + rot(s.q, cross(s.omega, b));
    double vn = dot(v, gr.n), fn = std::max(0.0, 3e5 * pen - 2e4 * vn);
    Vec3 slide = v - gr.n * vn;
    Vec3 f = gr.n * fn - slide * (0.5 * fn / std::max(norm(slide), 0.5));
    Vec3 fb = rotInv(s.q, f);
    F += fb, T += cross(b, fb);
  }

  // The wheels can only move along the body's z, so across it they are part of the body:
  // their mass adds to its inertia in x and y (and about every axis), but not in z.
  double A[36] = {0}, rhs[6];
  A[0] = A[7] = A[14] = sprungMass;
  A[21] = p.inertia.x, A[28] = p.inertia.y, A[35] = p.inertia.z;
  for (int i = 0; i < 4; ++i) {
    const WheelState& w = s.wheel[i];
    const double m = p.unsprung[axleOf(i)];
    F += ez * fs[i];
    T += cross(rho[i], ez * fs[i]);
    // Tyre force and wheel weight, less their z parts (those act on the wheel's own travel).
    F += Vec3{tireB[i].x, tireB[i].y, 0} + Vec3{m * gB.x, m * gB.y, 0};
    T += cross(patchB[i], {tireB[i].x, tireB[i].y, 0}) + cross(rho[i], {m * gB.x, m * gB.y, 0});
    Vec3 bias = cross(s.omega, cross(s.omega, rho[i])) + 2.0 * cross(s.omega, ez * w.travelRate);
    Vec3 bp{m * bias.x, m * bias.y, 0};
    F -= bp, T -= cross(rho[i], bp);
    Mat3 S = skew(rho[i]), P;
    P.m[0][0] = P.m[1][1] = 1;
    Mat3 PS = P * S, SPS = S * PS;
    A[0] += m, A[7] += m;
    for (int r = 0; r < 3; ++r)
      for (int c = 0; c < 3; ++c) {
        A[r * 6 + 3 + c] -= m * PS.m[r][c];        // force from angular acceleration
        A[(3 + c) * 6 + r] -= m * PS.m[r][c];      // its transpose
        A[(3 + r) * 6 + 3 + c] -= m * SPS.m[r][c];
      }
  }
  rhs[0] = F.x, rhs[1] = F.y, rhs[2] = F.z, rhs[3] = T.x, rhs[4] = T.y, rhs[5] = T.z;
  if (!solve(A, rhs, 6)) return;
  Vec3 acc{rhs[0], rhs[1], rhs[2]}, alpha{rhs[3], rhs[4], rhs[5]};

  // ---- each wheel's travel: tyre pushes up, spring pushes down, the body moves underneath
  for (int i = 0; i < 4; ++i) {
    WheelState& w = s.wheel[i];
    const int ax = axleOf(i);
    const double m = p.unsprung[ax];
    double carried = acc.z + cross(alpha, rho[i]).z + cross(s.omega, cross(s.omega, rho[i])).z;
    double a = (tireB[i].z - fs[i]) / m + gB.z - carried;
    w.travelRate += a * dt;
    w.travel += w.travelRate * dt;
    double lo = -p.travelDroop[ax] - 0.05, hi = p.travelBump[ax] + 0.05;  // metal to metal
    if (w.travel < lo) w.travel = lo, w.travelRate = std::max(0.0, w.travelRate);
    if (w.travel > hi) w.travel = hi, w.travelRate = std::min(0.0, w.travelRate);
  }

  // ---- move the body (velocities first, then positions: semi-implicit Euler)
  s.vel += rot(s.q, acc) * dt;
  s.omega += alpha * dt;
  s.pos += s.vel * dt;
  s.q = integrate(s.q, s.omega, dt);
  s.time += dt;

  s.accel = acc;
  toYawPitchRoll(s.q, s.yaw, s.pitch, s.roll);
  s.pitch = -s.pitch;
  Vec3 vb = rotInv(s.q, s.vel);
  s.speed = vb.x;
  s.sideslip = std::abs(vb.x) > 0.5 ? std::atan2(vb.y, std::abs(vb.x)) : 0;
  s.rolledOver = rot(s.q, ez).z < 0.5;
}

}  // namespace dyn
