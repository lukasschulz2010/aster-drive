#include "powertrain.hpp"

namespace dyn {

static const double RPM = 30 / PI;  // rad/s -> rpm

double engineTorqueAt(const EngineParams& e, double rpm) {
  const auto& t = e.torque;
  if (t.empty()) return 0;
  if (rpm <= t.front().first) return t.front().second * clampd(rpm / std::max(1.0, t.front().first), 0, 1);
  for (size_t i = 1; i < t.size(); ++i)
    if (rpm <= t[i].first) {
      double u = (rpm - t[i - 1].first) / (t[i].first - t[i - 1].first);
      return lerp(t[i - 1].second, t[i].second, u);
    }
  return std::max(0.0, t.back().second * (1 - (rpm - t.back().first) / 500));  // falls away past the table
}

double motorTorqueAt(const MotorParams& m, double w) { return std::min(m.torque, m.power / std::max(std::abs(w), 1.0)); }

// An automatic changes gear with both gears' clutches slipping, one letting go as the other
// takes up, so the ratio between engine side and wheels slides from the old gear's to the
// new one's (the shift's inertia phase). The first 0.1 s is the lock-up clutch opening.
// A jump instead would have the car's momentum spin the turbine up in one step: a kick
// through the driven wheels that real gearboxes are built to avoid.
double shiftRatio(const PowertrainParams& p, double from, double to, double shiftLeft) {
  double x = clampd((p.shiftTime - shiftLeft - 0.1) / std::max(p.shiftTime - 0.1, 0.05), 0, 1);
  return from + (to - from) * x * x * (3 - 2 * x);
}

// Torque converter with the lock-up clutch open: what the pump takes from the engine and
// what the turbine gives the gearbox. Kotwicki's quadratic fit (SAE 820393), scaled so a
// stalled turbine holds the engine at stallRpm on full throttle.
void converterTorques(const PowertrainParams& p, double pumpW, double turbineW, double& pump, double& turbine) {
  double ws = p.stallRpm / RPM, k = engineTorqueAt(p.engine, p.stallRpm) / (3.4325e-3 * ws * ws);
  double wp = std::max(pumpW, 1.0), wt = std::max(turbineW, 0.0);
  if (wt < 0.9 * wp) {
    pump = k * (3.4325e-3 * wp * wp + 2.2210e-3 * wp * wt - 4.6041e-3 * wt * wt);
    turbine = k * (5.7656e-3 * wp * wp + 0.3107e-3 * wp * wt - 5.4323e-3 * wt * wt);
  } else {
    pump = turbine = k * (-6.7644e-3 * wp * wp + 32.0084e-3 * wp * wt - 25.2441e-3 * wt * wt);
  }
}

double gearRatio(const PowertrainParams& p, const PowertrainState& s) {
  if (p.gearbox == Gearbox::Direct) return p.ratios[0] * p.finalDrive;
  double low = s.lowRange ? p.lowRange : 1.0;
  if (p.gearbox == Gearbox::Automatic && s.shiftLeft > 0 && s.shiftFrom > 0)
    return shiftRatio(p, s.shiftFrom, p.ratios[s.nextGear - 1], s.shiftLeft) * p.finalDrive * low;
  if (s.gear > 0) return p.ratios[std::min<size_t>(s.gear, p.ratios.size()) - 1] * p.finalDrive * low;
  if (s.gear < 0) return -p.reverse * p.finalDrive * low;
  return 0;
}

void startEngine(const PowertrainParams& p, PowertrainState& s) {
  s = PowertrainState{};
  s.engineW = p.electric ? 0 : p.engine.idle / RPM;
  s.coupling = p.gearbox == Gearbox::Direct ? Coupling::Locked : Coupling::Free;
}

static void driveWeights(const PowertrainParams& p, double w[4]) {
  double f = p.drive == Drive::FWD ? 1 : p.drive == Drive::RWD ? 0 : p.frontSplit;
  w[0] = w[1] = f / 2, w[2] = w[3] = (1 - f) / 2;
}

static void beginShift(const PowertrainParams& p, PowertrainState& s, int to) {
  s.nextGear = to, s.shiftLeft = p.shiftTime;
  s.shiftFrom = p.gearbox == Gearbox::Automatic && s.gear > 0 && to > 0 ? p.ratios[s.gear - 1] : 0;
}

// The lever: the driver's selector, then the automatic's (or the robot's) shift schedule.
static void selectGear(const PowertrainParams& p, PowertrainState& s, const DriveIn& in, double dt) {
  if (p.gearbox == Gearbox::Direct) {
    s.gear = in.selector;
    return;
  }
  s.lowRange = in.lowRange && p.lowRange > 1;
  if (s.shiftLeft > 0) {
    s.shiftLeft -= dt;
    if (s.shiftLeft <= p.shiftTime / 2) s.gear = s.nextGear;
    if (s.shiftLeft <= 0) s.shiftLeft = 0, s.sinceShift = 0;
    return;
  }
  s.sinceShift += dt;
  const int top = (int)p.ratios.size();
  if (in.selector == 0 && s.gear != 0) return beginShift(p, s, 0);
  if (in.selector < 0 && s.gear != -1 && in.speed < 1.5) return beginShift(p, s, -1);
  if (in.selector > 0 && s.gear < 1 && in.speed > -1.5) return beginShift(p, s, 1);
  if (s.gear < 1) return;
  if (!p.autoShift) {
    if (in.shift > 0 && s.gear < top) beginShift(p, s, s.gear + 1);
    if (in.shift < 0 && s.gear > 1) beginShift(p, s, s.gear - 1);
    return;
  }
  if (s.sinceShift < 0.5) return;
  // Decide on the speed the engine would turn with nothing slipping: not the clutch, not the
  // converter, not the tyres (spinning wheels are no reason to change up).
  double rpmIn = std::abs(in.groundW * gearRatio(p, s)) * RPM, thr = in.pedal;
  if (s.gear < top && rpmIn > lerp(p.upLo, p.upHi, std::pow(thr, 1.3))) return beginShift(p, s, s.gear + 1);
  if (s.gear > 1) {
    double below = rpmIn * p.ratios[s.gear - 2] / p.ratios[s.gear - 1];  // rpm one gear down
    if (rpmIn < lerp(p.downLo, p.downHi, thr) && below < p.upHi - 400) return beginShift(p, s, s.gear - 1);
    if (thr > 0.85 && below < p.upHi - 700) return beginShift(p, s, s.gear - 1);  // kickdown
  }
}

void stepPowertrain(const PowertrainParams& p, PowertrainState& s, const DriveIn& in, double dt, double torque[4]) {
  double w[4];
  driveWeights(p, w);
  double shaft = 0, sumW2 = 0, sumWB = 0;  // sum w_i omega_i, sum w_i^2 / I_i, sum w_i b_i / I_i
  for (int i = 0; i < 4; ++i) {
    s.weight[i] = w[i];
    shaft += w[i] * in.wheelW[i];
    sumW2 += w[i] * w[i] / in.inertia[i];
    sumWB += w[i] * in.load[i] / in.inertia[i];
  }
  selectGear(p, s, in, dt);
  const double G = gearRatio(p, s), eta = p.efficiency, win = G * shaft;
  s.ratio = G;
  const bool shifting = s.shiftLeft > 0;
  const double tau = p.electric ? p.motor.throttleTau : p.engine.throttleTau;
  s.throttle += (clampd(in.throttle, 0, 1) - s.throttle) * (1 - std::exp(-dt / tau));

  // ---- the torque the engine or motor makes
  double Te, Ie;
  if (p.electric) {
    const MotorParams& m = p.motor;
    Ie = m.inertia;
    double avail = motorTorqueAt(m, s.engineW);
    // Lifting off blends in regeneration; it fades out at walking pace (the motor can't
    // hold a car still by generating).
    double lift = clampd(1 - s.throttle / 0.1, 0, 1), fade = clampd((std::abs(in.speed) - 1.0) / 2.0, 0, 1);
    double regen = std::min(m.regenTorque, m.regenPower / std::max(std::abs(s.engineW), 1.0)) * lift * fade * (1 - in.dragEase);
    Te = s.gear * s.throttle * avail - sgn(s.engineW) * regen;
  } else {
    const EngineParams& e = p.engine;
    Ie = e.inertia;
    double rpm = s.engineW * RPM, idleW = e.idle / RPM;
    if (rpm > e.limiter) s.limiter = true;  // fuel cut, with hysteresis
    if (rpm < e.limiter - 150) s.limiter = false;
    // Idle governor: opens the throttle just enough to hold idle against whatever drags.
    double err = (idleW - s.engineW) / idleW;
    s.idleI = s.engineW < 1.4 * idleW ? clampd(s.idleI + 1.5 * err * dt, 0, 0.5) : std::max(0.0, s.idleI - dt);
    double pedal = s.throttle;
    if (p.gearbox == Gearbox::Manual && shifting) pedal = 0;  // lift for the shift
    if (p.gearbox == Gearbox::Automatic && shifting) pedal *= 0.4;
    double thr = std::max(pedal, clampd(0.03 + 3 * err + s.idleI, 0, 0.6));
    double wot = engineTorqueAt(e, rpm), fr = e.friction0 + e.friction1 * s.engineW;
    thr = std::max(thr, in.dragEase * fr / std::max(wot + fr, 1.0));  // drag-torque control: just enough fuel to stop braking
    // Rev-matching: as a downshift's ratio slides, the gearbox asks the engine for the torque
    // to keep up with the turbine, rather than have the wheels drag it up through the
    // converter. With the two turning together the converter passes next to nothing.
    if (p.gearbox == Gearbox::Automatic && shifting && s.shiftFrom > 0 && p.ratios[s.nextGear - 1] > s.shiftFrom &&
        win > s.engineW)
      thr = std::max(thr, clampd((Ie * (win - s.engineW) / 0.03 + fr) / std::max(wot + fr, 1.0), 0, 1));
    if (s.limiter || s.stalled) thr = 0;
    Te = thr * (wot + fr) - fr;  // full throttle gives the curve; closed gives engine braking
    if (s.engineW <= 0 && Te < 0) Te = 0;
  }
  s.engineTorque = Te;

  // ---- what holds the engine to the gearbox
  // Locked: engine speed = G x shaft, so its inertia rides on the wheels. With open
  // differentials wheel i gets w_i Td and I_i w_i' = w_i Td - b_i; the engine obeys
  // Ie we' = Te - Td / (eta G) with we' = G sum(w_i w_i'). Solving for Td:
  //   Td = eta G (Te + Ie G sum(w_i b_i / I_i)) / (1 + eta G^2 Ie sum(w_i^2 / I_i))
  auto lockedTorque = [&] { return eta * G * (Te + Ie * G * sumWB) / (1 + eta * G * G * Ie * sumW2); };
  double Td = 0, engineAcc = Te / Ie;

  if (p.gearbox == Gearbox::Direct) {
    s.coupling = Coupling::Locked;
    Td = lockedTorque();
  } else if (G == 0) {
    s.coupling = Coupling::Free, s.clutch = 0;
  } else {
    const EngineParams& e = p.engine;
    const double rpm = s.engineW * RPM, rpmIn = std::abs(win) * RPM, slip = s.engineW - win;
    // How hard the friction clutch (or lock-up clutch) should be gripping.
    double want;
    if (p.gearbox == Gearbox::Manual) {
      if (!p.autoClutch) {
        want = 1 - clampd(in.clutchPedal, 0, 1);
      } else if (shifting) {
        want = 0;
      } else {
        // The robot's left foot.
        const bool first = std::abs(s.gear) == 1, home = s.coupling == Coupling::Locked || std::abs(slip) < 30;
        if (in.pedal < 0.05) {
          want = rpmIn < e.idle + 100 ? 0 : 1;  // off the throttle: declutch rather than stall
        } else if (first && (home ? rpmIn < e.idle + 400 : slip > 0)) {
          // Pulling away (or bogging down in first): bite as the engine revs, higher up the
          // more pedal there is. The clutch then holds the engine there and passes on what
          // it makes. Ease off if the driven wheels spin up.
          want = clampd((rpm - (e.idle + 150 + 1800 * in.pedal)) / 700, 0, 1);
          want *= 1 - clampd((std::abs(shaft) - 1.15 * std::abs(in.groundW) - 2) / 6, 0, 1);
        } else {
          want = rpmIn < e.idle - 150 ? 0 : 1;
        }
        // Wheels locking under braking would drag the engine to a stop in a few hundredths
        // of a second: the robot's foot is quicker than that. And if the engine has died
        // anyway, the clutch stays out until the starter has it running.
        if (s.stalled || rpm < e.idle - 250) want = 0, s.clutch = std::min(s.clutch, 0.3);
      }
      double rate = want > s.clutch ? 1 / 0.25 : 1 / 0.08;
      s.clutch += clampd(want - s.clutch, -rate * dt, rate * dt);
    } else {
      bool lock = s.gear >= p.lockupGear && !shifting && s.sinceShift > 0.4 && rpmIn > e.idle + 500 &&
                  (s.clutch > 0 || win > 0.85 * s.engineW);
      double rate = lock ? 1 / 0.4 : 1 / 0.1;
      s.clutch += clampd((lock ? 1.0 : 0.0) - s.clutch, -rate * dt, rate * dt);
    }
    const double cap = p.clutchCapacity * s.clutch;

    // The torque converter (automatic only), fading out as the lock-up clutch takes over.
    // Kotwicki's quadratic fit (SAE 820393), scaled so a stalled turbine holds the engine at
    // stallRpm on full throttle.
    double Tp = 0, Tt = 0;
    if (p.gearbox == Gearbox::Automatic) {
      converterTorques(p, s.engineW, win, Tp, Tt);
      Tp *= 1 - s.clutch, Tt *= 1 - s.clutch;
    }

    if (cap <= 0) {
      s.coupling = p.gearbox == Gearbox::Automatic ? Coupling::Converter : Coupling::Free;
      Td = eta * G * Tt;
      engineAcc = (Te - Tp) / Ie;
    } else {
      // Karnopp stick-slip: locked while the clutch can carry what locking needs.
      double TdLock = lockedTorque(), TcLock = TdLock / (eta * G);
      if (s.coupling == Coupling::Locked && std::abs(TcLock) <= cap) {
        Td = TdLock;
      } else {
        double dir = std::abs(slip) > 0.5 ? sgn(slip) : sgn(TcLock);
        double Tc = cap * dir;
        Td = eta * G * (Tc + Tt);
        engineAcc = (Te - Tc - Tp) / Ie;
        double shaftAcc = 0;
        for (int i = 0; i < 4; ++i) shaftAcc += w[i] * (w[i] * Td - in.load[i]) / in.inertia[i];
        double next = slip + (engineAcc - G * shaftAcc) * dt;
        bool meets = slip * next <= 0 || std::abs(slip) < 1;
        s.coupling = meets && std::abs(TcLock) <= cap ? Coupling::Locked : Coupling::Slipping;
        if (s.coupling == Coupling::Locked) Td = TdLock;
      }
    }
  }

  if (s.coupling != Coupling::Locked) s.engineW = std::max(0.0, s.engineW + engineAcc * dt);
  if (!p.electric) {
    // A petrol engine dragged below ~350 rpm with the clutch home stalls; with the drive
    // free again the starter brings it back.
    if (p.gearbox == Gearbox::Manual && s.coupling != Coupling::Free && s.engineW * RPM < 350) s.stalled = true;
    if (s.stalled && s.coupling == Coupling::Free && (s.stallFor += dt) > 0.8)
      s.stalled = false, s.stallFor = 0, s.engineW = p.engine.idle / RPM;
  }
  s.driveTorque = Td;
  for (int i = 0; i < 4; ++i) torque[i] = w[i] * Td;
}

// Bring two shafts' speeds together with at most `cap` N m of friction between them
// (cap < 0: rigidly). Implicit in the speed difference, so it can't chatter.
static void couple(double& wa, double& wb, double Ia, double Ib, double cap, double dt) {
  double red = Ia * Ib / (Ia + Ib), J = (wa - wb) * red;  // impulse that would equalise them
  if (cap >= 0) J = clampd(J, -cap * dt, cap * dt);
  wa -= J / Ia, wb += J / Ib;
}

void applyDiffs(const PowertrainParams& p, const PowertrainState& s, double wheelW[4], const double inertia[4],
                double dt) {
  auto axle = [&](int l, int r, Diff d) {
    if (d == Diff::Open) return;
    double share = std::abs((s.weight[l] + s.weight[r]) * s.driveTorque);
    couple(wheelW[l], wheelW[r], inertia[l], inertia[r], d == Diff::Locked ? -1 : p.lsdPreload + p.lsdBias * share, dt);
  };
  axle(0, 1, p.frontDiff);
  axle(2, 3, p.rearDiff);
  if (p.drive == Drive::AWD && p.centreDiff != Diff::Open) {
    double If = inertia[0] + inertia[1], Ir = inertia[2] + inertia[3];
    double wf = (wheelW[0] + wheelW[1]) / 2, wr = (wheelW[2] + wheelW[3]) / 2, f0 = wf, r0 = wr;
    couple(wf, wr, If, Ir, p.centreDiff == Diff::Locked ? -1 : p.lsdPreload + p.lsdBias * std::abs(s.driveTorque), dt);
    wheelW[0] += wf - f0, wheelW[1] += wf - f0, wheelW[2] += wr - r0, wheelW[3] += wr - r0;
  }
}

void syncPowertrain(const PowertrainParams& p, PowertrainState& s, const double wheelW[4]) {
  if (s.coupling != Coupling::Locked) return;
  double shaft = 0;
  for (int i = 0; i < 4; ++i) shaft += s.weight[i] * wheelW[i];
  s.engineW = s.ratio * shaft;
  if (!p.electric) s.engineW = std::max(0.0, s.engineW);
}

}  // namespace dyn
