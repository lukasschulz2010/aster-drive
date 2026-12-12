#include "tire.hpp"

namespace dyn {

// Pacejka's Magic Formula: F = D sin(C atan(Bx - E(Bx - atan Bx))).
static double magic(double x, double B, double C, double D, double E) {
  double bx = B * x;
  return D * std::sin(C * std::atan(bx - E * (bx - std::atan(bx))));
}
// The shape factor whose far-slip limit is `slide` times the peak: sin(C pi / 2) = slide.
static double shapeFor(double slide) { return 2 - (2 / PI) * std::asin(clampd(slide, 0.3, 1.0)); }

double rollResAt(double f0, double v) {
  double x = std::abs(v) / 44.7;
  return f0 * (1 + 0.81 * x * x * std::sqrt(x));
}

void bekker(const TireParams& t, const Grip& g, double fz, double& sink, double& resist) {
  sink = resist = 0;
  if (!g.soft || fz <= 0) return;
  const double b = t.width, d = 2 * t.radius, k = g.kc + b * g.kphi, n = g.n;
  // A rigid wheel: z = [3W / ((3 - n) (kc + b kphi) sqrt(D))]^(2 / (2n + 1)).
  double rigid = std::pow(3 * fz / ((3 - n) * k * std::sqrt(d)), 2 / (2 * n + 1));
  // A tyre soft enough to flatten carries its load at about inflation + carcass pressure
  // instead, and sinks until the soil pushes back that hard: z = (p / (kc / b + kphi))^(1/n).
  double flat = std::pow((t.pressure + 30) * 1000 / (g.kc / b + g.kphi), 1 / n);
  sink = std::min({rigid, flat, g.depth});
  resist = k * std::pow(sink, n + 1) / (n + 1);  // Rc = b (kc / b + kphi) z^(n+1) / (n + 1)
}

TireOut tireForces(const TireParams& t, const Grip& g, double fz, double kappa, double tanAlpha, double vx,
                   bool inRut) {
  TireOut o;
  if (fz <= 0) return o;
  const double dfz = (fz - t.fz0) / t.fz0;
  const double tread = 1 + t.offroad * g.looseBonus;
  double Dx, Dy, Bx, By, Cx, Cy, Ex = t.ex, Ey = t.ey;

  if (g.soft) {
    // Mohr-Coulomb: the soil under the patch shears at tau = c + sigma tan(phi), so the most
    // the ground can give is c A + W tan(phi). Janosi-Hanamoto: it gets there as
    // 1 - exp(-j / K) with shear displacement j = slip x contact length; a Magic Formula with
    // C = 1 and B = l / K has the same initial slope and the same limit, and no peak.
    bekker(t, g, fz, o.sink, o.resist);
    if (inRut) o.resist *= 0.5;  // the wheel ahead already compacted the rut
    double len = std::max(0.12, std::sqrt(2 * t.radius * o.sink));
    double fmax = (g.cohesion * t.width * len + fz * std::tan(g.phi)) * tread;
    Dx = Dy = fmax;
    Cx = Cy = 1, Ex = Ey = 0;
    Bx = By = len / g.shearK;
    o.kxN = o.kyN = fmax * len / g.shearK;
  } else {
    double mu = g.mu, stiff = g.stiff;
    // Hydroplaning (Horne, NASA TN D-2056): full lift-off near 6.36 sqrt(p[kPa]) km/h once the
    // water is deeper than the tread can clear. Before that, dynamic pressure 1/2 rho v^2
    // carries the share (v / vp)^2 of the load, and that share of the patch has no grip.
    if (g.waterMm > 0) {
      double vp = 1.767 * std::sqrt(t.pressure);  // m/s
      double deep = clampd((g.waterMm - 0.3 * t.tread) / 2.5, 0, 1);
      o.hydro = deep * clampd(sq(vx / vp), 0, 1);
      mu = mu * (1 - o.hydro) + 0.05 * o.hydro;
      stiff *= 1 - 0.9 * o.hydro;
    }
    Dx = mu * t.gripX * tread * fz * clampd(1 - t.loadSensX * dfz, 0.6, 1.25);
    Dy = mu * t.gripY * tread * fz * clampd(1 - t.loadSensY * dfz, 0.6, 1.25);
    o.kxN = t.kx * fz * stiff;
    o.kyN = t.pKy1 * t.fz0 * std::sin(2 * std::atan(fz / (t.pKy2 * t.fz0))) * stiff;
    Cx = shapeFor(std::sin(t.cx * PI / 2) * g.slide);
    Cy = shapeFor(std::sin(t.cy * PI / 2) * g.slide);
    Bx = o.kxN / (Cx * Dx);
    By = o.kyN / (Cy * Dy);
  }
  o.mu = Dx / fz;
  // Where each curve peaks: C atan(u - E (u - atan u)) = pi / 2 at u = B x slip.
  auto peakAt = [](double B, double C, double E) {
    if (C <= 1.001) return 3.04 / B;  // no peak: sin(atan(u)) = 0.95
    double t0 = std::tan(PI / (2 * C)), u = t0;
    for (int i = 0; i < 30; ++i) u = t0 + E * (u - std::atan(u));
    return u / B;
  };
  o.peakSlip = peakAt(Bx, Cx, Ex), o.peakSlipY = peakAt(By, Cy, Ey);

  // Combined slip: the force opposes the slip velocity, whose direction is (kappa, tanAlpha);
  // each pure-slip curve is read at the size of the whole slip vector.
  double s = std::hypot(kappa, tanAlpha);
  if (s < 1e-9) {
    o.fx = o.kxN * kappa, o.fy = o.kyN * tanAlpha;
  } else {
    o.fx = kappa / s * magic(s, Bx, Cx, Dx, Ex);
    o.fy = tanAlpha / s * magic(s, By, Cy, Dy, Ey);
  }
  // Rolling resistance grows with speed. The form is Gillespie's f = f0 + 3.24 fs (V / 100 mph)^2.5;
  // with fs = f0 / 4 that is f0 (1 + 0.81 (V / 44.7 m/s)^2.5): 1.8 x by 160 km/h.
  o.rollRes = rollResAt(g.rollRes, vx);
  return o;
}

}  // namespace dyn
