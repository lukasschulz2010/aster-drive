#include "route.hpp"

void Route::reset(const City* c, int lane) {
  city = c;
  lanes.assign(1, lane);
  start.assign(1, 0.0);
}

void Route::push(int lane) {
  double e = end();
  lanes.push_back(lane);
  start.push_back(e);
}

double Route::end() const { return start.back() + city->lanes[lanes.back()].length; }

int Route::indexAt(double s) const {
  auto it = std::upper_bound(start.begin(), start.end(), s);
  return std::max(0, int(it - start.begin()) - 1);
}

Sample Route::at(double s) const {
  int i = indexAt(s);
  return city->lanes[lanes[i]].at(float(s - start[i]));
}

double Route::project(Vec2 p, double guess, float& lateral) const {
  double best = std::max(0.0, guess);
  float bd = 1e30f;
  for (double s = std::max(0.0, guess - 8); s <= guess + 14; s += 0.25) {
    float d = dist2(at(s).p, p);
    if (d < bd) {
      bd = d;
      best = s;
    }
  }
  Sample q = at(best);
  double s = std::max(0.0, best + dot(p - q.p, dirOf(q.heading)));  // slide along the tangent
  q = at(s);
  lateral = cross(dirOf(q.heading), p - q.p);
  return s;
}

void Route::extendRandom(Rng& rng, double untilS) {
  while (end() < untilS) {
    const Lane& L = city->lanes[lanes.back()];
    push(L.next[rng.below((int)L.next.size())]);
  }
}
