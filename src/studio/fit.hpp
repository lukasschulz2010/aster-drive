#pragma once
namespace studio {
struct Fit {
  float rest=.55f;
  float radii[2]={.33f,.33f};
};
Fit fit(const char* name);
}
