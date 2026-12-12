#pragma once
#include "studio.hpp"
#include <cstdlib>
#include <string_view>

namespace studio {
inline bool requested() {
  const char* value=std::getenv("FSD_STUDIO");
  return value && std::string_view(value)=="1";
}
struct Display {
  Frame frame;
  Texture2D texture{};
  double last=-1;
  float azimuth=.29f, distance=8.2f;
  void input();
  void draw(const CourseWorld& world,const CourseScene& scene,Camera3D cam,
            const Wheels& wheels, int view);
  void unload();
};
void compact(const char* driver,const char* view,const char* weather,float speed,
             float progress,int events,int rate,bool paused,const Telemetry* t,bool cockpit);
}
