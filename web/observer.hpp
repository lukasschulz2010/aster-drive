#pragma once
// Inspection and closed-loop inference share one camera path. The two virtual windscreen sensors are independent
// of the selected spectator view. No steering assignment or simulation step here.
#include "dataset.hpp"
#include "net.hpp"
#include "studio.hpp"
#include "world.hpp"
#include <emscripten/emscripten.h>
#include <algorithm>
#include <cmath>

struct Observer {
  Net<float> net;
  studio::Frame sensor;
  Record input{};
  bool loaded = false;
  float summary[10]{};

  void capture(const CourseWorld& world, const CourseScene& scene, const studio::Wheels& wheels,const World* town=nullptr) {
    // Same lens geometry, 4x sampling and wide-over-narrow packing as the native
    // driver. Road shading comes from the browser renderer, not OpenGL.
    constexpr int w=cam::W, h=cam::H, ss=cam::SS;
    static_assert(w==Net<float>::IMG && h*2==Net<float>::IMG);
    for (int k=0;k<2;++k) {
      Camera3D camera=courseCamera(world,k?cam::NARROW_FOVY:cam::WIDE_FOVY);
      sensor.render(w*ss,h*ss,world,scene,camera,wheels,false,town);
      for (int y=0;y<h;y++) for (int x=0;x<w;x++) {
        int sums[3]{};
        for (int dy=0;dy<ss;dy++) for (int dx=0;dx<ss;dx++) {
          const auto& pixel=sensor.pixels[(y*ss+dy)*w*ss+x*ss+dx];
          sums[0]+=pixel.r; sums[1]+=pixel.g; sums[2]+=pixel.b;
        }
        for (int c=0;c<3;c++) input.img[((k*h+y)*w+x)*3+c]=sums[c]/(ss*ss);
      }
    }
    input.speed=world.car.v;
    input.turn=town?town->nextTurn():1;  // As in NetDriver::see for courses.
  }

  float* sample(const CourseWorld& world,const CourseScene& scene,const studio::Wheels& wheels,
                bool manual,Cmd request,const World* town=nullptr) {
    if (!loaded || (!town && !world.course)) return nullptr;
    capture(world,scene,wheels,town);
    net.setSample(0,input);
    net.forward();
    // expertCmd updates planning state. Evaluate on a copy for the exact same instant.
    Cmd driver=request;
    if (!manual && town) { World probe=*town; driver=probe.expertCmd(); }
    else if (!manual) {
      CourseWorld probe=world;
      driver=probe.expertCmd();
    }
    summary[0]=world.t;
    summary[1]=net.out()[0]*Net<float>::STEER_SCALE*RAD2DEG;
    summary[2]=std::clamp(net.out()[1]*Net<float>::PEDAL_SCALE,-8.f,3.f);
    summary[3]=driver.steer*RAD2DEG;
    summary[4]=driver.accel;
    summary[5]=input.speed*3.6f;
    summary[6]=manual?1.f:0.f;
    summary[7]=float(net.size());
    for (float n:summary) if(!std::isfinite(n)) return nullptr;
    return summary;
  }
};
