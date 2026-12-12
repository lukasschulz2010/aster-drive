// Offline WebAssembly embedding of the course physics and spectator rasterizer.
// It needs only raylib's POD layouts. No WebGL and no filesystem or network access.
#include "studio.hpp"
#include "observer.hpp"
#include "metro.hpp"
#include "policy.hpp"
#include "saliency.hpp"
#include "engine_sound.hpp"
#include <emscripten/emscripten.h>
#include <cstdlib>
#include <algorithm>
#include <cmath>

Color hex(uint32_t rgb,unsigned char a) {return {(unsigned char)(rgb>>16),(unsigned char)(rgb>>8),(unsigned char)rgb,a};}
Color shade(Color c,float t) {return {(unsigned char)(c.r*t),(unsigned char)(c.g*t),(unsigned char)(c.b*t),c.a};}
void* MemAlloc(unsigned int size) {return std::malloc(size);}
void MemFree(void* p) {std::free(p);}
BoundingBox GetMeshBoundingBox(Mesh m) {
  BoundingBox b{{1e9f,1e9f,1e9f},{-1e9f,-1e9f,-1e9f}};
  for(int i=0;i<m.vertexCount;i++) {
    float* p=m.vertices+3*i;
    b.min.x=std::min(b.min.x,p[0]); b.min.y=std::min(b.min.y,p[1]); b.min.z=std::min(b.min.z,p[2]);
    b.max.x=std::max(b.max.x,p[0]); b.max.y=std::max(b.max.y,p[1]); b.max.z=std::max(b.max.z,p[2]);
  }
  return b;
}
// These branches must never execute in a CPU-only scene.
Material LoadMaterialDefault() { std::abort(); }
void UploadMesh(Mesh*,bool) { std::abort(); }
void UnloadMesh(Mesh) { std::abort(); }

namespace {
CourseWorld world;
CourseScene scene;
studio::Wheels wheels;
studio::Frame frame;
EngineSound sound;
float data[20]{},pcm[2400]{};
const char* climates[]={"dry","rain","snow","fog","dusk","rain+night","storm","ice"};
const CourseKind courses[]={CourseKind::Mountain,CourseKind::Rural,CourseKind::Highway,CourseKind::Offroad,CourseKind::Suburban,CourseKind::Urban};
bool ready=false;
Observer observer;
#include "pilot.hpp"
Cmd control(float turn,float pedal) {
  Cmd cmd{};
  cmd.steer=std::clamp(turn,-1.f,1.f)*.45f;
  cmd.accel=pedal>0?2.5f:pedal<0?-6.f:-.3f;
  return cmd;
}
bool beginDrive(int route,int seed,int climate) {
  if(route<0||route>6||climate<0||climate>=8) return 0;
  Weather wx;
  if(!weatherByName(climates[climate],wx)) return 0;
  scene.unload();
  policyMode=0;pilot=Pilot{}; ready=false; inCity=route==6; driveSeed=seed;
  wheels={};
  if(inCity) {
    world=CourseWorld{};
    if(!metro.init(seed,wx)) return false;
    mirrorCity();ready=true;return true;
  }
  world.init({courses[route],(uint64_t)seed,3000},"",wx);
  wheels={};
  scene.build(*world.course,wx,true);
  ready=true;
  return 1;
}
}
extern "C" {
#include "lab_api.inc"
EMSCRIPTEN_KEEPALIVE int climate(int k) {
  if(!ready||k<0||k>=8) return 0;
  Weather wx;
  if(!weatherByName(climates[k],wx)) return 0;
  pilot.previous=-1;
  if(inCity) { metro.sim.setWeather(wx); if(pilot.parking || world.abandoned)world.weather=wx;else mirrorCity();return 1; }
  world.setWeather(wx);
  scene.build(*world.course,wx,true);
  return 1;
}
EMSCRIPTEN_KEEPALIVE void tick(int manual,float turn,float pedal) {
  if(!ready || world.finished) return;
  driveStep(manual!=0,control(turn,pedal));
}
// The bundler validates the checkpoint header, parameter count and digest.
EMSCRIPTEN_KEEPALIVE float* model_buffer() { return observer.net.params.data(); }
EMSCRIPTEN_KEEPALIVE int model_ready(int count) {
  observer.loaded=false;
  if (count!=int(observer.net.size())) return 0;
  for (auto x:observer.net.params) if (!std::isfinite(x)) return 0;
  observer.net.resize(1);
  observer.loaded=true;
  return 1;
}
EMSCRIPTEN_KEEPALIVE float* inspect_net(int manual,float turn,float pedal) {
  if (!ready) return nullptr;
  return observer.sample(world,scene,wheels,manual!=0,control(turn,pedal),town());
}
EMSCRIPTEN_KEEPALIVE unsigned char* sensor_pair() { return observer.input.img; }
EMSCRIPTEN_KEEPALIVE float* layer_data(int index) {
  if (!observer.loaded || index<0 || index>=int(observer.net.layers.size())) return nullptr;
  return observer.net.act[index].data();
}
EMSCRIPTEN_KEEPALIVE float* layer_weights(int index) {
  if (!observer.loaded || index<0 || index>=int(observer.net.layers.size())) return nullptr;
  return observer.net.params.data()+observer.net.layers[index].w;
}
EMSCRIPTEN_KEEPALIVE int layer_shape(int index,int axis) {
  if (index<0 || index>=int(observer.net.layers.size())) return 0;
  const auto& l=observer.net.layers[index];
  return axis==0?l.Wo():axis==1?l.Ho():axis==2?l.F:0;
}
EMSCRIPTEN_KEEPALIVE float* audio_tick() {
  if(!ready) return nullptr;
  auto& t=world.dyn.telemetry();
  sound.rpm=t.rpm; sound.speed=t.speed; sound.cylinders=t.cylinders; sound.electric=t.electric;
  sound.load=t.electric?t.engineTorque/340.f:t.throttle;
  sound.render(pcm,2400,48000);
  return pcm;
}
EMSCRIPTEN_KEEPALIVE float* stats() {
  if(!ready) return nullptr;
  auto& t=world.dyn.telemetry();
  if(inCity) {
    const auto& sim=metro.sim;
    data[0]=sim.t;data[1]=sim.ego.s-metro.origin;data[2]=sim.destination-metro.origin;
    data[3]=t.speed*3.6f;data[4]=t.gear;data[5]=t.rpm;data[6]=t.redline;
    data[7]=(metro.express()?21:SPEED_LIMIT)*3.6f;data[8]=t.steer*RAD2DEG;data[9]=t.throttle;
    data[10]=t.brake;data[11]=0;data[12]=sim.impacts+sim.exits+sim.redRuns;
    if(pilot.parking) {
      data[0]=world.t;data[1]=world.s;data[2]=14;data[7]=6;
      data[13]=world.finished?(world.abandoned?2:1):0;data[14]=roadFriction(sim.weather);
      data[15]=world.lat;data[16]=0;return data;
    }
    data[13]=world.abandoned?2:metro.arrived?1:0;data[14]=roadFriction(sim.weather);data[15]=sim.ego.lat;data[16]=0;
    return data;
  }
  auto p=world.course->at(world.s);
  data[0]=world.t; data[1]=world.s; data[2]=world.course->length(); data[3]=t.speed*3.6f;
  data[4]=t.gear; data[5]=t.rpm; data[6]=t.redline; data[7]=p.limit*3.6f;
  data[8]=t.steer*RAD2DEG; data[9]=t.throttle; data[10]=t.brake; data[11]=p.grade*100;
  data[12]=world.total(); data[13]=world.finished?(world.abandoned?2:!world.refused.empty()?3:1):0;
  data[14]=world.plan.mu; data[15]=world.lat; data[16]=p.zone;
  return data;
}
EMSCRIPTEN_KEEPALIVE Color* picture(int width,int view,float angle,float dist) {
  if(!ready || width<320 || width>1920 || width%16 || view<0 || view>3) return nullptr;
  Camera3D cam=studio::tracking(world,angle,std::clamp(dist,5.f,18.f),1.95f,1.1f,37);
  if(view==1) cam=courseCamera(world,56);
  if(view==2) cam=studio::tracking(world,2.65f,7.7f,1.3f,-.32f,34);
  if(view==3) cam=studio::tracking(world,-.48f,15.5f,8.6f,4,41);
  if(pilot.parking && view==0) {
    auto p=studio::pose(world.dyn);
    cam={{p.centre.x-2,16,p.centre.z+5},{p.centre.x-2,0,p.centre.z},{0,1,0},52,CAMERA_PERSPECTIVE};
  }
  frame.render(width,width*9/16,world,scene,cam,wheels,view!=1,town());
  return frame.pixels.data();
}
}
