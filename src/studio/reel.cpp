// Deterministic offline viewer. One packed RGBA frame per simulator tick, with mono PCM
// engine audio and a CSV on disk. No window, GL context, inference, network or checkpoint.
#include "studio.hpp"
#include "engine_sound.hpp"
#include <cstdio>
#include <string>
#include <cmath>
#include <charconv>

namespace {
bool number(const char* s,int lo,int hi,int& out) {
  std::string_view value(s);
  auto result=std::from_chars(value.data(),value.data()+value.size(),out);
  return result.ec==std::errc{}&&result.ptr==value.data()+value.size()&&out>=lo&&out<=hi;
}
}
int main(int argc,char** argv) {
  int seed,start,count,width,camera;
  CourseKind kind;
  Weather weather;
  if(argc!=9 || !courseKindByName(argv[1],kind) || !number(argv[2],1048,1095,seed)
     || !weatherByName(argv[3],weather) || !number(argv[4],0,18000,start)
     || !number(argv[5],1,3600,count) || !number(argv[6],320,3840,width) || width%16
     || !number(argv[7],0,5,camera)) {
    fprintf(stderr,"usage: fsd-reel KIND SEED(1048..1095) WEATHER SKIP_TICKS FRAMES WIDTH(multiple of 16) VIEW(0..5) PREFIX > frames.rgba\n");
    return 2;
  }
  SetTraceLogLevel(LOG_NONE);
  CourseWorld world;
  world.init({kind,(uint64_t)seed,3000},"",weather);
  studio::Wheels wheels;
  auto step=[&]{
    world.step();
    wheels.advance(CourseWorld::DT,&world.dyn.telemetry(),world.car.v);
  };
  for(int i=0;i<start&&!world.finished;i++) step();
  if(world.finished) return fprintf(stderr,"start past end of run\n"),3;
  CourseScene scene;
  scene.build(*world.course,weather,true);
  std::string prefix=argv[8];
  FILE* log=fopen((prefix+".csv").c_str(),"wx");
  if(!log) return fprintf(stderr,"choose an unused prefix in an existing directory\n"),4;
  FILE* audio=fopen((prefix+".f32").c_str(),"wbx");
  if(!audio) return fprintf(stderr,"cannot open output files\n"),4;
  fprintf(log,"frame,time,s,kmh,rpm,gear,steer,brake,throttle,grade,limit,zone,events,car\n");
  EngineSound engine;
  studio::Frame frame;
  int done=0;
  for(;done<count&&!world.finished;++done) {
    float u=float(done)/std::max(1,count-1);
    Camera3D cam=studio::tracking(world,.34f,8,2.0f,1.6f,37);
    if(camera==1) cam=studio::tracking(world,1.1f-.9f*u,7.3f+u,1.05f+1.42f*u,.68f,33);
    if(camera==2) cam=studio::tracking(world,-.64f+.55f*u,14+5*u,8+5*u,5,41);
    if(camera==3) cam=studio::tracking(world,2.52f+.31f*u,7.5f,1.22f,-.34f,33);
    if(camera==4) cam=courseCamera(world,55);
    if(camera==5) {
      // A continuous drive with cuts at the bend and the bridge. No skipped physics ticks.
      if(u<.20f) cam=studio::tracking(world,2.48f+u*1.62f,7.8f,1.18f,-.3f,34);
      else if(u<.44f) cam=studio::tracking(world,.92f-(u-.20f)*3.18f,7.65f,1.03f+(u-.20f)*5,.85f,35);
      else if(u<.61f) cam=studio::tracking(world,-.58f+(u-.44f)*2.9f,14,7.6f+(u-.44f)*12,4,42);
      else if(u<.78f) cam=courseCamera(world,55);
      else cam=studio::tracking(world,.09f+(u-.78f)*1.35f,8,2.05f,1.48f,35);
    }
    bool hide=camera==4 || (camera==5 && u>=.61f && u<.78f);
    frame.render(width,width*9/16,world,scene,cam,wheels,!hide);
    const auto& t=world.dyn.telemetry();
    const auto p=world.course->at(world.s);
    fprintf(log,"%d,%.3f,%.3f,%.3f,%.1f,%d,%.4f,%.4f,%.4f,%.3f,%.1f,%d,%d,%s\n",
            done,world.t,world.s,t.speed*3.6f,t.rpm,t.gear,t.steer,t.brake,t.throttle,p.grade*100,p.limit*3.6f,p.zone,world.total(),t.car);
    engine.rpm=t.rpm; engine.speed=t.speed; engine.load=t.electric?t.engineTorque/340.f:t.throttle;
    engine.electric=t.electric; engine.cylinders=t.cylinders;
    float pcm[2400];
    engine.render(pcm,2400,48000);
    if(fwrite(frame.pixels.data(),sizeof(Color),frame.pixels.size(),stdout)!=frame.pixels.size() ||
       fwrite(pcm,sizeof(float),2400,audio)!=2400) return 5;
    step();
  }
  scene.unload();
  if(fclose(log)||fclose(audio)||fflush(stdout)) return 6;
  fprintf(stderr,"%s %d %s: %d frames, %.2f s, station %.1f m, %d events\n",argv[1],seed,argv[3],done,world.t,world.s,world.total());
  return done==count?0:7;
}
