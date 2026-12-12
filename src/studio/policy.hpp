#pragma once
#include "metro.hpp"
#include <array>
namespace studio {
// Shape and row-major layout match unity/Training/train.py and DrivePolicy.cs.
// The forward path has no teacher labels, expert requests or previous actions.
struct Policy {
  static constexpr int size=2618;
  std::array<float,size> weights{};
  float features[12]{},steer1[24],steer2[16],pedal1[48],pedal2[32];
  static void layer(const float*& w,const float* x,int m,float* y,int n) {
    for(int j=0;j<n;j++) {
      float v=w[m*n+j];
      for(int i=0;i<m;i++)v+=x[i]*w[i*n+j];
      y[j]=n==1?v:std::max(0.f,v);
    }
    w+=(m+1)*n;
  }
  Cmd predict(){
    const float* p=weights.data();
    Cmd c;
    layer(p,features,2,steer1,24);layer(p,steer1,24,steer2,16);layer(p,steer2,16,&c.steer,1);
    layer(p,features+2,10,pedal1,48);layer(p,pedal1,48,pedal2,32);layer(p,pedal2,32,&c.accel,1);
    c.steer=std::clamp(c.steer,-.62f,.62f); c.accel=std::clamp(c.accel,-8.f,2.f);
    return c;
  }
  // Constant-velocity tracks and the lane map supply a range to crossing traffic.
  // No reservation, oracle memory, expert action or future simulator step is observed.
  float crossRange(const World& s) const {
    auto& ego=s.ego;auto& r=ego.route;
    const auto front=ego.s+spec::FRONT_OFFSET;
    int k=r.indexAt(front);
    if(k+1>=int(r.lanes.size()) || s.city.lanes[r.lanes[k]].connector)return 1e6f;
    float line=float(r.start[k+1]-front);
    if(line>55)return 1e6f;
    auto& movement=s.city.lanes[r.lanes[k+1]];
    auto conflict=[&](int id){return std::find(movement.conflicts.begin(),movement.conflicts.end(),id)!=movement.conflicts.end();};
    for(const auto& q:s.views) {
      if(q.id==EGO)continue;
      if(conflict(q.lane) || (q.s<2.5f && conflict(q.prevLane)))return line+1.35f;
      if(q.nextConn<0 || !conflict(q.nextConn))continue;
      auto& road=s.city.lanes[q.lane];
      float toLine=road.length-q.s-spec::HALF_L;
      float eta=toLine/std::max(q.v,1.6f);
      if(s.city.lightAt(q.lane,s.t)==Light::Green && eta<5.3f && (q.v>.3f || (toLine<4 && movement.turn==LEFT && s.city.lanes[q.nextConn].turn!=LEFT)))return line+1.35f;
    }
    return 1e6f;
  }
  Cmd read(const Metro& metro) {
    const auto& sim=metro.sim;
    const auto& e=sim.ego; const auto& c=e.car;
    auto target=e.route.at(e.s+6).p-carPos(c);
    auto f=dirOf(c.yaw);float speed=std::max(0.f,c.v);
    auto a=sim.ahead(); float gap=a.lead,lead=a.leadSpeed;
    float barrier=std::min(a.ped,crossRange(sim));
    if(barrier<gap)gap=barrier,lead=0;
    if(a.line>=0 && a.light!=Light::Green && a.line+1.5f<gap)gap=a.line+1.5f,lead=0;
    if(gap>=90)gap=90,lead=0;
    float k=0,d=115;
    for(int i=0;i<115;i++){
      auto curv=std::abs(e.route.at(e.s+i).curvature);
      if(curv>.001f) {d=i;k=curv;break;}
    }
    float goal=std::clamp(float(sim.destination-e.s),0.f,90.f);
    float x[]={dot(f,target)/6,cross(f,target)/6,speed/20,(metro.express()?21:SPEED_LIMIT)/20,
       roadFriction(sim.weather),std::sqrt(d/115),std::sqrt(k*4),std::sqrt(std::max(gap,0.f)/90),
       lead/20,std::sqrt(goal/90),(speed-lead)/20,speed*speed/400};
    std::copy_n(x,12,features);return predict();
  }
};
}
