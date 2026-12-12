EMSCRIPTEN_KEEPALIVE int start_drive(int route,int seed,int climate) {
  if(route==6 ? (seed<1010 || seed>1019) : (seed<1048||seed>1095)) return 0;
  learn.collecting=false;
  return beginDrive(route,seed,climate);
}
EMSCRIPTEN_KEEPALIVE float* route_weights() {return routeNet.weights.data();}
EMSCRIPTEN_KEEPALIVE int policy(int mode) {
  if(!inCity || mode<0 || mode>3 || learn.collecting || pilot.parking) return 0;
  if(mode==1 || mode==2) {
    bool valid=false;
    for(auto v:routeNet.weights){if(!std::isfinite(v))return 0;valid|=(v!=0);}
    if(!valid)return 0;
  }
  if(policyMode!=mode){policyMode=mode;pilot.release();}
  return 1;
}
EMSCRIPTEN_KEEPALIVE float* policy_view() {
  static float result[134];
  if(!inCity || !useRouteNet() || pilot.parking)return nullptr;
  Cmd y=routeNet.read(metro);
  std::copy_n(routeNet.features,12,result);
  result[12]=y.steer*RAD2DEG;result[13]=y.accel;
  std::copy_n(routeNet.steer1,24,result+14);
  std::copy_n(routeNet.steer2,16,result+38);
  std::copy_n(routeNet.pedal1,48,result+54);
  std::copy_n(routeNet.pedal2,32,result+102);
  return result;
}
EMSCRIPTEN_KEEPALIVE int set_driver(int mode) {
  if(mode<0 || mode>1 || (mode && !observer.loaded)) return 0;
  if(pilot.neural!=bool(mode)) pilot.release();
  pilot.neural=mode;
  return 1;
}
EMSCRIPTEN_KEEPALIVE int drill(int type) {return ready && !world.finished && pilot.challenge(type);}
EMSCRIPTEN_KEEPALIVE void risk_level(int k) {pilot.difficulty=std::clamp(k,0,2);}
EMSCRIPTEN_KEEPALIVE float* pilot_stats() {
  static float b[30];
  auto& p=pilot;
  if(!ready) return nullptr;
  b[0]=p.reason;b[1]=p.assists;b[2]=p.returned;b[3]=p.tows();b[4]=p.impacts();b[5]=p.exits();
  b[6]=world.odo;b[7]=p.variation/std::max(.05,world.t);
  b[8]=p.faults;b[9]=p.lat();b[10]=p.yaw()*RAD2DEG;b[11]=p.driven;b[12]=p.requested;
  b[13]=p.neural;b[14]=p.pred.steer*RAD2DEG;b[15]=p.pred.accel;
  b[16]=world.cmd.steer*RAD2DEG;b[17]=world.cmd.accel;b[18]=p.manuals;
  b[19]=inCity?metro.sim.redRuns:0;b[20]=inCity?metro.passed:0;
  b[21]=inCity?metro.sim.nextTurn():1;b[22]=inCity?metro.express():0;
  b[23]=learn.examples.size();b[24]=learn.cases;
  b[25]=p.teacher.steer*RAD2DEG;b[26]=p.teacher.accel;
  b[27]=p.parking;b[28]=p.passing;b[29]=p.completedPasses;
  return b;
}
EMSCRIPTEN_KEEPALIVE float* nav_buffer() {static float ids[12];return ids;}
EMSCRIPTEN_KEEPALIVE int navigate(int n) {
  if(!inCity || pilot.parking || n<1 || n>12) return 0;
  std::vector<int> goals;
  for(int i=0;i<n;i++) {
    float x=nav_buffer()[i];
    if(!std::isfinite(x) || x<0 || x>=36 || x!=floorf(x)) return 0;
    goals.push_back(int(x));
  }
  if(!metro.plan(goals)) return 0;
  world.abandoned=world.finished=false; pilot.previous=-1;
  return 1;
}
EMSCRIPTEN_KEEPALIVE float* navigation() {
  if(!inCity) return nullptr;
  static std::vector<float> v;
  auto& e=metro.sim.ego;
  v={e.car.x,e.car.y,e.car.yaw,float(metro.passed),float(metro.stops.size()),0,0,0};
  for(int id:metro.stops) v.push_back(id);
  auto pt=[&](Vec2 p) {v.push_back(p.x);v.push_back(p.y);};
  for(double s=e.s;s<metro.sim.destination;s+=3.) {pt(e.route.at(s).p);v[5]++;}
  pt(e.route.at(metro.sim.destination).p);v[5]++;
  for(auto& a:metro.sim.views) if(a.id!=EGO){pt(a.p);v[6]++;}
  for(auto& p:metro.sim.peds) {pt(p.pos);pt(p.pos+p.vel*2.f);v[7]++;}
  return v.data();
}
EMSCRIPTEN_KEEPALIVE float* heatmap(int axis) {
  if(!observer.loaded || axis<0 || axis>1) return nullptr;
  static float values[4096];
  saliency(observer.net,axis,values);
  blurHeat(values); normaliseHeat(values,4096);
  return values;
}
// Input sensitivity is a local perturbation measurement, not a calibrated probability.
EMSCRIPTEN_KEEPALIVE float* sensitivity() {
  if(!observer.loaded) return nullptr;
  static float values[2];
  auto& n=observer.net;
  auto r=observer.input;
  float base[2]={n.out()[0],n.out()[1]}; values[0]=values[1]=0;
  for(int delta:{-9,9}) {
    for(size_t i=0;i<sizeof(r.img);i++) r.img[i]=std::clamp(int(observer.input.img[i])+delta,0,255);
    n.setSample(0,r); n.forward();
    for(int i=0;i<2;i++) values[i]=std::max(values[i],std::abs(base[i]-n.out()[i]));
  }
  values[0]*=n.STEER_SCALE*RAD2DEG; values[1]*=n.PEDAL_SCALE;
  n.setSample(0,observer.input);n.forward();
  return values;
}
// Local forward/lateral traces, 0.1 s per point using constant commands.
EMSCRIPTEN_KEEPALIVE float* paths() {
  static float pts[84];
  auto origin=carCentre(world.car),d=dirOf(world.car.yaw);
  int j=0;
  for(Cmd cmd:{Cmd{observer.summary[1]*DEG2RAD,observer.summary[2]},Cmd{observer.summary[3]*DEG2RAD,observer.summary[4]}}) {
    auto c=world.car;
    for(int k=0;k<=20;k++) {
      Vec2 delta=carCentre(c)-origin;
      pts[j++]=dot(d,delta);pts[j++]=cross(d,delta);
      for(int t=0;t<5;t++) stepCar(c,cmd,.02f);
    }
  }
  return pts;
}
EMSCRIPTEN_KEEPALIVE void clear_samples() {learn=Learning{};}
EMSCRIPTEN_KEEPALIVE int collect_city(int seed,int climate) {
  if(seed<1 || seed>999 || !observer.loaded) return 0;
  learn.collecting=beginDrive(6,seed,climate);
  return learn.collecting;
}
EMSCRIPTEN_KEEPALIVE float fit_batch(int offset,int count) {
  if(offset<0 || count<1 || count>16 || int(learn.examples.size())-count<offset) return -1;
  auto& n=observer.net;n.resize(count);
  float targets[32];
  for(int i=0;i<count;i++) {
    auto& r=learn.examples[offset+i];
    n.setSample(i,r); Net<float>::targets(r,targets+i*2);
  }
  n.forward();
  float loss=n.loss(targets);
  n.backward();
  learn.optim.lr=.00001f; learn.optim.step(n);
  n.resize(1);
  return loss;
}
