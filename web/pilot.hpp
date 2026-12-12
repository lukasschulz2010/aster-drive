#pragma once
// Included in the bridge's private namespace. All times are simulated seconds.
studio::Metro metro;
bool inCity=false;
studio::Policy routeNet;
int policyMode=0;  // 0 camera, 1 route + supervisor, 2 route alone, 3 camera alone
bool noAssist(){ return inCity && policyMode>=2; }
bool useRouteNet(){ return inCity && (policyMode==1 || policyMode==2); }
int driveSeed=0;
World* town(){return inCity?&metro.sim:nullptr;}
void mirrorCity() {
  auto& sim=metro.sim;
  world.dyn=sim.ego.dyn; world.car=sim.ego.car; world.t=sim.t;
  world.cmd=sim.ego.cmd; world.weather=sim.weather; world.odo=sim.ego.odo;
  world.finished=metro.arrived; world.s=sim.ego.s; world.lat=sim.ego.lat;
}
struct Pilot {
  int passing=0, slowCar=-1, completedPasses=0;
  double startedPass=0;
  bool openLane(int lane) const {
    for(const auto& n:world.traffic) if(n.live && n.dir>0 && (n.lane==lane || n.moveT<1)){
      float gap=n.s-world.s;
      float back=10+1.25f*n.v+std::max(0.f,n.v-world.car.v)*3;
      if(gap>-back && gap<std::max(32.f,world.car.v*2+8))return false;
    }
    return true;
  }
  bool openRoad() const {
    auto& w=world;
    if(inCity || w.course->spec.kind!=CourseKind::Highway || roadFriction(w.weather)<.6f ||
       w.s+350>w.course->length()) return false;
    for(float s=w.s;s<w.s+350;s+=5) {
      auto q=w.course->at(s);
      if(q.lanes!=2 || (q.zone & (Z_CONSTRUCTION|Z_RAMP)))return false;
    }
    return true;
  }
  bool stagePass() {
    if(!openRoad() || passing || !openLane(0))return false;
    // Prefer an existing slow lead. Otherwise stage one in free space.
    auto& w=world;
    float start=w.s+std::max(34.f,w.car.v*2.1f);
    float far=0;int fallback=-1;slowCar=-1;
    for(int i=0;i<int(w.traffic.size());i++) {
      const auto& n=w.traffic[i];
      if(n.live && n.dir==1 && n.lane==1 && n.s>w.s && n.s<start+10){
        if(n.s-w.s<20)return false;
        if(slowCar<0 || n.s<w.traffic[slowCar].s)slowCar=i;
      }
      float d=n.live?fabsf(n.s-w.s):1e6f;
      if(d>far) {fallback=i;far=d;}
    }
    if(slowCar<0) {
      if(far<80 || fallback<0)return false;
      auto& n=w.traffic[fallback];n=CourseCar{};n.live=true;n.lane=1;
      n.s=start;n.lat=w.course->at(start).egoLane;n.v=7;n.color=0x497c89;slowCar=fallback;
    }
    w.traffic[slowCar].v0=7;
    passing=1;startedPass=w.t;return true;
  }
  void followPass(bool manual) {
    if(!passing || inCity || manual)return;
    float k=std::clamp(float(world.t-startedPass)/4.6f,0.f,1.f);
    float u=k*k*k*(10-15*k+6*k*k);
    float width=world.course->at(world.s).laneW;
    if(passing==1) {
      world.laneShift=u*width;
      if(k>=1) passing=2;
    } else if(passing==2) {
      if(openLane(1) && (world.s-world.traffic[slowCar].s>19 || !openRoad())) {
        passing=3;startedPass=world.t;
      }
    } else {
      world.laneShift=(1-u)*width;
      if(k>=1) { passing=0; ++completedPasses; }
    }
  }
  bool parking=false;
  void reversePark(bool manual, Cmd input) {
    auto& w=world;auto& c=w.car;
    float remaining=c.x+100.f+spec::CENTER_OFFSET;
    float aim=std::clamp((c.y+105.f)*.29f,-.28f,.28f);
    float steering=manual?input.steer:std::clamp(1.6f*(c.yaw-aim),-.46f,.46f);
    float target=manual?(input.accel>0?1.45f:0.f):std::clamp(remaining*.99f,0.f,1.7f);
    const float grip=roadFriction(w.weather);
    if(grip<.2f) target=std::min(target,.55f);
    if(remaining<.15f || fabsf(c.y+105.f)>2.25f) target=0;
    w.dyn.reverseStep(c,steering,target,.05f,w.weather);
    w.t+=.05; w.odo+=std::abs(c.v)*.05;
    w.lat=c.y+105.f;remaining=c.x+100.f+spec::CENTER_OFFSET;w.s=14-remaining;
    w.cmd={steering,0};
    w.finished=(remaining<.15f || fabsf(w.lat)>2.25f) && fabsf(c.v)<.08f;
    w.abandoned=w.finished && (fabsf(w.lat)>.48f || fabsf(c.yaw)>.16f || remaining<-.45f);
    wheels.advance(.05f,&w.dyn.telemetry(),c.v);
  }
  bool neural=false,held=false,failed=false,wasManual=false;
  int reason=0, assists=0, returned=0, faults=0, steps=0, driven=0, requested=0;
  int difficulty=0,manuals=0;
  float stable=0,waiting=0,variation=0,prevAccel=0;
  double nextFault=6,previous=-1;
  Cmd pred{},teacher{};
  float lat() const {return inCity?world.lat:world.lat-world.course->at(world.s).egoLane-world.laneShift;}
  float yaw() const {return wrapAngle(world.car.yaw-(inCity?metro.sim.ego.route.at(world.s).heading:world.course->at(world.s).heading));}
  int impacts() const {return inCity?metro.sim.impacts:world.counts[CE_COLLISION];}
  int exits() const {return inCity?metro.sim.exits:world.counts[CE_LANE];}
  int tows() const {return inCity?metro.sim.tows:world.tows;}
  void release() { held=failed=false; stable=waiting=0; reason=0; previous=-1; }
  bool challenge(int type) {
    if(type==7)return stagePass();
    if(passing)return false;
    if(type==5 && inCity && !parking && driveSeed>=1010) {
      parking=true; metro.sim.parking=true;
      world.car={-86.f-spec::CENTER_OFFSET,-104.22f,-.04f,0,0};
      world.dyn.place(world.car);world.s=world.odo=world.t=0;world.lat=.78f;
      release();return true;
    }
    if(parking)return false;
    if(type==1 || type==-1 || type==6) {
      // Start from a measured displaced pose, retaining speed and the selected route.
      auto& c=world.car;
      if(type==6){
        if(std::abs(c.v)>.3f)return false;
        c.yaw=wrapAngle(c.yaw-yaw()+1.68f);
        if(inCity) {
          auto& e=metro.sim.ego; e.car=c; e.dyn.place(c);
          e.route.project(carCentre(c),e.s+spec::CENTER_OFFSET,e.lat);
          metro.sim.refreshViews();mirrorCity();
        } else world.dyn.place(c,world.ground.get());
        previous=-1;return true;
      }
      float amount=type*1.15f-lat();
      auto p=carPos(c)-rightOf(dirOf(c.yaw-yaw()))*amount;
      if(inCity) {
        for(auto& a:metro.sim.views) if(a.id!=EGO && dist(a.p,p)<6) return false;
        for(auto& a:metro.sim.peds) if(dist(a.pos,p)<4) return false;
      }
      c.x=p.x; c.y=p.y; c.yaw=c.yaw-yaw()+type*.09f;
      if(inCity) {
        auto& e=metro.sim.ego; e.car=c; e.dyn.place(c);
        e.route.project(carCentre(c),e.s+spec::CENTER_OFFSET,e.lat);
        metro.sim.refreshViews(); mirrorCity();
      } else {
        world.dyn.place(c,world.ground.get());
        world.lat+=amount+type*.13f;
      }
      previous=-1;
      return true;
    }
    if(type<2 || type>4) return false;
    if(inCity) {
      if(type==4 || !metro.brakeCheck(type==3)) return false;
    } else {
      auto& w=world;
      float ahead=std::max(18.f,w.car.v*(type==3?2.6f:1.5f)+8.f);
      if(w.traffic.empty() || w.s+ahead>w.course->length()-10) return false;
      auto p=w.course->at(w.s+ahead);
      if(type==4 && p.lanes!=2) return false;
      int pick=-1;
      float far=0;
      for(int i=0;i<int(w.traffic.size());++i) {
        auto& o=w.traffic[i];
        if(o.live && std::abs(o.s-w.s-ahead)<7) return false;
        float d=o.live?std::abs(o.s-w.s):1e5f;
        if(d>far) far=d,pick=i;
      }
      if(pick<0 || far<40) return false;
      auto& n=w.traffic[pick];
      n=CourseCar{}; n.live=true; n.s=w.s+ahead; n.color=0x3575ab;
      n.lane=p.lanes==2 && -p.egoLane>p.median+p.laneW?1:0;
      n.lat=n.latFrom=n.latTo=p.egoLane;
      n.v=type==3?0:type==4?.7f*w.car.v:w.car.v;
      n.v0=std::max(8.f,p.limit);
      if(type==4) {n.lat=n.latFrom=p.egoLane+(n.lane?1:-1)*p.laneW; n.moveT=0;}
      else {w.faultCar=pick; w.brakeUntil=w.t+(type==3?7.5:2.3);}
    }
    ++faults; previous=-1; return true;
  }
  int hazard() {
    auto c=world.car;
    float v=std::max(0.f,c.v);
    if(std::abs(yaw())>1.42f || std::abs(lat())>4.5f) return 11;
    if((inCity && metro.sim.tracker.expertDriving(world.t)) || (!inCity && world.t<world.expertUntil)) return 1;
    if(passing)return 12;
    if(std::abs(lat())>.72f || std::abs(yaw())>.20f) return 2;
    if(inCity) {
      auto a=metro.sim.ahead();
      if(metro.sim.destination-world.s < 9+v*v/2.5f) return 8;
      if(a.ped<5+v*2.7f) return 3;
      if(a.line>=0 && a.line<5+v*3.1f && a.light!=Light::Green && teacher.accel<.2f) return 4;
      if(a.lead<3+v*1.4f && pred.accel>teacher.accel+.3f) return 5;
    }
    if(teacher.accel<-.65f && pred.accel>teacher.accel+.7f) return !inCity && world.plan.leader?5:6;
    // Short-horizon bicycle projection at the learned steering and pedal commands.
    for(int k=0;k<14;k++) stepCar(c,pred,.05f);
    float y=0;
    if(inCity) metro.sim.ego.route.project(carCentre(c),world.s+spec::CENTER_OFFSET+v*.7f,y);
    else {
      auto p=world.course->at(world.s+v*.7f);
      y=cross(dirOf(p.heading),carCentre(c)-Vec2{p.x,p.y})-p.egoLane;
    }
    if(std::abs(y)>.88f || (v>3 && std::abs(pred.steer-teacher.steer)*v>.95f)) return 7;
    if(teacher.accel>1 && pred.accel<.25f && v<3) waiting+=.05f; else waiting=0;
    if(waiting>1.3f) return 9;
    if(v<.7f && teacher.accel<.12f && pred.accel>.35f) return 10;
    return 0;
  }
  void supervise(int risk) {
    if(risk) {
      if(!held) { ++assists; failed=false; }
      held=true; stable=0; reason=risk;
    } else if(held) {
      if(std::abs(lat())<.39f && std::abs(yaw())<.125f) stable+=.05f;
      else stable=0;
      if(stable>=1.f) { if(!failed) ++returned; release(); }
    }
  }
};
Pilot pilot;
struct Learning {
  std::vector<Record> examples;
  Adam<float> optim;
  bool collecting=false;
  int cases=0, seen=0;
  std::vector<unsigned char> challenging;
  Rng sampling{82};
  void add(bool difficult) {
    if(!collecting || driveSeed<1 || driveSeed>999) return;
    if(!difficult && pilot.steps%6!=0) return;
    Record r=observer.input; r.drive=driveSeed; r.steer=pilot.teacher.steer; r.pedal=pilot.teacher.accel;
    // Uniform reservoir over eligible examples across the entire itinerary.
    int slot=seen++;
    if(slot<1024) { examples.push_back(r); challenging.push_back(difficult); cases+=difficult; }
    else {
      slot=sampling.below(seen);
      if(slot<1024) {
        cases+=int(difficult)-challenging[slot]; challenging[slot]=difficult; examples[slot]=r;
      }
    }
  }
};
Learning learn;
void driveStep(bool manual,Cmd input) {
  auto& p=pilot;
  auto& sim=metro.sim;
  auto& e=sim.ego;
  if(p.parking){p.reversePark(manual,input);return;}
  p.followPass(manual);
  if(p.difficulty && world.t>=p.nextFault && world.car.v>4) {
    int type=(!inCity && world.course->spec.kind==CourseKind::Highway && p.faults%3==0)?4:p.faults%3==1?3:2;
    p.nextFault=world.t+(p.challenge(type)?(p.difficulty==2?10:25):2);
  }
  bool active=p.neural && !manual && observer.loaded;
  const int tow=p.tows(), crash=p.impacts(), exits=p.exits();
  if(manual && !p.wasManual) ++p.manuals;
  p.wasManual=manual;
  if(!active) p.release();
  else {
    ++p.requested;
    if(noAssist()) p.teacher={};
    else if(inCity) {
      auto m=e.oracleMem; float still=e.oracleStill;
      p.teacher=sim.expertCmd();
      e.oracleMem=m;e.oracleStill=still;
    } else {CourseWorld probe=world; p.teacher=probe.expertCmd();}
    bool fresh=p.previous<0 || world.t-p.previous>.099;
    if(fresh && useRouteNet()) {p.pred=routeNet.read(metro); p.previous=world.t;}
    else if(fresh) {
      observer.capture(world,scene,wheels,town());
      auto& net=observer.net; net.setSample(0,observer.input);net.forward();
      p.pred={std::clamp(net.out()[0]*net.STEER_SCALE,-spec::MAX_STEER,spec::MAX_STEER),
              std::clamp(net.out()[1]*net.PEDAL_SCALE,-8.f,3.f)};
      p.previous=world.t;
    }
    int reason=noAssist()?0:p.hazard();
    if(fresh && !useRouteNet() && !noAssist()) learn.add(reason || p.held || fabsf(p.pred.steer-p.teacher.steer)>.06f || fabsf(p.pred.accel-p.teacher.accel)>1.5f);
    p.supervise(reason);
    if(!p.held) ++p.driven;
  }
  // A badly reversed or untrackable heading is outside the forward pilot's
  // recovery envelope. Brake in place and wait for a deliberate manual input.
  const bool stop=active && p.reason==11;
  if(stop) input={0,-7.f};
  if(inCity) {
    // Raw tests use the direct command port so no expert evaluation or tracker can take control.
    const bool raw=active && noAssist();
    e.manual=manual||stop||raw; e.manualCmd=raw?p.pred:input;
    e.external=active && !p.held && !raw; e.externalCmd=p.pred;
    const int before=sim.tracker.total();
    bool fail=raw && (fabsf(p.lat())>1.75f || fabsf(p.yaw())>1.42f);
    if(!fail){metro.step(); sim.refreshViews(); mirrorCity();}
    else {--p.requested;--p.driven;}
    if(raw && (fail || sim.tracker.total()!=before || p.impacts()!=crash || p.exits()!=exits || p.tows()!=tow)){
      world.finished=world.abandoned=true;
    }
  } else {
    world.manual=manual||stop; world.manualCmd=input;
    world.external=active && !p.held; world.externalCmd=p.pred; world.step();
  }
  if(p.tows()!=tow) p.passing=0;
  if(active && !noAssist() && (p.tows()!=tow || p.impacts()!=crash || p.exits()!=exits)) {
    p.supervise(1); if(p.tows()!=tow || p.impacts()!=crash) p.failed=true;
  }
  if(p.steps++) p.variation+=std::abs(world.cmd.accel-p.prevAccel);
  p.prevAccel=world.cmd.accel;
  wheels.advance(CourseWorld::DT,&world.dyn.telemetry(),world.car.v);
}
