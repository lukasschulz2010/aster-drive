#pragma once
#include "world.hpp"
#include <algorithm>
#include <queue>
#include <functional>

namespace studio {
// One simulation owns every route's City pointer. Change only the future suffix.
struct Metro {
  World sim;
  double origin=0;
  std::vector<double> gates;
  std::vector<int> stops;
  int passed=0;
  bool arrived=false;
  bool plan(const std::vector<int>& requested) {
    if(requested.empty() || requested.size()>12) return false;
    const auto& city=sim.city;
    auto& e=sim.ego;
    Route r=e.route;
    int anchor=r.indexAt(e.s+spec::FRONT_OFFSET+std::max(4.f,e.car.v*1.4f));
    r.lanes.resize(anchor+1);
    r.start.resize(anchor+1);
    std::vector<double> milestones;
    for(int goal:requested) {
      if(goal<0 || goal>=int(city.nodes.size())) return false;
      using Pair=std::pair<float,int>;
      std::priority_queue<Pair,std::vector<Pair>,std::greater<Pair>> q;
      std::vector<float> cost(city.lanes.size(),1e9f);
      std::vector<int> parent(cost.size(),-1);
      int root=r.lanes.back(), target=-1;
      q.push({0,root}); cost[root]=0;
      while(!q.empty()) {
        auto [time,id]=q.top(); q.pop();
        if(time>cost[id]) continue;
        const Lane& l=city.lanes[id];
        if(!l.connector && l.node==goal && (id!=root || (milestones.empty() &&
            r.end()-e.s>std::max(13.f,e.car.v*e.car.v/3.f+10)))) {target=id;break;}
        for(int next:l.next) {
          const auto& f=city.lanes[next];
          float dt=f.length/(f.express?21.f:11.f)+(f.signal>=0?4.f:0.f)+
                   (f.connector && f.turn!=STRAIGHT && !f.express ? 3.f:0.f);
          if(time+dt<cost[next]) {
            parent[next]=id; cost[next]=time+dt; q.push({cost[next],next});
          }
        }
      }
      if(target<0) return false;
      std::vector<int> path;
      for(int lane=target;lane!=root;lane=parent[lane]) path.push_back(lane);
      for(auto it=path.rbegin();it!=path.rend();++it) r.push(*it);
      milestones.push_back(r.end());
    }
    sim.destination=r.end()-8;
    milestones.back()=sim.destination;
    // Keep a valid lookahead even when the car stops upstream of the last signal.
    Rng padding(sim.seed+77);
    r.extendRandom(padding,r.end()+265);
    e.route=std::move(r);
    sim.refreshViews();
    stops=requested; gates=milestones; passed=0; origin=e.s; arrived=false;
    return true;
  }
  bool init(int seed,const Weather& wx) {
    sim.weather=wx;
    sim.carPreset="sedan";
    sim.init(seed,42,32,true,6,true);
    auto& e=sim.ego;
    if(!e.dyn) return false;
    e.route.reset(&sim.city,sim.city.nodes[13].outLane[0]);
    e.s=10;
    auto p=e.route.at(e.s);
    e.car={p.p.x,p.p.y,p.heading,0,0};
    e.dyn.place(e.car);
    for(int i=0;i<int(sim.npcs.size());i++)
      if(sim.npcs[i].live && dist(sim.npcPose(i).p,p.p)<14) sim.npcs[i].live=false;
    return plan({14,20,23,32,26,22});
  }
  bool express() const {
    const auto& e=sim.ego;
    return sim.city.lanes[e.route.lanes[e.route.indexAt(e.s)]].express;
  }
  void step() {
    sim.step();
    auto& e=sim.ego;
    while(passed+1<int(gates.size()) && e.s>=gates[passed]) ++passed;
    arrived=std::abs(e.s-sim.destination)<2 && std::abs(e.lat)<1 && std::abs(e.car.v)<.25f;
    if(arrived) passed=int(gates.size());
  }
  // Use an existing lead if possible. Otherwise stage the drill ahead, in a free lane.
  bool brakeCheck(bool stopped=false) {
    auto& e=sim.ego;
    double s=e.s+std::max(17.f,e.car.v*(stopped?2.7f:1.5f)+7.f);
    if(s>sim.destination-3) return false;
    int chosen=-1;
    for(int i=0;i<int(sim.npcs.size());i++) {
      if(!sim.npcs[i].live) continue;
      auto pos=sim.npcPose(i);
      float lat=0;
      double d=e.route.project(pos.p,s,lat);
      if(dist(pos.p,e.route.at(d).p)<1.5f && d>e.s+6 && d<s+8) {
        s=d; chosen=i;
      }
    }
    if(chosen<0) {
      if(sim.city.lanes[e.route.lanes[e.route.indexAt(s)]].connector) return false;
      for(int i=0;i<int(sim.npcs.size());i++) {
        if(sim.npcs[i].live && dist(sim.npcPose(i).p,e.route.at(s).p)<6) return false;
        if(!sim.npcs[i].live || dist(sim.npcPose(i).p,carPos(e.car))>175) chosen=i;
      }
      if(chosen<0) return false;
      auto& n=sim.npcs[chosen];
      for(auto& holder:sim.reservation) if(holder==chosen) holder=-1;
      n=Npc{}; n.live=true; n.color=0x427594; n.route=e.route;
      n.s=s; n.prevFront=s+spec::HALF_L; n.v=stopped?0:e.car.v;
    }
    sim.faultCar=chosen;
    sim.brakeUntil=sim.t+(stopped?7.5:2.3);
    ++sim.mistakes; sim.refreshViews();
    return true;
  }
};
}
