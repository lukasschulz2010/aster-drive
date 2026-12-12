#include "metro.hpp"
#include <fstream>
#include <iostream>
#include <iomanip>
template<class Sequence,class Fn> void array(const Sequence& seq,Fn fn){
  std::cout<<"[";bool first=true;
  for(auto& a:seq){if(!first)std::cout<<",";fn(a);first=false;}
  std::cout<<"]";
}
int main(){
  studio::Metro m;if(!m.init(1011,Weather{}))return 1;
  auto& w=m.sim;auto& c=w.city;std::cout<<std::setprecision(7);
  std::cout<<"{\"start\":"<<w.ego.route.lanes.front()<<",\"nodes\":";
  array(c.nodes,[](const auto& n){std::cout<<"{\"x\":"<<n.p.x<<",\"z\":"<<n.p.y<<"}";});
  std::cout<<",\"lanes\":";
  array(c.lanes,[](const auto& l){
    std::cout<<"{\"node\":"<<l.node<<",\"connector\":"<<l.connector<<",\"express\":"<<l.express
     <<",\"turn\":"<<int(l.turn)<<",\"signal\":"<<l.signal<<",\"phase\":"<<l.phase<<",\"length\":"<<l.length<<",\"next\":";
    array(l.next,[](int i){std::cout<<i;});
    std::cout<<",\"conflicts\":";
    array(l.conflicts,[](int i){std::cout<<i;});
    std::cout<<",\"xyz\":";
    array(l.pts,[](const auto& q){std::cout<<q.p.x<<","<<q.p.y<<","<<q.curvature;});
    std::cout<<"}";
  });
  std::cout<<",\"buildings\":";
  array(c.buildings,[](const auto& b){
    std::cout<<"{\"x\":"<<b.c.x<<",\"z\":"<<b.c.y<<",\"w\":"<<2*b.half.x<<",\"d\":"<<2*b.half.y<<",\"h\":"<<b.h<<",\"rgb\":"<<b.color<<"}";
  });
  std::cout<<",\"offsets\":";array(c.signals,[](auto& s){std::cout<<s.offset;});
  std::cout<<",\"traffic\":";bool first=true;std::cout<<"[";
  for(auto& n:w.npcs)if(n.live){
    if(!first)std::cout<<",";
    n.route.extendRandom(w.rng,26000);first=false;
    std::cout<<"{\"s\":"<<n.s<<",\"cruise\":"<<n.v0<<",\"rgb\":"<<n.color<<",\"path\":";
    array(n.route.lanes,[](int i){std::cout<<i;});std::cout<<"}";
  }
  std::cout<<"],\"walks\":";std::cout<<"[";first=true;
  for(auto& edge:c.walkE)if(edge.crosswalk){
    if(!first)std::cout<<",";first=false;auto a=c.walkV[edge.a].p,b=c.walkV[edge.b].p;
    std::cout<<"{\"ax\":"<<a.x<<",\"az\":"<<a.y<<",\"bx\":"<<b.x<<",\"bz\":"<<b.y<<",\"signal\":"<<c.nodes[edge.node].signal<<",\"phase\":"<<edge.phase<<"}";
  }
  std::cout<<"]}\n";
}
