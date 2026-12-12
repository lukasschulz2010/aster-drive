#include "street.hpp"
#include <cmath>
#include <algorithm>

namespace studio {
void street(const World& w) {
  const Vec2 eye=carCentre(w.ego.car);
  const bool dark=w.weather.daylight<.45f;
  for (auto& b:w.city.buildings) {
    bool near=dist2(b.c,eye)<110*110;
    Color wall=shade(hex(b.color),.91f);
    DrawCube(V3(b.c,b.h/2),2*b.half.x,b.h,2*b.half.y,wall);
    if (!near) continue;
    DrawCube(V3(b.c,b.h),2*b.half.x+.4f,.28f,2*b.half.y+.4f,shade(wall,1.08f));
    DrawCube(V3(b.c,b.h+.52f),b.half.x*.7f,1,b.half.y*.6f,shade(wall,.8f));
    for (int side=0;side<2;++side) {
      Vec2 n=side ? Vec2{0,1} : Vec2{1,0}, along{n.y,n.x};
      float radius=side?b.half.y:b.half.x, width=side?b.half.x:b.half.y;
      float sign=(side?eye.y-b.c.y:eye.x-b.c.x)>0?1:-1;
      Vec2 face=b.c+n*((radius+.024f)*sign);
      auto slab=[&](float offset,float y,float len,float depth,float h,Color col){
        DrawCube(V3(face+along*offset,y),side?len:depth,h,side?depth:len,col);
      };
      int count=std::max(1,int(width*2/3.4f));
      float span=2*width/count;
      for (int floor=0;floor*3.25f+3<b.h;++floor) {
        float y=1.85f+floor*3.25f;
        slab(0,y-.95f,width*2,.17f,.12f,shade(wall,.72f));
        for (int col=0;col<count;++col) {
          bool lit=dark && (int(b.color&127)+floor*17+col*23)%7<3;
          if (lit) glow(true);
          float x=(col+.5f)*span-width;
          slab(x,y,span*.74f,.072f,1.74f,lit?hex(0xF4CF99):hex(0x425968));
          if (lit) glow(false);
          slab(x,y,.081f,.15f,1.8f,shade(wall,.6f));
        }
      }
      slab(0,1.35f,2.2f,.20f,2.7f,hex(0x283942));
      slab(0,2.85f,3.4f,1.45f,.15f,hex(0x26313B));
    }
  }
  // Each walker uses the simulated velocity and clock. Waiting pedestrians stand still.
  for (auto& p:w.peds) {
    if (dist2(p.pos,eye)>150*150) continue;
    float yaw=atan2f(p.vel.y,p.vel.x);
    Vec2 d=dirOf(yaw), left{-d.y,d.x};
    float stride=p.walking ? sinf(float(w.t)*p.speed*5.4f+float(p.at)) : 0;
    float bob=.035f*std::abs(stride);
    Color coat=hex(p.color), skin=hex(0xCA9873), denim=hex(0x233143);
    auto segment=[](Vector3 a,Vector3 b,float r,Color k){ DrawCylinderEx(a,b,r,r*.91f,7,k); };
    segment(V3(p.pos,.83f+bob),V3(p.pos,1.39f+bob),.205f,coat);
    DrawSphereEx(V3(p.pos,1.58f+bob),.157f,6,9,skin);
    DrawSphereEx(V3(p.pos-d*.026f,1.65f+bob),.144f,6,9,hex(0x392B27));
    for (float s:{-1.f,1.f}) {
      Vec2 hip=p.pos+left*(.10f*s), foot=hip+d*(s*stride*.31f);
      Vector3 knee=V3(hip+d*(s*stride*.14f+.07f),.48f+bob);
      segment(V3(hip,.92f+bob),knee,.10f,denim);
      segment(knee,V3(foot,.10f),.078f,denim);
      segment(V3(foot,.09f),V3(foot+d*.15f,.09f),.079f,hex(0x191F23));
      Vec2 arm=p.pos+left*(s*.22f);
      segment(V3(arm,1.33f+bob),V3(arm-d*(s*stride*.25f),.83f+bob),.075f,coat);
      DrawSphereEx(V3(arm-d*(s*stride*.25f),.79f+bob),.069f,5,7,skin);
    }
  }
  for (float layer:{1.f,.93f,.83f}) {
    float y=.041f+(1-layer)*.018f;
    Vec2 f=dirOf(w.ego.car.yaw), l{-f.y,f.x};
    Vector3 a=V3(eye+f*(2.43f*layer)+l*layer,y), b=V3(eye+f*(2.43f*layer)-l*layer,y);
    Vector3 c=V3(eye-f*(2.43f*layer)-l*layer,y), d=V3(eye-f*(2.43f*layer)+l*layer,y);
    DrawTriangle3D(a,d,c,Fade(BLACK,.28f));
    DrawTriangle3D(c,b,a,Fade(BLACK,.28f));
  }
}
}
