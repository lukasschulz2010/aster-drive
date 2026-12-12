#include "math3.hpp"
#include "fit.hpp"
#include "rlgl.h"

namespace studio {
namespace {
struct Source { V p, normal; int group, material; };
#include "aster.inc"
constexpr V palette[] = {{249,72,15},{23,47,66},{25,31,39},{255,38,10},
                         {182,198,210},{231,251,255},{255,145,45},{19,22,29}};

Color finish(int m, V n, V view, float h, float light, bool braking, V paint) {
  if (m==3) return braking ? Color{255,104,62,255} : Color{222,26,12,255};
  if (m==5 || m==6) return palette[m].rgb();
  n = n.unit();
  view = view.unit();
  float ndv = n.dot(view);
  if (ndv<0) n=n*(-1), ndv=-ndv;
  V r=n*(2*ndv)-view;
  float key=sat(n.dot({-.45f,.82f,-.35f}));
  float edge=sq(sq(1-ndv));
  V color=(m==0 ? paint : palette[m])*(.5f+.38f*key+.18f*n.y+edge*.22f);
  constexpr float gloss[]={.86f,1.14f,.15f,0,1.25f,0,0,.055f};
  float bands=78*expf(-sq((r.y-.21f)*19))+57*expf(-sq((r.y-.85f)*14));
  float sun=140*expf(-sq((1-r.dot({-.45f,.82f,-.35f}))*16));
  color=color+V{.79f,.9f,1}*((bands+sun+sat(r.y)*45+edge*76)*gloss[m]);
  if (m==0) color=color+paint*.25f*sat(r.x)*sat(.8f-r.y);
  return (color*((.52f+.48f*sat(h*2.7f))*(.32f+.68f*light))).rgb();
}
}
void Wheels::advance(float dt, const Telemetry* t, float speed) {
  Fit f=t?fit(t->car):Fit{};
  for (int i=0;i<4;++i) spin[i]=std::remainder(spin[i]-dt*(t?t->wheelSpeed[i]:speed)/f.radii[i/2], 2*PI);
}
Pose pose(const DynCarBox& dyn) {
  Pose a{};
  float c[3];
  dyn.pose(c,a.yaw,a.pitch,a.roll);
  a.centre=at3(c[0],c[1],c[2]);
  return a;
}
Camera3D tracking(const CourseWorld& w, float angle, float distance, float height, float lead, float fov) {
  Pose p=pose(w.dyn);
  V origin=v(p.centre);
  Basis car=rotation(p.yaw,p.pitch,0);
  V eye=origin+car({-distance*cosf(angle),height,distance*sinf(angle)});
  if (w.course && w.course->at(w.s).zone & Z_TUNNEL) {
    eye=origin+car({-6.9f,1.4f,0});
  } else if(w.course) eye.y=std::max(eye.y,float(w.course->height(eye.x,-eye.z))+.65f);
  return {eye.vec(), (origin+car({lead,.23f,0})).vec(), {0,1,0}, fov, CAMERA_PERSPECTIVE};
}
void Batch::car(Pose pose, Vector3 eye, const Wheels& wheels, const Telemetry* t, float steer, float daylight, unsigned paint) {
  V enamel=rgb(hex(paint));
  const Basis body=rotation(pose.yaw,pose.pitch,pose.roll);
  Fit f=t?fit(t->car):Fit{};
  // The mesh sits on top of the raised road skin, relative to the sprung mass.
  float rest=f.rest-.025f;
  Basis part[5]{rotation(0,0,0)};
  V pivot[5]{};
  for (int i=1;i<5;++i) {
    part[i]=rotation(i<=2?steer:0,wheels.spin[i-1],0);
    pivot[i]=pivots[i];
    float radius=f.radii[(i-1)/2];
    pivot[i].y=radius;
    part[i].x=part[i].x*(radius/.33f);
    part[i].y=part[i].y*(radius/.33f);
    if (t) pivot[i].y+=std::clamp(t->suspension[i-1],-.13f,.13f);
  }
  thread_local std::vector<Vertex> indexed(std::size(model));
  for (size_t i=0;i<std::size(model);++i) {
    auto& a=model[i];
    V local=pivot[a.group]+part[a.group](a.p);
    V point=v(pose.centre)+body(local-V{0,rest,0});
    V n=body(part[a.group](a.normal));
    indexed[i]={point.vec(),finish(a.material,n,v(eye)-point,local.y,daylight,t&&t->brake>.08f,enamel)};
  }
  points.resize(std::size(faces));
  for (size_t i=0;i<std::size(faces);++i) points[i]=indexed[faces[i]];
  // Flush inserts on the rear fascia, drawn with the body to follow its suspension.
  auto panel=[&](float x,float y,float z,float w,float h,Color k) {
    for (int i:{0,1,3,0,3,2}) {
      V q{x,y-rest+((i&1)?.5f:-.5f)*h,z+((i&2)?.5f:-.5f)*w};
      points.push_back({(v(pose.centre)+body(q)).vec(),k});
    }
  };
  Color frame=hex(0x151B22);
  panel(-2.340f,.784f,0,1.53f,.115f,frame);
  panel(-2.345f,.789f,0,1.44f,.018f,hex(0xFD371D));
  panel(-2.338f,.566f,0,.548f,.188f,frame);
  panel(-2.344f,.566f,0,.488f,.142f,shade(hex(0xEFE9DC),.5f+.5f*daylight));
  // Seven small 3 x 5 glyphs, ordered left to right when seen from behind.
  const int plate[7][5]={{2,5,7,5,5},{7,4,7,1,7},{7,2,2,2,2},{7,4,6,4,7},
                         {6,5,6,5,5},{7,5,5,5,7},{2,6,2,2,7}};
  for(int j=0;j<7;j++) for(int row=0;row<5;row++) for(int col=0;col<3;col++)
    if(plate[j][row]&(4>>col)) panel(-2.346f,.566f+(2-row)*.017f,(j-3)*.058f+(col-1)*.014f,.015f,.018f,frame);
  for(float sign:{-1.f,1.f}) {
    panel(-2.346f,.795f,sign*.555f,.34f,.042f,t&&t->brake>.08f?hex(0xFFF4AD):hex(0xFF5534));
    panel(-2.344f,.349f,sign*.605f,.206f,.087f,shade(hex(0xA3A8AD),.6f+.4f*daylight));
    panel(-2.346f,.349f,sign*.605f,.175f,.060f,hex(0x090F16));
    panel(-2.345f,.431f,sign*.701f,.115f,.026f,hex(0xE53920));
  }
}
void Batch::draw() const {
  rlDrawRenderBatchActive();
  rlDisableBackfaceCulling();
  rlBegin(RL_TRIANGLES);
  for (auto& a:points) {
    rlColor4ub(a.color.r,a.color.g,a.color.b,255);
    rlVertex3f(a.p.x,a.p.y,a.p.z);
  }
  rlEnd();
  rlDrawRenderBatchActive();
  rlEnableBackfaceCulling();
}
}  // namespace studio
