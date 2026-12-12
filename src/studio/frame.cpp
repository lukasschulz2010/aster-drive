// Shared software path for viewing and recording. WASM camera captures use this path.
// Depth and world-anchored shading use reciprocal view distance. All sizes are metres.
#include "math3.hpp"
#include "world.hpp"

namespace studio {
namespace {
unsigned hash(unsigned x) {
  x ^= x>>16; x *= 0x7feb352du; x ^= x>>15; x *= 0x846ca68bu;
  return x^(x>>16);
}
float random01(unsigned seed) { return (hash(seed)&65535)/65535.f; }
float grain(float x, float z) {
  return random01(unsigned(int(floorf(x)))*3533u+unsigned(int(floorf(z)))*19891u)-.5f;
}
struct Point { V p, col; };
enum Layer { Solid, Ground, Road, Vehicle, Emission };
struct Artist {
  Frame& frame;
  const CourseWorld& world;
  const World* town;
  Weather wx;
  int W,H;
  float scale,dx,dy,haze;
  V eye,front,right,up,sky,zenith,subject,forward;
  float night;
  // Orthographic sun-space height map, centred on the camera subject.
  static constexpr int tile=512;
  std::vector<float> shadows;
  V sun;
  Artist(Frame& frame, const CourseWorld& w, Camera3D cam,const World* metro)
    : frame(frame),world(w),town(metro),wx(metro?metro->weather:w.weatherHere()),W(frame.width),H(frame.height),
      scale(.5f*H/tanf(cam.fovy*DEG2RAD*.5f)),dx(.5f*W/scale),dy(.5f*H/scale),
      haze(.004f+wx.fog*.045f+wx.rain*.002f),eye(v(cam.position)),front((v(cam.target)-eye).unit()),
      right(front.cross(v(cam.up)).unit()),up(right.cross(front)),shadows(tile*tile,-10000.f) {
    auto p=pose(w.dyn);
    subject=v(p.centre);
    forward=rotation(p.yaw,p.pitch,0).x;
    night=1-wx.daylight;
    sky=mix(mix({248,228,195},{190,206,219},wx.rain+wx.white*.8f+wx.fog),{24,34,58},night);
    zenith=mix(mix({74,146,198},{92,113,132},wx.rain+wx.fog),{5,11,23},night);
    sun={-.55f,1,-.44f};
  }
  void background() {
    // A distant ridgeline beyond the 320 m terrain mesh, fixed to the horizon.
    for(int x=0;x<W;x++) {
      V ray=front+right*((x+.5f-W*.5f)/scale);
      float a=atan2f(ray.x,ray.z);
      float peak=.085f+.045f*sinf(5*a)+.027f*sinf(17*a)+.009f*sinf(41*a)+.005f*sinf(109*a)+.0016f*sinf(199*a);
      float ridge=.044f+.024f*cosf(7*a)+.017f*sinf(23*a)+.005f*sinf(83*a);
      if (town || world.course->spec.kind!=CourseKind::Mountain) peak*=.5f,ridge*=.4f;
      for (int y=0;y<H;y++) {
        V r=(ray+up*((H*.5f-y-.5f)/scale)).unit();
        float h=r.y;
        V c=mix(sky,zenith,1-expf(-4.3f*std::max(0.f,h)));
        float glow=sat(r.dot({-.72f,.24f,-.65f}));
        c=c+V{66,42,21}*(sq(sq(sq(glow)))*wx.daylight*(1-wx.rain));
        if (h<peak) c=mix(sky,V{117,150,164}*(.25f+.75f*wx.daylight),.51f*(1-wx.fog));
        if (h<ridge) c=mix(sky,V{75,112,123}*(.25f+.75f*wx.daylight),.60f*(1-wx.fog));
        frame.pixels[y*W+x]=c.rgb();
      }
    }
  }
  // Project an occluder onto a horizontal light-space grid. The depth test keeps
  // shadows off roofs, bridge decks and hills above the occluder.
  void shadow(V p,float radius) {
    float x=tile*.5f+(p.x-subject.x-(p.y-subject.y)*sun.x)*4;
    float y=tile*.5f+(p.z-subject.z-(p.y-subject.y)*sun.z)*4;
    float r=radius*4;
    for(int j=std::max(0,int(y-r));j<=std::min(tile-1,int(y+r));j++) {
      for(int i=std::max(0,int(x-r));i<=std::min(tile-1,int(x+r));i++) {
        if(sq(i-x)+sq(j-y)<r*r) shadows[j*tile+i]=std::max(shadows[j*tile+i],p.y);
      }
    }
  }
  float occlusion(V p) const {
    float x=tile*.5f+(p.x-subject.x-(p.y-subject.y)*sun.x)*4;
    float z=tile*.5f+(p.z-subject.z-(p.y-subject.y)*sun.z)*4;
    if(x<0||x>=tile-1||z<0||z>=tile-1) return 0;
    int i=int(x), j=int(z), id=j*tile+i;
    float a=x-i,b=z-j;
    auto tap=[&](int k){return sat((shadows[k]-p.y)*3);};
    return (1-b)*((1-a)*tap(id)+a*tap(id+1))+b*((1-a)*tap(id+tile)+a*tap(id+tile+1));
  }
  V surface(V color,V p,float depth,Layer layer) const {
    if(layer==Vehicle) return color;
    if(layer==Ground||layer==Road) {
      float detail=sat(1-depth*.014f);
      if(detail>0) {
        float noise=grain(p.x*24,p.z*24)*.174f+grain(p.x*4,p.z*4)*.053f+grain(p.x,p.z)*.028f;
        color=color*(1+detail*noise);
      }
      if(layer==Road && wx.wetness>.05f && color.x<165 && color.y<165) {
        float ripples=.45f+.21f*sinf(p.z*1.7f+p.x*.34f)+.18f*sinf(p.x*2.5f+p.z*.8f);
        float grazing=sat(1-std::abs(p.y-eye.y)/depth);
        color=mix(color,sky,.58f*wx.wetness*sq(sq(grazing))*ripples);
      }
      color=color*(1-.46f*occlusion(p)*(.45f+.55f*wx.daylight));
      V d=p-subject;
      if(d.dot(d)<48) {
        float along=forward.dot(d), lateral=d.z*forward.x-d.x*forward.z;
        float shade=sat((2.84f-fabsf(along))*1.5f)*sat((1.38f-fabsf(lateral))*2.1f);
        color=color*(1-.66f*shade*sat(2.f+d.y));
        if(wx.wetness>.1f && along < -2.1f)
          color=color+V{105,9,1}*(wx.wetness*sat(1-4*fabsf(fabsf(lateral)-.64f))*sat((6+along)*.31f));
      }
    }
    if(layer!=Emission) {
      float light=.16f+.84f*wx.daylight;
      if(night>.1f) {
        V d=p-subject;
        float s=d.dot(forward);
        float offset=d.x*forward.z-d.z*forward.x;
        if(s>1.7f) light+=night*sat(2.f-fabsf(offset)/(.19f*s+.8f))/(1+sq(s/32));
      }
      color=color*std::min(light,1.f);
    }
    float fog=1-expf(-std::max(0.f,depth-6)*haze);
    return mix(color,sky,fog);
  }
  V camera(V p) const {
    V delta=p-eye;
    return {delta.dot(right),delta.dot(up),delta.dot(front)};
  }
  void raster(Point a,Point b,Point c,Layer layer) {
    auto project=[&](V p) {float iz=1/p.z; return V{W*.5f+scale*p.x*iz,H*.5f-scale*p.y*iz,iz};};
    V A=project(a.p),B=project(b.p),C=project(c.p);
    float area=(B.x-A.x)*(C.y-A.y)-(C.x-A.x)*(B.y-A.y);
    if(fabsf(area)<.005f) return;
    int x0=std::max(0,int(std::min({A.x,B.x,C.x}))),x1=std::min(W-1,int(std::max({A.x,B.x,C.x})));
    int y0=std::max(0,int(std::min({A.y,B.y,C.y}))),y1=std::min(H-1,int(std::max({A.y,B.y,C.y})));
    float inv=1/area;
    V ac=a.col*A.z,bc=b.col*B.z,cc=c.col*C.z;
    for(int y=y0;y<=y1;y++) {
      float ry=y+.5f-A.y;
      for(int x=x0;x<=x1;x++) {
        float rx=x+.5f-A.x;
        float u=(rx*(C.y-A.y)-ry*(C.x-A.x))*inv;
        float v=(ry*(B.x-A.x)-rx*(B.y-A.y))*inv;
        float w=1-u-v;
        if(u<-.00001f||v<-.00001f||w<-.00001f) continue;
        float iz=w*A.z+u*B.z+v*C.z;
        int i=y*W+x;
        if(iz<=frame.depth[i]) continue;
        frame.depth[i]=iz;
        float depth=1/iz;
        V col=(ac*w+bc*u+cc*v)*depth;
        V p=eye+(front+right*((x+.5f-W*.5f)/scale)+up*((H*.5f-y-.5f)/scale))*depth;
        frame.pixels[i]=surface(col,p,depth,layer).rgb();
      }
    }
  }
  void triangle(Point a,Point b,Point c,Layer layer) {
    constexpr float near=.115f;
    if(std::max({a.p.z,b.p.z,c.p.z})<near) return;
    for(float side:{-1.f,1.f}) {
      if(a.p.x*side>a.p.z*dx&&b.p.x*side>b.p.z*dx&&c.p.x*side>c.p.z*dx) return;
      if(a.p.y*side>a.p.z*dy&&b.p.y*side>b.p.z*dy&&c.p.y*side>c.p.z*dy) return;
    }
    if(std::min({a.p.z,b.p.z,c.p.z})>=near) return raster(a,b,c,layer);
    Point poly[4],prev=c;
    int n=0;
    for(auto q:{a,b,c}) {
      if((prev.p.z>=near)!=(q.p.z>=near)) {
        float t=(near-prev.p.z)/(q.p.z-prev.p.z);
        poly[n++]={mix(prev.p,q.p,t),mix(prev.col,q.col,t)};
      }
      if(q.p.z>=near) poly[n++]=q;
      prev=q;
    }
    for(int i=2;i<n;i++) raster(poly[0],poly[i-1],poly[i],layer);
  }
  void tri(V a,V b,V c,V color,Layer layer=Solid) {
    triangle({camera(a),color},{camera(b),color},{camera(c),color},layer);
  }
  void quad(V a,V b,V c,V d,V color,Layer layer=Solid) {
    tri(a,b,c,color,layer); tri(c,d,a,color,layer);
  }
  void meshes(const std::vector<Mesh>& list,const std::vector<BoundingBox>& boxes,Layer layer) {
    std::vector<Point> buffer;
    for(size_t k=0;k<list.size();k++) {
      V lo=v(boxes[k].min)-eye,hi=v(boxes[k].max)-eye;
      float x=std::max({lo.x,0.f,-hi.x}),z=std::max({lo.z,0.f,-hi.z});
      if(sq(x)+sq(z)>sq(350)) continue;
      auto& m=list[k];
      buffer.resize(m.vertexCount);
      for(int i=0;i<m.vertexCount;i++) {
        auto p=m.vertices+i*3;
        auto c=m.colors+i*4;
        V color{float(c[0]),float(c[1]),float(c[2])};
        if(color.y>color.x*1.08f && color.y>color.z*1.2f) {
          float l=.9f+.10f*sinf(.21f*p[0]+.31f*p[2])+.065f*cosf(p[2]*.9f-p[0]*.37f);
          color={color.x*l*.93f,color.y*l*.89f,color.z*l*.84f};
        }
        buffer[i]={camera({p[0],p[1],p[2]}),color};
      }
      for(int i=0;i<m.triangleCount*3;i+=3) {
        auto index=[&](int j){return m.indices?m.indices[j]:j;};
        triangle(buffer[index(i)],buffer[index(i+1)],buffer[index(i+2)],layer);
      }
    }
  }
  void box(V pos,Basis axis,V size,V col,Layer layer=Solid) {
    V p[8];
    for(int i=0;i<8;i++) p[i]=pos+axis({(i&1?.5f:-.5f)*size.x,(i&2?.5f:-.5f)*size.y,(i&4?.5f:-.5f)*size.z});
    quad(p[0],p[1],p[3],p[2],col*.82f,layer); quad(p[4],p[5],p[7],p[6],col*.65f,layer);
    quad(p[0],p[4],p[6],p[2],col*.78f,layer); quad(p[1],p[5],p[7],p[3],col*.92f,layer);
    quad(p[2],p[3],p[7],p[6],col,layer); quad(p[0],p[1],p[5],p[4],col*.35f,layer);
  }
  void cone(V pos,float radius,float h,V color,int n,float phase=0, float top=0) {
    V tip=pos+V{0,h,0};
    for(int j=0;j<n;j++) {
      float a=phase+j*2*PI/n,b=a+2*PI/n;
      V d{cosf(a),0,sinf(a)},e{cosf(b),0,sinf(b)};
      float factor=.69f+.38f*sat((d+e).dot(sun)*.72f+.22f);
      if(top>0) quad(pos+d*radius,pos+e*radius,tip+e*top,tip+d*top,color*factor);
      else tri(pos+d*radius,pos+e*radius,tip,color*factor);
    }
  }
  void trees() {
    // Decorative groves are regenerated from station hashes. They never enter the
    // course RNG, physics or the observation cameras. Keep other hairpins clear.
    const Course& c=*world.course;
    std::vector<Tree> forest=c.trees;
    int begin=std::max(0,(int(world.s)-265)/4*4),end=std::min(int(c.pts.size()),int(world.s)+280);
    for(int i=begin;i<end;i+=4) {
      auto& p=c.pts[i];
      if(p.zone&(Z_BRIDGE|Z_TUNNEL)) continue;
      for(int side:{-1,1}) {
        for(int n=0;n<5;n++) {
          unsigned seed=unsigned(i*43+n+(side>0?16:0))+unsigned(c.spec.seed*65537);
          float phase=sinf(i*.037f+side*1.7f);
          if(random01(seed)>.61f+.36f*phase) continue;
          float l=side>0?p.edgeL+p.shoulder:p.edgeR-p.shoulder;
          l+=side*(4.3f+n*6.6f+5.f*random01(seed+101));
          float d=3.9f*random01(seed+113);
          Vec2 pos{p.x-l*sinf(p.heading)+d*cosf(p.heading),p.y+l*cosf(p.heading)+d*sinf(p.heading)};
          int j;
          float lat;
          if(c.nearest(pos.x,pos.y,j,lat,40)) {
            auto& q=c.pts[j];
            if(lat<q.edgeL+q.shoulder+3.9f && lat>q.edgeR-q.shoulder-3.9f) continue;
          }
          float h=4.5f+9.f*random01(seed+147);
          forest.push_back({pos,h*.036f,h});
        }
      }
    }
    for(auto& tree:forest) {
      float dist2=sq(tree.p.x-eye.x)+sq(tree.p.y+eye.z);
      if(dist2>sq(245)) continue;
      V root=v(at3(tree.p.x,tree.p.y,world.course->height(tree.p.x,tree.p.y)));
      float h=tree.h;
      if(dist2<sq(85)) for(int i=0;i<6;i++) shadow(root+V{0,h*(.28f+i*.12f),0},h*(.19f-i*.028f));
      V screen=camera(root);
      if(screen.z < -h || fabsf(screen.x)>screen.z*dx+h) continue;
      int layers=dist2<sq(70)?5:dist2<sq(135)?3:1;
      int sides=layers==5?9:6;
      float k=random01(unsigned(int(tree.p.x*951+tree.p.y*913)));
      V pine=mix({26,67,61},{77,107,56},k);
      cone(root-V{0,.4f,0},tree.r*.58f,h*.55f+.4f,{80,58,42},5,0,tree.r*.44f);
      for(int j=0;j<layers;j++) {
        float f=float(j)/layers;
        V base=root+V{0,h*(.19f+.69f*f),0};
        V leaf=mix(pine*(.82f+.41f*f),{209,226,233},wx.white*(.62f+.42f*f));
        float radius=h*(.17f+.056f*k)*(1-.79f*f),height=h*std::min(.81f-.69f*f,.18f+.63f/layers);
        cone(base,radius,height,leaf,sides,k*7+j);
        if(layers==5 && dist2<sq(55)) {
          for(int u=0;u<7;u++) {
            float a=2*PI*u/7+j+k;
            V d{cosf(a),0,sinf(a)},side{d.z,0,-d.x};
            V twig=base+d*(radius*(1.05f+.14f*sinf(7*a+j)))-V{0,radius*.18f,0};
            V tip=base+d*radius*.46f+V{0,height*.64f,0};
            V col=leaf*(.64f+.48f*sat(d.dot(sun)+.25f));
            tri(twig,base+(d+side*.38f)*radius*.8f,tip,col);
            tri(twig,base+(d-side*.38f)*radius*.8f,tip,col*.84f);
          }
        }
      }
    }
  }
  void roadside() {
    const Course& c=*world.course;
    int begin=std::max(0,int(world.s)-160),end=std::min(int(c.pts.size()),int(world.s)+190);
    for(int i=begin;i<end;i++) {
      auto& p=c.pts[i];
      Basis axis=rotation(p.heading,0,0);
      if(p.zone&Z_TUNNEL) {
        if(!(i%20)) box(v(at3(p.x,p.y,p.z+5.92f)),axis,{1.65f,.09f,.35f},{255,232,175},Emission);
        continue;
      }
      if(p.zone&Z_BRIDGE) continue;
      for(float side:{1.f,-1.f}) {
        auto offset=[&](float gap,float shift) {
          float l=side>0?p.edgeL+p.shoulder+gap:p.edgeR-p.shoulder-gap;
          V a=v(at3(p.x,p.y,0))+axis({shift,0,-l});
          a.y=c.height(a.x,-a.z);
          return a;
        };
        if(!(i%24) && p.lanes>0) {
          V a=offset(.33f,0);
          box(a+V{0,.45f,0},axis,{.12f,1.12f,.14f},{230,226,211});
          box(a+V{0,.79f,0},axis,{.13f,.24f,.15f},{30,35,37});
          box(a+V{0,.79f,0},axis,{.14f,.07f,.09f},{255,166,70},Emission);
        }
        if(fabsf(p.s-world.s)>56 || wx.white>.12f) continue;
        // Deterministic blades, anchored to course stations on both verges.
        for(int n=0;n<20;n++) {
          unsigned seed=unsigned(i*53+n+(side>0?25:0));
          float a=random01(seed),b=random01(seed+8192);
          V root=offset(.34f+5*sq(b),a);
          float cluster=sinf(i*.41f+side*2+b*5)*.35f+.59f;
          V green=mix({58,88,44},{176,159,74},a*.54f+cluster*.39f);
          for(int j=-1;j<=1;j++) {
            V d=axis.x*(.024f+.008f*j)+axis.z*(j*.024f);
            tri(root-d,root+d,root+V{j*.09f,(.075f+b*.28f)*cluster,(a-.5f)*.22f},green*(.9f+.12f*j));
          }
        }
      }
    }
    for(auto& k:c.cones) {
      if(sq(k.p.x-eye.x)+sq(k.p.y+eye.z)>sq(200)) continue;
      V b=v(at3(k.p.x,k.p.y,c.height(k.p.x,k.p.y)));
      cone(b,.195f,.75f,{252,82,14},8);
      cone(b+V{0,.32f,0},.12f,.12f,{242,238,218},8,0,.09f);
    }
    auto disc=[&](V p,float radius,V color) {
      for(int j=0;j<24;j++) {
        auto pt=[&](float a){return p+V{cosf(a)*radius,0,sinf(a)*radius};};
        tri(p,pt(j*PI/12),pt((j+1)*PI/12),color);
      }
    };
    for(auto& k:c.water) disc(v(at3(k.p.x,k.p.y,k.level)),k.r,mix({44,101,128},sky,.25f));
    for(auto& k:c.holes) {
      int i; float lat;
      if(!c.nearest(k.p.x,k.p.y,i,lat)) continue;
      auto& p=c.pts[i];
      disc(v(at3(k.p.x,k.p.y,p.z+p.cross*lat+.037f)),k.r,{33,35,35});
    }
  }
  void renderBody(const Batch& body,Layer layer) {
    auto point=[&](size_t i) {auto& a=body.points[i];return Point{camera(v(a.p)),rgb(a.color)};};
    for(size_t i=0;i<body.points.size();i+=3) triangle(point(i),point(i+1),point(i+2),layer);
  }
  void traffic() {
    for(auto& npc:world.traffic) {
      if(!npc.live) continue;
      float q[4]; world.poseOf(npc,q);
      V base=v(at3(q[0],q[1],q[2]));
      if((base-eye).dot(base-eye)>sq(220)) continue;
      CoursePoint road=world.course->at(npc.s);
      vehicleAt(base,q[3],atanf(road.grade)*npc.dir,-atanf(road.cross)*npc.dir,npc.dir*npc.s,npc.color);
    }
  }
  void vehicleAt(V base,float yaw,float pitch,float roll,float travel,unsigned paint) {
      Basis axes=rotation(yaw,pitch,roll);
      for(float x:{-1.3f,0.f,1.3f}) shadow(base+axes({x,.8f,0}),1.16f);
      V at=camera(base);
      if(at.z < -3 || fabsf(at.x)>at.z*dx+4) return;
      if((base-eye).dot(base-eye)<sq(48)) {
        Wheels wheels;
        wheels.spin.fill(-travel/.33f);
        Pose npcPose{(base+axes.y*.56f).vec(),yaw,pitch,roll};
        frame.traffic.car(npcPose,eye.vec(),wheels,nullptr,0,wx.daylight,paint);
        renderBody(frame.traffic,Vehicle);
        return;
      }
      V color=rgb(hex(paint));
      auto part=[&](V c,V size,V col,Layer layer=Solid){box(base+axes(c),axes,size,col,layer);};
      part({0,.55f,0},{4.57f,.72f,1.84f},color);
      part({-.16f,1.15f,0},{2.55f,.54f,1.53f},{36,54,66});
      part({-.16f,1.45f,0},{2.5f,.08f,1.56f},color);
      for(float side:{1.f,-1.f}) {
        part({-2.295f,.69f,side*.62f},{.04f,.16f,.43f},{244,48,18},Emission);
        part({2.295f,.69f,side*.62f},{.04f,.17f,.45f},{255,246,205},Emission);
        for(float x:{1.49f,-1.38f}) part({x,.35f,side*.815f},{.65f,.66f,.24f},{24,24,27});
      }
  }
#include "metro_render.inc"
  void draw(const CourseScene& scene,const Wheels& wheels,bool showCar) {
    background();
    Pose p=pose(world.dyn);
    Basis axes=rotation(p.yaw,p.pitch,p.roll);
    for(float x:{-1.65f,-.9f,0.f,.9f,1.65f}) shadow(subject+axes({x,0,0}),.96f);
    shadow(subject+V{0,.69f,0},1.06f);
    if(showCar) {
      auto& car=frame.vehicle;
      auto& t=world.dyn.telemetry();
      car.car(p,eye.vec(),wheels,&t,t.steer,wx.daylight);
      renderBody(car,Vehicle);
    }
    if(town) downtown(*town);
    else {
    traffic();
    trees();
    roadside();
    meshes(scene.road,scene.roadBox,Road);
    meshes(scene.ground,scene.groundBox,Ground);
    }
    if(wx.wetness>.35f && showCar && world.car.v>4) {
      // Reconstruct a short wake from the current velocity and the fixed-step clock.
      float density=sat((world.car.v-4)/16)*wx.wetness;
      for(int i=0;i<420;i++) {
        float life=fmodf(float(world.t)*2.5f+random01(i),1.f);
        V drop=subject+axes({-1.55f-world.car.v*.30f*life,-.49f+life*(1-life)*random01(i+600)*1.5f,
                            (i%2?1.f:-1.f)*(.78f+life*(random01(i+900)-.32f)*1.1f)});
        V q=camera(drop);
        if(q.z<.5f) continue;
        int x=int(W*.5f+scale*q.x/q.z),y=int(H*.5f-scale*q.y/q.z);
        if(x<0||y<0||x>=W||y>=H||frame.depth[y*W+x]>1/q.z) continue;
        frame.pixels[y*W+x]=mix(rgb(frame.pixels[y*W+x]),sky,density*.48f*(1-life)).rgb();
      }
    }
    if(wx.rain>0) {
      unsigned tick=unsigned(world.t/CourseWorld::DT);
      for(unsigned i=0;i<unsigned(W*H*wx.rain/970);i++) {
        unsigned base=hash(i);
        int x=int((base-3*tick)%W),y=int((hash(base)+17*tick)%H);
        for(int j=0;j<H/65;j++) {
          int idx=(y+j)%H*W+(W+x-j/6)%W;
          frame.pixels[idx]=mix(rgb(frame.pixels[idx]),{202,220,229},.22f).rgb();
        }
      }
    }
  }
};
}
void Frame::render(int w,int h,const CourseWorld& world,const CourseScene& scene,
                   const Camera3D& cam,const Wheels& wheels,bool ego,const World* town) {
  width=w; height=h;
  pixels.resize(w*h);
  depth.assign(w*h,0.f);
  Artist(*this,world,cam,town).draw(scene,wheels,ego);
}
}  // namespace studio
