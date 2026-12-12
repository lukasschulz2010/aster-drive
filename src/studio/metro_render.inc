  // Draw the actual simulation lane splines, signal phases and walking agents.
  void downtown(const World& sim) {
    const auto& city=sim.city;
    auto xyz=[](Vec2 p,float y=0){ return V{p.x,y,-p.y}; };
    const Basis axis=rotation(0,0,0);
    const V upY{0,1,0}, asphalt=mix({65,70,76},{211,219,222},wx.white*.8f);
    auto nearEye=[&](V p,float radius,float maxD=220) {
      V a=camera(p);
      return a.z>-radius && a.z<maxD && fabsf(a.x)<a.z*dx+radius*1.7f;
    };
    if(sim.parking) {
      V pad{-95,-.005f,105};
      box(pad,axis,{43,.025f,24},asphalt,Road);
      for(int i=-3;i<=3;i++) {
        float z=105+i*3.2f;
        auto line=[&](float x,float w,float l,float d) {
          box({x,.035f,z+w},axis,{l,.02f,d},i?V{231,233,224}:V{255,181,79},Road);
        };
        line(-103.2f,0,.14f,3.2f);
        for(float k:{-1.55f,1.55f}) line(-100,k,6.5f,.14f);
        box({-102.9f,.085f,z},axis,{.28f,.15f,2},{211,204,179});
        if(std::abs(i)>1) vehicleAt({-100,0,z},0,0,0,0,i>0?0x234763:0xb2b4b8);
      }
    }
    // Roundabout island and the three entry aprons.
    V hub=xyz(city.nodes[12].p);
    if(nearEye(hub,20,225)) {
      for(int k=0;k<48;k++){
        V f=xyz(dirOf(k*6.2831853f/48)),g=xyz(dirOf((k+1)*6.2831853f/48));
        quad(hub+f*7,hub+g*7,hub+g*12.7f,hub+f*12.7f,asphalt,Road);
        V h=hub+upY*.04f;
        quad(h+f*7.9f,h+g*7.9f,h+g*8.05f,h+f*8.05f,{243,212,109});
      }
      cone(hub,7.6f,.26f,{169,168,156},36,0,7.48f);
      cone(hub+upY*.22f,7.37f,.24f,{98,139,74},36,0,7.32f);
      for(int d:{0,1,3}) {
        auto a=rotation(d*1.57079633f,0,0);
        box(hub+a({13.6f,-.022f,0}),a,{5.4f,.04f,8.7f},asphalt,Road);
        for(int j=0;j<5;j++) box(hub+a({15.5f,.025f,-.35f-j*.7f}),a,{.31f,.02f,.36f},{240,238,223});
      }
      cone(hub+upY*.46f,.9f,4.6f,{203,197,169},7,0,.22f);
    }
    for(int i=0;i<(int)sim.npcs.size();++i) {
      auto& n=sim.npcs[i]; if(!n.live) continue;
      auto q=sim.npcPose(i);
      V b=xyz(q.p);
      if(!nearEye(b,5)) continue;
      vehicleAt(b,q.heading,0,0,n.s,n.color);
      if(i==sim.faultCar && sim.t<sim.brakeUntil) {
        auto a=rotation(q.heading,0,0);
        for(float k:{-.63f,.63f}) box(b+a({-2.3f,.74f,k}),a,{.06f,.14f,.5f},{255,45,20},Emission);
      }
    }
    for(auto& p:sim.peds) {
      V pos=xyz(p.pos);
      if(!nearEye(pos,2,115)) continue;
      float swing=p.walking?.18f*sinf(float(sim.t)*8+p.at):0;
      auto a=rotation(atan2f(p.vel.y,p.vel.x),0,0);
      shadow(pos+upY,.38f);
      box(pos+upY*1.14f,a,{.31f,.67f,.46f},rgb(hex(p.color)));
      cone(pos+upY*1.47f,.148f,.31f,{185,130,94},6,0,.125f);
      for(float k:{-1.f,1.f}) {
        box(pos+a({swing*k,.41f,.115f*k}),a,{.17f,.8f,.17f},{36,47,61});
        box(pos+a({-swing*k,1.15f,.27f*k}),a,{.13f,.58f,.12f},rgb(hex(p.color)));
      }
    }
    for(auto& b:city.buildings) {
      V p=xyz(b.c),size{2*b.half.x,b.h,2*b.half.y};
      if(!nearEye(p,21,285)) continue;
      V wall=rgb(hex(b.color)), glass=mix({40,61,73},sky,.25f);
      bool tower=b.h>30;
      box(p+upY*(b.h*.5f),axis,size,tower?glass:wall);
      if(!nearEye(p,18,149)) continue;
      box(p+upY*b.h,axis,{size.x+.4f,.45f,size.z+.4f},{199,198,182});
      box(p+upY*(b.h+1),axis,{size.x*.35f,2,size.z*.38f},{130,135,138});
      for(int d=0;d<4;d++) {
        V normal=xyz(dirVec(d)),along=xyz(dirVec(d+1));
        float span=(d%2?b.half.x:b.half.y), dep=(d%2?b.half.y:b.half.x);
        if((eye-p).dot(normal)<dep) continue;
        V centre=p+normal*(dep+.03f);
        auto panel=[&](float x,float y,float w,float h,V color,Layer layer=Solid) {
          V q=centre+along*x+upY*y+normal*(w<.3f?.035f:0.f),r=q+along*w;
          quad(q,r,r+upY*h,q+upY*h,color,layer);
        };
        panel(-span,.03f,span*2,3.1f,glass*.72f);
        panel(-span,3.15f,span*2,.46f,mix(wall,{255,255,254},.45f));
        for(float y=4;y<b.h-1.6f;y+=3.3f) {
          if(tower) panel(-span,y,2*span,.56f,wall);
          else if(nearEye(p,18,72)) {
            for(int j=0;j<5;j++) {
              bool lit=night>.35f && random01(int(y)*123+j+int(b.h*4))>.74f;
              panel(-span+(j+.13f)*span*.4f,y,span*.29f,1.65f,lit?V{255,202,131}:glass,lit?Emission:Solid);
            }
          } else panel(-span+.4f,y,2*span-.8f,1.5f,glass);
        }
        if(nearEye(p,17,67)) for(int j=0;j<6;j++)
          panel(-span+.1f+span*.36f*j,.15f,.21f,2.95f,wall);
      }
    }
    for(int i=0;i<88;i++) {
      float x=(i<40?27.f:312.f)+random01(i+154)*43;
      float z=i<40?170+random01(i)*57:random01(i)*420-110;
      if(i>=40 && fabsf(z-160)<8) continue;
      V p{x,0,-z};
      if(!nearEye(p,6,165)) continue;
      shadow(p+upY*4,2.3f);
      box(p+upY*1.9f,axis,{.32f,3.8f,.32f},{88,72,55});
      cone(p+upY*2.5f,2.45f,3.3f,{69,105,61},7,float(i),1.74f);
      cone(p+upY*5,2.1f,2.1f,{95,134,77},7,float(i),.8f);
    }
    for(const auto& n:city.nodes) {
      if(n.gx==0 && n.gy==2) continue;
      V p=xyz(n.p);
      if(!nearEye(p,12)) continue;
      if(!((n.gx==0||n.gx==5)&&(n.gy==0||n.gy==5))) {
        V a{6.02f,0,0},b{0,0,6.02f};
        quad(p-a-b,p+a-b,p+a+b,p-a+b,asphalt,Road);
      }
    }
    for(const auto& l:city.lanes) {
      if(l.connector && l.node==12) continue;
      bool bend=l.connector && l.express && l.turn!=STRAIGHT;
      if(l.connector && !bend) continue;
      if(!nearEye(xyz(l.at(l.length*.5f).p),l.length*.55f+8,280)) continue;
      for(float t=0;t<l.length;t+=bend?4.f:16.f) {
        auto a=l.at(t),b=l.at(std::min(t+(bend?4.f:16.f),l.length));
        V p=xyz(a.p),q=xyz(b.p),r=xyz(rightOf(dirOf(a.heading))),s=xyz(rightOf(dirOf(b.heading)));
        if(!nearEye((p+q)*.5f,15,238)) continue;
        auto strip=[&](float x,float y,float h,V color,Layer layer=Road) {
          V k=upY*h;quad(p+r*x+k,p+r*y+k,q+s*y+k,q+s*x+k,color,layer);
        };
        strip(-1.77f,1.85f,0,asphalt);
        strip(-1.71f,-1.61f,.018f,{244,192,73});
        strip(1.48f,1.59f,.019f,{231,230,211});
        if(!l.express) {
          strip(1.81f,4.77f,.115f,{184,181,171},Ground);
          strip(1.8f,2.02f,.13f,{218,212,195});
          quad(p+r*1.81f,q+s*1.81f,q+s*1.81f+upY*.12f,p+r*1.81f+upY*.12f,{129,126,123});
        } else {
          strip(1.76f,3.2f,0,asphalt*.8f);
          if(nearEye(p,10,110)) {
            box(p+r*3+upY*.46f,axis,{.13f,.9f,.12f},{98,103,107});
            V u=p+r*3+upY*.51f,v=q+s*3+upY*.51f;
            quad(u,v,v+upY*.25f,u+upY*.25f,{166,177,184});
          }
        }
      }
      if(l.connector) continue;
      auto end=l.pts.back();
      V p=xyz(end.p);
      if(l.signal<0 || !nearEye(p,12,150)) continue;
      Basis a=rotation(end.heading,0,0);
      V pole=p+a({1.6f,0,2.53f});
      box(pole+upY*2.6f,a,{.145f,5.2f,.145f},{70,77,78});
      box(pole+a({0,5.1f,-1.34f}),a,{.135f,.13f,2.84f},{76,79,77});
      V housing=pole+a({0,4.4f,-2.6f});
      box(housing,a,{.48f,1.47f,.62f},{30,35,40});
      Light phase=city.lightAt(int(&l-city.lanes.data()),sim.t);
      for(int j=0;j<3;j++) {
        V col=j==0?V{39,255,145}:j==1?V{255,181,42}:V{255,44,26};
        bool on=int(phase)==j;
        box(housing+a({-.255f,(j-1)*.445f,0}),a,{.055f,.337f,.347f},on?col:col*.13f,on?Emission:Solid);
      }
      box(p+a({-.26f,.018f,0}),a,{.32f,.02f,3.42f},{230,229,217},Road);
      if(!l.express && std::abs(p.x-120)<130 && std::abs(p.z+120)<130)
        for(int j=0;j<5;++j) box(p+a({1.13f,.014f,j*.7f-1.4f}),a,{1.68f,.02f,.39f},{218,217,207},Road);
    }
    V base{subject.x,-.06f,subject.z},r{330,0,0},s{0,0,330};
    quad(base-r-s,base+r-s,base+r+s,base-r+s,mix({101,132,81},{223,229,233},wx.white),Ground);
  }
