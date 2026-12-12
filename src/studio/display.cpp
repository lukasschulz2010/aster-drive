#include "display.hpp"
#include <algorithm>
#include <cmath>
#include <string>

namespace studio {
void Display::input() {
  float dx=IsMouseButtonDown(MOUSE_BUTTON_LEFT)?GetMouseDelta().x*.006f:0;
  float zoom=GetMouseWheelMove();
  if(IsKeyDown(KEY_LEFT_BRACKET)) dx-=GetFrameTime();
  if(IsKeyDown(KEY_RIGHT_BRACKET)) dx+=GetFrameTime();
  if(IsKeyDown(KEY_PAGE_UP)) zoom+=GetFrameTime()*3;
  if(IsKeyDown(KEY_PAGE_DOWN)) zoom-=GetFrameTime()*3;
  if(dx || zoom) {
    azimuth=std::remainder(azimuth+dx,2.f*PI);
    distance=std::clamp(distance-zoom*.6f,5.f,17.f);
    last=-1;
  }
}
void Display::draw(const CourseWorld& w,const CourseScene& scene,Camera3D cam,
                   const Wheels& wheels,int view) {
  int W=GetScreenWidth(),H=GetScreenHeight();
  if(W<1 || H<1) return;
  float scale=std::min({1.f,960.f/W,720.f/H});
  int width=std::max(1,int(W*scale)),height=std::max(1,int(H*scale));
  if(texture.width!=width || texture.height!=height) unload();
  // The world advances at 20 Hz. Reuse the previous image in between physics ticks.
  if(last!=w.t || !texture.id) {
    if(view==0) cam=tracking(w,azimuth,distance,1.87f,.85f,38);
    if(view==1) cam=courseCamera(w,57);
    if(view==3) cam=tracking(w,2.62f,7.9f,1.35f,-.2f,35);
    if(view==4) cam=tracking(w,-.55f,15,9,5,41);
    frame.render(width,height,w,scene,cam,wheels,view!=1);
    if(texture.id) UpdateTexture(texture,frame.pixels.data());
    else {
      Image img{frame.pixels.data(),width,height,1,PIXELFORMAT_UNCOMPRESSED_R8G8B8A8};
      texture=LoadTextureFromImage(img);
      SetTextureFilter(texture,TEXTURE_FILTER_BILINEAR);
    }
    last=w.t;
  }
  DrawTexturePro(texture,{0,0,float(width),float(height)},{0,0,float(W),float(H)},{0,0},0,WHITE);
}
void Display::unload() {
  if(texture.id) UnloadTexture(texture);
  texture={};
  last=-1;
}

void compact(const char* driver,const char* view,const char* weather,float speed,
             float progress,int events,int rate,bool paused,const Telemetry* t,bool cockpit) {
  const int w=GetScreenWidth(),h=GetScreenHeight();
  Color dark=hex(0x0A1016,213),secondary=hex(0xC3CDD6),accent=hex(0xFF854F);
  auto panel=[&](int x,int y,int width,int height){
    DrawRectangleRounded({float(x),float(y),float(width),float(height)},.29f,7,dark);
  };
  const std::string info=TextFormat("%s   /   %s   /   %s    %dx",driver,view,weather,rate);
  int tw=MeasureText(info.c_str(),17);
  if(w>=tw+62) {
    panel(18,18,tw+40,38);
    DrawCircle(34,37,4,paused?accent:hex(0x71E1B4));
    DrawText(info.c_str(),47,29,17,WHITE);
  }
  if(paused || events) {
    std::string text=TextFormat("%s  %d events",paused?"PAUSED":"",events);
    panel(18,63,MeasureText(text.c_str(),16)+28,32);
    DrawText(text.c_str(),30,72,16,accent);
  }
  if(cockpit && t && w>=600) {
    // This instrument surface is screen space. The driver's camera never sees it.
    float cx=w*.5f,cy=h+93.f;
    DrawRing({cx,cy},172,191,180,360,72,hex(0x152029));
    float a=t->steer*6.f;
    DrawCircleV({cx+181*sinf(a),cy-181*cosf(a)},7,accent);
  }
  if(h<205) return;
  int x=18,y=h-103;
  panel(x,y,206,83);
  DrawText(TextFormat("%03d",int(std::abs(speed)*3.6f+.5f)),x+14,y+10,42,WHITE);
  DrawText("km/h",x+106,y+28,16,secondary);
  if(t) {
    DrawText(TextFormat("G%d",t->gear),x+161,y+22,22,accent);
    DrawRectangle(x+14,y+62,176,4,hex(0x3B4652));
    DrawRectangle(x+14,y+62,int(176*std::clamp(t->rpm/std::max(1.f,t->redline),0.f,1.f)),4,accent);
  } else DrawText("KINEMATIC",x+14,y+57,14,secondary);
  if(w>=690) {
    const char* hint="C view   G graphics   T data   F1 details   Space pause";
    int width=MeasureText(hint,15);
    if(width+274<w) {
      panel(w-width-44,h-55,width+26,35);
      DrawText(hint,w-width-31,h-45,15,secondary);
    }
  }
  if(progress>=0) DrawRectangle(0,h-3,int(w*std::clamp(progress,0.f,1.f)),3,accent);
}
}
