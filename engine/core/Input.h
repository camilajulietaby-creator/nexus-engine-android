#pragma once
// Input state (Stage 8): the engine-side snapshot that scripts read (keys, mouse / pointer, touches, named axes). The platform layer (UIKit touches,
// GCKeyboard / GCMouse, a test) FEEDS it with setKey / setPointer / touchBegin..; the engine never polls the OS itself.
// Frame protocol: beginFrame() at the start of every frame clears the one-frame edges (pressed / released / deltas), then the platform feeds new events.
// Threading: main thread only.
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <string>
#include <unordered_map>
namespace nx {
enum class Key:uint16_t { None=0, A=1,B,C,D,E,F,G,H,I,J,K,L,M,N,O,P,Q,R,S,T,U,V,W,X,Y,Z,   // 1..26
  Num0=27,Num1,Num2,Num3,Num4,Num5,Num6,Num7,Num8,Num9,                                     // 27..36
  Left=40,Right,Up,Down, Space=50,Enter,Escape,Tab,Backspace,LeftShift,RightShift,LeftCtrl,RightCtrl,LeftAlt,RightAlt,
  F1=70,F2,F3,F4,F5,F6,F7,F8,F9,F10,F11,F12, Count=128 };
constexpr int kMaxTouches=10;
enum class TouchPhase:uint8_t { None=0, Began, Moved, Stationary, Ended, Cancelled };
struct Touch { int id=-1; float x=0,y=0,dx=0,dy=0; TouchPhase phase=TouchPhase::None; };

class InputState {
public:
  void beginFrame(){ pressed_.fill(false); released_.fill(false); mousePressed_.fill(false); mouseReleased_.fill(false); dx_=dy_=0; scroll_=0;
    for(Touch& t:touches_){ t.dx=t.dy=0; if(t.phase==TouchPhase::Ended||t.phase==TouchPhase::Cancelled){ t=Touch{}; } else if(t.phase==TouchPhase::Began||t.phase==TouchPhase::Moved) t.phase=TouchPhase::Stationary; } frame_++; }
  // ---- feeding ----
  void setKey(Key k,bool down){ size_t i=(size_t)k; if(i==0||i>=down_.size()) return; if(down&&!down_[i]) pressed_[i]=true; if(!down&&down_[i]) released_[i]=true; down_[i]=down; }
  void setMouseButton(int b,bool down){ if(b<0||b>=3) return; if(down&&!mouseDown_[(size_t)b]) mousePressed_[(size_t)b]=true; if(!down&&mouseDown_[(size_t)b]) mouseReleased_[(size_t)b]=true; mouseDown_[(size_t)b]=down; }
  void setPointer(float x,float y){ if(!finite(x)||!finite(y)) return; if(havePointer_){ dx_+=x-px_; dy_+=y-py_; } px_=x; py_=y; havePointer_=true; }
  void addScroll(float s){ if(finite(s)) scroll_+=s; }
  void setAxisValue(const std::string& name,float v){ if(finite(v)) axes_[name]=std::fmax(-1.f,std::fmin(1.f,v)); }     // gamepad stick / virtual joystick, overrides the keyboard for that axis when != 0
  int touchBegin(float x,float y){ for(int i=0;i<kMaxTouches;i++) if(touches_[(size_t)i].phase==TouchPhase::None){ touches_[(size_t)i]={i,x,y,0,0,TouchPhase::Began}; if(i==0) setPointer(x,y); return i; } return -1; }
  bool touchMove(int id,float x,float y){ if(id<0||id>=kMaxTouches||!finite(x)||!finite(y)) return false; Touch& t=touches_[(size_t)id]; if(t.phase==TouchPhase::None) return false; t.dx+=x-t.x; t.dy+=y-t.y; t.x=x; t.y=y; if(t.phase!=TouchPhase::Began) t.phase=TouchPhase::Moved; if(id==0) setPointer(x,y); return true; }
  bool touchEnd(int id,bool cancelled=false){ if(id<0||id>=kMaxTouches) return false; Touch& t=touches_[(size_t)id]; if(t.phase==TouchPhase::None) return false; t.phase=cancelled?TouchPhase::Cancelled:TouchPhase::Ended; return true; }
  void clear(){ *this=InputState(); }
  // ---- reading ----
  bool keyDown(Key k)const{ return idx(k)&&down_[(size_t)k]; } bool keyPressed(Key k)const{ return idx(k)&&pressed_[(size_t)k]; } bool keyReleased(Key k)const{ return idx(k)&&released_[(size_t)k]; }
  bool mouseDown(int b)const{ return b>=0&&b<3&&mouseDown_[(size_t)b]; } bool mousePressed(int b)const{ return b>=0&&b<3&&mousePressed_[(size_t)b]; } bool mouseReleased(int b)const{ return b>=0&&b<3&&mouseReleased_[(size_t)b]; }
  float pointerX()const{ return px_; } float pointerY()const{ return py_; } float pointerDX()const{ return dx_; } float pointerDY()const{ return dy_; } float scroll()const{ return scroll_; }
  int touchCount()const{ int n=0; for(const Touch& t:touches_) if(t.phase!=TouchPhase::None) n++; return n; }
  bool touch(int slot,Touch& out)const{ int n=0; for(const Touch& t:touches_) if(t.phase!=TouchPhase::None){ if(n++==slot){ out=t; return true; } } return false; }
  // "Horizontal" (D/Right = +1, A/Left = -1), "Vertical" (W/Up = +1, S/Down = -1), "Jump", "Fire1"; any other name = a value fed with setAxisValue (0 when unknown).
  float axis(const std::string& name)const{
    auto it=axes_.find(name); if(it!=axes_.end()&&it->second!=0.f) return it->second;
    auto k=[&](Key a,Key b){ return (keyDown(a)?1.f:0.f)-(keyDown(b)?1.f:0.f); };
    if(name=="Horizontal") return k(Key::D,Key::A)+k(Key::Right,Key::Left)>1.f?1.f:(k(Key::D,Key::A)+k(Key::Right,Key::Left)<-1.f?-1.f:k(Key::D,Key::A)+k(Key::Right,Key::Left));
    if(name=="Vertical"){ float v=k(Key::W,Key::S)+k(Key::Up,Key::Down); return v>1.f?1.f:(v<-1.f?-1.f:v); }
    if(name=="Jump") return keyDown(Key::Space)?1.f:0.f; if(name=="Fire1") return (mouseDown(0)||keyDown(Key::LeftCtrl))?1.f:0.f; return 0.f; }
  uint64_t frame()const{ return frame_; }
private:
  static bool finite(float v){ return std::isfinite(v); } static bool idx(Key k){ return (size_t)k>0&&(size_t)k<128; }
  std::array<bool,128> down_{}, pressed_{}, released_{}; std::array<bool,3> mouseDown_{}, mousePressed_{}, mouseReleased_{};
  float px_=0,py_=0,dx_=0,dy_=0,scroll_=0; bool havePointer_=false; std::array<Touch,kMaxTouches> touches_{}; std::unordered_map<std::string,float> axes_; uint64_t frame_=0;
};
}
