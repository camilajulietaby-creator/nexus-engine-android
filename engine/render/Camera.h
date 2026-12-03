#pragma once
#include "../core/Math.h"
namespace nx {
// Free-fly camera. yaw=0,pitch=0 looks down -Z; +yaw turns left (right-handed, Y up).
struct Camera {
  Vec3 position{0,2,6}; float yaw=0,pitch=0,fovY=kPi/3,nearZ=.1f,farZ=200.f;
  float aspect=0;   // 0 = use the output aspect ratio; >0 overrides it (camera components of the editor)
  Vec3 forward()const{ return {-std::sin(yaw)*std::cos(pitch),std::sin(pitch),-std::cos(yaw)*std::cos(pitch)}; }
  Vec3 right()const{ return {std::cos(yaw),0,-std::sin(yaw)}; }
  void look(float dYaw,float dPitch){ yaw+=dYaw; pitch=std::max(-1.5f,std::min(1.5f,pitch+dPitch)); }
  void move(float fwd,float strafe,float up){ position=position+forward()*fwd+right()*strafe+Vec3{0,up,0}; }
  Mat4 view()const{ return Mat4::lookAt(position,position+forward(),{0,1,0}); }
  Mat4 proj(float aspect)const{ return Mat4::perspective(fovY,aspect,nearZ,farZ); }
};
}
