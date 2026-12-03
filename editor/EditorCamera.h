#pragma once
// Orbit camera of the editor viewport: orbit around `target`, pan in the view plane, dolly by scaling `distance`.
#include "../engine/render/Camera.h"
namespace nx::editor {
struct EditorCamera {
  Vec3 target{0,.5f,0}; float yaw=.6f, pitch=-.45f, distance=9.f;      // yaw/pitch of the camera (Camera convention), distance to target
  float fovY=kPi/3, nearZ=.05f, farZ=500.f;
  Camera toCamera()const{ Camera c; c.yaw=yaw; c.pitch=pitch; c.fovY=fovY; c.nearZ=nearZ; c.farZ=farZ; c.position=target-c.forward()*distance; return c; }
  void orbit(float dYaw,float dPitch){ yaw+=dYaw; pitch=std::max(-1.5f,std::min(1.5f,pitch+dPitch)); }
  // dx,dy: finger movement in pixels (right/down positive); content follows the finger.
  void pan(float dx,float dy,float viewportH){
    Camera c=toCamera(); Vec3 r=c.right(), u=cross(r,c.forward()); float k=2.f*distance*std::tan(fovY*.5f)/std::max(1.f,viewportH);
    target=target-r*(dx*k)+u*(dy*k); }
  void zoom(float factor){ distance=std::max(.05f,std::min(1000.f,distance*factor)); }   // factor<1 moves closer
  void focus(const AABB& b){ target=(b.min+b.max)*.5f; float r=std::max(.1f,length(b.max-b.min)*.5f); distance=std::max(.2f,r/std::sin(fovY*.5f)*1.1f); }
};
}
