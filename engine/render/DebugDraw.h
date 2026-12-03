#pragma once
// Immediate-mode line list for the editor overlay (grid, world axes, bounding boxes, gizmos, camera/light icons).
// CPU side only: the Renderer uploads it and draws it in one extra pass over the final image (Renderer::setDebugDraw).
// Lines are camera-facing quads of `width` pixels. The overlay is NOT depth tested (see docs/EDITOR.md, limitations).
#include "../core/Math.h"
#include <cstdint>
#include <vector>
namespace nx {
struct DebugLine { Vec3 a, b; float color[4]; float width=1.f; };
// GPU layout of one line (storage buffer). Mirrors `DebugLineGPU` in platform/ios/App/Overlay.metal.
struct DebugLineGPU { float p0[4]; float p1[4]; float color[4]; };   // p0.w = width in pixels
static_assert(sizeof(DebugLineGPU)==48,"must match DebugLineGPU in Overlay.metal");
struct DebugParamsGPU { float viewProj[16]; float viewport[4]; };    // viewport: width, height in pixels
static_assert(sizeof(DebugParamsGPU)==80,"must match DebugParams in Overlay.metal");

class DebugDraw {
public:
  static constexpr size_t kMaxLines=65536;
  void clear(){ lines_.clear(); }
  void line(Vec3 a,Vec3 b,const float color[4],float width=1.f){
    if(lines_.size()>=kMaxLines) return;
    DebugLine l; l.a=a; l.b=b; for(int i=0;i<4;i++) l.color[i]=color[i]; l.width=width; lines_.push_back(l); }
  void line(Vec3 a,Vec3 b,Vec3 rgb,float alpha=1.f,float width=1.f){ float c[4]={rgb.x,rgb.y,rgb.z,alpha}; line(a,b,c,width); }
  // Box of `local` bounds transformed by `world` (12 edges).
  void box(const AABB& local,const Mat4& world,Vec3 rgb,float alpha=1.f,float width=1.f){
    Vec3 p[8]; for(int i=0;i<8;i++) p[i]=world.transformPoint({(i&1)?local.max.x:local.min.x,(i&2)?local.max.y:local.min.y,(i&4)?local.max.z:local.min.z});
    static const int e[12][2]={{0,1},{2,3},{4,5},{6,7},{0,2},{1,3},{4,6},{5,7},{0,4},{1,5},{2,6},{3,7}};
    for(auto& k:e) line(p[k[0]],p[k[1]],rgb,alpha,width); }
  size_t count()const{ return lines_.size(); }
  const std::vector<DebugLine>& lines()const{ return lines_; }
private:
  std::vector<DebugLine> lines_;
};
}
