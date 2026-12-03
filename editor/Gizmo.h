#pragma once
// Transform gizmos (Move / Rotate / Scale) as pure geometry: hit testing against a pick ray, drag maths, and line drawing
// into DebugDraw. No scene access, so it is fully unit-testable. The handles keep a constant size on screen.
#include "../engine/render/DebugDraw.h"
namespace nx::editor {
enum class Tool:uint8_t { Select, Move, Rotate, Scale };
enum class Space:uint8_t { Global, Local };
enum class Handle:uint8_t { None, X, Y, Z, XY, YZ, XZ, Uniform };
struct SnapSettings { bool enabled=false; float move=.5f, rotateDeg=15.f, scale=.1f; };
struct GizmoDelta { Vec3 move{}; Vec3 axis{0,1,0}; float angle=0.f; Vec3 scale{1,1,1}; bool active=false; };   // translation / rotation about `axis` (world) / per-axis factors

class Gizmo {
public:
  // origin and orientation (the three handle axes are orient*X/Y/Z). Scale uses whatever orientation it is given (the editor passes the local one).
  void setFrame(Vec3 origin,const Quat& orient,Tool tool){ origin_=origin; orient_=orient; tool_=tool; }
  Tool tool()const{ return tool_; }
  Vec3 axis(int i)const{ const Vec3 e[3]={{1,0,0},{0,1,0},{0,0,1}}; return orient_.rotate(e[i]); }
  float worldSize(Vec3 eye,float fovY)const{ return std::max(1e-3f,length(origin_-eye))*std::tan(fovY*.5f)*.4f; }
  // pickPx: touch tolerance in pixels.
  Handle hitTest(const Ray& ray,Vec3 eye,float fovY,float viewportH,float pickPx=24.f)const;
  void begin(Handle h,const Ray& ray,Vec3 eye);
  GizmoDelta drag(const Ray& ray,const SnapSettings& snap)const;   // relative to begin(); stateless otherwise
  void end(){ active_=Handle::None; }
  Handle active()const{ return active_; }
  void draw(DebugDraw& dd,Vec3 eye,float fovY,Handle highlight=Handle::None)const;
private:
  Vec3 origin_{}; Quat orient_{}; Tool tool_=Tool::Move; Handle active_=Handle::None;
  Vec3 startPoint_{}; float startU_=0.f; Vec3 viewDir_{0,0,-1};
};
// Parameter u of the point of the line (o + a*u) closest to the ray (a normalised). Returns false if (almost) parallel.
bool closestOnLine(Vec3 o,Vec3 a,const Ray& ray,float& u);
bool rayPlane(const Ray& ray,Vec3 point,Vec3 normal,Vec3& hit,float* t=nullptr);
}
