#pragma once
// Collision shapes: Box, Sphere, Capsule (axis = local Y), Plane (halfspace, normal = local +Y, static only), Mesh (static triangle mesh with BVH).
// All shapes are expressed in a *shape frame* whose origin is the shape centre (== body centre of mass); sizes are already scaled.
#include "PhysicsMath.h"
#include <memory>
#include <string>
#include <vector>
namespace nx::phys {
enum class ShapeType:uint8_t { Sphere, Capsule, Box, Plane, Mesh };
const char* toString(ShapeType);

// Optimised triangle mesh for collision: welded vertices, degenerate triangles removed, BVH (median split, <=4 triangles per leaf).
struct TriMesh {
  std::vector<Vec3> verts; std::vector<uint32_t> tris;          // 3 indices per triangle
  struct Node { AABB box; int32_t left=-1, right=-1; uint32_t first=0, count=0; };   // leaf: count>0 (triangles first..first+count in `order`)
  std::vector<Node> nodes; std::vector<uint32_t> order; AABB bounds{};
  size_t triangleCount()const{ return tris.size()/3; }
  void tri(uint32_t t,Vec3& a,Vec3& b,Vec3& c)const{ a=verts[tris[t*3]]; b=verts[tris[t*3+1]]; c=verts[tris[t*3+2]]; }
  // Build from raw triangles. Returns null (and sets *err) if nothing usable remains. weld = merge vertices closer than `weldEps`.
  static std::shared_ptr<const TriMesh> build(const std::vector<Vec3>& v,const std::vector<uint32_t>& idx,std::string* err=nullptr,float weldEps=1e-5f);
  // Visit triangles whose (leaf) AABB overlaps `box` (mesh-local space). fn(triIndex).
  template<class F> void query(const AABB& box,F&& fn)const{
    if(nodes.empty()) return; int32_t st[64]; int sp=0; st[sp++]=0;
    while(sp){ const Node& n=nodes[st[--sp]]; if(!aabbOverlap(n.box,box)) continue;
      if(n.count){ for(uint32_t i=0;i<n.count;i++) fn(order[n.first+i]); } else if(sp<62){ st[sp++]=n.left; st[sp++]=n.right; } } }
  // Closest-hit ray cast in mesh-local space, both faces. Returns triangle index or -1.
  int raycast(const Ray& r,float maxT,float& tOut,Vec3* nOut=nullptr)const;
};

struct ShapeDesc {
  ShapeType type=ShapeType::Box;
  Vec3 halfExtents{.5f,.5f,.5f};                // Box (already scaled)
  float radius=.5f;                             // Sphere / Capsule
  float height=2.f;                             // Capsule total height along local Y (>= 2*radius)
  Vec3 center{};                                // shape centre relative to the body origin
  Quat rotation{};                              // shape rotation relative to the body
  std::shared_ptr<const TriMesh> mesh;          // Mesh
  Vec3 meshScale{1,1,1};
  bool valid(std::string* why=nullptr)const;    // finite, positive sizes, mesh present...
};
// Mass properties of the shape (centre of mass = shape centre). inertia: tensor about the centre in the *body* frame.
struct MassProps { float mass=0; Mat3 inertia; };
bool computeMassProps(const ShapeDesc& s,float mass,MassProps& out);   // false for Plane/Mesh (static only)
AABB shapeAABB(const ShapeDesc& s,const Pose& shapePose);              // world AABB of the shape at the given shape pose
float shapeMinExtent(const ShapeDesc& s);                              // smallest dimension (CCD heuristics)
float shapeBoundingRadius(const ShapeDesc& s);
}
