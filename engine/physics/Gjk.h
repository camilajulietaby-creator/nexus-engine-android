#pragma once
// GJK distance + conservative-advancement sweeps for convex shapes (sphere, capsule, box, triangle). Used by continuous collision detection,
// shape casts and the character controller. Translation-only sweeps (rotation during the interval is ignored).
#include "Narrowphase.h"
namespace nx::phys {
struct Convex {                                   // "core" shape + rounding radius (sphere = point, capsule = segment)
  enum Kind { Point, Segment, Box, Tri } kind=Point; Vec3 v[3]{}; Vec3 a[3]{}; Vec3 h{}; Vec3 c{}; float margin=0;
  Vec3 support(Vec3 d)const;
  Vec3 center()const;
};
bool makeConvex(const ShapeRef& r,Convex& out);                       // false for Plane / Mesh
Convex makeTriangle(Vec3 a,Vec3 b,Vec3 c);

struct GjkResult { float distance=0; bool overlap=false; Vec3 pA{}, pB{}, normal{0,1,0}; };   // distance between cores (margins excluded); normal A->B
GjkResult gjkDistance(const Convex& A,const Convex& B,Vec3 shiftA={});

struct SweepHit { bool hit=false; float toi=1; Vec3 normal{0,1,0}; Vec3 point{}; float distance=0; };   // normal: from the target towards the moving shape
// Moves `mover` by `disp`; stops when the surface gap reaches `skin`. toi in [0,1] (fraction of disp).
bool sweepConvexConvex(const Convex& mover,const Convex& target,Vec3 disp,float skin,SweepHit& hit);
// General target (sphere/capsule/box/plane/mesh). The mover must be convex.
bool sweepShape(const ShapeRef& mover,Vec3 disp,const ShapeRef& target,float skin,SweepHit& hit);
}
