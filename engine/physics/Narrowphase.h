#pragma once
// Narrow phase: contact generation between all supported shape pairs (analytic / SAT + face clipping), plus the geometric helpers it uses.
#include "Shapes.h"
namespace nx::phys {
constexpr int kMaxContacts=4;
struct ContactPoint {
  Vec3 pA{}, pB{};          // points on the surface of A and of B (world space)
  Vec3 normal{0,1,0};       // unit, from A towards B
  float separation=0;       // < 0: penetration depth, > 0: gap (speculative contact within the margin)
};
struct ContactSet { ContactPoint pts[kMaxContacts]; int count=0; };
struct ShapeRef { const ShapeDesc* s=nullptr; Pose pose; };     // pose = shape-frame pose in world space (origin = shape centre)

// Generates up to kMaxContacts contacts with separation <= margin. Returns count (0 = no contact). Mesh/plane pairs with each other produce none.
int collide(const ShapeRef& A,const ShapeRef& B,float margin,ContactSet& out);

// ---- geometry helpers (also used by queries, CCD and the character controller) ----
Vec3 closestPointOnSegment(Vec3 a,Vec3 b,Vec3 p,float* t=nullptr);
Vec3 closestPointOnTriangle(Vec3 p,Vec3 a,Vec3 b,Vec3 c);
float closestSegmentSegment(Vec3 p1,Vec3 q1,Vec3 p2,Vec3 q2,float& s,float& t,Vec3& c1,Vec3& c2);   // returns squared distance
}
