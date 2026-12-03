#pragma once
// Small math helpers for the physics module (3x3 matrices, vector utilities). Builds on core/Math.h (right-handed, Y up).
#include "../core/Math.h"
#include <cstdint>
namespace nx::phys {
constexpr float kEps=1e-6f;
inline Vec3 operator-(Vec3 a){ return {-a.x,-a.y,-a.z}; }
inline Vec3& operator+=(Vec3& a,Vec3 b){ a=a+b; return a; }
inline Vec3& operator-=(Vec3& a,Vec3 b){ a=a-b; return a; }
inline Vec3 operator*(float s,Vec3 a){ return a*s; }
inline float lengthSq(Vec3 a){ return dot(a,a); }
inline Vec3 vabs(Vec3 a){ return {std::fabs(a.x),std::fabs(a.y),std::fabs(a.z)}; }
inline Vec3 lerp(Vec3 a,Vec3 b,float t){ return a+(b-a)*t; }
inline float clampf(float v,float lo,float hi){ return v<lo?lo:(v>hi?hi:v); }
inline bool finite3(Vec3 v){ return std::isfinite(v.x)&&std::isfinite(v.y)&&std::isfinite(v.z); }
inline float comp(Vec3 v,int i){ return i==0?v.x:(i==1?v.y:v.z); }
inline void setComp(Vec3& v,int i,float f){ if(i==0) v.x=f; else if(i==1) v.y=f; else v.z=f; }
inline Vec3 perpendicular(Vec3 n){ Vec3 a=std::fabs(n.x)<.57735f?Vec3{1,0,0}:Vec3{0,1,0}; return normalize(cross(n,a)); }
inline Quat qnormalize(Quat q){ return q.normalized(); }
inline Quat qslerp(Quat a,Quat b,float t){      // shortest path, normalised lerp fallback for tiny angles
  float d=a.x*b.x+a.y*b.y+a.z*b.z+a.w*b.w; if(d<0){ b={-b.x,-b.y,-b.z,-b.w}; d=-d; }
  if(d>.9995f){ Quat r{a.x+(b.x-a.x)*t,a.y+(b.y-a.y)*t,a.z+(b.z-a.z)*t,a.w+(b.w-a.w)*t}; return r.normalized(); }
  float th=std::acos(d),s=std::sin(th),wa=std::sin((1-t)*th)/s,wb=std::sin(t*th)/s;
  return Quat{a.x*wa+b.x*wb,a.y*wa+b.y*wb,a.z*wa+b.z*wb,a.w*wa+b.w*wb}.normalized(); }
// q integrated by angular velocity w (world space) over dt.
inline Quat integrateQuat(Quat q,Vec3 w,float dt){
  Quat dq{w.x*dt*.5f,w.y*dt*.5f,w.z*dt*.5f,0}; Quat r=dq*q; return Quat{q.x+r.x,q.y+r.y,q.z+r.z,q.w+r.w}.normalized(); }

struct Mat3 {
  float m[3][3]={{1,0,0},{0,1,0},{0,0,1}};
  static Mat3 diag(Vec3 d){ Mat3 o; o.m[0][0]=d.x; o.m[1][1]=d.y; o.m[2][2]=d.z; return o; }
  static Mat3 zero(){ Mat3 o; for(auto& r:o.m) for(float& v:r) v=0; return o; }
  static Mat3 fromQuat(Quat q){ Vec3 c0=q.rotate({1,0,0}),c1=q.rotate({0,1,0}),c2=q.rotate({0,0,1}); Mat3 o;
    o.m[0][0]=c0.x; o.m[1][0]=c0.y; o.m[2][0]=c0.z; o.m[0][1]=c1.x; o.m[1][1]=c1.y; o.m[2][1]=c1.z; o.m[0][2]=c2.x; o.m[1][2]=c2.y; o.m[2][2]=c2.z; return o; }
  Vec3 operator*(Vec3 v)const{ return {m[0][0]*v.x+m[0][1]*v.y+m[0][2]*v.z, m[1][0]*v.x+m[1][1]*v.y+m[1][2]*v.z, m[2][0]*v.x+m[2][1]*v.y+m[2][2]*v.z}; }
  Mat3 operator*(const Mat3& b)const{ Mat3 o=zero(); for(int r=0;r<3;r++) for(int c=0;c<3;c++) for(int k=0;k<3;k++) o.m[r][c]+=m[r][k]*b.m[k][c]; return o; }
  Mat3 operator+(const Mat3& b)const{ Mat3 o; for(int r=0;r<3;r++) for(int c=0;c<3;c++) o.m[r][c]=m[r][c]+b.m[r][c]; return o; }
  Mat3 operator*(float s)const{ Mat3 o; for(int r=0;r<3;r++) for(int c=0;c<3;c++) o.m[r][c]=m[r][c]*s; return o; }
  Mat3 transposed()const{ Mat3 o; for(int r=0;r<3;r++) for(int c=0;c<3;c++) o.m[r][c]=m[c][r]; return o; }
  Mat3 inverse(bool* ok=nullptr)const{
    Mat3 o; float c00=m[1][1]*m[2][2]-m[1][2]*m[2][1], c01=m[1][2]*m[2][0]-m[1][0]*m[2][2], c02=m[1][0]*m[2][1]-m[1][1]*m[2][0];
    float det=m[0][0]*c00+m[0][1]*c01+m[0][2]*c02; if(std::fabs(det)<1e-20f){ if(ok) *ok=false; return Mat3::zero(); }
    float id=1.f/det;
    o.m[0][0]=c00*id; o.m[0][1]=(m[0][2]*m[2][1]-m[0][1]*m[2][2])*id; o.m[0][2]=(m[0][1]*m[1][2]-m[0][2]*m[1][1])*id;
    o.m[1][0]=c01*id; o.m[1][1]=(m[0][0]*m[2][2]-m[0][2]*m[2][0])*id; o.m[1][2]=(m[0][2]*m[1][0]-m[0][0]*m[1][2])*id;
    o.m[2][0]=c02*id; o.m[2][1]=(m[0][1]*m[2][0]-m[0][0]*m[2][1])*id; o.m[2][2]=(m[0][0]*m[1][1]-m[0][1]*m[1][0])*id;
    if(ok) *ok=true; return o; }
};
inline Mat3 outer(Vec3 a,Vec3 b){ Mat3 o; o.m[0][0]=a.x*b.x; o.m[0][1]=a.x*b.y; o.m[0][2]=a.x*b.z; o.m[1][0]=a.y*b.x; o.m[1][1]=a.y*b.y; o.m[1][2]=a.y*b.z; o.m[2][0]=a.z*b.x; o.m[2][1]=a.z*b.y; o.m[2][2]=a.z*b.z; return o; }

struct Pose { Vec3 p{}; Quat q{}; Vec3 toWorld(Vec3 l)const{ return p+q.rotate(l); } Vec3 toLocal(Vec3 w)const{ return q.conjugate().rotate(w-p); } };
inline AABB aabbUnion(const AABB& a,const AABB& b){ return {vmin(a.min,b.min),vmax(a.max,b.max)}; }
inline bool aabbOverlap(const AABB& a,const AABB& b){ return a.min.x<=b.max.x&&a.max.x>=b.min.x&&a.min.y<=b.max.y&&a.max.y>=b.min.y&&a.min.z<=b.max.z&&a.max.z>=b.min.z; }
inline bool aabbContains(const AABB& outer,const AABB& in){ return outer.min.x<=in.min.x&&outer.min.y<=in.min.y&&outer.min.z<=in.min.z&&outer.max.x>=in.max.x&&outer.max.y>=in.max.y&&outer.max.z>=in.max.z; }
inline float aabbPerimeter(const AABB& a){ Vec3 d=a.max-a.min; return 2.f*(d.x*d.y+d.y*d.z+d.z*d.x); }
inline AABB aabbFatten(const AABB& a,float m){ return {a.min-Vec3{m,m,m},a.max+Vec3{m,m,m}}; }
}
