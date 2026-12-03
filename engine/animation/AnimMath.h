#pragma once
// Small math helpers for the animation system (quaternion interpolation, TRS blending). Everything is header-only and allocation free.
#include "../core/Math.h"
#include <cmath>
namespace nx::anim {
inline float dot(const Quat& a,const Quat& b){ return a.x*b.x+a.y*b.y+a.z*b.z+a.w*b.w; }
inline Quat neg(const Quat& q){ return {-q.x,-q.y,-q.z,-q.w}; }
inline Quat nlerp(const Quat& a,Quat b,float t){            // shortest path, normalised
  if(dot(a,b)<0) b=neg(b);
  return Quat{a.x+(b.x-a.x)*t,a.y+(b.y-a.y)*t,a.z+(b.z-a.z)*t,a.w+(b.w-a.w)*t}.normalized(); }
// Spherical linear interpolation along the shortest arc. Falls back to nlerp for almost parallel inputs (sin(theta) ~ 0).
inline Quat slerp(const Quat& a,Quat b,float t){
  float c=dot(a,b); if(c<0){ b=neg(b); c=-c; }
  if(c>0.9995f) return nlerp(a,b,t);
  float th=std::acos(std::min(1.f,c)), s=std::sin(th), wa=std::sin((1.f-t)*th)/s, wb=std::sin(t*th)/s;
  return Quat{a.x*wa+b.x*wb,a.y*wa+b.y*wb,a.z*wa+b.z*wb,a.w*wa+b.w*wb}.normalized(); }
inline Vec3 lerp(Vec3 a,Vec3 b,float t){ return a+(b-a)*t; }
inline float lerp(float a,float b,float t){ return a+(b-a)*t; }
inline float clamp01(float v){ return v<0?0:(v>1?1:v); }
inline Vec3 mulv(Vec3 a,Vec3 b){ return {a.x*b.x,a.y*b.y,a.z*b.z}; }
inline Quat inverse(const Quat& q){ return q.conjugate().normalized(); }
// Yaw (rotation about +Y) of a rotation, radians, and the pure-yaw quaternion of an angle.
inline float yawOf(const Quat& q){ Vec3 f=q.rotate({0,0,1}); return std::atan2(f.x,f.z); }
inline Quat yawQuat(float rad){ return Quat::fromAxisAngle({0,1,0},rad); }
inline bool finite(Vec3 v){ return std::isfinite(v.x)&&std::isfinite(v.y)&&std::isfinite(v.z); }
inline bool finite(const Quat& q){ return std::isfinite(q.x)&&std::isfinite(q.y)&&std::isfinite(q.z)&&std::isfinite(q.w); }
inline bool finite(const Mat4& m){ for(float v:m.m) if(!std::isfinite(v)) return false; return true; }
}
