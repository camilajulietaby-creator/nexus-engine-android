#pragma once
// Lights (Stage 3.2): directional, point and spot lights with physically based inverse-square falloff, plus the
// GPU-side layouts shared with platform/ios/App/ShaderCommon.h. The functions in nx::lighting are the CPU reference
// of the shader math and are unit-tested (tests/lighting_tests.cpp).
#include "../core/Math.h"
#include <cstdint>
namespace nx {
enum class LightType:uint8_t { Directional=0, Point=1, Spot=2 };
struct LightDesc {
  LightType type=LightType::Point;
  Vec3 position{};                         // point / spot
  Vec3 direction{0,-1,0};                  // directional / spot: direction the light travels
  Vec3 color{1,1,1}; float intensity=1.f;  // linear colour x intensity = radiance scale (directional) / radiant intensity (local)
  float range=10.f;                        // local lights: influence radius (falloff window reaches 0 here)
  float innerConeDeg=20.f, outerConeDeg=30.f;   // spot (half angles)
  float sourceRadius=0.f;                  // reserved for area-light specular widening
  bool castShadows=false; float shadowStrength=1.f;
  float shadowDepthBias=1.f, shadowNormalBias=1.f;   // in shadow-map texels (scaled per view)
  bool enabled=true;
};
struct LightHandle { uint32_t index=0xFFFFFFFFu, gen=0; bool valid()const{ return index!=0xFFFFFFFFu; }
  bool operator==(const LightHandle& o)const{ return index==o.index&&gen==o.gen; } };

// ---- GPU layouts (float4-aligned; see ShaderCommon.h) ----
struct LightGPU {
  float positionRange[4];      // xyz, w = range
  float directionType[4];      // xyz = direction the light travels, w = type
  float color[4];              // rgb = colour*intensity, w = first shadow view index (-1: none)
  float spot[4];               // cos(outer), 1/(cos(inner)-cos(outer)), source radius, shadow strength
  float shadow[4];             // normal bias (world units per texel), depth bias, shadow view count, reserved
};
static_assert(sizeof(LightGPU)==80,"must match LightGPU in ShaderCommon.h");
struct ShadowViewGPU {
  float viewProj[16];
  float atlasRect[4];          // uv offset xy, uv scale zw (tile inside the shadow atlas)
  float params[4];             // world size of one texel, split far (directional cascades), 1/tileSize, reserved
};
static_assert(sizeof(ShadowViewGPU)==96,"must match ShadowViewGPU in ShaderCommon.h");

namespace lighting {
// UE4-style windowed inverse-square falloff: (1 - (d/r)^4)^2 / (d^2 + 1). Smoothly reaches 0 at d = range.
inline float distanceAttenuation(float d,float range){
  if(range<=0||d>=range) return 0.f;
  float x=d/range; float w=1.f-x*x*x*x; w=w*w; return w/(d*d+1.f);
}
// Spot cone: 1 inside the inner cone, 0 outside the outer cone, squared smooth ramp in between.
inline float spotAttenuation(float cosAngle,float cosOuter,float invCosDelta){
  float t=(cosAngle-cosOuter)*invCosDelta; t=t<0?0:(t>1?1:t); return t*t;
}
inline float cosDeg(float deg){ return std::cos(deg*kPi/180.f); }
// Exposure from EV100 (camera at ISO 100): maximum luminance before saturation = 1.2 * 2^EV100.
inline float exposureFromEV100(float ev100){ return 1.f/(1.2f*std::exp2(ev100)); }
// ACES filmic approximation (Narkowicz 2015), input: exposed linear HDR, output: display-linear [0,1].
inline float acesFitted(float x){ float v=(x*(2.51f*x+.03f))/(x*(2.43f*x+.59f)+.14f); return v<0?0:(v>1?1:v); }
inline float linearToSRGB(float c){ return c<=.0031308f?c*12.92f:1.055f*std::pow(c,1.f/2.4f)-.055f; }
// Cube-map face frames (Metal/GL cube convention, faces +X,-X,+Y,-Y,+Z,-Z): texel (s,t) of a face looks along
// forward + (2s-1)*right - (2t-1)*up, with t = 0 at the top row. These frames are left-handed (mirrored), so views
// built from them flip triangle winding (RenderPassDesc::frontFaceClockwise).
struct CubeFaceBasis { Vec3 forward, right, up; };
inline CubeFaceBasis cubeFaceBasis(int f){
  static const CubeFaceBasis b[6]={{{1,0,0},{0,0,-1},{0,1,0}},{{-1,0,0},{0,0,1},{0,1,0}},{{0,1,0},{1,0,0},{0,0,-1}},
                                   {{0,-1,0},{1,0,0},{0,0,1}},{{0,0,1},{1,0,0},{0,1,0}},{{0,0,-1},{-1,0,0},{0,1,0}}};
  return b[f<0?0:(f>5?5:f)];
}
inline Mat4 cubeFaceView(Vec3 eye,int face){
  CubeFaceBasis b=cubeFaceBasis(face); Mat4 o;
  const Vec3 rows[3]={b.right,b.up,b.forward*-1.f};
  for(int r=0;r<3;r++){ o.at(r,0)=rows[r].x; o.at(r,1)=rows[r].y; o.at(r,2)=rows[r].z; o.at(r,3)=-dot(rows[r],eye); }
  return o;
}
// Cube shadow face for a direction from the light (same rule as the shader): +X,-X,+Y,-Y,+Z,-Z.
inline int cubeFace(Vec3 d){ float ax=std::fabs(d.x),ay=std::fabs(d.y),az=std::fabs(d.z);
  if(ax>=ay&&ax>=az) return d.x>=0?0:1;
  if(ay>=az) return d.y>=0?2:3;
  return d.z>=0?4:5; }
}
}
