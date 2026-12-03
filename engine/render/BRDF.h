#pragma once
// CPU reference of the PBR model implemented in platform/ios/App/Shaders.metal (keep both in sync).
// Metallic/roughness workflow, Cook-Torrance microfacet specular:
//   D = GGX/Trowbridge-Reitz, V = height-correlated Smith-GGX, F = Schlick (f90 = 1); Lambert diffuse.
//   alpha = perceptualRoughness^2 (roughness clamped to >= kMinRoughness to avoid specular aliasing / fp16 blow-up).
//   F0 = mix(0.08*Specular, BaseColor, Metallic)   (UE convention: Specular 0.5 -> 4% reflectance).
// Used by unit tests to validate normalisation, reciprocity and energy bounds, and by tools.
#include "../core/Math.h"
#include <cstdint>
namespace nx::pbr {
constexpr float kMinRoughness=0.045f;
inline Vec3 mul(Vec3 a,Vec3 b){ return {a.x*b.x,a.y*b.y,a.z*b.z}; }
inline Vec3 lerp(Vec3 a,Vec3 b,float t){ return a+(b-a)*t; }
inline float saturate(float x){ return x<0?0:(x>1?1:x); }

inline float D_GGX(float NoH,float a){ float a2=a*a; float f=(NoH*a2-NoH)*NoH+1.f; return a2/(kPi*f*f); }
inline float V_SmithGGXCorrelated(float NoV,float NoL,float a){
  float a2=a*a; float gv=NoL*std::sqrt(NoV*NoV*(1.f-a2)+a2), gl=NoV*std::sqrt(NoL*NoL*(1.f-a2)+a2);
  return .5f/std::max(gv+gl,1e-5f);
}
inline Vec3 F_Schlick(Vec3 f0,float VoH){ float f=std::pow(1.f-VoH,5.f); return f0+(Vec3{1,1,1}-f0)*f; }
inline Vec3 computeF0(Vec3 baseColor,float metallic,float specular){ float d=.08f*specular; return lerp({d,d,d},baseColor,metallic); }
inline float alphaFromRoughness(float perceptual){ float r=std::max(kMinRoughness,std::min(1.f,perceptual)); return r*r; }

struct Lobes { Vec3 diffuse, specular; };
// Reflected radiance per unit incident radiance from direction L (includes N.L). All vectors normalised.
inline Lobes evaluate(Vec3 N,Vec3 V,Vec3 L,Vec3 baseColor,float metallic,float roughness,float specular){
  float NoL=saturate(dot(N,L)); if(NoL<=0) return {{0,0,0},{0,0,0}};
  float NoV=std::max(dot(N,V),1e-4f); Vec3 H=normalize(V+L); float NoH=saturate(dot(N,H)), VoH=saturate(dot(V,H));
  float a=alphaFromRoughness(roughness); Vec3 F=F_Schlick(computeF0(baseColor,metallic,specular),VoH);
  Vec3 spec=F*(D_GGX(NoH,a)*V_SmithGGXCorrelated(NoV,NoL,a)*NoL);
  Vec3 diff=baseColor*((1.f-metallic)/kPi*NoL);
  return {diff,spec};
}
// Split-sum environment BRDF ("DFG" term): for a given N.V and roughness, the directional albedo of the specular lobe is
// F0*A + B. Integrated with GGX importance sampling (Hammersley) using the same D and V as evaluate(), so it is
// consistent with direct lighting. The renderer bakes it into a 32x32 LUT (R=A, G=B) sampled by Shaders.metal.
struct DFG { float A=0, B=0; };
inline float radicalInverse(uint32_t b){ b=(b<<16)|(b>>16); b=((b&0x55555555u)<<1)|((b&0xAAAAAAAAu)>>1); b=((b&0x33333333u)<<2)|((b&0xCCCCCCCCu)>>2);
  b=((b&0x0F0F0F0Fu)<<4)|((b&0xF0F0F0F0u)>>4); b=((b&0x00FF00FFu)<<8)|((b&0xFF00FF00u)>>8); return (float)b*2.3283064365386963e-10f; }
inline DFG integrateDFG(float NoV,float roughness,uint32_t samples=512){
  NoV=std::max(NoV,1e-4f); float a=alphaFromRoughness(roughness); Vec3 V{std::sqrt(1.f-NoV*NoV),NoV,0}; DFG r;
  for(uint32_t i=0;i<samples;i++){
    float u1=(i+.5f)/samples, u2=radicalInverse(i), phi=2*kPi*u2;
    float cosT=std::sqrt((1.f-u1)/(1.f+(a*a-1.f)*u1)), sinT=std::sqrt(1.f-cosT*cosT);
    Vec3 H{sinT*std::cos(phi),cosT,sinT*std::sin(phi)}; float VoH=dot(V,H); Vec3 L=H*(2.f*VoH)-V;
    float NoL=L.y, NoH=H.y; if(NoL<=0||VoH<=0) continue;
    float w=4.f*V_SmithGGXCorrelated(NoV,NoL,a)*NoL*VoH/NoH; float fc=std::pow(1.f-VoH,5.f);
    r.A+=w*(1.f-fc); r.B+=w*fc;
  }
  r.A/=samples; r.B/=samples; return r;
}
// Multiple-scattering energy compensation (Kulla-Conty style, as in Filament): scales the single-scattering
// specular so rough metals do not lose energy. dfgSum = A + B (directional albedo with F0 = 1).
inline Vec3 energyCompensation(Vec3 f0,float dfgSum){ float k=1.f/std::max(dfgSum,1e-3f)-1.f; return Vec3{1,1,1}+f0*k; }
// Tangent-space normal mapping. `sampled` is the raw texel in [0,1]. Tangent frame: T = dP/du, B = cross(N,T)*w = dP/dv.
// OpenGL-convention maps (+Y = image up = -v) negate Y; DirectX-convention maps (greenDown) do not.
inline Vec3 perturbNormal(Vec3 N,Vec3 T,float w,Vec3 sampled,float strength,bool greenDown){
  Vec3 nt{sampled.x*2.f-1.f,sampled.y*2.f-1.f,sampled.z*2.f-1.f};
  if(!greenDown) nt.y=-nt.y;
  nt.x*=strength; nt.y*=strength;
  T=normalize(T-N*dot(N,T)); Vec3 B=cross(N,T)*w;
  return normalize(T*nt.x+B*nt.y+N*nt.z);
}
}
