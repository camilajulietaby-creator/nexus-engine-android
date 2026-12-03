#pragma once
// Stage 9.4 GPU particles: data layout + the kernel body for ONE particle (thread). This C++ function is the REFERENCE of platform/ios/App/Particles.metal `cs_particles`
// (same integer hash, same formulas). The unit tests run it through the mock device's compute execution; the Metal port itself is UNVERIFIED (no Metal toolchain here).
// Ring-buffer emission: the CPU decides how many particles spawn this frame (rate accumulator) and the kernel re-initialises slots [spawnStart, spawnStart+spawnCount) mod capacity.
#include "../core/Math.h"
#include "../render/GpuTypes.h"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
namespace nx::particles {
struct GpuParticleState { float pos[3], age; float vel[3], life; float size, rot, rotv, seed; };       // 48 bytes; life == 0 -> dead slot
static_assert(sizeof(GpuParticleState)==48,"must match GpuParticle in Particles.metal");
struct GpuParticleParams {                                                                              // 12 x float4 + 4 x uint = 208 bytes (constant buffer)
  float world[16];       // emitter matrix, column-major (Mat4::m)
  float gravity[4];      // xyz = scene gravity * gravity scale, w = dt
  float force[4];        // xyz = constant force, w = drag (1/s)
  float shape[4];        // x = shape (Point 0, Sphere 1, Box 2, Cone 3, Circle 4), y = shape size, z = cone angle (rad), w = turbulence
  float speedLife[4];    // speedMin, speedMax, lifeMin, lifeMax
  float sizeCurve[4];    // sizeStart, sizeEnd, sizeVariance, fadeIn
  float colorStart[4];   // rgb (linear), alphaStart
  float colorEnd[4];     // rgb, alphaEnd
  float misc[4];         // intensity, rotationMin (rad), rotationMax (rad), rotationSpeed (rad/s)
  float sheet[4];        // cols, rows, fps, clock (s)
  uint32_t u[4];         // capacity, spawnStart, spawnCount, frameSeed
  uint32_t flags[4];     // x bit 0: clear every slot this frame (kills the population without touching the buffer from the CPU while the GPU may still read it)
};
static_assert(sizeof(GpuParticleParams)==64+9*16+16+16,"layout");
namespace gk {
inline uint32_t pcg(uint32_t v){ uint32_t s=v*747796405u+2891336453u; uint32_t w=((s>>((s>>28u)+4u))^s)*277803737u; return (w>>22u)^w; }
inline float u01(uint32_t h){ return (float)(h>>8)*(1.f/16777216.f); }
inline float lat(int x,int y,int z){ return u01(pcg((uint32_t)x*73856093u^(uint32_t)y*19349663u^(uint32_t)z*83492791u)); }
inline float vnoise(float x,float y,float z){
  float fx=std::floor(x),fy=std::floor(y),fz=std::floor(z); float tx=x-fx,ty=y-fy,tz=z-fz; tx=tx*tx*(3.f-2.f*tx); ty=ty*ty*(3.f-2.f*ty); tz=tz*tz*(3.f-2.f*tz);
  const int ix=(int)fx, iy=(int)fy, iz=(int)fz; auto h=[&](int i,int j,int k){ return lat(ix+i,iy+j,iz+k); };
  float a=h(0,0,0)+(h(1,0,0)-h(0,0,0))*tx, b=h(0,1,0)+(h(1,1,0)-h(0,1,0))*tx, c=h(0,0,1)+(h(1,0,1)-h(0,0,1))*tx, d=h(0,1,1)+(h(1,1,1)-h(0,1,1))*tx;
  float e=a+(b-a)*ty, f=c+(d-c)*ty; return e+(f-e)*tz; }
inline Vec3 xformPoint(const float* m,Vec3 p){ return {m[0]*p.x+m[4]*p.y+m[8]*p.z+m[12],m[1]*p.x+m[5]*p.y+m[9]*p.z+m[13],m[2]*p.x+m[6]*p.y+m[10]*p.z+m[14]}; }
inline Vec3 xformDir(const float* m,Vec3 d){ return {m[0]*d.x+m[4]*d.y+m[8]*d.z,m[1]*d.x+m[5]*d.y+m[9]*d.z,m[2]*d.x+m[6]*d.y+m[10]*d.z}; }
}
// The kernel for particle `gid` (< capacity): spawn / integrate, then write the render instance. dead slots get size 0 and alpha 0 (the quad is discarded).
inline void gpuParticleStep(const GpuParticleParams& P,GpuParticleState* st,ParticleInstanceGPU* out,uint32_t gid){
  using namespace gk; GpuParticleState s=st[gid]; if(P.flags[0]&1u){ std::memset(&s,0,sizeof s); st[gid]=s; std::memset(&out[gid],0,sizeof(ParticleInstanceGPU)); return; } const float dt=P.gravity[3]; const uint32_t cap=P.u[0], start=P.u[1], count=P.u[2];
  const uint32_t rel=(gid+cap-start%cap)%cap;
  if(rel<count){                                                           // ---- spawn ----
    uint32_t h=pcg(gid*2654435761u^pcg(P.u[3])); int k=0; auto rnd=[&]{ h=pcg(h+(uint32_t)(++k)*0x9E3779B9u); return u01(h); };
    const int shape=(int)P.shape[0]; const float sz=P.shape[1]; Vec3 p{0,0,0};
    switch(shape){
      case 1: { float z=rnd()*2.f-1.f, a=rnd()*2.f*kPi, r=std::sqrt(std::max(0.f,1.f-z*z)); float rr=std::cbrt(rnd()); p={r*std::cos(a)*sz*rr,z*sz*rr,r*std::sin(a)*sz*rr}; break; }
      case 2: p={(rnd()*2.f-1.f)*sz,(rnd()*2.f-1.f)*sz*.1f,(rnd()*2.f-1.f)*sz}; break;
      case 3: case 4: { float a=rnd()*2.f*kPi, rr=std::sqrt(rnd())*sz; p={std::cos(a)*rr,0,std::sin(a)*rr}; break; }
      default: break; }
    Vec3 d{0,1,0}; const float cone=P.shape[2];
    if(shape==1){ float l=length(p); d=l>1e-5f?p*(1.f/l):Vec3{0,1,0}; }
    else if(cone>0.f){ float ang=cone*std::sqrt(rnd()), az=rnd()*2.f*kPi; d={std::sin(ang)*std::cos(az),std::cos(ang),std::sin(ang)*std::sin(az)}; }
    const float speed=P.speedLife[0]+(P.speedLife[1]-P.speedLife[0])*rnd(); const float life=std::max(1e-3f,P.speedLife[2]+(P.speedLife[3]-P.speedLife[2])*rnd());
    Vec3 W=xformPoint(P.world,p), V=xformDir(P.world,d*speed); const float adv=std::min(dt*rnd(),life*.99f);
    s.pos[0]=W.x+V.x*adv; s.pos[1]=W.y+V.y*adv; s.pos[2]=W.z+V.z*adv; s.vel[0]=V.x; s.vel[1]=V.y; s.vel[2]=V.z; s.age=adv; s.life=life;
    s.size=1.f+(rnd()*2.f-1.f)*P.sizeCurve[2]; s.rot=P.misc[1]+(P.misc[2]-P.misc[1])*rnd(); s.rotv=P.misc[3]*(rnd()>.5f?1.f:-1.f); s.seed=rnd(); }
  else if(s.life>0.f&&s.age<s.life){                                      // ---- integrate ----
    s.age+=dt;
    if(s.age>=s.life){ s.life=0.f; }
    else { const float drag=std::exp(-P.force[3]*dt); float ax=P.gravity[0]+P.force[0], ay=P.gravity[1]+P.force[1], az=P.gravity[2]+P.force[2];
      const float turb=P.shape[3]; if(turb>0.f){ float t=P.sheet[3]*.7f+s.seed*10.f, kk=.6f; ax+=(vnoise(s.pos[0]*kk+t,s.pos[1]*kk,s.pos[2]*kk)-.5f)*2.f*turb; ay+=(vnoise(s.pos[0]*kk,s.pos[1]*kk+t+17.f,s.pos[2]*kk)-.5f)*2.f*turb; az+=(vnoise(s.pos[0]*kk,s.pos[1]*kk,s.pos[2]*kk+t+41.f)-.5f)*2.f*turb; }
      s.vel[0]=(s.vel[0]+ax*dt)*drag; s.vel[1]=(s.vel[1]+ay*dt)*drag; s.vel[2]=(s.vel[2]+az*dt)*drag; s.pos[0]+=s.vel[0]*dt; s.pos[1]+=s.vel[1]*dt; s.pos[2]+=s.vel[2]*dt; s.rot+=s.rotv*dt; } }
  st[gid]=s;
  ParticleInstanceGPU& o=out[gid]; const bool alive=s.life>0.f&&s.age<s.life;
  if(!alive){ std::memset(&o,0,sizeof o); return; }
  const float t=s.age/s.life; o.pos[0]=s.pos[0]; o.pos[1]=s.pos[1]; o.pos[2]=s.pos[2]; o.size=(P.sizeCurve[0]+(P.sizeCurve[1]-P.sizeCurve[0])*t)*s.size;
  float a=P.colorStart[3]+(P.colorEnd[3]-P.colorStart[3])*t; if(P.sizeCurve[3]>0.f&&t<P.sizeCurve[3]) a*=t/P.sizeCurve[3];
  for(int c=0;c<3;c++) o.color[c]=(P.colorStart[c]+(P.colorEnd[c]-P.colorStart[c])*t)*P.misc[0]; o.color[3]=std::max(0.f,std::min(1.f,a)); o.rotation=s.rot;
  const float cols=P.sheet[0], rows=P.sheet[1], frames=cols*rows; o.frame=frames>1.f?(P.sheet[2]>0.f?std::floor(std::fmod(s.age*P.sheet[2],frames)):std::min(frames-1.f,std::floor(t*frames))):0.f; o.pad0=o.pad1=0.f; }
}
