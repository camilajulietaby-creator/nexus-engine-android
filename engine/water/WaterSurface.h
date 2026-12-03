#pragma once
// Gerstner wave field of a water body (pure math, no renderer). Phase uses WORLD x / z so neighbouring bodies line up. Used by the mesh update AND by the height queries,
// so what the physics / scripts see is what is drawn.
#include "../world/Components9.h"
#include <cmath>
namespace nx::water {
struct WaveSet {
  struct W { float k=0, A=0, omega=0, dx=1, dz=0, QA=0; }; W w[3]; int n=0; float choppiness=0; float maxAmplitude=0, maxHorizontal=0;
  static WaveSet from(const WaterC& c){ WaveSet s; s.choppiness=c.choppiness; int active=0; for(int i=0;i<3;i++) if(c.waves[i].amplitude>1e-5f&&c.waves[i].wavelength>1e-3f) active++;
    for(int i=0;i<3;i++){ const WaveC& v=c.waves[i]; if(!(v.amplitude>1e-5f)||!(v.wavelength>1e-3f)) continue; W& o=s.w[s.n++]; o.k=2.f*kPi/v.wavelength; o.A=v.amplitude; o.omega=v.speed*o.k; float a=v.direction*kPi/180.f; o.dx=std::cos(a); o.dz=std::sin(a);
      o.QA=c.choppiness/(o.k*(float)active); s.maxAmplitude+=o.A; s.maxHorizontal+=o.QA; }
    return s; }
  // Point whose REST position is (x,z): displacement and (optionally) the surface normal there.
  void eval(float x,float z,double t,Vec3& d,Vec3* nrm)const{ d={0,0,0}; float nx=0,nz=0,ny=1;
    for(int i=0;i<n;i++){ const W& v=w[i]; double wt=v.omega*t; wt=std::fmod(wt,2.0*kPi); float ph=v.k*(v.dx*x+v.dz*z)-(float)wt; float c=std::cos(ph), s=std::sin(ph); d.x+=v.QA*v.dx*c; d.z+=v.QA*v.dz*c; d.y+=v.A*s; nx-=v.dx*v.k*v.A*c; nz-=v.dz*v.k*v.A*c; ny-=v.QA*v.k*s; }
    if(nrm){ *nrm=normalize(Vec3{nx,ny,nz}); } }
  // Surface height offset (relative to the rest level) above world position (wx,wz).
  float height(float wx,float wz,double t)const{ if(n==0) return 0.f; float x=wx,z=wz; Vec3 d; for(int it=0;it<3;it++){ eval(x,z,t,d,nullptr); x=wx-d.x; z=wz-d.z; } eval(x,z,t,d,nullptr); return d.y; }
};
}
