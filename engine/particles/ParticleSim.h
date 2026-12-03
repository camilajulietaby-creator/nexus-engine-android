#pragma once
// CPU particle simulation of ONE emitter (structure-of-arrays, swap-remove, deterministic xorshift RNG). The GPU only draws the result
// (instanced sprites, see Renderer::submitParticles); GPU-side simulation (compute) is NOT implemented.
#include "../render/GpuTypes.h"
#include "../world/Components9.h"
#include <algorithm>
#include <cstdint>
#include <string>
#include <vector>
namespace nx::particles {
enum class Preset:uint8_t { Fire, Smoke, Explosion, Sparks, Magic, Rain, Dust };
const char* toString(Preset p);
bool presetFromString(const std::string& s,Preset& out);
ParticleEmitterC makePreset(Preset p);                    // sensible, performance-conscious defaults (small particle counts)

class ParticleSim {
public:
  void configure(const ParticleEmitterC& c);              // takes effect immediately; shrinking maxParticles drops the oldest-index particles
  const ParticleEmitterC& settings()const{ return c_; }
  void reset();                                           // kills everything, reseeds, rewinds the emission clock (stays playing state as is)
  void play(){ playing_=true; if(finishedEmit_){ emitTime_=0; finishedEmit_=false; startBurst_=true; } } void pause(){ playing_=false; }
  void stop(bool clear){ playing_=false; finishedEmit_=true; if(clear) kill(); }       // stop emitting; alive particles live out unless clear
  bool playing()const{ return playing_; } bool emitting()const{ return playing_&&!finishedEmit_; }
  void burst(int n){ pendingBurst_+=std::max(0,n); }
  // Advances by dt (clamped to 0.1 s). `world`: emitter transform. `gravity`: scene gravity. emissionScale: 0..1 LOD / budget factor. budget: max particles
  // this call may spawn (global cap). Returns the number spawned.
  size_t update(float dt,const Mat4& world,Vec3 gravity,float emissionScale=1.f,size_t budget=~(size_t)0);
  size_t alive()const{ return age_.size(); }
  bool finished()const{ return finishedEmit_&&age_.empty(); }          // emission over (non-looping end or stop()) and every particle dead
  // Appends one instance per live particle. World-space result. sort: back-to-front from camPos (alpha blending).
  void build(std::vector<ParticleInstanceGPU>& out,const Mat4& world,Vec3 camPos,bool sort) const;
  AABB bounds(const Mat4& world)const;                    // conservative box around live particles (world space); empty box when none
  uint64_t totalSpawned()const{ return spawned_; }
private:
  void kill(){ px_.clear(); py_.clear(); pz_.clear(); vx_.clear(); vy_.clear(); vz_.clear(); age_.clear(); life_.clear(); size_.clear(); rot_.clear(); rotv_.clear(); seedv_.clear(); }
  void spawn(size_t n,const Mat4& world,float stepOffset,Vec3 localGravity);
  void step(float dt,Vec3 localGravity,const Mat4& toLocal);
  float rnd(){ rng_^=rng_<<13; rng_^=rng_>>17; rng_^=rng_<<5; return (float)(rng_&0xFFFFFF)*(1.f/16777216.f); }
  ParticleEmitterC c_; bool playing_=true, finishedEmit_=false, startBurst_=true, warmed_=false; float emitTime_=0, acc_=0, clock_=0; int pendingBurst_=0; uint32_t rng_=1; uint64_t spawned_=0;
  std::vector<float> px_,py_,pz_,vx_,vy_,vz_,age_,life_,size_,rot_,rotv_,seedv_;
};
}
