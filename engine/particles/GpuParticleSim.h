#pragma once
// One GPU-simulated emitter (Stage 9.4). State lives in a storage buffer that only compute touches; every frame a compute job (Renderer::addComputeJob) runs `cs_particles`
// (platform/ios/App/Particles.metal; CPU reference: GpuParticleKernel.h) and writes this frame's ParticleInstanceGPU ring slot, which Renderer::submitParticleBuffer draws.
// Limits vs the CPU path: World space only, no back-to-front sorting, no per-frame cap by budget (capacity = maxParticles), dead slots still cost a (discarded) quad.
#include "../render/Renderer.h"
#include "../world/Components9.h"
#include "GpuParticleKernel.h"
namespace nx::particles {
class GpuParticleSim {
public:
  explicit GpuParticleSim(Renderer& r):r_(r){}
  ~GpuParticleSim(){ release(); }
  GpuParticleSim(const GpuParticleSim&)=delete; GpuParticleSim& operator=(const GpuParticleSim&)=delete;
  static bool supported(const Renderer& r){ return r.computeSupported(); }
  bool configure(const ParticleEmitterC& c);             // (re)allocates when maxParticles changes; false when compute is unavailable / allocation failed
  void play(){ playing_=true; if(finished_){ finished_=false; emitTime_=0; startBurst_=true; } } void pause(){ playing_=false; } void stop(bool clear){ playing_=false; finished_=true; if(clear) clearReq_=true; }
  void burst(int n){ pending_+=std::max(0,n); } void reset(){ clearReq_=true; emitTime_=0; acc_=0; finished_=false; startBurst_=true; head_=0; }
  // Emission bookkeeping on the CPU + queueing of the compute job for this frame. `world`: emitter matrix. Returns the number of particles spawned this frame.
  uint32_t update(float dt,const Mat4& world,Vec3 gravity,float emissionScale);
  void submit(TextureId tex);                              // queues the draw (call after update, before Renderer::render)
  uint32_t capacity()const{ return cap_; } bool allocated()const{ return cap_>0; } bool emitting()const{ return playing_&&!finished_; }
  uint64_t spawnedTotal()const{ return spawned_; }
  const ParticleEmitterC& settings()const{ return c_; }
  void release();
private:
  bool ensurePipeline();
  Renderer& r_; ParticleEmitterC c_; uint32_t cap_=0; rhi::BufferHandle state_; std::vector<rhi::BufferHandle> inst_; rhi::ComputePipelineHandle pipe_; bool playing_=true, finished_=false, startBurst_=true, clearReq_=false;
  float emitTime_=0, acc_=0, clock_=0; int pending_=0; uint32_t head_=0, frameSeed_=1; uint64_t spawned_=0;
};
}
