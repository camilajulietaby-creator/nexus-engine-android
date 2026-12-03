#include "GpuParticleSim.h"
namespace nx::particles {
bool GpuParticleSim::ensurePipeline(){
  if(pipe_.valid()) return true; if(!r_.computeSupported()) return false; rhi::IRenderDevice::ComputePipelineDesc d; d.function="cs_particles"; d.debugName="particles_sim"; pipe_=r_.device().createComputePipeline(d); return pipe_.valid(); }
void GpuParticleSim::release(){
  r_.removeComputeJobs(this); r_.removeParticleBuffers(inst_.data(),(uint32_t)inst_.size()); rhi::IRenderDevice& dev=r_.device(); if(state_.valid()) dev.destroy(state_); for(auto b:inst_) if(b.valid()) dev.destroy(b); if(pipe_.valid()) dev.destroy(pipe_); state_={}; inst_.clear(); pipe_={}; cap_=0; }
bool GpuParticleSim::configure(const ParticleEmitterC& in){
  if(!r_.computeSupported()) return false; c_=in; c_.maxParticles=std::max(1,std::min(20000,c_.maxParticles)); c_.lifeMax=std::max(c_.lifeMax,c_.lifeMin); c_.speedMax=std::max(c_.speedMax,c_.speedMin); c_.sheetCols=std::max(1,c_.sheetCols); c_.sheetRows=std::max(1,c_.sheetRows);
  if(!ensurePipeline()) return false;
  if(cap_!=(uint32_t)c_.maxParticles){
    r_.removeComputeJobs(this); r_.removeParticleBuffers(inst_.data(),(uint32_t)inst_.size()); rhi::IRenderDevice& dev=r_.device(); if(state_.valid()) dev.destroy(state_); for(auto b:inst_) if(b.valid()) dev.destroy(b); inst_.clear(); state_={}; cap_=0;
    const uint32_t n=(uint32_t)c_.maxParticles; std::vector<uint8_t> zeroS((size_t)n*sizeof(GpuParticleState),0), zeroI((size_t)n*sizeof(ParticleInstanceGPU),0);
    rhi::BufferDesc sd; sd.size=zeroS.size(); sd.usage=rhi::BufferUsage::Storage; sd.initialData=zeroS.data(); sd.debugName="GpuParticleState"; state_=dev.createBuffer(sd); if(!state_.valid()) return false;
    const uint32_t frames=std::max(1u,std::min(4u,dev.caps().framesInFlight));
    for(uint32_t i=0;i<frames;i++){ rhi::BufferDesc id; id.size=zeroI.size(); id.usage=rhi::BufferUsage::Storage; id.initialData=zeroI.data(); id.debugName="GpuParticleInstances"; rhi::BufferHandle b=dev.createBuffer(id); if(!b.valid()){ release(); return false; } inst_.push_back(b); }
    cap_=n; head_=0; }
  return true; }
uint32_t GpuParticleSim::update(float dt,const Mat4& world,Vec3 gravity,float scale){
  if(!cap_||!std::isfinite(dt)||dt<0.f) return 0; dt=std::min(dt,.1f); if(!std::isfinite(scale)) scale=1.f; scale=std::max(0.f,std::min(1.f,scale));
  uint32_t spawn=0;
  if(playing_&&!finished_){
    acc_+=c_.rate*scale*dt; uint32_t n=(uint32_t)std::min<float>(acc_,(float)cap_); acc_-=(float)n; if(acc_>(float)cap_) acc_=0.f; spawn+=n; emitTime_+=dt;
    if(startBurst_){ startBurst_=false; spawn+=(uint32_t)std::max(0,c_.burstCount); }
    if(!c_.loop&&emitTime_>=c_.duration){ finished_=true; } }
  if(pending_>0){ spawn+=(uint32_t)pending_; pending_=0; } spawn=std::min(spawn,cap_);
  clock_+=dt; frameSeed_=frameSeed_*1664525u+1013904223u;
  GpuParticleParams P{}; std::memcpy(P.world,world.m,sizeof P.world);
  P.gravity[0]=gravity.x*c_.gravity; P.gravity[1]=gravity.y*c_.gravity; P.gravity[2]=gravity.z*c_.gravity; P.gravity[3]=dt; P.force[0]=c_.force.x; P.force[1]=c_.force.y; P.force[2]=c_.force.z; P.force[3]=c_.drag;
  P.shape[0]=(float)(int)c_.shape; P.shape[1]=c_.shapeSize; P.shape[2]=c_.coneAngle*kPi/180.f; P.shape[3]=c_.turbulence;
  P.speedLife[0]=c_.speedMin; P.speedLife[1]=c_.speedMax; P.speedLife[2]=c_.lifeMin; P.speedLife[3]=c_.lifeMax; P.sizeCurve[0]=c_.sizeStart; P.sizeCurve[1]=c_.sizeEnd; P.sizeCurve[2]=c_.sizeVariance; P.sizeCurve[3]=c_.fadeIn;
  P.colorStart[0]=c_.colorStart.x; P.colorStart[1]=c_.colorStart.y; P.colorStart[2]=c_.colorStart.z; P.colorStart[3]=c_.alphaStart; P.colorEnd[0]=c_.colorEnd.x; P.colorEnd[1]=c_.colorEnd.y; P.colorEnd[2]=c_.colorEnd.z; P.colorEnd[3]=c_.alphaEnd;
  P.misc[0]=c_.intensity; P.misc[1]=c_.rotationMin*kPi/180.f; P.misc[2]=c_.rotationMax*kPi/180.f; P.misc[3]=c_.rotationSpeed*kPi/180.f; P.sheet[0]=(float)c_.sheetCols; P.sheet[1]=(float)c_.sheetRows; P.sheet[2]=c_.sheetFps; P.sheet[3]=clock_;
  P.u[0]=cap_; P.u[1]=head_%cap_; P.u[2]=spawn; P.u[3]=frameSeed_^c_.seed; head_=(head_+spawn)%cap_; spawned_+=spawn;
  P.flags[0]=clearReq_?1u:0u; clearReq_=false; const rhi::BufferHandle state=state_; const rhi::ComputePipelineHandle pipe=pipe_; const std::vector<rhi::BufferHandle> inst=inst_; const uint32_t cap=cap_;
  r_.addComputeJob(this,[=](rhi::IRenderDevice& dev,uint32_t ring){   // P (by value) carries the clear flag
    dev.beginComputePass("GpuParticles"); dev.setComputePipeline(pipe); dev.setComputeBuffer(state,0,0); dev.setComputeBuffer(inst[ring%inst.size()],0,1); dev.setComputeBytes(&P,sizeof P,2);
    dev.dispatchThreads(cap,1,1,std::min(64u,cap)); dev.endComputePass(); });
  return spawn; }
void GpuParticleSim::submit(TextureId tex){ if(!cap_||inst_.empty()) return; r_.submitParticleBuffer(inst_.data(),(uint32_t)inst_.size(),cap_,tex,c_.blend==ParticleBlend::Additive,(uint32_t)c_.sheetCols,(uint32_t)c_.sheetRows); }
}
