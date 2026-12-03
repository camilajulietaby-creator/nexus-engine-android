#include "ParticleSystem.h"
#include "../core/Log.h"
#include <algorithm>
#include <chrono>
#include <cmath>
namespace nx::particles {
ParticleSystem::ParticleSystem(World& w):w_(w){}
ParticleSystem::~ParticleSystem(){ stop(); }
ParticleSystem::Entry* ParticleSystem::ensure(ObjectId id){
  const Object* o=w_.find(id); if(!o||!o->particles) return nullptr;
  auto it=sims_.find(id); if(it==sims_.end()){ it=sims_.emplace(id,Entry{}).first; it->second.sim.configure(*o->particles); it->second.applied=*o->particles; it->second.configured=true; it->second.sim.reset();
    if(!o->particles->playOnStart||!running_) it->second.sim.pause(); }
  return &it->second; }
TextureId ParticleSystem::texture(Entry& e,const ParticleEmitterC& c){
  if(c.texture.empty()){ if(e.tex.valid()){ w_.renderer().textures().release(e.tex); e.tex={}; } e.texPath.clear(); e.texTried=false; return {}; }
  if(e.texPath!=c.texture){ if(e.tex.valid()){ w_.renderer().textures().release(e.tex); e.tex={}; } e.texPath=c.texture; e.texTried=false; }
  if(!e.texTried){ e.texTried=true; std::string err; e.tex=w_.renderer().textures().load(w_.resolve(c.texture),TextureUsage::BaseColor,&err);
    if(!e.tex.valid()&&reported_.insert(c.texture).second){ issues_.push_back("particle texture '"+c.texture+"': "+err); logWarn("particles","texture '"+c.texture+"' failed to load: "+err+" (using the soft round sprite)"); } }
  return e.tex; }
void ParticleSystem::start(){
  stop(); running_=true; issues_.clear(); reported_.clear();
  for(ObjectId id:w_.allIds()){ const Object* o=w_.find(id); if(!o||!o->particles) continue; Entry* e=ensure(id); if(!e) continue; e->sim.reset(); if(o->particles->playOnStart) e->sim.play(); else e->sim.pause(); } }
void ParticleSystem::stop(){
  for(auto& kv:sims_) if(kv.second.tex.valid()) w_.renderer().textures().release(kv.second.tex);
  sims_.clear(); running_=false; stats_={}; }
bool ParticleSystem::play(ObjectId id){ Entry* e=ensure(id); if(!e) return false; e->sim.play(); if(e->gpu) e->gpu->play(); return true; }
bool ParticleSystem::pause(ObjectId id){ Entry* e=ensure(id); if(!e) return false; e->sim.pause(); if(e->gpu) e->gpu->pause(); return true; }
bool ParticleSystem::stopEmitter(ObjectId id,bool clear){ Entry* e=ensure(id); if(!e) return false; e->sim.stop(clear); if(e->gpu) e->gpu->stop(clear); return true; }
bool ParticleSystem::restart(ObjectId id){ Entry* e=ensure(id); if(!e) return false; e->sim.reset(); e->sim.play(); if(e->gpu){ e->gpu->reset(); e->gpu->play(); } return true; }
bool ParticleSystem::burst(ObjectId id,int n){ Entry* e=ensure(id); if(!e) return false; e->sim.burst(n); if(e->gpu) e->gpu->burst(n); return true; }
bool ParticleSystem::isPlaying(ObjectId id)const{ auto it=sims_.find(id); return it!=sims_.end()&&it->second.sim.emitting(); }
size_t ParticleSystem::aliveCount(ObjectId id)const{ auto it=sims_.find(id); return it==sims_.end()?0:it->second.sim.alive(); }
bool ParticleSystem::finished(ObjectId id)const{ auto it=sims_.find(id); return it!=sims_.end()&&it->second.sim.finished(); }
bool ParticleSystem::applyPreset(ObjectId id,Preset p){ Object* o=w_.find(id); if(!o) return false; ParticleEmitterC c=makePreset(p); if(!o->particles) o->particles=c; else { c.seed=o->particles->seed; *o->particles=c; } w_.touch(); return true; }

void ParticleSystem::update(float dt,const Camera* cam,float aspect,bool submit){
  auto t0=std::chrono::steady_clock::now(); stats_.gpuEmitters=stats_.gpuCapacity=stats_.emitters=stats_.simulated=stats_.frozen=stats_.culled=stats_.drawn=stats_.spawned=stats_.refused=stats_.batches=0; stats_.alive=0;
  if(!running_||!(dt>=0.f)||!std::isfinite(dt)) return; dt*=std::max(0.f,std::min(8.f,settings.timeScale));
  w_.refreshTransforms(); const Vec3 g=w_.settings.physics.gravity;
  // forget sims of destroyed objects / removed components
  for(auto it=sims_.begin();it!=sims_.end();){ const Object* o=w_.find(it->first); if(!o||!o->particles){ if(it->second.tex.valid()) w_.renderer().textures().release(it->second.tex); it=sims_.erase(it); } else ++it; }
  std::vector<ObjectId> ids=w_.allIds(); std::vector<ObjectId> doomed;
  size_t total=0; for(auto& kv:sims_) total+=kv.second.sim.alive();
  Frustum fr; const bool haveCam=cam!=nullptr; if(haveCam) fr=Frustum::fromViewProj(cam->proj(aspect>0?aspect:1.f)*cam->view());
  struct Draw { Entry* e; Mat4 W; float dist; const ParticleEmitterC* c; bool gpu=false; }; std::vector<Draw> draws;
  for(ObjectId id:ids){
    Object* o=w_.find(id); if(!o||!o->particles) continue; Entry* e=ensure(id); if(!e) continue; stats_.emitters++;
    if(!e->configured||!(e->applied==*o->particles)){ e->sim.configure(*o->particles); e->applied=*o->particles; e->configured=true; }
    Mat4 W=w_.worldMatrix(id); Vec3 pos=W.transformPoint({0,0,0}); float dist=0; if(haveCam){ Vec3 d=pos-cam->position; dist=length(d); }
    const bool visible=w_.effectiveVisible(id);
    if(!visible){ stats_.frozen++; stats_.alive+=e->sim.alive(); continue; }
    if(haveCam&&dist>settings.simDistance){ stats_.frozen++; stats_.alive+=e->sim.alive(); continue; }
    float scale=1.f; if(haveCam&&settings.lodEnd>settings.lodStart){ float t=std::max(0.f,std::min(1.f,(dist-settings.lodStart)/(settings.lodEnd-settings.lodStart))); scale=1.f+(settings.lodMinEmission-1.f)*t; } scale*=std::max(0.f,std::min(1.f,settings.emissionScale));
    // GPU path (Stage 9.4): World-space emitters on a device with compute; anything else (or an allocation failure) uses the CPU simulation below
    if(o->particles->gpu&&o->particles->space==ParticleSpace::World&&GpuParticleSim::supported(w_.renderer())){
      if(!e->gpu) e->gpu=std::make_unique<GpuParticleSim>(w_.renderer());
      bool ok=true; if(!(e->gpuApplied==*o->particles)||!e->gpu->allocated()){ ok=e->gpu->configure(*o->particles); if(ok){ e->gpuApplied=*o->particles; if(!e->sim.emitting()) e->gpu->pause(); else e->gpu->play(); } }
      if(ok){ const uint32_t sp=e->gpu->update(dt,W,g,scale); stats_.gpuEmitters++; stats_.gpuCapacity+=e->gpu->capacity(); stats_.simulated++; stats_.spawned+=sp; if(submit) draws.push_back({e,W,dist,o->particles.operator->(),true}); continue; }
      e->gpu.reset(); }
    else if(e->gpu) e->gpu.reset();
    const size_t room=total<settings.maxTotalParticles?settings.maxTotalParticles-total:0;
    const size_t before=e->sim.alive(); size_t sp=e->sim.update(dt,W,g,scale,room); const size_t after=e->sim.alive();
    total=total+after-before; stats_.simulated++; stats_.spawned+=sp; stats_.alive+=after; if(room==0&&e->sim.emitting()&&o->particles->rate>0) stats_.refused++;
    if(e->sim.finished()&&o->particles->autoDestroy&&settings.allowAutoDestroy) doomed.push_back(id);
    if(!submit||after==0) continue;
    if(settings.frustumCull&&haveCam&&!fr.intersects(e->sim.bounds(W))){ stats_.culled++; continue; }
    draws.push_back({e,W,dist,o->particles.operator->()}); }
  if(submit){
    // alpha emitters far -> near, then additive ones (order independent)
    std::stable_sort(draws.begin(),draws.end(),[](const Draw& a,const Draw& b){ const bool aa=a.c->blend==ParticleBlend::Additive, ab=b.c->blend==ParticleBlend::Additive; if(aa!=ab) return !aa; return a.dist>b.dist; });
    for(Draw& d:draws){ if(d.gpu){ d.e->gpu->submit(texture(*d.e,*d.c)); stats_.drawn+=d.e->gpu->capacity(); stats_.batches++; continue; } scratch_.clear(); d.e->sim.build(scratch_,d.W,cam?cam->position:Vec3{},settings.sortAlpha&&cam&&d.c->blend==ParticleBlend::Alpha);
      if(scratch_.empty()) continue; TextureId tx=texture(*d.e,*d.c);
      w_.renderer().submitParticles(scratch_.data(),(uint32_t)scratch_.size(),tx,d.c->blend==ParticleBlend::Additive,(uint32_t)d.c->sheetCols,(uint32_t)d.c->sheetRows); stats_.drawn+=scratch_.size(); stats_.batches++; } }
  for(ObjectId id:doomed){ auto it=sims_.find(id); if(it!=sims_.end()){ if(it->second.tex.valid()) w_.renderer().textures().release(it->second.tex); sims_.erase(it); } w_.destroy(id); }
  stats_.updateMs=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-t0).count(); }
}
