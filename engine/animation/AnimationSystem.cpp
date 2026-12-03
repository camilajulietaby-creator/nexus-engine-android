#include "AnimationSystem.h"
#include "../core/JobSystem.h"
#include "../core/Log.h"
#include "../physics/ScenePhysics.h"
#include <chrono>
namespace nx::anim {
AnimationSystem::AnimationSystem(World& w,JobSystem* j):world_(w),jobs_(j){}
AnimationSystem::~AnimationSystem(){ if(phys_) bindPhysics(nullptr); }
void AnimationSystem::issue(const std::string& m){ if(issueSet_.insert(m).second&&issues_.size()<64){ issues_.push_back(m); logWarn("anim",m); } }
void AnimationSystem::bindPhysics(phys::ScenePhysics* p){
  if(phys_) for(auto& kv:entries_) if(kv.second.preStep){ phys_->removePreStep(kv.second.preStep); kv.second.preStep=0; }
  phys_=p; }
std::shared_ptr<const AnimationController> AnimationSystem::loadController(const std::string& rel){
  auto it=ctrls_.find(rel); if(it!=ctrls_.end()) return it->second;
  auto c=std::make_shared<AnimationController>(); std::string err; std::shared_ptr<const AnimationController> r;
  if(AnimationController::load(world_.resolve(rel),*c,&err)) r=c; else issue("controller '"+rel+"': "+err);
  ctrls_[rel]=r; return r; }
void AnimationSystem::drop(ObjectId id){
  auto it=entries_.find(id); if(it==entries_.end()) return; if(phys_&&it->second.preStep) phys_->removePreStep(it->second.preStep); entries_.erase(it); }

AnimationSystem::Entry* AnimationSystem::ensureEntry(ObjectId id,Object& o){
  const ModelInstance* mi=world_.modelInstance(id); ModelHandle mh=world_.modelHandleOf(id); if(!mi||!mh.valid()) return nullptr;
  const uint64_t key=((uint64_t)mi->root.gen<<32)|mi->root.index; auto it=entries_.find(id);
  if(it!=entries_.end()&&it->second.instKey==key) return &it->second;
  if(it!=entries_.end()) drop(id);                                       // the model was re-instantiated (reload, GPU/CPU switch): rebuild
  const ModelAsset* asset=world_.assets().get(mh); if(!asset) return nullptr;
  const uint64_t rk=((uint64_t)mh.gen<<32)|mh.index; auto& rd=rigs_[rk];
  if(!rd){ auto r=std::make_shared<RigData>(); std::string err; if(!buildModelRig(asset->data,r->rig,&err)){ issue("object "+std::to_string(id)+": cannot build the rig: "+err); return nullptr; }
    for(const std::string& w:r->rig.warnings) issue("model '"+asset->key+"': "+w); rd=r; }
  Entry e; e.id=id; e.instKey=key; e.rig=rd; const ModelRig& rig=rd->rig;
  if(rig.empty()){ issue("object "+std::to_string(id)+": the model has no skeleton or animation to drive"); }
  e.an=std::make_unique<Animator>(rig.skeleton,rig.clips,nullptr);
  e.boneNode=rig.boneToNode;
  for(const SkinPart& sp:mi->skinParts){ Part p; p.sp=sp; if(sp.skin>=0&&sp.skin<(int)rig.skins.size()){ const SkinBinding& sb=rig.skins[(size_t)sp.skin]; p.palette.resize(sb.jointBone.size());
      std::vector<Mat4> bg; rig.skeleton->bindGlobals(bg); std::vector<Mat4> jg; for(int b:sb.jointBone) jg.push_back(bg[(size_t)b]);
      if(sp.mesh>=0&&sp.mesh<(int)asset->data.meshes.size()) for(const ModelPrimitive& pr:asset->data.meshes[(size_t)sp.mesh].primitives) p.padding=std::max(p.padding,computeSkinPadding(pr.mesh,jg)); p.padding*=1.1f; }
    if(sp.cpu&&sp.mesh>=0&&sp.mesh<(int)asset->data.meshes.size()) p.cpuVerts.resize(asset->data.meshes[(size_t)sp.mesh].primitives.size());
    e.parts.push_back(std::move(p)); }
  auto r=entries_.emplace(id,std::move(e)); Entry& en=r.first->second; if(o.animator) applyComponent(en,*o.animator,o); return &en; }

void AnimationSystem::applyComponent(Entry& e,const AnimatorC& c,const Object&){
  Animator& an=*e.an; const bool first=!e.hasApplied; const AnimatorC old=e.applied; e.applied=c; e.hasApplied=true;
  if(first||old.controller!=c.controller){ e.ctrl=c.controller.empty()?nullptr:loadController(c.controller); an.setController(e.ctrl); e.applied.clip.clear(); if(e.ctrl) an.setController(e.ctrl); }
  an.rootMotion.enabled=c.rootMotion!=RootMotionMode::None;
  an.setSpeed(c.speed);
  if(!e.ctrl){
    std::string clip=c.clip; if(clip.empty()){ auto names=e.rig->rig.clips->names(); if(!names.empty()) clip=names[0]; }
    if(!clip.empty()&&(first||old.clip!=c.clip||old.controller!=c.controller||old.loop!=c.loop)){
      PlayOptions po; po.fade=first?0.f:.2f; po.startTime=first?c.startTime:-1.f; po.speed=1.f; po.loop=c.loop?PlayLoop::Loop:PlayLoop::Once;
      if(!an.play(clip,po)) issue("object "+std::to_string(e.id)+": animation clip '"+clip+"' not found in the model"); } }
  if(first&&!c.playOnStart) an.pause(); else if(!first&&old.playOnStart!=c.playOnStart){ if(c.playOnStart) an.resume(); else an.pause(); }
  an.onEvent=[this,id=e.id](const AnimEvent& ev,const std::string& clip){ if(onEvent) onEvent(id,ev,clip); }; }

Animator* AnimationSystem::animator(ObjectId id){ auto it=entries_.find(id); return it==entries_.end()?nullptr:it->second.an.get(); }
const ModelRig* AnimationSystem::rig(ObjectId id)const{ auto it=entries_.find(id); return it==entries_.end()?nullptr:&it->second.rig->rig; }
std::vector<ObjectId> AnimationSystem::animatedObjects()const{ std::vector<ObjectId> v; for(auto& kv:entries_) v.push_back(kv.first); std::sort(v.begin(),v.end()); return v; }
void AnimationSystem::setEnabled(ObjectId id,bool on){ auto it=entries_.find(id); if(it!=entries_.end()) it->second.on=on; }
bool AnimationSystem::enabled(ObjectId id)const{ auto it=entries_.find(id); return it!=entries_.end()&&it->second.on; }
uint32_t AnimationSystem::instanceKeyOf(ObjectId id)const{ auto it=entries_.find(id); return it==entries_.end()?0u:(uint32_t)it->second.instKey; }
bool AnimationSystem::boneBounds(ObjectId id,AABB& b)const{ auto it=entries_.find(id); if(it==entries_.end()||!it->second.hasBounds) return false; b=it->second.bounds; return true; }
bool AnimationSystem::boneWorld(ObjectId id,const std::string& bone,Mat4& out){
  auto it=entries_.find(id); if(it==entries_.end()) return false; int b=it->second.rig->rig.skeleton->find(bone); if(b<0) return false;
  const ModelInstance* mi=world_.modelInstance(id); if(!mi) return false; world_.refreshTransforms(); const auto& G=it->second.an->globals(); out=world_.scene().get(mi->root).world*G[(size_t)b]; return true; }

// ---- pose -> matrices / CPU skinning (thread safe: touches only the entry) ----
void AnimationSystem::evalParts(Entry& e,const Pose&,const std::vector<Mat4>& globals){
  const ModelRig& rig=e.rig->rig; bool any=false; AABB all{};
  for(Part& p:e.parts){ if(p.sp.skin<0||p.sp.skin>=(int)rig.skins.size()) continue; const SkinBinding& sb=rig.skins[(size_t)p.sp.skin];
    computeSkinMatrices(*rig.skeleton,globals,p.palette,&sb.jointBone,&sb.inverseBind); p.bounds=poseBounds(globals,sb.jointBone,p.padding);
    if(!any){ all=p.bounds; any=true; } else { all.min=vmin(all.min,p.bounds.min); all.max=vmax(all.max,p.bounds.max); } }
  if(any){ e.bounds=all; e.hasBounds=true; } }
// ---- serial: engine writes ----
void AnimationSystem::applyParts(Entry& e,const Pose& pose){
  Renderer& R=world_.renderer(); const ModelInstance* mi=world_.modelInstance(e.id); if(!mi) return; const ModelAsset* asset=world_.assets().get(world_.modelHandleOf(e.id));
  for(Part& p:e.parts){
    if(p.sp.slot==kNoSkin) continue; R.setSkinBounds(p.sp.slot,p.bounds);
    if(!p.sp.cpu){ R.setSkinPalette(p.sp.slot,p.palette.data(),(uint32_t)p.palette.size()); }
    else if(asset&&p.sp.mesh>=0&&p.sp.mesh<(int)asset->data.meshes.size()){ const auto& prims=asset->data.meshes[(size_t)p.sp.mesh].primitives;
      for(size_t k=0;k<prims.size()&&k<p.sp.dyn.size()&&k<p.cpuVerts.size();k++){ if(p.sp.dyn[k]==kNoSkin||p.cpuVerts[k].empty()) continue; R.updateDynamicMesh(p.sp.dyn[k],p.cpuVerts[k].data(),p.cpuVerts[k].size()); } } }
  if(settings.applyToScene){ Scene& sc=world_.scene();
    for(size_t b=0;b<e.boneNode.size()&&b<pose.local.size();b++){ int ni=e.boneNode[b]; if(ni<0||(size_t)ni>=mi->nodes.size()||!mi->nodes[(size_t)ni].valid()||!sc.alive(mi->nodes[(size_t)ni])) continue;
      Node& n=sc.get(mi->nodes[(size_t)ni]); n.position=pose.local[b].t; n.rotation=pose.local[b].r; n.scale=pose.local[b].s; } } }
void AnimationSystem::applyRoot(Entry& e,const Object& o,float dt){
  const AnimatorC& c=*o.animator; RootDelta d=e.an->consumeRootMotion(); if(!settings.applyRootMotion){ e.rootVel={}; return; } if(c.rootMotion==RootMotionMode::None||(d.yaw==0.f&&d.pos.x==0.f&&d.pos.y==0.f&&d.pos.z==0.f)) { if(c.rootMotion==RootMotionMode::Character&&dt>0) e.rootVel={}; return; }
  Transform wt=world_.worldTransform(e.id); Vec3 wd=wt.rotation.rotate(mulv(d.pos,wt.scale));
  if(c.rootMotion==RootMotionMode::Transform){ wt.position=wt.position+wd; wt.rotation=(wt.rotation*yawQuat(d.yaw)).normalized(); world_.setWorldTransform(e.id,wt); return; }
  // Character: the controller moves the object (physics owns the position); the heading is applied directly
  if(dt>0) e.rootVel={wd.x/dt,0,wd.z/dt};
  if(d.yaw!=0.f){ wt.rotation=(wt.rotation*yawQuat(d.yaw)).normalized(); world_.setWorldTransform(e.id,wt); } }

void AnimationSystem::update(float dt,const Camera* view,float aspect){
  auto t0=std::chrono::steady_clock::now(); stats=AnimationStats{}; dt=settings.paused?0.f:dt*settings.timeScale;
  // ---- 1. entries follow the World (components, instances) ----
  if(world_.revision()!=knownRev_||pendingModels_){ knownRev_=world_.revision(); pendingModels_=false; std::vector<ObjectId> ids=world_.allIds(); order_.clear();
    for(ObjectId id:ids){ Object* o=world_.find(id); if(!o||!o->animator||!o->model) continue; order_.push_back(id); Entry* e=ensureEntry(id,*o); if(!e){ stats.pending++; pendingModels_=true; continue; }
      if(!e->hasApplied||!(e->applied==*o->animator)) applyComponent(*e,*o->animator,*o); }
    std::vector<ObjectId> gone; for(auto& kv:entries_){ Object* o=world_.find(kv.first); if(!o||!o->animator||!o->model) gone.push_back(kv.first); } for(ObjectId id:gone) drop(id); }
  work_.clear(); for(ObjectId id:order_){ auto it=entries_.find(id); if(it!=entries_.end()&&it->second.on) work_.push_back(&it->second); }
  stats.animators=(uint32_t)work_.size();
  // ---- 2. culling decision + physics hooks (serial) ----
  Frustum fr{}; bool haveFr=false; const RenderSettings& rs=world_.renderer().settings;
  if(view){ fr=Frustum::fromViewProj(view->proj(view->aspect>0?view->aspect:aspect)*view->view()); haveFr=true; }
  for(Entry* e:work_){ Object* o=world_.find(e->id); if(!o) continue; const ModelInstance* mi=world_.modelInstance(e->id);
    if(!(e->applied==*o->animator)) applyComponent(*e,*o->animator,*o);       // component edited directly (no revision bump)
    bool cull=false;
    if(settings.cull&&o->animator->cullInvisible){
      if(!world_.effectiveVisible(e->id)) cull=true;
      else if(haveFr&&mi&&e->hasBounds){ AABB wb=e->bounds.transformed(world_.scene().get(mi->root).world); Vec3 m{settings.cullMargin,settings.cullMargin,settings.cullMargin}; wb.min=wb.min-m; wb.max=wb.max+m;
        if(!fr.intersects(wb)){ Vec3 c=(wb.min+wb.max)*.5f; float rad=length(wb.max-wb.min)*.5f; bool shadowsReach=rs.shadows.enabled&&length(c-view->position)-rad<rs.shadows.maxDistance; cull=!shadowsReach; } } }
    e->culled=cull; if(cull) stats.culled++; else stats.evaluated++;
    if(phys_&&settings.autoCharacterParams){ if(phys::CharacterController* cc=phys_->character(e->id)){ Animator& an=*e->an;
        an.setBool("Grounded",cc->grounded()); an.setFloat("VerticalSpeed",cc->state().velocity.y); Vec3 mv=cc->state().moved; float fd=phys_->fixedDt(); const float gs=fd>0?std::sqrt(mv.x*mv.x+mv.z*mv.z)/fd:0.f; an.setFloat("GroundSpeed",gs); if(an.paramIndex("GroundSpeed")<0) an.setFloat("Speed",gs);   // the standard humanoid controller (makeHumanoidController) blends on "Speed"
        if(!e->preStep&&o->animator->rootMotion==RootMotionMode::Character){ ObjectId id=e->id; e->preStep=phys_->addPreStep([this,id](float fixed){ auto it=entries_.find(id); if(it==entries_.end()) return;
            if(phys::CharacterController* c2=phys_->character(id)) c2->move(it->second.rootVel,fixed); }); } } } }
  // ---- 3. evaluation (parallel over characters) ----
  auto run=[&](size_t b,size_t en){ for(size_t i=b;i<en;i++){ Entry& e=*work_[i]; e.an->update(dt,!e.culled);
      if(!e.culled&&e.an->poseValid()){ const auto& g=e.an->globals(); evalParts(e,e.an->pose(),g);
        for(Part& p:e.parts){ if(!p.sp.cpu||p.sp.skin<0) continue; const ModelAsset* a=world_.assets().get(world_.modelHandleOf(e.id)); if(!a||p.sp.mesh<0||p.sp.mesh>=(int)a->data.meshes.size()) continue;
          const auto& prims=a->data.meshes[(size_t)p.sp.mesh].primitives; for(size_t k=0;k<prims.size()&&k<p.cpuVerts.size();k++) if(!prims[k].mesh.skin.empty()) skinMesh(prims[k].mesh,p.palette.data(),p.palette.size(),p.cpuVerts[k]); } } } };
  if(jobs_&&work_.size()>=8) jobs_->parallelFor(work_.size(),2,run); else run(0,work_.size());
  // ---- 4. engine writes + root motion (serial) ----
  for(Entry* e:work_){ Object* o=world_.find(e->id); if(!o) continue;
    if(!e->culled&&e->an->poseValid()){ applyParts(*e,e->an->pose()); e->poseWritten=true; stats.bones+=(uint32_t)e->an->pose().size(); for(const Part& p:e->parts) { if(p.sp.slot==kNoSkin) continue; (p.sp.cpu?stats.cpuSkinned:stats.gpuSkinned)++; } }
    applyRoot(*e,*o,dt); }
  stats.lastUpdateMs=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-t0).count(); }

void AnimationSystem::drawSkeleton(DebugDraw& dd,ObjectId id,Vec3 rgb,float alpha){
  auto it=entries_.find(id); if(it==entries_.end()) return; const ModelInstance* mi=world_.modelInstance(id); if(!mi) return;
  Entry& e=it->second; const Skeleton& sk=*e.rig->rig.skeleton; const auto& G=e.an->globals(); if(G.size()!=sk.boneCount()) return;
  world_.refreshTransforms(); Mat4 W=world_.scene().get(mi->root).world; std::vector<Vec3> P(G.size());
  for(size_t i=0;i<G.size();i++){ Mat4 M=W*G[i]; P[i]={M.at(0,3),M.at(1,3),M.at(2,3)}; }
  float s=.03f; for(size_t i=0;i<G.size();i++){ int par=sk.parentOf((int)i); if(par>=0) dd.line(P[(size_t)par],P[i],rgb,alpha,2.f);
    dd.line(P[i]-Vec3{s,0,0},P[i]+Vec3{s,0,0},{1,.85f,.2f},alpha,1.f); dd.line(P[i]-Vec3{0,s,0},P[i]+Vec3{0,s,0},{1,.85f,.2f},alpha,1.f); dd.line(P[i]-Vec3{0,0,s},P[i]+Vec3{0,0,s},{1,.85f,.2f},alpha,1.f); } }
void AnimationSystem::restoreBindPose(){
  for(auto& kv:entries_){ Entry& e=kv.second; const Skeleton& sk=*e.rig->rig.skeleton; Pose bind; bind.setBind(sk); std::vector<Mat4> g; computeGlobals(sk,bind,g); evalParts(e,bind,g);
    const ModelAsset* a=world_.assets().get(world_.modelHandleOf(kv.first));
    for(Part& p:e.parts){ if(!p.sp.cpu||!a||p.sp.mesh<0||p.sp.mesh>=(int)a->data.meshes.size()||p.sp.skin<0) continue; const auto& prims=a->data.meshes[(size_t)p.sp.mesh].primitives;
      for(size_t k=0;k<prims.size()&&k<p.cpuVerts.size();k++) if(!prims[k].mesh.skin.empty()) skinMesh(prims[k].mesh,p.palette.data(),p.palette.size(),p.cpuVerts[k]); }
    applyParts(e,bind); e.poseWritten=false; e.an->update(0.f,true); } }
void AnimationSystem::reset(){ restoreBindPose(); if(phys_) for(auto& kv:entries_) if(kv.second.preStep){ phys_->removePreStep(kv.second.preStep); kv.second.preStep=0; } entries_.clear(); order_.clear(); work_.clear(); knownRev_=0; pendingModels_=true; stats=AnimationStats{}; }
}
