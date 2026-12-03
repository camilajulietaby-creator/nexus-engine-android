// Editor physics (Stage 6): play / pause / step / stop on the real scene, physics authoring commands, collider gizmos and the "physics" panel.
#include "Editor.h"
#include <algorithm>
#include <cmath>
namespace nx::editor {
static Json jv3(Vec3 v){ Json a=Json::array(); a.push(v.x); a.push(v.y); a.push(v.z); return a; }

// ================================================================================================ authoring
ObjectId Editor::createPhysicsPrimitive(PrimitiveKind k,bool dynamic,ObjectId parent){
  if(parent&&!guardLocked(parent,"create")) return 0;
  std::string nm=toString(k); nm[0]=(char)std::toupper((unsigned char)nm[0]); nm=(dynamic?"Physics ":"Static ")+nm; ObjectId id=w_.create(nm,parent); if(!id) return 0;
  w_.addComponent(id,"MeshRenderer"); w_.setProperty(id,"MeshRenderer","primitive",Json(toString(k)));
  w_.addComponent(id,"Collider"); w_.setProperty(id,"Collider","shape",Json(k==PrimitiveKind::Sphere?"sphere":(k==PrimitiveKind::Plane?"plane":"box")));
  if(dynamic&&k!=PrimitiveKind::Plane) w_.addComponent(id,"Rigidbody");
  Transform t; t.position={camera.target.x,k==PrimitiveKind::Plane?0.f:(dynamic?2.f:.5f),camera.target.z}; if(parent){ w_.setLocal(id,t); w_.setWorldTransform(id,t); } else w_.setLocal(id,t);
  return finishCreate(id,"Create "+nm); }
bool Editor::addCollider(ObjectId id,const std::string& shape,std::string* err){
  auto fail=[&](const std::string& m){ if(err)*err=m; return false; };
  if(!w_.contains(id)) return fail("unknown object"); if(!guardLocked(id,"Add Collider")) return fail("object is locked");
  if(w_.hasComponent(id,"Collider")) return fail("object already has a Collider");
  static const char* ok[]={"box","sphere","capsule","plane","mesh"}; bool valid=false; for(const char* s:ok) if(shape==s) valid=true; if(!valid) return fail("unknown collider shape '"+shape+"'");
  AABB b=w_.localBounds(id); Vec3 c=(b.min+b.max)*.5f,h=(b.max-b.min)*.5f;
  beginGroup("Add Collider"); touch(id); bool good=w_.addComponent(id,"Collider",err); w_.setProperty(id,"Collider","shape",Json(shape));
  if(good&&w_.hasGeometry(id)){
    if(shape=="box"){ w_.setProperty(id,"Collider","center",jv3(c)); w_.setProperty(id,"Collider","size",jv3({std::max(.001f,h.x*2),std::max(.001f,h.y*2),std::max(.001f,h.z*2)})); }
    else if(shape=="sphere"){ w_.setProperty(id,"Collider","center",jv3(c)); w_.setProperty(id,"Collider","radius",Json(std::max(.001f,std::max(h.x,std::max(h.y,h.z))))); }
    else if(shape=="capsule"){ float r=std::max(.001f,std::max(h.x,h.z)); w_.setProperty(id,"Collider","center",jv3(c)); w_.setProperty(id,"Collider","radius",Json(r)); w_.setProperty(id,"Collider","height",Json(std::max(h.y*2,r*2))); } }
  endGroup(); return good; }
bool Editor::fitColliderImpl(ObjectId id,std::string* err){
  auto fail=[&](const std::string& m){ if(err)*err=m; return false; };
  if(!w_.contains(id)||!w_.hasComponent(id,"Collider")) return fail("the object has no Collider");
  if(!w_.hasGeometry(id)) return fail("no geometry to fit to (the model may still be loading)");
  const std::string shape=w_.getProperty(id,"Collider","shape").asString("box");
  AABB b=w_.localBounds(id); Vec3 c=(b.min+b.max)*.5f,h=(b.max-b.min)*.5f;
  if(shape=="box"){ w_.setProperty(id,"Collider","center",jv3(c)); w_.setProperty(id,"Collider","size",jv3({std::max(.001f,h.x*2),std::max(.001f,h.y*2),std::max(.001f,h.z*2)})); return true; }
  if(shape=="sphere"){ w_.setProperty(id,"Collider","center",jv3(c)); w_.setProperty(id,"Collider","radius",Json(std::max(.001f,std::max(h.x,std::max(h.y,h.z))))); return true; }
  if(shape=="capsule"){ float r=std::max(.001f,std::max(h.x,h.z)); w_.setProperty(id,"Collider","center",jv3(c)); w_.setProperty(id,"Collider","radius",Json(r)); w_.setProperty(id,"Collider","height",Json(std::max(h.y*2,r*2))); return true; }
  return fail("a '"+shape+"' collider follows the geometry on its own");
}
size_t Editor::addPlayColliders(){
  PlayerAutoCollider mode=PlayerAutoCollider::Off; bool anyPlayer=false;
  for(ObjectId id:w_.allIds()){ const Object* o=w_.find(id); if(o&&o->player&&w_.effectiveVisible(id)){ mode=o->player->autoColliders; anyPlayer=true; break; } }
  if(!anyPlayer||mode==PlayerAutoCollider::Off) return 0;
  size_t n=0, pending=0;
  for(ObjectId id:w_.allIds()){
    const Object* o=w_.find(id); if(!o||o->player||o->collider||o->rigidbody||o->animator||o->terrain||o->water||!(o->mesh||o->model)||!w_.effectiveVisible(id)) continue;
    if(!w_.hasGeometry(id)){ pending++; continue; }
    std::string e; if(!w_.addComponent(id,"Collider",&e)) continue;
    w_.setProperty(id,"Collider","shape",Json(std::string(toString(mode)))); if(mode==PlayerAutoCollider::Box) fitColliderImpl(id,&e); n++; }
  if(n) logInfo("player","auto colliders ("+std::string(toString(mode))+") added to "+std::to_string(n)+" scenery object(s) for this Play session");
  if(pending) logWarn("player",std::to_string(pending)+" object(s) are still loading and got no automatic collider");
  return n; }
bool Editor::fitCollider(ObjectId id,std::string* err){
  if(!w_.contains(id)) { if(err)*err="unknown object"; return false; } if(!guardLocked(id,"Fit Collider")){ if(err)*err="object is locked"; return false; }
  beginGroup("Fit Collider"); touch(id); bool ok=fitColliderImpl(id,err); endGroup(); return ok; }
bool Editor::setLayerName(int layer,const std::string& name){
  if(layer<0||layer>31||playing_) return false; std::string n=name.substr(0,48); if(w_.settings.physics.layerNames[layer]==n) return true;
  w_.settings.physics.layerNames[layer]=n; dirty_=true; w_.touch(); return true; }
bool Editor::setLayerCollision(int a,int b,bool on){
  if(a<0||a>31||b<0||b>31) return false; w_.settings.physics.setCollides(a,b,on); dirty_=true; w_.touch(); if(sim_) sim_->syncNow(); return true; }

// ================================================================================================ play mode
bool Editor::play(std::string* err){
  if(playing_) return true;
  w_.refreshTransforms(); playSnapshot_.clear(); for(ObjectId r:w_.roots()) for(auto& s:w_.captureSubtree(r)) playSnapshot_.push_back(std::move(s));
  playSettings_=w_.settings; playCamera_=w_.activeCamera; playUndo_=std::move(undo_); playRedo_=std::move(redo_); undo_.clear(); redo_.clear(); group_=Group{}; dirtyBeforePlay_=dirty_;
  addPlayColliders();
  sim_=std::make_unique<phys::ScenePhysics>(w_,jobs_); if(terrain_) terrain_->bindPhysics(sim_.get()); std::string first; sim_->start(&first);
  { bool anyB=false; for(ObjectId id:w_.allIds()) if(const Object* o=w_.find(id)) if(o->buoyancy){ anyB=true; break; } if(anyB){ buoy_=std::make_unique<water::BuoyancySystem>(w_,&waterSystem()); buoy_->attach(*sim_); } }   // buoyancy forces run as a physics pre-step (Stage 9.4)
  { rig_=std::make_unique<PlayerRig>(); std::string pe; if(!rig_->start(w_,*sim_,&pe)){ { bool any=false; for(ObjectId pid:w_.allIds()){ const Object* po=w_.find(pid); if(po&&po->player){ any=true; break; } } if(any) logWarn("player",pe); } rig_.reset(); } else logInfo("player","driving '"+w_.find(rig_->object())->name+"' (camera: "+toString(rig_->mode())+")"); }
  animationSystem().reset(); anim_->bindPhysics(sim_.get());                                  // animators restart from their start time; characters get root motion + ground parameters
  sim_->onEvent=[this](const phys::PhysicsEvent& e,ObjectId a,ObjectId b){ if(!logPhysicsEvents) return; const Object* oa=w_.find(a); const Object* ob=w_.find(b);
    logInfo("physics",std::string(phys::toString(e.type))+" "+(oa?oa->name:"#"+std::to_string(a))+" / "+(ob?ob->name:"#"+std::to_string(b))); };
  startNavAudio();
  { auto& ps=particleSystem(); if(ps.running()) ps.stop(); ps.settings.allowAutoDestroy=true; ps.start(); }
  playing_=true; paused_=false; (void)err;
  scriptStartIssue_.clear(); size_t withScripts=0; for(ObjectId id:w_.allIds()){ const Object* o=w_.find(id); if(o&&o->scripts&&!o->scripts->list.empty()) withScripts++; }
  if(scripts_&&scripts_->attached()){ scripts_->bindPhysics(sim_.get()); scripts_->bindAnimation(anim_.get()); scripts_->bindNavigation(nav_.get()); scripts_->bindAudio(audio_.get()); scripts_->bindParticles(particles_.get()); scripts_->bindTerrain(terrain_.get()); scripts_->bindVegetation(veg_.get()); scripts_->bindWater(water_.get()); scripts_->bindEnvironment(env_.get()); scripts_->setInput(&input); scripts_->clearIssues(); input.clear();
    std::string first; if(!scripts_->start(&first)) logError("script","scripts did not start"); if(!first.empty()){ scriptStartIssue_=first; logError("script",first); } }
  else if(withScripts) logWarn("script",std::to_string(withScripts)+" object(s) have scripts but no managed runtime is attached: scripts do not run (see docs/SCRIPTING.md)"); logInfo("editor","play: "+std::to_string(sim_->bodyCount())+" physics bodies"+(sim_->issues().empty()?"":" ("+std::to_string(sim_->issues().size())+" issue(s), see the console)")); w_.touch(); return true; }
void Editor::stop(){
  if(!playing_) return;
  if(rig_){ rig_->stop(); rig_.reset(); }
  if(scripts_&&scripts_->running()){ scripts_->stop(); scripts_->bindPhysics(nullptr); scripts_->bindAnimation(nullptr); scripts_->bindNavigation(nullptr); scripts_->bindAudio(nullptr); scripts_->bindParticles(nullptr); scripts_->bindTerrain(nullptr); scripts_->bindVegetation(nullptr); scripts_->bindWater(nullptr); scripts_->bindEnvironment(nullptr); }          // OnDestroy while every object still exists, before the snapshot is restored
  if(anim_){ anim_->bindPhysics(nullptr); anim_->reset(); }                                   // bind pose back before the scene snapshot is restored
  stopNavAudio(); if(particles_) particles_->stop();
  vegPhys_.reset(); buoy_.reset(); sim_->stop(); sim_.reset(); playing_=false; paused_=false; if(env_) env_->reset();   // the clock / weather of the Play session is dropped: the editor shows the component's own values again
 
  // restore: parents come before children in the snapshot (pre-order). Existing objects are overwritten in place (same ids), deleted ones are re-created.
  std::set<ObjectId> keep; for(auto& s:playSnapshot_) keep.insert(s.id);
  for(auto& s:playSnapshot_){ if(w_.contains(s.id)) w_.applyState(s,true); else if(!w_.restore(s)) logError("editor","play stop: cannot restore object "+std::to_string(s.id)); }
  for(ObjectId id:w_.allIds()) if(w_.contains(id)&&!keep.count(id)) w_.destroy(id);                      // objects created while playing (projectiles, edits)
  w_.settings=playSettings_; w_.activeCamera=playCamera_; w_.refreshTransforms();
  undo_=std::move(playUndo_); redo_=std::move(playRedo_); playUndo_.clear(); playRedo_.clear(); dirty_=dirtyBeforePlay_; playSnapshot_.clear();
  sel_.erase(std::remove_if(sel_.begin(),sel_.end(),[&](ObjectId i){ return !w_.contains(i); }),sel_.end()); logInfo("editor","stopped: scene restored"); w_.touch(); applyCapturedScripts(); }
bool Editor::step(){ if(!playing_||!paused_) return false; sim_->stepOnce(); if(scripts_&&scripts_->running()) scripts_->endFrame(); update(); return true; }
void Editor::runFrame(float dt){
  natureTime_+=dt; updateGovernor(dt);
  const bool run=playing_&&!paused_, sc=run&&scripts_&&scripts_->running(); if(sc) scripts_->update(dt);
  if(run&&nav_) nav_->update(dt);
  advanceAnimation(dt); if(run) sim_->update(dt);
  if(run&&rig_) rig_->update(dt);
  if(run&&audio_) audio_->update(dt);
  if(particles_&&particles_->running()&&(run||(!playing_&&particlePreview_))){ Camera pc=viewCamera(); particles_->update(dt,&pc,(float)vw_/(float)vh_,true); }
  if(sc){ scripts_->endFrame(); input.beginFrame(); } }
void Editor::simulate(float dt){ runFrame(dt); update(); }

// ================================================================================================ panel
Json Editor::physicsJson(){
  Json j=Json::object(); j.set("playing",playing_); j.set("paused",isPaused()); const ScenePhysicsSettings& p=w_.settings.physics;
  Json st=Json::object(); st.set("gravity",jv3(p.gravity)); st.set("fixedDt",p.fixedDt); st.set("maxStepsPerFrame",p.maxStepsPerFrame); j.set("settings",st);
  Json layers=Json::array(); Json mat=Json::array(); for(int i=0;i<32;i++){ Json l=Json::object(); l.set("index",i); l.set("name",p.layerNames[i]); layers.push(l); mat.push((uint64_t)p.matrix[i]); }
  j.set("layers",layers); j.set("matrix",mat);
  uint64_t cols=0,rbs=0; for(ObjectId id:w_.allIds()){ const Object* o=w_.find(id); if(o->collider) cols++; if(o->rigidbody) rbs++; } j.set("colliders",cols); j.set("rigidbodies",rbs);
  Json s=Json::object(); Json issues=Json::array(),events=Json::array();
  if(sim_){ const phys::PhysicsStats& t=sim_->physics().stats(); s.set("bodies",t.bodies); s.set("dynamic",t.dynamic); s.set("awake",t.awake); s.set("sleeping",t.sleeping); s.set("pairs",t.pairs);
    s.set("contacts",t.contacts); s.set("steps",(uint64_t)sim_->stepCount()); s.set("joints",t.joints); s.set("stepMs",t.lastStepMs);
    for(auto& m:sim_->issues()) issues.push(m); for(auto& m:sim_->eventLog()) events.push(m); }
  j.set("stats",s); j.set("issues",issues); j.set("events",events); j.set("showColliders",showColliders); j.set("logEvents",logPhysicsEvents); return j; }
}

namespace nx::editor {
bool Editor::playerSetCamera(const std::string& m){
  if(!rig_||!rig_->active()) return false;
  if(m=="next") { rig_->cycleMode(); return true; }
  for(int i=0;i<3;i++) if(m==toString((PlayerCameraMode)i)){ rig_->setMode((PlayerCameraMode)i); return true; }
  return false; }
Json Editor::playerJson()const{
  Json j=Json::object(); const bool a=rig_&&rig_->active(); j.set("active",a);
  if(a){ j.set("camera",std::string(toString(rig_->mode()))); j.set("grounded",rig_->grounded()); j.set("speed",(double)rig_->speedNow());
    Vec3 p=rig_->feet(); Json pos=Json::array(); pos.push((double)p.x); pos.push((double)p.y); pos.push((double)p.z); j.set("position",pos); }
  return j; }
}
