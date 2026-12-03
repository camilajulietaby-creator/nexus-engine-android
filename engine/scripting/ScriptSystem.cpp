#include "ScriptSystem.h"
#include "../core/Log.h"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <filesystem>
namespace nx {
ScriptSystem* ScriptSystem::active_=nullptr;
static double nowMs(){ return std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now().time_since_epoch()).count(); }
ScriptSystem::ScriptSystem(World& w,InputState* in):world_(w),input_(in){}
ScriptSystem::~ScriptSystem(){ detach(); }
void ScriptSystem::issue(const std::string& m){ if(issueSet_.insert(m).second&&issues_.size()<128){ issues_.push_back(m); } logWarn("script",m); }
std::string ScriptSystem::nameOf(ObjectId id)const{ const Object* o=world_.find(id); return o?o->name:"<destroyed>"; }
std::string ScriptSystem::managedError()const{ if(!rt_||!rt_->api().last_error) return {}; char b[1024]; int n=rt_->api().last_error(b,(int)sizeof b); return n>0?std::string(b):std::string(); }
const ScriptClassInfo* ScriptSystem::findClass(const std::string& n)const{ for(auto& c:classes_) if(c.name==n) return &c; return nullptr; }

// ================================================================================================ runtime
bool ScriptSystem::attach(std::unique_ptr<ManagedRuntime> rt,std::string* err){
  if(!rt){ if(err)*err="no runtime"; return false; } if(rt_){ if(err)*err="a runtime is already attached"; return false; }
  if(active_&&active_!=this){ if(err)*err="another ScriptSystem is attached (the host API supports one at a time)"; return false; }
  rt_=std::move(rt); active_=this; mainThread_=std::this_thread::get_id(); logInfo("script","runtime attached: "+rt_->description()); return true; }
void ScriptSystem::detach(){
  if(running_) stop();
  if(rt_){ for(auto& i:insts_) if(!i->dead&&i->h&&rt_->api().destroy_instance) rt_->api().destroy_instance(i->h); rt_->shutdown(); rt_.reset(); }
  insts_.clear(); byHandle_.clear(); bySlot_.clear(); liveCount_=0; classes_.clear(); assembly_.clear(); if(active_==this) active_=nullptr; }
bool ScriptSystem::describe(std::vector<ScriptClassInfo>& out,std::string* err){
  out.clear(); if(!rt_){ if(err)*err="no runtime attached"; return false; }
  std::string buf(8192,'\0'); int n=rt_->api().describe_classes(&buf[0],(int)buf.size()); if(n<0){ if(err)*err="describe_classes failed: "+managedError(); return false; }
  if(n>=(int)buf.size()){ buf.assign((size_t)n+1,'\0'); n=rt_->api().describe_classes(&buf[0],(int)buf.size()); if(n<0||n>=(int)buf.size()){ if(err)*err="describe_classes failed"; return false; } }
  Json j; std::string e; if(!Json::parse(std::string(buf.c_str(),(size_t)n),j,&e)||!j["classes"].isArray()){ if(err)*err="invalid class description: "+e; return false; }
  for(const Json& c:j["classes"].items()){ ScriptClassInfo ci; ci.name=c["name"].asString(); if(ci.name.empty()) continue;
    for(const Json& f:c["fields"].items()){ ScriptFieldInfo fi; fi.name=f["name"].asString(); fi.type=f["type"].asString(); fi.tooltip=f["tooltip"].asString(); fi.def=f["default"];
      if(fi.name.empty()||fi.type.empty()) continue; if(f["min"].isNumber()&&f["max"].isNumber()){ fi.hasRange=true; fi.min=f["min"].asFloat(); fi.max=f["max"].asFloat(); }
      for(const Json& o:f["options"].items()) fi.options.push_back(o.asString()); ci.fields.push_back(std::move(fi)); }
    out.push_back(std::move(ci)); }
  return true; }
bool ScriptSystem::refreshClasses(std::string* err){ std::vector<ScriptClassInfo> v; if(!describe(v,err)) return false; classes_=std::move(v); return true; }
bool ScriptSystem::loadAssembly(const std::string& path,std::string* err){
  if(!rt_){ if(err)*err="no runtime attached"; return false; } char e[1024]={0};
  if(!rt_->api().load_assembly(path.c_str(),e,(int)sizeof e)){ if(err)*err=e[0]?e:"load_assembly failed: "+managedError(); logError("script","cannot load '"+path+"': "+(e[0]?std::string(e):managedError())); return false; }
  assembly_=path; dirty_=true; logInfo("script","assembly loaded: "+path); return refreshClasses(err); }

// ================================================================================================ instances
ScriptSystem::Inst* ScriptSystem::makeInstance(ObjectId obj,int slot,const ScriptEntry& e){
  auto up=std::make_unique<Inst>(); Inst* i=up.get(); i->obj=obj; i->slot=slot; i->cls=e.cls; i->enabled=e.enabled; liveCount_++;
  const std::string fields=e.fields.dump(); char err[512]={0};
  if(!findClass(e.cls)){ i->failed=true; i->lastError="script class '"+e.cls+"' was not found in the loaded assembly"; issue("object '"+nameOf(obj)+"': "+i->lastError); }
  else { NxScriptHandle h=rt_->api().create_instance(e.cls.c_str(),obj,err,(int)sizeof err); stats.managedCalls++;
    if(!h){ i->failed=true; i->lastError=err[0]?err:"cannot create '"+e.cls+"': "+managedError(); issue("object '"+nameOf(obj)+"': "+i->lastError); }
    else { i->h=h; byHandle_[h]=i; i->fieldsApplied="{}";
      if(e.fields.size()>0){ char fe[512]={0}; if(!rt_->api().set_fields(h,fields.c_str(),fe,(int)sizeof fe)) issue("object '"+nameOf(obj)+"' script '"+e.cls+"': "+(fe[0]?std::string(fe):std::string("cannot apply fields"))); i->fieldsApplied=fields; } } }
  insts_.push_back(std::move(up)); bySlot_[{obj,slot}]=i; ensureHandler(obj); return i; }
void ScriptSystem::destroyInstance(Inst* i,bool callOnDestroy){
  if(i->dead) return; if(callOnDestroy&&i->created&&i->h&&!i->failed) callEvent(i,NX_EVT_DESTROY,0);
  if(i->h){ if(rt_) rt_->api().destroy_instance(i->h); byHandle_.erase(i->h); i->h=0; }
  bySlot_.erase({i->obj,i->slot}); i->dead=true; compactNeeded_=true; if(liveCount_) liveCount_--; }
void ScriptSystem::compact(){ if(!compactNeeded_) return; compactNeeded_=false; insts_.erase(std::remove_if(insts_.begin(),insts_.end(),[](const std::unique_ptr<Inst>& p){ return p->dead; }),insts_.end()); }
bool ScriptSystem::isActive(const Inst& i)const{ return !i.dead&&!i.failed&&i.h&&i.enabled&&world_.contains(i.obj)&&world_.effectiveVisible(i.obj); }
bool ScriptSystem::callEvent(Inst* i,int evt,float arg){
  if(!i->h||!rt_) return false; stats.managedCalls++; const size_t before=(size_t)stats.exceptions; int ok=rt_->api().invoke(i->h,evt,arg);
  if(!ok&&(size_t)stats.exceptions==before){ recordException(i->h,i->cls,"event "+std::to_string(evt),managedError().empty()?"the managed call failed":managedError(),""); }
  if(!ok&&(evt==NX_EVT_CREATE||evt==NX_EVT_START)&&!i->failed){ i->failed=true; logError("script","script '"+i->cls+"' on '"+nameOf(i->obj)+"' disabled: it failed in "+(evt==NX_EVT_CREATE?"OnCreate":"OnStart")); }
  return ok!=0; }
void ScriptSystem::recordException(NxScriptHandle h,const std::string& cls,const std::string& method,const std::string& msg,const std::string& stack){
  stats.exceptions++; Inst* i=find(h); std::string where=i?("'"+i->cls+"' on '"+nameOf(i->obj)+"' (#"+std::to_string(i->obj)+")"):("'"+cls+"'");
  logError("script","exception in "+where+" during "+method+": "+msg+(stack.empty()?std::string():"\n"+stack));
  if(!i) return; i->lastError=msg; if(i->lastFailFrame!=frame_||i->failures==0) i->failures++; i->lastFailFrame=frame_;
  if(!i->failed&&i->failures>=std::max(1,settings.maxConsecutiveFailures)){ i->failed=true; logError("script","script "+where+" disabled after "+std::to_string(i->failures)+" consecutive failing frames"); } }

// ================================================================================================ reconcile (World components -> instances)
void ScriptSystem::reconcile(){
  if(!rt_) return; dirty_=false; knownRev_=world_.revision(); std::vector<Inst*> fresh;
  // 1. instances whose object / entry disappeared or changed class
  std::vector<Inst*> stale;
  for(auto& up:insts_){ Inst* i=up.get(); if(i->dead) continue; const Object* o=world_.find(i->obj);
    if(!o||!o->scripts||(size_t)i->slot>=o->scripts->list.size()||o->scripts->list[(size_t)i->slot].cls!=i->cls) stale.push_back(i); }
  for(Inst* i:stale) destroyInstance(i,true);
  // 2. new entries, enabled flag, edited fields
  for(ObjectId id:world_.allIds()){ const Object* o=world_.find(id); if(!o||!o->scripts) continue;
    for(size_t s=0;s<o->scripts->list.size();s++){ const ScriptEntry& e=o->scripts->list[s]; auto it=bySlot_.find({id,(int)s}); Inst* i=it==bySlot_.end()?nullptr:it->second;
      if(!i){ i=makeInstance(id,(int)s,e); fresh.push_back(i); continue; }
      i->enabled=e.enabled; std::string d=e.fields.dump(); if(i->h&&d!=i->fieldsApplied){ char fe[512]={0}; if(!rt_->api().set_fields(i->h,d.c_str(),fe,(int)sizeof fe)) issue("object '"+nameOf(id)+"' script '"+e.cls+"': "+(fe[0]?std::string(fe):std::string("cannot apply fields"))); i->fieldsApplied=d; } } }
  // 3. OnCreate for the new batch, after every instance exists
  for(Inst* i:fresh){ if(i->dead||i->failed||!i->h) continue; callEvent(i,NX_EVT_CREATE,0); i->created=true; }
  for(Inst* i:fresh) if(i->failed) i->created=true;      // failed ones never start; flagged so the editor shows the error
  compact(); }
void ScriptSystem::registerNewObject(ObjectId id){
  if(!rt_||!running_||stopping_) return; std::vector<ObjectId> st; std::vector<ObjectId> stack{id}; while(!stack.empty()){ ObjectId x=stack.back(); stack.pop_back(); const Object* o=world_.find(x); if(!o) continue; st.push_back(x); for(auto it=o->children.rbegin();it!=o->children.rend();++it) stack.push_back(*it); }
  std::vector<Inst*> fresh; for(ObjectId x:st){ const Object* o=world_.find(x); if(!o||!o->scripts) continue; for(size_t s=0;s<o->scripts->list.size();s++) if(!bySlot_.count({x,(int)s})) fresh.push_back(makeInstance(x,(int)s,o->scripts->list[s])); }
  for(Inst* i:fresh){ if(i->failed||!i->h){ i->created=true; continue; } callEvent(i,NX_EVT_CREATE,0); i->created=true; }
  needSync_=true; knownRev_=world_.revision(); }

// ================================================================================================ physics hooks
void ScriptSystem::bindPhysics(phys::ScenePhysics* p){ if(phys_==p) return; if(running_) unhookPhysics(); phys_=p; if(running_) hookPhysics(); }
void ScriptSystem::ensureHandler(ObjectId id){ if(!phys_||!running_||hooked_.count(id)) return; hooked_.insert(id); phys_->setHandler(id,[this](const phys::ObjectEvent& e){ onPhysicsEvent(e); }); }
void ScriptSystem::hookPhysics(){ if(!phys_) return; if(!preStep_) preStep_=phys_->addPreStep([this](float dt){ fixedStep(dt); }); for(auto& i:insts_) if(!i->dead) ensureHandler(i->obj); }
void ScriptSystem::unhookPhysics(ObjectId only){
  if(!phys_) { hooked_.clear(); preStep_=0; return; }
  if(only){ if(hooked_.erase(only)) phys_->setHandler(only,nullptr); return; }
  for(ObjectId id:hooked_) phys_->setHandler(id,nullptr); hooked_.clear(); if(preStep_){ phys_->removePreStep(preStep_); preStep_=0; } }
void ScriptSystem::collectActive(std::vector<NxScriptHandle>& out,bool requireStarted){ out.clear(); for(auto& up:insts_){ const Inst& i=*up; if(i.dead||!i.h||(requireStarted&&!i.started)||!isActive(i)) continue; out.push_back(i.h); } }
void ScriptSystem::fixedStep(float dt){
  if(!running_||stopping_||!rt_||inPhysics_) return; inPhysics_=true; double t0=nowMs(); collectActive(scratchFixed_,true);
  if(!scratchFixed_.empty()){ stats.managedCalls++; rt_->api().invoke_batch(scratchFixed_.data(),(int)scratchFixed_.size(),NX_EVT_FIXED_UPDATE,dt); }
  stats.lastFixedMs=nowMs()-t0; inPhysics_=false; }
void ScriptSystem::onPhysicsEvent(const phys::ObjectEvent& e){
  if(!running_||stopping_||!rt_) return; const bool was=inPhysics_; inPhysics_=true;
  NxCollisionEvent ev{}; ev.type=(int32_t)e.type; ev.self=e.self; ev.other=e.other; ev.point={e.point.x,e.point.y,e.point.z}; ev.normal={e.normal.x,e.normal.y,e.normal.z}; ev.impulse=e.impulse;
  std::vector<Inst*> targets; for(auto it=bySlot_.lower_bound({e.self,0});it!=bySlot_.end()&&it->first.first==e.self;++it) if(it->second->created&&isActive(*it->second)) targets.push_back(it->second);
  for(Inst* i:targets){ if(i->dead||i->failed) continue; stats.managedCalls++; if(!rt_->api().collision(i->h,&ev)){ /* exception already reported through report_exception */ } }
  inPhysics_=was; }

// ================================================================================================ game loop
bool ScriptSystem::start(std::string* firstIssue){
  if(!rt_){ if(firstIssue)*firstIssue="no managed runtime attached"; return false; } if(running_) stop();
  running_=true; stopping_=false; time_=0; dt_=0; frame_=0; knownRev_=0; dirty_=true; deferredDestroy_.clear(); issues_.clear(); issueSet_.clear(); hookPhysics();
  world_.refreshTransforms(); reconcile(); hookPhysics(); stats.instances=(uint32_t)liveCount_;
  if(firstIssue&&!issues_.empty()) *firstIssue=issues_.front(); logInfo("script","game started: "+std::to_string(liveCount_)+" script instance(s)"); return true; }
void ScriptSystem::update(float dt){
  if(!running_||!rt_||paused_||stopping_) return; double t0=nowMs(); frame_++; stats.frames++; dt_=std::max(0.f,std::isfinite(dt)?dt*settings.timeScale:0.f); time_+=dt_;
  for(auto& up:insts_) if(up->failures&&up->lastFailFrame+1<frame_) up->failures=0;
  if(world_.revision()!=knownRev_||dirty_) reconcile();
  // OnStart (instances created during this loop wait for the next frame)
  const size_t n=insts_.size(); for(size_t k=0;k<n&&k<insts_.size();k++){ Inst* i=insts_[k].get(); if(i->dead||i->failed||!i->h||!i->created||i->started||!isActive(*i)) continue; i->started=true; i->activeApplied=true; callEvent(i,NX_EVT_START,0); }
  // OnEnable / OnDisable transitions
  for(size_t k=0;k<insts_.size();k++){ Inst* i=insts_[k].get(); if(i->dead||!i->started||i->failed||!i->h) continue; bool act=isActive(*i); if(act!=i->activeApplied){ i->activeApplied=act; callEvent(i,act?NX_EVT_ENABLE:NX_EVT_DISABLE,0); } }
  collectActive(scratch_,true); stats.updated=(uint32_t)scratch_.size();
  if(!scratch_.empty()){ stats.managedCalls++; rt_->api().invoke_batch(scratch_.data(),(int)scratch_.size(),NX_EVT_UPDATE,dt_); }
  compact(); stats.instances=(uint32_t)liveCount_; stats.active=0; stats.failed=0; for(auto& up:insts_){ if(up->dead) continue; if(up->failed) stats.failed++; else if(isActive(*up)) stats.active++; }
  stats.lastUpdateMs=nowMs()-t0; }
void ScriptSystem::requestDestroy(ObjectId id){ if(std::find(deferredDestroy_.begin(),deferredDestroy_.end(),id)==deferredDestroy_.end()) deferredDestroy_.push_back(id); }
void ScriptSystem::destroyObjectsNow(const std::vector<ObjectId>& roots){
  std::vector<ObjectId> all; for(ObjectId r:roots){ if(!world_.contains(r)) continue; std::vector<ObjectId> stack{r}; while(!stack.empty()){ ObjectId x=stack.back(); stack.pop_back(); const Object* o=world_.find(x); if(!o) continue; all.push_back(x); for(ObjectId c:o->children) stack.push_back(c); } }
  // OnDestroy for every script of the subtree while the objects still exist, then the instances, then the objects
  std::vector<Inst*> victims; for(ObjectId x:all) for(auto it=bySlot_.lower_bound({x,0});it!=bySlot_.end()&&it->first.first==x;++it) victims.push_back(it->second);
  for(Inst* i:victims) if(!i->dead&&i->created&&i->h&&!i->failed) callEvent(i,NX_EVT_DESTROY,0);
  for(Inst* i:victims) { destroyInstance(i,false); }
  for(ObjectId x:all) unhookPhysics(x);
  for(ObjectId r:roots) if(world_.contains(r)) world_.destroy(r);
  needSync_=true; compact(); }
void ScriptSystem::endFrame(){
  if(!running_||!rt_||stopping_) return; int guard=0;
  while(!deferredDestroy_.empty()&&guard++<8){ std::vector<ObjectId> d; d.swap(deferredDestroy_); std::vector<ObjectId> live; for(ObjectId id:d) if(world_.contains(id)) live.push_back(id); if(!live.empty()) destroyObjectsNow(live); }
  deferredDestroy_.clear(); if(needSync_&&phys_){ phys_->syncNow(); } needSync_=false; knownRev_=world_.revision(); }
void ScriptSystem::stop(){
  if(!running_) return; stopping_=true;
  for(size_t k=0;k<insts_.size();k++){ Inst* i=insts_[k].get(); if(!i->dead&&i->created&&i->h&&!i->failed) callEvent(i,NX_EVT_DESTROY,0); }
  for(auto& up:insts_) if(!up->dead) destroyInstance(up.get(),false);
  insts_.clear(); byHandle_.clear(); bySlot_.clear(); liveCount_=0; compactNeeded_=false; unhookPhysics(); deferredDestroy_.clear(); running_=false; stopping_=false;
  if(saveDirty_) saveFlush(); logInfo("script","game stopped"); }

// ================================================================================================ hot reload
bool ScriptSystem::reloadAssembly(const std::string& path,std::string* err){
  auto fail=[&](const std::string& m){ if(err)*err=m; logError("script","hot reload failed: "+m); reloadLog_.push_back("FAILED: "+m); return false; };
  if(!rt_) return fail("no runtime attached"); reloadLog_.clear();
  struct Snap { ObjectId obj; int slot; std::string cls, fields; bool created, started, failed, enabled, activeApplied; };
  std::vector<Snap> snaps; for(auto& up:insts_){ Inst* i=up.get(); if(i->dead) continue; std::string f=i->snapshot;
    if(i->h){ std::string b(8192,'\0'); int n=rt_->api().get_fields(i->h,&b[0],(int)b.size()); if(n>=(int)b.size()){ b.assign((size_t)n+1,'\0'); n=rt_->api().get_fields(i->h,&b[0],(int)b.size()); } if(n>=0&&n<(int)b.size()) f=std::string(b.c_str(),(size_t)n); }
    snaps.push_back({i->obj,i->slot,i->cls,f,i->created,i->started,i->failed,i->enabled,i->activeApplied}); }
  if(!rt_->api().unload_assembly()) return fail("this runtime cannot unload the scripts assembly (NativeAOT / static runtimes cannot hot reload; restart the game)");
  insts_.clear(); byHandle_.clear(); bySlot_.clear(); liveCount_=0; compactNeeded_=false; classes_.clear();
  bool loaded=true; std::string le; { char e[1024]={0}; if(!rt_->api().load_assembly(path.c_str(),e,(int)sizeof e)){ loaded=false; le=e[0]?e:managedError(); } }
  if(loaded){ assembly_=path; std::string ce; if(!refreshClasses(&ce)){ loaded=false; le=ce; } }
  int restored=0, lost=0;
  for(const Snap& s:snaps){ auto up=std::make_unique<Inst>(); Inst* i=up.get(); i->obj=s.obj; i->slot=s.slot; i->cls=s.cls; i->created=s.created; i->started=s.started; i->enabled=s.enabled; i->activeApplied=s.activeApplied; liveCount_++;
    if(!loaded){ i->failed=true; i->snapshot=s.fields; i->lastError="assembly not loaded: "+le; lost++; }
    else if(!findClass(s.cls)){ i->failed=true; i->snapshot=s.fields; i->lastError="class '"+s.cls+"' no longer exists"; lost++; reloadLog_.push_back("class removed: "+s.cls); }
    else { char e[512]={0}; NxScriptHandle h=rt_->api().create_instance(s.cls.c_str(),s.obj,e,(int)sizeof e);
      if(!h){ i->failed=true; i->snapshot=s.fields; i->lastError=e[0]?e:"cannot re-create the script"; lost++; }
      else { i->h=h; byHandle_[h]=i; char fe[512]={0}; if(!s.fields.empty()&&s.fields!="{}") rt_->api().set_fields(h,s.fields.c_str(),fe,(int)sizeof fe); const Object* o=world_.find(s.obj); i->fieldsApplied=(o&&o->scripts&&(size_t)s.slot<o->scripts->list.size())?o->scripts->list[(size_t)s.slot].fields.dump():"{}"; restored++; } }
    insts_.push_back(std::move(up)); bySlot_[{s.obj,s.slot}]=i; }
  reloadLog_.push_back("restored "+std::to_string(restored)+" instance(s), lost "+std::to_string(lost)); dirty_=true;
  if(!loaded) return fail("could not load the new assembly: "+le); logInfo("script","hot reload OK: "+reloadLog_.back()); return true; }

// ================================================================================================ editing helpers
std::vector<ScriptInstanceInfo> ScriptSystem::instances(ObjectId object)const{
  std::vector<ScriptInstanceInfo> v; for(auto& up:insts_){ const Inst& i=*up; if(i.dead||(object&&i.obj!=object)) continue; ScriptInstanceInfo s; s.object=i.obj; s.slot=i.slot; s.cls=i.cls; s.created=i.created; s.started=i.started; s.enabled=isActive(i); s.failed=i.failed; s.failures=i.failures; s.lastError=i.lastError; v.push_back(s); }
  return v; }
Json ScriptSystem::normalizeField(const std::string& cls,const std::string& field,const Json& v,std::string* err)const{
  auto bad=[&](const std::string& m){ if(err)*err=m; return Json(); };
  const ScriptClassInfo* c=findClass(cls); if(!c) return bad("unknown script class '"+cls+"'"); const ScriptFieldInfo* f=nullptr; for(auto& x:c->fields) if(x.name==field) f=&x; if(!f) return bad("script '"+cls+"' has no public field '"+field+"'");
  auto num=[&](const Json& j,double& out){ if(!j.isNumber()||!std::isfinite(j.asNumber())) return false; out=j.asNumber(); return true; };
  auto clampf=[&](double x){ if(f->hasRange) x=std::max((double)f->min,std::min((double)f->max,x)); return x; };
  const std::string& t=f->type; double d=0;
  if(t=="bool"){ if(!v.isBool()) return bad("'"+field+"' expects true / false"); return v; }
  if(t=="int"){ if(!num(v,d)) return bad("'"+field+"' expects a number"); return Json((int64_t)std::llround(clampf(std::round(d)))); }
  if(t=="float"){ if(!num(v,d)) return bad("'"+field+"' expects a number"); return Json(clampf(d)); }
  if(t=="string"){ if(!v.isString()||v.asString().size()>4096) return bad("'"+field+"' expects a string (max 4096 bytes)"); return v; }
  if(t=="vec3"||t=="color"){ size_t need=3; if(!v.isArray()||(v.size()!=need&&!(t=="color"&&v.size()==4))) return bad("'"+field+"' expects an array of "+std::to_string(need)+" numbers"); Json o=Json::array();
    for(size_t k=0;k<v.size();k++){ if(!num(v.at(k),d)) return bad("'"+field+"' expects finite numbers"); if(t=="color") d=std::max(0.0,std::min(1.0,d)); else d=clampf(d); o.push(Json(d)); } return o; }
  if(t=="object"){ if(!num(v,d)||d<0||d!=std::floor(d)) return bad("'"+field+"' expects an object id (0 = none)"); return Json((int64_t)d); }
  if(t=="enum"){ if(v.isString()){ for(auto& o:f->options) if(o==v.asString()) return v; return bad("'"+field+"': unknown option '"+v.asString()+"'"); }
    if(num(v,d)&&d>=0&&(size_t)d<f->options.size()) return Json(f->options[(size_t)d]); return bad("'"+field+"': option out of range"); }
  return bad("unsupported field type '"+t+"'"); }
bool ScriptSystem::setFieldLive(ObjectId id,int slot,const std::string& field,const Json& v){
  auto it=bySlot_.find({id,slot}); if(!running_||it==bySlot_.end()||!it->second->h) return false; Json o=Json::object(); o.set(field,v); char e[512]={0};
  bool ok=rt_->api().set_fields(it->second->h,o.dump().c_str(),e,(int)sizeof e)!=0; if(!ok) issue(std::string("set field: ")+e); return ok; }
Json ScriptSystem::runtimeFields(ObjectId id,int slot){
  auto it=bySlot_.find({id,slot}); if(!running_||it==bySlot_.end()||!it->second->h) return Json(); std::string b(8192,'\0'); int n=rt_->api().get_fields(it->second->h,&b[0],(int)b.size());
  if(n>=(int)b.size()){ b.assign((size_t)n+1,'\0'); n=rt_->api().get_fields(it->second->h,&b[0],(int)b.size()); } if(n<0||n>=(int)b.size()) return Json(); Json j; if(!Json::parse(std::string(b.c_str(),(size_t)n),j)||!j.isObject()) return Json(); return j; }
bool ScriptSystem::captureFields(ObjectId id){
  Object* o=world_.find(id); if(!o||!o->scripts) return false; bool any=false;
  for(size_t s=0;s<o->scripts->list.size();s++){ Json f=runtimeFields(id,(int)s); if(!f.isObject()) continue; const ScriptClassInfo* c=findClass(o->scripts->list[s].cls); Json keep=Json::object();
    for(auto& kv:f.members()){ bool declared=!c; if(c) for(auto& fi:c->fields) if(fi.name==kv.first) declared=true; if(declared) keep.set(kv.first,kv.second); }
    o->scripts->list[s].fields=keep; auto it=bySlot_.find({id,(int)s}); if(it!=bySlot_.end()) it->second->fieldsApplied=keep.dump(); any=true; }
  if(any){ world_.touch(); knownRev_=world_.revision(); } return any; }

// ================================================================================================ save data (key/value strings)
void ScriptSystem::saveLoad(){
  if(saveLoaded_) return; saveLoaded_=true; std::string p=settings.savePath.empty()?(world_.assetRoot().empty()?std::string():world_.resolve("Saves/save.json")):settings.savePath; if(p.empty()) return;
  std::ifstream f(p,std::ios::binary); if(!f) return; std::string txt((std::istreambuf_iterator<char>(f)),std::istreambuf_iterator<char>()); Json j; if(!Json::parse(txt,j)||!j.isObject()) { logWarn("script","save file '"+p+"' is not valid JSON; ignored"); return; }
  for(auto& kv:j.members()) if(kv.second.isString()&&save_.size()<1024) save_[kv.first]=kv.second.asString(); }
bool ScriptSystem::saveSet(const std::string& k,const std::string& v){ saveLoad(); if(k.empty()||k.size()>128||v.size()>65536) return false; if(!save_.count(k)&&save_.size()>=1024) return false; save_[k]=v; saveDirty_=true; return true; }
int ScriptSystem::saveGet(const std::string& k,std::string& out){ saveLoad(); auto it=save_.find(k); if(it==save_.end()) return -1; out=it->second; return (int)out.size(); }
bool ScriptSystem::saveFlush(){
  saveLoad(); std::string p=settings.savePath.empty()?(world_.assetRoot().empty()?std::string():world_.resolve("Saves/save.json")):settings.savePath; if(p.empty()) return false;
  Json j=Json::object(); for(auto& kv:save_) j.set(kv.first,kv.second); std::error_code ec; std::filesystem::create_directories(std::filesystem::path(p).parent_path(),ec);
  std::string tmp=p+".tmp"; { std::ofstream f(tmp,std::ios::binary); if(!f) return false; f<<j.dump(1); if(!f) return false; } std::filesystem::rename(tmp,p,ec); if(ec){ std::filesystem::remove(tmp,ec); return false; } saveDirty_=false; return true; }
}
