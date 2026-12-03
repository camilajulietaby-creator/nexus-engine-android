// Host side of the scripting ABI (Stage 8): every function the managed code can call. Each one validates its arguments (null pointers, lengths, NaN, stale
// ObjectIds), runs on the main thread only, and can never throw through the C boundary.
#include "ScriptSystem.h"
#include "../core/Log.h"
#include <cmath>
#include <cstring>
namespace nx {
struct ScriptHost {
  static ScriptSystem* S(){ ScriptSystem* s=ScriptSystem::active_; if(!s) return nullptr; if(std::this_thread::get_id()!=s->mainThread_){ static bool warned=false; if(!warned){ warned=true; logError("script","host API called from a thread other than the main thread: rejected"); } return nullptr; } return s; }
  static bool str(const char* p,std::string& out,size_t maxLen=4096){ if(!p) return false; size_t n=strnlen(p,maxLen+1); if(n>maxLen) return false; out.assign(p,n); return true; }
  static int copyOut(const std::string& s,char* buf,int cap){ if(buf&&cap>0){ size_t n=std::min<size_t>(s.size(),(size_t)cap-1); std::memcpy(buf,s.data(),n); buf[n]=0; } return (int)s.size(); }
  static bool fin(NxVec3 v){ return std::isfinite(v.x)&&std::isfinite(v.y)&&std::isfinite(v.z); }
  static Vec3 V(NxVec3 v){ return {v.x,v.y,v.z}; } static NxVec3 N(Vec3 v){ return {v.x,v.y,v.z}; }
  static Object* obj(ScriptSystem* s,NxObjectId id){ return s->world_.find((ObjectId)id); }
};
}
#define HOST_BEGIN(FAIL) nx::ScriptSystem* s=nx::ScriptHost::S(); if(!s) return FAIL; s->stats.hostCalls++; try {
#define HOST_END(FAIL) } catch(const std::exception& e){ nx::logError("script",std::string("host API exception: ")+e.what()); return FAIL; } catch(...){ nx::logError("script","host API unknown exception"); return FAIL; }
using nx::ScriptHost; using nx::Object; using nx::ObjectId; using nx::Vec3; using nx::Quat;
namespace {
void h_log(int level,const char* m){ std::string t; if(!ScriptHost::str(m,t,16384)) return; if(level<=NX_LOG_INFO) nx::logInfo("script",t); else if(level==NX_LOG_WARNING) nx::logWarn("script",t); else nx::logError("script",t); }
void h_report(NxScriptHandle h,const char* cls,const char* method,const char* msg,const char* stack){ nx::ScriptSystem* s=ScriptHost::S(); if(!s) return; std::string c,m,x,st; ScriptHost::str(cls,c,256); ScriptHost::str(method,m,256); ScriptHost::str(msg,x,8192); ScriptHost::str(stack,st,16384); s->recordException(h,c,m,x,st); }
int h_time(NxTimeInfo* out){ HOST_BEGIN(0) if(!out) return 0; out->time=(float)s->time_; out->deltaTime=s->dt_; out->fixedDeltaTime=s->phys_?s->phys_->fixedDt():s->world_.settings.physics.fixedDt; out->timeScale=s->settings.timeScale; out->frame=s->frame_; out->playing=s->running_; out->paused=s->paused_; return 1; HOST_END(0) }
// ---- objects ----
NxObjectId h_create(const char* name,NxObjectId parent){ HOST_BEGIN(0) std::string n; if(!ScriptHost::str(name,n,256)||(!s->running_)||s->stopping_) return 0; if(parent&&!ScriptHost::obj(s,parent)) return 0; return s->world_.create(n,(ObjectId)parent); HOST_END(0) }
NxObjectId h_primitive(const char* kind,const char* name,NxObjectId parent){ HOST_BEGIN(0) std::string k,n; if(!ScriptHost::str(kind,k,32)||!ScriptHost::str(name,n,256)||!s->running_||s->stopping_) return 0; if(parent&&!ScriptHost::obj(s,parent)) return 0;
  ObjectId id=s->world_.create(n,(ObjectId)parent); if(!id) return 0; std::string e; if(!s->world_.addComponent(id,"MeshRenderer",&e)||!s->world_.setProperty(id,"MeshRenderer","primitive",nx::Json(k),&e)){ s->world_.destroy(id); return 0; } return id; HOST_END(0) }
NxObjectId h_instantiate(NxObjectId src,NxObjectId parent){ HOST_BEGIN(0) if(!s->running_||s->stopping_||!ScriptHost::obj(s,src)) return 0; if(parent&&!ScriptHost::obj(s,parent)) return 0;
  ObjectId n=s->world_.duplicate((ObjectId)src); if(!n) return 0; if(parent&&!s->world_.reparent(n,(ObjectId)parent,-1,false)){ s->world_.destroy(n); return 0; } s->registerNewObject(n); return n; HOST_END(0) }
int h_destroy(NxObjectId id){ HOST_BEGIN(0) if(!s->running_||s->stopping_||!ScriptHost::obj(s,id)) return 0; s->requestDestroy((ObjectId)id); return 1; HOST_END(0) }
int h_exists(NxObjectId id){ HOST_BEGIN(0) return s->world_.contains((ObjectId)id)?1:0; HOST_END(0) }
NxObjectId h_find(const char* name){ HOST_BEGIN(0) std::string n; if(!ScriptHost::str(name,n,256)) return 0; for(ObjectId id:s->world_.allIds()){ const Object* o=s->world_.find(id); if(o&&o->name==n) return id; } return 0; HOST_END(0) }
NxObjectId h_find_child(NxObjectId parent,const char* name){ HOST_BEGIN(0) std::string n; const Object* p=ScriptHost::obj(s,parent); if(!p||!ScriptHost::str(name,n,256)) return 0; for(ObjectId c:p->children){ const Object* o=s->world_.find(c); if(o&&o->name==n) return c; } return 0; HOST_END(0) }
int h_get_name(NxObjectId id,char* buf,int cap){ HOST_BEGIN(-1) const Object* o=ScriptHost::obj(s,id); if(!o) return -1; return ScriptHost::copyOut(o->name,buf,cap); HOST_END(-1) }
int h_set_name(NxObjectId id,const char* name){ HOST_BEGIN(0) Object* o=ScriptHost::obj(s,id); std::string n; if(!o||!ScriptHost::str(name,n,256)||n.empty()) return 0; o->name=n; s->world_.touch(); return 1; HOST_END(0) }
NxObjectId h_parent(NxObjectId id){ HOST_BEGIN(0) const Object* o=ScriptHost::obj(s,id); return o?o->parent:0; HOST_END(0) }
int h_child_count(NxObjectId id){ HOST_BEGIN(-1) const Object* o=ScriptHost::obj(s,id); return o?(int)o->children.size():-1; HOST_END(-1) }
NxObjectId h_child(NxObjectId id,int i){ HOST_BEGIN(0) const Object* o=ScriptHost::obj(s,id); if(!o||i<0||(size_t)i>=o->children.size()) return 0; return o->children[(size_t)i]; HOST_END(0) }
int h_set_active(NxObjectId id,int a){ HOST_BEGIN(0) Object* o=ScriptHost::obj(s,id); if(!o) return 0; o->visible=a!=0; s->world_.touch(); return 1; HOST_END(0) }
int h_is_active(NxObjectId id){ HOST_BEGIN(0) return s->world_.contains((ObjectId)id)&&s->world_.effectiveVisible((ObjectId)id)?1:0; HOST_END(0) }
// ---- transform ----
int h_get_transform(NxObjectId id,int space,NxTransform* out){ HOST_BEGIN(0) if(!out||!ScriptHost::obj(s,id)||(space!=NX_SPACE_LOCAL&&space!=NX_SPACE_WORLD)) return 0;
  nx::Transform t=space==NX_SPACE_WORLD?s->world_.worldTransform((ObjectId)id):s->world_.local((ObjectId)id); out->position=ScriptHost::N(t.position); out->rotation={t.rotation.x,t.rotation.y,t.rotation.z,t.rotation.w}; out->scale=ScriptHost::N(t.scale); return 1; HOST_END(0) }
int h_set_transform(NxObjectId id,int space,const NxTransform* in){ HOST_BEGIN(0) if(!in||!ScriptHost::obj(s,id)||(space!=NX_SPACE_LOCAL&&space!=NX_SPACE_WORLD)) return 0;
  if(!ScriptHost::fin(in->position)||!ScriptHost::fin(in->scale)||!std::isfinite(in->rotation.x+in->rotation.y+in->rotation.z+in->rotation.w)) return 0;
  nx::Transform t; t.position=ScriptHost::V(in->position); t.scale=ScriptHost::V(in->scale); t.rotation=Quat{in->rotation.x,in->rotation.y,in->rotation.z,in->rotation.w}; if(t.rotation.x*t.rotation.x+t.rotation.y*t.rotation.y+t.rotation.z*t.rotation.z+t.rotation.w*t.rotation.w<1e-12f) return 0; t.rotation=t.rotation.normalized();
  if(space==NX_SPACE_LOCAL){ if(!s->world_.setLocal((ObjectId)id,t)) return 0; if(s->phys_&&s->phys_->physics().valid(s->phys_->bodyOf((ObjectId)id))){ nx::Transform w=s->world_.worldTransform((ObjectId)id); s->phys_->teleport((ObjectId)id,w.position,w.rotation); } return 1; }
  if(s->phys_&&s->phys_->physics().valid(s->phys_->bodyOf((ObjectId)id))){ s->world_.setWorldTransform((ObjectId)id,t); return s->phys_->teleport((ObjectId)id,t.position,t.rotation)?1:0; }   // bodies: move the body too, or the next step would undo the change
  return s->world_.setWorldTransform((ObjectId)id,t)?1:0; HOST_END(0) }
// ---- components ----
int h_has_comp(NxObjectId id,const char* c){ HOST_BEGIN(0) std::string n; return ScriptHost::str(c,n,64)&&s->world_.hasComponent((ObjectId)id,n)?1:0; HOST_END(0) }
int h_add_comp(NxObjectId id,const char* c){ HOST_BEGIN(0) std::string n,e; if(!ScriptHost::str(c,n,64)) return 0; if(!s->world_.addComponent((ObjectId)id,n,&e)){ nx::logWarn("script","AddComponent('"+n+"') failed: "+e); return 0; } return 1; HOST_END(0) }
int h_remove_comp(NxObjectId id,const char* c){ HOST_BEGIN(0) std::string n; return ScriptHost::str(c,n,64)&&s->world_.removeComponent((ObjectId)id,n)?1:0; HOST_END(0) }
int h_get_prop(NxObjectId id,const char* c,const char* k,char* buf,int cap){ HOST_BEGIN(-1) std::string cn,kn; if(!ScriptHost::str(c,cn,64)||!ScriptHost::str(k,kn,64)||!s->world_.hasComponent((ObjectId)id,cn)) return -1;
  nx::Json v=s->world_.getProperty((ObjectId)id,cn,kn); if(v.isNull()) return -1; return ScriptHost::copyOut(v.dump(),buf,cap); HOST_END(-1) }
int h_set_prop(NxObjectId id,const char* c,const char* k,const char* json){ HOST_BEGIN(0) std::string cn,kn,js,e; if(!ScriptHost::str(c,cn,64)||!ScriptHost::str(k,kn,64)||!ScriptHost::str(json,js,65536)) return 0; nx::Json v; if(!nx::Json::parse(js,v,&e)) return 0;
  if(!s->world_.setProperty((ObjectId)id,cn,kn,v,&e)){ nx::logWarn("script","SetProperty "+cn+"."+kn+" rejected: "+e); return 0; } return 1; HOST_END(0) }
int h_set_camera(NxObjectId id){ HOST_BEGIN(0) if(id==0){ s->world_.activeCamera=0; s->world_.touch(); return 1; } if(!s->world_.hasComponent((ObjectId)id,"Camera")) return 0; s->world_.activeCamera=(ObjectId)id; s->world_.touch(); return 1; HOST_END(0) }
NxObjectId h_get_camera(void){ HOST_BEGIN(0) return s->world_.activeCamera; HOST_END(0) }
// ---- physics ----
#define PHYS(FAIL) if(!s->phys_) return FAIL; NxScenePhysics* ph=nx_physics_handle(s->phys_);
int h_force(NxObjectId id,NxVec3 f,int m){ HOST_BEGIN(0) PHYS(0) if(!ScriptHost::fin(f)) return 0; return nx_rb_add_force(ph,id,f,m); HOST_END(0) }
int h_torque(NxObjectId id,NxVec3 f,int m){ HOST_BEGIN(0) PHYS(0) if(!ScriptHost::fin(f)) return 0; return nx_rb_add_torque(ph,id,f,m); HOST_END(0) }
int h_setvel(NxObjectId id,NxVec3 v){ HOST_BEGIN(0) PHYS(0) if(!ScriptHost::fin(v)) return 0; return nx_rb_set_velocity(ph,id,v); HOST_END(0) }
int h_getvel(NxObjectId id,NxVec3* o){ HOST_BEGIN(0) PHYS(0) return nx_rb_get_velocity(ph,id,o); HOST_END(0) }
int h_raycast(NxVec3 o,NxVec3 d,float md,uint32_t mask,NxRayHit* out){ HOST_BEGIN(0) PHYS(0) if(!ScriptHost::fin(o)||!ScriptHost::fin(d)||!std::isfinite(md)) return 0; return nx_physics_raycast(ph,o,d,md,mask,out); HOST_END(0) }
int h_overlap(NxVec3 c,float r,uint32_t mask,NxObjectId* out,int cap){ HOST_BEGIN(0) PHYS(0) if(!ScriptHost::fin(c)||!std::isfinite(r)||cap<0||(cap>0&&!out)) return 0; return nx_physics_overlap_sphere(ph,c,r,mask,out,cap); HOST_END(0) }
int h_char_create(NxObjectId id,const NxCharacterDesc* d){ HOST_BEGIN(0) PHYS(0) if(!d) return 0; return nx_character_create(ph,id,d); HOST_END(0) }
int h_char_move(NxObjectId id,NxVec3 w,float dt,NxCharacterState* out){ HOST_BEGIN(0) PHYS(0) if(!ScriptHost::fin(w)||!std::isfinite(dt)) return 0; return nx_character_move(ph,id,w,dt,out); HOST_END(0) }
int h_char_jump(NxObjectId id,float sp){ HOST_BEGIN(0) PHYS(0) if(!std::isfinite(sp)) return 0; return nx_character_jump(ph,id,sp); HOST_END(0) }
// ---- animation ----
#define ANIM(FAIL) if(!s->anim_) return FAIL; nx::anim::Animator* an=s->anim_->animator((ObjectId)id); if(!an) return FAIL;
int h_aplay(NxObjectId id,const char* clip,float fade){ HOST_BEGIN(0) ANIM(0) std::string c; if(!ScriptHost::str(clip,c,128)||!std::isfinite(fade)) return 0; nx::anim::PlayOptions po; po.fade=std::max(0.f,fade); if(!an->play(c,po)) return 0; an->resume(); return 1; HOST_END(0) }
int h_afloat(NxObjectId id,const char* p,float v){ HOST_BEGIN(0) ANIM(0) std::string n; return ScriptHost::str(p,n,128)&&std::isfinite(v)&&an->setFloat(n,v)?1:0; HOST_END(0) }
int h_abool(NxObjectId id,const char* p,int v){ HOST_BEGIN(0) ANIM(0) std::string n; return ScriptHost::str(p,n,128)&&an->setBool(n,v!=0)?1:0; HOST_END(0) }
int h_atrig(NxObjectId id,const char* p){ HOST_BEGIN(0) ANIM(0) std::string n; return ScriptHost::str(p,n,128)&&an->setTrigger(n)?1:0; HOST_END(0) }
int h_aspeed(NxObjectId id,float sp){ HOST_BEGIN(0) ANIM(0) if(!std::isfinite(sp)) return 0; an->setSpeed(sp); return 1; HOST_END(0) }
int h_apause(NxObjectId id,int p){ HOST_BEGIN(0) ANIM(0) if(p) an->pause(); else an->resume(); return 1; HOST_END(0) }
int h_astate(NxObjectId id,char* buf,int cap){ HOST_BEGIN(-1) ANIM(-1) std::string st=an->directActive()?an->currentClipName():an->currentStateName(); return ScriptHost::copyOut(st,buf,cap); HOST_END(-1) }
// ---- navigation / audio (Stage 9) ----
#define NAV(FAIL) if(!s->nav_) return FAIL;
#define AUD(FAIL) if(!s->audio_) return FAIL;
nx::Vec3 toV(NxVec3 v){ return nx::Vec3{v.x,v.y,v.z}; }
NxVec3 fromV(nx::Vec3 v){ NxVec3 o; o.x=v.x; o.y=v.y; o.z=v.z; return o; }
int h_nav_dest(NxObjectId id,NxVec3 d){ HOST_BEGIN(0) NAV(0) if(!s->running_||!ScriptHost::obj(s,id)||!ScriptHost::fin(d)) return 0; return s->nav_->setDestination((ObjectId)id,toV(d))?1:0; HOST_END(0) }
int h_nav_follow(NxObjectId id,NxObjectId t){ HOST_BEGIN(0) NAV(0) if(!ScriptHost::obj(s,id)||(t&&!ScriptHost::obj(s,t))) return 0; return s->nav_->setFollowTarget((ObjectId)id,(ObjectId)t)?1:0; HOST_END(0) }
int h_nav_stop(NxObjectId id){ HOST_BEGIN(0) NAV(0) if(!ScriptHost::obj(s,id)) return 0; s->nav_->stopAgent((ObjectId)id); return 1; HOST_END(0) }
int h_nav_status(NxObjectId id,NxNavInfo* o){ HOST_BEGIN(0) NAV(0) if(!o||!ScriptHost::obj(s,id)) return 0; nx::nav::AgentInfo i=s->nav_->info((ObjectId)id);
  o->status=(int)i.status; o->remaining=i.remaining; o->waypoints=(int)std::min<size_t>(i.waypoints,1u<<20); o->velocity=fromV(i.velocity); o->destination=fromV(i.destination); return 1; HOST_END(0) }
int h_nav_path(NxVec3 a,NxVec3 b,NxVec3* out,int cap){ HOST_BEGIN(-1) NAV(-1) if(!ScriptHost::fin(a)||!ScriptHost::fin(b)||cap<0||(cap>0&&!out)) return -1; nx::nav::PathResult r; if(!s->nav_->findPath(toV(a),toV(b),r)||!r.found) return 0;
  int n=(int)std::min<size_t>(r.points.size(),(size_t)cap); for(int i=0;i<n;i++) out[i]=fromV(r.points[(size_t)i]); return (int)r.points.size()<=cap?n:-1; HOST_END(-1) }
int h_nav_sample(NxVec3 p,float md,NxVec3* o){ HOST_BEGIN(0) NAV(0) if(!o||!ScriptHost::fin(p)||!std::isfinite(md)) return 0; nx::Vec3 r; if(!s->nav_->mesh().nearest(toV(p),std::max(0.f,md),r)) return 0; *o=fromV(r); return 1; HOST_END(0) }
int h_a_play(NxObjectId id){ HOST_BEGIN(0) AUD(0) if(!ScriptHost::obj(s,id)) return 0; return s->audio_->play((ObjectId)id)?1:0; HOST_END(0) }
int h_a_pause(NxObjectId id){ HOST_BEGIN(0) AUD(0) if(!ScriptHost::obj(s,id)) return 0; return s->audio_->pause((ObjectId)id)?1:0; HOST_END(0) }
int h_a_resume(NxObjectId id){ HOST_BEGIN(0) AUD(0) if(!ScriptHost::obj(s,id)) return 0; return s->audio_->resume((ObjectId)id)?1:0; HOST_END(0) }
int h_a_stop(NxObjectId id){ HOST_BEGIN(0) AUD(0) if(!ScriptHost::obj(s,id)) return 0; return s->audio_->stopSource((ObjectId)id)?1:0; HOST_END(0) }
int h_a_is(NxObjectId id){ HOST_BEGIN(0) AUD(0) if(!ScriptHost::obj(s,id)) return 0; return s->audio_->isPlaying((ObjectId)id)?1:0; HOST_END(0) }
int h_a_at(const char* clip,NxVec3 p,float v,float pi){ HOST_BEGIN(0) AUD(0) std::string c; if(!ScriptHost::str(clip,c,256)||!ScriptHost::fin(p)||!std::isfinite(v)||!std::isfinite(pi)) return 0; return s->audio_->playOneShot(c,toV(p),v,pi,true)?1:0; HOST_END(0) }
int h_a_master(float v){ HOST_BEGIN(0) AUD(0) if(!std::isfinite(v)) return 0; s->audio_->setMasterVolume(std::max(0.f,v)); return 1; HOST_END(0) }
// ---- particles (Stage 9.2) ----
#define PART(FAIL) if(!s->particles_) return FAIL;
int h_p_play(NxObjectId id){ HOST_BEGIN(0) PART(0) if(!ScriptHost::obj(s,id)) return 0; return s->particles_->play((ObjectId)id)?1:0; HOST_END(0) }
int h_p_pause(NxObjectId id){ HOST_BEGIN(0) PART(0) if(!ScriptHost::obj(s,id)) return 0; return s->particles_->pause((ObjectId)id)?1:0; HOST_END(0) }
int h_p_stop(NxObjectId id,int clear){ HOST_BEGIN(0) PART(0) if(!ScriptHost::obj(s,id)) return 0; return s->particles_->stopEmitter((ObjectId)id,clear!=0)?1:0; HOST_END(0) }
int h_p_restart(NxObjectId id){ HOST_BEGIN(0) PART(0) if(!ScriptHost::obj(s,id)) return 0; return s->particles_->restart((ObjectId)id)?1:0; HOST_END(0) }
int h_p_burst(NxObjectId id,int n){ HOST_BEGIN(0) PART(0) if(!ScriptHost::obj(s,id)||n<0) return 0; return s->particles_->burst((ObjectId)id,std::min(n,5000))?1:0; HOST_END(0) }
int h_p_is(NxObjectId id){ HOST_BEGIN(0) PART(0) if(!ScriptHost::obj(s,id)) return 0; return s->particles_->isPlaying((ObjectId)id)?1:0; HOST_END(0) }
int h_p_alive(NxObjectId id){ HOST_BEGIN(-1) PART(-1) if(!ScriptHost::obj(s,id)) return -1; return (int)std::min<size_t>(s->particles_->aliveCount((ObjectId)id),(size_t)1<<30); HOST_END(-1) }
int h_p_preset(NxObjectId id,const char* name){ HOST_BEGIN(0) PART(0) std::string n; nx::particles::Preset p; if(!ScriptHost::obj(s,id)||!ScriptHost::str(name,n,64)||!nx::particles::presetFromString(n,p)) return 0; return s->particles_->applyPreset((ObjectId)id,p)?1:0; HOST_END(0) }
#define TER(FAIL) if(!s->terrain_) return FAIL;
int h_t_height(float x,float z,float* o){ HOST_BEGIN(0) TER(0) float y; if(!o||!std::isfinite(x)||!std::isfinite(z)||!s->terrain_->heightAny(x,z,y)) return 0; *o=y; return 1; HOST_END(0) }
int h_t_normal(float x,float z,NxVec3* o){ HOST_BEGIN(0) TER(0) float y; nx::Vec3 n; if(!o||!std::isfinite(x)||!std::isfinite(z)||!s->terrain_->heightAny(x,z,y,&n)) return 0; *o=NxVec3{n.x,n.y,n.z}; return 1; HOST_END(0) }
int h_t_ray(NxVec3 o,NxVec3 d,float md,NxVec3* out){ HOST_BEGIN(0) TER(0) if(!out||!std::isfinite(md)||md<=0) return 0; nx::Vec3 dir{d.x,d.y,d.z}; if(!std::isfinite(dir.x+dir.y+dir.z)||length(dir)<1e-9f||!std::isfinite(o.x+o.y+o.z)) return 0; nx::ObjectId w; nx::Vec3 h; if(!s->terrain_->raycastAll(nx::Ray{{o.x,o.y,o.z},normalize(dir)},md,w,h)) return 0; *out=NxVec3{h.x,h.y,h.z}; return 1; HOST_END(0) }
int h_t_modify(NxVec3 p,int mode,float r,float st){ HOST_BEGIN(0) TER(0) if(mode<0||mode>4||!std::isfinite(p.x+p.y+p.z+r+st)||r<=0) return 0; static const nx::terrain::BrushMode M[]={nx::terrain::BrushMode::Raise,nx::terrain::BrushMode::Lower,nx::terrain::BrushMode::Smooth,nx::terrain::BrushMode::Flatten,nx::terrain::BrushMode::Noise};
  nx::terrain::Brush b; b.mode=M[mode]; b.radius=std::min(r,200.f); b.strength=st; b.target=p.y; b.falloff=.5f; for(nx::ObjectId id:s->world_.allIds()){ if(!s->terrain_->terrain(id)) continue; if(!s->terrain_->brush(id,{p.x,p.y,p.z},b).empty()) return 1; } return 0; HOST_END(0) }
int h_t_paint(NxVec3 p,int layer,float r,float st){ HOST_BEGIN(0) TER(0) if(!std::isfinite(p.x+p.y+p.z+r+st)||r<=0) return 0; for(nx::ObjectId id:s->world_.allIds()){ if(!s->terrain_->terrain(id)) continue; if(!s->terrain_->paint(id,{p.x,p.y,p.z},layer,std::min(r,200.f),st,.5f).empty()) return 1; } return 0; HOST_END(0) }
int h_wind(float dir,float st){ HOST_BEGIN(0) if(!s->veg_||!std::isfinite(dir)||!std::isfinite(st)) return 0; s->veg_->settings.windDirection=dir; s->veg_->settings.windStrength=std::max(0.f,std::min(4.f,st)); return 1; HOST_END(0) }
int h_vcount(NxObjectId id){ HOST_BEGIN(-1) if(!s->veg_||!ScriptHost::obj(s,id)||!s->world_.find((nx::ObjectId)id)->vegetation) return -1; return (int)std::min<size_t>(s->veg_->instanceCount((nx::ObjectId)id),(size_t)1<<30); HOST_END(-1) }
int h_wheight(float x,float z,float* o){ HOST_BEGIN(0) float y; if(!o||!s->water_||!s->water_->surfaceAny(x,z,y)) return 0; *o=y; return 1; HOST_END(0) }
float h_wdepth(float x,float y,float z){ HOST_BEGIN(0.f) if(!s->water_) return 0.f; return s->water_->depthAt(x,y,z); HOST_END(0.f) }
#define ENV(R) if(!s->env_||!s->env_->activeObject()) return R;
int h_env_time(float h){ HOST_BEGIN(0) ENV(0) return s->env_->setTimeOfDay(h)?1:0; HOST_END(0) }
float h_env_gtime(void){ HOST_BEGIN(-1.f) ENV(-1.f) return (float)s->env_->timeOfDay(); HOST_END(-1.f) }
int h_env_weather(const char* name,float sec){ HOST_BEGIN(0) ENV(0) std::string n; nx::WeatherKind k; if(!ScriptHost::str(name,n,32)||!nx::environment::weatherFromString(n,k)||!std::isfinite(sec)) return 0; return s->env_->setWeather(k,sec)?1:0; HOST_END(0) }
int h_env_gweather(char* buf,int cap){ HOST_BEGIN(-1) ENV(-1) return ScriptHost::copyOut(std::string(nx::environment::toString(s->env_->weather())),buf,cap); HOST_END(-1) }
int h_env_lightning(float d){ HOST_BEGIN(0) ENV(0) if(!std::isfinite(d)) return 0; s->env_->triggerLightning(d); return 1; HOST_END(0) }
int h_env_wind(float dir,float st){ HOST_BEGIN(0) ENV(0) if(!std::isfinite(dir)||!std::isfinite(st)) return 0; nx::Object* o=s->world_.find(s->env_->activeObject()); if(!o||!o->environment) return 0; o->environment->windDirection=dir; o->environment->windStrength=std::max(0.f,std::min(4.f,st)); s->world_.touch(); return 1; HOST_END(0) }
float h_env_day(void){ HOST_BEGIN(-1.f) ENV(-1.f) return s->env_->daylight(); HOST_END(-1.f) }
// ---- input ----
nx::Key K(int k){ return (k>0&&k<128)?(nx::Key)k:nx::Key::None; }
int h_kd(int k){ HOST_BEGIN(0) return s->input_&&s->input_->keyDown(K(k)); HOST_END(0) }
int h_kp(int k){ HOST_BEGIN(0) return s->input_&&s->input_->keyPressed(K(k)); HOST_END(0) }
int h_kr(int k){ HOST_BEGIN(0) return s->input_&&s->input_->keyReleased(K(k)); HOST_END(0) }
int h_md(int b){ HOST_BEGIN(0) return s->input_&&s->input_->mouseDown(b); HOST_END(0) }
int h_mp(int b){ HOST_BEGIN(0) return s->input_&&s->input_->mousePressed(b); HOST_END(0) }
int h_mr(int b){ HOST_BEGIN(0) return s->input_&&s->input_->mouseReleased(b); HOST_END(0) }
int h_pointer(NxPointerInfo* o){ HOST_BEGIN(0) if(!o||!s->input_) return 0; o->x=s->input_->pointerX(); o->y=s->input_->pointerY(); o->dx=s->input_->pointerDX(); o->dy=s->input_->pointerDY(); o->scroll=s->input_->scroll(); return 1; HOST_END(0) }
int h_tcount(void){ HOST_BEGIN(0) return s->input_?s->input_->touchCount():0; HOST_END(0) }
int h_touch(int slot,NxTouchInfo* o){ HOST_BEGIN(0) nx::Touch t; if(!o||!s->input_||slot<0||!s->input_->touch(slot,t)) return 0; o->id=t.id; o->phase=(int)t.phase; o->x=t.x; o->y=t.y; o->dx=t.dx; o->dy=t.dy; return 1; HOST_END(0) }
float h_axis(const char* name){ HOST_BEGIN(0.f) std::string n; if(!s->input_||!ScriptHost::str(name,n,64)) return 0.f; return s->input_->axis(n); HOST_END(0.f) }
// ---- save data ----
int h_sset(const char* k,const char* v){ HOST_BEGIN(0) std::string a,b; return ScriptHost::str(k,a,128)&&ScriptHost::str(v,b,65536)&&s->saveSet(a,b)?1:0; HOST_END(0) }
int h_sget(const char* k,char* buf,int cap){ HOST_BEGIN(-1) std::string a,out; if(!ScriptHost::str(k,a,128)||s->saveGet(a,out)<0) return -1; return ScriptHost::copyOut(out,buf,cap); HOST_END(-1) }
int h_sflush(void){ HOST_BEGIN(0) return s->saveFlush()?1:0; HOST_END(0) }
NxHostApi build(){ NxHostApi a{}; a.abiVersion=NX_SCRIPT_ABI_VERSION; a.structSize=(uint32_t)sizeof(NxHostApi);
  a.log=h_log; a.report_exception=h_report; a.get_time=h_time; a.create_object=h_create; a.create_primitive=h_primitive; a.instantiate=h_instantiate; a.destroy_object=h_destroy; a.object_exists=h_exists; a.find_object=h_find; a.find_child=h_find_child;
  a.get_name=h_get_name; a.set_name=h_set_name; a.get_parent=h_parent; a.get_child_count=h_child_count; a.get_child=h_child; a.set_active=h_set_active; a.is_active=h_is_active; a.get_transform=h_get_transform; a.set_transform=h_set_transform;
  a.has_component=h_has_comp; a.add_component=h_add_comp; a.remove_component=h_remove_comp; a.get_property=h_get_prop; a.set_property=h_set_prop; a.set_active_camera=h_set_camera; a.get_active_camera=h_get_camera;
  a.add_force=h_force; a.add_torque=h_torque; a.set_velocity=h_setvel; a.get_velocity=h_getvel; a.raycast=h_raycast; a.overlap_sphere=h_overlap; a.character_create=h_char_create; a.character_move=h_char_move; a.character_jump=h_char_jump;
  a.anim_play=h_aplay; a.anim_set_float=h_afloat; a.anim_set_bool=h_abool; a.anim_trigger=h_atrig; a.anim_set_speed=h_aspeed; a.anim_set_paused=h_apause; a.anim_get_state=h_astate;
  a.key_down=h_kd; a.key_pressed=h_kp; a.key_released=h_kr; a.mouse_down=h_md; a.mouse_pressed=h_mp; a.mouse_released=h_mr; a.get_pointer=h_pointer; a.touch_count=h_tcount; a.get_touch=h_touch; a.get_axis=h_axis;
  a.save_set=h_sset; a.save_get=h_sget; a.save_flush=h_sflush;
  a.nav_set_destination=h_nav_dest; a.nav_follow=h_nav_follow; a.nav_stop=h_nav_stop; a.nav_status=h_nav_status; a.nav_find_path=h_nav_path; a.nav_sample=h_nav_sample;
  a.audio_play=h_a_play; a.audio_pause=h_a_pause; a.audio_resume=h_a_resume; a.audio_stop=h_a_stop; a.audio_is_playing=h_a_is; a.audio_play_at=h_a_at; a.audio_set_master=h_a_master;
  a.wind_set=h_wind; a.vegetation_count=h_vcount; a.water_height=h_wheight; a.water_depth=h_wdepth; a.env_set_time=h_env_time; a.env_get_time=h_env_gtime; a.env_set_weather=h_env_weather; a.env_get_weather=h_env_gweather; a.env_lightning=h_env_lightning; a.env_set_wind=h_env_wind; a.env_daylight=h_env_day; a.terrain_height=h_t_height; a.terrain_normal=h_t_normal; a.terrain_raycast=h_t_ray; a.terrain_modify=h_t_modify; a.terrain_paint=h_t_paint; a.particle_play=h_p_play; a.particle_pause=h_p_pause; a.particle_stop=h_p_stop; a.particle_restart=h_p_restart; a.particle_burst=h_p_burst; a.particle_is_playing=h_p_is; a.particle_alive=h_p_alive; a.particle_apply_preset=h_p_preset; return a; }
}
namespace nx { const NxHostApi& ScriptSystem::hostApi(){ static const NxHostApi api=build(); return api; } }
