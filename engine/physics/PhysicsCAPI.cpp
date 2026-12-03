#include "PhysicsCAPI.h"
#include "../core/Json.h"
#include <cstring>
using namespace nx; using namespace nx::phys;
namespace {
ScenePhysics* S(NxScenePhysics* p){ return reinterpret_cast<ScenePhysics*>(p); }
Vec3 V(NxVec3 v){ return {v.x,v.y,v.z}; } NxVec3 N(Vec3 v){ return {v.x,v.y,v.z}; }
bool mode(int m,ForceMode& out){ if(m<0||m>3) return false; out=(ForceMode)m; return true; }
}
extern "C" {
int nx_rb_add_force(NxScenePhysics* p,NxObjectId id,NxVec3 f,int m){ ForceMode fm; return p&&mode(m,fm)&&S(p)->addForce(id,V(f),fm); }
int nx_rb_add_torque(NxScenePhysics* p,NxObjectId id,NxVec3 t,int m){ ForceMode fm; return p&&mode(m,fm)&&S(p)->addTorque(id,V(t),fm); }
int nx_rb_add_force_at_point(NxScenePhysics* p,NxObjectId id,NxVec3 f,NxVec3 pt,int m){ ForceMode fm; return p&&mode(m,fm)&&S(p)->addForceAtPoint(id,V(f),V(pt),fm); }
int nx_rb_set_velocity(NxScenePhysics* p,NxObjectId id,NxVec3 v){ return p&&S(p)->setLinearVelocity(id,V(v)); }
int nx_rb_get_velocity(NxScenePhysics* p,NxObjectId id,NxVec3* o){ Vec3 v; if(!p||!o||!S(p)->linearVelocity(id,v)) return 0; *o=N(v); return 1; }
int nx_rb_set_angular_velocity(NxScenePhysics* p,NxObjectId id,NxVec3 w){ return p&&S(p)->setAngularVelocity(id,V(w)); }
int nx_rb_get_angular_velocity(NxScenePhysics* p,NxObjectId id,NxVec3* o){ Vec3 v; if(!p||!o||!S(p)->angularVelocity(id,v)) return 0; *o=N(v); return 1; }
int nx_rb_set_mass(NxScenePhysics* p,NxObjectId id,float m){ return p&&S(p)->setMass(id,m); }
int nx_rb_wake_up(NxScenePhysics* p,NxObjectId id){ return p&&S(p)->wakeUp(id); }
int nx_rb_is_sleeping(NxScenePhysics* p,NxObjectId id){ return p&&S(p)->isSleeping(id); }
int nx_rb_teleport(NxScenePhysics* p,NxObjectId id,NxVec3 pos,NxQuat q){ return p&&S(p)->teleport(id,V(pos),Quat{q.x,q.y,q.z,q.w}); }
int nx_rb_move_kinematic(NxScenePhysics* p,NxObjectId id,NxVec3 pos,NxQuat q){ return p&&S(p)->setKinematicTarget(id,V(pos),Quat{q.x,q.y,q.z,q.w}); }
int nx_set_property(NxScenePhysics* p,NxObjectId id,const char* c,const char* k,const char* json){
  if(!p||!c||!k||!json) return 0; Json v; std::string e; if(!Json::parse(json,v,&e)) return 0; return S(p)->world().setProperty(id,c,k,v,&e); }
int nx_get_property(NxScenePhysics* p,NxObjectId id,const char* c,const char* k,char* buf,int cap){
  if(!p||!c||!k) return -1; World& w=S(p)->world(); if(!w.hasComponent(id,c)) return -1; std::string s=w.getProperty(id,c,k).dump(); if(s=="null") return -1;
  if(buf&&cap>0){ int n=(int)std::min<size_t>(s.size(),(size_t)cap-1); std::memcpy(buf,s.data(),(size_t)n); buf[n]=0; } return (int)s.size(); }
int nx_physics_set_gravity(NxScenePhysics* p,NxVec3 g){ if(!p||!finite3(V(g))) return 0; S(p)->physics().settings.gravity=V(g); S(p)->world().settings.physics.gravity=V(g); return 1; }
int nx_physics_get_gravity(NxScenePhysics* p,NxVec3* o){ if(!p||!o) return 0; *o=N(S(p)->physics().settings.gravity); return 1; }
int nx_physics_raycast(NxScenePhysics* p,NxVec3 o,NxVec3 d,float maxD,uint32_t mask,NxRayHit* out){
  SceneRayHit h; if(!p||!out||!S(p)->raycast(Ray{V(o),V(d)},maxD,h,mask)) return 0; out->object=h.object; out->point=N(h.point); out->normal=N(h.normal); out->distance=h.distance; return 1; }
int nx_physics_overlap_sphere(NxScenePhysics* p,NxVec3 c,float r,uint32_t mask,NxObjectId* out,int cap){
  if(!p) return 0; std::vector<ObjectId> v; S(p)->overlapSphere(V(c),r,v,mask); for(int i=0;i<cap&&i<(int)v.size()&&out;i++) out[i]=v[i]; return (int)v.size(); }
int nx_physics_set_event_callback(NxScenePhysics* p,NxObjectId id,NxEventCallback cb,void* user){
  if(!p) return 0; ScenePhysics* sp=S(p);
  auto conv=[](const ObjectEvent& e){ NxCollisionEvent n; n.type=(int32_t)e.type; n.self=e.self; n.other=e.other; n.point=N(e.point); n.normal=N(e.normal); n.impulse=e.impulse; return n; };
  if(id){ if(!cb){ sp->setHandler(id,nullptr); return 1; } sp->setHandler(id,[=](const ObjectEvent& e){ NxCollisionEvent n=conv(e); cb(&n,user); }); return 1; }
  if(!cb){ sp->onEvent=nullptr; return 1; }
  sp->onEvent=[=](const PhysicsEvent& e,ObjectId a,ObjectId b){ ObjectEvent oe; oe.type=e.type; oe.self=a; oe.other=b; oe.point=e.point; oe.normal=e.normal; oe.impulse=e.impulse; NxCollisionEvent n=conv(oe); cb(&n,user); };
  return 1; }
int nx_character_create(NxScenePhysics* p,NxObjectId id,const NxCharacterDesc* d){
  if(!p||!d) return 0; CharacterDesc c; c.radius=d->radius; c.height=d->height; c.stepOffset=d->stepOffset; c.slopeLimitDeg=d->slopeLimitDeg; c.skinWidth=d->skinWidth;
  c.groundSnapDistance=d->groundSnapDistance; c.pushPower=d->pushPower; c.layer=(uint8_t)(d->layer&31); return S(p)->addCharacter(id,c)!=nullptr; }
int nx_character_move(NxScenePhysics* p,NxObjectId id,NxVec3 wish,float dt,NxCharacterState* out){
  if(!p) return 0; CharacterController* cc=S(p)->character(id); if(!cc) return 0; const CharacterState& s=cc->move(V(wish),dt);
  if(out){ out->grounded=s.grounded; out->hitWall=s.hitWall; out->hitCeiling=s.hitCeiling; out->onSteepSlope=s.onSteepSlope; out->groundNormal=N(s.groundNormal); out->velocity=N(s.velocity); out->moved=N(s.moved); out->slopeDeg=s.slopeDeg; } return 1; }
int nx_character_jump(NxScenePhysics* p,NxObjectId id,float speed){ if(!p) return 0; CharacterController* cc=S(p)->character(id); return cc&&cc->jump(speed); }
}
