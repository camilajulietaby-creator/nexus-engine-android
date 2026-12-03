#include "Gameplay.h"
#include <algorithm>
#include <cmath>
namespace nx::phys {
Gameplay::Gameplay(ScenePhysics& sp):sp_(sp){ pre_=sp_.addPreStep([this](float dt){ tick(dt); }); }
Gameplay::~Gameplay(){ sp_.removePreStep(pre_); for(ObjectId id:handlerObjs_) sp_.setHandler(id,nullptr); }

bool Gameplay::addPickup(ObjectId trigger,std::function<bool(ObjectId)> onPickup,uint32_t mask,bool destroyOnPickup,std::string* err){
  const Object* o=sp_.world().find(trigger); if(!o||!o->collider||!o->collider->isTrigger){ if(err)*err="pickup object needs a trigger Collider"; return false; }
  if(!onPickup){ if(err)*err="onPickup callback required"; return false; }
  auto consumed=std::make_shared<bool>(false); ScenePhysics* sp=&sp_;
  sp_.setHandler(trigger,[=](const ObjectEvent& e){
    if(e.type!=EventType::TriggerEnter||*consumed) return; const Object* p=sp->world().find(e.other); if(!p||!p->collider||!((mask>>p->collider->layer)&1u)) return;
    if(onPickup(e.other)){ *consumed=true; if(destroyOnPickup) sp->requestDestroy(trigger); } });
  handlerObjs_.push_back(trigger); return true; }

int Gameplay::addDoor(ObjectId door,Vec3 point,Vec3 axis,float lo,float hi,float fric,std::string* err){
  const Object* o=sp_.world().find(door); if(!o||!o->rigidbody||!o->collider||o->rigidbody->kinematic){ if(err)*err="a door needs a dynamic Rigidbody and a Collider"; return 0; }
  int h=sp_.createHinge(0,door,point,axis,true,lo,hi,fric,err); if(!h) return 0; Door d{nextDoor_++,door,h,normalize(axis)}; doors_.push_back(d); return d.id; }
bool Gameplay::pushDoor(int id,float w){ for(auto& d:doors_) if(d.id==id) return sp_.setAngularVelocity(d.obj,d.axis*w); return false; }
float Gameplay::doorAngle(int id)const{ for(auto& d:doors_) if(d.id==id) return sp_.hingeAngle(d.hinge); return 0.f; }

bool Gameplay::addPlatform(ObjectId id,std::vector<Vec3> wps,float speed,bool pingPong,float wait,std::string* err){
  if(wps.size()<2||!(speed>0)||!std::isfinite(speed)||wait<0){ if(err)*err="a platform needs >= 2 waypoints and speed > 0"; return false; }
  for(Vec3 w:wps) if(!finite3(w)){ if(err)*err="non-finite waypoint"; return false; }
  BodyHandle h=sp_.bodyOf(id); if(sp_.character(id)||!sp_.physics().valid(h)||sp_.physics().type(h)!=BodyType::Kinematic){ if(err)*err="platform object must be a Kinematic Rigidbody with a Collider"; return false; }
  Platform p; p.obj=id; p.wps=std::move(wps); p.speed=speed; p.wait=wait; p.pingPong=pingPong; p.pos=p.wps[0]; plats_.push_back(std::move(p)); return true; }

ObjectId Gameplay::spawnProjectile(const ProjectileDesc& d,std::function<void(const ProjectileHit&)> onHit,std::string* err){
  auto fail=[&](const char* m){ if(err)*err=m; return ObjectId(0); };
  if(!(d.radius>0)||!(d.mass>0)||!finite3(d.position)||!finite3(d.velocity)||!(d.lifetime>0)||d.layer<0||d.layer>31) return fail("invalid projectile description");
  World& w=sp_.world(); ObjectId id=w.create(d.name); std::string e;
  w.addComponent(id,"MeshRenderer",&e); w.setProperty(id,"MeshRenderer","primitive",Json("sphere"));
  w.addComponent(id,"Rigidbody",&e); w.addComponent(id,"Collider",&e);
  w.setProperty(id,"Rigidbody","mass",Json(d.mass)); w.setProperty(id,"Rigidbody","continuous",Json(true)); w.setProperty(id,"Rigidbody","useGravity",Json(d.useGravity));
  w.setProperty(id,"Collider","shape",Json("sphere")); w.setProperty(id,"Collider","radius",Json(.5f)); w.setProperty(id,"Collider","layer",Json(d.layer));
  w.setWorldTransform(id,Transform{d.position,Quat{},{d.radius*2.f,d.radius*2.f,d.radius*2.f}});
  sp_.syncNow(); if(!sp_.setLinearVelocity(id,d.velocity)){ w.destroy(id); return fail("projectile body could not be created (see ScenePhysics::issues())"); }
  Proj p{id,d.lifetime,d.destroyOnHit,d.owner,std::move(onHit)}; proj_.push_back(std::move(p)); handlerObjs_.push_back(id);
  sp_.setHandler(id,[this,id](const ObjectEvent& ev){
    if(ev.type!=EventType::CollisionEnter) return; for(auto& q:proj_) if(q.id==id&&!q.hit){ if(ev.other==q.owner&&q.owner) return;
      q.hit=true; ProjectileHit h{id,ev.other,q.owner,ev.point,ev.normal,ev.impulse}; if(q.onHit) q.onHit(h); if(q.destroyOnHit) sp_.requestDestroy(id); return; } });
  return id; }

void Gameplay::tick(float dt){
  for(auto& p:plats_){ if(!sp_.world().contains(p.obj)||!sp_.physics().valid(sp_.bodyOf(p.obj))) continue;
    if(!p.init){ p.init=true; p.pos=sp_.world().worldTransform(p.obj).position; }
    if(p.waiting>0){ p.waiting-=dt; continue; }
    Vec3 to=p.wps[p.next]-p.pos; float dist=length(to),step=p.speed*dt;
    if(dist<=step){ p.pos=p.wps[p.next]; p.waiting=p.wait;
      if(p.pingPong){ if(p.dir>0&&p.next+1>=p.wps.size()) p.dir=-1; else if(p.dir<0&&p.next==0) p.dir=1; p.next=(size_t)((int)p.next+p.dir); }
      else p.next=(p.next+1)%p.wps.size(); }
    else p.pos=p.pos+to*(step/dist);
    sp_.setKinematicTarget(p.obj,p.pos,sp_.world().worldTransform(p.obj).rotation); }
  for(size_t i=0;i<proj_.size();){ Proj& q=proj_[i]; q.life-=dt;
    if(!sp_.world().contains(q.id)){ proj_.erase(proj_.begin()+i); continue; }
    if(q.life<=0){ sp_.requestDestroy(q.id); proj_.erase(proj_.begin()+i); continue; } i++; } }
}
