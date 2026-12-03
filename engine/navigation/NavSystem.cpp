#include "NavSystem.h"
#include "physics/ScenePhysics.h"
#include <algorithm>
#include <chrono>
#include <cmath>
namespace nx::nav {
const char* toString(AgentStatus s){ switch(s){ case AgentStatus::Idle: return "idle"; case AgentStatus::Moving: return "moving"; case AgentStatus::Arrived: return "arrived"; case AgentStatus::Failed: return "failed"; case AgentStatus::Partial: return "partial"; } return "?"; }
class NavSystem::PhysSource:public IGeometrySource {
public:
  explicit PhysSource(phys::ScenePhysics* p):p_(p){}
  bool ground(float x,float z,float yTop,float yBottom,float& y,Vec3& n)const override{ phys::SceneRayHit h; if(!p_->raycast(Ray{{x,yTop,z},{0,-1,0}},yTop-yBottom,h)) return false; y=h.point.y; n=h.normal; return true; }
  bool headroom(float x,float y,float z,float height)const override{ phys::SceneRayHit h; const float e=.05f; return !p_->raycast(Ray{{x,y+e,z},{0,1,0}},std::max(0.f,height-e),h); }
private: phys::ScenePhysics* p_;
};
NavSystem::NavSystem(World& w):w_(w){}
NavSystem::~NavSystem()=default;
void NavSystem::bindPhysics(phys::ScenePhysics* p){ phys_=p; physSrc_=p?std::make_unique<PhysSource>(p):nullptr; mesh_.setSource(custom_?custom_:static_cast<const IGeometrySource*>(physSrc_.get())); }
void NavSystem::setSource(const IGeometrySource* s){ custom_=s; mesh_.setSource(s?s:static_cast<const IGeometrySource*>(physSrc_.get())); }
const IGeometrySource* NavSystem::physicsSource()const{ return static_cast<const IGeometrySource*>(physSrc_.get()); }
void NavSystem::releasePhysicsKeepMesh(){ custom_=nullptr; phys_=nullptr; mesh_.detachSource(); physSrc_.reset(); }
void NavSystem::reset(){ agents_.clear(); for(auto& kv:obsCache_) mesh_.removeObstacle(kv.first); obsCache_.clear(); }

void NavSystem::syncObstacles(){
  std::unordered_map<ObjectId,AABB> now; w_.refreshTransforms();
  for(ObjectId id:w_.allIds()){ const Object* o=w_.find(id); if(!o||!o->navObstacle||!o->navObstacle->enabled||!w_.effectiveVisible(id)) continue; Transform t=w_.worldTransform(id); Vec3 h=o->navObstacle->size*.5f; Vec3 lo{1e30f,1e30f,1e30f}, hi{-1e30f,-1e30f,-1e30f};
    for(int i=0;i<8;i++){ Vec3 c=t.rotation.rotate(Vec3{(i&1)?h.x:-h.x,(i&2)?h.y:-h.y,(i&4)?h.z:-h.z}*1.f); c=Vec3{c.x*t.scale.x/1.f,c.y*t.scale.y,c.z*t.scale.z}+t.position; lo={std::min(lo.x,c.x),std::min(lo.y,c.y),std::min(lo.z,c.z)}; hi={std::max(hi.x,c.x),std::max(hi.y,c.y),std::max(hi.z,c.z)}; }
    now[id]=AABB{lo,hi}; }
  for(auto it=obsCache_.begin();it!=obsCache_.end();){ if(!now.count(it->first)){ mesh_.removeObstacle(it->first); it=obsCache_.erase(it); } else ++it; }
  for(auto& kv:now){ mesh_.setObstacle(kv.first,kv.second); obsCache_[kv.first]=kv.second; } }

bool NavSystem::plan(ObjectId id,Agent& a,Vec3 from,Vec3 dest){
  (void)id; PathResult r; a.pathRev=mesh_.revision(); a.dest=dest; if(!mesh_.findPath(from,dest,r)||r.points.empty()){ a.path.clear(); a.idx=0; a.status=AgentStatus::Failed; stats_.failedPaths++; return false; }
  a.path=std::move(r.points); a.idx=a.path.size()>1?1:0; a.partial=r.partial; a.status=r.partial?AgentStatus::Partial:AgentStatus::Moving; return true; }
bool NavSystem::setDestination(ObjectId id,Vec3 dest){
  Object* o=w_.find(id); if(!o||!o->navAgent||!std::isfinite(dest.x+dest.y+dest.z)) return false; w_.refreshTransforms(); Agent& a=agents_[id]; a.follow=0; a.vel={}; a.speed=0; bool ok=plan(id,a,w_.worldTransform(id).position,dest);
  if(ok&&a.path.size()==1&&length(Vec3{a.path[0].x-dest.x,0,a.path[0].z-dest.z})<=o->navAgent->stoppingDistance) a.status=AgentStatus::Arrived; return ok; }
bool NavSystem::setFollowTarget(ObjectId id,ObjectId target){
  Object* o=w_.find(id); if(!o||!o->navAgent) return false; Agent& a=agents_[id]; if(!target){ a.follow=0; return true; } if(!w_.contains(target)) return false; a.follow=target; a.followPos=w_.worldTransform(target).position; a.repathCd=0; return plan(id,a,w_.worldTransform(id).position,a.followPos); }
void NavSystem::stopAgent(ObjectId id){ auto it=agents_.find(id); if(it==agents_.end()) return; it->second.path.clear(); it->second.idx=0; it->second.follow=0; it->second.vel={}; it->second.speed=0; it->second.status=AgentStatus::Idle; }
AgentInfo NavSystem::info(ObjectId id)const{
  AgentInfo r; auto it=agents_.find(id); if(it==agents_.end()) return r; const Agent& a=it->second; r.status=a.status; r.destination=a.dest; r.velocity=a.vel; r.waypoints=a.path.size(); r.hasPath=!a.path.empty(); r.repaths=a.repaths;
  if(!a.path.empty()){ Vec3 p=a.path[std::min(a.idx,a.path.size()-1)]; (void)p; float d=0; const Object* o=w_.find(id); if(o){ Vec3 pos=const_cast<World&>(w_).worldTransform(id).position; Vec3 prev=pos; for(size_t i=a.idx;i<a.path.size();i++){ d+=length(Vec3{a.path[i].x-prev.x,0,a.path[i].z-prev.z}); prev=a.path[i]; } } r.remaining=d; } return r; }
const std::vector<Vec3>* NavSystem::path(ObjectId id)const{ auto it=agents_.find(id); return it==agents_.end()?nullptr:&it->second.path; }

void NavSystem::step(ObjectId id,Agent& a,const NavAgentC& c,float dt){
  Transform t=w_.worldTransform(id); Vec3 pos=t.position;
  // follow a moving target (throttled)
  if(a.follow){ if(!w_.contains(a.follow)){ a.follow=0; } else { a.repathCd-=dt; Vec3 tp=w_.worldTransform(a.follow).position; if(a.repathCd<=0&&length(Vec3{tp.x-a.followPos.x,0,tp.z-a.followPos.z})>mesh_.settings().cellSize){ a.followPos=tp; a.repathCd=.25f; a.repaths++; stats_.repaths++; plan(id,a,pos,tp); } } }
  // obstacles / world changed: validate the remaining path, re-plan when it is no longer walkable
  if(c.autoRepath&&a.pathRev!=mesh_.revision()&&!a.path.empty()&&a.status!=AgentStatus::Arrived){
    bool ok=true; Vec3 prev=pos; for(size_t i=a.idx;i<a.path.size()&&ok;i++){ ok=mesh_.lineWalkable(prev,a.path[i]); prev=a.path[i]; }
    a.pathRev=mesh_.revision(); if(!ok){ a.repaths++; stats_.repaths++; plan(id,a,pos,a.follow?a.followPos:a.dest); } }
  if(a.status==AgentStatus::Failed&&c.autoRepath&&(a.dest.x!=0||a.dest.z!=0||a.follow)){ a.retryCd-=dt; if(a.retryCd<=0){ a.retryCd=.5f; plan(id,a,pos,a.follow?a.followPos:a.dest); } }
  if(a.status!=AgentStatus::Moving&&a.status!=AgentStatus::Partial) return;
  if(a.path.empty()){ a.status=AgentStatus::Idle; return; }
  // remaining distance along the path -> braking
  float remain=0; { Vec3 prev=pos; for(size_t i=a.idx;i<a.path.size();i++){ remain+=length(Vec3{a.path[i].x-prev.x,0,a.path[i].z-prev.z}); prev=a.path[i]; } }
  if(remain<=c.stoppingDistance||a.idx>=a.path.size()){ a.vel={}; a.speed=0; a.path.clear(); a.status=a.partial?AgentStatus::Partial:AgentStatus::Arrived; a.idx=0; if(!a.partial&&onArrive) onArrive(id,pos); return; }
  Vec3 wp=a.path[a.idx]; Vec3 d{wp.x-pos.x,0,wp.z-pos.z}; float dist=length(d); Vec3 dir=dist>1e-6f?d*(1.f/dist):Vec3{};
  float target=std::min(c.speed,std::sqrt(std::max(0.f,2.f*c.acceleration*std::max(0.f,remain-c.stoppingDistance))));
  a.speed=a.speed<target?std::min(target,a.speed+c.acceleration*dt):std::max(target,a.speed-c.acceleration*dt); float move=a.speed*dt;
  while(move>=dist&&a.idx<a.path.size()){ move-=dist; pos.x=wp.x; pos.z=wp.z; a.idx++; if(a.idx>=a.path.size()) break; wp=a.path[a.idx]; d=Vec3{wp.x-pos.x,0,wp.z-pos.z}; dist=length(d); dir=dist>1e-6f?d*(1.f/dist):dir; }
  if(a.idx<a.path.size()&&dist>1e-6f){ pos.x+=dir.x*move; pos.z+=dir.z*move; }
  a.vel=dir*a.speed; if(a.idx>=a.path.size()){ a.vel={}; }
  if(c.snapToGround){ float y; if(mesh_.sampleHeight(pos,y)) pos.y=y; else if(a.idx<a.path.size()) pos.y=a.path[a.idx].y; }
  Quat rot=t.rotation; if(c.faceMovement&&a.speed>.01f){ float want=std::atan2(-dir.x,-dir.z); Vec3 f=t.rotation.rotate(Vec3{0,0,-1}); float cur=std::atan2(-f.x,-f.z); float diff=want-cur; while(diff>3.14159265f) diff-=6.2831853f; while(diff<-3.14159265f) diff+=6.2831853f;
    float maxTurn=c.angularSpeedDeg*3.14159265f/180.f*dt; diff=std::max(-maxTurn,std::min(maxTurn,diff)); rot=Quat::fromAxisAngle(Vec3{0,1,0},diff)*t.rotation; }
  Object* o=w_.find(id); if(phys_&&o&&o->rigidbody) phys_->teleport(id,pos,rot); else { t.position=pos; t.rotation=rot; w_.setWorldTransform(id,t); } }

void NavSystem::update(float dt){
  auto t0=std::chrono::steady_clock::now(); syncObstacles(); stats_.moving=0;
  for(auto it=agents_.begin();it!=agents_.end();){ Object* o=w_.find(it->first); if(!o||!o->navAgent){ it=agents_.erase(it); continue; } step(it->first,it->second,*o->navAgent,dt); if(it->second.status==AgentStatus::Moving||it->second.status==AgentStatus::Partial) stats_.moving++; ++it; }
  stats_.lastUpdateMs=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-t0).count(); }
}
