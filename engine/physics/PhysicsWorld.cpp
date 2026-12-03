#include "PhysicsWorld.h"
#include "../core/JobSystem.h"
#include <algorithm>
#include <chrono>
namespace nx::phys {
const char* toString(EventType t){ switch(t){ case EventType::CollisionEnter: return "CollisionEnter"; case EventType::CollisionStay: return "CollisionStay"; case EventType::CollisionExit: return "CollisionExit";
  case EventType::TriggerEnter: return "TriggerEnter"; case EventType::TriggerStay: return "TriggerStay"; default: return "TriggerExit"; } }

PhysicsWorld::PhysicsWorld(){ pairs_.reserve(256); events_.reserve(64); }
PhysicsWorld::~PhysicsWorld()=default;

void PhysicsWorld::jobsFor(size_t n,size_t grain,const std::function<void(size_t,size_t)>& fn)const{
  if(jobs_&&n>=grain*2) jobs_->parallelFor(n,grain,fn); else if(n) fn(0,n); }

// ================================================================================================ bodies
void PhysicsWorld::updateInertia(Body& b)const{
  if(b.type!=BodyType::Dynamic){ b.invInertiaWorld=Mat3::zero(); return; }
  Mat3 R=Mat3::fromQuat(b.rot); b.invInertiaWorld=R*b.invInertiaLocal*R.transposed(); }
void PhysicsWorld::setupMass(Body& b,float mass){
  if(b.type!=BodyType::Dynamic){ b.mass=0; b.invMass=0; b.invInertiaLocal=Mat3::zero(); updateInertia(b); return; }
  MassProps mp; if(!computeMassProps(b.shape,mass,mp)){ b.mass=mass; b.invMass=1.f/mass; b.invInertiaLocal=Mat3::zero(); return; }
  // computeMassProps returns the tensor about the shape centre in the body frame (centre == COM) -> invert once
  bool ok; Mat3 inv=mp.inertia.inverse(&ok); b.mass=mass; b.invMass=1.f/mass; b.invInertiaLocal=ok?inv:Mat3::zero(); updateInertia(b); }

AABB PhysicsWorld::tightAABB(const Body& b)const{ return shapeAABB(b.shape,b.shapePose()); }

BodyHandle PhysicsWorld::create(const BodyDesc& d,std::string* err){
  auto fail=[&](const std::string& m){ if(err) *err=m; return BodyHandle{}; };
  if(!finite3(d.position)||!std::isfinite(d.rotation.x+d.rotation.y+d.rotation.z+d.rotation.w)) return fail("non-finite pose");
  if(!finite3(d.linearVelocity)||!finite3(d.angularVelocity)) return fail("non-finite velocity");
  std::string why; if(!d.shape.valid(&why)) return fail("invalid collider: "+why);
  if(d.layer>31) return fail("layer must be 0..31");
  if(d.type==BodyType::Dynamic){
    if(d.shape.type==ShapeType::Plane) return fail("plane colliders are static only");
    if(d.shape.type==ShapeType::Mesh) return fail("mesh colliders are static / kinematic only: use a primitive collider for dynamic bodies");
    if(!(d.mass>0)||!std::isfinite(d.mass)) return fail("dynamic bodies need mass > 0"); }
  else if(d.shape.type==ShapeType::Plane&&d.type!=BodyType::Static) return fail("plane colliders are static only");
  if(!(d.material.friction>=0)||!(d.material.restitution>=0)) return fail("friction / restitution must be >= 0");
  uint32_t i; if(!freeBodies_.empty()){ i=freeBodies_.back(); freeBodies_.pop_back(); } else { i=(uint32_t)bodies_.size(); bodies_.emplace_back(); }
  Body& b=bodies_[i]; uint32_t gen=b.gen; b=Body(); b.gen=gen; b.alive=true; b.type=d.type; b.shape=d.shape; b.shape.center={}; b.shape.rotation=Quat{};
  b.com=d.shape.center; b.shapeRot=d.shape.rotation.normalized(); b.rot=d.rotation.normalized(); b.pos=d.position+b.rot.rotate(b.com); b.prevPos=b.pos; b.prevRot=b.rot;
  b.useGravity=d.useGravity; b.gravityScale=d.gravityScale; b.linDamp=std::max(0.f,d.linearDamping); b.angDamp=std::max(0.f,d.angularDamping); b.quadDrag=std::max(0.f,d.quadraticDrag);
  b.freezeP=d.freezePosition; b.freezeR=d.freezeRotation; b.ccd=d.continuous; b.allowSleep=d.allowSleep; b.trigger=d.isTrigger; b.layer=d.layer; b.mat=d.material; b.user=d.userData;
  if(d.type!=BodyType::Static){ b.linVel=d.linearVelocity; b.angVel=d.angularVelocity; }
  setupMass(b,d.mass); alive_++;
  AABB t=tightAABB(b); b.fat=aabbFatten(t,settings.aabbMargin); b.inStatic=d.type==BodyType::Static;
  b.proxy=(b.inStatic?staticTree_:dynTree_).create(b.fat,i); b.moved=true; moved_.push_back(i); return {i,b.gen}; }

void PhysicsWorld::removeProxy(Body& b){ if(b.proxy>=0){ (b.inStatic?staticTree_:dynTree_).destroy(b.proxy); b.proxy=-1; } }

bool PhysicsWorld::destroy(BodyHandle h){
  Body* b=get(h); if(!b) return false; uint32_t i=h.index;
  for(size_t k=pairs_.size();k-->0;) if(pairs_[k].a==i||pairs_[k].b==i) removePair((uint32_t)k,true);
  for(size_t k=0;k<joints_.size();k++) if(joints_[k].alive&&(joints_[k].a==i||joints_[k].b==i)){ joints_[k].alive=false; joints_[k].gen++; freeJoints_.push_back((uint32_t)k); }
  if(b->sleeping){ auto it=sleepIslands_.find(b->island); if(it!=sleepIslands_.end()){ auto& v=it->second; v.erase(std::remove(v.begin(),v.end(),i),v.end()); if(v.empty()) sleepIslands_.erase(it); } }
  removeProxy(*b); b->alive=false; b->gen++; b->shape=ShapeDesc(); freeBodies_.push_back(i); alive_--;
  if(!inStep_) deliver(); return true; }
void PhysicsWorld::clear(){
  for(size_t i=0;i<bodies_.size();i++) if(bodies_[i].alive) destroy({(uint32_t)i,bodies_[i].gen});
  bodies_.clear(); freeBodies_.clear(); moved_.clear(); pairs_.clear(); pairIndex_.clear(); joints_.clear(); freeJoints_.clear(); sleepIslands_.clear(); staticTree_.clear(); dynTree_.clear(); alive_=0; acc_=0; alpha_=0; }
bool PhysicsWorld::valid(BodyHandle h)const{ return get(h)!=nullptr; }
uint64_t PhysicsWorld::userData(BodyHandle h)const{ const Body* b=get(h); return b?b->user:0; }
BodyType PhysicsWorld::type(BodyHandle h)const{ const Body* b=get(h); return b?b->type:BodyType::Static; }

bool PhysicsWorld::pose(BodyHandle h,Vec3& p,Quat& q)const{ const Body* b=get(h); if(!b) return false; q=b->rot; p=b->originPos(); return true; }
bool PhysicsWorld::interpolatedPose(BodyHandle h,float a,Vec3& p,Quat& q)const{
  const Body* b=get(h); if(!b) return false; a=clampf(a,0,1);
  Quat r=qslerp(b->prevRot,b->rot,a); Vec3 c=lerp(b->prevPos,b->pos,a); q=r; p=c-r.rotate(b->com); return true; }
bool PhysicsWorld::setPose(BodyHandle h,Vec3 pos,Quat rot){
  Body* b=get(h); if(!b||!finite3(pos)||!std::isfinite(rot.x+rot.y+rot.z+rot.w)) return false;
  b->rot=rot.normalized(); b->pos=pos+b->rot.rotate(b->com); b->prevPos=b->pos; b->prevRot=b->rot; b->hasTarget=false; updateInertia(*b);
  if(b->sleeping) wakeIsland(h.index); b->sleepTimer=0; refreshProxy(h.index,true); return true; }
bool PhysicsWorld::moveKinematic(BodyHandle h,Vec3 pos,Quat rot){
  Body* b=get(h); if(!b||b->type!=BodyType::Kinematic||!finite3(pos)||!std::isfinite(rot.x+rot.y+rot.z+rot.w)) return false;
  Quat q=rot.normalized(); b->tgtRot=q; b->tgtPos=pos+q.rotate(b->com); b->hasTarget=true; return true; }

bool PhysicsWorld::linearVelocity(BodyHandle h,Vec3& v)const{ const Body* b=get(h); if(!b) return false; v=b->linVel; return true; }
bool PhysicsWorld::angularVelocity(BodyHandle h,Vec3& w)const{ const Body* b=get(h); if(!b) return false; w=b->angVel; return true; }
void PhysicsWorld::wakeBody(Body& b){ b.sleeping=false; b.sleepTimer=0; }
void PhysicsWorld::wakeUp(BodyHandle h){ Body* b=get(h); if(b){ if(b->sleeping) wakeIsland(h.index); b->sleepTimer=0; } }
void PhysicsWorld::sleep(BodyHandle h){ Body* b=get(h); if(!b||b->type!=BodyType::Dynamic||b->sleeping) return; b->sleeping=true; b->linVel={}; b->angVel={}; b->island=nextIsland_++; sleepIslands_[b->island]={h.index}; }
bool PhysicsWorld::isSleeping(BodyHandle h)const{ const Body* b=get(h); return b&&b->sleeping; }
void PhysicsWorld::wakeIsland(uint32_t i){
  Body& b=bodies_[i]; if(!b.sleeping){ b.sleepTimer=0; return; }
  auto it=sleepIslands_.find(b.island); if(it==sleepIslands_.end()){ wakeBody(b); return; }
  std::vector<uint32_t> members=std::move(it->second); sleepIslands_.erase(it);
  for(uint32_t m:members) if(m<bodies_.size()&&bodies_[m].alive) wakeBody(bodies_[m]); }
bool PhysicsWorld::setLinearVelocity(BodyHandle h,Vec3 v){ Body* b=get(h); if(!b||b->type==BodyType::Static||!finite3(v)) return false; if(b->sleeping) wakeIsland(h.index); b->linVel=v; return true; }
bool PhysicsWorld::setAngularVelocity(BodyHandle h,Vec3 w){ Body* b=get(h); if(!b||b->type==BodyType::Static||!finite3(w)) return false; if(b->sleeping) wakeIsland(h.index); b->angVel=w; return true; }
Vec3 PhysicsWorld::velocityAtPoint(BodyHandle h,Vec3 p)const{ const Body* b=get(h); if(!b) return {}; return b->linVel+cross(b->angVel,p-b->pos); }
bool PhysicsWorld::addForce(BodyHandle h,Vec3 f,ForceMode m){
  Body* b=get(h); if(!b||b->type!=BodyType::Dynamic||!finite3(f)) return false; if(b->sleeping) wakeIsland(h.index);
  switch(m){ case ForceMode::Force: b->force+=f; break; case ForceMode::Acceleration: b->force+=f*b->mass; break;
    case ForceMode::Impulse: b->linVel+=f*b->invMass; break; default: b->linVel+=f; break; } return true; }
bool PhysicsWorld::addTorque(BodyHandle h,Vec3 t,ForceMode m){
  Body* b=get(h); if(!b||b->type!=BodyType::Dynamic||!finite3(t)) return false; if(b->sleeping) wakeIsland(h.index);
  switch(m){ case ForceMode::Force: b->torque+=t; break; case ForceMode::Acceleration: b->torque+=(b->invInertiaWorld.inverse()*t); break;
    case ForceMode::Impulse: b->angVel+=b->invInertiaWorld*t; break; default: b->angVel+=t; break; } return true; }
bool PhysicsWorld::addForceAtPoint(BodyHandle h,Vec3 f,Vec3 p,ForceMode m){
  Body* b=get(h); if(!b||b->type!=BodyType::Dynamic||!finite3(f)||!finite3(p)) return false; if(b->sleeping) wakeIsland(h.index);
  Vec3 r=p-b->pos; if(m==ForceMode::Impulse){ b->linVel+=f*b->invMass; b->angVel+=b->invInertiaWorld*cross(r,f); } else { b->force+=f; b->torque+=cross(r,f); } return true; }
bool PhysicsWorld::setMass(BodyHandle h,float m){ Body* b=get(h); if(!b||b->type!=BodyType::Dynamic||!(m>0)||!std::isfinite(m)) return false; setupMass(*b,m); wakeUp(h); return true; }
float PhysicsWorld::mass(BodyHandle h)const{ const Body* b=get(h); return b?b->mass:0; }
bool PhysicsWorld::setUseGravity(BodyHandle h,bool g){ Body* b=get(h); if(!b) return false; b->useGravity=g; wakeUp(h); return true; }
bool PhysicsWorld::setGravityScale(BodyHandle h,float s){ Body* b=get(h); if(!b||!std::isfinite(s)) return false; b->gravityScale=s; wakeUp(h); return true; }
bool PhysicsWorld::setDamping(BodyHandle h,float l,float a,float q){ Body* b=get(h); if(!b||!(l>=0)||!(a>=0)||!(q>=0)) return false; b->linDamp=l; b->angDamp=a; b->quadDrag=q; return true; }
bool PhysicsWorld::setMaterial(BodyHandle h,const PhysicsMaterial& m){ Body* b=get(h); if(!b||!(m.friction>=0)||!(m.restitution>=0)) return false; b->mat=m; wakeUp(h); return true; }
bool PhysicsWorld::setLayer(BodyHandle h,int l){ Body* b=get(h); if(!b||l<0||l>31) return false; b->layer=(uint8_t)l; wakeUp(h); return true; }
bool PhysicsWorld::setTrigger(BodyHandle h,bool t){ Body* b=get(h); if(!b) return false; b->trigger=t; wakeUp(h); return true; }
bool PhysicsWorld::setFreeze(BodyHandle h,uint8_t p,uint8_t r){ Body* b=get(h); if(!b) return false; b->freezeP=p&7; b->freezeR=r&7; return true; }
bool PhysicsWorld::setContinuous(BodyHandle h,bool c){ Body* b=get(h); if(!b) return false; b->ccd=c; return true; }
bool PhysicsWorld::setAllowSleep(BodyHandle h,bool a){ Body* b=get(h); if(!b) return false; b->allowSleep=a; if(!a) wakeUp(h); return true; }
bool PhysicsWorld::setType(BodyHandle h,BodyType t){
  Body* b=get(h); if(!b) return false; if(b->type==t) return true;
  if(t==BodyType::Dynamic&&(b->shape.type==ShapeType::Plane||b->shape.type==ShapeType::Mesh)) return false;
  if(b->sleeping) wakeIsland(h.index); float m=b->mass>0?b->mass:1.f; b->type=t; if(t==BodyType::Static){ b->linVel={}; b->angVel={}; } b->hasTarget=false;
  setupMass(*b,m); bool wantStatic=t==BodyType::Static; if(wantStatic!=b->inStatic){ removeProxy(*b); b->inStatic=wantStatic; b->proxy=(wantStatic?staticTree_:dynTree_).create(b->fat,h.index); }
  for(size_t k=pairs_.size();k-->0;) if(pairs_[k].a==h.index||pairs_[k].b==h.index) removePair((uint32_t)k,true);   // relevance changed: pairs are rebuilt
  refreshProxy(h.index,true); return true; }
AABB PhysicsWorld::aabb(BodyHandle h)const{ const Body* b=get(h); return b?tightAABB(*b):AABB{}; }
bool PhysicsWorld::shapeOf(BodyHandle h,ShapeDesc& s,Pose& p)const{ const Body* b=get(h); if(!b) return false; s=b->shape; p=b->shapePose(); return true; }

void PhysicsWorld::refreshProxy(uint32_t i,bool force){
  Body& b=bodies_[i]; AABB t=tightAABB(b);
  if(!force&&aabbContains(b.fat,t)) return;
  Vec3 d=b.type==BodyType::Static?Vec3{}:b.linVel*(settings.fixedDt*2.f);
  AABB f=aabbFatten(t,settings.aabbMargin); f.min=vmin(f.min,f.min+d); f.max=vmax(f.max,f.max+d); b.fat=f;
  (b.inStatic?staticTree_:dynTree_).move(b.proxy,f); if(!b.moved){ b.moved=true; moved_.push_back(i); } }

// ================================================================================================ pairs
bool PhysicsWorld::relevant(const Body& a,const Body& b)const{
  if(!settings.layersCollide(a.layer,b.layer)) return false;
  if(a.trigger&&b.trigger) return false;
  if(!joints_.empty()) for(const Joint& j:joints_) if(j.alive&&!j.collide){ const Body* ba=&bodies_[j.a]; const Body* bb=&bodies_[j.b]; if((ba==&a&&bb==&b)||(ba==&b&&bb==&a)) return false; }
  if(a.trigger||b.trigger) return a.type!=BodyType::Static||b.type!=BodyType::Static;
  return a.type==BodyType::Dynamic||b.type==BodyType::Dynamic; }
bool PhysicsWorld::isActive(const Body& b)const{
  if(b.type==BodyType::Dynamic) return !b.sleeping;
  if(b.type==BodyType::Kinematic) return b.hasTarget||lengthSq(b.linVel)>1e-10f||lengthSq(b.angVel)>1e-10f;
  return false; }

void PhysicsWorld::updatePairs(){
  for(uint32_t i:moved_){
    if(i>=bodies_.size()||!bodies_[i].alive) continue; Body& a=bodies_[i]; a.moved=false;
    auto visit=[&](int32_t,uint32_t j){
      if(j==i||j>=bodies_.size()) return; uint64_t key=pairKey(i,j); if(pairIndex_.count(key)) return;
      const Body& b=bodies_[j]; if(!b.alive||!aabbOverlap(a.fat,b.fat)||!relevant(a,b)) return;
      Pair p; p.a=std::min(i,j); p.b=std::max(i,j); p.trigger=a.trigger||b.trigger; pairIndex_[key]=(uint32_t)pairs_.size(); pairs_.push_back(p); };
    dynTree_.query(a.fat,visit); if(!a.inStatic) staticTree_.query(a.fat,visit); }
  moved_.clear();
  for(size_t k=pairs_.size();k-->0;){ const Pair& p=pairs_[k]; const Body& a=bodies_[p.a]; const Body& b=bodies_[p.b];
    if(!aabbOverlap(a.fat,b.fat)||!relevant(a,b)){ removePair((uint32_t)k,true); continue; }
    pairs_[k].trigger=a.trigger||b.trigger; } }

void PhysicsWorld::removePair(uint32_t idx,bool emit){
  Pair p=pairs_[idx];
  if(emit&&p.touching){ Pair q=p; q.touching=true; pushEvent(p.trigger?EventType::TriggerExit:EventType::CollisionExit,q); }
  for(uint32_t bi:{p.a,p.b}){ Body& o=bodies_[bi]; if(o.alive&&o.sleeping) wakeIsland(bi); }       // a support vanished: neighbours must re-evaluate
  pairIndex_.erase(pairKey(p.a,p.b)); uint32_t last=(uint32_t)pairs_.size()-1;
  if(idx!=last){ pairs_[idx]=pairs_[last]; pairIndex_[pairKey(pairs_[idx].a,pairs_[idx].b)]=idx; } pairs_.pop_back(); }

void PhysicsWorld::pushEvent(EventType t,const Pair& p){
  PhysicsEvent e; e.type=t; uint32_t ia=p.a,ib=p.b;
  if(p.trigger&&!bodies_[ia].trigger) std::swap(ia,ib);                    // trigger volume first
  e.a=handleOf(ia); e.b=handleOf(ib); e.userDataA=bodies_[ia].user; e.userDataB=bodies_[ib].user;
  if(!p.trigger&&p.m.n>0){ int k=0; for(int i=1;i<p.m.n;i++) if(p.m.c[i].separation<p.m.c[k].separation) k=i; const Contact& c=p.m.c[k];
    e.point=(c.pA+c.pB)*.5f; e.normal=ia==p.a?c.normal:-c.normal; e.impulse=p.impulse; }
  events_.push_back(e); }
void PhysicsWorld::deliver(){ while(delivered_<events_.size()){ PhysicsEvent e=events_[delivered_++]; if(onEvent) onEvent(e); } }

// ================================================================================================ narrow phase
void PhysicsWorld::processPair(Pair& p,float) const{
  const Body& A=bodies_[p.a]; const Body& B=bodies_[p.b]; ShapeRef ra{&A.shape,A.shapePose()},rb{&B.shape,B.shapePose()};
  ContactSet cs; int n=collide(ra,rb,p.trigger?0.f:settings.contactMargin,cs);
  Manifold nm; nm.n=n; Quat qa=A.rot.conjugate(),qb=B.rot.conjugate();
  for(int i=0;i<n;i++){ Contact& c=nm.c[i]; c.pA=cs.pts[i].pA; c.pB=cs.pts[i].pB; c.normal=cs.pts[i].normal; c.separation=cs.pts[i].separation;
    c.lA=qa.rotate(c.pA-A.pos); c.lB=qb.rotate(c.pB-B.pos); c.nLocalA=qa.rotate(c.normal);
    for(int j=0;j<p.m.n;j++){ const Contact& o=p.m.c[j]; if(lengthSq(o.lA-c.lA)<.04f*.04f&&dot(o.nLocalA,c.nLocalA)>.9f){ c.nImp=o.nImp; c.t1Imp=o.t1Imp; c.t2Imp=o.t2Imp; break; } } }
  p.m=nm; }

void PhysicsWorld::narrowphase(){
  tmpIdx_.clear(); active_.clear();
  for(uint32_t k=0;k<pairs_.size();k++){ Pair& p=pairs_[k]; p.processed=false; p.impulse=0; const Body& a=bodies_[p.a]; const Body& b=bodies_[p.b];
    if(!isActive(a)&&!isActive(b)) continue; p.processed=true; tmpIdx_.push_back(k); }
  jobsFor(tmpIdx_.size(),64,[&](size_t lo,size_t hi){ for(size_t i=lo;i<hi;i++) processPair(pairs_[tmpIdx_[i]],settings.fixedDt); });
  for(uint32_t k:tmpIdx_){ Pair& p=pairs_[k]; if(p.m.n==0) continue; Body& a=bodies_[p.a]; Body& b=bodies_[p.b];
    if(!p.trigger){                                                       // touching an awake mover wakes a sleeping island
      float minSep=1e30f; for(int i=0;i<p.m.n;i++) minSep=std::min(minSep,p.m.c[i].separation);
      if(minSep<=settings.contactMargin){ if(a.sleeping&&isActive(b)) wakeIsland(p.a); if(b.sleeping&&isActive(a)) wakeIsland(p.b); } } }
  for(uint32_t k:tmpIdx_){ Pair& p=pairs_[k]; if(p.trigger||p.m.n==0) continue; const Body& a=bodies_[p.a]; const Body& b=bodies_[p.b];
    if(isActive(a)||isActive(b)) active_.push_back(k); } }

void PhysicsWorld::emitPairEvents(){
  for(uint32_t k:tmpIdx_){ Pair& p=pairs_[k]; bool now; 
    if(p.trigger) now=p.m.n>0; else { float minSep=1e30f; for(int i=0;i<p.m.n;i++) minSep=std::min(minSep,p.m.c[i].separation); now=p.m.n>0&&minSep<=(p.touching?settings.contactMargin:settings.linearSlop); }
    if(p.touching) for(int i=0;i<p.m.n;i++) p.impulse+=p.m.c[i].nImp;
    if(now&&!p.touching) pushEvent(p.trigger?EventType::TriggerEnter:EventType::CollisionEnter,p);
    else if(now) pushEvent(p.trigger?EventType::TriggerStay:EventType::CollisionStay,p);
    else if(p.touching) pushEvent(p.trigger?EventType::TriggerExit:EventType::CollisionExit,p);
    p.touching=now; } }

// ================================================================================================ stepping
int PhysicsWorld::update(float frameDt){
  if(!(frameDt>=0)||!std::isfinite(frameDt)) frameDt=0; if(frameDt>1.f) frameDt=1.f;
  if(delivered_>=events_.size()){ events_.clear(); delivered_=0; }
  acc_+=frameDt; int n=0; const float dt=settings.fixedDt;
  while(acc_>=dt&&n<settings.maxStepsPerFrame){ step(); acc_-=dt; n++; }
  if(acc_>=dt) acc_=std::fmod(acc_,dt);                                  // drop the backlog instead of spiralling
  alpha_=acc_/dt; return n; }

void PhysicsWorld::step(){
  auto t0=std::chrono::steady_clock::now(); inStep_=true; const float dt=settings.fixedDt; stats_.steps++;
  if(delivered_>=events_.size()){ events_.clear(); delivered_=0; }
  for(Body& b:bodies_) if(b.alive){ b.prevPos=b.pos; b.prevRot=b.rot;
    if(b.type==BodyType::Kinematic&&b.hasTarget){ b.linVel=(b.tgtPos-b.pos)*(1.f/dt); Quat d=(b.tgtRot*b.rot.conjugate()).normalized(); if(d.w<0) d={-d.x,-d.y,-d.z,-d.w};
      float s=std::sqrt(d.x*d.x+d.y*d.y+d.z*d.z); float ang=2.f*std::atan2(s,d.w); b.angVel=s>1e-9f?Vec3{d.x,d.y,d.z}*(ang/s/dt):Vec3{}; } }
  // broad phase: refit moved proxies (tight AABBs in parallel), then update pairs
  tmpIdx_.clear(); for(uint32_t i=0;i<bodies_.size();i++) if(bodies_[i].alive&&bodies_[i].type!=BodyType::Static&&isActive(bodies_[i])) tmpIdx_.push_back(i);
  tmpBoxes_.resize(tmpIdx_.size());
  jobsFor(tmpIdx_.size(),128,[&](size_t lo,size_t hi){ for(size_t k=lo;k<hi;k++){ const Body& b=bodies_[tmpIdx_[k]]; AABB t=tightAABB(b); Vec3 d=b.linVel*dt; tmpBoxes_[k]=aabbUnion(t,{t.min+d,t.max+d}); } });   // swept over this step: continuous collision queries rely on it
  for(size_t k=0;k<tmpIdx_.size();k++){ Body& b=bodies_[tmpIdx_[k]]; if(!aabbContains(b.fat,tmpBoxes_[k])) refreshProxy(tmpIdx_[k],true); }
  updatePairs(); narrowphase();
  integrateVelocities(dt); prepareContacts(dt); prepareJoints(dt); solveVelocity(dt);
  integratePositions(dt); solvePositions();
  updateSleeping(dt); emitPairEvents();
  for(Body& b:bodies_) if(b.alive){ b.force={}; b.torque={}; }
  stats_.bodies=(uint32_t)alive_; stats_.pairs=(uint32_t)pairs_.size(); stats_.dynamic=stats_.awake=stats_.sleeping=0; uint32_t cc=0;
  for(const Body& b:bodies_) if(b.alive&&b.type==BodyType::Dynamic){ stats_.dynamic++; if(b.sleeping) stats_.sleeping++; else stats_.awake++; }
  for(uint32_t k:active_) cc+=pairs_[k].m.n; stats_.contacts=cc; stats_.joints=0; for(const Joint& j:joints_) if(j.alive) stats_.joints++;
  inStep_=false; deliver(); stepCounter_++;
  stats_.lastStepMs=std::chrono::duration<float,std::milli>(std::chrono::steady_clock::now()-t0).count(); }

void PhysicsWorld::contactsOf(BodyHandle h,std::vector<ContactInfo>& out)const{
  out.clear(); if(!get(h)) return;
  for(const Pair& p:pairs_){ if(p.trigger||(p.a!=h.index&&p.b!=h.index)) continue; bool isA=p.a==h.index; uint32_t o=isA?p.b:p.a;
    for(int i=0;i<p.m.n;i++){ const Contact& c=p.m.c[i]; if(c.separation>settings.contactMargin) continue; out.push_back({handleOf(o),(c.pA+c.pB)*.5f,isA?c.normal:-c.normal,c.separation,c.nImp}); } } }

// ================================================================================================ queries
namespace {
bool rayShape(const ShapeDesc& s,const Pose& pose,const Ray& r,float maxT,float& t,Vec3& n){
  switch(s.type){
    case ShapeType::Plane: { Vec3 pn=pose.q.rotate({0,1,0}); float den=dot(r.dir,pn); float h=dot(r.origin-pose.p,pn); if(h<=0){ t=0; n=pn; return true; } if(den>=0) return false; float tt=-h/den; if(tt>maxT) return false; t=tt; n=pn; return true; }
    case ShapeType::Mesh: { Quat qi=pose.q.conjugate(); Vec3 sc=s.meshScale; Vec3 o=qi.rotate(r.origin-pose.p),d=qi.rotate(r.dir); o={o.x/sc.x,o.y/sc.y,o.z/sc.z}; d={d.x/sc.x,d.y/sc.y,d.z/sc.z};
      float tt; Vec3 ln; int tri=s.mesh->raycast(Ray{o,d},maxT,tt,&ln); if(tri<0) return false; t=tt; Vec3 nw=pose.q.rotate({ln.x/sc.x,ln.y/sc.y,ln.z/sc.z}); nw=normalize(nw); if(dot(nw,r.dir)>0) nw=-nw; n=nw; return true; }
    default: { Convex C; if(!makeConvex(ShapeRef{&s,pose},C)) return false; Convex P; P.kind=Convex::Point; P.v[0]=r.origin; SweepHit h;
      if(!sweepConvexConvex(P,C,r.dir*maxT,1e-4f,h)) return false; t=h.toi*maxT; n=h.normal; return true; } } }
}
bool PhysicsWorld::raycast(const Ray& r,float maxDist,RayHit& out,uint32_t mask,BodyHandle ignore,bool triggers)const{
  if(!(maxDist>0)||!finite3(r.origin)||!finite3(r.dir)||lengthSq(r.dir)<1e-12f) return false; Ray ray{r.origin,normalize(r.dir)}; bool any=false; float best=maxDist;
  auto visit=[&](int32_t,uint32_t j,float cur){ const Body& b=bodies_[j]; if(!b.alive||(ignore.valid()&&ignore.index==j)||!((mask>>b.layer)&1u)||(b.trigger&&!triggers)) return cur;
    float t; Vec3 n; if(rayShape(b.shape,b.shapePose(),ray,cur,t,n)&&t<=best){ best=t; any=true; out.body=handleOf(j); out.distance=t; out.point=ray.origin+ray.dir*t; out.normal=n; out.userData=b.user; return t; } return cur; };
  staticTree_.raycast(ray,best,visit); dynTree_.raycast(ray,best,visit); return any; }
bool PhysicsWorld::sweep(const ShapeDesc& s,const Pose& pose,Vec3 disp,ShapeHit& out,uint32_t mask,BodyHandle ignore,float skin,bool triggers)const{
  AABB mb=shapeAABB(s,pose); mb=aabbUnion(mb,{mb.min+disp,mb.max+disp}); mb=aabbFatten(mb,skin+.001f); bool any=false; out=ShapeHit(); out.hit.toi=2;
  auto visit=[&](int32_t,uint32_t j){ const Body& b=bodies_[j]; if(!b.alive||(ignore.valid()&&ignore.index==j)||!((mask>>b.layer)&1u)||(b.trigger&&!triggers)) return;
    SweepHit h; if(sweepShape(ShapeRef{&s,pose},disp,ShapeRef{&b.shape,b.shapePose()},skin,h)&&h.toi<out.hit.toi){ out.hit=h; out.body=handleOf(j); out.userData=b.user; any=true; } };
  staticTree_.query(mb,visit); dynTree_.query(mb,visit); if(!any) out=ShapeHit(); return any; }
void PhysicsWorld::overlap(const ShapeDesc& s,const Pose& pose,std::vector<BodyHandle>& out,uint32_t mask,BodyHandle ignore,bool triggers)const{
  out.clear(); AABB mb=shapeAABB(s,pose);
  auto visit=[&](int32_t,uint32_t j){ const Body& b=bodies_[j]; if(!b.alive||(ignore.valid()&&ignore.index==j)||!((mask>>b.layer)&1u)||(b.trigger&&!triggers)) return;
    if(!aabbOverlap(mb,tightAABB(b))) return; ContactSet cs; if(collide(ShapeRef{&s,pose},ShapeRef{&b.shape,b.shapePose()},0.f,cs)>0) out.push_back(handleOf(j)); };
  staticTree_.query(mb,visit); dynTree_.query(mb,visit); }
bool PhysicsWorld::overlapAny(const ShapeDesc& s,const Pose& pose,uint32_t mask,BodyHandle ignore,bool triggers)const{ std::vector<BodyHandle> v; overlap(s,pose,v,mask,ignore,triggers); return !v.empty(); }
}
