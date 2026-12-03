#include "ScenePhysics.h"
#include "../assets/Mesh.h"
#include "../assets/Model.h"
#include "../core/JobSystem.h"
#include "../core/Log.h"
#include <algorithm>
#include <cmath>
namespace nx::phys {
// ================================================================================================ shapes
bool shapeFromCollider(const ColliderC& c,Vec3 sc,std::shared_ptr<const TriMesh> mesh,ShapeDesc& out,std::string* err){
  Vec3 s{std::fabs(sc.x),std::fabs(sc.y),std::fabs(sc.z)}; float smax=std::max(s.x,std::max(s.y,s.z));
  out=ShapeDesc(); out.center={c.center.x*sc.x,c.center.y*sc.y,c.center.z*sc.z}; out.rotation=Quat::fromEulerDeg(c.rotation).normalized();
  switch(c.shape){
    case ColliderShape::Box: out.type=ShapeType::Box; out.halfExtents={c.size.x*.5f*s.x,c.size.y*.5f*s.y,c.size.z*.5f*s.z}; break;
    case ColliderShape::Sphere: out.type=ShapeType::Sphere; out.radius=c.radius*smax; break;
    case ColliderShape::Capsule: out.type=ShapeType::Capsule; out.radius=c.radius*std::max(s.x,s.z); out.height=std::max(c.height*s.y,2.f*out.radius); break;
    case ColliderShape::Plane: out.type=ShapeType::Plane; break;
    case ColliderShape::Mesh: out.type=ShapeType::Mesh; out.mesh=std::move(mesh); out.meshScale=s; if(!out.mesh){ if(err)*err="mesh collider without collision geometry"; return false; } break; }
  return out.valid(err); }

static void circle(DebugDraw& dd,Vec3 c,Vec3 u,Vec3 v,float r,Vec3 col,float a,float w,int N=20,float t0=0,float t1=2.f*kPi){
  Vec3 prev=c+(u*std::cos(t0)+v*std::sin(t0))*r; for(int i=1;i<=N;i++){ float t=t0+(t1-t0)*i/N; Vec3 p=c+(u*std::cos(t)+v*std::sin(t))*r; dd.line(prev,p,col,a,w); prev=p; } }
void drawShape(DebugDraw& dd,const ShapeDesc& s,const Pose& P,Vec3 col,float a,float w,size_t maxTris){
  Vec3 X=P.q.rotate({1,0,0}),Y=P.q.rotate({0,1,0}),Z=P.q.rotate({0,0,1});
  switch(s.type){
    case ShapeType::Box: dd.box({s.halfExtents*-1.f,s.halfExtents},Mat4::TRS(P.p,P.q,{1,1,1}),col,a,w); break;
    case ShapeType::Sphere: circle(dd,P.p,X,Y,s.radius,col,a,w); circle(dd,P.p,X,Z,s.radius,col,a,w); circle(dd,P.p,Y,Z,s.radius,col,a,w); break;
    case ShapeType::Capsule: { float hl=std::max(0.f,s.height*.5f-s.radius),r=s.radius; Vec3 t=P.p+Y*hl,b=P.p-Y*hl;
      circle(dd,t,X,Z,r,col,a,w); circle(dd,b,X,Z,r,col,a,w);
      circle(dd,t,X,Y,r,col,a,w,10,0,kPi); circle(dd,t,Z,Y,r,col,a,w,10,0,kPi); circle(dd,b,X,Y,r,col,a,w,10,kPi,2.f*kPi); circle(dd,b,Z,Y,r,col,a,w,10,kPi,2.f*kPi);
      for(int k=0;k<4;k++){ Vec3 d=(k==0?X:(k==1?Z:(k==2?X*-1.f:Z*-1.f)))*r; dd.line(t+d,b+d,col,a,w); } break; }
    case ShapeType::Plane: { const float H=5.f; for(int i=-2;i<=2;i++){ float o=i*H/2.f; dd.line(P.p+X*o-Z*H,P.p+X*o+Z*H,col,a*.7f,w); dd.line(P.p+Z*o-X*H,P.p+Z*o+X*H,col,a*.7f,w); } dd.line(P.p,P.p+Y*1.f,col,a,w); break; }
    case ShapeType::Mesh: { if(!s.mesh) break; auto W=[&](Vec3 v){ return P.p+P.q.rotate({v.x*s.meshScale.x,v.y*s.meshScale.y,v.z*s.meshScale.z}); };
      if(s.mesh->triangleCount()<=maxTris){ for(uint32_t t=0;t<s.mesh->triangleCount();t++){ Vec3 a0,b0,c0; s.mesh->tri(t,a0,b0,c0); Vec3 p0=W(a0),p1=W(b0),p2=W(c0); dd.line(p0,p1,col,a*.8f,1.f); dd.line(p1,p2,col,a*.8f,1.f); dd.line(p2,p0,col,a*.8f,1.f); } }
      else { AABB b=s.mesh->bounds; b.min={b.min.x*s.meshScale.x,b.min.y*s.meshScale.y,b.min.z*s.meshScale.z}; b.max={b.max.x*s.meshScale.x,b.max.y*s.meshScale.y,b.max.z*s.meshScale.z}; dd.box(b,Mat4::TRS(P.p,P.q,{1,1,1}),col,a,w); } break; } } }

// ================================================================================================ collision geometry sources
static std::shared_ptr<const TriMesh> triMeshFromPrimitive(PrimitiveKind k,std::string* err){
  MeshData m=k==PrimitiveKind::Cube?MeshData::makeCube(1.f):(k==PrimitiveKind::Sphere?MeshData::makeSphere(.5f,24,12):MeshData::makePlane(1.f,1));
  std::vector<Vec3> v; v.reserve(m.vertices.size()); for(auto& x:m.vertices) v.push_back({x.px,x.py,x.pz}); return TriMesh::build(v,m.indices,err); }
static std::shared_ptr<const TriMesh> triMeshFromModel(const std::string& abs,std::string* err){
  ModelData md; ModelImportOptions opt; opt.decodeImages=false; opt.generateTangents=false; if(!importModel(abs,md,err,opt)) return nullptr;
  std::vector<Vec3> v; std::vector<uint32_t> idx; std::vector<char> seen(md.nodes.size(),0);
  std::function<void(int)> visit=[&](int n){ if(n<0||n>=(int)md.nodes.size()||seen[n]) return; seen[n]=1; const ModelNode& nd=md.nodes[n];
    if(nd.mesh>=0&&nd.mesh<(int)md.meshes.size()){ Mat4 W=md.nodeWorld(n);
      for(const ModelPrimitive& p:md.meshes[nd.mesh].primitives){ uint32_t base=(uint32_t)v.size(); for(auto& x:p.mesh.vertices) v.push_back(W.transformPoint({x.px,x.py,x.pz})); for(uint32_t i:p.mesh.indices) idx.push_back(base+i); } }
    for(int c:nd.children) visit(c); };
  for(int r:md.roots) visit(r);
  if(idx.empty()){ if(err)*err="model has no triangles: "+abs; return nullptr; }
  return TriMesh::build(v,idx,err); }

ScenePhysics::ScenePhysics(World& w,JobSystem* jobs):world_(w){ pw_.setJobSystem(jobs); }
ScenePhysics::~ScenePhysics(){ stop(); }
void ScenePhysics::issue(const std::string& m){ if(issueSet_.insert(m).second){ issues_.push_back(m); logWarn("physics",m); } }
std::string ScenePhysics::nameOf(ObjectId id)const{ const Object* o=world_.find(id); return o?o->name+"("+std::to_string(id)+")":"#"+std::to_string(id); }

std::string ScenePhysics::meshKey(const Object& o,const ColliderC& c)const{
  if(c.shape!=ColliderShape::Mesh) return ""; if(!c.mesh.empty()) return "model:"+c.mesh;
  if(o.terrain&&terrainVersion){ const uint64_t v=terrainVersion(o); if(v) return "terrain:"+std::to_string(o.id)+":"+std::to_string(v); }
  if(o.model) return "model:"+o.model->path; if(o.mesh) return std::string("prim:")+toString(o.mesh->primitive); return "none"; }
std::shared_ptr<const TriMesh> ScenePhysics::meshFor(const Object& o,const ColliderC& c,std::string& key,std::string* err){
  key=meshKey(o,c); if(key.empty()) return nullptr;
  if(key=="none"){ if(err)*err="Mesh collider has no mesh source (set Collider.mesh, or add a Model / MeshRenderer to the object)"; return nullptr; }
  auto it=meshCache_.find(key); if(it!=meshCache_.end()) return it->second;
  std::shared_ptr<const TriMesh> m;
  if(key.rfind("terrain:",0)==0){ m=terrainMesh?terrainMesh(o,err):nullptr; if(m){ const std::string pre="terrain:"+std::to_string(o.id)+":"; for(auto i2=meshCache_.begin();i2!=meshCache_.end();) i2=i2->first.rfind(pre,0)==0?meshCache_.erase(i2):std::next(i2); } }
  else if(key.rfind("prim:",0)==0){ PrimitiveKind k=key=="prim:sphere"?PrimitiveKind::Sphere:(key=="prim:plane"?PrimitiveKind::Plane:PrimitiveKind::Cube); m=triMeshFromPrimitive(k,err); }
  else m=triMeshFromModel(world_.resolve(key.substr(6)),err);
  if(m) meshCache_[key]=m; return m; }

// ================================================================================================ lifecycle
void ScenePhysics::applySettings(){
  const ScenePhysicsSettings& s=world_.settings.physics; PhysicsSettings& p=pw_.settings; p.gravity=s.gravity; p.fixedDt=s.fixedDt; p.maxStepsPerFrame=s.maxStepsPerFrame;
  for(int i=0;i<32;i++) p.layerMatrix[i]=s.matrix[i]; }
bool ScenePhysics::buildEntry(ObjectId id,const Object& o,const Transform& wt,const Vec3* carryLin,const Vec3* carryAng){
  const ColliderC& c=*o.collider; Entry e; e.col=c; e.hasRb=o.rigidbody.has_value(); if(e.hasRb) e.rb=*o.rigidbody; e.scale=wt.scale;
  const bool dynamic=e.hasRb&&!e.rb.kinematic; e.type=!e.hasRb?BodyType::Static:(e.rb.kinematic?BodyType::Kinematic:BodyType::Dynamic);
  std::string err,key; std::shared_ptr<const TriMesh> mesh=meshFor(o,c,key,&err);
  if(c.shape==ColliderShape::Mesh&&!mesh){ issue("'"+o.name+"': mesh collider unusable: "+err); return false; }
  if(dynamic&&(c.shape==ColliderShape::Mesh||c.shape==ColliderShape::Plane)){ issue("'"+o.name+"': "+toString(c.shape)+" colliders cannot be dynamic; enable Kinematic or use a Box/Sphere/Capsule collider"); return false; }
  ShapeDesc sh; if(!shapeFromCollider(c,wt.scale,mesh,sh,&err)){ issue("'"+o.name+"': invalid collider: "+err); return false; }
  BodyDesc d; d.type=e.type; d.position=wt.position; d.rotation=wt.rotation; d.shape=sh; d.isTrigger=c.isTrigger; d.layer=(uint8_t)std::max(0,std::min(31,c.layer));
  d.material={c.friction,c.bounce}; d.userData=id;
  if(e.hasRb){ const RigidbodyC& r=e.rb; d.mass=r.mass; d.useGravity=r.useGravity; d.linearDamping=r.drag; d.angularDamping=r.angularDrag; d.continuous=r.continuous; d.allowSleep=r.allowSleep;
    d.freezePosition=r.freezePosition; d.freezeRotation=r.freezeRotation; d.linearVelocity=carryLin?*carryLin:r.linearVelocity; d.angularVelocity=carryAng?*carryAng:r.angularVelocity; }
  e.h=pw_.create(d,&err); if(!e.h.valid()){ issue("'"+o.name+"': body rejected: "+err); return false; }
  e.meshKey=key; e.mesh=mesh; e.lastPos=wt.position; e.lastRot=wt.rotation; entries_[id]=std::move(e); return true; }
void ScenePhysics::destroyEntry(ObjectId id){ auto it=entries_.find(id); if(it==entries_.end()) return; BodyHandle h=it->second.h; entries_.erase(it); pw_.destroy(h); }

bool ScenePhysics::start(std::string* first){
  if(running_) return true; issues_.clear(); issueSet_.clear(); log_.clear(); acc_=0; steps_=0; pw_.clear(); applySettings();
  pw_.onEvent=[this](const PhysicsEvent& e){ dispatch(e); };
  running_=true; world_.refreshTransforms(); epoch_++;
  for(ObjectId id:world_.allIds()){ const Object* o=world_.find(id); if(!o) continue;
    if(o->rigidbody&&!o->collider) issue("'"+o->name+"': Rigidbody without Collider is not simulated");
    if(!o->collider||!world_.effectiveVisible(id)) continue; buildEntry(id,*o,world_.worldTransform(id),nullptr,nullptr); }
  knownRev_=world_.revision(); if(first&&!issues_.empty()) *first=issues_[0]; return true; }
void ScenePhysics::stop(){
  if(!running_) return; running_=false; chars_.clear(); hinges_.clear(); entries_.clear(); pw_.onEvent=nullptr; pw_.clear(); meshCache_.clear(); deferred_.clear(); pendingDestroy_.clear(); }

// ================================================================================================ World -> physics reconciliation
void ScenePhysics::rescan(){
  applySettings(); world_.refreshTransforms(); ++epoch_;
  for(ObjectId id:world_.allIds()){ const Object* o=world_.find(id); if(!o) continue;
    const bool want=o->collider&&world_.effectiveVisible(id)&&!chars_.count(id);
    Entry* e=entry(id);
    if(!want){ if(o->rigidbody&&!o->collider) issue("'"+o->name+"': Rigidbody without Collider is not simulated"); continue; }
    Transform wt=world_.worldTransform(id);
    if(!e){ buildEntry(id,*o,wt,nullptr,nullptr); if(Entry* n=entry(id)) n->epoch=epoch_; continue; }
    e->epoch=epoch_;
    const bool sameScale=e->scale.x==wt.scale.x&&e->scale.y==wt.scale.y&&e->scale.z==wt.scale.z;
    const bool same=e->col==*o->collider&&e->hasRb==o->rigidbody.has_value()&&(!e->hasRb||e->rb==*o->rigidbody)&&sameScale&&e->meshKey==meshKey(*o,*o->collider);
    if(!same){                                                           // component edited / scale changed: rebuild the body, carrying the velocity over
      Vec3 lv{},av{}; bool carry=e->type==BodyType::Dynamic&&e->hasRb&&o->rigidbody&&!o->rigidbody->kinematic&&e->rb.linearVelocity.x==o->rigidbody->linearVelocity.x&&
        e->rb.linearVelocity.y==o->rigidbody->linearVelocity.y&&e->rb.linearVelocity.z==o->rigidbody->linearVelocity.z&&e->rb.angularVelocity.x==o->rigidbody->angularVelocity.x&&
        e->rb.angularVelocity.y==o->rigidbody->angularVelocity.y&&e->rb.angularVelocity.z==o->rigidbody->angularVelocity.z;
      if(carry){ pw_.linearVelocity(e->h,lv); pw_.angularVelocity(e->h,av); }
      destroyEntry(id); if(buildEntry(id,*o,wt,carry?&lv:nullptr,carry?&av:nullptr)) entry(id)->epoch=epoch_; continue; }
    // transform edited from outside
    const float tol=1e-4f*(1.f+length(wt.position)); const bool movedP=length(wt.position-e->lastPos)>tol; const float qd=std::fabs(wt.rotation.x*e->lastRot.x+wt.rotation.y*e->lastRot.y+wt.rotation.z*e->lastRot.z+wt.rotation.w*e->lastRot.w);
    const bool movedR=qd<1.f-1e-7f;
    if(movedP||movedR){
      if(e->type==BodyType::Kinematic){ Vec3 p; Quat q; pw_.pose(e->h,p,q); e->kinMoving=true; e->kinFrom=p; e->kinTo=wt.position; e->kinQFrom=q; e->kinQTo=wt.rotation; }
      else pw_.setPose(e->h,wt.position,wt.rotation);                    // static: re-place; dynamic: teleport (velocity kept)
      e->lastPos=wt.position; e->lastRot=wt.rotation; e->written=false; } }
  std::vector<ObjectId> gone; for(auto& kv:entries_) if(kv.second.epoch!=epoch_) gone.push_back(kv.first);
  for(ObjectId id:gone) destroyEntry(id);
  std::vector<ObjectId> gc; for(auto& kv:chars_) if(!world_.contains(kv.first)) gc.push_back(kv.first); for(ObjectId id:gc) chars_.erase(id);
  for(auto it=handlers_.begin();it!=handlers_.end();) it=world_.contains(it->first)?std::next(it):handlers_.erase(it);
  ensureHinges(); }
void ScenePhysics::syncNow(){ if(!running_) return; rescan(); knownRev_=world_.revision(); }

// ================================================================================================ stepping
void ScenePhysics::runStep(int k,int n){
  const float dt=pw_.settings.fixedDt;
  for(auto& p:preSteps_) if(p.second) p.second(dt);
  const float t=n>0?(float)(k+1)/(float)n:1.f;
  for(auto& kv:entries_){ Entry& e=kv.second; if(!e.kinMoving) continue;
    pw_.moveKinematic(e.h,e.kinFrom+(e.kinTo-e.kinFrom)*t,qslerp(e.kinQFrom,e.kinQTo,t)); if(k+1>=n) e.kinMoving=false; }
  pw_.step(); steps_++; }
void ScenePhysics::writeBack(float alpha){
  for(auto& kv:entries_){ Entry& e=kv.second; if(e.type!=BodyType::Dynamic) continue;
    bool sl=pw_.isSleeping(e.h); if(sl&&e.wasSleeping&&e.written) continue; e.wasSleeping=sl;
    Vec3 p; Quat q; if(!pw_.interpolatedPose(e.h,alpha,p,q)) continue;
    world_.setWorldTransform(kv.first,Transform{p,q,e.scale}); e.lastPos=p; e.lastRot=q; e.written=true; }
  for(auto& kv:chars_){ Vec3 p; Quat q; if(!pw_.interpolatedPose(kv.second.cc->body(),alpha,p,q)) continue; Transform wt=world_.worldTransform(kv.first); wt.position=p; world_.setWorldTransform(kv.first,wt); } }
void ScenePhysics::flushDeferred(){
  bool again=true; int guard=0;
  while(again&&guard++<8){ again=false;
    if(!deferred_.empty()){ auto d=std::move(deferred_); deferred_.clear(); for(auto& f:d) f(); again=true; }
    if(!pendingDestroy_.empty()){ auto pd=std::move(pendingDestroy_); pendingDestroy_.clear(); for(ObjectId id:pd) if(world_.contains(id)) world_.destroy(id); again=true; }
    if(world_.revision()!=knownRev_){ rescan(); knownRev_=world_.revision(); } } }
void ScenePhysics::update(float frameDt){
  if(!running_) return; if(!(frameDt>=0)||!std::isfinite(frameDt)) frameDt=0; frameDt=std::min(frameDt,1.f);
  if(world_.revision()!=knownRev_){ rescan(); knownRev_=world_.revision(); }
  const float dt=pw_.settings.fixedDt; acc_+=frameDt; int n=(int)((acc_+1e-6f*dt)/dt); n=std::min(n,pw_.settings.maxStepsPerFrame);
  for(int k=0;k<n;k++) runStep(k,n);
  acc_-=n*dt; if(acc_<0) acc_=0; if(acc_>=dt) acc_=std::fmod(acc_,dt);                       // backlog beyond maxSteps is dropped (no spiral of death)
  writeBack(acc_/dt); knownRev_=world_.revision(); flushDeferred(); knownRev_=world_.revision(); }
void ScenePhysics::stepOnce(){
  if(!running_) return; if(world_.revision()!=knownRev_){ rescan(); knownRev_=world_.revision(); }
  runStep(0,1); writeBack(1.f); knownRev_=world_.revision(); flushDeferred(); knownRev_=world_.revision(); }

void ScenePhysics::dispatch(const PhysicsEvent& e){
  ObjectId a=(ObjectId)e.userDataA,b=(ObjectId)e.userDataB; const bool trig=e.type>=EventType::TriggerEnter;
  if(!a||!b) return;                                                                          // internal helper bodies (hinge frames) have no object
  std::string line=std::string(toString(e.type))+" "+nameOf(a)+(trig?" <- ":" <-> ")+nameOf(b); log_.push_back(line); if(log_.size()>64) log_.erase(log_.begin(),log_.begin()+(log_.size()-64));
  if(onEvent) onEvent(e,a,b);
  auto call=[&](ObjectId self,ObjectId other,Vec3 n){ auto it=handlers_.find(self); if(it==handlers_.end()) return; Handler h=it->second; ObjectEvent oe; oe.type=e.type; oe.self=self; oe.other=other; oe.point=e.point; oe.normal=n; oe.impulse=e.impulse; if(h) h(oe); };
  call(a,b,trig?Vec3{}:e.normal); call(b,a,trig?Vec3{}:e.normal*-1.f); }
void ScenePhysics::setHandler(ObjectId id,Handler h){ if(h) handlers_[id]=std::move(h); else handlers_.erase(id); }
void ScenePhysics::requestDestroy(ObjectId id){ pendingDestroy_.push_back(id); }
void ScenePhysics::defer(std::function<void()> fn){ deferred_.push_back(std::move(fn)); }
int ScenePhysics::addPreStep(std::function<void(float)> fn){ int id=nextPre_++; preSteps_.push_back({id,std::move(fn)}); return id; }
void ScenePhysics::removePreStep(int id){ for(auto& p:preSteps_) if(p.first==id) p.second=nullptr; }   // keeps iteration valid when called from a callback

// ================================================================================================ Rigidbody API
BodyHandle ScenePhysics::bodyOf(ObjectId id)const{ const Entry* e=entry(id); if(e) return e->h; auto c=chars_.find(id); return c==chars_.end()?BodyHandle{}:c->second.cc->body(); }
bool ScenePhysics::addForce(ObjectId id,Vec3 f,ForceMode m){ return pw_.addForce(bodyOf(id),f,m); }
bool ScenePhysics::addTorque(ObjectId id,Vec3 t,ForceMode m){ return pw_.addTorque(bodyOf(id),t,m); }
bool ScenePhysics::addForceAtPoint(ObjectId id,Vec3 f,Vec3 p,ForceMode m){ return pw_.addForceAtPoint(bodyOf(id),f,p,m); }
bool ScenePhysics::setLinearVelocity(ObjectId id,Vec3 v){ return pw_.setLinearVelocity(bodyOf(id),v); }
bool ScenePhysics::setAngularVelocity(ObjectId id,Vec3 w){ return pw_.setAngularVelocity(bodyOf(id),w); }
bool ScenePhysics::linearVelocity(ObjectId id,Vec3& v)const{ return pw_.linearVelocity(bodyOf(id),v); }
bool ScenePhysics::angularVelocity(ObjectId id,Vec3& w)const{ return pw_.angularVelocity(bodyOf(id),w); }
bool ScenePhysics::setMass(ObjectId id,float m){ Entry* e=entry(id); Object* o=world_.find(id); if(!e||!o||!o->rigidbody||!(m>0)||!std::isfinite(m)) return false;
  if(!pw_.setMass(e->h,m)) return false; o->rigidbody->mass=m; e->rb.mass=m; world_.touch(); knownRev_=world_.revision(); return true; }
bool ScenePhysics::wakeUp(ObjectId id){ BodyHandle h=bodyOf(id); if(!pw_.valid(h)) return false; pw_.wakeUp(h); return true; }
bool ScenePhysics::isSleeping(ObjectId id)const{ return pw_.isSleeping(bodyOf(id)); }
bool ScenePhysics::teleport(ObjectId id,Vec3 pos,Quat rot){ Entry* e=entry(id); if(!e||!finite3(pos)) return false; Transform wt=world_.worldTransform(id); wt.position=pos; wt.rotation=rot.normalized();
  if(!world_.setWorldTransform(id,wt)) return false; pw_.setPose(e->h,pos,wt.rotation); e->lastPos=pos; e->lastRot=wt.rotation; e->kinMoving=false; e->written=false; knownRev_=world_.revision(); return true; }
bool ScenePhysics::setKinematicTarget(ObjectId id,Vec3 pos,Quat rot){ Entry* e=entry(id); if(!e||e->type!=BodyType::Kinematic||!finite3(pos)) return false;
  rot=rot.normalized(); e->kinMoving=false; if(!pw_.moveKinematic(e->h,pos,rot)) return false;
  Transform wt=world_.worldTransform(id); wt.position=pos; wt.rotation=rot; world_.setWorldTransform(id,wt); e->lastPos=pos; e->lastRot=rot; knownRev_=world_.revision(); return true; }

// ================================================================================================ queries
bool ScenePhysics::raycast(const Ray& r,float maxDist,SceneRayHit& out,uint32_t mask,ObjectId ignore,bool triggers)const{
  RayHit h; if(!pw_.raycast(r,maxDist,h,mask,bodyOf(ignore),triggers)) return false; out.object=(ObjectId)h.userData; out.point=h.point; out.normal=h.normal; out.distance=h.distance; return true; }
void ScenePhysics::overlapSphere(Vec3 c,float r,std::vector<ObjectId>& out,uint32_t mask,bool triggers)const{
  out.clear(); ShapeDesc s; s.type=ShapeType::Sphere; s.radius=r; std::vector<BodyHandle> hs; pw_.overlap(s,Pose{c,Quat{}},hs,mask,{},triggers); for(BodyHandle h:hs) out.push_back((ObjectId)pw_.userData(h)); }
void ScenePhysics::overlapBox(Vec3 c,Vec3 he,Quat q,std::vector<ObjectId>& out,uint32_t mask,bool triggers)const{
  out.clear(); ShapeDesc s; s.type=ShapeType::Box; s.halfExtents=he; std::vector<BodyHandle> hs; pw_.overlap(s,Pose{c,q},hs,mask,{},triggers); for(BodyHandle h:hs) out.push_back((ObjectId)pw_.userData(h)); }

// ================================================================================================ joints
void ScenePhysics::ensureHinges(){
  for(HingeSpec& j:hinges_){ if(!j.alive) continue;
    const bool bOk=pw_.valid(bodyOf(j.b)); const bool aOk=j.a==0||pw_.valid(bodyOf(j.a));
    if(!bOk||!aOk){ if(j.frame.valid()){ pw_.destroy(j.frame); j.frame=BodyHandle{}; } j.jh=JointHandle{}; if(!world_.contains(j.b)||(j.a&&!world_.contains(j.a))) j.alive=false; continue; }
    HingeDesc d; d.b=bodyOf(j.b); d.limit=j.limit; d.lowerRad=j.lo; d.upperRad=j.hi; d.frictionTorque=j.fric;
    Vec3 anchor=j.anchorA,axis=j.axisA;
    if(j.a){ Vec3 p; Quat q; pw_.pose(bodyOf(j.a),p,q); anchor=p+q.rotate(j.anchorA); axis=q.rotate(j.axisA); d.a=bodyOf(j.a); }
    else { if(!pw_.valid(j.frame)){ BodyDesc fd; fd.type=BodyType::Static; fd.position=anchor; fd.shape.type=ShapeType::Sphere; fd.shape.radius=.01f; fd.isTrigger=true; fd.layer=31; j.frame=pw_.create(fd); } d.a=j.frame; }
    if(pw_.jointValid(j.jh)) continue;                                   // still connected
    d.anchor=anchor; d.axis=axis; std::string err; j.jh=pw_.createHinge(d,&err); if(!j.jh.valid()){ issue("hinge: "+err); j.alive=false; } } }
int ScenePhysics::createHinge(ObjectId a,ObjectId b,Vec3 anchor,Vec3 axis,bool limit,float lo,float hi,float fric,std::string* err){
  auto fail=[&](const char* m){ if(err)*err=m; return 0; };
  if(!running_) return fail("simulation is not running"); if(!pw_.valid(bodyOf(b))||(a&&!pw_.valid(bodyOf(a)))) return fail("both objects need a body (Collider)");
  if(!finite3(anchor)||!finite3(axis)||lengthSq(axis)<1e-12f) return fail("invalid anchor/axis"); axis=normalize(axis);
  HingeSpec j; j.id=nextHinge_++; j.a=a; j.b=b; j.limit=limit; j.lo=lo; j.hi=hi; j.fric=fric;
  if(a){ Vec3 p; Quat q; pw_.pose(bodyOf(a),p,q); j.anchorA=q.conjugate().rotate(anchor-p); j.axisA=q.conjugate().rotate(axis); } else { j.anchorA=anchor; j.axisA=axis; }
  hinges_.push_back(j); ensureHinges(); for(auto& h:hinges_) if(h.id==j.id){ if(!h.alive||!h.jh.valid()) return fail("hinge rejected (see issues())"); } return j.id; }
bool ScenePhysics::destroyHinge(int id){ for(auto& j:hinges_) if(j.id==id&&j.alive){ pw_.destroyJoint(j.jh); if(j.frame.valid()) pw_.destroy(j.frame); j.alive=false; return true; } return false; }
float ScenePhysics::hingeAngle(int id)const{ for(auto& j:hinges_) if(j.id==id&&j.alive) return pw_.hingeAngle(j.jh); return 0.f; }

// ================================================================================================ character controller
CharacterController* ScenePhysics::addCharacter(ObjectId id,const CharacterDesc& d,std::string* err){
  auto fail=[&](const char* m)->CharacterController*{ if(err)*err=m; return nullptr; };
  if(!running_) return fail("simulation is not running"); const Object* o=world_.find(id); if(!o) return fail("unknown object");
  if(o->collider||o->rigidbody) return fail("character objects must not have a Collider / Rigidbody"); if(chars_.count(id)) return fail("object already has a character controller");
  CharacterDesc cd=d; cd.userData=id; world_.refreshTransforms(); cd.position=world_.worldTransform(id).position;
  auto cc=std::make_unique<CharacterController>(pw_,cd,err); if(!cc->valid()) return nullptr;
  CharacterController* raw=cc.get(); CharEntry ce; ce.cc=std::move(cc); ce.height=d.height; chars_[id]=std::move(ce); return raw; }
CharacterController* ScenePhysics::character(ObjectId id){ auto it=chars_.find(id); return it==chars_.end()?nullptr:it->second.cc.get(); }
bool ScenePhysics::removeCharacter(ObjectId id){ return chars_.erase(id)>0; }

// ================================================================================================ debug drawing
void ScenePhysics::debugDraw(DebugDraw& dd,const DebugOptions& o)const{
  auto draw=[&](BodyHandle h){ ShapeDesc s; Pose p; if(!pw_.shapeOf(h,s,p)) return; BodyType t=pw_.type(h); bool sl=pw_.isSleeping(h);
    Vec3 col=t==BodyType::Static?Vec3{.3f,.9f,.35f}:(t==BodyType::Kinematic?Vec3{1.f,.85f,.25f}:Vec3{.3f,.7f,1.f}); float a=(sl&&o.sleepingDim)?.45f:1.f;
    drawShape(dd,s,p,col,a,1.5f,o.maxMeshTriangles); };
  for(auto& kv:entries_){ const Entry& e=kv.second; ShapeDesc s; Pose p; if(!pw_.shapeOf(e.h,s,p)) continue;
    Vec3 col=e.col.isTrigger?Vec3{1.f,.45f,.95f}:(e.type==BodyType::Static?Vec3{.3f,.9f,.35f}:(e.type==BodyType::Kinematic?Vec3{1.f,.85f,.25f}:Vec3{.3f,.7f,1.f}));
    float a=(pw_.isSleeping(e.h)&&o.sleepingDim&&e.type==BodyType::Dynamic)?.45f:1.f; drawShape(dd,s,p,col,a,1.5f,o.maxMeshTriangles); }
  for(auto& kv:chars_) draw(kv.second.cc->body());
  if(o.contacts) pw_.forEachContact([&](Vec3 pa,Vec3 pb,Vec3 n,float sep){ if(sep>pw_.settings.contactMargin) return; Vec3 p=(pa+pb)*.5f; const float s=.05f;
    dd.line(p-Vec3{s,0,0},p+Vec3{s,0,0},Vec3{1,.2f,.2f},1.f,1.5f); dd.line(p-Vec3{0,s,0},p+Vec3{0,s,0},Vec3{1,.2f,.2f},1.f,1.5f); dd.line(p-Vec3{0,0,s},p+Vec3{0,0,s},Vec3{1,.2f,.2f},1.f,1.5f);
    dd.line(p,p+n*.25f,Vec3{1,.9f,.2f},1.f,1.5f); }); }
}
