// Velocity / position solvers, continuous collision detection, hinge joints and sleeping (part of PhysicsWorld).
#include "PhysicsWorld.h"
#include <algorithm>
#include <numeric>
namespace nx::phys {
namespace {
inline Mat3 skew(Vec3 r){ Mat3 o=Mat3::zero(); o.m[0][1]=-r.z; o.m[0][2]=r.y; o.m[1][0]=r.z; o.m[1][2]=-r.x; o.m[2][0]=-r.y; o.m[2][1]=r.x; return o; }
inline float effMass(float imA,float imB,const Mat3& iA,const Mat3& iB,Vec3 rA,Vec3 rB,Vec3 d){
  Vec3 a=cross(rA,d),b=cross(rB,d); float k=imA+imB+dot(a,iA*a)+dot(b,iB*b); return k>1e-12f?1.f/k:0.f; }
}

// ================================================================================================ velocity integration
void PhysicsWorld::integrateVelocities(float dt){
  for(Body& b:bodies_){ if(!b.alive||b.type!=BodyType::Dynamic||b.sleeping) continue;
    Vec3 acc=b.useGravity?settings.gravity*b.gravityScale:Vec3{}; b.linVel+= (acc+b.force*b.invMass)*dt;
    if(b.quadDrag>0){ float sp=length(b.linVel); if(sp>1e-9f){ float ns=std::max(0.f,sp-b.quadDrag*sp*sp*b.invMass*dt); b.linVel=b.linVel*(ns/sp); } }
    b.angVel+=b.invInertiaWorld*b.torque*dt;
    b.linVel=b.linVel*(1.f/(1.f+dt*b.linDamp)); b.angVel=b.angVel*(1.f/(1.f+dt*b.angDamp));
    float sp=length(b.linVel); if(sp>settings.maxLinearSpeed) b.linVel=b.linVel*(settings.maxLinearSpeed/sp);
    float sa=length(b.angVel); if(sa>settings.maxAngularSpeed) b.angVel=b.angVel*(settings.maxAngularSpeed/sa);
    if(!finite3(b.linVel)) b.linVel={}; if(!finite3(b.angVel)) b.angVel={}; } }

// ================================================================================================ contact solver
namespace {
}
void PhysicsWorld::prepareContacts(float dt){
  sb_.resize(bodies_.size());
  for(size_t i=0;i<bodies_.size();i++){ const Body& b=bodies_[i]; SB& s=sb_[i];
    if(!b.alive||b.type==BodyType::Static){ s=SB(); continue; }
    s.v=b.linVel; s.w=b.angVel; s.im=b.invMass; s.ii=b.invInertiaWorld; }
  auto makeRow=[&](Row& r,Vec3 d,Vec3 rA,Vec3 rB,const SB& A,const SB& B){ r.d=d; r.rnA=cross(rA,d); r.rnB=cross(rB,d); r.wA=A.ii*r.rnA; r.wB=B.ii*r.rnB;
    float k=A.im+B.im+dot(r.rnA,r.wA)+dot(r.rnB,r.wB); r.mass=k>1e-12f?1.f/k:0.f; };
  auto apply=[&](SB& A,SB& B,const Row& r,float l){ A.v-=r.d*(A.im*l); A.w-=r.wA*l; B.v+=r.d*(B.im*l); B.w+=r.wB*l; };
  for(uint32_t k:active_){ Pair& p=pairs_[k]; SB& A=sb_[p.a]; SB& B=sb_[p.b]; const Body& ba=bodies_[p.a]; const Body& bb=bodies_[p.b];
    const float e=std::max(ba.mat.restitution,bb.mat.restitution);
    for(int i=0;i<p.m.n;i++){ Contact& c=p.m.c[i]; Vec3 x=(c.pA+c.pB)*.5f; Vec3 rA=x-ba.pos,rB=x-bb.pos; Vec3 n=c.normal; Vec3 t1=perpendicular(n),t2=cross(n,t1);
      makeRow(c.n,n,rA,rB,A,B); makeRow(c.t1,t1,rA,rB,A,B); makeRow(c.t2,t2,rA,rB,A,B);
      float vn=dot(B.v-A.v,n)+dot(B.w,c.n.rnB)-dot(A.w,c.n.rnA);
      if(c.separation>0){ c.vTarget=(vn<-settings.restitutionThreshold&&-vn*dt>c.separation)?-e*vn:-c.separation/dt; }
      else c.vTarget=vn<-settings.restitutionThreshold?-e*vn:0.f;
      apply(A,B,c.n,c.nImp); apply(A,B,c.t1,c.t1Imp); apply(A,B,c.t2,c.t2Imp); } } }                  // warm start

void PhysicsWorld::solveVelocity(float dt){
  auto rel=[](const SB& A,const SB& B,const Row& r){ return dot(B.v-A.v,r.d)+dot(B.w,r.rnB)-dot(A.w,r.rnA); };
  auto apply=[](SB& A,SB& B,const Row& r,float l){ A.v-=r.d*(A.im*l); A.w-=r.wA*l; B.v+=r.d*(B.im*l); B.w+=r.wB*l; };
  for(int it=0;it<settings.velocityIterations;it++){
    for(uint32_t k:active_){ Pair& p=pairs_[k]; SB& A=sb_[p.a]; SB& B=sb_[p.b]; float mu=std::sqrt(bodies_[p.a].mat.friction*bodies_[p.b].mat.friction);
      for(int i=0;i<p.m.n;i++){ Contact& c=p.m.c[i]; float lim=mu*c.nImp;
        float l1=-rel(A,B,c.t1)*c.t1.mass; float n1=clampf(c.t1Imp+l1,-lim,lim); l1=n1-c.t1Imp; c.t1Imp=n1; apply(A,B,c.t1,l1);
        float l2=-rel(A,B,c.t2)*c.t2.mass; float n2=clampf(c.t2Imp+l2,-lim,lim); l2=n2-c.t2Imp; c.t2Imp=n2; apply(A,B,c.t2,l2); }
      for(int i=0;i<p.m.n;i++){ Contact& c=p.m.c[i]; float vn=rel(A,B,c.n); float l=-c.n.mass*(vn-c.vTarget); float nn=std::max(c.nImp+l,0.f); l=nn-c.nImp; c.nImp=nn; apply(A,B,c.n,l); } }
    solveJoints(dt,false); }
  for(size_t i=0;i<bodies_.size();i++){ Body& b=bodies_[i]; if(!b.alive||b.type!=BodyType::Dynamic||b.sleeping) continue; b.linVel=sb_[i].v; b.angVel=sb_[i].w; } }

// ================================================================================================ position integration + CCD
void PhysicsWorld::integratePositions(float dt){
  ccdList_.clear();
  for(uint32_t i=0;i<bodies_.size();i++){ Body& b=bodies_[i]; if(!b.alive||b.type==BodyType::Static||b.sleeping) continue;
    if(b.freezeP) { if(b.freezeP&FreezeX) b.linVel.x=0; if(b.freezeP&FreezeY) b.linVel.y=0; if(b.freezeP&FreezeZ) b.linVel.z=0; }
    if(b.freezeR) { if(b.freezeR&FreezeX) b.angVel.x=0; if(b.freezeR&FreezeY) b.angVel.y=0; if(b.freezeR&FreezeZ) b.angVel.z=0; }
    if(b.type!=BodyType::Dynamic||b.trigger) continue;
    float dl=length(b.linVel)*dt; if(dl<1e-6f) continue;
    if(b.ccd||(settings.autoContinuous&&dl>.5f*shapeMinExtent(b.shape))) ccdList_.push_back(i); }
  ccdToi_.assign(ccdList_.size(),1.f);
  for(size_t n=0;n<ccdList_.size();n++){ uint32_t i=ccdList_[n]; const Body& b=bodies_[i]; Vec3 disp=b.linVel*dt; ShapeRef mover{&b.shape,b.shapePose()};
    AABB t=tightAABB(b); AABB sw=aabbFatten(aabbUnion(t,{t.min+disp,t.max+disp}),settings.ccdSkin+.001f); float best=1.f;
    auto visit=[&](int32_t,uint32_t j){ if(j==i) return; const Body& o=bodies_[j]; if(!o.alive||o.trigger||!relevant(b,o)) return;
      Vec3 rel=o.type==BodyType::Static?disp:disp-o.linVel*dt; if(lengthSq(rel)<1e-12f) return; SweepHit h;
      if(sweepShape(mover,rel,ShapeRef{&o.shape,o.shapePose()},settings.ccdSkin,h)&&h.toi<best) best=h.toi; };
    staticTree_.query(sw,visit); dynTree_.query(sw,visit); ccdToi_[n]=best; stats_.ccdSweeps++; }
  size_t cn=0;
  for(uint32_t i=0;i<bodies_.size();i++){ Body& b=bodies_[i]; if(!b.alive||b.type==BodyType::Static||b.sleeping) continue;
    float f=1.f; if(cn<ccdList_.size()&&ccdList_[cn]==i){ f=ccdToi_[cn]; cn++; }
    if(b.type==BodyType::Kinematic&&b.hasTarget){ b.pos=b.tgtPos; b.rot=b.tgtRot; b.hasTarget=false; }
    else { b.pos+=b.linVel*(dt*f); b.rot=integrateQuat(b.rot,b.angVel,dt); }
    if(!finite3(b.pos)||!std::isfinite(b.rot.x+b.rot.y+b.rot.z+b.rot.w)){ b.pos=b.prevPos; b.rot=b.prevRot; b.linVel={}; b.angVel={}; }
    updateInertia(b); } }

// NGS (non-linear Gauss-Seidel) position correction: pushes penetrating contacts apart without adding velocity.
void PhysicsWorld::solvePositions(){
  const float slop=settings.linearSlop,beta=settings.baumgarte,maxC=settings.maxCorrection;
  for(int it=0;it<settings.positionIterations;it++){ bool worst=true;
    for(uint32_t k:active_){ Pair& p=pairs_[k]; Body& A=bodies_[p.a]; Body& B=bodies_[p.b]; if(A.invMass+B.invMass==0) continue;
      for(int i=0;i<p.m.n;i++){ Contact& c=p.m.c[i]; Vec3 pa=A.pos+A.rot.rotate(c.lA),pb=B.pos+B.rot.rotate(c.lB); Vec3 n=A.rot.rotate(c.nLocalA);
        float s=dot(pb-pa,n); if(s>-slop) continue; worst=false; float C=clampf(beta*(s+slop),-maxC,0.f);
        Vec3 rA=pa-A.pos,rB=pb-B.pos; float m=effMass(A.invMass,B.invMass,A.invInertiaWorld,B.invInertiaWorld,rA,rB,n); Vec3 P=n*(-C*m);
        A.pos-=P*A.invMass; B.pos+=P*B.invMass;
        if(A.invMass>0){ A.rot=integrateQuat(A.rot,A.invInertiaWorld*(cross(rA,P)*-1.f),1.f); updateInertia(A); }
        if(B.invMass>0){ B.rot=integrateQuat(B.rot,B.invInertiaWorld*cross(rB,P),1.f); updateInertia(B); } } }
    if(worst) break; } }

// ================================================================================================ joints (hinge)
JointHandle PhysicsWorld::createHinge(const HingeDesc& d,std::string* err){
  auto fail=[&](const char* m){ if(err) *err=m; return JointHandle{}; };
  const Body* A=get(d.a); const Body* B=get(d.b); if(!A||!B) return fail("hinge needs two valid bodies"); if(d.a==d.b) return fail("hinge needs two different bodies");
  if(A->type!=BodyType::Dynamic&&B->type!=BodyType::Dynamic) return fail("hinge needs at least one dynamic body");
  if(!finite3(d.anchor)||!finite3(d.axis)||lengthSq(d.axis)<1e-10f) return fail("invalid anchor / axis");
  if(d.limit&&!(d.lowerRad<=d.upperRad)) return fail("lower limit must be <= upper limit");
  uint32_t i; if(!freeJoints_.empty()){ i=freeJoints_.back(); freeJoints_.pop_back(); } else { i=(uint32_t)joints_.size(); joints_.emplace_back(); }
  Joint& j=joints_[i]; uint32_t gen=j.gen; j=Joint(); j.gen=gen; j.alive=true; j.a=d.a.index; j.b=d.b.index;
  Vec3 ax=normalize(d.axis); Vec3 ref=perpendicular(ax); Quat qa=A->rot.conjugate(),qb=B->rot.conjugate();
  j.lA=qa.rotate(d.anchor-A->pos); j.lB=qb.rotate(d.anchor-B->pos); j.axA=qa.rotate(ax); j.axB=qb.rotate(ax); j.refA=qa.rotate(ref); j.refB=qb.rotate(ref);
  j.limit=d.limit; j.lo=d.lowerRad; j.hi=d.upperRad; j.fric=std::max(0.f,d.frictionTorque); j.collide=d.collideConnected;
  for(size_t k=pairs_.size();k-->0;) if(pairs_[k].a==std::min(j.a,j.b)&&pairs_[k].b==std::max(j.a,j.b)) removePair((uint32_t)k,true);
  wakeUp(d.a); wakeUp(d.b); return {i,j.gen}; }
bool PhysicsWorld::destroyJoint(JointHandle h){ if(h.index>=joints_.size()||!joints_[h.index].alive||joints_[h.index].gen!=h.gen) return false; joints_[h.index].alive=false; joints_[h.index].gen++; freeJoints_.push_back(h.index); return true; }
float PhysicsWorld::hingeAngle(JointHandle h)const{
  if(h.index>=joints_.size()||!joints_[h.index].alive||joints_[h.index].gen!=h.gen) return 0; const Joint& j=joints_[h.index]; const Body& A=bodies_[j.a]; const Body& B=bodies_[j.b];
  Vec3 ra=A.rot.rotate(j.refA),rb=B.rot.rotate(j.refB),ax=A.rot.rotate(j.axA); return std::atan2(dot(cross(ra,rb),ax),dot(ra,rb)); }
bool PhysicsWorld::setHingeLimits(JointHandle h,bool en,float lo,float hi){
  if(h.index>=joints_.size()||!joints_[h.index].alive||joints_[h.index].gen!=h.gen||(en&&!(lo<=hi))) return false; Joint& j=joints_[h.index]; j.limit=en; j.lo=lo; j.hi=hi; j.impLimLo=j.impLimHi=0; return true; }

void PhysicsWorld::prepareJoints(float dt){
  for(Joint& j:joints_){ if(!j.alive) continue; Body& A=bodies_[j.a]; Body& B=bodies_[j.b]; SB& sa=sb_[j.a]; SB& sbb=sb_[j.b];
    if(A.sleeping&&!B.sleeping&&isActive(B)) wakeIsland(j.a); if(B.sleeping&&!A.sleeping&&isActive(A)) wakeIsland(j.b);
    if(A.sleeping&&B.sleeping) continue;
    j.rA=A.rot.rotate(j.lA); j.rB=B.rot.rotate(j.lB);
    Mat3 ska=skew(j.rA),skb=skew(j.rB); Mat3 K=Mat3()*(sa.im+sbb.im); K=K+(ska*sa.ii*ska)*-1.f+(skb*sbb.ii*skb)*-1.f; bool ok; j.kInv=K.inverse(&ok); if(!ok) j.kInv=Mat3::zero();
    j.axW=A.rot.rotate(j.axA); j.p1=perpendicular(j.axW); j.p2=cross(j.axW,j.p1);
    Mat3 iab=sa.ii+sbb.ii; j.angMass=1.f/std::max(1e-12f,dot(j.p1,iab*j.p1)); float am=dot(j.axW,iab*j.axW); j.limMass=am>1e-12f?1.f/am:0.f;
    Vec3 ra=A.rot.rotate(j.refA),rb=B.rot.rotate(j.refB); j.angle=std::atan2(dot(cross(ra,rb),j.axW),dot(ra,rb));
    // warm start
    Vec3 P{j.impLin[0],j.impLin[1],j.impLin[2]}; sa.v-=P*sa.im; sa.w-=sa.ii*cross(j.rA,P); sbb.v+=P*sbb.im; sbb.w+=sbb.ii*cross(j.rB,P);
    Vec3 L=j.p1*j.impAng[0]+j.p2*j.impAng[1]+j.axW*(j.impLimLo-j.impLimHi+j.impFric); sa.w-=sa.ii*L; sbb.w+=sbb.ii*L; } (void)dt; }

void PhysicsWorld::solveJoints(float dt,bool){
  const float beta=settings.baumgarte;
  for(Joint& j:joints_){ if(!j.alive) continue; Body& A=bodies_[j.a]; Body& B=bodies_[j.b]; SB& sa=sb_[j.a]; SB& sbb=sb_[j.b]; if(A.sleeping&&B.sleeping) continue;
    // 1) angular alignment of the two axes
    Vec3 aB=B.rot.rotate(j.axB); Vec3 e=cross(j.axW,aB); Mat3 iab=sa.ii+sbb.ii; (void)iab;
    Vec3 pv[2]={j.p1,j.p2};
    for(int r=0;r<2;r++){ float cdot=dot(sbb.w-sa.w,pv[r]); float l=-j.angMass*(cdot+beta/dt*dot(e,pv[r])); j.impAng[r]+=l; Vec3 L=pv[r]*l; sa.w-=sa.ii*L; sbb.w+=sbb.ii*L; }
    // 2) limits (inequality)
    if(j.limit&&j.limMass>0){
      { float C=j.angle-j.lo; float bias=C>0?C/dt:beta/dt*C; float cdot=dot(sbb.w-sa.w,j.axW); float l=-j.limMass*(cdot+bias); float nn=std::max(j.impLimLo+l,0.f); l=nn-j.impLimLo; j.impLimLo=nn; Vec3 L=j.axW*l; sa.w-=sa.ii*L; sbb.w+=sbb.ii*L; }
      { float C=j.hi-j.angle; float bias=C>0?C/dt:beta/dt*C; float cdot=-dot(sbb.w-sa.w,j.axW); float l=-j.limMass*(cdot+bias); float nn=std::max(j.impLimHi+l,0.f); l=nn-j.impLimHi; j.impLimHi=nn; Vec3 L=j.axW*-l; sa.w-=sa.ii*L; sbb.w+=sbb.ii*L; } }
    // 3) friction about the axis
    if(j.fric>0&&j.limMass>0){ float cdot=dot(sbb.w-sa.w,j.axW); float l=-j.limMass*cdot; float mx=j.fric*dt; float nn=clampf(j.impFric+l,-mx,mx); l=nn-j.impFric; j.impFric=nn; Vec3 L=j.axW*l; sa.w-=sa.ii*L; sbb.w+=sbb.ii*L; }
    // 4) point-to-point (3 rows)
    Vec3 pa=A.pos+j.rA,pb=B.pos+j.rB; Vec3 dv=sbb.v+cross(sbb.w,j.rB)-sa.v-cross(sa.w,j.rA); Vec3 P=j.kInv*(-(dv+(pb-pa)*(beta/dt)));
    j.impLin[0]+=P.x; j.impLin[1]+=P.y; j.impLin[2]+=P.z; sa.v-=P*sa.im; sa.w-=sa.ii*cross(j.rA,P); sbb.v+=P*sbb.im; sbb.w+=sbb.ii*cross(j.rB,P); } }

// ================================================================================================ sleeping
void PhysicsWorld::updateSleeping(float dt){
  if(!settings.sleeping){ for(Body& b:bodies_) if(b.alive) b.sleepTimer=0; return; }
  const size_t n=bodies_.size(); uf_.resize(n); std::iota(uf_.begin(),uf_.end(),0u); islandMin_.assign(n,1e30f); islandSleepOk_.assign(n,1);
  auto find=[&](uint32_t x){ while(uf_[x]!=x){ uf_[x]=uf_[uf_[x]]; x=uf_[x]; } return x; };
  auto unite=[&](uint32_t a,uint32_t b){ a=find(a); b=find(b); if(a!=b) uf_[a]=b; };
  auto keepAwakeIfMoving=[&](Body& dyn,const Body& other){ if(other.type==BodyType::Kinematic&&(lengthSq(other.linVel)>1e-8f||lengthSq(other.angVel)>1e-8f)) dyn.sleepTimer=0; };
  for(uint32_t k:active_){ const Pair& p=pairs_[k]; Body& a=bodies_[p.a]; Body& b=bodies_[p.b];
    if(a.type==BodyType::Dynamic&&b.type==BodyType::Dynamic) unite(p.a,p.b); else if(a.type==BodyType::Dynamic) keepAwakeIfMoving(a,b); else if(b.type==BodyType::Dynamic) keepAwakeIfMoving(b,a); }
  for(const Joint& j:joints_){ if(!j.alive) continue; Body& a=bodies_[j.a]; Body& b=bodies_[j.b];
    if(a.type==BodyType::Dynamic&&b.type==BodyType::Dynamic) unite(j.a,j.b); else if(a.type==BodyType::Dynamic) keepAwakeIfMoving(a,b); else if(b.type==BodyType::Dynamic) keepAwakeIfMoving(b,a); }
  const float sl2=settings.sleepLinear*settings.sleepLinear,sa2=settings.sleepAngular*settings.sleepAngular;
  for(uint32_t i=0;i<n;i++){ Body& b=bodies_[i]; if(!b.alive||b.type!=BodyType::Dynamic||b.sleeping) continue;
    if(!b.allowSleep||lengthSq(b.linVel)>sl2||lengthSq(b.angVel)>sa2) b.sleepTimer=0; else b.sleepTimer+=dt;
    uint32_t r=find(i); islandMin_[r]=std::min(islandMin_[r],b.sleepTimer); }
  std::unordered_map<uint32_t,uint32_t> ids;
  for(uint32_t i=0;i<n;i++){ Body& b=bodies_[i]; if(!b.alive||b.type!=BodyType::Dynamic||b.sleeping) continue; uint32_t r=find(i); if(islandMin_[r]<settings.sleepTime) continue;
    auto it=ids.find(r); uint32_t id; if(it==ids.end()){ id=nextIsland_++; ids[r]=id; sleepIslands_[id]={}; } else id=it->second;
    b.sleeping=true; b.island=id; b.linVel={}; b.angVel={}; sleepIslands_[id].push_back(i); } }
}
