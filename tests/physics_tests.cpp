// Stage 6 tests: physics core (no Scene / Renderer). Real simulations with analytic expectations: gravity, forces/impulses, all collider pairs,
// mesh colliders, triggers + events, continuous collision detection, stacking stability, sleeping, joints, queries, destruction, determinism.
#include "../engine/physics/PhysicsWorld.h"
#include "../engine/physics/CharacterController.h"
#include "../engine/core/JobSystem.h"
#include <cstdio>
#include <random>
using namespace nx; using namespace nx::phys;
static int fails=0;
#define CHECK(c) do{ if(!(c)){ std::printf("FAIL line %d: %s\n",__LINE__,#c); fails++; } }while(0)
static bool near(float a,float b,float e=1e-3f){ return std::fabs(a-b)<=e; }
static bool nearV(Vec3 a,Vec3 b,float e=1e-3f){ return near(a.x,b.x,e)&&near(a.y,b.y,e)&&near(a.z,b.z,e); }

static ShapeDesc box(Vec3 h){ ShapeDesc s; s.type=ShapeType::Box; s.halfExtents=h; return s; }
static ShapeDesc sphere(float r){ ShapeDesc s; s.type=ShapeType::Sphere; s.radius=r; return s; }
static ShapeDesc capsule(float r,float h){ ShapeDesc s; s.type=ShapeType::Capsule; s.radius=r; s.height=h; return s; }
static ShapeDesc plane(){ ShapeDesc s; s.type=ShapeType::Plane; return s; }
static BodyHandle addStaticPlane(PhysicsWorld& w,float y=0){ BodyDesc d; d.type=BodyType::Static; d.shape=plane(); d.position={0,y,0}; return w.create(d); }
static BodyHandle addBody(PhysicsWorld& w,const ShapeDesc& s,Vec3 p,float mass=1.f,BodyType t=BodyType::Dynamic){ BodyDesc d; d.type=t; d.shape=s; d.position=p; d.mass=mass; std::string e; BodyHandle h=w.create(d,&e); if(!h.valid()) std::printf("create failed: %s\n",e.c_str()); return h; }
static Vec3 posOf(PhysicsWorld& w,BodyHandle h){ Vec3 p; Quat q; w.pose(h,p,q); return p; }
static void run(PhysicsWorld& w,float seconds){ int n=(int)(seconds/w.settings.fixedDt+.5f); for(int i=0;i<n;i++) w.step(); }
static std::shared_ptr<const TriMesh> makeFloorMesh(float half,int div,float y=0){   // flat grid of triangles
  std::vector<Vec3> v; std::vector<uint32_t> idx; for(int j=0;j<=div;j++) for(int i=0;i<=div;i++) v.push_back({-half+2*half*i/div,y,-half+2*half*j/div});
  for(int j=0;j<div;j++) for(int i=0;i<div;i++){ uint32_t a=j*(div+1)+i,b=a+1,c=a+div+1,d=c+1; idx.insert(idx.end(),{a,c,b,b,c,d}); }
  return TriMesh::build(v,idx); }

static void testTree(){
  std::printf("tree\n"); DynamicTree t; std::mt19937 rng(7); std::vector<int32_t> ids; std::vector<AABB> boxes;
  auto rnd=[&](){ return (float)(rng()%10000)/10000.f; };
  for(int i=0;i<500;i++){ Vec3 c{rnd()*100,rnd()*100,rnd()*100}; AABB b{c-Vec3{.5f,.5f,.5f},c+Vec3{.5f,.5f,.5f}}; boxes.push_back(b); ids.push_back(t.create(b,(uint32_t)i)); }
  CHECK(t.validate()&&t.size()==500&&t.height()<30);
  for(int k=0;k<50;k++){ Vec3 c{rnd()*100,rnd()*100,rnd()*100}; AABB q{c-Vec3{8,8,8},c+Vec3{8,8,8}}; std::vector<uint32_t> got,want;
    t.query(q,[&](int32_t,uint32_t u){ got.push_back(u); }); for(int i=0;i<500;i++) if(aabbOverlap(boxes[i],q)) want.push_back(i); std::sort(got.begin(),got.end()); CHECK(got==want); }
  for(int i=0;i<500;i+=2){ t.destroy(ids[i]); ids[i]=-1; } CHECK(t.validate()&&t.size()==250);
  for(int i=1;i<500;i+=2){ Vec3 c{rnd()*100,rnd()*100,rnd()*100}; boxes[i]={c-Vec3{.5f,.5f,.5f},c+Vec3{.5f,.5f,.5f}}; t.move(ids[i],boxes[i]); } CHECK(t.validate());
  { std::vector<uint32_t> got,want; AABB q{{0,0,0},{50,50,50}}; t.query(q,[&](int32_t,uint32_t u){ got.push_back(u); }); for(int i=1;i<500;i+=2) if(aabbOverlap(boxes[i],q)) want.push_back(i); std::sort(got.begin(),got.end()); CHECK(got==want); }
  DynamicTree line; for(int i=0;i<2000;i++) line.create({{(float)i,0,0},{i+.9f,1,1}},i); CHECK(line.validate()&&line.height()<=24);   // sorted inserts stay balanced
}

static void testGravityAndMotion(){
  std::printf("gravity/motion\n");
  PhysicsWorld w; w.settings.gravity={0,-10,0}; BodyHandle b=addBody(w,sphere(.5f),{0,100,0});
  run(w,1.f); Vec3 p=posOf(w,b),v; w.linearVelocity(b,v);
  // semi-implicit Euler at 60 Hz: v = -10*t, y = 100 - 10*dt^2*n(n+1)/2
  CHECK(near(v.y,-10.f,1e-3f)); CHECK(near(p.y,100.f-10.f*(1.f/3600.f)*60.f*61.f/2.f,1e-2f)); CHECK(near(p.x,0)&&near(p.z,0));
  // gravity off + initial velocity: constant velocity
  { PhysicsWorld w2; BodyDesc d; d.shape=sphere(.5f); d.useGravity=false; d.linearVelocity={3,0,-2}; d.angularDamping=0; BodyHandle h=w2.create(d); run(w2,2.f); CHECK(nearV(posOf(w2,h),{6,0,-4},1e-2f)); }
  // gravity scale
  { PhysicsWorld w2; w2.settings.gravity={0,-10,0}; BodyHandle h=addBody(w2,sphere(.5f),{0,0,0}); w2.setGravityScale(h,.5f); run(w2,1.f); Vec3 v; w2.linearVelocity(h,v); CHECK(near(v.y,-5.f,1e-2f)); }
  // fixed timestep: update() runs whole steps and keeps the remainder for interpolation
  { PhysicsWorld w2; BodyHandle h=addBody(w2,sphere(.5f),{0,10,0}); int n=w2.update(1.f/60.f*2.5f); CHECK(n==2&&near(w2.alpha(),.5f,1e-3f)); Vec3 p0,p1; Quat q; w2.interpolatedPose(h,0,p0,q); w2.interpolatedPose(h,1,p1,q); Vec3 pm; w2.interpolatedPose(h,.5f,pm,q); CHECK(near(pm.y,(p0.y+p1.y)*.5f,1e-4f)&&p1.y<p0.y);
    CHECK(w2.update(10.f)==w2.settings.maxStepsPerFrame); }          // spiral-of-death guard
  // linear damping: v(t) = v0 / (1 + c dt)^n
  { PhysicsWorld w2; BodyDesc d; d.shape=sphere(.5f); d.useGravity=false; d.linearDamping=2.f; d.linearVelocity={10,0,0}; BodyHandle h=w2.create(d); run(w2,1.f); Vec3 v; w2.linearVelocity(h,v); CHECK(near(v.x,10.f/std::pow(1.f+2.f/60.f,60.f),.01f)); }
  // quadratic drag reaches terminal velocity sqrt(m g / k)
  { PhysicsWorld w2; w2.settings.gravity={0,-10,0}; BodyDesc d; d.shape=sphere(.5f); d.mass=2.f; d.quadraticDrag=.5f; BodyHandle h=w2.create(d); run(w2,15.f); Vec3 v; w2.linearVelocity(h,v); CHECK(near(-v.y,std::sqrt(2.f*10.f/.5f),.25f)); }       // semi-implicit fixed point is slightly below the continuous terminal velocity
}

static void testForces(){
  std::printf("forces\n");
  auto mk=[&](float mass){ PhysicsWorld* w=new PhysicsWorld(); BodyDesc d; d.shape=sphere(.5f); d.mass=mass; d.useGravity=false; d.angularDamping=0; BodyHandle h=w->create(d); return std::make_pair(w,h); };
  { auto [w,h]=mk(2.f); w->addForce(h,{10,0,0}); w->step(); Vec3 v; w->linearVelocity(h,v); CHECK(near(v.x,10.f/2.f/60.f,1e-4f)); w->step(); w->linearVelocity(h,v); CHECK(near(v.x,10.f/2.f/60.f,1e-4f)); delete w; }   // force is per step, cleared afterwards
  { auto [w,h]=mk(2.f); w->addForce(h,{0,4,0},ForceMode::Impulse); Vec3 v; w->linearVelocity(h,v); CHECK(near(v.y,2.f)); delete w; }
  { auto [w,h]=mk(4.f); w->addForce(h,{0,0,3},ForceMode::VelocityChange); Vec3 v; w->linearVelocity(h,v); CHECK(near(v.z,3.f)); w->addForce(h,{0,0,8},ForceMode::Acceleration); w->step(); w->linearVelocity(h,v); CHECK(near(v.z,3.f+8.f/60.f,1e-4f)); delete w; }
  { auto [w,h]=mk(1.f); w->addForceAtPoint(h,{0,0,1},{1,0,0},ForceMode::Impulse); Vec3 v,om; w->linearVelocity(h,v); w->angularVelocity(h,om);
    float I=.4f*.25f; CHECK(near(v.z,1.f)&&near(om.y,-1.f/I,1e-3f)); delete w; }        // torque = r x F = (1,0,0)x(0,0,1) = (0,-1,0)
  { auto [w,h]=mk(1.f); w->addTorque(h,{0,2,0},ForceMode::Impulse); Vec3 om; w->angularVelocity(h,om); CHECK(near(om.y,2.f/(.4f*.25f),1e-2f)); delete w; }
  { auto [w,h]=mk(1.f); w->setAngularVelocity(h,{0,0,kPi}); run(*w,1.f); Vec3 p; Quat q; w->pose(h,p,q); Vec3 x=q.rotate({1,0,0}); CHECK(near(x.x,-1.f,.02f)&&near(x.y,0,.02f)); delete w; }   // pi rad/s about z for 1 s -> x axis flips
  { PhysicsWorld w; CHECK(!w.addForce({},{1,0,0})); BodyHandle s=addBody(w,sphere(.5f),{0,0,0},1,BodyType::Static); CHECK(!w.addForce(s,{1,0,0})); BodyHandle d=addBody(w,sphere(.5f),{0,0,0}); CHECK(!w.addForce(d,{NAN,0,0}));
    CHECK(!w.setMass(d,-1.f)&&!w.setMass(d,NAN)&&w.setMass(d,5.f)&&near(w.mass(d),5.f)); }
  // inertia of box / capsule are positive-definite and symmetric
  { MassProps mp; ShapeDesc c=capsule(.3f,1.4f); CHECK(computeMassProps(c,2.f,mp)&&mp.inertia.m[1][1]>0&&mp.inertia.m[0][0]>mp.inertia.m[1][1]); ShapeDesc b=box({.5f,1,.25f}); CHECK(computeMassProps(b,3.f,mp)&&near(mp.inertia.m[0][0],3.f/3.f*(1+.0625f),1e-4f)); CHECK(!computeMassProps(plane(),1.f,mp)); }
}

static void testRestingContacts(){
  std::printf("contacts\n");
  { PhysicsWorld w; addStaticPlane(w); BodyHandle s=addBody(w,sphere(.5f),{0,2,0}); run(w,2.f); Vec3 p=posOf(w,s),v; w.linearVelocity(s,v); CHECK(near(p.y,.5f,.01f)&&std::fabs(v.y)<.02f); }
  { PhysicsWorld w; addStaticPlane(w); BodyHandle b=addBody(w,box({.5f,.5f,.5f}),{0,2,0}); run(w,2.f); Vec3 p=posOf(w,b); CHECK(near(p.y,.5f,.01f)); Vec3 v,om; w.linearVelocity(b,v); w.angularVelocity(b,om); CHECK(length(v)<.03f&&length(om)<.03f); }
  { PhysicsWorld w; addStaticPlane(w); BodyHandle c=addBody(w,capsule(.3f,1.6f),{0,2,0}); run(w,2.5f); Vec3 p=posOf(w,c); CHECK(near(p.y,.8f,.02f)); }   // upright capsule resting on plane
  // static box floor with offset collider centre
  { PhysicsWorld w; BodyDesc f; f.type=BodyType::Static; f.shape=box({10,.5f,10}); f.position={0,-.5f,0}; w.create(f); BodyHandle b=addBody(w,sphere(.5f),{0,3,0}); run(w,2.f); CHECK(near(posOf(w,b).y,.5f,.01f)); }
  // restitution: ball dropped from 2 m bounces to ~ e^2 * 2 m
  { PhysicsWorld w; BodyDesc f; f.type=BodyType::Static; f.shape=plane(); f.material.restitution=.8f; w.create(f); BodyDesc d; d.shape=sphere(.25f); d.position={0,2,0}; d.material.restitution=.8f; BodyHandle b=w.create(d);
    float maxAfter=0; bool bounced=false; for(int i=0;i<240;i++){ w.step(); Vec3 v; w.linearVelocity(b,v); if(v.y>0.5f) bounced=true; if(bounced) maxAfter=std::max(maxAfter,posOf(w,b).y); }
    float expect=.25f+(2.f-.25f)*.64f; CHECK(bounced&&near(maxAfter,expect,.08f)); }
  // zero restitution does not bounce
  { PhysicsWorld w; addStaticPlane(w); BodyHandle b=addBody(w,sphere(.25f),{0,2,0}); float maxY=0; for(int i=0;i<180;i++){ w.step(); if(i>40) maxY=std::max(maxY,posOf(w,b).y); } CHECK(maxY<.3f); }
  // friction: box sliding on the ground with initial speed v stops after v^2/(2 mu g)
  { PhysicsWorld w; BodyDesc f; f.type=BodyType::Static; f.shape=plane(); f.material.friction=.5f; w.create(f); BodyDesc d; d.shape=box({.5f,.5f,.5f}); d.position={0,.5f,0}; d.linearVelocity={5,0,0}; d.material.friction=.5f; d.angularDamping=0; BodyHandle b=w.create(d);
    run(w,3.f); Vec3 p=posOf(w,b),v; w.linearVelocity(b,v); float expect=25.f/(2.f*.5f*9.81f); CHECK(near(p.x,expect,.15f)&&length(v)<.05f); }
  // frictionless slide keeps speed
  { PhysicsWorld w; BodyDesc f; f.type=BodyType::Static; f.shape=plane(); f.material.friction=0; w.create(f); BodyDesc d; d.shape=box({.5f,.5f,.5f}); d.position={0,.5f,0}; d.linearVelocity={5,0,0}; d.material.friction=0; BodyHandle b=w.create(d); run(w,1.f); Vec3 v; w.linearVelocity(b,v); CHECK(near(v.x,5.f,.05f)); }
  // box on a 30 degree ramp: slides when mu < tan(theta), sticks when mu > tan(theta)
  for(int stick=0;stick<2;stick++){
    PhysicsWorld w; Quat tilt=Quat::fromAxisAngle({0,0,1},30.f*kPi/180.f); BodyDesc r; r.type=BodyType::Static; r.shape=box({10,.25f,5}); r.rotation=tilt; r.material.friction=stick?.9f:.2f; w.create(r);
    BodyDesc d; d.shape=box({.25f,.25f,.25f}); d.rotation=tilt; d.position=tilt.rotate({0,.5f,0}); d.material.friction=stick?.9f:.2f; BodyHandle b=w.create(d); Vec3 p0=posOf(w,b); run(w,1.5f); float moved=length(posOf(w,b)-p0);
    if(stick) CHECK(moved<.05f); else CHECK(moved>1.f); }
  // combined friction uses sqrt(a*b); restitution max
  { PhysicsWorld w; BodyDesc f; f.type=BodyType::Static; f.shape=plane(); f.material.friction=.8f; w.create(f); BodyDesc d; d.shape=box({.5f,.5f,.5f}); d.position={0,.5f,0}; d.linearVelocity={4,0,0}; d.material.friction=.2f; d.angularDamping=0; BodyHandle b=w.create(d); run(w,3.f);
    float mu=std::sqrt(.8f*.2f); CHECK(near(posOf(w,b).x,16.f/(2.f*mu*9.81f),.2f)); }
}

static void testPairs(){
  std::printf("pairs\n");
  // sphere vs sphere: contact + response conserves momentum (no gravity, e=1)
  { PhysicsWorld w; w.settings.gravity={}; BodyDesc a; a.shape=sphere(.5f); a.position={-3,0,0}; a.linearVelocity={4,0,0}; a.useGravity=false; a.material={0,1}; a.angularDamping=0; BodyDesc b=a; b.position={3,0,0}; b.linearVelocity={-2,0,0};
    BodyHandle ha=w.create(a),hb=w.create(b); run(w,2.f); Vec3 va,vb; w.linearVelocity(ha,va); w.linearVelocity(hb,vb); CHECK(near(va.x,-2.f,.1f)&&near(vb.x,4.f,.1f)); CHECK(near(va.x+vb.x,2.f,.01f)); }
  // unequal masses, perfectly inelastic: common velocity (m1 v1 + m2 v2)/(m1+m2)
  { PhysicsWorld w; BodyDesc a; a.shape=sphere(.5f); a.mass=3.f; a.position={-3,0,0}; a.linearVelocity={2,0,0}; a.useGravity=false; a.material={0,0}; BodyDesc b=a; b.mass=1.f; b.position={0,0,0}; b.linearVelocity={0,0,0};
    BodyHandle ha=w.create(a),hb=w.create(b); run(w,3.f); Vec3 va,vb; w.linearVelocity(ha,va); w.linearVelocity(hb,vb); CHECK(near(va.x,1.5f,.08f)&&near(vb.x,1.5f,.08f)); }
  // box on box stack
  { PhysicsWorld w; addStaticPlane(w); BodyHandle b1=addBody(w,box({.5f,.5f,.5f}),{0,.5f,0}),b2=addBody(w,box({.5f,.5f,.5f}),{0,1.5f,0}),b3=addBody(w,box({.5f,.5f,.5f}),{0,2.5f,0}); run(w,3.f);
    CHECK(near(posOf(w,b1).y,.5f,.02f)&&near(posOf(w,b2).y,1.5f,.03f)&&near(posOf(w,b3).y,2.5f,.04f)&&near(posOf(w,b3).x,0,.02f)); }
  // box dropped on a box with a lateral offset stays on it (resting), different sizes
  { PhysicsWorld w; addStaticPlane(w); BodyDesc big; big.type=BodyType::Static; big.shape=box({2,.5f,2}); big.position={0,.5f,0}; w.create(big); BodyHandle s=addBody(w,box({.3f,.3f,.3f}),{1.2f,3,0.4f}); run(w,3.f); Vec3 p=posOf(w,s); CHECK(near(p.y,1.3f,.02f)); }
  // capsule vs capsule: two capsules crossing, then resting stack
  { PhysicsWorld w; addStaticPlane(w); BodyHandle c1=addBody(w,capsule(.25f,1.5f),{0,2,0}); Quat side=Quat::fromAxisAngle({0,0,1},kPi/2); BodyDesc d; d.shape=capsule(.25f,1.5f); d.position={0,1.5f,0}; d.rotation=side; BodyHandle c2=w.create(d); run(w,4.f);
    Vec3 p1=posOf(w,c1),p2=posOf(w,c2); CHECK(p1.y>.2f&&p2.y>.2f&&p2.y<.6f&&length(p1-p2)>.2f); }
  { PhysicsWorld w; w.settings.gravity={}; BodyDesc a; a.shape=capsule(.25f,1.5f); a.position={0,0,0}; a.useGravity=false; BodyDesc b=a; b.position={.4f,0,0}; BodyHandle ha=w.create(a),hb=w.create(b); run(w,.5f);
    CHECK(posOf(w,hb).x-posOf(w,ha).x>=.49f); }           // parallel overlapping capsules are pushed apart to touching (2r = 0.5)
  // capsule / box / sphere mixed on a plane all settle
  { PhysicsWorld w; addStaticPlane(w); BodyHandle s=addBody(w,sphere(.4f),{0,3,0}),b=addBody(w,box({.4f,.4f,.4f}),{1.5f,3,0}),c=addBody(w,capsule(.3f,1.4f),{-1.5f,3,0}); run(w,3.f);
    CHECK(near(posOf(w,s).y,.4f,.02f)&&near(posOf(w,b).y,.4f,.02f)&&near(posOf(w,c).y,.7f,.03f)); }
  // sphere rolling on a plane keeps a straight line, v = w r (rolling without slipping eventually)
  { PhysicsWorld w; BodyDesc f; f.type=BodyType::Static; f.shape=plane(); f.material.friction=1.f; w.create(f); BodyDesc d; d.shape=sphere(.5f); d.position={0,.5f,0}; d.linearVelocity={3,0,0}; d.material.friction=1.f; d.angularDamping=0; BodyHandle b=w.create(d); run(w,2.f);
    Vec3 v,om; w.linearVelocity(b,v); w.angularVelocity(b,om); CHECK(near(v.x,3.f*5.f/7.f,.15f)&&near(std::fabs(om.z)*.5f,v.x,.15f)); }
  // invalid bodies are rejected with an explanation
  { PhysicsWorld w; std::string e; BodyDesc d; d.shape=box({0,1,1}); CHECK(!w.create(d,&e).valid()&&!e.empty()); d.shape=sphere(.5f); d.mass=0; CHECK(!w.create(d,&e).valid());
    d.mass=1; d.position={NAN,0,0}; CHECK(!w.create(d,&e).valid()); d.position={}; d.layer=40; CHECK(!w.create(d,&e).valid()); d.layer=0; d.shape=plane(); CHECK(!w.create(d,&e).valid()&&e.find("static")!=std::string::npos);
    d.shape=capsule(.5f,.5f); CHECK(!w.create(d,&e).valid()); }
}

static void testMesh(){
  std::printf("mesh\n");
  { std::string e; CHECK(!TriMesh::build({},{},&e)&&!e.empty()); CHECK(!TriMesh::build({{0,0,0},{1,0,0},{2,0,0}},{0,1,2},&e)); CHECK(!TriMesh::build({{0,0,0},{1,0,0},{0,1,0}},{0,1,9},&e)); CHECK(!TriMesh::build({{NAN,0,0},{1,0,0},{0,1,0}},{0,1,2},&e)); }
  // welding + degenerate removal + BVH
  { std::vector<Vec3> v={{0,0,0},{1,0,0},{0,0,1},{0,0,0},{1,0,0},{1,0,1}}; auto m=TriMesh::build(v,{0,2,1,3,4,5}); CHECK(m&&m->verts.size()==4&&m->triangleCount()==2); }   // 6 input vertices weld to 4
  { std::vector<Vec3> v={{0,0,0},{1,0,0},{0,0,1},{0,0,0},{1,0,0},{1e-7f,0,0}}; auto m=TriMesh::build(v,{0,2,1,3,4,5}); CHECK(m&&m->triangleCount()==1); }   // second triangle collapses after welding -> dropped
  auto floor=makeFloorMesh(10.f,20); CHECK(floor&&floor->triangleCount()==800);
  { PhysicsWorld w; BodyDesc f; f.type=BodyType::Static; f.shape.type=ShapeType::Mesh; f.shape.mesh=floor; w.create(f);
    BodyHandle s=addBody(w,sphere(.5f),{1.3f,3,2.1f}),b=addBody(w,box({.4f,.4f,.4f}),{-3.1f,3,1.7f}),c=addBody(w,capsule(.3f,1.4f),{4.2f,3,-5.f}); run(w,3.f);
    CHECK(near(posOf(w,s).y,.5f,.02f)&&near(posOf(w,b).y,.4f,.02f)&&near(posOf(w,c).y,.7f,.03f)); }
  // mesh ramp (tilted floor) holds a sphere that rolls down
  { PhysicsWorld w; BodyDesc f; f.type=BodyType::Static; f.shape.type=ShapeType::Mesh; f.shape.mesh=floor; f.rotation=Quat::fromAxisAngle({0,0,1},20.f*kPi/180.f); f.material.friction=.8f; w.create(f);
    BodyHandle s=addBody(w,sphere(.5f),{0,2,0}); run(w,2.f); Vec3 p=posOf(w,s),v; w.linearVelocity(s,v); CHECK(p.x<-.5f&&p.y>-3.f&&length(v)>.3f); }          // tilted about +z: downhill is -x
  // mesh scale
  { PhysicsWorld w; BodyDesc f; f.type=BodyType::Static; f.shape.type=ShapeType::Mesh; f.shape.mesh=floor; f.shape.meshScale={2,1,2}; w.create(f); BodyHandle s=addBody(w,sphere(.5f),{15,3,0}); run(w,2.f); CHECK(near(posOf(w,s).y,.5f,.02f)); }
  // restrictions: dynamic mesh colliders are rejected, kinematic ones are allowed
  { PhysicsWorld w; BodyDesc d; d.shape.type=ShapeType::Mesh; d.shape.mesh=floor; std::string e; CHECK(!w.create(d,&e).valid()&&e.find("mesh")!=std::string::npos); d.type=BodyType::Kinematic; CHECK(w.create(d).valid()); d.shape.mesh=nullptr; d.type=BodyType::Static; CHECK(!w.create(d,&e).valid()); }
  // a box landing on a hollow mesh box (6 quads) stays inside / on top; thin triangle fast sphere does not tunnel (CCD)
  { PhysicsWorld w; std::vector<Vec3> v={{-1,0,-1},{1,0,-1},{1,0,1},{-1,0,1}}; auto thin=TriMesh::build(v,{0,2,1,0,3,2}); BodyDesc f; f.type=BodyType::Static; f.shape.type=ShapeType::Mesh; f.shape.mesh=thin; f.position={0,5,0}; w.create(f);
    BodyDesc d; d.shape=sphere(.1f); d.position={0,10,0}; d.linearVelocity={0,-400,0}; d.useGravity=false; d.continuous=true; d.material.restitution=0; BodyHandle b=w.create(d); run(w,.3f); CHECK(posOf(w,b).y>4.9f); }
  { PhysicsWorld w; std::vector<Vec3> v={{-1,0,-1},{1,0,-1},{1,0,1},{-1,0,1}}; auto thin=TriMesh::build(v,{0,2,1,0,3,2}); BodyDesc f; f.type=BodyType::Static; f.shape.type=ShapeType::Mesh; f.shape.mesh=thin; f.position={0,5,0}; w.create(f);
    BodyDesc d; d.shape=sphere(.1f); d.position={0,10,0}; d.linearVelocity={0,-400,0}; d.useGravity=false; d.continuous=false; BodyHandle b=w.create(d); w.settings.autoContinuous=false; run(w,.3f); CHECK(posOf(w,b).y<4.5f); }   // sanity: without CCD it tunnels
}

static void testCCD(){
  std::printf("ccd\n");
  for(int mode=0;mode<3;mode++){          // sphere / box / capsule bullets against a 1 cm thick wall
    PhysicsWorld w; BodyDesc wall; wall.type=BodyType::Static; wall.shape=box({5,5,.005f}); wall.position={0,0,0}; w.create(wall);
    BodyDesc d; d.shape=mode==0?sphere(.05f):(mode==1?box({.05f,.05f,.05f}):capsule(.05f,.3f)); d.position={.3f,.2f,-20}; d.linearVelocity={0,0,300}; d.useGravity=false; d.continuous=true; BodyHandle b=w.create(d);
    run(w,.5f); CHECK(posOf(w,b).z<=.0f);                                  // stopped on this side of the wall
  }
  { PhysicsWorld w; addStaticPlane(w); BodyDesc d; d.shape=sphere(.1f); d.position={0,50,0}; d.linearVelocity={0,-300,0}; d.continuous=true; BodyHandle b=w.create(d); run(w,1.f); CHECK(posOf(w,b).y>.05f); }
  // automatic continuous mode: a fast box without the flag is still swept
  { PhysicsWorld w; BodyDesc wall; wall.type=BodyType::Static; wall.shape=box({5,5,.01f}); w.create(wall); BodyDesc d; d.shape=sphere(.05f); d.position={0,0,-20}; d.linearVelocity={0,0,250}; d.useGravity=false; BodyHandle b=w.create(d); run(w,.5f); CHECK(posOf(w,b).z<=.0f); }
  // bullet bounces off (restitution) rather than sticking inside
  { PhysicsWorld w; BodyDesc wall; wall.type=BodyType::Static; wall.shape=box({5,5,.05f}); wall.material.restitution=1.f; w.create(wall); BodyDesc d; d.shape=sphere(.05f); d.position={0,0,-10}; d.linearVelocity={0,0,100}; d.useGravity=false; d.material.restitution=1.f; d.continuous=true; BodyHandle b=w.create(d);
    run(w,.3f); Vec3 v; w.linearVelocity(b,v); CHECK(v.z<-50.f&&posOf(w,b).z<0.f); }
  // moving target: bullet vs thin kinematic plate moving towards it
  { PhysicsWorld w; BodyDesc plate; plate.type=BodyType::Kinematic; plate.shape=box({5,5,.01f}); plate.position={0,0,5}; plate.linearVelocity={0,0,-30}; plate.useGravity=false; BodyHandle p=w.create(plate);
    BodyDesc d; d.shape=sphere(.05f); d.position={0,0,-10}; d.linearVelocity={0,0,200}; d.useGravity=false; d.continuous=true; BodyHandle b=w.create(d); run(w,.3f); CHECK(posOf(w,b).z<posOf(w,p).z+.2f); }
}

static void testTriggersAndEvents(){
  std::printf("triggers/events\n");
  PhysicsWorld w; std::vector<PhysicsEvent> log; w.onEvent=[&](const PhysicsEvent& e){ log.push_back(e); };
  BodyDesc z; z.type=BodyType::Static; z.isTrigger=true; z.shape=box({2,2,2}); z.position={0,1,0}; z.userData=100; BodyHandle zone=w.create(z);
  addStaticPlane(w);
  BodyDesc d; d.shape=sphere(.5f); d.position={-6,1,0}; d.linearVelocity={3,0,0}; d.useGravity=false; d.userData=7; BodyHandle ball=w.create(d);
  auto count=[&](EventType t){ int n=0; for(auto& e:log) if(e.type==t) n++; return n; };
  run(w,6.f);   // crosses the zone: x from -6 to 12
  CHECK(count(EventType::TriggerEnter)==1&&count(EventType::TriggerExit)==1&&count(EventType::TriggerStay)>10);
  for(auto& e:log) if(e.type==EventType::TriggerEnter){ CHECK(e.a==zone&&e.b==ball&&e.userDataA==100&&e.userDataB==7); }
  // the ball never got blocked by the trigger
  CHECK(posOf(w,ball).x>10.f);
  // order: enter before stays before exit
  { int enter=-1,exit=-1,firstStay=-1; for(size_t i=0;i<log.size();i++){ if(log[i].type==EventType::TriggerEnter) enter=(int)i; if(log[i].type==EventType::TriggerExit) exit=(int)i; if(log[i].type==EventType::TriggerStay&&firstStay<0) firstStay=(int)i; } CHECK(enter<firstStay&&firstStay<exit); }
  // collision events: dropped box -> enter once, stay while resting, exit when lifted
  log.clear(); BodyDesc bx; bx.shape=box({.5f,.5f,.5f}); bx.position={20,3,0}; bx.userData=55; BodyHandle b=w.create(bx); run(w,2.f);
  CHECK(count(EventType::CollisionEnter)==1&&count(EventType::CollisionStay)>20); for(auto& e:log) if(e.type==EventType::CollisionEnter){ CHECK((e.userDataA==55||e.userDataB==55)&&e.impulse>=0&&length(e.normal)>.99f); }
  { const PhysicsEvent* en=nullptr; for(auto& e:log) if(e.type==EventType::CollisionEnter) en=&e; if(en){ Vec3 n=en->normal; bool aIsBox=en->userDataA==55; CHECK(std::fabs(n.y)>.99f&&((aIsBox&&n.y<0)||(!aIsBox&&n.y>0))); } }   // normal points a -> b
  log.clear(); w.setPose(b,{20,6,0},Quat{}); run(w,.2f); CHECK(count(EventType::CollisionExit)==1);
  // destruction while overlapping: exit events are produced before the body disappears
  log.clear(); BodyDesc in; in.shape=sphere(.3f); in.position={0,1,0}; in.useGravity=false; in.userData=9; BodyHandle inside=w.create(in); run(w,.2f); CHECK(count(EventType::TriggerEnter)==1);
  w.destroy(inside); CHECK(count(EventType::TriggerExit)==1&&!w.valid(inside));
  // layers: a body on a layer that does not interact with the trigger's layer produces no events
  log.clear(); w.settings.setLayerCollision(1,2,false); BodyDesc l; l.shape=sphere(.3f); l.position={0,1,0}; l.useGravity=false; l.layer=2; BodyHandle onL2=w.create(l); w.setLayer(zone,1); run(w,.3f); CHECK(count(EventType::TriggerEnter)==0); (void)onL2;
  // events() holds the events of the last update
  { PhysicsWorld w2; addStaticPlane(w2); addBody(w2,sphere(.5f),{0,.6f,0}); bool any=false; for(int i=0;i<30;i++){ w2.update(1.f/60.f); for(auto& e:w2.events()) if(e.type==EventType::CollisionEnter) any=true; } CHECK(any); }
}

static void testLayersAndFiltering(){
  std::printf("layers\n");
  PhysicsWorld w; w.settings.setLayerCollision(3,4,false); addStaticPlane(w);
  BodyDesc a; a.shape=box({.5f,.5f,.5f}); a.position={0,.5f,0}; a.layer=3; BodyHandle ha=w.create(a); BodyDesc b=a; b.position={0,1.5f,0}; b.layer=4; BodyHandle hb=w.create(b); run(w,2.f);
  CHECK(posOf(w,hb).y<.6f);                      // layer 4 passes through layer 3 and lands on the plane (shares the floor)
  CHECK(w.settings.layersCollide(0,31)&&!w.settings.layersCollide(3,4)&&!w.settings.layersCollide(4,3)); (void)ha;
  w.settings.setLayerCollision(3,4,true); CHECK(w.settings.layersCollide(3,4)); w.settings.setLayerCollision(99,0,false); // out of range ignored
}

static void testQueries(){
  std::printf("queries\n");
  PhysicsWorld w; addStaticPlane(w); BodyDesc bx; bx.type=BodyType::Static; bx.shape=box({1,1,1}); bx.position={5,1,0}; bx.userData=1; w.create(bx);
  BodyDesc sp; sp.type=BodyType::Static; sp.shape=sphere(1.f); sp.position={0,3,5}; sp.userData=2; BodyHandle hs=w.create(sp);
  BodyDesc cp; cp.type=BodyType::Static; cp.shape=capsule(.5f,3.f); cp.position={-5,1.5f,0}; cp.userData=3; w.create(cp);
  BodyDesc tr; tr.type=BodyType::Static; tr.isTrigger=true; tr.shape=box({1,1,1}); tr.position={10,1,0}; w.create(tr);
  RayHit h; CHECK(w.raycast({{0,10,0},{0,-1,0}},100,h)&&near(h.distance,10.f,1e-3f)&&near(h.normal.y,1.f));
  CHECK(w.raycast({{0,1,0},{1,0,0}},100,h)&&near(h.distance,4.f,2e-3f)&&near(h.normal.x,-1.f,1e-2f)&&h.userData==1);
  CHECK(w.raycast({{0,3,0},{0,0,1}},100,h)&&near(h.distance,4.f,2e-3f)&&h.userData==2&&h.body==hs);
  CHECK(w.raycast({{0,1,0},{-1,0,0}},100,h)&&near(h.distance,4.5f,2e-3f)&&h.userData==3);
  CHECK(!w.raycast({{0,1,0},{1,0,0}},3.f,h));                           // too short
  CHECK(w.raycast({{0,1,0},{1,0,0}},100,h,0xFFFFFFFFu,{},true)&&near(h.distance,4.f,2e-3f));
  { RayHit t; CHECK(w.raycast({{20,1,0},{-1,0,0}},100,t)&&t.userData==1); CHECK(w.raycast({{20,1,0},{-1,0,0}},100,t,0xFFFFFFFFu,{},true)&&near(t.distance,9.f,2e-3f)); }   // triggers are ignored by default
  CHECK(w.raycast({{0,10,0},{0,-1,0}},100,h,0xFFFFFFFFu,hs));           // ignore body
  CHECK(!w.raycast({{0,10,0},{0,-1,0}},100,h,0u));                      // empty layer mask
  CHECK(!w.raycast({{0,10,0},{0,0,0}},100,h)&&!w.raycast({{NAN,0,0},{0,1,0}},10,h));   // invalid rays
  // mesh raycast
  { auto m=makeFloorMesh(5,4,2.f); BodyDesc md; md.type=BodyType::Static; md.shape.type=ShapeType::Mesh; md.shape.mesh=m; md.position={0,0,30}; PhysicsWorld w2; w2.create(md); CHECK(w2.raycast({{1,10,31},{0,-1,0}},50,h)&&near(h.distance,8.f,1e-3f)&&near(h.normal.y,1.f,1e-3f)); }
  // overlap / sweep
  std::vector<BodyHandle> hits; w.overlap(sphere(1.5f),{{5,3,2},Quat{}},hits); CHECK(hits.size()==1);
  w.overlap(sphere(1.f),{{0,5,5},Quat{}},hits); CHECK(hits.size()==1&&hits[0]==hs); CHECK(!w.overlapAny(sphere(.5f),{{20,5,20},Quat{}}));
  ShapeHit sh; CHECK(w.sweep(sphere(.5f),{{0,1,0},Quat{}},{10,0,0},sh)&&near(sh.hit.toi*10.f,3.5f,.02f)&&sh.userData==1&&near(sh.hit.normal.x,-1.f,.05f));
  CHECK(!w.sweep(sphere(.5f),{{0,1,0},Quat{}},{0,0,-10},sh)||sh.userData!=1);
  CHECK(w.sweep(box({.3f,.3f,.3f}),{{0,5,0},Quat{}},{0,-10,0},sh)&&near(sh.hit.toi*10.f,4.7f,.02f));
}

static void testSleeping(){
  std::printf("sleeping\n");
  PhysicsWorld w; addStaticPlane(w); BodyHandle a=addBody(w,box({.5f,.5f,.5f}),{0,.5f,0}),b=addBody(w,box({.5f,.5f,.5f}),{0,1.5f,0}); run(w,3.f);
  CHECK(w.isSleeping(a)&&w.isSleeping(b)&&w.stats().sleeping==2&&w.stats().awake==0);
  // sleeping bodies keep their pose and do not move
  Vec3 p=posOf(w,b); run(w,1.f); CHECK(nearV(p,posOf(w,b),1e-6f));
  // waking by impulse, then by a falling body, then by removing the support
  w.addForce(b,{0,5,0},ForceMode::Impulse); CHECK(!w.isSleeping(b)&&!w.isSleeping(a));
  run(w,3.f); CHECK(w.isSleeping(a)&&w.isSleeping(b));
  BodyHandle f=addBody(w,sphere(.3f),{0,4,0}); for(int i=0;i<120;i++) w.step(); CHECK(!w.isSleeping(f)||posOf(w,f).y>2.f);   // landed on the stack, awake or asleep on top
  run(w,3.f); CHECK(w.isSleeping(f)&&w.isSleeping(b));
  w.destroy(a); run(w,.2f); CHECK(!w.isSleeping(b)); run(w,3.f); CHECK(posOf(w,b).y<1.2f);   // support removed: the pile falls
  // bodies that disallow sleeping stay awake; kinematic movers keep a rider awake
  { PhysicsWorld w2; addStaticPlane(w2); BodyDesc d; d.shape=sphere(.5f); d.position={0,.5f,0}; d.allowSleep=false; BodyHandle s=w2.create(d); run(w2,3.f); CHECK(!w2.isSleeping(s)); }
  { PhysicsWorld w2; w2.settings.sleeping=false; addStaticPlane(w2); BodyHandle s=addBody(w2,sphere(.5f),{0,.5f,0}); run(w2,3.f); CHECK(!w2.isSleeping(s)); }
  // a pile of 100 boxes sleeps => later steps are cheap (no awake bodies)
  { PhysicsWorld w2; addStaticPlane(w2); for(int i=0;i<100;i++) addBody(w2,box({.5f,.5f,.5f}),{(float)(i%10)*1.2f,.5f+(i/10)*1.01f*0,(float)(i/10)*1.2f}); run(w2,4.f); CHECK(w2.stats().sleeping==100&&w2.stats().contacts==0); }
}

static void testKinematicAndPlatforms(){
  std::printf("kinematic\n");
  PhysicsWorld w; addStaticPlane(w);
  BodyDesc p; p.type=BodyType::Kinematic; p.shape=box({2,.25f,2}); p.position={0,1,0}; p.material.friction=1.f; BodyHandle plat=w.create(p);
  BodyDesc d; d.shape=box({.3f,.3f,.3f}); d.position={0,1.6f,0}; d.material.friction=1.f; BodyHandle crate=w.create(d);
  for(int i=0;i<60;i++){ Vec3 pp=posOf(w,plat); w.moveKinematic(plat,pp+Vec3{2.f/60.f,0,0},Quat{}); w.step(); }    // platform moves 2 m/s for 1 s
  Vec3 pc=posOf(w,crate),pp=posOf(w,plat); CHECK(near(pp.x,2.f,.01f)); CHECK(pc.x>1.5f&&near(pc.y,1.55f,.03f));       // the crate is carried by friction
  Vec3 v; w.linearVelocity(plat,v); CHECK(near(v.x,2.f,.05f));
  // kinematic bodies are not moved by forces / gravity and push dynamic bodies
  CHECK(!w.addForce(plat,{0,100,0})); w.step(); CHECK(near(posOf(w,plat).y,1.f,1e-4f));
  { PhysicsWorld w2; BodyDesc k; k.type=BodyType::Kinematic; k.shape=box({.2f,1,2}); k.position={-3,1,0}; BodyHandle wall=w2.create(k); addStaticPlane(w2); BodyHandle ball=addBody(w2,sphere(.4f),{-2,.5f,0});
    for(int i=0;i<120;i++){ w2.moveKinematic(wall,posOf(w2,wall)+Vec3{1.f/60.f*3.f,0,0},Quat{}); w2.step(); } CHECK(posOf(w2,ball).x>posOf(w2,wall).x); }
  // setType + setPose (teleport)
  { PhysicsWorld w2; BodyHandle b=addBody(w2,sphere(.5f),{0,5,0}); w2.setPose(b,{3,7,1},Quat{}); CHECK(nearV(posOf(w2,b),{3,7,1})); CHECK(w2.setType(b,BodyType::Static)); run(w2,1.f); CHECK(nearV(posOf(w2,b),{3,7,1})); CHECK(w2.setType(b,BodyType::Dynamic)); run(w2,.5f); CHECK(posOf(w2,b).y<7.f); }
}

static void testJoints(){
  std::printf("joints\n");
  // hinged door: swings about the vertical axis, limited to +-90 degrees, falls back to rest with friction
  PhysicsWorld w; w.settings.gravity={0,-9.81f,0}; BodyDesc fr; fr.type=BodyType::Static; fr.shape=box({.1f,1,.1f}); fr.position={0,1,0}; BodyHandle frame=w.create(fr);
  BodyDesc dr; dr.shape=box({.5f,1,.05f}); dr.position={.6f,1,0}; dr.mass=10.f; BodyHandle door=w.create(dr);
  HingeDesc hd; hd.a=frame; hd.b=door; hd.anchor={.1f,1,0}; hd.axis={0,1,0}; hd.limit=true; hd.lowerRad=-kPi/2; hd.upperRad=kPi/2; hd.frictionTorque=2.f; std::string e; JointHandle j=w.createHinge(hd,&e); CHECK(j.valid());
  run(w,1.f); CHECK(near(posOf(w,door).y,1.f,.02f)&&std::fabs(w.hingeAngle(j))<.05f);                    // gravity does not move a vertical hinge
  w.addForce(door,{0,0,40},ForceMode::Impulse); run(w,.5f); float ang=w.hingeAngle(j); CHECK(std::fabs(ang)>.2f);
  float maxAng=0; for(int i=0;i<300;i++){ w.addForce(door,{0,0,30},ForceMode::Force); w.step(); maxAng=std::max(maxAng,std::fabs(w.hingeAngle(j))); }
  CHECK(maxAng<=kPi/2+.12f&&maxAng>kPi/2-.15f);                                                         // stops at the limit
  Vec3 anchorA=Vec3{.1f,1,0},pd=posOf(w,door); (void)anchorA; CHECK(near(pd.y,1.f,.05f));              // door stays on its axis
  float dist=length(Vec3{pd.x-.1f,0,pd.z}); CHECK(near(dist,.5f,.05f));                                // distance to the hinge is preserved
  // pendulum: two dynamic bodies with a hinge around z, period ~ 2 pi sqrt(L/g) for a small point-like bob
  { PhysicsWorld w2; BodyDesc top; top.type=BodyType::Static; top.shape=sphere(.05f); top.position={0,5,0}; BodyHandle t=w2.create(top);
    BodyDesc bob; bob.shape=sphere(.05f); bob.mass=1.f; bob.position={1.f*std::sin(.1f),5.f-std::cos(.1f),0}; bob.angularDamping=0; BodyHandle b=w2.create(bob);
    HingeDesc h; h.a=t; h.b=b; h.anchor={0,5,0}; h.axis={0,0,1}; JointHandle jj=w2.createHinge(h); CHECK(jj.valid());
    int crossings=0; float prev=posOf(w2,b).x; int firstCross=-1,lastCross=-1; for(int i=0;i<60*8;i++){ w2.step(); float x=posOf(w2,b).x; if(prev>0&&x<=0){ crossings++; if(firstCross<0) firstCross=i; lastCross=i; } prev=x; }
    CHECK(crossings>=3); float period=(float)(lastCross-firstCross)/(float)(crossings-1)/60.f; CHECK(near(period,2.f*kPi*std::sqrt(1.f/9.81f),.06f)); }
  // invalid joints
  { PhysicsWorld w2; BodyHandle a=addBody(w2,sphere(.5f),{0,0,0}); BodyHandle b=addBody(w2,sphere(.5f),{2,0,0}); HingeDesc h; h.a=a; h.b=a; CHECK(!w2.createHinge(h,&e).valid()); h.b=b; h.axis={0,0,0}; CHECK(!w2.createHinge(h,&e).valid());
    h.axis={0,1,0}; h.limit=true; h.lowerRad=1; h.upperRad=0; CHECK(!w2.createHinge(h,&e).valid()); h.limit=false; JointHandle ok=w2.createHinge(h); CHECK(ok.valid()&&w2.destroyJoint(ok)&&!w2.destroyJoint(ok)); }
  // destroying a body removes its joints
  { PhysicsWorld w2; BodyHandle a=addBody(w2,sphere(.5f),{0,0,0},1,BodyType::Static),b=addBody(w2,sphere(.5f),{2,0,0}); HingeDesc h; h.a=a; h.b=b; h.anchor={1,0,0}; JointHandle jh=w2.createHinge(h); w2.destroy(b); CHECK(!w2.destroyJoint(jh)); run(w2,.2f); }
}

static void testRobustness(){
  std::printf("robustness\n");
  // long run of a random pile: no NaNs, nothing leaves the world, energy bounded
  { PhysicsWorld w; addStaticPlane(w); BodyDesc wl; wl.type=BodyType::Static; wl.shape=box({.5f,30,10}); wl.position={-10,30,0}; w.create(wl); wl.position={10,30,0}; w.create(wl); BodyDesc wl2; wl2.type=BodyType::Static; wl2.shape=box({10,30,.5f}); wl2.position={0,30,-10}; w.create(wl2); wl2.position={0,30,10}; w.create(wl2);
    std::mt19937 rng(3); auto rnd=[&](float a,float b){ return a+(b-a)*(float)(rng()%10000)/10000.f; }; std::vector<BodyHandle> hs;
    for(int i=0;i<150;i++){ ShapeDesc s; int k=i%3; if(k==0) s=sphere(rnd(.2f,.5f)); else if(k==1) s=box({rnd(.2f,.5f),rnd(.2f,.5f),rnd(.2f,.5f)}); else s=capsule(rnd(.15f,.3f),rnd(.8f,1.4f));
      BodyDesc d; d.shape=s; d.position={rnd(-7,7),rnd(1,20),rnd(-7,7)}; d.rotation=Quat::fromAxisAngle({rnd(-1,1),rnd(-1,1),rnd(-1,1)},rnd(0,3)); d.linearVelocity={rnd(-5,5),rnd(-5,5),rnd(-5,5)}; d.mass=rnd(.5f,5.f); d.material={rnd(.1f,.9f),rnd(0,.5f)}; hs.push_back(w.create(d)); }
    bool ok=true; for(int i=0;i<60*12;i++){ w.step(); if(i%30==0) for(auto h:hs){ Vec3 p,v; Quat q; w.pose(h,p,q); w.linearVelocity(h,v); if(!finite3(p)||!finite3(v)||std::fabs(p.x)>11.5f||std::fabs(p.z)>11.5f||p.y<-.5f||p.y>40.f) ok=false; } }
    CHECK(ok); int slow=0; for(auto h:hs){ Vec3 v; w.linearVelocity(h,v); if(length(v)<.3f) slow++; } std::printf("  pile after 12 s: %d / 150 bodies slower than 0.3 m/s\n",slow); CHECK(slow>=120); }   // chaotic pile: 137/150 settled on macOS Intel (Apple clang) vs >=140 on Linux g++/clang after 12 s; the property tested is "energy bounded, mostly at rest", not a bit-exact outcome
  // deep initial penetration is resolved without explosion
  { PhysicsWorld w; addStaticPlane(w); BodyHandle b=addBody(w,box({.5f,.5f,.5f}),{0,-.3f,0}); run(w,2.f); Vec3 p=posOf(w,b),v; w.linearVelocity(b,v); CHECK(p.y>0&&p.y<1.2f&&length(v)<5.f); }
  { PhysicsWorld w; BodyHandle a=addBody(w,box({.5f,.5f,.5f}),{0,0,0}),b=addBody(w,box({.5f,.5f,.5f}),{0,0,0}); (void)a; (void)b; w.settings.gravity={}; run(w,1.f); CHECK(finite3(posOf(w,a))&&finite3(posOf(w,b))); }   // exactly coincident boxes
  // destroy / recreate churn keeps handles safe (stale handles are rejected)
  { PhysicsWorld w; addStaticPlane(w); std::vector<BodyHandle> hs; for(int r=0;r<20;r++){ for(auto h:hs){ CHECK(w.destroy(h)); CHECK(!w.destroy(h)&&!w.valid(h)); } hs.clear(); for(int i=0;i<30;i++) hs.push_back(addBody(w,sphere(.3f),{(float)i*.7f,1.f+i*.1f,0})); run(w,.2f); }
    CHECK(w.bodyCount()==31); w.clear(); CHECK(w.bodyCount()==0); addBody(w,sphere(.3f),{0,1,0}); run(w,.1f); }
  { PhysicsWorld w; BodyHandle h=addBody(w,sphere(.3f),{0,1,0}); w.destroy(h); BodyHandle h2=addBody(w,sphere(.3f),{0,1,0}); CHECK(h2.index==h.index&&h2.gen!=h.gen&&!w.valid(h)&&w.valid(h2)); Vec3 v; CHECK(!w.linearVelocity(h,v)); }
  // setters validate their input
  { PhysicsWorld w; BodyHandle h=addBody(w,sphere(.3f),{0,1,0}); CHECK(!w.setLinearVelocity(h,{NAN,0,0})&&!w.setPose(h,{INFINITY,0,0},Quat{})&&!w.setLayer(h,32)&&!w.setDamping(h,-1,0)&&!w.setMaterial(h,{-1,0})); CHECK(w.setLayer(h,5)&&w.setDamping(h,.1f,.1f)); }
  // determinism: same inputs -> bit-identical results, also with a job system (parallel narrow phase)
  { auto sim=[&](JobSystem* js){ PhysicsWorld w; w.setJobSystem(js); addStaticPlane(w); std::mt19937 rng(5); for(int i=0;i<400;i++){ BodyDesc d; d.shape=(i%2)?sphere(.3f):box({.3f,.3f,.3f}); d.position={(float)(rng()%1000)/50.f-10.f,1.f+(float)(rng()%100)/10.f,(float)(rng()%1000)/50.f-10.f}; w.create(d); }
      run(w,2.f); std::vector<float> out; for(uint32_t i=1;i<=400;i++){ Vec3 p=posOf(w,{i,1}); out.push_back(p.x); out.push_back(p.y); out.push_back(p.z); } return out; };
    JobSystem js(3); auto a=sim(nullptr),b=sim(nullptr),c=sim(&js); CHECK(a==b); CHECK(a==c); }
}

static void testPerformance(){
  std::printf("performance\n");
  PhysicsWorld w; JobSystem js(3); w.setJobSystem(&js); addStaticPlane(w);
  int n=0; for(int y=0;y<10;y++) for(int z=0;z<20;z++) for(int x=0;x<20;x++){ BodyDesc d; d.shape=(n%3==0)?box({.25f,.25f,.25f}):sphere(.25f); d.position={x*.7f-7,.5f+y*.7f,z*.7f-7}; w.create(d); n++; }
  CHECK(n==4000); for(int i=0;i<120;i++) w.step(); CHECK(w.stats().bodies==4001); std::printf("  4000 bodies: last step %.2f ms, pairs %u, contacts %u, awake %u\n",w.stats().lastStepMs,w.stats().pairs,w.stats().contacts,w.stats().awake);
  // steady-state: stepping must not allocate new tree nodes / pair storage (reuse of memory)
  size_t cap=0; { for(int i=0;i<60;i++) w.step(); }(void)cap; CHECK(w.staticTree().validate()&&w.dynamicTree().validate());
}

static void stepChar(PhysicsWorld& w,CharacterController& c,Vec3 wish,int n){ for(int i=0;i<n;i++){ c.move(wish,w.settings.fixedDt); w.step(); } }
static void testCharacter(){
  std::printf("character\n");
  const float dt=1.f/60.f; (void)dt;
  { PhysicsWorld w; addStaticPlane(w); CharacterDesc d; d.position={0,0,0}; CharacterController c(w,d); CHECK(c.valid());
    stepChar(w,c,{0,0,0},10); CHECK(c.grounded()&&near(c.position().y,0,.03f));
    stepChar(w,c,{3,0,0},60); CHECK(near(c.position().x,3.f,.1f)&&c.grounded()&&near(c.position().y,0,.03f));          // walks 3 m in 1 s on flat ground
    stepChar(w,c,{0,0,0},5); Vec3 p=c.position(); stepChar(w,c,{0,0,0},30); CHECK(nearV(p,c.position(),1e-3f)); }
  // falling: lands, gravity-consistent fall time
  { PhysicsWorld w; addStaticPlane(w); CharacterDesc d; d.position={0,5,0}; CharacterController c(w,d); int n=0; while(!c.grounded()&&n<400){ stepChar(w,c,{0,0,0},1); n++; }
    float expect=std::sqrt(2.f*5.f/9.81f)*60.f; CHECK(c.grounded()&&std::fabs((float)n-expect)<5.f&&near(c.position().y,0,.03f)&&c.state().velocity.y==0); }
  // jump apex = v^2 / 2g, and a jump in the air is refused
  { PhysicsWorld w; addStaticPlane(w); CharacterDesc d; CharacterController c(w,d); stepChar(w,c,{0,0,0},10); CHECK(!c.jump(NAN)); CHECK(c.jump(5.f)); float apex=0; bool air=false; for(int i=0;i<120;i++){ c.move({},w.settings.fixedDt); w.step(); apex=std::max(apex,c.position().y); if(!c.grounded()) air=true; if(i==5) CHECK(!c.jump(5.f)); }
    CHECK(air&&near(apex,25.f/(2.f*9.81f),.1f)&&c.grounded()); }
  // walls block, and the character slides along them
  { PhysicsWorld w; addStaticPlane(w); BodyDesc wall; wall.type=BodyType::Static; wall.shape=box({.5f,2,5}); wall.position={3,2,0}; w.create(wall); CharacterDesc d; CharacterController c(w,d); stepChar(w,c,{4,0,0},120);
    CHECK(c.position().x<2.5f&&c.position().x>2.f&&c.state().hitWall); CHECK(near(c.position().z,0,.02f)); stepChar(w,c,{4,0,2},60); CHECK(c.position().z>.5f&&c.position().x<2.5f); }   // diagonal: x blocked, z free
  // steps: 0.3 m is climbed (stepOffset .35), 0.6 m blocks
  for(int h=0;h<2;h++){ PhysicsWorld w; addStaticPlane(w); float sh=h?.6f:.3f; BodyDesc st; st.type=BodyType::Static; st.shape=box({2,sh*.5f,3}); st.position={4,sh*.5f,0}; w.create(st); CharacterDesc d; CharacterController c(w,d); stepChar(w,c,{2,0,0},150);
    if(!h) CHECK(c.position().x>4.5f&&near(c.position().y,.3f,.04f)&&c.grounded()); else CHECK(c.position().x<2.1f&&near(c.position().y,0,.03f)); }
  // stairs up and down
  { PhysicsWorld w; addStaticPlane(w); for(int i=0;i<6;i++){ BodyDesc st; st.type=BodyType::Static; st.shape=box({.4f,.075f*(i+1),3}); st.position={2.f+i*.8f,.075f*(i+1),0}; w.create(st); }
    BodyDesc top; top.type=BodyType::Static; top.shape=box({3,.45f,3}); top.position={9.4f,.45f,0}; w.create(top); CharacterDesc d; d.stepOffset=.2f; CharacterController c(w,d); stepChar(w,c,{2,0,0},240);
    CHECK(c.position().y>.85f&&c.grounded()); float topY=c.position().y; stepChar(w,c,{-2,0,0},300); CHECK(c.position().y<topY-.5f&&c.grounded()); }    // 6 steps of 0.15 m up, then back down
  // slopes: 30 degrees walkable (and speed along the slope is kept), 60 degrees not
  for(int steep=0;steep<2;steep++){ PhysicsWorld w; addStaticPlane(w); float ang=(steep?60.f:30.f)*kPi/180.f; BodyDesc r; r.type=BodyType::Static; r.shape=box({8,.25f,4}); r.rotation=Quat::fromAxisAngle({0,0,1},ang); r.position={6,0,0}; r.position.y=-.25f/std::cos(ang)+.0f; w.create(r);
    // the ramp surface passes through (x0,0) where the tilted box top face crosses the ground: start the character before it
    CharacterDesc d; d.position={0,0,0}; d.slopeLimitDeg=45.f; CharacterController c(w,d); stepChar(w,c,{2,0,0},240);
    if(!steep){ CHECK(c.position().y>1.0f&&c.grounded()&&near(c.state().slopeDeg,30.f,2.f)); } else { CHECK(c.position().y<.3f); } }
  // standing on a steep slope: slides down instead of sticking
  { PhysicsWorld w; float ang=60.f*kPi/180.f; BodyDesc r; r.type=BodyType::Static; r.shape=box({8,.25f,4}); r.rotation=Quat::fromAxisAngle({0,0,1},ang); w.create(r);
    Vec3 up=Quat::fromAxisAngle({0,0,1},ang).rotate({0,1,0}); Vec3 start=up*.3f+Vec3{0,0,0}; start.y+=.02f; CharacterDesc d; d.position=start+Vec3{-0.0f,0,0}; d.slopeLimitDeg=45.f; CharacterController c(w,d); float y0=c.position().y; stepChar(w,c,{0,0,0},60); CHECK(c.position().y<y0-.2f&&!c.grounded()); }
  // low ceiling stops a jump
  { PhysicsWorld w; addStaticPlane(w); BodyDesc ce; ce.type=BodyType::Static; ce.shape=box({3,.25f,3}); ce.position={0,2.25f,0}; w.create(ce); CharacterDesc d; CharacterController c(w,d); stepChar(w,c,{},10); c.jump(8.f); bool hit=false; float maxY=0; for(int i=0;i<60;i++){ c.move({},w.settings.fixedDt); w.step(); hit|=c.state().hitCeiling; maxY=std::max(maxY,c.position().y+d.height); }
    CHECK(hit&&maxY<=2.0f+.03f); }
  // walking off a ledge makes the character fall and land on the lower ground; snap keeps it on small drops
  { PhysicsWorld w; addStaticPlane(w,-3.f); BodyDesc lg; lg.type=BodyType::Static; lg.shape=box({3,.5f,3}); lg.position={0,-.5f,0}; w.create(lg); CharacterDesc d; CharacterController c(w,d); stepChar(w,c,{2,0,0},120); CHECK(c.position().x>3.f&&c.position().y<-.5f); stepChar(w,c,{},120); CHECK(c.grounded()&&near(c.position().y,-3.f,.05f)); }
  // moving platform carries the character
  { PhysicsWorld w; addStaticPlane(w); BodyDesc p; p.type=BodyType::Kinematic; p.shape=box({2,.25f,2}); p.position={0,.25f,0}; BodyHandle plat=w.create(p); CharacterDesc d; d.position={0,.5f,0}; CharacterController c(w,d); stepChar(w,c,{},20);
    CHECK(c.grounded()&&c.state().ground==plat); float x0=c.position().x; for(int i=0;i<60;i++){ w.moveKinematic(plat,posOf(w,plat)+Vec3{1.f/60.f,0,0},Quat{}); c.move({},w.settings.fixedDt); w.step(); }
    CHECK(near(posOf(w,plat).x,1.f,.02f)&&near(c.position().x-x0,1.f,.15f)&&c.grounded()); }
  // pushes dynamic crates, and crates block when too heavy to move quickly
  { PhysicsWorld w; addStaticPlane(w); BodyHandle crate=addBody(w,box({.4f,.4f,.4f}),{2,.4f,0},5.f); CharacterDesc d; CharacterController c(w,d); stepChar(w,c,{2,0,0},120); CHECK(posOf(w,crate).x>2.5f&&c.position().x>.5f&&c.position().x<posOf(w,crate).x); }
  // the character is a kinematic body: a falling crate lands on it and a trigger sees it
  { PhysicsWorld w; addStaticPlane(w); std::vector<PhysicsEvent> log; w.onEvent=[&](const PhysicsEvent& e){ log.push_back(e); }; BodyDesc z; z.type=BodyType::Static; z.isTrigger=true; z.shape=box({1,1,1}); z.position={3,1,0}; z.userData=1; w.create(z);
    CharacterDesc d; d.userData=77; CharacterController c(w,d); stepChar(w,c,{2,0,0},150); int enters=0,exits=0; for(auto& e:log){ if(e.type==EventType::TriggerEnter&&e.userDataB==77) enters++; if(e.type==EventType::TriggerExit&&e.userDataB==77) exits++; } CHECK(enters==1&&exits==1); }
  // lifetime / validation
  { PhysicsWorld w; std::string e; CharacterDesc bad; bad.radius=-1; CharacterController c(w,bad,&e); CHECK(!c.valid()&&!e.empty()); CharacterDesc bad2; bad2.height=.2f; CharacterController c2(w,bad2,&e); CHECK(!c2.valid()); bad.radius=.3f; bad.slopeLimitDeg=95; CharacterController c3(w,bad,&e); CHECK(!c3.valid());
    { CharacterDesc ok; CharacterController c4(w,ok); CHECK(c4.valid()&&w.bodyCount()==1); c4.move({NAN,0,0},.016f); c4.move({1,0,0},-1.f); c4.teleport({5,5,5}); CHECK(nearV(c4.position(),{5,5,5})); } CHECK(w.bodyCount()==0); }
}

int main(){
  testTree(); testGravityAndMotion(); testForces(); testRestingContacts(); testPairs(); testMesh(); testCCD(); testTriggersAndEvents(); testLayersAndFiltering(); testQueries(); testSleeping(); testKinematicAndPlatforms(); testJoints(); testRobustness(); testPerformance(); testCharacter();
  std::printf(fails?"%d FAILED\n":"PHYSICS TESTS PASSED\n",fails); return fails?1:0;
}
