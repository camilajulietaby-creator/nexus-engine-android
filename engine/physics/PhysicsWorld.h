#pragma once
// NEXUS physics (Stage 6): rigid bodies, colliders, broad phase (dynamic AABB trees), narrow phase (analytic + SAT/clipping), persistent
// contact manifolds, sequential-impulse solver with warm starting + NGS position correction, speculative contacts, GJK-based continuous
// collision detection, sleeping islands, triggers and collision events, hinge joints, ray / shape queries. Independent of Scene/Renderer.
//
// Conventions: SI units, right-handed, Y up. Body position = centre of mass = shape centre; the *origin pose* (what game objects use) is
// derived from it through BodyDesc::shape.center / rotation. One collider per body (compound shapes are a documented limitation).
// Threading: all public methods must be called from one thread. step() may use a JobSystem internally (narrow phase, AABB refit).
#include "DynamicTree.h"
#include "Gjk.h"
#include <cstdint>
#include <functional>
#include <string>
#include <unordered_map>
#include <vector>
namespace nx { class JobSystem; }
namespace nx::phys {

struct BodyHandle { uint32_t index=0xFFFFFFFFu, gen=0; bool valid()const{ return index!=0xFFFFFFFFu; }
  bool operator==(const BodyHandle& o)const{ return index==o.index&&gen==o.gen; } bool operator!=(const BodyHandle& o)const{ return !(*this==o); } };
struct JointHandle { uint32_t index=0xFFFFFFFFu, gen=0; bool valid()const{ return index!=0xFFFFFFFFu; } };

enum class BodyType:uint8_t { Static, Kinematic, Dynamic };
enum class ForceMode:uint8_t { Force /*N*/, Acceleration /*m/s^2, ignores mass*/, Impulse /*N*s*/, VelocityChange /*m/s, ignores mass*/ };
enum FreezeFlags:uint8_t { FreezeX=1, FreezeY=2, FreezeZ=4 };
struct PhysicsMaterial { float friction=.5f, restitution=0.f; };   // combined: friction = sqrt(a*b), restitution = max(a,b)

struct BodyDesc {
  BodyType type=BodyType::Dynamic;
  Vec3 position{}; Quat rotation{};                  // pose of the object origin
  ShapeDesc shape;                                   // collider (centre / rotation relative to the origin)
  float mass=1.f; bool useGravity=true; float gravityScale=1.f;
  float linearDamping=0.f, angularDamping=0.05f;     // 1/s
  float quadraticDrag=0.f;                           // air resistance: F = -k |v| v
  Vec3 linearVelocity{}, angularVelocity{};
  uint8_t freezePosition=0, freezeRotation=0;        // FreezeFlags (world axes)
  bool continuous=false;                             // always sweep this body (otherwise only when it moves faster than half its size per step)
  bool allowSleep=true;
  bool isTrigger=false;                              // reports overlaps, never blocks
  uint8_t layer=0;                                   // 0..31
  PhysicsMaterial material;
  uint64_t userData=0;                               // opaque id of the owner (World ObjectId)
};

enum class EventType:uint8_t { CollisionEnter, CollisionStay, CollisionExit, TriggerEnter, TriggerStay, TriggerExit };
const char* toString(EventType);
// Symmetric: both bodies are involved. For trigger events `a` is the trigger volume and `b` the object that entered / stays / left.
struct PhysicsEvent { EventType type=EventType::CollisionEnter; BodyHandle a,b; uint64_t userDataA=0,userDataB=0;
  Vec3 point{}, normal{}; float impulse=0; };      // normal points from a to b (collision events only); impulse = total normal impulse of the step

struct PhysicsSettings {
  Vec3 gravity{0,-9.81f,0};
  float fixedDt=1.f/60.f; int maxStepsPerFrame=8;    // fixed time step; extra frame time beyond maxSteps is dropped (no spiral of death)
  int velocityIterations=10, positionIterations=4;
  float contactMargin=.02f;                           // speculative contact distance
  float linearSlop=.005f, baumgarte=.2f, maxCorrection=.2f;
  float restitutionThreshold=1.f;                     // closing speed below which bodies do not bounce
  float aabbMargin=.1f;                               // fat AABB margin of the broad phase
  float maxLinearSpeed=500.f, maxAngularSpeed=100.f;
  bool sleeping=true; float sleepLinear=.05f, sleepAngular=.1f, sleepTime=.5f;
  bool autoContinuous=true;                           // sweep bodies that would move more than half their size in one step
  float ccdSkin=.002f;
  uint32_t layerMatrix[32];                           // layerMatrix[a] bit b = layers a and b collide
  PhysicsSettings(){ for(auto& m:layerMatrix) m=0xFFFFFFFFu; }
  void setLayerCollision(int a,int b,bool on){ if(a<0||a>31||b<0||b>31) return; if(on){ layerMatrix[a]|=1u<<b; layerMatrix[b]|=1u<<a; } else { layerMatrix[a]&=~(1u<<b); layerMatrix[b]&=~(1u<<a); } }
  bool layersCollide(int a,int b)const{ return (layerMatrix[a&31]>>(b&31))&1u; }
};

struct RayHit { BodyHandle body; Vec3 point{}, normal{0,1,0}; float distance=0; uint64_t userData=0; };
struct ShapeHit { BodyHandle body; SweepHit hit; uint64_t userData=0; };
struct PhysicsStats { uint32_t bodies=0, dynamic=0, awake=0, sleeping=0, pairs=0, contacts=0, steps=0, ccdSweeps=0, joints=0; float lastStepMs=0; };

struct HingeDesc {
  BodyHandle a, b;                                    // both valid (use a static body as the frame of a door)
  Vec3 anchor{}, axis{0,1,0};                         // world space at creation time
  bool limit=false; float lowerRad=0, upperRad=0;     // relative angle limits around `axis` (b relative to a)
  float frictionTorque=0;                             // resists rotation about the axis
  bool collideConnected=false;
};

class PhysicsWorld {
public:
  PhysicsWorld(); ~PhysicsWorld();
  PhysicsWorld(const PhysicsWorld&)=delete; PhysicsWorld& operator=(const PhysicsWorld&)=delete;
  PhysicsSettings settings;
  void setJobSystem(JobSystem* j){ jobs_=j; }

  // ---- bodies ----
  BodyHandle create(const BodyDesc& d,std::string* err=nullptr);     // invalid handle + *err on rejected descriptions (dynamic mesh/plane, bad sizes, NaN...)
  bool destroy(BodyHandle h);                                         // emits the Exit events of everything it still touches
  bool valid(BodyHandle h)const;
  size_t bodyCount()const{ return alive_; }
  void clear();
  uint64_t userData(BodyHandle h)const; BodyType type(BodyHandle h)const;
  // poses (object-origin pose). interpolated(): blend between the previous and the current fixed step with alpha in [0,1].
  bool pose(BodyHandle h,Vec3& pos,Quat& rot)const;
  bool interpolatedPose(BodyHandle h,float alpha,Vec3& pos,Quat& rot)const;
  bool setPose(BodyHandle h,Vec3 pos,Quat rot);                       // teleport (wakes, clears interpolation history, refreshes the broad phase)
  bool moveKinematic(BodyHandle h,Vec3 pos,Quat rot);                 // reach the pose by the end of the next step (velocity is derived, so riders move with it)
  // dynamics
  bool linearVelocity(BodyHandle h,Vec3& v)const; bool angularVelocity(BodyHandle h,Vec3& w)const;
  bool setLinearVelocity(BodyHandle h,Vec3 v); bool setAngularVelocity(BodyHandle h,Vec3 w);
  Vec3 velocityAtPoint(BodyHandle h,Vec3 worldPoint)const;
  bool addForce(BodyHandle h,Vec3 f,ForceMode m=ForceMode::Force);
  bool addTorque(BodyHandle h,Vec3 t,ForceMode m=ForceMode::Force);
  bool addForceAtPoint(BodyHandle h,Vec3 f,Vec3 worldPoint,ForceMode m=ForceMode::Force);   // Force / Impulse only
  bool setMass(BodyHandle h,float mass);                              // recomputes inertia from the shape
  float mass(BodyHandle h)const;
  bool setUseGravity(BodyHandle h,bool g); bool setGravityScale(BodyHandle h,float s);
  bool setDamping(BodyHandle h,float lin,float ang,float quad=0);
  bool setMaterial(BodyHandle h,const PhysicsMaterial& m); bool setLayer(BodyHandle h,int layer); bool setTrigger(BodyHandle h,bool t);
  bool setFreeze(BodyHandle h,uint8_t pos,uint8_t rot); bool setContinuous(BodyHandle h,bool c); bool setAllowSleep(BodyHandle h,bool a);
  bool setType(BodyHandle h,BodyType t);                              // Dynamic <-> Kinematic <-> Static (mesh/plane only Static/Kinematic)
  bool isSleeping(BodyHandle h)const; void wakeUp(BodyHandle h); void sleep(BodyHandle h);
  AABB aabb(BodyHandle h)const;                                       // tight world AABB of the collider
  bool shapeOf(BodyHandle h,ShapeDesc& s,Pose& shapePose)const;       // collider and its current world pose (for debug drawing)

  // ---- simulation ----
  int update(float frameDt);                                          // accumulates time, runs 0..maxStepsPerFrame fixed steps, returns steps run
  void step();                                                        // exactly one fixed step of settings.fixedDt
  float alpha()const{ return alpha_; }                                // interpolation factor for rendering after update()
  const std::vector<PhysicsEvent>& events()const{ return events_; }   // events of the last update(); cleared at the start of the next one
  std::function<void(const PhysicsEvent&)> onEvent;                   // optional, called for every event right after each step
  const PhysicsStats& stats()const{ return stats_; }
  // contacts of the last step involving a body (debug drawing / gameplay)
  struct ContactInfo { BodyHandle other; Vec3 point, normal; float separation, impulse; };   // normal points from the queried body towards `other`
  void contactsOf(BodyHandle h,std::vector<ContactInfo>& out)const;
  template<class F> void forEachContact(F&& fn)const{ for(const Pair& p:pairs_) if(p.m.n&&!p.trigger) for(int i=0;i<p.m.n;i++) fn(p.m.c[i].pA,p.m.c[i].pB,p.m.c[i].normal,p.m.c[i].separation); }

  // ---- queries ----
  bool raycast(const Ray& r,float maxDist,RayHit& hit,uint32_t layerMask=0xFFFFFFFFu,BodyHandle ignore={},bool triggers=false)const;   // dir must be normalised
  bool sweep(const ShapeDesc& s,const Pose& shapePose,Vec3 disp,ShapeHit& out,uint32_t layerMask=0xFFFFFFFFu,BodyHandle ignore={},float skin=.001f,bool triggers=false)const;
  void overlap(const ShapeDesc& s,const Pose& shapePose,std::vector<BodyHandle>& out,uint32_t layerMask=0xFFFFFFFFu,BodyHandle ignore={},bool triggers=false)const;
  bool overlapAny(const ShapeDesc& s,const Pose& shapePose,uint32_t layerMask=0xFFFFFFFFu,BodyHandle ignore={},bool triggers=false)const;

  // ---- joints ----
  JointHandle createHinge(const HingeDesc& d,std::string* err=nullptr);
  bool destroyJoint(JointHandle j);
  float hingeAngle(JointHandle j)const;
  bool jointValid(JointHandle h)const{ return h.index<joints_.size()&&joints_[h.index].alive&&joints_[h.index].gen==h.gen; }
  bool setHingeLimits(JointHandle j,bool enabled,float lower,float upper);

  const DynamicTree& staticTree()const{ return staticTree_; } const DynamicTree& dynamicTree()const{ return dynTree_; }

private:
  struct SB { Vec3 v{}, w{}; float im=0; Mat3 ii=Mat3::zero(); };               // compact per-body solver state (cache friendly)
  struct Row { Vec3 d{}, rnA{}, rnB{}, wA{}, wB{}; float mass=0; };              // one constraint row: direction, r x d, I^-1 (r x d), effective mass
  struct Contact { Vec3 pA,pB,normal; float separation=0; Vec3 lA,lB,nLocalA; float nImp=0,t1Imp=0,t2Imp=0; Row n,t1,t2; float vTarget=0; };
  struct Manifold { Contact c[kMaxContacts]; int n=0; };
  struct Body {
    uint32_t gen=1; bool alive=false; BodyType type=BodyType::Static; ShapeDesc shape; Vec3 pos{}; Quat rot{}; Vec3 prevPos{}; Quat prevRot{};
    Vec3 com{}; Quat shapeRot{};                                       // origin -> centre offset (body frame) and collider rotation
    Vec3 linVel{}, angVel{}, force{}, torque{}; float mass=0,invMass=0; Mat3 invInertiaLocal=Mat3::zero(), invInertiaWorld=Mat3::zero();
    bool useGravity=true; float gravityScale=1,linDamp=0,angDamp=.05f,quadDrag=0; uint8_t freezeP=0,freezeR=0; bool ccd=false,allowSleep=true,trigger=false;
    uint8_t layer=0; PhysicsMaterial mat; uint64_t user=0; bool sleeping=false; float sleepTimer=0; uint32_t island=0; bool hasTarget=false; Vec3 tgtPos{}; Quat tgtRot{};
    int32_t proxy=-1; bool inStatic=true; AABB fat{}; bool moved=false; uint32_t pairCount=0;
    Pose shapePose()const{ return {pos,rot*shapeRot}; }
    Vec3 originPos()const{ return pos-rot.rotate(com); }
  };
  struct Pair { uint32_t a=0,b=0; Manifold m; bool trigger=false; bool touching=false; bool processed=false; float impulse=0; };
  struct Joint { uint32_t gen=1; bool alive=false; uint32_t a=0,b=0; Vec3 lA,lB,axA,axB,refA,refB; bool limit=false; float lo=0,hi=0,fric=0,collide=false;
    Vec3 rA,rB; Mat3 kInv; float impLin[3]={0,0,0}; float impAng[2]={0,0}; float impLimLo=0,impLimHi=0,impFric=0; Vec3 p1,p2,axW; float angMass=0,limMass=0; float angle=0; };

  Body* get(BodyHandle h){ return h.index<bodies_.size()&&bodies_[h.index].alive&&bodies_[h.index].gen==h.gen?&bodies_[h.index]:nullptr; }
  const Body* get(BodyHandle h)const{ return h.index<bodies_.size()&&bodies_[h.index].alive&&bodies_[h.index].gen==h.gen?&bodies_[h.index]:nullptr; }
  BodyHandle handleOf(uint32_t i)const{ return {i,bodies_[i].gen}; }
  void setupMass(Body& b,float mass);
  void updateInertia(Body& b)const;
  AABB tightAABB(const Body& b)const;
  void refreshProxy(uint32_t i,bool force);
  void removeProxy(Body& b);
  bool relevant(const Body& a,const Body& b)const;
  bool isActive(const Body& b)const;
  void updatePairs();
  void removePair(uint32_t idx,bool emit);
  void narrowphase();
  void processPair(Pair& p,float dt)const;
  void emitPairEvents();
  void wakeIsland(uint32_t body);
  void wakeBody(Body& b);
  void integrateVelocities(float dt);
  void prepareContacts(float dt);
  void solveVelocity(float dt);
  void integratePositions(float dt);
  void solvePositions();
  void prepareJoints(float dt); void solveJoints(float dt,bool warm); void applyJointWarm();
  void updateSleeping(float dt);
  void pushEvent(EventType t,const Pair& p);
  void deliver();
  void jobsFor(size_t n,size_t grain,const std::function<void(size_t,size_t)>& fn)const;
  static uint64_t pairKey(uint32_t a,uint32_t b){ return a<b?((uint64_t)a<<32)|b:((uint64_t)b<<32)|a; }

  std::vector<Body> bodies_; std::vector<uint32_t> freeBodies_; size_t alive_=0;
  DynamicTree staticTree_, dynTree_; std::vector<uint32_t> moved_;
  std::vector<Pair> pairs_; std::unordered_map<uint64_t,uint32_t> pairIndex_;
  std::vector<uint32_t> active_;                      // indices of pairs with solver contacts this step
  std::vector<SB> sb_;
  std::vector<Joint> joints_; std::vector<uint32_t> freeJoints_;
  std::vector<PhysicsEvent> events_, stepEvents_;
  std::vector<AABB> tmpBoxes_; std::vector<uint32_t> tmpIdx_; std::vector<float> ccdToi_; std::vector<uint32_t> ccdList_;
  std::unordered_map<uint32_t,std::vector<uint32_t>> sleepIslands_; uint32_t nextIsland_=1;
  std::vector<uint32_t> uf_; std::vector<float> islandMin_; std::vector<uint8_t> islandSleepOk_;
  PhysicsStats stats_; float acc_=0, alpha_=0; JobSystem* jobs_=nullptr; uint64_t stepCounter_=0; size_t delivered_=0; bool inStep_=false;
};
}
