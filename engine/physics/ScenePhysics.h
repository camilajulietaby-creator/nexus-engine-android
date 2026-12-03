#pragma once
// ScenePhysics (Stage 6): binds the physics core (PhysicsWorld) to the World's components.
//   Rigidbody + Collider  ->  Dynamic / Kinematic body        Collider only  ->  Static body (or trigger volume)
// It is the *runtime* side of Play mode: start() builds the bodies from the World, update(frameDt) runs the fixed time step with
// render interpolation and writes the resulting poses back into the World (Scene transforms), stop() removes everything it created.
// Restoring the pre-play state of the scene is the caller's job (the Editor snapshots/restores ObjectStates; a game simply does not).
// Rules: Rigidbody and Collider live on the SAME object; one collider per object; Mesh colliders are static/kinematic only;
//        invisible objects (World::effectiveVisible == false) are not simulated; scale is baked into the shape when the body is built
//        (changing the scale at run time rebuilds the body). Dynamic bodies should not be children of other simulated bodies.
// Threading: main thread only (like World). A JobSystem may be supplied to parallelise the step internally.
#include "../render/DebugDraw.h"
#include "../world/World.h"
#include "CharacterController.h"
#include "PhysicsWorld.h"
#include <functional>
#include <memory>
#include <unordered_map>
#include <unordered_set>
namespace nx { class JobSystem; }
namespace nx::phys {

// Event as seen by one object (OnCollisionEnter / Stay / Exit, OnTriggerEnter / Stay / Exit). `self` is the object that receives it.
// Collision events: normal points from self towards other. Trigger events: for the trigger volume `other` is the object that entered; for the
// object that entered `other` is the trigger volume.
struct ObjectEvent { EventType type=EventType::CollisionEnter; ObjectId self=0, other=0; Vec3 point{}, normal{}; float impulse=0; bool isTrigger()const{ return type>=EventType::TriggerEnter; } };
struct SceneRayHit { ObjectId object=0; Vec3 point{}, normal{0,1,0}; float distance=0; };

// Builds a collision shape from a Collider component and the object's world scale (sizes are scaled, see docs/PHYSICS.md). `mesh` is required for Mesh.
bool shapeFromCollider(const ColliderC& c,Vec3 worldScale,std::shared_ptr<const TriMesh> mesh,ShapeDesc& out,std::string* err=nullptr);
// Wireframe of a shape at a world pose (used by the editor gizmos and by ScenePhysics::debugDraw). Mesh shapes draw their triangles when there are at most
// `maxMeshTriangles` of them, otherwise their bounding box.
void drawShape(DebugDraw& dd,const ShapeDesc& s,const Pose& shapePose,Vec3 rgb,float alpha=1.f,float width=1.5f,size_t maxMeshTriangles=1500);

struct DebugOptions { bool contacts=true, sleepingDim=true; size_t maxMeshTriangles=1500; };

class ScenePhysics {
public:
  explicit ScenePhysics(World& world,JobSystem* jobs=nullptr);
  ~ScenePhysics();
  ScenePhysics(const ScenePhysics&)=delete; ScenePhysics& operator=(const ScenePhysics&)=delete;

  // ---- lifecycle ----
  bool start(std::string* firstIssue=nullptr);              // builds the bodies from the World; objects that cannot be simulated are skipped and listed in issues()
  void stop();                                              // destroys every body/joint/character created here. Scene transforms stay as simulated.
  bool running()const{ return running_; }
  void update(float frameDt);                               // accumulates time, runs 0..maxStepsPerFrame fixed steps, writes interpolated poses to the World
  void stepOnce();                                          // exactly one fixed step (pause + single-step in the editor)
  void syncNow();                                           // picks up edits made to the World since the last update (new / removed objects, changed components)
  const std::vector<std::string>& issues()const{ return issues_; }
  // Terrain colliders (Stage 9.4): an object with Terrain + Collider(shape Mesh, no mesh source) collides with the heightfield. The terrain system plugs in here (physics does not
  // depend on it). terrainVersion returns the data version (0 = no terrain data); a changed version rebuilds the body on the next sync, so sculpting during Play is followed.
  std::function<uint64_t(const Object&)> terrainVersion; std::function<std::shared_ptr<const TriMesh>(const Object&,std::string*)> terrainMesh;
  PhysicsWorld& physics(){ return pw_; } const PhysicsWorld& physics()const{ return pw_; }
  World& world(){ return world_; }
  float fixedDt()const{ return pw_.settings.fixedDt; }
  uint64_t stepCount()const{ return steps_; }

  // ---- object <-> body ----
  BodyHandle bodyOf(ObjectId id)const;                      // invalid when the object has no body
  ObjectId objectOf(BodyHandle h)const{ return pw_.valid(h)?(ObjectId)pw_.userData(h):0; }
  size_t bodyCount()const{ return entries_.size(); }

  // ---- Rigidbody API (the C++ face of the component; the C / C# binding wraps exactly these) ----
  bool addForce(ObjectId id,Vec3 f,ForceMode m=ForceMode::Force);
  bool addTorque(ObjectId id,Vec3 t,ForceMode m=ForceMode::Force);
  bool addForceAtPoint(ObjectId id,Vec3 f,Vec3 worldPoint,ForceMode m=ForceMode::Force);
  bool setLinearVelocity(ObjectId id,Vec3 v); bool setAngularVelocity(ObjectId id,Vec3 w);
  bool linearVelocity(ObjectId id,Vec3& v)const; bool angularVelocity(ObjectId id,Vec3& w)const;
  bool setMass(ObjectId id,float mass);                     // also written to the Rigidbody component
  bool wakeUp(ObjectId id); bool isSleeping(ObjectId id)const;
  bool teleport(ObjectId id,Vec3 pos,Quat rot);             // moves the object AND the body (keeps velocity); for kinematic bodies without driving riders
  bool setKinematicTarget(ObjectId id,Vec3 pos,Quat rot);   // kinematic body reaches the pose by the end of the next step (riders move with it)

  // ---- queries (object space) ----
  bool raycast(const Ray& r,float maxDist,SceneRayHit& out,uint32_t layerMask=0xFFFFFFFFu,ObjectId ignore=0,bool triggers=false)const;
  void overlapSphere(Vec3 center,float radius,std::vector<ObjectId>& out,uint32_t layerMask=0xFFFFFFFFu,bool triggers=false)const;
  void overlapBox(Vec3 center,Vec3 halfExtents,Quat rot,std::vector<ObjectId>& out,uint32_t layerMask=0xFFFFFFFFu,bool triggers=false)const;

  // ---- events ----
  // Per-object handlers (the equivalent of the OnCollision*/OnTrigger* callbacks of a script attached to the object). They are called after each
  // fixed step, in event order. Handlers must not destroy World objects directly: use requestDestroy().
  using Handler=std::function<void(const ObjectEvent&)>;
  void setHandler(ObjectId id,Handler h);                   // empty = remove
  std::function<void(const PhysicsEvent&,ObjectId a,ObjectId b)> onEvent;   // global listener (raw events, objects resolved)
  const std::vector<PhysicsEvent>& events()const{ return pw_.events(); }
  void requestDestroy(ObjectId id);                         // destroys the World object (subtree) after the current update
  void defer(std::function<void()> fn);                     // runs after the current step loop (safe place to create / destroy things)
  // Called before every fixed step with the step length (kinematic platforms, scripted forces...). Returns an id for removePreStep().
  int addPreStep(std::function<void(float)> fn); void removePreStep(int id);

  // ---- joints ----
  // Hinge between two objects (a == 0: fixed to the world). anchor/axis are in world space at creation time; the joint survives body rebuilds.
  int createHinge(ObjectId a,ObjectId b,Vec3 worldAnchor,Vec3 worldAxis,bool limit,float lowerRad,float upperRad,float frictionTorque=0.f,std::string* err=nullptr);
  bool destroyHinge(int id); float hingeAngle(int id)const;

  // ---- character controller ----
  // The object's origin is the character's feet. The object must not have a Collider/Rigidbody. move() runs once per fixed step (call it from an
  // addPreStep callback or the game loop); the object's transform follows the (interpolated) character pose.
  CharacterController* addCharacter(ObjectId id,const CharacterDesc& d,std::string* err=nullptr);
  CharacterController* character(ObjectId id);
  bool removeCharacter(ObjectId id);

  // ---- debug drawing ----
  void debugDraw(DebugDraw& dd,const DebugOptions& o=DebugOptions())const;

  // Recent events as strings for the editor console ("CollisionEnter Crate(12) <-> Floor(3)"); newest last, at most 64.
  const std::vector<std::string>& eventLog()const{ return log_; }
  void clearEventLog(){ log_.clear(); }

private:
  struct Entry { BodyHandle h; BodyType type=BodyType::Static; ColliderC col; bool hasRb=false; RigidbodyC rb; Vec3 scale{1,1,1}; std::string meshKey;
                 Vec3 lastPos{}; Quat lastRot{}; uint32_t epoch=0; bool wasSleeping=false, written=false; std::shared_ptr<const TriMesh> mesh;
                 bool kinMoving=false; Vec3 kinFrom{}, kinTo{}; Quat kinQFrom{}, kinQTo{}; };
  struct CharEntry { std::unique_ptr<CharacterController> cc; float height=0; };
  struct HingeSpec { int id=0; ObjectId a=0,b=0; Vec3 anchorA{}, axisA{0,1,0}; bool limit=false; float lo=0,hi=0,fric=0; JointHandle jh; BodyHandle frame; bool alive=true; };   // anchorA/axisA: world space when a==0, else local to a
  bool buildEntry(ObjectId id,const Object& o,const Transform& wt,const Vec3* carryLin,const Vec3* carryAng);
  void destroyEntry(ObjectId id);
  void rescan();
  void applySettings();
  void runStep(int k,int n);
  void writeBack(float alpha);
  void dispatch(const PhysicsEvent& e);
  void flushDeferred();
  void ensureHinges();
  std::shared_ptr<const TriMesh> meshFor(const Object& o,const ColliderC& c,std::string& key,std::string* err); std::string meshKey(const Object& o,const ColliderC& c)const;
  void issue(const std::string& m);
  Entry* entry(ObjectId id){ auto it=entries_.find(id); return it==entries_.end()?nullptr:&it->second; }
  const Entry* entry(ObjectId id)const{ auto it=entries_.find(id); return it==entries_.end()?nullptr:&it->second; }
  std::string nameOf(ObjectId id)const;

  World& world_; PhysicsWorld pw_; bool running_=false; float acc_=0; uint64_t knownRev_=0, steps_=0; uint32_t epoch_=0;
  std::unordered_map<ObjectId,Entry> entries_; std::unordered_map<ObjectId,CharEntry> chars_; std::unordered_map<ObjectId,Handler> handlers_;
  std::unordered_map<std::string,std::shared_ptr<const TriMesh>> meshCache_;
  std::vector<std::function<void()>> deferred_; std::vector<std::pair<int,std::function<void(float)>>> preSteps_; int nextPre_=1;
  std::vector<HingeSpec> hinges_; std::vector<std::string> issues_, log_; std::unordered_set<std::string> issueSet_;
  std::vector<ObjectId> pendingDestroy_; int nextHinge_=1;
};
}
