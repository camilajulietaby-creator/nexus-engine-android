#pragma once
// Gameplay physics building blocks (Stage 6) on top of ScenePhysics: pickups, physical doors, moving platforms, projectiles.
// These are plain C++ helpers (no scripting runtime exists yet). Each helper registers per-fixed-step callbacks / event handlers on the
// ScenePhysics it is bound to and removes them in its destructor. Full vehicles are out of scope.
#include "ScenePhysics.h"
namespace nx::phys {
struct ProjectileDesc { Vec3 position{}, velocity{}; float radius=.1f, mass=.2f, lifetime=10.f; bool destroyOnHit=true, useGravity=true; int layer=0; std::string name="Projectile"; ObjectId owner=0; };
struct ProjectileHit { ObjectId projectile=0, other=0, owner=0; Vec3 point{}, normal{}; float impulse=0; };

class Gameplay {
public:
  explicit Gameplay(ScenePhysics& sp);
  ~Gameplay();
  Gameplay(const Gameplay&)=delete; Gameplay& operator=(const Gameplay&)=delete;

  // Pickup: `trigger` must be an object with a trigger Collider. When another object enters it (and its layer is in pickerLayerMask) onPickup(picker) runs;
  // if it returns true the pickup is consumed (the object is destroyed when destroyOnPickup). Takes over the trigger object's event handler.
  bool addPickup(ObjectId trigger,std::function<bool(ObjectId picker)> onPickup,uint32_t pickerLayerMask=0xFFFFFFFFu,bool destroyOnPickup=true,std::string* err=nullptr);

  // Physical door: a dynamic body (Rigidbody + Box/Sphere/Capsule Collider) hinged at `hingeWorldPoint` around `axis` (world), limited to [lowerRad, upperRad].
  // Returns a door id (0 on failure). The door swings under forces/impacts; `frictionTorque` makes it settle instead of swinging forever.
  int addDoor(ObjectId door,Vec3 hingeWorldPoint,Vec3 axis,float lowerRad,float upperRad,float frictionTorque=2.f,std::string* err=nullptr);
  bool pushDoor(int doorId,float angularSpeedRadPerSec);       // sets the angular velocity about the hinge axis (opens / closes it)
  float doorAngle(int doorId)const;

  // Moving platform: a Kinematic Rigidbody object follows the waypoints at `speed` m/s (world space), waiting `waitSeconds` at each end/point.
  // pingPong=false loops back to the first point. Characters / bodies standing on it are carried (kinematic velocity).
  bool addPlatform(ObjectId platform,std::vector<Vec3> waypoints,float speed,bool pingPong=true,float waitSeconds=0.f,std::string* err=nullptr);

  // Projectile: creates a World object (sphere MeshRenderer + Rigidbody + sphere Collider with continuous detection), launches it and destroys it after
  // `lifetime` seconds or (destroyOnHit) on its first collision. onHit is called from the event dispatch (do not destroy objects there; use requestDestroy).
  ObjectId spawnProjectile(const ProjectileDesc& d,std::function<void(const ProjectileHit&)> onHit=nullptr,std::string* err=nullptr);
  size_t projectileCount()const{ return proj_.size(); }

private:
  struct Door { int id; ObjectId obj; int hinge; Vec3 axis; };
  struct Platform { ObjectId obj; std::vector<Vec3> wps; float speed, wait, waiting=0; size_t next=1; int dir=1; bool pingPong; Vec3 pos{}; bool init=false; };
  struct Proj { ObjectId id; float life; bool destroyOnHit; ObjectId owner; std::function<void(const ProjectileHit&)> onHit; bool hit=false; };
  void tick(float dt);
  ScenePhysics& sp_; int pre_=0; int nextDoor_=1;
  std::vector<Door> doors_; std::vector<Platform> plats_; std::vector<Proj> proj_; std::vector<ObjectId> handlerObjs_;
};
}
