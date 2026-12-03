#pragma once
// Stage 9.5: solid tree trunks. Keeps a pool of static capsule bodies (one per trunk) around a focus point (player / camera) so rigid bodies and the character controller
// collide with nearby trees; bodies are created / destroyed as the focus moves (hysteresis, hard cap). Main thread only; the physics world must be running.
#include "VegetationSystem.h"
#include "../physics/ScenePhysics.h"
namespace nx::vegetation {
struct VegetationPhysicsStats { size_t bodies=0, created=0, destroyed=0, capped=0; };
class VegetationPhysics {
public:
  VegetationPhysics(VegetationSystem& v):veg_(v){}
  ~VegetationPhysics(){ clear(); }
  void attach(phys::ScenePhysics* sp){ if(sp!=sp_) clear(); sp_=sp; }
  void update(Vec3 focus);          // call each frame (after VegetationSystem::update); cheap when the focus has not moved
  void clear();                     // destroys every body created here
  float radius=24.f; size_t maxBodies=256; bool enabled=true;
  const VegetationPhysicsStats& stats()const{ return stats_; }
private:
  static uint64_t key(ObjectId l,uint32_t i){ return ((uint64_t)l<<32)^i; }
  VegetationSystem& veg_; phys::ScenePhysics* sp_=nullptr; std::unordered_map<uint64_t,phys::BodyHandle> bodies_; std::unordered_map<uint64_t,Vec3> pos_; VegetationPhysicsStats stats_;
};
}
