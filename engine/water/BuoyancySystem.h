#pragma once
// Stage 9.4 buoyancy: objects with Rigidbody + Collider + Buoyancy float on Water bodies. Per fixed physics step, a grid of sample points (the component's local box) is
// tested against the wave surface; every submerged point pushes up with fluidDensity * g * (volume / points) * submergence (Archimedes), applied AT the point so waves tilt the
// object. volume = mass / density. Water drag scales with the submerged fraction. Registered as a ScenePhysics pre-step: attach() on Play start, detach() on stop.
#include "../physics/ScenePhysics.h"
#include "WaterSystem.h"
namespace nx::water {
struct BuoyancyStats { size_t bodies=0, submerged=0; float maxSubmergence=0; double lastForceY=0; };
class BuoyancySystem {
public:
  explicit BuoyancySystem(World& w,WaterSystem* water=nullptr):w_(w),water_(water){}
  ~BuoyancySystem(){ detach(); }
  void setWater(WaterSystem* w){ water_=w; }
  void attach(phys::ScenePhysics& sp);              // registers the pre-step (replaces a previous attach)
  void detach();
  // Submerged fraction 0..1 of the object (sample points under the surface). Public for scripting / tests; does not apply forces.
  bool submergence(ObjectId id,float& fraction)const;
  const BuoyancyStats& stats()const{ return stats_; }
private:
  void step(float dt);
  World& w_; WaterSystem* water_; phys::ScenePhysics* sp_=nullptr; int pre_=0; BuoyancyStats stats_;
};
}
