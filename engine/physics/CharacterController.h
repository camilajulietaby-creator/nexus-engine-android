#pragma once
// Kinematic capsule character controller ("collide and slide"): ground detection, walking with slope following, steep-slope sliding,
// step climbing, jumping and falling, moving-platform riding, and pushing dynamic bodies. Built only on PhysicsWorld shape sweeps.
// The character is a Kinematic body (so dynamic bodies collide with it and riders feel its velocity). Call move() once per fixed step.
#include "PhysicsWorld.h"
namespace nx::phys {
struct CharacterDesc {
  Vec3 position{};                 // feet position
  float radius=.3f, height=1.8f;   // capsule (height includes the caps)
  float stepOffset=.35f;           // maximum step height that is climbed automatically (0 = off)
  float slopeLimitDeg=45.f;        // steeper surfaces are not walkable (the character slides down them)
  float skinWidth=.02f;            // gap kept to surfaces
  float groundSnapDistance=.3f;    // stay glued to the ground when walking down slopes / stairs
  float maxFallSpeed=60.f;
  float pushPower=1.f;             // 0 = do not push dynamic bodies
  uint8_t layer=0; uint32_t collisionMask=0xFFFFFFFFu;
  uint64_t userData=0;
};
struct CharacterState {
  bool grounded=false, hitWall=false, hitCeiling=false, onSteepSlope=false;
  Vec3 groundNormal{0,1,0}; float slopeDeg=0; BodyHandle ground; Vec3 velocity{};   // velocity: vertical component integrates gravity / jumps
  Vec3 moved{};                    // displacement actually performed by the last move()
};
class CharacterController {
public:
  CharacterController(PhysicsWorld& w,const CharacterDesc& d,std::string* err=nullptr);
  ~CharacterController();
  CharacterController(const CharacterController&)=delete; CharacterController& operator=(const CharacterController&)=delete;
  bool valid()const{ return body_.valid(); }
  BodyHandle body()const{ return body_; }
  Vec3 position()const{ return pos_; }                              // feet
  void teleport(Vec3 feet);
  const CharacterState& state()const{ return st_; }
  bool grounded()const{ return st_.grounded; }
  // Moves with the desired horizontal velocity (x,z in m/s, y ignored) for dt seconds, applying gravity and the current vertical velocity.
  const CharacterState& move(Vec3 wishVelocity,float dt);
  bool jump(float speed);                                            // only when grounded; returns whether the jump started
  void setVerticalVelocity(float v){ st_.velocity.y=v; }
  const CharacterDesc& desc()const{ return d_; }
private:
  bool cast(Vec3 from,Vec3 disp,ShapeHit& h)const;
  Vec3 slide(Vec3 from,Vec3 disp,bool horizontal,bool& hitWall,bool& hitCeil,bool& hitFloor,Vec3& floorN,int iterations=4);
  bool tryStep(Vec3& pos,Vec3 remaining);
  void depenetrate();
  void probeGround();
  Pose poseAt(Vec3 feet)const;
  PhysicsWorld& w_; CharacterDesc d_; BodyHandle body_; Vec3 pos_{}; CharacterState st_; ShapeDesc shape_; float cosLimit_=.7f; bool jumped_=false;
};
}
