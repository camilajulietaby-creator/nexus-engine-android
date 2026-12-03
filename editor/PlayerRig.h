#pragma once
// PlayerRig (Stage 11): drives the object that has a Player component during the editor's Play mode.
//   input  : joystick (move x/y in [-1,1]), jump, camera look (drag), camera mode (first / second / third person)
//   motion : physics CharacterController (collide-and-slide, slopes, steps, jumping, gravity), stepped once per fixed physics step
//   facing : the object's rotation is set every frame (the controller only moves the position); the Animator receives Grounded / GroundSpeed
//            from the animation system because the object owns a physics character. With autoFit the capsule stands on the model's lowest point
//            (the object origin may be anywhere: pelvis, centre, feet); without autoFit the object origin is the feet
//   camera : first person (eyes), third person (orbit behind, shortened by a ray cast so walls do not hide the player), second person
//            (in front of the player looking back at it; the stick turns the body and walks forward = towards the camera)
// Headless and deterministic (no rendering): tested on the host (tests/player_tests.cpp). Main thread only.
#include "../engine/world/World.h"
#include "../engine/physics/ScenePhysics.h"
#include <string>
namespace nx::editor {
class PlayerRig {
public:
  ~PlayerRig(){ stop(); }
  /// Finds the first visible object with a Player component and creates its character in `sp`. false (and *err) when there is none or the controller was rejected.
  bool start(World& w,phys::ScenePhysics& sp,std::string* err=nullptr);
  void stop();                                         // removes the pre-step hook; the character itself dies with sp.stop()
  bool active()const{ return cc_!=nullptr; }
  ObjectId object()const{ return id_; }
  void setMove(float x,float y);                       // stick, x right / y forward, clamped to the unit disc
  void jump(){ jumpReq_=true; }
  void look(float dxPixels,float dyPixels);            // finger drag in points: right = look right, up = look up
  void zoom(float factor);                             // pinch: camera distance in 2nd / 3rd person
  void setMode(PlayerCameraMode m);
  PlayerCameraMode mode()const{ return mode_; }
  PlayerCameraMode cycleMode();                        // third -> first -> second -> third
  void update(float dt);                               // once per frame AFTER the physics update: facing, visibility, camera angles
  Camera camera()const;
  // read-outs for the HUD / tests
  bool grounded()const{ return cc_&&cc_->grounded(); }
  Vec3 feet()const{ return cc_?cc_->position():Vec3{}; }
  float heading()const{ return heading_; }
  float capsuleHeight()const{ return height_; }
  float speedNow()const;                               // horizontal m/s of the last physics step
private:
  void step(float fixedDt);
  float speedFor(float magnitude)const;
  World* w_=nullptr; phys::ScenePhysics* sp_=nullptr; phys::CharacterController* cc_=nullptr; ObjectId id_=0; int preStep_=0;
  float footOff_=0;                                    // height of the object's origin above the model's lowest point (autoFit): the capsule's feet are the MODEL bottom
  PlayerC pc_; PlayerCameraMode mode_=PlayerCameraMode::Third; float height_=1.8f, radius_=.3f;
  float mx_=0, my_=0, heading_=0, camYaw_=0, camPitch_=-.3f, camOffset_=0, distance_=4.f; bool jumpReq_=false; Vec3 wish_{};
};
}
