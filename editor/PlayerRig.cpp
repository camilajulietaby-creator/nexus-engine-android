#include "PlayerRig.h"
#include <algorithm>
#include <cmath>
namespace nx::editor {
namespace {
constexpr float kLookSens=.0045f;                      // radians per point of finger drag
float wrapPi(float a){ while(a>kPi) a-=2*kPi; while(a<-kPi) a+=2*kPi; return a; }
Vec3 headingDir(float yaw){ return {-std::sin(yaw),0.f,-std::cos(yaw)}; }   // same convention as Camera::forward() on the ground plane
}
bool PlayerRig::start(World& w,phys::ScenePhysics& sp,std::string* err){
  stop(); w_=&w; sp_=&sp; id_=0;
  for(ObjectId id:w.allIds()){ const Object* o=w.find(id); if(o&&o->player&&w.effectiveVisible(id)){ id_=id; break; } }
  if(!id_){ if(err) *err="no object with a Player component"; return false; }
  { const Object& o=*w.find(id_); pc_=*o.player; if(o.collider) w.removeComponent(id_,"Collider"); if(o.rigidbody) w.removeComponent(id_,"Rigidbody"); }
  w.refreshTransforms(); Transform wt=w.worldTransform(id_);
  phys::CharacterDesc d;
  if(pc_.autoFit){ AABB b=w.localBounds(id_); const Vec3 sc{std::fabs(wt.scale.x),std::fabs(wt.scale.y),std::fabs(wt.scale.z)};
    float h=(b.max.y-b.min.y)*sc.y, bw=(b.max.x-b.min.x)*sc.x, bd=(b.max.z-b.min.z)*sc.z;
    d.height=std::max(.5f,h); d.radius=std::max(.1f,std::min(std::min(bw,bd)*.4f,d.height*.3f)); 
    footOff_=-b.min.y*sc.y; if(std::fabs(footOff_)>1e-4f){ Transform lo=wt; lo.position.y-=footOff_; w.setWorldTransform(id_,lo); w.refreshTransforms(); } }   // the controller starts at the model's bottom
  else { footOff_=0; d.height=pc_.height; d.radius=std::min(pc_.radius,pc_.height*.45f); }
  d.stepOffset=std::min(pc_.stepOffset,d.height*.4f); d.slopeLimitDeg=pc_.slopeLimitDeg; height_=d.height; radius_=d.radius;
  cc_=sp.addCharacter(id_,d,err); if(!cc_){ w_=nullptr; sp_=nullptr; return false; }
  const Vec3 f=wt.rotation.rotate({0,0,1}); heading_=std::atan2(-f.x,-f.z);          // the model faces +Z (glTF)
  mode_=pc_.camera; distance_=pc_.cameraDistance; camPitch_=-.3f; camOffset_=0; camYaw_=mode_==PlayerCameraMode::Second?heading_+kPi:heading_;
  mx_=my_=0; jumpReq_=false; wish_={};
  preStep_=sp.addPreStep([this](float fixed){ step(fixed); });
  return true;
}
void PlayerRig::stop(){ if(sp_&&preStep_){ sp_->removePreStep(preStep_); } preStep_=0; cc_=nullptr; sp_=nullptr; w_=nullptr; id_=0; }
void PlayerRig::setMove(float x,float y){ if(!std::isfinite(x)||!std::isfinite(y)){ x=y=0; } float l=std::sqrt(x*x+y*y); if(l>1.f){ x/=l; y/=l; } mx_=x; my_=y; }
void PlayerRig::look(float dx,float dy){
  if(!cc_||!std::isfinite(dx)||!std::isfinite(dy)) return;
  const float dYaw=-dx*kLookSens; if(mode_==PlayerCameraMode::Second) camOffset_+=dYaw; else camYaw_+=dYaw;
  const float lim=mode_==PlayerCameraMode::First?1.45f:1.2f; camPitch_=std::max(-lim,std::min(lim,camPitch_-dy*kLookSens));
}
void PlayerRig::zoom(float f){ if(f>0.f&&std::isfinite(f)) distance_=std::max(.8f,std::min(30.f,distance_/f)); }
void PlayerRig::setMode(PlayerCameraMode m){
  if(!cc_||m==mode_) return;
  mode_=m; camOffset_=0; camYaw_=m==PlayerCameraMode::Second?heading_+kPi:heading_; if(m==PlayerCameraMode::First) camPitch_=std::max(-1.2f,std::min(1.2f,camPitch_)); }
PlayerCameraMode PlayerRig::cycleMode(){
  setMode(mode_==PlayerCameraMode::Third?PlayerCameraMode::First:(mode_==PlayerCameraMode::First?PlayerCameraMode::Second:PlayerCameraMode::Third)); return mode_; }
float PlayerRig::speedFor(float m)const{ return m<=.6f?pc_.walkSpeed*(m/.6f):pc_.walkSpeed+(pc_.runSpeed-pc_.walkSpeed)*((m-.6f)/.4f); }
float PlayerRig::speedNow()const{ if(!cc_||!sp_||sp_->fixedDt()<=0.f) return 0.f; Vec3 m=cc_->state().moved; return std::sqrt(m.x*m.x+m.z*m.z)/sp_->fixedDt(); }
void PlayerRig::step(float fixed){
  if(!cc_) return;
  if(jumpReq_){ cc_->jump(pc_.jumpSpeed); jumpReq_=false; }
  cc_->move(wish_,fixed);
}
void PlayerRig::update(float dt){
  if(!cc_||!w_) return;
  const float mag=std::min(1.f,std::sqrt(mx_*mx_+my_*my_)); const bool moving=mag>.05f;
  wish_={};
  if(mode_==PlayerCameraMode::Second){                 // tank controls: stick X turns, stick Y walks forward (towards the camera)
    heading_-=mx_*(pc_.turnSpeedDeg*kPi/180.f)*.5f*dt;
    if(std::fabs(my_)>.05f) wish_=headingDir(heading_)*(speedFor(std::fabs(my_))*(my_>0?1.f:-.6f));
    camYaw_=heading_+kPi+camOffset_;
  } else {                                             // camera relative: the body turns towards the movement (third) or the view (first)
    if(moving){ const Vec3 fh=headingDir(camYaw_), r{std::cos(camYaw_),0.f,-std::sin(camYaw_)}; Vec3 d=fh*my_+r*mx_; const float l=length(d);
      if(l>1e-4f){ d=d*(1.f/l); wish_=d*speedFor(mag);
        if(mode_==PlayerCameraMode::Third){ const float want=std::atan2(-d.x,-d.z), diff=wrapPi(want-heading_), maxStep=(pc_.turnSpeedDeg*kPi/180.f)*dt;
          heading_=wrapPi(heading_+std::max(-maxStep,std::min(maxStep,diff))); } } }
    if(mode_==PlayerCameraMode::First) heading_=camYaw_;
  }
  if(Object* o=w_->find(id_)){ const bool vis=!(mode_==PlayerCameraMode::First&&pc_.hideBodyInFirstPerson); if(o->visible!=vis){ o->visible=vis; w_->touch(); } }
  Transform wt=w_->worldTransform(id_); wt.rotation=Quat::fromAxisAngle({0,1,0},heading_+kPi); wt.position.y+=footOff_; w_->setWorldTransform(id_,wt);   // physics wrote the feet position this frame; the model origin sits footOff_ above it   // model +Z -> heading
}
Camera PlayerRig::camera()const{
  Camera c; c.fovY=(pc_.fovYDeg*kPi/180.f); c.nearZ=.05f; c.farZ=500.f; c.yaw=camYaw_; c.pitch=camPitch_;
  if(!cc_){ return c; }
  const Vec3 feet=cc_->position();
  if(mode_==PlayerCameraMode::First){ c.position=feet+Vec3{0,height_*.92f,0}+headingDir(heading_)*(radius_*.6f); return c; }
  const Vec3 pivot=feet+Vec3{0,height_*.8f,0}, back=c.forward()*-1.f; float dist=distance_;
  if(sp_){ phys::SceneRayHit hit; if(sp_->raycast(Ray{pivot,back},dist+.25f,hit,0xFFFFFFFFu,id_)) dist=std::max(.3f,std::min(dist,hit.distance-.25f)); }
  c.position=pivot+back*dist; return c;
}
}
