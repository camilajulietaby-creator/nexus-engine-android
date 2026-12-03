#include "CharacterController.h"
#include <algorithm>
namespace nx::phys {
CharacterController::CharacterController(PhysicsWorld& w,const CharacterDesc& d,std::string* err):w_(w),d_(d){
  auto fail=[&](const char* m){ if(err) *err=m; };
  if(!finite3(d.position)||!(d.radius>0)||!(d.height>=2*d.radius)||!(d.skinWidth>=0)||!(d.stepOffset>=0)||!(d.slopeLimitDeg>0&&d.slopeLimitDeg<90)||d.layer>31){ fail("invalid character parameters"); return; }
  shape_.type=ShapeType::Capsule; shape_.radius=d.radius; shape_.height=d.height; cosLimit_=std::cos(d.slopeLimitDeg*kPi/180.f);
  BodyDesc b; b.type=BodyType::Kinematic; b.shape=shape_; b.shape.center={0,d.height*.5f,0}; b.position=d.position; b.layer=d.layer; b.userData=d.userData; b.useGravity=false; b.allowSleep=false; b.material={0.f,0.f};
  body_=w.create(b,err); pos_=d.position; }
CharacterController::~CharacterController(){ if(body_.valid()) w_.destroy(body_); }
Pose CharacterController::poseAt(Vec3 feet)const{ return {feet+Vec3{0,d_.height*.5f,0},Quat{}}; }
void CharacterController::teleport(Vec3 f){ if(!valid()||!finite3(f)) return; pos_=f; w_.setPose(body_,f,Quat{}); st_.velocity={}; st_.grounded=false; probeGround(); }
bool CharacterController::cast(Vec3 from,Vec3 disp,ShapeHit& h)const{
  if(lengthSq(disp)<1e-14f) return false; return w_.sweep(shape_,poseAt(from),disp,h,d_.collisionMask,body_,d_.skinWidth); }

void CharacterController::depenetrate(){                            // push out of geometry that moved into us (platforms, spawned bodies)
  for(int it=0;it<4;it++){ std::vector<BodyHandle> hs; ShapeDesc big=shape_; big.radius+=.001f; w_.overlap(big,poseAt(pos_),hs,d_.collisionMask,body_); if(hs.empty()) return;
    Vec3 push{}; float deepest=0;
    for(BodyHandle h:hs){ ShapeDesc s; Pose p; if(!w_.shapeOf(h,s,p)) continue; ContactSet cs; ShapeRef a{&shape_,poseAt(pos_)},b{&s,p};
      int n=collide(a,b,0.f,cs); for(int i=0;i<n;i++) if(cs.pts[i].separation<-1e-4f&&-cs.pts[i].separation>deepest){ deepest=-cs.pts[i].separation; push=-cs.pts[i].normal*(deepest+1e-3f); } }
    if(deepest<=0) return; pos_=pos_+push; } }

Vec3 CharacterController::slide(Vec3 pos,Vec3 disp,bool horizontal,bool& hitWall,bool& hitCeil,bool& hitFloor,Vec3& floorN,int iterations){
  Vec3 remaining=disp; Vec3 planes[3]; int np=0;
  for(int it=0;it<iterations&&lengthSq(remaining)>1e-10f;it++){
    ShapeHit h; if(!cast(pos,remaining,h)){ pos=pos+remaining; remaining={}; break; }
    float len=length(remaining); pos=pos+remaining*h.hit.toi; Vec3 n=h.hit.normal;
    if(n.y>=cosLimit_){ hitFloor=true; floorN=n; } else if(n.y<-.2f) hitCeil=true; else hitWall=true;
    if(horizontal&&hitWall&&d_.pushPower>0){ const BodyType t=w_.type(h.body); if(t==BodyType::Dynamic){ Vec3 dir=normalize(Vec3{disp.x,0,disp.z}); float m=w_.mass(h.body); Vec3 v; w_.linearVelocity(h.body,v);
        float speed=length(Vec3{disp.x,0,disp.z})*60.f; float along=dot(v,dir); if(along<speed) w_.addForce(h.body,dir*((speed-along)*d_.pushPower*.5f/(1.f+m/20.f)),ForceMode::VelocityChange); } }
    remaining=remaining*(1.f-h.hit.toi); (void)len;
    { bool dup=false; for(int k=0;k<np;k++) if(dot(planes[k],n)>.99f) dup=true; if(!dup&&np<3) planes[np++]=n; }
    // slide along the contact plane; with several planes follow the crease
    Vec3 r=remaining-n*dot(remaining,n);
    const bool wallHit=n.y<cosLimit_&&n.y>-.2f;
    if(horizontal&&wallHit) r.y=0;                                    // never climb a wall; floors / slopes keep their tangent motion
    for(int k=0;k<np-1;k++) if(dot(r,planes[k])<-1e-5f){ Vec3 crease=cross(planes[k],n); float cl=length(crease); if(cl>1e-4f){ crease=crease*(1.f/cl); r=crease*dot(remaining,crease); if(horizontal&&wallHit) r.y=0; } else r={}; }
    remaining=r; }
  return pos; }

bool CharacterController::tryStep(Vec3& pos,Vec3 remaining){
  if(d_.stepOffset<=0) return false; Vec3 horiz{remaining.x,0,remaining.z}; float hl=length(horiz); if(hl<1e-6f) return false;
  Vec3 p=pos; ShapeHit h; float up=d_.stepOffset; if(cast(p,{0,up,0},h)) up=h.hit.toi*up; if(up<.02f) return false; p.y+=up;
  Vec3 target=horiz; float want=std::max(hl,d_.radius*.5f); target=horiz*(want/hl);                              // move at least a bit past the edge
  Vec3 q=p; if(cast(p,target,h)) q=p+target*h.hit.toi; else q=p+target; if(length(Vec3{q.x-p.x,0,q.z-p.z})<.01f) return false;
  Vec3 dn{0,-(up+d_.skinWidth*2.f),0}; if(!cast(q,dn,h)) return false; if(h.hit.normal.y<cosLimit_) return false;
  q=q+dn*h.hit.toi; if(q.y-pos.y>d_.stepOffset+d_.skinWidth*2.f+1e-3f) return false; if(q.y<pos.y-1e-4f&&false) return false;
  pos=q; return true; }

void CharacterController::probeGround(){
  st_.grounded=false; st_.onSteepSlope=false; st_.ground=BodyHandle{}; st_.groundNormal={0,1,0}; st_.slopeDeg=0;
  ShapeHit h; if(!cast(pos_,{0,-(d_.skinWidth+.04f),0},h)) return; float slope=std::acos(clampf(h.hit.normal.y,-1.f,1.f))*180.f/kPi; st_.slopeDeg=slope; st_.ground=h.body;
  if(h.hit.normal.y>=cosLimit_){ st_.grounded=true; st_.groundNormal=h.hit.normal; } else st_.onSteepSlope=true; }

bool CharacterController::jump(float speed){ if(!valid()||!st_.grounded||!std::isfinite(speed)) return false; st_.velocity.y=speed; st_.grounded=false; jumped_=true; return true; }

const CharacterState& CharacterController::move(Vec3 wish,float dt){
  st_.hitWall=st_.hitCeiling=false; st_.moved={}; if(!valid()||!(dt>0)||!std::isfinite(dt)||!finite3(wish)) return st_;
  Vec3 start=pos_; depenetrate();
  const bool wasGrounded=st_.grounded; const float g=w_.settings.gravity.y;
  // vertical velocity: gravity while airborne, glued to the ground otherwise
  if(st_.grounded&&st_.velocity.y<=0&&!jumped_) st_.velocity.y=0; else st_.velocity.y=std::max(st_.velocity.y+g*dt,-d_.maxFallSpeed);
  // platform riding: inherit the velocity of what we stand on
  Vec3 carry{}; if(wasGrounded&&st_.ground.valid()&&w_.type(st_.ground)!=BodyType::Static) carry=w_.velocityAtPoint(st_.ground,pos_)*dt;
  Vec3 horiz{wish.x*dt,0,wish.z*dt}; bool hw=false,hc=false,hf=false; Vec3 fn{0,1,0};
  if(wasGrounded&&lengthSq(horiz)>0){ Vec3 n=st_.groundNormal; Vec3 m=horiz-n*dot(horiz,n); float ml=length(m); if(ml>1e-8f) horiz=m*(length(horiz)/ml); }   // follow the slope
  // horizontal stage (with step climbing)
  Vec3 p=pos_+carry; { ShapeHit h; Vec3 hd=horiz; bool blockedByWall=false;
    if(wasGrounded&&d_.stepOffset>0&&cast(p,{hd.x,0,hd.z},h)){ Vec3 n=h.hit.normal; if(n.y<cosLimit_&&n.y>-.2f) blockedByWall=true; }
    if(blockedByWall){ Vec3 reach=p+Vec3{hd.x,0,hd.z}*h.hit.toi; Vec3 q=reach; Vec3 rest=hd*(1.f-h.hit.toi); if(tryStep(q,rest+Vec3{0,0,0})){ p=q; hw=false; } else p=slide(p,hd,true,hw,hc,hf,fn); }
    else p=slide(p,hd,true,hw,hc,hf,fn); }
  // vertical stage (gravity / jump), may slide down steep slopes
  bool vw=false,vc=false,vf=false; Vec3 vn{0,1,0}; Vec3 vd{0,st_.velocity.y*dt,0};
  Vec3 before=p; p=slide(p,vd,false,vw,vc,vf,vn,3); if(vc&&st_.velocity.y>0) st_.velocity.y=0; if(vf&&st_.velocity.y<0) st_.velocity.y=0;
  (void)before; jumped_=false;
  // stay on the ground when walking down slopes / stairs
  if(wasGrounded&&!vc&&st_.velocity.y<=0&&d_.groundSnapDistance>0){ ShapeHit h; if(cast(p,{0,-d_.groundSnapDistance,0},h)&&h.hit.normal.y>=cosLimit_) p=p+Vec3{0,-d_.groundSnapDistance,0}*h.hit.toi; }
  pos_=p; probeGround();
  if(st_.grounded&&st_.velocity.y<0) st_.velocity.y=0;
  st_.hitWall=hw; st_.hitCeiling=hc||vc; st_.moved=pos_-start; st_.velocity.x=wish.x; st_.velocity.z=wish.z;
  w_.moveKinematic(body_,pos_,Quat{}); return st_; }
}
