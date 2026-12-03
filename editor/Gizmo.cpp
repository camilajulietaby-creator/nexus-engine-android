#include "Gizmo.h"
namespace nx::editor {
bool closestOnLine(Vec3 o,Vec3 a,const Ray& r,float& u){
  Vec3 w=o-r.origin; float b=dot(a,r.dir), d=dot(a,w), e=dot(r.dir,w); float den=1.f-b*b;
  if(std::fabs(den)<1e-6f) return false;
  u=(b*e-d)/den; return true; }
bool rayPlane(const Ray& r,Vec3 p,Vec3 n,Vec3& hit,float* tOut){
  float den=dot(n,r.dir); if(std::fabs(den)<1e-6f) return false; float t=dot(n,p-r.origin)/den; if(t<0) return false;
  hit=r.origin+r.dir*t; if(tOut)*tOut=t; return true; }
// distance between a ray (t>=0) and a segment [a,b]; also returns the ray parameter of the closest approach
static float rayToSegment(const Ray& r,Vec3 a,Vec3 b,float& tRay){
  Vec3 d=b-a; float len=length(d); if(len<1e-9f){ Vec3 w=a-r.origin; tRay=std::max(0.f,dot(w,r.dir)); return length(r.origin+r.dir*tRay-a); }
  d=d*(1.f/len); float u=0; if(!closestOnLine(a,d,r,u)){ u=0; }
  u=std::max(0.f,std::min(len,u)); Vec3 p=a+d*u; Vec3 w=p-r.origin; tRay=std::max(0.f,dot(w,r.dir)); return length(r.origin+r.dir*tRay-p); }
Handle Gizmo::hitTest(const Ray& ray,Vec3 eye,float fovY,float vpH,float pickPx)const{
  if(tool_==Tool::Select) return Handle::None;
  float S=worldSize(eye,fovY), d=length(origin_-eye); float tol=pickPx*(2.f*d*std::tan(fovY*.5f)/std::max(1.f,vpH));
  Handle best=Handle::None; float bestT=1e30f;
  auto consider=[&](Handle h,float t){ if(t<bestT){ bestT=t; best=h; } };
  if(tool_==Tool::Scale){ float t; if(rayToSegment(ray,origin_,origin_,t)<tol*.9f) return Handle::Uniform; }
  if(tool_==Tool::Move||tool_==Tool::Scale){
    const Handle ah[3]={Handle::X,Handle::Y,Handle::Z};
    for(int k=0;k<3;k++){ float t; if(rayToSegment(ray,origin_,origin_+axis(k)*S,t)<tol) consider(ah[k],t); } }
  else if(tool_==Tool::Rotate){
    const Handle ah[3]={Handle::X,Handle::Y,Handle::Z};
    for(int k=0;k<3;k++){ Vec3 hit; float t; if(!rayPlane(ray,origin_,axis(k),hit,&t)) continue;
      if(std::fabs(length(hit-origin_)-S)<tol) consider(ah[k],t); } }
  if(tool_==Tool::Move&&best==Handle::None){                                              // plane handles only when no axis is under the finger
    const Handle ph[3]={Handle::YZ,Handle::XZ,Handle::XY}; const int ia[3]={1,0,0}, ib[3]={2,2,1}, nrm[3]={0,1,2};
    for(int k=0;k<3;k++){ Vec3 hit; float t; if(!rayPlane(ray,origin_,axis(nrm[k]),hit,&t)) continue;
      Vec3 l=hit-origin_; float a=dot(l,axis(ia[k]))/S, b=dot(l,axis(ib[k]))/S; if(a>.2f&&a<.55f&&b>.2f&&b<.55f) consider(ph[k],t); }
  }
  return best; }
static int axisIndex(Handle h){ return h==Handle::X?0:(h==Handle::Y?1:(h==Handle::Z?2:-1)); }
static int planeNormalIndex(Handle h){ return h==Handle::YZ?0:(h==Handle::XZ?1:(h==Handle::XY?2:-1)); }
void Gizmo::begin(Handle h,const Ray& ray,Vec3 eye){
  active_=h; viewDir_=normalize(origin_-eye); startU_=0; startPoint_=origin_;
  int ai=axisIndex(h), pi=planeNormalIndex(h);
  if(tool_==Tool::Rotate&&ai>=0){ Vec3 hit; if(rayPlane(ray,origin_,axis(ai),hit)) startPoint_=hit; }
  else if(ai>=0){ closestOnLine(origin_,axis(ai),ray,startU_); }
  else if(pi>=0){ Vec3 hit; if(rayPlane(ray,origin_,axis(pi),hit)) startPoint_=hit; }
  else if(h==Handle::Uniform){ Vec3 hit; if(rayPlane(ray,origin_,viewDir_,hit)) startPoint_=hit; }
}
static float snapTo(float v,float step){ return step>1e-6f?std::round(v/step)*step:v; }
GizmoDelta Gizmo::drag(const Ray& ray,const SnapSettings& sn)const{
  GizmoDelta out; if(active_==Handle::None) return out; out.active=true;
  int ai=axisIndex(active_), pi=planeNormalIndex(active_);
  if(tool_==Tool::Move){
    if(ai>=0){ float u; if(closestOnLine(origin_,axis(ai),ray,u)){ float du=u-startU_; if(sn.enabled) du=snapTo(du,sn.move); out.move=axis(ai)*du; } }
    else if(pi>=0){ Vec3 hit; if(rayPlane(ray,origin_,axis(pi),hit)){ Vec3 d=hit-startPoint_;
      if(sn.enabled){ int a=pi==0?1:0, b=pi==2?1:2; out.move=axis(a)*snapTo(dot(d,axis(a)),sn.move)+axis(b)*snapTo(dot(d,axis(b)),sn.move); } else out.move=d; } }
  } else if(tool_==Tool::Rotate&&ai>=0){
    Vec3 n=axis(ai), hit; if(rayPlane(ray,origin_,n,hit)){ Vec3 v0=startPoint_-origin_, v1=hit-origin_;
      if(length(v0)>1e-6f&&length(v1)>1e-6f){ v0=normalize(v0); v1=normalize(v1); float a=std::atan2(dot(n,cross(v0,v1)),dot(v0,v1));
        if(sn.enabled) a=snapTo(a,sn.rotateDeg*kPi/180.f);
        out.angle=a; out.axis=n; } }
  } else if(tool_==Tool::Scale){
    if(ai>=0){ float u; if(closestOnLine(origin_,axis(ai),ray,u)&&std::fabs(startU_)>1e-4f){ float f=std::max(.01f,std::min(100.f,u/startU_));
      if(sn.enabled) f=std::max(.01f,snapTo(f,sn.scale));
      float* s=&out.scale.x; s[ai]=f; } }
    else if(active_==Handle::Uniform){ Vec3 hit; if(rayPlane(ray,origin_,viewDir_,hit)){ float l0=length(startPoint_-origin_);
      float f=l0>1e-5f?length(hit-origin_)/l0:1.f; f=std::max(.01f,std::min(100.f,f)); if(sn.enabled) f=std::max(.01f,snapTo(f,sn.scale)); out.scale={f,f,f}; } }
  }
  return out;
}
void Gizmo::draw(DebugDraw& dd,Vec3 eye,float fovY,Handle hl)const{
  if(tool_==Tool::Select) return;
  float S=worldSize(eye,fovY); const Vec3 col[3]={{1,.25f,.25f},{.3f,1,.3f},{.35f,.5f,1}}; const Handle ah[3]={Handle::X,Handle::Y,Handle::Z};
  const Vec3 yellow{1,.9f,.2f}; const float W=3.f;
  for(int k=0;k<3;k++){
    Vec3 c=hl==ah[k]?yellow:col[k]; Vec3 a=axis(k);
    if(tool_==Tool::Move||tool_==Tool::Scale){
      dd.line(origin_,origin_+a*S,c,1.f,W); Vec3 tip=origin_+a*S; Vec3 u=axis((k+1)%3), v=axis((k+2)%3); float h=S*.06f;
      if(tool_==Tool::Move){ Vec3 b=tip-a*(S*.16f); for(int i=0;i<4;i++){ float ang=i*kPi/2; Vec3 p=b+(u*std::cos(ang)+v*std::sin(ang))*h; dd.line(tip,p,c,1.f,W); } }
      else {
        dd.box({{-h,-h,-h},{h,h,h}},Mat4::TRS(tip,orient_,{1,1,1}),c,1.f,2.f); }
    } else {
      Vec3 u=axis((k+1)%3), v=axis((k+2)%3); const int N=48; Vec3 prev=origin_+u*S;
      for(int i=1;i<=N;i++){ float ang=2.f*kPi*i/N; Vec3 p=origin_+(u*std::cos(ang)+v*std::sin(ang))*S; dd.line(prev,p,c,1.f,W); prev=p; }
    }
  }
  if(tool_==Tool::Move){
    const Handle ph[3]={Handle::YZ,Handle::XZ,Handle::XY}; const int ia[3]={1,0,0}, ib[3]={2,2,1};
    for(int k=0;k<3;k++){ Vec3 c=hl==ph[k]?yellow:col[k]; Vec3 A=axis(ia[k]), B=axis(ib[k]);
      Vec3 p0=origin_+A*(S*.2f)+B*(S*.2f), p1=origin_+A*(S*.55f)+B*(S*.2f), p2=origin_+A*(S*.55f)+B*(S*.55f), p3=origin_+A*(S*.2f)+B*(S*.55f);
      dd.line(p0,p1,c,.9f,2.f); dd.line(p1,p2,c,.9f,2.f); dd.line(p2,p3,c,.9f,2.f); dd.line(p3,p0,c,.9f,2.f); }
  }
  if(tool_==Tool::Scale){ float h=S*.07f; Vec3 c=hl==Handle::Uniform?yellow:Vec3{.9f,.9f,.9f}; dd.box({{-h,-h,-h},{h,h,h}},Mat4::TRS(origin_,orient_,{1,1,1}),c,1.f,2.f); }
}
}
