#include "AnimationClip.h"
#include <algorithm>
namespace nx::anim {
const char* toString(Interp i){ switch(i){ case Interp::Step: return "step"; case Interp::Linear: return "linear"; default: return "cubic"; } }

// index k such that times[k] <= t < times[k+1] (k in [0,n-2]); t is already clamped to [times.front,times.back].
static size_t findKey(const std::vector<float>& ts,float t,uint32_t* hint){
  size_t n=ts.size(); if(n<2) return 0;
  if(hint){ size_t h=*hint; if(h+1<n&&ts[h]<=t&&t<ts[h+1]) return h; if(h+2<n&&ts[h+1]<=t&&t<ts[h+2]){ *hint=(uint32_t)(h+1); return h+1; } }
  size_t k=(size_t)(std::upper_bound(ts.begin(),ts.end(),t)-ts.begin()); k=k==0?0:k-1; if(k>n-2) k=n-2; if(hint) *hint=(uint32_t)k; return k; }
static inline void hermite(float s,float& h00,float& h10,float& h01,float& h11){
  float s2=s*s,s3=s2*s; h00=2*s3-3*s2+1; h10=s3-2*s2+s; h01=-2*s3+3*s2; h11=s3-s2; }
Vec3 evalTrack(const Vec3Track& tr,float t,uint32_t* hint){
  size_t n=tr.times.size(); if(n==0) return {}; if(n==1||t<=tr.times.front()) return tr.values.front(); if(t>=tr.times.back()) return tr.values.back();
  size_t k=findKey(tr.times,t,hint); float t0=tr.times[k],t1=tr.times[k+1],dt=t1-t0,s=(t-t0)/dt; const Vec3 &a=tr.values[k],&b=tr.values[k+1];
  switch(tr.interp){
    case Interp::Step: return a;
    case Interp::Linear: return lerp(a,b,s);
    default: { if(tr.outTan.size()!=n||tr.inTan.size()!=n) return lerp(a,b,s); float h00,h10,h01,h11; hermite(s,h00,h10,h01,h11);
      return a*h00+tr.outTan[k]*(h10*dt)+b*h01+tr.inTan[k+1]*(h11*dt); } } }
Quat evalTrack(const QuatTrack& tr,float t,uint32_t* hint){
  size_t n=tr.times.size(); if(n==0) return {}; if(n==1||t<=tr.times.front()) return tr.values.front(); if(t>=tr.times.back()) return tr.values.back();
  size_t k=findKey(tr.times,t,hint); float t0=tr.times[k],t1=tr.times[k+1],dt=t1-t0,s=(t-t0)/dt; const Quat &a=tr.values[k],&b0=tr.values[k+1];
  switch(tr.interp){
    case Interp::Step: return a;
    case Interp::Linear: return slerp(a,b0,s);
    default: { if(tr.outTan.size()!=n||tr.inTan.size()!=n) return slerp(a,b0,s); float h00,h10,h01,h11; hermite(s,h00,h10,h01,h11);
      Quat b=b0; if(dot(a,b)<0) b=neg(b);                                // keep both keys in one hemisphere
      const Quat &o=tr.outTan[k],&i=tr.inTan[k+1];
      Quat r{a.x*h00+o.x*h10*dt+b.x*h01+i.x*h11*dt, a.y*h00+o.y*h10*dt+b.y*h01+i.y*h11*dt, a.z*h00+o.z*h10*dt+b.z*h01+i.z*h11*dt, a.w*h00+o.w*h10*dt+b.w*h01+i.w*h11*dt};
      return r.normalized(); } } }
float evalTrack(const FloatTrack& tr,float t,uint32_t* hint){
  size_t n=tr.times.size(); if(n==0) return 0; if(n==1||t<=tr.times.front()) return tr.values.front(); if(t>=tr.times.back()) return tr.values.back();
  size_t k=findKey(tr.times,t,hint); float t0=tr.times[k],t1=tr.times[k+1],dt=t1-t0,s=(t-t0)/dt; float a=tr.values[k],b=tr.values[k+1];
  switch(tr.interp){
    case Interp::Step: return a;
    case Interp::Linear: return a+(b-a)*s;
    default: { if(tr.outTan.size()!=n||tr.inTan.size()!=n) return a+(b-a)*s; float h00,h10,h01,h11; hermite(s,h00,h10,h01,h11);
      return a*h00+tr.outTan[k]*h10*dt+b*h01+tr.inTan[k+1]*h11*dt; } } }

float AnimationClip::computeDuration()const{
  float d=0; for(const BoneTrack& t:tracks){ d=std::max(d,t.translation.endTime()); d=std::max(d,t.rotation.endTime()); d=std::max(d,t.scale.endTime()); }
  for(auto& kv:curves) d=std::max(d,kv.second.endTime()); return d; }
size_t AnimationClip::keyframeCount()const{ size_t n=0; for(const BoneTrack& t:tracks) n+=t.translation.size()+t.rotation.size()+t.scale.size(); for(auto& kv:curves) n+=kv.second.size(); return n; }
float AnimationClip::curveValue(const std::string& n,float t,float fb)const{ auto it=curves.find(n); return it==curves.end()||it->second.empty()?fb:evalTrack(it->second,t); }
const BoneTrack* AnimationClip::trackFor(const std::string& b)const{ for(const BoneTrack& t:tracks) if(t.bone==b) return &t; return nullptr; }
BoneTrack& AnimationClip::addTrack(const std::string& b){ for(BoneTrack& t:tracks) if(t.bone==b) return t; tracks.push_back({}); tracks.back().bone=b; return tracks.back(); }
void AnimationClip::addTranslationKey(const std::string& b,float t,Vec3 v){ auto& k=addTrack(b).translation; k.times.push_back(t); k.values.push_back(v); }
void AnimationClip::addRotationKey(const std::string& b,float t,Quat q){ auto& k=addTrack(b).rotation; k.times.push_back(t); k.values.push_back(q.normalized()); }
void AnimationClip::addScaleKey(const std::string& b,float t,Vec3 v){ auto& k=addTrack(b).scale; k.times.push_back(t); k.values.push_back(v); }
template<class T,class F> static bool checkTrack(const KeyTrack<T>& k,const std::string& what,std::string* err,F fin){
  auto bad=[&](const std::string& m){ if(err) *err=what+": "+m; return false; };
  if(k.times.size()!=k.values.size()) return bad("times/values size mismatch");
  for(size_t i=0;i<k.times.size();i++){ if(!std::isfinite(k.times[i])||k.times[i]<0) return bad("invalid key time"); if(i&&k.times[i]<=k.times[i-1]) return bad("key times are not strictly increasing"); if(!fin(k.values[i])) return bad("non-finite value"); }
  if(k.interp==Interp::Cubic&&!k.times.empty()&&(k.inTan.size()!=k.times.size()||k.outTan.size()!=k.times.size())) return bad("cubic track without tangents");
  return true; }
bool AnimationClip::validate(std::string* err)const{
  if(!(duration>=0)||!std::isfinite(duration)){ if(err) *err="invalid duration"; return false; }
  for(const BoneTrack& t:tracks){ std::string w="clip '"+name+"' bone '"+t.bone+"'";
    if(t.bone.empty()){ if(err) *err="clip '"+name+"': track without bone name"; return false; }
    if(!checkTrack(t.translation,w+" translation",err,[](Vec3 v){ return finite(v); })) return false;
    if(!checkTrack(t.rotation,w+" rotation",err,[](const Quat& q){ return finite(q); })) return false;
    if(!checkTrack(t.scale,w+" scale",err,[](Vec3 v){ return finite(v); })) return false; }
  for(auto& kv:curves) if(!checkTrack(kv.second,"clip '"+name+"' curve '"+kv.first+"'",err,[](float v){ return std::isfinite(v); })) return false;
  return true; }

BoundClip bindClip(std::shared_ptr<const AnimationClip> clip,const Skeleton& s){
  BoundClip b; b.skeletonSig=s.signature(); if(!clip) return b; b.clip=std::move(clip); b.bone.reserve(b.clip->tracks.size());
  for(const BoneTrack& t:b.clip->tracks) b.bone.push_back(s.find(t.bone)); return b; }
void sampleClip(const BoundClip& c,float time,Pose& pose,BoundClip::Cache* cache){
  if(!c.clip) return; const AnimationClip& cl=*c.clip; if(cache&&cache->hint.size()!=cl.tracks.size()*3) cache->hint.assign(cl.tracks.size()*3,0);
  time=std::max(0.f,std::min(time,cl.duration));
  for(size_t i=0;i<cl.tracks.size();i++){ int b=c.bone[i]; if(b<0||(size_t)b>=pose.local.size()) continue; const BoneTrack& t=cl.tracks[i]; BoneXform& x=pose.local[(size_t)b];
    uint32_t* h=cache?&cache->hint[i*3]:nullptr;
    if(!t.translation.empty()) x.t=evalTrack(t.translation,time,h);
    if(!t.rotation.empty()) x.r=evalTrack(t.rotation,time,h?h+1:nullptr);
    if(!t.scale.empty()) x.s=evalTrack(t.scale,time,h?h+2:nullptr); } }

// ---- root motion ----
static bool rootSample(const BoundClip& c,int rootBone,float t,Vec3& pos,float& yaw){
  const AnimationClip& cl=*c.clip; for(size_t i=0;i<cl.tracks.size();i++){ if(c.bone[i]!=rootBone) continue; const BoneTrack& tr=cl.tracks[i];
    pos=tr.translation.empty()?Vec3{}:evalTrack(tr.translation,t); yaw=tr.rotation.empty()?0.f:yawOf(evalTrack(tr.rotation,t)); return true; } return false; }
RootDelta clipRootOffset(const BoundClip& c,int rootBone,float ph,bool loop){
  RootDelta d; if(!c.clip||rootBone<0||c.clip->duration<=0) return d; const float dur=c.clip->duration;
  Vec3 p0,p1,pe; float y0=0,y1=0,ye=0; if(!rootSample(c,rootBone,0,p0,y0)) return d;
  float cycles=0,fr=ph; if(loop){ cycles=std::floor(ph); fr=ph-cycles; } else fr=std::max(0.f,std::min(1.f,ph));
  rootSample(c,rootBone,fr*dur,p1,y1); rootSample(c,rootBone,dur,pe,ye);
  Vec3 full=pe-p0; float fullYaw=ye-y0; while(fullYaw>kPi) fullYaw-=2*kPi; while(fullYaw<-kPi) fullYaw+=2*kPi;
  float dy=y1-y0; while(dy>kPi) dy-=2*kPi; while(dy<-kPi) dy+=2*kPi;
  d.pos=full*cycles+(p1-p0); d.yaw=fullYaw*cycles+dy; return d; }
void stripRoot(const BoundClip& c,int rootBone,const RootMotionConfig& cfg,Pose& pose){
  if(!c.clip||rootBone<0||(size_t)rootBone>=pose.local.size()) return; Vec3 p0; float y0; if(!rootSample(c,rootBone,0,p0,y0)) return;
  BoneXform& x=pose.local[(size_t)rootBone];
  if(cfg.xz){ x.t.x=p0.x; x.t.z=p0.z; } if(cfg.y) x.t.y=p0.y;
  bool hasRot=false; for(size_t i=0;i<c.clip->tracks.size();i++) if(c.bone[i]==rootBone&&!c.clip->tracks[i].rotation.empty()) hasRot=true;
  if(cfg.yaw&&hasRot){ float cur=yawOf(x.r); x.r=(yawQuat(y0-cur)*x.r).normalized(); } }
}
