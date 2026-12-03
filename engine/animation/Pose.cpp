#include "Pose.h"
namespace nx::anim {
BoneMask BoneMask::fromBones(const Skeleton& s,const std::vector<std::string>& names,bool kids,float w,std::vector<std::string>* missing){
  BoneMask m; m.weight.assign(s.boneCount(),0.f);
  for(const std::string& n:names){ int b=s.find(n); if(b<0){ if(missing) missing->push_back(n); continue; }
    if(kids){ std::vector<int> sub; s.collectSubtree(b,sub); for(int i:sub) m.weight[(size_t)i]=w; } else m.weight[(size_t)b]=w; }
  return m; }
void BoneMask::set(const Skeleton& s,const std::string& bone,bool kids,float w){
  if(weight.size()!=s.boneCount()) weight.assign(s.boneCount(),empty()?1.f:0.f);
  int b=s.find(bone); if(b<0) return; if(kids){ std::vector<int> sub; s.collectSubtree(b,sub); for(int i:sub) weight[(size_t)i]=w; } else weight[(size_t)b]=w; }
static inline void lerpBone(BoneXform& o,const BoneXform& a,const BoneXform& b,float w){
  o.t=lerp(a.t,b.t,w); o.s=lerp(a.s,b.s,w); o.r=nlerp(a.r,b.r,w); }
void blendPoses(Pose& dst,const Pose& a,const Pose& b,float w,const BoneMask* mask){
  size_t n=std::min(a.local.size(),b.local.size()); dst.local.resize(n);
  for(size_t i=0;i<n;i++){ float k=clamp01(w*(mask&&!mask->empty()?mask->at((int)i):1.f)); lerpBone(dst.local[i],a.local[i],b.local[i],k); } }
void blendInto(Pose& acc,const Pose& b,float w,const BoneMask* mask){
  size_t n=std::min(acc.local.size(),b.local.size());
  for(size_t i=0;i<n;i++){ float k=clamp01(w*(mask&&!mask->empty()?mask->at((int)i):1.f)); if(k<=0) continue; lerpBone(acc.local[i],acc.local[i],b.local[i],k); } }
void addPose(Pose& base,const Pose& cur,const Pose& ref,float w,const BoneMask* mask){
  size_t n=std::min(std::min(base.local.size(),cur.local.size()),ref.local.size());
  for(size_t i=0;i<n;i++){
    float k=clamp01(w*(mask&&!mask->empty()?mask->at((int)i):1.f)); if(k<=0) continue;
    const BoneXform &c=cur.local[i], &r=ref.local[i]; BoneXform& o=base.local[i];
    o.t=o.t+(c.t-r.t)*k;
    Quat delta=(inverse(r.r)*c.r).normalized(); o.r=(o.r*nlerp(Quat{},delta,k)).normalized();
    auto ratio=[](float c_,float r_){ return std::fabs(r_)>1e-8f?c_/r_:1.f; };
    Vec3 q{ratio(c.s.x,r.s.x),ratio(c.s.y,r.s.y),ratio(c.s.z,r.s.z)}; o.s=mulv(o.s,lerp(Vec3{1,1,1},q,k)); }
}
void computeGlobals(const Skeleton& s,const Pose& p,std::vector<Mat4>& out,const Mat4* root){
  size_t n=s.boneCount(); out.resize(n);
  for(size_t i=0;i<n;i++){ Mat4 m=(i<p.local.size()?p.local[i]:s.bone((int)i).bind).matrix(); int par=s.parentOf((int)i);
    out[i]=par==kNoBone?(root?(*root)*m:m):out[(size_t)par]*m; } }
void computeSkinMatrices(const Skeleton& s,const std::vector<Mat4>& g,std::vector<Mat4>& pal,const std::vector<int>* joints,const std::vector<Mat4>* ibm){
  size_t n=joints?joints->size():s.boneCount(); pal.resize(n);
  for(size_t j=0;j<n;j++){ int b=joints?(*joints)[j]:(int)j; const Mat4& I=ibm?(*ibm)[j]:s.bone(b).inverseBind; pal[j]=g[(size_t)b]*I; } }
bool poseIsFinite(const Pose& p){ for(const BoneXform& b:p.local){ if(!finite(b.t)||!finite(b.r)||!finite(b.s)) return false; } return true; }
}
