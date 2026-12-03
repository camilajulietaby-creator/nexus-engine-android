#pragma once
// Pose = one local transform per bone. Blending, additive layering, bone masks, global transforms and skinning palettes.
#include "Skeleton.h"
#include <memory>
namespace nx::anim {
struct Pose {
  std::vector<BoneXform> local;
  void setBind(const Skeleton& s){ local.resize(s.boneCount()); for(size_t i=0;i<local.size();i++) local[i]=s.bone((int)i).bind; }
  size_t size()const{ return local.size(); }
};
// Per-bone weight in [0,1] used by layers (upper / lower body, one arm...). Empty mask = every bone at weight 1.
struct BoneMask {
  std::vector<float> weight;
  bool empty()const{ return weight.empty(); }
  float at(int bone)const{ return weight.empty()?1.f:((size_t)bone<weight.size()?weight[(size_t)bone]:0.f); }
  static BoneMask all(const Skeleton& s,float w=1.f){ BoneMask m; m.weight.assign(s.boneCount(),w); return m; }
  // Weight `w` on the named bones (and their descendants when includeChildren); 0 elsewhere. Unknown names are reported through *missing.
  static BoneMask fromBones(const Skeleton& s,const std::vector<std::string>& names,bool includeChildren=true,float w=1.f,std::vector<std::string>* missing=nullptr);
  void set(const Skeleton& s,const std::string& bone,bool includeChildren,float w);   // overwrite a subtree
  BoneMask inverted()const{ BoneMask o=*this; for(float& v:o.weight) v=1.f-v; return o; }
};
// Result = a*(1-w) + b*w per bone (lerp translation/scale, shortest-path nlerp rotation). Optional per-bone mask scales w.
void blendPoses(Pose& dst,const Pose& a,const Pose& b,float w,const BoneMask* mask=nullptr);
void blendInto(Pose& acc,const Pose& b,float w,const BoneMask* mask=nullptr);        // acc = lerp(acc,b,w)
// Additive layering: delta = (cur relative to ref) applied on top of `base`, scaled by w (and mask).
void addPose(Pose& base,const Pose& cur,const Pose& ref,float w,const BoneMask* mask=nullptr);
// Global (skeleton space) matrices of a pose; `rootMatrix` is multiplied in front of root bones (identity by default).
void computeGlobals(const Skeleton& s,const Pose& p,std::vector<Mat4>& out,const Mat4* rootMatrix=nullptr);
// Skinning palette: palette[i] = global[bone] * inverseBind[bone] for the joint list (identity mapping when `joints` is null).
void computeSkinMatrices(const Skeleton& s,const std::vector<Mat4>& globals,std::vector<Mat4>& palette,const std::vector<int>* joints=nullptr,const std::vector<Mat4>* ibm=nullptr);
// Sanity of a pose (finite, no zero scale). Used by tests and the editor.
bool poseIsFinite(const Pose& p);
}
