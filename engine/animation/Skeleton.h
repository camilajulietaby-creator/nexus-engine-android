#pragma once
// Skeleton (Stage 7): a validated bone hierarchy with a bind pose and inverse bind matrices.
//  - Bones are stored parents-first (a bone's parent always has a smaller index), so global transforms are one linear pass.
//  - Every bone has a unique name and a unique numeric id (the id survives re-ordering / editing, e.g. glTF node index).
//  - The same class describes a humanoid, a quadruped or any creature: nothing in it assumes a proportion or a bone count.
#include "AnimMath.h"
#include <cstdint>
#include <string>
#include <unordered_map>
#include <vector>
namespace nx::anim {
constexpr int kNoBone=-1;
struct BoneXform {                                   // local translation / rotation / scale
  Vec3 t{}; Quat r{}; Vec3 s{1,1,1};
  Mat4 matrix()const{ return Mat4::TRS(t,r,s); }
  static BoneXform fromMatrix(const Mat4& m);        // decomposes (shear is dropped)
};
struct Bone {
  std::string name; int32_t id=0; int parent=kNoBone;
  BoneXform bind;                                    // local bind pose
  Mat4 inverseBind;                                  // inverse of the bind pose in skeleton space (skinning)
};
class Skeleton {
public:
  // Appends a bone. `parent` must be kNoBone or an existing bone index. `id` < 0 = auto (next free). Fails (returns -1, *err set) on duplicate
  // name/id, bad parent or non finite data. `inverseBind == nullptr` computes it from the bind pose chain at the time of the call.
  int addBone(const std::string& name,int parent,const BoneXform& bind,const Mat4* inverseBind=nullptr,int32_t id=-1,std::string* err=nullptr);
  size_t boneCount()const{ return bones_.size(); }
  const Bone& bone(int i)const{ return bones_[(size_t)i]; }
  Bone& boneMutable(int i){ return bones_[(size_t)i]; }
  const std::vector<Bone>& bones()const{ return bones_; }
  int find(const std::string& name)const;            // -1 if missing
  int findById(int32_t id)const;
  int parentOf(int i)const{ return bones_[(size_t)i].parent; }
  const std::vector<int>& childrenOf(int i)const{ return children_[(size_t)i]; }
  const std::vector<int>& roots()const{ return roots_; }
  int depthOf(int i)const;
  bool isDescendant(int bone,int ancestor)const;     // true when `ancestor` is on the parent chain of `bone` (or equal)
  void collectSubtree(int root,std::vector<int>& out)const;
  // Recomputes every inverseBind from the bind pose (the usual state of a rig authored without explicit IBMs).
  void computeInverseBindFromBindPose();
  void bindGlobals(std::vector<Mat4>& out)const;     // skeleton-space matrices of the bind pose
  // Structural validation: parent order, unique ids/names, finite values, invertible IBMs. When `checkBindConsistency` is set it also
  // reports IBMs that are not the inverse of the bind pose chain (legal in glTF, but usually a rig error). Returns true when valid.
  bool validate(std::string* err=nullptr,bool checkBindConsistency=false)const;
  void clear(){ bones_.clear(); children_.clear(); roots_.clear(); byName_.clear(); byId_.clear(); nextId_=0; }
  uint64_t signature()const;                         // hash of names + hierarchy (two skeletons with the same signature can share clips by index)
private:
  std::vector<Bone> bones_; std::vector<std::vector<int>> children_; std::vector<int> roots_;
  std::unordered_map<std::string,int> byName_; std::unordered_map<int32_t,int> byId_; int32_t nextId_=0;
};
}
