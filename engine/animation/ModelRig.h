#pragma once
// glTF / GLB -> animation data (Stage 7). Builds, from the Stage 4 ModelData:
//   - a Skeleton with one bone per node that is a skin joint, an animation target, or an ancestor of those (so the full parent chain up to the
//     scene root is kept and global transforms equal the glTF world transforms),
//   - a ClipLibrary (every glTF animation; translation / rotation / scale channels, Step / Linear / CubicSpline samplers),
//   - one SkinBinding per glTF skin (joint -> bone mapping + the file's inverse bind matrices).
// Morph-target weight channels are reported as warnings and skipped (no morph targets in Stage 7).
#include "Animator.h"
#include "../assets/Model.h"
namespace nx::anim {
struct ModelRig {
  std::shared_ptr<Skeleton> skeleton=std::make_shared<Skeleton>(); std::shared_ptr<ClipLibrary> clips=std::make_shared<ClipLibrary>();
  std::vector<SkinBinding> skins;
  std::vector<int> nodeToBone, boneToNode;            // glTF node index <-> bone index (-1 = not a bone)
  std::vector<std::string> warnings;
  bool empty()const{ return skeleton->boneCount()==0; }
};
bool buildModelRig(const ModelData& m,ModelRig& out,std::string* err=nullptr);
// Converts one glTF animation to a clip (bone names taken from `rig.skeleton` through nodeToBone). Channels whose node is not a bone are skipped.
bool buildClip(const ModelData& m,const ModelAnimation& a,const ModelRig& rig,AnimationClip& out,std::string* err=nullptr);
}
