#pragma once
// AnimationClip (Stage 7): keyframe tracks per bone (translation / rotation / scale), float curves and events.
// Interpolation: Step, Linear (lerp, SLERP for rotations) and CubicSpline (Hermite, glTF semantics). Tracks refer to bones BY NAME, so one clip
// can be bound to any skeleton that has those bones (characters with different proportions share clips; missing bones are ignored).
#include "Pose.h"
#include <map>
#include <memory>
namespace nx::anim {
enum class Interp:uint8_t { Step, Linear, Cubic };
const char* toString(Interp);
// Keyframe times are strictly increasing. Cubic tracks carry one in/out tangent per key (glTF convention: tangents are scaled by dt).
template<class T> struct KeyTrack {
  Interp interp=Interp::Linear; std::vector<float> times; std::vector<T> values, inTan, outTan;
  bool empty()const{ return times.empty(); }
  size_t size()const{ return times.size(); }
  float endTime()const{ return times.empty()?0.f:times.back(); }
};
using Vec3Track=KeyTrack<Vec3>; using QuatTrack=KeyTrack<Quat>; using FloatTrack=KeyTrack<float>;
// `hint` = index of the key interval used by the previous call (makes sequential playback O(1)); updated in place.
Vec3 evalTrack(const Vec3Track& t,float time,uint32_t* hint=nullptr);
Quat evalTrack(const QuatTrack& t,float time,uint32_t* hint=nullptr);
float evalTrack(const FloatTrack& t,float time,uint32_t* hint=nullptr);

struct BoneTrack { std::string bone; Vec3Track translation, scale; QuatTrack rotation; };
struct AnimEvent { float time=0; std::string name; float value=0; };       // time in seconds from the clip start

struct AnimationClip {
  std::string name; float duration=0; float frameRate=30.f;
  bool loop=true;                                  // default looping of players/states that use this clip
  bool rootMotion=true;                            // contributes root motion when the animator has it enabled
  std::vector<BoneTrack> tracks; std::map<std::string,FloatTrack> curves; std::vector<AnimEvent> events;

  float computeDuration()const;                    // last key time over all tracks / curves
  void updateDuration(){ duration=computeDuration(); }
  bool validate(std::string* err=nullptr)const;
  size_t keyframeCount()const;
  bool hasCurve(const std::string& n)const{ return curves.count(n)!=0; }
  float curveValue(const std::string& n,float t,float fallback=0.f)const;
  const BoneTrack* trackFor(const std::string& bone)const;
  BoneTrack& addTrack(const std::string& bone);
  // Convenience builders used by tools and tests.
  void addTranslationKey(const std::string& bone,float t,Vec3 v);
  void addRotationKey(const std::string& bone,float t,Quat q);
  void addScaleKey(const std::string& bone,float t,Vec3 v);
};
// A clip bound to a skeleton: track i writes bone `bone[i]` (-1 = bone not in the skeleton, track skipped). Cheap to keep per character.
struct BoundClip {
  std::shared_ptr<const AnimationClip> clip; std::vector<int> bone; uint64_t skeletonSig=0;
  struct Cache { std::vector<uint32_t> hint; };   // per-player key cursors (3 per track)
  bool valid()const{ return clip!=nullptr; }
};
BoundClip bindClip(std::shared_ptr<const AnimationClip> clip,const Skeleton& s);
// Writes the animated channels at `time` (seconds, clamped to [0,duration]) into `pose`; bones without a track keep their current value.
void sampleClip(const BoundClip& c,float time,Pose& pose,BoundClip::Cache* cache=nullptr);

// ---- root motion ----
struct RootMotionConfig {
  bool enabled=false; int bone=-1;                 // -1 = first root bone of the skeleton
  bool xz=true, y=false, yaw=true;                 // which components are extracted (removed from the pose and reported as motion)
};
struct RootDelta { Vec3 pos{}; float yaw=0; };     // displacement in the skeleton's (character) space and rotation about +Y (radians)
// Cumulative root motion of a clip at an UNWRAPPED normalised phase `ph` (cycles; floor(ph) full loops completed), relative to its first frame.
RootDelta clipRootOffset(const BoundClip& c,int rootBone,float ph,bool loop);
// Removes the extracted components from `pose.local[root]` so the skinned mesh does not move twice. `ref` = root transform at clip start.
void stripRoot(const BoundClip& c,int rootBone,const RootMotionConfig& cfg,Pose& pose);
}
