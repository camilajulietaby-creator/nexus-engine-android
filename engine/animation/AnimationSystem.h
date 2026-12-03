#pragma once
// AnimationSystem (Stage 7): runs the Animator components of a World.
//   for every object with Animator + Model:  resolves the rig (skeleton / clips / skins) from the imported glTF, owns one nx::anim::Animator,
//   advances it, writes the result to the engine:  GPU skinning  -> Renderer::setSkinPalette (palette = global * inverseBind per joint)
//                                                  CPU skinning  -> skinMesh() into a dynamic mesh (device without GPU skinning, > 256 joints, or Animator.gpuSkinning off)
//                                                  bone entities -> Scene node transforms (attachment sockets, animated non-skinned nodes)
//                                                  root motion   -> the object's transform, or the physics CharacterController (never both)
// Frame order:  animation.update(dt)  ->  physics.update(dt)  ->  world.sync()/refreshTransforms()  ->  renderer.render()
// Culling: an invisible object, or one outside the (margin-expanded) view frustum whose shadows cannot reach the view, advances time, state machines,
// events and root motion but skips pose evaluation, skinning and uploads (Animator::update(dt,false)). The renderer additionally uploads palettes only for
// skinned drawables that are visible or cast visible shadows.
// Threading: main thread only; with a JobSystem the per-character evaluation (animator update, matrices, CPU skinning) runs in parallel.
#include "Skinning.h"
#include "ModelRig.h"
#include "../world/World.h"
#include "../render/DebugDraw.h"
#include <unordered_set>
namespace nx { class JobSystem; namespace phys { class ScenePhysics; } }
namespace nx::anim {
struct AnimationSystemSettings {
  bool applyToScene=true;              // write bone transforms to the model's node entities (sockets / animated plain nodes)
  bool cull=true;                      // honour AnimatorC::cullInvisible
  float cullMargin=1.f;                // metres added around the posed bounds before the frustum test
  bool autoCharacterParams=true;       // set Grounded / VerticalSpeed / GroundSpeed on animators whose object has a physics character
  float timeScale=1.f;                 // global playback multiplier (slow motion)
  bool paused=false;
  bool applyRootMotion=true;           // false: extracted root motion is discarded (editor preview outside play mode must not move objects)
};
struct AnimationStats { uint32_t animators=0, evaluated=0, culled=0, gpuSkinned=0, cpuSkinned=0, bones=0, pending=0; double lastUpdateMs=0; };

class AnimationSystem {
public:
  explicit AnimationSystem(World& world,JobSystem* jobs=nullptr);
  ~AnimationSystem();
  AnimationSystem(const AnimationSystem&)=delete; AnimationSystem& operator=(const AnimationSystem&)=delete;
  AnimationSystemSettings settings; AnimationStats stats;

  void update(float dt,const Camera* view=nullptr,float aspect=16.f/9.f);   // dt=0 re-evaluates the current pose (editor scrubbing)
  void restoreBindPose();               // every animated object back to its bind pose (palettes, node transforms); runtimes are kept
  void reset();                         // restoreBindPose() + forget every runtime (call when the scene is replaced / play mode stops)
  void bindPhysics(phys::ScenePhysics* p);   // Character root motion + ground parameters; pass nullptr to unbind

  // ---- access ----
  Animator* animator(ObjectId id);
  const ModelRig* rig(ObjectId id)const;
  std::vector<ObjectId> animatedObjects()const;
  bool boneWorld(ObjectId id,const std::string& bone,Mat4& out);          // world matrix of a bone (sockets, ragdoll / IK preparation)
  bool boneBounds(ObjectId id,AABB& localBounds)const;                    // last posed bounds (object space)
  const std::vector<std::string>& issues()const{ return issues_; }
  void setEnabled(ObjectId id,bool on);                                  // false: the object keeps its last pose (e.g. a ragdoll took over)
  bool enabled(ObjectId id)const;
  std::function<void(ObjectId,const AnimEvent&,const std::string& clip)> onEvent;        // animation events of every animator
  uint32_t instanceKeyOf(ObjectId id)const;
  void drawSkeleton(DebugDraw& dd,ObjectId id,Vec3 rgb,float alpha=1.f);   // bones as lines parent->child (+ a cross at every joint), world space

private:
  struct RigData { ModelRig rig; };
  struct Part { SkinPart sp; float padding=0; std::vector<Mat4> palette; std::vector<std::vector<Vertex>> cpuVerts; AABB bounds{}; };
  struct Entry {
    ObjectId id=0; uint64_t instKey=0; std::shared_ptr<RigData> rig; std::unique_ptr<Animator> an; AnimatorC applied; bool hasApplied=false;
    std::shared_ptr<const AnimationController> ctrl; std::vector<Part> parts; AABB bounds{}; bool hasBounds=false;
    bool culled=false, on=true; Vec3 rootVel{}; RootDelta pending{}; int preStep=0; std::vector<int> boneNode; bool poseWritten=false;
  };
  Entry* ensureEntry(ObjectId id,Object& o);
  void applyComponent(Entry& e,const AnimatorC& c,const Object& o);
  std::shared_ptr<const AnimationController> loadController(const std::string& path);
  void evalParts(Entry& e,const Pose& pose,const std::vector<Mat4>& globals);
  void applyParts(Entry& e,const Pose& pose);
  void applyRoot(Entry& e,const Object& o,float dt);
  void drop(ObjectId id);
  void issue(const std::string& m);
  World& world_; JobSystem* jobs_; phys::ScenePhysics* phys_=nullptr;
  std::unordered_map<ObjectId,Entry> entries_; std::unordered_map<uint64_t,std::shared_ptr<RigData>> rigs_;
  std::unordered_map<std::string,std::shared_ptr<const AnimationController>> ctrls_; std::vector<std::string> issues_; std::unordered_set<std::string> issueSet_;
  uint64_t knownRev_=0; bool pendingModels_=true; std::vector<ObjectId> order_; std::vector<Entry*> work_;
};
}
