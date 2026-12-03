#pragma once
// Animator (Stage 7): runtime of one animated character. Shares immutable data (Skeleton, ClipLibrary, AnimationController) with every other
// character and owns only the small mutable state: parameters, per-layer state machines, the current pose.
//   update(dt)  : advance time -> state machines (conditions, exit times, cross-fades) -> sample + blend clips/blend trees -> layers
//                 (override / additive / bone masks) -> root motion extraction -> pose overrides (physics / IK hooks)
//   pose()      : local transforms per bone;  globals()/skinMatrices(): matrices for rendering (computed lazily, cached)
// Direct playback (no controller needed): play(clip, options), pause/resume, seek, speed (negative = backwards), loop modes, start time.
// Steady state allocates nothing: poses come from a pool, parameters and conditions are resolved to indices once.
#include "Controller.h"
#include <functional>
#include <unordered_map>
namespace nx::anim {
struct ClipLibrary {
  std::map<std::string,std::shared_ptr<const AnimationClip>> clips;
  void add(std::shared_ptr<const AnimationClip> c){ if(c) clips[c->name]=std::move(c); }
  void add(const AnimationClip& c){ add(std::make_shared<AnimationClip>(c)); }
  std::shared_ptr<const AnimationClip> find(const std::string& n)const{ auto it=clips.find(n); return it==clips.end()?nullptr:it->second; }
  std::vector<std::string> names()const{ std::vector<std::string> v; for(auto& kv:clips) v.push_back(kv.first); return v; }
};
// Skinning joints of one skin: joint j of the mesh -> bone `jointBone[j]` of the skeleton, with its own inverse bind matrix.
struct SkinBinding { std::string name; std::vector<int> jointBone; std::vector<Mat4> inverseBind; };

enum class PlayLoop:uint8_t { FromClip, Once, Loop, PingPong };
struct PlayOptions { float fade=0.2f; float startTime=-1.f;   /* <0: automatic (0 forwards, the end when speed<0) */ float speed=1.f; PlayLoop loop=PlayLoop::FromClip; };
struct StateChange { int layer=0; std::string from, to; };

class Animator {
public:
  Animator(std::shared_ptr<const Skeleton> skeleton,std::shared_ptr<const ClipLibrary> clips,std::shared_ptr<const AnimationController> controller=nullptr);
  void setController(std::shared_ptr<const AnimationController> c);   // resets parameters and state machines
  const Skeleton& skeleton()const{ return *skel_; }
  const AnimationController* controller()const{ return ctrl_.get(); }

  // ---- parameters (names are resolved with a map lookup; use paramIndex() + the index overloads in hot paths) ----
  int paramIndex(const std::string& n)const;
  bool setFloat(const std::string& n,float v){ return setFloat(paramIndex(n),v); }   bool setFloat(int i,float v);
  bool setInt(const std::string& n,int v){ return setFloat(paramIndex(n),(float)v); }
  bool setBool(const std::string& n,bool v){ return setFloat(paramIndex(n),v?1.f:0.f); }
  bool setTrigger(const std::string& n){ return setFloat(paramIndex(n),1.f); }
  bool resetTrigger(const std::string& n){ return setFloat(paramIndex(n),0.f); }
  float getFloat(const std::string& n,float fb=0.f)const{ int i=paramIndex(n); return i<0?fb:params_[(size_t)i]; }
  bool getBool(const std::string& n)const{ return getFloat(n)!=0.f; }
  const std::vector<float>& paramValues()const{ return params_; }

  // ---- direct clip playback (layer 0; suspends the state machine of that layer until stopDirect()) ----
  bool play(const std::string& clip,const PlayOptions& o={});
  void stopDirect();                                  // back to the controller (if any)
  bool directActive()const{ return direct_; }
  void pause(){ paused_=true; } void resume(){ paused_=false; } bool paused()const{ return paused_; }
  void setSpeed(float s){ speed_=s; } float speed()const{ return speed_; }   // global multiplier, negative plays backwards
  void seek(float seconds,int layer=0);               // current motion of the layer (seconds of the dominant clip / normalised*duration for trees)
  void seekNormalized(float phase,int layer=0);
  float time(int layer=0)const;                       // seconds into the current motion
  float normalizedTime(int layer=0)const;             // cycle fraction of the current motion (0..1)
  bool finished(int layer=0)const;                    // a non looping motion reached its end
  bool crossFadeToState(int layer,const std::string& state,float fade=0.2f,float startPhase=0.f);   // controller only

  // ---- update / outputs ----
  void update(float dt,bool evaluatePose=true);       // evaluatePose=false: advance time, state machines, events and root motion only (culled characters)
  const Pose& pose()const{ return pose_; }
  const std::vector<Mat4>& globals();                 // skeleton-space matrices of pose() (cached until the next update)
  void skinMatrices(const SkinBinding& skin,std::vector<Mat4>& out);
  bool poseValid()const{ return poseValid_; }
  RootMotionConfig rootMotion;                        // enabled=false: root bone animates normally (no extraction)
  const RootDelta& rootDelta()const{ return rootDelta_; }   // extracted during the last update() (accumulates until consumed)
  RootDelta consumeRootMotion(){ RootDelta d=rootDelta_; rootDelta_={}; return d; }   // returns and clears: the delta can only be applied once
  int rootBone()const{ return rootBone_; }

  // ---- inspection (editor) ----
  size_t layerCount()const{ return layers_.size(); }
  int currentState(int layer=0)const;                 // -1 when direct playback / no controller
  int nextState(int layer=0)const;
  std::string currentStateName(int layer=0)const; std::string nextStateName(int layer=0)const;
  std::string currentClipName(int layer=0)const;      // clip of the current motion (dominant child for blend trees)
  bool inTransition(int layer=0)const; float transitionProgress(int layer=0)const;
  float layerWeight(int layer)const;                  // effective weight of the last update
  const std::vector<float>& treeWeights(int tree){ return weightsFor(tree); }
  const std::vector<std::string>& warnings()const{ return warnings_; }
  const std::vector<AnimEvent>& eventsThisUpdate()const{ return events_; }
  struct Stats { uint32_t clipsSampled=0, poseBlends=0, transitionsTaken=0; uint64_t updates=0, skippedPoseUpdates=0; } stats;

  // ---- callbacks ----
  std::function<void(const AnimEvent&,const std::string& clip)> onEvent;
  std::function<void(const StateChange&)> onStateChange;
  // ---- physics / IK / ragdoll preparation: local-space overrides applied after layers, and a free post-process hook ----
  void setBoneOverride(int bone,const BoneXform& local,float weight);
  void clearBoneOverrides(){ overrides_.clear(); }
  std::function<void(Pose&)> postProcess;

private:
  enum class Loop:uint8_t { Once, Loop, PingPong };
  struct Play { const Motion* motion=nullptr; int state=-1; float phase=0, prevPhase=0, speed=1; Loop loop=Loop::Loop; bool finished=false, snapshot=false; };
  struct RCond { int param=-1; CondOp op=CondOp::IsTrue; float v=0; };
  struct LayerRT { Play cur, nxt; bool trans=false; int transIdx=-1; float tTime=0, tDur=0; Pose out, snap; BoneMask mask; float effWeight=0; };
  struct TreeRT { int px=-1, py=-1; std::vector<int> direct; std::vector<float> w, dv; uint64_t stamp=~0ull; };
  struct PosePool { std::vector<std::unique_ptr<Pose>> p; size_t n=0; Pose& take(size_t sz){ if(n==p.size()) p.push_back(std::make_unique<Pose>()); Pose& r=*p[n++]; r.local.resize(sz); return r; } };
  struct Acc { RootDelta rd; };

  void init();
  const std::vector<float>& weightsFor(int tree);
  float motionDuration(const Motion& m);
  Loop loopOf(const Motion& m,StateLoop sl,PlayLoop pl,bool usePl)const;
  const BoundClip* boundClip(const std::string& name);
  void startPlay(Play& p,const Motion* m,int state,float phase,Loop loop,float speed);
  void beginPlay(LayerRT& L,const Play& np,float fade,int transIdx);
  float stateSpeed(size_t li,int state)const;
  void advance(Play& p,float dt,float stateSpeed);
  bool conditionsMet(const std::vector<RCond>& cs)const;
  bool exitReached(const Play& p,const Transition& t)const;
  int pickTransition(size_t layer,const LayerRT& L,int source,int excludeTo);
  void beginTransition(size_t layer,LayerRT& L,int idx);
  void updateLayerMachine(size_t li,float dt);
  void evalMotion(const Motion& m,float prevPhase,float phase,Loop loop,Pose* out,float weight,RootDelta& rd,float eventWeight);
  void evalClip(const BoundClip& bc,float prevPhase,float phase,Loop loop,Pose* out,float weight,RootDelta& rd,float eventWeight);
  void evalPlay(size_t li,const Play& p,Pose* out,RootDelta& rd,bool wantEvents);
  float phaseToUnit(float ph,Loop l)const;

  std::shared_ptr<const Skeleton> skel_; std::shared_ptr<const ClipLibrary> lib_; std::shared_ptr<const AnimationController> ctrl_;
  std::unordered_map<std::string,int> paramIdx_; std::vector<float> params_;
  std::vector<std::vector<std::vector<RCond>>> rconds_;     // [layer][transition][condition]
  std::vector<TreeRT> trees_; std::vector<LayerRT> layers_; std::vector<int> layerParam_; std::vector<std::vector<int>> speedIdx_;
  std::unordered_map<std::string,BoundClip> bound_; std::unordered_map<std::string,BoundClip::Cache> caches_;
  Pose bindPose_, pose_; bool poseValid_=false; std::vector<Mat4> globals_; bool globalsDirty_=true;
  PosePool pool_; RootDelta rootDelta_{}; int rootBone_=-1; std::vector<std::string> warnings_; std::vector<AnimEvent> events_;
  struct Override { int bone; BoneXform x; float w; }; std::vector<Override> overrides_;
  bool direct_=false, paused_=false; Motion directMotion_[2]; int directIdx_=0; float speed_=1.f; uint64_t frame_=0; std::unordered_map<std::string,bool> warned_;
};
}
