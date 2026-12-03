#pragma once
// ScriptSystem (Stage 8): runs the C# scripts attached to World objects (component "Scripts") through a ManagedRuntime.
//
//   engine (C++)                                           managed (C#)
//   World / ScenePhysics / AnimationSystem / InputState <-> NxHostApi (ScriptHostApi.cpp)   <-  Nexus.Engine API (GameObject, Transform, Input, Physics ...)
//   ScriptSystem: instances, lifecycle, fields, events  <-> NxManagedApi (filled by the runtime)  ->  NexusBehaviour subclasses written by the game
//
// Lifecycle per script instance (object order = World hierarchy order, script order = order in the Scripts component):
//   OnCreate   right after construction (play start, or when the script / object appears while playing), BEFORE any OnStart of the same batch
//   OnStart    once, before the first OnUpdate, only while the script is enabled and the object active
//   OnUpdate   once per frame (variable dt, scaled by settings.timeScale), one managed call for ALL scripts (invoke_batch)
//   OnFixedUpdate once per physics step (ScenePhysics pre-step), same batching
//   OnDestroy  when the script is removed, the object is destroyed, or the game stops
//   OnEnable / OnDisable when the script's `enabled` flag or the object's active state flips after the first activation
//   OnCollisionEnter/Stay/Exit, OnTriggerEnter/Stay/Exit  from the physics event handlers of ScenePhysics
// Frame order:  input.beginFrame(); platform events;  scripts.update(dt);  animation.update(dt);  physics.update(dt);  scripts.endFrame();  world.sync();  render
// Safety rules:
//  - A script can never hold a dangling engine pointer: it only holds ObjectIds. Every host call validates the id (destroyed objects -> failure status, never a crash).
//  - Destroying objects from scripts is DEFERRED to endFrame(): the rest of the frame (incl. physics callbacks) still sees them; OnDestroy runs before removal.
//  - An exception in a script is caught on the managed side, reported with its stack to the NEXUS console, and the script keeps running unless it fails in
//    OnCreate/OnStart or `maxConsecutiveFailures` frames in a row (then it is disabled and flagged; the rest of the game continues).
//  - One ScriptSystem can be attached to a runtime at a time (the host API has no user pointer). Main thread only; host calls from other threads fail.
#include "ManagedRuntime.h"
#include "../animation/AnimationSystem.h"
#include "../audio/AudioSystem.h"
#include "../navigation/NavSystem.h"
#include "../particles/ParticleSystem.h"
#include "../terrain/TerrainSystem.h"
#include "../vegetation/VegetationSystem.h"
#include "../water/WaterSystem.h"
#include "../environment/EnvironmentSystem.h"
#include "../core/Input.h"
#include "../physics/ScenePhysics.h"
#include <functional>
#include <map>
#include <memory>
#include <thread>
#include <unordered_map>
#include <unordered_set>
namespace nx {
struct ScriptFieldInfo { std::string name, type /*bool|int|float|string|vec3|color|object|enum*/, tooltip; Json def; bool hasRange=false; float min=0, max=0; std::vector<std::string> options; };
struct ScriptClassInfo { std::string name; std::vector<ScriptFieldInfo> fields; };
struct ScriptInstanceInfo { ObjectId object=0; int slot=0; std::string cls; bool created=false, started=false, enabled=false, failed=false; int failures=0; std::string lastError; };
struct ScriptStats { uint32_t instances=0, active=0, failed=0, updated=0; uint64_t managedCalls=0, hostCalls=0, exceptions=0, frames=0; double lastUpdateMs=0, lastFixedMs=0; };
struct ScriptSettings { float timeScale=1.f; int maxConsecutiveFailures=3; std::string savePath; /* empty = <project>/Saves/save.json */ };

class ScriptSystem {
public:
  explicit ScriptSystem(World& world,InputState* input=nullptr);
  ~ScriptSystem();                                           // detach(): stops the game, shuts the runtime down
  ScriptSystem(const ScriptSystem&)=delete; ScriptSystem& operator=(const ScriptSystem&)=delete;
  ScriptSettings settings; ScriptStats stats;

  // ---- runtime ----
  static const NxHostApi& hostApi();                         // the table handed to runtime entry points (use with makeEntryRuntime / makeDynLibRuntime / makeHostfxrRuntime)
  bool attach(std::unique_ptr<ManagedRuntime> rt,std::string* err=nullptr);   // makes this the active system; false if another one is active or rt is null
  void detach();
  bool attached()const{ return rt_!=nullptr; }
  ManagedRuntime* runtime(){ return rt_.get(); }
  bool loadAssembly(const std::string& path,std::string* err=nullptr);        // game scripts assembly (.dll / managed lib); refreshes classes()
  bool reloadAssembly(const std::string& path,std::string* err=nullptr);      // hot reload (see docs/SCRIPTING.md); fields are preserved, OnCreate/OnStart are NOT re-run
  const std::string& assemblyPath()const{ return assembly_; }
  const std::vector<ScriptClassInfo>& classes()const{ return classes_; }
  const ScriptClassInfo* findClass(const std::string& name)const;
  bool refreshClasses(std::string* err=nullptr);

  // ---- bindings (optional) ----
  void bindPhysics(phys::ScenePhysics* p);                   // OnFixedUpdate, collision events, forces / raycasts / characters; nullptr unbinds
  void bindAnimation(anim::AnimationSystem* a){ anim_=a; }
  void bindNavigation(nav::NavSystem* n){ nav_=n; }          // nav_* host calls (NavAgent components)
  void bindAudio(audio::AudioSystem* a){ audio_=a; }
  void bindVegetation(vegetation::VegetationSystem* v){ veg_=v; } void bindWater(water::WaterSystem* w){ water_=w; } void bindEnvironment(environment::EnvironmentSystem* e){ env_=e; }
  void bindTerrain(terrain::TerrainSystem* t){ terrain_=t; }        // terrain_* host calls
  void bindParticles(particles::ParticleSystem* p){ particles_=p; }   // particle_* host calls (ParticleEmitter components)         // audio_* host calls (AudioSource components)
  void setInput(InputState* i){ input_=i; }

  // ---- game loop ----
  bool start(std::string* firstIssue=nullptr);               // creates every instance (OnCreate); false when not attached
  void update(float dt);                                     // reconcile edits, OnStart, OnUpdate
  void endFrame();                                           // deferred destroys, new bodies for physics
  void stop();                                               // OnDestroy for everything, handlers removed
  bool running()const{ return running_; }
  double time()const{ return time_; } float deltaTime()const{ return dt_; } uint64_t frame()const{ return frame_; }
  void setPaused(bool p){ paused_=p; }

  // ---- inspection / editing ----
  std::vector<ScriptInstanceInfo> instances(ObjectId object=0)const;
  size_t instanceCount()const{ return liveCount_; }
  const std::vector<std::string>& issues()const{ return issues_; }
  void clearIssues(){ issues_.clear(); issueSet_.clear(); }
  // Validates `v` for the field (type, range clamp, enum option) and returns the normalised value; empty Json + *err on rejection. Works without a running game.
  Json normalizeField(const std::string& cls,const std::string& field,const Json& v,std::string* err=nullptr)const;
  bool setFieldLive(ObjectId id,int slot,const std::string& field,const Json& v);   // pushes one field to the running instance (the component is edited by the caller)
  Json runtimeFields(ObjectId id,int slot);                  // JSON object of the live public fields (null when not running)
  bool captureFields(ObjectId id);                           // live public fields -> the Scripts component (values the game changed become the saved values)
  const std::vector<std::string>& consoleOfLastReload()const{ return reloadLog_; }

  // ---- used by the host API (ScriptHostApi.cpp) ----
  World& world(){ return world_; } phys::ScenePhysics* physics(){ return phys_; } anim::AnimationSystem* animation(){ return anim_; } InputState* input(){ return input_; }
  static ScriptSystem* active(){ return active_; }

  // ---- internals: public only because the host API implementation (ScriptHostApi.cpp) lives in another translation unit. Not part of the supported API. ----
  friend struct ScriptHost;
  struct Inst { NxScriptHandle h=0; ObjectId obj=0; int slot=0; std::string cls; bool created=false, started=false, failed=false, activeApplied=false, enabled=true, dead=false;
                int failures=0; uint64_t lastFailFrame=0; std::string fieldsApplied, lastError, snapshot /* fields kept across a failed hot reload */; };
  Inst* makeInstance(ObjectId obj,int slot,const ScriptEntry& e);
  void reconcile();
  void destroyInstance(Inst* i,bool callOnDestroy);
  void destroyObjectsNow(const std::vector<ObjectId>& roots);
  void requestDestroy(ObjectId id);
  bool callEvent(Inst* i,int evt,float arg);
  void batchEvent(int evt,float arg,bool requireStarted);
  void fixedStep(float dt);
  void onPhysicsEvent(const phys::ObjectEvent& e);
  void hookPhysics(); void unhookPhysics(ObjectId only=0); void ensureHandler(ObjectId id);
  void collectActive(std::vector<NxScriptHandle>& out,bool requireStarted);
  bool isActive(const Inst& i)const;
  void recordException(NxScriptHandle h,const std::string& cls,const std::string& method,const std::string& msg,const std::string& stack);
  void issue(const std::string& m);
  std::string managedError()const;
  bool describe(std::vector<ScriptClassInfo>& out,std::string* err);
  void registerNewObject(ObjectId id);                       // instantiate(): instances for a freshly created subtree
  void compact();
  bool saveSet(const std::string& k,const std::string& v); int saveGet(const std::string& k,std::string& out); bool saveFlush(); void saveLoad();
  Inst* find(NxScriptHandle h){ auto it=byHandle_.find(h); return it==byHandle_.end()?nullptr:it->second; }
  std::string nameOf(ObjectId id)const;

  World& world_; InputState* input_; phys::ScenePhysics* phys_=nullptr; anim::AnimationSystem* anim_=nullptr; nav::NavSystem* nav_=nullptr; audio::AudioSystem* audio_=nullptr; particles::ParticleSystem* particles_=nullptr; terrain::TerrainSystem* terrain_=nullptr; vegetation::VegetationSystem* veg_=nullptr; water::WaterSystem* water_=nullptr; environment::EnvironmentSystem* env_=nullptr;
  std::unique_ptr<ManagedRuntime> rt_; std::string assembly_; std::vector<ScriptClassInfo> classes_; std::vector<std::string> issues_, reloadLog_; std::unordered_set<std::string> issueSet_;
  std::vector<std::unique_ptr<Inst>> insts_; std::unordered_map<NxScriptHandle,Inst*> byHandle_; std::map<std::pair<ObjectId,int>,Inst*> bySlot_; size_t liveCount_=0; bool compactNeeded_=false;
  std::vector<ObjectId> deferredDestroy_; std::unordered_set<ObjectId> hooked_; int preStep_=0; bool running_=false, paused_=false, inPhysics_=false, needSync_=false, dirty_=true, stopping_=false;
  double time_=0; float dt_=0; uint64_t frame_=0, knownRev_=0; std::thread::id mainThread_; std::vector<NxScriptHandle> scratch_, scratchFixed_;
  std::map<std::string,std::string> save_; bool saveLoaded_=false, saveDirty_=false;
  static ScriptSystem* active_;
};
}
