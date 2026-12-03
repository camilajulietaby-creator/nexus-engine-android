#pragma once
// World: the editable/serialisable layer on top of Scene + Renderer + AssetManager (Stage 5).
//  - Every World object has a persistent ObjectId (uint64, never reused) and owns one Scene entity.
//  - Typed components: MeshRenderer (primitive + .nxmat), Model (imported glTF/GLB/OBJ + material overrides), Light (LightDesc),
//    Camera, ReflectionProbe, Rigidbody, Collider (Stage 6, simulated by engine/physics/ScenePhysics), Animator (Stage 7, run by engine/animation/AnimationSystem). The *schema registry* (PropDef/ComponentSchema) is the single source of truth for the
//    inspector UI, JSON (de)serialisation and undo snapshots; unknown components in a file are preserved verbatim.
//  - sync() reconciles the data with the engine: creates/removes drawables, lights and probes, applies visibility.
//    Runtime games can use World too; editor-only behaviour lives in editor/ and never in this layer.
// Not thread-safe: main thread only (like Scene / Renderer / AssetManager).
#include "../assets/AssetManager.h"
#include "../core/Json.h"
#include "MaterialAsset.h"
#include "Components9.h"
#include <array>
#include <functional>
#include <map>
#include <optional>
#include <string>
#include <unordered_map>
#include <vector>
namespace nx {
using ObjectId=uint64_t;                                  // 0 = none
enum class PrimitiveKind:uint8_t { Cube, Sphere, Plane };
const char* toString(PrimitiveKind);
struct Transform { Vec3 position{}; Quat rotation{}; Vec3 scale{1,1,1}; };

struct MeshRendererC { PrimitiveKind primitive=PrimitiveKind::Cube; std::string material; bool castShadows=true;
                       bool operator==(const MeshRendererC& o)const{ return primitive==o.primitive&&material==o.material&&castShadows==o.castShadows; } };
struct ModelC { std::string path; std::map<int,std::string> materialOverrides;       // imported material index -> .nxmat path
                bool operator==(const ModelC& o)const{ return path==o.path&&materialOverrides==o.materialOverrides; } };
struct LightC { LightDesc desc;                           // position/direction come from the object transform (direction = local -Z)
                bool operator==(const LightC& o)const{ const LightDesc&a=desc,&b=o.desc; return a.type==b.type&&a.color.x==b.color.x&&a.color.y==b.color.y&&a.color.z==b.color.z&&
                  a.intensity==b.intensity&&a.range==b.range&&a.innerConeDeg==b.innerConeDeg&&a.outerConeDeg==b.outerConeDeg&&a.castShadows==b.castShadows&&
                  a.shadowStrength==b.shadowStrength&&a.enabled==b.enabled; } };
struct CameraC { float fovYDeg=60.f, nearZ=.1f, farZ=200.f, aspect=0.f;   // aspect 0 = follow the viewport. Only what Camera supports.
                 bool operator==(const CameraC& o)const{ return fovYDeg==o.fovYDeg&&nearZ==o.nearZ&&farZ==o.farZ&&aspect==o.aspect; } };
struct ProbeC { Vec3 extents{5,5,5}; float intensity=1.f; bool parallax=true;
                bool operator==(const ProbeC& o)const{ return extents.x==o.extents.x&&extents.y==o.extents.y&&extents.z==o.extents.z&&intensity==o.intensity&&parallax==o.parallax; } };

// ---- physics components (Stage 6). Pure data; simulated by nx::phys::ScenePhysics (engine/physics). Rigidbody and Collider must be on the SAME object. ----
enum class ColliderShape:uint8_t { Box, Sphere, Capsule, Plane, Mesh };
const char* toString(ColliderShape);
enum RigidbodyFreeze:uint8_t { kFreezeX=1, kFreezeY=2, kFreezeZ=4 };
struct RigidbodyC { float mass=1.f; bool useGravity=true, kinematic=false; float drag=0.f, angularDrag=.05f; bool continuous=false, allowSleep=true;
                    uint8_t freezePosition=0, freezeRotation=0; Vec3 linearVelocity{}, angularVelocity{};      // velocities: initial values when the simulation starts
                    bool operator==(const RigidbodyC& o)const{ return mass==o.mass&&useGravity==o.useGravity&&kinematic==o.kinematic&&drag==o.drag&&angularDrag==o.angularDrag&&continuous==o.continuous&&
                      allowSleep==o.allowSleep&&freezePosition==o.freezePosition&&freezeRotation==o.freezeRotation&&linearVelocity.x==o.linearVelocity.x&&linearVelocity.y==o.linearVelocity.y&&
                      linearVelocity.z==o.linearVelocity.z&&angularVelocity.x==o.angularVelocity.x&&angularVelocity.y==o.angularVelocity.y&&angularVelocity.z==o.angularVelocity.z; } };
struct ColliderC { ColliderShape shape=ColliderShape::Box; Vec3 center{}; Vec3 size{1,1,1}; float radius=.5f, height=2.f; Vec3 rotation{};   // rotation: Euler degrees relative to the object
                   bool isTrigger=false; int layer=0; float friction=.5f, bounce=0.f;
                   std::string mesh;                                                                  // Mesh: model file (empty = this object's Model / MeshRenderer primitive)
                   bool operator==(const ColliderC& o)const{ return shape==o.shape&&center.x==o.center.x&&center.y==o.center.y&&center.z==o.center.z&&size.x==o.size.x&&size.y==o.size.y&&size.z==o.size.z&&
                     radius==o.radius&&height==o.height&&rotation.x==o.rotation.x&&rotation.y==o.rotation.y&&rotation.z==o.rotation.z&&isTrigger==o.isTrigger&&layer==o.layer&&friction==o.friction&&
                     bounce==o.bounce&&mesh==o.mesh; } };

// ---- animation component (Stage 7). Pure data; executed by nx::anim::AnimationSystem (engine/animation). Lives on the object that has the Model. ----
enum class RootMotionMode:uint8_t { None, Transform, Character };   // Transform: moves the object; Character: feeds the physics CharacterController (never both)
const char* toString(RootMotionMode);
struct AnimatorC { std::string controller;                 // .nxcontroller (state machine, blend trees, layers); empty = direct clip playback
                   std::string clip;                       // clip played when there is no controller (empty = the model's first animation)
                   float speed=1.f, startTime=0.f; bool playOnStart=true, loop=true;
                   RootMotionMode rootMotion=RootMotionMode::None; bool cullInvisible=true, gpuSkinning=true;
                   bool operator==(const AnimatorC& o)const{ return controller==o.controller&&clip==o.clip&&speed==o.speed&&startTime==o.startTime&&playOnStart==o.playOnStart&&loop==o.loop&&
                     rootMotion==o.rootMotion&&cullInvisible==o.cullInvisible&&gpuSkinning==o.gpuSkinning; } };

// Player (Stage 11): marks the object the editor's Play mode drives with the on-screen joystick (physics character controller + camera rig).
// The object's origin must be at its feet. A Collider / Rigidbody on the same object is removed for the Play session (the controller owns the capsule).
enum class PlayerCameraMode:uint8_t { First, Second, Third };     // Second = in front of the player, looking back at it
inline const char* toString(PlayerCameraMode m){ switch(m){ case PlayerCameraMode::First: return "first"; case PlayerCameraMode::Second: return "second"; case PlayerCameraMode::Third: return "third"; } return "third"; }
enum class PlayerAutoCollider:uint8_t { Off, Box, Mesh };         // Play adds temporary static colliders to visible Model / Mesh objects that have none
inline const char* toString(PlayerAutoCollider m){ switch(m){ case PlayerAutoCollider::Off: return "off"; case PlayerAutoCollider::Box: return "box"; case PlayerAutoCollider::Mesh: return "mesh"; } return "box"; }
struct PlayerC { float walkSpeed=1.5f, runSpeed=4.f, jumpSpeed=5.f, turnSpeedDeg=540.f;   // m/s at 60% / 100% stick, jump take-off speed, body turn rate
                 bool autoFit=true; float radius=.3f, height=1.8f, stepOffset=.35f, slopeLimitDeg=45.f;   // autoFit: capsule from the model bounds
                 PlayerCameraMode camera=PlayerCameraMode::Third; float cameraDistance=4.f, fovYDeg=65.f; bool hideBodyInFirstPerson=true; PlayerAutoCollider autoColliders=PlayerAutoCollider::Box;
                 bool operator==(const PlayerC& o)const{ return walkSpeed==o.walkSpeed&&runSpeed==o.runSpeed&&jumpSpeed==o.jumpSpeed&&turnSpeedDeg==o.turnSpeedDeg&&autoFit==o.autoFit&&radius==o.radius&&height==o.height&&
                   stepOffset==o.stepOffset&&slopeLimitDeg==o.slopeLimitDeg&&camera==o.camera&&cameraDistance==o.cameraDistance&&fovYDeg==o.fovYDeg&&hideBodyInFirstPerson==o.hideBodyInFirstPerson&&autoColliders==o.autoColliders; } };

// Scripts (Stage 8): the C# scripts attached to an object, in execution order. One entry = one script instance. `fields` holds only the values the user
// changed from the script's defaults (JSON object: name -> value); the defaults themselves come from the script class (managed reflection).
struct ScriptEntry { std::string cls; bool enabled=true; Json fields=Json::object();
                     bool operator==(const ScriptEntry& o)const{ return cls==o.cls&&enabled==o.enabled&&fields.dump()==o.fields.dump(); } };
struct ScriptsC { std::vector<ScriptEntry> list; bool operator==(const ScriptsC& o)const{ return list==o.list; } };
constexpr size_t kMaxScriptsPerObject=32;

// ---- Stage 9.1 components: navigation + audio (pure data; run by nx::nav::NavSystem / nx::audio::AudioSystem) ----
struct NavAgentC { float speed=3.5f, acceleration=20.f, angularSpeedDeg=360.f, stoppingDistance=.2f; bool autoRepath=true, faceMovement=true, snapToGround=true;
                   bool operator==(const NavAgentC& o)const{ return speed==o.speed&&acceleration==o.acceleration&&angularSpeedDeg==o.angularSpeedDeg&&stoppingDistance==o.stoppingDistance&&autoRepath==o.autoRepath&&faceMovement==o.faceMovement&&snapToGround==o.snapToGround; } };
struct NavObstacleC { Vec3 size{1,2,1}; bool enabled=true;      // box (object transform) that blocks the navigation mesh while enabled
                      bool operator==(const NavObstacleC& o)const{ return size.x==o.size.x&&size.y==o.size.y&&size.z==o.size.z&&enabled==o.enabled; } };
enum class Rolloff:uint8_t { Linear, Inverse, Logarithmic };
struct AudioSourceC { std::string clip; float volume=1.f, pitch=1.f, minDistance=1.f, maxDistance=50.f; bool loop=false, playOnStart=true, spatial=true, mute=false; Rolloff rolloff=Rolloff::Inverse;
                      bool operator==(const AudioSourceC& o)const{ return clip==o.clip&&volume==o.volume&&pitch==o.pitch&&minDistance==o.minDistance&&maxDistance==o.maxDistance&&loop==o.loop&&playOnStart==o.playOnStart&&spatial==o.spatial&&mute==o.mute&&rolloff==o.rolloff; } };
struct AudioListenerC { float volume=1.f; bool operator==(const AudioListenerC& o)const{ return volume==o.volume; } };

struct Object {
  ObjectId id=0; std::string name; Entity entity; ObjectId parent=0; std::vector<ObjectId> children;
  bool visible=true, locked=false;
  std::optional<MeshRendererC> mesh; std::optional<ModelC> model; std::optional<LightC> light; std::optional<CameraC> camera; std::optional<ProbeC> probe;
  std::optional<RigidbodyC> rigidbody; std::optional<ColliderC> collider; std::optional<AnimatorC> animator; std::optional<ScriptsC> scripts;
  std::optional<NavAgentC> navAgent; std::optional<NavObstacleC> navObstacle; std::optional<AudioSourceC> audioSource; std::optional<AudioListenerC> audioListener;
  std::optional<ParticleEmitterC> particles; std::optional<TerrainC> terrain; std::optional<VegetationC> vegetation; std::optional<WaterC> water; std::optional<EnvironmentC> environment; std::optional<BuoyancyC> buoyancy; std::optional<LodGroupC> lod; std::optional<PlayerC> player;
  Json unknownComponents=Json::object();                  // components this build does not know (kept for round trips)
};

// ---- schema ----
enum class PropType:uint8_t { Bool, Int, Float, Vec3, Color3, Enum, String, Path, Raw };
struct PropDef {
  std::string key, label; PropType type=PropType::Float; float min=0, max=0;           // min==max: unbounded
  std::vector<std::string> options;                                                      // Enum
  std::string pathKind;                                                                  // Path: "model" | "material" | "texture"
  std::function<Json(const Object&)> get; std::function<bool(Object&,const Json&)> set;  // set validates + clamps, false = rejected
  std::function<bool(const Object&)> visible;                                            // null = always shown
};
struct ComponentSchema {
  std::string name; std::vector<PropDef> props;
  std::function<bool(const Object&)> has; std::function<void(Object&)> add; std::function<void(Object&)> remove;
  std::vector<std::string> conflicts;                                                    // components that cannot coexist
};

struct ObjectState { ObjectId id=0, parent=0; int index=0; std::string name; bool visible=true, locked=false; Transform tr; Json components=Json::object(); };

// Physics settings stored in the scene (Stage 6): gravity, fixed time step, collision layers (names + 32x32 matrix; bit b of matrix[a] = a collides with b).
struct ScenePhysicsSettings { Vec3 gravity{0,-9.81f,0}; float fixedDt=1.f/60.f; int maxStepsPerFrame=8; std::array<uint32_t,32> matrix; std::array<std::string,32> layerNames;
  ScenePhysicsSettings(){ matrix.fill(0xFFFFFFFFu); layerNames[0]="Default"; }
  bool collides(int a,int b)const{ return (matrix[a&31]>>(b&31))&1u; }
  void setCollides(int a,int b,bool on){ if(a<0||a>31||b<0||b>31) return; if(on){ matrix[a]|=1u<<b; matrix[b]|=1u<<a; } else { matrix[a]&=~(1u<<b); matrix[b]&=~(1u<<a); } } };
struct SceneSettings { SkySettings sky; FogSettings fog; float exposureCompensation=0.f; ScenePhysicsSettings physics; };

struct MissingResource { std::string kind /*model|material|texture*/, path; ObjectId usedBy=0; std::string usedByName; };

class World {
public:
  World(Scene& scene,Renderer& renderer,AssetManager& assets);
  ~World();                                               // removes everything it created in Scene / Renderer / AssetManager
  World(const World&)=delete; World& operator=(const World&)=delete;

  // ---- project paths ----
  void setAssetRoot(const std::string& dir){ root_=dir; }
  const std::string& assetRoot()const{ return root_; }
  std::string resolve(const std::string& rel)const;       // project-relative (forward slashes) -> absolute; absolute paths pass through
  std::string relativize(const std::string& abs)const;    // inverse, falls back to the input when outside the root

  // ---- objects ----
  ObjectId create(const std::string& name,ObjectId parent=0,int index=-1);
  bool destroy(ObjectId id);                              // whole subtree
  void clear();                                           // destroys every object, resets ids, active camera and settings
  bool contains(ObjectId id)const{ return objects_.count(id)!=0; }
  Object* find(ObjectId id){ auto it=objects_.find(id); return it==objects_.end()?nullptr:&it->second; }
  const Object* find(ObjectId id)const{ auto it=objects_.find(id); return it==objects_.end()?nullptr:&it->second; }
  const std::vector<ObjectId>& roots()const{ return roots_; }
  size_t objectCount()const{ return objects_.size(); }
  std::vector<ObjectId> allIds()const;                    // depth-first, hierarchy order
  ObjectId nextObjectId()const{ return nextId_; }
  void reserveIds(ObjectId nextId){ if(nextId>nextId_) nextId_=nextId; }
  ObjectId objectOfEntity(Entity e)const;                 // object owning the entity (walks up model node entities); 0 = none
  bool isAncestor(ObjectId ancestor,ObjectId of)const;    // strict
  bool setName(ObjectId id,const std::string& n);
  bool reparent(ObjectId id,ObjectId newParent,int index=-1,bool keepWorld=true);   // false on cycle / unknown ids
  bool effectiveVisible(ObjectId id)const;                // own flag AND all ancestors
  ObjectId duplicate(ObjectId id);                        // deep copy next to the original (new ids); returns the new root
  int siblingIndex(ObjectId id)const;

  // ---- transforms (valid after refreshTransforms(), which sync() also performs) ----
  Transform local(ObjectId id)const;
  bool setLocal(ObjectId id,const Transform& t);
  Mat4 worldMatrix(ObjectId id);
  Transform worldTransform(ObjectId id);
  bool setWorldTransform(ObjectId id,const Transform& t); // converts through the parent chain
  void refreshTransforms(){ scene_.updateTransforms(); }

  // ---- components / schema ----
  static const std::vector<ComponentSchema>& schemas();
  static const ComponentSchema* schema(const std::string& name);
  bool hasComponent(ObjectId id,const std::string& name)const;
  bool addComponent(ObjectId id,const std::string& name,std::string* err=nullptr);
  bool removeComponent(ObjectId id,const std::string& name);
  bool setProperty(ObjectId id,const std::string& comp,const std::string& key,const Json& v,std::string* err=nullptr);
  Json getProperty(ObjectId id,const std::string& comp,const std::string& key)const;
  Json componentsToJson(const Object& o)const;            // {"MeshRenderer":{...},...} + unknown components
  bool applyComponents(Object& o,const Json& comps,std::vector<std::string>* warnings=nullptr);
  ObjectState capture(ObjectId id)const;                  // one object (index = sibling index)
  std::vector<ObjectState> captureSubtree(ObjectId id)const;   // pre-order
  bool restore(const ObjectState& s,std::vector<std::string>* warnings=nullptr);   // creates the object with its id (fails if the id exists / parent unknown)
  bool applyState(const ObjectState& s,bool includeHierarchy=false);               // overwrite an existing object (name/flags/transform/components)

  // ---- bounds ----
  AABB localBounds(ObjectId id)const;                     // mesh/model bounds; small box for lights/cameras/probes; unit box otherwise
  AABB worldBounds(ObjectId id);
  bool hasGeometry(ObjectId id)const;                     // mesh or model

  // ---- cameras / settings ----
  ObjectId activeCamera=0;                                // 0 = editor/free camera
  bool cameraFor(ObjectId id,Camera& out,float viewportAspect=0);   // from the object's world transform + CameraC
  SceneSettings settings; std::string sceneName="Untitled";
  void applySettings();                                   // writes sky/fog/exposure into renderer.settings

  // ---- engine reconciliation ----
  void sync();                                            // call once per frame (and after edits)
  struct ModelStatus { AssetState state=AssetState::Invalid; std::string error; };
  ModelStatus modelStatus(ObjectId id)const;
  const ModelInstance* modelInstance(ObjectId id)const;
  struct LodStatus { uint32_t drawables=0, withLevels=0, maxLevels=0; };   // Stage 10.2: how many of the object's drawables have LOD levels (models need AssetManager autoLod on at load time)
  LodStatus lodStatus(ObjectId id)const;   // scene objects created from the object's Model (null until the model is Ready); Stage 7
  ModelHandle modelHandleOf(ObjectId id)const;

  // ---- material assets (.nxmat) ----
  MaterialHandle materialHandle(const std::string& relPath);             // creates/loads on demand; invalid handle when missing
  const MaterialAsset* materialAsset(const std::string& relPath);        // null when the file is missing/invalid
  bool setMaterialAsset(const std::string& relPath,const MaterialAsset& a,std::string* err=nullptr);   // live update; marks dirty
  bool saveMaterialAsset(const std::string& relPath,std::string* err=nullptr);
  bool materialDirty(const std::string& relPath)const;
  std::vector<std::string> dirtyMaterials()const;                         // edited but not yet saved
  bool reloadMaterial(const std::string& relPath);
  std::vector<MissingResource> findMissingResources();                   // models, materials and material textures that do not exist / failed

  Scene& scene(){ return scene_; } Renderer& renderer(){ return renderer_; } AssetManager& assets(){ return assets_; }
  uint64_t revision()const{ return revision_; }           // bumped by every structural/property change (cheap change detection for UI)
  void touch(){ revision_++; }

private:
  struct RT {                                              // engine-side state, per object
    Entity none;
    bool drawn=false; PrimitiveKind drawnPrim=PrimitiveKind::Cube; std::string drawnMat; bool drawnCast=true; MaterialHandle drawnMatHandle;
    ModelHandle modelH; ModelInstance inst; std::string modelPath; bool instSkinned=false; std::map<int,std::string> modelOverrides; std::map<int,MaterialHandle> overrideHandles;
    bool appliedVisible=true; bool visibleKnown=false; bool failLogged=false;
    LightHandle lightH; LightC lightApplied; bool lightHas=false;
    ProbeHandle probeH; ProbeC probeApplied; Vec3 probePos{}; bool probeHas=false;
    uint32_t lodOv=0xFFFFFFFFu; LodGroupC lodApplied; uint64_t lodKey=0; bool lodSphere=false;   // Stage 10.2
  };
  struct MatEntry { MaterialAsset asset, applied; bool everApplied=false; std::vector<std::string> missingTextures; MaterialHandle handle; bool loaded=false, ok=false, dirty=false; std::string error; };
  void destroyRuntime(ObjectId id,RT& rt);
  void syncObject(Object& o,RT& rt);
  void applyAssetToMaterial(const MaterialAsset& a,MaterialHandle h,const std::string& relPath);
  MatEntry& matEntry(const std::string& rel);
  GpuMesh& primitiveMesh(PrimitiveKind k);
  bool isUnder(Entity e,Entity root)const;
  void detachChild(Object& o); void attachChild(Object& o,ObjectId parent,int index);
  void createInternal(Object& o,const std::string& name,ObjectId parent,int index);
  Scene& scene_; Renderer& renderer_; AssetManager& assets_;
  std::unordered_map<ObjectId,Object> objects_; std::unordered_map<ObjectId,RT> rt_; std::vector<ObjectId> roots_;
  std::unordered_map<uint64_t,ObjectId> entityToObject_;   // (gen<<32|index) -> object
  std::map<std::string,MatEntry> mats_; MaterialHandle master_;
  GpuMesh prim_[3]; bool primMade_[3]={false,false,false};
  GpuMesh sphereLodMesh_[3]; uint32_t sphereLod_=0xFFFFFFFFu; uint32_t sphereLodGroup();   // Stage 10.2: generated chain of the Sphere primitive
  std::string root_; ObjectId nextId_=1; uint64_t revision_=1;
};
}
