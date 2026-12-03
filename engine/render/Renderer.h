#pragma once
// Stage 3.2 renderer. Frame (all through rhi::IRenderDevice, Metal on device):
//   shadow atlas (CSM + spot + point faces) -> reflection-probe captures (amortised) -> depth prepass -> SSAO + blur
//   -> HDR lighting pass (RGBA16F: PBR materials of Stage 3.1, multiple lights with per-object light lists, PCF shadows,
//      image-based ambient from probes, SSAO, height fog, dynamic sky) + translucent -> HDR post stack (SSR, DoF,
//      motion blur, bloom) -> tone mapping + colour grading (LDR) -> LDR effects -> FXAA / upscale into the drawable.
// Draw-call reduction: state-sorted queues + GPU instancing (same mesh+material+probe -> one instanced draw).
#include "Camera.h"
#include "Material.h"
#include "GpuTypes.h"
#include "RenderSettings.h"
#include "Visibility.h"
#include "../core/MemoryBudget.h"
#include "Shadows.h"
#include "Sky.h"
#include "PostProcess.h"
#include "RenderTargets.h"
#include "DebugDraw.h"
#include "DynamicResolution.h"
#include "../rhi/RHI.h"
#include "../scene/Scene.h"
#include "../assets/Mesh.h"
#include <functional>
#include <string>
#include <unordered_map>
#include <vector>
namespace nx {
class JobSystem;
constexpr uint32_t kDFGLutSize=32;

struct GpuMesh { rhi::BufferHandle vb, ib; uint32_t indexCount=0; AABB bounds{}; rhi::BufferHandle skinVb; size_t bytes=0; };   // skinVb: valid for meshes with JOINTS/WEIGHTS (Stage 7)
constexpr uint32_t kNoSkin=0xFFFFFFFFu;
struct Drawable { GpuMesh mesh; Entity entity; MaterialHandle material; bool castShadows=true; bool visible=true;
                  uint32_t skin=kNoSkin;    // Stage 7: skin slot (createSkin): GPU palette skinning or, for CPU-skinned slots, bounds only
                  uint32_t dyn=kNoSkin;
                  float wind=0.f;
                  bool occluder=false; float occluderInset=.85f;
                  // Stage 10.2 LOD: lodGroup = Renderer::createLodGroup id (levels[0] is the mesh the drawable was created with); lodOverride = createLodOverride id.
                  // The remaining fields are runtime state owned by the renderer.
                  uint32_t lodGroup=0xFFFFFFFFu, lodOverride=0xFFFFFFFFu; uint8_t lodLevel=0, lodPrev=0; float lodFade=1.f;
                  uint8_t lodAux=0 /*1 = outgoing cross-fade copy, 2 = shadow-LOD proxy (frame-local)*/, fadeMode=0 /*0 none, 1 fading in, 2 fading out (frame-local)*/; bool noShadow=false; };   // Stage 10.2: occluder=true: rasterised into the software occlusion buffer (box-like meshes only)        // Stage 9.4: vertex-shader sway amount (0 = off, ~1 = a grass blade); needs settings.wind.strength > 0  // Stage 7: dynamic mesh slot (CPU skinning fallback): vb is replaced every frame by the slot's ring buffer
// visible=false: skipped everywhere (also shadows); invalid material -> M_Default
// Per-object LOD configuration (Inspector: LodGroup component). Fields at their default/negative value follow RenderSettings::lod.
struct LodOverride { bool enabled=true; float bias=1.f; int mode=-1 /*-1 global, 0 screen size, 1 distance*/; bool customThresholds=false; float screen[3]={.30f,.12f,.04f}, distance[3]={20.f,45.f,90.f};
                     int crossFade=-1 /*-1 global, 0 off, 1 on*/, shadowOffset=-1 /*-1 global*/; float cullScreenSize=-1.f /*-1 global*/; };
// Stage 10.2: per-object local light lists in two flat arrays (was one heap-allocated vector per object per frame).
struct LightLists { std::vector<uint8_t> ids, counts; void assign(size_t n){ ids.assign(n*kMaxLightsPerInstance,0); counts.assign(n,0); }
  uint32_t count(size_t i)const{ return counts[i]; } const uint8_t* data(size_t i)const{ return &ids[i*kMaxLightsPerInstance]; } };
struct ReflectionProbeDesc { Vec3 position{}; Vec3 boxMin{-5,-5,-5}, boxMax{5,5,5}; float intensity=1.f; bool parallax=true; };
struct ProbeHandle { uint32_t index=0xFFFFFFFFu, gen=0; bool valid()const{ return index!=0xFFFFFFFFu; } };
struct RenderStats {
  uint32_t drawn=0, culled=0, translucent=0, skipped=0;
  uint32_t pipelineSwitches=0, materialSwitches=0, textureBinds=0, vertexBufferBinds=0, materialUploads=0;
  uint32_t drawCalls=0, instancedDraws=0, passes=0, particles=0, particleBatches=0;                  // drawCalls: every draw* call of the frame
  uint32_t skinnedDrawn=0, skinPalettes=0, skinBytes=0, skinCulled=0; // Stage 7: GPU-skinned instances drawn, palettes uploaded this frame, bytes of bone matrices, skinned drawables culled
  uint32_t lightsVisible=0, lightsShadowed=0, shadowViews=0, shadowCasters=0, shadowDrawCalls=0, probeFaces=0, planarReflections=0, refractionCopies=0;
  uint32_t textureUpgrades=0, textureDowngrades=0, streamedTextures=0; size_t textureBytes=0, meshBytes=0, textureSavedBytes=0; float memoryPressure=0.f;   // Stage 10.2 memory
  uint32_t triangles=0, lodSwitches=0, lodFading=0, lodShadowProxies=0, lodCulled=0, lodLevelCount[4]={0,0,0,0};   // Stage 10.2 (triangles: main-pass triangles submitted)
  uint32_t boundsReused=0, bvhNodes=0, bvhVisited=0, bvhRebuilds=0, bvhRefits=0, occluders=0, occlusionTested=0, occluded=0, smallCulled=0;   // Stage 10.2 visibility
  uint32_t renderWidth=0, renderHeight=0; float renderScale=1.f; size_t renderTargetBytes=0;
};

class Renderer {
public:
  explicit Renderer(rhi::IRenderDevice& dev,size_t textureBudgetBytes=256u<<20);
  ~Renderer();
  GpuMesh uploadMesh(const MeshData& m);
  void releaseMesh(GpuMesh& m);
  // Stage 10.2 memory: budget per category (textures / meshes / render targets ...). configureMemory adapts the limits and the texture size cap to the device
  // (physicalBytes: RAM of the device; availableBytes: what the OS says this process may still allocate, 0 = unknown). trimMemory is the reaction to an OS memory warning.
  MemoryBudget& memory(){ return memory_; } const MemoryBudget& memory()const{ return memory_; }
  void configureMemory(uint64_t physicalBytes,uint64_t availableBytes=0);
  void trimMemory(MemoryPressure level);
  TextureId createCheckerTexture(uint32_t size=256,uint32_t cell=32);   // sRGB base-colour checker (+1 ref)
  TextureManager& textures(){ return textures_; }
  MaterialLibrary& materials(){ return materials_; }
  void add(const Drawable& d){ drawables_.push_back(d); }
  // Stage 10.2 LOD groups: levels[0] = full detail, then coarser levels (max 4). All levels are given the bounds of level 0 so culling does not depend on the level.
  // The renderer does not own the meshes (the creator releases them after releaseLodGroup / after the drawables are gone).
  uint32_t createLodGroup(const std::vector<GpuMesh>& levels);
  void releaseLodGroup(uint32_t id);
  uint32_t lodLevelCount(uint32_t id)const{ return id<lodGroups_.size()&&lodGroups_[id].used?(uint32_t)lodGroups_[id].levels.size():0u; }
  uint32_t createLodOverride(const LodOverride& o);
  void setLodOverride(uint32_t id,const LodOverride& o);
  void releaseLodOverride(uint32_t id);
  size_t drawableCount()const{ return drawables_.size(); }
  size_t removeDeadDrawables(const Scene& scene);   // drops drawables whose entity was destroyed; returns count
  size_t removeDrawablesFor(Entity e);              // drops every drawable attached to exactly this entity
  template<class F> void forEachDrawable(F&& f){ for(Drawable& d:drawables_) f(d); }
  template<class F> void forEachDrawable(F&& f)const{ for(const Drawable& d:drawables_) f(d); }
  // ---- skinning (Stage 7) ----
  // A skin slot holds the bone palette (one 4x4 matrix per joint = global * inverseBind, skeleton space) of one animated mesh instance. Drawables that
  // reference it (Drawable::skin) are drawn with the skinned vertex functions; the palette is uploaded only for skinned drawables that are visible
  // to the camera or can cast a visible shadow. cpuMode slots carry only culling bounds (the animation system skins on the CPU into a dynamic mesh).
  uint32_t createSkin(uint32_t jointCount,bool cpuMode=false);   // kNoSkin when jointCount > kMaxSkinJoints (GPU mode) or the device cannot skin
  void destroySkin(uint32_t slot);
  bool setSkinPalette(uint32_t slot,const Mat4* palette,uint32_t count);   // count must equal jointCount
  void setSkinBounds(uint32_t slot,const AABB& modelSpaceBounds);          // culling box of the posed mesh in the drawable entity's space
  bool skinAlive(uint32_t slot)const{ return slot<skins_.size()&&skins_[slot].used; }
  bool gpuSkinningAvailable()const{ return dev_.caps().gpuSkinning; }
  uint32_t createDynamicMesh(size_t vertexCount);                // ring of per-frame vertex buffers (CPU skinning fallback)
  bool updateDynamicMesh(uint32_t id,const Vertex* v,size_t count);
  void destroyDynamicMesh(uint32_t id);
  // ---- particles (Stage 9.2) ----
  // submitParticles: instanced sprites for THIS frame (call before render(); the list is cleared by render()). Drawn in the HDR lighting pass after the
  // translucent meshes, depth-tested against the scene, no depth write. additive: dst += src, otherwise premultiplied alpha. texture invalid = soft round sprite.
  // Batches submitted in order are drawn in order (sort emitters back-to-front yourself if they overlap). Counts above kMaxParticleInstances are clipped.
  static constexpr uint32_t kMaxParticleInstances=65536;
  // GPU-simulated particles (Stage 9.4): `ring` holds one instance buffer per frame in flight (written by a compute job of the same frame; ParticleInstanceGPU layout). Drawn like
  // submitParticles batches (same pass, same blending); `count` instances are drawn (dead slots are zero-size quads).
  void submitParticleBuffer(const rhi::BufferHandle* ring,uint32_t ringSize,uint32_t count,TextureId texture,bool additive,uint32_t sheetCols=1,uint32_t sheetRows=1);
  // Compute jobs run right after the GPU frame begins (before every render pass), in submission order; the list is cleared by render(). `owner` lets a system cancel its jobs
  // (removeComputeJobs) before destroying the buffers they touch. The job receives the ring index of this frame (frame % framesInFlight).
  using ComputeJob=std::function<void(rhi::IRenderDevice&,uint32_t frameRing)>;
  void addComputeJob(const void* owner,ComputeJob job); void removeComputeJobs(const void* owner);
  void removeParticleBuffers(const rhi::BufferHandle* ring,uint32_t n);          // drops queued GPU batches that read these buffers (call before destroying them)
  rhi::IRenderDevice& device(){ return dev_; } bool computeSupported()const{ return dev_.caps().compute; } uint32_t frameRing()const{ return (uint32_t)(frame_%std::max(1u,dev_.caps().framesInFlight)); }
  void submitParticles(const ParticleInstanceGPU* data,uint32_t count,TextureId texture,bool additive,uint32_t sheetCols=1,uint32_t sheetRows=1);
  // Editor overlay (grid, axes, bounds, gizmos): lines drawn on top of the final image in an extra pass. nullptr = none.
  void setDebugDraw(const DebugDraw* dd){ debugDraw_=dd; }
  void resize(uint32_t w,uint32_t h){ w_=w?w:1; h_=h?h:1; dev_.resize(w_,h_); }
  void setJobSystem(JobSystem* js){ jobs_=js; }          // optional: parallel culling for large scenes

  RenderSettings settings=RenderSettings::preset(QualityLevel::High);   // edit freely, applied on the next frame
  // ---- lights ----
  LightHandle addLight(const LightDesc& l);
  bool removeLight(LightHandle h);
  LightDesc* light(LightHandle h);
  LightHandle sunLight()const{ return sun_; }            // directional light created by the renderer, driven by the sky
  size_t lightCount()const;
  // ---- environment ----
  ProbeHandle addReflectionProbe(const ReflectionProbeDesc& d);   // captured on the GPU over the next frames
  bool removeReflectionProbe(ProbeHandle h);
  void requestProbeCapture(ProbeHandle h={});           // invalid handle = all probes (e.g. after moving objects)
  bool probeReady(ProbeHandle h)const;
  bool skyProbeReady()const{ return skyProbe_.ready; }
  void setSkyTexture(TextureId equirect);                // optional LDR equirectangular sky (BaseColor usage); invalid = procedural
  const SkyState& skyState()const{ return sky_; }
  PostProcessStack& postProcess(){ return post_; }
  RenderTargetPool& renderTargets(){ return targets_; }

  // Culls against scene world matrices (call scene.updateTransforms() first) and renders one frame.
  RenderStats render(const Scene& scene,const Camera& cam);
  const RenderStats& stats()const{ return stats_; }
  const std::vector<std::string>& lastFramePasses()const{ return passLog_; }   // pass names in submission order
  uint32_t pipelinesCreated()const{ return pipelinesCreated_; }
  TextureId dfgLut()const{ return dfgLut_; }
  float dynamicScale()const{ return dynres_.scale(); }
  const std::vector<InstanceGPU>& lastInstances()const{ return instances_; }   // CPU copy of the last frame's instance data

private:
  friend class RendererPostContext;
  enum class PassKind:uint8_t { Shadow, Prepass, Main, Capture };
  struct DrawItem { uint64_t key; uint32_t drawable; float depth; };
  struct Batch { uint32_t drawable, firstInstance, count; };
  struct LightSlot { LightDesc desc; uint32_t gen=0; bool used=false; };
  struct Probe { ReflectionProbeDesc desc; uint32_t gen=0, res=0, facesDone=0, mips=0; bool used=false, ready=false, pending=true;
                 rhi::TextureHandle capture, filtered; std::string name; };
  struct FrameState;                                     // per-frame scratch (Renderer.cpp)
  rhi::PipelineHandle meshPipeline(PassKind k,BlendMode b,bool twoSided,bool mrt,bool prepass,bool skinned=false,bool fade=false);
  rhi::PipelineHandle fullscreenPipeline(const char* fs,const rhi::PixelFormat* formats,uint32_t count,rhi::BlendMode blend,
                                         bool depth,bool mrtSkyMask=false);
  void fullscreenPass(const char* name,const char* fs,rhi::TextureHandle out,uint32_t level,uint32_t slice,
                      std::initializer_list<rhi::TextureHandle> inputs,const void* params,size_t bytes,rhi::BlendMode blend=rhi::BlendMode::Opaque);
  void ensureFrameBuffers(size_t instanceCount);
  void ensureBoneBuffers(size_t matrixCount);
  bool gpuSkinned(const Drawable& d)const{ return d.skin<skins_.size()&&skins_[d.skin].used&&!skins_[d.skin].cpu&&d.mesh.skinVb.valid(); }
  uint32_t boneBase(uint32_t slot);                     // first matrix of the slot's palette in this frame's bone buffer (appends it once per frame)
  void renderPlanarReflection(FrameState& fs,const Scene& scene);   // Stage 9.5
  void bindSceneGlobals(const FrameState& fs,const void* frame,size_t frameBytes);
  void drawBatches(const FrameState& fs,const std::vector<Batch>& batches,PassKind kind,bool mrt,bool prepass,const Scene& scene);
  uint32_t writeInstance(FrameState& fs,const Scene& scene,uint32_t drawable,uint32_t lightCount,const uint8_t* lights,uint32_t probe);
  void buildBatches(FrameState& fs,const Scene& scene,const std::vector<DrawItem>& items,std::vector<Batch>& out,bool instancing,
                    const LightLists* lightLists,const std::vector<uint8_t>* probeOf,bool depthOnly=false);
  void captureProbes(FrameState& fs,const Scene& scene);
  void applyLod(const Camera& cam,const FrameState& fs,size_t& n);
  void prefilterProbe(Probe& p);
  void fillFrameUniforms(FrameUniforms& fu,const Mat4& view,const Mat4& proj,Vec3 eye,float nearZ,float farZ,uint32_t w,uint32_t h,const FrameState& fs,bool forCapture);
  rhi::TextureHandle rt(const std::string& name,uint32_t w,uint32_t h,rhi::PixelFormat f,uint32_t mips=1,rhi::TextureType t=rhi::TextureType::Tex2D);
  void beginPass(rhi::RenderPassDesc& d);

  rhi::IRenderDevice& dev_; TextureManager textures_; MaterialLibrary materials_; RenderTargetPool targets_; PostProcessStack post_;
  std::unordered_map<uint64_t,rhi::PipelineHandle> meshPipelines_; std::unordered_map<std::string,rhi::PipelineHandle> fsPipelines_;
  uint32_t pipelinesCreated_=0;
  std::vector<Drawable> drawables_; std::vector<uint8_t> visible_; std::vector<AABB> worldBounds_;
  struct BoundsCache { AABB local{}; uint32_t ver=0, gen=0xFFFFFFFFu; };   // Stage 10.2: world bounds are recomputed only when the node's world matrix (ver) or the mesh bounds changed
  struct LodGroupRec { std::vector<GpuMesh> levels; bool used=false; };
  std::vector<LodGroupRec> lodGroups_; std::vector<uint32_t> freeLodGroups_; std::vector<std::pair<LodOverride,bool>> lodOverrides_; std::vector<uint32_t> freeLodOverrides_; size_t lodGhosts_=0; bool suppressFade_=false;
  MemoryBudget memory_; MemoryPressure lastPressure_=MemoryPressure::Normal; std::vector<MaterialHandle> matSeen_; std::vector<float> matDemand_; std::vector<uint32_t> matTouched_;
  void streamTextures(const FrameState& fs,size_t n);
  std::vector<BoundsCache> boundsCache_; std::vector<uint8_t> prevState_; Bvh bvh_; uint32_t bvhAge_=0; size_t bvhN_=0; OcclusionCuller occlusion_;
  std::vector<DrawItem> opaque_, translucent_;
  std::vector<LightSlot> lights_; LightHandle sun_;
  std::vector<Probe> probes_; Probe skyProbe_; Vec3 skyProbeSun_{0,0,0}; float skyProbeKey_=-1.f; TextureId skyMap_;
  TextureId dfgLut_; rhi::SamplerHandle clampSampler_, shadowSampler_;
  std::vector<rhi::BufferHandle> instanceBuffers_, frameBuffers_; size_t instanceCapacity_=0;
  std::vector<InstanceGPU> instances_;
  struct SkinSlot { std::vector<float> palette; uint32_t joints=0; AABB bounds{}; bool hasBounds=false, used=false, cpu=false; uint64_t stamp=0; uint32_t base=0; };
  struct DynMesh { std::vector<rhi::BufferHandle> ring; size_t count=0; bool used=false, dirty=false; std::vector<Vertex> pending; };   // pending: latest CPU-skinned vertices, uploaded inside the frame
  std::vector<SkinSlot> skins_; std::vector<uint32_t> freeSkins_; std::vector<DynMesh> dyns_; std::vector<uint32_t> freeDyns_;
  std::vector<float> boneScratch_; std::vector<rhi::BufferHandle> boneBuffers_; size_t boneCapacity_=0; bool boneFrozen_=false;
  DynamicResolution dynres_; SkyState sky_; Mat4 prevViewProj_; bool havePrev_=false;
  JobSystem* jobs_=nullptr; uint64_t frame_=0; uint32_t w_=1,h_=1; float time_=0; RenderStats stats_;
  std::vector<std::string> passLog_;
  struct ParticleBatchRec { uint32_t first=0, count=0; TextureId tex; bool additive=false; uint32_t cols=1, rows=1; rhi::BufferHandle ext[4]; uint32_t extN=0; };   // extN>0: GPU-simulated, instances live in ext[frame % extN]
  std::vector<std::pair<const void*,ComputeJob>> computeJobs_;
  std::vector<ParticleInstanceGPU> particleInst_; std::vector<ParticleBatchRec> particleBatches_;
  std::vector<rhi::BufferHandle> particleBuffers_; size_t particleCapacity_=0; rhi::PipelineHandle particlePipes_[4]; rhi::SamplerHandle particleSampler_;
  void uploadParticles(); void drawParticles(const FrameState& fs);
  const DebugDraw* debugDraw_=nullptr; rhi::PipelineHandle debugPipe_; std::vector<rhi::BufferHandle> debugBuffers_; size_t debugCapacity_=0;
  void drawDebugOverlay(const Mat4& vp,uint32_t w,uint32_t h);
  rhi::PipelineHandle curPipe_;                          // filters redundant setPipeline within a pass
  FrameUniforms curFrame_{};                             // frame constants bound to fullscreen passes
};
}
