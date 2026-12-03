#pragma once
// AssetManager: registry + cache of imported models (glTF / GLB / OBJ).
//  - Safe generational handles (stale handles never alias a reused slot).
//  - One entry per canonical path: loading the same file twice returns the same handle (+1 reference).
//  - Async loading: file I/O, parsing and image decoding run on a background loader thread; GPU work (mesh upload,
//    texture creation, Material Instances) happens on the calling thread in update(), because the RHI, TextureManager
//    and MaterialLibrary are main-thread objects. update() finalizes at most `maxFinalizePerUpdate` models per call.
//  - Dependencies: model -> Material Instances (owned by the model, children of the shared master "M_ImportedPBR")
//    -> textures (TextureManager, shared between models by file path, reference counted by the materials).
//  - Unloading: release() drops a reference; collectGarbage() frees GPU meshes and material instances of models with
//    no references; textures then become unreferenced cache entries in TextureManager (evictable / collectable).
// Not thread-safe itself: call every public method from one thread (the main/render thread).
#include "Model.h"
#include "../render/Renderer.h"
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <deque>
#include <mutex>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>
namespace nx {
struct ModelHandle { uint32_t index=0xFFFFFFFFu, gen=0; bool valid()const{ return index!=0xFFFFFFFFu; }
  bool operator==(const ModelHandle& o)const{ return index==o.index&&gen==o.gen; } bool operator!=(const ModelHandle& o)const{ return !(*this==o); } };
enum class AssetState:uint8_t { Invalid, Loading, Ready, Failed };
const char* toString(AssetState);

struct GpuPrimitive { GpuMesh mesh; MaterialHandle material; AABB bounds{}; std::vector<GpuMesh> lods; uint32_t lodGroup=0xFFFFFFFFu; };   // Stage 10.2: lods = coarser levels generated at load, lodGroup = Renderer LOD group (mesh = level 0)
struct ModelAsset {
  std::string key;                                        // canonical path (cache key)
  ModelData data;                                         // hierarchy, skins, animations, material descriptions, bounds;
                                                          // vertex/index arrays are freed after upload unless keepCpuGeometry
  std::vector<std::vector<GpuPrimitive>> meshes;          // [mesh][primitive]
  std::vector<MaterialHandle> materials;                  // one Material Instance per ModelData::materials entry
  MaterialHandle defaultMaterial;                         // for primitives without material
  std::vector<TextureId> textures;                        // distinct textures used (references are held by the materials)
  size_t meshBytes=0;                                     // GPU vertex + index bytes
};
// Scene objects created from a model. `nodes[i]` mirrors ModelData::nodes[i] (invalid if the node is not in the default scene).
// Stage 7: a skinned mesh instantiated for animation. Its drawables hang on ModelInstance::root (the skinned node's own transform is ignored, as the
// glTF spec says) and reference `slot` in the renderer. GPU mode: the renderer applies the palette in the vertex shader. CPU mode (cpu=true): the
// animation system skins into the dynamic meshes `dyn` (one per primitive, same order as ModelData::meshes[mesh].primitives, kNoSkin if skipped).
struct SkinPart { int node=-1, skin=-1, mesh=-1; uint32_t slot=0xFFFFFFFFu; bool cpu=false; std::vector<uint32_t> dyn; };
struct InstantiateOptions { bool skinned=false;          // false: skinned meshes are drawn in bind pose through a proxy entity (Stage 4 behaviour)
                            bool forceCpuSkinning=false; }; // true: never use the GPU path (tests, devices without GPU skinning)
struct ModelInstance { ModelHandle model; Entity root; std::vector<Entity> nodes; std::vector<Entity> skinnedMeshes; std::vector<SkinPart> skinParts;
                       bool valid()const{ return model.valid(); } };
struct AssetStats { uint32_t ready=0, loading=0, failed=0, instances=0; uint64_t requests=0, cacheHits=0, importsStarted=0,
                    importsSucceeded=0, importsFailed=0, unloaded=0; size_t meshBytes=0; };
// Stage 10.2: simplified LOD levels are generated from the CPU geometry when a model is uploaded (non-skinned primitives with at least minTriangles triangles);
// ratios are relative to the original triangle count. Costs load time and ~(sum of ratios) x the geometry memory; off by default.
struct AutoLodDesc { bool enabled=false; std::vector<float> ratios{.5f,.25f,.1f}; uint32_t minTriangles=300; };
struct AssetManagerDesc { bool backgroundThread=true; bool keepCpuGeometry=false; uint32_t maxFinalizePerUpdate=4; ModelImportOptions import; AutoLodDesc autoLod; };

class AssetManager {
public:
  explicit AssetManager(Renderer& renderer,const AssetManagerDesc& desc={});
  ~AssetManager();                                        // joins the loader thread, frees every model it still owns
  AssetManager(const AssetManager&)=delete; AssetManager& operator=(const AssetManager&)=delete;

  ModelHandle loadModel(const std::string& path,std::string* err=nullptr);   // blocking; returns +1 ref (also when Failed)
  ModelHandle loadModelAsync(const std::string& path);                       // non-blocking; +1 ref; Loading until update()
  size_t update();                                        // finalize completed loads (GPU upload); call once per frame
  bool waitIdle(std::chrono::milliseconds timeout=std::chrono::milliseconds(30000));   // finalize all pending loads
  bool waitFor(ModelHandle h,std::chrono::milliseconds timeout=std::chrono::milliseconds(30000));

  AssetState state(ModelHandle h)const;
  const std::string& error(ModelHandle h)const;           // reason of a Failed load
  const ModelAsset* get(ModelHandle h)const;              // non-null only when Ready; valid until the model is unloaded
  ModelHandle find(const std::string& path)const;
  uint32_t refCount(ModelHandle h)const;
  void addRef(ModelHandle h);
  void release(ModelHandle h);
  size_t collectGarbage();                                // unloads unreferenced Ready/Failed models; returns count

  ModelInstance instantiate(ModelHandle h,Scene& scene,Entity parent={},const InstantiateOptions& opt={});    // +1 ref on the model while the instance lives
  void destroyInstance(ModelInstance& inst,Scene& scene);

  AssetStats stats()const;                                // counters + current ready/loading/failed counts
  static std::string canonicalPath(const std::string& path);
private:
  struct Entry { std::string key; uint32_t gen=0, refs=0; AssetState st=AssetState::Invalid; std::string error;
                 ModelAsset asset; bool used=false; };
  struct Job { uint32_t index=0, gen=0; std::string path; };
  struct Result { uint32_t index=0, gen=0; bool ok=false; ModelData data; std::string error; };
  Entry* entry(ModelHandle h); const Entry* entry(ModelHandle h)const;
  ModelHandle acquire(const std::string& key,bool& created);
  void importNow(const std::string& path,Result& r);
  void finalize(Result& r);
  bool upload(Entry& e,ModelData&& data,std::string& err);
  void unload(Entry& e);
  MaterialHandle masterMaterial();
  void workerLoop();
  Renderer& renderer_; AssetManagerDesc desc_;
  std::deque<Entry> entries_;                             // deque: growth never moves entries (get() pointers stay valid)
  std::vector<uint32_t> free_; std::unordered_map<std::string,uint32_t> byKey_;
  std::mutex mu_; std::condition_variable cvJobs_, cvDone_; std::deque<Job> jobs_; std::deque<Result> done_; bool stop_=false;
  std::thread worker_; uint32_t inFlight_=0;              // jobs submitted and not yet finalized (main thread only)
  uint64_t serial_=0; AssetStats stats_;
};
}
