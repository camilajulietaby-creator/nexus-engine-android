#pragma once
// Stage 9.2 terrain runtime: owns the Terrain data of every Terrain component of a World, streams chunk entities + meshes around the camera (draw distance),
// picks the LOD per chunk (hysteresis), builds / rebuilds a limited number of chunks per frame, bakes the splat weights of a chunk into its albedo texture
// (existing PBR material, so no terrain-specific shader is needed) and exposes height / normal / raycast / brush / paint queries in WORLD space.
// Culling: chunks are Drawables with exact chunk bounds, the Renderer frustum-culls them like any mesh. Main thread only.
#include "Terrain.h"
#include "TerrainMesh.h"
#include "../navigation/NavMesh.h"
#include "../render/Camera.h"
#include "../physics/Shapes.h"
#include "../world/World.h"
#include <map>
#include <memory>
#include <unordered_map>
#include <unordered_set>
namespace nx::phys { class ScenePhysics; }
namespace nx::terrain {
struct TerrainStats { size_t terrains=0, chunksTotal=0, chunksResident=0, chunksHidden=0, builds=0, bakes=0, triangles=0, meshBytes=0, textureBytes=0, dataBytes=0; size_t lod[6]={0,0,0,0,0,0}; double updateMs=0; };
// Frozen snapshot of the terrains' transforms for many world-space samples (vegetation scatter, water bake): avoids one matrix inverse per sample.
class GroundSampler {
public:
  bool sample(float wx,float wz,float& wy,Vec3* normal=nullptr,int layer=-1,float* weight=nullptr)const;
  bool empty()const{ return e_.empty(); }
private:
  friend class TerrainSystem; struct E { const Terrain* t; Mat4 W, inv; Vec3 origin; }; std::vector<E> e_;
};
class TerrainSystem {
public:
  explicit TerrainSystem(World& w);
  bool splatShader=false;                           // Stage 9.5: per-pixel splat in the fragment shader (<= 4 layers; Metal UNVERIFIED) instead of the baked albedo; switching rebuilds the chunks
  float distanceScale=1.f;                          // governor: multiplies drawDistance / lodDistance of every Terrain
  ~TerrainSystem();
  // Call once per frame before Renderer::render (after World::sync). cam: LOD / streaming reference. Safe to call with no terrains.
  void update(const Camera& cam);
  void reset();                                            // releases every mesh / texture / material / entity this system created
  // ---- data ----
  Terrain* terrain(ObjectId id); const Terrain* terrain(ObjectId id)const;
  // Collision geometry (Stage 9.4): the heightfield as a triangle mesh in the OBJECT's local space (x,z in [0,size], y = height), at most maxCellsPerSide x maxCellsPerSide cells
  // (coarser than the render mesh on big terrains: 128 -> 32 768 triangles). version = data version (0 when the object has no loaded terrain). Hook it into ScenePhysics with bindPhysics().
  std::shared_ptr<const phys::TriMesh> collisionMesh(ObjectId id,int maxCellsPerSide=128,std::string* err=nullptr); uint64_t colliderVersion(ObjectId id)const;
  void bindPhysics(phys::ScenePhysics* p);
  bool create(ObjectId id,int resolution,float sizeX,float sizeZ,const GenParams* gen=nullptr,std::string* err=nullptr);   // adds the component when missing; data stays in memory until save()
  bool save(ObjectId id,std::string* err=nullptr);         // writes to the component's asset path
  bool reload(ObjectId id,std::string* err=nullptr);
  bool importHeightmap(ObjectId id,const std::string& path,float minH,float maxH,std::string* err=nullptr);   // .r16 / .raw (16 bit little endian, square) / .png / .jpg
  // ---- world-space queries ----
  bool heightAt(ObjectId id,float wx,float wz,float& wy)const; bool normalAt(ObjectId id,float wx,float wz,Vec3& n)const;
  bool raycast(ObjectId id,const Ray& worldRay,float maxDist,Vec3& hit)const;
  bool heightAny(float wx,float wz,float& wy,Vec3* normal=nullptr)const;   // highest terrain under (x,z) over every Terrain object
  // Highest terrain under (x,z): height, normal and (optionally) the weight of a splat layer there. Used by vegetation and water.
  GroundSampler sampler()const;                                           // valid until the terrains change / the system updates
  bool sampleAny(float wx,float wz,float& wy,Vec3* normal=nullptr,int layer=-1,float* weight=nullptr)const;
  bool raycastAll(const Ray& worldRay,float maxDist,ObjectId& which,Vec3& hit)const;
  // ---- editing (world-space position; radius in terrain-local metres). The Rect is in vertex / splat texels (empty: nothing changed). ----
  Rect brush(ObjectId id,Vec3 worldPos,const Brush& b); Rect paint(ObjectId id,Vec3 worldPos,int layer,float radius,float strength,float falloff);
  // ---- navigation ----
  const nav::IGeometrySource* navSource()const{ return &navSrc_; }
  uint64_t versionSum()const{ uint64_t s=0; for(auto& kv:inst_) s=s*1000003u+kv.second.data.version()+kv.first; return s; }   // changes whenever any terrain is edited / (re)loaded
  const TerrainStats& stats()const{ return stats_; }
  std::vector<std::string> issues()const{ return issues_; }
  struct ChunkDebug { int cx, cz, lod; bool resident, hidden; }; std::vector<ChunkDebug> chunks(ObjectId id)const;
private:
  struct Chunk { Entity ent; GpuMesh mesh; MaterialHandle mat; TextureId tex; TextureId lt[4]; int lod=-1; bool resident=false, meshDirty=true, bakeDirty=true, hidden=false; float lo=0,hi=0; float dist=0; };
  struct Inst { Terrain data; TerrainC applied; bool loaded=false, failed=false; std::string loadedAsset; std::vector<Chunk> chunks; int ncx=0,ncz=0; MaterialHandle baseMat; bool splatApplied=false; bool visibleApplied=true; uint64_t seenVersion=0; };
  struct NavSrc:nav::IGeometrySource { const TerrainSystem* s=nullptr; bool ground(float x,float z,float yTop,float yBottom,float& y,Vec3& n)const override; bool headroom(float,float,float,float)const override{ return true; } };
  void bakeSplat(ObjectId id,Inst& I,int cx,int cz,Chunk& c);
  Inst* inst(ObjectId id); const Inst* inst(ObjectId id)const;
  void unloadChunk(Inst& I,Chunk& c); void unloadAll(ObjectId id,Inst& I,bool keepData);
  void bake(ObjectId id,Inst& I,int cx,int cz,Chunk& c);
  const Image* layerImage(const std::string& path);
  void report(const std::string& key,const std::string& msg);
  bool toLocal(const Inst&,ObjectId,Vec3 w,Vec3& l)const;
  World& w_; std::unordered_map<ObjectId,Inst> inst_; TerrainStats stats_; std::vector<std::string> issues_; std::unordered_set<std::string> reported_;
  std::unordered_map<std::string,std::shared_ptr<Image>> images_; NavSrc navSrc_; bool gc_=false;
};
}
