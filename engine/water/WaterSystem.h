#pragma once
// Stage 9.3 water runtime. One Water component = one rectangular body (axis aligned in world space, surface at the object's Y). Each body owns a CPU-animated vertex grid
// (up to 3 Gerstner waves, written every frame to a Renderer dynamic mesh) and a baked colour/opacity texture (depth gradient from the terrain below, shore foam) used by a
// translucent PBR material (so reflections come from the renderer's existing sky / probe / SSR path). There is NO dedicated water shader and no planar reflection / refraction.
// Mobile alternatives: wave animation can be frozen beyond `animDistance`, grid resolution and bake size are per body. Main thread only.
#include "../render/Camera.h"
#include "../terrain/TerrainSystem.h"
#include "../world/World.h"
#include "WaterSurface.h"
#include <unordered_map>
namespace nx::water {
struct WaterStats { size_t bodies=0, animated=0, frozen=0, vertices=0, bakes=0, rebuilds=0; double updateMs=0; };
class WaterSystem {
public:
  WaterSystem(World& w,terrain::TerrainSystem* terrain=nullptr);
  ~WaterSystem();
  void setTerrain(terrain::TerrainSystem* t){ terrain_=t; }
  bool reflections=true, refraction=true; float reflectionScale=.5f;   // Stage 9.5: planar reflection (Medium+ quality) / refraction (High+) of the first visible body's level; the renderer only runs them while a water material is visible
  float distanceScale=1.f;                        // governor: multiplies every body's animDistance (wave animation range)
  void update(const Camera& cam,double time);     // after TerrainSystem::update, before Renderer::render
  void reset();
  // ---- queries (world space; use the pose that was last drawn) ----
  bool surfaceHeight(ObjectId id,float wx,float wz,float& y)const;          // wave surface above (x,z) if inside the body
  bool surfaceAny(float wx,float wz,float& y,ObjectId* which=nullptr)const; // highest body covering (x,z)
  float depthAt(float wx,float wy,float wz)const;                           // metres below the water surface at that point (0 when not under any water)
  bool underwater(Vec3 p)const{ return depthAt(p.x,p.y,p.z)>0.f; }
  bool terrainDepth(ObjectId id,float wx,float wz,float& d)const;           // water surface (rest level) minus ground height; false if outside the body
  const WaterStats& stats()const{ return stats_; }
  std::vector<std::string> issues()const{ return issues_; }
private:
  struct Body { WaterC applied; Vec3 centre{}; bool built=false; GpuMesh mesh; uint32_t dyn=0xFFFFFFFFu; Entity ent; MaterialHandle mat; TextureId tex; std::vector<Vertex> verts; int N=0;
    uint64_t bakeTver=0; WaterC bakeC; Vec3 bakeCentre{}; bool baked=false; double pendingSince=0; bool pendingSet=false; double simTime=0; bool haveTime=false; WaveSet waves; float level=0; bool frozen=false; AABB bounds{}; };
  void build(ObjectId id,Body& b,const WaterC& c,Vec3 centre); void unload(Body& b); void bake(ObjectId id,Body& b,const WaterC& c,Vec3 centre); void fillVertices(Body& b,const WaterC& c,double t);
  World& w_; terrain::TerrainSystem* terrain_; std::unordered_map<ObjectId,Body> bodies_; WaterStats stats_; std::vector<std::string> issues_; bool gc_=false;
};
}
