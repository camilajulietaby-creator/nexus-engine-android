#pragma once
// Stage 9.3 vegetation runtime. Each object with a Vegetation component is one LAYER (one species): a deterministic scatter (jittered grid + noise clumping + slope / height /
// terrain-layer rules, ground from the Terrain objects) is generated once and cached; every frame the nearest instances inside the draw distance and view cone (up to
// maxVisible) are mapped to pooled entities whose drawables share meshes and materials, so the Renderer's existing GPU instancing draws each (mesh, material) in one instanced
// call. LOD: two meshes per part, switched by distance. Wind: whole-plant sway applied on the CPU to the nearest instances. Main thread only.
#include "../render/Camera.h"
#include "../terrain/TerrainSystem.h"
#include "../world/World.h"
#include <unordered_map>
namespace nx::vegetation {
struct VegetationSettings { bool enabled=true; float windDirection=0.f /*deg, 0 = +X*/, windSpeed=1.f /*animation speed multiplier*/, windStrength=1.f /*global multiplier*/, windDistance=45.f; int maxWindInstances=700;
  bool gpuWind=false /* vertex-shader sway (Metal; UNVERIFIED on device) instead of the CPU transform animation */; bool impostors=true /* Stage 9.5: far LOD = textured crossed quads for trees / bushes */; float impostorDistance=1.6f /* x lodDistance */; float distanceScale=1.f /* governor: multiplies draw + LOD distances */, countScale=1.f /* governor: multiplies maxVisible */; };
struct VegetationStats { size_t layers=0, instances=0, active=0, slots=0, drawables=0, windAnimated=0, refused=0, rescatters=0, impostorsDrawn=0; double scatterMs=0, updateMs=0; };
class VegetationSystem {
public:
  VegetationSystem(World& w,terrain::TerrainSystem* terrain=nullptr);
  ~VegetationSystem();
  void setTerrain(terrain::TerrainSystem* t){ terrain_=t; }
  // Call every frame after TerrainSystem::update and before Renderer::render. time: seconds (drives wind; pass your own clock for determinism).
  void update(const Camera& cam,double time);
  void reset();                                   // releases every entity / mesh / material this system created
  VegetationSettings settings;
  size_t instanceCount(ObjectId id)const; size_t activeCount(ObjectId id)const;
  struct InstanceInfo { Vec3 position; float scale, yaw; }; bool instance(ObjectId id,size_t index,InstanceInfo& out)const;
  // Stage 9.5: solid trunks of tree layers near a point (spatial grid lookup), for VegetationPhysics.
  struct Trunk { ObjectId layer; uint32_t index; Vec3 position; float radius, height; };
  void trunksNear(Vec3 c,float r,std::vector<Trunk>& out)const;
  const VegetationStats& stats()const{ return stats_; }
  std::vector<std::string> issues()const{ return issues_; }
private:
  struct Inst { float x,y,z,yaw,scale,phase; Quat tilt; uint8_t variant; };
  struct Slot { Entity e; int variant=0; bool active=false, wind=false; uint32_t inst=0; int lod=0; };
  struct Part { bool imp=false; TextureId tex; GpuMesh mesh[2]; MaterialHandle mat[4]; bool leaf=true; };
  struct Key { VegetationC c; Vec3 centre; uint64_t tver=0; bool operator==(const Key& o)const{ return c==o.c&&centre.x==o.centre.x&&centre.y==o.centre.y&&centre.z==o.centre.z&&tver==o.tver; } };
  struct Layer { VegetationC resKey; bool res=false; std::vector<Part> parts; std::vector<Slot> slots; std::vector<uint32_t> freeSlots[4]; std::unordered_map<uint32_t,uint32_t> active;
    Key built, pending; bool scattered=false, haveBuilt=false; double pendingSince=0; std::vector<Inst> inst; std::unordered_map<int64_t,std::vector<uint32_t>> grid; bool hasImp=false; float flex=0, radius=1, windScale=1.f; std::unordered_map<uint32_t,int> lodOf; bool visible=true; };
  void unloadRes(Layer& L); void buildRes(ObjectId id,Layer& L,const VegetationC& c); void scatter(ObjectId id,Layer& L,const Key& k); Slot* newSlot(ObjectId id,Layer& L,int variant); void deactivate(Layer& L,uint32_t slot);
  void applyTransform(Layer& L,const Inst& I,Slot& s,double time,bool wind,float ws,float wdx,float wdz);
  World& w_; terrain::TerrainSystem* terrain_; std::unordered_map<ObjectId,Layer> layers_; std::unordered_map<uint32_t,std::pair<ObjectId,uint32_t>> entMap_; VegetationStats stats_; std::vector<std::string> issues_;
};
}
