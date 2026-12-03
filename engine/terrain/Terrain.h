#pragma once
// Stage 9.2 terrain data (CPU only, no renderer): height field, texture layers + splat weights, generation, import / export, brushes, paint, resample,
// patches for undo, hardened binary save / load (".nxterrain"). Local space: origin at the (x=0,z=0) corner, +x / +z up to sizeX / sizeZ, y = height.
// Rendering (chunks, LOD, culling, baked splat textures) lives in TerrainSystem; queries (height / normal / raycast) work without a renderer.
#include "../core/Math.h"
#include <algorithm>
#include <cstdint>
#include <string>
#include <vector>
namespace nx::terrain {
constexpr int kMaxLayers=8, kMinResolution=9, kMaxResolution=2049, kMinSplat=16, kMaxSplat=1024; constexpr float kMaxHeight=5000.f;
struct TerrainLayer { std::string name="Layer", texture; Vec3 color{.5f,.5f,.5f}; float tileSize=4.f, roughness=.9f, metallic=0.f;   // tileSize: metres per texture repeat
  bool operator==(const TerrainLayer& o)const{ return name==o.name&&texture==o.texture&&color.x==o.color.x&&color.y==o.color.y&&color.z==o.color.z&&tileSize==o.tileSize&&roughness==o.roughness&&metallic==o.metallic; } };
struct GenParams { uint32_t seed=1; int octaves=5; float frequency=3.f, persistence=.5f, lacunarity=2.f, heightRange=40.f, baseHeight=0.f; bool ridged=false; float islandFalloff=0.f; int thermalIterations=0; float talus=.7f; };
enum class BrushMode:uint8_t { Raise, Lower, Smooth, Flatten, SetHeight, Noise };
const char* toString(BrushMode m); bool brushModeFromString(const std::string& s,BrushMode& out);
struct Brush { BrushMode mode=BrushMode::Raise; float radius=8.f, strength=1.f /*metres for Raise / Lower / Noise, 0..1 blend otherwise*/, falloff=.5f /*0 hard edge .. 1 fully smooth*/, target=0.f /*Flatten / SetHeight*/; };
struct Rect { int x0=0,z0=0,x1=-1,z1=-1; bool empty()const{ return x1<x0||z1<z0; } void add(int x,int z){ if(empty()){ x0=x1=x; z0=z1=z; } else { x0=std::min(x0,x); x1=std::max(x1,x); z0=std::min(z0,z); z1=std::max(z1,z); } }
  void add(const Rect& r){ if(r.empty()) return; add(r.x0,r.z0); add(r.x1,r.z1); } };
struct Patch { Rect hr, sr; std::vector<float> heights; std::vector<uint8_t> weights; int layers=0; size_t bytes()const{ return heights.size()*4+weights.size(); } };   // undo / redo of an edit

class Terrain {
public:
  bool create(int resolution,float sizeX,float sizeZ,int splatRes=256,std::string* err=nullptr);   // flat at 0, one grass layer
  bool valid()const{ return res_>=kMinResolution; }
  int resolution()const{ return res_; } int splatResolution()const{ return splat_; } float sizeX()const{ return sx_; } float sizeZ()const{ return sz_; }
  float cellX()const{ return res_>1?sx_/(float)(res_-1):1.f; } float cellZ()const{ return res_>1?sz_/(float)(res_-1):1.f; }
  float vertexHeight(int ix,int iz)const{ ix=std::max(0,std::min(res_-1,ix)); iz=std::max(0,std::min(res_-1,iz)); return h_[(size_t)iz*res_+ix]; }
  const std::vector<float>& heights()const{ return h_; }
  bool contains(float x,float z)const{ return x>=0&&z>=0&&x<=sx_&&z<=sz_; }
  float height(float x,float z)const;                       // bilinear, clamped to the terrain (outside = nearest edge); NaN input -> 0
  Vec3 normal(float x,float z)const; float slopeDeg(float x,float z)const;
  AABB bounds()const;                                       // local space, exact (cached until edited)
  // ---- creation / import / export ----
  void generate(const GenParams& g);
  bool importRaw16(const uint8_t* data,size_t size,int w,int h,bool littleEndian,float minH,float maxH,std::string* err=nullptr);   // size must be w*h*2
  bool importRaw8(const uint8_t* data,size_t size,int w,int h,float minH,float maxH,std::string* err=nullptr);
  bool importImageFile(const std::string& path,float minH,float maxH,std::string* err=nullptr);   // PNG / JPEG; red channel, 8 bit (use RAW16 for precision)
  std::vector<uint8_t> exportRaw16(float minH,float maxH,bool littleEndian=true)const;
  bool resample(int newResolution,std::string* err=nullptr);
  void setSize(float sizeX,float sizeZ){ if(sizeX>0&&sizeZ>0&&sizeX<1e6f&&sizeZ<1e6f){ sx_=sizeX; sz_=sizeZ; markAll(); } }
  // ---- editing ----
  Rect applyBrush(float x,float z,const Brush& b);          // returns the modified vertex rect (empty when nothing changed)
  // ---- layers / painting ----
  const std::vector<TerrainLayer>& layers()const{ return layers_; }
  bool addLayer(const TerrainLayer& l,std::string* err=nullptr); bool setLayer(int i,const TerrainLayer& l); bool removeLayer(int i,std::string* err=nullptr);
  float weight(int layer,float x,float z)const;             // bilinear splat weight 0..1
  Rect paint(float x,float z,int layer,float radius,float strength,float falloff);   // returns the modified splat rect (texels)
  Rect paintByRules(int layer,float minSlopeDeg,float maxSlopeDeg,float minHeight,float maxHeight,float strength);   // whole-terrain automatic painting
  Rect fillLayer(int layer);                                // 100% of one layer everywhere
  const std::vector<uint8_t>& splat(int layer)const{ return w_[(size_t)layer]; }
  // ---- undo ----
  Patch capture(const Rect& heightRect,const Rect& splatRect)const; void apply(const Patch& p);   // apply swaps contents: call capture() first to build the inverse
  // ---- dirty tracking (renderer) ----
  uint64_t version()const{ return version_; } Rect takeDirtyHeights(){ Rect r=dirtyH_; dirtyH_=Rect{}; return r; } Rect takeDirtySplat(){ Rect r=dirtyS_; dirtyS_=Rect{}; return r; }
  void markAll(){ dirtyH_=Rect{0,0,res_-1,res_-1}; dirtyS_=Rect{0,0,splat_-1,splat_-1}; touch(); }
  // ---- queries ----
  bool raycast(const Ray& r,float maxDist,Vec3& hit,float* dist=nullptr)const;   // local space ray
  size_t memoryBytes()const;
  // ---- persistence (.nxterrain) ----
  std::vector<uint8_t> toBytes()const; bool fromBytes(const uint8_t* data,size_t size,std::string* err=nullptr);
  bool save(const std::string& absPath,std::string* err=nullptr)const;   // atomic (temp + rename)
  bool load(const std::string& absPath,std::string* err=nullptr);        // a failed load leaves *this unchanged
private:
  void touch(){ version_++; boundsOk_=false; }
  void normalizeTexel(size_t t);
  int res_=0, splat_=0; float sx_=0, sz_=0; std::vector<float> h_; std::vector<TerrainLayer> layers_; std::vector<std::vector<uint8_t>> w_;
  uint64_t version_=1; Rect dirtyH_, dirtyS_; mutable AABB bounds_{}; mutable bool boundsOk_=false;
};
}
