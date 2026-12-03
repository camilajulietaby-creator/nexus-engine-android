#pragma once
// Material system (UE5-style): base Materials define blend mode, shading switches and default parameter values;
// Material Instances inherit from a Material or from another instance and override any subset of parameters
// and textures. Resolved parameters are packed into one GPU table (MaterialGPU[]) indexed per draw, with one
// copy per frame in flight; only dirty materials are re-uploaded.
#include "TextureManager.h"
#include <string>
#include <string_view>
#include <vector>
#include <unordered_map>
namespace nx {
enum class BlendMode:uint8_t { Opaque, Masked, Translucent };
enum class TextureSlot:uint8_t { BaseColor, Normal, Metallic, Roughness, AmbientOcclusion, Emissive, Count };  // == [[texture(n)]]
constexpr uint32_t kTextureSlotCount=(uint32_t)TextureSlot::Count;
TextureUsage usageFor(TextureSlot s);
const char* toString(TextureSlot s);
const char* toString(BlendMode b);

// Shading switches (static per material, like UE static switch parameters).
enum MaterialSwitch:uint32_t { kSwitchPackedORM=1u<<0,       // Metallic slot holds ORM (R=AO, G=Roughness, B=Metallic)
                               kSwitchNormalGreenDown=1u<<1, // DirectX-convention normal maps (UE); default is OpenGL (+Y up)
                               kSwitchUnlit=1u<<2,            // emissive + base colour only, no lighting
                               kSwitchMetalRoughGB=1u<<3,
                               kSwitchWater=1u<<4,
                               kSwitchSplat=1u<<5 };          // Stage 9.5: terrain splat: Base = RGBA layer weights, Normal / Metallic / Roughness / AO slots = layer 0..3 albedo (tiled by world XZ x UVTiling)          // Stage 9.4: water surface shading (fine ripple normals, Fresnel opacity, low roughness)   // glTF metallicRoughnessTexture in the Metallic slot (G=Roughness,
                                                              // B=Metallic); AO stays in its own slot (R). PackedORM wins if both set.
constexpr uint32_t kAllMaterialSwitches=kSwitchPackedORM|kSwitchNormalGreenDown|kSwitchUnlit|kSwitchMetalRoughGB|kSwitchWater|kSwitchSplat;
// Flags written to MaterialGPU::flags (switches + derived bits). Must match Shaders.metal.
enum MaterialGpuFlags:uint32_t { kGpuPackedORM=1u<<0, kGpuNormalGreenDown=1u<<1, kGpuUnlit=1u<<2, kGpuHasNormalMap=1u<<3,
                                 kGpuMasked=1u<<4, kGpuTranslucent=1u<<5, kGpuTwoSided=1u<<6, kGpuMetalRoughGB=1u<<7, kGpuWater=1u<<8, kGpuSplat=1u<<9 };

// GPU layout, identical to `struct MaterialParams` in Shaders.metal (float4 rows, 96 bytes).
struct MaterialGPU {
  float baseColor[4];    // linear RGB, a = Opacity
  float emissive[4];     // linear RGB colour, a = EmissiveIntensity
  float metallic, roughness, specular, normalStrength;
  float aoStrength, alphaCutoff, reserved0, reserved1;
  float uvTransform[4];  // tiling.xy, offset.xy
  uint32_t flags;
  uint32_t uvSets;       // bit n set -> texture slot n samples UV set 1 (u1,v1) instead of set 0
  uint32_t reserved2[2];
};
static_assert(sizeof(MaterialGPU)==96,"must match MaterialParams in Shaders.metal");
constexpr uint32_t kMaterialValueCount=20;   // float slots before `flags`

enum class ParamType:uint8_t { Scalar, Vector };
struct MaterialParameterInfo { const char* name; ParamType type; uint8_t offset, components; float minValue, maxValue; float defaultValue[3]; };
const std::vector<MaterialParameterInfo>& materialParameters();         // the full, ordered parameter table
const MaterialParameterInfo* findMaterialParameter(std::string_view name);

struct MaterialHandle { uint32_t index=0xFFFFFFFFu, gen=0; bool valid()const{ return index!=0xFFFFFFFFu; }
  bool operator==(const MaterialHandle& o)const{ return index==o.index&&gen==o.gen; } bool operator!=(const MaterialHandle& o)const{ return !(*this==o); } };
struct MaterialStats { uint32_t materials=0, instances=0; uint32_t uploadsLastFrame=0; size_t bytesUploadedLastFrame=0; uint32_t resolvesLastFrame=0; uint32_t capacity=0; };

class MaterialLibrary {
public:
  MaterialLibrary(rhi::IRenderDevice& dev,TextureManager& textures,uint32_t initialCapacity=256);
  ~MaterialLibrary();
  MaterialLibrary(const MaterialLibrary&)=delete; MaterialLibrary& operator=(const MaterialLibrary&)=delete;

  // Names are unique across materials and instances; creating a duplicate name fails (use find()).
  MaterialHandle createMaterial(const std::string& name,BlendMode blend=BlendMode::Opaque,bool twoSided=false,uint32_t switches=0);
  MaterialHandle createInstance(const std::string& name,MaterialHandle parent);
  bool destroy(MaterialHandle h);                  // fails while instances still derive from it
  MaterialHandle find(const std::string& name)const;
  bool alive(MaterialHandle h)const;
  bool isInstance(MaterialHandle h)const;
  MaterialHandle parent(MaterialHandle h)const;
  const std::string& name(MaterialHandle h)const;
  MaterialHandle defaultMaterial()const{ return default_; }

  // ---- parameters (instances record overrides; base materials change their defaults) ----
  bool setScalar(MaterialHandle h,std::string_view param,float v);
  bool setVector(MaterialHandle h,std::string_view param,const float* v,uint32_t count);
  bool setColor(MaterialHandle h,std::string_view param,float r,float g,float b){ float c[3]={r,g,b}; return setVector(h,param,c,3); }
  bool setColorSRGB(MaterialHandle h,std::string_view param,float r,float g,float b);   // converts sRGB 0..1 to linear
  bool clearOverride(MaterialHandle h,std::string_view param);                          // instance falls back to parent
  bool getScalar(MaterialHandle h,std::string_view param,float& out);                   // resolved value
  bool getVector(MaterialHandle h,std::string_view param,float* out,uint32_t count);
  bool isOverridden(MaterialHandle h,std::string_view param)const;

  bool setTexture(MaterialHandle h,TextureSlot slot,TextureId tex,uint32_t uvSet=0);   // library holds its own reference; uvSet 0 or 1
  bool loadTexture(MaterialHandle h,TextureSlot slot,const std::string& path,std::string* err=nullptr);
  bool clearTexture(MaterialHandle h,TextureSlot slot);
  TextureId texture(MaterialHandle h,TextureSlot slot);                 // resolved (falls back to default textures)
  uint32_t textureUVSet(MaterialHandle h,TextureSlot slot);             // resolved UV set (0/1) the slot samples

  bool setBlendMode(MaterialHandle h,BlendMode b);       // instances may override base properties (UE "base property overrides")
  bool setTwoSided(MaterialHandle h,bool twoSided);
  bool setSwitches(MaterialHandle h,uint32_t switches);
  BlendMode blendMode(MaterialHandle h);
  bool twoSided(MaterialHandle h);

  const MaterialGPU& gpuData(MaterialHandle h);          // resolved, packed
  uint32_t gpuIndex(MaterialHandle h)const{ return h.index; }

  // ---- GPU table ----
  // Call once per frame after IRenderDevice::beginFrame(): resolves dirty materials and writes them into this
  // frame's copy of the table. Returns the buffer to bind for this frame.
  rhi::BufferHandle prepareFrame(uint64_t frameNumber);
  const MaterialStats& stats()const{ return stats_; }
  TextureManager& textures(){ return tex_; }
private:
  struct Entry {
    std::string name; uint32_t gen=0; bool used=false; MaterialHandle parent; std::vector<uint32_t> children;
    float values[kMaterialValueCount]={}; uint32_t valueOverride=0;          // bit per parameter-table index
    TextureId textures[kTextureSlotCount]; uint32_t textureOverride=0, textureUV1=0;   // textureUV1: bit per slot
    BlendMode blend=BlendMode::Opaque; bool twoSided=false; uint32_t switches=0; uint8_t propOverride=0;   // 1 blend, 2 twoSided, 4 switches
    // resolved state
    MaterialGPU gpu{}; TextureId rawTex[kTextureSlotCount], resolvedTex[kTextureSlotCount];   // raw: explicit textures up the chain
    uint32_t rawUV1=0;                                                                         // UV set bits matching rawTex
    BlendMode rBlend=BlendMode::Opaque; bool rTwoSided=false; uint32_t rSwitches=0;
    bool dirty=true; uint8_t pendingUploads=0;
  };
  Entry* get(MaterialHandle h); const Entry* get(MaterialHandle h)const;
  uint32_t allocate(const std::string& name);
  void markDirty(uint32_t index);
  void resolve(uint32_t index);
  void ensureCapacity(uint32_t index);
  rhi::IRenderDevice& dev_; TextureManager& tex_;
  std::vector<Entry> entries_; std::vector<uint32_t> free_; std::unordered_map<std::string,uint32_t> byName_;
  std::vector<uint32_t> dirty_, pending_;
  std::vector<rhi::BufferHandle> buffers_; uint32_t capacity_=0, frames_=1; MaterialHandle default_; MaterialStats stats_;
};
}
