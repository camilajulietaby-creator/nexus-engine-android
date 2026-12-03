#pragma once
// ".nxmat": a material asset file (JSON) edited by the editor and referenced by path from MeshRenderer / Model components.
// It maps 1:1 onto the Stage 3.1 MaterialLibrary: parameters of the master table, texture slots, blend mode, two-sided.
// Colours are stored in sRGB 0..1 (what a colour picker shows) and converted to linear when applied.
#include "../core/Json.h"
#include "../render/Material.h"
#include <string>
namespace nx {
struct MaterialAsset {
  std::string name="Material";
  float baseColor[3]={1,1,1};                // sRGB
  float opacity=1.f, metallic=0.f, roughness=.5f, specular=.5f;
  float emissive[3]={0,0,0}; float emissiveIntensity=1.f;   // sRGB colour, intensity multiplier
  float normalStrength=1.f, aoStrength=1.f, alphaCutoff=.5f;
  float uvTiling[2]={1,1}, uvOffset[2]={0,0};
  BlendMode blend=BlendMode::Opaque; bool twoSided=false;
  std::string textures[kTextureSlotCount];   // project-relative paths, empty = none (slot order = TextureSlot)

  Json toJson()const;                                        // {"format":"nexus-material","version":1,...}
  static bool fromJson(const Json& j,MaterialAsset& out,std::string* err=nullptr);
  bool operator==(const MaterialAsset& o)const;
};
bool saveMaterialAsset(const std::string& absPath,const MaterialAsset& m,std::string* err=nullptr);   // atomic (temp + rename)
bool loadMaterialAsset(const std::string& absPath,MaterialAsset& out,std::string* err=nullptr);
const char* textureSlotKey(TextureSlot s);                   // "baseColor","normal","metallic","roughness","ao","emissive"
}
