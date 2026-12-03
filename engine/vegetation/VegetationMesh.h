#pragma once
// Procedural low-poly meshes of the vegetation kinds (no asset files needed). Origin = base of the plant, +Y up, metres at scale 1.
#include "../assets/Mesh.h"
#include "../assets/Image.h"
#include "../world/Components9.h"
#include <vector>
namespace nx::vegetation {
struct PartMesh { MeshData lod[2]; bool leaf=true; bool twoSided=false; };   // leaf: colour = A..B variation; otherwise trunk / stem colour
std::vector<PartMesh> buildKind(VegKind k);
float kindFlexibility(VegKind k);              // 0..1: how much the plant sways in the wind (grass 1, tree .06)
bool kindTrunk(VegKind k,float& radius,float& height);   // solid trunk at scale 1 (Conifer / Broadleaf only); false = no collision
// Stage 9.5 impostors: far LOD for tree / bush kinds = two crossed quads textured with a procedurally baked silhouette (alpha-masked, white leaves / dark trunk, tinted by the material).
bool kindImpostor(VegKind k,float& halfWidth,float& height);   // false for grass / flowers (too small to matter)
MeshData buildImpostorMesh(VegKind k);
Image buildImpostorImage(VegKind k,uint32_t w=64,uint32_t h=128);
float kindRadius(VegKind k);                   // bounding radius at scale 1 (culling margin)
}
