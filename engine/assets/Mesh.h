#pragma once
#include "../core/Math.h"
#include <vector>
#include <cstdint>
namespace nx {
// 56 bytes, matches the Metal vertex descriptor. Tangent: xyz = dP/du direction (orthonormalised against the normal),
// w = handedness so that bitangent (dP/dv direction) = cross(normal, tangent.xyz) * w.
// (u1,v1): second UV set (glTF TEXCOORD_1, e.g. lightmap/AO/emissive UVs); materials choose the set per texture slot.
struct Vertex { float px,py,pz, nx,ny,nz, u,v; float tx=1,ty=0,tz=0,tw=1; float u1=0,v1=0; };
static_assert(sizeof(Vertex)==56,"Vertex layout is shared with shaders");
// Skinning influences (glTF JOINTS_0 / WEIGHTS_0). CPU-side only in Stage 4: stored for the future animation system,
// not uploaded or used by the vertex shader yet. Joint indices index ModelSkin::joints.
struct SkinVertex { uint16_t joints[4]={0,0,0,0}; float weights[4]={0,0,0,0}; };
struct MeshData {
  std::vector<Vertex> vertices; std::vector<uint32_t> indices; AABB bounds{};
  std::vector<SkinVertex> skin;                // empty, or one entry per vertex
  uint8_t uvSetCount=1;                        // 0 = no UVs in source, 1 = (u,v), 2 = (u,v)+(u1,v1)
  void computeBounds();
  void computeNormals();                       // area-weighted smooth normals
  void computeTangents();                      // per-vertex tangent frames from UVs (needed for normal mapping)
  static MeshData makeCube(float size=1.f);
  static MeshData makePlane(float size=1.f,int div=1);
  static MeshData makeSphere(float radius=.5f,int segments=32,int rings=16);
};
}
