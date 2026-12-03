#pragma once
// Vertex skinning (Stage 7). Linear blend skinning with up to 4 influences per vertex (glTF JOINTS_0/WEIGHTS_0; JOINTS_1/WEIGHTS_1 are reduced to
// the 4 strongest by the importer). `SkinVertex` is the single source of truth for both paths:
//   GPU: the renderer uploads it as a second vertex stream (ushort4 joints + float4 weights, 24 bytes) and the vertex shader applies the palette
//   CPU: skinMesh() below (fallback for devices/meshes that cannot use the GPU path, CPU picking, bounds, tests, ragdoll preparation)
// Preparation for more influences: kMaxInfluences is the single constant; SkinVertex8 + reduceInfluences() already convert 8 -> 4.
#include "Animator.h"
#include "../assets/Mesh.h"
namespace nx { class JobSystem; }
namespace nx::anim {
constexpr uint32_t kMaxInfluences=4;               // per vertex on the GPU path
constexpr uint32_t kMaxGpuBones=256;               // palette entries per skin on the GPU path (more -> CPU skinning)
struct SkinVertex8 { uint16_t joints[8]={}; float weights[8]={}; };
// Keeps the `kMaxInfluences` strongest influences of an 8-influence vertex and renormalises them. Returns the weight that was dropped (0..1).
float reduceInfluences(const SkinVertex8& in,SkinVertex& out);
struct SkinReport { size_t vertices=0, renormalized=0, zeroWeight=0, badJoint=0, negative=0, nonFinite=0; };
// Makes the skin data safe: negative / non finite weights -> 0, joint >= jointCount -> influence removed, weights renormalised to sum 1,
// vertices without any influence are bound 100% to joint 0 (rigid). Returns true when nothing had to be fixed.
bool normalizeSkin(MeshData& m,size_t jointCount,SkinReport* report=nullptr);
bool validateSkin(const MeshData& m,size_t jointCount,std::string* err=nullptr,float tolerance=1e-3f);

// CPU skinning: out[i] = skinned position / normal / tangent of bind.vertices[i] (uv and handedness copied). `palette` has one matrix per joint
// (global * inverseBind). Normals use the blended upper 3x3 (exact for rotations and uniform scale, a close approximation otherwise).
void skinMesh(const MeshData& bind,const Mat4* palette,size_t paletteCount,std::vector<Vertex>& out,JobSystem* jobs=nullptr);
Vec3 skinPoint(const SkinVertex& sv,const Mat4* palette,size_t paletteCount,Vec3 p);
AABB skinnedBounds(const std::vector<Vertex>& v);
// Conservative bounds of a posed skin for culling without touching vertices: the box of the posed joint positions grown by `padding`
// (= computeSkinPadding(), the largest bind-pose distance between a vertex and its strongest joint).
float computeSkinPadding(const MeshData& m,const std::vector<Mat4>& bindJointGlobals);
AABB poseBounds(const std::vector<Mat4>& globals,const std::vector<int>& jointBones,float padding);
}
