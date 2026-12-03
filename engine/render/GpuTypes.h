#pragma once
// CPU mirrors of the structures declared in platform/ios/App/ShaderCommon.h (Stage 3.2). Every member is a float4 /
// float4x4 / uint4 row so the Metal layout is identical (no float3 padding surprises). Sizes are asserted here.
#include "Lighting.h"
#include <cstdint>
namespace nx {
struct FrameUniforms {
  float viewProj[16], view[16], proj[16], invViewProj[16], prevViewProj[16], invProj[16];
  float cameraPos[4];       // xyz, w = near
  float cameraParams[4];    // far, time (s), render width, render height (pixels)
  float sunDir[4];          // toward the sun, w = sun disk intensity
  float sunColor[4];        // rgb (transmittance * intensity), w = sky intensity
  float skyZenith[4];       // rgb, w = ambient intensity
  float skyHorizon[4];      // rgb, w = 1 if an equirect sky texture is bound
  float groundColor[4];     // rgb, w = sky probe mip count (0 = no probe -> analytic ambient)
  float fogColor[4];        // rgb, w = density (0 = off)
  float fogParams[4];       // height falloff, height offset, start distance, max opacity
  uint32_t counts[4];       // directional lights, total lights, shadow filter mode (0 off,1 hard,2 pcf3,3 poisson), frame index
  float cascadeSplits[4];   // view distance where cascade i ends
  float shadowParams[4];    // 1/atlas size, filter radius (texels), cascade blend fraction, max shadow distance
  float aoParams[4];        // SSAO enabled (0/1), specular occlusion, probe intensity, reserved
  float renderParams[4];    // 1/render width, 1/render height, exposure (pre-tonemap scale for probes = 1), reserved
  float cloudParams[4];     // Stage 9.4: cloud coverage, cloud darkness, cloud drift time (s), star intensity
  float moonDir[4];         // Stage 9.4: toward the moon, w = moon intensity (0 = none)
  float windParams[4];      // Stage 9.4 vertex wind: cos(direction), sin(direction), global strength, speed
  float waterParams[4];     // Stage 9.5: planar reflection bound, refraction bound, reflection strength, refraction strength
};
static_assert(sizeof(FrameUniforms)==6*64+18*16,"must match FrameUniforms in ShaderCommon.h");

constexpr uint32_t kMaxLightsPerInstance=16;
struct InstanceGPU {
  float model[16]; float normalMat[16];
  uint32_t meta[4];         // material index, tangent sign (+1/-1 as float bits), local light count | probe index<<8 (255 = sky), flags | bone base<<8 (flags bit 0 = GPU skinned; bone base = first matrix of this instance's palette)
  uint32_t lights[4];       // up to 16 local light indices, one byte each
};
static_assert(sizeof(InstanceGPU)==160,"must match InstanceGPU in ShaderCommon.h");

// Second vertex stream of skinned meshes (glTF JOINTS_0 / WEIGHTS_0), bound at kBufSkinVerts. Layout shared with Shaders.metal (VInSkin).
struct SkinGPU { uint16_t joints[4]; float weights[4]; };
static_assert(sizeof(SkinGPU)==24,"must match the skin vertex descriptor in MetalDevice.mm");
constexpr uint32_t kInstanceWind=2u;   // InstanceGPU::meta[3] bit 1: vertex shader sways the mesh; bits 16..23 = amount * 64 (Drawable::wind)
constexpr uint32_t kInstanceFade=4u, kInstanceFadeInv=8u;   // Stage 10.2 LOD cross-fade (UNVERIFIED in Metal): meta[3] bit 2 = dithered fade, bit 3 = inverted (outgoing LOD); bits 24..31 = progress t*255. keep if noise<t (incoming) / noise>=t (outgoing)
constexpr uint32_t kInstanceSkinned=1u, kMaxSkinJoints=256;   // InstanceGPU::meta[3] flag; joints per GPU-skinned skin

constexpr uint32_t kMaxProbes=16;
struct ProbeGPU {
  float position[4];        // capture point, w = intensity
  float boxMin[4];          // parallax box (world), w = mip count
  float boxMax[4];          // w = 1 parallax-corrected, 0 infinite
};
static_assert(sizeof(ProbeGPU)==48,"must match ProbeGPU in ShaderCommon.h");

// Fragment buffer / texture / sampler slots of the scene shaders (ShaderCommon.h uses the same numbers).
enum : uint32_t {
  kBufVertices=0, kBufSkinVerts=8, kBufBones=9, kBufFrame=1, kBufInstances=2, kBufMaterials=3, kBufProbes=4, kBufLights=5, kBufShadowViews=6, kBufShadowView=7,
  kTexDFG=6, kTexShadowAtlas=7, kTexLocalProbe=8, kTexSkyProbe=9, kTexSSAO=10, kTexSkyMap=11, kTexPlanar=12, kTexRefract=13,
  kSampMaterial=0, kSampClamp=1, kSampShadow=2,
};
// Stage 9.2 particles: one camera-facing sprite per instance (48 bytes), read by vs_particle from a storage buffer. Must match Particles.metal.
struct ParticleInstanceGPU { float pos[3], size; float color[4]; float rotation, frame, pad0, pad1; };   // color: linear RGB * intensity (HDR), a = opacity
static_assert(sizeof(ParticleInstanceGPU)==48,"must match ParticleInstance in Particles.metal");
struct ParticleParamsGPU { float viewProj[16]; float right[4]; float up[4]; float sheet[4]; };   // sheet: cols, rows, 1/cols, 1/rows
static_assert(sizeof(ParticleParamsGPU)==112,"must match ParticleParams in Particles.metal");
}
