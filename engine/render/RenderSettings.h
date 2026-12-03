#pragma once
// All Stage 3.2 rendering controls. RenderSettings::preset() gives tuned values per quality level; every field can
// then be overridden at runtime (changes apply on the next frame, render targets are re-created only when needed).
#include "../core/Math.h"
#include <cstdint>
namespace nx {
enum class QualityLevel:uint8_t { Low, Medium, High, Ultra };
enum class ShadowFilter:uint8_t { Hard=0, PCF3x3=1, PCFPoisson16=2 };
enum class ToneMapper:uint8_t { ACES=0, Reinhard=1, None=2 };
enum class AntiAliasing:uint8_t { None, FXAA };
// FXAA edge-detection preset (Stage 10.2). Metal-compatible post-process AA only: MSAA / TAA are NOT implemented. Upscaling = renderScale < 1 (+ dynamic resolution): the final pass resamples bilinearly to the drawable.
enum class AaQuality:uint8_t { Low, Medium, High };

struct ShadowSettings {
  bool enabled=true; uint32_t atlasSize=2048;          // one depth atlas holds every shadow view
  uint32_t cascadeCount=3, cascadeResolution=1024;      // directional (CSM), 1..4
  uint32_t spotResolution=512, pointFaceResolution=256; // point lights use 6 tiles (cube faces) when they fit
  float maxDistance=60.f, splitLambda=.75f;             // practical split scheme: lambda*log + (1-lambda)*uniform
  float cascadeBlend=.1f;                               // fraction of a cascade used to cross-fade into the next
  ShadowFilter filter=ShadowFilter::PCF3x3; float filterRadiusTexels=1.5f;
  float depthBias=1.25f, slopeBias=1.75f, normalBias=1.f;   // acne prevention (raster bias + normal offset in texels)
  uint32_t maxShadowedLocalLights=4;
};
struct SSAOSettings { bool enabled=true; float radius=.6f, intensity=1.f, power=1.5f; uint32_t samples=12; bool halfResolution=true; };
struct BloomSettings { bool enabled=true; float threshold=1.f, knee=.5f, intensity=.06f, scatter=.7f; uint32_t levels=5; };
struct DepthOfFieldSettings { bool enabled=false; float focusDistance=10.f, focusRange=6.f, maxBlurPixels=8.f; };
struct MotionBlurSettings { bool enabled=false; float strength=.5f; uint32_t samples=8; };
struct SSRSettings { bool enabled=false; float maxDistance=30.f, thickness=.4f, maxRoughness=.45f, intensity=1.f; uint32_t steps=24; };
struct ColorSettings {
  ToneMapper toneMapper=ToneMapper::ACES;
  float exposureEV100=-0.2630344f;  // absolute EV100; default log2(1/1.2) -> exposure multiplier exactly 1.0
  float exposureCompensation=0.f;   // EV stops added on top
  float brightness=1.f, contrast=1.f, saturation=1.f, gamma=1.f;   // gamma: extra display gamma tweak (sRGB encode stays exact)
  float temperature=0.f, tint=0.f;  // white balance offsets in [-1,1]
  Vec3 colorFilter{1,1,1};
  float vignette=.25f;
};
struct FogSettings { bool enabled=true; Vec3 color{.55f,.62f,.72f}; float density=.012f, heightFalloff=.15f, heightOffset=0.f, startDistance=8.f, maxOpacity=.85f;
                     bool tintFromSky=true; };
// Stage 9.5 volumetric fog: ray-marched in-scatter of the sun through a height-exponential medium (post effect, HDR stage, after SSR). Unshadowed: no light shafts
// (the march does not sample the shadow atlas). Off by default; adds cost per pixel proportional to `steps`.
struct VolumetricFogSettings { bool enabled=false; float density=.02f /*1/m at the height offset*/, anisotropy=.6f /*Henyey-Greenstein g*/, maxDistance=120.f, heightFalloff=.08f, heightOffset=0.f, intensity=1.f,
                               noise=.35f /*0..1 density breakup*/, noiseScale=.15f; Vec3 tint{1.f,1.f,1.f}; uint32_t steps=24; };
// Stage 9.5 water rendering: planar reflection (scene re-rendered from the camera mirrored about the plane y = reflectionHeight, opaque geometry + sky, half resolution by default) and
// refraction (opaque scene colour copied before the translucent pass and sampled with ripple distortion). Both only run when a water material is visible. Set by WaterSystem.
struct WaterRenderSettings { bool planarReflection=false; float reflectionHeight=0.f, reflectionScale=.5f, reflectionStrength=1.f; bool refraction=false; float refractionStrength=.03f; };
struct SkySettings {
  bool dynamic=true;                // sun direction from timeOfDay (hours) and latitude
  float timeOfDay=15.5f, latitudeDeg=-32.9f, dayOfYear=172.f, northDeg=0.f;
  Vec3 sunDirectionOverride{-.4f,-1.f,-.3f};   // used when dynamic=false (direction the sunlight travels)
  float sunIntensity=3.2f, skyIntensity=1.f, sunDiskSize=1.f;
  bool sunDrivesDirectionalLight=true;          // keeps the first directional light aligned/coloured with the sun
  float ambientIntensity=1.f;                    // scale of sky/probe lighting
  // Stage 9.4 (driven by EnvironmentSystem; all neutral by default so older scenes render as before)
  float cloudCoverage=0.f, cloudDarkness=0.f;   // 0..1: coverage of the cloud layer; darkness = storm clouds (dims sun, sky and ambient on the CPU side, shades the clouds in Sky.metal)
  float cloudTime=0.f, starIntensity=0.f;       // cloud drift clock (s); star brightness (shader fades them with daylight)
  Vec3 moonDirection{0,-1,0}; float moonIntensity=0.f;   // unit vector TOWARD the moon; 0 = no moon
};
struct WindSettings { float directionDeg=0.f /*0 = +X*/, strength=0.f, speed=1.f; };   // Stage 9.4: global wind for Drawable::wind meshes (driven by the vegetation system / environment)
struct DynamicResolutionSettings { bool enabled=false; float targetFrameMs=16.6f, minScale=.6f, maxScale=1.f, step=.05f; uint32_t settleFrames=30; };
// Stage 10.2 visibility. BVH: hierarchical frustum culling used when the scene has at least bvhMinDrawables drawables (below that the linear loop is cheaper).
// Occlusion: conservative CPU depth buffer built from Drawable::occluder meshes (off by default; needs box-like occluders). smallObjectPixels: cull objects whose
// projected bounding-sphere radius is below this many pixels (0 = off); shadow casters are unaffected.
struct VisibilitySettings { bool bvh=true; uint32_t bvhMinDrawables=1024; bool occlusion=false; uint32_t occlusionWidth=128, occlusionHeight=64; float occlusionEdgeMargin=.75f; float smallObjectPixels=0.f; };
// Stage 10.2 automatic LOD. Applies to drawables that have a LOD group (imported models are given simplified levels at load when AssetManagerDesc::autoLod is set,
// the sphere primitive always has one) and to objects with a LodGroup component (per-object overrides). Level k+1 is used when the screen-size metric
// (bounding-sphere radius / (distance * tan(fov/2)), i.e. ~half the on-screen height fraction) drops below screen[k] x bias, or the distance exceeds distance[k] / bias.
// hysteresis widens the band for going back to a finer level (no flicker at a threshold). crossFade blends levels with a dithered fade over fadeSeconds (two draws
// during the transition). shadowLodOffset: shadow casters use that many levels coarser. cullScreenSize > 0 removes objects smaller than that metric from the main view.
struct LodSettings { bool enabled=true; float bias=1.f; bool useScreenSize=true; float screen[3]={.30f,.12f,.04f}; float distance[3]={20.f,45.f,90.f};
                     float hysteresis=.15f; bool crossFade=true; float fadeSeconds=.25f; uint32_t shadowLodOffset=1; float cullScreenSize=0.f; };
// Stage 10.2 memory. streaming: textures start at streamInitialDim and are raised/lowered from the on-screen size of the objects using them (texelDensity = texture
// pixels per screen pixel wanted, 1 = one texel per pixel for a UV 0..1 mapping across the object). compression: runtime ETC2 for opaque colour/data textures.
struct MemorySettings { bool streaming=false; uint32_t streamInitialDim=64, streamMaxUploadsPerFrame=2; uint32_t streamMaxMBPerFrame=4; float texelDensity=1.f; bool compression=false; bool compressionFast=true; };
struct ProbeSettings { bool enabled=true; uint32_t skyResolution=64, localResolution=128; uint32_t facesPerFrame=2; float intensity=1.f; };

struct RenderSettings {
  QualityLevel quality=QualityLevel::High;
  float renderScale=1.f;            // fixed scale of the 3D scene vs. the drawable (dynamic resolution multiplies it)
  bool hdr=true;                    // RGBA16F scene colour (off: still HDR internally on Metal, kept for API symmetry)
  bool depthPrepass=true;           // forced on when SSAO is enabled; removes overdraw in the lighting pass
  bool instancing=true;             // batch identical mesh+material draws into one instanced call
  uint32_t maxLightsPerObject=16;   // local lights per draw (directional lights always apply)
  AntiAliasing antiAliasing=AntiAliasing::FXAA;
  AaQuality aaQuality=AaQuality::Medium;
  ShadowSettings shadows; SSAOSettings ssao; BloomSettings bloom; DepthOfFieldSettings dof; MotionBlurSettings motionBlur;
  SSRSettings ssr; ColorSettings color; FogSettings fog; VolumetricFogSettings volFog; WaterRenderSettings water; SkySettings sky; DynamicResolutionSettings dynamicResolution; ProbeSettings probes; WindSettings wind; VisibilitySettings visibility; LodSettings lod; MemorySettings memory;

  static RenderSettings preset(QualityLevel q){
    RenderSettings s; s.quality=q;
    switch(q){
      case QualityLevel::Low:
        s.renderScale=.75f; s.depthPrepass=false; s.shadows.atlasSize=1024; s.shadows.cascadeCount=2; s.shadows.cascadeResolution=512;
        s.shadows.spotResolution=256; s.shadows.pointFaceResolution=128; s.shadows.filter=ShadowFilter::Hard; s.shadows.maxDistance=35.f;
        s.shadows.maxShadowedLocalLights=1; s.ssao.enabled=false; s.bloom.levels=3; s.antiAliasing=AntiAliasing::FXAA;
        s.maxLightsPerObject=4; s.probes.localResolution=64; s.probes.facesPerFrame=1; s.volFog.steps=12; break;
      case QualityLevel::Medium:
        s.renderScale=.85f; s.shadows.cascadeCount=2; s.shadows.filter=ShadowFilter::PCF3x3; s.ssao.samples=8; s.bloom.levels=4;
        s.maxLightsPerObject=8; s.shadows.maxShadowedLocalLights=2; s.volFog.steps=16; break;
      case QualityLevel::High: break;
      case QualityLevel::Ultra:
        s.shadows.atlasSize=4096; s.shadows.cascadeCount=3; s.shadows.cascadeResolution=2048; s.shadows.spotResolution=1024;
        s.shadows.pointFaceResolution=512; s.shadows.filter=ShadowFilter::PCFPoisson16; s.shadows.maxDistance=100.f;
        s.shadows.maxShadowedLocalLights=8; s.ssao.samples=16; s.ssao.halfResolution=false; s.ssr.enabled=true; s.bloom.levels=6;
        s.probes.localResolution=256; s.probes.facesPerFrame=6; s.volFog.steps=32; break;
    }
    return s;
  }
};
}
