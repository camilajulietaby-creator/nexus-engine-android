#pragma once
#include "Renderer.h"
#include "../assets/AssetManager.h"
#include <string>
namespace nx {
// Camera input of the demo scene (distinct from the engine-wide nx::InputState in core/Input.h, which scripts read). axes in [-1,1]; look in radians; zoom = metres dollied along the view direction this frame (pinch).
struct SampleInput { float moveForward=0, moveStrafe=0, moveUp=0; float lookDX=0, lookDY=0; float zoom=0; };
// PBR showcase: textured tile floor (albedo/normal/roughness/AO from assets/textures, procedural fallback), chrome pillar,
// ring of 12 cubes using material instances (metals, plastics, rubber, emissive panels), metallic + dielectric
// roughness sweeps on spheres, a masked two-sided grate and a translucent glass sphere.
// Stage 4: models/showcase.glb is loaded asynchronously through the AssetManager and instantiated in front of the pillar
// as soon as it is ready (its "Orbit" node is spun every frame to show that imported nodes are live scene entities).
class SampleScene {
public:
  // assetRoot: directory containing textures/ (e.g. app bundle "assets"); empty -> procedural fallbacks only.
  explicit SampleScene(rhi::IRenderDevice& dev,const std::string& assetRoot="");
  void resize(uint32_t w,uint32_t h){ renderer_.resize(w,h); }
  void update(float dt,const SampleInput& in);
  RenderStats render(){ return renderer_.render(scene_,camera_); }
  Camera& camera(){ return camera_; }
  Renderer& renderer(){ return renderer_; }
  size_t objectCount()const{ return scene_.aliveCount(); }        // scene entities (imported models add transform-only nodes)
  size_t drawableCount()const{ return renderer_.drawableCount(); }
  AssetManager& assets(){ return assets_; }
  bool showcaseLoaded()const{ return showcase_.valid(); }
  void waitForAssets();                                            // blocks until pending model loads are finalized + instantiated (tests/tools)
  uint32_t texturesLoadedFromFiles()const{ return filesLoaded_; }
  const std::string& assetWarnings()const{ return warnings_; }
private:
  void instantiatePending();
  Scene scene_; Renderer renderer_; AssetManager assets_; Camera camera_; float time_=0; std::vector<Entity> spinners_; MaterialHandle pulse_;
  ModelHandle showcaseModel_; ModelInstance showcase_; Entity showcaseAnchor_, orbit_;
  LightHandle orbitLight_, spotLight_, warmLight_; ProbeHandle probe_;
public:
  // Stage 3.2: animated time of day (hours per real second; 0 = frozen) and handles for the demo lights / probe.
  float dayCycleSpeed=0.f;
  LightHandle orbitLight()const{ return orbitLight_; } LightHandle spotLight()const{ return spotLight_; } ProbeHandle probe()const{ return probe_; }
  uint32_t filesLoaded_=0; std::string warnings_;
};
}
