#pragma once
// Stage 9.2 components (pure data). Run by nx::particles::ParticleSystem / nx::terrain::TerrainSystem.
#include "../core/Math.h"
#include <string>
namespace nx {
enum class EmitShape:uint8_t { Point, Sphere, Box, Cone, Circle };
enum class ParticleBlend:uint8_t { Alpha, Additive };
enum class ParticleSpace:uint8_t { World, Local };
// Emission axis = the object's +Y. Gravity is in multiples of the scene gravity.
struct ParticleEmitterC {
  std::string texture;                                   // optional (soft round sprite when empty); sprite sheet: sheetCols x sheetRows
  ParticleBlend blend=ParticleBlend::Alpha; ParticleSpace space=ParticleSpace::World; EmitShape shape=EmitShape::Cone;
  int maxParticles=256; float rate=30.f, duration=5.f; bool loop=true, playOnStart=true, autoDestroy=false, prewarm=false; int burstCount=0;
  float lifeMin=1.f, lifeMax=2.f, speedMin=1.f, speedMax=3.f, shapeSize=.25f, coneAngle=25.f;
  float gravity=0.f, drag=0.f, turbulence=0.f; Vec3 force{0,0,0};
  float sizeStart=.3f, sizeEnd=.1f, sizeVariance=.2f, rotationMin=0.f, rotationMax=0.f, rotationSpeed=0.f;
  Vec3 colorStart{1,1,1}, colorEnd{1,1,1}; float alphaStart=1.f, alphaEnd=0.f, fadeIn=.1f, intensity=1.f;   // intensity: HDR multiplier (fire / magic glow)
  int sheetCols=1, sheetRows=1; float sheetFps=0.f; uint32_t seed=1;
  bool gpu=false;                                        // Stage 9.4: simulate on the GPU (compute) when the device supports it and space == World; otherwise the CPU path runs
  bool operator==(const ParticleEmitterC& o)const{
    return texture==o.texture&&blend==o.blend&&space==o.space&&shape==o.shape&&maxParticles==o.maxParticles&&rate==o.rate&&duration==o.duration&&loop==o.loop&&playOnStart==o.playOnStart&&autoDestroy==o.autoDestroy&&prewarm==o.prewarm&&burstCount==o.burstCount&&
      lifeMin==o.lifeMin&&lifeMax==o.lifeMax&&speedMin==o.speedMin&&speedMax==o.speedMax&&shapeSize==o.shapeSize&&coneAngle==o.coneAngle&&gravity==o.gravity&&drag==o.drag&&turbulence==o.turbulence&&force.x==o.force.x&&force.y==o.force.y&&force.z==o.force.z&&
      sizeStart==o.sizeStart&&sizeEnd==o.sizeEnd&&sizeVariance==o.sizeVariance&&rotationMin==o.rotationMin&&rotationMax==o.rotationMax&&rotationSpeed==o.rotationSpeed&&colorStart.x==o.colorStart.x&&colorStart.y==o.colorStart.y&&colorStart.z==o.colorStart.z&&
      colorEnd.x==o.colorEnd.x&&colorEnd.y==o.colorEnd.y&&colorEnd.z==o.colorEnd.z&&alphaStart==o.alphaStart&&alphaEnd==o.alphaEnd&&fadeIn==o.fadeIn&&intensity==o.intensity&&sheetCols==o.sheetCols&&sheetRows==o.sheetRows&&sheetFps==o.sheetFps&&seed==o.seed&&gpu==o.gpu; } };
// Terrain: the data (heights, layers, splat weights) lives in the ".nxterrain" asset; the component only references it and holds render settings.
struct TerrainC {
  std::string asset; int chunkCells=32, lodCount=4, bakeResolution=64, maxBuildsPerFrame=4; float lodDistance=48.f, drawDistance=400.f; bool castShadows=false;
  bool operator==(const TerrainC& o)const{ return asset==o.asset&&chunkCells==o.chunkCells&&lodCount==o.lodCount&&bakeResolution==o.bakeResolution&&maxBuildsPerFrame==o.maxBuildsPerFrame&&lodDistance==o.lodDistance&&drawDistance==o.drawDistance&&castShadows==o.castShadows; } };
// ---- Stage 9.3 ----
enum class VegKind:uint8_t { Conifer, Broadleaf, Bush, Grass, Flower };
// One vegetation LAYER (one species) scattered over a world-space rectangle centred on the object (axis aligned, object rotation / scale are ignored).
// Ground comes from the Terrain objects under each point (any Terrain in the World), or from the object's Y when there is none.
struct VegetationC {
  VegKind kind=VegKind::Conifer; int seed=1; float areaX=100.f, areaZ=100.f, density=2.f /*instances per 100 m^2*/; int maxInstances=2000;
  float minScale=.8f, maxScale=1.3f, maxSlope=35.f, minHeight=-1e4f, maxHeight=1e4f, alignToNormal=0.f, clumping=0.f; int terrainLayer=-1; float layerMinWeight=.5f;
  Vec3 colorA{.16f,.42f,.14f}, colorB{.30f,.50f,.12f}, trunkColor{.30f,.20f,.12f};
  float drawDistance=120.f, lodDistance=50.f; int maxVisible=1500; bool castShadows=false; float windStrength=1.f;
  bool operator==(const VegetationC& o)const{ return kind==o.kind&&seed==o.seed&&areaX==o.areaX&&areaZ==o.areaZ&&density==o.density&&maxInstances==o.maxInstances&&minScale==o.minScale&&maxScale==o.maxScale&&maxSlope==o.maxSlope&&minHeight==o.minHeight&&maxHeight==o.maxHeight&&alignToNormal==o.alignToNormal&&clumping==o.clumping&&terrainLayer==o.terrainLayer&&layerMinWeight==o.layerMinWeight&&
    colorA.x==o.colorA.x&&colorA.y==o.colorA.y&&colorA.z==o.colorA.z&&colorB.x==o.colorB.x&&colorB.y==o.colorB.y&&colorB.z==o.colorB.z&&trunkColor.x==o.trunkColor.x&&trunkColor.y==o.trunkColor.y&&trunkColor.z==o.trunkColor.z&&drawDistance==o.drawDistance&&lodDistance==o.lodDistance&&maxVisible==o.maxVisible&&castShadows==o.castShadows&&windStrength==o.windStrength; } };
// Water body: axis-aligned world rectangle centred on the object, surface at the object's world Y. Up to 3 Gerstner waves (CPU, vertex grid).
struct WaveC { float amplitude=.15f, wavelength=8.f, direction=0.f /*deg, 0 = +X*/, speed=2.f /*m/s*/; bool operator==(const WaveC& o)const{ return amplitude==o.amplitude&&wavelength==o.wavelength&&direction==o.direction&&speed==o.speed; } };
struct WaterC {
  float sizeX=100.f, sizeZ=100.f; int gridCells=48; WaveC waves[3]; float choppiness=.5f;
  WaterC(){ waves[0]=WaveC{.15f,8.f,0.f,2.f}; waves[1]=WaveC{.08f,5.f,40.f,1.6f}; waves[2]=WaveC{.04f,3.f,-35.f,1.2f}; }
  Vec3 shallowColor{.10f,.45f,.50f}, deepColor{.02f,.12f,.25f}, foamColor{.95f,.97f,1.f}; float depthFade=6.f, shallowOpacity=.25f, deepOpacity=.9f, roughness=.06f, specular=.6f;
  float foamWidth=1.2f, foamAmount=.8f; int bakeResolution=128; bool animate=true; float animDistance=150.f; bool castShadows=false;
  bool operator==(const WaterC& o)const{ return sizeX==o.sizeX&&sizeZ==o.sizeZ&&gridCells==o.gridCells&&waves[0]==o.waves[0]&&waves[1]==o.waves[1]&&waves[2]==o.waves[2]&&choppiness==o.choppiness&&
    shallowColor.x==o.shallowColor.x&&shallowColor.y==o.shallowColor.y&&shallowColor.z==o.shallowColor.z&&deepColor.x==o.deepColor.x&&deepColor.y==o.deepColor.y&&deepColor.z==o.deepColor.z&&foamColor.x==o.foamColor.x&&foamColor.y==o.foamColor.y&&foamColor.z==o.foamColor.z&&
    depthFade==o.depthFade&&shallowOpacity==o.shallowOpacity&&deepOpacity==o.deepOpacity&&roughness==o.roughness&&specular==o.specular&&foamWidth==o.foamWidth&&foamAmount==o.foamAmount&&bakeResolution==o.bakeResolution&&animate==o.animate&&animDistance==o.animDistance&&castShadows==o.castShadows; } };
// ---- Stage 9.4 ----
enum class WeatherKind:uint8_t { Clear, Cloudy, Overcast, Rain, Storm, Snow, Fog };
// Scene-wide time of day + weather. The first enabled Environment component drives sun / moon / sky / clouds / fog / precipitation / wind / lightning (engine/environment).
struct EnvironmentC {
  bool enabled=true, autoAdvance=true, lightning=true; float timeOfDay=12.f, dayLengthMinutes=24.f /*real minutes per 24 h; 0 = frozen*/, latitude=-32.9f, dayOfYear=172.f, northDeg=0.f;
  WeatherKind weather=WeatherKind::Clear; float transitionSeconds=20.f, windDirection=0.f /*deg, 0 = +X*/, windStrength=1.f, precipitationScale=1.f, fogScale=1.f, lightningInterval=12.f, thunderVolume=1.f, nightAmbient=.12f, moonPhase=.5f /*0 new .. .5 full*/, sunIntensity=3.2f; int maxPrecipParticles=3000;
  bool operator==(const EnvironmentC& o)const{ return enabled==o.enabled&&autoAdvance==o.autoAdvance&&lightning==o.lightning&&timeOfDay==o.timeOfDay&&dayLengthMinutes==o.dayLengthMinutes&&latitude==o.latitude&&dayOfYear==o.dayOfYear&&northDeg==o.northDeg&&weather==o.weather&&transitionSeconds==o.transitionSeconds&&windDirection==o.windDirection&&windStrength==o.windStrength&&precipitationScale==o.precipitationScale&&fogScale==o.fogScale&&lightningInterval==o.lightningInterval&&thunderVolume==o.thunderVolume&&nightAmbient==o.nightAmbient&&moonPhase==o.moonPhase&&sunIntensity==o.sunIntensity&&maxPrecipParticles==o.maxPrecipParticles; } };
// ---- Stage 10.2 ----
// Per-object LOD configuration (Inspector). It parameterises the LOD groups of the object's drawables (imported models get their levels at load when the AssetManager's autoLod
// is on; the Sphere primitive gets a generated chain when this component exists). inherit = follow RenderSettings::lod. cullScreenSize 0 = inherit, shadowOffset -1 = inherit.
enum class LodModeC:uint8_t { Inherit, ScreenSize, Distance };
enum class LodFadeC:uint8_t { Inherit, On, Off };
struct LodGroupC {
  bool enabled=true; float bias=1.f; LodModeC mode=LodModeC::Inherit; bool customThresholds=false; float screen1=.30f, screen2=.12f, screen3=.04f, dist1=20.f, dist2=45.f, dist3=90.f;
  LodFadeC crossFade=LodFadeC::Inherit; int shadowOffset=-1; float cullScreenSize=0.f;
  bool operator==(const LodGroupC& o)const{ return enabled==o.enabled&&bias==o.bias&&mode==o.mode&&customThresholds==o.customThresholds&&screen1==o.screen1&&screen2==o.screen2&&screen3==o.screen3&&
    dist1==o.dist1&&dist2==o.dist2&&dist3==o.dist3&&crossFade==o.crossFade&&shadowOffset==o.shadowOffset&&cullScreenSize==o.cullScreenSize; }
};
// Buoyancy (needs Rigidbody + Collider on the same object and a Water body below): sample points on a local box give the submerged fraction; Archimedes force per point + drag.
// density = average density of the object (kg/m3): < fluidDensity floats, > sinks. Applied by water::BuoyancySystem before every physics step.
struct BuoyancyC {
  bool enabled=true; float density=500.f, fluidDensity=1000.f, sizeX=1.f, sizeY=1.f, sizeZ=1.f /*box of sample points, local metres, scaled by the object's scale*/; int samples=3 /*per axis 2..5*/; float linearDrag=1.2f, angularDrag=1.f;
  bool operator==(const BuoyancyC& o)const{ return enabled==o.enabled&&density==o.density&&fluidDensity==o.fluidDensity&&sizeX==o.sizeX&&sizeY==o.sizeY&&sizeZ==o.sizeZ&&samples==o.samples&&linearDrag==o.linearDrag&&angularDrag==o.angularDrag; } };
}
