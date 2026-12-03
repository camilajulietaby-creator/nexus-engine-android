#pragma once
// Stage 9.4 environment: time of day, sun + moon, clouds, weather (clear / cloudy / overcast / rain / storm / snow / fog) with smooth transitions, precipitation particles,
// lightning + delayed thunder, wind (drives the vegetation layers and the precipitation drift), fog scaling and ambient light changes.
// It does NOT touch the saved scene settings: it overrides renderer.settings (sky / fog) every frame AFTER World::sync, so removing the component restores the scene's own values.
// Fog: the optimised height / distance fog of the renderer is scaled by weather; volumetric (ray-marched) fog is NOT implemented. Main thread only.
#include "../audio/AudioSystem.h"
#include "../particles/ParticleSim.h"
#include "../render/Camera.h"
#include "../vegetation/VegetationSystem.h"
#include "../world/World.h"
namespace nx::environment {
struct WeatherState { float cloud=0, dark=0, rain=0, snow=0, fog=1, wind=1; };
WeatherState targetOf(WeatherKind k);                  // preset values
const char* toString(WeatherKind k); bool weatherFromString(const std::string& s,WeatherKind& out);
struct EnvironmentStats { bool active=false; double timeOfDay=0; float daylight=0, cloud=0, rain=0, snow=0, fogDensity=0, windStrength=0, flash=0; size_t precipAlive=0, strikes=0, thunders=0; double updateMs=0; };
class EnvironmentSystem {
public:
  EnvironmentSystem(World& w,audio::AudioSystem* audio=nullptr,vegetation::VegetationSystem* veg=nullptr);
  ~EnvironmentSystem();
  bool volumetricFog=false; float volumetricDensity=.02f;   // Stage 9.5: weather fog also drives the ray-marched volumetric fog (density = volumetricDensity x fog multiplier)
  float qualityScale=1.f;   // governor: multiplies the precipitation particle count / rate (0..1)
  void bindAudio(audio::AudioSystem* a){ audio_=a; } void bindVegetation(vegetation::VegetationSystem* v){ veg_=v; }
  // After World::sync, before Renderer::render. advance: let time of day run (Play mode / preview); the weather itself always evolves. cam: precipitation follows it.
  void update(const Camera& cam,float dt,bool advance=true);
  void reset();
  // ---- control (these write the Environment component, so the Inspector and the undo / play snapshot see them) ----
  bool setWeather(WeatherKind k,float transitionSeconds=-1.f);     // -1: component's transitionSeconds; 0: instant
  bool setTimeOfDay(float hours);                                  // also moves the running clock
  void triggerLightning(float distanceMeters=-1.f);                 // flash now + thunder after distance / 340 m/s (random distance when < 0)
  // ---- state ----
  ObjectId activeObject()const{ return obj_; } ObjectId findActive()const; /* scans the world: first enabled + visible Environment, usable before the first update() */ WeatherKind weather()const;
  double timeOfDay()const{ return time_; } float daylight()const{ return daylight_; } Vec3 sunDirection()const{ return sunDir_; } Vec3 moonDirection()const{ return moonDir_; }
  const WeatherState& current()const{ return cur_; } float flash()const{ return flash_; } float windStrength()const{ return windNow_; } float windDirection()const{ return windDir_; }
  const EnvironmentStats& stats()const{ return stats_; } std::vector<std::string> issues()const{ return issues_; }
private:
  struct Pending { float delay; float volume; };
  void ensureResources(); void stopAmbience(); float rnd(){ rng_^=rng_<<13; rng_^=rng_>>17; rng_^=rng_<<5; return (float)(rng_&0xFFFFFF)*(1.f/16777216.f); }
  World& w_; audio::AudioSystem* audio_; vegetation::VegetationSystem* veg_; ObjectId obj_=0; EnvironmentC applied_; bool haveApplied_=false;
  double time_=12; WeatherState cur_; bool curInit_=false; float daylight_=1, flash_=0, flashT_=1e9f, nextStrike_=0, cloudClock_=0, windNow_=0, windDir_=0, windClock_=0; Vec3 sunDir_{0,1,0}, moonDir_{0,-1,0}; uint32_t rng_=0x1234567u;
  particles::ParticleSim rain_, snow_; TextureId rainTex_; LightHandle moon_; std::vector<Pending> thunder_; std::shared_ptr<audio::AudioClip> thunderClip_, rainClip_; audio::VoiceId rainVoice_=0; std::vector<ParticleInstanceGPU> scratch_;
  EnvironmentStats stats_; std::vector<std::string> issues_;
};
}
