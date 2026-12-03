#pragma once
// Stage 9.4 performance governor (iPhone): keeps the frame rate target (30 / 60 / 120) by moving through quality LEVELS and reacts to the device's thermal state and
// Low Power Mode. Pure logic (no platform calls): the iOS bridge feeds it ProcessInfo.thermalState / isLowPowerModeEnabled / UIScreen.maximumFramesPerSecond and applies
// `targetFps` to MTKView.preferredFramesPerSecond. The mapping level -> numbers lives in `QualityPlan::forLevel`; `apply` writes it into RenderSettings and the system scales.
// Levels: 0 = full quality ... 4 = minimum. The governor only ever moves one level per decision and has a cool-down, so it never oscillates frame to frame.
#include "RenderSettings.h"
#include <algorithm>
#include <cmath>
#include <cstdint>
namespace nx {
enum class ThermalState:uint8_t { Nominal, Fair, Serious, Critical };       // same order as NSProcessInfoThermalState
const char* toString(ThermalState t);
// Stage 10.2 profiles. Quality: never drops below level 2 and never trades fps for resolution; Balanced: the Stage 9.4 defaults; Performance: starts at level 1, reacts faster, steps down earlier.
enum class QualityProfile:uint8_t { Balanced, Quality, Performance };
const char* toString(QualityProfile p);
struct GovernorConfig {
  bool enabled=true;
  QualityProfile profile=QualityProfile::Balanced;
  bool smoothTransitions=false;     // when true, continuous plan values (render scale, LOD bias, distances) glide to the target over `smoothFrames` instead of stepping
  uint32_t smoothFrames=45;
  int maxFps=60;                    // what the display can do (UIScreen.maximumFramesPerSecond): 30, 60 or 120
  int preferredFps=60;              // what the game wants (30 / 60 / 120); capped by device, thermal state and Low Power Mode
  int minLevel=0, maxLevel=4;       // allowed range of quality levels (0 best)
  float overBudget=1.08f, underBudget=.70f;   // average frame time / budget thresholds to go down / up
  uint32_t downFrames=20, upFrames=240, cooldownFrames=90;   // consecutive frames over / under budget before a change; frames to wait after any change
  bool followLowPower=true, followThermal=true;
  bool allowFpsDrop=true;           // when level 4 still misses the budget, halve the target (60 -> 30) until there is headroom again
};
struct QualityPlan {
  int level=0; float lodBias=1.f, renderScaleMax=1.f, shadowDistance=1.f, drawDistance=1.f, vegetationCount=1.f, particles=1.f, precipitation=1.f, waterAnim=1.f; bool ssao=true, ssr=true, bloomFull=true, softShadows=true; int maxLights=16, cascades=3;
  static QualityPlan forLevel(int level);
};
struct GovernorInput { float frameMs=0, gpuMs=0; ThermalState thermal=ThermalState::Nominal; bool lowPower=false; };
struct GovernorState { float smooth=0.f; /*0..1 progress of the running transition*/ int level=0, targetFps=60, thermalCapLevel=0, fpsCap=120; float avgMs=0, budgetMs=16.6f; uint32_t changes=0, fpsChanges=0; bool throttledByThermal=false, throttledByPower=false; };
class PerformanceGovernor {
public:
  explicit PerformanceGovernor(GovernorConfig c=GovernorConfig{}){ setConfig(c); }
  void setConfig(const GovernorConfig& c);
  const GovernorConfig& config()const{ return c_; }
  // One call per frame. Returns the (possibly new) level; read state() for the fps target.
  int update(const GovernorInput& in);
  const GovernorState& state()const{ return s_; }
  QualityPlan plan()const{ return QualityPlan::forLevel(s_.level); }
  void reset();
  // Applies a profile on top of the current config (keeps maxFps / follow flags the caller chose). Never changes the level abruptly: the new range is clamped in over the usual cooldown.
  void setProfile(QualityProfile p);
  static GovernorConfig profileConfig(QualityProfile p,GovernorConfig base);
  // The plan currently being applied: equals plan() unless smoothTransitions is on, then values glide.
  QualityPlan activePlan()const{ return active_; }
  // Writes the plan into render settings. `base` holds the user's preferred quality (what level 0 means); the result never exceeds it.
  void apply(const RenderSettings& base,RenderSettings& out)const;
private:
  int updateInner(const GovernorInput& in);
  void recompute(const GovernorInput& in);
  GovernorConfig c_; GovernorState s_; uint32_t over_=0, under_=0, cool_=0; int userLevel_=0; bool fpsHalved_=false; QualityPlan active_; bool activeInit_=false;
};
}
