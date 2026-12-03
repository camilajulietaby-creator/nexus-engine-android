#pragma once
// Applies a governor QualityPlan to the gameplay systems (distance / count / emission scales). Every pointer is optional. Scales go back to 1 with QualityPlan::forLevel(0).
#include "../render/PerformanceGovernor.h"
#include "../particles/ParticleSystem.h"
#include "../terrain/TerrainSystem.h"
#include "../vegetation/VegetationSystem.h"
#include "../water/WaterSystem.h"
#include "EnvironmentSystem.h"
namespace nx {
struct QualityTargets { particles::ParticleSystem* particles=nullptr; terrain::TerrainSystem* terrain=nullptr; vegetation::VegetationSystem* vegetation=nullptr; water::WaterSystem* water=nullptr; environment::EnvironmentSystem* environment=nullptr; };
inline void applyQualityPlan(const QualityPlan& p,const QualityTargets& t){
  if(t.particles) t.particles->settings.emissionScale=p.particles;
  if(t.terrain) t.terrain->distanceScale=p.drawDistance;
  if(t.vegetation){ t.vegetation->settings.distanceScale=p.drawDistance; t.vegetation->settings.countScale=p.vegetationCount; }
  if(t.water) t.water->distanceScale=p.waterAnim;
  if(t.environment) t.environment->qualityScale=p.precipitation; }
}
