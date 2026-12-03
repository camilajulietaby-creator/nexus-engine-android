#pragma once
// Stage 9.2 particle system: runs the ParticleEmitter components of a World (CPU simulation, ParticleSim) and submits instanced sprites to the Renderer.
// Per-frame order (editor Play mode): ... physics -> particles.update -> world.sync -> render. Performance caps: global particle budget, distance LOD on
// the emission rate, simulation distance, frustum culling of the draw, optional alpha sorting. Main thread only.
#include "ParticleSim.h"
#include "GpuParticleSim.h"
#include "../render/Camera.h"
#include "../world/World.h"
#include <memory>
#include <unordered_map>
#include <unordered_set>
namespace nx::particles {
struct ParticleSystemSettings {
  size_t maxTotalParticles=10000;       // hard cap over all emitters (new spawns are refused above it)
  float lodStart=40.f, lodEnd=120.f, lodMinEmission=.25f;   // emission scale 1 -> lodMinEmission between these camera distances
  float simDistance=160.f;              // beyond this distance an emitter is frozen (no simulation, no draw)
  bool frustumCull=true, sortAlpha=true;
  bool allowAutoDestroy=true;           // false in editor preview: autoDestroy emitters are only stopped
  float timeScale=1.f;
  float emissionScale=1.f;              // governor: global multiplier of every emitter's emission rate (0..1)
};
struct ParticleStats { size_t gpuEmitters=0, gpuCapacity=0, emitters=0, simulated=0, frozen=0, culled=0, drawn=0, alive=0, spawned=0, refused=0, batches=0; double updateMs=0; };
class ParticleSystem {
public:
  explicit ParticleSystem(World& w);
  ~ParticleSystem();
  ParticleSystemSettings settings;
  // Starts / stops playing: start() (re)initialises every emitter (playOnStart honoured); stop() drops all particles and forgets the emitters.
  void start(); void stop(); bool running()const{ return running_; }
  // dt: frame time. cam: used for LOD / culling / sorting (nullptr: no LOD, no culling). submit=false: simulate only (tests / headless).
  void update(float dt,const Camera* cam,float aspect=1.f,bool submit=true);
  // Per-object control (all return false when the object has no ParticleEmitter component). Work before start() too (state is created lazily).
  bool play(ObjectId id); bool pause(ObjectId id); bool stopEmitter(ObjectId id,bool clear=false); bool restart(ObjectId id); bool burst(ObjectId id,int count);
  bool isPlaying(ObjectId id)const; size_t aliveCount(ObjectId id)const; bool finished(ObjectId id)const;
  bool applyPreset(ObjectId id,Preset p);                  // overwrites the component with the preset (not undoable here: the editor action wraps it)
  const ParticleStats& stats()const{ return stats_; }
  const ParticleSim* sim(ObjectId id)const{ auto it=sims_.find(id); return it==sims_.end()?nullptr:&it->second.sim; }
  std::vector<std::string> issues()const{ return issues_; }  // texture load failures etc., reported once each
private:
  struct Entry { ParticleSim sim; std::unique_ptr<GpuParticleSim> gpu; ParticleEmitterC gpuApplied; ParticleEmitterC applied; bool configured=false; TextureId tex; std::string texPath; bool texTried=false; };
  Entry* ensure(ObjectId id);
  TextureId texture(Entry& e,const ParticleEmitterC& c);
  World& w_; bool running_=false; std::unordered_map<ObjectId,Entry> sims_; ParticleStats stats_; std::vector<std::string> issues_; std::unordered_set<std::string> reported_;
  std::vector<ParticleInstanceGPU> scratch_;
};
}
