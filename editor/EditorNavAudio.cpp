// Stage 9.1 editor integration: navigation + audio systems owned by the editor, panels and offline bake.
#include "Editor.h"
#include "../engine/core/Log.h"
#include <algorithm>
#include <cmath>
namespace nx::editor {
particles::ParticleSystem& Editor::particleSystem(){ if(!particles_) particles_=std::make_unique<particles::ParticleSystem>(w_); return *particles_; }
bool Editor::setParticlePreview(bool on){
  if(on==particlePreview_) return true; particles::ParticleSystem& ps=particleSystem();
  if(playing_){ particlePreview_=on; return true; }                      // the play-mode system keeps running; the flag only matters after stop()
  particlePreview_=on; if(on){ ps.settings.allowAutoDestroy=false; ps.start(); } else ps.stop(); w_.touch(); return true; }
bool Editor::applyParticlePreset(ObjectId id,const std::string& name,std::string* err){
  particles::Preset p; if(!particles::presetFromString(name,p)){ if(err)*err="unknown preset '"+name+"' (fire, smoke, explosion, sparks, magic, rain, dust)"; return false; }
  if(!w_.find(id)){ if(err)*err="no such object"; return false; }
  beginGroup("Particle preset "+name);
  bool ok=true; if(!w_.hasComponent(id,"ParticleEmitter")) ok=addComponent(id,"ParticleEmitter",err);
  if(ok){ Object tmp; tmp.particles=particles::makePreset(p); const ComponentSchema* sc=World::schema("ParticleEmitter");
    for(const PropDef& pd:sc->props){ if(pd.key=="seed") continue; if(!setProperty(id,"ParticleEmitter",pd.key,pd.get(tmp),err)){ ok=false; break; } } }
  endGroup(); if(ok&&playing_) particleSystem().restart(id); return ok; }
nav::NavSystem& Editor::navigationSystem(){ if(!nav_) nav_=std::make_unique<nav::NavSystem>(w_); return *nav_; }
audio::AudioSystem& Editor::audioSystem(){ if(!audio_) audio_=std::make_unique<audio::AudioSystem>(w_); return *audio_; }

void Editor::startNavAudio(){
  nav::NavSystem& n=navigationSystem(); n.reset(); n.bindPhysics(sim_.get()); bindTerrainNav(n);          // lazy baking against the live simulation
  audio::AudioSystem& a=audioSystem(); a.start(); }
void Editor::stopNavAudio(){
  if(audio_) audio_->stop();
  if(nav_){ nav_->reset(); nav_->bindPhysics(nullptr); nav_->setSource(nullptr); } }

size_t Editor::bakeNavigation(const AABB& area,std::string* err){
  if(playing_){ if(err)*err="stop Play mode first (the navmesh is baked lazily while playing)"; return 0; }
  const float lo[3]={area.min.x,area.min.y,area.min.z}, hi[3]={area.max.x,area.max.y,area.max.z};
  for(int i=0;i<3;i++) if(!std::isfinite(lo[i])||!std::isfinite(hi[i])||!(lo[i]<hi[i])){ if(err)*err="invalid bake area"; return 0; }
  phys::ScenePhysics tmp(w_,jobs_); std::string first; tmp.start(&first);
  updateTerrain(viewCamera()); nav::NavSystem& n=navigationSystem(); n.bindPhysics(&tmp); bindTerrainNav(n); n.bake(area); size_t cells=n.mesh().stats().cells; n.releasePhysicsKeepMesh();
  logInfo("navigation","baked "+std::to_string(cells)+" walkable cells"); return cells; }

bool Editor::attachAudioBackend(std::unique_ptr<audio::IAudioBackend> b,std::string* err){ return audioSystem().attachBackend(std::move(b),err); }

Json Editor::navigationJson(){
  nav::NavSystem& n=navigationSystem(); const nav::NavSettings& s=n.mesh().settings(); Json j=Json::object(); j.set("playing",playing_);
  Json st=Json::object(); st.set("cellSize",s.cellSize); st.set("agentRadius",s.agentRadius); st.set("agentHeight",s.agentHeight); st.set("maxSlope",s.maxSlopeDeg); st.set("stepHeight",s.stepHeight); j.set("settings",st);
  nav::NavStats ms=n.mesh().stats(); nav::NavSystemStats ss=n.stats(); Json m=Json::object(); m.set("tiles",(uint64_t)ms.tiles); m.set("cells",(uint64_t)ms.cells); m.set("bytes",(uint64_t)ms.bytes); m.set("bakes",(uint64_t)ms.bakes); m.set("evictions",(uint64_t)ms.evictions);
  m.set("queries",(uint64_t)ms.queries); m.set("lastBakeMs",ms.lastBakeMs); m.set("lastQueryMs",ms.lastQueryMs); m.set("agents",(uint64_t)ss.agents); m.set("moving",(uint64_t)ss.moving); m.set("obstacles",(uint64_t)ss.obstacles); m.set("repaths",(uint64_t)ss.repaths); m.set("failedPaths",(uint64_t)ss.failedPaths); m.set("updateMs",ss.lastUpdateMs); j.set("stats",m);
  return j; }

Json Editor::particlesJson(){
  particles::ParticleSystem& ps=particleSystem(); const particles::ParticleStats& s=ps.stats(); Json j=Json::object(); j.set("playing",playing_); j.set("preview",particlePreview_); j.set("running",ps.running());
  Json st=Json::object(); st.set("emitters",(uint64_t)s.emitters); st.set("simulated",(uint64_t)s.simulated); st.set("frozen",(uint64_t)s.frozen); st.set("culled",(uint64_t)s.culled); st.set("drawn",(uint64_t)s.drawn); st.set("alive",(uint64_t)s.alive);
  st.set("spawned",(uint64_t)s.spawned); st.set("refused",(uint64_t)s.refused); st.set("batches",(uint64_t)s.batches); st.set("updateMs",s.updateMs); j.set("stats",st);
  Json set=Json::object(); set.set("maxTotalParticles",(uint64_t)ps.settings.maxTotalParticles); set.set("lodStart",ps.settings.lodStart); set.set("lodEnd",ps.settings.lodEnd); set.set("simDistance",ps.settings.simDistance); set.set("frustumCull",ps.settings.frustumCull); j.set("settings",set);
  Json pr=Json::array(); for(int i=0;i<7;i++) pr.push(particles::toString((particles::Preset)i)); j.set("presets",pr); Json is=Json::array(); for(auto& x:ps.issues()) is.push(x); j.set("issues",is); return j; }
Json Editor::audioJson(){
  audio::AudioSystem& a=audioSystem(); audio::AudioSystemStats s=a.stats(); Json j=Json::object(); j.set("playing",playing_); j.set("running",a.running());
  j.set("clips",(uint64_t)s.clips); j.set("sources",(uint64_t)s.sources); j.set("playingSources",(uint64_t)s.playing); j.set("clipBytes",(uint64_t)s.clipBytes);
  Json m=Json::object(); m.set("active",s.mixer.active); m.set("maxVoices",s.mixer.maxVoices); m.set("stolen",(uint64_t)s.mixer.stolen); m.set("rejected",(uint64_t)s.mixer.rejected); m.set("clipped",(uint64_t)s.mixer.clipped); m.set("peak",s.mixer.peak); m.set("lastBlockMs",s.mixer.lastBlockMs); j.set("mixer",m);
  return j; }
}
