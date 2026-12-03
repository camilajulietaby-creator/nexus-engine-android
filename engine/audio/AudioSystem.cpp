#include "AudioSystem.h"
#include "core/FileIO.h"
#include "core/Log.h"
#include <algorithm>
namespace nx::audio {
AudioSystem::AudioSystem(World& w,int sr,int mv):w_(w),mixer_(sr,mv){}
AudioSystem::~AudioSystem(){ detachBackend(); }
bool AudioSystem::attachBackend(std::unique_ptr<IAudioBackend> b,std::string* err){
  detachBackend(); if(!b){ if(err)*err="no backend"; return false; }
  if(!b->start(mixer_.sampleRate(),[this](float* o,int n){ mixer_.render(o,n); })){ if(err)*err="the audio backend '"+std::string(b->name())+"' could not start"; logError("audio",err?*err:"backend failed"); return false; }
  backend_=std::move(b); logInfo("audio","backend: "+std::string(backend_->name())); return true; }
void AudioSystem::detachBackend(){ if(backend_){ backend_->stop(); backend_.reset(); } }
std::shared_ptr<const AudioClip> AudioSystem::clip(const std::string& path){
  auto it=clips_.find(path); if(it!=clips_.end()) return it->second; if(failed_.count(path)) return nullptr;
  std::vector<uint8_t> bytes; std::string err; std::string full=w_.assetRoot().empty()?path:w_.assetRoot()+"/"+path; auto c=std::make_shared<AudioClip>();
  if(!readWholeFile(full,bytes,&err)||!loadWav(bytes.data(),bytes.size(),*c,&err)){ failed_.insert(path); logError("audio","cannot load '"+path+"': "+err); return nullptr; }
  c->name=path; clips_[path]=c; return c; }
void AudioSystem::registerClip(const std::string& name,std::shared_ptr<const AudioClip> c){ if(c){ failed_.erase(name); clips_[name]=std::move(c); } }
VoiceParams AudioSystem::paramsOf(ObjectId id,const AudioSourceC& c){
  VoiceParams p; p.volume=c.volume; p.pitch=c.pitch; p.loop=c.loop; p.spatial=c.spatial; p.mute=c.mute; p.minDistance=c.minDistance; p.maxDistance=c.maxDistance; p.rolloff=c.rolloff; p.position=w_.worldTransform(id).position; return p; }
bool AudioSystem::play(ObjectId id){
  Object* o=w_.find(id); if(!o||!o->audioSource||o->audioSource->clip.empty()) return false; w_.refreshTransforms(); auto c=clip(o->audioSource->clip); if(!c) return false;
  auto it=voices_.find(id); if(it!=voices_.end()){ mixer_.stop(it->second); voices_.erase(it); }
  VoiceId v=mixer_.play(c,paramsOf(id,*o->audioSource)); if(!v) return false; voices_[id]=v; return true; }
bool AudioSystem::pause(ObjectId id){ auto it=voices_.find(id); return it!=voices_.end()&&mixer_.pause(it->second); }
bool AudioSystem::resume(ObjectId id){ auto it=voices_.find(id); return it!=voices_.end()&&mixer_.resume(it->second); }
bool AudioSystem::stopSource(ObjectId id){ auto it=voices_.find(id); if(it==voices_.end()) return false; bool r=mixer_.stop(it->second); voices_.erase(it); return r; }
bool AudioSystem::isPlaying(ObjectId id)const{ auto it=voices_.find(id); return it!=voices_.end()&&mixer_.isPlaying(it->second); }
bool AudioSystem::playOneShot(const std::string& path,Vec3 pos,float vol,float pitch,bool spatial){
  auto c=clip(path); if(!c) return false; VoiceParams p; p.volume=vol; p.pitch=pitch; p.position=pos; p.spatial=spatial; p.priority=-1; return mixer_.play(c,p)!=0; }
void AudioSystem::start(){
  running_=true; w_.refreshTransforms(); for(ObjectId id:w_.allIds()){ const Object* o=w_.find(id); if(o&&o->audioSource&&o->audioSource->playOnStart&&!o->audioSource->clip.empty()&&w_.effectiveVisible(id)) play(id); } update(0.f); }
void AudioSystem::stop(){ mixer_.stopAll(); voices_.clear(); running_=false; }
void AudioSystem::update(float){
  w_.refreshTransforms(); ObjectId lid=0; for(ObjectId id:w_.allIds()){ const Object* o=w_.find(id); if(o&&o->audioListener&&w_.effectiveVisible(id)){ lid=id; break; } }
  if(!lid) lid=w_.activeCamera; if(lid&&w_.contains(lid)){ Transform t=w_.worldTransform(lid); const Object* o=w_.find(lid); mixer_.setListener(t.position,t.rotation,o&&o->audioListener?o->audioListener->volume:1.f); }
  for(auto it=voices_.begin();it!=voices_.end();){ Object* o=w_.find(it->first);
    if(!o||!o->audioSource||!mixer_.isActive(it->second)){ if(o&&mixer_.isActive(it->second)) mixer_.stop(it->second); else if(!o) mixer_.stop(it->second); it=voices_.erase(it); continue; }
    if(!w_.effectiveVisible(it->first)) mixer_.pause(it->second);
    mixer_.setParams(it->second,paramsOf(it->first,*o->audioSource)); ++it; } }
AudioSystemStats AudioSystem::stats()const{ AudioSystemStats s; s.clips=clips_.size(); for(auto& kv:clips_) s.clipBytes+=kv.second->data.size()*sizeof(float); s.sources=voices_.size(); for(auto& kv:voices_) if(mixer_.isPlaying(kv.second)) s.playing++; s.mixer=mixer_.stats(); return s; }
}
