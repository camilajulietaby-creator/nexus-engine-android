#pragma once
// AudioSystem (Stage 9.1): connects the World (AudioSource / AudioListener components) to the AudioMixer and an IAudioBackend.
// Play mode: start() plays every enabled source with playOnStart; update() every frame moves the listener (first AudioListener object, else the active camera) and every
// source voice (position, volume, pitch, loop, mute, 3D settings are live) and releases voices of destroyed objects. Runtime control from C++ / C# by object id.
// Clips: project-relative .wav paths, loaded once and cached (shared). A missing / invalid file is reported once to the console and the source stays silent.
#include "AudioBackend.h"
#include "AudioMixer.h"
#include <map>
#include <set>
#include <unordered_map>
namespace nx::audio {
struct AudioSystemStats { size_t clips=0, sources=0, playing=0; size_t clipBytes=0; MixerStats mixer; };
class AudioSystem {
public:
  explicit AudioSystem(World& w,int sampleRate=48000,int maxVoices=32);
  ~AudioSystem();
  AudioMixer& mixer(){ return mixer_; }
  bool attachBackend(std::unique_ptr<IAudioBackend> b,std::string* err=nullptr);        // starts the device callback; replaces a previous backend
  void detachBackend();
  IAudioBackend* backend(){ return backend_.get(); }
  void start();                                                                           // play mode start: playOnStart sources begin
  void stop();                                                                            // every voice stops, state cleared
  void update(float dt);
  bool play(ObjectId source);                                                             // (re)starts from the beginning; false: no AudioSource / clip failed to load
  bool pause(ObjectId source); bool resume(ObjectId source); bool stopSource(ObjectId source);
  bool isPlaying(ObjectId source)const;
  bool playOneShot(const std::string& clipPath,Vec3 position,float volume=1.f,float pitch=1.f,bool spatial=true);   // fire and forget (explosions, impacts)
  void setMasterVolume(float v){ mixer_.setMasterVolume(v); }
  std::shared_ptr<const AudioClip> clip(const std::string& path);                         // cache lookup / load; nullptr + console error on failure
  void registerClip(const std::string& name,std::shared_ptr<const AudioClip> c);          // in-memory clips (procedural, tests)
  void clearClips(){ clips_.clear(); failed_.clear(); }
  AudioSystemStats stats()const;
  bool running()const{ return running_; }
private:
  VoiceParams paramsOf(ObjectId id,const AudioSourceC& c);
  World& w_; AudioMixer mixer_; std::unique_ptr<IAudioBackend> backend_; bool running_=false;
  std::map<std::string,std::shared_ptr<const AudioClip>> clips_; std::set<std::string> failed_; std::unordered_map<ObjectId,VoiceId> voices_;
};
}
