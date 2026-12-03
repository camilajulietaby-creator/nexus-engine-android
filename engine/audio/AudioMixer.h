#pragma once
// AudioMixer (Stage 9.1): software mixer = voices + 3D spatialisation + resampling, producing interleaved STEREO float blocks. Backend independent (an AVAudioEngine render
// callback on iOS, a manual pump in tests). Thread model: control calls (main thread) and render() (audio thread) share one mutex held only for short, allocation-free sections
// (a control call waits at most one render block). Clip data is immutable and shared, so a clip can be released by the owner while voices still play it.
// Spatialisation: distance attenuation (linear / inverse / logarithmic between minDistance and maxDistance, silent beyond max) + equal-power pan from the listener-relative direction.
// NOT implemented: Doppler, HRTF, occlusion, reverb zones, per-source low-pass; stereo clips played as 3D sources are mixed down to mono before panning.
#include "AudioClip.h"
#include "core/Math.h"
#include "world/World.h"
#include <memory>
#include <mutex>
#include <vector>
namespace nx::audio {
using VoiceId=uint32_t;                                   // 0 = invalid; ids are never reused during the life of a mixer (a stale id fails safely)
struct VoiceParams { float volume=1.f, pitch=1.f; bool loop=false, spatial=true, mute=false; Vec3 position{}; float minDistance=1.f, maxDistance=50.f; Rolloff rolloff=Rolloff::Inverse; int priority=0; };
struct Spatial { float gain=0.f, left=0.f, right=0.f; };
float attenuation(Rolloff r,float distance,float minD,float maxD);
Spatial spatialize(const VoiceParams& p,Vec3 listenerPos,Quat listenerRot);       // gain = attenuation * volume (without listener / master volume); left / right = pan gains (equal power)
struct MixerStats { int active=0, maxVoices=0; uint64_t blocks=0, frames=0, stolen=0, rejected=0, clipped=0; float peak=0; double lastBlockMs=0; };
class AudioMixer {
public:
  explicit AudioMixer(int sampleRate=48000,int maxVoices=32);
  int sampleRate()const{ return rate_; }
  VoiceId play(std::shared_ptr<const AudioClip> clip,const VoiceParams& p,bool startPaused=false);   // 0 when the mixer is full of equal / higher priority voices
  bool pause(VoiceId v); bool resume(VoiceId v); bool stop(VoiceId v); bool setParams(VoiceId v,const VoiceParams& p); bool setPosition(VoiceId v,Vec3 pos);
  bool isActive(VoiceId v)const;                                                                    // playing or paused (not finished / stopped)
  bool isPlaying(VoiceId v)const;
  double timeOf(VoiceId v)const;                                                                    // playback position in seconds of the clip, -1 if invalid
  void stopAll();
  void setListener(Vec3 pos,Quat rot,float volume=1.f); void setMasterVolume(float v);
  void render(float* interleavedStereo,int frames);                                                 // audio thread. Always writes `frames` frames (silence when idle)
  MixerStats stats()const;
private:
  struct Voice { VoiceId id=0; std::shared_ptr<const AudioClip> clip; VoiceParams p; double pos=0; bool paused=false, playing=false; float curL=0, curR=0; bool fresh=true; };
  mutable std::mutex m_; int rate_, maxVoices_; std::vector<Voice> voices_; VoiceId next_=1; Vec3 lpos_{}; Quat lrot_{}; float lvol_=1.f, master_=1.f; MixerStats st_;
  Voice* find(VoiceId v); const Voice* find(VoiceId v)const;
};
}
