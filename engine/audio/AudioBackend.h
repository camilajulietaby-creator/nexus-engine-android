#pragma once
// Audio output abstraction (like rhi::IRenderDevice). The mixer is pulled by the backend's real-time callback.
//  - NullAudioBackend: no device; tests / headless tools pump it manually (and CI machines without sound hardware).
//  - AppleAudioBackend (platform/ios/App/AppleAudioBackend.mm): AVAudioEngine + AVAudioSourceNode (+ AVAudioSession on iOS). UNVERIFIED: never compiled (no macOS).
#include <functional>
#include <vector>
namespace nx::audio {
class IAudioBackend {
public:
  using Callback=std::function<void(float* interleavedStereo,int frames)>;
  virtual ~IAudioBackend()=default;
  virtual bool start(int sampleRate,Callback cb)=0;
  virtual void stop()=0;
  virtual int sampleRate()const=0;
  virtual const char* name()const=0;
};
class NullAudioBackend final:public IAudioBackend {
public:
  bool start(int sr,Callback cb) override{ rate_=sr; cb_=std::move(cb); running_=true; return true; }
  void stop() override{ running_=false; cb_=nullptr; }
  int sampleRate()const override{ return rate_; } const char* name()const override{ return "null"; }
  bool running()const{ return running_; }
  std::vector<float> pump(int frames){ std::vector<float> o((size_t)std::max(0,frames)*2,0.f); if(running_&&cb_&&frames>0) cb_(o.data(),frames); return o; }       // what a device would have played
private: int rate_=48000; bool running_=false; Callback cb_;
};
}
