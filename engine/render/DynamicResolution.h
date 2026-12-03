#pragma once
// Dynamic resolution controller: adjusts the 3D render scale from measured GPU frame time (Metal command buffer
// GPUStartTime/GPUEndTime). Quantised steps + hysteresis so render targets are re-created rarely; the final
// tonemap/FXAA pass upscales to the drawable.
#include "RenderSettings.h"
#include <algorithm>
namespace nx {
class DynamicResolution {
public:
  // Feed one GPU time sample (ms, 0 = unknown). Returns the scale to use for the next frame.
  float update(float gpuMs,const DynamicResolutionSettings& s){
    if(!s.enabled){ scale_=1.f; avg_=0; frames_=0; return scale_; }
    if(gpuMs<=0) return scale_;
    avg_= avg_==0?gpuMs:avg_*.9f+gpuMs*.1f;                        // exponential moving average
    if(++frames_<s.settleFrames) return scale_;
    float budget=s.targetFrameMs;
    if(avg_>budget*1.05f)      scale_=std::max(s.minScale,scale_-s.step);        // over budget: drop a step
    else if(avg_<budget*.80f)  scale_=std::min(s.maxScale,scale_+s.step);        // clear headroom: raise a step
    else return scale_;
    frames_=0; changes_++; return scale_;
  }
  float scale()const{ return scale_; }
  float averageMs()const{ return avg_; }
  uint32_t changes()const{ return changes_; }
private:
  float scale_=1.f, avg_=0; uint32_t frames_=0, changes_=0;
};
}
