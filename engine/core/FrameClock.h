#pragma once
// Stage 10 frame pacing. Turns the raw delta times measured by the platform into (a) a stable dt for gameplay / animation / rendering and (b) presentation guidance.
// Physics keeps its own fixed-step accumulator with interpolation (PhysicsWorld::update, Stage 6): the dt returned here is what feeds it.
//  - raw dt is sanitised (NaN / negative / zero -> last good), clamped to maxDt (pauses, backgrounding, breakpoints) and counted as a hitch when it was clamped;
//  - the stable dt is a 5-frame median then an exponential blend: one slow frame no longer makes the whole simulation lurch, and the long-term average is exact
//    (smoothing is a low-pass filter on the step size; the unsmoothed accumulated time is kept in `time()` so game clocks do not drift);
//  - refresh snapping: when the median is within `snapTolerance` of a whole multiple of the display period, dt is that exact multiple (removes the +-0.3 ms jitter of
//    timestamps taken on a vsync-locked loop, a classic cause of micro-stutter in interpolation).
#include <algorithm>
#include <cmath>
#include <cstdint>
namespace nx {
struct FrameClockConfig { double refreshHz=60.0; double maxDt=0.1; double blend=0.25; double snapTolerance=0.08; bool smoothing=true; bool snapToRefresh=true; };
class FrameClock {
public:
  explicit FrameClock(const FrameClockConfig& c={}){ setConfig(c); }
  void setConfig(const FrameClockConfig& c){ cfg_=c; if(!(cfg_.refreshHz>=1.0&&cfg_.refreshHz<=1000.0)) cfg_.refreshHz=60.0; if(!(cfg_.maxDt>0.001&&cfg_.maxDt<=5.0)) cfg_.maxDt=0.1; cfg_.blend=std::min(1.0,std::max(0.01,std::isfinite(cfg_.blend)?cfg_.blend:0.25)); cfg_.snapTolerance=std::min(.4,std::max(0.0,std::isfinite(cfg_.snapTolerance)?cfg_.snapTolerance:.08)); }
  const FrameClockConfig& config()const{ return cfg_; }
  void setRefreshRate(double hz){ FrameClockConfig c=cfg_; c.refreshHz=hz; setConfig(c); }
  // Feed the raw elapsed seconds of the last frame. Returns the stable dt to simulate / render with.
  float tick(double rawDt){
    bool bad=!(rawDt>0.0)||!std::isfinite(rawDt); double d=bad?(have_?last_:1.0/cfg_.refreshHz):rawDt; if(bad) rejected_++;
    if(d>cfg_.maxDt){ d=cfg_.maxDt; clamped_++; }
    last_=d; have_=true; hist_[head_]=d; head_=(head_+1)%5; if(count_<5) count_++; frames_++; time_+=d;
    double s=d; if(cfg_.smoothing){ double m=median(); smooth_=(frames_==1)?m:smooth_+(m-smooth_)*cfg_.blend; s=smooth_; }
    if(cfg_.snapToRefresh){ const double p=1.0/cfg_.refreshHz; const double k=std::max(1.0,std::round(s/p)); if(std::fabs(s-k*p)<=cfg_.snapTolerance*p) s=k*p; }
    dt_=s; return (float)dt_; }
  float dt()const{ return (float)dt_; }
  double time()const{ return time_; }                               // exact sum of the sanitised raw deltas
  uint64_t frames()const{ return frames_; }
  uint32_t clampedFrames()const{ return clamped_; } uint32_t rejectedSamples()const{ return rejected_; }
  double periodSeconds()const{ return 1.0/cfg_.refreshHz; }
  // Minimum on-screen duration a frame should be given when presenting (CAMetalLayer presentAfterMinimumDuration / MTKView.preferredFramesPerSecond): the target period.
  static double presentDuration(int targetFps){ return (targetFps>=1&&targetFps<=240)?1.0/targetFps:1.0/60.0; }
  // The refresh-rate-compatible targets: 120 only when the display reports >= 120 Hz, otherwise 60; 30 is always available (every 2nd / 4th vsync). Never invents a rate.
  static int clampTarget(int wanted,int displayMaxHz){ int maxHz=displayMaxHz<30?60:displayMaxHz; int w=wanted<=0?60:wanted; if(w>maxHz) w=maxHz; if(w>=120&&maxHz>=120) return 120; if(w>=60&&maxHz>=60) return 60; return 30; }
  void reset(){ have_=false; frames_=0; clamped_=rejected_=0; count_=head_=0; time_=0; smooth_=0; dt_=0; }
private:
  double median()const{ double v[5]; for(int i=0;i<count_;i++) v[i]=hist_[i]; std::sort(v,v+count_); return v[count_/2]; }
  FrameClockConfig cfg_; double hist_[5]={}, last_=0, smooth_=0, dt_=0, time_=0; int head_=0, count_=0; bool have_=false; uint64_t frames_=0; uint32_t clamped_=0, rejected_=0;
};
}
