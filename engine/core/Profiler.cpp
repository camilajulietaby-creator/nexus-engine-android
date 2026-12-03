#include "Profiler.h"
#include <algorithm>
#include <cmath>
namespace nx {
Profiler& Profiler::instance(){ static Profiler p; return p; }
int Profiler::zone(const char* name){ std::lock_guard<std::mutex> l(mu_); for(size_t i=0;i<names_.size();i++) if(names_[i]==name) return (int)i; if(names_.size()>=(size_t)kMaxZones) return -1; names_.push_back(name?name:"?"); return (int)names_.size()-1; }
void Profiler::endFrame(){
  std::lock_guard<std::mutex> l(mu_); std::vector<ZoneSample> out; out.reserve(names_.size());
  for(size_t i=0;i<names_.size();i++){ Slot& s=slots_[i]; ZoneSample z; z.name=names_[i]; z.ms=(double)s.ns.exchange(0,std::memory_order_relaxed)*1e-6; z.calls=s.calls.exchange(0,std::memory_order_relaxed); z.maxMs=(double)s.maxNs.exchange(0,std::memory_order_relaxed)*1e-6;
    double prev=i<last_.size()?last_[i].avgMs:z.ms; z.avgMs=z.calls?prev+(z.ms-prev)*.1:prev*.9; out.push_back(z); }      // exponential average (10 %), decays while a zone is idle
  last_.swap(out); }
std::vector<ZoneSample> Profiler::lastFrame()const{ std::lock_guard<std::mutex> l(mu_); return last_; }
Json Profiler::toJson()const{ Json a=Json::array(); for(const ZoneSample& z:lastFrame()){ Json o=Json::object(); o.set("name",z.name); o.set("ms",z.ms); o.set("avgMs",z.avgMs); o.set("maxMs",z.maxMs); o.set("calls",(uint64_t)z.calls); a.push(o); } return a; }
void Profiler::reset(){ std::lock_guard<std::mutex> l(mu_); for(auto& s:slots_){ s.ns=0; s.calls=0; s.maxNs=0; } last_.clear(); }

void FrameStats::push(double f,double g,double c){
  if(!std::isfinite(f)||f<0||f>60000) return; if(!std::isfinite(g)||g<0) g=0; if(!std::isfinite(c)||c<0) c=0;
  if(frame_.size()<cap_){ frame_.push_back(f); gpu_.push_back(g); cpu_.push_back(c); } else { frame_[head_]=f; gpu_[head_]=g; cpu_[head_]=c; head_=(head_+1)%cap_; } total_++; }
FrameStatsSummary FrameStats::summary()const{
  FrameStatsSummary s; s.frames=(uint32_t)frame_.size(); s.budgetMs=target_>0?1000.0/target_:0; if(frame_.empty()) return s;
  std::vector<double> v=frame_; std::sort(v.begin(),v.end()); const size_t n=v.size(); double sum=0, gs=0, cs=0; for(double x:frame_) sum+=x; for(double x:gpu_) gs+=x; for(double x:cpu_) cs+=x;
  auto pct=[&](double p){ double k=p*(double)(n-1); size_t i=(size_t)k; double fr=k-(double)i; return i+1<n?v[i]+(v[i+1]-v[i])*fr:v[n-1]; };
  s.avgMs=sum/n; s.minMs=v.front(); s.maxMs=v.back(); s.p50Ms=pct(.5); s.p95Ms=pct(.95); s.p99Ms=pct(.99); s.avgGpuMs=gs/n; s.avgCpuMs=cs/n;
  s.avgFps=s.avgMs>0?1000.0/s.avgMs:0; s.minFps=s.maxMs>0?1000.0/s.maxMs:0;
  const size_t k=std::max<size_t>(1,n/100); double worst=0; for(size_t i=n-k;i<n;i++) worst+=v[i]; worst/=(double)k; s.onePercentLowFps=worst>0?1000.0/worst:0;   // 1 % low = FPS of the mean of the slowest 1 % frames
  for(double x:frame_){ if(s.p50Ms>0&&x>2.0*s.p50Ms&&x>s.p50Ms+8.0) s.hitches++; if(s.budgetMs>0&&x>s.budgetMs*1.5) s.overBudget++; }       // hitch: > 2x median and > 8 ms above it
  return s; }
Json FrameStats::toJson()const{ FrameStatsSummary s=summary(); Json j=Json::object(); j.set("frames",(int)s.frames); j.set("avgFps",s.avgFps); j.set("minFps",s.minFps); j.set("onePercentLowFps",s.onePercentLowFps); j.set("avgMs",s.avgMs); j.set("p50Ms",s.p50Ms); j.set("p95Ms",s.p95Ms); j.set("p99Ms",s.p99Ms); j.set("maxMs",s.maxMs);
  j.set("avgGpuMs",s.avgGpuMs); j.set("avgCpuMs",s.avgCpuMs); j.set("hitches",(int)s.hitches); j.set("overBudget",(int)s.overBudget); j.set("budgetMs",s.budgetMs); return j; }
}
