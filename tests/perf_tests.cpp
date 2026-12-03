// Stage 10 tests: Profiler, FrameStats, FrameClock (host only; no GPU).
#include "MockDevice.h"
#include "../engine/core/Profiler.h"
#include "../engine/core/FrameClock.h"
#include "../engine/core/JobSystem.h"
#include "../engine/core/Math.h"
#include <atomic>
#include <thread>
using namespace nx;
int fails=0;
static bool near(double a,double b,double e){ return std::fabs(a-b)<=e; }

static void testProfiler(){
  std::printf("profiler: zones\n");
  Profiler& P=Profiler::instance(); P.reset(); P.setEnabled(false);
  int za=P.zone("test.a"), zb=P.zone("test.b"); CHECK(za>=0&&zb>=0&&za!=zb&&P.zone("test.a")==za);
  { ScopedZone z(za); std::this_thread::sleep_for(std::chrono::milliseconds(3)); } P.endFrame();
  { bool found=false; for(auto& s:P.lastFrame()) if(s.name=="test.a"){ found=true; CHECK(s.calls==0&&s.ms==0); } CHECK(found); }   // disabled: nothing recorded
  P.setEnabled(true);
  { ScopedZone z(za); std::this_thread::sleep_for(std::chrono::milliseconds(3)); } { ScopedZone z(za); } P.endFrame();
  for(auto& s:P.lastFrame()) if(s.name=="test.a"){ CHECK(s.calls==2&&s.ms>=2.5&&s.maxMs>=2.5&&s.maxMs<=s.ms+1e-9&&s.avgMs>0); }
  P.endFrame(); for(auto& s:P.lastFrame()) if(s.name=="test.a") CHECK(s.calls==0&&s.ms==0&&s.avgMs>0);   // accumulators are per frame; the average decays instead of vanishing
  // concurrency: counts are exact under contention (also run under TSan)
  { std::vector<std::thread> th; for(int t=0;t<4;t++) th.emplace_back([&]{ for(int i=0;i<5000;i++) P.add(zb,1000); }); for(auto& t:th) t.join(); P.endFrame();
    for(auto& s:P.lastFrame()) if(s.name=="test.b"){ CHECK(s.calls==20000&&near(s.ms,20.0,1e-6)); } }
  { NX_ZONE("test.macro");
    NX_ZONE("test.macro2"); }                                                       // two macros in one scope must not collide
  P.endFrame(); int found=0; for(auto& s:P.lastFrame()) if(s.name=="test.macro"||s.name=="test.macro2"){ found++; CHECK(s.calls==1); } CHECK(found==2);
  // table full: further names are refused, add() on an invalid zone is ignored
  int last=0; for(int i=0;i<Profiler::kMaxZones+5;i++) last=P.zone(("fill."+std::to_string(i)).c_str()); CHECK(last==-1); P.add(-1,5); P.add(Profiler::kMaxZones,5); { ScopedZone z(-1); }
  CHECK(P.toJson().size()>0); P.reset(); P.setEnabled(false);
}
static void testFrameStats(){
  std::printf("frame stats: summary\n");
  FrameStats fs(600); fs.setTargetFps(60); CHECK(fs.summary().frames==0&&fs.summary().avgFps==0);
  for(int i=0;i<299;i++) fs.push(16.667,10.0,5.0); fs.push(100.0,10.0,5.0); FrameStatsSummary s=fs.summary();
  CHECK(s.frames==300&&near(s.p50Ms,16.667,1e-6)&&near(s.maxMs,100,1e-9)&&near(s.minFps,10.0,1e-9)&&s.avgFps>55&&s.avgFps<60&&s.hitches==1&&s.overBudget==1&&near(s.avgGpuMs,10,1e-9)&&near(s.avgCpuMs,5,1e-9));
  CHECK(s.onePercentLowFps<25&&s.onePercentLowFps>20&&s.p99Ms>=s.p95Ms&&s.p95Ms>=s.p50Ms);   // 1 % low reflects the spike (mean of the slowest 3 frames of 300)
  fs.push(std::nan(""),1,1); fs.push(-3,1,1); fs.push(1e9,1,1); CHECK(fs.summary().frames==300);                  // hostile samples ignored
  FrameStats ring(8); for(int i=0;i<20;i++) ring.push(10+i); CHECK(ring.summary().frames==8&&ring.totalFrames()==20&&near(ring.summary().minMs,22,1e-9)&&near(ring.summary().maxMs,29,1e-9));   // window keeps the newest 8
  FrameStats one(8); one.push(8.0); CHECK(near(one.summary().avgFps,125,1e-6)&&near(one.summary().p99Ms,8,1e-9)); fs.reset(); CHECK(fs.summary().frames==0);
  CHECK(fs.toJson()["frames"].asInt()==0); fs.setTargetFps(-5); fs.push(10); CHECK(fs.summary().budgetMs==0);
}
static void testFrameClock(){
  std::printf("frame clock: stable dt\n");
  FrameClockConfig c; c.refreshHz=60; FrameClock fc(c); const double p=1.0/60; unsigned s=7; auto jit=[&]{ s=s*1664525u+1013904223u; return ((s>>8)/16777216.0-.5)*0.0008; };   // +-0.4 ms
  int exact=0; for(int i=0;i<300;i++){ float dt=fc.tick(p+jit()); if(i>5&&std::fabs(dt-(float)p)<1e-7f) exact++; } CHECK(exact>=290);       // jitter removed by refresh snapping
  { double t0=fc.time(); fc.tick(0.5); CHECK(fc.clampedFrames()==1&&near(fc.time()-t0,0.1,1e-12)); }                                      // pause clamped to maxDt
  { float d1=fc.tick(p); float d2=fc.tick(p); CHECK(d1<=p*1.5f&&d2<=p*1.5f); }                                                          // the median rejects the lone spike
  fc.tick(std::nan("")); fc.tick(-1); fc.tick(0); CHECK(fc.rejectedSamples()==3&&std::isfinite(fc.dt())&&fc.dt()>0);
  // long-term average is preserved by the smoothing (no drift): 45 fps is not a multiple of the 60 Hz period, so it is not snapped
  FrameClock f2(c); double raw=0, st=0; for(int i=0;i<600;i++){ double r=(1.0/45)*(1.0+((i%2)?.15:-.15)); raw+=r; st+=f2.tick(r); } CHECK(near(st/raw,1.0,0.03));
  FrameClockConfig off=c; off.smoothing=false; off.snapToRefresh=false; FrameClock f3(off); CHECK(near(f3.tick(0.02),0.02,1e-7)&&near(f3.tick(0.013),0.013,1e-7));   // pass-through
  FrameClockConfig bad; bad.refreshHz=-1; bad.maxDt=std::nan(""); bad.blend=9; FrameClock f4(bad); CHECK(f4.config().refreshHz==60&&f4.config().maxDt==0.1&&f4.config().blend==1.0&&f4.tick(1.0/60)>0);
  FrameClock f5(c); f5.setRefreshRate(120); CHECK(near(f5.periodSeconds(),1.0/120,1e-12));
  CHECK(FrameClock::clampTarget(120,60)==60&&FrameClock::clampTarget(120,120)==120&&FrameClock::clampTarget(60,120)==60&&FrameClock::clampTarget(30,120)==30&&FrameClock::clampTarget(0,0)==60&&FrameClock::clampTarget(90,120)==60&&FrameClock::clampTarget(120,30)==30);   // 120 never forced on a 60 Hz display
  CHECK(near(FrameClock::presentDuration(30),1.0/30,1e-12)&&near(FrameClock::presentDuration(0),1.0/60,1e-12)); fc.reset(); CHECK(fc.frames()==0&&fc.time()==0);
}
static AABB cornersRef(const AABB& b,const Mat4& M){ Vec3 lo{1e30f,1e30f,1e30f}, hi{-1e30f,-1e30f,-1e30f};
  for(int i=0;i<8;i++){ Vec3 p=M.transformPoint({(i&1)?b.max.x:b.min.x,(i&2)?b.max.y:b.min.y,(i&4)?b.max.z:b.min.z}); lo=vmin(lo,p); hi=vmax(hi,p); } return {lo,hi}; }
static void testMath(){
  std::printf("math: simd kernels (%s)\n",simd::backend());
  unsigned s=99; auto rnd=[&]{ s=s*1664525u+1013904223u; return (s>>8)/16777216.f*4.f-2.f; };
  int bad=0; for(int it=0;it<2000;it++){ float a[16],b[16],o[16],r[16]; for(int i=0;i<16;i++){ a[i]=rnd(); b[i]=rnd(); } simd::mul4x4(a,b,o); simd::mul4x4Scalar(a,b,r);
    for(int i=0;i<16;i++) if(std::fabs(o[i]-r[i])>1e-5f*(1.f+std::fabs(r[i]))) bad++; }
  CHECK(bad==0);
  { float a[16],b[16],r[16]; for(int i=0;i<16;i++){ a[i]=rnd(); b[i]=rnd(); } simd::mul4x4Scalar(a,b,r); float x[16]; std::copy(a,a+16,x); simd::mul4x4(x,b,x); bool ok=true; for(int i=0;i<16;i++) ok=ok&&std::fabs(x[i]-r[i])<1e-4f; CHECK(ok);   // o aliases a
    std::copy(b,b+16,x); simd::mul4x4(a,x,x); ok=true; for(int i=0;i<16;i++) ok=ok&&std::fabs(x[i]-r[i])<1e-4f; CHECK(ok); }                                         // o aliases b
  { Mat4 I; Mat4 M=Mat4::TRS({1,2,3},Quat::fromEulerDeg({10,20,30}),{1,2,3}); Mat4 A=I*M, B=M*I; bool ok=true; for(int i=0;i<16;i++) ok=ok&&std::fabs(A.m[i]-M.m[i])<1e-6f&&std::fabs(B.m[i]-M.m[i])<1e-6f; CHECK(ok);
    Mat4 inv=M.inverse(); Mat4 P=M*inv; ok=true; for(int c=0;c<4;c++) for(int r=0;r<4;r++) ok=ok&&std::fabs(P.at(r,c)-(r==c?1.f:0.f))<1e-4f; CHECK(ok); }
  { Mat4 N; for(float& v:N.m) v=std::nanf(""); Mat4 R=N*Mat4(); CHECK(std::isnan(R.m[0])); }                                           // NaN propagates (no silent masking)
  // AABB::transformed == the eight-corner reference for affine transforms, including negative scales and inverted input boxes
  int abad=0; for(int it=0;it<2000;it++){ AABB b{{rnd(),rnd(),rnd()},{rnd(),rnd(),rnd()}}; Mat4 M=Mat4::TRS({rnd(),rnd(),rnd()},Quat::fromEulerDeg({rnd()*90,rnd()*90,rnd()*90}),{rnd(),rnd(),rnd()}); AABB x=b.transformed(M), r=cornersRef(b,M);
    if(std::fabs(x.min.x-r.min.x)>1e-4f||std::fabs(x.min.y-r.min.y)>1e-4f||std::fabs(x.min.z-r.min.z)>1e-4f||std::fabs(x.max.x-r.max.x)>1e-4f||std::fabs(x.max.y-r.max.y)>1e-4f||std::fabs(x.max.z-r.max.z)>1e-4f) abad++; }
  CHECK(abad==0);
  // cofactor normal matrix == inverse-transpose of the 3x3 (the only part the shaders read: w = 0)
  int nbad=0; for(int it=0;it<2000;it++){ Mat4 M=Mat4::TRS({rnd(),rnd(),rnd()},Quat::fromEulerDeg({rnd()*90,rnd()*90,rnd()*90}),{rnd()+2.1f*(it%3?1:-1),rnd()+2.1f,rnd()+2.1f}); Mat4 a=M.normalMatrix(), b=M.inverse().transposed();
    for(int c=0;c<3;c++) for(int r=0;r<3;r++) if(std::fabs(a.at(r,c)-b.at(r,c))>2e-3f*(1.f+std::fabs(b.at(r,c)))) nbad++; }
  CHECK(nbad==0); { Mat4 Z; for(float& v:Z.m) v=0; Mat4 n=Z.normalMatrix(); CHECK(n.at(0,0)==1&&n.at(1,1)==1&&n.at(2,2)==1&&n.at(0,1)==0); CHECK(Mat4::TRS({0,0,0},Quat{},{-1,1,1}).det3()<0); }   // singular -> identity; mirror detected
}
static void testJobs(){
  std::printf("job system: fork-join\n");
  JobSystem js(3); CHECK(js.workerCount()==3&&js.laneCount()==4);
  std::vector<std::atomic<int>> hit(100003); for(auto& h:hit) h=0;
  js.parallelFor(hit.size(),97,[&](size_t b,size_t e){ for(size_t i=b;i<e;i++) hit[i].fetch_add(1); }); bool once=true; for(auto& h:hit) once=once&&h.load()==1; CHECK(once);       // every index exactly once
  { std::atomic<size_t> sum{0}; js.parallelFor(1000,0,[&](size_t b,size_t e){ for(size_t i=b;i<e;i++) sum+=i; }); CHECK(sum==499500); }                             // grain 0 = automatic
  { int calls=0; js.parallelFor(10,100,[&](size_t b,size_t e){ calls++; CHECK(b==0&&e==10); }); CHECK(calls==1&&js.stats().inlineCalls>=1); js.parallelFor(0,8,[&](size_t,size_t){ calls++; }); CHECK(calls==1); }
  { std::atomic<size_t> sum{0}; js.parallelFor(64,1,[&](size_t b,size_t){ js.parallelFor(100,10,[&](size_t x,size_t y){ for(size_t i=x;i<y;i++) sum+=b; }); }); size_t exp=0; for(size_t b=0;b<64;b++) exp+=b*100; CHECK(sum==exp); }   // nested calls cannot deadlock (every lane that waits also works)
  { std::atomic<size_t> total{0}; std::vector<std::thread> th; for(int t=0;t<4;t++) th.emplace_back([&]{ for(int k=0;k<200;k++) js.parallelFor(500,16,[&](size_t b,size_t e){ total+=e-b; }); }); for(auto& t:th) t.join(); CHECK(total==4u*200u*500u); }   // concurrent callers
  { JobSystem one(1); std::atomic<int> n{0}; for(int k=0;k<500;k++) one.parallelFor(32,1,[&](size_t,size_t){ n++; }); CHECK(n==500*32); }
  { for(int k=0;k<20;k++){ JobSystem tmp(2); std::atomic<int> n{0}; tmp.parallelFor(100,1,[&](size_t,size_t){ n++; }); CHECK(n==100); } }                               // construct / use / destroy repeatedly
  CHECK(js.stats().calls>0&&js.stats().chunks>js.stats().calls);
}
int main(){ testProfiler(); testFrameStats(); testFrameClock(); testMath(); testJobs(); if(fails){ std::printf("%d FAILED\n",fails); return 1; } std::printf("PERF TESTS PASSED\n"); return 0; }
