// NEXUS ENGINE benchmark harness (Stage 10). Host CPU only: it measures the C++ core (math, job system, renderer CPU path against the validating MockDevice).
// It says NOTHING about GPU time or about an iPhone: those need real hardware (see docs/PERFORMANCE.md). Build with -DCMAKE_BUILD_TYPE=Release.
// Usage: nexus_bench [--json] [--quick] [filter]
#include "../../tests/MockDevice.h"
#include "../../engine/render/Renderer.h"
#include "../../engine/core/JobSystem.h"
#include "../../engine/core/Math.h"
#include "../../engine/core/Profiler.h"
#include "../../engine/scene/Scene.h"
#include "../../engine/assets/MeshOptimizer.h"
#include "../../engine/render/PerformanceGovernor.h"
#include <algorithm>
#include <chrono>
#include <cstring>
#include <string>
#include <vector>
using namespace nx;
int fails=0;
using Clock=std::chrono::steady_clock;
static double nowMs(){ return std::chrono::duration<double,std::milli>(Clock::now().time_since_epoch()).count(); }
struct Result { std::string name, unit; double value; };
static std::vector<Result> results; static bool quick=false, json=false; static std::string filter;
static bool want(const char* n){ return filter.empty()||std::strstr(n,filter.c_str()); }
static void report(const char* n,const char* unit,double v){ results.push_back({n,unit,v}); if(!json) std::printf("%-34s %12.3f %s\n",n,v,unit); }
template<class F> static double best(int reps,F&& f){ double b=1e300; for(int i=0;i<reps;i++){ double t=nowMs(); f(); b=std::min(b,nowMs()-t); } return b; }   // best of N: least disturbed by the OS
static volatile float sink;

static void benchMath(){
  const int N=quick?200000:2000000; std::vector<Mat4> a(256),b(256); for(int i=0;i<256;i++){ a[i]=Mat4::TRS({(float)i,1,2},Quat::fromEulerDeg({(float)i,2.f*i,3}),{1,1,1}); b[i]=Mat4::TRS({1,(float)i,3},Quat::fromEulerDeg({1,(float)i,5}),{2,1,1}); }
  if(want("mat4_mul")){ double t=best(5,[&]{ Mat4 acc; for(int i=0;i<N;i++){ acc=a[i&255]*b[(i*7)&255]; sink=sink+acc.m[5]; } }); report("mat4_mul","ns/op",t*1e6/N); }
  if(want("mat4_transform_point")){ Vec3 p{1,2,3}; double t=best(5,[&]{ Vec3 acc{}; for(int i=0;i<N;i++){ acc=acc+a[i&255].transformPoint(p); } sink=acc.x; }); report("mat4_transform_point","ns/op",t*1e6/N); }
  if(want("mat4_trs")){ Quat q=Quat::fromEulerDeg({10,20,30}); double t=best(5,[&]{ float s=0; for(int i=0;i<N;i++){ Mat4 m=Mat4::TRS({(float)i,0,0},q,{1,1,1}); s+=m.m[12]; } sink=s; }); report("mat4_trs","ns/op",t*1e6/N); }
  if(want("mat4_inverse")){ double t=best(5,[&]{ float s=0; for(int i=0;i<N/4;i++){ Mat4 m=a[i&255].inverse(); s+=m.m[5]; } sink=s; }); report("mat4_inverse","ns/op",t*1e6/(N/4)); }
  if(want("quat_rotate")){ Quat q=Quat::fromEulerDeg({10,20,30}); double t=best(5,[&]{ Vec3 acc{}; for(int i=0;i<N;i++){ acc=acc+q.rotate({(float)(i&15),1,2}); } sink=acc.x; }); report("quat_rotate","ns/op",t*1e6/N); }
}
static void benchJobs(){
  JobSystem js; const int calls=quick?2000:20000;
  if(want("jobs_small_calls")){ std::vector<float> d(4096,1.f); double t=best(3,[&]{ for(int i=0;i<calls;i++) js.parallelFor(d.size(),512,[&](size_t b,size_t e){ for(size_t k=b;k<e;k++) d[k]=d[k]*1.0001f+1e-6f; }); }); report("jobs_small_calls","us/call",t*1e3/calls); }
  if(want("jobs_uneven")){ std::vector<float> d(64,0.f); double t=best(3,[&]{ for(int i=0;i<(quick?20:200);i++) js.parallelFor(64,1,[&](size_t b,size_t e){ for(size_t k=b;k<e;k++){ float x=0; int n=(k%8==0)?40000:2000; for(int j=0;j<n;j++) x+=std::sqrt((float)j); d[k]=x; } }); }); report("jobs_uneven","ms/200calls",t*(quick?10.0:1.0)); }
  if(want("jobs_large")){ std::vector<float> d(1<<20,1.f); double t=best(5,[&]{ js.parallelFor(d.size(),4096,[&](size_t b,size_t e){ for(size_t k=b;k<e;k++) d[k]=std::sqrt(d[k]+(float)k); }); }); report("jobs_large","ms/call",t); }
  report("jobs_workers","count",js.workerCount());
}
struct RenderBench { MockDevice dev; Renderer r{dev}; Scene scene; JobSystem js; GpuMesh mesh;
  RenderBench(int n,bool jobs){ r.resize(1170,2532); if(jobs) r.setJobSystem(&js); mesh=r.uploadMesh(MeshData::makeCube(1.f));
    unsigned s=12345; auto rnd=[&]{ s=s*1664525u+1013904223u; return (s>>8)/16777216.f; };
    for(int i=0;i<n;i++){ Entity e=scene.create("o"+std::to_string(i)); scene.get(e).position={(rnd()-.5f)*400.f,rnd()*10.f,(rnd()-.5f)*400.f}; Drawable d; d.mesh=mesh; d.entity=e; d.material=r.materials().defaultMaterial(); d.castShadows=(i%4==0); r.add(d); } scene.updateTransforms(); }
  RenderStats frame(Camera& c){ dev.passLog.clear(); return r.render(scene,c); } };
static void benchRender(){
  for(int n:{2000,20000,100000}){ if(quick&&n>20000) continue; for(int jobs=0;jobs<2;jobs++){ std::string nm="render_cpu_"+std::to_string(n)+(jobs?"_jobs":"_serial"); if(!want(nm.c_str())) continue;
    RenderBench B(n,jobs); Camera cam; cam.position={0,5,0}; cam.yaw=0; cam.farZ=500; cam.position={0,5,200}; RenderStats st=B.frame(cam); double t=best(quick?3:7,[&]{ B.frame(cam); });
    report(nm.c_str(),"ms/frame",t);
    if(n==(quick?20000:100000)){ Profiler& P=Profiler::instance(); P.reset(); P.setEnabled(true); const int F=8; std::vector<ZoneSample> acc; for(int f=0;f<F;f++){ B.frame(cam); P.endFrame(); auto z=P.lastFrame(); if(acc.empty()) acc=z; else for(size_t i=0;i<z.size()&&i<acc.size();i++) acc[i].ms+=z[i].ms; } P.setEnabled(false);
      for(auto& z:acc) if(z.name.rfind("render.",0)==0&&z.ms>0) report((nm+"."+z.name.substr(7)).c_str(),"ms",z.ms/F); } if(jobs==0){ report((std::string("render_visible_")+std::to_string(n)).c_str(),"drawn",st.drawn); report((std::string("render_draws_")+std::to_string(n)).c_str(),"draw calls",st.drawCalls); } } }
}
// ---- Stage 10.2 benchmark scenes: light / medium / heavy, each rendered with different optimisation settings. CPU path against the MockDevice ONLY.
struct SceneSpec { const char* name; int objects; int occluders; float area; };
struct SceneRun { double ms=0, minMs=0, maxMs=0; RenderStats st; };
static SceneRun runScene(const SceneSpec& sp,bool bvh,bool lod,bool occ,bool jobs){
  MockDevice dev; Renderer r(dev); Scene sc; JobSystem js; r.resize(1170,2532); if(jobs) r.setJobSystem(&js);
  RenderSettings& s=r.settings; s.visibility.bvh=bvh; s.visibility.bvhMinDrawables=bvh?1:0x7fffffff; s.visibility.occlusion=occ; s.lod.enabled=lod; s.lod.crossFade=false; s.shadows.enabled=true;
  MeshData hi=MeshData::makeSphere(.5f,32,16); auto chain=generateLodChain(hi,{.5f,.25f,.1f}); std::vector<GpuMesh> levels{r.uploadMesh(hi)}; for(auto& c:chain) levels.push_back(r.uploadMesh(c));
  const uint32_t grp=r.createLodGroup(levels); GpuMesh cube=r.uploadMesh(MeshData::makeCube(1.f)); MaterialHandle mat=r.materials().defaultMaterial();
  unsigned seed=777; auto rnd=[&]{ seed=seed*1664525u+1013904223u; return (seed>>8)/16777216.f; };
  for(int i=0;i<sp.objects;i++){ Entity e=sc.create("o"); sc.get(e).position={(rnd()-.5f)*sp.area,rnd()*4.f,(rnd()-.5f)*sp.area}; Drawable d; d.mesh=levels[0]; d.entity=e; d.material=mat; d.lodGroup=lod?grp:0xFFFFFFFFu; d.castShadows=(i%4==0); r.add(d); }
  for(int i=0;i<sp.occluders;i++){ /* a row of wide walls right in front of the camera */ Entity e=sc.create("w"); sc.get(e).position={((float)i-(float)sp.occluders*.5f)*45.f,10.f,sp.area*.5f-30.f-(float)(i%3)*15.f}; sc.get(e).scale={50,30,3}; Drawable d; d.mesh=cube; d.entity=e; d.material=mat; d.occluder=true; r.add(d); }
  sc.updateTransforms(); Camera cam; cam.position={0,5,sp.area*.5f}; cam.yaw=0; cam.farZ=sp.area; SceneRun o;
  for(int i=0;i<3;i++){ dev.passLog.clear(); o.st=r.render(sc,cam); }                    // warm-up (LOD state, bounds cache)
  const int reps=quick?5:15; o.minMs=1e300; double sum=0; for(int i=0;i<reps;i++){ dev.passLog.clear(); double t=nowMs(); o.st=r.render(sc,cam); double d=nowMs()-t; sum+=d; o.minMs=std::min(o.minMs,d); o.maxMs=std::max(o.maxMs,d); } o.ms=sum/reps; return o; }
static void benchScenes(){
  const SceneSpec specs[3]={{"light",500,0,120.f},{"medium",5000,4,300.f},{"heavy",quick?20000:60000,8,800.f}};
  struct Cfg { const char* tag; bool bvh,lod,occ; } cfgs[4]={{"baseline",false,false,false},{"bvh",true,false,false},{"bvh_lod",true,true,false},{"bvh_lod_occ",true,true,true}};
  for(auto& sp:specs) for(auto& c:cfgs){ std::string nm=std::string("scene_")+sp.name+"_"+c.tag; if(!want(nm.c_str())) continue;
    SceneRun r=runScene(sp,c.bvh,c.lod,c.occ,false); report((nm+".avg").c_str(),"ms/frame",r.ms); report((nm+".min").c_str(),"ms/frame",r.minMs); report((nm+".max").c_str(),"ms/frame",r.maxMs);
    report((nm+".drawCalls").c_str(),"calls",r.st.drawCalls); report((nm+".triangles").c_str(),"tris",r.st.triangles); report((nm+".drawn").c_str(),"objects",r.st.drawn); if(c.occ){ report((nm+".occluders").c_str(),"count",r.st.occluders); report((nm+".occluded").c_str(),"objects",r.st.occluded); } }
  // governor cost per frame (it must be negligible)
  if(want("governor_update")){ PerformanceGovernor g; GovernorInput in; in.frameMs=14.f; const int N=quick?200000:2000000; double t=best(5,[&]{ for(int i=0;i<N;i++) g.update(in); }); report("governor_update","ns/op",t*1e6/N); }
}
int main(int argc,char** argv){
  for(int i=1;i<argc;i++){ if(!std::strcmp(argv[i],"--json")) json=true; else if(!std::strcmp(argv[i],"--quick")) quick=true; else filter=argv[i]; }
  benchMath(); benchJobs(); benchRender(); benchScenes();
  if(json){ std::printf("{\n"); for(size_t i=0;i<results.size();i++) std::printf("  \"%s\": {\"value\": %.6f, \"unit\": \"%s\"}%s\n",results[i].name.c_str(),results[i].value,results[i].unit.c_str(),i+1<results.size()?",":""); std::printf("}\n"); }
  return fails?1:0; }
