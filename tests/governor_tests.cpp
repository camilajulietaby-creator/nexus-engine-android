// Stage 9.4 performance governor tests: level control, hysteresis, thermal / low-power caps, fps targets, settings + system scaling, hostile input.
#include "MockDevice.h"
#include "environment/QualityBinding.h"
#include "core/Log.h"
#include <cmath>
using namespace nx;
int fails=0;
static bool near(float a,float b){ return std::fabs(a-b)<1e-3f; }
static void feed(PerformanceGovernor& g,float ms,int n,ThermalState t=ThermalState::Nominal,bool lp=false){ GovernorInput in; in.frameMs=ms; in.thermal=t; in.lowPower=lp; for(int i=0;i<n;i++) g.update(in); }
static GovernorConfig cfg(int maxFps=60,int pref=60){ GovernorConfig c; c.maxFps=maxFps; c.preferredFps=pref; c.downFrames=10; c.upFrames=60; c.cooldownFrames=20; return c; }
static void testLevels(){
  std::printf("governor: levels + hysteresis\n");
  PerformanceGovernor g(cfg()); CHECK(g.state().level==0&&g.state().targetFps==60&&std::fabs(g.state().budgetMs-16.667f)<.01f);
  feed(g,10.f,300); CHECK(g.state().level==0&&g.state().changes==0);                       // fast: stays at full quality
  int prev=0; feed(g,22.f,400); CHECK(g.state().level>prev); CHECK(g.state().level<=4);       // slow: steps down (one level at a time, cooldown between)
  { PerformanceGovernor h(cfg()); GovernorInput in; in.frameMs=30; int seen=0, jumps=0; for(int i=0;i<2000;i++){ int before=h.state().level; h.update(in); if(h.state().level-before>1) jumps++; seen=std::max(seen,h.state().level); } CHECK(jumps==0&&seen==4); }
  { PerformanceGovernor h(cfg()); GovernorInput in; in.frameMs=18; for(int i=0;i<12;i++) h.update(in); int l1=h.state().level; for(int i=0;i<10;i++) h.update(in); CHECK(h.state().level<=l1+0&&h.state().changes<=1); }   // cooldown: no second change right after the first
  // recovery: back up to 0 with headroom (slowly), and an in-budget load never moves
  feed(g,8.f,3000); CHECK(g.state().level==0);
  { PerformanceGovernor h(cfg()); feed(h,15.f,2000); CHECK(h.state().changes==0&&h.state().level==0); }   // 15 ms: inside [70%,108%] of 16.7 ms
  { PerformanceGovernor h(cfg()); GovernorInput in; for(int i=0;i<5000;i++){ in.frameMs=(i/50)%2?24.f:8.f; h.update(in); } CHECK(h.state().changes<40); }   // alternating load does not thrash
  // gpu time counts as well as cpu time
  { PerformanceGovernor h(cfg()); GovernorInput in; in.frameMs=5; in.gpuMs=25; for(int i=0;i<200;i++) h.update(in); CHECK(h.state().level>0); }
  { PerformanceGovernor h(cfg()); GovernorConfig c=h.config(); c.minLevel=1; c.maxLevel=2; h.setConfig(c); CHECK(h.state().level==1); feed(h,40.f,3000); CHECK(h.state().level==2); feed(h,2.f,5000); CHECK(h.state().level==1); }
  { PerformanceGovernor h(cfg()); GovernorConfig c=h.config(); c.enabled=false; h.setConfig(c); feed(h,100.f,500); CHECK(h.state().level==0&&h.state().changes==0&&h.state().targetFps==60); }
}
static void testFpsAndThermal(){
  std::printf("governor: fps targets, thermal state, low power mode\n");
  { PerformanceGovernor g(cfg(120,120)); CHECK(g.state().targetFps==120&&std::fabs(g.state().budgetMs-8.333f)<.01f); feed(g,2.f,10,ThermalState::Serious); CHECK(g.state().targetFps==60&&g.state().level>=3&&g.state().throttledByThermal); feed(g,2.f,10,ThermalState::Critical); CHECK(g.state().targetFps==30&&g.state().level==4);
    feed(g,2.f,10,ThermalState::Nominal); CHECK(g.state().targetFps==120&&!g.state().throttledByThermal); feed(g,2.f,4000,ThermalState::Nominal); CHECK(g.state().level==0); }       // cools down: everything comes back
  { PerformanceGovernor g(cfg(120,120)); feed(g,2.f,10,ThermalState::Nominal,true); CHECK(g.state().targetFps==30&&g.state().level>=2&&g.state().throttledByPower); feed(g,2.f,10); CHECK(g.state().targetFps==120); }
  { PerformanceGovernor g(cfg(60,120)); CHECK(g.state().targetFps==60); }                      // display can't do 120
  { PerformanceGovernor g(cfg(60,30)); CHECK(g.state().targetFps==30&&std::fabs(g.state().budgetMs-33.333f)<.01f); }
  { PerformanceGovernor g(cfg(120,120)); feed(g,2.f,5,ThermalState::Fair); CHECK(g.state().level==1&&g.state().targetFps==120); }
  { GovernorConfig c=cfg(); c.followThermal=false; c.followLowPower=false; PerformanceGovernor g(c); feed(g,2.f,10,ThermalState::Critical,true); CHECK(g.state().level==0&&g.state().targetFps==60); }
  // can't hold 60 even at the lowest level: drop to 30, return to 60 when the load goes away
  { PerformanceGovernor g(cfg()); feed(g,25.f,3000); CHECK(g.state().level==4&&g.state().targetFps==30&&g.state().fpsChanges>=1); feed(g,5.f,6000); CHECK(g.state().targetFps==60&&g.state().level<=1); }
  { GovernorConfig c=cfg(); c.allowFpsDrop=false; PerformanceGovernor g(c); feed(g,25.f,3000); CHECK(g.state().targetFps==60&&g.state().level==4); }
  // hostile input
  { PerformanceGovernor g(cfg()); GovernorInput in; in.frameMs=NAN; g.update(in); in.frameMs=-5; g.update(in); in.frameMs=INFINITY; for(int i=0;i<100;i++) g.update(in); in.frameMs=0; g.update(in); CHECK(g.state().level>=0&&g.state().level<=4&&std::isfinite(g.state().avgMs)); }
  { GovernorConfig c; c.maxFps=-3; c.preferredFps=9999; c.minLevel=9; c.maxLevel=-4; c.overBudget=NAN; c.underBudget=5; c.downFrames=0; c.upFrames=0; PerformanceGovernor g(c); CHECK(g.config().maxFps==30||g.config().maxFps==60||g.config().maxFps==120); CHECK(g.config().minLevel<=g.config().maxLevel&&g.config().downFrames>=1&&g.config().overBudget>1.f&&g.config().underBudget<1.f); feed(g,10.f,50); CHECK(g.state().level>=0&&g.state().level<=4); }
  { PerformanceGovernor g(cfg()); feed(g,40.f,1000); g.reset(); CHECK(g.state().level==0&&g.state().changes==0&&g.state().targetFps==60); }
}
static void testPlanAndApply(){
  std::printf("governor: plans, render settings, systems\n");
  for(int l=0;l<4;l++){ QualityPlan a=QualityPlan::forLevel(l), b=QualityPlan::forLevel(l+1); CHECK(b.renderScaleMax<=a.renderScaleMax&&b.shadowDistance<=a.shadowDistance&&b.drawDistance<=a.drawDistance&&b.vegetationCount<=a.vegetationCount&&b.particles<=a.particles&&b.precipitation<=a.precipitation&&b.waterAnim<=a.waterAnim&&b.maxLights<=a.maxLights); }
  { QualityPlan p=QualityPlan::forLevel(0); CHECK(p.renderScaleMax==1.f&&p.ssao&&p.ssr&&p.softShadows&&QualityPlan::forLevel(-3).level==0&&QualityPlan::forLevel(99).level==4); }
  PerformanceGovernor g(cfg()); RenderSettings base=RenderSettings::preset(QualityLevel::Ultra), out; g.apply(base,out); CHECK(out.renderScale==base.renderScale&&out.ssao.enabled&&out.ssr.enabled&&out.shadows.maxDistance==base.shadows.maxDistance);
  feed(g,60.f,3000); CHECK(g.state().level==4); g.apply(base,out); CHECK(out.renderScale<base.renderScale&&!out.ssao.enabled&&!out.ssr.enabled&&out.shadows.maxDistance<base.shadows.maxDistance*.5f&&out.shadows.cascadeCount==1&&out.maxLightsPerObject==4&&out.bloom.levels<=3&&out.shadows.filter==ShadowFilter::PCF3x3);
  { RenderSettings low=RenderSettings::preset(QualityLevel::Low); RenderSettings o2; g.apply(low,o2); CHECK(o2.renderScale<=low.renderScale&&o2.maxLightsPerObject<=low.maxLightsPerObject&&o2.shadows.cascadeCount<=low.shadows.cascadeCount&&o2.shadows.filter==ShadowFilter::Hard); }   // never exceeds the base quality
  // systems: fewer vegetation instances, shorter water animation range, fewer particles, fewer rain drops
  MockDevice dev; Renderer renderer{dev}; AssetManagerDesc d{false,false,4,{}}; AssetManager am{renderer,d}; Scene scene; World w{scene,renderer,am}; renderer.resize(320,240);
  terrain::TerrainSystem ts(w); vegetation::VegetationSystem vs(w,&ts); water::WaterSystem ws(w,&ts); particles::ParticleSystem ps(w); environment::EnvironmentSystem es(w);
  ObjectId v=w.create("Grass"); w.addComponent(v,"Vegetation"); w.find(v)->vegetation->kind=VegKind::Grass; w.find(v)->vegetation->areaX=w.find(v)->vegetation->areaZ=80; w.find(v)->vegetation->density=200; w.find(v)->vegetation->maxInstances=20000; w.find(v)->vegetation->maxVisible=8000; w.find(v)->vegetation->drawDistance=60;
  Camera cam; cam.position={0,2,0}; w.sync(); vs.update(cam,0); vs.update(cam,0); size_t full=vs.stats().active; CHECK(full>500);
  QualityTargets t; t.particles=&ps; t.terrain=&ts; t.vegetation=&vs; t.water=&ws; t.environment=&es; applyQualityPlan(QualityPlan::forLevel(4),t);
  CHECK(ps.settings.emissionScale<.3f&&ts.distanceScale<.5f&&vs.settings.countScale<.3f&&vs.settings.distanceScale<.5f&&ws.distanceScale<.3f&&es.qualityScale<.3f);
  vs.update(cam,1); vs.update(cam,2); size_t low=vs.stats().active; std::printf("  vegetation visible instances: level0 %zu -> level4 %zu\n",full,low); CHECK(low<full*.5);
  applyQualityPlan(QualityPlan::forLevel(0),t); vs.update(cam,3); vs.update(cam,4); CHECK(vs.stats().active>=full*.9&&ps.settings.emissionScale==1.f&&es.qualityScale==1.f&&ts.distanceScale==1.f);
  { QualityTargets none; applyQualityPlan(QualityPlan::forLevel(2),none); }   // all-null is fine
  // particle emission really scales down
  { ObjectId e=w.create("Fx"); w.addComponent(e,"ParticleEmitter"); *w.find(e)->particles=particles::makePreset(particles::Preset::Smoke); w.find(e)->particles->rate=200; w.find(e)->particles->maxParticles=5000; w.find(e)->particles->lifeMin=w.find(e)->particles->lifeMax=3.f; w.sync();
    ps.start(); applyQualityPlan(QualityPlan::forLevel(0),t); for(int i=0;i<60;i++) ps.update(.05f,&cam,1.f,false); size_t a0=ps.stats().alive; ps.restart(e); applyQualityPlan(QualityPlan::forLevel(4),t); for(int i=0;i<60;i++) ps.update(.05f,&cam,1.f,false); size_t a4=ps.stats().alive;
    std::printf("  particles alive: level0 %zu -> level4 %zu\n",a0,a4); CHECK(a0>200&&a4<a0*.35&&a4>0); }
}
static void testProfiles(){
  std::printf("governor: profiles, lod bias, smooth transitions\n");
  // LOD bias falls monotonically with level and reaches RenderSettings
  for(int l=1;l<5;l++) CHECK(QualityPlan::forLevel(l).lodBias<QualityPlan::forLevel(l-1).lodBias);
  { PerformanceGovernor g; RenderSettings base; base.lod.bias=1.f; RenderSettings out=base; g.apply(base,out); CHECK(out.lod.bias==1.f); GovernorConfig c; c.smoothTransitions=false; c.minLevel=4; g.setConfig(c); g.apply(base,out); CHECK(near(out.lod.bias,.5f)); }
  // profile ranges
  { PerformanceGovernor g; g.setProfile(QualityProfile::Quality); CHECK(g.config().maxLevel==2&&!g.config().allowFpsDrop&&g.config().profile==QualityProfile::Quality);
    g.setProfile(QualityProfile::Performance); CHECK(g.config().minLevel==1&&g.state().level>=1&&g.config().downFrames<20);
    g.setProfile(QualityProfile::Balanced); CHECK(g.config().minLevel==0&&g.config().maxLevel==4); }
  // Quality never exceeds level 2 even when frames are very slow; Performance reacts sooner than Balanced
  { PerformanceGovernor q; q.setProfile(QualityProfile::Quality); GovernorInput in; in.frameMs=60.f; for(int i=0;i<4000;i++) q.update(in); CHECK(q.state().level<=2);
    PerformanceGovernor b,pf; b.setProfile(QualityProfile::Balanced); pf.setProfile(QualityProfile::Performance); int fb=-1,fp=-1; in.frameMs=40.f; for(int i=0;i<2000;i++){ b.update(in); pf.update(in); if(fb<0&&b.state().level>=2) fb=i; if(fp<0&&pf.state().level>=2) fp=i; }
    std::printf("  frames to reach level 2 at 40 ms: balanced %d, performance %d\n",fb,fp); CHECK(fp>=0&&fb>=0&&fp<=fb); }
  // thermal caps still win over Quality
  { PerformanceGovernor g; g.setProfile(QualityProfile::Quality); GovernorInput in; in.frameMs=5.f; in.thermal=ThermalState::Serious; g.update(in); CHECK(g.state().level>=3); }
  // smooth transitions: the applied render scale never jumps by more than a small step per frame
  { PerformanceGovernor g; g.setProfile(QualityProfile::Balanced); RenderSettings base; RenderSettings out=base; GovernorInput in; in.frameMs=5.f; in.thermal=ThermalState::Nominal; for(int i=0;i<10;i++){ g.update(in); }
    in.thermal=ThermalState::Critical; float prev=1.f, maxStep=0.f; int frames=0; for(int i=0;i<400;i++){ g.update(in); g.apply(base,out); maxStep=std::max(maxStep,std::fabs(out.renderScale-prev)); prev=out.renderScale; frames++; }
    std::printf("  smooth: final renderScale %.3f, max per-frame step %.4f\n",out.renderScale,maxStep); CHECK(out.renderScale<.7f&&maxStep<.03f); }
}
int main(){
  testLevels(); testFpsAndThermal(); testPlanAndApply(); testProfiles();
  if(fails){ std::printf("GOVERNOR TESTS FAILED: %d\n",fails); return 1; } std::printf("GOVERNOR TESTS PASSED\n"); return 0; }
