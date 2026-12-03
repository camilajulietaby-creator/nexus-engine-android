#include "PerformanceGovernor.h"
namespace nx {
const char* toString(ThermalState t){ switch(t){ case ThermalState::Nominal: return "nominal"; case ThermalState::Fair: return "fair"; case ThermalState::Serious: return "serious"; case ThermalState::Critical: return "critical"; } return "?"; }
QualityPlan QualityPlan::forLevel(int l){
  l=std::max(0,std::min(4,l)); QualityPlan p; p.level=l;
  static const float rs[5]={1.f,.9f,.8f,.7f,.6f}, sd[5]={1.f,.8f,.6f,.45f,.3f}, dd[5]={1.f,.85f,.7f,.55f,.4f}, vc[5]={1.f,.8f,.6f,.4f,.25f}, pa[5]={1.f,.8f,.55f,.35f,.2f}, pr[5]={1.f,.8f,.6f,.4f,.25f}, wa[5]={1.f,.8f,.6f,.4f,.2f};
  p.renderScaleMax=rs[l]; p.shadowDistance=sd[l]; p.drawDistance=dd[l]; p.vegetationCount=vc[l]; p.particles=pa[l]; p.precipitation=pr[l]; p.waterAnim=wa[l];
  static const float lb[5]={1.f,.9f,.8f,.65f,.5f}; p.lodBias=lb[l]; p.ssao=l<2; p.ssr=l<1; p.bloomFull=l<3; p.softShadows=l<3; static const int ml[5]={16,12,8,6,4}; p.maxLights=ml[l]; p.cascades=l<2?3:(l<4?2:1); return p; }
const char* toString(QualityProfile p){ switch(p){ case QualityProfile::Balanced: return "balanced"; case QualityProfile::Quality: return "quality"; case QualityProfile::Performance: return "performance"; } return "?"; }
GovernorConfig PerformanceGovernor::profileConfig(QualityProfile p,GovernorConfig c){
  c.profile=p; c.smoothTransitions=true; c.allowFpsDrop=true; c.minLevel=0; c.maxLevel=4; c.downFrames=20; c.upFrames=240; c.cooldownFrames=90; c.overBudget=1.08f; c.underBudget=.70f;
  switch(p){ case QualityProfile::Balanced: break;
    case QualityProfile::Quality: c.maxLevel=2; c.allowFpsDrop=false; c.downFrames=40; c.upFrames=180; break;          // image quality first: tolerates dropped frames before degrading, never below level 2 (thermal caps still win)
    case QualityProfile::Performance: c.minLevel=1; c.downFrames=10; c.upFrames=480; c.overBudget=1.03f; c.underBudget=.6f; c.cooldownFrames=60; break; }
  return c; }
void PerformanceGovernor::setProfile(QualityProfile p){ setConfig(profileConfig(p,c_)); }
void PerformanceGovernor::setConfig(const GovernorConfig& c){
  c_=c; c_.maxFps=c_.maxFps>=120?120:(c_.maxFps>=60?60:30); c_.preferredFps=c_.preferredFps>=120?120:(c_.preferredFps>=60?60:30); c_.minLevel=std::max(0,std::min(4,c_.minLevel)); c_.maxLevel=std::max(c_.minLevel,std::min(4,c_.maxLevel));
  if(!(c_.overBudget>1.f)) c_.overBudget=1.08f; if(!(c_.underBudget<1.f&&c_.underBudget>0.f)) c_.underBudget=.7f; c_.downFrames=std::max(1u,c_.downFrames); c_.upFrames=std::max(1u,c_.upFrames);
  userLevel_=std::max(userLevel_,c_.minLevel); userLevel_=std::min(userLevel_,c_.maxLevel); recompute(GovernorInput{}); active_=plan(); activeInit_=true; }
void PerformanceGovernor::reset(){ s_=GovernorState{}; over_=under_=cool_=0; userLevel_=c_.minLevel; fpsHalved_=false; recompute(GovernorInput{}); active_=plan(); activeInit_=true; }
void PerformanceGovernor::recompute(const GovernorInput& in){
  s_.thermalCapLevel=0; s_.throttledByThermal=s_.throttledByPower=false; int fpsCap=c_.maxFps;
  if(c_.followThermal){ switch(in.thermal){ case ThermalState::Nominal: break; case ThermalState::Fair: s_.thermalCapLevel=1; break; case ThermalState::Serious: s_.thermalCapLevel=3; fpsCap=std::min(fpsCap,60); break; case ThermalState::Critical: s_.thermalCapLevel=4; fpsCap=30; break; } s_.throttledByThermal=in.thermal!=ThermalState::Nominal; }
  if(c_.followLowPower&&in.lowPower){ s_.thermalCapLevel=std::max(s_.thermalCapLevel,2); fpsCap=std::min(fpsCap,30); s_.throttledByPower=true; }
  s_.fpsCap=fpsCap; int fps=std::min(c_.preferredFps,fpsCap); if(fpsHalved_&&fps>30) fps/=2; if(fps!=s_.targetFps) s_.fpsChanges++; s_.targetFps=fps; s_.budgetMs=1000.f/(float)fps;
  const int lo=std::max(c_.minLevel,s_.thermalCapLevel); s_.level=std::min(c_.maxLevel>=lo?c_.maxLevel:lo,std::max(lo,userLevel_)); }
static void glide(QualityPlan& a,const QualityPlan& t,float k){ auto g=[k](float& x,float y){ x+= (y-x)*k; if(std::fabs(y-x)<1e-3f) x=y; };
  g(a.lodBias,t.lodBias); g(a.renderScaleMax,t.renderScaleMax); g(a.shadowDistance,t.shadowDistance); g(a.drawDistance,t.drawDistance); g(a.vegetationCount,t.vegetationCount); g(a.particles,t.particles); g(a.precipitation,t.precipitation); g(a.waterAnim,t.waterAnim);
  a.level=t.level; a.ssao=t.ssao; a.ssr=t.ssr; a.bloomFull=t.bloomFull; a.softShadows=t.softShadows; a.maxLights=t.maxLights; a.cascades=t.cascades; }
int PerformanceGovernor::update(const GovernorInput& in){
  const int r=updateInner(in); const QualityPlan t=plan();
  if(!activeInit_){ active_=t; activeInit_=true; }
  else if(c_.smoothTransitions&&c_.enabled){ glide(active_,t,1.f/(float)std::max(1u,c_.smoothFrames)*3.f); }   // exponential glide: ~95 % of a step within smoothFrames
  else active_=t;
  return r; }
int PerformanceGovernor::updateInner(const GovernorInput& in){
  if(!c_.enabled){ s_.level=c_.minLevel; s_.targetFps=std::min(c_.preferredFps,c_.maxFps); s_.budgetMs=1000.f/(float)s_.targetFps; return s_.level; }
  const int before=s_.level, fpsBefore=s_.targetFps; recompute(in);
  if(s_.level!=before||s_.targetFps!=fpsBefore){ if(s_.level!=before) s_.changes++; over_=under_=0; cool_=c_.cooldownFrames; }          // a thermal / power / fps change restarts the measurement
  const float ms=std::max(in.frameMs,in.gpuMs); if(!(ms>0.f)||!std::isfinite(ms)){ return s_.level; }
  s_.avgMs=s_.avgMs==0.f?ms:s_.avgMs*.92f+ms*.08f;
  if(cool_>0){ cool_--; return s_.level; }
  const int lo=std::max(c_.minLevel,s_.thermalCapLevel), hi=std::max(lo,c_.maxLevel);
  if(s_.avgMs>s_.budgetMs*c_.overBudget){ over_++; under_=0; } else if(s_.avgMs<s_.budgetMs*c_.underBudget){ under_++; over_=0; } else { over_=under_=0; }
  if(over_>=c_.downFrames){ over_=0;
    if(s_.level<hi){ userLevel_=s_.level+1; s_.level=userLevel_; s_.changes++; cool_=c_.cooldownFrames; }
    else if(c_.allowFpsDrop&&!fpsHalved_&&s_.targetFps>30){ fpsHalved_=true; s_.targetFps/=2; s_.budgetMs=1000.f/(float)s_.targetFps; s_.fpsChanges++; s_.avgMs=0; cool_=c_.cooldownFrames; } }
  else if(under_>=c_.upFrames){ under_=0;
    if(fpsHalved_){ // try the higher rate again only when a frame of the faster rate would fit with margin
      if(s_.avgMs<1000.f/(float)std::min(c_.preferredFps,s_.fpsCap)*c_.underBudget){ fpsHalved_=false; recompute(in); s_.avgMs=0; cool_=c_.cooldownFrames; } }
    else if(s_.level>lo){ userLevel_=s_.level-1; s_.level=userLevel_; s_.changes++; cool_=c_.cooldownFrames; } }
  return s_.level; }
void PerformanceGovernor::apply(const RenderSettings& b,RenderSettings& o)const{
  // Writes ONLY the governed fields (everything else in `o`, e.g. the sky / fog the environment drives every frame, is left alone). Level 0 restores the base values.
  const QualityPlan p=(c_.enabled?(c_.smoothTransitions?active_:plan()):QualityPlan::forLevel(0));
  o.lod.bias=std::max(.1f,b.lod.bias*p.lodBias); o.renderScale=std::min(b.renderScale,b.renderScale*p.renderScaleMax); o.shadows.maxDistance=b.shadows.maxDistance*p.shadowDistance; o.shadows.cascadeCount=std::min(b.shadows.cascadeCount,(uint32_t)p.cascades);
  o.shadows.filter=(!p.softShadows&&b.shadows.filter!=ShadowFilter::Hard)?ShadowFilter::PCF3x3:b.shadows.filter;
  o.ssao.enabled=b.ssao.enabled&&p.ssao; o.ssr.enabled=b.ssr.enabled&&p.ssr; o.bloom.levels=p.bloomFull?b.bloom.levels:std::min<uint32_t>(b.bloom.levels,3);
  o.maxLightsPerObject=std::min<uint32_t>(b.maxLightsPerObject,(uint32_t)p.maxLights); o.probes.facesPerFrame=std::max<uint32_t>(1u,std::min<uint32_t>(b.probes.facesPerFrame,p.level>=3?1u:(p.level>=1?2u:b.probes.facesPerFrame))); }
}
