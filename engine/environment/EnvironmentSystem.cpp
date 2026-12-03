#include "EnvironmentSystem.h"
#include "../core/Log.h"
#include "../render/Sky.h"
#include <algorithm>
#include <chrono>
#include <cmath>
namespace nx::environment {
namespace {
float lerpf(float a,float b,float t){ return a+(b-a)*t; }
float clamp01(float v){ return std::max(0.f,std::min(1.f,v)); }
}
WeatherState targetOf(WeatherKind k){
  switch(k){
    case WeatherKind::Clear:    return {.05f,0.f,0.f,0.f,1.f,1.f};
    case WeatherKind::Cloudy:   return {.5f,.1f,0.f,0.f,1.1f,1.1f};
    case WeatherKind::Overcast: return {.9f,.35f,0.f,0.f,1.4f,1.2f};
    case WeatherKind::Rain:     return {.85f,.5f,1.f,0.f,1.9f,1.6f};
    case WeatherKind::Storm:    return {1.f,.9f,2.f,0.f,2.4f,3.f};
    case WeatherKind::Snow:     return {.8f,.3f,0.f,1.f,2.6f,.8f};
    case WeatherKind::Fog:      return {.6f,.2f,0.f,0.f,6.f,.3f}; }
  return {}; }
const char* toString(WeatherKind k){ static const char* n[]={"clear","cloudy","overcast","rain","storm","snow","fog"}; return n[(int)k]; }
bool weatherFromString(const std::string& s,WeatherKind& o){ for(int i=0;i<7;i++) if(s==toString((WeatherKind)i)){ o=(WeatherKind)i; return true; } return false; }

EnvironmentSystem::EnvironmentSystem(World& w,audio::AudioSystem* a,vegetation::VegetationSystem* v):w_(w),audio_(a),veg_(v){}
EnvironmentSystem::~EnvironmentSystem(){ reset(); }
ObjectId EnvironmentSystem::findActive()const{ for(ObjectId id:w_.allIds()){ const Object* o=w_.find(id); if(o&&o->environment&&o->environment->enabled&&w_.effectiveVisible(id)) return id; } return 0; }
void EnvironmentSystem::stopAmbience(){ if(audio_&&rainVoice_){ audio_->mixer().stop(rainVoice_); } rainVoice_=0; }
void EnvironmentSystem::reset(){
  Renderer& R=w_.renderer(); if(moon_.valid()){ R.removeLight(moon_); moon_={}; } if(rainTex_.valid()){ R.textures().release(rainTex_); rainTex_={}; }
  stopAmbience(); thunder_.clear(); rain_.reset(); snow_.reset(); curInit_=false; haveApplied_=false; obj_=0; stats_=EnvironmentStats{}; flash_=0; flashT_=1e9f; }
void EnvironmentSystem::ensureResources(){
  Renderer& R=w_.renderer();
  if(!rainTex_.valid()){ Image im; im.width=im.height=32; im.pixels.assign(32*32*4,0); for(int y=0;y<32;y++) for(int x=14;x<18;x++){ float fy=std::fabs((y+.5f)/32.f*2.f-1.f), fx=std::fabs((x-15.5f))/2.f; float a=std::max(0.f,1.f-fy*fy)*std::max(0.f,1.f-fx*fx); uint8_t* p=&im.pixels[((size_t)y*32+x)*4]; p[0]=p[1]=p[2]=255; p[3]=(uint8_t)std::lround(a*255.f); }
    rainTex_=R.textures().create("env/rain_streak",im,TextureUsage::BaseColor); }
  if(!moon_.valid()){ LightDesc l; l.type=LightType::Directional; l.direction={0,-1,0}; l.color={.55f,.65f,1.f}; l.intensity=0.f; l.enabled=false; l.castShadows=false; moon_=R.addLight(l); }
  if(audio_&&!thunderClip_){   // procedural clips (no asset files): low rumble with crack + decaying tail, and a filtered-noise rain bed
    thunderClip_=std::make_shared<audio::AudioClip>(); thunderClip_->name="env/thunder"; thunderClip_->channels=1; thunderClip_->sampleRate=48000; const int n=48000*4; thunderClip_->data.resize((size_t)n); float lp=0,lp2=0; uint32_t s=77;
    for(int i=0;i<n;i++){ s^=s<<13; s^=s>>17; s^=s<<5; float nz=((s&0xFFFF)/32768.f-1.f); float t=(float)i/48000.f; lp+=(nz-lp)*.015f; lp2+=(lp-lp2)*.05f; float env=std::exp(-t*1.1f)*(1.f-std::exp(-t*40.f)); float roll=.6f+.4f*std::sin(t*9.f+std::sin(t*3.f)*2.f); thunderClip_->data[(size_t)i]=std::max(-1.f,std::min(1.f,(lp*5.f+lp2*9.f)*env*roll*.8f+(t<.15f?nz*.3f*std::exp(-t*25.f):0.f))); }
    audio_->registerClip("env/thunder",thunderClip_);
    rainClip_=std::make_shared<audio::AudioClip>(); rainClip_->name="env/rain"; rainClip_->channels=1; rainClip_->sampleRate=48000; const int rn=48000*2; rainClip_->data.resize((size_t)rn); float hp=0,prev=0;
    for(int i=0;i<rn;i++){ s^=s<<13; s^=s>>17; s^=s<<5; float nz=((s&0xFFFF)/32768.f-1.f); hp+=(nz-hp)*.5f; float x=hp-prev*.3f; prev=hp; float fade=std::min(1.f,std::min(i,rn-1-i)/2400.f); rainClip_->data[(size_t)i]=x*.18f*fade; }
    audio_->registerClip("env/rain",rainClip_); } }

bool EnvironmentSystem::setWeather(WeatherKind k,float tr){ Object* o=obj_?w_.find(obj_):nullptr; if(!o||!o->environment) return false; o->environment->weather=k; if(tr>=0.f) o->environment->transitionSeconds=std::min(600.f,tr); if(tr==0.f){ cur_=targetOf(k); curInit_=true; } w_.touch(); return true; }
bool EnvironmentSystem::setTimeOfDay(float h){ Object* o=obj_?w_.find(obj_):nullptr; if(!o||!o->environment||!std::isfinite(h)) return false; h=std::fmod(h,24.f); if(h<0) h+=24.f; o->environment->timeOfDay=h; time_=h; haveApplied_=false; w_.touch(); return true; }
WeatherKind EnvironmentSystem::weather()const{ const Object* o=obj_?w_.find(obj_):nullptr; return o&&o->environment?o->environment->weather:WeatherKind::Clear; }
void EnvironmentSystem::triggerLightning(float dist){
  if(dist<0) dist=300.f+rnd()*2700.f; dist=std::min(dist,20000.f); flashT_=0; stats_.strikes++; thunder_.push_back({std::min(10.f,dist/340.f),std::max(.05f,1.f-dist/6000.f)}); }

void EnvironmentSystem::update(const Camera& cam,float dt,bool advance){
  auto t0=std::chrono::steady_clock::now(); stats_.active=false; dt=std::max(0.f,std::min(.25f,std::isfinite(dt)?dt:0.f));
  const ObjectId found=findActive();
  if(found!=obj_){ obj_=found; haveApplied_=false; }
  Renderer& R=w_.renderer();
  if(!obj_){ if(moon_.valid()){ if(LightDesc* l=R.light(moon_)) l->enabled=false; } stopAmbience(); stats_.precipAlive=rain_.alive()+snow_.alive(); stats_.updateMs=0; return; }
  const EnvironmentC C=*w_.find(obj_)->environment; ensureResources(); stats_.active=true;
  // ---- clock ----
  if(!haveApplied_||applied_.timeOfDay!=C.timeOfDay){ time_=C.timeOfDay; }
  if(advance&&C.autoAdvance&&C.dayLengthMinutes>0.f){ time_+=(double)dt*24.0/((double)C.dayLengthMinutes*60.0); time_=std::fmod(time_,24.0); if(time_<0) time_+=24.0; }
  applied_=C; haveApplied_=true;
  // ---- weather blend ----
  const WeatherState tgt=targetOf(C.weather); if(!curInit_){ cur_=tgt; curInit_=true; }
  { const float k=C.transitionSeconds<=0.f?1.f:1.f-std::exp(-dt*3.f/C.transitionSeconds); cur_.cloud=lerpf(cur_.cloud,tgt.cloud,k); cur_.dark=lerpf(cur_.dark,tgt.dark,k); cur_.rain=lerpf(cur_.rain,tgt.rain,k); cur_.snow=lerpf(cur_.snow,tgt.snow,k); cur_.fog=lerpf(cur_.fog,tgt.fog,k); cur_.wind=lerpf(cur_.wind,tgt.wind,k); }
  // ---- wind ----
  windClock_+=dt; const float gust=1.f+.3f*std::sin(windClock_*.7f)+.2f*std::sin(windClock_*1.9f+1.f); windDir_=C.windDirection+8.f*std::sin(windClock_*.23f); windNow_=std::max(0.f,std::min(4.f,C.windStrength*cur_.wind*gust));
  if(veg_){ veg_->settings.windDirection=windDir_; veg_->settings.windStrength=windNow_; }
  // ---- lightning (storm clouds only) ----
  if(flashT_<10.f) flashT_+=dt;
  const bool stormy=C.lightning&&cur_.dark>.6f&&cur_.rain>.5f;
  if(stormy){ nextStrike_-=dt; if(nextStrike_<=0){ triggerLightning(-1.f); nextStrike_=-std::log(std::max(1e-4f,rnd()))*C.lightningInterval/std::max(.5f,cur_.rain); } } else nextStrike_=std::max(nextStrike_,2.f);
  { const float t=flashT_; flash_=t>=.6f?0.f:std::max(std::exp(-t*18.f)*(t<.12f?1.f:0.f)+.0f,.7f*std::exp(-(t-.16f)*(t-.16f)*500.f)+(t<.12f?std::exp(-t*18.f):0.f)); flash_=clamp01(flash_); }
  for(auto it=thunder_.begin();it!=thunder_.end();){ it->delay-=dt; if(it->delay<=0){ stats_.thunders++; if(audio_&&thunderClip_){ audio::VoiceParams p; p.spatial=false; p.volume=std::min(2.f,it->volume*C.thunderVolume); audio_->mixer().play(thunderClip_,p); } it=thunder_.erase(it); } else ++it; }
  // ---- sky / sun / moon ----
  SkySettings& S=R.settings.sky; S.dynamic=true; S.timeOfDay=(float)time_; S.latitudeDeg=C.latitude; S.dayOfYear=C.dayOfYear; S.northDeg=C.northDeg; S.sunIntensity=C.sunIntensity; S.sunDrivesDirectionalLight=true;
  cloudClock_+=dt*(.4f+.6f*windNow_); S.cloudCoverage=clamp01(cur_.cloud); S.cloudDarkness=clamp01(cur_.dark); S.cloudTime=cloudClock_;
  SkyState st=sky::evaluate(S); sunDir_=st.sunDirection; daylight_=clamp01(1.f-st.nightFactor);
  { const float mt=(float)time_+24.f*C.moonPhase; Vec3 d=sky::sunDirection(mt,C.latitude,C.dayOfYear); if(C.northDeg!=0){ float a=C.northDeg*kPi/180.f, c=std::cos(a), sn=std::sin(a); d={c*d.x+sn*d.z,d.y,-sn*d.x+c*d.z}; } moonDir_=d;
    const float phaseBright=1.f-std::fabs(2.f*C.moonPhase-1.f); const float up=clamp01((d.y+.05f)*6.f); const float vis=up*(1.f-daylight_)*(1.f-.75f*clamp01(cur_.cloud)); S.moonDirection=d; S.moonIntensity=(.15f+.85f*phaseBright)*up*(1.f-daylight_);
    S.starIntensity=(1.f-clamp01(cur_.cloud*1.1f))*(1.f-clamp01(cur_.fog*.1f-.1f));
    if(LightDesc* l=R.light(moon_)){ l->direction=d*-1.f; l->color={.55f,.65f,1.f}; l->intensity=.22f*(.15f+.85f*phaseBright)*vis; l->enabled=vis>.01f; } }
  S.ambientIntensity=(C.nightAmbient+(1.f-C.nightAmbient)*daylight_)*(1.f-.3f*cur_.dark)+flash_*2.5f; S.skyIntensity=S.skyIntensity*(1.f+flash_*3.f);
  // ---- fog ----
  FogSettings& F=R.settings.fog; const float fm=C.fogScale*cur_.fog; if(fm>0.f){ F.enabled=true; F.density=std::min(.2f,F.density*fm); F.heightFalloff=F.heightFalloff/(1.f+std::max(0.f,fm-1.f)*.25f); F.maxOpacity=std::min(.97f,F.maxOpacity+std::max(0.f,fm-1.f)*.03f); } else F.enabled=false;
  if(volumetricFog){ VolumetricFogSettings& V=R.settings.volFog; V.enabled=fm>0.f; V.density=std::min(.5f,std::max(0.f,volumetricDensity)*fm); }
  // ---- precipitation (particles follow the camera; drawn with the renderer's instanced sprites) ----
  const float rainI=clamp01(cur_.rain/2.f)*C.precipitationScale*1.f+0.f, snowI=clamp01(cur_.snow)*C.precipitationScale; const float rainAmt=cur_.rain>1.f?std::min(2.f,cur_.rain)*C.precipitationScale:cur_.rain*C.precipitationScale;
  const Vec3 wv{std::cos(windDir_*kPi/180.f)*windNow_*2.5f,0,std::sin(windDir_*kPi/180.f)*windNow_*2.5f}; const Vec3 g{0,-9.81f,0}; const size_t cap=(size_t)std::max(0.f,C.maxPrecipParticles*std::max(0.f,std::min(1.f,qualityScale)));
  { ParticleEmitterC rc=particles::makePreset(particles::Preset::Rain); rc.maxParticles=(int)std::min<size_t>(cap,(size_t)rc.maxParticles*2); rc.rate=std::min(2600.f,1300.f*rainAmt); rc.shapeSize=14.f; rc.force={wv.x,-8.f,wv.z}; rc.sizeStart=rc.sizeEnd=.5f; rc.sizeVariance=.2f; rc.alphaStart=rc.alphaEnd=.35f; rc.lifeMin=1.1f; rc.lifeMax=1.4f; rc.loop=true; rc.playOnStart=true;
    rain_.configure(rc); if(rainAmt>.02f&&!rain_.emitting()) rain_.play(); if(rainAmt<=.02f&&rain_.emitting()) rain_.stop(false);
    Mat4 W=Mat4::TRS(cam.position+Vec3{0,9.f,0},Quat{},{1,1,1}); rain_.update(dt,W,g,1.f,cap); }
  { ParticleEmitterC sc=particles::makePreset(particles::Preset::Dust); sc.maxParticles=(int)std::min<size_t>(cap,3000); sc.rate=std::min(500.f,420.f*snowI); sc.shape=EmitShape::Box; sc.shapeSize=16.f; sc.speedMin=sc.speedMax=0.f; sc.gravity=0.f; sc.force={wv.x*.6f,-1.4f,wv.z*.6f}; sc.turbulence=1.2f; sc.drag=.3f; sc.lifeMin=5.f; sc.lifeMax=7.f; sc.sizeStart=sc.sizeEnd=.09f; sc.sizeVariance=.5f; sc.colorStart=sc.colorEnd={.95f,.97f,1.f}; sc.alphaStart=sc.alphaEnd=.9f; sc.fadeIn=.1f; sc.blend=ParticleBlend::Alpha; sc.coneAngle=90.f;
    snow_.configure(sc); if(snowI>.02f&&!snow_.emitting()) snow_.play(); if(snowI<=.02f&&snow_.emitting()) snow_.stop(false);
    Mat4 W=Mat4::TRS(cam.position+Vec3{0,7.f,0},Quat{},{1,1,1}); snow_.update(dt,W,g,1.f,cap); }
  (void)rainI;
  stats_.precipAlive=rain_.alive()+snow_.alive();
  if(rain_.alive()){ scratch_.clear(); rain_.build(scratch_,Mat4{},cam.position,false); R.submitParticles(scratch_.data(),(uint32_t)scratch_.size(),rainTex_,false,1,1); }
  if(snow_.alive()){ scratch_.clear(); snow_.build(scratch_,Mat4{},cam.position,false); R.submitParticles(scratch_.data(),(uint32_t)scratch_.size(),TextureId{},false,1,1); }
  // ---- rain bed ----
  if(audio_&&rainClip_){ const float vol=std::min(.8f,rainAmt*.35f); if(vol>.02f){ audio::VoiceParams p; p.spatial=false; p.loop=true; p.volume=vol; if(!rainVoice_||!audio_->mixer().isActive(rainVoice_)) rainVoice_=audio_->mixer().play(rainClip_,p); else audio_->mixer().setParams(rainVoice_,p); } else stopAmbience(); }
  stats_.timeOfDay=time_; stats_.daylight=daylight_; stats_.cloud=cur_.cloud; stats_.rain=cur_.rain; stats_.snow=cur_.snow; stats_.fogDensity=F.enabled?F.density:0.f; stats_.windStrength=windNow_; stats_.flash=flash_;
  stats_.updateMs=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-t0).count(); }
}
