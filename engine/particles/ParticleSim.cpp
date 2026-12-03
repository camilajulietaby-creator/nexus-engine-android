#include "ParticleSim.h"
#include <cmath>
namespace nx::particles {
const char* toString(Preset p){ switch(p){ case Preset::Fire: return "fire"; case Preset::Smoke: return "smoke"; case Preset::Explosion: return "explosion"; case Preset::Sparks: return "sparks"; case Preset::Magic: return "magic"; case Preset::Rain: return "rain"; case Preset::Dust: return "dust"; } return "?"; }
bool presetFromString(const std::string& s,Preset& out){ for(int i=0;i<7;i++) if(s==toString((Preset)i)){ out=(Preset)i; return true; } return false; }
ParticleEmitterC makePreset(Preset p){
  ParticleEmitterC c; c.rotationMin=0; c.rotationMax=360.f;
  switch(p){
  case Preset::Fire:
    c.blend=ParticleBlend::Additive; c.shape=EmitShape::Circle; c.shapeSize=.2f; c.coneAngle=8.f; c.maxParticles=120; c.rate=45.f; c.lifeMin=.6f; c.lifeMax=1.2f; c.speedMin=.8f; c.speedMax=1.6f; c.gravity=-.15f; c.turbulence=1.5f; c.drag=.3f;
    c.sizeStart=.45f; c.sizeEnd=.05f; c.colorStart={1.f,.55f,.12f}; c.colorEnd={.9f,.1f,.02f}; c.alphaStart=.9f; c.alphaEnd=0.f; c.fadeIn=.15f; c.intensity=2.5f; c.rotationSpeed=40.f; break;
  case Preset::Smoke:
    c.blend=ParticleBlend::Alpha; c.shape=EmitShape::Circle; c.shapeSize=.25f; c.coneAngle=12.f; c.maxParticles=80; c.rate=14.f; c.lifeMin=2.5f; c.lifeMax=4.f; c.speedMin=.4f; c.speedMax=.9f; c.gravity=-.08f; c.turbulence=1.2f; c.drag=.5f;
    c.sizeStart=.5f; c.sizeEnd=1.8f; c.colorStart={.35f,.35f,.37f}; c.colorEnd={.15f,.15f,.16f}; c.alphaStart=.55f; c.alphaEnd=0.f; c.fadeIn=.2f; c.intensity=1.f; c.rotationSpeed=15.f; break;
  case Preset::Explosion:
    c.blend=ParticleBlend::Additive; c.shape=EmitShape::Sphere; c.shapeSize=.2f; c.maxParticles=160; c.rate=0.f; c.burstCount=120; c.loop=false; c.duration=.2f; c.autoDestroy=true; c.lifeMin=.4f; c.lifeMax=1.1f;
    c.speedMin=3.f; c.speedMax=9.f; c.gravity=.2f; c.drag=2.2f; c.sizeStart=.7f; c.sizeEnd=.1f; c.colorStart={1.f,.7f,.25f}; c.colorEnd={.8f,.12f,.03f}; c.alphaStart=1.f; c.alphaEnd=0.f; c.fadeIn=.02f; c.intensity=3.f; c.coneAngle=90.f; break;
  case Preset::Sparks:
    c.blend=ParticleBlend::Additive; c.shape=EmitShape::Cone; c.coneAngle=35.f; c.shapeSize=.05f; c.maxParticles=100; c.rate=60.f; c.lifeMin=.4f; c.lifeMax=1.f; c.speedMin=2.5f; c.speedMax=6.f; c.gravity=1.f; c.drag=.2f;
    c.sizeStart=.06f; c.sizeEnd=.01f; c.sizeVariance=.4f; c.colorStart={1.f,.85f,.4f}; c.colorEnd={1.f,.3f,.05f}; c.alphaStart=1.f; c.alphaEnd=0.f; c.fadeIn=0.f; c.intensity=4.f; c.rotationMax=0.f; break;
  case Preset::Magic:
    c.blend=ParticleBlend::Additive; c.shape=EmitShape::Sphere; c.shapeSize=.5f; c.maxParticles=140; c.rate=40.f; c.lifeMin=1.f; c.lifeMax=2.2f; c.speedMin=.1f; c.speedMax=.5f; c.gravity=-.05f; c.turbulence=3.f; c.drag=.8f;
    c.sizeStart=.12f; c.sizeEnd=0.f; c.colorStart={.45f,.55f,1.f}; c.colorEnd={.8f,.3f,1.f}; c.alphaStart=1.f; c.alphaEnd=0.f; c.fadeIn=.3f; c.intensity=3.f; c.coneAngle=90.f; break;
  case Preset::Rain:
    c.blend=ParticleBlend::Alpha; c.shape=EmitShape::Box; c.shapeSize=10.f; c.coneAngle=0.f; c.maxParticles=1500; c.rate=700.f; c.lifeMin=1.2f; c.lifeMax=1.5f; c.speedMin=0.f; c.speedMax=0.f; c.gravity=2.f; c.drag=0.f;
    c.sizeStart=.04f; c.sizeEnd=.04f; c.sizeVariance=.3f; c.colorStart={.7f,.75f,.85f}; c.colorEnd={.7f,.75f,.85f}; c.alphaStart=.45f; c.alphaEnd=.45f; c.fadeIn=0.f; c.rotationMax=0.f; c.force={0,-8.f,0}; break;
  case Preset::Dust:
    c.blend=ParticleBlend::Alpha; c.shape=EmitShape::Box; c.shapeSize=3.f; c.coneAngle=90.f; c.maxParticles=120; c.rate=12.f; c.lifeMin=3.f; c.lifeMax=6.f; c.speedMin=.05f; c.speedMax=.25f; c.gravity=-.01f; c.turbulence=.8f; c.drag=.4f;
    c.sizeStart=.05f; c.sizeEnd=.05f; c.colorStart={.8f,.75f,.65f}; c.colorEnd={.8f,.75f,.65f}; c.alphaStart=.35f; c.alphaEnd=0.f; c.fadeIn=.3f; c.rotationMax=0.f; break;
  }
  return c; }

namespace {
inline Vec3 dirOf(const Mat4& w,Vec3 d){ Vec3 o=w.transformPoint({0,0,0}); return w.transformPoint(d)-o; }
inline float hash1(float x,float y,float z){ float s=std::sin(x*12.9898f+y*78.233f+z*37.719f)*43758.5453f; return s-std::floor(s); }
inline float vnoise(float x,float y,float z){   // trilinear value noise in [0,1]
  float fx=std::floor(x),fy=std::floor(y),fz=std::floor(z); float tx=x-fx,ty=y-fy,tz=z-fz; tx=tx*tx*(3-2*tx); ty=ty*ty*(3-2*ty); tz=tz*tz*(3-2*tz);
  auto h=[&](int i,int j,int k){ return hash1(fx+i,fy+j,fz+k); };
  float a=h(0,0,0)+(h(1,0,0)-h(0,0,0))*tx, b=h(0,1,0)+(h(1,1,0)-h(0,1,0))*tx, c=h(0,0,1)+(h(1,0,1)-h(0,0,1))*tx, d=h(0,1,1)+(h(1,1,1)-h(0,1,1))*tx;
  float e=a+(b-a)*ty, f=c+(d-c)*ty; return e+(f-e)*tz; }
}

void ParticleSim::configure(const ParticleEmitterC& c){
  const bool reseed=c.seed!=c_.seed; c_=c;
  c_.maxParticles=std::max(1,std::min(20000,c_.maxParticles)); c_.lifeMax=std::max(c_.lifeMax,c_.lifeMin); c_.speedMax=std::max(c_.speedMax,c_.speedMin);
  c_.sheetCols=std::max(1,c_.sheetCols); c_.sheetRows=std::max(1,c_.sheetRows);
  if(reseed||rng_==1) rng_=c_.seed*2654435761u+1u; if(rng_==0) rng_=1;
  while((int)age_.size()>c_.maxParticles){ size_t i=age_.size()-1; px_.pop_back(); py_.pop_back(); pz_.pop_back(); vx_.pop_back(); vy_.pop_back(); vz_.pop_back(); age_.pop_back(); life_.pop_back(); size_.pop_back(); rot_.pop_back(); rotv_.pop_back(); seedv_.pop_back(); (void)i; } }
void ParticleSim::reset(){ kill(); rng_=c_.seed*2654435761u+1u; if(!rng_) rng_=1; emitTime_=0; acc_=0; clock_=0; pendingBurst_=0; finishedEmit_=false; startBurst_=true; warmed_=false; spawned_=0; }

void ParticleSim::spawn(size_t n,const Mat4& world,float stepOffset,Vec3 lg){
  const bool local=c_.space==ParticleSpace::Local; const float DEG=kPi/180.f;
  for(size_t k=0;k<n&&(int)age_.size()<c_.maxParticles;k++){
    // position in emitter-local space
    Vec3 p{0,0,0}; float s=c_.shapeSize;
    switch(c_.shape){
      case EmitShape::Point: break;
      case EmitShape::Sphere: { float z=rnd()*2-1, a=rnd()*2*kPi, r=std::sqrt(std::max(0.f,1-z*z)); float rr=std::cbrt(rnd()); p={r*std::cos(a)*s*rr,z*s*rr,r*std::sin(a)*s*rr}; break; }
      case EmitShape::Box: p={(rnd()*2-1)*s,(rnd()*2-1)*s*.1f,(rnd()*2-1)*s}; break;
      case EmitShape::Cone: case EmitShape::Circle: { float a=rnd()*2*kPi, rr=std::sqrt(rnd())*s; p={std::cos(a)*rr,0,std::sin(a)*rr}; break; } }
    // direction: cone around +Y (Sphere: radial from the spawn point), speed
    Vec3 d{0,1,0};
    if(c_.shape==EmitShape::Sphere){ d=length(p)>1e-5f?normalize(p):Vec3{0,1,0}; }
    else if(c_.coneAngle>0.f){ float ang=c_.coneAngle*DEG*std::sqrt(rnd()), az=rnd()*2*kPi; d={std::sin(ang)*std::cos(az),std::cos(ang),std::sin(ang)*std::sin(az)}; }
    float speed=c_.speedMin+(c_.speedMax-c_.speedMin)*rnd();
    Vec3 v=d*speed; float life=c_.lifeMin+(c_.lifeMax-c_.lifeMin)*rnd();
    Vec3 P,V;
    if(local){ P=p; V=v; } else { P=world.transformPoint(p); Vec3 wd=dirOf(world,v); V=wd; }
    (void)lg;
    float adv=std::min(stepOffset*rnd(),life*.99f);              // sub-frame spawn time: avoids visible clumps at low frame rates
    px_.push_back(P.x+V.x*adv); py_.push_back(P.y+V.y*adv); pz_.push_back(P.z+V.z*adv); vx_.push_back(V.x); vy_.push_back(V.y); vz_.push_back(V.z);
    age_.push_back(adv); life_.push_back(life); size_.push_back(1.f+(rnd()*2-1)*c_.sizeVariance); rot_.push_back((c_.rotationMin+(c_.rotationMax-c_.rotationMin)*rnd())*DEG);
    rotv_.push_back(c_.rotationSpeed*DEG*(rnd()>.5f?1.f:-1.f)); seedv_.push_back(rnd()); spawned_++; } }

void ParticleSim::step(float dt,Vec3 lg,const Mat4&){
  const float drag=std::exp(-c_.drag*dt); const bool turb=c_.turbulence>0.f; const Vec3 acc=lg*c_.gravity+c_.force;
  for(size_t i=0;i<age_.size();){
    age_[i]+=dt; if(age_[i]>=life_[i]){   // swap-remove
      size_t l=age_.size()-1; if(i!=l){ px_[i]=px_[l]; py_[i]=py_[l]; pz_[i]=pz_[l]; vx_[i]=vx_[l]; vy_[i]=vy_[l]; vz_[i]=vz_[l]; age_[i]=age_[l]; life_[i]=life_[l]; size_[i]=size_[l]; rot_[i]=rot_[l]; rotv_[i]=rotv_[l]; seedv_[i]=seedv_[l]; }
      px_.pop_back(); py_.pop_back(); pz_.pop_back(); vx_.pop_back(); vy_.pop_back(); vz_.pop_back(); age_.pop_back(); life_.pop_back(); size_.pop_back(); rot_.pop_back(); rotv_.pop_back(); seedv_.pop_back(); continue; }
    float ax=acc.x, ay=acc.y, az=acc.z;
    if(turb){ float t=clock_*.7f+seedv_[i]*10.f; float k=.6f; ax+=(vnoise(px_[i]*k+t,py_[i]*k,pz_[i]*k)-.5f)*2*c_.turbulence; ay+=(vnoise(px_[i]*k,py_[i]*k+t+17.f,pz_[i]*k)-.5f)*2*c_.turbulence; az+=(vnoise(px_[i]*k,py_[i]*k,pz_[i]*k+t+41.f)-.5f)*2*c_.turbulence; }
    vx_[i]=(vx_[i]+ax*dt)*drag; vy_[i]=(vy_[i]+ay*dt)*drag; vz_[i]=(vz_[i]+az*dt)*drag;
    px_[i]+=vx_[i]*dt; py_[i]+=vy_[i]*dt; pz_[i]+=vz_[i]*dt; rot_[i]+=rotv_[i]*dt; i++; } }

size_t ParticleSim::update(float dt,const Mat4& world,Vec3 gravity,float emissionScale,size_t budget){
  if(!std::isfinite(dt)||dt<=0.f) return 0; dt=std::min(dt,.1f);
  if(!std::isfinite(emissionScale)) emissionScale=1.f; emissionScale=std::max(0.f,std::min(1.f,emissionScale));
  const bool local=c_.space==ParticleSpace::Local; Vec3 lg=gravity; Mat4 toLocal;
  if(local){ bool ok=false; toLocal=world.inverse(&ok); Vec3 o=toLocal.transformPoint({0,0,0}); lg=toLocal.transformPoint(gravity)-o; }
  size_t spawnedNow=0;
  auto emitN=[&](size_t n,float off){ n=std::min(n,budget-std::min(budget,spawnedNow)); size_t before=age_.size(); spawn(n,world,off,lg); spawnedNow+=age_.size()-before; };
  if(!warmed_){ warmed_=true;
    if(c_.prewarm&&c_.loop&&c_.rate>0.f){ const float h=1.f/30.f; for(float t=0;t<c_.lifeMax;t+=h){ acc_+=c_.rate*h; size_t n=(size_t)acc_; acc_-=(float)n; spawn(n,world,h,lg); step(h,lg,toLocal); clock_+=h; } spawnedNow=0; } }
  if(playing_&&!finishedEmit_){
    if(startBurst_){ startBurst_=false; if(c_.burstCount>0) emitN((size_t)c_.burstCount,0.f); }
    if(pendingBurst_>0){ int n=pendingBurst_; pendingBurst_=0; emitN((size_t)n,0.f); }
    emitTime_+=dt;
    if(c_.rate>0.f&&emissionScale>0.f){ acc_+=c_.rate*emissionScale*dt; size_t n=(size_t)acc_; acc_-=(float)n; if(n>(size_t)c_.maxParticles){ n=(size_t)c_.maxParticles; acc_=0; } emitN(n,dt); }
    if(emitTime_>=c_.duration){ if(c_.loop){ emitTime_-=c_.duration; if(c_.burstCount>0) emitN((size_t)c_.burstCount,0.f); } else finishedEmit_=true; } }
  else if(pendingBurst_>0){ pendingBurst_=0; }
  if(playing_||finishedEmit_){ step(dt,lg,toLocal); clock_+=dt; }       // stop() lets alive particles live out; pause() freezes everything
  return spawnedNow; }

void ParticleSim::build(std::vector<ParticleInstanceGPU>& out,const Mat4& world,Vec3 cam,bool sort) const{
  const size_t n=age_.size(); if(!n) return; const size_t base=out.size(); out.resize(base+n); const bool local=c_.space==ParticleSpace::Local;
  const float cols=(float)c_.sheetCols, rows=(float)c_.sheetRows, frames=cols*rows;
  for(size_t i=0;i<n;i++){
    ParticleInstanceGPU& g=out[base+i]; float t=age_[i]/life_[i]; Vec3 p{px_[i],py_[i],pz_[i]}; if(local) p=world.transformPoint(p);
    g.pos[0]=p.x; g.pos[1]=p.y; g.pos[2]=p.z; g.size=(c_.sizeStart+(c_.sizeEnd-c_.sizeStart)*t)*size_[i];
    float a=c_.alphaStart+(c_.alphaEnd-c_.alphaStart)*t; if(c_.fadeIn>0.f&&t<c_.fadeIn) a*=t/c_.fadeIn;
    for(int k=0;k<3;k++){ float s=(&c_.colorStart.x)[k], e=(&c_.colorEnd.x)[k]; g.color[k]=(s+(e-s)*t)*c_.intensity; }
    g.color[3]=std::max(0.f,std::min(1.f,a)); g.rotation=rot_[i];
    g.frame=frames>1.f?(c_.sheetFps>0.f?std::floor(std::fmod(age_[i]*c_.sheetFps,frames)):std::min(frames-1.f,std::floor(t*frames))):0.f; g.pad0=g.pad1=0; }
  if(sort&&n>1){ std::sort(out.begin()+base,out.end(),[&](const ParticleInstanceGPU& a,const ParticleInstanceGPU& b){
      float da=(a.pos[0]-cam.x)*(a.pos[0]-cam.x)+(a.pos[1]-cam.y)*(a.pos[1]-cam.y)+(a.pos[2]-cam.z)*(a.pos[2]-cam.z), db=(b.pos[0]-cam.x)*(b.pos[0]-cam.x)+(b.pos[1]-cam.y)*(b.pos[1]-cam.y)+(b.pos[2]-cam.z)*(b.pos[2]-cam.z); return da>db; }); } }

AABB ParticleSim::bounds(const Mat4& world)const{
  AABB b; if(age_.empty()){ b.min={1,1,1}; b.max={-1,-1,-1}; return b; }
  Vec3 lo{1e30f,1e30f,1e30f}, hi{-1e30f,-1e30f,-1e30f}; float maxSize=0;
  for(size_t i=0;i<age_.size();i++){ Vec3 p{px_[i],py_[i],pz_[i]}; if(c_.space==ParticleSpace::Local) p=world.transformPoint(p); lo=vmin(lo,p); hi=vmax(hi,p); }
  maxSize=std::max(c_.sizeStart,c_.sizeEnd)*(1.f+c_.sizeVariance); Vec3 m{maxSize,maxSize,maxSize}; b.min=lo-m; b.max=hi+m; return b; }
}
