#include "AudioMixer.h"
#include <algorithm>
#include <chrono>
#include <cmath>
namespace nx::audio {
float attenuation(Rolloff r,float d,float mn,float mx){
  if(!(d==d)) return 0.f; mn=std::max(1e-4f,mn); mx=std::max(mx,mn*1.0001f); if(d<=mn) return 1.f; if(d>=mx) return 0.f; float g;
  switch(r){ case Rolloff::Linear: g=1.f-(d-mn)/(mx-mn); break; case Rolloff::Logarithmic: g=1.f-std::log(d/mn)/std::log(mx/mn); break; default: g=mn/d; }
  if(r!=Rolloff::Linear){ float fade=(mx-d)/(.1f*(mx-mn)); if(fade<1.f) g*=std::max(0.f,fade); }          // inverse / log: fade to exactly 0 over the last 10% so "max distance" is silent
  return std::max(0.f,std::min(1.f,g)); }
Spatial spatialize(const VoiceParams& p,Vec3 lp,Quat lr){
  Spatial s; float vol=std::max(0.f,p.volume);
  if(!p.spatial){ s.gain=vol; s.left=s.right=1.f; return s; }
  Vec3 rel=lp.x==lp.x?(Quat{-lr.x,-lr.y,-lr.z,lr.w}).rotate(p.position-lp):Vec3{}; float d=length(rel); s.gain=vol*attenuation(p.rolloff,d,p.minDistance,p.maxDistance);
  float pan=d>1e-4f?std::max(-1.f,std::min(1.f,rel.x/d)):0.f; float a=(pan+1.f)*0.78539816f; s.left=std::cos(a); s.right=std::sin(a); return s; }
AudioMixer::AudioMixer(int rate,int maxVoices):rate_(std::max(8000,std::min(384000,rate))),maxVoices_(std::max(1,std::min(256,maxVoices))){ voices_.reserve((size_t)maxVoices_); st_.maxVoices=maxVoices_; }
AudioMixer::Voice* AudioMixer::find(VoiceId v){ if(!v) return nullptr; for(auto& x:voices_) if(x.id==v) return &x; return nullptr; }
const AudioMixer::Voice* AudioMixer::find(VoiceId v)const{ if(!v) return nullptr; for(auto& x:voices_) if(x.id==v) return &x; return nullptr; }
static VoiceParams sane(VoiceParams p){ auto f=[](float x,float d){ return std::isfinite(x)?x:d; }; p.volume=std::max(0.f,std::min(8.f,f(p.volume,1.f))); p.pitch=std::max(.05f,std::min(8.f,f(p.pitch,1.f))); p.minDistance=std::max(1e-3f,f(p.minDistance,1.f));
  p.maxDistance=std::max(p.minDistance,f(p.maxDistance,50.f)); if(!std::isfinite(p.position.x+p.position.y+p.position.z)) p.position={}; return p; }
VoiceId AudioMixer::play(std::shared_ptr<const AudioClip> clip,const VoiceParams& pp,bool paused){
  if(!clip||clip->frames()==0||clip->channels<1||clip->channels>2||clip->sampleRate<1) return 0; std::lock_guard<std::mutex> l(m_); VoiceParams p=sane(pp);
  if((int)voices_.size()>=maxVoices_){                                  // steal: lowest priority first, then the quietest; never a voice with higher priority than the new one
    int best=-1; float bestScore=1e30f; for(size_t i=0;i<voices_.size();i++){ const Voice& v=voices_[i]; if(v.p.priority>p.priority) continue; float score=(float)v.p.priority*1000.f+std::max(v.curL,v.curR)+(v.p.loop?.5f:0.f); if(score<bestScore){ bestScore=score; best=(int)i; } }
    if(best<0){ st_.rejected++; return 0; } voices_.erase(voices_.begin()+best); st_.stolen++; }
  Voice v; v.id=next_++; if(!next_) next_=1; v.clip=std::move(clip); v.p=p; v.paused=paused; v.playing=!paused; voices_.push_back(std::move(v)); return voices_.back().id; }
bool AudioMixer::pause(VoiceId id){ std::lock_guard<std::mutex> l(m_); Voice* v=find(id); if(!v) return false; v->paused=true; v->playing=false; return true; }
bool AudioMixer::resume(VoiceId id){ std::lock_guard<std::mutex> l(m_); Voice* v=find(id); if(!v) return false; v->paused=false; v->playing=true; return true; }
bool AudioMixer::stop(VoiceId id){ std::lock_guard<std::mutex> l(m_); for(size_t i=0;i<voices_.size();i++) if(voices_[i].id==id&&id){ voices_.erase(voices_.begin()+(long)i); return true; } return false; }
bool AudioMixer::setParams(VoiceId id,const VoiceParams& p){ std::lock_guard<std::mutex> l(m_); Voice* v=find(id); if(!v) return false; v->p=sane(p); return true; }
bool AudioMixer::setPosition(VoiceId id,Vec3 pos){ std::lock_guard<std::mutex> l(m_); Voice* v=find(id); if(!v||!std::isfinite(pos.x+pos.y+pos.z)) return false; v->p.position=pos; return true; }
bool AudioMixer::isActive(VoiceId id)const{ std::lock_guard<std::mutex> l(m_); return find(id)!=nullptr; }
bool AudioMixer::isPlaying(VoiceId id)const{ std::lock_guard<std::mutex> l(m_); const Voice* v=find(id); return v&&v->playing; }
double AudioMixer::timeOf(VoiceId id)const{ std::lock_guard<std::mutex> l(m_); const Voice* v=find(id); return v?v->pos/v->clip->sampleRate:-1.0; }
void AudioMixer::stopAll(){ std::lock_guard<std::mutex> l(m_); voices_.clear(); }
void AudioMixer::setListener(Vec3 p,Quat r,float vol){ std::lock_guard<std::mutex> l(m_); if(std::isfinite(p.x+p.y+p.z)) lpos_=p; float n=r.x*r.x+r.y*r.y+r.z*r.z+r.w*r.w; if(std::isfinite(n)&&n>1e-6f) lrot_=r; lvol_=std::isfinite(vol)?std::max(0.f,vol):1.f; }
void AudioMixer::setMasterVolume(float v){ std::lock_guard<std::mutex> l(m_); master_=std::isfinite(v)?std::max(0.f,std::min(4.f,v)):1.f; }
MixerStats AudioMixer::stats()const{ std::lock_guard<std::mutex> l(m_); MixerStats s=st_; s.active=(int)voices_.size(); return s; }
void AudioMixer::render(float* out,int frames){
  if(!out||frames<=0) return; auto t0=std::chrono::steady_clock::now(); std::fill(out,out+(size_t)frames*2,0.f); std::lock_guard<std::mutex> l(m_); float peak=0;
  for(size_t vi=0;vi<voices_.size();){ Voice& v=voices_[vi]; const AudioClip& c=*v.clip;
    if(!v.playing){ vi++; continue; }
    Spatial sp=spatialize(v.p,lpos_,lrot_); float base=v.p.mute?0.f:sp.gain*lvol_*master_; float tl=base*sp.left, tr=base*sp.right; if(!v.p.spatial){ tl=tr=base; }
    if(v.fresh){ v.curL=tl; v.curR=tr; v.fresh=false; }                // first block: no ramp from silence (avoids a fade-in on a sound that starts right now)
    const double step=(double)c.sampleRate/rate_*v.p.pitch; const size_t nf=c.frames(); bool finished=false;
    for(int i=0;i<frames;i++){
      if(v.pos>=(double)nf){ if(v.p.loop){ v.pos=std::fmod(v.pos,(double)nf); } else { finished=true; break; } }
      size_t i0=(size_t)v.pos; double fr=v.pos-(double)i0; size_t i1=i0+1; if(i1>=nf) i1=v.p.loop?0:i0;
      float a,b2; if(c.channels==1){ float s0=c.data[i0], s1=c.data[i1]; a=b2=(float)(s0+(s1-s0)*fr); }
      else { float l0=c.data[i0*2], l1=c.data[i1*2], r0=c.data[i0*2+1], r1=c.data[i1*2+1]; a=(float)(l0+(l1-l0)*fr); b2=(float)(r0+(r1-r0)*fr); if(v.p.spatial){ a=b2=.5f*(a+b2); } }
      float t=(float)(i+1)/(float)frames; float gl=v.curL+(tl-v.curL)*t, gr=v.curR+(tr-v.curR)*t; out[(size_t)i*2]+=a*gl; out[(size_t)i*2+1]+=b2*gr; v.pos+=step; }
    v.curL=tl; v.curR=tr; if(finished){ voices_.erase(voices_.begin()+(long)vi); continue; } vi++; }
  for(int i=0;i<frames*2;i++){ float s=out[i]; float a=std::fabs(s); if(a>peak) peak=a; if(a>1.f){ out[i]=s>0?1.f:-1.f; st_.clipped++; } else if(!(s==s)) out[i]=0.f; }
  st_.peak=peak; st_.blocks++; st_.frames+=(uint64_t)frames; st_.lastBlockMs=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-t0).count(); }
}
