#include "MemoryBudget.h"
#include <algorithm>
#include <cstdio>
namespace nx {
const char* toString(MemCategory c){ switch(c){ case MemCategory::Textures: return "textures"; case MemCategory::Meshes: return "meshes"; case MemCategory::RenderTargets: return "renderTargets";
  case MemCategory::Audio: return "audio"; case MemCategory::Particles: return "particles"; case MemCategory::Other: return "other"; default: return "?"; } }
MemoryBudgetConfig MemoryBudgetConfig::forDevice(uint64_t physical,uint64_t available,uint64_t used){
  MemoryBudgetConfig c; const uint64_t MB=1u<<20; uint64_t total=(uint64_t)((double)physical*.45); total=std::max<uint64_t>(256*MB,std::min<uint64_t>(3072*MB,total));
  if(physical==0) total=1024*MB;
  if(available>0) total=std::min<uint64_t>(total,used+(uint64_t)((double)available*.8)); total=std::max<uint64_t>(total,128*MB);
  c.totalBytes=(size_t)total; c.maxTextureDim= physical>=6000*MB?4096u:(physical>=3500*MB?2048u:1024u); if(physical==0) c.maxTextureDim=2048;
  return c; }
void MemoryBudget::configure(const MemoryBudgetConfig& c){
  cfg_=c; if(cfg_.totalBytes<(1u<<20)) cfg_.totalBytes=1u<<20; cfg_.warningAt=std::max(.1f,std::min(.99f,cfg_.warningAt)); cfg_.criticalAt=std::max(cfg_.warningAt,std::min(1.f,cfg_.criticalAt));
  for(int i=0;i<(int)MemCategory::Count;i++){ const float f=std::max(0.f,std::min(1.f,cfg_.fraction[i])); limit_[i]=(size_t)((double)cfg_.totalBytes*f); } }
size_t MemoryBudget::usedTotal()const{ size_t t=0; for(auto& u:used_) t+=u.load(std::memory_order_relaxed); return t; }
void MemoryBudget::bumpPeak(){ const size_t t=usedTotal(); size_t p=peak_.load(); while(t>p&&!peak_.compare_exchange_weak(p,t)){} }
bool MemoryBudget::tryReserve(MemCategory c,size_t bytes){
  auto& u=used_[(int)c]; size_t cur=u.load();
  for(;;){ if(cur+bytes>limit_[(int)c]||usedTotal()+bytes>cfg_.totalBytes){ refused_++; return false; } if(u.compare_exchange_weak(cur,cur+bytes)) break; }
  bumpPeak(); return true; }
void MemoryBudget::reserve(MemCategory c,size_t bytes){ used_[(int)c].fetch_add(bytes); bumpPeak(); }
void MemoryBudget::release(MemCategory c,size_t bytes){ auto& u=used_[(int)c]; size_t cur=u.load(); for(;;){ const size_t n=cur>=bytes?cur-bytes:0; if(cur<bytes) underflows_++; if(u.compare_exchange_weak(cur,n)) break; } }
void MemoryBudget::set(MemCategory c,size_t bytes){ used_[(int)c].store(bytes); bumpPeak(); }
size_t MemoryBudget::headroom(MemCategory c)const{ const size_t u=used(c), l=limit(c); const size_t a=u<l?l-u:0; const size_t t=usedTotal(), tl=cfg_.totalBytes; const size_t b=t<tl?tl-t:0; return std::min(a,b); }
float MemoryBudget::pressure()const{ return (float)((double)usedTotal()/(double)std::max<size_t>(1,cfg_.totalBytes)); }
MemoryPressure MemoryBudget::level()const{ const float p=pressure(); return p>=cfg_.criticalAt?MemoryPressure::Critical:(p>=cfg_.warningAt?MemoryPressure::Warning:MemoryPressure::Normal); }
std::string MemoryBudget::toJson()const{
  char b[256]; std::string s="{"; std::snprintf(b,sizeof b,"\"totalLimit\":%zu,\"used\":%zu,\"peak\":%zu,\"pressure\":%.3f,\"refused\":%llu,\"categories\":{",cfg_.totalBytes,usedTotal(),peakTotal(),pressure(),(unsigned long long)refused_.load()); s+=b;
  for(int i=0;i<(int)MemCategory::Count;i++){ std::snprintf(b,sizeof b,"%s\"%s\":{\"used\":%zu,\"limit\":%zu}",i?",":"",toString((MemCategory)i),used((MemCategory)i),limit((MemCategory)i)); s+=b; }
  return s+"}}"; }
}
