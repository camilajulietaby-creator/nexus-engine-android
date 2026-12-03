#include "TextureManager.h"
#include <algorithm>
#include <cstdio>
namespace nx {
const char* toString(TextureUsage u){
  switch(u){ case TextureUsage::BaseColor: return "BaseColor"; case TextureUsage::Normal: return "Normal"; case TextureUsage::Metallic: return "Metallic";
    case TextureUsage::Roughness: return "Roughness"; case TextureUsage::AmbientOcclusion: return "AO"; case TextureUsage::Emissive: return "Emissive";
    case TextureUsage::PackedORM: return "ORM"; case TextureUsage::Data: return "Data"; default: return "?"; }
}
size_t TextureManager::mipChainBytes(uint32_t w,uint32_t h,uint32_t levels){
  size_t total=0; for(uint32_t l=0;l<levels;l++){ total+=(size_t)w*h*4; w=w>1?w/2:1; h=h>1?h/2:1; } return total;
}
TextureManager::TextureManager(rhi::IRenderDevice& dev,size_t budget):dev_(dev){
  stats_.budgetBytes=budget;
  rhi::DeviceCaps caps=dev_.caps(); maxDim_=caps.maxTextureSize;
  anisotropy_=std::max(1u,std::min(16u,caps.maxAnisotropy));
  rhi::SamplerDesc sd; sd.maxAnisotropy=anisotropy_; sampler_=dev_.createSampler(sd);
  for(int u=0;u<(int)TextureUsage::Count;u++){
    TextureUsage usage=(TextureUsage)u; Image img; img.width=img.height=1;
    img.pixels= usage==TextureUsage::Normal ? std::vector<uint8_t>{128,128,255,255} : std::vector<uint8_t>{255,255,255,255};
    defaults_[u]=upload(std::string("__default_")+toString(usage),img,usage,true);
  }
}
TextureManager::~TextureManager(){
  for(uint32_t i=0;i<entries_.size();i++) if(entries_[i].used) dev_.destroy(entries_[i].handle);
  dev_.destroy(sampler_);
}
TextureManager::Entry* TextureManager::entry(TextureId id){
  if(!id.valid()||id.index>=entries_.size()) return nullptr;
  Entry& e=entries_[id.index]; return (e.used&&e.gen==id.gen)?&e:nullptr;
}
const TextureManager::Entry* TextureManager::entry(TextureId id)const{ return const_cast<TextureManager*>(this)->entry(id); }
bool TextureManager::alive(TextureId id)const{ return entry(id)!=nullptr; }
rhi::TextureHandle TextureManager::gpu(TextureId id)const{ const Entry* e=entry(id); return e?e->handle:rhi::TextureHandle{}; }
const TextureInfo* TextureManager::info(TextureId id)const{ const Entry* e=entry(id); return e?&e->info:nullptr; }
TextureId TextureManager::defaultTexture(TextureUsage u)const{ return defaults_[(int)u]; }
void TextureManager::addRef(TextureId id){ if(Entry* e=entry(id)) e->info.refCount++; }
void TextureManager::release(TextureId id){ Entry* e=entry(id); if(e&&e->info.refCount>0) e->info.refCount--; }
void TextureManager::touch(TextureId id,uint64_t frame){ if(Entry* e=entry(id)) e->info.lastUsedFrame=frame; }
TextureId TextureManager::find(const std::string& key,TextureUsage u)const{
  auto it=lookup_.find(cacheKey(key,u)); if(it==lookup_.end()) return {}; return {it->second,entries_[it->second].gen};
}

TextureId TextureManager::load(const std::string& path,TextureUsage usage,std::string* err){
  if(TextureId hit=find(path,usage); hit.valid()){ stats_.cacheHits++; addRef(hit); return hit; }
  Image img; if(!loadImageFile(path,img,err)){ stats_.loadFailures++; return {}; }
  stats_.cacheMisses++; return upload(path,img,usage,false);
}
TextureId TextureManager::loadFromMemory(const std::string& key,const uint8_t* data,size_t size,TextureUsage usage,std::string* err){
  if(TextureId hit=find(key,usage); hit.valid()){ stats_.cacheHits++; addRef(hit); return hit; }
  Image img; if(!decodeImage(data,size,img,err)){ stats_.loadFailures++; return {}; }
  stats_.cacheMisses++; return upload(key,img,usage,false);
}
TextureId TextureManager::create(const std::string& key,const Image& image,TextureUsage usage){
  if(TextureId hit=find(key,usage); hit.valid()){ stats_.cacheHits++; addRef(hit); return hit; }
  if(image.empty()||image.pixels.size()!=(size_t)image.width*image.height*4){ stats_.loadFailures++; return {}; }
  stats_.cacheMisses++; return upload(key,image,usage,false);
}
TextureId TextureManager::createSolid(const std::string& key,uint8_t r,uint8_t g,uint8_t b,uint8_t a,TextureUsage usage){
  Image img; img.width=img.height=1; img.pixels={r,g,b,a}; return create(key,img,usage);
}
TextureId TextureManager::createChecker(const std::string& key,uint32_t size,uint32_t cell,uint32_t ca,uint32_t cb,TextureUsage usage){
  if(TextureId hit=find(key,usage); hit.valid()){ stats_.cacheHits++; addRef(hit); return hit; }
  Image img; img.width=img.height=size; img.pixels.resize((size_t)size*size*4); if(!cell) cell=1;
  for(uint32_t y=0;y<size;y++)for(uint32_t x=0;x<size;x++){ uint32_t c=(((x/cell)+(y/cell))&1)?ca:cb;  // 0xAABBGGRR
    uint8_t* p=&img.pixels[((size_t)y*size+x)*4]; p[0]=c&255; p[1]=(c>>8)&255; p[2]=(c>>16)&255; p[3]=c>>24; }
  return create(key,img,usage);
}

namespace {
rhi::PixelFormat withSRGB(rhi::PixelFormat f,bool srgb){
  using P=rhi::PixelFormat; struct M{ P lin,s; }; static const M m[]={{P::ETC2_RGB8,P::ETC2_RGB8_sRGB},{P::ETC2_RGBA8,P::ETC2_RGBA8_sRGB},{P::ASTC_4x4,P::ASTC_4x4_sRGB},{P::ASTC_6x6,P::ASTC_6x6_sRGB},{P::ASTC_8x8,P::ASTC_8x8_sRGB}};
  for(const M& x:m) if(f==x.lin||f==x.s) return srgb?x.s:x.lin; return f; }
bool formatSupported(const rhi::DeviceCaps& c,rhi::PixelFormat f){
  using P=rhi::PixelFormat; switch(f){ case P::ETC2_RGB8: case P::ETC2_RGB8_sRGB: case P::ETC2_RGBA8: case P::ETC2_RGBA8_sRGB: return c.etc2; default: return rhi::isCompressed(f)?c.astc:true; } }
bool hasAlpha(const Image& im){ for(size_t i=3;i<im.pixels.size();i+=4) if(im.pixels[i]!=255) return true; return false; }
uint32_t nextPow2(uint32_t v){ uint32_t p=1; while(p<v&&p<(1u<<15)) p<<=1; return p; }
}

// Builds the GPU texture from CPU levels (level 0 first), skipping the first `first` levels. Compresses to ETC2 when enabled and sensible, else uploads RGBA8.
bool TextureManager::createGpu(const std::vector<Image>& lv,size_t first,TextureUsage usage,bool alpha,const char* name,Gpu& out){
  if(first>=lv.size()) return false; const rhi::DeviceCaps caps=dev_.caps(); const Image& top=lv[first]; out=Gpu{};
  const bool srgb=isSRGB(usage);
  const bool wantComp=compression_.enabled&&caps.etc2&&std::max(top.width,top.height)>=compression_.minDimension&&(usage!=TextureUsage::Normal||compression_.compressNormals)&&(!alpha||compression_.compressAlpha);
  std::vector<std::vector<uint8_t>> enc; std::vector<rhi::TextureMipData> mips;
  if(wantComp){ EtcEncodeOptions eo; eo.fast=compression_.fast; eo.alpha=alpha; enc.resize(lv.size()-first);
    for(size_t i=first;i<lv.size();i++){ encodeETC2(lv[i].pixels.data(),lv[i].width,lv[i].height,eo,enc[i-first]); mips.push_back({enc[i-first].data(),rhi::levelRowBytes(alpha?rhi::PixelFormat::ETC2_RGBA8:rhi::PixelFormat::ETC2_RGB8,lv[i].width)}); }
    out.format=alpha?(srgb?rhi::PixelFormat::ETC2_RGBA8_sRGB:rhi::PixelFormat::ETC2_RGBA8):(srgb?rhi::PixelFormat::ETC2_RGB8_sRGB:rhi::PixelFormat::ETC2_RGB8); out.compressed=true; }
  else { for(size_t i=first;i<lv.size();i++) mips.push_back({lv[i].pixels.data(),lv[i].width*4}); out.format=srgb?rhi::PixelFormat::RGBA8Unorm_sRGB:rhi::PixelFormat::RGBA8Unorm; }
  out.w=top.width; out.hh=top.height; out.levels=(uint32_t)mips.size(); out.bytes=0; { uint32_t w=top.width,h=top.height; for(uint32_t l=0;l<out.levels;l++){ out.bytes+=rhi::levelBytes(out.format,w,h); w=std::max(1u,w/2); h=std::max(1u,h/2); } }
  rhi::TextureDesc td; td.width=out.w; td.height=out.hh; td.mipLevels=out.levels; td.format=out.format; td.mips=mips.data(); td.debugName=name;
  out.h=dev_.createTexture(td); return out.h.valid();
}
bool TextureManager::createGpuCompressed(const CompressedImage& ci,size_t first,const char* name,Gpu& out){
  if(first>=ci.levels.size()) return false; out=Gpu{}; uint32_t w=ci.width,h=ci.height; for(size_t i=0;i<first;i++){ w=std::max(1u,w/2); h=std::max(1u,h/2); }
  std::vector<rhi::TextureMipData> mips; uint32_t lw=w; for(size_t i=first;i<ci.levels.size();i++){ mips.push_back({ci.levels[i].data(),rhi::levelRowBytes(ci.format,lw)}); lw=std::max(1u,lw/2); }
  out.format=ci.format; out.w=w; out.hh=h; out.levels=(uint32_t)mips.size(); out.compressed=true; out.bytes=0; { uint32_t a=w,b=h; for(uint32_t l=0;l<out.levels;l++){ out.bytes+=rhi::levelBytes(ci.format,a,b); a=std::max(1u,a/2); b=std::max(1u,b/2); } }
  rhi::TextureDesc td; td.width=w; td.height=h; td.mipLevels=out.levels; td.format=ci.format; td.mips=mips.data(); td.debugName=name; out.h=dev_.createTexture(td); return out.h.valid();
}
TextureId TextureManager::registerEntry(const std::string& key,const Gpu& g,TextureUsage usage,bool persistent,uint32_t srcW,uint32_t srcH,size_t fullBytes){
  uint32_t idx; if(!free_.empty()){ idx=free_.back(); free_.pop_back(); } else { idx=(uint32_t)entries_.size(); entries_.emplace_back(); }
  Entry& e=entries_[idx]; e.gen++; e.used=true; e.handle=g.h; e.chain.reset(); e.cchain.reset(); e.chainBytes=0; e.chainStamp=0; e.reqFrame=~0ull; e.lastRequest=0; e.lowerSince=~0ull; e.reqDim=0; e.fullBytes=fullBytes;
  e.info=TextureInfo{}; e.info.key=key; e.info.width=g.w; e.info.height=g.hh; e.info.mipLevels=g.levels; e.info.usage=usage; e.info.gpuBytes=g.bytes; e.info.refCount=persistent?0:1; e.info.persistent=persistent;
  e.info.format=g.format; e.info.compressed=g.compressed; e.info.sourceWidth=srcW; e.info.sourceHeight=srcH; e.info.residentDim=std::max(g.w,g.hh);
  lookup_[cacheKey(key,usage)]=idx;
  stats_.textureCount++; stats_.gpuBytes+=g.bytes; stats_.uncompressedEquivalentBytes+=fullBytes; if(g.compressed) stats_.compressedTextures++; stats_.peakGpuBytes=std::max(stats_.peakGpuBytes,stats_.gpuBytes);
  return {idx,e.gen};
}
TextureId TextureManager::upload(const std::string& key,const Image& image,TextureUsage usage,bool persistent){
  auto lv=std::make_shared<std::vector<Image>>(); lv->push_back(image); { std::vector<Image> c=buildMipChain(image,mipFilterFor(usage)); for(Image& i:c) lv->push_back(std::move(i)); }
  const bool streamable=streaming_.enabled&&!persistent&&std::max(image.width,image.height)>std::max(1u,streaming_.initialDim);
  // Memory scaling: skip top levels larger than the device limit / the streaming start resolution.
  uint32_t cap=maxDim_?maxDim_:0xFFFFFFFFu; if(streamable) cap=std::min(cap,std::max(1u,streaming_.initialDim));
  size_t first=0; while(first+1<lv->size()&&((*lv)[first].width>cap||(*lv)[first].height>cap)) first++;
  const bool alpha=compression_.enabled&&hasAlpha(image);
  size_t full=0; { uint32_t w=image.width,h=image.height; for(size_t l=0;l<lv->size();l++){ full+=(size_t)w*h*4; w=std::max(1u,w/2); h=std::max(1u,h/2); } }
  Gpu g; size_t bytesGuess=0; { uint32_t w=(*lv)[first].width,h=(*lv)[first].height; for(size_t l=first;l<lv->size();l++){ bytesGuess+=(size_t)w*h*4; w=std::max(1u,w/2); h=std::max(1u,h/2); } }
  if(!persistent) enforceBudget(compression_.enabled?bytesGuess/4:bytesGuess);
  if(!createGpu(*lv,first,usage,alpha,key.c_str(),g)){ stats_.loadFailures++; return {}; }
  TextureId id=registerEntry(key,g,usage,persistent,image.width,image.height,full);
  if(streamable&&id.valid()){ Entry& e=entries_[id.index]; e.info.streamable=true; e.chain=lv; e.chainBytes=full; e.chainStamp=++streamClock_; cpuBytes_+=e.chainBytes; sstats_.streamedTextures++; evictCpuChains(id.index); }
  return id;
}
TextureId TextureManager::createCompressed(const std::string& key,const CompressedImage& ci,TextureUsage usage,std::string* err){
  if(TextureId hit=find(key,usage); hit.valid()){ stats_.cacheHits++; addRef(hit); return hit; }
  if(!ci.valid()){ if(err) *err="empty compressed image"; stats_.loadFailures++; return {}; }
  CompressedImage c=ci; c.format=withSRGB(c.format,isSRGB(usage));
  if(!formatSupported(dev_.caps(),c.format)){ if(err) *err="device does not support this compressed format"; stats_.loadFailures++; return {}; }
  const bool streamable=streaming_.enabled&&std::max(c.width,c.height)>std::max(1u,streaming_.initialDim)&&c.levels.size()>1;
  uint32_t cap=maxDim_?maxDim_:0xFFFFFFFFu; if(streamable) cap=std::min(cap,std::max(1u,streaming_.initialDim));
  size_t first=0; { uint32_t w=c.width,h=c.height; while(first+1<c.levels.size()&&(w>cap||h>cap)){ first++; w=std::max(1u,w/2); h=std::max(1u,h/2); } }
  size_t full=0; { uint32_t w=c.width,h=c.height; for(size_t l=0;l<c.levels.size();l++){ full+=(size_t)w*h*4; w=std::max(1u,w/2); h=std::max(1u,h/2); } }
  Gpu g; if(!createGpuCompressed(c,first,key.c_str(),g)){ if(err) *err="GPU texture creation failed"; stats_.loadFailures++; return {}; }
  stats_.cacheMisses++; TextureId id=registerEntry(key,g,usage,false,c.width,c.height,full);
  if(streamable&&id.valid()){ Entry& e=entries_[id.index]; e.info.streamable=true; e.cchain=std::make_shared<CompressedImage>(std::move(c)); size_t b=0; for(auto& l:e.cchain->levels) b+=l.size(); e.chainBytes=b; e.chainStamp=++streamClock_; cpuBytes_+=b; sstats_.streamedTextures++; evictCpuChains(id.index); }
  return id;
}
TextureId TextureManager::loadCompressedFile(const std::string& path,TextureUsage usage,std::string* err){
  if(TextureId hit=find(path,usage); hit.valid()){ stats_.cacheHits++; addRef(hit); return hit; }
  Image tmp; std::vector<uint8_t> bytes;
  { FILE* f=std::fopen(path.c_str(),"rb"); if(!f){ if(err) *err="cannot open "+path; stats_.loadFailures++; return {}; } std::fseek(f,0,SEEK_END); long n=std::ftell(f); std::fseek(f,0,SEEK_SET); if(n<=0||n>(256l<<20)){ std::fclose(f); if(err) *err="bad file size"; stats_.loadFailures++; return {}; }
    bytes.resize((size_t)n); if(std::fread(bytes.data(),1,bytes.size(),f)!=bytes.size()){ std::fclose(f); if(err) *err="read error"; stats_.loadFailures++; return {}; } std::fclose(f); }
  CompressedImage ci; std::string perr; const bool srgb=isSRGB(usage);
  const bool ok= (parseKTX1(bytes.data(),bytes.size(),ci,&perr,srgb)||parseASTC(bytes.data(),bytes.size(),ci,&perr,srgb));
  if(!ok){ if(err) *err=perr; stats_.loadFailures++; return {}; }
  ci.format=withSRGB(ci.format,srgb);
  if(formatSupported(dev_.caps(),ci.format)) return createCompressed(path,ci,usage,err);
  // ---- fallback for devices without the format ----
  stats_.compressFallbacks++; Image img;
  if(ci.format==rhi::PixelFormat::ETC2_RGB8||ci.format==rhi::PixelFormat::ETC2_RGB8_sRGB||ci.format==rhi::PixelFormat::ETC2_RGBA8||ci.format==rhi::PixelFormat::ETC2_RGBA8_sRGB){
    const bool alpha=ci.format==rhi::PixelFormat::ETC2_RGBA8||ci.format==rhi::PixelFormat::ETC2_RGBA8_sRGB;
    if(decodeETC2(ci.levels[0].data(),ci.levels[0].size(),ci.width,ci.height,alpha,img.pixels)==0){ img.width=ci.width; img.height=ci.height; stats_.cacheMisses++; return upload(path,img,usage,false); }
  }
  size_t dot=path.find_last_of('.'); const std::string stem=dot==std::string::npos?path:path.substr(0,dot);
  for(const char* ext:{".png",".jpg",".jpeg"}){ std::string e2; if(loadImageFile(stem+ext,img,&e2)){ stats_.cacheMisses++; return upload(path,img,usage,false); } }
  if(err) *err="compressed format unsupported on this device and no decodable/sibling image fallback for "+path; stats_.loadFailures++; return {};
}

// ---------------------------------------------------------------- streaming
void TextureManager::requestResolution(TextureId id,uint32_t px,uint64_t frame){
  Entry* e=entry(id); if(!e||!e->info.streamable) return; if(e->reqFrame!=frame){ e->reqFrame=frame; e->reqDim=px; } else e->reqDim=std::max(e->reqDim,px); e->lastRequest=frame; }
bool TextureManager::ensureChain(uint32_t index){
  Entry& e=entries_[index]; if(e.chain||e.cchain) return true;
  // evicted from the CPU cache: re-read the file (only possible for textures loaded from disk)
  Image img; if(!loadImageFile(e.info.key,img,nullptr)) return false; auto lv=std::make_shared<std::vector<Image>>(); lv->push_back(img); { std::vector<Image> c=buildMipChain(img,mipFilterFor(e.info.usage)); for(Image& i:c) lv->push_back(std::move(i)); }
  e.chain=lv; size_t b=0; for(auto& l:*lv) b+=l.pixels.size(); e.chainBytes=b; cpuBytes_+=b; sstats_.reloads++; return true;
}
void TextureManager::evictCpuChains(uint32_t keep){
  while(cpuBytes_>streaming_.cpuCacheBytes){ uint32_t victim=0xFFFFFFFFu; uint64_t oldest=~0ull;
    for(uint32_t i=0;i<entries_.size();i++){ const Entry& e=entries_[i]; if(!e.used||i==keep||!(e.chain||e.cchain)) continue; if(e.cchain==nullptr&&e.info.key.empty()) continue; if(e.chainStamp<oldest){ oldest=e.chainStamp; victim=i; } }
    if(victim==0xFFFFFFFFu) break; Entry& v=entries_[victim];
    if(v.cchain){ /* compressed chains cannot be re-read cheaply: keep them, they are small */ v.chainStamp=~0ull-1; continue; }
    cpuBytes_-=std::min(cpuBytes_,v.chainBytes); v.chain.reset(); v.chainBytes=0; sstats_.cpuCacheEvictions++; }
  sstats_.cpuCacheBytes=cpuBytes_;
}
size_t TextureManager::trimCpuCache(){
  size_t freed=0; for(Entry& e:entries_) if(e.used&&e.chain){ freed+=e.chainBytes; cpuBytes_-=std::min(cpuBytes_,e.chainBytes); e.chain.reset(); e.chainBytes=0; sstats_.cpuCacheEvictions++; }
  sstats_.cpuCacheBytes=cpuBytes_; return freed; }
bool TextureManager::restream(uint32_t index,uint32_t dim){
  Entry& e=entries_[index]; if(!ensureChain(index)) return false; e.chainStamp=++streamClock_;
  Gpu g; bool ok=false;
  if(e.cchain){ size_t first=0; uint32_t w=e.cchain->width,h=e.cchain->height; while(first+1<e.cchain->levels.size()&&(std::max(w,h)>dim)){ first++; w=std::max(1u,w/2); h=std::max(1u,h/2); } ok=createGpuCompressed(*e.cchain,first,e.info.key.c_str(),g); }
  else { const auto& lv=*e.chain; size_t first=0; while(first+1<lv.size()&&std::max(lv[first].width,lv[first].height)>dim) first++; const bool alpha=compression_.enabled&&hasAlpha(lv[0]); ok=createGpu(lv,first,e.info.usage,alpha,e.info.key.c_str(),g); }
  if(!ok) return false;
  dev_.destroy(e.handle); if(e.info.compressed) stats_.compressedTextures--; if(g.compressed) stats_.compressedTextures++;
  stats_.gpuBytes=stats_.gpuBytes-e.info.gpuBytes+g.bytes; stats_.peakGpuBytes=std::max(stats_.peakGpuBytes,stats_.gpuBytes);
  e.handle=g.h; e.info.gpuBytes=g.bytes; e.info.width=g.w; e.info.height=g.hh; e.info.mipLevels=g.levels; e.info.format=g.format; e.info.compressed=g.compressed; e.info.residentDim=std::max(g.w,g.hh);
  sstats_.bytesUploaded+=g.bytes; sstats_.cpuCacheBytes=cpuBytes_; evictCpuChains(index); return true;
}
void TextureManager::updateStreaming(uint64_t frame,bool critical){
  sstats_.upgrades=0; sstats_.downgrades=0; sstats_.deferred=0; sstats_.bytesUploaded=0; if(!streaming_.enabled) return;
  struct Cand { uint32_t index; uint32_t target; bool up; float priority; };
  std::vector<Cand> cands; const uint32_t minDim=std::max(1u,streaming_.minDim);
  for(uint32_t i=0;i<entries_.size();i++){ Entry& e=entries_[i]; if(!e.used||!e.info.streamable) continue;
    const uint32_t srcMax=std::max(e.info.sourceWidth,e.info.sourceHeight); const uint32_t devMax=maxDim_?maxDim_:srcMax;
    const bool recent=frame<=e.lastRequest+1; uint32_t want=recent?nextPow2(std::max(e.reqDim,1u)):minDim; want=std::max(minDim,std::min(want,std::min(srcMax,devMax)));
    if(srcMax<=want) want=std::min(srcMax,devMax);
    const uint32_t res=e.info.residentDim;
    if(want>res){ e.lowerSince=~0ull; cands.push_back({i,want,true,(float)want/(float)std::max(1u,res)}); }
    else if((uint64_t)want*2<=res){ if(e.lowerSince==~0ull) e.lowerSince=frame; if(critical||frame-e.lowerSince>=streaming_.downgradeDelayFrames) cands.push_back({i,want,false,(float)res/(float)want}); }
    else e.lowerSince=~0ull; }
  std::sort(cands.begin(),cands.end(),[](const Cand& a,const Cand& b){ if(a.up!=b.up) return !a.up&&b.up; return a.priority>b.priority; });   // reclaim memory first, then raise the most under-resolved textures
  uint32_t done=0; size_t bytes=0;
  for(const Cand& c:cands){
    if(!critical&&done>=streaming_.maxUploadsPerFrame&&done>0) break; if(!critical&&bytes>=streaming_.maxBytesPerFrame&&done>0) break;
    Entry& e=entries_[c.index];
    if(c.up){ // would it fit? make room from unreferenced textures first; the budget is soft for referenced ones (same policy as upload())
      size_t newBytes=0; { uint32_t lw=e.info.sourceWidth,lh=e.info.sourceHeight; while(std::max(lw,lh)>c.target){ lw=std::max(1u,lw/2); lh=std::max(1u,lh/2); }
        for(;;){ newBytes+=rhi::levelBytes(e.info.format,lw,lh); if(lw==1&&lh==1) break; lw=std::max(1u,lw/2); lh=std::max(1u,lh/2); } }
      if(newBytes>e.info.gpuBytes&&stats_.gpuBytes+(newBytes-e.info.gpuBytes)>stats_.budgetBytes){ enforceBudget(newBytes-e.info.gpuBytes);
        if(stats_.gpuBytes+(newBytes-e.info.gpuBytes)>stats_.budgetBytes){ sstats_.deferred++; continue; } } }
    const size_t before=e.info.gpuBytes; if(!restream(c.index,c.target)) continue;
    done++; bytes+=entries_[c.index].info.gpuBytes; if(c.up) { sstats_.upgrades++; sstats_.totalUpgrades++; } else { sstats_.downgrades++; sstats_.totalDowngrades++; } (void)before; }
  // over budget after all: shrink the textures that are least recently used (down to minDim) until we fit
  if(stats_.gpuBytes>stats_.budgetBytes){
    std::vector<uint32_t> order; for(uint32_t i=0;i<entries_.size();i++) if(entries_[i].used&&entries_[i].info.streamable&&entries_[i].info.residentDim>minDim) order.push_back(i);
    std::sort(order.begin(),order.end(),[&](uint32_t a,uint32_t b){ return entries_[a].info.lastUsedFrame<entries_[b].info.lastUsedFrame; });
    for(uint32_t i:order){ if(stats_.gpuBytes<=stats_.budgetBytes) break; Entry& e=entries_[i]; if(frame<=e.lastRequest+1&&!critical) continue; if(restream(i,std::max(minDim,e.info.residentDim/2))){ sstats_.downgrades++; sstats_.totalDowngrades++; } } }
}
void TextureManager::destroyEntry(uint32_t i){
  Entry& e=entries_[i]; dev_.destroy(e.handle); lookup_.erase(cacheKey(e.info.key,e.info.usage));
  stats_.textureCount--; stats_.gpuBytes-=e.info.gpuBytes; stats_.uncompressedEquivalentBytes-=std::min(stats_.uncompressedEquivalentBytes,e.fullBytes); if(e.info.compressed) stats_.compressedTextures--;
  if(e.info.streamable&&sstats_.streamedTextures) sstats_.streamedTextures--; cpuBytes_-=std::min(cpuBytes_,e.chainBytes); e.chain.reset(); e.cchain.reset(); e.chainBytes=0; e.fullBytes=0;
  e.used=false; e.handle={}; e.info=TextureInfo{}; free_.push_back(i);
}
void TextureManager::enforceBudget(size_t incoming){
  while(stats_.gpuBytes+incoming>stats_.budgetBytes){
    uint32_t victim=0xFFFFFFFFu; uint64_t oldest=~0ull;
    for(uint32_t i=0;i<entries_.size();i++){ const Entry& e=entries_[i];
      if(e.used&&!e.info.persistent&&e.info.refCount==0&&e.info.lastUsedFrame<oldest){ oldest=e.info.lastUsedFrame; victim=i; } }
    if(victim==0xFFFFFFFFu) return;                              // everything is referenced: budget is soft, allow overshoot
    destroyEntry(victim); stats_.evictions++;
  }
}
void TextureManager::setBudget(size_t bytes){ stats_.budgetBytes=bytes; enforceBudget(0); }
void TextureManager::setMaxDimension(uint32_t px){ maxDim_=px; }
size_t TextureManager::collectGarbage(){
  size_t n=0; for(uint32_t i=0;i<entries_.size();i++){ const Entry& e=entries_[i];
    if(e.used&&!e.info.persistent&&e.info.refCount==0){ destroyEntry(i); n++; } }
  return n;
}
}
