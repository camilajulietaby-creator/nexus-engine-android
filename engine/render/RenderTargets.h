#pragma once
// Named, persistent render targets (scene colour, depth, SSAO, bloom chain, probes...). A target is re-created only
// when its size/format changes (resize, render-scale step, quality change); memory is tracked for the HUD/budget.
#include "../rhi/RHI.h"
#include <algorithm>
#include <string>
#include <unordered_map>
namespace nx {
struct RenderTargetDesc { uint32_t width=0,height=0,mipLevels=1; rhi::PixelFormat format=rhi::PixelFormat::RGBA16Float; rhi::TextureType type=rhi::TextureType::Tex2D;
  bool operator==(const RenderTargetDesc& o)const{ return width==o.width&&height==o.height&&mipLevels==o.mipLevels&&format==o.format&&type==o.type; } };
class RenderTargetPool {
public:
  explicit RenderTargetPool(rhi::IRenderDevice& d):dev_(d){}
  ~RenderTargetPool(){ for(auto& kv:targets_) dev_.destroy(kv.second.tex); }
  RenderTargetPool(const RenderTargetPool&)=delete; RenderTargetPool& operator=(const RenderTargetPool&)=delete;
  rhi::TextureHandle get(const std::string& name,const RenderTargetDesc& d){
    auto it=targets_.find(name);
    if(it!=targets_.end()){ if(it->second.desc==d) return it->second.tex; bytes_-=it->second.bytes; dev_.destroy(it->second.tex); targets_.erase(it); }
    rhi::TextureDesc td; td.width=std::max(1u,d.width); td.height=std::max(1u,d.height); td.mipLevels=std::max(1u,d.mipLevels); td.format=d.format;
    td.type=d.type; td.renderTarget=true; td.debugName=name.c_str();
    Entry e; e.desc=d; e.tex=dev_.createTexture(td); e.bytes=sizeOf(d); if(!e.tex.valid()) return {};
    bytes_+=e.bytes; creations_++; targets_[name]=e; return e.tex;
  }
  const RenderTargetDesc* desc(rhi::TextureHandle t)const{ for(auto& kv:targets_) if(kv.second.tex==t) return &kv.second.desc; return nullptr; }
  void release(const std::string& name){ auto it=targets_.find(name); if(it==targets_.end()) return; bytes_-=it->second.bytes; dev_.destroy(it->second.tex); targets_.erase(it); }
  size_t bytes()const{ return bytes_; } size_t count()const{ return targets_.size(); } uint64_t creations()const{ return creations_; }
  static size_t sizeOf(const RenderTargetDesc& d){
    size_t total=0; uint32_t w=d.width,h=d.height;
    for(uint32_t l=0;l<std::max(1u,d.mipLevels);l++){ total+=(size_t)w*h*rhi::bytesPerPixel(d.format); w=w>1?w/2:1; h=h>1?h/2:1; }
    return total*(d.type==rhi::TextureType::Cube?6:1);
  }
private:
  struct Entry { RenderTargetDesc desc; rhi::TextureHandle tex; size_t bytes=0; };
  rhi::IRenderDevice& dev_; std::unordered_map<std::string,Entry> targets_; size_t bytes_=0; uint64_t creations_=0;
};
}
