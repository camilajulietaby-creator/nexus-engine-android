#include "PostProcess.h"
#include <algorithm>
#include <cmath>
namespace nx {
void FullscreenEffect::execute(PostContext& ctx){
  rhi::TextureHandle out=ctx.pingPong();
  ctx.fullscreen(fn_.c_str(),out,{ctx.color(),ctx.depth()},params_.empty()?nullptr:params_.data(),params_.size());
  ctx.setColor(out);
}
namespace {
void texel(float t[4],uint32_t sw,uint32_t sh,uint32_t dw,uint32_t dh){ t[0]=1.f/sw; t[1]=1.f/sh; t[2]=1.f/dw; t[3]=1.f/dh; }
class SSREffect:public PostEffect {
public: SSREffect():PostEffect("SSR",100){}
  bool enabled(const RenderSettings& s)const override{ return active&&s.ssr.enabled; }
  void execute(PostContext& ctx)override{
    if(!ctx.gbuffer().valid()) return;
    const SSRSettings& s=ctx.settings().ssr; SSRParams p{}; p.maxDistance=s.maxDistance; p.thickness=s.thickness; p.maxRoughness=s.maxRoughness;
    p.intensity=s.intensity; p.steps=std::max(4u,std::min(64u,s.steps)); texel(p.texel,ctx.width(),ctx.height(),ctx.width(),ctx.height());
    rhi::TextureHandle out=ctx.pingPong(); ctx.fullscreen("fs_ssr",out,{ctx.color(),ctx.depth(),ctx.gbuffer()},&p,sizeof p); ctx.setColor(out); }
};
class VolumetricFogEffect:public PostEffect {
public: VolumetricFogEffect():PostEffect("VolumetricFog",150){}
  bool enabled(const RenderSettings& s)const override{ return active&&s.volFog.enabled&&s.volFog.density>0.f; }
  void execute(PostContext& ctx)override{
    const VolumetricFogSettings& s=ctx.settings().volFog; auto fin=[](float v,float d){ return std::isfinite(v)?v:d; }; VolFogParams p{};
    p.density=std::max(0.f,std::min(2.f,fin(s.density,0.f))); p.anisotropy=std::max(-.95f,std::min(.95f,fin(s.anisotropy,0.f))); p.maxDistance=std::max(1.f,std::min(2000.f,fin(s.maxDistance,100.f)));
    p.heightFalloff=std::max(0.f,std::min(4.f,fin(s.heightFalloff,0.f))); p.heightOffset=fin(s.heightOffset,0.f); p.intensity=std::max(0.f,std::min(16.f,fin(s.intensity,1.f)));
    p.noise=std::max(0.f,std::min(1.f,fin(s.noise,0.f))); p.noiseScale=std::max(.001f,std::min(4.f,fin(s.noiseScale,.15f))); p.tint[0]=s.tint.x; p.tint[1]=s.tint.y; p.tint[2]=s.tint.z; p.tint[3]=1.f;
    p.steps=std::max(4u,std::min(64u,s.steps)); texel(p.texel,ctx.width(),ctx.height(),ctx.width(),ctx.height());
    rhi::TextureHandle out=ctx.pingPong(); ctx.fullscreen("fs_volfog",out,{ctx.color(),ctx.depth()},&p,sizeof p); ctx.setColor(out); }
};
class DofEffect:public PostEffect {
public: DofEffect():PostEffect("DepthOfField",200){}
  bool enabled(const RenderSettings& s)const override{ return active&&s.dof.enabled; }
  void execute(PostContext& ctx)override{
    const DepthOfFieldSettings& s=ctx.settings().dof; DofParams p{}; p.focusDistance=s.focusDistance; p.focusRange=std::max(.01f,s.focusRange);
    p.maxBlurPixels=std::max(0.f,std::min(32.f,s.maxBlurPixels)); texel(p.texel,ctx.width(),ctx.height(),ctx.width(),ctx.height());
    rhi::TextureHandle out=ctx.pingPong(); ctx.fullscreen("fs_dof",out,{ctx.color(),ctx.depth()},&p,sizeof p); ctx.setColor(out); }
};
class MotionBlurEffect:public PostEffect {
public: MotionBlurEffect():PostEffect("MotionBlur",300){}
  bool enabled(const RenderSettings& s)const override{ return active&&s.motionBlur.enabled; }
  void execute(PostContext& ctx)override{
    const MotionBlurSettings& s=ctx.settings().motionBlur; MotionBlurParams p{}; p.strength=s.strength; p.samples=std::max(2u,std::min(32u,s.samples));
    texel(p.texel,ctx.width(),ctx.height(),ctx.width(),ctx.height());
    rhi::TextureHandle out=ctx.pingPong(); ctx.fullscreen("fs_motion_blur",out,{ctx.color(),ctx.depth()},&p,sizeof p); ctx.setColor(out); }
};
class BloomEffect:public PostEffect {
public: BloomEffect():PostEffect("Bloom",900){}
  bool enabled(const RenderSettings& s)const override{ return active&&s.bloom.enabled&&s.bloom.intensity>0; }
  void execute(PostContext& ctx)override{
    const BloomSettings& s=ctx.settings().bloom; uint32_t L=post::bloomLevels(ctx.width(),ctx.height(),s.levels); if(!L) return;
    std::vector<rhi::TextureHandle> down(L); std::vector<uint32_t> W(L),H(L);
    uint32_t w=ctx.width(),h=ctx.height();
    for(uint32_t i=0;i<L;i++){ w=std::max(1u,w/2); h=std::max(1u,h/2); W[i]=w; H[i]=h;
      down[i]=ctx.target("BloomDown"+std::to_string(i),w,h,rhi::PixelFormat::RGBA16Float); }
    BloomParams p{}; p.threshold=s.threshold; p.knee=std::max(1e-4f,s.knee); p.scatter=s.scatter; p.intensity=s.intensity;
    texel(p.texel,ctx.width(),ctx.height(),W[0],H[0]);
    ctx.fullscreen("fs_bloom_prefilter",down[0],{ctx.color()},&p,sizeof p);   // soft threshold + 13-tap downsample
    for(uint32_t i=1;i<L;i++){ texel(p.texel,W[i-1],H[i-1],W[i],H[i]); ctx.fullscreen("fs_bloom_down",down[i],{down[i-1]},&p,sizeof p); }
    rhi::TextureHandle cur=down[L-1];
    for(int i=(int)L-2;i>=0;i--){                                  // tent upsample, mixed with the level above
      rhi::TextureHandle up=ctx.target("BloomUp"+std::to_string(i),W[i],H[i],rhi::PixelFormat::RGBA16Float);
      texel(p.texel,W[i+1],H[i+1],W[i],H[i]); ctx.fullscreen("fs_bloom_up",up,{cur,down[i]},&p,sizeof p); cur=up; }
    ctx.setBloom(cur);
  }
};
}
PostProcessStack::PostProcessStack(){
  add(std::make_unique<SSREffect>()); add(std::make_unique<VolumetricFogEffect>()); add(std::make_unique<DofEffect>()); add(std::make_unique<MotionBlurEffect>()); add(std::make_unique<BloomEffect>());
}
PostEffect* PostProcessStack::add(std::unique_ptr<PostEffect> e){
  if(!e||find(e->name())) return nullptr;
  PostEffect* raw=e.get(); effects_.push_back(std::move(e));
  std::stable_sort(effects_.begin(),effects_.end(),[](const std::unique_ptr<PostEffect>& a,const std::unique_ptr<PostEffect>& b){ return a->order()<b->order(); });
  return raw;
}
bool PostProcessStack::remove(const std::string& n){
  for(size_t i=0;i<effects_.size();i++) if(effects_[i]->name()==n){ effects_.erase(effects_.begin()+i); return true; }
  return false;
}
PostEffect* PostProcessStack::find(const std::string& n)const{ for(auto& e:effects_) if(e->name()==n) return e.get(); return nullptr; }
void PostProcessStack::run(PostStage stage,PostContext& ctx,std::vector<std::string>* executed){
  for(auto& e:effects_) if(e->stage()==stage&&e->enabled(ctx.settings())){ e->execute(ctx); if(executed) executed->push_back(e->name()); }
}
namespace post {
void ssaoKernel(uint32_t count,float out[16][4]){
  count=std::max(1u,std::min(16u,count));
  for(uint32_t i=0;i<16;i++){
    if(i>=count){ out[i][0]=out[i][1]=out[i][2]=out[i][3]=0; continue; }
    // golden-angle spiral on the hemisphere, radius scaled towards the centre (more occlusion detail close by)
    float t=(i+.5f)/count, phi=i*2.39996323f, cosT=std::sqrt(1.f-t*.95f), sinT=std::sqrt(1.f-cosT*cosT);
    float scale=.1f+.9f*t*t;
    out[i][0]=std::cos(phi)*sinT*scale; out[i][1]=std::sin(phi)*sinT*scale; out[i][2]=cosT*scale; out[i][3]=0;
  }
}
Vec3 whiteBalance(float temperature,float tint){
  // Small-signal approximation of a Bradford adaptation: warm = more red / less blue, tint = magenta/green.
  float t=std::max(-1.f,std::min(1.f,temperature))*.2f, g=std::max(-1.f,std::min(1.f,tint))*.2f;
  Vec3 w{1.f+t,1.f-g,1.f-t}; float lum=.2126f*w.x+.7152f*w.y+.0722f*w.z; return w*(1.f/lum);   // luminance preserving
}
uint32_t bloomLevels(uint32_t w,uint32_t h,uint32_t req){
  uint32_t n=0; while(n<req&&n<8){ w/=2; h/=2; if(w<8||h<8) break; n++; } return n;
}
}
}
