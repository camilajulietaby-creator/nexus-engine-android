#pragma once
// Modular post-processing (Stage 3.2). Effects run in `order` on the HDR scene colour (ping-pong targets), then the
// renderer tone-maps to LDR, runs LDR-stage effects, and anti-aliases into the drawable.
// Built-in effects: SSR (100), Depth of Field (200), Motion Blur (300), Bloom (900, produces ctx.bloom()).
// Custom effects: subclass PostEffect, or use FullscreenEffect with a fragment function in your own .metal file
// (it receives the input colour in texture(0), scene depth in texture(1), params in buffer(0), FrameUniforms in buffer(1)).
#include "RenderSettings.h"
#include "../rhi/RHI.h"
#include <initializer_list>
#include <memory>
#include <string>
#include <vector>
namespace nx {
enum class PostStage:uint8_t { HDR, LDR };
class PostContext {
public:
  virtual ~PostContext()=default;
  virtual const RenderSettings& settings()const=0;
  virtual uint32_t width()const=0;                      // render resolution of the scene targets
  virtual uint32_t height()const=0;
  virtual rhi::TextureHandle color()const=0;            // current input colour (HDR or LDR depending on stage)
  virtual void setColor(rhi::TextureHandle)=0;          // publish the effect's output as the new current colour
  virtual rhi::TextureHandle depth()const=0;            // scene depth (Depth32Float, sampleable)
  virtual rhi::TextureHandle gbuffer()const=0;          // RGBA8: octahedral normal (rg), roughness (b), reflectivity (a); invalid if SSR is off
  virtual rhi::TextureHandle bloom()const=0;
  virtual void setBloom(rhi::TextureHandle)=0;
  // Full-resolution ping-pong target (never the current colour) for effects that rewrite the colour.
  virtual rhi::TextureHandle pingPong()=0;
  // Persistent pooled target for this effect (re-created on size/format change).
  virtual rhi::TextureHandle target(const std::string& name,uint32_t w,uint32_t h,rhi::PixelFormat f)=0;
  // Fullscreen triangle into `out` (whole target). Inputs bound to fragment textures 0..n-1, params to buffer(0).
  virtual void fullscreen(const char* fragmentFunction,rhi::TextureHandle out,std::initializer_list<rhi::TextureHandle> inputs,
                          const void* params,size_t paramBytes,rhi::BlendMode blend=rhi::BlendMode::Opaque)=0;
};
class PostEffect {
public:
  explicit PostEffect(std::string name,int order,PostStage stage=PostStage::HDR):name_(std::move(name)),order_(order),stage_(stage){}
  virtual ~PostEffect()=default;
  virtual bool enabled(const RenderSettings&)const{ return active; }
  virtual void execute(PostContext& ctx)=0;
  const std::string& name()const{ return name_; } int order()const{ return order_; } PostStage stage()const{ return stage_; }
  bool active=true;                                     // user toggle (built-ins also follow RenderSettings)
private:
  std::string name_; int order_; PostStage stage_;
};
// Generic single-pass effect: output = fragmentFunction(color, depth, params) into a ping-pong target.
class FullscreenEffect:public PostEffect {
public:
  FullscreenEffect(std::string name,int order,PostStage stage,std::string fragmentFunction,std::vector<uint8_t> params={})
    :PostEffect(std::move(name),order,stage),fn_(std::move(fragmentFunction)),params_(std::move(params)){}
  void setParams(std::vector<uint8_t> p){ params_=std::move(p); }
  void execute(PostContext& ctx)override;
private:
  std::string fn_; std::vector<uint8_t> params_;
};

// Parameter blocks (mirrored in PostFX.metal).
struct BloomParams { float threshold, knee, scatter, intensity; float texel[4]; };              // texel: 1/src w,h, 1/dst w,h
struct DofParams   { float focusDistance, focusRange, maxBlurPixels, pad; float texel[4]; };
struct MotionBlurParams { float strength; uint32_t samples; float pad[2]; float texel[4]; };
struct SSRParams   { float maxDistance, thickness, maxRoughness, intensity; uint32_t steps, pad[3]; float texel[4]; };
struct SSAOParams  { float radius, intensity, power, bias; uint32_t samples, pad[3]; float texel[4]; float kernel[16][4]; };
struct ToneMapParams { float exposure, brightness, contrast, saturation; float gamma, vignette, bloomIntensity; uint32_t toneMapper;
                       float whiteBalance[4]; float colorFilter[4]; float texel[4]; uint32_t outputLinear, writeLuma, pad[2]; };
struct VolFogParams { float density, anisotropy, maxDistance, heightFalloff; float heightOffset, intensity, noise, noiseScale; float tint[4]; uint32_t steps, pad[3]; float texel[4]; };
struct FXAAParams  { float texel[4]; float subpix, edgeThreshold, edgeThresholdMin, pad; };
static_assert(sizeof(BloomParams)==32&&sizeof(DofParams)==32&&sizeof(MotionBlurParams)==32&&sizeof(SSRParams)==48,"PostFX.metal layout");
static_assert(sizeof(VolFogParams)==80,"PostFX.metal layout");
static_assert(sizeof(SSAOParams)==48+256&&sizeof(ToneMapParams)==96&&sizeof(FXAAParams)==32,"PostFX.metal layout");

class PostProcessStack {
public:
  PostProcessStack();                                   // registers the built-in effects
  PostEffect* add(std::unique_ptr<PostEffect> e);       // takes ownership; keeps the list sorted by order
  bool remove(const std::string& name);
  PostEffect* find(const std::string& name)const;
  void run(PostStage stage,PostContext& ctx,std::vector<std::string>* executed=nullptr);
  const std::vector<std::unique_ptr<PostEffect>>& effects()const{ return effects_; }
private:
  std::vector<std::unique_ptr<PostEffect>> effects_;
};
namespace post {
// Hemisphere kernel for SSAO (deterministic, more samples near the centre), z >= 0 in tangent space.
void ssaoKernel(uint32_t count,float out[16][4]);
// White-balance scale (LMS-space von Kries adaptation approximated in linear RGB) for temperature/tint in [-1,1].
Vec3 whiteBalance(float temperature,float tint);
uint32_t bloomLevels(uint32_t width,uint32_t height,uint32_t requested);   // limited so the smallest level is >= 8 px
}
}
