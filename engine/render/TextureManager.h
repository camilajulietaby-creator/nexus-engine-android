#pragma once
// Texture Manager: decodes PNG/JPEG (and platform formats), builds colour-space-correct mip chains,
// uploads through the RHI, de-duplicates by (path, usage), reference-counts and evicts unreferenced
// textures LRU-first when the GPU memory budget is exceeded.
#include "../rhi/RHI.h"
#include "../assets/Image.h"
#include "../assets/TextureCodec.h"
#include <memory>
#include <string>
#include <vector>
#include <unordered_map>
namespace nx {
// Usage decides colour space and mip filtering: BaseColor/Emissive are sRGB; Normal maps are renormalised per mip;
// Metallic/Roughness/AO/ORM/Data are linear. Scalar maps are read from the R channel (ORM: R=AO G=Roughness B=Metallic).
enum class TextureUsage:uint8_t { BaseColor, Normal, Metallic, Roughness, AmbientOcclusion, Emissive, PackedORM, Data, Count };
const char* toString(TextureUsage);

struct TextureId { uint32_t index=0xFFFFFFFFu, gen=0; bool valid()const{ return index!=0xFFFFFFFFu; }
  bool operator==(const TextureId& o)const{ return index==o.index&&gen==o.gen; } bool operator!=(const TextureId& o)const{ return !(*this==o); } };

struct TextureInfo { std::string key; uint32_t width=0,height=0,mipLevels=0; TextureUsage usage=TextureUsage::Data;
                     size_t gpuBytes=0; uint32_t refCount=0; uint64_t lastUsedFrame=0; bool persistent=false;
                     rhi::PixelFormat format=rhi::PixelFormat::Invalid; bool streamable=false, compressed=false;   // Stage 10.2
                     uint32_t sourceWidth=0, sourceHeight=0, residentDim=0; };                                         // source size and the largest dimension currently resident on the GPU
struct TextureStats { uint32_t textureCount=0; size_t gpuBytes=0, budgetBytes=0, peakGpuBytes=0;
                      uint64_t cacheHits=0, cacheMisses=0, evictions=0, loadFailures=0;
                      size_t uncompressedEquivalentBytes=0;     // Stage 10.2: what the resident textures would cost as RGBA8 with full mip chains (compression + streaming savings = this - gpuBytes)
                      uint32_t compressedTextures=0, compressFallbacks=0; };
// Stage 10.2 runtime compression (ETC2; ASTC/KTX files are loaded pre-compressed regardless of this setting). Off by default: the encoder costs CPU time at load.
// Normal maps and textures with alpha are left uncompressed unless asked (ETC2 RGB is poor for tangent-space normals; EAC alpha is UNVERIFIED on device).
struct TextureCompression { bool enabled=false; bool fast=true, compressNormals=false, compressAlpha=false; uint32_t minDimension=64; };
// Stage 10.2 streaming: textures start at `initialDim` (low mips first) and are raised toward what the renderer asks for (requestResolution) a few per frame; unused ones
// are lowered after `downgradeDelayFrames`. Source mip chains are kept on the CPU (limited by cpuCacheBytes; evicted chains are re-read from the file).
struct StreamingSettings { bool enabled=false; uint32_t initialDim=64, minDim=32; uint32_t maxUploadsPerFrame=2; size_t maxBytesPerFrame=4u<<20; uint32_t downgradeDelayFrames=180; size_t cpuCacheBytes=96u<<20; };
struct StreamingStats { uint32_t streamedTextures=0, upgrades=0, downgrades=0, deferred=0; size_t bytesUploaded=0, cpuCacheBytes=0; uint64_t totalUpgrades=0, totalDowngrades=0, cpuCacheEvictions=0, reloads=0; };

class TextureManager {
public:
  explicit TextureManager(rhi::IRenderDevice& dev,size_t budgetBytes=256u<<20);
  ~TextureManager();
  TextureManager(const TextureManager&)=delete; TextureManager& operator=(const TextureManager&)=delete;

  // All creators return a texture with +1 reference (pair with release()). Same key+usage -> same texture (cache hit).
  TextureId load(const std::string& path,TextureUsage usage,std::string* err=nullptr);
  TextureId loadFromMemory(const std::string& key,const uint8_t* data,size_t size,TextureUsage usage,std::string* err=nullptr);
  TextureId create(const std::string& key,const Image& image,TextureUsage usage);
  TextureId createSolid(const std::string& key,uint8_t r,uint8_t g,uint8_t b,uint8_t a,TextureUsage usage);
  TextureId createChecker(const std::string& key,uint32_t size,uint32_t cell,uint32_t colorA,uint32_t colorB,TextureUsage usage);

  void addRef(TextureId id);
  void release(TextureId id);              // at 0 refs the texture stays cached (evictable) until GC/budget pressure
  bool alive(TextureId id)const;
  TextureId find(const std::string& key,TextureUsage usage)const;
  rhi::TextureHandle gpu(TextureId id)const;
  const TextureInfo* info(TextureId id)const;
  void touch(TextureId id,uint64_t frame);  // LRU bookkeeping (renderer calls this when binding)

  TextureId defaultTexture(TextureUsage usage)const;   // persistent 1x1 fallbacks: white / flat normal (0.5,0.5,1)
  rhi::SamplerHandle defaultSampler()const{ return sampler_; }   // trilinear + max supported anisotropy (<=16), repeat
  uint32_t anisotropy()const{ return anisotropy_; }

  // ---- Stage 10.2 ----
  TextureId loadCompressedFile(const std::string& path,TextureUsage usage,std::string* err=nullptr);   // .ktx (ETC2/EAC/ASTC) and .astc; falls back to a decoded / sibling image when the device lacks the format
  TextureId createCompressed(const std::string& key,const CompressedImage& img,TextureUsage usage,std::string* err=nullptr);
  void setCompression(const TextureCompression& c){ compression_=c; }
  const TextureCompression& compression()const{ return compression_; }
  void setStreaming(const StreamingSettings& s){ streaming_=s; }
  const StreamingSettings& streaming()const{ return streaming_; }
  void requestResolution(TextureId id,uint32_t pixels,uint64_t frame);   // the renderer calls this for every texture of a visible material (max over the frame wins)
  void updateStreaming(uint64_t frame,bool critical=false);               // applies pending upgrades/downgrades within the per-frame budgets; critical = memory pressure: lower everything unused now
  const StreamingStats& streamingStats()const{ return sstats_; }
  size_t trimCpuCache();                                                  // drops every cached source chain (memory warning)
  void setBudget(size_t bytes);             // evicts LRU unreferenced textures until under budget
  void setMaxDimension(uint32_t px);        // larger images drop their top mip levels at upload (memory scaling)
  size_t collectGarbage();                  // destroys every unreferenced, non-persistent texture; returns count
  const TextureStats& stats()const{ return stats_; }

  static bool isSRGB(TextureUsage u){ return u==TextureUsage::BaseColor||u==TextureUsage::Emissive; }
  static MipFilter mipFilterFor(TextureUsage u){ return isSRGB(u)?MipFilter::SRGB:(u==TextureUsage::Normal?MipFilter::NormalMap:MipFilter::Linear); }
  static size_t mipChainBytes(uint32_t w,uint32_t h,uint32_t levels);
private:
  struct Entry { TextureInfo info; rhi::TextureHandle handle; uint32_t gen=0; bool used=false;
                 std::shared_ptr<std::vector<Image>> chain; std::shared_ptr<CompressedImage> cchain; size_t chainBytes=0; uint64_t chainStamp=0;     // CPU source for streaming
                 uint64_t reqFrame=~0ull, lastRequest=0, lowerSince=~0ull; uint32_t reqDim=0; size_t fullBytes=0; };
  static std::string cacheKey(const std::string& key,TextureUsage u){ return key+"#"+toString(u); }
  Entry* entry(TextureId id); const Entry* entry(TextureId id)const;
  TextureId upload(const std::string& key,const Image& image,TextureUsage usage,bool persistent);
  struct Gpu { rhi::TextureHandle h; rhi::PixelFormat format=rhi::PixelFormat::Invalid; uint32_t w=0,hh=0,levels=0; size_t bytes=0; bool compressed=false; };
  bool createGpu(const std::vector<Image>& lv,size_t first,TextureUsage usage,bool alpha,const char* name,Gpu& out);
  bool createGpuCompressed(const CompressedImage& ci,size_t first,const char* name,Gpu& out);
  TextureId registerEntry(const std::string& key,const Gpu& g,TextureUsage usage,bool persistent,uint32_t srcW,uint32_t srcH,size_t fullBytes);
  bool restream(uint32_t index,uint32_t dim);
  bool ensureChain(uint32_t index);
  void evictCpuChains(uint32_t keep);
  void destroyEntry(uint32_t index);
  void enforceBudget(size_t incoming);
  rhi::IRenderDevice& dev_; std::vector<Entry> entries_; std::vector<uint32_t> free_;
  std::unordered_map<std::string,uint32_t> lookup_; TextureStats stats_;
  TextureId defaults_[(int)TextureUsage::Count]; rhi::SamplerHandle sampler_; uint32_t anisotropy_=1, maxDim_=0;
  TextureCompression compression_; StreamingSettings streaming_; StreamingStats sstats_; size_t cpuBytes_=0; uint64_t streamClock_=0;
};
}
