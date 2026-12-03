#pragma once
// Render Hardware Interface. The engine renderer talks ONLY to this interface.
// Backends: Metal (platform/ios/App/MetalDevice.mm, shared by iOS and the macOS test runner). Tests use a recording mock.
#include <cstdint>
#include <cstddef>
namespace nx::rhi {
struct Handle { uint32_t id=0; bool valid()const{return id!=0;} bool operator==(const Handle& o)const{return id==o.id;} bool operator!=(const Handle& o)const{return id!=o.id;} };
struct BufferHandle:Handle{}; struct TextureHandle:Handle{}; struct PipelineHandle:Handle{}; struct SamplerHandle:Handle{}; struct ComputePipelineHandle:Handle{};
// Drawable: the presentation surface format (BGRA8 sRGB on Metal); Invalid: "no attachment".
enum class PixelFormat:uint8_t { Invalid, RGBA8Unorm, RGBA8Unorm_sRGB, BGRA8Unorm, RGBA16Float, RG16Float, R16Float, R8Unorm, Depth32Float, Drawable,
                           // Stage 10.2 block-compressed formats (sampled textures only; Metal: ETC2/EAC and ASTC LDR on Apple GPUs A8+, see DeviceCaps::etc2/astc)
                           ETC2_RGB8, ETC2_RGB8_sRGB, ETC2_RGBA8, ETC2_RGBA8_sRGB, ASTC_4x4, ASTC_4x4_sRGB, ASTC_6x6, ASTC_6x6_sRGB, ASTC_8x8, ASTC_8x8_sRGB };
inline uint32_t bytesPerPixel(PixelFormat f){
  switch(f){ case PixelFormat::RGBA16Float: return 8u; case PixelFormat::R16Float: case PixelFormat::RG16Float: return f==PixelFormat::R16Float?2u:4u;
    case PixelFormat::R8Unorm: return 1u; case PixelFormat::Invalid: return 0u; default: return 4u; } }
inline bool isDepthFormat(PixelFormat f){ return f==PixelFormat::Depth32Float; }
inline bool isCompressed(PixelFormat f){ return f>=PixelFormat::ETC2_RGB8; }
inline uint32_t blockDim(PixelFormat f){ switch(f){ case PixelFormat::ASTC_6x6: case PixelFormat::ASTC_6x6_sRGB: return 6u; case PixelFormat::ASTC_8x8: case PixelFormat::ASTC_8x8_sRGB: return 8u;
    case PixelFormat::ETC2_RGB8: case PixelFormat::ETC2_RGB8_sRGB: case PixelFormat::ETC2_RGBA8: case PixelFormat::ETC2_RGBA8_sRGB: case PixelFormat::ASTC_4x4: case PixelFormat::ASTC_4x4_sRGB: return 4u; default: return 1u; } }
inline uint32_t blockBytes(PixelFormat f){ switch(f){ case PixelFormat::ETC2_RGB8: case PixelFormat::ETC2_RGB8_sRGB: return 8u; case PixelFormat::ETC2_RGBA8: case PixelFormat::ETC2_RGBA8_sRGB: return 16u;
    default: return isCompressed(f)?16u:bytesPerPixel(f); } }
// Bytes of one tightly packed row (of blocks for compressed formats) and of a whole mip level.
inline uint32_t levelRowBytes(PixelFormat f,uint32_t w){ const uint32_t b=blockDim(f); return ((w+b-1)/b)*blockBytes(f); }
inline size_t levelBytes(PixelFormat f,uint32_t w,uint32_t h){ const uint32_t b=blockDim(f); return (size_t)levelRowBytes(f,w)*((h+b-1)/b); }
enum class BufferUsage:uint8_t { Vertex, Index, Uniform, Storage };
struct BufferDesc  { size_t size=0; BufferUsage usage=BufferUsage::Vertex; const void* initialData=nullptr; const char* debugName=nullptr; };
struct TextureMipData { const void* data=nullptr; uint32_t bytesPerRow=0; };   // tightly packed rows when bytesPerRow==0
enum class TextureType:uint8_t { Tex2D, Cube };
// Upload paths: (a) `mips` != nullptr -> one entry per level (mipLevels entries, CPU-generated chain);
//               (b) `initialData` = level 0 only, and generateMips=true lets the GPU build the rest.
// renderTarget: the texture can be a pass attachment (and is always sampleable). Cube render targets are written
// per face (AttachmentDesc::slice) and per mip (AttachmentDesc::level).
struct TextureDesc { uint32_t width=0,height=0,mipLevels=1; PixelFormat format=PixelFormat::RGBA8Unorm; bool renderTarget=false;
                     const void* initialData=nullptr; uint32_t bytesPerRow=0; const TextureMipData* mips=nullptr;
                     bool generateMips=false; TextureType type=TextureType::Tex2D; const char* debugName=nullptr; };
enum class Filter:uint8_t { Nearest, Linear };
enum class AddressMode:uint8_t { Repeat, ClampToEdge, MirrorRepeat };
enum class CompareFunction:uint8_t { Never, Less, LessEqual, Equal, Greater, Always };
struct SamplerDesc { Filter minFilter=Filter::Linear, magFilter=Filter::Linear, mipFilter=Filter::Linear;
                     AddressMode addressU=AddressMode::Repeat, addressV=AddressMode::Repeat; uint32_t maxAnisotropy=1;
                     CompareFunction compare=CompareFunction::Never; };   // != Never: depth comparison sampler (shadow PCF)
// PremultipliedAlpha: dst = src.rgb + dst.rgb*(1-src.a) (translucent PBR). Additive: dst += src (bloom / light accumulation).
enum class BlendMode:uint8_t { Opaque, PremultipliedAlpha, Additive };
// Mesh: one 56-byte vertex stream (slot 0). MeshSkinned (Stage 7): the same stream plus a skin stream in slot 8 (ushort4 joints + float4 weights,
// 24 bytes per vertex); the vertex function reads the bone palette from a storage buffer at vertex slot 9. None: fullscreen / procedural passes.
enum class VertexLayout:uint8_t { Mesh, None, MeshSkinned };
constexpr uint32_t kMaxColorAttachments=4;
struct PipelineDesc { const char* vertexFunction="vs_main"; const char* fragmentFunction="fs_opaque";   // fragment nullptr: depth-only
                      bool depthTest=true, depthWrite=true, cullBack=true; BlendMode blend=BlendMode::Opaque; const char* debugName=nullptr;
                      CompareFunction depthCompare=CompareFunction::Less; VertexLayout vertexLayout=VertexLayout::Mesh;
                      uint32_t colorCount=1; PixelFormat colorFormats[kMaxColorAttachments]={PixelFormat::Drawable,PixelFormat::Invalid,PixelFormat::Invalid,PixelFormat::Invalid};
                      PixelFormat depthFormat=PixelFormat::Depth32Float;
                      bool colorWrite[kMaxColorAttachments]={true,true,true,true}; };   // false: attachment kept untouched
enum class LoadAction:uint8_t { Clear, Load, DontCare };
enum class StoreAction:uint8_t { Store, DontCare };
struct AttachmentDesc { TextureHandle texture; uint32_t level=0, slice=0; LoadAction load=LoadAction::Clear; StoreAction store=StoreAction::Store;
                        float clearColor[4]={0,0,0,1}; float clearDepth=1.f; };
// toDrawable=true (default, Stage 2 behaviour): colour 0 is the drawable, depth is the view's depth buffer, cleared.
// toDrawable=false: `color[0..colorCount)` and optional `depth` attachments (all must share one size).
struct RenderPassDesc { float clearColor[4]={0.05f,0.06f,0.09f,1.f}; float clearDepth=1.f;
                        bool toDrawable=true; bool drawableDepth=true; bool loadDrawable=false;   // loadDrawable: keep the drawable contents (overlay passes) instead of clearing
                         uint32_t colorCount=0; AttachmentDesc color[kMaxColorAttachments]; AttachmentDesc depth;
                        bool frontFaceClockwise=false;   // cube-face captures render mirrored views (cube map convention)
                        const char* debugName=nullptr; };
struct DeviceCaps { uint32_t maxAnisotropy=1; uint32_t framesInFlight=1; uint32_t maxTextureSize=4096; bool sRGBTextures=true;
                    uint32_t maxColorAttachments=4; bool baseInstance=true; bool gpuSkinning=true;
                    bool compute=false;
                    bool etc2=false, astc=false; };   // Stage 10.2: block-compressed texture support (ETC2/EAC, ASTC LDR). false = upload the uncompressed fallback   // Stage 9.4: compute passes (GPU particles); false = the backend implements none of the compute calls below
struct Viewport { float x=0,y=0,width=0,height=0; };
class IRenderDevice {
public:
  virtual ~IRenderDevice()=default;
  virtual const char* backendName()const=0;           // e.g. "Metal"
  virtual DeviceCaps caps()const=0;
  virtual size_t allocatedBytes()const=0;             // GPU memory currently allocated by this device (0 if unknown)
  virtual BufferHandle  createBuffer(const BufferDesc&)=0;
  virtual TextureHandle createTexture(const TextureDesc&)=0;
  virtual SamplerHandle createSampler(const SamplerDesc&)=0;
  virtual void destroy(Handle)=0;
  virtual PipelineHandle createPipeline(const PipelineDesc&)=0;
  // Writes CPU-visible buffer memory. Caller must not overwrite a range the GPU may still read
  // (use one buffer per frame in flight; beginFrame() guarantees frame N-framesInFlight completed).
  virtual void updateBuffer(BufferHandle,size_t offset,const void* data,size_t size)=0;
  virtual void resize(uint32_t width,uint32_t height)=0;   // drawable size in pixels (rotation/resize)
  // Frame: beginFrame (CPU waits for a free in-flight slot) -> passes -> endFrame (present+commit).
  virtual void beginFrame()=0;
  virtual void beginRenderPass(const RenderPassDesc&)=0;
  virtual void setPipeline(PipelineHandle)=0;
  virtual void setViewport(const Viewport&)=0;        // pixels of the current pass' attachments (default: full target)
  virtual void setDepthBias(float constant,float slopeScale,float clamp)=0;
  virtual void setVertexBuffer(BufferHandle,uint32_t slot)=0;
  virtual void setVertexBufferOffset(BufferHandle,size_t offset,uint32_t slot)=0;
  virtual void setVertexBytes(const void* data,size_t size,uint32_t slot)=0;
  virtual void setFragmentBytes(const void* data,size_t size,uint32_t slot)=0;
  virtual void setFragmentBuffer(BufferHandle,size_t offset,uint32_t slot)=0;
  virtual void setFragmentTexture(TextureHandle,uint32_t slot)=0;
  virtual void setFragmentSampler(SamplerHandle,uint32_t slot)=0;
  virtual void drawIndexed(BufferHandle indexBuffer,uint32_t indexCount,bool index32=true,uint32_t instanceCount=1,uint32_t baseInstance=0)=0;
  virtual void draw(uint32_t vertexCount,uint32_t instanceCount=1)=0;   // non-indexed (fullscreen triangle: 3)
  virtual void endRenderPass()=0;
  // Outside a pass: rebuild mips 1..N of a render-target texture from mip 0 (all faces of a cube).
  virtual void generateMipmaps(TextureHandle)=0;
  virtual void copyTexture(TextureHandle /*src*/,TextureHandle /*dst*/){}   // Stage 9.5: whole level-0 copy between two render targets of identical size / format; outside a render pass (default: no-op)
  virtual void endFrame()=0;
  // ---- compute (Stage 9.4). Optional: the defaults do nothing and caps().compute stays false. Compute passes live between beginFrame and endFrame, OUTSIDE render passes. ----
  struct ComputePipelineDesc { const char* function="cs_main"; const char* debugName=nullptr; };
  virtual ComputePipelineHandle createComputePipeline(const ComputePipelineDesc&){ return ComputePipelineHandle{}; }
  virtual void beginComputePass(const char* /*debugName*/){}
  virtual void setComputePipeline(ComputePipelineHandle){}
  virtual void setComputeBuffer(BufferHandle,size_t /*offset*/,uint32_t /*slot*/){}                  // read-write storage buffer (offset multiple of 256)
  virtual void setComputeBytes(const void*,size_t /*size, <= 4096*/,uint32_t /*slot*/){}
  virtual void dispatchThreads(uint32_t /*x*/,uint32_t /*y*/,uint32_t /*z*/,uint32_t /*threadsPerGroup*/){}   // total thread counts (non-uniform groups: the tail is clipped by the device)
  virtual void endComputePass(){}
  virtual float lastGpuFrameMs()const=0;              // GPU time of the most recently completed frame (0 = unknown)
};
}
