#include "Renderer.h"
#include "../core/Profiler.h"
#include "BRDF.h"
#include "../core/JobSystem.h"
#include <algorithm>
#include <atomic>
#include <cstring>
namespace nx {
namespace {
constexpr uint32_t kMaxFrameLights=255, kMaxShadowViews=64;
constexpr size_t kOffLights=0, kOffShadows=kMaxFrameLights*sizeof(LightGPU)+((256-(kMaxFrameLights*sizeof(LightGPU))%256)%256);
constexpr size_t kOffProbes=kOffShadows+kMaxShadowViews*sizeof(ShadowViewGPU), kFrameBufferBytes=kOffProbes+kMaxProbes*sizeof(ProbeGPU);
static_assert(kOffShadows%256==0&&kOffProbes%256==0,"buffer offsets must stay 256-byte aligned for Metal");
constexpr rhi::PixelFormat kHDR=rhi::PixelFormat::RGBA16Float, kDepth=rhi::PixelFormat::Depth32Float, kLDR=rhi::PixelFormat::RGBA8Unorm;
struct PrefilterParams { uint32_t face; float roughness, sourceResolution; uint32_t samples; };
uint32_t mipCount(uint32_t s){ uint32_t n=1; while(s>1){ s>>=1; n++; } return n; }
void copyM(float* dst,const Mat4& m){ std::memcpy(dst,m.m,64); }
void set4(float* d,float a,float b,float c,float e){ d[0]=a; d[1]=b; d[2]=c; d[3]=e; }
float boxDistance(const AABB& b,Vec3 p){ Vec3 q=vmax(b.min-p,vmax(Vec3{0,0,0},p-b.max)); return length(q); }
}

struct Renderer::FrameState {
  RenderSettings s; bool prepass=false, ssao=false, mrt=false, shadows=false; uint32_t rw=1, rh=1; float aspect=1;
  Mat4 view, proj, vp, invVp, invProj; Camera cam;
  std::vector<LightGPU> lightGpu; uint32_t dirCount=0; std::vector<uint32_t> localGpu;   // gpu indices of local lights
  std::vector<ShadowView> shadowViews; std::vector<ShadowViewGPU> shadowGpu; std::vector<float> shadowBias;
  LightLists lightLists; std::vector<uint8_t> probeOf;
  std::vector<ProbeGPU> probeGpu; std::vector<uint32_t> probeIndex;                    // gpu probe -> probes_ index
  rhi::TextureHandle planarTex, refrTex; bool hasWater=false;                          // Stage 9.5 water: mirrored-scene colour, opaque-scene copy
  rhi::BufferHandle instBuf, frameBuf, matBuf, boneBuf;
  rhi::TextureHandle atlas, sceneColor, sceneDepth, gbuffer, aoTex, bloom, color;
  AABB sceneBounds{}; bool anyBounds=false;
  std::vector<Batch> opaque, translucent; std::vector<std::vector<Batch>> shadowBatches;
  FrameUniforms fu{}; uint32_t atlasSize=16;
};

// ------------------------------------------------------------------------------------------------ setup
Renderer::Renderer(rhi::IRenderDevice& dev,size_t budget):dev_(dev),textures_(dev,budget),materials_(dev,textures_),targets_(dev){
  // Split-sum DFG LUT (x = N.V, y = roughness; R = A, G = B), baked once on the CPU (~0.3M BRDF samples).
  Image lut; lut.width=lut.height=kDFGLutSize; lut.pixels.resize(kDFGLutSize*kDFGLutSize*4);
  for(uint32_t y=0;y<kDFGLutSize;y++)for(uint32_t x=0;x<kDFGLutSize;x++){
    pbr::DFG g=pbr::integrateDFG((x+.5f)/kDFGLutSize,(y+.5f)/kDFGLutSize,256); uint8_t* p=&lut.pixels[(y*kDFGLutSize+x)*4];
    p[0]=(uint8_t)std::lround(std::min(1.f,g.A)*255.f); p[1]=(uint8_t)std::lround(std::min(1.f,g.B)*255.f); p[2]=0; p[3]=255; }
  dfgLut_=textures_.create("__dfg_lut",lut,TextureUsage::Data);
  rhi::SamplerDesc sd; sd.addressU=sd.addressV=rhi::AddressMode::ClampToEdge; clampSampler_=dev_.createSampler(sd);
  rhi::SamplerDesc sh; sh.addressU=sh.addressV=rhi::AddressMode::ClampToEdge; sh.mipFilter=rhi::Filter::Nearest; sh.compare=rhi::CompareFunction::LessEqual;
  shadowSampler_=dev_.createSampler(sh);
  LightDesc sun; sun.type=LightType::Directional; sun.castShadows=true; sun.color={1,.96f,.9f}; sun.intensity=3.2f; sun_=addLight(sun);
  skyProbe_.name="SkyProbe";
}
Renderer::~Renderer(){
  for(auto& kv:meshPipelines_) dev_.destroy(kv.second);
  for(auto& kv:fsPipelines_) dev_.destroy(kv.second);
  for(auto b:instanceBuffers_) dev_.destroy(b);
  for(auto b:frameBuffers_) dev_.destroy(b);
  for(auto b:debugBuffers_) dev_.destroy(b);
  for(auto b:boneBuffers_) dev_.destroy(b);
  for(DynMesh& d:dyns_) if(d.used) for(auto b:d.ring) dev_.destroy(b);
  if(debugPipe_.valid()) dev_.destroy(debugPipe_);
  textures_.release(dfgLut_); if(skyMap_.valid()) textures_.release(skyMap_);
  dev_.destroy(clampSampler_); dev_.destroy(shadowSampler_);
}
GpuMesh Renderer::uploadMesh(const MeshData& m){
  GpuMesh g; rhi::BufferDesc vd; vd.size=m.vertices.size()*sizeof(Vertex); vd.usage=rhi::BufferUsage::Vertex; vd.initialData=m.vertices.data();
  rhi::BufferDesc id; id.size=m.indices.size()*sizeof(uint32_t); id.usage=rhi::BufferUsage::Index; id.initialData=m.indices.data();
  g.vb=dev_.createBuffer(vd); g.ib=dev_.createBuffer(id); g.indexCount=(uint32_t)m.indices.size(); g.bounds=m.bounds; g.bytes=vd.size+id.size;
  if(!m.skin.empty()&&m.skin.size()==m.vertices.size()){                       // Stage 7: second vertex stream with the glTF joint indices / weights
    std::vector<SkinGPU> sg(m.skin.size()); for(size_t i=0;i<sg.size();i++){ for(int k=0;k<4;k++){ sg[i].joints[k]=m.skin[i].joints[k]; sg[i].weights[k]=m.skin[i].weights[k]; } }
    g.bytes+=sg.size()*sizeof(SkinGPU); rhi::BufferDesc sd; sd.size=sg.size()*sizeof(SkinGPU); sd.usage=rhi::BufferUsage::Vertex; sd.initialData=sg.data(); sd.debugName="SkinVertices"; g.skinVb=dev_.createBuffer(sd); }
  memory_.reserve(MemCategory::Meshes,g.bytes); return g;
}
TextureId Renderer::createCheckerTexture(uint32_t size,uint32_t cell){
  return textures_.createChecker("__checker_"+std::to_string(size)+"_"+std::to_string(cell),size,cell,0xFFE0E0E0u,0xFF707070u,TextureUsage::BaseColor);
}
void Renderer::releaseMesh(GpuMesh& m){ memory_.release(MemCategory::Meshes,m.bytes); dev_.destroy(m.vb); dev_.destroy(m.ib); if(m.skinVb.valid()) dev_.destroy(m.skinVb); m=GpuMesh{}; }
size_t Renderer::removeDeadDrawables(const Scene& scene){
  size_t before=drawables_.size();
  drawables_.erase(std::remove_if(drawables_.begin(),drawables_.end(),[&](const Drawable& d){ return !scene.alive(d.entity); }),drawables_.end());
  return before-drawables_.size();
}

size_t Renderer::removeDrawablesFor(Entity e){
  size_t before=drawables_.size();
  drawables_.erase(std::remove_if(drawables_.begin(),drawables_.end(),[&](const Drawable& d){ return d.entity.index==e.index&&d.entity.gen==e.gen; }),drawables_.end());
  return before-drawables_.size();
}

// ------------------------------------------------------------------------------------------------ lights / probes API
LightHandle Renderer::addLight(const LightDesc& l){
  uint32_t i=0; while(i<lights_.size()&&lights_[i].used) i++;
  if(i==lights_.size()) lights_.emplace_back();
  LightSlot& s=lights_[i]; s.gen++; s.used=true; s.desc=l; return {i,s.gen};
}
bool Renderer::removeLight(LightHandle h){ if(!light(h)||h==sun_) return false; lights_[h.index].used=false; return true; }
LightDesc* Renderer::light(LightHandle h){ if(!h.valid()||h.index>=lights_.size()) return nullptr; LightSlot& s=lights_[h.index]; return (s.used&&s.gen==h.gen)?&s.desc:nullptr; }
size_t Renderer::lightCount()const{ size_t n=0; for(auto& l:lights_) n+=l.used; return n; }
ProbeHandle Renderer::addReflectionProbe(const ReflectionProbeDesc& d){
  uint32_t i=0; while(i<probes_.size()&&probes_[i].used) i++;
  if(i==probes_.size()) probes_.emplace_back();
  Probe& p=probes_[i]; uint32_t g=p.gen+1; p=Probe{}; p.gen=g; p.used=true; p.desc=d; p.pending=true; p.name="Probe"+std::to_string(i);
  return {i,g};
}
bool Renderer::removeReflectionProbe(ProbeHandle h){
  if(!h.valid()||h.index>=probes_.size()||!probes_[h.index].used||probes_[h.index].gen!=h.gen) return false;
  Probe& p=probes_[h.index]; targets_.release(p.name+"Capture"); targets_.release(p.name+"Filtered"); p.used=false; p.ready=false; return true;
}
void Renderer::requestProbeCapture(ProbeHandle h){
  for(uint32_t i=0;i<probes_.size();i++){ Probe& p=probes_[i];
    if(p.used&&(!h.valid()||(h.index==i&&h.gen==p.gen))){ p.pending=true; p.facesDone=0; } }
}
bool Renderer::probeReady(ProbeHandle h)const{ return h.valid()&&h.index<probes_.size()&&probes_[h.index].used&&probes_[h.index].gen==h.gen&&probes_[h.index].ready; }
void Renderer::setSkyTexture(TextureId t){
  if(skyMap_.valid()) textures_.release(skyMap_);
  skyMap_=textures_.alive(t)?t:TextureId{}; if(skyMap_.valid()) textures_.addRef(skyMap_);
  skyProbeKey_=-1.f;                                     // sky changed -> recapture the sky probe
}

// ------------------------------------------------------------------------------------------------ pipelines
rhi::PipelineHandle Renderer::meshPipeline(PassKind k,BlendMode b,bool twoSided,bool mrt,bool prepass,bool skinned,bool fade){
  if((k==PassKind::Shadow||k==PassKind::Prepass)&&b==BlendMode::Translucent) return {};
  uint64_t key=(uint64_t)k|((uint64_t)b<<4)|((uint64_t)twoSided<<8)|((uint64_t)mrt<<9)|((uint64_t)prepass<<10)|((uint64_t)skinned<<11)|((uint64_t)fade<<12);
  auto it=meshPipelines_.find(key); if(it!=meshPipelines_.end()) return it->second;
  rhi::PipelineDesc pd; pd.cullBack=!twoSided; pd.depthFormat=kDepth;
  switch(k){
    case PassKind::Shadow: pd.vertexFunction=skinned?"vs_shadow_skinned":"vs_shadow"; pd.fragmentFunction=b==BlendMode::Masked?"fs_shadow_masked":nullptr; pd.colorCount=0;
      pd.colorFormats[0]=rhi::PixelFormat::Invalid; pd.debugName="shadow"; break;
    case PassKind::Prepass: pd.vertexFunction=skinned?"vs_depth_skinned":"vs_depth"; pd.fragmentFunction=b==BlendMode::Masked?"fs_depth_masked":nullptr; pd.colorCount=0;
      pd.colorFormats[0]=rhi::PixelFormat::Invalid; pd.debugName="prepass"; break;
    case PassKind::Main: case PassKind::Capture: {
      bool gb=mrt&&k==PassKind::Main, pre=prepass&&k==PassKind::Main;
      pd.vertexFunction=skinned?"vs_main_skinned":"vs_main";
      pd.fragmentFunction= b==BlendMode::Opaque?(gb?"fs_opaque_gb":"fs_opaque"):(b==BlendMode::Masked?(gb?"fs_masked_gb":"fs_masked"):"fs_translucent");
      pd.colorCount=gb?2:1; pd.colorFormats[0]=kHDR; pd.colorFormats[1]=gb?kLDR:rhi::PixelFormat::Invalid;
      if(b==BlendMode::Translucent){ pd.blend=rhi::BlendMode::PremultipliedAlpha; pd.depthWrite=false; pd.colorWrite[1]=false; }
      else if(pre){ pd.depthCompare=rhi::CompareFunction::LessEqual; pd.depthWrite=fade; }   // depth already laid down by the prepass; cross-fading LOD instances skip the prepass (dithered) and write their own depth
      pd.debugName=pd.fragmentFunction; break; }
  }
  if(skinned) pd.vertexLayout=rhi::VertexLayout::MeshSkinned;
  rhi::PipelineHandle h=dev_.createPipeline(pd); if(h.valid()) pipelinesCreated_++;
  meshPipelines_[key]=h; return h;
}
rhi::PipelineHandle Renderer::fullscreenPipeline(const char* fs,const rhi::PixelFormat* formats,uint32_t count,rhi::BlendMode blend,bool depth,bool mrtSkyMask){
  std::string key=std::string(fs)+"|"+std::to_string((int)blend)+"|"+std::to_string(depth)+"|"+std::to_string(mrtSkyMask);
  for(uint32_t i=0;i<count;i++) key+="|"+std::to_string((int)formats[i]);
  auto it=fsPipelines_.find(key); if(it!=fsPipelines_.end()) return it->second;
  rhi::PipelineDesc pd; pd.vertexFunction=depth?"vs_sky":"vs_fullscreen"; pd.fragmentFunction=fs; pd.vertexLayout=rhi::VertexLayout::None;
  pd.cullBack=false; pd.blend=blend; pd.colorCount=count; for(uint32_t i=0;i<rhi::kMaxColorAttachments;i++) pd.colorFormats[i]=i<count?formats[i]:rhi::PixelFormat::Invalid;
  if(depth){ pd.depthTest=true; pd.depthWrite=false; pd.depthCompare=rhi::CompareFunction::LessEqual; pd.depthFormat=kDepth; }
  else { pd.depthTest=false; pd.depthWrite=false; pd.depthFormat=rhi::PixelFormat::Invalid; }
  if(mrtSkyMask) pd.colorWrite[1]=false;
  pd.debugName=fs;
  rhi::PipelineHandle h=dev_.createPipeline(pd); if(h.valid()) pipelinesCreated_++;
  fsPipelines_[key]=h; return h;
}
rhi::TextureHandle Renderer::rt(const std::string& name,uint32_t w,uint32_t h,rhi::PixelFormat f,uint32_t mips,rhi::TextureType t){
  RenderTargetDesc d; d.width=std::max(1u,w); d.height=std::max(1u,h); d.format=f; d.mipLevels=mips; d.type=t; return targets_.get(name,d);
}
void Renderer::beginPass(rhi::RenderPassDesc& d){ dev_.beginRenderPass(d); passLog_.push_back(d.debugName?d.debugName:"pass"); stats_.passes++; curPipe_={}; }
void Renderer::fullscreenPass(const char* name,const char* fs,rhi::TextureHandle out,uint32_t level,uint32_t slice,
                              std::initializer_list<rhi::TextureHandle> inputs,const void* params,size_t bytes,rhi::BlendMode blend){
  const RenderTargetDesc* od=targets_.desc(out); if(!od) return;
  rhi::RenderPassDesc pd; pd.toDrawable=false; pd.colorCount=1; pd.color[0].texture=out; pd.color[0].level=level; pd.color[0].slice=slice;
  pd.color[0].load=blend==rhi::BlendMode::Opaque?rhi::LoadAction::DontCare:rhi::LoadAction::Load; pd.debugName=name;
  rhi::PixelFormat f=od->format; rhi::PipelineHandle p=fullscreenPipeline(fs,&f,1,blend,false);
  beginPass(pd);
  if(p.valid()){
    dev_.setPipeline(p); stats_.pipelineSwitches++;
    if(params) dev_.setFragmentBytes(params,bytes,0);
    dev_.setFragmentBytes(&curFrame_,sizeof(FrameUniforms),kBufFrame);
    uint32_t slot=0; for(rhi::TextureHandle t:inputs){ if(t.valid()) dev_.setFragmentTexture(t,slot); slot++; }
    dev_.setFragmentSampler(clampSampler_,0); dev_.setFragmentSampler(clampSampler_,1);
    dev_.draw(3); stats_.drawCalls++;
  } else stats_.skipped++;
  dev_.endRenderPass();
}

// ------------------------------------------------------------------------------------------------ per-frame data
void Renderer::ensureFrameBuffers(size_t count){
  uint32_t frames=std::max(1u,dev_.caps().framesInFlight);
  if(frameBuffers_.empty()){ std::vector<uint8_t> z(kFrameBufferBytes,0);
    for(uint32_t i=0;i<frames;i++){ rhi::BufferDesc bd; bd.size=z.size(); bd.usage=rhi::BufferUsage::Storage; bd.initialData=z.data(); bd.debugName="FrameData";
      frameBuffers_.push_back(dev_.createBuffer(bd)); } }
  if(count>instanceCapacity_||instanceBuffers_.empty()){
    size_t cap=std::max<size_t>(1024,instanceCapacity_); while(cap<count) cap*=2;
    for(auto b:instanceBuffers_) dev_.destroy(b);                // in-flight frames keep their own reference (Metal retains)
    instanceBuffers_.clear(); std::vector<uint8_t> z(cap*sizeof(InstanceGPU),0);
    for(uint32_t i=0;i<frames;i++){ rhi::BufferDesc bd; bd.size=z.size(); bd.usage=rhi::BufferUsage::Storage; bd.initialData=z.data(); bd.debugName="Instances";
      instanceBuffers_.push_back(dev_.createBuffer(bd)); }
    instanceCapacity_=cap;
  }
}
// ------------------------------------------------------------------------------------------------ skinning (Stage 7)
uint32_t Renderer::createSkin(uint32_t joints,bool cpu){
  if(!cpu&&(!dev_.caps().gpuSkinning||joints==0||joints>kMaxSkinJoints)) return kNoSkin;
  uint32_t id; if(!freeSkins_.empty()){ id=freeSkins_.back(); freeSkins_.pop_back(); } else { id=(uint32_t)skins_.size(); skins_.emplace_back(); }
  SkinSlot& k=skins_[id]; k=SkinSlot{}; k.used=true; k.cpu=cpu; k.joints=cpu?0u:joints; if(!cpu){ k.palette.assign((size_t)joints*16,0.f); for(uint32_t j=0;j<joints;j++) for(int d=0;d<4;d++) k.palette[(size_t)j*16+(size_t)d*5]=1.f; }
  return id; }
void Renderer::destroySkin(uint32_t slot){ if(slot>=skins_.size()||!skins_[slot].used) return; skins_[slot]=SkinSlot{}; freeSkins_.push_back(slot); }
bool Renderer::setSkinPalette(uint32_t slot,const Mat4* m,uint32_t count){
  if(slot>=skins_.size()||!skins_[slot].used||skins_[slot].cpu||count!=skins_[slot].joints||!m) return false; std::memcpy(skins_[slot].palette.data(),m,(size_t)count*64); return true; }
void Renderer::setSkinBounds(uint32_t slot,const AABB& b){ if(slot>=skins_.size()||!skins_[slot].used) return; skins_[slot].bounds=b; skins_[slot].hasBounds=true; }
uint32_t Renderer::createDynamicMesh(size_t count){
  if(count==0) return kNoSkin; uint32_t id; if(!freeDyns_.empty()){ id=freeDyns_.back(); freeDyns_.pop_back(); } else { id=(uint32_t)dyns_.size(); dyns_.emplace_back(); }
  DynMesh& d=dyns_[id]; d=DynMesh{}; d.used=true; d.count=count; std::vector<uint8_t> z(count*sizeof(Vertex),0);
  for(uint32_t i=0;i<std::max(1u,dev_.caps().framesInFlight);i++){ rhi::BufferDesc bd; bd.size=z.size(); bd.usage=rhi::BufferUsage::Vertex; bd.initialData=z.data(); bd.debugName="DynamicMesh"; d.ring.push_back(dev_.createBuffer(bd)); }
  return id; }
bool Renderer::updateDynamicMesh(uint32_t id,const Vertex* v,size_t count){
  if(id>=dyns_.size()||!dyns_[id].used||count!=dyns_[id].count||!v) return false; DynMesh& d=dyns_[id]; d.pending.assign(v,v+count); d.dirty=true; return true; }   // uploaded by render() after dev_.beginFrame() (ring-buffer writes are only legal inside a frame)
void Renderer::destroyDynamicMesh(uint32_t id){ if(id>=dyns_.size()||!dyns_[id].used) return; for(auto b:dyns_[id].ring) dev_.destroy(b); dyns_[id]=DynMesh{}; freeDyns_.push_back(id); }
void Renderer::ensureBoneBuffers(size_t count){
  uint32_t frames=std::max(1u,dev_.caps().framesInFlight);
  if(count>boneCapacity_||boneBuffers_.empty()){
    size_t cap=std::max<size_t>(256,boneCapacity_); while(cap<count) cap*=2; for(auto b:boneBuffers_) dev_.destroy(b); boneBuffers_.clear(); std::vector<uint8_t> z(cap*64,0);
    for(uint32_t i=0;i<frames;i++){ rhi::BufferDesc bd; bd.size=z.size(); bd.usage=rhi::BufferUsage::Storage; bd.initialData=z.data(); bd.debugName="BonePalettes"; boneBuffers_.push_back(dev_.createBuffer(bd)); }
    boneCapacity_=cap; } }
uint32_t Renderer::boneBase(uint32_t slot){
  SkinSlot& k=skins_[slot]; if(k.stamp==frame_+1) return k.base; if(boneFrozen_) return 0xFFFFFFFFu;
  k.stamp=frame_+1; k.base=(uint32_t)(boneScratch_.size()/16); boneScratch_.insert(boneScratch_.end(),k.palette.begin(),k.palette.end()); stats_.skinPalettes++; stats_.skinBytes+=(uint32_t)(k.palette.size()*4); return k.base; }
uint32_t Renderer::writeInstance(FrameState& fs,const Scene& scene,uint32_t di,uint32_t lightCount,const uint8_t* lights,uint32_t probe){
  (void)fs; const Drawable& d=drawables_[di]; const Mat4& W=scene.get(d.entity).world;
  InstanceGPU g{}; copyM(g.model,W); const float det3=W.det3(); Mat4 nm=W.normalMatrix(det3); copyM(g.normalMat,nm);   // Stage 10: cofactor normal matrix (was a full 4x4 inverse + transpose per instance)
  float sign=det3<0?-1.f:1.f;
  g.meta[0]=materials_.gpuIndex(materials_.alive(d.material)?d.material:materials_.defaultMaterial()); std::memcpy(&g.meta[1],&sign,4);
  lightCount=std::min(lightCount,kMaxLightsPerInstance); g.meta[2]=lightCount|(probe<<8);
  if(gpuSkinned(d)){ uint32_t base=boneBase(d.skin); if(base!=0xFFFFFFFFu) g.meta[3]=kInstanceSkinned|(base<<8); }
  else if(d.wind>0.f&&std::isfinite(d.wind)) g.meta[3]=kInstanceWind|((uint32_t)std::min(255.f,std::floor(d.wind*64.f+.5f))<<16);   // skinned meshes use the upper bits for the bone base: no wind on them
  if(d.fadeMode&&!suppressFade_&&!gpuSkinned(d)){ const float t=std::min(1.f,std::max(0.f,d.lodFade)); g.meta[3]|=kInstanceFade|(d.fadeMode==2?kInstanceFadeInv:0u)|((uint32_t)std::lround(t*255.f)<<24); }
  uint8_t bytes[16]; std::memset(bytes,255,16); for(uint32_t i=0;i<lightCount;i++) bytes[i]=lights[i]; std::memcpy(g.lights,bytes,16);
  instances_.push_back(g); return (uint32_t)instances_.size()-1;
}
void Renderer::buildBatches(FrameState& fs,const Scene& scene,const std::vector<DrawItem>& items,std::vector<Batch>& out,bool instancing,
                            const LightLists* lightLists,const std::vector<uint8_t>* probeOf,bool depthOnly){
  out.clear();
  for(const DrawItem& it:items){
    uint32_t di=it.drawable; const Drawable& d=drawables_[di];
    uint32_t probe=probeOf?(*probeOf)[di]:255u;
    uint32_t inst=writeInstance(fs,scene,di,lightLists?lightLists->count(di):0u,lightLists&&lightLists->count(di)?lightLists->data(di):nullptr,probe);
    if(instancing&&!out.empty()){
      Batch& b=out.back(); const Drawable& p=drawables_[b.drawable];
      // depth-only passes: opaque casters only need the same mesh and cull mode; masked ones also the same material
      bool sameMaterial=p.material==d.material;
      if(depthOnly&&!sameMaterial){ MaterialHandle pm=materials_.alive(p.material)?p.material:materials_.defaultMaterial(), dm=materials_.alive(d.material)?d.material:materials_.defaultMaterial();
        sameMaterial=materials_.blendMode(pm)==BlendMode::Opaque&&materials_.blendMode(dm)==BlendMode::Opaque&&materials_.twoSided(pm)==materials_.twoSided(dm); }
      if(p.mesh.vb==d.mesh.vb&&p.mesh.ib==d.mesh.ib&&p.mesh.indexCount==d.mesh.indexCount&&sameMaterial&&gpuSkinned(p)==gpuSkinned(d)&&(p.fadeMode!=0)==(d.fadeMode!=0)
         &&(probeOf?(*probeOf)[b.drawable]==probe:true)&&b.firstInstance+b.count==inst){ b.count++; continue; }
    }
    out.push_back({di,inst,1});
  }
}
void Renderer::bindSceneGlobals(const FrameState& fs,const void* frame,size_t bytes){
  dev_.setVertexBytes(frame,bytes,kBufFrame); dev_.setFragmentBytes(frame,bytes,kBufFrame);
  dev_.setVertexBufferOffset(fs.instBuf,0,kBufInstances); dev_.setFragmentBuffer(fs.instBuf,0,kBufInstances);
  if(fs.boneBuf.valid()) dev_.setVertexBufferOffset(fs.boneBuf,0,kBufBones);
  dev_.setFragmentBuffer(fs.matBuf,0,kBufMaterials);
  dev_.setFragmentBuffer(fs.frameBuf,kOffProbes,kBufProbes); dev_.setFragmentBuffer(fs.frameBuf,kOffLights,kBufLights);
  dev_.setFragmentBuffer(fs.frameBuf,kOffShadows,kBufShadowViews);
  dev_.setFragmentTexture(textures_.gpu(dfgLut_),kTexDFG); dev_.setFragmentTexture(fs.atlas,kTexShadowAtlas);
  dev_.setFragmentTexture(skyProbe_.filtered,kTexSkyProbe); dev_.setFragmentTexture(skyProbe_.filtered,kTexLocalProbe);
  dev_.setFragmentTexture(fs.aoTex.valid()?fs.aoTex:textures_.gpu(textures_.defaultTexture(TextureUsage::Data)),kTexSSAO);
  dev_.setFragmentTexture(textures_.gpu(skyMap_.valid()?skyMap_:textures_.defaultTexture(TextureUsage::BaseColor)),kTexSkyMap);
  dev_.setFragmentSampler(textures_.defaultSampler(),kSampMaterial); dev_.setFragmentSampler(clampSampler_,kSampClamp);
  dev_.setFragmentSampler(shadowSampler_,kSampShadow);
  { const rhi::TextureHandle dflt=textures_.gpu(textures_.defaultTexture(TextureUsage::Data));
    dev_.setFragmentTexture(fs.planarTex.valid()?fs.planarTex:dflt,kTexPlanar); dev_.setFragmentTexture(fs.refrTex.valid()?fs.refrTex:dflt,kTexRefract); }
  stats_.textureBinds+=8;
}
void Renderer::drawBatches(const FrameState& fs,const std::vector<Batch>& batches,PassKind kind,bool mrt,bool prepass,const Scene& scene){
  (void)scene; uint32_t curMat=0xFFFFFFFFu; rhi::BufferHandle curVB, curSkinVB; rhi::TextureHandle bound[kTextureSlotCount]; uint32_t curProbe=0xFFFFFFFFu;
  const bool fullMaterial= kind==PassKind::Main||kind==PassKind::Capture;
  for(const Batch& b:batches){
    const Drawable& d=drawables_[b.drawable]; MaterialHandle m=materials_.alive(d.material)?d.material:materials_.defaultMaterial();
    BlendMode bm=materials_.blendMode(m);
    const bool sk=gpuSkinned(d); const bool fd=d.fadeMode!=0&&!suppressFade_;
    if(fd&&kind==PassKind::Prepass) continue;                      // dithered instances are not part of the depth prepass
    rhi::PipelineHandle p=meshPipeline(kind,bm,materials_.twoSided(m),mrt,prepass,sk,fd&&kind==PassKind::Main);
    if(!p.valid()){ stats_.skipped+=b.count; continue; }
    if(p!=curPipe_){ dev_.setPipeline(p); curPipe_=p; stats_.pipelineSwitches++; }
    uint32_t mi=materials_.gpuIndex(m);
    if(mi!=curMat&&(fullMaterial||bm==BlendMode::Masked)){
      curMat=mi; stats_.materialSwitches++;
      uint32_t slots=fullMaterial?kTextureSlotCount:1u;               // depth-only passes need base colour alpha only
      for(uint32_t s=0;s<slots;s++){ TextureId t=materials_.texture(m,(TextureSlot)s); rhi::TextureHandle h=textures_.gpu(t); textures_.touch(t,frame_);
        if(h!=bound[s]){ dev_.setFragmentTexture(h,s); bound[s]=h; stats_.textureBinds++; } }
    }
    if(kind==PassKind::Main){ uint32_t probe=fs.probeOf[b.drawable];
      if(probe!=curProbe){ curProbe=probe;
        rhi::TextureHandle t= probe<fs.probeIndex.size()?probes_[fs.probeIndex[probe]].filtered:skyProbe_.filtered;
        dev_.setFragmentTexture(t,kTexLocalProbe); stats_.textureBinds++; } }
    if(d.mesh.vb!=curVB){ dev_.setVertexBuffer(d.mesh.vb,kBufVertices); curVB=d.mesh.vb; stats_.vertexBufferBinds++; }
    if(sk&&d.mesh.skinVb!=curSkinVB){ dev_.setVertexBuffer(d.mesh.skinVb,kBufSkinVerts); curSkinVB=d.mesh.skinVb; stats_.vertexBufferBinds++; }
    dev_.drawIndexed(d.mesh.ib,d.mesh.indexCount,true,b.count,b.firstInstance); stats_.drawCalls++;
    if(b.count>1) stats_.instancedDraws++;
    if(kind==PassKind::Main) stats_.triangles+=(d.mesh.indexCount/3u)*b.count;
    if(kind==PassKind::Main){ stats_.drawn+=b.count; if(sk) stats_.skinnedDrawn+=b.count; }
    if(kind==PassKind::Shadow) stats_.shadowDrawCalls++;
  }
}
void Renderer::fillFrameUniforms(FrameUniforms& fu,const Mat4& view,const Mat4& proj,Vec3 eye,float nearZ,float farZ,uint32_t w,uint32_t h,
                                 const FrameState& fs,bool forCapture){
  const RenderSettings& s=fs.s; fu=FrameUniforms{};
  Mat4 vp=proj*view; copyM(fu.viewProj,vp); copyM(fu.view,view); copyM(fu.proj,proj); copyM(fu.invViewProj,vp.inverse()); copyM(fu.invProj,proj.inverse());
  copyM(fu.prevViewProj,forCapture||!havePrev_?vp:prevViewProj_);
  set4(fu.cameraPos,eye.x,eye.y,eye.z,nearZ); set4(fu.cameraParams,farZ,time_,(float)w,(float)h);
  Vec3 sc=sky_.sunColor*s.sky.sunIntensity;
  set4(fu.sunDir,sky_.sunDirection.x,sky_.sunDirection.y,sky_.sunDirection.z,s.sky.sunDiskSize); set4(fu.sunColor,sc.x,sc.y,sc.z,s.sky.skyIntensity);
  set4(fu.skyZenith,sky_.zenith.x,sky_.zenith.y,sky_.zenith.z,s.sky.ambientIntensity);
  { const float a=s.wind.directionDeg*kPi/180.f; set4(fu.windParams,std::cos(a),std::sin(a),std::max(0.f,std::min(8.f,std::isfinite(s.wind.strength)?s.wind.strength:0.f)),s.wind.speed); }
  set4(fu.cloudParams,s.sky.cloudCoverage,s.sky.cloudDarkness,s.sky.cloudTime,s.sky.starIntensity); { Vec3 md=normalize(s.sky.moonDirection); set4(fu.moonDir,md.x,md.y,md.z,s.sky.moonIntensity); }
  set4(fu.skyHorizon,sky_.horizon.x,sky_.horizon.y,sky_.horizon.z,skyMap_.valid()?1.f:0.f);
  set4(fu.groundColor,sky_.ground.x,sky_.ground.y,sky_.ground.z,skyProbe_.ready?(float)skyProbe_.mips:0.f);
  Vec3 fogC=s.fog.tintFromSky?(sky_.horizon*.85f+s.fog.color*.15f):s.fog.color;
  set4(fu.fogColor,fogC.x,fogC.y,fogC.z,s.fog.enabled?s.fog.density:0.f);
  set4(fu.fogParams,s.fog.heightFalloff,s.fog.heightOffset,s.fog.startDistance,s.fog.maxOpacity);
  fu.counts[0]=fs.dirCount; fu.counts[1]=(uint32_t)fs.lightGpu.size(); fu.counts[2]=fs.shadows?(uint32_t)s.shadows.filter+1u:0u; fu.counts[3]=(uint32_t)frame_;
  for(size_t i=0;i<4;i++) fu.cascadeSplits[i]=1e9f;
  uint32_t ci=0; for(const ShadowView& v:fs.shadowViews) if(v.face<0&&v.splitFar>0&&ci<4) fu.cascadeSplits[ci++]=v.splitFar;
  set4(fu.shadowParams,1.f/(float)fs.atlasSize,s.shadows.filterRadiusTexels,s.shadows.cascadeBlend,s.shadows.maxDistance);
  { const WaterRenderSettings& W=s.water; set4(fu.waterParams,(fs.planarTex.valid()&&!forCapture)?1.f:0.f,(fs.refrTex.valid()&&!forCapture)?1.f:0.f,std::max(0.f,std::min(4.f,std::isfinite(W.reflectionStrength)?W.reflectionStrength:1.f)),std::max(0.f,std::min(.5f,std::isfinite(W.refractionStrength)?W.refractionStrength:.03f))); }
  set4(fu.aoParams,(fs.ssao&&!forCapture)?1.f:0.f,1.f,s.probes.intensity,0.f);
  set4(fu.renderParams,1.f/(float)w,1.f/(float)h,1.f,0.f);
}

// ------------------------------------------------------------------------------------------------ probes
void Renderer::prefilterProbe(Probe& p){
  PrefilterParams pp{};
  for(uint32_t m=0;m<p.mips;m++) for(uint32_t f=0;f<6;f++){
    pp.face=f; pp.roughness=p.mips>1?(float)m/(float)(p.mips-1):0.f; pp.sourceResolution=(float)p.res; pp.samples=m==0?1u:64u;
    fullscreenPass("ProbePrefilter","fs_prefilter",p.filtered,m,f,{p.capture},&pp,sizeof pp);
  }
}
void Renderer::captureProbes(FrameState& fs,const Scene& scene){
  const RenderSettings& s=fs.s; if(!s.probes.enabled) return;
  uint32_t budget=std::max(1u,s.probes.facesPerFrame);
  // ---- sky probe: re-captured when the sun moved by more than ~0.5 degree or sky parameters changed ----
  float key=s.sky.skyIntensity*7.f+s.sky.sunIntensity*13.f+s.sky.sunDiskSize*3.f+(skyMap_.valid()?1.f:0.f);
  if(dot(skyProbeSun_,sky_.sunDirection)<.99996f||key!=skyProbeKey_){ skyProbe_.pending=true; skyProbe_.facesDone=0; skyProbeSun_=sky_.sunDirection; skyProbeKey_=key; }
  Probe& sp=skyProbe_; sp.res=std::max(8u,s.probes.skyResolution); sp.mips=std::min(6u,mipCount(sp.res)-2);
  sp.capture=rt("SkyProbeCapture",sp.res,sp.res,kHDR,mipCount(sp.res),rhi::TextureType::Cube);
  sp.filtered=rt("SkyProbeFiltered",sp.res,sp.res,kHDR,sp.mips,rhi::TextureType::Cube);
  Mat4 cubeProj=Mat4::perspective(kPi/2,1.f,.1f,500.f);
  while(sp.pending&&budget){
    uint32_t f=sp.facesDone; FrameUniforms fu; fillFrameUniforms(fu,lighting::cubeFaceView({0,0,0},(int)f),cubeProj,{0,0,0},.1f,500.f,sp.res,sp.res,fs,true);
    rhi::RenderPassDesc pd; pd.toDrawable=false; pd.colorCount=1; pd.color[0].texture=sp.capture; pd.color[0].slice=f; pd.color[0].load=rhi::LoadAction::DontCare;
    pd.frontFaceClockwise=true; pd.debugName="SkyProbeFace";
    rhi::PipelineHandle p=fullscreenPipeline("fs_sky_capture",&kHDR,1,rhi::BlendMode::Opaque,false);
    beginPass(pd);
    if(p.valid()){ dev_.setPipeline(p); dev_.setFragmentBytes(&fu,sizeof fu,kBufFrame);
      dev_.setFragmentTexture(textures_.gpu(skyMap_.valid()?skyMap_:textures_.defaultTexture(TextureUsage::BaseColor)),kTexSkyMap);
      dev_.setFragmentSampler(textures_.defaultSampler(),kSampMaterial); dev_.draw(3); stats_.drawCalls++; }
    dev_.endRenderPass(); stats_.probeFaces++; budget--;
    if(++sp.facesDone==6){ dev_.generateMipmaps(sp.capture); prefilterProbe(sp); sp.ready=true; sp.pending=false; }
  }
  // ---- local probes: scene + sky from the probe position, one face per budget unit ----
  for(uint32_t pi=0;pi<probes_.size()&&budget;pi++){
    Probe& p=probes_[pi]; if(!p.used||!p.pending||!sp.ready) continue;
    p.res=std::max(16u,s.probes.localResolution); p.mips=std::min(6u,mipCount(p.res)-2);
    p.capture=rt(p.name+"Capture",p.res,p.res,kHDR,mipCount(p.res),rhi::TextureType::Cube);
    p.filtered=rt(p.name+"Filtered",p.res,p.res,kHDR,p.mips,rhi::TextureType::Cube);
    rhi::TextureHandle depth=rt("ProbeDepth"+std::to_string(p.res),p.res,p.res,kDepth);
    while(p.pending&&budget){
      uint32_t f=p.facesDone; Mat4 view=lighting::cubeFaceView(p.desc.position,(int)f), proj=Mat4::perspective(kPi/2,1.f,.05f,200.f);
      FrameUniforms fu; fillFrameUniforms(fu,view,proj,p.desc.position,.05f,200.f,p.res,p.res,fs,true);
      Frustum fr=Frustum::fromViewProj(proj*view);
      std::vector<DrawItem> items;
      for(uint32_t i=0;i<drawables_.size();i++){ if(visible_[i]==2||drawables_[i].lodAux) continue; const Drawable& d=drawables_[i];
        MaterialHandle m=materials_.alive(d.material)?d.material:materials_.defaultMaterial();
        if(materials_.blendMode(m)==BlendMode::Translucent||!fr.intersects(worldBounds_[i])) continue;
        if(gpuSkinned(d)&&skins_[d.skin].stamp!=frame_+1) continue;     // no palette uploaded this frame
        items.push_back({((uint64_t)materials_.gpuIndex(m)<<32)|d.mesh.vb.id,i,0.f}); }
      std::sort(items.begin(),items.end(),[](const DrawItem& a,const DrawItem& b){ return a.key<b.key; });
      std::vector<Batch> batches; size_t before=instances_.size();
      std::vector<uint8_t> noProbe(drawables_.size(),255);
      suppressFade_=true; buildBatches(fs,scene,items,batches,fs.s.instancing,&fs.lightLists,&noProbe); suppressFade_=false;
      // instances appended after the main upload go to the tail of this frame's instance buffer (capacity reserved in step 6)
      if(instances_.size()>instanceCapacity_){ instances_.resize(before); break; }
      dev_.updateBuffer(fs.instBuf,before*sizeof(InstanceGPU),instances_.data()+before,(instances_.size()-before)*sizeof(InstanceGPU));
      rhi::RenderPassDesc pd; pd.toDrawable=false; pd.colorCount=1; pd.color[0].texture=p.capture; pd.color[0].slice=f; pd.color[0].clearColor[3]=1;
      pd.depth.texture=depth; pd.depth.store=rhi::StoreAction::DontCare; pd.frontFaceClockwise=true; pd.debugName="ProbeFace";
      beginPass(pd); bindSceneGlobals(fs,&fu,sizeof fu);
      drawBatches(fs,batches,PassKind::Capture,false,false,scene);
      rhi::PixelFormat cf=kHDR; rhi::PipelineHandle sky=fullscreenPipeline("fs_sky",&cf,1,rhi::BlendMode::Opaque,true);
      if(sky.valid()){ dev_.setPipeline(sky); curPipe_=sky; dev_.draw(3); stats_.drawCalls++; }
      dev_.endRenderPass(); stats_.probeFaces++; budget--;
      if(++p.facesDone==6){ dev_.generateMipmaps(p.capture); prefilterProbe(p); p.ready=true; p.pending=false; }
    }
  }
}

// Stage 9.5: water reflection. The scene (opaque + masked + sky) is drawn from the camera mirrored about y = reflectionHeight into a half-resolution HDR target that the water shader samples at its own
// screen position (+ ripple offset). Geometry entirely below the plane is skipped. Skipped when the camera is below the plane, when no water is visible, or when the instance buffer is full.
void Renderer::renderPlanarReflection(FrameState& fs,const Scene& scene){
  const RenderSettings& s=fs.s; fs.hasWater=false; fs.planarTex=rhi::TextureHandle{}; fs.refrTex=rhi::TextureHandle{};
  if(!s.water.planarReflection&&!s.water.refraction) return;
  for(uint32_t i=0;i<drawables_.size()&&!fs.hasWater;i++){ if(visible_[i]!=1) continue; const Drawable& d=drawables_[i]; MaterialHandle m=materials_.alive(d.material)?d.material:materials_.defaultMaterial();
    if(materials_.blendMode(m)==BlendMode::Translucent&&(materials_.gpuData(m).flags&kGpuWater)) fs.hasWater=true; }
  if(fs.hasWater&&s.water.refraction) fs.refrTex=rt("SceneRefract",fs.rw,fs.rh,kHDR);
  if(!fs.hasWater||!s.water.planarReflection) return;
  const float h=s.water.reflectionHeight; if(!std::isfinite(h)||fs.cam.position.y<=h+.01f) return;
  const float sc=std::max(.1f,std::min(1.f,std::isfinite(s.water.reflectionScale)?s.water.reflectionScale:.5f)); const uint32_t pw=std::max(16u,(uint32_t)std::lround(fs.rw*sc)), ph=std::max(16u,(uint32_t)std::lround(fs.rh*sc));
  const Mat4 mirror=Mat4::TRS({0,2.f*h,0},Quat{},{1,-1,1}); const Mat4 view=fs.view*mirror; const Vec3 eye{fs.cam.position.x,2.f*h-fs.cam.position.y,fs.cam.position.z};
  FrameUniforms fu; fillFrameUniforms(fu,view,fs.proj,eye,fs.cam.nearZ,fs.cam.farZ,pw,ph,fs,true);
  Frustum fr=Frustum::fromViewProj(fs.proj*view); std::vector<DrawItem> items;
  for(uint32_t i=0;i<drawables_.size();i++){ if(visible_[i]==2||drawables_[i].lodAux) continue; const Drawable& d=drawables_[i];
    MaterialHandle m=materials_.alive(d.material)?d.material:materials_.defaultMaterial();
    if(materials_.blendMode(m)==BlendMode::Translucent||worldBounds_[i].max.y<h||!fr.intersects(worldBounds_[i])) continue;
    if(gpuSkinned(d)&&skins_[d.skin].stamp!=frame_+1) continue;
    items.push_back({((uint64_t)materials_.gpuIndex(m)<<32)|d.mesh.vb.id,i,0.f}); }
  std::sort(items.begin(),items.end(),[](const DrawItem& a,const DrawItem& b){ return a.key<b.key; });
  std::vector<Batch> batches; const size_t before=instances_.size(); std::vector<uint8_t> noProbe(drawables_.size(),255);
  suppressFade_=true; buildBatches(fs,scene,items,batches,s.instancing,&fs.lightLists,&noProbe); suppressFade_=false;
  if(instances_.size()>instanceCapacity_){ instances_.resize(before); return; }
  if(instances_.size()>before) dev_.updateBuffer(fs.instBuf,before*sizeof(InstanceGPU),instances_.data()+before,(instances_.size()-before)*sizeof(InstanceGPU));
  rhi::TextureHandle color=rt("PlanarReflection",pw,ph,kHDR), depth=rt("PlanarDepth",pw,ph,kDepth);
  rhi::RenderPassDesc pd; pd.toDrawable=false; pd.colorCount=1; pd.color[0].texture=color; pd.color[0].clearColor[3]=1; pd.depth.texture=depth; pd.depth.store=rhi::StoreAction::DontCare;
  pd.frontFaceClockwise=true; pd.debugName="PlanarReflection";                                       // mirroring flips the triangle winding
  beginPass(pd); bindSceneGlobals(fs,&fu,sizeof fu); drawBatches(fs,batches,PassKind::Capture,false,false,scene);
  rhi::PixelFormat cf=kHDR; rhi::PipelineHandle sky=fullscreenPipeline("fs_sky",&cf,1,rhi::BlendMode::Opaque,true);
  if(sky.valid()){ dev_.setPipeline(sky); curPipe_=sky; dev_.draw(3); stats_.drawCalls++; }
  dev_.endRenderPass(); fs.planarTex=color; stats_.planarReflections++; }


// ------------------------------------------------------------------------------------------------ Stage 10.2 memory
void Renderer::configureMemory(uint64_t physical,uint64_t available){
  const MemoryBudgetConfig c=MemoryBudgetConfig::forDevice(physical,available,memory_.usedTotal()); memory_.configure(c);
  textures_.setBudget(memory_.limit(MemCategory::Textures)); textures_.setMaxDimension(std::min(c.maxTextureDim,dev_.caps().maxTextureSize)); }
void Renderer::trimMemory(MemoryPressure level){
  if(level==MemoryPressure::Normal) return;
  textures_.trimCpuCache(); textures_.collectGarbage();                        // unreferenced textures reload on demand
  if(level==MemoryPressure::Critical){ textures_.setBudget(std::min(memory_.limit(MemCategory::Textures),(size_t)(textures_.stats().gpuBytes*.75))); textures_.updateStreaming(frame_,true); textures_.setBudget(memory_.limit(MemCategory::Textures)); } }
void Renderer::streamTextures(const FrameState& fs,size_t n){
  const MemorySettings& ms=settings.memory; if(!textures_.streaming().enabled) return;
  const float invTan=fs.proj.at(1,1)>1e-4f?fs.proj.at(1,1):1.f;
  for(uint32_t idx:matTouched_) matDemand_[idx]=0.f; matTouched_.clear();
  for(size_t i=0;i<n;i++){ if(visible_[i]!=1||drawables_[i].lodAux==2) continue; const Drawable& d=drawables_[i]; if(!materials_.alive(d.material)) continue;
    const AABB& b=worldBounds_[i]; const Vec3 c=(b.min+b.max)*.5f; const float r=std::max(1e-4f,.5f*length(b.max-b.min)); const float dist=std::max(fs.cam.nearZ,length(c-fs.cam.position));
    const float px=std::min(16384.f,r*invTan/dist*(float)fs.rh*std::max(.05f,ms.texelDensity)*2.f);       // ~ on-screen height of the object in pixels x density
    const uint32_t mi=materials_.gpuIndex(d.material); if(mi>=matDemand_.size()){ matDemand_.resize(mi+64,0.f); matSeen_.resize(mi+64); }
    if(matDemand_[mi]<=0.f){ matTouched_.push_back(mi); matSeen_[mi]=d.material; } matDemand_[mi]=std::max(matDemand_[mi],px); }
  for(uint32_t mi:matTouched_){ const MaterialHandle m=matSeen_[mi]; if(!materials_.alive(m)) continue; const uint32_t px=(uint32_t)std::ceil(matDemand_[mi]);
    for(uint32_t sl=0;sl<kTextureSlotCount;sl++){ TextureId t=materials_.texture(m,(TextureSlot)sl); textures_.requestResolution(t,px,frame_); } }
}

// ------------------------------------------------------------------------------------------------ Stage 10.2 LOD
uint32_t Renderer::createLodGroup(const std::vector<GpuMesh>& levels){
  if(levels.size()<2||levels.size()>4) return 0xFFFFFFFFu;
  uint32_t id; if(!freeLodGroups_.empty()){ id=freeLodGroups_.back(); freeLodGroups_.pop_back(); } else { id=(uint32_t)lodGroups_.size(); lodGroups_.emplace_back(); }
  LodGroupRec& g=lodGroups_[id]; g.levels=levels; g.used=true; for(GpuMesh& l:g.levels) l.bounds=g.levels[0].bounds; return id; }
void Renderer::releaseLodGroup(uint32_t id){
  if(id>=lodGroups_.size()||!lodGroups_[id].used) return;
  for(Drawable& d:drawables_) if(d.lodGroup==id){ if(!lodGroups_[id].levels.empty()) d.mesh=lodGroups_[id].levels[0]; d.lodGroup=0xFFFFFFFFu; d.lodFade=1.f; d.lodLevel=0; }   // back to full detail on the base mesh
  lodGroups_[id]=LodGroupRec{}; freeLodGroups_.push_back(id); }
uint32_t Renderer::createLodOverride(const LodOverride& o){
  uint32_t id; if(!freeLodOverrides_.empty()){ id=freeLodOverrides_.back(); freeLodOverrides_.pop_back(); lodOverrides_[id]={o,true}; } else { id=(uint32_t)lodOverrides_.size(); lodOverrides_.push_back({o,true}); } return id; }
void Renderer::setLodOverride(uint32_t id,const LodOverride& o){ if(id<lodOverrides_.size()&&lodOverrides_[id].second) lodOverrides_[id].first=o; }
void Renderer::releaseLodOverride(uint32_t id){ if(id>=lodOverrides_.size()||!lodOverrides_[id].second) return;
  for(Drawable& d:drawables_) if(d.lodOverride==id) d.lodOverride=0xFFFFFFFFu; lodOverrides_[id].second=false; freeLodOverrides_.push_back(id); }

void Renderer::applyLod(const Camera& cam,const FrameState& fs,size_t& n){
  const LodSettings& L=settings.lod; const float invTan=fs.proj.at(1,1)>1e-4f?fs.proj.at(1,1):1.f;      // 1 / tan(fovY/2)
  const float fadeStep=L.fadeSeconds>1e-3f?(1.f/60.f)/L.fadeSeconds:1.f;
  std::vector<Drawable> aux; std::vector<AABB> auxBounds; std::vector<uint8_t> auxVis;
  const size_t base=n;
  for(size_t i=0;i<base;i++){ Drawable& d=drawables_[i]; d.fadeMode=0; d.noShadow=false;
    if(d.lodGroup>=lodGroups_.size()||!lodGroups_[d.lodGroup].used||d.skin!=kNoSkin||d.dyn!=kNoSkin) continue;
    const LodGroupRec& g=lodGroups_[d.lodGroup]; const uint32_t Lc=(uint32_t)std::min<size_t>(g.levels.size(),4); if(Lc<2) continue;
    if(visible_[i]==2){ continue; }
    const LodOverride* ov=d.lodOverride<lodOverrides_.size()&&lodOverrides_[d.lodOverride].second?&lodOverrides_[d.lodOverride].first:nullptr;
    if(!L.enabled||(ov&&!ov->enabled)){ d.lodLevel=0; d.lodFade=1.f; d.mesh=g.levels[0]; stats_.lodLevelCount[0]+=visible_[i]==1; continue; }
    if(d.lodLevel>=Lc) d.lodLevel=(uint8_t)(Lc-1);
    uint8_t level=d.lodLevel;
    if(visible_[i]==1){
      const AABB& b=worldBounds_[i]; const Vec3 c=(b.min+b.max)*.5f; const float r=std::max(1e-4f,.5f*length(b.max-b.min)); const float dist=std::max(1e-3f,length(c-cam.position));
      const bool screen=ov&&ov->mode>=0?ov->mode==0:L.useScreenSize;
      float bias=L.bias*(ov?ov->bias:1.f); if(!std::isfinite(bias)||bias<.05f) bias=.05f; if(bias>20.f) bias=20.f;
      const float* th=screen?((ov&&ov->customThresholds)?ov->screen:L.screen):((ov&&ov->customThresholds)?ov->distance:L.distance);
      const float h=std::max(0.f,std::min(.9f,L.hysteresis));
      const float metric=screen?(r*invTan/dist)*bias:dist/bias;
      const float cullSize=ov&&ov->cullScreenSize>=0.f?ov->cullScreenSize:L.cullScreenSize;
      if(screen&&cullSize>0.f&&metric<cullSize){ visible_[i]=0; stats_.lodCulled++; continue; }
      uint32_t target=level;
      if(screen){ while(target<Lc-1&&metric<th[target]) target++; while(target>0&&metric>th[target-1]*(1.f+h)) target--; }
      else      { while(target<Lc-1&&metric>th[target]) target++; while(target>0&&metric<th[target-1]*(1.f-h)) target--; }
      const bool xf=ov&&ov->crossFade>=0?ov->crossFade==1:L.crossFade;
      if(d.lodFade<1.f) d.lodFade=std::min(1.f,d.lodFade+fadeStep);
      if(target!=level&&d.lodFade>=1.f){ stats_.lodSwitches++;
        if(xf){ d.lodPrev=level; d.lodFade=0.f+fadeStep; } else d.lodFade=1.f;
        d.lodLevel=(uint8_t)target; level=(uint8_t)target; }
      stats_.lodLevelCount[std::min<uint32_t>(level,3u)]++;
    }
    d.mesh=g.levels[level];
    if(visible_[i]!=1) continue;
    if(d.lodFade<1.f){                                                                            // outgoing level: a frame-local copy drawn with the complementary dither
      d.fadeMode=1; Drawable gh=d; gh.mesh=g.levels[std::min<uint32_t>(d.lodPrev,Lc-1)]; gh.fadeMode=2; gh.lodAux=1; gh.castShadows=false; gh.noShadow=false; gh.occluder=false;
      aux.push_back(gh); auxBounds.push_back(worldBounds_[i]); auxVis.push_back(1); stats_.lodFading++; }
    if(d.castShadows&&L.shadowLodOffset>0){                                                       // shadow LOD: casters render a coarser level than the camera sees
      const uint32_t so=ov&&ov->shadowOffset>=0?(uint32_t)ov->shadowOffset:L.shadowLodOffset; const uint32_t sl=std::min<uint32_t>(Lc-1,(uint32_t)level+so);
      if(sl!=level){ d.noShadow=true; Drawable sp=d; sp.mesh=g.levels[sl]; sp.lodAux=2; sp.fadeMode=0; sp.castShadows=true; sp.noShadow=false; sp.occluder=false;
        aux.push_back(sp); auxBounds.push_back(worldBounds_[i]); auxVis.push_back(0); stats_.lodShadowProxies++; } }
  }
  if(!aux.empty()){ for(size_t k=0;k<aux.size();k++){ drawables_.push_back(aux[k]); visible_.push_back(auxVis[k]); worldBounds_.push_back(auxBounds[k]); }
    lodGhosts_=aux.size(); n=drawables_.size(); }
}

// ------------------------------------------------------------------------------------------------ post context
class RendererPostContext:public PostContext {
public:
  RendererPostContext(Renderer& r,Renderer::FrameState& f):r_(r),f_(f){}
  PostStage stage=PostStage::HDR;
  const RenderSettings& settings()const override{ return f_.s; }
  uint32_t width()const override{ return f_.rw; } uint32_t height()const override{ return f_.rh; }
  rhi::TextureHandle color()const override{ return f_.color; } void setColor(rhi::TextureHandle t)override{ f_.color=t; }
  rhi::TextureHandle depth()const override{ return f_.sceneDepth; }
  rhi::TextureHandle gbuffer()const override{ return f_.gbuffer; }
  rhi::TextureHandle bloom()const override{ return f_.bloom; } void setBloom(rhi::TextureHandle t)override{ f_.bloom=t; }
  rhi::TextureHandle target(const std::string& n,uint32_t w,uint32_t h,rhi::PixelFormat f)override{ return r_.rt(n,w,h,f); }
  rhi::TextureHandle pingPong()override{
    rhi::PixelFormat f=stage==PostStage::HDR?kHDR:kLDR; const char* a=stage==PostStage::HDR?"PostA":"PostA_LDR"; const char* b=stage==PostStage::HDR?"PostB":"PostB_LDR";
    rhi::TextureHandle ta=r_.rt(a,f_.rw,f_.rh,f); return ta==f_.color?r_.rt(b,f_.rw,f_.rh,f):ta; }
  void fullscreen(const char* fn,rhi::TextureHandle out,std::initializer_list<rhi::TextureHandle> in,const void* p,size_t n,rhi::BlendMode b)override{
    r_.fullscreenPass(fn,fn,out,0,0,in,p,n,b); }
private:
  Renderer& r_; Renderer::FrameState& f_;
};

// ------------------------------------------------------------------------------------------------ editor overlay
void Renderer::drawDebugOverlay(const Mat4& vp,uint32_t w,uint32_t h){
  const auto& src=debugDraw_->lines(); const size_t n=std::min(src.size(),DebugDraw::kMaxLines);
  const uint32_t frames=std::max(1u,dev_.caps().framesInFlight);
  if(debugBuffers_.empty()||n>debugCapacity_){
    size_t cap=std::max<size_t>(1024,debugCapacity_); while(cap<n) cap*=2;
    for(auto b:debugBuffers_) dev_.destroy(b);
    debugBuffers_.clear();
    std::vector<uint8_t> zero(cap*sizeof(DebugLineGPU),0);
    for(uint32_t i=0;i<frames;i++){ rhi::BufferDesc bd; bd.size=zero.size(); bd.usage=rhi::BufferUsage::Storage; bd.initialData=zero.data(); bd.debugName="DebugLines"; debugBuffers_.push_back(dev_.createBuffer(bd)); }
    debugCapacity_=cap;
  }
  if(!debugPipe_.valid()){
    rhi::PipelineDesc pd; pd.vertexFunction="vs_debug_line"; pd.fragmentFunction="fs_debug_line"; pd.depthTest=false; pd.depthWrite=false; pd.cullBack=false;
    pd.blend=rhi::BlendMode::PremultipliedAlpha; pd.vertexLayout=rhi::VertexLayout::None; pd.colorCount=1; pd.colorFormats[0]=rhi::PixelFormat::Drawable;
    pd.depthFormat=rhi::PixelFormat::Invalid; pd.debugName="DebugLines"; debugPipe_=dev_.createPipeline(pd); pipelinesCreated_++;
  }
  std::vector<DebugLineGPU> gpu(n);
  for(size_t i=0;i<n;i++){ const DebugLine& l=src[i]; DebugLineGPU& g=gpu[i];
    g.p0[0]=l.a.x; g.p0[1]=l.a.y; g.p0[2]=l.a.z; g.p0[3]=l.width; g.p1[0]=l.b.x; g.p1[1]=l.b.y; g.p1[2]=l.b.z; g.p1[3]=0;
    for(int k=0;k<4;k++) g.color[k]=l.color[k]; }
  rhi::BufferHandle buf=debugBuffers_[frame_%debugBuffers_.size()];
  dev_.updateBuffer(buf,0,gpu.data(),n*sizeof(DebugLineGPU));
  DebugParamsGPU dp{}; for(int i=0;i<16;i++) dp.viewProj[i]=vp.m[i]; dp.viewport[0]=(float)w; dp.viewport[1]=(float)h;
  rhi::RenderPassDesc pd; pd.toDrawable=true; pd.drawableDepth=false; pd.loadDrawable=true; pd.debugName="EditorOverlay";
  beginPass(pd);
  if(debugPipe_.valid()){ dev_.setPipeline(debugPipe_); dev_.setVertexBuffer(buf,0); dev_.setVertexBytes(&dp,sizeof dp,1); dev_.draw(6,(uint32_t)n); stats_.drawCalls++; }
  dev_.endRenderPass();
}

// ------------------------------------------------------------------------------------------------ particles (Stage 9.2)
void Renderer::submitParticles(const ParticleInstanceGPU* data,uint32_t count,TextureId texture,bool additive,uint32_t cols,uint32_t rows){
  if(!data||!count) return;
  const size_t pad=(16-particleInst_.size()%16)%16;                          // 16 instances = 768 bytes: batch offsets stay 256-byte aligned
  const size_t used=particleInst_.size()+pad, room=used<kMaxParticleInstances?kMaxParticleInstances-used:0; count=(uint32_t)std::min<size_t>(count,room); if(!count) return;
  particleInst_.resize(used);
  ParticleBatchRec b; b.first=(uint32_t)particleInst_.size(); b.count=count; b.tex=texture; b.additive=additive; b.cols=std::max(1u,std::min(16u,cols)); b.rows=std::max(1u,std::min(16u,rows));
  particleInst_.insert(particleInst_.end(),data,data+count); particleBatches_.push_back(b); }
void Renderer::submitParticleBuffer(const rhi::BufferHandle* ring,uint32_t ringSize,uint32_t count,TextureId texture,bool additive,uint32_t cols,uint32_t rows){
  if(!ring||!ringSize||ringSize>4||!count) return; ParticleBatchRec b; b.count=std::min(count,kMaxParticleInstances); b.tex=texture; b.additive=additive; b.cols=std::max(1u,std::min(16u,cols)); b.rows=std::max(1u,std::min(16u,rows));
  for(uint32_t i=0;i<ringSize;i++){ if(!ring[i].valid()) return; b.ext[i]=ring[i]; } b.extN=ringSize; particleBatches_.push_back(b); }
void Renderer::addComputeJob(const void* owner,ComputeJob job){ if(job) computeJobs_.emplace_back(owner,std::move(job)); }
void Renderer::removeComputeJobs(const void* owner){ computeJobs_.erase(std::remove_if(computeJobs_.begin(),computeJobs_.end(),[&](const auto& j){ return j.first==owner; }),computeJobs_.end()); }
void Renderer::removeParticleBuffers(const rhi::BufferHandle* ring,uint32_t n){ if(!ring) return; particleBatches_.erase(std::remove_if(particleBatches_.begin(),particleBatches_.end(),[&](const ParticleBatchRec& b){ if(!b.extN) return false; for(uint32_t i=0;i<n;i++) for(uint32_t k=0;k<b.extN;k++) if(b.ext[k]==ring[i]) return true; return false; }),particleBatches_.end()); }
void Renderer::uploadParticles(){
  if(particleInst_.empty()) return;
  const uint32_t frames=std::max(1u,dev_.caps().framesInFlight); const size_t n=particleInst_.size();
  if(particleBuffers_.empty()||n>particleCapacity_){
    size_t cap=std::max<size_t>(1024,particleCapacity_); while(cap<n) cap*=2;
    for(auto b:particleBuffers_) dev_.destroy(b);
    particleBuffers_.clear(); std::vector<uint8_t> zero(cap*sizeof(ParticleInstanceGPU),0);
    for(uint32_t i=0;i<frames;i++){ rhi::BufferDesc bd; bd.size=zero.size(); bd.usage=rhi::BufferUsage::Storage; bd.initialData=zero.data(); bd.debugName="Particles"; particleBuffers_.push_back(dev_.createBuffer(bd)); }
    particleCapacity_=cap; }
  dev_.updateBuffer(particleBuffers_[frame_%particleBuffers_.size()],0,particleInst_.data(),n*sizeof(ParticleInstanceGPU)); }
void Renderer::drawParticles(const FrameState& fs){
  if(particleBatches_.empty()) return;
  bool anyCpu=false; for(const ParticleBatchRec& b:particleBatches_) if(!b.extN) anyCpu=true; if(anyCpu&&particleBuffers_.empty()) return;
  if(!particleSampler_.valid()) particleSampler_=clampSampler_;
  ParticleParamsGPU pp{}; for(int i=0;i<16;i++) pp.viewProj[i]=fs.vp.m[i];
  for(int k=0;k<3;k++){ pp.right[k]=fs.view.at(0,k); pp.up[k]=fs.view.at(1,k); }
  rhi::BufferHandle buf=particleBuffers_.empty()?rhi::BufferHandle{}:particleBuffers_[frame_%particleBuffers_.size()];
  for(const ParticleBatchRec& b:particleBatches_){
    const int pi=(b.additive?1:0)+(fs.mrt?2:0);
    if(!particlePipes_[pi].valid()){
      rhi::PipelineDesc pd; pd.vertexFunction="vs_particle"; pd.fragmentFunction="fs_particle"; pd.depthTest=true; pd.depthWrite=false; pd.cullBack=false; pd.depthFormat=kDepth;
      pd.blend=b.additive?rhi::BlendMode::Additive:rhi::BlendMode::PremultipliedAlpha; pd.vertexLayout=rhi::VertexLayout::None;
      pd.colorCount=fs.mrt?2:1; pd.colorFormats[0]=kHDR; pd.colorFormats[1]=fs.mrt?kLDR:rhi::PixelFormat::Invalid; pd.colorWrite[1]=false; pd.debugName=b.additive?"particles_add":"particles_alpha";
      particlePipes_[pi]=dev_.createPipeline(pd); if(particlePipes_[pi].valid()) pipelinesCreated_++; }
    if(!particlePipes_[pi].valid()) continue;
    pp.sheet[0]=(float)b.cols; pp.sheet[1]=(float)b.rows; pp.sheet[2]=1.f/(float)b.cols; pp.sheet[3]=1.f/(float)b.rows;
    const bool hasTex=b.tex.valid()&&textures_.alive(b.tex); float fp[4]={hasTex?1.f:0.f,0,0,0};
    dev_.setPipeline(particlePipes_[pi]); curPipe_=particlePipes_[pi]; stats_.pipelineSwitches++;
    if(b.extN) dev_.setVertexBufferOffset(b.ext[frame_%b.extN],0,0); else dev_.setVertexBufferOffset(buf,(size_t)b.first*sizeof(ParticleInstanceGPU),0);
    dev_.setVertexBytes(&pp,sizeof pp,1); dev_.setFragmentBytes(fp,sizeof fp,0);
    dev_.setFragmentTexture(textures_.gpu(hasTex?b.tex:textures_.defaultTexture(TextureUsage::BaseColor)),0); dev_.setFragmentSampler(particleSampler_,0);
    if(hasTex) textures_.touch(b.tex,frame_);
    dev_.draw(6,b.count); stats_.drawCalls++; stats_.particles+=b.count; stats_.particleBatches++; } }

// ------------------------------------------------------------------------------------------------ frame
RenderStats Renderer::render(const Scene& scene,const Camera& cam){
  PhaseTimer phaseTimer; NX_PHASE(phaseTimer,"render.setup");
  struct GhostGuard { Renderer* r; ~GhostGuard(){ if(r->lodGhosts_){ const size_t keep=r->drawables_.size()-r->lodGhosts_; r->drawables_.resize(keep); r->visible_.resize(keep); r->worldBounds_.resize(keep); r->lodGhosts_=0; } } } ghostGuard{this};   // LOD cross-fade / shadow proxies are frame-local
  stats_={}; passLog_.clear(); instances_.clear();
  { // ---- Stage 10.2 memory: gauges, pressure reaction, texture streaming/compression settings ----
    const MemorySettings& ms=settings.memory; StreamingSettings ss=textures_.streaming(); ss.enabled=ms.streaming; ss.initialDim=std::max(1u,ms.streamInitialDim); ss.maxUploadsPerFrame=std::max(1u,ms.streamMaxUploadsPerFrame); ss.maxBytesPerFrame=(size_t)std::max(1u,ms.streamMaxMBPerFrame)<<20; textures_.setStreaming(ss);
    TextureCompression tc=textures_.compression(); tc.enabled=ms.compression; tc.fast=ms.compressionFast; textures_.setCompression(tc);
    memory_.set(MemCategory::Textures,textures_.stats().gpuBytes); memory_.set(MemCategory::RenderTargets,targets_.bytes());
    const MemoryPressure lv=memory_.level(); if(lv!=lastPressure_){ if(lv>lastPressure_) trimMemory(lv); lastPressure_=lv; }
    textures_.updateStreaming(frame_,lv==MemoryPressure::Critical); } boneScratch_.clear(); boneFrozen_=false;
  for(Drawable& d:drawables_) if(d.dyn<dyns_.size()&&dyns_[d.dyn].used) d.mesh.vb=dyns_[d.dyn].ring[frame_%dyns_[d.dyn].ring.size()];   // CPU-skinned meshes: this frame's ring buffer
  FrameState fs; fs.s=settings; RenderSettings& s=fs.s;
  s.shadows.cascadeCount=std::max(1u,std::min(4u,s.shadows.cascadeCount));
  fs.ssao=s.ssao.enabled; fs.prepass=s.depthPrepass||fs.ssao; fs.mrt=s.ssr.enabled; fs.cam=cam;
  // ---- resolution (fixed render scale x dynamic resolution) ----
  float dyn=dynres_.update(dev_.lastGpuFrameMs(),s.dynamicResolution);
  float scale=std::max(.25f,std::min(1.f,s.renderScale*dyn));
  fs.rw=std::max(1u,(uint32_t)std::lround(w_*scale)); fs.rh=std::max(1u,(uint32_t)std::lround(h_*scale)); fs.aspect=cam.aspect>0.f?cam.aspect:(float)w_/(float)h_;
  stats_.renderWidth=fs.rw; stats_.renderHeight=fs.rh; stats_.renderScale=scale;
  time_+=1.f/60.f;
  // ---- sky + sun light ----
  sky_=sky::evaluate(s.sky);
  if(LightDesc* sun=light(sun_); sun&&s.sky.sunDrivesDirectionalLight){
    sun->direction=sky_.sunDirection*-1.f; sun->color=sky_.sunColor; sun->intensity=s.sky.sunIntensity;
    sun->enabled=sky_.sunDirection.y>-.02f&&(sky_.sunColor.x+sky_.sunColor.y+sky_.sunColor.z)>1e-4f; }
  fs.view=cam.view(); fs.proj=cam.proj(fs.aspect); fs.vp=fs.proj*fs.view; fs.invVp=fs.vp.inverse(); fs.invProj=fs.proj.inverse();
  Frustum fr=Frustum::fromViewProj(fs.vp);

  NX_PHASE(phaseTimer,"render.cull");
  // ---- 1. visibility + world bounds (optionally parallel) ----
  size_t n=drawables_.size(); const VisibilitySettings& vis=s.visibility;
  visible_.assign(n,0); worldBounds_.resize(n); boundsCache_.resize(n); prevState_.resize(n,0xFF);
  const bool useBvh=vis.bvh&&n>=std::max<size_t>(2,vis.bvhMinDrawables);
  std::atomic<uint32_t> reused{0}, changedCount{0}, stateChanged{0};
  // pass A: world bounds (cached per node version) + skip flags; without a BVH the frustum test happens here too
  auto cull=[&](size_t b,size_t e){ uint32_t r=0,ch=0,sc=0; for(size_t i=b;i<e;i++){ const Drawable& d=drawables_[i];
    if(!d.visible||!scene.alive(d.entity)){ visible_[i]=2; if(prevState_[i]!=2){ sc++; prevState_[i]=2; } continue; }
    if(prevState_[i]!=0){ sc++; prevState_[i]=0; }
    const bool sb=d.skin<skins_.size()&&skins_[d.skin].used&&skins_[d.skin].hasBounds;                    // posed bounds of animated meshes (bind-pose bounds would cull wrongly)
    const Node& nd=scene.get(d.entity); BoundsCache& bc=boundsCache_[i]; AABB wb;
    if(!sb&&bc.ver==nd.ver&&bc.gen==nd.gen&&std::memcmp(&bc.local,&d.mesh.bounds,sizeof(AABB))==0){ wb=worldBounds_[i]; r++; }
    else { wb=(sb?skins_[d.skin].bounds:d.mesh.bounds).transformed(nd.world); if(!sb){ bc.ver=nd.ver; bc.gen=nd.gen; bc.local=d.mesh.bounds; } else bc.gen=0xFFFFFFFFu;
           if(std::memcmp(&wb,&worldBounds_[i],sizeof(AABB))!=0) ch++; }
    worldBounds_[i]=wb; if(!useBvh) visible_[i]=fr.intersects(wb)?1:0; }
    reused+=r; changedCount+=ch; stateChanged+=sc; };
  if(jobs_&&n>=2048) jobs_->parallelFor(n,512,cull); else cull(0,n);
  stats_.boundsReused=reused.load();
  if(useBvh){
    NX_ZONE("render.bvh");
    const bool topo=bvh_.itemCount()==0||bvhN_!=n||stateChanged.load()>0;
    if(topo||bvhAge_>240||changedCount.load()>n/3){ std::vector<uint8_t> valid(n); for(size_t i=0;i<n;i++) valid[i]=visible_[i]!=2; bvh_.build(worldBounds_.data(),valid.data(),n); bvhAge_=0; bvhN_=n; stats_.bvhRebuilds=1; }
    else if(changedCount.load()>0){ bvh_.refit(worldBounds_.data()); bvhAge_++; stats_.bvhRefits=1; }
    bvh_.query(fr,[&](uint32_t i){ visible_[i]=1; });
    stats_.bvhNodes=(uint32_t)bvh_.nodeCount(); stats_.bvhVisited=bvh_.lastVisited();
  }
  else if(bvh_.itemCount()){ bvh_=Bvh{}; bvhN_=0; }
  // small-object discard (projected bounding-sphere radius in pixels) and software occlusion
  if(vis.smallObjectPixels>0.f){
    const float k=fs.proj.at(1,1)*.5f*(float)fs.rh;
    for(size_t i=0;i<n;i++){ if(visible_[i]!=1) continue; const AABB& b=worldBounds_[i]; const Vec3 c=(b.min+b.max)*.5f; const float r=length((b.max-b.min)*.5f);
      const float w=fs.vp.at(3,0)*c.x+fs.vp.at(3,1)*c.y+fs.vp.at(3,2)*c.z+fs.vp.at(3,3); if(w<=r) continue;   // camera inside/near the sphere: never discard
      if(r*k/w<vis.smallObjectPixels){ visible_[i]=0; stats_.smallCulled++; } } }
  if(vis.occlusion){
    NX_ZONE("render.occlusion");
    occlusion_.begin(fs.vp,cam.position,vis.occlusionWidth,vis.occlusionHeight,vis.occlusionEdgeMargin);
    bool any=false;
    for(size_t i=0;i<n;i++){ const Drawable& d=drawables_[i]; if(!d.occluder||visible_[i]==2||visible_[i]==0) continue; occlusion_.addOccluder(scene.get(d.entity).world,d.mesh.bounds,d.occluderInset); any=true; }
    if(any) for(size_t i=0;i<n;i++){ if(visible_[i]!=1||drawables_[i].occluder) continue; if(occlusion_.isOccluded(worldBounds_[i])) visible_[i]=0; }
    stats_.occluders=occlusion_.stats().occluders; stats_.occlusionTested=occlusion_.stats().tested; stats_.occluded=occlusion_.stats().occluded; }
  for(size_t i=0;i<n;i++) if(visible_[i]==0&&drawables_[i].skin!=kNoSkin&&!drawables_[i].castShadows) stats_.skinCulled++;
  for(size_t i=0;i<n;i++) if(visible_[i]!=2){ if(!fs.anyBounds){ fs.sceneBounds=worldBounds_[i]; fs.anyBounds=true; }
    else { fs.sceneBounds.min=vmin(fs.sceneBounds.min,worldBounds_[i].min); fs.sceneBounds.max=vmax(fs.sceneBounds.max,worldBounds_[i].max); } }

  { NX_ZONE("render.lod"); applyLod(cam,fs,n); }
  { NX_ZONE("render.streaming"); streamTextures(fs,n); }

  NX_PHASE(phaseTimer,"render.lights");
  // ---- 2. lights: directional first, then local lights touching the view frustum ----
  std::vector<uint32_t> gpuToSlot;
  for(int pass=0;pass<2;pass++) for(uint32_t i=0;i<lights_.size()&&fs.lightGpu.size()<kMaxFrameLights;i++){
    const LightSlot& ls=lights_[i]; if(!ls.used||!ls.desc.enabled||ls.desc.intensity<=0) continue;
    const LightDesc& l=ls.desc; bool dir=l.type==LightType::Directional; if(dir!=(pass==0)) continue;
    if(!dir){ AABB lb{l.position-Vec3{l.range,l.range,l.range},l.position+Vec3{l.range,l.range,l.range}}; if(!fr.intersects(lb)) continue; }
    LightGPU g{}; Vec3 dirN=normalize(l.direction); Vec3 c=l.color*l.intensity;
    set4(g.positionRange,l.position.x,l.position.y,l.position.z,l.range); set4(g.directionType,dirN.x,dirN.y,dirN.z,(float)l.type);
    set4(g.color,c.x,c.y,c.z,-1.f);
    float co=lighting::cosDeg(l.outerConeDeg), ci=lighting::cosDeg(std::min(l.innerConeDeg,l.outerConeDeg-.01f));
    set4(g.spot,co,1.f/std::max(1e-4f,ci-co),l.sourceRadius,l.shadowStrength);
    if(dir) fs.dirCount++; else fs.localGpu.push_back((uint32_t)fs.lightGpu.size());
    fs.lightGpu.push_back(g); gpuToSlot.push_back(i);
  }
  stats_.lightsVisible=(uint32_t)fs.lightGpu.size();

  NX_PHASE(phaseTimer,"render.shadowViews");
  // ---- 3. shadow views in the atlas ----
  fs.shadows=s.shadows.enabled;
  fs.atlasSize=fs.shadows?std::min(s.shadows.atlasSize,dev_.caps().maxTextureSize):16u;
  if(fs.shadows){
    ShadowAtlasAllocator alloc; alloc.reset(fs.atlasSize);
    auto addView=[&](ShadowView v,uint32_t gi,uint32_t res)->bool{
      if(fs.shadowViews.size()>=kMaxShadowViews||!alloc.allocate(res,v.rect)) return false;
      v.lightIndex=gi; ShadowViewGPU g{}; copyM(g.viewProj,v.viewProj);
      float a=(float)alloc.atlasSize(); set4(g.atlasRect,v.rect.x/a,v.rect.y/a,v.rect.size/a,v.rect.size/a);
      set4(g.params,v.texelWorld,v.splitFar,1.f/(float)v.rect.size,0.f);
      fs.shadowViews.push_back(v); fs.shadowGpu.push_back(g); return true; };
    // directional: first shadow-casting directional light gets cascades
    for(uint32_t gi=0;gi<fs.dirCount;gi++){ const LightDesc& l=lights_[gpuToSlot[gi]].desc; if(!l.castShadows||!fs.anyBounds) continue;
      // cascades never take more than 3/4 of the atlas, so local lights always keep room for their tiles
      std::vector<ShadowView> cs; uint32_t res=std::min(s.shadows.cascadeResolution,fs.atlasSize);
      while(res>64&&(uint64_t)s.shadows.cascadeCount*res*res*4>(uint64_t)fs.atlasSize*fs.atlasSize*3) res/=2;
      shadows::directionalCascades(cam,fs.aspect,l.direction,fs.sceneBounds,s.shadows,res,cs);
      uint32_t first=(uint32_t)fs.shadowViews.size(), ok=0; for(auto& v:cs){ if(!addView(v,gi,res)) break; ok++; }
      if(ok){ fs.lightGpu[gi].color[3]=(float)first; fs.lightGpu[gi].shadow[2]=(float)ok;
        fs.lightGpu[gi].shadow[0]=s.shadows.normalBias*l.shadowNormalBias; fs.lightGpu[gi].shadow[1]=s.shadows.depthBias*l.shadowDepthBias; stats_.lightsShadowed++; }
      break; }
    // local: closest shadow casters first
    std::vector<uint32_t> cand; for(uint32_t gi:fs.localGpu) if(lights_[gpuToSlot[gi]].desc.castShadows) cand.push_back(gi);
    std::sort(cand.begin(),cand.end(),[&](uint32_t a,uint32_t b){ const LightDesc &la=lights_[gpuToSlot[a]].desc,&lb=lights_[gpuToSlot[b]].desc;
      return length(la.position-cam.position)-la.range<length(lb.position-cam.position)-lb.range; });
    uint32_t used=0;
    for(uint32_t gi:cand){ if(used>=s.shadows.maxShadowedLocalLights) break; const LightDesc& l=lights_[gpuToSlot[gi]].desc;
      uint32_t first=(uint32_t)fs.shadowViews.size(), ok=0;
      if(l.type==LightType::Spot){ if(addView(shadows::spotView(l,s.shadows.spotResolution),gi,s.shadows.spotResolution)) ok=1; }
      else { ShadowView v6[6]; shadows::pointViews(l,s.shadows.pointFaceResolution,v6); size_t keep=fs.shadowViews.size();
        for(int f=0;f<6;f++){ if(!addView(v6[f],gi,s.shadows.pointFaceResolution)) break; ok++; }
        if(ok<6){ fs.shadowViews.resize(keep); fs.shadowGpu.resize(keep); ok=0; } }       // point lights need all 6 faces
      if(ok){ fs.lightGpu[gi].color[3]=(float)first; fs.lightGpu[gi].shadow[2]=(float)ok;
        fs.lightGpu[gi].shadow[0]=s.shadows.normalBias*l.shadowNormalBias; fs.lightGpu[gi].shadow[1]=s.shadows.depthBias*l.shadowDepthBias; used++; stats_.lightsShadowed++; }
    }
    stats_.shadowViews=(uint32_t)fs.shadowViews.size();
  }

  NX_PHASE(phaseTimer,"render.lightLists");
  // ---- 4. per-object light lists + reflection probe selection ----
  fs.lightLists.assign(n); fs.probeOf.assign(n,255);
  for(uint32_t pi=0;pi<probes_.size()&&fs.probeGpu.size()<kMaxProbes;pi++){ const Probe& p=probes_[pi]; if(!p.used||!p.ready) continue;
    ProbeGPU g{}; set4(g.position,p.desc.position.x,p.desc.position.y,p.desc.position.z,p.desc.intensity);
    set4(g.boxMin,p.desc.boxMin.x,p.desc.boxMin.y,p.desc.boxMin.z,(float)p.mips); set4(g.boxMax,p.desc.boxMax.x,p.desc.boxMax.y,p.desc.boxMax.z,p.desc.parallax?1.f:0.f);
    fs.probeGpu.push_back(g); fs.probeIndex.push_back(pi); }
  const uint32_t maxL=std::min(s.maxLightsPerObject,kMaxLightsPerInstance);
  std::vector<std::pair<float,uint8_t>> hits; hits.reserve(32);
  for(uint32_t i=0;i<n;i++){ if(visible_[i]==2) continue;
    const AABB& b=worldBounds_[i]; hits.clear();
    for(uint32_t gi:fs.localGpu){ Vec3 lp{fs.lightGpu[gi].positionRange[0],fs.lightGpu[gi].positionRange[1],fs.lightGpu[gi].positionRange[2]};
      float d=boxDistance(b,lp); if(d<=fs.lightGpu[gi].positionRange[3]) hits.push_back({d/fs.lightGpu[gi].positionRange[3],(uint8_t)gi}); }
    if(hits.size()>maxL){ std::partial_sort(hits.begin(),hits.begin()+maxL,hits.end()); hits.resize(maxL); }
    fs.lightLists.counts[i]=(uint8_t)hits.size(); for(size_t k=0;k<hits.size();k++) fs.lightLists.ids[(size_t)i*kMaxLightsPerInstance+k]=hits[k].second;
    Vec3 c=(b.min+b.max)*.5f; float best=1e30f;
    for(uint32_t k=0;k<fs.probeGpu.size();k++){ const ReflectionProbeDesc& pd=probes_[fs.probeIndex[k]].desc;
      if(c.x<pd.boxMin.x||c.y<pd.boxMin.y||c.z<pd.boxMin.z||c.x>pd.boxMax.x||c.y>pd.boxMax.y||c.z>pd.boxMax.z) continue;
      Vec3 e=pd.boxMax-pd.boxMin; float vol=e.x*e.y*e.z; if(vol<best){ best=vol; fs.probeOf[i]=(uint8_t)k; } } }

  NX_PHASE(phaseTimer,"render.batches");
  // ---- 5. queues + batches (instance data written in batch order) ----
  opaque_.clear(); translucent_.clear(); Vec3 fwd=cam.forward(); MaterialHandle def=materials_.defaultMaterial();
  for(uint32_t i=0;i<n;i++){
    if(visible_[i]==2) continue;
    if(!visible_[i]){ if(drawables_[i].lodAux!=2) stats_.culled++; continue; }
    Drawable& d=drawables_[i]; if(!materials_.alive(d.material)) d.material=def;
    BlendMode bm=materials_.blendMode(d.material); bool ts=materials_.twoSided(d.material);
    uint64_t variant=(uint64_t)bm*2+(ts?1:0);
    if(bm==BlendMode::Translucent){ Vec3 c=(worldBounds_[i].min+worldBounds_[i].max)*.5f; translucent_.push_back({variant,i,dot(c-cam.position,fwd)}); }
    else opaque_.push_back({((uint64_t)(d.fadeMode!=0)<<62)|(variant<<56)|((uint64_t)fs.probeOf[i]<<48)|((uint64_t)(materials_.gpuIndex(d.material)&0xFFFFFFu)<<24)|(d.mesh.vb.id&0xFFFFFFu),i,0.f});
  }
  std::sort(opaque_.begin(),opaque_.end(),[](const DrawItem& a,const DrawItem& b){ return a.key<b.key; });
  std::sort(translucent_.begin(),translucent_.end(),[](const DrawItem& a,const DrawItem& b){ return a.depth>b.depth; });
  buildBatches(fs,scene,opaque_,fs.opaque,s.instancing,&fs.lightLists,&fs.probeOf);
  buildBatches(fs,scene,translucent_,fs.translucent,false,&fs.lightLists,&fs.probeOf);
  fs.shadowBatches.resize(fs.shadowViews.size());
  std::vector<DrawItem> casters;                                   // Stage 10: material lookups + sort keys of the shadow casters are computed once, not once per cascade / light view
  if(!fs.shadowViews.empty()){ casters.reserve(n);
    for(uint32_t i=0;i<n;i++){ if(visible_[i]==2||!drawables_[i].castShadows||drawables_[i].noShadow) continue; const Drawable& d=drawables_[i];
      MaterialHandle m=materials_.alive(d.material)?d.material:def; BlendMode bm=materials_.blendMode(m); if(bm==BlendMode::Translucent) continue;
      uint64_t matKey=bm==BlendMode::Masked?materials_.gpuIndex(m):0xFFFFFFu;
      casters.push_back({((uint64_t)(bm==BlendMode::Masked)<<60)|((uint64_t)materials_.twoSided(m)<<59)|((uint64_t)matKey<<24)|(d.mesh.vb.id&0xFFFFFFu),i,0.f}); } }
  for(size_t v=0;v<fs.shadowViews.size();v++){
    std::vector<DrawItem> items; items.reserve(casters.size()/4+16);
    for(const DrawItem& c:casters) if(fs.shadowViews[v].frustum.intersects(worldBounds_[c.drawable])) items.push_back(c);
    std::sort(items.begin(),items.end(),[](const DrawItem& a,const DrawItem& b){ return a.key<b.key; });
    stats_.shadowCasters+=(uint32_t)items.size();
    buildBatches(fs,scene,items,fs.shadowBatches[v],s.instancing,nullptr,nullptr,true);
  }

  NX_PHASE(phaseTimer,"render.gpuUpload");
  // ---- 6. GPU frame begins: upload ring buffers ----
  dev_.beginFrame();
  { const uint32_t ringIdx=frameRing(); for(auto& j:computeJobs_) j.second(dev_,ringIdx); computeJobs_.clear(); }   // GPU simulation (Stage 9.4): compute passes before any render pass
  for(DynMesh& d:dyns_) if(d.used&&!d.pending.empty()){ dev_.updateBuffer(d.ring[frame_%d.ring.size()],0,d.pending.data(),d.count*sizeof(Vertex)); }   // every frame: the ring slot of this frame must hold the latest pose
  fs.matBuf=materials_.prepareFrame(frame_); stats_.materialUploads=materials_.stats().uploadsLastFrame;
  size_t captureReserve=s.probes.enabled?(size_t)std::max(1u,s.probes.facesPerFrame)*n:0;   // probe faces append instances later
  if(s.water.planarReflection) captureReserve+=n;                                          // the mirrored water pass appends one instance per drawable at most
  ensureFrameBuffers(instances_.size()+captureReserve+256);
  const size_t ring=frame_%frameBuffers_.size(); fs.frameBuf=frameBuffers_[ring]; fs.instBuf=instanceBuffers_[ring%instanceBuffers_.size()];
  if(!instances_.empty()) dev_.updateBuffer(fs.instBuf,0,instances_.data(),instances_.size()*sizeof(InstanceGPU));
  if(!boneScratch_.empty()){ ensureBoneBuffers(boneScratch_.size()/16); fs.boneBuf=boneBuffers_[ring%boneBuffers_.size()]; dev_.updateBuffer(fs.boneBuf,0,boneScratch_.data(),boneScratch_.size()*sizeof(float)); }
  boneFrozen_=true;                                   // palettes needed by probe captures that were not used by the main view are skipped
  if(!fs.lightGpu.empty()) dev_.updateBuffer(fs.frameBuf,kOffLights,fs.lightGpu.data(),fs.lightGpu.size()*sizeof(LightGPU));
  if(!fs.shadowGpu.empty()) dev_.updateBuffer(fs.frameBuf,kOffShadows,fs.shadowGpu.data(),fs.shadowGpu.size()*sizeof(ShadowViewGPU));
  if(!fs.probeGpu.empty()) dev_.updateBuffer(fs.frameBuf,kOffProbes,fs.probeGpu.data(),fs.probeGpu.size()*sizeof(ProbeGPU));
  fillFrameUniforms(fs.fu,fs.view,fs.proj,cam.position,cam.nearZ,cam.farZ,fs.rw,fs.rh,fs,false); curFrame_=fs.fu;

  NX_PHASE(phaseTimer,"render.shadowPass");
  // ---- 7. shadow atlas ----
  fs.atlas=rt("ShadowAtlas",fs.atlasSize,fs.atlasSize,kDepth);
  { rhi::RenderPassDesc pd; pd.toDrawable=false; pd.colorCount=0; pd.depth.texture=fs.atlas; pd.debugName="ShadowAtlas";
    beginPass(pd);
    for(size_t v=0;v<fs.shadowViews.size();v++){
      const ShadowView& sv=fs.shadowViews[v]; const LightDesc& l=lights_[gpuToSlot[sv.lightIndex]].desc;
      dev_.setViewport({(float)sv.rect.x,(float)sv.rect.y,(float)sv.rect.size,(float)sv.rect.size});
      dev_.setDepthBias(s.shadows.depthBias*l.shadowDepthBias,s.shadows.slopeBias,.02f);
      dev_.setVertexBytes(sv.viewProj.m,64,kBufShadowView);
      dev_.setVertexBufferOffset(fs.instBuf,0,kBufInstances); dev_.setFragmentBuffer(fs.instBuf,0,kBufInstances);
      if(fs.boneBuf.valid()) dev_.setVertexBufferOffset(fs.boneBuf,0,kBufBones);
      dev_.setFragmentBuffer(fs.matBuf,0,kBufMaterials); dev_.setFragmentSampler(textures_.defaultSampler(),kSampMaterial);
      drawBatches(fs,fs.shadowBatches[v],PassKind::Shadow,false,false,scene);
    }
    dev_.endRenderPass(); }

  NX_PHASE(phaseTimer,"render.probes");
  // ---- 8. reflection probes (amortised) ----
  captureProbes(fs,scene);
  renderPlanarReflection(fs,scene);
  fillFrameUniforms(fs.fu,fs.view,fs.proj,cam.position,cam.nearZ,cam.farZ,fs.rw,fs.rh,fs,false);   // again: the water bindings now exist
  curFrame_=fs.fu;

  NX_PHASE(phaseTimer,"render.prepass");
  // ---- 9. depth prepass + SSAO ----
  fs.sceneDepth=rt("SceneDepth",fs.rw,fs.rh,kDepth);
  if(fs.prepass){
    rhi::RenderPassDesc pd; pd.toDrawable=false; pd.colorCount=0; pd.depth.texture=fs.sceneDepth; pd.debugName="DepthPrepass";
    beginPass(pd); bindSceneGlobals(fs,&fs.fu,sizeof fs.fu); drawBatches(fs,fs.opaque,PassKind::Prepass,false,false,scene); dev_.endRenderPass();
  }
  if(fs.ssao){
    uint32_t aw=s.ssao.halfResolution?std::max(1u,fs.rw/2):fs.rw, ah=s.ssao.halfResolution?std::max(1u,fs.rh/2):fs.rh;
    SSAOParams sp{}; sp.radius=s.ssao.radius; sp.intensity=s.ssao.intensity; sp.power=s.ssao.power; sp.bias=.02f; sp.samples=std::min(16u,std::max(4u,s.ssao.samples));
    sp.texel[0]=1.f/fs.rw; sp.texel[1]=1.f/fs.rh; sp.texel[2]=1.f/aw; sp.texel[3]=1.f/ah; post::ssaoKernel(sp.samples,sp.kernel);
    rhi::TextureHandle raw=rt("SSAORaw",aw,ah,rhi::PixelFormat::R8Unorm);
    fullscreenPass("SSAO","fs_ssao",raw,0,0,{fs.sceneDepth},&sp,sizeof sp);
    fs.aoTex=rt("SSAO",aw,ah,rhi::PixelFormat::R8Unorm);
    fullscreenPass("SSAOBlur","fs_ssao_blur",fs.aoTex,0,0,{raw,fs.sceneDepth},&sp,sizeof sp);
  }

  NX_PHASE(phaseTimer,"render.lighting");
  // ---- 10. HDR lighting pass ----
  uploadParticles();                                                      // instance data must be written outside of a pass
  fs.sceneColor=rt("SceneColor",fs.rw,fs.rh,kHDR);
  if(fs.mrt) fs.gbuffer=rt("GBuffer",fs.rw,fs.rh,kLDR);
  { rhi::RenderPassDesc pd; pd.toDrawable=false; pd.colorCount=fs.mrt?2:1; pd.color[0].texture=fs.sceneColor; set4(pd.color[0].clearColor,0,0,0,1);
    if(fs.mrt){ pd.color[1].texture=fs.gbuffer; set4(pd.color[1].clearColor,.5f,.5f,1,0); }
    pd.depth.texture=fs.sceneDepth; pd.depth.load=fs.prepass?rhi::LoadAction::Load:rhi::LoadAction::Clear; pd.depth.store=rhi::StoreAction::Store;
    pd.debugName="Lighting";
    beginPass(pd); bindSceneGlobals(fs,&fs.fu,sizeof fs.fu);
    drawBatches(fs,fs.opaque,PassKind::Main,fs.mrt,fs.prepass,scene);
    rhi::PixelFormat cf[2]={kHDR,kLDR}; rhi::PipelineHandle sky=fullscreenPipeline("fs_sky",cf,fs.mrt?2:1,rhi::BlendMode::Opaque,true,fs.mrt);
    if(sky.valid()){ dev_.setPipeline(sky); curPipe_=sky; stats_.pipelineSwitches++; dev_.draw(3); stats_.drawCalls++; }
    if(fs.refrTex.valid()&&!fs.translucent.empty()){      // Stage 9.5 refraction: opaque scene + sky are final here -> copy them, then resume the same attachments for the translucent pass
      dev_.endRenderPass(); dev_.copyTexture(fs.sceneColor,fs.refrTex); stats_.refractionCopies++;
      rhi::RenderPassDesc p2=pd; p2.color[0].load=rhi::LoadAction::Load; if(fs.mrt) p2.color[1].load=rhi::LoadAction::Load; p2.depth.load=rhi::LoadAction::Load; p2.debugName="LightingWater";
      beginPass(p2); bindSceneGlobals(fs,&fs.fu,sizeof fs.fu); }
    drawBatches(fs,fs.translucent,PassKind::Main,fs.mrt,fs.prepass,scene);
    drawParticles(fs);
    dev_.endRenderPass(); }
  particleInst_.clear(); particleBatches_.clear(); computeJobs_.clear();
  stats_.translucent=0; for(const Batch& b:fs.translucent) stats_.translucent+=b.count;

  NX_PHASE(phaseTimer,"render.post");
  // ---- 11. post-processing ----
  fs.color=fs.sceneColor;
  RendererPostContext ctx(*this,fs);
  post_.run(PostStage::HDR,ctx);
  rhi::TextureHandle bloomTex=fs.bloom.valid()?fs.bloom:textures_.gpu(textures_.defaultTexture(TextureUsage::Data));
  const bool fxaa=s.antiAliasing==AntiAliasing::FXAA;
  bool ldrEffects=false; for(auto& e:post_.effects()) if(e->stage()==PostStage::LDR&&e->enabled(s)) ldrEffects=true;
  ToneMapParams tp{}; tp.exposure=lighting::exposureFromEV100(s.color.exposureEV100)*std::exp2(s.color.exposureCompensation);
  tp.brightness=s.color.brightness; tp.contrast=s.color.contrast; tp.saturation=s.color.saturation; tp.gamma=std::max(.1f,s.color.gamma);
  tp.vignette=s.color.vignette; tp.bloomIntensity=fs.bloom.valid()?s.bloom.intensity:0.f; tp.toneMapper=(uint32_t)s.color.toneMapper;
  Vec3 wb=post::whiteBalance(s.color.temperature,s.color.tint); set4(tp.whiteBalance,wb.x,wb.y,wb.z,1);
  set4(tp.colorFilter,s.color.colorFilter.x,s.color.colorFilter.y,s.color.colorFilter.z,1);
  tp.texel[0]=1.f/fs.rw; tp.texel[1]=1.f/fs.rh; tp.texel[2]=1.f/w_; tp.texel[3]=1.f/h_;
  rhi::PipelineHandle finalPipe; const rhi::PixelFormat drawableFmt=rhi::PixelFormat::Drawable;
  if(fxaa||ldrEffects){
    rhi::TextureHandle ldr=rt("LDR",fs.rw,fs.rh,kLDR); tp.outputLinear=0; tp.writeLuma=1;
    fullscreenPass("ToneMap","fs_tonemap",ldr,0,0,{fs.color,bloomTex},&tp,sizeof tp);
    fs.color=ldr; ctx.stage=PostStage::LDR; post_.run(PostStage::LDR,ctx);
    FXAAParams fp{}; fp.texel[0]=1.f/fs.rw; fp.texel[1]=1.f/fs.rh; fp.texel[2]=1.f/w_; fp.texel[3]=1.f/h_;
    switch(s.aaQuality){ case AaQuality::Low: fp.subpix=.5f; fp.edgeThreshold=.25f; fp.edgeThresholdMin=.125f; break;
      case AaQuality::Medium: fp.subpix=.75f; fp.edgeThreshold=.166f; fp.edgeThresholdMin=.0833f; break;
      case AaQuality::High: fp.subpix=1.f; fp.edgeThreshold=.125f; fp.edgeThresholdMin=.0625f; break; }
    finalPipe=fullscreenPipeline(fxaa?"fs_fxaa":"fs_present",&drawableFmt,1,rhi::BlendMode::Opaque,false);
    rhi::RenderPassDesc pd; pd.toDrawable=true; pd.drawableDepth=false; pd.debugName=fxaa?"FXAA":"Present";
    beginPass(pd);
    if(finalPipe.valid()){ dev_.setPipeline(finalPipe); dev_.setFragmentBytes(&fp,sizeof fp,0); dev_.setFragmentTexture(fs.color,0);
      dev_.setFragmentSampler(clampSampler_,0); dev_.draw(3); stats_.drawCalls++; }
    dev_.endRenderPass();
  } else {
    tp.outputLinear=1; tp.writeLuma=0;
    finalPipe=fullscreenPipeline("fs_tonemap",&drawableFmt,1,rhi::BlendMode::Opaque,false);
    rhi::RenderPassDesc pd; pd.toDrawable=true; pd.drawableDepth=false; pd.debugName="ToneMap";
    beginPass(pd);
    if(finalPipe.valid()){ dev_.setPipeline(finalPipe); dev_.setFragmentBytes(&tp,sizeof tp,0); dev_.setFragmentBytes(&curFrame_,sizeof curFrame_,kBufFrame);
      dev_.setFragmentTexture(fs.color,0); dev_.setFragmentTexture(bloomTex,1); dev_.setFragmentSampler(clampSampler_,0); dev_.setFragmentSampler(clampSampler_,1);
      dev_.draw(3); stats_.drawCalls++; }
    dev_.endRenderPass();
  }
  if(debugDraw_&&debugDraw_->count()) drawDebugOverlay(fs.vp,w_,h_);
  dev_.endFrame();
  prevViewProj_=fs.vp; havePrev_=true; frame_++;
  stats_.renderTargetBytes=targets_.bytes();
  stats_.textureBytes=textures_.stats().gpuBytes; stats_.meshBytes=memory_.used(MemCategory::Meshes); stats_.memoryPressure=memory_.pressure(); stats_.streamedTextures=textures_.streamingStats().streamedTextures;
  stats_.textureUpgrades=textures_.streamingStats().upgrades; stats_.textureDowngrades=textures_.streamingStats().downgrades;
  { const TextureStats& ts=textures_.stats(); stats_.textureSavedBytes=ts.uncompressedEquivalentBytes>ts.gpuBytes?ts.uncompressedEquivalentBytes-ts.gpuBytes:0; }
  return stats_;
}
}
