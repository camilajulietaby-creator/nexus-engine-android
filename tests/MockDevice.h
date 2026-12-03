#pragma once
// Recording mock of rhi::IRenderDevice: validates call order and arguments the way the Metal validation layer would
// (pipeline formats vs pass attachments, sampling a texture that is a current attachment, viewport bounds, buffer
// offsets/sizes, instance ranges), keeps CPU copies of buffers and texture metadata. Does NOT execute shaders.
#include "../engine/rhi/RHI.h"
#include <cstdio>
#include <algorithm>
#include <cstring>
#include <functional>
#include <map>
#include <string>
#include <vector>
extern int fails;
#define CHECK(c) do{ if(!(c)){ std::printf("FAIL %s:%d: %s\n",__FILE__,__LINE__,#c); fails++; } }while(0)

struct MockDevice : nx::rhi::IRenderDevice {
  struct Tex { nx::rhi::TextureDesc desc; size_t bytes=0; std::vector<uint8_t> level0; };
  struct Pipe { nx::rhi::PipelineDesc desc; std::string fs, vs; };
  struct PassRec { std::string name; uint32_t colorCount=0; bool toDrawable=false; int draws=0, instancedDraws=0, pipelineSets=0; uint32_t w=0,h=0;
                   std::vector<uint32_t> drawPipes; bool frontCW=false, loadDrawable=false; };
  uint32_t next=1, framesInFlight=3, anisotropy=16; bool gpuSkinning=true; int skinnedDraws=0;
  int draws=0,passes=0,frames=0,pipelineSets=0,texBinds=0,bufferUpdates=0,fullscreenDraws=0,instancedDraws=0,mipGenerations=0;
  bool inPass=false,inFrame=false,pipeSet=false;
  uint32_t rw=0,rh=0; size_t badIndexCounts=0, liveBytes=0; float gpuMs=0;
  std::map<uint32_t,std::vector<uint8_t>> buffers; std::map<uint32_t,Tex> textures; std::map<uint32_t,Pipe> pipes; std::map<uint32_t,nx::rhi::SamplerDesc> samplers;
  std::vector<uint32_t> pipelineOrder;                       // pipeline id per draw
  std::vector<PassRec> passLog;
  // compute (Stage 9.4): validates the encoder protocol and EXECUTES kernels registered by name (CPU reference implementations), so GPU systems run end to end in tests.
  struct ComputeBinding { uint32_t buffer=0; size_t offset=0; };
  struct ComputeCall { std::map<uint32_t,ComputeBinding> buffers; std::map<uint32_t,std::vector<uint8_t>> bytes; uint32_t threads=0; };
  bool compressedSupported=true; bool computeSupported=false; bool inCompute=false; uint32_t curCompute=0; int dispatches=0, computePasses=0; std::map<uint32_t,std::string> computePipes; std::map<std::string,std::function<void(MockDevice&,const ComputeCall&)>> kernels;
  ComputeCall cc; bool computeSet=false;
  uint32_t curPipe=0; nx::rhi::RenderPassDesc curPass; uint32_t passW=0,passH=0; std::map<uint32_t,std::pair<uint32_t,size_t>> vtxBufs;   // slot -> (buffer, offset)
  const char* backendName()const override{ return "Mock"; }
  nx::rhi::DeviceCaps caps()const override{ nx::rhi::DeviceCaps c; c.maxAnisotropy=anisotropy; c.framesInFlight=framesInFlight; c.maxTextureSize=8192; c.gpuSkinning=gpuSkinning; c.compute=computeSupported; c.etc2=compressedSupported; c.astc=compressedSupported; return c; }
  size_t allocatedBytes()const override{ return liveBytes; }
  float lastGpuFrameMs()const override{ return gpuMs; }
  nx::rhi::BufferHandle createBuffer(const nx::rhi::BufferDesc& d) override{
    CHECK(d.size>0&&d.initialData); nx::rhi::BufferHandle h; h.id=next++;
    auto& b=buffers[h.id]; b.assign((const uint8_t*)d.initialData,(const uint8_t*)d.initialData+d.size); liveBytes+=d.size; return h; }
  nx::rhi::TextureHandle createTexture(const nx::rhi::TextureDesc& d) override{
    CHECK(d.width>0&&d.height>0&&d.mipLevels>=1&&(d.initialData||d.mips||d.renderTarget));
    CHECK(d.format!=nx::rhi::PixelFormat::Invalid&&d.format!=nx::rhi::PixelFormat::Drawable);
    if(d.type==nx::rhi::TextureType::Cube) CHECK(d.width==d.height&&d.renderTarget);
    nx::rhi::TextureHandle h; h.id=next++; Tex t; t.desc=d; t.desc.mips=nullptr; t.desc.initialData=nullptr; t.desc.debugName=nullptr;
    uint32_t w=d.width,hh=d.height;
    for(uint32_t l=0;l<d.mipLevels;l++){
      if(d.mips){ CHECK(d.mips[l].data!=nullptr); CHECK(d.mips[l].bytesPerRow==0||d.mips[l].bytesPerRow>=nx::rhi::levelRowBytes(d.format,w)); }
      if(nx::rhi::isCompressed(d.format)) CHECK(compressedSupported);                                  // creating a compressed texture on a device without support is a bug in the caller
      t.bytes+=nx::rhi::levelBytes(d.format,w,hh); w=w>1?w/2:1; hh=hh>1?hh/2:1; }
    if(d.type==nx::rhi::TextureType::Cube) t.bytes*=6;
    if(!d.renderTarget){ const void* l0=d.mips?d.mips[0].data:d.initialData; t.level0.assign((const uint8_t*)l0,(const uint8_t*)l0+nx::rhi::levelBytes(d.format,d.width,d.height)); }
    liveBytes+=t.bytes; textures[h.id]=std::move(t); return h; }
  nx::rhi::SamplerHandle createSampler(const nx::rhi::SamplerDesc& d) override{ nx::rhi::SamplerHandle h; h.id=next++; samplers[h.id]=d; return h; }
  nx::rhi::PipelineHandle createPipeline(const nx::rhi::PipelineDesc& d) override{
    CHECK(d.vertexFunction&&d.colorCount<=nx::rhi::kMaxColorAttachments);
    CHECK(d.fragmentFunction||d.colorCount==0);                // depth-only pipelines have no colour outputs
    for(uint32_t i=0;i<d.colorCount;i++) CHECK(d.colorFormats[i]!=nx::rhi::PixelFormat::Invalid&&!nx::rhi::isDepthFormat(d.colorFormats[i]));
    if(d.depthTest||d.depthWrite) CHECK(nx::rhi::isDepthFormat(d.depthFormat));
    nx::rhi::PipelineHandle h; h.id=next++; pipes[h.id]={d,d.fragmentFunction?d.fragmentFunction:"",d.vertexFunction}; return h; }
  void destroy(nx::rhi::Handle h) override{
    if(auto it=buffers.find(h.id); it!=buffers.end()){ liveBytes-=it->second.size(); buffers.erase(it); }
    if(auto it=textures.find(h.id); it!=textures.end()){ liveBytes-=it->second.bytes; textures.erase(it); }
    samplers.erase(h.id); pipes.erase(h.id); }
  void updateBuffer(nx::rhi::BufferHandle h,size_t off,const void* data,size_t size) override{
    auto it=buffers.find(h.id); CHECK(it!=buffers.end()); if(it==buffers.end()) return;
    CHECK(off+size<=it->second.size()); if(off+size>it->second.size()) return;
    CHECK(inFrame&&!inPass);                                  // ring-buffer writes only after beginFrame, outside encoders
    std::memcpy(it->second.data()+off,data,size); bufferUpdates++; }
  void resize(uint32_t w,uint32_t h) override{ rw=w; rh=h; }
  void beginFrame() override{ CHECK(!inFrame); inFrame=true; frames++; }
  bool isAttachment(uint32_t id)const{
    if(curPass.toDrawable) return false;
    for(uint32_t i=0;i<curPass.colorCount;i++) if(curPass.color[i].texture.id==id) return true;
    return curPass.depth.texture.id==id; }
  void beginRenderPass(const nx::rhi::RenderPassDesc& d) override{
    CHECK(inFrame&&!inPass&&!inCompute); inPass=true; passes++; pipeSet=false; curPass=d; vtxBufs.clear();
    PassRec r; r.name=d.debugName?d.debugName:"?"; r.toDrawable=d.toDrawable; r.loadDrawable=d.loadDrawable; r.colorCount=d.toDrawable?1:d.colorCount;
    if(d.toDrawable){ passW=rw; passH=rh; }
    else {
      CHECK(d.colorCount>0||d.depth.texture.valid());
      passW=0; passH=0;
      auto check=[&](const nx::rhi::AttachmentDesc& a,bool depth){
        auto it=textures.find(a.texture.id); CHECK(it!=textures.end()); if(it==textures.end()) return;
        const auto& td=it->second.desc; CHECK(td.renderTarget); CHECK(nx::rhi::isDepthFormat(td.format)==depth); CHECK(a.level<td.mipLevels);
        CHECK(a.slice<(td.type==nx::rhi::TextureType::Cube?6u:1u));
        uint32_t w=std::max(1u,td.width>>a.level), h=std::max(1u,td.height>>a.level);
        if(!passW){ passW=w; passH=h; } else CHECK(w==passW&&h==passH); };                  // all attachments one size
      for(uint32_t i=0;i<d.colorCount;i++) check(d.color[i],false);
      if(d.depth.texture.valid()) check(d.depth,true);
    }
    r.w=passW; r.h=passH; r.frontCW=d.frontFaceClockwise; passLog.push_back(r); }
  void setPipeline(nx::rhi::PipelineHandle h) override{
    CHECK(inPass&&pipes.count(h.id)); if(!pipes.count(h.id)) return;
    const auto& pd=pipes[h.id].desc;
    // pipeline attachment formats must match the pass (Metal validation error otherwise)
    if(curPass.toDrawable){ CHECK(pd.colorCount==1&&pd.colorFormats[0]==nx::rhi::PixelFormat::Drawable);
      CHECK(curPass.drawableDepth?pd.depthFormat==nx::rhi::PixelFormat::Depth32Float:pd.depthFormat==nx::rhi::PixelFormat::Invalid); }
    else { CHECK(pd.colorCount==curPass.colorCount);
      for(uint32_t i=0;i<pd.colorCount&&i<curPass.colorCount;i++) CHECK(textures.count(curPass.color[i].texture.id)&&textures[curPass.color[i].texture.id].desc.format==pd.colorFormats[i]);
      CHECK(curPass.depth.texture.valid()?pd.depthFormat==nx::rhi::PixelFormat::Depth32Float:pd.depthFormat==nx::rhi::PixelFormat::Invalid); }
    pipeSet=true; curPipe=h.id; pipelineSets++; passLog.back().pipelineSets++; }
  void setViewport(const nx::rhi::Viewport& v) override{ CHECK(inPass&&v.x>=0&&v.y>=0&&v.width>0&&v.height>0&&v.x+v.width<=passW&&v.y+v.height<=passH); }
  void setDepthBias(float c,float s,float) override{ CHECK(inPass&&c>=0&&s>=0); }
  void setVertexBuffer(nx::rhi::BufferHandle h,uint32_t slot) override{ CHECK(inPass&&buffers.count(h.id)); vtxBufs[slot]={h.id,0}; }
  void setVertexBufferOffset(nx::rhi::BufferHandle h,size_t off,uint32_t slot) override{ CHECK(inPass&&buffers.count(h.id)&&off%256==0&&off<buffers[h.id].size()); vtxBufs[slot]={h.id,off}; }
  void setVertexBytes(const void* d,size_t n,uint32_t) override{ CHECK(inPass&&d&&n>0&&n<=4096); }
  void setFragmentBytes(const void* d,size_t n,uint32_t) override{ CHECK(inPass&&d&&n>0&&n<=4096); }
  void setFragmentBuffer(nx::rhi::BufferHandle h,size_t off,uint32_t) override{ CHECK(inPass&&buffers.count(h.id)&&off%256==0&&off<buffers[h.id].size()); }
  void setFragmentTexture(nx::rhi::TextureHandle h,uint32_t slot) override{
    CHECK(inPass&&textures.count(h.id)&&slot<16); CHECK(!isAttachment(h.id)); texBinds++; }   // read/write hazard
  void setFragmentSampler(nx::rhi::SamplerHandle h,uint32_t) override{ CHECK(inPass&&samplers.count(h.id)); }
  void drawIndexed(nx::rhi::BufferHandle ib,uint32_t n,bool,uint32_t instances,uint32_t base) override{
    CHECK(inPass&&pipeSet&&buffers.count(ib.id)&&instances>=1);
    const bool skinned=pipes[curPipe].desc.vertexLayout==nx::rhi::VertexLayout::MeshSkinned;
    CHECK((pipes[curPipe].desc.vertexLayout==nx::rhi::VertexLayout::Mesh||skinned)&&vtxBufs.count(0));
    if(vtxBufs.count(2)){ auto [buf,off]=vtxBufs[2]; CHECK(off+(size_t)(base+instances)*160<=buffers[buf].size()); }   // InstanceGPU range in bounds
    if(skinned){                                         // skin stream sized for the vertex stream, bone palette bound, every instance's palette inside the bone buffer
      CHECK(vtxBufs.count(8)&&vtxBufs.count(9)&&vtxBufs.count(2)); skinnedDraws++;
      if(vtxBufs.count(8)&&vtxBufs.count(0)) CHECK(buffers[vtxBufs[8].first].size()/24==buffers[vtxBufs[0].first].size()/56);
      if(vtxBufs.count(9)&&vtxBufs.count(2)){ auto [ib2,io]=vtxBufs[2]; size_t boneMats=buffers[vtxBufs[9].first].size()/64;
        for(uint32_t k=0;k<instances;k++){ uint32_t meta3=0; std::memcpy(&meta3,&buffers[ib2][io+(size_t)(base+k)*160+128+12],4); CHECK(meta3&1u); CHECK((size_t)(meta3>>8)<boneMats); } } }
    else if(vtxBufs.count(2)){ auto [ib2,io]=vtxBufs[2]; for(uint32_t k=0;k<instances;k++){ uint32_t meta3=0; std::memcpy(&meta3,&buffers[ib2][io+(size_t)(base+k)*160+128+12],4); CHECK((meta3&1u)==0); } }   // static pipeline never reads palettes
    if(n%3) badIndexCounts++; draws++; if(instances>1){ instancedDraws++; passLog.back().instancedDraws++; }
    pipelineOrder.push_back(curPipe); passLog.back().draws++; passLog.back().drawPipes.push_back(curPipe); }
  void draw(uint32_t vertexCount,uint32_t instances) override{
    CHECK(inPass&&pipeSet&&vertexCount>0&&instances>=1); CHECK(pipes[curPipe].desc.vertexLayout==nx::rhi::VertexLayout::None);
    fullscreenDraws++; passLog.back().draws++; }
  void endRenderPass() override{ CHECK(inPass); inPass=false; curPass=nx::rhi::RenderPassDesc{}; }
  nx::rhi::ComputePipelineHandle createComputePipeline(const ComputePipelineDesc& d) override{ CHECK(computeSupported&&d.function&&*d.function); nx::rhi::ComputePipelineHandle h; if(!computeSupported) return h; h.id=next++; computePipes[h.id]=d.function; return h; }
  void beginComputePass(const char*) override{ CHECK(computeSupported&&inFrame&&!inPass&&!inCompute); inCompute=true; computeSet=false; cc=ComputeCall{}; computePasses++; }
  void setComputePipeline(nx::rhi::ComputePipelineHandle h) override{ CHECK(inCompute&&computePipes.count(h.id)); if(!computePipes.count(h.id)) return; curCompute=h.id; computeSet=true; cc=ComputeCall{}; }
  void setComputeBuffer(nx::rhi::BufferHandle h,size_t off,uint32_t slot) override{ CHECK(inCompute&&buffers.count(h.id)&&off%256==0&&off<buffers[h.id].size()&&slot<16); cc.buffers[slot]={h.id,off}; }
  void setComputeBytes(const void* d,size_t n,uint32_t slot) override{ CHECK(inCompute&&d&&n>0&&n<=4096&&slot<16); if(d&&n) cc.bytes[slot].assign((const uint8_t*)d,(const uint8_t*)d+n); }
  void dispatchThreads(uint32_t x,uint32_t y,uint32_t z,uint32_t g) override{
    CHECK(inCompute&&computeSet&&x>0&&y>0&&z>0&&g>0&&g<=1024); if(!inCompute||!computeSet) return; dispatches++; cc.threads=x*y*z; auto it=kernels.find(computePipes[curCompute]); CHECK(it!=kernels.end()); if(it!=kernels.end()) it->second(*this,cc); }
  void endComputePass() override{ CHECK(inCompute); inCompute=false; }
  int copies=0;
  void copyTexture(nx::rhi::TextureHandle s,nx::rhi::TextureHandle d) override{ CHECK(inFrame&&!inPass&&!inCompute&&textures.count(s.id)&&textures.count(d.id)&&s.id!=d.id); if(textures.count(s.id)&&textures.count(d.id)){ const auto& a=textures[s.id].desc; const auto& b=textures[d.id].desc;
    CHECK(a.width==b.width&&a.height==b.height&&a.format==b.format&&a.renderTarget&&b.renderTarget); } copies++; }
  void generateMipmaps(nx::rhi::TextureHandle h) override{ CHECK(inFrame&&!inPass&&textures.count(h.id)&&textures[h.id].desc.renderTarget); mipGenerations++; }
  void endFrame() override{ CHECK(inFrame&&!inPass&&!inCompute); inFrame=false; }
  int passCount(const std::string& name)const{ int n=0; for(auto& p:passLog) if(p.name==name) n++; return n; }
  const PassRec* lastPass(const std::string& name)const{ for(auto it=passLog.rbegin();it!=passLog.rend();++it) if(it->name==name) return &*it; return nullptr; }
};
