#include "Material.h"
#include <cmath>
#include <cstring>
#include <algorithm>
namespace nx {
namespace {
constexpr float kInf=1e9f;
const std::vector<MaterialParameterInfo> kParams={
  {"BaseColor",        ParamType::Vector, 0,3, 0.f,1.f,   {1.f,1.f,1.f}},
  {"Opacity",          ParamType::Scalar, 3,1, 0.f,1.f,   {1.f}},
  {"EmissiveColor",    ParamType::Vector, 4,3, 0.f,kInf,  {1.f,1.f,1.f}},
  {"EmissiveIntensity",ParamType::Scalar, 7,1, 0.f,kInf,  {0.f}},
  {"Metallic",         ParamType::Scalar, 8,1, 0.f,1.f,   {0.f}},
  {"Roughness",        ParamType::Scalar, 9,1, 0.f,1.f,   {0.5f}},
  {"Specular",         ParamType::Scalar,10,1, 0.f,1.f,   {0.5f}},   // F0 = 0.08*Specular for dielectrics (0.5 -> 4%)
  {"NormalStrength",   ParamType::Scalar,11,1, 0.f,8.f,   {1.f}},
  {"AOStrength",       ParamType::Scalar,12,1, 0.f,1.f,   {1.f}},
  {"OpacityMaskClip",  ParamType::Scalar,13,1, 0.f,1.f,   {0.3333f}},
  {"UVTiling",         ParamType::Vector,16,2,-kInf,kInf, {1.f,1.f}},
  {"UVOffset",         ParamType::Vector,18,2,-kInf,kInf, {0.f,0.f}},
};
int paramIndex(std::string_view n){ for(size_t i=0;i<kParams.size();i++) if(n==kParams[i].name) return (int)i; return -1; }
const uint32_t kAllParams=(1u<<kParams.size())-1;
float srgbToLinear(float c){ return c<=.04045f?c/12.92f:std::pow((c+.055f)/1.055f,2.4f); }
}
const std::vector<MaterialParameterInfo>& materialParameters(){ return kParams; }
const MaterialParameterInfo* findMaterialParameter(std::string_view n){ int i=paramIndex(n); return i<0?nullptr:&kParams[i]; }
TextureUsage usageFor(TextureSlot s){
  switch(s){ case TextureSlot::BaseColor: return TextureUsage::BaseColor; case TextureSlot::Normal: return TextureUsage::Normal;
    case TextureSlot::Metallic: return TextureUsage::Metallic; case TextureSlot::Roughness: return TextureUsage::Roughness;
    case TextureSlot::AmbientOcclusion: return TextureUsage::AmbientOcclusion; case TextureSlot::Emissive: return TextureUsage::Emissive; default: return TextureUsage::Data; }
}
const char* toString(TextureSlot s){
  static const char* n[]={"BaseColor","Normal","Metallic","Roughness","AmbientOcclusion","Emissive"}; return (uint32_t)s<kTextureSlotCount?n[(int)s]:"?";
}
const char* toString(BlendMode b){ return b==BlendMode::Opaque?"Opaque":(b==BlendMode::Masked?"Masked":"Translucent"); }

MaterialLibrary::MaterialLibrary(rhi::IRenderDevice& dev,TextureManager& tex,uint32_t cap):dev_(dev),tex_(tex){
  frames_=std::max(1u,dev_.caps().framesInFlight);
  ensureCapacity(std::max(1u,cap)-1);
  default_=createMaterial("M_Default");
  setColor(default_,"BaseColor",.8f,.8f,.8f);
}
MaterialLibrary::~MaterialLibrary(){
  for(Entry& e:entries_) if(e.used) for(uint32_t s=0;s<kTextureSlotCount;s++) if(e.textureOverride&(1u<<s)) tex_.release(e.textures[s]);
  for(rhi::BufferHandle b:buffers_) dev_.destroy(b);
}
MaterialLibrary::Entry* MaterialLibrary::get(MaterialHandle h){
  if(!h.valid()||h.index>=entries_.size()) return nullptr;
  Entry& e=entries_[h.index]; return (e.used&&e.gen==h.gen)?&e:nullptr;
}
const MaterialLibrary::Entry* MaterialLibrary::get(MaterialHandle h)const{ return const_cast<MaterialLibrary*>(this)->get(h); }
bool MaterialLibrary::alive(MaterialHandle h)const{ return get(h)!=nullptr; }
bool MaterialLibrary::isInstance(MaterialHandle h)const{ const Entry* e=get(h); return e&&e->parent.valid(); }
MaterialHandle MaterialLibrary::parent(MaterialHandle h)const{ const Entry* e=get(h); return e?e->parent:MaterialHandle{}; }
const std::string& MaterialLibrary::name(MaterialHandle h)const{ static const std::string none; const Entry* e=get(h); return e?e->name:none; }
MaterialHandle MaterialLibrary::find(const std::string& n)const{
  auto it=byName_.find(n); if(it==byName_.end()) return {}; return {it->second,entries_[it->second].gen};
}

void MaterialLibrary::ensureCapacity(uint32_t index){
  if(index<capacity_) return;
  uint32_t cap=std::max(index+1,capacity_?capacity_*2:64u);
  for(rhi::BufferHandle b:buffers_) dev_.destroy(b);           // in-flight frames keep their own reference (Metal retains)
  buffers_.clear();
  std::vector<uint8_t> zeros((size_t)cap*sizeof(MaterialGPU),0);
  for(uint32_t f=0;f<frames_;f++){ rhi::BufferDesc bd; bd.size=zeros.size(); bd.usage=rhi::BufferUsage::Storage; bd.initialData=zeros.data();
    bd.debugName="MaterialTable"; buffers_.push_back(dev_.createBuffer(bd)); }
  capacity_=cap; stats_.capacity=cap;
  for(uint32_t i=0;i<entries_.size();i++) if(entries_[i].used){       // new table: every live material must be rewritten
    if(!entries_[i].pendingUploads) pending_.push_back(i);
    entries_[i].pendingUploads=(uint8_t)frames_; }
}
uint32_t MaterialLibrary::allocate(const std::string& n){
  uint32_t idx; if(!free_.empty()){ idx=free_.back(); free_.pop_back(); } else { idx=(uint32_t)entries_.size(); entries_.emplace_back(); }
  Entry& e=entries_[idx]; uint32_t g=e.gen+1; e=Entry{}; e.gen=g; e.used=true; e.name=n; e.dirty=false;
  byName_[n]=idx; ensureCapacity(idx); markDirty(idx); return idx;
}
MaterialHandle MaterialLibrary::createMaterial(const std::string& n,BlendMode blend,bool twoSided,uint32_t switches){
  if(n.empty()||byName_.count(n)) return {};
  uint32_t idx=allocate(n); Entry& e=entries_[idx];
  for(const MaterialParameterInfo& p:kParams) for(uint32_t c=0;c<p.components;c++) e.values[p.offset+c]=p.defaultValue[c];
  e.valueOverride=kAllParams; e.blend=blend; e.twoSided=twoSided; e.switches=switches; e.propOverride=7;
  stats_.materials++; return {idx,e.gen};
}
MaterialHandle MaterialLibrary::createInstance(const std::string& n,MaterialHandle parentH){
  if(n.empty()||byName_.count(n)||!get(parentH)) return {};
  uint32_t idx=allocate(n);                                     // may reallocate entries_: re-fetch parent afterwards
  entries_[idx].parent=parentH; entries_[parentH.index].children.push_back(idx);
  stats_.instances++; return {idx,entries_[idx].gen};
}
bool MaterialLibrary::destroy(MaterialHandle h){
  Entry* e=get(h); if(!e||!e->children.empty()||h==default_) return false;
  for(uint32_t s=0;s<kTextureSlotCount;s++) if(e->textureOverride&(1u<<s)) tex_.release(e->textures[s]);
  if(Entry* p=get(e->parent)){ auto& c=p->children; c.erase(std::remove(c.begin(),c.end(),h.index),c.end()); stats_.instances--; }
  else stats_.materials--;
  byName_.erase(e->name);
  pending_.erase(std::remove(pending_.begin(),pending_.end(),h.index),pending_.end());
  dirty_.erase(std::remove(dirty_.begin(),dirty_.end(),h.index),dirty_.end());
  uint32_t g=e->gen; *e=Entry{}; e->gen=g; e->used=false; e->dirty=false; free_.push_back(h.index);
  return true;
}

void MaterialLibrary::markDirty(uint32_t i){
  Entry& e=entries_[i]; if(!e.dirty){ e.dirty=true; dirty_.push_back(i); }
  for(uint32_t c:e.children) markDirty(c);
}
void MaterialLibrary::resolve(uint32_t i){
  Entry& e=entries_[i]; if(!e.dirty) return;
  float vals[kMaterialValueCount]; TextureId raw[kTextureSlotCount]; BlendMode blend; bool twoSided; uint32_t sw; uint32_t uv1=0;
  if(e.parent.valid()){
    resolve(e.parent.index); const Entry& p=entries_[e.parent.index];
    std::memcpy(vals,&p.gpu,sizeof vals);
    for(uint32_t s=0;s<kTextureSlotCount;s++) raw[s]=p.rawTex[s];
    uv1=p.rawUV1;
    blend=p.rBlend; twoSided=p.rTwoSided; sw=p.rSwitches;
  } else { std::memset(vals,0,sizeof vals); blend=BlendMode::Opaque; twoSided=false; sw=0; }
  for(size_t k=0;k<kParams.size();k++) if(e.valueOverride&(1u<<k)) for(uint32_t c=0;c<kParams[k].components;c++) vals[kParams[k].offset+c]=e.values[kParams[k].offset+c];
  for(uint32_t s=0;s<kTextureSlotCount;s++) if(e.textureOverride&(1u<<s)){ raw[s]=e.textures[s]; uv1=(uv1&~(1u<<s))|(e.textureUV1&(1u<<s)); }
  if(e.propOverride&1) blend=e.blend;
  if(e.propOverride&2) twoSided=e.twoSided;
  if(e.propOverride&4) sw=e.switches;
  std::memcpy(&e.gpu,vals,sizeof vals);
  for(uint32_t s=0;s<kTextureSlotCount;s++){ e.rawTex[s]=raw[s]; e.resolvedTex[s]=tex_.alive(raw[s])?raw[s]:tex_.defaultTexture(usageFor((TextureSlot)s)); }
  e.rawUV1=uv1; uint32_t uvSets=uv1;
  const uint32_t mBit=1u<<(int)TextureSlot::Metallic, rBit=1u<<(int)TextureSlot::Roughness, aBit=1u<<(int)TextureSlot::AmbientOcclusion;
  if(sw&kSwitchPackedORM){ e.resolvedTex[(int)TextureSlot::Roughness]=e.resolvedTex[(int)TextureSlot::AmbientOcclusion]=e.resolvedTex[(int)TextureSlot::Metallic];
    uvSets=(uvSets&~(rBit|aBit))|((uvSets&mBit)?(rBit|aBit):0u); }
  else if(sw&kSwitchMetalRoughGB){ e.resolvedTex[(int)TextureSlot::Roughness]=e.resolvedTex[(int)TextureSlot::Metallic];
    uvSets=(uvSets&~rBit)|((uvSets&mBit)?rBit:0u); }
  uint32_t flags=sw&(kSwitchPackedORM|kSwitchNormalGreenDown|kSwitchUnlit);   // these switch bits coincide with GPU flag bits 0..2
  if((sw&kSwitchMetalRoughGB)&&!(sw&kSwitchPackedORM)) flags|=kGpuMetalRoughGB;
  if(sw&kSwitchSplat) flags|=kGpuSplat;
  else if(e.resolvedTex[(int)TextureSlot::Normal]!=tex_.defaultTexture(TextureUsage::Normal)) flags|=kGpuHasNormalMap;
  if(sw&kSwitchWater) flags|=kGpuWater;
  if(blend==BlendMode::Masked) flags|=kGpuMasked;
  if(blend==BlendMode::Translucent) flags|=kGpuTranslucent;
  if(twoSided) flags|=kGpuTwoSided;
  e.gpu.flags=flags; e.gpu.uvSets=uvSets; e.rBlend=blend; e.rTwoSided=twoSided; e.rSwitches=sw; e.dirty=false;
  if(!e.pendingUploads) pending_.push_back(i);
  e.pendingUploads=(uint8_t)frames_; stats_.resolvesLastFrame++;
}

bool MaterialLibrary::setVector(MaterialHandle h,std::string_view param,const float* v,uint32_t count){
  Entry* e=get(h); int k=paramIndex(param); if(!e||k<0||!v) return false;
  const MaterialParameterInfo& p=kParams[k]; if(count<p.components) return false;
  for(uint32_t c=0;c<p.components;c++) if(!std::isfinite(v[c])) return false;
  for(uint32_t c=0;c<p.components;c++) e->values[p.offset+c]=std::min(p.maxValue,std::max(p.minValue,v[c]));
  e->valueOverride|=1u<<k; markDirty(h.index); return true;
}
bool MaterialLibrary::setScalar(MaterialHandle h,std::string_view param,float v){
  const MaterialParameterInfo* p=findMaterialParameter(param); if(!p||p->components!=1) return false; return setVector(h,param,&v,1);
}
bool MaterialLibrary::setColorSRGB(MaterialHandle h,std::string_view param,float r,float g,float b){
  return setColor(h,param,srgbToLinear(r),srgbToLinear(g),srgbToLinear(b));
}
bool MaterialLibrary::clearOverride(MaterialHandle h,std::string_view param){
  Entry* e=get(h); int k=paramIndex(param); if(!e||k<0) return false;
  if(!e->parent.valid()){ const MaterialParameterInfo& p=kParams[k]; for(uint32_t c=0;c<p.components;c++) e->values[p.offset+c]=p.defaultValue[c]; }
  else e->valueOverride&=~(1u<<k);
  markDirty(h.index); return true;
}
bool MaterialLibrary::isOverridden(MaterialHandle h,std::string_view param)const{
  const Entry* e=get(h); int k=paramIndex(param); return e&&k>=0&&(e->valueOverride&(1u<<k));
}
bool MaterialLibrary::getVector(MaterialHandle h,std::string_view param,float* out,uint32_t count){
  Entry* e=get(h); int k=paramIndex(param); if(!e||k<0||count<kParams[k].components) return false;
  resolve(h.index); const float* vals=reinterpret_cast<const float*>(&e->gpu);
  for(uint32_t c=0;c<kParams[k].components;c++) out[c]=vals[kParams[k].offset+c];
  return true;
}
bool MaterialLibrary::getScalar(MaterialHandle h,std::string_view param,float& out){
  const MaterialParameterInfo* p=findMaterialParameter(param); if(!p||p->components!=1) return false; return getVector(h,param,&out,1);
}
bool MaterialLibrary::setTexture(MaterialHandle h,TextureSlot slot,TextureId t,uint32_t uvSet){
  Entry* e=get(h); uint32_t s=(uint32_t)slot; if(!e||s>=kTextureSlotCount||!tex_.alive(t)||uvSet>1) return false;
  e->textureUV1=(e->textureUV1&~(1u<<s))|(uvSet?(1u<<s):0u);
  tex_.addRef(t);
  if(e->textureOverride&(1u<<s)) tex_.release(e->textures[s]);
  e->textures[s]=t; e->textureOverride|=1u<<s; markDirty(h.index); return true;
}
bool MaterialLibrary::loadTexture(MaterialHandle h,TextureSlot slot,const std::string& path,std::string* err){
  if(!get(h)) return false;
  TextureId t=tex_.load(path,usageFor(slot),err); if(!t.valid()) return false;
  bool ok=setTexture(h,slot,t); tex_.release(t); return ok;
}
bool MaterialLibrary::clearTexture(MaterialHandle h,TextureSlot slot){
  Entry* e=get(h); uint32_t s=(uint32_t)slot; if(!e||s>=kTextureSlotCount) return false;
  if(e->textureOverride&(1u<<s)){ tex_.release(e->textures[s]); e->textures[s]={}; e->textureOverride&=~(1u<<s); e->textureUV1&=~(1u<<s); markDirty(h.index); }
  return true;
}
uint32_t MaterialLibrary::textureUVSet(MaterialHandle h,TextureSlot slot){
  Entry* e=get(h); if(!e||(uint32_t)slot>=kTextureSlotCount) return 0; resolve(h.index); return (e->gpu.uvSets>>(uint32_t)slot)&1u;
}
TextureId MaterialLibrary::texture(MaterialHandle h,TextureSlot slot){
  Entry* e=get(h); if(!e||(uint32_t)slot>=kTextureSlotCount) return {}; resolve(h.index); return e->resolvedTex[(int)slot];
}
bool MaterialLibrary::setBlendMode(MaterialHandle h,BlendMode b){ Entry* e=get(h); if(!e) return false; e->blend=b; e->propOverride|=1; markDirty(h.index); return true; }
bool MaterialLibrary::setTwoSided(MaterialHandle h,bool t){ Entry* e=get(h); if(!e) return false; e->twoSided=t; e->propOverride|=2; markDirty(h.index); return true; }
bool MaterialLibrary::setSwitches(MaterialHandle h,uint32_t s){ Entry* e=get(h); if(!e) return false; e->switches=s&kAllMaterialSwitches; e->propOverride|=4; markDirty(h.index); return true; }
BlendMode MaterialLibrary::blendMode(MaterialHandle h){ Entry* e=get(h); if(!e) return BlendMode::Opaque; resolve(h.index); return e->rBlend; }
bool MaterialLibrary::twoSided(MaterialHandle h){ Entry* e=get(h); if(!e) return false; resolve(h.index); return e->rTwoSided; }
const MaterialGPU& MaterialLibrary::gpuData(MaterialHandle h){
  static const MaterialGPU none{}; Entry* e=get(h); if(!e) return none; resolve(h.index); return e->gpu;
}

rhi::BufferHandle MaterialLibrary::prepareFrame(uint64_t frame){
  stats_.uploadsLastFrame=0; stats_.bytesUploadedLastFrame=0; stats_.resolvesLastFrame=0;
  for(uint32_t i:dirty_) if(entries_[i].used) resolve(i);
  dirty_.clear();
  const uint32_t ring=(uint32_t)(frame%frames_); rhi::BufferHandle buf=buffers_[ring];
  size_t keep=0;
  for(size_t k=0;k<pending_.size();k++){
    uint32_t i=pending_[k]; Entry& e=entries_[i]; if(!e.used||!e.pendingUploads) continue;
    dev_.updateBuffer(buf,(size_t)i*sizeof(MaterialGPU),&e.gpu,sizeof(MaterialGPU));
    stats_.uploadsLastFrame++; stats_.bytesUploadedLastFrame+=sizeof(MaterialGPU);
    if(--e.pendingUploads) pending_[keep++]=i;
  }
  pending_.resize(keep);
  return buf;
}
}
