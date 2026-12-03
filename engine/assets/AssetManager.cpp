#include "AssetManager.h"
#include "MeshOptimizer.h"
#include <algorithm>
#include <filesystem>
#include <map>
namespace nx {
const char* toString(AssetState s){ switch(s){ case AssetState::Loading: return "Loading"; case AssetState::Ready: return "Ready";
  case AssetState::Failed: return "Failed"; default: return "Invalid"; } }

std::string AssetManager::canonicalPath(const std::string& path){
  namespace fs=std::filesystem; std::error_code ec; fs::path p(path);
  fs::path c=fs::weakly_canonical(p,ec); if(ec||c.empty()) c=p.lexically_normal();
  return c.generic_string();
}
AssetManager::AssetManager(Renderer& r,const AssetManagerDesc& d):renderer_(r),desc_(d){
  if(desc_.maxFinalizePerUpdate==0) desc_.maxFinalizePerUpdate=1;
  if(desc_.backgroundThread) worker_=std::thread([this]{ workerLoop(); });
}
AssetManager::~AssetManager(){
  { std::lock_guard<std::mutex> l(mu_); stop_=true; jobs_.clear(); }
  cvJobs_.notify_all(); if(worker_.joinable()) worker_.join();
  for(Entry& e:entries_) if(e.used) unload(e);
}
AssetManager::Entry* AssetManager::entry(ModelHandle h){
  if(!h.valid()||h.index>=entries_.size()) return nullptr;
  Entry& e=entries_[h.index]; return (e.used&&e.gen==h.gen)?&e:nullptr;
}
const AssetManager::Entry* AssetManager::entry(ModelHandle h)const{ return const_cast<AssetManager*>(this)->entry(h); }
AssetState AssetManager::state(ModelHandle h)const{ const Entry* e=entry(h); return e?e->st:AssetState::Invalid; }
const std::string& AssetManager::error(ModelHandle h)const{ static const std::string none; const Entry* e=entry(h); return e?e->error:none; }
const ModelAsset* AssetManager::get(ModelHandle h)const{ const Entry* e=entry(h); return (e&&e->st==AssetState::Ready)?&e->asset:nullptr; }
uint32_t AssetManager::refCount(ModelHandle h)const{ const Entry* e=entry(h); return e?e->refs:0; }
void AssetManager::addRef(ModelHandle h){ if(Entry* e=entry(h)) e->refs++; }
void AssetManager::release(ModelHandle h){ Entry* e=entry(h); if(e&&e->refs) e->refs--; }
ModelHandle AssetManager::find(const std::string& path)const{
  auto it=byKey_.find(canonicalPath(path)); if(it==byKey_.end()) return {}; return {it->second,entries_[it->second].gen};
}
AssetStats AssetManager::stats()const{
  AssetStats s=stats_; s.ready=s.loading=s.failed=0; s.meshBytes=0;
  for(const Entry& e:entries_){ if(!e.used) continue;
    if(e.st==AssetState::Ready){ s.ready++; s.meshBytes+=e.asset.meshBytes; } else if(e.st==AssetState::Loading) s.loading++; else if(e.st==AssetState::Failed) s.failed++; }
  return s;
}

ModelHandle AssetManager::acquire(const std::string& key,bool& created){
  stats_.requests++;
  auto it=byKey_.find(key);
  if(it!=byKey_.end()){ Entry& e=entries_[it->second]; e.refs++; created=false; stats_.cacheHits++; return {it->second,e.gen}; }
  uint32_t i; if(!free_.empty()){ i=free_.back(); free_.pop_back(); } else { i=(uint32_t)entries_.size(); entries_.emplace_back(); }
  Entry& e=entries_[i]; uint32_t g=e.gen+1; e=Entry{}; e.gen=g; e.used=true; e.key=key; e.refs=1; e.st=AssetState::Loading;
  byKey_[key]=i; created=true; return {i,g};
}
void AssetManager::importNow(const std::string& path,Result& r){
  r.ok=importModel(path,r.data,&r.error,desc_.import);           // parse + image decode; no GPU / shared state touched
}
void AssetManager::workerLoop(){
  for(;;){
    Job job;
    { std::unique_lock<std::mutex> l(mu_); cvJobs_.wait(l,[&]{ return stop_||!jobs_.empty(); });
      if(stop_) return;
      job=std::move(jobs_.front()); jobs_.pop_front(); }
    Result r; r.index=job.index; r.gen=job.gen; importNow(job.path,r);
    { std::lock_guard<std::mutex> l(mu_); if(stop_) return; done_.push_back(std::move(r)); }
    cvDone_.notify_all();
  }
}

ModelHandle AssetManager::loadModel(const std::string& path,std::string* err){
  bool created=false; ModelHandle h=acquire(canonicalPath(path),created); Entry* e=entry(h);
  if(!created&&e->st==AssetState::Loading) waitFor(h);
  else if(created||e->st==AssetState::Failed){
    e->st=AssetState::Loading; e->error.clear(); stats_.importsStarted++;
    Result r; r.index=h.index; r.gen=h.gen; importNow(e->key,r); finalize(r);
  }
  e=entry(h);
  if(err) *err= e&&e->st==AssetState::Failed?e->error:std::string();
  return h;
}
ModelHandle AssetManager::loadModelAsync(const std::string& path){
  bool created=false; ModelHandle h=acquire(canonicalPath(path),created); Entry* e=entry(h);
  if(!created&&e->st!=AssetState::Failed) return h;                // Ready or already Loading: shared
  e->st=AssetState::Loading; e->error.clear(); stats_.importsStarted++; inFlight_++;
  if(desc_.backgroundThread){ { std::lock_guard<std::mutex> l(mu_); jobs_.push_back({h.index,h.gen,e->key}); } cvJobs_.notify_one(); }
  else { Result r; r.index=h.index; r.gen=h.gen; importNow(e->key,r);   // no thread available: import now, finalize on update()
         std::lock_guard<std::mutex> l(mu_); done_.push_back(std::move(r)); }
  return h;
}
size_t AssetManager::update(){
  size_t n=0;
  while(n<desc_.maxFinalizePerUpdate){
    Result r; { std::lock_guard<std::mutex> l(mu_); if(done_.empty()) break; r=std::move(done_.front()); done_.pop_front(); }
    if(inFlight_) inFlight_--;
    finalize(r); n++;
  }
  return n;
}
bool AssetManager::waitFor(ModelHandle h,std::chrono::milliseconds timeout){
  auto deadline=std::chrono::steady_clock::now()+timeout;
  while(state(h)==AssetState::Loading){
    if(update()) continue;
    std::unique_lock<std::mutex> l(mu_);
    if(!cvDone_.wait_until(l,deadline,[&]{ return !done_.empty()||stop_; })) return false;
  }
  return true;
}
bool AssetManager::waitIdle(std::chrono::milliseconds timeout){
  auto deadline=std::chrono::steady_clock::now()+timeout;
  while(inFlight_){
    if(update()) continue;
    std::unique_lock<std::mutex> l(mu_);
    if(!cvDone_.wait_until(l,deadline,[&]{ return !done_.empty()||stop_; })) return false;
  }
  return true;
}

void AssetManager::finalize(Result& r){
  if(r.index>=entries_.size()) return;
  Entry& e=entries_[r.index];
  if(!e.used||e.gen!=r.gen||e.st!=AssetState::Loading) return;   // slot reused meanwhile: drop the stale result
  if(!r.ok){ e.st=AssetState::Failed; e.error=r.error; stats_.importsFailed++; return; }
  std::string err;
  if(upload(e,std::move(r.data),err)){ e.st=AssetState::Ready; stats_.importsSucceeded++; }
  else { unload(e); e.used=true; e.st=AssetState::Failed; e.error=e.key+": "+err; stats_.importsFailed++; }
}

MaterialHandle AssetManager::masterMaterial(){
  MaterialLibrary& ml=renderer_.materials(); MaterialHandle m=ml.find("M_ImportedPBR");
  return m.valid()?m:ml.createMaterial("M_ImportedPBR");
}

bool AssetManager::upload(Entry& e,ModelData&& data,std::string& err){
  ModelAsset& a=e.asset; a=ModelAsset{}; a.key=e.key;
  MaterialLibrary& ml=renderer_.materials(); TextureManager& tm=renderer_.textures();
  MaterialHandle master=masterMaterial(); if(!master.valid()){ err="cannot create master material"; return false; }
  const std::string prefix="MI_"+std::to_string(++serial_)+":"+data.name;
  std::map<std::pair<int,int>,TextureId> held;                    // (image, usage) -> texture (+1 ref held during upload)
  auto texture=[&](const ModelTextureRef& r,TextureUsage u)->TextureId{
    if(!r.valid()||r.image>=(int)data.images.size()) return {};
    auto k=std::make_pair(r.image,(int)u); auto it=held.find(k); if(it!=held.end()) return it->second;
    const ModelImage& im=data.images[r.image];
    // external files are shared across models by canonical path; embedded images are owned by this model
    std::string key=im.embedded()?e.key+"#image"+std::to_string(r.image):canonicalPath(im.path);
    TextureId t;
    if(!im.decoded.empty()) t=tm.create(key,im.decoded,u);
    else if((t=tm.find(key,u)).valid()) tm.addRef(t);
    if(!t.valid()) return {};
    held[k]=t; if(std::find(a.textures.begin(),a.textures.end(),t)==a.textures.end()) a.textures.push_back(t);
    return t;
  };
  auto bind=[&](MaterialHandle m,TextureSlot s,const ModelTextureRef& r,TextureUsage u){
    TextureId t=texture(r,u); if(t.valid()) ml.setTexture(m,s,t,r.texCoord>1?0:r.texCoord); };
  auto releaseHeld=[&]{ for(auto& kv:held) tm.release(kv.second); held.clear(); };

  for(size_t i=0;i<data.materials.size();i++){
    const ModelMaterial& mm=data.materials[i];
    MaterialHandle m=ml.createInstance(prefix+":"+std::to_string(i)+":"+mm.name,master);
    if(!m.valid()){ releaseHeld(); err="cannot create material instance "+std::to_string(i); return false; }
    a.materials.push_back(m);
    ml.setColor(m,"BaseColor",mm.baseColor[0],mm.baseColor[1],mm.baseColor[2]); ml.setScalar(m,"Opacity",mm.baseColor[3]);
    ml.setScalar(m,"Metallic",mm.metallic); ml.setScalar(m,"Roughness",mm.roughness); ml.setScalar(m,"Specular",mm.specular);
    ml.setColor(m,"EmissiveColor",mm.emissive[0],mm.emissive[1],mm.emissive[2]); ml.setScalar(m,"EmissiveIntensity",mm.emissiveStrength);
    ml.setScalar(m,"NormalStrength",mm.normalScale); ml.setScalar(m,"AOStrength",mm.occlusionStrength);
    ml.setScalar(m,"OpacityMaskClip",mm.alphaCutoff);
    ml.setBlendMode(m,mm.alphaMode==ModelAlphaMode::Mask?BlendMode::Masked:(mm.alphaMode==ModelAlphaMode::Blend?BlendMode::Translucent:BlendMode::Opaque));
    ml.setTwoSided(m,mm.doubleSided);
    uint32_t sw=mm.unlit?kSwitchUnlit:0u;
    bind(m,TextureSlot::BaseColor,mm.baseColorTex,TextureUsage::BaseColor);
    bind(m,TextureSlot::Normal,mm.normalTex,TextureUsage::Normal);
    bind(m,TextureSlot::Emissive,mm.emissiveTex,TextureUsage::Emissive);
    const ModelTextureRef &mr=mm.metallicRoughnessTex, &occ=mm.occlusionTex;
    if(mr.valid()&&occ.valid()&&mr.image==occ.image&&mr.texCoord==occ.texCoord){       // one ORM texture (R=AO,G=Rough,B=Metal)
      bind(m,TextureSlot::Metallic,mr,TextureUsage::PackedORM); sw|=kSwitchPackedORM; }
    else {
      if(mr.valid()){ bind(m,TextureSlot::Metallic,mr,TextureUsage::PackedORM); sw|=kSwitchMetalRoughGB; }
      else { bind(m,TextureSlot::Metallic,mm.metallicTex,TextureUsage::Metallic); bind(m,TextureSlot::Roughness,mm.roughnessTex,TextureUsage::Roughness); }
      bind(m,TextureSlot::AmbientOcclusion,occ,TextureUsage::AmbientOcclusion);
    }
    ml.setSwitches(m,sw);
    // KHR_texture_transform / MTL -o -s: the engine has one UV transform per material (applied to every slot).
    const ModelTextureRef* refs[]={&mm.baseColorTex,&mr,&mm.normalTex,&occ,&mm.emissiveTex,&mm.metallicTex,&mm.roughnessTex};
    const ModelTextureRef* xf=nullptr; for(const ModelTextureRef* r:refs) if(r->valid()&&r->hasTransform){ xf=r; break; }
    if(xf){ float tiling[2]={xf->scale[0],xf->scale[1]}; ml.setVector(m,"UVTiling",tiling,2); ml.setVector(m,"UVOffset",xf->offset,2);
      if(xf->rotation!=0.f) data.warnings.push_back("material '"+mm.name+"': KHR_texture_transform rotation is not supported (offset/scale applied)");
      for(const ModelTextureRef* r:refs) if(r->valid()&&(r->hasTransform!=xf->hasTransform||r->offset[0]!=xf->offset[0]||r->offset[1]!=xf->offset[1]||
                                                         r->scale[0]!=xf->scale[0]||r->scale[1]!=xf->scale[1])){
        data.warnings.push_back("material '"+mm.name+"': textures use different UV transforms; one transform applied to all"); break; } }
    for(const ModelTextureRef* r:refs) if(r->valid()&&(r->wrapS!=WrapMode::Repeat||r->wrapT!=WrapMode::Repeat)){
      data.warnings.push_back("material '"+mm.name+"': non-repeat sampler wrap modes are not supported (repeat used)"); break; }
  }
  a.defaultMaterial=ml.createInstance(prefix+":default",master);
  if(!a.defaultMaterial.valid()){ releaseHeld(); err="cannot create default material"; return false; }
  if(data.format==ModelFormat::OBJ){ ml.setScalar(a.defaultMaterial,"Metallic",0.f); ml.setScalar(a.defaultMaterial,"Roughness",.5f); }
  else { ml.setScalar(a.defaultMaterial,"Metallic",1.f); ml.setScalar(a.defaultMaterial,"Roughness",1.f); }   // glTF default material
  releaseHeld();                                                  // materials now hold the only references

  for(const ModelMesh& mesh:data.meshes){
    std::vector<GpuPrimitive> prims;
    for(const ModelPrimitive& p:mesh.primitives){
      GpuPrimitive gp; gp.bounds=p.mesh.bounds;
      gp.material= (p.material>=0&&p.material<(int)a.materials.size())?a.materials[p.material]:a.defaultMaterial;
      if(!p.mesh.indices.empty()&&!p.mesh.vertices.empty()){
        gp.mesh=renderer_.uploadMesh(p.mesh);
        if(!gp.mesh.vb.valid()||!gp.mesh.ib.valid()){ a.meshes.push_back(std::move(prims)); err="GPU buffer allocation failed"; return false; }
        a.meshBytes+=p.mesh.vertices.size()*sizeof(Vertex)+p.mesh.indices.size()*sizeof(uint32_t);
        if(desc_.autoLod.enabled&&p.mesh.skin.empty()&&p.mesh.indices.size()/3>=desc_.autoLod.minTriangles){
          std::vector<MeshData> chain=generateLodChain(p.mesh,desc_.autoLod.ratios,std::max<uint32_t>(24u,desc_.autoLod.minTriangles/10u));
          if(!chain.empty()&&chain.size()<=3){ std::vector<GpuMesh> levels{gp.mesh};
            for(MeshData& c:chain){ c.bounds=p.mesh.bounds; GpuMesh g=renderer_.uploadMesh(c); if(!g.vb.valid()||!g.ib.valid()){ renderer_.releaseMesh(g); break; } gp.lods.push_back(g); levels.push_back(g);
              a.meshBytes+=c.vertices.size()*sizeof(Vertex)+c.indices.size()*sizeof(uint32_t); }
            if(levels.size()>=2) gp.lodGroup=renderer_.createLodGroup(levels); } } }
      prims.push_back(gp);
    }
    a.meshes.push_back(std::move(prims));
  }
  if(!desc_.keepCpuGeometry) data.releaseGeometry(true);     // skinned primitives keep their bind-pose vertices + weights (CPU skinning fallback, picking)
  a.data=std::move(data);
  return true;
}
void AssetManager::unload(Entry& e){
  ModelAsset& a=e.asset;
  for(auto& prims:a.meshes) for(GpuPrimitive& p:prims){ if(p.lodGroup!=0xFFFFFFFFu) renderer_.releaseLodGroup(p.lodGroup); for(GpuMesh& l:p.lods) renderer_.releaseMesh(l); p.lods.clear();
    if(p.mesh.vb.valid()||p.mesh.ib.valid()) renderer_.releaseMesh(p.mesh); }
  for(MaterialHandle m:a.materials) renderer_.materials().destroy(m);       // releases their texture references
  if(a.defaultMaterial.valid()) renderer_.materials().destroy(a.defaultMaterial);
  a=ModelAsset{}; e.used=false; e.st=AssetState::Invalid;
}
size_t AssetManager::collectGarbage(){
  size_t n=0;
  for(uint32_t i=0;i<entries_.size();i++){ Entry& e=entries_[i];
    if(!e.used||e.refs||e.st==AssetState::Loading) continue;
    byKey_.erase(e.key); unload(e); e.key.clear(); e.error.clear(); free_.push_back(i); n++; stats_.unloaded++; }
  return n;
}

ModelInstance AssetManager::instantiate(ModelHandle h,Scene& scene,Entity parent,const InstantiateOptions& opt){
  ModelInstance inst; Entry* e=entry(h); if(!e||e->st!=AssetState::Ready) return inst;
  const ModelAsset& a=e->asset; const ModelData& d=a.data;
  inst.model=h; inst.root=scene.create(d.name.empty()?"model":d.name,parent); inst.nodes.assign(d.nodes.size(),Entity{});
  auto addDrawables=[&](int meshIndex,Entity ent){
    for(const GpuPrimitive& p:a.meshes[meshIndex]) if(p.mesh.indexCount){ Drawable dr; dr.mesh=p.mesh; dr.entity=ent; dr.material=p.material; dr.lodGroup=p.lodGroup; renderer_.add(dr); } };
  std::vector<std::pair<int,Entity>> stack; for(auto it=d.roots.rbegin();it!=d.roots.rend();++it) stack.push_back({*it,inst.root});
  while(!stack.empty()){
    auto [ni,parentEnt]=stack.back(); stack.pop_back();
    if(ni<0||ni>=(int)d.nodes.size()||inst.nodes[ni].valid()) continue;
    const ModelNode& n=d.nodes[ni];
    Entity ent=scene.create(n.name.empty()?"node"+std::to_string(ni):n.name,parentEnt); inst.nodes[ni]=ent;
    { Node& sn=scene.get(ent); sn.position=n.translation; sn.rotation=n.rotation; sn.scale=n.scale; }
    if(n.mesh>=0&&n.mesh<(int)a.meshes.size()){
      if(n.skin<0||n.skin>=(int)d.skins.size()) addDrawables(n.mesh,ent);
      else if(opt.skinned){
        SkinPart sp; sp.node=ni; sp.skin=n.skin; sp.mesh=n.mesh; const uint32_t jc=(uint32_t)d.skins[n.skin].joints.size();
        if(!opt.forceCpuSkinning) sp.slot=renderer_.createSkin(jc,false);
        if(sp.slot==kNoSkin){ sp.cpu=true; sp.slot=renderer_.createSkin(0,true); }
        for(const GpuPrimitive& p:a.meshes[n.mesh]){ uint32_t dyn=kNoSkin; Drawable dr; dr.mesh=p.mesh; dr.entity=inst.root; dr.material=p.material; dr.skin=sp.slot;
          if(!p.mesh.indexCount){ sp.dyn.push_back(kNoSkin); continue; }
          if(sp.cpu){ const ModelPrimitive* mp=nullptr; size_t pi=sp.dyn.size(); if(pi<d.meshes[n.mesh].primitives.size()) mp=&d.meshes[n.mesh].primitives[pi];
            if(mp&&!mp->mesh.vertices.empty()){ dyn=renderer_.createDynamicMesh(mp->mesh.vertices.size()); dr.dyn=dyn; renderer_.updateDynamicMesh(dyn,mp->mesh.vertices.data(),mp->mesh.vertices.size()); } }
          sp.dyn.push_back(dyn); renderer_.add(dr); }
        inst.skinParts.push_back(std::move(sp));
      } else {
        // No skinning in Stage 4: draw the bind pose. Skinned vertices are placed by jointWorld*inverseBind (the skinned
        // node's own transform is ignored per spec); in the bind pose that matrix is the same for every joint.
        const ModelSkin& sk=d.skins[n.skin]; Mat4 M=d.nodeWorld(sk.joints[0])*sk.inverseBindMatrices[0];
        Entity proxy=scene.create((n.name.empty()?"node"+std::to_string(ni):n.name)+" (skinned, bind pose)",inst.root);
        Node& pn=scene.get(proxy); decomposeTRS(M,pn.position,pn.rotation,pn.scale);
        inst.skinnedMeshes.push_back(proxy); addDrawables(n.mesh,proxy);
      }
    }
    for(auto it=n.children.rbegin();it!=n.children.rend();++it) stack.push_back({*it,ent});
  }
  e->refs++; stats_.instances++;
  return inst;
}
void AssetManager::destroyInstance(ModelInstance& inst,Scene& scene){
  if(!inst.valid()) return;
  if(scene.alive(inst.root)) scene.destroy(inst.root);
  renderer_.removeDeadDrawables(scene);
  for(SkinPart& sp:inst.skinParts){ for(uint32_t dy:sp.dyn) renderer_.destroyDynamicMesh(dy); renderer_.destroySkin(sp.slot); }
  release(inst.model); if(stats_.instances) stats_.instances--;
  inst=ModelInstance{};
}
}
