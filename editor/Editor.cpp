#include "Editor.h"
#include <algorithm>
#include <cmath>
#include <filesystem>
namespace nx::editor {
namespace fs=std::filesystem;
static bool finiteV(Vec3 v){ return std::isfinite(v.x)&&std::isfinite(v.y)&&std::isfinite(v.z); }
static bool sameTransform(const Transform& a,const Transform& b){
  return a.position.x==b.position.x&&a.position.y==b.position.y&&a.position.z==b.position.z&&a.scale.x==b.scale.x&&a.scale.y==b.scale.y&&a.scale.z==b.scale.z&&
         a.rotation.x==b.rotation.x&&a.rotation.y==b.rotation.y&&a.rotation.z==b.rotation.z&&a.rotation.w==b.rotation.w; }
static bool sameState(const ObjectState& a,const ObjectState& b){
  return a.id==b.id&&a.parent==b.parent&&a.index==b.index&&a.name==b.name&&a.visible==b.visible&&a.locked==b.locked&&sameTransform(a.tr,b.tr)&&a.components==b.components; }

Editor::Editor(World& w):w_(w){
  w_.renderer().setDebugDraw(&dd_);
  registerBuiltinPanels(); registerBuiltinActions();
}
Editor::~Editor(){ if(playing_) stop(); if(scripts_) scripts_->detach(); w_.renderer().setDebugDraw(nullptr); }

// ================================================================================================ undo machinery
void Editor::push(Cmd c){
  if(inUndo_) return;
  undo_.push_back(std::move(c)); redo_.clear(); if(undo_.size()>256) undo_.erase(undo_.begin()); dirty_=true; w_.touch(); }
void Editor::touch(ObjectId id){
  if(group_.depth<=0) return;
  for(auto& s:group_.before) if(s.id==id) return;
  if(w_.contains(id)) group_.before.push_back(w_.capture(id)); }
void Editor::touchMaterial(const std::string& path){
  if(group_.depth<=0||group_.matBefore.count(path)) return;
  if(const MaterialAsset* a=w_.materialAsset(path)) group_.matBefore[path]=*a; }
void Editor::beginGroup(const std::string& label){ if(group_.depth==0){ group_=Group{}; group_.label=label; } group_.depth++; }
void Editor::endGroup(){
  if(group_.depth<=0) return;
  if(--group_.depth>0) return;
  std::vector<ObjectState> before, after; for(auto& b:group_.before) if(w_.contains(b.id)){ ObjectState a=w_.capture(b.id); if(!sameState(a,b)){ before.push_back(b); after.push_back(a); } }
  std::map<std::string,std::pair<MaterialAsset,MaterialAsset>> mats;
  for(auto& kv:group_.matBefore) if(const MaterialAsset* cur=w_.materialAsset(kv.first)) if(!(*cur==kv.second)) mats[kv.first]={kv.second,*cur};
  std::string label=group_.label; group_=Group{};
  if(before.empty()&&mats.empty()) return;
  World* w=&w_;
  auto apply=[w](const std::vector<ObjectState>& st,bool rev){
    if(rev) for(size_t i=st.size();i-->0;) w->applyState(st[i],true); else for(auto& s:st) w->applyState(s,true); };
  auto applyMats=[w](const std::map<std::string,std::pair<MaterialAsset,MaterialAsset>>& m,bool useBefore){ for(auto& kv:m) w->setMaterialAsset(kv.first,useBefore?kv.second.first:kv.second.second); };
  push({label,[=]{ apply(before,true); applyMats(mats,true); },[=]{ apply(after,false); applyMats(mats,false); }});
}
template<class F> bool Editor::modify(ObjectId id,const std::string& label,bool allowLocked,F&& fn){
  if(!w_.contains(id)) return false;
  if(!allowLocked&&!guardLocked(id,label.c_str())) return false;
  beginGroup(label); touch(id); bool ok=fn(); endGroup(); return ok; }
bool Editor::isLocked(ObjectId id)const{ for(const Object* o=w_.find(id);o;o=o->parent?w_.find(o->parent):nullptr) if(o->locked) return true; return false; }
bool Editor::guardLocked(ObjectId id,const char* what){
  if(!isLocked(id)) return true;
  const Object* o=w_.find(id); logWarn("editor",std::string(what)+": '"+(o?o->name:"?")+"' is locked"); return false; }
bool Editor::undo(){
  if(undo_.empty()) return false;
  Cmd c=std::move(undo_.back()); undo_.pop_back(); inUndo_=true; c.undo(); inUndo_=false;
  redo_.push_back(std::move(c)); sel_.erase(std::remove_if(sel_.begin(),sel_.end(),[&](ObjectId i){ return !w_.contains(i); }),sel_.end()); dirty_=true; w_.touch(); return true; }
bool Editor::redo(){
  if(redo_.empty()) return false;
  Cmd c=std::move(redo_.back()); redo_.pop_back(); inUndo_=true; c.redo(); inUndo_=false;
  undo_.push_back(std::move(c)); sel_.erase(std::remove_if(sel_.begin(),sel_.end(),[&](ObjectId i){ return !w_.contains(i); }),sel_.end()); dirty_=true; w_.touch(); return true; }

// ================================================================================================ selection
bool Editor::isSelected(ObjectId id)const{ return std::find(sel_.begin(),sel_.end(),id)!=sel_.end(); }
void Editor::select(ObjectId id,SelectMode m){
  if(id&&!w_.contains(id)) return;
  if(m==SelectMode::Replace){ sel_.clear(); if(id) sel_.push_back(id); }
  else if(id){ auto it=std::find(sel_.begin(),sel_.end(),id);
    if(m==SelectMode::Toggle){ if(it!=sel_.end()) sel_.erase(it); else sel_.push_back(id); } else if(it==sel_.end()) sel_.push_back(id); else { sel_.erase(it); sel_.push_back(id); } }
  w_.touch(); }
void Editor::selectAll(){ sel_=w_.allIds(); w_.touch(); }

// ================================================================================================ creation / deletion
ObjectId Editor::finishCreate(ObjectId id,const std::string& label){
  std::vector<ObjectState> st=w_.captureSubtree(id); World* w=&w_; ObjectId root=id;
  push({label,[w,root]{ w->destroy(root); },[w,st]{ for(auto& s:st) w->restore(s); }});
  select(id); return id; }
ObjectId Editor::createEmpty(const std::string& name,ObjectId parent){
  if(parent&&!guardLocked(parent,"create")) return 0;
  ObjectId id=w_.create(name,parent); if(!id) return 0; return finishCreate(id,"Create "+name); }
ObjectId Editor::createPrimitive(PrimitiveKind k,ObjectId parent){
  if(parent&&!guardLocked(parent,"create")) return 0;
  std::string nm=toString(k); nm[0]=(char)std::toupper((unsigned char)nm[0]); ObjectId id=w_.create(nm,parent); if(!id) return 0;
  w_.addComponent(id,"MeshRenderer"); w_.setProperty(id,"MeshRenderer","primitive",Json(toString(k)));
  Transform t; t.position={camera.target.x,k==PrimitiveKind::Plane?0.f:.5f,camera.target.z}; if(parent){ w_.setLocal(id,t); w_.setWorldTransform(id,t); } else w_.setLocal(id,t);
  return finishCreate(id,"Create "+nm); }
ObjectId Editor::createLight(LightType t,ObjectId parent){
  if(parent&&!guardLocked(parent,"create")) return 0;
  const char* nm=t==LightType::Directional?"Directional Light":(t==LightType::Point?"Point Light":"Spot Light"); ObjectId id=w_.create(nm,parent); if(!id) return 0;
  w_.addComponent(id,"Light"); w_.setProperty(id,"Light","type",Json(t==LightType::Directional?"directional":(t==LightType::Point?"point":"spot")));
  Transform tr; tr.position={camera.target.x,3.f,camera.target.z};
  if(t==LightType::Directional){ w_.setProperty(id,"Light","intensity",Json(3.f)); tr.rotation=Quat::fromEulerDeg({-50,30,0}); }
  else if(t==LightType::Point){ w_.setProperty(id,"Light","intensity",Json(100.f)); w_.setProperty(id,"Light","range",Json(15.f)); }
  else { w_.setProperty(id,"Light","intensity",Json(300.f)); w_.setProperty(id,"Light","range",Json(20.f)); tr.rotation=Quat::fromEulerDeg({-90,0,0}); }
  w_.setLocal(id,tr); return finishCreate(id,std::string("Create ")+nm); }
ObjectId Editor::createCamera(ObjectId parent){
  if(parent&&!guardLocked(parent,"create")) return 0;
  ObjectId id=w_.create("Camera",parent); if(!id) return 0; w_.addComponent(id,"Camera");
  Camera c=camera.toCamera(); Transform tr; tr.position=c.position; tr.rotation=(Quat::fromAxisAngle({0,1,0},c.yaw)*Quat::fromAxisAngle({1,0,0},c.pitch)).normalized();
  w_.setLocal(id,tr); if(parent) w_.setWorldTransform(id,tr); return finishCreate(id,"Create Camera"); }
ObjectId Editor::createReflectionProbe(ObjectId parent){
  if(parent&&!guardLocked(parent,"create")) return 0;
  ObjectId id=w_.create("Reflection Probe",parent); if(!id) return 0; w_.addComponent(id,"ReflectionProbe");
  Transform tr; tr.position={camera.target.x,1.5f,camera.target.z}; w_.setLocal(id,tr); return finishCreate(id,"Create Reflection Probe"); }
ObjectId Editor::addModel(const std::string& rel,ObjectId parent){
  if(parent&&!guardLocked(parent,"add model")) return 0;
  if(Project::classify(rel)!=AssetKind::Model){ logError("editor","not a model file: "+rel); return 0; }
  std::string stem=fs::path(rel).stem().string(); ObjectId id=w_.create(stem,parent); if(!id) return 0;
  w_.addComponent(id,"Model"); w_.setProperty(id,"Model","path",Json(rel));
  Transform tr; tr.position={camera.target.x,0.f,camera.target.z}; w_.setLocal(id,tr); if(parent) w_.setWorldTransform(id,tr);
  if(!fs::is_regular_file(w_.resolve(rel))) logWarn("editor","model file not found: "+rel);
  return finishCreate(id,"Add model "+stem); }
ObjectId Editor::importModel(const std::string& src,std::string* err){
  std::string e; std::string rel=project_.importModelFiles(src,&e);
  if(rel.empty()){ logError("editor","import failed: "+e); if(err)*err=e; return 0; }
  ModelData md; ModelImportOptions opt; opt.decodeImages=false; std::string ie;
  if(!nx::importModel(project_.abs(rel),md,&ie,opt)){                      // validate before the scene references it
    std::error_code ec; fs::path d=fs::path(rel); fs::remove_all(project_.abs(d.parent_path().generic_string()),ec);
    logError("editor","import failed: "+ie); if(err)*err=ie; return 0; }
  for(auto& wn:md.warnings) logWarn("import",rel+": "+wn);
  logInfo("editor","imported "+rel+" ("+std::to_string(md.meshes.size())+" meshes, "+std::to_string(md.materials.size())+" materials)");
  return addModel(rel); }
bool Editor::deleteObject(ObjectId id){
  if(!w_.contains(id)) return false;
  std::vector<ObjectState> st=w_.captureSubtree(id); for(auto& s:st) if(isLocked(s.id)||s.locked){ guardLocked(s.id,"delete"); return false; }
  std::string nm=w_.find(id)->name; World* w=&w_; w_.destroy(id);
  sel_.erase(std::remove_if(sel_.begin(),sel_.end(),[&](ObjectId i){ return !w_.contains(i); }),sel_.end());
  push({"Delete "+nm,[w,st]{ for(auto& s:st) w->restore(s); },[w,id]{ w->destroy(id); }}); return true; }
bool Editor::deleteSelected(){
  std::vector<ObjectId> roots; for(ObjectId id:sel_){ bool under=false; for(ObjectId o:sel_) if(o!=id&&w_.isAncestor(o,id)) under=true; if(!under) roots.push_back(id); }
  if(roots.empty()) return false;
  std::vector<std::vector<ObjectState>> groups;
  for(ObjectId r:roots){ auto st=w_.captureSubtree(r); for(auto& s:st) if(isLocked(s.id)||s.locked){ guardLocked(s.id,"delete"); return false; } groups.push_back(std::move(st)); }
  std::stable_sort(groups.begin(),groups.end(),[](const std::vector<ObjectState>& a,const std::vector<ObjectState>& b){
    return a[0].parent!=b[0].parent?a[0].parent<b[0].parent:a[0].index<b[0].index; });     // restore siblings in their original order
  std::vector<ObjectState> all; for(auto& g:groups) all.insert(all.end(),g.begin(),g.end());
  World* w=&w_; for(ObjectId r:roots) w_.destroy(r); sel_.clear();
  push({"Delete "+std::to_string(roots.size())+" object(s)",[w,all]{ for(auto& s:all) w->restore(s); },[w,roots]{ for(ObjectId r:roots) w->destroy(r); }}); return true; }
ObjectId Editor::duplicateObject(ObjectId id){
  if(!w_.contains(id)) return 0;
  ObjectId n=w_.duplicate(id); if(!n) return 0; return finishCreate(n,"Duplicate "+w_.find(n)->name); }
bool Editor::rename(ObjectId id,const std::string& name){
  if(name.empty()) return false;
  return modify(id,"Rename",false,[&]{ return w_.setName(id,name); }); }
bool Editor::setVisible(ObjectId id,bool v){ return modify(id,v?"Show":"Hide",true,[&]{ w_.find(id)->visible=v; w_.touch(); return true; }); }
bool Editor::setLocked(ObjectId id,bool v){ return modify(id,v?"Lock":"Unlock",true,[&]{ w_.find(id)->locked=v; w_.touch(); return true; }); }
bool Editor::reparent(ObjectId id,ObjectId parent,int index){
  if(!w_.contains(id)||(parent&&!w_.contains(parent))) return false;
  if(parent&&!guardLocked(parent,"reparent")) return false;
  return modify(id,"Reparent",false,[&]{ return w_.reparent(id,parent,index,true); }); }
bool Editor::setTransformFull(ObjectId id,const Transform& t,Space sp){
  if(!finiteV(t.position)||!finiteV(t.scale)) return false;
  if(std::fabs(t.scale.x)<1e-4f||std::fabs(t.scale.y)<1e-4f||std::fabs(t.scale.z)<1e-4f) return false;
  return modify(id,"Transform",false,[&]{ return sp==Space::Global?w_.setWorldTransform(id,t):w_.setLocal(id,t); }); }
bool Editor::setTransform(ObjectId id,const std::string& comp,Vec3 v,Space sp){
  if(!w_.contains(id)||!finiteV(v)) return false;
  if(comp=="scale"){ if(std::fabs(v.x)<1e-4f||std::fabs(v.y)<1e-4f||std::fabs(v.z)<1e-4f) return false; sp=Space::Local; }
  else if(comp!="position"&&comp!="rotation") return false;
  return modify(id,"Edit "+comp,false,[&]{
    Transform t=sp==Space::Global?w_.worldTransform(id):w_.local(id);
    if(comp=="position") t.position=v; else if(comp=="rotation") t.rotation=Quat::fromEulerDeg(v); else t.scale=v;
    return sp==Space::Global?w_.setWorldTransform(id,t):w_.setLocal(id,t); }); }
bool Editor::addComponent(ObjectId id,const std::string& c,std::string* err){ return modify(id,"Add "+c,false,[&]{ bool ok=w_.addComponent(id,c,err); if(ok&&c=="Collider"){ std::string ignore; fitColliderImpl(id,&ignore); } return ok; }); }   // a new Collider is fitted to the model / mesh bounds when they are known
bool Editor::removeComponent(ObjectId id,const std::string& c){ return modify(id,"Remove "+c,false,[&]{ return w_.removeComponent(id,c); }); }
bool Editor::setProperty(ObjectId id,const std::string& c,const std::string& k,const Json& v,std::string* err){
  return modify(id,"Edit "+c+"."+k,false,[&]{ return w_.setProperty(id,c,k,v,err); }); }
bool Editor::setActiveCamera(ObjectId id){
  if(id&&!w_.hasComponent(id,"Camera")) return false;
  ObjectId old=w_.activeCamera; if(old==id) return true; World* w=&w_;
  w_.activeCamera=id; push({"Set active camera",[w,old]{ w->activeCamera=old; },[w,id]{ w->activeCamera=id; }}); return true; }

// ================================================================================================ materials
std::string Editor::createMaterial(const std::string& name){
  if(!project_.isOpen()) return "";
  std::string rel=project_.uniquePath("Assets/Materials",name.empty()?"Material":name,kMaterialExt);
  MaterialAsset a; a.name=fs::path(rel).stem().string(); std::string e;
  if(!nx::saveMaterialAsset(project_.abs(rel),a,&e)){ logError("editor","cannot create material: "+e); return ""; }
  logInfo("editor","created "+rel); w_.materialAsset(rel); w_.touch(); return rel; }
bool Editor::assignMaterial(ObjectId id,const std::string& path,int idx){
  if(!w_.contains(id)) return false;
  if(idx<0){ if(!w_.hasComponent(id,"MeshRenderer")){ logWarn("editor","object has no MeshRenderer"); return false; } return setProperty(id,"MeshRenderer","material",Json(path)); }
  if(!w_.hasComponent(id,"Model")) return false;
  Json o=w_.getProperty(id,"Model","materialOverrides"); if(!o.isObject()) o=Json::object();
  if(path.empty()) o.erase(std::to_string(idx)); else o.set(std::to_string(idx),path); return setProperty(id,"Model","materialOverrides",o); }
bool Editor::setMaterialAsset(const std::string& path,const MaterialAsset& a){
  if(!w_.materialAsset(path)) return false;
  beginGroup("Edit material"); touchMaterial(path); bool ok=w_.setMaterialAsset(path,a); endGroup(); if(ok) dirty_=true; return ok; }
static bool numIn(const Json& v,float lo,float hi,float& out){ if(!v.isNumber()||!std::isfinite(v.asNumber())) return false; out=std::max(lo,std::min(hi,v.asFloat())); return true; }
static bool vecIn(const Json& v,int n,float lo,float hi,float* out){ if(!v.isArray()||(int)v.size()!=n) return false; for(int i=0;i<n;i++){ if(!numIn(v.at(i),lo,hi,out[i])) return false; } return true; }
bool Editor::setMaterialParam(const std::string& path,const std::string& key,const Json& v,std::string* err){
  const MaterialAsset* cur=w_.materialAsset(path); if(!cur){ if(err)*err="material not found: "+path; return false; }
  MaterialAsset a=*cur; bool ok=false;
  if(key=="baseColor") ok=vecIn(v,3,0,1,a.baseColor); else if(key=="emissiveColor") ok=vecIn(v,3,0,1,a.emissive);
  else if(key=="opacity") ok=numIn(v,0,1,a.opacity); else if(key=="metallic") ok=numIn(v,0,1,a.metallic); else if(key=="roughness") ok=numIn(v,0,1,a.roughness);
  else if(key=="specular") ok=numIn(v,0,1,a.specular); else if(key=="emissiveIntensity") ok=numIn(v,0,1000,a.emissiveIntensity);
  else if(key=="normalStrength") ok=numIn(v,0,4,a.normalStrength); else if(key=="aoStrength") ok=numIn(v,0,1,a.aoStrength); else if(key=="alphaCutoff") ok=numIn(v,0,1,a.alphaCutoff);
  else if(key=="uvTiling") ok=vecIn(v,2,-1000,1000,a.uvTiling); else if(key=="uvOffset") ok=vecIn(v,2,-1000,1000,a.uvOffset);
  else if(key=="twoSided"){ ok=v.isBool(); if(ok) a.twoSided=v.asBool(); }
  else if(key=="blend"){ ok=v.isString()&&(v.asString()=="opaque"||v.asString()=="masked"||v.asString()=="translucent");
    if(ok) a.blend=v.asString()=="masked"?BlendMode::Masked:(v.asString()=="translucent"?BlendMode::Translucent:BlendMode::Opaque); }
  else if(key.rfind("texture.",0)==0){ std::string slot=key.substr(8); ok=v.isString();
    if(ok){ bool found=false; for(uint32_t i=0;i<kTextureSlotCount;i++) if(slot==textureSlotKey((TextureSlot)i)){ a.textures[i]=v.asString(); std::replace(a.textures[i].begin(),a.textures[i].end(),'\\','/'); found=true; } ok=found; } }
  else { if(err)*err="unknown material parameter '"+key+"'"; return false; }
  if(!ok){ if(err)*err="invalid value for '"+key+"'"; return false; }
  return setMaterialAsset(path,a); }
std::string Editor::materialFromImported(ObjectId id,int mi){
  const Object* o=w_.find(id); if(!o||!o->model) return "";
  ModelHandle h=w_.assets().find(AssetManager::canonicalPath(w_.resolve(o->model->path))); const ModelAsset* ma=h.valid()?w_.assets().get(h):nullptr;
  if(!ma||mi<0||mi>=(int)ma->data.materials.size()) return "";
  const ModelMaterial& m=ma->data.materials[mi]; MaterialAsset a; a.name=m.name.empty()?"Imported":m.name;
  for(int i=0;i<3;i++){ a.baseColor[i]=std::max(0.f,std::min(1.f,lighting::linearToSRGB(m.baseColor[i]))); a.emissive[i]=std::max(0.f,std::min(1.f,lighting::linearToSRGB(m.emissive[i]))); }
  a.opacity=m.baseColor[3]; a.metallic=std::max(0.f,std::min(1.f,m.metallic)); a.roughness=std::max(0.f,std::min(1.f,m.roughness)); a.specular=m.specular;
  a.emissiveIntensity=m.emissiveStrength; a.normalStrength=m.normalScale; a.aoStrength=m.occlusionStrength; a.alphaCutoff=m.alphaCutoff; a.twoSided=m.doubleSided;
  a.blend=m.alphaMode==ModelAlphaMode::Blend?BlendMode::Translucent:(m.alphaMode==ModelAlphaMode::Mask?BlendMode::Masked:BlendMode::Opaque);
  auto tex=[&](const ModelTextureRef& r,TextureSlot s){ if(!r.valid()||r.image>=(int)ma->data.images.size()) return; const ModelImage& im=ma->data.images[r.image];
    if(im.embedded()){ logWarn("editor","material '"+a.name+"': embedded texture cannot be referenced by a .nxmat; slot left empty"); return; }
    a.textures[(size_t)s]=w_.relativize(im.path); };
  tex(m.baseColorTex,TextureSlot::BaseColor); tex(m.normalTex,TextureSlot::Normal); tex(m.emissiveTex,TextureSlot::Emissive); tex(m.occlusionTex,TextureSlot::AmbientOcclusion);
  tex(m.metallicTex,TextureSlot::Metallic); tex(m.roughnessTex,TextureSlot::Roughness);
  if(m.metallicRoughnessTex.valid()) logWarn("editor","material '"+a.name+"': packed metallic-roughness texture is not representable in a .nxmat yet; scalar values copied");
  std::string rel=project_.uniquePath("Assets/Materials",a.name,kMaterialExt); std::string e;
  if(!nx::saveMaterialAsset(project_.abs(rel),a,&e)){ logError("editor",e); return ""; }
  if(!assignMaterial(id,rel,mi)) return "";
  return rel; }

// ================================================================================================ scene files
bool Editor::openProject(const std::string& root,std::string* err){
  stop();
  if(!project_.open(root,err)) return false;
  w_.setAssetRoot(project_.root()); scriptProject_.setRoot(project_.root()); lastScan_=scriptProject_.scan(); lastBuild_=script::BuildResult{}; newScene(); logInfo("editor","project: "+project_.root()); return true; }
void Editor::newScene(){
  stop();
  if(terrain_) terrain_->reset(); if(veg_) veg_->reset(); if(water_) water_->reset(); if(env_) env_->reset(); envPreview_=false; w_.clear(); w_.assets().collectGarbage(); sel_.clear(); undo_.clear(); redo_.clear(); group_=Group{}; scenePath_.clear(); dirty_=false; camera=EditorCamera{}; lastLoad_=SceneLoadResult{}; w_.touch(); }
bool Editor::saveScene(const std::string& rel,std::string* err){
  if(playing_){ if(err)*err="stop play mode before saving"; return false; }
  if(!project_.isOpen()){ if(err)*err="no project open"; return false; }
  std::string path=rel.empty()?scenePath_:rel;
  if(path.empty()){ std::string n=w_.sceneName.empty()?"Untitled":w_.sceneName; for(char& c:n) if(c=='/'||c=='\\'||c==':') c='_'; path=project_.uniquePath("Scenes",n,kSceneExt); }
  if(fs::path(path).extension()!=kSceneExt) path+=kSceneExt;
  Json cam=Json::object(); Json t=Json::array(); t.push(camera.target.x); t.push(camera.target.y); t.push(camera.target.z);
  cam.set("target",t); cam.set("yaw",camera.yaw); cam.set("pitch",camera.pitch); cam.set("distance",camera.distance); Json extra=Json::object(); extra.set("camera",cam);
  w_.sceneName=fs::path(path).stem().string();
  for(auto& m:w_.dirtyMaterials()){ std::string e; if(!w_.saveMaterialAsset(m,&e)) logError("editor","cannot save material "+m+": "+e); }
  std::string e; if(!saveSceneFile(w_,project_.abs(path),&e,&extra)){ if(err)*err=e; logError("editor",e); return false; }
  scenePath_=path; dirty_=false; logInfo("editor","saved "+path); w_.touch(); return true; }
SceneLoadResult Editor::loadScene(const std::string& rel){
  stop();
  Json extra; SceneLoadResult r=loadSceneFile(w_,project_.abs(rel),&extra);
  if(r.ok) w_.assets().collectGarbage();                                  // drop models of the previous scene so files changed on disk are re-read
  if(!r.ok){ logError("editor","cannot load "+rel+": "+r.error); lastLoad_=r; return r; }
  sel_.clear(); undo_.clear(); redo_.clear(); group_=Group{}; scenePath_=rel; dirty_=false; camera=EditorCamera{};
  const Json& c=extra["camera"]; if(c.isObject()){ const Json& t=c["target"]; if(t.size()==3) camera.target={t.at(0).asFloat(),t.at(1).asFloat(),t.at(2).asFloat()};
    camera.yaw=c["yaw"].asFloat(camera.yaw); camera.pitch=std::max(-1.5f,std::min(1.5f,c["pitch"].asFloat(camera.pitch))); camera.distance=std::max(.05f,c["distance"].asFloat(camera.distance)); }
  for(auto& wn:r.warnings) logWarn("scene",wn);
  logInfo("editor","loaded "+rel+" ("+std::to_string(w_.objectCount())+" objects)"); lastLoad_=r; w_.touch(); return r; }
}
