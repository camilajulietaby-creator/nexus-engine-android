// Editor panels (JSON view models) and the action registry. The UI layer renders these and sends actions back; nothing here knows about UIKit.
#include "Editor.h"
#include <algorithm>
#include <cmath>
#include <filesystem>
namespace nx::editor {
namespace fs=std::filesystem;
static Json jv(Vec3 v){ Json a=Json::array(); a.push(v.x); a.push(v.y); a.push(v.z); return a; }
static Json jbox(const AABB& b){ Json o=Json::object(); o.set("min",jv(b.min)); o.set("max",jv(b.max)); return o; }
static Json ok(){ Json j=Json::object(); j.set("ok",true); return j; }
static Json okId(ObjectId id){ Json j=Json::object(); j.set("ok",id!=0); j.set("id",(uint64_t)id); return j; }
static Json fail(const std::string& e){ Json j=Json::object(); j.set("ok",false); j.set("error",e); return j; }
static Json res(bool b,const std::string& err=""){ return b?ok():fail(err.empty()?"operation rejected (see console)":err); }
static bool rdV3(const Json& j,Vec3& o){ if(!j.isArray()||j.size()!=3) return false; for(int i=0;i<3;i++) if(!j.at(i).isNumber()) return false; o={j.at(0).asFloat(),j.at(1).asFloat(),j.at(2).asFloat()}; return true; }
static const char* typeName(PropType t){ switch(t){ case PropType::Bool: return "bool"; case PropType::Int: return "int"; case PropType::Float: return "float"; case PropType::Vec3: return "vec3";
  case PropType::Color3: return "color3"; case PropType::Enum: return "enum"; case PropType::String: return "string"; case PropType::Path: return "path"; default: return "raw"; } }
static const char* levelName(LogLevel l){ return l==LogLevel::Error?"error":(l==LogLevel::Warning?"warning":"info"); }

// ================================================================================================ panels
Json Editor::hierarchyJson(){
  Json rows=Json::array();
  std::function<void(ObjectId,int)> walk=[&](ObjectId id,int depth){
    const Object* o=w_.find(id); if(!o) return; Json r=Json::object();
    r.set("id",(uint64_t)id); r.set("depth",depth); r.set("name",o->name); r.set("visible",o->visible); r.set("effectiveVisible",w_.effectiveVisible(id));
    r.set("locked",o->locked); r.set("lockedByParent",!o->locked&&isLocked(id)); r.set("selected",isSelected(id)); r.set("primary",id==primary());
    bool expanded=!collapsed_.count(id); r.set("hasChildren",!o->children.empty()); r.set("expanded",expanded);
    Json comps=Json::array(); for(auto& c:World::schemas()) if(c.has(*o)) comps.push(c.name); r.set("components",comps);
    r.set("activeCamera",id==w_.activeCamera); rows.push(r);
    if(expanded) for(ObjectId c:o->children) walk(c,depth+1); };
  for(ObjectId r:w_.roots()) walk(r,0);
  Json j=Json::object(); j.set("rows",rows); j.set("count",(uint64_t)w_.objectCount()); return j; }

Json Editor::inspectorJson(){
  Json j=Json::object(); ObjectId id=primary(); const Object* o=w_.find(id);
  if(!o){ j.set("empty",true); j.set("selectionCount",0); return j; }
  j.set("empty",false); j.set("id",(uint64_t)id); j.set("name",o->name); j.set("visible",o->visible); j.set("locked",o->locked); j.set("lockedEffective",isLocked(id));
  j.set("effectiveVisible",w_.effectiveVisible(id)); j.set("parent",(uint64_t)o->parent); j.set("selectionCount",(uint64_t)sel_.size());
  Json t=Json::object(); Transform tr=space==Space::Global?w_.worldTransform(id):w_.local(id);
  t.set("space",space==Space::Global?"global":"local"); t.set("position",jv(tr.position)); t.set("rotation",jv(tr.rotation.toEulerDeg()));
  t.set("scale",jv(w_.local(id).scale)); t.set("scaleSpace","local"); j.set("transform",t);
  if(w_.hasGeometry(id)||o->probe){ Json b=Json::object(); b.set("local",jbox(w_.localBounds(id))); b.set("world",jbox(w_.worldBounds(id))); j.set("bounds",b); }
  Json comps=Json::array(), addable=Json::array();
  for(auto& c:World::schemas()){
    if(!c.has(*o)){ bool conflict=false; for(auto& k:c.conflicts) if(const ComponentSchema* kc=World::schema(k); kc&&kc->has(*o)) conflict=true; if(!conflict) addable.push(c.name); continue; }
    Json cj=Json::object(); cj.set("name",c.name); Json props=Json::array();
    for(auto& p:c.props){ if(p.visible&&!p.visible(*o)) continue; Json pj=Json::object(); pj.set("key",p.key); pj.set("label",p.label); pj.set("type",typeName(p.type)); pj.set("value",p.get(*o));
      if(p.max>p.min){ pj.set("min",p.min); pj.set("max",p.max); } if(!p.options.empty()){ Json op=Json::array(); for(auto& s:p.options) op.push(s); pj.set("options",op); }
      if(!p.pathKind.empty()) pj.set("pathKind",p.pathKind);
      props.push(pj); }
    cj.set("props",props); comps.push(cj); }
  j.set("components",comps); j.set("addable",addable);
  if(o->model){
    Json m=Json::object(); World::ModelStatus st=w_.modelStatus(id); m.set("state",toString(st.state)); if(!st.error.empty()) m.set("error",st.error);
    ModelHandle h=w_.assets().find(AssetManager::canonicalPath(w_.resolve(o->model->path)));
    if(const ModelAsset* a=h.valid()?w_.assets().get(h):nullptr){
      Json meshes=Json::array(); for(size_t i=0;i<a->meshes.size();i++){ Json mj=Json::object(); mj.set("name",i<a->data.meshes.size()?a->data.meshes[i].name:"mesh"); Json ps=Json::array();
        for(auto& p:a->meshes[i]){ Json pj=Json::object(); pj.set("triangles",p.mesh.indexCount/3); ps.push(pj); } mj.set("primitives",ps); meshes.push(mj); }
      m.set("meshes",meshes);
      Json mats=Json::array(); for(size_t i=0;i<a->data.materials.size();i++){ Json mj=Json::object(); mj.set("index",(uint64_t)i); mj.set("name",a->data.materials[i].name);
        auto it=o->model->materialOverrides.find((int)i); mj.set("override",it==o->model->materialOverrides.end()?"":it->second); mats.push(mj); }
      m.set("materials",mats); }
    j.set("model",m); }
  if(o->mesh){ Json m=Json::object(); m.set("material",o->mesh->material); j.set("meshInfo",m); }
  return j; }

Json Editor::assetsJson(){
  Json arr=Json::array(); std::map<std::string,int> use;
  for(ObjectId id:w_.allIds()){ const Object* o=w_.find(id); if(o->model){ use[o->model->path]++; for(auto& kv:o->model->materialOverrides) use[kv.second]++; } if(o->mesh&&!o->mesh->material.empty()) use[o->mesh->material]++; }
  for(auto& a:project_.scan()){
    if(!assetFilter.empty()&&a.path.find(assetFilter)==std::string::npos) continue;
    Json e=Json::object(); e.set("path",a.path); e.set("name",a.name); e.set("kind",toString(a.kind)); e.set("size",(uint64_t)a.size); e.set("usedBy",use.count(a.path)?use[a.path]:0);
    if(a.kind==AssetKind::Model){ ModelHandle h=w_.assets().find(AssetManager::canonicalPath(w_.resolve(a.path))); e.set("loaded",h.valid()&&w_.assets().state(h)==AssetState::Ready); }
    if(a.kind==AssetKind::Scene) e.set("current",a.path==scenePath_);
    arr.push(e); }
  Json miss=Json::array(); for(auto& m:w_.findMissingResources()){ Json mj=Json::object(); mj.set("kind",m.kind); mj.set("path",m.path); mj.set("usedBy",(uint64_t)m.usedBy); mj.set("usedByName",m.usedByName); miss.push(mj); }
  Json j=Json::object(); j.set("project",project_.root()); j.set("assets",arr); j.set("missing",miss); j.set("filter",assetFilter);
  Json imp=Json::array(); AssetStats st=w_.assets().stats(); j.set("loadedModels",st.ready); j.set("loadingModels",st.loading); j.set("failedModels",st.failed); return j; }

Json Editor::consoleJson(){
  Json arr=Json::array(); auto entries=Log::instance().snapshot(); size_t from=entries.size()>300?entries.size()-300:0;
  for(size_t i=from;i<entries.size();i++){ Json e=Json::object(); e.set("serial",entries[i].serial); e.set("level",levelName(entries[i].level)); e.set("category",entries[i].category); e.set("message",entries[i].message); arr.push(e); }
  Json j=Json::object(); j.set("entries",arr); j.set("errors",Log::instance().errorCount()); j.set("warnings",Log::instance().warningCount()); return j; }

static Json paramDesc(const char* key,const char* label,const char* type,const Json& v,float lo,float hi){
  Json p=Json::object(); p.set("key",key); p.set("label",label); p.set("type",type); p.set("value",v); if(hi>lo){ p.set("min",lo); p.set("max",hi); } return p; }
static Json materialJson(const std::string& path,const MaterialAsset& a,bool dirty,const Json& textureChoices){
  Json m=Json::object(); m.set("path",path); m.set("name",a.name); m.set("dirty",dirty); Json ps=Json::array();
  ps.push(paramDesc("baseColor","Base Color","color3",jv({a.baseColor[0],a.baseColor[1],a.baseColor[2]}),0,1));
  ps.push(paramDesc("metallic","Metallic","float",a.metallic,0,1)); ps.push(paramDesc("roughness","Roughness","float",a.roughness,0,1));
  ps.push(paramDesc("specular","Specular","float",a.specular,0,1));
  ps.push(paramDesc("emissiveColor","Emissive","color3",jv({a.emissive[0],a.emissive[1],a.emissive[2]}),0,1)); ps.push(paramDesc("emissiveIntensity","Emissive intensity","float",a.emissiveIntensity,0,1000));
  ps.push(paramDesc("opacity","Opacity","float",a.opacity,0,1)); ps.push(paramDesc("normalStrength","Normal strength","float",a.normalStrength,0,4));
  ps.push(paramDesc("aoStrength","AO strength","float",a.aoStrength,0,1)); ps.push(paramDesc("alphaCutoff","Alpha cutoff (masked)","float",a.alphaCutoff,0,1));
  Json en=paramDesc("blend","Blend mode","enum",a.blend==BlendMode::Opaque?"opaque":(a.blend==BlendMode::Masked?"masked":"translucent"),0,0); Json op=Json::array(); op.push("opaque"); op.push("masked"); op.push("translucent"); en.set("options",op); ps.push(en);
  ps.push(paramDesc("twoSided","Two sided","bool",a.twoSided,0,0)); m.set("params",ps);
  Json ts=Json::array(); for(uint32_t i=0;i<kTextureSlotCount;i++){ Json t=Json::object(); t.set("slot",textureSlotKey((TextureSlot)i)); t.set("path",a.textures[i]); ts.push(t); }
  m.set("textures",ts); m.set("textureChoices",textureChoices); return m; }
Json Editor::materialsJson(){
  Json j=Json::object(); Json choices=Json::array(), mats=Json::array(), project=Json::array();
  for(auto& a:project_.scan()){ if(a.kind==AssetKind::Texture) choices.push(a.path); if(a.kind==AssetKind::Material) project.push(a.path); }
  j.set("projectMaterials",project); const Object* o=w_.find(primary()); j.set("objectId",(uint64_t)primary());
  if(o){
    if(o->mesh&&!o->mesh->material.empty()){ if(const MaterialAsset* a=w_.materialAsset(o->mesh->material)){ Json m=materialJson(o->mesh->material,*a,w_.materialDirty(o->mesh->material),choices); m.set("source","MeshRenderer"); mats.push(m); }
      else { Json m=Json::object(); m.set("path",o->mesh->material); m.set("missing",true); m.set("source","MeshRenderer"); mats.push(m); } }
    if(o->model) for(auto& kv:o->model->materialOverrides){ if(const MaterialAsset* a=w_.materialAsset(kv.second)){ Json m=materialJson(kv.second,*a,w_.materialDirty(kv.second),choices); m.set("source","Model override"); m.set("materialIndex",kv.first); mats.push(m); }
      else { Json m=Json::object(); m.set("path",kv.second); m.set("missing",true); m.set("materialIndex",kv.first); m.set("source","Model override"); mats.push(m); } }
    if(o->model){ ModelHandle h=w_.assets().find(AssetManager::canonicalPath(w_.resolve(o->model->path)));
      if(const ModelAsset* a=h.valid()?w_.assets().get(h):nullptr){ Json imp=Json::array();
        for(size_t i=0;i<a->data.materials.size();i++){ const ModelMaterial& m=a->data.materials[i]; Json mj=Json::object(); mj.set("index",(uint64_t)i); mj.set("name",m.name);
          mj.set("metallic",m.metallic); mj.set("roughness",m.roughness); mj.set("opacity",m.baseColor[3]); mj.set("overridden",o->model->materialOverrides.count((int)i)>0); imp.push(mj); }
        j.set("importedMaterials",imp); } } }
  j.set("materials",mats); return j; }

// scene settings table: key -> pointer + range
struct SettingRef { const char* key; const char* label; const char* type; float* f; bool* b; Vec3* v; float lo, hi; };
static std::vector<SettingRef> settingRefs(SceneSettings& s){
  return {
    {"sky.dynamic","Dynamic sun","bool",nullptr,&s.sky.dynamic,nullptr,0,0}, {"sky.timeOfDay","Time of day (h)","float",&s.sky.timeOfDay,nullptr,nullptr,0,24},
    {"sky.latitudeDeg","Latitude","float",&s.sky.latitudeDeg,nullptr,nullptr,-90,90}, {"sky.dayOfYear","Day of year","float",&s.sky.dayOfYear,nullptr,nullptr,1,366},
    {"sky.sunIntensity","Sun intensity","float",&s.sky.sunIntensity,nullptr,nullptr,0,50}, {"sky.skyIntensity","Sky intensity","float",&s.sky.skyIntensity,nullptr,nullptr,0,10},
    {"sky.ambientIntensity","Ambient intensity","float",&s.sky.ambientIntensity,nullptr,nullptr,0,10},
    {"fog.enabled","Fog","bool",nullptr,&s.fog.enabled,nullptr,0,0}, {"fog.density","Fog density","float",&s.fog.density,nullptr,nullptr,0,.5f},
    {"fog.heightFalloff","Fog height falloff","float",&s.fog.heightFalloff,nullptr,nullptr,0,2}, {"fog.startDistance","Fog start","float",&s.fog.startDistance,nullptr,nullptr,0,1000},
    {"fog.maxOpacity","Fog max opacity","float",&s.fog.maxOpacity,nullptr,nullptr,0,1}, {"fog.color","Fog colour","color3",nullptr,nullptr,&s.fog.color,0,1},
    {"exposureCompensation","Exposure compensation (EV)","float",&s.exposureCompensation,nullptr,nullptr,-6,6},
    {"physics.gravity","Gravity (m/s^2)","vec3",nullptr,nullptr,&s.physics.gravity,-1000,1000}, {"physics.fixedDt","Physics time step (s)","float",&s.physics.fixedDt,nullptr,nullptr,.001f,.1f} };
}
Json Editor::sceneJson(){
  Json j=Json::object(); j.set("name",w_.sceneName); j.set("path",scenePath_); j.set("dirty",dirty_); Json ps=Json::array();
  for(auto& r:settingRefs(w_.settings)){ Json p=Json::object(); p.set("key",r.key); p.set("label",r.label); p.set("type",r.type);
    p.set("value",r.f?Json(*r.f):(r.b?Json(*r.b):jv(*r.v))); if(r.hi>r.lo){ p.set("min",r.lo); p.set("max",r.hi); } ps.push(p); }
  j.set("settings",ps); Json cams=Json::array();
  for(ObjectId id:w_.allIds()) if(w_.hasComponent(id,"Camera")){ Json c=Json::object(); c.set("id",(uint64_t)id); c.set("name",w_.find(id)->name); c.set("active",id==w_.activeCamera); cams.push(c); }
  j.set("cameras",cams); j.set("viewThroughActiveCamera",viewThroughActiveCamera); j.set("activeCamera",(uint64_t)w_.activeCamera); return j; }
Json Editor::toolbarJson(){
  Json j=Json::object(); j.set("tool",tool==Tool::Select?"select":(tool==Tool::Move?"move":(tool==Tool::Rotate?"rotate":"scale"))); j.set("space",space==Space::Global?"global":"local");
  Json s=Json::object(); s.set("enabled",snap.enabled); s.set("move",snap.move); s.set("rotate",snap.rotateDeg); s.set("scale",snap.scale); j.set("snap",s);
  j.set("showGrid",showGrid); j.set("showAxes",showAxes); j.set("showIcons",showIcons); j.set("showSelectionBounds",showSelectionBounds); j.set("viewThroughActiveCamera",viewThroughActiveCamera);
  j.set("playing",playing_); j.set("paused",isPaused()); j.set("showColliders",showColliders); j.set("canUndo",canUndo()); j.set("canRedo",canRedo()); j.set("undoLabel",undoLabel()); j.set("redoLabel",redoLabel()); return j; }
Json Editor::statusJson(){
  const RenderStats& st=w_.renderer().stats(); Json j=Json::object(); j.set("objects",(uint64_t)w_.objectCount()); j.set("selected",(uint64_t)sel_.size()); j.set("scene",scenePath_.empty()?w_.sceneName:scenePath_);
  j.set("dirty",dirty_); j.set("player",playerActive()); j.set("playerCamera",std::string(playerActive()?toString(rig_->mode()):"")); j.set("playing",playing_); j.set("paused",isPaused()); j.set("drawCalls",st.drawCalls); j.set("drawn",st.drawn); j.set("culled",st.culled); j.set("lights",st.lightsVisible);
  j.set("errors",Log::instance().errorCount()); j.set("warnings",Log::instance().warningCount()); j.set("revision",w_.revision()); return j; }
void Editor::registerBuiltinPanels(){
  panels_["hierarchy"]=[this]{ return hierarchyJson(); }; panels_["inspector"]=[this]{ return inspectorJson(); }; panels_["assets"]=[this]{ return assetsJson(); };
  panels_["console"]=[this]{ return consoleJson(); }; panels_["materials"]=[this]{ return materialsJson(); }; panels_["scene"]=[this]{ return sceneJson(); };
  panels_["optimization"]=[this]{ return optimizationJson(); }; panels_["toolbar"]=[this]{ return toolbarJson(); }; panels_["physics"]=[this]{ return physicsJson(); }; panels_["animation"]=[this]{ return animationJson(); }; panels_["navigation"]=[this]{ return navigationJson(); }; panels_["audio"]=[this]{ return audioJson(); }; panels_["particles"]=[this]{ return particlesJson(); }; panels_["terrain"]=[this]{ return terrainJson(); }; panels_["vegetation"]=[this]{ return vegetationJson(); }; panels_["water"]=[this]{ return waterJson(); }; panels_["environment"]=[this]{ return environmentJson(); }; panels_["profiler"]=[this]{ return profilerJson(); }; panels_["renderFeatures"]=[this]{ return renderFeaturesJson(); }; panels_["performance"]=[this]{ return performanceJson(); }; panels_["scripting"]=[this]{ return scriptingJson(); }; panels_["status"]=[this]{ return statusJson(); }; panels_["player"]=[this]{ return playerJson(); }; }
Json Editor::panel(const std::string& id){ auto it=panels_.find(id); if(it==panels_.end()) return fail("unknown panel '"+id+"'"); return it->second(); }
std::vector<std::string> Editor::panelIds()const{ std::vector<std::string> v; for(auto& kv:panels_) v.push_back(kv.first); return v; }

// ================================================================================================ actions
void Editor::registerAction(Action a){ std::string id=a.id; actions_[id]=std::move(a); }
Json Editor::perform(const std::string& id,const Json& args){
  auto it=actions_.find(id); if(it==actions_.end()) return fail("unknown action '"+id+"'");
  if(it->second.enabled&&!it->second.enabled()) return fail("action '"+id+"' is not available now");
  try{ return it->second.run(args); }catch(const std::exception& e){ logError("editor","action '"+id+"' failed: "+e.what()); return fail(e.what()); } }
Json Editor::menus()const{
  static const char* order[]={"File","Edit","Create","Play","View"}; Json out=Json::array();
  for(const char* m:order){ Json menu=Json::object(); menu.set("menu",m); Json items=Json::array();
    for(auto& kv:actions_) if(kv.second.menu==m){ Json it=Json::object(); it.set("id",kv.second.id); it.set("label",kv.second.label); it.set("shortcut",kv.second.shortcut);
      it.set("enabled",!kv.second.enabled||kv.second.enabled()); items.push(it); }
    menu.set("items",items); out.push(menu); }
  return out; }
void Editor::registerBuiltinActions(){
  auto id=[](const Json& a,const char* k){ return a[k].asU64(); };
  auto reg=[this](const char* aid,const char* label,const char* menu,const char* sc,std::function<Json(const Json&)> fn,std::function<bool()> en=nullptr){
    Action a; a.id=aid; a.label=label; a.menu=menu; a.shortcut=sc; a.run=std::move(fn); a.enabled=std::move(en); registerAction(std::move(a)); };
  auto hasProject=[this]{ return project_.isOpen(); }; auto hasSel=[this]{ return !sel_.empty(); };
  // ---- File
  reg("scene.new","New Scene","File","cmd+n",[this](const Json&){ newScene(); return ok(); });
  reg("scene.save","Save Scene","File","cmd+s",[this](const Json& a){ std::string e; bool r=saveScene(a["path"].asString(),&e); return res(r,e); },hasProject);
  reg("scene.saveAs","Save Scene As…","File","",[this](const Json& a){ std::string e; bool r=saveScene(a["path"].asString(),&e); return res(r,e); },hasProject);
  reg("scene.load","Open Scene…","File","cmd+o",[this](const Json& a){ SceneLoadResult r=loadScene(a["path"].asString()); Json j=r.ok?ok():fail(r.error); Json w=Json::array(); for(auto& s:r.warnings) w.push(s); j.set("warnings",w); j.set("missing",(uint64_t)r.missing.size()); return j; },hasProject);
  reg("model.import","Import Model…","File","",[this](const Json& a){ std::string e; ObjectId n=importModel(a["path"].asString(),&e); Json j=okId(n); if(!n) j.set("error",e); return j; },hasProject);
  reg("material.create","New Material","File","",[this](const Json& a){ std::string p=createMaterial(a["name"].asString("Material")); Json j=res(!p.empty()); j.set("path",p); return j; },hasProject);
  // ---- Edit
  reg("edit.undo","Undo","Edit","cmd+z",[this](const Json&){ return res(undo()); },[this]{ return canUndo(); });
  reg("edit.redo","Redo","Edit","cmd+shift+z",[this](const Json&){ return res(redo()); },[this]{ return canRedo(); });
  reg("edit.delete","Delete","Edit","delete",[this](const Json&){ return res(deleteSelected()); },hasSel);
  reg("edit.duplicate","Duplicate","Edit","cmd+d",[this](const Json&){ return okId(duplicateObject(primary())); },hasSel);
  reg("edit.selectAll","Select All","Edit","cmd+a",[this](const Json&){ selectAll(); return ok(); });
  reg("edit.deselect","Deselect","Edit","",[this](const Json&){ clearSelection(); return ok(); });
  reg("edit.focus","Focus Selection","Edit","f",[this](const Json&){ focusSelection(); return ok(); },hasSel);
  // ---- Create
  reg("create.empty","Empty","Create","",[this,id](const Json& a){ return okId(createEmpty("Empty",id(a,"parent"))); });
  reg("create.cube","Cube","Create","",[this,id](const Json& a){ return okId(createPrimitive(PrimitiveKind::Cube,id(a,"parent"))); });
  reg("create.sphere","Sphere","Create","",[this,id](const Json& a){ return okId(createPrimitive(PrimitiveKind::Sphere,id(a,"parent"))); });
  reg("create.plane","Plane","Create","",[this,id](const Json& a){ return okId(createPrimitive(PrimitiveKind::Plane,id(a,"parent"))); });
  reg("create.directionalLight","Directional Light","Create","",[this,id](const Json& a){ return okId(createLight(LightType::Directional,id(a,"parent"))); });
  reg("create.pointLight","Point Light","Create","",[this,id](const Json& a){ return okId(createLight(LightType::Point,id(a,"parent"))); });
  reg("create.spotLight","Spot Light","Create","",[this,id](const Json& a){ return okId(createLight(LightType::Spot,id(a,"parent"))); });
  reg("create.camera","Camera","Create","",[this,id](const Json& a){ return okId(createCamera(id(a,"parent"))); });
  reg("create.physicsCube","Physics Cube","Create","",[this,id](const Json& a){ return okId(createPhysicsPrimitive(PrimitiveKind::Cube,true,id(a,"parent"))); });
  reg("create.physicsSphere","Physics Sphere","Create","",[this,id](const Json& a){ return okId(createPhysicsPrimitive(PrimitiveKind::Sphere,true,id(a,"parent"))); });
  reg("create.staticCube","Static Collider Cube","Create","",[this,id](const Json& a){ return okId(createPhysicsPrimitive(PrimitiveKind::Cube,false,id(a,"parent"))); });
  reg("create.floor","Static Floor (plane collider)","Create","",[this,id](const Json& a){ return okId(createPhysicsPrimitive(PrimitiveKind::Plane,false,id(a,"parent"))); });
  reg("create.reflectionProbe","Reflection Probe","Create","",[this,id](const Json& a){ return okId(createReflectionProbe(id(a,"parent"))); });
  // ---- View toggles
  reg("view.grid","Toggle Grid","View","",[this](const Json&){ showGrid=!showGrid; w_.touch(); return ok(); });
  reg("view.axes","Toggle Axes","View","",[this](const Json&){ showAxes=!showAxes; w_.touch(); return ok(); });
  reg("view.icons","Toggle Light/Camera Icons","View","",[this](const Json&){ showIcons=!showIcons; w_.touch(); return ok(); });
  reg("view.bounds","Toggle Selection Bounds","View","",[this](const Json&){ showSelectionBounds=!showSelectionBounds; w_.touch(); return ok(); });
  reg("view.throughCamera","View Through Active Camera","View","",[this](const Json&){ viewThroughActiveCamera=!viewThroughActiveCamera; w_.touch(); return ok(); });
  // ---- parametrised actions (toolbar, panels)
  reg("tool.set","Set Tool","",""  ,[this](const Json& a){ std::string t=a["tool"].asString(); if(t=="select") tool=Tool::Select; else if(t=="move") tool=Tool::Move; else if(t=="rotate") tool=Tool::Rotate; else if(t=="scale") tool=Tool::Scale; else return fail("unknown tool"); w_.touch(); return ok(); });
  reg("space.set","Set Space","","",[this](const Json& a){ std::string s=a["space"].asString(); if(s=="global") space=Space::Global; else if(s=="local") space=Space::Local; else return fail("unknown space"); w_.touch(); return ok(); });
  reg("snap.set","Snap","","",[this](const Json& a){ if(a["enabled"].isBool()) snap.enabled=a["enabled"].asBool(); if(a["move"].isNumber()) snap.move=std::max(.001f,a["move"].asFloat());
    if(a["rotate"].isNumber()) snap.rotateDeg=std::max(.1f,a["rotate"].asFloat());
    if(a["scale"].isNumber()) snap.scale=std::max(.001f,a["scale"].asFloat());
    w_.touch(); return ok(); });
  reg("select","Select","","",[this,id](const Json& a){ std::string m=a["mode"].asString("replace"); select(id(a,"id"),m=="add"?SelectMode::Add:(m=="toggle"?SelectMode::Toggle:SelectMode::Replace)); return ok(); });
  reg("object.rename","Rename","","",[this,id](const Json& a){ return res(rename(id(a,"id"),a["name"].asString())); });
  reg("object.setVisible","Visibility","","",[this,id](const Json& a){ return res(setVisible(id(a,"id"),a["value"].asBool(true))); });
  reg("object.setLocked","Lock","","",[this,id](const Json& a){ return res(setLocked(id(a,"id"),a["value"].asBool(false))); });
  reg("object.reparent","Reparent","","",[this,id](const Json& a){ return res(reparent(id(a,"id"),id(a,"parent"),a["index"].isNumber()?a["index"].asInt():-1)); });
  reg("object.delete","Delete Object","","",[this,id](const Json& a){ return res(deleteObject(id(a,"id"))); });
  reg("object.setTransform","Set Transform","","",[this,id](const Json& a){ Vec3 v; if(!rdV3(a["value"],v)) return fail("value must be [x,y,z]");
    return res(setTransform(id(a,"id"),a["component"].asString(),v,a["space"].asString()=="global"?Space::Global:(a["space"].asString()=="local"?Space::Local:space))); });
  reg("component.add","Add Component","","",[this,id](const Json& a){ std::string e; bool r=addComponent(id(a,"id"),a["component"].asString(),&e); return res(r,e); });
  reg("component.remove","Remove Component","","",[this,id](const Json& a){ return res(removeComponent(id(a,"id"),a["component"].asString())); });
  reg("component.setProperty","Set Property","","",[this,id](const Json& a){ std::string e; bool r=setProperty(id(a,"id"),a["component"].asString(),a["key"].asString(),a["value"],&e); return res(r,e); });
  reg("camera.setActive","Set Active Camera","","",[this,id](const Json& a){ return res(setActiveCamera(id(a,"id"))); });
  reg("model.add","Add Model To Scene","","",[this,id](const Json& a){ return okId(addModel(a["path"].asString(),id(a,"parent"))); });
  reg("material.assign","Assign Material","","",[this,id](const Json& a){ return res(assignMaterial(id(a,"id"),a["path"].asString(),a["index"].isNumber()?a["index"].asInt():-1)); });
  reg("material.setParam","Set Material Parameter","","",[this](const Json& a){ std::string e; bool r=setMaterialParam(a["path"].asString(),a["key"].asString(),a["value"],&e); return res(r,e); });
  reg("material.save","Save Material","","",[this](const Json& a){ std::string e; bool r=saveMaterial(a["path"].asString(),&e); return res(r,e); });
  reg("material.fromImported","Create Material From Imported","","",[this,id](const Json& a){ std::string p=materialFromImported(id(a,"id"),a["index"].asInt(-1)); Json j=res(!p.empty()); j.set("path",p); return j; });
  reg("assets.filter","Asset Filter","","",[this](const Json& a){ assetFilter=a["value"].asString(); w_.touch(); return ok(); });
  reg("hierarchy.toggle","Expand/Collapse","","",[this,id](const Json& a){ toggleExpanded(id(a,"id")); return ok(); });
  // ---- Scripting (Stage 8)
  auto slotArg=[](const Json& a){ return (int)a["slot"].asInt(); };
  reg("script.create","New C# Script…","Create","",[this](const Json& a){ std::string e; std::string p=createScript(a["name"].asString(),&e); Json j=res(!p.empty(),e); j.set("path",p); return j; },hasProject);
  reg("script.add","Add Script","Create","",[this,id](const Json& a){ std::string e; return res(addScript(id(a,"object")?id(a,"object"):primary(),a["class"].asString(),&e),e); });
  reg("script.remove","Remove Script","Edit","",[this,id,slotArg](const Json& a){ std::string e; return res(removeScript(id(a,"object")?id(a,"object"):primary(),slotArg(a),&e),e); });
  reg("script.setEnabled","Enable / Disable Script","Edit","",[this,id,slotArg](const Json& a){ std::string e; return res(setScriptEnabled(id(a,"object")?id(a,"object"):primary(),slotArg(a),a["enabled"].asBool(true),&e),e); });
  reg("script.setField","Set Script Field","Edit","",[this,id,slotArg](const Json& a){ std::string e; return res(setScriptField(id(a,"object")?id(a,"object"):primary(),slotArg(a),a["field"].asString(),a["value"],&e),e); });
  reg("script.captureRuntime","Keep Runtime Script Values","Play","",[this,id](const Json& a){ return res(captureScriptValues(id(a,"object")?id(a,"object"):primary()),"only while the scripts run"); },[this]{ return playing_; });
  reg("script.build","Build Scripts","Play","cmd+b",[this](const Json&){ script::BuildResult b=buildScripts(); Json j=res(b.ok,b.error.empty()?"build failed (see the console)":b.error); j.set("errors",b.errors); j.set("warnings",b.warnings); return j; },hasProject);
  reg("script.reload","Build + Reload Scripts","Play","",[this](const Json&){ std::string e; return res(buildAndReloadScripts(&e),e); },hasProject);
  reg("script.loadAssembly","Load Scripts Assembly","Play","",[this](const Json& a){ std::string e; return res(loadScriptAssembly(a["path"].asString(),&e),e); });
  reg("play.start","Play","Play","cmd+p",[this](const Json&){ std::string e; bool r=play(&e); return res(r,e); },[this]{ return !playing_; });
  reg("play.stop","Stop","Play","cmd+shift+p",[this](const Json&){ stop(); return ok(); },[this]{ return playing_; });
  reg("play.pause","Pause / Resume","Play","",[this](const Json&){ setPaused(!paused_); return ok(); },[this]{ return playing_; });
  reg("play.step","Step One Physics Frame","Play","",[this](const Json&){ return res(step(),"only available while playing and paused"); },[this]{ return playing_&&paused_; });
  reg("view.colliders","Toggle Collider Gizmos","View","",[this](const Json&){ showColliders=!showColliders; w_.touch(); return ok(); });
  reg("physics.logEvents","Log Physics Events","Play","",[this](const Json&){ logPhysicsEvents=!logPhysicsEvents; w_.touch(); return ok(); });
  reg("physics.addCollider","Add Collider","","",[this,id](const Json& a){ std::string e; bool r=addCollider(id(a,"id"),a["shape"].asString("box"),&e); return res(r,e); });
  reg("physics.fitCollider","Fit Collider To Model","","",[this,id](const Json& a){ std::string e; bool r=fitCollider(a["id"].isNumber()?id(a,"id"):primary(),&e); return res(r,e); });
  reg("physics.setLayerName","Set Layer Name","","",[this](const Json& a){ return res(a["layer"].isNumber()&&setLayerName(a["layer"].asInt(),a["name"].asString()),"invalid layer, or the simulation is running"); });
  reg("physics.setCollision","Set Layer Collision","","",[this](const Json& a){ return res(a["a"].isNumber()&&a["b"].isNumber()&&a["value"].isBool()&&setLayerCollision(a["a"].asInt(),a["b"].asInt(),a["value"].asBool()),"invalid layers"); });
  // ---- animation (Stage 7): preview / inspection / control of the selected object's Animator ----
  auto animOf=[this,id](const Json& a)->anim::Animator*{ ObjectId o=a["id"].isNumber()?id(a,"id"):primary(); return animationSystem().animator(o); };
  reg("terrain.collider","Add Terrain Collider","Terrain","",[this](const Json& a){ std::string e; bool r=terrainAction("collider",a,&e); return res(r,e); });
  reg("terrain.create","Create Terrain","Terrain","",[this](const Json& a){ std::string e; bool r=terrainAction("create",a,&e); return res(r,e); });
  reg("terrain.generate","Generate Terrain","Terrain","",[this](const Json& a){ std::string e; bool r=terrainAction("generate",a,&e); return res(r,e); });
  reg("terrain.import","Import Heightmap","Terrain","",[this](const Json& a){ std::string e; bool r=terrainAction("import",a,&e); return res(r,e); });
  reg("terrain.resample","Resample Terrain","Terrain","",[this](const Json& a){ std::string e; bool r=terrainAction("resample",a,&e); return res(r,e); });
  reg("terrain.brush","Sculpt","Terrain","",[this](const Json& a){ std::string e; bool r=terrainAction("brush",a,&e); return res(r,e); });
  reg("terrain.paint","Paint Layer","Terrain","",[this](const Json& a){ std::string e; bool r=terrainAction("paint",a,&e); return res(r,e); });
  reg("terrain.layerAdd","Add Terrain Layer","Terrain","",[this](const Json& a){ std::string e; bool r=terrainAction("layerAdd",a,&e); return res(r,e); });
  reg("terrain.layerSet","Edit Terrain Layer","Terrain","",[this](const Json& a){ std::string e; bool r=terrainAction("layerSet",a,&e); return res(r,e); });
  reg("terrain.layerRemove","Remove Terrain Layer","Terrain","",[this](const Json& a){ std::string e; bool r=terrainAction("layerRemove",a,&e); return res(r,e); });
  reg("terrain.rules","Paint By Rules","Terrain","",[this](const Json& a){ std::string e; bool r=terrainAction("rules",a,&e); return res(r,e); });
  reg("terrain.save","Save Terrain","Terrain","",[this](const Json& a){ std::string e; bool r=terrainAction("save",a,&e); return res(r,e); });
  reg("terrain.reload","Reload Terrain","Terrain","",[this](const Json& a){ std::string e; bool r=terrainAction("reload",a,&e); return res(r,e); });
  reg("vegetation.add","Add Vegetation Layer","Nature","",[this,id](const Json& a){ std::string e; bool r=addVegetation(a["id"].isNumber()?id(a,"id"):primary(),a["kind"].asString("conifer"),&e); return res(r,e); });
  reg("vegetation.wind","Vegetation Wind","Nature","",[this](const Json& a){ auto& s=vegetationSystem().settings; auto f=[&](const char* k,float& o,float lo,float hi){ if(a[k].isNumber()&&std::isfinite(a[k].asNumber())) o=std::max(lo,std::min(hi,a[k].asFloat())); }; f("direction",s.windDirection,-360.f,360.f); f("strength",s.windStrength,0.f,4.f); f("speed",s.windSpeed,0.f,10.f); f("distance",s.windDistance,0.f,1000.f); if(a["enabled"].isBool()) s.enabled=a["enabled"].asBool(); w_.touch(); return ok(); });
  reg("profiler.configure","Configure Profiler","Performance","",[this](const Json& a){ if(a["enabled"].isBool()) setProfiling(a["enabled"].asBool()); if(a["reset"].isBool()&&a["reset"].asBool()){ frameStats_.reset(); Profiler::instance().reset(); } if(a["targetFps"].isNumber()&&std::isfinite(a["targetFps"].asNumber())) frameStats_.setTargetFps(a["targetFps"].asNumber()); return ok(); });
  reg("render.features","Configure Advanced Rendering","Render","",[this](const Json& a){ std::string e; bool r=configureRenderFeatures(a,&e); return res(r,e); });
  reg("render.optimize","Configure Optimization (visibility, LOD, memory, AA)","Render","",[this](const Json& a){ std::string e; bool r=configureOptimization(a,&e); return res(r,e); });
  reg("performance.profile","Set Quality Profile","Performance","",[this](const Json& a){ if(!a["profile"].isString()) return res(false,"profile (balanced|quality|performance) required"); const std::string v=a["profile"].asString(); QualityProfile p; if(v=="balanced") p=QualityProfile::Balanced; else if(v=="quality") p=QualityProfile::Quality; else if(v=="performance") p=QualityProfile::Performance; else return res(false,"unknown profile"); const bool was=gov_.config().enabled; gov_.setProfile(p); GovernorConfig c=gov_.config(); c.enabled=was; gov_.setConfig(c); return ok(); });
  reg("performance.configure","Configure Performance Governor","Performance","",[this](const Json& a){ GovernorConfig c=gov_.config(); auto I=[&](const char* k,int& o,int lo,int hi){ if(a[k].isNumber()&&std::isfinite(a[k].asNumber())) o=std::max(lo,std::min(hi,a[k].asInt())); }; I("preferredFps",c.preferredFps,30,120); I("maxFps",c.maxFps,30,120); I("minLevel",c.minLevel,0,4); I("maxLevel",c.maxLevel,0,4); if(a["followThermal"].isBool()) c.followThermal=a["followThermal"].asBool(); if(a["followLowPower"].isBool()) c.followLowPower=a["followLowPower"].asBool(); if(a["allowFpsDrop"].isBool()) c.allowFpsDrop=a["allowFpsDrop"].asBool(); c.enabled=govOn_; gov_.setConfig(c); if(a["enabled"].isBool()) setGovernorEnabled(a["enabled"].asBool()); return ok(); });
  reg("performance.device","Simulate Device State","Performance","",[this](const Json& a){ int t=0; if(a["thermal"].isString()){ const std::string s=a["thermal"].asString(); t=-1; for(int i=0;i<4;i++) if(s==toString((ThermalState)i)) t=i; if(t<0) return res(false,"thermal must be nominal, fair, serious or critical"); } else t=(int)govIn_.thermal; setDeviceState((ThermalState)t,a["lowPower"].isBool()?a["lowPower"].asBool():govIn_.lowPower); return ok(); });
  reg("buoyancy.add","Add Buoyancy","Physics","",[this,id](const Json& a){ std::string e; bool r=addBuoyancy(a["id"].isNumber()?id(a,"id"):primary(),&e); return res(r,e); });
  reg("environment.add","Add Environment","Nature","",[this,id](const Json& a){ std::string e; bool r=addEnvironment(a["id"].isNumber()?id(a,"id"):primary(),&e); return res(r,e); });
  reg("environment.weather","Set Weather","Nature","",[this](const Json& a){ environment::EnvironmentSystem& es=environmentSystem(); WeatherKind k; if(!es.findActive()) return res(false,"no enabled Environment in the scene"); if(!a["weather"].isString()||!environment::weatherFromString(a["weather"].asString(),k)) return res(false,"weather must be clear, cloudy, overcast, rain, storm, snow or fog"); float sec=a["seconds"].isNumber()&&std::isfinite(a["seconds"].asNumber())?a["seconds"].asFloat():-1.f; beginGroup("Weather "+a["weather"].asString()); bool r=setProperty(es.findActive(),"Environment","weather",Json(a["weather"].asString())); if(r&&sec>=0.f) r=setProperty(es.findActive(),"Environment","transitionSeconds",Json(sec)); endGroup(); return res(r,r?"":"cannot set weather"); });
  reg("environment.time","Set Time Of Day","Nature","",[this](const Json& a){ environment::EnvironmentSystem& es=environmentSystem(); if(!es.findActive()) return res(false,"no enabled Environment in the scene"); if(!a["hours"].isNumber()||!std::isfinite(a["hours"].asNumber())) return res(false,"hours must be a finite number"); std::string e; bool r=setProperty(es.findActive(),"Environment","timeOfDay",Json(std::fmod(a["hours"].asFloat(),24.f)<0?std::fmod(a["hours"].asFloat(),24.f)+24.f:std::fmod(a["hours"].asFloat(),24.f)),&e); return res(r,e); });
  reg("environment.preview","Toggle Environment Preview","Nature","",[this](const Json&){ setEnvironmentPreview(!envPreview_); return ok(); });
  reg("environment.lightning","Trigger Lightning","Nature","",[this](const Json& a){ environment::EnvironmentSystem& es=environmentSystem(); if(!es.findActive()) return res(false,"no enabled Environment in the scene"); es.triggerLightning(a["distance"].isNumber()&&std::isfinite(a["distance"].asNumber())?a["distance"].asFloat():-1.f); return ok(); });
  reg("water.add","Add Water Body","Nature","",[this,id](const Json& a){ std::string e; bool r=addWater(a["id"].isNumber()?id(a,"id"):primary(),&e); return res(r,e); });
  reg("particles.preset","Apply Particle Preset","Particles","",[this,id](const Json& a){ std::string e; bool r=applyParticlePreset(a["id"].isNumber()?id(a,"id"):primary(),a["preset"].asString(),&e); return res(r,e); });
  reg("particles.preview","Toggle Particle Preview","Particles","",[this](const Json&){ setParticlePreview(!particlePreview_); return ok(); });
  reg("particles.play","Play Emitter","Particles","",[this,id](const Json& a){ if(!particles_||!particles_->running()) return fail("start Play mode or particle preview first"); return particles_->play(a["id"].isNumber()?id(a,"id"):primary())?ok():fail("no ParticleEmitter"); });
  reg("particles.stop","Stop Emitter","Particles","",[this,id](const Json& a){ if(!particles_||!particles_->running()) return fail("start Play mode or particle preview first"); return particles_->stopEmitter(a["id"].isNumber()?id(a,"id"):primary(),a["clear"].isBool()&&a["clear"].asBool())?ok():fail("no ParticleEmitter"); });
  reg("particles.burst","Burst","Particles","",[this,id](const Json& a){ if(!particles_||!particles_->running()) return fail("start Play mode or particle preview first"); int n=a["count"].isNumber()?(int)std::max(0.0,std::min(5000.0,a["count"].asNumber())):30; return particles_->burst(a["id"].isNumber()?id(a,"id"):primary(),n)?ok():fail("no ParticleEmitter"); });
  reg("particles.settings","Particle Limits","Particles","",[this](const Json& a){ auto& s=particleSystem().settings; auto f=[&](const char* k,float& o,float lo,float hi){ if(a[k].isNumber()&&std::isfinite(a[k].asNumber())) o=std::max(lo,std::min(hi,a[k].asFloat())); };
    if(a["maxTotalParticles"].isNumber()&&std::isfinite(a["maxTotalParticles"].asNumber())) s.maxTotalParticles=(size_t)std::max(0.0,std::min(200000.0,a["maxTotalParticles"].asNumber())); f("lodStart",s.lodStart,0.f,1e5f); f("lodEnd",s.lodEnd,0.f,1e5f); f("simDistance",s.simDistance,0.f,1e6f); f("timeScale",s.timeScale,0.f,8.f);
    if(a["frustumCull"].isBool()) s.frustumCull=a["frustumCull"].asBool(); w_.touch(); return ok(); });
  reg("nav.bake","Bake NavMesh (check)","Navigation","",[this](const Json& a){ AABB ar{{-50,-50,-50},{50,50,50}}; auto v=[&](const char* k,Vec3& o){ const Json& j=a[k]; if(j.isArray()&&j.size()==3&&j.at(0).isNumber()&&j.at(1).isNumber()&&j.at(2).isNumber()) o={j.at(0).asFloat(),j.at(1).asFloat(),j.at(2).asFloat()}; };
    v("min",ar.min); v("max",ar.max); std::string e; size_t n=bakeNavigation(ar,&e); Json j=e.empty()?ok():fail(e); j.set("cells",(uint64_t)n); return j; });
  reg("nav.settings","Navigation Settings","Navigation","",[this](const Json& a){ nav::NavSettings s=navigationSystem().mesh().settings(); auto f=[&](const char* k,float& o,float lo,float hi){ if(a[k].isNumber()&&std::isfinite(a[k].asNumber())) o=std::max(lo,std::min(hi,a[k].asFloat())); };
    f("cellSize",s.cellSize,.1f,4.f); f("agentRadius",s.agentRadius,0.f,4.f); f("agentHeight",s.agentHeight,.2f,10.f); f("maxSlope",s.maxSlopeDeg,0.f,89.f); f("stepHeight",s.stepHeight,0.f,2.f); navigationSystem().configure(s); w_.touch(); return ok(); });
  reg("audio.master","Master Volume","Audio","",[this](const Json& a){ if(!a["value"].isNumber()||!std::isfinite(a["value"].asNumber())) return fail("number expected"); audioSystem().setMasterVolume(std::max(0.f,std::min(4.f,a["value"].asFloat()))); w_.touch(); return ok(); });
  reg("audio.play","Play Audio Source","Audio","",[this,id](const Json& a){ ObjectId o=a["id"].isNumber()?id(a,"id"):primary(); if(!playing_) return fail("audio sources play in Play mode"); return audioSystem().play(o)?ok():fail("no AudioSource or clip failed to load"); });
  reg("audio.stop","Stop Audio Source","Audio","",[this,id](const Json& a){ ObjectId o=a["id"].isNumber()?id(a,"id"):primary(); return audioSystem().stopSource(o)?ok():fail("not playing"); });
  reg("anim.preview","Animation Preview","Animation","",[this](const Json&){ animPreview=!animPreview; w_.touch(); return ok(); });
  reg("anim.skeletons","Toggle Skeleton Overlay","View","",[this](const Json&){ showSkeletons=!showSkeletons; w_.touch(); return ok(); });
  reg("anim.allSkeletons","Show All Skeletons","View","",[this](const Json&){ showAllSkeletons=!showAllSkeletons; w_.touch(); return ok(); });
  reg("anim.logEvents","Log Animation Events","Animation","",[this](const Json&){ logAnimationEvents=!logAnimationEvents; w_.touch(); return ok(); });
  reg("anim.timeScale","Animation Time Scale","Animation","",[this](const Json& a){ if(!a["value"].isNumber()||!std::isfinite(a["value"].asNumber())) return fail("number expected"); animationSystem().settings.timeScale=std::max(0.f,std::min(8.f,a["value"].asFloat())); w_.touch(); return ok(); });
  reg("anim.addAnimator","Add Animator","Animation","",[this,id](const Json& a){ std::string e; bool r=addAnimator(a["id"].isNumber()?id(a,"id"):primary(),&e); return res(r,e); });
  reg("anim.testCharacter","Create Test Character","Animation","",[this](const Json&){ std::string e; ObjectId n=createTestCharacter(&e); Json j=okId(n); if(!n) j.set("error",e); return j; },hasProject);
  reg("anim.pause","Pause / Resume Animation","Animation","",[animOf,this](const Json& a){ anim::Animator* an=animOf(a); if(!an) return fail("no active animator on the object"); if(an->paused()) an->resume(); else an->pause(); w_.touch(); return ok(); });
  reg("anim.play","Play Clip","Animation","",[animOf,this](const Json& a){ anim::Animator* an=animOf(a); if(!an) return fail("no active animator on the object"); anim::PlayOptions po; po.fade=a["fade"].isNumber()?a["fade"].asFloat():.2f;
    if(a["time"].isNumber()) po.startTime=a["time"].asFloat(); if(a["speed"].isNumber()) po.speed=a["speed"].asFloat(); if(!an->play(a["clip"].asString(),po)) return fail("unknown clip '"+a["clip"].asString()+"'"); an->resume(); w_.touch(); return ok(); });
  reg("anim.stopDirect","Back To Controller","Animation","",[animOf,this](const Json& a){ anim::Animator* an=animOf(a); if(!an) return fail("no active animator on the object"); an->stopDirect(); w_.touch(); return ok(); });
  reg("anim.seek","Seek","Animation","",[animOf,this](const Json& a){ anim::Animator* an=animOf(a); if(!an||!a["time"].isNumber()||!std::isfinite(a["time"].asNumber())) return fail("active animator and a finite time expected"); an->seek(a["time"].asFloat(),a["layer"].asInt(0)); w_.touch(); return ok(); });
  reg("anim.speed","Animation Speed","Animation","",[animOf,this](const Json& a){ anim::Animator* an=animOf(a); if(!an||!a["value"].isNumber()||!std::isfinite(a["value"].asNumber())) return fail("active animator and a finite value expected"); an->setSpeed(a["value"].asFloat()); w_.touch(); return ok(); });
  reg("anim.setParam","Set Animator Parameter","Animation","",[animOf](const Json& a){ anim::Animator* an=animOf(a); if(!an) return fail("no active animator on the object"); const Json& v=a["value"]; float f=v.isBool()?(v.asBool()?1.f:0.f):v.asFloat();
    if(!(v.isBool()||v.isNumber())||!std::isfinite(f)) return fail("number or bool expected"); return res(an->setFloat(a["name"].asString(),f),"unknown parameter '"+a["name"].asString()+"'"); });
  reg("anim.trigger","Fire Animator Trigger","Animation","",[animOf](const Json& a){ anim::Animator* an=animOf(a); if(!an) return fail("no active animator on the object"); return res(an->setTrigger(a["name"].asString()),"unknown parameter '"+a["name"].asString()+"'"); });
  reg("anim.state","Go To State","Animation","",[animOf,this](const Json& a){ anim::Animator* an=animOf(a); if(!an) return fail("no active animator on the object"); bool r=an->crossFadeToState(a["layer"].asInt(0),a["state"].asString(),a["fade"].isNumber()?a["fade"].asFloat():.2f); w_.touch(); return res(r,"unknown state, or no controller"); });
  reg("player.move","Player Move","Play","",[this](const Json& a){ playerMove(a["x"].asFloat(),a["y"].asFloat()); return ok(); });
  reg("player.jump","Player Jump","Play","",[this](const Json&){ playerJump(); return ok(); });
  reg("player.look","Player Look","Play","",[this](const Json& a){ playerLook(a["dx"].asFloat(),a["dy"].asFloat()); return ok(); });
  reg("player.camera","Player Camera (first / second / third / next)","Play","",[this](const Json& a){ return res(playerSetCamera(a["mode"].asString("next")),"no active player (press Play with a Player object in the scene)"); });
  reg("log.clear","Clear Console","","",[](const Json&){ Log::instance().clear(); return ok(); });
  reg("scene.setSetting","Scene Setting","","",[this](const Json& a){
    for(auto& r:settingRefs(w_.settings)) if(a["key"].asString()==r.key){ const Json& v=a["value"];
      if(r.f){ if(!v.isNumber()||!std::isfinite(v.asNumber())) return fail("number expected"); *r.f=std::max(r.lo,std::min(r.hi,v.asFloat())); }
      else if(r.b){ if(!v.isBool()) return fail("bool expected"); *r.b=v.asBool(); }
      else { Vec3 c; if(!rdV3(v,c)) return fail("[r,g,b] expected"); *r.v={std::max(r.lo,std::min(r.hi,c.x)),std::max(r.lo,std::min(r.hi,c.y)),std::max(r.lo,std::min(r.hi,c.z))}; }
      dirty_=true; w_.touch(); return ok(); }
    return fail("unknown setting"); });
}
}
