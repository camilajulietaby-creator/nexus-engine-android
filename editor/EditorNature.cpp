// Stage 9.3 editor integration: vegetation + water (lazy systems, panels, add actions with kind defaults).
#include "Editor.h"
#include "../engine/core/Log.h"
namespace nx::editor {
vegetation::VegetationSystem& Editor::vegetationSystem(){ if(!veg_) veg_=std::make_unique<vegetation::VegetationSystem>(w_,&terrainSystem()); return *veg_; }
water::WaterSystem& Editor::waterSystem(){ if(!water_) water_=std::make_unique<water::WaterSystem>(w_,&terrainSystem()); return *water_; }
environment::EnvironmentSystem& Editor::environmentSystem(){ if(!env_) env_=std::make_unique<environment::EnvironmentSystem>(w_); return *env_; }
void Editor::updateNature(const Camera& cam){
  bool t=terrain_!=nullptr, v=veg_!=nullptr, wa=water_!=nullptr, en=env_!=nullptr;
  if(!(t&&v&&wa&&en)) for(ObjectId i:w_.allIds()){ const Object* o=w_.find(i); if(!o) continue; t=t||o->terrain; v=v||o->vegetation; wa=wa||o->water; en=en||o->environment; if(t&&v&&wa&&en) break; }
  if(t) terrainSystem().update(cam);
  // Environment overrides renderer.settings AFTER World::sync (done by the caller) and drives the wind of the vegetation, so it runs before them. The clock only runs in Play / preview.
  if(en){ auto& e=environmentSystem(); e.bindVegetation(veg_.get()); e.bindAudio(playing_?audio_.get():nullptr); const float dt=(float)std::max(0.0,std::min(.25,natureTime_-envLastT_)); envLastT_=natureTime_; e.update(cam,dt,playing_||envPreview_); }
  if(v) vegetationSystem().update(cam,natureTime_);
  if(v&&playing_&&sim_&&sim_->running()){ if(!vegPhys_){ vegPhys_=std::make_unique<vegetation::VegetationPhysics>(vegetationSystem()); vegPhys_->attach(sim_.get()); } vegPhys_->update(cam.position); }   // Stage 9.5: solid tree trunks around the camera / player
  if(wa) waterSystem().update(cam,natureTime_); }
bool Editor::addVegetation(ObjectId id,const std::string& kind,std::string* err){
  static const char* K[]={"conifer","broadleaf","bush","grass","flower"}; int ki=-1; for(int i=0;i<5;i++) if(kind==K[i]) ki=i;
  if(ki<0){ if(err)*err="unknown kind '"+kind+"' (conifer, broadleaf, bush, grass, flower)"; return false; } if(!w_.find(id)){ if(err)*err="no such object"; return false; }
  beginGroup("Vegetation "+kind); bool ok=true; if(!w_.hasComponent(id,"Vegetation")) ok=addComponent(id,"Vegetation",err);
  // kind defaults: density per 100 m2, scale, draw distance, LOD distance
  struct D{ float density,minS,maxS,draw,lod; } d[5]={{2,.8f,1.3f,160,60},{1.5f,.8f,1.2f,160,60},{4,.7f,1.4f,100,40},{300,.7f,1.2f,45,20},{20,.8f,1.2f,50,25}};
  if(ok) ok=setProperty(id,"Vegetation","kind",Json(kind),err)&&setProperty(id,"Vegetation","density",Json(d[ki].density),err)&&setProperty(id,"Vegetation","minScale",Json(d[ki].minS),err)&&setProperty(id,"Vegetation","maxScale",Json(d[ki].maxS),err)&&setProperty(id,"Vegetation","drawDistance",Json(d[ki].draw),err)&&setProperty(id,"Vegetation","lodDistance",Json(d[ki].lod),err);
  endGroup(); return ok; }
bool Editor::addWater(ObjectId id,std::string* err){ if(!w_.find(id)){ if(err)*err="no such object"; return false; } if(w_.hasComponent(id,"Water")){ if(err)*err="the object already has a Water component"; return false; } return addComponent(id,"Water",err); }
bool Editor::addEnvironment(ObjectId id,std::string* err){
  if(!w_.find(id)){ if(err)*err="no such object"; return false; }
  for(ObjectId o:w_.allIds()){ const Object* p=w_.find(o); if(p&&p->environment){ if(err)*err="the scene already has an Environment ("+p->name+"): only one is used"; return false; } }
  return addComponent(id,"Environment",err); }
bool Editor::addBuoyancy(ObjectId id,std::string* err){
  Object* o=w_.find(id); if(!o){ if(err)*err="no such object"; return false; } if(o->buoyancy){ if(err)*err="the object already has a Buoyancy component"; return false; }
  if(!o->rigidbody||!o->collider){ if(err)*err="Buoyancy needs a Rigidbody and a Collider on the same object"; return false; }
  const Vec3 sz=o->collider->shape==ColliderShape::Sphere?Vec3{o->collider->radius*2,o->collider->radius*2,o->collider->radius*2}:(o->collider->shape==ColliderShape::Capsule?Vec3{o->collider->radius*2,o->collider->height,o->collider->radius*2}:o->collider->size);
  beginGroup("Add Buoyancy"); bool ok=addComponent(id,"Buoyancy",err)&&setProperty(id,"Buoyancy","sizeX",Json(std::max(.05f,sz.x)),err)&&setProperty(id,"Buoyancy","sizeY",Json(std::max(.05f,sz.y)),err)&&setProperty(id,"Buoyancy","sizeZ",Json(std::max(.05f,sz.z)),err); endGroup(); return ok; }
Json Editor::environmentJson(){
  Json j=Json::object(); j.set("playing",playing_); j.set("preview",envPreview_); if(!env_) return j; const auto& s=env_->stats(); Json st=Json::object(); st.set("active",s.active); st.set("timeOfDay",s.timeOfDay); st.set("daylight",(double)s.daylight); st.set("cloud",(double)s.cloud); st.set("rain",(double)s.rain); st.set("snow",(double)s.snow); st.set("fogDensity",(double)s.fogDensity); st.set("wind",(double)s.windStrength); st.set("flash",(double)s.flash); st.set("precipParticles",(uint64_t)s.precipAlive); st.set("strikes",(uint64_t)s.strikes); st.set("thunders",(uint64_t)s.thunders); st.set("updateMs",s.updateMs);
  j.set("stats",st); j.set("object",(uint64_t)env_->activeObject()); j.set("weather",std::string(env_->activeObject()? environment::toString(env_->weather()):"")); Json is=Json::array(); for(auto& x:env_->issues()) is.push(x); j.set("issues",is); return j; }
void Editor::setGovernorEnabled(bool on){
  if(on==govOn_) return; govOn_=on; GovernorConfig c=gov_.config(); c.enabled=on; gov_.setConfig(c);
  if(on){ govBase_=w_.renderer().settings; gov_.reset(); }                   // the settings at this moment are what level 0 means
  else { gov_.apply(govBase_,w_.renderer().settings); QualityTargets t; t.particles=particles_.get(); t.terrain=terrain_.get(); t.vegetation=veg_.get(); t.water=water_.get(); t.environment=env_.get(); applyQualityPlan(QualityPlan::forLevel(0),t); }
  w_.touch(); }
void Editor::updateGovernor(float dt){
  if(profiling_){ frameStats_.push(dt*1000.0); Profiler::instance().endFrame(); }                       // Stage 10: frame statistics + CPU zones (editor frame time = dt of the frame loop)
  if(!govOn_) return; govIn_.frameMs=dt*1000.f; govIn_.gpuMs=0.f; gov_.update(govIn_); gov_.apply(govBase_,w_.renderer().settings);
  QualityTargets t; t.particles=particles_.get(); t.terrain=terrain_.get(); t.vegetation=veg_.get(); t.water=water_.get(); t.environment=env_.get(); applyQualityPlan(gov_.activePlan(),t); }
Json Editor::profilerJson(){ Json j=Json::object(); j.set("enabled",profiling_); j.set("frames",frameStats_.toJson()); j.set("zones",Profiler::instance().toJson()); return j; }
void Editor::setProfiling(bool on){ profiling_=on; Profiler::instance().setEnabled(on); if(!on){ frameStats_.reset(); Profiler::instance().reset(); } }
Json Editor::performanceJson(){
  const auto& s=gov_.state(); const auto& c=gov_.config(); Json j=Json::object(); j.set("enabled",govOn_); j.set("level",s.level); j.set("targetFps",s.targetFps); j.set("fpsCap",s.fpsCap); j.set("budgetMs",(double)s.budgetMs); j.set("avgMs",(double)s.avgMs); j.set("changes",(uint64_t)s.changes); j.set("fpsChanges",(uint64_t)s.fpsChanges);
  j.set("thermal",std::string(toString(govIn_.thermal))); j.set("lowPower",govIn_.lowPower); j.set("throttledByThermal",s.throttledByThermal); j.set("throttledByPower",s.throttledByPower); j.set("maxFps",c.maxFps); j.set("preferredFps",c.preferredFps); j.set("minLevel",c.minLevel); j.set("maxLevel",c.maxLevel); j.set("profile",std::string(toString(c.profile))); j.set("lodBias",(double)gov_.activePlan().lodBias); j.set("renderScale",(double)gov_.activePlan().renderScaleMax); return j; }
Json Editor::vegetationJson(){
  Json j=Json::object(); j.set("playing",playing_); if(!veg_) return j; const auto& s=veg_->stats(); Json st=Json::object(); st.set("layers",(uint64_t)s.layers); st.set("instances",(uint64_t)s.instances); st.set("active",(uint64_t)s.active); st.set("slots",(uint64_t)s.slots); st.set("drawables",(uint64_t)s.drawables); st.set("windAnimated",(uint64_t)s.windAnimated); st.set("refused",(uint64_t)s.refused); st.set("rescatters",(uint64_t)s.rescatters); st.set("scatterMs",s.scatterMs); st.set("updateMs",s.updateMs); j.set("stats",st);
  Json w=Json::object(); w.set("enabled",veg_->settings.enabled); w.set("direction",veg_->settings.windDirection); w.set("strength",veg_->settings.windStrength); w.set("speed",veg_->settings.windSpeed); w.set("distance",veg_->settings.windDistance); j.set("wind",w);
  Json is=Json::array(); for(auto& x:veg_->issues()) is.push(x); j.set("issues",is); return j; }
Json Editor::waterJson(){
  Json j=Json::object(); j.set("playing",playing_); if(!water_) return j; const auto& s=water_->stats(); Json st=Json::object(); st.set("bodies",(uint64_t)s.bodies); st.set("animated",(uint64_t)s.animated); st.set("frozen",(uint64_t)s.frozen); st.set("vertices",(uint64_t)s.vertices); st.set("bakes",(uint64_t)s.bakes); st.set("updateMs",s.updateMs); j.set("stats",st);
  Json is=Json::array(); for(auto& x:water_->issues()) is.push(x); j.set("issues",is); return j; }
}
namespace nx::editor {
// Stage 9.5: switches of the advanced rendering features. Runtime-only (not saved in the scene): volumetric fog is a renderer setting, the rest live in the nature systems.
Json Editor::renderFeaturesJson(){
  const RenderSettings& s=w_.renderer().settings; Json j=Json::object(); j.set("splatShader",terrainSystem().splatShader); j.set("impostors",vegetationSystem().settings.impostors); j.set("gpuWind",vegetationSystem().settings.gpuWind);
  j.set("waterReflections",waterSystem().reflections); j.set("waterRefraction",waterSystem().refraction); j.set("volumetricFog",s.volFog.enabled); j.set("volumetricDensity",(double)s.volFog.density); j.set("volumetricSteps",(int)s.volFog.steps);
  j.set("planarReflectionActive",s.water.planarReflection); j.set("refractionActive",s.water.refraction); return j; }
bool Editor::configureRenderFeatures(const Json& a,std::string* err){
  auto B=[&](const char* k,bool& o){ if(a[k].isBool()) o=a[k].asBool(); };
  for(const char* k:{"volumetricDensity","volumetricSteps"}) if(a[k].isNumber()&&!std::isfinite(a[k].asNumber())){ if(err) *err=std::string(k)+" must be finite"; return false; }
  B("splatShader",terrainSystem().splatShader); B("impostors",vegetationSystem().settings.impostors); B("gpuWind",vegetationSystem().settings.gpuWind);
  B("waterReflections",waterSystem().reflections); B("waterRefraction",waterSystem().refraction);
  RenderSettings& s=w_.renderer().settings; B("volumetricFog",s.volFog.enabled);
  if(a["volumetricDensity"].isNumber()) s.volFog.density=std::max(0.f,std::min(2.f,(float)a["volumetricDensity"].asNumber()));
  if(a["volumetricSteps"].isNumber()) s.volFog.steps=(uint32_t)std::max(4,std::min(64,a["volumetricSteps"].asInt()));
  w_.touch(); return true; }

// Stage 10.2: visibility / LOD / memory / AA / dynamic resolution switches and a live read-out. Runtime-only like the other render switches.
Json Editor::optimizationJson(){
  Renderer& r=w_.renderer(); const RenderSettings& s=r.settings; const RenderStats& st=r.stats(); Json j=Json::object();
  Json v=Json::object(); v.set("bvh",s.visibility.bvh); v.set("bvhMinDrawables",(uint64_t)s.visibility.bvhMinDrawables); v.set("occlusion",s.visibility.occlusion); v.set("smallObjectPixels",(double)s.visibility.smallObjectPixels); v.set("bvhNodes",(uint64_t)st.bvhNodes); v.set("bvhVisited",(uint64_t)st.bvhVisited); v.set("occluders",(uint64_t)st.occluders); v.set("occluded",(uint64_t)st.occluded); v.set("smallCulled",(uint64_t)st.smallCulled); j.set("visibility",v);
  Json l=Json::object(); l.set("enabled",s.lod.enabled); l.set("bias",(double)s.lod.bias); l.set("useScreenSize",s.lod.useScreenSize); l.set("crossFade",s.lod.crossFade); l.set("fadeSeconds",(double)s.lod.fadeSeconds); l.set("shadowLodOffset",(uint64_t)s.lod.shadowLodOffset); l.set("switches",(uint64_t)st.lodSwitches); l.set("fading",(uint64_t)st.lodFading); l.set("culled",(uint64_t)st.lodCulled); l.set("triangles",(uint64_t)st.triangles); j.set("lod",l);
  Json m=Json::object(); m.set("streaming",s.memory.streaming); m.set("compression",s.memory.compression); m.set("streamMaxMBPerFrame",(uint64_t)s.memory.streamMaxMBPerFrame); m.set("textureBytes",(uint64_t)st.textureBytes); m.set("meshBytes",(uint64_t)st.meshBytes); m.set("textureSavedBytes",(uint64_t)st.textureSavedBytes); m.set("pressure",(uint64_t)st.memoryPressure); { Json bj; if(Json::parse(r.memory().toJson(),bj)) m.set("budget",bj); } j.set("memory",m);
  Json a=Json::object(); a.set("antiAliasing",std::string(s.antiAliasing==AntiAliasing::FXAA?"fxaa":"none")); a.set("quality",std::string(s.aaQuality==AaQuality::Low?"low":s.aaQuality==AaQuality::High?"high":"medium")); a.set("renderScale",(double)s.renderScale); a.set("dynamicResolution",s.dynamicResolution.enabled); a.set("dynMinScale",(double)s.dynamicResolution.minScale); a.set("dynTargetMs",(double)s.dynamicResolution.targetFrameMs); j.set("aa",a);
  return j; }
bool Editor::configureOptimization(const Json& a,std::string* err){
  for(const char* k:{"lodBias","fadeSeconds","renderScale","dynMinScale","dynTargetMs","smallObjectPixels","streamMaxMBPerFrame"}) if(a[k].isNumber()&&!std::isfinite(a[k].asNumber())){ if(err) *err=std::string(k)+" must be finite"; return false; }
  RenderSettings& s=w_.renderer().settings;
  auto B=[&](const char* k,bool& o){ if(a[k].isBool()) o=a[k].asBool(); };
  auto F=[&](const char* k,float& o,float lo,float hi){ if(a[k].isNumber()) o=std::max(lo,std::min(hi,(float)a[k].asNumber())); };
  B("bvh",s.visibility.bvh); B("occlusion",s.visibility.occlusion); F("smallObjectPixels",s.visibility.smallObjectPixels,0.f,64.f);
  B("lod",s.lod.enabled); F("lodBias",s.lod.bias,.1f,4.f); B("lodScreenSize",s.lod.useScreenSize); B("crossFade",s.lod.crossFade); F("fadeSeconds",s.lod.fadeSeconds,0.f,2.f);
  B("streaming",s.memory.streaming); B("compression",s.memory.compression); if(a["streamMaxMBPerFrame"].isNumber()) s.memory.streamMaxMBPerFrame=(uint32_t)std::max(1,std::min(64,a["streamMaxMBPerFrame"].asInt()));
  if(a["antiAliasing"].isString()){ const std::string v=a["antiAliasing"].asString(); if(v=="none") s.antiAliasing=AntiAliasing::None; else if(v=="fxaa") s.antiAliasing=AntiAliasing::FXAA; else { if(err) *err="antiAliasing must be none or fxaa (MSAA/TAA are not implemented)"; return false; } }
  if(a["aaQuality"].isString()){ const std::string v=a["aaQuality"].asString(); if(v=="low") s.aaQuality=AaQuality::Low; else if(v=="medium") s.aaQuality=AaQuality::Medium; else if(v=="high") s.aaQuality=AaQuality::High; else { if(err) *err="aaQuality must be low, medium or high"; return false; } }
  F("renderScale",s.renderScale,.25f,1.f); B("dynamicResolution",s.dynamicResolution.enabled); F("dynMinScale",s.dynamicResolution.minScale,.25f,1.f); F("dynTargetMs",s.dynamicResolution.targetFrameMs,4.f,66.f);
  if(govOn_) govBase_=s;                                                                // an explicit user change redefines what level 0 means
  w_.touch(); return true; }
}
