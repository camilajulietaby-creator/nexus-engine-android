#include "SceneFile.h"
#include "../core/FileIO.h"
#include "../core/Log.h"
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <set>
namespace nx {
static Json v3(Vec3 v){ Json a=Json::array(); a.push(v.x); a.push(v.y); a.push(v.z); return a; }
static bool rdV3(const Json& j,Vec3& o){ if(!j.isArray()||j.size()!=3) return false; for(int i=0;i<3;i++) if(!j.at(i).isNumber()||!std::isfinite(j.at(i).asNumber())) return false; o={j.at(0).asFloat(),j.at(1).asFloat(),j.at(2).asFloat()}; return true; }
static Json settingsToJson(const SceneSettings& s){
  Json j=Json::object(); Json sky=Json::object(); const SkySettings& k=s.sky;
  sky.set("dynamic",k.dynamic); sky.set("timeOfDay",k.timeOfDay); sky.set("latitudeDeg",k.latitudeDeg); sky.set("dayOfYear",k.dayOfYear); sky.set("northDeg",k.northDeg);
  sky.set("sunDirectionOverride",v3(k.sunDirectionOverride)); sky.set("sunIntensity",k.sunIntensity); sky.set("skyIntensity",k.skyIntensity);
  sky.set("sunDiskSize",k.sunDiskSize); sky.set("sunDrivesDirectionalLight",k.sunDrivesDirectionalLight); sky.set("ambientIntensity",k.ambientIntensity); j.set("sky",sky);
  Json fog=Json::object(); const FogSettings& f=s.fog;
  fog.set("enabled",f.enabled); fog.set("color",v3(f.color)); fog.set("density",f.density); fog.set("heightFalloff",f.heightFalloff); fog.set("heightOffset",f.heightOffset);
  fog.set("startDistance",f.startDistance); fog.set("maxOpacity",f.maxOpacity); fog.set("tintFromSky",f.tintFromSky); j.set("fog",fog);
  j.set("exposureCompensation",s.exposureCompensation);
  Json ph=Json::object(); const ScenePhysicsSettings& p=s.physics; ph.set("gravity",v3(p.gravity)); ph.set("fixedTimestep",p.fixedDt); ph.set("maxStepsPerFrame",p.maxStepsPerFrame);
  Json names=Json::array(), mat=Json::array(); for(int i=0;i<32;i++){ names.push(p.layerNames[i]); mat.push((uint64_t)p.matrix[i]); } ph.set("layerNames",names); ph.set("layerMatrix",mat); j.set("physics",ph);
  return j;
}
static float fin(const Json& j,float d){ return j.isNumber()&&std::isfinite(j.asNumber())?j.asFloat():d; }
static SceneSettings settingsFromJson(const Json& j){
  SceneSettings s; const Json& k=j["sky"]; SkySettings& a=s.sky;
  a.dynamic=k["dynamic"].asBool(a.dynamic); a.timeOfDay=fin(k["timeOfDay"],a.timeOfDay); a.latitudeDeg=fin(k["latitudeDeg"],a.latitudeDeg); a.dayOfYear=fin(k["dayOfYear"],a.dayOfYear);
  a.northDeg=fin(k["northDeg"],a.northDeg); rdV3(k["sunDirectionOverride"],a.sunDirectionOverride); a.sunIntensity=fin(k["sunIntensity"],a.sunIntensity);
  a.skyIntensity=fin(k["skyIntensity"],a.skyIntensity); a.sunDiskSize=fin(k["sunDiskSize"],a.sunDiskSize);
  a.sunDrivesDirectionalLight=k["sunDrivesDirectionalLight"].asBool(a.sunDrivesDirectionalLight); a.ambientIntensity=fin(k["ambientIntensity"],a.ambientIntensity);
  const Json& f=j["fog"]; FogSettings& g=s.fog;
  g.enabled=f["enabled"].asBool(g.enabled); rdV3(f["color"],g.color); g.density=fin(f["density"],g.density); g.heightFalloff=fin(f["heightFalloff"],g.heightFalloff);
  g.heightOffset=fin(f["heightOffset"],g.heightOffset); g.startDistance=fin(f["startDistance"],g.startDistance); g.maxOpacity=fin(f["maxOpacity"],g.maxOpacity);
  g.tintFromSky=f["tintFromSky"].asBool(g.tintFromSky); s.exposureCompensation=fin(j["exposureCompensation"],0.f);
  const Json& ph=j["physics"]; ScenePhysicsSettings& p=s.physics;                                     // absent (version 1 files) -> defaults; invalid values keep the default
  { Vec3 gv; if(rdV3(ph["gravity"],gv)&&std::fabs(gv.x)<1e4f&&std::fabs(gv.y)<1e4f&&std::fabs(gv.z)<1e4f) p.gravity=gv; }
  { float dt=fin(ph["fixedTimestep"],p.fixedDt); if(dt>=1.f/1000.f&&dt<=.1f) p.fixedDt=dt; }
  { int m=ph["maxStepsPerFrame"].isNumber()?ph["maxStepsPerFrame"].asInt(p.maxStepsPerFrame):p.maxStepsPerFrame; if(m>=1&&m<=64) p.maxStepsPerFrame=m; }
  if(ph["layerNames"].isArray()) for(size_t i=0;i<32&&i<ph["layerNames"].size();i++) if(ph["layerNames"].at(i).isString()) p.layerNames[i]=ph["layerNames"].at(i).asString().substr(0,48);
  if(ph["layerMatrix"].isArray()&&ph["layerMatrix"].size()==32){ bool good=true; for(int i=0;i<32;i++){ const Json& e=ph["layerMatrix"].at(i); if(!e.isNumber()||e.asNumber()<0||e.asNumber()>4294967295.0) good=false; }
    if(good){ for(int i=0;i<32;i++) p.matrix[i]=(uint32_t)ph["layerMatrix"].at(i).asNumber();
      for(int a=0;a<32;a++) for(int b=0;b<a;b++){ bool c=p.collides(a,b)&&p.collides(b,a); p.setCollides(a,b,c); } } }                    // keep the matrix symmetric
  return s;
}
Json sceneToJson(World& w,const Json* editorExtra){
  Json j=Json::object(); j.set("format","nexus-scene"); j.set("version",kSceneFormatVersion); j.set("minReaderVersion",1);
  j.set("name",w.sceneName); j.set("settings",settingsToJson(w.settings)); j.set("nextObjectId",w.nextObjectId());
  j.set("activeCamera",(uint64_t)w.activeCamera);
  Json objs=Json::array();
  for(ObjectId id:w.allIds()){ ObjectState s=w.capture(id); Json o=Json::object();
    o.set("id",(uint64_t)s.id); o.set("name",s.name); o.set("parent",(uint64_t)s.parent); o.set("visible",s.visible); o.set("locked",s.locked);
    Json t=Json::object(); t.set("position",v3(s.tr.position)); Json q=Json::array(); q.push(s.tr.rotation.x); q.push(s.tr.rotation.y); q.push(s.tr.rotation.z); q.push(s.tr.rotation.w);
    t.set("rotation",q); t.set("scale",v3(s.tr.scale)); o.set("transform",t); o.set("components",s.components); objs.push(o); }
  j.set("objects",objs);
  if(editorExtra&&!editorExtra->isNull()) j.set("editor",*editorExtra);
  return j;
}
SceneLoadResult sceneFromJson(World& w,const Json& j,Json* editorOut){
  SceneLoadResult r; auto fail=[&](const std::string& m){ r.ok=false; r.error=m; return r; };
  if(!j.isObject()||j["format"].asString()!="nexus-scene") return fail("not a nexus-scene document");
  if(!j["version"].isNumber()||j["version"].asInt(0)<1) return fail("missing or invalid 'version'");
  r.version=j["version"].asInt(); int minReader=j["minReaderVersion"].isNumber()?j["minReaderVersion"].asInt(r.version):r.version;
  if(minReader>kSceneFormatVersion) return fail("scene requires reader version "+std::to_string(minReader)+" (this build supports "+std::to_string(kSceneFormatVersion)+")");
  if(r.version>kSceneFormatVersion) r.warnings.push_back("scene version "+std::to_string(r.version)+" is newer than supported "+std::to_string(kSceneFormatVersion)+"; unknown data ignored");
  if(!j["objects"].isArray()) return fail("'objects' must be an array");
  // ---- phase 1: validate into a staging list (the world is untouched) ----
  std::vector<ObjectState> list; std::set<ObjectId> ids; ObjectId maxId=0;
  for(size_t i=0;i<j["objects"].size();i++){
    const Json& o=j["objects"].at(i); std::string where="objects["+std::to_string(i)+"]";
    if(!o.isObject()) return fail(where+" is not an object");
    if(!o["id"].isNumber()||o["id"].asNumber()<1||o["id"].asNumber()!=std::floor(o["id"].asNumber())||o["id"].asNumber()>9e15) return fail(where+": invalid id");
    ObjectState s; s.id=o["id"].asU64(); if(!ids.insert(s.id).second) return fail(where+": duplicate id "+std::to_string(s.id));
    maxId=std::max(maxId,s.id); s.name=o["name"].asString("Object"); s.parent=o["parent"].asU64(0); s.visible=o["visible"].asBool(true); s.locked=o["locked"].asBool(false);
    const Json& t=o["transform"];
    if(!t.isNull()){
      if(t.has("position")&&!rdV3(t["position"],s.tr.position)) return fail(where+": invalid transform.position");
      if(t.has("scale")&&!rdV3(t["scale"],s.tr.scale)) return fail(where+": invalid transform.scale");
      if(t.has("rotation")){ const Json& q=t["rotation"]; if(!q.isArray()||q.size()!=4) return fail(where+": invalid transform.rotation");
        for(int k=0;k<4;k++) if(!q.at(k).isNumber()||!std::isfinite(q.at(k).asNumber())) return fail(where+": invalid transform.rotation");
        s.tr.rotation=Quat{q.at(0).asFloat(),q.at(1).asFloat(),q.at(2).asFloat(),q.at(3).asFloat()}.normalized(); }
    }
    if(!o["components"].isNull()&&!o["components"].isObject()) return fail(where+": 'components' must be an object");
    s.components=o["components"].isObject()?o["components"]:Json::object();
    list.push_back(std::move(s));
  }
  std::map<ObjectId,size_t> pos; for(size_t i=0;i<list.size();i++) pos[list[i].id]=i;
  for(auto& s:list){
    if(s.parent&&!pos.count(s.parent)){ r.warnings.push_back("object "+std::to_string(s.id)+": parent "+std::to_string(s.parent)+" does not exist; moved to the scene root"); s.parent=0; }
  }
  for(auto& s:list){ ObjectId cur=s.parent; size_t steps=0; while(cur){ if(cur==s.id||++steps>list.size()) return fail("hierarchy cycle involving object "+std::to_string(s.id)); cur=list[pos[cur]].parent; } }
  // ---- phase 2: commit ----
  w.clear();
  w.sceneName=j["name"].asString("Untitled"); w.settings=settingsFromJson(j["settings"]);
  std::map<ObjectId,std::vector<size_t>> kids; std::vector<size_t> roots;
  for(size_t i=0;i<list.size();i++) (list[i].parent?kids[list[i].parent]:roots).push_back(i);
  std::vector<std::pair<size_t,int>> order; std::vector<std::pair<size_t,int>> st; for(size_t k=roots.size();k-->0;) st.push_back({roots[k],(int)k});
  while(!st.empty()){ auto [i,idx]=st.back(); st.pop_back(); order.push_back({i,idx}); auto& ch=kids[list[i].id]; for(size_t k=ch.size();k-->0;) st.push_back({ch[k],(int)k}); }
  for(auto& [i,idx]:order){ ObjectState s=list[i]; s.index=idx; if(!w.restore(s,&r.warnings)) return fail("internal error restoring object "+std::to_string(s.id)); }
  w.reserveIds(std::max<ObjectId>(maxId+1,j["nextObjectId"].asU64(1)));
  ObjectId ac=j["activeCamera"].asU64(0); const Object* co=w.find(ac); w.activeCamera=(co&&co->camera)?ac:0;
  if(ac&&!w.activeCamera) r.warnings.push_back("activeCamera "+std::to_string(ac)+" is not a camera object; using the editor camera");
  if(editorOut) *editorOut=j["editor"];
  w.refreshTransforms(); r.missing=w.findMissingResources();
  for(auto& m:r.missing) r.warnings.push_back("missing "+m.kind+": "+m.path+" (used by '"+m.usedByName+"')");
  r.ok=true; return r;
}
bool saveSceneFile(World& w,const std::string& abs,std::string* err,const Json* extra){
  namespace fs=std::filesystem; std::error_code ec; fs::path p(abs); if(p.has_parent_path()) fs::create_directories(p.parent_path(),ec);
  std::string text=sceneToJson(w,extra).dump(2)+"\n", tmp=abs+".tmp";
  FILE* f=std::fopen(tmp.c_str(),"wb"); if(!f){ if(err)*err="cannot write "+tmp; return false; }
  bool ok=std::fwrite(text.data(),1,text.size(),f)==text.size(); ok=(std::fclose(f)==0)&&ok;
  if(ok){ fs::rename(tmp,p,ec); ok=!ec; }
  if(!ok){ fs::remove(tmp,ec); if(err)*err="cannot save "+abs; }
  return ok;
}
SceneLoadResult loadSceneFile(World& w,const std::string& abs,Json* extra){
  std::string text,e; SceneLoadResult r;
  if(!readWholeFile(abs,text,&e)){ r.error=e; return r; }
  Json j; if(!Json::parse(text,j,&e)){ r.error=abs+": "+e; return r; }
  return sceneFromJson(w,j,extra);
}
}
