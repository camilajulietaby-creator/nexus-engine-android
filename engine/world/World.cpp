#include "World.h"
#include "../core/Log.h"
#include <algorithm>
#include <cmath>
#include <filesystem>
namespace nx {
namespace fs=std::filesystem;
const char* toString(PrimitiveKind k){ switch(k){ case PrimitiveKind::Cube: return "cube"; case PrimitiveKind::Sphere: return "sphere"; case PrimitiveKind::Plane: return "plane"; } return "cube"; }
static bool parsePrimitive(const std::string& s,PrimitiveKind& k){
  if(s=="cube") k=PrimitiveKind::Cube; else if(s=="sphere") k=PrimitiveKind::Sphere; else if(s=="plane") k=PrimitiveKind::Plane; else return false; return true; }
static float clampf(float v,float lo,float hi){ return v<lo?lo:(v>hi?hi:v); }
static Json vec3Json(Vec3 v){ Json a=Json::array(); a.push(v.x); a.push(v.y); a.push(v.z); return a; }
static bool jsonVec3(const Json& j,Vec3& out){
  if(!j.isArray()||j.size()!=3) return false;
  for(int i=0;i<3;i++) if(!j.at(i).isNumber()||!std::isfinite(j.at(i).asNumber())) return false;
  out={j.at(0).asFloat(),j.at(1).asFloat(),j.at(2).asFloat()}; return true; }
const char* toString(ColliderShape k){ switch(k){ case ColliderShape::Box: return "box"; case ColliderShape::Sphere: return "sphere"; case ColliderShape::Capsule: return "capsule"; case ColliderShape::Plane: return "plane"; case ColliderShape::Mesh: return "mesh"; } return "box"; }
const char* toString(RootMotionMode m){ switch(m){ case RootMotionMode::None: return "none"; case RootMotionMode::Transform: return "transform"; case RootMotionMode::Character: return "character"; } return "none"; }
static const char* kLightTypes[3]={"directional","point","spot"};

// ================================================================================================ schema registry
static PropDef floatProp(const char* key,const char* label,float lo,float hi,std::function<float(const Object&)> g,std::function<void(Object&,float)> s){
  PropDef p; p.key=key; p.label=label; p.type=PropType::Float; p.min=lo; p.max=hi;
  p.get=[g](const Object& o){ return Json(g(o)); };
  p.set=[s,lo,hi](Object& o,const Json& v){ if(!v.isNumber()||!std::isfinite(v.asNumber())) return false; float f=v.asFloat(); if(hi>lo) f=clampf(f,lo,hi); s(o,f); return true; };
  return p; }
static PropDef boolProp(const char* key,const char* label,std::function<bool(const Object&)> g,std::function<void(Object&,bool)> s){
  PropDef p; p.key=key; p.label=label; p.type=PropType::Bool; p.get=[g](const Object& o){ return Json(g(o)); };
  p.set=[s](Object& o,const Json& v){ if(!v.isBool()) return false; s(o,v.asBool()); return true; }; return p; }
static PropDef intProp(const char* key,const char* label,int lo,int hi,std::function<int(const Object&)> g,std::function<void(Object&,int)> s){
  PropDef p; p.key=key; p.label=label; p.type=PropType::Int; p.min=(float)lo; p.max=(float)hi; p.get=[g](const Object& o){ return Json(g(o)); };
  p.set=[s,lo,hi](Object& o,const Json& v){ if(!v.isNumber()||!std::isfinite(v.asNumber())||v.asNumber()!=std::floor(v.asNumber())) return false; double d=v.asNumber(); int i=(int)std::max<double>(lo,std::min<double>(hi,d)); s(o,i); return true; }; return p; }
static PropDef vec3Prop(const char* key,const char* label,PropType t,float lo,float hi,std::function<Vec3(const Object&)> g,std::function<void(Object&,Vec3)> s){
  PropDef p; p.key=key; p.label=label; p.type=t; p.min=lo; p.max=hi; p.get=[g](const Object& o){ return vec3Json(g(o)); };
  p.set=[s,lo,hi](Object& o,const Json& v){ Vec3 x; if(!jsonVec3(v,x)) return false;
    if(hi>lo) x={clampf(x.x,lo,hi),clampf(x.y,lo,hi),clampf(x.z,lo,hi)};
    s(o,x); return true; }; return p; }
static PropDef stringProp(const char* key,const char* label,PropType t,const char* kind,std::function<std::string(const Object&)> g,std::function<void(Object&,const std::string&)> s){
  PropDef p; p.key=key; p.label=label; p.type=t; p.pathKind=kind?kind:"";
  p.get=[g](const Object& o){ return Json(g(o)); };
  p.set=[s](Object& o,const Json& v){ if(!v.isString()) return false; std::string x=v.asString(); std::replace(x.begin(),x.end(),'\\','/'); s(o,x); return true; }; return p; }

void appendStage9Schemas(std::vector<ComponentSchema>& v);
void appendStage93Schemas(std::vector<ComponentSchema>& v);
static std::vector<ComponentSchema> buildSchemas(){
  std::vector<ComponentSchema> v;
  { ComponentSchema c; c.name="MeshRenderer"; c.conflicts={"Model"};
    c.has=[](const Object& o){ return o.mesh.has_value(); }; c.add=[](Object& o){ if(!o.mesh) o.mesh=MeshRendererC{}; }; c.remove=[](Object& o){ o.mesh.reset(); };
    PropDef p; p.key="primitive"; p.label="Primitive"; p.type=PropType::Enum; p.options={"cube","sphere","plane"};
    p.get=[](const Object& o){ return Json(toString(o.mesh->primitive)); };
    p.set=[](Object& o,const Json& j){ PrimitiveKind k; if(!j.isString()||!parsePrimitive(j.asString(),k)) return false; o.mesh->primitive=k; return true; };
    c.props.push_back(p);
    c.props.push_back(stringProp("material","Material (.nxmat)",PropType::Path,"material",[](const Object& o){ return o.mesh->material; },[](Object& o,const std::string& s){ o.mesh->material=s; }));
    c.props.push_back(boolProp("castShadows","Cast shadows",[](const Object& o){ return o.mesh->castShadows; },[](Object& o,bool b){ o.mesh->castShadows=b; }));
    v.push_back(std::move(c)); }
  { ComponentSchema c; c.name="Model"; c.conflicts={"MeshRenderer"};
    c.has=[](const Object& o){ return o.model.has_value(); }; c.add=[](Object& o){ if(!o.model) o.model=ModelC{}; }; c.remove=[](Object& o){ o.model.reset(); };
    c.props.push_back(stringProp("path","Model file",PropType::Path,"model",[](const Object& o){ return o.model->path; },[](Object& o,const std::string& s){ o.model->path=s; }));
    PropDef p; p.key="materialOverrides"; p.label="Material overrides"; p.type=PropType::Raw;
    p.get=[](const Object& o){ Json j=Json::object(); for(auto& kv:o.model->materialOverrides) j.set(std::to_string(kv.first),kv.second); return j; };
    p.set=[](Object& o,const Json& j){ if(!j.isObject()) return false; std::map<int,std::string> m;
      for(auto& kv:j.members()){ if(kv.first.empty()||kv.first.size()>6||!kv.second.isString()) return false;
        for(char ch:kv.first) if(ch<'0'||ch>'9') return false;
        if(!kv.second.asString().empty()) m[std::atoi(kv.first.c_str())]=kv.second.asString(); }
      o.model->materialOverrides=m; return true; };
    c.props.push_back(p); v.push_back(std::move(c)); }
  { ComponentSchema c; c.name="Light";
    c.has=[](const Object& o){ return o.light.has_value(); }; c.add=[](Object& o){ if(!o.light){ LightC l; l.desc.type=LightType::Point; l.desc.intensity=100.f; l.desc.range=10.f; o.light=l; } }; c.remove=[](Object& o){ o.light.reset(); };
    PropDef t; t.key="type"; t.label="Type"; t.type=PropType::Enum; t.options={"directional","point","spot"};
    t.get=[](const Object& o){ return Json(kLightTypes[(int)o.light->desc.type]); };
    t.set=[](Object& o,const Json& j){ if(!j.isString()) return false; for(int i=0;i<3;i++) if(j.asString()==kLightTypes[i]){ o.light->desc.type=(LightType)i; return true; } return false; };
    c.props.push_back(t);
    c.props.push_back(vec3Prop("color","Color",PropType::Color3,0.f,1.f,[](const Object& o){ return o.light->desc.color; },[](Object& o,Vec3 x){ o.light->desc.color=x; }));
    c.props.push_back(floatProp("intensity","Intensity",0.f,1e6f,[](const Object& o){ return o.light->desc.intensity; },[](Object& o,float f){ o.light->desc.intensity=f; }));
    { PropDef p=floatProp("range","Range",.01f,1e5f,[](const Object& o){ return o.light->desc.range; },[](Object& o,float f){ o.light->desc.range=f; });
      p.visible=[](const Object& o){ return o.light->desc.type!=LightType::Directional; }; c.props.push_back(p); }
    { PropDef p=floatProp("innerCone","Inner cone (deg)",0.f,89.f,[](const Object& o){ return o.light->desc.innerConeDeg; },
        [](Object& o,float f){ o.light->desc.innerConeDeg=std::min(f,o.light->desc.outerConeDeg); });
      p.visible=[](const Object& o){ return o.light->desc.type==LightType::Spot; }; c.props.push_back(p); }
    { PropDef p=floatProp("outerCone","Outer cone (deg)",1.f,89.f,[](const Object& o){ return o.light->desc.outerConeDeg; },
        [](Object& o,float f){ o.light->desc.outerConeDeg=f; o.light->desc.innerConeDeg=std::min(o.light->desc.innerConeDeg,f); });
      p.visible=[](const Object& o){ return o.light->desc.type==LightType::Spot; }; c.props.push_back(p); }
    c.props.push_back(boolProp("castShadows","Cast shadows",[](const Object& o){ return o.light->desc.castShadows; },[](Object& o,bool b){ o.light->desc.castShadows=b; }));
    c.props.push_back(floatProp("shadowStrength","Shadow strength",0.f,1.f,[](const Object& o){ return o.light->desc.shadowStrength; },[](Object& o,float f){ o.light->desc.shadowStrength=f; }));
    c.props.push_back(boolProp("enabled","Enabled",[](const Object& o){ return o.light->desc.enabled; },[](Object& o,bool b){ o.light->desc.enabled=b; }));
    v.push_back(std::move(c)); }
  { ComponentSchema c; c.name="Player";          // Stage 11: Play-mode character (joystick + camera rig), see editor/PlayerRig.h
    c.has=[](const Object& o){ return o.player.has_value(); }; c.add=[](Object& o){ if(!o.player) o.player=PlayerC{}; }; c.remove=[](Object& o){ o.player.reset(); };
    c.props.push_back(floatProp("walkSpeed","Walk speed (m/s, stick 60%)",0.f,30.f,[](const Object& o){ return o.player->walkSpeed; },[](Object& o,float f){ o.player->walkSpeed=f; }));
    c.props.push_back(floatProp("runSpeed","Run speed (m/s, stick 100%)",0.f,60.f,[](const Object& o){ return o.player->runSpeed; },[](Object& o,float f){ o.player->runSpeed=f; }));
    c.props.push_back(floatProp("jumpSpeed","Jump speed (m/s)",0.f,30.f,[](const Object& o){ return o.player->jumpSpeed; },[](Object& o,float f){ o.player->jumpSpeed=f; }));
    c.props.push_back(floatProp("turnSpeedDeg","Turn speed (deg/s)",1.f,3600.f,[](const Object& o){ return o.player->turnSpeedDeg; },[](Object& o,float f){ o.player->turnSpeedDeg=f; }));
    c.props.push_back(boolProp("autoFit","Capsule from model bounds",[](const Object& o){ return o.player->autoFit; },[](Object& o,bool b){ o.player->autoFit=b; }));
    c.props.push_back(floatProp("radius","Capsule radius (no auto fit)",.05f,5.f,[](const Object& o){ return o.player->radius; },[](Object& o,float f){ o.player->radius=f; }));
    c.props.push_back(floatProp("height","Capsule height (no auto fit)",.2f,20.f,[](const Object& o){ return o.player->height; },[](Object& o,float f){ o.player->height=f; }));
    c.props.push_back(floatProp("stepOffset","Max step height",0.f,2.f,[](const Object& o){ return o.player->stepOffset; },[](Object& o,float f){ o.player->stepOffset=f; }));
    c.props.push_back(floatProp("slopeLimitDeg","Slope limit (deg)",1.f,89.f,[](const Object& o){ return o.player->slopeLimitDeg; },[](Object& o,float f){ o.player->slopeLimitDeg=f; }));
    { PropDef p; p.key="camera"; p.label="Start camera"; p.type=PropType::Enum; p.options={"first","second","third"};
      p.get=[](const Object& o){ return Json(toString(o.player->camera)); };
      p.set=[](Object& o,const Json& j){ if(!j.isString()) return false; for(int i=0;i<3;i++) if(j.asString()==toString((PlayerCameraMode)i)){ o.player->camera=(PlayerCameraMode)i; return true; } return false; };
      c.props.push_back(p); }
    c.props.push_back(floatProp("cameraDistance","Camera distance (2nd / 3rd person)",.5f,50.f,[](const Object& o){ return o.player->cameraDistance; },[](Object& o,float f){ o.player->cameraDistance=f; }));
    c.props.push_back(floatProp("fovYDeg","Camera field of view (deg)",20.f,120.f,[](const Object& o){ return o.player->fovYDeg; },[](Object& o,float f){ o.player->fovYDeg=f; }));
    { PropDef p; p.key="autoColliders"; p.label="Auto colliders on scenery while playing"; p.type=PropType::Enum; p.options={"off","box","mesh"};
      p.get=[](const Object& o){ return Json(toString(o.player->autoColliders)); };
      p.set=[](Object& o,const Json& j){ if(!j.isString()) return false; for(int i=0;i<3;i++) if(j.asString()==toString((PlayerAutoCollider)i)){ o.player->autoColliders=(PlayerAutoCollider)i; return true; } return false; };
      c.props.push_back(p); }
    c.props.push_back(boolProp("hideBodyInFirstPerson","Hide body in first person",[](const Object& o){ return o.player->hideBodyInFirstPerson; },[](Object& o,bool b){ o.player->hideBodyInFirstPerson=b; }));
    v.push_back(std::move(c)); }
  { ComponentSchema c; c.name="Camera";
    c.has=[](const Object& o){ return o.camera.has_value(); }; c.add=[](Object& o){ if(!o.camera) o.camera=CameraC{}; }; c.remove=[](Object& o){ o.camera.reset(); };
    c.props.push_back(floatProp("fovY","Vertical FOV (deg)",1.f,170.f,[](const Object& o){ return o.camera->fovYDeg; },[](Object& o,float f){ o.camera->fovYDeg=f; }));
    c.props.push_back(floatProp("near","Near plane",.001f,1e4f,[](const Object& o){ return o.camera->nearZ; },[](Object& o,float f){ o.camera->nearZ=std::min(f,o.camera->farZ*.999f); }));
    c.props.push_back(floatProp("far","Far plane",.01f,1e6f,[](const Object& o){ return o.camera->farZ; },[](Object& o,float f){ o.camera->farZ=std::max(f,o.camera->nearZ*1.001f); }));
    c.props.push_back(floatProp("aspect","Aspect (0 = viewport)",0.f,10.f,[](const Object& o){ return o.camera->aspect; },[](Object& o,float f){ o.camera->aspect=f; }));
    v.push_back(std::move(c)); }
  { ComponentSchema c; c.name="ReflectionProbe";
    c.has=[](const Object& o){ return o.probe.has_value(); }; c.add=[](Object& o){ if(!o.probe) o.probe=ProbeC{}; }; c.remove=[](Object& o){ o.probe.reset(); };
    c.props.push_back(vec3Prop("extents","Half extents",PropType::Vec3,.01f,1e4f,[](const Object& o){ return o.probe->extents; },[](Object& o,Vec3 x){ o.probe->extents=x; }));
    c.props.push_back(floatProp("intensity","Intensity",0.f,100.f,[](const Object& o){ return o.probe->intensity; },[](Object& o,float f){ o.probe->intensity=f; }));
    c.props.push_back(boolProp("parallax","Box parallax",[](const Object& o){ return o.probe->parallax; },[](Object& o,bool b){ o.probe->parallax=b; }));
    v.push_back(std::move(c)); }
  { ComponentSchema c; c.name="Rigidbody";
    c.has=[](const Object& o){ return o.rigidbody.has_value(); }; c.add=[](Object& o){ if(!o.rigidbody) o.rigidbody=RigidbodyC{}; }; c.remove=[](Object& o){ o.rigidbody.reset(); };
    auto R=[](const Object& o)->const RigidbodyC&{ return *o.rigidbody; };
    c.props.push_back(floatProp("mass","Mass (kg)",.001f,1e7f,[R](const Object& o){ return R(o).mass; },[](Object& o,float f){ o.rigidbody->mass=f; }));
    c.props.push_back(boolProp("useGravity","Use gravity",[R](const Object& o){ return R(o).useGravity; },[](Object& o,bool b){ o.rigidbody->useGravity=b; }));
    c.props.push_back(boolProp("kinematic","Kinematic (moved by the transform)",[R](const Object& o){ return R(o).kinematic; },[](Object& o,bool b){ o.rigidbody->kinematic=b; }));
    c.props.push_back(floatProp("drag","Linear drag (1/s)",0.f,1e3f,[R](const Object& o){ return R(o).drag; },[](Object& o,float f){ o.rigidbody->drag=f; }));
    c.props.push_back(floatProp("angularDrag","Angular drag (1/s)",0.f,1e3f,[R](const Object& o){ return R(o).angularDrag; },[](Object& o,float f){ o.rigidbody->angularDrag=f; }));
    c.props.push_back(boolProp("continuous","Continuous detection (CCD)",[R](const Object& o){ return R(o).continuous; },[](Object& o,bool b){ o.rigidbody->continuous=b; }));
    c.props.push_back(boolProp("allowSleep","Allow sleep",[R](const Object& o){ return R(o).allowSleep; },[](Object& o,bool b){ o.rigidbody->allowSleep=b; }));
    static const char* ax[3]={"X","Y","Z"};
    for(int i=0;i<3;i++){ static std::string kp[3],lp[3],kr[3],lr[3]; kp[i]=std::string("freezePosition")+ax[i]; lp[i]=std::string("Freeze position ")+ax[i]; kr[i]=std::string("freezeRotation")+ax[i]; lr[i]=std::string("Freeze rotation ")+ax[i]; uint8_t bit=(uint8_t)(1u<<i);
      c.props.push_back(boolProp(kp[i].c_str(),lp[i].c_str(),[bit](const Object& o){ return (o.rigidbody->freezePosition&bit)!=0; },[bit](Object& o,bool b){ if(b) o.rigidbody->freezePosition|=bit; else o.rigidbody->freezePosition&=(uint8_t)~bit; }));
      c.props.push_back(boolProp(kr[i].c_str(),lr[i].c_str(),[bit](const Object& o){ return (o.rigidbody->freezeRotation&bit)!=0; },[bit](Object& o,bool b){ if(b) o.rigidbody->freezeRotation|=bit; else o.rigidbody->freezeRotation&=(uint8_t)~bit; })); }
    c.props.push_back(vec3Prop("linearVelocity","Initial linear velocity",PropType::Vec3,-1e3f,1e3f,[R](const Object& o){ return R(o).linearVelocity; },[](Object& o,Vec3 x){ o.rigidbody->linearVelocity=x; }));
    c.props.push_back(vec3Prop("angularVelocity","Initial angular velocity (rad/s)",PropType::Vec3,-100.f,100.f,[R](const Object& o){ return R(o).angularVelocity; },[](Object& o,Vec3 x){ o.rigidbody->angularVelocity=x; }));
    v.push_back(std::move(c)); }
  { ComponentSchema c; c.name="Collider";
    c.has=[](const Object& o){ return o.collider.has_value(); }; c.add=[](Object& o){ if(!o.collider) o.collider=ColliderC{}; }; c.remove=[](Object& o){ o.collider.reset(); };
    auto C=[](const Object& o)->const ColliderC&{ return *o.collider; };
    PropDef t; t.key="shape"; t.label="Shape"; t.type=PropType::Enum; t.options={"box","sphere","capsule","plane","mesh"};
    t.get=[](const Object& o){ return Json(toString(o.collider->shape)); };
    t.set=[](Object& o,const Json& j){ if(!j.isString()) return false; static const ColliderShape all[5]={ColliderShape::Box,ColliderShape::Sphere,ColliderShape::Capsule,ColliderShape::Plane,ColliderShape::Mesh};
      for(ColliderShape k:all) if(j.asString()==toString(k)){ o.collider->shape=k; return true; } return false; };
    c.props.push_back(t);
    c.props.push_back(vec3Prop("center","Center",PropType::Vec3,-1e4f,1e4f,[C](const Object& o){ return C(o).center; },[](Object& o,Vec3 x){ o.collider->center=x; }));
    c.props.push_back(vec3Prop("rotation","Rotation (deg)",PropType::Vec3,-3600.f,3600.f,[C](const Object& o){ return C(o).rotation; },[](Object& o,Vec3 x){ o.collider->rotation=x; }));
    { PropDef p=vec3Prop("size","Size",PropType::Vec3,.001f,1e4f,[C](const Object& o){ return C(o).size; },[](Object& o,Vec3 x){ o.collider->size=x; }); p.visible=[](const Object& o){ return o.collider->shape==ColliderShape::Box; }; c.props.push_back(p); }
    { PropDef p=floatProp("radius","Radius",.001f,1e4f,[C](const Object& o){ return C(o).radius; },[](Object& o,float f){ o.collider->radius=f; }); p.visible=[](const Object& o){ return o.collider->shape==ColliderShape::Sphere||o.collider->shape==ColliderShape::Capsule; }; c.props.push_back(p); }
    { PropDef p=floatProp("height","Height",.002f,1e4f,[C](const Object& o){ return C(o).height; },[](Object& o,float f){ o.collider->height=f; }); p.visible=[](const Object& o){ return o.collider->shape==ColliderShape::Capsule; }; c.props.push_back(p); }
    { PropDef p=stringProp("mesh","Mesh source (model file)",PropType::Path,"model",[C](const Object& o){ return C(o).mesh; },[](Object& o,const std::string& s){ o.collider->mesh=s; }); p.visible=[](const Object& o){ return o.collider->shape==ColliderShape::Mesh; }; c.props.push_back(p); }
    c.props.push_back(boolProp("isTrigger","Is trigger",[C](const Object& o){ return C(o).isTrigger; },[](Object& o,bool b){ o.collider->isTrigger=b; }));
    c.props.push_back(intProp("layer","Collision layer",0,31,[C](const Object& o){ return C(o).layer; },[](Object& o,int i){ o.collider->layer=i; }));
    c.props.push_back(floatProp("friction","Friction",0.f,10.f,[C](const Object& o){ return C(o).friction; },[](Object& o,float f){ o.collider->friction=f; }));
    c.props.push_back(floatProp("bounce","Bounce (restitution)",0.f,1.f,[C](const Object& o){ return C(o).bounce; },[](Object& o,float f){ o.collider->bounce=f; }));
    v.push_back(std::move(c)); }
  { ComponentSchema c; c.name="Scripts";        // Stage 8: one Raw property holding the ordered script list; undo, JSON, scene files and duplication follow from the schema
    c.has=[](const Object& o){ return o.scripts.has_value(); }; c.add=[](Object& o){ if(!o.scripts) o.scripts=ScriptsC{}; }; c.remove=[](Object& o){ o.scripts.reset(); };
    PropDef p; p.key="list"; p.label="Scripts"; p.type=PropType::Raw;
    p.get=[](const Object& o){ Json a=Json::array(); for(const ScriptEntry& e:o.scripts->list){ Json j=Json::object(); j.set("class",e.cls); j.set("enabled",e.enabled); j.set("fields",e.fields); a.push(j); } return a; };
    p.set=[](Object& o,const Json& j){ if(!j.isArray()||j.size()>kMaxScriptsPerObject) return false; std::vector<ScriptEntry> v;
      for(size_t i=0;i<j.size();i++){ const Json& e=j.at(i); if(!e.isObject()||!e["class"].isString()) return false; ScriptEntry s; s.cls=e["class"].asString();
        if(s.cls.empty()||s.cls.size()>160) return false; for(char ch:s.cls) if(ch<=' '||ch=='"'||ch=='\\') return false;
        if(!e["enabled"].isNull()){ if(!e["enabled"].isBool()) return false; s.enabled=e["enabled"].asBool(); }
        if(!e["fields"].isNull()){ if(!e["fields"].isObject()) return false; s.fields=e["fields"]; }
        v.push_back(std::move(s)); }
      o.scripts->list=std::move(v); return true; };
    c.props.push_back(p); v.push_back(std::move(c)); }
  { ComponentSchema c; c.name="NavAgent";       // Stage 9.1
    c.has=[](const Object& o){ return o.navAgent.has_value(); }; c.add=[](Object& o){ if(!o.navAgent) o.navAgent=NavAgentC{}; }; c.remove=[](Object& o){ o.navAgent.reset(); };
    c.props.push_back(floatProp("speed","Speed (m/s)",0.f,200.f,[](const Object& o){ return o.navAgent->speed; },[](Object& o,float f){ o.navAgent->speed=f; }));
    c.props.push_back(floatProp("acceleration","Acceleration (m/s^2)",.1f,1e3f,[](const Object& o){ return o.navAgent->acceleration; },[](Object& o,float f){ o.navAgent->acceleration=f; }));
    c.props.push_back(floatProp("angularSpeed","Turn speed (deg/s)",1.f,3600.f,[](const Object& o){ return o.navAgent->angularSpeedDeg; },[](Object& o,float f){ o.navAgent->angularSpeedDeg=f; }));
    c.props.push_back(floatProp("stoppingDistance","Stopping distance",0.f,100.f,[](const Object& o){ return o.navAgent->stoppingDistance; },[](Object& o,float f){ o.navAgent->stoppingDistance=f; }));
    c.props.push_back(boolProp("autoRepath","Re-path when blocked",[](const Object& o){ return o.navAgent->autoRepath; },[](Object& o,bool b){ o.navAgent->autoRepath=b; }));
    c.props.push_back(boolProp("faceMovement","Face movement direction",[](const Object& o){ return o.navAgent->faceMovement; },[](Object& o,bool b){ o.navAgent->faceMovement=b; }));
    c.props.push_back(boolProp("snapToGround","Follow the navmesh height",[](const Object& o){ return o.navAgent->snapToGround; },[](Object& o,bool b){ o.navAgent->snapToGround=b; }));
    v.push_back(std::move(c)); }
  { ComponentSchema c; c.name="NavObstacle";
    c.has=[](const Object& o){ return o.navObstacle.has_value(); }; c.add=[](Object& o){ if(!o.navObstacle) o.navObstacle=NavObstacleC{}; }; c.remove=[](Object& o){ o.navObstacle.reset(); };
    c.props.push_back(vec3Prop("size","Size",PropType::Vec3,.01f,1e4f,[](const Object& o){ return o.navObstacle->size; },[](Object& o,Vec3 x){ o.navObstacle->size=x; }));
    c.props.push_back(boolProp("enabled","Blocks navigation",[](const Object& o){ return o.navObstacle->enabled; },[](Object& o,bool b){ o.navObstacle->enabled=b; }));
    v.push_back(std::move(c)); }
  { ComponentSchema c; c.name="AudioSource";
    c.has=[](const Object& o){ return o.audioSource.has_value(); }; c.add=[](Object& o){ if(!o.audioSource) o.audioSource=AudioSourceC{}; }; c.remove=[](Object& o){ o.audioSource.reset(); };
    c.props.push_back(stringProp("clip","Clip (.wav)",PropType::Path,"audio",[](const Object& o){ return o.audioSource->clip; },[](Object& o,const std::string& s){ o.audioSource->clip=s; }));
    c.props.push_back(floatProp("volume","Volume",0.f,4.f,[](const Object& o){ return o.audioSource->volume; },[](Object& o,float f){ o.audioSource->volume=f; }));
    c.props.push_back(floatProp("pitch","Pitch",.05f,8.f,[](const Object& o){ return o.audioSource->pitch; },[](Object& o,float f){ o.audioSource->pitch=f; }));
    c.props.push_back(boolProp("loop","Loop",[](const Object& o){ return o.audioSource->loop; },[](Object& o,bool b){ o.audioSource->loop=b; }));
    c.props.push_back(boolProp("playOnStart","Play on start",[](const Object& o){ return o.audioSource->playOnStart; },[](Object& o,bool b){ o.audioSource->playOnStart=b; }));
    c.props.push_back(boolProp("mute","Mute",[](const Object& o){ return o.audioSource->mute; },[](Object& o,bool b){ o.audioSource->mute=b; }));
    c.props.push_back(boolProp("spatial","3D (spatial) sound",[](const Object& o){ return o.audioSource->spatial; },[](Object& o,bool b){ o.audioSource->spatial=b; }));
    c.props.push_back(floatProp("minDistance","Min distance (full volume)",.01f,1e5f,[](const Object& o){ return o.audioSource->minDistance; },[](Object& o,float f){ o.audioSource->minDistance=f; o.audioSource->maxDistance=std::max(o.audioSource->maxDistance,f); }));
    c.props.push_back(floatProp("maxDistance","Max distance (silent beyond)",.02f,1e6f,[](const Object& o){ return o.audioSource->maxDistance; },[](Object& o,float f){ o.audioSource->maxDistance=std::max(f,o.audioSource->minDistance); }));
    { PropDef t; t.key="rolloff"; t.label="Attenuation"; t.type=PropType::Enum; t.options={"linear","inverse","logarithmic"};
      t.get=[](const Object& o){ static const char* n[3]={"linear","inverse","logarithmic"}; return Json(n[(int)o.audioSource->rolloff]); };
      t.set=[](Object& o,const Json& j){ if(!j.isString()) return false; static const char* n[3]={"linear","inverse","logarithmic"}; for(int i=0;i<3;i++) if(j.asString()==n[i]){ o.audioSource->rolloff=(Rolloff)i; return true; } return false; };
      c.props.push_back(std::move(t)); }
    v.push_back(std::move(c)); }
  { ComponentSchema c; c.name="AudioListener";
    c.has=[](const Object& o){ return o.audioListener.has_value(); }; c.add=[](Object& o){ if(!o.audioListener) o.audioListener=AudioListenerC{}; }; c.remove=[](Object& o){ o.audioListener.reset(); };
    c.props.push_back(floatProp("volume","Master volume",0.f,4.f,[](const Object& o){ return o.audioListener->volume; },[](Object& o,float f){ o.audioListener->volume=f; }));
    v.push_back(std::move(c)); }
  { ComponentSchema c; c.name="Animator";
    c.has=[](const Object& o){ return o.animator.has_value(); }; c.add=[](Object& o){ if(!o.animator) o.animator=AnimatorC{}; }; c.remove=[](Object& o){ o.animator.reset(); };
    c.props.push_back(stringProp("controller","Controller (.nxcontroller)",PropType::Path,"controller",[](const Object& o){ return o.animator->controller; },[](Object& o,const std::string& s){ o.animator->controller=s; }));
    c.props.push_back(stringProp("clip","Clip (no controller)",PropType::String,nullptr,[](const Object& o){ return o.animator->clip; },[](Object& o,const std::string& s){ o.animator->clip=s; }));
    c.props.push_back(floatProp("speed","Playback speed (negative = backwards)",-100.f,100.f,[](const Object& o){ return o.animator->speed; },[](Object& o,float f){ o.animator->speed=f; }));
    c.props.push_back(floatProp("startTime","Start time (s)",0.f,1e5f,[](const Object& o){ return o.animator->startTime; },[](Object& o,float f){ o.animator->startTime=f; }));
    c.props.push_back(boolProp("playOnStart","Play on start",[](const Object& o){ return o.animator->playOnStart; },[](Object& o,bool b){ o.animator->playOnStart=b; }));
    c.props.push_back(boolProp("loop","Loop (no controller)",[](const Object& o){ return o.animator->loop; },[](Object& o,bool b){ o.animator->loop=b; }));
    { PropDef p; p.key="rootMotion"; p.label="Root motion"; p.type=PropType::Enum; p.options={"none","transform","character"};
      p.get=[](const Object& o){ return Json(toString(o.animator->rootMotion)); };
      p.set=[](Object& o,const Json& j){ if(!j.isString()) return false; for(int i=0;i<3;i++) if(j.asString()==toString((RootMotionMode)i)){ o.animator->rootMotion=(RootMotionMode)i; return true; } return false; };
      c.props.push_back(p); }
    c.props.push_back(boolProp("cullInvisible","Skip pose evaluation when not visible",[](const Object& o){ return o.animator->cullInvisible; },[](Object& o,bool b){ o.animator->cullInvisible=b; }));
    c.props.push_back(boolProp("gpuSkinning","GPU skinning (off = CPU)",[](const Object& o){ return o.animator->gpuSkinning; },[](Object& o,bool b){ o.animator->gpuSkinning=b; }));
    v.push_back(std::move(c)); }
  appendStage9Schemas(v); appendStage93Schemas(v);
  return v;
}
const std::vector<ComponentSchema>& World::schemas(){ static const std::vector<ComponentSchema> s=buildSchemas(); return s; }
const ComponentSchema* World::schema(const std::string& n){ for(auto& c:schemas()) if(c.name==n) return &c; return nullptr; }

// ================================================================================================ lifetime / paths
World::World(Scene& s,Renderer& r,AssetManager& a):scene_(s),renderer_(r),assets_(a){}
World::~World(){
  clear();
  if(sphereLod_!=0xFFFFFFFFu){ renderer_.releaseLodGroup(sphereLod_); for(GpuMesh& m:sphereLodMesh_) renderer_.releaseMesh(m); }
  for(int i=0;i<3;i++) if(primMade_[i]) renderer_.releaseMesh(prim_[i]);
}
std::string World::resolve(const std::string& rel)const{
  if(rel.empty()) return rel;
  fs::path p(rel); if(p.is_absolute()||root_.empty()) return rel;
  return (fs::path(root_)/p).lexically_normal().generic_string();
}
std::string World::relativize(const std::string& abs)const{
  if(root_.empty()) return abs;
  std::error_code ec; fs::path r=fs::weakly_canonical(fs::path(root_),ec), a=fs::weakly_canonical(fs::path(abs),ec);
  if(ec) return abs;
  fs::path rel=a.lexically_relative(r);
  if(rel.empty()||*rel.begin()=="..") return abs;
  return rel.generic_string();
}

// ================================================================================================ hierarchy
void World::attachChild(Object& o,ObjectId parent,int index){
  std::vector<ObjectId>& list=parent?objects_.at(parent).children:roots_;
  if(index<0||index>(int)list.size()) index=(int)list.size();
  list.insert(list.begin()+index,o.id); o.parent=parent;
}
void World::detachChild(Object& o){
  std::vector<ObjectId>& list=o.parent&&objects_.count(o.parent)?objects_.at(o.parent).children:roots_;
  list.erase(std::remove(list.begin(),list.end(),o.id),list.end()); o.parent=0;
}
void World::createInternal(Object& o,const std::string& name,ObjectId parent,int){
  o.name=name; Entity pe; if(parent) pe=objects_.at(parent).entity;
  o.entity=scene_.create(name,pe); entityToObject_[((uint64_t)o.entity.gen<<32)|o.entity.index]=o.id;
}
ObjectId World::create(const std::string& name,ObjectId parent,int index){
  if(parent&&!contains(parent)) return 0;
  Object o; o.id=nextId_++; ObjectId id=o.id; objects_[id]=Object{}; Object& ref=objects_[id]; ref.id=id;
  createInternal(ref,name,parent,index); attachChild(ref,parent,index); rt_[id]=RT{}; revision_++; return id;
}
void World::destroyRuntime(ObjectId,RT& rt){
  if(rt.inst.valid()) assets_.destroyInstance(rt.inst,scene_);
  if(rt.modelH.valid()){ assets_.release(rt.modelH); rt.modelH={}; }
  if(rt.lightH.valid()){ renderer_.removeLight(rt.lightH); rt.lightH={}; }
  if(rt.probeH.valid()){ renderer_.removeReflectionProbe(rt.probeH); rt.probeH={}; }
  if(rt.lodOv!=0xFFFFFFFFu){ renderer_.releaseLodOverride(rt.lodOv); rt.lodOv=0xFFFFFFFFu; }
}
bool World::destroy(ObjectId id){
  Object* o=find(id); if(!o) return false;
  std::vector<ObjectId> sub; { std::vector<ObjectId> st{id}; while(!st.empty()){ ObjectId c=st.back(); st.pop_back(); sub.push_back(c); for(ObjectId k:objects_.at(c).children) st.push_back(k); } }
  detachChild(*o);
  for(ObjectId c:sub){ Object& ob=objects_.at(c); RT& rt=rt_[c]; destroyRuntime(c,rt);
    if(ob.entity.valid()&&scene_.alive(ob.entity)){ renderer_.removeDrawablesFor(ob.entity); entityToObject_.erase(((uint64_t)ob.entity.gen<<32)|ob.entity.index); }
    if(activeCamera==c) activeCamera=0; }
  scene_.destroy(objects_.at(id).entity); renderer_.removeDeadDrawables(scene_);
  for(ObjectId c:sub){ objects_.erase(c); rt_.erase(c); }
  revision_++; return true;
}
void World::clear(){
  std::vector<ObjectId> r=roots_; for(ObjectId id:r) destroy(id);
  nextId_=1; activeCamera=0; settings=SceneSettings{}; revision_++;
}
std::vector<ObjectId> World::allIds()const{
  std::vector<ObjectId> out; std::vector<ObjectId> st(roots_.rbegin(),roots_.rend());
  while(!st.empty()){ ObjectId c=st.back(); st.pop_back(); out.push_back(c); const Object& o=objects_.at(c); for(auto it=o.children.rbegin();it!=o.children.rend();++it) st.push_back(*it); }
  return out;
}
ObjectId World::objectOfEntity(Entity e)const{
  for(int guard=0;guard<4096&&e.valid()&&scene_.alive(e);guard++){
    auto it=entityToObject_.find(((uint64_t)e.gen<<32)|e.index); if(it!=entityToObject_.end()) return it->second;
    e=scene_.get(e).parent; }
  return 0;
}
bool World::isAncestor(ObjectId a,ObjectId of)const{
  const Object* o=find(of); while(o&&o->parent){ if(o->parent==a) return true; o=find(o->parent); } return false; }
bool World::isUnder(Entity e,Entity root)const{
  for(int guard=0;guard<4096&&e.valid()&&scene_.alive(e);guard++){ if(e.index==root.index&&e.gen==root.gen) return true; e=scene_.get(e).parent; } return false; }
bool World::setName(ObjectId id,const std::string& n){ Object* o=find(id); if(!o) return false; o->name=n; scene_.get(o->entity).name=n; revision_++; return true; }
int World::siblingIndex(ObjectId id)const{
  const Object* o=find(id); if(!o) return -1; const std::vector<ObjectId>& l=o->parent?objects_.at(o->parent).children:roots_;
  for(size_t i=0;i<l.size();i++) if(l[i]==id) return (int)i;
  return -1; }
bool World::reparent(ObjectId id,ObjectId np,int index,bool keepWorld){
  Object* o=find(id); if(!o) return false; if(np&&!contains(np)) return false; if(np==id||isAncestor(id,np)) return false;
  Transform w; if(keepWorld){ refreshTransforms(); w=worldTransform(id); }
  detachChild(*o); attachChild(*o,np,index);
  scene_.setParent(o->entity,np?objects_.at(np).entity:Entity{});
  if(keepWorld){ refreshTransforms(); setWorldTransform(id,w); }
  revision_++; return true;
}
bool World::effectiveVisible(ObjectId id)const{
  for(const Object* o=find(id);o;o=o->parent?find(o->parent):nullptr) if(!o->visible) return false;
  return find(id)!=nullptr; }
// ================================================================================================ transforms
Transform World::local(ObjectId id)const{ const Object* o=find(id); if(!o) return {}; const Node& n=scene_.get(o->entity); return {n.position,n.rotation,n.scale}; }
bool World::setLocal(ObjectId id,const Transform& t){
  Object* o=find(id); if(!o) return false;
  for(float v:{t.position.x,t.position.y,t.position.z,t.scale.x,t.scale.y,t.scale.z,t.rotation.x,t.rotation.y,t.rotation.z,t.rotation.w}) if(!std::isfinite(v)) return false;
  Node& n=scene_.get(o->entity); n.position=t.position; n.rotation=t.rotation.normalized(); n.scale=t.scale; revision_++; return true; }
Mat4 World::worldMatrix(ObjectId id){ const Object* o=find(id); if(!o) return Mat4{}; refreshTransforms(); return scene_.get(o->entity).world; }
Transform World::worldTransform(ObjectId id){ Transform t; Mat4 m=worldMatrix(id); decomposeTRS(m,t.position,t.rotation,t.scale); return t; }
bool World::setWorldTransform(ObjectId id,const Transform& t){
  Object* o=find(id); if(!o) return false;
  Mat4 pw; if(o->parent) pw=worldMatrix(o->parent);
  Mat4 lm=pw.inverse()*Mat4::TRS(t.position,t.rotation,t.scale); Transform l; decomposeTRS(lm,l.position,l.rotation,l.scale);
  return setLocal(id,l); }
// ================================================================================================ components
bool World::hasComponent(ObjectId id,const std::string& n)const{ const Object* o=find(id); const ComponentSchema* c=schema(n); return o&&c&&c->has(*o); }
bool World::addComponent(ObjectId id,const std::string& n,std::string* err){
  Object* o=find(id); const ComponentSchema* c=schema(n);
  if(!o||!c){ if(err)*err=!o?"unknown object":"unknown component '"+n+"'"; return false; }
  if(c->has(*o)){ if(err)*err="component already present"; return false; }
  for(auto& k:c->conflicts) if(const ComponentSchema* kc=schema(k); kc&&kc->has(*o)){ if(err)*err="'"+n+"' cannot coexist with '"+k+"'"; return false; }
  c->add(*o); revision_++; return true; }
bool World::removeComponent(ObjectId id,const std::string& n){
  Object* o=find(id); const ComponentSchema* c=schema(n); if(!o||!c||!c->has(*o)) return false; c->remove(*o); revision_++; return true; }
bool World::setProperty(ObjectId id,const std::string& comp,const std::string& key,const Json& v,std::string* err){
  Object* o=find(id); const ComponentSchema* c=schema(comp);
  if(!o||!c||!c->has(*o)){ if(err)*err="no such component on object"; return false; }
  for(auto& p:c->props) if(p.key==key){ if(!p.set(*o,v)){ if(err)*err="invalid value for '"+key+"'"; return false; } revision_++; return true; }
  if(err)*err="unknown property '"+key+"'";
  return false; }
Json World::getProperty(ObjectId id,const std::string& comp,const std::string& key)const{
  const Object* o=find(id); const ComponentSchema* c=schema(comp); if(!o||!c||!c->has(*o)) return Json();
  for(auto& p:c->props) if(p.key==key) return p.get(*o);
  return Json(); }
Json World::componentsToJson(const Object& o)const{
  Json out=Json::object();
  for(auto& c:schemas()) if(c.has(o)){ Json j=Json::object(); for(auto& p:c.props) j.set(p.key,p.get(o)); out.set(c.name,j); }
  for(auto& kv:o.unknownComponents.members()) out.set(kv.first,kv.second);
  return out; }
bool World::applyComponents(Object& o,const Json& comps,std::vector<std::string>* warn){
  if(!comps.isObject()) return comps.isNull();
  o.mesh.reset(); o.model.reset(); o.light.reset(); o.camera.reset(); o.probe.reset(); o.rigidbody.reset(); o.collider.reset(); o.animator.reset(); o.scripts.reset(); o.navAgent.reset(); o.navObstacle.reset(); o.audioSource.reset(); o.audioListener.reset(); o.particles.reset(); o.terrain.reset(); o.vegetation.reset(); o.water.reset(); o.environment.reset(); o.buoyancy.reset(); o.lod.reset(); o.player.reset(); o.unknownComponents=Json::object();
  for(auto& kv:comps.members()){
    const ComponentSchema* c=schema(kv.first);
    if(!c){ o.unknownComponents.set(kv.first,kv.second); if(warn) warn->push_back("object "+std::to_string(o.id)+": unknown component '"+kv.first+"' preserved"); continue; }
    c->add(o);
    if(!kv.second.isObject()) continue;
    for(auto& p:c->props){ const Json* v=kv.second.find(p.key); if(!v) continue;
      if(!p.set(o,*v)&&warn) warn->push_back("object "+std::to_string(o.id)+": "+c->name+"."+p.key+" has an invalid value; default kept"); }
  }
  return true; }
ObjectState World::capture(ObjectId id)const{
  ObjectState s; const Object* o=find(id); if(!o) return s;
  s.id=id; s.parent=o->parent; s.index=siblingIndex(id); s.name=o->name; s.visible=o->visible; s.locked=o->locked; s.tr=local(id); s.components=componentsToJson(*o); return s; }
std::vector<ObjectState> World::captureSubtree(ObjectId id)const{
  std::vector<ObjectState> out; if(!find(id)) return out;
  std::vector<ObjectId> st{id}; while(!st.empty()){ ObjectId c=st.back(); st.pop_back(); out.push_back(capture(c)); const Object& o=objects_.at(c); for(auto it=o.children.rbegin();it!=o.children.rend();++it) st.push_back(*it); }
  return out; }
bool World::restore(const ObjectState& s,std::vector<std::string>* warn){
  if(s.id==0||contains(s.id)) return false;
  if(s.parent&&!contains(s.parent)) return false;
  objects_[s.id]=Object{}; Object& o=objects_[s.id]; o.id=s.id; createInternal(o,s.name,s.parent,s.index); attachChild(o,s.parent,s.index); rt_[s.id]=RT{};
  o.visible=s.visible; o.locked=s.locked; applyComponents(o,s.components,warn);
  Node& n=scene_.get(o.entity); n.position=s.tr.position; n.rotation=s.tr.rotation; n.scale=s.tr.scale;
  if(s.id>=nextId_) nextId_=s.id+1;
  revision_++; return true; }
bool World::applyState(const ObjectState& s,bool hierarchy){
  Object* o=find(s.id); if(!o) return false;
  setName(s.id,s.name); o->visible=s.visible; o->locked=s.locked; applyComponents(*o,s.components); setLocal(s.id,s.tr);
  if(hierarchy&&(o->parent!=s.parent||siblingIndex(s.id)!=s.index)) reparent(s.id,s.parent,s.index,false);
  revision_++; return true; }
ObjectId World::duplicate(ObjectId id){
  std::vector<ObjectState> st=captureSubtree(id); if(st.empty()) return 0;
  std::unordered_map<ObjectId,ObjectId> remap; for(auto& s:st) remap[s.id]=nextId_++;
  ObjectId root=0;
  for(size_t i=0;i<st.size();i++){ ObjectState s=st[i]; ObjectId old=s.id; s.id=remap[old];
    if(i==0){ root=s.id; s.index=siblingIndex(old)+1; s.name+=" (copy)"; } else s.parent=remap[s.parent];
    restore(s); }
  return root; }
// ================================================================================================ bounds / cameras / settings
bool World::hasGeometry(ObjectId id)const{ const Object* o=find(id); return o&&(o->mesh||o->model); }
AABB World::localBounds(ObjectId id)const{
  const Object* o=find(id); if(!o) return {{-.5f,-.5f,-.5f},{.5f,.5f,.5f}};
  if(o->mesh){ if(o->mesh->primitive==PrimitiveKind::Plane) return {{-.5f,-.01f,-.5f},{.5f,.01f,.5f}}; return {{-.5f,-.5f,-.5f},{.5f,.5f,.5f}}; }
  if(o->model){ ModelHandle h=assets_.find(assets_.canonicalPath(resolve(o->model->path)));
    if(h.valid()) if(const ModelAsset* a=assets_.get(h)){ AABB b=a->data.bounds; if(b.max.x>=b.min.x) return b; }
    return {{-.5f,-.5f,-.5f},{.5f,.5f,.5f}}; }
  if(o->probe){ Vec3 e=o->probe->extents; return {e*-1.f,e}; }
  if(o->collider){ const ColliderC& c=*o->collider; Vec3 h=c.shape==ColliderShape::Box?c.size*.5f:(c.shape==ColliderShape::Sphere?Vec3{c.radius,c.radius,c.radius}:(c.shape==ColliderShape::Capsule?Vec3{c.radius,std::max(c.height*.5f,c.radius),c.radius}:Vec3{5,.01f,5}));
    return {c.center-h,c.center+h}; }
  return {{-.25f,-.25f,-.25f},{.25f,.25f,.25f}}; }
AABB World::worldBounds(ObjectId id){ return localBounds(id).transformed(worldMatrix(id)); }
bool World::cameraFor(ObjectId id,Camera& cam,float aspect){
  Object* o=find(id); if(!o||!o->camera) return false;
  Mat4 W=worldMatrix(id); Vec3 p=W.transformPoint({0,0,0}); Vec3 f=normalize(W.transformPoint({0,0,-1})-p);
  cam.position=p; cam.yaw=std::atan2(-f.x,-f.z); cam.pitch=std::asin(clampf(f.y,-1.f,1.f));
  cam.fovY=o->camera->fovYDeg*kPi/180.f; cam.nearZ=o->camera->nearZ; cam.farZ=o->camera->farZ; cam.aspect=o->camera->aspect>0?o->camera->aspect:aspect; return true; }
void World::applySettings(){ RenderSettings& s=renderer_.settings; s.sky=settings.sky; s.fog=settings.fog; s.color.exposureCompensation=settings.exposureCompensation; }
// ================================================================================================ engine sync
GpuMesh& World::primitiveMesh(PrimitiveKind k){
  size_t i=(size_t)k; if(!primMade_[i]){ MeshData m=k==PrimitiveKind::Cube?MeshData::makeCube(1.f):(k==PrimitiveKind::Sphere?MeshData::makeSphere(.5f,32,16):MeshData::makePlane(1.f,1));
    prim_[i]=renderer_.uploadMesh(m); primMade_[i]=true; }
  return prim_[i]; }
uint32_t World::sphereLodGroup(){
  if(sphereLod_!=0xFFFFFFFFu) return sphereLod_;
  std::vector<GpuMesh> levels{primitiveMesh(PrimitiveKind::Sphere)}; const int seg[3][2]={{20,10},{12,6},{8,4}};
  for(int i=0;i<3;i++){ MeshData m=MeshData::makeSphere(.5f,seg[i][0],seg[i][1]); sphereLodMesh_[i]=renderer_.uploadMesh(m); levels.push_back(sphereLodMesh_[i]); }
  sphereLod_=renderer_.createLodGroup(levels); return sphereLod_; }
World::LodStatus World::lodStatus(ObjectId id)const{
  LodStatus s; const Object* o=find(id); if(!o) return s;
  renderer_.forEachDrawable([&](const Drawable& d){ if(!isUnder(d.entity,o->entity)) return; s.drawables++; const uint32_t n=renderer_.lodLevelCount(d.lodGroup); if(n>1){ s.withLevels++; s.maxLevels=std::max(s.maxLevels,n); } });
  return s; }
const ModelInstance* World::modelInstance(ObjectId id)const{ auto it=rt_.find(id); return it!=rt_.end()&&it->second.inst.valid()?&it->second.inst:nullptr; }
ModelHandle World::modelHandleOf(ObjectId id)const{ auto it=rt_.find(id); return it==rt_.end()?ModelHandle{}:it->second.modelH; }
World::ModelStatus World::modelStatus(ObjectId id)const{
  ModelStatus s; auto it=rt_.find(id); if(it==rt_.end()||!it->second.modelH.valid()) return s;
  s.state=assets_.state(it->second.modelH); if(s.state==AssetState::Failed) s.error=assets_.error(it->second.modelH); return s; }
void World::syncObject(Object& o,RT& rt){
  const bool eff=effectiveVisible(o.id);
  // ---- primitive mesh ----
  if(o.mesh){
    const MeshRendererC& m=*o.mesh;
    if(!rt.drawn||rt.drawnPrim!=m.primitive){
      renderer_.removeDrawablesFor(o.entity);
      Drawable d; d.mesh=primitiveMesh(m.primitive); d.entity=o.entity; d.castShadows=m.castShadows; d.visible=eff;
      MaterialHandle mh=m.material.empty()?MaterialHandle{}:materialHandle(m.material); d.material=mh; renderer_.add(d);
      rt.drawn=true; rt.drawnPrim=m.primitive; rt.drawnMat=m.material; rt.drawnCast=m.castShadows; rt.drawnMatHandle=mh; rt.visibleKnown=false;
    } else if(rt.drawnMat!=m.material||rt.drawnCast!=m.castShadows){
      MaterialHandle mh=m.material.empty()?MaterialHandle{}:materialHandle(m.material);
      renderer_.forEachDrawable([&](Drawable& d){ if(d.entity.index==o.entity.index&&d.entity.gen==o.entity.gen){ d.material=mh; d.castShadows=m.castShadows; } });
      rt.drawnMat=m.material; rt.drawnCast=m.castShadows; rt.drawnMatHandle=mh;
    }
  } else if(rt.drawn){ renderer_.removeDrawablesFor(o.entity); rt.drawn=false; }
  // ---- imported model ----
  if(o.model){
    const ModelC& m=*o.model;
    if(rt.modelPath!=m.path){
      if(rt.inst.valid()) assets_.destroyInstance(rt.inst,scene_);
      if(rt.modelH.valid()){ assets_.release(rt.modelH); rt.modelH={}; }
      rt.modelPath=m.path; rt.modelOverrides.clear(); rt.overrideHandles.clear(); rt.failLogged=false;
      if(!m.path.empty()) rt.modelH=assets_.loadModelAsync(resolve(m.path));
    }
    const bool wantSkinned=o.animator.has_value();                          // Stage 7: animated models get real skinned drawables (palette slots), others the bind-pose proxy
    if(rt.inst.valid()&&rt.instSkinned!=wantSkinned) assets_.destroyInstance(rt.inst,scene_);
    if(rt.modelH.valid()&&!rt.inst.valid()){
      AssetState st=assets_.state(rt.modelH);
      if(st==AssetState::Ready){ InstantiateOptions io; io.skinned=wantSkinned; io.forceCpuSkinning=wantSkinned&&!o.animator->gpuSkinning; rt.inst=assets_.instantiate(rt.modelH,scene_,o.entity,io); rt.instSkinned=wantSkinned; rt.visibleKnown=false; }
      else if(st==AssetState::Failed&&!rt.failLogged){ rt.failLogged=true; logError("world","model '"+m.path+"' failed to load: "+assets_.error(rt.modelH)); }
    }
    if(rt.inst.valid()&&rt.modelOverrides!=m.materialOverrides){
      const ModelAsset* a=assets_.get(rt.modelH);
      if(a){
        std::vector<int> idx; for(auto& kv:rt.modelOverrides) idx.push_back(kv.first); for(auto& kv:m.materialOverrides) idx.push_back(kv.first);
        std::sort(idx.begin(),idx.end()); idx.erase(std::unique(idx.begin(),idx.end()),idx.end());
        for(int i:idx){
          if(i<0||i>=(int)a->materials.size()) continue;
          MaterialHandle orig=a->materials[i], oldH=rt.overrideHandles.count(i)?rt.overrideHandles[i]:orig, newH=orig;
          auto it=m.materialOverrides.find(i); if(it!=m.materialOverrides.end()){ MaterialHandle h=materialHandle(it->second); if(h.valid()) newH=h; }
          renderer_.forEachDrawable([&](Drawable& d){ if((d.material==orig||d.material==oldH)&&isUnder(d.entity,o.entity)) d.material=newH; });
          rt.overrideHandles[i]=newH;
        }
        rt.modelOverrides=m.materialOverrides;
      }
    }
  } else if(rt.modelH.valid()||rt.inst.valid()||!rt.modelPath.empty()){
    if(rt.inst.valid()) assets_.destroyInstance(rt.inst,scene_);
    if(rt.modelH.valid()){ assets_.release(rt.modelH); rt.modelH={}; }
    rt.modelPath.clear(); rt.modelOverrides.clear(); rt.overrideHandles.clear();
  }
  // ---- visibility of every drawable of this object ----
  if(!rt.visibleKnown||rt.appliedVisible!=eff){
    renderer_.forEachDrawable([&](Drawable& d){ if(isUnder(d.entity,o.entity)) d.visible=eff; });
    rt.appliedVisible=eff; rt.visibleKnown=true; }
  // ---- LOD group (Stage 10.2) ----
  if(o.lod){
    const LodGroupC& L=*o.lod; const bool sphere=o.mesh&&o.mesh->primitive==PrimitiveKind::Sphere;
    LodOverride ov; ov.enabled=L.enabled; ov.bias=L.bias; ov.mode=L.mode==LodModeC::Inherit?-1:(L.mode==LodModeC::ScreenSize?0:1); ov.customThresholds=L.customThresholds;
    ov.screen[0]=L.screen1; ov.screen[1]=L.screen2; ov.screen[2]=L.screen3; ov.distance[0]=L.dist1; ov.distance[1]=L.dist2; ov.distance[2]=L.dist3;
    ov.crossFade=L.crossFade==LodFadeC::Inherit?-1:(L.crossFade==LodFadeC::On?1:0); ov.shadowOffset=L.shadowOffset; ov.cullScreenSize=L.cullScreenSize>0.f?L.cullScreenSize:-1.f;
    const bool fresh=rt.lodOv==0xFFFFFFFFu;
    if(fresh) rt.lodOv=renderer_.createLodOverride(ov); else if(!(rt.lodApplied==L)) renderer_.setLodOverride(rt.lodOv,ov);
    rt.lodApplied=L;
    const uint64_t key=((uint64_t)(rt.inst.valid()?rt.inst.root.index+1:0)<<32)|((uint64_t)rt.drawn<<8)|(uint64_t)(sphere?1:0);
    if(fresh||key!=rt.lodKey){ rt.lodKey=key; const uint32_t grp=sphere?sphereLodGroup():0xFFFFFFFFu; const uint32_t ovId=rt.lodOv; rt.lodSphere=sphere;
      renderer_.forEachDrawable([&](Drawable& d){ if(!isUnder(d.entity,o.entity)) return; d.lodOverride=ovId;
        if(sphere&&d.entity.index==o.entity.index&&d.entity.gen==o.entity.gen&&d.lodGroup==0xFFFFFFFFu) d.lodGroup=grp; }); }
  } else if(rt.lodOv!=0xFFFFFFFFu){
    const uint32_t sg=sphereLod_; const bool wasSphere=rt.lodSphere; GpuMesh base=primMade_[(int)PrimitiveKind::Sphere]?prim_[(int)PrimitiveKind::Sphere]:GpuMesh{};
    renderer_.forEachDrawable([&](Drawable& d){ if(!isUnder(d.entity,o.entity)) return; d.lodOverride=0xFFFFFFFFu;
      if(wasSphere&&sg!=0xFFFFFFFFu&&d.lodGroup==sg&&d.entity.index==o.entity.index){ d.lodGroup=0xFFFFFFFFu; d.mesh=base; d.lodLevel=0; d.lodFade=1.f; } });
    renderer_.releaseLodOverride(rt.lodOv); rt.lodOv=0xFFFFFFFFu; rt.lodKey=0; rt.lodSphere=false; }
  // ---- light ----
  if(o.light){
    Mat4 W=scene_.get(o.entity).world; Vec3 p=W.transformPoint({0,0,0}); Vec3 dir=normalize(W.transformPoint({0,0,-1})-p);
    LightDesc d=o.light->desc; d.position=p; d.direction=dir; d.enabled=d.enabled&&eff;
    if(!rt.lightH.valid()) rt.lightH=renderer_.addLight(d); else if(LightDesc* l=renderer_.light(rt.lightH)) *l=d;
  } else if(rt.lightH.valid()){ renderer_.removeLight(rt.lightH); rt.lightH={}; }
  // ---- reflection probe (re-captured only when it changed) ----
  if(o.probe){
    Vec3 p=scene_.get(o.entity).world.transformPoint({0,0,0});
    bool same=rt.probeH.valid()&&rt.probeApplied==*o.probe&&rt.probePos.x==p.x&&rt.probePos.y==p.y&&rt.probePos.z==p.z;
    if(!same){ if(rt.probeH.valid()) renderer_.removeReflectionProbe(rt.probeH);
      ReflectionProbeDesc d; d.position=p; d.boxMin=p-o.probe->extents; d.boxMax=p+o.probe->extents; d.intensity=o.probe->intensity; d.parallax=o.probe->parallax;
      rt.probeH=renderer_.addReflectionProbe(d); rt.probeApplied=*o.probe; rt.probePos=p; }
  } else if(rt.probeH.valid()){ renderer_.removeReflectionProbe(rt.probeH); rt.probeH={}; }
}
void World::sync(){
  scene_.updateTransforms();
  for(ObjectId id:allIds()) syncObject(objects_.at(id),rt_[id]);
  applySettings();
}
// ================================================================================================ material assets
World::MatEntry& World::matEntry(const std::string& rel){ return mats_[rel]; }
void World::applyAssetToMaterial(const MaterialAsset& a,MaterialHandle h,const std::string& rel){
  MaterialLibrary& L=renderer_.materials(); MatEntry& e=matEntry(rel);
  L.setColorSRGB(h,"BaseColor",a.baseColor[0],a.baseColor[1],a.baseColor[2]); L.setScalar(h,"Opacity",a.opacity);
  L.setScalar(h,"Metallic",a.metallic); L.setScalar(h,"Roughness",a.roughness); L.setScalar(h,"Specular",a.specular);
  L.setColorSRGB(h,"EmissiveColor",a.emissive[0],a.emissive[1],a.emissive[2]); L.setScalar(h,"EmissiveIntensity",a.emissiveIntensity);
  L.setScalar(h,"NormalStrength",a.normalStrength); L.setScalar(h,"AOStrength",a.aoStrength); L.setScalar(h,"OpacityMaskClip",a.alphaCutoff);
  L.setVector(h,"UVTiling",a.uvTiling,2); L.setVector(h,"UVOffset",a.uvOffset,2);
  L.setBlendMode(h,a.blend); L.setTwoSided(h,a.twoSided);
  const std::vector<std::string> prevMissing=e.missingTextures; e.missingTextures.clear();
  for(uint32_t i=0;i<kTextureSlotCount;i++){
    const std::string& path=a.textures[i];
    if(path.empty()){ if(!e.everApplied||!e.applied.textures[i].empty()) L.clearTexture(h,(TextureSlot)i); continue; }
    const bool unchanged=e.everApplied&&e.applied.textures[i]==path&&std::find(prevMissing.begin(),prevMissing.end(),path)==prevMissing.end();
    if(unchanged) continue;
    std::string err; if(!L.loadTexture(h,(TextureSlot)i,resolve(path),&err)){ e.missingTextures.push_back(path); logWarn("world","material '"+rel+"': texture '"+path+"' not loaded ("+err+")"); }
  }
  e.applied=a; e.everApplied=true;
}
MaterialHandle World::materialHandle(const std::string& rel){
  if(rel.empty()) return {};
  MatEntry& e=matEntry(rel);
  if(!e.loaded){
    e.loaded=true; std::string err;
    if(!loadMaterialAsset(resolve(rel),e.asset,&err)){ e.ok=false; e.error=err; logWarn("world","material asset missing or invalid: "+rel+" ("+err+")"); return {}; }
    MaterialLibrary& L=renderer_.materials();
    if(!master_.valid()){ master_=L.find("M_EditorPBR"); if(!master_.valid()) master_=L.createMaterial("M_EditorPBR"); }
    std::string nm="nxmat:"+rel; MaterialHandle h=L.find(nm); if(!h.valid()) h=L.createInstance(nm,master_);
    e.handle=h; e.ok=true; applyAssetToMaterial(e.asset,h,rel);
  }
  return e.ok?e.handle:MaterialHandle{};
}
const MaterialAsset* World::materialAsset(const std::string& rel){ materialHandle(rel); auto it=mats_.find(rel); return it!=mats_.end()&&it->second.ok?&it->second.asset:nullptr; }
bool World::setMaterialAsset(const std::string& rel,const MaterialAsset& a,std::string* err){
  if(!materialAsset(rel)){ if(err)*err="material '"+rel+"' is not loaded"; return false; }
  MatEntry& e=matEntry(rel); e.asset=a; e.dirty=true; applyAssetToMaterial(a,e.handle,rel); revision_++; return true; }
bool World::saveMaterialAsset(const std::string& rel,std::string* err){
  auto it=mats_.find(rel); if(it==mats_.end()||!it->second.ok){ if(err)*err="material not loaded"; return false; }
  if(!nx::saveMaterialAsset(resolve(rel),it->second.asset,err)) return false;
  it->second.dirty=false; return true; }
bool World::materialDirty(const std::string& rel)const{ auto it=mats_.find(rel); return it!=mats_.end()&&it->second.dirty; }
std::vector<std::string> World::dirtyMaterials()const{ std::vector<std::string> v; for(auto& kv:mats_) if(kv.second.dirty) v.push_back(kv.first); return v; }
bool World::reloadMaterial(const std::string& rel){
  auto it=mats_.find(rel); MaterialHandle keep; if(it!=mats_.end()&&it->second.ok) keep=it->second.handle;
  if(it!=mats_.end()) it->second.loaded=false;
  MatEntry& e=matEntry(rel); std::string err; MaterialAsset a;
  if(!loadMaterialAsset(resolve(rel),a,&err)){ e.loaded=true; e.ok=false; e.error=err; return false; }
  e.asset=a; e.dirty=false; e.loaded=true; e.ok=true;
  if(!keep.valid()){ materialHandle(rel); return true; }
  e.handle=keep; applyAssetToMaterial(a,keep,rel); revision_++; return true; }
std::vector<MissingResource> World::findMissingResources(){
  std::vector<MissingResource> out;
  auto exists=[&](const std::string& rel){ std::error_code ec; return !rel.empty()&&fs::is_regular_file(fs::path(resolve(rel)),ec); };
  auto add=[&](const char* kind,const std::string& path,const Object& o){
    for(auto& m:out) if(m.kind==kind&&m.path==path&&m.usedBy==o.id) return;
    out.push_back({kind,path,o.id,o.name}); };
  auto checkMaterial=[&](const std::string& rel,const Object& o){
    if(rel.empty()) return;
    if(!exists(rel)){ add("material",rel,o); return; }
    MaterialAsset a; if(!loadMaterialAsset(resolve(rel),a)){ add("material",rel,o); return; }
    for(uint32_t i=0;i<kTextureSlotCount;i++) if(!a.textures[i].empty()&&!exists(a.textures[i])) add("texture",a.textures[i],o); };
  for(ObjectId id:allIds()){ const Object& o=objects_.at(id);
    if(o.animator&&!o.animator->controller.empty()&&!exists(o.animator->controller)) add("controller",o.animator->controller,o);
    if(o.mesh) checkMaterial(o.mesh->material,o);
    if(o.model){ if(!o.model->path.empty()&&!exists(o.model->path)) add("model",o.model->path,o);
      else if(modelStatus(id).state==AssetState::Failed) add("model",o.model->path,o);
      for(auto& kv:o.model->materialOverrides) checkMaterial(kv.second,o); } }
  return out;
}
}
