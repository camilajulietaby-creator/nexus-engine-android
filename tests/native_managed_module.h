// TEST DOUBLE, NOT C#: a native C++ implementation of the managed side of the NEXUS scripting ABI (NxManagedApi). It exists because the development sandbox has no
// .NET / Mono / C# compiler. It exercises EXACTLY the same boundary a C# runtime uses (function-pointer tables, handles, JSON fields, exception reporting), so the
// engine side (ScriptSystem, host API, lifecycle, events, error handling, hot reload) is genuinely tested; it says nothing about the C# sources, which were never compiled.
// "Assemblies" are named builtin:v1, builtin:v2 (changed behaviour, for hot reload) and builtin:broken (always fails to load, like a compile error).
#pragma once
#include "../engine/scripting/ScriptABI.h"
#include "../engine/core/Json.h"
#include <cmath>
#include <cstring>
#include <functional>
#include <map>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>
namespace nativemod {
using nx::Json;
struct FieldDesc { std::string name, type; Json def; bool hasRange=false; float min=0,max=0; std::vector<std::string> options; };
struct Module;
struct Script {
  virtual ~Script(){}
  Module* mod=nullptr; const NxHostApi* host=nullptr; NxScriptHandle handle=0; NxObjectId self=0; std::string cls; std::map<std::string,Json> values;
  virtual void onCreate(){} virtual void onStart(){} virtual void onUpdate(float){} virtual void onFixed(float){} virtual void onDestroy(){} virtual void onEnable(){} virtual void onDisable(){} virtual void onCollision(const NxCollisionEvent&){}
  float f(const char* k,float d=0)const{ auto it=values.find(k); return it!=values.end()&&it->second.isNumber()?it->second.asFloat():d; }
  bool b(const char* k)const{ auto it=values.find(k); return it!=values.end()&&it->second.asBool(); }
  std::string s(const char* k)const{ auto it=values.find(k); return it!=values.end()?it->second.asString():std::string(); }
  uint64_t id(const char* k)const{ auto it=values.find(k); return it!=values.end()?it->second.asU64():0; }
};
struct ClassDef { std::string name; std::vector<FieldDesc> fields; std::function<Script*()> make; };
struct Module {
  const NxHostApi* host=nullptr; std::string version; bool loaded=false, unloadSupported=true; std::map<std::string,ClassDef> classes;
  std::map<NxScriptHandle,std::unique_ptr<Script>> inst; NxScriptHandle next=1; std::string lastError; std::vector<std::string> events;   // events: "Class#object:Event"
  uint64_t updateCalls=0, batchCalls=0, hostCallsMade=0;
  void ev(Script* s,const char* e){ events.push_back(s->cls+"#"+std::to_string(s->self)+":"+e); }
};
inline Module& M(){ static Module m; return m; }
inline Module*& Mp(){ static Module* p=&M(); return p; }
#define MOD (*Mp())

// ------------------------------------------------------------------------------------------------ scripts
struct Rotator:Script { void onUpdate(float dt)override{ NxTransform t; if(!host->get_transform(self,NX_SPACE_LOCAL,&t)) return; float a=f("speed",90)*dt*3.14159265f/180.f*(b("reverse")?-1.f:1.f)*(MOD.version=="builtin:v2"?2.f:1.f);
    float hs=std::sin(a/2),hc=std::cos(a/2); NxQuat q=t.rotation; NxQuat r{0,hs,0,hc}; NxQuat o{r.w*q.x+r.x*q.w+r.y*q.z-r.z*q.y, r.w*q.y-r.x*q.z+r.y*q.w+r.z*q.x, r.w*q.z+r.x*q.y-r.y*q.x+r.z*q.w, r.w*q.w-r.x*q.x-r.y*q.y-r.z*q.z}; t.rotation=o; host->set_transform(self,NX_SPACE_LOCAL,&t); } };
struct Counter:Script { int updates=0, fixed=0; void onCreate()override{ MOD.ev(this,"Create"); } void onStart()override{ MOD.ev(this,"Start"); } void onUpdate(float)override{ updates++; if(updates==1) MOD.ev(this,"Update1"); }
  void onFixed(float)override{ fixed++; if(fixed==1) MOD.ev(this,"Fixed1"); } void onDestroy()override{ MOD.ev(this,"Destroy"); } void onEnable()override{ MOD.ev(this,"Enable"); } void onDisable()override{ MOD.ev(this,"Disable"); } };
struct Thrower:Script { bool should(const char* w)const{ return s("where")==w; }
  void onCreate()override{ if(should("Create")) throw std::runtime_error("boom in OnCreate"); } void onStart()override{ if(should("Start")) throw std::runtime_error("boom in OnStart"); }
  void onUpdate(float)override{ if(should("Update")) throw std::runtime_error("boom in OnUpdate"); } void onFixed(float)override{ if(should("Fixed")) throw std::runtime_error("boom in OnFixedUpdate"); }
  void onDestroy()override{ MOD.ev(this,"Destroy"); if(should("Destroy")) throw std::runtime_error("boom in OnDestroy"); } void onCollision(const NxCollisionEvent&)override{ if(should("Collision")) throw std::runtime_error("boom in OnCollision"); } };
struct CollisionLogger:Script { void onCollision(const NxCollisionEvent& e)override{ static const char* n[6]={"CollisionEnter","CollisionStay","CollisionExit","TriggerEnter","TriggerStay","TriggerExit"}; MOD.events.push_back(cls+"#"+std::to_string(self)+":"+n[e.type%6]+"("+std::to_string(e.other)+")");
    if(b("destroyOther")&&e.type==NX_COLLISION_ENTER) host->destroy_object(e.other); } };
struct Spawner:Script { int n=0; void onUpdate(float)override{ if(n>=(int)f("count",1)) return; NxObjectId c=host->instantiate(id("prefab"),0); if(c){ NxTransform t; t.position={(float)n,0,0}; t.rotation={0,0,0,1}; t.scale={1,1,1}; host->set_transform(c,NX_SPACE_WORLD,&t); } n++; } };
struct Mover:Script { void onFixed(float)override{ float x=host->get_axis("Horizontal"), z=host->get_axis("Vertical"); if(x!=0||z!=0) host->add_force(self,NxVec3{x*10,0,-z*10},NX_FORCE); } void onUpdate(float)override{ if(host->key_pressed(50)) host->add_force(self,NxVec3{0,5,0},NX_IMPULSE); } };
struct Perf:Script { double sum=0; void onUpdate(float dt)override{ sum+=dt; } void onFixed(float dt)override{ sum+=dt; } };
struct Destroyer:Script { int n=0; void onUpdate(float)override{ if(++n==(int)f("after",1)){ host->destroy_object(id("target")?id("target"):self); MOD.ev(this,"Requested"); } if(n>(int)f("after",1)){ NxTransform t; bool ok=host->get_transform(self,NX_SPACE_LOCAL,&t); (void)ok; } } void onDestroy()override{ MOD.ev(this,"Destroy"); NxTransform t; int ok=host->get_transform(self,NX_SPACE_LOCAL,&t); MOD.events.push_back(cls+"#"+std::to_string(self)+":DestroyTransform="+std::to_string(ok)); } };
struct Reader:Script { void onUpdate(float)override{ NxTransform t; int ok=host->get_transform(id("target"),NX_SPACE_WORLD,&t); int ex=host->object_exists(id("target")); char nm[64]; int ln=host->get_name(id("target"),nm,sizeof nm); MOD.events.push_back("Reader:target ok="+std::to_string(ok)+" exists="+std::to_string(ex)+" name="+std::to_string(ln)); } };
struct Abuser:Script { void onUpdate(float)override{ // hostile calls: every one must fail cleanly
    NxTransform t; int r=0; r+=host->get_transform(0xFFFFFFFFFFull,NX_SPACE_WORLD,&t); r+=host->get_transform(self,99,&t); r+=host->get_transform(self,NX_SPACE_WORLD,nullptr); r+=host->set_property(self,nullptr,nullptr,nullptr); r+=host->set_property(self,"Light","intensity","{not json");
    r+=host->get_name(self,nullptr,0)<0; NxTransform bad{}; bad.position={NAN,0,0}; bad.rotation={0,0,0,1}; bad.scale={1,1,1}; r+=host->set_transform(self,NX_SPACE_LOCAL,&bad); NxTransform zero{}; r+=host->set_transform(self,NX_SPACE_LOCAL,&zero);
    r+=host->add_component(self,"NoSuchComponent"); r+=host->create_primitive("teapot","x",0)!=0; r+=host->find_object(nullptr)!=0; r+=host->destroy_object(0xABCDEF); r+=host->instantiate(0xABCDEF,0)!=0; r+=host->add_force(self,NxVec3{NAN,0,0},0);
    MOD.events.push_back("Abuser:successes="+std::to_string(r)); } };
inline void ensureClasses(){
  Module& m=MOD; m.classes.clear(); auto add=[&](const char* n,std::vector<FieldDesc> f,std::function<Script*()> mk){ ClassDef c; c.name=n; c.fields=std::move(f); c.make=std::move(mk); m.classes[n]=std::move(c); };
  auto fd=[](const char* n,const char* t,Json d){ FieldDesc f; f.name=n; f.type=t; f.def=d; return f; };
  FieldDesc speed=fd("speed","float",Json(90)); speed.hasRange=true; speed.min=0; speed.max=720;
  FieldDesc where=fd("where","enum",Json("None")); where.options={"None","Create","Start","Update","Fixed","Destroy","Collision"};
  std::vector<FieldDesc> rot={speed,fd("label","string",Json("spin")),fd("axis","vec3",[]{ Json a=Json::array(); a.push(0); a.push(1); a.push(0); return a; }())}; if(m.version=="builtin:v2") rot.push_back(fd("reverse","bool",Json(false)));
  add("Rotator",rot,[]{ return new Rotator; }); add("Counter",{},[]{ return new Counter; }); add("Thrower",{where},[]{ return new Thrower; }); add("CollisionLogger",{fd("destroyOther","bool",Json(false))},[]{ return new CollisionLogger; });
  add("Spawner",{fd("prefab","object",Json(0)),fd("count","int",Json(1))},[]{ return new Spawner; }); add("Mover",{},[]{ return new Mover; }); add("Perf",{},[]{ return new Perf; });
  add("Destroyer",{fd("after","int",Json(1)),fd("target","object",Json(0))},[]{ return new Destroyer; }); add("Reader",{fd("target","object",Json(0))},[]{ return new Reader; }); add("Abuser",{},[]{ return new Abuser; });
  if(m.version=="builtin:v2") add("NewInV2",{},[]{ return new Counter; }); }

// ------------------------------------------------------------------------------------------------ NxManagedApi implementation
inline void setErr(char* e,int cap,const std::string& m){ if(e&&cap>0){ size_t n=std::min<size_t>(m.size(),(size_t)cap-1); std::memcpy(e,m.data(),n); e[n]=0; } }
inline Script* get(NxScriptHandle h){ auto it=MOD.inst.find(h); return it==MOD.inst.end()?nullptr:it->second.get(); }
inline bool guarded(Script* s,const char* method,const std::function<void()>& fn){
  try{ fn(); return true; } catch(const std::exception& e){ MOD.lastError=e.what(); MOD.host->report_exception(s->handle,s->cls.c_str(),method,e.what(),"   at nativemod::Script (test double stack)"); }
  catch(...){ MOD.lastError="unknown exception"; MOD.host->report_exception(s->handle,s->cls.c_str(),method,"unknown exception",""); } return false; }
inline int invoke(NxScriptHandle h,int evt,float arg){
  Script* s=get(h); if(!s){ MOD.lastError="invalid script handle"; return 0; }
  switch(evt){ case NX_EVT_CREATE: return guarded(s,"OnCreate",[&]{ s->onCreate(); }); case NX_EVT_START: return guarded(s,"OnStart",[&]{ s->onStart(); }); case NX_EVT_UPDATE: MOD.updateCalls++; return guarded(s,"OnUpdate",[&]{ s->onUpdate(arg); });
    case NX_EVT_FIXED_UPDATE: return guarded(s,"OnFixedUpdate",[&]{ s->onFixed(arg); }); case NX_EVT_DESTROY: return guarded(s,"OnDestroy",[&]{ s->onDestroy(); });
    case NX_EVT_ENABLE: return guarded(s,"OnEnable",[&]{ s->onEnable(); }); case NX_EVT_DISABLE: return guarded(s,"OnDisable",[&]{ s->onDisable(); }); } MOD.lastError="unknown event"; return 0; }
inline int load_assembly(const char* path,char* err,int cap){
  std::string p=path?path:""; if(p=="builtin:broken"){ setErr(err,cap,"Scripts/Broken.cs(12,17): error CS1002: ; expected"); return 0; } if(p!="builtin:v1"&&p!="builtin:v2"){ setErr(err,cap,"assembly not found: "+p); return 0; }
  MOD.version=p; ensureClasses(); MOD.loaded=true; return 1; }
inline int unload_assembly(){ if(!MOD.unloadSupported){ MOD.lastError="unloading is not supported by this runtime"; return 0; } MOD.inst.clear(); MOD.classes.clear(); MOD.loaded=false; return 1; }
inline int describe(char* buf,int cap){ Json root=Json::object(); root.set("abi",1); Json arr=Json::array();
  for(auto& kv:MOD.classes){ Json c=Json::object(); c.set("name",kv.first); Json fs=Json::array(); for(auto& f:kv.second.fields){ Json j=Json::object(); j.set("name",f.name); j.set("type",f.type); j.set("default",f.def); if(f.hasRange){ j.set("min",f.min); j.set("max",f.max); }
      if(!f.options.empty()){ Json o=Json::array(); for(auto& x:f.options) o.push(x); j.set("options",o); } fs.push(j); } c.set("fields",fs); arr.push(c); }
  root.set("classes",arr); std::string t=root.dump(); setErr(buf,cap,t); return (int)t.size(); }
inline NxScriptHandle create_instance(const char* cls,NxObjectId owner,char* err,int cap){
  auto it=MOD.classes.find(cls?cls:""); if(it==MOD.classes.end()){ setErr(err,cap,std::string("unknown script class '")+(cls?cls:"")+"'"); return 0; }
  std::unique_ptr<Script> s(it->second.make()); s->mod=&MOD; s->host=MOD.host; s->self=owner; s->cls=cls; s->handle=MOD.next++; for(auto& f:it->second.fields) s->values[f.name]=f.def; NxScriptHandle h=s->handle; MOD.inst[h]=std::move(s); return h; }
inline int set_fields(NxScriptHandle h,const char* json,char* err,int cap){ Script* s=get(h); if(!s){ setErr(err,cap,"invalid handle"); return 0; } Json j; std::string e; if(!Json::parse(json?json:"",j,&e)||!j.isObject()){ setErr(err,cap,"bad JSON: "+e); return 0; }
  auto& cd=MOD.classes[s->cls]; for(auto& kv:j.members()){ bool known=false; for(auto& f:cd.fields) if(f.name==kv.first) known=true; if(!known){ setErr(err,cap,"no public field '"+kv.first+"'"); return 0; } s->values[kv.first]=kv.second; } return 1; }
inline int get_fields(NxScriptHandle h,char* buf,int cap){ Script* s=get(h); if(!s) return -1; Json o=Json::object(); for(auto& kv:s->values) o.set(kv.first,kv.second); std::string t=o.dump(); setErr(buf,cap,t); return (int)t.size(); }
inline int collision(NxScriptHandle h,const NxCollisionEvent* e){ Script* s=get(h); if(!s||!e) return 0; return guarded(s,"OnCollision",[&]{ s->onCollision(*e); }); }
inline int invoke_batch(const NxScriptHandle* hs,int n,int evt,float arg){ MOD.batchCalls++; int fails=0; for(int i=0;i<n;i++) if(!invoke(hs[i],evt,arg)) fails++; return fails; }
inline void destroy_instance(NxScriptHandle h){ MOD.inst.erase(h); }
inline void shutdown_(){ MOD.inst.clear(); MOD.classes.clear(); MOD.loaded=false; }
inline int last_error(char* b,int c){ setErr(b,c,MOD.lastError); return (int)MOD.lastError.size(); }
inline int fill(const NxHostApi* host,NxManagedApi* out){
  if(!host||!out) return 0; MOD.host=host; MOD.inst.clear(); MOD.events.clear(); MOD.lastError.clear(); MOD.loaded=false; MOD.classes.clear(); out->abiVersion=NX_SCRIPT_ABI_VERSION; out->structSize=sizeof(NxManagedApi);
  out->shutdown=shutdown_; out->load_assembly=load_assembly; out->unload_assembly=unload_assembly; out->describe_classes=describe; out->create_instance=create_instance; out->destroy_instance=destroy_instance;
  out->invoke=invoke; out->invoke_batch=invoke_batch; out->collision=collision; out->set_fields=set_fields; out->get_fields=get_fields; out->last_error=last_error; return 1; }
}
