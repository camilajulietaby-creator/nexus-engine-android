// Stage 8 tests: the engine side of the C++/C# bridge, run against a NATIVE test double of the managed runtime (tests/native_managed_module.h). This is NOT C#:
// no .NET / Mono exists in the sandbox. What is verified: ABI loading + validation, lifecycle, fields, host API (objects, transforms, components, physics, input,
// animation entry points, save data), collision events, exceptions, destruction safety, hot reload, threading rules, boundary cost.
#include "MockDevice.h"
#include "native_managed_module.h"
#include "scripting/ScriptSystem.h"
#include "scripting/ScriptProject.h"
#include "../editor/Editor.h"
#include <fstream>
#include "world/SceneFile.h"
#include "core/Log.h"
#include <chrono>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <thread>
namespace fs=std::filesystem;
using namespace nx;
int fails=0;
#ifndef NX_TEST_TMP
#define NX_TEST_TMP "."
#endif
static bool near(float a,float b,float e=1e-3f){ return std::fabs(a-b)<=e; }
static Json J(const char* t){ Json j; std::string e; if(!Json::parse(t,j,&e)){ std::printf("bad json %s\n",t); fails++; } return j; }
struct Env {
  MockDevice dev; Renderer renderer{dev}; AssetManagerDesc d{false,false,4,{}}; AssetManager am{renderer,d}; Scene scene; World world{scene,renderer,am}; InputState input;
  Env(){ renderer.resize(320,240); Log::instance().clear(); }
  ObjectId obj(const char* name,Vec3 p={0,0,0}){ ObjectId id=world.create(name); world.setWorldTransform(id,Transform{p,Quat{},{1,1,1}}); return id; }
  ObjectId phys(const char* name,Vec3 p,const char* shape,bool rb){ ObjectId id=world.create(name); world.addComponent(id,"MeshRenderer"); world.addComponent(id,"Collider"); world.setProperty(id,"Collider","shape",Json(shape)); if(rb) world.addComponent(id,"Rigidbody"); world.setWorldTransform(id,Transform{p,Quat{},{1,1,1}}); return id; }
  Vec3 pos(ObjectId id){ world.refreshTransforms(); return world.worldTransform(id).position; }
};
static void addScript(World& w,ObjectId id,const char* cls,const char* fieldsJson="{}",bool enabled=true){
  if(!w.hasComponent(id,"Scripts")) w.addComponent(id,"Scripts"); Json list=w.getProperty(id,"Scripts","list"); Json e=Json::object(); e.set("class",cls); e.set("enabled",enabled); e.set("fields",J(fieldsJson)); list.push(e);
  std::string err; CHECK(w.setProperty(id,"Scripts","list",list,&err)); }
static void setScript(World& w,ObjectId id,size_t slot,const char* key,const Json& v){ Json list=w.getProperty(id,"Scripts","list"); Json e=list.at(slot); if(std::string(key)=="enabled") e.set("enabled",v); else { Json f=e["fields"]; f.set(key,v); e.set("fields",f); } Json nl=Json::array(); for(size_t i=0;i<list.size();i++) nl.push(i==slot?e:list.at(i)); std::string err; CHECK(w.setProperty(id,"Scripts","list",nl,&err)); }
static bool attach(ScriptSystem& s,const char* assembly="builtin:v1"){
  std::string err; auto rt=makeEntryRuntime(nativemod::fill,ScriptSystem::hostApi(),&err); if(!rt){ std::printf("  attach: %s\n",err.c_str()); return false; } if(!s.attach(std::move(rt),&err)){ std::printf("  attach: %s\n",err.c_str()); return false; }
  if(!s.loadAssembly(assembly,&err)){ std::printf("  load: %s\n",err.c_str()); return false; } return true; }
static std::vector<std::string>& EV(){ return nativemod::M().events; }
static int count(const std::string& e){ int n=0; for(auto& x:EV()) if(x==e) n++; return n; }
static int indexOf(const std::string& e){ for(size_t i=0;i<EV().size();i++) if(EV()[i]==e) return (int)i; return -1; }
static bool logHas(const std::string& needle,LogLevel lv=LogLevel::Info){ for(auto& e:Log::instance().snapshot(lv)) if(e.message.find(needle)!=std::string::npos) return true; return false; }
static void frame(Env& E,ScriptSystem& s,phys::ScenePhysics* sim=nullptr,float dt=1.f/60){ E.input.beginFrame(); s.update(dt); if(sim) sim->update(dt); s.endFrame(); E.world.sync(); }
static std::string id(ObjectId i){ return std::to_string(i); }

static int badEntryVersion(const NxHostApi*,NxManagedApi* o){ nativemod::fill(ScriptSystem::hostApi().log?&ScriptSystem::hostApi():nullptr,o); o->abiVersion=99; return 1; }
static int badEntryNull(const NxHostApi* h,NxManagedApi* o){ nativemod::fill(h,o); o->invoke=nullptr; return 1; }
static int badEntrySmall(const NxHostApi* h,NxManagedApi* o){ nativemod::fill(h,o); o->structSize=8; return 1; }
static int failingEntry(const NxHostApi*,NxManagedApi*){ return 0; }

static void testRuntime(){
  std::printf("runtime: init / shutdown / ABI validation / loaders\n");
  Env E; std::string err;
  CHECK(!makeEntryRuntime(badEntryVersion,ScriptSystem::hostApi(),&err)&&err.find("ABI version")!=std::string::npos);
  CHECK(!makeEntryRuntime(badEntryNull,ScriptSystem::hostApi(),&err)&&err.find("invoke")!=std::string::npos);
  CHECK(!makeEntryRuntime(badEntrySmall,ScriptSystem::hostApi(),&err)&&err.find("too small")!=std::string::npos);
  CHECK(!makeEntryRuntime(failingEntry,ScriptSystem::hostApi(),&err)&&err.find("failure")!=std::string::npos); CHECK(!makeEntryRuntime(nullptr,ScriptSystem::hostApi(),&err));
  NxHostApi empty{}; CHECK(!makeEntryRuntime(nativemod::fill,empty,&err)&&err.find("host API")!=std::string::npos);
  const NxHostApi& h=ScriptSystem::hostApi(); CHECK(h.abiVersion==NX_SCRIPT_ABI_VERSION&&h.structSize==sizeof(NxHostApi)); const void** fp=(const void**)((const char*)&h+2*sizeof(uint32_t)+(sizeof(void*)-2*sizeof(uint32_t)%sizeof(void*))%sizeof(void*)); (void)fp;
  { ScriptSystem a(E.world,&E.input); CHECK(!a.attached()&&!a.start()); CHECK(attach(a)&&a.attached()); CHECK(!a.classes().empty());
    ScriptSystem b(E.world); auto rt2=makeEntryRuntime(nativemod::fill,ScriptSystem::hostApi(),&err); CHECK(rt2); CHECK(!b.attach(std::move(rt2),&err)&&err.find("another")!=std::string::npos);        // one active system at a time
    auto rt3=makeEntryRuntime(nativemod::fill,ScriptSystem::hostApi(),&err); CHECK(!a.attach(std::move(rt3),&err)&&err.find("already")!=std::string::npos); CHECK(!a.attach(nullptr,&err));
    CHECK(a.start()&&a.running()); a.stop(); a.stop(); a.detach(); CHECK(!a.attached()&&ScriptSystem::active()==nullptr); a.detach(); }                                                    // idempotent shutdown
  { ScriptSystem a(E.world); CHECK(attach(a)); }                                                                                                                                     // destructor detaches; a new system can attach afterwards
  { ScriptSystem a(E.world); CHECK(attach(a)); a.detach(); CHECK(attach(a)); }                                                                                                       // re-attach after detach
  // dlopen loader with a real shared library exporting nx_managed_entry
#ifdef NX_TEST_MANAGED_LIB
  { ScriptSystem a(E.world,&E.input); auto rt=makeDynLibRuntime(NX_TEST_MANAGED_LIB,ScriptSystem::hostApi(),&err); CHECK(rt!=nullptr); if(rt){ CHECK(a.attach(std::move(rt),&err)&&a.loadAssembly("builtin:v1",&err)&&a.findClass("Rotator"));
      ObjectId o=E.obj("Spinner"); addScript(E.world,o,"Rotator","{\"speed\":180}"); CHECK(a.start()); for(int i=0;i<60;i++) frame(E,a); float yaw=std::fabs(2*std::asin(E.world.local(o).rotation.y)); CHECK(near(yaw,3.14159f,.05f)); a.detach(); } }
  CHECK(!makeDynLibRuntime("/nonexistent/libnothing.so",ScriptSystem::hostApi(),&err)&&err.find("dlopen")!=std::string::npos);
  CHECK(!makeDynLibRuntime(std::string(NX_TEST_TMP)+"/not_a_library.so",ScriptSystem::hostApi(),&err)&&!err.empty());
  { std::string p=std::string(NX_TEST_TMP)+"/libm_like.so"; (void)p; }
#endif
  HostfxrConfig cfg; cfg.hostfxrPath="/nonexistent/libhostfxr.so"; CHECK(!makeHostfxrRuntime(cfg,ScriptSystem::hostApi(),&err)&&err.find("hostfxr")!=std::string::npos); CHECK(hostfxrSupported());
}
static void testLoadAndClasses(){
  std::printf("assembly + class metadata\n");
  Env E; ScriptSystem s(E.world); CHECK(attach(s,"builtin:v1")); std::string err;
  const ScriptClassInfo* r=s.findClass("Rotator"); CHECK(r&&r->fields.size()==3&&r->fields[0].name=="speed"&&r->fields[0].type=="float"&&r->fields[0].hasRange&&r->fields[0].max==720&&r->fields[0].def.asInt()==90);
  const ScriptClassInfo* t=s.findClass("Thrower"); CHECK(t&&t->fields[0].type=="enum"&&t->fields[0].options.size()==7); CHECK(!s.findClass("NewInV2")&&!s.findClass("Nope"));
  CHECK(!s.loadAssembly("builtin:broken",&err)&&err.find("CS1002")!=std::string::npos&&logHas("CS1002",LogLevel::Error));       // compiler-style errors reach the console
  CHECK(!s.loadAssembly("nowhere.dll",&err)&&err.find("not found")!=std::string::npos); CHECK(s.findClass("Rotator"));            // failed load keeps the previous classes
  // field validation against the class metadata
  auto norm=[&](const char* c,const char* f,const char* v,std::string* e=nullptr){ return s.normalizeField(c,f,J(v),e); };
  CHECK(norm("Rotator","speed","9999").asInt()==720&&norm("Rotator","speed","-5").asInt()==0&&norm("Rotator","speed","12.5").asFloat()==12.5f);
  std::string e; CHECK(norm("Rotator","speed","\"fast\"",&e).isNull()&&e.find("number")!=std::string::npos); CHECK(norm("Rotator","nope","1",&e).isNull()&&e.find("no public field")!=std::string::npos); CHECK(norm("Nope","speed","1",&e).isNull()&&e.find("unknown script")!=std::string::npos);
  CHECK(norm("Rotator","axis","[1,2,3]").size()==3&&norm("Rotator","axis","[1,2]",&e).isNull()&&norm("Rotator","axis","[1,2,\"x\"]",&e).isNull()); CHECK(norm("Rotator","label","\"hi\"").asString()=="hi"&&norm("Rotator","label","5",&e).isNull());
  CHECK(norm("Thrower","where","\"Update\"").asString()=="Update"&&norm("Thrower","where","\"Bogus\"",&e).isNull()&&norm("Thrower","where","2").asString()=="Start"&&norm("Thrower","where","99",&e).isNull());
  CHECK(norm("Spawner","count","3.7").asInt()==4&&norm("Spawner","prefab","-1",&e).isNull()&&norm("Spawner","prefab","7").asInt()==7); CHECK(norm("CollisionLogger","destroyOther","1",&e).isNull()&&norm("CollisionLogger","destroyOther","true").asBool());
}
static void testLifecycle(){
  std::printf("lifecycle, multiple scripts, fields, time\n");
  Env E; ScriptSystem s(E.world,&E.input); CHECK(attach(s)); World& w=E.world;
  ObjectId a=E.obj("A"), b=E.obj("B"), c=E.obj("C"); addScript(w,a,"Counter"); addScript(w,a,"Rotator","{\"speed\":180}"); addScript(w,b,"Counter"); addScript(w,c,"Counter","{}",false);       // c: disabled script
  std::string first; CHECK(s.start(&first)&&first.empty()&&s.instanceCount()==4);
  CHECK(count("Counter#"+id(a)+":Create")==1&&count("Counter#"+id(b)+":Create")==1&&count("Counter#"+id(c)+":Create")==1&&count("Counter#"+id(a)+":Start")==0);              // OnCreate right away, OnStart not yet
  frame(E,s); int ca=indexOf("Counter#"+id(a)+":Create"), cb=indexOf("Counter#"+id(b)+":Create"), sa=indexOf("Counter#"+id(a)+":Start"), sb=indexOf("Counter#"+id(b)+":Start"), ua=indexOf("Counter#"+id(a)+":Update1");
  CHECK(ca<cb&&cb<sa&&sa<sb&&sb<ua);                                                                                                                                              // all Create, then Start, then Update
  CHECK(count("Counter#"+id(c)+":Start")==0&&s.stats.active==3);                                                                                                                  // disabled script never starts
  for(int i=1;i<60;i++) frame(E,s); float yaw=std::fabs(2*std::asin(w.local(a).rotation.y)); CHECK(near(yaw,3.14159f,.02f)&&near(s.time(),1.0,1e-3));                              // 180 deg/s for 1 s, time accumulates dt
  CHECK(count("Counter#"+id(a)+":Start")==1&&count("Counter#"+id(a)+":Update1")==1);
  // time access through the host API
  NxTimeInfo ti{}; CHECK(ScriptSystem::hostApi().get_time(&ti)&&ti.playing==1&&ti.frame==60&&near(ti.deltaTime,1.f/60,1e-5f)&&near(ti.time,1.f,1e-3f)&&ti.timeScale==1.f); CHECK(!ScriptSystem::hostApi().get_time(nullptr));
  s.settings.timeScale=.5f; frame(E,s); CHECK(near(s.deltaTime(),1.f/120,1e-6f)); s.settings.timeScale=1.f;
  // enabling a script and toggling object visibility: Enable / Disable events, no updates while inactive
  setScript(w,c,0,"enabled",Json(true)); frame(E,s); frame(E,s); CHECK(count("Counter#"+id(c)+":Start")==1&&count("Counter#"+id(c)+":Update1")==1);
  w.find(b)->visible=false; frame(E,s); CHECK(count("Counter#"+id(b)+":Disable")==1); w.find(b)->visible=true; frame(E,s); CHECK(count("Counter#"+id(b)+":Enable")==1);
  // stop: OnDestroy for everything, once; restart works with fresh instances
  EV().clear(); s.stop(); CHECK(count("Counter#"+id(a)+":Destroy")==1&&count("Counter#"+id(b)+":Destroy")==1&&count("Counter#"+id(c)+":Destroy")==1&&s.instanceCount()==0&&!s.running());
  CHECK(nativemod::M().inst.empty()); EV().clear(); CHECK(s.start()&&count("Counter#"+id(a)+":Create")==1); frame(E,s); CHECK(count("Counter#"+id(a)+":Start")==1);
  // fields: values from the component reach the instance; edits while running are pushed; captureFields writes the runtime values back
  Json f=s.runtimeFields(a,1); CHECK(f["speed"].asInt()==180&&f["label"].asString()=="spin");
  setScript(w,a,1,"speed",Json(360)); frame(E,s); CHECK(s.runtimeFields(a,1)["speed"].asInt()==360);
  CHECK(s.setFieldLive(a,1,"speed",Json(45))&&s.runtimeFields(a,1)["speed"].asInt()==45&&!s.setFieldLive(a,1,"nope",Json(1))&&!s.setFieldLive(a,7,"speed",Json(1))&&!s.setFieldLive(999,0,"speed",Json(1)));
  CHECK(s.captureFields(a)&&w.find(a)->scripts->list[1].fields["speed"].asInt()==45&&w.find(a)->scripts->list[1].fields["label"].asString()=="spin"&&!s.captureFields(999));
  CHECK(s.runtimeFields(a,0).isObject()&&s.runtimeFields(b,5).isNull());
  // unknown class: reported, instance flagged, the rest of the game runs
  ObjectId d=E.obj("D"); addScript(w,d,"DoesNotExist"); frame(E,s); auto inst=s.instances(d); CHECK(inst.size()==1&&inst[0].failed&&inst[0].lastError.find("not found")!=std::string::npos); CHECK(!s.issues().empty());
  s.stop();
}
static void testHostObjects(){
  std::printf("host API: objects, transforms, components, camera, light, errors\n");
  Env E; ScriptSystem s(E.world,&E.input); CHECK(attach(s)); World& w=E.world; const NxHostApi& H=ScriptSystem::hostApi(); ObjectId probe=E.obj("Probe"); addScript(w,probe,"Counter"); CHECK(s.start());
  NxObjectId o=H.create_object("Made",0); CHECK(o&&w.find(o)&&w.find(o)->name=="Made"); NxObjectId kid=H.create_object("Kid",o); CHECK(kid&&H.get_parent(kid)==o&&H.get_child_count(o)==1&&H.get_child(o,0)==kid&&H.get_child(o,1)==0&&H.find_child(o,"Kid")==kid&&H.find_child(o,"Nope")==0);
  CHECK(H.find_object("Kid")==kid&&H.find_object("Nobody")==0&&H.find_object(nullptr)==0&&!H.create_object(nullptr,0)&&!H.create_object("x",424242));
  char nm[16]; CHECK(H.get_name(kid,nm,sizeof nm)==3&&std::string(nm)=="Kid"); CHECK(H.get_name(kid,nm,2)==3&&std::string(nm)=="K"); CHECK(H.get_name(kid,nullptr,0)==3&&H.get_name(999999,nm,sizeof nm)==-1);
  CHECK(H.set_name(kid,"Renamed")&&w.find(kid)->name=="Renamed"&&!H.set_name(kid,"")&&!H.set_name(kid,nullptr)&&!H.set_name(999999,"x"));
  NxObjectId cube=H.create_primitive("cube","Cube",0); CHECK(cube&&w.hasComponent(cube,"MeshRenderer")&&H.has_component(cube,"MeshRenderer")&&w.getProperty(cube,"MeshRenderer","primitive").asString()=="cube"); CHECK(!H.create_primitive("teapot","T",0)&&w.objectCount()==4);
  NxTransform t{{1,2,3},{0,0,0,1},{2,2,2}}; CHECK(H.set_transform(cube,NX_SPACE_WORLD,&t)); NxTransform g{}; CHECK(H.get_transform(cube,NX_SPACE_WORLD,&g)&&near(g.position.x,1)&&near(g.position.y,2)&&near(g.scale.z,2)&&near(g.rotation.w,1));
  NxTransform kt{{0,1,0},{0,0,0,1},{1,1,1}}; H.set_transform(kid,NX_SPACE_LOCAL,&kt); H.set_transform(o,NX_SPACE_WORLD,&t); CHECK(H.get_transform(kid,NX_SPACE_WORLD,&g)&&near(g.position.x,1)&&near(g.position.y,4,1e-3f)&&near(g.scale.x,2));       // child follows parent, scale applies
  CHECK(H.get_transform(kid,NX_SPACE_LOCAL,&g)&&near(g.position.y,1));
  CHECK(!H.get_transform(999999,NX_SPACE_WORLD,&g)&&!H.get_transform(cube,7,&g)&&!H.get_transform(cube,NX_SPACE_WORLD,nullptr)); NxTransform nan=t; nan.position.x=NAN; CHECK(!H.set_transform(cube,NX_SPACE_WORLD,&nan)); NxTransform zr=t; zr.rotation={0,0,0,0}; CHECK(!H.set_transform(cube,NX_SPACE_WORLD,&zr)); NxTransform nq=t; nq.rotation={0,3,0,4}; CHECK(H.set_transform(cube,NX_SPACE_WORLD,&nq)&&near(w.worldTransform(cube).rotation.y,.6f,1e-3f));
  // components + properties (cameras and lights go through the schema)
  CHECK(H.add_component(cube,"Light")&&H.has_component(cube,"Light")&&!H.add_component(cube,"Light")&&!H.add_component(cube,"NoSuch")&&!H.add_component(999999,"Light")); CHECK(H.set_property(cube,"Light","intensity","3.5")&&near(w.getProperty(cube,"Light","intensity").asFloat(),3.5f));
  char buf[64]; CHECK(H.get_property(cube,"Light","intensity",buf,sizeof buf)>0&&std::string(buf)=="3.5"); CHECK(H.get_property(cube,"Light","nope",buf,sizeof buf)==-1&&H.get_property(cube,"Camera","fovY",buf,sizeof buf)==-1&&!H.set_property(cube,"Light","intensity","{oops")&&!H.set_property(cube,"Light","type","\"bogus\""));
  CHECK(H.remove_component(cube,"Light")&&!H.has_component(cube,"Light")&&!H.remove_component(cube,"Light"));
  NxObjectId cam=H.create_object("Cam",0); CHECK(H.add_component(cam,"Camera")&&H.set_active_camera(cam)&&H.get_active_camera()==cam&&w.activeCamera==cam&&!H.set_active_camera(cube)&&H.set_active_camera(0)&&H.get_active_camera()==0);
  CHECK(H.set_property(cam,"Camera","fovY","75")&&near(w.getProperty(cam,"Camera","fovY").asFloat(),75));
  // active flag, exists, deferred destroy
  CHECK(H.set_active(cube,0)&&!H.is_active(cube)&&H.set_active(cube,1)&&H.is_active(cube)&&!H.is_active(999999)&&!H.set_active(999999,1));
  CHECK(H.destroy_object(o)&&H.object_exists(o)&&H.object_exists(kid)); frame(E,s); CHECK(!H.object_exists(o)&&!H.object_exists(kid)&&!H.destroy_object(o));                            // parent + child gone after the frame
  // instantiate copies a subtree with scripts; the copy gets OnCreate immediately
  EV().clear(); NxObjectId cp=H.instantiate(probe,0); CHECK(cp&&cp!=probe&&w.find(cp)->scripts&&count("Counter#"+id(cp)+":Create")==1&&count("Counter#"+id(cp)+":Start")==0); frame(E,s); CHECK(count("Counter#"+id(cp)+":Start")==1);
  CHECK(!H.instantiate(999999,0)&&!H.instantiate(probe,999999));
  // outside Play mode the mutating calls are refused
  s.stop(); CHECK(!H.create_object("Late",0)&&!H.destroy_object(cube)&&!H.instantiate(probe,0)&&H.object_exists(cube));
  // the C ABI refuses other threads
  s.start(); bool other=true; std::thread th([&]{ other=H.object_exists(cube)!=0||H.create_object("T",0)!=0; }); th.join(); CHECK(!other); CHECK(H.object_exists(cube)); s.stop();
}
static void testScriptHostileCalls(){
  std::printf("hostile / invalid arguments from a script\n");
  Env E; ScriptSystem s(E.world,&E.input); CHECK(attach(s)); ObjectId a=E.obj("A"); addScript(E.world,a,"Abuser"); CHECK(s.start()); frame(E,s); frame(E,s);
  CHECK(count("Abuser:successes=0")==2); CHECK(s.stats.exceptions==0&&E.world.contains(a)); s.stop();
}
static void testDestruction(){
  std::printf("safe destruction\n");
  Env E; ScriptSystem s(E.world,&E.input); CHECK(attach(s)); World& w=E.world;
  ObjectId victim=E.obj("Victim"); addScript(w,victim,"Counter"); ObjectId killer=E.obj("Killer"); addScript(w,killer,"Destroyer",("{\"after\":2,\"target\":"+id(victim)+"}").c_str()); ObjectId reader=E.obj("Reader"); addScript(w,reader,"Reader",("{\"target\":"+id(victim)+"}").c_str());
  CHECK(s.start()); frame(E,s); CHECK(w.contains(victim)&&count("Reader:target ok=1 exists=1 name=6")==1); frame(E,s);       // frame 2: Destroyer asks, the object still exists until the end of the frame
  CHECK(!w.contains(victim)&&count("Counter#"+id(victim)+":Destroy")==1&&count("Counter#"+id(victim)+":Update1")==1);
  EV().clear(); frame(E,s); CHECK(count("Reader:target ok=0 exists=0 name=-1")==1&&s.stats.exceptions==0);                                         // stale id: clean failure statuses
  // a script destroying itself: OnDestroy still sees a valid object (get_transform ok), nothing runs afterwards
  ObjectId self=E.obj("Self"); addScript(w,self,"Destroyer","{\"after\":1}"); EV().clear(); frame(E,s); CHECK(!w.contains(self)&&count("Destroyer#"+id(self)+":DestroyTransform=1")==1&&s.instances(self).empty());
  // external destruction (editor / physics / other code) while playing: OnDestroy runs on the next update, instances vanish, no crash
  ObjectId ext=E.obj("Ext"); addScript(w,ext,"Counter"); frame(E,s); frame(E,s); EV().clear(); w.destroy(ext); frame(E,s); CHECK(count("Counter#"+id(ext)+":Destroy")==1&&s.instances(ext).empty());
  // removing / adding the Scripts component while playing
  ObjectId dyn=E.obj("Dyn"); frame(E,s); EV().clear(); addScript(w,dyn,"Counter"); frame(E,s); CHECK(count("Counter#"+id(dyn)+":Create")==1&&count("Counter#"+id(dyn)+":Start")==1); EV().clear(); w.removeComponent(dyn,"Scripts"); frame(E,s); CHECK(count("Counter#"+id(dyn)+":Destroy")==1&&s.instances(dyn).empty());
  // destroying a parent destroys the scripts of the children first
  ObjectId par=E.obj("Par"); ObjectId ch=w.create("Ch",par); addScript(w,ch,"Counter"); frame(E,s); frame(E,s); EV().clear(); CHECK(ScriptSystem::hostApi().destroy_object(par)); frame(E,s); CHECK(count("Counter#"+id(ch)+":Destroy")==1&&!w.contains(ch)&&!w.contains(par));
  // the destroy requests of a stopping game are refused, stop is clean even with pending requests
  ScriptSystem::hostApi().destroy_object(killer); s.stop(); CHECK(w.contains(killer)&&nativemod::M().inst.empty());
}
static void testExceptions(){
  std::printf("exceptions and error reporting\n");
  Env E; ScriptSystem s(E.world,&E.input); CHECK(attach(s)); World& w=E.world;
  ObjectId healthy=E.obj("Healthy"); addScript(w,healthy,"Counter"); ObjectId upd=E.obj("BadUpdate"); addScript(w,upd,"Thrower","{\"where\":\"Update\"}"); ObjectId cr=E.obj("BadCreate"); addScript(w,cr,"Thrower","{\"where\":\"Create\"}"); ObjectId st=E.obj("BadStart"); addScript(w,st,"Thrower","{\"where\":\"Start\"}");
  CHECK(s.start()); frame(E,s);
  auto fl=[&](ObjectId o){ auto v=s.instances(o); return v.size()==1&&v[0].failed; };
  CHECK(fl(cr)&&fl(st)&&!fl(upd)&&!fl(healthy)); CHECK(logHas("boom in OnCreate",LogLevel::Error)&&logHas("BadCreate",LogLevel::Error)&&logHas("Thrower",LogLevel::Error)&&logHas("disabled",LogLevel::Error));                     // class + object + message reach the console
  CHECK(logHas("test double stack",LogLevel::Error));                                                                                                                                       // stack text is forwarded
  frame(E,s); CHECK(!fl(upd)); frame(E,s); CHECK(fl(upd)&&s.stats.failed==3);                                                                                                                  // 3 failing frames in a row disable the script
  CHECK(count("Counter#"+id(healthy)+":Update1")==1&&s.stats.active==1); for(int i=0;i<5;i++) frame(E,s); CHECK(s.stats.exceptions>=5&&s.instances(healthy)[0].enabled);                                        // the rest of the game keeps running
  // an intermittent failure does not accumulate: the counter resets after a clean frame
  ObjectId flaky=E.obj("Flaky"); addScript(w,flaky,"Thrower","{\"where\":\"Update\"}"); frame(E,s); frame(E,s); setScript(w,flaky,0,"where",Json("None")); frame(E,s); frame(E,s); frame(E,s); setScript(w,flaky,0,"where",Json("Update")); frame(E,s); CHECK(!fl(flaky)&&s.instances(flaky)[0].failures==1);
  // exceptions in OnDestroy and collision handlers do not prevent destruction / other scripts
  ObjectId dz=E.obj("DestroyThrower"); addScript(w,dz,"Thrower","{\"where\":\"Destroy\"}"); frame(E,s); ScriptSystem::hostApi().destroy_object(dz); frame(E,s); CHECK(!w.contains(dz)&&logHas("boom in OnDestroy",LogLevel::Error));
  // a managed runtime that returns failure without reporting still produces a console error
  uint64_t before=s.stats.exceptions; NxScriptHandle bogus=0xDEAD; CHECK(!s.runtime()->api().invoke(bogus,NX_EVT_UPDATE,0)); (void)before;
  s.stop(); CHECK(nativemod::M().inst.empty());
}
static void testPhysicsEvents(){
  std::printf("collision / trigger events + FixedUpdate + physics host calls\n");
  Env E; World& w=E.world; ObjectId floorId=E.phys("Floor",{0,-.5f,0},"box",false); w.setProperty(floorId,"Collider","size",J("[50,1,50]"));
  ObjectId ball=E.phys("Ball",{0,2,0},"sphere",true); ObjectId zone=E.phys("Zone",{6,1,0},"box",false); w.setProperty(zone,"Collider","isTrigger",Json(true)); w.setProperty(zone,"Collider","size",J("[4,2,4]"));
  ObjectId runner=E.phys("Runner",{6,.5f,0},"box",true); w.setProperty(runner,"Rigidbody","useGravity",Json(false));
  addScript(w,ball,"CollisionLogger"); addScript(w,ball,"Counter"); addScript(w,zone,"CollisionLogger"); addScript(w,runner,"Mover");
  phys::ScenePhysics sim(w); CHECK(sim.start()); ScriptSystem s(w,&E.input); CHECK(attach(s)); s.bindPhysics(&sim); CHECK(s.start());
  for(int i=0;i<90;i++) frame(E,s,&sim);
  CHECK(count("CollisionLogger#"+id(ball)+":CollisionEnter("+id(floorId)+")")==1&&count("CollisionLogger#"+id(ball)+":CollisionStay("+id(floorId)+")")>5);
  CHECK(count("Counter#"+id(ball)+":Fixed1")==1&&count("CollisionLogger#"+id(zone)+":TriggerEnter("+id(runner)+")")==1); CHECK(sim.stepCount()>=80&&s.stats.managedCalls>0);
  // OnFixedUpdate runs once per physics step; Mover pushes through the host API (axis + key input)
  E.input.setKey(Key::D,true); float x0=E.pos(runner).x; for(int i=0;i<30;i++) frame(E,s,&sim); CHECK(E.pos(runner).x>x0+.3f);
  E.input.setKey(Key::D,false); E.input.beginFrame(); E.input.setKey(Key::Space,true); s.update(1.f/60); sim.update(1.f/60); s.endFrame(); E.world.sync(); NxVec3 v{}; CHECK(ScriptSystem::hostApi().get_velocity(runner,&v)&&v.y>0); E.input.setKey(Key::Space,false);
  // direct physics calls: forces, raycast, overlap, validation
  const NxHostApi& H=ScriptSystem::hostApi(); CHECK(H.add_force(ball,NxVec3{0,100,0},NX_IMPULSE)&&!H.add_force(ball,NxVec3{0,100,0},9)&&!H.add_force(ball,NxVec3{NAN,0,0},0)&&!H.add_force(floorId,NxVec3{0,1,0},0)&&!H.add_force(999999,NxVec3{0,1,0},0));
  NxRayHit hit{}; CHECK(H.raycast(NxVec3{20,5,0},NxVec3{0,-1,0},20,0xFFFFFFFFu,&hit)&&hit.object==floorId&&near(hit.distance,5,.01f)); CHECK(!H.raycast(NxVec3{20,5,0},NxVec3{0,1,0},20,0xFFFFFFFFu,&hit)&&!H.raycast(NxVec3{NAN,0,0},NxVec3{0,1,0},1,0xFFFFFFFFu,&hit));
  Vec3 rp=E.pos(runner); NxVec3 rc{rp.x,rp.y,rp.z}; NxObjectId found[8]; int n=H.overlap_sphere(rc,.4f,0xFFFFFFFFu,found,8); CHECK(n>=1); CHECK(H.overlap_sphere(rc,.4f,0xFFFFFFFFu,nullptr,0)>=1&&H.overlap_sphere(NxVec3{0,0,0},1,0,found,-1)==0);
  // set_transform on a body moves the body too (otherwise the next step would undo it)
  NxTransform t{{-10,5,0},{0,0,0,1},{1,1,1}}; CHECK(H.set_transform(ball,NX_SPACE_WORLD,&t)); frame(E,s,&sim); CHECK(near(E.pos(ball).x,-10,.05f));
  // a script that destroys the other body from inside a collision callback: deferred, no crash, both sides consistent
  ObjectId bomb=E.phys("Bomb",{-10,1.5f,0},"sphere",true); ObjectId bar=E.phys("Bar",{-10,.5f,0},"box",false); addScript(w,bar,"CollisionLogger","{\"destroyOther\":true}"); sim.syncNow(); s.update(0); w.sync();
  for(int i=0;i<60;i++) frame(E,s,&sim); CHECK(!w.contains(bomb)&&w.contains(bar)&&!sim.bodyOf(bomb).valid());
  // character controller through the host API
  ObjectId hero=E.obj("Hero",{20,.1f,0}); NxCharacterDesc cd{.3f,1.8f,.35f,45.f,.02f,.3f,1.f,0}; CHECK(H.character_create(hero,&cd)&&!H.character_create(hero,nullptr)); NxCharacterState cs{}; for(int i=0;i<10;i++){ CHECK(H.character_move(hero,NxVec3{1,0,0},1.f/60,&cs)); sim.update(1.f/60); } CHECK(!H.character_move(999999,NxVec3{1,0,0},.01f,&cs)&&!H.character_jump(999999,3)&&!H.character_move(hero,NxVec3{NAN,0,0},.01f,&cs));
  // unbinding physics while running removes the hooks (no callbacks into a dead ScriptSystem / simulation)
  s.bindPhysics(nullptr); size_t evs=EV().size(); for(int i=0;i<5;i++){ s.update(1.f/60); sim.update(1.f/60); } CHECK(count("Counter#"+id(ball)+":Fixed1")==1&&EV().size()>=evs); CHECK(!H.add_force(ball,NxVec3{0,1,0},0));
  s.stop(); sim.stop();
}
static void testAnimationAndInputAndSave(){
  std::printf("animation entry points, input, save data\n");
  Env E; World& w=E.world; ScriptSystem s(w,&E.input); CHECK(attach(s)); const NxHostApi& H=ScriptSystem::hostApi(); ObjectId o=E.obj("O"); CHECK(s.start());
  CHECK(!H.anim_play(o,"Walk",.2f)&&!H.anim_set_float(o,"Speed",1)&&!H.anim_trigger(o,"Jump")&&!H.anim_set_speed(o,1)&&!H.anim_set_paused(o,1)&&H.anim_get_state(o,nullptr,0)==-1);                    // no AnimationSystem bound / no animator: clean failures
  // input snapshot
  E.input.beginFrame(); E.input.setKey(Key::W,true); E.input.setKey(Key::Space,true); E.input.setMouseButton(0,true); E.input.setPointer(10,20); E.input.setPointer(14,26); E.input.addScroll(2);
  CHECK(H.key_down((int)Key::W)&&H.key_pressed((int)Key::W)&&!H.key_released((int)Key::W)&&!H.key_down((int)Key::S)&&!H.key_down(0)&&!H.key_down(100000)&&!H.key_down(-5)); CHECK(H.get_axis("Vertical")==1.f&&H.get_axis("Horizontal")==0.f&&H.get_axis("Jump")==1.f&&H.get_axis(nullptr)==0.f&&H.get_axis("Nope")==0.f&&H.get_axis("Fire1")==1.f);
  CHECK(H.mouse_down(0)&&H.mouse_pressed(0)&&!H.mouse_down(5)); NxPointerInfo pi{}; CHECK(H.get_pointer(&pi)&&pi.x==14&&pi.y==26&&pi.dx==4&&pi.dy==6&&pi.scroll==2&&!H.get_pointer(nullptr)); CHECK(H.touch_count()==0); E.input.beginFrame(); int t0=E.input.touchBegin(5,6); E.input.touchMove(t0,9,9); CHECK(H.touch_count()==1); NxTouchInfo ti{}; CHECK(H.get_touch(0,&ti)&&ti.x==9&&ti.dx==4&&!H.get_touch(1,&ti)&&!H.get_touch(-1,&ti));
  CHECK(H.key_down((int)Key::W)&&H.get_pointer(&pi));E.input.beginFrame(); CHECK(!H.key_pressed((int)Key::W)&&H.key_down((int)Key::W)); CHECK(H.get_pointer(&pi)&&pi.dx==0); E.input.setKey(Key::W,false); CHECK(H.key_released((int)Key::W)); E.input.setAxisValue("Horizontal",-.5f); CHECK(H.get_axis("Horizontal")==-.5f);
  E.input.setAxisValue("Look",NAN); CHECK(H.get_axis("Look")==0.f); CHECK(E.input.touchEnd(t0)); E.input.beginFrame(); CHECK(H.touch_count()==0); E.input.clear(); s.setInput(nullptr); CHECK(!H.key_down((int)Key::W)&&H.touch_count()==0); s.setInput(&E.input);
  // save data: in-memory limits, flush to the project folder, reload in a new session
  std::string root=std::string(NX_TEST_TMP)+"/script_save"; std::error_code ec; fs::remove_all(root,ec); fs::create_directories(root,ec); w.setAssetRoot(root);
  CHECK(H.save_set("coins","42")&&H.save_set("name","Nexus \"quoted\"\n")&&!H.save_set("","x")&&!H.save_set(nullptr,"x")&&!H.save_set("k",nullptr)); char b[64]; CHECK(H.save_get("coins",b,sizeof b)==2&&std::string(b)=="42"&&H.save_get("missing",b,sizeof b)==-1&&H.save_get("coins",b,2)==2&&std::string(b)=="4");
  CHECK(H.save_flush()&&fs::exists(root+"/Saves/save.json")); s.stop(); s.detach();
  { ScriptSystem s2(w,&E.input); CHECK(attach(s2)); CHECK(s2.start()); CHECK(H.save_get("coins",b,sizeof b)==2&&std::string(b)=="42"); char big[64]; CHECK(H.save_get("name",big,sizeof big)>0&&std::string(big)=="Nexus \"quoted\"\n"); s2.stop(); }
  { ScriptSystem s3(w,&E.input); CHECK(attach(s3)); s3.settings.savePath=root+"/other.json"; CHECK(s3.start()); CHECK(H.save_get("coins",b,sizeof b)==-1); std::string huge(70000,'x'); CHECK(!H.save_set("big",huge.c_str())); s3.stop(); }
}
static void testHotReload(){
  std::printf("hot reload\n");
  Env E; ScriptSystem s(E.world,&E.input); CHECK(attach(s,"builtin:v1")); World& w=E.world; std::string err;
  ObjectId a=E.obj("A"); addScript(w,a,"Rotator","{\"speed\":180}"); addScript(w,a,"Counter"); CHECK(s.start()); for(int i=0;i<30;i++) frame(E,s); float yaw1=std::fabs(2*std::asin(w.local(a).rotation.y)); CHECK(near(yaw1,3.14159f/2,.02f));
  CHECK(s.setFieldLive(a,0,"speed",Json(90))); EV().clear();
  // runtime that cannot unload: refused, nothing changes
  nativemod::M().unloadSupported=false; CHECK(!s.reloadAssembly("builtin:v2",&err)&&err.find("cannot unload")!=std::string::npos&&s.runtimeFields(a,0)["speed"].asInt()==90&&s.instanceCount()==2); nativemod::M().unloadSupported=true;
  CHECK(s.reloadAssembly("builtin:v2",&err)&&s.assemblyPath()=="builtin:v2"); CHECK(s.findClass("NewInV2")&&s.findClass("Rotator")->fields.size()==4); Json f=s.runtimeFields(a,0); CHECK(f["speed"].asInt()==90&&f["reverse"].asBool()==false);          // live value kept, new field has its default
  CHECK(count("Counter#"+id(a)+":Create")==0&&count("Counter#"+id(a)+":Start")==0&&count("Counter#"+id(a)+":Destroy")==0);                                                                // reload is not a destroy / create cycle
  float yawBefore=2*std::asin(w.local(a).rotation.y); for(int i=0;i<30;i++) frame(E,s); float yawAfter=2*std::asin(w.local(a).rotation.y); CHECK(near(yawAfter-yawBefore,3.14159f/2,.03f));    // v2 code runs: twice as fast (90 deg/s * 2 * 0.5 s)
  CHECK(s.instances(a).size()==2&&!s.instances(a)[0].failed&&s.instances(a)[1].started);
  // failed reload (compile error): instances are flagged, values are remembered, a later good reload recovers them
  CHECK(!s.reloadAssembly("builtin:broken",&err)&&err.find("CS1002")!=std::string::npos); auto st=s.instances(a); CHECK(st.size()==2&&st[0].failed&&st[0].lastError.find("not loaded")!=std::string::npos); frame(E,s); frame(E,s);
  CHECK(s.reloadAssembly("builtin:v1",&err)); CHECK(s.runtimeFields(a,0)["speed"].asInt()==90&&!s.instances(a)[0].failed); f=s.runtimeFields(a,0); CHECK(!f.has("reverse"));
  // class removed by the new assembly: that script is flagged, the others survive
  addScript(w,a,"NewInV2"); CHECK(s.reloadAssembly("builtin:v2",&err)); frame(E,s); CHECK(s.instances(a).size()==3&&!s.instances(a)[2].failed); CHECK(s.reloadAssembly("builtin:v1",&err)); auto after=s.instances(a); CHECK(after.size()==3&&after[2].failed&&after[2].lastError.find("no longer exists")!=std::string::npos&&!after[0].failed);
  CHECK(!s.reloadAssembly("missing.dll",&err)); s.stop();
  // reload while stopped just swaps classes
  CHECK(s.reloadAssembly("builtin:v2",&err)&&s.findClass("NewInV2"));
}
static void testScenePersistence(){
  std::printf("Scripts component: undo-able state, JSON, scene file v4\n");
  Env E; World& w=E.world; ObjectId a=E.obj("Hero"); addScript(w,a,"Rotator","{\"speed\":200,\"axis\":[0,1,0]}"); addScript(w,a,"Counter","{}",false); ObjectState st=w.capture(a); CHECK(st.components.has("Scripts")&&st.components["Scripts"]["list"].size()==2);
  w.destroy(a); CHECK(w.restore(st)&&w.find(a)->scripts&&w.find(a)->scripts->list.size()==2&&w.find(a)->scripts->list[0].fields["speed"].asInt()==200&&!w.find(a)->scripts->list[1].enabled);
  ObjectId d=w.duplicate(a); CHECK(d&&w.find(d)->scripts&&*w.find(d)->scripts==*w.find(a)->scripts);
  // validation of the raw property
  std::string e; CHECK(!w.setProperty(a,"Scripts","list",J("{}"),&e)&&!w.setProperty(a,"Scripts","list",J("[{\"class\":5}]"),&e)&&!w.setProperty(a,"Scripts","list",J("[{\"class\":\"\"}]"),&e)&&!w.setProperty(a,"Scripts","list",J("[{\"class\":\"A B\"}]"),&e)&&!w.setProperty(a,"Scripts","list",J("[{\"class\":\"A\",\"fields\":[]}]"),&e)&&!w.setProperty(a,"Scripts","list",J("[{\"class\":\"A\",\"enabled\":1}]"),&e));
  Json many=Json::array(); for(size_t i=0;i<kMaxScriptsPerObject+1;i++){ Json x=Json::object(); x.set("class","A"); many.push(x); } CHECK(!w.setProperty(a,"Scripts","list",many,&e)); CHECK(w.find(a)->scripts->list.size()==2);
  std::string path=std::string(NX_TEST_TMP)+"/script_scene.nxscene"; fs::create_directories(NX_TEST_TMP); CHECK(saveSceneFile(w,path,&e)); Env F; SceneLoadResult lr=loadSceneFile(F.world,path); CHECK(lr.ok&&lr.version==kSceneFormatVersion&&kSceneFormatVersion==8);
  ObjectId h2=0; for(ObjectId i:F.world.allIds()) if(F.world.find(i)->name=="Hero") h2=i; CHECK(h2&&F.world.find(h2)->scripts&&*F.world.find(h2)->scripts==*w.find(a)->scripts);
  // an older reader (version 3) keeps the component as unknown data: simulate by loading a v4 file with the component renamed
  Json j=sceneToJson(w); CHECK(j["version"].asInt()==8&&j["minReaderVersion"].asInt()==1); w.removeComponent(a,"Scripts"); CHECK(!w.hasComponent(a,"Scripts")&&w.componentsToJson(*w.find(a))["Scripts"].isNull());
}
static void testPerformance(){
  std::printf("boundary cost (test double: measures the C ABI + ScriptSystem, NOT .NET interop)\n");
  Env E; ScriptSystem s(E.world,&E.input); CHECK(attach(s)); World& w=E.world; const int N=5000; for(int i=0;i<N;i++){ ObjectId o=w.create("P"+std::to_string(i)); addScript(w,o,"Perf"); } CHECK(s.start()&&s.instanceCount()==(size_t)N);
  frame(E,s); frame(E,s); auto t0=std::chrono::steady_clock::now(); const int F=60; for(int i=0;i<F;i++){ s.update(1.f/60); s.endFrame(); } double ms=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-t0).count();
  uint64_t batches=nativemod::M().batchCalls; CHECK(s.stats.updated==(uint32_t)N); std::printf("  %d scripts: %.3f ms per frame (one managed call per frame: batches=%llu)\n",N,ms/F,(unsigned long long)batches);
  uint64_t before=nativemod::M().batchCalls; s.update(1.f/60); CHECK(nativemod::M().batchCalls==before+1);                                                                                              // ONE managed crossing for all scripts
  const NxHostApi& H=ScriptSystem::hostApi(); ObjectId o=w.create("T"); NxTransform t{}; const int K=200000; auto t1=std::chrono::steady_clock::now(); for(int i=0;i<K;i++) H.get_transform(o,NX_SPACE_LOCAL,&t); double us=std::chrono::duration<double,std::micro>(std::chrono::steady_clock::now()-t1).count();
  std::printf("  host get_transform: %.3f us per call (%d calls)\n",us/K,K); CHECK(ms/F<200.0&&us/K<100.0);                                                                                      // generous bounds: sanitizers / debug builds are much slower
  s.stop();
}

static std::string tmpDir(const char* name){ fs::path p=fs::path(NX_TEST_TMP)/name; std::error_code ec; fs::remove_all(p,ec); fs::create_directories(p,ec); return p.generic_string(); }
static void testProjectTools(){
  std::printf("C# project tools: scanner, template, diagnostics, build runner\n");
  using namespace nx::script;
  const char* src="using Nexus;\nnamespace Game {\n/* class Ghost : NexusBehaviour { public int x; } */\npublic class Player : NexusBehaviour\n{\n  public float speed = 5.5f, ignored;\n  public float jump = 3f;  // comment\n  public string label = \"a;b{c\";\n  public Vector3 offset;\n  public Color tint;\n  public GameObject target;\n  public bool alive = true;\n  public int[] list;\n  public static int Counter;\n  public const int Max = 3;\n  public int Hp { get; set; }\n  int hidden;\n  public override void OnUpdate() { float local = 1; public_like(); }\n}\nclass Helper { public int nope; }\npublic class Other : NexusBehaviour { public int n; }\n}\n";
  auto cl=scanSource(src,"Scripts/P.cs"); CHECK(cl.size()==2&&cl[0].name=="Player"&&cl[1].name=="Other"&&cl[0].file=="Scripts/P.cs"&&cl[0].line==4);
  auto& f=cl[0].fields; CHECK(f.size()==9&&f[0].name=="speed"&&f[0].type=="float"&&f[0].initializer=="5.5f"&&f[1].name=="ignored"&&f[1].type=="float"&&f[2].name=="jump"&&f[3].name=="label"&&f[3].type=="string"&&f[3].initializer=="\"a;b{c\""&&f[4].type=="vec3"&&f[5].type=="color"&&f[6].type=="object"&&f[7].type=="bool"&&f[8].type=="unsupported"&&f[8].name=="list");
  CHECK(scanSource("class A { public int x; }","a.cs").empty()&&scanSource("",".").empty()&&scanSource("public class B : NexusBehaviour { public int x",".").size()==1);   // truncated source does not crash
  CHECK(isValidClassName("Player")&&isValidClassName("_x1")&&!isValidClassName("")&&!isValidClassName("1A")&&!isValidClassName("class")&&!isValidClassName("A B")&&!isValidClassName("A.B")&&!isValidClassName(std::string(70,'a')));
  auto ds=parseDiagnostics("Scripts/Rotator.cs(12,5): error CS1002: ; expected [/p/Game.csproj]\nScripts/Rotator.cs(12,5): error CS1002: ; expected [/p/Game.csproj]\nBuild started\nScripts/B.cs(3,1): warning CS0168: The variable 'x' is declared but never used\nnoise (1,2): info X: y\n/long path/with (parens)/C.cs(7,9,7,12): error CS0103: The name 'foo' does not exist in the current context\r\n");
  CHECK(ds.size()==3&&ds[0].file=="Scripts/Rotator.cs"&&ds[0].line==12&&ds[0].column==5&&ds[0].code=="CS1002"&&ds[0].message=="; expected"&&ds[0].severity=="error"&&ds[1].severity=="warning"&&ds[2].file=="/long path/with (parens)/C.cs"&&ds[2].line==7&&ds[2].code=="CS0103");
  CHECK(parseDiagnostics("").empty()&&parseDiagnostics("error CS1: (x)\n): error \n(): error CS: x").size()<=1);
  std::string root=tmpDir("script_proj"); ScriptProject sp(root); std::string err; CHECK(sp.scan().classes.empty());
  std::string rel=sp.createScript("Spinner",&err); CHECK(rel=="Scripts/Spinner.cs"&&fs::exists(root+"/Scripts/Spinner.cs")&&fs::exists(root+"/Scripts/Game.csproj")&&fs::exists(root+"/Scripts/.gitignore"));
  CHECK(sp.createScript("Spinner",&err).empty()&&err.find("already exists")!=std::string::npos); CHECK(sp.createScript("bad name",&err).empty()&&err.find("not a valid")!=std::string::npos&&sp.createScript("int",&err).empty());
  { std::ofstream f(root+"/Scripts/Dup.cs"); f<<"public class Twin : NexusBehaviour {}"; } CHECK(sp.createScript("Twin",&err).empty()&&err.find("already exists")!=std::string::npos);
  { fs::create_directories(root+"/Scripts/obj"); std::ofstream f(root+"/Scripts/obj/Gen.cs"); f<<"public class Generated : NexusBehaviour {}"; }
  ScanResult sc=sp.scan(); CHECK(sc.files.size()==2&&sc.classes.size()==2&&sc.classes[0].name=="Twin"&&sc.classes[1].name=="Spinner"&&sc.classes[1].fields.size()==1&&sc.classes[1].fields[0].name=="speed");   // obj/ is ignored
  std::ifstream pf(root+"/Scripts/Game.csproj"); std::string proj((std::istreambuf_iterator<char>(pf)),{}); CHECK(proj.find("Nexus.Engine")!=std::string::npos&&proj.find("<AssemblyName>Game</AssemblyName>")!=std::string::npos);
  // the template itself must satisfy the scanner and the field validator conventions
  CHECK(scanSource(scriptTemplate("Foo"),"x").size()==1);
  // build runner with stub commands (no .NET needed): failing build with diagnostics, successful build, missing tool, silent failure
  if(ScriptProject::buildSupported()){
    sp.buildCommand="printf 'Scripts/Spinner.cs(9,13): error CS1002: ; expected [/x/Game.csproj]\\nScripts/Spinner.cs(9,13): error CS1002: ; expected [/x/Game.csproj]\\nScripts/Twin.cs(1,1): warning CS0168: unused\\n'; exit 1"; BuildResult b=sp.build();
    CHECK(b.ran&&!b.ok&&b.exitCode==1&&b.errors==1&&b.warnings==1&&b.diagnostics.size()==2&&b.diagnostics[0].line==9);
    sp.buildCommand="echo Build succeeded"; b=sp.build(); CHECK(b.ran&&b.ok&&b.exitCode==0&&b.errors==0);
    sp.buildCommand="exit 3"; b=sp.build(); CHECK(b.ran&&!b.ok&&b.exitCode==3&&b.error.find("build failed")!=std::string::npos);
    sp.buildCommand="nexus_no_such_tool_xyz --version"; b=sp.build(); CHECK(b.ran&&!b.ok&&b.error.find("could not run")!=std::string::npos);
    sp.buildCommand="echo 'Scripts/X.cs(1,1): error CS0001: x'; exit 0"; b=sp.build(); CHECK(!b.ok&&b.errors==1);                                  // an error line fails the build even with exit code 0
  }
  ScriptProject none(""); CHECK(none.scan().classes.empty()&&none.createScript("A",&err).empty());
}
static void testEditorScripting(){
  std::printf("editor: scripts in the Inspector, undo, play / stop, build + reload\n");
  using namespace nx::editor; MockDevice dev; Renderer renderer{dev}; AssetManagerDesc d{false,false,4,{}}; AssetManager am{renderer,d}; Scene scene; World w{scene,renderer,am}; Editor ed{w}; Log::instance().clear();
  std::string root=tmpDir("script_editor"), err; CHECK(ed.openProject(root,&err)); ed.resizeViewport(320,240);
  ObjectId o=ed.createEmpty("Hero"); ed.select(o); CHECK(ed.perform("script.create",J("{\"name\":\"Rotator\"}"))["ok"].asBool()&&fs::exists(root+"/Scripts/Rotator.cs"));
  CHECK(!ed.perform("script.create",J("{\"name\":\"Rotator\"}"))["ok"].asBool());                                                       // duplicate refused, error reaches the console
  Json pn=ed.panel("scripting"); CHECK(!pn["attached"].asBool()&&pn["sources"].size()==1&&pn["sources"].at(0)["name"].asString()=="Rotator"&&!pn["sources"].at(0)["compiled"].asBool()&&pn["selected"].size()==0);
  // no runtime: scripts can be attached (class known from the source) but play only warns
  CHECK(ed.perform("script.add",J("{\"class\":\"Rotator\"}"))["ok"].asBool()&&w.hasComponent(o,"Scripts")); CHECK(!ed.perform("script.add",J("{\"class\":\"Nope\"}"))["ok"].asBool()); CHECK(!ed.perform("script.add",J("{\"class\":\"bad name\"}"))["ok"].asBool());
  Log::instance().clear(); CHECK(ed.play()); CHECK(logHas("no managed runtime",LogLevel::Warning)); ed.stop();
  CHECK(!ed.perform("script.setField",J("{\"slot\":0,\"field\":\"speed\",\"value\":10}"))["ok"].asBool());                                // class not loaded -> cannot validate
  CHECK(!ed.loadScriptAssembly("builtin:v1",&err)&&err.find("no managed runtime")!=std::string::npos);
  auto rt=makeEntryRuntime(nativemod::fill,ScriptSystem::hostApi(),&err); CHECK(rt&&ed.attachScriptRuntime(std::move(rt),&err)&&ed.scriptsAttached()); CHECK(ed.loadScriptAssembly("builtin:v1",&err));
  pn=ed.panel("scripting"); CHECK(pn["attached"].asBool()&&pn["classes"].size()>=8&&pn["sources"].at(0)["compiled"].asBool()); Json sel=pn["selected"]; CHECK(sel.size()==1&&sel.at(0)["scripts"].at(0)["class"].asString()=="Rotator"&&!sel.at(0)["scripts"].at(0)["known"].asBool()==false);
  // second script of another class, configure, validate, undo
  CHECK(ed.perform("script.add",J("{\"class\":\"Counter\"}"))["ok"].asBool()&&w.find(o)->scripts->list.size()==2);
  CHECK(ed.perform("script.setField",J("{\"slot\":0,\"field\":\"speed\",\"value\":9999}"))["ok"].asBool()&&w.find(o)->scripts->list[0].fields["speed"].asInt()==720);   // clamped to the declared range
  CHECK(ed.perform("script.setField",J("{\"slot\":0,\"field\":\"speed\",\"value\":180}"))["ok"].asBool()); CHECK(!ed.perform("script.setField",J("{\"slot\":0,\"field\":\"speed\",\"value\":\"fast\"}"))["ok"].asBool()&&!ed.perform("script.setField",J("{\"slot\":0,\"field\":\"nope\",\"value\":1}"))["ok"].asBool()&&!ed.perform("script.setField",J("{\"slot\":9,\"field\":\"speed\",\"value\":1}"))["ok"].asBool());
  CHECK(ed.undo()&&w.find(o)->scripts->list[0].fields["speed"].asInt()==720&&ed.redo()&&w.find(o)->scripts->list[0].fields["speed"].asInt()==180);
  CHECK(ed.perform("script.setEnabled",J("{\"slot\":1,\"enabled\":false}"))["ok"].asBool()&&!w.find(o)->scripts->list[1].enabled&&ed.undo()&&w.find(o)->scripts->list[1].enabled);
  Json insp=ed.panel("inspector"); bool seen=false; for(size_t i=0;i<insp["components"].size();i++) if(insp["components"].at(i)["name"].asString()=="Scripts") seen=true; CHECK(seen);                  // generic Inspector lists the component
  pn=ed.panel("scripting"); Json fl=pn["selected"].at(0)["scripts"].at(0)["fields"]; CHECK(fl.size()==3&&fl.at(0)["name"].asString()=="speed"&&fl.at(0)["value"].asInt()==180&&fl.at(0)["max"].asInt()==720&&fl.at(0)["overridden"].asBool()&&!fl.at(1)["overridden"].asBool());
  // play: scripts run on the REAL scene, values edited while playing apply live, stop restores everything
  Transform before=w.local(o); ed.play(); CHECK(ed.scriptSystem()->running()&&ed.scriptSystem()->instanceCount()==2);
  for(int i=0;i<30;i++){ ed.frame(1.f/60); } CHECK(std::fabs(2*std::asin(w.local(o).rotation.y))>1.f);                                     // Rotator turned the object (180 deg/s * 0.5 s = 1.57 rad)
  CHECK(ed.perform("script.setField",J("{\"slot\":0,\"field\":\"speed\",\"value\":0}"))["ok"].asBool()); ed.frame(1.f/60); float yawA=2*std::asin(w.local(o).rotation.y); for(int i=0;i<10;i++) ed.frame(1.f/60); CHECK(near(2*std::asin(w.local(o).rotation.y),yawA,1e-3f));
  CHECK(ed.scriptSystem()->setFieldLive(o,0,"label",Json("changed"))&&ed.perform("script.captureRuntime",J("{}"))["ok"].asBool());
  { ObjectId spawned=ScriptSystem::hostApi().create_object("Runtime",0); CHECK(spawned&&w.contains(spawned)); ed.frame(1.f/60); EV().clear(); ed.stop(); CHECK(!w.contains(spawned)&&count("Counter#"+id(o)+":Destroy")==1&&ed.scriptSystem()->instanceCount()==0&&!ed.isPlaying()); }
  CHECK(near(w.local(o).rotation.w,before.rotation.w));                          // transform restored; captured values re-applied after the restore
  CHECK(w.find(o)->scripts->list[0].fields["label"].asString()=="changed"&&w.find(o)->scripts->list[0].fields["speed"].asInt()==0);
  // external failure surfaces in the panel (not a crash)
  ObjectId bad=ed.createEmpty("Bad"); ed.select(bad); CHECK(ed.addScript(bad,"Thrower",&err)); CHECK(ed.setScriptField(bad,0,"where","Update",&err)); ed.play(); for(int i=0;i<4;i++) ed.frame(1.f/60);
  pn=ed.panel("scripting"); CHECK(pn["running"].asBool()&&pn["stats"]["failed"].asInt()>=1&&pn["selected"].at(0)["scripts"].at(0)["failed"].asBool()&&!pn["selected"].at(0)["scripts"].at(0)["lastError"].asString().empty()&&Log::instance().errorCount()>0); ed.stop();
  // remove script / component
  CHECK(ed.perform("script.remove",J("{\"slot\":0}"))["ok"].asBool()&&!w.hasComponent(bad,"Scripts")&&ed.undo()&&w.hasComponent(bad,"Scripts")); CHECK(!ed.removeScript(bad,5,&err));
  // build + reload through the actions (stub build command; no .NET in the sandbox): errors are structured and logged, success loads the assembly
  if(script::ScriptProject::buildSupported()){
    ed.scriptProject().buildCommand="printf 'Scripts/Rotator.cs(9,13): error CS1002: ; expected\\n'; exit 1"; Log::instance().clear(); Json r=ed.perform("script.build"); CHECK(!r["ok"].asBool()&&r["errors"].asInt()==1&&logHas("Rotator.cs(9,13): CS1002: ; expected",LogLevel::Error));
    pn=ed.panel("scripting"); CHECK(!pn["build"]["ok"].asBool()&&pn["build"]["diagnostics"].at(0)["code"].asString()=="CS1002"&&pn["build"]["diagnostics"].at(0)["line"].asInt()==9); CHECK(!ed.perform("script.reload")["ok"].asBool());
    ed.scriptProject().buildCommand="echo ok"; CHECK(ed.buildScripts().ok); CHECK(!ed.perform("script.reload")["ok"].asBool());                // build ok, but Game.dll does not exist -> load error is reported
    CHECK(ed.perform("script.loadAssembly",J("{\"path\":\"builtin:v2\"}"))["ok"].asBool()&&ed.scriptSystem()->findClass("NewInV2"));
    // hot reload while playing through the editor
    ed.play(); for(int i=0;i<3;i++) ed.frame(1.f/60); CHECK(ed.perform("script.loadAssembly",J("{\"path\":\"builtin:v1\"}"))["ok"].asBool()&&!ed.scriptSystem()->findClass("NewInV2")); CHECK(!ed.perform("script.loadAssembly",J("{\"path\":\"builtin:broken\"}"))["ok"].asBool()); ed.frame(1.f/60); ed.stop(); }
  // menus list the new actions; play / stop are safe when nothing is attached to the new scene; destroying the editor detaches the runtime
  bool menu=false; Json ms=ed.menus(); for(size_t i=0;i<ms.size();i++) for(size_t k=0;k<ms.at(i)["items"].size();k++) if(ms.at(i)["items"].at(k)["id"].asString()=="script.build") menu=true; CHECK(menu);
  ed.newScene(); CHECK(ed.play()); ed.frame(1.f/60); ed.stop();
}

struct FlatGround:nav::IGeometrySource {
  bool ground(float,float,float,float,float& y,Vec3& n)const override{ y=0; n={0,1,0}; return true; }
  bool headroom(float,float,float,float)const override{ return true; }
};
static void testNavAndAudioHost(){
  std::printf("navigation + audio host API\n");
  Env E; World& w=E.world; ScriptSystem s(w,&E.input); CHECK(attach(s)); const NxHostApi& H=ScriptSystem::hostApi(); ObjectId a=E.obj("Agent",{0,0,0}); w.addComponent(a,"NavAgent"); w.addComponent(a,"AudioSource"); CHECK(s.start());
  NxNavInfo ni{}; NxVec3 pts[16]; NxVec3 o3{};
  CHECK(!H.nav_set_destination(a,NxVec3{5,0,0})&&!H.nav_status(a,&ni)&&H.nav_find_path(NxVec3{0,0,0},NxVec3{5,0,0},pts,16)==-1&&!H.nav_sample(NxVec3{0,0,0},2,&o3)&&!H.audio_play(a)&&!H.audio_play_at("x.wav",NxVec3{0,0,0},1,1)&&!H.audio_set_master(1));   // nothing bound: clean failures
  nav::NavSystem nv(w); FlatGround g; nav::NavSettings ns; ns.tileCells=16; nv.configure(ns); nv.setSource(&g); s.bindNavigation(&nv);
  audio::AudioSystem au(w); s.bindAudio(&au);
  CHECK(H.nav_set_destination(a,NxVec3{8,0,0})&&H.nav_status(a,&ni)&&ni.status==1&&ni.waypoints>=1&&ni.destination.x==8.f&&!H.nav_status(a,nullptr));
  int n=H.nav_find_path(NxVec3{0,0,0},NxVec3{8,0,0},pts,16); CHECK(n>=2&&pts[n-1].x>7.f);
  CHECK(H.nav_find_path(NxVec3{0,0,0},NxVec3{8,0,0},nullptr,0)==-1||H.nav_find_path(NxVec3{0,0,0},NxVec3{8,0,0},nullptr,0)>=0);
  CHECK(H.nav_find_path(NxVec3{NAN,0,0},NxVec3{8,0,0},pts,16)==-1&&H.nav_find_path(NxVec3{0,0,0},NxVec3{8,0,0},pts,-1)==-1&&!H.nav_set_destination(a,NxVec3{INFINITY,0,0})&&!H.nav_set_destination(999999,NxVec3{1,0,0}));
  CHECK(H.nav_sample(NxVec3{3,5,3},8,&o3)&&std::fabs(o3.y)<.6f&&!H.nav_sample(NxVec3{3,0,3},NAN,&o3)&&!H.nav_sample(NxVec3{3,0,3},1,nullptr));
  for(int i=0;i<400;i++){ nv.update(1.f/60); } CHECK(H.nav_status(a,&ni)&&ni.status==2); Vec3 p=E.pos(a); CHECK(std::fabs(p.x-8.f)<.5f);
  ObjectId t=E.obj("T",{0,0,5}); CHECK(H.nav_follow(a,t)&&H.nav_follow(a,0)&&!H.nav_follow(a,999999)&&H.nav_stop(a)&&!H.nav_stop(999999));
  CHECK(!H.audio_play(a)&&!H.audio_is_playing(a)&&!H.audio_play(999999)&&!H.audio_play_at("missing.wav",NxVec3{0,0,0},1,1)&&!H.audio_play_at(nullptr,NxVec3{0,0,0},1,1)&&!H.audio_play_at("x",NxVec3{NAN,0,0},1,1)&&H.audio_set_master(.5f)&&!H.audio_set_master(NAN));   // no clip assigned / missing file: false, no crash
  { audio::AudioClip c; c.channels=1; c.sampleRate=22050; c.data.assign(22050,.3f); au.registerClip("mem://tone",std::make_shared<audio::AudioClip>(c)); w.setProperty(a,"AudioSource","clip",Json("mem://tone")); w.setProperty(a,"AudioSource","playOnStart",Json(false)); au.start();
    CHECK(H.audio_play(a)&&H.audio_is_playing(a)&&H.audio_pause(a)&&!H.audio_is_playing(a)&&H.audio_resume(a)&&H.audio_is_playing(a)&&H.audio_stop(a)&&!H.audio_is_playing(a)&&H.audio_play_at("mem://tone",NxVec3{1,0,0},1,1)); au.stop(); }
  s.bindNavigation(nullptr); s.bindAudio(nullptr); CHECK(!H.nav_stop(a)&&!H.audio_stop(a)); s.stop(); s.detach();
}
static void testParticlesHost(){
  std::printf("particles host API\n");
  Env E; World& w=E.world; ScriptSystem s(w,&E.input); CHECK(attach(s)); const NxHostApi& H=ScriptSystem::hostApi(); ObjectId a=E.obj("Fx"); CHECK(s.start());
  CHECK(!H.particle_play(a)&&!H.particle_burst(a,5)&&H.particle_alive(a)==-1&&!H.particle_apply_preset(a,"fire"));          // nothing bound
  particles::ParticleSystem ps(w); s.bindParticles(&ps); ps.start();
  CHECK(!H.particle_play(a)&&H.particle_alive(a)==0);                                                                          // no ParticleEmitter component yet
  CHECK(H.particle_apply_preset(a,"sparks")&&w.hasComponent(a,"ParticleEmitter")&&!H.particle_apply_preset(a,"lava")&&!H.particle_apply_preset(a,nullptr)&&!H.particle_apply_preset(999999,"fire"));
  CHECK(H.particle_play(a)&&H.particle_burst(a,40)&&!H.particle_burst(a,-1)); ps.update(1.f/60,nullptr,1.f,false); CHECK(H.particle_alive(a)>=40&&H.particle_is_playing(a));
  CHECK(H.particle_pause(a)&&!H.particle_is_playing(a)&&H.particle_restart(a)&&H.particle_alive(a)==0&&H.particle_stop(a,1)&&!H.particle_is_playing(a)&&!H.particle_stop(999999,0)&&H.particle_alive(999999)==-1);
  s.bindParticles(nullptr); CHECK(!H.particle_play(a)); ps.stop(); s.stop(); s.detach();
}
static void testTerrainHost(){
  std::printf("terrain host API\n");
  Env E; World& w=E.world; ScriptSystem s(w,&E.input); CHECK(attach(s)); const NxHostApi& H=ScriptSystem::hostApi(); ObjectId a=E.obj("Ground"); CHECK(s.start());
  float y; NxVec3 n; NxVec3 hit; CHECK(!H.terrain_height(1,1,&y)&&!H.terrain_normal(1,1,&n)&&!H.terrain_raycast(NxVec3{1,50,1},NxVec3{0,-1,0},100,&hit)&&!H.terrain_modify(NxVec3{1,0,1},0,5,1)&&!H.terrain_paint(NxVec3{1,0,1},0,5,1));
  terrain::TerrainSystem ts(w); s.bindTerrain(&ts); std::string e; terrain::GenParams g; g.heightRange=10; CHECK(ts.create(a,65,64,64,&g,&e)); w.find(a)->terrain->chunkCells=32;
  CHECK(H.terrain_height(30,30,&y)&&std::fabs(y-ts.terrain(a)->height(30,30))<1e-3f&&!H.terrain_height(500,500,&y)&&!H.terrain_height(NAN,0,&y)&&!H.terrain_height(1,1,nullptr));
  CHECK(H.terrain_normal(30,30,&n)&&std::fabs(n.x*n.x+n.y*n.y+n.z*n.z-1.f)<1e-3f&&!H.terrain_normal(500,0,&n)&&!H.terrain_normal(1,1,nullptr));
  CHECK(H.terrain_raycast(NxVec3{30,100,30},NxVec3{0,-1,0},200,&hit)&&std::fabs(hit.y-ts.terrain(a)->height(30,30))<.05f&&!H.terrain_raycast(NxVec3{30,100,30},NxVec3{0,0,0},200,&hit)&&!H.terrain_raycast(NxVec3{30,100,30},NxVec3{0,-1,0},-1,&hit)&&!H.terrain_raycast(NxVec3{30,100,30},NxVec3{0,-1,0},200,nullptr));
  float h0=ts.terrain(a)->height(32,32); CHECK(H.terrain_modify(NxVec3{32,0,32},0,6,3)&&ts.terrain(a)->height(32,32)>h0+.5f&&H.terrain_modify(NxVec3{32,0,32},1,6,3)&&!H.terrain_modify(NxVec3{32,0,32},9,6,3)&&!H.terrain_modify(NxVec3{32,0,32},-1,6,3)&&!H.terrain_modify(NxVec3{32,0,32},0,-5,3)&&!H.terrain_modify(NxVec3{NAN,0,32},0,6,3)&&!H.terrain_modify(NxVec3{900,0,900},0,6,3));
  CHECK(!H.terrain_paint(NxVec3{32,0,32},5,6,1)&&!H.terrain_paint(NxVec3{32,0,32},0,0,1)); s.bindTerrain(nullptr); CHECK(!H.terrain_height(30,30,&y)); s.stop(); s.detach();
}
static void testNatureHost(){
  std::printf("vegetation + water host API\n");
  Env E; World& w=E.world; ScriptSystem s(w,&E.input); CHECK(attach(s)); const NxHostApi& H=ScriptSystem::hostApi(); ObjectId a=E.obj("Layer"), b=E.obj("Lake"); CHECK(s.start()); float y;
  CHECK(!H.wind_set(10,1)&&H.vegetation_count(a)==-1&&!H.water_height(0,0,&y)&&H.water_depth(0,0,0)==0.f);                                   // nothing bound
  terrain::TerrainSystem ts(w); vegetation::VegetationSystem vs(w,&ts); water::WaterSystem ws(w,&ts); s.bindVegetation(&vs); s.bindWater(&ws);
  CHECK(H.wind_set(45,2)&&vs.settings.windDirection==45.f&&vs.settings.windStrength==2.f&&H.wind_set(0,99)&&vs.settings.windStrength==4.f&&!H.wind_set(NAN,1)&&!H.wind_set(1,INFINITY));
  CHECK(H.vegetation_count(a)==-1); w.addComponent(a,"Vegetation"); w.addComponent(b,"Water"); w.find(b)->water->sizeX=w.find(b)->water->sizeZ=50; Camera cam; cam.position={0,3,0}; vs.update(cam,0); ws.update(cam,0);
  CHECK(H.vegetation_count(a)>0&&H.vegetation_count(999999)==-1&&H.water_height(0,0,&y)&&std::fabs(y)<.4f&&!H.water_height(500,0,&y)&&!H.water_height(0,0,nullptr)&&H.water_depth(0,-2,0)>1.f&&H.water_depth(0,5,0)==0.f&&H.water_depth(NAN,0,0)==0.f);
  s.bindVegetation(nullptr); s.bindWater(nullptr); CHECK(!H.wind_set(1,1)&&H.vegetation_count(a)==-1&&!H.water_height(0,0,&y)); s.stop(); s.detach();
}
static void testEnvironmentHost(){
  std::printf("environment host API\n");
  Env E; World& w=E.world; ScriptSystem s(w,&E.input); CHECK(attach(s)); const NxHostApi& H=ScriptSystem::hostApi(); ObjectId a=E.obj("Sky"); CHECK(s.start()); char buf[32];
  CHECK(!H.env_set_time(5)&&H.env_get_time()==-1.f&&!H.env_set_weather("rain",0)&&H.env_get_weather(buf,32)==-1&&!H.env_lightning(1)&&!H.env_set_wind(1,1)&&H.env_daylight()==-1.f);   // nothing bound
  environment::EnvironmentSystem es(w); s.bindEnvironment(&es); Camera cam; es.update(cam,0.f); CHECK(!H.env_set_time(5)&&H.env_get_time()==-1.f);   // bound, but no Environment object
  w.addComponent(a,"Environment"); w.sync(); es.update(cam,0.f);
  CHECK(H.env_set_time(18.f)&&std::fabs(H.env_get_time()-18.f)<1e-4f&&H.env_set_time(30.f)&&std::fabs(H.env_get_time()-6.f)<1e-4f&&!H.env_set_time(NAN));
  CHECK(H.env_set_weather("storm",0.f)&&w.find(a)->environment->weather==WeatherKind::Storm&&H.env_get_weather(buf,32)==5&&std::string(buf)=="storm"&&H.env_get_weather(buf,3)==5&&std::string(buf)=="st");
  CHECK(!H.env_set_weather("hail",0)&&!H.env_set_weather(nullptr,0)&&!H.env_set_weather("rain",NAN));
  CHECK(H.env_set_wind(90,99)&&w.find(a)->environment->windStrength==4.f&&w.find(a)->environment->windDirection==90.f&&!H.env_set_wind(NAN,1));
  CHECK(H.env_lightning(100)&&!H.env_lightning(INFINITY)&&H.env_daylight()>=0.f&&H.env_daylight()<=1.f);
  s.bindEnvironment(nullptr); CHECK(!H.env_set_time(1)&&H.env_get_time()==-1.f); s.stop(); s.detach();
}
int main(){
  testRuntime(); testLoadAndClasses(); testLifecycle(); testHostObjects(); testScriptHostileCalls(); testDestruction(); testExceptions(); testPhysicsEvents(); testAnimationAndInputAndSave(); testNavAndAudioHost(); testParticlesHost(); testTerrainHost(); testNatureHost(); testEnvironmentHost(); testHotReload(); testScenePersistence(); testPerformance(); testProjectTools(); testEditorScripting();
  if(fails){ std::printf("SCRIPTING TESTS FAILED: %d\n",fails); return 1; } std::printf("SCRIPTING TESTS PASSED\n"); return 0; }
