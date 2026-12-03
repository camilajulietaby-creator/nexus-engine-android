// Stage 6 tests, World <-> physics integration: Rigidbody / Collider components (schema, validation, scene files v1/v2), ScenePhysics (bodies built from
// components, fixed step + interpolation, write-back, run-time edits, scale, hierarchy, mesh colliders from primitives and model files, kinematic/static
// edits, layers, events with object identities, destruction), gameplay helpers (pickups, doors, platforms, projectiles, character) and the C API.
#include "MockDevice.h"
#include "../engine/core/Json.h"
#include "../engine/core/JobSystem.h"
#include "../engine/core/Log.h"
#include "../engine/physics/Gameplay.h"
#include "../engine/physics/PhysicsCAPI.h"
#include "../engine/world/SceneFile.h"
#include <filesystem>
#include <fstream>
using namespace nx; using namespace nx::phys;
namespace fs=std::filesystem;
int fails=0;
#ifndef NX_TEST_TMP
#define NX_TEST_TMP "."
#endif
static bool near(float a,float b,float e=1e-3f){ return std::fabs(a-b)<=e; }
static bool nearV(Vec3 a,Vec3 b,float e=1e-3f){ return near(a.x,b.x,e)&&near(a.y,b.y,e)&&near(a.z,b.z,e); }
static std::string tmpDir(const char* name){ fs::path p=fs::path(NX_TEST_TMP)/name; std::error_code ec; fs::remove_all(p,ec); fs::create_directories(p,ec); return p.generic_string(); }
static Json J(const char* t){ Json j; std::string e; if(!Json::parse(t,j,&e)){ std::printf("bad json %s\n",t); fails++; } return j; }
static void writeFile(const std::string& p,const std::string& s){ fs::create_directories(fs::path(p).parent_path()); std::ofstream f(p,std::ios::binary); f<<s; }
struct Env {
  MockDevice dev; Renderer renderer{dev}; AssetManagerDesc d{false,false,4,{}}; AssetManager am{renderer,d}; Scene scene; World world{scene,renderer,am};
  Env(){ renderer.resize(320,240); Log::instance().clear(); }
  Vec3 pos(ObjectId id){ world.refreshTransforms(); return world.worldTransform(id).position; }
  // object with MeshRenderer + Collider (+ optional Rigidbody)
  ObjectId obj(const char* name,Vec3 p,const char* shape,bool rb,PrimitiveKind k=PrimitiveKind::Cube){
    ObjectId id=world.create(name); world.addComponent(id,"MeshRenderer"); world.setProperty(id,"MeshRenderer","primitive",Json(toString(k)));
    world.addComponent(id,"Collider"); world.setProperty(id,"Collider","shape",Json(shape)); if(rb) world.addComponent(id,"Rigidbody");
    world.setWorldTransform(id,Transform{p,Quat{},{1,1,1}}); return id; }
  ObjectId floor(float y=0){ ObjectId f=obj("Floor",{0,y-.5f,0},"box",false); world.setWorldTransform(f,Transform{{0,y-.5f,0},Quat{},{1,1,1}});
    world.setProperty(f,"Collider","size",J("[50,1,50]")); return f; }
};

static void testComponents(){
  std::printf("components + scene file\n");
  Env E; World& w=E.world; ObjectId a=w.create("A");
  CHECK(w.schema("Rigidbody")&&w.schema("Collider")); CHECK(w.addComponent(a,"Rigidbody")&&w.addComponent(a,"Collider")&&w.hasComponent(a,"Rigidbody"));
  CHECK(w.setProperty(a,"Rigidbody","mass",Json(5.f))&&w.getProperty(a,"Rigidbody","mass").asFloat()==5.f);
  CHECK(w.setProperty(a,"Rigidbody","mass",Json(-3.f))&&w.getProperty(a,"Rigidbody","mass").asFloat()>0.f);                   // clamped, never <= 0
  CHECK(!w.setProperty(a,"Rigidbody","mass",Json("heavy"))&&!w.setProperty(a,"Rigidbody","useGravity",Json(1.f)));
  CHECK(w.setProperty(a,"Rigidbody","freezePositionY",Json(true))&&w.find(a)->rigidbody->freezePosition==kFreezeY&&w.getProperty(a,"Rigidbody","freezePositionY").asBool());
  CHECK(w.setProperty(a,"Collider","shape",Json("capsule"))&&!w.setProperty(a,"Collider","shape",Json("torus"))&&w.find(a)->collider->shape==ColliderShape::Capsule);
  CHECK(w.setProperty(a,"Collider","layer",Json(40))&&w.find(a)->collider->layer==31);                                       // clamped to 0..31
  CHECK(!w.setProperty(a,"Collider","layer",Json(1.5f)));
  CHECK(w.setProperty(a,"Collider","size",J("[2,3,4]"))&&nearV(w.find(a)->collider->size,{2,3,4}));
  CHECK(!w.setProperty(a,"Collider","size",J("[2,3]")));
  CHECK(w.setProperty(a,"Collider","rotation",J("[0,45,0]")));
  // capture / restore (the undo + play snapshot path) keeps every property
  ObjectState st=w.capture(a); Json cj=st.components; CHECK(cj["Rigidbody"]["freezePositionY"].asBool()&&cj["Collider"]["shape"].asString()=="capsule");
  w.destroy(a); CHECK(w.restore(st)&&w.find(a)->collider->layer==31&&w.find(a)->rigidbody->freezePosition==kFreezeY);
  // visible-property rules: capsule shows radius/height, hides size
  { const ComponentSchema* c=World::schema("Collider"); bool size=true,radius=false; for(auto& p:c->props){ if(p.key=="size") size=!p.visible||p.visible(*w.find(a)); if(p.key=="radius") radius=!p.visible||p.visible(*w.find(a)); } CHECK(!size&&radius); }
  // scene file: settings.physics + components round trip, file version 2, version-1 files load
  w.settings.physics.gravity={0,-3.7f,0}; w.settings.physics.fixedDt=1.f/120.f; w.settings.physics.layerNames[3]="Enemy"; w.settings.physics.setCollides(3,4,false);
  std::string dir=tmpDir("sp_scene"); std::string f=dir+"/a.nxscene"; std::string err; CHECK(saveSceneFile(w,f,&err));
  { Json j; std::string e; std::ifstream in(f); std::string txt((std::istreambuf_iterator<char>(in)),{}); CHECK(Json::parse(txt,j,&e)&&j["version"].asInt()==kSceneFormatVersion&&j["minReaderVersion"].asInt()==1&&j["settings"]["physics"]["layerNames"].size()==32); }
  Env E2; SceneLoadResult r=loadSceneFile(E2.world,f); CHECK(r.ok&&r.version==kSceneFormatVersion);
  { const ScenePhysicsSettings& p=E2.world.settings.physics; CHECK(nearV(p.gravity,{0,-3.7f,0})&&near(p.fixedDt,1.f/120.f,1e-6f)&&p.layerNames[3]=="Enemy"&&!p.collides(3,4)&&!p.collides(4,3)&&p.collides(3,3)); }
  CHECK(E2.world.find(a)&&E2.world.find(a)->collider->shape==ColliderShape::Capsule&&near(E2.world.find(a)->collider->rotation.y,45.f));
  { Json j=sceneToJson(E2.world); Json v1=j; v1.set("version",1); Json s=v1["settings"]; Json ns=Json::object(); ns.set("sky",s["sky"]); ns.set("fog",s["fog"]); v1.set("settings",ns);   // a version-1 file has no physics block
    Env E3; SceneLoadResult r1=sceneFromJson(E3.world,v1); CHECK(r1.ok&&r1.version==1&&near(E3.world.settings.physics.gravity.y,-9.81f)&&E3.world.settings.physics.layerNames[0]=="Default"&&E3.world.settings.physics.collides(3,4)); }
  { Json j=sceneToJson(E2.world); Json s=j["settings"]; Json ph=Json::object(); ph.set("gravity",J("[0,1e30,0]")); ph.set("fixedTimestep",-1.f); ph.set("maxStepsPerFrame",1000); ph.set("layerMatrix",J("[1,2,3]")); ph.set("layerNames",J("[5,\"ok\"]"));
    s.set("physics",ph); j.set("settings",s); Env E4; SceneLoadResult rb=sceneFromJson(E4.world,j); const ScenePhysicsSettings& p=E4.world.settings.physics;   // invalid values keep the defaults
    CHECK(rb.ok&&near(p.gravity.y,-9.81f)&&near(p.fixedDt,1.f/60.f,1e-6f)&&p.maxStepsPerFrame==8&&p.matrix[5]==0xFFFFFFFFu&&p.layerNames[1]=="ok"&&p.layerNames[0]=="Default"); }
  // unknown components still preserved next to the new ones
  { Json j=sceneToJson(E2.world); CHECK(j["objects"].at(0)["components"]["Rigidbody"].isObject()); }
}

static void testBasics(){
  std::printf("scene physics: falling, resting, scale, interpolation, write-back\n");
  Env E; World& w=E.world; ObjectId fl=E.floor(0); ObjectId c=E.obj("Crate",{0,3,0},"box",true);
  ScenePhysics sp(w); CHECK(sp.start()&&sp.running()&&sp.bodyCount()==2&&sp.bodyOf(c).valid()&&sp.objectOf(sp.bodyOf(c))==c);
  CHECK(sp.physics().type(sp.bodyOf(fl))==BodyType::Static&&sp.physics().type(sp.bodyOf(c))==BodyType::Dynamic);
  float y0=E.pos(c).y; sp.update(1.f/60.f); sp.update(1.f/60.f); CHECK(E.pos(c).y<y0);
  for(int i=0;i<240;i++) sp.update(1.f/60.f);
  CHECK(near(E.pos(c).y,.5f,.02f)&&sp.isSleeping(c));                                                                          // rests on the floor (unit cube centre at .5), asleep
  // scale is applied to the collider: a 2x scaled cube rests at y = 1
  ObjectId big=E.obj("Big",{5,3,0},"box",true); w.setWorldTransform(big,Transform{{5,3,0},Quat{},{2,2,2}}); sp.syncNow(); CHECK(sp.bodyOf(big).valid());
  for(int i=0;i<240;i++) sp.update(1.f/60.f); CHECK(near(E.pos(big).y,1.f,.03f)); CHECK(nearV(w.worldTransform(big).scale,{2,2,2}));     // scale untouched by the write-back
  // gravity comes from the scene settings
  w.settings.physics.gravity={0,0,0}; w.touch(); ObjectId f=E.obj("Floaty",{0,10,5},"sphere",true,PrimitiveKind::Sphere); for(int i=0;i<30;i++) sp.update(1.f/60.f); CHECK(near(E.pos(f).y,10.f,1e-3f));
  w.settings.physics.gravity={0,-9.81f,0}; w.touch(); sp.update(1.f/60.f);
  // Rigidbody.useGravity=false stops the fall
  ObjectId ng=E.obj("NoGrav",{0,10,-5},"box",true); w.setProperty(ng,"Rigidbody","useGravity",Json(false)); sp.syncNow(); for(int i=0;i<60;i++) sp.update(1.f/60.f); CHECK(near(E.pos(ng).y,10.f,1e-3f));
  // interpolation: with a fractional leftover the object is drawn between two fixed-step poses (never ahead of the last step)
  ObjectId fall=E.obj("Fall",{20,50,0},"sphere",true,PrimitiveKind::Sphere); sp.syncNow(); sp.update(1.f/60.f); float ya=E.pos(fall).y; sp.update(1.f/120.f); float yb=E.pos(fall).y; sp.update(1.f/120.f); float yc=E.pos(fall).y;
  CHECK(yb<=ya+1e-5f&&yc<yb+1e-5f&&yb>yc-1e-5f);                                                                            // monotonic motion with sub-step updates
  { ScenePhysics s2(w); (void)s2; }
  // fixed step is independent of the frame rate: 1 s at 30 fps and 1 s at 144 fps land at (almost) the same place
  auto run=[&](float fps){ Env F; ObjectId c2=F.obj("C",{0,100,0},"sphere",true,PrimitiveKind::Sphere); ScenePhysics s(F.world); s.start(); int n=(int)(fps); for(int i=0;i<n;i++) s.update(1.f/fps); return F.pos(c2).y; };
  float y30=run(30.f),y144=run(144.f); CHECK(near(y30,y144,.15f)&&y30<100.f-4.f);
  // a long hitch does not run away: maxStepsPerFrame bounds the work
  { Env F; ObjectId c2=F.obj("C",{0,100,0},"sphere",true,PrimitiveKind::Sphere); ScenePhysics s(F.world); s.start(); uint64_t before=s.stepCount(); s.update(5.f); CHECK(s.stepCount()-before<=8); (void)c2; }
  sp.stop(); CHECK(!sp.running()&&sp.bodyCount()==0&&sp.physics().bodyCount()==0); float yAfter=E.pos(c).y; sp.update(1.f); CHECK(E.pos(c).y==yAfter);   // stop leaves the scene as simulated; update is a no-op
  CHECK(sp.start()&&sp.bodyCount()>=3);                                                                                          // can start again
}

static void testRuntimeEdits(){
  std::printf("scene physics: run-time edits, kinematic, static, visibility, hierarchy, layers\n");
  Env E; World& w=E.world; E.floor(0); ObjectId c=E.obj("Crate",{0,2,0},"box",true); ScenePhysics sp(w); sp.start();
  for(int i=0;i<20;i++) sp.update(1.f/60.f); Vec3 v0; sp.linearVelocity(c,v0); CHECK(v0.y<-1.f);
  // property edit rebuilds the body but keeps the velocity
  BodyHandle h0=sp.bodyOf(c); w.setProperty(c,"Rigidbody","mass",Json(10.f)); sp.update(1.f/60.f); Vec3 v1; sp.linearVelocity(c,v1); CHECK(sp.bodyOf(c)!=h0&&near(sp.physics().mass(sp.bodyOf(c)),10.f)&&v1.y<v0.y+.01f&&v1.y<-1.f);
  // collider size edit: a taller box rests higher
  for(int i=0;i<200;i++) sp.update(1.f/60.f); w.setProperty(c,"Collider","size",J("[1,3,1]")); for(int i=0;i<120;i++) sp.update(1.f/60.f); CHECK(E.pos(c).y>1.3f&&E.pos(c).y<1.7f);
  // friction / bounce are forwarded to the body (restitution test: dropped ball with bounce 0.9 comes back up)
  { ObjectId b=E.obj("Ball",{10,3,0},"sphere",true,PrimitiveKind::Sphere); w.setProperty(b,"Collider","bounce",Json(.9f)); ObjectId f2=E.obj("Floor2",{10,-.5f,0},"box",false); w.setProperty(f2,"Collider","size",J("[10,1,10]"));
    float maxAfter=0; bool hit=false; for(int i=0;i<200;i++){ sp.update(1.f/60.f); float y=E.pos(b).y; if(y<.62f) hit=true; if(hit) maxAfter=std::max(maxAfter,y); } CHECK(hit&&maxAfter>1.f); }
  // external transform edit teleports a dynamic body (velocity kept) and re-places a static one
  ObjectId s=E.obj("Wall",{30,1,0},"box",false); sp.syncNow(); CHECK(sp.physics().aabb(sp.bodyOf(s)).max.x<31.f); w.setWorldTransform(s,Transform{{40,1,0},Quat{},{1,1,1}}); sp.update(1.f/60.f); CHECK(nearV(sp.physics().aabb(sp.bodyOf(s)).max,{40.5f,1.5f,.5f},.02f));
  ObjectId d=E.obj("Dyn",{0,20,10},"sphere",true,PrimitiveKind::Sphere); sp.syncNow(); sp.update(1.f/60.f); w.setWorldTransform(d,Transform{{0,30,10},Quat{},{1,1,1}}); sp.update(1.f/60.f); CHECK(E.pos(d).y>29.5f);
  // kinematic: follows its transform, carries a rider
  ObjectId k=E.obj("Lift",{-10,.5f,0},"box",true); w.setProperty(k,"Rigidbody","kinematic",Json(true)); w.setProperty(k,"Collider","size",J("[4,1,4]")); sp.syncNow();
  for(int i=0;i<10;i++) sp.update(1.f/60.f); CHECK(nearV(E.pos(k),{-10,.5f,0},1e-3f));                                         // gravity does not move it
  ObjectId rider=E.obj("Rider",{-10,1.5f,0},"box",true); sp.syncNow(); for(int i=0;i<60;i++) sp.update(1.f/60.f); CHECK(near(E.pos(rider).y,1.5f,.05f));
  for(int i=0;i<60;i++){ Vec3 p=w.worldTransform(k).position; p.x+=.05f; w.setWorldTransform(k,Transform{p,Quat{},{1,1,1}}); sp.update(1.f/60.f); }
  CHECK(near(E.pos(k).x,-7.f,.2f)&&E.pos(rider).x>-9.f&&E.pos(rider).x<E.pos(k).x+.1f&&near(E.pos(rider).y,1.5f,.1f));                    // 3 m in 1 s: friction drags the rider along (it lags while it accelerates)
  // visibility = enabled: hiding removes the body, showing creates it again
  size_t n=sp.bodyCount(); w.find(c)->visible=false; w.touch(); sp.update(1.f/60.f); CHECK(sp.bodyCount()==n-1&&!sp.bodyOf(c).valid()); w.find(c)->visible=true; w.touch(); sp.update(1.f/60.f); CHECK(sp.bodyCount()==n&&sp.bodyOf(c).valid());
  // removing the Collider component / destroying the object removes the body; Rigidbody without Collider is reported, not simulated
  w.removeComponent(rider,"Collider"); sp.update(1.f/60.f); CHECK(!sp.bodyOf(rider).valid()); bool rep=false; for(auto& m:sp.issues()) if(m.find("Rigidbody without Collider")!=std::string::npos) rep=true; CHECK(rep);
  w.destroy(d); sp.update(1.f/60.f); CHECK(!sp.bodyOf(d).valid());
  // hierarchy: a child collider uses the parent's world transform (position and scale)
  { ObjectId par=w.create("Parent"); w.setWorldTransform(par,Transform{{60,5,0},Quat{},{2,2,2}}); ObjectId ch=E.obj("Child",{0,0,0},"box",false); w.reparent(ch,par,-1,false); w.setLocal(ch,Transform{{1,0,0},Quat{},{1,1,1}});
    sp.syncNow(); AABB b=sp.physics().aabb(sp.bodyOf(ch)); CHECK(nearV(b.min,{61,4,-1},.02f)&&nearV(b.max,{63,6,1},.02f)); }
  // layers: objects on layers that do not collide pass through each other
  { w.settings.physics.setCollides(5,6,false); w.touch(); ObjectId fl2=E.obj("L5floor",{80,0,0},"box",false); w.setProperty(fl2,"Collider","size",J("[10,1,10]")); w.setProperty(fl2,"Collider","layer",Json(5));
    ObjectId a=E.obj("L6",{80,3,0},"sphere",true,PrimitiveKind::Sphere); w.setProperty(a,"Collider","layer",Json(6)); ObjectId b2=E.obj("L0",{84,3,0},"sphere",true,PrimitiveKind::Sphere); sp.syncNow();
    for(int i=0;i<120;i++) sp.update(1.f/60.f); CHECK(E.pos(a).y<-1.f&&E.pos(b2).y>-.1f&&E.pos(b2).y<1.f); }
}

static void testMeshColliders(){
  std::printf("scene physics: mesh colliders (primitive + model file), restrictions\n");
  Env E; World& w=E.world; std::string dir=tmpDir("sp_mesh"); w.setAssetRoot(dir);
  // a ramp-ish OBJ: a 10x10 floor made of two triangles at y=0 plus a wall; used as a static Model with a Mesh collider
  writeFile(dir+"/Assets/level.obj","v -10 0 -10\nv 10 0 -10\nv 10 0 10\nv -10 0 10\nv -10 5 -10\nv -10 5 10\nf 1 3 2\nf 1 4 3\nf 1 4 6\nf 1 6 5\n");
  ObjectId lv=w.create("Level"); w.addComponent(lv,"Model"); w.setProperty(lv,"Model","path",Json("Assets/level.obj")); w.addComponent(lv,"Collider"); w.setProperty(lv,"Collider","shape",Json("mesh"));
  ObjectId ball=E.obj("Ball",{2,2,2},"sphere",true,PrimitiveKind::Sphere);
  ScenePhysics sp(w); CHECK(sp.start()&&sp.bodyOf(lv).valid()); ShapeDesc sh; Pose pp; CHECK(sp.physics().shapeOf(sp.bodyOf(lv),sh,pp)&&sh.type==ShapeType::Mesh&&sh.mesh&&sh.mesh->triangleCount()==4);
  for(int i=0;i<180;i++) sp.update(1.f/60.f); CHECK(near(E.pos(ball).y,.5f,.03f));                                                  // sphere (r .5) rests on the model's triangles
  // the same mesh asset through Collider.mesh on an object that has no Model; scale applies
  ObjectId lv2=w.create("Level2"); w.addComponent(lv2,"Collider"); w.setProperty(lv2,"Collider","shape",Json("mesh")); w.setProperty(lv2,"Collider","mesh",Json("Assets/level.obj")); w.setWorldTransform(lv2,Transform{{100,0,0},Quat{},{.5f,.5f,.5f}});
  sp.syncNow(); CHECK(sp.bodyOf(lv2).valid()); AABB b2=sp.physics().aabb(sp.bodyOf(lv2)); CHECK(near(b2.max.x,105.f,.05f)&&near(b2.max.y,2.5f,.05f));
  // primitive mesh collider (cube MeshRenderer) is static and blocks a dynamic body
  ObjectId pm=E.obj("PrimMesh",{200,0,0},"mesh",false); ObjectId fb=E.obj("Falling",{200,3,0},"sphere",true,PrimitiveKind::Sphere); sp.syncNow(); for(int i=0;i<150;i++) sp.update(1.f/60.f); CHECK(near(E.pos(fb).y,1.f,.04f)&&sp.bodyOf(pm).valid());
  // restrictions: dynamic mesh / plane colliders are rejected with an explanation, the object is simply not simulated
  ObjectId dm=E.obj("DynMesh",{300,5,0},"mesh",true); ObjectId dp=E.obj("DynPlane",{300,5,5},"plane",true); sp.syncNow(); CHECK(!sp.bodyOf(dm).valid()&&!sp.bodyOf(dp).valid());
  int cannot=0; for(auto& m:sp.issues()) if(m.find("cannot be dynamic")!=std::string::npos) cannot++; CHECK(cannot==2);
  // ... but a kinematic mesh collider is allowed
  w.setProperty(dm,"Rigidbody","kinematic",Json(true)); sp.syncNow(); CHECK(sp.bodyOf(dm).valid()&&sp.physics().type(sp.bodyOf(dm))==BodyType::Kinematic);
  // missing / corrupt model files and mesh colliders without a source never crash the simulation
  ObjectId miss=w.create("Missing"); w.addComponent(miss,"Collider"); w.setProperty(miss,"Collider","shape",Json("mesh")); w.setProperty(miss,"Collider","mesh",Json("Assets/nope.obj"));
  ObjectId nosrc=w.create("NoSource"); w.addComponent(nosrc,"Collider"); w.setProperty(nosrc,"Collider","shape",Json("mesh"));
  writeFile(dir+"/Assets/bad.obj","this is not an obj\nv 1\nf 1 2 3\n"); ObjectId bad=w.create("Bad"); w.addComponent(bad,"Collider"); w.setProperty(bad,"Collider","shape",Json("mesh")); w.setProperty(bad,"Collider","mesh",Json("Assets/bad.obj"));
  writeFile(dir+"/Assets/flat.obj","v 0 0 0\nv 1 0 0\nv 2 0 0\nf 1 2 3\n"); ObjectId flat=w.create("Degenerate"); w.addComponent(flat,"Collider"); w.setProperty(flat,"Collider","shape",Json("mesh")); w.setProperty(flat,"Collider","mesh",Json("Assets/flat.obj"));
  sp.syncNow(); CHECK(!sp.bodyOf(miss).valid()&&!sp.bodyOf(nosrc).valid()&&!sp.bodyOf(bad).valid()&&!sp.bodyOf(flat).valid()); for(int i=0;i<10;i++) sp.update(1.f/60.f);
  CHECK(sp.issues().size()>=6);
  // a plane collider is a static half-space
  ObjectId pl=E.obj("Ground",{400,0,0},"plane",false); ObjectId bx=E.obj("Box",{400,2,0},"box",true); sp.syncNow(); for(int i=0;i<150;i++) sp.update(1.f/60.f); CHECK(near(E.pos(bx).y,.5f,.03f)&&sp.bodyOf(pl).valid());
  // a mesh used by several objects is built once (cache) - both bodies share the collision geometry
  ObjectId lv3=w.create("Level3"); w.addComponent(lv3,"Collider"); w.setProperty(lv3,"Collider","shape",Json("mesh")); w.setProperty(lv3,"Collider","mesh",Json("Assets/level.obj")); sp.syncNow();
  ShapeDesc s1,s3; Pose q1,q3; sp.physics().shapeOf(sp.bodyOf(lv2),s1,q1); sp.physics().shapeOf(sp.bodyOf(lv3),s3,q3); CHECK(s1.mesh.get()==s3.mesh.get());
}

static void testEvents(){
  std::printf("scene physics: events, triggers, destruction\n");
  Env E; World& w=E.world; E.floor(0); ScenePhysics sp(w);
  ObjectId zone=E.obj("Zone",{0,1,0},"box",false); w.setProperty(zone,"Collider","isTrigger",Json(true)); w.setProperty(zone,"Collider","size",J("[4,2,4]"));
  ObjectId ball=E.obj("Ball",{0,6,0},"sphere",true,PrimitiveKind::Sphere); sp.start();
  std::vector<ObjectEvent> zoneEv,ballEv; sp.setHandler(zone,[&](const ObjectEvent& e){ zoneEv.push_back(e); }); sp.setHandler(ball,[&](const ObjectEvent& e){ ballEv.push_back(e); });
  std::vector<std::string> global; sp.onEvent=[&](const PhysicsEvent& e,ObjectId a,ObjectId b){ global.push_back(std::string(toString(e.type))+":"+std::to_string(a)+":"+std::to_string(b)); };
  for(int i=0;i<200;i++) sp.update(1.f/60.f);
  auto count=[&](const std::vector<ObjectEvent>& v,EventType t){ int n=0; for(auto& e:v) if(e.type==t) n++; return n; };
  CHECK(count(zoneEv,EventType::TriggerEnter)==1&&zoneEv[0].self==zone&&zoneEv[0].other==ball&&count(ballEv,EventType::TriggerEnter)==1&&ballEv[0].self==ball&&ballEv[0].other==zone);   // both sides are told, with identities
  CHECK(count(zoneEv,EventType::TriggerStay)>10&&count(zoneEv,EventType::TriggerExit)==0);
  CHECK(count(ballEv,EventType::CollisionEnter)>=1&&count(ballEv,EventType::CollisionStay)>5); { bool imp=false; for(auto& e:ballEv) if(e.type==EventType::CollisionStay&&e.impulse>0) imp=true; CHECK(imp); }
  for(auto& e:ballEv) if(e.type==EventType::CollisionEnter){ if(!(e.normal.y<-.9f)) std::printf("  ball enter other=%llu normal=%g %g %g imp=%g\n",(unsigned long long)e.other,e.normal.x,e.normal.y,e.normal.z,e.impulse); CHECK(e.other!=0&&e.other!=zone&&e.normal.y<-.9f); break; }                      // normal points from the ball (self) towards the floor
  CHECK(!global.empty()&&!sp.eventLog().empty()&&sp.eventLog().back().find("Ball")!=std::string::npos);
  // leaving the trigger raises TriggerExit; destroying a touching object raises exits (and the body is gone)
  sp.teleport(ball,{0,1,0},Quat{}); sp.update(1.f/60.f); sp.teleport(ball,{20,5,0},Quat{}); sp.update(1.f/60.f); CHECK(count(zoneEv,EventType::TriggerExit)>=1);
  ObjectId b2=E.obj("Ball2",{0,.5f,0},"sphere",true,PrimitiveKind::Sphere); w.setProperty(b2,"Rigidbody","useGravity",Json(false)); sp.syncNow(); for(int i=0;i<5;i++) sp.update(1.f/60.f); int exitsBefore=count(zoneEv,EventType::TriggerExit);
  w.destroy(b2); sp.update(1.f/60.f); CHECK(count(zoneEv,EventType::TriggerExit)==exitsBefore+1&&zoneEv.back().other==b2);
  // requestDestroy from inside a handler is deferred and safe
  ObjectId pick=E.obj("Pick",{30,1,0},"sphere",false,PrimitiveKind::Sphere); w.setProperty(pick,"Collider","isTrigger",Json(true)); ObjectId who=E.obj("Who",{30,.5f,0},"box",true); w.setProperty(who,"Rigidbody","useGravity",Json(false)); sp.syncNow();
  int got=0; sp.setHandler(pick,[&](const ObjectEvent& e){ if(e.type==EventType::TriggerEnter){ got++; sp.requestDestroy(pick); } }); for(int i=0;i<5;i++) sp.update(1.f/60.f); CHECK(got==1&&!w.contains(pick)&&!sp.bodyOf(pick).valid());
  // destruction churn: spawn and destroy many bodies while simulating (no leaks, no stale handles)
  for(int round=0;round<20;round++){ std::vector<ObjectId> ids; for(int i=0;i<30;i++) ids.push_back(E.obj("T",{(float)(i%10)*1.2f+100.f,2.f+(float)(i/10)*1.2f,0},"box",true)); for(int i=0;i<10;i++) sp.update(1.f/60.f);
    for(size_t i=0;i<ids.size();i+=2) w.destroy(ids[i]); for(int i=0;i<5;i++) sp.update(1.f/60.f); for(size_t i=1;i<ids.size();i+=2) w.destroy(ids[i]); sp.update(1.f/60.f); }
  size_t expected=0; for(ObjectId id:w.allIds()) if(w.find(id)->collider) expected++; CHECK(sp.bodyCount()==expected&&sp.physics().bodyCount()==expected);
  CHECK(sp.physics().stats().bodies==expected);
}

static void testQueriesAndForces(){
  std::printf("scene physics: Rigidbody API, queries, debug draw\n");
  Env E; World& w=E.world; E.floor(0); ObjectId c=E.obj("Crate",{0,.5f,0},"box",true); ObjectId t=E.obj("Target",{5,.5f,0},"box",false); ScenePhysics sp(w); sp.start();
  for(int i=0;i<30;i++) sp.update(1.f/60.f);
  CHECK(sp.addForce(c,{100,0,0})&&sp.addTorque(c,{0,10,0})&&sp.addForceAtPoint(c,{0,0,5},{0,1,0})&&!sp.addForce(999,{1,0,0})); for(int i=0;i<10;i++) sp.update(1.f/60.f); Vec3 v; CHECK(sp.linearVelocity(c,v)&&v.x>.1f);
  sp.setLinearVelocity(c,{0,0,0}); sp.setAngularVelocity(c,{0,0,0}); sp.wakeUp(c); CHECK(sp.addForce(c,{0,0,0},ForceMode::Impulse)); sp.addForce(c,{3,0,0},ForceMode::VelocityChange); sp.stepOnce(); CHECK(sp.linearVelocity(c,v)&&v.x>2.5f);
  CHECK(sp.setMass(c,20.f)&&near(w.find(c)->rigidbody->mass,20.f)&&near(sp.physics().mass(sp.bodyOf(c)),20.f)&&!sp.setMass(c,-1.f)&&!sp.setMass(t,5.f));   // t has no Rigidbody
  SceneRayHit h; CHECK(sp.raycast(Ray{{5,5,0},{0,-1,0}},10.f,h)&&h.object==t&&near(h.distance,4.f,.01f)&&h.normal.y>.9f); CHECK(!sp.raycast(Ray{{50,5,0},{0,-1,0}},1.f,h)); CHECK(sp.raycast(Ray{{5,5,0},{0,-1,0}},10.f,h,0xFFFFFFFFu,t)&&h.object!=t);
  std::vector<ObjectId> ov; sp.overlapSphere({5,.5f,0},.2f,ov); CHECK(ov.size()==1&&ov[0]==t); sp.overlapBox({5,.5f,0},{.2f,.2f,.2f},Quat{},ov); CHECK(ov.size()==1);
  DebugDraw dd; sp.debugDraw(dd); size_t n=dd.count(); CHECK(n>40); DebugOptions off; off.contacts=false; DebugDraw dd2; sp.debugDraw(dd2,off); CHECK(dd2.count()<=n);
  for(auto& l:dd.lines()) CHECK(std::isfinite(l.a.x+l.a.y+l.a.z+l.b.x+l.b.y+l.b.z));
  // every shape type can be drawn
  for(ShapeType s:{ShapeType::Box,ShapeType::Sphere,ShapeType::Capsule,ShapeType::Plane}){ ShapeDesc d; d.type=s; DebugDraw x; drawShape(x,d,Pose{{0,0,0},Quat{}},{1,1,1}); CHECK(x.count()>=10); }
  // JobSystem-backed stepping gives the same result as the single threaded one
  auto run=[&](JobSystem* js){ Env F; F.floor(0); std::vector<ObjectId> ids; for(int i=0;i<60;i++) ids.push_back(F.obj("B",{(float)(i%6)*1.05f,1.f+(float)(i/6)*1.1f,(float)(i%3)*.2f},"box",true)); ScenePhysics s(F.world,js); s.start(); for(int i=0;i<120;i++) s.update(1.f/60.f);
    std::vector<Vec3> out; for(ObjectId id:ids) out.push_back(F.pos(id)); return out; };
  JobSystem js(3); auto a=run(nullptr),b=run(&js); bool same=a.size()==b.size(); for(size_t i=0;same&&i<a.size();i++) same=a[i].x==b[i].x&&a[i].y==b[i].y&&a[i].z==b[i].z; CHECK(same);
}

static void testGameplay(){
  std::printf("gameplay: character, platform, door, pickup, projectile\n");
  Env E; World& w=E.world; E.floor(0); ScenePhysics sp(w); sp.start(); Gameplay gp(sp); std::string err;
  // character: walks, falls, jumps, stands on a moving platform; the object follows
  ObjectId hero=w.create("Hero"); w.setWorldTransform(hero,Transform{{0,3,0},Quat{},{1,1,1}}); CharacterDesc cd; CharacterController* cc=sp.addCharacter(hero,cd,&err); CHECK(cc&&cc->valid());
  CHECK(!sp.addCharacter(hero,cd)&&!sp.addCharacter(9999,cd));
  int pre=sp.addPreStep([&](float dt){ cc->move({2,0,0},dt); });
  for(int i=0;i<120;i++) sp.update(1.f/60.f); CHECK(cc->grounded()&&near(E.pos(hero).y,0.f,.05f)&&E.pos(hero).x>1.5f); sp.removePreStep(pre);
  cc->move({0,0,0},1.f/60.f); CHECK(cc->jump(5.f)); float top=0; int pre2=sp.addPreStep([&](float dt){ cc->move({0,0,0},dt); }); for(int i=0;i<60;i++){ sp.update(1.f/60.f); top=std::max(top,E.pos(hero).y); } CHECK(top>.8f&&cc->grounded()); sp.removePreStep(pre2);
  { ObjectId plat=E.obj("Platform",{20,.5f,0},"box",true); w.setProperty(plat,"Rigidbody","kinematic",Json(true)); w.setProperty(plat,"Collider","size",J("[4,1,4]")); sp.syncNow();
    bool pOk=gp.addPlatform(plat,{{20,.5f,0},{26,.5f,0}},3.f,true,0.f,&err); if(!pOk) std::printf("  platform: %s\n",err.c_str()); CHECK(pOk&&!gp.addPlatform(plat,{{0,0,0}},1.f)&&!gp.addPlatform(hero,{{0,0,0},{1,0,0}},1.f));
    cc->teleport({20,1.f,0}); int pre3=sp.addPreStep([&](float dt){ cc->move({0,0,0},dt); }); for(int i=0;i<30;i++) sp.update(1.f/60.f); CHECK(cc->grounded());
    float x0=E.pos(hero).x; for(int i=0;i<60;i++) sp.update(1.f/60.f); CHECK(E.pos(plat).x>22.5f&&E.pos(hero).x-x0>2.f&&cc->grounded()); sp.removePreStep(pre3); }
  // door: a dynamic slab hinged on one edge swings when pushed and stays inside its limits
  { ObjectId door=E.obj("Door",{40,1.f,0},"box",true); w.setProperty(door,"Collider","size",J("[1,2,0.1]")); w.setProperty(door,"Rigidbody","useGravity",Json(true)); w.setProperty(door,"Rigidbody","mass",Json(10.f)); sp.syncNow();
    int id=gp.addDoor(door,{39.5f,1.f,0},{0,1,0},0.f,1.5f,1.f,&err); CHECK(id>0); for(int i=0;i<30;i++) sp.update(1.f/60.f); CHECK(near(gp.doorAngle(id),0.f,.05f)&&near(E.pos(door).x,40.f,.05f));   // holds still
    CHECK(gp.pushDoor(id,6.f)); float maxA=0,minA=0; for(int i=0;i<180;i++){ sp.update(1.f/60.f); float a=gp.doorAngle(id); maxA=std::max(maxA,a); minA=std::min(minA,a); }
    CHECK(maxA>.5f); CHECK(maxA<=1.5f+.1f&&minA>=-.1f); CHECK(!gp.addDoor(hero,{0,0,0},{0,1,0},0,1)); CHECK(gp.addDoor(door,{39.5f,1.f,0},{0,0,0},0.f,1.f,0,&err)==0); }
  // pickup: a trigger consumed by the first object that enters; layer mask respected
  { ObjectId coin=E.obj("Coin",{60,1.f,0},"sphere",false,PrimitiveKind::Sphere); w.setProperty(coin,"Collider","isTrigger",Json(true)); w.setProperty(coin,"Collider","radius",Json(.5f)); ObjectId junk=E.obj("Junk",{60,3.f,0},"box",true); w.setProperty(junk,"Collider","layer",Json(7)); sp.syncNow();
    std::vector<ObjectId> pickers; CHECK(gp.addPickup(coin,[&](ObjectId p){ pickers.push_back(p); return true; },1u,true,&err)&&!gp.addPickup(junk,[](ObjectId){ return true; })&&!gp.addPickup(coin,nullptr));
    ObjectId ok=E.obj("Player",{60,4.f,0},"box",true); sp.syncNow(); sp.physics().wakeUp(sp.bodyOf(junk)); for(int i=0;i<120;i++) sp.update(1.f/60.f);
    CHECK(pickers.size()==1&&pickers[0]==ok&&!w.contains(coin)); }
  // projectile: fast, small, thrown at a thin wall: CCD stops it; onHit reports the wall; it is destroyed on hit; lifetime expiry works
  { ObjectId wall=E.obj("ThinWall",{80,2,0},"box",false); w.setProperty(wall,"Collider","size",J("[0.05,4,4]")); sp.syncNow(); ProjectileDesc pd; pd.position={70,2,0}; pd.velocity={300,0,0}; pd.radius=.05f; pd.useGravity=false; pd.lifetime=5.f;
    ProjectileHit hit; int hits=0; ObjectId pj=gp.spawnProjectile(pd,[&](const ProjectileHit& h){ hit=h; hits++; },&err); CHECK(pj&&gp.projectileCount()==1&&w.contains(pj));
    for(int i=0;i<30;i++) sp.update(1.f/60.f); CHECK(hits==1&&hit.other==wall&&hit.projectile==pj&&hit.normal.x>.5f&&!w.contains(pj)&&gp.projectileCount()==0);
    ProjectileDesc q=pd; q.position={0,50,0}; q.velocity={0,0,0}; q.lifetime=.5f; q.useGravity=false; ObjectId p2=gp.spawnProjectile(q); for(int i=0;i<20;i++) sp.update(1.f/60.f); CHECK(w.contains(p2)); for(int i=0;i<20;i++) sp.update(1.f/60.f); CHECK(!w.contains(p2));
    ProjectileDesc bad=pd; bad.radius=-1; CHECK(gp.spawnProjectile(bad,nullptr,&err)==0); }
}

static ScenePhysics* gSp=nullptr; static std::vector<NxCollisionEvent> gEv;
static void cb(const NxCollisionEvent* e,void* u){ gEv.push_back(*e); (*(int*)u)++; }
static void testCApi(){
  std::printf("C API\n");
  Env E; World& w=E.world; E.floor(0); ObjectId c=E.obj("Crate",{0,3,0},"box",true); ObjectId zone=E.obj("Zone",{0,1,0},"box",false); w.setProperty(zone,"Collider","isTrigger",Json(true)); w.setProperty(zone,"Collider","size",J("[4,2,4]"));
  ScenePhysics sp(w); sp.start(); NxScenePhysics* h=nx_physics_handle(&sp); gSp=&sp;
  CHECK(nx_rb_add_force(h,c,{1,0,0},NX_FORCE)&&!nx_rb_add_force(h,c,{1,0,0},9)&&!nx_rb_add_force(nullptr,c,{1,0,0},0)&&!nx_rb_add_force(h,12345,{1,0,0},0));
  CHECK(nx_rb_set_velocity(h,c,{0,0,2})); NxVec3 v; CHECK(nx_rb_get_velocity(h,c,&v)&&v.z==2.f); CHECK(nx_rb_set_angular_velocity(h,c,{0,1,0})&&nx_rb_get_angular_velocity(h,c,&v)&&v.y==1.f);
  CHECK(nx_rb_set_mass(h,c,4.f)&&!nx_rb_set_mass(h,c,0.f)&&nx_rb_wake_up(h,c)&&nx_rb_is_sleeping(h,c)==0);
  CHECK(nx_set_property(h,c,"Rigidbody","mass"," 6.5 ")&&near(w.find(c)->rigidbody->mass,6.5f)&&!nx_set_property(h,c,"Rigidbody","mass","{bad")&&!nx_set_property(h,c,"Rigidbody","mass","\"x\"")&&!nx_set_property(h,c,"Nope","k","1"));
  char buf[64]; CHECK(nx_get_property(h,c,"Rigidbody","mass",buf,sizeof buf)>0&&std::string(buf)=="6.5"&&nx_get_property(h,c,"Collider","shape",buf,sizeof buf)==5&&std::string(buf)=="\"box\""&&nx_get_property(h,c,"Rigidbody","nokey",buf,sizeof buf)<0);
  char tiny[3]; CHECK(nx_get_property(h,c,"Collider","shape",tiny,sizeof tiny)==5&&tiny[2]==0);                                  // truncated but terminated, full length reported
  CHECK(nx_physics_set_gravity(h,{0,-1,0})&&nx_physics_get_gravity(h,&v)&&v.y==-1.f&&!nx_physics_set_gravity(h,{NAN,0,0})); nx_physics_set_gravity(h,{0,-9.81f,0});
  int calls=0,zcalls=0; CHECK(nx_physics_set_event_callback(h,0,cb,&calls)&&nx_physics_set_event_callback(h,zone,cb,&zcalls));
  for(int i=0;i<200;i++) sp.update(1.f/60.f); CHECK(calls>0&&zcalls>0); bool te=false; for(auto& e:gEv) if(e.type==NX_TRIGGER_ENTER&&e.self==zone&&e.other==c) te=true; CHECK(te);
  NxRayHit rh; CHECK(nx_physics_raycast(h,{20,5,0},{0,-1,0},10.f,0xFFFFFFFFu,&rh)&&rh.object!=0&&near(rh.distance,5.f,.02f)&&!nx_physics_raycast(h,{20,5,0},{0,1,0},10.f,0xFFFFFFFFu,&rh));
  NxObjectId ids[4]; CHECK(nx_physics_overlap_sphere(h,{0,.5f,0},1.f,0xFFFFFFFFu,ids,4)>=1);
  CHECK(nx_physics_set_event_callback(h,0,nullptr,nullptr)&&nx_physics_set_event_callback(h,zone,nullptr,nullptr)&&nx_rb_teleport(h,c,{0,10,0},{0,0,0,1})&&near(E.pos(c).y,10.f,1e-3f));
  ObjectId hero=w.create("Hero"); w.setWorldTransform(hero,Transform{{10,2,0},Quat{},{1,1,1}}); NxCharacterDesc cd{.3f,1.8f,.35f,45.f,.02f,.3f,1.f,0}; NxCharacterState st; CHECK(nx_character_create(h,hero,&cd)&&!nx_character_create(h,hero,&cd)&&!nx_character_create(h,hero,nullptr));
  for(int i=0;i<60;i++){ CHECK(nx_character_move(h,hero,{0,0,0},1.f/60.f,&st)); } CHECK(st.grounded&&near(st.groundNormal.y,1.f)); CHECK(nx_character_jump(h,hero,4.f)&&!nx_character_jump(h,12345,4.f)&&!nx_character_move(h,12345,{0,0,0},.016f,&st));
  CHECK(!nx_rb_get_velocity(h,c,nullptr));
}

int main(){
  testComponents(); testBasics(); testRuntimeEdits(); testMeshColliders(); testEvents(); testQueriesAndForces(); testGameplay(); testCApi();
  std::printf(fails?"%d FAILED\n":"SCENE PHYSICS TESTS PASSED\n",fails); return fails?1:0;
}
