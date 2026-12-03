// Stage 5 tests, runtime layer: JSON, math helpers, World (objects, hierarchy, components, schema), engine reconciliation
// (drawables / lights / probes / imported models / materials through the recording mock device), scene files.
#include "MockDevice.h"
#include "../engine/core/Json.h"
#include "../engine/core/Log.h"
#include "../engine/world/SceneFile.h"
#include <filesystem>
#include <fstream>
#include <random>
using namespace nx;
namespace fs=std::filesystem;
int fails=0;
#ifndef NX_SOURCE_DIR
#define NX_SOURCE_DIR "."
#endif
#ifndef NX_TEST_TMP
#define NX_TEST_TMP "."
#endif
static bool near(float a,float b,float e=1e-4f){ return std::fabs(a-b)<=e; }
static bool nearV(Vec3 a,Vec3 b,float e=1e-4f){ return near(a.x,b.x,e)&&near(a.y,b.y,e)&&near(a.z,b.z,e); }
static std::string tmpDir(const char* name){ fs::path p=fs::path(NX_TEST_TMP)/name; std::error_code ec; fs::remove_all(p,ec); fs::create_directories(p,ec); return p.generic_string(); }
static void writeFile(const std::string& p,const std::string& s){ fs::create_directories(fs::path(p).parent_path()); std::ofstream f(p,std::ios::binary); f<<s; }

struct Env {
  MockDevice dev; Renderer renderer{dev}; AssetManagerDesc d{false,false,4,{}}; AssetManager am{renderer,d}; Scene scene; World world{scene,renderer,am};
  Env(){ renderer.resize(320,240); } };

static void testJson(){
  std::printf("json\n");
  Json j; std::string e;
  CHECK(Json::parse("{\"a\":[1,2.5,-3e2,true,false,null,\"x\\n\\u00e9\\ud83d\\ude00\"],\"b\":{\"c\":{}} }",j,&e));
  CHECK(j["a"].size()==7&&j["a"].at(0).asInt()==1&&near(j["a"].at(1).asFloat(),2.5f)&&j["a"].at(2).asNumber()==-300&&j["a"].at(3).asBool()&&j["a"].at(5).isNull());
  CHECK(j["a"].at(6).asString()=="x\n\xC3\xA9\xF0\x9F\x98\x80");
  CHECK(j["b"]["c"].isObject()&&j["zzz"].isNull()&&j["a"].at(99).isNull());
  const char* bad[]={"","{","[1,]","{\"a\":}","{'a':1}","[1 2]","\"abc","tru","01","1.","-","1e","{\"a\":1,}","[\"\\x\"]","\"\\ud800\"","\"\\u12\"","1 2","{\"a\" 1}","nul","[\x01]","\"a\x01\""};
  for(const char* b:bad){ Json t; CHECK(!Json::parse(b,t,&e)&&!e.empty()); }
  std::string deep(200,'['); deep+=std::string(200,']'); Json t; CHECK(!Json::parse(deep,t,&e)&&e.find("deep")!=std::string::npos);
  // round trip: dump -> parse -> equal; float values print short and exact
  Json o=Json::object(); o.set("f",0.1f); o.set("d",0.1); o.set("i",12345678); o.set("neg",-0.0625f); o.set("s","a\"b\\c\t\x01"); o.set("big",1e20); o.set("arr",Json::array());
  for(int ind:{-1,0,2}){ Json r; CHECK(Json::parse(o.dump(ind),r,&e)); CHECK(r.dump()==o.dump()); CHECK(r["f"].asFloat()==0.1f&&r["d"].asNumber()==0.1); }   // float values print short; equal as floats after the round trip
  CHECK(o.dump().find("0.1,")!=std::string::npos);                           // 0.1f prints as 0.1, not 0.100000001
  Json nan=Json(std::nan("")); CHECK(nan.dump()=="null");
  // insertion order + overwrite keeps position
  Json ord=Json::object(); ord.set("z",1); ord.set("a",2); ord.set("z",3); CHECK(ord.dump()=="{\"z\":3,\"a\":2}");
  CHECK(Json::parse("\xEF\xBB\xBF{\"k\":1}",t)&&t["k"].asInt()==1);          // BOM tolerated
  // fuzz: random mutations of a valid document never crash / hang, and any accepted text re-serialises to something parseable
  std::mt19937 rng(7); std::string base=o.dump(2); int accepted=0;
  for(int i=0;i<4000;i++){ std::string m=base; int n=1+rng()%4; for(int k=0;k<n;k++){ size_t p=rng()%m.size(); switch(rng()%3){ case 0: m[p]=(char)rng(); break; case 1: m.erase(p,1+rng()%3); break; default: m.insert(p,1,"{}[],:\"\\0e-"[rng()%11]); } if(m.empty()) m="x"; }
    Json r; if(Json::parse(m,r)){ accepted++; Json r2; CHECK(Json::parse(r.dump(),r2)&&r2.dump()==r.dump()); } }
  std::printf("  fuzz: 4000 mutated documents, %d still valid\n",accepted);
}
static void testMath(){
  std::printf("math\n");
  std::mt19937 rng(3); std::uniform_real_distribution<float> U(-170,170);
  for(int i=0;i<500;i++){ Vec3 d{U(rng),U(rng)*.5f,U(rng)}; Quat q=Quat::fromEulerDeg(d); Vec3 e=q.toEulerDeg(); Quat q2=Quat::fromEulerDeg(e);
    float dotq=std::fabs(q.x*q2.x+q.y*q2.y+q.z*q2.z+q.w*q2.w); CHECK(dotq>0.99999f); }
  CHECK(nearV(Quat::fromEulerDeg({0,90,0}).rotate({1,0,0}),{0,0,-1},1e-5f)&&nearV(Quat::fromEulerDeg({90,0,0}).rotate({0,1,0}),{0,0,1},1e-5f));
  Quat zyx=Quat::fromAxisAngle({0,0,1},.3f)*Quat::fromAxisAngle({0,1,0},.5f)*Quat::fromAxisAngle({1,0,0},.7f); Quat ee=Quat::fromEulerDeg({.7f*180/kPi,.5f*180/kPi,.3f*180/kPi});
  CHECK(std::fabs(zyx.x*ee.x+zyx.y*ee.y+zyx.z*ee.z+zyx.w*ee.w)>.99999f);   // documented order: Rz*Ry*Rx
  float t; AABB b{{-1,-1,-1},{1,1,1}};
  CHECK(rayAABB({{0,0,5},{0,0,-1}},b,t)&&near(t,4)); CHECK(!rayAABB({{3,0,5},{0,0,-1}},b,t)); CHECK(rayAABB({{0,0,0},{0,0,-1}},b,t)&&t==0); CHECK(!rayAABB({{0,0,5},{0,0,1}},b,t));
  CHECK(rayAABB({{0,0,5},{0,0,-1}},b,t,3.f)==false);
  CHECK(rayTriangle({{0,0,1},{0,0,-1}},{-1,-1,0},{1,-1,0},{0,1,0},t)&&near(t,1)); CHECK(!rayTriangle({{2,2,1},{0,0,-1}},{-1,-1,0},{1,-1,0},{0,1,0},t));
}
static void testWorldBasics(){
  std::printf("world: objects, hierarchy, transforms\n");
  Env E; World& w=E.world;
  ObjectId a=w.create("A"), b=w.create("B",a), c=w.create("C",a), d=w.create("D");
  CHECK(a==1&&b==2&&c==3&&d==4&&w.objectCount()==4&&w.roots().size()==2&&w.find(a)->children.size()==2);
  CHECK(w.create("x",999)==0);
  { auto ids=w.allIds(); CHECK((ids==std::vector<ObjectId>{a,b,c,d})); }
  CHECK(w.isAncestor(a,b)&&!w.isAncestor(b,a)&&!w.isAncestor(a,a)&&w.siblingIndex(c)==1&&w.siblingIndex(d)==1);
  CHECK(w.setName(b,"Bee")&&E.scene.get(w.find(b)->entity).name=="Bee"&&!w.setName(999,"x"));
  // transforms + world
  Transform t; t.position={1,2,3}; t.rotation=Quat::fromEulerDeg({0,90,0}); w.setLocal(a,t);
  Transform tb; tb.position={0,0,1}; w.setLocal(b,tb);
  w.refreshTransforms(); CHECK(nearV(w.worldTransform(b).position,{2,2,3}));                    // rotated +Z offset: (0,0,1)->(1,0,0)... plus parent
  // reparent keeps world transform
  Transform before=w.worldTransform(b); CHECK(w.reparent(b,d,0,true)); Transform after=w.worldTransform(b);
  CHECK(nearV(before.position,after.position)&&near(std::fabs(before.rotation.w),std::fabs(after.rotation.w),1e-4f)&&w.find(b)->parent==d&&w.find(d)->children[0]==b&&w.find(a)->children.size()==1);
  CHECK(!w.reparent(d,b,-1,true)&&!w.reparent(d,d,-1,true)&&w.find(b)->parent==d);                                      // cycles
  CHECK(w.reparent(b,0,0,true)&&w.roots()[0]==b);                                                 // index in roots
  CHECK(w.reparent(c,b,-1,false)&&nearV(w.local(c).position,{0,0,0}));                              // keepWorld=false leaves the local transform
  // setWorldTransform through a rotated, scaled parent
  Transform ps; ps.scale={2,2,2}; ps.rotation=Quat::fromEulerDeg({0,0,90}); ps.position={5,0,0}; w.setLocal(b,ps);
  Transform want; want.position={5,3,0}; want.rotation=Quat::fromEulerDeg({0,0,0}); want.scale={1,1,1}; CHECK(w.setWorldTransform(c,want));
  Transform got=w.worldTransform(c); CHECK(nearV(got.position,want.position,1e-3f)&&nearV(got.scale,{1,1,1},1e-3f));
  Transform bad; bad.position={NAN,0,0}; CHECK(!w.setLocal(c,bad));
  // visibility is inherited, lock is not
  w.find(b)->visible=false; CHECK(!w.effectiveVisible(c)&&!w.effectiveVisible(b)&&w.effectiveVisible(d)); w.find(b)->visible=true;
  // destroy subtree; ids are never reused
  CHECK(w.destroy(b)&&!w.contains(b)&&!w.contains(c)&&w.contains(a)&&w.objectCount()==2); ObjectId n=w.create("N"); CHECK(n==5);
  CHECK(!w.destroy(b)&&E.scene.aliveCount()==3);
  // duplicate
  ObjectId p=w.create("P"); ObjectId q=w.create("Q",p); w.addComponent(q,"MeshRenderer"); ObjectId dup=w.duplicate(p);
  CHECK(dup&&w.find(dup)->children.size()==1&&w.hasComponent(w.find(dup)->children[0],"MeshRenderer")&&w.find(dup)->name=="P (copy)"&&w.siblingIndex(dup)==w.siblingIndex(p)+1);
  w.clear(); CHECK(w.objectCount()==0&&E.scene.aliveCount()==0&&w.create("again")==1);
}
static void testComponents(){
  std::printf("world: components + schema\n");
  Env E; World& w=E.world; ObjectId o=w.create("O"); std::string err;
  CHECK(!w.hasComponent(o,"Light")&&w.addComponent(o,"Light")&&w.hasComponent(o,"Light")&&!w.addComponent(o,"Light",&err)&&!err.empty());
  CHECK(!w.addComponent(o,"Nope",&err)&&err.find("unknown")!=std::string::npos);
  CHECK(w.addComponent(o,"MeshRenderer")&&!w.addComponent(o,"Model",&err)&&err.find("cannot coexist")!=std::string::npos);
  CHECK(w.removeComponent(o,"MeshRenderer")&&!w.removeComponent(o,"MeshRenderer")&&w.addComponent(o,"Model"));
  // properties: clamping, validation, cone coupling, near/far coupling
  CHECK(w.setProperty(o,"Light","intensity",Json(-5),&err)&&w.getProperty(o,"Light","intensity").asFloat()==0.f);
  CHECK(w.setProperty(o,"Light","intensity",Json(250)));
  CHECK(!w.setProperty(o,"Light","intensity",Json("x"),&err)&&!w.setProperty(o,"Light","nope",Json(1),&err)&&!w.setProperty(o,"Light","type",Json("laser"),&err)&&!w.setProperty(o,"Camera","fovY",Json(60),&err));
  CHECK(w.setProperty(o,"Light","type",Json("spot"))&&w.setProperty(o,"Light","outerCone",Json(40))&&w.setProperty(o,"Light","innerCone",Json(80))&&w.getProperty(o,"Light","innerCone").asFloat()==40.f);
  CHECK(w.setProperty(o,"Light","outerCone",Json(10))&&w.getProperty(o,"Light","innerCone").asFloat()==10.f);
  CHECK(!w.setProperty(o,"Light","color",Json()));                                                   // null is rejected
  { Json col; Json::parse("[2,0.5,-1]",col); CHECK(w.setProperty(o,"Light","color",col)); Json g=w.getProperty(o,"Light","color"); CHECK(g.at(0).asFloat()==1.f&&g.at(2).asFloat()==0.f); }
  ObjectId cam=w.create("Cam"); w.addComponent(cam,"Camera"); CHECK(w.setProperty(cam,"Camera","near",Json(1000))&&w.getProperty(cam,"Camera","near").asFloat()<w.getProperty(cam,"Camera","far").asFloat());
  CHECK(w.setProperty(cam,"Camera","fovY",Json(500))&&w.getProperty(cam,"Camera","fovY").asFloat()==170.f);
  CHECK(w.setProperty(o,"Model","path",Json("Assets\\x\\y.glb"))&&w.getProperty(o,"Model","path").asString()=="Assets/x/y.glb");   // backslashes normalised
  Json ov; Json::parse("{\"0\":\"Assets/a.nxmat\",\"x\":\"b\"}",ov); CHECK(!w.setProperty(o,"Model","materialOverrides",ov));
  Json::parse("{\"0\":\"Assets/a.nxmat\",\"3\":\"Assets/b.nxmat\"}",ov); CHECK(w.setProperty(o,"Model","materialOverrides",ov)&&w.getProperty(o,"Model","materialOverrides")==ov);
  // every schema property has a getter+setter that round-trips its own value
  for(auto& cs:World::schemas()){ ObjectId t=w.create(cs.name); w.addComponent(t,cs.name); for(auto& p:cs.props){ Json v=w.getProperty(t,cs.name,p.key); CHECK(!v.isNull()); CHECK(w.setProperty(t,cs.name,p.key,v)); CHECK(w.getProperty(t,cs.name,p.key)==v); } }
  // snapshot / restore reproduces an object exactly (ids, flags, components, transform)
  Transform tr; tr.position={1,2,3}; tr.scale={2,2,2}; w.setLocal(o,tr); w.find(o)->locked=true; ObjectState s=w.capture(o);
  Json comps=s.components; w.destroy(o); CHECK(w.restore(s)&&!w.restore(s)); ObjectState s2=w.capture(o); CHECK(s2.components==comps&&s2.name==s.name&&s2.locked&&nearV(s2.tr.position,{1,2,3})&&w.nextObjectId()>o);
  // unknown components survive applyComponents / componentsToJson
  Json uc; Json::parse("{\"Physics\":{\"mass\":2},\"Light\":{\"type\":\"point\",\"bogus\":1}}",uc); ObjectId u=w.create("U"); std::vector<std::string> warn; w.applyComponents(*w.find(u),uc,&warn);
  CHECK(w.componentsToJson(*w.find(u))["Physics"]["mass"].asInt()==2&&w.hasComponent(u,"Light")&&!warn.empty());
}
static void testSync(){
  std::printf("world: engine reconciliation\n");
  Env E; World& w=E.world; Renderer& r=E.renderer; Camera cam; cam.position={0,0,8}; cam.yaw=0; cam.pitch=0;
  ObjectId cube=w.create("Cube"); w.addComponent(cube,"MeshRenderer"); ObjectId sph=w.create("Sphere"); w.addComponent(sph,"MeshRenderer"); w.setProperty(sph,"MeshRenderer","primitive",Json("sphere"));
  Transform t; t.position={-2,0,0}; w.setLocal(cube,t); t.position={2,0,0}; w.setLocal(sph,t);
  w.sync(); CHECK(r.drawableCount()==2);
  RenderStats st=r.render(E.scene,cam); CHECK(st.drawn==2);
  w.sync(); CHECK(r.drawableCount()==2);                                                          // idempotent
  w.find(cube)->visible=false; w.sync(); st=r.render(E.scene,cam); CHECK(st.drawn==1&&r.drawableCount()==2);
  ObjectId kid=w.create("Kid",sph); w.addComponent(kid,"MeshRenderer"); w.sync(); w.find(sph)->visible=false; w.sync(); st=r.render(E.scene,cam); CHECK(st.drawn==0);   // hidden parent hides child
  w.find(sph)->visible=true; w.find(cube)->visible=true; w.sync(); st=r.render(E.scene,cam); CHECK(st.drawn==3);
  w.removeComponent(kid,"MeshRenderer"); w.sync(); CHECK(r.drawableCount()==2);
  w.setProperty(cube,"MeshRenderer","primitive",Json("plane")); w.sync(); CHECK(r.drawableCount()==2);
  w.destroy(sph); w.sync(); CHECK(r.drawableCount()==1);
  // lights: created on the renderer, follow the transform (direction = local -Z), disabled when hidden, removed with the object
  size_t baseLights=r.lightCount(); ObjectId L=w.create("L"); w.addComponent(L,"Light"); w.setProperty(L,"Light","type",Json("spot"));
  Transform lt; lt.position={1,4,0}; lt.rotation=Quat::fromEulerDeg({-90,0,0}); w.setLocal(L,lt); w.sync(); CHECK(r.lightCount()==baseLights+1);
  { LightDesc* found=nullptr; for(uint32_t i=0;i<16;i++){ LightHandle h{i,1}; LightDesc* d=r.light(h); if(d&&d->type==LightType::Spot) found=d; }
    CHECK(found&&nearV(found->position,{1,4,0})&&nearV(found->direction,{0,-1,0},1e-4f)&&found->enabled); }
  w.find(L)->visible=false; w.sync(); { bool anyEnabledSpot=false; for(uint32_t i=0;i<16;i++){ LightDesc* d=r.light(LightHandle{i,1}); if(d&&d->type==LightType::Spot&&d->enabled) anyEnabledSpot=true; } CHECK(!anyEnabledSpot); }
  w.find(L)->visible=true; w.removeComponent(L,"Light"); w.sync(); CHECK(r.lightCount()==baseLights);
  // probes
  ObjectId P=w.create("P"); w.addComponent(P,"ReflectionProbe"); w.sync(); w.sync(); r.render(E.scene,cam); w.destroy(P); w.sync();
  // camera component -> engine Camera
  ObjectId C=w.create("C"); w.addComponent(C,"Camera"); Transform ct; ct.position={0,1,5}; ct.rotation=Quat::fromEulerDeg({0,90,0}); w.setLocal(C,ct); w.setProperty(C,"Camera","fovY",Json(90)); w.setProperty(C,"Camera","aspect",Json(2));
  Camera out; CHECK(w.cameraFor(C,out,1.f)&&nearV(out.position,{0,1,5})&&nearV(out.forward(),{-1,0,0},1e-4f)&&near(out.fovY,kPi/2,1e-4f)&&out.aspect==2.f&&!w.cameraFor(cube,out));
  // camera aspect override changes the projection used by the renderer (shadow cascades and culling use the same aspect)
  w.sync(); CHECK(r.render(E.scene,cam).drawn==1); Camera a2=cam; a2.aspect=0.1f; CHECK(r.render(E.scene,a2).drawn==0);   // the plane at x=-2 leaves the narrow frustum
  // scene settings reach the renderer
  w.settings.sky.timeOfDay=7.5f; w.settings.exposureCompensation=1.5f; w.settings.fog.enabled=false; w.sync(); CHECK(r.settings.sky.timeOfDay==7.5f&&r.settings.color.exposureCompensation==1.5f&&!r.settings.fog.enabled);
  w.clear(); CHECK(r.drawableCount()==0&&r.lightCount()==baseLights);
}
static void writeMaterial(const std::string& path,float rough,const std::string& tex=""){
  MaterialAsset a; a.name="M"; a.roughness=rough; a.metallic=1.f; a.baseColor[0]=.8f; a.baseColor[1]=.2f; a.baseColor[2]=.1f; a.twoSided=true; if(!tex.empty()) a.textures[0]=tex;
  std::string e; CHECK(saveMaterialAsset(path,a,&e)); }
static void testMaterialsAndModels(){
  std::printf("world: material assets + imported models\n");
  std::string root=tmpDir("world_mat"); Env E; World& w=E.world; w.setAssetRoot(root);
  fs::copy_file(std::string(NX_SOURCE_DIR)+"/assets/textures/tiles_albedo.jpg",root+"/tiles.jpg");
  writeMaterial(root+"/Assets/red.nxmat",.25f,"tiles.jpg"); writeMaterial(root+"/Assets/blue.nxmat",.75f);
  ObjectId o=w.create("Box"); w.addComponent(o,"MeshRenderer"); w.setProperty(o,"MeshRenderer","material",Json("Assets/red.nxmat")); w.sync();
  MaterialHandle h=w.materialHandle("Assets/red.nxmat"); MaterialLibrary& L=E.renderer.materials(); float v=0; float rgb[3]={0,0,0};
  CHECK(h.valid()&&L.getScalar(h,"Roughness",v)&&near(v,.25f)&&L.getScalar(h,"Metallic",v)&&v==1.f&&L.twoSided(h));
  CHECK(L.getVector(h,"BaseColor",rgb,3)&&near(rgb[0],std::pow(.8f,2.2f),.02f)&&rgb[1]<rgb[0]);                   // sRGB -> linear
  CHECK(L.texture(h,TextureSlot::BaseColor)!=L.texture(L.defaultMaterial(),TextureSlot::BaseColor));      // the material texture replaced the default
  { bool found=false; E.renderer.forEachDrawable([&](const Drawable& d){ if(d.material==h) found=true; }); CHECK(found); }
  // live edit through setMaterialAsset updates the library; dirty until saved; reload from disk discards edits
  MaterialAsset a=*w.materialAsset("Assets/red.nxmat"); a.roughness=.9f; a.blend=BlendMode::Translucent; a.opacity=.5f; CHECK(w.setMaterialAsset("Assets/red.nxmat",a)&&w.materialDirty("Assets/red.nxmat"));
  CHECK(L.getScalar(h,"Roughness",v)&&near(v,.9f)&&L.blendMode(h)==BlendMode::Translucent&&L.getScalar(h,"Opacity",v)&&near(v,.5f));
  CHECK(w.saveMaterialAsset("Assets/red.nxmat")&&!w.materialDirty("Assets/red.nxmat")); { MaterialAsset disk; CHECK(loadMaterialAsset(root+"/Assets/red.nxmat",disk)&&disk==a); }
  a.roughness=.1f; w.setMaterialAsset("Assets/red.nxmat",a); CHECK(w.reloadMaterial("Assets/red.nxmat")&&L.getScalar(h,"Roughness",v)&&near(v,.9f)&&w.materialHandle("Assets/red.nxmat")==h);
  // switching the material path re-targets the drawable; missing material falls back without crashing
  w.setProperty(o,"MeshRenderer","material",Json("Assets/blue.nxmat")); w.sync(); MaterialHandle hb=w.materialHandle("Assets/blue.nxmat"); { bool found=false; E.renderer.forEachDrawable([&](const Drawable& d){ if(d.material==hb) found=true; }); CHECK(found); }
  w.setProperty(o,"MeshRenderer","material",Json("Assets/ghost.nxmat")); w.sync(); CHECK(!w.materialHandle("Assets/ghost.nxmat").valid()); E.renderer.resize(320,240); Camera cam; cam.position={0,0,3}; CHECK(E.renderer.render(E.scene,cam).drawn==1);
  // invalid files are rejected with a reason
  writeFile(root+"/Assets/bad.nxmat","{\"format\":\"nope\"}"); std::string err; MaterialAsset tmp; CHECK(!loadMaterialAsset(root+"/Assets/bad.nxmat",tmp,&err)&&!err.empty());
  writeFile(root+"/Assets/bad2.nxmat","{\"format\":\"nexus-material\",\"version\":9}"); CHECK(!loadMaterialAsset(root+"/Assets/bad2.nxmat",tmp,&err)&&err.find("version")!=std::string::npos);
  writeFile(root+"/Assets/bad3.nxmat","{ not json"); CHECK(!loadMaterialAsset(root+"/Assets/bad3.nxmat",tmp,&err));
  { Json j=a.toJson(); Json pj; Json::parse("{\"roughness\":7,\"baseColor\":[2,2,2]}",pj); j.set("parameters",pj); MaterialAsset cl; CHECK(MaterialAsset::fromJson(j,cl)&&cl.roughness==1.f&&cl.baseColor[0]==1.f); }   // out-of-range values are clamped
  // imported model through the Model component (+ material override), including a failing and a missing model
  fs::create_directories(root+"/Assets/m"); fs::copy(std::string(NX_SOURCE_DIR)+"/tests/data/models/hierarchy.gltf",root+"/Assets/m/h.gltf"); fs::copy(std::string(NX_SOURCE_DIR)+"/tests/data/models/hierarchy.bin",root+"/Assets/m/hierarchy.bin");
  ObjectId m=w.create("Model"); w.addComponent(m,"Model"); w.setProperty(m,"Model","path",Json("Assets/m/h.gltf")); size_t before=E.scene.aliveCount(); w.sync(); E.am.waitIdle(); w.sync();
  CHECK(w.modelStatus(m).state==AssetState::Ready&&E.scene.aliveCount()>before&&E.renderer.drawableCount()>=1);
  CHECK(w.objectOfEntity(E.scene.get(w.find(m)->entity).children.empty()?w.find(m)->entity:E.scene.get(w.find(m)->entity).children[0])==m);
  AABB lb=w.localBounds(m); CHECK(lb.max.x>lb.min.x);
  { AABB wb=w.worldBounds(m); Vec3 ctr=(wb.min+wb.max)*.5f; Camera c2; c2.position={ctr.x,ctr.y,ctr.z+length(wb.max-wb.min)*2.f+1.f}; c2.farZ=1000.f;
    w.find(o)->visible=false; w.sync(); CHECK(E.renderer.render(E.scene,c2).drawn>0); w.find(m)->visible=false; w.sync(); CHECK(E.renderer.render(E.scene,c2).drawn==0); w.find(m)->visible=true; w.sync(); CHECK(E.renderer.render(E.scene,c2).drawn>0); }
  ObjectId bad=w.create("Bad"); w.addComponent(bad,"Model"); w.setProperty(bad,"Model","path",Json("Assets/missing.glb")); w.sync(); E.am.waitIdle(); w.sync(); CHECK(w.modelStatus(bad).state==AssetState::Failed);
  Log::instance().clear(); w.sync(); w.sync(); CHECK(Log::instance().errorCount()==0);                    // the failure is logged once, not every frame
  auto miss=w.findMissingResources(); bool mm=false,gm=false; for(auto& x:miss){ if(x.kind=="model"&&x.path=="Assets/missing.glb"&&x.usedBy==bad) mm=true; if(x.kind=="material"&&x.path=="Assets/ghost.nxmat"&&x.usedBy==o) gm=true; } CHECK(mm&&gm);
  w.setProperty(m,"Model","path",Json("")); w.sync(); CHECK(E.scene.aliveCount()<=before+1);
  w.clear(); CHECK(E.renderer.drawableCount()==0&&E.scene.aliveCount()==0);
}
static void testSceneFile(){
  std::printf("scene files\n");
  std::string root=tmpDir("world_scene"); Env E; World& w=E.world; w.setAssetRoot(root);
  writeMaterial(root+"/Assets/m.nxmat",.5f,"Assets/tex.png");
  ObjectId a=w.create("Root"); ObjectId b=w.create("Child",a); ObjectId c=w.create("Light",a); ObjectId d=w.create("Cam");
  w.addComponent(b,"MeshRenderer"); w.setProperty(b,"MeshRenderer","material",Json("Assets/m.nxmat")); w.setProperty(b,"MeshRenderer","primitive",Json("sphere"));
  w.addComponent(c,"Light"); w.setProperty(c,"Light","type",Json("spot")); w.setProperty(c,"Light","intensity",Json(123.5f)); w.addComponent(d,"Camera"); w.setProperty(d,"Camera","fovY",Json(42.5f)); w.activeCamera=d;
  w.addComponent(a,"Model"); w.setProperty(a,"Model","path",Json("Assets/gone.glb")); Json ov; Json::parse("{\"1\":\"Assets/m.nxmat\"}",ov); w.setProperty(a,"Model","materialOverrides",ov);
  Transform t; t.position={1.5f,-2,3.25f}; t.rotation=Quat::fromEulerDeg({10,20,30}); t.scale={1,2,3}; w.setLocal(b,t); w.find(c)->visible=false; w.find(d)->locked=true; w.sceneName="Test";
  w.settings.sky.timeOfDay=9.25f; w.settings.fog.color={.1f,.2f,.3f}; w.settings.exposureCompensation=-1.f;
  std::string file=root+"/Scenes/test.nxscene"; std::string err;
  CHECK(saveSceneFile(w,file,&err)&&!fs::exists(file+".tmp")); Json first=sceneToJson(w);
  // load into a fresh world: identical document back (ids, hierarchy order, flags, transforms bit-exact, components, settings)
  Env E2; E2.world.setAssetRoot(root); SceneLoadResult r=loadSceneFile(E2.world,file); CHECK(r.ok&&r.version==kSceneFormatVersion);
  Json second=sceneToJson(E2.world); CHECK(first==second); if(!(first==second)) std::printf("%s\n--\n%s\n",first.dump(1).c_str(),second.dump(1).c_str());
  CHECK(E2.world.activeCamera==d&&E2.world.find(d)->locked&&!E2.world.find(c)->visible&&E2.world.find(b)->parent==a&&E2.world.sceneName=="Test"&&E2.world.nextObjectId()==w.nextObjectId());
  { Transform g=E2.world.local(b); CHECK(nearV(g.position,t.position,0)&&nearV(g.scale,t.scale,0)&&std::fabs(g.rotation.x*t.rotation.x+g.rotation.y*t.rotation.y+g.rotation.z*t.rotation.z+g.rotation.w*t.rotation.w)>.999999f); }
  // missing resources reported with usage, references kept
  bool gone=false,tex=false; for(auto& m:r.missing){ if(m.kind=="model"&&m.path=="Assets/gone.glb"&&m.usedBy==a) gone=true; if(m.kind=="texture"&&m.path=="Assets/tex.png") tex=true; } CHECK(gone&&tex);
  CHECK(E2.world.find(a)->model->path=="Assets/gone.glb"&&!r.warnings.empty());
  // a subsequent save keeps the dangling references
  CHECK(saveSceneFile(E2.world,file+"2",&err)&&sceneToJson(E2.world)==first);
  // loading again into the same world replaces everything; ids continue after the highest id of the file
  CHECK(loadSceneFile(E2.world,file).ok&&E2.world.objectCount()==4); ObjectId nid=E2.world.create("n"); CHECK(nid==5);
  // validation: a rejected document must leave the world untouched
  auto rejects=[&](const std::string& patch,const char* needle){ Json j=first; std::string e2; Json p; Json::parse(patch,p,&e2); for(auto& kv:p.members()) j.set(kv.first,kv.second);
    size_t n=E2.world.objectCount(); SceneLoadResult x=sceneFromJson(E2.world,j); CHECK(!x.ok&&x.error.find(needle)!=std::string::npos); CHECK(E2.world.objectCount()==n); if(x.ok||x.error.find(needle)==std::string::npos) std::printf("  patch %s -> '%s'\n",patch.c_str(),x.error.c_str()); };
  rejects("{\"format\":\"other\"}","nexus-scene"); rejects("{\"version\":0}","version"); rejects("{\"version\":\"a\"}","version"); rejects("{\"minReaderVersion\":9,\"version\":8}","requires reader"); rejects("{\"objects\":5}","array");
  rejects("{\"objects\":[1]}","not an object"); rejects("{\"objects\":[{\"id\":0}]}","invalid id"); rejects("{\"objects\":[{\"id\":1},{\"id\":1}]}","duplicate");
  rejects("{\"objects\":[{\"id\":1,\"parent\":2},{\"id\":2,\"parent\":1}]}","cycle"); rejects("{\"objects\":[{\"id\":1,\"parent\":1}]}","cycle");
  rejects("{\"objects\":[{\"id\":1,\"transform\":{\"position\":[1,2]}}]}","position"); rejects("{\"objects\":[{\"id\":1,\"transform\":{\"rotation\":[0,0,0]}}]}","rotation");
  rejects("{\"objects\":[{\"id\":1,\"components\":[1]}]}","components"); rejects("{\"objects\":[{\"id\":1.5}]}","invalid id");
  { Json notScene; Json::parse("[1,2]",notScene); CHECK(!sceneFromJson(E2.world,notScene).ok); SceneLoadResult x=loadSceneFile(E2.world,root+"/nope.nxscene"); CHECK(!x.ok&&!x.error.empty());
    writeFile(root+"/broken.nxscene","{\"format\":"); x=loadSceneFile(E2.world,root+"/broken.nxscene"); CHECK(!x.ok&&x.error.find("offset")!=std::string::npos); }
  // lenient parts: orphan parent -> root with warning, newer version accepted with warning, unknown fields/components kept, bad component value keeps default
  { Json j=first; j.set("version",9); j.set("futureField",1); Json objs=Json::array(); Json o1=Json::object(); o1.set("id",7); o1.set("parent",99); o1.set("name","Orphan");
    Json cs=Json::object(); Json pj; Json::parse("{\"mass\":5}",pj); cs.set("Physics",pj); Json lj; Json::parse("{\"intensity\":\"loud\",\"range\":4}",lj); cs.set("Light",lj); o1.set("components",cs); objs.push(o1); j.set("objects",objs);
    SceneLoadResult x=sceneFromJson(E2.world,j); CHECK(x.ok&&x.version==9&&E2.world.find(7)&&E2.world.find(7)->parent==0&&E2.world.componentsToJson(*E2.world.find(7))["Physics"]["mass"].asInt()==5
      &&E2.world.getProperty(7,"Light","range").asFloat()==4.f&&E2.world.getProperty(7,"Light","intensity").asFloat()==100.f);   // invalid value -> schema default
    bool newer=false,orphan=false,badval=false; for(auto& s:x.warnings){ if(s.find("newer")!=std::string::npos) newer=true; if(s.find("does not exist")!=std::string::npos) orphan=true; if(s.find("invalid value")!=std::string::npos) badval=true; } CHECK(newer&&orphan&&badval); }
  // activeCamera pointing at a non-camera object is dropped with a warning
  { Json j=first; j.set("activeCamera",1); SceneLoadResult x=sceneFromJson(E2.world,j); CHECK(x.ok&&E2.world.activeCamera==0); }
  // deterministic output (two saves are byte-identical)
  { std::string f1=root+"/d1.nxscene",f2=root+"/d2.nxscene"; CHECK(saveSceneFile(E2.world,f1)&&saveSceneFile(E2.world,f2)); std::ifstream a1(f1),a2(f2); std::string s1((std::istreambuf_iterator<char>(a1)),{}),s2((std::istreambuf_iterator<char>(a2)),{}); CHECK(s1==s2&&!s1.empty()); }
  // a failed save (unwritable target) reports an error and leaves no temp file
  { std::string blocked=root+"/blocker"; writeFile(blocked,"x"); CHECK(!saveSceneFile(E2.world,blocked+"/sub/x.nxscene",&err)&&!err.empty()); }
}
int main(){
  testJson(); testMath(); testWorldBasics(); testComponents(); testSync(); testMaterialsAndModels(); testSceneFile();
  std::printf(fails?"%d FAILED\n":"WORLD TESTS PASSED\n",fails); return fails?1:0;
}
