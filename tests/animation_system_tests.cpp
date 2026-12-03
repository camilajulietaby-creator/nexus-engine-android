// Stage 7 tests: AnimationSystem + World Animator component (rig from glTF, GPU/CPU skinning through the mock device, culling, root motion on the
// transform and on the physics CharacterController, ground parameters, scene file round trip). Host only, no GPU.
#include "MockDevice.h"
#include "animation/AnimationSystem.h"
#include "core/JobSystem.h"
#include "physics/ScenePhysics.h"
#include "world/SceneFile.h"
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
namespace fs=std::filesystem;
using namespace nx; using namespace nx::anim;
int fails=0;
static bool near(float a,float b,float e=1e-3f){ return std::fabs(a-b)<=e; }
static const std::string kK=std::string(NX_SOURCE_DIR)+"/tests/data/khronos/";
struct Env {
  MockDevice dev; Renderer renderer{dev}; AssetManagerDesc d{false,false,4,{}}; AssetManager am{renderer,d}; Scene scene; World world{scene,renderer,am};
  Env(){ renderer.resize(320,240); world.setAssetRoot(kK); } };
static ObjectId addAnimated(Env& E,const std::string& model,const char* name="Hero"){
  ObjectId id=E.world.create(name); Object* o=E.world.find(id); o->model=ModelC{}; o->model->path=model; o->animator=AnimatorC{}; E.world.sync(); CHECK(E.am.waitIdle()); E.world.sync(); return id; }
// A walker: one animated node "Root" translating 2 m along -Z in 1 s (loop), written as .gltf + .bin.
static std::string writeWalker(const std::string& dir){
  fs::create_directories(dir); float data[]={0.f,1.f, 0,0,0, 0,0,-2}; { std::ofstream b(dir+"/walk.bin",std::ios::binary); b.write((const char*)data,sizeof data); }
  std::ofstream g(dir+"/walk.gltf"); g<<R"({"asset":{"version":"2.0"},"scene":0,"scenes":[{"nodes":[0]}],"nodes":[{"name":"Root"}],
"buffers":[{"uri":"walk.bin","byteLength":32}],"bufferViews":[{"buffer":0,"byteOffset":0,"byteLength":8},{"buffer":0,"byteOffset":8,"byteLength":24}],
"accessors":[{"bufferView":0,"componentType":5126,"count":2,"type":"SCALAR","min":[0],"max":[1]},{"bufferView":1,"componentType":5126,"count":2,"type":"VEC3"}],
"animations":[{"name":"Walk","samplers":[{"input":0,"output":1,"interpolation":"LINEAR"}],"channels":[{"sampler":0,"target":{"node":0,"path":"translation"}}]}]})"; return "walk.gltf"; }

static void testSkinnedGpuAndCpu(){
  std::printf("skinned\n");
  for(int pass=0;pass<2;pass++){
    Env E; E.dev.gpuSkinning=pass==0; ObjectId id=addAnimated(E,"RiggedSimple/glTF-Binary/RiggedSimple.glb");
    AnimationSystem sys(E.world); sys.update(0.f);
    Animator* a=sys.animator(id); CHECK(a!=nullptr); if(!a) return; CHECK(sys.rig(id)&&!sys.rig(id)->skins.empty()&&sys.stats.animators==1);
    CHECK(!a->currentClipName().empty()); float t0=a->time(); for(int i=0;i<10;i++) sys.update(.05f); CHECK(a->time()>t0+.3f);
    CHECK(pass==0?sys.stats.gpuSkinned>=1&&sys.stats.cpuSkinned==0:sys.stats.cpuSkinned>=1&&sys.stats.gpuSkinned==0);
    AABB b; CHECK(sys.boneBounds(id,b)&&b.max.y>b.min.y); Mat4 m; CHECK(sys.boneWorld(id,sys.rig(id)->skeleton->bone(0).name,m));
    E.world.sync(); Camera cam; cam.position={0,2,8}; RenderStats rs=E.renderer.render(E.scene,cam); CHECK(rs.drawn>0); CHECK(pass==1||E.dev.skinnedDraws>0); }
}
static void testPauseSpeedAndComponent(){
  std::printf("component\n");
  Env E; ObjectId id=addAnimated(E,"RiggedSimple/glTF-Binary/RiggedSimple.glb"); AnimationSystem sys(E.world); sys.update(.1f); Animator* a=sys.animator(id); CHECK(a);
  float t=a->time(); E.world.find(id)->animator->playOnStart=false; E.world.sync(); sys.update(.2f); sys.update(.2f); CHECK(near(a->time(),t,1e-4f));     // paused via the component
  E.world.find(id)->animator->playOnStart=true; E.world.find(id)->animator->speed=2.f; E.world.sync(); sys.update(.1f); sys.update(.1f); CHECK(a->time()>t+.3f);
  sys.settings.paused=true; float t2=a->time(); sys.update(1.f); CHECK(near(a->time(),t2,1e-4f)); sys.settings.paused=false;
  E.world.find(id)->animator->clip="DoesNotExist"; E.world.sync(); sys.update(.1f); CHECK(!sys.issues().empty());
  sys.setEnabled(id,false); float t3=a->time(); sys.update(.5f); CHECK(near(a->time(),t3,1e-4f)&&!sys.enabled(id)); sys.setEnabled(id,true);
  sys.reset(); CHECK(sys.animator(id)==nullptr); sys.update(.1f); CHECK(sys.animator(id)!=nullptr);          // rebuilt from the components
  E.world.destroy(id); E.world.sync(); sys.update(.1f); CHECK(sys.animatedObjects().empty());
}
static void testCulling(){
  std::printf("culling\n");
  Env E; ObjectId id=addAnimated(E,"RiggedSimple/glTF-Binary/RiggedSimple.glb"); E.renderer.settings.shadows.enabled=false; AnimationSystem sys(E.world); sys.update(.05f);
  Camera cam; cam.position={0,1,60}; cam.yaw=0;   // the test rig is ~15 m wide: stand well outside its bounds
  sys.update(.05f,&cam); CHECK(sys.stats.culled==0&&sys.stats.evaluated==1);        // looking at it (-Z)
  Animator* a=sys.animator(id); float t=a->time(); cam.yaw=kPi; sys.update(.1f,&cam); CHECK(sys.stats.culled==1); CHECK(a->time()>t+.05f);   // looking away: time still advances
  AnimatorC& c=*E.world.find(id)->animator; c.cullInvisible=false; E.world.sync(); sys.update(.1f,&cam); CHECK(sys.stats.culled==0); c.cullInvisible=true; E.world.sync();
  E.world.find(id)->visible=false; E.world.sync(); cam.yaw=0; sys.update(.1f,&cam); CHECK(sys.stats.culled==1); E.world.find(id)->visible=true; E.world.sync();
  sys.update(.1f,&cam); CHECK(sys.stats.culled==0);
  E.renderer.settings.shadows.enabled=true; E.renderer.settings.shadows.maxDistance=100.f; cam.yaw=kPi; sys.update(.1f,&cam); CHECK(sys.stats.culled==0);   // shadows may reach the view: keep evaluating
}
static void testRootMotionTransform(){
  std::printf("root motion\n");
  Env E; std::string dir=std::string(NX_TEST_TMP)+"/anim_walker"; E.world.setAssetRoot(dir); writeWalker(dir);
  ObjectId id=addAnimated(E,"walk.gltf"); AnimatorC& c=*E.world.find(id)->animator; c.rootMotion=RootMotionMode::Transform; E.world.sync();
  AnimationSystem sys(E.world); sys.update(0.f); Animator* a=sys.animator(id); CHECK(a); if(!a) return; a->rootMotion.xz=true;
  E.world.setLocal(id,Transform{{1,0,0},Quat{},{1,1,1}}); Vec3 p0=E.world.worldTransform(id).position;
  for(int i=0;i<5;i++) sys.update(.1f); Vec3 p1=E.world.worldTransform(id).position; CHECK(near(p1.z-p0.z,-1.f,.02f)&&near(p1.x,p0.x));               // half of the clip = 1 m, applied once
  for(int i=0;i<5;i++) sys.update(.1f); Vec3 p2=E.world.worldTransform(id).position; CHECK(near(p2.z-p0.z,-2.f,.02f));
  for(int i=0;i<10;i++) sys.update(.1f); Vec3 p3=E.world.worldTransform(id).position; CHECK(near(p3.z-p0.z,-4.f,.05f));                                // loop: keeps travelling
  // rotated object: motion follows the object's heading; scale applies
  E.world.setWorldTransform(id,Transform{{0,0,0},Quat::fromAxisAngle({0,1,0},kPi/2),{2,2,2}}); Vec3 q0=E.world.worldTransform(id).position;
  for(int i=0;i<5;i++) sys.update(.1f); Vec3 q1=E.world.worldTransform(id).position; CHECK(near(q1.x-q0.x,-2.f,.05f)&&near(q1.z-q0.z,0.f,.05f));        // -Z rotated by +90deg about Y = -X, x2 scale
  // extraction disabled: the delta is not consumed into the transform
  E.world.find(id)->animator->rootMotion=RootMotionMode::None; E.world.sync(); sys.update(0.f); Vec3 r0=E.world.worldTransform(id).position; for(int i=0;i<5;i++) sys.update(.1f); CHECK(near(E.world.worldTransform(id).position.z,r0.z,1e-4f));
}
static void testRootMotionCharacter(){
  std::printf("root motion + character\n");
  Env E; std::string dir=std::string(NX_TEST_TMP)+"/anim_walker"; E.world.setAssetRoot(dir); writeWalker(dir);
  ObjectId floor=E.world.create("Floor"); { Object* f=E.world.find(floor); f->mesh=MeshRendererC{}; f->collider=ColliderC{}; f->collider->shape=ColliderShape::Box; f->collider->size={40,1,40}; }
  E.world.setLocal(floor,Transform{{0,-.5f,0},Quat{},{1,1,1}});
  ObjectId id=addAnimated(E,"walk.gltf"); E.world.find(id)->animator->rootMotion=RootMotionMode::Character; E.world.setLocal(id,Transform{{0,.05f,0},Quat{},{1,1,1}}); E.world.sync();
  phys::ScenePhysics ph(E.world); CHECK(ph.start()); phys::CharacterDesc cd; CHECK(ph.addCharacter(id,cd)!=nullptr);
  AnimationSystem sys(E.world); sys.bindPhysics(&ph); sys.update(0.f);
  Vec3 p0=E.world.worldTransform(id).position;
  for(int i=0;i<60;i++){ sys.update(1.f/60); ph.update(1.f/60); E.world.sync(); }                                                                       // 1 s: the clip travels 2 m
  Vec3 p1=E.world.worldTransform(id).position; CHECK(near(p1.z-p0.z,-2.f,.25f)); CHECK(near(p1.y,p0.y,.2f));                                          // moved by the controller, stays on the floor
  CHECK(ph.character(id)->grounded()); Animator* a=sys.animator(id); CHECK(a&&sys.stats.animators==1);
  sys.bindPhysics(nullptr); ph.stop(); sys.reset();
}
static void testSceneRoundTrip(){
  std::printf("scene file\n");
  Env E; ObjectId id=E.world.create("Hero"); Object* o=E.world.find(id); o->model=ModelC{}; o->model->path="x.glb"; o->animator=AnimatorC{}; o->animator->controller="Hero.nxcontroller"; o->animator->clip="Run";
  o->animator->speed=1.5f; o->animator->startTime=.25f; o->animator->playOnStart=false; o->animator->loop=false; o->animator->rootMotion=RootMotionMode::Character; o->animator->cullInvisible=false; o->animator->gpuSkinning=false;
  std::string e; Json j=sceneToJson(E.world); std::string path=std::string(NX_TEST_TMP)+"/anim_scene.nxscene"; fs::create_directories(NX_TEST_TMP); CHECK(saveSceneFile(E.world,path,&e)); Env F; SceneLoadResult lr=loadSceneFile(F.world,path); CHECK(lr.ok); Object* q=nullptr; for(ObjectId i2:F.world.allIds()) if(F.world.find(i2)->name=="Hero") q=F.world.find(i2);
  CHECK(q&&q->animator&&*q->animator==*o->animator); CHECK(j.dump().find("\"Animator\"")!=std::string::npos);
}
static void testParallelMany(){
  std::printf("many characters (JobSystem)\n");
  // 12 characters, CPU skinning on half of them: serial and parallel evaluation must agree bit for bit
  auto run=[&](JobSystem* jobs,std::vector<float>& out){
    Env E; std::vector<ObjectId> ids; for(int i=0;i<12;i++){ ObjectId id=addAnimated(E,"RiggedSimple/glTF-Binary/RiggedSimple.glb",("H"+std::to_string(i)).c_str()); E.world.find(id)->animator->gpuSkinning=(i%2==0); E.world.find(id)->animator->startTime=.05f*(float)i; ids.push_back(id); }
    E.world.sync(); CHECK(E.am.waitIdle()); E.world.sync(); AnimationSystem sys(E.world,jobs); for(int f=0;f<30;f++){ sys.update(1.f/30); E.world.sync(); }
    CHECK(sys.stats.animators==12&&sys.stats.evaluated==12); for(ObjectId id:ids){ Animator* a=sys.animator(id); CHECK(a!=nullptr); if(!a) continue; out.push_back(a->time()); for(const Mat4& m:a->globals()) for(int k=0;k<16;k++) out.push_back(m.m[k]); } };
  std::vector<float> serial,par; run(nullptr,serial); JobSystem jobs(2); run(&jobs,par); CHECK(serial.size()==par.size()&&!serial.empty()); bool same=serial.size()==par.size(); for(size_t i=0;same&&i<serial.size();i++) if(serial[i]!=par[i]) same=false; CHECK(same);
}
int main(){ testSkinnedGpuAndCpu(); testParallelMany(); testPauseSpeedAndComponent(); testCulling(); testRootMotionTransform(); testRootMotionCharacter(); testSceneRoundTrip();
  if(fails){ std::printf("ANIMATION SYSTEM TESTS FAILED: %d\n",fails); return 1; } std::printf("ANIMATION SYSTEM TESTS PASSED\n"); return 0; }
