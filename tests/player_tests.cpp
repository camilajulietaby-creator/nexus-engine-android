// Stage 11 tests: Player component + PlayerRig driven through the Editor's Play mode (joystick, jump, look, 1st / 2nd / 3rd person cameras,
// wall collision, camera ray, Collider/Rigidbody removal, scene restore on Stop, scene file round trip). Host only, no GPU.
#include "MockDevice.h"
#include "../editor/Editor.h"
#include <filesystem>
using namespace nx; using namespace nx::editor;
namespace fs=std::filesystem;
int fails=0;
#ifndef NX_TEST_TMP
#define NX_TEST_TMP "."
#endif
static bool near(float a,float b,float e=1e-3f){ return std::fabs(a-b)<=e; }
static std::string tmpDir(const char* name){ fs::path p=fs::path(NX_TEST_TMP)/name; std::error_code ec; fs::remove_all(p,ec); fs::create_directories(p,ec); return p.generic_string(); }
struct Env {
  MockDevice dev; Renderer renderer{dev}; AssetManagerDesc d{false,false,4,{}}; AssetManager am{renderer,d}; Scene scene; World world{scene,renderer,am}; Editor ed{world};
  explicit Env(const char* name){ Log::instance().clear(); std::string e; CHECK(ed.openProject(tmpDir(name),&e)); ed.resizeViewport(800,600); }
  void settle(){ ed.update(); am.waitIdle(); ed.update(); }
  void run(int frames){ for(int i=0;i<frames;i++) ed.simulate(1.f/60); }
  Vec3 pos(ObjectId id){ return world.worldTransform(id).position; }
};
static Json v3(float x,float y,float z){ Json a=Json::array(); a.push(x); a.push(y); a.push(z); return a; }
static ObjectId box(Env& E,const char* name,Vec3 at,Vec3 size){
  ObjectId id=E.world.create(name); Object* o=E.world.find(id); o->mesh=MeshRendererC{}; o->collider=ColliderC{}; o->collider->shape=ColliderShape::Box; o->collider->size=size;
  E.world.setLocal(id,Transform{at,Quat{},{1,1,1}}); return id; }
static ObjectId makeHero(Env& E){
  std::string err; ObjectId hero=E.ed.createTestCharacter(&err); CHECK(hero!=0); if(!hero) return 0;
  E.settle(); E.world.setLocal(hero,Transform{{0,.05f,0},Quat{},{1,1,1}});
  CHECK(E.world.addComponent(hero,"Player")); E.settle(); return hero; }

static void testMoveJumpCameras(){
  std::printf("player: move, jump, cameras, walls\n");
  Env E("pl_move"); Editor& ed=E.ed; World& w=E.world;
  box(E,"Floor",{0,-.5f,0},{60,1,60}); ObjectId wall=box(E,"Wall",{0,2,10},{10,4,1}); ObjectId back=box(E,"Back",{0,2,-3},{10,4,1}); (void)wall; (void)back;
  ObjectId hero=makeHero(E); if(!hero) return;
  w.addComponent(hero,"Collider"); w.addComponent(hero,"Rigidbody");                                                       // must be removed for the Play session
  CHECK(!ed.playerActive()); CHECK(ed.play()); CHECK(ed.playerActive()); CHECK(!w.hasComponent(hero,"Collider")&&!w.hasComponent(hero,"Rigidbody"));
  { Json st=ed.panel("status"); CHECK(st["playing"].asBool()&&st["player"].asBool()&&st["playerCamera"].asString()=="third"); }   // the iPhone UI reads these two keys from the status panel
  E.run(30); CHECK(near(E.pos(hero).x,0,.05f)&&near(E.pos(hero).z,0,.05f)); CHECK(ed.playerJson()["grounded"].asBool());
  // third person: behind the player (player faces +Z, the camera sits at -Z) and pulled in by the wall behind it
  Camera c=ed.viewCamera(); CHECK(c.position.z<E.pos(hero).z&&c.position.z>-2.5f); CHECK(c.forward().z>.5f);
  // walk forward at full stick: ~4 m/s, never through the wall at z=10 (face at 9.5)
  ed.playerMove(0,1); E.run(60); float z1=E.pos(hero).z; CHECK(z1>2.5f&&z1<5.5f); CHECK(near(ed.playerJson()["speed"].asNumber(),4.f,.6f));
  { auto* an=ed.animationSystem().animator(hero); CHECK(an&&an->getFloat("Speed")>1.f&&an->getBool("Grounded")); }
  E.run(300); CHECK(E.pos(hero).z<=9.5f); CHECK(E.pos(hero).z>7.f);
  ed.playerMove(0,0); E.run(10); float zs=E.pos(hero).z; E.run(10); CHECK(near(E.pos(hero).z,zs,.01f));
  // jump
  float y0=E.pos(hero).y, peak=y0; ed.playerJump(); for(int i=0;i<60;i++){ E.run(1); peak=std::max(peak,E.pos(hero).y); } CHECK(peak>y0+.6f); E.run(120); CHECK(near(E.pos(hero).y,y0,.1f)&&ed.playerJson()["grounded"].asBool());
  // look: drag right turns the camera to the right (yaw decreases)
  float yaw0=ed.viewCamera().yaw; ed.playerLook(100,0); CHECK(ed.viewCamera().yaw<yaw0-.3f);
  // camera modes: third -> first -> second -> third
  CHECK(ed.playerSetCamera("next")); CHECK(ed.playerJson()["camera"].asString()=="first"); E.run(2);
  { Camera f=ed.viewCamera(); CHECK(f.position.y>E.pos(hero).y+.5f&&f.position.y<E.pos(hero).y+3.f); CHECK(!w.find(hero)->visible); }
  CHECK(ed.playerSetCamera("next")); E.run(2); CHECK(ed.playerJson()["camera"].asString()=="second");
  { Camera s=ed.viewCamera(); Vec3 p=E.pos(hero); Vec3 f=w.worldTransform(hero).rotation.rotate({0,0,1}); CHECK(dot(s.position-p,f)>.1f); CHECK(dot(s.forward(),f)<-.5f); CHECK(w.find(hero)->visible); }
  // second person = tank controls: stick X turns the body, stick Y walks along the facing
  float h0=ed.playerJson()["active"].asBool()?w.worldTransform(hero).rotation.rotate({0,0,1}).x:0; ed.playerMove(1,0); E.run(30); CHECK(std::fabs(w.worldTransform(hero).rotation.rotate({0,0,1}).x-h0)>.2f); ed.playerMove(0,0);
  CHECK(ed.playerSetCamera("third")); CHECK(!ed.playerSetCamera("bogus")); CHECK(ed.playerJson()["camera"].asString()=="third");
  ed.stop(); CHECK(!ed.playerActive()); CHECK(near(E.pos(hero).z,0,.01f)&&near(E.pos(hero).y,.05f,.01f)); CHECK(w.hasComponent(hero,"Collider")&&w.hasComponent(hero,"Rigidbody")&&w.find(hero)->visible);
}
static void testOriginAtCentre(){
  std::printf("player: model origin in the middle of the body\n");
  Env E("pl_origin"); Editor& ed=E.ed; World& w=E.world; box(E,"Floor",{0,-.5f,0},{40,1,40});
  ObjectId hero=w.create("Hero"); w.find(hero)->mesh=MeshRendererC{}; w.setLocal(hero,Transform{{0,1.2f,0},Quat{},{1,1.8f,1}}); CHECK(w.addComponent(hero,"Player"));   // cube: origin at its centre, 1.8 m tall, floor top at y=0
  CHECK(ed.play()); E.run(120); CHECK(ed.playerJson()["grounded"].asBool());
  CHECK(near(ed.playerJson()["position"].at(1).asFloat(),0.f,.08f));                  // capsule feet on the floor
  CHECK(near(E.pos(hero).y,.9f,.1f));                                                   // the object (its centre) is half a body above the feet
  ed.playerMove(0,1); E.run(60); CHECK(near(E.pos(hero).y,.9f,.1f)&&E.pos(hero).z!=0.f); ed.stop(); CHECK(near(E.pos(hero).y,1.2f,.01f));
}
static void testAutoColliders(){
  std::printf("player: automatic colliders on scenery\n");
  Env E("pl_auto"); Editor& ed=E.ed; World& w=E.world;
  ObjectId slab=w.create("Slab"); { Object* o=w.find(slab); o->mesh=MeshRendererC{}; } w.setLocal(slab,Transform{{0,-.5f,0},Quat{},{30,1,30}});     // visible mesh, NO collider
  ObjectId hero=makeHero(E); if(!hero) return; w.setLocal(hero,Transform{{0,.6f,0},Quat{},{1,1,1}});
  CHECK(ed.play()); E.run(120); { float fy=ed.playerJson()["position"].at(1).asFloat(); CHECK(fy>-.05f&&fy<.3f&&ed.playerJson()["grounded"].asBool()); } ed.stop();        // stands on the slab
  CHECK(!w.hasComponent(slab,"Collider")); CHECK(near(E.pos(hero).y,.6f,.01f));                                                          // the temporary collider is gone after Stop
  CHECK(w.setProperty(hero,"Player","autoColliders",Json("off"))); CHECK(ed.play()); E.run(120); CHECK(E.pos(hero).y<-2.f); ed.stop();   // off: falls through
  CHECK(w.setProperty(hero,"Player","autoColliders",Json("mesh"))); CHECK(ed.play()); E.run(120); CHECK(ed.playerJson()["position"].at(1).asFloat()>-.05f); ed.stop();
  CHECK(!w.setProperty(hero,"Player","autoColliders",Json("bogus")));
}
static void testFitCollider(){
  std::printf("player: collider fitted to the model\n");
  Env E("pl_fit"); Editor& ed=E.ed; ObjectId hero=makeHero(E); if(!hero) return;
  CHECK(ed.addComponent(hero,"Collider")); Json sz=E.world.getProperty(hero,"Collider","size"); CHECK(sz.isArray()&&sz.at(1).asFloat()>1.f);       // 'Add component > Collider' fits the box to the model
  CHECK(E.world.setProperty(hero,"Collider","size",v3(1.f,1.f,1.f)));
  CHECK(ed.fitCollider(hero)); sz=E.world.getProperty(hero,"Collider","size"); CHECK(sz.at(1).asFloat()>1.f); CHECK(ed.undo()); sz=E.world.getProperty(hero,"Collider","size"); CHECK(near(sz.at(1).asFloat(),1.f));
  CHECK(E.world.setProperty(hero,"Collider","shape",Json("mesh"))); std::string err; CHECK(!ed.fitCollider(hero,&err)&&!err.empty());
  ObjectId none=E.world.create("Empty"); CHECK(!ed.fitCollider(none,&err));
}
static void testNoPlayerAndInput(){
  std::printf("player: no Player object, bad input\n");
  Env E("pl_none"); Editor& ed=E.ed; box(E,"Floor",{0,-.5f,0},{20,1,20});
  CHECK(ed.play()); CHECK(!ed.playerActive()); CHECK(!ed.panel("status")["player"].asBool()); ed.playerMove(1,1); ed.playerJump(); ed.playerLook(5,5); CHECK(!ed.playerSetCamera("next")); E.run(5); ed.stop();
  ObjectId h=E.world.create("H"); E.world.addComponent(h,"Player"); E.world.setLocal(h,Transform{{0,.05f,0},Quat{},{1,1,1}}); E.world.find(h)->mesh=MeshRendererC{};
  CHECK(ed.play()); CHECK(ed.playerActive()); ed.playerMove(NAN,INFINITY); E.run(10); CHECK(std::isfinite(E.pos(h).x)&&std::isfinite(E.pos(h).z)); ed.playerLook(NAN,1); ed.playerZoom(0.f); ed.playerZoom(-1.f); E.run(3);
  CHECK(std::isfinite(ed.viewCamera().position.x)); ed.stop(); CHECK(!ed.playerActive());
  CHECK(ed.perform("player.camera",Json::object()).isObject());
}
static void testSceneFile(){
  std::printf("player: scene file round trip\n");
  Env E("pl_scene"); Editor& ed=E.ed; ObjectId h=E.world.create("Hero"); CHECK(E.world.addComponent(h,"Player"));
  CHECK(E.world.setProperty(h,"Player","walkSpeed",Json(2.5)));CHECK(E.world.setProperty(h,"Player","camera",Json("first"))); CHECK(E.world.setProperty(h,"Player","hideBodyInFirstPerson",Json(false)));
  CHECK(!E.world.setProperty(h,"Player","camera",Json("bogus")));
  std::string err; CHECK(ed.saveScene("Scenes/p.nxscene",&err)); ed.newScene(); CHECK(E.world.objectCount()==0); SceneLoadResult r=ed.loadScene("Scenes/p.nxscene"); CHECK(r.ok);
  ObjectId id=0; for(ObjectId i:E.world.allIds()) id=i; CHECK(id&&E.world.hasComponent(id,"Player"));
  CHECK(near(E.world.getProperty(id,"Player","walkSpeed").asFloat(),2.5f)&&E.world.getProperty(id,"Player","camera").asString()=="first"&&!E.world.getProperty(id,"Player","hideBodyInFirstPerson").asBool());
  CHECK(ed.removeComponent(id,"Player")&&!E.world.hasComponent(id,"Player")); CHECK(ed.undo()&&E.world.hasComponent(id,"Player"));
}
int main(){ testMoveJumpCameras(); testOriginAtCentre(); testAutoColliders(); testFitCollider(); testNoPlayerAndInput(); testSceneFile(); std::printf(fails?"%d FAILED\n":"all player tests passed\n",fails); return fails?1:0; }
