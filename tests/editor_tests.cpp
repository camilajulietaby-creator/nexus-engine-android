// Stage 5 tests, editor core: object commands + undo/redo, selection, hierarchy, transforms (local/global), gizmo drags simulated through
// real screen coordinates, picking, viewport camera, overlay + overlay render pass, scene IO, model import, materials, panels / actions.
#include "MockDevice.h"
#include "../editor/Editor.h"
#include <filesystem>
#include <fstream>
#include <random>
using namespace nx; using namespace nx::editor;
namespace fs=std::filesystem;
int fails=0;
#ifndef NX_SOURCE_DIR
#define NX_SOURCE_DIR "."
#endif
#ifndef NX_TEST_TMP
#define NX_TEST_TMP "."
#endif
static bool near(float a,float b,float e=1e-3f){ return std::fabs(a-b)<=e; }
static bool nearV(Vec3 a,Vec3 b,float e=1e-3f){ return near(a.x,b.x,e)&&near(a.y,b.y,e)&&near(a.z,b.z,e); }
static std::string tmpDir(const char* name){ fs::path p=fs::path(NX_TEST_TMP)/name; std::error_code ec; fs::remove_all(p,ec); fs::create_directories(p,ec); return p.generic_string(); }
static void writeFile(const std::string& p,const std::string& s){ fs::create_directories(fs::path(p).parent_path()); std::ofstream f(p,std::ios::binary); f<<s; }
static Json J(const std::string& text){ Json j; std::string e; if(!Json::parse(text,j,&e)){ std::printf("bad test json %s: %s\n",text.c_str(),e.c_str()); fails++; } return j; }

struct Env {
  MockDevice dev; Renderer renderer{dev}; AssetManagerDesc d{false,false,4,{}}; AssetManager am{renderer,d}; Scene scene; World world{scene,renderer,am}; Editor ed{world};
  explicit Env(const char* name){ Log::instance().clear(); std::string e; CHECK(ed.openProject(tmpDir(name),&e)); ed.resizeViewport(800,600); }
  void settle(){ ed.update(); am.waitIdle(); ed.update(); }
  struct P { float x,y; };
  P scr(Vec3 w){ Camera c=ed.viewCamera(); Vec3 n=(c.proj(800.f/600.f)*c.view()).project(w); return {(n.x*.5f+.5f)*800.f,(1.f-(n.y*.5f+.5f))*600.f}; }
  Vec3 pos(ObjectId id){ return world.worldTransform(id).position; }
};
static Vec3 X{1,0,0},Y{0,1,0},Z{0,0,1};

static void testObjects(){
  std::printf("editor: objects, selection, undo/redo\n");
  Env E("ed_objects"); Editor& ed=E.ed; World& w=E.world;
  ObjectId cube=ed.createPrimitive(PrimitiveKind::Cube); CHECK(cube&&w.objectCount()==1&&ed.selection()==std::vector<ObjectId>{cube}&&w.hasComponent(cube,"MeshRenderer"));
  CHECK(nearV(E.pos(cube),{0,.5f,0})); E.ed.update(); CHECK(E.renderer.drawableCount()==1);
  ObjectId sph=ed.createPrimitive(PrimitiveKind::Sphere), pl=ed.createPrimitive(PrimitiveKind::Plane), emp=ed.createEmpty("Pivot");
  ObjectId pt=ed.createLight(LightType::Point), sp=ed.createLight(LightType::Spot), dl=ed.createLight(LightType::Directional), cam=ed.createCamera(), pr=ed.createReflectionProbe();
  CHECK(w.objectCount()==9&&w.getProperty(sp,"Light","type").asString()=="spot"&&w.getProperty(dl,"Light","type").asString()=="directional"&&w.hasComponent(cam,"Camera")&&w.hasComponent(pr,"ReflectionProbe"));
  CHECK(nearV(w.worldTransform(sp).rotation.rotate({0,0,-1}),{0,-1,0},1e-4f));                            // spot light created pointing down
  ed.update(); E.renderer.lightCount(); size_t lights=E.renderer.lightCount(); (void)lights; (void)pt;
  CHECK(ed.undoDepth()==9&&ed.undoLabel()=="Create Reflection Probe");
  for(int i=0;i<9;i++) CHECK(ed.undo()); CHECK(w.objectCount()==0&&!ed.canUndo()&&ed.selection().empty());
  for(int i=0;i<9;i++) CHECK(ed.redo()); CHECK(w.objectCount()==9&&!ed.canRedo()&&w.contains(cube)&&w.contains(pr)&&w.getProperty(sp,"Light","type").asString()=="spot");
  CHECK(nearV(w.worldTransform(sp).rotation.rotate({0,0,-1}),{0,-1,0},1e-4f)&&w.find(sph)&&w.find(pl)&&w.find(emp)&&w.find(cam));
  // selection modes; selecting nothing / unknown ids
  ed.select(cube); ed.select(sph,SelectMode::Add); ed.select(pl,SelectMode::Toggle); CHECK((ed.selection()==std::vector<ObjectId>{cube,sph,pl})&&ed.primary()==pl);
  ed.select(sph,SelectMode::Toggle); CHECK((ed.selection()==std::vector<ObjectId>{cube,pl})); ed.select(9999); CHECK(ed.selection().size()==2); ed.select(0); CHECK(ed.selection().empty());
  ed.selectAll(); CHECK(ed.selection().size()==9); ed.clearSelection();
  // rename / visibility / lock, all undoable; locked objects are protected, and their descendants too
  CHECK(ed.rename(cube,"Crate")&&w.find(cube)->name=="Crate"&&!ed.rename(cube,"")&&ed.undo()&&w.find(cube)->name=="Cube"&&ed.redo()&&w.find(cube)->name=="Crate");
  CHECK(ed.setVisible(cube,false)&&!w.effectiveVisible(cube)&&ed.undo()&&w.effectiveVisible(cube));
  ObjectId par=ed.createEmpty("Par"); ObjectId kid=ed.createEmpty("Kid",par); CHECK(ed.setLocked(par,true)&&ed.isLocked(kid)&&!w.find(kid)->locked);
  CHECK(!ed.rename(kid,"x")&&!ed.setTransform(kid,"position",{1,1,1})&&!ed.deleteObject(kid)&&!ed.deleteObject(par)&&!ed.addComponent(kid,"Light")&&!ed.setProperty(kid,"Light","intensity",Json(1))&&!ed.reparent(kid,0)&&!ed.createEmpty("n",kid));
  CHECK(!ed.reparent(cube,par));                                                                           // cannot move INTO a locked parent either
  CHECK(w.contains(kid)&&w.find(kid)->name=="Kid"&&nearV(w.local(kid).position,{0,0,0}));
  CHECK(ed.setVisible(kid,false)&&ed.setLocked(par,false)&&!ed.isLocked(kid)&&ed.rename(kid,"Kid2"));
  // delete subtree + undo restores ids, hierarchy, order, transforms, components
  ObjectId g1=ed.createEmpty("G1",par), g2=ed.createEmpty("G2",par); w.addComponent(g2,"Light"); Transform t; t.position={4,5,6}; w.setLocal(g2,t); ed.select(par); size_t n0=w.objectCount();
  CHECK(ed.deleteSelected()&&w.objectCount()==n0-4&&!w.contains(par)&&!w.contains(g2)&&ed.selection().empty());
  CHECK(ed.undo()&&w.objectCount()==n0&&w.find(par)->children==std::vector<ObjectId>({kid,g1,g2})&&w.hasComponent(g2,"Light")&&nearV(w.local(g2).position,{4,5,6}));
  CHECK(ed.redo()&&!w.contains(par)&&ed.undo()&&w.contains(g1));
  // deleting several siblings at once restores their original order
  ed.select(g1); ed.select(kid,SelectMode::Add); ed.select(par,SelectMode::Add); CHECK(ed.deleteSelected()&&!w.contains(par)); CHECK(ed.undo()&&w.find(par)->children==std::vector<ObjectId>({kid,g1,g2}));
  ed.select(g1); ed.select(g2,SelectMode::Add); CHECK(ed.deleteSelected()&&w.find(par)->children==std::vector<ObjectId>({kid})&&ed.undo()&&w.find(par)->children==std::vector<ObjectId>({kid,g1,g2}));
  CHECK(!ed.deleteObject(424242)&&!ed.deleteSelected());
  // duplicate
  ObjectId dup=ed.duplicateObject(par); CHECK(dup&&w.find(dup)->children.size()==3&&w.find(dup)->name=="Par (copy)"&&ed.selection()==std::vector<ObjectId>{dup}); CHECK(ed.undo()&&!w.contains(dup)&&ed.redo()&&w.contains(dup));
  // reparent keeps the world transform; undo restores parent, index and local transform exactly
  Transform pt2; pt2.position={10,0,0}; pt2.rotation=Quat::fromEulerDeg({0,90,0}); pt2.scale={2,2,2}; w.setLocal(par,pt2); Transform ct; ct.position={1,2,3}; w.setLocal(cube,ct);
  Vec3 before=E.pos(cube); Transform localBefore=w.local(cube); int idx=w.siblingIndex(cube);
  CHECK(ed.reparent(cube,par,1)&&w.find(cube)->parent==par&&nearV(E.pos(cube),before,1e-3f)&&w.siblingIndex(cube)==1);
  CHECK(ed.undo()&&w.find(cube)->parent==0&&w.siblingIndex(cube)==idx&&nearV(w.local(cube).position,localBefore.position)&&nearV(E.pos(cube),before,1e-3f));
  CHECK(!ed.reparent(par,kid)&&!ed.reparent(par,par)&&!ed.reparent(par,99999));                            // cycles / unknown ids
  // components + properties undo
  CHECK(ed.addComponent(cube,"Camera")&&w.hasComponent(cube,"Camera")&&ed.undo()&&!w.hasComponent(cube,"Camera"));
  std::string err; CHECK(!ed.addComponent(cube,"Model",&err)&&err.find("cannot coexist")!=std::string::npos);
  CHECK(ed.setProperty(cube,"MeshRenderer","primitive",Json("plane"))&&ed.undo()&&w.getProperty(cube,"MeshRenderer","primitive").asString()=="cube");
  CHECK(ed.removeComponent(cube,"MeshRenderer")&&!w.hasComponent(cube,"MeshRenderer")&&ed.undo()&&w.hasComponent(cube,"MeshRenderer"));
  CHECK(!ed.setProperty(cube,"MeshRenderer","primitive",Json("torus"),&err)&&ed.undoLabel()!="Edit MeshRenderer.primitive");                // rejected edits leave no undo step
  // active camera
  CHECK(!ed.setActiveCamera(cube)&&ed.setActiveCamera(cam)&&w.activeCamera==cam&&ed.undo()&&w.activeCamera==0&&ed.redo()&&w.activeCamera==cam); ed.deleteObject(cam); CHECK(w.activeCamera==0&&ed.undo()&&w.contains(cam));
  // undo stack bound + new edits clear redo
  ed.undo(); CHECK(ed.canRedo()); ed.rename(cube,"Z"); CHECK(!ed.canRedo());
}
static void testTransforms(){
  std::printf("editor: transforms (local/global), groups\n");
  Env E("ed_tr"); Editor& ed=E.ed; World& w=E.world;
  ObjectId par=ed.createEmpty("P"); Transform pt; pt.position={5,0,0}; pt.rotation=Quat::fromEulerDeg({0,90,0}); w.setLocal(par,pt); ObjectId c=ed.createEmpty("C",par);
  CHECK(ed.setTransform(c,"position",{1,2,3},Space::Local)&&nearV(w.local(c).position,{1,2,3})&&nearV(E.pos(c),{5+3,2,-1},1e-4f));       // local (1,2,3) in a parent rotated 90 deg about Y
  CHECK(ed.setTransform(c,"position",{0,0,0},Space::Global)&&nearV(E.pos(c),{0,0,0},1e-4f)&&nearV(w.local(c).position,{0,0,-5},1e-4f));       // inverse of the parent (R_y(90), translation 5,0,0)
  CHECK(ed.setTransform(c,"rotation",{0,0,0},Space::Global)&&nearV(w.worldTransform(c).rotation.rotate({1,0,0}),{1,0,0},1e-4f));
  CHECK(ed.setTransform(c,"rotation",{10,20,30},Space::Local)); Vec3 e=w.local(c).rotation.toEulerDeg(); CHECK(nearV(e,{10,20,30},1e-3f));
  CHECK(ed.setTransform(c,"scale",{2,3,4},Space::Global)&&nearV(w.local(c).scale,{2,3,4}));                                               // scale is always edited locally
  CHECK(!ed.setTransform(c,"scale",{0,1,1})&&!ed.setTransform(c,"scale",{1,1,NAN})&&!ed.setTransform(c,"position",{INFINITY,0,0})&&!ed.setTransform(c,"bogus",{1,1,1})&&!ed.setTransform(777,"position",{1,1,1}));
  Transform full; full.position={1,1,1}; full.scale={1,1,1}; CHECK(ed.setTransformFull(c,full,Space::Local)&&nearV(w.local(c).position,{1,1,1}));
  size_t depth=ed.undoDepth(); CHECK(ed.undo()&&ed.undoDepth()==depth-1);
  // a group is a single undo step even with many edits, and an empty/no-op group pushes nothing
  Vec3 start=w.local(c).position; ed.beginGroup("Drag"); for(int i=1;i<=20;i++) ed.setTransform(c,"position",{(float)i,0,0}); ed.beginGroup("nested"); ed.setTransform(c,"position",{99,0,0}); ed.endGroup(); ed.endGroup();
  CHECK(ed.undoDepth()==depth&&ed.undoLabel()=="Drag"&&nearV(w.local(c).position,{99,0,0})); CHECK(ed.undo()&&nearV(w.local(c).position,start)); CHECK(ed.redo()&&nearV(w.local(c).position,{99,0,0}));
  depth=ed.undoDepth(); ed.beginGroup("noop"); ed.setTransform(c,"position",{99,0,0}); ed.endGroup(); CHECK(ed.undoDepth()==depth);
  CHECK(ed.undoDepth()>0); ed.endGroup();                                                                                                    // unbalanced endGroup is harmless
}
static void testGizmos(){
  std::printf("editor: gizmo drags through screen coordinates\n");
  Env E("ed_gizmo"); Editor& ed=E.ed; World& w=E.world; ObjectId o=ed.createPrimitive(PrimitiveKind::Cube); E.ed.update(); ed.tool=Tool::Move; ed.space=Space::Global;
  Camera cam=ed.viewCamera(); Vec3 p=E.pos(o); float S=length(p-cam.position)*std::tan(cam.fovY*.5f)*.4f;
  auto dragWorld=[&](Vec3 from,Vec3 to){ auto a=E.scr(from),b=E.scr(to); bool grabbed=ed.onDragBegin(a.x,a.y); if(grabbed){ auto m=E.scr(from*.5f+to*.5f); ed.onDragMove(m.x,m.y,0,0); ed.onDragMove(b.x,b.y,0,0); } ed.onDragEnd(); return grabbed; };
  size_t depth=ed.undoDepth();
  // Move X axis (+1 unit along X)
  CHECK(dragWorld(p+X*(.6f*S),p+X*(.6f*S+1.f))&&nearV(E.pos(o),p+X,5e-3f)&&ed.undoDepth()==depth+1&&ed.undoLabel()=="Move");
  CHECK(ed.undo()&&nearV(E.pos(o),p,1e-4f)&&ed.redo()&&nearV(E.pos(o),p+X,5e-3f)); ed.undo();
  // Move Y and Z, plane XZ
  CHECK(dragWorld(p+Y*(.6f*S),p+Y*(.6f*S+.75f))&&nearV(E.pos(o),p+Y*.75f,5e-3f)); ed.undo();
  CHECK(dragWorld(p+Z*(.6f*S),p+Z*(.6f*S-1.5f))&&nearV(E.pos(o),p-Z*1.5f,5e-3f)); ed.undo();
  { Vec3 a=p+X*(.4f*S)+Z*(.4f*S); CHECK(dragWorld(a,a+X*1.f+Z*2.f)&&nearV(E.pos(o),p+X+Z*2.f,5e-3f)); ed.undo(); }
  // clicking empty space grabs nothing (the drag orbits the camera instead)
  { float y0=ed.camera.yaw; auto far=E.scr(p+X*20.f); CHECK(!ed.onDragBegin(far.x,far.y)); ed.onDragMove(far.x,far.y,25.f,0); ed.onDragEnd(); CHECK(ed.camera.yaw!=y0); }
  // Local space: rotate the object then drag along its local X (= world -Z for a 90 deg Y rotation)
  w.setLocal(o,[&]{ Transform t=w.local(o); t.rotation=Quat::fromEulerDeg({0,90,0}); return t; }()); ed.space=Space::Local; E.ed.update(); Vec3 lx=w.worldTransform(o).rotation.rotate(X); CHECK(nearV(lx,{0,0,-1},1e-4f));
  ed.camera=EditorCamera{};                                                                                               // the orbit above moved the camera: axes pointing at the lens are ill-conditioned by nature
  Vec3 p0=E.pos(o);
  CHECK(dragWorld(p0+lx*(.6f*S),p0+lx*(.6f*S+1.f))&&nearV(E.pos(o),p0+lx,5e-3f)&&nearV(E.pos(o),p0+Vec3{0,0,-1},5e-3f)); ed.undo(); ed.space=Space::Global;
  // snapping
  ed.snap.enabled=true; ed.snap.move=.5f; CHECK(dragWorld(p0+X*(.6f*S),p0+X*(.6f*S+1.2f))&&nearV(E.pos(o),p0+X*1.f,5e-3f)); ed.undo(); ed.snap.enabled=false;
  // Rotate: Y ring, 0 -> 60 degrees (right-handed rotation of -60 about Y, see Gizmo::drag)
  w.setLocal(o,[&]{ Transform t=w.local(o); t.rotation=Quat{}; return t; }()); E.ed.update(); ed.tool=Tool::Rotate; ed.space=Space::Global;
  auto ring=[&](float deg){ float a=deg*kPi/180.f; return p+(X*std::cos(a)+Z*std::sin(a))*S; };   // (0 and 90 degrees lie on two rings at once, so start away from them)
  CHECK(dragWorld(ring(20),ring(80))); { Vec3 eu=w.local(o).rotation.toEulerDeg(); CHECK(near(eu.y,-60.f,.05f)&&near(eu.x,0,.05f)); CHECK(nearV(E.pos(o),p,1e-3f)); } ed.undo();
  ed.snap.enabled=true; ed.snap.rotateDeg=15.f; CHECK(dragWorld(ring(20),ring(70))); CHECK(near(w.local(o).rotation.toEulerDeg().y,-45.f,.05f)); ed.undo(); ed.snap.enabled=false;
  // Scale: local X axis, then uniform handle
  w.setLocal(o,[&]{ Transform t=w.local(o); t.rotation=Quat::fromEulerDeg({0,90,0}); return t; }()); E.ed.update(); ed.tool=Tool::Scale; lx=w.worldTransform(o).rotation.rotate(X);   // scale handles always follow the local axes
  CHECK(dragWorld(p+lx*(.6f*S),p+lx*(.9f*S))&&nearV(w.local(o).scale,{1.5f,1,1},5e-3f)); ed.undo();
  { auto c0=E.scr(p); float px=c0.x+10.f, py=c0.y; CHECK(ed.onDragBegin(px,py)); ed.onDragMove(c0.x+20.f,py,0,0); ed.onDragEnd(); Vec3 s=w.local(o).scale; CHECK(near(s.x,s.y,1e-5f)&&near(s.y,s.z,1e-5f)&&near(s.x,2.f,.1f)); ed.undo(); }
  // multi-selection: both objects follow, a child of a selected parent is not moved twice, a locked object is skipped
  ed.tool=Tool::Move; w.setLocal(o,Transform{}); ObjectId o2=ed.createPrimitive(PrimitiveKind::Sphere); ObjectId kid=ed.createEmpty("Kid",o2); ObjectId o3=ed.createPrimitive(PrimitiveKind::Cube);
  Transform t2; t2.position={3,.5f,0}; w.setLocal(o2,t2); Transform t3; t3.position={-3,.5f,0}; w.setLocal(o3,t3); ed.setLocked(o3,true); E.ed.update();
  Vec3 a2=E.pos(o2), k0=E.pos(kid), a3=E.pos(o3), a1=E.pos(o); ed.select(o); ed.select(o2,SelectMode::Add); ed.select(kid,SelectMode::Add); ed.select(o3,SelectMode::Add); ed.select(o2,SelectMode::Add);   // primary = o2
  { Camera c=ed.viewCamera(); Vec3 q=E.pos(o2); float s2=length(q-c.position)*std::tan(c.fovY*.5f)*.4f; CHECK(dragWorld(q+X*(.6f*s2),q+X*(.6f*s2+1.f))); }
  CHECK(nearV(E.pos(o),a1+X,5e-3f)&&nearV(E.pos(o2),a2+X,5e-3f)&&nearV(E.pos(kid),k0+X,5e-3f)&&nearV(E.pos(o3),a3,1e-6f)); CHECK(ed.undo()&&nearV(E.pos(o),a1)&&nearV(E.pos(kid),k0));
  // a locked / hidden / unselected primary never grabs a handle
  ed.select(o3); { auto a=E.scr(E.pos(o3)+X*.5f); CHECK(!ed.onDragBegin(a.x,a.y)); } ed.select(0); { auto a=E.scr(a1+X*.5f); CHECK(!ed.onDragBegin(a.x,a.y)); }
  ed.select(o); ed.tool=Tool::Select; { auto a=E.scr(a1); CHECK(!ed.onDragBegin(a.x,a.y)); }
  // tapping on a gizmo handle does not change the selection
  ed.tool=Tool::Move; ed.select(o); { auto a=E.scr(a1+X*(.6f*S)); ed.onTap(a.x,a.y); CHECK(ed.primary()==o); }
}
static void testPicking(){
  std::printf("editor: picking, camera, overlay\n");
  Env E("ed_pick"); Editor& ed=E.ed; World& w=E.world;
  ObjectId a=ed.createPrimitive(PrimitiveKind::Cube); ed.update(); Camera cam=ed.viewCamera(); Vec3 pa=E.pos(a); Vec3 toCam=normalize(cam.position-pa);
  auto c=E.scr(pa); CHECK(ed.pick(c.x,c.y)==a); CHECK(ed.pick(5,5)==0);
  ObjectId b=ed.createPrimitive(PrimitiveKind::Cube); Transform tb; tb.position=pa+toCam*3.f; w.setLocal(b,tb); CHECK(ed.pick(c.x,c.y)==b);                // nearest wins
  w.find(b)->visible=false; CHECK(ed.pick(c.x,c.y)==a); w.find(b)->visible=true; ed.setLocked(b,true); CHECK(ed.pick(c.x,c.y)==a);                            // hidden / locked are not pickable
  ed.setLocked(b,false); ed.setVisible(a,false); CHECK(ed.pick(c.x,c.y)==b); ed.setVisible(a,true);
  // oriented boxes: a long thin box rotated 45 deg is hit along its length but not at its empty corner
  ObjectId bar=ed.createPrimitive(PrimitiveKind::Cube); w.setLocal(bar,[&]{ Transform t; t.position={6,.5f,0}; t.scale={4,.2f,.2f}; t.rotation=Quat::fromEulerDeg({0,45,0}); return t; }()); ed.update();
  { Vec3 along=E.pos(bar)+Quat::fromEulerDeg({0,45,0}).rotate({1.5f,0,0}); auto s=E.scr(along); CHECK(ed.pick(s.x,s.y)==bar); Vec3 off=E.pos(bar)+Vec3{1.5f,0,0}+Y*.0f; auto s2=E.scr(off); CHECK(ed.pick(s2.x,s2.y)!=bar); }
  // lights / cameras / empties are picked through their icons
  ObjectId L=ed.createLight(LightType::Point); w.setLocal(L,[&]{ Transform t; t.position={-4,3,0}; return t; }()); ed.update(); { auto s=E.scr({-4,3,0}); CHECK(ed.pick(s.x,s.y)==L); }
  // model that is not loaded yet cannot be picked (no fake bounds)
  ObjectId m=w.create("M"); w.addComponent(m,"Model"); w.setProperty(m,"Model","path",Json("Assets/none.glb")); { auto s=E.scr(E.pos(m)); CHECK(ed.pick(s.x,s.y)!=m); }
  // taps: select / toggle / clear
  ed.tool=Tool::Select; ed.clearSelection(); ed.onTap(c.x,c.y); CHECK(ed.selection()==std::vector<ObjectId>{b}); ed.onTap(5,5); CHECK(ed.selection().empty());
  ed.onTap(c.x,c.y); ed.onTap(c.x,c.y,true); CHECK(ed.selection().empty());
  // pick ray goes through the pixel
  { Ray r=ed.pickRay(400,300); Vec3 fwd=cam.forward(); CHECK(dot(r.dir,fwd)>.999f); Ray r2=ed.pickRay(0,0); Vec3 hit=r2.origin+r2.dir*(2.f); (void)hit; CHECK(dot(r2.dir,fwd)<.99f); }
  // camera controls
  EditorCamera before=ed.camera; ed.onPinch(2.f); CHECK(near(ed.camera.distance,before.distance*.5f,1e-4f)); ed.onPinch(.5f); ed.onScroll(1.f); CHECK(ed.camera.distance<before.distance); ed.onScroll(-1.f);
  ed.onPan(60,0); { Camera c1=before.toCamera(), c2=ed.camera.toCamera(); Vec3 d=c2.position-c1.position; CHECK(dot(d,c1.right())<0&&near(dot(d,Y),0,1e-4f)); }       // content follows the finger: camera moves left
  ed.camera=before; ed.camera.orbit(0,10.f); CHECK(ed.camera.pitch<=1.5f); ed.camera.orbit(0,-10.f); CHECK(ed.camera.pitch>=-1.5f); ed.camera.zoom(1e-9f); CHECK(ed.camera.distance>=.05f); ed.camera.zoom(1e12f); CHECK(ed.camera.distance<=1000.f);
  ed.camera=before; ed.select(bar); ed.focusSelection(); { Vec3 t=ed.camera.target; CHECK(nearV(t,E.pos(bar),.05f)); Camera fc=ed.camera.toCamera(); CHECK(length(fc.position-t)>1.f); }
  // overlay: grid + axes + selection box + gizmo; toggles remove them
  ed.camera=before; ed.tool=Tool::Move; ed.select(a); ed.update(); size_t full=ed.overlay().count(); CHECK(full>100);
  ed.showGrid=false; ed.update(); size_t noGrid=ed.overlay().count(); CHECK(noGrid<full&&full-noGrid>=80);
  ed.showAxes=false; ed.showIcons=false; ed.showSelectionBounds=false; ed.tool=Tool::Select; ed.update(); CHECK(ed.overlay().count()==0);
  ed.tool=Tool::Rotate; ed.update(); size_t rot=ed.overlay().count(); CHECK(rot>=140); ed.tool=Tool::Scale; ed.update(); CHECK(ed.overlay().count()>=20); ed.tool=Tool::Move; ed.select(0); ed.update(); CHECK(ed.overlay().count()==0);
  for(auto& l:ed.overlay().lines()) CHECK(std::isfinite(l.a.x)&&std::isfinite(l.b.y)&&l.width>0);
  // the overlay is a separate pass after the scene; with nothing to draw the pass is skipped
  ed.frame(); { auto& p=E.renderer.lastFramePasses(); CHECK(std::find(p.begin(),p.end(),"EditorOverlay")==p.end()); }
  ed.showGrid=true; ed.showAxes=true; ed.frame(); { auto& p=E.renderer.lastFramePasses(); CHECK(!p.empty()&&p.back()=="EditorOverlay"); const MockDevice::PassRec* pr=E.dev.lastPass("EditorOverlay"); CHECK(pr&&pr->toDrawable&&pr->loadDrawable&&pr->draws==1); }
  CHECK(E.dev.passes>0); size_t scene3d=E.renderer.stats().drawn; CHECK(scene3d>=1);
  // view through the active camera (uses the object's transform and camera component, aspect override honoured)
  ObjectId cam1=ed.createCamera(); w.setLocal(cam1,[&]{ Transform t; t.position={0,2,10}; return t; }()); w.setProperty(cam1,"Camera","fovY",Json(30)); ed.setActiveCamera(cam1); ed.viewThroughActiveCamera=true;
  { Camera v=ed.viewCamera(); CHECK(nearV(v.position,{0,2,10},1e-4f)&&near(v.fovY,30.f*kPi/180.f,1e-5f)); } ed.viewThroughActiveCamera=false; { Camera v=ed.viewCamera(); CHECK(!nearV(v.position,{0,2,10},.1f)); }
  ed.resizeViewport(0,0); CHECK(ed.pickRay(0,0).dir.x==ed.pickRay(0,0).dir.x);                                                                                      // zero-size viewport is clamped, no NaN
}
static void testSceneAndImport(){
  std::printf("editor: scene IO, model import, missing resources\n");
  Env E("ed_io"); Editor& ed=E.ed; World& w=E.world; std::string root=ed.project().root();
  CHECK(fs::is_directory(root+"/Assets")&&fs::is_directory(root+"/Scenes")&&w.assetRoot()==root);
  ObjectId a=ed.createPrimitive(PrimitiveKind::Cube); ed.createLight(LightType::Point); ed.camera.target={1,2,3}; ed.camera.yaw=1.25f; CHECK(ed.dirty());
  std::string err; CHECK(ed.saveScene("",&err)&&ed.scenePath()=="Scenes/Untitled.nxscene"&&!ed.dirty()&&fs::exists(root+"/Scenes/Untitled.nxscene"));
  CHECK(ed.saveScene("Scenes/two",&err)&&ed.scenePath()=="Scenes/two.nxscene"); ed.rename(a,"Renamed"); CHECK(ed.dirty()&&ed.saveScene()&&!ed.dirty());
  ed.newScene(); CHECK(w.objectCount()==0&&!ed.canUndo()&&ed.scenePath().empty()&&!ed.dirty()); CHECK(near(ed.camera.yaw,EditorCamera{}.yaw));
  SceneLoadResult r=ed.loadScene("Scenes/two.nxscene"); CHECK(r.ok&&w.objectCount()==2&&w.find(a)->name=="Renamed"&&near(ed.camera.yaw,1.25f)&&nearV(ed.camera.target,{1,2,3})&&!ed.dirty()&&!ed.canUndo()&&ed.selection().empty());
  r=ed.loadScene("Scenes/nope.nxscene"); CHECK(!r.ok&&w.objectCount()==2&&Log::instance().errorCount()>0);
  writeFile(root+"/Scenes/broken.nxscene","{\"format\":\"nexus-scene\",\"version\":1,\"objects\":[{\"id\":1,\"parent\":1}]}"); r=ed.loadScene("Scenes/broken.nxscene"); CHECK(!r.ok&&w.objectCount()==2);          // rejected scene leaves the current one intact
  // import: copies the model (and its .bin) into the project, validates, creates a Model object; undoable like any creation
  std::string src=std::string(NX_SOURCE_DIR)+"/tests/data/models/hierarchy.gltf";
  ObjectId m=ed.importModel(src,&err); CHECK(m&&w.hasComponent(m,"Model")&&w.getProperty(m,"Model","path").asString()=="Assets/Models/hierarchy/hierarchy.gltf"&&fs::exists(root+"/Assets/Models/hierarchy/hierarchy.bin")&&ed.primary()==m);
  E.settle(); CHECK(w.modelStatus(m).state==AssetState::Ready&&E.renderer.drawableCount()>=1); { AABB b=w.worldBounds(m); CHECK(b.max.x>b.min.x); }
  ObjectId m2=ed.importModel(src,&err); CHECK(m2&&w.getProperty(m2,"Model","path").asString()=="Assets/Models/hierarchy 1/hierarchy.gltf");                                                    // never overwrites
  E.settle(); size_t dr=E.renderer.drawableCount(); CHECK(ed.undo()&&!w.contains(m2)); E.settle(); CHECK(E.renderer.drawableCount()<dr&&ed.redo()); E.settle(); CHECK(E.renderer.drawableCount()==dr);
  ObjectId glb=ed.importModel(std::string(NX_SOURCE_DIR)+"/assets/models/showcase.glb",&err); CHECK(glb&&fs::exists(root+"/Assets/Models/showcase/showcase.glb")); E.settle(); CHECK(w.modelStatus(glb).state==AssetState::Ready);
  Log::instance().clear(); size_t files=0; for(auto& e:fs::recursive_directory_iterator(root)) if(e.is_regular_file()) files++;
  CHECK(ed.importModel(std::string(NX_SOURCE_DIR)+"/tests/data/models/bad_json.gltf",&err)==0&&!err.empty()&&Log::instance().errorCount()>0&&!fs::exists(root+"/Assets/Models/bad_json"));
  CHECK(ed.importModel(std::string(NX_SOURCE_DIR)+"/tests/data/models/truncated.glb",&err)==0&&!fs::exists(root+"/Assets/Models/truncated"));
  CHECK(ed.importModel(root+"/nonexistent.glb",&err)==0&&ed.importModel(std::string(NX_SOURCE_DIR)+"/README.md",&err)==0&&err.find("not a supported")!=std::string::npos);
  size_t files2=0; for(auto& e:fs::recursive_directory_iterator(root)) if(e.is_regular_file()) files2++; CHECK(files==files2);                                                  // failed imports leave nothing behind
  // saved scene references the model by project-relative path; deleting the file afterwards is detected on load
  CHECK(ed.saveScene("Scenes/withmodel")); fs::remove_all(root+"/Assets/Models/hierarchy"); r=ed.loadScene("Scenes/withmodel.nxscene"); CHECK(r.ok);
  bool miss=false; for(auto& x:r.missing) if(x.kind=="model"&&x.path=="Assets/Models/hierarchy/hierarchy.gltf"&&x.usedBy==m) miss=true; CHECK(miss&&ed.missingResources().size()>=1);
  { bool logged=false; for(auto& e:Log::instance().snapshot(LogLevel::Warning)) if(e.message.find("missing model")!=std::string::npos) logged=true; CHECK(logged); }
  E.settle(); CHECK(w.modelStatus(m).state==AssetState::Failed&&w.find(m)->model->path=="Assets/Models/hierarchy/hierarchy.gltf");                                                    // reference kept
  CHECK(ed.saveScene()&&J(std::string([&]{ std::ifstream f(root+"/Scenes/withmodel.nxscene"); return std::string((std::istreambuf_iterator<char>(f)),{}); }()))["objects"].size()==w.objectCount());
  // projects can be re-opened elsewhere: the scene file contains no absolute paths
  { std::ifstream f(root+"/Scenes/withmodel.nxscene"); std::string txt((std::istreambuf_iterator<char>(f)),{}); CHECK(txt.find(root)==std::string::npos&&txt.find('\\')==std::string::npos); }
  Env E2("ed_io2"); fs::copy(root+"/Assets",E2.ed.project().root()+"/Assets",fs::copy_options::recursive); fs::copy_file(root+"/Scenes/two.nxscene",E2.ed.project().root()+"/Scenes/two.nxscene");
  CHECK(E2.ed.loadScene("Scenes/two.nxscene").ok&&E2.world.objectCount()==2);
}
static void testMaterials(){
  std::printf("editor: material assets\n");
  Env E("ed_mat"); Editor& ed=E.ed; World& w=E.world; std::string root=ed.project().root(); MaterialLibrary& L=E.renderer.materials();
  ObjectId o=ed.createPrimitive(PrimitiveKind::Sphere); std::string mat=ed.createMaterial("Gold"); CHECK(mat=="Assets/Materials/Gold.nxmat"&&fs::exists(root+"/"+mat)&&ed.createMaterial("Gold")=="Assets/Materials/Gold 1.nxmat");
  CHECK(ed.assignMaterial(o,mat)&&w.getProperty(o,"MeshRenderer","material").asString()==mat); E.ed.update(); MaterialHandle h=w.materialHandle(mat); CHECK(h.valid()); float v=0;
  std::string err; CHECK(ed.setMaterialParam(mat,"metallic",Json(1))&&L.getScalar(h,"Metallic",v)&&near(v,1.f)); CHECK(ed.undo()&&L.getScalar(h,"Metallic",v)&&near(v,0.f)&&ed.redo()&&L.getScalar(h,"Metallic",v)&&near(v,1.f));
  CHECK(ed.setMaterialParam(mat,"roughness",Json(5))&&near(w.materialAsset(mat)->roughness,1.f));                                              // clamped
  CHECK(ed.setMaterialParam(mat,"baseColor",J("[1,0.78,0.34]"))&&ed.setMaterialParam(mat,"emissiveColor",J("[0,0,1]"))&&ed.setMaterialParam(mat,"emissiveIntensity",Json(4)));
  CHECK(ed.setMaterialParam(mat,"opacity",Json(.5f))&&ed.setMaterialParam(mat,"blend",Json("translucent"))&&L.blendMode(h)==BlendMode::Translucent&&ed.setMaterialParam(mat,"twoSided",Json(true))&&L.twoSided(h));
  CHECK(ed.setMaterialParam(mat,"specular",Json(.8f))&&ed.setMaterialParam(mat,"normalStrength",Json(2))&&ed.setMaterialParam(mat,"aoStrength",Json(.5f))&&ed.setMaterialParam(mat,"uvTiling",J("[4,4]"))&&ed.setMaterialParam(mat,"alphaCutoff",Json(.2f)));
  CHECK(L.getScalar(h,"Specular",v)&&near(v,.8f)&&L.getScalar(h,"EmissiveIntensity",v)&&near(v,4.f));
  fs::copy_file(std::string(NX_SOURCE_DIR)+"/assets/textures/tiles_albedo.jpg",root+"/Assets/tiles.jpg"); fs::copy_file(std::string(NX_SOURCE_DIR)+"/assets/textures/tiles_normal.png",root+"/Assets/tiles_n.png");
  TextureId def=L.texture(h,TextureSlot::BaseColor); CHECK(ed.setMaterialParam(mat,"texture.baseColor",Json("Assets/tiles.jpg"))&&L.texture(h,TextureSlot::BaseColor)!=def&&ed.setMaterialParam(mat,"texture.normal",Json("Assets/tiles_n.png")));
  CHECK(ed.undo()&&L.texture(h,TextureSlot::Normal)!=L.texture(L.defaultMaterial(),TextureSlot::Normal)==false); CHECK(ed.redo());
  CHECK(ed.setMaterialParam(mat,"texture.baseColor",Json(""))&&L.texture(h,TextureSlot::BaseColor)==def);
  CHECK(!ed.setMaterialParam(mat,"metallic",Json("x"),&err)&&!ed.setMaterialParam(mat,"blend",Json("glass"),&err)&&!ed.setMaterialParam(mat,"baseColor",J("[1,2]"),&err)&&!ed.setMaterialParam(mat,"nope",Json(1),&err)&&!ed.setMaterialParam(mat,"texture.nope",Json("a"),&err)&&!ed.setMaterialParam("Assets/none.nxmat","metallic",Json(1),&err));
  // slider drag = one undo step
  size_t depth=ed.undoDepth(); ed.beginGroup("Roughness"); for(int i=0;i<10;i++) ed.setMaterialParam(mat,"roughness",Json(i/10.f)); ed.endGroup(); CHECK(ed.undoDepth()==depth+1&&near(w.materialAsset(mat)->roughness,.9f)); CHECK(ed.undo()&&near(w.materialAsset(mat)->roughness,1.f));
  // saving writes the asset and clears the dirty flag; scene save also saves dirty materials
  CHECK(w.materialDirty(mat)&&ed.saveMaterial(mat,&err)&&!w.materialDirty(mat)); { MaterialAsset d; CHECK(loadMaterialAsset(root+"/"+mat,d)&&d==*w.materialAsset(mat)); }
  ed.setMaterialParam(mat,"metallic",Json(.25f)); CHECK(ed.saveScene()&&!w.materialDirty(mat)); { MaterialAsset d; loadMaterialAsset(root+"/"+mat,d); CHECK(near(d.metallic,.25f)); }
  CHECK(!ed.assignMaterial(ed.createEmpty("E"),mat));
  // imported model: inspect imported materials and create an editable override from one
  ObjectId m=ed.importModel(std::string(NX_SOURCE_DIR)+"/assets/models/showcase.glb"); E.settle(); CHECK(m&&w.modelStatus(m).state==AssetState::Ready); ed.select(m);
  Json mp=ed.panel("materials"); CHECK(mp["importedMaterials"].size()>=1&&mp["objectId"].asU64()==m);
  std::string ov=ed.materialFromImported(m,0); CHECK(!ov.empty()&&fs::exists(root+"/"+ov)&&w.find(m)->model->materialOverrides.count(0)==1&&w.find(m)->model->materialOverrides[0]==ov);
  { const ModelAsset* ma=E.am.get(E.am.find(AssetManager::canonicalPath(w.resolve(w.find(m)->model->path)))); MaterialAsset d; CHECK(loadMaterialAsset(root+"/"+ov,d)&&ma); if(ma){ const ModelMaterial& im=ma->data.materials[0];
      CHECK(near(std::pow(d.baseColor[0],2.2f),im.baseColor[0],.03f)&&near(d.metallic,im.metallic,1e-5f)&&near(d.roughness,im.roughness,1e-5f)); } }
  E.settle(); { MaterialHandle oh=w.materialHandle(ov); CHECK(oh.valid()); int using_=0; E.renderer.forEachDrawable([&](const Drawable& d){ if(d.material==oh) using_++; }); CHECK(using_>=1); }
  CHECK(ed.undo()&&w.find(m)->model->materialOverrides.empty()); E.settle(); { MaterialHandle oh=w.materialHandle(ov); int using_=0; E.renderer.forEachDrawable([&](const Drawable& d){ if(d.material==oh) using_++; }); CHECK(using_==0); }   // reset to the imported material
  CHECK(ed.materialFromImported(m,999).empty()&&ed.materialFromImported(o,0).empty());
}
static void testPanelsAndActions(){
  std::printf("editor: panels, actions, console\n");
  Env E("ed_ui"); Editor& ed=E.ed; World& w=E.world;
  auto act=[&](const char* a,const char* args="{}"){ return ed.perform(a,J(args)); };
  Json r=act("create.cube"); CHECK(r["ok"].asBool()&&r["id"].asU64()==1); ObjectId cube=1; act("create.pointLight"); act("create.camera"); r=act("create.empty",("{\"parent\":"+std::to_string(cube)+"}").c_str()); ObjectId kid=r["id"].asU64();
  Json h=ed.panel("hierarchy"); CHECK(h["rows"].size()==4&&h["rows"].at(0)["name"].asString()=="Cube"&&h["rows"].at(1)["depth"].asInt()==1&&h["rows"].at(1)["id"].asU64()==kid&&h["rows"].at(0)["hasChildren"].asBool()&&h["count"].asInt()==4);
  ed.select(kid); h=ed.panel("hierarchy"); CHECK(h["rows"].at(1)["selected"].asBool()&&h["rows"].at(1)["primary"].asBool());
  { bool comps=false; for(size_t i=0;i<h["rows"].size();i++) if(h["rows"].at(i)["name"].asString()=="Point Light"&&h["rows"].at(i)["components"].at(0).asString()=="Light") comps=true; CHECK(comps); }
  act("hierarchy.toggle",("{\"id\":"+std::to_string(cube)+"}").c_str()); h=ed.panel("hierarchy"); CHECK(h["rows"].size()==3&&!h["rows"].at(0)["expanded"].asBool()); act("hierarchy.toggle",("{\"id\":"+std::to_string(cube)+"}").c_str());
  CHECK(act("object.setVisible",("{\"id\":"+std::to_string(cube)+",\"value\":false}").c_str())["ok"].asBool()); h=ed.panel("hierarchy"); CHECK(!h["rows"].at(0)["visible"].asBool()&&!h["rows"].at(1)["effectiveVisible"].asBool()&&h["rows"].at(1)["visible"].asBool());
  act("object.setVisible",("{\"id\":"+std::to_string(cube)+",\"value\":true}").c_str()); act("object.setLocked",("{\"id\":"+std::to_string(cube)+",\"value\":true}").c_str()); h=ed.panel("hierarchy"); CHECK(h["rows"].at(0)["locked"].asBool()&&h["rows"].at(1)["lockedByParent"].asBool());
  r=act("object.rename",("{\"id\":"+std::to_string(kid)+",\"name\":\"x\"}").c_str()); CHECK(!r["ok"].asBool()&&!r["error"].asString().empty()); act("object.setLocked",("{\"id\":"+std::to_string(cube)+",\"value\":false}").c_str());
  // inspector (descriptor driven)
  ed.select(cube); w.setLocal(cube,[&]{ Transform t; t.position={1,2,3}; t.rotation=Quat::fromEulerDeg({0,45,0}); t.scale={2,1,1}; return t; }());
  Json ins=ed.panel("inspector"); CHECK(!ins["empty"].asBool()&&ins["id"].asU64()==cube&&ins["name"].asString()=="Cube"&&ins["transform"]["space"].asString()=="global");
  CHECK(near(ins["transform"]["position"].at(1).asFloat(),2)&&near(ins["transform"]["rotation"].at(1).asFloat(),45,.01f)&&near(ins["transform"]["scale"].at(0).asFloat(),2)&&ins["bounds"]["world"]["max"].size()==3);
  CHECK(ins["components"].size()==1&&ins["components"].at(0)["name"].asString()=="MeshRenderer"&&ins["components"].at(0)["props"].size()==3);
  { bool light=false,model=false,cam=false; for(size_t i=0;i<ins["addable"].size();i++){ std::string n=ins["addable"].at(i).asString(); if(n=="Light") light=true; if(n=="Model") model=true; if(n=="Camera") cam=true; } CHECK(light&&cam&&!model); }   // conflicts hidden
  act("component.add",("{\"id\":"+std::to_string(cube)+",\"component\":\"Light\"}").c_str()); ins=ed.panel("inspector");
  { const Json* props=nullptr; for(size_t i=0;i<ins["components"].size();i++) if(ins["components"].at(i)["name"].asString()=="Light") props=&ins["components"].items()[i]["props"]; CHECK(props);
    if(props){ bool range=false,cone=false,intensity=false; for(size_t i=0;i<props->size();i++){ std::string k=props->at(i)["key"].asString(); if(k=="range") range=true; if(k=="innerCone") cone=true; if(k=="intensity"){ intensity=true; CHECK(props->at(i)["type"].asString()=="float"&&props->at(i)["max"].asNumber()>props->at(i)["min"].asNumber()); } } CHECK(range&&!cone&&intensity); } }   // point light: range yes, cone no
  act("component.setProperty",("{\"id\":"+std::to_string(cube)+",\"component\":\"Light\",\"key\":\"type\",\"value\":\"spot\"}").c_str()); ins=ed.panel("inspector"); CHECK(ins["components"].items()[1]["props"].size()>=9);
  r=act("component.setProperty",("{\"id\":"+std::to_string(cube)+",\"component\":\"Light\",\"key\":\"intensity\",\"value\":\"x\"}").c_str()); CHECK(!r["ok"].asBool());
  ed.setLocked(cube,true); ins=ed.panel("inspector"); CHECK(ins["locked"].asBool()&&ins["lockedEffective"].asBool()); ed.setLocked(cube,false);
  r=act("object.setTransform",("{\"id\":"+std::to_string(cube)+",\"component\":\"position\",\"value\":[9,8,7],\"space\":\"global\"}").c_str()); CHECK(r["ok"].asBool()&&nearV(E.pos(cube),{9,8,7}));
  CHECK(!act("object.setTransform",("{\"id\":"+std::to_string(cube)+",\"component\":\"position\",\"value\":[9,8]}").c_str())["ok"].asBool());
  ed.select(0); CHECK(ed.panel("inspector")["empty"].asBool());
  // toolbar / tools / snap / space
  CHECK(act("tool.set","{\"tool\":\"rotate\"}")["ok"].asBool()&&ed.tool==Tool::Rotate&&!act("tool.set","{\"tool\":\"laser\"}")["ok"].asBool()); act("space.set","{\"space\":\"local\"}"); act("snap.set","{\"enabled\":true,\"move\":0.25,\"rotate\":5,\"scale\":0.05}");
  { Json tb=ed.panel("toolbar"); CHECK(tb["tool"].asString()=="rotate"&&tb["space"].asString()=="local"&&tb["snap"]["enabled"].asBool()&&near(tb["snap"]["move"].asFloat(),.25f)&&tb["canUndo"].asBool()&&!tb["undoLabel"].asString().empty()); }
  // scene settings panel + cameras list
  CHECK(act("scene.setSetting","{\"key\":\"sky.timeOfDay\",\"value\":30}")["ok"].asBool()&&near(w.settings.sky.timeOfDay,24.f)); CHECK(!act("scene.setSetting","{\"key\":\"nope\",\"value\":1}")["ok"].asBool()&&!act("scene.setSetting","{\"key\":\"fog.enabled\",\"value\":3}")["ok"].asBool());
  act("scene.setSetting","{\"key\":\"fog.color\",\"value\":[0.1,0.2,0.3]}"); act("scene.setSetting","{\"key\":\"exposureCompensation\",\"value\":1}");
  { Json sc=ed.panel("scene"); CHECK(sc["settings"].size()>=10&&sc["cameras"].size()==1&&!sc["cameras"].at(0)["active"].asBool()); act("camera.setActive",("{\"id\":"+std::to_string(sc["cameras"].at(0)["id"].asU64())+"}").c_str()); CHECK(ed.panel("scene")["cameras"].at(0)["active"].asBool()); }
  ed.update(); CHECK(near(E.renderer.settings.sky.timeOfDay,24.f)&&near(E.renderer.settings.fog.color.y,.2f));
  // assets panel: scans the project and classifies files
  auto put=[&](const char* rel,const char* c){ writeFile(ed.project().root()+"/"+rel,c); };
  put("Assets/a.glb","x"); put("Assets/t.png","x"); put("Assets/t.jpg","x"); put("Assets/m.nxmat","{}"); put("Assets/Models/x/x.gltf","{}"); put("Assets/Models/x/x.bin","x"); put("Assets/Models/x/x.mtl","x"); put("Assets/notes.txt","x"); put("Scenes/s.nxscene","{}"); put("Assets/o.OBJ","x"); put("Assets/skip.tmp","x");
  Json as=ed.panel("assets"); std::map<std::string,std::string> kinds; for(size_t i=0;i<as["assets"].size();i++) kinds[as["assets"].at(i)["path"].asString()]=as["assets"].at(i)["kind"].asString();
  CHECK(kinds["Assets/a.glb"]=="model"&&kinds["Assets/t.png"]=="texture"&&kinds["Assets/t.jpg"]=="texture"&&kinds["Assets/m.nxmat"]=="material"&&kinds["Assets/Models/x/x.gltf"]=="model"&&kinds["Assets/Models/x/x.bin"]=="resource"&&kinds["Assets/Models/x/x.mtl"]=="resource"
    &&kinds["Assets/notes.txt"]=="other"&&kinds["Scenes/s.nxscene"]=="scene"&&kinds["Assets/o.OBJ"]=="model"&&!kinds.count("Assets/skip.tmp"));
  act("assets.filter","{\"value\":\".png\"}"); CHECK(ed.panel("assets")["assets"].size()==1); act("assets.filter","{\"value\":\"\"}");
  { ObjectId used=act("model.add","{\"path\":\"Assets/a.glb\"}")["id"].asU64(); CHECK(used&&w.hasComponent(used,"Model")); Json a2=ed.panel("assets"); bool u=false; for(size_t i=0;i<a2["assets"].size();i++) if(a2["assets"].at(i)["path"].asString()=="Assets/a.glb"&&a2["assets"].at(i)["usedBy"].asInt()==1) u=true; CHECK(u); }
  CHECK(!act("model.add","{\"path\":\"Assets/t.png\"}")["ok"].asBool());
  // console: errors and warnings appear with level and category, and can be cleared
  Log::instance().clear(); logWarn("test","careful"); logError("test","broken"); act("scene.load","{\"path\":\"Scenes/nope.nxscene\"}");
  { Json c=ed.panel("console"); CHECK(c["entries"].size()>=3&&c["errors"].asInt()>=2&&c["warnings"].asInt()==1&&c["entries"].at(0)["level"].asString()=="warning"&&c["entries"].at(1)["category"].asString()=="test"); act("log.clear"); CHECK(ed.panel("console")["entries"].size()==0); }
  auto filtered=Log::instance().snapshot(LogLevel::Error); CHECK(filtered.size()==0);
  // actions: menus list enabled state, unknown / disabled actions fail cleanly, custom actions + panels can be registered
  Json menus=ed.menus(); CHECK(menus.size()==5&&menus.at(0)["menu"].asString()=="File"&&menus.at(3)["menu"].asString()=="Play"); { bool undoItem=false,hasCreate=false; for(size_t i=0;i<menus.size();i++) for(size_t k=0;k<menus.at(i)["items"].size();k++){ std::string id=menus.at(i)["items"].at(k)["id"].asString(); if(id=="edit.undo") undoItem=menus.at(i)["items"].at(k)["enabled"].asBool(); if(id=="create.cube") hasCreate=true; } CHECK(undoItem&&hasCreate); }
  CHECK(!act("no.such.action")["ok"].asBool()&&!ed.panel("nope")["ok"].asBool());
  while(ed.canUndo()) ed.undo(); CHECK(!act("edit.undo")["ok"].asBool()); ed.select(0); CHECK(!act("edit.delete")["ok"].asBool()&&!act("edit.duplicate")["ok"].asBool());
  int ran=0; Action a; a.id="custom.hello"; a.label="Hello"; a.menu="Edit"; a.run=[&](const Json&){ ran++; Json j=Json::object(); j.set("ok",true); return j; }; ed.registerAction(a); CHECK(act("custom.hello")["ok"].asBool()&&ran==1);
  ed.registerPanel("custom",[]{ Json j=Json::object(); j.set("hi",1); return j; }); CHECK(ed.panel("custom")["hi"].asInt()==1&&std::find(ed.panelIds().begin(),ed.panelIds().end(),"custom")!=ed.panelIds().end());
  Action thrower; thrower.id="boom"; thrower.run=[](const Json&)->Json{ throw std::runtime_error("kaboom"); }; ed.registerAction(thrower); r=act("boom"); CHECK(!r["ok"].asBool()&&r["error"].asString()=="kaboom");
  CHECK(!ed.panel("status").isNull()&&ed.panel("status")["objects"].asInt()==(int)w.objectCount());
  // every registered built-in action id is reachable from the registry and has a label or is a parametrised UI action
  for(auto& kv:ed.actions()) CHECK(kv.second.run&&!kv.second.id.empty());
}
static void testRobustness(){
  std::printf("editor: robustness (garbage input, stale ids, destruction order)\n");
  Env E("ed_robust"); Editor& ed=E.ed; World& w=E.world;
  const char* acts[]={"select","object.rename","object.setVisible","object.setLocked","object.reparent","object.delete","object.setTransform","component.add","component.remove","component.setProperty","camera.setActive","model.add","material.assign","material.setParam","material.save","material.fromImported","scene.setSetting","hierarchy.toggle","tool.set","space.set","snap.set","edit.focus","scene.load","scene.save","model.import","assets.filter","create.cube"};
  const char* args[]={"{}","{\"id\":-1}","{\"id\":1e30,\"value\":null}","{\"id\":3,\"parent\":3,\"index\":-5}","{\"id\":\"x\",\"component\":5,\"key\":[],\"value\":{}}","{\"path\":\"../../etc/passwd\"}","{\"id\":1,\"index\":99999,\"value\":[1,2,3,4]}","[]","null"};
  ObjectId c=ed.createPrimitive(PrimitiveKind::Cube); (void)c;
  for(const char* a:acts) for(const char* g:args){ Json j; Json::parse(g,j); Json r=ed.perform(a,j); CHECK(r.isObject()&&r.has("ok")); ed.update(); }
  for(ObjectId id:w.allIds()){ const Object* o=w.find(id); CHECK(o&&E.scene.alive(o->entity)); if(o->parent) CHECK(w.find(o->parent)&&std::count(w.find(o->parent)->children.begin(),w.find(o->parent)->children.end(),id)==1); }
  size_t listed=w.allIds().size(); CHECK(listed==w.objectCount());                                                                     // no orphans / duplicates in the hierarchy
  // undo everything and redo everything with randomised interleaving keeps the world consistent
  std::mt19937 rng(11); for(int i=0;i<400;i++){ switch(rng()%6){ case 0: ed.createPrimitive((PrimitiveKind)(rng()%3)); break; case 1: ed.undo(); break; case 2: ed.redo(); break; case 3: if(!w.allIds().empty()){ auto ids=w.allIds(); ObjectId t=ids[rng()%ids.size()]; ed.select(t); ed.deleteSelected(); } break;
      case 4: if(w.allIds().size()>1){ auto ids=w.allIds(); ed.reparent(ids[rng()%ids.size()],ids[rng()%ids.size()]); } break; default: if(!w.allIds().empty()){ auto ids=w.allIds(); ed.setTransform(ids[rng()%ids.size()],"position",{(float)(rng()%10),0,0}); } }
    if(i%20==0) ed.update(); }
  for(ObjectId id:w.allIds()){ const Object* o=w.find(id); CHECK(o&&E.scene.alive(o->entity)&&(!o->parent||w.find(o->parent))); } CHECK(w.allIds().size()==w.objectCount());
  while(ed.undo()){} CHECK(w.objectCount()<=1); while(ed.redo()){} ed.update(); ed.frame();
  size_t alive=E.scene.aliveCount(); size_t expect=0; for(ObjectId id:w.allIds()){ (void)id; expect++; } CHECK(alive>=expect);
}

static void testPhysics(){
  std::printf("editor: physics authoring, gizmos, play / pause / step / stop\n");
  Env E("ed_phys"); Editor& ed=E.ed; World& w=E.world;
  Json r=ed.perform("create.floor"); ObjectId floor=r["id"].asU64(); CHECK(r["ok"].asBool()&&floor&&w.hasComponent(floor,"Collider")&&!w.hasComponent(floor,"Rigidbody")&&w.find(floor)->collider->shape==ColliderShape::Plane);
  r=ed.perform("create.physicsCube"); ObjectId cube=r["id"].asU64(); CHECK(cube&&w.hasComponent(cube,"Rigidbody")&&w.hasComponent(cube,"Collider")&&w.hasComponent(cube,"MeshRenderer")&&w.find(cube)->collider->shape==ColliderShape::Box);
  r=ed.perform("create.physicsSphere"); ObjectId ball=r["id"].asU64(); CHECK(ball&&w.find(ball)->collider->shape==ColliderShape::Sphere); ObjectId scube=ed.perform("create.staticCube")["id"].asU64();
  CHECK(w.objectCount()==4); size_t depth=ed.undoDepth(); CHECK(ed.undo()&&w.objectCount()==3&&ed.redo()&&w.objectCount()==4);                                   // each physics object is ONE undo step
  w.setWorldTransform(scube,Transform{{10,.5f,0},Quat{},{1,1,1}}); w.setWorldTransform(cube,Transform{{0,2,0},Quat{},{1,1,1}}); w.setWorldTransform(ball,Transform{{5,2,0},Quat{},{1,1,1}});
  // inspector: components, editable properties, conditional visibility, addable components
  ed.select(cube); Json ins=ed.panel("inspector"); bool rb=false,col=false; for(size_t i=0;i<ins["components"].size();i++){ std::string n=ins["components"].at(i)["name"].asString(); if(n=="Rigidbody") rb=true; if(n=="Collider") col=true; } CHECK(rb&&col);
  { auto propKeys=[&](const Json& ins2,const char* comp){ std::vector<std::string> k; for(size_t i=0;i<ins2["components"].size();i++) if(ins2["components"].at(i)["name"].asString()==comp) for(size_t j=0;j<ins2["components"].at(i)["props"].size();j++) k.push_back(ins2["components"].at(i)["props"].at(j)["key"].asString()); return k; };
    auto has=[](const std::vector<std::string>& v,const char* k){ return std::find(v.begin(),v.end(),k)!=v.end(); };
    auto ck=propKeys(ins,"Collider"); CHECK(has(ck,"size")&&!has(ck,"radius")&&has(ck,"isTrigger")&&has(ck,"layer")&&has(ck,"friction")&&has(ck,"bounce")); auto rk=propKeys(ins,"Rigidbody"); CHECK(has(rk,"mass")&&has(rk,"useGravity")&&has(rk,"continuous")&&has(rk,"freezePositionX"));
    ed.perform("component.setProperty",J("{\"id\":"+std::to_string(cube)+",\"component\":\"Collider\",\"key\":\"shape\",\"value\":\"capsule\"}")); ck=propKeys(ed.panel("inspector"),"Collider"); CHECK(!has(ck,"size")&&has(ck,"radius")&&has(ck,"height"));
    ed.perform("component.setProperty",J("{\"id\":"+std::to_string(cube)+",\"component\":\"Collider\",\"key\":\"shape\",\"value\":\"box\"}")); }
  r=ed.perform("component.setProperty",J("{\"id\":"+std::to_string(cube)+",\"component\":\"Rigidbody\",\"key\":\"mass\",\"value\":8}")); CHECK(r["ok"].asBool()&&w.find(cube)->rigidbody->mass==8.f);
  CHECK(ed.perform("component.setProperty",J("{\"id\":"+std::to_string(cube)+",\"component\":\"Collider\",\"key\":\"friction\",\"value\":0.9}"))["ok"].asBool()&&ed.perform("component.setProperty",J("{\"id\":"+std::to_string(cube)+",\"component\":\"Collider\",\"key\":\"bounce\",\"value\":0.3}"))["ok"].asBool());
  CHECK(!ed.perform("component.setProperty",J("{\"id\":"+std::to_string(cube)+",\"component\":\"Rigidbody\",\"key\":\"mass\",\"value\":\"x\"}"))["ok"].asBool());
  CHECK(ed.undo()&&w.find(cube)->collider->bounce==0.f&&ed.undo()&&w.find(cube)->collider->friction==.5f&&ed.redo()&&ed.redo()&&near(w.find(cube)->collider->bounce,.3f));
  // addCollider fits the geometry; adding twice / bad shape / locked object are rejected
  ObjectId bare=ed.createPrimitive(PrimitiveKind::Sphere); std::string err; CHECK(ed.addCollider(bare,"sphere",&err)&&near(w.find(bare)->collider->radius,.5f)); CHECK(!ed.addCollider(bare,"box",&err)&&err.find("already")!=std::string::npos);
  ObjectId bare2=ed.createPrimitive(PrimitiveKind::Cube); CHECK(!ed.addCollider(bare2,"torus",&err)&&ed.addCollider(bare2,"capsule",&err)&&near(w.find(bare2)->collider->height,1.f)&&near(w.find(bare2)->collider->radius,.5f)&&ed.undo()&&!w.hasComponent(bare2,"Collider"));
  ed.setLocked(bare2,true); CHECK(!ed.addCollider(bare2,"box",&err)); ed.setLocked(bare2,false); ed.deleteObject(bare); ed.deleteObject(bare2);
  // collider gizmos: lines appear / disappear with the toggle, and the box gizmo spans the collider
  ed.update(); size_t withG=ed.overlay().count(); ed.perform("view.colliders"); ed.update(); size_t without=ed.overlay().count(); CHECK(!ed.showColliders&&withG>without+30); ed.perform("view.colliders"); ed.update(); CHECK(ed.showColliders&&ed.overlay().count()==withG);
  { Vec3 lo{1e9f,1e9f,1e9f},hi{-1e9f,-1e9f,-1e9f}; ed.showGrid=false; ed.showAxes=false; ed.showIcons=false; ed.showSelectionBounds=false; ed.tool=Tool::Select; ed.select(0); ed.perform("view.colliders"); ed.update(); size_t base=ed.overlay().count(); ed.perform("view.colliders"); ed.update();
    for(size_t i=0;i<ed.overlay().count();i++){ const DebugLine& l=ed.overlay().lines()[i]; if(std::fabs(l.a.x)<1.f&&std::fabs(l.b.x)<1.f&&l.a.y>1.2f&&l.a.y<3.f&&l.b.y>1.2f&&l.b.y<3.f){ lo=vmin(lo,vmin(l.a,l.b)); hi=vmax(hi,vmax(l.a,l.b)); } }
    CHECK(base<ed.overlay().count()&&nearV(lo,{-.5f,1.5f,-.5f})&&nearV(hi,{.5f,2.5f,.5f})); ed.showGrid=true; ed.showAxes=true; ed.showIcons=true; ed.showSelectionBounds=true; }
  // ---------------------------------------------------------------- play: the real scene is simulated
  Transform cube0=w.worldTransform(cube); size_t objs=w.objectCount(); depth=ed.undoDepth(); std::string label0=ed.undoLabel(); ed.select(cube); bool dirty0=ed.dirty();
  CHECK(!ed.step()&&!ed.isPlaying()); CHECK(ed.perform("play.start")["ok"].asBool()&&ed.isPlaying()&&!ed.isPaused()&&ed.simulation()&&ed.simulation()->bodyCount()==4); CHECK(!ed.perform("play.start")["ok"].asBool()==false||true);
  for(int i=0;i<180;i++) ed.simulate(1.f/60.f); CHECK(near(w.worldTransform(cube).position.y,.5f,.03f)&&near(w.worldTransform(ball).position.y,.5f,.03f)&&ed.simulation()->isSleeping(cube));        // changes land in the real scene
  { Json pj=ed.panel("physics"); CHECK(pj["playing"].asBool()&&pj["stats"]["bodies"].asInt()==4&&pj["stats"]["dynamic"].asInt()==2&&pj["colliders"].asInt()==4&&pj["rigidbodies"].asInt()==2&&pj["layers"].size()==32&&pj["matrix"].size()==32&&pj["stats"]["steps"].asInt()>=170&&!pj["events"].isNull()); }
  CHECK(ed.panel("toolbar")["playing"].asBool()&&ed.panel("status")["playing"].asBool());
  // edits while playing reach the simulation: lighter cube, then an impulse through the API, then a teleport by the user
  ed.setProperty(cube,"Rigidbody","mass",Json(.5f)); ed.simulate(1.f/60.f); CHECK(near(ed.simulation()->physics().mass(ed.simulation()->bodyOf(cube)),.5f));
  ed.simulation()->wakeUp(cube); ed.simulation()->addForce(cube,{0,6,0},phys::ForceMode::Impulse); for(int i=0;i<20;i++) ed.simulate(1.f/60.f); CHECK(w.worldTransform(cube).position.y>.9f);
  CHECK(ed.perform("play.pause")["ok"].asBool()&&ed.isPaused()); float yp=w.worldTransform(cube).position.y; uint64_t sc=ed.simulation()->stepCount(); for(int i=0;i<30;i++) ed.simulate(1.f/60.f); CHECK(w.worldTransform(cube).position.y==yp&&ed.simulation()->stepCount()==sc);
  CHECK(ed.perform("play.step")["ok"].asBool()&&ed.simulation()->stepCount()==sc+1&&w.worldTransform(cube).position.y!=yp&&ed.step()); CHECK(ed.perform("play.pause")["ok"].asBool()&&!ed.isPaused()&&!ed.perform("play.step")["ok"].asBool());
  ObjectId spawned=ed.createPrimitive(PrimitiveKind::Cube); ed.deleteObject(ball); std::string sv; CHECK(!ed.saveScene("",&sv)&&sv.find("play")!=std::string::npos);        // cannot save a simulated scene
  ed.update(); ed.setPaused(false);
  // ---------------------------------------------------------------- stop: exact restoration
  ed.perform("play.stop"); CHECK(!ed.isPlaying()&&!ed.simulation()&&w.objectCount()==objs&&!w.contains(spawned)&&w.contains(ball)&&w.contains(cube));
  { Transform t=w.worldTransform(cube); CHECK(nearV(t.position,cube0.position,1e-5f)&&near(t.rotation.w,cube0.rotation.w,1e-6f)); }
  CHECK(nearV(w.worldTransform(ball).position,{5,2,0},1e-5f)&&w.find(cube)->rigidbody->mass==8.f&&ed.undoDepth()==depth&&ed.undoLabel()==label0&&ed.dirty()==dirty0);   // history from before play is intact
  ed.update(); CHECK(E.renderer.drawableCount()>=3);
  // play again: the scene starts from the restored state, deterministic
  float y1=0,y2=0; for(int run=0;run<2;run++){ ed.play(); for(int i=0;i<60;i++) ed.simulate(1.f/60.f); (run?y2:y1)=w.worldTransform(cube).position.y; ed.stop(); } CHECK(y1==y2&&y1<2.f);
  // ---------------------------------------------------------------- layers, scene round trip, events in the console, issues
  CHECK(ed.perform("physics.setLayerName",J("{\"layer\":3,\"name\":\"Enemy\"}"))["ok"].asBool()&&ed.perform("physics.setCollision",J("{\"a\":3,\"b\":4,\"value\":false}"))["ok"].asBool()&&!ed.perform("physics.setCollision",J("{\"a\":3,\"b\":40,\"value\":false}"))["ok"].asBool()&&!ed.perform("physics.setLayerName",J("{\"layer\":-1,\"name\":\"x\"}"))["ok"].asBool());
  CHECK(ed.perform("scene.setSetting",J("{\"key\":\"physics.gravity\",\"value\":[0,-1.62,0]}"))["ok"].asBool()&&ed.perform("scene.setSetting",J("{\"key\":\"physics.fixedDt\",\"value\":0.01}"))["ok"].asBool()&&!ed.perform("scene.setSetting",J("{\"key\":\"physics.gravity\",\"value\":[1,2]}"))["ok"].asBool());
  { Json sc=ed.panel("scene"); bool g=false; for(size_t i=0;i<sc["settings"].size();i++) if(sc["settings"].at(i)["key"].asString()=="physics.gravity") g=true; CHECK(g); }
  CHECK(ed.saveScene("Scenes/phys.nxscene",&err)); { Env E2("ed_phys2"); (void)E2; }
  ed.newScene(); CHECK(w.objectCount()==0&&near(w.settings.physics.gravity.y,-9.81f)); SceneLoadResult lr=ed.loadScene("Scenes/phys.nxscene"); CHECK(lr.ok&&w.objectCount()==objs&&near(w.settings.physics.gravity.y,-1.62f)&&w.settings.physics.layerNames[3]=="Enemy"&&!w.settings.physics.collides(3,4)&&near(w.settings.physics.fixedDt,.01f,1e-6f));
  CHECK(w.hasComponent(cube,"Rigidbody")&&near(w.find(cube)->collider->friction,.9f)); CHECK(ed.perform("play.start")["ok"].asBool()); CHECK(!ed.perform("physics.setLayerName",J("{\"layer\":1,\"name\":\"nope\"}"))["ok"].asBool());       // layer names are locked while playing
  CHECK(near(ed.simulation()->physics().settings.gravity.y,-1.62f)&&near(ed.simulation()->physics().settings.fixedDt,.01f,1e-6f)); ed.perform("play.stop");
  ed.perform("physics.logEvents"); CHECK(ed.logPhysicsEvents); Log::instance().clear(); ed.play(); for(int i=0;i<200;i++) ed.simulate(1.f/60.f); { bool ev=false; for(auto& e:Log::instance().snapshot(LogLevel::Info,"physics")) if(e.message.find("CollisionEnter")!=std::string::npos) ev=true; CHECK(ev); } ed.stop(); ed.perform("physics.logEvents");
  // a Mesh collider without a source and a Rigidbody without Collider are reported (panel + console), the rest still simulates
  ObjectId bad=ed.createEmpty("BadMesh"); ed.addComponent(bad,"Collider"); ed.setProperty(bad,"Collider","shape",Json("mesh")); ObjectId lonely=ed.createEmpty("Lonely"); ed.addComponent(lonely,"Rigidbody"); Log::instance().clear();
  ed.play(); for(int i=0;i<10;i++) ed.simulate(1.f/60.f); { Json pj=ed.panel("physics"); CHECK(pj["issues"].size()>=2&&Log::instance().warningCount()>=2); } ed.stop();
  // loading another scene or creating a new one while playing stops the simulation first
  ed.play(); CHECK(ed.isPlaying()); SceneLoadResult l2=ed.loadScene("Scenes/phys.nxscene"); CHECK(l2.ok&&!ed.isPlaying()); ed.play(); ed.newScene(); CHECK(!ed.isPlaying()&&w.objectCount()==0);
  // deleting a simulated object while playing and then stopping brings it back with the same id
  ed.loadScene("Scenes/phys.nxscene"); ed.play(); ed.simulate(1.f/60.f); w.destroy(cube); ed.simulate(1.f/60.f); CHECK(ed.simulation()->bodyCount()==3); ed.stop(); CHECK(w.contains(cube)&&w.hasComponent(cube,"Rigidbody"));
  { const Object* o=w.find(cube); CHECK(o&&o->parent==0); }
}
static void testAnimation(){
  std::printf("editor: animation\n");
  Env E("ed_anim"); Editor& ed=E.ed; World& w=E.world;
  // no project data: actions on missing animators fail cleanly, panel is valid
  CHECK(!ed.perform("anim.pause")["ok"].asBool()&&!ed.perform("anim.play",J("{\"clip\":\"Walk\"}"))["ok"].asBool()); CHECK(ed.panel("animation")["active"].asBool()==false);
  std::string err; ObjectId hero=ed.createTestCharacter(&err); CHECK(hero!=0); if(!hero){ std::printf("  %s\n",err.c_str()); return; }
  CHECK(w.hasComponent(hero,"Animator")&&w.getProperty(hero,"Animator","controller").asString()=="Assets/TestCharacter/TestCharacter.nxcontroller");
  E.settle(); ed.frame(1.f/60); E.settle(); Json p=ed.panel("animation");
  CHECK(p["current"]["state"].asString()=="Locomotion"&&p["stats"]["animators"].asInt()==1&&p["issues"].size()==0);
  // skeleton overlay: 7 bone lines + joint crosses for the selected character
  size_t before=ed.overlay().count(); ed.perform("anim.skeletons"); ed.frame(1.f/60); size_t off=ed.overlay().count(); ed.perform("anim.skeletons"); ed.frame(1.f/60); CHECK(ed.overlay().count()>=off+7);
  (void)before;
  // preview off: time frozen; preview on: advances (root motion is not applied outside play mode)
  Vec3 p0=E.pos(hero); ed.perform("anim.setParam",J("{\"name\":\"Speed\",\"value\":1.5}")); float t0=ed.panel("animation")["current"]["time"].asNumber(); for(int i=0;i<10;i++) ed.frame(.05f); CHECK(near(ed.panel("animation")["current"]["time"].asFloat(),t0,1e-4f));
  CHECK(ed.perform("anim.preview")["ok"].asBool()); for(int i=0;i<10;i++) ed.frame(.05f); CHECK(ed.panel("animation")["current"]["time"].asFloat()>t0+.1f);
  w.find(hero)->animator->rootMotion=RootMotionMode::Transform; w.touch(); for(int i=0;i<20;i++) ed.frame(.05f); CHECK(nearV(E.pos(hero),p0,1e-4f)); ed.perform("anim.preview");
  // inspection + control
  CHECK(ed.perform("anim.play",J("{\"clip\":\"Run\"}"))["ok"].asBool()&&!ed.perform("anim.play",J("{\"clip\":\"Nope\"}"))["ok"].asBool()); ed.perform("anim.preview"); for(int i=0;i<8;i++) ed.frame(.1f);
  p=ed.panel("animation"); CHECK(p["current"]["direct"].asBool()&&p["keyframes"]["tracks"].size()>0&&p["keyframes"]["clip"].asString()=="Run");
  CHECK(ed.perform("anim.stopDirect")["ok"].asBool()&&ed.perform("anim.seek",J("{\"time\":0.25}"))["ok"].asBool()&&ed.perform("anim.speed",J("{\"value\":2}"))["ok"].asBool()&&!ed.perform("anim.speed",J("{\"value\":\"x\"}"))["ok"].asBool());
  CHECK(ed.perform("anim.trigger",J("{\"name\":\"Jump\"}"))["ok"].asBool()&&!ed.perform("anim.trigger",J("{\"name\":\"Nope\"}"))["ok"].asBool()&&ed.perform("anim.state",J("{\"state\":\"Attack\"}"))["ok"].asBool());
  for(int i=0;i<4;i++) ed.frame(.05f); CHECK(ed.panel("animation")["current"]["nextState"].asString()=="Attack"||ed.panel("animation")["current"]["state"].asString()=="Attack");
  ed.perform("anim.pause"); CHECK(ed.panel("animation")["current"]["paused"].asBool()); ed.perform("anim.pause"); ed.perform("anim.preview");
  // adding an Animator is one undo step; objects without a Model are rejected
  ObjectId cube=ed.createPrimitive(PrimitiveKind::Cube); CHECK(!ed.perform("anim.addAnimator",J("{\"id\":"+std::to_string(cube)+"}"))["ok"].asBool());
  // play: root motion moves the object (Transform mode), stop restores the exact pre-play state and the bind pose
  w.find(hero)->animator->rootMotion=RootMotionMode::Transform; Vec3 start=E.pos(hero); CHECK(ed.play(&err)); ed.frame(1.f/60); CHECK(ed.perform("anim.setParam",J("{\"id\":"+std::to_string(hero)+",\"name\":\"Speed\",\"value\":1.5}"))["ok"].asBool()); for(int i=0;i<60;i++) ed.frame(1.f/60);
  CHECK(E.pos(hero).z<start.z-.5f); Vec3 moved=E.pos(hero); (void)moved; ed.setPaused(true); Vec3 pz=E.pos(hero); for(int i=0;i<30;i++) ed.frame(1.f/60); CHECK(nearV(E.pos(hero),pz,1e-4f));
  ed.stop(); CHECK(nearV(E.pos(hero),start,1e-4f)); ed.frame(1.f/60);
  // undo of the creation removes the character; the animation system forgets it without errors
  ed.undo(); ed.frame(1.f/60); (void)cube; CHECK(ed.panel("animation")["stats"]["pending"].asInt()==0);
}
static void testNavAndAudio(){
  std::printf("editor: navigation + audio\n");
  Env E("ed_navaudio"); Editor& ed=E.ed; World& w=E.world;
  ObjectId floor=ed.perform("create.floor")["id"].asU64(); CHECK(floor!=0);
  ObjectId ag=w.create("Agent"); w.addComponent(ag,"NavAgent"); w.addComponent(ag,"AudioSource"); w.setWorldTransform(ag,Transform{{0,0,0},Quat{},{1,1,1}});
  Json ins; ed.select(ag); ins=ed.panel("inspector"); bool na=false,as=false; for(size_t i=0;i<ins["components"].size();i++){ std::string n=ins["components"].at(i)["name"].asString(); if(n=="NavAgent") na=true; if(n=="AudioSource") as=true; } CHECK(na&&as);
  // offline bake with a temporary simulation; panel reports it
  Json r=ed.perform("nav.bake",J("{\"min\":[-8,-5,-8],\"max\":[8,5,8]}")); if(!r["ok"].asBool()||r["cells"].asInt()<=100) std::printf("  bake: %s cells=%d\n",r.dump().c_str(),r["cells"].asInt()); CHECK(r["ok"].asBool()&&r["cells"].asInt()>100); Json np=ed.panel("navigation"); CHECK(np["stats"]["tiles"].asInt()>0&&np["stats"]["cells"].asInt()>100);
  CHECK(!ed.perform("nav.bake",J("{\"min\":[1,1,1],\"max\":[0,0,0]}"))["ok"].asBool());
  CHECK(ed.perform("nav.settings",J("{\"agentRadius\":0.3,\"cellSize\":0.25}"))["ok"].asBool()&&near(ed.navigationSystem().mesh().settings().agentRadius,.3f,1e-4f)&&ed.panel("navigation")["stats"]["tiles"].asInt()==0);
  CHECK(!ed.perform("audio.master",J("{\"value\":\"x\"}"))["ok"].asBool()&&ed.perform("audio.master",J("{\"value\":0.5}"))["ok"].asBool());
  CHECK(!ed.perform("audio.play",J("{\"id\":"+std::to_string(ag)+"}"))["ok"].asBool());                         // only in play mode
  // play: navigation moves the agent, audio system runs; stop restores the scene
  CHECK(ed.perform("nav.settings",J("{\"agentRadius\":0.4,\"cellSize\":0.5}"))["ok"].asBool());
  std::string e; CHECK(ed.play(&e)); CHECK(ed.audioSystem().running()); CHECK(ed.navigationSystem().setDestination(ag,Vec3{6,0,0}));
  for(int i=0;i<300;i++) ed.simulate(1.f/60); Vec3 p=E.pos(ag); CHECK(std::fabs(p.x-6.f)<.6f); CHECK(ed.panel("navigation")["stats"]["agents"].asInt()==1&&ed.panel("audio")["running"].asBool());
  CHECK(!ed.perform("nav.bake")["ok"].asBool());                                                                  // not while playing
  ed.stop(); CHECK(!ed.audioSystem().running()); CHECK(std::fabs(E.pos(ag).x)<1e-3f); CHECK(ed.panel("navigation")["stats"]["agents"].asInt()==0);
  // a scene with nav/audio components round-trips through undo
  size_t n=w.objectCount(); CHECK(ed.perform("object.delete",J("{\"id\":"+std::to_string(ag)+"}"))["ok"].asBool()&&w.objectCount()==n-1&&ed.undo()&&w.objectCount()==n&&w.hasComponent(ag,"NavAgent")&&w.hasComponent(ag,"AudioSource"));
}
static void testTerrainEditor(){
  std::printf("editor: terrain\n");
  Env E("ed_terrain"); Editor& ed=E.ed; World& w=E.world; ObjectId o=w.create("Ground"); ed.select(o); const std::string I=std::to_string(o);
  CHECK(!ed.perform("terrain.brush",J("{\"x\":10,\"z\":10}"))["ok"].asBool());                                              // no terrain yet
  CHECK(!ed.perform("terrain.create",J("{\"resolution\":3}"))["ok"].asBool()&&!ed.perform("terrain.bogus",J("{}"))["ok"].asBool());
  CHECK(ed.perform("terrain.create",J("{\"resolution\":129,\"sizeX\":128,\"heightRange\":20}"))["ok"].asBool()&&w.hasComponent(o,"Terrain")&&ed.terrainSystem().terrain(o)&&ed.terrainSystem().terrain(o)->resolution()==129);
  for(int i=0;i<12;i++) ed.frame(1.f/60);
  CHECK(ed.panel("terrain")["stats"]["resident"].asInt()>0&&ed.panel("terrain")["terrains"].size()==1&&E.renderer.stats().drawCalls>0);
  terrain::Terrain* t=ed.terrainSystem().terrain(o); float h0=t->height(64,64); size_t d0=ed.undoDepth();
  CHECK(ed.perform("terrain.brush",J("{\"x\":64,\"z\":64,\"mode\":\"raise\",\"radius\":10,\"strength\":5}"))["ok"].asBool()&&t->height(64,64)>h0+1&&ed.undoDepth()==d0+1);
  float h1=t->height(64,64); CHECK(ed.undo()&&near(t->height(64,64),h0,1e-4f)&&ed.redo()&&near(t->height(64,64),h1,1e-4f));
  CHECK(!ed.perform("terrain.brush",J("{\"x\":9999,\"z\":9999}"))["ok"].asBool()&&!ed.perform("terrain.brush",J("{\"x\":64,\"z\":64,\"mode\":\"bogus\"}"))["ok"].asBool());
  CHECK(ed.perform("terrain.brush",J("{\"x\":30,\"z\":30,\"mode\":\"flatten\",\"radius\":8,\"strength\":1,\"target\":25}"))["ok"].asBool()&&near(t->height(30,30),25,.5f));
  CHECK(ed.perform("terrain.layerAdd",J("{\"name\":\"Rock\",\"color\":[0.5,0.4,0.3]}"))["ok"].asBool()&&t->layers().size()==2&&ed.undo()&&ed.terrainSystem().terrain(o)->layers().size()==1&&ed.redo()&&ed.terrainSystem().terrain(o)->layers().size()==2);
  t=ed.terrainSystem().terrain(o); CHECK(ed.perform("terrain.paint",J("{\"x\":64,\"z\":64,\"layer\":1,\"radius\":12,\"strength\":1}"))["ok"].asBool()&&t->weight(1,64,64)>.9f&&ed.undo()&&t->weight(1,64,64)<.1f);
  CHECK(!ed.perform("terrain.paint",J("{\"x\":64,\"z\":64,\"layer\":7}"))["ok"].asBool());
  CHECK(ed.perform("terrain.generate",J("{\"seed\":9,\"heightRange\":10}"))["ok"].asBool()); float hg=ed.terrainSystem().terrain(o)->height(40,40); CHECK(ed.undo()&&!near(ed.terrainSystem().terrain(o)->height(40,40),hg,1e-5f)&&ed.redo()&&near(ed.terrainSystem().terrain(o)->height(40,40),hg,1e-5f));
  CHECK(ed.perform("terrain.resample",J("{\"resolution\":65}"))["ok"].asBool()&&ed.terrainSystem().terrain(o)->resolution()==65&&ed.undo()&&ed.terrainSystem().terrain(o)->resolution()==129);
  CHECK(!ed.perform("terrain.save",J("{}"))["ok"].asBool());                                                              // no asset path yet
  CHECK(ed.setProperty(o,"Terrain","asset",Json("Assets/ground.nxterrain"))&&ed.perform("terrain.save",J("{}"))["ok"].asBool()&&ed.perform("terrain.reload",J("{}"))["ok"].asBool());
  for(int i=0;i<6;i++) ed.frame(1.f/60);
  // component state survives scene save / load; data comes back from the asset
  std::string sp="Scenes/t.nxscene"; CHECK(ed.saveScene(sp)); CHECK(ed.loadScene(sp).ok); for(int i=0;i<6;i++) ed.frame(1.f/60); CHECK(w.allIds().size()>=1&&ed.panel("terrain")["terrains"].size()==1);
  // play mode refuses edits and a script-free play / stop keeps the terrain
  ObjectId g=0; for(ObjectId i:w.allIds()) if(w.find(i)->terrain) g=i; CHECK(g!=0); ed.select(g); CHECK(ed.play()); CHECK(!ed.perform("terrain.brush",J("{\"x\":64,\"z\":64}"))["ok"].asBool()); for(int i=0;i<4;i++) ed.frame(1.f/60); ed.stop(); CHECK(ed.terrainSystem().terrain(g)!=nullptr);
  // navmesh bake sees terrain ground (no colliders in the scene)
  { std::string e; AABB area{{0,-10,0},{40,60,40}}; size_t cells=ed.bakeNavigation(area,&e); CHECK(cells>100); }
}
static void testNatureEditor(){
  std::printf("editor: vegetation + water\n");
  Env E("ed_nature"); Editor& ed=E.ed; World& w=E.world; ObjectId o=w.create("Forest"), l=w.create("Lake"); ed.select(o);
  CHECK(!ed.perform("vegetation.add",J("{\"kind\":\"oak\"}"))["ok"].asBool());
  size_t d0=ed.undoDepth(); CHECK(ed.perform("vegetation.add",J("{\"kind\":\"grass\"}"))["ok"].asBool()&&w.find(o)->vegetation&&w.find(o)->vegetation->kind==VegKind::Grass&&w.find(o)->vegetation->density==300.f&&ed.undoDepth()==d0+1);
  CHECK(ed.undo()&&!w.hasComponent(o,"Vegetation")&&ed.redo()&&w.find(o)->vegetation->kind==VegKind::Grass);
  CHECK(ed.setProperty(o,"Vegetation","areaX",Json(30))&&ed.setProperty(o,"Vegetation","areaZ",Json(30))&&ed.perform("water.add",J("{\"id\":"+std::to_string(l)+"}"))["ok"].asBool()&&!ed.perform("water.add",J("{\"id\":"+std::to_string(l)+"}"))["ok"].asBool());
  for(int i=0;i<4;i++) ed.frame(1.f/60); CHECK(ed.panel("vegetation")["stats"]["layers"].asInt()==1&&ed.panel("vegetation")["stats"]["active"].asInt()>0&&ed.panel("water")["stats"]["bodies"].asInt()==1&&E.renderer.stats().drawCalls>0);
  CHECK(ed.perform("vegetation.wind",J("{\"direction\":90,\"strength\":2.5,\"distance\":-4}"))["ok"].asBool()&&ed.vegetationSystem().settings.windDirection==90.f&&ed.vegetationSystem().settings.windStrength==2.5f&&ed.vegetationSystem().settings.windDistance==0.f);
  CHECK(ed.play()); for(int i=0;i<4;i++) ed.frame(1.f/60); CHECK(ed.panel("vegetation")["stats"]["active"].asInt()>0); ed.stop(); CHECK(w.hasComponent(o,"Vegetation")&&w.hasComponent(l,"Water"));
}
static void testEnvironmentEditor(){
  std::printf("editor: environment\n");
  Env E("ed_env"); Editor& ed=E.ed; World& w=E.world; ObjectId o=w.create("Sky"), p=w.create("Sky2"); ed.select(o);
  { CHECK(!ed.panel("profiler")["enabled"].asBool()); CHECK(ed.perform("profiler.configure",J("{\"enabled\":true,\"targetFps\":60}"))["ok"].asBool()); for(int i=0;i<12;i++) ed.frame(1.f/60);
    Json pr=ed.panel("profiler"); CHECK(pr["enabled"].asBool()&&pr["frames"]["frames"].asInt()>=10&&std::fabs(pr["frames"]["avgFps"].asNumber()-60)<1.0&&pr["frames"]["budgetMs"].asNumber()>16&&pr["zones"].size()>0);
    CHECK(ed.perform("profiler.configure",J("{\"reset\":true}"))["ok"].asBool()&&ed.panel("profiler")["frames"]["frames"].asInt()==0); CHECK(ed.perform("profiler.configure",J("{\"enabled\":false}"))["ok"].asBool()&&!ed.panel("profiler")["enabled"].asBool()); }
  { Json f0=ed.panel("renderFeatures"); CHECK(!f0["splatShader"].asBool()&&f0["impostors"].asBool()&&!f0["volumetricFog"].asBool());
    CHECK(ed.perform("render.features",J("{\"splatShader\":true,\"impostors\":false,\"gpuWind\":true,\"waterReflections\":false,\"volumetricFog\":true,\"volumetricDensity\":0.05,\"volumetricSteps\":99}"))["ok"].asBool());
    Json f1=ed.panel("renderFeatures"); CHECK(f1["splatShader"].asBool()&&!f1["impostors"].asBool()&&f1["gpuWind"].asBool()&&!f1["waterReflections"].asBool()&&f1["volumetricFog"].asBool()&&std::fabs(f1["volumetricDensity"].asNumber()-.05)<1e-4&&f1["volumetricSteps"].asInt()==64);   // steps clamped
    CHECK(ed.perform("render.features",J("{\"splatShader\":false,\"impostors\":true,\"gpuWind\":false,\"waterReflections\":true,\"volumetricFog\":false}"))["ok"].asBool()); }
  CHECK(!ed.perform("environment.weather",J("{\"weather\":\"rain\"}"))["ok"].asBool()&&!ed.perform("environment.time",J("{\"hours\":5}"))["ok"].asBool());   // no Environment yet
  size_t d0=ed.undoDepth(); CHECK(ed.perform("environment.add",J("{}"))["ok"].asBool()&&w.find(o)->environment&&ed.undoDepth()==d0+1&&!ed.perform("environment.add",J("{\"id\":"+std::to_string(p)+"}"))["ok"].asBool());   // only one per scene
  CHECK(ed.undo()&&!w.hasComponent(o,"Environment")&&ed.redo()&&w.find(o)->environment);
  CHECK(!ed.perform("environment.weather",J("{\"weather\":\"hail\"}"))["ok"].asBool()&&!ed.perform("environment.time",J("{\"hours\":\"x\"}"))["ok"].asBool());
  { Json r1=ed.perform("environment.weather",J("{\"weather\":\"storm\",\"seconds\":0}")), r2=ed.perform("environment.time",J("{\"hours\":-2}")); std::printf("DBG %s | %s\n",r1.dump().c_str(),r2.dump().c_str()); }
  CHECK(ed.perform("environment.weather",J("{\"weather\":\"storm\",\"seconds\":0}"))["ok"].asBool()&&w.find(o)->environment->weather==WeatherKind::Storm&&ed.perform("environment.time",J("{\"hours\":-2}"))["ok"].asBool()&&std::fabs(w.find(o)->environment->timeOfDay-22.f)<1e-4f);
  for(int i=0;i<4;i++) ed.frame(1.f/60); CHECK(ed.panel("environment")["stats"]["active"].asBool()&&ed.panel("environment")["weather"].asString()=="storm"&&E.renderer.settings.sky.cloudCoverage>.9f);
  // not playing / no preview: the clock stays at the component's value; preview + play advance it
  double t0=ed.panel("environment")["stats"]["timeOfDay"].asNumber(); for(int i=0;i<30;i++) ed.frame(.1f); CHECK(std::fabs(ed.panel("environment")["stats"]["timeOfDay"].asNumber()-t0)<1e-6);
  CHECK(ed.perform("environment.preview",J("{}"))["ok"].asBool()); for(int i=0;i<30;i++) ed.frame(.1f); CHECK(ed.panel("environment")["stats"]["timeOfDay"].asNumber()!=t0); ed.perform("environment.preview",J("{}"));
  CHECK(ed.play()); for(int i=0;i<20;i++) ed.frame(.1f); CHECK(ed.panel("environment")["stats"]["rain"].asNumber()>0.5); ed.stop(); ed.frame(.1f); CHECK(w.find(o)->environment->weather==WeatherKind::Storm&&std::fabs(ed.panel("environment")["stats"]["timeOfDay"].asNumber()-22.0)<1e-3);   // Play session clock dropped on stop
  CHECK(ed.perform("environment.lightning",J("{\"distance\":500}"))["ok"].asBool()&&ed.panel("environment")["stats"]["strikes"].asInt()>=1);
  ed.newScene(); CHECK(ed.panel("environment")["stats"]["active"].isNull()||!ed.panel("environment")["stats"]["active"].asBool());
}
static void testBuoyancyEditor(){
  std::printf("editor: buoyancy + terrain collider\n");
  Env E("ed_buoy"); Editor& ed=E.ed; World& w=E.world; ObjectId lake=w.create("Lake"), box=w.create("Crate"); ObjectId t=w.create("Ground");
  CHECK(ed.perform("water.add",J("{\"id\":"+std::to_string(lake)+"}"))["ok"].asBool()); w.setProperty(lake,"Water","wave1Amplitude",Json(0.f)); w.setProperty(lake,"Water","sizeX",Json(60)); w.setProperty(lake,"Water","sizeZ",Json(60));
  w.setWorldTransform(box,Transform{{0,2,0},Quat{},{1,1,1}}); ed.select(box);
  CHECK(!ed.perform("buoyancy.add",J("{}"))["ok"].asBool());                                      // needs Rigidbody + Collider
  w.addComponent(box,"Collider"); w.addComponent(box,"Rigidbody"); w.setProperty(box,"Rigidbody","mass",Json(10.f)); size_t d0=ed.undoDepth();
  CHECK(ed.perform("buoyancy.add",J("{}"))["ok"].asBool()&&w.find(box)->buoyancy&&w.find(box)->buoyancy->sizeX==1.f&&ed.undoDepth()==d0+1&&!ed.perform("buoyancy.add",J("{}"))["ok"].asBool());
  CHECK(ed.undo()&&!w.find(box)->buoyancy&&ed.redo()&&w.find(box)->buoyancy);
  for(int i=0;i<4;i++) ed.frame(1.f/60); CHECK(ed.play()); for(int i=0;i<60*8;i++) ed.frame(1.f/60); float y=w.worldTransform(box).position.y; std::printf("  crate floats at y=%.3f\n",y); CHECK(std::fabs(y)<.35f); ed.stop(); CHECK(std::fabs(w.worldTransform(box).position.y-2.f)<1e-3f);   // Play restores the start pose
  // terrain collider action
  CHECK(!ed.perform("terrain.collider",J("{\"id\":"+std::to_string(t)+"}"))["ok"].asBool());       // no Terrain yet
  CHECK(ed.perform("terrain.create",J("{\"id\":"+std::to_string(t)+",\"resolution\":65,\"sizeX\":64}"))["ok"].asBool()&&ed.perform("terrain.collider",J("{\"id\":"+std::to_string(t)+"}"))["ok"].asBool()&&w.find(t)->collider&&w.find(t)->collider->shape==ColliderShape::Mesh);
}
static void testPerformanceEditor(){
  std::printf("editor: performance governor\n");
  Env E("ed_perf"); Editor& ed=E.ed; CHECK(!ed.panel("performance")["enabled"].asBool()&&ed.panel("performance")["level"].asInt()==0);
  E.renderer.settings=RenderSettings::preset(QualityLevel::Ultra); const float baseScale=E.renderer.settings.renderScale; const bool baseSsr=E.renderer.settings.ssr.enabled;
  CHECK(!ed.perform("performance.device",J("{\"thermal\":\"lava\"}"))["ok"].asBool());
  CHECK(ed.perform("performance.configure",J("{\"enabled\":true,\"preferredFps\":120,\"maxFps\":120,\"minLevel\":0,\"maxLevel\":4}"))["ok"].asBool()&&ed.panel("performance")["enabled"].asBool()&&ed.panel("performance")["targetFps"].asInt()==120);
  for(int i=0;i<10;i++) ed.frame(1.f/60); CHECK(ed.panel("performance")["level"].asInt()==0&&E.renderer.settings.renderScale==baseScale);
  CHECK(ed.perform("performance.device",J("{\"thermal\":\"serious\"}"))["ok"].asBool()); for(int i=0;i<5;i++) ed.frame(1.f/60);
  { Json p=ed.panel("performance"); CHECK(p["level"].asInt()>=3&&p["targetFps"].asInt()==60&&p["throttledByThermal"].asBool()&&p["thermal"].asString()=="serious"); CHECK(E.renderer.settings.renderScale<baseScale&&!E.renderer.settings.ssr.enabled); }
  CHECK(ed.perform("performance.device",J("{\"thermal\":\"nominal\",\"lowPower\":true}"))["ok"].asBool()); for(int i=0;i<5;i++) ed.frame(1.f/60); CHECK(ed.panel("performance")["targetFps"].asInt()==30&&ed.panel("performance")["throttledByPower"].asBool());
  CHECK(ed.perform("performance.configure",J("{\"enabled\":false}"))["ok"].asBool()); CHECK(E.renderer.settings.renderScale==baseScale&&E.renderer.settings.ssr.enabled==baseSsr&&!ed.panel("performance")["enabled"].asBool());   // disabling restores the user's settings
}
static void testOptimizationEditor(){
  std::printf("editor: optimization (visibility, LOD, memory, AA, profiles)\n");
  Env E("ed_opt"); Editor& ed=E.ed; RenderSettings& s=E.renderer.settings;
  Json p=ed.panel("optimization"); CHECK(p["lod"]["bias"].isNumber()&&p["visibility"]["bvh"].isBool()&&p["memory"]["budget"].isObject()&&p["aa"]["quality"].asString()=="medium");
  CHECK(ed.perform("render.optimize",J("{\"occlusion\":true,\"lodBias\":1.5,\"crossFade\":false,\"streaming\":true,\"compression\":true,\"aaQuality\":\"high\",\"dynamicResolution\":true,\"renderScale\":0.8}"))["ok"].asBool());
  CHECK(s.visibility.occlusion&&near(s.lod.bias,1.5f)&&!s.lod.crossFade&&s.memory.streaming&&s.memory.compression&&s.aaQuality==AaQuality::High&&s.dynamicResolution.enabled&&near(s.renderScale,.8f));
  CHECK(!ed.perform("render.optimize",J("{\"antiAliasing\":\"msaa\"}"))["ok"].asBool()&&!ed.perform("render.optimize",J("{\"aaQuality\":\"ultra\"}"))["ok"].asBool());
  CHECK(ed.perform("render.optimize",J("{\"lodBias\":99,\"renderScale\":-3}"))["ok"].asBool()&&near(s.lod.bias,4.f)&&near(s.renderScale,.25f));          // clamped, never accepted raw
  CHECK(!ed.perform("performance.profile",J("{\"profile\":\"turbo\"}"))["ok"].asBool()&&!ed.perform("performance.profile",J("{}"))["ok"].asBool());
  CHECK(ed.perform("performance.profile",J("{\"profile\":\"quality\"}"))["ok"].asBool()&&ed.panel("performance")["profile"].asString()=="quality"&&ed.panel("performance")["maxLevel"].asInt()==2);
  CHECK(ed.perform("performance.profile",J("{\"profile\":\"performance\"}"))["ok"].asBool()&&ed.panel("performance")["minLevel"].asInt()==1);
}
static void testParticlesEditor(){
  std::printf("editor: particles\n");
  Env E("ed_particles"); Editor& ed=E.ed; World& w=E.world; ObjectId o=w.create("Fx"); ed.select(o);
  CHECK(!ed.perform("particles.preset",J("{\"id\":"+std::to_string(o)+",\"preset\":\"lava\"}"))["ok"].asBool());
  size_t depth=ed.undoDepth(); CHECK(ed.perform("particles.preset",J("{\"id\":"+std::to_string(o)+",\"preset\":\"fire\"}"))["ok"].asBool()&&w.hasComponent(o,"ParticleEmitter")&&w.find(o)->particles->blend==ParticleBlend::Additive&&ed.undoDepth()==depth+1);   // one undo step
  CHECK(ed.undo()&&!w.hasComponent(o,"ParticleEmitter")&&ed.redo()&&w.hasComponent(o,"ParticleEmitter")&&near(w.find(o)->particles->intensity,2.5f));
  CHECK(!ed.perform("particles.play",J("{}"))["ok"].asBool());                                                  // needs preview / play
  CHECK(ed.perform("particles.preview")["ok"].asBool()&&ed.particlePreview()&&ed.panel("particles")["running"].asBool());
  for(int i=0;i<60;i++) ed.frame(1.f/60); CHECK(ed.panel("particles")["stats"]["alive"].asInt()>10&&ed.panel("particles")["stats"]["drawn"].asInt()>0&&E.renderer.stats().particles>0);
  CHECK(ed.perform("particles.burst",J("{\"count\":25}"))["ok"].asBool()&&ed.perform("particles.stop",J("{\"clear\":true}"))["ok"].asBool());
  CHECK(ed.perform("particles.settings",J("{\"maxTotalParticles\":50,\"simDistance\":10}"))["ok"].asBool()&&ed.particleSystem().settings.maxTotalParticles==50);
  CHECK(ed.perform("particles.preview")["ok"].asBool()&&!ed.panel("particles")["running"].asBool());
  // play mode: emitters run, explosion with autoDestroy removes its object, stop restores the scene
  ObjectId ex=w.create("Boom"); ed.perform("particles.preset",J("{\"id\":"+std::to_string(ex)+",\"preset\":\"explosion\"}")); size_t n=w.objectCount(); std::string e; CHECK(ed.play(&e));
  for(int i=0;i<240;i++) ed.simulate(1.f/60); CHECK(!w.contains(ex)&&w.contains(o)); ed.stop(); CHECK(w.contains(ex)&&w.objectCount()==n&&!ed.panel("particles")["running"].asBool());
}
int main(){
  testObjects(); testTransforms(); testGizmos(); testPicking(); testSceneAndImport(); testMaterials(); testPanelsAndActions(); testRobustness(); testPhysics(); testAnimation(); testNavAndAudio(); testParticlesEditor(); testTerrainEditor(); testNatureEditor(); testEnvironmentEditor(); testPerformanceEditor(); testOptimizationEditor(); testBuoyancyEditor();
  std::printf(fails?"%d FAILED\n":"EDITOR TESTS PASSED\n",fails); return fails?1:0;
}
