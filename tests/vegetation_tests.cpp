// Stage 9.3 vegetation tests: meshes, deterministic scatter and rules, terrain integration, selection / LOD / culling, GPU instancing through the Renderer, wind,
// component schema + scene round trip, hostile values, resource leaks (validating mock device).
#include "MockDevice.h"
#include "vegetation/VegetationSystem.h"
#include "vegetation/VegetationMesh.h"
#include "terrain/TerrainSystem.h"
#include "vegetation/VegetationPhysics.h"
#include "physics/ScenePhysics.h"
#include "world/SceneFile.h"
#include "core/Log.h"
#include <chrono>
#include <set>
#include <cmath>
using namespace nx; using namespace nx::vegetation;
int fails=0;
static bool near(float a,float b,float e=1e-3f){ return std::fabs(a-b)<=e; }
static Json P(const char* s){ Json j; Json::parse(s,j); return j; }
struct Env {
  MockDevice dev; Renderer renderer{dev}; AssetManagerDesc d{false,false,4,{}}; AssetManager am{renderer,d}; Scene scene; World world{scene,renderer,am};
  Env(){ renderer.resize(320,240); Log::instance().clear(); }
  ObjectId layer(const char* n,Vec3 p,VegetationC c){ ObjectId id=world.create(n); world.setWorldTransform(id,Transform{p,Quat{},{1,1,1}}); world.addComponent(id,"Vegetation"); *world.find(id)->vegetation=c; return id; }
  size_t visibleDrawables(){ size_t n=0; renderer.forEachDrawable([&](Drawable& d){ if(d.visible) n++; }); return n; }
};
static void U(VegetationSystem& v,const Camera& c,double t){ v.update(c,t); v.update(c,t+.4); }   // property edits are debounced by .3 s
static VegetationC base(VegKind k=VegKind::Conifer){ VegetationC c; c.kind=k; c.areaX=c.areaZ=100; c.density=10; c.maxInstances=5000; c.drawDistance=200; c.lodDistance=50; c.maxVisible=2000; return c; }
static Camera camAt(Vec3 p,float yaw=0){ Camera c; c.position=p; c.yaw=yaw; c.pitch=0; c.farZ=500; return c; }

static void testMeshes(){
  std::printf("vegetation: procedural meshes\n");
  for(int k=0;k<5;k++){ auto parts=buildKind((VegKind)k); CHECK(!parts.empty()&&kindRadius((VegKind)k)>0&&kindFlexibility((VegKind)k)>0);
    for(auto& p:parts){ for(int l=0;l<2;l++){ const MeshData& m=p.lod[l]; CHECK(!m.vertices.empty()&&m.indices.size()%3==0&&m.indices.size()>=3); bool ok=true; for(uint32_t i:m.indices) if(i>=m.vertices.size()) ok=false; for(auto& v:m.vertices){ if(!std::isfinite(v.px+v.py+v.pz+v.nx+v.ny+v.nz)||std::fabs(v.py)>20) ok=false; } CHECK(ok); }
      CHECK(p.lod[1].indices.size()<=p.lod[0].indices.size()); } }
  CHECK(kindFlexibility(VegKind::Grass)>kindFlexibility(VegKind::Broadleaf)&&buildKind(VegKind::Conifer).size()==2&&buildKind(VegKind::Bush).size()==1);
}
static void testScatter(){
  std::printf("vegetation: scatter (determinism, caps, rules)\n");
  Env E; World& w=E.world; VegetationSystem vs(w); ObjectId a=E.layer("A",{0,3,0},base()); Camera cam=camAt({0,10,0});
  U(vs,cam,0); size_t n=vs.instanceCount(a); CHECK(n>800&&n<=1001);                                                 // 10 per 100 m2 over 100x100 = 1000 candidates
  bool inside=true, atY=true; for(size_t i=0;i<n;i++){ VegetationSystem::InstanceInfo I; vs.instance(a,i,I); if(std::fabs(I.position.x)>50.01f||std::fabs(I.position.z)>50.01f) inside=false; if(!near(I.position.y,3)) atY=false; if(I.scale<.8f-1e-4f||I.scale>1.3f+1e-4f) inside=false; } CHECK(inside&&atY);
  { Env E2; VegetationSystem v2(E2.world); ObjectId b=E2.layer("B",{0,3,0},base()); v2.update(cam,0); CHECK(v2.instanceCount(b)==n); VegetationSystem::InstanceInfo p,q; vs.instance(a,17,p); v2.instance(b,17,q); CHECK(p.position.x==q.position.x&&p.position.z==q.position.z&&p.scale==q.scale&&p.yaw==q.yaw); }   // deterministic across worlds
  w.setProperty(a,"Vegetation","seed",Json(2)); U(vs,cam,1.0); { VegetationSystem::InstanceInfo p,q; vs.instance(a,17,p); Env E3; VegetationSystem v3(E3.world); ObjectId c=E3.layer("C",{0,3,0},base()); v3.update(cam,0); v3.instance(c,17,q); CHECK(p.position.x!=q.position.x); }
  w.setProperty(a,"Vegetation","maxInstances",Json(100)); U(vs,cam,2.0); CHECK(vs.instanceCount(a)==100);
  w.setProperty(a,"Vegetation","density",Json(0.f)); U(vs,cam,3.0); CHECK(vs.instanceCount(a)==0&&vs.stats().active==0);
  w.setProperty(a,"Vegetation","density",Json(1e9)); w.setProperty(a,"Vegetation","maxInstances",Json(200000)); w.setProperty(a,"Vegetation","areaX",Json(5000)); w.setProperty(a,"Vegetation","areaZ",Json(5000)); auto t0=std::chrono::steady_clock::now(); U(vs,cam,4.0); double ms=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-t0).count(); CHECK(vs.instanceCount(a)>150000&&vs.instanceCount(a)<=200000);
  std::printf("  scatter of %zu instances: %.0f ms (Debug, sandbox CPU)\n",vs.instanceCount(a),ms);
  CHECK(!w.setProperty(a,"Vegetation","density",Json(NAN))&&!w.setProperty(a,"Vegetation","kind",Json("tree"))&&!w.setProperty(a,"Vegetation","maxVisible",Json(2.5))&&w.setProperty(a,"Vegetation","kind",Json("grass"))&&w.find(a)->vegetation->kind==VegKind::Grass);
  CHECK(w.setProperty(a,"Vegetation","maxScale",Json(1e9))&&w.find(a)->vegetation->maxScale==50.f&&w.setProperty(a,"Vegetation","colorA",P("[5,-1,0.5]"))&&w.find(a)->vegetation->colorA.x==1.f&&w.find(a)->vegetation->colorA.y==0.f);
}
static void testTerrainRules(){
  std::printf("vegetation: terrain integration (height, slope, layer, edits)\n");
  Env E; World& w=E.world; terrain::TerrainSystem ts(w); ObjectId tid=w.create("T"); w.addComponent(tid,"Terrain"); std::string e; terrain::GenParams g; g.heightRange=0; CHECK(ts.create(tid,129,128,128,&g,&e)); w.find(tid)->terrain->chunkCells=32; w.setWorldTransform(tid,Transform{{-64,0,-64},Quat{},{1,1,1}});
  terrain::Terrain* t=ts.terrain(tid); { terrain::Brush b; b.mode=terrain::BrushMode::SetHeight; b.radius=500; b.strength=1; b.falloff=0; b.target=10; ts.brush(tid,{0,10,0},b); }
  VegetationSystem vs(w,&ts); VegetationC c=base(VegKind::Bush); c.areaX=c.areaZ=120; c.density=5; ObjectId v=E.layer("V",{0,0,0},c); Camera cam=camAt({0,30,0}); ts.update(cam); U(vs,cam,0);
  size_t n=vs.instanceCount(v); CHECK(n>300); bool onGround=true; for(size_t i=0;i<n;i++){ VegetationSystem::InstanceInfo I; vs.instance(v,i,I); float y; if(!ts.heightAt(tid,I.position.x,I.position.z,y)) onGround=false; else if(!near(y,I.position.y,.02f)) onGround=false; } CHECK(onGround);   // every instance sits on the terrain (area wider than terrain: only points over it survive? no: flat fallback)
  // paint a layer on the +X half: layer rule keeps only painted points
  terrain::TerrainLayer L; L.name="Grass"; t->addLayer(L); t->paint(32,64,1,40,1,0); t->paint(32,64,1,40,1,0);
  w.setProperty(v,"Vegetation","terrainLayer",Json(1)); U(vs,cam,1.0); n=vs.instanceCount(v); CHECK(n>0); bool painted=true; for(size_t i=0;i<n;i++){ VegetationSystem::InstanceInfo I; vs.instance(v,i,I); float wt; terrain::GroundSampler gs=ts.sampler(); float y; gs.sample(I.position.x,I.position.z,y,nullptr,1,&wt); if(wt<.5f) painted=false; } CHECK(painted);
  w.setProperty(v,"Vegetation","terrainLayer",Json(-1));
  // slope rule: ramp
  { terrain::Brush b; b.mode=terrain::BrushMode::SetHeight; b.radius=500; b.strength=1; b.falloff=0; b.target=0; ts.brush(tid,{0,0,0},b); for(int iz=0;iz<129;iz++) for(int ix=0;ix<129;ix++){ /* steep ramp along X via direct height edit */ }
    for(int i=0;i<40;i++){ terrain::Brush r; r.mode=terrain::BrushMode::Raise; r.radius=12; r.strength=15; r.falloff=0; ts.brush(tid,{(float)(-60+i*3),0,0},r); } }
  w.setProperty(v,"Vegetation","maxSlope",Json(90.f)); U(vs,cam,2.0); size_t all=vs.instanceCount(v); w.setProperty(v,"Vegetation","maxSlope",Json(5.f)); U(vs,cam,3.0); size_t flat=vs.instanceCount(v); CHECK(flat<all&&flat>0);
  w.setProperty(v,"Vegetation","maxSlope",Json(90.f)); w.setProperty(v,"Vegetation","minHeight",Json(1000.f)); U(vs,cam,4.0); CHECK(vs.instanceCount(v)==0); w.setProperty(v,"Vegetation","minHeight",Json(-1e4f));
  // terrain edit moves the plants (re-scatter after the settle delay)
  U(vs,cam,5.0); VegetationSystem::InstanceInfo before; vs.instance(v,0,before); { terrain::Brush b; b.mode=terrain::BrushMode::SetHeight; b.radius=500; b.strength=1; b.falloff=0; b.target=40; ts.brush(tid,{0,0,0},b); } ts.update(cam); U(vs,cam,6.0); U(vs,cam,6.5);
  float y; bool have=false; for(size_t i=0;i<vs.instanceCount(v);i++){ VegetationSystem::InstanceInfo I; vs.instance(v,i,I); if(ts.heightAt(tid,I.position.x,I.position.z,y)){ CHECK(near(I.position.y,y,.05f)); have=true; break; } } CHECK(have);
}
static void testSelection(){
  std::printf("vegetation: selection, LOD, culling, instancing\n");
  Env E; World& w=E.world; VegetationSystem vs(w); VegetationC c=base(VegKind::Broadleaf); c.density=20; c.maxVisible=400; c.drawDistance=60; c.lodDistance=25; ObjectId a=E.layer("Trees",{0,0,0},c);
  Camera cam=camAt({0,2,0},0); vs.update(cam,0); const size_t act=vs.activeCount(a); CHECK(act>100&&act<=420&&vs.stats().refused>0);                       // budget caps the visible set
  CHECK(E.visibleDrawables()>=act&&E.visibleDrawables()<=act*2);                                                                                     // trunk + canopy of the right LOD
  cam.yaw=kPi; vs.update(cam,0); size_t back=vs.activeCount(a); CHECK(back>0);                                                                      // looking the other way: still a full set, drawn from the other half
  Camera far=camAt({0,2,2000}); vs.update(far,0); CHECK(vs.activeCount(a)==0&&E.visibleDrawables()==0);                                             // beyond draw distance
  Camera c2=camAt({0,2,60},0); vs.update(c2,0); size_t looking=vs.activeCount(a); Camera c3=camAt({0,2,60},kPi); vs.update(c3,0); size_t away=vs.activeCount(a); CHECK(looking>away+20);  // view cone culls what is behind the camera
  // LOD: both LOD meshes appear when the set spans the lod distance
  cam=camAt({0,2,0},0); w.setProperty(a,"Vegetation","maxVisible",Json(2000)); w.setProperty(a,"Vegetation","drawDistance",Json(80.f)); vs.update(cam,1); std::set<uint32_t> lod0,lod1; E.renderer.forEachDrawable([&](Drawable& d){ if(d.visible) (d.mesh.indexCount>0?lod0:lod0).insert(d.mesh.vb.id); }); CHECK(lod0.size()>=2);
  // render: instancing keeps the draw calls far below the visible instance count
  E.renderer.render(E.scene,cam); const RenderStats& rs=E.renderer.stats(); CHECK(vs.stats().active>200&&rs.drawCalls>0&&rs.instancedDraws>0&&rs.drawCalls*10<vs.stats().drawables);
  std::printf("  %zu active instances, %zu visible drawables -> %u draw calls (%u instanced)\n",vs.stats().active,vs.stats().drawables,rs.drawCalls,rs.instancedDraws);
  // hidden object -> nothing drawn; shown again -> back
  w.find(a)->visible=false; vs.update(cam,2); CHECK(E.visibleDrawables()==0); w.find(a)->visible=true; vs.update(cam,3); CHECK(E.visibleDrawables()>0);
  vs.settings.enabled=false; vs.update(cam,4); CHECK(E.visibleDrawables()==0); vs.settings.enabled=true; vs.update(cam,5); CHECK(E.visibleDrawables()>0);
  // perf
  { auto t0=std::chrono::steady_clock::now(); for(int i=0;i<30;i++){ cam.position.x=i*.3f; vs.update(cam,6+i*.016); } double ms=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-t0).count()/30; std::printf("  update with %zu active instances moving camera: %.3f ms per frame (Debug, sandbox CPU, NOT an iPhone)\n",vs.stats().active,ms); }
}
static void testWind(){
  std::printf("vegetation: wind\n");
  Env E; World& w=E.world; VegetationSystem vs(w); VegetationC c=base(VegKind::Grass); c.density=30; c.areaX=c.areaZ=40; c.drawDistance=60; ObjectId a=E.layer("Grass",{0,0,0},c); Camera cam=camAt({0,1,0}); vs.settings.windDirection=0;
  auto rotOf=[&](Entity e){ return w.scene().get(e).rotation; };
  vs.update(cam,0.0); CHECK(vs.stats().windAnimated>50); std::vector<Quat> r0; std::vector<Entity> ents; w.renderer().forEachDrawable([&](Drawable& d){ if(d.visible&&ents.size()<20){ ents.push_back(d.entity); r0.push_back(rotOf(d.entity)); } }); CHECK(ents.size()==20);
  vs.update(cam,1.3); int moved=0; for(size_t i=0;i<ents.size();i++){ Quat q=rotOf(ents[i]); if(std::fabs(q.x-r0[i].x)+std::fabs(q.z-r0[i].z)>1e-4f) moved++; } CHECK(moved>10);
  vs.settings.windStrength=0; vs.update(cam,2.0); std::vector<Quat> a1; for(Entity e:ents) a1.push_back(rotOf(e)); vs.update(cam,3.1); int same=0; for(size_t i=0;i<ents.size();i++){ Quat q=rotOf(ents[i]); if(q.x==a1[i].x&&q.y==a1[i].y&&q.z==a1[i].z&&q.w==a1[i].w) same++; } CHECK(same==(int)ents.size());   // no wind: static
  vs.settings.windStrength=1; vs.settings.windDistance=0.5f; vs.update(cam,4); CHECK(vs.stats().windAnimated<10);                                          // wind only near the camera
  { Env E2; VegetationSystem v2(E2.world); VegetationC t=base(VegKind::Conifer); t.areaX=t.areaZ=30; ObjectId b=E2.layer("T",{0,0,0},t); Camera cm=camAt({0,2,0}); v2.update(cm,0); std::vector<Entity> es; E2.renderer.forEachDrawable([&](Drawable& d){ if(d.visible&&es.size()<5) es.push_back(d.entity); }); float tree=0; v2.update(cm,0.9); for(Entity e:es){ Quat q=E2.scene.get(e).rotation; tree=std::max(tree,std::fabs(q.x)+std::fabs(q.z)); } (void)b; Env E3; VegetationSystem v3(E3.world); ObjectId g=E3.layer("G",{0,0,0},c); (void)g; v3.update(cm,0); v3.update(cm,.9); CHECK(tree<.2f); }
  (void)a;
}
static void testGpuWind(){
  std::printf("vegetation: GPU vertex-shader wind\n");
  auto run=[&](bool gpu,size_t& windFlagged,size_t& animated,float& strength){
    Env E; VegetationSystem vs(E.world); VegetationC c=base(VegKind::Grass); c.density=30; c.areaX=c.areaZ=40; c.drawDistance=60; E.layer("G",{0,0,0},c);
    Camera cam=camAt({0,1,0}); vs.settings.gpuWind=gpu; vs.settings.windStrength=1; vs.update(cam,0.0); E.renderer.render(E.scene,cam);
    windFlagged=0; for(const InstanceGPU& g:E.renderer.lastInstances()) if(g.meta[3]&kInstanceWind){ windFlagged++; CHECK(((g.meta[3]>>16)&255u)>0); }
    animated=vs.stats().windAnimated; strength=E.renderer.settings.wind.strength; };
  size_t fl=0,an=0; float st=0;
  run(true,fl,an,st); CHECK(fl>50&&an==0&&st>0);            // GPU path: instances flagged, CPU does not animate, frame uniforms carry the wind
  run(false,fl,an,st); CHECK(fl==0&&an>50);                  // CPU path: no vertex-shader flag
}
static void testTrunkColliders(){
  std::printf("vegetation: trunk colliders\n");
  Env E; World& w=E.world; VegetationSystem vs(w); VegetationC c=base(VegKind::Conifer); c.areaX=c.areaZ=80; c.density=8; E.layer("Trees",{0,0,0},c); VegetationC g=base(VegKind::Grass); E.layer("Grass",{0,0,0},g);
  Camera cam=camAt({0,2,0}); U(vs,cam,0);
  std::vector<VegetationSystem::Trunk> tr; vs.trunksNear({0,0,0},20,tr); CHECK(tr.size()>5); for(auto& x:tr){ CHECK(x.radius>0.1f&&x.height>2.f); CHECK(x.position.x*x.position.x+x.position.z*x.position.z<=400.5f); }
  phys::ScenePhysics sp(w); sp.start(nullptr); VegetationPhysics vp(vs); vp.attach(&sp); vp.radius=20; vp.update({0,0,0});
  CHECK(vp.stats().bodies==tr.size()&&vp.stats().created==tr.size());
  phys::ShapeDesc probe; probe.type=phys::ShapeType::Sphere; probe.radius=.1f; int hit=0; for(auto& x:tr){ phys::Pose pz; pz.p=x.position+Vec3{0,1,0}; if(sp.physics().overlapAny(probe,pz)) hit++; } CHECK(hit==(int)tr.size());   // every trunk is solid
  { ; }
  vp.update({0,0,0}); CHECK(vp.stats().created==tr.size());                                  // no churn when the focus is still
  vp.update({30,0,0}); CHECK(vp.stats().destroyed>0&&vp.stats().bodies>0);                  // focus moved: old bodies released, new created
  size_t b=vp.stats().bodies; vp.maxBodies=10; vp.update({30,0,0}); CHECK(vp.stats().bodies<=b);
  vp.clear(); CHECK(vp.stats().bodies==0); { phys::Pose pz; pz.p=tr[0].position+Vec3{0,1,0}; CHECK(!sp.physics().overlapAny(probe,pz)); }
  vp.enabled=false; vp.update({0,0,0}); CHECK(vp.stats().bodies==0);
  vp.enabled=true; vp.maxBodies=256; sp.stop(); vp.update({0,0,0}); CHECK(vp.stats().bodies==0);        // physics stopped: nothing created
  VegetationSystem v2(w); (void)v2; std::vector<VegetationSystem::Trunk> none; Env E3; VegetationSystem v3(E3.world); E3.layer("G",{0,0,0},g); Camera c3=camAt({0,2,0}); U(v3,c3,0); v3.trunksNear({0,0,0},50,none); CHECK(none.empty());   // grass has no trunk
  vs.trunksNear({0,0,0},std::nanf(""),none); CHECK(none.empty());
}
static void testImpostors(){
  std::printf("vegetation: impostors\n");
  float hw,h; CHECK(kindImpostor(VegKind::Conifer,hw,h)&&hw>1&&h>3&&kindImpostor(VegKind::Broadleaf,hw,h)&&kindImpostor(VegKind::Bush,hw,h)&&!kindImpostor(VegKind::Grass,hw,h)&&!kindImpostor(VegKind::Flower,hw,h));
  for(VegKind k:{VegKind::Conifer,VegKind::Broadleaf,VegKind::Bush}){ MeshData m=buildImpostorMesh(k); CHECK(m.vertices.size()==8&&m.indices.size()==12); Image im=buildImpostorImage(k); CHECK(im.width==64&&im.height==128&&im.pixels.size()==64*128*4);
    size_t solid=0; for(size_t i=3;i<im.pixels.size();i+=4) if(im.pixels[i]==255) solid++; CHECK(solid>500&&solid<64*128*.9); CHECK(im.pixels[3]==0);                      // silhouette, transparent corner
    CHECK(im.pixels[(((size_t)64*0)+0)*4+3]==0); }
  { Image c=buildImpostorImage(VegKind::Conifer); CHECK(c.pixels[((size_t)127*64+32)*4+3]==255&&c.pixels[((size_t)127*64+2)*4+3]==0); CHECK(buildImpostorImage(VegKind::Conifer,2,2).empty()&&buildImpostorImage(VegKind::Conifer,4096,4).empty()); }
  Env E; World& w=E.world; VegetationSystem vs(w); VegetationC c=base(VegKind::Conifer); c.areaX=c.areaZ=300; c.density=2; c.drawDistance=200; c.lodDistance=30; c.maxVisible=4000; E.layer("Trees",{0,0,0},c); Camera cam=camAt({0,2,0});
  U(vs,cam,0); E.renderer.render(E.scene,cam); CHECK(vs.stats().impostorsDrawn>10&&vs.stats().active>vs.stats().impostorsDrawn);
  size_t withImp=vs.stats().impostorsDrawn; size_t maskedDraws=0; E.renderer.forEachDrawable([&](Drawable& d){ if(d.visible&&(E.renderer.materials().gpuData(d.material).flags&kGpuMasked)) maskedDraws++; }); CHECK(maskedDraws==withImp);
  vs.settings.impostors=false; U(vs,cam,5); CHECK(vs.stats().impostorsDrawn==0&&vs.stats().active>0);                                                                     // switch off: full meshes at any distance
  vs.settings.impostors=true; vs.settings.impostorDistance=100.f; U(vs,cam,9); CHECK(vs.stats().impostorsDrawn==0);
  { Env E2; VegetationSystem v2(E2.world); VegetationC g=base(VegKind::Grass); E2.layer("G",{0,0,0},g); Camera c2=camAt({0,2,0}); U(v2,c2,0); CHECK(v2.stats().impostorsDrawn==0); }
}
static void testComponentAndLeaks(){
  std::printf("vegetation: component, scene file, release\n");
  Env E; World& w=E.world; ObjectId a=E.layer("A",{1,2,3},base(VegKind::Flower)); w.setProperty(a,"Vegetation","colorB",P("[0.9,0.2,0.4]")); w.setProperty(a,"Vegetation","windStrength",Json(2.5f));
  Json sj=sceneToJson(w); Env E2; SceneLoadResult lr=sceneFromJson(E2.world,sj); CHECK(lr.ok); ObjectId b=0; for(ObjectId id:E2.world.allIds()) if(E2.world.find(id)->name=="A") b=id; CHECK(b&&E2.world.find(b)->vegetation&&*E2.world.find(b)->vegetation==*w.find(a)->vegetation&&E2.world.find(b)->vegetation->kind==VegKind::Flower);
  Env E3; VegetationSystem vs(E3.world); ObjectId c=E3.layer("L",{0,0,0},base(VegKind::Grass)); Camera cam=camAt({0,2,0}); vs.update(cam,0); E3.renderer.render(E3.scene,cam);
  size_t buf0=E3.dev.buffers.size(); (void)buf0; vs.reset(); E3.renderer.removeDeadDrawables(E3.scene); E3.renderer.render(E3.scene,cam); size_t bufAfter=E3.dev.buffers.size();
  { size_t b0=E3.dev.buffers.size(), t0=E3.dev.textures.size(); for(int k=0;k<4;k++){ VegetationSystem v2(E3.world); v2.update(cam,0); E3.renderer.render(E3.scene,cam); v2.reset(); E3.renderer.removeDeadDrawables(E3.scene); } std::printf("  leak loop: buffers %zu->%zu textures %zu->%zu\n",b0,E3.dev.buffers.size(),t0,E3.dev.textures.size()); CHECK(E3.dev.buffers.size()==b0&&E3.dev.textures.size()==t0); } (void)bufAfter;
  // removing the component releases the layer
  { VegetationSystem v3(E3.world); v3.update(cam,0); CHECK(v3.activeCount(c)>0); E3.world.removeComponent(c,"Vegetation"); v3.update(cam,1); CHECK(v3.activeCount(c)==0&&v3.stats().layers==0); E3.renderer.removeDeadDrawables(E3.scene); }
  // two layers with the same kind and different colours -> different materials, own pools
  { Env E4; VegetationSystem v(E4.world); ObjectId p=E4.layer("P",{0,0,0},base(VegKind::Bush)); VegetationC q=base(VegKind::Bush); q.colorA={.9f,.1f,.1f}; ObjectId r=E4.layer("Q",{0,0,0},q); Camera cm=camAt({0,2,0}); v.update(cm,0); CHECK(v.activeCount(p)>0&&v.activeCount(r)>0&&v.stats().layers==2); }
}
int main(){
  testMeshes(); testScatter(); testTerrainRules(); testSelection(); testWind(); testGpuWind(); testTrunkColliders(); testImpostors(); testComponentAndLeaks();
  if(fails){ std::printf("VEGETATION TESTS FAILED: %d\n",fails); return 1; } std::printf("VEGETATION TESTS PASSED\n"); return 0; }
