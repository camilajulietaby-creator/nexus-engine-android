// Stage 9.3 water tests: wave math, mesh animation + bounds, baked depth / foam texture, queries, terrain integration, freezing, release, schema (validating mock device).
#include "MockDevice.h"
#include "water/WaterSystem.h"
#include "water/BuoyancySystem.h"
#include "physics/ScenePhysics.h"
#include "world/SceneFile.h"
#include "core/Log.h"
#include <chrono>
#include <cmath>
using namespace nx; using namespace nx::water;
int fails=0;
static bool near(float a,float b,float e=1e-3f){ return std::fabs(a-b)<=e; }
static Json P(const char* s){ Json j; Json::parse(s,j); return j; }
struct Env {
  MockDevice dev; Renderer renderer{dev}; AssetManagerDesc d{false,false,4,{}}; AssetManager am{renderer,d}; Scene scene; World world{scene,renderer,am};
  Env(){ renderer.resize(320,240); Log::instance().clear(); }
  ObjectId body(const char* n,Vec3 p,WaterC c){ ObjectId id=world.create(n); world.setWorldTransform(id,Transform{p,Quat{},{1,1,1}}); world.addComponent(id,"Water"); *world.find(id)->water=c; return id; }
  const MockDevice::Tex* texOfSize(uint32_t px){ for(auto& kv:dev.textures) if(kv.second.desc.width==px&&kv.second.desc.height==px&&!kv.second.desc.renderTarget&&!kv.second.level0.empty()) return &kv.second; return nullptr; }
};
static WaterC base(){ WaterC c; c.waves[1].amplitude=c.waves[2].amplitude=0; c.sizeX=c.sizeZ=64; c.gridCells=32; c.bakeResolution=100; return c; }
static Camera camAt(Vec3 p){ Camera c; c.position=p; c.farZ=500; return c; }

static void testMath(){
  std::printf("water: Gerstner waves\n");
  WaterC c=base(); WaveSet s=WaveSet::from(c); CHECK(s.n==1&&s.maxAmplitude>0);   // only wave 1 has amplitude by default
  c.waves[1].amplitude=.1f; c.waves[1].direction=70; c.waves[2].amplitude=.05f; c.waves[2].wavelength=3; c.waves[2].direction=-40; s=WaveSet::from(c); CHECK(s.n==3&&near(s.maxAmplitude,.15f+.1f+.05f,1e-5f));
  bool bounded=true, unit=true; for(int i=0;i<2000;i++){ float x=(i*37%1000)*.7f-300, z=(i*91%1000)*.7f-300; double t=i*.137; Vec3 d,n; s.eval(x,z,t,d,&n); if(std::fabs(d.y)>s.maxAmplitude+1e-4f||std::fabs(d.x)>s.maxHorizontal+1e-4f) bounded=false; if(!near(length(n),1.f,1e-3f)||n.y<=0) unit=false; } CHECK(bounded&&unit);
  { WaterC z=base(); z.waves[0].amplitude=0; WaveSet f=WaveSet::from(z); Vec3 d,n; f.eval(3,4,10,d,&n); CHECK(f.n==0&&d.x==0&&d.y==0&&d.z==0&&near(n.y,1.f)&&f.height(3,4,10)==0); }
  { double T=2*kPi/(c.waves[0].speed*2*kPi/c.waves[0].wavelength); WaveSet one=WaveSet::from(base()); CHECK(near(one.height(5,5,1.0),one.height(5,5,1.0+T),2e-3f)); }       // periodic in time
  { WaveSet w3=s; bool ok=true; for(int i=0;i<200;i++){ float rx=i*1.3f-100, rz=i*.7f-50; double t=i*.3; Vec3 d; w3.eval(rx,rz,t,d,nullptr); float h=w3.height(rx+d.x,rz+d.z,t); if(std::fabs(h-d.y)>2e-3f) ok=false; } CHECK(ok); }   // height query == displaced mesh point
  { WaterC bad=base(); bad.waves[0].wavelength=0; bad.waves[0].speed=NAN; WaveSet b2=WaveSet::from(bad); Vec3 d; b2.eval(1,1,1,d,nullptr); CHECK(b2.n==0&&std::isfinite(d.y)); }
  { double big=1e9; WaveSet one=WaveSet::from(base()); CHECK(std::isfinite(one.height(1,2,big))&&std::fabs(one.height(1,2,big))<=one.maxAmplitude+1e-4f); }                    // huge time values stay accurate (phase wrapped)
}
static void testSystem(){
  std::printf("water: system (mesh, animation, freezing, render)\n");
  Env E; World& w=E.world; WaterSystem ws(w); WaterC c=base(); c.waves[1].amplitude=.1f; c.waves[1].direction=60; ObjectId a=E.body("Lake",{10,5,-20},c); Camera cam=camAt({10,10,-20});
  ws.update(cam,0.0); CHECK(ws.stats().bodies==1&&ws.stats().vertices==33*33&&ws.stats().animated==1&&ws.stats().bakes==1);
  { bool water=false; E.renderer.forEachDrawable([&](Drawable& d){ if((E.renderer.materials().gpuData(d.material).flags&kGpuWater)) water=true; }); CHECK(water); }   // 9.4: water material carries the GPU water flag
  float y0,y1; CHECK(ws.surfaceHeight(a,10,-20,y0)&&std::fabs(y0-5)<=.26f); ws.update(cam,1.7); CHECK(ws.surfaceHeight(a,10,-20,y1)&&!near(y0,y1,1e-4f));
  CHECK(!ws.surfaceHeight(a,100,-20,y0)&&!ws.surfaceHeight(a,10,500,y0)&&!ws.surfaceHeight(a,NAN,0,y0)&&!ws.surfaceHeight(999999,10,-20,y0));
  // drawable exists, translucent, bounds contain the waves
  size_t dr=0; AABB bb{}; E.renderer.forEachDrawable([&](Drawable& d){ dr++; bb=d.mesh.bounds; CHECK(d.dyn!=kNoSkin&&E.renderer.materials().blendMode(d.material)==BlendMode::Translucent&&d.visible); }); CHECK(dr==1&&bb.min.y<=5.001f+.0f&&bb.max.y>=5.0f&&bb.max.y<=5.26f&&bb.min.x<=-20.f&&bb.max.x>=40.f);
  E.renderer.render(E.scene,cam); CHECK(E.renderer.stats().drawCalls>0);
  // freezing: far camera keeps the last pose
  float yf; ws.surfaceHeight(a,10,-20,yf); Camera far=camAt({5000,10,0}); ws.update(far,3.3); CHECK(ws.stats().frozen==1&&ws.stats().animated==0); float yg; ws.surfaceHeight(a,10,-20,yg); CHECK(near(yf,yg,1e-6f)); ws.update(cam,3.3); float yh; ws.surfaceHeight(a,10,-20,yh); CHECK(ws.stats().animated==1&&!near(yf,yh,1e-5f));
  w.setProperty(a,"Water","animate",Json(false)); ws.update(cam,4.0); ws.update(cam,5.0); float s1,s2; ws.surfaceHeight(a,10,-20,s1); ws.update(cam,6.0); ws.surfaceHeight(a,10,-20,s2); CHECK(near(s1,s2,1e-6f)); w.setProperty(a,"Water","animate",Json(true));
  // resize / grid change rebuilds; moving the object moves the body
  w.setProperty(a,"Water","gridCells",Json(16)); ws.update(cam,7.0); CHECK(ws.stats().vertices==17*17&&ws.stats().rebuilds==1);
  w.setWorldTransform(a,Transform{{200,8,0},Quat{},{1,1,1}}); ws.update(camAt({200,12,0}),8.0); float ym; CHECK(ws.surfaceHeight(a,200,0,ym)&&std::fabs(ym-8)<=.3f&&!ws.surfaceHeight(a,10,-20,ym));
  // hidden object
  w.find(a)->visible=false; ws.update(cam,9.0); size_t vis=0; E.renderer.forEachDrawable([&](Drawable& d){ if(d.visible) vis++; }); CHECK(vis==0); w.find(a)->visible=true;
  // perf
  { WaterC big=base(); big.gridCells=200; big.waves[1].amplitude=.1f; big.waves[2].amplitude=.05f; Env E2; WaterSystem w2(E2.world); E2.body("Big",{0,0,0},big); Camera cm=camAt({0,5,0}); w2.update(cm,0); auto t0=std::chrono::steady_clock::now(); for(int i=0;i<20;i++) w2.update(cm,i*.016); double ms=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-t0).count()/20;
    std::printf("  200x200 grid (%zu vertices, 3 waves): %.2f ms per frame (Debug, sandbox CPU, NOT an iPhone)\n",w2.stats().vertices,ms); }
}
static void testBakeAndTerrain(){
  std::printf("water: depth colour, foam, terrain integration, queries\n");
  Env E; World& w=E.world; terrain::TerrainSystem ts(w); ObjectId tid=w.create("T"); w.addComponent(tid,"Terrain"); std::string e; terrain::GenParams g; g.heightRange=0; CHECK(ts.create(tid,129,64,64,&g,&e)); w.find(tid)->terrain->chunkCells=32; w.setWorldTransform(tid,Transform{{-32,0,-32},Quat{},{1,1,1}});
  { terrain::Terrain* t=ts.terrain(tid); std::vector<uint8_t> raw(129*129*2); for(int z=0;z<129;z++) for(int x=0;x<129;x++){ float u=x/128.f; uint16_t v=(uint16_t)std::lround(std::pow(u,3.f)*65535.f); raw[((size_t)z*129+x)*2]=(uint8_t)(v&255); raw[((size_t)z*129+x)*2+1]=(uint8_t)(v>>8); }
    CHECK(t->importRaw16(raw.data(),raw.size(),129,129,true,-8.f,3.f,&e)); }   // basin: ground at -8 at the -X edge, rising to +3 at the +X edge (shore)
  WaterC c=base(); c.sizeX=c.sizeZ=64; c.depthFade=6; c.shallowOpacity=.2f; c.deepOpacity=.9f; c.foamWidth=1.5f; c.foamAmount=1.f; ObjectId a=E.body("Pond",{0,0,0},c); WaterSystem ws(w,&ts); Camera cam=camAt({0,20,0}); ts.update(cam); ws.update(cam,0);
  const MockDevice::Tex* tx=E.texOfSize(100); CHECK(tx!=nullptr); if(tx){ auto px=[&](int i,int j){ return &tx->level0[((size_t)j*100+i)*4]; };
    const uint8_t* deep=px(5,50); CHECK(deep[3]>=225&&deep[3]<=232);                                                // deep end: deepOpacity .9 (229)
    const uint8_t* land=px(99,50); CHECK(land[3]==0);                                                               // above water: fully clear
    int maxA=0, firstShore=-1; for(int i=40;i<100;i++){ int a2=px(i,50)[3]; if(a2>maxA) maxA=a2; if(a2<5&&firstShore<0&&i>60) firstShore=i; } CHECK(maxA>=225);
    bool foam=false; for(int i=60;i<99;i++){ const uint8_t* p=px(i,50); if(p[3]>20&&p[0]>200&&p[1]>200) foam=true; } CHECK(foam);                // bright foam pixels near the shoreline
    const uint8_t* mid=px(30,50); CHECK(mid[2]>mid[0]); }                                                           // blue-ish water colour
  float d; CHECK(ws.terrainDepth(a,-30,0,d)&&d>6&&!ws.terrainDepth(a,300,0,d));
  float y; ObjectId which=0; CHECK(ws.surfaceAny(0,0,y,&which)&&which==a&&!ws.surfaceAny(500,0,y));
  CHECK(ws.depthAt(0,-2,0)>1.5f&&ws.depthAt(0,2,0)==0.f&&ws.depthAt(0,NAN,0)==0.f&&ws.depthAt(500,-2,0)==0.f&&ws.underwater({0,-3,0})&&!ws.underwater({0,3,0}));
  // terrain edit -> rebake after the debounce, no texture accumulation
  size_t texBefore=E.dev.textures.size(); { terrain::Brush b; b.mode=terrain::BrushMode::SetHeight; b.radius=500; b.strength=1; b.falloff=0; b.target=-1; ts.brush(tid,{0,0,0},b); } ts.update(cam); ws.update(cam,1.0); ws.update(cam,1.5);
  const MockDevice::Tex* t2=E.texOfSize(100); std::printf("  rebake: tex=%p alpha=%d textures %zu->%zu\n",(const void*)t2,t2?(int)t2->level0[(50*100+5)*4+3]:-1,texBefore,E.dev.textures.size()); CHECK(t2&&t2->level0[(50*100+5)*4+3]<225&&[&]{ int n=0; for(auto& kv:E.dev.textures) if(kv.second.desc.width==100&&!kv.second.desc.renderTarget) n++; return n==1; }());   // old baked texture was freed                                  // shallower everywhere: lower opacity
  // water without terrain: everything deep
  { Env E2; WaterSystem w2(E2.world); E2.body("W",{0,0,0},base()); w2.update(camAt({0,5,0}),0); const MockDevice::Tex* q=E2.texOfSize(100); CHECK(q&&q->level0[(50*100+50)*4+3]>=225&&q->level0[(1*100+1)*4+3]>=225); }
}
static void testComponentAndLeaks(){
  std::printf("water: component, scene file, release\n");
  Env E; World& w=E.world; ObjectId a=E.body("A",{1,2,3},base()); CHECK(w.setProperty(a,"Water","wave2Amplitude",Json(.3f))&&w.setProperty(a,"Water","deepColor",P("[0.1,0.2,0.9]"))&&w.setProperty(a,"Water","choppiness",Json(.8f)));
  CHECK(!w.setProperty(a,"Water","gridCells",Json(1.5))&&!w.setProperty(a,"Water","sizeX",Json(NAN))&&!w.setProperty(a,"Water","animate",Json(1))&&w.setProperty(a,"Water","gridCells",Json(100000))&&w.find(a)->water->gridCells==200&&w.setProperty(a,"Water","sizeX",Json(-5))&&w.find(a)->water->sizeX==1.f);
  w.setProperty(a,"Water","sizeX",Json(64)); Json sj=sceneToJson(w); Env E2; CHECK(sceneFromJson(E2.world,sj).ok); ObjectId b=0; for(ObjectId id:E2.world.allIds()) if(E2.world.find(id)->name=="A") b=id; CHECK(b&&E2.world.find(b)->water&&*E2.world.find(b)->water==*w.find(a)->water);
  Env E3; Camera cam=camAt({0,5,0}); WaterSystem v0(E3.world); E3.body("L",{0,0,0},base()); v0.update(cam,0); E3.renderer.render(E3.scene,cam); v0.reset(); E3.renderer.removeDeadDrawables(E3.scene); E3.renderer.render(E3.scene,cam);
  { size_t b0=E3.dev.buffers.size(), t0=E3.dev.textures.size(); for(int k=0;k<4;k++){ WaterSystem s(E3.world); s.update(cam,0); s.update(cam,1); E3.renderer.render(E3.scene,cam); s.reset(); E3.renderer.removeDeadDrawables(E3.scene); E3.renderer.render(E3.scene,cam); }
    std::printf("  leak loop: buffers %zu->%zu textures %zu->%zu\n",b0,E3.dev.buffers.size(),t0,E3.dev.textures.size()); CHECK(E3.dev.buffers.size()==b0&&E3.dev.textures.size()==t0); }
  { WaterSystem s(E3.world); s.update(cam,0); ObjectId id=0; for(ObjectId i:E3.world.allIds()) if(E3.world.find(i)->water) id=i; E3.world.removeComponent(id,"Water"); s.update(cam,1); CHECK(s.stats().bodies==0); float y; CHECK(!s.surfaceHeight(id,0,0,y)); E3.renderer.removeDeadDrawables(E3.scene); }
}
static ObjectId floater(Env& E,const char* n,Vec3 p,float density,Quat q=Quat{},bool plank=false){
  ObjectId id=E.world.create(n); E.world.setWorldTransform(id,Transform{p,q,{1,1,1}}); E.world.addComponent(id,"Collider"); E.world.setProperty(id,"Collider","shape",Json("box")); E.world.addComponent(id,"Rigidbody"); E.world.setProperty(id,"Rigidbody","mass",Json(10.f));
  E.world.addComponent(id,"Buoyancy"); E.world.setProperty(id,"Buoyancy","density",Json(density));
  if(plank){ E.world.setProperty(id,"Collider","size",P("[2,0.3,1.2]")); E.world.setProperty(id,"Buoyancy","sizeX",Json(2.f)); E.world.setProperty(id,"Buoyancy","sizeY",Json(.3f)); E.world.setProperty(id,"Buoyancy","sizeZ",Json(1.2f)); E.world.setProperty(id,"Buoyancy","angularDrag",Json(3.f)); } return id; }
static void simulate(Env& E,phys::ScenePhysics& sp,WaterSystem& ws,double& t,float seconds){ Camera cam=camAt({0,10,0}); for(float s=0;s<seconds;s+=1.f/60){ t+=1.0/60; ws.update(cam,t); sp.update(1.f/60); } (void)E; }
static void testBuoyancy(){
  std::printf("water: buoyancy\n");
  Env E; World& w=E.world; WaterC c=base(); c.sizeX=c.sizeZ=100; c.waves[0].amplitude=0; E.body("Sea",{0,0,0},c); WaterSystem ws(w); Camera cam=camAt({0,10,0}); ws.update(cam,0);
  ObjectId wood=floater(E,"Wood",{0,3,0},500), stone=floater(E,"Stone",{10,3,0},2500), off=floater(E,"Off",{-10,3,0},500); w.setProperty(off,"Buoyancy","enabled",Json(false)); ObjectId dry=floater(E,"Dry",{500,3,0},500);   // dry: far outside the water
  phys::ScenePhysics sp(w); BuoyancySystem bs(w,&ws); sp.start(nullptr); bs.attach(sp); double t=0;
  { float f; CHECK(bs.submergence(wood,f)&&f==0.f); CHECK(!bs.submergence(999999,f)); }
  simulate(E,sp,ws,t,12.f); float yw=w.worldTransform(wood).position.y, ys=w.worldTransform(stone).position.y, yo=w.worldTransform(off).position.y, yd=w.worldTransform(dry).position.y;
  std::printf("  after 12 s: wood y=%.3f (expected ~0), stone y=%.2f, disabled y=%.2f, dry y=%.2f\n",yw,ys,yo,yd);
  CHECK(std::fabs(yw)<.2f);                 // density 500 in 1000 water: half submerged -> centre at the surface
  CHECK(ys<-5.f);                           // density 2500: sinks
  CHECK(yo<-5.f||yo<yw-1.f);                // component disabled: no buoyancy (it only stops where its box rests: nothing below, it keeps falling)
  CHECK(yd<yw-1.f);                         // no water below: free fall
  { float f; CHECK(bs.submergence(wood,f)&&f>.3f&&f<.7f); CHECK(bs.stats().bodies==3&&bs.stats().submerged>=1); }
  // tilted object rights itself (waves of the sample points give a restoring torque)
  { Quat tilt=Quat::fromEulerDeg({35.f,0.f,20.f}); ObjectId tl=floater(E,"Tilted",{-30,0,10},400,tilt,true); sp.syncNow(); simulate(E,sp,ws,t,10.f); Quat q=w.worldTransform(tl).rotation; Vec3 up=q.rotate({0,1,0}); CHECK(up.y>.97f); }
  // drag: a fast faller is slowed in water (compare impact depth of a light vs heavy drag)
  { ObjectId a=floater(E,"A",{30,12,0},2500), b=floater(E,"B",{40,12,0},2500); w.setProperty(b,"Buoyancy","linearDrag",Json(0.f)); sp.syncNow(); simulate(E,sp,ws,t,1.9f); Vec3 va,vb; sp.linearVelocity(a,va); sp.linearVelocity(b,vb); std::printf("  sink speed with drag %.2f, without %.2f\n",va.y,vb.y); CHECK(va.y>vb.y+.5f); }   // less negative = slower
  // waves move the equilibrium: with big waves the object bobs
  { Env E2; WaterC cw=base(); cw.sizeX=cw.sizeZ=100; cw.waves[0].amplitude=.6f; cw.waves[0].wavelength=10; cw.waves[0].speed=3; E2.body("Sea",{0,0,0},cw); WaterSystem w2(E2.world); w2.update(cam,0); ObjectId b2=floater(E2,"Bob",{0,.2f,0},400,Quat{},true); phys::ScenePhysics s2(E2.world); BuoyancySystem bs2(E2.world,&w2); s2.start(nullptr); bs2.attach(s2); double t2=0; simulate(E2,s2,w2,t2,4.f);
    float lo=1e9f,hi=-1e9f; for(int i=0;i<300;i++){ simulate(E2,s2,w2,t2,1.f/60); float y=E2.world.worldTransform(b2).position.y; lo=std::min(lo,y); hi=std::max(hi,y); } std::printf("  bobbing range %.3f .. %.3f\n",lo,hi); CHECK(hi-lo>.15f&&hi-lo<3.f&&std::isfinite(lo)); bs2.detach(); s2.stop(); }
  // detach: forces stop; double attach does not double the force
  bs.detach(); bs.attach(sp); bs.attach(sp); { size_t n0=bs.stats().bodies; (void)n0; } bs.detach(); { float y0=w.worldTransform(wood).position.y; simulate(E,sp,ws,t,3.f); CHECK(w.worldTransform(wood).position.y<y0-3.f); }
  sp.stop();
  // component round trip
  { Json sj=sceneToJson(w); Env E3; CHECK(sceneFromJson(E3.world,sj).ok); int n=0; for(ObjectId id:E3.world.allIds()) if(E3.world.find(id)->buoyancy) n++; CHECK(n==7); ObjectId id=wood; CHECK(w.setProperty(id,"Buoyancy","samples",Json(99))&&w.find(id)->buoyancy->samples==5&&!w.setProperty(id,"Buoyancy","density",Json(NAN))&&w.setProperty(id,"Buoyancy","density",Json(-4))&&w.find(id)->buoyancy->density==10.f); }
}
static bool hasPass(const std::vector<std::string>& v,const char* n){ for(auto& x:v) if(x==n) return true; return false; }
static void testReflectionRefraction(){
  std::printf("water: planar reflection + refraction\n");
  Env E; WaterSystem ws(E.world); E.body("Sea",{0,3,0},base()); Camera cam=camAt({0,10,30}); cam.pitch=-.3f; E.renderer.settings=RenderSettings::preset(QualityLevel::High);
  ws.update(cam,0); CHECK(E.renderer.settings.water.planarReflection&&E.renderer.settings.water.refraction&&std::fabs(E.renderer.settings.water.reflectionHeight-3.f)<1e-4f);
  E.renderer.render(E.scene,cam); auto P=E.renderer.lastFramePasses(); const RenderStats& st=E.renderer.stats();
  CHECK(hasPass(P,"PlanarReflection")&&hasPass(P,"LightingWater")&&st.planarReflections==1&&st.refractionCopies==1&&E.dev.copies>=1);
  { int a=-1,b=-1,c=-1; for(size_t i=0;i<P.size();i++){ if(P[i]=="PlanarReflection") a=(int)i; if(P[i]=="Lighting") b=(int)i; if(P[i]=="LightingWater") c=(int)i; } CHECK(a>=0&&b>a&&c==b+1); }   // mirror first, then lighting split in two
  const MockDevice::PassRec* pr=E.dev.lastPass("PlanarReflection"); const MockDevice::PassRec* lp=E.dev.lastPass("Lighting"); CHECK(pr&&lp&&pr->w<lp->w&&pr->w>=16);
  // camera below the water plane: no mirror; water hidden: nothing runs
  Camera under=camAt({0,1,30}); ws.update(under,.1); E.renderer.render(E.scene,under); CHECK(E.renderer.stats().planarReflections==0&&E.renderer.stats().refractionCopies==1);
  E.renderer.settings.quality=QualityLevel::Medium; ws.update(cam,.2); CHECK(E.renderer.settings.water.planarReflection&&!E.renderer.settings.water.refraction);
  E.renderer.render(E.scene,cam); CHECK(E.renderer.stats().planarReflections==1&&E.renderer.stats().refractionCopies==0&&!hasPass(E.renderer.lastFramePasses(),"LightingWater"));
  E.renderer.settings.quality=QualityLevel::Low; ws.update(cam,.3); CHECK(!E.renderer.settings.water.planarReflection&&!E.renderer.settings.water.refraction);
  E.renderer.settings.quality=QualityLevel::High; ws.reflections=false; ws.refraction=false; ws.update(cam,.4); E.renderer.render(E.scene,cam); CHECK(E.renderer.stats().planarReflections==0&&E.renderer.stats().refractionCopies==0);
  ws.reflections=true; ws.refraction=true; E.renderer.settings.water.reflectionHeight=std::nanf(""); E.renderer.render(E.scene,cam); CHECK(E.renderer.stats().planarReflections==0);   // NaN plane: skipped, no crash
  ws.reset(); E.renderer.removeDeadDrawables(E.scene); ws.update(cam,1); CHECK(E.renderer.settings.water.planarReflection);   // the object still exists: the body is rebuilt
}
int main(){
  testMath(); testSystem(); testBakeAndTerrain(); testComponentAndLeaks(); testBuoyancy(); testReflectionRefraction();
  if(fails){ std::printf("WATER TESTS FAILED: %d\n",fails); return 1; } std::printf("WATER TESTS PASSED\n"); return 0; }
