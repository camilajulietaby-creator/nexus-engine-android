// Stage 9.2 particle tests: ParticleSim (emission, lifetime, determinism, spaces, curves, caps), component schema / scene round trip,
// ParticleSystem on a World (budget, LOD, culling, auto destroy, control API) and the Renderer submission against the validating mock device.
#include "MockDevice.h"
#include "particles/ParticleSystem.h"
#include "particles/GpuParticleKernel.h"
#include "world/SceneFile.h"
#include "core/Log.h"
#include <chrono>
#include <cmath>
#include <set>
using namespace nx; using namespace nx::particles;
int fails=0;
static Json P(const char* s){ Json j; Json::parse(s,j); return j; }
static bool near(float a,float b,float e=1e-3f){ return std::fabs(a-b)<=e; }
static Mat4 T(Vec3 p){ Mat4 m; m.at(0,3)=p.x; m.at(1,3)=p.y; m.at(2,3)=p.z; return m; }
static const Vec3 G{0,-9.81f,0};
static ParticleEmitterC base(){ ParticleEmitterC c; c.rate=100; c.lifeMin=c.lifeMax=1.f; c.speedMin=c.speedMax=2.f; c.coneAngle=0; c.shape=EmitShape::Point; c.maxParticles=1000; c.gravity=0; c.drag=0; c.turbulence=0; c.sizeVariance=0; c.rotationMin=c.rotationMax=0; c.rotationSpeed=0; return c; }
static void run(ParticleSim& s,float secs,const Mat4& w,float dt=1.f/60){ for(float t=0;t<secs-1e-6f;t+=dt) s.update(dt,w,G); }

static void testSim(){
  std::printf("particles: simulation\n");
  { ParticleSim s; s.configure(base()); run(s,.5f,Mat4{}); CHECK(s.alive()>=45&&s.alive()<=55);                       // 100/s for 0.5 s
    run(s,2.f,Mat4{}); CHECK(s.alive()>=95&&s.alive()<=105);                                                          // steady state = rate * lifetime
    s.stop(false); run(s,1.2f,Mat4{}); CHECK(s.alive()==0&&s.finished()); }                                           // stop(): alive ones live out
  { auto c=base(); c.maxParticles=30; ParticleSim s; s.configure(c); run(s,2.f,Mat4{}); CHECK(s.alive()>=25&&s.alive()<=30); }       // capacity cap
  { ParticleSim a,b,c2; auto c=base(); c.shape=EmitShape::Sphere; c.shapeSize=1; c.turbulence=1; c.seed=7; a.configure(c); b.configure(c); c.seed=8; c2.configure(c);
    run(a,1.f,Mat4{}); run(b,1.f,Mat4{}); run(c2,1.f,Mat4{}); std::vector<ParticleInstanceGPU> ia,ib,ic; a.build(ia,Mat4{},{0,0,0},false); b.build(ib,Mat4{},{0,0,0},false); c2.build(ic,Mat4{},{0,0,0},false);
    CHECK(ia.size()==ib.size()&&!ia.empty()&&std::memcmp(ia.data(),ib.data(),ia.size()*sizeof(ParticleInstanceGPU))==0);       // same seed = bit identical
    CHECK(ic.size()!=ia.size()||std::memcmp(ia.data(),ic.data(),ia.size()*sizeof(ParticleInstanceGPU))!=0); }
  { ParticleSim s; auto c=base(); c.rate=0; c.burstCount=40; s.configure(c); s.update(1.f/60,Mat4{},G); CHECK(s.alive()==40); s.burst(10); s.update(1.f/60,Mat4{},G); CHECK(s.alive()==50); }
  { auto c=base(); c.rate=0; c.burstCount=200; c.shape=EmitShape::Cone; c.shapeSize=0; c.coneAngle=25; c.speedMin=c.speedMax=1; ParticleSim s; s.configure(c); s.update(.0001f,Mat4{},G); std::vector<ParticleInstanceGPU> o; s.build(o,Mat4{},{0,0,0},false);
    CHECK(o.size()==200); float maxAng=0; for(auto& p:o){ float l=std::sqrt(p.pos[0]*p.pos[0]+p.pos[1]*p.pos[1]+p.pos[2]*p.pos[2]); if(l>1e-6f){ float ang=std::acos(std::min(1.f,p.pos[1]/l))*180/kPi; maxAng=std::max(maxAng,ang); } } CHECK(maxAng<=25.5f&&maxAng>10.f); }  // cone angle respected
  { auto c=base(); c.rate=0; c.burstCount=1; c.gravity=1; c.speedMin=c.speedMax=0; ParticleSim s; s.configure(c); s.update(1.f/60,Mat4{},G); run(s,.5f,Mat4{}); std::vector<ParticleInstanceGPU> o; s.build(o,Mat4{},{},false); CHECK(o.size()==1&&o[0].pos[1]<-.9f&&o[0].pos[1]>-1.6f); }   // free fall ~ 0.5 g t^2
  { auto c=base(); c.rate=0; c.burstCount=1; c.drag=3; c.speedMin=c.speedMax=10; ParticleSim s; s.configure(c); s.update(1.f/60,Mat4{},G); run(s,.9f,Mat4{}); std::vector<ParticleInstanceGPU> o; s.build(o,Mat4{},{},false); CHECK(o.size()==1&&o[0].pos[1]<10.f/3.f+.2f&&o[0].pos[1]>2.f); }   // drag: distance -> v0/drag
  // world vs local space
  { auto c=base(); c.rate=0; c.burstCount=1; c.speedMin=c.speedMax=0; ParticleSim w,l; c.space=ParticleSpace::World; w.configure(c); c.space=ParticleSpace::Local; l.configure(c);
    w.update(1.f/60,T({0,0,0}),G); l.update(1.f/60,T({0,0,0}),G); w.update(1.f/60,T({10,0,0}),G); l.update(1.f/60,T({10,0,0}),G);
    std::vector<ParticleInstanceGPU> a,b; w.build(a,T({10,0,0}),{},false); l.build(b,T({10,0,0}),{},false); CHECK(a.size()==1&&b.size()==1&&near(a[0].pos[0],0,1e-3f)&&near(b[0].pos[0],10,1e-3f)); }
  // curves: colour / size / alpha over life, fade in, sprite sheet
  { auto c=base(); c.rate=0; c.burstCount=1; c.speedMin=c.speedMax=0; c.lifeMin=c.lifeMax=1; c.sizeStart=1; c.sizeEnd=3; c.colorStart={1,0,0}; c.colorEnd={0,0,1}; c.alphaStart=1; c.alphaEnd=0; c.fadeIn=0; c.intensity=2; c.sheetCols=2; c.sheetRows=2;
    ParticleSim s; s.configure(c); s.update(1.f/60,Mat4{},G); run(s,.5f-1.f/60,Mat4{}); std::vector<ParticleInstanceGPU> o; s.build(o,Mat4{},{},false);
    CHECK(o.size()==1&&near(o[0].size,2,.05f)&&near(o[0].color[0],1.f,.05f)&&near(o[0].color[2],1.f,.05f)&&near(o[0].color[3],.5f,.03f)&&o[0].frame==2.f); }                   // t=.5: size 2, colour (1,0,1)*2/2..., alpha .5, frame 2 of 4
  { auto c=base(); c.rate=0; c.burstCount=1; c.speedMin=c.speedMax=0; c.fadeIn=.5f; c.alphaStart=1; c.alphaEnd=1; ParticleSim s; s.configure(c); s.update(1.f/60,Mat4{},G); run(s,.2f,Mat4{}); std::vector<ParticleInstanceGPU> o; s.build(o,Mat4{},{},false); CHECK(o.size()==1&&o[0].color[3]<.5f&&o[0].color[3]>.3f); }
  // alpha sort: far first
  { auto c=base(); c.rate=0; c.burstCount=50; c.shape=EmitShape::Box; c.shapeSize=5; c.speedMin=c.speedMax=0; ParticleSim s; s.configure(c); s.update(1.f/60,Mat4{},G); std::vector<ParticleInstanceGPU> o; Vec3 cam{0,0,20}; s.build(o,Mat4{},cam,true);
    bool ok=true; auto d=[&](const ParticleInstanceGPU& p){ return (p.pos[0]-cam.x)*(p.pos[0]-cam.x)+(p.pos[1]-cam.y)*(p.pos[1]-cam.y)+(p.pos[2]-cam.z)*(p.pos[2]-cam.z); }; for(size_t i=1;i<o.size();i++) if(d(o[i-1])<d(o[i])-1e-4f) ok=false; CHECK(ok&&o.size()==50); }
  // pause freezes, non-looping ends, prewarm, guards
  { ParticleSim s; s.configure(base()); run(s,.3f,Mat4{}); size_t a=s.alive(); s.pause(); std::vector<ParticleInstanceGPU> o1,o2; s.build(o1,Mat4{},{},false); run(s,1.f,Mat4{}); s.build(o2,Mat4{},{},false); CHECK(s.alive()==a&&o1.size()==o2.size()&&std::memcmp(o1.data(),o2.data(),o1.size()*sizeof(ParticleInstanceGPU))==0); s.play(); run(s,.2f,Mat4{}); CHECK(s.alive()>a); }
  { auto c=base(); c.loop=false; c.duration=.5f; ParticleSim s; s.configure(c); run(s,.3f,Mat4{}); CHECK(!s.finished()); run(s,1.5f,Mat4{}); CHECK(s.finished()&&s.alive()==0); size_t n=s.totalSpawned(); CHECK(n>=45&&n<=55); s.play(); run(s,.2f,Mat4{}); CHECK(s.alive()>0); }   // restart after finishing
  { auto c=base(); c.prewarm=true; ParticleSim s; s.configure(c); s.update(1.f/60,Mat4{},G); CHECK(s.alive()>=90); }
  { ParticleSim s; s.configure(base()); s.update(NAN,Mat4{},G); s.update(-1,Mat4{},G); s.update(INFINITY,Mat4{},G); s.update(0,Mat4{},G); CHECK(s.alive()==0); s.update(100.f,Mat4{},G); CHECK(s.alive()<=11); }   // huge dt is clamped to 0.1 s
  { ParticleSim s; s.configure(base()); s.update(.1f,Mat4{},G,0.f); CHECK(s.alive()==0); s.update(.1f,Mat4{},G,NAN); CHECK(s.alive()>0); }           // emissionScale 0 / NaN
  { ParticleSim s; s.configure(base()); size_t sp=s.update(1.f/10,Mat4{},G,1.f,3); CHECK(sp==3&&s.alive()==3); }                                      // global budget
  { auto c=base(); c.maxParticles=500; ParticleSim s; s.configure(c); run(s,.8f,Mat4{}); c.maxParticles=10; s.configure(c); CHECK(s.alive()<=10); }  // shrinking the cap
  { ParticleSim s; auto c=base(); c.maxParticles=-5; c.lifeMin=2; c.lifeMax=1; c.sheetCols=0; s.configure(c); CHECK(s.settings().maxParticles==1&&s.settings().lifeMax>=s.settings().lifeMin&&s.settings().sheetCols==1); }
  // presets
  for(int i=0;i<7;i++){ Preset p=(Preset)i; ParticleEmitterC c=makePreset(p); Preset back; CHECK(presetFromString(toString(p),back)&&back==p); ParticleSim s; s.configure(c); run(s,.4f,Mat4{}); CHECK(s.alive()>0&&(int)s.alive()<=c.maxParticles&&c.maxParticles<=1500);
    std::vector<ParticleInstanceGPU> o; s.build(o,Mat4{},{0,1,5},true); bool fin=true; for(auto& q:o) for(float f:{q.pos[0],q.pos[1],q.pos[2],q.size,q.color[0],q.color[1],q.color[2],q.color[3]}) if(!std::isfinite(f)) fin=false; CHECK(fin); }
  { Preset p; CHECK(!presetFromString("lava",p)); }
  // bounds
  { ParticleSim s; auto c=base(); c.rate=0; c.burstCount=20; c.shape=EmitShape::Box; c.shapeSize=2; c.speedMin=c.speedMax=0; s.configure(c); CHECK(s.bounds(Mat4{}).min.x>s.bounds(Mat4{}).max.x); s.update(1.f/60,T({5,0,0}),G);
    AABB b=s.bounds(Mat4{}); CHECK(b.min.x>=2.5f&&b.max.x<=7.6f); }
  // perf (sandbox, Debug): 10k particles with turbulence
  { auto c=base(); c.maxParticles=10000; c.rate=0; c.burstCount=10000; c.turbulence=2; c.lifeMin=c.lifeMax=100; c.shape=EmitShape::Sphere; c.shapeSize=3; ParticleSim s; s.configure(c); s.update(1.f/60,Mat4{},G);
    auto t0=std::chrono::steady_clock::now(); for(int i=0;i<20;i++) s.update(1.f/60,Mat4{},G); double ms=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-t0).count()/20;
    std::vector<ParticleInstanceGPU> o; t0=std::chrono::steady_clock::now(); s.build(o,Mat4{},{0,0,10},true); double bms=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-t0).count();
    std::printf("  10000 particles (turbulence): simulate %.3f ms, build+sort %.3f ms per frame (sandbox CPU, NOT an iPhone)\n",ms,bms); CHECK(s.alive()==10000&&o.size()==10000); }
}

struct Env {
  MockDevice dev; Renderer renderer{dev}; AssetManagerDesc d{false,false,4,{}}; AssetManager am{renderer,d}; Scene scene; World world{scene,renderer,am};
  Env(){ renderer.resize(320,240); Log::instance().clear(); }
  ObjectId emitter(const char* n,Vec3 p,ParticleEmitterC c){ ObjectId id=world.create(n); world.setWorldTransform(id,Transform{p,Quat{},{1,1,1}}); world.addComponent(id,"ParticleEmitter"); *world.find(id)->particles=c; return id; }
};

static void testComponent(){
  std::printf("particles: component, schema, scene file, undo state\n");
  Env E; World& w=E.world; ObjectId a=E.emitter("A",{1,2,3},makePreset(Preset::Fire)); const ComponentSchema* sc=World::schema("ParticleEmitter"); CHECK(sc&&sc->props.size()>30);
  CHECK(w.setProperty(a,"ParticleEmitter","rate",Json(77.f))&&near(w.find(a)->particles->rate,77)&&w.setProperty(a,"ParticleEmitter","blend",Json("alpha"))&&w.find(a)->particles->blend==ParticleBlend::Alpha);
  CHECK(!w.setProperty(a,"ParticleEmitter","blend",Json("nonsense"))&&!w.setProperty(a,"ParticleEmitter","rate",Json("x"))&&!w.setProperty(a,"ParticleEmitter","rate",Json(NAN))&&!w.setProperty(a,"ParticleEmitter","loop",Json(1)));
  CHECK(w.setProperty(a,"ParticleEmitter","rate",Json(1e9f))&&w.find(a)->particles->rate==5000.f); CHECK(w.setProperty(a,"ParticleEmitter","maxParticles",Json(-3))&&w.find(a)->particles->maxParticles==1); CHECK(w.setProperty(a,"ParticleEmitter","colorStart",P("[5,-1,0.5]"))&&w.find(a)->particles->colorStart.x==1.f&&w.find(a)->particles->colorStart.y==0.f);
  CHECK(!w.setProperty(a,"ParticleEmitter","colorStart",P("[1,2]"))&&!w.setProperty(a,"ParticleEmitter","seed",Json("s"))&&w.setProperty(a,"ParticleEmitter","seed",Json(12345)));
  w.setProperty(a,"ParticleEmitter","texture",Json("Assets\\tex\\spark.png")); CHECK(w.find(a)->particles->texture=="Assets/tex/spark.png");
  ParticleEmitterC before=*w.find(a)->particles; ObjectState st=w.capture(a); CHECK(w.applyState(st,true)&&*w.find(a)->particles==before);                                // undo / play snapshot round trip
  w.removeComponent(a,"ParticleEmitter"); CHECK(!w.find(a)->particles&&w.applyState(st,true)&&*w.find(a)->particles==before);
  Json sj=sceneToJson(w); Env E2; SceneLoadResult lr=sceneFromJson(E2.world,sj); CHECK(lr.ok); ObjectId b=0; for(ObjectId id:E2.world.allIds()) if(E2.world.find(id)->name=="A") b=id; CHECK(b&&E2.world.find(b)->particles&&*E2.world.find(b)->particles==before);
  CHECK(w.addComponent(a,"ParticleEmitter")||w.hasComponent(a,"ParticleEmitter"));
}

static void testSystem(){
  std::printf("particles: ParticleSystem (budget, LOD, culling, auto destroy, control)\n");
  { Env E; World& w=E.world; ParticleSystem ps(w); ps.start(); ObjectId a=E.emitter("A",{0,0,0},makePreset(Preset::Fire)); for(int i=0;i<120;i++) ps.update(1.f/60,nullptr,1.f,false);
    CHECK(ps.aliveCount(a)>20&&ps.stats().emitters==1&&ps.isPlaying(a)); size_t al=ps.aliveCount(a);
    CHECK(ps.pause(a)&&!ps.isPlaying(a)); for(int i=0;i<30;i++) ps.update(1.f/60,nullptr,1.f,false); CHECK(ps.aliveCount(a)==al);
    CHECK(ps.play(a)&&ps.isPlaying(a)&&ps.burst(a,30)); ps.update(1.f/60,nullptr,1.f,false); CHECK(ps.aliveCount(a)>=al+25);
    CHECK(ps.restart(a)); CHECK(ps.aliveCount(a)==0); ps.update(1.f/60,nullptr,1.f,false); CHECK(ps.stopEmitter(a,true)&&ps.aliveCount(a)==0);
    ObjectId plain=w.create("Plain"); CHECK(!ps.play(plain)&&!ps.burst(plain,5)&&!ps.pause(999999)&&!ps.isPlaying(plain)&&ps.aliveCount(plain)==0);
    CHECK(ps.applyPreset(plain,Preset::Sparks)&&w.hasComponent(plain,"ParticleEmitter")&&ps.play(plain)); w.destroy(a); ps.update(1.f/60,nullptr,1.f,false); CHECK(ps.sim(a)==nullptr&&ps.stats().emitters==1); }
  { Env E; World& w=E.world; ParticleSystem ps(w); ps.settings.maxTotalParticles=300; ParticleEmitterC c=makePreset(Preset::Fire); c.maxParticles=1000; c.rate=1000; c.lifeMin=c.lifeMax=5;
    for(int i=0;i<5;i++) E.emitter("E",{(float)i,0,0},c); ps.start(); size_t refusedSeen=0; for(int i=0;i<120;i++){ ps.update(1.f/60,nullptr,1.f,false); CHECK(ps.stats().alive<=300); refusedSeen+=ps.stats().refused; } CHECK(ps.stats().alive==300&&refusedSeen>0); }   // global cap
  { Env E; World& w=E.world; ParticleSystem ps(w); ParticleEmitterC c=makePreset(Preset::Smoke); c.prewarm=false; ObjectId nearE=E.emitter("N",{0,0,-5},c), mid=E.emitter("M",{0,0,-80},c), far=E.emitter("F",{0,0,-300},c); ps.start(); Camera cam; cam.position={0,0,0}; cam.yaw=0; cam.pitch=0; cam.farZ=500;
    for(int i=0;i<300;i++) ps.update(1.f/60,&cam,1.f,false); CHECK(ps.aliveCount(far)==0&&ps.aliveCount(nearE)>10&&ps.aliveCount(mid)>0&&ps.aliveCount(mid)<ps.aliveCount(nearE)&&ps.stats().frozen==1); }   // LOD thins emission, simDistance freezes
  { Env E; World& w=E.world; ParticleSystem ps(w); ParticleEmitterC c=makePreset(Preset::Fire); ObjectId front=E.emitter("F",{0,0,-10},c), behind=E.emitter("B",{0,0,10},c); ps.start(); Camera cam; cam.position={0,0,0};
    for(int i=0;i<60;i++) ps.update(1.f/60,&cam,320.f/240.f,true); CHECK(ps.aliveCount(front)>0&&ps.aliveCount(behind)>0&&ps.stats().culled==1&&ps.stats().drawn==ps.aliveCount(front)&&ps.stats().batches==1);
    ps.settings.frustumCull=false; ps.update(1.f/60,&cam,320.f/240.f,true); CHECK(ps.stats().culled==0&&ps.stats().batches==2); }
  { Env E; World& w=E.world; ParticleSystem ps(w); ObjectId id=E.emitter("X",{0,0,0},makePreset(Preset::Explosion)); ps.start(); size_t objs=w.objectCount(); bool gone=false;
    for(int i=0;i<300&&!gone;i++){ ps.update(1.f/60,nullptr,1.f,false); gone=!w.contains(id); } CHECK(gone&&w.objectCount()==objs-1&&ps.sim(id)==nullptr);
    ObjectId id2=E.emitter("Y",{0,0,0},makePreset(Preset::Explosion)); ps.settings.allowAutoDestroy=false; for(int i=0;i<300;i++) ps.update(1.f/60,nullptr,1.f,false); CHECK(w.contains(id2)&&ps.finished(id2)); }   // preview mode keeps the object
  { Env E; World& w=E.world; ParticleSystem ps(w); ObjectId id=E.emitter("H",{0,0,0},makePreset(Preset::Fire)); ps.start(); w.find(id)->visible=false; w.touch(); for(int i=0;i<60;i++) ps.update(1.f/60,nullptr,1.f,false); CHECK(ps.aliveCount(id)==0); w.find(id)->visible=true; w.touch(); for(int i=0;i<60;i++) ps.update(1.f/60,nullptr,1.f,false); CHECK(ps.aliveCount(id)>0); }
  { Env E; World& w=E.world; ParticleSystem ps(w); ParticleEmitterC c=makePreset(Preset::Fire); c.playOnStart=false; ObjectId id=E.emitter("P",{0,0,0},c); ps.start(); for(int i=0;i<60;i++) ps.update(1.f/60,nullptr,1.f,false); CHECK(ps.aliveCount(id)==0&&!ps.isPlaying(id)); ps.play(id); for(int i=0;i<60;i++) ps.update(1.f/60,nullptr,1.f,false); CHECK(ps.aliveCount(id)>0);
    w.setProperty(id,"ParticleEmitter","maxParticles",Json(5)); ps.update(1.f/60,nullptr,1.f,false); CHECK(ps.aliveCount(id)<=5); ps.stop(); CHECK(!ps.running()&&ps.sim(id)==nullptr); }                    // live edits apply, stop forgets state
  { Env E; ParticleSystem ps(E.world); ParticleEmitterC c=makePreset(Preset::Fire); ObjectId id=E.emitter("T",{0,0,-5},c); E.world.setProperty(id,"ParticleEmitter","texture",Json("missing/none.png")); ps.start(); Camera cam; for(int i=0;i<30;i++) ps.update(1.f/60,&cam,1.3f,true); E.renderer.render(E.scene,cam);
    int msgs=0; for(auto& e:Log::instance().snapshot(LogLevel::Warning)) if(e.message.find("missing/none.png")!=std::string::npos) msgs++; CHECK(msgs==1&&ps.issues().size()==1); }                        // a missing texture is reported once, the soft sprite is used
}

static void testRenderer(){
  std::printf("particles: renderer submission (mock device validation)\n");
  Env E; World& w=E.world; Renderer& R=E.renderer; Camera cam; cam.position={0,1,6};
  ParticleSystem ps(w); ParticleEmitterC a=makePreset(Preset::Smoke), f=makePreset(Preset::Fire); E.emitter("S",{0,0,0},a); E.emitter("F",{1,0,0},f); ps.start(); for(int i=0;i<90;i++) ps.update(1.f/60,&cam,1.3f,false);
  R.settings.ssr.enabled=false; ps.update(1.f/60,&cam,1.3f,true); RenderStats rs=R.render(E.scene,cam); CHECK(rs.particleBatches==2&&rs.particles>20&&rs.particles==ps.stats().drawn);
  bool lightingHasDraw=false; for(auto& p:E.dev.passLog) if(p.name=="Lighting"&&p.draws>0) lightingHasDraw=true; CHECK(lightingHasDraw);
  int partPipes=0; for(auto& kv:E.dev.pipes) if(kv.second.fs=="fs_particle"){ partPipes++; CHECK(!kv.second.desc.depthWrite&&kv.second.desc.depthTest&&kv.second.desc.vertexLayout==rhi::VertexLayout::None&&kv.second.desc.colorCount==1); } CHECK(partPipes==2);   // alpha + additive
  { bool add=false,alpha=false; for(auto& kv:E.dev.pipes) if(kv.second.fs=="fs_particle"){ if(kv.second.desc.blend==rhi::BlendMode::Additive) add=true; if(kv.second.desc.blend==rhi::BlendMode::PremultipliedAlpha) alpha=true; } CHECK(add&&alpha); }
  // a frame without submissions draws no particles and the submission list does not leak into the next frame
  rs=R.render(E.scene,cam); CHECK(rs.particles==0&&rs.particleBatches==0);
  // MRT (SSR) path: pipelines carry the G-buffer attachment with colour writes disabled
  R.settings.ssr.enabled=true; ps.update(1.f/60,&cam,1.3f,true); rs=R.render(E.scene,cam); CHECK(rs.particles>0); bool mrtPipe=false; for(auto& kv:E.dev.pipes) if(kv.second.fs=="fs_particle"&&kv.second.desc.colorCount==2&&!kv.second.desc.colorWrite[1]) mrtPipe=true; CHECK(mrtPipe);
  // API guards: null / zero / huge / bad sheet
  R.submitParticles(nullptr,5,TextureId{},false); R.submitParticles(nullptr,0,TextureId{},false); std::vector<ParticleInstanceGPU> big(Renderer::kMaxParticleInstances+500); R.submitParticles(big.data(),(uint32_t)big.size(),TextureId{},true,0,99); rs=R.render(E.scene,cam); CHECK(rs.particles<=Renderer::kMaxParticleInstances&&rs.particles>0);
  // instance data reached the GPU buffer: first instance of a known batch
  { std::vector<ParticleInstanceGPU> one(1); one[0]={{1,2,3},.5f,{1,.5f,.25f,.75f},0,0,0,0}; R.submitParticles(one.data(),1,TextureId{},true); R.render(E.scene,cam); bool found=false; for(auto& kv:E.dev.buffers){ if(kv.second.size()>=sizeof(ParticleInstanceGPU)&&kv.second.size()%sizeof(ParticleInstanceGPU)==0){ ParticleInstanceGPU g; std::memcpy(&g,kv.second.data(),sizeof g); if(g.pos[0]==1&&g.pos[1]==2&&g.pos[2]==3&&g.size==.5f&&g.color[3]==.75f) found=true; } } CHECK(found); }
  // textured batch binds the texture
  { TextureId tx=R.textures().createSolid("spark",255,200,100,255,TextureUsage::BaseColor); std::vector<ParticleInstanceGPU> one(2); one[0]={{0,0,0},1,{1,1,1,1},0,0,0,0}; one[1]=one[0]; R.submitParticles(one.data(),2,tx,false,2,2); rs=R.render(E.scene,cam); CHECK(rs.particleBatches==1&&rs.particles==2); R.textures().release(tx); }
  // performance of the whole submission path (mock device, Debug)
  { std::vector<ParticleInstanceGPU> m(20000); for(size_t i=0;i<m.size();i++){ m[i]={{(float)(i%100)*.1f,0,-(float)(i/100)*.1f},.1f,{1,1,1,.5f},0,0,0,0}; } auto t0=std::chrono::steady_clock::now(); for(int i=0;i<10;i++){ R.submitParticles(m.data(),(uint32_t)m.size(),TextureId{},true); R.render(E.scene,cam); }
    std::printf("  render() with 20000 particles: %.3f ms per frame on the mock device (CPU side only, no GPU cost measured)\n",std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-t0).count()/10); }
}
// Mock compute: runs the CPU reference of cs_particles for every thread of the dispatch.
static void enableGpu(MockDevice& d){
  d.computeSupported=true;
  d.kernels["cs_particles"]=[](MockDevice& m,const MockDevice::ComputeCall& c){
    CHECK(c.buffers.count(0)&&c.buffers.count(1)&&c.bytes.count(2)&&c.bytes.at(2).size()==sizeof(GpuParticleParams)); if(!c.buffers.count(0)||!c.buffers.count(1)||!c.bytes.count(2)) return;
    GpuParticleParams P; std::memcpy(&P,c.bytes.at(2).data(),sizeof P); auto& sb=m.buffers[c.buffers.at(0).buffer]; auto& ib=m.buffers[c.buffers.at(1).buffer];
    CHECK(c.threads==P.u[0]&&sb.size()>=(size_t)P.u[0]*sizeof(GpuParticleState)&&ib.size()>=(size_t)P.u[0]*sizeof(ParticleInstanceGPU)); if(c.threads!=P.u[0]) return;
    for(uint32_t g=0;g<c.threads;g++) gpuParticleStep(P,(GpuParticleState*)sb.data(),(ParticleInstanceGPU*)ib.data(),g); }; }
static GpuParticleParams gp(uint32_t cap,uint32_t start,uint32_t count,uint32_t seed,float dt=1.f/60){
  GpuParticleParams P{}; Mat4 I; std::memcpy(P.world,I.m,sizeof P.world); P.gravity[1]=-9.81f; P.gravity[3]=dt; P.force[3]=0; P.shape[0]=3; P.shape[1]=.5f; P.shape[2]=.3f; P.speedLife[0]=1; P.speedLife[1]=2; P.speedLife[2]=1; P.speedLife[3]=2;
  P.sizeCurve[0]=.3f; P.sizeCurve[1]=.1f; P.sizeCurve[2]=.2f; P.colorStart[0]=P.colorStart[1]=P.colorStart[2]=1; P.colorStart[3]=1; P.colorEnd[3]=0; P.misc[0]=1; P.sheet[0]=P.sheet[1]=1; P.u[0]=cap; P.u[1]=start; P.u[2]=count; P.u[3]=seed; return P; }
static void testGpuKernel(){
  std::printf("particles: GPU kernel (CPU reference)\n");
  const uint32_t cap=64; std::vector<GpuParticleState> st(cap); std::vector<ParticleInstanceGPU> in(cap); std::memset(st.data(),0,st.size()*sizeof(GpuParticleState));
  { GpuParticleParams P=gp(cap,60,10,7); for(uint32_t g=0;g<cap;g++) gpuParticleStep(P,st.data(),in.data(),g);   // ring wrap: slots 60..63 and 0..5 spawn
    int alive=0; bool ringOk=true; for(uint32_t g=0;g<cap;g++){ bool a=st[g].life>0; alive+=a; bool want=g>=60||g<6; if(a!=want) ringOk=false; } CHECK(alive==10&&ringOk);
    bool deadZero=true, finite=true; for(uint32_t g=0;g<cap;g++){ bool a=st[g].life>0; if(!a&&(in[g].size!=0||in[g].color[3]!=0)) deadZero=false; if(a&&(!std::isfinite(in[g].pos[0])||!std::isfinite(in[g].size)||in[g].color[3]<0||in[g].color[3]>1)) finite=false; } CHECK(deadZero&&finite); }
  { // deterministic: same inputs -> identical state; another seed -> different
    std::vector<GpuParticleState> a(cap),b(cap),c(cap); std::vector<ParticleInstanceGPU> o(cap); std::memset(a.data(),0,a.size()*48); b=a; c=a; GpuParticleParams P=gp(cap,0,cap,5), Q=gp(cap,0,cap,6);
    for(uint32_t g=0;g<cap;g++){ gpuParticleStep(P,a.data(),o.data(),g); gpuParticleStep(P,b.data(),o.data(),g); gpuParticleStep(Q,c.data(),o.data(),g); } CHECK(std::memcmp(a.data(),b.data(),a.size()*48)==0&&std::memcmp(a.data(),c.data(),a.size()*48)!=0); }
  { // lifetime: every particle dies by lifeMax, and slots die (life -> 0) without respawn
    std::vector<GpuParticleState> s(cap); std::memset(s.data(),0,s.size()*48); GpuParticleParams P=gp(cap,0,cap,3); for(uint32_t g=0;g<cap;g++) gpuParticleStep(P,s.data(),in.data(),g);
    GpuParticleParams N=gp(cap,0,0,3); int steps=0; auto aliveN=[&]{ int n=0; for(auto& x:s) n+=x.life>0; return n; }; while(aliveN()>0&&steps<400){ for(uint32_t g=0;g<cap;g++) gpuParticleStep(N,s.data(),in.data(),g); steps++; } std::printf("  all %u particles dead after %d steps (lifeMax 2 s = 120 steps)\n",cap,steps); CHECK(steps>=55&&steps<=125); }
  { // physics: gravity pulls down, drag slows, turbulence moves sideways; sizes follow the curve
    std::vector<GpuParticleState> s(1); std::memset(s.data(),0,48); std::vector<ParticleInstanceGPU> o(1); GpuParticleParams P=gp(1,0,1,9); P.shape[0]=0; P.shape[2]=0; P.speedLife[0]=P.speedLife[1]=0; P.speedLife[2]=P.speedLife[3]=10; gpuParticleStep(P,s.data(),o.data(),0); GpuParticleParams N=gp(1,0,0,9);
    for(int i=0;i<60;i++) gpuParticleStep(N,s.data(),o.data(),0); CHECK(s[0].pos[1]<-4.f&&s[0].pos[1]>-5.2f&&s[0].vel[1]<-9.f);                       // free fall for 1 s: ~ -4.9 m
    GpuParticleParams D=N; D.force[3]=5.f; std::vector<GpuParticleState> s2(1); std::memset(s2.data(),0,48); gpuParticleStep(P,s2.data(),o.data(),0); for(int i=0;i<60;i++) gpuParticleStep(D,s2.data(),o.data(),0); CHECK(s2[0].vel[1]>s[0].vel[1]+3.f);   // drag
    GpuParticleParams T=N; T.gravity[1]=0; T.shape[3]=4.f; std::vector<GpuParticleState> s3(1); std::memset(s3.data(),0,48); gpuParticleStep(P,s3.data(),o.data(),0); for(int i=0;i<60;i++){ T.sheet[3]=i/60.f; gpuParticleStep(T,s3.data(),o.data(),0); } CHECK(std::fabs(s3[0].pos[0])+std::fabs(s3[0].pos[2])+std::fabs(s3[0].pos[1])>.05f); }
  { // statistics vs the CPU simulation: same emitter, same time -> similar population and spread
    ParticleEmitterC c=makePreset(Preset::Smoke); c.maxParticles=4000; c.rate=400; c.lifeMin=c.lifeMax=2; c.speedMin=1; c.speedMax=3; c.coneAngle=20; c.gravity=0; c.force={0,0,0}; c.drag=0; c.turbulence=0; c.sizeVariance=0;
    ParticleSim cpu; cpu.configure(c); for(int i=0;i<180;i++) cpu.update(1.f/60,Mat4{},{0,-9.81f,0});
    std::vector<GpuParticleState> s(4000); std::memset(s.data(),0,s.size()*48); std::vector<ParticleInstanceGPU> o(4000); GpuParticleParams P=gp(4000,0,0,1); P.gravity[1]=0; P.shape[0]=(float)(int)c.shape; P.shape[1]=c.shapeSize; P.shape[2]=c.coneAngle*kPi/180.f; P.speedLife[0]=c.speedMin; P.speedLife[1]=c.speedMax; P.speedLife[2]=P.speedLife[3]=2.f;
    uint32_t head=0; float acc=0; uint32_t seed=1; for(int f=0;f<180;f++){ acc+=c.rate/60.f; uint32_t n=(uint32_t)acc; acc-=(float)n; P.u[1]=head; P.u[2]=n; P.u[3]=seed=seed*1664525u+1013904223u; head=(head+n)%4000; for(uint32_t g=0;g<4000;g++) gpuParticleStep(P,s.data(),o.data(),g); }
    size_t ga=0; double gy=0; for(auto& x:s) if(x.life>0){ ga++; gy+=x.pos[1]; } double cy=0; std::vector<ParticleInstanceGPU> co; cpu.build(co,Mat4{},{0,0,0},false); for(auto& x:co) cy+=x.pos[1];
    std::printf("  CPU: %zu alive, mean y %.2f | GPU reference: %zu alive, mean y %.2f\n",cpu.alive(),cy/std::max<size_t>(1,co.size()),ga,gy/std::max<size_t>(1,ga));
    CHECK(ga>cpu.alive()*.9&&ga<cpu.alive()*1.1&&std::fabs(gy/ga-cy/co.size())<.25); }
}
static void testGpuSystem(){
  std::printf("particles: GPU path in the system (mock compute)\n");
  { Env E; enableGpu(E.dev); World& w=E.world; ParticleEmitterC c=makePreset(Preset::Smoke); c.gpu=true; c.maxParticles=2000; c.rate=300; c.lifeMin=c.lifeMax=2; c.prewarm=false; ObjectId id=E.emitter("G",{0,1,0},c); ParticleSystem ps(w); ps.start(); Camera cam; cam.position={0,2,8};
    for(int i=0;i<120;i++){ ps.update(1.f/60,&cam,1.f,true); E.renderer.render(E.scene,cam); }
    CHECK(ps.stats().gpuEmitters==1&&ps.stats().gpuCapacity==2000&&E.dev.dispatches==120&&E.dev.computePasses==120&&E.renderer.stats().particleBatches==1&&E.renderer.stats().drawCalls>0);
    // the instance buffer written by the (reference) kernel holds the live population: ~rate * life = 600 minus the first frames
    size_t best=0; for(auto& kv:E.dev.buffers) if(kv.second.size()==2000*sizeof(ParticleInstanceGPU)){ size_t n=0; auto* in=(const ParticleInstanceGPU*)kv.second.data(); for(int i=0;i<2000;i++) n+=in[i].size>0; best=std::max(best,n); }
    std::printf("  live GPU particles in the newest instance buffer: %zu (expected ~ %.0f)\n",best,300*2.0); CHECK(best>450&&best<700);
    CHECK(ps.aliveCount(id)==0);                                                                // GPU population is not read back
    { ps.stopEmitter(id,true); ps.update(1.f/60,&cam,1.f,true); E.renderer.render(E.scene,cam); size_t n=0; for(auto& kv:E.dev.buffers) if(kv.second.size()==2000*sizeof(ParticleInstanceGPU)){ auto* in=(const ParticleInstanceGPU*)kv.second.data(); size_t k=0; for(int i=0;i<2000;i++) k+=in[i].size>0; n=std::max(n,k); } ps.update(1.f/60,&cam,1.f,true); E.renderer.render(E.scene,cam); ps.update(1.f/60,&cam,1.f,true); E.renderer.render(E.scene,cam); ps.update(1.f/60,&cam,1.f,true); E.renderer.render(E.scene,cam);
      size_t n2=0; for(auto& kv:E.dev.buffers) if(kv.second.size()==2000*sizeof(ParticleInstanceGPU)){ auto* in=(const ParticleInstanceGPU*)kv.second.data(); for(int i=0;i<2000;i++) n2+=in[i].size>0; } CHECK(n2==0); ps.play(id); }   // clear flag wipes the population (every ring slot after a few frames)
    // toggling the flag off hands the emitter back to the CPU path and frees the GPU buffers
    size_t bufBefore=E.dev.buffers.size(); w.setProperty(id,"ParticleEmitter","gpu",Json(false)); for(int i=0;i<60;i++){ ps.update(1.f/60,&cam,1.f,true); E.renderer.render(E.scene,cam); } CHECK(ps.stats().gpuEmitters==0&&ps.aliveCount(id)>0&&E.dev.buffers.size()<bufBefore); }
  { Env E; World& w=E.world; ParticleEmitterC c=makePreset(Preset::Smoke); c.gpu=true; E.emitter("NoCompute",{0,0,0},c); ParticleSystem ps(w); ps.start(); Camera cam; for(int i=0;i<60;i++){ ps.update(1.f/60,&cam,1.f,true); E.renderer.render(E.scene,cam); } CHECK(ps.stats().gpuEmitters==0&&ps.stats().alive>0&&E.dev.dispatches==0); }   // device without compute: CPU fallback
  { Env E; enableGpu(E.dev); World& w=E.world; ParticleEmitterC c=makePreset(Preset::Smoke); c.gpu=true; c.space=ParticleSpace::Local; E.emitter("Local",{0,0,0},c); ParticleSystem ps(w); ps.start(); Camera cam; for(int i=0;i<30;i++){ ps.update(1.f/60,&cam,1.f,true); E.renderer.render(E.scene,cam); } CHECK(ps.stats().gpuEmitters==0&&ps.stats().alive>0); }   // Local space is CPU only
  { // lifecycle, leaks and hostile calls
    Env E; enableGpu(E.dev); World& w=E.world; ParticleEmitterC c=makePreset(Preset::Sparks); c.gpu=true; c.maxParticles=500; c.burstCount=100; ObjectId id=E.emitter("S",{0,0,0},c); Camera cam; size_t b0=E.dev.buffers.size(); E.renderer.render(E.scene,cam); b0=E.dev.buffers.size();
    for(int k=0;k<3;k++){ ParticleSystem ps(w); ps.start(); for(int i=0;i<20;i++){ ps.update(1.f/60,&cam,1.f,true); E.renderer.render(E.scene,cam); } ps.update(1.f/60,&cam,1.f,true); /* job queued, system dies before render: must be cancelled */ }
    E.renderer.render(E.scene,cam); std::printf("  leak loop: buffers %zu -> %zu\n",b0,E.dev.buffers.size()); CHECK(E.dev.buffers.size()<=b0+1);
    { ParticleSystem ps(w); ps.start(); ps.update(NAN,&cam,1.f,true); ps.update(-1.f,&cam,1.f,true); ps.update(1e9f,&cam,1.f,true); CHECK(ps.burst(id,100000)&&ps.stopEmitter(id,true)&&ps.restart(id)&&ps.pause(id)&&ps.play(id)); for(int i=0;i<10;i++){ ps.update(1.f/60,&cam,1.f,true); E.renderer.render(E.scene,cam); } CHECK(ps.stats().gpuEmitters==1);
      w.setProperty(id,"ParticleEmitter","maxParticles",Json(1)); for(int i=0;i<5;i++){ ps.update(1.f/60,&cam,1.f,true); E.renderer.render(E.scene,cam); } CHECK(ps.stats().gpuCapacity==1);       // reallocation to capacity 1
      w.setProperty(id,"ParticleEmitter","maxParticles",Json(20000)); for(int i=0;i<5;i++){ ps.update(1.f/60,&cam,1.f,true); E.renderer.render(E.scene,cam); } CHECK(ps.stats().gpuCapacity==20000); } }
}
int main(){
  testGpuKernel(); testGpuSystem();
  testSim(); testComponent(); testSystem(); testRenderer();
  if(fails){ std::printf("PARTICLE TESTS FAILED: %d\n",fails); return 1; } std::printf("PARTICLE TESTS PASSED\n"); return 0; }
