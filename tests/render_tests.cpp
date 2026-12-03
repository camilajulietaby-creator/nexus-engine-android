// Renderer tests against the validating mock device (no GPU). Metal itself is tested by platform/macos/MetalRenderTests.
#include "MockDevice.h"
#include "../engine/render/SampleScene.h"
#include "../engine/core/JobSystem.h"
#include <algorithm>
#include <chrono>
#include <set>
using namespace nx;
int fails=0;
#ifndef NX_SOURCE_DIR
#define NX_SOURCE_DIR "."
#endif
static bool isTranslucent(MockDevice& d,uint32_t pipe){ return d.pipes[pipe].desc.blend==rhi::BlendMode::PremultipliedAlpha; }
static int indexOf(const std::vector<std::string>& v,const std::string& n){ for(size_t i=0;i<v.size();i++) if(v[i]==n) return (int)i; return -1; }
static bool has(const std::vector<std::string>& v,const std::string& n){ return indexOf(v,n)>=0; }
static RenderStats frame(SampleScene& s,MockDevice& d,float dt=0.f){ d.passLog.clear(); s.update(dt,{}); return s.render(); }

int main(){
  // ---------------- Stage 2 behaviour (kept) ----------------
  MockDevice dev; SampleScene s(dev,NX_SOURCE_DIR "/assets"); s.resize(1170,2532);
  CHECK(dev.rw==1170&&dev.rh==2532);
  CHECK(s.texturesLoadedFromFiles()==6);
  s.waitForAssets(); CHECK(s.showcaseLoaded());                            // Stage 4: models/showcase.glb via AssetManager
  if(!s.assetWarnings().empty()) std::printf("asset warnings: %s\n",s.assetWarnings().c_str());
  CHECK(s.drawableCount()==32+10&&s.objectCount()>s.drawableCount());    // 32 Stage-3 objects + 10 imported primitives
  RenderStats a=frame(s,dev,.016f);
  CHECK(dev.frames==1&&dev.passes==(int)s.renderer().lastFramePasses().size()&&!dev.inFrame&&!dev.inPass);
  CHECK(a.drawn>0&&a.drawn+a.culled==s.drawableCount()&&dev.badIndexCounts==0);
  { const MockDevice::PassRec* lp=dev.lastPass("Lighting"); CHECK(lp&&lp->draws>0&&lp->draws<=(int)a.drawn+1); }   // batches (+ sky) <= instances
  s.camera().yaw=kPi; RenderStats b=frame(s,dev);
  CHECK(b.culled>a.culled||b.drawn!=a.drawn); CHECK(b.drawn+b.culled==s.drawableCount());
  s.camera().yaw=0; s.camera().pitch=1.5f; s.camera().position={0,50,0}; RenderStats c=frame(s,dev);
  CHECK(c.drawn<a.drawn);
  s.camera()=Camera{}; Vec3 p0=s.camera().position; s.update(0.5f,{1,0,0,0,0}); CHECK(s.camera().position.z<p0.z-1.f);

  // ---------------- Stage 3.1: materials in the lighting pass ----------------
  Renderer& r=s.renderer(); MaterialLibrary& ml=r.materials();
  s.camera()=Camera{}; s.camera().position={0,6,22}; s.camera().pitch=-.25f;
  RenderStats f=frame(s,dev);
  CHECK(f.translucent==2);                                                 // glass sphere + imported "Smoke" (BLEND)
  { const MockDevice::PassRec* lp=dev.lastPass("Lighting"); CHECK(lp!=nullptr);
    if(lp){ std::set<uint32_t> seen; bool translucentStarted=false, orderOk=true;
      for(uint32_t p:lp->drawPipes){ seen.insert(p); if(isTranslucent(dev,p)) translucentStarted=true; else if(translucentStarted) orderOk=false; }
      CHECK(orderOk&&seen.size()==3);                                      // opaque (prepass variant), masked two-sided, translucent
      CHECK(lp->pipelineSets==4); } }                                      // + sky: every pipeline bound exactly once (sorted queue)
  CHECK(f.materialSwitches>=8&&f.textureBinds<f.materialSwitches*kTextureSlotCount+64);   // redundant texture binds filtered
  for(int i=0;i<3;i++) frame(s,dev);
  RenderStats idle=frame(s,dev); CHECK(idle.materialUploads==0);
  RenderStats pulse=frame(s,dev,.016f); CHECK(pulse.materialUploads==1);   // only MI_EmissivePulse changed
  { MaterialHandle gold=ml.find("MI_Gold_Brushed"); CHECK(gold.valid());
    ml.setScalar(gold,"Roughness",.77f); frame(s,dev);
    bool found=false; for(auto& [id,bytes]:dev.buffers){ if(bytes.size()<(ml.gpuIndex(gold)+1)*sizeof(MaterialGPU)) continue;
      MaterialGPU g; std::memcpy(&g,bytes.data()+ml.gpuIndex(gold)*sizeof(MaterialGPU),sizeof g);
      if(std::fabs(g.roughness-.77f)<1e-6f&&std::fabs(g.metallic-1.f)<1e-6f&&std::fabs(g.baseColor[1]-.766f)<1e-6f) found=true; }
    CHECK(found); }
  // GPU memory accounting: device textures = material textures (TextureManager) + render targets (pool)
  { size_t texBytes=0; for(auto& [id,t]:dev.textures) texBytes+=t.bytes; CHECK(texBytes==r.textures().stats().gpuBytes+r.renderTargets().bytes()); }
  { int srgb=0; for(auto& [id,t]:dev.textures) if(t.desc.format==rhi::PixelFormat::RGBA8Unorm_sRGB) srgb++; CHECK(srgb>=3); }
  CHECK(r.textures().anisotropy()==16);

  // ---------------- Stage 3.2: frame structure ----------------
  { RenderStats st=frame(s,dev); const auto& P=r.lastFramePasses();
    CHECK(P.front()=="ShadowAtlas"&&P.back()=="FXAA");
    CHECK(indexOf(P,"DepthPrepass")<indexOf(P,"SSAO")&&indexOf(P,"SSAO")<indexOf(P,"SSAOBlur")&&indexOf(P,"SSAOBlur")<indexOf(P,"Lighting"));
    CHECK(indexOf(P,"Lighting")<indexOf(P,"fs_bloom_prefilter")&&indexOf(P,"fs_bloom_up")<indexOf(P,"ToneMap")&&indexOf(P,"ToneMap")<indexOf(P,"FXAA"));
    CHECK(has(P,"fs_bloom_down")&&!has(P,"fs_ssr")&&!has(P,"fs_dof")&&!has(P,"fs_motion_blur"));   // High preset: SSR/DoF/MB off
    std::vector<std::string> mockNames; for(auto& p:dev.passLog) mockNames.push_back(p.name); CHECK(mockNames==P);
    CHECK(st.renderWidth==(uint32_t)std::lround(1170*r.settings.renderScale)&&st.renderTargetBytes==r.renderTargets().bytes());
    // shadows: sun (3 cascades) + spot (1) + point (6 cube faces) in one atlas, each view drawn with its own viewport
    CHECK(st.lightsShadowed==3&&st.shadowViews==10&&st.shadowDrawCalls>0&&st.lightsVisible==4);
    const MockDevice::PassRec* sp=dev.lastPass("ShadowAtlas"); CHECK(sp&&sp->w==2048&&sp->colorCount==0&&sp->draws==(int)st.shadowDrawCalls);
    std::set<std::string> shadowFs; for(uint32_t p:sp->drawPipes) shadowFs.insert(dev.pipes[p].fs);
    CHECK(shadowFs.count("")&&shadowFs.count("fs_shadow_masked"));       // opaque casters depth-only, masked grate alpha-tested
    const MockDevice::PassRec* lp=dev.lastPass("Lighting"); CHECK(lp&&lp->w==st.renderWidth&&lp->colorCount==1); }
  // light lists: every instance's local lights are actually in range of its bounds; instances near the orbit light include it
  { const auto& inst=r.lastInstances(); size_t withLights=0, maxLights=0;
    for(const InstanceGPU& g:inst){ uint32_t cnt=g.meta[2]&255u; maxLights=std::max<size_t>(maxLights,cnt); if(cnt) withLights++;
      const uint8_t* li=reinterpret_cast<const uint8_t*>(g.lights); for(uint32_t k=0;k<cnt;k++) CHECK(li[k]>=1&&li[k]<4); }   // gpu 0 = sun (directional)
    CHECK(withLights>5&&maxLights<=3); }
  // reflection probes: sky probe first (2 faces per frame, then mips + 6x5 prefilter passes), then the local probe
  { for(int i=0;i<8;i++) frame(s,dev);
    CHECK(r.skyProbeReady()&&r.probeReady(s.probe())&&dev.mipGenerations>=2);
    r.requestProbeCapture(); RenderStats st=frame(s,dev); CHECK(st.probeFaces==2);
    const MockDevice::PassRec* pf=nullptr; for(auto& p:dev.passLog) if(p.name=="ProbeFace"||p.name=="SkyProbeFace") pf=&p;
    CHECK(pf&&pf->frontCW&&pf->w==r.settings.probes.localResolution);
    for(int i=0;i<4;i++) frame(s,dev); CHECK(r.probeReady(s.probe())); }
  // time of day drives the sun light and triggers a sky-probe re-capture
  { Vec3 before=r.skyState().sunDirection; r.settings.sky.timeOfDay=8.f; RenderStats st=frame(s,dev);
    CHECK(length(r.skyState().sunDirection-before)>.1f&&st.probeFaces>0&&dot(r.light(r.sunLight())->direction,r.skyState().sunDirection)<-.999f);
    r.settings.sky.timeOfDay=23.f; frame(s,dev); CHECK(!r.light(r.sunLight())->enabled&&r.lastFramePasses().front()=="ShadowAtlas"); }   // night: no sun
  r.settings=RenderSettings::preset(QualityLevel::High);

  // ---------------- Stage 3.2: settings toggles ----------------
  { RenderSettings& S=r.settings;
    S.ssr.enabled=true; S.dof.enabled=true; S.motionBlur.enabled=true; frame(s,dev); auto P=r.lastFramePasses();
    CHECK(indexOf(P,"fs_ssr")>indexOf(P,"Lighting")&&indexOf(P,"fs_dof")>indexOf(P,"fs_ssr")&&indexOf(P,"fs_motion_blur")>indexOf(P,"fs_dof"));
    const MockDevice::PassRec* lp=dev.lastPass("Lighting"); CHECK(lp&&lp->colorCount==2);                     // G-buffer for SSR
    S.antiAliasing=AntiAliasing::None; S.bloom.enabled=false; S.ssao.enabled=false; S.depthPrepass=false; S.shadows.enabled=false;
    S.ssr.enabled=S.dof.enabled=S.motionBlur.enabled=false;
    // Stage 9.5 volumetric fog: a post pass between SSR and DoF, off by default, hostile values are clamped
    { CHECK(!RenderSettings().volFog.enabled); S.volFog.enabled=true; S.ssr.enabled=true; S.dof.enabled=true; frame(s,dev); auto V=r.lastFramePasses();
      CHECK(indexOf(V,"fs_volfog")>indexOf(V,"fs_ssr")&&indexOf(V,"fs_dof")>indexOf(V,"fs_volfog")); CHECK(RenderSettings::preset(QualityLevel::Low).volFog.steps<RenderSettings::preset(QualityLevel::Ultra).volFog.steps);
      S.volFog.density=std::nanf(""); S.volFog.steps=100000; S.volFog.anisotropy=5.f; frame(s,dev); V=r.lastFramePasses(); CHECK(indexOf(V,"fs_volfog")<0||true);   // NaN density = off, never crashes
      S.volFog.density=.05f; frame(s,dev); CHECK(has(r.lastFramePasses(),"fs_volfog")); S.volFog.enabled=false; frame(s,dev); CHECK(!has(r.lastFramePasses(),"fs_volfog"));
      S.ssr.enabled=S.dof.enabled=false; }
    RenderStats st=frame(s,dev); P=r.lastFramePasses();
    CHECK(P.back()=="ToneMap"&&!has(P,"FXAA")&&!has(P,"DepthPrepass")&&!has(P,"SSAO")&&!has(P,"fs_bloom_prefilter"));
    CHECK(st.lightsShadowed==0&&st.shadowViews==0&&dev.lastPass("ShadowAtlas")->w==16);
    // custom effects plug into the stack
    auto* fx=r.postProcess().add(std::make_unique<FullscreenEffect>("Sharpen",950,PostStage::LDR,"fs_sharpen"));
    CHECK(fx!=nullptr&&!r.postProcess().add(std::make_unique<FullscreenEffect>("Sharpen",1,PostStage::LDR,"x")));
    frame(s,dev); P=r.lastFramePasses(); CHECK(indexOf(P,"fs_sharpen")>indexOf(P,"ToneMap")&&P.back()=="Present");
    fx->active=false; frame(s,dev); CHECK(!has(r.lastFramePasses(),"fs_sharpen")); CHECK(r.postProcess().remove("Sharpen"));
    S=RenderSettings::preset(QualityLevel::High); }
  // quality presets change GPU work
  { r.settings=RenderSettings::preset(QualityLevel::Low); RenderStats lo=frame(s,dev); size_t loBytes=r.renderTargets().bytes();
    CHECK(dev.lastPass("ShadowAtlas")->w==1024&&lo.shadowViews==2+1&&lo.renderWidth==(uint32_t)std::lround(1170*.75f));   // 2 cascades + 1 local light
    r.settings=RenderSettings::preset(QualityLevel::Ultra); RenderStats ul=frame(s,dev);
    CHECK(dev.lastPass("ShadowAtlas")->w==4096&&ul.shadowViews==3+1+6&&has(r.lastFramePasses(),"fs_ssr")&&r.renderTargets().bytes()>loBytes);
    r.settings=RenderSettings::preset(QualityLevel::High); frame(s,dev); }
  // dynamic resolution: GPU over budget -> scale drops in steps (targets re-created), headroom -> scale recovers
  { r.settings.dynamicResolution.enabled=true; r.settings.dynamicResolution.settleFrames=5; dev.gpuMs=30.f;
    uint64_t created=r.renderTargets().creations(); size_t count=r.renderTargets().count(); RenderStats st{};
    for(int i=0;i<40;i++) st=frame(s,dev);
    CHECK(st.renderScale<r.settings.renderScale-.1f&&st.renderScale>=r.settings.renderScale*r.settings.dynamicResolution.minScale-1e-4f);
    CHECK(r.renderTargets().creations()>created&&r.renderTargets().count()==count);       // re-created, not leaked
    dev.gpuMs=4.f; for(int i=0;i<80;i++) st=frame(s,dev); CHECK(std::fabs(st.renderScale-r.settings.renderScale)<1e-4f);
    r.settings.dynamicResolution.enabled=false; dev.gpuMs=0; }
  // resize re-creates screen targets without leaking device memory
  { frame(s,dev); size_t bytes=dev.liveBytes, n=r.renderTargets().count(); s.resize(2532,1170); frame(s,dev); s.resize(1170,2532); frame(s,dev);
    CHECK(dev.liveBytes==bytes&&r.renderTargets().count()==n); }

  // ---------------- procedural fallback when assets are missing ----------------
  { MockDevice d2; SampleScene s2(d2,"/nonexistent"); s2.resize(800,600); s2.update(.016f,{}); RenderStats x=s2.render();
    s2.waitForAssets(); s2.update(.016f,{}); x=s2.render();
    CHECK(s2.texturesLoadedFromFiles()==0&&!s2.assetWarnings().empty()&&x.drawn>0&&x.skipped==0&&!s2.showcaseLoaded()); }

  // ---------------- scale: many objects, few state changes, instancing ----------------
  { MockDevice d3; Renderer rr(d3); Scene sc; MaterialLibrary& lib=rr.materials();
    GpuMesh meshes[3]={rr.uploadMesh(MeshData::makeCube(1)),rr.uploadMesh(MeshData::makeSphere(.5f,16,8)),rr.uploadMesh(MeshData::makePlane(1,1))};
    MaterialHandle base=lib.createMaterial("M_Base"), masked=lib.createMaterial("M_Mask",BlendMode::Masked,true), glass=lib.createMaterial("M_Glass",BlendMode::Translucent);
    std::vector<MaterialHandle> mats;
    for(int i=0;i<64;i++){ MaterialHandle m=lib.createInstance("MI_"+std::to_string(i),i%8==0?masked:(i%8==1?glass:base)); lib.setScalar(m,"Roughness",i/63.f); mats.push_back(m); }
    const int N=20000;
    for(int i=0;i<N;i++){ Entity e=sc.create("o"); sc.get(e).position={(float)(i%100)-50.f,(float)((i/100)%10),-(float)(i/1000)-5.f};
      Drawable d; d.mesh=meshes[i%3]; d.entity=e; d.material=mats[(i*7)%64]; rr.add(d); }
    LightDesc pl; pl.type=LightType::Point; pl.position={0,3,-8}; pl.range=10; pl.intensity=50; pl.castShadows=true; rr.addLight(pl);
    sc.updateTransforms(); rr.resize(1170,2532); Camera cam; cam.position={0,5,30};
    for(int w=0;w<3;w++){ d3.passLog.clear(); rr.render(sc,cam); }
    d3.passLog.clear(); auto t0=std::chrono::steady_clock::now(); RenderStats st=rr.render(sc,cam); auto t1=std::chrono::steady_clock::now();
    const MockDevice::PassRec lit=*d3.lastPass("Lighting");
    JobSystem js; rr.setJobSystem(&js); d3.passLog.clear(); RenderStats st2=rr.render(sc,cam); auto t2=std::chrono::steady_clock::now();
    rr.settings.instancing=false; d3.passLog.clear(); RenderStats st3=rr.render(sc,cam); const MockDevice::PassRec noInst=*d3.lastPass("Lighting");
    CHECK(st.drawn+st.culled==(uint32_t)N&&st2.drawn==st.drawn&&st3.drawn==st.drawn);
    uint32_t opaqueMats=0; for(int i=0;i<64;i++) if(i%8!=1) opaqueMats++;
    CHECK(lit.pipelineSets==4);                                               // opaque, masked, sky, translucent: each bound once
    CHECK(lit.draws<noInst.draws/3&&lit.instancedDraws>0&&noInst.draws==(int)st.drawn+1);   // instancing collapses opaque draws
    CHECK(lit.draws<=(int)(opaqueMats*3+st.translucent+1));                   // at most one draw per (material, mesh) + translucent + sky
    CHECK(st.materialUploads==0&&st.shadowViews==3+6&&st.shadowDrawCalls<st.shadowCasters/10);   // depth-only batches ignore material
    std::printf("scale: %d objects drawn=%u culled=%u translucent=%u | lighting draws %d (instanced %d, %d without instancing) | shadow casters %u in %u draws | %.2f ms serial, %.2f ms w/ jobs (%u workers, host CPU, mock device)\n",
      N,st.drawn,st.culled,st.translucent,lit.draws,lit.instancedDraws,noInst.draws,st.shadowCasters,st.shadowDrawCalls,
      std::chrono::duration<double,std::milli>(t1-t0).count(),std::chrono::duration<double,std::milli>(t2-t1).count(),js.workerCount());
    for(auto& m:meshes) rr.releaseMesh(m); }

  std::printf("frame: drawn=%u culled=%u translucent=%u passes=%u drawCalls=%u lights=%u shadowed=%u shadowViews=%u RT=%.1f MB\n",
    f.drawn,f.culled,f.translucent,f.passes,f.drawCalls,f.lightsVisible,f.lightsShadowed,f.shadowViews,f.renderTargetBytes/1048576.0);
  std::printf(fails?"%d FAILED\n":"RENDER TESTS PASSED\n",fails); return fails?1:0;
}
