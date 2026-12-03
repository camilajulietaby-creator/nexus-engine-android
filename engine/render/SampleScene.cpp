#include "SampleScene.h"
namespace nx {
SampleScene::SampleScene(rhi::IRenderDevice& dev,const std::string& assetRoot):renderer_(dev),assets_(renderer_){
  GpuMesh plane=renderer_.uploadMesh(MeshData::makePlane(60,1)), cube=renderer_.uploadMesh(MeshData::makeCube(1.f)),
          sphere=renderer_.uploadMesh(MeshData::makeSphere(.5f,48,24));
  MaterialLibrary& ml=renderer_.materials();
  std::string tex=assetRoot.empty()?std::string():assetRoot+"/textures/";
  auto load=[&](MaterialHandle m,TextureSlot s,const char* file)->bool{
    if(tex.empty()) return false;
    std::string err;
    if(ml.loadTexture(m,s,tex+file,&err)){ filesLoaded_++; return true; }
    warnings_+=err+"\n"; return false; };

  // ---- master materials ----
  MaterialHandle mStd=ml.createMaterial("M_Standard");
  MaterialHandle mMasked=ml.createMaterial("M_Masked",BlendMode::Masked,true);
  MaterialHandle mGlass=ml.createMaterial("M_Translucent",BlendMode::Translucent);

  // ---- floor: textured tiles (UV tiling 15 over 60 m) ----
  MaterialHandle floor=ml.createInstance("MI_FloorTiles",mStd); float tile[2]={15,15}; ml.setVector(floor,"UVTiling",tile,2);
  bool texturedFloor=load(floor,TextureSlot::BaseColor,"tiles_albedo.jpg");
  if(texturedFloor){ load(floor,TextureSlot::Normal,"tiles_normal.png"); load(floor,TextureSlot::Roughness,"tiles_roughness.png");
                     load(floor,TextureSlot::AmbientOcclusion,"tiles_ao.png"); ml.setScalar(floor,"Roughness",1.f); }
  else { TextureId chk=renderer_.createCheckerTexture(); ml.setTexture(floor,TextureSlot::BaseColor,chk); renderer_.textures().release(chk);
         float t16[2]={16,16}; ml.setVector(floor,"UVTiling",t16,2); ml.setScalar(floor,"Roughness",.7f); }

  // ---- metal & dielectric presets (linear base colours; metals use measured F0 values) ----
  struct Preset{ const char* name; float r,g,b,metallic,rough; };
  const Preset presets[]={{"MI_Gold",1.f,.766f,.336f,1,.25f},{"MI_Copper",.955f,.638f,.538f,1,.35f},{"MI_Aluminium",.913f,.922f,.924f,1,.45f},
                          {"MI_Iron",.56f,.57f,.58f,1,.6f},{"MI_RedPlastic",.6f,.05f,.04f,0,.3f},{"MI_BluePlastic",.04f,.12f,.55f,0,.15f},
                          {"MI_GreenRubber",.06f,.25f,.08f,0,.9f},{"MI_WhiteCeramic",.85f,.85f,.82f,0,.08f}};
  std::vector<MaterialHandle> cubeMats;
  for(const Preset& p:presets){ MaterialHandle m=ml.createInstance(p.name,mStd); ml.setColor(m,"BaseColor",p.r,p.g,p.b);
    ml.setScalar(m,"Metallic",p.metallic); ml.setScalar(m,"Roughness",p.rough); cubeMats.push_back(m); }
  MaterialHandle brushedGold=ml.createInstance("MI_Gold_Brushed",cubeMats[0]); ml.setScalar(brushedGold,"Roughness",.55f);   // instance of instance
  cubeMats.push_back(brushedGold);
  MaterialHandle panel=ml.createInstance("MI_EmissivePanel",mStd); ml.setColor(panel,"BaseColor",.05f,.05f,.05f);
  ml.setScalar(panel,"Roughness",.4f); ml.setScalar(panel,"EmissiveIntensity",4.f);
  if(!load(panel,TextureSlot::Emissive,"panel_emissive.png")) ml.setColor(panel,"EmissiveColor",1.f,.75f,.35f);
  cubeMats.push_back(panel);
  pulse_=ml.createInstance("MI_EmissivePulse",panel); ml.setColor(pulse_,"EmissiveColor",.3f,.6f,1.f); cubeMats.push_back(pulse_);
  cubeMats.push_back(cubeMats[4]);

  auto add=[&](const char* n,const GpuMesh& m,Vec3 p,Vec3 s,MaterialHandle mat){
    Entity e=scene_.create(n); Node& nd=scene_.get(e); nd.position=p; nd.scale=s;
    Drawable d; d.mesh=m; d.entity=e; d.material=mat; renderer_.add(d); return e; };
  add("floor",plane,{0,0,0},{1,1,1},floor);
  MaterialHandle chrome=ml.createInstance("MI_Chrome",mStd); ml.setColor(chrome,"BaseColor",.95f,.95f,.95f);
  ml.setScalar(chrome,"Metallic",1); ml.setScalar(chrome,"Roughness",.08f);
  add("pillar",cube,{0,1.5f,0},{1,3,1},chrome);
  for(int i=0;i<12;i++){ float a=i*2*kPi/12; spinners_.push_back(add("cube",cube,{std::cos(a)*8,1.f,std::sin(a)*8},{1.2f,1.2f,1.2f},cubeMats[i%cubeMats.size()])); }
  // roughness sweeps: outer ring metallic, inner ring dielectric (same instance hierarchy, one parameter varies)
  MaterialHandle sweepMetal=ml.createInstance("MI_SweepMetal",mStd); ml.setColor(sweepMetal,"BaseColor",.95f,.93f,.88f); ml.setScalar(sweepMetal,"Metallic",1);
  MaterialHandle sweepPlastic=ml.createInstance("MI_SweepPlastic",mStd); ml.setColor(sweepPlastic,"BaseColor",.7f,.18f,.05f);
  for(int i=0;i<8;i++){ float a=(i+.5f)*2*kPi/8, r=(float)i/7.f;
    MaterialHandle mm=ml.createInstance("MI_SweepMetal_"+std::to_string(i),sweepMetal); ml.setScalar(mm,"Roughness",r);
    MaterialHandle mp=ml.createInstance("MI_SweepPlastic_"+std::to_string(i),sweepPlastic); ml.setScalar(mp,"Roughness",r);
    add("sphere",sphere,{std::cos(a)*14,.8f,std::sin(a)*14},{1.6f,1.6f,1.6f},mm);
    add("sphere",sphere,{std::cos(a)*11.5f,.6f,std::sin(a)*11.5f},{1.2f,1.2f,1.2f},mp); }
  // masked grate (alpha-tested, two-sided) and translucent glass
  MaterialHandle grate=ml.createInstance("MI_Grate",mMasked); ml.setScalar(grate,"Metallic",1); ml.setScalar(grate,"Roughness",.5f);
  float g4[2]={2,2}; ml.setVector(grate,"UVTiling",g4,2);
  if(!load(grate,TextureSlot::BaseColor,"grate_albedo.png")){
    Image img; img.width=img.height=64; img.pixels.resize(64*64*4);
    for(uint32_t y=0;y<64;y++)for(uint32_t x=0;x<64;x++){ uint8_t* p=&img.pixels[(y*64+x)*4]; bool bar=(x%16)<4||(y%16)<4; p[0]=150;p[1]=140;p[2]=125;p[3]=bar?255:0; }
    TextureId t=renderer_.textures().create("__grate_fallback",img,TextureUsage::BaseColor); ml.setTexture(grate,TextureSlot::BaseColor,t); renderer_.textures().release(t); }
  add("grate",cube,{4.5f,1.2f,3.f},{2.4f,2.4f,.08f},grate);
  MaterialHandle glass=ml.createInstance("MI_Glass",mGlass); ml.setColor(glass,"BaseColor",.9f,.95f,1.f);
  ml.setScalar(glass,"Opacity",.25f); ml.setScalar(glass,"Roughness",.05f); ml.setScalar(glass,"Specular",.5f);
  add("glass",sphere,{-4.5f,1.4f,3.f},{2.2f,2.2f,2.2f},glass);
  camera_.position={0,3,16};
  // Stage 3.2: local lights (one shadowed point light orbiting the pillar, a shadowed spot on the grate, a warm fill
  // light) and a reflection probe around the centre of the scene; the sun comes from the dynamic sky.
  LightDesc pl; pl.type=LightType::Point; pl.position={4,2.5f,0}; pl.color={.45f,.7f,1.f}; pl.intensity=40.f; pl.range=12.f; pl.castShadows=true;
  orbitLight_=renderer_.addLight(pl);
  LightDesc sl; sl.type=LightType::Spot; sl.position={7.5f,6.f,7.f}; sl.direction=normalize(Vec3{4.5f,1.2f,3.f}-sl.position); sl.color={1,.85f,.6f};
  sl.intensity=120.f; sl.range=18.f; sl.innerConeDeg=14.f; sl.outerConeDeg=24.f; sl.castShadows=true; spotLight_=renderer_.addLight(sl);
  LightDesc wl; wl.type=LightType::Point; wl.position={-6,1.2f,-6}; wl.color={1,.55f,.25f}; wl.intensity=18.f; wl.range=8.f; warmLight_=renderer_.addLight(wl);
  ReflectionProbeDesc pd; pd.position={0,2,0}; pd.boxMin={-16,-.5f,-16}; pd.boxMax={16,12,16}; probe_=renderer_.addReflectionProbe(pd);
  // Stage 4: imported model, loaded off the main thread; instantiated by update() once the GPU upload is finalized.
  showcaseAnchor_=scene_.create("showcase_anchor"); scene_.get(showcaseAnchor_).position={0,0,4.5f};
  if(!assetRoot.empty()) showcaseModel_=assets_.loadModelAsync(assetRoot+"/models/showcase.glb");
}
void SampleScene::instantiatePending(){
  assets_.update();
  if(!showcaseModel_.valid()||showcase_.valid()) return;
  if(assets_.state(showcaseModel_)==AssetState::Failed){ warnings_+=assets_.error(showcaseModel_)+"\n"; assets_.release(showcaseModel_); showcaseModel_={}; return; }
  if(assets_.state(showcaseModel_)!=AssetState::Ready) return;
  showcase_=assets_.instantiate(showcaseModel_,scene_,showcaseAnchor_);
  const ModelAsset* a=assets_.get(showcaseModel_);
  for(size_t i=0;i<a->data.nodes.size();i++) if(a->data.nodes[i].name=="Orbit") orbit_=showcase_.nodes[i];
  for(const std::string& w:a->data.warnings) warnings_+="showcase.glb: "+w+"\n";
}
void SampleScene::waitForAssets(){ assets_.waitIdle(); instantiatePending(); }
void SampleScene::update(float dt,const SampleInput& in){
  time_+=dt; camera_.look(-in.lookDX,-in.lookDY);
  const float speed=8.f; camera_.move(in.moveForward*speed*dt,in.moveStrafe*speed*dt,in.moveUp*speed*dt);
  if(std::isfinite(in.zoom)&&in.zoom!=0.f) camera_.move(std::max(-20.f,std::min(20.f,in.zoom)),0.f,0.f);
  for(size_t i=0;i<spinners_.size();i++) scene_.get(spinners_[i]).rotation=
    Quat::fromAxisAngle({0.3f,1,0.2f},time_*(0.6f+0.1f*(float)i));
  if(dt>0) renderer_.materials().setScalar(pulse_,"EmissiveIntensity",3.f+2.5f*std::sin(time_*2.f));   // runtime parameter change -> 1 re-upload
  instantiatePending();                                            // finalize async model loads (GPU upload happens here)
  if(scene_.alive(orbit_)) scene_.get(orbit_).rotation=Quat::fromAxisAngle({0,1,0},time_*0.8f);
  if(LightDesc* l=renderer_.light(orbitLight_)) l->position={std::cos(time_*.5f)*4.f,2.5f,std::sin(time_*.5f)*4.f};
  if(dayCycleSpeed!=0.f){ float& t=renderer_.settings.sky.timeOfDay; t=std::fmod(t+dt*dayCycleSpeed+24.f,24.f); }
  scene_.updateTransforms();
}
}
