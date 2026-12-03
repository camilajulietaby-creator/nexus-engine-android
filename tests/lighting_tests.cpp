// Stage 3.2 CPU-side tests: light falloff, exposure/tone mapping references, cube-map face frames (checked against
// the OpenGL/Metal cube-map table), cascaded shadow fitting, atlas allocation, solar position, dynamic resolution,
// SSAO kernel, white balance and render-target accounting.
#include "MockDevice.h"
#include "../engine/render/Shadows.h"
#include "../engine/render/Sky.h"
#include "../engine/render/DynamicResolution.h"
#include "../engine/render/PostProcess.h"
#include "../engine/render/RenderTargets.h"
#include <algorithm>
#include <random>
using namespace nx;
int fails=0;
static bool near(float a,float b,float e=1e-4f){ return std::fabs(a-b)<=e; }

static void testFalloff(){
  using namespace lighting;
  CHECK(distanceAttenuation(10,10)==0&&distanceAttenuation(11,10)==0&&near(distanceAttenuation(0,10),1));
  float prev=2; for(float d=0;d<10;d+=.25f){ float a=distanceAttenuation(d,10); CHECK(a<=prev&&a>=0); prev=a; }   // monotonic
  CHECK(near(distanceAttenuation(2,1000),1.f/5.f,1e-3f));                  // far from the window: inverse square 1/(d^2+1)
  float co=cosDeg(30), inv=1.f/(cosDeg(20)-co);
  CHECK(near(spotAttenuation(cosDeg(10),co,inv),1)&&spotAttenuation(cosDeg(35),co,inv)==0);
  float mid=spotAttenuation(cosDeg(25),co,inv); CHECK(mid>0&&mid<1);
  CHECK(near(exposureFromEV100(-0.2630344f),1.f,1e-5f)&&near(exposureFromEV100(1.f)*2,exposureFromEV100(0.f),1e-6f));   // +1 EV halves exposure
  float p=0; for(float x=0;x<20;x+=.1f){ float y=acesFitted(x); CHECK(y>=p&&y<=1); p=y; } CHECK(acesFitted(0)==0&&acesFitted(100)>.99f);
  CHECK(near(linearToSRGB(.5f),.7353569f,1e-5f));
}

static void testCubeFaces(){
  // OpenGL / Metal cube-map table: face, major axis, sc, tc. s=(sc/|ma|+1)/2, t=(tc/|ma|+1)/2, t=0 is the top row.
  auto glLookup=[](Vec3 r,int& face,float& s,float& t){ float ax=std::fabs(r.x),ay=std::fabs(r.y),az=std::fabs(r.z),sc,tc,ma;
    if(ax>=ay&&ax>=az){ ma=ax; if(r.x>0){ face=0; sc=-r.z; tc=-r.y; } else { face=1; sc=r.z; tc=-r.y; } }
    else if(ay>=az){ ma=ay; if(r.y>0){ face=2; sc=r.x; tc=r.z; } else { face=3; sc=r.x; tc=-r.z; } }
    else { ma=az; if(r.z>0){ face=4; sc=r.x; tc=-r.y; } else { face=5; sc=-r.x; tc=-r.y; } }
    s=(sc/ma+1)*.5f; t=(tc/ma+1)*.5f; };
  Mat4 proj=Mat4::perspective(kPi/2,1,.1f,10);
  std::mt19937 rng(7); std::uniform_real_distribution<float> U(-1,1); int bad=0;
  for(int i=0;i<2000;i++){
    Vec3 r=normalize({U(rng),U(rng),U(rng)}); int face; float s,t; glLookup(r,face,s,t);
    CHECK(face==lighting::cubeFace(r));
    // rendering side: the engine's face view must put this direction at the texel (s,t) of that face
    Vec3 ndc=(proj*lighting::cubeFaceView({0,0,0},face)).project(r);
    float rs=(ndc.x+1)*.5f, rt=(1-ndc.y)*.5f;                              // Metal: render-target row 0 = NDC y +1
    if(!near(rs,s,1e-4f)||!near(rt,t,1e-4f)||ndc.z<0||ndc.z>1) bad++;
    // sampling side (shader cubeDir): forward + (2s-1) right - (2t-1) up reproduces the direction
    lighting::CubeFaceBasis b=lighting::cubeFaceBasis(face); Vec3 d=normalize(b.forward+b.right*(2*s-1)-b.up*(2*t-1));
    if(length(d-r)>1e-4f) bad++;
  }
  CHECK(bad==0);
  for(int f=0;f<6;f++){ Mat4 v=lighting::cubeFaceView({1,2,3},f); float det=v.at(0,0)*(v.at(1,1)*v.at(2,2)-v.at(1,2)*v.at(2,1))-v.at(0,1)*(v.at(1,0)*v.at(2,2)-v.at(1,2)*v.at(2,0))+v.at(0,2)*(v.at(1,0)*v.at(2,1)-v.at(1,1)*v.at(2,0));
    CHECK(near(det,-1.f)); }                                               // mirrored views -> clockwise front faces in capture passes
}

static void testCascades(){
  ShadowSettings s; s.cascadeCount=4; s.maxDistance=80; s.splitLambda=.75f;
  auto sp=shadows::cascadeSplits(.1f,80,4,.75f); CHECK(sp.size()==4&&near(sp[3],80));
  for(size_t i=1;i<sp.size();i++) CHECK(sp[i]>sp[i-1]);
  CHECK(sp[0]<80.f/4);                                                     // log-weighted: near cascade much shorter than uniform
  Camera cam; cam.position={3,4,10}; cam.yaw=.6f; cam.pitch=-.3f; float aspect=1170.f/2532.f;
  AABB scene{{-50,-1,-50},{50,30,50}}; Vec3 L=normalize(Vec3{-.3f,-1,-.4f});
  std::vector<ShadowView> cs; shadows::directionalCascades(cam,aspect,L,scene,s,1024,cs);
  CHECK(cs.size()==4);
  float prev=cam.nearZ;
  for(const ShadowView& v:cs){
    Vec3 c[8]; shadows::frustumSliceCorners(cam,aspect,prev,v.splitFar,c);
    for(Vec3 p:c){ Vec3 q=v.viewProj.transformPoint(p); CHECK(std::fabs(q.x)<=1.001f&&std::fabs(q.y)<=1.001f&&q.z>=0&&q.z<=1); }
    for(int i=0;i<8;i++){ Vec3 p{(i&1)?scene.max.x:scene.min.x,(i&2)?scene.max.y:scene.min.y,(i&4)?scene.max.z:scene.min.z};
      CHECK(v.viewProj.transformPoint(p).z>=-1e-4f); }                     // every scene caster is in front of the near plane
    CHECK(v.texelWorld>0); prev=v.splitFar; }
  CHECK(cs[0].texelWorld<cs[3].texelWorld);                                // near cascade has the finest texels
  // stability: translating the camera keeps the world grid on texel centres (no shimmering) and radius unchanged
  std::vector<ShadowView> cs2; Camera cam2=cam; cam2.position=cam.position+Vec3{.0137f,0,.0211f};
  shadows::directionalCascades(cam2,aspect,L,scene,s,1024,cs2);
  for(size_t k=0;k<cs.size();k++){ Vec3 o=cs2[k].viewProj.transformPoint({0,0,0}); float tx=o.x*512.f, ty=o.y*512.f;
    CHECK(near(tx,std::round(tx),2e-3f)&&near(ty,std::round(ty),2e-3f)&&near(cs[k].texelWorld,cs2[k].texelWorld,1e-6f)); }
  // rotating the camera in place does not change the cascade size either (sphere fitting)
  std::vector<ShadowView> cs3; Camera cam3=cam; cam3.yaw+=1.3f; shadows::directionalCascades(cam3,aspect,L,scene,s,1024,cs3);
  for(size_t k=0;k<cs.size();k++) CHECK(near(cs[k].texelWorld,cs3[k].texelWorld,1e-6f));
  // spot / point views
  LightDesc spot; spot.type=LightType::Spot; spot.position={0,5,0}; spot.direction={0,-1,0}; spot.range=10; spot.outerConeDeg=30;
  ShadowView sv=shadows::spotView(spot,512); Vec3 q=sv.viewProj.project({0,0,0}); CHECK(near(q.x,0)&&near(q.y,0)&&q.z>0&&q.z<1);
  Vec3 edge=sv.viewProj.project({std::tan(25*kPi/180)*4.9f,.1f,0}); CHECK(std::fabs(edge.x)<1&&std::fabs(edge.y)<1);   // inside the cone
  LightDesc pt; pt.type=LightType::Point; pt.position={1,2,3}; pt.range=8; ShadowView pv[6]; shadows::pointViews(pt,256,pv);
  std::mt19937 rng(3); std::uniform_real_distribution<float> U(-1,1);
  for(int i=0;i<500;i++){ Vec3 d=normalize({U(rng),U(rng),U(rng)}); int f=lighting::cubeFace(d); Vec3 p=pt.position+d*4.f;
    Vec3 n=pv[f].viewProj.project(p); CHECK(std::fabs(n.x)<=1.f&&std::fabs(n.y)<=1.f&&n.z>0&&n.z<1); }   // chosen face covers it
}

static void testAtlas(){
  ShadowAtlasAllocator a; a.reset(2048); std::vector<AtlasRect> r; AtlasRect t;
  for(int i=0;i<3;i++){ CHECK(a.allocate(1024,t)); r.push_back(t); }
  CHECK(a.allocate(512,t)); r.push_back(t);
  for(int i=0;i<6;i++){ CHECK(a.allocate(256,t)); r.push_back(t); }
  CHECK(a.allocate(300,t)&&t.size==512); r.push_back(t);                    // rounded up to a power of two
  for(size_t i=0;i<r.size();i++){ CHECK(r[i].x+r[i].size<=2048&&r[i].y+r[i].size<=2048&&r[i].x%r[i].size==0&&r[i].y%r[i].size==0);
    for(size_t j=i+1;j<r.size();j++){ bool sep=r[i].x+r[i].size<=r[j].x||r[j].x+r[j].size<=r[i].x||r[i].y+r[i].size<=r[j].y||r[j].y+r[j].size<=r[i].y; CHECK(sep); } }
  CHECK(a.usedTexels()==3ull*1024*1024+2ull*512*512+6ull*256*256);
  uint64_t before=a.usedTexels(); int extra=0; while(a.allocate(256,t)) extra++;
  CHECK(a.usedTexels()==2048ull*2048&&extra==(int)((2048ull*2048-before)/(256*256))&&!a.allocate(4096,t));   // fills exactly, never overlaps
}

static void testSky(){
  // equinox (day 80), equator, noon: sun at the zenith; latitude -33 (Mendoza): noon sun to the north (-z) at ~57 deg
  Vec3 z=sky::sunDirection(12,0,80); CHECK(z.y>.99f);
  Vec3 m=sky::sunDirection(12,-32.9f,80); CHECK(near(std::asin(m.y)*180/kPi,57.1f,1.5f)&&m.z<0);
  Vec3 morning=sky::sunDirection(8,-32.9f,80), evening=sky::sunDirection(16,-32.9f,80);
  CHECK(morning.x>.3f&&evening.x<-.3f&&near(morning.y,evening.y,.02f));      // rises east (+x), sets west, symmetric
  CHECK(sky::sunDirection(0,-32.9f,80).y<-.5f);                              // midnight below the horizon
  SkySettings ss; ss.timeOfDay=12; ss.dayOfYear=355; SkyState noon=sky::evaluate(ss); ss.timeOfDay=18.5f; SkyState dusk=sky::evaluate(ss);
  CHECK(noon.sunColor.z>dusk.sunColor.z&&dusk.sunColor.x>dusk.sunColor.z);  // low sun is redder (longer air mass)
  CHECK(noon.nightFactor==0&&noon.zenith.z>noon.zenith.x);
  ss.timeOfDay=1; SkyState night=sky::evaluate(ss); CHECK(night.nightFactor>.99f&&night.sunColor.x==0&&night.zenith.z<.05f);
  ss.dynamic=false; ss.sunDirectionOverride={0,-1,0}; CHECK(sky::evaluate(ss).sunDirection.y>.999f);
}

static void testDynamicResolution(){
  DynamicResolutionSettings s; s.enabled=true; s.targetFrameMs=16.6f; s.minScale=.6f; s.step=.05f; s.settleFrames=10;
  DynamicResolution d; float sc=1;
  for(int i=0;i<9;i++) sc=d.update(25,s); CHECK(sc==1);                     // waits for settleFrames before acting
  for(int i=0;i<200;i++) sc=d.update(25,s); CHECK(near(sc,.6f,1e-4f));     // clamps at minScale
  for(int i=0;i<300;i++) sc=d.update(15,s); CHECK(near(sc,.6f,1e-4f));     // inside the hysteresis band: holds
  for(int i=0;i<300;i++) sc=d.update(8,s); CHECK(near(sc,1.f,1e-4f));      // headroom: back to full resolution
  uint32_t changes=d.changes(); for(int i=0;i<50;i++) d.update(0,s); CHECK(d.changes()==changes);   // unknown GPU time: no change
  s.enabled=false; CHECK(d.update(40,s)==1.f);
}

static void testPostHelpers(){
  float k[16][4]; post::ssaoKernel(12,k);
  for(int i=0;i<12;i++){ float l=std::sqrt(k[i][0]*k[i][0]+k[i][1]*k[i][1]+k[i][2]*k[i][2]); CHECK(k[i][2]>0&&l<=1.0001f&&l>=.099f); }
  for(int i=12;i<16;i++) CHECK(k[i][0]==0&&k[i][2]==0);
  Vec3 n=post::whiteBalance(0,0); CHECK(near(n.x,1)&&near(n.y,1)&&near(n.z,1));
  Vec3 w=post::whiteBalance(1,0); CHECK(w.x>w.z&&near(.2126f*w.x+.7152f*w.y+.0722f*w.z,1,1e-5f));   // warmer, luminance preserved
  CHECK(post::bloomLevels(1170,2532,5)==5&&post::bloomLevels(64,64,6)==3&&post::bloomLevels(8,8,4)==0);
  PostProcessStack st; CHECK(st.effects().size()==5&&st.effects()[0]->name()=="SSR"&&st.effects()[1]->name()=="VolumetricFog"&&st.effects()[4]->name()=="Bloom");
  CHECK(st.add(std::make_unique<FullscreenEffect>("Grain",175,PostStage::HDR,"fs_grain"))!=nullptr&&st.effects()[2]->name()=="Grain");
  CHECK(st.remove("Grain")&&!st.find("Grain")&&!st.remove("Grain"));
}

static void testRenderTargets(){
  MockDevice dev; dev.inFrame=false;
  { RenderTargetPool pool(dev); RenderTargetDesc d; d.width=100; d.height=50; d.format=rhi::PixelFormat::RGBA16Float;
    rhi::TextureHandle a=pool.get("A",d); CHECK(a.valid()&&pool.get("A",d)==a&&pool.bytes()==100*50*8&&pool.creations()==1);
    d.width=200; rhi::TextureHandle b=pool.get("A",d); CHECK(b!=a&&pool.count()==1&&pool.bytes()==200*50*8&&dev.textures.size()==1);
    RenderTargetDesc c; c.width=c.height=64; c.mipLevels=3; c.type=rhi::TextureType::Cube; c.format=rhi::PixelFormat::RGBA16Float;
    pool.get("Cube",c); CHECK(RenderTargetPool::sizeOf(c)==6u*8u*(64*64+32*32+16*16)&&pool.bytes()==200*50*8+RenderTargetPool::sizeOf(c));
    size_t devBytes=0; for(auto& [id,t]:dev.textures) devBytes+=t.bytes; CHECK(devBytes==pool.bytes()); }
  CHECK(dev.textures.empty());
}

int main(){
  testFalloff(); testCubeFaces(); testCascades(); testAtlas(); testSky(); testDynamicResolution(); testPostHelpers(); testRenderTargets();
  std::printf(fails?"%d FAILED\n":"LIGHTING TESTS PASSED\n",fails); return fails?1:0;
}
