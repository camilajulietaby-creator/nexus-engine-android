// Stage 3.1 tests: image decoders (PNG/JPEG), mip chains, TextureManager, MaterialLibrary, BRDF reference, tangents.
// Fixtures in tests/data are produced by tools/gen_assets.py; expected PNG pixels are exact, JPEG references come
// from libjpeg (via Pillow) so they are an independent decoder.
#include "MockDevice.h"
#include "../engine/render/Material.h"
#include "../engine/render/BRDF.h"
#include "../engine/assets/Mesh.h"
#include <cmath>
#include <fstream>
#include <iterator>
#include <random>
using namespace nx;
int fails=0;
#ifndef NX_SOURCE_DIR
#define NX_SOURCE_DIR "."
#endif
static const std::string kData=NX_SOURCE_DIR "/tests/data/";
static std::vector<uint8_t> readFile(const std::string& p){ std::ifstream f(p,std::ios::binary); return {std::istreambuf_iterator<char>(f),{}}; }
static bool loadExpected(const std::string& p,Image& out){
  std::vector<uint8_t> b=readFile(p); if(b.size()<8) return false;
  std::memcpy(&out.width,b.data(),4); std::memcpy(&out.height,b.data()+4,4); out.pixels.assign(b.begin()+8,b.end());
  return out.pixels.size()==(size_t)out.width*out.height*4;
}
static bool near(float a,float b,float e){ return std::fabs(a-b)<=e; }

static void testImages(){
  const char* pngs[]={"rgba8_filters","rgb8_interlaced","rgba16","gray1","gray2","gray4","gray1_interlaced","gray2_interlaced","gray4_interlaced",
                      "gray8_trns","graya8","palette4_trns","rgba8_stored","rgba8_pil"};
  for(const char* n:pngs){
    Image img,exp; std::string err; bool ok=loadImageFile(kData+n+".png",img,&err);
    CHECK(ok); CHECK(loadExpected(kData+n+".png.rgba",exp));
    if(!ok){ std::printf("  %s: %s\n",n,err.c_str()); continue; }
    CHECK(img.width==exp.width&&img.height==exp.height);
    if(img.pixels!=exp.pixels){ std::printf("  PNG mismatch: %s\n",n); fails++; }
  }
  const char* jpgs[]={"jpeg444","jpeg420","jpeg422","jpeg420_restart","jpeg_gray"};
  for(const char* n:jpgs){
    Image img,exp; std::string err; bool ok=loadImageFile(kData+n+".jpg",img,&err); CHECK(ok); CHECK(loadExpected(kData+n+".jpg.rgba",exp));
    if(!ok){ std::printf("  %s: %s\n",n,err.c_str()); continue; }
    CHECK(img.width==exp.width&&img.height==exp.height); if(img.pixels.size()!=exp.pixels.size()) continue;
    double sum=0; int mx=0; for(size_t i=0;i<img.pixels.size();i++){ int d=std::abs(img.pixels[i]-exp.pixels[i]); sum+=d; mx=std::max(mx,d); }
    double mean=sum/img.pixels.size();
    std::printf("  %-16s vs libjpeg: mean |diff| %.3f, max %d\n",n,mean,mx);
    CHECK(mean<1.5); CHECK(mx<=24);                       // IDCT / chroma upsampling differ slightly from libjpeg
  }
  { Image img; std::string err; CHECK(!loadImageFile(kData+"jpeg_progressive.jpg",img,&err)); CHECK(err.find("progressive")!=std::string::npos); }
  { Image img; std::string err; CHECK(!loadImageFile(kData+"corrupt_crc.png",img,&err)); CHECK(err.find("CRC")!=std::string::npos); }
  { Image img; std::string err; CHECK(!loadImageFile(kData+"missing.png",img,&err)); CHECK(!err.empty()); }
  { uint8_t junk[16]={1,2,3}; Image img; std::string err; CHECK(!decodeImage(junk,16,img,&err)); CHECK(detectImageFormat(junk,16)==ImageFormat::Unknown); }
  // platform decoder fallback hook (used for HEIC / progressive JPEG via ImageIO on iOS)
  { setPlatformImageDecoder([](const uint8_t*,size_t,Image& o,std::string*){ o.width=o.height=1; o.pixels={1,2,3,4}; return true; });
    std::vector<uint8_t> prog=readFile(kData+"jpeg_progressive.jpg"); Image img; CHECK(decodeImage(prog.data(),prog.size(),img)); CHECK(img.pixels[3]==4);
    setPlatformImageDecoder(nullptr); CHECK(!decodeImage(prog.data(),prog.size(),img)); }
  // robustness: truncated and bit-flipped inputs must fail cleanly or decode, never crash (run under ASan/UBSan)
  { std::mt19937 rng(1234); int decoded=0,rejected=0;
    for(const char* f:{"rgba8_filters.png","rgb8_interlaced.png","palette4_trns.png","rgba8_pil.png","jpeg420_restart.jpg","jpeg444.jpg","jpeg_gray.jpg"}){
      std::vector<uint8_t> src=readFile(kData+f);
      for(size_t cut=1;cut<src.size();cut+=std::max<size_t>(1,src.size()/97)){ Image img; (decodeImage(src.data(),cut,img)?decoded:rejected)++; }
      for(int it=0;it<300;it++){ std::vector<uint8_t> m=src; int flips=1+(int)(rng()%4);
        for(int k=0;k<flips;k++) m[rng()%m.size()]^=(uint8_t)(1u<<(rng()%8));
        Image img; if(decodeImage(m.data(),m.size(),img)){ decoded++; CHECK(img.pixels.size()==(size_t)img.width*img.height*4); } else rejected++; } }
    std::printf("  fuzz: %d decoded, %d rejected, 0 crashes\n",decoded,rejected); }
}

static void testMips(){
  CHECK(mipCountFor(1,1)==1&&mipCountFor(512,512)==10&&mipCountFor(512,4)==10&&mipCountFor(13,7)==4);
  Image chk; chk.width=chk.height=4; chk.pixels.resize(64);
  for(int i=0;i<16;i++){ uint8_t v=((i%4)+(i/4))%2?255:0; chk.pixels[i*4]=chk.pixels[i*4+1]=chk.pixels[i*4+2]=v; chk.pixels[i*4+3]=255; }
  auto lin=buildMipChain(chk,MipFilter::Linear), srgb=buildMipChain(chk,MipFilter::SRGB);
  CHECK(lin.size()==2&&lin[0].width==2&&lin[1].width==1);
  CHECK(lin[0].pixels[0]==128);                               // plain average
  CHECK(srgb[0].pixels[0]==188);                              // 50% linear light = sRGB 188 (gamma-correct downsampling)
  Image nm; nm.width=2; nm.height=1; nm.pixels={255,128,128,255, 0,128,128,255};   // +X and -X normals average to ~0 -> fallback +Z
  auto nmc=buildMipChain(nm,MipFilter::NormalMap); CHECK(nmc.size()==1&&nmc[0].pixels[2]==255);
  Image tilt; tilt.width=2; tilt.height=1; tilt.pixels={218,128,218,255, 218,128,218,255};
  auto tc=buildMipChain(tilt,MipFilter::NormalMap); float x=tc[0].pixels[0]/127.5f-1,z=tc[0].pixels[2]/127.5f-1; CHECK(near(std::sqrt(x*x+z*z),1.f,.02f));
  Image odd; odd.width=5; odd.height=3; odd.pixels.assign(60,200); auto oc=buildMipChain(odd,MipFilter::Linear);
  CHECK(oc.size()==2&&oc[0].width==2&&oc[0].height==1&&oc[1].width==1&&oc[0].pixels[0]==200);
}

static void testTextureManager(){
  MockDevice dev; dev.anisotropy=8;
  { TextureManager tm(dev,64u<<20);
    CHECK(tm.anisotropy()==8&&dev.samplers.size()==1&&dev.samplers.begin()->second.maxAnisotropy==8);
    for(int u=0;u<(int)TextureUsage::Count;u++){ TextureId d=tm.defaultTexture((TextureUsage)u); CHECK(tm.alive(d)&&tm.info(d)->persistent); }
    CHECK(dev.textures[tm.gpu(tm.defaultTexture(TextureUsage::Normal)).id].level0[2]==255);
    std::string p=NX_SOURCE_DIR "/assets/textures/tiles_albedo.jpg";
    TextureId a=tm.load(p,TextureUsage::BaseColor), b=tm.load(p,TextureUsage::BaseColor), c=tm.load(p,TextureUsage::Data);
    CHECK(a.valid()&&a==b&&a!=c); CHECK(tm.stats().cacheHits==1&&tm.stats().cacheMisses==2);
    CHECK(tm.info(a)->refCount==2&&tm.info(a)->mipLevels==10&&tm.info(a)->width==512);
    CHECK(dev.textures[tm.gpu(a).id].desc.format==rhi::PixelFormat::RGBA8Unorm_sRGB&&dev.textures[tm.gpu(c).id].desc.format==rhi::PixelFormat::RGBA8Unorm);
    CHECK(tm.info(a)->gpuBytes==TextureManager::mipChainBytes(512,512,10)&&tm.info(a)->gpuBytes==1398100);
    size_t before=tm.stats().gpuBytes; tm.release(a); tm.release(b); CHECK(tm.alive(a));   // cached at 0 refs
    CHECK(tm.collectGarbage()==1&&!tm.alive(a)&&tm.alive(c)&&tm.stats().gpuBytes==before-1398100);
    CHECK(!tm.gpu(a).valid());
    TextureId again=tm.load(p,TextureUsage::BaseColor); CHECK(again.valid()&&again!=a);  // stale handle never aliases (generation)
    std::string err; CHECK(!tm.load("/nope.png",TextureUsage::BaseColor,&err).valid()&&tm.stats().loadFailures==1&&!err.empty());
    // LRU eviction under budget pressure: only unreferenced textures are evicted, least recently used first
    Image big; big.width=big.height=256; big.pixels.assign(256*256*4,7); size_t sz=TextureManager::mipChainBytes(256,256,9);
    tm.setBudget(tm.stats().gpuBytes+sz*3);
    TextureId t1=tm.create("t1",big,TextureUsage::Data), t2=tm.create("t2",big,TextureUsage::Data), t3=tm.create("t3",big,TextureUsage::Data);
    tm.release(t1); tm.release(t2); tm.touch(t1,10); tm.touch(t2,5);
    TextureId t4=tm.create("t4",big,TextureUsage::Data);
    CHECK(tm.alive(t1)&&!tm.alive(t2)&&tm.alive(t3)&&tm.alive(t4)&&tm.stats().evictions==1);
    TextureId t5=tm.create("t5",big,TextureUsage::Data);       // t1 evicted next; t3,t4 referenced stay (soft budget)
    CHECK(!tm.alive(t1)&&tm.alive(t3)&&tm.alive(t5)&&tm.stats().evictions==2);
    // memory scaling: textures above maxDimension drop their top mips
    tm.setBudget(256u<<20); tm.setMaxDimension(128); TextureId sc=tm.create("scaled",big,TextureUsage::Data);
    CHECK(tm.info(sc)->width==128&&tm.info(sc)->mipLevels==8);
    // device-side and manager-side byte counts agree
    size_t devBytes=0; for(auto& [id,t]:dev.textures) devBytes+=t.bytes; CHECK(devBytes==tm.stats().gpuBytes);
  }
  CHECK(dev.textures.empty()&&dev.samplers.empty());           // manager releases everything it created
}

static void testMaterials(){
  MockDevice dev; TextureManager tm(dev); MaterialLibrary ml(dev,tm,4);
  CHECK(materialParameters().size()==12&&findMaterialParameter("Roughness")&&!findMaterialParameter("Shininess"));
  MaterialHandle def=ml.defaultMaterial(); CHECK(ml.alive(def)&&ml.name(def)=="M_Default");
  MaterialHandle base=ml.createMaterial("M_Metal"); CHECK(base.valid()&&!ml.isInstance(base));
  CHECK(!ml.createMaterial("M_Metal").valid());                // unique names
  CHECK(ml.find("M_Metal")==base&&!ml.find("nope").valid());
  float v=0; CHECK(ml.getScalar(base,"Roughness",v)&&near(v,.5f,1e-6f)&&ml.getScalar(base,"Specular",v)&&near(v,.5f,1e-6f));
  CHECK(ml.setScalar(base,"Metallic",1.f)&&ml.setColor(base,"BaseColor",.9f,.6f,.3f));
  CHECK(!ml.setScalar(base,"BaseColor",1.f)&&!ml.setScalar(base,"Bogus",1.f)&&!ml.setScalar(base,"Roughness",NAN));
  ml.setScalar(base,"Roughness",3.f); ml.getScalar(base,"Roughness",v); CHECK(near(v,1.f,0));   // clamped to range
  MaterialHandle inst=ml.createInstance("MI_Metal_Rough",base), inst2=ml.createInstance("MI_Metal_Rough_Red",inst);
  CHECK(ml.isInstance(inst)&&ml.parent(inst2)==inst&&!ml.createInstance("x",MaterialHandle{}).valid());
  ml.setScalar(inst,"Roughness",.8f); float c[3];
  CHECK(ml.getScalar(inst,"Roughness",v)&&near(v,.8f,1e-6f)&&ml.getScalar(inst2,"Roughness",v)&&near(v,.8f,1e-6f));   // inherited through 2 levels
  CHECK(ml.getVector(inst2,"BaseColor",c,3)&&near(c[0],.9f,1e-6f)&&ml.getScalar(inst2,"Metallic",v)&&near(v,1.f,0));
  ml.setColor(inst2,"BaseColor",1,0,0); ml.setColor(base,"BaseColor",0,1,0); ml.setScalar(base,"Metallic",.25f);   // parent edit propagates
  CHECK(ml.getVector(inst2,"BaseColor",c,3)&&near(c[0],1,0)&&near(c[1],0,0)&&ml.getScalar(inst2,"Metallic",v)&&near(v,.25f,1e-6f));
  CHECK(ml.isOverridden(inst2,"BaseColor")&&!ml.isOverridden(inst2,"Roughness"));
  ml.clearOverride(inst,"Roughness"); CHECK(ml.getScalar(inst2,"Roughness",v)&&near(v,1.f,0));
  ml.setColorSRGB(inst,"EmissiveColor",.5f,.5f,.5f); CHECK(ml.getVector(inst,"EmissiveColor",c,3)&&near(c[0],.21404f,1e-4f));
  // base properties + switches inherit and can be overridden per instance
  CHECK(ml.blendMode(inst2)==BlendMode::Opaque); ml.setBlendMode(base,BlendMode::Masked); CHECK(ml.blendMode(inst2)==BlendMode::Masked);
  ml.setBlendMode(inst2,BlendMode::Translucent); CHECK(ml.blendMode(inst2)==BlendMode::Translucent&&ml.blendMode(inst)==BlendMode::Masked);
  CHECK(ml.gpuData(inst2).flags&kGpuTranslucent); CHECK(ml.gpuData(inst).flags&kGpuMasked);
  // textures: defaults when unset, ref-counted when set, ORM packing aliases R/G/B to one texture
  CHECK(ml.texture(inst2,TextureSlot::Normal)==tm.defaultTexture(TextureUsage::Normal)&&!(ml.gpuData(inst2).flags&kGpuHasNormalMap));
  std::string err; CHECK(ml.loadTexture(base,TextureSlot::Normal,NX_SOURCE_DIR "/assets/textures/tiles_normal.png",&err));
  TextureId nmap=ml.texture(inst2,TextureSlot::Normal); CHECK(nmap!=tm.defaultTexture(TextureUsage::Normal)&&tm.info(nmap)->refCount==1);
  CHECK(ml.gpuData(inst2).flags&kGpuHasNormalMap);
  TextureId orm=tm.createSolid("orm",255,128,0,255,TextureUsage::PackedORM);
  ml.setTexture(inst,TextureSlot::Metallic,orm); tm.release(orm); ml.setSwitches(inst,kSwitchPackedORM);
  CHECK(ml.texture(inst2,TextureSlot::Roughness)==orm&&ml.texture(inst2,TextureSlot::AmbientOcclusion)==orm&&(ml.gpuData(inst2).flags&kGpuPackedORM));
  CHECK(tm.info(orm)->refCount==1);
  CHECK(!ml.destroy(base)&&!ml.destroy(inst)&&!ml.destroy(def));   // still has instances / default is protected
  CHECK(ml.destroy(inst2)&&ml.destroy(inst)&&!ml.alive(inst)&&tm.info(orm)->refCount==0);
  MaterialHandle reused=ml.createInstance("MI_Reuse",base); CHECK(reused.valid()&&!ml.alive(inst2));   // stale handle stays dead
  // GPU table: dirty materials are written once into each of the 3 frame copies, nothing when idle
  dev.inFrame=true;
  ml.prepareFrame(0); ml.prepareFrame(1); ml.prepareFrame(2);
  int before=dev.bufferUpdates; ml.prepareFrame(3); CHECK(dev.bufferUpdates==before&&ml.stats().uploadsLastFrame==0);
  ml.setScalar(reused,"Specular",.25f);
  rhi::BufferHandle b4=ml.prepareFrame(4); rhi::BufferHandle b5=ml.prepareFrame(5); rhi::BufferHandle b6=ml.prepareFrame(6); rhi::BufferHandle b7=ml.prepareFrame(7);
  CHECK(b4!=b5&&b5!=b6&&b4==b7&&ml.stats().uploadsLastFrame==0&&dev.bufferUpdates==before+3);
  for(rhi::BufferHandle bh:{b4,b5,b6}){ MaterialGPU g; std::memcpy(&g,dev.buffers[bh.id].data()+ml.gpuIndex(reused)*sizeof(MaterialGPU),sizeof g); CHECK(near(g.specular,.25f,1e-6f)); }
  // capacity growth: table reallocated, every live material rewritten
  uint32_t cap=ml.stats().capacity; std::vector<MaterialHandle> many;
  for(uint32_t i=0;i<cap+10;i++) many.push_back(ml.createInstance("MI_Many_"+std::to_string(i),base));
  CHECK(ml.stats().capacity>cap); rhi::BufferHandle bg=ml.prepareFrame(8);
  MaterialGPU last; std::memcpy(&last,dev.buffers[bg.id].data()+ml.gpuIndex(many.back())*sizeof(MaterialGPU),sizeof last);
  CHECK(near(last.metallic,.25f,1e-6f)&&near(last.baseColor[1],1.f,0));
  dev.inFrame=false;
}

static void testBRDF(){
  using namespace pbr;
  // GGX D is normalised: integral over the hemisphere of D(h) * (n.h) dw = 1
  for(float rough:{.2f,.5f,.9f}){ float a=alphaFromRoughness(rough); double s=0; const int T=2000,P=64;
    for(int i=0;i<T;i++){ double th=(i+.5)/T*kPi/2; double d=D_GGX((float)std::cos(th),a)*std::cos(th)*std::sin(th)*(kPi/2/T)*(2*kPi); s+=d; }
    (void)P; CHECK(near((float)s,1.f,.01f)); }
  Vec3 f0=computeF0({1,1,1},0,.5f); CHECK(near(f0.x,.04f,1e-6f)); f0=computeF0({.9f,.6f,.3f},1,.5f); CHECK(near(f0.y,.6f,1e-6f));
  CHECK(near(F_Schlick({.04f,.04f,.04f},1.f).x,.04f,1e-6f)&&near(F_Schlick({.04f,.04f,.04f},0.f).x,1.f,1e-6f));
  Vec3 N{0,1,0}, V=normalize(Vec3{.3f,.8f,.1f}), L=normalize(Vec3{-.5f,.6f,.4f});
  Lobes a=evaluate(N,V,L,{.8f,.5f,.2f},.3f,.4f,.5f), b=evaluate(N,L,V,{.8f,.5f,.2f},.3f,.4f,.5f);   // reciprocity: f(l,v)=f(v,l)
  float NoL=dot(N,L),NoV=dot(N,V); CHECK(near(a.specular.x/NoL,b.specular.x/NoV,1e-4f)&&near(a.diffuse.y/NoL,b.diffuse.y/NoV,1e-5f));
  CHECK(evaluate(N,V,normalize(Vec3{0,-1,.2f}),{1,1,1},0,.5f,.5f).specular.x==0);
  // white furnace: directional albedo of a white Lambert = 1, of a perfect-F0 metal <= 1 (single scattering loses energy)
  double prevSpec=2;
  for(float rough:{.25f,.5f,1.f}){ double diff=0,spec=0; const int T=200,P=200; Vec3 v=normalize(Vec3{.5f,.7f,0});   // grid too coarse below ~0.2
    for(int i=0;i<T;i++)for(int j=0;j<P;j++){ double th=(i+.5)/T*kPi/2, ph=(j+.5)/P*2*kPi;
      Vec3 l{(float)(std::sin(th)*std::cos(ph)),(float)std::cos(th),(float)(std::sin(th)*std::sin(ph))}; double dw=std::sin(th)*(kPi/2/T)*(2*kPi/P);
      diff+=evaluate(N,v,l,{1,1,1},0,rough,0).diffuse.x*dw; spec+=evaluate(N,v,l,{1,1,1},1,rough,.5f).specular.x*dw; }
    CHECK(near((float)diff,1.f,.01f)); CHECK(spec<=1.01&&spec>.3&&spec<prevSpec); prevSpec=spec;   // single scattering loses energy as roughness grows
    DFG g=integrateDFG(dot(N,v),rough,1024); float sum=g.A+g.B; Vec3 ec=energyCompensation({1,1,1},sum);
    std::printf("  rough %.2f: furnace diffuse %.4f | metal specular brute-force %.4f, DFG A+B %.4f, with energy compensation %.4f\n",rough,diff,spec,sum,spec*ec.x);
    CHECK(near(sum,(float)spec,.02f));                         // importance-sampled split-sum agrees with brute-force integration
    CHECK(near((float)spec*ec.x,1.f,.03f)); }                  // multi-scatter compensation restores the white furnace
  for(float r=0;r<=1.f;r+=.25f)for(float nv=.05f;nv<=1.f;nv+=.3f){ DFG g=integrateDFG(nv,r,256); CHECK(g.A>=0&&g.B>=0&&g.A+g.B<=1.01f); }
}

static void testTangentsAndNormalMaps(){
  MeshData pl=MeshData::makePlane(2,2);
  for(auto& v:pl.vertices){ CHECK(near(v.tx,1,1e-5f)&&near(v.ty,0,1e-5f)); Vec3 B=cross({v.nx,v.ny,v.nz},{v.tx,v.ty,v.tz})*v.tw; CHECK(near(B.z,1,1e-5f)); }  // B = dP/dv = +Z
  for(MeshData m:{MeshData::makeCube(1),MeshData::makeSphere(1,24,12)}){
    int bad=0; for(auto& v:m.vertices){ Vec3 n{v.nx,v.ny,v.nz},t{v.tx,v.ty,v.tz}; if(!near(length(t),1,1e-3f)||std::fabs(dot(n,t))>1e-3f||std::fabs(v.tw)!=1) bad++; } CHECK(bad==0);
    int wrong=0; for(size_t i=0;i<m.indices.size();i+=3){ const Vertex& a=m.vertices[m.indices[i]]; const Vertex& b=m.vertices[m.indices[i+1]]; const Vertex& c=m.vertices[m.indices[i+2]];
      Vec3 e1{b.px-a.px,b.py-a.py,b.pz-a.pz},e2{c.px-a.px,c.py-a.py,c.pz-a.pz}; float du1=b.u-a.u,dv1=b.v-a.v,du2=c.u-a.u,dv2=c.v-a.v,det=du1*dv2-du2*dv1;
      if(std::fabs(det)<1e-9f||length(cross(e1,e2))<1e-6f) continue;
      Vec3 dPdu=(e1*dv2-e2*dv1)*(1.f/det);
      if(dot(dPdu,{a.tx,a.ty,a.tz})<=0) wrong++; } CHECK(wrong==0); }
  // End-to-end convention check with the shipped normal map on the floor plane (T=+X, B=+Z):
  // just inside a tile's left edge the surface rises toward +X -> normal leans to -X; just inside its top edge
  // (image up = smaller v = -Z on the plane) the surface rises toward +Z -> normal leans to -Z.
  Image nm; std::string err; CHECK(loadImageFile(NX_SOURCE_DIR "/assets/textures/tiles_normal.png",nm,&err));
  if(!nm.empty()){ auto texel=[&](uint32_t x,uint32_t y){ const uint8_t* p=&nm.pixels[((size_t)y*nm.width+x)*4]; return Vec3{p[0]/255.f,p[1]/255.f,p[2]/255.f}; };
    Vec3 left=pbr::perturbNormal({0,1,0},{1,0,0},-1,texel(136,64),1,false), top=pbr::perturbNormal({0,1,0},{1,0,0},-1,texel(64,136),1,false);
    Vec3 flat=pbr::perturbNormal({0,1,0},{1,0,0},-1,texel(64,64),1,false), off=pbr::perturbNormal({0,1,0},{1,0,0},-1,texel(136,64),0,false);
    CHECK(left.x<-.2f&&std::fabs(left.z)<.1f); CHECK(top.z<-.2f&&std::fabs(top.x)<.1f); CHECK(flat.y>.95f); CHECK(near(off.y,1,1e-5f)); }
  // the plane's own tangent frame agrees with the T/w used above
  CHECK(near(pl.vertices[0].tw,-1,0));
}

int main(){
  testImages(); testMips(); testTextureManager(); testMaterials(); testBRDF(); testTangentsAndNormalMaps();
  std::printf(fails?"%d FAILED\n":"MATERIAL TESTS PASSED\n",fails); return fails?1:0;
}
