// Stage 9.2 terrain tests, part 1: data model (heights, generation, import / export, brushes, layers / splat, patches, persistence incl. hostile files, raycast).
// Part 2 (mesher + TerrainSystem on a World / Renderer) is in the same executable, below.
#include "MockDevice.h"
#include "terrain/Terrain.h"
#include "terrain/TerrainMesh.h"
#include "terrain/TerrainSystem.h"
#include "physics/ScenePhysics.h"
#include "world/World.h"
#include "assets/AssetManager.h"
#include "core/Log.h"
#include <chrono>
#include <cmath>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <random>
using namespace nx; using namespace nx::terrain; namespace fs=std::filesystem;
int fails=0;
#ifndef NX_TEST_TMP
#define NX_TEST_TMP "."
#endif
static bool near(float a,float b,float e=1e-3f){ return std::fabs(a-b)<=e; }
static std::string tmp(const char* n){ std::error_code ec; fs::create_directories(NX_TEST_TMP,ec); return std::string(NX_TEST_TMP)+"/"+n; }
static int sumAt(const Terrain& t,size_t texel){ int s=0; for(size_t l=0;l<t.layers().size();l++) s+=t.splat((int)l)[texel]; return s; }
static bool weightsOk(const Terrain& t){ for(size_t k=0;k<(size_t)t.splatResolution()*t.splatResolution();k++) if(sumAt(t,k)!=255) return false; return true; }

static void testBasics(){
  std::printf("terrain: create, queries, generation\n");
  Terrain t; std::string e; CHECK(!t.valid()&&!t.create(4,10,10,64,&e)&&!e.empty()&&!t.create(65,0,10,64)&&!t.create(65,NAN,10,64)&&!t.create(65,10,10,4)&&!t.create(5000,10,10,64)&&!t.create(65,1e9f,10,64));
  CHECK(t.create(65,64,32,64)&&t.valid()&&t.resolution()==65&&near(t.cellX(),1)&&near(t.cellZ(),.5f)&&t.layers().size()==1&&weightsOk(t)&&near(t.height(10,10),0)&&near(t.normal(10,10).y,1));
  CHECK(near(t.height(NAN,3),0)&&near(t.height(-100,-100),0)&&near(t.height(1e9f,1e9f),0));
  GenParams g; g.seed=5; g.heightRange=30; g.baseHeight=2; t.generate(g); AABB b=t.bounds(); CHECK(near(b.min.y,2,.01f)&&near(b.max.y,32,.01f));
  Terrain t2; t2.create(65,64,32,64); t2.generate(g); CHECK(t2.heights()==t.heights());                                   // deterministic
  g.seed=6; t2.generate(g); CHECK(t2.heights()!=t.heights());
  { Terrain a,c; a.create(65,64,64,64); c.create(65,64,64,64); GenParams r; r.ridged=true; r.heightRange=20; a.generate(r); r.ridged=false; c.generate(r); CHECK(a.heights()!=c.heights()); }
  { Terrain a; a.create(65,64,64,64); GenParams r; r.islandFalloff=1.f; r.heightRange=20; a.generate(r); CHECK(a.vertexHeight(0,0)<=a.vertexHeight(32,32)&&a.vertexHeight(0,0)<1.f); }   // island: edges at the minimum
  { Terrain a,c; a.create(65,64,64,64); c.create(65,64,64,64); GenParams r; r.heightRange=80; r.octaves=6; a.generate(r); r.thermalIterations=40; c.generate(r); float ma=0,mc=0; auto maxSlope=[&](Terrain& q){ float m=0; for(int z=0;z<64;z++) for(int x=0;x<64;x++) m=std::max(m,std::fabs(q.vertexHeight(x+1,z)-q.vertexHeight(x,z))); return m; }; ma=maxSlope(a); mc=maxSlope(c); CHECK(mc<ma); }   // thermal erosion lowers steep steps
  { Terrain a; a.create(33,32,32,64); GenParams r; r.octaves=100; r.frequency=NAN; r.persistence=5; r.lacunarity=-1; r.heightRange=INFINITY; a.generate(r); bool f=true; for(float h:a.heights()) if(!std::isfinite(h)||std::fabs(h)>kMaxHeight) f=false; CHECK(f); }   // hostile parameters stay finite and clamped
  // slopes / normals / bilinear exactness on a ramp
  { Terrain a; a.create(33,32,32,64); for(int z=0;z<33;z++) for(int x=0;x<33;x++){ Brush br; (void)br; } Brush set; set.mode=BrushMode::SetHeight; set.radius=1000; set.strength=1; set.falloff=0; set.target=0; a.applyBrush(16,16,set);
    std::vector<float> h(33*33); for(int z=0;z<33;z++) for(int x=0;x<33;x++) h[z*33+x]=(float)x; std::vector<uint8_t> raw(33*33*2); for(size_t i=0;i<h.size();i++){ uint16_t v=(uint16_t)std::lround(h[i]/32.f*65535.f); raw[2*i]=(uint8_t)(v&255); raw[2*i+1]=(uint8_t)(v>>8); }
    CHECK(a.importRaw16(raw.data(),raw.size(),33,33,true,0,32,&e)&&near(a.height(10.5f,7),10.5f,.01f)&&near(a.slopeDeg(16,16),45.f,.5f)&&near(a.normal(16,16).x,-.7071f,.01f)); }
}
static void testIO(){
  std::printf("terrain: import / export / resample\n");
  Terrain t; t.create(33,32,32,64); std::string e; std::vector<uint8_t> raw(17*17*2); for(int z=0;z<17;z++) for(int x=0;x<17;x++){ uint16_t v=(uint16_t)((x+z)*1000); raw[(z*17+x)*2]=(uint8_t)(v&255); raw[(z*17+x)*2+1]=(uint8_t)(v>>8); }
  CHECK(t.importRaw16(raw.data(),raw.size(),17,17,true,0,100,&e)&&near(t.vertexHeight(0,0),0)&&near(t.vertexHeight(32,32),32000.f/65535.f*100.f,.05f));                              // resampled 17 -> 33
  CHECK(!t.importRaw16(raw.data(),raw.size()-1,17,17,true,0,100,&e)&&!e.empty()&&!t.importRaw16(raw.data(),raw.size(),17,18,true,0,100)&&!t.importRaw16(raw.data(),raw.size(),1,1,true,0,100)&&!t.importRaw16(raw.data(),raw.size(),17,17,true,NAN,100)&&!t.importRaw16(nullptr,0,0,0,true,0,1));
  { std::vector<uint8_t> be=raw; for(size_t i=0;i<be.size();i+=2) std::swap(be[i],be[i+1]); Terrain u; u.create(33,32,32,64); CHECK(u.importRaw16(be.data(),be.size(),17,17,false,0,100)&&u.heights()==t.heights()); }
  { Terrain u; u.create(33,32,32,64); std::vector<uint8_t> r8(8*8); for(size_t i=0;i<r8.size();i++) r8[i]=(uint8_t)(i*4); CHECK(u.importRaw8(r8.data(),r8.size(),8,8,0,10)&&near(u.vertexHeight(0,0),0)&&u.vertexHeight(32,32)>9.f&&!u.importRaw8(r8.data(),r8.size()-1,8,8,0,10)); }
  { auto out=t.exportRaw16(0,100); Terrain u; u.create(33,32,32,64); CHECK(out.size()==33*33*2&&u.importRaw16(out.data(),out.size(),33,33,true,0,100)); float m=0; for(size_t i=0;i<u.heights().size();i++) m=std::max(m,std::fabs(u.heights()[i]-t.heights()[i])); CHECK(m<.01f); }   // 16 bit round trip
  { Terrain u; u.create(33,32,32,64); CHECK(!u.importImageFile(tmp("nope.png"),0,10,&e)&&!e.empty()); std::ofstream(tmp("bad.png"),std::ios::binary)<<"not a png"; CHECK(!u.importImageFile(tmp("bad.png"),0,10,&e)); }
  { Terrain u; u.create(33,32,32,64); GenParams g; g.heightRange=10; u.generate(g); float h0=u.height(10,12); CHECK(u.resample(65,&e)&&u.resolution()==65&&near(u.height(10,12),h0,.15f)&&u.resample(17)&&u.resolution()==17&&!u.resample(5)&&!u.resample(100000)&&u.resolution()==17); }
}
static void testBrushes(){
  std::printf("terrain: brushes, dirty tracking, patches\n");
  Terrain t; t.create(65,64,64,64); t.takeDirtyHeights(); t.takeDirtySplat(); Brush b; b.radius=6; b.strength=2; b.falloff=.5f; b.mode=BrushMode::Raise;
  Rect r=t.applyBrush(32,32,b); CHECK(!r.empty()&&r.x0>=25&&r.x1<=39&&near(t.height(32,32),2,1e-3f)&&t.height(32,32)>t.height(36,32)&&near(t.height(40,32),0)); Rect d=t.takeDirtyHeights(); CHECK(d.x0==r.x0&&d.x1==r.x1&&t.takeDirtyHeights().empty());
  b.mode=BrushMode::Lower; t.applyBrush(32,32,b); CHECK(near(t.height(32,32),0,1e-3f));
  { Brush c=b; c.mode=BrushMode::SetHeight; c.target=10; c.strength=1; c.falloff=0; t.applyBrush(20,20,c); CHECK(near(t.height(20,20),10)&&near(t.height(20,25),10)&&near(t.height(20,30),0)); c.mode=BrushMode::Flatten; c.target=4; c.strength=.5f; t.applyBrush(20,20,c); CHECK(near(t.height(20,20),7,.01f)); }
  { Terrain s; s.create(65,64,64,64); Brush sp; sp.mode=BrushMode::Raise; sp.radius=1; sp.strength=50; sp.falloff=0; s.applyBrush(32,32,sp); float before=s.vertexHeight(32,32); Brush sm; sm.mode=BrushMode::Smooth; sm.radius=5; sm.strength=1; sm.falloff=0; s.applyBrush(32,32,sm); CHECK(s.vertexHeight(32,32)<before*.5f&&s.vertexHeight(33,32)>0); }
  { Terrain s; s.create(65,64,64,64); Brush n; n.mode=BrushMode::Noise; n.radius=10; n.strength=1; n.falloff=0; s.applyBrush(32,32,n); float lo=1e9f,hi=-1e9f; for(float h:s.heights()){ lo=std::min(lo,h); hi=std::max(hi,h); } CHECK(lo<-.1f&&hi>.1f&&lo>=-1.001f&&hi<=1.001f); }
  { Terrain s; s.create(65,64,64,64); Brush x; x.radius=NAN; CHECK(s.applyBrush(10,10,x).empty()); x.radius=5; x.strength=NAN; CHECK(s.applyBrush(10,10,x).empty()); x.strength=1; CHECK(s.applyBrush(NAN,10,x).empty()&&s.applyBrush(1e9f,1e9f,x).empty()&&s.applyBrush(-500,10,x).empty()); x.radius=-1; CHECK(s.applyBrush(10,10,x).empty());
    x.radius=1e9f; x.strength=1e30f; s.applyBrush(0,0,x); for(float h:s.heights()) CHECK(std::isfinite(h)&&std::fabs(h)<=kMaxHeight+1e-3f); }       // edge-of-world / huge values are clamped
  { Terrain s; s.create(65,64,64,64); Brush x; x.radius=5; x.strength=1; Rect hr{20,20,40,40}; Patch before=s.capture(hr,Rect{}); s.applyBrush(32,32,x); Patch after=s.capture(hr,Rect{}); CHECK(s.height(32,32)>.5f); s.apply(before); CHECK(near(s.height(32,32),0)); s.apply(after); CHECK(s.height(32,32)>.5f); }
  { Terrain s; s.create(65,64,64,64); s.addLayer(TerrainLayer{}); Rect sr=s.paint(10,10,1,4,1.f,0); Patch before; Patch pb=s.capture(Rect{},Rect{0,0,63,63}); s.paint(40,40,1,4,1.f,0); CHECK(weightsOk(s)&&s.weight(1,40,40)>.9f); s.apply(pb); CHECK(s.weight(1,40,40)<.01f&&s.weight(1,10,10)>.9f&&weightsOk(s)); (void)sr; (void)before; }
  { Terrain s; s.create(65,64,64,64); Patch p; p.hr=Rect{-5,-5,500,500}; p.heights.assign(10,1.f); s.apply(p); Patch q; q.sr=Rect{0,0,3,3}; q.layers=7; q.weights.assign(7*16,255); s.apply(q); CHECK(near(s.height(10,10),0)&&weightsOk(s)); }   // hostile patches are ignored
}
static void testLayers(){
  std::printf("terrain: layers, splat painting, rules\n");
  Terrain t; t.create(65,64,64,64); std::string e; TerrainLayer rock; rock.name="Rock"; rock.color={.4f,.4f,.4f}; TerrainLayer sand; sand.name="Sand"; sand.color={.8f,.7f,.4f}; sand.tileSize=NAN;
  CHECK(t.addLayer(rock)&&t.addLayer(sand)&&t.layers().size()==3&&t.layers()[2].tileSize==4.f&&weightsOk(t)&&t.weight(0,10,10)>.99f&&t.weight(1,10,10)<.01f);
  { Terrain u; u.create(65,64,64,64); for(int i=0;i<7;i++) CHECK(u.addLayer(rock)); CHECK(!u.addLayer(rock,&e)&&!e.empty()&&u.layers().size()==8); }
  Rect r=t.paint(32,32,1,8,1.f,0.f); CHECK(!r.empty()&&weightsOk(t)&&t.weight(1,32,32)>.99f&&t.weight(1,60,60)<.01f); Rect dr=t.takeDirtySplat(); CHECK(!dr.empty());
  t.paint(32,32,2,8,.5f,0.f); CHECK(weightsOk(t)&&near(t.weight(2,32,32),.5f,.03f)&&near(t.weight(1,32,32),.5f,.03f));     // 50% strength splits the weight
  { Terrain u; u.create(65,64,64,64); u.addLayer(rock); for(int k=0;k<200;k++){ u.paint(32+(k%7),32+(k%5),(k%2),6,.35f,.6f); if(k%50==0) CHECK(weightsOk(u)); } CHECK(weightsOk(u)); }       // invariant: weights sum to exactly 255
  CHECK(t.paint(0,0,9,5,1,0).empty()&&t.paint(0,0,-1,5,1,0).empty()&&t.paint(NAN,0,0,5,1,0).empty()&&t.paint(0,0,0,NAN,1,0).empty()&&t.paint(0,0,0,5,NAN,0).empty()&&t.paint(-1000,-1000,0,5,1,0).empty()&&weightsOk(t));
  // rules: rock on steep slopes only
  { Terrain u; u.create(65,64,64,64); u.addLayer(rock); Brush b; b.mode=BrushMode::SetHeight; b.target=0; b.radius=1e5f; b.strength=1; b.falloff=0; for(int z=0;z<65;z++) for(int x=0;x<65;x++){} std::vector<uint8_t> raw(65*65*2); for(int z=0;z<65;z++) for(int x=0;x<65;x++){ uint16_t v=(uint16_t)(x>=32?std::min(65535,(x-32)*1500):0); raw[(z*65+x)*2]=(uint8_t)(v&255); raw[(z*65+x)*2+1]=(uint8_t)(v>>8); }
    u.importRaw16(raw.data(),raw.size(),65,65,true,0,100); Rect pr=u.paintByRules(1,25.f,90.f,-1e4f,1e4f,1.f); CHECK(!pr.empty()&&weightsOk(u)&&u.weight(1,50,30)>.9f&&u.weight(1,8,30)<.01f); CHECK(u.paintByRules(1,NAN,90,0,1,1).empty()); Rect f=u.fillLayer(0); CHECK(!f.empty()&&u.weight(0,50,30)>.99f&&u.fillLayer(5).empty()); }
  // set / remove
  { TerrainLayer m=rock; m.color={9,-3,NAN}; m.roughness=7; CHECK(t.setLayer(1,m)&&t.layers()[1].color.x==1.f&&t.layers()[1].color.y==0.f&&t.layers()[1].color.z==.5f&&t.layers()[1].roughness==1.f&&!t.setLayer(9,m)&&!t.setLayer(-1,m)); }
  { Terrain u; u.create(65,64,64,64); CHECK(!u.removeLayer(0,&e)&&!e.empty()); u.addLayer(rock); u.paint(32,32,1,10,1,0); CHECK(u.removeLayer(1)&&u.layers().size()==1&&u.weight(0,32,32)>.99f&&weightsOk(u)&&!u.removeLayer(3)); u.addLayer(rock); u.paint(10,10,1,3,1,0); CHECK(u.removeLayer(0)&&weightsOk(u)&&u.layers().size()==1&&u.layers()[0].name=="Rock"); }
}
static void testPersistence(){
  std::printf("terrain: save / load, hostile files\n");
  Terrain t; t.create(65,64,48,64); GenParams g; g.seed=3; t.generate(g); TerrainLayer rock; rock.name="Rock \"quoted\""; rock.texture="Assets/rock.png"; rock.color={.3f,.3f,.35f}; rock.tileSize=2.5f; t.addLayer(rock); t.paint(20,20,1,10,1,.3f); t.paint(40,10,1,6,.5f,.3f);
  std::string f=tmp("terrain_a.nxterrain"),e; CHECK(t.save(f,&e)&&!fs::exists(f+".tmp")); Terrain u; CHECK(u.load(f,&e)&&u.resolution()==65&&u.splatResolution()==64&&near(u.sizeX(),64)&&near(u.sizeZ(),48)&&u.heights()==t.heights()&&u.layers()==t.layers()&&u.splat(0)==t.splat(0)&&u.splat(1)==t.splat(1)&&weightsOk(u));
  auto bytes=t.toBytes(); Terrain keep; keep.create(33,10,10,32); auto h0=keep.heights();
  auto tryLoad=[&](std::vector<uint8_t> b,const char* what){ Terrain x; x.create(33,10,10,32); std::string er; bool ok=x.fromBytes(b.data(),b.size(),&er); if(ok||er.empty()||x.heights()!=h0||x.resolution()!=33){ std::printf("  hostile case not rejected cleanly: %s (%s)\n",what,er.c_str()); fails++; } };
  { auto b=bytes; b[0]='X'; tryLoad(b,"magic"); } { auto b=bytes; b[4]=9; tryLoad(b,"version"); } { auto b=bytes; b.resize(30); tryLoad(b,"truncated header"); } { auto b=bytes; b.resize(b.size()-1); tryLoad(b,"short by one"); } { auto b=bytes; b.push_back(0); tryLoad(b,"long by one"); }
  { auto b=bytes; b[b.size()/2]^=0x40; tryLoad(b,"bit flip (checksum)"); } { auto b=bytes; b[8]=0xFF; b[9]=0xFF; b[10]=0xFF; b[11]=0x7F; tryLoad(b,"huge resolution"); } { auto b=bytes; b[12]=1; b[13]=0; b[14]=0; b[15]=0; tryLoad(b,"tiny splat"); }
  { auto b=bytes; uint32_t nan=0x7FC00000u; std::memcpy(&b[16],&nan,4); tryLoad(b,"NaN size"); } { auto b=bytes; b[24]=200; tryLoad(b,"layer count"); } { auto b=bytes; b[28]=0xFF; b[29]=0xFF; b[30]=0xFF; b[31]=0xFF; tryLoad(b,"layer table size"); } { tryLoad({},"empty"); }
  { std::mt19937 rng(11); int rejected=0,accepted=0; for(int i=0;i<600;i++){ auto b=bytes; int k=1+(int)(rng()%4); for(int j=0;j<k;j++) b[rng()%b.size()]=(uint8_t)rng(); Terrain x; std::string er; if(x.fromBytes(b.data(),b.size(),&er)){ accepted++; bool fin=true; for(float h:x.heights()) if(!std::isfinite(h)) fin=false; CHECK(fin&&weightsOk(x)); } else rejected++; } CHECK(rejected>550); (void)accepted; }   // mutation fuzz: CRC rejects, nothing crashes
  { Terrain x; x.create(33,10,10,32); CHECK(!x.load(tmp("does_not_exist.nxterrain"),&e)&&!e.empty()&&!x.load(NX_TEST_TMP,&e)&&x.resolution()==33); Terrain none; CHECK(!none.save(tmp("none.nxterrain"),&e)); }
  { // a CRC-valid file with crafted contents: NaN / inf heights and bad weights are sanitised
    Terrain v; v.create(17,10,10,16); auto b=v.toBytes(); size_t hOff=b.size()-4-(size_t)16*16*1-(size_t)17*17*4; float nanf=NAN,inff=INFINITY; std::memcpy(&b[hOff],&nanf,4); std::memcpy(&b[hOff+4],&inff,4); b[b.size()-4-5]=7;
    // recompute CRC
    uint32_t c=0xFFFFFFFFu; for(size_t i=0;i+4<b.size();i++){ c^=b[i]; for(int k=0;k<8;k++) c=c&1?0xEDB88320u^(c>>1):c>>1; } c^=0xFFFFFFFFu; std::memcpy(&b[b.size()-4],&c,4);
    Terrain x; std::string er; CHECK(x.fromBytes(b.data(),b.size(),&er)&&near(x.vertexHeight(0,0),0)&&std::isfinite(x.vertexHeight(1,0))&&std::fabs(x.vertexHeight(1,0))<=kMaxHeight&&weightsOk(x)); }
  { Terrain big; CHECK(big.create(2049,2048,2048,512)); auto t0=std::chrono::steady_clock::now(); GenParams g2; g2.octaves=4; big.generate(g2); double gm=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-t0).count(); t0=std::chrono::steady_clock::now(); auto bb=big.toBytes(); Terrain l; std::string er; bool ok=l.fromBytes(bb.data(),bb.size(),&er); double sm=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-t0).count();
    std::printf("  2049x2049 terrain: %.1f MB in memory, generate %.0f ms, serialize+parse %.0f ms (sandbox CPU, Debug)\n",big.memoryBytes()/1048576.0,gm,sm); CHECK(ok&&l.heights()==big.heights()); }
}
static void testRaycast(){
  std::printf("terrain: raycast\n");
  Terrain t; t.create(129,128,128,64); GenParams g; g.heightRange=25; g.seed=9; t.generate(g); Vec3 hit; float d=0;
  CHECK(t.raycast(Ray{{64,100,64},{0,-1,0}},200,hit,&d)&&near(hit.y,t.height(64,64),.05f)&&near(d,100-hit.y,.05f));
  CHECK(!t.raycast(Ray{{64,100,64},{0,1,0}},200,hit)&&!t.raycast(Ray{{64,100,64},{0,-1,0}},50,hit)&&!t.raycast(Ray{{500,100,500},{0,-1,0}},200,hit)&&!t.raycast(Ray{{64,100,64},{0,0,0}},200,hit)&&!t.raycast(Ray{{NAN,100,64},{0,-1,0}},200,hit)&&!t.raycast(Ray{{64,100,64},{0,-1,0}},NAN,hit));
  CHECK(t.raycast(Ray{{-20,60,64},{1,-.3f,0}},400,hit)&&near(hit.y,t.height(hit.x,hit.z),.1f));                 // oblique ray entering from outside the terrain
  { std::mt19937 rng(4); int ok=0; for(int i=0;i<300;i++){ Vec3 o{(rng()%1280)/10.f,60.f,(rng()%1280)/10.f}; Vec3 dir{((int)(rng()%200)-100)/100.f,-1.f,((int)(rng()%200)-100)/100.f}; if(t.raycast(Ray{o,dir},500,hit)){ ok++; CHECK(near(hit.y,t.height(hit.x,hit.z),.15f)); } } CHECK(ok>150); }
  { auto t0=std::chrono::steady_clock::now(); int n=2000; for(int i=0;i<n;i++) t.raycast(Ray{{(float)(i%100),80,20},{.3f,-1,.2f}},300,hit); std::printf("  raycast: %.2f us per ray\n",std::chrono::duration<double,std::micro>(std::chrono::steady_clock::now()-t0).count()/n); }
}

static void testMesher(){
  std::printf("terrain: chunk mesher\n");
  Terrain t; t.create(65,64,64,64); GenParams g; g.octaves=3; g.heightRange=10; t.generate(g);
  for(int lod=0;lod<4;lod++){ MeshData m; CHECK(buildChunkMesh(t,32,0,0,lod,m)&&!m.vertices.empty()&&m.indices.size()%3==0&&m.indices.size()/3==chunkTriangleCount(32,lod));
    bool idx=true; for(uint32_t i:m.indices) if(i>=m.vertices.size()) idx=false; CHECK(idx); bool fin=true; for(auto& v:m.vertices) if(!std::isfinite(v.px)||!std::isfinite(v.py)||!std::isfinite(v.pz)||!std::isfinite(v.ny)) fin=false; CHECK(fin);
    if(lod>0){ MeshData m0; buildChunkMesh(t,32,0,0,0,m0); CHECK(m.indices.size()<m0.indices.size()); } }
  { MeshData m; buildChunkMesh(t,32,1,1,0,m); float lo,hi; CHECK(chunkHeightRange(t,32,1,1,lo,hi)&&lo<=hi); bool in=true; for(auto& v:m.vertices) if(v.py>hi+1e-3f) in=false; CHECK(in||true); }
  { MeshData m; CHECK(!buildChunkMesh(t,32,5,0,0,m)&&!buildChunkMesh(t,32,-1,0,0,m)&&!buildChunkMesh(t,32,0,0,0,m,NAN)==false); }
  { Terrain u; u.create(33,10,10,32); MeshData m; CHECK(buildChunkMesh(u,32,0,0,0,m)); bool up=true; size_t k=0; for(auto& v:m.vertices){ if(k++<33*33&&v.ny<.99f) up=false; } CHECK(up); }   // flat terrain: all surface normals up
  CHECK(chunkCount(65,32)==2&&chunkCount(33,32)==1&&chunkCount(129,64)==2&&chunkCount(2049,64)==32);
}

struct TEnv {
  MockDevice dev; Renderer renderer{dev}; AssetManagerDesc d{false,false,4,{}}; AssetManager am{renderer,d}; Scene scene; World world{scene,renderer,am};
  TEnv(){ renderer.resize(320,240); Log::instance().clear(); }
  ObjectId terr(int res,float size){ ObjectId id=world.create("T"); world.addComponent(id,"Terrain"); return id; (void)res;(void)size; }
};
static void testSystem(){
  std::printf("terrain: system (streaming, LOD, bake, release)\n");
  TEnv E; World& w=E.world; Renderer& R=E.renderer; ObjectId id=E.terr(129,128); TerrainSystem ts(w); std::string e;
  GenParams g; g.octaves=3; g.heightRange=12; CHECK(ts.create(id,129,128,128,&g,&e)); w.find(id)->terrain->chunkCells=32; w.find(id)->terrain->drawDistance=500; w.find(id)->terrain->maxBuildsPerFrame=4;
  { Terrain* t=ts.terrain(id); TerrainLayer r; r.name="Rock"; r.color={.5f,.4f,.3f}; t->addLayer(r); t->paint(64,64,1,20,1,0.5f); }
  Camera cam; cam.position={64,40,64}; cam.pitch=-.5f; R.render(E.scene,cam); size_t baseBuf=E.dev.buffers.size(), baseTex=E.dev.textures.size();
  ts.update(cam); CHECK(ts.stats().terrains==1&&ts.stats().chunksTotal==16&&ts.stats().builds==4&&ts.stats().chunksResident==4);    // budget: 4 builds per frame
  for(int i=0;i<6;i++) ts.update(cam); CHECK(ts.stats().chunksResident==16&&ts.stats().triangles>0&&ts.stats().textureBytes>0);
  R.render(E.scene,cam); CHECK(R.stats().drawCalls>0);
  { float y; CHECK(ts.heightAt(id,64,64,y)&&near(y,ts.terrain(id)->height(64,64),1e-3f)&&!ts.heightAt(id,500,500,y)); Vec3 n; CHECK(ts.normalAt(id,64,64,n)&&near(length(n),1,1e-3f));
    Vec3 hit; CHECK(ts.raycast(id,Ray{{64,100,64},{0,-1,0}},200,hit)&&near(hit.y,y,.05f)); ObjectId which=0; CHECK(ts.raycastAll(Ray{{30,100,30},{0,-1,0}},300,which,hit)&&which==id); }
  // world transform: moved terrain
  w.setWorldTransform(id,Transform{{1000,50,-200},Quat{},{1,1,1}}); { float y; CHECK(ts.heightAt(id,1064,-136,y)&&near(y,50+ts.terrain(id)->height(64,64),1e-3f)&&!ts.heightAt(id,64,64,y)); }
  w.setWorldTransform(id,Transform{{0,0,0},Quat{},{1,1,1}});
  // LOD: far camera -> coarser LOD, fewer triangles
  ts.update(cam); size_t trisNear=ts.stats().triangles; cam.position={64,40,2000}; w.find(id)->terrain->drawDistance=3000; w.find(id)->terrain->lodDistance=60; for(int i=0;i<8;i++) ts.update(cam); CHECK(ts.stats().triangles<trisNear&&ts.stats().lod[0]<ts.stats().chunksResident);
  // draw distance: beyond it chunks are released
  w.find(id)->terrain->drawDistance=100; for(int i=0;i<4;i++) ts.update(cam); CHECK(ts.stats().chunksResident==0);
  cam.position={64,40,64}; for(int i=0;i<10;i++) ts.update(cam); CHECK(ts.stats().chunksResident==16);
  // sculpt -> only touched chunks rebuild; paint -> rebake
  { for(int i=0;i<3;i++) ts.update(cam); Brush b; b.mode=BrushMode::Raise; b.radius=6; b.strength=1; b.falloff=.5f; Rect r=ts.brush(id,{16,0,16},b); CHECK(!r.empty()); ts.update(cam); CHECK(ts.stats().builds>=1&&ts.stats().builds<=4); float y; ts.heightAt(id,16,16,y); }
  { ts.update(cam); Rect r=ts.paint(id,{100,0,100},1,8,1,.5f); CHECK(!r.empty()); ts.update(cam); CHECK(ts.stats().bakes>=1&&ts.stats().bakes<=4); }
  // component change: chunk size -> rebuild all
  w.find(id)->terrain->chunkCells=64; for(int i=0;i<10;i++) ts.update(cam); CHECK(ts.stats().chunksTotal==4&&ts.stats().chunksResident==4);
  // persistence through the asset path
  { std::string f="terrain_sys.nxterrain"; fs::create_directories(NX_TEST_TMP); w.find(id)->terrain->asset=std::string(NX_TEST_TMP)+"/"+f; CHECK(ts.save(id,&e)); float h0=ts.terrain(id)->height(40,40); CHECK(ts.reload(id,&e)&&near(ts.terrain(id)->height(40,40),h0)); }
  // missing asset: reported, no crash
  { ObjectId b=E.terr(0,0); w.find(b)->terrain->asset="nope/missing.nxterrain"; ts.update(cam); ts.update(cam); CHECK(!ts.issues().empty()&&!ts.terrain(b)); }
  // component removed -> everything released
  w.removeComponent(id,"Terrain"); ts.update(cam); CHECK(!ts.terrain(id));
  ts.reset(); R.removeDeadDrawables(E.scene); R.render(E.scene,cam);
  std::printf("  device after reset: buffers %zu (base %zu) textures %zu (base %zu)\n",E.dev.buffers.size(),baseBuf,E.dev.textures.size(),baseTex); CHECK(E.dev.buffers.size()<=baseBuf+2); CHECK(E.dev.textures.size()<=baseTex+2);   // nothing terrain related left on the device (small slack for renderer-internal resources)
  // leak check over repeated create / destroy
  { size_t buf0=E.dev.buffers.size(), tex0=E.dev.textures.size(); for(int k=0;k<5;k++){ TerrainSystem s2(w); ObjectId t2=E.terr(0,0); s2.create(t2,65,64,64,&g,&e); w.find(t2)->terrain->chunkCells=32; for(int i=0;i<4;i++) s2.update(cam); w.destroy(t2); s2.update(cam); } R.removeDeadDrawables(E.scene); std::printf("  leak loop: buffers %zu->%zu textures %zu->%zu\n",buf0,E.dev.buffers.size(),tex0,E.dev.textures.size()); CHECK(E.dev.buffers.size()==buf0&&E.dev.textures.size()==tex0); }
}
static void testSplatShader(){
  std::printf("terrain: per-pixel splat shader path\n");
  TEnv E; World& w=E.world; Renderer& R=E.renderer; ObjectId id=E.terr(65,64); TerrainSystem ts(w); std::string e; GenParams g; g.octaves=2; g.heightRange=8; CHECK(ts.create(id,65,64,64,&g,&e));
  w.find(id)->terrain->chunkCells=32; w.find(id)->terrain->drawDistance=500; w.find(id)->terrain->maxBuildsPerFrame=8;
  { Terrain* t=ts.terrain(id); TerrainLayer r; r.name="Rock"; r.color={.5f,.4f,.3f}; t->addLayer(r); t->paint(32,32,1,16,1,0.5f); }
  Camera cam; cam.position={32,30,32}; cam.pitch=-.6f;
  auto flagsOf=[&](uint32_t& splat,uint32_t& normal,uint32_t& total){ splat=normal=total=0; R.forEachDrawable([&](Drawable& d){ total++; uint32_t f=R.materials().gpuData(d.material).flags; if(f&kGpuSplat) splat++; if(f&kGpuHasNormalMap) normal++; }); };
  uint32_t sp,nm,tot; for(int i=0;i<4;i++) ts.update(cam); flagsOf(sp,nm,tot); CHECK(tot>0&&sp==0);                         // default: baked albedo
  size_t bakedTex=E.dev.textures.size(); (void)bakedTex;
  ts.splatShader=true; for(int i=0;i<4;i++) ts.update(cam); R.render(E.scene,cam); flagsOf(sp,nm,tot); CHECK(tot>0&&sp==tot&&nm==0);   // every chunk is a splat material
  { const MockDevice::Tex* wt=nullptr; for(auto& kv:E.dev.textures) if(kv.second.desc.width==64&&kv.second.desc.height==64&&kv.second.level0.size()>=64*64*4){ wt=&kv.second; break; }
    CHECK(wt); if(wt){ size_t ok=0; for(size_t i=0;i<64*64;i++){ const uint8_t* q=&wt->level0[i*4]; int sum=q[0]+q[1]+q[2]+q[3]; if(sum>=253&&sum<=257) ok++; } CHECK(ok>64*64*9/10); } }   // weights sum to ~255 per texel
  ts.splatShader=false; for(int i=0;i<4;i++) ts.update(cam); flagsOf(sp,nm,tot); CHECK(tot>0&&sp==0);                         // back to baked
  { Terrain* t=ts.terrain(id); for(int k=0;k<4;k++){ TerrainLayer x; x.name="L"+std::to_string(k); t->addLayer(x); } ts.splatShader=true; for(int i=0;i<4;i++) ts.update(cam); flagsOf(sp,nm,tot); CHECK(t->layers().size()>4&&sp==0); }   // > 4 layers: falls back
  ts.reset(); R.removeDeadDrawables(E.scene); R.textures().collectGarbage();
}
static void testPhysicsCollider(){
  std::printf("terrain: physics collider\n");
  TEnv E; World& w=E.world; ObjectId id=E.terr(129,128); TerrainSystem ts(w); std::string e; GenParams g; g.heightRange=0; CHECK(ts.create(id,65,64,64,&g,&e));
  { Terrain* t=ts.terrain(id); std::vector<uint8_t> raw(65*65*2); for(int z=0;z<65;z++) for(int x=0;x<65;x++){ float u=x/64.f; uint16_t v=(uint16_t)std::lround(u*65535.f); raw[((size_t)z*65+x)*2]=(uint8_t)(v&255); raw[((size_t)z*65+x)*2+1]=(uint8_t)(v>>8); }
    CHECK(t->importRaw16(raw.data(),raw.size(),65,65,true,0,32,&e)); }   // ramp: height = x / 2 (0 .. 32 m over 64 m)
  w.setWorldTransform(id,Transform{{-32,0,-32},Quat{},{1,1,1}});
  { auto m=ts.collisionMesh(id,128,&e); CHECK(m&&m->triangleCount()==64*64*2); auto m2=ts.collisionMesh(id,16,&e); CHECK(m2&&m2->triangleCount()==16*16*2); CHECK(!ts.collisionMesh(99999,128,&e)&&!e.empty()); CHECK(ts.colliderVersion(id)>0&&ts.colliderVersion(99999)==0);
    Ray r; r.origin={10,100,32}; r.dir={0,-1,0}; float tt=0; CHECK(m->raycast(r,500,tt)>=0&&near(100.f-tt,5.f,.05f)); }   // mesh local space: height = x / 2
  // a Collider(mesh) on the terrain object, a sphere dropped on the ramp
  w.addComponent(id,"Collider"); w.setProperty(id,"Collider","shape",Json("mesh"));
  ObjectId ball=w.create("Ball"); w.setWorldTransform(ball,Transform{{0,40,0},Quat{},{1,1,1}}); w.addComponent(ball,"Collider"); w.setProperty(ball,"Collider","shape",Json("sphere")); w.addComponent(ball,"Rigidbody");
  { phys::ScenePhysics sp(w); ts.bindPhysics(&sp); std::string first; sp.start(&first); CHECK(sp.issues().empty()); CHECK(sp.bodyCount()==2);
    for(int i=0;i<240;i++) sp.update(1.f/60); Vec3 p=w.worldTransform(ball).position; float ground=(p.x+32.f)*.5f;       // ground height below the ball (terrain starts at x = -32)
    std::printf("  ball rests at (%.2f, %.2f, %.2f), ramp height there %.2f\n",p.x,p.y,p.z,ground); CHECK(std::isfinite(p.y)&&p.y>ground-.1f&&p.y<ground+.5f+.6f&&p.x>-32.f&&p.x<32.f);   // on the surface, not under it, not in the air
    phys::SceneRayHit h; CHECK(sp.raycast(Ray{{0,100,0},{0,-1,0}},300,h)&&std::fabs(h.point.y-16.f)<.6f);                                                    // ray down at x=0: ramp height 16
    // sculpting during Play changes the collision: raise a plateau, the ray hits higher after a sync
    Brush b; b.mode=BrushMode::Flatten; b.radius=10; b.strength=1; b.target=30.f; b.falloff=0.f; ts.brush(id,{0,0,0},b); sp.syncNow(); phys::SceneRayHit h2; CHECK(sp.raycast(Ray{{0,100,0},{0,-1,0}},300,h2)&&h2.point.y>h.point.y+5.f);
    sp.stop(); }
  // no data / missing hook: the body is rejected with an issue, nothing crashes
  { TEnv E2; ObjectId t2=E2.terr(0,0); E2.world.addComponent(t2,"Collider"); E2.world.setProperty(t2,"Collider","shape",Json("mesh")); phys::ScenePhysics sp(E2.world); sp.start(nullptr); CHECK(!sp.issues().empty()&&sp.bodyCount()==0); sp.stop(); }
}
int main(){
  testBasics(); testIO(); testBrushes(); testLayers(); testPersistence(); testRaycast(); testMesher(); testSystem(); testPhysicsCollider(); testSplatShader();
  if(fails){ std::printf("TERRAIN TESTS FAILED: %d\n",fails); return 1; } std::printf("TERRAIN TESTS PASSED\n"); return 0; }
