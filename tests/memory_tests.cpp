// Stage 10.2 tests: pools, memory budget, ETC2 codec + KTX/ASTC containers, texture streaming / compression / compressed loading (mock RHI).
#include "MockDevice.h"
#include "../engine/core/Pool.h"
#include "../engine/core/MemoryBudget.h"
#include "../engine/assets/TextureCodec.h"
#include "../engine/render/Renderer.h"
#include <atomic>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <thread>
using namespace nx;
namespace fs=std::filesystem;
int fails=0;
#ifndef NX_TEST_TMP
#define NX_TEST_TMP "."
#endif
static std::string tmpDir(const char* n){ fs::path p=fs::path(NX_TEST_TMP)/n; std::error_code ec; fs::remove_all(p,ec); fs::create_directories(p,ec); return p.generic_string(); }

struct Counted { static int alive; int v; explicit Counted(int x=0):v(x){ alive++; } ~Counted(){ alive--; } }; int Counted::alive=0;
static void testPools(){
  std::printf("pools\n");
  PoolAllocator p(24,8,16,0); void* a[20]; for(int i=0;i<20;i++){ a[i]=p.allocate(); CHECK(a[i]&&((uintptr_t)a[i]%16)==0); }
  CHECK(p.stats().live==20&&p.stats().chunks==3&&p.stats().capacity==24&&p.stats().blockSize==32);
  for(int i=0;i<20;i++) for(int j=i+1;j<20;j++) CHECK(a[i]!=a[j]);
  CHECK(p.deallocate(a[3])); CHECK(!p.deallocate(a[3]));                                          // double free refused
  int local; CHECK(!p.deallocate(&local)); CHECK(!p.deallocate(nullptr)); CHECK(!p.deallocate((char*)a[4]+1));   // foreign / misaligned pointers refused
  void* again=p.allocate(); CHECK(again==a[3]);                                                    // freed block is reused first (LIFO)
  for(int i=0;i<20;i++) CHECK(p.deallocate(a[i]));
  CHECK(p.liveCount()==0&&p.stats().peakLive==20); size_t freed=p.trim(); CHECK(freed>0&&p.stats().chunks==0&&p.stats().bytesReserved==0);
  void* b=p.allocate(); CHECK(b!=nullptr&&p.stats().chunks==1); p.deallocate(b);
  PoolAllocator capped(16,4,16,6); int got=0; for(int i=0;i<10;i++) if(capped.allocate()) got++; CHECK(got==8&&capped.stats().rejected==2);   // cap rounds up to whole chunks
  { ObjectPool<Counted> op(4); std::vector<Counted*> v; for(int i=0;i<10;i++) v.push_back(op.acquire(i)); CHECK(Counted::alive==10&&op.live()==10&&v[7]->v==7);
    CHECK(op.release(v[2])&&Counted::alive==9); CHECK(!op.release(v[2])&&Counted::alive==9); Counted foreign; CHECK(!op.release(&foreign)&&Counted::alive==10);   // refused: destructor must not run twice
    v[2]=nullptr; }                                                                                // pool destroyed with 9 live objects -> every destructor runs
  CHECK(Counted::alive==0);
  { ConcurrentObjectPool<Counted> cp(64); std::atomic<int> okc{0}; std::vector<std::thread> th;
    for(int t=0;t<4;t++) th.emplace_back([&]{ for(int i=0;i<2000;i++){ Counted* c=cp.acquire(i); if(c&&c->v==i&&cp.release(c)) okc++; } }); for(auto& t:th) t.join();
    CHECK(okc==8000&&cp.live()==0&&Counted::alive==0); CHECK(cp.stats().peakLive<=4*1+0||cp.stats().peakLive<=8); }
}

static void testBudget(){
  std::printf("memory budget\n");
  const uint64_t GB=1ull<<30, MB=1ull<<20;
  MemoryBudgetConfig c3=MemoryBudgetConfig::forDevice(3*GB), c4=MemoryBudgetConfig::forDevice(4*GB), c6=MemoryBudgetConfig::forDevice(6*GB), c8=MemoryBudgetConfig::forDevice(8*GB), c1=MemoryBudgetConfig::forDevice(1*GB), c0=MemoryBudgetConfig::forDevice(0);
  CHECK(c3.totalBytes<c4.totalBytes&&c4.totalBytes<c6.totalBytes&&c6.totalBytes<=c8.totalBytes&&c8.totalBytes<=3072*MB&&c1.totalBytes>=256*MB&&c0.totalBytes>=256*MB);
  CHECK(c3.maxTextureDim==1024&&c4.maxTextureDim==2048&&c6.maxTextureDim==4096);
  MemoryBudgetConfig lim=MemoryBudgetConfig::forDevice(6*GB,500*MB,100*MB); CHECK(lim.totalBytes<=100*MB+400*MB+1&&lim.totalBytes>=128*MB);   // the OS says only 500 MB more may be allocated
  MemoryBudget b; MemoryBudgetConfig c; c.totalBytes=100*MB; b.configure(c);
  CHECK(std::llabs((long long)b.limit(MemCategory::Textures)-(long long)(45*MB))<1024&&b.totalLimit()==100*MB);
  CHECK(b.tryReserve(MemCategory::Textures,40*MB)&&b.used(MemCategory::Textures)==40*MB); CHECK(!b.tryReserve(MemCategory::Textures,10*MB)&&b.refused()==1&&b.used(MemCategory::Textures)==40*MB);
  CHECK(std::llabs((long long)b.headroom(MemCategory::Textures)-(long long)(5*MB))<2048); CHECK(b.level()==MemoryPressure::Normal);
  b.reserve(MemCategory::Meshes,45*MB); CHECK(b.level()==MemoryPressure::Warning&&b.pressure()>.84f); b.reserve(MemCategory::Other,12*MB); CHECK(b.level()==MemoryPressure::Critical);
  b.release(MemCategory::Other,12*MB); b.release(MemCategory::Other,5*MB); CHECK(b.underflows()==1&&b.used(MemCategory::Other)==0);       // never negative, over-release counted
  b.set(MemCategory::Textures,10*MB); CHECK(b.used(MemCategory::Textures)==10*MB&&b.peakTotal()>=97*MB); CHECK(b.toJson().find("\"textures\"")!=std::string::npos);
  { MemoryBudget cb; MemoryBudgetConfig cc; cc.totalBytes=1000*MB; cb.configure(cc); std::vector<std::thread> th; for(int t=0;t<4;t++) th.emplace_back([&]{ for(int i=0;i<5000;i++){ if(cb.tryReserve(MemCategory::Audio,1024)) cb.release(MemCategory::Audio,1024); } }); for(auto& t:th) t.join();
    CHECK(cb.used(MemCategory::Audio)==0&&cb.underflows()==0); }
  MemoryBudgetConfig bad; bad.totalBytes=0; bad.warningAt=5.f; bad.criticalAt=-1.f; bad.fraction[0]=-3.f; MemoryBudget bb(bad); CHECK(bb.totalLimit()>=1u<<20&&bb.limit(MemCategory::Textures)==0&&bb.level()==MemoryPressure::Normal);   // hostile config clamped
}

static Image gradient(uint32_t w,uint32_t h,int seed=0,bool noise=false){ Image im; im.width=w; im.height=h; im.pixels.resize((size_t)w*h*4); uint32_t r=12345u+seed;
  for(uint32_t y=0;y<h;y++) for(uint32_t x=0;x<w;x++){ uint8_t* p=&im.pixels[((size_t)y*w+x)*4]; r=r*1664525u+1013904223u; const int n=noise?(int)((r>>24)%40)-20:0;
    p[0]=(uint8_t)std::max(0,std::min(255,(int)(255.f*x/w)+n)); p[1]=(uint8_t)std::max(0,std::min(255,(int)(255.f*y/h)+n)); p[2]=(uint8_t)std::max(0,std::min(255,(int)(128+100*std::sin(x*.15f)*std::cos(y*.11f))+n)); p[3]=255; } return im; }
static void testCodec(){
  std::printf("ETC2 codec + containers\n");
  // hand-built blocks (individual / differential mode) decode to the values computed by hand from the spec tables
  { uint8_t blk[8]; uint64_t v=(8ull<<60)|(8ull<<56)|(8ull<<52)|(8ull<<48)|(8ull<<44)|(8ull<<40); for(int i=0;i<8;i++) blk[i]=(uint8_t)(v>>(56-8*i));       // base 0x88, table 0 (+2/+8), selector 0 -> +2
    std::vector<uint8_t> px; CHECK(decodeETC2(blk,8,4,4,false,px)==0); bool ok=true; for(int i=0;i<16;i++) ok&=px[i*4]==138&&px[i*4+1]==138&&px[i*4+2]==138&&px[i*4+3]==255; CHECK(ok);
    v|=0xFFFFFFFFull; for(int i=0;i<8;i++) blk[i]=(uint8_t)(v>>(56-8*i)); CHECK(decodeETC2(blk,8,4,4,false,px)==0); ok=true; for(int i=0;i<16;i++) ok&=px[i*4]==136-8; CHECK(ok);  // selector 3 -> -8 (large negative)
    uint64_t d=(16ull<<59)|(16ull<<51)|(16ull<<43)|(1ull<<33)|(0ull<<37)|0xFFFFull; for(int i=0;i<8;i++) blk[i]=(uint8_t)(d>>(56-8*i)); CHECK(decodeETC2(blk,8,4,4,false,px)==0); ok=true; for(int i=0;i<16;i++) ok&=px[i*4]==132+8; CHECK(ok);   // 5-bit 16 -> (16<<3)|(16>>2) = 132, selector 1 -> +8
    uint64_t t=(31ull<<59)|(3ull<<56)|(1ull<<33); for(int i=0;i<8;i++) blk[i]=(uint8_t)(t>>(56-8*i)); CHECK(decodeETC2(blk,8,4,4,false,px)==1);   // R=31,dR=+3 overflows: T/H/planar block is reported, not mis-decoded
  }
  const uint32_t W=64,H=48;
  for(int mode=0;mode<3;mode++){
    Image im=gradient(W,H,mode,mode==2); std::vector<uint8_t> enc,dec; EtcEncodeOptions o; o.fast=mode==1; encodeETC2(im.pixels.data(),W,H,o,enc); CHECK(enc.size()==(size_t)(W/4)*(H/4)*8);
    CHECK(decodeETC2(enc.data(),enc.size(),W,H,false,dec)==0&&dec.size()==im.pixels.size()); const double ps=psnrRGBA(im.pixels.data(),dec.data(),(size_t)W*H);
    std::printf("  %s: PSNR %.1f dB, %zu -> %zu bytes (%.1fx)\n",mode==0?"smooth":mode==1?"smooth (fast)":"noisy",ps,im.pixels.size(),enc.size(),(double)im.pixels.size()/enc.size()); CHECK(mode==2?ps>26:ps>33); }
  { Image im; im.width=im.height=16; im.pixels.assign(16*16*4,255); for(size_t i=0;i<im.pixels.size();i+=4){ im.pixels[i]=200; im.pixels[i+1]=100; im.pixels[i+2]=50; } std::vector<uint8_t> e,d; encodeETC2(im.pixels.data(),16,16,{},e); decodeETC2(e.data(),e.size(),16,16,false,d);
    CHECK(psnrRGBA(im.pixels.data(),d.data(),256)>40); }                                                           // solid colour: near lossless
  for(auto sz:{std::pair<uint32_t,uint32_t>{1,1},{5,7},{3,9},{17,2}}){ Image im=gradient(sz.first,sz.second); std::vector<uint8_t> e,d; encodeETC2(im.pixels.data(),sz.first,sz.second,{},e); CHECK(e.size()==(size_t)((sz.first+3)/4)*((sz.second+3)/4)*8);
    CHECK(decodeETC2(e.data(),e.size(),sz.first,sz.second,false,d)==0&&d.size()==(size_t)sz.first*sz.second*4); }                         // non-multiple-of-4 sizes
  { Image im=gradient(32,32); for(size_t i=0;i<32*32;i++) im.pixels[i*4+3]=(uint8_t)((i%32)*8); std::vector<uint8_t> e,d; EtcEncodeOptions o; o.alpha=true; encodeETC2(im.pixels.data(),32,32,o,e); CHECK(e.size()==8*8*16);
    CHECK(decodeETC2(e.data(),e.size(),32,32,true,d)==0); double se=0; for(size_t i=0;i<32*32;i++){ double dd=(double)im.pixels[i*4+3]-d[i*4+3]; se+=dd*dd; } const double mse=se/(32*32); CHECK(mse<30.0); std::printf("  EAC alpha MSE %.2f\n",mse); }
  { std::vector<uint8_t> junk(8*16*16); uint32_t r=7; for(auto& b:junk){ r=r*1664525u+1013904223u; b=(uint8_t)(r>>24); } std::vector<uint8_t> d; decodeETC2(junk.data(),junk.size(),64,64,false,d); CHECK(d.size()==64*64*4);   // random data never crashes
    CHECK(decodeETC2(junk.data(),4,64,64,false,d)==16*16); }                                                         // truncated input: every block reported
  // KTX1 round trip + hostile input
  { Image im=gradient(32,32); CompressedImage ci; ci.format=rhi::PixelFormat::ETC2_RGB8; ci.width=32; ci.height=32; std::vector<Image> ch=buildMipChain(im,MipFilter::Linear); std::vector<const Image*> lv{&im}; for(auto& c:ch) lv.push_back(&c);
    for(auto* l:lv){ std::vector<uint8_t> e; encodeETC2(l->pixels.data(),l->width,l->height,{},e); ci.levels.push_back(e); } std::vector<uint8_t> file; CHECK(writeKTX1(ci,file));
    CompressedImage back; std::string err; CHECK(parseKTX1(file.data(),file.size(),back,&err)&&back.format==ci.format&&back.width==32&&back.levels.size()==ci.levels.size()&&back.levels[0]==ci.levels[0]&&back.levels.back()==ci.levels.back());
    for(size_t cut:{(size_t)0,(size_t)10,(size_t)63,file.size()/2,file.size()-1}){ CompressedImage x; CHECK(!parseKTX1(file.data(),cut,x,&err)); }   // truncated at several points
    std::vector<uint8_t> bad=file; bad[0]=0; CompressedImage x; CHECK(!parseKTX1(bad.data(),bad.size(),x)); bad=file; bad[28]=1; bad[29]=2; CHECK(!parseKTX1(bad.data(),bad.size(),x,&err)&&err.find("format")!=std::string::npos);   // unknown GL format
    bad=file; bad[36]=0; bad[37]=0; bad[38]=0; bad[39]=0; CHECK(!parseKTX1(bad.data(),bad.size(),x)); }                           // zero width
  { std::vector<uint8_t> a(16+8*8*16,0); a[0]=0x13; a[1]=0xAB; a[2]=0xA1; a[3]=0x5C; a[4]=a[5]=6; a[6]=1; a[7]=48; a[10]=48; a[13]=1; CompressedImage x; CHECK(parseASTC(a.data(),a.size(),x)&&x.format==rhi::PixelFormat::ASTC_6x6&&x.levels[0].size()==64*16);
    CHECK(parseASTC(a.data(),a.size(),x,nullptr,true)&&x.format==rhi::PixelFormat::ASTC_6x6_sRGB); a[4]=a[5]=5; CHECK(!parseASTC(a.data(),a.size(),x)); a[4]=a[5]=6; CHECK(!parseASTC(a.data(),a.size()-1,x)); }
  CHECK(rhi::levelBytes(rhi::PixelFormat::ETC2_RGB8,5,5)==2*2*8&&rhi::levelBytes(rhi::PixelFormat::ASTC_8x8,9,9)==4*16&&rhi::levelBytes(rhi::PixelFormat::RGBA8Unorm,3,3)==36&&rhi::isCompressed(rhi::PixelFormat::ASTC_4x4)&&!rhi::isCompressed(rhi::PixelFormat::Drawable));
}

// ---- minimal PNG writer (stored deflate) for the sibling-fallback test
static uint32_t crc32(const uint8_t* d,size_t n,uint32_t c=0){ static uint32_t t[256]; static bool init=false; if(!init){ for(uint32_t i=0;i<256;i++){ uint32_t x=i; for(int k=0;k<8;k++) x=x&1?0xEDB88320u^(x>>1):x>>1; t[i]=x; } init=true; } c=~c; for(size_t i=0;i<n;i++) c=t[(c^d[i])&255]^(c>>8); return ~c; }
static void writePng(const std::string& path,const Image& im){
  std::vector<uint8_t> raw; for(uint32_t y=0;y<im.height;y++){ raw.push_back(0); raw.insert(raw.end(),im.pixels.begin()+(size_t)y*im.width*4,im.pixels.begin()+(size_t)(y+1)*im.width*4); }
  std::vector<uint8_t> z{0x78,0x01}; size_t off=0; while(off<raw.size()){ size_t n=std::min<size_t>(65535,raw.size()-off); z.push_back(off+n>=raw.size()?1:0); z.push_back(n&255); z.push_back(n>>8); z.push_back(~n&255); z.push_back((~n>>8)&255); z.insert(z.end(),raw.begin()+off,raw.begin()+off+n); off+=n; }
  uint32_t a=1,b=0; for(uint8_t c:raw){ a=(a+c)%65521; b=(b+a)%65521; } uint32_t ad=(b<<16)|a; for(int i=3;i>=0;i--) z.push_back((ad>>(8*i))&255);
  std::vector<uint8_t> out{0x89,'P','N','G',13,10,26,10}; auto chunk=[&](const char* type,const std::vector<uint8_t>& data){ uint32_t n=(uint32_t)data.size(); for(int i=3;i>=0;i--) out.push_back((n>>(8*i))&255); std::vector<uint8_t> td(type,type+4); td.insert(td.end(),data.begin(),data.end()); out.insert(out.end(),td.begin(),td.end()); uint32_t c=crc32(td.data(),td.size()); for(int i=3;i>=0;i--) out.push_back((c>>(8*i))&255); };
  std::vector<uint8_t> ihdr; for(uint32_t v:{im.width,im.height}) for(int i=3;i>=0;i--) ihdr.push_back((v>>(8*i))&255); ihdr.push_back(8); ihdr.push_back(6); ihdr.push_back(0); ihdr.push_back(0); ihdr.push_back(0);
  chunk("IHDR",ihdr); chunk("IDAT",z); chunk("IEND",{}); std::ofstream f(path,std::ios::binary); f.write((const char*)out.data(),(std::streamsize)out.size()); }

static void testTextures(){
  std::printf("texture manager: streaming / compression / compressed files\n");
  { // ---- streaming ----
    MockDevice dev; TextureManager tm(dev,256u<<20); StreamingSettings ss; ss.enabled=true; ss.initialDim=64; ss.minDim=32; ss.maxUploadsPerFrame=2; ss.maxBytesPerFrame=64u<<20; ss.downgradeDelayFrames=10; tm.setStreaming(ss);
    std::vector<TextureId> t; for(int i=0;i<6;i++) t.push_back(tm.create("tex"+std::to_string(i),gradient(512,512,i),TextureUsage::BaseColor));
    const size_t full=tm.stats().uncompressedEquivalentBytes; for(auto id:t) CHECK(tm.info(id)->residentDim==64&&tm.info(id)->streamable&&tm.info(id)->sourceWidth==512);
    CHECK(tm.stats().gpuBytes<full/10&&dev.liveBytes==tm.stats().gpuBytes);                                  // starts with the low mips only
    std::printf("  initial: %zu bytes resident of %zu\n",tm.stats().gpuBytes,full);
    uint64_t f=100; for(int i=0;i<5;i++) tm.requestResolution(t[i],512,f); tm.updateStreaming(f); CHECK(tm.streamingStats().upgrades==2);
    for(int k=1;k<=3;k++){ f++; for(int i=0;i<5;i++) tm.requestResolution(t[i],400,f); tm.updateStreaming(f); }    // 400 px wants a 512 texture (next power of two)
    int at512=0; for(int i=0;i<5;i++) at512+=tm.info(t[i])->residentDim==512; CHECK(at512==5&&tm.info(t[5])->residentDim==64&&tm.info(t[0])->mipLevels==10&&tm.streamingStats().totalUpgrades==5);
    CHECK(dev.liveBytes==tm.stats().gpuBytes&&tm.gpu(t[0]).valid());                                          // old GPU textures were destroyed, ids stay valid
    // not requested any more: lowered after the delay, back to the minimum
    for(int k=0;k<14;k++){ f++; tm.requestResolution(t[0],512,f); tm.updateStreaming(f); }
    CHECK(tm.info(t[0])->residentDim==512&&tm.info(t[1])->residentDim<=64); std::printf("  after idle: t0=%u t1=%u\n",tm.info(t[0])->residentDim,tm.info(t[1])->residentDim);
    // budget: upgrades that do not fit are deferred, never overshoot for unreferenced textures' sake
    tm.setBudget(tm.stats().gpuBytes+300u*1024); for(int k=0;k<4;k++){ f++; for(int i=0;i<6;i++) tm.requestResolution(t[i],512,f); tm.updateStreaming(f); }
    CHECK(tm.stats().gpuBytes<=tm.stats().budgetBytes+1400u*1024); CHECK(tm.streamingStats().deferred>0||tm.stats().gpuBytes<=tm.stats().budgetBytes);
    // critical memory pressure lowers everything that is not requested right now
    f+=5; tm.requestResolution(t[2],512,f); tm.updateStreaming(f,true); CHECK(tm.info(t[3])->residentDim<=64); tm.trimCpuCache(); CHECK(tm.streamingStats().cpuCacheBytes==0);
    CHECK(tm.streamingStats().cpuCacheEvictions>0);
    for(auto id:t) tm.release(id); tm.collectGarbage(); CHECK(tm.stats().textureCount==(uint32_t)TextureUsage::Count&&dev.liveBytes==tm.stats().gpuBytes);   // only the persistent defaults remain: no leak
  }
  { // ---- runtime ETC2 compression ----
    MockDevice dev; TextureManager tm(dev,256u<<20); TextureCompression tc; tc.enabled=true; tc.fast=true; tm.setCompression(tc);
    TextureId c=tm.create("opaque",gradient(256,256),TextureUsage::BaseColor); const TextureInfo* ci=tm.info(c); CHECK(ci->compressed&&ci->format==rhi::PixelFormat::ETC2_RGB8_sRGB&&ci->gpuBytes*6<(size_t)256*256*4*4/3);
    std::printf("  256x256 + mips: %zu bytes compressed vs %zu RGBA8 (%.1fx)\n",ci->gpuBytes,(size_t)256*256*4*4/3,(double)(256*256*4*4/3)/ci->gpuBytes);
    CHECK(!tm.info(tm.create("normal",gradient(256,256),TextureUsage::Normal))->compressed);                                        // normals stay RGBA8
    Image a=gradient(256,256); a.pixels[3]=10; CHECK(!tm.info(tm.create("alpha",a,TextureUsage::BaseColor))->compressed);           // alpha stays RGBA8 unless compressAlpha
    CHECK(!tm.info(tm.create("tiny",gradient(16,16),TextureUsage::BaseColor))->compressed);                                         // below minDimension
    CHECK(tm.stats().compressedTextures==1&&tm.stats().uncompressedEquivalentBytes>tm.stats().gpuBytes); tc.compressAlpha=true; tm.setCompression(tc); Image a2=gradient(128,128); a2.pixels[3]=0; CHECK(tm.info(tm.create("alpha2",a2,TextureUsage::BaseColor))->format==rhi::PixelFormat::ETC2_RGBA8_sRGB);
    MockDevice nodev; nodev.compressedSupported=false; TextureManager t2(nodev,256u<<20); t2.setCompression(tc); CHECK(!t2.info(t2.create("x",gradient(256,256),TextureUsage::BaseColor))->compressed);   // device without ETC2: falls back to RGBA8
  }
  { // ---- compressed files ----
    const std::string dir=tmpDir("memory_tex"); Image im=gradient(64,64); CompressedImage ci; ci.format=rhi::PixelFormat::ETC2_RGB8; ci.width=ci.height=64; std::vector<Image> ch=buildMipChain(im,MipFilter::Linear); std::vector<const Image*> lv{&im}; for(auto& c:ch) lv.push_back(&c);
    for(auto* l:lv){ std::vector<uint8_t> e; encodeETC2(l->pixels.data(),l->width,l->height,{},e); ci.levels.push_back(e); } std::vector<uint8_t> file; writeKTX1(ci,file); { std::ofstream f(dir+"/a.ktx",std::ios::binary); f.write((const char*)file.data(),(std::streamsize)file.size()); }
    { MockDevice dev; TextureManager tm(dev); std::string err; TextureId id=tm.loadCompressedFile(dir+"/a.ktx",TextureUsage::BaseColor,&err); CHECK(id.valid()&&tm.info(id)->compressed&&tm.info(id)->format==rhi::PixelFormat::ETC2_RGB8_sRGB&&tm.info(id)->mipLevels==7);   // usage picks the sRGB variant
      CHECK(tm.loadCompressedFile(dir+"/a.ktx",TextureUsage::BaseColor).valid()&&tm.stats().cacheHits==1);
      CHECK(!tm.loadCompressedFile(dir+"/missing.ktx",TextureUsage::Data,&err).valid()&&!err.empty()); { std::ofstream f(dir+"/bad.ktx",std::ios::binary); f<<"not a ktx file at all, definitely"; } CHECK(!tm.loadCompressedFile(dir+"/bad.ktx",TextureUsage::Data,&err).valid()); }
    { MockDevice dev; dev.compressedSupported=false; TextureManager tm(dev); TextureId id=tm.loadCompressedFile(dir+"/a.ktx",TextureUsage::BaseColor); CHECK(id.valid()&&!tm.info(id)->compressed&&tm.info(id)->width==64&&tm.stats().compressFallbacks==1); }   // CPU-decoded fallback
    // ASTC: supported device uploads it as is; unsupported device needs the sibling image
    std::vector<uint8_t> astc(16+16*16*16,0); astc[0]=0x13; astc[1]=0xAB; astc[2]=0xA1; astc[3]=0x5C; astc[4]=astc[5]=4; astc[6]=1; astc[7]=64; astc[10]=64; astc[13]=1; { std::ofstream f(dir+"/b.astc",std::ios::binary); f.write((const char*)astc.data(),(std::streamsize)astc.size()); }
    { MockDevice dev; TextureManager tm(dev); TextureId id=tm.loadCompressedFile(dir+"/b.astc",TextureUsage::Data); CHECK(id.valid()&&tm.info(id)->format==rhi::PixelFormat::ASTC_4x4&&tm.info(id)->gpuBytes==16*16*16); }
    { MockDevice dev; dev.compressedSupported=false; TextureManager tm(dev); std::string err; CHECK(!tm.loadCompressedFile(dir+"/b.astc",TextureUsage::Data,&err).valid()&&err.find("fallback")!=std::string::npos);
      writePng(dir+"/b.png",gradient(64,64)); TextureId id=tm.loadCompressedFile(dir+"/b.astc",TextureUsage::Data,&err); CHECK(id.valid()&&!tm.info(id)->compressed&&tm.info(id)->width==64); }
    // compressed streaming: only a level subset is uploaded, no re-encode
    { MockDevice dev; TextureManager tm(dev); StreamingSettings ss; ss.enabled=true; ss.initialDim=16; ss.minDim=8; ss.maxUploadsPerFrame=4; ss.downgradeDelayFrames=5; tm.setStreaming(ss); TextureId id=tm.loadCompressedFile(dir+"/a.ktx",TextureUsage::Data); CHECK(tm.info(id)->residentDim==16&&tm.info(id)->compressed);
      tm.requestResolution(id,64,1); tm.updateStreaming(1); CHECK(tm.info(id)->residentDim==64&&tm.info(id)->compressed&&tm.info(id)->mipLevels==7); }
  }
}
static void testRendererMemory(){
  std::printf("renderer memory\n");
  MockDevice dev; Renderer r(dev); r.resize(320,240); Scene sc; Camera cam;
  r.configureMemory(4ull<<30,0); CHECK(r.memory().totalLimit()>=1u<<30&&r.textures().stats().budgetBytes==r.memory().limit(MemCategory::Textures));
  const size_t m0=r.memory().used(MemCategory::Meshes); GpuMesh m=r.uploadMesh(MeshData::makeSphere(.5f,16,8)); CHECK(r.memory().used(MemCategory::Meshes)==m0+m.bytes&&m.bytes>0); r.releaseMesh(m); CHECK(r.memory().used(MemCategory::Meshes)==m0);
  RenderStats st=r.render(sc,cam); CHECK(st.textureBytes==r.textures().stats().gpuBytes&&st.memoryPressure>=0.f&&st.memoryPressure<1.f);
  // tiny budget: pressure goes Critical, the renderer trims textures
  MemoryBudgetConfig c; c.totalBytes=4u<<20; r.memory().configure(c); TextureId t=r.textures().create("big",gradient(512,512),TextureUsage::BaseColor); r.textures().release(t); st=r.render(sc,cam);
  CHECK(r.memory().level()!=MemoryPressure::Normal||r.textures().stats().textureCount<=(uint32_t)TextureUsage::Count+1); r.trimMemory(MemoryPressure::Critical); CHECK(!r.textures().find("big",TextureUsage::BaseColor).valid());   // unreferenced textures dropped
  r.trimMemory(MemoryPressure::Normal);
}
int main(){ testPools(); testBudget(); testCodec(); testTextures(); testRendererMemory(); std::printf(fails?"FAILED %d\n":"memory tests OK\n",fails); return fails?1:0; }
