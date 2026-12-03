#include "TextureCodec.h"
#include <algorithm>
#include <cmath>
#include <cstring>
namespace nx {
namespace {
const int kMod[8][2]={{2,8},{5,17},{9,29},{13,42},{18,60},{24,80},{33,106},{47,183}};       // ETC1 intensity modifiers (small, large)
inline int clamp255(int v){ return v<0?0:(v>255?255:v); }
inline int ex4(int v){ return (v<<4)|v; }
inline int ex5(int v){ return (v<<3)|(v>>2); }
struct Px { int r,g,b; };

// Best table + selectors for 8 pixels given a base colour; returns the squared error.
uint64_t fitSub(const Px* p,int n,Px base,int& tableOut,uint8_t* selOut){
  uint64_t best=~0ull;
  for(int t=0;t<8;t++){
    const int mods[4]={kMod[t][0],kMod[t][1],-kMod[t][0],-kMod[t][1]}; uint64_t err=0; uint8_t sel[8];
    for(int i=0;i<n;i++){ uint64_t pe=~0ull; int ps=0;
      for(int s=0;s<4;s++){ const int dr=clamp255(base.r+mods[s])-p[i].r, dg=clamp255(base.g+mods[s])-p[i].g, db=clamp255(base.b+mods[s])-p[i].b; const uint64_t e=(uint64_t)(dr*dr+dg*dg+db*db); if(e<pe){ pe=e; ps=s; } }
      err+=pe; sel[i]=(uint8_t)ps; }
    if(err<best){ best=err; tableOut=t; std::memcpy(selOut,sel,(size_t)n); } }
  return best;
}
inline int q4(int v){ int q=(int)std::lround(v/17.0); return std::max(0,std::min(15,q)); }
inline int q5(int v){ int q=(int)std::lround(v*31.0/255.0); return std::max(0,std::min(31,q)); }

struct Cand { uint64_t err=~0ull; uint64_t bits=0; };

// Encodes one 4x4 block (px[x][y] column-major index x*4+y) with the best ETC1-compatible mode.
uint64_t encodeRgbBlock(const Px px[16],bool fast){
  uint64_t bestErr=~0ull, bestBits=0;
  auto sub=[&](int flip,int s,Px* out){ int n=0; for(int y=0;y<4;y++) for(int x=0;x<4;x++){ const int in= flip? (y>=2?1:0) : (x>=2?1:0); if(in==s) out[n++]=px[x*4+y]; } };
  auto avg=[&](const Px* p,int n){ int r=0,g=0,b=0; for(int i=0;i<n;i++){ r+=p[i].r; g+=p[i].g; b+=p[i].b; } return Px{(r+n/2)/n,(g+n/2)/n,(b+n/2)/n}; };
  auto var=[&](const Px* p,int n){ Px a=avg(p,n); double v=0; for(int i=0;i<n;i++){ v+=(p[i].r-a.r)*(p[i].r-a.r)+(p[i].g-a.g)*(p[i].g-a.g)+(p[i].b-a.b)*(p[i].b-a.b); } return v; };
  int flips[2]={0,1}; int nf=2;
  if(fast){ Px a[8],b[8],c[8],d[8]; sub(0,0,a); sub(0,1,b); sub(1,0,c); sub(1,1,d); flips[0]=(var(a,8)+var(b,8)<=var(c,8)+var(d,8))?0:1; nf=1; }
  for(int fi=0;fi<nf;fi++){ const int flip=flips[fi]; Px sp[2][8]; sub(flip,0,sp[0]); sub(flip,1,sp[1]); const Px a0=avg(sp[0],8), a1=avg(sp[1],8);
    for(int diff=0;diff<2;diff++){
      int c1[3],c2[3]; Px base[2];
      if(!diff){ c1[0]=q4(a0.r); c1[1]=q4(a0.g); c1[2]=q4(a0.b); c2[0]=q4(a1.r); c2[1]=q4(a1.g); c2[2]=q4(a1.b); base[0]={ex4(c1[0]),ex4(c1[1]),ex4(c1[2])}; base[1]={ex4(c2[0]),ex4(c2[1]),ex4(c2[2])}; }
      else { c1[0]=q5(a0.r); c1[1]=q5(a0.g); c1[2]=q5(a0.b); const int t[3]={q5(a1.r),q5(a1.g),q5(a1.b)};
        for(int k=0;k<3;k++){ int d=std::max(-4,std::min(3,t[k]-c1[k])); c2[k]=c1[k]+d; if(c2[k]<0) c2[k]=0; if(c2[k]>31) c2[k]=31; if(c2[k]-c1[k]<-4||c2[k]-c1[k]>3){ c2[k]=c1[k]; } }   // keeps R+dR, G+dG, B+dB inside 0..31 (no T/H/planar escape)
        base[0]={ex5(c1[0]),ex5(c1[1]),ex5(c1[2])}; base[1]={ex5(c2[0]),ex5(c2[1]),ex5(c2[2])}; }
      int tb[2]; uint8_t sel[2][8]; const uint64_t err=fitSub(sp[0],8,base[0],tb[0],sel[0])+fitSub(sp[1],8,base[1],tb[1],sel[1]);
      if(err>=bestErr) continue;
      uint64_t v=0;
      if(!diff){ v|=(uint64_t)c1[0]<<60|(uint64_t)c2[0]<<56|(uint64_t)c1[1]<<52|(uint64_t)c2[1]<<48|(uint64_t)c1[2]<<44|(uint64_t)c2[2]<<40; }
      else { for(int k=0;k<3;k++){ const int d=(c2[k]-c1[k])&7; v|=((uint64_t)c1[k]<<(59-8*k))|((uint64_t)d<<(56-8*k)); } v|=1ull<<33; }
      v|=(uint64_t)tb[0]<<37|(uint64_t)tb[1]<<34|(uint64_t)flip<<32;
      // selectors: sub-block pixels were gathered in raster order of (y,x) loops above -> map back to x*4+y
      int cnt[2]={0,0};
      for(int y=0;y<4;y++) for(int x=0;x<4;x++){ const int in=flip?(y>=2?1:0):(x>=2?1:0); const int s=sel[in][cnt[in]++]; const int k=x*4+y; const int msb=s>>1, lsb=s&1; v|=(uint64_t)msb<<(16+k)|(uint64_t)lsb<<k; }
      bestErr=err; bestBits=v; } }
  return bestBits;
}
const int kEac[16][8]={{-3,-6,-9,-15,2,5,8,14},{-3,-7,-10,-13,2,6,9,12},{-2,-5,-8,-12,1,4,7,11},{-2,-4,-6,-13,1,3,5,12},{-3,-6,-8,-12,2,5,7,11},{-3,-7,-9,-11,2,6,8,10},{-4,-7,-8,-11,3,6,7,10},{-3,-5,-8,-11,2,4,7,10},
  {-2,-6,-8,-10,1,5,7,9},{-2,-5,-8,-10,1,4,7,9},{-2,-4,-8,-10,1,3,7,9},{-2,-5,-7,-10,1,4,6,9},{-3,-4,-7,-10,2,3,6,9},{-1,-2,-3,-10,0,1,2,9},{-4,-6,-8,-9,3,5,7,8},{-3,-5,-7,-9,2,4,6,8}};
void encodeEac(const int a[16],uint8_t out[8]){
  int mn=255,mx=0; for(int i=0;i<16;i++){ mn=std::min(mn,a[i]); mx=std::max(mx,a[i]); }
  uint64_t bestErr=~0ull; uint64_t bestBits=0;
  for(int tbl=0;tbl<16;tbl++) for(int mult=1;mult<16;mult++){
    const int base=std::max(0,std::min(255,(mn+mx)/2)); int vals[8]; for(int k=0;k<8;k++) vals[k]=clamp255(base+kEac[tbl][k]*mult);
    uint64_t err=0; uint64_t idx=0;
    for(int i=0;i<16;i++){ int bk=0; int be=1<<30; for(int k=0;k<8;k++){ const int e=(vals[k]-a[i])*(vals[k]-a[i]); if(e<be){ be=e; bk=k; } } err+=(uint64_t)be; idx|=(uint64_t)bk<<(45-3*i); }
    if(err<bestErr){ bestErr=err; bestBits=((uint64_t)base<<56)|((uint64_t)mult<<52)|((uint64_t)tbl<<48)|idx; } }
  for(int i=0;i<8;i++) out[i]=(uint8_t)(bestBits>>(56-8*i));
}
inline uint64_t load64(const uint8_t* p){ uint64_t v=0; for(int i=0;i<8;i++) v=(v<<8)|p[i]; return v; }
}

void encodeETC2(const uint8_t* rgba,uint32_t w,uint32_t h,const EtcEncodeOptions& opt,std::vector<uint8_t>& out){
  const uint32_t bw=(w+3)/4, bh=(h+3)/4, bs=opt.alpha?16u:8u; out.assign((size_t)bw*bh*bs,0);
  if(!rgba||!w||!h) return;
  for(uint32_t by=0;by<bh;by++) for(uint32_t bx=0;bx<bw;bx++){
    Px px[16]; int al[16];
    for(int x=0;x<4;x++) for(int y=0;y<4;y++){ const uint32_t sx=std::min(w-1,bx*4+x), sy=std::min(h-1,by*4+y); const uint8_t* p=rgba+((size_t)sy*w+sx)*4; px[x*4+y]={p[0],p[1],p[2]}; al[x*4+y]=p[3]; }
    uint8_t* dst=out.data()+((size_t)by*bw+bx)*bs; size_t o=0;
    if(opt.alpha){ encodeEac(al,dst); o=8; }
    const uint64_t v=encodeRgbBlock(px,opt.fast); for(int i=0;i<8;i++) dst[o+i]=(uint8_t)(v>>(56-8*i));
  }
}

size_t decodeETC2(const uint8_t* data,size_t size,uint32_t w,uint32_t h,bool alpha,std::vector<uint8_t>& rgba){
  const uint32_t bw=(w+3)/4, bh=(h+3)/4, bs=alpha?16u:8u; rgba.assign((size_t)w*h*4,255); size_t bad=0;
  if(size<(size_t)bw*bh*bs) return (size_t)bw*bh;
  for(uint32_t by=0;by<bh;by++) for(uint32_t bx=0;bx<bw;bx++){
    const uint8_t* blk=data+((size_t)by*bw+bx)*bs; int a[16]; for(int i=0;i<16;i++) a[i]=255;
    if(alpha){ const int base=blk[0], mult=blk[1]>>4, tbl=blk[1]&15; const uint64_t idx=load64(blk)&0xFFFFFFFFFFFFull;
      for(int i=0;i<16;i++){ const int k=(int)((idx>>(45-3*i))&7); a[i]=clamp255(base+kEac[tbl][k]*(mult?mult:1)); } blk+=8; }
    const uint64_t v=load64(blk); const int diff=(int)((v>>33)&1), flip=(int)((v>>32)&1); int cw[2]={(int)((v>>37)&7),(int)((v>>34)&7)}; Px base[2]; bool ok=true;
    if(!diff){ base[0]={ex4((int)((v>>60)&15)),ex4((int)((v>>52)&15)),ex4((int)((v>>44)&15))}; base[1]={ex4((int)((v>>56)&15)),ex4((int)((v>>48)&15)),ex4((int)((v>>40)&15))}; }
    else { int c[3],d[3]; for(int k=0;k<3;k++){ c[k]=(int)((v>>(59-8*k))&31); d[k]=(int)((v>>(56-8*k))&7); if(d[k]>=4) d[k]-=8; if(c[k]+d[k]<0||c[k]+d[k]>31) ok=false; }
      if(ok){ base[0]={ex5(c[0]),ex5(c[1]),ex5(c[2])}; base[1]={ex5(c[0]+d[0]),ex5(c[1]+d[1]),ex5(c[2]+d[2])}; } }
    for(int y=0;y<4;y++) for(int x=0;x<4;x++){ const uint32_t px=bx*4+x, py=by*4+y; if(px>=w||py>=h) continue; uint8_t* o=&rgba[((size_t)py*w+px)*4];
      if(!ok){ o[0]=255; o[1]=0; o[2]=255; o[3]=255; continue; }
      const int k=x*4+y, sbk=flip?(y>=2?1:0):(x>=2?1:0); const int s=(int)(((v>>(16+k))&1)<<1|((v>>k)&1)); const int m=(s&2?-1:1)*kMod[cw[sbk]][s&1];
      o[0]=(uint8_t)clamp255(base[sbk].r+m); o[1]=(uint8_t)clamp255(base[sbk].g+m); o[2]=(uint8_t)clamp255(base[sbk].b+m); o[3]=(uint8_t)a[k]; }
    if(!ok) bad++;
  }
  return bad;
}
double psnrRGBA(const uint8_t* a,const uint8_t* b,size_t n,bool alpha){
  double se=0; const int ch=alpha?4:3; for(size_t i=0;i<n;i++) for(int c=0;c<ch;c++){ const double d=(double)a[i*4+c]-(double)b[i*4+c]; se+=d*d; }
  if(se<=0) return 99.0; const double mse=se/(double)(n*ch); return 10.0*std::log10(255.0*255.0/mse);
}

// ---------------------------------------------------------------- containers
namespace {
struct GlFmt { uint32_t gl; rhi::PixelFormat f; };
const GlFmt kGl[]={{0x9274,rhi::PixelFormat::ETC2_RGB8},{0x9275,rhi::PixelFormat::ETC2_RGB8_sRGB},{0x9278,rhi::PixelFormat::ETC2_RGBA8},{0x9279,rhi::PixelFormat::ETC2_RGBA8_sRGB},
  {0x93B0,rhi::PixelFormat::ASTC_4x4},{0x93D0,rhi::PixelFormat::ASTC_4x4_sRGB},{0x93B4,rhi::PixelFormat::ASTC_6x6},{0x93D4,rhi::PixelFormat::ASTC_6x6_sRGB},{0x93B7,rhi::PixelFormat::ASTC_8x8},{0x93D7,rhi::PixelFormat::ASTC_8x8_sRGB}};
inline uint32_t rd32(const uint8_t* p,bool swap){ uint32_t v; std::memcpy(&v,p,4); if(swap) v=((v&0xFF)<<24)|((v&0xFF00)<<8)|((v>>8)&0xFF00)|(v>>24); return v; }
bool fail(std::string* e,const char* m){ if(e) *e=m; return false; }
}
bool parseKTX1(const uint8_t* d,size_t n,CompressedImage& out,std::string* err,bool srgb){
  out=CompressedImage{}; static const uint8_t id[12]={0xAB,'K','T','X',' ','1','1',0xBB,'\r','\n',0x1A,'\n'};
  if(!d||n<64||std::memcmp(d,id,12)!=0) return fail(err,"not a KTX1 file");
  const uint32_t endian=rd32(d+12,false); bool sw; if(endian==0x04030201u) sw=false; else if(endian==0x01020304u) sw=true; else return fail(err,"bad KTX endianness");
  const uint32_t glType=rd32(d+16,sw), glInternal=rd32(d+28,sw), w=rd32(d+36,sw), h=rd32(d+40,sw), depth=rd32(d+44,sw), arr=rd32(d+48,sw), faces=rd32(d+52,sw); uint32_t mips=rd32(d+56,sw), kv=rd32(d+60,sw);
  if(glType!=0) return fail(err,"KTX file is not block-compressed");
  if(!w||!h||w>16384||h>16384||(depth>1)||arr>1||faces>1) return fail(err,"unsupported KTX layout (only 2D, single layer)");
  rhi::PixelFormat f=rhi::PixelFormat::Invalid; for(const GlFmt& g:kGl) if(g.gl==glInternal) f=g.f;
  if(f==rhi::PixelFormat::Invalid) return fail(err,"unsupported KTX internal format");
  (void)srgb; if(mips==0) mips=1; if(mips>16) return fail(err,"too many mip levels");
  size_t off=64+(size_t)kv; if(off>n) return fail(err,"truncated KTX"); out.format=f; out.width=w; out.height=h; uint32_t lw=w,lh=h;
  for(uint32_t l=0;l<mips;l++){
    if(off+4>n){ out=CompressedImage{}; return fail(err,"truncated KTX level"); } const uint32_t sz=rd32(d+off,sw); off+=4;
    const size_t expect=rhi::levelBytes(f,lw,lh); if(sz!=expect||off+sz>n){ out=CompressedImage{}; return fail(err,"KTX level size mismatch"); }
    out.levels.emplace_back(d+off,d+off+sz); off+=(sz+3)&~3u; lw=std::max(1u,lw/2); lh=std::max(1u,lh/2); }
  return true;
}
bool parseASTC(const uint8_t* d,size_t n,CompressedImage& out,std::string* err,bool srgb){
  out=CompressedImage{}; if(!d||n<16||!(d[0]==0x13&&d[1]==0xAB&&d[2]==0xA1&&d[3]==0x5C)) return fail(err,"not an .astc file");
  const uint32_t bx=d[4],by=d[5],bz=d[6]; const uint32_t w=d[7]|(d[8]<<8)|(d[9]<<16), h=d[10]|(d[11]<<8)|(d[12]<<16), z=d[13]|(d[14]<<8)|(d[15]<<16);
  if(bx!=by||bz!=1||z>1||(bx!=4&&bx!=6&&bx!=8)) return fail(err,"unsupported ASTC block size (4x4, 6x6, 8x8 2D only)");
  if(!w||!h||w>16384||h>16384) return fail(err,"bad ASTC dimensions");
  rhi::PixelFormat f= bx==4?(srgb?rhi::PixelFormat::ASTC_4x4_sRGB:rhi::PixelFormat::ASTC_4x4):bx==6?(srgb?rhi::PixelFormat::ASTC_6x6_sRGB:rhi::PixelFormat::ASTC_6x6):(srgb?rhi::PixelFormat::ASTC_8x8_sRGB:rhi::PixelFormat::ASTC_8x8);
  const size_t expect=rhi::levelBytes(f,w,h); if(n-16<expect) return fail(err,"truncated ASTC data");
  out.format=f; out.width=w; out.height=h; out.levels.emplace_back(d+16,d+16+expect); return true;
}
bool writeKTX1(const CompressedImage& img,std::vector<uint8_t>& out){
  if(!img.valid()) return false; uint32_t gl=0; for(const GlFmt& g:kGl) if(g.f==img.format) gl=g.gl; if(!gl) return false;
  out.clear(); static const uint8_t id[12]={0xAB,'K','T','X',' ','1','1',0xBB,'\r','\n',0x1A,'\n'}; out.insert(out.end(),id,id+12);
  auto put=[&](uint32_t v){ for(int i=0;i<4;i++) out.push_back((uint8_t)(v>>(8*i))); };
  put(0x04030201u); put(0); put(1); put(0); put(gl); put(gl==0x9274||gl==0x9275?0x1907u:0x1908u); put(img.width); put(img.height); put(0); put(0); put(1); put((uint32_t)img.levels.size()); put(0);
  uint32_t lw=img.width,lh=img.height; for(const auto& lv:img.levels){ if(lv.size()!=rhi::levelBytes(img.format,lw,lh)) return false; put((uint32_t)lv.size()); out.insert(out.end(),lv.begin(),lv.end()); while(out.size()%4) out.push_back(0); lw=std::max(1u,lw/2); lh=std::max(1u,lh/2); }
  return true;
}
}
