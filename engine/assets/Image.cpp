#include "Image.h"
#include "../core/FileIO.h"
#include <atomic>
#include <cmath>
#include <cstring>
#include <fstream>
#include <iterator>
#include <stdexcept>
namespace nx {
namespace {
struct DecodeError:std::runtime_error{ using std::runtime_error::runtime_error; };
[[noreturn]] void fail(const char* m){ throw DecodeError(m); }
constexpr uint32_t kMaxDim=16384; constexpr uint64_t kMaxPixels=1ull<<28;
void checkDims(uint32_t w,uint32_t h){ if(!w||!h||w>kMaxDim||h>kMaxDim||(uint64_t)w*h>kMaxPixels) fail("unsupported image dimensions"); }
std::atomic<PlatformImageDecoder> gPlatformDecoder{nullptr};   // read from loader threads

// ============================== zlib / DEFLATE ==============================
struct Huffman {                       // canonical Huffman, LSB-first fast table (9 bits) + slow path
  uint16_t fast[512]; uint16_t count[16]; uint16_t symbol[320];
  void build(const uint8_t* lengths,int n){
    std::memset(fast,0,sizeof fast); std::memset(count,0,sizeof count);
    for(int i=0;i<n;i++) count[lengths[i]]++;
    count[0]=0; int left=1;
    for(int len=1;len<16;len++){ left<<=1; left-=count[len]; if(left<0) fail("over-subscribed Huffman code"); }
    uint16_t offs[16]; offs[1]=0; for(int len=1;len<15;len++) offs[len+1]=offs[len]+count[len];
    for(int i=0;i<n;i++) if(lengths[i]) symbol[offs[lengths[i]]++]=(uint16_t)i;
    uint32_t next[16]={0}; uint32_t code=0; for(int len=1;len<16;len++){ next[len]=code; code=(code+count[len])<<1; }
    for(int i=0;i<n;i++){ int l=lengths[i]; if(!l) continue; uint32_t c=next[l]++;
      if(l<=9){ uint32_t r=0; for(int b=0;b<l;b++) if(c&(1u<<b)) r|=1u<<(l-1-b);
        for(uint32_t k=r;k<512;k+=1u<<l) fast[k]=(uint16_t)((l<<9)|i); } }
  }
};
class Inflater {
public:
  Inflater(const uint8_t* p,size_t n):p_(p),n_(n){}
  void run(std::vector<uint8_t>& out){
    int last=0;
    do{ last=bits(1); int type=bits(2);
      if(type==0) stored(out);
      else if(type==1) fixedBlock(out);
      else if(type==2) dynamicBlock(out);
      else fail("invalid deflate block type");
    }while(!last);
  }
  size_t bytePos()const{ return pos_-(size_t)(cnt_/8); }   // first unread whole byte
private:
  const uint8_t* p_; size_t n_, pos_=0; uint32_t buf_=0; int cnt_=0;
  void fill(){ while(cnt_<=24){ uint32_t b=pos_<n_?p_[pos_]:0; pos_++; buf_|=b<<cnt_; cnt_+=8; } }
  void checkOverrun()const{ if(pos_>n_+4) fail("truncated deflate stream"); }
  int bits(int k){ if(cnt_<k) fill(); int v=(int)(buf_&((1u<<k)-1)); buf_>>=k; cnt_-=k; checkOverrun(); return v; }
  int decode(const Huffman& h){
    if(cnt_<16) fill();
    uint16_t e=h.fast[buf_&511];
    if(e){ int l=e>>9; buf_>>=l; cnt_-=l; checkOverrun(); return e&511; }
    int code=0,first=0,index=0;
    for(int len=1;len<16;len++){
      code|=bits(1); int c=h.count[len];
      if(code-c<first) return h.symbol[index+(code-first)];
      index+=c; first+=c; first<<=1; code<<=1;
    }
    fail("invalid Huffman code");
  }
  void stored(std::vector<uint8_t>& out){
    buf_>>=cnt_%8; cnt_-=cnt_%8;                      // align to byte
    uint32_t len=(uint32_t)bits(16), nlen=(uint32_t)bits(16);
    if((len^0xFFFFu)!=nlen) fail("stored block length mismatch");
    while(len&&cnt_>0){ out.push_back((uint8_t)bits(8)); len--; }
    if(pos_+len>n_) fail("truncated stored block");
    out.insert(out.end(),p_+pos_,p_+pos_+len); pos_+=len;
  }
  void codes(std::vector<uint8_t>& out,const Huffman& lit,const Huffman& dist){
    static const uint16_t lbase[29]={3,4,5,6,7,8,9,10,11,13,15,17,19,23,27,31,35,43,51,59,67,83,99,115,131,163,195,227,258};
    static const uint8_t  lext[29]={0,0,0,0,0,0,0,0,1,1,1,1,2,2,2,2,3,3,3,3,4,4,4,4,5,5,5,5,0};
    static const uint16_t dbase[30]={1,2,3,4,5,7,9,13,17,25,33,49,65,97,129,193,257,385,513,769,1025,1537,2049,3073,4097,6145,8193,12289,16385,24577};
    static const uint8_t  dext[30]={0,0,0,0,1,1,2,2,3,3,4,4,5,5,6,6,7,7,8,8,9,9,10,10,11,11,12,12,13,13};
    for(;;){
      int s=decode(lit);
      if(s<256){ out.push_back((uint8_t)s); continue; }
      if(s==256) return;
      s-=257; if(s>=29) fail("invalid length symbol");
      size_t len=lbase[s]+(size_t)bits(lext[s]);
      int d=decode(dist); if(d>=30) fail("invalid distance symbol");
      size_t dd=dbase[d]+(size_t)bits(dext[d]);
      if(dd>out.size()) fail("distance too far back");
      size_t from=out.size()-dd; for(size_t i=0;i<len;i++) out.push_back(out[from+i]);
    }
  }
  void fixedBlock(std::vector<uint8_t>& out){
    // Function-local static with a constructor: initialised exactly once, thread-safe (C++11 magic statics).
    struct Fixed { Huffman lit,dist; Fixed(){ uint8_t l[288]; int i=0; for(;i<144;i++)l[i]=8; for(;i<256;i++)l[i]=9; for(;i<280;i++)l[i]=7; for(;i<288;i++)l[i]=8;
      lit.build(l,288); uint8_t d[30]; std::memset(d,5,30); dist.build(d,30); } };
    static const Fixed fixed;
    codes(out,fixed.lit,fixed.dist);
  }
  void dynamicBlock(std::vector<uint8_t>& out){
    static const uint8_t order[19]={16,17,18,0,8,7,9,6,10,5,11,4,12,3,13,2,14,1,15};
    int nlen=bits(5)+257,ndist=bits(5)+1,ncode=bits(4)+4;
    if(nlen>286||ndist>30) fail("bad dynamic block counts");
    uint8_t lengths[320]={0};
    for(int i=0;i<ncode;i++) lengths[order[i]]=(uint8_t)bits(3);
    Huffman lencode; lencode.build(lengths,19);
    int idx=0; std::memset(lengths,0,sizeof lengths);
    while(idx<nlen+ndist){
      int sym=decode(lencode);
      if(sym<16){ lengths[idx++]=(uint8_t)sym; continue; }
      int len=0,rep;
      if(sym==16){ if(!idx) fail("repeat with no previous length"); len=lengths[idx-1]; rep=3+bits(2); }
      else if(sym==17) rep=3+bits(3); else rep=11+bits(7);
      if(idx+rep>nlen+ndist) fail("too many code lengths");
      while(rep--) lengths[idx++]=(uint8_t)len;
    }
    if(!lengths[256]) fail("missing end-of-block code");
    Huffman lit,dist; lit.build(lengths,nlen); dist.build(lengths+nlen,ndist);
    codes(out,lit,dist);
  }
};
void zlibDecompress(const uint8_t* p,size_t n,std::vector<uint8_t>& out,size_t expected){
  if(n<6) fail("zlib stream too short");
  if((p[0]&15)!=8||((p[0]<<8)|p[1])%31) fail("bad zlib header");
  if(p[1]&32) fail("zlib preset dictionary not supported");
  out.clear(); out.reserve(expected);
  Inflater inf(p+2,n-2); inf.run(out);
  size_t a=2+inf.bytePos();
  if(a+4<=n){ uint32_t s1=1,s2=0; for(uint8_t b:out){ s1=(s1+b)%65521; s2=(s2+s1)%65521; }
    uint32_t want=((uint32_t)p[a]<<24)|((uint32_t)p[a+1]<<16)|((uint32_t)p[a+2]<<8)|p[a+3];
    if(want!=((s2<<16)|s1)) fail("Adler-32 mismatch"); }
}

// ================================== PNG ==================================
uint32_t be32(const uint8_t* p){ return ((uint32_t)p[0]<<24)|((uint32_t)p[1]<<16)|((uint32_t)p[2]<<8)|p[3]; }
uint32_t crc32(const uint8_t* p,size_t n){
  struct Table { uint32_t t[256]; Table(){ for(uint32_t i=0;i<256;i++){ uint32_t c=i; for(int k=0;k<8;k++) c=(c&1)?0xEDB88320u^(c>>1):c>>1; t[i]=c; } } };
  static const Table table;   // thread-safe one-time init
  uint32_t c=0xFFFFFFFFu; for(size_t i=0;i<n;i++) c=table.t[(c^p[i])&255]^(c>>8); return c^0xFFFFFFFFu;
}
uint8_t paeth(int a,int b,int c){ int p=a+b-c,pa=std::abs(p-a),pb=std::abs(p-b),pc=std::abs(p-c); return (uint8_t)((pa<=pb&&pa<=pc)?a:(pb<=pc?b:c)); }
void unfilter(uint8_t* data,uint32_t rows,size_t rowBytes,size_t bpp){   // data: rows*(1+rowBytes), filter byte per row, in place
  std::vector<uint8_t> zero(rowBytes,0); const uint8_t* prev=zero.data();
  for(uint32_t y=0;y<rows;y++){
    uint8_t* row=data+y*(rowBytes+1); uint8_t f=row[0]; uint8_t* r=row+1;
    switch(f){
      case 0: break;
      case 1: for(size_t i=bpp;i<rowBytes;i++) r[i]+=r[i-bpp]; break;
      case 2: for(size_t i=0;i<rowBytes;i++) r[i]+=prev[i]; break;
      case 3: for(size_t i=0;i<rowBytes;i++) r[i]+=(uint8_t)(((i>=bpp?r[i-bpp]:0)+prev[i])>>1); break;
      case 4: for(size_t i=0;i<rowBytes;i++) r[i]+=paeth(i>=bpp?r[i-bpp]:0,prev[i],i>=bpp?prev[i-bpp]:0); break;
      default: fail("invalid PNG filter type");
    }
    prev=r;
  }
}
struct PngInfo { uint32_t w,h; int depth,ctype,channels; uint8_t palette[256][4]; int paletteSize=0; bool hasKey=false; uint16_t key[3]={0,0,0}; };
uint16_t sampleAt(const uint8_t* r,uint32_t idx,int depth){         // idx = sample index within row
  switch(depth){
    case 16: return (uint16_t)((r[idx*2]<<8)|r[idx*2+1]);
    case 8: return r[idx];
    default:{ uint32_t bit=idx*depth; int shift=8-depth-(int)(bit&7); return (uint16_t)((r[bit>>3]>>shift)&((1<<depth)-1)); }
  }
}
void writePixels(const PngInfo& pi,const uint8_t* row,uint32_t count,uint8_t* dst,size_t dstStride){
  const int d=pi.depth; const uint32_t maxv=(1u<<d)-1;
  auto to8=[&](uint32_t v)->uint8_t{ return d==8?(uint8_t)v:(d==16?(uint8_t)((v*255+32767)/65535):(uint8_t)(v*255/maxv)); };
  for(uint32_t x=0;x<count;x++,dst+=dstStride){
    uint32_t s=x*(uint32_t)pi.channels;
    switch(pi.ctype){
      case 0:{ uint32_t g=sampleAt(row,s,d); uint8_t v=to8(g); dst[0]=dst[1]=dst[2]=v; dst[3]=(pi.hasKey&&g==pi.key[0])?0:255; break; }
      case 2:{ uint32_t r=sampleAt(row,s,d),g=sampleAt(row,s+1,d),b=sampleAt(row,s+2,d);
        dst[0]=to8(r);dst[1]=to8(g);dst[2]=to8(b); dst[3]=(pi.hasKey&&r==pi.key[0]&&g==pi.key[1]&&b==pi.key[2])?0:255; break; }
      case 3:{ uint32_t i=sampleAt(row,x,d); if((int)i>=pi.paletteSize) fail("palette index out of range"); std::memcpy(dst,pi.palette[i],4); break; }
      case 4:{ uint8_t v=to8(sampleAt(row,s,d)); dst[0]=dst[1]=dst[2]=v; dst[3]=to8(sampleAt(row,s+1,d)); break; }
      case 6: for(int c=0;c<4;c++) dst[c]=to8(sampleAt(row,s+c,d)); break;
    }
  }
}
void decodePngImpl(const uint8_t* p,size_t n,Image& out){
  static const uint8_t sig[8]={137,80,78,71,13,10,26,10};
  if(n<8||std::memcmp(p,sig,8)) fail("not a PNG file");
  PngInfo pi{}; std::vector<uint8_t> idat; bool haveHeader=false,ended=false; int interlace=0;
  size_t off=8;
  while(off+12<=n&&!ended){
    uint32_t len=be32(p+off); const uint8_t* type=p+off+4; const uint8_t* d=p+off+8;
    if(len>n-off-12) fail("truncated PNG chunk");
    if(crc32(type,len+4)!=be32(d+len)) fail("PNG chunk CRC mismatch");
    if(!std::memcmp(type,"IHDR",4)){
      if(len!=13) fail("bad IHDR");
      pi.w=be32(d); pi.h=be32(d+4); pi.depth=d[8]; pi.ctype=d[9]; interlace=d[12];
      if(d[10]||d[11]||interlace>1) fail("unsupported PNG compression/filter/interlace method");
      checkDims(pi.w,pi.h);
      static const int ch[7]={1,0,3,1,2,0,4}; if(pi.ctype>6||!ch[pi.ctype]) fail("bad PNG colour type"); pi.channels=ch[pi.ctype];
      bool okDepth = pi.ctype==0 ? (pi.depth==1||pi.depth==2||pi.depth==4||pi.depth==8||pi.depth==16)
                   : pi.ctype==3 ? (pi.depth==1||pi.depth==2||pi.depth==4||pi.depth==8) : (pi.depth==8||pi.depth==16);
      if(!okDepth) fail("bad PNG bit depth");
      haveHeader=true;
    } else if(!std::memcmp(type,"PLTE",4)){
      if(len%3||len>768) fail("bad PLTE");
      pi.paletteSize=(int)len/3;
      for(int i=0;i<pi.paletteSize;i++){ pi.palette[i][0]=d[i*3];pi.palette[i][1]=d[i*3+1];pi.palette[i][2]=d[i*3+2];pi.palette[i][3]=255; }
    } else if(!std::memcmp(type,"tRNS",4)){
      if(pi.ctype==3){ if((int)len>pi.paletteSize) fail("bad tRNS"); for(uint32_t i=0;i<len;i++) pi.palette[i][3]=d[i]; }
      else if(pi.ctype==0&&len>=2){ pi.hasKey=true; pi.key[0]=(uint16_t)((d[0]<<8)|d[1]); }
      else if(pi.ctype==2&&len>=6){ pi.hasKey=true; for(int c=0;c<3;c++) pi.key[c]=(uint16_t)((d[c*2]<<8)|d[c*2+1]); }
    } else if(!std::memcmp(type,"IDAT",4)){ idat.insert(idat.end(),d,d+len); }
    else if(!std::memcmp(type,"IEND",4)){ ended=true; }
    else if(!(type[0]&32)) fail("unknown critical PNG chunk");
    off+=12+len;
  }
  if(!haveHeader||idat.empty()) fail("PNG missing IHDR or IDAT");
  if(pi.ctype==3&&!pi.paletteSize) fail("PNG palette missing");
  const size_t bpp=std::max<size_t>(1,(size_t)pi.channels*pi.depth/8);
  auto rowBytes=[&](uint32_t w){ return ((size_t)w*pi.channels*pi.depth+7)/8; };
  static const uint32_t ax[7]={0,4,0,2,0,1,0}, ay[7]={0,0,4,0,2,0,1}, sx[7]={8,8,4,4,2,2,1}, sy[7]={8,8,8,4,4,2,2};
  size_t expected=0;
  if(!interlace) expected=pi.h*(rowBytes(pi.w)+1);
  else for(int k=0;k<7;k++){ uint32_t w=(pi.w>ax[k])?(pi.w-ax[k]+sx[k]-1)/sx[k]:0, h=(pi.h>ay[k])?(pi.h-ay[k]+sy[k]-1)/sy[k]:0; if(w&&h) expected+=h*(rowBytes(w)+1); }
  std::vector<uint8_t> raw; zlibDecompress(idat.data(),idat.size(),raw,expected);
  if(raw.size()<expected) fail("PNG image data too short");
  out.width=pi.w; out.height=pi.h; out.pixels.assign((size_t)pi.w*pi.h*4,0);
  if(!interlace){
    size_t rb=rowBytes(pi.w); unfilter(raw.data(),pi.h,rb,bpp);
    for(uint32_t y=0;y<pi.h;y++) writePixels(pi,raw.data()+y*(rb+1)+1,pi.w,out.pixels.data()+(size_t)y*pi.w*4,4);
  } else {
    size_t pos=0;
    for(int k=0;k<7;k++){
      uint32_t w=(pi.w>ax[k])?(pi.w-ax[k]+sx[k]-1)/sx[k]:0, h=(pi.h>ay[k])?(pi.h-ay[k]+sy[k]-1)/sy[k]:0; if(!w||!h) continue;
      size_t rb=rowBytes(w); unfilter(raw.data()+pos,h,rb,bpp);
      for(uint32_t y=0;y<h;y++){ size_t dy=ay[k]+y*sy[k];
        writePixels(pi,raw.data()+pos+y*(rb+1)+1,w,out.pixels.data()+(dy*pi.w+ax[k])*4,(size_t)sx[k]*4); }
      pos+=h*(rb+1);
    }
  }
}

// ================================== JPEG ==================================
const uint8_t kZigzag[64]={0,1,8,16,9,2,3,10,17,24,32,25,18,11,4,5,12,19,26,33,40,48,41,34,27,20,13,6,7,14,21,28,
                           35,42,49,56,57,50,43,36,29,22,15,23,30,37,44,51,58,59,52,45,38,31,39,46,53,60,61,54,47,55,62,63};
struct JHuff { uint8_t lookLen[512]; uint8_t lookSym[512]; int32_t maxcode[18]; int32_t valoff[17]; uint8_t vals[256]; bool present=false;
  void build(const uint8_t counts[16],const uint8_t* symbols,int total){
    std::memcpy(vals,symbols,(size_t)total); std::memset(lookLen,0,sizeof lookLen);
    int code=0,k=0;
    for(int len=1;len<=16;len++){
      valoff[len]=k-code;
      for(int i=0;i<counts[len-1];i++,k++,code++){
        if(code>=(1<<len)) fail("bad JPEG Huffman table");   // over-subscribed table: reject BEFORE indexing the 512-entry lookup (was an out-of-bounds write on corrupt files)
        if(len<=9){ int shift=9-len; for(int f=0;f<(1<<shift);f++){ lookLen[(code<<shift)|f]=(uint8_t)len; lookSym[(code<<shift)|f]=vals[k]; } }
      }
      maxcode[len]=counts[len-1]?code-1:-1;
      if(code>(1<<len)) fail("bad JPEG Huffman table");
      code<<=1;
    }
    maxcode[17]=0x7FFFFFFF; present=true;
  }
};
struct JComp { int id,h,v,tq; int td=0,ta=0; int dcPred=0; uint32_t bw,bh; std::vector<uint8_t> plane; uint32_t stride=0; };
class JpegDecoder {
public:
  JpegDecoder(const uint8_t* p,size_t n):p_(p),n_(n){}
  void decode(Image& out){
    if(n_<4||p_[0]!=0xFF||p_[1]!=0xD8) fail("not a JPEG file");
    pos_=2; bool frame=false,gotScan=false;
    for(;;){
      int m=nextMarker();
      if(m==0xD9) break;                                   // EOI
      if(m==0xD8||(m>=0xD0&&m<=0xD7)||m==0x01) continue;
      uint32_t len=u16(); if(len<2||pos_+len-2>n_) fail("truncated JPEG segment");
      const uint8_t* seg=p_+pos_; size_t segLen=len-2; pos_+=segLen;
      switch(m){
        case 0xDB: parseDQT(seg,segLen); break;
        case 0xC4: parseDHT(seg,segLen); break;
        case 0xDD: if(segLen<2) fail("bad DRI"); restartInterval_=(seg[0]<<8)|seg[1]; break;
        case 0xC0: case 0xC1: parseSOF(seg,segLen); frame=true; break;
        case 0xC2: case 0xC6: case 0xCA: case 0xCE: fail("progressive JPEG not supported by built-in decoder");
        case 0xC3: case 0xC5: case 0xC7: case 0xC9: case 0xCB: case 0xCD: case 0xCF: fail("lossless/arithmetic JPEG not supported");
        case 0xEE: if(segLen>=12&&!std::memcmp(seg,"Adobe",5)){ adobe_=true; adobeTransform_=seg[11]; } break;
        case 0xDA: if(!frame) fail("SOS before SOF"); parseSOSAndDecode(seg,segLen); gotScan=true; break;
        default: break;                                    // APPn, COM, ...
      }
    }
    if(!frame||!gotScan) fail("JPEG has no image data");
    output(out);
  }
private:
  const uint8_t* p_; size_t n_, pos_=0;
  uint16_t qt_[4][64]; bool qtOk_[4]={false,false,false,false}; JHuff dc_[4], ac_[4];
  std::vector<JComp> comps_; uint32_t w_=0,h_=0; int hmax_=1,vmax_=1; uint32_t mcusX_=0,mcusY_=0;
  int restartInterval_=0; bool adobe_=false; int adobeTransform_=-1;
  uint32_t acc_=0; int cnt_=0; bool hitMarker_=false;
  uint32_t u16(){ if(pos_+2>n_) fail("truncated JPEG"); uint32_t v=(p_[pos_]<<8)|p_[pos_+1]; pos_+=2; return v; }
  int nextMarker(){
    while(pos_<n_&&p_[pos_]!=0xFF) pos_++;               // tolerate garbage between segments
    while(pos_<n_&&p_[pos_]==0xFF) pos_++;
    if(pos_>=n_) fail("unexpected end of JPEG");
    return p_[pos_++];
  }
  void parseDQT(const uint8_t* s,size_t n){
    size_t i=0; while(i<n){ int pq=s[i]>>4,tq=s[i]&15; i++; if(tq>3) fail("bad DQT id");
      for(int k=0;k<64;k++){ if(i+(pq?2:1)>n) fail("truncated DQT"); qt_[tq][kZigzag[k]]=pq?(uint16_t)((s[i]<<8)|s[i+1]):s[i]; i+=pq?2:1; }
      qtOk_[tq]=true; }
  }
  void parseDHT(const uint8_t* s,size_t n){
    size_t i=0; while(i<n){ if(i+17>n) fail("truncated DHT"); int tc=s[i]>>4,th=s[i]&15; i++; if(tc>1||th>3) fail("bad DHT id");
      int total=0; for(int k=0;k<16;k++) total+=s[i+k]; if(total>256||i+16+total>n) fail("bad DHT size");
      (tc?ac_[th]:dc_[th]).build(s+i,s+i+16,total); i+=16+total; }
  }
  void parseSOF(const uint8_t* s,size_t n){
    if(n<6) fail("bad SOF");
    if(s[0]!=8) fail("only 8-bit JPEG supported");
    h_=(s[1]<<8)|s[2]; w_=(s[3]<<8)|s[4]; int nc=s[5]; checkDims(w_,h_);
    if(nc!=1&&nc!=3) fail("only grayscale or 3-component JPEG supported");
    if(n<6+(size_t)nc*3) fail("bad SOF");
    comps_.resize(nc);
    for(int c=0;c<nc;c++){ JComp& k=comps_[c]; k.id=s[6+c*3]; k.h=s[7+c*3]>>4; k.v=s[7+c*3]&15; k.tq=s[8+c*3];
      if(k.h<1||k.h>4||k.v<1||k.v>4||k.tq>3) fail("bad JPEG component");
      hmax_=std::max(hmax_,k.h); vmax_=std::max(vmax_,k.v); }
    mcusX_=(w_+8*hmax_-1)/(8*hmax_); mcusY_=(h_+8*vmax_-1)/(8*vmax_);
    for(JComp& k:comps_){ k.bw=(uint32_t)((w_*k.h+hmax_-1)/hmax_+7)/8; k.bh=(uint32_t)((h_*k.v+vmax_-1)/vmax_+7)/8;
      k.stride=mcusX_*k.h*8; k.plane.assign((size_t)k.stride*mcusY_*k.v*8,0); }
  }
  // ---- entropy decoding ----
  void resetBits(){ acc_=0; cnt_=0; hitMarker_=false; }
  void fillBits(){
    while(cnt_<=24){
      uint32_t b=0;
      if(!hitMarker_&&pos_<n_){
        b=p_[pos_];
        if(b==0xFF){ uint8_t nx=pos_+1<n_?p_[pos_+1]:0;
          if(nx==0x00) pos_+=2; else { hitMarker_=true; b=0; } }
        else pos_++;
      }
      acc_|=b<<(24-cnt_); cnt_+=8;
    }
  }
  int getBits(int k){ if(!k) return 0; if(cnt_<k) fillBits(); int v=(int)(acc_>>(32-k)); acc_<<=k; cnt_-=k; return v; }
  int decodeSym(const JHuff& h){
    if(!h.present) fail("missing JPEG Huffman table");
    if(cnt_<16) fillBits();
    uint32_t look=acc_>>23; int l=h.lookLen[look];
    if(l){ acc_<<=l; cnt_-=l; return h.lookSym[look]; }
    int len=10; int32_t code=(int32_t)(acc_>>(32-len));
    while(code>h.maxcode[len]){ len++; if(len>16) fail("bad JPEG Huffman code"); code=(int32_t)(acc_>>(32-len)); }
    acc_<<=len; cnt_-=len; return h.vals[h.valoff[len]+code];
  }
  static int extend(int v,int t){ return v<(1<<(t-1))?v-(1<<t)+1:v; }
  void decodeBlock(JComp& c,uint8_t* dst,uint32_t stride){
    int coef[64]={0};
    int t=decodeSym(dc_[c.td]); if(t>11) fail("bad DC magnitude");
    int diff=t?extend(getBits(t),t):0; c.dcPred+=diff; coef[0]=c.dcPred*qt_[c.tq][0];
    for(int k=1;k<64;){
      int rs=decodeSym(ac_[c.ta]); int r=rs>>4,s=rs&15;
      if(!s){ if(r==15){ k+=16; continue; } break; }
      k+=r; if(k>63) fail("bad AC coefficient index");
      int z=kZigzag[k]; coef[z]=extend(getBits(s),s)*qt_[c.tq][z]; k++;
    }
    idct(coef,dst,stride);
  }
  static void idct(const int* in,uint8_t* out,uint32_t stride){
    struct CosTable { float v[8][8]; CosTable(){ for(int x=0;x<8;x++)for(int u=0;u<8;u++) v[x][u]=(u?1.f:std::sqrt(.5f))*std::cos((2*x+1)*u*3.14159265358979f/16.f)*.5f; } };
    static const CosTable table; const auto& cosTab=table.v;   // thread-safe one-time init
    float tmp[64];
    for(int y=0;y<8;y++)for(int u=0;u<8;u++){ float s=0; for(int v=0;v<8;v++) s+=cosTab[y][v]*(float)in[v*8+u]; tmp[y*8+u]=s; }
    for(int y=0;y<8;y++)for(int x=0;x<8;x++){ float s=0; for(int u=0;u<8;u++) s+=cosTab[x][u]*tmp[y*8+u];
      int v=(int)std::lround(s+128.f); out[y*stride+x]=(uint8_t)(v<0?0:v>255?255:v); }
  }
  void handleRestart(){
    resetBits();
    while(pos_+1<n_&&!(p_[pos_]==0xFF&&p_[pos_+1]>=0xD0&&p_[pos_+1]<=0xD7)) pos_++;   // resync to RSTn
    if(pos_+1>=n_) fail("missing JPEG restart marker");
    pos_+=2;
    for(JComp& c:comps_) c.dcPred=0;
  }
  void parseSOSAndDecode(const uint8_t* s,size_t n){
    if(n<1) fail("bad SOS");
    int ns=s[0];
    if(ns<1||ns>(int)comps_.size()||n<1+(size_t)ns*2+3) fail("bad SOS");
    std::vector<JComp*> sc;
    for(int i=0;i<ns;i++){ int id=s[1+i*2]; JComp* f=nullptr; for(JComp& c:comps_) if(c.id==id) f=&c; if(!f) fail("SOS references unknown component");
      f->td=s[2+i*2]>>4; f->ta=s[2+i*2]&15; if(f->td>3||f->ta>3) fail("bad SOS table id"); if(!qtOk_[f->tq]) fail("missing quantization table"); sc.push_back(f); }
    for(JComp& c:comps_) c.dcPred=0;
    resetBits();
    int sinceRestart=0;
    auto maybeRestart=[&](bool last){ if(restartInterval_&&++sinceRestart==restartInterval_&&!last){ handleRestart(); sinceRestart=0; } };
    if(ns==1){                                              // non-interleaved: iterate the component's own blocks
      JComp& c=*sc[0]; uint32_t total=c.bw*c.bh, i=0;
      for(uint32_t by=0;by<c.bh;by++)for(uint32_t bx=0;bx<c.bw;bx++,i++){
        decodeBlock(c,c.plane.data()+(size_t)by*8*c.stride+bx*8,c.stride); maybeRestart(i+1==total); }
    } else {
      uint32_t total=mcusX_*mcusY_, i=0;
      for(uint32_t my=0;my<mcusY_;my++)for(uint32_t mx=0;mx<mcusX_;mx++,i++){
        for(JComp* c:sc) for(int v=0;v<c->v;v++)for(int h=0;h<c->h;h++)
          decodeBlock(*c,c->plane.data()+((size_t)(my*c->v+v)*8)*c->stride+(mx*c->h+h)*8,c->stride);
        maybeRestart(i+1==total);
      }
    }
    // Leave pos_ at the next marker (entropy data ends right before it).
    while(pos_+1<n_&&!(p_[pos_]==0xFF&&p_[pos_+1]!=0x00&&!(p_[pos_+1]>=0xD0&&p_[pos_+1]<=0xD7))) pos_++;
    resetBits();
  }
  static uint8_t clamp8(float v){ int i=(int)std::lround(v); return (uint8_t)(i<0?0:i>255?255:i); }
  // Bilinear sample of a (possibly subsampled) component at full-resolution pixel (x,y), centred siting.
  float sampleComp(const JComp& c,uint32_t x,uint32_t y)const{
    if(c.h==hmax_&&c.v==vmax_) return c.plane[(size_t)y*c.stride+x];
    float fx=((float)x+.5f)*c.h/hmax_-.5f, fy=((float)y+.5f)*c.v/vmax_-.5f;
    int maxX=(int)((w_*c.h+hmax_-1)/hmax_)-1, maxY=(int)((h_*c.v+vmax_-1)/vmax_)-1;
    int x0=(int)std::floor(fx), y0=(int)std::floor(fy); float tx=fx-x0, ty=fy-y0;
    auto at=[&](int xx,int yy){ xx=xx<0?0:(xx>maxX?maxX:xx); yy=yy<0?0:(yy>maxY?maxY:yy); return (float)c.plane[(size_t)yy*c.stride+xx]; };
    return (at(x0,y0)*(1-tx)+at(x0+1,y0)*tx)*(1-ty)+(at(x0,y0+1)*(1-tx)+at(x0+1,y0+1)*tx)*ty;
  }
  void output(Image& out){
    out.width=w_; out.height=h_; out.pixels.resize((size_t)w_*h_*4);
    bool rgb = comps_.size()==3 && adobe_ && adobeTransform_==0;   // Adobe APP14 transform=0 -> stored as RGB
    for(uint32_t y=0;y<h_;y++)for(uint32_t x=0;x<w_;x++){
      uint8_t* d=out.pixels.data()+((size_t)y*w_+x)*4;
      if(comps_.size()==1){ d[0]=d[1]=d[2]=comps_[0].plane[(size_t)y*comps_[0].stride+x]; }
      else { float Y=sampleComp(comps_[0],x,y),cb=sampleComp(comps_[1],x,y),cr=sampleComp(comps_[2],x,y);
        if(rgb){ d[0]=clamp8(Y); d[1]=clamp8(cb); d[2]=clamp8(cr); }
        else { cb-=128.f; cr-=128.f; d[0]=clamp8(Y+1.402f*cr); d[1]=clamp8(Y-.344136f*cb-.714136f*cr); d[2]=clamp8(Y+1.772f*cb); } }
      d[3]=255;
    }
  }
};

// ============================== mip generation ==============================
struct SrgbLut { float toLinear[256]; uint8_t fromLinear[4096];
  SrgbLut(){ for(int i=0;i<256;i++){ float c=i/255.f; toLinear[i]=c<=.04045f?c/12.92f:std::pow((c+.055f)/1.055f,2.4f); }
    for(int i=0;i<4096;i++){ float l=i/4095.f; float s=l<=.0031308f?l*12.92f:1.055f*std::pow(l,1.f/2.4f)-.055f; fromLinear[i]=(uint8_t)std::lround(s*255.f); } } };
const SrgbLut& srgbLut(){ static SrgbLut l; return l; }
Image downsample(const Image& src,MipFilter f){
  Image d; d.width=src.width>1?src.width/2:1; d.height=src.height>1?src.height/2:1; d.pixels.resize((size_t)d.width*d.height*4);
  const SrgbLut& L=srgbLut();
  for(uint32_t y=0;y<d.height;y++)for(uint32_t x=0;x<d.width;x++){
    uint32_t x0=std::min(x*2,src.width-1),x1=std::min(x*2+1,src.width-1),y0=std::min(y*2,src.height-1),y1=std::min(y*2+1,src.height-1);
    const uint8_t* s[4]={&src.pixels[((size_t)y0*src.width+x0)*4],&src.pixels[((size_t)y0*src.width+x1)*4],
                         &src.pixels[((size_t)y1*src.width+x0)*4],&src.pixels[((size_t)y1*src.width+x1)*4]};
    uint8_t* o=&d.pixels[((size_t)y*d.width+x)*4];
    if(f==MipFilter::SRGB){
      for(int c=0;c<3;c++){ float a=(L.toLinear[s[0][c]]+L.toLinear[s[1][c]]+L.toLinear[s[2][c]]+L.toLinear[s[3][c]])*.25f;
        o[c]=L.fromLinear[(int)std::lround(a*4095.f)]; }
    } else if(f==MipFilter::NormalMap){
      float n[3]; for(int c=0;c<3;c++) n[c]=((s[0][c]+s[1][c]+s[2][c]+s[3][c])*.25f)/127.5f-1.f;
      float len=std::sqrt(n[0]*n[0]+n[1]*n[1]+n[2]*n[2]); if(len<.05f){ n[0]=n[1]=0; n[2]=1; len=1; }   // opposing normals cancelled (sharp crease): fall back to +Z
      for(int c=0;c<3;c++){ int v=(int)std::lround((n[c]/len*.5f+.5f)*255.f); o[c]=(uint8_t)(v<0?0:v>255?255:v); }
    } else for(int c=0;c<3;c++) o[c]=(uint8_t)((s[0][c]+s[1][c]+s[2][c]+s[3][c]+2)/4);
    o[3]=(uint8_t)((s[0][3]+s[1][3]+s[2][3]+s[3][3]+2)/4);
  }
  return d;
}
}

ImageFormat detectImageFormat(const uint8_t* p,size_t n){
  if(n>=8&&p[0]==137&&p[1]=='P'&&p[2]=='N'&&p[3]=='G') return ImageFormat::PNG;
  if(n>=3&&p[0]==0xFF&&p[1]==0xD8&&p[2]==0xFF) return ImageFormat::JPEG;
  return ImageFormat::Unknown;
}
bool decodePNG(const uint8_t* d,size_t n,Image& out,std::string* err){
  try{ decodePngImpl(d,n,out); return true; }catch(const DecodeError& e){ if(err)*err=std::string("PNG: ")+e.what(); }
  catch(const std::bad_alloc&){ if(err)*err="PNG: out of memory"; }
  out=Image{}; return false;
}
bool decodeJPEG(const uint8_t* d,size_t n,Image& out,std::string* err){
  try{ JpegDecoder(d,n).decode(out); return true; }catch(const DecodeError& e){ if(err)*err=std::string("JPEG: ")+e.what(); }
  catch(const std::bad_alloc&){ if(err)*err="JPEG: out of memory"; }
  out=Image{}; return false;
}
void setPlatformImageDecoder(PlatformImageDecoder fn){ gPlatformDecoder.store(fn); }
bool decodeImage(const uint8_t* d,size_t n,Image& out,std::string* err){
  std::string e; bool ok=false;
  switch(detectImageFormat(d,n)){
    case ImageFormat::PNG: ok=decodePNG(d,n,out,&e); break;
    case ImageFormat::JPEG: ok=decodeJPEG(d,n,out,&e); break;
    default: e="unknown image format";
  }
  PlatformImageDecoder platform=gPlatformDecoder.load();
  if(!ok&&platform){ std::string pe; if(platform(d,n,out,&pe)) return true; e+=" | platform decoder: "+pe; }
  if(!ok&&err) *err=e;
  return ok;
}
bool loadImageFile(const std::string& path,Image& out,std::string* err){
  std::vector<uint8_t> bytes; if(!readWholeFile(path,bytes,err)) return false;   // rejects directories, never throws
  if(!decodeImage(bytes.data(),bytes.size(),out,err)){ if(err)*err=path+": "+*err; return false; }
  return true;
}
std::vector<Image> buildMipChain(const Image& base,MipFilter f,uint32_t maxLevels){
  std::vector<Image> chain; if(base.empty()) return chain;
  uint32_t total=mipCountFor(base.width,base.height); if(maxLevels&&maxLevels<total) total=maxLevels;
  chain.reserve(total); const Image* prev=&base;
  for(uint32_t l=1;l<total;l++){ chain.push_back(downsample(*prev,f)); prev=&chain.back(); }
  return chain;
}
}
