#include "Terrain.h"
#include "../assets/Image.h"
#include "../core/FileIO.h"
#include "../core/Json.h"
#include <cmath>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
namespace nx::terrain {
namespace {
inline bool fin(float v){ return std::isfinite(v); }
inline float clampH(float v){ return fin(v)?std::max(-kMaxHeight,std::min(kMaxHeight,v)):0.f; }
inline float smooth(float t){ t=std::max(0.f,std::min(1.f,t)); return t*t*(3-2*t); }
inline float brushWeight(float d,float r,float falloff){ if(d>=r) return 0.f; float t=d/r; falloff=std::max(0.f,std::min(1.f,falloff)); if(falloff<=1e-4f) return 1.f; float hard=1.f-falloff; return t<=hard?1.f:smooth((1.f-t)/falloff); }
uint32_t crc32(const uint8_t* p,size_t n){ static uint32_t tab[256]; static bool init=false; if(!init){ for(uint32_t i=0;i<256;i++){ uint32_t c=i; for(int k=0;k<8;k++) c=c&1?0xEDB88320u^(c>>1):c>>1; tab[i]=c; } init=true; }
  uint32_t c=0xFFFFFFFFu; for(size_t i=0;i<n;i++) c=tab[(c^p[i])&0xFF]^(c>>8); return c^0xFFFFFFFFu; }
// gradient noise with a seeded permutation table
struct Noise { uint8_t perm[512];
  explicit Noise(uint32_t seed){ uint8_t p[256]; for(int i=0;i<256;i++) p[i]=(uint8_t)i; uint32_t s=seed*2654435761u+12345u; for(int i=255;i>0;i--){ s^=s<<13; s^=s>>17; s^=s<<5; int j=(int)(s%(uint32_t)(i+1)); std::swap(p[i],p[j]); } for(int i=0;i<512;i++) perm[i]=p[i&255]; }
  static float fade(float t){ return t*t*t*(t*(t*6-15)+10); }
  float grad(int h,float x,float y)const{ switch(h&7){ case 0: return x+y; case 1: return -x+y; case 2: return x-y; case 3: return -x-y; case 4: return x; case 5: return -x; case 6: return y; default: return -y; } }
  float at(float x,float y)const{ int xi=(int)std::floor(x),yi=(int)std::floor(y); float xf=x-xi,yf=y-yi; xi&=255; yi&=255; float u=fade(xf),v=fade(yf);
    int aa=perm[perm[xi]+yi], ab=perm[perm[xi]+yi+1], ba=perm[perm[xi+1]+yi], bb=perm[perm[xi+1]+yi+1];
    float x1=grad(aa,xf,yf)+(grad(ba,xf-1,yf)-grad(aa,xf,yf))*u, x2=grad(ab,xf,yf-1)+(grad(bb,xf-1,yf-1)-grad(ab,xf,yf-1))*u; return (x1+(x2-x1)*v)*.7071f; } };   // ~[-1,1]
void wr32(std::vector<uint8_t>& o,uint32_t v){ for(int i=0;i<4;i++) o.push_back((uint8_t)(v>>(8*i))); }
void wrf(std::vector<uint8_t>& o,float f){ uint32_t u; std::memcpy(&u,&f,4); wr32(o,u); }
bool rd32(const uint8_t* d,size_t n,size_t& p,uint32_t& v){ if(p+4>n) return false; v=(uint32_t)d[p]|((uint32_t)d[p+1]<<8)|((uint32_t)d[p+2]<<16)|((uint32_t)d[p+3]<<24); p+=4; return true; }
}
const char* toString(BrushMode m){ switch(m){ case BrushMode::Raise: return "raise"; case BrushMode::Lower: return "lower"; case BrushMode::Smooth: return "smooth"; case BrushMode::Flatten: return "flatten"; case BrushMode::SetHeight: return "set"; case BrushMode::Noise: return "noise"; } return "?"; }
bool brushModeFromString(const std::string& s,BrushMode& out){ for(int i=0;i<6;i++) if(s==toString((BrushMode)i)){ out=(BrushMode)i; return true; } return false; }

bool Terrain::create(int res,float sx,float sz,int splat,std::string* err){
  if(res<kMinResolution||res>kMaxResolution){ if(err)*err="resolution must be "+std::to_string(kMinResolution)+".."+std::to_string(kMaxResolution); return false; }
  if(splat<kMinSplat||splat>kMaxSplat){ if(err)*err="splat resolution must be "+std::to_string(kMinSplat)+".."+std::to_string(kMaxSplat); return false; }
  if(!fin(sx)||!fin(sz)||sx<=0||sz<=0||sx>1e6f||sz>1e6f){ if(err)*err="invalid terrain size"; return false; }
  res_=res; splat_=splat; sx_=sx; sz_=sz; h_.assign((size_t)res*res,0.f); layers_.clear(); w_.clear();
  TerrainLayer g; g.name="Grass"; g.color={.28f,.45f,.18f}; layers_.push_back(g); w_.emplace_back((size_t)splat*splat,255);
  dirtyH_=dirtyS_=Rect{}; markAll(); return true; }

float Terrain::height(float x,float z)const{
  if(!valid()||!fin(x)||!fin(z)) return 0.f; float fx=std::max(0.f,std::min((float)(res_-1),x/cellX())), fz=std::max(0.f,std::min((float)(res_-1),z/cellZ()));
  int ix=std::min(res_-2,(int)fx), iz=std::min(res_-2,(int)fz); float tx=fx-ix, tz=fz-iz; auto H=[&](int a,int b){ return h_[(size_t)b*res_+a]; };
  float h00=H(ix,iz),h10=H(ix+1,iz),h01=H(ix,iz+1),h11=H(ix+1,iz+1);
  // split along the same diagonal the mesher uses (i0,i2,i1 / i1,i2,i3 => diagonal from (x+1,z) to (x,z+1)) so queries match the rendered surface
  if(tx+tz<=1.f) return h00+(h10-h00)*tx+(h01-h00)*tz; return h11+(h01-h11)*(1.f-tx)+(h10-h11)*(1.f-tz); }
Vec3 Terrain::normal(float x,float z)const{ if(!valid()) return {0,1,0}; float ex=cellX(),ez=cellZ(); float dx=height(x+ex,z)-height(x-ex,z), dz=height(x,z+ez)-height(x,z-ez); return normalize(Vec3{-dx/(2*ex),1,-dz/(2*ez)}); }
float Terrain::slopeDeg(float x,float z)const{ Vec3 n=normal(x,z); return std::acos(std::max(-1.f,std::min(1.f,n.y)))*180.f/kPi; }
AABB Terrain::bounds()const{
  if(!boundsOk_){ float lo=1e30f,hi=-1e30f; for(float v:h_){ lo=std::min(lo,v); hi=std::max(hi,v); } if(h_.empty()){ lo=hi=0; } bounds_.min={0,lo,0}; bounds_.max={sx_,hi,sz_}; boundsOk_=true; } return bounds_; }

void Terrain::generate(const GenParams& g){
  if(!valid()) return; Noise nz(g.seed); const int oct=std::max(1,std::min(12,g.octaves)); const float pers=std::max(.05f,std::min(.95f,g.persistence)), lac=std::max(1.1f,std::min(4.f,g.lacunarity)), freq=std::max(.05f,std::min(64.f,g.frequency));
  float lo=1e30f,hi=-1e30f; std::vector<float> t((size_t)res_*res_);
  for(int z=0;z<res_;z++) for(int x=0;x<res_;x++){
    float u=(float)x/(res_-1), v=(float)z/(res_-1), amp=1.f, f=freq, sum=0, norm=0;
    for(int o=0;o<oct;o++){ float n=nz.at(u*f+17.3f*o,v*f+9.1f*o); if(g.ridged){ n=1.f-std::fabs(n)*1.4f; n=n*n; } else n=n*.5f+.5f; sum+=n*amp; norm+=amp; amp*=pers; f*=lac; }
    float val=sum/norm; if(g.islandFalloff>0.f){ float dx=u*2-1, dz=v*2-1; float d=std::min(1.f,std::sqrt(dx*dx+dz*dz)); float k=std::max(0.f,std::min(1.f,g.islandFalloff)); val*=1.f-k*smooth((d-.35f)/.65f); }
    t[(size_t)z*res_+x]=val; lo=std::min(lo,val); hi=std::max(hi,val); }
  const float inv=hi>lo?1.f/(hi-lo):0.f; for(size_t i=0;i<t.size();i++) h_[i]=clampH(g.baseHeight+(t[i]-lo)*inv*g.heightRange);
  if(g.thermalIterations>0){ const float tal=std::max(.05f,std::min(5.f,g.talus))*std::min(cellX(),cellZ()); std::vector<float> d(h_.size());
    for(int it=0;it<std::min(200,g.thermalIterations);it++){ std::fill(d.begin(),d.end(),0.f);
      for(int z=1;z<res_-1;z++) for(int x=1;x<res_-1;x++){ size_t i=(size_t)z*res_+x; float h=h_[i]; float maxd=0,tot=0; const int nb[4]={-1,1,-res_,res_};
        for(int k=0;k<4;k++){ float dh=h-h_[(size_t)((long)i+nb[k])]; if(dh>tal){ tot+=dh-tal; maxd=std::max(maxd,dh); } }
        if(tot>0){ float move=.5f*(maxd-tal); for(int k=0;k<4;k++){ float dh=h-h_[(size_t)((long)i+nb[k])]; if(dh>tal){ float share=move*(dh-tal)/tot; d[i]-=share; d[(size_t)((long)i+nb[k])]+=share; } } } }
      for(size_t i=0;i<h_.size();i++) h_[i]+=d[i]; } }
  markAll(); }

bool Terrain::importRaw16(const uint8_t* data,size_t size,int w,int h,bool le,float minH,float maxH,std::string* err){
  if(!valid()){ if(err)*err="terrain not created"; return false; }
  if(w<2||h<2||w>16384||h>16384||(uint64_t)w*h*2!=size){ if(err)*err="size does not match width*height*2 bytes"; return false; } if(!fin(minH)||!fin(maxH)){ if(err)*err="invalid height range"; return false; }
  std::vector<float> src((size_t)w*h); for(size_t i=0;i<src.size();i++){ uint16_t v=le?(uint16_t)(data[2*i]|(data[2*i+1]<<8)):(uint16_t)((data[2*i]<<8)|data[2*i+1]); src[i]=minH+(maxH-minH)*(float)v/65535.f; }
  for(int z=0;z<res_;z++) for(int x=0;x<res_;x++){ float fx=(float)x/(res_-1)*(w-1), fz=(float)z/(res_-1)*(h-1); int ix=std::min(w-2,(int)fx), iz=std::min(h-2,(int)fz); float tx=fx-ix,tz=fz-iz;
    auto S=[&](int a,int b){ return src[(size_t)b*w+a]; }; h_[(size_t)z*res_+x]=clampH((S(ix,iz)*(1-tx)+S(ix+1,iz)*tx)*(1-tz)+(S(ix,iz+1)*(1-tx)+S(ix+1,iz+1)*tx)*tz); }
  markAll(); return true; }
bool Terrain::importRaw8(const uint8_t* data,size_t size,int w,int h,float minH,float maxH,std::string* err){
  if(w<2||h<2||w>16384||h>16384||(uint64_t)w*h!=size){ if(err)*err="size does not match width*height bytes"; return false; }
  std::vector<uint8_t> t((size_t)w*h*2); for(size_t i=0;i<size;i++){ uint16_t v=(uint16_t)(data[i]*257); t[2*i]=(uint8_t)(v&255); t[2*i+1]=(uint8_t)(v>>8); } return importRaw16(t.data(),t.size(),w,h,true,minH,maxH,err); }
bool Terrain::importImageFile(const std::string& path,float minH,float maxH,std::string* err){
  Image im; if(!loadImageFile(path,im,err)) return false; if(im.width<2||im.height<2){ if(err)*err="image too small"; return false; }
  std::vector<uint8_t> g((size_t)im.width*im.height); for(size_t i=0;i<g.size();i++) g[i]=im.pixels[i*4]; return importRaw8(g.data(),g.size(),(int)im.width,(int)im.height,minH,maxH,err); }
std::vector<uint8_t> Terrain::exportRaw16(float minH,float maxH,bool le)const{
  std::vector<uint8_t> o((size_t)res_*res_*2); float rng=maxH-minH; for(size_t i=0;i<h_.size();i++){ float t=rng>0?(h_[i]-minH)/rng:0.f; uint16_t v=(uint16_t)std::lround(std::max(0.f,std::min(1.f,t))*65535.f); if(le){ o[2*i]=(uint8_t)(v&255); o[2*i+1]=(uint8_t)(v>>8); } else { o[2*i]=(uint8_t)(v>>8); o[2*i+1]=(uint8_t)(v&255); } } return o; }
bool Terrain::resample(int nr,std::string* err){
  if(!valid()){ if(err)*err="terrain not created"; return false; } if(nr<kMinResolution||nr>kMaxResolution){ if(err)*err="resolution must be "+std::to_string(kMinResolution)+".."+std::to_string(kMaxResolution); return false; }
  if(nr==res_) return true; std::vector<float> n((size_t)nr*nr); for(int z=0;z<nr;z++) for(int x=0;x<nr;x++){ n[(size_t)z*nr+x]=height((float)x/(nr-1)*sx_,(float)z/(nr-1)*sz_); }
  h_.swap(n); res_=nr; markAll(); return true; }

Rect Terrain::applyBrush(float x,float z,const Brush& b){
  Rect out; if(!valid()||!fin(x)||!fin(z)||!fin(b.radius)||b.radius<=0||!fin(b.strength)||!fin(b.falloff)||!fin(b.target)) return out;
  const float r=std::min(b.radius,1e5f); const float ex=cellX(),ez=cellZ();
  int x0=std::max(0,(int)std::floor((x-r)/ex)), x1=std::min(res_-1,(int)std::ceil((x+r)/ex)), z0=std::max(0,(int)std::floor((z-r)/ez)), z1=std::min(res_-1,(int)std::ceil((z+r)/ez));
  if(x0>x1||z0>z1) return out; if((int64_t)(x1-x0+1)*(z1-z0+1)>4200000) return out;
  std::vector<float> src; if(b.mode==BrushMode::Smooth){ src.reserve((size_t)(x1-x0+1)*(z1-z0+1)); }
  auto H=[&](int a,int c){ return h_[(size_t)std::max(0,std::min(res_-1,c))*res_+std::max(0,std::min(res_-1,a))]; };
  std::vector<float> smoothed; if(b.mode==BrushMode::Smooth){ smoothed.resize((size_t)(x1-x0+1)*(z1-z0+1)); for(int j=z0;j<=z1;j++) for(int i=x0;i<=x1;i++){ float s=0; for(int dj=-1;dj<=1;dj++) for(int di=-1;di<=1;di++) s+=H(i+di,j+dj); smoothed[(size_t)(j-z0)*(x1-x0+1)+(i-x0)]=s/9.f; } }
  for(int j=z0;j<=z1;j++) for(int i=x0;i<=x1;i++){
    float dx=i*ex-x, dz=j*ez-z; float w=brushWeight(std::sqrt(dx*dx+dz*dz),r,b.falloff); if(w<=0) continue; float& h=h_[(size_t)j*res_+i]; float old=h;
    switch(b.mode){
      case BrushMode::Raise: h+=b.strength*w; break; case BrushMode::Lower: h-=b.strength*w; break;
      case BrushMode::Smooth: { float a=std::max(0.f,std::min(1.f,b.strength))*w; h+=(smoothed[(size_t)(j-z0)*(x1-x0+1)+(i-x0)]-h)*a; break; }
      case BrushMode::Flatten: case BrushMode::SetHeight: { float a=std::max(0.f,std::min(1.f,b.mode==BrushMode::Flatten?b.strength:b.strength))*w; h+=(b.target-h)*a; break; }
      case BrushMode::Noise: { float s=std::sin(i*12.9898f+j*78.233f)*43758.5453f; s=(s-std::floor(s))*2-1; h+=s*b.strength*w; break; } }
    h=clampH(h); if(h!=old) out.add(i,j); }
  if(!out.empty()){ dirtyH_.add(out); touch(); } return out; }

void Terrain::normalizeTexel(size_t t){ int sum=0; for(auto& p:w_) sum+=p[t]; if(sum==255) return; if(sum==0){ w_[0][t]=255; return; }
  int acc=0,best=0; size_t bi=0; for(size_t l=0;l<w_.size();l++){ int v=(int)std::lround((float)w_[l][t]*255.f/(float)sum); w_[l][t]=(uint8_t)v; acc+=v; if(v>best){ best=v; bi=l; } } w_[bi][t]=(uint8_t)std::max(0,std::min(255,(int)w_[bi][t]+(255-acc))); }
bool Terrain::addLayer(const TerrainLayer& l,std::string* err){ if((int)layers_.size()>=kMaxLayers){ if(err)*err="at most "+std::to_string(kMaxLayers)+" layers"; return false; } if(!valid()){ if(err)*err="terrain not created"; return false; }
  TerrainLayer c=l; c.tileSize=fin(c.tileSize)?std::max(.1f,std::min(1000.f,c.tileSize)):4.f; layers_.push_back(c); w_.emplace_back((size_t)splat_*splat_,0); dirtyS_=Rect{0,0,splat_-1,splat_-1}; touch(); return true; }
bool Terrain::setLayer(int i,const TerrainLayer& l){ if(i<0||i>=(int)layers_.size()) return false; TerrainLayer c=l; c.tileSize=fin(c.tileSize)?std::max(.1f,std::min(1000.f,c.tileSize)):4.f; c.roughness=fin(c.roughness)?std::max(0.f,std::min(1.f,c.roughness)):.9f; c.metallic=fin(c.metallic)?std::max(0.f,std::min(1.f,c.metallic)):0.f;
  for(int k=0;k<3;k++){ float& v=(&c.color.x)[k]; v=fin(v)?std::max(0.f,std::min(1.f,v)):.5f; } layers_[(size_t)i]=c; dirtyS_=Rect{0,0,splat_-1,splat_-1}; touch(); return true; }
bool Terrain::removeLayer(int i,std::string* err){ if(layers_.size()<=1){ if(err)*err="a terrain needs at least one layer"; return false; } if(i<0||i>=(int)layers_.size()){ if(err)*err="no such layer"; return false; }
  const size_t into=i==0?1:0; for(size_t t=0;t<w_[0].size();t++){ w_[into][t]=(uint8_t)std::min(255,(int)w_[into][t]+(int)w_[(size_t)i][t]); }
  layers_.erase(layers_.begin()+i); w_.erase(w_.begin()+i); for(size_t t=0;t<w_[0].size();t++) normalizeTexel(t); dirtyS_=Rect{0,0,splat_-1,splat_-1}; touch(); return true; }
float Terrain::weight(int l,float x,float z)const{ if(!valid()||l<0||l>=(int)w_.size()||!fin(x)||!fin(z)) return 0.f; float fx=std::max(0.f,std::min((float)(splat_-1),x/sx_*splat_-.5f)), fz=std::max(0.f,std::min((float)(splat_-1),z/sz_*splat_-.5f));
  int ix=std::min(splat_-2,(int)fx), iz=std::min(splat_-2,(int)fz); float tx=fx-ix,tz=fz-iz; auto W=[&](int a,int b){ return (float)w_[(size_t)l][(size_t)b*splat_+a]; };
  return ((W(ix,iz)*(1-tx)+W(ix+1,iz)*tx)*(1-tz)+(W(ix,iz+1)*(1-tx)+W(ix+1,iz+1)*tx)*tz)/255.f; }
Rect Terrain::paint(float x,float z,int layer,float radius,float strength,float falloff){
  Rect out; if(!valid()||layer<0||layer>=(int)layers_.size()||!fin(x)||!fin(z)||!fin(radius)||radius<=0||!fin(strength)||!fin(falloff)) return out;
  const float tx=sx_/splat_, tz=sz_/splat_, r=std::min(radius,1e5f);
  int i0=std::max(0,(int)std::floor((x-r)/tx)), i1=std::min(splat_-1,(int)std::ceil((x+r)/tx)), j0=std::max(0,(int)std::floor((z-r)/tz)), j1=std::min(splat_-1,(int)std::ceil((z+r)/tz)); if(i0>i1||j0>j1) return out;
  const float st=std::max(0.f,std::min(1.f,strength));
  for(int j=j0;j<=j1;j++) for(int i=i0;i<=i1;i++){ float dx=(i+.5f)*tx-x, dz=(j+.5f)*tz-z; float a=brushWeight(std::sqrt(dx*dx+dz*dz),r,falloff)*st; if(a<=0) continue; size_t t=(size_t)j*splat_+i;
    float cur=w_[(size_t)layer][t]; float target=cur+(255.f-cur)*a; float others=255.f-cur; float scale=others>1e-3f?(255.f-target)/others:0.f; bool changed=false;
    for(size_t l=0;l<w_.size();l++){ if((int)l==layer) continue; uint8_t o=w_[l][t]; uint8_t n=(uint8_t)std::lround(o*scale); if(n!=o){ w_[l][t]=n; changed=true; } }
    uint8_t nl=(uint8_t)std::lround(target); if(nl!=w_[(size_t)layer][t]){ w_[(size_t)layer][t]=nl; changed=true; } normalizeTexel(t); if(changed) out.add(i,j); }
  if(!out.empty()){ dirtyS_.add(out); touch(); } return out; }
Rect Terrain::fillLayer(int layer){ Rect out; if(!valid()||layer<0||layer>=(int)layers_.size()) return out; for(size_t l=0;l<w_.size();l++) std::fill(w_[l].begin(),w_[l].end(),(uint8_t)((int)l==layer?255:0)); out=Rect{0,0,splat_-1,splat_-1}; dirtyS_.add(out); touch(); return out; }
Rect Terrain::paintByRules(int layer,float minS,float maxS,float minH,float maxH,float strength){
  Rect out; if(!valid()||layer<0||layer>=(int)layers_.size()||!fin(minS)||!fin(maxS)||!fin(minH)||!fin(maxH)||!fin(strength)) return out; const float st=std::max(0.f,std::min(1.f,strength));
  for(int j=0;j<splat_;j++) for(int i=0;i<splat_;i++){ float x=(i+.5f)/splat_*sx_, z=(j+.5f)/splat_*sz_; float h=height(x,z), s=slopeDeg(x,z); if(h<minH||h>maxH||s<minS||s>maxS) continue; size_t t=(size_t)j*splat_+i;
    float cur=w_[(size_t)layer][t]; float target=cur+(255.f-cur)*st; float others=255.f-cur; float scale=others>1e-3f?(255.f-target)/others:0.f; bool ch=false;
    for(size_t l=0;l<w_.size();l++){ if((int)l==layer) continue; uint8_t o=w_[l][t], n=(uint8_t)std::lround(o*scale); if(n!=o){ w_[l][t]=n; ch=true; } } uint8_t nl=(uint8_t)std::lround(target); if(nl!=w_[(size_t)layer][t]){ w_[(size_t)layer][t]=nl; ch=true; } normalizeTexel(t); if(ch) out.add(i,j); }
  if(!out.empty()){ dirtyS_.add(out); touch(); } return out; }

Patch Terrain::capture(const Rect& hr,const Rect& sr)const{
  Patch p; p.layers=(int)layers_.size(); if(valid()&&!hr.empty()){ p.hr=Rect{std::max(0,hr.x0),std::max(0,hr.z0),std::min(res_-1,hr.x1),std::min(res_-1,hr.z1)}; for(int z=p.hr.z0;z<=p.hr.z1;z++) for(int x=p.hr.x0;x<=p.hr.x1;x++) p.heights.push_back(h_[(size_t)z*res_+x]); }
  if(valid()&&!sr.empty()){ p.sr=Rect{std::max(0,sr.x0),std::max(0,sr.z0),std::min(splat_-1,sr.x1),std::min(splat_-1,sr.z1)}; for(size_t l=0;l<w_.size();l++) for(int z=p.sr.z0;z<=p.sr.z1;z++) for(int x=p.sr.x0;x<=p.sr.x1;x++) p.weights.push_back(w_[l][(size_t)z*splat_+x]); } return p; }
void Terrain::apply(const Patch& p){
  if(!valid()) return; if(!p.hr.empty()&&p.hr.x0>=0&&p.hr.z0>=0&&p.hr.x1<res_&&p.hr.z1<res_&&p.heights.size()==(size_t)(p.hr.x1-p.hr.x0+1)*(p.hr.z1-p.hr.z0+1)){ size_t k=0; for(int z=p.hr.z0;z<=p.hr.z1;z++) for(int x=p.hr.x0;x<=p.hr.x1;x++) h_[(size_t)z*res_+x]=clampH(p.heights[k++]); dirtyH_.add(p.hr); }
  if(!p.sr.empty()&&p.layers==(int)layers_.size()&&p.sr.x0>=0&&p.sr.z0>=0&&p.sr.x1<splat_&&p.sr.z1<splat_&&p.weights.size()==(size_t)p.layers*(p.sr.x1-p.sr.x0+1)*(p.sr.z1-p.sr.z0+1)){ size_t k=0; for(size_t l=0;l<w_.size();l++) for(int z=p.sr.z0;z<=p.sr.z1;z++) for(int x=p.sr.x0;x<=p.sr.x1;x++) w_[l][(size_t)z*splat_+x]=p.weights[k++]; dirtyS_.add(p.sr); }
  touch(); }

bool Terrain::raycast(const Ray& r,float maxDist,Vec3& hit,float* dist)const{
  if(!valid()||!fin(maxDist)||maxDist<=0||!fin(r.origin.x)||!fin(r.origin.y)||!fin(r.origin.z)||!fin(r.dir.x)||!fin(r.dir.y)||!fin(r.dir.z)) return false; Vec3 d=normalize(r.dir); if(length(d)<.5f) return false;
  AABB b=bounds(); b.min.y-=.001f; b.max.y+=.001f; float t0=0,t1=maxDist; { float t; if(rayAABB(Ray{r.origin,d},b,t,maxDist)) t0=std::max(0.f,t); else { bool in=r.origin.x>=b.min.x&&r.origin.x<=b.max.x&&r.origin.y>=b.min.y&&r.origin.y<=b.max.y&&r.origin.z>=b.min.z&&r.origin.z<=b.max.z; if(!in) return false; } }
  const float step=std::max(.05f,std::min(cellX(),cellZ())*.5f); auto above=[&](float t){ Vec3 p=r.origin+d*t; return p.y-height(p.x,p.z); };
  float prev=t0, pv=above(prev); if(pv<0&&contains(r.origin.x+d.x*prev,r.origin.z+d.z*prev)){ hit=r.origin+d*prev; if(dist)*dist=prev; return true; }   // starts under the surface
  for(float t=t0+step;;t+=step){ float tt=std::min(t,t1); Vec3 p=r.origin+d*tt; float v=above(tt);
    if(contains(p.x,p.z)&&v<=0&&pv>0){ float a=prev,c=tt; for(int i=0;i<24;i++){ float m=.5f*(a+c); if(above(m)>0) a=m; else c=m; } float th=.5f*(a+c); hit=r.origin+d*th; if(dist)*dist=th; return true; }
    prev=tt; pv=v; if(tt>=t1) break; if(p.x<-1e-3f&&d.x<=0) break; if(p.z<-1e-3f&&d.z<=0) break; if(p.x>sx_+1e-3f&&d.x>=0) break; if(p.z>sz_+1e-3f&&d.z>=0) break; }
  return false; }
size_t Terrain::memoryBytes()const{ size_t n=h_.size()*4; for(auto& p:w_) n+=p.size(); return n; }

std::vector<uint8_t> Terrain::toBytes()const{
  std::vector<uint8_t> o; o.insert(o.end(),{'N','X','T','R'}); wr32(o,1); wr32(o,(uint32_t)res_); wr32(o,(uint32_t)splat_); wrf(o,sx_); wrf(o,sz_); wr32(o,(uint32_t)layers_.size());
  Json arr=Json::array(); for(auto& l:layers_){ Json j=Json::object(); j.set("name",l.name); j.set("texture",l.texture); Json c=Json::array(); c.push(l.color.x); c.push(l.color.y); c.push(l.color.z); j.set("color",c); j.set("tileSize",l.tileSize); j.set("roughness",l.roughness); j.set("metallic",l.metallic); arr.push(j); }
  std::string js=arr.dump(); wr32(o,(uint32_t)js.size()); o.insert(o.end(),js.begin(),js.end());
  for(float h:h_) wrf(o,h); for(auto& p:w_) o.insert(o.end(),p.begin(),p.end()); wr32(o,crc32(o.data(),o.size())); return o; }
bool Terrain::fromBytes(const uint8_t* d,size_t n,std::string* err){
  auto bad=[&](const char* m){ if(err)*err=m; return false; };
  if(!d||n<40||std::memcmp(d,"NXTR",4)!=0) return bad("not a NEXUS terrain file"); size_t p=4; uint32_t ver,res,spl,nl,jl; float sx,sz; uint32_t u;
  if(!rd32(d,n,p,ver)||ver!=1) return bad("unsupported terrain file version");
  if(!rd32(d,n,p,res)||!rd32(d,n,p,spl)) return bad("truncated header"); if(!rd32(d,n,p,u)) return bad("truncated header"); std::memcpy(&sx,&u,4); if(!rd32(d,n,p,u)) return bad("truncated header"); std::memcpy(&sz,&u,4);
  if(!rd32(d,n,p,nl)||!rd32(d,n,p,jl)) return bad("truncated header");
  if(res<(uint32_t)kMinResolution||res>(uint32_t)kMaxResolution||spl<(uint32_t)kMinSplat||spl>(uint32_t)kMaxSplat) return bad("resolution out of range"); if(!fin(sx)||!fin(sz)||sx<=0||sz<=0||sx>1e6f||sz>1e6f) return bad("invalid size");
  if(nl<1||nl>(uint32_t)kMaxLayers) return bad("invalid layer count"); if(jl>(1u<<20)||p+jl>n) return bad("invalid layer table");
  const uint64_t hb=(uint64_t)res*res*4, sb=(uint64_t)nl*spl*spl; if((uint64_t)p+jl+hb+sb+4!=n) return bad("file size does not match its header");
  { uint32_t want; size_t q=n-4; rd32(d,n,q,want); if(crc32(d,n-4)!=want) return bad("checksum mismatch (corrupt file)"); }
  Json arr; std::string js((const char*)d+p,jl); std::string perr; if(!Json::parse(js,arr,&perr)||!arr.isArray()||arr.size()!=nl) return bad("invalid layer table"); p+=jl;
  std::vector<TerrainLayer> L; for(size_t i=0;i<nl;i++){ const Json& j=arr.at(i); if(!j.isObject()) return bad("invalid layer"); TerrainLayer l; l.name=j["name"].isString()?j["name"].asString().substr(0,64):"Layer"; l.texture=j["texture"].isString()?j["texture"].asString().substr(0,512):"";
    const Json& c=j["color"]; if(c.isArray()&&c.size()==3) for(int k=0;k<3;k++) if(c.at(k).isNumber()) (&l.color.x)[k]=std::max(0.f,std::min(1.f,c.at(k).asFloat()));
    if(j["tileSize"].isNumber()&&fin(j["tileSize"].asFloat())) l.tileSize=std::max(.1f,std::min(1000.f,j["tileSize"].asFloat())); if(j["roughness"].isNumber()&&fin(j["roughness"].asFloat())) l.roughness=std::max(0.f,std::min(1.f,j["roughness"].asFloat())); if(j["metallic"].isNumber()&&fin(j["metallic"].asFloat())) l.metallic=std::max(0.f,std::min(1.f,j["metallic"].asFloat())); L.push_back(l); }
  Terrain t; t.res_=(int)res; t.splat_=(int)spl; t.sx_=sx; t.sz_=sz; t.h_.resize((size_t)res*res); for(size_t i=0;i<t.h_.size();i++){ uint32_t b; rd32(d,n,p,b); float f; std::memcpy(&f,&b,4); t.h_[i]=clampH(f); }
  t.layers_=L; t.w_.assign(nl,std::vector<uint8_t>((size_t)spl*spl)); for(size_t l=0;l<nl;l++){ std::memcpy(t.w_[l].data(),d+p,(size_t)spl*spl); p+=(size_t)spl*spl; } for(size_t k=0;k<(size_t)spl*spl;k++) t.normalizeTexel(k);
  t.version_=version_+1; t.markAll(); *this=std::move(t); return true; }
bool Terrain::save(const std::string& path,std::string* err)const{
  if(!valid()){ if(err)*err="terrain not created"; return false; } std::vector<uint8_t> b=toBytes(); std::error_code ec; std::filesystem::path fp(path); if(fp.has_parent_path()) std::filesystem::create_directories(fp.parent_path(),ec);
  std::string tmp=path+".tmp"; { std::ofstream f(tmp,std::ios::binary|std::ios::trunc); if(!f){ if(err)*err="cannot write "+tmp; return false; } f.write((const char*)b.data(),(std::streamsize)b.size()); if(!f.good()){ if(err)*err="write failed: "+tmp; std::filesystem::remove(tmp,ec); return false; } }
  std::filesystem::rename(tmp,path,ec); if(ec){ if(err)*err="cannot replace "+path+": "+ec.message(); std::filesystem::remove(tmp,ec); return false; } return true; }
bool Terrain::load(const std::string& path,std::string* err){ std::vector<uint8_t> b; if(!readWholeFile(path,b,err)) return false; if(b.size()>(size_t)600<<20){ if(err)*err="file too large"; return false; } return fromBytes(b.data(),b.size(),err); }
}
