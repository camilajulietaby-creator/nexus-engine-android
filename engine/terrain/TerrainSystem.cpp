#include "TerrainSystem.h"
#include "../physics/ScenePhysics.h"
#include "../assets/Image.h"
#include "../core/FileIO.h"
#include "../core/Log.h"
#include <algorithm>
#include <chrono>
#include <cmath>
namespace nx::terrain {
namespace {
float srgbToLin(uint8_t v){ static float lut[256]; static bool init=false; if(!init){ for(int i=0;i<256;i++){ float c=i/255.f; lut[i]=c<=.04045f?c/12.92f:std::pow((c+.055f)/1.055f,2.4f); } init=true; } return lut[v]; }
uint8_t linToSrgb(float l){ l=std::max(0.f,std::min(1.f,l)); float c=l<=.0031308f?l*12.92f:1.055f*std::pow(l,1.f/2.4f)-.055f; return (uint8_t)std::lround(std::max(0.f,std::min(1.f,c))*255.f); }
std::string lower(std::string s){ for(auto& c:s) c=(char)std::tolower((unsigned char)c); return s; }
}
bool TerrainSystem::NavSrc::ground(float x,float z,float yTop,float yBottom,float& y,Vec3& n)const{
  bool any=false; float best=-1e30f; Vec3 bn{0,1,0};
  for(auto& kv:s->inst_){ const Inst& I=kv.second; if(!I.loaded||!I.data.valid()) continue; Vec3 l; Mat4 W=const_cast<World&>(s->w_).worldMatrix(kv.first); bool ok=false; Mat4 inv=W.inverse(&ok); if(!ok) continue; Vec3 p=inv.transformPoint({x,0,z}); Vec3 q=inv.transformPoint({x,1,z}); (void)l; (void)q;
    // general transform: find local (lx,lz) whose world xz equals (x,z) assuming yaw-only / scale / translation: use the inverse of the world matrix at y=0 (exact when the terrain is not tilted)
    if(!I.data.contains(p.x,p.z)) continue; float h=I.data.height(p.x,p.z); Vec3 wp=W.transformPoint({p.x,h,p.z}); if(wp.y>yTop||wp.y<yBottom) continue;
    if(wp.y>best){ best=wp.y; Vec3 ln=I.data.normal(p.x,p.z); Vec3 o=W.transformPoint({0,0,0}); bn=normalize(W.transformPoint(ln)-o); any=true; } }
  if(any){ y=best; n=bn; } return any; }
TerrainSystem::TerrainSystem(World& w):w_(w){ navSrc_.s=this; }
TerrainSystem::~TerrainSystem(){ reset(); }
TerrainSystem::Inst* TerrainSystem::inst(ObjectId id){ auto it=inst_.find(id); return it==inst_.end()?nullptr:&it->second; }
const TerrainSystem::Inst* TerrainSystem::inst(ObjectId id)const{ auto it=inst_.find(id); return it==inst_.end()?nullptr:&it->second; }
Terrain* TerrainSystem::terrain(ObjectId id){ Inst* I=inst(id); return I&&I->data.valid()?&I->data:nullptr; }
uint64_t TerrainSystem::colliderVersion(ObjectId id)const{ const Terrain* t=terrain(id); return t?t->version():0; }
std::shared_ptr<const phys::TriMesh> TerrainSystem::collisionMesh(ObjectId id,int maxCells,std::string* err){
  const Terrain* t=terrain(id); if(!t){ if(err)*err="the object has no loaded terrain data"; return nullptr; }
  const int res=t->resolution(); maxCells=std::max(1,std::min(512,maxCells)); const int cells=res-1; if(cells<1){ if(err)*err="terrain too small"; return nullptr; }
  const int step=std::max(1,(cells+maxCells-1)/maxCells); const int nx=(cells+step-1)/step, nz=nx;   // square grids (resolution is square)
  const float cx=t->cellX(), cz=t->cellZ(); std::vector<Vec3> v; v.reserve((size_t)(nx+1)*(nz+1)); auto gx=[&](int i){ return std::min(i*step,cells); };
  for(int j=0;j<=nz;j++) for(int i=0;i<=nx;i++){ float x=gx(i)*cx, z=gx(j)*cz; v.push_back({x,t->height(x,z),z}); }
  std::vector<uint32_t> idx; idx.reserve((size_t)nx*nz*6);
  for(int j=0;j<nz;j++) for(int i=0;i<nx;i++){ uint32_t a=(uint32_t)(j*(nx+1)+i), b=a+1, c=a+(uint32_t)(nx+1), d=c+1; idx.insert(idx.end(),{a,c,b,b,c,d}); }   // counter-clockwise seen from +Y
  return phys::TriMesh::build(v,idx,err,0.f); }
void TerrainSystem::bindPhysics(phys::ScenePhysics* p){
  if(!p) return; p->terrainVersion=[this](const Object& o){ return colliderVersion(o.id); };
  p->terrainMesh=[this](const Object& o,std::string* e){ return collisionMesh(o.id,128,e); }; }
const Terrain* TerrainSystem::terrain(ObjectId id)const{ const Inst* I=inst(id); return I&&I->data.valid()?&I->data:nullptr; }
void TerrainSystem::report(const std::string& key,const std::string& msg){ if(reported_.insert(key).second){ issues_.push_back(msg); logWarn("terrain",msg); } }
const Image* TerrainSystem::layerImage(const std::string& path){
  if(path.empty()) return nullptr; auto it=images_.find(path); if(it!=images_.end()) return it->second.get();
  auto img=std::make_shared<Image>(); std::string err; if(!loadImageFile(w_.resolve(path),*img,&err)||img->empty()||img->width<1||img->height<1){ report("img:"+path,"terrain layer texture '"+path+"': "+err+" (using the layer colour)"); images_[path]=nullptr; return nullptr; }
  while(img->width>256||img->height>256){ Image h; h.width=std::max(1u,img->width/2); h.height=std::max(1u,img->height/2); h.pixels.resize((size_t)h.width*h.height*4);   // keep layer images small (bake cost, memory)
    for(uint32_t y=0;y<h.height;y++) for(uint32_t x=0;x<h.width;x++) for(int c=0;c<4;c++){ uint32_t sx=std::min(img->width-1,x*2), sy=std::min(img->height-1,y*2); h.pixels[((size_t)y*h.width+x)*4+c]=img->pixels[((size_t)sy*img->width+sx)*4+c]; } *img=std::move(h); }
  images_[path]=img; return img.get(); }

void TerrainSystem::unloadChunk(Inst&,Chunk& c){
  if(c.ent.valid()&&w_.scene().alive(c.ent)){ w_.renderer().removeDrawablesFor(c.ent); w_.scene().destroy(c.ent); }
  if(c.mesh.vb.valid()) w_.renderer().releaseMesh(c.mesh); if(c.mat.valid()){ w_.renderer().materials().destroy(c.mat); c.mat={}; } if(c.tex.valid()){ w_.renderer().textures().release(c.tex); c.tex={}; } for(TextureId& t:c.lt) if(t.valid()){ w_.renderer().textures().release(t); t={}; }
  gc_=true; c.ent=Entity{}; c.mesh=GpuMesh{}; c.resident=false; c.lod=-1; c.meshDirty=c.bakeDirty=true; }
void TerrainSystem::unloadAll(ObjectId,Inst& I,bool keepData){
  for(Chunk& c:I.chunks) unloadChunk(I,c); I.chunks.clear(); I.ncx=I.ncz=0; if(I.baseMat.valid()){ w_.renderer().materials().destroy(I.baseMat); I.baseMat={}; }
  if(!keepData){ I.data=Terrain{}; I.loaded=false; } w_.renderer().removeDeadDrawables(w_.scene()); w_.renderer().textures().collectGarbage(); }
void TerrainSystem::reset(){ for(auto& kv:inst_) unloadAll(kv.first,kv.second,false); inst_.clear(); images_.clear(); stats_=TerrainStats{}; }

bool TerrainSystem::create(ObjectId id,int res,float sx,float sz,const GenParams* gen,std::string* err){
  Object* o=w_.find(id); if(!o){ if(err)*err="no such object"; return false; } Terrain t; if(!t.create(res,sx,sz,256,err)) return false; if(gen) t.generate(*gen);
  if(!o->terrain){ o->terrain=TerrainC{}; } Inst& I=inst_[id]; unloadAll(id,I,false); I.data=std::move(t); I.loaded=true; I.failed=false; I.loadedAsset=o->terrain->asset; I.applied=*o->terrain; w_.touch(); return true; }
bool TerrainSystem::save(ObjectId id,std::string* err){ Object* o=w_.find(id); Inst* I=inst(id); if(!o||!o->terrain||!I||!I->data.valid()){ if(err)*err="no terrain on the object"; return false; }
  if(o->terrain->asset.empty()){ if(err)*err="set the terrain asset path first"; return false; } bool ok=I->data.save(w_.resolve(o->terrain->asset),err); if(ok) I->loadedAsset=o->terrain->asset; return ok; }
bool TerrainSystem::reload(ObjectId id,std::string* err){ Object* o=w_.find(id); if(!o||!o->terrain){ if(err)*err="no terrain on the object"; return false; } Inst& I=inst_[id]; Terrain t; if(!t.load(w_.resolve(o->terrain->asset),err)) return false; unloadAll(id,I,true); I.data=std::move(t); I.loaded=true; I.failed=false; I.loadedAsset=o->terrain->asset; return true; }
bool TerrainSystem::importHeightmap(ObjectId id,const std::string& path,float minH,float maxH,std::string* err){
  Terrain* t=terrain(id); if(!t){ if(err)*err="no terrain on the object"; return false; } std::string ext=lower(std::filesystem::path(path).extension().string());
  if(ext==".png"||ext==".jpg"||ext==".jpeg") return t->importImageFile(w_.resolve(path),minH,maxH,err);
  std::vector<uint8_t> b; if(!readWholeFile(w_.resolve(path),b,err)) return false; int n=(int)std::lround(std::sqrt((double)b.size()/2.0)); if((size_t)n*n*2!=b.size()||n<2){ if(err)*err="raw heightmaps must be square 16 bit little endian"; return false; }
  return t->importRaw16(b.data(),b.size(),n,n,true,minH,maxH,err); }
bool TerrainSystem::toLocal(const Inst&,ObjectId id,Vec3 wp,Vec3& l)const{ Mat4 W=const_cast<World&>(w_).worldMatrix(id); bool ok=false; Mat4 inv=W.inverse(&ok); if(!ok) return false; l=inv.transformPoint(wp); return true; }
bool TerrainSystem::heightAt(ObjectId id,float wx,float wz,float& wy)const{ const Inst* I=inst(id); if(!I||!I->data.valid()||!std::isfinite(wx)||!std::isfinite(wz)) return false; Vec3 l; if(!toLocal(*I,id,{wx,0,wz},l)||!I->data.contains(l.x,l.z)) return false;
  Mat4 W=const_cast<World&>(w_).worldMatrix(id); wy=W.transformPoint({l.x,I->data.height(l.x,l.z),l.z}).y; return true; }
bool TerrainSystem::normalAt(ObjectId id,float wx,float wz,Vec3& n)const{ const Inst* I=inst(id); if(!I||!I->data.valid()) return false; Vec3 l; if(!toLocal(*I,id,{wx,0,wz},l)||!I->data.contains(l.x,l.z)) return false; Mat4 W=const_cast<World&>(w_).worldMatrix(id); Vec3 o=W.transformPoint({0,0,0}); n=normalize(W.transformPoint(I->data.normal(l.x,l.z))-o); return true; }
bool TerrainSystem::raycast(ObjectId id,const Ray& r,float maxDist,Vec3& hit)const{ const Inst* I=inst(id); if(!I||!I->data.valid()) return false; Mat4 W=const_cast<World&>(w_).worldMatrix(id); bool ok=false; Mat4 inv=W.inverse(&ok); if(!ok) return false;
  Vec3 o=inv.transformPoint(r.origin); Vec3 d=inv.transformPoint(r.origin+r.dir)-o; float sc=length(d); if(sc<1e-9f) return false; Vec3 lh; if(!I->data.raycast(Ray{o,d},maxDist*sc,lh)) return false; hit=W.transformPoint(lh); return true; }
bool TerrainSystem::heightAny(float wx,float wz,float& wy,Vec3* n)const{ bool any=false; float best=-1e30f; ObjectId bid=0; for(auto& kv:inst_){ float y; if(heightAt(kv.first,wx,wz,y)&&y>best){ best=y; bid=kv.first; any=true; } } if(any){ wy=best; if(n&&!normalAt(bid,wx,wz,*n)) *n=Vec3{0,1,0}; } return any; }
GroundSampler TerrainSystem::sampler()const{ GroundSampler g; for(auto& kv:inst_){ const Inst& I=kv.second; if(!I.loaded||!I.data.valid()) continue; Mat4 W=const_cast<World&>(w_).worldMatrix(kv.first); bool ok=false; Mat4 inv=W.inverse(&ok); if(!ok) continue; g.e_.push_back({&I.data,W,inv,W.transformPoint({0,0,0})}); } return g; }
bool GroundSampler::sample(float wx,float wz,float& wy,Vec3* n,int layer,float* wt)const{
  if(!std::isfinite(wx)||!std::isfinite(wz)) return false; bool any=false; float best=-1e30f;
  for(const E& e:e_){ Vec3 l=e.inv.transformPoint({wx,0,wz}); if(!e.t->contains(l.x,l.z)) continue; Vec3 p=e.W.transformPoint({l.x,e.t->height(l.x,l.z),l.z}); if(p.y<=best) continue; best=p.y; any=true; wy=p.y;
    if(n) *n=normalize(e.W.transformPoint(e.t->normal(l.x,l.z))-e.origin);
    if(wt) *wt=(layer>=0&&layer<(int)e.t->layers().size())?e.t->weight(layer,l.x,l.z):(layer<0?1.f:0.f); }
  return any; }
bool TerrainSystem::sampleAny(float wx,float wz,float& wy,Vec3* n,int layer,float* wt)const{ return sampler().sample(wx,wz,wy,n,layer,wt); }
bool TerrainSystem::raycastAll(const Ray& r,float maxDist,ObjectId& which,Vec3& hit)const{ bool any=false; float best=1e30f; for(auto& kv:inst_){ Vec3 h; if(raycast(kv.first,r,maxDist,h)){ float d=length(h-r.origin); if(d<best){ best=d; hit=h; which=kv.first; any=true; } } } return any; }
Rect TerrainSystem::brush(ObjectId id,Vec3 wp,const Brush& b){ Inst* I=inst(id); if(!I||!I->data.valid()) return Rect{}; Vec3 l; if(!toLocal(*I,id,wp,l)) return Rect{}; Brush lb=b;
  if(b.mode==BrushMode::Flatten||b.mode==BrushMode::SetHeight){ Mat4 W=w_.worldMatrix(id); bool ok=false; Mat4 inv=W.inverse(&ok); if(ok&&std::isfinite(b.target)) lb.target=inv.transformPoint({wp.x,b.target,wp.z}).y; } return I->data.applyBrush(l.x,l.z,lb); }
Rect TerrainSystem::paint(ObjectId id,Vec3 wp,int layer,float radius,float strength,float falloff){ Inst* I=inst(id); if(!I||!I->data.valid()) return Rect{}; Vec3 l; if(!toLocal(*I,id,wp,l)) return Rect{}; return I->data.paint(l.x,l.z,layer,radius,strength,falloff); }
std::vector<TerrainSystem::ChunkDebug> TerrainSystem::chunks(ObjectId id)const{ std::vector<ChunkDebug> o; const Inst* I=inst(id); if(!I) return o; for(int z=0;z<I->ncz;z++) for(int x=0;x<I->ncx;x++){ const Chunk& c=I->chunks[(size_t)z*I->ncx+x]; o.push_back({x,z,c.lod,c.resident,c.hidden}); } return o; }

void TerrainSystem::bakeSplat(ObjectId id,Inst& I,int cx,int cz,Chunk& c){
  const Object* o=w_.find(id); if(!o||!o->terrain) return; const Terrain& T=I.data; const int N=std::max(8,std::min(256,o->terrain->bakeResolution)), cc=o->terrain->chunkCells; const size_t L=std::min<size_t>(4,T.layers().size()); Renderer& R=w_.renderer();
  Image im; im.width=im.height=(uint32_t)N; im.pixels.assign((size_t)N*N*4,0); const float cw=cc*T.cellX(), cd=cc*T.cellZ(), x0=cx*cw, z0=cz*cd; double wsum[4]={}, rough=0, metal=0;
  for(int j=0;j<N;j++) for(int i=0;i<N;i++){ const float lx=x0+((float)i+.5f)/N*cw, lz=z0+((float)j+.5f)/N*cd; uint8_t* q=&im.pixels[((size_t)j*N+i)*4]; float tot=0, wl[4]={};
    for(size_t l=0;l<L;l++){ wl[l]=std::max(0.f,T.weight((int)l,lx,lz)); tot+=wl[l]; }
    if(tot<=1e-5f){ q[0]=255; wsum[0]+=1; continue; } for(size_t l=0;l<L;l++){ const float v=wl[l]/tot; q[l]=(uint8_t)std::lround(std::min(1.f,v)*255.f); wsum[l]+=v; } }
  double tot=0; for(size_t l=0;l<L;l++) tot+=wsum[l]; if(tot>0) for(size_t l=0;l<L;l++){ rough+=wsum[l]/tot*T.layers()[l].roughness; metal+=wsum[l]/tot*T.layers()[l].metallic; } else rough=.9;
  const std::string base="terrain/"+std::to_string(id)+"/"+std::to_string(cx)+"_"+std::to_string(cz);
  TextureId nt=R.textures().create(base+"#"+std::to_string(T.version())+"w",im,TextureUsage::Data);
  TextureId lt[4]; for(size_t l=0;l<4;l++){ const TerrainLayer& ly=T.layers()[std::min(l,L-1)]; const size_t li=std::min(l,L-1); const Image* img=layerImage(ly.texture);
    const std::string key="terrain/layer/"+std::to_string(id)+"/"+std::to_string(li)+"/"+ly.texture+"/"+std::to_string((int)(ly.color.x*255))+"_"+std::to_string((int)(ly.color.y*255))+"_"+std::to_string((int)(ly.color.z*255));
    lt[l]=img?R.textures().create(key,*img,TextureUsage::BaseColor):R.textures().createSolid(key,linToSrgb(ly.color.x*2.f),linToSrgb(ly.color.y*2.f),linToSrgb(ly.color.z*2.f),255,TextureUsage::BaseColor); }
  if(!c.mat.valid()) c.mat=R.materials().createInstance("TerrainChunk_"+std::to_string(id)+"_"+std::to_string(cx)+"_"+std::to_string(cz),I.baseMat);
  if(c.mat.valid()){ R.materials().setTexture(c.mat,TextureSlot::BaseColor,nt); R.materials().setTexture(c.mat,TextureSlot::Normal,lt[0]); R.materials().setTexture(c.mat,TextureSlot::Metallic,lt[1]);
    R.materials().setTexture(c.mat,TextureSlot::Roughness,lt[2]); R.materials().setTexture(c.mat,TextureSlot::AmbientOcclusion,lt[3]);
    const float tile=1.f/std::max(.01f,T.layers()[0].tileSize); const float tv[2]={tile,tile}; R.materials().setVector(c.mat,"UVTiling",tv,2);   // one tile size for all layers (layer 0's)
    R.materials().setScalar(c.mat,"Roughness",(float)rough); R.materials().setScalar(c.mat,"Metallic",(float)metal); }
  if(c.tex.valid()) R.textures().release(c.tex); c.tex=nt; for(int l=0;l<4;l++){ if(c.lt[l].valid()) R.textures().release(c.lt[l]); c.lt[l]=lt[l]; }
  gc_=true; c.bakeDirty=false; stats_.bakes++; }
void TerrainSystem::bake(ObjectId id,Inst& I,int cx,int cz,Chunk& c){
  if(I.splatApplied){ bakeSplat(id,I,cx,cz,c); return; }
  const Object* o=w_.find(id); if(!o||!o->terrain) return; const Terrain& T=I.data; const int N=std::max(8,std::min(256,o->terrain->bakeResolution)), cc=o->terrain->chunkCells; const size_t L=T.layers().size();
  std::vector<const Image*> imgs(L,nullptr); for(size_t l=0;l<L;l++) imgs[l]=layerImage(T.layers()[l].texture);
  Image im; im.width=im.height=(uint32_t)N; im.pixels.resize((size_t)N*N*4); const float cw=cc*T.cellX(), cd=cc*T.cellZ(), x0=cx*cw, z0=cz*cd; double wsum[kMaxLayers]={}; double rough=0,metal=0;
  for(int j=0;j<N;j++) for(int i=0;i<N;i++){
    const float lx=x0+((float)i+.5f)/N*cw, lz=z0+((float)j+.5f)/N*cd; float r=0,g=0,b=0;
    for(size_t l=0;l<L;l++){ const float wt=T.weight((int)l,lx,lz); if(wt<=1e-4f) continue; const TerrainLayer& ly=T.layers()[l]; float cr=ly.color.x,cg=ly.color.y,cb=ly.color.z;   // layer colour is linear; texture is sRGB * tint
      if(imgs[l]){ const Image& m=*imgs[l]; float u=lx/ly.tileSize, v=lz/ly.tileSize; u-=std::floor(u); v-=std::floor(v); uint32_t px=std::min(m.width-1,(uint32_t)(u*m.width)), py=std::min(m.height-1,(uint32_t)(v*m.height)); const uint8_t* p=&m.pixels[((size_t)py*m.width+px)*4];
        cr=srgbToLin(p[0])*ly.color.x*2.f; cg=srgbToLin(p[1])*ly.color.y*2.f; cb=srgbToLin(p[2])*ly.color.z*2.f; }                                                                // tint 0.5 = neutral
      r+=wt*cr; g+=wt*cg; b+=wt*cb; wsum[l]+=wt; }
    uint8_t* q=&im.pixels[((size_t)j*N+i)*4]; q[0]=linToSrgb(r); q[1]=linToSrgb(g); q[2]=linToSrgb(b); q[3]=255; }
  double tot=0; for(size_t l=0;l<L;l++) tot+=wsum[l]; if(tot>0) for(size_t l=0;l<L;l++){ rough+=wsum[l]/tot*T.layers()[l].roughness; metal+=wsum[l]/tot*T.layers()[l].metallic; } else rough=.9;
  Renderer& R=w_.renderer(); TextureId nt=R.textures().create("terrain/"+std::to_string(id)+"/"+std::to_string(cx)+"_"+std::to_string(cz)+"#"+std::to_string(T.version()),im,TextureUsage::BaseColor);
  if(!c.mat.valid()){ c.mat=R.materials().createInstance("TerrainChunk_"+std::to_string(id)+"_"+std::to_string(cx)+"_"+std::to_string(cz),I.baseMat); }
  if(nt.valid()&&c.mat.valid()){ R.materials().setTexture(c.mat,TextureSlot::BaseColor,nt); }
  if(c.mat.valid()){ R.materials().setScalar(c.mat,"Roughness",(float)rough); R.materials().setScalar(c.mat,"Metallic",(float)metal); }
  if(c.tex.valid()) R.textures().release(c.tex); c.tex=nt; gc_=true; c.bakeDirty=false; stats_.bakes++; }

void TerrainSystem::update(const Camera& cam){
  auto t0=std::chrono::steady_clock::now(); stats_.terrains=stats_.chunksTotal=stats_.chunksResident=stats_.chunksHidden=stats_.builds=stats_.bakes=stats_.triangles=stats_.meshBytes=stats_.textureBytes=stats_.dataBytes=0; for(auto& x:stats_.lod) x=0;
  // forget terrains whose object / component is gone
  for(auto it=inst_.begin();it!=inst_.end();){ const Object* o=w_.find(it->first); if(!o||!o->terrain){ unloadAll(it->first,it->second,false); it=inst_.erase(it); } else ++it; }
  w_.refreshTransforms(); Renderer& R=w_.renderer();
  for(ObjectId id:w_.allIds()){
    Object* o=w_.find(id); if(!o||!o->terrain) continue; const TerrainC& C=*o->terrain; Inst& I=inst_[id]; stats_.terrains++;
    // asset change / first load
    if(I.applied.asset!=C.asset||(!I.loaded&&!I.failed)){ if(I.applied.asset!=C.asset){ bool memory=I.loaded&&I.loadedAsset.empty(); if(!memory){ unloadAll(id,I,false); I.failed=false; } } I.applied.asset=C.asset;
      if(!I.loaded&&!C.asset.empty()){ std::string err; Terrain t; if(t.load(w_.resolve(C.asset),&err)){ I.data=std::move(t); I.loaded=true; I.loadedAsset=C.asset; } else { I.failed=true; report("load:"+C.asset,"terrain '"+C.asset+"': "+err); } } }
    if(!I.loaded||!I.data.valid()) continue;
    // chunk layout / settings changes rebuild everything
    if(I.applied.chunkCells!=C.chunkCells||I.applied.bakeResolution!=C.bakeResolution||I.applied.castShadows!=C.castShadows||I.applied.lodCount!=C.lodCount||I.splatApplied!=(splatShader&&I.data.layers().size()>=1&&I.data.layers().size()<=4)){ unloadAll(id,I,true); }
    I.splatApplied=splatShader&&I.data.layers().size()>=1&&I.data.layers().size()<=4;
    I.applied=C;
    const int cc=C.chunkCells; const int ncx=chunkCount(I.data.resolution(),cc), ncz=ncx; if(I.ncx!=ncx||I.chunks.empty()){ for(Chunk& c:I.chunks) unloadChunk(I,c); I.chunks.assign((size_t)ncx*ncz,Chunk{}); I.ncx=ncx; I.ncz=ncz; }
    if(!I.baseMat.valid()){ I.baseMat=R.materials().createMaterial("TerrainBase_"+std::to_string(id),BlendMode::Opaque,false,I.splatApplied?(uint32_t)kSwitchSplat:0u); if(I.baseMat.valid()){ R.materials().setScalar(I.baseMat,"Roughness",.9f); R.materials().setColor(I.baseMat,"BaseColor",1.f,1.f,1.f); } }
    // dirty regions -> chunks
    Rect dh=I.data.takeDirtyHeights(), ds=I.data.takeDirtySplat(); const float cellX=I.data.cellX(), cellZ=I.data.cellZ();
    auto markH=[&](const Rect& r){ if(r.empty()) return; int cx0=std::max(0,(r.x0-1)/cc), cx1=std::min(ncx-1,(r.x1+1)/cc), cz0=std::max(0,(r.z0-1)/cc), cz1=std::min(ncz-1,(r.z1+1)/cc); for(int z=cz0;z<=cz1;z++) for(int x=cx0;x<=cx1;x++) I.chunks[(size_t)z*ncx+x].meshDirty=true; };
    markH(dh);
    if(!ds.empty()){ const float sxm=I.data.sizeX()/I.data.splatResolution(), szm=I.data.sizeZ()/I.data.splatResolution(); int cx0=std::max(0,(int)std::floor(ds.x0*sxm/(cc*cellX))), cx1=std::min(ncx-1,(int)std::floor((ds.x1+1)*sxm/(cc*cellX))), cz0=std::max(0,(int)std::floor(ds.z0*szm/(cc*cellZ))), cz1=std::min(ncz-1,(int)std::floor((ds.z1+1)*szm/(cc*cellZ)));
      for(int z=cz0;z<=cz1;z++) for(int x=cx0;x<=cx1;x++) I.chunks[(size_t)z*ncx+x].bakeDirty=true; }
    if(!dh.empty()) for(Chunk& c:I.chunks) c.bakeDirty=c.bakeDirty||false;
    // camera in terrain space
    Mat4 W=w_.worldMatrix(id); bool okInv=false; Mat4 inv=W.inverse(&okInv); if(!okInv) continue; Vec3 cl=inv.transformPoint(cam.position); const float sc=std::max(1e-6f,length(inv.transformPoint({1,0,0})-inv.transformPoint({0,0,0})));  // local units per metre (x scale)
    const float dscale=std::max(.05f,distanceScale); const float drawLocal=C.drawDistance*sc*dscale, lodLocal=C.lodDistance*sc*dscale; const bool eff=w_.effectiveVisible(id); const int maxLod=std::max(0,std::min(C.lodCount-1,4));
    struct Want { int idx; float dist; }; std::vector<Want> pending;
    for(int cz=0;cz<ncz;cz++) for(int cx=0;cx<ncx;cx++){
      Chunk& c=I.chunks[(size_t)cz*ncx+cx]; if(!chunkHeightRange(I.data,cc,cx,cz,c.lo,c.hi)) continue; stats_.chunksTotal++;
      const float bx0=cx*cc*cellX, bx1=std::min(I.data.sizeX(),(cx+1)*cc*cellX), bz0=cz*cc*cellZ, bz1=std::min(I.data.sizeZ(),(cz+1)*cc*cellZ);
      const float dx=std::max(std::max(bx0-cl.x,0.f),cl.x-bx1), dz=std::max(std::max(bz0-cl.z,0.f),cl.z-bz1), dy=std::max(std::max(c.lo-cl.y,0.f),cl.y-c.hi); c.dist=std::sqrt(dx*dx+dz*dz+dy*dy);
      const bool want=c.dist<=drawLocal; const bool keep=c.dist<=drawLocal*1.15f;
      if(!want&&(!keep||!c.resident)){ if(c.resident) unloadChunk(I,c); continue; }
      if(!c.resident){ pending.push_back({cz*ncx+cx,c.dist}); continue; }
      // LOD with hysteresis
      int desired=0; { float d=c.dist/std::max(1e-3f,lodLocal); while(desired<maxLod&&d>=(float)(1<<desired)) desired++; }
      if(desired!=c.lod){ bool change=true; if(desired>c.lod) change=c.dist>=lodLocal*(float)(1<<(desired-1))*1.1f||desired>c.lod+1; else change=c.dist<=lodLocal*(float)(1<<desired)*.9f; if(change) { c.meshDirty=true; c.lod=desired; } }
      if(c.meshDirty||c.bakeDirty||!c.mesh.vb.valid()) pending.push_back({cz*ncx+cx,c.dist}); }
    std::sort(pending.begin(),pending.end(),[](const Want& a,const Want& b){ return a.dist<b.dist; }); int budget=std::max(1,C.maxBuildsPerFrame);
    for(const Want& wq:pending){ if(budget<=0) break; Chunk& c=I.chunks[(size_t)wq.idx]; const int cx=wq.idx%ncx, cz=wq.idx/ncx;
      if(!c.resident){ int d=0; float dd=c.dist/std::max(1e-3f,lodLocal); while(d<maxLod&&dd>=(float)(1<<d)) d++; c.lod=d; c.ent=w_.scene().create("terrain_"+std::to_string(cx)+"_"+std::to_string(cz),o->entity); Node& n=w_.scene().get(c.ent); n.position={cx*cc*cellX,0,cz*cc*cellZ}; c.resident=true; c.meshDirty=true; c.bakeDirty=true; }
      if(c.bakeDirty){ bake(id,I,cx,cz,c); }
      if(c.meshDirty||!c.mesh.vb.valid()){ MeshData m; if(buildChunkMesh(I.data,cc,cx,cz,c.lod,m)){ GpuMesh nm=R.uploadMesh(m); R.removeDrawablesFor(c.ent); if(c.mesh.vb.valid()) R.releaseMesh(c.mesh); c.mesh=nm; Drawable d; d.mesh=c.mesh; d.entity=c.ent; d.material=c.mat; d.castShadows=C.castShadows; d.visible=eff; R.add(d); stats_.builds++; } c.meshDirty=false; }
      else { R.forEachDrawable([&](Drawable& d){ if(d.entity.index==c.ent.index&&d.entity.gen==c.ent.gen) d.material=c.mat; }); }
      budget--; }
    // statistics + material refresh for freshly baked chunks that already had a drawable
    for(Chunk& c:I.chunks){ if(!c.resident) continue; stats_.chunksResident++; if(c.lod>=0&&c.lod<6) stats_.lod[c.lod]++; stats_.triangles+=chunkTriangleCount(cc,c.lod); if(c.mesh.vb.valid()) stats_.meshBytes+=c.mesh.indexCount*4+0; if(c.tex.valid()){ const TextureInfo* ti=R.textures().info(c.tex); if(ti) stats_.textureBytes+=ti->gpuBytes; } }
    stats_.dataBytes+=I.data.memoryBytes(); }
  if(gc_){ R.textures().collectGarbage(); gc_=false; }   // baked textures are unique per version: drop the unreferenced ones right away
  stats_.updateMs=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-t0).count(); }
}
