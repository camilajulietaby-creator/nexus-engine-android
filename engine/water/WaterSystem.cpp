#include "WaterSystem.h"
#include "../core/Log.h"
#include <algorithm>
#include <chrono>
#include <cmath>
namespace nx::water {
namespace {
float sm(float a,float b,float x){ float t=std::max(0.f,std::min(1.f,(x-a)/(b-a))); return t*t*(3-2*t); }
uint32_t h32(uint32_t x){ x^=x>>16; x*=0x7feb352dU; x^=x>>15; x*=0x846ca68bU; x^=x>>16; return x; }
float vn(float x,float z){ int ix=(int)std::floor(x), iz=(int)std::floor(z); float fx=x-ix, fz=z-iz; fx=fx*fx*(3-2*fx); fz=fz*fz*(3-2*fz); auto r=[&](int a,int b){ return (h32((uint32_t)a*73856093u^(uint32_t)b*19349663u)>>8)*(1.f/16777216.f); };
  return (r(ix,iz)+(r(ix+1,iz)-r(ix,iz))*fx)*(1-fz)+(r(ix,iz+1)+(r(ix+1,iz+1)-r(ix,iz+1))*fx)*fz; }
uint8_t b8(float v){ return (uint8_t)std::lround(std::max(0.f,std::min(1.f,v))*255.f); }
}
WaterSystem::WaterSystem(World& w,terrain::TerrainSystem* t):w_(w),terrain_(t){}
WaterSystem::~WaterSystem(){ reset(); }
void WaterSystem::unload(Body& b){
  Renderer& R=w_.renderer(); if(b.ent.valid()&&w_.scene().alive(b.ent)){ R.removeDrawablesFor(b.ent); w_.scene().destroy(b.ent); }
  if(b.dyn!=0xFFFFFFFFu) R.destroyDynamicMesh(b.dyn); if(b.mesh.vb.valid()) R.releaseMesh(b.mesh); if(b.mat.valid()) R.materials().destroy(b.mat); if(b.tex.valid()) R.textures().release(b.tex); gc_=true;
  b.ent=Entity{}; b.mesh=GpuMesh{}; b.mat={}; b.tex={}; b.dyn=0xFFFFFFFFu; b.built=false; b.baked=false; b.verts.clear(); b.haveTime=false; }
void WaterSystem::reset(){ for(auto& kv:bodies_) unload(kv.second); bodies_.clear(); w_.renderer().textures().collectGarbage(); stats_=WaterStats{}; }
void WaterSystem::build(ObjectId id,Body& b,const WaterC& c,Vec3 centre){
  Renderer& R=w_.renderer(); const int N=c.gridCells; b.N=N; b.centre=centre; b.waves=WaveSet::from(c); b.level=centre.y; MeshData m; m.vertices.resize((size_t)(N+1)*(N+1));
  const float x0=centre.x-c.sizeX*.5f, z0=centre.z-c.sizeZ*.5f;
  for(int j=0;j<=N;j++) for(int i=0;i<=N;i++){ Vertex& v=m.vertices[(size_t)j*(N+1)+i]; v=Vertex{}; v.px=x0+c.sizeX*i/N; v.py=centre.y; v.pz=z0+c.sizeZ*j/N; v.ny=1; v.u=(float)i/N; v.v=(float)j/N; v.tx=1; v.tw=1; }
  for(int j=0;j<N;j++) for(int i=0;i<N;i++){ uint32_t a=j*(N+1)+i, bq=a+1, cq=a+(N+1), d=cq+1; m.indices.insert(m.indices.end(),{a,cq,bq,bq,cq,d}); }
  m.computeBounds(); b.mesh=R.uploadMesh(m); b.verts=m.vertices; b.dyn=R.createDynamicMesh(m.vertices.size()); b.ent=w_.scene().create("water_"+std::to_string(id));
  b.mat=R.materials().createMaterial("Water_"+std::to_string(id),BlendMode::Translucent,true,kSwitchWater);
  Drawable d; d.mesh=b.mesh; d.entity=b.ent; d.material=b.mat; d.castShadows=c.castShadows; d.dyn=b.dyn; R.add(d); b.built=true; b.applied=c; stats_.rebuilds++; b.haveTime=false; }
void WaterSystem::fillVertices(Body& b,const WaterC& c,double t){
  const int N=b.N; const float x0=b.centre.x-c.sizeX*.5f, z0=b.centre.z-c.sizeZ*.5f; AABB bb; bb.min={1e30f,1e30f,1e30f}; bb.max={-1e30f,-1e30f,-1e30f};
  for(int j=0;j<=N;j++) for(int i=0;i<=N;i++){ Vertex& v=b.verts[(size_t)j*(N+1)+i]; float rx=x0+c.sizeX*i/N, rz=z0+c.sizeZ*j/N; Vec3 d,n; b.waves.eval(rx,rz,t,d,&n);
    v.px=rx+d.x; v.py=b.centre.y+d.y; v.pz=rz+d.z; v.nx=n.x; v.ny=n.y; v.nz=n.z; v.tx=1; v.ty=0; v.tz=0; v.tw=1;
    bb.min={std::min(bb.min.x,v.px),std::min(bb.min.y,v.py),std::min(bb.min.z,v.pz)}; bb.max={std::max(bb.max.x,v.px),std::max(bb.max.y,v.py),std::max(bb.max.z,v.pz)}; }
  b.bounds=bb; b.simTime=t; b.haveTime=true; }
void WaterSystem::bake(ObjectId id,Body& b,const WaterC& c,Vec3 centre){
  Renderer& R=w_.renderer(); const int N=c.bakeResolution; Image im; im.width=im.height=(uint32_t)N; im.pixels.resize((size_t)N*N*4); terrain::GroundSampler gs; if(terrain_) gs=terrain_->sampler();
  const float x0=centre.x-c.sizeX*.5f, z0=centre.z-c.sizeZ*.5f;
  for(int j=0;j<N;j++) for(int i=0;i<N;i++){
    float x=x0+(i+.5f)/N*c.sizeX, z=z0+(j+.5f)/N*c.sizeZ, gy; float depth=c.depthFade*2.f; if(!gs.empty()&&gs.sample(x,z,gy)) depth=centre.y-gy;
    float r=0,g=0,bl=0,a=0;
    if(depth>0){ float t=sm(0.f,c.depthFade,depth); r=c.shallowColor.x+(c.deepColor.x-c.shallowColor.x)*t; g=c.shallowColor.y+(c.deepColor.y-c.shallowColor.y)*t; bl=c.shallowColor.z+(c.deepColor.z-c.shallowColor.z)*t; a=c.shallowOpacity+(c.deepOpacity-c.shallowOpacity)*t;
      if(c.foamWidth>0&&c.foamAmount>0){ float f=(1.f-sm(0.f,c.foamWidth,depth))*c.foamAmount; f*=.55f+.45f*vn(x*.8f,z*.8f); f=sm(.12f,.6f,f); r+=(c.foamColor.x-r)*f; g+=(c.foamColor.y-g)*f; bl+=(c.foamColor.z-bl)*f; a=std::max(a,f*.95f); } }
    uint8_t* q=&im.pixels[((size_t)j*N+i)*4]; q[0]=b8(r); q[1]=b8(g); q[2]=b8(bl); q[3]=b8(a); }
  TextureId nt=R.textures().create("water/"+std::to_string(id)+"/"+std::to_string(stats_.bakes)+"#"+std::to_string(b.bakeTver),im,TextureUsage::BaseColor);
  if(b.mat.valid()&&nt.valid()){ R.materials().setTexture(b.mat,TextureSlot::BaseColor,nt); R.materials().setColor(b.mat,"BaseColor",1.f,1.f,1.f); R.materials().setScalar(b.mat,"Opacity",1.f); R.materials().setScalar(b.mat,"Roughness",c.roughness); R.materials().setScalar(b.mat,"Specular",c.specular); }
  if(b.tex.valid()) R.textures().release(b.tex); b.tex=nt; b.baked=true; b.bakeC=c; b.bakeCentre=centre; gc_=true; stats_.bakes++; }

void WaterSystem::update(const Camera& cam,double time){
  auto t0=std::chrono::steady_clock::now(); stats_.bodies=stats_.animated=stats_.frozen=stats_.vertices=stats_.bakes=stats_.rebuilds=0; Renderer& R=w_.renderer();
  for(auto it=bodies_.begin();it!=bodies_.end();){ const Object* o=w_.find(it->first); if(!o||!o->water){ unload(it->second); it=bodies_.erase(it); } else ++it; }
  w_.refreshTransforms(); const uint64_t tver=terrain_?terrain_->versionSum():0;
  for(ObjectId id:w_.allIds()){
    Object* o=w_.find(id); if(!o||!o->water) continue; const WaterC c=*o->water; Body& b=bodies_[id]; stats_.bodies++; const Vec3 centre=w_.worldTransform(id).position; const bool vis=w_.effectiveVisible(id);
    // topology / draw settings change -> rebuild (sizes, grid, shadows, centre)
    if(b.built&&(b.applied.sizeX!=c.sizeX||b.applied.sizeZ!=c.sizeZ||b.applied.gridCells!=c.gridCells||b.applied.castShadows!=c.castShadows||b.centre.x!=centre.x||b.centre.y!=centre.y||b.centre.z!=centre.z)){ unload(b); }
    if(!b.built){ build(id,b,c,centre); }
    b.applied=c; b.waves=WaveSet::from(c);
    // bake (debounced after the first one)
    const bool bakeChanged=!b.baked||tver!=b.bakeTver||b.bakeC.sizeX!=c.sizeX||b.bakeC.sizeZ!=c.sizeZ||b.bakeC.bakeResolution!=c.bakeResolution||b.bakeC.depthFade!=c.depthFade||b.bakeC.shallowOpacity!=c.shallowOpacity||b.bakeC.deepOpacity!=c.deepOpacity||b.bakeC.foamWidth!=c.foamWidth||b.bakeC.foamAmount!=c.foamAmount||
      b.bakeC.shallowColor.x!=c.shallowColor.x||b.bakeC.shallowColor.y!=c.shallowColor.y||b.bakeC.shallowColor.z!=c.shallowColor.z||b.bakeC.deepColor.x!=c.deepColor.x||b.bakeC.deepColor.y!=c.deepColor.y||b.bakeC.deepColor.z!=c.deepColor.z||b.bakeC.foamColor.x!=c.foamColor.x||b.bakeC.foamColor.y!=c.foamColor.y||b.bakeC.foamColor.z!=c.foamColor.z||b.bakeC.roughness!=c.roughness||b.bakeC.specular!=c.specular||b.bakeCentre.x!=centre.x||b.bakeCentre.y!=centre.y||b.bakeCentre.z!=centre.z;
    if(bakeChanged){ if(!b.baked){ b.bakeTver=tver; bake(id,b,c,centre); b.pendingSet=false; } else { if(!b.pendingSet){ b.pendingSet=true; b.pendingSince=time; } if(time-b.pendingSince>=.3){ b.bakeTver=tver; bake(id,b,c,centre); b.pendingSet=false; } } } else b.pendingSet=false;
    // wave animation (frozen beyond animDistance / when disabled)
    const float dx=std::max(std::max(centre.x-c.sizeX*.5f-cam.position.x,0.f),cam.position.x-(centre.x+c.sizeX*.5f)), dz=std::max(std::max(centre.z-c.sizeZ*.5f-cam.position.z,0.f),cam.position.z-(centre.z+c.sizeZ*.5f)); const float dist=std::sqrt(dx*dx+dz*dz);
    const bool anim=c.animate&&dist<=c.animDistance*std::max(.05f,distanceScale); const bool first=!b.haveTime;
    if(anim||first){ fillVertices(b,c,c.animate?time:0.0); R.updateDynamicMesh(b.dyn,b.verts.data(),b.verts.size()); stats_.animated+=anim?1:0; } else stats_.frozen++;
    if(!anim&&!first&&b.frozen==false){ b.frozen=true; } if(anim) b.frozen=false;
    stats_.vertices+=b.verts.size();
    R.forEachDrawable([&](Drawable& d){ if(d.entity.index==b.ent.index&&d.entity.gen==b.ent.gen){ d.visible=vis; d.mesh.bounds=b.bounds; if(b.mat.valid()) d.material=b.mat; } }); }
  { WaterRenderSettings& W=R.settings.water; bool any=false; float lvl=0.f;
    for(auto& kv:bodies_){ const Object* o=w_.find(kv.first); if(o&&o->water&&kv.second.built&&w_.effectiveVisible(kv.first)){ any=true; lvl=kv.second.level; break; } }
    const int q=(int)R.settings.quality; W.planarReflection=any&&reflections&&q>=(int)QualityLevel::Medium; W.refraction=any&&refraction&&q>=(int)QualityLevel::High; W.reflectionHeight=lvl; W.reflectionScale=reflectionScale; }
  if(gc_){ R.textures().collectGarbage(); gc_=false; }
  stats_.updateMs=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-t0).count(); }

bool WaterSystem::surfaceHeight(ObjectId id,float wx,float wz,float& y)const{
  auto it=bodies_.find(id); if(it==bodies_.end()||!it->second.built||!std::isfinite(wx)||!std::isfinite(wz)) return false; const Body& b=it->second; const WaterC& c=b.applied;
  if(wx<b.centre.x-c.sizeX*.5f||wx>b.centre.x+c.sizeX*.5f||wz<b.centre.z-c.sizeZ*.5f||wz>b.centre.z+c.sizeZ*.5f) return false; y=b.level+b.waves.height(wx,wz,b.simTime); return true; }
bool WaterSystem::surfaceAny(float wx,float wz,float& y,ObjectId* which)const{ bool any=false; float best=-1e30f; for(auto& kv:bodies_){ float h; if(surfaceHeight(kv.first,wx,wz,h)&&h>best){ best=h; any=true; if(which) *which=kv.first; } } if(any) y=best; return any; }
float WaterSystem::depthAt(float wx,float wy,float wz)const{ float y; if(!std::isfinite(wy)||!surfaceAny(wx,wz,y)) return 0.f; return y>wy?y-wy:0.f; }
bool WaterSystem::terrainDepth(ObjectId id,float wx,float wz,float& d)const{ auto it=bodies_.find(id); if(it==bodies_.end()||!terrain_) return false; const Body& b=it->second; float gy; if(!terrain_->sampleAny(wx,wz,gy)) return false; d=b.level-gy; return true; }
}
