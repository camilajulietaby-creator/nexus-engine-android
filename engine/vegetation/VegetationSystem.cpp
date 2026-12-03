#include "VegetationSystem.h"
#include "VegetationMesh.h"
#include "../core/Log.h"
#include <algorithm>
#include <chrono>
#include <cmath>
namespace nx::vegetation {
namespace {
uint32_t hash32(uint32_t x){ x^=x>>16; x*=0x7feb352dU; x^=x>>15; x*=0x846ca68bU; x^=x>>16; return x; }
uint32_t hash3(uint32_t seed,int a,int b,uint32_t salt){ return hash32(seed*0x9E3779B1u^hash32((uint32_t)a*0x85ebca6bu^hash32((uint32_t)b*0xc2b2ae35u^salt))); }
float rnd(uint32_t h){ return (h>>8)*(1.f/16777216.f); }
float vnoise(uint32_t seed,float x,float z){ int ix=(int)std::floor(x), iz=(int)std::floor(z); float fx=x-ix, fz=z-iz; fx=fx*fx*(3-2*fx); fz=fz*fz*(3-2*fz);
  float a=rnd(hash3(seed,ix,iz,7)), b=rnd(hash3(seed,ix+1,iz,7)), c=rnd(hash3(seed,ix,iz+1,7)), d=rnd(hash3(seed,ix+1,iz+1,7)); return (a+(b-a)*fx)*(1-fz)+(c+(d-c)*fx)*fz; }
float smooth(float a,float b,float x){ float t=std::max(0.f,std::min(1.f,(x-a)/(b-a))); return t*t*(3-2*t); }
constexpr float kCell=16.f;
int64_t gkey(int cx,int cz){ return (int64_t)(((uint64_t)(uint32_t)cx<<32)^(uint64_t)(uint32_t)cz); }
}
VegetationSystem::VegetationSystem(World& w,terrain::TerrainSystem* t):w_(w),terrain_(t){}
VegetationSystem::~VegetationSystem(){ reset(); }
void VegetationSystem::unloadRes(Layer& L){
  Renderer& R=w_.renderer();
  for(Slot& s:L.slots){ if(s.e.valid()&&w_.scene().alive(s.e)){ entMap_.erase(s.e.index); w_.scene().destroy(s.e); } }
  R.removeDeadDrawables(w_.scene());
  for(Part& p:L.parts){ if(p.tex.valid()) R.textures().release(p.tex); for(int l=0;l<2;l++) if(p.mesh[l].vb.valid()) R.releaseMesh(p.mesh[l]); for(int v=0;v<4;v++) if(p.mat[v].valid()) R.materials().destroy(p.mat[v]); }
  L.parts.clear(); L.slots.clear(); for(auto& f:L.freeSlots) f.clear(); L.active.clear(); L.lodOf.clear(); L.res=false; }
void VegetationSystem::reset(){ for(auto& kv:layers_) unloadRes(kv.second); layers_.clear(); entMap_.clear(); stats_=VegetationStats{}; }
void VegetationSystem::buildRes(ObjectId id,Layer& L,const VegetationC& c){
  Renderer& R=w_.renderer(); auto parts=buildKind(c.kind); L.flex=kindFlexibility(c.kind); L.radius=kindRadius(c.kind); L.resKey=c; int n=0;
  for(auto& pm:parts){ Part p; p.leaf=pm.leaf; const std::string base="Veg_"+std::to_string(id)+"_"+std::to_string(n++);
    for(int l=0;l<2;l++) p.mesh[l]=R.uploadMesh(pm.lod[l]);
    for(int v=0;v<(pm.leaf?4:1);v++){ p.mat[v]=R.materials().createMaterial(base+"_"+std::to_string(v),BlendMode::Opaque,pm.twoSided,0); if(!p.mat[v].valid()) continue;
      Vec3 col=pm.leaf?Vec3{c.colorA.x+(c.colorB.x-c.colorA.x)*(v/3.f),c.colorA.y+(c.colorB.y-c.colorA.y)*(v/3.f),c.colorA.z+(c.colorB.z-c.colorA.z)*(v/3.f)}:c.trunkColor;
      R.materials().setColorSRGB(p.mat[v],"BaseColor",col.x,col.y,col.z); R.materials().setScalar(p.mat[v],"Roughness",.85f); R.materials().setScalar(p.mat[v],"Specular",.2f); }
    L.parts.push_back(p); }
  { float ihw,ih; if(kindImpostor(c.kind,ihw,ih)){ Part p; p.imp=true; p.leaf=true; p.mesh[0]=R.uploadMesh(buildImpostorMesh(c.kind)); Image im=buildImpostorImage(c.kind);
      p.tex=R.textures().create(std::string("VegImpostor_")+std::to_string((int)c.kind),im,TextureUsage::BaseColor); const std::string base="Veg_"+std::to_string(id)+"_imp";
      for(int v=0;v<4;v++){ p.mat[v]=R.materials().createMaterial(base+"_"+std::to_string(v),BlendMode::Masked,true,0); if(!p.mat[v].valid()) continue;
        Vec3 col{c.colorA.x+(c.colorB.x-c.colorA.x)*(v/3.f),c.colorA.y+(c.colorB.y-c.colorA.y)*(v/3.f),c.colorA.z+(c.colorB.z-c.colorA.z)*(v/3.f)};
        R.materials().setColorSRGB(p.mat[v],"BaseColor",col.x,col.y,col.z); R.materials().setScalar(p.mat[v],"Roughness",.9f); R.materials().setScalar(p.mat[v],"Specular",.1f); R.materials().setScalar(p.mat[v],"OpacityMaskClip",.5f);
        if(p.tex.valid()) R.materials().setTexture(p.mat[v],TextureSlot::BaseColor,p.tex); }
      L.parts.push_back(p); L.hasImp=true; } }
  L.res=true; }
VegetationSystem::Slot* VegetationSystem::newSlot(ObjectId id,Layer& L,int variant){
  Renderer& R=w_.renderer(); Slot s; s.variant=variant; s.e=w_.scene().create("veg_"+std::to_string(id)); const uint32_t si=(uint32_t)L.slots.size();
  for(Part& p:L.parts){ MaterialHandle m=p.leaf?p.mat[variant]:p.mat[0]; for(int l=0;l<2;l++){ if(!p.mesh[l].vb.valid()) continue; Drawable d; d.mesh=p.mesh[l]; d.entity=s.e; d.material=m; d.castShadows=p.imp?false:L.resKey.castShadows; d.visible=false; R.add(d); L.lodOf[p.mesh[l].vb.id]=p.imp?2:l; } }
  entMap_[s.e.index]={id,si}; L.slots.push_back(s); return &L.slots.back(); }
void VegetationSystem::deactivate(Layer& L,uint32_t si){ Slot& s=L.slots[si]; if(!s.active) return; s.active=false; s.wind=false; L.freeSlots[s.variant].push_back(si); }

void VegetationSystem::scatter(ObjectId,Layer& L,const Key& k){
  auto t0=std::chrono::steady_clock::now(); const VegetationC& c=k.c; for(auto& kv:L.active) L.slots[kv.second].active=false; for(auto& f:L.freeSlots) f.clear(); L.active.clear();
  for(uint32_t i=0;i<L.slots.size();i++) L.freeSlots[L.slots[i].variant].push_back(i);
  L.inst.clear(); L.grid.clear(); terrain::GroundSampler gs; if(terrain_) gs=terrain_->sampler();
  const float area=c.areaX*c.areaZ; double want=std::min<double>((double)area*c.density/100.0,(double)c.maxInstances); if(!(want>=1)||!std::isfinite(want)){ L.scattered=true; L.built=k; L.haveBuilt=true; return; }
  const float cell=std::sqrt(area/(float)want); const int nx_=std::max(1,(int)std::ceil(c.areaX/cell)), nz_=std::max(1,(int)std::ceil(c.areaZ/cell)); const float x0=k.centre.x-c.areaX*.5f, z0=k.centre.z-c.areaZ*.5f; const float cosMax=std::cos(c.maxSlope*kPi/180.f);
  const uint32_t seed=(uint32_t)c.seed; L.inst.reserve((size_t)std::min<double>(want*1.2,2.5e5));
  for(int iz=0;iz<nz_&&L.inst.size()<(size_t)c.maxInstances;iz++) for(int ix=0;ix<nx_&&L.inst.size()<(size_t)c.maxInstances;ix++){
    float x=x0+(ix+rnd(hash3(seed,ix,iz,1)))*cell, z=z0+(iz+rnd(hash3(seed,ix,iz,2)))*cell; if(x>x0+c.areaX||z>z0+c.areaZ) continue;
    if(c.clumping>0){ float n=vnoise(seed,x*.07f,z*.07f); float p=(1-c.clumping)+c.clumping*smooth(.4f,.6f,n); if(rnd(hash3(seed,ix,iz,3))>p) continue; }
    float y=k.centre.y; Vec3 nrm{0,1,0}; float wt=1.f; if(!gs.empty()){ float gy; if(gs.sample(x,z,gy,&nrm,c.terrainLayer,&wt)){ y=gy; } else if(c.terrainLayer>=0) continue; else { nrm={0,1,0}; } } else if(c.terrainLayer>=0) continue;
    if(y<c.minHeight||y>c.maxHeight||nrm.y<cosMax||wt<c.layerMinWeight) continue;
    Inst I; I.x=x; I.y=y; I.z=z; I.yaw=rnd(hash3(seed,ix,iz,4))*2*kPi; float u=rnd(hash3(seed,ix,iz,5)); I.scale=c.minScale+(std::max(c.minScale,c.maxScale)-c.minScale)*u; I.phase=rnd(hash3(seed,ix,iz,6))*2*kPi; I.variant=(uint8_t)(hash3(seed,ix,iz,8)&3);
    Vec3 up{0,1,0}; Vec3 tgt=normalize(up*(1-c.alignToNormal)+nrm*c.alignToNormal); Vec3 ax=cross(up,tgt); float s=length(ax); I.tilt=(s>1e-5f)?Quat::fromAxisAngle(ax,std::asin(std::min(1.f,s))):Quat{};
    L.grid[gkey((int)std::floor(x/kCell),(int)std::floor(z/kCell))].push_back((uint32_t)L.inst.size()); L.inst.push_back(I); }
  L.scattered=true; L.built=k; L.haveBuilt=true; stats_.rescatters++; stats_.scatterMs+=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-t0).count(); }

void VegetationSystem::applyTransform(Layer& L,const Inst& I,Slot& s,double time,bool wind,float ws,float wdx,float wdz){
  Node& n=w_.scene().get(s.e); n.position={I.x,I.y,I.z}; n.scale={I.scale,I.scale,I.scale}; Quat q=I.tilt*Quat::fromAxisAngle({0,1,0},I.yaw);
  if(wind&&ws>0){ float g=.5f+.3f*std::sin((float)time*settings.windSpeed*1.7f+I.phase)+.2f*std::sin((float)time*settings.windSpeed*.45f+I.x*.05f+I.z*.03f); float a=L.flex*ws*(.035f+.11f*g); q=Quat::fromAxisAngle({wdz,0,-wdx},a)*q; }
  n.rotation=q.normalized(); }

void VegetationSystem::update(const Camera& cam,double time){
  auto t0=std::chrono::steady_clock::now(); stats_.impostorsDrawn=0; stats_.layers=stats_.instances=stats_.active=stats_.slots=stats_.drawables=stats_.windAnimated=stats_.refused=0; stats_.scatterMs=0;
  for(auto it=layers_.begin();it!=layers_.end();){ const Object* o=w_.find(it->first); if(!o||!o->vegetation){ unloadRes(it->second); it=layers_.erase(it); } else ++it; }
  w_.refreshTransforms(); const Vec3 fwd=cam.forward(); const float A=std::max(cam.aspect>0?cam.aspect:1.f,2.4f); const float halfDiag=std::atan(std::tan(cam.fovY*.5f)*std::sqrt(1.f+A*A));
  const float th=settings.windDirection*kPi/180.f, wdx=std::cos(th), wdz=std::sin(th);
  for(ObjectId id:w_.allIds()){
    Object* o=w_.find(id); if(!o||!o->vegetation) continue; const VegetationC c=*o->vegetation; Layer& L=layers_[id]; stats_.layers++;
    const bool vis=settings.enabled&&w_.effectiveVisible(id); const Vec3 centre=w_.worldTransform(id).position;
    if(L.res&&(L.resKey.kind!=c.kind||L.resKey.colorA.x!=c.colorA.x||L.resKey.colorA.y!=c.colorA.y||L.resKey.colorA.z!=c.colorA.z||L.resKey.colorB.x!=c.colorB.x||L.resKey.colorB.y!=c.colorB.y||L.resKey.colorB.z!=c.colorB.z||L.resKey.trunkColor.x!=c.trunkColor.x||L.resKey.trunkColor.y!=c.trunkColor.y||L.resKey.trunkColor.z!=c.trunkColor.z||L.resKey.castShadows!=c.castShadows)){ unloadRes(L); L.scattered=false; }
    if(!L.res) buildRes(id,L,c);
    Key cur{c,centre,terrain_?terrain_->versionSum():0}; if(!(cur==L.pending)){ L.pending=cur; L.pendingSince=time; }
    const bool needs=!L.haveBuilt||!(L.pending==L.built); const bool visualOnly=L.haveBuilt&&L.built.c.seed==c.seed; (void)visualOnly;
    if(!L.scattered||(needs&&time-L.pendingSince>=.3)||(needs&&!L.haveBuilt)) scatter(id,L,cur);
    L.visible=vis; stats_.instances+=L.inst.size();
    // ---- select the nearest visible instances ----
    struct Cand { float d2; uint32_t i; }; std::vector<Cand> cand;
    if(vis&&!L.inst.empty()){ const float dd=c.drawDistance*std::max(.05f,settings.distanceScale), dd2=dd*dd; const int cx0=(int)std::floor((cam.position.x-dd)/kCell), cx1=(int)std::floor((cam.position.x+dd)/kCell), cz0=(int)std::floor((cam.position.z-dd)/kCell), cz1=(int)std::floor((cam.position.z+dd)/kCell);
      for(int cz=cz0;cz<=cz1;cz++) for(int cx=cx0;cx<=cx1;cx++){ auto g=L.grid.find(gkey(cx,cz)); if(g==L.grid.end()) continue;
        for(uint32_t i:g->second){ const Inst& I=L.inst[i]; float dx=I.x-cam.position.x, dy=I.y-cam.position.y, dz=I.z-cam.position.z; float d2=dx*dx+dy*dy+dz*dz; if(d2>dd2) continue;
          float d=std::sqrt(d2); float rad=L.radius*I.scale; if(d>rad*1.5f){ float cs=(dx*fwd.x+dy*fwd.y+dz*fwd.z)/d; if(cs<std::cos(std::min(kPi,halfDiag+std::asin(std::min(1.f,rad/d))+.1f))) continue; }
          cand.push_back({d2,i}); } } }
    std::sort(cand.begin(),cand.end(),[](const Cand& a,const Cand& b){ return a.d2<b.d2||(a.d2==b.d2&&a.i<b.i); });
    const size_t perVariant=(size_t)std::max(0.f,c.maxVisible*std::max(0.f,std::min(1.f,settings.countScale)))/4+4; size_t cnt[4]={0,0,0,0}; std::unordered_map<uint32_t,uint32_t> next; std::vector<uint32_t> chosen; chosen.reserve(std::min<size_t>(cand.size(),(size_t)c.maxVisible+16));
    for(const Cand& cd:cand){ int v=L.inst[cd.i].variant; if(cnt[v]>=perVariant){ stats_.refused++; continue; } cnt[v]++; chosen.push_back(cd.i); }
    std::unordered_map<uint32_t,bool> isChosen; isChosen.reserve(chosen.size()*2); for(uint32_t i:chosen) isChosen[i]=true;
    for(auto it=L.active.begin();it!=L.active.end();){ if(!isChosen.count(it->first)){ deactivate(L,it->second); it=L.active.erase(it); } else ++it; }
    L.windScale=c.windStrength; const float ws=settings.windStrength*c.windStrength; const float lodD=c.lodDistance*std::max(.05f,settings.distanceScale), lod2=lodD*lodD, wind2=settings.windDistance*settings.windDistance; int windCount=0;
    for(uint32_t i:chosen){ const Inst& I=L.inst[i]; auto f=L.active.find(i); Slot* s; bool fresh=false;
      if(f==L.active.end()){ auto& fl=L.freeSlots[I.variant]; uint32_t si; if(!fl.empty()){ si=fl.back(); fl.pop_back(); } else { newSlot(id,L,I.variant); si=(uint32_t)L.slots.size()-1; } s=&L.slots[si]; s->active=true; s->inst=i; L.active[i]=si; fresh=true; } else s=&L.slots[f->second];
      float dx=I.x-cam.position.x, dz=I.z-cam.position.z, dy=I.y-cam.position.y; float d2=dx*dx+dy*dy+dz*dz; s->lod=(settings.impostors&&L.hasImp&&d2>lod2*settings.impostorDistance*settings.impostorDistance)?2:(d2>lod2?1:0);
      bool wnd=!settings.gpuWind&&ws>0&&L.flex>0&&d2<=wind2&&windCount<settings.maxWindInstances; if(wnd) windCount++;
      if(fresh||wnd||s->wind) applyTransform(L,I,*s,time,wnd,ws,wdx,wdz); s->wind=wnd; }
    stats_.active+=L.active.size(); stats_.slots+=L.slots.size(); stats_.windAnimated+=(size_t)windCount; }
  w_.refreshTransforms();
  // ---- visibility / LOD flags of the pooled drawables (one pass) ----
  size_t vis=0; w_.renderer().forEachDrawable([&](Drawable& d){ auto m=entMap_.find(d.entity.index); if(m==entMap_.end()) return; auto lit=layers_.find(m->second.first); if(lit==layers_.end()) return; Layer& L=lit->second; if(m->second.second>=L.slots.size()) return;
    const Slot& s=L.slots[m->second.second]; if(s.e.gen!=d.entity.gen) return; auto lo=L.lodOf.find(d.mesh.vb.id); int lod=lo==L.lodOf.end()?0:lo->second; d.visible=L.visible&&s.active&&lod==s.lod; d.wind=settings.gpuWind&&settings.enabled?std::max(0.f,std::min(3.9f,L.flex*L.windScale)):0.f; if(d.visible){ vis++; if(lod==2) stats_.impostorsDrawn++; } });
  if(settings.gpuWind){ w_.renderer().settings.wind.directionDeg=settings.windDirection; w_.renderer().settings.wind.strength=settings.enabled?settings.windStrength:0.f; w_.renderer().settings.wind.speed=settings.windSpeed; }
  stats_.drawables=vis; stats_.updateMs=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-t0).count(); }
size_t VegetationSystem::instanceCount(ObjectId id)const{ auto it=layers_.find(id); return it==layers_.end()?0:it->second.inst.size(); }
size_t VegetationSystem::activeCount(ObjectId id)const{ auto it=layers_.find(id); return it==layers_.end()?0:it->second.active.size(); }
bool VegetationSystem::instance(ObjectId id,size_t i,InstanceInfo& o)const{ auto it=layers_.find(id); if(it==layers_.end()||i>=it->second.inst.size()) return false; const Inst& I=it->second.inst[i]; o={{I.x,I.y,I.z},I.scale,I.yaw}; return true; }
}
namespace nx::vegetation {
void VegetationSystem::trunksNear(Vec3 c,float r,std::vector<Trunk>& out)const{
  if(!settings.enabled||!(r>0)||!std::isfinite(r)) return;
  for(const auto& kv:layers_){ const Layer& L=kv.second; if(!L.scattered||!L.visible) continue; float tr,th; if(!kindTrunk(L.built.c.kind,tr,th)) continue;
    const int cx0=(int)std::floor((c.x-r)/kCell), cx1=(int)std::floor((c.x+r)/kCell), cz0=(int)std::floor((c.z-r)/kCell), cz1=(int)std::floor((c.z+r)/kCell);
    for(int cz=cz0;cz<=cz1;cz++) for(int cx=cx0;cx<=cx1;cx++){ auto g=L.grid.find(gkey(cx,cz)); if(g==L.grid.end()) continue;
      for(uint32_t i:g->second){ const Inst& I=L.inst[i]; float dx=I.x-c.x, dz=I.z-c.z; if(dx*dx+dz*dz>r*r) continue; out.push_back(Trunk{kv.first,i,Vec3{I.x,I.y,I.z},tr*I.scale,th*I.scale}); } } } }
}
