#include "BuoyancySystem.h"
#include <algorithm>
#include <cmath>
namespace nx::water {
void BuoyancySystem::attach(phys::ScenePhysics& sp){ detach(); sp_=&sp; pre_=sp.addPreStep([this](float dt){ step(dt); }); }
void BuoyancySystem::detach(){ if(sp_&&pre_) sp_->removePreStep(pre_); sp_=nullptr; pre_=0; }
namespace {
// Sample points in world space + the vertical spacing (the "thickness" of one sample for the submergence ramp).
struct Samples { std::vector<Vec3> p; float dy=1.f; };
Samples makeSamples(const BuoyancyC& b,const Transform& t){
  Samples s; const int n=std::max(2,std::min(5,b.samples)); s.p.reserve((size_t)n*n*n); const Vec3 sc=t.scale; const float sx=std::fabs(b.sizeX*sc.x), sy=std::fabs(b.sizeY*sc.y), sz=std::fabs(b.sizeZ*sc.z);
  for(int k=0;k<n;k++) for(int j=0;j<n;j++) for(int i=0;i<n;i++){ Vec3 l{(((float)i+.5f)/n-.5f)*sx,(((float)j+.5f)/n-.5f)*sy,(((float)k+.5f)/n-.5f)*sz}; s.p.push_back(t.position+t.rotation.rotate(l)); }
  s.dy=std::max(1e-3f,sy/(float)n); return s; }
float submerge(const WaterSystem& ws,Vec3 p,float dy){ float y; if(!ws.surfaceAny(p.x,p.z,y)) return 0.f; return std::max(0.f,std::min(1.f,(y-p.y)/dy+.5f)); }   // 0 above the surface, 1 one sample-thickness below it
}
bool BuoyancySystem::submergence(ObjectId id,float& f)const{
  const Object* o=w_.find(id); if(!o||!o->buoyancy||!water_) return false; Samples s=makeSamples(*o->buoyancy,w_.worldTransform(id)); float sum=0; for(const Vec3& p:s.p) sum+=submerge(*water_,p,s.dy); f=s.p.empty()?0.f:sum/(float)s.p.size(); return true; }
void BuoyancySystem::step(float dt){
  stats_.bodies=stats_.submerged=0; stats_.maxSubmergence=0; stats_.lastForceY=0; if(!sp_||!water_||!(dt>0.f)) return;
  const Vec3 g=sp_->physics().settings.gravity; const float gm=length(g); if(!(gm>1e-6f)) return;
  for(ObjectId id:w_.allIds()){
    const Object* o=w_.find(id); if(!o||!o->buoyancy||!o->buoyancy->enabled||!o->rigidbody||o->rigidbody->kinematic||!o->collider) continue; if(!w_.effectiveVisible(id)) continue;
    if(!sp_->bodyOf(id).valid()) continue; const BuoyancyC& b=*o->buoyancy; stats_.bodies++;
    float mass=std::max(1e-3f,o->rigidbody->mass); const float volume=mass/std::max(10.f,b.density); Samples s=makeSamples(b,w_.worldTransform(id)); if(s.p.empty()) continue;
    const float per=b.fluidDensity*gm*volume/(float)s.p.size(); const Vec3 up=g*(-1.f/gm); float sum=0;
    for(const Vec3& p:s.p){ float sm=submerge(*water_,p,s.dy); if(sm<=0.f) continue; sum+=sm; sp_->addForceAtPoint(id,up*(per*sm),p,phys::ForceMode::Force); stats_.lastForceY+=per*sm; }
    const float frac=sum/(float)s.p.size(); stats_.maxSubmergence=std::max(stats_.maxSubmergence,frac); if(frac<=0.f) continue; stats_.submerged++;
    Vec3 v,w; if(sp_->linearVelocity(id,v)) sp_->addForce(id,v*(-b.linearDrag*mass*frac),phys::ForceMode::Force); if(sp_->angularVelocity(id,w)) sp_->addTorque(id,w*(-b.angularDrag*mass*frac),phys::ForceMode::Force); } }
}
