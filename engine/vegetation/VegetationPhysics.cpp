#include "VegetationPhysics.h"
#include <algorithm>
#include <cmath>
namespace nx::vegetation {
void VegetationPhysics::clear(){ if(sp_&&sp_->running()) for(auto& kv:bodies_) sp_->physics().destroy(kv.second); stats_.destroyed+=bodies_.size(); bodies_.clear(); pos_.clear(); stats_.bodies=0; }
void VegetationPhysics::update(Vec3 f){
  if(!sp_||!sp_->running()||!enabled||!std::isfinite(f.x+f.y+f.z)){ if(!enabled||!sp_||!sp_->running()) clear(); return; }
  std::vector<VegetationSystem::Trunk> t; veg_.trunksNear(f,radius,t);
  if(t.size()>maxBodies){ std::sort(t.begin(),t.end(),[&](const VegetationSystem::Trunk& a,const VegetationSystem::Trunk& b){ float da=(a.position.x-f.x)*(a.position.x-f.x)+(a.position.z-f.z)*(a.position.z-f.z), db=(b.position.x-f.x)*(b.position.x-f.x)+(b.position.z-f.z)*(b.position.z-f.z); return da<db; });
    stats_.capped+=t.size()-maxBodies; t.resize(maxBodies); }
  std::unordered_map<uint64_t,bool> want; for(auto& x:t) want[key(x.layer,x.index)]=true;
  const float far2=(radius*1.25f)*(radius*1.25f);
  for(auto it=bodies_.begin();it!=bodies_.end();){ auto w=want.find(it->first); Vec3 p=pos_[it->first]; float d2=(p.x-f.x)*(p.x-f.x)+(p.z-f.z)*(p.z-f.z);
    if(w==want.end()&&d2>far2){ sp_->physics().destroy(it->second); pos_.erase(it->first); it=bodies_.erase(it); stats_.destroyed++; } else ++it; }   // hysteresis: keep until 1.25x radius
  for(auto& x:t){ uint64_t k=key(x.layer,x.index); if(bodies_.count(k)||bodies_.size()>=maxBodies) continue;
    phys::BodyDesc d; d.type=phys::BodyType::Static; d.position=x.position; d.shape.type=phys::ShapeType::Capsule; d.shape.radius=x.radius; d.shape.height=std::max(x.height,2*x.radius); d.shape.center=Vec3{0,d.shape.height*.5f,0};
    std::string err; phys::BodyHandle h=sp_->physics().create(d,&err); if(!h.valid()) continue; bodies_[k]=h; pos_[k]=x.position; stats_.created++; }
  stats_.bodies=bodies_.size(); }
}
