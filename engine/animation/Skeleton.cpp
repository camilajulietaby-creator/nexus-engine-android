#include "Skeleton.h"
#include <cstring>
namespace nx::anim {
BoneXform BoneXform::fromMatrix(const Mat4& m){
  BoneXform x; Vec3 c0{m.at(0,0),m.at(1,0),m.at(2,0)}, c1{m.at(0,1),m.at(1,1),m.at(2,1)}, c2{m.at(0,2),m.at(1,2),m.at(2,2)};
  x.t={m.at(0,3),m.at(1,3),m.at(2,3)}; Vec3 sc{length(c0),length(c1),length(c2)};
  float det=dot(cross(c0,c1),c2); if(det<0){ sc.x=-sc.x; }                   // mirrored: put the sign on X
  x.s=sc; if(std::fabs(sc.x)<1e-12f||std::fabs(sc.y)<1e-12f||std::fabs(sc.z)<1e-12f){ x.r=Quat{}; return x; }
  float r[3][3]; Vec3 cs[3]={c0*(1.f/sc.x),c1*(1.f/sc.y),c2*(1.f/sc.z)}; for(int c=0;c<3;c++){ r[0][c]=cs[c].x; r[1][c]=cs[c].y; r[2][c]=cs[c].z; }
  float tr=r[0][0]+r[1][1]+r[2][2]; Quat q;
  if(tr>0){ float s=std::sqrt(tr+1.f)*2.f; q.w=.25f*s; q.x=(r[2][1]-r[1][2])/s; q.y=(r[0][2]-r[2][0])/s; q.z=(r[1][0]-r[0][1])/s; }
  else if(r[0][0]>r[1][1]&&r[0][0]>r[2][2]){ float s=std::sqrt(1.f+r[0][0]-r[1][1]-r[2][2])*2.f; q.w=(r[2][1]-r[1][2])/s; q.x=.25f*s; q.y=(r[0][1]+r[1][0])/s; q.z=(r[0][2]+r[2][0])/s; }
  else if(r[1][1]>r[2][2]){ float s=std::sqrt(1.f+r[1][1]-r[0][0]-r[2][2])*2.f; q.w=(r[0][2]-r[2][0])/s; q.x=(r[0][1]+r[1][0])/s; q.y=.25f*s; q.z=(r[1][2]+r[2][1])/s; }
  else { float s=std::sqrt(1.f+r[2][2]-r[0][0]-r[1][1])*2.f; q.w=(r[1][0]-r[0][1])/s; q.x=(r[0][2]+r[2][0])/s; q.y=(r[1][2]+r[2][1])/s; q.z=.25f*s; }
  x.r=q.normalized(); return x;
}
static bool fail(std::string* e,const std::string& m){ if(e) *e=m; return false; }
int Skeleton::addBone(const std::string& name,int parent,const BoneXform& bind,const Mat4* ibm,int32_t id,std::string* err){
  auto bad=[&](const std::string& m){ if(err) *err=m; return -1; };
  if(name.empty()) return bad("bone name is empty");
  if(byName_.count(name)) return bad("duplicate bone name '"+name+"'");
  if(parent!=kNoBone&&(parent<0||parent>=(int)bones_.size())) return bad("bone '"+name+"': parent index "+std::to_string(parent)+" does not exist (parents must be added first)");
  if(!finite(bind.t)||!finite(bind.r)||!finite(bind.s)) return bad("bone '"+name+"': non-finite bind pose");
  if(id<0) id=nextId_; if(byId_.count(id)) return bad("duplicate bone id "+std::to_string(id));
  if(ibm&&!finite(*ibm)) return bad("bone '"+name+"': non-finite inverse bind matrix");
  Bone b; b.name=name; b.id=id; b.parent=parent; b.bind=bind;
  if(ibm) b.inverseBind=*ibm;
  else { Mat4 g=bind.matrix(); for(int p=parent;p!=kNoBone;p=bones_[(size_t)p].parent) g=bones_[(size_t)p].bind.matrix()*g; b.inverseBind=g.inverse(); }
  int idx=(int)bones_.size(); bones_.push_back(std::move(b)); children_.emplace_back();
  if(parent==kNoBone) roots_.push_back(idx); else children_[(size_t)parent].push_back(idx);
  byName_[name]=idx; byId_[id]=idx; nextId_=std::max(nextId_,id+1); return idx;
}
int Skeleton::find(const std::string& n)const{ auto it=byName_.find(n); return it==byName_.end()?-1:it->second; }
int Skeleton::findById(int32_t id)const{ auto it=byId_.find(id); return it==byId_.end()?-1:it->second; }
int Skeleton::depthOf(int i)const{ int d=0; while(bones_[(size_t)i].parent!=kNoBone){ i=bones_[(size_t)i].parent; d++; } return d; }
bool Skeleton::isDescendant(int b,int anc)const{ while(b!=kNoBone){ if(b==anc) return true; b=bones_[(size_t)b].parent; } return false; }
void Skeleton::collectSubtree(int root,std::vector<int>& out)const{
  out.push_back(root); for(size_t k=out.size()-1;k<out.size();k++) for(int c:children_[(size_t)out[k]]) out.push_back(c); }
void Skeleton::bindGlobals(std::vector<Mat4>& g)const{
  g.resize(bones_.size()); for(size_t i=0;i<bones_.size();i++){ Mat4 m=bones_[i].bind.matrix(); g[i]=bones_[i].parent==kNoBone?m:g[(size_t)bones_[i].parent]*m; } }
void Skeleton::computeInverseBindFromBindPose(){ std::vector<Mat4> g; bindGlobals(g); for(size_t i=0;i<bones_.size();i++) bones_[i].inverseBind=g[i].inverse(); }
bool Skeleton::validate(std::string* err,bool consistency)const{
  std::unordered_map<std::string,int> names; std::unordered_map<int32_t,int> ids; std::vector<Mat4> g; if(consistency) bindGlobals(g);
  for(size_t i=0;i<bones_.size();i++){
    const Bone& b=bones_[i];
    if(b.name.empty()) return fail(err,"bone "+std::to_string(i)+" has no name");
    if(!names.emplace(b.name,(int)i).second) return fail(err,"duplicate bone name '"+b.name+"'");
    if(!ids.emplace(b.id,(int)i).second) return fail(err,"duplicate bone id "+std::to_string(b.id));
    if(b.parent!=kNoBone&&(b.parent<0||b.parent>=(int)i)) return fail(err,"bone '"+b.name+"': parent index "+std::to_string(b.parent)+" is not an earlier bone (cycle or bad order)");
    if(!finite(b.bind.t)||!finite(b.bind.r)||!finite(b.bind.s)||!finite(b.inverseBind)) return fail(err,"bone '"+b.name+"': non-finite data");
    if(std::fabs(b.bind.s.x*b.bind.s.y*b.bind.s.z)<1e-12f) return fail(err,"bone '"+b.name+"': degenerate (zero) bind scale");
    bool ok=true; b.inverseBind.inverse(&ok); if(!ok) return fail(err,"bone '"+b.name+"': inverse bind matrix is singular");
    if(consistency){ Mat4 p=g[i]*b.inverseBind; for(int k=0;k<16;k++){ float e=p.m[k]-(k%5==0?1.f:0.f); if(std::fabs(e)>1e-3f) return fail(err,"bone '"+b.name+"': inverse bind matrix does not match the bind pose"); } }
  }
  if(!bones_.empty()&&roots_.empty()) return fail(err,"skeleton has no root bone");
  return true;
}
uint64_t Skeleton::signature()const{
  uint64_t h=1469598103934665603ull; auto mix=[&](const void* d,size_t n){ const uint8_t* p=(const uint8_t*)d; for(size_t i=0;i<n;i++){ h^=p[i]; h*=1099511628211ull; } };
  for(const Bone& b:bones_){ mix(b.name.data(),b.name.size()); mix(&b.parent,sizeof b.parent); } return h; }
}
