#include "Skinning.h"
#include "../core/JobSystem.h"
#include <algorithm>
namespace nx::anim {
float reduceInfluences(const SkinVertex8& in,SkinVertex& out){
  int ord[8]={0,1,2,3,4,5,6,7}; std::stable_sort(ord,ord+8,[&](int a,int b){ return in.weights[a]>in.weights[b]; });
  float total=0,kept=0; for(int k=0;k<8;k++) total+=std::max(0.f,in.weights[k]); out=SkinVertex{};
  for(uint32_t k=0;k<kMaxInfluences;k++){ out.joints[k]=in.joints[ord[k]]; out.weights[k]=std::max(0.f,in.weights[ord[k]]); kept+=out.weights[k]; }
  if(kept>0) for(uint32_t k=0;k<kMaxInfluences;k++) out.weights[k]/=kept; return total>0?(total-kept)/total:0.f; }
bool normalizeSkin(MeshData& m,size_t jc,SkinReport* rep){
  SkinReport r; r.vertices=m.skin.size(); bool clean=true;
  for(SkinVertex& s:m.skin){ float sum=0; bool fixed=false;
    for(int k=0;k<4;k++){ float& w=s.weights[k];
      if(!std::isfinite(w)){ w=0; r.nonFinite++; fixed=true; } else if(w<0){ w=0; r.negative++; fixed=true; }
      if(w>0&&s.joints[k]>=jc){ w=0; s.joints[k]=0; r.badJoint++; fixed=true; } sum+=w; }
    if(sum<=1e-8f){ s=SkinVertex{}; s.weights[0]=1.f; r.zeroWeight++; fixed=true; }
    else if(std::fabs(sum-1.f)>1e-6f){ for(float& w:s.weights) w/=sum; if(std::fabs(sum-1.f)>1e-3f) fixed=true; r.renormalized++; }
    if(fixed) clean=false; }
  if(rep) *rep=r; return clean; }
bool validateSkin(const MeshData& m,size_t jc,std::string* err,float tol){
  auto bad=[&](const std::string& s){ if(err) *err=s; return false; };
  if(!m.skin.empty()&&m.skin.size()!=m.vertices.size()) return bad("skin array size differs from the vertex count");
  for(size_t i=0;i<m.skin.size();i++){ const SkinVertex& s=m.skin[i]; float sum=0;
    for(int k=0;k<4;k++){ if(!std::isfinite(s.weights[k])||s.weights[k]<0) return bad("vertex "+std::to_string(i)+": invalid weight"); if(s.weights[k]>0&&s.joints[k]>=jc) return bad("vertex "+std::to_string(i)+": joint index out of range"); sum+=s.weights[k]; }
    if(std::fabs(sum-1.f)>tol) return bad("vertex "+std::to_string(i)+": weights sum to "+std::to_string(sum)); }
  return true; }
Vec3 skinPoint(const SkinVertex& sv,const Mat4* pal,size_t n,Vec3 p){
  Vec3 o{}; for(int k=0;k<4;k++){ float w=sv.weights[k]; if(w<=0||sv.joints[k]>=n) continue; o=o+pal[sv.joints[k]].transformPoint(p)*w; } return o; }
static void skinRange(const MeshData& b,const Mat4* pal,size_t n,Vertex* out,size_t a,size_t e){
  for(size_t i=a;i<e;i++){ const Vertex& v=b.vertices[i]; const SkinVertex& sv=b.skin[i]; float M[12]={0,0,0,0,0,0,0,0,0,0,0,0};
    for(int k=0;k<4;k++){ float w=sv.weights[k]; if(w<=0||sv.joints[k]>=n) continue; const Mat4& P=pal[sv.joints[k]];
      for(int c=0;c<4;c++) for(int r=0;r<3;r++) M[c*3+r]+=w*P.m[c*4+r]; }
    auto mulP=[&](float x,float y,float z){ return Vec3{M[0]*x+M[3]*y+M[6]*z+M[9],M[1]*x+M[4]*y+M[7]*z+M[10],M[2]*x+M[5]*y+M[8]*z+M[11]}; };
    auto mulD=[&](float x,float y,float z){ return Vec3{M[0]*x+M[3]*y+M[6]*z,M[1]*x+M[4]*y+M[7]*z,M[2]*x+M[5]*y+M[8]*z}; };
    Vertex o=v; Vec3 p=mulP(v.px,v.py,v.pz), nn=normalize(mulD(v.nx,v.ny,v.nz)), t=normalize(mulD(v.tx,v.ty,v.tz));
    o.px=p.x; o.py=p.y; o.pz=p.z; o.nx=nn.x; o.ny=nn.y; o.nz=nn.z; o.tx=t.x; o.ty=t.y; o.tz=t.z; out[i]=o; } }
void skinMesh(const MeshData& b,const Mat4* pal,size_t n,std::vector<Vertex>& out,JobSystem* jobs){
  size_t cnt=b.vertices.size(); out.resize(cnt); if(b.skin.size()!=cnt){ out=b.vertices; return; }
  if(jobs&&cnt>=4096) jobs->parallelFor(cnt,2048,[&](size_t a,size_t e){ skinRange(b,pal,n,out.data(),a,e); }); else skinRange(b,pal,n,out.data(),0,cnt); }
AABB skinnedBounds(const std::vector<Vertex>& v){
  if(v.empty()) return {}; Vec3 lo{v[0].px,v[0].py,v[0].pz},hi=lo; for(const Vertex& x:v){ lo=vmin(lo,{x.px,x.py,x.pz}); hi=vmax(hi,{x.px,x.py,x.pz}); } return {lo,hi}; }
float computeSkinPadding(const MeshData& m,const std::vector<Mat4>& bindJoint){
  float pad=0; if(m.skin.size()!=m.vertices.size()) return 0;
  for(size_t i=0;i<m.skin.size();i++){ const SkinVertex& s=m.skin[i]; int best=0; for(int k=1;k<4;k++) if(s.weights[k]>s.weights[best]) best=k; if(s.joints[best]>=bindJoint.size()) continue;
    const Mat4& G=bindJoint[s.joints[best]]; Vec3 jp{G.at(0,3),G.at(1,3),G.at(2,3)}; Vec3 d=Vec3{m.vertices[i].px,m.vertices[i].py,m.vertices[i].pz}-jp; pad=std::max(pad,length(d)); }
  return pad; }
AABB poseBounds(const std::vector<Mat4>& g,const std::vector<int>& jb,float pad){
  if(jb.empty()) return {}; Vec3 lo{1e30f,1e30f,1e30f},hi{-1e30f,-1e30f,-1e30f};
  for(int b:jb){ if(b<0||(size_t)b>=g.size()) continue; Vec3 p{g[(size_t)b].at(0,3),g[(size_t)b].at(1,3),g[(size_t)b].at(2,3)}; lo=vmin(lo,p); hi=vmax(hi,p); }
  Vec3 e{pad,pad,pad}; return {lo-e,hi+e}; }
}
