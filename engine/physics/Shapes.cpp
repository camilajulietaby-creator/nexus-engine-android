#include "Shapes.h"
#include <algorithm>
#include <map>
#include <tuple>
namespace nx::phys {
const char* toString(ShapeType t){ switch(t){ case ShapeType::Sphere: return "sphere"; case ShapeType::Capsule: return "capsule"; case ShapeType::Box: return "box"; case ShapeType::Plane: return "plane"; default: return "mesh"; } }

bool ShapeDesc::valid(std::string* why)const{
  auto bad=[&](const char* m){ if(why) *why=m; return false; };
  if(!finite3(halfExtents)||!finite3(center)||!std::isfinite(radius)||!std::isfinite(height)||!finite3(meshScale)) return bad("non-finite shape parameter");
  if(!std::isfinite(rotation.x+rotation.y+rotation.z+rotation.w)) return bad("non-finite shape rotation");
  switch(type){
    case ShapeType::Box: if(halfExtents.x<=0||halfExtents.y<=0||halfExtents.z<=0) return bad("box half extents must be > 0"); break;
    case ShapeType::Sphere: if(radius<=0) return bad("sphere radius must be > 0"); break;
    case ShapeType::Capsule: if(radius<=0) return bad("capsule radius must be > 0"); if(height<2*radius-1e-6f) return bad("capsule height must be >= 2*radius"); break;
    case ShapeType::Mesh: if(!mesh||mesh->nodes.empty()) return bad("mesh collider has no triangles"); if(std::fabs(meshScale.x)<1e-6f||std::fabs(meshScale.y)<1e-6f||std::fabs(meshScale.z)<1e-6f) return bad("mesh scale must be non-zero"); break;
    default: break; }
  return true; }

// ------------------------------------------------------------------------------------------------ TriMesh
namespace {
struct Builder {
  TriMesh& m; std::vector<Vec3> cen; std::vector<AABB> tb;
  int build(uint32_t lo,uint32_t hi){
    int idx=(int)m.nodes.size(); m.nodes.emplace_back(); AABB b{{1e30f,1e30f,1e30f},{-1e30f,-1e30f,-1e30f}}; Vec3 cmin=b.min,cmax=b.max;
    for(uint32_t i=lo;i<hi;i++){ b=aabbUnion(b,tb[m.order[i]]); cmin=vmin(cmin,cen[m.order[i]]); cmax=vmax(cmax,cen[m.order[i]]); }
    m.nodes[idx].box=b;
    if(hi-lo<=4){ m.nodes[idx].first=lo; m.nodes[idx].count=hi-lo; return idx; }
    Vec3 e=cmax-cmin; int ax=(e.x>=e.y&&e.x>=e.z)?0:(e.y>=e.z?1:2); uint32_t mid=(lo+hi)/2;
    std::nth_element(m.order.begin()+lo,m.order.begin()+mid,m.order.begin()+hi,[&](uint32_t a,uint32_t c){ float fa=comp(cen[a],ax),fc=comp(cen[c],ax); return fa<fc||(fa==fc&&a<c); });
    int l=build(lo,mid),r=build(mid,hi); m.nodes[idx].left=l; m.nodes[idx].right=r; return idx; }
};
}
std::shared_ptr<const TriMesh> TriMesh::build(const std::vector<Vec3>& v,const std::vector<uint32_t>& idx,std::string* err,float weldEps){
  auto fail=[&](const char* m)->std::shared_ptr<const TriMesh>{ if(err) *err=m; return nullptr; };
  if(v.empty()||idx.size()<3) return fail("mesh has no triangles");
  for(auto& p:v) if(!finite3(p)) return fail("mesh has non-finite vertices");
  auto t=std::make_shared<TriMesh>();
  // weld vertices on a grid of weldEps (exact duplicates and near duplicates)
  std::map<std::tuple<long long,long long,long long>,uint32_t> grid; std::vector<uint32_t> remap(v.size());
  float inv=1.f/std::max(weldEps,1e-9f);
  for(size_t i=0;i<v.size();i++){ auto key=std::make_tuple((long long)std::llround(v[i].x*inv),(long long)std::llround(v[i].y*inv),(long long)std::llround(v[i].z*inv));
    auto it=grid.find(key); if(it==grid.end()){ uint32_t n=(uint32_t)t->verts.size(); grid[key]=n; t->verts.push_back(v[i]); remap[i]=n; } else remap[i]=it->second; }
  for(size_t i=0;i+2<idx.size();i+=3){
    if(idx[i]>=v.size()||idx[i+1]>=v.size()||idx[i+2]>=v.size()) return fail("mesh index out of range");
    uint32_t a=remap[idx[i]],b=remap[idx[i+1]],c=remap[idx[i+2]]; if(a==b||b==c||a==c) continue;       // degenerate after welding
    Vec3 n=cross(t->verts[b]-t->verts[a],t->verts[c]-t->verts[a]); if(lengthSq(n)<1e-14f) continue;      // zero area
    t->tris.push_back(a); t->tris.push_back(b); t->tris.push_back(c); }
  size_t nt=t->triangleCount(); if(!nt) return fail("mesh has no valid (non-degenerate) triangles");
  Builder bd{*t,{},{}}; bd.cen.resize(nt); bd.tb.resize(nt); t->order.resize(nt);
  for(uint32_t i=0;i<nt;i++){ Vec3 a,b,c; t->tri(i,a,b,c); bd.tb[i]={vmin(a,vmin(b,c)),vmax(a,vmax(b,c))}; bd.cen[i]=(a+b+c)*(1.f/3.f); t->order[i]=i; }
  t->nodes.reserve(nt); bd.build(0,(uint32_t)nt); t->bounds=t->nodes[0].box; return t; }

int TriMesh::raycast(const Ray& r,float maxT,float& tOut,Vec3* nOut)const{
  if(nodes.empty()) return -1; int best=-1; float bt=maxT; int32_t st[64]; int sp=0; st[sp++]=0;
  while(sp){ const Node& n=nodes[st[--sp]]; float t0; if(!rayAABB(r,n.box,t0,bt)) continue;
    if(n.count){ for(uint32_t i=0;i<n.count;i++){ uint32_t ti=order[n.first+i]; Vec3 a,b,c; tri(ti,a,b,c); float t; if(rayTriangle(r,a,b,c,t)&&t<bt){ bt=t; best=(int)ti; if(nOut) *nOut=normalize(cross(b-a,c-a)); } } }
    else if(sp<62){ st[sp++]=n.left; st[sp++]=n.right; } }
  if(best>=0) tOut=bt; return best; }

// ------------------------------------------------------------------------------------------------ mass
bool computeMassProps(const ShapeDesc& s,float mass,MassProps& out){
  if(!(mass>0)||!std::isfinite(mass)) return false; Vec3 d;
  switch(s.type){
    case ShapeType::Box: { Vec3 h=s.halfExtents; d={mass/3.f*(h.y*h.y+h.z*h.z),mass/3.f*(h.x*h.x+h.z*h.z),mass/3.f*(h.x*h.x+h.y*h.y)}; break; }
    case ShapeType::Sphere: { float i=.4f*mass*s.radius*s.radius; d={i,i,i}; break; }
    case ShapeType::Capsule: { float r=s.radius,h=std::max(0.f,s.height-2*r); const float pi=kPi;
      float vc=pi*r*r*h,vs=4.f/3.f*pi*r*r*r; float mc=mass*vc/(vc+vs),ms=mass-mc;
      float iy=mc*r*r*.5f+ms*.4f*r*r; float ix=mc*(r*r/4.f+h*h/12.f)+ms*(.4f*r*r+h*h/4.f+3.f*h*r/8.f); d={ix,iy,ix}; break; }
    default: return false; }
  Mat3 R=Mat3::fromQuat(s.rotation); Mat3 I=R*Mat3::diag(d)*R.transposed();
  Vec3 c=s.center; Mat3 shift=(Mat3()*lengthSq(c)+outer(c,c)*-1.f)*mass; I=I+shift;     // parallel-axis: m(|c|^2 E - c c^T)
  out.mass=mass; out.inertia=I; (void)d; return true; }

AABB shapeAABB(const ShapeDesc& s,const Pose& p){
  switch(s.type){
    case ShapeType::Sphere: return {p.p-Vec3{s.radius,s.radius,s.radius},p.p+Vec3{s.radius,s.radius,s.radius}};
    case ShapeType::Capsule: { Vec3 ax=p.q.rotate({0,s.height*.5f-s.radius,0}); Vec3 r{s.radius,s.radius,s.radius}; return {vmin(p.p+ax,p.p-ax)-r,vmax(p.p+ax,p.p-ax)+r}; }
    case ShapeType::Box: { Mat3 R=Mat3::fromQuat(p.q); Vec3 e{0,0,0};
      for(int i=0;i<3;i++){ float v=0; for(int j=0;j<3;j++) v+=std::fabs(R.m[i][j])*comp(s.halfExtents,j); setComp(e,i,v); } return {p.p-e,p.p+e}; }
    case ShapeType::Plane: { const float B=1e5f; return {{-B,-B,-B},{B,B,B}}; }
    default: { Vec3 lo=s.mesh->bounds.min,hi=s.mesh->bounds.max; Vec3 sc=s.meshScale; AABB b{{1e30f,1e30f,1e30f},{-1e30f,-1e30f,-1e30f}};
      for(int i=0;i<8;i++){ Vec3 c{(i&1)?hi.x:lo.x,(i&2)?hi.y:lo.y,(i&4)?hi.z:lo.z}; Vec3 w=p.toWorld({c.x*sc.x,c.y*sc.y,c.z*sc.z}); b.min=vmin(b.min,w); b.max=vmax(b.max,w); } return b; } } }
float shapeMinExtent(const ShapeDesc& s){
  switch(s.type){ case ShapeType::Sphere: return s.radius*2; case ShapeType::Capsule: return s.radius*2;
    case ShapeType::Box: return 2*std::min(s.halfExtents.x,std::min(s.halfExtents.y,s.halfExtents.z)); default: return 1e30f; } }
float shapeBoundingRadius(const ShapeDesc& s){
  switch(s.type){ case ShapeType::Sphere: return s.radius; case ShapeType::Capsule: return s.height*.5f; case ShapeType::Box: return length(s.halfExtents); default: return 1e30f; } }
}
