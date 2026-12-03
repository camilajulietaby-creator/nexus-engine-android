#include "TerrainMesh.h"
#include <cmath>
namespace nx::terrain {
static int effStride(int cells,int lod){ int s=1<<std::max(0,std::min(8,lod)); while(s>1&&(cells%s)!=0) s>>=1; return std::max(1,s); }
bool chunkHeightRange(const Terrain& t,int cc,int cx,int cz,float& lo,float& hi){
  if(!t.valid()||cc<1||cx<0||cz<0) return false; const int x0=cx*cc,z0=cz*cc; if(x0>=t.resolution()-1||z0>=t.resolution()-1) return false;
  const int x1=std::min(t.resolution()-1,x0+cc), z1=std::min(t.resolution()-1,z0+cc); lo=1e30f; hi=-1e30f;
  for(int z=z0;z<=z1;z++) for(int x=x0;x<=x1;x++){ float h=t.vertexHeight(x,z); lo=std::min(lo,h); hi=std::max(hi,h); } return true; }
size_t chunkTriangleCount(int cc,int lod){ int s=effStride(cc,lod); size_t n=(size_t)(cc/s); return n*n*2+n*4*2; }
bool buildChunkMesh(const Terrain& t,int cc,int cx,int cz,int lod,MeshData& m,float skirt){
  m=MeshData{}; if(!t.valid()||cc<1||cx<0||cz<0) return false; const int R=t.resolution(); const int x0=cx*cc,z0=cz*cc; if(x0>=R-1||z0>=R-1) return false;
  const int cellsX=std::min(cc,R-1-x0), cellsZ=std::min(cc,R-1-z0); const int sx=effStride(cellsX,lod), sz=effStride(cellsZ,lod), st=std::min(sx,sz);   // one stride for both axes
  const int nx_=cellsX/st, nz_=cellsZ/st; const float ex=t.cellX(), ez=t.cellZ(); const float chunkW=cc*ex, chunkD=cc*ez; if(skirt<=0.f) skirt=std::max(1.f,st*std::max(ex,ez)*1.5f);
  auto vert=[&](int gx,int gz,float drop){ const int ix=x0+gx*st, iz=z0+gz*st; Vertex v{}; v.px=gx*st*ex; v.py=t.vertexHeight(ix,iz)-drop; v.pz=gz*st*ez;
    float hl=t.vertexHeight(ix-1,iz),hr=t.vertexHeight(ix+1,iz),hd=t.vertexHeight(ix,iz-1),hu=t.vertexHeight(ix,iz+1); const float dx=((ix>0)+(ix<R-1))*ex, dz=((iz>0)+(iz<R-1))*ez;
    Vec3 n=normalize(Vec3{-(hr-hl)/dx,1.f,-(hu-hd)/dz}); v.nx=n.x; v.ny=n.y; v.nz=n.z; v.u=v.px/chunkW; v.v=v.pz/chunkD; v.tx=1; v.ty=0; v.tz=0; v.tw=1; return v; };
  m.vertices.reserve((size_t)(nx_+1)*(nz_+1)+4*(size_t)(std::max(nx_,nz_)+1)); for(int gz=0;gz<=nz_;gz++) for(int gx=0;gx<=nx_;gx++) m.vertices.push_back(vert(gx,gz,0.f));
  auto idx=[&](int gx,int gz){ return (uint32_t)(gz*(nx_+1)+gx); };
  for(int gz=0;gz<nz_;gz++) for(int gx=0;gx<nx_;gx++){ uint32_t i0=idx(gx,gz),i1=idx(gx+1,gz),i2=idx(gx,gz+1),i3=idx(gx+1,gz+1); const uint32_t tri[6]={i0,i2,i1,i1,i2,i3}; for(auto k:tri) m.indices.push_back(k); }
  // skirts: a copy of every border vertex pushed down, joined to the border with outward facing quads
  auto addSkirt=[&](const std::vector<uint32_t>& border,Vec3 outward){
    std::vector<uint32_t> low; for(uint32_t b:border){ Vertex v=m.vertices[b]; v.py-=skirt; low.push_back((uint32_t)m.vertices.size()); m.vertices.push_back(v); }
    for(size_t i=0;i+1<border.size();i++){ uint32_t a=border[i],b=border[i+1],c=low[i],d=low[i+1]; auto P=[&](uint32_t k){ return Vec3{m.vertices[k].px,m.vertices[k].py,m.vertices[k].pz}; };
      Vec3 n=cross(P(c)-P(a),P(b)-P(a)); bool flip=dot(n,outward)<0; uint32_t q1[3]={a,c,b}, q2[3]={b,c,d}; if(flip){ std::swap(q1[1],q1[2]); std::swap(q2[1],q2[2]); } for(int k=0;k<3;k++) m.indices.push_back(q1[k]); for(int k=0;k<3;k++) m.indices.push_back(q2[k]); } };
  { std::vector<uint32_t> e; for(int gx=0;gx<=nx_;gx++) e.push_back(idx(gx,0)); addSkirt(e,{0,0,-1}); }
  { std::vector<uint32_t> e; for(int gx=0;gx<=nx_;gx++) e.push_back(idx(gx,nz_)); addSkirt(e,{0,0,1}); }
  { std::vector<uint32_t> e; for(int gz=0;gz<=nz_;gz++) e.push_back(idx(0,gz)); addSkirt(e,{-1,0,0}); }
  { std::vector<uint32_t> e; for(int gz=0;gz<=nz_;gz++) e.push_back(idx(nx_,gz)); addSkirt(e,{1,0,0}); }
  m.uvSetCount=1; m.computeBounds(); float lo,hi; if(chunkHeightRange(t,cc,cx,cz,lo,hi)){ m.bounds.min.y=std::min(m.bounds.min.y,lo); m.bounds.max.y=std::max(m.bounds.max.y,hi); }   // exact range even when LODs skip the extreme vertex
  return true; }
}
