#include "MeshOptimizer.h"
#include <algorithm>
#include <cmath>
#include <cstring>
#include <unordered_map>
namespace nx {

float computeAcmr(const std::vector<uint32_t>& idx,uint32_t cacheSize){
  const size_t tris=idx.size()/3; if(!tris||!cacheSize) return 0.f;
  std::vector<uint32_t> fifo(cacheSize,0xFFFFFFFFu); size_t head=0, misses=0;
  for(size_t i=0;i<tris*3;i++){ const uint32_t v=idx[i]; bool hit=false; for(uint32_t k=0;k<cacheSize;k++) if(fifo[k]==v){ hit=true; break; }
    if(!hit){ misses++; fifo[head]=v; head=(head+1)%cacheSize; } }
  return (float)misses/(float)tris;
}

namespace {
struct Key { int32_t p[3], n[3], uv[4]; bool operator==(const Key& o)const{ return std::memcmp(this,&o,sizeof(Key))==0; } };
struct KeyHash { size_t operator()(const Key& k)const{ const uint32_t* w=reinterpret_cast<const uint32_t*>(&k); uint64_t h=1469598103934665603ull; for(size_t i=0;i<sizeof(Key)/4;i++){ h^=w[i]; h*=1099511628211ull; } return (size_t)h; } };
inline int32_t q(float v,float inv){ return (int32_t)std::llround((double)v*inv); }
void remapVertices(MeshData& m,const std::vector<uint32_t>& newOfOld,size_t newCount){
  std::vector<Vertex> nv(newCount); std::vector<SkinVertex> ns; const bool sk=m.skin.size()==m.vertices.size(); if(sk) ns.resize(newCount);
  std::vector<uint8_t> set(newCount,0);
  for(size_t i=0;i<m.vertices.size();i++){ const uint32_t n=newOfOld[i]; if(n==0xFFFFFFFFu||set[n]) continue; set[n]=1; nv[n]=m.vertices[i]; if(sk) ns[n]=m.skin[i]; }
  for(uint32_t& i:m.indices) i=newOfOld[i];
  m.vertices.swap(nv); if(sk) m.skin.swap(ns); }
}

size_t weldVertices(MeshData& m,float eps){
  const size_t vc=m.vertices.size(); if(!vc) { m.indices.clear(); return 0; }
  const float inv=1.f/std::max(eps,1e-9f), invUv=1.f/std::max(eps,1e-7f)*0.1f, invN=1.f/1e-4f;
  const bool sk=m.skin.size()==vc;
  std::unordered_map<Key,uint32_t,KeyHash> map; map.reserve(vc*2); std::vector<uint32_t> remap(vc); std::vector<uint32_t> keep; keep.reserve(vc);
  for(size_t i=0;i<vc;i++){ const Vertex& v=m.vertices[i]; Key k{{q(v.px,inv),q(v.py,inv),q(v.pz,inv)},{q(v.nx,invN),q(v.ny,invN),q(v.nz,invN)},{q(v.u,invUv),q(v.v,invUv),q(v.u1,invUv),q(v.v1,invUv)}};
    auto it=map.find(k);
    bool same=it!=map.end();
    if(same&&sk){ const SkinVertex& a=m.skin[i]; const SkinVertex& b=m.skin[keep[it->second]]; same=std::memcmp(a.joints,b.joints,sizeof a.joints)==0&&std::memcmp(a.weights,b.weights,sizeof a.weights)==0; }
    if(same) remap[i]=it->second;
    else { const uint32_t id=(uint32_t)keep.size(); keep.push_back((uint32_t)i); remap[i]=id; map[k]=id; } }
  const size_t removed=vc-keep.size();
  // drop degenerate / invalid triangles while remapping
  std::vector<uint32_t> idx; idx.reserve(m.indices.size());
  for(size_t t=0;t+2<m.indices.size();t+=3){ const uint32_t a=m.indices[t],b=m.indices[t+1],c=m.indices[t+2]; if(a>=vc||b>=vc||c>=vc) continue;
    const uint32_t ra=remap[a],rb=remap[b],rc=remap[c]; if(ra==rb||rb==rc||ra==rc) continue; idx.push_back(ra); idx.push_back(rb); idx.push_back(rc); }
  std::vector<Vertex> nv(keep.size()); std::vector<SkinVertex> ns; if(sk) ns.resize(keep.size());
  for(size_t i=0;i<keep.size();i++){ nv[i]=m.vertices[keep[i]]; if(sk) ns[i]=m.skin[keep[i]]; }
  m.vertices.swap(nv); if(sk) m.skin.swap(ns); m.indices.swap(idx);
  return removed;
}

void optimizeVertexCache(MeshData& m,uint32_t cacheSize){
  const size_t vc=m.vertices.size(), tc=m.indices.size()/3; if(!tc||!vc||cacheSize<3) return;
  for(uint32_t i:m.indices) if(i>=vc) return;                       // invalid input: leave untouched
  // vertex -> triangle adjacency
  std::vector<uint32_t> liveCount(vc,0), offset(vc+1,0);
  for(size_t i=0;i<tc*3;i++) liveCount[m.indices[i]]++;
  for(size_t v=0;v<vc;v++) offset[v+1]=offset[v]+liveCount[v];
  std::vector<uint32_t> adj(tc*3), fill(offset.begin(),offset.end()-1);
  for(size_t t=0;t<tc;t++) for(int k=0;k<3;k++) adj[fill[m.indices[t*3+k]]++]=(uint32_t)t;
  std::vector<uint32_t> cacheTime(vc,0), deadEnd; deadEnd.reserve(tc); std::vector<uint8_t> emitted(tc,0); std::vector<uint32_t> out; out.reserve(m.indices.size());
  uint32_t time=cacheSize+1; int64_t cur=0; size_t nextScan=0;
  auto skipDead=[&]()->int64_t{ while(!deadEnd.empty()){ const uint32_t v=deadEnd.back(); deadEnd.pop_back();
      for(uint32_t k=offset[v];k<offset[v+1];k++) if(!emitted[adj[k]]) return v; }
    while(nextScan<vc){ const uint32_t v=(uint32_t)nextScan++; if(liveCount[v]>0) return v; }
    return -1; };
  while(cur>=0){
    const uint32_t v=(uint32_t)cur; std::vector<uint32_t> cand;
    for(uint32_t k=offset[v];k<offset[v+1];k++){ const uint32_t t=adj[k]; if(emitted[t]) continue; emitted[t]=1;
      for(int j=0;j<3;j++){ const uint32_t w=m.indices[t*3+j]; out.push_back(w); deadEnd.push_back(w); cand.push_back(w); if(liveCount[w]>0) liveCount[w]--; if(time-cacheTime[w]>cacheSize){ cacheTime[w]=time++; } } }
    int64_t best=-1; int bestPrio=-1;
    for(uint32_t w:cand){ if(liveCount[w]==0) continue; int prio=0; if(time-cacheTime[w]+2*liveCount[w]<=cacheSize) prio=(int)(time-cacheTime[w]); if(prio>bestPrio){ best=w; bestPrio=prio; } }
    cur=best>=0?best:skipDead(); }
  if(out.size()==m.indices.size()) m.indices.swap(out);
}

void optimizeVertexFetch(MeshData& m){
  const size_t vc=m.vertices.size(); if(!vc||m.indices.empty()) return;
  for(uint32_t i:m.indices) if(i>=vc) return;
  std::vector<uint32_t> remap(vc,0xFFFFFFFFu); uint32_t next=0;
  for(uint32_t i:m.indices) if(remap[i]==0xFFFFFFFFu) remap[i]=next++;
  remapVertices(m,remap,next);
}

MeshOptStats optimizeMesh(MeshData& m,uint32_t cacheSize){
  MeshOptStats s; if(m.vertices.empty()||m.indices.size()<3) return s;
  s.verticesBefore=m.vertices.size(); s.trianglesBefore=m.indices.size()/3; s.acmrBefore=computeAcmr(m.indices,cacheSize);
  s.bytesBefore=m.vertices.size()*sizeof(Vertex)+m.indices.size()*4+(m.skin.size()*sizeof(SkinVertex));
  weldVertices(m); optimizeVertexCache(m,cacheSize); optimizeVertexFetch(m);
  s.verticesAfter=m.vertices.size(); s.trianglesAfter=m.indices.size()/3; s.acmrAfter=computeAcmr(m.indices,cacheSize);
  s.bytesAfter=m.vertices.size()*sizeof(Vertex)+m.indices.size()*4+(m.skin.size()*sizeof(SkinVertex));
  return s;
}

namespace {
struct ClusterResult { std::vector<uint32_t> remap; uint32_t clusters=0; size_t tris=0; };
size_t clusterTriangles(const MeshData& m,const AABB& b,float cell,std::vector<uint32_t>* remapOut,uint32_t* clustersOut){
  const float inv=1.f/cell; const size_t vc=m.vertices.size();
  std::unordered_map<uint64_t,uint32_t> cells; cells.reserve(vc); std::vector<uint32_t> remap(vc);
  for(size_t i=0;i<vc;i++){ const Vertex& v=m.vertices[i];
    const uint64_t cx=(uint64_t)std::max(0.f,std::floor((v.px-b.min.x)*inv)), cy=(uint64_t)std::max(0.f,std::floor((v.py-b.min.y)*inv)), cz=(uint64_t)std::max(0.f,std::floor((v.pz-b.min.z)*inv));
    const uint64_t key=(cx&0x1FFFFFull)|((cy&0x1FFFFFull)<<21)|((cz&0x1FFFFFull)<<42);
    auto it=cells.find(key); if(it==cells.end()) it=cells.emplace(key,(uint32_t)cells.size()).first; remap[i]=it->second; }
  size_t tris=0; for(size_t t=0;t+2<m.indices.size();t+=3){ const uint32_t a=remap[m.indices[t]],c=remap[m.indices[t+1]],d=remap[m.indices[t+2]]; if(a!=c&&c!=d&&a!=d) tris++; }
  if(remapOut) *remapOut=std::move(remap); if(clustersOut) *clustersOut=(uint32_t)cells.size(); return tris;
}
}

MeshData simplifyMesh(const MeshData& m,float ratio,SimplifyStats* st){
  SimplifyStats local; SimplifyStats& s=st?*st:local; s={};
  s.trianglesBefore=m.indices.size()/3; s.verticesBefore=m.vertices.size();
  if(m.vertices.empty()||m.indices.size()<3||!m.skin.empty()||!(ratio>0.f)||ratio>=1.f||!std::isfinite(ratio)){ s.trianglesAfter=s.trianglesBefore; s.verticesAfter=s.verticesBefore; return m; }
  for(uint32_t i:m.indices) if(i>=m.vertices.size()){ s.trianglesAfter=s.trianglesBefore; s.verticesAfter=s.verticesBefore; return m; }
  AABB b=m.bounds; { AABB c{{1e30f,1e30f,1e30f},{-1e30f,-1e30f,-1e30f}}; for(const Vertex& v:m.vertices){ c.min=vmin(c.min,{v.px,v.py,v.pz}); c.max=vmax(c.max,{v.px,v.py,v.pz}); } b=c; }
  const Vec3 ext=b.max-b.min; const float diag=std::max(1e-6f,length(ext)); const size_t target=std::max<size_t>(1,(size_t)std::llround((double)s.trianglesBefore*ratio));
  // binary search on the cell size (triangle count is monotonic enough in practice; we keep the best feasible candidate)
  float lo=diag/4096.f, hi=diag; float bestCell=hi; for(int it=0;it<22;it++){ const float mid=std::sqrt(lo*hi); const size_t t=clusterTriangles(m,b,mid,nullptr,nullptr);
    if(t>target) lo=mid; else { hi=mid; bestCell=mid; } if(hi/lo<1.01f) break; }
  std::vector<uint32_t> remap; uint32_t clusters=0; clusterTriangles(m,b,bestCell,&remap,&clusters);
  s.cellSize=bestCell;
  struct Acc { double p[3]={0,0,0}, n[3]={0,0,0}; uint32_t count=0; };
  std::vector<Acc> acc(clusters); for(size_t i=0;i<m.vertices.size();i++){ const Vertex& v=m.vertices[i]; Acc& a=acc[remap[i]]; a.p[0]+=v.px; a.p[1]+=v.py; a.p[2]+=v.pz; a.n[0]+=v.nx; a.n[1]+=v.ny; a.n[2]+=v.nz; a.count++; }
  std::vector<uint32_t> rep(clusters,0xFFFFFFFFu); std::vector<float> repD(clusters,1e30f);
  for(size_t i=0;i<m.vertices.size();i++){ const uint32_t c=remap[i]; const Acc& a=acc[c]; const float inv=1.f/(float)a.count; const Vertex& v=m.vertices[i];
    const float dx=v.px-(float)a.p[0]*inv, dy=v.py-(float)a.p[1]*inv, dz=v.pz-(float)a.p[2]*inv; const float d=dx*dx+dy*dy+dz*dz; if(d<repD[c]){ repD[c]=d; rep[c]=(uint32_t)i; } }
  MeshData o; o.uvSetCount=m.uvSetCount; o.vertices.resize(clusters);
  for(uint32_t c=0;c<clusters;c++){ Vertex v=m.vertices[rep[c]]; const Acc& a=acc[c]; const float inv=1.f/(float)a.count; v.px=(float)a.p[0]*inv; v.py=(float)a.p[1]*inv; v.pz=(float)a.p[2]*inv;
    Vec3 n{(float)a.n[0],(float)a.n[1],(float)a.n[2]}; const float l=length(n); if(l>1e-6f){ n=n*(1.f/l); v.nx=n.x; v.ny=n.y; v.nz=n.z; } o.vertices[c]=v; }
  for(size_t t=0;t+2<m.indices.size();t+=3){ const uint32_t a=remap[m.indices[t]],c=remap[m.indices[t+1]],d=remap[m.indices[t+2]]; if(a==c||c==d||a==d) continue; o.indices.push_back(a); o.indices.push_back(c); o.indices.push_back(d); }
  // drop clusters that lost every triangle
  { std::vector<uint32_t> used(clusters,0xFFFFFFFFu); uint32_t nxt=0; for(uint32_t i:o.indices) if(used[i]==0xFFFFFFFFu) used[i]=nxt++; remapVertices(o,used,nxt); }
  // geometric deviation: how far the simplified vertices moved from the original surface cluster (upper bound = cell diagonal)
  { float dev=0.f; for(size_t i=0;i<m.vertices.size();i++){ const Vertex& v=m.vertices[i]; const Vertex& r=m.vertices[rep[remap[i]]]; (void)r;
      const Acc& a=acc[remap[i]]; const float inv=1.f/(float)a.count; const float dx=v.px-(float)a.p[0]*inv, dy=v.py-(float)a.p[1]*inv, dz=v.pz-(float)a.p[2]*inv; dev=std::max(dev,std::sqrt(dx*dx+dy*dy+dz*dz)); } s.maxDeviation=dev; }
  if(o.indices.empty()){ s.trianglesAfter=s.trianglesBefore; s.verticesAfter=s.verticesBefore; return m; }
  o.bounds=m.bounds; o.computeTangents();
  s.trianglesAfter=o.indices.size()/3; s.verticesAfter=o.vertices.size(); return o;
}

std::vector<MeshData> generateLodChain(const MeshData& m,const std::vector<float>& ratios,uint32_t minTriangles){
  std::vector<MeshData> out; size_t prev=m.indices.size()/3;
  for(float r:ratios){ SimplifyStats st; MeshData l=simplifyMesh(m,r,&st); const size_t t=l.indices.size()/3;
    if(st.trianglesAfter==st.trianglesBefore||t<minTriangles||t*10>prev*9) continue; prev=t; out.push_back(std::move(l)); }
  return out;
}
}
