#include "NavMesh.h"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <queue>
namespace nx::nav {
static bool sane(Vec3 p){ return std::isfinite(p.x)&&std::isfinite(p.y)&&std::isfinite(p.z)&&std::fabs(p.x)<1e6f&&std::fabs(p.z)<1e6f; }
static double nowMs(){ return std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now().time_since_epoch()).count(); }
NavMesh::NavMesh(const NavSettings& s):s_(s){ configure(s); }
void NavMesh::configure(const NavSettings& s){
  s_=s; s_.cellSize=std::max(.05f,s_.cellSize); s_.tileCells=std::max(4,std::min(256,s_.tileCells)); s_.agentRadius=std::max(0.f,s_.agentRadius); s_.agentHeight=std::max(.1f,s_.agentHeight);
  s_.maxSlopeDeg=std::max(1.f,std::min(89.f,s_.maxSlopeDeg)); s_.stepHeight=std::max(0.f,s_.stepHeight); s_.maxTiles=std::max<size_t>(4,s_.maxTiles); s_.maxSearchNodes=std::max<size_t>(16,s_.maxSearchNodes); clear(); }
void NavMesh::clear(){ tiles_.clear(); revision_++; }

// ---- baking ----
void NavMesh::bakeTile(int ix,int iz){
  if(!src_) return; double t0=nowMs(); const int N=s_.tileCells; const int R=(int)std::ceil(s_.agentRadius/s_.cellSize); const int W=N+2*R; const float cs=s_.cellSize;
  std::vector<float> h((size_t)W*W,0.f); std::vector<uint8_t> raw((size_t)W*W,0); const float cosSlope=std::cos(s_.maxSlopeDeg*3.14159265f/180.f);
  for(int j=0;j<W;j++) for(int i=0;i<W;i++){ int cx=ix*N+i-R, cz=iz*N+j-R; float x=(cx+.5f)*cs, z=(cz+.5f)*cs, y; Vec3 n;
    if(!src_->ground(x,z,s_.probeTop,s_.probeBottom,y,n)) continue; if(n.y<cosSlope) continue; if(!src_->headroom(x,y,z,s_.agentHeight)) continue; h[(size_t)j*W+i]=y; raw[(size_t)j*W+i]=1; }
  Tile t; t.ix=ix; t.iz=iz; t.h.assign((size_t)N*N,0.f); t.walk.assign((size_t)N*N,0); const float slope=std::tan(s_.maxSlopeDeg*3.14159265f/180.f);
  for(int j=0;j<N;j++) for(int i=0;i<N;i++){ int ci=i+R, cj=j+R; size_t c=(size_t)cj*W+ci; if(!raw[c]) continue; bool ok=true;
    for(int dj=-R;dj<=R&&ok;dj++) for(int di=-R;di<=R&&ok;di++){ float d=std::sqrt((float)(di*di+dj*dj))*cs; if(d>s_.agentRadius+cs*.5f&&(di||dj)) continue; if(!di&&!dj) continue; size_t q=(size_t)(cj+dj)*W+(ci+di);
      if(!raw[q]||std::fabs(h[q]-h[c])>s_.stepHeight+slope*d) ok=false; }
    t.h[(size_t)j*N+i]=h[c]; t.walk[(size_t)j*N+i]=ok?1:0; }
  t.lastUse=++useClock_; tiles_[key(ix,iz)]=std::move(t); bakes_++; lastBakeMs_=nowMs()-t0; }
NavMesh::Tile* NavMesh::tile(int ix,int iz,bool bakeIfMissing){
  auto it=tiles_.find(key(ix,iz)); if(it!=tiles_.end()){ it->second.lastUse=++useClock_; return &it->second; }
  if(!bakeIfMissing||!s_.lazy||!src_) return nullptr; const float tw=s_.cellSize*s_.tileCells; AABB b{{ix*tw,s_.bounds.min.y,iz*tw},{(ix+1)*tw,s_.bounds.max.y,(iz+1)*tw}};
  if(b.max.x<s_.bounds.min.x||b.min.x>s_.bounds.max.x||b.max.z<s_.bounds.min.z||b.min.z>s_.bounds.max.z) return nullptr;
  bakeTile(ix,iz); auto j=tiles_.find(key(ix,iz)); return j==tiles_.end()?nullptr:&j->second; }
size_t NavMesh::bake(const AABB& a){
  if(!src_||!sane(a.min)||!sane(a.max)) return 0; const float tw=s_.cellSize*s_.tileCells; int x0=(int)std::floor(a.min.x/tw), x1=(int)std::floor(a.max.x/tw), z0=(int)std::floor(a.min.z/tw), z1=(int)std::floor(a.max.z/tw); size_t n=0;
  if((int64_t)(x1-x0+1)*(z1-z0+1)>1000000) return 0;
  for(int z=z0;z<=z1;z++) for(int x=x0;x<=x1;x++){ bakeTile(x,z); n++; } trim(); return n; }
void NavMesh::invalidate(const AABB& a){
  const float tw=s_.cellSize*s_.tileCells; for(auto it=tiles_.begin();it!=tiles_.end();){ float x=it->second.ix*tw, z=it->second.iz*tw;
    if(x+tw>=a.min.x&&x<=a.max.x&&z+tw>=a.min.z&&z<=a.max.z) it=tiles_.erase(it); else ++it; } revision_++; }
void NavMesh::trim(){
  while(tiles_.size()>s_.maxTiles){ auto old=tiles_.begin(); for(auto it=tiles_.begin();it!=tiles_.end();++it) if(it->second.lastUse<old->second.lastUse) old=it; tiles_.erase(old); evictions_++; } }
NavMesh::CellRef NavMesh::cell(int cx,int cz,bool bakeIfMissing){
  const int N=s_.tileCells; int ix=fdiv(cx,N), iz=fdiv(cz,N); Tile* t=tile(ix,iz,bakeIfMissing); if(!t) return {}; int i=cx-ix*N, j=cz-iz*N; return {t,j*N+i}; }

// ---- obstacles ----
void NavMesh::setObstacle(uint64_t id,const AABB& bb){
  AABB b=bb; if(!sane(b.min)||!sane(b.max)) return; if(b.min.x>b.max.x) std::swap(b.min.x,b.max.x); if(b.min.y>b.max.y) std::swap(b.min.y,b.max.y); if(b.min.z>b.max.z) std::swap(b.min.z,b.max.z);
  auto it=obstacles_.find(id); if(it!=obstacles_.end()){ const AABB& o=it->second.box; if(o.min.x==b.min.x&&o.min.y==b.min.y&&o.min.z==b.min.z&&o.max.x==b.max.x&&o.max.y==b.max.y&&o.max.z==b.max.z) return; }
  obstacles_[id]={b}; rebuildObstacleIndex(); revision_++; }
void NavMesh::removeObstacle(uint64_t id){ if(obstacles_.erase(id)){ rebuildObstacleIndex(); revision_++; } }
void NavMesh::rebuildObstacleIndex(){
  obsByTile_.clear(); const float tw=s_.cellSize*s_.tileCells, e=s_.agentRadius+s_.cellSize;
  for(auto& kv:obstacles_){ const AABB& b=kv.second.box; int x0=(int)std::floor((b.min.x-e)/tw), x1=(int)std::floor((b.max.x+e)/tw), z0=(int)std::floor((b.min.z-e)/tw), z1=(int)std::floor((b.max.z+e)/tw);
    if((int64_t)(x1-x0+1)*(z1-z0+1)>10000) continue;                        // absurdly large obstacle: ignored rather than flooding the index
    for(int z=z0;z<=z1;z++) for(int x=x0;x<=x1;x++) obsByTile_[key(x,z)].push_back(kv.first); } }
bool NavMesh::blockedByObstacle(int cx,int cz,float h)const{
  if(obsByTile_.empty()) return false; const int N=s_.tileCells; auto it=obsByTile_.find(key(fdiv(cx,N),fdiv(cz,N))); if(it==obsByTile_.end()) return false;
  float x=(cx+.5f)*s_.cellSize, z=(cz+.5f)*s_.cellSize, r=s_.agentRadius;
  for(uint64_t id:it->second){ const AABB& b=obstacles_.at(id).box; if(x>=b.min.x-r&&x<=b.max.x+r&&z>=b.min.z-r&&z<=b.max.z+r&&h+s_.agentHeight>b.min.y&&h<b.max.y) return true; }
  return false; }

// ---- cell queries ----
bool NavMesh::open(int cx,int cz,float& h){ CellRef c=cell(cx,cz); if(!c.t||!c.t->walk[(size_t)c.i]) return false; h=c.t->h[(size_t)c.i]; return !blockedByObstacle(cx,cz,h); }
bool NavMesh::edgeOk(int ax,int az,float ah,int bx,int bz,float bh){
  const float cs=s_.cellSize, tn=std::tan(s_.maxSlopeDeg*3.14159265f/180.f); const bool diag=ax!=bx&&az!=bz; const float d=diag?cs*1.41421356f:cs;
  if(std::fabs(bh-ah)>std::max(s_.stepHeight,tn*d)) return false;
  if(diag){ float h1,h2; const float lim=std::max(s_.stepHeight,tn*cs); if(!open(bx,az,h1)||!open(ax,bz,h2)||std::fabs(h1-ah)>lim||std::fabs(h2-ah)>lim) return false; }      // no corner cutting
  return true; }
bool NavMesh::sampleHeight(Vec3 p,float& y){ if(!sane(p)) return false; int cx=(int)std::floor(p.x/s_.cellSize), cz=(int)std::floor(p.z/s_.cellSize); return open(cx,cz,y); }
bool NavMesh::isWalkable(Vec3 p){ float y; return sampleHeight(p,y); }
bool NavMesh::nearest(Vec3 p,float maxDist,Vec3& out){
  if(!sane(p)||!std::isfinite(maxDist)||maxDist<0) return false; maxDist=std::min(maxDist,200.f);
  const float cs=s_.cellSize; int cx=(int)std::floor(p.x/cs), cz=(int)std::floor(p.z/cs), R=(int)std::ceil(maxDist/cs); float best=1e30f; bool found=false;
  for(int r=0;r<=R;r++){ for(int dz=-r;dz<=r;dz++) for(int dx=-r;dx<=r;dx++){ if(std::max(std::abs(dx),std::abs(dz))!=r) continue; float h; if(!open(cx+dx,cz+dz,h)) continue;
      Vec3 c{(cx+dx+.5f)*cs,h,(cz+dz+.5f)*cs}; float d=length(Vec3{c.x-p.x,0,c.z-p.z}); if(d<best&&d<=maxDist){ best=d; out=c; found=true; } }
    if(found&&(float)(r+1)*cs>best+cs) break; }
  return found; }
bool NavMesh::lineWalkable(Vec3 a,Vec3 b){
  if(!sane(a)||!sane(b)) return false;
  const float cs=s_.cellSize; float len=length(Vec3{b.x-a.x,0,b.z-a.z}); int steps=std::max(1,(int)std::ceil(len/(cs*.5f))); int pcx=0,pcz=0; float ph=0; bool first=true;
  for(int k=0;k<=steps;k++){ float t=(float)k/steps; float x=a.x+(b.x-a.x)*t, z=a.z+(b.z-a.z)*t; int cx=(int)std::floor(x/cs), cz=(int)std::floor(z/cs); float h; if(!open(cx,cz,h)) return false;
    if(!first&&(cx!=pcx||cz!=pcz)){ if(std::abs(cx-pcx)>1||std::abs(cz-pcz)>1) return false; if(!edgeOk(pcx,pcz,ph,cx,cz,h)) return false; }
    pcx=cx; pcz=cz; ph=h; first=false; }
  return true; }

// ---- A* ----
bool NavMesh::findPath(Vec3 from,Vec3 to,PathResult& out,float snapDist){
  out=PathResult{}; double t0=nowMs(); queries_++; if(!sane(from)||!sane(to)) return false; const float cs=s_.cellSize; Vec3 s,g;
  if(!nearest(from,snapDist,s)||!nearest(to,snapDist,g)){ lastQueryMs_=nowMs()-t0; return false; }
  struct Node { float g=0; int64_t parent=0; bool closed=false; int cx=0,cz=0; float h=0; }; std::unordered_map<int64_t,Node> nodes; nodes.reserve(1024);
  auto kcell=[&](int cx,int cz){ return key(cx,cz); };
  int sx=(int)std::floor(s.x/cs), sz=(int)std::floor(s.z/cs), gx=(int)std::floor(g.x/cs), gz=(int)std::floor(g.z/cs);
  auto heur=[&](int cx,int cz){ float dx=(float)std::abs(cx-gx), dz=(float)std::abs(cz-gz); return (std::max(dx,dz)+(1.41421356f-1.f)*std::min(dx,dz))*cs; };
  constexpr int64_t kNone=INT64_MIN;                                  // (-1,-1) packs to key -1: never use that as the "no parent" marker
  using QE=std::pair<float,int64_t>; std::priority_queue<QE,std::vector<QE>,std::greater<QE>> pq; float sh=s.y; { Node n; n.g=0; n.parent=kNone; n.cx=sx; n.cz=sz; n.h=sh; nodes[kcell(sx,sz)]=n; pq.push({heur(sx,sz),kcell(sx,sz)}); }
  int64_t goalKey=kcell(gx,gz), bestKey=kcell(sx,sz); float bestH=heur(sx,sz); bool reached=false; uint32_t expanded=0;
  static const int DX[8]={1,-1,0,0,1,1,-1,-1}, DZ[8]={0,0,1,-1,1,-1,1,-1};
  while(!pq.empty()){
    auto [f,k]=pq.top(); pq.pop(); Node& cur=nodes[k]; if(cur.closed) continue; cur.closed=true; (void)f;
    if(k==goalKey){ reached=true; break; } if(++expanded>s_.maxSearchNodes) break;
    float hc=heur(cur.cx,cur.cz); if(hc<bestH){ bestH=hc; bestKey=k; }
    for(int d=0;d<8;d++){ int nx=cur.cx+DX[d], nz=cur.cz+DZ[d]; float nh; if(!open(nx,nz,nh)) continue; if(!edgeOk(cur.cx,cur.cz,cur.h,nx,nz,nh)) continue;
      float ng=cur.g+((DX[d]&&DZ[d])?1.41421356f:1.f)*cs; int64_t nk=kcell(nx,nz); auto it=nodes.find(nk);
      if(it!=nodes.end()){ if(it->second.closed||it->second.g<=ng) continue; it->second.g=ng; it->second.parent=k; it->second.h=nh; pq.push({ng+heur(nx,nz),nk}); }
      else { Node n; n.g=ng; n.parent=k; n.cx=nx; n.cz=nz; n.h=nh; nodes[nk]=n; pq.push({ng+heur(nx,nz),nk}); } } }
  out.expanded=expanded; lastExpanded_=expanded; int64_t endKey=reached?goalKey:bestKey; out.partial=!reached;
  std::vector<Vec3> raw; for(int64_t k=endKey;k!=kNone;){ const Node& n=nodes[k]; raw.push_back({(n.cx+.5f)*cs,n.h,(n.cz+.5f)*cs}); k=n.parent; } std::reverse(raw.begin(),raw.end());
  // exact endpoints: start at the requested point (snapped height), end at the goal when reached
  raw.front()=Vec3{from.x,raw.front().y,from.z}; { float hh; if(sampleHeight(from,hh)) raw.front().y=hh; else raw.front()=s; }
  if(reached){ float hh; Vec3 e=g; if(sampleHeight(to,hh)) e=Vec3{to.x,hh,to.z}; raw.back()=e; }
  // line-of-sight smoothing
  std::vector<Vec3>& P=out.points; P.push_back(raw.front()); size_t i=0;
  while(i+1<raw.size()){ size_t j=raw.size()-1; while(j>i+1&&!lineWalkable(P.back(),raw[j])) j--; P.push_back(raw[j]); i=j; }
  for(size_t q=1;q<P.size();q++) out.length+=length(P[q]-P[q-1]);
  out.found=true; trim(); lastQueryMs_=nowMs()-t0; return true; }

NavStats NavMesh::stats()const{ NavStats s; s.tiles=tiles_.size(); for(auto& kv:tiles_) for(uint8_t w:kv.second.walk) s.cells+=w; s.bytes=tiles_.size()*((size_t)s_.tileCells*s_.tileCells*5+sizeof(Tile));
  s.bakes=bakes_; s.evictions=evictions_; s.queries=queries_; s.lastExpanded=lastExpanded_; s.lastBakeMs=lastBakeMs_; s.lastQueryMs=lastQueryMs_; return s; }
std::vector<Vec3> NavMesh::walkableCellsIn(const AABB& a,size_t maxCount){
  std::vector<Vec3> v; const float cs=s_.cellSize; int x0=(int)std::floor(a.min.x/cs), x1=(int)std::floor(a.max.x/cs), z0=(int)std::floor(a.min.z/cs), z1=(int)std::floor(a.max.z/cs);
  for(int z=z0;z<=z1&&v.size()<maxCount;z++) for(int x=x0;x<=x1&&v.size()<maxCount;x++){ CellRef c=cell(x,z,false); if(c.t&&c.t->walk[(size_t)c.i]) v.push_back({(x+.5f)*cs,c.t->h[(size_t)c.i],(z+.5f)*cs}); }
  return v; }
}
