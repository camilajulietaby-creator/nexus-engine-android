#pragma once
// NavMesh (Stage 9.1): a tiled walkable-surface grid for character / NPC navigation. Pure C++17, no engine dependencies beyond Math.
// Generation: every cell of a tile probes the world through an IGeometrySource (the physics world in the engine, a synthetic height field in tests):
//   ground height + surface normal (slope limit), headroom for the agent height, then EROSION by the agent radius (a cell is walkable only if every cell within
//   the radius is walkable and climbable from it: cliffs, walls and steep slopes keep the agent away from their edges).
// Large worlds: tiles (default 32x32 cells) are baked on demand inside `bounds` (lazy) and evicted least-recently-used above `maxTiles`; nothing is allocated for unvisited areas.
// Obstacles (boxes, dynamic): cells inside an obstacle expanded by the agent radius are blocked at query time; changing an obstacle bumps `revision()` so agents re-path.
// Pathfinding: A* over 8-connected cells (no corner cutting, step / slope rule per edge) followed by line-of-sight smoothing ("string pulling").
// Limits: ONE agent profile per NavMesh (radius / height / slope / step in NavSettings); one walkable layer (the highest surface under `probeTop`): no multi-storey buildings.
#include "core/Math.h"
#include <cstdint>
#include <functional>
#include <unordered_map>
#include <vector>
namespace nx::nav {
struct NavSettings {
  float cellSize=.5f, agentRadius=.4f, agentHeight=1.8f, maxSlopeDeg=45.f, stepHeight=.4f;
  int tileCells=32; size_t maxTiles=1024, maxSearchNodes=60000;
  float probeTop=100.f, probeBottom=-100.f;
  AABB bounds{{-512,-100,-512},{512,100,512}};        // lazy baking only happens inside these bounds
  bool lazy=true;
};
class IGeometrySource {
public:
  virtual ~IGeometrySource()=default;
  virtual bool ground(float x,float z,float yTop,float yBottom,float& y,Vec3& normal)const=0;   // highest surface below yTop; false = void
  virtual bool headroom(float x,float y,float z,float height)const=0;                          // true = free space between y and y+height
};
// Several geometry sources as one (physics colliders + terrain): the highest ground below yTop wins, headroom must be free in every source.
class CompositeGeometry final:public IGeometrySource {
public:
  std::vector<const IGeometrySource*> sources;
  bool ground(float x,float z,float yTop,float yBottom,float& y,Vec3& n)const override{ bool any=false; float best=-1e30f; Vec3 bn{0,1,0}; for(auto* s:sources){ if(!s) continue; float h; Vec3 nn; if(s->ground(x,z,yTop,yBottom,h,nn)&&h>best){ best=h; bn=nn; any=true; } } if(any){ y=best; n=bn; } return any; }
  bool headroom(float x,float y,float z,float height)const override{ for(auto* s:sources) if(s&&!s->headroom(x,y,z,height)) return false; return true; }
};
struct PathResult { std::vector<Vec3> points; bool found=false, partial=false; float length=0; uint32_t expanded=0; };
struct NavStats { size_t tiles=0, cells=0, bytes=0, bakes=0, evictions=0, queries=0, lastExpanded=0; double lastBakeMs=0, lastQueryMs=0; };

class NavMesh {
public:
  explicit NavMesh(const NavSettings& s=NavSettings());
  const NavSettings& settings()const{ return s_; }
  void configure(const NavSettings& s);                       // clears every tile
  void setSource(const IGeometrySource* src){ src_=src; clear(); }
  void detachSource(){ src_=nullptr; }                        // keep the baked tiles but stop probing the world (lazy baking off)
  void clear();
  size_t bake(const AABB& area);                              // bakes every tile touching `area` (returns the number of tiles baked); needs a source
  void invalidate(const AABB& area);                          // forgets tiles in the area (the world changed): re-baked on demand / by bake(); bumps revision
  // ---- obstacles ----
  void setObstacle(uint64_t id,const AABB& box);              // add / move (no-op when unchanged)
  void removeObstacle(uint64_t id);
  size_t obstacleCount()const{ return obstacles_.size(); }
  uint64_t revision()const{ return revision_; }
  // ---- queries ----
  bool sampleHeight(Vec3 p,float& y);                         // height of the walkable cell under p (false: not walkable / not baked and cannot bake)
  bool isWalkable(Vec3 p);
  bool nearest(Vec3 p,float maxDist,Vec3& out);               // closest walkable cell centre
  bool findPath(Vec3 from,Vec3 to,PathResult& out,float snapDist=2.f);
  bool lineWalkable(Vec3 a,Vec3 b);                           // straight walk without leaving the navmesh
  NavStats stats()const;
  void trim();                                                // enforce maxTiles now
  // debug / editor
  std::vector<Vec3> walkableCellsIn(const AABB& area,size_t maxCount);      // cell centres (for overlays)
private:
  struct Tile { int ix=0, iz=0; std::vector<float> h; std::vector<uint8_t> walk; uint64_t lastUse=0; };
  static int64_t key(int a,int b){ return (int64_t)((uint64_t)(int64_t)a<<32)^(int64_t)(uint32_t)b; }
  static int fdiv(int a,int n){ return a>=0?a/n:-((-a+n-1)/n); }
  struct CellRef { const Tile* t=nullptr; int i=-1; };
  Tile* tile(int ix,int iz,bool bakeIfMissing);
  void bakeTile(int ix,int iz);
  CellRef cell(int cx,int cz,bool bakeIfMissing=true);
  bool open(int cx,int cz,float& h);                          // walkable and not blocked by an obstacle
  bool edgeOk(int ax,int az,float ah,int bx,int bz,float bh);
  bool blockedByObstacle(int cx,int cz,float h)const;
  void rebuildObstacleIndex();
  NavSettings s_; const IGeometrySource* src_=nullptr;
  std::unordered_map<int64_t,Tile> tiles_; uint64_t useClock_=0, revision_=0; size_t bakes_=0, evictions_=0, queries_=0, lastExpanded_=0; double lastBakeMs_=0, lastQueryMs_=0;
  struct Obs { AABB box; }; std::unordered_map<uint64_t,Obs> obstacles_; std::unordered_map<int64_t,std::vector<uint64_t>> obsByTile_;
};
}
