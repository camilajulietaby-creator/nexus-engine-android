#pragma once
// Stage 10.2 visibility: BVH over world bounds (hierarchical frustum culling with early accept, refit for moving objects)
// and a conservative CPU software occlusion culler (low-resolution depth buffer rasterised from opt-in box-like occluders).
// Pure CPU, no RHI: fully testable on any host. Neither structure is used unless the scene is large enough to pay off
// (RenderSettings::visibility.bvhMinDrawables) - a linear loop stays cheaper for small scenes.
#include "../core/Math.h"
#include <cstdint>
#include <vector>
namespace nx {

inline AABB emptyBounds(){ return {{1e30f,1e30f,1e30f},{-1e30f,-1e30f,-1e30f}}; }
inline AABB mergeBounds(const AABB& a,const AABB& b){ return {vmin(a.min,b.min),vmax(a.max,b.max)}; }

// Binary BVH, nodes stored depth-first (a child always has a larger index than its parent -> refit is one reverse sweep).
class Bvh {
public:
  struct Node { AABB b; int32_t right=-1; uint32_t first=0, count=0; };   // inner: left child = index+1, right child = `right`; leaf: count>0 items [first,first+count)
  // Builds over items whose valid[i]!=0 (valid may be null = all). Median split along the longest centroid axis; leaves hold <=4 items.
  void build(const AABB* bounds,const uint8_t* valid,size_t n);
  // Recomputes node bounds bottom-up from the (moved) item bounds without changing the topology. Cheap; quality degrades if objects move far.
  void refit(const AABB* bounds);
  // Calls f(itemIndex) for every item whose bounds intersect the frustum. Subtrees fully inside are emitted without further tests.
  template<class F> void query(const Frustum& fr,F&& f) const { visited_=0; if(!nodes_.empty()) rec(fr,0,0x3Fu,f); }
  template<class F> void queryBox(const AABB& box,F&& f) const { visited_=0; if(!nodes_.empty()) recBox(box,0,f); }
  size_t nodeCount()const{ return nodes_.size(); }
  size_t itemCount()const{ return items_.size(); }
  uint32_t lastVisited()const{ return visited_; }           // nodes touched by the latest query
  uint32_t depth()const{ return depth_; }
  const AABB& rootBounds()const{ return nodes_.empty()?empty_:nodes_[0].b; }
private:
  template<class F> void rec(const Frustum& fr,uint32_t ni,uint32_t mask,F& f) const {
    const Node& n=nodes_[ni]; visited_++;
    for(int i=0;i<6;i++){ if(!(mask&(1u<<i))) continue;
      const float* p=fr.p[i];
      const float px=p[0]>=0?n.b.max.x:n.b.min.x, py=p[1]>=0?n.b.max.y:n.b.min.y, pz=p[2]>=0?n.b.max.z:n.b.min.z;
      if(p[0]*px+p[1]*py+p[2]*pz+p[3]<0) return;                       // p-vertex behind a plane: outside
      const float nx_=p[0]>=0?n.b.min.x:n.b.max.x, ny_=p[1]>=0?n.b.min.y:n.b.max.y, nz_=p[2]>=0?n.b.min.z:n.b.max.z;
      if(p[0]*nx_+p[1]*ny_+p[2]*nz_+p[3]>=0) mask&=~(1u<<i);            // n-vertex in front: fully inside this plane
    }
    if(n.count){
      if(mask==0){ for(uint32_t k=0;k<n.count;k++) f(items_[n.first+k]); return; }
      for(uint32_t k=0;k<n.count;k++){ const uint32_t it=items_[n.first+k]; if(fr.intersects(itemBounds_[n.first+k])) f(it); }
      return;
    }
    if(mask==0){ emitAll(ni,f); return; }
    rec(fr,ni+1,mask,f); rec(fr,(uint32_t)n.right,mask,f);
  }
  template<class F> void emitAll(uint32_t ni,F& f) const {
    const Node& n=nodes_[ni]; visited_++;
    if(n.count){ for(uint32_t k=0;k<n.count;k++) f(items_[n.first+k]); return; }
    emitAll(ni+1,f); emitAll((uint32_t)n.right,f);
  }
  template<class F> void recBox(const AABB& q,uint32_t ni,F& f) const {
    const Node& n=nodes_[ni]; visited_++;
    if(n.b.max.x<q.min.x||n.b.min.x>q.max.x||n.b.max.y<q.min.y||n.b.min.y>q.max.y||n.b.max.z<q.min.z||n.b.min.z>q.max.z) return;
    if(n.count){ for(uint32_t k=0;k<n.count;k++){ const AABB& b=itemBounds_[n.first+k];
        if(!(b.max.x<q.min.x||b.min.x>q.max.x||b.max.y<q.min.y||b.min.y>q.max.y||b.max.z<q.min.z||b.min.z>q.max.z)) f(items_[n.first+k]); } return; }
    recBox(q,ni+1,f); recBox(q,(uint32_t)n.right,f);
  }
  uint32_t buildRec(uint32_t b,uint32_t e,uint32_t level);
  std::vector<Node> nodes_; std::vector<uint32_t> items_; std::vector<AABB> itemBounds_;   // itemBounds_ parallels items_ (leaf tests read it sequentially)
  AABB empty_{}; mutable uint32_t visited_=0; uint32_t depth_=0;
};

struct OcclusionStats { uint32_t occluders=0, tested=0, occluded=0, trianglesRasterised=0; };

// Conservative software occlusion culling. Occluders are rasterised as (slightly shrunk) boxes into a 1/w buffer; an object is
// culled only when every buffer pixel under its screen-space bounds is covered by something strictly nearer than its nearest
// corner. Conservative choices: pixels must be inside a triangle by `edgeMargin` px, tested rects grow by 1 px, anything touching
// the near plane is never occluded nor used as an occluder. Occluders must be box-like (walls, buildings, rock blocks, terrain slabs).
class OcclusionCuller {
public:
  void begin(const Mat4& viewProj,Vec3 eye,uint32_t width=128,uint32_t height=64,float edgeMargin=.75f);   // eye: camera position (selects the front faces of each occluder box)
  void addOccluder(const Mat4& world,const AABB& localBounds,float inset=.85f);
  bool isOccluded(const AABB& worldBounds) const;
  const OcclusionStats& stats()const{ return stats_; }
  uint32_t width()const{ return w_; } uint32_t height()const{ return h_; }
  float depthAt(uint32_t x,uint32_t y)const{ return buf_[y*w_+x]; }   // 1/w, 0 = empty (tests/debug view)
private:
  void tri(const float* a,const float* b,const float* c,const float* edgeMargins);
  Mat4 vp_; Vec3 eye_{}; uint32_t w_=0,h_=0; float margin_=.75f; std::vector<float> buf_; mutable OcclusionStats stats_;
};

}
