#pragma once
#include "../core/Math.h"
#include <string>
#include <vector>
#include <cstdint>
namespace nx {
struct Entity { uint32_t index=0xFFFFFFFF, gen=0; bool valid()const{return index!=0xFFFFFFFF;} };
struct Node {
  std::string name; Entity parent; std::vector<Entity> children;
  Vec3 position{}; Quat rotation{}; Vec3 scale{1,1,1};
  Mat4 world{}; uint32_t gen=0; bool alive=false;
  uint32_t ver=0;      // Stage 10.2: bumped whenever updateTransforms() changes `world` (bounds caches / BVH refit key on it)
};
// Transform hierarchy with generational handles and free-list slot reuse.
class Scene {
public:
  Entity create(const std::string& name, Entity parent={});
  void destroy(Entity e);                      // destroys the whole subtree
  bool alive(Entity e)const;
  Node& get(Entity e);                         // throws on stale/invalid handle
  const Node& get(Entity e)const;
  void setParent(Entity e, Entity newParent);  // throws on cycles
  void updateTransforms();                     // recompute world matrices, parents first
  size_t aliveCount()const{return alive_;}
private:
  void updateRec(uint32_t idx,const Mat4& parentWorld);
  void detach(Entity e);
  std::vector<Node> nodes_; std::vector<uint32_t> free_; size_t alive_=0;
};
}
