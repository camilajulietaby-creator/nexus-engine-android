#include <cstring>
#include "Scene.h"
#include <stdexcept>
namespace nx {
bool Scene::alive(Entity e)const{ return e.valid()&&e.index<nodes_.size()&&nodes_[e.index].alive&&nodes_[e.index].gen==e.gen; }
Node& Scene::get(Entity e){ if(!alive(e)) throw std::runtime_error("invalid entity"); return nodes_[e.index]; }
const Node& Scene::get(Entity e)const{ if(!alive(e)) throw std::runtime_error("invalid entity"); return nodes_[e.index]; }
Entity Scene::create(const std::string& name, Entity parent){
  if(parent.valid()&&!alive(parent)) throw std::runtime_error("invalid parent");
  uint32_t idx;
  if(!free_.empty()){ idx=free_.back(); free_.pop_back(); }
  else { idx=(uint32_t)nodes_.size(); nodes_.emplace_back(); }
  uint32_t g=nodes_[idx].gen+1;
  nodes_[idx]=Node{}; nodes_[idx].gen=g; nodes_[idx].alive=true; nodes_[idx].name=name; alive_++;
  Entity e{idx,g};
  if(parent.valid()){ nodes_[idx].parent=parent; nodes_[parent.index].children.push_back(e); }
  return e;
}
void Scene::detach(Entity e){
  Node& n=nodes_[e.index];
  if(alive(n.parent)){ auto& c=nodes_[n.parent.index].children;
    for(size_t i=0;i<c.size();i++) if(c[i].index==e.index){ c.erase(c.begin()+i); break; } }
  n.parent={};
}
void Scene::destroy(Entity e){
  if(!alive(e)) return;
  detach(e);
  std::vector<Entity> stack{e};
  while(!stack.empty()){
    Entity c=stack.back(); stack.pop_back();
    Node& n=nodes_[c.index];
    for(Entity ch:n.children) stack.push_back(ch);
    n.children.clear(); n.alive=false; n.name.clear(); alive_--; free_.push_back(c.index);
  }
}
void Scene::setParent(Entity e, Entity np){
  if(!alive(e)) throw std::runtime_error("invalid entity");
  if(np.valid()){
    if(!alive(np)) throw std::runtime_error("invalid parent");
    for(Entity a=np; alive(a); a=nodes_[a.index].parent) if(a.index==e.index) throw std::runtime_error("cycle");
  }
  detach(e);
  if(np.valid()){ nodes_[e.index].parent=np; nodes_[np.index].children.push_back(e); }
}
void Scene::updateRec(uint32_t idx,const Mat4& pw){
  Node& n=nodes_[idx];
  const Mat4 nw=pw*Mat4::TRS(n.position,n.rotation,n.scale);
  if(n.ver==0||std::memcmp(nw.m,n.world.m,sizeof nw.m)!=0){ n.world=nw; n.ver++; if(n.ver==0) n.ver=1; }
  for(Entity c:n.children) updateRec(c.index,n.world);
}
void Scene::updateTransforms(){
  Mat4 id;
  for(uint32_t i=0;i<nodes_.size();i++) if(nodes_[i].alive&&!alive(nodes_[i].parent)) updateRec(i,id);
}
}
