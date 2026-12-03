#pragma once
// Dynamic AABB tree (broad phase): incremental insert/remove/move with fat AABBs, height-balanced by rotations.
// Nodes live in one vector with a free list, so steady-state simulation performs no allocation.
#include "PhysicsMath.h"
#include <vector>
namespace nx::phys {
class DynamicTree {
public:
  static constexpr int32_t kNull=-1;
  int32_t create(const AABB& fat,uint32_t user){ int32_t n=alloc(); nodes_[n].box=fat; nodes_[n].user=user; nodes_[n].height=0; insertLeaf(n); count_++; return n; }
  void destroy(int32_t p){ removeLeaf(p); freeNode(p); count_--; }
  void move(int32_t p,const AABB& fat){ removeLeaf(p); nodes_[p].box=fat; insertLeaf(p); }
  const AABB& box(int32_t p)const{ return nodes_[p].box; }
  uint32_t user(int32_t p)const{ return nodes_[p].user; }
  size_t size()const{ return count_; }
  int height()const{ return root_==kNull?0:nodes_[root_].height; }
  // fn(proxy,user) for every leaf overlapping `box`. Iterative; the stack is a fixed array (tree height is bounded by balancing).
  template<class F> void query(const AABB& box,F&& fn)const{
    if(root_==kNull) return; int32_t st[256]; int sp=0; st[sp++]=root_;
    while(sp){ int32_t i=st[--sp]; const Node& n=nodes_[i]; if(!aabbOverlap(n.box,box)) continue;
      if(n.height==0) fn(i,n.user); else if(sp<254){ st[sp++]=n.c1; st[sp++]=n.c2; } } }
  // Ray traversal; fn(proxy,user,maxT)->new maxT (return the same value to keep going, smaller to clip, <0 to stop).
  template<class F> void raycast(const Ray& r,float maxT,F&& fn)const{
    if(root_==kNull) return; int32_t st[256]; int sp=0; st[sp++]=root_;
    while(sp){ int32_t i=st[--sp]; const Node& n=nodes_[i]; float t; if(!rayAABB(r,n.box,t,maxT)) continue;
      if(n.height==0){ float nt=fn(i,n.user,maxT); if(nt<0) return; maxT=nt; } else if(sp<254){ st[sp++]=n.c1; st[sp++]=n.c2; } } }
  void clear(){ nodes_.clear(); free_=kNull; root_=kNull; count_=0; }
  bool validate()const;                                  // structural self-check (tests)
private:
  struct Node { AABB box{}; uint32_t user=0; int32_t parent=kNull,c1=kNull,c2=kNull; int height=-1; };
  int32_t alloc(){ int32_t n; if(free_!=kNull){ n=free_; free_=nodes_[n].parent; nodes_[n]=Node(); } else { n=(int32_t)nodes_.size(); nodes_.emplace_back(); } return n; }
  void freeNode(int32_t n){ nodes_[n].parent=free_; nodes_[n].height=-1; free_=n; }
  void insertLeaf(int32_t leaf){
    if(root_==kNull){ root_=leaf; nodes_[leaf].parent=kNull; return; }
    AABB lb=nodes_[leaf].box; int32_t idx=root_;
    while(nodes_[idx].height>0){
      int32_t a=nodes_[idx].c1,b=nodes_[idx].c2; float area=aabbPerimeter(nodes_[idx].box); AABB comb=aabbUnion(nodes_[idx].box,lb); float ca=aabbPerimeter(comb);
      float cost=2*ca,inh=2*(ca-area);
      auto descend=[&](int32_t c){ AABB u=aabbUnion(lb,nodes_[c].box); return nodes_[c].height==0?aabbPerimeter(u)+inh:(aabbPerimeter(u)-aabbPerimeter(nodes_[c].box))+inh; };
      float c1=descend(a),c2=descend(b); if(cost<c1&&cost<c2) break; idx=c1<c2?a:b; }
    int32_t sib=idx,oldP=nodes_[sib].parent,np=alloc(); nodes_[np].parent=oldP; nodes_[np].box=aabbUnion(lb,nodes_[sib].box); nodes_[np].height=nodes_[sib].height+1;
    if(oldP!=kNull){ if(nodes_[oldP].c1==sib) nodes_[oldP].c1=np; else nodes_[oldP].c2=np; } else root_=np;
    nodes_[np].c1=sib; nodes_[np].c2=leaf; nodes_[sib].parent=np; nodes_[leaf].parent=np;
    for(int32_t i=nodes_[leaf].parent;i!=kNull;i=nodes_[i].parent){ i=balance(i); int32_t a=nodes_[i].c1,b=nodes_[i].c2;
      nodes_[i].height=1+std::max(nodes_[a].height,nodes_[b].height); nodes_[i].box=aabbUnion(nodes_[a].box,nodes_[b].box); } }
  void removeLeaf(int32_t leaf){
    if(leaf==root_){ root_=kNull; return; }
    int32_t p=nodes_[leaf].parent,g=nodes_[p].parent,sib=nodes_[p].c1==leaf?nodes_[p].c2:nodes_[p].c1;
    if(g!=kNull){ if(nodes_[g].c1==p) nodes_[g].c1=sib; else nodes_[g].c2=sib; nodes_[sib].parent=g; freeNode(p);
      for(int32_t i=g;i!=kNull;i=nodes_[i].parent){ i=balance(i); int32_t a=nodes_[i].c1,b=nodes_[i].c2; nodes_[i].box=aabbUnion(nodes_[a].box,nodes_[b].box); nodes_[i].height=1+std::max(nodes_[a].height,nodes_[b].height); } }
    else { root_=sib; nodes_[sib].parent=kNull; freeNode(p); }
    nodes_[leaf].parent=kNull; }
  int32_t balance(int32_t iA){
    Node& A=nodes_[iA]; if(A.height<2) return iA;
    int32_t iB=A.c1,iC=A.c2; int bal=nodes_[iC].height-nodes_[iB].height;
    if(bal>1) return rotate(iA,iC,iB,false);
    if(bal<-1) return rotate(iA,iB,iC,true);
    return iA; }
  // Lift `up` (a child of A) above A; `stay` is A's other child.
  int32_t rotate(int32_t iA,int32_t iUp,int32_t iStay,bool upIsChild1){
    int32_t iF=nodes_[iUp].c1,iG=nodes_[iUp].c2; nodes_[iUp].c1=iA; nodes_[iUp].parent=nodes_[iA].parent; nodes_[iA].parent=iUp;
    if(nodes_[iUp].parent!=kNull){ int32_t g=nodes_[iUp].parent; if(nodes_[g].c1==iA) nodes_[g].c1=iUp; else nodes_[g].c2=iUp; } else root_=iUp;
    int32_t keep,give; if(nodes_[iF].height>nodes_[iG].height){ keep=iF; give=iG; } else { keep=iG; give=iF; }
    nodes_[iUp].c2=keep; if(upIsChild1) nodes_[iA].c1=give; else nodes_[iA].c2=give; nodes_[give].parent=iA;
    nodes_[iA].box=aabbUnion(nodes_[iStay].box,nodes_[give].box); nodes_[iUp].box=aabbUnion(nodes_[iA].box,nodes_[keep].box);
    nodes_[iA].height=1+std::max(nodes_[iStay].height,nodes_[give].height); nodes_[iUp].height=1+std::max(nodes_[iA].height,nodes_[keep].height); return iUp; }
  std::vector<Node> nodes_; int32_t root_=kNull, free_=kNull; size_t count_=0;
};
inline bool DynamicTree::validate()const{
  if(root_==kNull) return count_==0; size_t leaves=0; std::vector<int32_t> st{root_};
  if(nodes_[root_].parent!=kNull) return false;
  while(!st.empty()){ int32_t i=st.back(); st.pop_back(); const Node& n=nodes_[i];
    if(n.height==0){ leaves++; continue; }
    const Node& a=nodes_[n.c1]; const Node& b=nodes_[n.c2]; if(a.parent!=i||b.parent!=i) return false;
    if(n.height!=1+std::max(a.height,b.height)) return false; if(!aabbContains(n.box,a.box)||!aabbContains(n.box,b.box)) return false;
    if(std::abs(a.height-b.height)>1) return false; st.push_back(n.c1); st.push_back(n.c2); }
  return leaves==count_; }
}
