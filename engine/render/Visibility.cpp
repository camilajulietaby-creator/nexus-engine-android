#include "Visibility.h"
#include <algorithm>
#include <cmath>
#include <cstring>
namespace nx {

// ---------------------------------------------------------------- BVH
void Bvh::build(const AABB* bounds,const uint8_t* valid,size_t n){
  nodes_.clear(); items_.clear(); itemBounds_.clear(); depth_=0;
  items_.reserve(n);
  for(size_t i=0;i<n;i++) if(!valid||valid[i]) items_.push_back((uint32_t)i);
  if(items_.empty()) return;
  itemBounds_.resize(items_.size());
  nodes_.reserve(items_.size()/2+2);
  // temporary bounds table for the partitioning (indexed by item id)
  static thread_local const AABB* tb=nullptr; tb=bounds;
  struct Rec { static uint32_t go(Bvh& t,uint32_t b,uint32_t e,uint32_t level){
    const uint32_t ni=(uint32_t)t.nodes_.size(); t.nodes_.push_back({}); t.depth_=std::max(t.depth_,level+1);
    AABB nb=tb[t.items_[b]]; const AABB& f0=tb[t.items_[b]];
    AABB cb; cb.min=cb.max=Vec3{(f0.min.x+f0.max.x)*.5f,(f0.min.y+f0.max.y)*.5f,(f0.min.z+f0.max.z)*.5f};
    for(uint32_t i=b+1;i<e;i++){ const AABB& x=tb[t.items_[i]]; nb=mergeBounds(nb,x);
      const Vec3 c{(x.min.x+x.max.x)*.5f,(x.min.y+x.max.y)*.5f,(x.min.z+x.max.z)*.5f}; cb.min=vmin(cb.min,c); cb.max=vmax(cb.max,c); }
    t.nodes_[ni].b=nb;
    if(e-b<=4){ t.nodes_[ni].first=b; t.nodes_[ni].count=e-b; return ni; }
    const Vec3 ex=cb.max-cb.min; int axis=0; float best=ex.x; if(ex.y>best){ axis=1; best=ex.y; } if(ex.z>best){ axis=2; best=ex.z; }
    if(best<=0.f){ t.nodes_[ni].first=b; t.nodes_[ni].count=e-b; return ni; }   // all centroids coincide: keep as a (big) leaf
    const uint32_t mid=(b+e)/2;
    std::nth_element(t.items_.begin()+b,t.items_.begin()+mid,t.items_.begin()+e,[axis](uint32_t l,uint32_t r){
      const AABB& A=tb[l]; const AABB& B=tb[r];
      const float ca=axis==0?A.min.x+A.max.x:axis==1?A.min.y+A.max.y:A.min.z+A.max.z, cbb=axis==0?B.min.x+B.max.x:axis==1?B.min.y+B.max.y:B.min.z+B.max.z;
      return ca<cbb; });
    go(t,b,mid,level+1);
    t.nodes_[ni].right=(int32_t)go(t,mid,e,level+1);
    return ni; } };
  Rec::go(*this,0,(uint32_t)items_.size(),0);
  for(size_t k=0;k<items_.size();k++) itemBounds_[k]=bounds[items_[k]];
  tb=nullptr;
}
void Bvh::refit(const AABB* bounds){
  if(nodes_.empty()) return;
  for(size_t k=0;k<items_.size();k++) itemBounds_[k]=bounds[items_[k]];
  for(size_t ni=nodes_.size();ni-->0;){ Node& n=nodes_[ni];
    if(n.count){ AABB b=itemBounds_[n.first]; for(uint32_t k=1;k<n.count;k++) b=mergeBounds(b,itemBounds_[n.first+k]); n.b=b; }
    else n.b=mergeBounds(nodes_[ni+1].b,nodes_[(size_t)n.right].b); }
}

// ---------------------------------------------------------------- software occlusion
void OcclusionCuller::begin(const Mat4& viewProj,Vec3 eye,uint32_t width,uint32_t height,float edgeMargin){
  vp_=viewProj; eye_=eye; w_=std::max(8u,width); h_=std::max(8u,height); margin_=std::max(0.f,edgeMargin);
  buf_.assign((size_t)w_*h_,0.f); stats_={};
}
namespace {
// clip-space of a world point
inline void clipOf(const Mat4& M,const Vec3& p,float* o){ const float* m=M.m;
  o[0]=m[0]*p.x+m[4]*p.y+m[8]*p.z+m[12]; o[1]=m[1]*p.x+m[5]*p.y+m[9]*p.z+m[13]; o[2]=m[2]*p.x+m[6]*p.y+m[10]*p.z+m[14]; o[3]=m[3]*p.x+m[7]*p.y+m[11]*p.z+m[15]; }
constexpr float kNearW=1e-3f;
}
void OcclusionCuller::tri(const float* a,const float* b,const float* c,const float* em){   // each: x,y (pixels), invW
  const float area=(b[0]-a[0])*(c[1]-a[1])-(b[1]-a[1])*(c[0]-a[0]);
  if(std::fabs(area)<1e-3f) return;
  const float s=area>0?1.f:-1.f;
  const float minx=std::min({a[0],b[0],c[0]}), maxx=std::max({a[0],b[0],c[0]}), miny=std::min({a[1],b[1],c[1]}), maxy=std::max({a[1],b[1],c[1]});
  int x0=std::max(0,(int)std::floor(minx)), x1=std::min((int)w_-1,(int)std::ceil(maxx)), y0=std::max(0,(int)std::floor(miny)), y1=std::min((int)h_-1,(int)std::ceil(maxy));
  if(x0>x1||y0>y1) return;
  const float* v[3]={a,b,c}; float ea[3],eb[3],ec[3];     // edge i goes v[i] -> v[i+1]; value = signed distance in pixels (positive inside)
  for(int i=0;i<3;i++){ const float* p=v[i]; const float* q=v[(i+1)%3]; const float dx=q[0]-p[0], dy=q[1]-p[1]; const float len=std::sqrt(dx*dx+dy*dy);
    if(len<1e-6f) return; const float inv=s/len; ea[i]=-dy*inv; eb[i]=dx*inv; ec[i]=-(ea[i]*p[0]+eb[i]*p[1]); }
  const float invArea=1.f/area;
  stats_.trianglesRasterised++;
  for(int y=y0;y<=y1;y++){ const float py=y+.5f; float* row=&buf_[(size_t)y*w_];
    for(int x=x0;x<=x1;x++){ const float px=x+.5f;
      if(ea[0]*px+eb[0]*py+ec[0]<em[0]||ea[1]*px+eb[1]*py+ec[1]<em[1]||ea[2]*px+eb[2]*py+ec[2]<em[2]) continue;
      // barycentric weights for 1/w (linear in screen space)
      const float w0=((b[0]-px)*(c[1]-py)-(b[1]-py)*(c[0]-px))*invArea, w1=((c[0]-px)*(a[1]-py)-(c[1]-py)*(a[0]-px))*invArea, w2=1.f-w0-w1;
      const float d=w0*a[2]+w1*b[2]+w2*c[2];
      // The pixel centre is guaranteed inside by `margin_`, but a barycentric extrapolation error must never make an occluder nearer than it is: use the farthest vertex bound.
      const float lo=std::min({a[2],b[2],c[2]}), hi=std::max({a[2],b[2],c[2]});
      const float dd=std::min(std::max(d,lo),hi);
      if(dd>row[x]) row[x]=dd; } }
}
void OcclusionCuller::addOccluder(const Mat4& world,const AABB& lb,float inset){
  const Vec3 c{(lb.min.x+lb.max.x)*.5f,(lb.min.y+lb.max.y)*.5f,(lb.min.z+lb.max.z)*.5f}; const Vec3 h{(lb.max.x-lb.min.x)*.5f*inset,(lb.max.y-lb.min.y)*.5f*inset,(lb.max.z-lb.min.z)*.5f*inset};
  if(h.x<=0||h.y<=0||h.z<=0) return;
  const Mat4 M=vp_*world; float sc[8][3];
  for(int i=0;i<8;i++){ const Vec3 p{c.x+((i&1)?h.x:-h.x),c.y+((i&2)?h.y:-h.y),c.z+((i&4)?h.z:-h.z)}; float o[4]; clipOf(M,p,o);
    if(o[3]<=kNearW) return;                                    // touches/crosses the near plane or is behind: do not use it (conservative)
    const float iw=1.f/o[3]; sc[i][0]=(o[0]*iw*.5f+.5f)*(float)w_; sc[i][1]=(o[1]*iw*.5f+.5f)*(float)h_; sc[i][2]=iw; }
  // eye in the box's local space -> which faces look at the camera (only those can be nearest; they are rasterised as quads)
  const Mat4 inv=world.inverse(); const float* im=inv.m;
  const float le[3]={im[0]*eye_.x+im[4]*eye_.y+im[8]*eye_.z+im[12], im[1]*eye_.x+im[5]*eye_.y+im[9]*eye_.z+im[13], im[2]*eye_.x+im[6]*eye_.y+im[10]*eye_.z+im[14]};
  const float lo[3]={c.x-h.x,c.y-h.y,c.z-h.z}, hi[3]={c.x+h.x,c.y+h.y,c.z+h.z};
  bool front[3][2]; for(int A=0;A<3;A++){ front[A][0]=le[A]<lo[A]; front[A][1]=le[A]>hi[A]; }
  stats_.occluders++;
  for(int A=0;A<3;A++) for(int side=0;side<2;side++){ if(!front[A][side]) continue;
    const int B=(A+1)%3, C=(A+2)%3; const int a0=side?(1<<A):0;                       // quad cycle: (B0,C0) (B1,C0) (B1,C1) (B0,C1)
    const int q[4]={a0, a0|(1<<B), a0|(1<<B)|(1<<C), a0|(1<<C)};
    // edge i joins q[i] and q[i+1]; its neighbour face lies on the axis that stays fixed along the edge (other than A)
    float m[4]; for(int i=0;i<4;i++){ const int p=q[i], r=q[(i+1)&3]; const int d=p^r; const int fixedAxis=(d==(1<<B))?C:B; const int nside=(p>>fixedAxis)&1;
      m[i]=front[fixedAxis][nside]?-.5f:margin_; }                                     // edge shared with another front face: interior, overlap instead of shrinking
    const float t0m[3]={m[0],m[1],-.5f}, t1m[3]={-.5f,m[2],m[3]};
    tri(sc[q[0]],sc[q[1]],sc[q[2]],t0m); tri(sc[q[0]],sc[q[2]],sc[q[3]],t1m); }
}
bool OcclusionCuller::isOccluded(const AABB& b) const {
  stats_.tested++;
  float minx=1e30f,miny=1e30f,maxx=-1e30f,maxy=-1e30f,nearest=0.f;
  for(int i=0;i<8;i++){ const Vec3 p{(i&1)?b.max.x:b.min.x,(i&2)?b.max.y:b.min.y,(i&4)?b.max.z:b.min.z}; float o[4]; clipOf(vp_,p,o);
    if(o[3]<=kNearW) return false;
    const float iw=1.f/o[3]; const float sx=(o[0]*iw*.5f+.5f)*(float)w_, sy=(o[1]*iw*.5f+.5f)*(float)h_;
    minx=std::min(minx,sx); maxx=std::max(maxx,sx); miny=std::min(miny,sy); maxy=std::max(maxy,sy); nearest=std::max(nearest,iw); }
  const int x0=std::max(0,(int)std::floor(minx)-1), x1=std::min((int)w_-1,(int)std::ceil(maxx)+1), y0=std::max(0,(int)std::floor(miny)-1), y1=std::min((int)h_-1,(int)std::ceil(maxy)+1);
  if(x0>x1||y0>y1) return false;                                  // entirely off-screen: the frustum test owns that decision
  const float need=nearest*1.002f;                                 // occluder must be strictly nearer than the nearest corner
  for(int y=y0;y<=y1;y++){ const float* row=&buf_[(size_t)y*w_]; for(int x=x0;x<=x1;x++) if(row[x]<=need) return false; }
  stats_.occluded++; return true;
}

}
