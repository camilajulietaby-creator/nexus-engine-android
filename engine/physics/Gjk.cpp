#include "Gjk.h"
#include <algorithm>
namespace nx::phys {
Vec3 Convex::support(Vec3 d)const{
  switch(kind){
    case Point: return v[0];
    case Segment: return dot(v[1]-v[0],d)>=0?v[1]:v[0];
    case Tri: { Vec3 b=v[0]; float bd=dot(v[0],d); for(int i=1;i<3;i++){ float x=dot(v[i],d); if(x>bd){ bd=x; b=v[i]; } } return b; }
    default: return c+a[0]*(dot(a[0],d)>=0?h.x:-h.x)+a[1]*(dot(a[1],d)>=0?h.y:-h.y)+a[2]*(dot(a[2],d)>=0?h.z:-h.z); } }
Vec3 Convex::center()const{ switch(kind){ case Point: return v[0]; case Segment: return (v[0]+v[1])*.5f; case Tri: return (v[0]+v[1]+v[2])*(1.f/3.f); default: return c; } }
bool makeConvex(const ShapeRef& r,Convex& o){
  const ShapeDesc& s=*r.s; o=Convex();
  switch(s.type){
    case ShapeType::Sphere: o.kind=Convex::Point; o.v[0]=r.pose.p; o.margin=s.radius; return true;
    case ShapeType::Capsule: { Vec3 ax=r.pose.q.rotate({0,s.height*.5f-s.radius,0}); o.kind=Convex::Segment; o.v[0]=r.pose.p-ax; o.v[1]=r.pose.p+ax; o.margin=s.radius; return true; }
    case ShapeType::Box: o.kind=Convex::Box; o.c=r.pose.p; o.h=s.halfExtents; o.a[0]=r.pose.q.rotate({1,0,0}); o.a[1]=r.pose.q.rotate({0,1,0}); o.a[2]=r.pose.q.rotate({0,0,1}); return true;
    default: return false; } }
Convex makeTriangle(Vec3 a,Vec3 b,Vec3 c){ Convex o; o.kind=Convex::Tri; o.v[0]=a; o.v[1]=b; o.v[2]=c; return o; }

namespace {
struct SV { Vec3 w,a,b; float l=0; };
// Closest point to the origin on triangle (a,b,c) with barycentric weights; returns the number of vertices kept (idx = which).
int triClosest(Vec3 a,Vec3 b,Vec3 c,float bary[3],int idx[3],Vec3& out){
  Vec3 ab=b-a,ac=c-a,ap=-a; float d1=dot(ab,ap),d2=dot(ac,ap);
  auto one=[&](int i,Vec3 p){ idx[0]=i; bary[0]=1; out=p; return 1; };
  if(d1<=0&&d2<=0) return one(0,a);
  Vec3 bp=-b; float d3=dot(ab,bp),d4=dot(ac,bp); if(d3>=0&&d4<=d3) return one(1,b);
  float vc=d1*d4-d3*d2; if(vc<=0&&d1>=0&&d3<=0){ float v=d1/(d1-d3); idx[0]=0; idx[1]=1; bary[0]=1-v; bary[1]=v; out=a+ab*v; return 2; }
  Vec3 cp=-c; float d5=dot(ab,cp),d6=dot(ac,cp); if(d6>=0&&d5<=d6) return one(2,c);
  float vb=d5*d2-d1*d6; if(vb<=0&&d2>=0&&d6<=0){ float w=d2/(d2-d6); idx[0]=0; idx[1]=2; bary[0]=1-w; bary[1]=w; out=a+ac*w; return 2; }
  float va=d3*d6-d5*d4; if(va<=0&&(d4-d3)>=0&&(d5-d6)>=0){ float w=(d4-d3)/((d4-d3)+(d5-d6)); idx[0]=1; idx[1]=2; bary[0]=1-w; bary[1]=w; out=b+(c-b)*w; return 2; }
  float den=1.f/(va+vb+vc); float v=vb*den,w=vc*den; idx[0]=0; idx[1]=1; idx[2]=2; bary[0]=1-v-w; bary[1]=v; bary[2]=w; out=a+ab*v+ac*w; return 3; }

// Reduces the simplex to the feature closest to the origin. Returns false when the origin is inside a tetrahedron.
bool reduce(SV* s,int& n,Vec3& closest){
  if(n==1){ s[0].l=1; closest=s[0].w; return true; }
  if(n==2){ Vec3 e=s[1].w-s[0].w; float d=dot(e,e); float t=d>1e-20f?-dot(s[0].w,e)/d:0;
    if(t<=0){ s[0].l=1; n=1; closest=s[0].w; } else if(t>=1){ s[0]=s[1]; s[0].l=1; n=1; closest=s[0].w; } else { s[0].l=1-t; s[1].l=t; closest=s[0].w+e*t; } return true; }
  if(n==3){ float b[3]; int idx[3]; int k=triClosest(s[0].w,s[1].w,s[2].w,b,idx,closest); SV t[3]; for(int i=0;i<k;i++){ t[i]=s[idx[i]]; t[i].l=b[i]; } for(int i=0;i<k;i++) s[i]=t[i]; n=k; return true; }
  // tetrahedron: test each face, origin outside if on the opposite side of the 4th vertex
  float best=1e30f; bool inside=true,degenerate=false; SV bs[3]; int bn=0; Vec3 bc{};
  static const int F[4][4]={{0,1,2,3},{0,1,3,2},{0,2,3,1},{1,2,3,0}};
  for(auto& f:F){ Vec3 a=s[f[0]].w,b=s[f[1]].w,c=s[f[2]].w,d=s[f[3]].w; Vec3 nn=cross(b-a,c-a); float sd=dot(nn,d-a),so=dot(nn,-a);
    bool flat=std::fabs(sd)<=1e-5f*length(nn)*length(d-a)+1e-20f;           // (nearly) coplanar simplex: cannot enclose the origin
    if(flat) degenerate=true;
    if(flat||sd*so<0){ if(!flat) inside=false; float bw[3]; int idx[3]; Vec3 cp; int k=triClosest(a,b,c,bw,idx,cp); float dd=dot(cp,cp);
      if(dd<best){ best=dd; bn=k; bc=cp; for(int i=0;i<k;i++){ bs[i]=s[f[idx[i]]]; bs[i].l=bw[i]; } } } }
  if(degenerate) inside=false;
  if(inside) return false;
  for(int i=0;i<bn;i++) s[i]=bs[i]; n=bn; closest=bc; return true; }
}

GjkResult gjkDistance(const Convex& A,const Convex& B,Vec3 shift){
  GjkResult r; SV s[4]; int n=1;
  auto sup=[&](Vec3 d){ SV v; v.a=A.support(d)+shift; v.b=B.support(-d); v.w=v.a-v.b; return v; };
  Vec3 d0=(A.center()+shift)-B.center(); if(lengthSq(d0)<1e-12f) d0={1,0,0};
  s[0]=sup(d0); Vec3 closest=s[0].w; s[0].l=1;
  for(int it=0;it<64;it++){
    float d2=dot(closest,closest); if(d2<1e-14f){ r.overlap=true; break; }
    Vec3 dir=-closest; SV w=sup(dir);
    if(d2-dot(closest,w.w)<=1e-6f*d2) break;                                // no further progress
    bool dup=false; for(int i=0;i<n;i++) if(lengthSq(s[i].w-w.w)<1e-14f) dup=true; if(dup) break;
    s[n++]=w; if(!reduce(s,n,closest)){ r.overlap=true; break; } }
  if(r.overlap){ r.distance=0; r.pA=r.pB=A.center()+shift; r.normal={0,1,0}; return r; }
  Vec3 pa{},pb{}; for(int i=0;i<n;i++){ pa=pa+s[i].a*s[i].l; pb=pb+s[i].b*s[i].l; }
  r.pA=pa; r.pB=pb; r.distance=length(pb-pa); r.normal=r.distance>1e-9f?(pb-pa)*(1.f/r.distance):Vec3{0,1,0}; return r; }

bool sweepConvexConvex(const Convex& M,const Convex& T,Vec3 disp,float skin,SweepHit& hit){
  float t=0; const float rr=M.margin+T.margin; const float eps=std::max(1e-9f,1e-4f*length(disp));   // normals carry ~1e-7 noise: ignore near-parallel motion
  for(int it=0;it<48;it++){
    GjkResult g=gjkDistance(M,T,disp*t); float dist=g.distance-rr;
    float closing=dot(disp,g.normal);
    if(!g.overlap&&dist<=skin+2e-5f&&t==0&&closing<=eps) return false;          // already touching but not approaching (sliding / separating)
    if(g.overlap||dist<=skin+2e-5f){
      hit.hit=true; hit.toi=t; hit.distance=g.overlap?0.f:dist; hit.normal=-g.normal; hit.point=g.pB-g.normal*T.margin; if(g.overlap) hit.normal=normalize(-disp); return true; }
    if(closing<=eps) return false;
    float step=(dist-skin)/closing; if(step<2e-7f){ hit.hit=true; hit.toi=t; hit.distance=dist; hit.normal=-g.normal; hit.point=g.pB-g.normal*T.margin; return true; }   // below float resolution of t: treat as touching
    t+=step; if(t>1) return false; }
  return false; }

bool sweepShape(const ShapeRef& mover,Vec3 disp,const ShapeRef& target,float skin,SweepHit& hit){
  Convex M; if(!makeConvex(mover,M)) return false; hit=SweepHit(); const ShapeDesc& ts=*target.s;
  if(ts.type==ShapeType::Plane){
    Vec3 n=target.pose.q.rotate({0,1,0}); Vec3 sp=M.support(-n); float h0=dot(sp-target.pose.p,n)-M.margin; float dn=dot(disp,n);
    if(h0<=skin){ if(dn>=0) return false; hit.hit=true; hit.toi=0; hit.normal=n; hit.point=sp-n*M.margin; hit.distance=h0; return true; }
    if(dn>=0) return false; float t=(h0-skin)/-dn; if(t>1) return false;
    hit.hit=true; hit.toi=t; hit.normal=n; hit.point=sp+disp*t-n*M.margin; hit.distance=skin; return true; }
  if(ts.type==ShapeType::Mesh){
    AABB mb=shapeAABB(*mover.s,mover.pose); mb=aabbUnion(mb,{mb.min+disp,mb.max+disp}); mb=aabbFatten(mb,skin+1e-3f);
    Vec3 lo{1e30f,1e30f,1e30f},hi{-1e30f,-1e30f,-1e30f}; Quat qi=target.pose.q.conjugate(); Vec3 sc=ts.meshScale;
    for(int i=0;i<8;i++){ Vec3 p{(i&1)?mb.max.x:mb.min.x,(i&2)?mb.max.y:mb.min.y,(i&4)?mb.max.z:mb.min.z}; Vec3 l=qi.rotate(p-target.pose.p); l={l.x/sc.x,l.y/sc.y,l.z/sc.z}; lo=vmin(lo,l); hi=vmax(hi,l); }
    bool any=false; SweepHit best; best.toi=2;
    ts.mesh->query({lo,hi},[&](uint32_t ti){ Vec3 a,b,c; ts.mesh->tri(ti,a,b,c);
      auto W=[&](Vec3 v){ return target.pose.toWorld({v.x*sc.x,v.y*sc.y,v.z*sc.z}); };
      SweepHit h; if(sweepConvexConvex(M,makeTriangle(W(a),W(b),W(c)),disp,skin,h)&&h.toi<best.toi){ best=h; any=true; } });
    if(any){ hit=best; return true; } return false; }
  Convex T; if(!makeConvex(target,T)) return false; return sweepConvexConvex(M,T,disp,skin,hit); }
}
