#include "Narrowphase.h"
#include <algorithm>
namespace nx::phys {
// ================================================================================================ helpers
Vec3 closestPointOnSegment(Vec3 a,Vec3 b,Vec3 p,float* tOut){
  Vec3 ab=b-a; float d=dot(ab,ab); float t=d>1e-20f?clampf(dot(p-a,ab)/d,0,1):0; if(tOut) *tOut=t; return a+ab*t; }
Vec3 closestPointOnTriangle(Vec3 p,Vec3 a,Vec3 b,Vec3 c){     // Ericson, Real-Time Collision Detection 5.1.5
  Vec3 ab=b-a,ac=c-a,ap=p-a; float d1=dot(ab,ap),d2=dot(ac,ap); if(d1<=0&&d2<=0) return a;
  Vec3 bp=p-b; float d3=dot(ab,bp),d4=dot(ac,bp); if(d3>=0&&d4<=d3) return b;
  float vc=d1*d4-d3*d2; if(vc<=0&&d1>=0&&d3<=0){ float v=d1/(d1-d3); return a+ab*v; }
  Vec3 cp=p-c; float d5=dot(ab,cp),d6=dot(ac,cp); if(d6>=0&&d5<=d6) return c;
  float vb=d5*d2-d1*d6; if(vb<=0&&d2>=0&&d6<=0){ float w=d2/(d2-d6); return a+ac*w; }
  float va=d3*d6-d5*d4; if(va<=0&&(d4-d3)>=0&&(d5-d6)>=0){ float w=(d4-d3)/((d4-d3)+(d5-d6)); return b+(c-b)*w; }
  float den=1.f/(va+vb+vc); float v=vb*den,w=vc*den; return a+ab*v+ac*w; }
float closestSegmentSegment(Vec3 p1,Vec3 q1,Vec3 p2,Vec3 q2,float& s,float& t,Vec3& c1,Vec3& c2){   // Ericson 5.1.9
  Vec3 d1=q1-p1,d2=q2-p2,r=p1-p2; float a=dot(d1,d1),e=dot(d2,d2),f=dot(d2,r);
  if(a<=1e-20f&&e<=1e-20f){ s=t=0; c1=p1; c2=p2; return dot(c1-c2,c1-c2); }
  if(a<=1e-20f){ s=0; t=clampf(f/e,0,1); }
  else { float c=dot(d1,r);
    if(e<=1e-20f){ t=0; s=clampf(-c/a,0,1); }
    else { float b=dot(d1,d2),den=a*e-b*b; s=den>1e-12f*a*e?clampf((b*f-c*e)/den,0,1):0; t=(b*s+f)/e;
      if(t<0){ t=0; s=clampf(-c/a,0,1); } else if(t>1){ t=1; s=clampf((b-c)/a,0,1); } } }
  c1=p1+d1*s; c2=p2+d2*t; return dot(c1-c2,c1-c2); }

namespace {
struct Axes { Vec3 a[3]; Vec3 c; Vec3 h; };
Axes boxAxes(const ShapeRef& r){ Axes x; x.c=r.pose.p; x.h=r.s->halfExtents; x.a[0]=r.pose.q.rotate({1,0,0}); x.a[1]=r.pose.q.rotate({0,1,0}); x.a[2]=r.pose.q.rotate({0,0,1}); return x; }
void capsuleEnds(const ShapeRef& r,Vec3& a,Vec3& b){ Vec3 ax=r.pose.q.rotate({0,r.s->height*.5f-r.s->radius,0}); a=r.pose.p-ax; b=r.pose.p+ax; }
Vec3 planeNormal(const ShapeRef& r){ return r.pose.q.rotate({0,1,0}); }

// Fixed-capacity contact collector used while gathering mesh triangles; replaces the shallowest entry when full.
struct Buf { static constexpr int N=32; ContactPoint p[N]; int n=0;
  void add(const ContactPoint& c){ if(n<N){ p[n++]=c; return; } int w=0; for(int i=1;i<N;i++) if(p[i].separation>p[w].separation) w=i; if(c.separation<p[w].separation) p[w]=c; } };
void reduce(const Buf& b,ContactSet& out){
  out.count=0; if(!b.n) return;
  if(b.n<=kMaxContacts){ for(int i=0;i<b.n;i++) out.pts[out.count++]=b.p[i]; return; }
  bool used[Buf::N]={}; int sel[4]; int k=0; int i0=0; for(int i=1;i<b.n;i++) if(b.p[i].separation<b.p[i0].separation) i0=i; sel[k++]=i0; used[i0]=true;
  int i1=-1; float best=-1; for(int i=0;i<b.n;i++) if(!used[i]){ float d=lengthSq(b.p[i].pA-b.p[i0].pA); if(d>best){ best=d; i1=i; } } sel[k++]=i1; used[i1]=true;
  int i2=-1; best=-1; Vec3 e=b.p[i1].pA-b.p[i0].pA;
  for(int i=0;i<b.n;i++) if(!used[i]){ float d=lengthSq(cross(e,b.p[i].pA-b.p[i0].pA)); if(d>best){ best=d; i2=i; } } sel[k++]=i2; used[i2]=true;
  Vec3 cen=(b.p[i0].pA+b.p[i1].pA+b.p[i2].pA)*(1.f/3.f); int i3=-1; best=-1;
  for(int i=0;i<b.n;i++) if(!used[i]){ float d=lengthSq(b.p[i].pA-cen); if(d>best){ best=d; i3=i; } } sel[k++]=i3;
  for(int i=0;i<4;i++) out.pts[out.count++]=b.p[sel[i]]; }
ContactPoint mk(Vec3 pA,Vec3 pB,Vec3 n,float sep){ ContactPoint c; c.pA=pA; c.pB=pB; c.normal=n; c.separation=sep; return c; }

// sphere (centre c, radius r) as A  vs point q on B's surface with outward B->A direction d (unnormalised, may be ~0 -> fallback normal)
bool sphereVsPoint(Vec3 c,float r,Vec3 q,Vec3 fallbackBtoA,float margin,Buf& out){
  Vec3 d=c-q; float dist=length(d); float sep=dist-r; if(sep>margin) return false;
  Vec3 nBA=dist>1e-6f?d*(1.f/dist):fallbackBtoA; Vec3 nAB=-nBA; out.add(mk(c+nAB*r,q,nAB,sep)); return true; }

// sphere A (cA,rA) vs sphere B (cB,rB); also used for sphere vs capsule axis point. fallback = direction used when the centres coincide
bool sphereSphere(Vec3 cA,float rA,Vec3 cB,float rB,Vec3 fallbackAB,float margin,Buf& out){
  Vec3 d=cB-cA; float dist=length(d); float sep=dist-(rA+rB); if(sep>margin) return false;
  Vec3 n=dist>1e-6f?d*(1.f/dist):fallbackAB; out.add(mk(cA+n*rA,cB-n*rB,n,sep)); return true; }

// ---- sphere (A) vs box (B): returns closest feature info. nAB = sphere->box ----
bool sphereBox(Vec3 c,float r,const Axes& B,float margin,Buf& out){
  Vec3 d=c-B.c; float l[3]={dot(d,B.a[0]),dot(d,B.a[1]),dot(d,B.a[2])}; float h[3]={B.h.x,B.h.y,B.h.z}; float q[3]; bool inside=true;
  for(int i=0;i<3;i++){ q[i]=clampf(l[i],-h[i],h[i]); if(std::fabs(l[i])>h[i]) inside=false; }
  if(!inside){ Vec3 qw=B.c+B.a[0]*q[0]+B.a[1]*q[1]+B.a[2]*q[2]; return sphereVsPoint(c,r,qw,{0,1,0},margin,out); }
  int ax=0; float best=h[0]-std::fabs(l[0]); for(int i=1;i<3;i++){ float v=h[i]-std::fabs(l[i]); if(v<best){ best=v; ax=i; } }
  float sgn=l[ax]>=0?1.f:-1.f; Vec3 nBA=B.a[ax]*sgn;                         // outward face normal on the sphere's side
  Vec3 qw=c+nBA*best;                                                           // surface point of the box along the face normal
  Vec3 nAB=-nBA; out.add(mk(c+nAB*r,qw,nAB,-best-r)); return true; }

// ---- polygon clipping (Sutherland-Hodgman) against the side planes of a reference face ----
struct Poly { Vec3 v[16]; int n=0; };
void clipPlane(Poly& p,Vec3 n,float d){     // keep points with dot(n,x) <= d
  Poly o; for(int i=0;i<p.n;i++){ Vec3 a=p.v[i],b=p.v[(i+1)%p.n]; float da=dot(n,a)-d,db=dot(n,b)-d;
    if(da<=0&&o.n<16) o.v[o.n++]=a;
    if((da<0&&db>0)||(da>0&&db<0)){ float t=da/(da-db); if(o.n<16) o.v[o.n++]=a+(b-a)*t; } }
  p=o; }
// Reference box face: centre fc, outward normal n, side axes u,v with half sizes hu,hv. Poly = incident polygon. Emits contacts with
// reference on A (refIsA) or on B. sepOf = height above the face plane.
void clipToFace(Poly poly,Vec3 fc,Vec3 n,Vec3 u,float hu,Vec3 v,float hv,bool refIsA,float margin,Buf& out){
  clipPlane(poly,u,dot(u,fc)+hu); clipPlane(poly,-u,dot(-u,fc)+hu); clipPlane(poly,v,dot(v,fc)+hv); clipPlane(poly,-v,dot(-v,fc)+hv);
  for(int i=0;i<poly.n;i++){ Vec3 p=poly.v[i]; float d=dot(p-fc,n); if(d>margin) continue; Vec3 onRef=p-n*d;
    if(refIsA) out.add(mk(onRef,p,n,d)); else out.add(mk(p,onRef,-n,d)); } }

// ---- box vs box ----
void boxBox(const Axes& A,const Axes& B,float margin,Buf& out){
  Vec3 t=B.c-A.c; float hA[3]={A.h.x,A.h.y,A.h.z},hB[3]={B.h.x,B.h.y,B.h.z};
  float bestFace=-1e30f; int faceIdx=-1; Vec3 faceL{};            // face axes
  float bestEdge=-1e30f; int ei=-1,ej=-1; Vec3 edgeL{};
  auto test=[&](Vec3 L,float& sepOut,Vec3& Lout)->bool{
    float rA=0,rB=0; for(int k=0;k<3;k++){ rA+=hA[k]*std::fabs(dot(A.a[k],L)); rB+=hB[k]*std::fabs(dot(B.a[k],L)); }
    float proj=dot(t,L); if(proj<0){ proj=-proj; L=-L; } sepOut=proj-(rA+rB); Lout=L; return sepOut<=margin; };
  for(int k=0;k<6;k++){ Vec3 L=k<3?A.a[k]:B.a[k-3]; float s; Vec3 Lo; if(!test(L,s,Lo)) return; if(s>bestFace){ bestFace=s; faceIdx=k; faceL=Lo; } }
  for(int i=0;i<3;i++) for(int j=0;j<3;j++){ Vec3 L=cross(A.a[i],B.a[j]); float l=length(L); if(l<1e-4f) continue; L=L*(1.f/l);
    float s; Vec3 Lo; if(!test(L,s,Lo)) return; if(s>bestEdge){ bestEdge=s; ei=i; ej=j; edgeL=Lo; } }
  if(ei>=0&&bestEdge>bestFace+1e-3f){                              // edge-edge contact
    Vec3 pa=A.c,pb=B.c; for(int k=0;k<3;k++){ if(k!=ei) pa=pa+A.a[k]*(dot(A.a[k],edgeL)>=0?hA[k]:-hA[k]); if(k!=ej) pb=pb-B.a[k]*(dot(B.a[k],edgeL)>=0?hB[k]:-hB[k]); }
    float s,u; Vec3 c1,c2; closestSegmentSegment(pa-A.a[ei]*hA[ei],pa+A.a[ei]*hA[ei],pb-B.a[ej]*hB[ej],pb+B.a[ej]*hB[ej],s,u,c1,c2);
    out.add(mk(c1,c2,edgeL,dot(c2-c1,edgeL))); return; }
  bool refIsA=faceIdx<3; const Axes& R=refIsA?A:B; const Axes& I=refIsA?B:A; int k=refIsA?faceIdx:faceIdx-3;
  Vec3 n=refIsA?faceL:-faceL;                                      // outward normal of the reference box face, towards the incident box
  const float* hr=refIsA?hA:hB; const float* hi=refIsA?hB:hA;
  int ia=0; float mn=1e30f; for(int m=0;m<3;m++){ float d=dot(I.a[m],n); if(d<mn){ mn=d; ia=m; } if(-d<mn){ mn=-d; ia=m; } }
  float sgn=dot(I.a[ia],n)>0?-1.f:1.f;                              // incident face normal most opposite to n
  Vec3 fn=I.a[ia]*sgn; int u=(ia+1)%3,w=(ia+2)%3; Vec3 fc=I.c+fn*hi[ia]; Poly poly;
  poly.v[0]=fc+I.a[u]*hi[u]+I.a[w]*hi[w]; poly.v[1]=fc-I.a[u]*hi[u]+I.a[w]*hi[w]; poly.v[2]=fc-I.a[u]*hi[u]-I.a[w]*hi[w]; poly.v[3]=fc+I.a[u]*hi[u]-I.a[w]*hi[w]; poly.n=4;
  int ru=(k+1)%3,rv=(k+2)%3; Vec3 rc=R.c+n*hr[k];
  clipToFace(poly,rc,n,R.a[ru],hr[ru],R.a[rv],hr[rv],refIsA,margin,out); }

// ---- box vs triangle (A = box, B = triangle) ----
void boxTriangle(const Axes& B_,Vec3 v0,Vec3 v1,Vec3 v2,float margin,Buf& out){
  Vec3 tv[3]={v0,v1,v2}; Vec3 tn=cross(v1-v0,v2-v0); float tl=length(tn); if(tl<1e-12f) return; tn=tn*(1.f/tl);
  float h[3]={B_.h.x,B_.h.y,B_.h.z}; Vec3 te[3]={v1-v0,v2-v1,v0-v2};
  struct Best { float sep=-1e30f; Vec3 L{}; int kind=-1; int i=0,j=0; } face,edge;     // L points box -> triangle
  auto test=[&](Vec3 L,Best& b,int kind,int i,int j)->bool{
    float r=0; for(int k=0;k<3;k++) r+=h[k]*std::fabs(dot(B_.a[k],L)); float c=dot(B_.c,L);
    float tmin=1e30f,tmax=-1e30f; for(int k=0;k<3;k++){ float p=dot(tv[k],L); tmin=std::min(tmin,p); tmax=std::max(tmax,p); }
    float g1=tmin-(c+r),g2=(c-r)-tmax; float s=std::max(g1,g2); if(s>margin) return false;
    if(s>b.sep){ b.sep=s; b.L=g1>=g2?L:-L; b.kind=kind; b.i=i; b.j=j; } return true; };
  if(!test(tn,face,0,0,0)) return;
  for(int k=0;k<3;k++) if(!test(B_.a[k],face,1,k,0)) return;
  for(int e=0;e<3;e++) for(int k=0;k<3;k++){ Vec3 L=cross(te[e],B_.a[k]); float l=length(L); if(l<1e-6f) continue; if(!test(L*(1.f/l),edge,2,e,k)) return; }
  if(edge.kind==2&&edge.sep>face.sep+1e-3f){
    Vec3 pa=B_.c; for(int m=0;m<3;m++) if(m!=edge.j) pa=pa+B_.a[m]*(dot(B_.a[m],edge.L)>=0?h[m]:-h[m]);
    float s,u; Vec3 c1,c2; Vec3 ea=tv[edge.i],eb=tv[(edge.i+1)%3];
    closestSegmentSegment(pa-B_.a[edge.j]*h[edge.j],pa+B_.a[edge.j]*h[edge.j],ea,eb,s,u,c1,c2); out.add(mk(c1,c2,edge.L,dot(c2-c1,edge.L))); return; }
  if(face.kind==1){                                                 // reference = box face (normal toward the triangle)
    Vec3 n=face.L; int k=face.i; int ru=(k+1)%3,rv=(k+2)%3; Poly poly; poly.v[0]=v0; poly.v[1]=v1; poly.v[2]=v2; poly.n=3;
    Vec3 rc=B_.c+n*h[k]; clipToFace(poly,rc,n,B_.a[ru],h[ru],B_.a[rv],h[rv],true,margin,out); if(out.n) return; }
  // reference = triangle face. nTB: triangle -> box.
  Vec3 nTB=dot(tn,B_.c-v0)>=0?tn:-tn; Vec3 nAB=-nTB; int added=0; float deepest=1e30f; Vec3 deepV{};
  for(int m=0;m<8;m++){ Vec3 v=B_.c+B_.a[0]*((m&1)?h[0]:-h[0])+B_.a[1]*((m&2)?h[1]:-h[1])+B_.a[2]*((m&4)?h[2]:-h[2]);
    float d=dot(v-v0,nTB); if(d<deepest){ deepest=d; deepV=v; } if(d>margin) continue; Vec3 q=v-nTB*d;
    Vec3 cp=closestPointOnTriangle(q,v0,v1,v2); if(lengthSq(cp-q)>1e-8f) continue; out.add(mk(v,q,nAB,d)); added++; }
  if(!added&&deepest<=margin){ Vec3 cp=closestPointOnTriangle(deepV,v0,v1,v2); Vec3 d=deepV-cp; float dist=length(d);
    out.add(mk(deepV,cp,nAB,dot(d,nTB)<0?-dist:dist)); } }

// ---- sphere / capsule vs triangle ----
void sphereTriangle(Vec3 c,float r,Vec3 a,Vec3 b,Vec3 cc,float margin,Buf& out){
  Vec3 q=closestPointOnTriangle(c,a,b,cc); Vec3 fn=normalize(cross(b-a,cc-a)); if(dot(fn,c-a)<0) fn=-fn;
  sphereVsPoint(c,r,q,fn,margin,out); }
void capsuleTriangle(Vec3 p0,Vec3 p1,float r,Vec3 a,Vec3 b,Vec3 c,float margin,Buf& out){
  Vec3 tn=cross(b-a,c-a); float tl=length(tn); if(tl<1e-12f) return; tn=tn*(1.f/tl);
  float d0=dot(p0-a,tn),d1=dot(p1-a,tn);
  if((d0>0)!=(d1>0)){                                              // axis crosses the plane: inside the triangle -> through-penetration
    float t=d0/(d0-d1); Vec3 x=p0+(p1-p0)*t; Vec3 cp=closestPointOnTriangle(x,a,b,c);
    if(lengthSq(cp-x)<1e-10f){ float m0=std::fabs(d0),m1=std::fabs(d1);
      // push out through the nearer side: normal points (capsule -> triangle) opposite to the side the near end is on
      Vec3 nBA=(m0<m1?(d0>0?tn:-tn):(d1>0?tn:-tn)); float depth=std::min(m0,m1)+r; Vec3 nAB=-nBA; out.add(mk(x+nAB*r,x,nAB,-depth)); return; } }
  float bestD=1e30f; Vec3 bs{},bt{};
  auto consider=[&](Vec3 s,Vec3 tp){ float d=lengthSq(s-tp); if(d<bestD){ bestD=d; bs=s; bt=tp; } };
  consider(p0,closestPointOnTriangle(p0,a,b,c)); consider(p1,closestPointOnTriangle(p1,a,b,c));
  Vec3 ev[3][2]={{a,b},{b,c},{c,a}}; for(auto& e:ev){ float s,t; Vec3 c1,c2; closestSegmentSegment(p0,p1,e[0],e[1],s,t,c1,c2); consider(c1,c2); }
  Vec3 fn=dot(tn,bs-a)>=0?tn:-tn; sphereVsPoint(bs,r,bt,fn,margin,out); }

// ---- mesh helpers ----
struct MeshXf { const ShapeDesc* s; Pose pose; Vec3 world(Vec3 v)const{ return pose.toWorld({v.x*s->meshScale.x,v.y*s->meshScale.y,v.z*s->meshScale.z}); } };
AABB toMeshLocal(const MeshXf& m,const AABB& w){
  Vec3 lo{1e30f,1e30f,1e30f},hi{-1e30f,-1e30f,-1e30f}; Quat qi=m.pose.q.conjugate();
  for(int i=0;i<8;i++){ Vec3 p{(i&1)?w.max.x:w.min.x,(i&2)?w.max.y:w.min.y,(i&4)?w.max.z:w.min.z}; Vec3 l=qi.rotate(p-m.pose.p);
    l={l.x/m.s->meshScale.x,l.y/m.s->meshScale.y,l.z/m.s->meshScale.z}; lo=vmin(lo,l); hi=vmax(hi,l); }
  return {lo,hi}; }
template<class F> void forTriangles(const MeshXf& m,const AABB& worldBox,F&& fn){
  AABB lb=toMeshLocal(m,worldBox); m.s->mesh->query(lb,[&](uint32_t t){ Vec3 a,b,c; m.s->mesh->tri(t,a,b,c); fn(m.world(a),m.world(b),m.world(c)); }); }
}   // namespace

// ================================================================================================ dispatch
int collide(const ShapeRef& A,const ShapeRef& B,float margin,ContactSet& out){
  out.count=0; Buf buf; const ShapeType ta=A.s->type,tb=B.s->type;
  if(ta>tb){ ShapeRef a2=B,b2=A; int n=collide(a2,b2,margin,out); for(int i=0;i<n;i++){ ContactPoint& c=out.pts[i]; std::swap(c.pA,c.pB); c.normal=-c.normal; } return n; }
  const float margin2=margin;
  switch(ta){
    case ShapeType::Sphere: {
      Vec3 c=A.pose.p; float r=A.s->radius;
      switch(tb){
        case ShapeType::Sphere: sphereSphere(c,r,B.pose.p,B.s->radius,{0,1,0},margin2,buf); break;
        case ShapeType::Capsule: { Vec3 e0,e1; capsuleEnds(B,e0,e1); Vec3 q=closestPointOnSegment(e0,e1,c); sphereSphere(c,r,q,B.s->radius,{0,1,0},margin2,buf); break; }
        case ShapeType::Box: sphereBox(c,r,boxAxes(B),margin2,buf); break;
        case ShapeType::Plane: { Vec3 n=planeNormal(B); float d=dot(c-B.pose.p,n); float sep=d-r; if(sep<=margin2) buf.add(mk(c-n*r,c-n*d,-n,sep)); break; }
        default: { MeshXf m{B.s,B.pose}; AABB w{c-Vec3{r+margin2,r+margin2,r+margin2},c+Vec3{r+margin2,r+margin2,r+margin2}};
          forTriangles(m,w,[&](Vec3 a,Vec3 b,Vec3 cc){ sphereTriangle(c,r,a,b,cc,margin2,buf); }); break; } }
      break; }
    case ShapeType::Capsule: {
      Vec3 p0,p1; capsuleEnds(A,p0,p1); float r=A.s->radius;
      switch(tb){
        case ShapeType::Capsule: { Vec3 q0,q1; capsuleEnds(B,q0,q1); float rb=B.s->radius; float s,t; Vec3 c1,c2; closestSegmentSegment(p0,p1,q0,q1,s,t,c1,c2);
          Vec3 d1=p1-p0,d2=q1-q0; bool par=lengthSq(cross(d1,d2))<1e-6f*lengthSq(d1)*lengthSq(d2);
          auto addPair=[&](Vec3 sa,Vec3 sb){ Vec3 d=sb-sa; float dl=length(d); Vec3 n=dl>1e-6f?d*(1.f/dl):perpendicular(d1); float sep=dl-(r+rb); if(sep<=margin2) buf.add(mk(sa+n*r,sb-n*rb,n,sep)); };
          if(par&&lengthSq(d1)>1e-12f){ float l2=dot(d1,d1); float t0=clampf(dot(q0-p0,d1)/l2,0,1),t1=clampf(dot(q1-p0,d1)/l2,0,1); if(t0>t1) std::swap(t0,t1);
            if(t1-t0>1e-4f){ for(int k=0;k<2;k++){ Vec3 sa=p0+d1*(k?t1:t0); Vec3 sb=closestPointOnSegment(q0,q1,sa); addPair(sa,sb); } } else addPair(c1,c2); }
          else addPair(c1,c2); break; }
        case ShapeType::Box: { Axes bx=boxAxes(B); Vec3 d=p1-p0; float lo=0,hi=1;      // ternary search of the closest point (distance to a convex set is convex along the segment)
          auto f=[&](float t){ Vec3 p=p0+d*t; Vec3 l=p-bx.c; Vec3 q=bx.c; float hh[3]={bx.h.x,bx.h.y,bx.h.z}; for(int k=0;k<3;k++) q=q+bx.a[k]*clampf(dot(l,bx.a[k]),-hh[k],hh[k]); return lengthSq(p-q); };
          for(int it=0;it<40;it++){ float m1=lo+(hi-lo)/3,m2=hi-(hi-lo)/3; if(f(m1)<f(m2)) hi=m2; else lo=m1; }
          float ts[3]={0,1,(lo+hi)*.5f}; int nts=3; if(ts[2]<.02f||ts[2]>.98f) nts=2;
          for(int k=0;k<nts;k++) sphereBox(p0+d*ts[k],r,bx,margin2,buf); break; }
        case ShapeType::Plane: { Vec3 n=planeNormal(B); for(Vec3 c:{p0,p1}){ float d=dot(c-B.pose.p,n); float sep=d-r; if(sep<=margin2) buf.add(mk(c-n*r,c-n*d,-n,sep)); } break; }
        default: { MeshXf m{B.s,B.pose}; AABB w=shapeAABB(*A.s,A.pose); w=aabbFatten(w,margin2);
          forTriangles(m,w,[&](Vec3 a,Vec3 b,Vec3 cc){ capsuleTriangle(p0,p1,r,a,b,cc,margin2,buf); }); break; } }
      break; }
    case ShapeType::Box: {
      switch(tb){
        case ShapeType::Box: boxBox(boxAxes(A),boxAxes(B),margin2,buf); break;
        case ShapeType::Plane: { Axes bx=boxAxes(A); Vec3 n=planeNormal(B); float h[3]={bx.h.x,bx.h.y,bx.h.z};
          for(int m=0;m<8;m++){ Vec3 v=bx.c+bx.a[0]*((m&1)?h[0]:-h[0])+bx.a[1]*((m&2)?h[1]:-h[1])+bx.a[2]*((m&4)?h[2]:-h[2]); float d=dot(v-B.pose.p,n); if(d<=margin2) buf.add(mk(v,v-n*d,-n,d)); } break; }
        default: { MeshXf m{B.s,B.pose}; Axes bx=boxAxes(A); AABB w=aabbFatten(shapeAABB(*A.s,A.pose),margin2);
          forTriangles(m,w,[&](Vec3 a,Vec3 b,Vec3 cc){ boxTriangle(bx,a,b,cc,margin2,buf); }); break; } }
      break; }
    default: break;       // plane vs plane / mesh, mesh vs mesh: static geometry never collides with itself
  }
  reduce(buf,out); return out.count; }
}
