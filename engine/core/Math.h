#pragma once
#include <cmath>
#include <algorithm>
#include "SimdMath.h"
namespace nx {
constexpr float kPi = 3.14159265358979323846f;
struct Vec3 {
  float x=0,y=0,z=0;
  Vec3 operator+(Vec3 o)const{return {x+o.x,y+o.y,z+o.z};}
  Vec3 operator-(Vec3 o)const{return {x-o.x,y-o.y,z-o.z};}
  Vec3 operator*(float s)const{return {x*s,y*s,z*s};}
};
inline float dot(Vec3 a,Vec3 b){return a.x*b.x+a.y*b.y+a.z*b.z;}
inline Vec3 cross(Vec3 a,Vec3 b){return {a.y*b.z-a.z*b.y,a.z*b.x-a.x*b.z,a.x*b.y-a.y*b.x};}
inline float length(Vec3 a){return std::sqrt(dot(a,a));}
inline Vec3 normalize(Vec3 a){float l=length(a);return l>0?a*(1.f/l):Vec3{};}
inline Vec3 vmin(Vec3 a,Vec3 b){return {std::min(a.x,b.x),std::min(a.y,b.y),std::min(a.z,b.z)};}
inline Vec3 vmax(Vec3 a,Vec3 b){return {std::max(a.x,b.x),std::max(a.y,b.y),std::max(a.z,b.z)};}

struct Quat {
  float x=0,y=0,z=0,w=1;
  static Quat fromAxisAngle(Vec3 axis,float rad){
    axis=normalize(axis);float s=std::sin(rad*.5f);
    return {axis.x*s,axis.y*s,axis.z*s,std::cos(rad*.5f)};
  }
  Quat operator*(const Quat&o)const{
    return {w*o.x+x*o.w+y*o.z-z*o.y, w*o.y-x*o.z+y*o.w+z*o.x,
            w*o.z+x*o.y-y*o.x+z*o.w, w*o.w-x*o.x-y*o.y-z*o.z};
  }
  Vec3 rotate(Vec3 v)const{ Vec3 u{x,y,z}; Vec3 t=cross(u,v)*2.f; return v+t*w+cross(u,t); }
  Quat conjugate()const{ return {-x,-y,-z,w}; }
  Quat normalized()const{ float l=std::sqrt(x*x+y*y+z*z+w*w); return l>0?Quat{x/l,y/l,z/l,w/l}:Quat{}; }
  // Euler angles in degrees, applied X then Y then Z (q = Rz*Ry*Rx), the convention used by the editor inspector.
  static Quat fromEulerDeg(Vec3 d){
    const float k=kPi/180.f*.5f; float cx=std::cos(d.x*k),sx=std::sin(d.x*k),cy=std::cos(d.y*k),sy=std::sin(d.y*k),cz=std::cos(d.z*k),sz=std::sin(d.z*k);
    return {sx*cy*cz-cx*sy*sz, cx*sy*cz+sx*cy*sz, cx*cy*sz-sx*sy*cz, cx*cy*cz+sx*sy*sz};
  }
  Vec3 toEulerDeg()const{
    Quat q=normalized(); const float r=180.f/kPi;
    float sinp=2.f*(q.w*q.y-q.z*q.x); sinp=std::max(-1.f,std::min(1.f,sinp));
    return {std::atan2(2.f*(q.w*q.x+q.y*q.z),1.f-2.f*(q.x*q.x+q.y*q.y))*r, std::asin(sinp)*r, std::atan2(2.f*(q.w*q.z+q.x*q.y),1.f-2.f*(q.y*q.y+q.z*q.z))*r};
  }
};

// Column-major: element (row r, col c) = m[c*4+r]  (same memory layout as Metal/simd float4x4).
struct Mat4 {
  float m[16]={1,0,0,0, 0,1,0,0, 0,0,1,0, 0,0,0,1};
  float& at(int r,int c){return m[c*4+r];}
  float at(int r,int c)const{return m[c*4+r];}
  Mat4 operator*(const Mat4&b)const{ Mat4 o; simd::mul4x4(m,b.m,o.m); return o; }      // Stage 10: NEON / SSE2 / scalar kernel (see SimdMath.h)
  Vec3 transformPoint(Vec3 p)const{
    return {at(0,0)*p.x+at(0,1)*p.y+at(0,2)*p.z+at(0,3),
            at(1,0)*p.x+at(1,1)*p.y+at(1,2)*p.z+at(1,3),
            at(2,0)*p.x+at(2,1)*p.y+at(2,2)*p.z+at(2,3)};
  }
  // Determinant of the upper-left 3x3 (the sign tells whether the transform mirrors).
  float det3()const{ return at(0,0)*(at(1,1)*at(2,2)-at(1,2)*at(2,1))-at(0,1)*(at(1,0)*at(2,2)-at(1,2)*at(2,0))+at(0,2)*(at(1,0)*at(2,1)-at(1,1)*at(2,0)); }
  // Stage 10: normal matrix = inverse-transpose of the upper 3x3, via cofactors (no general 4x4 inverse). Translation row / column are zero. Singular -> identity (as inverse() did).
  Mat4 normalMatrix(float det)const{
    Mat4 o; if(!(std::fabs(det)>=1e-12f)) return o; const float inv=1.f/det;
    o.at(0,0)=(at(1,1)*at(2,2)-at(1,2)*at(2,1))*inv; o.at(0,1)=(at(1,2)*at(2,0)-at(1,0)*at(2,2))*inv; o.at(0,2)=(at(1,0)*at(2,1)-at(1,1)*at(2,0))*inv;
    o.at(1,0)=(at(0,2)*at(2,1)-at(0,1)*at(2,2))*inv; o.at(1,1)=(at(0,0)*at(2,2)-at(0,2)*at(2,0))*inv; o.at(1,2)=(at(0,1)*at(2,0)-at(0,0)*at(2,1))*inv;
    o.at(2,0)=(at(0,1)*at(1,2)-at(0,2)*at(1,1))*inv; o.at(2,1)=(at(0,2)*at(1,0)-at(0,0)*at(1,2))*inv; o.at(2,2)=(at(0,0)*at(1,1)-at(0,1)*at(1,0))*inv; return o; }
  Mat4 normalMatrix()const{ return normalMatrix(det3()); }
  Mat4 transposed()const{ Mat4 o; for(int r=0;r<4;r++)for(int c=0;c<4;c++) o.at(r,c)=at(c,r); return o; }
  // General 4x4 inverse (cofactor expansion). Returns identity if singular; *ok reports success.
  Mat4 inverse(bool* ok=nullptr)const{
    const float* a=m; float i[16];
    i[0]=a[5]*a[10]*a[15]-a[5]*a[11]*a[14]-a[9]*a[6]*a[15]+a[9]*a[7]*a[14]+a[13]*a[6]*a[11]-a[13]*a[7]*a[10];
    i[4]=-a[4]*a[10]*a[15]+a[4]*a[11]*a[14]+a[8]*a[6]*a[15]-a[8]*a[7]*a[14]-a[12]*a[6]*a[11]+a[12]*a[7]*a[10];
    i[8]=a[4]*a[9]*a[15]-a[4]*a[11]*a[13]-a[8]*a[5]*a[15]+a[8]*a[7]*a[13]+a[12]*a[5]*a[11]-a[12]*a[7]*a[9];
    i[12]=-a[4]*a[9]*a[14]+a[4]*a[10]*a[13]+a[8]*a[5]*a[14]-a[8]*a[6]*a[13]-a[12]*a[5]*a[10]+a[12]*a[6]*a[9];
    i[1]=-a[1]*a[10]*a[15]+a[1]*a[11]*a[14]+a[9]*a[2]*a[15]-a[9]*a[3]*a[14]-a[13]*a[2]*a[11]+a[13]*a[3]*a[10];
    i[5]=a[0]*a[10]*a[15]-a[0]*a[11]*a[14]-a[8]*a[2]*a[15]+a[8]*a[3]*a[14]+a[12]*a[2]*a[11]-a[12]*a[3]*a[10];
    i[9]=-a[0]*a[9]*a[15]+a[0]*a[11]*a[13]+a[8]*a[1]*a[15]-a[8]*a[3]*a[13]-a[12]*a[1]*a[11]+a[12]*a[3]*a[9];
    i[13]=a[0]*a[9]*a[14]-a[0]*a[10]*a[13]-a[8]*a[1]*a[14]+a[8]*a[2]*a[13]+a[12]*a[1]*a[10]-a[12]*a[2]*a[9];
    i[2]=a[1]*a[6]*a[15]-a[1]*a[7]*a[14]-a[5]*a[2]*a[15]+a[5]*a[3]*a[14]+a[13]*a[2]*a[7]-a[13]*a[3]*a[6];
    i[6]=-a[0]*a[6]*a[15]+a[0]*a[7]*a[14]+a[4]*a[2]*a[15]-a[4]*a[3]*a[14]-a[12]*a[2]*a[7]+a[12]*a[3]*a[6];
    i[10]=a[0]*a[5]*a[15]-a[0]*a[7]*a[13]-a[4]*a[1]*a[15]+a[4]*a[3]*a[13]+a[12]*a[1]*a[7]-a[12]*a[3]*a[5];
    i[14]=-a[0]*a[5]*a[14]+a[0]*a[6]*a[13]+a[4]*a[1]*a[14]-a[4]*a[2]*a[13]-a[12]*a[1]*a[6]+a[12]*a[2]*a[5];
    i[3]=-a[1]*a[6]*a[11]+a[1]*a[7]*a[10]+a[5]*a[2]*a[11]-a[5]*a[3]*a[10]-a[9]*a[2]*a[7]+a[9]*a[3]*a[6];
    i[7]=a[0]*a[6]*a[11]-a[0]*a[7]*a[10]-a[4]*a[2]*a[11]+a[4]*a[3]*a[10]+a[8]*a[2]*a[7]-a[8]*a[3]*a[6];
    i[11]=-a[0]*a[5]*a[11]+a[0]*a[7]*a[9]+a[4]*a[1]*a[11]-a[4]*a[3]*a[9]-a[8]*a[1]*a[7]+a[8]*a[3]*a[5];
    i[15]=a[0]*a[5]*a[10]-a[0]*a[6]*a[9]-a[4]*a[1]*a[10]+a[4]*a[2]*a[9]+a[8]*a[1]*a[6]-a[8]*a[2]*a[5];
    float det=a[0]*i[0]+a[1]*i[4]+a[2]*i[8]+a[3]*i[12];
    Mat4 o; if(std::fabs(det)<1e-12f){ if(ok)*ok=false; return o; }
    float inv=1.f/det; for(int k=0;k<16;k++) o.m[k]=i[k]*inv; if(ok)*ok=true; return o;
  }
  static Mat4 TRS(Vec3 t,const Quat&q,Vec3 s){
    float xx=q.x*q.x,yy=q.y*q.y,zz=q.z*q.z,xy=q.x*q.y,xz=q.x*q.z,yz=q.y*q.z,wx=q.w*q.x,wy=q.w*q.y,wz=q.w*q.z;
    Mat4 o;
    o.at(0,0)=(1-2*(yy+zz))*s.x; o.at(1,0)=2*(xy+wz)*s.x;     o.at(2,0)=2*(xz-wy)*s.x;
    o.at(0,1)=2*(xy-wz)*s.y;     o.at(1,1)=(1-2*(xx+zz))*s.y; o.at(2,1)=2*(yz+wx)*s.y;
    o.at(0,2)=2*(xz+wy)*s.z;     o.at(1,2)=2*(yz-wx)*s.z;     o.at(2,2)=(1-2*(xx+yy))*s.z;
    o.at(0,3)=t.x;o.at(1,3)=t.y;o.at(2,3)=t.z; return o;
  }
  // Right-handed view space (looks down -Z). Clip-space depth in [0,1] as Metal requires.
  static Mat4 perspective(float fovY,float aspect,float n,float f){
    float t=1.f/std::tan(fovY*.5f); Mat4 o; for(float&v:o.m)v=0;
    o.at(0,0)=t/aspect;o.at(1,1)=t;o.at(2,2)=f/(n-f);o.at(3,2)=-1;o.at(2,3)=n*f/(n-f); return o;
  }
  // Right-handed orthographic projection, clip depth in [0,1] (Metal). Maps view z=-n -> 0, z=-f -> 1.
  static Mat4 orthographic(float l,float r,float b,float t,float n,float f){
    Mat4 o; o.at(0,0)=2.f/(r-l); o.at(1,1)=2.f/(t-b); o.at(2,2)=1.f/(n-f);
    o.at(0,3)=-(r+l)/(r-l); o.at(1,3)=-(t+b)/(t-b); o.at(2,3)=n/(n-f); return o;
  }
  // Applies the full 4x4 matrix with perspective divide.
  Vec3 project(Vec3 p)const{ float w=at(3,0)*p.x+at(3,1)*p.y+at(3,2)*p.z+at(3,3); Vec3 q=transformPoint(p); return w!=0?q*(1.f/w):q; }
  static Mat4 lookAt(Vec3 eye,Vec3 target,Vec3 up){
    Vec3 f=normalize(target-eye),s=normalize(cross(f,up)),u=cross(s,f); Mat4 o;
    o.at(0,0)=s.x;o.at(0,1)=s.y;o.at(0,2)=s.z;o.at(0,3)=-dot(s,eye);
    o.at(1,0)=u.x;o.at(1,1)=u.y;o.at(1,2)=u.z;o.at(1,3)=-dot(u,eye);
    o.at(2,0)=-f.x;o.at(2,1)=-f.y;o.at(2,2)=-f.z;o.at(2,3)=dot(f,eye); return o;
  }
};

struct AABB {
  Vec3 min{}, max{};
  // Stage 10: centre / extent form (Arvo): one matrix-vector product + |M3x3| x extent instead of eight transformed corners (affine matrices; same result, ~4x fewer flops).
  AABB transformed(const Mat4&M)const{
    const float cx=(min.x+max.x)*.5f, cy=(min.y+max.y)*.5f, cz=(min.z+max.z)*.5f, ex=std::fabs(max.x-min.x)*.5f, ey=std::fabs(max.y-min.y)*.5f, ez=std::fabs(max.z-min.z)*.5f;
    const float* m=M.m; const float nx_=m[0]*cx+m[4]*cy+m[8]*cz+m[12], ny_=m[1]*cx+m[5]*cy+m[9]*cz+m[13], nz_=m[2]*cx+m[6]*cy+m[10]*cz+m[14];
    const float fx=std::fabs(m[0])*ex+std::fabs(m[4])*ey+std::fabs(m[8])*ez, fy=std::fabs(m[1])*ex+std::fabs(m[5])*ey+std::fabs(m[9])*ez, fz=std::fabs(m[2])*ex+std::fabs(m[6])*ey+std::fabs(m[10])*ez;
    return {{nx_-fx,ny_-fy,nz_-fz},{nx_+fx,ny_+fy,nz_+fz}};
  }
};

struct Ray { Vec3 origin, dir; };
// Slab test. Returns true and the entry distance (>=0, 0 when the origin is inside) if the ray hits the box.
inline bool rayAABB(const Ray& r,const AABB& b,float& tOut,float tMax=1e30f){
  float t0=0,t1=tMax; const float o[3]={r.origin.x,r.origin.y,r.origin.z},d[3]={r.dir.x,r.dir.y,r.dir.z};
  const float lo[3]={b.min.x,b.min.y,b.min.z},hi[3]={b.max.x,b.max.y,b.max.z};
  for(int i=0;i<3;i++){
    if(std::fabs(d[i])<1e-12f){ if(o[i]<lo[i]||o[i]>hi[i]) return false; continue; }
    float inv=1.f/d[i],a=(lo[i]-o[i])*inv,c=(hi[i]-o[i])*inv; if(a>c) std::swap(a,c);
    t0=std::max(t0,a); t1=std::min(t1,c); if(t0>t1) return false;
  }
  tOut=t0; return true;
}
// Moller-Trumbore, both faces. Returns hit distance in tOut.
inline bool rayTriangle(const Ray& r,Vec3 a,Vec3 b,Vec3 c,float& tOut){
  Vec3 e1=b-a,e2=c-a,p=cross(r.dir,e2); float det=dot(e1,p); if(std::fabs(det)<1e-12f) return false;
  float inv=1.f/det; Vec3 s=r.origin-a; float u=dot(s,p)*inv; if(u<0||u>1) return false;
  Vec3 q=cross(s,e1); float v=dot(r.dir,q)*inv; if(v<0||u+v>1) return false;
  float t=dot(e2,q)*inv; if(t<0) return false; tOut=t; return true;
}
// Gribb-Hartmann plane extraction adapted to z in [0,1] clip space.
struct Frustum {
  float p[6][4]; // inside if dot(n,x)+d >= 0
  static Frustum fromViewProj(const Mat4&M){
    Frustum fr; float pl[6][4];
    for(int j=0;j<4;j++){
      pl[0][j]=M.at(3,j)+M.at(0,j); pl[1][j]=M.at(3,j)-M.at(0,j);
      pl[2][j]=M.at(3,j)+M.at(1,j); pl[3][j]=M.at(3,j)-M.at(1,j);
      pl[4][j]=M.at(2,j);           pl[5][j]=M.at(3,j)-M.at(2,j);
    }
    for(int i=0;i<6;i++){
      float l=std::sqrt(pl[i][0]*pl[i][0]+pl[i][1]*pl[i][1]+pl[i][2]*pl[i][2]);
      for(int j=0;j<4;j++) fr.p[i][j]=pl[i][j]/l;
    } return fr;
  }
  bool intersects(const AABB&b)const{
    for(int i=0;i<6;i++){
      Vec3 v{p[i][0]>=0?b.max.x:b.min.x,p[i][1]>=0?b.max.y:b.min.y,p[i][2]>=0?b.max.z:b.min.z};
      if(p[i][0]*v.x+p[i][1]*v.y+p[i][2]*v.z+p[i][3]<0) return false;
    } return true;
  }
};
}
