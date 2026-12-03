#include "Mesh.h"
namespace nx {
void MeshData::computeBounds(){
  if(vertices.empty()){bounds={};return;}
  Vec3 lo{1e30f,1e30f,1e30f},hi{-1e30f,-1e30f,-1e30f};
  for(auto&v:vertices){ lo={std::min(lo.x,v.px),std::min(lo.y,v.py),std::min(lo.z,v.pz)};
                        hi={std::max(hi.x,v.px),std::max(hi.y,v.py),std::max(hi.z,v.pz)}; }
  bounds={lo,hi};
}
void MeshData::computeNormals(){
  std::vector<Vec3> acc(vertices.size());
  for(size_t i=0;i+2<indices.size();i+=3){
    auto&a=vertices[indices[i]];auto&b=vertices[indices[i+1]];auto&c=vertices[indices[i+2]];
    Vec3 n=cross(Vec3{b.px-a.px,b.py-a.py,b.pz-a.pz},Vec3{c.px-a.px,c.py-a.py,c.pz-a.pz}); // |n| = 2*area
    for(int k=0;k<3;k++) acc[indices[i+k]]=acc[indices[i+k]]+n;
  }
  for(size_t i=0;i<vertices.size();i++){ Vec3 n=normalize(acc[i]); vertices[i].nx=n.x;vertices[i].ny=n.y;vertices[i].nz=n.z; }
}
void MeshData::computeTangents(){
  std::vector<Vec3> tan(vertices.size()), bit(vertices.size());
  for(size_t i=0;i+2<indices.size();i+=3){
    const Vertex& a=vertices[indices[i]]; const Vertex& b=vertices[indices[i+1]]; const Vertex& c=vertices[indices[i+2]];
    Vec3 e1{b.px-a.px,b.py-a.py,b.pz-a.pz}, e2{c.px-a.px,c.py-a.py,c.pz-a.pz};
    float du1=b.u-a.u,dv1=b.v-a.v,du2=c.u-a.u,dv2=c.v-a.v, det=du1*dv2-du2*dv1;
    if(std::fabs(det)<1e-12f) continue;                            // degenerate UVs: no contribution
    float r=1.f/det; Vec3 t=(e1*dv2-e2*dv1)*r, bt=(e2*du1-e1*du2)*r;
    // weight by triangle area so tiny slivers do not dominate
    float w=length(cross(e1,e2)); t=normalize(t)*w; bt=normalize(bt)*w;
    for(int k=0;k<3;k++){ tan[indices[i+k]]=tan[indices[i+k]]+t; bit[indices[i+k]]=bit[indices[i+k]]+bt; }
  }
  for(size_t i=0;i<vertices.size();i++){
    Vertex& v=vertices[i]; Vec3 n{v.nx,v.ny,v.nz};
    Vec3 t=tan[i]-n*dot(n,tan[i]);                                 // Gram-Schmidt
    if(length(t)<1e-6f){ Vec3 ref=std::fabs(n.y)<.99f?Vec3{0,1,0}:Vec3{1,0,0}; t=cross(ref,n); }
    t=normalize(t); float w=dot(cross(n,t),bit[i])<0.f?-1.f:1.f;
    v.tx=t.x; v.ty=t.y; v.tz=t.z; v.tw=w;
  }
}
MeshData MeshData::makeCube(float size){
  MeshData m; float h=size*.5f;
  struct F{Vec3 n,u,v;}; // face normal and tangent axes
  const F faces[6]={{{1,0,0},{0,0,-1},{0,1,0}},{{-1,0,0},{0,0,1},{0,1,0}},{{0,1,0},{1,0,0},{0,0,-1}},
                    {{0,-1,0},{1,0,0},{0,0,1}},{{0,0,1},{1,0,0},{0,1,0}},{{0,0,-1},{-1,0,0},{0,1,0}}};
  for(auto&f:faces){
    uint32_t base=(uint32_t)m.vertices.size();
    for(int i=0;i<4;i++){ float su=(i&1)?1.f:-1.f, sv=(i&2)?1.f:-1.f;
      Vec3 p=(f.n+f.u*su+f.v*sv)*h;
      m.vertices.push_back({p.x,p.y,p.z,f.n.x,f.n.y,f.n.z,(i&1)?1.f:0.f,(i&2)?0.f:1.f}); }
    // CCW seen from outside: (u,v,n) is right-handed for every face above
    uint32_t idx[6]={0,1,3,0,3,2}; for(auto k:idx) m.indices.push_back(base+k);
  }
  m.computeTangents(); m.computeBounds(); return m;
}
MeshData MeshData::makePlane(float size,int div){
  MeshData m; if(div<1)div=1; float h=size*.5f;
  for(int z=0;z<=div;z++)for(int x=0;x<=div;x++){ float fx=(float)x/div,fz=(float)z/div;
    m.vertices.push_back({-h+fx*size,0,-h+fz*size,0,1,0,fx,fz}); }
  for(int z=0;z<div;z++)for(int x=0;x<div;x++){ uint32_t i0=z*(div+1)+x,i1=i0+1,i2=i0+div+1,i3=i2+1;
    uint32_t t[6]={i0,i2,i1,i1,i2,i3}; for(auto k:t) m.indices.push_back(k); }
  m.computeTangents(); m.computeBounds(); return m;
}
MeshData MeshData::makeSphere(float r,int seg,int rings){
  MeshData m; if(seg<3)seg=3; if(rings<2)rings=2;
  for(int y=0;y<=rings;y++){ float v=(float)y/rings,phi=v*kPi;
    for(int x=0;x<=seg;x++){ float u=(float)x/seg,th=u*2*kPi;
      Vec3 n{std::sin(phi)*std::cos(th),std::cos(phi),std::sin(phi)*std::sin(th)};
      m.vertices.push_back({n.x*r,n.y*r,n.z*r,n.x,n.y,n.z,u,v}); } }
  for(int y=0;y<rings;y++)for(int x=0;x<seg;x++){ uint32_t i0=y*(seg+1)+x,i1=i0+1,i2=i0+seg+1,i3=i2+1;
    if(y!=0){uint32_t t[3]={i0,i1,i2}; for(auto k:t)m.indices.push_back(k);}
    if(y!=rings-1){uint32_t t[3]={i1,i3,i2}; for(auto k:t)m.indices.push_back(k);} }
  m.computeTangents(); m.computeBounds(); return m;
}
}
