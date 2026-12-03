#include "VegetationMesh.h"
#include <cmath>
namespace nx::vegetation {
namespace {
void tri(MeshData& m,Vec3 a,Vec3 b,Vec3 c){ uint32_t i=(uint32_t)m.vertices.size(); for(Vec3 p:{a,b,c}){ Vertex v{}; v.px=p.x; v.py=p.y; v.pz=p.z; v.u=(p.x*.5f+.5f); v.v=p.y; v.tx=1; v.tw=1; m.vertices.push_back(v); } m.indices.insert(m.indices.end(),{i,i+1,i+2}); }
void finish(MeshData& m){ m.computeNormals(); m.computeBounds(); }
// frustum of a cone / cylinder along +Y
void frustum(MeshData& m,float r0,float r1,float h,float y0,int sides,bool capTop=false){
  for(int i=0;i<sides;i++){ float a0=2*kPi*i/sides, a1=2*kPi*(i+1)/sides; Vec3 b0{r0*std::cos(a0),y0,r0*std::sin(a0)}, b1{r0*std::cos(a1),y0,r0*std::sin(a1)}, t0{r1*std::cos(a0),y0+h,r1*std::sin(a0)}, t1{r1*std::cos(a1),y0+h,r1*std::sin(a1)};
    if(r1<=1e-5f) tri(m,b0,Vec3{0,y0+h,0},b1); else { tri(m,b0,t0,b1); tri(m,b1,t0,t1); }
    if(capTop&&r1>1e-5f) tri(m,t0,Vec3{0,y0+h,0},t1); } }
void ellipsoid(MeshData& m,Vec3 c,Vec3 r,int seg,int rings){ MeshData s=MeshData::makeSphere(1.f,seg,rings); uint32_t base=(uint32_t)m.vertices.size(); for(Vertex v:s.vertices){ v.px=c.x+v.px*r.x; v.py=c.y+v.py*r.y; v.pz=c.z+v.pz*r.z; m.vertices.push_back(v); } for(uint32_t i:s.indices) m.indices.push_back(base+i); }
// blade: tapered quad (2 triangles) leaning along direction angle
void blade(MeshData& m,float ang,float lean,float w,float h,float offX,float offZ){ Vec3 d{std::cos(ang),0,std::sin(ang)}; Vec3 s{-d.z,0,d.x}; Vec3 o{offX,0,offZ}; Vec3 tip=o+d*lean+Vec3{0,h,0}; tri(m,o-s*(w*.5f),o+s*(w*.5f),tip); }
}
std::vector<PartMesh> buildKind(VegKind k){
  std::vector<PartMesh> parts;
  auto finishAll=[&]{ for(auto& p:parts){ finish(p.lod[0]); finish(p.lod[1]); } };
  switch(k){
    case VegKind::Conifer: { PartMesh t; t.leaf=false; frustum(t.lod[0],.28f,.14f,2.2f,0,6); frustum(t.lod[1],.28f,.14f,2.2f,0,4); PartMesh f; frustum(f.lod[0],1.9f,.05f,3.2f,1.4f,8); frustum(f.lod[0],1.5f,.05f,2.8f,3.2f,8); frustum(f.lod[0],1.0f,.02f,2.4f,5.0f,8); frustum(f.lod[1],1.8f,.02f,6.2f,1.4f,5); parts={t,f}; break; }
    case VegKind::Broadleaf: { PartMesh t; t.leaf=false; frustum(t.lod[0],.32f,.2f,3.4f,0,6); frustum(t.lod[1],.32f,.2f,3.4f,0,4); PartMesh f; ellipsoid(f.lod[0],{0,4.8f,0},{2.3f,2.1f,2.3f},10,6); ellipsoid(f.lod[1],{0,4.8f,0},{2.3f,2.1f,2.3f},6,4); parts={t,f}; break; }
    case VegKind::Bush: { PartMesh f; ellipsoid(f.lod[0],{0,.45f,0},{.8f,.55f,.8f},8,5); ellipsoid(f.lod[1],{0,.45f,0},{.8f,.55f,.8f},5,3); parts={f}; break; }
    case VegKind::Grass: { PartMesh g; g.twoSided=true; for(int i=0;i<7;i++){ float a=i*2.4f; blade(g.lod[0],a,.12f+.05f*(i%3),.07f,.35f+.08f*(i%4),.06f*std::cos(i*1.7f),.06f*std::sin(i*1.7f)); } for(int i=0;i<3;i++) blade(g.lod[1],i*2.1f,.1f,.14f,.4f,0,0); parts={g}; break; }
    case VegKind::Flower: { PartMesh st; st.leaf=false; st.twoSided=true; blade(st.lod[0],0.f,.02f,.03f,.5f,0,0); blade(st.lod[0],1.57f,.02f,.03f,.5f,0,0); blade(st.lod[1],0.f,.02f,.04f,.5f,0,0); PartMesh h; ellipsoid(h.lod[0],{0,.52f,0},{.1f,.05f,.1f},8,4); ellipsoid(h.lod[1],{0,.52f,0},{.1f,.05f,.1f},5,3); parts={st,h}; break; }
  }
  finishAll(); return parts; }
float kindFlexibility(VegKind k){ switch(k){ case VegKind::Grass: return 1.f; case VegKind::Flower: return .8f; case VegKind::Bush: return .25f; case VegKind::Broadleaf: return .07f; default: return .05f; } }
bool kindTrunk(VegKind k,float& r,float& h){ if(k==VegKind::Conifer){ r=.24f; h=3.2f; return true; } if(k==VegKind::Broadleaf){ r=.28f; h=3.4f; return true; } r=h=0; return false; }
float kindRadius(VegKind k){ switch(k){ case VegKind::Conifer: return 2.f; case VegKind::Broadleaf: return 2.4f; case VegKind::Bush: return .9f; case VegKind::Grass: return .4f; default: return .3f; } }
}
namespace nx::vegetation {
bool kindImpostor(VegKind k,float& hw,float& h){ switch(k){ case VegKind::Conifer: hw=1.9f; h=4.6f; return true; case VegKind::Broadleaf: hw=2.3f; h=6.9f; return true; case VegKind::Bush: hw=.8f; h=1.f; return true; default: hw=h=0; return false; } }
MeshData buildImpostorMesh(VegKind k){ MeshData m; float hw,h; if(!kindImpostor(k,hw,h)) return m;
  for(int q=0;q<2;q++){ const Vec3 ax=q==0?Vec3{1,0,0}:Vec3{0,0,1}; uint32_t b=(uint32_t)m.vertices.size();
    for(int i=0;i<4;i++){ const float sx=(i==0||i==3)?-1.f:1.f, y=i<2?0.f:h; Vertex v{}; v.px=ax.x*sx*hw; v.py=y; v.pz=ax.z*sx*hw; v.u=(sx+1.f)*.5f; v.v=i<2?1.f:0.f; v.nx=0; v.ny=1; v.nz=0; v.tx=1; v.tw=1; m.vertices.push_back(v); }
    m.indices.insert(m.indices.end(),{b,b+1,b+2,b,b+2,b+3}); }
  m.computeBounds(); return m; }
Image buildImpostorImage(VegKind k,uint32_t w,uint32_t h){ Image im; if(w<4||h<4||w>1024||h>1024) return im; im.width=w; im.height=h; im.pixels.assign((size_t)w*h*4,0);
  for(uint32_t y=0;y<h;y++) for(uint32_t x=0;x<w;x++){ const float t=1.f-(float)y/(h-1), u=((float)x/(w-1))*2.f-1.f; bool leaf=false, trunk=false;
    switch(k){
      case VegKind::Conifer: if(t>=.30f){ leaf=std::fabs(u)<=1.f-(t-.30f)/.70f; } else trunk=std::fabs(u)<=.15f; break;
      case VegKind::Broadleaf: { const float dy=(t-.70f)/.30f; leaf=u*u+dy*dy<=1.f; if(!leaf&&t<.55f) trunk=std::fabs(u)<=.14f; break; }
      case VegKind::Bush: { const float dy=(t-.45f)/.55f; leaf=u*u+dy*dy<=1.f; break; }
      default: break; }
    if(!leaf&&!trunk) continue; const float shade=trunk?.35f:(.55f+.45f*t); uint8_t* p=&im.pixels[((size_t)y*w+x)*4]; p[0]=p[1]=p[2]=(uint8_t)std::min(255.f,shade*255.f); p[3]=255; }
  return im; }
}
