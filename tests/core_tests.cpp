#include "../engine/core/Math.h"
#include "../engine/core/Arena.h"
#include "../engine/core/JobSystem.h"
#include "../engine/scene/Scene.h"
#include "../engine/rhi/RHI.h"
#include "../engine/assets/ObjLoader.h"
#include <cstdio>
#include <atomic>
#include <type_traits>
using namespace nx;
static int fails=0;
#define CHECK(c) do{ if(!(c)){ std::printf("FAIL line %d: %s\n",__LINE__,#c); fails++; } }while(0)
static bool near(float a,float b,float e=1e-4f){return std::fabs(a-b)<e;}
static_assert(std::is_abstract_v<rhi::IRenderDevice>, "RHI must stay an abstract interface");
int main(){
  Vec3 r=Quat::fromAxisAngle({0,1,0},kPi/2).rotate({1,0,0});            // +X -> -Z
  CHECK(near(r.x,0)&&near(r.y,0)&&near(r.z,-1));
  Mat4 P=Mat4::perspective(kPi/3,1.f,0.1f,100.f);                        // Metal depth 0..1
  auto proj=[&](float z){ return (P.at(2,2)*z+P.at(2,3))/(-z); };
  CHECK(near(proj(-0.1f),0.f)); CHECK(near(proj(-100.f),1.f,1e-3f));
  Scene s; Entity a=s.create("a"); Entity b=s.create("b",a);             // hierarchy
  s.get(a).position={10,0,0}; s.get(a).rotation=Quat::fromAxisAngle({0,1,0},kPi/2);
  s.get(b).position={1,0,0}; s.updateTransforms();
  Vec3 w=s.get(b).world.transformPoint({0,0,0});
  CHECK(near(w.x,10)&&near(w.z,-1));
  s.destroy(a); CHECK(!s.alive(a)&&!s.alive(b)&&s.aliveCount()==0);
  Entity c=s.create("c"); CHECK(s.alive(c)); CHECK(!s.alive(a)&&!s.alive(b)); // stale handles stay dead after slot reuse
  Entity p=s.create("p"),q=s.create("q",p); bool threw=false;
  try{s.setParent(p,q);}catch(...){threw=true;} CHECK(threw);            // cycle rejected
  Mat4 VP=P*Mat4::lookAt({0,0,0},{0,0,-1},{0,1,0}); Frustum f=Frustum::fromViewProj(VP);
  CHECK( f.intersects({{-1,-1,-6},{1,1,-4}}));
  CHECK(!f.intersects({{-1,-1,4},{1,1,6}}));
  CHECK(!f.intersects({{99,-1,-6},{101,1,-4}}));
  CHECK(!f.intersects({{-1,-1,-300},{1,1,-200}}));
  // --- Mat4 inverse ---
  { Mat4 M=Mat4::TRS({1,2,3},Quat::fromAxisAngle({0,1,1},0.7f),{2,3,4}); bool ok=false; Mat4 I=M.inverse(&ok)*M;
    CHECK(ok); for(int r=0;r<4;r++)for(int c=0;c<4;c++) CHECK(near(I.at(r,c),r==c?1.f:0.f,1e-4f));
    Mat4 V=Mat4::lookAt({3,4,5},{0,0,0},{0,1,0}); Mat4 J=(P*V).inverse()*(P*V);
    for(int r=0;r<4;r++)for(int c=0;c<4;c++) CHECK(near(J.at(r,c),r==c?1.f:0.f,1e-3f));
    Mat4 Z; for(float&v:Z.m)v=0; bool ok2=true; Z.inverse(&ok2); CHECK(!ok2); }
  // --- Mesh generators: valid indices, outward winding, unit normals ---
  { MeshData ms[3]={MeshData::makeCube(2),MeshData::makeSphere(1,16,8),MeshData::makePlane(2,4)};
    for(auto&m:ms){ CHECK(m.indices.size()%3==0);
      for(auto i:m.indices) CHECK(i<m.vertices.size());
      for(auto&v:m.vertices) CHECK(near(std::sqrt(v.nx*v.nx+v.ny*v.ny+v.nz*v.nz),1.f,1e-3f)); }
    for(int k=0;k<2;k++){ auto&m=ms[k]; int bad=0; // closed meshes: geometric normal must point away from centre
      for(size_t i=0;i<m.indices.size();i+=3){ auto&a=m.vertices[m.indices[i]];auto&b=m.vertices[m.indices[i+1]];auto&c=m.vertices[m.indices[i+2]];
        Vec3 n=cross({b.px-a.px,b.py-a.py,b.pz-a.pz},{c.px-a.px,c.py-a.py,c.pz-a.pz});
        if(length(n)<1e-8f){ continue; }
        Vec3 ctr{(a.px+b.px+c.px)/3,(a.py+b.py+c.py)/3,(a.pz+b.pz+c.pz)/3};
        if(dot(n,ctr)<=0) bad++; } CHECK(bad==0); }
    CHECK(near(ms[0].bounds.max.x,1)&&near(ms[0].bounds.min.z,-1));
    // plane: geometric normal must be +Y, matching the stored normal
    auto&pl=ms[2]; auto&a=pl.vertices[pl.indices[0]];auto&b=pl.vertices[pl.indices[1]];auto&c=pl.vertices[pl.indices[2]];
    CHECK(cross({b.px-a.px,b.py-a.py,b.pz-a.pz},{c.px-a.px,c.py-a.py,c.pz-a.pz}).y>0); }
  // --- OBJ loader ---
  { MeshData m; std::string e;
    CHECK(loadObjFromString("v 0 0 0\nv 1 0 0\nv 1 1 0\nv 0 1 0\nf 1 2 3 4\n",m,&e));       // quad -> 2 tris, generated normals
    CHECK(m.indices.size()==6&&m.vertices.size()==4&&near(m.vertices[0].nz,1));
    CHECK(loadObjFromString("v 0 0 0\nv 1 0 0\nv 0 1 0\nvt 0 0\nvt 1 0\nvt 0 1\nvn 0 0 1\nf -3/-3/1 -2/-2/1 -1/-1/1\n",m,&e));
    CHECK(m.vertices.size()==3&&near(m.vertices[2].v,0.f));                                   // V flipped: 1-1
    CHECK(!loadObjFromString("v 0 0 0\nf 1 2 3\n",m,&e)&&!e.empty());                        // out of range
    CHECK(!loadObjFromString("v 0 0 0\n",m,&e)); }
  Arena ar(256); void* p1=ar.alloc(10); void* p2=ar.alloc(10,64);
  CHECK(p1&&p2&&((uintptr_t)p2%64==0)); CHECK(ar.alloc(1000)==nullptr); ar.reset(); CHECK(ar.used()==0);
  JobSystem js; std::atomic<long> sum{0};
  js.parallelFor(100000,1000,[&](size_t b0,size_t e0){ long l=0; for(size_t i=b0;i<e0;i++) l+=(long)i; sum+=l; });
  CHECK(sum==4999950000L);
  std::printf(fails?"%d FAILED\n":"ALL TESTS PASSED\n",fails); return fails?1:0;
}
