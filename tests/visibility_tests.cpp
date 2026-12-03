// Stage 10.2 tests: BVH, bounds cache, software occlusion culling, small-object discard (host only; mock RHI).
#include "MockDevice.h"
#include "../engine/render/Visibility.h"
#include "../engine/render/Renderer.h"
#include "../engine/scene/Scene.h"
#include <random>
#include <set>
using namespace nx;
int fails=0;
static float rnd(std::mt19937& g,float a,float b){ return a+(b-a)*(float)(g()%100000)/100000.f; }

static void testBvh(){
  std::printf("bvh: equals linear culling\n");
  std::mt19937 g(7); const int N=5000; std::vector<AABB> bb(N);
  for(int i=0;i<N;i++){ Vec3 c{rnd(g,-200,200),rnd(g,-20,20),rnd(g,-200,200)}, h{rnd(g,.2f,3),rnd(g,.2f,3),rnd(g,.2f,3)}; bb[i]={c-h,c+h}; }
  std::vector<uint8_t> valid(N,1); for(int i=0;i<N;i+=7) valid[i]=0;
  Bvh b; b.build(bb.data(),valid.data(),N); CHECK(b.itemCount()==(size_t)(N-(N+6)/7)&&b.depth()>3&&b.depth()<40);
  bool same=true; size_t early=0, tot=0;
  for(int t=0;t<60;t++){
    Camera cam; cam.position={rnd(g,-100,100),rnd(g,0,10),rnd(g,-100,100)}; cam.yaw=rnd(g,0,6.28f); cam.pitch=rnd(g,-.3f,.3f); cam.farZ=rnd(g,30,300);
    Frustum fr=Frustum::fromViewProj(cam.proj(1.5f)*cam.view());
    std::set<uint32_t> a,c; for(int i=0;i<N;i++) if(valid[i]&&fr.intersects(bb[i])) a.insert(i);
    b.query(fr,[&](uint32_t i){ c.insert(i); });
    if(a!=c) same=false; early+=b.lastVisited(); tot+=a.size(); }
  CHECK(same); CHECK(early/60<(size_t)b.nodeCount());     // hierarchical: far fewer nodes than the full tree on average
  std::printf("  avg nodes visited %zu of %zu, avg results %zu\n",early/60,b.nodeCount(),tot/60);
  // refit after moving every box
  for(auto& x:bb){ Vec3 d{rnd(g,-5,5),rnd(g,-1,1),rnd(g,-5,5)}; x.min=x.min+d; x.max=x.max+d; }
  b.refit(bb.data()); same=true;
  for(int t=0;t<30;t++){ Camera cam; cam.position={rnd(g,-100,100),3,rnd(g,-100,100)}; cam.yaw=rnd(g,0,6.28f); Frustum fr=Frustum::fromViewProj(cam.proj(1.5f)*cam.view());
    std::set<uint32_t> a,c; for(int i=0;i<N;i++) if(valid[i]&&fr.intersects(bb[i])) a.insert(i); b.query(fr,[&](uint32_t i){ c.insert(i); }); if(a!=c) same=false; }
  CHECK(same);
  // box query
  { AABB q{{-10,-30,-10},{10,30,10}}; std::set<uint32_t> a,c; for(int i=0;i<N;i++) if(valid[i]&&!(bb[i].max.x<q.min.x||bb[i].min.x>q.max.x||bb[i].max.y<q.min.y||bb[i].min.y>q.max.y||bb[i].max.z<q.min.z||bb[i].min.z>q.max.z)) a.insert(i);
    b.queryBox(q,[&](uint32_t i){ c.insert(i); }); CHECK(a==c); }
  // degenerate inputs
  Bvh e; e.build(nullptr,nullptr,0); int hits=0; e.query(Frustum{},[&](uint32_t){ hits++; }); CHECK(hits==0&&e.nodeCount()==0);
  { std::vector<AABB> same2(100,AABB{{1,1,1},{2,2,2}}); Bvh d; d.build(same2.data(),nullptr,100); CHECK(d.itemCount()==100); Camera cam; cam.position={1.5f,1.5f,10}; Frustum fr=Frustum::fromViewProj(cam.proj(1.f)*cam.view());
    int c=0; d.query(fr,[&](uint32_t){ c++; }); CHECK(c==100); }   // coincident centroids -> one big leaf, still correct
}

static void testOcclusion(){
  std::printf("occlusion: conservative\n");
  Camera cam; cam.position={0,0,0}; cam.yaw=0; cam.pitch=0; cam.farZ=500; cam.nearZ=.1f;     // looks down -Z
  const Mat4 vp=cam.proj(2.f)*cam.view();
  OcclusionCuller oc; oc.begin(vp,cam.position,128,64);
  AABB wall{{-6,-4,-1},{6,4,1}}; Mat4 w=Mat4::TRS({0,0,-20},Quat{},{1,1,1}); oc.addOccluder(w,wall,.9f);
  CHECK(oc.stats().occluders==1&&oc.stats().trianglesRasterised>=2);
  auto box=[&](Vec3 c,float h){ return AABB{c-Vec3{h,h,h},c+Vec3{h,h,h}}; };
  CHECK(oc.isOccluded(box({0,0,-40},1)));                  // directly behind the wall
  CHECK(!oc.isOccluded(box({0,0,-10},1)));                 // in front of it
  CHECK(!oc.isOccluded(box({30,0,-40},1)));                // behind but beside the wall
  CHECK(!oc.isOccluded(box({0,0,-40},12)));                // bigger than the wall's shadow
  CHECK(!oc.isOccluded(box({12.5f,0,-40},1.5f)));           // partially covered
  CHECK(!oc.isOccluded(AABB{{-1,-1,-30},{1,1,.5f}}));      // crosses the camera plane: never occluded
  OcclusionCuller o2; o2.begin(vp,cam.position); o2.addOccluder(Mat4::TRS({0,0,.2f},Quat{},{1,1,1}),wall,1.f); CHECK(o2.stats().occluders==0);   // occluder around the camera is rejected
  { std::mt19937 g(11); int occluded=0, bad=0;    // property: every occluded object really is hidden behind the (unshrunk) occluder box
    for(int t=0;t<4000;t++){ AABB b=box({rnd(g,-30,30),rnd(g,-15,15),rnd(g,-80,-5)},rnd(g,.3f,4)); if(!oc.isOccluded(b)) continue; occluded++;
      for(int k=0;k<24;k++){ Vec3 p{rnd(g,b.min.x,b.max.x),rnd(g,b.min.y,b.max.y),rnd(g,b.min.z,b.max.z)}; AABB wb{{-6,-4,-21},{6,4,-19}}; float tt; Ray r{{0,0,0},p}; float l=length(p); if(l<1e-4f) continue; r.dir=p*(1.f/l);
        if(!rayAABB(r,wb,tt,l)) bad++; } }
    CHECK(occluded>50&&bad==0); std::printf("  property: %d objects culled, %d false culls\n",occluded,bad); }
}

static Entity addCube(Renderer& r,Scene& sc,GpuMesh m,MaterialHandle mat,Vec3 p,Vec3 s={1,1,1},bool occluder=false){
  Entity e=sc.create("o"); sc.get(e).position=p; sc.get(e).scale=s; Drawable d; d.mesh=m; d.entity=e; d.material=mat; d.occluder=occluder; r.add(d); return e; }

static void testRenderer(){
  std::printf("renderer: bvh / bounds cache / occlusion / small objects\n");
  MockDevice dev; Renderer rr(dev); Scene sc; GpuMesh cube=rr.uploadMesh(MeshData::makeCube(1)); MaterialHandle mat=rr.materials().createMaterial("M");
  const int N=6000; std::mt19937 g(3); std::vector<Entity> es;
  for(int i=0;i<N;i++) es.push_back(addCube(rr,sc,cube,mat,{rnd(g,-150,150),rnd(g,0,10),rnd(g,-150,150)}));
  sc.updateTransforms(); rr.resize(800,400); Camera cam; cam.position={0,5,0}; cam.yaw=.4f;
  rr.settings.visibility.bvh=false; RenderStats lin=rr.render(sc,cam);
  rr.settings.visibility.bvh=true; RenderStats a=rr.render(sc,cam); RenderStats b=rr.render(sc,cam);
  CHECK(lin.drawn>0&&lin.drawn<(uint32_t)N&&a.drawn==lin.drawn&&b.drawn==lin.drawn&&a.culled==lin.culled);
  CHECK(a.bvhRebuilds==1&&a.bvhNodes>0&&b.bvhRebuilds==0&&b.bvhRefits==0);             // static scene: nothing rebuilt, nothing refit
  CHECK(lin.boundsReused<(uint32_t)N&&a.boundsReused==(uint32_t)N&&b.boundsReused==(uint32_t)N);                        // bounds cache hits every drawable on the second frame
  CHECK(b.bvhVisited<b.bvhNodes);
  // move one visible object far away: only that bound changes -> refit, result matches the linear path
  Entity mv=es[0]; sc.get(mv).position={1000,0,1000}; sc.updateTransforms(); RenderStats c=rr.render(sc,cam);
  CHECK(c.boundsReused==(uint32_t)N-1&&c.bvhRefits==1&&c.bvhRebuilds==0);
  rr.settings.visibility.bvh=false; RenderStats c2=rr.render(sc,cam); CHECK(c2.drawn==c.drawn); rr.settings.visibility.bvh=true;
  // topology change (new drawable / hidden drawable) -> rebuild and still equal to linear
  addCube(rr,sc,cube,mat,{0,5,-10}); sc.updateTransforms(); RenderStats d=rr.render(sc,cam); CHECK(d.bvhRebuilds==1&&d.drawn==c.drawn+1);
  rr.forEachDrawable([&](Drawable& x){ if(x.entity.index==es[5].index) x.visible=false; }); RenderStats d2=rr.render(sc,cam); CHECK(d2.bvhRebuilds==1&&d2.drawn<=d.drawn);
  // small-object discard: huge threshold removes everything but nothing crashes; zero keeps behaviour
  rr.settings.visibility.smallObjectPixels=1e6f; RenderStats s1=rr.render(sc,cam); CHECK(s1.smallCulled>0&&s1.drawn<d2.drawn); rr.settings.visibility.smallObjectPixels=0.f;
  // occlusion: wall drawable hides a cube behind it
  MockDevice dev2; Renderer r2(dev2); Scene s2; GpuMesh c2m=r2.uploadMesh(MeshData::makeCube(1)); MaterialHandle m2=r2.materials().createMaterial("M"); r2.resize(800,400);
  addCube(r2,s2,c2m,m2,{0,0,-20},{12,8,2},true); Entity hid=addCube(r2,s2,c2m,m2,{0,0,-40},{2,2,2}); Entity side=addCube(r2,s2,c2m,m2,{14,0,-40},{2,2,2});
  for(int i=0;i<2000;i++) addCube(r2,s2,c2m,m2,{rnd(g,-5,5),rnd(g,-5,5),500.f});   // filler beyond the far plane (frustum culled)
  s2.updateTransforms(); Camera cm; cm.position={0,0,0}; cm.farZ=200;
  RenderStats o0=r2.render(s2,cm); r2.settings.visibility.occlusion=true; RenderStats o1=r2.render(s2,cm);
  CHECK(o0.occluded==0&&o1.occluders==1&&o1.occluded==1&&o1.drawn+1==o0.drawn);
  (void)hid; (void)side;
  r2.settings.visibility.occlusion=false; RenderStats o2=r2.render(s2,cm); CHECK(o2.drawn==o0.drawn);
}

static void testSceneVersion(){
  std::printf("scene: world version\n");
  Scene sc; Entity p=sc.create("p"), c=sc.create("c",p); sc.updateTransforms(); uint32_t v0=sc.get(c).ver, p0=sc.get(p).ver; CHECK(v0>0&&p0>0);
  sc.updateTransforms(); CHECK(sc.get(c).ver==v0&&sc.get(p).ver==p0);                      // nothing moved: versions stable
  sc.get(p).position={1,0,0}; sc.updateTransforms(); CHECK(sc.get(p).ver!=p0&&sc.get(c).ver!=v0);   // parent moved: child's world changed too
  uint32_t v1=sc.get(c).ver; sc.get(c).position={0,0,0}; sc.updateTransforms(); CHECK(sc.get(c).ver==v1);
}

int main(){ testBvh(); testOcclusion(); testRenderer(); testSceneVersion(); std::printf(fails?"FAILED %d\n":"visibility tests OK\n",fails); return fails?1:0; }
