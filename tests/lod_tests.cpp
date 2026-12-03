// Stage 10.2 tests: mesh optimiser (weld / vertex cache / fetch), simplification, LOD selection + cross-fade + shadow LOD in the renderer (mock RHI).
#include "MockDevice.h"
#include "../engine/assets/MeshOptimizer.h"
#include "../engine/render/Renderer.h"
#include "../engine/world/World.h"
#include "../engine/assets/AssetManager.h"
#include <map>
#include <set>
using namespace nx;
int fails=0;

static bool validMesh(const MeshData& m){ if(m.indices.size()%3) return false; for(uint32_t i:m.indices) if(i>=m.vertices.size()) return false;
  for(const Vertex& v:m.vertices) if(!std::isfinite(v.px+v.py+v.pz+v.nx+v.ny+v.nz+v.u+v.v)) return false;
  for(size_t t=0;t<m.indices.size();t+=3) if(m.indices[t]==m.indices[t+1]||m.indices[t+1]==m.indices[t+2]||m.indices[t]==m.indices[t+2]) return false; return true; }
static std::set<std::array<uint32_t,3>> triSet(const MeshData& m){   // geometric identity of triangles (by quantised positions) independent of vertex order
  std::set<std::array<uint32_t,3>> s; auto id=[&](uint32_t i){ const Vertex& v=m.vertices[i]; return (uint32_t)(std::llround(v.px*1000)*73856093ll^std::llround(v.py*1000)*19349663ll^std::llround(v.pz*1000)*83492791ll); };
  for(size_t t=0;t<m.indices.size();t+=3){ std::array<uint32_t,3> a{id(m.indices[t]),id(m.indices[t+1]),id(m.indices[t+2])}; std::sort(a.begin(),a.end()); s.insert(a); } return s; }

static void testOptimizer(){
  std::printf("mesh optimizer\n");
  // unindexed triangle soup of a sphere: weld must recover the indexed topology
  MeshData sph=MeshData::makeSphere(.5f,48,24); MeshData soup; soup.uvSetCount=1;
  for(size_t i:std::vector<size_t>{}) (void)i;
  for(uint32_t idx:sph.indices){ soup.vertices.push_back(sph.vertices[idx]); soup.indices.push_back((uint32_t)soup.vertices.size()-1); } soup.computeBounds();
  const size_t soupVerts=soup.vertices.size(); MeshData w=soup; size_t removed=weldVertices(w);
  CHECK(removed>0&&w.vertices.size()<soupVerts/2&&validMesh(w)); CHECK(w.vertices.size()<=sph.vertices.size());
  CHECK(triSet(w).size()>=triSet(sph).size()-sph.indices.size()/30);               // same surface (poles lose degenerate triangles)
  // cache optimisation: ACMR improves on a shuffled-order mesh and the triangle set is preserved
  MeshData sh=sph; { std::vector<std::array<uint32_t,3>> t; for(size_t i=0;i<sh.indices.size();i+=3) t.push_back({sh.indices[i],sh.indices[i+1],sh.indices[i+2]});
    uint32_t seed=12345; for(size_t i=t.size();i>1;i--){ seed=seed*1664525u+1013904223u; std::swap(t[i-1],t[seed%i]); } sh.indices.clear(); for(auto& a:t){ sh.indices.push_back(a[0]); sh.indices.push_back(a[1]); sh.indices.push_back(a[2]); } }
  const float acmrShuffled=computeAcmr(sh.indices); MeshData oc=sh; optimizeVertexCache(oc); const float acmrOpt=computeAcmr(oc.indices);
  CHECK(oc.indices.size()==sh.indices.size()&&triSet(oc)==triSet(sh)); CHECK(acmrOpt<acmrShuffled*.6f&&acmrOpt<1.0f);
  std::printf("  ACMR shuffled %.2f -> tipsify %.2f\n",acmrShuffled,acmrOpt);
  // fetch reorder: vertices appear in first-use order; geometry identical
  MeshData fo=oc; optimizeVertexFetch(fo); { uint32_t next=0; bool seq=true; for(uint32_t i:fo.indices){ if(i==next) next++; else if(i>next) seq=false; } CHECK(seq&&next==fo.vertices.size()); } CHECK(triSet(fo)==triSet(oc));
  // full pipeline on the soup
  MeshData full=soup; MeshOptStats st=optimizeMesh(full); CHECK(st.verticesAfter<st.verticesBefore/2&&st.bytesAfter<st.bytesBefore&&st.acmrAfter<st.acmrBefore&&validMesh(full));
  std::printf("  soup: %zu -> %zu vertices, %zu -> %zu bytes, ACMR %.2f -> %.2f\n",st.verticesBefore,st.verticesAfter,st.bytesBefore,st.bytesAfter,st.acmrBefore,st.acmrAfter);
  // hostile input
  MeshData bad; bad.vertices.resize(3); bad.indices={0,1,9}; optimizeMesh(bad); weldVertices(bad); CHECK(bad.indices.empty()); MeshData empty; optimizeMesh(empty); optimizeVertexCache(empty); optimizeVertexFetch(empty);
  CHECK(computeAcmr({})==0.f);
}
static void testSimplify(){
  std::printf("simplification\n");
  MeshData sph=MeshData::makeSphere(.5f,64,32); const size_t tris=sph.indices.size()/3;
  for(float r:{.5f,.25f,.1f}){ SimplifyStats st; MeshData s=simplifyMesh(sph,r,&st); const size_t t=s.indices.size()/3;
    CHECK(validMesh(s)&&t>0&&t<=(size_t)(tris*r*1.25f)+8&&t>=(size_t)(tris*r*.2f)); CHECK(st.trianglesAfter==t&&st.verticesAfter==s.vertices.size()&&s.bounds.min.x==sph.bounds.min.x&&s.bounds.max.y==sph.bounds.max.y);
    float minR=1e9f,maxR=0; for(const Vertex& v:s.vertices){ float rr=std::sqrt(v.px*v.px+v.py*v.py+v.pz*v.pz); minR=std::min(minR,rr); maxR=std::max(maxR,rr); }
    CHECK(maxR<=.5f*1.001f&&minR>.5f*(r>=.25f?.85f:.6f)); for(const Vertex& v:s.vertices){ float l=std::sqrt(v.nx*v.nx+v.ny*v.ny+v.nz*v.nz); CHECK(std::fabs(l-1.f)<1e-3f); }
    std::printf("  ratio %.2f: %zu -> %zu triangles, radius %.3f..%.3f\n",r,tris,t,minR,maxR); }
  { MeshData same=simplifyMesh(sph,1.f); CHECK(same.indices==sph.indices); MeshData nan=simplifyMesh(sph,std::nanf("")); CHECK(nan.indices==sph.indices); MeshData zero=simplifyMesh(sph,0.f); CHECK(zero.indices==sph.indices); }
  { MeshData skinned=sph; skinned.skin.resize(sph.vertices.size()); MeshData r=simplifyMesh(skinned,.5f); CHECK(r.indices==skinned.indices); }   // skinned: untouched
  auto chain=generateLodChain(sph,{.5f,.25f,.1f,.0001f}); CHECK(chain.size()>=2&&chain.size()<=3); for(size_t i=1;i<chain.size();i++) CHECK(chain[i].indices.size()<chain[i-1].indices.size());
  CHECK(generateLodChain(MeshData::makeCube(1),{.5f}).empty());                                                    // 12 triangles: below minTriangles, no LOD
}

static Entity put(Scene& sc,Vec3 p){ Entity e=sc.create("o"); sc.get(e).position=p; return e; }
static void testRendererLod(){
  std::printf("renderer LOD\n");
  MockDevice dev; Renderer rr(dev); Scene sc; rr.resize(800,400);
  MeshData hi=MeshData::makeSphere(.5f,48,24); auto chain=generateLodChain(hi,{.5f,.2f,.08f}); CHECK(chain.size()==3);
  std::vector<GpuMesh> levels{rr.uploadMesh(hi)}; for(auto& c:chain) levels.push_back(rr.uploadMesh(c));
  const uint32_t grp=rr.createLodGroup(levels); CHECK(grp!=0xFFFFFFFFu&&rr.lodLevelCount(grp)==4);
  CHECK(rr.createLodGroup({levels[0]})==0xFFFFFFFFu);                                   // a group needs at least two levels
  MaterialHandle mat=rr.materials().createMaterial("M");
  auto add=[&](Vec3 p){ Entity e=put(sc,p); Drawable d; d.mesh=levels[0]; d.entity=e; d.material=mat; d.lodGroup=grp; rr.add(d); return e; };
  Entity e3=add({0,0,-3}), e8=add({0,0,-8}), e20=add({0,0,-20}), e60=add({0,0,-60}); sc.updateTransforms();
  Camera cam; cam.position={0,0,0}; cam.farZ=300; rr.settings.lod.crossFade=false; rr.settings.lod.shadowLodOffset=0; rr.settings.shadows.enabled=false;
  auto levelOf=[&](Entity e){ int lv=-1; rr.forEachDrawable([&](Drawable& d){ if(d.entity.index==e.index&&!d.lodAux) lv=d.lodLevel; }); return lv; };
  RenderStats a=rr.render(sc,cam);
  CHECK(levelOf(e3)==0&&levelOf(e8)==1&&levelOf(e20)==2&&levelOf(e60)==3); CHECK(a.lodLevelCount[0]==1&&a.lodLevelCount[3]==1&&a.lodSwitches==3);
  rr.settings.lod.enabled=false; RenderStats off=rr.render(sc,cam); rr.settings.lod.enabled=true; RenderStats on=rr.render(sc,cam);
  CHECK(off.triangles==4*(uint32_t)(hi.indices.size()/3)&&on.triangles<off.triangles/2&&on.drawn==off.drawn);
  std::printf("  triangles %u (LOD off) -> %u (LOD on)\n",off.triangles,on.triangles);
  CHECK(levelOf(e3)==0);                                                                // re-enabled: level 0 object stays 0
  // hysteresis: metric = 1.5/dist; level 1 below .30 (dist>5), back to 0 only above .30*1.15 (dist<4.35)
  Entity eh=add({0,0,-5.1f}); sc.updateTransforms(); rr.render(sc,cam); CHECK(levelOf(eh)==1);
  sc.get(eh).position={0,0,-4.9f}; sc.updateTransforms(); rr.render(sc,cam); CHECK(levelOf(eh)==1);   // inside the hysteresis band
  sc.get(eh).position={0,0,-4.f}; sc.updateTransforms(); rr.render(sc,cam); CHECK(levelOf(eh)==0);
  // distance mode + bias
  rr.settings.lod.useScreenSize=false; rr.render(sc,cam); CHECK(levelOf(e8)==0&&levelOf(e20)==1&&levelOf(e60)==2);       // thresholds 20 / 45 / 90 m
  rr.settings.lod.bias=2.f; rr.render(sc,cam); CHECK(levelOf(e60)==1);                                                     // bias 2 doubles the distances
  rr.settings.lod.useScreenSize=true; rr.settings.lod.bias=1.f;
  // per-object override: disabled -> always level 0 (base mesh); bias; custom thresholds
  { LodOverride o; o.enabled=false; uint32_t id=rr.createLodOverride(o); rr.forEachDrawable([&](Drawable& d){ if(d.entity.index==e60.index) d.lodOverride=id; }); rr.render(sc,cam); CHECK(levelOf(e60)==0);
    o.enabled=true; o.customThresholds=true; o.screen[0]=.001f; o.screen[1]=.0005f; o.screen[2]=.0001f; rr.setLodOverride(id,o); rr.render(sc,cam); CHECK(levelOf(e60)==0);   // thresholds far below the metric
    rr.releaseLodOverride(id); rr.render(sc,cam); CHECK(levelOf(e60)==3); }
  // cull size: objects below the screen-size threshold vanish from the main view
  rr.settings.lod.cullScreenSize=.05f; RenderStats cs=rr.render(sc,cam); CHECK(cs.lodCulled>=1&&cs.drawn<on.drawn+1); rr.settings.lod.cullScreenSize=0.f;
  // cross-fade: a switch starts a fade (two draws), completes after fadeSeconds, frame-local copies never leak into the drawable list
  rr.settings.lod.crossFade=true; rr.settings.lod.fadeSeconds=.25f; size_t count0=0; rr.forEachDrawable([&](Drawable&){ count0++; });
  sc.get(e20).position={0,0,-8}; sc.updateTransforms(); RenderStats f0=rr.render(sc,cam);          // level 2 -> 1
  CHECK(f0.lodFading==1&&f0.lodSwitches==1); size_t count1=0; rr.forEachDrawable([&](Drawable&){ count1++; }); CHECK(count1==count0);
  RenderStats base=rr.render(sc,cam); CHECK(base.lodFading==1); int frames=1; while(rr.render(sc,cam).lodFading&&frames<100) frames++; CHECK(frames>=12&&frames<=20);
  std::printf("  cross-fade lasted %d frames at 60 fps (0.25 s)\n",frames);
  CHECK(levelOf(e20)==1);
  // fade passes: drawn counts both levels while fading, ghost is excluded from reflections/probes (no crash with probes on)
  rr.settings.probes.enabled=true; ReflectionProbeDesc pd; pd.position={0,2,0}; rr.addReflectionProbe(pd); sc.get(e20).position={0,0,-30}; sc.updateTransforms(); for(int i=0;i<4;i++) rr.render(sc,cam);
  // shadow LOD: casters use a coarser level; proxies are frame-local and only exist when the level differs
  rr.settings.lod.shadowLodOffset=1; rr.settings.lod.crossFade=false; LightDesc sun; sun.type=LightType::Directional; sun.direction={0,-1,-.2f}; sun.castShadows=true; rr.addLight(sun); rr.settings.shadows.enabled=true;
  RenderStats sh=rr.render(sc,cam); CHECK(sh.lodShadowProxies>=3&&sh.lodShadowProxies<=6); size_t count2=0; rr.forEachDrawable([&](Drawable&){ count2++; }); CHECK(count2==count0);
  rr.settings.lod.shadowLodOffset=0; RenderStats sh0=rr.render(sc,cam); CHECK(sh0.lodShadowProxies==0);
  // release: drawables return to the base mesh and level 0
  rr.releaseLodGroup(grp); RenderStats rel=rr.render(sc,cam); CHECK(rel.triangles==off.triangles+(uint32_t)(hi.indices.size()/3)); CHECK(rr.lodLevelCount(grp)==0);
}

static void testWorldLod(){
  std::printf("world LodGroup component\n");
  MockDevice dev; Renderer r(dev); AssetManagerDesc ad{false,false,4,{}}; AssetManager am(r,ad); Scene sc; World w(sc,r,am); r.resize(320,240);
  ObjectId s=w.create("ball"); std::string err; CHECK(w.addComponent(s,"MeshRenderer",&err)); w.setProperty(s,"MeshRenderer","primitive",Json("sphere")); w.sync();
  auto lodOf=[&](ObjectId id){ uint32_t g=0xFFFFFFFFu; Object* o=w.find(id); r.forEachDrawable([&](Drawable& d){ if(d.entity.index==o->entity.index) g=d.lodGroup; }); return g; };
  CHECK(lodOf(s)==0xFFFFFFFFu);                                                                   // no component: no LOD (existing scenes unchanged)
  CHECK(w.addComponent(s,"LodGroup",&err)); w.sync(); CHECK(lodOf(s)!=0xFFFFFFFFu&&r.lodLevelCount(lodOf(s))==4); CHECK(w.lodStatus(s).withLevels==1&&w.lodStatus(s).maxLevels==4);
  CHECK(w.setProperty(s,"LodGroup","bias",Json(2.0))&&w.find(s)->lod->bias==2.f); CHECK(w.setProperty(s,"LodGroup","mode",Json("distance"))&&w.find(s)->lod->mode==LodModeC::Distance);
  CHECK(!w.setProperty(s,"LodGroup","mode",Json("nonsense"))); CHECK(w.setProperty(s,"LodGroup","bias",Json(1e9))&&w.find(s)->lod->bias==20.f);   // clamped
  CHECK(w.setProperty(s,"LodGroup","shadowOffset",Json(2))&&w.find(s)->lod->shadowOffset==2); w.sync();
  Camera cam; cam.position={0,0,0}; sc.get(w.find(s)->entity).position={0,0,-60}; sc.updateTransforms(); r.settings.lod.crossFade=false; r.settings.shadows.enabled=false;
  r.settings.lod.useScreenSize=true; w.setProperty(s,"LodGroup","mode",Json("screenSize")); w.setProperty(s,"LodGroup","bias",Json(1.0)); w.sync(); RenderStats st=r.render(sc,cam); CHECK(st.lodLevelCount[3]==1);
  w.setProperty(s,"LodGroup","enabled",Json(false)); w.sync(); st=r.render(sc,cam); CHECK(st.lodLevelCount[0]==1&&st.lodLevelCount[3]==0);   // per-object override disables LOD
  // removing the component restores the base mesh
  CHECK(w.removeComponent(s,"LodGroup")); w.sync(); CHECK(lodOf(s)==0xFFFFFFFFu); st=r.render(sc,cam); CHECK(st.lodSwitches==0&&st.triangles==(uint32_t)MeshData::makeSphere(.5f,32,16).indices.size()/3);
}

int main(){ testOptimizer(); testSimplify(); testRendererLod(); testWorldLod(); std::printf(fails?"FAILED %d\n":"lod tests OK\n",fails); return fails?1:0; }
