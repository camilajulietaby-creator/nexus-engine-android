// Stage 9.1 navigation tests: NavMesh on synthetic geometry (exact, no physics), then NavSystem on a real World + ScenePhysics.
#include "MockDevice.h"
#include "navigation/NavSystem.h"
#include "physics/ScenePhysics.h"
#include "core/Log.h"
#include <chrono>
#include <cmath>
#include <random>
using namespace nx; using namespace nx::nav;
int fails=0;
static bool near(float a,float b,float e=1e-2f){ return std::fabs(a-b)<=e; }
// Height-field world: h(x,z) -> ground height or NaN (void); "tall" cells block headroom.
struct HF:IGeometrySource {
  std::function<float(float,float)> h=[](float,float){ return 0.f; }; std::function<bool(float,float,float)> blocked=[](float,float,float){ return false; };
  bool ground(float x,float z,float,float,float& y,Vec3& n)const override{ float v=h(x,z); if(!std::isfinite(v)) return false; y=v; float e=.05f; float gx=(h(x+e,z)-h(x-e,z))/(2*e), gz=(h(x,z+e)-h(x,z-e))/(2*e);
    if(!std::isfinite(gx)||!std::isfinite(gz)){ gx=gz=0; } n=normalize(Vec3{-gx,1,-gz}); return true; }
  bool headroom(float x,float y,float z,float height)const override{ return !blocked(x,y,z)&&height>0; }
};
static NavSettings S(float r=.4f){ NavSettings s; s.cellSize=.5f; s.agentRadius=r; s.tileCells=16; s.bounds={{-300,-50,-300},{300,50,300}}; return s; }
static bool pathValid(NavMesh& m,const PathResult& p){ if(p.points.empty()) return false; for(auto& q:p.points) if(!m.isWalkable(q)) return false; for(size_t i=1;i<p.points.size();i++) if(!m.lineWalkable(p.points[i-1],p.points[i])) return false; return true; }

static void testBasics(){
  std::printf("navmesh: open ground, walls, voids\n");
  HF g; NavMesh m(S()); m.setSource(&g); PathResult p;
  CHECK(m.findPath({-10,0,-10},{10,0,10},p)&&p.found&&!p.partial&&p.points.size()==2&&near(p.length,28.28f,.05f)&&pathValid(m,p));               // open ground: one straight segment
  CHECK(near(p.points.front().x,-10)&&near(p.points.back().z,10)); float y; CHECK(m.sampleHeight({0,5,0},y)&&near(y,0)&&m.isWalkable({3.3f,0,-4.1f}));
  // a wall (height 3) at |x|<.5, z in [-10,10]: the only way is around its end
  g.h=[](float x,float z){ return (std::fabs(x)<.5f&&std::fabs(z)<10.f)?3.f:0.f; }; m.setSource(&g);
  CHECK(m.findPath({-5,0,0},{5,0,0},p)&&p.found&&!p.partial&&p.length>20.f&&pathValid(m,p)&&p.points.size()>=3);
  for(auto& q:p.points) CHECK(!(std::fabs(q.x)<.5f+.4f&&std::fabs(q.z)<10.f&&q.y>1));                                                          // never on / inside the wall, keeps the agent radius
  float minClear=1e9f; for(float t=0;t<1.f;t+=.02f) for(size_t i=1;i<p.points.size();i++){ Vec3 a=p.points[i-1],b=p.points[i]; Vec3 q=a+(b-a)*t; if(std::fabs(q.z)<10.f) minClear=std::min(minClear,std::fabs(q.x)); } CHECK(minClear>=.5f);
  // void (no ground) in a disc: path bends around, start inside the void snaps out
  g.h=[](float x,float z){ return (x*x+z*z<25.f)?NAN:0.f; }; m.setSource(&g); CHECK(m.findPath({-8,0,0},{8,0,0},p)&&p.found&&p.length>16.5f&&pathValid(m,p)&&!m.isWalkable({0,0,0}));
  Vec3 sn; CHECK(m.nearest({0,0,0},10.f,sn)&&length(Vec3{sn.x,0,sn.z})>=4.8f&&!m.nearest({0,0,0},2.f,sn));
  CHECK(!m.findPath({0,0,0},{8,0,0},p)&&m.findPath({0,0,0},{8,0,0},p,8.f)&&p.found&&m.isWalkable(p.points.front()));                                  // start snapped to the nearest walkable cell
  // far from any walkable cell: no path
  CHECK(!m.findPath({0,0,0},{8,0,0},p,1.f)&&!p.found);
}
static void testRules(){
  std::printf("navmesh: slope, step height, agent radius\n");
  HF g; PathResult p;
  // ramp rising along +x: 30 deg walkable, 60 deg not
  auto ramp=[&](float deg){ float k=std::tan(deg*3.14159265f/180.f); g.h=[k](float x,float){ return x<0?0.f:(x<4.f?k*x:k*4.f); }; };
  { NavMesh m(S(0.f)); ramp(30.f); m.setSource(&g); CHECK(m.findPath({-3,0,0},{8,0,0},p)&&!p.partial&&near(p.points.back().y,std::tan(30*3.14159265f/180)*4,.1f)); }
  { NavMesh m(S(0.f)); ramp(60.f); m.setSource(&g); CHECK(m.findPath({-3,0,0},{8,0,0},p)&&p.partial); }                                  // steep: the plateau is unreachable
  // stairs: 0.3 steps climbable, 0.6 not (stepHeight .4)
  { NavMesh m(S(0.f)); g.h=[](float x,float){ return x<0?0.f:std::floor(x/1.f)*.3f+.3f; }; g.h=[](float x,float){ if(x<0) return 0.f; return std::min(1.2f,(std::floor(x)+1.f)*.3f); }; m.setSource(&g); CHECK(m.findPath({-2,0,0},{3.5f,0,0},p)&&!p.partial); }
  { NavMesh m(S(0.f)); g.h=[](float x,float){ if(x<0) return 0.f; return std::min(2.4f,(std::floor(x)+1.f)*.6f); }; m.setSource(&g); CHECK(m.findPath({-2,0,0},{3.5f,0,0},p)&&p.partial); }
  // corridor between two tall walls, width 0.8 vs 1.6; agent radius .4 needs > 0.8 + margin
  auto corridor=[&](float w){ g.h=[w](float x,float z){ return (std::fabs(z)>w/2&&x>-1&&x<12)?4.f:0.f; }; };
  { NavMesh m(S(.4f)); corridor(.8f); m.setSource(&g); CHECK(m.findPath({-4,0,0},{14,0,0},p)&&p.partial); }
  { NavMesh m(S(.4f)); corridor(2.0f); m.setSource(&g); CHECK(m.findPath({-4,0,0},{14,0,0},p)&&!p.partial&&pathValid(m,p)); }
  // headroom: a low ceiling over x in [2,4] blocks a 1.8 m agent
  { NavMesh m(S(0.f)); g.h=[](float,float){ return 0.f; }; g.blocked=[](float x,float y,float){ return x>2&&x<4&&y<2.f; }; m.setSource(&g); CHECK(!m.isWalkable({3,0,0})&&m.isWalkable({5,0,0})); g.blocked=[](float,float,float){ return false; }; }
}
static void testObstacles(){
  std::printf("navmesh: dynamic obstacles\n");
  HF g; NavMesh m(S()); m.setSource(&g); PathResult p; AABB door{{-.5f,0,-30},{.5f,3,30}};                                                 // a 60 m wall across the route
  CHECK(m.findPath({-5,0,0},{5,0,0},p)&&near(p.length,10,.05f)); uint64_t r0=m.revision(); m.setObstacle(7,door); CHECK(m.revision()>r0&&m.obstacleCount()==1); uint64_t r1=m.revision(); m.setObstacle(7,door); CHECK(m.revision()==r1);   // unchanged: no invalidation
  CHECK(!m.isWalkable({0,0,0})&&!m.isWalkable({.8f,0,0})&&m.isWalkable({1.5f,0,0})); CHECK(m.findPath({-5,0,0},{5,0,0},p)&&p.length>60.f);                  // goes around (obstacle is 60 long)
  m.setObstacle(7,AABB{{-.5f,0,-100},{.5f,3,100}}); CHECK(m.findPath({-5,0,0},{5,0,0},p)&&p.partial);
  m.removeObstacle(7); CHECK(m.obstacleCount()==0&&m.findPath({-5,0,0},{5,0,0},p)&&!p.partial&&near(p.length,10,.05f)); m.removeObstacle(7); m.removeObstacle(12345);
  m.setObstacle(1,AABB{{NAN,0,0},{1,1,1}}); CHECK(m.obstacleCount()==0);                                                                    // garbage ignored
  m.setObstacle(2,AABB{{3,2.5f,-1},{4,3,1}});                                                  // obstacle above head height must not block (next line)
  CHECK(m.isWalkable({3.5f,0,0}));
}
static void testLargeWorld(){
  std::printf("navmesh: large world (lazy tiles, eviction), robustness, speed\n");
  HF g; g.h=[](float x,float z){ return 0.f*x+0.f*z; }; NavSettings s=S(); s.bounds={{-2000,-50,-2000},{2000,50,2000}}; s.maxTiles=64; NavMesh m(s); m.setSource(&g); PathResult p;
  CHECK(m.stats().tiles==0); CHECK(m.findPath({0,0,0},{600,0,0},p)&&p.found&&near(p.length,600,.5f)); NavStats st=m.stats(); CHECK(st.tiles>0&&st.tiles<=64&&st.evictions>0==(st.bakes>64)); std::printf("  600 m path: %.2f ms, %zu tiles baked, %zu resident (%zu KiB), %zu expanded\n",st.lastQueryMs,st.bakes,st.tiles,st.bytes/1024,st.lastExpanded);
  CHECK(!m.findPath({0,0,0},{5000,0,0},p));                                                                                                    // outside the lazy bounds: no tiles, no path
  CHECK(!m.findPath({NAN,0,0},{1,0,0},p)&&!m.findPath({0,0,0},{INFINITY,0,0},p)&&!m.findPath({1e30f,0,0},{0,0,0},p)&&!m.isWalkable({NAN,0,NAN})&&!m.lineWalkable({0,0,0},{NAN,0,0})); Vec3 o; CHECK(!m.nearest({NAN,0,0},5,o)&&!m.nearest({0,0,0},NAN,o));
  NavSettings w=S(); w.maxSearchNodes=200; NavMesh lim(w); lim.setSource(&g); CHECK(lim.findPath({0,0,0},{200,0,200},p)&&p.partial&&p.expanded<=201);        // search budget bounds the work
  // fuzz: random terrain, random queries: every returned path is walkable end to end
  std::mt19937 rng(7); int found=0; for(int round=0;round<12;round++){ HF f; float a=(float)(rng()%100)/50.f, b=(float)(rng()%100)/50.f, th=.2f+(rng()%100)/100.f*.8f;
    f.h=[a,b,th](float x,float z){ float v=std::sin(x*.31f*a+1)*std::cos(z*.27f*b+2); return v>th?NAN:(v<-.9f?3.f:v*.25f); }; NavMesh fm(S(.3f)); fm.setSource(&f);
    for(int q=0;q<12;q++){ Vec3 s0{(float)((int)(rng()%80)-40),0,(float)((int)(rng()%80)-40)}, e0{(float)((int)(rng()%80)-40),0,(float)((int)(rng()%80)-40)}; PathResult r; if(fm.findPath(s0,e0,r,3.f)){ found++; CHECK(pathValid(fm,r)); CHECK(r.length>=0); } } }
  CHECK(found>20); NavMesh e(S()); PathResult r; CHECK(!e.findPath({0,0,0},{1,0,0},r)&&e.bake({{0,0,0},{10,1,10}})==0);                                                  // no source: nothing happens
  NavMesh b(S()); b.setSource(&g); CHECK(b.bake({{-10,-1,-10},{10,1,10}})>=4&&b.stats().tiles>=4&&!b.walkableCellsIn({{-5,0,-5},{5,1,5}},100000).empty()); size_t t0=b.stats().tiles; b.invalidate({{-1,-1,-1},{1,1,1}}); CHECK(b.stats().tiles<t0);
}

// ---- NavSystem on a real World + physics ----
struct Env { MockDevice dev; Renderer renderer{dev}; AssetManagerDesc d{false,false,4,{}}; AssetManager am{renderer,d}; Scene scene; World world{scene,renderer,am};
  Env(){ renderer.resize(320,240); Log::instance().clear(); }
  ObjectId box(const char* n,Vec3 pos,Vec3 size,bool rb=false){ ObjectId id=world.create(n); world.addComponent(id,"MeshRenderer"); world.addComponent(id,"Collider"); world.setProperty(id,"Collider","size",Json::array()); Json a=Json::array(); a.push(size.x); a.push(size.y); a.push(size.z); world.setProperty(id,"Collider","size",a); if(rb) world.addComponent(id,"Rigidbody"); world.setWorldTransform(id,Transform{pos,Quat{},{1,1,1}}); return id; }
  Vec3 pos(ObjectId i){ world.refreshTransforms(); return world.worldTransform(i).position; } };
static float dist2(Vec3 a,Vec3 b){ return length(Vec3{a.x-b.x,0,a.z-b.z}); }
static void testSystem(){
  std::printf("NavSystem: physics geometry, agents, obstacles, re-path, destroy\n");
  Env E; World& w=E.world; E.box("Floor",{0,-.5f,0},{80,1,80}); E.box("WallA",{0,1,-4},{1,2,20}); ObjectId agent=w.create("Agent"); w.addComponent(agent,"NavAgent"); w.setWorldTransform(agent,Transform{{-10,0,0},Quat{},{1,1,1}});
  w.setProperty(agent,"NavAgent","speed",Json(6)); w.setProperty(agent,"NavAgent","stoppingDistance",Json(.1f));
  phys::ScenePhysics sim(w); CHECK(sim.start()); NavSystem nav(w); NavSettings s; s.cellSize=.5f; s.tileCells=16; s.bounds={{-40,-5,-40},{40,10,40}}; nav.configure(s); nav.bindPhysics(&sim);
  CHECK(!nav.setDestination(9999,{1,0,0})&&!nav.setDestination(E.world.create("NoAgent"),{1,0,0}));
  CHECK(nav.setDestination(agent,{10,0,0})&&nav.info(agent).status==AgentStatus::Moving&&nav.info(agent).waypoints>=3); float maxSpeed=0, prevX=-10; bool crossedWall=false; Vec3 last=E.pos(agent); int n=0;
  for(;n<1200&&nav.info(agent).status==AgentStatus::Moving;n++){ nav.update(1.f/60); sim.update(1.f/60); Vec3 p=E.pos(agent); maxSpeed=std::max(maxSpeed,dist2(p,last)*60); last=p; if(std::fabs(p.x)<.9f&&p.z<6.f&&p.z>-14.f) crossedWall=true; (void)prevX; }
  CHECK(nav.info(agent).status==AgentStatus::Arrived&&dist2(E.pos(agent),{10,0,0})<=.2f&&!crossedWall&&maxSpeed<=6.05f&&n<1200); std::printf("  arrived after %d frames, max speed %.2f m/s, nav update %.3f ms\n",n,maxSpeed,nav.stats().lastUpdateMs);
  CHECK(near(E.pos(agent).y,0,.1f)); Vec3 f=w.worldTransform(agent).rotation.rotate({0,0,-1}); CHECK(f.x>.5f);                                                                                                   // faces its last movement direction (+x)
  // obstacle appears on the route: agent re-paths and still arrives, never entering it
  CHECK(nav.setDestination(agent,{-10,0,0})); for(int i=0;i<40;i++){ nav.update(1.f/60); sim.update(1.f/60); }
  ObjectId ob=w.create("Crate"); w.addComponent(ob,"NavObstacle"); Json sz=Json::array(); sz.push(2); sz.push(2); sz.push(30); w.setProperty(ob,"NavObstacle","size",sz); w.setWorldTransform(ob,Transform{{3.f,1,10},Quat{},{1,1,1}});
  uint32_t rp0=nav.info(agent).repaths; bool inside=false; for(n=0;n<1500&&nav.info(agent).status==AgentStatus::Moving;n++){ nav.update(1.f/60); sim.update(1.f/60); Vec3 p=E.pos(agent); if(std::fabs(p.x-3.f)<1.f&&p.z>-5&&p.z<25) inside=true; }
  CHECK(nav.info(agent).status==AgentStatus::Arrived&&!inside&&nav.info(agent).repaths>rp0&&nav.stats().obstacles==1&&dist2(E.pos(agent),{-10,0,0})<.3f);
  // destroying the obstacle frees the mesh; destroying the agent mid-move is safe
  w.destroy(ob); nav.update(.016f); CHECK(nav.stats().obstacles==0); CHECK(nav.setDestination(agent,{10,0,5})); nav.update(.016f); w.destroy(agent); for(int i=0;i<5;i++){ nav.update(.016f); sim.update(.016f); } CHECK(nav.stats().agents==0);
  // unreachable goal: partial / failed, no crash; follow a moving target
  ObjectId a2=w.create("A2"); w.addComponent(a2,"NavAgent"); w.setWorldTransform(a2,Transform{{-10,0,10},Quat{},{1,1,1}}); CHECK(nav.setDestination(a2,{0,0,500})==false||nav.info(a2).status!=AgentStatus::Idle);
  ObjectId tg=w.create("Target"); w.setWorldTransform(tg,Transform{{10,0,10},Quat{},{1,1,1}}); CHECK(nav.setFollowTarget(a2,tg)); float d0=dist2(E.pos(a2),E.pos(tg)); for(int i=0;i<180;i++){ if(i==60) w.setWorldTransform(tg,Transform{{10,0,-10},Quat{},{1,1,1}}); nav.update(1.f/60); sim.update(1.f/60); }
  CHECK(dist2(E.pos(a2),E.pos(tg))<d0&&nav.stats().repaths>0); nav.stopAgent(a2); CHECK(nav.info(a2).status==AgentStatus::Idle); CHECK(!nav.setFollowTarget(a2,424242));
  // rigid-body agent: moved through teleport so the physics body follows
  ObjectId rb=E.box("RB",{-10,.5f,-10},{1,1,1},true); w.addComponent(rb,"NavAgent"); sim.syncNow(); CHECK(nav.setDestination(rb,{-10,0,-2})); for(int i=0;i<200;i++){ nav.update(1.f/60); sim.update(1.f/60); } CHECK(dist2(E.pos(rb),{-10,0,-2})<.8f);
  nav.reset(); CHECK(nav.stats().agents==0&&nav.stats().obstacles==0); nav.bindPhysics(nullptr); PathResult pr; CHECK(!nav.findPath({0,0,0},{1,0,0},pr)); sim.stop();
}
int main(){ testBasics(); testRules(); testObstacles(); testLargeWorld(); testSystem(); if(fails){ std::printf("NAV TESTS FAILED: %d\n",fails); return 1; } std::printf("NAV TESTS PASSED\n"); return 0; }
