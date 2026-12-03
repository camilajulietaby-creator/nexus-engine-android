#pragma once
// NavSystem (Stage 9.1): connects NavMesh to the World. Geometry comes from the physics world (colliders) through ScenePhysics::raycast, `NavObstacle` components carve the mesh
// (moving obstacles supported), `NavAgent` components are moved along computed paths (speed / acceleration / turning / stopping distance), re-pathing when obstacles change or a
// followed target moves. C++ API here, C# API through the host table (nav_* functions in ScriptABI.h). Main thread only.
#include "NavMesh.h"
#include "world/World.h"
#include <memory>
#include <unordered_map>
namespace nx::phys { class ScenePhysics; }
namespace nx::nav {
enum class AgentStatus:uint8_t { Idle, Moving, Arrived, Failed, Partial };
const char* toString(AgentStatus);
struct AgentInfo { AgentStatus status=AgentStatus::Idle; Vec3 destination{}, velocity{}; float remaining=0; size_t waypoints=0; uint32_t repaths=0; bool hasPath=false; };
struct NavSystemStats { size_t agents=0, moving=0, obstacles=0, repaths=0, failedPaths=0; double lastUpdateMs=0; };

class NavSystem {
public:
  explicit NavSystem(World& w);
  ~NavSystem();
  NavMesh& mesh(){ return mesh_; }
  void configure(const NavSettings& s){ mesh_.configure(s); }
  void bindPhysics(phys::ScenePhysics* p);                    // geometry source + agent teleport (keeps rigid bodies in sync)
  void setSource(const IGeometrySource* s);
  const IGeometrySource* physicsSource()const;                // nullptr when no ScenePhysics is bound
  void releasePhysicsKeepMesh();                              // drops the physics binding but keeps the baked tiles (offline bake with a temporary simulation)
  size_t bake(const AABB& area){ return mesh_.bake(area); }
  void update(float dt);                                      // obstacles -> agents (call before physics, like scripts / animation)
  bool setDestination(ObjectId agent,Vec3 dest);              // computes the path now; false: no NavAgent, no navmesh at either end, or unreachable (status Failed)
  bool setFollowTarget(ObjectId agent,ObjectId target);       // 0 stops following
  void stopAgent(ObjectId agent);
  AgentInfo info(ObjectId agent)const;
  bool findPath(Vec3 from,Vec3 to,PathResult& out){ return mesh_.findPath(from,to,out); }
  const std::vector<Vec3>* path(ObjectId agent)const;
  NavSystemStats stats()const{ NavSystemStats s=stats_; s.agents=agents_.size(); s.obstacles=mesh_.obstacleCount(); return s; }
  void reset();                                               // forgets agent state (play mode start / stop)
  std::function<void(ObjectId,Vec3)> onArrive;                // optional notification
private:
  struct Agent { std::vector<Vec3> path; size_t idx=0; Vec3 dest{}; Vec3 vel{}; float speed=0; AgentStatus status=AgentStatus::Idle; uint64_t pathRev=0; ObjectId follow=0; Vec3 followPos{}; float repathCd=0, retryCd=0; uint32_t repaths=0; bool partial=false; };
  class PhysSource;
  bool plan(ObjectId id,Agent& a,Vec3 from,Vec3 dest);
  void syncObstacles(); void step(ObjectId id,Agent& a,const NavAgentC& c,float dt);
  World& w_; NavMesh mesh_; std::unique_ptr<PhysSource> physSrc_; const IGeometrySource* custom_=nullptr; phys::ScenePhysics* phys_=nullptr;
  std::unordered_map<ObjectId,Agent> agents_; std::unordered_map<ObjectId,AABB> obsCache_; NavSystemStats stats_;
};
}
