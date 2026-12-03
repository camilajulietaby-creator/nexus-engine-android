#pragma once
// Scene files: "nexus-scene" JSON, versioned. Full specification: docs/SCENE_FORMAT.md.
//  - Loading validates the whole document BEFORE touching the World (a rejected file leaves the scene unchanged).
//  - Unknown fields are ignored, unknown components are preserved; a newer `version` loads with a warning unless
//    `minReaderVersion` exceeds kSceneFormatVersion (then it is rejected).
//  - Missing referenced files (models, materials, material textures) never abort the load: references are kept and reported.
#include "World.h"
namespace nx {
constexpr int kSceneFormatVersion=8;   // 6 = Stage 9.2: ParticleEmitter (+ Terrain, Vegetation, Water, Weather as they land); 5 = Stage 9.1: NavAgent / NavObstacle / AudioSource / AudioListener components; 4 = Stage 8: Scripts component; 3 = Stage 7: Animator component; 2 = Stage 6: Rigidbody/Collider components + settings.physics (older files load unchanged; unknown components are preserved)
struct SceneLoadResult { bool ok=false; std::string error; int version=0; std::vector<std::string> warnings; std::vector<MissingResource> missing; };
Json sceneToJson(World& w,const Json* editorExtra=nullptr);
SceneLoadResult sceneFromJson(World& w,const Json& j,Json* editorExtraOut=nullptr);
bool saveSceneFile(World& w,const std::string& absPath,std::string* err=nullptr,const Json* editorExtra=nullptr);   // atomic: temp + rename
SceneLoadResult loadSceneFile(World& w,const std::string& absPath,Json* editorExtraOut=nullptr);
}
