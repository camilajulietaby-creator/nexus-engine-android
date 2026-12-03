#ifndef NEXUS_PHYSICS_CAPI_H
#define NEXUS_PHYSICS_CAPI_H
/* NEXUS physics - flat C API (Stage 6).
 * Purpose: the stable, ABI-friendly surface that a managed scripting layer (C# via P/Invoke, see scripting/csharp/NexusPhysics.cs) will call.
 * NO scripting runtime exists in the engine yet: this API is exercised only by C/C++ code (tests/scene_physics_tests.cpp).
 * Conventions: every function returns 1 on success and 0 on failure unless stated; objects are identified by their persistent World ObjectId;
 * `NxScenePhysics*` is an opaque handle to a running nx::phys::ScenePhysics (see nx_physics_handle() in the C++ section). Main thread only. */
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif
#if defined(_WIN32)
#define NX_API __declspec(dllexport)
#else
#define NX_API __attribute__((visibility("default")))
#endif
typedef struct NxScenePhysics NxScenePhysics;
typedef uint64_t NxObjectId;
typedef struct { float x, y, z; } NxVec3;
typedef struct { float x, y, z, w; } NxQuat;
enum { NX_FORCE=0, NX_ACCELERATION=1, NX_IMPULSE=2, NX_VELOCITY_CHANGE=3 };                     /* ForceMode */
enum { NX_COLLISION_ENTER=0, NX_COLLISION_STAY=1, NX_COLLISION_EXIT=2, NX_TRIGGER_ENTER=3, NX_TRIGGER_STAY=4, NX_TRIGGER_EXIT=5 };   /* event types */
typedef struct { int32_t type; NxObjectId self, other; NxVec3 point, normal; float impulse; } NxCollisionEvent;
typedef void (*NxEventCallback)(const NxCollisionEvent* e, void* user);
typedef struct { NxObjectId object; NxVec3 point, normal; float distance; } NxRayHit;
typedef struct { float radius, height, stepOffset, slopeLimitDeg, skinWidth, groundSnapDistance, pushPower; int32_t layer; } NxCharacterDesc;
typedef struct { int32_t grounded, hitWall, hitCeiling, onSteepSlope; NxVec3 groundNormal, velocity, moved; float slopeDeg; } NxCharacterState;

/* ---- Rigidbody ---- */
NX_API int nx_rb_add_force(NxScenePhysics*, NxObjectId, NxVec3 force, int mode);
NX_API int nx_rb_add_torque(NxScenePhysics*, NxObjectId, NxVec3 torque, int mode);
NX_API int nx_rb_add_force_at_point(NxScenePhysics*, NxObjectId, NxVec3 force, NxVec3 worldPoint, int mode);
NX_API int nx_rb_set_velocity(NxScenePhysics*, NxObjectId, NxVec3 v);
NX_API int nx_rb_get_velocity(NxScenePhysics*, NxObjectId, NxVec3* out);
NX_API int nx_rb_set_angular_velocity(NxScenePhysics*, NxObjectId, NxVec3 w);
NX_API int nx_rb_get_angular_velocity(NxScenePhysics*, NxObjectId, NxVec3* out);
NX_API int nx_rb_set_mass(NxScenePhysics*, NxObjectId, float mass);
NX_API int nx_rb_wake_up(NxScenePhysics*, NxObjectId);
NX_API int nx_rb_is_sleeping(NxScenePhysics*, NxObjectId);                                       /* 1 / 0 */
NX_API int nx_rb_teleport(NxScenePhysics*, NxObjectId, NxVec3 position, NxQuat rotation);
NX_API int nx_rb_move_kinematic(NxScenePhysics*, NxObjectId, NxVec3 position, NxQuat rotation);
/* ---- generic component properties (Rigidbody / Collider / any schema component); value is a JSON text, e.g. "true", "2.5", "[0,1,0]", "\"sphere\"" ---- */
NX_API int nx_set_property(NxScenePhysics*, NxObjectId, const char* component, const char* key, const char* jsonValue);
NX_API int nx_get_property(NxScenePhysics*, NxObjectId, const char* component, const char* key, char* buf, int bufSize);   /* writes JSON text; returns its length or -1 */
/* ---- world ---- */
NX_API int nx_physics_set_gravity(NxScenePhysics*, NxVec3 g);
NX_API int nx_physics_get_gravity(NxScenePhysics*, NxVec3* out);
NX_API int nx_physics_raycast(NxScenePhysics*, NxVec3 origin, NxVec3 dir, float maxDistance, uint32_t layerMask, NxRayHit* out);
NX_API int nx_physics_overlap_sphere(NxScenePhysics*, NxVec3 center, float radius, uint32_t layerMask, NxObjectId* out, int capacity);   /* returns the number found (may exceed capacity) */
/* objectId 0 = every object. Passing a null callback removes the handler. Callbacks run on the main thread after each fixed step. */
NX_API int nx_physics_set_event_callback(NxScenePhysics*, NxObjectId objectId, NxEventCallback cb, void* user);
/* ---- character controller (object origin = feet) ---- */
NX_API int nx_character_create(NxScenePhysics*, NxObjectId, const NxCharacterDesc*);
NX_API int nx_character_move(NxScenePhysics*, NxObjectId, NxVec3 wishVelocity, float dt, NxCharacterState* out);   /* call once per fixed step */
NX_API int nx_character_jump(NxScenePhysics*, NxObjectId, float speed);
#ifdef __cplusplus
}
#include "ScenePhysics.h"
inline NxScenePhysics* nx_physics_handle(nx::phys::ScenePhysics* sp){ return reinterpret_cast<NxScenePhysics*>(sp); }
#endif
#endif
