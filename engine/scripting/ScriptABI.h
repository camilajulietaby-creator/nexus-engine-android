#ifndef NEXUS_SCRIPT_ABI_H
#define NEXUS_SCRIPT_ABI_H
/* NEXUS scripting ABI (Stage 8) - the ONLY surface shared between the C++ engine and a managed (C#) runtime.
 *
 * Direction 1, engine -> managed: NxManagedApi, a table of function pointers FILLED BY THE MANAGED SIDE from its entry point
 *   int nx_managed_entry(const NxHostApi* host, NxManagedApi* out);          (C# side: [UnmanagedCallersOnly(EntryPoint="nx_managed_entry")])
 * Direction 2, managed -> engine: NxHostApi, a table of function pointers FILLED BY THE ENGINE and handed to the entry point.
 *
 * Rules (the same for both tables):
 *  - Plain C types only: integers, floats, UTF-8 `const char*`, POD structs, no ownership transfer, no callbacks that outlive the call.
 *  - Objects are identified by their persistent ObjectId (uint64, never reused during the life of a World). A stale / unknown id is NOT an error that
 *    can crash: every host function validates it and returns 0 / -1 / NULL-id. Script instances are identified by an opaque NxScriptHandle.
 *  - Exceptions NEVER cross the boundary. The managed side catches everything, reports it with host->report_exception() and returns a failure status.
 *    The engine side never throws through the table either (every host function is wrapped).
 *  - Strings returned to the caller are copied into a caller buffer: `int f(..., char* buf, int cap)` returns the full length (excluding the NUL), or -1 on
 *    failure; when the length >= cap the output is truncated (always NUL terminated if cap > 0) and the caller may retry with a bigger buffer.
 *  - Every host function must be called on the engine's main thread (the one that attached the runtime); other threads get failure statuses.
 *  - The tables start with `abiVersion` and `structSize` so a mismatching build is rejected instead of crashing. Fields are only ever APPENDED.
 */
#include <stdint.h>
#include "../physics/PhysicsCAPI.h"   /* NxObjectId, NxVec3, NxQuat, NxCollisionEvent, NxRayHit, NxCharacterState, NX_API */

#ifdef __cplusplus
extern "C" {
#endif
#define NX_SCRIPT_ABI_VERSION 1u

typedef uint64_t NxScriptHandle;                 /* 0 = invalid */
enum { NX_LOG_INFO=0, NX_LOG_WARNING=1, NX_LOG_ERROR=2 };
enum { NX_SPACE_LOCAL=0, NX_SPACE_WORLD=1 };
/* lifecycle events passed to NxManagedApi::invoke */
enum { NX_EVT_CREATE=0, NX_EVT_START=1, NX_EVT_UPDATE=2, NX_EVT_FIXED_UPDATE=3, NX_EVT_DESTROY=4, NX_EVT_ENABLE=5, NX_EVT_DISABLE=6 };

typedef struct { float time, deltaTime, fixedDeltaTime, timeScale; uint64_t frame; int32_t playing, paused; } NxTimeInfo;
typedef struct { NxVec3 position; NxQuat rotation; NxVec3 scale; } NxTransform;
typedef struct { int32_t id, phase; float x, y, dx, dy; } NxTouchInfo;      /* phase: 1 began, 2 moved, 3 stationary, 4 ended, 5 cancelled */
typedef struct { float x, y, dx, dy, scroll; } NxPointerInfo;

/* status: 0 idle, 1 moving, 2 arrived, 3 failed, 4 partial */
typedef struct { int status; float remaining; int waypoints; NxVec3 velocity, destination; } NxNavInfo;

typedef struct NxHostApi {
  uint32_t abiVersion, structSize;
  /* ---- diagnostics ---- */
  void (*log)(int level, const char* message);                                     /* -> NEXUS console, category "script" */
  void (*report_exception)(NxScriptHandle h, const char* className, const char* method, const char* message, const char* stackTrace);
  /* ---- game state ---- */
  int (*get_time)(NxTimeInfo* out);
  /* ---- objects ---- */
  NxObjectId (*create_object)(const char* name, NxObjectId parent);                /* 0 on failure */
  NxObjectId (*create_primitive)(const char* kind, const char* name, NxObjectId parent);   /* "cube" | "sphere" | "plane" */
  NxObjectId (*instantiate)(NxObjectId source, NxObjectId parent);                 /* deep copy of the subtree (components + scripts); scripts of the copy get OnCreate now, OnStart next frame */
  int (*destroy_object)(NxObjectId id);                                            /* deferred to the end of the frame; scripts get OnDestroy first */
  int (*object_exists)(NxObjectId id);
  NxObjectId (*find_object)(const char* name);                                     /* first object with that name (hierarchy order), 0 if none */
  NxObjectId (*find_child)(NxObjectId parent, const char* name);
  int (*get_name)(NxObjectId id, char* buf, int cap);
  int (*set_name)(NxObjectId id, const char* name);
  NxObjectId (*get_parent)(NxObjectId id);
  int (*get_child_count)(NxObjectId id);
  NxObjectId (*get_child)(NxObjectId id, int index);
  int (*set_active)(NxObjectId id, int active);
  int (*is_active)(NxObjectId id);
  /* ---- transform ---- */
  int (*get_transform)(NxObjectId id, int space, NxTransform* out);
  int (*set_transform)(NxObjectId id, int space, const NxTransform* t);
  /* ---- components (any schema component: Light, Camera, MeshRenderer, Model, Rigidbody, Collider, Animator ...; values are JSON text) ---- */
  int (*has_component)(NxObjectId id, const char* component);
  int (*add_component)(NxObjectId id, const char* component);
  int (*remove_component)(NxObjectId id, const char* component);
  int (*get_property)(NxObjectId id, const char* component, const char* key, char* buf, int cap);
  int (*set_property)(NxObjectId id, const char* component, const char* key, const char* json);
  int (*set_active_camera)(NxObjectId id);
  NxObjectId (*get_active_camera)(void);
  /* ---- physics (valid while the simulation runs) ---- */
  int (*add_force)(NxObjectId id, NxVec3 force, int forceMode);
  int (*add_torque)(NxObjectId id, NxVec3 torque, int forceMode);
  int (*set_velocity)(NxObjectId id, NxVec3 v);
  int (*get_velocity)(NxObjectId id, NxVec3* out);
  int (*raycast)(NxVec3 origin, NxVec3 dir, float maxDistance, uint32_t layerMask, NxRayHit* out);
  int (*overlap_sphere)(NxVec3 center, float radius, uint32_t layerMask, NxObjectId* out, int capacity);
  int (*character_create)(NxObjectId id, const NxCharacterDesc* desc);
  int (*character_move)(NxObjectId id, NxVec3 wishVelocity, float dt, NxCharacterState* out);
  int (*character_jump)(NxObjectId id, float speed);
  /* ---- animation (valid while an AnimationSystem is bound) ---- */
  int (*anim_play)(NxObjectId id, const char* clip, float fade);
  int (*anim_set_float)(NxObjectId id, const char* param, float v);
  int (*anim_set_bool)(NxObjectId id, const char* param, int v);
  int (*anim_trigger)(NxObjectId id, const char* param);
  int (*anim_set_speed)(NxObjectId id, float speed);
  int (*anim_set_paused)(NxObjectId id, int paused);
  int (*anim_get_state)(NxObjectId id, char* buf, int cap);                       /* current state name (or clip when playing directly) */
  /* ---- input ---- */
  int (*key_down)(int key);  int (*key_pressed)(int key);  int (*key_released)(int key);       /* key = nx::Key value */
  int (*mouse_down)(int button); int (*mouse_pressed)(int button); int (*mouse_released)(int button);
  int (*get_pointer)(NxPointerInfo* out);
  int (*touch_count)(void);
  int (*get_touch)(int slot, NxTouchInfo* out);
  float (*get_axis)(const char* name);
  /* ---- persistent game data (key/value strings stored next to the project, see docs/SCRIPTING.md) ---- */
  int (*save_set)(const char* key, const char* value);
  int (*save_get)(const char* key, char* buf, int cap);
  int (*save_flush)(void);
  /* ---- Stage 9: navigation (NavAgent components) and 3D audio (AudioSource components) ---- */
  int (*nav_set_destination)(NxObjectId agent, NxVec3 dest);
  int (*nav_follow)(NxObjectId agent, NxObjectId target);
  int (*nav_stop)(NxObjectId agent);
  int (*nav_status)(NxObjectId agent, NxNavInfo* out);
  int (*nav_find_path)(NxVec3 from, NxVec3 to, NxVec3* out, int cap);   /* waypoint count, 0: no path, -1: error */
  int (*nav_sample)(NxVec3 p, float maxDist, NxVec3* out);
  int (*audio_play)(NxObjectId source);
  int (*audio_pause)(NxObjectId source);
  int (*audio_resume)(NxObjectId source);
  int (*audio_stop)(NxObjectId source);
  int (*audio_is_playing)(NxObjectId source);
  int (*audio_play_at)(const char* clip, NxVec3 pos, float volume, float pitch);
  int (*audio_set_master)(float volume);
  /* ---- Stage 9.2: particles (ParticleEmitter components) ---- */
  int (*particle_play)(NxObjectId emitter);
  int (*particle_pause)(NxObjectId emitter);
  int (*particle_stop)(NxObjectId emitter, int clear);
  int (*particle_restart)(NxObjectId emitter);
  int (*particle_burst)(NxObjectId emitter, int count);
  int (*particle_is_playing)(NxObjectId emitter);
  int (*particle_alive)(NxObjectId emitter);                      /* live particle count, -1 on error */
  int (*particle_apply_preset)(NxObjectId id, const char* preset); /* fire smoke explosion sparks magic rain dust */
  /* ---- Stage 9.2: terrain (Terrain components; world space; all return 0 when no terrain is loaded) ---- */
  int (*terrain_height)(float x, float z, float* outY);            /* highest terrain surface at (x,z) */
  int (*terrain_normal)(float x, float z, NxVec3* outNormal);
  int (*terrain_raycast)(NxVec3 origin, NxVec3 dir, float maxDist, NxVec3* outHit);
  int (*terrain_modify)(NxVec3 pos, int mode, float radius, float strength);   /* mode: 0 raise 1 lower 2 smooth 3 flatten 4 noise; strength in metres (raise/lower/noise) or 0..1 */
  int (*terrain_paint)(NxVec3 pos, int layer, float radius, float strength);   /* strength 0..1 */
  /* ---- Stage 9.3: vegetation + water ---- */
  int (*wind_set)(float directionDeg, float strength);              /* global wind used by every Vegetation layer; strength 0..4 */
  int (*vegetation_count)(NxObjectId layer);                        /* scattered instances of a Vegetation layer, -1 on error */
  int (*water_height)(float x, float z, float* outY);               /* wave surface height above (x,z); 0 if no water body covers it */
  float (*water_depth)(float x, float y, float z);                  /* metres the point is below the water surface (0 = not under water) */
  /* ---- Stage 9.4: environment (all return 0 / -1 when the scene has no enabled Environment component) ---- */
  int (*env_set_time)(float hours);                                 /* 0..24 (wrapped); moves the clock */
  float (*env_get_time)(void);                                      /* current hour of day, -1 without environment */
  int (*env_set_weather)(const char* name, float transitionSeconds);/* clear cloudy overcast rain storm snow fog; seconds < 0 = component default, 0 = instant */
  int (*env_get_weather)(char* buf, int cap);                       /* current weather name -> buf, returns the full length, -1 without environment */
  int (*env_lightning)(float distanceMeters);                       /* strike now; thunder arrives after distance / 340 s; distance < 0 = random */
  int (*env_set_wind)(float directionDeg, float strength);          /* writes the Environment component (the global wind of vegetation while an Environment is active) */
  float (*env_daylight)(void);                                      /* 0 (night) .. 1 (day), -1 without environment */
} NxHostApi;

typedef struct NxManagedApi {
  uint32_t abiVersion, structSize;
  void (*shutdown)(void);                                                          /* releases every instance; the table is invalid afterwards */
  int (*load_assembly)(const char* path, char* err, int errCap);                   /* loads (or hot-reloads, see unload) the game scripts assembly; 1 ok */
  int (*unload_assembly)(void);                                                    /* hot reload step 1: drop every instance + type; 1 ok, 0 when the runtime cannot unload */
  int (*describe_classes)(char* buf, int cap);                                     /* JSON {"abi":1,"classes":[{"name","fields":[{"name","type","default",...}]}]}; returns length */
  NxScriptHandle (*create_instance)(const char* className, NxObjectId owner, char* err, int errCap);   /* constructs + binds to the object; does NOT call OnCreate */
  void (*destroy_instance)(NxScriptHandle h);                                      /* forgets the instance (OnDestroy is invoked beforehand through invoke) */
  int (*invoke)(NxScriptHandle h, int evt, float arg);                             /* 1 ok, 0 = the script threw (already reported) or handle invalid */
  int (*invoke_batch)(const NxScriptHandle* handles, int count, int evt, float arg);   /* one boundary crossing for many scripts; returns the number of failures */
  int (*collision)(NxScriptHandle h, const NxCollisionEvent* e);                   /* OnCollision* / OnTrigger* by e->type */
  int (*set_fields)(NxScriptHandle h, const char* jsonObject, char* err, int errCap);   /* only the listed public fields change */
  int (*get_fields)(NxScriptHandle h, char* buf, int cap);                         /* JSON object with every public field; returns length or -1 */
  int (*last_error)(char* buf, int cap);                                           /* message of the last failure on this side */
} NxManagedApi;

typedef int (*NxManagedEntry)(const NxHostApi* host, NxManagedApi* out);           /* returns 1 on success */
#define NX_MANAGED_ENTRY_SYMBOL "nx_managed_entry"

#ifdef __cplusplus
}
#endif
#endif
