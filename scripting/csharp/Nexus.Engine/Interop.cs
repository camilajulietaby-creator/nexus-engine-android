// NEXUS Scripting (Stage 8) - C# side of engine/scripting/ScriptABI.h.
// STATUS: WRITTEN AGAINST THE C HEADER, NEVER COMPILED OR RUN (the development sandbox has no .NET SDK / Mono). Expect small compile fixes on the first build.
// The layouts below must stay identical to ScriptABI.h / PhysicsCAPI.h (the C++ test suite verifies the engine side against a native double, not this file).
using System;
using System.Runtime.InteropServices;

namespace Nexus.Interop
{
    [StructLayout(LayoutKind.Sequential)] internal struct NxVec3 { public float x, y, z; }
    [StructLayout(LayoutKind.Sequential)] internal struct NxQuat { public float x, y, z, w; }
    [StructLayout(LayoutKind.Sequential)] internal struct NxTimeInfo { public float time, deltaTime, fixedDeltaTime, timeScale; public ulong frame; public int playing, paused; }
    [StructLayout(LayoutKind.Sequential)] internal struct NxTransform { public NxVec3 position; public NxQuat rotation; public NxVec3 scale; }
    [StructLayout(LayoutKind.Sequential)] internal struct NxTouchInfo { public int id, phase; public float x, y, dx, dy; }
    [StructLayout(LayoutKind.Sequential)] internal struct NxPointerInfo { public float x, y, dx, dy, scroll; }
    [StructLayout(LayoutKind.Sequential)] internal struct NxCollisionEvent { public int type; public ulong self, other; public NxVec3 point, normal; public float impulse; }
    [StructLayout(LayoutKind.Sequential)] internal struct NxNavInfo { public int status; public float remaining; public int waypoints; public NxVec3 velocity, destination; }
    [StructLayout(LayoutKind.Sequential)] internal struct NxRayHit { public ulong obj; public NxVec3 point, normal; public float distance; }
    [StructLayout(LayoutKind.Sequential)] internal struct NxCharacterDesc { public float radius, height, stepOffset, slopeLimitDeg, skinWidth, groundSnapDistance, pushPower; public int layer; }
    [StructLayout(LayoutKind.Sequential)] internal struct NxCharacterState { public int grounded, hitWall, hitCeiling, onSteepSlope; public NxVec3 groundNormal, velocity, moved; public float slopeDeg; }

    // Function pointer tables. Field ORDER is the ABI: append only.
    [StructLayout(LayoutKind.Sequential)]
    internal unsafe struct NxHostApi
    {
        public uint abiVersion, structSize;
        public delegate* unmanaged<int, byte*, void> log;
        public delegate* unmanaged<ulong, byte*, byte*, byte*, byte*, void> report_exception;
        public delegate* unmanaged<NxTimeInfo*, int> get_time;
        public delegate* unmanaged<byte*, ulong, ulong> create_object;
        public delegate* unmanaged<byte*, byte*, ulong, ulong> create_primitive;
        public delegate* unmanaged<ulong, ulong, ulong> instantiate;
        public delegate* unmanaged<ulong, int> destroy_object;
        public delegate* unmanaged<ulong, int> object_exists;
        public delegate* unmanaged<byte*, ulong> find_object;
        public delegate* unmanaged<ulong, byte*, ulong> find_child;
        public delegate* unmanaged<ulong, byte*, int, int> get_name;
        public delegate* unmanaged<ulong, byte*, int> set_name;
        public delegate* unmanaged<ulong, ulong> get_parent;
        public delegate* unmanaged<ulong, int> get_child_count;
        public delegate* unmanaged<ulong, int, ulong> get_child;
        public delegate* unmanaged<ulong, int, int> set_active;
        public delegate* unmanaged<ulong, int> is_active;
        public delegate* unmanaged<ulong, int, NxTransform*, int> get_transform;
        public delegate* unmanaged<ulong, int, NxTransform*, int> set_transform;
        public delegate* unmanaged<ulong, byte*, int> has_component;
        public delegate* unmanaged<ulong, byte*, int> add_component;
        public delegate* unmanaged<ulong, byte*, int> remove_component;
        public delegate* unmanaged<ulong, byte*, byte*, byte*, int, int> get_property;
        public delegate* unmanaged<ulong, byte*, byte*, byte*, int> set_property;
        public delegate* unmanaged<ulong, int> set_active_camera;
        public delegate* unmanaged<ulong> get_active_camera;
        public delegate* unmanaged<ulong, NxVec3, int, int> add_force;
        public delegate* unmanaged<ulong, NxVec3, int, int> add_torque;
        public delegate* unmanaged<ulong, NxVec3, int> set_velocity;
        public delegate* unmanaged<ulong, NxVec3*, int> get_velocity;
        public delegate* unmanaged<NxVec3, NxVec3, float, uint, NxRayHit*, int> raycast;
        public delegate* unmanaged<NxVec3, float, uint, ulong*, int, int> overlap_sphere;
        public delegate* unmanaged<ulong, NxCharacterDesc*, int> character_create;
        public delegate* unmanaged<ulong, NxVec3, float, NxCharacterState*, int> character_move;
        public delegate* unmanaged<ulong, float, int> character_jump;
        public delegate* unmanaged<ulong, byte*, float, int> anim_play;
        public delegate* unmanaged<ulong, byte*, float, int> anim_set_float;
        public delegate* unmanaged<ulong, byte*, int, int> anim_set_bool;
        public delegate* unmanaged<ulong, byte*, int> anim_trigger;
        public delegate* unmanaged<ulong, float, int> anim_set_speed;
        public delegate* unmanaged<ulong, int, int> anim_set_paused;
        public delegate* unmanaged<ulong, byte*, int, int> anim_get_state;
        public delegate* unmanaged<int, int> key_down;
        public delegate* unmanaged<int, int> key_pressed;
        public delegate* unmanaged<int, int> key_released;
        public delegate* unmanaged<int, int> mouse_down;
        public delegate* unmanaged<int, int> mouse_pressed;
        public delegate* unmanaged<int, int> mouse_released;
        public delegate* unmanaged<NxPointerInfo*, int> get_pointer;
        public delegate* unmanaged<int> touch_count;
        public delegate* unmanaged<int, NxTouchInfo*, int> get_touch;
        public delegate* unmanaged<byte*, float> get_axis;
        public delegate* unmanaged<byte*, byte*, int> save_set;
        public delegate* unmanaged<byte*, byte*, int, int> save_get;
        public delegate* unmanaged<int> save_flush;
        public delegate* unmanaged<ulong, NxVec3, int> nav_set_destination;
        public delegate* unmanaged<ulong, ulong, int> nav_follow;
        public delegate* unmanaged<ulong, int> nav_stop;
        public delegate* unmanaged<ulong, NxNavInfo*, int> nav_status;
        public delegate* unmanaged<NxVec3, NxVec3, NxVec3*, int, int> nav_find_path;
        public delegate* unmanaged<NxVec3, float, NxVec3*, int> nav_sample;
        public delegate* unmanaged<ulong, int> audio_play;
        public delegate* unmanaged<ulong, int> audio_pause;
        public delegate* unmanaged<ulong, int> audio_resume;
        public delegate* unmanaged<ulong, int> audio_stop;
        public delegate* unmanaged<ulong, int> audio_is_playing;
        public delegate* unmanaged<byte*, NxVec3, float, float, int> audio_play_at;
        public delegate* unmanaged<float, int> audio_set_master;
        public delegate* unmanaged<ulong, int> particle_play;
        public delegate* unmanaged<ulong, int> particle_pause;
        public delegate* unmanaged<ulong, int, int> particle_stop;
        public delegate* unmanaged<ulong, int> particle_restart;
        public delegate* unmanaged<ulong, int, int> particle_burst;
        public delegate* unmanaged<ulong, int> particle_is_playing;
        public delegate* unmanaged<ulong, int> particle_alive;
        public delegate* unmanaged<ulong, byte*, int> particle_apply_preset;
        public delegate* unmanaged<float, float, float*, int> terrain_height;
        public delegate* unmanaged<float, float, Vec3*, int> terrain_normal;
        public delegate* unmanaged<Vec3, Vec3, float, Vec3*, int> terrain_raycast;
        public delegate* unmanaged<Vec3, int, float, float, int> terrain_modify;
        public delegate* unmanaged<Vec3, int, float, float, int> terrain_paint;
        public delegate* unmanaged<float, float, int> wind_set;
        public delegate* unmanaged<ulong, int> vegetation_count;
        public delegate* unmanaged<float, float, float*, int> water_height;
        public delegate* unmanaged<float, float, float, float> water_depth;
        public delegate* unmanaged<float, int> env_set_time;
        public delegate* unmanaged<float> env_get_time;
        public delegate* unmanaged<byte*, float, int> env_set_weather;
        public delegate* unmanaged<byte*, int, int> env_get_weather;
        public delegate* unmanaged<float, int> env_lightning;
        public delegate* unmanaged<float, float, int> env_set_wind;
        public delegate* unmanaged<float> env_daylight;
    }

    [StructLayout(LayoutKind.Sequential)]
    internal unsafe struct NxManagedApi
    {
        public uint abiVersion, structSize;
        public delegate* unmanaged<void> shutdown;
        public delegate* unmanaged<byte*, byte*, int, int> load_assembly;
        public delegate* unmanaged<int> unload_assembly;
        public delegate* unmanaged<byte*, int, int> describe_classes;
        public delegate* unmanaged<byte*, ulong, byte*, int, ulong> create_instance;
        public delegate* unmanaged<ulong, void> destroy_instance;
        public delegate* unmanaged<ulong, int, float, int> invoke;
        public delegate* unmanaged<ulong*, int, int, float, int> invoke_batch;
        public delegate* unmanaged<ulong, NxCollisionEvent*, int> collision;
        public delegate* unmanaged<ulong, byte*, byte*, int, int> set_fields;
        public delegate* unmanaged<ulong, byte*, int, int> get_fields;
        public delegate* unmanaged<byte*, int, int> last_error;
    }
}
