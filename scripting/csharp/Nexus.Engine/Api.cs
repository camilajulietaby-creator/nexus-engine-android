// Engine-facing static API: Debug, Time, Input, Physics, Character, Animator, Scene, Save. Everything forwards to the NxHostApi table (one cheap native call each).
using System;
using System.Collections.Generic;
using System.Text;
using Nexus.Interop;

namespace Nexus
{
    internal unsafe delegate int ByteReader(byte* buf, int cap);

    internal static unsafe class Native
    {
        internal static NxHostApi* H;            // set once by NativeEntry.Entry; valid until shutdown
        internal static byte[] Z(string s) { s ??= ""; int n = Encoding.UTF8.GetByteCount(s); var b = new byte[n + 1]; Encoding.UTF8.GetBytes(s, 0, s.Length, b, 0); return b; }   // NUL terminated UTF-8
        internal static string Str(byte* p) => p == null ? "" : Marshal_PtrToStringUtf8(p);
        static string Marshal_PtrToStringUtf8(byte* p) { int n = 0; while (p[n] != 0) n++; return Encoding.UTF8.GetString(p, n); }
        /// <summary>Calls a "write into caller buffer, return the full length" host function with a 256 byte stack buffer and one retry with the exact size.</summary>
        internal static string ReadString(ByteReader f)
        {
            byte* stack = stackalloc byte[256]; int n = f(stack, 256);
            if (n < 0) return null;
            if (n < 256) return Encoding.UTF8.GetString(stack, n);
            var big = new byte[n + 1]; fixed (byte* p = big) { n = f(p, n + 1); if (n < 0) return null; return Encoding.UTF8.GetString(p, Math.Min(n, big.Length - 1)); }
        }
        internal static NxVec3 V(Vector3 v) => new NxVec3 { x = v.x, y = v.y, z = v.z };
        internal static Vector3 V(NxVec3 v) => new Vector3(v.x, v.y, v.z);
        internal static NxQuat Q(Quaternion q) => new NxQuat { x = q.x, y = q.y, z = q.z, w = q.w };
        internal static Quaternion Q(NxQuat q) => new Quaternion(q.x, q.y, q.z, q.w);
    }

    /// <summary>Messages go to the NEXUS console (category "script").</summary>
    public static class Debug
    {
        public static unsafe void Log(object message) => Write(0, message);
        public static unsafe void LogWarning(object message) => Write(1, message);
        public static unsafe void LogError(object message) => Write(2, message);
        static unsafe void Write(int level, object m) { if (Native.H == null) return; fixed (byte* p = Native.Z(m?.ToString() ?? "null")) Native.H->log(level, p); }
    }

    public static class Time
    {
        static unsafe NxTimeInfo Info() { NxTimeInfo t = default; if (Native.H != null) Native.H->get_time(&t); return t; }
        /// <summary>Seconds since Play started (scaled).</summary>
        public static float time => Info().time;
        public static float deltaTime => Info().deltaTime;
        public static float fixedDeltaTime => Info().fixedDeltaTime;
        public static float timeScale => Info().timeScale;
        public static ulong frameCount => Info().frame;
        public static bool isPlaying => Info().playing != 0;
        public static bool isPaused => Info().paused != 0;
        // PascalCase aliases used by the samples
        public static float DeltaTime => deltaTime; public static float Now => time;
    }

    public static class Input
    {
        public static unsafe bool GetKey(KeyCode k) => Native.H->key_down((int)k) != 0;
        public static unsafe bool GetKeyDown(KeyCode k) => Native.H->key_pressed((int)k) != 0;
        public static unsafe bool GetKeyUp(KeyCode k) => Native.H->key_released((int)k) != 0;
        public static unsafe bool GetMouseButton(int b) => Native.H->mouse_down(b) != 0;
        public static unsafe bool GetMouseButtonDown(int b) => Native.H->mouse_pressed(b) != 0;
        public static unsafe bool GetMouseButtonUp(int b) => Native.H->mouse_released(b) != 0;
        /// <summary>Axes "Horizontal", "Vertical" (WASD / arrows / virtual joystick), "Jump", "Fire1", or any name the platform layer feeds.</summary>
        public static unsafe float GetAxis(string name) { fixed (byte* p = Native.Z(name)) return Native.H->get_axis(p); }
        public static unsafe Vector3 mousePosition { get { NxPointerInfo i = default; Native.H->get_pointer(&i); return new Vector3(i.x, i.y, 0); } }
        public static unsafe Vector3 mouseDelta { get { NxPointerInfo i = default; Native.H->get_pointer(&i); return new Vector3(i.dx, i.dy, 0); } }
        public static unsafe float mouseScroll { get { NxPointerInfo i = default; Native.H->get_pointer(&i); return i.scroll; } }
        public static unsafe int touchCount => Native.H->touch_count();
        public static unsafe Touch GetTouch(int index)
        {
            NxTouchInfo t = default;
            if (Native.H->get_touch(index, &t) == 0) throw new ArgumentOutOfRangeException(nameof(index));
            return new Touch { fingerId = t.id, phase = (TouchPhase)t.phase, x = t.x, y = t.y, deltaX = t.dx, deltaY = t.dy };
        }
    }

    public static class Physics
    {
        public static unsafe bool AddForce(GameObject go, Vector3 force, ForceMode mode = ForceMode.Force) => go != null && Native.H->add_force(go.id, Native.V(force), (int)mode) != 0;
        public static unsafe bool AddTorque(GameObject go, Vector3 torque, ForceMode mode = ForceMode.Force) => go != null && Native.H->add_torque(go.id, Native.V(torque), (int)mode) != 0;
        public static unsafe bool SetVelocity(GameObject go, Vector3 v) => go != null && Native.H->set_velocity(go.id, Native.V(v)) != 0;
        public static unsafe Vector3 GetVelocity(GameObject go) { NxVec3 v = default; if (go != null) Native.H->get_velocity(go.id, &v); return Native.V(v); }
        public static unsafe bool Raycast(Vector3 origin, Vector3 direction, out RaycastHit hit, float maxDistance = 1000f, uint layerMask = 0xFFFFFFFFu)
        {
            NxRayHit h = default; bool ok = Native.H->raycast(Native.V(origin), Native.V(direction), maxDistance, layerMask, &h) != 0;
            hit = ok ? new RaycastHit { gameObject = GameObject.FromId(h.obj), point = Native.V(h.point), normal = Native.V(h.normal), distance = h.distance } : default; return ok;
        }
        public static unsafe GameObject[] OverlapSphere(Vector3 center, float radius, uint layerMask = 0xFFFFFFFFu, int max = 64)
        {
            var ids = new ulong[Math.Max(1, max)]; int n;
            fixed (ulong* p = ids) n = Native.H->overlap_sphere(Native.V(center), radius, layerMask, p, ids.Length);
            var list = new List<GameObject>(); for (int i = 0; i < Math.Min(n, ids.Length); i++) list.Add(GameObject.FromId(ids[i])); return list.ToArray();
        }
    }

    public struct CharacterState { public bool grounded, hitWall, hitCeiling, onSteepSlope; public Vector3 velocity, moved, groundNormal; public float slopeDegrees; }
    /// <summary>Kinematic character controller (engine/physics CharacterController).</summary>
    public static class Character
    {
        public static unsafe bool Create(GameObject go, float radius = .3f, float height = 1.8f, float stepOffset = .35f, float slopeLimit = 45f)
        {
            var d = new NxCharacterDesc { radius = radius, height = height, stepOffset = stepOffset, slopeLimitDeg = slopeLimit, skinWidth = .02f, groundSnapDistance = .3f, pushPower = 1f, layer = 0 };
            return go != null && Native.H->character_create(go.id, &d) != 0;
        }
        public static unsafe bool Move(GameObject go, Vector3 wishVelocity, float dt, out CharacterState state)
        {
            NxCharacterState s = default; bool ok = go != null && Native.H->character_move(go.id, Native.V(wishVelocity), dt, &s) != 0;
            state = new CharacterState { grounded = s.grounded != 0, hitWall = s.hitWall != 0, hitCeiling = s.hitCeiling != 0, onSteepSlope = s.onSteepSlope != 0, velocity = Native.V(s.velocity), moved = Native.V(s.moved), groundNormal = Native.V(s.groundNormal), slopeDegrees = s.slopeDeg };
            return ok;
        }
        public static unsafe bool Jump(GameObject go, float speed) => go != null && Native.H->character_jump(go.id, speed) != 0;
    }

    public static class Animator
    {
        public static unsafe bool Play(GameObject go, string clip, float fade = .2f) { fixed (byte* p = Native.Z(clip)) return go != null && Native.H->anim_play(go.id, p, fade) != 0; }
        public static unsafe bool SetFloat(GameObject go, string param, float v) { fixed (byte* p = Native.Z(param)) return go != null && Native.H->anim_set_float(go.id, p, v) != 0; }
        public static unsafe bool SetBool(GameObject go, string param, bool v) { fixed (byte* p = Native.Z(param)) return go != null && Native.H->anim_set_bool(go.id, p, v ? 1 : 0) != 0; }
        public static unsafe bool SetTrigger(GameObject go, string param) { fixed (byte* p = Native.Z(param)) return go != null && Native.H->anim_trigger(go.id, p) != 0; }
        public static unsafe bool SetSpeed(GameObject go, float speed) => go != null && Native.H->anim_set_speed(go.id, speed) != 0;
        public static unsafe bool SetPaused(GameObject go, bool paused) => go != null && Native.H->anim_set_paused(go.id, paused ? 1 : 0) != 0;
        public static unsafe string GetState(GameObject go) { if (go == null) return null; ulong id = go.id; return Native.ReadString((b, c) => Native.H->anim_get_state(id, b, c)); }
    }

    public static class Scene
    {
        public static unsafe GameObject activeCamera
        {
            get => GameObject.FromId(Native.H->get_active_camera());
            set => Native.H->set_active_camera(value == null ? 0 : value.id);
        }
    }

    /// <summary>Small persistent key/value store (Saves/save.json next to the project). Call Flush() to write it to disk.</summary>
    public static class Save
    {
        public static unsafe bool SetString(string key, string value) { fixed (byte* k = Native.Z(key)) fixed (byte* v = Native.Z(value)) return Native.H->save_set(k, v) != 0; }
        public static unsafe string GetString(string key, string fallback = "") { fixed (byte* k = Native.Z(key)) { byte* kk = k; var s = Native.ReadString((b, c) => Native.H->save_get(kk, b, c)); return s ?? fallback; } }
        public static bool SetInt(string key, int v) => SetString(key, v.ToString(System.Globalization.CultureInfo.InvariantCulture));
        public static int GetInt(string key, int fallback = 0) => int.TryParse(GetString(key, null), System.Globalization.NumberStyles.Integer, System.Globalization.CultureInfo.InvariantCulture, out int r) ? r : fallback;
        public static bool SetFloat(string key, float v) => SetString(key, v.ToString("R", System.Globalization.CultureInfo.InvariantCulture));
        public static float GetFloat(string key, float fallback = 0f) => float.TryParse(GetString(key, null), System.Globalization.NumberStyles.Float, System.Globalization.CultureInfo.InvariantCulture, out float r) ? r : fallback;
        public static unsafe bool Flush() => Native.H->save_flush() != 0;
    }

    public enum NavStatus { Idle = 0, Moving = 1, Arrived = 2, Failed = 3, Partial = 4 }

    /// <summary>NavMesh pathfinding. Agents are objects with a NavAgent component (speed, acceleration, stopping distance... in the Inspector).</summary>
    public static class Navigation
    {
        public static unsafe bool SetDestination(GameObject agent, Vector3 target) => agent != null && Native.H->nav_set_destination(agent.id, Native.V(target)) != 0;
        public static unsafe bool Follow(GameObject agent, GameObject target) => agent != null && Native.H->nav_follow(agent.id, target == null ? 0 : target.id) != 0;
        public static unsafe bool Stop(GameObject agent) => agent != null && Native.H->nav_stop(agent.id) != 0;
        public static unsafe NavStatus GetStatus(GameObject agent) { NxNavInfo i = default; if (agent == null || Native.H->nav_status(agent.id, &i) == 0) return NavStatus.Idle; return (NavStatus)i.status; }
        public static unsafe float RemainingDistance(GameObject agent) { NxNavInfo i = default; return agent != null && Native.H->nav_status(agent.id, &i) != 0 ? i.remaining : 0f; }
        public static unsafe Vector3 Velocity(GameObject agent) { NxNavInfo i = default; return agent != null && Native.H->nav_status(agent.id, &i) != 0 ? Native.V(i.velocity) : new Vector3(0, 0, 0); }
        /// <summary>Path between two points, or null when there is none.</summary>
        public static unsafe Vector3[] FindPath(Vector3 from, Vector3 to)
        {
            foreach (int cap in new[] { 64, 1024, 16384 })
            {
                var buf = new NxVec3[cap];
                fixed (NxVec3* p = buf)
                {
                    int n = Native.H->nav_find_path(Native.V(from), Native.V(to), p, cap);
                    if (n == 0) return null;
                    if (n < 0) continue;                          // error or capacity too small: retry bigger
                    var r = new Vector3[n]; for (int i = 0; i < n; i++) r[i] = Native.V(buf[i]); return r;
                }
            }
            return null;
        }
        /// <summary>Closest walkable point within maxDistance.</summary>
        public static unsafe bool SamplePosition(Vector3 p, float maxDistance, out Vector3 result) { NxVec3 o = default; bool ok = Native.H->nav_sample(Native.V(p), maxDistance, &o) != 0; result = ok ? Native.V(o) : p; return ok; }
    }

    /// <summary>3D audio. Sources are objects with an AudioSource component (clip, volume, distances... in the Inspector).</summary>
    public static class Audio
    {
        public static unsafe bool Play(GameObject source) => source != null && Native.H->audio_play(source.id) != 0;
        public static unsafe bool Pause(GameObject source) => source != null && Native.H->audio_pause(source.id) != 0;
        public static unsafe bool Resume(GameObject source) => source != null && Native.H->audio_resume(source.id) != 0;
        public static unsafe bool Stop(GameObject source) => source != null && Native.H->audio_stop(source.id) != 0;
        public static unsafe bool IsPlaying(GameObject source) => source != null && Native.H->audio_is_playing(source.id) != 0;
        /// <summary>Fire-and-forget 3D sound at a position (explosions, impacts).</summary>
        public static unsafe bool PlayAt(string clip, Vector3 position, float volume = 1f, float pitch = 1f) { fixed (byte* c = Native.Z(clip)) return Native.H->audio_play_at(c, Native.V(position), volume, pitch) != 0; }
        public static unsafe bool SetMasterVolume(float volume) => Native.H->audio_set_master(volume) != 0;
    }

    /// <summary>Terrain (Terrain components). World-space queries and runtime deformation / painting; edits made while playing are not saved with the scene.</summary>
    public static class Terrain
    {
        public static unsafe bool Height(float x, float z, out float y) { float v; int ok = Native.H->terrain_height(x, z, &v); y = ok != 0 ? v : 0f; return ok != 0; }
        public static unsafe bool Normal(float x, float z, out Vec3 normal) { Vec3 v; int ok = Native.H->terrain_normal(x, z, &v); normal = ok != 0 ? v : new Vec3(0, 1, 0); return ok != 0; }
        public static unsafe bool Raycast(Vec3 origin, Vec3 dir, float maxDist, out Vec3 hit) { Vec3 v; int ok = Native.H->terrain_raycast(origin, dir, maxDist, &v); hit = ok != 0 ? v : default; return ok != 0; }
        public enum Brush { Raise = 0, Lower = 1, Smooth = 2, Flatten = 3, Noise = 4 }
        public static unsafe bool Modify(Vec3 pos, Brush mode, float radius, float strength) => Native.H->terrain_modify(pos, (int)mode, radius, strength) != 0;
        public static unsafe bool Paint(Vec3 pos, int layer, float radius, float strength = 1f) => Native.H->terrain_paint(pos, layer, radius, strength) != 0;
    }

    /// <summary>Vegetation layers (objects with a Vegetation component) and the global wind that drives them.</summary>
    public static class Vegetation
    {
        public static unsafe bool SetWind(float directionDegrees, float strength) => Native.H->wind_set(directionDegrees, strength) != 0;
        public static unsafe int InstanceCount(GameObject layer) => layer == null ? -1 : Native.H->vegetation_count(layer.id);
    }

    /// <summary>Water bodies (objects with a Water component): wave surface queries for floating objects, swimming, underwater effects.</summary>
    public static class Water
    {
        public static unsafe bool Height(float x, float z, out float y) { float v; int ok = Native.H->water_height(x, z, &v); y = ok != 0 ? v : 0f; return ok != 0; }
        public static unsafe float Depth(Vec3 p) => Native.H->water_depth(p.x, p.y, p.z);
        public static bool IsUnderwater(Vec3 p) => Depth(p) > 0f;
    }

    /// <summary>Time of day and weather (the scene needs an enabled Environment component; every call fails / returns -1 without one).</summary>
    public static class Environment
    {
        public static unsafe bool SetTimeOfDay(float hours) => Native.H->env_set_time(hours) != 0;
        public static unsafe float TimeOfDay => Native.H->env_get_time();
        /// <summary>clear, cloudy, overcast, rain, storm, snow, fog. transitionSeconds &lt; 0 uses the component's value, 0 switches instantly.</summary>
        public static unsafe bool SetWeather(string name, float transitionSeconds = -1f) { fixed (byte* p = Native.Z(name)) return Native.H->env_set_weather(p, transitionSeconds) != 0; }
        public static unsafe string Weather => Native.ReadString((b, c) => Native.H->env_get_weather(b, c));
        public static unsafe bool Lightning(float distanceMeters = -1f) => Native.H->env_lightning(distanceMeters) != 0;
        public static unsafe bool SetWind(float directionDegrees, float strength) => Native.H->env_set_wind(directionDegrees, strength) != 0;
        /// <summary>0 = night, 1 = day, -1 without environment.</summary>
        public static unsafe float Daylight => Native.H->env_daylight();
    }

    /// <summary>Particles. Emitters are objects with a ParticleEmitter component (set up in the Inspector or with ApplyPreset).</summary>
    public static class Particles
    {
        public static unsafe bool Play(GameObject emitter) => emitter != null && Native.H->particle_play(emitter.id) != 0;
        public static unsafe bool Pause(GameObject emitter) => emitter != null && Native.H->particle_pause(emitter.id) != 0;
        /// <summary>Stops emitting; live particles fade out unless clear is true.</summary>
        public static unsafe bool Stop(GameObject emitter, bool clear = false) => emitter != null && Native.H->particle_stop(emitter.id, clear ? 1 : 0) != 0;
        public static unsafe bool Restart(GameObject emitter) => emitter != null && Native.H->particle_restart(emitter.id) != 0;
        public static unsafe bool Burst(GameObject emitter, int count) => emitter != null && Native.H->particle_burst(emitter.id, count) != 0;
        public static unsafe bool IsPlaying(GameObject emitter) => emitter != null && Native.H->particle_is_playing(emitter.id) != 0;
        public static unsafe int AliveCount(GameObject emitter) => emitter == null ? 0 : Math.Max(0, Native.H->particle_alive(emitter.id));
        /// <summary>"fire", "smoke", "explosion", "sparks", "magic", "rain" or "dust".</summary>
        public static unsafe bool ApplyPreset(GameObject emitter, string preset) { if (emitter == null) return false; fixed (byte* p = Native.Z(preset)) return Native.H->particle_apply_preset(emitter.id, p) != 0; }
    }
}
