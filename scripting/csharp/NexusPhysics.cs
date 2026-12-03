// NEXUS ENGINE - C# physics API (Stage 6): PREPARED, NOT COMPILED, NOT RUN.
// There is no C# runtime / scripting host in the engine yet (see docs/ROADMAP.md, "C# scripting": NOT STARTED) and the development sandbox has no .NET SDK.
// This file is the managed face of engine/physics/PhysicsCAPI.h: plain P/Invoke declarations plus thin Rigidbody / Collider / Physics wrappers whose
// members map 1:1 onto the C++ API (ScenePhysics). It is meant to be dropped into the future scripting layer once a runtime exists; names and
// signatures were written against the C header, but a compile has never been attempted - expect small fixes.
using System;
using System.Runtime.InteropServices;
using System.Text;

namespace Nexus.Physics
{
    [StructLayout(LayoutKind.Sequential)] public struct Vec3 { public float X, Y, Z; public Vec3(float x, float y, float z) { X = x; Y = y; Z = z; } }
    [StructLayout(LayoutKind.Sequential)] public struct Quat { public float X, Y, Z, W; public static Quat Identity => new Quat { W = 1 }; }
    public enum ForceMode { Force = 0, Acceleration = 1, Impulse = 2, VelocityChange = 3 }
    public enum EventType { CollisionEnter = 0, CollisionStay = 1, CollisionExit = 2, TriggerEnter = 3, TriggerStay = 4, TriggerExit = 5 }

    [StructLayout(LayoutKind.Sequential)]
    public struct CollisionEvent { public int Type; public ulong Self, Other; public Vec3 Point, Normal; public float Impulse; }
    [StructLayout(LayoutKind.Sequential)]
    public struct RayHit { public ulong Object; public Vec3 Point, Normal; public float Distance; }
    [StructLayout(LayoutKind.Sequential)]
    public struct CharacterDesc { public float Radius, Height, StepOffset, SlopeLimitDeg, SkinWidth, GroundSnapDistance, PushPower; public int Layer;
        public static CharacterDesc Default => new CharacterDesc { Radius = .3f, Height = 1.8f, StepOffset = .35f, SlopeLimitDeg = 45f, SkinWidth = .02f, GroundSnapDistance = .3f, PushPower = 1f, Layer = 0 }; }
    [StructLayout(LayoutKind.Sequential)]
    public struct CharacterState { public int Grounded, HitWall, HitCeiling, OnSteepSlope; public Vec3 GroundNormal, Velocity, Moved; public float SlopeDeg; }

    internal static class Native
    {
        const string Lib = "nexus";                                   // the engine library that exports PhysicsCAPI.h
        [UnmanagedFunctionPointer(CallingConvention.Cdecl)] public delegate void EventCallback(ref CollisionEvent e, IntPtr user);
        [DllImport(Lib)] public static extern int nx_rb_add_force(IntPtr w, ulong id, Vec3 f, int mode);
        [DllImport(Lib)] public static extern int nx_rb_add_torque(IntPtr w, ulong id, Vec3 t, int mode);
        [DllImport(Lib)] public static extern int nx_rb_add_force_at_point(IntPtr w, ulong id, Vec3 f, Vec3 p, int mode);
        [DllImport(Lib)] public static extern int nx_rb_set_velocity(IntPtr w, ulong id, Vec3 v);
        [DllImport(Lib)] public static extern int nx_rb_get_velocity(IntPtr w, ulong id, out Vec3 v);
        [DllImport(Lib)] public static extern int nx_rb_set_angular_velocity(IntPtr w, ulong id, Vec3 v);
        [DllImport(Lib)] public static extern int nx_rb_get_angular_velocity(IntPtr w, ulong id, out Vec3 v);
        [DllImport(Lib)] public static extern int nx_rb_set_mass(IntPtr w, ulong id, float m);
        [DllImport(Lib)] public static extern int nx_rb_wake_up(IntPtr w, ulong id);
        [DllImport(Lib)] public static extern int nx_rb_is_sleeping(IntPtr w, ulong id);
        [DllImport(Lib)] public static extern int nx_rb_teleport(IntPtr w, ulong id, Vec3 p, Quat q);
        [DllImport(Lib)] public static extern int nx_rb_move_kinematic(IntPtr w, ulong id, Vec3 p, Quat q);
        [DllImport(Lib, CharSet = CharSet.Ansi)] public static extern int nx_set_property(IntPtr w, ulong id, string component, string key, string json);
        [DllImport(Lib, CharSet = CharSet.Ansi)] public static extern int nx_get_property(IntPtr w, ulong id, string component, string key, StringBuilder buf, int size);
        [DllImport(Lib)] public static extern int nx_physics_set_gravity(IntPtr w, Vec3 g);
        [DllImport(Lib)] public static extern int nx_physics_get_gravity(IntPtr w, out Vec3 g);
        [DllImport(Lib)] public static extern int nx_physics_raycast(IntPtr w, Vec3 o, Vec3 d, float maxDist, uint mask, out RayHit hit);
        [DllImport(Lib)] public static extern int nx_physics_overlap_sphere(IntPtr w, Vec3 c, float r, uint mask, [Out] ulong[] ids, int capacity);
        [DllImport(Lib)] public static extern int nx_physics_set_event_callback(IntPtr w, ulong id, EventCallback cb, IntPtr user);
        [DllImport(Lib)] public static extern int nx_character_create(IntPtr w, ulong id, ref CharacterDesc d);
        [DllImport(Lib)] public static extern int nx_character_move(IntPtr w, ulong id, Vec3 wish, float dt, out CharacterState s);
        [DllImport(Lib)] public static extern int nx_character_jump(IntPtr w, ulong id, float speed);
    }

    /// <summary>The simulation a script talks to (the host passes the native NxScenePhysics* handle when it creates the scripting context).</summary>
    public sealed class PhysicsWorld
    {
        internal readonly IntPtr Handle;
        public PhysicsWorld(IntPtr nativeHandle) { Handle = nativeHandle; }
        public Vec3 Gravity { get { Native.nx_physics_get_gravity(Handle, out var g); return g; } set { Native.nx_physics_set_gravity(Handle, value); } }
        public bool Raycast(Vec3 origin, Vec3 direction, float maxDistance, out RayHit hit, uint layerMask = 0xFFFFFFFFu) => Native.nx_physics_raycast(Handle, origin, direction, maxDistance, layerMask, out hit) != 0;
        public ulong[] OverlapSphere(Vec3 center, float radius, uint layerMask = 0xFFFFFFFFu)
        {
            var buf = new ulong[64]; int n = Native.nx_physics_overlap_sphere(Handle, center, radius, layerMask, buf, buf.Length);
            if (n > buf.Length) { buf = new ulong[n]; n = Native.nx_physics_overlap_sphere(Handle, center, radius, layerMask, buf, buf.Length); }
            Array.Resize(ref buf, Math.Min(n, buf.Length)); return buf;
        }
        /// <summary>Global listener for every collision / trigger event (objectId 0). Keep the returned object alive: it pins the delegate.</summary>
        public EventSubscription OnEvent(Action<CollisionEvent> handler, ulong objectId = 0) => new EventSubscription(this, objectId, handler);
    }

    public sealed class EventSubscription : IDisposable
    {
        readonly PhysicsWorld _w; readonly ulong _id; readonly Native.EventCallback _cb;     // the delegate must outlive the native registration
        internal EventSubscription(PhysicsWorld w, ulong id, Action<CollisionEvent> h)
        { _w = w; _id = id; _cb = (ref CollisionEvent e, IntPtr u) => h(e); Native.nx_physics_set_event_callback(w.Handle, id, _cb, IntPtr.Zero); }
        public void Dispose() { Native.nx_physics_set_event_callback(_w.Handle, _id, null, IntPtr.Zero); GC.SuppressFinalize(this); }
    }

    /// <summary>Component API: mirrors the Rigidbody properties of the scene schema (docs/PHYSICS.md).</summary>
    public readonly struct Rigidbody
    {
        readonly PhysicsWorld _w; public readonly ulong Id;
        public Rigidbody(PhysicsWorld w, ulong objectId) { _w = w; Id = objectId; }
        public bool AddForce(Vec3 f, ForceMode m = ForceMode.Force) => Native.nx_rb_add_force(_w.Handle, Id, f, (int)m) != 0;
        public bool AddTorque(Vec3 t, ForceMode m = ForceMode.Force) => Native.nx_rb_add_torque(_w.Handle, Id, t, (int)m) != 0;
        public bool AddForceAtPoint(Vec3 f, Vec3 worldPoint, ForceMode m = ForceMode.Force) => Native.nx_rb_add_force_at_point(_w.Handle, Id, f, worldPoint, (int)m) != 0;
        public Vec3 Velocity { get { Native.nx_rb_get_velocity(_w.Handle, Id, out var v); return v; } set { Native.nx_rb_set_velocity(_w.Handle, Id, value); } }
        public Vec3 AngularVelocity { get { Native.nx_rb_get_angular_velocity(_w.Handle, Id, out var v); return v; } set { Native.nx_rb_set_angular_velocity(_w.Handle, Id, value); } }
        public float Mass { set { Native.nx_rb_set_mass(_w.Handle, Id, value); } }
        public bool IsSleeping => Native.nx_rb_is_sleeping(_w.Handle, Id) != 0;
        public void WakeUp() => Native.nx_rb_wake_up(_w.Handle, Id);
        public bool Teleport(Vec3 position, Quat rotation) => Native.nx_rb_teleport(_w.Handle, Id, position, rotation) != 0;
        public bool MoveKinematic(Vec3 position, Quat rotation) => Native.nx_rb_move_kinematic(_w.Handle, Id, position, rotation) != 0;
        public bool UseGravity { set { SetProperty("Rigidbody", "useGravity", value ? "true" : "false"); } }
        public bool IsKinematic { set { SetProperty("Rigidbody", "kinematic", value ? "true" : "false"); } }
        public bool Continuous { set { SetProperty("Rigidbody", "continuous", value ? "true" : "false"); } }
        bool SetProperty(string c, string k, string json) => Native.nx_set_property(_w.Handle, Id, c, k, json) != 0;
    }

    public readonly struct Collider
    {
        readonly PhysicsWorld _w; public readonly ulong Id;
        public Collider(PhysicsWorld w, ulong objectId) { _w = w; Id = objectId; }
        public bool IsTrigger { set { Native.nx_set_property(_w.Handle, Id, "Collider", "isTrigger", value ? "true" : "false"); } }
        public int Layer { set { Native.nx_set_property(_w.Handle, Id, "Collider", "layer", value.ToString()); } }
        public float Friction { set { Native.nx_set_property(_w.Handle, Id, "Collider", "friction", value.ToString(System.Globalization.CultureInfo.InvariantCulture)); } }
        public float Bounce { set { Native.nx_set_property(_w.Handle, Id, "Collider", "bounce", value.ToString(System.Globalization.CultureInfo.InvariantCulture)); } }
    }

    public sealed class CharacterController
    {
        readonly PhysicsWorld _w; public readonly ulong Id;
        public CharacterController(PhysicsWorld w, ulong objectId, CharacterDesc desc) { _w = w; Id = objectId; if (Native.nx_character_create(w.Handle, objectId, ref desc) == 0) throw new InvalidOperationException("character could not be created"); }
        /// <summary>Call once per fixed step (from the engine's fixed-update callback).</summary>
        public CharacterState Move(Vec3 wishVelocity, float dt) { Native.nx_character_move(_w.Handle, Id, wishVelocity, dt, out var s); return s; }
        public bool Jump(float speed) => Native.nx_character_jump(_w.Handle, Id, speed) != 0;
    }
}
