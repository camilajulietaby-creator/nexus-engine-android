using System;
using System.Collections.Generic;
using Nexus.Interop;
using Nexus.Internal;

namespace Nexus
{
    public enum PrimitiveType { Cube, Sphere, Plane }

    /// <summary>
    /// Handle to an engine object. It only stores the persistent ObjectId: if the object is destroyed, every member fails SAFELY (getters return defaults, setters return false)
    /// instead of touching freed memory. Check <see cref="exists"/> when you keep a reference across frames.
    /// </summary>
    public sealed class GameObject : IEquatable<GameObject>
    {
        public readonly ulong id;
        Transform _t;
        internal GameObject(ulong id) { this.id = id; }
        public static GameObject FromId(ulong id) => id == 0 ? null : new GameObject(id);

        public unsafe bool exists => Native.H->object_exists(id) != 0;
        public unsafe string name
        {
            get => Native.ReadString((b, c) => Native.H->get_name(id, b, c)) ?? "";
            set { fixed (byte* p = Native.Z(value)) Native.H->set_name(id, p); }
        }
        public Transform transform => _t ??= new Transform(this);
        public unsafe bool activeSelf => Native.H->is_active(id) != 0;
        public unsafe void SetActive(bool active) => Native.H->set_active(id, active ? 1 : 0);
        public unsafe GameObject parent => FromId(Native.H->get_parent(id));
        public unsafe int childCount => Native.H->get_child_count(id);
        public unsafe GameObject GetChild(int index) => FromId(Native.H->get_child(id, index));
        public unsafe GameObject FindChild(string childName) { fixed (byte* p = Native.Z(childName)) return FromId(Native.H->find_child(id, p)); }

        // ---- scene queries / lifetime (static) ----
        public static unsafe GameObject Find(string objectName) { fixed (byte* p = Native.Z(objectName)) return FromId(Native.H->find_object(p)); }
        public static unsafe GameObject Create(string objectName, GameObject parent = null) { fixed (byte* p = Native.Z(objectName)) return FromId(Native.H->create_object(p, parent?.id ?? 0)); }
        public static unsafe GameObject CreatePrimitive(PrimitiveType kind, string objectName = null, GameObject parent = null)
        {
            string k = kind == PrimitiveType.Cube ? "cube" : kind == PrimitiveType.Sphere ? "sphere" : "plane";
            fixed (byte* pk = Native.Z(k)) fixed (byte* pn = Native.Z(objectName ?? k)) return FromId(Native.H->create_primitive(pk, pn, parent?.id ?? 0));
        }
        /// <summary>Deep copy (components, children and scripts). The copy's OnCreate runs immediately, OnStart on the next frame.</summary>
        public static unsafe GameObject Instantiate(GameObject source, GameObject parent = null) => source == null ? null : FromId(Native.H->instantiate(source.id, parent?.id ?? 0));
        /// <summary>Deferred: the object (and its children) is removed at the end of the frame, after OnDestroy of its scripts.</summary>
        public static unsafe bool Destroy(GameObject go) => go != null && Native.H->destroy_object(go.id) != 0;

        // ---- engine (C++) components, addressed by schema name: "Light", "Camera", "Rigidbody", "Collider", "MeshRenderer", "Model", "Animator" ... ----
        public unsafe bool HasComponent(string component) { fixed (byte* p = Native.Z(component)) return Native.H->has_component(id, p) != 0; }
        public unsafe bool AddComponent(string component) { fixed (byte* p = Native.Z(component)) return Native.H->add_component(id, p) != 0; }
        public unsafe bool RemoveComponent(string component) { fixed (byte* p = Native.Z(component)) return Native.H->remove_component(id, p) != 0; }
        /// <summary>Property value as JSON text (e.g. "3.5", "[1,0,0]", "\"point\""), or null.</summary>
        public unsafe string GetProperty(string component, string key)
        {
            byte[] c = Native.Z(component), k = Native.Z(key);
            fixed (byte* pc = c) fixed (byte* pk = k) { byte* ppc = pc, ppk = pk; return Native.ReadString((b, cap) => Native.H->get_property(id, ppc, ppk, b, cap)); }
        }
        public unsafe bool SetProperty(string component, string key, string json) { fixed (byte* pc = Native.Z(component)) fixed (byte* pk = Native.Z(key)) fixed (byte* pj = Native.Z(json)) return Native.H->set_property(id, pc, pk, pj) != 0; }
        public bool SetFloat(string component, string key, float v) => SetProperty(component, key, MiniJson.Write(v));

        public Light light => HasComponent("Light") ? new Light(this) : null;
        public Camera camera => HasComponent("Camera") ? new Camera(this) : null;

        // ---- C# components (several per object) ----
        public T GetScript<T>() where T : NexusBehaviour => ScriptRuntime.FindScript<T>(id);
        public List<T> GetScripts<T>() where T : NexusBehaviour => ScriptRuntime.FindScripts<T>(id);

        public bool Equals(GameObject o) => !(o is null) && o.id == id;
        public override bool Equals(object o) => o is GameObject g && Equals(g);
        public override int GetHashCode() => id.GetHashCode();
        public static bool operator ==(GameObject a, GameObject b) => a is null ? b is null : a.Equals(b);
        public static bool operator !=(GameObject a, GameObject b) => !(a == b);
        public static implicit operator bool(GameObject g) => !(g is null) && g.exists;     // Unity-style "if (target)"
        public override string ToString() => "GameObject#" + id;
    }

    public sealed class Transform
    {
        readonly GameObject go;
        internal Transform(GameObject go) { this.go = go; }
        public GameObject gameObject => go;
        unsafe bool Get(int space, out NxTransform t) { NxTransform x = default; bool ok = Native.H->get_transform(go.id, space, &x) != 0; t = x; return ok; }
        unsafe bool Set(int space, NxTransform t) => Native.H->set_transform(go.id, space, &t) != 0;
        public Vector3 position { get { Get(1, out var t); return Native.V(t.position); } set { if (Get(1, out var t)) { t.position = Native.V(value); Set(1, t); } } }
        public Quaternion rotation { get { Get(1, out var t); return Native.Q(t.rotation); } set { if (Get(1, out var t)) { t.rotation = Native.Q(value.Normalized()); Set(1, t); } } }
        public Vector3 lossyScale { get { Get(1, out var t); return Native.V(t.scale); } }
        public Vector3 localPosition { get { Get(0, out var t); return Native.V(t.position); } set { if (Get(0, out var t)) { t.position = Native.V(value); Set(0, t); } } }
        public Quaternion localRotation { get { Get(0, out var t); return Native.Q(t.rotation); } set { if (Get(0, out var t)) { t.rotation = Native.Q(value.Normalized()); Set(0, t); } } }
        public Vector3 localScale { get { Get(0, out var t); return Native.V(t.scale); } set { if (Get(0, out var t)) { t.scale = Native.V(value); Set(0, t); } } }
        public Vector3 forward => rotation.Rotate(Vector3.forward);
        public Vector3 right => rotation.Rotate(Vector3.right);
        public Vector3 up => rotation.Rotate(Vector3.up);
        public void Translate(Vector3 delta, Space space = Space.World) { if (space == Space.World) position += delta; else position += rotation.Rotate(delta); }
        /// <summary>Rotates by Euler degrees around the LOCAL axes.</summary>
        public void Rotate(float xDeg, float yDeg, float zDeg) { if (Get(0, out var t)) { t.rotation = Native.Q((Native.Q(t.rotation) * Quaternion.Euler(xDeg, yDeg, zDeg)).Normalized()); Set(0, t); } }
        public void LookAt(Vector3 target)
        {
            Vector3 f = (target - position).normalized; if (f.magnitude < 1e-6f) return;
            Vector3 r = Vector3.Cross(Vector3.up, -f).normalized; if (r.magnitude < 1e-6f) r = Vector3.right; Vector3 u = Vector3.Cross(-f, r);
            // rotation matrix columns (r, u, -f) -> quaternion
            float m00 = r.x, m01 = u.x, m02 = -f.x, m10 = r.y, m11 = u.y, m12 = -f.y, m20 = r.z, m21 = u.z, m22 = -f.z, tr = m00 + m11 + m22; Quaternion q;
            if (tr > 0) { float s = (float)Math.Sqrt(tr + 1f) * 2f; q = new Quaternion((m21 - m12) / s, (m02 - m20) / s, (m10 - m01) / s, .25f * s); }
            else if (m00 > m11 && m00 > m22) { float s = (float)Math.Sqrt(1f + m00 - m11 - m22) * 2f; q = new Quaternion(.25f * s, (m01 + m10) / s, (m02 + m20) / s, (m21 - m12) / s); }
            else if (m11 > m22) { float s = (float)Math.Sqrt(1f + m11 - m00 - m22) * 2f; q = new Quaternion((m01 + m10) / s, .25f * s, (m12 + m21) / s, (m02 - m20) / s); }
            else { float s = (float)Math.Sqrt(1f + m22 - m00 - m11) * 2f; q = new Quaternion((m02 + m20) / s, (m12 + m21) / s, .25f * s, (m10 - m01) / s); }
            rotation = q;
        }
    }

    /// <summary>Typed view of the "Light" component (cameras and lights are controlled through the component schema, like the Inspector does).</summary>
    public sealed class Light
    {
        readonly GameObject go; internal Light(GameObject g) { go = g; }
        public float intensity { get => Prop.Float(go, "Light", "intensity"); set => go.SetFloat("Light", "intensity", value); }
        public float range { get => Prop.Float(go, "Light", "range"); set => go.SetFloat("Light", "range", value); }
        public Color color { get => Prop.ColorOf(go, "Light", "color"); set => go.SetProperty("Light", "color", MiniJson.Write(new List<object> { value.r, value.g, value.b })); }
    }
    public sealed class Camera
    {
        readonly GameObject go; internal Camera(GameObject g) { go = g; }
        public float fieldOfView { get => Prop.Float(go, "Camera", "fovY"); set => go.SetFloat("Camera", "fovY", value); }
        public float nearClip { get => Prop.Float(go, "Camera", "near"); set => go.SetFloat("Camera", "near", value); }
        public float farClip { get => Prop.Float(go, "Camera", "far"); set => go.SetFloat("Camera", "far", value); }
        /// <summary>Makes this the camera the game renders through.</summary>
        public void MakeActive() => Scene.activeCamera = go;
    }
    internal static class Prop
    {
        public static float Float(GameObject g, string c, string k) { var s = g.GetProperty(c, k); return s != null && MiniJson.Parse(s) is double d ? (float)d : 0f; }
        public static Color ColorOf(GameObject g, string c, string k)
        {
            var s = g.GetProperty(c, k); if (s != null && MiniJson.Parse(s) is List<object> l && l.Count >= 3) return new Color((float)(double)l[0], (float)(double)l[1], (float)(double)l[2], l.Count > 3 ? (float)(double)l[3] : 1f);
            return Nexus.Color.white;
        }
    }
}
