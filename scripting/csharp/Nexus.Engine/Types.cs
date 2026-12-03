using System;

namespace Nexus
{
    public struct Vector3 : IEquatable<Vector3>
    {
        public float x, y, z;
        public Vector3(float x, float y, float z) { this.x = x; this.y = y; this.z = z; }
        public static readonly Vector3 zero = new Vector3(0, 0, 0), one = new Vector3(1, 1, 1), up = new Vector3(0, 1, 0), forward = new Vector3(0, 0, -1), right = new Vector3(1, 0, 0);
        public float magnitude => (float)Math.Sqrt(x * x + y * y + z * z);
        public Vector3 normalized { get { float m = magnitude; return m > 1e-6f ? this / m : zero; } }
        public static float Dot(Vector3 a, Vector3 b) => a.x * b.x + a.y * b.y + a.z * b.z;
        public static Vector3 Cross(Vector3 a, Vector3 b) => new Vector3(a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x);
        public static float Distance(Vector3 a, Vector3 b) => (a - b).magnitude;
        public static Vector3 Lerp(Vector3 a, Vector3 b, float t) { t = Math.Clamp(t, 0f, 1f); return a + (b - a) * t; }
        public static Vector3 operator +(Vector3 a, Vector3 b) => new Vector3(a.x + b.x, a.y + b.y, a.z + b.z);
        public static Vector3 operator -(Vector3 a, Vector3 b) => new Vector3(a.x - b.x, a.y - b.y, a.z - b.z);
        public static Vector3 operator -(Vector3 a) => new Vector3(-a.x, -a.y, -a.z);
        public static Vector3 operator *(Vector3 a, float s) => new Vector3(a.x * s, a.y * s, a.z * s);
        public static Vector3 operator *(float s, Vector3 a) => a * s;
        public static Vector3 operator /(Vector3 a, float s) => new Vector3(a.x / s, a.y / s, a.z / s);
        public static bool operator ==(Vector3 a, Vector3 b) => a.Equals(b);
        public static bool operator !=(Vector3 a, Vector3 b) => !a.Equals(b);
        public bool Equals(Vector3 o) => x == o.x && y == o.y && z == o.z;
        public override bool Equals(object o) => o is Vector3 v && Equals(v);
        public override int GetHashCode() => HashCode.Combine(x, y, z);
        public override string ToString() => $"({x:0.###}, {y:0.###}, {z:0.###})";
    }

    public struct Quaternion
    {
        public float x, y, z, w;
        public Quaternion(float x, float y, float z, float w) { this.x = x; this.y = y; this.z = z; this.w = w; }
        public static readonly Quaternion identity = new Quaternion(0, 0, 0, 1);
        public static Quaternion operator *(Quaternion a, Quaternion b) => new Quaternion(
            a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y, a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
            a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w, a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z);
        public static Quaternion AngleAxis(float degrees, Vector3 axis)
        {
            axis = axis.normalized; float h = degrees * (float)Math.PI / 360f, s = (float)Math.Sin(h);
            return new Quaternion(axis.x * s, axis.y * s, axis.z * s, (float)Math.Cos(h));
        }
        // Euler angles in degrees, applied Z, then X, then Y (same convention as the NEXUS inspector).
        public static Quaternion Euler(float x, float y, float z) => AngleAxis(y, Vector3.up) * AngleAxis(x, Vector3.right) * AngleAxis(z, new Vector3(0, 0, 1));
        public Vector3 Rotate(Vector3 v)
        {
            var qv = new Vector3(x, y, z); var t = Vector3.Cross(qv, v) * 2f; return v + t * w + Vector3.Cross(qv, t);
        }
        public Quaternion Normalized() { float m = (float)Math.Sqrt(x * x + y * y + z * z + w * w); return m > 1e-9f ? new Quaternion(x / m, y / m, z / m, w / m) : identity; }
        public override string ToString() => $"({x:0.###}, {y:0.###}, {z:0.###}, {w:0.###})";
    }

    public struct Color
    {
        public float r, g, b, a;
        public Color(float r, float g, float b, float a = 1f) { this.r = r; this.g = g; this.b = b; this.a = a; }
        public static readonly Color white = new Color(1, 1, 1), black = new Color(0, 0, 0), red = new Color(1, 0, 0), green = new Color(0, 1, 0), blue = new Color(0, 0, 1);
    }

    /// <summary>Shows a slider range in the Inspector and clamps the value when it is set from the editor.</summary>
    [AttributeUsage(AttributeTargets.Field)] public sealed class RangeAttribute : Attribute { public readonly float Min, Max; public RangeAttribute(float min, float max) { Min = min; Max = max; } }
    [AttributeUsage(AttributeTargets.Field)] public sealed class TooltipAttribute : Attribute { public readonly string Text; public TooltipAttribute(string text) { Text = text; } }
    /// <summary>Public fields with this attribute are NOT exposed in the Inspector / saved with the scene.</summary>
    [AttributeUsage(AttributeTargets.Field)] public sealed class HideInInspectorAttribute : Attribute { }

    /// <summary>Same numbering as engine/core/Input.h (nx::Key).</summary>
    public enum KeyCode
    {
        None = 0, A = 1, B, C, D, E, F, G, H, I, J, K, L, M, N, O, P, Q, R, S, T, U, V, W, X, Y, Z,
        Alpha0 = 27, Alpha1, Alpha2, Alpha3, Alpha4, Alpha5, Alpha6, Alpha7, Alpha8, Alpha9,
        LeftArrow = 40, RightArrow, UpArrow, DownArrow, Space = 50, Enter, Escape, Tab, Backspace, LeftShift, RightShift, LeftControl, RightControl, LeftAlt, RightAlt,
        F1 = 70, F2, F3, F4, F5, F6, F7, F8, F9, F10, F11, F12
    }
    public enum ForceMode { Force = 0, Acceleration = 1, Impulse = 2, VelocityChange = 3 }
    public enum Space { Local = 0, World = 1 }
    public enum TouchPhase { Began = 1, Moved = 2, Stationary = 3, Ended = 4, Cancelled = 5 }
    public struct Touch { public int fingerId; public TouchPhase phase; public float x, y, deltaX, deltaY; }
    public struct RaycastHit { public GameObject gameObject; public Vector3 point, normal; public float distance; }
    /// <summary>Passed to OnCollision* callbacks.</summary>
    public struct Collision { public GameObject other; public Vector3 point, normal; public float impulse; }
}
