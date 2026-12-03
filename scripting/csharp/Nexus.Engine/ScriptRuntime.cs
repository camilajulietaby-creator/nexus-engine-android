// Managed half of the bridge: instance table, class discovery (reflection), public field (de)serialisation, lifecycle dispatch, exception reporting.
// Every entry point in NativeEntry catches everything; nothing thrown here can cross into C++.
using System;
using System.Collections.Generic;
using System.IO;
using System.Reflection;
using System.Runtime.CompilerServices;
using System.Runtime.Loader;
using System.Text;
using Nexus.Interop;
using Nexus.Internal;

namespace Nexus
{
    internal sealed class ScriptLoadContext : AssemblyLoadContext { public ScriptLoadContext() : base("NexusScripts", isCollectible: true) { } }

    internal sealed class FieldDesc
    {
        public FieldInfo Info; public string Name, Kind; public float Min, Max; public bool HasRange; public string Tooltip; public string[] Options;
    }
    internal sealed class ClassDesc { public Type Type; public string Name; public object Defaults; public List<FieldDesc> Fields = new List<FieldDesc>(); }
    internal sealed class Instance { public NexusBehaviour B; public ClassDesc Class; public ulong Handle, Owner; }

    internal static unsafe class ScriptRuntime
    {
        static readonly Dictionary<ulong, Instance> instances = new Dictionary<ulong, Instance>();
        static readonly Dictionary<ulong, List<Instance>> byObject = new Dictionary<ulong, List<Instance>>();
        static readonly Dictionary<string, ClassDesc> classes = new Dictionary<string, ClassDesc>();
        static ScriptLoadContext context;
        static ulong nextHandle = 1;
        internal static string LastError = "";

        // ------------------------------------------------------------------ assemblies / classes
        public static void Load(string path, out string error)
        {
            error = null; classes.Clear();
            Assembly[] sources;
            if (string.IsNullOrEmpty(path) || path == "static")
            {
                // NativeAOT / statically linked scripts: scan what is already in the process (the types must be rooted, see Nexus.Engine.csproj).
                sources = AppDomain.CurrentDomain.GetAssemblies();
            }
            else
            {
                if (!RuntimeFeature.IsDynamicCodeSupported) { error = "this runtime (NativeAOT) cannot load assemblies at run time: link the scripts into the game library and load with path \"static\""; return; }
                if (!File.Exists(path)) { error = "assembly not found: " + path; return; }
                context = new ScriptLoadContext();
                using (var ms = new MemoryStream(File.ReadAllBytes(path))) sources = new[] { context.LoadFromStream(ms) };   // read into memory: the file is not locked, a rebuild can overwrite it
            }
            foreach (var asm in sources)
            {
                if (asm == typeof(NexusBehaviour).Assembly) continue;
                Type[] types; try { types = asm.GetTypes(); } catch (ReflectionTypeLoadException e) { types = Array.FindAll(e.Types, t => t != null); }
                foreach (var t in types)
                {
                    if (t.IsAbstract || !typeof(NexusBehaviour).IsAssignableFrom(t) || t.GetConstructor(Type.EmptyTypes) == null) continue;
                    classes[t.Name] = Describe(t);
                }
            }
        }
        public static bool Unload()
        {
            if (!RuntimeFeature.IsDynamicCodeSupported) return false;                // NativeAOT: code cannot be unloaded
            instances.Clear(); byObject.Clear(); classes.Clear();
            if (context != null) { context.Unload(); context = null; }
            GC.Collect(); GC.WaitForPendingFinalizers();
            return true;
        }

        static ClassDesc Describe(Type t)
        {
            var c = new ClassDesc { Type = t, Name = t.Name }; object defaults = null;
            try { defaults = Activator.CreateInstance(t); } catch { /* defaults unavailable: reported when an instance is created */ }
            foreach (var f in t.GetFields(BindingFlags.Public | BindingFlags.Instance))
            {
                if (f.IsInitOnly || f.IsLiteral || f.GetCustomAttribute<HideInInspectorAttribute>() != null) continue;
                string kind = KindOf(f.FieldType); if (kind == null) continue;
                var d = new FieldDesc { Info = f, Name = f.Name, Kind = kind, Tooltip = f.GetCustomAttribute<TooltipAttribute>()?.Text };
                var r = f.GetCustomAttribute<RangeAttribute>(); if (r != null && (kind == "float" || kind == "int")) { d.HasRange = true; d.Min = r.Min; d.Max = r.Max; }
                if (kind == "enum") d.Options = Enum.GetNames(f.FieldType);
                c.Fields.Add(d);
            }
            c.Defaults = defaults; return c;
        }
        static string KindOf(Type t)
        {
            if (t == typeof(bool)) return "bool"; if (t == typeof(int)) return "int"; if (t == typeof(float)) return "float"; if (t == typeof(string)) return "string";
            if (t == typeof(Vector3)) return "vec3"; if (t == typeof(Color)) return "color"; if (t == typeof(GameObject)) return "object"; if (t.IsEnum) return "enum"; return null;
        }

        public static string DescribeClasses()
        {
            var list = new List<object>();
            foreach (var c in classes.Values)
            {
                var fl = new List<object>();
                foreach (var f in c.Fields)
                {
                    var m = new Dictionary<string, object> { ["name"] = f.Name, ["type"] = f.Kind, ["default"] = ToJsonValue(c.Defaults != null ? f.Info.GetValue(c.Defaults) : null, f) };
                    if (f.HasRange) { m["min"] = f.Min; m["max"] = f.Max; }
                    if (f.Options != null) m["options"] = new List<object>(f.Options);
                    if (f.Tooltip != null) m["tooltip"] = f.Tooltip;
                    fl.Add(m);
                }
                list.Add(new Dictionary<string, object> { ["name"] = c.Name, ["fields"] = fl });
            }
            return MiniJson.Write(new Dictionary<string, object> { ["abi"] = 1, ["classes"] = list });
        }

        // ------------------------------------------------------------------ field values <-> JSON
        static object ToJsonValue(object v, FieldDesc f)
        {
            switch (f.Kind)
            {
                case "bool": return v is bool b && b; case "int": return v is int i ? i : 0; case "float": return v is float x ? x : 0f; case "string": return (string)v ?? "";
                case "vec3": { var q = v is Vector3 w ? w : Vector3.zero; return new List<object> { q.x, q.y, q.z }; }
                case "color": { var c = v is Color k ? k : Color.white; return new List<object> { c.r, c.g, c.b, c.a }; }
                case "object": return v is GameObject g ? (object)g.id : 0UL;
                case "enum": return v?.ToString() ?? f.Options[0];
            }
            return null;
        }
        static object FromJsonValue(object j, FieldDesc f)
        {
            switch (f.Kind)
            {
                case "bool": return j is bool b ? b : throw new FormatException("expected true / false");
                case "int": { double d = Num(j); if (f.HasRange) d = Math.Clamp(d, f.Min, f.Max); return (int)Math.Round(d); }
                case "float": { double d = Num(j); if (f.HasRange) d = Math.Clamp(d, f.Min, f.Max); return (float)d; }
                case "string": return j as string ?? throw new FormatException("expected a string");
                case "vec3": { var l = j as List<object>; if (l == null || l.Count != 3) throw new FormatException("expected [x,y,z]"); return new Vector3((float)Num(l[0]), (float)Num(l[1]), (float)Num(l[2])); }
                case "color": { var l = j as List<object>; if (l == null || l.Count < 3) throw new FormatException("expected [r,g,b(,a)]"); return new Color((float)Num(l[0]), (float)Num(l[1]), (float)Num(l[2]), l.Count > 3 ? (float)Num(l[3]) : 1f); }
                case "object": { double d = Num(j); return d <= 0 ? null : GameObject.FromId((ulong)d); }
                case "enum": { if (j is string s) return Enum.Parse(f.Info.FieldType, s); return Enum.ToObject(f.Info.FieldType, (int)Num(j)); }
            }
            throw new FormatException("unsupported field type");
        }
        static double Num(object j) => j is double d && !double.IsNaN(d) && !double.IsInfinity(d) ? d : throw new FormatException("expected a finite number");

        public static void SetFields(Instance inst, string json)
        {
            var obj = MiniJson.Parse(json) as Dictionary<string, object> ?? throw new FormatException("fields must be a JSON object"); var errors = new StringBuilder();
            foreach (var kv in obj)
            {
                var f = inst.Class.Fields.Find(x => x.Name == kv.Key); if (f == null) continue;        // unknown names are ignored (stale saved data)
                try { f.Info.SetValue(inst.B, FromJsonValue(kv.Value, f)); } catch (Exception e) { errors.Append(inst.Class.Name).Append('.').Append(f.Name).Append(": ").Append(e.Message).Append("; "); }
            }
            if (errors.Length > 0) throw new FormatException(errors.ToString());
        }
        public static string GetFields(Instance inst)
        {
            var m = new Dictionary<string, object>(); foreach (var f in inst.Class.Fields) m[f.Name] = ToJsonValue(f.Info.GetValue(inst.B), f); return MiniJson.Write(m);
        }

        // ------------------------------------------------------------------ instances
        public static ulong Create(string className, ulong owner, out string error)
        {
            error = null;
            if (!classes.TryGetValue(className, out var c)) { error = "script class '" + className + "' not found in the loaded assembly"; return 0; }
            var b = (NexusBehaviour)Activator.CreateInstance(c.Type); b.gameObject = GameObject.FromId(owner);
            var inst = new Instance { B = b, Class = c, Handle = nextHandle++, Owner = owner };
            instances[inst.Handle] = inst; if (!byObject.TryGetValue(owner, out var l)) byObject[owner] = l = new List<Instance>(); l.Add(inst); return inst.Handle;
        }
        public static void Destroy(ulong h)
        {
            if (!instances.TryGetValue(h, out var inst)) return; instances.Remove(h);
            if (byObject.TryGetValue(inst.Owner, out var l)) { l.Remove(inst); if (l.Count == 0) byObject.Remove(inst.Owner); }
        }
        public static void Shutdown() { instances.Clear(); byObject.Clear(); classes.Clear(); }
        public static bool TryGet(ulong h, out Instance i) => instances.TryGetValue(h, out i);

        public static T FindScript<T>(ulong owner) where T : NexusBehaviour { if (byObject.TryGetValue(owner, out var l)) foreach (var i in l) if (i.B is T t) return t; return null; }
        public static List<T> FindScripts<T>(ulong owner) where T : NexusBehaviour { var r = new List<T>(); if (byObject.TryGetValue(owner, out var l)) foreach (var i in l) if (i.B is T t) r.Add(t); return r; }

        // ------------------------------------------------------------------ dispatch
        static readonly string[] EventNames = { "OnCreate", "OnStart", "OnUpdate", "OnFixedUpdate", "OnDestroy", "OnEnable", "OnDisable" };
        public static bool Invoke(ulong h, int evt, float arg)
        {
            if (!instances.TryGetValue(h, out var inst)) return false;
            try
            {
                var b = inst.B;
                switch (evt)
                {
                    case 0: b.OnCreate(); break; case 1: b.OnStart(); break; case 2: b.OnUpdate(); break; case 3: b.OnFixedUpdate(); break;
                    case 4: b.OnDestroy(); break; case 5: b.OnEnable(); break; case 6: b.OnDisable(); break; default: return false;
                }
                return true;
            }
            catch (Exception e) { Report(inst, evt >= 0 && evt < EventNames.Length ? EventNames[evt] : "?", e); return false; }
        }
        public static bool OnCollisionEvent(ulong h, NxCollisionEvent* e)
        {
            if (!instances.TryGetValue(h, out var inst)) return false;
            try
            {
                var other = GameObject.FromId(e->other);
                var c = new Nexus.Collision { other = other, point = Native.V(e->point), normal = Native.V(e->normal), impulse = e->impulse };
                switch (e->type)
                {
                    case 0: inst.B.OnCollisionEnter(c); break; case 1: inst.B.OnCollisionStay(c); break; case 2: inst.B.OnCollisionExit(c); break;
                    case 3: inst.B.OnTriggerEnter(other); break; case 4: inst.B.OnTriggerStay(other); break; case 5: inst.B.OnTriggerExit(other); break; default: return false;
                }
                return true;
            }
            catch (Exception ex) { Report(inst, "OnCollision/Trigger", ex); return false; }
        }

        public static void Report(Instance inst, string method, Exception e)
        {
            LastError = e.GetType().Name + ": " + e.Message;
            if (Native.H == null) return;
            fixed (byte* cls = Native.Z(inst?.Class.Name ?? "")) fixed (byte* m = Native.Z(method)) fixed (byte* msg = Native.Z(LastError)) fixed (byte* st = Native.Z(e.StackTrace ?? ""))
                Native.H->report_exception(inst?.Handle ?? 0, cls, m, msg, st);
        }
    }
}
