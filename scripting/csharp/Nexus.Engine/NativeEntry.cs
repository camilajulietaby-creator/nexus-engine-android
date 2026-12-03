// The ONE exported entry point and the function table handed to the engine. Matches engine/scripting/ScriptABI.h.
//  - CoreCLR (desktop editor): the engine's hostfxr loader calls "Nexus.Engine.NativeEntry, Nexus.Engine" / "Entry" (UnmanagedCallersOnly).
//  - NativeAOT (iOS): <PublishAot> + <NativeLib>Static</NativeLib> exports the symbol "nx_managed_entry", linked into the app; the engine calls it directly (makeEntryRuntime).
// Parameters are void* so the class can stay public without exposing the internal ABI structs.
using System;
using System.Runtime.InteropServices;
using System.Text;
using Nexus.Interop;

namespace Nexus
{
    public static unsafe class NativeEntry
    {
        [UnmanagedCallersOnly(EntryPoint = "nx_managed_entry")]
        public static int Entry(void* hostPtr, void* apiPtr)
        {
            try
            {
                var host = (NxHostApi*)hostPtr; var api = (NxManagedApi*)apiPtr;
                if (host == null || api == null || host->abiVersion != 1 || host->structSize < (uint)sizeof(NxHostApi)) return 0;   // engine too old / mismatching build
                Native.H = host;
                api->abiVersion = 1; api->structSize = (uint)sizeof(NxManagedApi);
                api->shutdown = &Shutdown; api->load_assembly = &LoadAssembly; api->unload_assembly = &UnloadAssembly; api->describe_classes = &DescribeClasses;
                api->create_instance = &CreateInstance; api->destroy_instance = &DestroyInstance; api->invoke = &Invoke; api->invoke_batch = &InvokeBatch;
                api->collision = &OnCollision; api->set_fields = &SetFields; api->get_fields = &GetFields; api->last_error = &LastError;
                return 1;
            }
            catch { return 0; }
        }

        static int Out(string s, byte* buf, int cap)
        {
            s ??= ""; int n = Encoding.UTF8.GetByteCount(s);
            if (buf != null && cap > 0) { var tmp = Encoding.UTF8.GetBytes(s); int c = Math.Min(n, cap - 1); for (int i = 0; i < c; i++) buf[i] = tmp[i]; buf[c] = 0; }
            return n;
        }
        static string In(byte* p) => Native.Str(p);

        [UnmanagedCallersOnly] static void Shutdown() { try { ScriptRuntime.Shutdown(); } catch { } Native.H = null; }
        [UnmanagedCallersOnly]
        static int LoadAssembly(byte* path, byte* err, int cap)
        {
            try { ScriptRuntime.Load(In(path), out string e); if (e != null) { ScriptRuntime.LastError = e; Out(e, err, cap); return 0; } return 1; }
            catch (Exception ex) { ScriptRuntime.LastError = ex.Message; Out(ex.Message, err, cap); return 0; }
        }
        [UnmanagedCallersOnly] static int UnloadAssembly() { try { return ScriptRuntime.Unload() ? 1 : 0; } catch { return 0; } }
        [UnmanagedCallersOnly] static int DescribeClasses(byte* buf, int cap) { try { return Out(ScriptRuntime.DescribeClasses(), buf, cap); } catch (Exception e) { ScriptRuntime.LastError = e.Message; return -1; } }
        [UnmanagedCallersOnly]
        static ulong CreateInstance(byte* cls, ulong owner, byte* err, int cap)
        {
            try { ulong h = ScriptRuntime.Create(In(cls), owner, out string e); if (h == 0) { ScriptRuntime.LastError = e; Out(e, err, cap); } return h; }
            catch (Exception ex) { ScriptRuntime.LastError = ex.GetType().Name + ": " + ex.Message; Out(ScriptRuntime.LastError, err, cap); return 0; }   // constructor / field initialiser threw
        }
        [UnmanagedCallersOnly] static void DestroyInstance(ulong h) { try { ScriptRuntime.Destroy(h); } catch { } }
        [UnmanagedCallersOnly] static int Invoke(ulong h, int evt, float arg) { try { return ScriptRuntime.Invoke(h, evt, arg) ? 1 : 0; } catch { return 0; } }
        [UnmanagedCallersOnly]
        static int InvokeBatch(ulong* handles, int count, int evt, float arg)
        {
            int failures = 0;
            try { for (int i = 0; i < count; i++) if (!ScriptRuntime.Invoke(handles[i], evt, arg)) failures++; } catch { failures++; }
            return failures;
        }
        [UnmanagedCallersOnly] static int OnCollision(ulong h, NxCollisionEvent* e) { try { return ScriptRuntime.OnCollisionEvent(h, e) ? 1 : 0; } catch { return 0; } }
        [UnmanagedCallersOnly]
        static int SetFields(ulong h, byte* json, byte* err, int cap)
        {
            try { if (!ScriptRuntime.TryGet(h, out var i)) { Out("invalid script handle", err, cap); return 0; } ScriptRuntime.SetFields(i, In(json)); return 1; }
            catch (Exception e) { ScriptRuntime.LastError = e.Message; Out(e.Message, err, cap); return 0; }
        }
        [UnmanagedCallersOnly]
        static int GetFields(ulong h, byte* buf, int cap)
        {
            try { return ScriptRuntime.TryGet(h, out var i) ? Out(ScriptRuntime.GetFields(i), buf, cap) : -1; } catch (Exception e) { ScriptRuntime.LastError = e.Message; return -1; }
        }
        [UnmanagedCallersOnly] static int LastError(byte* buf, int cap) { try { return Out(ScriptRuntime.LastError, buf, cap); } catch { return -1; } }
    }
}
