# C# scripting (Stage 8)

**Honest status.** The C++ side of the integration is complete, compiled and tested on Linux. **No C# has ever been compiled or run**: the development sandbox has no .NET SDK, Mono or any C# compiler.
The tests exercise the real engine code (ABI validation, `ScriptSystem`, host API, editor, project tools) against a **native C++ stand-in for the managed runtime** (`tests/native_managed_module.h`) that implements the
same `NxManagedApi`. That stand-in is a test double and says nothing about .NET interop behaviour or cost. The `.cs` files in `scripting/csharp/` are written against the ABI header and are **uncompiled**.
Nothing here has been built or run for iOS / ARM64 / Xcode.

## 1. Runtime evaluation (what to embed on iPhone)
| Option | iOS | Hot reload | Cost / risk | Verdict |
|---|---|---|---|---|
| **.NET NativeAOT** (static library, `PublishAot` + `NativeLib=Static`) | Yes: ahead-of-time code, no JIT (what iOS requires); Microsoft ships `ios-arm64` NativeAOT | **No** (code cannot be unloaded / loaded) | Reflection must be rooted (trimming); no `Assembly.Load`; build needs the .NET iOS workload on macOS | **Chosen for iOS release builds** |
| **Mono** (interpreter / AOT, via .NET for iOS) | Yes | Interpreter mode could load assemblies, slower | Larger runtime, second runtime to maintain | Not chosen: duplicates what NativeAOT gives, no benefit for a static game library |
| **CoreCLR + hostfxr** (desktop) | **No** (JIT is not allowed on iOS) | **Yes** (collectible `AssemblyLoadContext`) | needs an installed .NET runtime | **Chosen for the desktop editor / iteration** |
| Embedded interpreters (Lua, ...) | Yes | Yes | Not C# | Out of scope |

Because the runtimes differ, the engine does **not** depend on any of them: it talks to a runtime-agnostic **flat C ABI** (`engine/scripting/ScriptABI.h`). A runtime is plugged in through one of three loaders (`ManagedRuntime.h`):
* `makeEntryRuntime(fn, host)`: the entry function is linked into the program (**iOS NativeAOT static library**; also the loader the tests use with the native stand-in). *Verified with the stand-in.*
* `makeDynLibRuntime(path, host)`: `dlopen` + `dlsym("nx_managed_entry")` (a shared library such as a NativeAOT `.dylib`/`.so` on desktop). Compiled out on iOS / Windows. *Verified with a real shared library built from the stand-in.*
* `makeHostfxrRuntime(config, host)`: starts CoreCLR through `hostfxr` and calls `Nexus.Engine.NativeEntry.Entry`. Desktop only. **Written, never run** (no .NET runtime present; only its failure path is tested).

## 2. The ABI in one page
Two tables of C function pointers, both starting with `abiVersion, structSize` (mismatches are rejected, fields are only appended):
* `NxHostApi` (engine -> managed): log, report_exception, time, objects (create / primitive / instantiate / destroy / find / hierarchy / active), transform get/set (local or world), components (any schema component, values as JSON: Light, Camera, Rigidbody, Collider, Animator...), active camera, physics (force, torque, velocity, raycast, overlap, character controller), animation (play, parameters, trigger, speed, pause, state), input (keys, mouse, pointer, touches, axes), save data.
* `NxManagedApi` (managed -> engine, filled by `nx_managed_entry`): shutdown, load/unload assembly, describe_classes (JSON), create/destroy instance, invoke, **invoke_batch** (one crossing for N scripts), collision, set/get_fields (JSON), last_error.

Safety rules (all enforced and tested):
* **Exceptions never cross.** The managed side catches everything and calls `report_exception`; every host function is wrapped in try/catch and returns a failure status.
* **No raw pointers to engine objects.** Objects are persistent `ObjectId`s (never reused), validated on every call: a stale id just fails (`object_exists` = 0, getters -1, setters 0). This is what makes destroy safe.
* Strings are UTF-8, copied into caller buffers (length returned, truncated + NUL, retry with a bigger buffer). Structs are POD.
* **Main thread only**: host calls from another thread are rejected. One `ScriptSystem` can be attached at a time (the host table has no user pointer).
* Malformed input is rejected (NaN/inf vectors, zero quaternions, bad enums, oversized strings, bad indices).

## 3. Scripts on objects
A script is a C# class deriving from `NexusBehaviour`. It is attached through the **`Scripts` component** (scene format v4): an ordered list of `{class, enabled, fields}`. Several scripts per object; the same class twice is allowed. Because it is a regular schema component, undo/redo, duplication, prefab-like copies, scene save/load, play-mode restore and the Inspector all work without special cases. Unknown classes are kept (and flagged) instead of dropped.

### Lifecycle (exact order)
1. **OnCreate**: when a batch of instances is created (Play start, a script added while playing, `Instantiate`). All OnCreate of the batch run before any OnStart. The instance already has its fields.
2. **OnStart**: once, on the first frame the script is enabled **and** its object is active/visible.
3. **OnUpdate**: every frame (one `invoke_batch` call for all scripts). `Time.deltaTime` is scaled by `ScriptSettings::timeScale`.
4. **OnFixedUpdate**: once per physics step (pre-step hook of `ScenePhysics`), so it runs at the fixed rate, 0..N times per frame.
5. **OnEnable / OnDisable**: when a script's enabled flag or its object's visibility changes.
6. **OnDestroy**: when the script is removed, the object is destroyed (by a script, by the editor or by physics) or Play stops. It runs **while the object still exists**.
Collision / trigger callbacks: `OnCollisionEnter/Stay/Exit(Collision)` and `OnTriggerEnter/Stay/Exit(GameObject)` are delivered per object that has scripts.

Frame order while playing: `scripts.update -> animation -> physics (+ OnFixedUpdate, collision events) -> scripts.endFrame -> world.sync -> render`. `endFrame` performs the **deferred destroys**: `GameObject.Destroy` only marks the object; at the end of the frame OnDestroy runs, instances are dropped, then the object is removed. Nothing a script holds can dangle mid-frame.

### Public fields
Public instance fields of type `bool, int, float, string, Vector3, Color, GameObject, enum` are exposed (`[Range]`, `[Tooltip]`, `[HideInInspector]`). The managed side reports them in `describe_classes`; the engine validates and clamps every edit (`ScriptSystem::normalizeField`): ranges, enum options (by name or index), vector arity, finite numbers, object ids. Values live in the component (so they are saved with the scene and survive Stop). `captureRuntime` copies the values the **running** game has (e.g. a score) into the component, applied after Stop.

### Errors and exceptions
* An exception in any callback is caught, reported to the console with **class, object name, event and stack** (`[script] ...`), and counted. A failure in OnCreate/OnStart disables that script; `maxConsecutiveFailures` (3) consecutive failing frames also disable it. Other scripts keep running. A clean frame resets the counter.
* Unknown class / failed constructor / unloaded assembly mark the instance `failed` (visible in the `scripting` panel and `ScriptSystem::instances()`), never crash.
* Compile errors: the build runner parses `file(line,col): error CSxxxx: message` into structured diagnostics (`scripting` panel `build.diagnostics`) and console lines.

### Hot reload
`ScriptSystem::reloadAssembly(path)`: snapshot every instance's fields -> `unload_assembly` -> `load_assembly` -> recreate instances with the same fields. **OnCreate/OnStart are not re-run.** Values of fields that still exist are kept; new fields get defaults; removed classes/fields are flagged ("no longer exists"). If the new assembly fails to load (compile error) the old classes stay unavailable, instances are flagged `failed` but remember their values, and a later good reload recovers them. Technically possible **only** with CoreCLR (collectible `AssemblyLoadContext`); a runtime whose `unload_assembly` returns 0 (NativeAOT) makes `reloadAssembly` fail cleanly with no side effects. Static fields and objects the script keeps in its own statics are lost on reload (as with any unload-based reload).

## 4. C# API (namespace `Nexus`)
| Area | API |
|---|---|
| Objects | `GameObject.Create(name, parent)`, `CreatePrimitive(PrimitiveType.Cube, ...)`, `Find(name)`, `FindChild`, `Instantiate(src, parent)`, `Destroy(go)` (deferred), `go.exists`, `name`, `parent`, `childCount`, `GetChild(i)`, `SetActive`, `activeSelf` |
| Transform | `transform.position / rotation / localPosition / localRotation / localScale / lossyScale`, `Translate`, `Rotate(x,y,z)`, `LookAt`, `forward/right/up` |
| Components | engine components by name: `HasComponent / AddComponent / RemoveComponent / GetProperty / SetProperty` (JSON); typed `go.light` (`intensity, range, color`), `go.camera` (`fieldOfView, nearClip, farClip, MakeActive()`), `Scene.activeCamera`; C# components: `GetScript<T>()`, `GetScripts<T>()` |
| Time / state | `Time.time, deltaTime, fixedDeltaTime, timeScale, frameCount, isPlaying, isPaused` |
| Physics | `Physics.AddForce / AddTorque / SetVelocity / GetVelocity / Raycast / OverlapSphere`, `Character.Create / Move / Jump`, collision + trigger callbacks |
| Animation | `Animator.Play / SetFloat / SetBool / SetTrigger / SetSpeed / SetPaused / GetState` |
| Input | `Input.GetKey / GetKeyDown / GetKeyUp`, `GetMouseButton*`, `mousePosition / mouseDelta / mouseScroll`, `touchCount`, `GetTouch(i)`, `GetAxis("Horizontal" ...)` |
| Logging | `Debug.Log / LogWarning / LogError` -> NEXUS console, category `script` |
| Save data | `Save.SetInt/GetInt/SetFloat/GetFloat/SetString/GetString`, `Save.Flush()` -> `<project>/Saves/save.json` (atomic write, 64 KiB per value) |
| Navigation (Stage 9.1) | `Navigation.SetDestination / Follow / Stop / GetStatus / RemainingDistance / Velocity / FindPath / SamplePosition` (agents = objects with a `NavAgent` component). Needs a `NavSystem` bound to the ScriptSystem (the editor does it in Play mode). |
| Audio (Stage 9.1) | `Audio.Play / Pause / Resume / Stop / IsPlaying` on `AudioSource` objects, `Audio.PlayAt(clip, pos, volume, pitch)`, `Audio.SetMasterVolume`. See docs/AUDIO.md. |

### Examples (`scripting/csharp/Samples/`)
```csharp
public class Rotator : NexusBehaviour {                          // Inspector: slider 0..720 + vector
    [Range(0, 720)] public float speed = 90f; public Vector3 axis = Vector3.up;
    public override void OnUpdate() => transform.Rotate(axis.x*speed*Time.deltaTime, axis.y*speed*Time.deltaTime, axis.z*speed*Time.deltaTime);
}
public class PlayerController : NexusBehaviour {                 // forces + input + collisions
    public float moveForce = 30f, jumpImpulse = 6f; bool grounded;
    public override void OnFixedUpdate() { float x = Input.GetAxis("Horizontal"), z = Input.GetAxis("Vertical"); if (x != 0 || z != 0) Physics.AddForce(gameObject, new Vector3(x, 0, -z) * moveForce); }
    public override void OnUpdate() { if (grounded && Input.GetKeyDown(KeyCode.Space)) Physics.AddForce(gameObject, Vector3.up * jumpImpulse, ForceMode.Impulse); }
    public override void OnCollisionEnter(Collision c) { if (c.normal.y > .5f) grounded = true; }
    public override void OnCollisionExit(Collision c) { grounded = false; }
}
public class Spawner : NexusBehaviour {                          // runtime instantiate / destroy, safe against destroyed references
    public GameObject template; public float interval = 1f; float t;
    public override void OnUpdate() { if (!template) return; t += Time.deltaTime; if (t < interval) return; t = 0; var c = GameObject.Instantiate(template); if (c != null) c.transform.position = transform.position; }
}
```
Trigger zones, `Save`, lights: see `TriggerZone.cs`. Always check `if (go)` / `go.exists` before using a reference kept across frames: a destroyed object makes calls fail harmlessly, it does not crash.

## 5. Editor (headless core; panels are JSON like the others)
* Panel `scripting`: attached runtime + loaded assembly, compiled classes with fields, **scanned source classes** (`Scripts/*.cs` parsed for classes deriving from `NexusBehaviour` and their public fields, available before any build), last build result with structured diagnostics, scripts of the selected objects (class, enabled, known, fields with value/default/min/max/options, `failed` + `lastError` while playing), runtime stats and issues.
* Actions: `script.create` (template `Scripts/<Name>.cs` + `Game.csproj`), `script.add`, `script.remove`, `script.setEnabled`, `script.setField` (validated against the compiled class, undoable, applied live while playing), `script.captureRuntime`, `script.build` (`dotnet build`, configurable `buildCommand`), `script.reload` (build + hot reload), `script.loadAssembly`. The generic Inspector already lists the `Scripts` component.
* Play / Stop: `play.start` attaches `ScriptSystem` to the simulation, animation and input and runs OnCreate; `play.stop` runs OnDestroy for everything **before** the scene snapshot is restored. With scripts present but no runtime attached, Play logs a warning and runs without them (nothing is faked).
* Project layout: `<project>/Scripts/*.cs`, `Scripts/Game.csproj` (references `Nexus.Engine.dll`), `Scripts/.gitignore`, output `Scripts/bin/Release/net8.0/Game.dll`, `Saves/save.json`.

## 6. iPhone / ARM64 design (NOT built or run on a device)
* No JIT, no `dlopen` of arbitrary code, no process spawning: iOS uses **NativeAOT as a static library linked into the app** and the `makeEntryRuntime` loader (`nx_managed_entry` exported by the NativeAOT library). The `dlopen`, `hostfxr` and build-runner code is compiled out on iOS.
* Memory: instances are a flat vector + hash index; per frame **one** managed call (`invoke_batch`) for all OnUpdate; handles are 64-bit integers; strings are copied into stack buffers. No per-frame allocation on the engine side after warm-up.
* Cost model measured on the host with the native stand-in (NOT .NET): 5000 scripts: 0.45 ms/frame and `get_transform` host call 0.011 us with clang -O2 (2.8 ms and 0.09 us in the g++ Debug build). A real .NET `UnmanagedCallersOnly` crossing costs more than a C call (tens of ns, GC transition); the batch design bounds that to one crossing per frame for updates, and one per physics step / collision event.
* Open items: build the NativeAOT library with the iOS workload; add it to `platform/ios/project.yml`; verify the exported symbol is not stripped; trimming roots for script classes; measure real interop cost and GC pauses on a device.

## 7. Tests (`tests/scripting_tests.cpp`, ctest `scripting`)
Runtime init / shutdown / ABI rejection (bad version, null function, small struct, host table), dlopen of a real shared library, hostfxr failure path; class metadata and field normalisation; lifecycle order with several scripts per object, time, enable/disable, stop/restart; host API (objects, hierarchy, transforms in both spaces, components, light/camera properties, active camera, instantiate, off-thread rejection); hostile arguments; safe destruction (stale ids, self-destroy, external destroy, destroy parent, destroy inside collision callbacks, stop with pending requests); exceptions in every callback + auto-disable + recovery; collision / trigger events, FixedUpdate, forces, raycast, overlap, character controller, teleport-on-set_transform; input; save data persistence; hot reload (values kept, unload unsupported, broken assembly, class removed); `Scripts` component undo / scene v4 round trip; boundary cost (ABI + engine, stand-in); project tools (source scanner, template, diagnostics parser, build runner with stub commands); editor (panel, actions, undo, play/stop, captured values, build + reload).

### Stage 9.2 additions (append-only ABI)
`particle_*` (play, pause, stop, restart, burst, is_playing, alive, apply_preset) and `terrain_*` (height, normal, raycast, modify, paint). C# wrappers `Particles` and `Terrain` in `Api.cs` (uncompiled); host side tested in `testParticlesHost` / `testTerrainHost`.

### Stage 9.3 additions (append-only ABI)
`wind_set`, `vegetation_count`, `water_height`, `water_depth`. C# `Vegetation.SetWind/InstanceCount`, `Water.Height/Depth/IsUnderwater` (uncompiled); host side tested in `testNatureHost`.

## 8. Limitations / not verified
* **C# code never compiled or run**; the hostfxr loader never ran; real interop cost, GC behaviour, NativeAOT trimming of script classes and the iOS build are unknown.
* The build runner needs an installed .NET SDK (`dotnet`); tests use stub commands.
* NativeAOT cannot hot-reload and cannot load `Game.dll` at run time: the game library must be linked statically (`load_assembly("static")`).
* The Stage 9.1 nav/audio C# wrappers (`Api.cs`) are uncompiled like the rest of the C# code; the host side is tested through the C ABI. One `ScriptSystem` at a time. Script execution order within a frame = creation order (no `[ExecutionOrder]`). Script instances are matched by (object, slot, class) across reloads, so re-ordering scripts on an object recreates them. Character-controller transform edits are not special-cased (only rigid bodies are teleported). Save data is a flat string key/value store.
* Field types are limited to the list above; arrays, lists and nested classes are not serialised.

## Stage 9.4: Environment functions
Seven functions were appended to `NxHostApi` (append-only ABI): set/get weather, time of day, wind, lightning, etc. (see `ScriptABI.h`, `h_env_*`) and the C# `Environment` class (`Api.cs`, `Interop.cs`). Covered natively by `scripting_tests` (`testEnvironmentHost`); the C# side was never compiled (no .NET).

