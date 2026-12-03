# NEXUS C# scripting (Stage 8)

**Status: every `.cs` / `.csproj` here was written against `engine/scripting/ScriptABI.h` but has NEVER BEEN COMPILED OR RUN.** The development sandbox has no .NET SDK or Mono,
so the first `dotnet build` on a real machine may need small fixes. What *is* verified is the engine side (C++): the ABI, the ScriptSystem, the host API, the editor
integration and the project tools, run against a **native C++ stand-in** for the managed runtime (`tests/native_managed_module.h`) — that stand-in is a test double, not C#.

| Path | What |
|---|---|
| `Nexus.Engine/` | The managed library: ABI interop (`Interop.cs`), `NativeEntry` (the exported `nx_managed_entry`), `ScriptRuntime` (instances, reflection, fields, dispatch, exception reporting), the user API (`GameObject`, `Transform`, `Time`, `Input`, `Physics`, `Character`, `Animator`, `Scene`, `Save`, `Debug`), `NexusBehaviour` |
| `Samples/` | `Rotator`, `PlayerController`, `Spawner` (+`Lifetime`), `TriggerZone` — same code as the examples in `docs/SCRIPTING.md` |
| `NexusPhysics.cs` | **Superseded** Stage 6 P/Invoke prototype (direct `nx_*` calls). Kept for reference; the scripting layer uses the function-pointer tables instead (no `DllImport`, which iOS NativeAOT static linking cannot resolve by library name). Not part of any project. |

Build (desktop): `dotnet build Nexus.Engine -c Release` then `dotnet build Samples -c Release`. In the editor: *Scripts → Build* runs `dotnet build Scripts/Game.csproj` and parses the compiler errors.
iOS: NativeAOT static library — see `docs/SCRIPTING.md` ("iOS"). Untested.
