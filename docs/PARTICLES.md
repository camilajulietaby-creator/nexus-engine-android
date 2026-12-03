# Particles (Stage 9.2)
Code: `engine/particles/ParticleSim.*` (one emitter, CPU), `ParticleSystem.*` (all emitters of a World), `engine/world/Components9.h` (`ParticleEmitter` component), `engine/render/Renderer.*` (`submitParticles`), `platform/ios/App/Particles.metal`.
Tests: `tests/particle_tests.cpp` (ctest `particles`), `testParticlesHost` (scripting), `testParticlesEditor` (editor).

## What it is (and is not)
* **Simulation runs on the CPU** (structure-of-arrays, fixed capacity per emitter). **Drawing is GPU-instanced**: one storage buffer of `ParticleInstanceGPU` (48 B), 6 vertices per instance, one draw per (texture, blend) batch, premultiplied alpha or additive, inside the HDR lighting pass after translucent surfaces (depth-tested, no depth write, MRT-safe).
* **GPU compute simulation is NOT implemented**: the RHI has no compute encoder yet. The stage-9 spec asks for GPU particles; what exists is GPU rendering of CPU-simulated particles. Adding compute means extending `IRenderDevice` + a Metal kernel (pending, unverified territory).
* Metal shader `Particles.metal` (`vs_particle` / `fs_particle`) was never compiled (no macOS here). The mock device validates the draw calls, formats, offsets and instance ranges.

## Component `ParticleEmitter` (scene v6)
texture + sprite sheet (`sheetCols/Rows/Fps`), `blend` (alpha|additive), `space` (world|local), emission shape (point, sphere, box, cone, disc) with `shapeSize`/`coneAngle`, `maxParticles` (1..), `rate` (clamped 0..5000/s), `burstCount`, `duration`, `loop`, `playOnStart`, `prewarm`, `autoDestroy`, life / speed / size / rotation ranges, `gravity` (scale), `drag`, `turbulence`, `force`, colour + alpha over life, `fadeIn`, `intensity`, `seed` (deterministic). All properties are in the schema (Inspector, undo, scene file, play snapshot). Invalid values are clamped, NaN is rejected.
Presets: `fire smoke explosion sparks magic rain dust` (`particles::makePreset`, editor action `particles.preset`, script `Particles.ApplyPreset`).

## System budgets (`ParticleSystemSettings`)
Global cap `maxTotalParticles` (10000 by default; spawns beyond it are counted as `refused`), distance LOD (`lodStart` 40 m → `lodEnd` 120 m reduces emission down to `lodMinEmission`), `simDistance` (emitters farther away are frozen, not simulated), frustum culling of each emitter by its live bounds, back-to-front sorting of alpha emitters, `timeScale`, `allowAutoDestroy` (Play mode only; preview never deletes objects). Per-frame `ParticleStats`: emitters, simulated, frozen, culled, drawn, alive, spawned, refused, batches, updateMs.

## Using it
* Editor: panel `particles`; actions `particles.preset|preview|play|stop|burst|settings`. Preview runs emitters in edit mode.
* Play mode frame order: `scripts.update → nav.update → animation → physics → audio.update → particles.update → scripts.endFrame → world.sync → render`.
* C#: `Particles.Play/Pause/Stop/Restart/Burst/IsPlaying/AliveCount/ApplyPreset` (C# uncompiled; the C ABI is tested).

## Measured (Debug build, g++, this sandbox's CPU — NOT an iPhone, no GPU cost measured)
10 000 particles with turbulence: simulate 7.1 ms, build + sort 3.7 ms per frame. That is too slow for 120 Hz on a phone in Debug; Release numbers and ARM64 numbers are unknown. The default 10 000 cap is a safety limit, not a performance claim. `render()` with 20 000 particles: 0.18 ms CPU on the mock device.

## Limits
No compute simulation, no particle collision with physics or terrain, no trails / ribbons / mesh particles, no soft particles (needs depth sampling in the lighting pass), no lighting of particles, sorting is per emitter (not per particle across emitters), sprite sheets are a single row-major grid.

## Stage 9.4: GPU particles
`ParticleEmitterC.gpu` runs the simulation in a compute kernel (`GpuParticleKernel.h` is the reference; `Particles.metal` `cs_particles` is the Metal port, UNVERIFIED). The RHI got a compute API (`DeviceCaps.compute`, default no-ops); `MockDevice` validates it and executes the reference kernel on the CPU, which is what `particle_tests` checks (`testGpuKernel`, `testGpuSystem`). Stats: `gpuEmitters`, `gpuCapacity`. `emissionScale` is driven by the governor.

