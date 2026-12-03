# Performance (Stage 10)

Stage 10 is delivered in two sub-stages, both now complete on the host. **10.1**: profiling, frame pacing, JobSystem, math kernels, first renderer CPU optimizations and the benchmark harness. **10.2** (section at the end): visibility, LOD, memory, texture compression/streaming, profiles, AA, benchmark scenes. (10.1 detail follows): profiling, frame pacing, JobSystem, math kernels, first renderer CPU optimizations and the benchmark harness.
Everything below was measured on the **development sandbox: x86-64 Xeon @ 2.1 GHz, 2 shared vCPUs, g++ Release, no GPU, no iPhone.** Nothing here says anything about FPS on an iPhone.

## What was added
| Piece | Where | Notes |
|---|---|---|
| CPU zones | `engine/core/Profiler.h` | `NX_ZONE("name")` / `PhaseTimer`; lock-free atomics, one relaxed load when disabled. The Renderer is instrumented (`render.cull`, `render.batches`, `render.lighting` ...). |
| Frame statistics | `FrameStats` | rolling window: average / minimum FPS, 1 % low, p50 / p95 / p99, hitches (> 2x median), frames over budget. |
| Frame pacing | `engine/core/FrameClock.h` | sanitises raw dt (NaN / negative / pauses clamped), 5-frame median + exponential blend, snaps to whole display periods, exact accumulated time kept; `clampTarget` never returns a rate the display does not report (120 only on >= 120 Hz). Physics keeps its fixed-step accumulator with interpolation (Stage 6). |
| JobSystem | `engine/core/JobSystem.*` | same API. One Task per `parallelFor`, workers + the caller claim chunks from an atomic counter (dynamic balancing), no per-chunk allocation, nested calls cannot deadlock, only needed workers are woken. |
| Math | `engine/core/SimdMath.h`, `Math.h` | `Mat4 * Mat4` through NEON (AArch64) / SSE2 (host) / scalar kernels; `AABB::transformed` in centre-extent form; `Mat4::normalMatrix()` by cofactors (no general 4x4 inverse per instance). |
| Renderer | `Renderer.cpp` | per-instance normal matrix by cofactors; shadow-caster keys / material lookups computed once instead of once per cascade. |
| Benchmarks | `tools/bench/nexus_bench.cpp` | `nexus_bench [--json] [--quick] [filter]`, Release build; results in `tools/bench/results/`. |
| iOS / editor | `NXEngine.mm`, panel `profiler`, action `profiler.configure` | stable dt, FPS statistics and CPU zones; **iOS side UNVERIFIED (never compiled)**. |

## Measured before -> after (best of N, ms or ns as listed)
| Benchmark | Before | After | Note |
|---|---|---|---|
| `jobs_small_calls` (4096 floats, 8 chunks) | 28.3 us/call | 2.5 us/call | caller helps, no per-chunk std::function / lock |
| `jobs_uneven` (64 chunks, 1 in 8 is 20x heavier) | 118 ms | 52 ms | dynamic scheduling |
| `jobs_large` (1M sqrt) | 1.34 ms | 0.67 ms | 2 lanes instead of 1 worker + a sleeping caller |
| `render_cpu_20000_jobs` (CPU path vs MockDevice) | 4.0 ms | 1.9 ms | |
| `render_cpu_100000_serial` | 31.3 ms | 13-20 ms | big run-to-run spread |
| `render_cpu_100000_jobs` | 21.7 ms | 10-11 ms | |
| `mat4_mul` / `transform_point` / `inverse` | 3.8 / 2.0 / 59 ns | 2.8 / 1.3 / 38 ns | **NOT reliable**: `transform_point` and `inverse` were not changed and still moved 1.5x, which is the noise level of this shared VM |

Honest reading: the JobSystem and the renderer numbers are large enough, and have an algorithmic explanation, to be believed (fewer allocations and locks; one 4x4 inverse less per visible instance; shadow keys computed once). The pure math micro-benchmarks are inside the machine's noise and prove nothing either way; the NEON kernel in particular **could not be executed** here (it was compiled for `arm64-apple-ios16.0` and `aarch64-linux-gnu` with clang and the emitted code checked to contain 4 `fmul` + 12 `fmla`; the SSE2 kernel is what the tests run). `render_*` is CPU time against a mock device with a synthetic scene of unit cubes (about 27 % visible): it excludes the GPU, the driver and Metal command encoding.

## What needs real hardware (not measured, not claimed)
FPS, GPU frame time, power / thermal behaviour, memory pressure, Metal shader cost, NEON speed-up, ProMotion pacing. Use the `profilerText` of `NXEngine` on a device and the benchmark JSON format above.

## Stage 10.2 (host-verified; GPU / iPhone parts UNVERIFIED)
| Area | Where | What it does / limits |
|---|---|---|
| BVH frustum culling | `render/Visibility.*`, `visibility.bvh` | median-split BVH with plane-mask early accept, refit for moving objects, used from `bvhMinDrawables` (1024). Equals the linear test exactly (property test). Gain is scene dependent (below). |
| Software occlusion | `OcclusionCuller`, `visibility.occlusion` (off by default) | conservative CPU depth buffer from opt-in **box-like** occluders (`Drawable::occluder`). Never culls anything touching the near plane. Property-tested against the real occluder box. |
| Small-object cull | `visibility.smallObjectPixels` | drops objects below N pixels. |
| Auto LOD | `LodGroup` component, `AssetManager` `autoLod`, `render/Renderer` | `engine/assets/MeshOptimizer`: weld, Tipsify vertex cache (ACMR 2.96 -> 0.64 on the test mesh), fetch order, clustering simplification -> LOD chain. Screen-size or distance switching with hysteresis, dithered cross-fade (ghost drawable, depth-write variant), shadow-LOD proxy, cull size, per-object override/bias, Inspector component `LodGroup`. Vegetation / terrain keep their own LOD and follow the governor `distanceScale`. |
| Memory | `core/Pool.h`, `core/MemoryBudget.*` | pool allocators (double-free / foreign pointer rejected, trim), per-category budgets from device RAM (45 % clamped 256 MB-3 GB, capped by OS availability), pressure levels, `Renderer::trimMemory`, safe release. |
| Textures | `assets/TextureCodec.*`, `render/TextureManager.*` | mip streaming (start low, upgrade by on-screen texel density, upload budget per frame), ETC2 encoder (individual / differential modes only, ~8x smaller, PSNR ~35 dB on gradients), KTX1 / `.astc` loaders with PNG fallback when the device or decoder lacks the format. **ASTC is load-only** (no encoder, no CPU decoder). ETC2 T/H/planar blocks are reported bad by the decoder. |
| Profiles / thermal | `render/PerformanceGovernor.*` | Balanced / Quality / Performance (`setProfile`), `QualityPlan::lodBias`, smooth gliding of continuous values (no abrupt jumps: max step per frame is tested), thermal state and Low Power Mode still cap every profile. |
| AA / upscaling | `RenderSettings::antiAliasing/aaQuality/renderScale/dynamicResolution` | FXAA (Low/Medium/High presets), render scale + dynamic resolution (bilinear upscale in the final pass). **MSAA, TAA and FSR-style upscalers are NOT implemented.** |
| Editor | panel `optimization`; actions `render.optimize`, `performance.profile` | live read-out and switches (all values clamped / validated). |
| iOS | `NXEngine.mm`, `AppDelegate.swift` | `configureMemory(physicalMemory, os_proc_available_memory)`, `didReceiveMemoryWarning` -> `trimMemory`, proactive trim under 150 MB headroom, `setQualityProfile:`. **Never compiled on a Mac.** |

### Benchmark scenes (host CPU render path vs MockDevice, Release, `nexus_bench scene_`)
Camera outside the scene, 1170x2532, shadows on. `tools/bench/results/stage10_2_scenes.json`. Sandbox = 2 shared vCPUs, differences below ~15 % are noise.
| Scene (objects) | Config | CPU ms/frame avg | draw calls | triangles submitted | objects drawn |
|---|---|---|---|---|---|
| light (500) | baseline / +bvh / +lod / +occ | 0.043 / 0.052 / 0.054 / 0.055 | 18 / 18 / 22 / 22 | 144 000 / 144 000 / 16 514 / 16 514 | 150 |
| medium (5 000 + 4 walls) | baseline / +bvh / +lod / +occ | 0.457 / 0.402 / 0.510 / 0.469 | 23 / 23 / 31 / 31 | 1.34 M / 1.34 M / 134 k / 9 k | 1392 / 1392 / 1392 / 61 |
| heavy (60 000 + 8 walls) | baseline / +bvh / +lod / +occ | 11.5 / 10.4 / 11.1 / 11.7 | 24 / 24 / 36 / 36 | 15.4 M / 15.4 M / 1.52 M / 12 k | 16 070 / 16 070 / 16 070 / 54 |

Honest reading: **LOD cuts submitted triangles about 9-10x** and occlusion (here a deliberately ideal wall right in front of the camera, best case) removes almost everything behind it; these are *GPU-side* savings that a CPU benchmark cannot time. The CPU cost is flat to slightly higher (extra LOD / occlusion work, ghost drawables) and the BVH gain is small and within noise at these sizes. The governor update costs ~19 ns per frame. Whether the triangle reduction becomes FPS on an iPhone is **not measured**.

### Needs real hardware (not measured, not claimed)
GPU frame time, FPS, power / thermal behaviour, jetsam / memory pressure, Metal shader cost (cross-fade dither, ETC2 / ASTC pixel format mapping are unverified), NEON speed-up, ProMotion pacing, real ETC2 / ASTC decode correctness (bit layouts written from the spec, never run on a GPU).

### Known limits
Occlusion needs box-like occluders and is off by default; auto LOD of models is opt-in (`AssetManagerDesc::autoLod`, on in the iOS editor bridge); streaming and compression are off by default; no MSAA / TAA; ASTC cannot be produced or CPU-decoded here.
