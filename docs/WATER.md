# Water (Stage 9.3)
Code: `engine/water/WaterSurface.h` (wave math), `WaterSystem.*`, component `Water` in `engine/world/Components9.h` (scene v7), `editor/EditorNature.cpp`. Tests: `tests/water_tests.cpp` (ctest `water`), `testNatureHost`, `testNatureEditor`.

## Model
One `Water` component = one rectangular body (`sizeX` x `sizeZ`, axis aligned in world space, centred on the object, surface at the object's world Y; rotation / scale ignored). Editable in the Inspector: size, grid cells (4..200), up to **3 Gerstner waves** (amplitude, wavelength, direction, speed) + choppiness, shallow / deep / foam colours, depth for full deep colour, shallow / deep opacity, roughness, specular, shore foam width and amount, colour-texture resolution, animate on/off, animation distance, shadows.
* **Waves**: Gerstner displacement on a vertex grid, evaluated on the CPU every frame and uploaded to a Renderer *dynamic mesh*; normals are analytic; the drawable's bounds follow the real vertex extents. Phase uses world coordinates, so neighbouring bodies line up.
* **Depth colour, transparency and shore foam** are **baked** (not per-pixel): a `bakeResolution` texture maps depth (water level minus the terrain below, via `GroundSampler`) to colour and opacity, and adds foam where depth < `foamWidth` with a noise breakup. Land above the water level is fully transparent. The texture is re-baked 0.3 s after a terrain edit or a settings change; without terrain everything is "deep". The material is an ordinary translucent PBR material, so reflections come from the renderer's existing sky / probe / SSR path.
* **Mobile alternatives**: grid size and bake size per body; waves freeze beyond `animDistance` (no CPU / upload cost); `animate=false` gives a static surface; foam and depth are free at runtime because they are baked.
* **Queries**: `surfaceHeight` (wave height at the pose that was drawn, iterating the Gerstner horizontal displacement), `surfaceAny`, `depthAt` / `underwater`, `terrainDepth`. Scripts: `Water.Height`, `Water.Depth`, `Water.IsUnderwater` (C ABI `water_height`, `water_depth` tested; C# uncompiled). Use them to float objects or switch to swimming.

## Measured (Debug g++, sandbox CPU, NOT an iPhone)
200 x 200 grid (40 401 vertices, 3 waves): 4.2 ms per frame on the CPU. The default 48-cell grid is far cheaper. GPU cost was never measured.

## Not done (the stage-9 spec asks for some of these)
**(Superseded by the 9.4 / 9.5 sections below: water has a Metal shader branch, planar reflection and refraction; all of it UNVERIFIED on a device.)** Original list: no animated foam texture or wave-crest foam, no per-pixel depth fade, no caustics, no underwater post effect / fog, no flow maps, no buoyancy physics** (queries only; a floating script is up to the game), no rivers / non-rectangular shapes, no waves interacting with objects. The wave simulation runs on the CPU, not on the GPU.

## Stage 9.4 additions
- **Buoyancy** (`engine/water/BuoyancySystem`, component `Buoyancy`): a rigid body with the component gets an Archimedes force at `samples` points per axis (submerged fraction against the wave height of the active `Water`), plus linear / angular drag. Attach it with `BuoyancySystem::attach(ScenePhysics&)` (the editor does it on Play). Tested on the CPU physics (`water_tests`): a light plank floats and settles, a dense body sinks. A cube with density 0.5 is unstable by physics, use a plank or raise `angularDrag`.
- **Water material flag** `kSwitchWater` / `kGpuWater`: set on the water material; the Metal fragment code (`Shaders.metal`, `kWater`) adds scrolling ripple normals, low roughness and a Fresnel opacity / reflectivity term. The flag is tested on Linux; **the Metal code is UNVERIFIED (never compiled)**.
- Still NOT done: planar reflection, refraction, caustics, flow maps.


## Stage 9.5 additions
- **Planar reflection** (`Renderer::renderPlanarReflection`): when a water material is visible and the camera is above the plane, the opaque scene + sky are drawn from the camera mirrored about `settings.water.reflectionHeight` into a half-resolution HDR target (`PlanarReflection`); geometry entirely below the plane is skipped. No oblique clip plane (parts of objects crossing the plane are reflected whole).
- **Refraction**: the Lighting pass is split in two (`Lighting` + `LightingWater`) with `IRenderDevice::copyTexture` of the opaque scene in between; the water shader samples that copy with ripple distortion.
- `WaterSystem::reflections / refraction / reflectionScale` drive it (reflection on Medium+ quality, refraction on High+). New frame uniform `waterParams`, texture slots 12 and 13.
- The Metal side (`copyTexture`, `kWater` branch of `shadeSurface`) is UNVERIFIED; the pass structure is covered by `water_tests` on the validating mock device. No caustics, no flow maps, no depth-based foam, no underwater effect.

