# Vegetation (Stage 9.3)
Code: `engine/vegetation/VegetationMesh.*` (procedural meshes), `VegetationSystem.*` (scatter, pooling, LOD, culling, wind), component `Vegetation` in `engine/world/Components9.h` (scene v7), `editor/EditorNature.cpp`. Tests: `tests/vegetation_tests.cpp` (ctest `vegetation`), `testNatureHost`, `testNatureEditor`.

## Model
One object with a `Vegetation` component = one **layer** (one species). Kinds (procedural, no asset files): `conifer`, `broadleaf`, `bush`, `grass`, `flower`; each has 1-2 parts (trunk / foliage) and **two LOD meshes** per part. Imported models as vegetation are NOT supported yet.
* **Scatter** (deterministic from `seed`): jittered grid over a world-space rectangle (`areaX` x `areaZ`, centred on the object, axis aligned; object rotation / scale ignored). Candidate count = min(`density` per 100 m², `maxInstances`); rejected by clumping noise (`clumping`), slope (`maxSlope`), world height range, and an optional terrain splat layer (`terrainLayer`, `layerMinWeight`). So `density` is an upper bound before the rules. Random yaw, scale in [`minScale`,`maxScale`], optional alignment to the ground normal (`alignToNormal`), 4 colour variants between `colorA` and `colorB`.
* **Terrain integration**: ground height / normal / layer weights come from any Terrain object under each point (`GroundSampler`); with no terrain the object's Y is used. Editing a terrain re-scatters after a 0.3 s settle delay (the same debounce applies to Inspector edits).
* **Visible set** (per frame): instances inside `drawDistance` and a conservative view cone, nearest first, capped at `maxVisible` (per colour variant). They are mapped to pooled entities; moving the camera only re-assigns slots. LOD 1 meshes are used beyond `lodDistance`. Culling beyond the cone is done by the layer; the Renderer frustum-culls the rest.
* **GPU instancing**: pooled entities share meshes and materials, so the Renderer's existing instancing draws each (mesh, material) pair in one instanced call. In the test, 1594 visible drawables are drawn with 34 draw calls. There is **no vertex-shader wind and no custom vegetation shader**: nothing new in Metal.
* **Wind**: global `VegetationSettings` (direction, strength, speed, distance; scripts: `Vegetation.SetWind`) times the layer's `windStrength` times a per-kind flexibility (grass 1, flower .8, bush .25, trees .05-.07). It is a CPU whole-plant sway (rotation about the base) applied to the nearest `maxWindInstances` (700) within `windDistance` (45 m). It is not per-vertex bending.

## Editor / scripting
Panel `vegetation`; actions `vegetation.add` (kind + kind defaults, one undo step) and `vegetation.wind`; everything else is Inspector properties (undo, scene file, play snapshot via the schema). C#: `Vegetation.SetWind`, `Vegetation.InstanceCount` (C ABI `wind_set`, `vegetation_count` tested; C# uncompiled).

## Measured (Debug g++, sandbox CPU, NOT an iPhone)
Scatter of 200 000 instances: 84 ms (done once, cached). Per-frame update with ~800 active instances and a moving camera: 1.6 ms. Release / ARM64 numbers are unknown. Memory: about 48 bytes per scattered instance plus ~(parts x 2) drawables per visible slot.

## Limits / not done
No collision (physics ignores vegetation), no shadows by default (`castShadows` per layer), no billboard impostors for distant trees (LOD 1 is a low-poly mesh), no per-vertex wind / no GPU wind, no imported meshes or textured foliage (flat colours only), no painting tool (use `terrainLayer` + splat painting), no streaming of instance data (whole layer scatter lives in memory), no interaction with weather yet (the global wind is set by hand or script; Stage 9.4 is meant to drive it).

## Stage 9.4 additions
- `gpuWind` (settings): the CPU wind animation is turned off and instances carry a vertex-shader wind flag (`InstanceGPU.meta[3]` bit 1, amount in bits 16..23); `Renderer.settings.wind` feeds the frame uniforms. The sway is done by `nxWindOffset` in `Shaders.metal` (UNVERIFIED on a device); the plumbing is tested (`testGpuWind`). Skinned meshes do not get GPU wind. The shadow vertex function does not sway yet.
- `distanceScale` / `countScale` are driven by the performance governor.
- NOT done: impostors, trunk colliders, vegetation physics.


## Stage 9.5 additions
- **Trunk colliders**: `VegetationSystem::trunksNear` (spatial-grid lookup of tree trunks: Conifer / Broadleaf) + `VegetationPhysics` (pool of static capsule bodies around a focus point, 24 m by default, hysteresis, hard cap 256, created / destroyed as the focus moves). The editor creates it on Play around the camera. Bushes, grass and flowers have no collision. Tested (`testTrunkColliders`).
- **Impostors**: trees and bushes get a third LOD = two crossed quads with a procedurally baked silhouette texture (alpha-masked, `buildImpostorMesh` / `buildImpostorImage`), used beyond `lodDistance x impostorDistance` (1.6 by default) when `settings.impostors` is on. Not baked from the real mesh from several angles (no octahedral / view-dependent atlas): it is a stylised silhouette, tinted by the layer colours. Never casts shadows. Tested (`testImpostors`, stat `impostorsDrawn`).
- Still not done: GPU wind on shadows and on skinned meshes.

