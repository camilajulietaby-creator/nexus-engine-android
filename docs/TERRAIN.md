# Terrain (Stage 9.2)
Code: `engine/terrain/Terrain.*` (data, no renderer), `TerrainMesh.*` (chunk mesher), `TerrainSystem.*` (runtime: streaming, LOD, bake, queries, edits), `engine/world/Components9.h` (`Terrain` component), `editor/EditorTerrain.cpp`.
Tests: `tests/terrain_tests.cpp` (ctest `terrain`), `testTerrainHost`, `testTerrainEditor`.

## Data: `.nxterrain` asset
Binary, little endian, CRC-protected, written atomically. Holds the height field (float, resolution 9..2049 vertices per side, size in metres X/Z), up to 8 texture **layers** (name, texture path, colour, tile size, roughness, metallic) and the **splat map** (one 8-bit weight per layer per texel, 16..1024 texels per side, weights always sum to 255). Loading is hostile-input safe: wrong sizes, truncated files, NaN heights, bad CRC are rejected without touching the loaded terrain (mutation fuzz in the tests).
The `Terrain` component only stores settings: `asset`, `chunkCells` (16/32/64), `lodCount`, `bakeResolution`, `maxBuildsPerFrame`, `lodDistance`, `drawDistance`, `castShadows`. Scene format v6.
Authoring operations (`Terrain`): procedural generation (fBm / ridged noise, island falloff, thermal erosion), import 16-bit RAW / PNG / JPG heightmaps, export RAW16, resample, brushes (raise, lower, smooth, flatten, set height, noise), paint by brush, paint by rules (slope / height ranges), layer add / edit / remove, `raycast`, height / normal / slope queries.

## Rendering
* The terrain is split into **chunks** (`chunkCells` quads per side). Each chunk is a child entity with its own mesh and bounds, so the existing frustum culling applies. Normals come from the full-resolution field, so lighting is continuous across LODs; **skirts** hide cracks between neighbours with different LOD.
* **LOD**: stride 1<<lod per chunk by distance (`lodDistance`, doubling per level) with hysteresis. **Streaming**: chunks beyond `drawDistance` are released (15 % hysteresis); at most `maxBuildsPerFrame` chunks are built / re-baked per frame, nearest first.
* **Texturing**: per chunk the splat weights (and layer textures, tiled by `tileSize`) are **baked into one albedo texture** (`bakeResolution` px, default 64..256) used by an instance of an ordinary PBR material (roughness / metallic are the weighted layer values). Consequence: no terrain-specific shader exists, but texture detail is limited by `bakeResolution`; there is **no per-pixel splat blending, no detail normal maps and no triplanar mapping**. A real splat shader is pending (needs Metal verification).
* Editing a region marks only the touched chunks for rebuild / rebake. Unreferenced baked textures are garbage-collected immediately; the tests check that creating and destroying terrains leaves no buffers or textures on the device.

## Editor
Panel `terrain`; actions `terrain.create|generate|import|resample|brush|paint|layerAdd|layerSet|layerRemove|rules|save|reload` (x / z in world space). Brush strokes and paints are one undo step each (patch of the touched region); whole-terrain operations store a full snapshot (memory: 2 × terrain size per step). Edits are refused in Play mode. The data is saved with `terrain.save` into the component's `asset` path; the scene file only stores settings.
Navigation: the navmesh ground source is composed of physics colliders + terrain (`nav::CompositeGeometry`), so agents can walk over terrain without colliders; the test bakes a navmesh over a terrain-only scene.

## Scripting
`Terrain.Height / Normal / Raycast / Modify / Paint` (C ABI `terrain_*`, tested; C# wrapper uncompiled). Deformation made while playing changes the in-memory data and is **not** restored when Play stops (the scene snapshot does not contain terrain data); reload with `terrain.reload`.

## Measured (Debug g++, sandbox CPU, not an iPhone)
2049×2049 terrain: 16.3 MB in memory (heights + splat), generate with 4 octaves 589 ms, serialize + parse 449 ms. Raycast: about 3 µs per ray.

## Not done / not verified
**No physics collider for the terrain** (rigid bodies and the character controller do not collide with it; only navigation and the raycast API see it). **No vegetation, no water** (separate subetapas). No holes, no multi-terrain stitching of LODs between separate terrain objects, no streaming from disk per chunk (the whole `.nxterrain` is loaded), no GPU splat shader. Everything Metal / iOS is unverified; terrain adds no new Metal code (it uses the existing PBR path) but has never run on a device.

## Stage 9.4 additions
- **Physics collider**: `TerrainSystem::collisionMesh` / `colliderVersion` / `bindPhysics(ScenePhysics&)`; `ScenePhysics` pulls the terrain mesh (hooks `terrainVersion` / `terrainMesh`) so rigid bodies and the character controller collide with it. Editor action `terrain.collider`. Tested in `terrain_tests` (`testPhysicsCollider`).
- Splat blending is still the existing baked texture path (no per-pixel splat shader).


## Stage 9.5: per-pixel splat shader
`TerrainSystem::splatShader` (default off): with 1..4 layers every chunk gets an RGBA weights texture (`bakeResolution`, linear) and the four layer albedo textures bound to the Normal / Metallic / Roughness / AO slots of a `kSwitchSplat` material; the fragment shader blends them by world XZ. One tile size (layer 0's), no per-layer tint when a texture is present, scalar roughness / metallic averaged per chunk, no normal maps, no height blending. More than 4 layers falls back to the baked path. Metal code UNVERIFIED; the CPU side is tested (`testSplatShader`).

