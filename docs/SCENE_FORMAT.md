# Scene format `nexus-scene` v3 (v1 and v2 files still load) and material format `nexus-material` v1
Both are JSON (RFC 8259, UTF-8, a BOM is tolerated on read). Writer: `engine/world/SceneFile.cpp`, `engine/world/MaterialAsset.cpp`.
Files are written atomically (temp file + rename) so a crash never leaves a half-written scene.

## Scene (`Scenes/*.nxscene`)
```json
{
  "format": "nexus-scene", "version": 4, "minReaderVersion": 1, "name": "Main",
  "settings": { "sky": {...}, "fog": {...}, "exposureCompensation": 0,
    "physics": { "gravity": [0,-9.81,0], "fixedTimestep": 0.016667, "maxStepsPerFrame": 8,
                 "layerNames": ["Default","",...32 entries], "layerMatrix": [4294967295,...32 entries] } },
  "nextObjectId": 12, "activeCamera": 7,
  "objects": [
    { "id": 3, "name": "Crate", "parent": 0, "visible": true, "locked": false,
      "transform": { "position": [0,1,0], "rotation": [0,0,0,1], "scale": [1,1,1] },
      "components": {
        "MeshRenderer": { "primitive": "cube", "material": "Assets/Materials/Wood.nxmat", "castShadows": true },
        "Model": { "path": "Assets/Models/robot/robot.glb", "materialOverrides": { "0": "Assets/Materials/Metal.nxmat" } },
        "Light": {...}, "Camera": {...}, "ReflectionProbe": {...},
        "Rigidbody": { "mass": 1, "useGravity": true, "kinematic": false, "drag": 0, "angularDrag": 0.05, "continuous": false, "allowSleep": true,
                       "freezePositionX": false, ..., "freezeRotationZ": false, "linearVelocity": [0,0,0], "angularVelocity": [0,0,0] },
        "Collider": { "shape": "box", "center": [0,0,0], "rotation": [0,0,0], "size": [1,1,1], "radius": 0.5, "height": 2, "mesh": "", "isTrigger": false,
                      "layer": 0, "friction": 0.5, "bounce": 0 } } } ],
  "editor": { "camera": {...} }
}
```
* `id`: persistent, unique, never reused (`nextObjectId` is saved so ids stay unique after deletes). `parent`: 0 = root. Children order = array order.
* `transform`: local TRS, rotation = quaternion `[x,y,z,w]`. `visible` / `locked` are per object (effective state inherits from ancestors).
* Components are keyed by name; properties come from the schema registry in `engine/world/World.cpp` (single source for file, inspector and undo).
  `MeshRenderer` and `Model` are mutually exclusive. Unknown components are preserved and written back unchanged.
* All paths are project-relative with `/` separators (`Assets/...`).

### Version history
* **v7 (Stage 9.3)**: components `Vegetation` (kind, seed, areaX/areaZ, density, maxInstances, scale range, slope / height / terrain-layer rules, colours, drawDistance, lodDistance, maxVisible, castShadows, windStrength; see docs/VEGETATION.md) and `Water` (size, grid, 3 waves, colours, depth / opacity, foam, bake resolution, animation; see docs/WATER.md). `minReaderVersion` stays 1; v1-v6 files load unchanged.
* **v6 (Stage 9.2)**: components `ParticleEmitter` (see docs/PARTICLES.md; ~40 properties) and `Terrain` (`asset`, `chunkCells`, `lodCount`, `bakeResolution`, `maxBuildsPerFrame`, `lodDistance`, `drawDistance`, `castShadows`; the height / splat data lives in the `.nxterrain` asset, not in the scene). `minReaderVersion` stays 1; v1-v5 files load unchanged.
* **v5 (Stage 9.1)**: components `NavAgent` (speed, acceleration, angularSpeed, stoppingDistance, autoRepath, faceMovement, snapToGround), `NavObstacle` (size, enabled), `AudioSource` (clip, volume, pitch, minDistance, maxDistance, loop, playOnStart, spatial, mute, rolloff linear|inverse|logarithmic), `AudioListener` (volume). `minReaderVersion` stays 1; v1-v4 files load unchanged.
* **v4 (Stage 8)**: component `Scripts` (see docs/SCRIPTING.md): `list` = ordered array of `{"class": "Rotator", "enabled": true, "fields": {"speed": 180, ...}}` (max 32 per object; class = C# class name without spaces / quotes; fields = JSON object validated by the script system against the compiled class). `minReaderVersion` stays 1: an older reader keeps the component as unknown data and writes it back unchanged. v1-v3 files load unchanged.
* **v3 (Stage 7)**: component `Animator` (see docs/ANIMATION.md): `controller` (path of a `.nxcontroller`, empty = direct playback), `clip`, `speed`, `startTime`, `playOnStart`, `loop`, `rootMotion` (`none`/`transform`/`character`), `cullInvisible`, `gpuSkinning`. `minReaderVersion` stays 1: an older reader keeps it as an unknown component and writes it back unchanged. v1/v2 files load unchanged.
* **v2 (Stage 6)**: components `Rigidbody` and `Collider` (see docs/PHYSICS.md) and `settings.physics`. `minReaderVersion` stays 1: a v1 reader keeps the two components as unknown components (preserved on save) and ignores `settings.physics`.
  A v2 reader loads v1 files unchanged (`settings.physics` absent -> gravity (0,-9.81,0), time step 1/60, 8 steps/frame, layer 0 named "Default", all layers collide).
* **v1 (Stage 5)**: first version.

`settings.physics` rules: `gravity` components must be finite and below 1e4 in magnitude, `fixedTimestep` in [0.001, 0.1], `maxStepsPerFrame` in [1, 64]; `layerNames` are truncated to 48 characters;
`layerMatrix` must hold 32 integers in [0, 2^32-1] (it is symmetrised on load: two layers collide only if both entries say so). Invalid values keep the defaults (the file still loads). A `Collider.layer` outside 0..31 is clamped.

### Versioning rules
* Writers always write `version = kSceneFormatVersion` and `minReaderVersion` = oldest reader that can interpret the file.
* A reader loads a file with a **newer** `version` and emits a warning, unless `minReaderVersion` is greater than what it supports (then it refuses, the open scene is untouched).
* A wrong `format`, malformed JSON, duplicate ids, non-finite numbers or invalid transforms are rejected. Validation happens **before** anything is committed: a failed load leaves the current scene intact.
* Lenient cases (loaded with a warning): parent id that does not exist → object becomes a root; unknown component kept; out-of-range values clamped; missing optional fields get schema defaults.
* Adding a field in a future version: bump `version`; bump `minReaderVersion` only when old readers would misinterpret the file.

### Missing resources
Models, materials and textures that do not exist are **not** an error: the object stays in the scene (nothing is drawn for a model that cannot load; it remains selectable in the hierarchy),
the path is kept so saving does not lose it, and the resource is listed in the Assets panel (`missing`) and in the Console. Fixing the file and reloading resolves it.

## Material (`Assets/Materials/*.nxmat`)
```json
{ "format": "nexus-material", "version": 1, "name": "Wood",
  "parameters": { "baseColor": [r,g,b], "opacity": 1, "metallic": 0, "roughness": .5, "specular": .5,
                  "emissiveColor": [0,0,0], "emissiveIntensity": 0, "normalStrength": 1, "aoStrength": 1, "alphaCutoff": .5,
                  "uvTiling": [1,1], "uvOffset": [0,0] },
  "textures": { "<slot>": "Assets/Textures/wood.png" }, "blend": "opaque|masked|translucent", "twoSided": false }
```
Colours are stored in sRGB (what colour pickers show) and converted to linear when applied. Values are clamped on load. At runtime every `.nxmat` becomes
an instance (`nxmat:<path>`) of the master material `M_EditorPBR`, so the existing material system (Stage 3.1) is reused unchanged.

## Stage 9.4
Scene stays at **v8**: the `Environment` and `Buoyancy` components and `ParticleEmitter.gpu` are optional properties and need no version bump.

