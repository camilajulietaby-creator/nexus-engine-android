# Model import and AssetManager (Stage 4)

## Pipeline
```
file (.gltf/.glb/.obj) --importModel()--> ModelData (CPU) --AssetManager::update()--> GpuMesh + Material Instances + textures
          [loader thread: I/O, parsing, image decoding]          [main thread: RHI / TextureManager / MaterialLibrary]
ModelAsset --AssetManager::instantiate(scene)--> Scene entities (one per node) + Renderer drawables (one per primitive)
```
- `engine/assets/Model.h` - `ModelData`: meshes -> primitives (submeshes, one material each), materials, images, nodes,
  default-scene roots, skins, animations, bounds, warnings.
- `engine/assets/GltfImporter.*` - glTF 2.0 / GLB via vendored cgltf (`third_party/cgltf`, MIT).
- `engine/assets/ObjLoader.*` - OBJ/MTL (own parser). The Stage 2 single-mesh API (`loadObjFromString/File`) is kept
  and now merges the submeshes produced by the new importer.
- `engine/assets/AssetManager.*` - cache, async loading, lifetime, instancing.

## glTF 2.0 / GLB support
| Feature | Status |
|---|---|
| Containers | `.gltf` + external `.bin`, `data:` URI buffers, `.glb` (JSON + BIN chunks) |
| Accessors | all component types, `normalized`, `byteStride` (interleaved), sparse accessors, KHR_mesh_quantization |
| Primitives | TRIANGLES, TRIANGLE_STRIP, TRIANGLE_FAN (converted); POINTS/LINES skipped with a warning; missing `indices` generated |
| Attributes | POSITION, NORMAL (absent -> flat normals, as the spec requires), TANGENT (absent -> generated), TEXCOORD_0/1, JOINTS_0, WEIGHTS_0 |
| Nodes | names, hierarchy, TRS or matrix (matrix decomposed to TRS; shear reported), default scene roots, cycle detection |
| Materials | baseColor factor/texture, metallic/roughness factors + texture (G/B), normal (+scale), occlusion (+strength), emissive (+factor), alphaMode OPAQUE/MASK/BLEND + alphaCutoff, doubleSided, KHR_materials_emissive_strength, KHR_materials_unlit, KHR_materials_ior + KHR_materials_specular (-> Specular), KHR_texture_transform (offset/scale/texCoord) |
| Images | external files (relative URIs, percent-decoded), `data:` URIs, GLB buffer views; PNG/JPEG decoded by the engine, other formats via the platform decoder (iOS ImageIO) |
| Skins | joints, inverse bind matrices (identity when absent), skeleton root; joint indices validated against the skin |
| Animations | samplers (input times validated strictly increasing, outputs incl. normalized integer rotations, LINEAR/STEP/CUBICSPLINE), channels (translation/rotation/scale/weights) |
| Required extensions | only the supported ones above; anything else (Draco, meshopt, basisu, ...) fails the import with the extension name |

## OBJ/MTL support
`o`/`g` -> one node + mesh per group (a repeated group name appends to it), `usemtl` -> one primitive per material,
`v/vt/vn` with negative indices, n-gons (fan), `\` line continuation, smooth normals when a submesh has none, tangents.
MTL: `Kd`, `d`/`Tr` (-> BLEND), `Ke`, `Ns` (-> roughness = sqrt(2/(Ns+2))), PBR extension `Pr`, `Pm`, `map_Kd`,
`map_Bump`/`bump`/`norm` (`-bm` -> NormalStrength), `map_Ke`, `map_Pr`, `map_Pm`, options `-o`/`-s` (-> UV transform);
paths may contain spaces and backslashes. Missing MTL files / unknown materials are warnings (default material used).
OBJ `vt` origin is bottom-left and is flipped to the engine's top-left convention; glTF UVs are used as-is.

## Conventions
Right-handed, +Y up, metres, CCW front faces (glTF and the engine agree, no conversion). Tangent handedness: glTF stores
`B = cross(N,T)*w` pointing to texture "up" (-dP/dv); the engine defines `B = +dP/dv`, so imported `w` is negated
(verified against Khronos MultiUVTest, whose tangents were authored from TEXCOORD_1).

## Mapping onto the existing material system (no parallel system)
Every imported material is a Material Instance of the shared master `M_ImportedPBR`:
base colour/opacity, metallic, roughness, specular, emissive colour + intensity, normal strength, AO strength, mask clip,
blend mode, two-sided and switches. Texture usages: baseColor/emissive sRGB; normal; metallicRoughness (linear) in the
Metallic slot with the new `kSwitchMetalRoughGB` (G = roughness, B = metallic, AO from its own slot); if occlusion and
metallicRoughness are the same image -> `kSwitchPackedORM`. A texture on UV set 1 is bound with
`MaterialLibrary::setTexture(..., uvSet=1)`; the shader picks UV0/UV1 per slot (`MaterialGPU::uvSets`).
Primitives without material use a per-model default instance (glTF default: white, metallic 1, roughness 1).

## AssetManager
- `loadModel(path)` (blocking) / `loadModelAsync(path)` (returns at once) -> `ModelHandle` with +1 reference.
  Same canonical path -> same handle (cache hit). Failed loads keep a handle in `Failed` state with `error()`;
  requesting the path again retries.
- `update()` once per frame finalizes at most `maxFinalizePerUpdate` loads (GPU upload + materials). `waitFor()` /
  `waitIdle()` block for tools/tests. Without threads (`backgroundThread=false`) imports run inline and are still
  finalized by `update()`.
- `instantiate(handle, scene, parent)` creates one entity per node of the default scene (TRS from the file) and one
  drawable per primitive; returns `ModelInstance` (root, node entities, skinned proxies). `destroyInstance()` removes
  entities and drawables. Instances hold a model reference.
- `release()` + `collectGarbage()` unload unreferenced models: GPU meshes and Material Instances are freed; textures lose
  the materials' references and become cached/evictable entries of TextureManager (`TextureManager::collectGarbage()`).
- Textures from external files are keyed by canonical path, so two models using the same image share one GPU texture;
  embedded images are keyed by model path + image index.
- CPU vertex/index/image data is freed after upload unless `AssetManagerDesc::keepCpuGeometry` is set; hierarchy, skins,
  animations, material descriptions and bounds stay available in `ModelAsset::data`.

## Limitations (Stage 4)
- No KHR_draco_mesh_compression, EXT_meshopt_compression, KHR_texture_basisu, EXT_texture_webp (the file is rejected
  if they are required; a non-required one falls back to the uncompressed data / image when present).
- Morph targets, cameras, KHR_lights_punctual and vertex colours are not imported (warnings).
- Animation playback and skinning exist since Stage 7 (docs/ANIMATION.md); `World` objects without an `Animator` still draw skinned meshes in their bind pose.
- Only 4 joint influences are kept (JOINTS_1/WEIGHTS_1 are reduced to the 4 strongest, with a warning) and two UV sets.
- One UV transform per material: KHR_texture_transform rotation and differing per-texture transforms produce warnings.
- glTF sampler wrap/filter modes are recorded but the engine uses one repeat + trilinear/anisotropic sampler.
- Only the default scene is instantiated; nodes outside it are kept in `ModelData` only.
- Finalizing a load (vertex/index buffer creation, texture upload incl. CPU mip generation) runs on the main thread;
  very large models can cost a frame. Mip generation could move to the loader thread in a later stage.
- Material / texture parameters of an instance can be edited after loading, but edits are not written back to files.
