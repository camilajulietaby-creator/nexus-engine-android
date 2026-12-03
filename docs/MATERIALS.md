# Materials & textures (Stage 3.1)

## Model
- **Material** (`MaterialLibrary::createMaterial`): blend mode (Opaque / Masked / Translucent), two-sided, shading
  switches (`kSwitchPackedORM`, `kSwitchNormalGreenDown`, `kSwitchUnlit`) and default values of every parameter.
- **Material Instance** (`createInstance(name, parent)`): parent may be a material or another instance. Overrides any
  parameter, texture, blend mode, two-sided or switches; everything else is inherited live (editing a parent updates
  all descendants). `clearOverride` falls back to the parent.
- Names are unique (`find(name)` = material cache). Handles are generational: stale handles never alias.

## Parameters (`materialParameters()`)
| Name | Type | Range | Default |
|---|---|---|---|
| BaseColor | vec3 (linear) | 0..1 | 1,1,1 |
| Opacity | scalar | 0..1 | 1 |
| EmissiveColor | vec3 | 0.. | 1,1,1 |
| EmissiveIntensity | scalar | 0.. | 0 |
| Metallic | scalar | 0..1 | 0 |
| Roughness | scalar (perceptual) | 0..1 (shader clamps to 0.045) | 0.5 |
| Specular | scalar | 0..1, F0 = 0.08*Specular | 0.5 |
| NormalStrength | scalar | 0..8 | 1 |
| AOStrength | scalar | 0..1 | 1 |
| OpacityMaskClip | scalar | 0..1 | 0.333 |
| UVTiling / UVOffset | vec2 | | 1,1 / 0,0 |
Texture values multiply the parameter (UE convention). `setColorSRGB` converts sRGB picker colours to linear.

## Texture slots (`TextureSlot`, = `[[texture(n)]]`)
0 BaseColor (sRGB, alpha = opacity) · 1 Normal (tangent space, OpenGL +Y up by default) · 2 Metallic (R) or packed ORM
(R=AO, G=Roughness, B=Metallic) · 3 Roughness (R) · 4 AmbientOcclusion (R) · 5 Emissive (sRGB). Slot 6 is the
renderer's DFG LUT. Unset slots bind 1x1 defaults (white, flat normal).
Stage 4: each slot can sample UV set 0 or 1 (`setTexture(h, slot, tex, uvSet)`, packed in `MaterialGPU::uvSets`), and
`kSwitchMetalRoughGB` reads a glTF metallicRoughness texture (G = roughness, B = metallic) from the Metallic slot while
AO keeps its own slot. `nx::Vertex` is now 56 bytes (second UV set at offset 48).

## TextureManager
PNG (all colour types/bit depths, palette+tRNS, Adam7) and baseline JPEG are decoded by built-in code; anything else
(progressive JPEG, HEIC, ...) goes to the registered platform decoder (iOS: ImageIO). Mips are generated on the CPU:
sRGB textures averaged in linear light, normal maps renormalised. De-duplicated by (path, usage), reference counted,
unreferenced textures stay cached and are evicted LRU-first over the budget (`setBudget`). `setMaxDimension` drops top
mips of oversized textures. One trilinear sampler with the device's max anisotropy (<= 16).

## GPU side
- One `MaterialGPU` table (96 B per material) per frame in flight; draws pass only `materialIndex`. Changed materials
  are re-resolved once and written into each of the 3 copies on the following frames; idle materials cost nothing.
- At most 6 pipeline variants (blend mode x two-sided), created lazily on first use and cached. Opaque/masked draws are sorted by
  pipeline -> material -> vertex buffer; translucent back-to-front after them. Redundant pipeline, texture and vertex
  buffer binds are filtered. Frustum culling can run on the JobSystem (`Renderer::setJobSystem`).
- Shading (Shaders.metal, mirrored and unit-tested in engine/render/BRDF.h): GGX D, height-correlated Smith V, Schlick F,
  Lambert diffuse, split-sum DFG LUT for ambient specular, multi-scattering energy compensation, analytic sky/ground
  ambient, ACES tone mapping into an sRGB drawable.
