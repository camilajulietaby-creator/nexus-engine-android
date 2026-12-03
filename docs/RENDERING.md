# Lighting, shadows, HDR and post-processing (Stage 3.2)

## Frame
| # | Pass | Target | Notes |
|---|---|---|---|
| 1 | ShadowAtlas | Depth32 atlas (1024-4096) | every shadow view is a tile + viewport; instanced, depth-only (masked casters alpha-tested) |
| 2 | SkyProbeFace / ProbeFace / ProbePrefilter | RGBA16F cube maps | amortised `probes.facesPerFrame`; GGX prefilter per mip once 6 faces are captured |
| 3 | DepthPrepass | SceneDepth | when `depthPrepass` or SSAO; the lighting pass then runs `LessEqual`, no depth write (no overdraw) |
| 4 | SSAO + SSAOBlur | R8 (half res by default) | hemisphere kernel, normals from depth, depth-aware 4x4 blur; multiplies ambient + material AO |
| 5 | Lighting | RGBA16F HDR (+ RGBA8 G-buffer when SSR) | PBR of Stage 3.1, all lights, shadows, IBL probes, height fog, sky, translucent (premultiplied, in HDR) |
| 6 | HDR post stack | ping-pong RGBA16F | SSR (100), DoF (200), motion blur (300), user effects, bloom chain (900) |
| 7 | ToneMap | LDR RGBA8 (or the drawable) | exposure (EV100 + compensation), bloom composite, white balance, filter, ACES/Reinhard, brightness, contrast, saturation, vignette, gamma |
| 8 | LDR effects, FXAA / Present | drawable (BGRA8 sRGB) | FXAA 3.11 + upscale from the render resolution |

## Lights (`Renderer::addLight`)
Directional, point and spot (`LightDesc`). Local lights: windowed inverse-square falloff `(1-(d/r)^4)^2/(d^2+1)`, spot cones
with a squared smooth ramp. Lights touching the view frustum are uploaded once per frame (max 255); each object gets a
CPU-built list of up to `maxLightsPerObject` (<= 16) nearest local lights; directional lights apply to everything.
The renderer owns a sun light (`sunLight()`), driven by the dynamic sky when `sky.sunDrivesDirectionalLight`.

## Shadows
One depth atlas, buddy-allocated power-of-two tiles per frame. Directional: CSM (1-4 cascades, practical split, sphere
fitting + texel snapping, cross-fade between cascades, fade at `maxDistance`; cascades never take more than 3/4 of the
atlas). Spot: one tile. Point: 6 tiles (all-or-nothing), face chosen per pixel. Closest local casters first, up to
`maxShadowedLocalLights`. Acne: raster depth bias (constant + slope) + normal offset in shadow texels. Filters: hard
(hardware 2x2 compare), PCF 3x3, 16-tap rotated Poisson.

## Environment
Dynamic sky from time of day / latitude / day of year (solar position, Rayleigh+Mie transmittance for the sun colour,
zenith/horizon gradient, Mie halo, sun disk), or an equirectangular sky texture (`setSkyTexture`). The sky probe (cube,
re-captured when the sun moves > ~0.5 deg) provides image-based ambient: prefiltered specular (split sum with the DFG
LUT and multi-scatter compensation) and diffuse from its lowest mip. Local reflection probes (`addReflectionProbe`)
capture scene + sky, use box parallax correction, and are selected per object (smallest box containing it). Exponential
height fog with sun in-scattering, tinted by the sky.

## Skinned meshes (Stage 7)
Skinned drawables use a second vertex stream (joints + weights) and a per-frame bone palette storage buffer; `InstanceGPU.meta[3]` carries the skinned flag and the palette offset, so batching / instancing still apply. Palettes are uploaded only for drawables that are queued (visible or shadow casters); `setSkinBounds` supplies the posed culling box. Devices without `caps().gpuSkinning` use CPU skinning into dynamic vertex buffers (uploaded inside the frame). The Metal path is unverified. Details: docs/ANIMATION.md.

## Performance
State-sorted queues (pipeline -> probe -> material -> mesh), GPU instancing of identical mesh+material(+probe) runs
(also in shadow/prepass passes, where opaque casters only need the same mesh and cull mode), per-frame ring buffers for
instances/lights/shadow views/probes, persistent named render targets (`RenderTargetPool`, re-created only on size or
format change), dynamic resolution driven by Metal GPU time (quantised steps + hysteresis), quality presets
(`RenderSettings::preset(Low|Medium|High|Ultra)`), drawable without depth buffer (scene depth is an engine target).

Measured on the host with the mock device (CPU side only, not GPU time): 20 000 objects -> 168 opaque lighting draws
instead of 4 375, and 21 839 shadow casters in 9 views -> 200 shadow draws.

## Testing
- Linux / any host: `ctest` (lighting_tests: maths, cube-map convention vs the GL/Metal table, cascades, atlas, sky,
  dynamic resolution; render_tests: frame structure, shadows, light lists, probes, settings toggles, presets, dynamic
  resolution, resize, instancing - on a mock device that validates formats, hazards, viewports and buffer ranges).
- macOS: `cmake -DNX_BUILD_METAL_TESTS=ON` builds `nexus_shaders.metallib` with `xcrun metal` and `metal_render_tests`,
  which renders the real scene headless on the GPU for every preset, checks Metal diagnostics and that shadows, SSAO,
  bloom, fog, exposure and time of day change the image, and writes `nexus_*.ppm`. CI job `metal-tests`.

## Limitations
- Not compiled or run on Metal yet (no macOS here): shaders, MetalDevice and the GPU test runner are unverified.
- Forward lighting with per-object light lists (no clustered/tiled culling): very large objects touched by many lights
  are capped at 16 local lights.
- Diffuse IBL uses the lowest prefiltered mip (no SH irradiance); probe prefiltering runs all mips in the frame the 6th
  face is captured (~30 small passes).
- SSR blends towards the reflected colour (approximation, no separation from probe specular); motion blur is camera
  only (no per-object velocity); DoF is a single full-resolution gather pass.
- No auto-exposure / eye adaptation, no TAA, no MSAA, no ASTC; dynamic resolution re-creates targets on each step.
- Scene depth and other intermediate targets use private storage; memoryless is used only for the optional drawable depth.

## Stage 9.5: volumetric fog
`RenderSettings::volFog` (off by default) -> `VolumetricFogEffect` (HDR post stage, order 150: after SSR, before DoF): ray-march from the camera to the scene depth through a height-exponential medium with value-noise breakup, sun in-scatter (Henyey-Greenstein) and Beer-Lambert extinction, `steps` per quality preset (12 / 16 / 24 / 32). **No shadowed light shafts** (the march does not read the shadow atlas) and no local-light scattering. `EnvironmentSystem::volumetricFog` drives it from the weather fog. Pass order and clamping of hostile values are tested; the Metal function `fs_volfog` is UNVERIFIED.

