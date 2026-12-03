# Environment (Stage 9.4)
`engine/environment/EnvironmentSystem`: weather presets (clear, cloudy, rain, storm, snow, fog), exponential transitions, day/night clock (sun and moon lights), cloud coverage, stars, fog scaling, wind (drives vegetation GPU wind), lightning with procedural thunder and rain audio, rain / snow particles following the camera. The system overrides `renderer.settings` after `World::sync` each frame, so the scene's own settings are never polluted. Component `Environment`; scripting `Environment` API; editor panel `environment`. Tests: `environment_tests`.

## Performance governor
`engine/render/PerformanceGovernor`: from frame / GPU ms, thermal state and low-power mode it picks a quality plan (render scale, shadows, vegetation / water / terrain distance, particle emission) and a target FPS; `QualityBinding.h` applies it to the systems. iOS wiring in `NXEngine.mm` (UNVERIFIED on a device). Tests: `governor_tests`.

## Stage 9.5 closes the spec gaps (see RENDERING.md, WATER.md, VEGETATION.md, TERRAIN.md)
Volumetric fog (unshadowed), planar reflection + refraction, vegetation impostors (stylised silhouettes) and trunk colliders, per-pixel terrain splat. All Metal code of 9.4 and 9.5 is UNVERIFIED (never compiled). Remaining limits: no light shafts, GPU wind does not move shadows / skinned meshes, no caustics.
