# NEXUS Editor 3D (Stage 5, extended in Stage 6 with physics)
First functional, extensible version of the scene editor. Scene format: docs/SCENE_FORMAT.md. Physics: docs/PHYSICS.md.

## Architecture
```
engine/{core,render,assets,scene,rhi}   runtime (unchanged design; small additive hooks, see below)
engine/world/                           World: persistent ObjectIds, hierarchy, components, schema registry, sync to Scene/Renderer/AssetManager,
                                        .nxmat materials, scene file (de)serialisation   -> part of nexus_core, usable by a game runtime too
editor/                                 nexus_editor (static lib, headless, no UIKit/Metal): Editor facade, undo, selection, gizmos, picking, camera,
                                        overlay, project folder, panels + actions as JSON
platform/ios/Editor/                    thin UIKit layer (UNVERIFIED): NXEditorBridge.mm + Swift view controller; app target `NexusEditor`
```
* The runtime app (`NexusEngine` target, `nexus_core`) never links `editor/`: the editor adds nothing to the runtime binary or frame cost.
  The overlay (grid, gizmos, icons) is only built when `Renderer::setDebugDraw` is set; without it the render path is unchanged.
* Separation: **Scene/Assets** (World) · **Tools** (Gizmo, picking, undo) · **Viewport** (EditorCamera, gesture API, overlay) · **UI** (panels JSON → Swift).
* Everything the UI shows is JSON from `Editor::panel(id)` (`hierarchy, inspector, assets, console, materials, scene, toolbar, status, physics`) and `Editor::menus()`.
  Every user intent is `Editor::perform(action, args)` (~50 actions: `scene.new/save/saveAs/load`, `model.import/add`, `create.*`, `edit.undo/redo/delete/duplicate/focus`,
  `object.rename/setVisible/setLocked/reparent/setTransform`, `component.add/remove/setProperty`, `material.*`, `camera.setActive`, `tool.set`, `space.set`, `snap.set`, `view.*`, `scene.setSetting`, …).
  New panels/actions are registered with `registerPanel` / `registerAction` without touching the UI code. Invalid arguments return `{"ok":false,"error":...}`, never crash.

## Features
* **Viewport** on the real renderer: orbit / pan / zoom / focus, select (tap, additive), world grid, XYZ axes, selection bounds, light/camera/probe icons, live updates through `World::sync()`.
* **Gizmos**: Move (axes + planes), Rotate (rings), Scale (axes + uniform); constant screen size; local/global; optional snapping; multi-selection pivot; locked objects are not modified.
* **Hierarchy**: create (empty, cube, sphere, plane, directional/point/spot light, camera, reflection probe), delete subtree, duplicate, rename, reparent (keeps world transform, cycles rejected), hide/show, lock; reflected in the real `Scene`.
* **Inspector**: name, transform (local/global numeric), components generated from the schema (MeshRenderer, Model, Light, Camera, ReflectionProbe), add/remove compatible components, bounding box, model state, visibility/lock.
* **Assets**: project folder scan (`Assets/`, `Scenes/`): GLB/glTF/OBJ, textures, materials, scenes; import through the iOS file picker (copy to `Assets/Models/<name>/`, validated with the Stage 4 importer, never overwrites, a failed import leaves nothing behind); usage counts; missing-resource list.
* **Lights/cameras**: only properties the engine supports (type, colour, intensity, range, cone angles, shadows; fov, near, far). Choose the active scene camera and optionally view through it.
* **Materials**: PBR editor on the existing material system (base colour, metallic, roughness, specular, emissive, opacity, normal/AO strength, alpha cutoff, blend, two-sided, texture slots); create material, assign, override per imported-material index, create editable `.nxmat` from an imported material.
* **Undo/redo**: snapshot based; drags and slider moves are a single step; no-op edits push nothing.
* **Physics (Stage 6)**: `Rigidbody` and `Collider` components in the inspector (mass, gravity, kinematic, drag, CCD, freezes, friction, bounce, trigger, collision layer, shape sizes); `create.physicsCube / physicsSphere / staticCube / floor`, `physics.addCollider` (fits the object's bounds);
  collision layers + matrix and gravity / time step in the scene settings (`physics` panel, `physics.setLayerName`, `physics.setCollision`, `scene.setSetting physics.*`); **collider gizmos** (`view.colliders`);
  **Play / Pause / Step / Stop** (`play.*` actions, `Play` menu) on the real scene with an exact snapshot restore on stop; live statistics, issues and events in the `physics` panel (`physics.logEvents` mirrors events to the console).
* **Animation (Stage 7)**: `Animator` component in the inspector, `animation` panel (clips, state, parameters, keyframes, stats), `anim.*` actions (preview, pause, play clip, seek, speed, parameters / triggers / states, test character), skeleton overlay, animation runs in Play mode (before physics) and, with `anim.preview`, in the editor without moving objects. See docs/ANIMATION.md.
* **Console**: ring-buffer log (info/warning/error) shown in its own panel; actions that fail also return the error to the UI.

## Runtime hooks added (all additive)
`Drawable.visible`, `Renderer::removeDrawablesFor/forEachDrawable/setDebugDraw`, `Camera.aspect` override, `RenderPassDesc.loadDrawable`, overlay pass `EditorOverlay`
(pipeline `vs_debug_line/fs_debug_line` in `platform/ios/App/Overlay.metal`), `Json`, `Log`, quaternion/ray math helpers.

## Tests (run on Linux with a validating mock render device)
`scene_physics_tests` / `editor_tests::testPhysics` (play-mode restoration, gizmos, authoring, layers) and `world_tests` (JSON incl. mutation fuzzing, math, objects/hierarchy/components, sync, materials/models, scene round trip and validation) and `editor_tests`
(create/delete, selection, hierarchy, transforms local/global, gizmo drags by screen coordinates incl. snapping and locks, picking, camera, overlay, scene IO, import,
model/material references, missing resources, panels/actions, garbage-argument robustness and randomized interleaving). All 9 ctest suites pass with g++ and clang `-Werror` (Release), g++ ASan+UBSan and g++ TSan.

## NOT verified (no macOS / Xcode / Metal / iPhone in the development sandbox)
* `platform/ios/Editor/*` (Swift UI, `NXEditorBridge.mm`), the `NexusEditor` XcodeGen target and its CI step, `Overlay.metal`, `MetalDevice.mm` change (`loadDrawable`): **written, never compiled or run**.
* Touch ergonomics, performance on a device, document-picker flow and the overlay rendering on a real GPU are untested. **Do not assume the editor works on iPhone until CI / a Mac build confirms it.**

## Scripting (Stage 8)
The editor owns an `InputState` (`ed.input`, fed by the platform layer) and a lazily created `ScriptSystem`. API: `attachScriptRuntime`, `loadScriptAssembly`, `buildScripts`, `buildAndReloadScripts`, `createScript`, `addScript`, `removeScript`, `setScriptEnabled`, `setScriptField`, `captureScriptValues`; panel `scripting`; actions `script.*` (see docs/SCRIPTING.md section 5). Play runs scripts on the real scene (frame order scripts -> animation -> physics -> endFrame) and Stop runs OnDestroy before the snapshot restore. The iOS UI has **no scripting panel yet** (the JSON panel / actions are the contract).

## Navigation + audio (Stage 9.1)
Panels `navigation` and `audio` (JSON stats). Actions: `nav.bake` (offline check bake of a box `min`/`max` using a temporary simulation; edit mode only), `nav.settings` (cellSize, agentRadius, agentHeight, maxSlope, stepHeight), `audio.master`, `audio.play`/`audio.stop` (Play mode). `NavAgent`, `NavObstacle`, `AudioSource`, `AudioListener` appear in the Inspector automatically (schema). Play-mode frame order: `scripts.update -> nav.update -> animation -> physics -> audio.update -> scripts.endFrame`. The navmesh is baked lazily against the live physics world while playing. `Editor::attachAudioBackend` plugs the platform output (iOS: `AppleAudioBackend`, unverified).

## Particles + terrain (Stage 9.2)
Panels `particles` and `terrain`. Actions `particles.preset|preview|play|stop|burst|settings` and `terrain.create|generate|import|resample|brush|paint|layerAdd|layerSet|layerRemove|rules|save|reload` (undoable; terrain edits refused in Play). See docs/PARTICLES.md and docs/TERRAIN.md.

## Vegetation + water (Stage 9.3)
Panels `vegetation` and `water`. Actions `vegetation.add` (kind), `vegetation.wind`, `water.add`; all other parameters are component properties in the Inspector. Both systems run in the editor and in Play. See docs/VEGETATION.md and docs/WATER.md.

## Known limitations
Animation (Stage 7): the iOS UI has no animation panel yet (the `animation` panel JSON and `anim.*` actions are the contract); keyframes are shown, not edited.
Overlay is not depth-tested (gizmos/grid draw over geometry); picking uses oriented bounding boxes only (no triangle refinement); camera aspect override stretches instead of letterboxing;
the editor camera has no roll; scene-settings edits and material creation are not undoable; Euler angles shown in the inspector can jump between equivalent values; hierarchy panel is rebuilt as a flat list (no virtualisation for very large scenes);
no drag-and-drop reparent in the UI (menu action instead); no animation or scripting (out of scope). While playing, edits are applied live but discarded on stop (no undo history is kept for them), scenes cannot be saved, and layer names are locked; collider gizmos for Mesh colliders show bounds only while editing.

## Stage 9.4
Panels `environment` and `performance`; actions `environment.*`, `performance.configure`, `performance.device`, `buoyancy.add`, `terrain.collider`. All undoable where they edit the world; covered by `editor_tests`.


## Stage 9.5
Action `render.features` and panel `renderFeatures`: splat shader, impostors, GPU wind, water reflection / refraction, volumetric fog (density, steps). Runtime switches, not saved in the scene.


## iPhone editor tabs (Stage 11)
The iPhone editor (`NexusEditor` target) shows one scrollable tab per core panel: Hierarchy, Inspector, Assets, Materials, Scene, Physics (dedicated builders) and
Animation, Scripting, Navigation, Audio, Particles, Terrain, Vegetation, Water, Environment, Optimization, Performance, Profiler (generic builder: quick-action
buttons that call the registered editor actions, followed by every value of the panel JSON), plus Console.
Status: compiled in CI only. These tabs have NOT been run on a device. Scripting: C# builds in the core but does not execute on iOS (no .NET runtime).

## Start screen, project list and saving (Stage 11)
* Launch: system launch screen (logo on dark blue) → splash (logo, prepares the projects folder) → **Projects** list.
* Projects live in `Documents/Projects/<Name>/` (`Assets/`, `Scenes/`, `project.json`), visible in the Files app → On My iPhone → NEXUS EDITOR → Projects.
  The single project of older builds (`Documents/NexusProject`) is moved there automatically on first launch.
* **+** / **New project** creates a project and opens it. Tap a row to open; swipe a row for Rename / Delete (delete asks for confirmation).
  Rows are ordered by last opened and show date and number of scenes.
* Continue where you left off: closing a project (◀ button at the top-left of the editor) or sending the app to the background autosaves unsaved work
  (Play is stopped first) and records the open scene in `project.json`; opening the project reloads that scene (or the newest saved one).
* App icon and launch image come from `platform/ios/Resources/Assets.xcassets` (shared by both apps).
Status: compiled in CI only; not run on a device.
