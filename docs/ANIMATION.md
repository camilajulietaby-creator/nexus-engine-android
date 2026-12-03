# Animation system (Stage 7): skeletons, skinning, clips, controller, blend trees, layers, root motion

Code: `engine/animation/` (host-tested, no GPU needed), render/RHI hooks in `engine/render` + `engine/rhi`, Metal shaders in `platform/ios/App/Shaders.metal`
(UNVERIFIED), World component `Animator`, editor integration in `editor/EditorAnimation.cpp`.
Tests: `animation_tests` (core), `animation_system_tests` (World + renderer mock + physics), `editor_tests` ("editor: animation"),
plus the existing suites (render / model / world / scene_physics) which exercise the changed code.

## Layers of the system

| File | Role |
|---|---|
| `Skeleton.h/.cpp` | Bones with unique ids and names, parent-first order, local bind TRS, inverse bind matrices, validation (`validate(err, checkIbm)`), subtree queries, signature. Humans and creatures are just skeletons with different bones. |
| `Pose.h/.cpp` | Local TRS per bone, bone masks, blend / additive / copy, global matrices (`computeGlobals`), skin matrices (`computeSkinMatrices`). |
| `AnimationClip.h/.cpp` | Keyframe tracks (translation / rotation / scale per bone **by name**), float curves, events. Step / Linear (lerp, SLERP) / CubicSpline (Hermite, glTF semantics), duration, root-motion extraction (`clipRootOffset`, `stripRoot`). Clips bind to any skeleton that has the bones (retargeting by name; unknown bones are skipped). |
| `Controller.h/.cpp` | Pure data (`.nxcontroller`, JSON `nexus-animation-controller` v1): parameters (float / int / bool / trigger), layers, states, transitions (conditions, exit time, cross-fade, interruption, any-state), blend trees (1D, 2D cartesian, 2D directional, direct, nested), `makeHumanoidController()` (Idle, Walk, Run, Jump, Fall, Attack, Hit, Death, Reload) and `addUpperBodyLayer()` (walk while shooting). No runtime state: one controller serves any number of characters. |
| `Animator.h/.cpp` | Runtime: playback (loop / once / ping-pong, speed, negative speed = backwards, pause / resume, start time, seek), state machine per layer, blend trees (normalised-time sync), transitions, layers (override / additive / masked), root motion, events, bone overrides + `postProcess` hook, inspection API for the editor. Pose buffers come from a pool: no allocation in steady state. |
| `Skinning.h/.cpp` | CPU skinning (`skinMesh`), influence reduction 8 -> 4 (`kMaxInfluences`), weight normalisation, posed bounds for culling. |
| `ModelRig.h/.cpp` | glTF/GLB -> skeleton + clips + skin bindings (`buildModelRig`). |
| `AnimationSystem.h/.cpp` | Runs every `Animator` component of a `World` (see below). |

## Skeleton
- Bones: `name` (unique), `id` (unique, stable), `parent` (parents come first), local bind `BoneXform{t,r,s}`, inverse bind matrix.
- glTF import: skeleton bones = skin joints + animated nodes + all their ancestors up to the scene root (so root motion on a non-joint root node works).
- Validation rejects: duplicate names/ids, bad parents / cycles, NaN, singular inverse bind. `validate(err,true)` also checks IBM = inverse(global bind) and only warns (legal files exist that break that).

## Skinning
- **GPU (Metal)**: a second vertex stream (slot 8: `ushort4 joints + float4 weights`, 24 B) and a bone palette in a storage buffer (slot 9, one `float4x4` per joint, frame ring buffered). `InstanceGPU.meta[3] = kInstanceSkinned | (boneBase<<8)`, so skinned drawables are still instanced / state sorted. The shaders (`vs_skinned` variants) are **unverified: no Metal compiler was available**.
- **CPU**: `Renderer::createSkin(n,true)` + dynamic vertex-buffer ring; the system skins into it (`skinMesh`). Used when the device reports `caps().gpuSkinning == false`, the skin has more than `kMaxGpuBones` (256) joints, or `Animator.gpuSkinning` is off. CPU vertices are uploaded inside the frame (after `beginFrame`).
- 4 influences per vertex on the GPU path (`kMaxInfluences`); glTF `JOINTS_1/WEIGHTS_1` are reduced to the 4 strongest and renormalised (the dropped weight is reported as an import warning). `SkinVertex8` + `reduceInfluences` are the hook for more.
- Weights are renormalised on import; a vertex without weights is bound rigidly to joint 0 with a warning.
- Palettes are uploaded only for skinned drawables that are queued (camera-visible or shadow casters); culling uses posed bounds (`Renderer::setSkinBounds`).

## Animation playback
`Animator::play(clip, PlayOptions{fade,startTime,speed,loop})` (direct playback, suspends the state machine of layer 0 until `stopDirect()`), `pause/resume`, `setSpeed` (negative = backwards), `seek`, `crossFadeToState`. Loop modes: from clip, once, loop, ping-pong. Events fire forward only.

## Controller, blend trees, layers
```cpp
auto ctrl = std::make_shared<nx::anim::AnimationController>(nx::anim::makeHumanoidController());   // or AnimationController::load("Hero.nxcontroller")
nx::anim::Animator an(rig.skeleton, rig.clips, ctrl);
an.setFloat("Speed", 3.f); an.setBool("Grounded", true); an.setTrigger("Attack");
an.update(dt); const auto& globals = an.globals();
```
- Humanoid preset: parameters `Speed` (float), `Grounded` (bool, default true), `VerticalSpeed` (float), triggers `Jump Attack Hit Death Reload`; state `Locomotion` is a 1D tree Idle@0 / Walk@walkSpeed / Run@runSpeed (Idle<->Walk<->Run blended by `Speed`), then Jump, Fall, Attack, Hit, Death, Reload. Death can not be left (Hit transitions are explicit and exclude Death).
- Blend tree types: `Simple1D`, `Freeform2DCartesian`, `Freeform2DDirectional` (strafe / direction), `Direct`; children may be trees (nested). `blendWeights()` is a pure, tested function. Thresholds / positions are data, so new trees need no code.
- Transitions: AND-ed conditions (`>,<,>=,<=,==,!=,IsTrue,IsFalse,Trigger`), optional exit time, cross-fade duration, start offset, interruption (`canInterrupt`: the blended pose is frozen into a snapshot and becomes the new source), any-state (`from=-1`).
- Layers: override or additive; bone mask by bone names (+children, optionally inverted) for upper / lower body; weight optionally driven by a parameter; `State.layerWeight` makes a layer transparent (the "Empty" state of the upper-body layer). Additive layers apply (current - first frame of the clip). `addUpperBodyLayer()` gives walk-while-shooting.
- Reusable across characters: controller + clip library are `shared_ptr<const>`; each character only owns an `Animator`.

## Root motion
`Animator::rootMotion = {enabled, bone, xz, y, yaw}`. The selected components of the root bone's motion are **removed from the pose** and reported as a `RootDelta` (character space), taken once with `consumeRootMotion()`, so the displacement is never applied twice (mesh + transform). Works through transitions and blend trees (weighted deltas), loops and (looping) clip wraps.

`AnimatorC.rootMotion` selects who applies it in `AnimationSystem`:
- `Transform`: `position += rotation * (scale * delta.pos)`, `rotation *= yaw(delta.yaw)`.
- `Character`: with `ScenePhysics` bound (`bindPhysics`), the delta becomes a velocity that a pre-step callback feeds to `CharacterController::move()` (collisions, steps, slopes, gravity stay in physics); the yaw is applied to the transform. Never both.
- `None`: the root bone animates normally.
Limits: root motion comes from layer 0; ping-pong has no root motion.

## glTF / GLB
`importModel` already loaded skins, joints, weights, IBMs and animations (Stage 4). Stage 7 builds the runtime rig (`buildModelRig`), instantiates skinned primitives (`AssetManager::instantiate` with `InstantiateOptions{skinned, forceCpuSkinning}`; the skinned drawables hang on the model's root, as the glTF spec says the node transform of a skinned mesh is ignored) and releases only non-skinned geometry from CPU memory. Verified with Khronos samples SimpleSkin, RiggedSimple and AnimatedCube (`tests/data/khronos`).

## World / AnimationSystem
Component **Animator** (scene format v3, schema-driven: inspector, JSON, undo / redo, duplicate): `controller` (.nxcontroller path, empty = direct clip playback), `clip`, `speed`, `startTime`, `playOnStart`, `loop`, `rootMotion` (none / transform / character), `cullInvisible`, `gpuSkinning`. Needs a `Model` on the same object.

```cpp
nx::anim::AnimationSystem anim(world, &jobs);   // JobSystem optional
anim.bindPhysics(&sim);                          // optional: character root motion + Grounded / VerticalSpeed / GroundSpeed parameters
// frame:  anim.update(dt, &camera);  sim.update(dt);  world.sync();  renderer.render(...)
anim.animator(id)->setFloat("Speed", v);
```
- Per object: rig cache per model, controller cache per path, entries rebuilt when the model is re-instantiated; component edits are applied on the next update.
- Culling: an invisible object, or one outside the (margin expanded) frustum whose shadows cannot reach the view, runs `Animator::update(dt,false)` (time, state machine, events, root motion continue; no pose / skinning / upload). Disable per object with `cullInvisible=false`.
- Threading: with a `JobSystem` and >= 8 characters the per-character evaluation (animator, matrices, CPU skinning, bounds) runs in parallel; everything touching the World / Renderer is serial.
- Bone transforms are also written to the model's node entities (sockets / attachments, animated plain nodes); `boneWorld(id, bone, M)` gives a bone's world matrix.
- Auto parameters when the object has a physics `CharacterController`: `Grounded`, `VerticalSpeed`, `GroundSpeed` (only if the controller declares them).

## Physics integration (and ragdoll preparation)
Implemented: root motion through `CharacterController`, ground detection feeding the state machine, transform sync (animation writes before physics, physics writes the object position after, `world.sync()` last).
Ragdoll: **preparation only, no ragdoll**. Hooks: `AnimationSystem::setEnabled(id,false)` freezes the pose, `Animator::setBoneOverride` / `postProcess` let external code drive bones (ragdoll / IK), `boneWorld` and `Skeleton` give bone transforms and hierarchy for building bodies. Nothing builds bodies from bones.

## Editor (Stage 5 integration)
Panel `animation` (JSON): animators in the scene, skeleton (bones / hierarchy), clips (duration, tracks, keys), current state / next state / transition progress / time / normalised time / speed / paused, parameters with values, controller layers and states, keyframe times of the playing clip, root-motion delta, stats and issues.
Actions: `anim.preview` (play outside Play mode; root motion is never applied there), `anim.pause`, `anim.play {clip,fade,time,speed}`, `anim.stopDirect`, `anim.seek`, `anim.speed`, `anim.setParam`, `anim.trigger`, `anim.state`, `anim.addAnimator`, `anim.testCharacter` (procedural skinned humanoid + humanoid controller written to `Assets/TestCharacter/`), `anim.skeletons` / `anim.allSkeletons` (bone overlay), `anim.timeScale`, `anim.logEvents`.
Play mode starts the animators from their start time, runs animation before physics and, on Stop, returns to the bind pose before the scene snapshot is restored.
The iOS UI panel is NOT written in Swift for this stage (the data / actions above are the contract); see "Not verified".

## Performance notes (iPhone / ARM64)
GPU skinning, palette uploaded once per visible skinned drawable, instancing kept, pose pool (no steady-state allocation), key cursors make sequential sampling O(1), culled characters skip evaluation, JobSystem parallel evaluation. **No iPhone measurements exist**; numbers on the Linux host are not representative.

## Limitations / not verified
- **Metal skinning shaders / pipeline descriptor, ARM64 and iPhone behaviour are unverified** (no macOS / Xcode / device). iPhone support is not claimed.
- 4 influences on the GPU path; > 256 joints fall back to CPU skinning.
- Normals are transformed with the blended 3x3 (exact only for rigid / uniform-scale bones).
- Skinned bounds = posed joints + padding (approximate; extreme deformation can pop at the frustum edge).
- Morph targets (glTF weights) are not played.
- Events fire forward only; ping-pong has no root motion; root motion only from layer 0.
- Probe captures skip skinned drawables that have no palette that frame.
- Skinned primitives keep their CPU geometry (needed for CPU fallback).
- No IK, no retargeting beyond bone-name matching, no ragdoll, no clip compression, no animation file format other than glTF (controllers are `.nxcontroller`).
- Animation clips have no editor authoring (keyframe editing); the panel is read-only for keyframes.
