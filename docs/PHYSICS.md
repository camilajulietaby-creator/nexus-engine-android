# NEXUS Physics and 3D collisions (Stage 6)

Original implementation, no third-party physics library (see "Dependencies"). Everything is C++17, namespace `nx::phys`, in `engine/physics/`, part of the
`nexus_core` library (so it is also part of the iOS core build). The editor integration is in `editor/EditorPhysics.cpp`; the runtime never links the editor.

## Status

| Part | Status |
|---|---|
| Physics core, scene binding, gameplay helpers, C API, editor core (play / gizmos / panels) | DONE + VERIFIED on Linux x86-64: g++ 13 and clang 18 with `-Werror`, ASan + UBSan, TSan; `physics_tests`, `scene_physics_tests`, `editor_tests`, `world_tests` |
| Same code on iPhone / ARM64 | **UNVERIFIED**: portable C++17 without intrinsics, compiled by the CI `ios-core-build` job in principle, but never built or run on ARM64 or on a device |
| iOS editor UI for physics | **UNVERIFIED**: the UI renders the JSON panels / actions of the editor core; the new `physics` panel and the Play menu need no new Swift code but were never shown on a device |
| C# API (`scripting/csharp/NexusPhysics.cs`) | **PREPARED ONLY**: never compiled; there is no C# runtime in the engine. The C API it calls (`PhysicsCAPI.h`) IS tested from C++ |

## Architecture

```
engine/physics/
  PhysicsMath.h        Mat3, Pose, quaternion integration / slerp, AABB helpers
  Shapes.h/.cpp        ShapeDesc (Sphere, Capsule, Box, Plane, Mesh), TriMesh (welded triangles + BVH), mass / inertia, AABBs
  DynamicTree.h        balanced dynamic AABB tree (insert / remove / move with fat boxes, query, ray cast)
  Narrowphase.*        contact generation per shape pair: analytic + SAT with face clipping, up to 4 contact points + normal + penetration
  Gjk.*                GJK distance + conservative advancement (shape sweeps: CCD, ray casts, character controller)
  PhysicsWorld.*       bodies, broad phase, pair cache, events, fixed step, queries            PhysicsSolver.cpp  solver, joints, CCD, sleeping
  CharacterController.*  kinematic capsule "collide and slide" controller
  ScenePhysics.*       World components <-> bodies, play-mode runtime, per-object events, Rigidbody API, hinges, characters, debug drawing
  Gameplay.*           pickups, physical doors, moving platforms, projectiles
  PhysicsCAPI.*        flat C API (the surface a scripting layer will use)
engine/world/World.*   Rigidbody + Collider components in the schema registry, scene physics settings
editor/EditorPhysics.cpp   play / pause / step / stop, authoring commands, "physics" panel;   editor/EditorViewport.cpp   collider gizmos
```
`PhysicsWorld` is independent of Scene / Renderer / World; `ScenePhysics` is the only bridge.

## Conventions
SI units (m, kg, s), right-handed, +Y up, quaternions `[x,y,z,w]`. A body's position is its centre of mass = its shape centre; the pose of the *object origin* (what game
objects use) is derived from it, so a collider with an offset `center` behaves correctly. **One collider per body** (no compound shapes). Collider sizes are multiplied by the
object's world scale when the body is built.

## Components (scene format v2)
Components are plain data in the schema registry (single source for the inspector, the scene file and undo, like every other component). **Rigidbody and Collider must be on the same object.**

| Collider property | Meaning |
|---|---|
| `shape` | `box`, `sphere`, `capsule` (axis = local Y), `plane` (half-space, normal = local +Y, static only), `mesh` (static triangle mesh) |
| `center`, `rotation` (Euler deg) | offset / rotation of the shape relative to the object |
| `size` (box, full extents), `radius` (sphere / capsule), `height` (capsule, total) | scaled by the world scale: box per axis, sphere by the largest axis, capsule radius by max(x,z) and height by y |
| `mesh` | model file used for a Mesh collider; empty = the object's own `Model`, or its `MeshRenderer` primitive |
| `isTrigger` | reports overlaps (TriggerEnter / Stay / Exit), never blocks |
| `layer` (0..31), `friction`, `bounce` | collision layer; friction combine = sqrt(a*b); restitution combine = max(a,b) |

| Rigidbody property | Meaning |
|---|---|
| `mass`, `useGravity`, `kinematic` | `kinematic`: moved by the object's transform (or `setKinematicTarget`), pushes dynamic bodies, carries riders |
| `drag`, `angularDrag` | velocity damping (1/s) |
| `continuous` | always sweep this body (CCD); otherwise bodies that would move more than half their size in a step are swept automatically |
| `allowSleep` | let the body sleep when it rests |
| `freezePositionX/Y/Z`, `freezeRotationX/Y/Z` | world-axis constraints |
| `linearVelocity`, `angularVelocity` | initial velocities at the start of the simulation |

* A Collider without Rigidbody is a **static** body (moving it while playing re-places it). A Rigidbody without Collider is **not simulated** (reported in `issues()` / the editor console).
* Invisible objects (`World::effectiveVisible == false`) are not simulated; toggling visibility creates / removes the body.
* Scene settings (`settings.physics`): `gravity`, `fixedTimestep`, `maxStepsPerFrame`, `layerNames[32]`, `layerMatrix[32]` (bit b of entry a = layers a and b collide; kept symmetric). See `docs/SCENE_FORMAT.md`.

## Simulation
* **Fixed timestep** (default 1/60 s, scene setting) with an accumulator; at most `maxStepsPerFrame` (default 8) steps per frame, the rest of a long hitch is dropped (no spiral of death).
  Rendered poses are **interpolated** between the last two steps (`alpha = accumulator / dt`), so motion is smooth at any frame rate; at 30 fps and 144 fps the same scene ends in the same place (tested).
* **Broad phase**: two dynamic AABB trees (static and moving bodies), fat boxes covering the swept motion of the step, a pair cache with persistent manifolds. Distant objects are never tested against each other; sleeping bodies and static-static pairs cost nothing.
* **Narrow phase**: analytic sphere / capsule / plane routines, SAT with face clipping for box-box and box-triangle, closest-point routines for capsules, triangle BVH for meshes. Contacts carry per-contact normals, penetration depth, up to 4 points per pair; run in parallel through the `JobSystem` when one is supplied (results are bit-identical with and without threads, tested).
* **Solver**: sequential impulses (10 velocity iterations), warm starting, Coulomb friction with two tangent rows, restitution (threshold 1 m/s), speculative contacts (margin 2 cm) so fast bodies do not tunnel into resting ones, then 4 iterations of non-linear Gauss-Seidel position correction (slop 5 mm) as the **anti-penetration** pass.
* **CCD**: translation sweeps with GJK conservative advancement against everything the body can hit; used for `continuous` bodies and automatically for fast ones. A 300 m/s, 5 cm projectile is stopped by a 5 cm wall (tested).
* **Sleeping**: islands sleep together after 0.5 s below the velocity thresholds and wake on contact, force, joint or kinematic movement.
* **Joints**: hinge (limits, friction torque) for doors.
* **Queries**: `raycast`, shape `sweep`, `overlap` (all layer-mask aware, triggers optional).
* Memory: trees, pair storage, contact manifolds and solver arrays are reused between steps (0 allocations per step in steady state, measured).

## Events
`CollisionEnter / Stay / Exit` and `TriggerEnter / Stay / Exit` are produced after each fixed step. `ScenePhysics` resolves them to **object ids**:
* `ScenePhysics::onEvent` (global, raw: both objects, point, normal, impulse) and `setHandler(objectId, fn)` (per object, the equivalent of `OnCollisionEnter` ... `OnTriggerExit` of a script attached to it; `ObjectEvent{type, self, other, point, normal, impulse}`).
  Collision normals point from `self` towards `other`. For triggers both the volume and the object that entered are notified.
* Destroying an object that still touches something raises the Exit events first. Handlers must not destroy World objects directly: `requestDestroy(id)` / `defer(fn)` run after the step loop.
* Triggers do not detect other triggers.

## Rigidbody API
C++ (`ScenePhysics`): `addForce / addTorque / addForceAtPoint(id, v, ForceMode::{Force,Acceleration,Impulse,VelocityChange})`, `setLinearVelocity / setAngularVelocity / linearVelocity / angularVelocity`,
`setMass`, `wakeUp / isSleeping`, `teleport`, `setKinematicTarget`, `raycast / overlapSphere / overlapBox`, `createHinge`. Component properties are edited through `World::setProperty`
(the simulation picks changes up on the next update: the body is rebuilt and keeps its velocity).

C API (`engine/physics/PhysicsCAPI.h`): `nx_rb_*`, `nx_set_property / nx_get_property` (JSON text values), `nx_physics_*`, `nx_character_*`, `nx_physics_set_event_callback`. Tested from C++.

C# (`scripting/csharp/NexusPhysics.cs`): P/Invoke declarations + `PhysicsWorld`, `Rigidbody`, `Collider`, `CharacterController`, `EventSubscription` wrappers over the C API. **Prepared only**: no C# runtime or scripting host exists in the engine and the file was never compiled.

## Character controller
`CharacterController` (`engine/physics/CharacterController.h`): kinematic capsule driven by shape sweeps. Features: ground detection (`grounded`, normal, slope angle, ground body), walking with slope following, sliding down slopes steeper than `slopeLimitDeg`, step climbing (`stepOffset`, so **stairs** work), ground snapping going down stairs / slopes, gravity and **falls**, **jumps** (`jump(speed)` only when grounded), ceiling detection, riding kinematic **platforms**, pushing dynamic bodies (`pushPower`). Call `move(wish, dt)` once per fixed step. Through `ScenePhysics::addCharacter` the object's origin is the character's feet and its transform follows the interpolated pose.

## Gameplay helpers (`Gameplay.h`)
* `addPickup(triggerObject, onPickup, layerMask, destroyOnPickup)` - trigger volume consumed by the first accepted object.
* `addDoor(object, hingePoint, axis, lower, upper, friction)`, `pushDoor`, `doorAngle` - physical hinged door that swings under impacts and respects its limits.
* `addPlatform(object, waypoints, speed, pingPong, wait)` - kinematic platform; bodies and characters standing on it are carried.
* `spawnProjectile(desc, onHit)` - creates a World object (sphere + Rigidbody + continuous Collider), lifetime and destroy-on-hit.
Not included: vehicles, ragdolls, other joint types.

## Editor integration (Stage 5 editor)
* Inspector: add / remove `Rigidbody` and `Collider` like any component; mass, gravity, kinematic, drag, CCD, freezes, friction, bounce, trigger and layer are ordinary properties (undoable). Actions `physics.addCollider` (fits the object's bounds), `create.physicsCube / physicsSphere / staticCube / floor`.
* Scene panel: `physics.gravity`, `physics.fixedDt`; `physics` panel (JSON): layer names, collision matrix, collider / rigidbody counts, live statistics (bodies, awake, sleeping, pairs, contacts, step ms), issues and the last 64 events. Actions `physics.setLayerName`, `physics.setCollision`.
* **Collider gizmos** (`view.colliders`): wireframes straight from the components while editing (green static, blue dynamic, yellow kinematic, magenta trigger; selected objects brighter; Mesh colliders show their bounds); while playing, the actual simulated shapes (sleeping bodies dimmed, mesh triangles, contact points and normals).
* **Play / Pause / Step / Stop** (`play.start`, `play.pause`, `play.step`, `play.stop`; `Editor::play/stop/step/simulate`): the **real scene** is simulated, so what you see is the scene data. `play()` snapshots every object, scene settings, the active camera and the undo history; `stop()` restores them exactly (ids, hierarchy, transforms, components) and discards everything created or edited while playing. Property edits made while playing are applied live. Saving, loading and creating scenes are blocked / stop the simulation first. `physics.logEvents` prints events to the console.

## Performance (measured in the Linux sandbox; ARM64 / iPhone numbers are NOT measured)
Release build, g++ 13, 2-core container (so this is a pessimistic desktop figure), 3 JobSystem workers. Scenes with hundreds of bodies, or thousands that are mostly asleep / not in contact, are far cheaper; the cost scales with awake bodies and contacts:

| Scene | Result |
|---|---|
| 4000 bodies (boxes + spheres) dropped as a dense block, all awake, ~39k pairs, ~9k contacts | 10 ms (step 30, falling) -> 25 ms (step 120) -> 37-39 ms per fixed step once piled up (13k contacts). Too slow for 60 Hz on this machine: a dense pile of thousands of *awake* bodies is NOT real-time here |
| same scene after 15 s of simulation | the pile still had 3964 of 4000 bodies awake (only 36 asleep), so sleeping did not rescue this worst case |
| 300 awake bodies, steady state | 0 heap allocations over 60 steps (measured with a global operator-new counter, scratch program) |
Targets for iPhone are unknown until measured on a device; the update rate is controllable (`fixedTimestep`, `maxStepsPerFrame`), bodies sleep, and the step cost is dominated by the number of awake bodies in contact.

## Tests
`tests/physics_tests.cpp` (core: tree, gravity / motion, forces and impulses, resting stacks, restitution, friction, ramps, box / sphere / capsule / plane / mesh pairs, CCD tunnelling cases, triggers and events, layers, queries, sleeping, kinematic and platforms, hinge, random piles / churn / determinism with threads, 4000-body performance, character controller: walking, falling, jumping, walls, steps, stairs, slopes, ceilings, ledges, platforms, pushing, validation),
`tests/scene_physics_tests.cpp` (components + scene files v1 / v2, falling / resting / scale / interpolation, run-time edits, kinematic / static edits, visibility, hierarchy, layers, mesh colliders from primitives and model files, restrictions and failures, per-object events, destruction churn, forces / queries / debug draw, JobSystem determinism, pickups / doors / platforms / projectiles / character, C API),
`tests/editor_tests.cpp::testPhysics` (authoring, inspector, undo, gizmos, play / pause / step / stop restoration, layers + scene round trip, console events and issues) and the updated `world_tests`.

## Limitations (honest list)
* One collider per body; no compound shapes. Mesh colliders are static / kinematic only; dynamic mesh or plane colliders are rejected with a message (use box / sphere / capsule, or approximate with several bodies).
* CCD sweeps translation only (no rotational sweep); very fast spinning thin objects can still tunnel. Freeze constraints are applied to velocities after solving. No gyroscopic term (fast spinning asymmetric bodies precess less accurately). Only hinge joints.
* Triangle seams can produce "ghost" contacts on flat mesh surfaces; mesh contacts are two-sided. Capsule vs box contacts are approximate when the capsule axis passes deep through the box.
* Non-uniform scale on rotated objects is approximated (sizes scale per local axis, the shape stays a box / sphere / capsule); negative scale mirrors mesh colliders (two-sided, so harmless).
* Dynamic bodies should not be children of other simulated bodies (the write-back converts world to local through the parent's last refreshed transform).
* Triggers do not detect triggers. Changing a collider's scale at run time rebuilds the body (hinges keep their anchors but lose their zero angle).
* Kinematic bodies moved by their transform get their velocity from the displacement: teleporting one with `setKinematicTarget` gives riders a huge velocity, use `teleport` instead.
* Thousands of awake, touching bodies are NOT real-time (4000-body pile ~37 ms per step in the sandbox); hundreds are fine. Sleeping, layers, a larger time step and fewer bodies are the tools.

## NOT verified
iPhone / ARM64 execution and timing, the iOS UI for the new panels, Metal rendering of the collider overlay (it reuses the Stage 5 debug-line pass, which itself was never run on a GPU), the C# bindings, behaviour under iOS thermal throttling.

## Dependencies
None. The dynamic tree follows the published design of Erin Catto's `b2DynamicTree` and the solver the sequential-impulse / NGS approach from his GDC talks; the code is original. `docs` / `THIRD_PARTY.md` list no physics library.
