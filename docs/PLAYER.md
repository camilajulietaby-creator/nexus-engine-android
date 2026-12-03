# Player, joystick and cameras (Stage 11)

Press **Play** with a **Player** component in the scene and the editor becomes a game simulator: the menu hides, the viewport fills the screen and you drive the character.

## Setup
1. Add your character model (Assets tab, or Animation → Create test character). The origin can be anywhere (feet, pelvis or centre): with "Capsule from model bounds" on, the capsule is sized from the model and its bottom sits on the lowest point of the model. If you turn that off, the origin must be at the feet.
2. Select it → Inspector → Add component → **Player** (or Physics tab → *Set selected object as Player*).
3. Floors / walls need a **Collider** (no Rigidbody = static). A Collider or Rigidbody on the player itself is removed for the Play session (the controller owns the capsule) and comes back on Stop.
4. Play (▶ in the top-right pill, or Physics tab). Stop (■ top-right) restores the scene exactly as it was.

## Automatic floor (no collider setup)
Player → **Auto colliders on scenery while playing** (default `box`): when Play starts, every visible Model / Mesh object that has no Collider, Rigidbody or Animator gets a temporary static collider (box fitted to its bounds, or `mesh` = exact geometry); Stop removes them. `off` = only the colliders you added yourself. Objects still loading at Play start are skipped (a warning goes to the Console).
Manual tools: *Add component → Collider* now fits the box to the model; Physics tab → *Fit selected object's collider to its model* refits an existing one (undoable).

## Controls (play mode)
* **Left joystick**: move. 0–60 % of the stick = 0 → walk speed, 60–100 % = walk → run speed (analog, so animation blends idle / walk / run).
* **Drag anywhere else**: look around. **Pinch**: camera distance (2nd / 3rd person).
* **JUMP** (bottom right). **CAM** cycles the camera: 3rd → 1st → 2nd person. **Chart button**: performance overlay. **■**: stop.

## Cameras
* **3rd person**: orbit behind the player, pulled in by a ray cast when a wall is behind the camera; the body turns towards the direction you walk.
* **1st person**: eyes of the capsule; the body is hidden (Player → Hide body in first person); the body follows the view.
* **2nd person**: in front of the player looking back at it. Tank controls: stick left / right turns the body, stick up walks forward (towards the camera), stick down walks back slowly.

## Player properties
walk / run / jump speed, turn speed, capsule (auto-fit from the model bounds, or radius / height), step height, slope limit, start camera, camera distance, field of view, hide body in first person.

## Performance overlay
FPS (smoothed), average / 1 % low FPS and frame times (profiler), draw calls / drawn / culled / lights, physics step ms, bodies, awake bodies, player grounded / speed / camera.

## Animation
The animation system feeds `Grounded`, `VerticalSpeed` and `GroundSpeed` (and `Speed` for controllers that have no `GroundSpeed`, such as the standard humanoid controller) from the character controller.

## Verified vs not
* Verified on the host (`tests/player_tests.cpp`): movement, run speed, wall collision, jump, camera modes, camera ray, body visibility, animation parameters, Collider / Rigidbody removal and restore on Stop, bad input, scene file round trip.
* NOT verified on a device: the joystick / overlay UI and the whole iPhone play-mode layout (compiled in CI only).
* Limits: no sprint / crouch buttons, no gamepad, no camera smoothing, no auto-orbit recentering, one Player per scene (the first visible one), C# scripts do not run on iOS.
