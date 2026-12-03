# Navigation (Stage 9.1)
Code: `engine/navigation/NavMesh.*`, `NavSystem.*`. Tests: `tests/nav_tests.cpp` (ctest `navigation`).

**NavMesh** is a tiled grid (default 32x32 cells of 0.5 m) built by probing an `IGeometrySource` (ground height + normal, headroom). A cell is walkable if there is ground, slope <= `maxSlopeDeg`, and headroom >= `agentHeight`; walkable cells are then eroded by `agentRadius`. Tiles bake lazily inside `bounds` and are evicted LRU above `maxTiles` (large worlds). Dynamic box obstacles invalidate only the tiles they touch. Queries: `findPath` (A*, 8-connected, no corner cutting, step/slope rule per edge, node budget with partial path, line-of-sight smoothing), `nearest`, `sampleHeight`, `lineWalkable`.

**NavSystem** binds a `ScenePhysics` as geometry source (raycasts), syncs `NavObstacle` components, and moves `NavAgent` components (speed, acceleration, turning, stopping distance, snap to ground, repath on obstacle change / blocked path / moving follow target; rigid-body agents move through `teleport`). Status: Idle / Moving / Arrived / Failed / Partial. Scripts: `Navigation.*` (C#) or `nav_*` in `NxHostApi`.

Measured (Debug, g++, this sandbox, not an iPhone): 600 m path with 64-tile eviction about 14.8 ms. Agent test: arrives, never crosses walls, repaths around new obstacles.

Limits: one agent profile and one walkable layer per NavMesh (no bridges over floors, no multi-storey), no off-mesh links, no crowd avoidance between agents, terrain is a ground source only through `CompositeGeometry` in the editor (see TERRAIN.md); no terrain-specific source yet outside the editor (works through physics colliders), editor has no navmesh visual overlay yet.
