# cgltf (vendored)
- Upstream: https://github.com/jkuhlmann/cgltf
- Version: tag `v1.15`, commit `360db1a95480fe102ae9c69b27c5d101167ff5ba` (2025-02-09)
- Files: `cgltf.h` (unmodified; sha256 e378a21c084bf1f288bb799de827bb26906efb024255f1ecf1705ea13f11c6ec), `LICENSE`
- License: MIT (see LICENSE). Single-header C99 glTF 2.0 / GLB parser; no allocations outside the configurable allocator,
  no global state, no platform dependencies beyond libc (fopen) -> builds for iOS arm64.
- Used by: engine/assets/GltfImporter.cpp (the only translation unit that defines CGLTF_IMPLEMENTATION).
- Not used: cgltf_write.h, Draco / meshopt decoding (not vendored).
