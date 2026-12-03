#pragma once
// Stage 10.2 geometry optimisation (CPU, deterministic, no GPU): vertex welding (indexing), vertex-cache reordering (Tipsify, Sander et al. 2007),
// vertex-fetch reordering and vertex-clustering simplification used to generate automatic LOD levels. ACMR is measured with a simulated FIFO cache,
// so the benefit of the reordering is a number computed here, not an estimate (real GPU vertex-cache behaviour varies per device).
#include "Mesh.h"
#include <cstddef>
#include <vector>
namespace nx {
struct MeshOptStats { size_t verticesBefore=0, verticesAfter=0, trianglesBefore=0, trianglesAfter=0; float acmrBefore=0.f, acmrAfter=0.f; size_t bytesBefore=0, bytesAfter=0; };

// Average cache misses per triangle with a FIFO post-transform cache of `cacheSize` entries (3.0 = no reuse, ~0.5 = ideal for large regular meshes).
float computeAcmr(const std::vector<uint32_t>& indices,uint32_t cacheSize=16);
// Merges vertices with identical attributes (position/normal/uv within `eps`, and skin data when present). Removes degenerate and out-of-range triangles. Returns merged vertex count.
size_t weldVertices(MeshData& m,float eps=1e-6f);
// Reorders triangles for post-transform cache locality (Tipsify). Triangle set is unchanged.
void optimizeVertexCache(MeshData& m,uint32_t cacheSize=16);
// Reorders vertices by first use so vertex fetches are (nearly) sequential; remaps indices and skin data. Unused vertices are dropped.
void optimizeVertexFetch(MeshData& m);
// weld -> cache -> fetch. Safe on empty/invalid meshes (returns zeroed stats).
MeshOptStats optimizeMesh(MeshData& m,uint32_t cacheSize=16);

struct SimplifyStats { size_t trianglesBefore=0, trianglesAfter=0, verticesBefore=0, verticesAfter=0; float cellSize=0.f; float maxDeviation=0.f; };
// Vertex-clustering simplification: the bounding box is divided into a uniform grid, every cluster of vertices collapses to one (average position,
// normalised average normal, uv of the member nearest to the average), degenerate triangles disappear. The grid cell is searched so that the result has about
// ratio * triangles (0<ratio<1). Not UV-seam or border aware (acceptable for distant LODs); bounds are copied from the input so culling stays stable across levels.
// Skinned meshes are not supported (returns the input unchanged).
MeshData simplifyMesh(const MeshData& m,float ratio,SimplifyStats* stats=nullptr);
// Convenience: LOD chain; ratios are relative to the original triangle count (e.g. {.5,.25,.1}). Levels that would not shrink the mesh by at least 10 % or drop below `minTriangles` are omitted.
std::vector<MeshData> generateLodChain(const MeshData& m,const std::vector<float>& ratios,uint32_t minTriangles=24);
}
