#pragma once
// Chunk meshes of a Terrain (CPU, no renderer): one grid per chunk and LOD (vertex stride 1 << lod), normals from the full-resolution field (lighting stays
// continuous across LODs), skirts hide cracks between neighbours of different LOD. Chunk-local positions (origin = chunk corner), UV0 = chunk-local 0..1.
#include "Terrain.h"
#include "../assets/Mesh.h"
namespace nx::terrain {
inline int chunkCount(int resolution,int chunkCells){ return std::max(1,(std::max(2,resolution)-1+chunkCells-1)/std::max(1,chunkCells)); }
struct ChunkInfo { int cx=0, cz=0, cells=0 /*cells along x,z (edge chunks may be smaller)*/; };
// Builds the mesh of chunk (cx,cz). lod 0 = every vertex. Returns false for an invalid chunk. skirt: depth of the border skirts in metres (<=0: automatic).
bool buildChunkMesh(const Terrain& t,int chunkCells,int cx,int cz,int lod,MeshData& out,float skirt=0.f);
// Exact height range of the chunk (all vertices, including the ones LODs skip) in local space.
bool chunkHeightRange(const Terrain& t,int chunkCells,int cx,int cz,float& lo,float& hi);
size_t chunkTriangleCount(int chunkCells,int lod);       // for a full chunk, including skirts
}
