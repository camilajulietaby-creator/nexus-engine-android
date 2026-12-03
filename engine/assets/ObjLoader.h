#pragma once
#include "Mesh.h"
#include "Model.h"
#include <string>
namespace nx {
// Wavefront OBJ: v/vt/vn, negative indices, n-gon fan triangulation, vertex dedup,
// normals generated when absent. Single merged mesh (groups/materials ignored for now).
bool loadObjFromString(const std::string& text, MeshData& out, std::string* err=nullptr);
bool loadObjFromFile(const std::string& path, MeshData& out, std::string* err=nullptr);
// Full OBJ/MTL import (Stage 4): `o`/`g` groups become nodes with their own mesh, `usemtl` splits a group into
// submeshes (primitives), `mtllib` materials (Kd/Ks/Ns/d/Tr/Ke + PBR extension Pr/Pm and map_* textures) map onto
// ModelMaterial. `baseDir` resolves mtllib and texture paths; `mtlLoader` (optional) supplies MTL text for tests.
bool importObjModel(const std::string& path, ModelData& out, std::string* err=nullptr, const ModelImportOptions& opt={});
bool importObjModelFromString(const std::string& objText, const std::string& virtualPath, ModelData& out,
                              std::string* err=nullptr, const ModelImportOptions& opt={});
}
