#pragma once
// glTF 2.0 importer (.gltf with external / data: URI buffers and .glb), built on the vendored cgltf parser
// (third_party/cgltf, MIT). Converts to the engine's ModelData; see docs/ASSETS.md for the supported feature list.
#include "Model.h"
namespace nx {
// Supported required extensions: KHR_texture_transform, KHR_materials_emissive_strength, KHR_materials_unlit,
// KHR_materials_ior, KHR_materials_specular, KHR_mesh_quantization. Any other entry in extensionsRequired fails the import.
bool importGltf(const std::string& path,ModelData& out,std::string* err=nullptr,const ModelImportOptions& opt={});
// `virtualPath` is used to name the model and to resolve relative URIs (external .bin / images).
bool importGltfFromMemory(const uint8_t* data,size_t size,const std::string& virtualPath,ModelData& out,
                          std::string* err=nullptr,const ModelImportOptions& opt={});
}
