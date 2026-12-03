#pragma once
// Imported model, CPU side. Produced by the glTF/GLB importer (GltfImporter.h) and the OBJ importer (ObjLoader.h),
// consumed by AssetManager, which turns it into GPU meshes, Material Instances and textures of the existing systems.
// Conventions (same as the engine): right-handed, +Y up, metres, counter-clockwise front faces, UV origin top-left.
#include "Mesh.h"
#include "Image.h"
#include <string>
#include <vector>
namespace nx {
enum class ModelFormat:uint8_t { Unknown, GLTF, GLB, OBJ };
const char* toString(ModelFormat);

// ---- textures / images ----
// An image is either an external file (path, already resolved relative to the model file and percent-decoded)
// or embedded bytes (GLB buffer view, data: URI). `decoded` is filled by decodeModelImages().
struct ModelImage {
  std::string name, uri, mimeType;
  std::string path;                  // external file, empty when embedded
  std::vector<uint8_t> encoded;      // embedded PNG/JPEG/... bytes
  Image decoded; bool decodeAttempted=false; std::string error;
  bool embedded()const{ return path.empty(); }
};
enum class WrapMode:uint8_t { Repeat, ClampToEdge, MirroredRepeat };
struct ModelTextureRef {
  int image=-1;                      // index into ModelData::images; -1 = no texture
  uint32_t texCoord=0;               // UV set (KHR_texture_transform texCoord override already applied)
  bool hasTransform=false; float offset[2]={0,0}, scale[2]={1,1}, rotation=0;   // KHR_texture_transform
  WrapMode wrapS=WrapMode::Repeat, wrapT=WrapMode::Repeat;                      // glTF sampler (informational, see docs)
  bool valid()const{ return image>=0; }
};

// ---- materials (glTF metallic-roughness semantics; factors are linear) ----
enum class ModelAlphaMode:uint8_t { Opaque, Mask, Blend };
struct ModelMaterial {
  std::string name;
  float baseColor[4]={1,1,1,1}; float metallic=1, roughness=1;            // glTF defaults
  float emissive[3]={0,0,0}; float emissiveStrength=1;                    // KHR_materials_emissive_strength
  float normalScale=1, occlusionStrength=1, alphaCutoff=.5f;
  float specular=.5f;                                                     // engine "Specular" (F0 = 0.08*specular), from IOR/KHR_materials_specular
  ModelAlphaMode alphaMode=ModelAlphaMode::Opaque; bool doubleSided=false, unlit=false;
  ModelTextureRef baseColorTex, metallicRoughnessTex /*G=rough,B=metal*/, normalTex, occlusionTex /*R*/, emissiveTex;
  ModelTextureRef metallicTex, roughnessTex;                             // single-channel (R) maps, used by OBJ/MTL PBR extension
};

// ---- geometry ----
struct ModelPrimitive {              // a submesh: one draw call with one material
  MeshData mesh; int material=-1;    // -1 = default material (glTF spec default: white, metallic 1, roughness 1)
  std::string name;                  // OBJ: "group/material"; glTF: "<mesh name>#<primitive index>"
};
struct ModelMesh { std::string name; std::vector<ModelPrimitive> primitives; AABB bounds{}; };

// ---- hierarchy ----
struct ModelNode {
  std::string name; int parent=-1; std::vector<int> children;
  Vec3 translation{}; Quat rotation{}; Vec3 scale{1,1,1};                // local TRS (decomposed when the source used a matrix)
  Mat4 local;                                                             // exact local matrix from the source
  bool fromMatrix=false, matrixIsTRS=true;                                // matrixIsTRS=false: shear/non-orthogonal, TRS is approximate
  int mesh=-1, skin=-1;
};

// ---- skinning ----
struct ModelSkin {
  std::string name; std::vector<int> joints;                             // node indices; SkinVertex::joints index this array
  std::vector<Mat4> inverseBindMatrices;                                 // one per joint (identity if the source had none)
  int skeleton=-1;                                                        // optional common root node
};

// ---- animation (data only; no playback in Stage 4) ----
enum class AnimationPath:uint8_t { Translation, Rotation, Scale, Weights };
enum class Interpolation:uint8_t { Linear, Step, CubicSpline };
const char* toString(AnimationPath); const char* toString(Interpolation);
struct AnimationSampler {
  std::vector<float> times;          // seconds, strictly increasing (validated)
  std::vector<float> values;         // keyframe values, `components` floats each; CubicSpline: (in-tangent, value, out-tangent) per key
  uint32_t components=0; Interpolation interpolation=Interpolation::Linear;
};
struct AnimationChannel { int sampler=-1; int node=-1; AnimationPath path=AnimationPath::Translation; };
struct ModelAnimation { std::string name; std::vector<AnimationSampler> samplers; std::vector<AnimationChannel> channels; float duration=0; };

struct ModelData {
  std::string name, sourcePath; ModelFormat format=ModelFormat::Unknown;
  std::vector<ModelMesh> meshes; std::vector<ModelMaterial> materials; std::vector<ModelImage> images;
  std::vector<ModelNode> nodes; std::vector<int> roots;                  // roots: nodes of the default scene
  std::vector<ModelSkin> skins; std::vector<ModelAnimation> animations;
  AABB bounds{};                                                          // all mesh instances of the default scene, model space
  std::vector<std::string> warnings;                                      // non-fatal issues (unsupported features, missing textures...)

  Mat4 nodeWorld(int node)const;                                          // product of local matrices up to the root
  size_t vertexCount()const; size_t triangleCount()const;
  void computeBounds();                                                   // per-mesh bounds + scene bounds through the hierarchy
  void releaseGeometry(bool keepSkinned=false);                           // frees vertex/index arrays, keeps structure + bounds (keepSkinned: primitives with joint weights stay, Stage 7)
};

// Splits an affine matrix into T*R*S. Returns false if it has shear / projective terms (result is then the closest TRS).
bool decomposeTRS(const Mat4& m,Vec3& t,Quat& r,Vec3& s);
// Decodes every image (files and embedded bytes) on the calling thread; failures become warnings. Thread-safe per model.
void decodeModelImages(ModelData& model);

enum class ModelFileType:uint8_t { Unknown, GLTF, GLB, OBJ };
ModelFileType detectModelFile(const std::string& path,const uint8_t* head,size_t headSize);
struct ModelImportOptions { bool decodeImages=true; bool generateTangents=true; };
// Dispatches by content (GLB magic) and extension (.gltf/.glb/.obj). Returns false with *err on fatal errors.
bool importModel(const std::string& path,ModelData& out,std::string* err=nullptr,const ModelImportOptions& opt={});
}
