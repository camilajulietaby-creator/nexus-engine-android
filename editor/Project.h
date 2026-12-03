#pragma once
// Editor project folder: <root>/Assets (models, textures, materials) and <root>/Scenes. All references stored in scenes are
// project-relative with forward slashes, so a project folder can be moved or zipped.
#include <cstdint>
#include <string>
#include <vector>
namespace nx::editor {
enum class AssetKind:uint8_t { Model, Texture, Material, Scene, Resource, Other };
const char* toString(AssetKind);
struct AssetEntry { std::string path, name; AssetKind kind=AssetKind::Other; uint64_t size=0; };
constexpr const char* kSceneExt=".nxscene";
constexpr const char* kMaterialExt=".nxmat";
class Project {
public:
  bool open(const std::string& root,std::string* err=nullptr);        // creates Assets/ and Scenes/ when missing
  bool isOpen()const{ return !root_.empty(); }
  const std::string& root()const{ return root_; }
  std::string abs(const std::string& rel)const;
  static AssetKind classify(const std::string& path);                   // by extension (case-insensitive)
  std::vector<AssetEntry> scan()const;                                  // Assets/ and Scenes/ recursively, sorted by path
  // Copies a model (and its dependencies: .gltf/.obj -> the whole source folder) into Assets/Models/<name>/. Returns the
  // project-relative path of the model file, or "" with *err. Never overwrites: a unique folder name is chosen.
  std::string importModelFiles(const std::string& absSource,std::string* err=nullptr)const;
  std::string uniquePath(const std::string& relDir,const std::string& stem,const std::string& ext)const;   // "Assets/Materials","Mat",".nxmat" -> first free name
private:
  std::string root_;
};
}
