#include "Project.h"
#include <algorithm>
#include <cctype>
#include <filesystem>
namespace nx::editor {
namespace fs=std::filesystem;
const char* toString(AssetKind k){ switch(k){ case AssetKind::Model: return "model"; case AssetKind::Texture: return "texture"; case AssetKind::Material: return "material";
  case AssetKind::Scene: return "scene"; case AssetKind::Resource: return "resource"; default: return "other"; } }
static std::string lower(std::string s){ for(char& c:s) c=(char)std::tolower((unsigned char)c); return s; }
bool Project::open(const std::string& root,std::string* err){
  std::error_code ec; fs::path r=fs::absolute(fs::path(root),ec);
  fs::create_directories(r/"Assets",ec); if(ec){ if(err)*err="cannot create "+(r/"Assets").string(); return false; }
  fs::create_directories(r/"Scenes",ec); if(ec){ if(err)*err="cannot create "+(r/"Scenes").string(); return false; }
  root_=r.lexically_normal().generic_string(); while(root_.size()>1&&root_.back()=='/') root_.pop_back(); return true;
}
std::string Project::abs(const std::string& rel)const{ return (fs::path(root_)/rel).lexically_normal().generic_string(); }
AssetKind Project::classify(const std::string& path){
  std::string e=lower(fs::path(path).extension().string());
  if(e==".glb"||e==".gltf"||e==".obj") return AssetKind::Model;
  if(e==".png"||e==".jpg"||e==".jpeg"||e==".tga"||e==".bmp") return AssetKind::Texture;
  if(e==kMaterialExt) return AssetKind::Material;
  if(e==kSceneExt) return AssetKind::Scene;
  if(e==".bin"||e==".mtl") return AssetKind::Resource;           // dependencies of imported models
  return AssetKind::Other;
}
std::vector<AssetEntry> Project::scan()const{
  std::vector<AssetEntry> out; if(!isOpen()) return out; std::error_code ec;
  for(const char* dir:{"Assets","Scenes"}){
    fs::path base=fs::path(root_)/dir; if(!fs::is_directory(base,ec)) continue;
    for(fs::recursive_directory_iterator it(base,fs::directory_options::skip_permission_denied,ec),end;!ec&&it!=end;it.increment(ec)){
      if(!it->is_regular_file(ec)) continue;
      std::string name=it->path().filename().string();
      if(name.size()>4&&name.substr(name.size()-4)==".tmp") continue;
      AssetEntry a; a.path=it->path().lexically_relative(root_).generic_string(); a.name=name; a.kind=classify(name); a.size=(uint64_t)it->file_size(ec); out.push_back(a); }
  }
  std::sort(out.begin(),out.end(),[](const AssetEntry& a,const AssetEntry& b){ return a.path<b.path; }); return out;
}
std::string Project::uniquePath(const std::string& relDir,const std::string& stem,const std::string& ext)const{
  std::error_code ec; for(int i=0;i<100000;i++){ std::string n=stem+(i?" "+std::to_string(i):"")+ext; std::string rel=relDir+"/"+n; if(!fs::exists(abs(rel),ec)) return rel; } return relDir+"/"+stem+ext; }
std::string Project::importModelFiles(const std::string& src,std::string* err)const{
  if(!isOpen()){ if(err)*err="no project open"; return ""; }
  std::error_code ec; fs::path sp(src);
  if(!fs::is_regular_file(sp,ec)){ if(err)*err="file not found: "+src; return ""; }
  if(classify(src)!=AssetKind::Model){ if(err)*err="not a supported model file (.glb, .gltf, .obj): "+src; return ""; }
  std::string stem=sp.stem().string(); for(char& c:stem) if(c=='/'||c=='\\') c='_';
  std::string relDir; for(int i=0;i<100000;i++){ relDir="Assets/Models/"+stem+(i?" "+std::to_string(i):""); if(!fs::exists(abs(relDir),ec)) break; }
  fs::path dst=fs::path(abs(relDir)); fs::create_directories(dst,ec); if(ec){ if(err)*err="cannot create "+dst.string(); return ""; }
  bool single=lower(sp.extension().string())==".glb";
  if(single){ fs::copy_file(sp,dst/sp.filename(),ec); if(ec){ if(err)*err="copy failed: "+ec.message(); fs::remove_all(dst,ec); return ""; } }
  else {                                                              // .gltf/.obj: external buffers, .mtl and textures live next to / below the file
    size_t files=0; uint64_t bytes=0; const size_t kMaxFiles=4000; const uint64_t kMaxBytes=512ull<<20;
    for(fs::recursive_directory_iterator it(sp.parent_path(),fs::directory_options::skip_permission_denied,ec),end;!ec&&it!=end;it.increment(ec)){
      if(!it->is_regular_file(ec)) continue;
      if(++files>kMaxFiles||(bytes+=it->file_size(ec))>kMaxBytes){ if(err)*err="source folder too large to import; put the model in its own folder"; fs::remove_all(dst,ec); return ""; }
      fs::path rel=it->path().lexically_relative(sp.parent_path()); fs::create_directories((dst/rel).parent_path(),ec);
      fs::copy_file(it->path(),dst/rel,fs::copy_options::overwrite_existing,ec);
      if(ec){ if(err)*err="copy failed: "+ec.message(); fs::remove_all(dst,ec); return ""; } }
  }
  return (fs::path(relDir)/sp.filename()).generic_string();
}
}
