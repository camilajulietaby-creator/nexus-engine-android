#include "Model.h"
#include "GltfImporter.h"
#include "ObjLoader.h"
#include <algorithm>
#include <cctype>
#include <cstring>
#include <filesystem>
#include <fstream>
namespace nx {
const char* toString(ModelFormat f){ switch(f){ case ModelFormat::GLTF: return "glTF"; case ModelFormat::GLB: return "GLB"; case ModelFormat::OBJ: return "OBJ"; default: return "unknown"; } }
const char* toString(AnimationPath p){ switch(p){ case AnimationPath::Translation: return "translation"; case AnimationPath::Rotation: return "rotation";
  case AnimationPath::Scale: return "scale"; default: return "weights"; } }
const char* toString(Interpolation i){ switch(i){ case Interpolation::Linear: return "LINEAR"; case Interpolation::Step: return "STEP"; default: return "CUBICSPLINE"; } }

Mat4 ModelData::nodeWorld(int n)const{
  Mat4 m; int guard=0;
  for(int i=n; i>=0 && i<(int)nodes.size() && guard<=(int)nodes.size(); i=nodes[i].parent, guard++) m=nodes[i].local*m;
  return m;
}
size_t ModelData::vertexCount()const{ size_t n=0; for(auto& m:meshes) for(auto& p:m.primitives) n+=p.mesh.vertices.size(); return n; }
size_t ModelData::triangleCount()const{ size_t n=0; for(auto& m:meshes) for(auto& p:m.primitives) n+=p.mesh.indices.size()/3; return n; }
void ModelData::computeBounds(){
  for(ModelMesh& m:meshes){
    bool any=false; AABB b{};
    for(ModelPrimitive& p:m.primitives){ if(p.mesh.vertices.empty()) continue;
      const AABB& pb=p.mesh.bounds;
      if(!any){ b=pb; any=true; }
      else { b.min={std::min(b.min.x,pb.min.x),std::min(b.min.y,pb.min.y),std::min(b.min.z,pb.min.z)};
             b.max={std::max(b.max.x,pb.max.x),std::max(b.max.y,pb.max.y),std::max(b.max.z,pb.max.z)}; } }
    m.bounds=b;
  }
  bool any=false; AABB sb{};
  // iterative walk over the default scene (node graph is validated acyclic by the importers)
  std::vector<std::pair<int,Mat4>> stack; for(int r:roots) stack.push_back({r,nodes[r].local});
  while(!stack.empty()){
    auto [n,w]=stack.back(); stack.pop_back();
    const ModelNode& nd=nodes[n];
    if(nd.mesh>=0 && !meshes[nd.mesh].primitives.empty()){
      AABB wb=meshes[nd.mesh].bounds.transformed(w);
      if(!any){ sb=wb; any=true; }
      else { sb.min={std::min(sb.min.x,wb.min.x),std::min(sb.min.y,wb.min.y),std::min(sb.min.z,wb.min.z)};
             sb.max={std::max(sb.max.x,wb.max.x),std::max(sb.max.y,wb.max.y),std::max(sb.max.z,wb.max.z)}; }
    }
    for(int c:nd.children) stack.push_back({c,w*nodes[c].local});
  }
  bounds=sb;
}
void ModelData::releaseGeometry(bool keepSkinned){
  for(ModelMesh& m:meshes) for(ModelPrimitive& p:m.primitives){
    if(keepSkinned&&!p.mesh.skin.empty()) continue;
    std::vector<Vertex>().swap(p.mesh.vertices); std::vector<uint32_t>().swap(p.mesh.indices); std::vector<SkinVertex>().swap(p.mesh.skin); }
  for(ModelImage& i:images){ i.decoded=Image{}; std::vector<uint8_t>().swap(i.encoded); }
}

bool decomposeTRS(const Mat4& m,Vec3& t,Quat& r,Vec3& s){
  t={m.at(0,3),m.at(1,3),m.at(2,3)};
  Vec3 c0{m.at(0,0),m.at(1,0),m.at(2,0)}, c1{m.at(0,1),m.at(1,1),m.at(2,1)}, c2{m.at(0,2),m.at(1,2),m.at(2,2)};
  s={length(c0),length(c1),length(c2)};
  if(dot(cross(c0,c1),c2)<0) s.x=-s.x;                       // reflection: carried by a negative X scale
  bool ok=std::fabs(m.at(3,0))<1e-6f&&std::fabs(m.at(3,1))<1e-6f&&std::fabs(m.at(3,2))<1e-6f&&std::fabs(m.at(3,3)-1.f)<1e-6f;
  if(std::fabs(s.x)<1e-12f||s.y<1e-12f||s.z<1e-12f){ r=Quat{}; return false; }
  c0=c0*(1.f/s.x); c1=c1*(1.f/s.y); c2=c2*(1.f/s.z);
  if(std::fabs(dot(c0,c1))>1e-3f||std::fabs(dot(c0,c2))>1e-3f||std::fabs(dot(c1,c2))>1e-3f) ok=false;   // shear
  // rotation matrix (columns c0,c1,c2) -> quaternion (Shepperd)
  float m00=c0.x,m10=c0.y,m20=c0.z,m01=c1.x,m11=c1.y,m21=c1.z,m02=c2.x,m12=c2.y,m22=c2.z, tr=m00+m11+m22;
  if(tr>0){ float k=std::sqrt(tr+1.f)*2.f; r={(m21-m12)/k,(m02-m20)/k,(m10-m01)/k,.25f*k}; }
  else if(m00>m11&&m00>m22){ float k=std::sqrt(1.f+m00-m11-m22)*2.f; r={.25f*k,(m01+m10)/k,(m02+m20)/k,(m21-m12)/k}; }
  else if(m11>m22){ float k=std::sqrt(1.f+m11-m00-m22)*2.f; r={(m01+m10)/k,.25f*k,(m12+m21)/k,(m02-m20)/k}; }
  else { float k=std::sqrt(1.f+m22-m00-m11)*2.f; r={(m02+m20)/k,(m12+m21)/k,.25f*k,(m10-m01)/k}; }
  float l=std::sqrt(r.x*r.x+r.y*r.y+r.z*r.z+r.w*r.w); if(l>0){ r.x/=l; r.y/=l; r.z/=l; r.w/=l; }
  return ok;
}

void decodeModelImages(ModelData& model){
  for(size_t i=0;i<model.images.size();i++){
    ModelImage& im=model.images[i]; if(im.decodeAttempted) continue; im.decodeAttempted=true;
    std::string err; bool ok= im.embedded() ? (!im.encoded.empty()&&decodeImage(im.encoded.data(),im.encoded.size(),im.decoded,&err))
                                            : loadImageFile(im.path,im.decoded,&err);
    if(im.embedded()&&im.encoded.empty()&&err.empty()) err="no image data";
    if(!ok){ im.error=err; model.warnings.push_back("image "+std::to_string(i)+(im.name.empty()?"":" '"+im.name+"'")+" not loaded ("+err+"); slot falls back to default texture"); }
    else std::vector<uint8_t>().swap(im.encoded);              // decoded pixels replace the compressed bytes
  }
}

static std::string lowerExt(const std::string& p){
  size_t d=p.find_last_of('.'), s=p.find_last_of("/\\");
  if(d==std::string::npos||(s!=std::string::npos&&d<s)) return {};
  std::string e=p.substr(d+1); for(char& c:e) c=(char)std::tolower((unsigned char)c); return e;
}
ModelFileType detectModelFile(const std::string& path,const uint8_t* head,size_t n){
  if(n>=4&&std::memcmp(head,"glTF",4)==0) return ModelFileType::GLB;
  std::string e=lowerExt(path);
  if(e=="glb") return ModelFileType::GLB;
  if(e=="gltf") return ModelFileType::GLTF;
  if(e=="obj") return ModelFileType::OBJ;
  return ModelFileType::Unknown;
}
bool importModel(const std::string& path,ModelData& out,std::string* err,const ModelImportOptions& opt){
  uint8_t head[4]={0,0,0,0}; size_t n=0;
  { std::error_code ec; if(!std::filesystem::is_regular_file(std::filesystem::path(path),ec)){ out=ModelData{}; if(err)*err="cannot open "+path; return false; }
    std::ifstream f(path,std::ios::binary); if(!f){ out=ModelData{}; if(err)*err="cannot open "+path; return false; }
    f.read((char*)head,4); n=(size_t)f.gcount(); }
  switch(detectModelFile(path,head,n)){
    case ModelFileType::GLB: case ModelFileType::GLTF: return importGltf(path,out,err,opt);
    case ModelFileType::OBJ: return importObjModel(path,out,err,opt);
    default: out=ModelData{}; if(err)*err="unsupported model format: "+path+" (expected .gltf, .glb or .obj)"; return false;
  }
}
}
