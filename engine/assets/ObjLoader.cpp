#include "ObjLoader.h"
#include "../core/FileIO.h"
#include <sstream>
#include <fstream>
#include <iterator>
#include <map>
#include <unordered_map>
#include <tuple>
#include <cmath>
#include <cctype>
#include <algorithm>
namespace nx {
namespace {
std::string dirOf(const std::string& p){ size_t s=p.find_last_of("/\\"); return s==std::string::npos?std::string():p.substr(0,s+1); }
std::string stemOf(const std::string& p){ size_t s=p.find_last_of("/\\"); std::string f=s==std::string::npos?p:p.substr(s+1); size_t d=f.find_last_of('.'); return d==std::string::npos?f:f.substr(0,d); }
std::string trim(const std::string& s){ size_t b=s.find_first_not_of(" \t\r\n"), e=s.find_last_not_of(" \t\r\n"); return b==std::string::npos?std::string():s.substr(b,e-b+1); }
bool readFile(const std::string& path,std::string& out){ return readWholeFile(path,out); }
// Joins "\"-continued lines and splits on \n (handles \r\n).
std::vector<std::string> logicalLines(const std::string& text){
  std::vector<std::string> lines; std::string cur; std::istringstream in(text); std::string l;
  while(std::getline(in,l)){ if(!l.empty()&&l.back()=='\r') l.pop_back();
    if(!l.empty()&&l.back()=='\\'){ l.pop_back(); cur+=l+" "; lines.push_back(std::string()); continue; }   // keep line numbering
    cur+=l; lines.push_back(cur); cur.clear(); }
  if(!cur.empty()) lines.push_back(cur);
  return lines;
}
struct KeyHash { size_t operator()(const std::tuple<int,int,int>& k)const{
  return (size_t)std::get<0>(k)*73856093u ^ (size_t)(std::get<1>(k)+1)*19349663u ^ (size_t)(std::get<2>(k)+1)*83492791u; } };

struct MtlParser {
  ModelData& model; std::string baseDir; std::map<std::string,int>& byName; std::map<std::string,int> imageByPath;
  int imageFor(const std::string& rawPath){
    std::string p=rawPath; std::replace(p.begin(),p.end(),'\\','/');
    std::string full=(!p.empty()&&p[0]=='/')?p:baseDir+p;
    auto it=imageByPath.find(full); if(it!=imageByPath.end()) return it->second;
    ModelImage im; im.uri=p; im.path=full; im.name=p; model.images.push_back(std::move(im));
    int i=(int)model.images.size()-1; imageByPath[full]=i; return i;
  }
  // map_xx [-options args] filename  (filename may contain spaces)
  ModelTextureRef texture(std::istringstream& ls,float* bumpScale,int lineNo,const std::string& file){
    std::vector<std::string> tok; std::string t; while(ls>>t) tok.push_back(t);
    ModelTextureRef r; size_t i=0;
    auto num=[&](size_t k,float def){ if(k<tok.size()){ try{ return std::stof(tok[k]); }catch(...){} } return def; };
    while(i<tok.size()&&tok[i].size()>1&&tok[i][0]=='-'&&!std::isdigit((unsigned char)tok[i][1])){
      const std::string& o=tok[i];
      if(o=="-bm"){ if(bumpScale) *bumpScale=num(i+1,1.f); i+=2; }
      else if(o=="-o"||o=="-s"||o=="-t"){ float* dst= o=="-o"?r.offset:(o=="-s"?r.scale:nullptr);
        size_t k=i+1; int n=0; float vals[3]; while(k<tok.size()&&n<3){ try{ size_t used=0; vals[n]=std::stof(tok[k],&used); if(used!=tok[k].size()) break; }catch(...){ break; } n++; k++; }
        if(dst&&n>=2){ dst[0]=vals[0]; dst[1]=vals[1]; r.hasTransform=true; }
        i=k; }
      else if(o=="-mm") i+=3;
      else if(o=="-blendu"||o=="-blendv"||o=="-cc"||o=="-clamp"||o=="-imfchan"||o=="-texres"||o=="-boost"||o=="-type") i+=2;
      else { model.warnings.push_back(file+":"+std::to_string(lineNo)+": unknown texture option "+o); i++; }
    }
    std::string name; for(size_t k=i;k<tok.size();k++){ if(!name.empty()) name+=' '; name+=tok[k]; }
    if(name.empty()){ model.warnings.push_back(file+":"+std::to_string(lineNo)+": texture statement without file name"); return r; }
    r.image=imageFor(name); return r;
  }
  void parse(const std::string& text,const std::string& file){
    ModelMaterial* m=nullptr; int ln=0; bool hasPr=false;
    std::vector<std::string> lines=logicalLines(text);
    for(const std::string& line:lines){
      ln++; std::istringstream ls(line); std::string tag; if(!(ls>>tag)||tag[0]=='#') continue;
      if(tag=="newmtl"){ std::string n; std::getline(ls,n); n=trim(n);
        ModelMaterial mm; mm.name=n; mm.metallic=0; mm.roughness=.5f;    // OBJ is not PBR: dielectric defaults
        model.materials.push_back(mm); m=&model.materials.back(); byName[n]=(int)model.materials.size()-1; hasPr=false; continue; }
      if(!m) continue;
      float a=0,b=0,c=0;
      if(tag=="Kd"){ if(ls>>a>>b>>c){ m->baseColor[0]=a; m->baseColor[1]=b; m->baseColor[2]=c; } }
      else if(tag=="Ke"){ if(ls>>a>>b>>c){ m->emissive[0]=a; m->emissive[1]=b; m->emissive[2]=c; } }
      else if(tag=="d"){ if(ls>>a){ m->baseColor[3]=std::min(1.f,std::max(0.f,a)); } }
      else if(tag=="Tr"){ if(ls>>a){ m->baseColor[3]=std::min(1.f,std::max(0.f,1.f-a)); } }
      else if(tag=="Ns"){ if(ls>>a&&!hasPr) m->roughness=std::min(1.f,std::sqrt(2.f/(std::max(0.f,a)+2.f))); }   // Blinn-Phong exponent -> GGX roughness
      else if(tag=="Pr"){ if(ls>>a){ m->roughness=std::min(1.f,std::max(0.f,a)); hasPr=true; } }
      else if(tag=="Pm"){ if(ls>>a){ m->metallic=std::min(1.f,std::max(0.f,a)); } }
      else if(tag=="map_Kd") m->baseColorTex=texture(ls,nullptr,ln,file);
      else if(tag=="map_Bump"||tag=="map_bump"||tag=="bump"||tag=="norm"){ float s=1.f; m->normalTex=texture(ls,&s,ln,file); m->normalScale=s; }
      else if(tag=="map_Ke"){ m->emissiveTex=texture(ls,nullptr,ln,file); if(m->emissive[0]==0&&m->emissive[1]==0&&m->emissive[2]==0) m->emissive[0]=m->emissive[1]=m->emissive[2]=1.f; }
      else if(tag=="map_Pr") m->roughnessTex=texture(ls,nullptr,ln,file);
      else if(tag=="map_Pm") m->metallicTex=texture(ls,nullptr,ln,file);
      else if(tag=="map_d") model.warnings.push_back(file+": map_d ignored (use the alpha channel of map_Kd)");
    }
    for(ModelMaterial& mm:model.materials) if(mm.baseColor[3]<1.f) mm.alphaMode=ModelAlphaMode::Blend;
  }
};

struct Prim { ModelPrimitive prim; std::unordered_map<std::tuple<int,int,int>,uint32_t,KeyHash> cache; bool anyNormals=false, anyMissingNormal=false, anyUV=false; };
struct Group { std::string name; std::vector<Prim> prims; std::map<int,size_t> byMaterial; };
}

bool importObjModelFromString(const std::string& text,const std::string& virtualPath,ModelData& out,std::string* err,const ModelImportOptions& opt){
  out=ModelData{}; out.format=ModelFormat::OBJ; out.sourcePath=virtualPath; out.name=stemOf(virtualPath);
  const std::string baseDir=dirOf(virtualPath);
  std::map<std::string,int> matByName; MtlParser mtl{out,baseDir,matByName,{}};
  std::vector<Vec3> P,N; std::vector<float> UV;
  std::vector<Group> groups; std::map<std::string,size_t> groupByName;
  std::string curGroup=out.name.empty()?"default":out.name; int curMat=-1; bool colorsWarned=false;
  int ln=0;
  auto fail=[&](const std::string& m){ out=ModelData{}; if(err)*err=(virtualPath.empty()?std::string():virtualPath+": ")+"line "+std::to_string(ln)+": "+m; return false; };
  auto resolve=[](long i,size_t n)->long{ return i>0? i-1 : (i<0? (long)n+i : -1); };
  auto group=[&]()->Group&{ auto it=groupByName.find(curGroup);
    if(it==groupByName.end()){ groups.push_back(Group{curGroup,{},{}}); it=groupByName.emplace(curGroup,groups.size()-1).first; }
    return groups[it->second]; };
  try{
  for(const std::string& line:logicalLines(text)){
    ln++; std::istringstream ls(line); std::string tag; if(!(ls>>tag)||tag[0]=='#') continue;
    if(tag=="v"){ Vec3 p; if(!(ls>>p.x>>p.y>>p.z)) return fail("bad v"); float extra; int k=0; while(ls>>extra) k++;
      if(k>=3&&!colorsWarned){ out.warnings.push_back("OBJ vertex colours ignored"); colorsWarned=true; }
      P.push_back(p); }
    else if(tag=="vn"){ Vec3 n; if(!(ls>>n.x>>n.y>>n.z)) return fail("bad vn"); N.push_back(n); }
    else if(tag=="vt"){ float u=0,v=0; if(!(ls>>u)) return fail("bad vt"); ls>>v; UV.push_back(u); UV.push_back(1.f-v); }   // OBJ origin bottom-left
    else if(tag=="o"||tag=="g"){ std::string n; std::getline(ls,n); n=trim(n); curGroup=n.empty()?"default":n; }
    else if(tag=="usemtl"){ std::string n; std::getline(ls,n); n=trim(n); auto it=matByName.find(n);
      if(it==matByName.end()){ out.warnings.push_back("line "+std::to_string(ln)+": unknown material '"+n+"', default material used"); curMat=-1; }
      else curMat=it->second; }
    else if(tag=="mtllib"){ std::string n; std::getline(ls,n); n=trim(n);
      if(baseDir.empty()&&virtualPath.empty()){ out.warnings.push_back("mtllib '"+n+"' ignored (no base path)"); continue; }
      std::string p=n; std::replace(p.begin(),p.end(),'\\','/'); std::string txt;
      if(readFile(baseDir+p,txt)) mtl.parse(txt,p);
      else out.warnings.push_back("material library not found: "+baseDir+p); }
    else if(tag=="f"){
      Group& g=group(); auto bm=g.byMaterial.find(curMat);
      if(bm==g.byMaterial.end()){ Prim pr; pr.prim.material=curMat;
        pr.prim.name=g.name+"/"+(curMat>=0?out.materials[curMat].name:std::string("default"));
        g.prims.push_back(std::move(pr)); bm=g.byMaterial.emplace(curMat,g.prims.size()-1).first; }
      Prim& pr=g.prims[bm->second]; MeshData& m=pr.prim.mesh;
      std::vector<uint32_t> face; std::string tok;
      while(ls>>tok){
        long vi=0,ti=0,ni=0; size_t a=tok.find('/');
        try{
          vi=std::stol(tok.substr(0,a));
          if(a!=std::string::npos){ size_t b=tok.find('/',a+1);
            std::string t=tok.substr(a+1,b==std::string::npos?std::string::npos:b-a-1);
            if(!t.empty()) ti=std::stol(t);
            if(b!=std::string::npos && b+1<tok.size()) ni=std::stol(tok.substr(b+1)); }
        }catch(...){ return fail("bad face index"); }
        long pv=resolve(vi,P.size()),pt=ti?resolve(ti,UV.size()/2):-1,pn=ni?resolve(ni,N.size()):-1;
        if(pv<0||pv>=(long)P.size()) return fail("position index out of range");
        if(ti&&(pt<0||pt>=(long)(UV.size()/2))) return fail("uv index out of range");
        if(ni&&(pn<0||pn>=(long)N.size())) return fail("normal index out of range");
        auto key=std::make_tuple((int)pv,(int)pt,(int)pn); auto it=pr.cache.find(key);
        if(it==pr.cache.end()){
          Vertex v{P[pv].x,P[pv].y,P[pv].z,0,0,0,0,0};
          if(pt>=0){ v.u=UV[pt*2]; v.v=UV[pt*2+1]; pr.anyUV=true; }
          if(pn>=0){ Vec3 nn=normalize(N[pn]); v.nx=nn.x; v.ny=nn.y; v.nz=nn.z; pr.anyNormals=true; } else pr.anyMissingNormal=true;
          if(m.vertices.size()>=(1u<<24)) return fail("too many vertices");
          it=pr.cache.emplace(key,(uint32_t)m.vertices.size()).first; m.vertices.push_back(v);
        }
        face.push_back(it->second);
      }
      if(face.size()<3) return fail("face with <3 vertices");
      for(size_t i=1;i+1<face.size();i++){ m.indices.push_back(face[0]); m.indices.push_back(face[i]); m.indices.push_back(face[i+1]); }
    }
    // l, p, s, vp, curv, surf, cstype, ...: not used for triangle meshes
  }
  }catch(const std::bad_alloc&){ return fail("out of memory"); }
  for(Group& g:groups){
    ModelMesh mesh; mesh.name=g.name;
    for(Prim& pr:g.prims){ MeshData& m=pr.prim.mesh; if(m.indices.empty()) continue;
      m.uvSetCount=pr.anyUV?1:0;
      if(!pr.anyNormals) m.computeNormals();
      else if(pr.anyMissingNormal) out.warnings.push_back(pr.prim.name+": some face vertices have no normal (left as zero)");
      if(opt.generateTangents) m.computeTangents();
      m.computeBounds(); mesh.primitives.push_back(std::move(pr.prim)); }
    if(mesh.primitives.empty()) continue;
    ModelNode node; node.name=g.name; node.mesh=(int)out.meshes.size();
    out.meshes.push_back(std::move(mesh)); out.roots.push_back((int)out.nodes.size()); out.nodes.push_back(std::move(node));
  }
  if(out.meshes.empty()){ std::string w=virtualPath; out=ModelData{}; if(err)*err=(w.empty()?std::string():w+": ")+"no faces"; return false; }
  out.computeBounds();
  if(opt.decodeImages) decodeModelImages(out);
  return true;
}
bool importObjModel(const std::string& path,ModelData& out,std::string* err,const ModelImportOptions& opt){
  std::string text; if(!readFile(path,text)){ out=ModelData{}; if(err)*err="cannot open "+path; return false; }
  return importObjModelFromString(text,path,out,err,opt);
}

// ---- Stage 2 API: single merged mesh (kept for compatibility) ----
static bool mergeModel(const ModelData& md,MeshData& out){
  out=MeshData{}; out.uvSetCount=0;
  for(const ModelMesh& mm:md.meshes) for(const ModelPrimitive& p:mm.primitives){
    uint32_t base=(uint32_t)out.vertices.size();
    out.vertices.insert(out.vertices.end(),p.mesh.vertices.begin(),p.mesh.vertices.end());
    for(uint32_t i:p.mesh.indices) out.indices.push_back(base+i);
    out.uvSetCount=std::max(out.uvSetCount,p.mesh.uvSetCount); }
  out.computeBounds(); return !out.indices.empty();
}
bool loadObjFromString(const std::string& text, MeshData& out, std::string* err){
  ModelData md; ModelImportOptions o; o.decodeImages=false;
  if(!importObjModelFromString(text,"",md,err,o)){ out=MeshData{}; return false; }
  return mergeModel(md,out);
}
bool loadObjFromFile(const std::string& path, MeshData& out, std::string* err){
  ModelData md; ModelImportOptions o; o.decodeImages=false;
  if(!importObjModel(path,md,err,o)){ out=MeshData{}; return false; }
  return mergeModel(md,out);
}
}
