#include "GltfImporter.h"
#include "../core/FileIO.h"
#if defined(__clang__)
#pragma clang diagnostic push
#pragma clang diagnostic ignored "-Weverything"
#elif defined(__GNUC__)
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wall"
#pragma GCC diagnostic ignored "-Wextra"
#endif
#define CGLTF_IMPLEMENTATION
#include "../../third_party/cgltf/cgltf.h"
#if defined(__clang__)
#pragma clang diagnostic pop
#elif defined(__GNUC__)
#pragma GCC diagnostic pop
#endif
#include <algorithm>
#include <cmath>
#include <cstring>
#include <fstream>
#include <iterator>
#include <memory>
#include <set>
#include <stdexcept>
namespace nx {
namespace {
struct ImportError:std::runtime_error{ using std::runtime_error::runtime_error; };
[[noreturn]] void fail(const std::string& m){ throw ImportError(m); }
constexpr size_t kMaxVertices=1u<<24, kMaxIndices=1u<<26;     // sanity limits per primitive (64M indices)

const char* resultText(cgltf_result r){
  switch(r){ case cgltf_result_data_too_short: return "data too short / truncated";
    case cgltf_result_unknown_format: return "unknown format"; case cgltf_result_invalid_json: return "invalid JSON";
    case cgltf_result_invalid_gltf: return "invalid glTF"; case cgltf_result_invalid_options: return "invalid options";
    case cgltf_result_file_not_found: return "file not found"; case cgltf_result_io_error: return "I/O error";
    case cgltf_result_out_of_memory: return "out of memory"; case cgltf_result_legacy_gltf: return "legacy glTF 1.0 not supported";
    default: return "unknown error"; }
}
std::string dirOf(const std::string& p){ size_t s=p.find_last_of("/\\"); return s==std::string::npos?std::string():p.substr(0,s+1); }
std::string stemOf(const std::string& p){ size_t s=p.find_last_of("/\\"); std::string f=s==std::string::npos?p:p.substr(s+1); size_t d=f.find_last_of('.'); return d==std::string::npos?f:f.substr(0,d); }
std::string str(const char* s){ return s?std::string(s):std::string(); }

struct Ctx {
  cgltf_data* d=nullptr; ModelData* out=nullptr; std::string baseDir; std::set<std::string> warned;
  void warnOnce(const std::string& w){ if(warned.insert(w).second) out->warnings.push_back(w); }
  template<class T> int idx(const T* p,const T* base,size_t count)const{ if(!p) return -1; ptrdiff_t i=p-base; return (i>=0&&(size_t)i<count)?(int)i:-1; }
};

std::vector<float> unpack(const cgltf_accessor* a,size_t expectComponents,const char* what){
  size_t comps=cgltf_num_components(a->type);
  if(expectComponents&&comps!=expectComponents) fail(std::string(what)+": unexpected accessor type");
  if(a->count>kMaxIndices) fail(std::string(what)+": accessor too large");
  std::vector<float> v(a->count*comps);
  if(!v.empty()&&cgltf_accessor_unpack_floats(a,v.data(),v.size())!=v.size()) fail(std::string(what)+": cannot read accessor (missing buffer data?)");
  for(float f:v) if(!std::isfinite(f)) fail(std::string(what)+": non-finite value");
  return v;
}

bool decodeDataUri(const cgltf_options* opt,const char* uri,std::vector<uint8_t>& out,std::string* mime){
  const char* comma=std::strchr(uri,','); if(!comma) return false;
  std::string header(uri+5,comma);                             // after "data:"
  if(header.size()<7||header.compare(header.size()-7,7,";base64")!=0) return false;
  if(mime) *mime=header.substr(0,header.size()-7);
  const char* b64=comma+1; size_t len=std::strlen(b64); while(len&&(b64[len-1]=='='||b64[len-1]=='\n'||b64[len-1]=='\r')) len--;
  size_t bytes=len*3/4; if(!bytes) return false;
  void* data=nullptr; if(cgltf_load_buffer_base64(opt,bytes,b64,&data)!=cgltf_result_success) return false;
  out.assign((uint8_t*)data,(uint8_t*)data+bytes); opt->memory.free_func?opt->memory.free_func(opt->memory.user_data,data):std::free(data);
  return true;
}

ModelTextureRef texRef(Ctx& c,const cgltf_texture_view& v,const char* slot){
  ModelTextureRef r; if(!v.texture) return r;
  const cgltf_texture* t=v.texture;
  const cgltf_image* img=t->image;
  if(!img){ c.warnOnce(std::string("texture for ")+slot+" uses an unsupported image extension (KHR_texture_basisu / EXT_texture_webp without fallback); ignored"); return r; }
  r.image=c.idx(img,c.d->images,c.d->images_count);
  r.texCoord=(uint32_t)std::max(0,v.texcoord);
  if(v.has_transform){ r.hasTransform=true; r.offset[0]=v.transform.offset[0]; r.offset[1]=v.transform.offset[1];
    r.scale[0]=v.transform.scale[0]; r.scale[1]=v.transform.scale[1]; r.rotation=v.transform.rotation;
    if(v.transform.has_texcoord) r.texCoord=(uint32_t)std::max(0,v.transform.texcoord); }
  if(r.texCoord>1){ c.warnOnce(std::string(slot)+" texture uses TEXCOORD_"+std::to_string(r.texCoord)+"; only sets 0 and 1 are supported, using 0"); r.texCoord=0; }
  if(const cgltf_sampler* s=t->sampler){
    auto wm=[](cgltf_wrap_mode m){ return m==cgltf_wrap_mode_clamp_to_edge?WrapMode::ClampToEdge:(m==cgltf_wrap_mode_mirrored_repeat?WrapMode::MirroredRepeat:WrapMode::Repeat); };
    r.wrapS=wm(s->wrap_s); r.wrapT=wm(s->wrap_t); }
  return r;
}

void importMaterials(Ctx& c){
  for(size_t i=0;i<c.d->materials_count;i++){
    const cgltf_material& m=c.d->materials[i]; ModelMaterial o; o.name=str(m.name);
    if(m.has_pbr_metallic_roughness){ const auto& p=m.pbr_metallic_roughness;
      std::memcpy(o.baseColor,p.base_color_factor,16); o.metallic=p.metallic_factor; o.roughness=p.roughness_factor;
      o.baseColorTex=texRef(c,p.base_color_texture,"baseColor"); o.metallicRoughnessTex=texRef(c,p.metallic_roughness_texture,"metallicRoughness"); }
    if(m.has_pbr_specular_glossiness) c.warnOnce("KHR_materials_pbrSpecularGlossiness is not supported; metallic-roughness defaults used");
    o.normalTex=texRef(c,m.normal_texture,"normal"); o.normalScale=m.normal_texture.texture?m.normal_texture.scale:1.f;
    o.occlusionTex=texRef(c,m.occlusion_texture,"occlusion"); o.occlusionStrength=m.occlusion_texture.texture?m.occlusion_texture.scale:1.f;
    o.emissiveTex=texRef(c,m.emissive_texture,"emissive"); std::memcpy(o.emissive,m.emissive_factor,12);
    if(m.has_emissive_strength) o.emissiveStrength=m.emissive_strength.emissive_strength;
    o.alphaMode= m.alpha_mode==cgltf_alpha_mode_mask?ModelAlphaMode::Mask:(m.alpha_mode==cgltf_alpha_mode_blend?ModelAlphaMode::Blend:ModelAlphaMode::Opaque);
    o.alphaCutoff=m.alpha_cutoff; o.doubleSided=m.double_sided; o.unlit=m.unlit;
    // F0 for dielectrics: IOR (default 1.5 -> 4%) times KHR_materials_specular factor; engine Specular = F0 / 0.08
    float f0=.04f;
    if(m.has_ior){ float ior=m.ior.ior; f0=((ior-1.f)/(ior+1.f))*((ior-1.f)/(ior+1.f)); }
    if(m.has_specular) f0*=m.specular.specular_factor;
    o.specular=std::min(1.f,std::max(0.f,f0/.08f));
    const char* unsupported[]={m.has_clearcoat?"KHR_materials_clearcoat":nullptr,m.has_transmission?"KHR_materials_transmission":nullptr,
      m.has_volume?"KHR_materials_volume":nullptr,m.has_sheen?"KHR_materials_sheen":nullptr,m.has_iridescence?"KHR_materials_iridescence":nullptr,
      m.has_anisotropy?"KHR_materials_anisotropy":nullptr,m.has_diffuse_transmission?"KHR_materials_diffuse_transmission":nullptr,
      m.has_dispersion?"KHR_materials_dispersion":nullptr};
    for(const char* u:unsupported) if(u) c.warnOnce(std::string(u)+" is not supported; ignored");
    c.out->materials.push_back(std::move(o));
  }
}

void importImages(Ctx& c,const cgltf_options* opt){
  for(size_t i=0;i<c.d->images_count;i++){
    const cgltf_image& im=c.d->images[i]; ModelImage o; o.name=str(im.name); o.mimeType=str(im.mime_type);
    if(im.buffer_view){
      const uint8_t* p=cgltf_buffer_view_data(im.buffer_view);
      if(!p) fail("image "+std::to_string(i)+": buffer view has no data");
      o.encoded.assign(p,p+im.buffer_view->size);
    } else if(im.uri){
      o.uri=im.uri;
      if(std::strncmp(im.uri,"data:",5)==0){ std::string mime; if(!decodeDataUri(opt,im.uri,o.encoded,&mime)) c.out->warnings.push_back("image "+std::to_string(i)+": malformed data: URI");
        if(o.mimeType.empty()) o.mimeType=mime; }
      else if(std::strstr(im.uri,"://")){ c.out->warnings.push_back("image "+std::to_string(i)+": remote URI not supported ("+o.uri+")"); }
      else { std::vector<char> tmp(im.uri,im.uri+std::strlen(im.uri)+1); cgltf_decode_uri(tmp.data()); o.path=c.baseDir+tmp.data(); }
    } else c.out->warnings.push_back("image "+std::to_string(i)+" has neither uri nor bufferView");
    c.out->images.push_back(std::move(o));
  }
}

void toTriangleList(cgltf_primitive_type type,std::vector<uint32_t>& idx,Ctx& c,const std::string& name){
  std::vector<uint32_t> t;
  if(type==cgltf_primitive_type_triangle_strip){
    for(size_t i=0;i+2<idx.size();i++){ if(i&1){ t.push_back(idx[i+1]); t.push_back(idx[i]); } else { t.push_back(idx[i]); t.push_back(idx[i+1]); } t.push_back(idx[i+2]); } }
  else if(type==cgltf_primitive_type_triangle_fan){
    for(size_t i=1;i+1<idx.size();i++){ t.push_back(idx[i]); t.push_back(idx[i+1]); t.push_back(idx[0]); } }
  else { if(idx.size()%3){ c.out->warnings.push_back(name+": index count not a multiple of 3, trailing indices dropped"); idx.resize(idx.size()/3*3); } return; }
  idx.swap(t);
}

ModelPrimitive importPrimitive(Ctx& c,const cgltf_primitive& p,const std::string& name,const ModelImportOptions& opt){
  ModelPrimitive out; out.name=name; out.material=c.idx(p.material,c.d->materials,c.d->materials_count);
  if(p.has_draco_mesh_compression) c.warnOnce("KHR_draco_mesh_compression is not supported; using uncompressed fallback attributes");
  if(p.targets_count) c.warnOnce("morph targets are not imported yet (Stage 4 limitation)");
  const cgltf_accessor *pos=nullptr,*nrm=nullptr,*tan=nullptr,*uv[2]={nullptr,nullptr},*joints=nullptr,*weights=nullptr,*joints1=nullptr,*weights1=nullptr;
  for(size_t a=0;a<p.attributes_count;a++){ const cgltf_attribute& at=p.attributes[a];
    switch(at.type){
      case cgltf_attribute_type_position: if(at.index==0) pos=at.data; break;
      case cgltf_attribute_type_normal: if(at.index==0) nrm=at.data; break;
      case cgltf_attribute_type_tangent: if(at.index==0) tan=at.data; break;
      case cgltf_attribute_type_texcoord: if(at.index<2) uv[at.index]=at.data; else c.warnOnce("TEXCOORD_2+ ignored (two UV sets supported)"); break;
      case cgltf_attribute_type_joints: if(at.index==0) joints=at.data; else if(at.index==1) joints1=at.data; else c.warnOnce("JOINTS_2+/WEIGHTS_2+ ignored (up to 8 influences are read and reduced to the 4 strongest)"); break;
      case cgltf_attribute_type_weights: if(at.index==0) weights=at.data; else if(at.index==1) weights1=at.data; break;
      case cgltf_attribute_type_color: c.warnOnce("COLOR_n vertex colours are not used by the material system; ignored"); break;
      default: break; } }
  if(!pos) fail(name+": primitive has no POSITION attribute");
  const size_t n=pos->count; if(n>kMaxVertices) fail(name+": too many vertices");
  for(const cgltf_accessor* a:{nrm,tan,uv[0],uv[1],joints,weights,joints1,weights1}) if(a&&a->count!=n) fail(name+": attribute count differs from POSITION count");
  std::vector<float> P=unpack(pos,3,"POSITION"), N,T,UV0,UV1,J,W,J1,W1;
  if(nrm) N=unpack(nrm,3,"NORMAL");
  if(tan) T=unpack(tan,4,"TANGENT");
  if(uv[0]) UV0=unpack(uv[0],2,"TEXCOORD_0");
  if(uv[1]) UV1=unpack(uv[1],2,"TEXCOORD_1");
  if(joints&&weights){ J=unpack(joints,4,"JOINTS_0"); W=unpack(weights,4,"WEIGHTS_0"); }
  else if(joints||weights) c.out->warnings.push_back(name+": JOINTS_0 without WEIGHTS_0 (or vice versa); skin data ignored");
  if(!J.empty()&&joints1&&weights1){ J1=unpack(joints1,4,"JOINTS_1"); W1=unpack(weights1,4,"WEIGHTS_1"); }

  std::vector<uint32_t> idx;
  if(p.indices){
    if(p.indices->count>kMaxIndices) fail(name+": too many indices");
    if(p.indices->is_sparse) fail(name+": sparse index accessor is invalid");
    if(p.indices->type!=cgltf_type_scalar) fail(name+": index accessor must be SCALAR");
    idx.resize(p.indices->count);
    if(!idx.empty()&&cgltf_accessor_unpack_indices(p.indices,idx.data(),4,idx.size())!=idx.size()) fail(name+": cannot read indices");
  } else { idx.resize(n); for(size_t i=0;i<n;i++) idx[i]=(uint32_t)i; }
  for(uint32_t i:idx) if(i>=n) fail(name+": index "+std::to_string(i)+" out of range (vertex count "+std::to_string(n)+")");
  toTriangleList(p.type,idx,c,name);

  MeshData& m=out.mesh; m.vertices.resize(n); m.uvSetCount=(uint8_t)(UV1.size()?2:(UV0.size()?1:0));
  for(size_t i=0;i<n;i++){ Vertex& v=m.vertices[i]; v.px=P[i*3]; v.py=P[i*3+1]; v.pz=P[i*3+2];
    if(!N.empty()){ Vec3 nn=normalize({N[i*3],N[i*3+1],N[i*3+2]}); v.nx=nn.x; v.ny=nn.y; v.nz=nn.z; }
    if(!UV0.empty()){ v.u=UV0[i*2]; v.v=UV0[i*2+1]; }
    if(!UV1.empty()){ v.u1=UV1[i*2]; v.v1=UV1[i*2+1]; }
    // glTF bitangent = cross(N,T)*w points to texture "up" (-dP/dv); engine bitangent = +dP/dv -> flip handedness.
    if(!T.empty()){ v.tx=T[i*4]; v.ty=T[i*4+1]; v.tz=T[i*4+2]; v.tw=T[i*4+3]<0?1.f:-1.f; } }
  if(!J.empty()){ m.skin.resize(n);
    for(size_t i=0;i<n;i++){
      for(int k=0;k<4;k++){ float j=J[i*4+k]; if(j<0||j>65535) fail(name+": invalid joint index"); m.skin[i].joints[k]=(uint16_t)j; m.skin[i].weights[k]=W[i*4+k]; }
      if(!J1.empty()){                                     // 5..8 influences: keep the 4 strongest (renormalised later by the animation system)
        uint16_t jj[8]; float ww[8]; for(int k=0;k<4;k++){ jj[k]=m.skin[i].joints[k]; ww[k]=m.skin[i].weights[k]; float j=J1[i*4+k]; if(j<0||j>65535) fail(name+": invalid joint index"); jj[4+k]=(uint16_t)j; ww[4+k]=W1[i*4+k]; }
        bool extra=false; for(int k=4;k<8;k++) if(ww[k]>0) extra=true;
        if(extra){ int ord[8]={0,1,2,3,4,5,6,7}; std::stable_sort(ord,ord+8,[&](int a,int b){ return ww[a]>ww[b]; });
          for(int k=0;k<4;k++){ m.skin[i].joints[k]=jj[ord[k]]; m.skin[i].weights[k]=ww[ord[k]]; }
          c.warnOnce("vertices with more than 4 joint influences: the 4 strongest are kept"); } } } }
  m.indices=std::move(idx);
  if(N.empty()){                                               // spec: flat normals when NORMAL is absent -> unweld per triangle
    MeshData f; f.uvSetCount=m.uvSetCount; f.vertices.reserve(m.indices.size()); if(!m.skin.empty()) f.skin.reserve(m.indices.size());
    for(size_t t=0;t+2<m.indices.size();t+=3){
      const Vertex &a=m.vertices[m.indices[t]],&b=m.vertices[m.indices[t+1]],&cc=m.vertices[m.indices[t+2]];
      Vec3 fn=normalize(cross({b.px-a.px,b.py-a.py,b.pz-a.pz},{cc.px-a.px,cc.py-a.py,cc.pz-a.pz})); if(length(fn)==0) fn={0,1,0};
      for(int k=0;k<3;k++){ Vertex v=m.vertices[m.indices[t+k]]; v.nx=fn.x; v.ny=fn.y; v.nz=fn.z; f.vertices.push_back(v);
        if(!m.skin.empty()) f.skin.push_back(m.skin[m.indices[t+k]]);
        f.indices.push_back((uint32_t)f.indices.size()); } }
    m.vertices.swap(f.vertices); m.indices.swap(f.indices); m.skin.swap(f.skin);
  }
  if(T.empty()&&opt.generateTangents) m.computeTangents();
  m.computeBounds();
  return out;
}

void importNodes(Ctx& c){
  const cgltf_data* d=c.d; ModelData& o=*c.out; o.nodes.resize(d->nodes_count);
  for(size_t i=0;i<d->nodes_count;i++){
    const cgltf_node& n=d->nodes[i]; ModelNode& m=o.nodes[i];
    m.name=str(n.name); m.parent=c.idx(n.parent,d->nodes,d->nodes_count);
    for(size_t k=0;k<n.children_count;k++) m.children.push_back(c.idx(n.children[k],d->nodes,d->nodes_count));
    m.mesh=c.idx(n.mesh,d->meshes,d->meshes_count); m.skin=c.idx(n.skin,d->skins,d->skins_count);
    if(n.has_matrix){ std::memcpy(m.local.m,n.matrix,64); m.fromMatrix=true; m.matrixIsTRS=decomposeTRS(m.local,m.translation,m.rotation,m.scale);
      if(!m.matrixIsTRS) o.warnings.push_back("node "+std::to_string(i)+" matrix has shear; scene graph uses the closest TRS"); }
    else {
      if(n.has_translation) m.translation={n.translation[0],n.translation[1],n.translation[2]};
      if(n.has_rotation){ m.rotation={n.rotation[0],n.rotation[1],n.rotation[2],n.rotation[3]};
        float l=std::sqrt(m.rotation.x*m.rotation.x+m.rotation.y*m.rotation.y+m.rotation.z*m.rotation.z+m.rotation.w*m.rotation.w);
        if(l<1e-8f) m.rotation=Quat{}; else { m.rotation.x/=l; m.rotation.y/=l; m.rotation.z/=l; m.rotation.w/=l; } }
      if(n.has_scale) m.scale={n.scale[0],n.scale[1],n.scale[2]};
      m.local=Mat4::TRS(m.translation,m.rotation,m.scale);
    }
    if(n.camera) c.warnOnce("cameras are not imported (nodes kept as empty transforms)");
    if(n.light) c.warnOnce("KHR_lights_punctual lights are not imported (nodes kept as empty transforms)");
  }
  for(size_t i=0;i<o.nodes.size();i++){                        // reject cycles (a node reached again while walking up)
    size_t steps=0; for(int p=o.nodes[i].parent; p>=0; p=o.nodes[p].parent) if(++steps>o.nodes.size()) fail("node hierarchy contains a cycle");
  }
  const cgltf_scene* sc=d->scene?d->scene:(d->scenes_count?&d->scenes[0]:nullptr);
  if(sc){ for(size_t k=0;k<sc->nodes_count;k++){ int r=c.idx(sc->nodes[k],d->nodes,d->nodes_count); if(r>=0&&o.nodes[r].parent<0) o.roots.push_back(r); } }
  else for(size_t i=0;i<o.nodes.size();i++) if(o.nodes[i].parent<0) o.roots.push_back((int)i);
  if(d->scenes_count>1) c.warnOnce("file has "+std::to_string(d->scenes_count)+" scenes; only the default scene is instantiated");
}

void importSkins(Ctx& c){
  const cgltf_data* d=c.d;
  for(size_t i=0;i<d->skins_count;i++){
    const cgltf_skin& s=d->skins[i]; ModelSkin o; o.name=str(s.name); o.skeleton=c.idx(s.skeleton,d->nodes,d->nodes_count);
    if(!s.joints_count) fail("skin "+std::to_string(i)+" has no joints");
    for(size_t k=0;k<s.joints_count;k++){ int j=c.idx(s.joints[k],d->nodes,d->nodes_count); if(j<0) fail("skin joint is not a node"); o.joints.push_back(j); }
    o.inverseBindMatrices.assign(s.joints_count,Mat4{});
    if(s.inverse_bind_matrices){
      if(s.inverse_bind_matrices->count<s.joints_count) fail("skin "+std::to_string(i)+": fewer inverse bind matrices than joints");
      std::vector<float> m=unpack(s.inverse_bind_matrices,16,"inverseBindMatrices");
      for(size_t k=0;k<s.joints_count;k++) std::memcpy(o.inverseBindMatrices[k].m,&m[k*16],64);
    }
    c.out->skins.push_back(std::move(o));
  }
  // joint indices used by skinned primitives must fit the skin they are bound to
  for(const ModelNode& n:c.out->nodes){ if(n.mesh<0||n.skin<0) continue; size_t jc=c.out->skins[n.skin].joints.size();
    for(ModelPrimitive& p:c.out->meshes[n.mesh].primitives) for(SkinVertex& sv:p.mesh.skin) for(int k=0;k<4;k++)
      if(sv.joints[k]>=jc){ if(sv.weights[k]!=0) c.warnOnce("skinned vertex references a joint outside its skin; influence removed"); sv.joints[k]=0; sv.weights[k]=0; } }
}

void importAnimations(Ctx& c){
  const cgltf_data* d=c.d;
  for(size_t i=0;i<d->animations_count;i++){
    const cgltf_animation& a=d->animations[i]; ModelAnimation o; o.name=str(a.name);
    std::string tag="animation "+std::to_string(i);
    for(size_t k=0;k<a.samplers_count;k++){
      const cgltf_animation_sampler& s=a.samplers[k]; AnimationSampler so;
      if(!s.input||!s.output) fail(tag+": sampler without input/output");
      if(s.input->type!=cgltf_type_scalar) fail(tag+": sampler input must be SCALAR");
      so.times=unpack(s.input,1,"animation input");
      if(so.times.empty()) fail(tag+": sampler has no keyframes");
      for(size_t t=1;t<so.times.size();t++) if(!(so.times[t]>so.times[t-1])) fail(tag+": keyframe times are not strictly increasing");
      if(so.times[0]<0) fail(tag+": negative keyframe time");
      so.components=(uint32_t)cgltf_num_components(s.output->type);
      so.values=unpack(s.output,0,"animation output");
      so.interpolation= s.interpolation==cgltf_interpolation_type_step?Interpolation::Step:
                       (s.interpolation==cgltf_interpolation_type_cubic_spline?Interpolation::CubicSpline:Interpolation::Linear);
      size_t keys=so.times.size()*(so.interpolation==Interpolation::CubicSpline?3:1);
      if(s.output->count<keys||s.output->count%keys) fail(tag+": output count does not match input count");
      o.duration=std::max(o.duration,so.times.back());
      o.samplers.push_back(std::move(so));
    }
    for(size_t k=0;k<a.channels_count;k++){
      const cgltf_animation_channel& ch=a.channels[k]; AnimationChannel co;
      co.sampler=c.idx(ch.sampler,a.samplers,a.samplers_count); co.node=c.idx(ch.target_node,d->nodes,d->nodes_count);
      if(co.sampler<0) fail(tag+": channel references an invalid sampler");
      if(co.node<0){ c.warnOnce("animation channel without target node skipped"); continue; }
      switch(ch.target_path){
        case cgltf_animation_path_type_translation: co.path=AnimationPath::Translation; break;
        case cgltf_animation_path_type_rotation: co.path=AnimationPath::Rotation; break;
        case cgltf_animation_path_type_scale: co.path=AnimationPath::Scale; break;
        case cgltf_animation_path_type_weights: co.path=AnimationPath::Weights; break;
        default: c.warnOnce("animation channel with unknown path skipped"); continue; }
      uint32_t need= co.path==AnimationPath::Rotation?4u:(co.path==AnimationPath::Weights?1u:3u);
      if(o.samplers[co.sampler].components!=need) fail(tag+": sampler output type does not match channel path "+toString(co.path));
      o.channels.push_back(co);
    }
    c.out->animations.push_back(std::move(o));
  }
}

bool runImport(const uint8_t* bytes,size_t size,const std::string& path,ModelData& out,std::string* err,const ModelImportOptions& opt){
  out=ModelData{}; out.sourcePath=path; out.name=stemOf(path);
  cgltf_options options{}; cgltf_data* raw=nullptr;
  cgltf_result r=cgltf_parse(&options,bytes,size,&raw);
  std::unique_ptr<cgltf_data,void(*)(cgltf_data*)> data(raw,cgltf_free);
  auto failWith=[&](const std::string& m){ out=ModelData{}; if(err)*err=path+": "+m; return false; };
  if(r!=cgltf_result_success) return failWith(std::string("parse failed: ")+resultText(r));
  out.format= data->file_type==cgltf_file_type_glb?ModelFormat::GLB:ModelFormat::GLTF;
  const char* ver=data->asset.version;
  if(!ver||std::strncmp(ver,"2.",2)!=0) return failWith("unsupported glTF version "+str(ver)+" (2.x required)");
  if(data->asset.min_version&&std::strcmp(data->asset.min_version,"2.0")>0) return failWith("asset requires glTF "+str(data->asset.min_version));
  static const char* supported[]={"KHR_texture_transform","KHR_materials_emissive_strength","KHR_materials_unlit",
                                  "KHR_materials_ior","KHR_materials_specular","KHR_mesh_quantization"};
  for(size_t i=0;i<data->extensions_required_count;i++){ const char* e=data->extensions_required[i]; bool ok=false;
    for(const char* s:supported) ok=ok||std::strcmp(s,e)==0;
    if(!ok) return failWith(std::string("required extension not supported: ")+e); }
  r=cgltf_load_buffers(&options,data.get(),path.c_str());
  if(r!=cgltf_result_success){
    for(size_t i=0;i<data->buffers_count;i++) if(!data->buffers[i].data)
      return failWith("cannot load buffer "+std::to_string(i)+(data->buffers[i].uri&&std::strncmp(data->buffers[i].uri,"data:",5)?" ('"+str(data->buffers[i].uri)+"')":"")+": "+resultText(r));
    return failWith(std::string("cannot load buffers: ")+resultText(r));
  }
  // cgltf_validate() reads sparse-accessor indices BEFORE it checks that every bufferView lies inside its buffer (heap-buffer-overflow found by fuzzing a corrupt file): check that first.
  for(size_t i=0;i<data->buffer_views_count;i++){ const cgltf_buffer_view& v=data->buffer_views[i];
    if(!v.buffer) return failWith("bufferView "+std::to_string(i)+" has no buffer");
    if(v.offset>v.buffer->size||v.size>v.buffer->size-v.offset) return failWith("bufferView "+std::to_string(i)+" lies outside its buffer"); }
  r=cgltf_validate(data.get());
  if(r!=cgltf_result_success) return failWith(std::string("validation failed: ")+resultText(r));
  try{
    Ctx c; c.d=data.get(); c.out=&out; c.baseDir=dirOf(path);
    importImages(c,&options); importMaterials(c);
    for(size_t i=0;i<data->meshes_count;i++){
      const cgltf_mesh& m=data->meshes[i]; ModelMesh mo; mo.name=str(m.name);
      for(size_t k=0;k<m.primitives_count;k++){ const cgltf_primitive& p=m.primitives[k];
        std::string pname=(mo.name.empty()?"mesh"+std::to_string(i):mo.name)+"#"+std::to_string(k);
        if(p.type!=cgltf_primitive_type_triangles&&p.type!=cgltf_primitive_type_triangle_strip&&p.type!=cgltf_primitive_type_triangle_fan){
          c.warnOnce("point/line primitives are not rendered; skipped"); continue; }
        mo.primitives.push_back(importPrimitive(c,p,pname,opt)); }
      out.meshes.push_back(std::move(mo));
    }
    importNodes(c); importSkins(c); importAnimations(c);
    out.computeBounds();
  }catch(const ImportError& e){ return failWith(e.what()); }
  catch(const std::bad_alloc&){ return failWith("out of memory"); }
  if(opt.decodeImages) decodeModelImages(out);
  return true;
}
}

bool importGltfFromMemory(const uint8_t* data,size_t size,const std::string& virtualPath,ModelData& out,std::string* err,const ModelImportOptions& opt){
  if(!data||!size){ out=ModelData{}; if(err)*err=virtualPath+": empty input"; return false; }
  return runImport(data,size,virtualPath,out,err,opt);
}
bool importGltf(const std::string& path,ModelData& out,std::string* err,const ModelImportOptions& opt){
  std::vector<uint8_t> bytes; std::string e;
  if(!readWholeFile(path,bytes,&e)){ out=ModelData{}; if(err)*err=e; return false; }
  return importGltfFromMemory(bytes.data(),bytes.size(),path,out,err,opt);
}
}
