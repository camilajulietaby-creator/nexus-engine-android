// Stage 4 tests: glTF / GLB / OBJ importers, AssetManager (cache, async loading, dependencies, unloading) and
// rendering of imported models through Renderer + MaterialLibrary + TextureManager on the recording mock device.
// Reference data: tests/data/khronos (official Khronos sample assets, independent of this code base; expected values
// below were read from them with a separate Python accessor reader) and tests/data/models (tools/gen_models.py,
// checked with the official Khronos glTF-Validator 2.0.0-dev.3.10: valid files 0 errors, invalid files rejected).
#include "MockDevice.h"
#include "../engine/assets/AssetManager.h"
#include "../engine/assets/GltfImporter.h"
#include "../engine/assets/ObjLoader.h"
#include <algorithm>
#include <chrono>
#include <fstream>
#include <iterator>
#include <random>
#include <set>
using namespace nx;
int fails=0;
#ifndef NX_SOURCE_DIR
#define NX_SOURCE_DIR "."
#endif
static const std::string kK=NX_SOURCE_DIR "/tests/data/khronos/", kM=NX_SOURCE_DIR "/tests/data/models/";
static bool near(float a,float b,float e=1e-5f){ return std::fabs(a-b)<=e; }
static bool nearV(Vec3 a,Vec3 b,float e=1e-4f){ return near(a.x,b.x,e)&&near(a.y,b.y,e)&&near(a.z,b.z,e); }
static bool nearM(const Mat4& a,const Mat4& b,float e=1e-4f){ for(int i=0;i<16;i++) if(!near(a.m[i],b.m[i],e)) return false; return true; }
static bool contains(const std::string& s,const char* sub){ return s.find(sub)!=std::string::npos; }
static bool hasWarning(const ModelData& m,const char* sub){ for(auto& w:m.warnings) if(contains(w,sub)) return true; return false; }
static std::vector<uint8_t> readFile(const std::string& p){ std::ifstream f(p,std::ios::binary); return {std::istreambuf_iterator<char>(f),{}}; }
static ModelData load(const std::string& p,bool expectOk=true){
  ModelData m; std::string e; bool ok=importModel(p,m,&e);
  if(ok!=expectOk){ std::printf("  unexpected %s for %s: %s\n",ok?"success":"failure",p.c_str(),e.c_str()); fails++; }
  return m;
}
static bool validGeometry(const ModelData& m){
  for(auto& mesh:m.meshes) for(auto& p:mesh.primitives){ const MeshData& g=p.mesh;
    if(g.indices.size()%3) return false;
    for(uint32_t i:g.indices) if(i>=g.vertices.size()) return false;
    if(!g.skin.empty()&&g.skin.size()!=g.vertices.size()) return false;
    for(auto& v:g.vertices) if(!std::isfinite(v.px)||!std::isfinite(v.nx)||!std::isfinite(v.tx)) return false; }
  return true;
}

// ------------------------------------------------------------------------------------------------ Khronos samples
static void testKhronos(){
  // Box: same model in three containers (external .bin, GLB, data: URI) must import identically
  ModelData a=load(kK+"Box/glTF/Box.gltf"), b=load(kK+"Box/glTF-Binary/Box.glb"), c=load(kK+"Box/glTF-Embedded/Box.gltf");
  CHECK(a.format==ModelFormat::GLTF&&b.format==ModelFormat::GLB&&c.format==ModelFormat::GLTF);
  for(ModelData* m:{&a,&b,&c}){ CHECK(m->nodes.size()==2&&m->meshes.size()==1&&m->roots.size()==1&&m->roots[0]==0);
    CHECK(m->meshes[0].primitives.size()==1&&m->meshes[0].primitives[0].mesh.vertices.size()==24&&m->meshes[0].primitives[0].mesh.indices.size()==36);
    CHECK(m->materials.size()==1&&near(m->materials[0].baseColor[0],.8f)&&m->materials[0].metallic==0&&m->materials[0].roughness==1);   // roughness: glTF default
    CHECK(validGeometry(*m)&&nearV(m->bounds.min,{-.5f,-.5f,-.5f})&&nearV(m->bounds.max,{.5f,.5f,.5f})); }
  { const MeshData &ga=a.meshes[0].primitives[0].mesh, &gb=b.meshes[0].primitives[0].mesh, &gc=c.meshes[0].primitives[0].mesh;
    bool same=ga.indices==gb.indices&&ga.indices==gc.indices;
    for(size_t i=0;i<ga.vertices.size();i++) same=same&&std::memcmp(&ga.vertices[i],&gb.vertices[i],sizeof(Vertex))==0&&std::memcmp(&ga.vertices[i],&gc.vertices[i],sizeof(Vertex))==0;
    CHECK(same); }
  // root node is a matrix (Z-up -> Y-up): decomposed exactly into TRS = rotation of -90 deg about X
  { const ModelNode& n=a.nodes[0]; CHECK(n.fromMatrix&&n.matrixIsTRS&&n.children==std::vector<int>{1});
    CHECK(near(n.rotation.x,-std::sqrt(.5f),1e-5f)&&near(n.rotation.w,std::sqrt(.5f),1e-5f)&&near(n.rotation.y,0)&&near(n.rotation.z,0));
    CHECK(nearM(Mat4::TRS(n.translation,n.rotation,n.scale),n.local,1e-6f)); }
  // BoxInterleaved: one byteStride'd buffer view, same geometry as Box
  { ModelData i=load(kK+"BoxInterleaved/glTF-Binary/BoxInterleaved.glb"); const MeshData& g=i.meshes[0].primitives[0].mesh;
    std::multiset<std::tuple<float,float,float,float,float,float>> s1,s2;
    for(auto& v:g.vertices) s1.insert({v.px,v.py,v.pz,v.nx,v.ny,v.nz});
    for(auto& v:a.meshes[0].primitives[0].mesh.vertices) s2.insert({v.px,v.py,v.pz,v.nx,v.ny,v.nz});
    CHECK(s1==s2); }
  // BoxTextured: external PNG vs embedded PNG (bufferView)
  { ModelData t=load(kK+"BoxTextured/glTF/BoxTextured.gltf"), tb=load(kK+"BoxTextured/glTF-Binary/BoxTextured.glb");
    CHECK(t.images.size()==1&&!t.images[0].embedded()&&contains(t.images[0].path,"CesiumLogoFlat.png")&&t.images[0].decoded.width==256);
    CHECK(tb.images.size()==1&&tb.images[0].embedded()&&tb.images[0].mimeType=="image/png"&&tb.images[0].decoded.width==256);
    CHECK(t.images[0].decoded.pixels==tb.images[0].decoded.pixels);
    CHECK(t.materials[0].baseColorTex.image==0&&t.materials[0].baseColorTex.texCoord==0&&t.meshes[0].primitives[0].mesh.uvSetCount==1); }
  // RiggedSimple: skin, joints, inverse bind matrices, 3 animation channels with 50 keys each
  { ModelData r=load(kK+"RiggedSimple/glTF-Binary/RiggedSimple.glb");
    CHECK(r.nodes.size()==5&&r.skins.size()==1&&r.skins[0].joints==std::vector<int>({3,4})&&r.skins[0].skeleton==3);
    CHECK(r.nodes[2].skin==0&&r.nodes[2].mesh==0&&r.nodes[1].children==std::vector<int>({3,2}));
    const float ibm0[16]={0,1,0,0,-1,0,0,0,0,0,1,0,0,1.3597299641787686e-07f,4.1803297996521f,1};
    CHECK(r.skins[0].inverseBindMatrices.size()==2); for(int k=0;k<16;k++) CHECK(near(r.skins[0].inverseBindMatrices[0].m[k],ibm0[k],1e-6f));
    const MeshData& g=r.meshes[0].primitives[0].mesh; CHECK(g.vertices.size()==160&&g.indices.size()==564&&g.skin.size()==160);
    CHECK(g.skin[0].joints[0]==0&&g.skin[0].weights[0]==1.f);
    uint16_t jmax=0; for(auto& s:g.skin) for(int k=0;k<4;k++) jmax=std::max(jmax,s.joints[k]); CHECK(jmax==1);
    CHECK(r.animations.size()==1&&r.animations[0].channels.size()==3&&r.animations[0].samplers.size()==3);
    const AnimationPath paths[3]={AnimationPath::Translation,AnimationPath::Rotation,AnimationPath::Scale};
    for(int k=0;k<3;k++){ const AnimationChannel& ch=r.animations[0].channels[k]; CHECK(ch.node==4&&ch.path==paths[k]);
      const AnimationSampler& s=r.animations[0].samplers[ch.sampler]; CHECK(s.times.size()==50&&s.values.size()==50*s.components&&s.interpolation==Interpolation::Linear); }
    CHECK(near(r.animations[0].duration,2.0833330154418945f));
    // rest pose: jointWorld * inverseBind is the same matrix for every joint (what the bind-pose rendering relies on)
    Mat4 m0=r.nodeWorld(3)*r.skins[0].inverseBindMatrices[0], m1=r.nodeWorld(4)*r.skins[0].inverseBindMatrices[1];
    CHECK(nearM(m0,m1,1e-3f)); }
  // SimpleSkin: buffers as data: URIs, no materials, LINEAR rotation keys
  { ModelData s=load(kK+"SimpleSkin/glTF-Embedded/SimpleSkin.gltf");
    CHECK(s.skins.size()==1&&s.skins[0].skeleton==-1&&s.roots.size()==2&&s.materials.empty());
    CHECK(near(s.skins[0].inverseBindMatrices[1].m[13],-1.f));
    const AnimationSampler& sm=s.animations[0].samplers[0]; CHECK(sm.times.size()==12&&near(sm.times.back(),5.5f)&&sm.components==4);
    CHECK(near(sm.values[6],.383f,1e-6f)&&near(sm.values[7],.924f,1e-6f)&&s.animations[0].channels[0].node==2);
    CHECK(s.meshes[0].primitives[0].material==-1&&s.meshes[0].primitives[0].mesh.skin.size()==s.meshes[0].primitives[0].mesh.vertices.size()); }
  // MultiUVTest: TEXCOORD_1, TANGENT and an emissive texture on UV set 1
  { ModelData m=load(kK+"MultiUVTest/glTF-Binary/MultiUVTest.glb"); const MeshData& g=m.meshes[0].primitives[0].mesh;
    CHECK(g.uvSetCount==2&&near(g.vertices[0].u1,.25f)&&near(g.vertices[0].v1,.25f));
    CHECK(m.materials[0].emissiveTex.texCoord==1&&m.materials[0].baseColorTex.texCoord==0&&m.images.size()==2&&m.images[1].decoded.width==1024);
    CHECK(hasWarning(m,"cameras"));
    // Tangent convention cross-check: this file's TANGENTs were authored from TEXCOORD_1, so rebuild the engine's own
    // tangents from UV set 1 and compare: same direction and same handedness once glTF w is converted (w_engine = -w_glTF).
    MeshData own=g; for(Vertex& v:own.vertices){ std::swap(v.u,v.u1); std::swap(v.v,v.v1); } own.computeTangents(); int dirOk=0,handOk=0;
    for(size_t i=0;i<g.vertices.size();i++){ const Vertex &f=g.vertices[i],&o=own.vertices[i];
      if(f.tx*o.tx+f.ty*o.ty+f.tz*o.tz>.9f) dirOk++; if(f.tw==o.tw) handOk++; }
    CHECK(dirOk==(int)g.vertices.size()&&handOk==(int)g.vertices.size());
    CHECK(g.vertices[0].tw==-1.f); }                                    // glTF w=+1 stored as engine w=-1
  // TextureTransformTest: KHR_texture_transform offset / rotation, external images
  { ModelData t=load(kK+"TextureTransformTest/glTF/TextureTransformTest.gltf");
    CHECK(t.materials.size()==9&&t.materials[0].baseColorTex.hasTransform&&near(t.materials[0].baseColorTex.offset[0],.5f)&&near(t.materials[0].baseColorTex.offset[1],0));
    CHECK(near(t.materials[3].baseColorTex.rotation,.39269908169872414f)&&t.images.size()==5); }
  // OrientationTest: TRS and matrix nodes; decomposition reproduces every matrix
  { ModelData o=load(kK+"OrientationTest/glTF-Binary/OrientationTest.glb"); int mats=0;
    for(const ModelNode& n:o.nodes){ CHECK(nearM(Mat4::TRS(n.translation,n.rotation,n.scale),n.local,2e-6f)); if(n.fromMatrix){ mats++; CHECK(n.matrixIsTRS); } }
    CHECK(mats==3&&o.nodes.size()==13&&o.roots.size()==13); }
  // SimpleSparseAccessor: sparse POSITION + no NORMAL (flat normals -> one vertex per index)
  { ModelData s=load(kK+"SimpleSparseAccessor/glTF-Embedded/SimpleSparseAccessor.gltf"); const MeshData& g=s.meshes[0].primitives[0].mesh;
    CHECK(g.vertices.size()==36&&g.indices.size()==36);
    CHECK(nearV({g.vertices[0].px,g.vertices[0].py,g.vertices[0].pz},{0,0,0})&&nearV({g.vertices[1].px,g.vertices[1].py,g.vertices[1].pz},{1,2,0})
        &&nearV({g.vertices[2].px,g.vertices[2].py,g.vertices[2].pz},{0,1,0}));        // indices 0,8,7: vertex 8 was moved by sparse data
    CHECK(near(g.vertices[0].nz,1.f)||near(g.vertices[0].nz,-1.f));
    CHECK(near(s.bounds.max.y,4.f)&&near(s.bounds.max.x,6.f)); }
  // MetalRoughSpheresNoTextures: large file (1M triangles), 98 materials
  { ModelData m=load(kK+"MetalRoughSpheresNoTextures/glTF-Binary/MetalRoughSpheresNoTextures.glb");
    CHECK(m.materials.size()==98&&near(m.materials[1].roughness,.1666666716337204f)&&m.materials[1].doubleSided&&m.triangleCount()>1000000&&validGeometry(m)); }
  { ModelData t=load(kK+"TriangleWithoutIndices/glTF-Embedded/TriangleWithoutIndices.gltf"); const MeshData& g=t.meshes[0].primitives[0].mesh;
    CHECK(g.indices==std::vector<uint32_t>({0,1,2})&&near(g.vertices[0].nz,1.f)); }
  { ModelData t=load(kK+"TextureCoordinateTest/glTF-Binary/TextureCoordinateTest.glb"); const Vertex& v=t.meshes[0].primitives[0].mesh.vertices[0];
    CHECK(near(v.u,1.f)&&near(v.v,.3999999761581421f)&&t.images[0].embedded()&&t.images[0].decoded.width==512); }   // glTF UVs used as-is (top-left origin)
  { ModelData t=load(kK+"AnimatedCube/glTF/AnimatedCube.gltf");
    CHECK(t.animations.size()==1&&t.animations[0].channels[0].path==AnimationPath::Rotation&&t.animations[0].samplers[0].times.size()==3); }
  { ModelData d; std::string e; CHECK(!importModel(kK+"Box/glTF-Draco/Box.gltf",d,&e)&&contains(e,"KHR_draco_mesh_compression")); }
}

// ------------------------------------------------------------------------------------------------ own fixtures
static void testOwnFixtures(){
  ModelData h=load(kM+"hierarchy.gltf"); CHECK(validGeometry(h));
  CHECK(h.nodes.size()==5&&h.roots==std::vector<int>{0}&&h.nodes[0].children==std::vector<int>({1,2})&&h.nodes[1].children==std::vector<int>{3});
  CHECK(h.nodes[3].parent==1&&h.nodes[4].parent==-1&&h.meshes.size()==3);
  { const ModelNode& n=h.nodes[1]; CHECK(n.fromMatrix&&nearV(n.translation,{0,1,0})&&near(n.rotation.x,std::sqrt(.5f))&&near(n.rotation.w,std::sqrt(.5f))); }
  CHECK(nearV(h.nodeWorld(3).transformPoint({2,0,0}),{1,4,-1}));               // Root(TRS) * Matrix * Leaf
  CHECK(h.bounds.min.x<=1&&h.bounds.max.y>=4-1e-4f&&h.bounds.min.z<=-1+1e-4f);
  const ModelMesh& m0=h.meshes[0]; CHECK(m0.primitives.size()==2&&m0.primitives[0].material==0&&m0.primitives[1].material==1);
  CHECK(m0.primitives[0].mesh.vertices.size()==4&&m0.primitives[0].mesh.indices==std::vector<uint32_t>({0,1,2,0,2,3}));
  { const MeshData& s=h.meshes[1].primitives[0].mesh;                            // triangle strip -> 2 triangles, flat normals
    CHECK(s.indices.size()==6&&s.vertices.size()==6); for(auto& v:s.vertices) CHECK(nearV({v.nx,v.ny,v.nz},{0,0,-1}));
    CHECK(nearV({s.vertices[3].px,s.vertices[3].py,s.vertices[3].pz},{1,0,0})&&nearV({s.vertices[4].px,s.vertices[4].py,s.vertices[4].pz},{0,1,0})); }
  { const MeshData& l=h.meshes[2].primitives[0].mesh;                            // interleaved, normalized uint16 UVs, two UV sets
    CHECK(l.indices==std::vector<uint32_t>({0,1,2})&&l.uvSetCount==2&&near(l.vertices[1].px,2)&&near(l.vertices[2].pz,-2)&&near(l.vertices[1].ny,1));
    CHECK(near(l.vertices[1].u,1)&&near(l.vertices[2].v,32768.f/65535.f)&&near(l.vertices[1].u1,.75f)&&near(l.vertices[2].v1,.75f)); }
  { const ModelMaterial& t=h.materials[0];
    CHECK(near(t.baseColor[1],.5f)&&near(t.metallic,.7f)&&near(t.roughness,.6f)&&t.baseColorTex.hasTransform&&near(t.baseColorTex.offset[0],.5f)&&near(t.baseColorTex.scale[1],2));
    CHECK(t.metallicRoughnessTex.image==1&&t.occlusionTex.image==2&&near(t.occlusionStrength,.8f)&&near(t.emissive[1],.5f)&&near(t.emissiveStrength,4)&&near(t.specular,.5f));
    const ModelMaterial& c=h.materials[1]; CHECK(c.alphaMode==ModelAlphaMode::Mask&&near(c.alphaCutoff,.4f)&&c.doubleSided&&c.baseColorTex.image==3);
    const ModelMaterial& g=h.materials[2]; CHECK(g.alphaMode==ModelAlphaMode::Blend&&near(g.baseColor[3],.5f)&&g.metallicRoughnessTex.image==g.occlusionTex.image&&near(g.specular,0));
    const ModelMaterial& u=h.materials[3]; CHECK(u.unlit&&u.emissiveTex.texCoord==1&&u.emissiveTex.image==5&&near(u.normalScale,.5f)); }
  CHECK(h.images.size()==6); for(auto& im:h.images) CHECK(!im.decoded.empty());
  CHECK(h.images[3].embedded()&&h.images[3].decoded.width==8&&h.images[3].decoded.pixels[3]==255&&h.images[3].decoded.pixels[7*4+3]==0);  // data: URI with alpha
  CHECK(contains(h.images[5].path,"textures/tex space.png"));                  // percent-decoded URI
  CHECK(h.warnings.empty());

  ModelData s=load(kM+"skinned.glb"); CHECK(validGeometry(s));
  CHECK(s.format==ModelFormat::GLB&&s.skins.size()==1&&s.skins[0].joints==std::vector<int>({1,2,3})&&s.skins[0].skeleton==1);
  CHECK(near(s.skins[0].inverseBindMatrices[1].m[13],-1)&&near(s.skins[0].inverseBindMatrices[2].m[13],-2)&&nearM(s.skins[0].inverseBindMatrices[0],Mat4{}));
  { const MeshData& g=s.meshes[0].primitives[0].mesh; CHECK(near(g.vertices[4].py,2)&&near(g.vertices[5].py,2)&&near(g.vertices[3].py,1));   // sparse override
    CHECK(g.skin[0].joints[0]==0&&g.skin[0].joints[1]==1&&near(g.skin[0].weights[0],.75f)&&g.skin[4].joints[0]==2&&near(g.skin[4].weights[0],1)); }
  CHECK(s.animations.size()==2&&s.animations[0].name=="Wave"&&s.animations[1].name=="Nod");
  { const ModelAnimation& w=s.animations[0]; CHECK(w.channels.size()==3&&near(w.duration,2));
    const AnimationSampler& cub=w.samplers[w.channels[0].sampler];
    CHECK(w.channels[0].node==2&&w.channels[0].path==AnimationPath::Rotation&&cub.interpolation==Interpolation::CubicSpline&&cub.times.size()==3&&cub.values.size()==36);
    CHECK(near(cub.values[4*4+2],std::sin(kPi/8),1e-6f));                          // key 1 value (after its in-tangent)
    CHECK(w.samplers[w.channels[1].sampler].interpolation==Interpolation::Linear&&w.channels[1].path==AnimationPath::Translation);
    CHECK(w.samplers[w.channels[2].sampler].interpolation==Interpolation::Step&&w.channels[2].path==AnimationPath::Scale&&near(w.samplers[2].values[3],2)); }
  { const AnimationSampler& n=s.animations[1].samplers[0];                      // normalized int16 rotation output
    CHECK(near(n.values[6],std::sqrt(.5f),1e-4f)&&near(n.values[7],std::sqrt(.5f),1e-4f)&&near(s.animations[1].duration,1.5f)); }
  CHECK(s.images.size()==1&&s.images[0].embedded()&&s.images[0].decoded.width==16&&s.images[0].name=="embedded_checker");

  ModelData o=load(kM+"groups.obj"); CHECK(validGeometry(o));
  CHECK(o.format==ModelFormat::OBJ&&o.nodes.size()==3&&o.nodes[0].name=="Crate"&&o.nodes[1].name=="Panel"&&o.nodes[2].name=="Light");
  { const ModelMesh& crate=o.meshes[o.nodes[0].mesh]; CHECK(crate.primitives.size()==2);
    CHECK(crate.primitives[0].name=="Crate/Wood"&&crate.primitives[0].mesh.indices.size()==9);        // quad + triangle added by the later "g Crate"
    CHECK(crate.primitives[1].name=="Crate/Metal"&&crate.primitives[1].mesh.indices.size()==6);
    CHECK(near(crate.primitives[0].mesh.vertices[0].v,1.f)&&near(crate.primitives[0].mesh.vertices[0].ny,1)); }      // vt 0 0 -> top-left origin
  { const ModelMesh& panel=o.meshes[o.nodes[1].mesh]; CHECK(panel.primitives.size()==2&&panel.primitives[1].material==-1);
    const MeshData& p=panel.primitives[0].mesh; CHECK(p.vertices.size()==5&&p.indices.size()==9);       // pentagon fan-triangulated
    for(auto& v:p.vertices) CHECK(nearV({v.nx,v.ny,v.nz},{0,0,1})); }                                 // generated normals
  CHECK(hasWarning(o,"unknown material 'Unknown'"));
  CHECK(o.materials.size()==4);
  { const ModelMaterial& w=o.materials[0]; CHECK(w.name=="Wood"&&near(w.baseColor[0],.8f)&&w.metallic==0&&near(w.roughness,std::sqrt(2.f/100.f))&&contains(o.images[w.baseColorTex.image].path,"tex/wood.png"));
    const ModelMaterial& m=o.materials[1]; CHECK(near(m.metallic,1)&&near(m.roughness,.2f)&&m.roughnessTex.valid()&&near(m.normalScale,.5f)&&contains(o.images[m.normalTex.image].path,"tex/flat normal.png"));
    const ModelMaterial& g=o.materials[2]; CHECK(g.alphaMode==ModelAlphaMode::Blend&&near(g.baseColor[3],.3f));
    const ModelMaterial& l=o.materials[3]; CHECK(near(l.emissive[1],.5f)&&l.emissiveTex.hasTransform&&near(l.emissiveTex.offset[0],.5f)&&near(l.emissiveTex.scale[0],2)&&contains(o.images[l.emissiveTex.image].path,"tex/emit.png")); }
  CHECK(o.images.size()==4); for(auto& im:o.images) CHECK(!im.decoded.empty());
  { ModelData m=load(kM+"missing_mtl.obj"); CHECK(hasWarning(m,"material library not found")&&hasWarning(m,"unknown material")&&m.triangleCount()==1); }
  // Stage 2 single-mesh API still works on top of the new importer
  { MeshData merged; std::string e; CHECK(loadObjFromFile(kM+"groups.obj",merged,&e)&&merged.indices.size()==o.triangleCount()*3); }
}

// ------------------------------------------------------------------------------------------------ errors + fuzz
static void testErrors(){
  struct Case{ const char* file; const char* expect; } cases[]={
    {"truncated.glb","parse failed"},{"bad_magic.glb","parse failed"},{"bad_json.gltf","invalid JSON"},
    {"missing_bin.gltf","missing_bin.bin"},{"oob_accessor.gltf","validation failed"},{"bad_index.gltf","validation failed"},
    {"required_ext.gltf","KHR_draco_mesh_compression"},{"version1.gltf","version"},{"bad_anim.gltf","strictly increasing"},
    {"cycle.gltf",""},{"bad_index.obj","out of range"},{"does_not_exist.glb","cannot open"},{"../khronos/LICENSES.md","unsupported model format"}};
  for(const Case& c:cases){ ModelData m; m.name="dirty"; std::string e; bool ok=importModel(kM+c.file,m,&e);
    if(ok||e.empty()||!contains(e,c.expect)){ std::printf("  %s: ok=%d err='%s'\n",c.file,ok,e.c_str()); fails++; }
    CHECK(m.meshes.empty()&&m.name.empty()); }                                   // failed imports leave an empty model
  { ModelData m=load(kM+"missing_texture.gltf"); CHECK(hasWarning(m,"not loaded")&&m.images.size()==1&&m.images[0].decoded.empty()&&!m.images[0].error.empty()); }
  // fuzz: truncations and bit flips of every container type must fail cleanly or produce valid geometry (run under ASan/UBSan)
  std::mt19937 rng(42); int ok=0,rejected=0;
  auto run=[&](const std::vector<uint8_t>& d,const std::string& vpath,bool obj){
    ModelData m; ModelImportOptions opt; opt.decodeImages=false; bool r;
    if(obj) r=importObjModelFromString(std::string(d.begin(),d.end()),vpath,m,nullptr,opt); else r=importGltfFromMemory(d.data(),d.size(),vpath,m,nullptr,opt);
    if(r){ ok++; if(!validGeometry(m)){ fails++; std::printf("  fuzz produced invalid geometry (%s)\n",vpath.c_str()); } } else rejected++; };
  for(auto [file,obj]:{std::pair<const char*,bool>{"skinned.glb",false},{"hierarchy.gltf",false},{"groups.obj",true}}){
    std::vector<uint8_t> src=readFile(kM+file); std::string vp=kM+file;
    for(size_t cut=0;cut<src.size();cut+=std::max<size_t>(1,src.size()/150)) run(std::vector<uint8_t>(src.begin(),src.begin()+cut),vp,obj);
    for(int i=0;i<400;i++){ std::vector<uint8_t> m=src; int flips=1+(int)(rng()%6);
      for(int k=0;k<flips;k++) m[rng()%m.size()]^=(uint8_t)(1u<<(rng()%8)); run(m,vp,obj); }
  }
  std::printf("  fuzz: %d imported, %d rejected, 0 crashes\n",ok,rejected);
}

// ------------------------------------------------------------------------------------------------ AssetManager
static size_t deviceBuffers(const MockDevice& d){ return d.buffers.size(); }
static void testAssetManager(){
  MockDevice dev; Renderer renderer(dev); MaterialLibrary& ml=renderer.materials(); TextureManager& tm=renderer.textures();
  // warm-up frame at the final size: the renderer's persistent frame buffers and render targets exist before the baseline
  renderer.resize(800,600); { Scene empty; renderer.render(empty,Camera{}); }
  const size_t baseBuffers=deviceBuffers(dev), baseTextures=dev.textures.size(); const uint32_t baseInstances=ml.stats().instances;
  {
    AssetManager am(renderer);
    std::string err; ModelHandle h=am.loadModel(kM+"hierarchy.gltf",&err);
    CHECK(h.valid()&&err.empty()&&am.state(h)==AssetState::Ready&&am.refCount(h)==1);
    const ModelAsset* a=am.get(h); CHECK(a!=nullptr); if(!a) return;
    CHECK(a->materials.size()==4&&a->defaultMaterial.valid()&&a->meshes.size()==3&&a->meshes[0].size()==2);
    CHECK(a->textures.size()==7);                       // checker as BaseColor + as Normal, mr, occlusion, data-URI, orm, "tex space"
    CHECK(a->data.meshes[0].primitives[0].mesh.vertices.empty()&&a->data.images[0].decoded.empty());   // CPU copies freed after upload
    CHECK(a->meshBytes==(4+3+6+3)*sizeof(Vertex)+(6+3+6+3)*sizeof(uint32_t));
    // material translation onto the existing PBR system
    MaterialHandle m0=a->materials[0],m1=a->materials[1],m2=a->materials[2],m3=a->materials[3]; float v[3]; float s=0;
    CHECK(ml.isInstance(m0)&&ml.name(ml.parent(m0))=="M_ImportedPBR");
    CHECK(ml.getVector(m0,"BaseColor",v,3)&&near(v[1],.5f)&&ml.getScalar(m0,"Metallic",s)&&near(s,.7f)&&ml.getScalar(m0,"EmissiveIntensity",s)&&near(s,4));
    CHECK(ml.getVector(m0,"UVTiling",v,2)&&near(v[0],2)&&ml.getVector(m0,"UVOffset",v,2)&&near(v[1],.25f)&&ml.getScalar(m0,"AOStrength",s)&&near(s,.8f));
    CHECK((ml.gpuData(m0).flags&kGpuMetalRoughGB)&&!(ml.gpuData(m0).flags&kGpuPackedORM)&&ml.blendMode(m0)==BlendMode::Opaque);
    CHECK(ml.texture(m0,TextureSlot::Roughness)==ml.texture(m0,TextureSlot::Metallic)&&ml.texture(m0,TextureSlot::AmbientOcclusion)!=ml.texture(m0,TextureSlot::Metallic));
    CHECK(tm.info(ml.texture(m0,TextureSlot::BaseColor))->usage==TextureUsage::BaseColor&&tm.info(ml.texture(m0,TextureSlot::Metallic))->usage==TextureUsage::PackedORM);
    CHECK(ml.blendMode(m1)==BlendMode::Masked&&ml.twoSided(m1)&&ml.getScalar(m1,"OpacityMaskClip",s)&&near(s,.4f));
    CHECK(ml.blendMode(m2)==BlendMode::Translucent&&(ml.gpuData(m2).flags&kGpuPackedORM)&&ml.getScalar(m2,"Opacity",s)&&near(s,.5f)&&ml.getScalar(m2,"Specular",s)&&near(s,0));
    CHECK((ml.gpuData(m3).flags&kGpuUnlit)&&ml.textureUVSet(m3,TextureSlot::Emissive)==1&&ml.textureUVSet(m3,TextureSlot::BaseColor)==0&&(ml.gpuData(m3).flags&kGpuHasNormalMap));
    { float r=0,mt=0; CHECK(ml.getScalar(a->defaultMaterial,"Roughness",r)&&r==1&&ml.getScalar(a->defaultMaterial,"Metallic",mt)&&mt==1); }
    // cache: other spellings of the same path return the same handle
    ModelHandle h2=am.loadModel(NX_SOURCE_DIR "/tests/data/models/../models/./hierarchy.gltf");
    CHECK(h2==h&&am.refCount(h)==2&&am.stats().cacheHits==1&&am.find(kM+"hierarchy.gltf")==h);
    // dependencies: a second model with the same external images shares TextureManager entries
    ModelHandle hc=am.loadModel(kM+"hierarchy_copy.gltf"); const ModelAsset* ac=am.get(hc);
    CHECK(ac&&ac->materials[0]!=a->materials[0]);
    TextureId sharedChecker=ml.texture(a->materials[0],TextureSlot::BaseColor);
    CHECK(ml.texture(ac->materials[0],TextureSlot::BaseColor)==sharedChecker&&tm.info(sharedChecker)->refCount==2);
    CHECK(ml.texture(ac->materials[1],TextureSlot::BaseColor)!=ml.texture(a->materials[1],TextureSlot::BaseColor));   // embedded data: URI stays per model
    // instantiate into a scene and render
    Scene scene; ModelInstance inst=am.instantiate(h,scene);
    CHECK(inst.valid()&&scene.aliveCount()==5&&!inst.nodes[4].valid()&&inst.nodes[3].valid()&&am.refCount(h)==3);
    CHECK(renderer.drawableCount()==4&&scene.get(inst.nodes[1]).parent.index==inst.nodes[0].index);
    scene.updateTransforms(); CHECK(nearV(scene.get(inst.nodes[3]).world.transformPoint({2,0,0}),{1,4,-1}));
    renderer.resize(800,600); Camera cam; cam.position={0,3,14};
    RenderStats st=renderer.render(scene,cam);
    CHECK(st.drawn==4&&st.culled==0&&st.translucent==1&&st.skipped==0&&dev.draws>=4);
    { const MockDevice::PassRec* lp=dev.lastPass("Lighting"); std::set<std::string> fsUsed; if(lp) for(uint32_t p:lp->drawPipes) fsUsed.insert(dev.pipes[p].fs);
      CHECK(fsUsed==std::set<std::string>({"fs_opaque","fs_masked","fs_translucent"})); }    // imported alpha modes -> lighting pipelines
    // skinned model: drawn in bind pose (jointWorld*inverseBind = identity here), the skinned node's own (5,0,0) is ignored
    ModelHandle sk=am.loadModel(kM+"skinned.glb"); ModelInstance si=am.instantiate(sk,scene);
    CHECK(si.skinnedMeshes.size()==1); scene.updateTransforms();
    CHECK(nearV(scene.get(si.skinnedMeshes[0]).world.transformPoint({0,0,0}),{0,0,0})&&nearV(scene.get(si.nodes[4]).world.transformPoint({0,0,0}),{5,0,0}));
    CHECK(nearV(scene.get(si.nodes[3]).world.transformPoint({0,0,0}),{0,2,0}));                 // Head joint entity
    size_t drawablesWithSkin=renderer.drawableCount();
    am.destroyInstance(si,scene); CHECK(!si.valid()&&renderer.drawableCount()==drawablesWithSkin-1&&am.refCount(sk)==1);
    am.destroyInstance(inst,scene); CHECK(scene.aliveCount()==0&&renderer.drawableCount()==0&&am.refCount(h)==2);
    // failures are cached handles with an error; a later load retries
    ModelHandle bad=am.loadModel(kM+"does_not_exist.gltf",&err); CHECK(bad.valid()&&am.state(bad)==AssetState::Failed&&contains(err,"cannot open")&&!am.get(bad));
    CHECK(am.instantiate(bad,scene).valid()==false);
    // release + garbage collection
    am.release(h); am.release(h2); CHECK(am.refCount(h)==0&&am.state(h)==AssetState::Ready);
    am.release(bad); CHECK(am.collectGarbage()==2&&am.state(h)==AssetState::Invalid&&!am.get(h)&&am.state(bad)==AssetState::Invalid);
    CHECK(tm.info(sharedChecker)->refCount==1);                                                  // still used by hierarchy_copy
    ModelHandle again=am.loadModel(kM+"hierarchy.gltf"); CHECK(again.valid()&&again!=h&&am.state(again)==AssetState::Ready);   // stale handle never aliases
    am.release(again); am.release(hc); am.release(sk); CHECK(am.collectGarbage()==3);
    CHECK(am.stats().ready==0&&am.stats().unloaded==5&&am.stats().importsFailed==1);
  }
  CHECK(deviceBuffers(dev)==baseBuffers&&ml.stats().instances==baseInstances);                    // meshes + material instances freed
  tm.collectGarbage(); CHECK(dev.textures.size()==baseTextures);                                 // textures now unreferenced -> collectable

  // ---- asynchronous loading with the background thread ----
  { AssetManager am(renderer);
    auto t0=std::chrono::steady_clock::now();
    ModelHandle big=am.loadModelAsync(kK+"MetalRoughSpheresNoTextures/glTF-Binary/MetalRoughSpheresNoTextures.glb");
    ModelHandle sk=am.loadModelAsync(kM+"skinned.glb"), obj=am.loadModelAsync(kM+"groups.obj"), miss=am.loadModelAsync(kM+"nope.glb");
    ModelHandle dup=am.loadModelAsync(kM+"skinned.glb");
    double callMs=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-t0).count();
    CHECK(dup==sk&&am.refCount(sk)==2&&am.state(big)==AssetState::Loading);
    // main thread keeps working (decoding images itself) while the loader thread parses/decodes: exercises decoder thread safety
    int mainWork=0; while(am.stats().loading>0&&mainWork<200){ Image img; loadImageFile(NX_SOURCE_DIR "/assets/textures/tiles_albedo.jpg",img); mainWork++; am.update(); }
    CHECK(am.waitIdle());
    double totalMs=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-t0).count();
    CHECK(am.state(big)==AssetState::Ready&&am.state(sk)==AssetState::Ready&&am.state(obj)==AssetState::Ready&&am.state(miss)==AssetState::Failed);
    CHECK(callMs*10<totalMs);
    std::printf("  async: 5 requests issued in %.3f ms, all finalized after %.1f ms (main thread decoded %d images meanwhile)\n",callMs,totalMs,mainWork);
    const ModelAsset* b=am.get(big); CHECK(b&&b->materials.size()==98&&b->meshBytes>20u*1024*1024);
    Scene scene; ModelInstance i=am.instantiate(big,scene); renderer.resize(800,600); Camera cam; cam.position={0.0045f,.0045f,.03f}; cam.nearZ=.001f;
    scene.updateTransforms(); RenderStats st=renderer.render(scene,cam);
    CHECK(st.drawn+st.culled==123&&st.drawn>0);
    am.destroyInstance(i,scene);
  }
  // ---- deterministic finalize budget (no thread) ----
  { AssetManagerDesc d; d.backgroundThread=false; d.maxFinalizePerUpdate=1; AssetManager am(renderer,d);
    ModelHandle a=am.loadModelAsync(kM+"skinned.glb"), b=am.loadModelAsync(kM+"groups.obj"), c=am.loadModelAsync(kK+"Box/glTF/Box.gltf");
    CHECK(am.state(a)==AssetState::Loading&&am.state(c)==AssetState::Loading);
    CHECK(am.update()==1&&am.state(a)==AssetState::Ready&&am.state(b)==AssetState::Loading);
    CHECK(am.update()==1&&am.update()==1&&am.update()==0&&am.state(c)==AssetState::Ready); }
  // ---- release while loading: result is finalized, then collectable ----
  { AssetManager am(renderer); ModelHandle h=am.loadModelAsync(kM+"groups.obj"); am.release(h);
    CHECK(am.collectGarbage()==0); CHECK(am.waitFor(h)&&am.state(h)==AssetState::Ready); CHECK(am.collectGarbage()==1); }
  // ---- destructor with work still queued must not hang or leak ----
  { AssetManager am(renderer); for(int i=0;i<4;i++) am.loadModelAsync(kK+"MetalRoughSpheresNoTextures/glTF-Binary/MetalRoughSpheresNoTextures.glb");
    am.loadModelAsync(kM+"skinned.glb"); }
  CHECK(deviceBuffers(dev)==baseBuffers&&ml.stats().instances==baseInstances);
}

// Regression (found by fuzzing): a JPEG whose DHT declares more codes than the code space allows wrote outside the 512-entry Huffman lookup.
static void testCorruptJpeg(){
  std::printf("models: corrupt JPEG Huffman table is rejected\n");
  std::vector<uint8_t> j={0xFF,0xD8, 0xFF,0xC4,0x00,0x00, 0x00};                    // SOI, DHT (length patched below), class 0 / id 0
  uint8_t counts[16]={}; counts[0]=200; counts[1]=200;                                // 400 codes of length <= 2: impossible
  j.insert(j.end(),counts,counts+16); for(int i=0;i<256;i++) j.push_back((uint8_t)i);
  const size_t len=j.size()-4; j[4]=(uint8_t)(len>>8); j[5]=(uint8_t)len; j.push_back(0xFF); j.push_back(0xD9);
  Image im; std::string err; CHECK(!decodeImage(j.data(),j.size(),im,&err));
}

static void testCorruptGltfBufferView(){
  std::printf("models: bufferView outside its buffer is rejected (sparse accessor)\n");
  const std::string j="{\"asset\":{\"version\":\"2.0\"},\"buffers\":[{\"byteLength\":4,\"uri\":\"data:application/octet-stream;base64,AAAAAA==\"}],"
    "\"bufferViews\":[{\"buffer\":0,\"byteOffset\":100000,\"byteLength\":4}],\"accessors\":[{\"componentType\":5126,\"count\":4,\"type\":\"SCALAR\","
    "\"sparse\":{\"count\":1,\"indices\":{\"bufferView\":0,\"componentType\":5123},\"values\":{\"bufferView\":0}}}]}";
  ModelData md; std::string err; CHECK(!importGltfFromMemory((const uint8_t*)j.data(),j.size(),"corrupt.gltf",md,&err)); CHECK(err.find("outside")!=std::string::npos);
}

int main(){
  testCorruptGltfBufferView(); testCorruptJpeg();
  testKhronos(); testOwnFixtures(); testErrors(); testAssetManager();
  std::printf(fails?"%d FAILED\n":"MODEL TESTS PASSED\n",fails); return fails?1:0;
}
