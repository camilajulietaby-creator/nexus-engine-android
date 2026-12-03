// Editor animation (Stage 7): animation preview / play-mode playback, skeleton visualisation, the "animation" panel (clips, state machine, parameters,
// keyframes) and the procedural test character. All panel data is plain JSON, like the other panels (the iOS UI and the tests read the same thing).
#include "Editor.h"
#include "../engine/animation/Controller.h"
#include <algorithm>
#include <cmath>
#include <cstring>
#include <filesystem>
#include <fstream>
namespace fs=std::filesystem;
namespace nx::editor {
using namespace nx::anim;
static Json jv3(Vec3 v){ Json a=Json::array(); a.push(v.x); a.push(v.y); a.push(v.z); return a; }

anim::AnimationSystem& Editor::animationSystem(){
  if(!anim_){ anim_=std::make_unique<anim::AnimationSystem>(w_,jobs_); anim_->onEvent=[this](ObjectId id,const AnimEvent& ev,const std::string& clip){
      if(!logAnimationEvents) return; const Object* o=w_.find(id); logInfo("anim",(o?o->name:"#"+std::to_string(id))+": event '"+ev.name+"' ("+clip+")"); }; }
  return *anim_; }
void Editor::advanceAnimation(float dt){
  anim::AnimationSystem& a=animationSystem(); a.settings.applyRootMotion=playing_;
  const bool run=playing_?!paused_:animPreview; Camera cam=viewCamera();
  a.update(run?dt:0.f,&cam); }
ObjectId Editor::createTestCharacter(std::string* err){
  auto fail=[&](const std::string& m)->ObjectId{ if(err)*err=m; logError("editor",m); return 0; };
  if(project_.root().empty()) return fail("open a project first");
  const std::string dir="Assets/TestCharacter", gltf=dir+"/TestCharacter.gltf", ctl=dir+"/TestCharacter.nxcontroller"; std::error_code ec; fs::create_directories(project_.abs(dir),ec);
  std::string e; if(!writeTestCharacterFiles(project_.abs(dir),&e)) return fail("cannot write the test character: "+e);
  ObjectId id=addModel(gltf); if(!id) return 0; beginGroup("Test character"); touch(id); w_.addComponent(id,"Animator"); w_.setProperty(id,"Animator","controller",Json(ctl)); endGroup(); w_.touch(); return id; }
bool Editor::addAnimator(ObjectId id,std::string* err){
  if(!w_.hasComponent(id,"Model")){ if(err)*err="the object has no Model component"; return false; } return addComponent(id,"Animator",err); }

// ================================================================================================ procedural test character
namespace {
struct Buf { std::vector<uint8_t> d; size_t add(const void* p,size_t n){ while(d.size()%4) d.push_back(0); size_t o=d.size(); d.insert(d.end(),(const uint8_t*)p,(const uint8_t*)p+n); return o; } };
struct BoneSpec { const char* name; int parent; Vec3 t; Vec3 c, h; };   // joint-space box centre / half extents (h.x<0: no geometry)
const BoneSpec kBones[]={ {"Root",-1,{0,0,0},{0,0,0},{-1,0,0}}, {"Hips",0,{0,1,0},{0,0,0},{.18f,.1f,.1f}}, {"Spine",1,{0,.1f,0},{0,.2f,0},{.17f,.2f,.09f}}, {"Head",2,{0,.45f,0},{0,.12f,0},{.1f,.12f,.1f}},
  {"ArmL",2,{.22f,.35f,0},{.18f,0,0},{.18f,.05f,.05f}}, {"ArmR",2,{-.22f,.35f,0},{-.18f,0,0},{.18f,.05f,.05f}}, {"LegL",1,{.1f,-.1f,0},{0,-.4f,0},{.07f,.4f,.07f}}, {"LegR",1,{-.1f,-.1f,0},{0,-.4f,0},{.07f,.4f,.07f}} };
constexpr int kBoneCount=8;
struct RotSpec { int bone; Vec3 axis; float amp, phase; };
struct ClipSpec { const char* name; float dur; Vec3 rootMove; std::vector<RotSpec> rot; bool settle; };   // settle: ends at the last pose (no loop closure)
std::vector<ClipSpec> clipSpecs(){
  const Vec3 X{1,0,0}, Z{0,0,1};
  return { {"Idle",2.f,{},{{2,X,3.f,0},{3,X,2.f,1.f},{4,Z,2.f,0},{5,Z,-2.f,0}},false},
           {"Walk",1.f,{0,0,-1.5f},{{6,X,30.f,0},{7,X,30.f,kPi},{4,X,-20.f,kPi},{5,X,-20.f,0},{1,Z,4.f,0}},false},
           {"Run",.6f,{0,0,-2.4f},{{6,X,55.f,0},{7,X,55.f,kPi},{4,X,-45.f,kPi},{5,X,-45.f,0},{2,X,12.f,0}},false},
           {"Jump",.7f,{},{{6,X,-60.f,0},{7,X,-60.f,0},{4,Z,70.f,0},{5,Z,-70.f,0}},true},
           {"Fall",.8f,{},{{6,X,-20.f,0},{7,X,20.f,0},{4,Z,50.f,0},{5,Z,-50.f,0}},false},
           {"Attack",.6f,{},{{5,X,-110.f,0},{2,Z,10.f,0}},true},
           {"Hit",.4f,{},{{2,X,-25.f,0},{3,X,-20.f,0}},true},
           {"Death",1.2f,{},{{1,X,-85.f,0}},true},
           {"Reload",.9f,{},{{4,X,-60.f,0},{5,X,-60.f,0},{3,X,10.f,0}},true} }; }
}
bool writeTestCharacterFiles(const std::string& absDir,std::string* err){
  Buf B; Json root=Json::object(); Json bufferViews=Json::array(), accessors=Json::array(), nodes=Json::array();
  auto view=[&](size_t off,size_t len,int target){ Json v=Json::object(); v.set("buffer",0); v.set("byteOffset",(uint64_t)off); v.set("byteLength",(uint64_t)len); if(target) v.set("target",target); bufferViews.push(v); return (int)bufferViews.size()-1; };
  auto acc=[&](int bv,int comp,size_t count,const char* type,const std::vector<float>* mn=nullptr,const std::vector<float>* mx=nullptr){ Json a=Json::object(); a.set("bufferView",bv); a.set("componentType",comp); a.set("count",(uint64_t)count); a.set("type",type);
    if(mn){ Json x=Json::array(); for(float f:*mn) x.push(f); a.set("min",x); } if(mx){ Json x=Json::array(); for(float f:*mx) x.push(f); a.set("max",x); } accessors.push(a); return (int)accessors.size()-1; };
  // ---- geometry: one box per bone, rigidly bound to its joint ----
  std::vector<float> pos, nor; std::vector<uint16_t> joints; std::vector<float> weights; std::vector<uint32_t> idx; Vec3 lo{1e9f,1e9f,1e9f}, hi{-1e9f,-1e9f,-1e9f};
  std::vector<Vec3> gpos(kBoneCount); for(int i=0;i<kBoneCount;i++){ const BoneSpec& b=kBones[i]; gpos[(size_t)i]=(b.parent>=0?gpos[(size_t)b.parent]:Vec3{})+b.t; }
  for(int i=0;i<kBoneCount;i++){ const BoneSpec& b=kBones[i]; if(b.h.x<0) continue; const Vec3 c=gpos[(size_t)i]+b.c;
    static const int N[6][3]={{1,0,0},{-1,0,0},{0,1,0},{0,-1,0},{0,0,1},{0,0,-1}};
    for(int f=0;f<6;f++){ Vec3 n{(float)N[f][0],(float)N[f][1],(float)N[f][2]}; Vec3 u=std::fabs(n.y)>.5f?Vec3{1,0,0}:Vec3{0,1,0}; Vec3 v=cross(n,u); u=cross(v,n); uint32_t base=(uint32_t)(pos.size()/3);
      const float su[4]={-1,1,1,-1}, sv[4]={-1,-1,1,1};
      for(int k=0;k<4;k++){ Vec3 off{ (u.x*su[k]+v.x*sv[k])*b.h.x, (u.y*su[k]+v.y*sv[k])*b.h.y, (u.z*su[k]+v.z*sv[k])*b.h.z }; Vec3 q=c+Vec3{n.x*b.h.x,n.y*b.h.y,n.z*b.h.z}+off;
        pos.push_back(q.x); pos.push_back(q.y); pos.push_back(q.z); nor.push_back(n.x); nor.push_back(n.y); nor.push_back(n.z); lo=vmin(lo,q); hi=vmax(hi,q);
        joints.push_back((uint16_t)i); joints.push_back(0); joints.push_back(0); joints.push_back(0); weights.push_back(1); weights.push_back(0); weights.push_back(0); weights.push_back(0); }
      // winding: (u x v) must agree with n for counter-clockwise faces seen from outside
      const bool flip=dot(cross(u,v),n)<0; static const uint32_t q0[6]={0,1,2,0,2,3}; static const uint32_t q1[6]={0,2,1,0,3,2}; for(int k=0;k<6;k++) idx.push_back(base+(flip?q1[k]:q0[k])); } }
  const size_t vc=pos.size()/3; if(!vc){ if(err)*err="no geometry"; return false; }
  int vPos=view(B.add(pos.data(),pos.size()*4),pos.size()*4,34962), vNor=view(B.add(nor.data(),nor.size()*4),nor.size()*4,34962), vJnt=view(B.add(joints.data(),joints.size()*2),joints.size()*2,34962),
      vWgt=view(B.add(weights.data(),weights.size()*4),weights.size()*4,34962), vIdx=view(B.add(idx.data(),idx.size()*4),idx.size()*4,34963);
  std::vector<float> mn{lo.x,lo.y,lo.z}, mx{hi.x,hi.y,hi.z};
  int aPos=acc(vPos,5126,vc,"VEC3",&mn,&mx), aNor=acc(vNor,5126,vc,"VEC3"), aJnt=acc(vJnt,5123,vc,"VEC4"), aWgt=acc(vWgt,5126,vc,"VEC4"), aIdx=acc(vIdx,5125,idx.size(),"SCALAR");
  // ---- skeleton nodes (0..7 joints, 8 = skinned body) + inverse bind matrices (translation only) ----
  std::vector<float> ibm; for(int i=0;i<kBoneCount;i++){ float m[16]={1,0,0,0, 0,1,0,0, 0,0,1,0, -gpos[(size_t)i].x,-gpos[(size_t)i].y,-gpos[(size_t)i].z,1}; ibm.insert(ibm.end(),m,m+16); }
  int aIbm=acc(view(B.add(ibm.data(),ibm.size()*4),ibm.size()*4,0),5126,(size_t)kBoneCount,"MAT4");
  for(int i=0;i<kBoneCount;i++){ Json n=Json::object(); n.set("name",kBones[i].name); Json t=Json::array(); t.push(kBones[i].t.x); t.push(kBones[i].t.y); t.push(kBones[i].t.z); n.set("translation",t);
    Json ch=Json::array(); for(int k=0;k<kBoneCount;k++) if(kBones[k].parent==i) ch.push(k); if(ch.size()) n.set("children",ch); nodes.push(n); }
  { Json n=Json::object(); n.set("name","Body"); n.set("mesh",0); n.set("skin",0); nodes.push(n); }
  // ---- animations ----
  Json anims=Json::array(); const float kDeg=kPi/180.f;
  for(const ClipSpec& cs:clipSpecs()){ Json an=Json::object(); an.set("name",cs.name); Json samplers=Json::array(), channels=Json::array(); const int N=cs.settle?4:8; std::vector<float> times; for(int k=0;k<=N;k++) times.push_back(cs.dur*(float)k/(float)N);
    std::vector<float> tmn{0}, tmx{cs.dur}; int aT=acc(view(B.add(times.data(),times.size()*4),times.size()*4,0),5126,times.size(),"SCALAR",&tmn,&tmx);
    auto addChan=[&](int node,const char* path,int accessor){ Json s=Json::object(); s.set("input",aT); s.set("output",accessor); s.set("interpolation","LINEAR"); samplers.push(s); Json c=Json::object(); c.set("sampler",(int)samplers.size()-1);
      Json t=Json::object(); t.set("node",node); t.set("path",path); c.set("target",t); channels.push(c); };
    std::vector<int> done;
    for(int b=0;b<kBoneCount;b++){ std::vector<float> q; bool any=false; Quat qq; for(int k=0;k<=N;k++){ float ph=2*kPi*(float)k/(float)N; Quat r; for(const RotSpec& rs:cs.rot) if(rs.bone==b){ any=true; float ang=cs.settle?rs.amp*kDeg*(float)k/(float)N:rs.amp*kDeg*std::sin(ph+rs.phase); r=(r*Quat::fromAxisAngle(rs.axis,ang)).normalized(); }
        q.push_back(r.x); q.push_back(r.y); q.push_back(r.z); q.push_back(r.w); } (void)qq;
      if(any) addChan(b,"rotation",acc(view(B.add(q.data(),q.size()*4),q.size()*4,0),5126,times.size(),"VEC4")); }
    if(cs.rootMove.x!=0||cs.rootMove.y!=0||cs.rootMove.z!=0){ std::vector<float> t; for(int k=0;k<=N;k++){ float f=(float)k/(float)N; t.push_back(cs.rootMove.x*f); t.push_back(cs.rootMove.y*f); t.push_back(cs.rootMove.z*f); }
      addChan(0,"translation",acc(view(B.add(t.data(),t.size()*4),t.size()*4,0),5126,times.size(),"VEC3")); }
    an.set("samplers",samplers); an.set("channels",channels); anims.push(an); }
  Json prim=Json::object(); Json at=Json::object(); at.set("POSITION",aPos); at.set("NORMAL",aNor); at.set("JOINTS_0",aJnt); at.set("WEIGHTS_0",aWgt); prim.set("attributes",at); prim.set("indices",aIdx);
  Json prims=Json::array(); prims.push(prim); Json mesh=Json::object(); mesh.set("name","Body"); mesh.set("primitives",prims); Json meshes=Json::array(); meshes.push(mesh);
  Json skin=Json::object(); skin.set("name","Rig"); skin.set("inverseBindMatrices",aIbm); Json jn=Json::array(); for(int i=0;i<kBoneCount;i++) jn.push(i); skin.set("joints",jn); skin.set("skeleton",0); Json skins=Json::array(); skins.push(skin);
  Json sc=Json::object(); Json sn=Json::array(); sn.push(0); sn.push(kBoneCount); sc.set("nodes",sn); Json scenes=Json::array(); scenes.push(sc);
  Json asset=Json::object(); asset.set("version","2.0"); asset.set("generator","NEXUS ENGINE test character"); root.set("asset",asset); root.set("scene",0); root.set("scenes",scenes); root.set("nodes",nodes); root.set("meshes",meshes); root.set("skins",skins);
  root.set("animations",anims); Json bufs=Json::array(); Json b0=Json::object(); b0.set("uri","TestCharacter.bin"); b0.set("byteLength",(uint64_t)B.d.size()); bufs.push(b0); root.set("buffers",bufs); root.set("bufferViews",bufferViews); root.set("accessors",accessors);
  std::error_code ec; fs::create_directories(absDir,ec);
  { std::ofstream f(absDir+"/TestCharacter.bin",std::ios::binary); if(!f){ if(err)*err="cannot write TestCharacter.bin"; return false; } f.write((const char*)B.d.data(),(std::streamsize)B.d.size()); }
  { std::ofstream f(absDir+"/TestCharacter.gltf"); if(!f){ if(err)*err="cannot write TestCharacter.gltf"; return false; } f<<root.dump(1); }
  AnimationController c=makeHumanoidController({},1.5f,4.f); c.name="TestCharacter"; return c.save(absDir+"/TestCharacter.nxcontroller",err); }

// ================================================================================================ panel
Json Editor::animationJson(){
  Json j=Json::object(); j.set("playing",playing_); j.set("preview",animPreview); j.set("showSkeletons",showSkeletons); j.set("logEvents",logAnimationEvents);
  anim::AnimationSystem& sys=animationSystem(); const AnimationStats& st=sys.stats; Json s=Json::object(); s.set("animators",st.animators); s.set("evaluated",st.evaluated); s.set("culled",st.culled); s.set("gpuSkinned",st.gpuSkinned);
  s.set("cpuSkinned",st.cpuSkinned); s.set("bones",st.bones); s.set("pending",st.pending); s.set("updateMs",st.lastUpdateMs); j.set("stats",s); j.set("timeScale",sys.settings.timeScale);
  Json is=Json::array(); for(auto& m:sys.issues()) is.push(m); j.set("issues",is);
  Json list=Json::array(); for(ObjectId id:sys.animatedObjects()){ Json o=Json::object(); o.set("id",(uint64_t)id); const Object* ob=w_.find(id); o.set("name",ob?ob->name:""); list.push(o); } j.set("objects",list);
  ObjectId id=primary(); const Object* ob=id?w_.find(id):nullptr; j.set("object",(uint64_t)id); j.set("hasModel",ob&&ob->model.has_value()); j.set("hasAnimator",ob&&ob->animator.has_value());
  Animator* an=id?sys.animator(id):nullptr; const ModelRig* rig=id?sys.rig(id):nullptr; j.set("active",an!=nullptr); if(!an||!rig) return j;
  const Skeleton& sk=*rig->skeleton; Json skj=Json::object(); skj.set("bones",(uint64_t)sk.boneCount()); Json bn=Json::array(); for(size_t i=0;i<sk.boneCount()&&i<256;i++){ Json b=Json::object(); b.set("name",sk.bone((int)i).name); b.set("parent",sk.parentOf((int)i)); b.set("depth",sk.depthOf((int)i)); bn.push(b); } skj.set("list",bn);
  skj.set("skins",(uint64_t)rig->skins.size()); j.set("skeleton",skj);
  Json clips=Json::array(); for(const std::string& n:rig->clips->names()){ auto c=rig->clips->find(n); if(!c) continue; Json o=Json::object(); o.set("name",n); o.set("duration",c->duration); o.set("loop",c->loop);
    o.set("tracks",(uint64_t)c->tracks.size()); o.set("keys",(uint64_t)c->keyframeCount()); o.set("events",(uint64_t)c->events.size()); clips.push(o); } j.set("clips",clips);
  Json cur=Json::object(); cur.set("clip",an->currentClipName()); cur.set("state",an->currentStateName()); cur.set("nextState",an->nextStateName()); cur.set("inTransition",an->inTransition()); cur.set("transitionProgress",an->transitionProgress());
  cur.set("time",an->time()); cur.set("normalizedTime",an->normalizedTime()); cur.set("speed",an->speed()); cur.set("paused",an->paused()); cur.set("finished",an->finished()); cur.set("direct",an->directActive()); cur.set("layers",(uint64_t)an->layerCount());
  Json ls=Json::array(); for(size_t l=0;l<an->layerCount();l++){ Json o=Json::object(); o.set("state",an->currentStateName((int)l)); o.set("weight",an->layerWeight((int)l)); o.set("clip",an->currentClipName((int)l)); ls.push(o); } cur.set("layerStates",ls); j.set("current",cur);
  if(const AnimationController* c=an->controller()){ Json cj=Json::object(); cj.set("name",c->name); Json ps=Json::array(); for(size_t i=0;i<c->params.size();i++){ Json p=Json::object(); p.set("name",c->params[i].name);
      p.set("type",c->params[i].type==anim::ParamType::Float?"float":c->params[i].type==anim::ParamType::Int?"int":c->params[i].type==anim::ParamType::Bool?"bool":"trigger"); p.set("value",an->paramValues()[i]); ps.push(p); } cj.set("params",ps);
    Json lays=Json::array(); for(const Layer& L:c->layers){ Json o=Json::object(); o.set("name",L.name); Json sts=Json::array(); for(const State& stt:L.states) sts.push(stt.name); o.set("states",sts); o.set("weight",L.weight); o.set("additive",L.blend==LayerBlend::Additive); lays.push(o); }
    cj.set("layers",lays); j.set("controller",cj); }
  // keyframes of the clip being played (capped so the payload stays small)
  if(auto c=rig->clips->find(cur["clip"].asString())){ Json kf=Json::object(); kf.set("clip",c->name); kf.set("duration",c->duration); Json tr=Json::array(); size_t n=0;
    for(const BoneTrack& t:c->tracks){ if(n++>=64) break; Json o=Json::object(); o.set("bone",t.bone); auto times=[&](const std::vector<float>& v){ Json a=Json::array(); for(size_t k=0;k<v.size()&&k<64;k++) a.push(v[k]); return a; };
      o.set("translation",times(t.translation.times)); o.set("rotation",times(t.rotation.times)); o.set("scale",times(t.scale.times)); tr.push(o); } kf.set("tracks",tr); j.set("keyframes",kf); }
  Json rm=Json::object(); const RootDelta& d=an->rootDelta(); rm.set("enabled",an->rootMotion.enabled); rm.set("delta",jv3(d.pos)); rm.set("yaw",d.yaw); j.set("rootMotion",rm); return j; }
void Editor::drawAnimationGizmos(){
  if(!showSkeletons||!anim_) return; ObjectId pr=primary();
  for(ObjectId id:anim_->animatedObjects()){ if(!w_.effectiveVisible(id)) continue; const bool sel=isSelected(id); if(!sel&&!showAllSkeletons) continue; anim_->drawSkeleton(dd_,id,sel?Vec3{.3f,1.f,.6f}:Vec3{.3f,.65f,.4f},sel?1.f:.5f); } (void)pr; }
}
