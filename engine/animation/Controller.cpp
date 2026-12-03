#include "Controller.h"
#include "../core/FileIO.h"
#include <algorithm>
#include <numeric>
namespace nx::anim {
const char* toString(BlendType t){ switch(t){ case BlendType::Simple1D: return "simple1d"; case BlendType::Freeform2DCartesian: return "freeform2d_cartesian";
  case BlendType::Freeform2DDirectional: return "freeform2d_directional"; default: return "direct"; } }

// ---------------------------------------------------------------------------------------------- blend weights
static float angle2(V2 a,V2 b){ float la=std::sqrt(a.x*a.x+a.y*a.y), lb=std::sqrt(b.x*b.x+b.y*b.y); if(la<1e-6f||lb<1e-6f) return 0.f; return std::atan2(a.x*b.y-a.y*b.x,a.x*b.x+a.y*b.y); }
void blendWeights(const BlendTree& t,float x,float y,const std::vector<float>* direct,std::vector<float>& w){
  const size_t n=t.children.size(); w.assign(n,0.f); if(n==0) return; if(n==1){ w[0]=1.f; return; }
  switch(t.type){
    case BlendType::Simple1D: {
      std::vector<size_t> ord(n); std::iota(ord.begin(),ord.end(),0); std::stable_sort(ord.begin(),ord.end(),[&](size_t a,size_t b){ return t.children[a].threshold<t.children[b].threshold; });
      if(x<=t.children[ord.front()].threshold){ w[ord.front()]=1; return; } if(x>=t.children[ord.back()].threshold){ w[ord.back()]=1; return; }
      for(size_t k=0;k+1<n;k++){ float a=t.children[ord[k]].threshold, b=t.children[ord[k+1]].threshold; if(x>=a&&x<=b){ float s=b>a?(x-a)/(b-a):1.f; w[ord[k]]=1.f-s; w[ord[k+1]]=s; return; } }
      w[ord.back()]=1; return; }
    case BlendType::Freeform2DCartesian: case BlendType::Freeform2DDirectional: {
      const bool dirn=t.type==BlendType::Freeform2DDirectional; const V2 p{x,y}; float sum=0; const float lp=std::sqrt(x*x+y*y);
      for(size_t i=0;i<n;i++){ const V2 pi=t.children[i].pos; float hmin=1.f;
        for(size_t j=0;j<n&&hmin>0;j++){ if(j==i) continue; const V2 pj=t.children[j].pos; float h;
          if(!dirn){ V2 ij{pj.x-pi.x,pj.y-pi.y}, ip{p.x-pi.x,p.y-pi.y}; float d=ij.x*ij.x+ij.y*ij.y; h=d>1e-12f?1.f-(ip.x*ij.x+ip.y*ij.y)/d:1.f; }
          else { float li=std::sqrt(pi.x*pi.x+pi.y*pi.y), lj=std::sqrt(pj.x*pj.x+pj.y*pj.y), mean=(li+lj)*.5f; const float mult=2.f;
            V2 vij,vip; if(mean<1e-6f){ vij={0,angle2(pi,pj)*mult}; vip={0,angle2(pi,p)*mult}; }
            else { vij={(lj-li)/mean,angle2(pi,pj)*mult}; vip={(lp-li)/mean,angle2(pi,p)*mult}; }
            float d=vij.x*vij.x+vij.y*vij.y; h=d>1e-12f?1.f-(vip.x*vij.x+vip.y*vij.y)/d:1.f; }
          hmin=std::min(hmin,std::max(0.f,h)); }
        w[i]=hmin; sum+=hmin; }
      if(sum<=1e-9f){ size_t best=0; float bd=1e30f; for(size_t i=0;i<n;i++){ float dx=t.children[i].pos.x-x,dy=t.children[i].pos.y-y,d=dx*dx+dy*dy; if(d<bd){ bd=d; best=i; } } std::fill(w.begin(),w.end(),0.f); w[best]=1; return; }
      for(float& v:w) v/=sum; return; }
    case BlendType::Direct: {
      float sum=0; for(size_t i=0;i<n;i++){ float v=direct&&i<direct->size()?std::max(0.f,(*direct)[i]):0.f; w[i]=v; sum+=v; }
      if(sum>1e-9f&&(t.normalizeDirect||sum>1.f)) for(float& v:w) v/=sum; return; }
  } }

// ---------------------------------------------------------------------------------------------- controller data
int AnimationController::addParam(const std::string& n,ParamType t,float def){ int i=findParam(n); if(i>=0){ params[(size_t)i].type=t; params[(size_t)i].def=def; return i; } params.push_back({n,t,def}); return (int)params.size()-1; }
int AnimationController::findParam(const std::string& n)const{ for(size_t i=0;i<params.size();i++) if(params[i].name==n) return (int)i; return -1; }
int AnimationController::findLayer(const std::string& n)const{ for(size_t i=0;i<layers.size();i++) if(layers[i].name==n) return (int)i; return -1; }
static bool bad(std::string* e,const std::string& m){ if(e) *e=m; return false; }
bool AnimationController::validate(std::string* err,const std::vector<std::string>* clips)const{
  auto hasClip=[&](const std::string& c){ return !clips||std::find(clips->begin(),clips->end(),c)!=clips->end(); };
  for(size_t i=0;i<params.size();i++){ if(params[i].name.empty()) return bad(err,"parameter without name"); for(size_t j=0;j<i;j++) if(params[j].name==params[i].name) return bad(err,"duplicate parameter '"+params[i].name+"'"); }
  auto motionOk=[&](const Motion& m,const std::string& where)->bool{
    if(m.empty()) return bad(err,where+": empty motion");
    if(m.isTree()){ if(m.blendTree>=(int)trees.size()) return bad(err,where+": blend tree index out of range"); return true; }
    if(!hasClip(m.clip)) return bad(err,where+": unknown clip '"+m.clip+"'"); return true; };
  for(size_t ti=0;ti<trees.size();ti++){ const BlendTree& t=trees[ti]; std::string w="blend tree '"+t.name+"'";
    if(t.children.empty()) return bad(err,w+" has no children");
    if(t.type==BlendType::Simple1D&&t.paramX.empty()) return bad(err,w+" needs a parameter");
    if(t.type!=BlendType::Direct&&t.type!=BlendType::Simple1D&&(t.paramX.empty()||t.paramY.empty())) return bad(err,w+" needs two parameters");
    if(!t.paramX.empty()&&findParam(t.paramX)<0) return bad(err,w+": unknown parameter '"+t.paramX+"'");
    if(!t.paramY.empty()&&findParam(t.paramY)<0) return bad(err,w+": unknown parameter '"+t.paramY+"'");
    for(const BlendChild& c:t.children){ if(!motionOk(c.motion,w)) return false; if(c.motion.isTree()&&c.motion.blendTree<=(int)ti) return bad(err,w+": child tree must have a higher index than its parent (no cycles)");
      if(t.type==BlendType::Direct&&findParam(c.directParam)<0) return bad(err,w+": direct child without a valid parameter");
      if(!std::isfinite(c.threshold)||!std::isfinite(c.pos.x)||!std::isfinite(c.pos.y)) return bad(err,w+": non finite threshold/position"); if(!(c.timeScale>0)) return bad(err,w+": timeScale must be > 0"); } }
  if(layers.empty()) return bad(err,"controller has no layers");
  for(const Layer& l:layers){ std::string w="layer '"+l.name+"'";
    if(l.states.empty()) return bad(err,w+" has no states"); if(l.defaultState<0||l.defaultState>=(int)l.states.size()) return bad(err,w+": default state out of range");
    if(!l.weightParam.empty()&&findParam(l.weightParam)<0) return bad(err,w+": unknown weight parameter");
    for(const State& s:l.states){ if(!motionOk(s.motion,w+" state '"+s.name+"'")) return false; if(!s.speedParam.empty()&&findParam(s.speedParam)<0) return bad(err,w+" state '"+s.name+"': unknown speed parameter"); }
    for(const Transition& t:l.transitions){ if(t.from<-1||t.from>=(int)l.states.size()||t.to<0||t.to>=(int)l.states.size()) return bad(err,w+": transition state index out of range");
      if(!(t.duration>=0)||!std::isfinite(t.duration)) return bad(err,w+": invalid transition duration");
      if(t.conditions.empty()&&!t.hasExitTime) return bad(err,w+": transition without conditions and without exit time would fire every frame");
      for(const Condition& c:t.conditions){ int pi=findParam(c.param); if(pi<0) return bad(err,w+": condition on unknown parameter '"+c.param+"'");
        ParamType pt=params[(size_t)pi].type; bool isB=c.op==CondOp::IsTrue||c.op==CondOp::IsFalse, isT=c.op==CondOp::Trigger;
        if(isT&&pt!=ParamType::Trigger) return bad(err,w+": Trigger condition on non-trigger '"+c.param+"'"); if(isB&&pt!=ParamType::Bool&&pt!=ParamType::Trigger) return bad(err,w+": bool condition on non-bool '"+c.param+"'");
        if(!isB&&!isT&&(pt==ParamType::Bool||pt==ParamType::Trigger)) return bad(err,w+": numeric condition on bool/trigger '"+c.param+"'"); } } }
  return true; }

// ---------------------------------------------------------------------------------------------- JSON
static const char* kOps[]={"gt","lt","ge","le","eq","ne","true","false","trigger"};
static const char* kPT[]={"float","int","bool","trigger"}; static const char* kBT[]={"simple1d","freeform2d_cartesian","freeform2d_directional","direct"};
static const char* kLoop[]={"clip","loop","once","pingpong"}; static const char* kLB[]={"override","additive"};
template<class E,size_t N> static E parseEnum(const std::string& s,const char* const (&names)[N],E def){ for(size_t i=0;i<N;i++) if(s==names[i]) return (E)i; return def; }
static Json motionJ(const Motion& m){ Json j=Json::object(); if(m.isTree()) j.set("tree",m.blendTree); else j.set("clip",m.clip); return j; }
static Motion motionFrom(const Json& j){ Motion m; if(j.has("tree")) m.blendTree=j["tree"].asInt(-1); else m.clip=j["clip"].asString(); return m; }
Json AnimationController::toJson()const{
  Json j=Json::object(); j.set("format","nexus-animation-controller"); j.set("version",1); j.set("name",name); j.set("rootMotionBone",rootMotionBone);
  Json ps=Json::array(); for(const ParamDef& p:params){ Json o=Json::object(); o.set("name",p.name); o.set("type",kPT[(int)p.type]); o.set("default",p.def); ps.push(o); } j.set("parameters",ps);
  Json ts=Json::array(); for(const BlendTree& t:trees){ Json o=Json::object(); o.set("name",t.name); o.set("type",kBT[(int)t.type]); o.set("paramX",t.paramX); o.set("paramY",t.paramY); o.set("normalizeDirect",t.normalizeDirect);
    Json cs=Json::array(); for(const BlendChild& c:t.children){ Json k=Json::object(); k.set("motion",motionJ(c.motion)); k.set("threshold",c.threshold); k.set("x",c.pos.x); k.set("y",c.pos.y); k.set("timeScale",c.timeScale); k.set("directParam",c.directParam); cs.push(k); }
    o.set("children",cs); ts.push(o); } j.set("blendTrees",ts);
  Json ls=Json::array(); for(const Layer& l:layers){ Json o=Json::object(); o.set("name",l.name); o.set("weight",l.weight); o.set("weightParam",l.weightParam); o.set("blend",kLB[(int)l.blend]); o.set("defaultState",l.defaultState);
    Json m=Json::object(); Json bs=Json::array(); for(const std::string& b:l.mask.bones) bs.push(b); m.set("bones",bs); m.set("includeChildren",l.mask.includeChildren); m.set("invert",l.mask.invert); o.set("mask",m);
    Json ss=Json::array(); for(const State& s:l.states){ Json k=Json::object(); k.set("name",s.name); k.set("tag",s.tag); k.set("motion",motionJ(s.motion)); k.set("speed",s.speed); k.set("speedParam",s.speedParam); k.set("loop",kLoop[(int)s.loop]); k.set("layerWeight",s.layerWeight); ss.push(k); } o.set("states",ss);
    Json trs=Json::array(); for(const Transition& t:l.transitions){ Json k=Json::object(); k.set("from",t.from); k.set("to",t.to); k.set("hasExitTime",t.hasExitTime); k.set("exitTime",t.exitTime); k.set("duration",t.duration); k.set("offset",t.offset); k.set("canInterrupt",t.canInterrupt); k.set("toSelf",t.toSelf);
      Json cs=Json::array(); for(const Condition& c:t.conditions){ Json q=Json::object(); q.set("param",c.param); q.set("op",kOps[(int)c.op]); q.set("value",c.value); cs.push(q); } k.set("conditions",cs); trs.push(k); } o.set("transitions",trs);
    ls.push(o); } j.set("layers",ls); return j; }
bool AnimationController::fromJson(const Json& j,AnimationController& o,std::string* err){
  if(!j.isObject()||j["format"].asString()!="nexus-animation-controller") return bad(err,"not a nexus-animation-controller document");
  if(j["version"].asInt(0)<1||j["version"].asInt(0)>1) return bad(err,"unsupported controller version");
  AnimationController c; c.name=j["name"].asString(); c.rootMotionBone=j["rootMotionBone"].asString();
  for(const Json& p:j["parameters"].items()) c.params.push_back({p["name"].asString(),parseEnum(p["type"].asString(),kPT,ParamType::Float),p["default"].asFloat()});
  for(const Json& t:j["blendTrees"].items()){ BlendTree b; b.name=t["name"].asString(); b.type=parseEnum(t["type"].asString(),kBT,BlendType::Simple1D); b.paramX=t["paramX"].asString(); b.paramY=t["paramY"].asString(); b.normalizeDirect=t["normalizeDirect"].asBool(true);
    for(const Json& k:t["children"].items()){ BlendChild ch; ch.motion=motionFrom(k["motion"]); ch.threshold=k["threshold"].asFloat(); ch.pos={k["x"].asFloat(),k["y"].asFloat()}; ch.timeScale=k["timeScale"].asFloat(1.f); ch.directParam=k["directParam"].asString(); b.children.push_back(ch); } c.trees.push_back(b); }
  for(const Json& l:j["layers"].items()){ Layer L; L.name=l["name"].asString(); L.weight=l["weight"].asFloat(1.f); L.weightParam=l["weightParam"].asString(); L.blend=parseEnum(l["blend"].asString(),kLB,LayerBlend::Override); L.defaultState=l["defaultState"].asInt();
    for(const Json& b:l["mask"]["bones"].items()) L.mask.bones.push_back(b.asString()); L.mask.includeChildren=l["mask"]["includeChildren"].asBool(true); L.mask.invert=l["mask"]["invert"].asBool(false);
    for(const Json& s:l["states"].items()){ State S; S.name=s["name"].asString(); S.tag=s["tag"].asString(); S.motion=motionFrom(s["motion"]); S.speed=s["speed"].asFloat(1.f); S.speedParam=s["speedParam"].asString(); S.loop=parseEnum(s["loop"].asString(),kLoop,StateLoop::FromClip); S.layerWeight=s["layerWeight"].asFloat(1.f); L.states.push_back(S); }
    for(const Json& t:l["transitions"].items()){ Transition T; T.from=t["from"].asInt(-1); T.to=t["to"].asInt(); T.hasExitTime=t["hasExitTime"].asBool(); T.exitTime=t["exitTime"].asFloat(1.f); T.duration=t["duration"].asFloat(.2f); T.offset=t["offset"].asFloat(); T.canInterrupt=t["canInterrupt"].asBool(); T.toSelf=t["toSelf"].asBool();
      for(const Json& q:t["conditions"].items()) T.conditions.push_back({q["param"].asString(),parseEnum(q["op"].asString(),kOps,CondOp::IsTrue),q["value"].asFloat()}); L.transitions.push_back(T); }
    c.layers.push_back(L); }
  if(!c.validate(err)) return false; o=std::move(c); return true; }
bool AnimationController::save(const std::string& path,std::string* err)const{
  std::ofstream f(path,std::ios::binary|std::ios::trunc); if(!f) return bad(err,"cannot write "+path); std::string t=toJson().dump(1); f.write(t.data(),(std::streamsize)t.size()); f.flush(); return f.good()?true:bad(err,"write failed: "+path); }
bool AnimationController::load(const std::string& path,AnimationController& o,std::string* err){ std::string txt; if(!readWholeFile(path,txt,err)) return false; Json j; if(!Json::parse(txt,j,err)) return false; return fromJson(j,o,err); }

// ---------------------------------------------------------------------------------------------- presets
AnimationController makeHumanoidController(const HumanoidClipNames& n,float walkSpeed,float runSpeed){
  AnimationController c; c.name="Humanoid";
  c.addParam("Speed",ParamType::Float,0); c.addParam("Grounded",ParamType::Bool,1); c.addParam("VerticalSpeed",ParamType::Float,0);
  for(const char* t:{"Jump","Attack","Hit","Death","Reload"}) c.addParam(t,ParamType::Trigger,0);
  BlendTree loco; loco.name="Locomotion"; loco.paramX="Speed";
  loco.children.push_back({{n.idle,-1},0.f,{},1.f,""}); loco.children.push_back({{n.walk,-1},walkSpeed,{},1.f,""}); loco.children.push_back({{n.run,-1},runSpeed,{},1.f,""});
  int lt=c.addTree(loco); Layer& L=c.addLayer("Base");
  auto st=[&](const char* nm,Motion m,StateLoop lp){ State s; s.name=nm; s.motion=m; s.loop=lp; return L.addState(s); };
  int sLoco=st("Locomotion",{"",lt},StateLoop::Loop), sJump=st("Jump",{n.jump,-1},StateLoop::Once), sFall=st("Fall",{n.fall,-1},StateLoop::Loop), sAtk=st("Attack",{n.attack,-1},StateLoop::Once),
      sHit=st("Hit",{n.hit,-1},StateLoop::Once), sDeath=st("Death",{n.death,-1},StateLoop::Once), sRel=st("Reload",{n.reload,-1},StateLoop::Once);
  L.defaultState=sLoco;
  auto T=[&](int from,int to,std::vector<Condition> cs,bool exitT,float exitAt,float dur){ Transition t; t.from=from; t.to=to; t.conditions=std::move(cs); t.hasExitTime=exitT; t.exitTime=exitAt; t.duration=dur; L.transitions.push_back(t); };
  T(-1,sDeath,{{"Death",CondOp::Trigger,0}},false,1,.1f);                       // Death interrupts everything and has no way out
  for(int from:{sLoco,sJump,sFall,sAtk,sRel}){ T(from,sHit,{{"Hit",CondOp::Trigger,0}},false,1,.08f); L.transitions.back().canInterrupt=true; }   // Hit does not interrupt Death / itself
  T(sLoco,sJump,{{"Jump",CondOp::Trigger,0}},false,1,.1f);
  T(sLoco,sFall,{{"Grounded",CondOp::IsFalse,0}},false,1,.15f);
  T(sJump,sFall,{{"VerticalSpeed",CondOp::Less,0},{"Grounded",CondOp::IsFalse,0}},false,1,.15f);
  T(sJump,sLoco,{{"Grounded",CondOp::IsTrue,0}},true,.5f,.1f);
  T(sFall,sLoco,{{"Grounded",CondOp::IsTrue,0}},false,1,.1f);
  T(sLoco,sAtk,{{"Attack",CondOp::Trigger,0}},false,1,.1f); T(sAtk,sLoco,{},true,.95f,.15f);
  T(sLoco,sRel,{{"Reload",CondOp::Trigger,0}},false,1,.1f); T(sRel,sLoco,{},true,.95f,.15f);
  T(sHit,sLoco,{},true,.9f,.15f);
  return c; }
Layer& addUpperBodyLayer(AnimationController& c,const std::vector<std::string>& mask,const std::string& shoot,const std::string& reload){
  c.addParam("Shoot",ParamType::Bool,0); c.addParam("Reload",ParamType::Trigger,0);
  Layer& L=c.addLayer("UpperBody"); L.mask.bones=mask; L.mask.includeChildren=true; L.weight=1.f;
  State e; e.name="Empty"; e.motion={shoot,-1}; e.loop=StateLoop::Loop; e.layerWeight=0.f; int sE=L.addState(e);   // layerWeight 0: the layer is transparent here
  State s; s.name="Shoot"; s.motion={shoot,-1}; s.loop=StateLoop::Loop; int sS=L.addState(s);
  State r; r.name="Reload"; r.motion={reload,-1}; r.loop=StateLoop::Once; int sR=L.addState(r); L.defaultState=sE;
  auto T=[&](int f,int t,std::vector<Condition> cs,bool ex,float at,float d){ Transition x; x.from=f; x.to=t; x.conditions=std::move(cs); x.hasExitTime=ex; x.exitTime=at; x.duration=d; L.transitions.push_back(x); };
  T(sE,sS,{{"Shoot",CondOp::IsTrue,0}},false,1,.1f); T(sS,sE,{{"Shoot",CondOp::IsFalse,0}},false,1,.1f);
  T(-1,sR,{{"Reload",CondOp::Trigger,0}},false,1,.1f); T(sR,sE,{},true,.95f,.15f);
  return L; }
}
