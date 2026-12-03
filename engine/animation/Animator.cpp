#include "Animator.h"
#include <algorithm>
namespace nx::anim {
Animator::Animator(std::shared_ptr<const Skeleton> s,std::shared_ptr<const ClipLibrary> l,std::shared_ptr<const AnimationController> c):skel_(std::move(s)),lib_(std::move(l)),ctrl_(std::move(c)){ init(); }
void Animator::setController(std::shared_ptr<const AnimationController> c){ ctrl_=std::move(c); init(); }
void Animator::init(){
  bindPose_.setBind(*skel_); pose_=bindPose_; poseValid_=false; globalsDirty_=true; bound_.clear(); caches_.clear(); params_.clear(); paramIdx_.clear(); rconds_.clear(); trees_.clear(); layers_.clear(); layerParam_.clear(); speedIdx_.clear();
  direct_=false; rootDelta_={}; rootBone_=-1;
  if(ctrl_&&!ctrl_->rootMotionBone.empty()) rootBone_=skel_->find(ctrl_->rootMotionBone);
  if(rootBone_<0&&!skel_->roots().empty()) rootBone_=skel_->roots()[0];
  if(!ctrl_){ layers_.resize(1); layers_[0].out=bindPose_; layers_[0].snap=bindPose_; return; }
  const AnimationController& C=*ctrl_;
  for(size_t i=0;i<C.params.size();i++){ paramIdx_[C.params[i].name]=(int)i; float d=C.params[i].def; if(C.params[i].type==ParamType::Bool||C.params[i].type==ParamType::Trigger) d=d!=0.f?1.f:0.f; params_.push_back(d); }
  trees_.resize(C.trees.size()); for(size_t i=0;i<C.trees.size();i++){ const BlendTree& t=C.trees[i]; trees_[i].px=C.findParam(t.paramX); trees_[i].py=C.findParam(t.paramY); for(const BlendChild& ch:t.children) trees_[i].direct.push_back(C.findParam(ch.directParam)); }
  layers_.resize(C.layers.size()); rconds_.resize(C.layers.size()); layerParam_.assign(C.layers.size(),-1); speedIdx_.resize(C.layers.size());
  for(size_t li=0;li<C.layers.size();li++){ const Layer& L=C.layers[li]; LayerRT& R=layers_[li]; R.out=bindPose_; R.snap=bindPose_; layerParam_[li]=C.findParam(L.weightParam);
    for(const State& s:L.states) speedIdx_[li].push_back(C.findParam(s.speedParam));
    rconds_[li].resize(L.transitions.size()); for(size_t t=0;t<L.transitions.size();t++) for(const Condition& c:L.transitions[t].conditions) rconds_[li][t].push_back({C.findParam(c.param),c.op,c.value});
    if(L.mask.enabled()){ std::vector<std::string> missing; R.mask=BoneMask::fromBones(*skel_,L.mask.bones,L.mask.includeChildren,1.f,&missing); if(L.mask.invert) R.mask=R.mask.inverted();
      for(auto& m:missing) warnings_.push_back("layer '"+L.name+"': mask bone '"+m+"' not found in the skeleton"); }
    if(!L.states.empty()){ const State& ds=L.states[(size_t)std::max(0,std::min(L.defaultState,(int)L.states.size()-1))]; startPlay(R.cur,&ds.motion,L.defaultState,0.f,loopOf(ds.motion,ds.loop,PlayLoop::FromClip,false),1.f); } }
}
// ------------------------------------------------------------------------------------------------ parameters
int Animator::paramIndex(const std::string& n)const{ auto it=paramIdx_.find(n); return it==paramIdx_.end()?-1:it->second; }
bool Animator::setFloat(int i,float v){ if(i<0||(size_t)i>=params_.size()) return false; ParamType t=ctrl_->params[(size_t)i].type;
  if(t==ParamType::Bool||t==ParamType::Trigger) v=v!=0.f?1.f:0.f; else if(t==ParamType::Int) v=std::floor(v+.5f); params_[(size_t)i]=v; return true; }
// ------------------------------------------------------------------------------------------------ helpers
const BoundClip* Animator::boundClip(const std::string& n){
  auto it=bound_.find(n); if(it!=bound_.end()) return it->second.clip?&it->second:nullptr;
  BoundClip b; auto c=lib_?lib_->find(n):nullptr; if(c) b=bindClip(c,*skel_); else if(!warned_[n]){ warned_[n]=true; warnings_.push_back("clip '"+n+"' not found in the clip library"); }
  auto r=bound_.emplace(n,std::move(b)); return r.first->second.clip?&r.first->second:nullptr; }
const std::vector<float>& Animator::weightsFor(int tree){
  TreeRT& tr=trees_[(size_t)tree]; if(tr.stamp==frame_) return tr.w; const BlendTree& t=ctrl_->trees[(size_t)tree];
  float x=tr.px>=0?params_[(size_t)tr.px]:0.f, y=tr.py>=0?params_[(size_t)tr.py]:0.f;
  if(t.type==BlendType::Direct){ tr.dv.resize(tr.direct.size()); for(size_t i=0;i<tr.direct.size();i++) tr.dv[i]=tr.direct[i]>=0?params_[(size_t)tr.direct[i]]:0.f; }
  blendWeights(t,x,y,t.type==BlendType::Direct?&tr.dv:nullptr,tr.w); tr.stamp=frame_; return tr.w; }
float Animator::motionDuration(const Motion& m){
  if(m.isTree()){ if(m.blendTree>=(int)trees_.size()) return 1.f; const BlendTree& t=ctrl_->trees[(size_t)m.blendTree]; const std::vector<float>& w=weightsFor(m.blendTree); float d=0,ws=0;
    for(size_t i=0;i<t.children.size();i++){ if(w[i]<=1e-4f) continue; d+=w[i]*motionDuration(t.children[i].motion)/t.children[i].timeScale; ws+=w[i]; }
    return ws>0?std::max(1e-3f,d/ws):1.f; }
  const BoundClip* b=boundClip(m.clip); return b&&b->clip->duration>1e-3f?b->clip->duration:1.f; }
Animator::Loop Animator::loopOf(const Motion& m,StateLoop sl,PlayLoop pl,bool usePl)const{
  if(usePl&&pl!=PlayLoop::FromClip) return pl==PlayLoop::Once?Loop::Once:(pl==PlayLoop::Loop?Loop::Loop:Loop::PingPong);
  if(!usePl&&sl!=StateLoop::FromClip) return sl==StateLoop::Once?Loop::Once:(sl==StateLoop::Loop?Loop::Loop:Loop::PingPong);
  if(!m.isTree()&&lib_){ auto c=lib_->find(m.clip); if(c) return c->loop?Loop::Loop:Loop::Once; } return Loop::Loop; }
float Animator::phaseToUnit(float ph,Loop l)const{
  switch(l){ case Loop::Once: return std::max(0.f,std::min(1.f,ph)); case Loop::Loop: return ph-std::floor(ph);
    default: { float u=std::fmod(ph,2.f); if(u<0) u+=2.f; return u>1.f?2.f-u:u; } } }
void Animator::startPlay(Play& p,const Motion* m,int state,float phase,Loop loop,float speed){ p=Play{}; p.motion=m; p.state=state; p.phase=p.prevPhase=phase; p.loop=loop; p.speed=speed; }
float Animator::stateSpeed(size_t li,int st)const{
  if(!ctrl_||st<0||li>=ctrl_->layers.size()) return 1.f; const State& s=ctrl_->layers[li].states[(size_t)st]; float v=s.speed; int pi=speedIdx_[li][(size_t)st]; if(pi>=0) v*=params_[(size_t)pi]; return v; }
void Animator::advance(Play& p,float dt,float ss){
  p.prevPhase=p.phase; if(p.snapshot||!p.motion||dt<=0) return; float dur=motionDuration(*p.motion); float d=dt*speed_*p.speed*ss/dur; if(d==0) return; float ph=p.phase+d;
  if(p.loop==Loop::Once){ if(ph>=1.f&&d>0){ ph=1.f; p.finished=true; } else if(ph<=0.f&&d<0){ ph=0.f; p.finished=true; } else p.finished=false; }
  p.phase=ph; if(p.phase>64.f){ p.phase-=64.f; p.prevPhase-=64.f; } else if(p.phase<-64.f){ p.phase+=64.f; p.prevPhase+=64.f; } }
bool Animator::conditionsMet(const std::vector<RCond>& cs)const{
  for(const RCond& c:cs){ if(c.param<0) return false; float v=params_[(size_t)c.param]; bool ok=false;
    switch(c.op){ case CondOp::Greater: ok=v>c.v; break; case CondOp::Less: ok=v<c.v; break; case CondOp::GreaterEq: ok=v>=c.v; break; case CondOp::LessEq: ok=v<=c.v; break;
      case CondOp::Equal: ok=std::fabs(v-c.v)<1e-5f; break; case CondOp::NotEqual: ok=std::fabs(v-c.v)>=1e-5f; break; case CondOp::IsTrue: case CondOp::Trigger: ok=v!=0.f; break; case CondOp::IsFalse: ok=v==0.f; break; }
    if(!ok) return false; } return true; }
bool Animator::exitReached(const Play& p,const Transition& t)const{
  if(p.snapshot) return false;
  if(p.loop==Loop::Once) return p.phase>=t.exitTime; if(p.loop==Loop::PingPong) return phaseToUnit(p.phase,p.loop)>=t.exitTime;
  return std::floor(p.phase)>std::floor(p.prevPhase)||phaseToUnit(p.phase,p.loop)>=t.exitTime; }
int Animator::pickTransition(size_t li,const LayerRT& L,int source,int excludeTo){
  const Layer& CL=ctrl_->layers[li]; const int curState=L.cur.state;
  for(int pass=0;pass<2;pass++) for(size_t i=0;i<CL.transitions.size();i++){ const Transition& t=CL.transitions[i];
    if(pass==0?t.from!=-1:(t.from==-1||t.from!=source)) continue; if(t.to==excludeTo) continue; if(t.from==-1&&t.to==curState&&!t.toSelf&&!L.trans) continue;
    if(t.hasExitTime&&!exitReached(L.cur,t)) continue; if(!conditionsMet(rconds_[li][i])) continue; return (int)i; }
  return -1; }
void Animator::beginPlay(LayerRT& L,const Play& np,float fade,int transIdx){
  if(L.trans){ L.snap=L.out; Play s; s.snapshot=true; s.state=-1; L.cur=s; }                       // interrupted blend: freeze what is on screen as the source
  if(fade<=0||(!L.cur.motion&&!L.cur.snapshot)){ L.cur=np; L.trans=false; L.transIdx=-1; return; }
  L.nxt=np; L.trans=true; L.transIdx=transIdx; L.tTime=0; L.tDur=fade; }
void Animator::beginTransition(size_t li,LayerRT& L,int idx){
  const Layer& CL=ctrl_->layers[li]; const Transition& t=CL.transitions[(size_t)idx];
  for(const RCond& c:rconds_[li][(size_t)idx]) if(c.op==CondOp::Trigger&&c.param>=0) params_[(size_t)c.param]=0.f;
  const State& ns=CL.states[(size_t)t.to]; Play np; startPlay(np,&ns.motion,t.to,t.offset,loopOf(ns.motion,ns.loop,PlayLoop::FromClip,false),1.f);
  std::string from=L.cur.state>=0?CL.states[(size_t)L.cur.state].name:std::string(); beginPlay(L,np,t.duration,idx); stats.transitionsTaken++;
  if(onStateChange) onStateChange({(int)li,from,ns.name}); }
void Animator::updateLayerMachine(size_t li,float dt){
  LayerRT& L=layers_[li];
  if(direct_&&li==0){ advance(L.cur,dt,1.f); if(L.trans){ advance(L.nxt,dt,1.f); L.tTime+=dt; if(L.tTime>=L.tDur){ L.cur=L.nxt; L.trans=false; } } return; }
  if(!ctrl_) return; const Layer& CL=ctrl_->layers[li]; if(CL.states.empty()) return;
  advance(L.cur,dt,stateSpeed(li,L.cur.state));
  if(L.trans){ advance(L.nxt,dt,stateSpeed(li,L.nxt.state)); L.tTime+=dt; if(L.tTime>=L.tDur){ L.cur=L.nxt; L.trans=false; L.transIdx=-1; } }
  if(!L.trans||(L.transIdx>=0&&CL.transitions[(size_t)L.transIdx].canInterrupt)){
    int idx=pickTransition(li,L,L.cur.state,L.trans?L.nxt.state:-1); if(idx>=0) beginTransition(li,L,idx); } }
// ------------------------------------------------------------------------------------------------ evaluation
void Animator::evalClip(const BoundClip& bc,float prev,float ph,Loop loop,Pose* out,float weight,RootDelta& rd,float evW){
  const AnimationClip& cl=*bc.clip; const float dur=cl.duration; float u1=phaseToUnit(ph,loop), u0=phaseToUnit(prev,loop);
  if(out){ out->local=bindPose_.local; BoundClip::Cache* c=&caches_[cl.name]; sampleClip(bc,u1*dur,*out,c); stats.clipsSampled++; }
  if(rootMotion.enabled&&cl.rootMotion&&rootBone_>=0&&loop!=Loop::PingPong){
    RootDelta a=clipRootOffset(bc,rootBone_,ph,loop==Loop::Loop), b=clipRootOffset(bc,rootBone_,prev,loop==Loop::Loop); Vec3 dp=a.pos-b.pos; if(!rootMotion.xz){ dp.x=0; dp.z=0; } if(!rootMotion.y) dp.y=0; rd.pos=rd.pos+dp*weight; if(rootMotion.yaw) rd.yaw+=(a.yaw-b.yaw)*weight;
    if(out) stripRoot(bc,rootBone_,rootMotion,*out); }
  if(evW>=.5f&&!cl.events.empty()&&ph>prev){
    const bool wrapped=loop==Loop::Loop&&std::floor(ph)>std::floor(prev); const float tp=u0*dur, tc=u1*dur;
    for(const AnimEvent& e:cl.events){ bool fire=wrapped?(e.time>tp||e.time<=tc):(e.time>tp&&e.time<=tc); if(fire){ events_.push_back(e); if(onEvent) onEvent(e,cl.name); } } } }
void Animator::evalMotion(const Motion& m,float prev,float ph,Loop loop,Pose* out,float weight,RootDelta& rd,float evW){
  if(!m.isTree()){ const BoundClip* bc=boundClip(m.clip); if(!bc){ if(out) *out=bindPose_; return; } evalClip(*bc,prev,ph,loop,out,weight,rd,evW); return; }
  if(m.blendTree<0||m.blendTree>=(int)trees_.size()){ if(out) *out=bindPose_; return; }
  const BlendTree& t=ctrl_->trees[(size_t)m.blendTree]; const std::vector<float> w=weightsFor(m.blendTree); // copy: nested trees reuse their own cache slot, never this one
  size_t mark=pool_.n; float W=0; bool first=true;
  for(size_t i=0;i<t.children.size();i++){ if(w[i]<=1e-4f) continue; Pose* tmp=nullptr; if(out) tmp=first?out:&pool_.take(bindPose_.size());
    evalMotion(t.children[i].motion,prev,ph,loop,tmp,w[i]*weight,rd,evW*w[i]);
    if(out&&!first){ blendInto(*out,*tmp,w[i]/(W+w[i])); stats.poseBlends++; } W+=w[i]; first=false; }
  if(out&&first) *out=bindPose_; pool_.n=mark; }
void Animator::evalPlay(size_t li,const Play& p,Pose* out,RootDelta& rd,bool){
  if(p.snapshot){ if(out) *out=layers_[li].snap; return; } if(!p.motion){ if(out) *out=bindPose_; return; }
  evalMotion(*p.motion,p.prevPhase,p.phase,p.loop,out,1.f,rd,1.f); }
void Animator::update(float dt,bool evaluate){
  frame_++; stats.updates++; events_.clear(); if(!evaluate) stats.skippedPoseUpdates++; const float adt=paused_?0.f:std::max(0.f,dt);
  for(size_t li=0;li<layers_.size();li++) updateLayerMachine(li,adt);
  pool_.n=0; const size_t nb=bindPose_.size(); bool any=false;
  for(size_t li=0;li<layers_.size();li++){
    LayerRT& L=layers_[li]; const Layer* CL=(ctrl_&&li<ctrl_->layers.size())?&ctrl_->layers[li]:nullptr; const float f=L.trans?std::min(1.f,L.tDur>0?L.tTime/L.tDur:1.f):0.f;
    float w=1.f;
    if(li>0&&CL){ w=CL->weight; if(layerParam_[li]>=0) w*=params_[(size_t)layerParam_[li]];
      auto sw=[&](int st){ return st>=0&&st<(int)CL->states.size()?CL->states[(size_t)st].layerWeight:1.f; }; w*=L.trans?(sw(L.cur.state)*(1.f-f)+sw(L.nxt.state)*f):sw(L.cur.state); }
    L.effWeight=li==0?1.f:w; if(li>0&&w<=1e-4f){ /* transparent: skip evaluation (phases still advanced) */ RootDelta dummy; (void)dummy; continue; }
    const size_t mark=pool_.n; Pose* pc=evaluate?&pool_.take(nb):nullptr; Pose* pn=(evaluate&&L.trans)?&pool_.take(nb):nullptr; RootDelta rc,rn;
    evalPlay(li,L.cur,pc,rc,true); if(L.trans) evalPlay(li,L.nxt,pn,rn,true);
    if(li==0){ RootDelta r=rc; if(L.trans){ r.pos=rc.pos*(1.f-f)+rn.pos*f; r.yaw=rc.yaw*(1.f-f)+rn.yaw*f; } rootDelta_.pos=rootDelta_.pos+r.pos; rootDelta_.yaw+=r.yaw; }
    if(evaluate){
      if(L.trans){ blendInto(*pc,*pn,f); stats.poseBlends++; } L.out=*pc;
      const BoneMask* mk=L.mask.empty()?nullptr:&L.mask; const bool additive=CL&&li>0&&CL->blend==LayerBlend::Additive;
      if(li==0){ pose_=L.out; any=true; }
      else if(!additive){ blendInto(pose_,L.out,w,mk); }
      else { Pose& rc2=pool_.take(nb); Pose& rn2=pool_.take(nb); RootDelta dm; const Motion* mc=L.cur.motion; if(mc&&!L.cur.snapshot) evalMotion(*mc,0,0,L.cur.loop,&rc2,1.f,dm,0.f); else rc2=bindPose_;
        if(L.trans&&L.nxt.motion){ evalMotion(*L.nxt.motion,0,0,L.nxt.loop,&rn2,1.f,dm,0.f); blendInto(rc2,rn2,f); } addPose(pose_,L.out,rc2,w,mk); } }
    pool_.n=mark; }
  if(evaluate&&any){
    for(const Override& o:overrides_) if(o.bone>=0&&(size_t)o.bone<nb){ BoneXform& b=pose_.local[(size_t)o.bone]; float k=clamp01(o.w); b.t=lerp(b.t,o.x.t,k); b.s=lerp(b.s,o.x.s,k); b.r=nlerp(b.r,o.x.r,k); }
    if(postProcess) postProcess(pose_); globalsDirty_=true; poseValid_=true; } }
const std::vector<Mat4>& Animator::globals(){ if(globalsDirty_){ computeGlobals(*skel_,pose_,globals_); globalsDirty_=false; } return globals_; }
void Animator::skinMatrices(const SkinBinding& s,std::vector<Mat4>& out){ computeSkinMatrices(*skel_,globals(),out,&s.jointBone,&s.inverseBind); }
void Animator::setBoneOverride(int bone,const BoneXform& x,float w){ for(Override& o:overrides_) if(o.bone==bone){ o.x=x; o.w=w; return; } overrides_.push_back({bone,x,w}); }
// ------------------------------------------------------------------------------------------------ playback control
bool Animator::play(const std::string& clip,const PlayOptions& o){
  auto c=lib_?lib_->find(clip):nullptr; if(!c||layers_.empty()) return false; LayerRT& L=layers_[0];
  int k=directIdx_^1; if(!L.cur.snapshot&&L.cur.motion==&directMotion_[k]) k^=1; if(L.trans&&L.nxt.motion==&directMotion_[k]) k^=1; directIdx_=k;
  directMotion_[k]=Motion{clip,-1}; float dur=std::max(1e-3f,c->duration); float st=o.startTime<0?(o.speed<0?1.f:0.f):o.startTime/dur;
  Play np; startPlay(np,&directMotion_[k],-1,st,loopOf(directMotion_[k],StateLoop::FromClip,o.loop,true),o.speed);
  direct_=true;
  beginPlay(L,np,o.fade,-1); return true; }
void Animator::stopDirect(){ if(!direct_) return; direct_=false; if(!ctrl_||ctrl_->layers.empty()||ctrl_->layers[0].states.empty()){ return; }
  const Layer& CL=ctrl_->layers[0]; const State& ds=CL.states[(size_t)CL.defaultState]; Play np; startPlay(np,&ds.motion,CL.defaultState,0.f,loopOf(ds.motion,ds.loop,PlayLoop::FromClip,false),1.f); beginPlay(layers_[0],np,0.2f,-1); }
bool Animator::crossFadeToState(int layer,const std::string& state,float fade,float startPhase){
  if(!ctrl_||layer<0||layer>=(int)layers_.size()) return false; int si=ctrl_->layers[(size_t)layer].findState(state); if(si<0) return false; direct_=direct_&&layer!=0;
  const State& ns=ctrl_->layers[(size_t)layer].states[(size_t)si]; Play np; startPlay(np,&ns.motion,si,startPhase,loopOf(ns.motion,ns.loop,PlayLoop::FromClip,false),1.f);
  std::string from=layers_[(size_t)layer].cur.state>=0?ctrl_->layers[(size_t)layer].states[(size_t)layers_[(size_t)layer].cur.state].name:std::string(); beginPlay(layers_[(size_t)layer],np,fade,-1);
  if(onStateChange) onStateChange({layer,from,ns.name}); return true; }
void Animator::seekNormalized(float ph,int layer){ if(layer<0||layer>=(int)layers_.size()) return; LayerRT& L=layers_[(size_t)layer]; L.cur.phase=L.cur.prevPhase=ph; L.cur.finished=false; if(L.trans){ L.trans=false; } }
void Animator::seek(float seconds,int layer){ if(layer<0||layer>=(int)layers_.size()||!layers_[(size_t)layer].cur.motion) return; float d=motionDuration(*layers_[(size_t)layer].cur.motion); seekNormalized(seconds/d,layer); }
float Animator::normalizedTime(int layer)const{ if(layer<0||layer>=(int)layers_.size()) return 0; const LayerRT& L=layers_[(size_t)layer]; return phaseToUnit(L.cur.phase,L.cur.loop); }
float Animator::time(int layer)const{ if(layer<0||layer>=(int)layers_.size()||!layers_[(size_t)layer].cur.motion) return 0; return normalizedTime(layer)*const_cast<Animator*>(this)->motionDuration(*layers_[(size_t)layer].cur.motion); }
bool Animator::finished(int layer)const{ if(layer<0||layer>=(int)layers_.size()) return false; return layers_[(size_t)layer].cur.finished; }
// ------------------------------------------------------------------------------------------------ inspection
int Animator::currentState(int l)const{ return (l<0||l>=(int)layers_.size()||(direct_&&l==0))?-1:layers_[(size_t)l].cur.state; }
int Animator::nextState(int l)const{ return (l<0||l>=(int)layers_.size()||!layers_[(size_t)l].trans)?-1:layers_[(size_t)l].nxt.state; }
std::string Animator::currentStateName(int l)const{ int s=currentState(l); return s<0||!ctrl_?std::string():ctrl_->layers[(size_t)l].states[(size_t)s].name; }
std::string Animator::nextStateName(int l)const{ int s=nextState(l); return s<0||!ctrl_?std::string():ctrl_->layers[(size_t)l].states[(size_t)s].name; }
std::string Animator::currentClipName(int l)const{
  if(l<0||l>=(int)layers_.size()||!layers_[(size_t)l].cur.motion) return {}; const Motion* m=layers_[(size_t)l].cur.motion;
  while(m->isTree()&&ctrl_&&m->blendTree<(int)trees_.size()){ const TreeRT& tr=trees_[(size_t)m->blendTree]; const BlendTree& t=ctrl_->trees[(size_t)m->blendTree]; size_t best=0; float bw=-1; for(size_t i=0;i<tr.w.size()&&i<t.children.size();i++) if(tr.w[i]>bw){ bw=tr.w[i]; best=i; } if(t.children.empty()) return {}; m=&t.children[best].motion; }
  return m->clip; }
bool Animator::inTransition(int l)const{ return l>=0&&l<(int)layers_.size()&&layers_[(size_t)l].trans; }
float Animator::transitionProgress(int l)const{ if(!inTransition(l)) return 0; const LayerRT& L=layers_[(size_t)l]; return L.tDur>0?std::min(1.f,L.tTime/L.tDur):1.f; }
float Animator::layerWeight(int l)const{ return l>=0&&l<(int)layers_.size()?layers_[(size_t)l].effWeight:0.f; }
}
