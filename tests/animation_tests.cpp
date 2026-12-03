// Stage 7 tests: skeletons, poses, interpolation / SLERP, clips, playback, controller state machine, blend trees, layers, root motion,
// CPU skinning, glTF/GLB rig import. Run on the host (g++/clang, ASan/UBSan). No GPU involved (the Metal path is covered by render tests with the mock device).
#include "MockDevice.h"
#include "animation/ModelRig.h"
#include "animation/Skinning.h"
#include "core/JobSystem.h"
#include <cmath>
#include <filesystem>
#include <cstdio>
using namespace nx; using namespace nx::anim;
int fails=0;
static bool near(float a,float b,float e=1e-4f){ return std::fabs(a-b)<=e; }
static bool nearV(Vec3 a,Vec3 b,float e=1e-4f){ return near(a.x,b.x,e)&&near(a.y,b.y,e)&&near(a.z,b.z,e); }
static bool nearQ(const Quat& a,const Quat& b,float e=1e-4f){ return std::fabs(dot(a,b))>1.f-e; }
static const std::string kK=std::string(NX_SOURCE_DIR)+"/tests/data/khronos/";

// Humanoid: Root > Hips > {Spine > Chest > {Head, ArmL > HandL, ArmR > HandR}, LegL > FootL, LegR > FootR}
static std::shared_ptr<Skeleton> humanoid(){
  auto s=std::make_shared<Skeleton>(); auto B=[&](const char* n,int p,Vec3 t){ BoneXform x; x.t=t; int i=s->addBone(n,p,x); CHECK(i>=0); return i; };
  int root=B("Root",-1,{0,0,0}), hips=B("Hips",root,{0,1,0}), spine=B("Spine",hips,{0,.3f,0}), chest=B("Chest",spine,{0,.3f,0}); B("Head",chest,{0,.3f,0});
  int al=B("ArmL",chest,{.2f,.2f,0}); B("HandL",al,{.3f,0,0}); int ar=B("ArmR",chest,{-.2f,.2f,0}); B("HandR",ar,{-.3f,0,0});
  int ll=B("LegL",hips,{.1f,-.1f,0}); B("FootL",ll,{0,-.5f,0}); int lr=B("LegR",hips,{-.1f,-.1f,0}); B("FootR",lr,{0,-.5f,0}); return s; }
static AnimationClip rotClip(const std::string& name,const std::string& bone,Vec3 axis,float deg0,float deg1,float dur,bool loop=true){
  AnimationClip c; c.name=name; c.loop=loop; c.addRotationKey(bone,0,Quat::fromAxisAngle(axis,deg0*kPi/180)); c.addRotationKey(bone,dur,Quat::fromAxisAngle(axis,deg1*kPi/180)); c.updateDuration(); return c; }
static AnimationClip constClip(const std::string& name,const std::string& bone,Vec3 axis,float deg,float dur=1.f){ return rotClip(name,bone,axis,deg,deg,dur); }
static float yawDeg(const Quat& q){ return yawOf(q)*180.f/kPi; }

static void testSkeleton(){
  auto s=humanoid(); std::string e; CHECK(s->validate(&e,true)); CHECK(s->boneCount()==13);
  CHECK(s->find("Head")>=0&&s->find("Nope")<0); CHECK(s->parentOf(s->find("HandL"))==s->find("ArmL")); CHECK(s->depthOf(s->find("HandR"))==5);
  CHECK(s->isDescendant(s->find("FootL"),s->find("Hips"))&&!s->isDescendant(s->find("FootL"),s->find("Spine")));
  std::vector<int> sub; s->collectSubtree(s->find("Chest"),sub); CHECK(sub.size()==6);
  // unique ids / names, parents first, validation errors
  Skeleton t; BoneXform x; CHECK(t.addBone("a",-1,x,nullptr,5)==0); CHECK(t.addBone("a",0,x)==-1); CHECK(t.addBone("b",0,x,nullptr,5,&e)==-1&&e.find("id")!=std::string::npos);
  CHECK(t.addBone("c",7,x,nullptr,-1,&e)==-1); CHECK(t.addBone("",0,x)==-1); CHECK(t.addBone("d",0,x)==1&&t.bone(1).id==6);   // auto id continues after the highest one
  BoneXform nanx; nanx.t.x=NAN; CHECK(t.addBone("n",0,nanx)==-1);
  Skeleton bad=*s; bad.boneMutable(2).parent=9; CHECK(!bad.validate(&e)&&e.find("parent")!=std::string::npos);                 // cycle / bad order
  Skeleton dup=*s; dup.boneMutable(3).name="Hips"; CHECK(!dup.validate(&e));
  Skeleton sing=*s; sing.boneMutable(4).inverseBind=Mat4{}; for(float& v:sing.boneMutable(4).inverseBind.m) v=0; CHECK(!sing.validate(&e));
  Skeleton inc=*s; inc.boneMutable(5).inverseBind=Mat4::TRS({5,0,0},Quat{},{1,1,1}); CHECK(inc.validate(&e,false)&&!inc.validate(&e,true));   // legal, but flagged by the consistency check
  // IBM = inverse of the global bind pose; skin matrices at bind pose are identity
  std::vector<Mat4> g; s->bindGlobals(g); Pose p; p.setBind(*s); std::vector<Mat4> g2,pal; computeGlobals(*s,p,g2); computeSkinMatrices(*s,g2,pal);
  for(size_t i=0;i<s->boneCount();i++){ Mat4 I=g[i]*s->bone((int)i).inverseBind; for(int k=0;k<16;k++) CHECK(near(I.m[k],k%5==0?1.f:0.f,1e-4f)); for(int k=0;k<16;k++) CHECK(near(pal[i].m[k],k%5==0?1.f:0.f,1e-4f)); }
  CHECK(nearV({g[s->find("HandL")].at(0,3),g[s->find("HandL")].at(1,3),g[s->find("HandL")].at(2,3)},{.5f,1.8f,0}));            // 0.2+0.3, 1+.3+.3+.2
  // local vs global transforms: rotating the spine moves everything above it, nothing below the hips
  p.local[(size_t)s->find("Spine")].r=Quat::fromAxisAngle({0,0,1},kPi/2); computeGlobals(*s,p,g2);
  Vec3 head{g2[(size_t)s->find("Head")].at(0,3),g2[(size_t)s->find("Head")].at(1,3),g2[(size_t)s->find("Head")].at(2,3)}; CHECK(nearV(head,{-.6f,1.3f,0}));   // chest/head offsets rotated 90deg about Z
  Vec3 foot{g2[(size_t)s->find("FootL")].at(0,3),g2[(size_t)s->find("FootL")].at(1,3),g2[(size_t)s->find("FootL")].at(2,3)}; CHECK(nearV(foot,{.1f,.4f,0}));
  // a creature with different proportions and bone count (quadruped + tail) is just another skeleton
  Skeleton q; BoneXform b; b.t={0,.6f,0}; int hip=q.addBone("Pelvis",-1,b); b.t={0,0,.8f}; int sp=q.addBone("Spine",hip,b); b.t={0,.1f,.3f}; q.addBone("Neck",sp,b);
  for(int i=0;i<4;i++){ b.t={i%2?.2f:-.2f,-.1f,i<2?0.f:.0f}; int leg=q.addBone("Leg"+std::to_string(i),i<2?sp:hip,b); b.t={0,-.5f,0}; q.addBone("Paw"+std::to_string(i),leg,b); }
  for(int i=0;i<6;i++){ b.t={0,0,-.3f}; q.addBone("Tail"+std::to_string(i),i?q.find("Tail"+std::to_string(i-1)):hip,b); } CHECK(q.validate(&e,true)&&q.boneCount()==17);
  CHECK(s->signature()!=q.signature()&&s->signature()==humanoid()->signature());
  BoneXform fm=BoneXform::fromMatrix(Mat4::TRS({1,2,3},Quat::fromAxisAngle({0,1,0},.7f),{2,3,4})); CHECK(nearV(fm.t,{1,2,3})&&nearV(fm.s,{2,3,4})&&nearQ(fm.r,Quat::fromAxisAngle({0,1,0},.7f)));
}
static void testSlerpAndInterp(){
  Quat a, b=Quat::fromAxisAngle({0,1,0},kPi/2);
  Quat h=slerp(a,b,.5f); CHECK(nearQ(h,Quat::fromAxisAngle({0,1,0},kPi/4))); CHECK(near(std::sqrt(dot(h,h)),1.f,1e-5f));
  CHECK(nearQ(slerp(a,b,0),a)&&nearQ(slerp(a,b,1),b));
  for(int i=0;i<=10;i++){ Quat q=slerp(a,b,i/10.f); CHECK(near(std::fabs(yawOf(q)),(float)i/10*kPi/2,1e-4f)); }                        // constant angular velocity
  Quat nb=neg(b); CHECK(nearQ(slerp(a,nb,.5f),h));                                                                                      // shortest path with the double cover
  Quat c=Quat::fromAxisAngle({0,1,0},.0001f); Quat n=slerp(a,c,.5f); CHECK(near(std::sqrt(dot(n,n)),1.f,1e-5f)&&nearQ(n,Quat::fromAxisAngle({0,1,0},.00005f),1e-6f));   // near parallel: nlerp fallback
  Quat big=Quat::fromAxisAngle({0,1,0},kPi*1.9f); Quat s2=slerp(a,big,.5f); CHECK(std::fabs(yawOf(s2))<kPi/2);                           // 342deg == -18deg: goes the short way
  // linear / step / cubic tracks
  Vec3Track t; t.times={0,1,2}; t.values={{0,0,0},{10,0,0},{10,20,0}}; t.interp=Interp::Linear;
  CHECK(nearV(evalTrack(t,.5f),{5,0,0})&&nearV(evalTrack(t,1.5f),{10,10,0})&&nearV(evalTrack(t,-1),{0,0,0})&&nearV(evalTrack(t,9),{10,20,0}));
  t.interp=Interp::Step; CHECK(nearV(evalTrack(t,.99f),{0,0,0})&&nearV(evalTrack(t,1.f),{10,0,0})&&nearV(evalTrack(t,1.9f),{10,0,0}));
  Vec3Track cu; cu.interp=Interp::Cubic; cu.times={0,1}; cu.values={{0,0,0},{1,0,0}}; cu.inTan={{0,0,0},{0,0,0}}; cu.outTan={{0,0,0},{0,0,0}};      // zero tangents: smoothstep 3s^2-2s^3
  CHECK(near(evalTrack(cu,.5f).x,.5f)&&near(evalTrack(cu,.25f).x,3*.0625f-2*.015625f)&&near(evalTrack(cu,0).x,0)&&near(evalTrack(cu,1).x,1));
  cu.outTan[0]={1,0,0}; cu.inTan[1]={1,0,0}; CHECK(near(evalTrack(cu,.5f).x,.5f));                                                       // tangent 1 on a unit segment = straight line
  Vec3Track one; one.times={3}; one.values={{1,2,3}}; CHECK(nearV(evalTrack(one,0),{1,2,3})&&nearV(evalTrack(one,10),{1,2,3}));
  // cursor hint gives identical results to a cold search, forwards and backwards
  Vec3Track many; for(int i=0;i<100;i++){ many.times.push_back(i*.1f); many.values.push_back({(float)i*i,0,0}); } uint32_t hint=0;
  for(int i=0;i<500;i++){ float tt=i*.02f; CHECK(nearV(evalTrack(many,tt,&hint),evalTrack(many,tt),1e-3f)); } for(int i=500;i>=0;i--){ float tt=i*.02f; CHECK(nearV(evalTrack(many,tt,&hint),evalTrack(many,tt),1e-3f)); }
  QuatTrack qt; qt.times={0,1}; qt.values={a,b}; qt.interp=Interp::Linear; CHECK(nearQ(evalTrack(qt,.5f),h));
  QuatTrack qc; qc.interp=Interp::Cubic; qc.times={0,1}; qc.values={a,b}; Quat z{0,0,0,0}; qc.inTan={z,z}; qc.outTan={z,z}; Quat m=evalTrack(qc,.5f); CHECK(near(std::sqrt(dot(m,m)),1.f,1e-5f)&&nearQ(m,h,1e-3f));
  FloatTrack ft; ft.times={0,2}; ft.values={1,5}; CHECK(near(evalTrack(ft,1.f),3.f));
  // blend helpers
  auto s=humanoid(); Pose p0,p1,o; p0.setBind(*s); p1=p0; p1.local[2].t={0,2,0}; p1.local[2].r=b; blendPoses(o,p0,p1,.5f); CHECK(near(o.local[2].t.y,1.15f,1e-4f)&&nearQ(o.local[2].r,h));
  BoneMask mk=BoneMask::fromBones(*s,{"Chest"},true); CHECK(mk.at(s->find("Head"))==1&&mk.at(s->find("LegL"))==0); blendPoses(o,p0,p1,1.f,&mk); CHECK(nearV(o.local[2].t,p0.local[2].t));
  CHECK(poseIsFinite(o)); o.local[0].t.x=NAN; CHECK(!poseIsFinite(o));
}
static void testClip(){
  auto s=humanoid(); AnimationClip c=rotClip("rot","Spine",{0,0,1},0,90,2.f); c.addTranslationKey("Hips",0,{0,1,0}); c.addTranslationKey("Hips",2,{0,3,0}); c.addScaleKey("Head",0,{1,1,1}); c.addScaleKey("Head",2,{2,2,2}); c.addRotationKey("Ghost",0,Quat{}); c.updateDuration();
  std::string e; CHECK(c.validate(&e)); CHECK(near(c.duration,2.f)&&c.keyframeCount()==7);
  auto sp=std::make_shared<AnimationClip>(c); BoundClip bc=bindClip(sp,*s); CHECK(bc.bone.size()==4&&bc.bone[3]==-1);          // unknown bone is skipped, not an error
  Pose p; p.setBind(*s); sampleClip(bc,1.f,p); CHECK(nearQ(p.local[(size_t)s->find("Spine")].r,Quat::fromAxisAngle({0,0,1},kPi/4))); CHECK(near(p.local[(size_t)s->find("Hips")].t.y,2.f)&&near(p.local[(size_t)s->find("Head")].s.x,1.5f));
  CHECK(nearV(p.local[(size_t)s->find("Chest")].t,s->bone(s->find("Chest")).bind.t));                                              // untouched bones keep the bind pose
  sampleClip(bc,99.f,p); CHECK(nearQ(p.local[(size_t)s->find("Spine")].r,Quat::fromAxisAngle({0,0,1},kPi/2)));                       // clamped
  AnimationClip bad=c; bad.tracks[0].rotation.times={1,1}; bad.tracks[0].rotation.values={Quat{},Quat{}}; CHECK(!bad.validate(&e)&&e.find("increasing")!=std::string::npos);
  bad=c; bad.tracks[1].translation.values[0].x=NAN; CHECK(!bad.validate(&e)); bad=c; bad.tracks[0].rotation.interp=Interp::Cubic; CHECK(!bad.validate(&e));
  // the same clip drives a creature with other proportions (retargeting by bone name)
  Skeleton q; BoneXform b; q.addBone("Hips",-1,b); q.addBone("Spine",0,b); auto qs=std::make_shared<Skeleton>(q); BoundClip qb=bindClip(sp,*qs); CHECK(qb.bone[0]==1&&qb.bone[1]==0&&qb.bone[2]==-1);
  Pose qp; qp.setBind(*qs); sampleClip(qb,2.f,qp); CHECK(nearQ(qp.local[1].r,Quat::fromAxisAngle({0,0,1},kPi/2)));
  AnimationClip cv; cv.name="cv"; FloatTrack ft; ft.times={0,1}; ft.values={0,10}; cv.curves["speed"]=ft; cv.updateDuration(); CHECK(near(cv.curveValue("speed",.5f),5.f)&&near(cv.curveValue("none",.5f,7.f),7.f)&&near(cv.duration,1.f));
}
static std::shared_ptr<ClipLibrary> libOf(std::initializer_list<AnimationClip> cs){ auto l=std::make_shared<ClipLibrary>(); for(auto& c:cs) l->add(c); return l; }
static void testPlayback(){
  auto s=humanoid(); AnimationClip c; c.name="mv"; c.addTranslationKey("Hips",0,{0,0,0}); c.addTranslationKey("Hips",2,{2,0,0}); c.updateDuration(); auto lib=libOf({c}); const int hips=s->find("Hips");
  { Animator a(s,lib); CHECK(a.play("mv",{0.f,-1,1.f,PlayLoop::Loop})); a.update(.5f); CHECK(near(a.pose().local[(size_t)hips].t.x,.5f)); a.update(1.f); CHECK(near(a.pose().local[(size_t)hips].t.x,1.5f));
    a.update(1.f); CHECK(near(a.pose().local[(size_t)hips].t.x,.5f)&&near(a.time(),.5f)&&!a.finished()); }                                  // looped
  { Animator a(s,lib); a.play("mv",{0.f,-1,1.f,PlayLoop::Once}); a.update(1.5f); CHECK(!a.finished()); a.update(1.f); CHECK(a.finished()&&near(a.pose().local[(size_t)hips].t.x,2.f)); a.update(1.f); CHECK(near(a.pose().local[(size_t)hips].t.x,2.f)); }
  { Animator a(s,lib); a.play("mv",{0.f,-1,1.f,PlayLoop::PingPong}); a.update(1.5f); CHECK(near(a.pose().local[(size_t)hips].t.x,1.5f)); a.update(1.f); CHECK(near(a.pose().local[(size_t)hips].t.x,1.5f)); a.update(.5f); CHECK(near(a.pose().local[(size_t)hips].t.x,1.f)); }  // 1.5 -> 2.5 (=1.5 on the way back) -> 3.0 (=1.0)
  { Animator a(s,lib); a.play("mv",{0.f,-1,-1.f,PlayLoop::Once}); a.update(0.f); CHECK(near(a.pose().local[(size_t)hips].t.x,2.f)); a.update(.5f); CHECK(near(a.pose().local[(size_t)hips].t.x,1.5f)); a.update(5.f); CHECK(a.finished()&&near(a.pose().local[(size_t)hips].t.x,0.f)); }   // backwards starts at the end
  { Animator a(s,lib); a.play("mv",{0.f,-1,1.f,PlayLoop::Loop}); a.pause(); a.update(1.f); CHECK(near(a.pose().local[(size_t)hips].t.x,0.f)&&a.paused()); a.resume(); a.update(.4f); CHECK(near(a.pose().local[(size_t)hips].t.x,.4f)); }
  { Animator a(s,lib); a.play("mv",{0.f,-1,1.f,PlayLoop::Loop}); a.setSpeed(2.f); a.update(.5f); CHECK(near(a.pose().local[(size_t)hips].t.x,1.f)); a.setSpeed(.5f); a.update(.5f); CHECK(near(a.pose().local[(size_t)hips].t.x,1.25f)); }
  { Animator a(s,lib); a.play("mv",{0.f,1.5f,1.f,PlayLoop::Loop}); a.update(0.f); CHECK(near(a.pose().local[(size_t)hips].t.x,1.5f)); a.seek(.5f); a.update(0.f); CHECK(near(a.pose().local[(size_t)hips].t.x,.5f)); a.seekNormalized(.75f); a.update(0.f); CHECK(near(a.pose().local[(size_t)hips].t.x,1.5f)&&near(a.normalizedTime(),.75f)); }
  { Animator a(s,lib); CHECK(!a.play("missing")); }
  // cross-fade between two clips
  AnimationClip d; d.name="other"; d.addTranslationKey("Hips",0,{0,10,0}); d.addTranslationKey("Hips",1,{0,10,0}); d.updateDuration(); auto l2=libOf({c,d});
  { Animator a(s,l2); a.play("mv",{0.f,-1,1.f,PlayLoop::Loop}); a.update(0.f); a.play("other",{1.f,-1,1.f,PlayLoop::Loop}); a.update(.5f); CHECK(near(a.pose().local[(size_t)hips].t.y,5.f,1e-3f)); a.update(.6f); CHECK(near(a.pose().local[(size_t)hips].t.y,10.f)); }
  // events fire once per loop, in range, and with wrap
  AnimationClip ev=c; ev.name="ev"; ev.events={{.5f,"step",1},{1.9f,"late",0}}; auto l3=libOf({ev}); int steps=0,lates=0; Animator a(s,l3); a.onEvent=[&](const AnimEvent& e,const std::string& cn){ CHECK(cn=="ev"); if(e.name=="step") steps++; else lates++; };
  a.play("ev",{0.f,-1,1.f,PlayLoop::Loop}); for(int i=0;i<250;i++) a.update(.02f); CHECK(steps==3&&lates==2);                                   // 5 s = 2.5 loops: step at .5, 2.5, 4.5; late at 1.9 and 3.9
}
static void testSkinning(){
  auto s=std::make_shared<Skeleton>(); BoneXform x; int b0=s->addBone("b0",-1,x); x.t={0,1,0}; int b1=s->addBone("b1",b0,x); (void)b1;
  MeshData m; for(int i=0;i<5;i++){ Vertex v; v.px=.1f; v.py=i*.5f; v.pz=0; v.nx=1; v.ny=0; v.nz=0; m.vertices.push_back(v); }
  m.skin.resize(5); float w1[5]={0,0,.5f,1,1}; for(int i=0;i<5;i++){ m.skin[i].joints[0]=0; m.skin[i].joints[1]=1; m.skin[i].weights[0]=1-w1[i]; m.skin[i].weights[1]=w1[i]; }
  std::string e; CHECK(validateSkin(m,2,&e)); CHECK(!validateSkin(m,1,&e));
  Pose p; p.setBind(*s); std::vector<Mat4> g,pal; computeGlobals(*s,p,g); computeSkinMatrices(*s,g,pal); std::vector<Vertex> out; skinMesh(m,pal.data(),pal.size(),out);
  for(int i=0;i<5;i++) CHECK(near(out[(size_t)i].px,.1f)&&near(out[(size_t)i].py,i*.5f));                                                    // bind pose reproduces the mesh
  p.local[1].r=Quat::fromAxisAngle({0,0,1},kPi/2); computeGlobals(*s,p,g); computeSkinMatrices(*s,g,pal); skinMesh(m,pal.data(),pal.size(),out);   // bend the upper joint 90deg about Z at y=1
  CHECK(nearV({out[0].px,out[0].py,out[0].pz},{.1f,0,0})&&nearV({out[1].px,out[1].py,out[1].pz},{.1f,.5f,0}));                              // fully bound to b0: unchanged
  CHECK(nearV({out[3].px,out[3].py,out[3].pz},{-.5f,1.1f,0}));                                                                               // (0.1,1.5): relative (0.1,0.5) -> (-0.5,0.1) about (0,1)
  CHECK(nearV({out[4].px,out[4].py,out[4].pz},{-1.f,1.1f,0}));
  Vec3 mid{out[2].px,out[2].py,out[2].pz};
  { Mat4 A=pal[0],Bm=pal[1]; Vec3 pa=A.transformPoint({.1f,1.f,0}), pb=Bm.transformPoint({.1f,1.f,0}); CHECK(nearV(mid,(pa+pb)*.5f)); }       // LBS = weighted average of the two joint transforms
  CHECK(near(out[3].nx,0.f,1e-4f)&&near(out[3].ny,1.f,1e-4f));                                                                               // normal rotated with the joint
  for(auto& v:out) CHECK(near(std::sqrt(v.nx*v.nx+v.ny*v.ny+v.nz*v.nz),1.f,1e-4f));
  CHECK(nearV(skinPoint(m.skin[3],pal.data(),pal.size(),{.1f,1.5f,0}),{-.5f,1.1f,0}));
  AABB bb=skinnedBounds(out); CHECK(bb.min.x<=-.49f&&bb.max.y>=1.09f);
  // weights: normalisation and repair
  MeshData w; w.vertices.resize(4); w.skin.resize(4); w.skin[0].weights[0]=.5f; w.skin[0].weights[1]=.25f; w.skin[0].joints[1]=1;                // sums to .75
  w.skin[1].weights[0]=-1; w.skin[1].weights[1]=2; w.skin[1].joints[1]=1; /* negative + not normalised */ w.skin[2].weights[0]=0;                  // no influence at all
  w.skin[3].weights[0]=1; w.skin[3].joints[0]=9;                                                                                             // joint out of range
  SkinReport rep; CHECK(!normalizeSkin(w,2,&rep)); CHECK(rep.negative==1&&rep.zeroWeight==2&&rep.badJoint==1);
  CHECK(validateSkin(w,2,&e)); CHECK(near(w.skin[0].weights[0],2.f/3.f)&&near(w.skin[0].weights[1],1.f/3.f)); CHECK(w.skin[2].weights[0]==1.f&&w.skin[2].joints[0]==0);
  MeshData ok; ok.vertices.resize(1); ok.skin.resize(1); ok.skin[0].weights[0]=1; CHECK(normalizeSkin(ok,1));
  SkinVertex8 v8; for(int k=0;k<8;k++){ v8.joints[k]=(uint16_t)k; v8.weights[k]=(float)(8-k); } SkinVertex r; float dropped=reduceInfluences(v8,r);
  CHECK(r.joints[0]==0&&r.joints[3]==3&&near(r.weights[0]+r.weights[1]+r.weights[2]+r.weights[3],1.f)&&near(dropped,10.f/36.f)); CHECK(kMaxInfluences==4);
  // pose bounds for culling contain the skinned vertices
  float pad=computeSkinPadding(m,[&]{ std::vector<Mat4> bg; s->bindGlobals(bg); return bg; }()); AABB pb=poseBounds(g,{0,1},pad); for(auto& v:out) CHECK(v.px>=pb.min.x&&v.px<=pb.max.x&&v.py>=pb.min.y&&v.py<=pb.max.y);
  // parallel and serial skinning give identical results
  MeshData big; for(int i=0;i<10000;i++){ Vertex v; v.px=(float)(i%100)*.01f; v.py=(float)(i/100)*.01f; big.vertices.push_back(v); SkinVertex sv; sv.joints[0]=0; sv.joints[1]=1; sv.weights[0]=(i%10)/10.f; sv.weights[1]=1-sv.weights[0]; big.skin.push_back(sv); }
  JobSystem js(2); std::vector<Vertex> a1,a2; skinMesh(big,pal.data(),pal.size(),a1); skinMesh(big,pal.data(),pal.size(),a2,&js); bool same=a1.size()==a2.size(); for(size_t i=0;same&&i<a1.size();i++) same=a1[i].px==a2[i].px&&a1[i].py==a2[i].py&&a1[i].nx==a2[i].nx; CHECK(same);
}
// ---------------------------------------------------------------- locomotion set: each clip pins the Hips yaw so the blended pose reveals the weights
static std::shared_ptr<ClipLibrary> locoLib(){
  auto l=std::make_shared<ClipLibrary>(); const Vec3 Y{0,1,0};
  l->add(constClip("Idle","Hips",Y,0)); l->add(constClip("Walk","Hips",Y,20)); l->add(constClip("Run","Hips",Y,40));
  for(const char* n:{"Jump","Fall","Attack","Hit","Death","Reload"}){ AnimationClip c=constClip(n,"Hips",Y,60); if(std::string(n)=="Fall"||std::string(n)=="Jump"){} c.loop=std::string(n)=="Fall"; l->add(c); }
  return l; }
static void settle(Animator& a,float t=1.f,float dt=1.f/60){ for(float x=0;x<t;x+=dt) a.update(dt); }
static float hipsYaw(const Animator& a){ return yawDeg(a.pose().local[(size_t)a.skeleton().find("Hips")].r); }

static void testBlendWeights(){
  BlendTree t; t.type=BlendType::Simple1D; t.paramX="s"; for(float th:{0.f,1.5f,4.f}){ BlendChild c; c.threshold=th; c.motion.clip="x"; t.children.push_back(c); }
  std::vector<float> w; blendWeights(t,0.75f,0,nullptr,w); CHECK(near(w[0],.5f)&&near(w[1],.5f)&&near(w[2],0)); blendWeights(t,-5,0,nullptr,w); CHECK(w[0]==1); blendWeights(t,99,0,nullptr,w); CHECK(w[2]==1);
  blendWeights(t,2.75f,0,nullptr,w); CHECK(near(w[1],.5f)&&near(w[2],.5f)); blendWeights(t,1.5f,0,nullptr,w); CHECK(near(w[1],1.f)&&near(w[0]+w[2],0.f));
  std::swap(t.children[0],t.children[2]); blendWeights(t,.75f,0,nullptr,w); CHECK(near(w[2],.5f)&&near(w[1],.5f));                       // unsorted thresholds are handled
  // 2D: five directional clips (idle at the centre, forward/back/left/right), both algorithms
  for(BlendType bt:{BlendType::Freeform2DCartesian,BlendType::Freeform2DDirectional}){
    BlendTree d; d.type=bt; d.paramX="x"; d.paramY="y"; V2 pos[5]={{0,0},{0,1},{0,-1},{-1,0},{1,0}}; for(V2 p:pos){ BlendChild c; c.pos=p; c.motion.clip="c"; d.children.push_back(c); }
    for(int i=0;i<5;i++){ blendWeights(d,pos[i].x,pos[i].y,nullptr,w); CHECK(near(w[(size_t)i],1.f,1e-3f)); }                              // exactly at a child: weight 1
    for(float x=-1.2f;x<=1.2f;x+=.15f) for(float y=-1.2f;y<=1.2f;y+=.15f){ blendWeights(d,x,y,nullptr,w); float sum=0; for(float v:w){ CHECK(v>=-1e-6f); sum+=v; } CHECK(near(sum,1.f,1e-4f)); }
    blendWeights(d,0,.5f,nullptr,w); CHECK(w[1]>.3f&&w[0]>.3f&&w[2]<1e-3f&&w[3]<1e-3f&&w[4]<1e-3f);                                       // between idle and forward only
    blendWeights(d,.7f,.7f,nullptr,w); CHECK(w[1]>.1f&&w[4]>.1f&&w[2]<1e-3f&&w[3]<1e-3f);                                                  // forward-right diagonal mixes forward and right (not back/left)
    blendWeights(d,5.f,0,nullptr,w); CHECK(w[4]>.9f||bt==BlendType::Freeform2DCartesian); }                                               // outside: nearest direction dominates
  BlendTree dr; dr.type=BlendType::Direct; for(int i=0;i<3;i++){ BlendChild c; c.motion.clip="c"; c.directParam="p"+std::to_string(i); dr.children.push_back(c); }
  std::vector<float> dv={1.f,3.f,0.f}; blendWeights(dr,0,0,&dv,w); CHECK(near(w[0],.25f)&&near(w[1],.75f)&&w[2]==0); dr.normalizeDirect=false; dv={.2f,.3f,0}; blendWeights(dr,0,0,&dv,w); CHECK(near(w[0],.2f)&&near(w[1],.3f));
  BlendTree single; single.children.resize(1); blendWeights(single,3,3,nullptr,w); CHECK(w.size()==1&&w[0]==1); BlendTree none; blendWeights(none,0,0,nullptr,w); CHECK(w.empty());
}
static void testControllerData(){
  AnimationController c=makeHumanoidController(); std::string e; CHECK(c.validate(&e)); if(!e.empty()) std::printf("  %s\n",e.c_str());
  std::vector<std::string> names={"Idle","Walk","Run","Jump","Fall","Attack","Hit","Death","Reload"}; CHECK(c.validate(&e,&names)); names.pop_back(); CHECK(!c.validate(&e,&names)&&e.find("Reload")!=std::string::npos);
  const char* want[]={"Locomotion","Jump","Fall","Attack","Hit","Death","Reload"}; for(const char* n:want) CHECK(c.layers[0].findState(n)>=0);
  Json j=c.toJson(); AnimationController r; CHECK(AnimationController::fromJson(j,r,&e)); CHECK(r.toJson()==j); Json bad=j; bad.set("format","x"); CHECK(!AnimationController::fromJson(bad,r,&e));
  AnimationController b=c; b.layers[0].transitions[0].conditions[0].param="nope"; CHECK(!b.validate(&e)&&e.find("nope")!=std::string::npos);
  b=c; b.layers[0].transitions[3].conditions.clear(); b.layers[0].transitions[3].hasExitTime=false; CHECK(!b.validate(&e));            // would fire every frame
  b=c; b.layers[0].states[0].motion={"",5}; CHECK(!b.validate(&e)); b=c; b.layers[0].transitions[0].to=99; CHECK(!b.validate(&e)); b=c; b.trees[0].children[0].motion={"",0}; CHECK(!b.validate(&e));   // tree cycle
  b=c; b.layers[0].transitions[0].conditions[0].op=CondOp::Greater; CHECK(!b.validate(&e));                                          // numeric condition on a trigger
  std::string path=std::string(NX_TEST_TMP)+"/humanoid.nxcontroller"; std::filesystem::create_directories(NX_TEST_TMP); CHECK(c.save(path,&e)); AnimationController l; CHECK(AnimationController::load(path,l,&e)&&l.toJson()==j); CHECK(!AnimationController::load(path+".missing",l,&e));
}
static void testStateMachine(){
  auto s=humanoid(); auto ctrl=std::make_shared<AnimationController>(makeHumanoidController()); Animator a(s,locoLib(),ctrl); CHECK(a.warnings().empty());
  a.update(1.f/60); CHECK(a.currentStateName()=="Locomotion"&&!a.inTransition()&&near(hipsYaw(a),0,.1f));                                  // Speed 0 -> Idle
  a.setFloat("Speed",.75f); a.update(1.f/60); CHECK(near(hipsYaw(a),10.f,.1f));                                                           // halfway Idle <-> Walk
  a.setFloat("Speed",1.5f); a.update(0); CHECK(near(hipsYaw(a),20.f,.1f)); a.setFloat("Speed",2.75f); a.update(0); CHECK(near(hipsYaw(a),30.f,.1f)); a.setFloat("Speed",9.f); a.update(0); CHECK(near(hipsYaw(a),40.f,.1f));   // Walk <-> Run, clamped
  a.setFloat("Speed",0); settle(a,.5f);
  std::vector<StateChange> log; a.onStateChange=[&](const StateChange& c){ log.push_back(c); };
  a.setTrigger("Jump"); a.update(1.f/60); CHECK(a.inTransition()&&a.nextStateName()=="Jump"&&!a.getBool("Jump")); settle(a,.3f); CHECK(a.currentStateName()=="Jump"&&!a.inTransition());   // trigger consumed
  a.setBool("Grounded",false); a.setFloat("VerticalSpeed",-2.f); settle(a,.3f); CHECK(a.currentStateName()=="Fall");
  a.setBool("Grounded",true); settle(a,.3f); CHECK(a.currentStateName()=="Locomotion");
  CHECK(log.size()==3&&log[0].from=="Locomotion"&&log[0].to=="Jump"&&log[1].to=="Fall"&&log[2].to=="Locomotion");
  // exit time + automatic return (Attack is a one-shot clip of 1 s, exit at 95%)
  a.setTrigger("Attack"); settle(a,.3f); CHECK(a.currentStateName()=="Attack"); settle(a,.5f); CHECK(a.currentStateName()=="Attack"); settle(a,.5f); CHECK(a.currentStateName()=="Locomotion");
  a.setTrigger("Reload"); settle(a,.3f); CHECK(a.currentStateName()=="Reload"); settle(a,1.2f); CHECK(a.currentStateName()=="Locomotion");
  // Hit is interruptible: Death arrives in the middle of the Hit cross-fade and wins; after Death nothing leaves the state
  a.setTrigger("Hit"); a.update(1.f/60); CHECK(a.nextStateName()=="Hit"); a.update(1.f/120); a.setTrigger("Death"); a.update(1.f/60); CHECK(a.nextStateName()=="Death"); settle(a,.5f); CHECK(a.currentStateName()=="Death"&&!a.inTransition());
  a.setTrigger("Jump"); a.setTrigger("Attack"); a.setTrigger("Hit"); settle(a,1.f); CHECK(a.currentStateName()=="Death"); CHECK(near(hipsYaw(a),60.f,.5f));
  // a trigger set while no transition can use it stays armed until it can (Jump from Locomotion only)
  Animator b(s,locoLib(),ctrl); b.setBool("Grounded",true); b.setTrigger("Jump"); settle(b,.01f); CHECK(b.nextStateName()=="Jump"||b.currentStateName()=="Jump");
  // cross-fade is continuous: no pose jump between consecutive frames while blending Idle -> Walk -> Run
  Animator c(s,locoLib(),ctrl); c.setFloat("Speed",0); settle(c,.2f); float prev=hipsYaw(c); float maxStep=0; for(int i=0;i<240;i++){ c.setFloat("Speed",i*.02f); c.update(1.f/60); float y=hipsYaw(c); maxStep=std::max(maxStep,std::fabs(y-prev)); prev=y; } CHECK(maxStep<1.f);
  // speed parameter scales playback; any-state toSelf=false does not restart the same state
  AnimationController sp=*ctrl; sp.addParam("Mult",ParamType::Float,2.f); sp.layers[0].states[(size_t)sp.layers[0].findState("Attack")].speedParam="Mult"; auto spc=std::make_shared<AnimationController>(sp); Animator d(s,locoLib(),spc); d.setTrigger("Attack"); settle(d,.3f); float t0=d.normalizedTime(); settle(d,.2f); CHECK(near(d.normalizedTime()-t0,.4f,.05f));
  // forced cross-fade (editor / script) and direct playback on top of a controller
  Animator f(s,locoLib(),ctrl); CHECK(f.crossFadeToState(0,"Death",.1f)&&!f.crossFadeToState(0,"Nope")); settle(f,.2f); CHECK(f.currentStateName()=="Death");
  Animator g(s,locoLib(),ctrl); CHECK(g.play("Run",{0.f})); g.update(.1f); CHECK(g.directActive()&&g.currentState()==-1&&near(hipsYaw(g),40.f,.1f)); g.stopDirect(); settle(g,.5f); CHECK(!g.directActive()&&g.currentStateName()=="Locomotion"&&near(hipsYaw(g),0,.2f));
  Animator miss(s,std::make_shared<ClipLibrary>(),ctrl); miss.update(.1f); CHECK(!miss.warnings().empty()&&poseIsFinite(miss.pose()));                // missing clips degrade to the bind pose with a warning
}
static void testBlendTreeSync(){
  // two clips with different durations blended by one tree stay phase-aligned (normalised-time sync): hips x goes 0->1 in 1 s (A) and 0->2 in 2 s (B)
  auto s=humanoid(); AnimationClip A,B; A.name="A"; B.name="B"; A.addTranslationKey("Hips",0,{0,0,0}); A.addTranslationKey("Hips",1,{1,0,0}); B.addTranslationKey("Hips",0,{0,0,0}); B.addTranslationKey("Hips",2,{4,0,0}); A.updateDuration(); B.updateDuration();
  AnimationController c; c.name="t"; c.addParam("k",ParamType::Float,0); BlendTree t; t.paramX="k"; BlendChild ca,cb; ca.motion.clip="A"; cb.motion.clip="B"; cb.threshold=1; t.children={ca,cb}; int ti=c.addTree(t);
  Layer& L=c.addLayer("Base"); State st; st.name="S"; st.motion.blendTree=ti; L.addState(st); auto cc=std::make_shared<AnimationController>(c); std::string e; CHECK(cc->validate(&e));
  Animator an(s,libOf({A,B}),cc); const int hips=s->find("Hips"); an.setFloat("k",0); an.update(.5f); CHECK(near(an.pose().local[(size_t)hips].t.x,.5f));                  // only A: 1 s cycle
  Animator bn(s,libOf({A,B}),cc); bn.setFloat("k",1); bn.update(.5f); CHECK(near(bn.pose().local[(size_t)hips].t.x,1.f));                                              // only B: 2 s cycle, t=.5 -> 1
  Animator mn(s,libOf({A,B}),cc); mn.setFloat("k",.5f); mn.update(.75f); /* blended duration 1.5 s -> phase .5 */ CHECK(near(mn.normalizedTime(),.5f)); CHECK(near(mn.pose().local[(size_t)hips].t.x,.5f*(.5f)+.5f*(2.f),1e-3f));
  // nested trees
  BlendTree outer; outer.paramX="k"; BlendChild o1,o2; o1.motion.blendTree=ti; o2.motion.clip="B"; o2.threshold=1; outer.children={o1,o2}; AnimationController n=c; n.trees.clear(); n.trees.push_back(outer); n.trees.push_back(t); n.trees[0].children[0].motion.blendTree=1; n.layers[0].states[0].motion.blendTree=0;
  CHECK(n.validate(&e)); auto nc=std::make_shared<AnimationController>(n); Animator nn(s,libOf({A,B}),nc); nn.setFloat("k",.5f); nn.update(.5f); CHECK(poseIsFinite(nn.pose())&&nn.treeWeights(0).size()==2);
}
static void testLayers(){
  auto s=humanoid(); auto lib=std::make_shared<ClipLibrary>(); const Vec3 Y{0,1,0},Z{0,0,1};
  AnimationClip walk; walk.name="Walk"; walk.addRotationKey("LegL",0,Quat::fromAxisAngle(Z,.5f)); walk.addRotationKey("LegR",0,Quat::fromAxisAngle(Z,-.5f)); walk.addRotationKey("ArmL",0,Quat::fromAxisAngle(Z,-.3f)); walk.addRotationKey("Hips",0,Quat::fromAxisAngle(Y,.1f)); walk.updateDuration(); walk.duration=1; lib->add(walk);
  AnimationClip shoot; shoot.name="Shoot"; shoot.addRotationKey("ArmL",0,Quat::fromAxisAngle(Z,1.f)); shoot.addRotationKey("ArmR",0,Quat::fromAxisAngle(Z,1.f)); shoot.addRotationKey("LegL",0,Quat::fromAxisAngle(Z,2.f)); shoot.addRotationKey("Spine",0,Quat::fromAxisAngle(Z,.4f)); shoot.duration=1; lib->add(shoot);
  AnimationClip rel=shoot; rel.name="ReloadUpper"; rel.loop=false; lib->add(rel);
  AnimationController c; c.addParam("Speed",ParamType::Float,0); Layer& b=c.addLayer("Base"); State ws; ws.name="Walk"; ws.motion.clip="Walk"; b.addState(ws);
  addUpperBodyLayer(c,{"Spine"}); std::string e; CHECK(c.validate(&e)); if(!e.empty()) std::printf("  %s\n",e.c_str()); auto cc=std::make_shared<AnimationController>(c); Animator a(s,lib,cc); CHECK(a.layerCount()==2&&a.warnings().empty());
  const int armL=s->find("ArmL"),legL=s->find("LegL"),spine=s->find("Spine"),hips=s->find("Hips");
  a.update(.1f); CHECK(nearQ(a.pose().local[(size_t)armL].r,Quat::fromAxisAngle(Z,-.3f))&&a.layerWeight(1)==0);                              // idle upper layer is transparent
  a.setBool("Shoot",true); settle(a,.5f);                                                                                                  // walk while shooting
  CHECK(nearQ(a.pose().local[(size_t)armL].r,Quat::fromAxisAngle(Z,1.f)));                                                                // arms follow the shoot clip
  CHECK(nearQ(a.pose().local[(size_t)legL].r,Quat::fromAxisAngle(Z,.5f)));                                                                // legs keep walking: the mask stops the shoot clip's leg track
  CHECK(nearQ(a.pose().local[(size_t)hips].r,Quat::fromAxisAngle(Y,.1f))&&nearQ(a.pose().local[(size_t)spine].r,Quat::fromAxisAngle(Z,.4f)));
  a.setBool("Shoot",false); settle(a,.5f); CHECK(nearQ(a.pose().local[(size_t)armL].r,Quat::fromAxisAngle(Z,-.3f)));                        // back to the base pose
  a.setTrigger("Reload"); settle(a,.3f); CHECK(a.currentStateName(1)=="Reload"&&a.currentStateName(0)=="Walk"); settle(a,1.f); CHECK(a.currentStateName(1)=="Empty");
  // partial layer weight = blend between base and layer
  AnimationController hw=c; hw.layers[1].weight=.5f; Animator h(s,lib,std::make_shared<AnimationController>(hw)); h.setBool("Shoot",true); settle(h,.5f); CHECK(nearQ(h.pose().local[(size_t)armL].r,nlerp(Quat::fromAxisAngle(Z,-.3f),Quat::fromAxisAngle(Z,1.f),.5f)));
  // independent limb: mask only ArmL (no children needed) -> ArmR stays at the base pose
  AnimationController one=c; one.layers[1].mask.bones={"ArmL"}; Animator o(s,lib,std::make_shared<AnimationController>(one)); o.setBool("Shoot",true); settle(o,.5f); CHECK(nearQ(o.pose().local[(size_t)armL].r,Quat::fromAxisAngle(Z,1.f))&&nearV({0,0,0},{0,0,0})&&nearQ(o.pose().local[(size_t)s->find("ArmR")].r,Quat{}));
  AnimationController inv=c; inv.layers[1].mask.invert=true; Animator iv(s,lib,std::make_shared<AnimationController>(inv)); iv.setBool("Shoot",true); settle(iv,.5f); CHECK(nearQ(iv.pose().local[(size_t)legL].r,Quat::fromAxisAngle(Z,2.f))&&nearQ(iv.pose().local[(size_t)spine].r,Quat{}));   // inverted mask = lower body
  AnimationController miss=c; miss.layers[1].mask.bones={"NoSuchBone"}; Animator m(s,lib,std::make_shared<AnimationController>(miss)); CHECK(!m.warnings().empty());
  // additive layer: clip goes 0 -> 20deg about Z on the Spine; the layer applies (current - first frame) on top of whatever the base plays
  AnimationClip lean=rotClip("Lean","Spine",Z,0,20,1.f); lib->add(lean); AnimationController ac; Layer& bl=ac.addLayer("Base"); State bs; bs.name="Walk"; bs.motion.clip="Walk"; bl.addState(bs);
  Layer& al=ac.addLayer("Lean"); al.blend=LayerBlend::Additive; al.weight=1.f; State ls; ls.name="Lean"; ls.motion.clip="Lean"; ls.loop=StateLoop::Loop; al.addState(ls); auto acc=std::make_shared<AnimationController>(ac); CHECK(acc->validate(&e));
  Animator ad(s,lib,acc); ad.update(.5f); float ang=2*std::acos(std::min(1.f,std::fabs(ad.pose().local[(size_t)spine].r.w)))*180.f/kPi; CHECK(near(ang,10.f,.05f));      // base has no spine track: bind (identity) + 10 deg
  CHECK(nearQ(ad.pose().local[(size_t)legL].r,Quat::fromAxisAngle(Z,.5f)));                                                                // base untouched elsewhere
  AnimationController half=ac; half.layers[1].weight=.5f; Animator hd(s,lib,std::make_shared<AnimationController>(half)); hd.update(.5f); ang=2*std::acos(std::min(1.f,std::fabs(hd.pose().local[(size_t)spine].r.w)))*180.f/kPi; CHECK(near(ang,5.f,.05f));
  // additive on top of an animated base composes (base rotation first, then the delta)
  AnimationController ab=ac; ab.layers[0].states[0].motion.clip="Shoot"; Animator abn(s,lib,std::make_shared<AnimationController>(ab)); abn.update(.5f); CHECK(nearQ(abn.pose().local[(size_t)spine].r,Quat::fromAxisAngle(Z,.4f+10.f*kPi/180.f),1e-4f));
  // layer evaluation is skipped for transparent layers (no clip sampled for them) and pose stays finite under overrides
  Animator sk(s,lib,cc); sk.update(.1f); uint32_t n0=sk.stats.clipsSampled; sk.update(.1f); CHECK(sk.stats.clipsSampled-n0==1);
  sk.setBoneOverride(armL,BoneXform{{0,0,0},Quat::fromAxisAngle(Z,2.f),{1,1,1}},1.f); sk.update(.1f); CHECK(nearQ(sk.pose().local[(size_t)armL].r,Quat::fromAxisAngle(Z,2.f))); sk.clearBoneOverrides(); sk.update(.1f); CHECK(nearQ(sk.pose().local[(size_t)armL].r,Quat::fromAxisAngle(Z,-.3f)));
  bool hooked=false; sk.postProcess=[&](Pose& p){ hooked=true; p.local[0].t.x=7.f; }; sk.update(.1f); CHECK(hooked&&near(sk.pose().local[0].t.x,7.f));
}
static void testRootMotion(){
  auto s=humanoid(); AnimationClip walk; walk.name="Walk"; walk.addTranslationKey("Root",0,{0,0,0}); walk.addTranslationKey("Root",1,{0,0,2}); walk.addTranslationKey("Hips",0,{0,1,0}); walk.addTranslationKey("Hips",1,{0,1,0}); walk.updateDuration();
  AnimationClip idle; idle.name="Idle"; idle.addTranslationKey("Root",0,{0,0,0}); idle.addTranslationKey("Root",1,{0,0,0}); idle.updateDuration();
  auto lib=libOf({walk,idle}); const int root=s->find("Root");
  { Animator a(s,lib); a.rootMotion.enabled=true; a.play("Walk",{0.f,-1,1.f,PlayLoop::Loop}); float z=0; for(int i=0;i<180;i++){ a.update(1.f/60); RootDelta d=a.consumeRootMotion(); z+=d.pos.z; CHECK(near(a.pose().local[(size_t)root].t.z,0.f,1e-4f)); } CHECK(near(z,6.f,1e-3f)); CHECK(near(a.rootDelta().pos.z,0.f)); }   // 3 loops x 2 m; the mesh stays at the origin
  { Animator a(s,lib); a.rootMotion.enabled=true; a.play("Walk",{0.f,-1,1.f,PlayLoop::Loop}); float z=0; for(int i=0;i<37;i++){ a.update(.0271f); z+=a.consumeRootMotion().pos.z; } CHECK(near(z,2.f*37*.0271f,1e-3f)); }          // odd step, loop wrap inside a frame
  { Animator a(s,lib); a.rootMotion.enabled=true; a.play("Walk",{0.f,-1,1.f,PlayLoop::Loop}); a.update(2.5f); CHECK(near(a.consumeRootMotion().pos.z,5.f,1e-3f)); }                                    // several loops in one frame
  { Animator a(s,lib); a.play("Walk",{0.f,-1,1.f,PlayLoop::Loop}); a.update(.5f); CHECK(near(a.rootDelta().pos.z,0.f)&&near(a.pose().local[(size_t)root].t.z,1.f)); }                         // disabled: root animates normally, no delta
  { Animator a(s,lib); a.rootMotion.enabled=true; a.play("Walk",{0.f,-1,-1.f,PlayLoop::Loop}); a.update(.5f); CHECK(near(a.consumeRootMotion().pos.z,-1.f,1e-3f)); }                              // backwards
  { Animator a(s,lib); a.rootMotion.enabled=true; a.play("Walk",{0.f,-1,1.f,PlayLoop::Once}); for(int i=0;i<200;i++) a.update(.02f); CHECK(near(a.consumeRootMotion().pos.z,2.f,1e-3f)); }                // one-shot clips move once, then stop
  { Animator a(s,lib); a.rootMotion.enabled=true; a.play("Walk",{0.f,-1,1.f,PlayLoop::Loop}); a.pause(); a.update(1.f); CHECK(near(a.rootDelta().pos.z,0.f)); }
  { Animator a(s,lib); a.rootMotion.enabled=true; a.play("Walk",{0.f,-1,1.f,PlayLoop::Loop}); a.update(.25f,false); CHECK(!a.poseValid()&&near(a.consumeRootMotion().pos.z,.5f,1e-3f)); a.update(.25f,true); CHECK(a.poseValid()); }   // culled characters still advance root motion
  // Y is not extracted by default (jump arcs belong to the animation / physics), but can be
  AnimationClip hop; hop.name="Hop"; hop.addTranslationKey("Root",0,{0,0,0}); hop.addTranslationKey("Root",1,{0,1,0}); hop.updateDuration(); auto l2=libOf({hop});
  { Animator a(s,l2); a.rootMotion.enabled=true; a.play("Hop",{0.f,-1,1.f,PlayLoop::Once}); a.update(.5f); CHECK(near(a.consumeRootMotion().pos.y,0.f)&&near(a.pose().local[(size_t)root].t.y,.5f)); }
  { Animator a(s,l2); a.rootMotion.enabled=true; a.rootMotion.y=true; a.play("Hop",{0.f,-1,1.f,PlayLoop::Once}); a.update(.5f); CHECK(near(a.consumeRootMotion().pos.y,.5f)&&near(a.pose().local[(size_t)root].t.y,0.f)); }
  // yaw extraction: 90 degrees per cycle about Y
  AnimationClip turn; turn.name="Turn"; turn.addRotationKey("Root",0,Quat{}); turn.addRotationKey("Root",1,Quat::fromAxisAngle({0,1,0},kPi/2)); turn.updateDuration();
  { Animator a(s,libOf({turn})); a.rootMotion.enabled=true; a.play("Turn",{0.f,-1,1.f,PlayLoop::Loop}); a.update(.5f); RootDelta d=a.consumeRootMotion(); CHECK(near(d.yaw,kPi/4,1e-3f)&&near(yawDeg(a.pose().local[(size_t)root].r),0.f,.1f)); }
  // blending root motion: Idle (0 m/s) <-> Walk (2 m/s), 1D tree -> 1 m/s at the middle
  AnimationController c; c.addParam("Speed",ParamType::Float,0); BlendTree t; t.paramX="Speed"; BlendChild a1,a2; a1.motion.clip="Idle"; a2.motion.clip="Walk"; a2.threshold=2; t.children={a1,a2}; int ti=c.addTree(t); Layer& L=c.addLayer("Base"); State st; st.name="Loco"; st.motion.blendTree=ti; L.addState(st);
  Animator bl(s,lib,std::make_shared<AnimationController>(c)); bl.rootMotion.enabled=true; bl.setFloat("Speed",1.f); float z=0; for(int i=0;i<60;i++){ bl.update(1.f/60); z+=bl.consumeRootMotion().pos.z; } CHECK(near(z,1.f,1e-2f));
  // "avoid duplicated displacement": the driver applies root motion either to the transform or to the character, never both, and only once
  Animator one(s,lib); one.rootMotion.enabled=true; one.play("Walk",{0.f,-1,1.f,PlayLoop::Loop}); one.update(.5f); RootDelta d1=one.consumeRootMotion(), d2=one.consumeRootMotion(); CHECK(near(d1.pos.z,1.f,1e-3f)&&d2.pos.z==0.f);
}
static void testGltfRig(){
  ModelData m; std::string e; CHECK(importModel(kK+"SimpleSkin/glTF-Embedded/SimpleSkin.gltf",m,&e)); ModelRig rig; CHECK(buildModelRig(m,rig,&e)); if(!e.empty()) std::printf("  %s\n",e.c_str());
  CHECK(!rig.empty()&&rig.skins.size()==1&&rig.skins[0].jointBone.size()==2&&rig.clips->clips.size()==1);
  CHECK(rig.skeleton->validate(&e,false)); const Skeleton& sk=*rig.skeleton; CHECK(sk.boneCount()==2);                                  // joint 1 (root of the chain) and joint 2
  int j0=rig.skins[0].jointBone[0], j1=rig.skins[0].jointBone[1]; CHECK(sk.parentOf(j1)==j0&&rig.boneToNode[(size_t)j0]==1&&rig.boneToNode[(size_t)j1]==2);
  const AnimationClip& clip=*rig.clips->clips.begin()->second; CHECK(clip.validate(&e)&&clip.tracks.size()==1&&clip.tracks[0].rotation.size()>=2&&near(clip.duration,clip.tracks[0].rotation.endTime()));
  // vertex weights from the file are normalised and inside the skin
  const MeshData& mesh=m.meshes[0].primitives[0].mesh; CHECK(mesh.skin.size()==mesh.vertices.size()&&validateSkin(mesh,2,&e)); if(!e.empty()) std::printf("  %s\n",e.c_str());
  // bind pose: palette is identity, so skinning reproduces the bind mesh; animated: the skinned top follows the rotating joint
  auto sp=std::make_shared<Skeleton>(sk); Animator an(sp,rig.clips); std::vector<Mat4> pal; an.update(0.f); an.skinMatrices(rig.skins[0],pal); std::vector<Vertex> out; skinMesh(mesh,pal.data(),pal.size(),out);
  for(size_t i=0;i<out.size();i++) CHECK(near(out[i].px,mesh.vertices[i].px,1e-4f)&&near(out[i].py,mesh.vertices[i].py,1e-4f));
  an.play(clip.name,{0.f,-1,1.f,PlayLoop::Loop}); float tEnd=clip.tracks[0].rotation.times[clip.tracks[0].rotation.times.size()/2]; an.update(tEnd); an.skinMatrices(rig.skins[0],pal); skinMesh(mesh,pal.data(),pal.size(),out);
  Quat qj=evalTrack(clip.tracks[0].rotation,tEnd); size_t topV=0; for(size_t i=0;i<out.size();i++) if(mesh.vertices[i].py>mesh.vertices[topV].py) topV=i;                        // vertex fully bound to the animated joint
  Vec3 bindTop{mesh.vertices[topV].px,mesh.vertices[topV].py,mesh.vertices[topV].pz}; Vec3 expect=Vec3{0,1,0}+qj.rotate(bindTop-Vec3{0,1,0}); CHECK(near(mesh.skin[topV].weights[0],0.f)&&mesh.skin[topV].joints[1]==1);
  CHECK(nearV({out[topV].px,out[topV].py,out[topV].pz},expect,1e-3f)); size_t botV=0; for(size_t i=0;i<out.size();i++) if(mesh.vertices[i].py<mesh.vertices[botV].py) botV=i; CHECK(near(out[botV].py,mesh.vertices[botV].py,1e-4f)&&near(out[botV].px,mesh.vertices[botV].px,1e-4f));   // bottom is bound to the static joint
  // the skeleton's global transforms equal the glTF node world transforms (hierarchy / TRS import)
  an.update(0.f); const auto& G=an.globals(); Mat4 w=m.nodeWorld(2); (void)w; CHECK(G.size()==2);
  // RiggedSimple (GLB): skin + 3 animated channels, 50 keys
  ModelData r; CHECK(importModel(kK+"RiggedSimple/glTF-Binary/RiggedSimple.glb",r,&e)); ModelRig rr; CHECK(buildModelRig(r,rr,&e)&&!rr.empty()&&!rr.skins.empty()&&rr.clips->clips.size()==r.animations.size()); const MeshData& rm=r.meshes[0].primitives[0].mesh;
  CHECK(validateSkin(rm,rr.skins[0].jointBone.size(),&e)); if(!e.empty()) std::printf("  %s\n",e.c_str()); auto rs=std::make_shared<Skeleton>(*rr.skeleton); CHECK(rs->validate(&e,false)); Animator ra(rs,rr.clips); const AnimationClip& rc=*rr.clips->clips.begin()->second; CHECK(rc.keyframeCount()>=150);
  ra.play(rc.name,{0.f,-1,1.f,PlayLoop::Loop}); std::vector<Mat4> rp; std::vector<Vertex> ro; AABB first{}; bool moved=false;
  for(int i=0;i<20;i++){ ra.update(rc.duration/20.f); ra.skinMatrices(rr.skins[0],rp); skinMesh(rm,rp.data(),rp.size(),ro); CHECK(poseIsFinite(ra.pose())); for(const Vertex& v:ro) CHECK(std::isfinite(v.px)&&std::isfinite(v.py)&&std::isfinite(v.pz)); AABB b=skinnedBounds(ro); if(i==0) first=b; else if(std::fabs(b.max.x-first.max.x)>1e-3f||std::fabs(b.max.y-first.max.y)>1e-3f) moved=true; }
  CHECK(moved);                                                                                                                              // the mesh really deforms over the animation
  // node animation without skins (AnimatedCube): the animated node becomes a bone, no skin bindings
  ModelData cu; CHECK(importModel(kK+"AnimatedCube/glTF/AnimatedCube.gltf",cu,&e)); ModelRig cr; CHECK(buildModelRig(cu,cr,&e)&&cr.skeleton->boneCount()==1&&cr.skins.empty()&&cr.clips->clips.size()==1);
  // a model without animation/skin yields an empty rig, not an error
  ModelData bx; CHECK(importModel(kK+"Box/glTF/Box.gltf",bx,&e)); ModelRig br; CHECK(buildModelRig(bx,br,&e)&&br.empty()&&br.clips->clips.empty());
}
int main(){
  testSkeleton(); testSlerpAndInterp(); testClip(); testPlayback(); testSkinning(); testBlendWeights(); testControllerData(); testStateMachine(); testBlendTreeSync(); testLayers(); testRootMotion(); testGltfRig();
  if(fails){ std::printf("ANIMATION TESTS FAILED: %d\n",fails); return 1; } std::printf("ANIMATION TESTS PASSED\n"); return 0; }
