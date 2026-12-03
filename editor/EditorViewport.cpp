// Editor viewport: camera, picking, gesture handling, gizmo dragging and the overlay (grid, axes, selection bounds, icons, gizmos).
#include "Editor.h"
#include <algorithm>
#include <cmath>
namespace nx::editor {
void Editor::resizeViewport(uint32_t w,uint32_t h){ vw_=std::max(1u,w); vh_=std::max(1u,h); w_.renderer().resize(vw_,vh_); }
Camera Editor::viewCamera()const{
  if(playing_&&rig_&&rig_->active()) return rig_->camera();
  Camera c;
  if(viewThroughActiveCamera&&w_.activeCamera&&w_.cameraFor(w_.activeCamera,c,(float)vw_/(float)vh_)) return c;
  return camera.toCamera(); }
Ray Editor::pickRay(float px,float py)const{
  Camera c=viewCamera(); float aspect=c.aspect>0?c.aspect:(float)vw_/(float)vh_;
  float nx_=px/(float)vw_*2.f-1.f, ny=1.f-py/(float)vh_*2.f;
  Mat4 inv=(c.proj(aspect)*c.view()).inverse(); Vec3 a=inv.project({nx_,ny,0.f}), b=inv.project({nx_,ny,1.f});
  return {a,normalize(b-a)}; }
ObjectId Editor::pick(float px,float py){
  Ray ray=pickRay(px,py); Camera c=viewCamera(); ObjectId best=0; float bestT=1e30f; w_.refreshTransforms();
  for(ObjectId id:w_.allIds()){
    if(!w_.effectiveVisible(id)||isLocked(id)) continue;
    const Object* o=w_.find(id); Mat4 W=w_.worldMatrix(id); float t=0;
    bool geo=o->mesh||o->model;
    if(geo){
      if(o->model&&w_.modelStatus(id).state!=AssetState::Ready) continue;
      bool ok=false; Mat4 inv=W.inverse(&ok); if(!ok) continue;
      Vec3 lo=inv.transformPoint(ray.origin); Vec3 ld=inv.transformPoint(ray.origin+ray.dir)-lo;
      if(!rayAABB({lo,ld},w_.localBounds(id),t)) continue;
    } else {                                                           // lights, cameras, probes, empties: screen-constant icon box
      Vec3 p=W.transformPoint({0,0,0}); float h=std::max(.15f,length(p-c.position)*.03f);
      if(!rayAABB(ray,{p-Vec3{h,h,h},p+Vec3{h,h,h}},t)) continue; }
    if(t<bestT){ bestT=t; best=id; } }
  return best; }
void Editor::onTap(float px,float py,bool additive){
  if(tool!=Tool::Select&&primary()&&!isLocked(primary())){
    Camera c=viewCamera(); Ray r=pickRay(px,py); Transform wt=w_.worldTransform(primary());
    gizmo_.setFrame(wt.position,(space==Space::Local||tool==Tool::Scale)?wt.rotation:Quat{},tool);
    if(gizmo_.hitTest(r,c.position,c.fovY,(float)vh_)!=Handle::None) return; }
  ObjectId id=pick(px,py);
  if(additive) select(id,SelectMode::Toggle); else select(id,SelectMode::Replace); }
std::vector<ObjectId> Editor::dragTargets()const{
  std::vector<ObjectId> out;
  for(ObjectId id:sel_){ if(isLocked(id)) continue; bool under=false; for(ObjectId o:sel_) if(o!=id&&w_.isAncestor(o,id)) under=true; if(!under) out.push_back(id); }
  return out; }
bool Editor::onDragBegin(float px,float py){
  tapPx_=px; tapPy_=py; ObjectId p=primary();
  if(tool==Tool::Select||!p||isLocked(p)||!w_.effectiveVisible(p)) return false;
  Camera c=viewCamera(); Ray r=pickRay(px,py); Transform wt=w_.worldTransform(p);
  gizmo_.setFrame(wt.position,(space==Space::Local||tool==Tool::Scale)?wt.rotation:Quat{},tool);
  Handle h=gizmo_.hitTest(r,c.position,c.fovY,(float)vh_); if(h==Handle::None) return false;
  dragStart_.clear(); for(ObjectId id:dragTargets()) dragStart_.push_back({id,w_.worldTransform(id),w_.local(id)});
  if(dragStart_.empty()) return false;
  dragPivot_=wt.position; dragOrient_=wt.rotation;
  beginGroup(tool==Tool::Move?"Move":(tool==Tool::Rotate?"Rotate":"Scale")); for(auto& d:dragStart_) touch(d.id);
  gizmo_.begin(h,r,c.position); dragging_=h; return true; }
void Editor::onDragMove(float px,float py,float dx,float dy){
  if(dragging_==Handle::None){ camera.orbit(-dx*.008f,-dy*.008f); return; }
  Ray r=pickRay(px,py); GizmoDelta d=gizmo_.drag(r,snap); if(!d.active) return;
  for(auto& s:dragStart_){
    if(!w_.contains(s.id)) continue;
    if(tool==Tool::Move){ Transform t=s.world; t.position=t.position+d.move; w_.setWorldTransform(s.id,t); }
    else if(tool==Tool::Rotate){ Quat q=Quat::fromAxisAngle(d.axis,d.angle); Transform t=s.world;
      t.position=dragPivot_+q.rotate(s.world.position-dragPivot_); t.rotation=(q*s.world.rotation).normalized(); w_.setWorldTransform(s.id,t); }
    else if(tool==Tool::Scale){ Transform t=s.local; t.scale={s.local.scale.x*d.scale.x,s.local.scale.y*d.scale.y,s.local.scale.z*d.scale.z}; w_.setLocal(s.id,t); } } }
void Editor::onDragEnd(){
  if(dragging_==Handle::None) return;
  gizmo_.end(); dragging_=Handle::None; dragStart_.clear(); endGroup(); }
void Editor::onPan(float dx,float dy){ camera.pan(dx,dy,(float)vh_); }
void Editor::onPinch(float s){ if(s>1e-3f) camera.zoom(1.f/s); }
void Editor::onScroll(float dy){ camera.zoom(std::exp(-dy*.1f)); }
void Editor::focusSelection(){
  bool any=false; AABB u{};
  for(ObjectId id:sel_){ AABB b=w_.worldBounds(id); if(!w_.hasGeometry(id)){ Vec3 p=w_.worldTransform(id).position; b={p-Vec3{.5f,.5f,.5f},p+Vec3{.5f,.5f,.5f}}; }
    if(!any){ u=b; any=true; } else { u.min=vmin(u.min,b.min); u.max=vmax(u.max,b.max); } }
  if(any) camera.focus(u); }

// ================================================================================================ overlay
static void circle(DebugDraw& dd,Vec3 c,Vec3 u,Vec3 v,float r,Vec3 col,float a=1.f,float w=1.f){
  const int N=24; Vec3 prev=c+u*r; for(int i=1;i<=N;i++){ float t=2.f*kPi*i/N; Vec3 p=c+(u*std::cos(t)+v*std::sin(t))*r; dd.line(prev,p,col,a,w); prev=p; } }
void Editor::buildOverlay(){
  dd_.clear(); DebugDraw& dd=dd_; Camera cam=viewCamera();
  if(showGrid){
    float d=camera.distance; float step=d<20?1.f:(d<200?10.f:100.f); const int N=20; float ox=std::round(camera.target.x/step)*step, oz=std::round(camera.target.z/step)*step;
    for(int i=-N;i<=N;i++){ bool major=(i%10)==0; float a=major?.45f:.18f; Vec3 g{.6f,.6f,.65f};
      if(std::fabs(ox+i*step)>1e-4f) dd.line({ox+i*step,0,oz-N*step},{ox+i*step,0,oz+N*step},g,a,1.f);
      if(std::fabs(oz+i*step)>1e-4f) dd.line({ox-N*step,0,oz+i*step},{ox+N*step,0,oz+i*step},g,a,1.f); } }
  if(showAxes){ float L=std::max(1.5f,camera.distance*2.f); dd.line({-L,0,0},{L,0,0},{.9f,.25f,.25f},.55f,1.5f); dd.line({0,0,-L},{0,0,L},{.3f,.45f,.95f},.55f,1.5f);
    dd.line({0,0,0},{0,std::min(L,2.f),0},{.3f,.9f,.3f},.9f,2.f); }
  w_.refreshTransforms();
  for(ObjectId id:w_.allIds()){
    const Object* o=w_.find(id); if(!w_.effectiveVisible(id)) continue; bool sel=isSelected(id); Mat4 W=w_.worldMatrix(id); Vec3 p=W.transformPoint({0,0,0});
    float s=std::max(.2f,length(p-cam.position)*.04f); Vec3 col=sel?Vec3{1,.75f,.2f}:Vec3{.85f,.85f,.85f}; float a=sel?1.f:.8f;
    if(showSelectionBounds&&sel&&(o->mesh||o->model)) dd_.box(w_.localBounds(id),W,id==primary()?Vec3{1,.85f,.2f}:Vec3{1,.55f,.1f},1.f,2.f);
    if(!showIcons&&!sel) continue;
    Vec3 right=normalize(W.transformPoint({1,0,0})-p), up=normalize(W.transformPoint({0,1,0})-p), fwd=normalize(W.transformPoint({0,0,-1})-p);
    if(o->light){ Vec3 lc=o->light->desc.color; Vec3 c2{std::max(lc.x,.3f),std::max(lc.y,.3f),std::max(lc.z,.3f)}; (void)col; c2=sel?col:c2;
      if(o->light->desc.type==LightType::Directional){ dd.line(p,p+fwd*(s*4.f),c2,a,2.f); circle(dd,p,right,up,s*.6f,c2,a,1.5f); for(int k=0;k<4;k++){ float t=k*kPi/2; dd.line(p+(right*std::cos(t)+up*std::sin(t))*(s*.6f),p+(right*std::cos(t)+up*std::sin(t))*(s*.6f)+fwd*(s*2.f),c2,a*.6f,1.f); } }
      else if(o->light->desc.type==LightType::Point){ circle(dd,p,right,up,s*.5f,c2,a,1.5f); circle(dd,p,right,fwd,s*.5f,c2,a,1.5f); circle(dd,p,up,fwd,s*.5f,c2,a,1.5f);
        if(sel) circle(dd,p,right,up,o->light->desc.range,c2,.35f,1.f); }
      else { float len=std::min(o->light->desc.range,6.f), r=len*std::tan(o->light->desc.outerConeDeg*kPi/180.f); Vec3 e=p+fwd*len; circle(dd,e,right,up,r,c2,a,1.5f);
        for(int k=0;k<4;k++){ float t=k*kPi/2; dd.line(p,e+(right*std::cos(t)+up*std::sin(t))*r,c2,a,1.f); } } }
    if(o->camera){ float h=s*.6f, w2=h*1.6f, d=s*1.2f; Vec3 c0=p; Vec3 f=p+fwd*d; Vec3 k[4]={f+right*w2+up*h,f-right*w2+up*h,f-right*w2-up*h,f+right*w2-up*h};
      Vec3 cc=w_.activeCamera==id?Vec3{.4f,1,.5f}:col; for(int i=0;i<4;i++){ dd.line(c0,k[i],cc,a,1.5f); dd.line(k[i],k[(i+1)%4],cc,a,1.5f); }
      dd.line(f+up*(h*1.1f),f+up*(h*1.6f)+right*(w2*.25f),cc,a,1.5f); dd.line(f+up*(h*1.1f),f+up*(h*1.6f)-right*(w2*.25f),cc,a,1.5f); }
    if(o->probe){ dd_.box({o->probe->extents*-1.f,o->probe->extents},Mat4::TRS(p,Quat{},{1,1,1}),sel?col:Vec3{.3f,.8f,.9f},sel?1.f:.45f,1.f); circle(dd,p,right,up,s*.4f,Vec3{.3f,.8f,.9f},a,1.5f); circle(dd,p,right,fwd,s*.4f,Vec3{.3f,.8f,.9f},a,1.5f); }
    if(!o->mesh&&!o->model&&!o->light&&!o->camera&&!o->probe){ dd.line(p-right*(s*.4f),p+right*(s*.4f),col,a,1.5f); dd.line(p-up*(s*.4f),p+up*(s*.4f),col,a,1.5f); dd.line(p-fwd*(s*.4f),p+fwd*(s*.4f),col,a,1.5f); }
  }
  drawAnimationGizmos();
  if(showColliders){
    if(playing_&&sim_) sim_->debugDraw(dd_);                                                      // the real bodies (sleeping bodies dimmed) + contact points / normals
    else for(ObjectId id:w_.allIds()){                                                          // authoring gizmos straight from the Collider components
      const Object* o=w_.find(id); if(!o->collider||!w_.effectiveVisible(id)) continue; const ColliderC& c=*o->collider; bool sel=isSelected(id);
      Vec3 col=c.isTrigger?Vec3{1.f,.45f,.95f}:(o->rigidbody?(o->rigidbody->kinematic?Vec3{1.f,.85f,.25f}:Vec3{.3f,.7f,1.f}):Vec3{.3f,.9f,.35f}); float a=sel?1.f:.55f, wd=sel?2.5f:1.2f;
      Transform wt=w_.worldTransform(id);
      if(c.shape==ColliderShape::Mesh){ dd_.box(w_.localBounds(id),w_.worldMatrix(id),col,a,wd); continue; }                                  // mesh colliders: bounds in the editor, triangles while playing
      phys::ShapeDesc sh; if(!phys::shapeFromCollider(c,wt.scale,nullptr,sh)) continue;
      phys::drawShape(dd_,sh,phys::Pose{wt.position+wt.rotation.rotate(sh.center),(wt.rotation*sh.rotation).normalized()},col,a,wd); } }
  ObjectId pr=primary();
  if(tool!=Tool::Select&&pr&&!isLocked(pr)&&w_.effectiveVisible(pr)){
    Transform wt=w_.worldTransform(pr); gizmo_.setFrame(wt.position,(space==Space::Local||tool==Tool::Scale)?wt.rotation:Quat{},tool);
    gizmo_.draw(dd_,cam.position,cam.fovY,dragging_!=Handle::None?dragging_:hover_); }
}
void Editor::update(){
  w_.assets().update(); w_.sync(); updateNature(viewCamera());
  sel_.erase(std::remove_if(sel_.begin(),sel_.end(),[&](ObjectId i){ return !w_.contains(i); }),sel_.end());
  buildOverlay(); }
RenderStats Editor::frame(float dt){ runFrame(dt); update(); return w_.renderer().render(w_.scene(),viewCamera()); }
}
