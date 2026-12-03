// Stage 9.2 editor integration of the terrain: sculpt / paint / generate / import / layers with undo, panel data, navmesh ground source.
#include "Editor.h"
#include "../engine/core/Log.h"
#include <algorithm>
#include <cmath>
namespace nx::editor {
using namespace terrain;
TerrainSystem& Editor::terrainSystem(){ if(!terrain_) terrain_=std::make_unique<TerrainSystem>(w_); return *terrain_; }
void Editor::updateTerrain(const Camera& cam){
  if(!terrain_){ bool any=false; for(ObjectId i:w_.allIds()){ const Object* o=w_.find(i); if(o&&o->terrain){ any=true; break; } } if(!any) return; }
  terrainSystem().update(cam); }
void Editor::bindTerrainNav(nav::NavSystem& n){
  if(!terrain_) return; navGeo_.sources.clear(); navGeo_.sources.push_back(n.physicsSource()); navGeo_.sources.push_back(terrain_->navSource()); n.setSource(&navGeo_); }

namespace {
Vec3 col3(const Json& j,Vec3 d){ if(!j.isArray()||j.size()<3) return d; return {j.at(0).asFloat(d.x),j.at(1).asFloat(d.y),j.at(2).asFloat(d.z)}; }
bool finite(float v){ return std::isfinite(v); }
}
// Conservative texel rectangles touched by an edit of radius r around local (lx,lz).
static Rect hRect(const Terrain& t,float lx,float lz,float r){ int res=t.resolution(); Rect o; o.x0=std::max(0,(int)std::floor((lx-r)/t.cellX())-2); o.x1=std::min(res-1,(int)std::ceil((lx+r)/t.cellX())+2); o.z0=std::max(0,(int)std::floor((lz-r)/t.cellZ())-2); o.z1=std::min(res-1,(int)std::ceil((lz+r)/t.cellZ())+2); return o; }
static Rect sRect(const Terrain& t,float lx,float lz,float r){ int n=t.splatResolution(); float mx=t.sizeX()/n, mz=t.sizeZ()/n; Rect o; o.x0=std::max(0,(int)std::floor((lx-r)/mx)-2); o.x1=std::min(n-1,(int)std::ceil((lx+r)/mx)+2); o.z0=std::max(0,(int)std::floor((lz-r)/mz)-2); o.z1=std::min(n-1,(int)std::ceil((lz+r)/mz)+2); return o; }

void Editor::terrainSnapshotCmd(ObjectId id,const std::string& label,std::shared_ptr<Terrain> before){
  Terrain* t=terrainSystem().terrain(id); if(!t) return; auto after=std::make_shared<Terrain>(*t);
  auto setTo=[this,id](std::shared_ptr<Terrain> s){ return [this,id,s]{ if(Terrain* x=terrainSystem().terrain(id)){ *x=*s; x->markAll(); w_.touch(); } }; };
  push(Cmd{label,setTo(before),setTo(after)}); }

bool Editor::terrainAction(const std::string& what,const Json& a,std::string* err){
  auto fail=[&](const std::string& m){ if(err)*err=m; return false; };
  if(playing_&&what!="save") return fail("terrain editing is disabled in Play mode");
  ObjectId id=a["id"].isNumber()?a["id"].asU64():primary(); Object* o=w_.find(id); if(!o) return fail("select an object (or pass id)");
  TerrainSystem& ts=terrainSystem();
  if(what=="collider"){      // physics collider = triangle mesh of the heightfield (static); rebuilt by ScenePhysics when the terrain is sculpted in Play
    if(!o->terrain) return fail("the object has no Terrain component");
    if(o->rigidbody) return fail("a terrain collider must be static: remove the Rigidbody");
    beginGroup("Terrain Collider"); bool ok=true; if(!w_.hasComponent(id,"Collider")) ok=addComponent(id,"Collider",err);
    if(ok) ok=setProperty(id,"Collider","shape",Json("mesh"),err)&&setProperty(id,"Collider","mesh",Json(""),err); endGroup(); return ok; }
  if(what=="create"){
    int res=a["resolution"].asInt(257); float sx=a["sizeX"].asFloat(256), sz=a["sizeZ"].asFloat(sx); if(!finite(sx)||!finite(sz)) return fail("invalid size");
    GenParams g; bool gen=a["generate"].asBool(true); g.seed=(uint32_t)a["seed"].asInt(1); g.octaves=std::max(1,std::min(10,a["octaves"].asInt(5))); g.heightRange=a["heightRange"].asFloat(40.f); g.frequency=a["frequency"].asFloat(3.f);
    beginGroup("Create terrain"); bool ok=true; if(!w_.hasComponent(id,"Terrain")) ok=addComponent(id,"Terrain",err);
    std::shared_ptr<Terrain> before; if(ok&&ts.terrain(id)) before=std::make_shared<Terrain>(*ts.terrain(id));
    if(ok) ok=ts.create(id,res,sx,sz,gen?&g:nullptr,err);
    if(ok){ Terrain* t=ts.terrain(id); auto after=std::make_shared<Terrain>(*t); TerrainSystem* tsp=&ts; push(Cmd{"Create terrain",[this,id,before,tsp]{ if(before){ if(Terrain* x=tsp->terrain(id)){ *x=*before; x->markAll(); } } w_.touch(); },[this,id,after,tsp]{ if(Terrain* x=tsp->terrain(id)){ *x=*after; x->markAll(); } w_.touch(); }}); }
    endGroup(); return ok; }
  Terrain* t=ts.terrain(id); if(!t) return fail("the object has no loaded terrain (use terrain.create or set the asset)");
  Mat4 W=w_.worldMatrix(id); bool inv_ok=false; Mat4 inv=W.inverse(&inv_ok);
  if(what=="brush"||what=="paint"){
    if(!a["x"].isNumber()||!a["z"].isNumber()||!finite(a["x"].asFloat())||!finite(a["z"].asFloat())) return fail("x and z (world) required"); if(!inv_ok) return fail("singular terrain transform");
    Vec3 wp{a["x"].asFloat(),0,a["z"].asFloat()}; Vec3 l=inv.transformPoint(wp); float r=std::max(.1f,std::min(500.f,a["radius"].asFloat(8.f)));
    auto before=std::make_shared<Patch>(t->capture(hRect(*t,l.x,l.z,r),sRect(*t,l.x,l.z,r))); Rect res;
    if(what=="brush"){ Brush b; if(!brushModeFromString(a["mode"].asString("raise"),b.mode)) return fail("unknown brush mode (raise, lower, smooth, flatten, setHeight, noise)"); b.radius=r; b.strength=a["strength"].asFloat(1.f); b.falloff=a["falloff"].asFloat(.5f); if(a["target"].isNumber()&&finite(a["target"].asFloat())) b.target=a["target"].asFloat(); else { float hy=0; ts.heightAt(id,wp.x,wp.z,hy); b.target=hy; }   // flatten / setHeight default: height under the cursor (world Y)
 res=ts.brush(id,wp,b); }
    else { res=ts.paint(id,wp,a["layer"].asInt(0),r,a["strength"].asFloat(1.f),a["falloff"].asFloat(.5f)); }
    if(res.empty()) return fail("nothing changed (outside the terrain, or invalid layer / values)");
    auto after=std::make_shared<Patch>(t->capture(before->hr,before->sr)); TerrainSystem* tsp=&ts;
    // capture() returns the CURRENT content of the rectangles: `before` was taken first (pre edit), `after` now (post edit)
    push(Cmd{what=="brush"?"Sculpt terrain":"Paint terrain",[this,id,before,tsp]{ if(Terrain* x=tsp->terrain(id)){ x->apply(*before); } w_.touch(); },[this,id,after,tsp]{ if(Terrain* x=tsp->terrain(id)){ x->apply(*after); } w_.touch(); }}); return true; }
  // whole-terrain operations: full snapshot undo
  auto before=std::make_shared<Terrain>(*t); std::string label; bool ok=true;
  if(what=="generate"){ GenParams g; g.seed=(uint32_t)a["seed"].asInt(1); g.octaves=std::max(1,std::min(10,a["octaves"].asInt(5))); g.frequency=a["frequency"].asFloat(3.f); g.persistence=a["persistence"].asFloat(.5f); g.heightRange=a["heightRange"].asFloat(40.f); g.baseHeight=a["baseHeight"].asFloat(0.f); g.ridged=a["ridged"].asBool(false); g.islandFalloff=a["islandFalloff"].asFloat(0.f); g.thermalIterations=std::max(0,std::min(200,a["thermal"].asInt(0))); t->generate(g); label="Generate terrain"; }
  else if(what=="import"){ ok=ts.importHeightmap(id,a["path"].asString(),a["min"].asFloat(0.f),a["max"].asFloat(100.f),err); label="Import heightmap"; }
  else if(what=="resample"){ ok=t->resample(a["resolution"].asInt(257),err); label="Resample terrain"; }
  else if(what=="layerAdd"||what=="layerSet"){ TerrainLayer L; int i=a["index"].asInt(-1); if(what=="layerSet"){ if(i<0||i>=(int)t->layers().size()) return fail("invalid layer index"); L=t->layers()[(size_t)i]; }
    L.name=a["name"].asString(L.name); L.texture=a["texture"].asString(L.texture); L.color=col3(a["color"],L.color); L.tileSize=a["tileSize"].asFloat(L.tileSize); L.roughness=a["roughness"].asFloat(L.roughness); L.metallic=a["metallic"].asFloat(L.metallic);
    ok=what=="layerAdd"?t->addLayer(L,err):t->setLayer(i,L); if(!ok&&err&&err->empty()) *err="invalid layer"; label=what=="layerAdd"?"Add terrain layer":"Edit terrain layer"; }
  else if(what=="layerRemove"){ ok=t->removeLayer(a["index"].asInt(-1),err); label="Remove terrain layer"; }
  else if(what=="rules"){ Rect r=t->paintByRules(a["layer"].asInt(0),a["minSlope"].asFloat(0),a["maxSlope"].asFloat(90),a["minHeight"].asFloat(-1e4f),a["maxHeight"].asFloat(1e4f),a["strength"].asFloat(1.f)); ok=!r.empty(); if(!ok&&err) *err="no texel matched the rules"; label="Paint terrain by rules"; }
  else if(what=="save") return ts.save(id,err);
  else if(what=="reload"){ return ts.reload(id,err); }
  else return fail("unknown terrain action '"+what+"'");
  if(!ok){ *t=*before; t->markAll(); return false; }
  t->markAll(); terrainSnapshotCmd(id,label,before); return true; }

Json Editor::terrainJson(){
  Json j=Json::object(); j.set("playing",playing_); Json arr=Json::array();
  if(terrain_){ const TerrainStats& s=terrain_->stats(); Json st=Json::object(); st.set("terrains",(uint64_t)s.terrains); st.set("chunks",(uint64_t)s.chunksTotal); st.set("resident",(uint64_t)s.chunksResident); st.set("builds",(uint64_t)s.builds); st.set("bakes",(uint64_t)s.bakes); st.set("triangles",(uint64_t)s.triangles); st.set("textureBytes",(uint64_t)s.textureBytes); st.set("dataBytes",(uint64_t)s.dataBytes); st.set("updateMs",s.updateMs);
    Json lods=Json::array(); for(size_t x:s.lod) lods.push((uint64_t)x); st.set("lod",lods); j.set("stats",st);
    for(ObjectId id:w_.allIds()){ const Terrain* t=terrain_->terrain(id); if(!t) continue; Json e=Json::object(); e.set("id",(uint64_t)id); e.set("resolution",t->resolution()); e.set("sizeX",t->sizeX()); e.set("sizeZ",t->sizeZ()); e.set("splat",t->splatResolution());
      Json ls=Json::array(); for(auto& L:t->layers()){ Json l=Json::object(); l.set("name",L.name); l.set("texture",L.texture); l.set("tileSize",L.tileSize); l.set("roughness",L.roughness); l.set("metallic",L.metallic); Json c=Json::array(); c.push(L.color.x); c.push(L.color.y); c.push(L.color.z); l.set("color",c); ls.push(l); } e.set("layers",ls); arr.push(e); }
    Json is=Json::array(); for(auto& x:terrain_->issues()) is.push(x); j.set("issues",is); }
  j.set("terrains",arr); return j; }
}
