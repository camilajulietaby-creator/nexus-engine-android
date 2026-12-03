// Editor scripting (Stage 8): script creation, build + diagnostics, attach / configure scripts on objects, the "scripting" panel. Panel data is plain JSON like the others.
#include "Editor.h"
#include <algorithm>
namespace nx::editor {

ScriptSystem& Editor::scriptsRef(){ if(!scripts_) scripts_=std::make_unique<ScriptSystem>(w_,&input); return *scripts_; }
bool Editor::attachScriptRuntime(std::unique_ptr<ManagedRuntime> rt,std::string* err){
  if(playing_){ if(err)*err="stop play mode first"; return false; }
  std::string e; if(!scriptsRef().attach(std::move(rt),&e)){ if(err)*err=e; logError("script","cannot attach the managed runtime: "+e); return false; }
  logInfo("script","managed runtime attached"); w_.touch(); return true; }
bool Editor::loadScriptAssembly(const std::string& path,std::string* err){
  std::string e; if(!scripts_||!scripts_->attached()){ if(err)*err="no managed runtime attached"; return false; }
  bool good=playing_&&scripts_->running()?scripts_->reloadAssembly(path,&e):scripts_->loadAssembly(path,&e);
  if(!good){ if(err)*err=e; logError("script","cannot load '"+path+"': "+e); return false; }
  logInfo("script",std::string(playing_?"reloaded ":"loaded ")+path+": "+std::to_string(scripts_->classes().size())+" script class(es)"); w_.touch(); return true; }
script::BuildResult Editor::buildScripts(){
  scriptProject_.setRoot(project_.root()); lastBuild_=scriptProject_.build(); const auto& b=lastBuild_;
  for(auto& d:b.diagnostics){ std::string m=d.file+"("+std::to_string(d.line)+","+std::to_string(d.column)+"): "+d.code+": "+d.message; if(d.severity=="error") logError("script",m); else logWarn("script",m); }
  if(!b.ran) logError("script","build not run: "+b.error); else if(b.ok) logInfo("script","build succeeded"+std::string(b.warnings?" with "+std::to_string(b.warnings)+" warning(s)":"")); else logError("script","build failed: "+std::to_string(b.errors)+" error(s)"+(b.error.empty()?"":" - "+b.error));
  lastScan_=scriptProject_.scan(); w_.touch(); return b; }
bool Editor::buildAndReloadScripts(std::string* err){
  script::BuildResult b=buildScripts(); if(!b.ok){ if(err) *err=!b.diagnostics.empty()?b.diagnostics[0].file+"("+std::to_string(b.diagnostics[0].line)+"): "+b.diagnostics[0].message:b.error; return false; }
  return loadScriptAssembly(scriptProject_.outputAssembly(),err); }
std::string Editor::createScript(const std::string& name,std::string* err){
  if(!project_.isOpen()){ if(err)*err="open a project first"; return ""; }
  scriptProject_.setRoot(project_.root()); std::string e; std::string rel=scriptProject_.createScript(name,&e); if(rel.empty()){ if(err)*err=e; logError("script",e); return ""; }
  lastScan_=scriptProject_.scan(); logInfo("script","created "+rel); w_.touch(); return rel; }

static const ScriptClassInfo* classOf(ScriptSystem* s,const std::string& c){ return s?s->findClass(c):nullptr; }
bool Editor::addScript(ObjectId id,const std::string& cls,std::string* err){
  auto fail=[&](const std::string& m){ if(err)*err=m; return false; };
  if(!w_.contains(id)) return fail("unknown object"); if(!guardLocked(id,"Add Script")) return fail("object is locked");
  if(!script::isValidClassName(cls)) return fail("'"+cls+"' is not a valid script class name");
  const ScriptClassInfo* ci=classOf(scripts_.get(),cls); bool inSource=false; for(auto& c:lastScan_.classes) if(c.name==cls) inSource=true;
  if(!ci&&!inSource) return fail("unknown script class '"+cls+"' (not in the loaded assembly nor in Scripts/*.cs)");
  const Object* o=w_.find(id); if(o->scripts&&o->scripts->list.size()>=kMaxScriptsPerObject) return fail("too many scripts on one object");
  Json fields=Json::object(); if(ci) for(auto& f:ci->fields) fields.set(f.name,f.def); else for(auto& c:lastScan_.classes) if(c.name==cls) for(auto& f:c.fields) (void)f;   // source-only classes start empty: defaults come from the code
  beginGroup("Add Script "+cls); touch(id); bool good=true; if(!w_.hasComponent(id,"Scripts")) good=w_.addComponent(id,"Scripts",err);
  if(good){ Json list=w_.getProperty(id,"Scripts","list"); Json e=Json::object(); e.set("class",cls); e.set("enabled",true); e.set("fields",fields); list.push(e); good=w_.setProperty(id,"Scripts","list",list,err); }
  endGroup(); return good; }
bool Editor::removeScript(ObjectId id,int slot,std::string* err){
  auto fail=[&](const std::string& m){ if(err)*err=m; return false; };
  const Object* o=w_.find(id); if(!o||!o->scripts) return fail("the object has no scripts"); if(slot<0||(size_t)slot>=o->scripts->list.size()) return fail("script slot out of range"); if(!guardLocked(id,"Remove Script")) return fail("object is locked");
  beginGroup("Remove Script"); touch(id); Json list=w_.getProperty(id,"Scripts","list"); Json nl=Json::array(); for(size_t i=0;i<list.size();i++) if((int)i!=slot) nl.push(list.at(i));
  bool good=nl.size()==0?w_.removeComponent(id,"Scripts"):w_.setProperty(id,"Scripts","list",nl,err); endGroup(); return good; }
static bool writeEntry(World& w,ObjectId id,int slot,const std::function<void(Json&)>& edit,std::string* err){
  Json list=w.getProperty(id,"Scripts","list"); Json nl=Json::array(); for(size_t i=0;i<list.size();i++){ if((int)i==slot){ Json e=list.at(i); edit(e); nl.push(e); } else nl.push(list.at(i)); } return w.setProperty(id,"Scripts","list",nl,err); }
bool Editor::setScriptEnabled(ObjectId id,int slot,bool on,std::string* err){
  const Object* o=w_.find(id); if(!o||!o->scripts||slot<0||(size_t)slot>=o->scripts->list.size()){ if(err)*err="script slot out of range"; return false; } if(!guardLocked(id,"Edit Script")){ if(err)*err="object is locked"; return false; }
  beginGroup("Enable Script"); touch(id); bool good=writeEntry(w_,id,slot,[&](Json& e){ e.set("enabled",on); },err); endGroup(); return good; }
bool Editor::setScriptField(ObjectId id,int slot,const std::string& field,const Json& v,std::string* err){
  auto fail=[&](const std::string& m){ if(err)*err=m; return false; };
  const Object* o=w_.find(id); if(!o||!o->scripts||slot<0||(size_t)slot>=o->scripts->list.size()) return fail("script slot out of range"); if(!guardLocked(id,"Edit Script")) return fail("object is locked");
  const std::string cls=o->scripts->list[(size_t)slot].cls; if(!classOf(scripts_.get(),cls)) return fail("class '"+cls+"' is not loaded: build the scripts first (fields can only be validated against the compiled class)");
  std::string e; Json nv=scripts_->normalizeField(cls,field,v,&e); if(nv.isNull()&&!e.empty()) return fail(e);
  beginGroup("Edit "+cls+"."+field); touch(id); bool good=writeEntry(w_,id,slot,[&](Json& en){ Json f=en["fields"]; f.set(field,nv); en.set("fields",f); },err); endGroup();
  if(good&&playing_&&scripts_->running()) scripts_->setFieldLive(id,slot,field,nv); return good; }
bool Editor::captureScriptValues(ObjectId id){
  if(!playing_||!scripts_||!scripts_->running()||!scripts_->captureFields(id)) return false; capturedScripts_[id]=w_.getProperty(id,"Scripts","list"); logInfo("script","captured the runtime values of the scripts of #"+std::to_string(id)+" (applied when play stops)"); return true; }
void Editor::applyCapturedScripts(){
  auto cap=std::move(capturedScripts_); capturedScripts_.clear(); if(cap.empty()) return;
  for(auto& kv:cap){ const Object* o=w_.find(kv.first); if(!o||!o->scripts||o->scripts->list.size()!=kv.second.size()) continue; bool same=true; for(size_t i=0;i<kv.second.size();i++) if(o->scripts->list[i].cls!=kv.second.at(i)["class"].asString()) same=false; if(!same) continue;
    beginGroup("Keep captured script values"); touch(kv.first); w_.setProperty(kv.first,"Scripts","list",kv.second); endGroup(); dirty_=true; } }

Json Editor::scriptFieldsJson(const Object& o,int slot){
  Json arr=Json::array(); const ScriptEntry& en=o.scripts->list[(size_t)slot]; const ScriptClassInfo* ci=classOf(scripts_.get(),en.cls); std::set<std::string> declared;
  if(ci) for(auto& f:ci->fields){ declared.insert(f.name); Json j=Json::object(); j.set("name",f.name); j.set("type",f.type); j.set("tooltip",f.tooltip); j.set("default",f.def); j.set("value",en.fields.has(f.name)?en.fields[f.name]:f.def); j.set("overridden",en.fields.has(f.name));
    if(f.hasRange){ j.set("min",f.min); j.set("max",f.max); } if(!f.options.empty()){ Json op=Json::array(); for(auto& x:f.options) op.push(x); j.set("options",op); } arr.push(j); }
  else for(auto& kv:en.fields.members()){ Json j=Json::object(); j.set("name",kv.first); j.set("type","unknown"); j.set("value",kv.second); j.set("overridden",true); arr.push(j); }
  if(ci) for(auto& kv:en.fields.members()) if(!declared.count(kv.first)){ Json j=Json::object(); j.set("name",kv.first); j.set("type","orphan"); j.set("value",kv.second); j.set("note","saved value of a field that no longer exists in the class"); arr.push(j); }
  return arr; }
Json Editor::scriptingJson(){
  Json j=Json::object(); const bool att=scripts_&&scripts_->attached(); j.set("attached",att); j.set("playing",playing_); j.set("running",scripts_&&scripts_->running()); j.set("assembly",att?scripts_->assemblyPath():std::string());
  j.set("buildSupported",script::ScriptProject::buildSupported()); j.set("hasProject",project_.isOpen()); j.set("projectRoot",project_.isOpen()?scriptProject_.scriptsDir():std::string());
  Json classes=Json::array(); if(att) for(auto& c:scripts_->classes()){ Json cj=Json::object(); cj.set("name",c.name); Json fs=Json::array(); for(auto& f:c.fields){ Json x=Json::object(); x.set("name",f.name); x.set("type",f.type); x.set("default",f.def); fs.push(x); } cj.set("fields",fs); classes.push(cj); } j.set("classes",classes);
  Json src=Json::array(); for(auto& c:lastScan_.classes){ Json cj=Json::object(); cj.set("name",c.name); cj.set("file",c.file); cj.set("line",c.line); Json fs=Json::array(); for(auto& f:c.fields){ Json x=Json::object(); x.set("name",f.name); x.set("type",f.type); x.set("csType",f.csType); x.set("initializer",f.initializer); fs.push(x); } cj.set("fields",fs);
    bool compiled=att&&scripts_->findClass(c.name); cj.set("compiled",compiled); src.push(cj); } j.set("sources",src); Json files=Json::array(); for(auto& f:lastScan_.files) files.push(f); j.set("files",files);
  Json b=Json::object(); b.set("ran",lastBuild_.ran); b.set("ok",lastBuild_.ok); b.set("errors",lastBuild_.errors); b.set("warnings",lastBuild_.warnings); b.set("error",lastBuild_.error); b.set("command",lastBuild_.command); Json ds=Json::array();
  for(auto& d:lastBuild_.diagnostics){ Json x=Json::object(); x.set("file",d.file); x.set("line",d.line); x.set("column",d.column); x.set("severity",d.severity); x.set("code",d.code); x.set("message",d.message); ds.push(x); } b.set("diagnostics",ds); j.set("build",b);
  Json objs=Json::array(); for(ObjectId id:sel_){ const Object* o=w_.find(id); if(!o||!o->scripts) continue; Json oj=Json::object(); oj.set("id",(uint64_t)id); oj.set("name",o->name); Json sl=Json::array();
    for(size_t i=0;i<o->scripts->list.size();i++){ const ScriptEntry& en=o->scripts->list[i]; Json s=Json::object(); s.set("slot",(uint64_t)i); s.set("class",en.cls); s.set("enabled",en.enabled); s.set("known",classOf(scripts_.get(),en.cls)!=nullptr); s.set("fields",scriptFieldsJson(*o,(int)i));
      if(scripts_&&scripts_->running()) for(auto& in:scripts_->instances(id)) if(in.slot==(int)i){ s.set("failed",in.failed); s.set("lastError",in.lastError); s.set("started",in.started); } sl.push(s); } oj.set("scripts",sl); objs.push(oj); } j.set("selected",objs);
  Json st=Json::object(); if(scripts_){ const ScriptStats& t=scripts_->stats; st.set("instances",t.instances); st.set("active",t.active); st.set("failed",t.failed); st.set("exceptions",t.exceptions); st.set("managedCalls",t.managedCalls); st.set("hostCalls",t.hostCalls); st.set("updateMs",t.lastUpdateMs); } j.set("stats",st);
  Json is=Json::array(); if(scripts_) for(auto& m:scripts_->issues()) is.push(m); j.set("issues",is); return j; }
}
