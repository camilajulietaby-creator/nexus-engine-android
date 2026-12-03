#include "ScriptProject.h"
#include <algorithm>
#include <cctype>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <set>
#include <sstream>
#if defined(__APPLE__)
#include <TargetConditionals.h>
#endif
#if !defined(_WIN32) && !(defined(TARGET_OS_IPHONE)&&TARGET_OS_IPHONE)
#define NX_CAN_SPAWN 1
#endif
#ifdef NX_CAN_SPAWN
#include <sys/wait.h>
#endif
namespace fs=std::filesystem;
namespace nx::script {
static const std::set<std::string> kKeywords={"abstract","as","base","bool","break","byte","case","catch","char","checked","class","const","continue","decimal","default","delegate","do","double","else","enum","event","explicit","extern","false","finally","fixed","float","for","foreach","goto","if","implicit","in","int","interface","internal","is","lock","long","namespace","new","null","object","operator","out","override","params","private","protected","public","readonly","ref","return","sbyte","sealed","short","sizeof","stackalloc","static","string","struct","switch","this","throw","true","try","typeof","uint","ulong","unchecked","unsafe","ushort","using","virtual","void","volatile","while"};
bool isValidClassName(const std::string& n){
  if(n.empty()||n.size()>64||!(std::isalpha((unsigned char)n[0])||n[0]=='_')||kKeywords.count(n)) return false;
  for(char c:n) if(!(std::isalnum((unsigned char)c)||c=='_')) return false; return true; }

// ---- scanner: strips comments / string contents, then walks brace depth ----
static std::string strip(const std::string& s){
  std::string o; o.reserve(s.size()); size_t i=0, n=s.size();
  while(i<n){ char c=s[i];
    if(c=='/'&&i+1<n&&s[i+1]=='/'){ while(i<n&&s[i]!='\n') i++; continue; }
    if(c=='/'&&i+1<n&&s[i+1]=='*'){ i+=2; while(i+1<n&&!(s[i]=='*'&&s[i+1]=='/')){ if(s[i]=='\n') o+='\n'; i++; } i+=2; continue; }
    if(c=='@'&&i+1<n&&s[i+1]=='"'){ o+="\"\""; i+=2; while(i<n){ if(s[i]=='"'){ if(i+1<n&&s[i+1]=='"'){ i+=2; continue; } break; } if(s[i]=='\n') o+='\n'; i++; } i++; continue; }
    if(c=='"'){ std::string lit; i++; while(i<n&&s[i]!='"'&&s[i]!='\n'){ if(s[i]=='\\'&&i+1<n){ lit+=s[i]; lit+=s[i+1]; i+=2; } else lit+=s[i++]; } i++; for(char& ch:lit){ if(ch==';') ch='\x01'; else if(ch=='{') ch='\x02'; else if(ch=='}') ch='\x03'; else if(ch==',') ch='\x04'; } o+="\""+lit+"\""; continue; }   // keep the literal text (field initialisers) but it can no longer contain braces below
    if(c=='\''){ i++; while(i<n&&s[i]!='\''&&s[i]!='\n'){ if(s[i]=='\\') i++; i++; } i++; o+="' '"; continue; }
    o+=c; i++; }
  return o; }
static std::vector<std::string> words(const std::string& s){ std::vector<std::string> w; std::string cur; for(char c:s){ if(std::isalnum((unsigned char)c)||c=='_'||c=='.'||c=='<'||c=='>'||c=='['||c==']'){ cur+=c; } else { if(!cur.empty()) w.push_back(cur); cur.clear(); } } if(!cur.empty()) w.push_back(cur); return w; }
static std::string trim(const std::string& s){ size_t a=0,b=s.size(); while(a<b&&std::isspace((unsigned char)s[a])) a++; while(b>a&&std::isspace((unsigned char)s[b-1])) b--; return s.substr(a,b-a); }
static std::string mapType(const std::string& t){ if(t=="bool"||t=="int"||t=="float"||t=="string") return t; if(t=="Vector3"||t=="Nexus.Vector3") return "vec3"; if(t=="Color"||t=="Nexus.Color") return "color"; if(t=="GameObject"||t=="Nexus.GameObject") return "object"; return "unsupported"; }
std::vector<SourceClass> scanSource(const std::string& text,const std::string& file){
  std::vector<SourceClass> out; const std::string s=strip(text); const size_t n=s.size(); int depth=0, line=1;
  struct Open { int bodyDepth; size_t idx; }; std::vector<Open> open; std::string stmt; int stmtLine=1; bool inClassHeader=false; std::string header; int headerLine=0;
  for(size_t i=0;i<n;i++){ char c=s[i]; if(c=='\n') line++;
    if(c=='{'){
      std::string h=trim(stmt); auto w=words(h);
      size_t ci=w.size(); for(size_t k=0;k<w.size();k++) if(w[k]=="class"){ ci=k; break; }
      if(ci<w.size()&&ci+1<w.size()){                                   // class declaration
        SourceClass sc; sc.name=w[ci+1]; sc.file=file; sc.line=stmtLine; size_t colon=h.find(':'); if(colon!=std::string::npos){ auto bw=words(h.substr(colon+1)); if(!bw.empty()) sc.baseClass=bw[0]; for(auto& b:bw) if(b=="NexusBehaviour"||b=="Nexus.NexusBehaviour") sc.baseClass=b; }
        size_t lt=sc.name.find('<'); if(lt!=std::string::npos) sc.name.erase(lt);
        out.push_back(sc); open.push_back({depth+1,out.size()-1}); }
      depth++; stmt.clear(); (void)inClassHeader; (void)header; (void)headerLine; continue; }
    if(c=='}'){ if(!open.empty()&&open.back().bodyDepth==depth) open.pop_back(); depth--; stmt.clear(); continue; }
    if(c==';'){
      if(!open.empty()&&open.back().bodyDepth==depth){                  // a member declaration directly inside a class body
        std::string h=trim(stmt); size_t eq=h.find('='); std::string decl=trim(eq==std::string::npos?h:h.substr(0,eq)); std::string rest0=eq==std::string::npos?"":trim(h.substr(eq+1)); auto w=words(decl);
        bool pub=false, bad=false; for(auto& x:w){ if(x=="public") pub=true; if(x=="static"||x=="const"||x=="readonly"||x=="event"||x=="override"||x=="abstract") bad=true; }
        if(pub&&!bad&&decl.find('(')==std::string::npos&&decl.find('{')==std::string::npos){ std::vector<std::string> rest; for(auto& x:w) if(x!="public"&&x!="new") rest.push_back(x);
          if(rest.size()==2&&(std::isalpha((unsigned char)rest[1][0])||rest[1][0]=='_')){
            auto unmask=[](std::string t){ for(char& ch:t){ if(ch=='\x01') ch=';'; else if(ch=='\x02') ch='{'; else if(ch=='\x03') ch='}'; else if(ch=='\x04') ch=','; } return t; };
            // "public float a = 1f, b, c = 2f;" -> the first initializer ends at the first top-level comma, the rest are more declarators of the same type
            std::vector<std::string> parts; int br=0; bool q=false; std::string cur; for(size_t k=0;k<rest0.size();k++){ char ch=rest0[k]; if(ch=='"') q=!q; if(!q){ if(ch=='('||ch=='['||ch=='<') br++; else if(ch==')'||ch==']'||ch=='>') br--; } if(!q&&br==0&&ch==','){ parts.push_back(cur); cur.clear(); } else cur+=ch; } parts.push_back(cur);
            SourceField f; f.csType=rest[0]; f.type=mapType(rest[0]); f.name=rest[1]; f.initializer=unmask(trim(parts[0])); out[open.back().idx].fields.push_back(f);
            if(eq==std::string::npos){ std::string tail=rest0; (void)tail; }
            for(size_t k=1;k<parts.size();k++){ std::string pn=trim(parts[k]); size_t e2=pn.find('='); std::string nm=trim(e2==std::string::npos?pn:pn.substr(0,e2)); if(!nm.empty()&&(std::isalpha((unsigned char)nm[0])||nm[0]=='_')){ SourceField g=f; g.name=nm; g.initializer=e2==std::string::npos?"":unmask(trim(pn.substr(e2+1))); out[open.back().idx].fields.push_back(g); } } } } }
      stmt.clear(); continue; }
    if(stmt.empty()) stmtLine=line; if(!(stmt.empty()&&std::isspace((unsigned char)c))) stmt+=c; }
  std::vector<SourceClass> res; for(auto& c:out) if(c.baseClass=="NexusBehaviour"||c.baseClass=="Nexus.NexusBehaviour") res.push_back(c); return res; }

// ---- diagnostics ----
std::vector<Diagnostic> parseDiagnostics(const std::string& o){
  std::vector<Diagnostic> v; std::set<std::string> seen; std::istringstream in(o); std::string ln;
  while(std::getline(in,ln)){
    while(!ln.empty()&&(ln.back()=='\r'||ln.back()==' ')) ln.pop_back();
    size_t pe=std::string::npos; for(const char* k:{"): error ","): warning "}){ size_t p=ln.find(k); if(p!=std::string::npos&&(pe==std::string::npos||p<pe)) pe=p; } if(pe==std::string::npos) continue;
    size_t po=ln.rfind('(',pe); if(po==std::string::npos) continue; Diagnostic d; d.file=ln.substr(0,po); std::string pos=ln.substr(po+1,pe-po-1);
    d.line=std::atoi(pos.c_str()); size_t cm=pos.find(','); d.column=cm==std::string::npos?0:std::atoi(pos.c_str()+cm+1);
    size_t sv=pe+3; size_t sp=ln.find(' ',sv); if(sp==std::string::npos) continue; d.severity=ln.substr(sv,sp-sv); size_t colon=ln.find(':',sp); if(colon==std::string::npos) continue;
    d.code=trim(ln.substr(sp+1,colon-sp-1)); d.message=trim(ln.substr(colon+1)); size_t br=d.message.rfind(" ["); if(br!=std::string::npos&&d.message.back()==']') d.message.erase(br);    // " [/path/Game.csproj]"
    if(d.severity!="error"&&d.severity!="warning") continue;
    std::string key=d.file+"|"+std::to_string(d.line)+"|"+std::to_string(d.column)+"|"+d.code+"|"+d.message; if(seen.insert(key).second) v.push_back(d); }
  return v; }

// ---- templates ----
std::string scriptTemplate(const std::string& c){
  return "using Nexus;\n\npublic class "+c+" : NexusBehaviour\n{\n    // Public fields appear in the Inspector (bool, int, float, string, Vector3, Color, GameObject).\n    public float speed = 90f;\n\n"
         "    public override void OnCreate() { }\n    public override void OnStart() { }\n\n    public override void OnUpdate()\n    {\n        // Time.DeltaTime is the frame time in seconds.\n        transform.Rotate(0f, speed * Time.DeltaTime, 0f);\n    }\n\n"
         "    public override void OnFixedUpdate() { }\n    public override void OnDestroy() { }\n}\n"; }
std::string csprojTemplate(const std::string& engine){
  return "<Project Sdk=\"Microsoft.NET.Sdk\">\n  <!-- Generated by NEXUS. Game scripts: build with `dotnet build` (desktop editor, CoreCLR) -->\n  <PropertyGroup>\n    <TargetFramework>net8.0</TargetFramework>\n    <AssemblyName>Game</AssemblyName>\n    <Nullable>disable</Nullable>\n    <ImplicitUsings>disable</ImplicitUsings>\n    <EnableDefaultCompileItems>true</EnableDefaultCompileItems>\n    <TreatWarningsAsErrors>false</TreatWarningsAsErrors>\n  </PropertyGroup>\n  <ItemGroup>\n    <Reference Include=\"Nexus.Engine\"><HintPath>"+engine+"</HintPath><Private>false</Private></Reference>\n  </ItemGroup>\n</Project>\n"; }

// ---- project ----
std::string ScriptProject::scriptsDir()const{ return (fs::path(root_)/"Scripts").string(); }
std::string ScriptProject::csprojPath()const{ return (fs::path(root_)/"Scripts"/"Game.csproj").string(); }
std::string ScriptProject::outputAssembly()const{ return (fs::path(root_)/"Scripts"/"bin"/"Release"/"net8.0"/"Game.dll").string(); }
ScanResult ScriptProject::scan()const{
  ScanResult r; std::error_code ec; fs::path dir=scriptsDir(); if(root_.empty()||!fs::exists(dir,ec)) return r; std::vector<fs::path> files;
  for(auto it=fs::recursive_directory_iterator(dir,ec);!ec&&it!=fs::recursive_directory_iterator();it.increment(ec)){ const auto& p=it->path(); std::string rel=fs::relative(p,dir,ec).generic_string();
    if(rel.rfind("bin/",0)==0||rel.rfind("obj/",0)==0) { if(it->is_directory()) it.disable_recursion_pending(); continue; } if(it->is_regular_file()&&p.extension()==".cs") files.push_back(p); }
  std::sort(files.begin(),files.end());
  for(auto& p:files){ std::string rel="Scripts/"+fs::relative(p,dir,ec).generic_string(); r.files.push_back(rel); std::ifstream f(p,std::ios::binary); std::stringstream ss; ss<<f.rdbuf(); for(auto& c:scanSource(ss.str(),rel)) r.classes.push_back(c); }
  return r; }
bool ScriptProject::ensureProjectFiles(std::string* err){
  std::error_code ec; if(root_.empty()){ if(err)*err="no project folder"; return false; } fs::create_directories(scriptsDir(),ec); if(ec){ if(err)*err="cannot create "+scriptsDir(); return false; }
  if(!fs::exists(csprojPath())){ std::ofstream f(csprojPath(),std::ios::binary); if(!f){ if(err)*err="cannot write "+csprojPath(); return false; } f<<csprojTemplate(engineAssemblyPath); }
  std::string gi=(fs::path(scriptsDir())/".gitignore").string(); if(!fs::exists(gi)){ std::ofstream f(gi,std::ios::binary); f<<"bin/\nobj/\n"; } return true; }
std::string ScriptProject::createScript(const std::string& name,std::string* err){
  auto fail=[&](const std::string& m){ if(err)*err=m; return std::string(); };
  if(!isValidClassName(name)) return fail("'"+name+"' is not a valid C# class name"); std::string e; if(!ensureProjectFiles(&e)) return fail(e);
  fs::path p=fs::path(scriptsDir())/(name+".cs"); if(fs::exists(p)) return fail("Scripts/"+name+".cs already exists");
  for(auto& c:scan().classes) if(c.name==name) return fail("a script class named '"+name+"' already exists ("+c.file+")");
  std::ofstream f(p,std::ios::binary); if(!f) return fail("cannot write "+p.string()); f<<scriptTemplate(name); return "Scripts/"+name+".cs"; }
bool ScriptProject::buildSupported(){
#ifdef NX_CAN_SPAWN
  return true;
#else
  return false;
#endif
}
BuildResult ScriptProject::build()const{
  BuildResult r;
#ifdef NX_CAN_SPAWN
  std::string cmd=buildCommand; if(cmd.empty()){ if(!fs::exists(csprojPath())){ r.error="no Scripts/Game.csproj (create a script first)"; return r; } cmd="dotnet build \""+csprojPath()+"\" -c Release -nologo -clp:NoSummary"; }
  r.command=cmd; FILE* p=popen((cmd+" 2>&1").c_str(),"r"); if(!p){ r.error="cannot start the build command"; return r; } r.ran=true;
  char buf[4096]; while(fgets(buf,sizeof buf,p)){ if(r.output.size()<(1u<<20)) r.output+=buf; } int st=pclose(p); r.exitCode=WIFEXITED(st)?WEXITSTATUS(st):-1;
  r.diagnostics=parseDiagnostics(r.output); for(auto& d:r.diagnostics){ if(d.severity=="error") r.errors++; else r.warnings++; }
  r.ok=r.exitCode==0&&r.errors==0; if(r.exitCode==127||(r.exitCode!=0&&r.output.find("not found")!=std::string::npos&&r.diagnostics.empty())) r.error="the build command could not run ('"+cmd.substr(0,cmd.find(' '))+"' not found?): install the .NET SDK or set buildCommand";
  else if(!r.ok&&r.diagnostics.empty()) r.error="build failed (exit code "+std::to_string(r.exitCode)+"), see the output";
#else
  r.error="building C# is not supported on this platform (iOS cannot spawn processes): build on the desktop and ship the NativeAOT library";
#endif
  return r; }
}
