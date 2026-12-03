#include "ManagedRuntime.h"
#include <cstring>
#if defined(__APPLE__)
#include <TargetConditionals.h>
#endif
#if !defined(_WIN32)
#include <dlfcn.h>
#endif
namespace nx {
ManagedRuntime::~ManagedRuntime(){
  shutdown();
#if !defined(_WIN32)
  if(lib_) dlclose(lib_);
#endif
}
void ManagedRuntime::shutdown(){ if(shut_) return; shut_=true; if(api_.shutdown) api_.shutdown(); api_=NxManagedApi{}; }
std::string ManagedRuntime::validate(const NxManagedApi& a){
  if(a.abiVersion!=NX_SCRIPT_ABI_VERSION) return "managed ABI version "+std::to_string(a.abiVersion)+" does not match the engine ("+std::to_string(NX_SCRIPT_ABI_VERSION)+")";
  if(a.structSize<sizeof(NxManagedApi)) return "managed API table is too small ("+std::to_string(a.structSize)+" < "+std::to_string(sizeof(NxManagedApi))+" bytes): built against an older ABI";
  const struct { const void* p; const char* n; } req[]={ {(const void*)a.shutdown,"shutdown"},{(const void*)a.load_assembly,"load_assembly"},{(const void*)a.unload_assembly,"unload_assembly"},{(const void*)a.describe_classes,"describe_classes"},
    {(const void*)a.create_instance,"create_instance"},{(const void*)a.destroy_instance,"destroy_instance"},{(const void*)a.invoke,"invoke"},{(const void*)a.invoke_batch,"invoke_batch"},
    {(const void*)a.collision,"collision"},{(const void*)a.set_fields,"set_fields"},{(const void*)a.get_fields,"get_fields"},{(const void*)a.last_error,"last_error"} };
  for(auto& r:req) if(!r.p) return std::string("managed API table has a null function: ")+r.n; return {}; }
static std::unique_ptr<ManagedRuntime> fromEntry(NxManagedEntry entry,const NxHostApi& host,const std::string& desc,std::string* err,void* lib){
  auto fail=[&](const std::string& m)->std::unique_ptr<ManagedRuntime>{ if(err)*err=m; return nullptr; };
  if(!entry) return fail("no managed entry point");
  if(host.abiVersion!=NX_SCRIPT_ABI_VERSION||host.structSize<sizeof(NxHostApi)) return fail("host API table is not initialised");
  std::unique_ptr<ManagedRuntime> r(new ManagedRuntime()); r->lib_=lib; r->desc_=desc; r->api_=NxManagedApi{};
  r->api_.abiVersion=NX_SCRIPT_ABI_VERSION; r->api_.structSize=(uint32_t)sizeof(NxManagedApi);                      // the entry may only fill what it knows
  int ok=entry(&host,&r->api_); if(!ok){ r->lib_=nullptr; r->api_=NxManagedApi{}; r->shut_=true; return fail(desc+": the entry point reported failure"); }
  std::string v=ManagedRuntime::validate(r->api_); if(!v.empty()){ r->lib_=nullptr; r->api_=NxManagedApi{}; r->shut_=true; return fail(desc+": "+v); }
  return r; }
std::unique_ptr<ManagedRuntime> makeEntryRuntime(NxManagedEntry entry,const NxHostApi& host,std::string* err){ return fromEntry(entry,host,"linked entry point",err,nullptr); }
std::unique_ptr<ManagedRuntime> makeDynLibRuntime(const std::string& path,const NxHostApi& host,std::string* err){
#if defined(_WIN32) || (defined(TARGET_OS_IPHONE)&&TARGET_OS_IPHONE)
  (void)path;(void)host; if(err)*err="loading managed libraries dynamically is not supported on this platform (iOS: link the NativeAOT library and use makeEntryRuntime)"; return nullptr;
#else
  void* h=dlopen(path.c_str(),RTLD_NOW|RTLD_LOCAL); if(!h){ if(err){ const char* e=dlerror(); *err="dlopen failed: "+std::string(e?e:path); } return nullptr; }
  void* sym=dlsym(h,NX_MANAGED_ENTRY_SYMBOL); if(!sym){ dlclose(h); if(err)*err=path+" does not export "+NX_MANAGED_ENTRY_SYMBOL; return nullptr; }
  std::string e2; auto r=fromEntry(reinterpret_cast<NxManagedEntry>(sym),host,"library "+path,&e2,h); if(!r){ dlclose(h); if(err)*err=e2; } return r;
#endif
}
// ---- CoreCLR through hostfxr (desktop only, UNVERIFIED) ----
#if defined(_WIN32) || (defined(TARGET_OS_IPHONE)&&TARGET_OS_IPHONE)
bool hostfxrSupported(){ return false; }
std::unique_ptr<ManagedRuntime> makeHostfxrRuntime(const HostfxrConfig&,const NxHostApi&,std::string* err){ if(err)*err="hosting CoreCLR is not available on this platform"; return nullptr; }
#else
bool hostfxrSupported(){ return true; }
namespace {
typedef void* hostfxr_handle;
typedef int32_t (*init_fn)(const char* runtime_config_path,const void* parameters,hostfxr_handle* handle);
typedef int32_t (*get_delegate_fn)(hostfxr_handle,int32_t type,void** delegate);
typedef int32_t (*close_fn)(hostfxr_handle);
typedef int32_t (*load_assembly_fn)(const char* assembly_path,const char* type_name,const char* method_name,const char* delegate_type_name,void* reserved,void** delegate);
constexpr int32_t hdt_load_assembly_and_get_function_pointer=5;                       // hostfxr_delegate_type
}
std::unique_ptr<ManagedRuntime> makeHostfxrRuntime(const HostfxrConfig& c,const NxHostApi& host,std::string* err){
  auto fail=[&](const std::string& m)->std::unique_ptr<ManagedRuntime>{ if(err)*err=m; return nullptr; };
  void* lib=dlopen(c.hostfxrPath.c_str(),RTLD_NOW|RTLD_LOCAL); if(!lib){ const char* e=dlerror(); return fail("cannot load hostfxr '"+c.hostfxrPath+"': "+(e?e:"?")+" (is the .NET runtime installed?)"); }
  auto init=(init_fn)dlsym(lib,"hostfxr_initialize_for_runtime_config"); auto getd=(get_delegate_fn)dlsym(lib,"hostfxr_get_runtime_delegate"); auto cls=(close_fn)dlsym(lib,"hostfxr_close");
  if(!init||!getd||!cls){ dlclose(lib); return fail("hostfxr does not export the expected functions"); }
  hostfxr_handle ctx=nullptr; int32_t rc=init(c.runtimeConfigPath.c_str(),nullptr,&ctx);
  if(rc<0||!ctx){ if(ctx) cls(ctx); dlclose(lib); return fail("hostfxr_initialize_for_runtime_config failed (code "+std::to_string(rc)+") for "+c.runtimeConfigPath); }
  void* d=nullptr; rc=getd(ctx,hdt_load_assembly_and_get_function_pointer,&d);
  if(rc<0||!d){ cls(ctx); dlclose(lib); return fail("hostfxr_get_runtime_delegate failed (code "+std::to_string(rc)+")"); }
  void* entry=nullptr; const char* UNMANAGEDCALLERSONLY=(const char*)(intptr_t)-1;
  rc=((load_assembly_fn)d)(c.assemblyPath.c_str(),c.typeName.c_str(),c.methodName.c_str(),UNMANAGEDCALLERSONLY,nullptr,&entry);
  if(rc<0||!entry){ cls(ctx); dlclose(lib); return fail("cannot find "+c.typeName+"::"+c.methodName+" in "+c.assemblyPath+" (code "+std::to_string(rc)+")"); }
  std::string e2; auto r=fromEntry(reinterpret_cast<NxManagedEntry>(entry),host,"CoreCLR via hostfxr ("+c.assemblyPath+")",&e2,lib);
  if(!r){ cls(ctx); dlclose(lib); if(err)*err=e2; return nullptr; }
  r->lib_=nullptr;                          // CoreCLR cannot be unloaded: hostfxr stays loaded for the life of the process
  cls(ctx); return r; }
#endif
}
