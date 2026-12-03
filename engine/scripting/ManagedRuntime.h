#pragma once
// ManagedRuntime (Stage 8): how the engine obtains the NxManagedApi table of a managed (C#) runtime. Three loaders, one result:
//   EntryRuntime    the managed code is linked INTO the process (iOS: .NET NativeAOT static library, or any native module): the entry function is called directly.
//                   This is the only loader that is compatible with iOS rules (no JIT, no dlopen of downloaded code). Verified here with a native module.
//   DynLibRuntime   dlopen("libX.so"/".dylib") + dlsym("nx_managed_entry"). Desktop / editor on Mac; verified on Linux with a native shared library.
//   HostfxrRuntime  hosts CoreCLR through hostfxr (desktop .NET SDK / runtime): initialize_for_runtime_config + load_assembly_and_get_function_pointer. UNVERIFIED:
//                   no .NET installation exists in the development sandbox. Not available on iOS (compiled out).
// Evaluation of the runtime choice for iOS (NativeAOT vs Mono vs CoreCLR): docs/SCRIPTING.md.
#include "ScriptABI.h"
#include <memory>
#include <string>
namespace nx {
class ManagedRuntime {
public:
  virtual ~ManagedRuntime();
  ManagedRuntime(const ManagedRuntime&)=delete; ManagedRuntime& operator=(const ManagedRuntime&)=delete;
  const NxManagedApi& api()const{ return api_; }
  const std::string& description()const{ return desc_; }
  bool shutdownCalled()const{ return shut_; }
  void shutdown();                         // idempotent: calls api().shutdown() once
  // Validates a table returned by an entry point (version, size, every required pointer). Returns an explanation, empty when fine.
  static std::string validate(const NxManagedApi& a);
  // ---- internal (used by the loaders in ManagedRuntime.cpp) ----
  ManagedRuntime()=default;
  NxManagedApi api_{}; std::string desc_; bool shut_=false;
  void* lib_=nullptr;                       // dlopen handle released in the destructor (DynLibRuntime)
};
std::unique_ptr<ManagedRuntime> makeEntryRuntime(NxManagedEntry entry,const NxHostApi& host,std::string* err=nullptr);
std::unique_ptr<ManagedRuntime> makeDynLibRuntime(const std::string& libraryPath,const NxHostApi& host,std::string* err=nullptr);
struct HostfxrConfig {
  std::string hostfxrPath;                  // full path of libhostfxr.so / .dylib (<dotnet root>/host/fxr/<version>/libhostfxr.*)
  std::string runtimeConfigPath;            // Nexus.Engine.runtimeconfig.json
  std::string assemblyPath;                 // Nexus.Engine.dll
  std::string typeName="Nexus.Engine.NativeEntry, Nexus.Engine";   // class with `[UnmanagedCallersOnly] static int Entry(IntPtr host, IntPtr api)`
  std::string methodName="Entry";
};
std::unique_ptr<ManagedRuntime> makeHostfxrRuntime(const HostfxrConfig& cfg,const NxHostApi& host,std::string* err=nullptr);   // always fails on iOS
bool hostfxrSupported();
}
