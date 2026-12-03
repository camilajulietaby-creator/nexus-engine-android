// Shared-library flavour of the native managed test double: exports the same entry symbol a C# NativeAOT / hostfxr module would (nx_managed_entry).
#include "native_managed_module.h"
extern "C" __attribute__((visibility("default"))) int nx_managed_entry(const NxHostApi* host,NxManagedApi* out){ return nativemod::fill(host,out); }
