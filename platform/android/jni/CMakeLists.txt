# libnexus_android.so: NativeActivity entry + Vulkan 1.3 bring-up. The C++ core (nexus_core / nexus_editor) is linked in so the same sources build for Android.
set(NX_APP_GLUE ${ANDROID_NDK}/sources/android/native_app_glue)
add_library(native_app_glue STATIC ${NX_APP_GLUE}/android_native_app_glue.c)
target_include_directories(native_app_glue PUBLIC ${NX_APP_GLUE})
add_library(nexus_android SHARED main.cpp VulkanContext.cpp)
target_include_directories(nexus_android PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
target_compile_definitions(nexus_android PRIVATE VK_USE_PLATFORM_ANDROID_KHR=1)
target_compile_options(nexus_android PRIVATE -Wall -Wextra)
# keep ANativeActivity_onCreate (exported by the glue) from being dropped by the linker
set_target_properties(nexus_android PROPERTIES LINK_FLAGS "-u ANativeActivity_onCreate")
target_link_libraries(nexus_android PRIVATE nexus_editor native_app_glue android log vulkan)
