// NativeActivity entry. Stage A1: open Vulkan 1.3 on the phone and animate a clear colour so the build is provably alive on the device.
#include <android_native_app_glue.h>
#include <android/log.h>
#include <cmath>
#include <chrono>
#include "VulkanContext.h"
#include "core/Json.h"   // proves the C++ core is linked into the Android library
#define LOGI(...) __android_log_print(ANDROID_LOG_INFO,"Nexus",__VA_ARGS__)
namespace {
struct App { nx::android::VulkanContext vk; bool running=false; };
void onCmd(android_app* a,int32_t cmd){
  App* app=(App*)a->userData;
  switch(cmd){
    case APP_CMD_INIT_WINDOW: if(a->window){ if(app->vk.init(a->window)) app->running=true; else LOGI("Vulkan init failed: %s",app->vk.lastError().c_str()); } break;
    case APP_CMD_TERM_WINDOW: app->running=false; app->vk.shutdown(); break;
    case APP_CMD_WINDOW_RESIZED: case APP_CMD_CONFIG_CHANGED: if(app->vk.ready()) app->vk.recreateSwapchain(); break;
    default: break;
  }
}
}
void android_main(android_app* state){
  App app; state->userData=&app; state->onAppCmd=onCmd;
  const auto t0=std::chrono::steady_clock::now();
  while(!state->destroyRequested){
    int events; android_poll_source* src;
    while(ALooper_pollOnce(app.running?0:-1,nullptr,&events,(void**)&src)>=0){ if(src) src->process(state,src); if(state->destroyRequested) break; }
    if(app.running){
      const float t=std::chrono::duration<float>(std::chrono::steady_clock::now()-t0).count();
      if(!app.vk.drawClear(.1f+.1f*std::sin(t),.2f+.1f*std::sin(t*.7f),.4f+.2f*std::sin(t*.5f))) app.running=false;
    }
  }
  app.vk.shutdown();
}
