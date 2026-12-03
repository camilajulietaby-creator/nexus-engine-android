#include "VulkanContext.h"
#include <android/log.h>
#include <algorithm>
#include <cstring>
#define LOGI(...) __android_log_print(ANDROID_LOG_INFO,"Nexus",__VA_ARGS__)
namespace nx::android {
bool VulkanContext::fail(const char* what,VkResult r){ err_=std::string(what)+" failed (VkResult "+std::to_string((int)r)+")"; LOGI("%s",err_.c_str()); return false; }

bool VulkanContext::init(ANativeWindow* window){
  window_=window; VkResult r;
  VkApplicationInfo app{VK_STRUCTURE_TYPE_APPLICATION_INFO}; app.pApplicationName="Nexus Engine"; app.apiVersion=VK_API_VERSION_1_3;
  const char* iext[]={VK_KHR_SURFACE_EXTENSION_NAME,VK_KHR_ANDROID_SURFACE_EXTENSION_NAME};
  VkInstanceCreateInfo ici{VK_STRUCTURE_TYPE_INSTANCE_CREATE_INFO}; ici.pApplicationInfo=&app; ici.enabledExtensionCount=2; ici.ppEnabledExtensionNames=iext;
  if((r=vkCreateInstance(&ici,nullptr,&instance_))!=VK_SUCCESS) return fail("vkCreateInstance (Vulkan 1.3 requested)",r);
  VkAndroidSurfaceCreateInfoKHR sci{VK_STRUCTURE_TYPE_ANDROID_SURFACE_CREATE_INFO_KHR}; sci.window=window;
  if((r=vkCreateAndroidSurfaceKHR(instance_,&sci,nullptr,&surface_))!=VK_SUCCESS) return fail("vkCreateAndroidSurfaceKHR",r);

  uint32_t n=0; vkEnumeratePhysicalDevices(instance_,&n,nullptr); if(!n){ err_="no Vulkan physical device"; return false; }
  std::vector<VkPhysicalDevice> pds(n); vkEnumeratePhysicalDevices(instance_,&n,pds.data());
  for(VkPhysicalDevice pd:pds){
    VkPhysicalDeviceProperties props; vkGetPhysicalDeviceProperties(pd,&props);
    if(props.apiVersion<VK_API_VERSION_1_3) continue;
    uint32_t qn=0; vkGetPhysicalDeviceQueueFamilyProperties(pd,&qn,nullptr); std::vector<VkQueueFamilyProperties> qf(qn); vkGetPhysicalDeviceQueueFamilyProperties(pd,&qn,qf.data());
    for(uint32_t i=0;i<qn;++i){ VkBool32 present=VK_FALSE; vkGetPhysicalDeviceSurfaceSupportKHR(pd,i,surface_,&present);
      if((qf[i].queueFlags&VK_QUEUE_GRAPHICS_BIT)&&present){ phys_=pd; queueFamily_=i; deviceName_=props.deviceName; apiVersion_=props.apiVersion; break; } }
    if(phys_) break;
  }
  if(!phys_){ err_="no GPU with Vulkan 1.3 + graphics/present queue"; return false; }

  VkPhysicalDeviceVulkan13Features f13{VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_VULKAN_1_3_FEATURES};
  VkPhysicalDeviceFeatures2 f2{VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_FEATURES_2}; f2.pNext=&f13; vkGetPhysicalDeviceFeatures2(phys_,&f2);
  if(!f13.dynamicRendering||!f13.synchronization2){ err_="device lacks dynamicRendering / synchronization2"; return false; }
  VkPhysicalDeviceVulkan13Features want{VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_VULKAN_1_3_FEATURES}; want.dynamicRendering=VK_TRUE; want.synchronization2=VK_TRUE;
  float prio=1.f; VkDeviceQueueCreateInfo qci{VK_STRUCTURE_TYPE_DEVICE_QUEUE_CREATE_INFO}; qci.queueFamilyIndex=queueFamily_; qci.queueCount=1; qci.pQueuePriorities=&prio;
  const char* dext[]={VK_KHR_SWAPCHAIN_EXTENSION_NAME};
  VkDeviceCreateInfo dci{VK_STRUCTURE_TYPE_DEVICE_CREATE_INFO}; dci.pNext=&want; dci.queueCreateInfoCount=1; dci.pQueueCreateInfos=&qci; dci.enabledExtensionCount=1; dci.ppEnabledExtensionNames=dext;
  if((r=vkCreateDevice(phys_,&dci,nullptr,&device_))!=VK_SUCCESS) return fail("vkCreateDevice",r);
  vkGetDeviceQueue(device_,queueFamily_,0,&queue_);
  cmdBeginRendering_=(PFN_vkCmdBeginRendering)vkGetDeviceProcAddr(device_,"vkCmdBeginRendering");
  cmdEndRendering_=(PFN_vkCmdEndRendering)vkGetDeviceProcAddr(device_,"vkCmdEndRendering");
  cmdBarrier2_=(PFN_vkCmdPipelineBarrier2)vkGetDeviceProcAddr(device_,"vkCmdPipelineBarrier2");
  if(!cmdBeginRendering_||!cmdEndRendering_||!cmdBarrier2_){ err_="Vulkan 1.3 entry points missing"; return false; }

  VkCommandPoolCreateInfo pci{VK_STRUCTURE_TYPE_COMMAND_POOL_CREATE_INFO}; pci.flags=VK_COMMAND_POOL_CREATE_RESET_COMMAND_BUFFER_BIT; pci.queueFamilyIndex=queueFamily_;
  if((r=vkCreateCommandPool(device_,&pci,nullptr,&pool_))!=VK_SUCCESS) return fail("vkCreateCommandPool",r);
  VkCommandBufferAllocateInfo cai{VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO}; cai.commandPool=pool_; cai.level=VK_COMMAND_BUFFER_LEVEL_PRIMARY; cai.commandBufferCount=1;
  if((r=vkAllocateCommandBuffers(device_,&cai,&cmd_))!=VK_SUCCESS) return fail("vkAllocateCommandBuffers",r);
  VkSemaphoreCreateInfo semi{VK_STRUCTURE_TYPE_SEMAPHORE_CREATE_INFO}; if((r=vkCreateSemaphore(device_,&semi,nullptr,&acquireSem_))!=VK_SUCCESS) return fail("vkCreateSemaphore",r);
  VkFenceCreateInfo fi{VK_STRUCTURE_TYPE_FENCE_CREATE_INFO}; fi.flags=VK_FENCE_CREATE_SIGNALED_BIT; if((r=vkCreateFence(device_,&fi,nullptr,&fence_))!=VK_SUCCESS) return fail("vkCreateFence",r);
  LOGI("Vulkan ready: %s, API %u.%u.%u",deviceName_.c_str(),VK_API_VERSION_MAJOR(apiVersion_),VK_API_VERSION_MINOR(apiVersion_),VK_API_VERSION_PATCH(apiVersion_));
  return recreateSwapchain();
}

void VulkanContext::destroySwapchain(){
  if(!device_) return; vkDeviceWaitIdle(device_);
  for(VkImageView v:views_) vkDestroyImageView(device_,v,nullptr); views_.clear(); images_.clear();
  for(VkSemaphore s:renderSems_) vkDestroySemaphore(device_,s,nullptr); renderSems_.clear();
  if(swapchain_){ vkDestroySwapchainKHR(device_,swapchain_,nullptr); swapchain_=VK_NULL_HANDLE; }
}

bool VulkanContext::recreateSwapchain(){
  VkResult r; vkDeviceWaitIdle(device_);
  VkSurfaceCapabilitiesKHR caps; if((r=vkGetPhysicalDeviceSurfaceCapabilitiesKHR(phys_,surface_,&caps))!=VK_SUCCESS) return fail("surface capabilities",r);
  uint32_t fn=0; vkGetPhysicalDeviceSurfaceFormatsKHR(phys_,surface_,&fn,nullptr); std::vector<VkSurfaceFormatKHR> fmts(fn); vkGetPhysicalDeviceSurfaceFormatsKHR(phys_,surface_,&fn,fmts.data());
  if(fmts.empty()){ err_="surface reports no formats"; return false; }
  VkSurfaceFormatKHR sf=fmts[0]; for(const auto& f:fmts) if(f.format==VK_FORMAT_R8G8B8A8_UNORM||f.format==VK_FORMAT_B8G8R8A8_UNORM){ sf=f; break; }
  VkExtent2D ext=caps.currentExtent;
  if(ext.width==0xFFFFFFFFu){ ext.width=(uint32_t)ANativeWindow_getWidth(window_); ext.height=(uint32_t)ANativeWindow_getHeight(window_); }
  if(ext.width==0||ext.height==0) return true;   // minimised: nothing to do
  uint32_t count=caps.minImageCount+1; if(caps.maxImageCount&&count>caps.maxImageCount) count=caps.maxImageCount;
  VkCompositeAlphaFlagBitsKHR alpha=VK_COMPOSITE_ALPHA_OPAQUE_BIT_KHR;
  if(!(caps.supportedCompositeAlpha&alpha)) for(VkCompositeAlphaFlagBitsKHR a:{VK_COMPOSITE_ALPHA_INHERIT_BIT_KHR,VK_COMPOSITE_ALPHA_PRE_MULTIPLIED_BIT_KHR,VK_COMPOSITE_ALPHA_POST_MULTIPLIED_BIT_KHR}) if(caps.supportedCompositeAlpha&a){ alpha=a; break; }
  VkSwapchainKHR old=swapchain_;
  VkSwapchainCreateInfoKHR sc{VK_STRUCTURE_TYPE_SWAPCHAIN_CREATE_INFO_KHR}; sc.surface=surface_; sc.minImageCount=count; sc.imageFormat=sf.format; sc.imageColorSpace=sf.colorSpace;
  sc.imageExtent=ext; sc.imageArrayLayers=1; sc.imageUsage=VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT; sc.imageSharingMode=VK_SHARING_MODE_EXCLUSIVE;
  sc.preTransform=caps.currentTransform; sc.compositeAlpha=alpha; sc.presentMode=VK_PRESENT_MODE_FIFO_KHR; sc.clipped=VK_TRUE; sc.oldSwapchain=old;
  VkSwapchainKHR created=VK_NULL_HANDLE; r=vkCreateSwapchainKHR(device_,&sc,nullptr,&created);
  for(VkImageView v:views_) vkDestroyImageView(device_,v,nullptr); views_.clear(); images_.clear();
  for(VkSemaphore s:renderSems_) vkDestroySemaphore(device_,s,nullptr); renderSems_.clear();
  if(old) vkDestroySwapchainKHR(device_,old,nullptr);
  swapchain_=created; if(r!=VK_SUCCESS){ swapchain_=VK_NULL_HANDLE; return fail("vkCreateSwapchainKHR",r); }
  format_=sf.format; extent_=ext;
  uint32_t in=0; vkGetSwapchainImagesKHR(device_,swapchain_,&in,nullptr); images_.resize(in); vkGetSwapchainImagesKHR(device_,swapchain_,&in,images_.data());
  for(VkImage img:images_){
    VkImageViewCreateInfo vi{VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO}; vi.image=img; vi.viewType=VK_IMAGE_VIEW_TYPE_2D; vi.format=format_;
    vi.subresourceRange={VK_IMAGE_ASPECT_COLOR_BIT,0,1,0,1}; VkImageView v; if((r=vkCreateImageView(device_,&vi,nullptr,&v))!=VK_SUCCESS) return fail("vkCreateImageView",r); views_.push_back(v);
    VkSemaphoreCreateInfo si{VK_STRUCTURE_TYPE_SEMAPHORE_CREATE_INFO}; VkSemaphore s; if((r=vkCreateSemaphore(device_,&si,nullptr,&s))!=VK_SUCCESS) return fail("vkCreateSemaphore",r); renderSems_.push_back(s);
  }
  LOGI("Swapchain %ux%u, %u images, format %d",ext.width,ext.height,in,(int)format_);
  return true;
}

static void barrier(PFN_vkCmdPipelineBarrier2 fn,VkCommandBuffer cb,VkImage img,VkImageLayout from,VkImageLayout to,VkPipelineStageFlags2 srcStage,VkAccessFlags2 srcAccess,VkPipelineStageFlags2 dstStage,VkAccessFlags2 dstAccess){
  VkImageMemoryBarrier2 b{VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER_2}; b.srcStageMask=srcStage; b.srcAccessMask=srcAccess; b.dstStageMask=dstStage; b.dstAccessMask=dstAccess;
  b.oldLayout=from; b.newLayout=to; b.srcQueueFamilyIndex=VK_QUEUE_FAMILY_IGNORED; b.dstQueueFamilyIndex=VK_QUEUE_FAMILY_IGNORED; b.image=img; b.subresourceRange={VK_IMAGE_ASPECT_COLOR_BIT,0,1,0,1};
  VkDependencyInfo d{VK_STRUCTURE_TYPE_DEPENDENCY_INFO}; d.imageMemoryBarrierCount=1; d.pImageMemoryBarriers=&b; fn(cb,&d);
}

bool VulkanContext::drawClear(float r,float g,float b){
  if(!device_||!swapchain_) return true;
  vkWaitForFences(device_,1,&fence_,VK_TRUE,UINT64_MAX);
  uint32_t idx=0; VkResult res=vkAcquireNextImageKHR(device_,swapchain_,UINT64_MAX,acquireSem_,VK_NULL_HANDLE,&idx);
  if(res==VK_ERROR_OUT_OF_DATE_KHR) return recreateSwapchain();
  if(res!=VK_SUCCESS&&res!=VK_SUBOPTIMAL_KHR) return fail("vkAcquireNextImageKHR",res);
  vkResetFences(device_,1,&fence_); vkResetCommandBuffer(cmd_,0);
  VkCommandBufferBeginInfo bi{VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO}; bi.flags=VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT; vkBeginCommandBuffer(cmd_,&bi);
  barrier(cmdBarrier2_,cmd_,images_[idx],VK_IMAGE_LAYOUT_UNDEFINED,VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL,
          VK_PIPELINE_STAGE_2_COLOR_ATTACHMENT_OUTPUT_BIT,0,VK_PIPELINE_STAGE_2_COLOR_ATTACHMENT_OUTPUT_BIT,VK_ACCESS_2_COLOR_ATTACHMENT_WRITE_BIT);
  VkRenderingAttachmentInfo ca{VK_STRUCTURE_TYPE_RENDERING_ATTACHMENT_INFO}; ca.imageView=views_[idx]; ca.imageLayout=VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL;
  ca.loadOp=VK_ATTACHMENT_LOAD_OP_CLEAR; ca.storeOp=VK_ATTACHMENT_STORE_OP_STORE; ca.clearValue.color={{r,g,b,1.f}};
  VkRenderingInfo ri{VK_STRUCTURE_TYPE_RENDERING_INFO}; ri.renderArea={{0,0},extent_}; ri.layerCount=1; ri.colorAttachmentCount=1; ri.pColorAttachments=&ca;
  cmdBeginRendering_(cmd_,&ri); cmdEndRendering_(cmd_);
  barrier(cmdBarrier2_,cmd_,images_[idx],VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL,VK_IMAGE_LAYOUT_PRESENT_SRC_KHR,
          VK_PIPELINE_STAGE_2_COLOR_ATTACHMENT_OUTPUT_BIT,VK_ACCESS_2_COLOR_ATTACHMENT_WRITE_BIT,VK_PIPELINE_STAGE_2_NONE,0);
  vkEndCommandBuffer(cmd_);
  VkPipelineStageFlags wait=VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT;
  VkSubmitInfo si{VK_STRUCTURE_TYPE_SUBMIT_INFO}; si.waitSemaphoreCount=1; si.pWaitSemaphores=&acquireSem_; si.pWaitDstStageMask=&wait; si.commandBufferCount=1; si.pCommandBuffers=&cmd_;
  si.signalSemaphoreCount=1; si.pSignalSemaphores=&renderSems_[idx];
  if((res=vkQueueSubmit(queue_,1,&si,fence_))!=VK_SUCCESS) return fail("vkQueueSubmit",res);
  VkPresentInfoKHR pi{VK_STRUCTURE_TYPE_PRESENT_INFO_KHR}; pi.waitSemaphoreCount=1; pi.pWaitSemaphores=&renderSems_[idx]; pi.swapchainCount=1; pi.pSwapchains=&swapchain_; pi.pImageIndices=&idx;
  res=vkQueuePresentKHR(queue_,&pi);
  if(res==VK_ERROR_OUT_OF_DATE_KHR||res==VK_SUBOPTIMAL_KHR) return recreateSwapchain();
  if(res!=VK_SUCCESS) return fail("vkQueuePresentKHR",res);
  return true;
}

void VulkanContext::shutdown(){
  if(device_){ vkDeviceWaitIdle(device_); destroySwapchain();
    if(fence_) vkDestroyFence(device_,fence_,nullptr); if(acquireSem_) vkDestroySemaphore(device_,acquireSem_,nullptr);
    if(pool_) vkDestroyCommandPool(device_,pool_,nullptr); vkDestroyDevice(device_,nullptr); }
  if(instance_){ if(surface_) vkDestroySurfaceKHR(instance_,surface_,nullptr); vkDestroyInstance(instance_,nullptr); }
  fence_=VK_NULL_HANDLE; acquireSem_=VK_NULL_HANDLE; pool_=VK_NULL_HANDLE; cmd_=VK_NULL_HANDLE; device_=VK_NULL_HANDLE; surface_=VK_NULL_HANDLE; instance_=VK_NULL_HANDLE; phys_=VK_NULL_HANDLE;
}
}
