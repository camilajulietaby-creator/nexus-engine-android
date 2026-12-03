#pragma once
// Vulkan 1.3 bring-up for Android: instance, surface, device (dynamicRendering + synchronization2), swapchain and a per-frame clear.
// This is the base the full RHI backend (nx::rhi::IRenderDevice) will be built on.
#include <vulkan/vulkan.h>
#include <android/native_window.h>
#include <vector>
#include <string>
namespace nx::android {
class VulkanContext {
public:
  bool init(ANativeWindow* window);                 // false: see lastError()
  void shutdown();
  bool drawClear(float r,float g,float b);          // acquire, clear with dynamic rendering, present
  bool recreateSwapchain();
  const std::string& lastError()const{ return err_; }
  const std::string& deviceName()const{ return deviceName_; }
  uint32_t apiVersion()const{ return apiVersion_; }
  bool ready()const{ return device_!=VK_NULL_HANDLE; }
private:
  bool fail(const char* what,VkResult r);
  void destroySwapchain();
  ANativeWindow* window_=nullptr;
  VkInstance instance_=VK_NULL_HANDLE; VkSurfaceKHR surface_=VK_NULL_HANDLE; VkPhysicalDevice phys_=VK_NULL_HANDLE; VkDevice device_=VK_NULL_HANDLE;
  VkQueue queue_=VK_NULL_HANDLE; uint32_t queueFamily_=0;
  VkSwapchainKHR swapchain_=VK_NULL_HANDLE; VkFormat format_=VK_FORMAT_UNDEFINED; VkExtent2D extent_{};
  std::vector<VkImage> images_; std::vector<VkImageView> views_;
  VkCommandPool pool_=VK_NULL_HANDLE; VkCommandBuffer cmd_=VK_NULL_HANDLE;
  VkSemaphore acquireSem_=VK_NULL_HANDLE; std::vector<VkSemaphore> renderSems_; VkFence fence_=VK_NULL_HANDLE;
  PFN_vkCmdBeginRendering cmdBeginRendering_=nullptr; PFN_vkCmdEndRendering cmdEndRendering_=nullptr; PFN_vkCmdPipelineBarrier2 cmdBarrier2_=nullptr;
  std::string err_, deviceName_; uint32_t apiVersion_=0;
};
}
