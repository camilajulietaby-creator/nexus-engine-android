# Nexus Engine — Android (Vulkan 1.3)
Android port of Nexus Engine (C++17 core shared with the iOS repo). Target device used for bring-up: Motorola moto g04 (Mali-G57, Vulkan 1.3, `dynamicRendering` + `synchronization2` available).

Status: stage A1 — NativeActivity + Vulkan 1.3 bring-up (instance, device, swapchain, animated clear colour). The Vulkan RHI backend and the GLSL shaders come next.
Build: GitHub Actions workflow `Android` produces the debug APK artifact (`NexusEngine-debug-apk`); unzip it and install the `.apk`.
