#pragma once

#include <volk.h>
#define GLFW_INCLUDE_NONE
#include <GLFW/glfw3.h>

#include <cstdio>
#include <cstdlib>

#define VK_CHECK(call)                                                              \
    do {                                                                            \
        VkResult r_ = (call);                                                       \
        if (r_ != VK_SUCCESS) {                                                     \
            std::fprintf(stderr, "%s failed (%d) at %s:%d\n", #call, r_, __FILE__, __LINE__); \
            std::abort();                                                           \
        }                                                                           \
    } while (0)

struct VkContext {
    VkInstance instance = VK_NULL_HANDLE;
    VkSurfaceKHR surface = VK_NULL_HANDLE;
    VkPhysicalDevice physicalDevice = VK_NULL_HANDLE;
    VkDevice device = VK_NULL_HANDLE;
    VkQueue queue = VK_NULL_HANDLE;  // graphics + present
    uint32_t queueFamily = 0;
};

VkContext createContext(GLFWwindow* window);
void destroyContext(VkContext& ctx);
