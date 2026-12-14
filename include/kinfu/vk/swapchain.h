#pragma once

#include "kinfu/vk/context.h"

#include <vector>

struct Swapchain {
    VkSwapchainKHR handle = VK_NULL_HANDLE;
    VkFormat format = VK_FORMAT_UNDEFINED;
    VkExtent2D extent{};
    std::vector<VkImage> images;
    std::vector<VkImageView> views;
    // One per image: presentation may still wait on it after the frame's fence signals.
    std::vector<VkSemaphore> renderDone;
};

Swapchain createSwapchain(const VkContext& ctx, GLFWwindow* window);
void destroySwapchain(const VkContext& ctx, Swapchain& sc);
