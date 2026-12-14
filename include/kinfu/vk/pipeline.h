#pragma once

#include "kinfu/vk/context.h"

#include <string>

struct Pipeline {
    VkPipeline handle = VK_NULL_HANDLE;
    VkPipelineLayout layout = VK_NULL_HANDLE;
};

VkShaderModule loadShader(VkDevice device, const std::string& path);
Pipeline createTrianglePipeline(VkDevice device, VkFormat colorFormat);
void destroyPipeline(VkDevice device, Pipeline& p);
