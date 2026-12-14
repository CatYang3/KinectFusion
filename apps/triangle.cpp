#include "kinfu/vk/context.h"
#include "kinfu/vk/pipeline.h"
#include "kinfu/vk/swapchain.h"

constexpr int FRAMES_IN_FLIGHT = 2;

struct Frame {
    VkCommandBuffer cmd;
    VkSemaphore imageReady;
    VkFence done;
};

static bool g_resized = false;

static void imageBarrier(VkCommandBuffer cmd, VkImage image, VkImageLayout oldLayout, VkImageLayout newLayout,
                         VkPipelineStageFlags2 srcStage, VkAccessFlags2 srcAccess,
                         VkPipelineStageFlags2 dstStage, VkAccessFlags2 dstAccess) {
    VkImageMemoryBarrier2 barrier{VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER_2};
    barrier.srcStageMask = srcStage;
    barrier.srcAccessMask = srcAccess;
    barrier.dstStageMask = dstStage;
    barrier.dstAccessMask = dstAccess;
    barrier.oldLayout = oldLayout;
    barrier.newLayout = newLayout;
    barrier.image = image;
    barrier.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};

    VkDependencyInfo dep{VK_STRUCTURE_TYPE_DEPENDENCY_INFO};
    dep.imageMemoryBarrierCount = 1;
    dep.pImageMemoryBarriers = &barrier;
    vkCmdPipelineBarrier2(cmd, &dep);
}

static void record(VkCommandBuffer cmd, const Swapchain& sc, uint32_t imageIndex, const Pipeline& pipeline) {
    VkCommandBufferBeginInfo begin{VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO};
    begin.flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT;
    VK_CHECK(vkBeginCommandBuffer(cmd, &begin));

    VkImage image = sc.images[imageIndex];
    imageBarrier(cmd, image, VK_IMAGE_LAYOUT_UNDEFINED, VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL,
                 VK_PIPELINE_STAGE_2_COLOR_ATTACHMENT_OUTPUT_BIT, 0,
                 VK_PIPELINE_STAGE_2_COLOR_ATTACHMENT_OUTPUT_BIT, VK_ACCESS_2_COLOR_ATTACHMENT_WRITE_BIT);

    VkRenderingAttachmentInfo color{VK_STRUCTURE_TYPE_RENDERING_ATTACHMENT_INFO};
    color.imageView = sc.views[imageIndex];
    color.imageLayout = VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL;
    color.loadOp = VK_ATTACHMENT_LOAD_OP_CLEAR;
    color.storeOp = VK_ATTACHMENT_STORE_OP_STORE;
    color.clearValue.color = {{0.05f, 0.05f, 0.08f, 1.0f}};

    VkRenderingInfo rendering{VK_STRUCTURE_TYPE_RENDERING_INFO};
    rendering.renderArea = {{0, 0}, sc.extent};
    rendering.layerCount = 1;
    rendering.colorAttachmentCount = 1;
    rendering.pColorAttachments = &color;
    vkCmdBeginRendering(cmd, &rendering);

    VkViewport viewport{0.0f, 0.0f, float(sc.extent.width), float(sc.extent.height), 0.0f, 1.0f};
    VkRect2D scissor{{0, 0}, sc.extent};
    vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, pipeline.handle);
    vkCmdSetViewport(cmd, 0, 1, &viewport);
    vkCmdSetScissor(cmd, 0, 1, &scissor);
    vkCmdDraw(cmd, 3, 1, 0, 0);

    vkCmdEndRendering(cmd);

    imageBarrier(cmd, image, VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL, VK_IMAGE_LAYOUT_PRESENT_SRC_KHR,
                 VK_PIPELINE_STAGE_2_COLOR_ATTACHMENT_OUTPUT_BIT, VK_ACCESS_2_COLOR_ATTACHMENT_WRITE_BIT,
                 VK_PIPELINE_STAGE_2_NONE, 0);

    VK_CHECK(vkEndCommandBuffer(cmd));
}

static void recreateSwapchain(const VkContext& ctx, GLFWwindow* window, Swapchain& sc) {
    // Minimized: wait until the window has a size again.
    int w = 0, h = 0;
    glfwGetFramebufferSize(window, &w, &h);
    while (w == 0 || h == 0) {
        glfwWaitEvents();
        glfwGetFramebufferSize(window, &w, &h);
    }
    vkDeviceWaitIdle(ctx.device);
    destroySwapchain(ctx, sc);
    sc = createSwapchain(ctx, window);
}

int main() {
    VK_CHECK(volkInitialize());
    glfwInitVulkanLoader(vkGetInstanceProcAddr);
    if (!glfwInit()) return 1;

    glfwWindowHint(GLFW_CLIENT_API, GLFW_NO_API);
    GLFWwindow* window = glfwCreateWindow(800, 600, "Triangle", nullptr, nullptr);
    glfwSetFramebufferSizeCallback(window, [](GLFWwindow*, int, int) { g_resized = true; });

    VkContext ctx = createContext(window);
    Swapchain sc = createSwapchain(ctx, window);
    Pipeline pipeline = createTrianglePipeline(ctx.device, sc.format);

    VkCommandPoolCreateInfo poolInfo{VK_STRUCTURE_TYPE_COMMAND_POOL_CREATE_INFO};
    poolInfo.flags = VK_COMMAND_POOL_CREATE_RESET_COMMAND_BUFFER_BIT;
    poolInfo.queueFamilyIndex = ctx.queueFamily;
    VkCommandPool pool;
    VK_CHECK(vkCreateCommandPool(ctx.device, &poolInfo, nullptr, &pool));

    Frame frames[FRAMES_IN_FLIGHT];
    for (Frame& f : frames) {
        VkCommandBufferAllocateInfo allocInfo{VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO};
        allocInfo.commandPool = pool;
        allocInfo.level = VK_COMMAND_BUFFER_LEVEL_PRIMARY;
        allocInfo.commandBufferCount = 1;
        VK_CHECK(vkAllocateCommandBuffers(ctx.device, &allocInfo, &f.cmd));

        VkSemaphoreCreateInfo semInfo{VK_STRUCTURE_TYPE_SEMAPHORE_CREATE_INFO};
        VK_CHECK(vkCreateSemaphore(ctx.device, &semInfo, nullptr, &f.imageReady));

        VkFenceCreateInfo fenceInfo{VK_STRUCTURE_TYPE_FENCE_CREATE_INFO};
        fenceInfo.flags = VK_FENCE_CREATE_SIGNALED_BIT;  // first wait returns immediately
        VK_CHECK(vkCreateFence(ctx.device, &fenceInfo, nullptr, &f.done));
    }

    uint32_t frameIndex = 0;
    while (!glfwWindowShouldClose(window)) {
        glfwPollEvents();
        Frame& f = frames[frameIndex];

        // Wait until the GPU is done with this frame's command buffer.
        VK_CHECK(vkWaitForFences(ctx.device, 1, &f.done, VK_TRUE, UINT64_MAX));

        uint32_t imageIndex;
        VkResult acquired = vkAcquireNextImageKHR(ctx.device, sc.handle, UINT64_MAX, f.imageReady,
                                                  VK_NULL_HANDLE, &imageIndex);
        if (acquired == VK_ERROR_OUT_OF_DATE_KHR) {
            recreateSwapchain(ctx, window, sc);
            continue;
        }
        if (acquired != VK_SUBOPTIMAL_KHR) VK_CHECK(acquired);

        VK_CHECK(vkResetFences(ctx.device, 1, &f.done));
        VK_CHECK(vkResetCommandBuffer(f.cmd, 0));
        record(f.cmd, sc, imageIndex, pipeline);

        VkSemaphoreSubmitInfo waitInfo{VK_STRUCTURE_TYPE_SEMAPHORE_SUBMIT_INFO};
        waitInfo.semaphore = f.imageReady;
        waitInfo.stageMask = VK_PIPELINE_STAGE_2_COLOR_ATTACHMENT_OUTPUT_BIT;
        VkSemaphoreSubmitInfo signalInfo{VK_STRUCTURE_TYPE_SEMAPHORE_SUBMIT_INFO};
        signalInfo.semaphore = sc.renderDone[imageIndex];
        signalInfo.stageMask = VK_PIPELINE_STAGE_2_COLOR_ATTACHMENT_OUTPUT_BIT;
        VkCommandBufferSubmitInfo cmdInfo{VK_STRUCTURE_TYPE_COMMAND_BUFFER_SUBMIT_INFO};
        cmdInfo.commandBuffer = f.cmd;

        VkSubmitInfo2 submit{VK_STRUCTURE_TYPE_SUBMIT_INFO_2};
        submit.waitSemaphoreInfoCount = 1;
        submit.pWaitSemaphoreInfos = &waitInfo;
        submit.commandBufferInfoCount = 1;
        submit.pCommandBufferInfos = &cmdInfo;
        submit.signalSemaphoreInfoCount = 1;
        submit.pSignalSemaphoreInfos = &signalInfo;
        VK_CHECK(vkQueueSubmit2(ctx.queue, 1, &submit, f.done));

        VkPresentInfoKHR present{VK_STRUCTURE_TYPE_PRESENT_INFO_KHR};
        present.waitSemaphoreCount = 1;
        present.pWaitSemaphores = &sc.renderDone[imageIndex];
        present.swapchainCount = 1;
        present.pSwapchains = &sc.handle;
        present.pImageIndices = &imageIndex;
        VkResult presented = vkQueuePresentKHR(ctx.queue, &present);

        if (presented == VK_ERROR_OUT_OF_DATE_KHR || presented == VK_SUBOPTIMAL_KHR || g_resized) {
            g_resized = false;
            recreateSwapchain(ctx, window, sc);
        } else {
            VK_CHECK(presented);
        }

        frameIndex = (frameIndex + 1) % FRAMES_IN_FLIGHT;
    }

    vkDeviceWaitIdle(ctx.device);
    for (Frame& f : frames) {
        vkDestroyFence(ctx.device, f.done, nullptr);
        vkDestroySemaphore(ctx.device, f.imageReady, nullptr);
    }
    vkDestroyCommandPool(ctx.device, pool, nullptr);
    destroyPipeline(ctx.device, pipeline);
    destroySwapchain(ctx, sc);
    destroyContext(ctx);
    glfwDestroyWindow(window);
    glfwTerminate();
    return 0;
}
