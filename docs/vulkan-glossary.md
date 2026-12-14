# Vulkan glossary

A reference for the Vulkan terms and functions we use. [vulkan-triangle.md](vulkan-triangle.md) explains the order in which they are used to draw a triangle.

## The big picture

Think of the GPU as a factory that your program sends orders to.

- **Instance:** your program's connection to Vulkan. It's the first thing you create and the last thing you destroy.
- **Physical device:** one GPU in the machine, with its driver. You don't create it, you pick it from a list. On the Mac: "Apple M4 Max, KosmicKrisp".
- **Device** (logical device): your open session with that GPU. Almost everything else (buffers, images, pipelines, command pools) is created from the device. A program usually has exactly one.
- **Queue:** the order slot of the factory. You hand finished command buffers to a queue and the GPU works through them.
- **Surface:** the window, as Vulkan sees it. Vulkan can't draw into a macOS or Windows window directly; the surface wraps the window so Vulkan can talk to it. GLFW creates it.
- **Swapchain:** a small set of images (usually 2–3) that take turns being shown in the window. While the screen shows one image, the GPU draws the next one into another, then they swap. Without a swapchain you would see frames half-drawn.
- **Pipeline:** the recipe for one kind of GPU work. It fixes which shaders run and all the settings around them (how triangles are filled, how colors blend, which image formats are written). You build it once, and then each draw or dispatch just says "use this recipe".
- **Command buffer:** the list of orders. You record commands into it on the CPU ("use this pipeline, draw 3 vertices"), then submit it to a queue. Nothing happens on the GPU until you submit.

## How the building blocks connect

Arrows mean "is created from" or "is used by".

```mermaid
flowchart TD
    Instance --> PhysicalDevice[Physical device<br/>the GPU]
    Instance --> Surface[Surface<br/>the window]
    PhysicalDevice --> Device[Device<br/>your session with the GPU]
    Device --> Queue
    Device --> Swapchain
    Surface --> Swapchain[Swapchain<br/>images shown in the window]
    Swapchain --> Images[Swapchain images + image views]
    Device --> Pipeline[Pipeline<br/>shaders + settings]
    Shaders[Shader modules<br/>SPIR-V] --> Pipeline
    Device --> CommandPool[Command pool]
    CommandPool --> CommandBuffer[Command buffer<br/>recorded GPU orders]
    Pipeline -.used in.-> CommandBuffer
    Images -.drawn into by.-> CommandBuffer
    CommandBuffer -.submitted to.-> Queue
    Queue -.presents image to.-> Swapchain
```

To see this diagram in VS Code, install the "Markdown Preview Mermaid Support" extension. GitHub and GitLab show it without anything extra.

In short, one frame works like this: the **swapchain** gives you an image to draw into; you record a **command buffer** that uses a **pipeline** to draw into that image; you submit it to the **queue**; the queue hands the finished image back to the **swapchain**, which shows it on the **surface** (the window).

## Terms

### Setup

| Term | Meaning |
|---|---|
| Loader | The `libvulkan` library. It finds the installed drivers and forwards your calls to the right one. |
| ICD | Installable client driver, the actual GPU driver (KosmicKrisp, MoltenVK, NVIDIA, …). Each has a JSON manifest the loader reads. |
| Layer | A plug-in between your program and the driver that sees every call. Used for validation, debugging and capture. |
| Validation layer | `VK_LAYER_KHRONOS_validation`. Checks every call against the spec and reports mistakes. Turn it on in debug builds. |
| Extension | An optional feature outside core Vulkan, enabled by name: instance extensions (e.g. `VK_KHR_surface`) or device extensions (e.g. `VK_KHR_swapchain`). |
| Feature | An optional capability of a device (e.g. `dynamicRendering`), turned on when creating the device. |
| Queue family | A group of queues that support the same kinds of work: graphics, compute, transfer, present. |
| volk | Library that loads Vulkan functions at runtime, so we don't link against `libvulkan`. |
| VMA | Vulkan Memory Allocator. Picks memory types and sub-allocates for buffers and images. |

### Resources

| Term | Meaning |
|---|---|
| Buffer (`VkBuffer`) | A block of GPU memory holding arbitrary data: vertices, ICP sums, the TSDF volume. |
| Image (`VkImage`) | GPU memory laid out as a 1D, 2D or 3D grid of pixels with a format, e.g. a depth map. |
| Image view (`VkImageView`) | Describes how to read an image: format, which mip levels and layers. Shaders and rendering use views, not images. |
| Sampler (`VkSampler`) | Settings for reading an image with filtering (linear or nearest) and edge handling. |
| Memory type | Kind of memory: device-local (fast, GPU only) or host-visible (CPU can write it). VMA chooses. |
| Format | How a pixel is stored, e.g. `R32_SFLOAT` (one float), `B8G8R8A8_SRGB` (8-bit color). |
| Image layout | How the GPU arranges an image's memory for a given use (rendering, shader read, presenting). Changed with barriers. |

### Shaders and pipelines

| Term | Meaning |
|---|---|
| SPIR-V | Binary shader format Vulkan accepts. We write GLSL and compile it with `glslc`. |
| Shader module (`VkShaderModule`) | Loaded SPIR-V code, ready to put into a pipeline. |
| Vertex shader | Runs once per vertex and outputs its screen position. |
| Fragment shader | Runs once per covered pixel and outputs its color. |
| Compute shader | General-purpose GPU program, not tied to drawing. Most of KinectFusion uses these. |
| Workgroup | A group of compute shader invocations that run together and can share memory, e.g. 16×16 pixels. |
| Graphics pipeline | Vertex + fragment shaders plus fixed settings (rasterizer, blending, target formats). |
| Compute pipeline | A single compute shader. |
| Pipeline layout | Lists the resources (descriptor set layouts) and push constants a pipeline's shaders use. |
| Descriptor | A pointer to a resource (buffer, image, sampler) that a shader can access. |
| Descriptor set | A group of descriptors bound together, e.g. "input depth map + output normal map". |
| Descriptor set layout | The template of a descriptor set: which bindings, what type each one is. |
| Descriptor pool | Where descriptor sets are allocated from. |
| Push constants | Small data (≥128 bytes) sent directly with a command, e.g. the camera intrinsics or current pose. |
| Dynamic state | Pipeline settings given at draw time instead of fixed in the pipeline, e.g. viewport size. |
| Dynamic rendering | Vulkan 1.3 way of rendering without render pass and framebuffer objects. |
| Render pass / framebuffer | Older (pre-1.3) way of describing render targets. Not used here, but common in tutorials. |

### Commands and synchronization

| Term | Meaning |
|---|---|
| Command pool | Allocates command buffers for one queue family. |
| Command buffer | Recorded list of GPU commands, submitted to a queue. |
| Submit | Hand command buffers to a queue so the GPU runs them. |
| Draw | Command that runs the graphics pipeline over some vertices. |
| Dispatch | Command that runs the compute pipeline over a grid of workgroups. |
| Barrier | Command that makes later work wait for earlier work and makes its writes visible. Also changes image layouts. |
| Semaphore | GPU-to-GPU signal, e.g. "image acquired" before rendering, "rendering done" before presenting. |
| Fence | GPU-to-CPU signal, so the CPU can wait until the GPU finishes a submission. |
| Frames in flight | Number of frames the CPU may prepare ahead of the GPU, usually 2. Each needs its own command buffer and sync objects. |
| Acquire / present | Take the next image from the swapchain / give it back to be shown. |

## Important functions

Grouped by step. Every `vkCreate...` has a matching `vkDestroy...`.

### Startup and devices

| Function | What it does |
|---|---|
| `volkInitialize` / `volkLoadInstance` / `volkLoadDevice` | Load Vulkan functions at runtime |
| `vkCreateInstance` | Create the instance |
| `vkCreateDebugUtilsMessengerEXT` | Receive validation messages |
| `glfwCreateWindowSurface` | Create the surface for a GLFW window |
| `vkEnumeratePhysicalDevices` | List available GPUs |
| `vkGetPhysicalDeviceProperties2` | GPU name, driver, limits |
| `vkGetPhysicalDeviceFeatures2` | Optional features the GPU supports |
| `vkGetPhysicalDeviceQueueFamilyProperties` | List queue families and what they support |
| `vkGetPhysicalDeviceSurfaceSupportKHR` | Check whether a queue family can present to the surface |
| `vkCreateDevice` | Create the logical device |
| `vkGetDeviceQueue` | Get a queue handle |
| `vkDeviceWaitIdle` | Wait until the GPU has finished everything (before shutdown or resize) |

### Swapchain

| Function | What it does |
|---|---|
| `vkGetPhysicalDeviceSurfaceCapabilitiesKHR` | Allowed image count and sizes |
| `vkGetPhysicalDeviceSurfaceFormatsKHR` | Allowed formats and color spaces |
| `vkGetPhysicalDeviceSurfacePresentModesKHR` | Allowed present modes (FIFO, mailbox, …) |
| `vkCreateSwapchainKHR` | Create the swapchain |
| `vkGetSwapchainImagesKHR` | Get its images |
| `vkCreateImageView` | Create a view for each image |
| `vkAcquireNextImageKHR` | Get the next image to draw into |
| `vkQueuePresentKHR` | Show a finished image |

### Memory and resources (VMA)

| Function | What it does |
|---|---|
| `vmaCreateAllocator` | Create the allocator after the device |
| `vmaCreateBuffer` / `vmaDestroyBuffer` | Create a buffer with its memory |
| `vmaCreateImage` / `vmaDestroyImage` | Create an image with its memory |
| `vmaMapMemory` / `vmaUnmapMemory` | Get a CPU pointer to host-visible memory |

### Shaders, pipelines, descriptors

| Function | What it does |
|---|---|
| `vkCreateShaderModule` | Load SPIR-V |
| `vkCreateDescriptorSetLayout` | Define what resources a shader uses |
| `vkCreatePipelineLayout` | Combine descriptor set layouts and push constants |
| `vkCreateGraphicsPipelines` | Build a graphics pipeline |
| `vkCreateComputePipelines` | Build a compute pipeline |
| `vkCreateDescriptorPool` / `vkAllocateDescriptorSets` | Allocate descriptor sets |
| `vkUpdateDescriptorSets` | Point descriptors at actual buffers and images |

### Recording and submitting

| Function | What it does |
|---|---|
| `vkCreateCommandPool` / `vkAllocateCommandBuffers` | Get command buffers |
| `vkBeginCommandBuffer` / `vkEndCommandBuffer` | Start / finish recording |
| `vkResetCommandBuffer` | Clear a buffer to record it again |
| `vkCmdPipelineBarrier2` | Barrier and image layout transition |
| `vkCmdBeginRendering` / `vkCmdEndRendering` | Start / end drawing into images (dynamic rendering) |
| `vkCmdBindPipeline` | Choose the pipeline for following commands |
| `vkCmdBindDescriptorSets` | Bind the resources the shaders use |
| `vkCmdPushConstants` | Send push constant data |
| `vkCmdSetViewport` / `vkCmdSetScissor` | Set dynamic viewport and scissor |
| `vkCmdDraw` | Draw vertices |
| `vkCmdDispatch` | Run a compute shader |
| `vkCmdCopyBuffer` / `vkCmdCopyBufferToImage` | Copy data, e.g. uploading a depth frame |
| `vkQueueSubmit2` | Submit command buffers to a queue |

### Synchronization

| Function | What it does |
|---|---|
| `vkCreateSemaphore` | GPU-to-GPU signal |
| `vkCreateFence` | GPU-to-CPU signal |
| `vkWaitForFences` / `vkResetFences` | CPU waits for the GPU / reuse the fence |

## Common naming patterns

- `Vk...` is a type (`VkDevice`), `vk...` a function (`vkCreateDevice`), `VK_...` a constant.
- `vkCmd...` functions only record into a command buffer; they don't run anything yet.
- `...KHR` marks an extension ratified by Khronos, `...EXT` one supported by several vendors.
- `...2` versions (`vkQueueSubmit2`, `vkGetPhysicalDeviceProperties2`) are newer replacements; prefer them.
- Functions that return a list are called twice: once to get the count, once to fill the array.
- Most functions return `VkResult`; anything other than `VK_SUCCESS` should be checked.
