# How Vulkan draws a triangle

These notes go through every object you create to get one triangle on screen with Vulkan 1.3, in the order you create them, and then the loop that draws each frame. The aim is to understand the boilerplate before writing it.

## Why there is so much setup

OpenGL keeps a hidden global state and the driver works out the rest. Vulkan makes the application say everything explicitly: which GPU to use, how memory is allocated, which commands run in which order, and when the CPU and GPU wait for each other. The driver does almost nothing on its own. That is why a triangle takes several hundred lines, but most of those lines are written once and reused for everything after it, including the KinectFusion compute shaders.

Nearly every Vulkan object follows the same pattern:

1. Fill in a `Vk...CreateInfo` struct describing what you want.
2. Call `vkCreate...` (or `vkAllocate...`) to get a handle.
3. Destroy it with `vkDestroy...` when you're done, in the reverse order of creation.

Every struct has an `sType` field that must be set to the matching `VK_STRUCTURE_TYPE_...` value, and many have a `pNext` pointer used to chain extension structs.

## Part 1: Setup (done once)

### 1. Load the Vulkan functions (volk)

Vulkan functions live in the loader library (`libvulkan`), which forwards calls to the driver. Instead of linking it, we use volk: `volkInitialize()` finds the loader at runtime, `volkLoadInstance()` loads instance functions after step 2, and `volkLoadDevice()` loads device functions after step 6. Device functions loaded this way call the driver directly, which skips one layer of indirection.

### 2. Instance

`VkInstance` is the connection between the application and the Vulkan loader. When creating it you give:

- the Vulkan version you target (`VK_API_VERSION_1_3`);
- the instance extensions you need, for example `VK_KHR_surface` plus the platform surface extension (`VK_EXT_metal_surface` on macOS, `VK_KHR_win32_surface` on Windows). GLFW lists the ones it needs with `glfwGetRequiredInstanceExtensions`;
- the layers to enable, in particular `VK_LAYER_KHRONOS_validation` in debug builds.

Layers sit between the application and the driver and intercept calls. The validation layer checks every call against the specification and reports mistakes. Vulkan itself does no error checking, so without validation a wrong call often just crashes or draws nothing.

### 3. Debug messenger

`VkDebugUtilsMessengerEXT` (from `VK_EXT_debug_utils`) is a callback that receives the validation layer's messages so you can print them. Set it up right after the instance. Most of the time you spend debugging Vulkan starts with reading one of these messages.

### 4. Surface

`VkSurfaceKHR` represents the window you draw into. Vulkan does not create windows; GLFW does, and `glfwCreateWindowSurface` wraps the native window (an NSWindow/CAMetalLayer on macOS, an HWND on Windows) as a surface. This is the only part of the code that is platform-specific, and GLFW hides it.

A compute-only program, such as an offline KinectFusion run that saves images, needs no window and no surface.

### 5. Physical device and queue families

`VkPhysicalDevice` is a GPU and its driver, as reported by `vkEnumeratePhysicalDevices`. You don't create it, you choose one. Check that it:

- supports Vulkan 1.3 and the features you need (`vkGetPhysicalDeviceFeatures2`);
- supports `VK_KHR_swapchain`;
- has the queue families you need.

The GPU executes work submitted to queues. Queues are grouped into families, and each family supports some kinds of work: graphics, compute, transfer, and presenting to a surface (`vkGetPhysicalDeviceSurfaceSupportKHR`). Most desktop GPUs, including Apple's, have one family that does all of these, so you can usually use a single queue.

### 6. Logical device and queues

`VkDevice` is your open session with the chosen GPU. When creating it you list:

- the queues you want from each family;
- the device extensions (`VK_KHR_swapchain`);
- the features you turn on. For Vulkan 1.3 we enable `dynamicRendering` and `synchronization2` through `VkPhysicalDeviceVulkan13Features`.

Afterwards, `vkGetDeviceQueue` gives you the `VkQueue` handles. Almost every later object is created from the device.

### 7. Memory allocator (VMA)

GPU memory comes in types with different properties: fast memory only the GPU can read (device-local), and slower memory the CPU can write to (host-visible). Raw Vulkan only lets you allocate large blocks and choose the type yourself, and there is a low limit on the number of allocations. VMA (Vulkan Memory Allocator) handles this: you ask for a buffer or image with a usage, and it picks the memory type and sub-allocates from larger blocks. Create one `VmaAllocator` after the device.

The triangle needs no buffers if its three vertices are hard-coded in the vertex shader, but you need VMA as soon as there is any real data, like depth maps or the TSDF volume.

### 8. Swapchain

`VkSwapchainKHR` is a queue of images owned by the window system. You draw into one image while the screen shows another, then swap them. When creating it you choose:

- the image format and color space (for example `B8G8R8A8_SRGB`, sRGB nonlinear);
- the present mode: `FIFO` waits for vsync and is always available; `MAILBOX` replaces queued frames without waiting, if supported;
- the extent (the window size in pixels, which can differ from the window size in points on a Retina display);
- the number of images, usually the minimum the surface allows plus one.

The choices allowed are listed by `vkGetPhysicalDeviceSurfaceCapabilitiesKHR`, `vkGetPhysicalDeviceSurfaceFormatsKHR` and `vkGetPhysicalDeviceSurfacePresentModesKHR`. `vkGetSwapchainImagesKHR` then returns the `VkImage`s.

### 9. Image views

A `VkImage` is just memory with a size and format. To use one as a render target or in a shader, you need a `VkImageView`, which says how to interpret it: which format, which mip levels and layers, and whether it's color or depth. Create one view for each swapchain image.

### 10. Shaders

Vulkan does not accept GLSL source. Shaders are compiled ahead of time to SPIR-V, a binary intermediate format, with `glslc` (CMake does this for us). At runtime you load the `.spv` file and wrap it in a `VkShaderModule`.

The triangle needs two shaders:

- the **vertex shader** runs once per vertex and outputs its position in clip space (`gl_Position`). Here it picks one of three hard-coded positions using `gl_VertexIndex` and passes a color along;
- the **fragment shader** runs once per pixel the triangle covers and outputs that pixel's color. The color passed from the vertex shader is interpolated across the triangle.

### 11. Pipeline layout

`VkPipelineLayout` describes the resources the shaders can access from outside: descriptor set layouts (buffers, images, samplers) and push constants (a small block of data sent with each draw, up to 128 bytes guaranteed). The triangle has no outside resources, so its layout is empty. It is still required.

### 12. Graphics pipeline

`VkPipeline` bundles the shaders with all the fixed-function settings into one object that the driver compiles up front. That compilation is the reason Vulkan pipelines are expensive to create and cheap to use. Its parts, in the order the GPU uses them:

| Part | What it decides | Triangle setting |
|---|---|---|
| Vertex input | How vertex data is read from buffers | None, positions are in the shader |
| Input assembly | How vertices form shapes | Triangle list |
| Vertex shader | Per-vertex transform | `triangle.vert` |
| Viewport and scissor | Mapping from clip space to pixels, and what to clip | Set when drawing (dynamic state) |
| Rasterizer | Turns triangles into fragments; culling, fill mode, front face | Fill, no culling |
| Multisampling | Anti-aliasing samples per pixel | 1 sample (off) |
| Fragment shader | Color of each fragment | `triangle.frag` |
| Depth and stencil test | Which fragments are hidden behind others | Off (only one triangle) |
| Color blending | How the new color combines with what's in the image | Off, overwrite |
| Rendering info | Formats of the images it draws into | The swapchain format |

Settings marked as dynamic state (`VkPipelineDynamicStateCreateInfo`) are left out of the pipeline and given at draw time instead. Making viewport and scissor dynamic means the pipeline doesn't need to be rebuilt when the window is resized.

The last row is where Vulkan 1.3 differs from older tutorials. Older code creates a `VkRenderPass` and `VkFramebuffer` objects to describe render targets. With dynamic rendering (core in 1.3) you skip both: the pipeline only needs the target formats (`VkPipelineRenderingCreateInfo`), and the actual images are given when recording commands. We use dynamic rendering.

### 13. Command pool and command buffers

The GPU doesn't execute function calls directly. You record commands into a `VkCommandBuffer` and submit the finished buffer to a queue. Command buffers come from a `VkCommandPool` tied to one queue family. Create the pool with `RESET_COMMAND_BUFFER` so a buffer can be re-recorded every frame.

### 14. Synchronization objects

The CPU and GPU run in parallel, and the GPU runs submitted work out of order unless told otherwise. Vulkan never synchronizes for you. The triangle needs two kinds of objects:

- **Semaphores** order work between GPU operations. One semaphore signals "the swapchain image is ready to draw into" and another signals "rendering is finished, the image can be shown".
- **Fences** let the CPU wait for the GPU. One fence signals "the GPU finished this frame's command buffer", so the CPU knows it can reuse that buffer.

Usually two frames are kept in flight: the CPU records frame N+1 while the GPU draws frame N. Each frame in flight gets its own command buffer, semaphores and fence.

## Part 2: The frame loop

Each frame repeats these steps:

1. **Wait** on this frame's fence (`vkWaitForFences`) so its command buffer is no longer in use, then reset the fence.
2. **Acquire** an image from the swapchain (`vkAcquireNextImageKHR`). It returns the image index right away and signals the image-ready semaphore once the image can be written.
3. **Record** the command buffer:
   1. `vkBeginCommandBuffer`.
   2. Add an image barrier that transitions the swapchain image from `UNDEFINED` to `COLOR_ATTACHMENT_OPTIMAL` layout.
   3. `vkCmdBeginRendering` with the image view as the color attachment, `LOAD_OP_CLEAR` and a clear color.
   4. `vkCmdBindPipeline`, then `vkCmdSetViewport` and `vkCmdSetScissor`.
   5. `vkCmdDraw(cmd, 3, 1, 0, 0)` draws 3 vertices, 1 instance.
   6. `vkCmdEndRendering`.
   7. Add a barrier that transitions the image to `PRESENT_SRC_KHR` layout.
   8. `vkEndCommandBuffer`.
4. **Submit** the command buffer (`vkQueueSubmit2`). It waits on the image-ready semaphore before writing color output, signals the render-finished semaphore when done, and signals the frame's fence.
5. **Present** the image (`vkQueuePresentKHR`). It waits on the render-finished semaphore and hands the image back to the window system.

Image layouts need some explanation. The GPU may store an image differently depending on how it is used, for example compressed for rendering or linear for display. A layout transition is a barrier that changes the arrangement, and also makes sure earlier writes finish before later reads. Forgetting a barrier is the most common Vulkan bug, and the validation layer will usually tell you.

### Window resize

When the window size changes, the swapchain no longer matches the surface. Acquire or present returns `VK_ERROR_OUT_OF_DATE_KHR` or `VK_SUBOPTIMAL_KHR`. Then wait for the device to go idle (`vkDeviceWaitIdle`), destroy the image views and swapchain, and create them again with the new size. Because viewport and scissor are dynamic and we use dynamic rendering, the pipeline stays as it is.

### Shutdown

Call `vkDeviceWaitIdle` first, so nothing is still running. Then destroy everything in reverse order of creation: sync objects, command pool, pipeline, pipeline layout, shader modules, image views, swapchain, VMA allocator, device, surface, debug messenger, instance. The validation layer reports any object left behind.

## What carries over to KinectFusion

KinectFusion mostly runs compute shaders, not draws. Steps 1–7, 13 and 14 stay the same. The differences:

- A compute pipeline has a single stage (the compute shader) instead of the graphics table above, created with `vkCreateComputePipelines`.
- Shaders read and write buffers and images (depth maps, vertex and normal maps, the TSDF volume) through descriptor sets, so the pipeline layout is no longer empty.
- Work is started with `vkCmdDispatch(groupsX, groupsY, groupsZ)` instead of `vkCmdDraw`. For a 640×480 image with 16×16 workgroups, that is 40×30×1 groups.
- Barriers between dispatches make one stage's output visible to the next, for example the bilateral filter's output to the normal computation.
- The swapchain and graphics pipeline are only needed for the live viewer.

## Order of creation (summary)

1. volk → instance → debug messenger → surface
2. Physical device and queue family → logical device and queues → VMA allocator
3. Swapchain → image views
4. Shader modules → pipeline layout → graphics pipeline
5. Command pool → command buffers → semaphores and fences
6. Frame loop: wait, acquire, record, submit, present
7. Shutdown in reverse order

## Further reading

- [Vulkan Tutorial](https://vulkan-tutorial.com) (uses render passes; read alongside the dynamic rendering notes above)
- [vkguide.dev](https://vkguide.dev) (Vulkan 1.3, dynamic rendering, VMA, compute)
- [Khronos Vulkan Guide](https://github.com/KhronosGroup/Vulkan-Guide)
- [Vulkan specification](https://registry.khronos.org/vulkan/specs/latest/html/)
