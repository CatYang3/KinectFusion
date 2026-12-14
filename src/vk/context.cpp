#include "kinfu/vk/context.h"

#include <cstring>
#include <vector>

static bool hasLayer(const char* name) {
    uint32_t count = 0;
    vkEnumerateInstanceLayerProperties(&count, nullptr);
    std::vector<VkLayerProperties> layers(count);
    vkEnumerateInstanceLayerProperties(&count, layers.data());
    for (const auto& layer : layers)
        if (std::strcmp(layer.layerName, name) == 0) return true;
    return false;
}

static void createInstance(VkContext& ctx) {
    VkApplicationInfo app{VK_STRUCTURE_TYPE_APPLICATION_INFO};
    app.pApplicationName = "KinectFusion";
    app.apiVersion = VK_API_VERSION_1_3;

    uint32_t extCount = 0;
    const char** exts = glfwGetRequiredInstanceExtensions(&extCount);
    if (!exts) {
        std::fprintf(stderr, "GLFW: Vulkan surfaces not supported\n");
        std::abort();
    }

    // Validation prints its messages to stdout when enabled.
    const char* validation = "VK_LAYER_KHRONOS_validation";
    bool useValidation = hasLayer(validation);

    VkInstanceCreateInfo info{VK_STRUCTURE_TYPE_INSTANCE_CREATE_INFO};
    info.pApplicationInfo = &app;
    info.enabledExtensionCount = extCount;
    info.ppEnabledExtensionNames = exts;
    info.enabledLayerCount = useValidation ? 1 : 0;
    info.ppEnabledLayerNames = &validation;
    VK_CHECK(vkCreateInstance(&info, nullptr, &ctx.instance));
    volkLoadInstance(ctx.instance);
}

// Returns a queue family that can draw and present, or -1.
static int findQueueFamily(VkPhysicalDevice gpu, VkSurfaceKHR surface) {
    uint32_t count = 0;
    vkGetPhysicalDeviceQueueFamilyProperties(gpu, &count, nullptr);
    std::vector<VkQueueFamilyProperties> families(count);
    vkGetPhysicalDeviceQueueFamilyProperties(gpu, &count, families.data());

    for (uint32_t i = 0; i < count; ++i) {
        VkBool32 present = VK_FALSE;
        vkGetPhysicalDeviceSurfaceSupportKHR(gpu, i, surface, &present);
        if ((families[i].queueFlags & VK_QUEUE_GRAPHICS_BIT) && present) return int(i);
    }
    return -1;
}

// Picks a Vulkan 1.3 GPU that can present, preferring a discrete one.
static void pickPhysicalDevice(VkContext& ctx) {
    uint32_t count = 0;
    vkEnumeratePhysicalDevices(ctx.instance, &count, nullptr);
    std::vector<VkPhysicalDevice> gpus(count);
    vkEnumeratePhysicalDevices(ctx.instance, &count, gpus.data());

    int bestScore = -1;
    for (VkPhysicalDevice gpu : gpus) {
        VkPhysicalDeviceProperties props;
        vkGetPhysicalDeviceProperties(gpu, &props);
        int family = findQueueFamily(gpu, ctx.surface);
        if (props.apiVersion < VK_API_VERSION_1_3 || family < 0) continue;

        int score = props.deviceType == VK_PHYSICAL_DEVICE_TYPE_DISCRETE_GPU ? 2 : 1;
        if (score > bestScore) {
            bestScore = score;
            ctx.physicalDevice = gpu;
            ctx.queueFamily = uint32_t(family);
        }
    }
    if (!ctx.physicalDevice) {
        std::fprintf(stderr, "No GPU with Vulkan 1.3 and presentation support\n");
        std::abort();
    }

    VkPhysicalDeviceDriverProperties driver{VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_DRIVER_PROPERTIES};
    VkPhysicalDeviceProperties2 props{VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_PROPERTIES_2, &driver};
    vkGetPhysicalDeviceProperties2(ctx.physicalDevice, &props);
    std::printf("GPU: %s (%s)\n", props.properties.deviceName, driver.driverName);
}

static void createDevice(VkContext& ctx) {
    float priority = 1.0f;
    VkDeviceQueueCreateInfo queueInfo{VK_STRUCTURE_TYPE_DEVICE_QUEUE_CREATE_INFO};
    queueInfo.queueFamilyIndex = ctx.queueFamily;
    queueInfo.queueCount = 1;
    queueInfo.pQueuePriorities = &priority;

    VkPhysicalDeviceVulkan13Features features13{VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_VULKAN_1_3_FEATURES};
    features13.dynamicRendering = VK_TRUE;
    features13.synchronization2 = VK_TRUE;

    const char* exts[] = {VK_KHR_SWAPCHAIN_EXTENSION_NAME};

    VkDeviceCreateInfo info{VK_STRUCTURE_TYPE_DEVICE_CREATE_INFO};
    info.pNext = &features13;
    info.queueCreateInfoCount = 1;
    info.pQueueCreateInfos = &queueInfo;
    info.enabledExtensionCount = 1;
    info.ppEnabledExtensionNames = exts;
    VK_CHECK(vkCreateDevice(ctx.physicalDevice, &info, nullptr, &ctx.device));
    volkLoadDevice(ctx.device);

    vkGetDeviceQueue(ctx.device, ctx.queueFamily, 0, &ctx.queue);
}

VkContext createContext(GLFWwindow* window) {
    VkContext ctx;
    createInstance(ctx);
    VK_CHECK(glfwCreateWindowSurface(ctx.instance, window, nullptr, &ctx.surface));
    pickPhysicalDevice(ctx);
    createDevice(ctx);
    return ctx;
}

void destroyContext(VkContext& ctx) {
    vkDestroyDevice(ctx.device, nullptr);
    vkDestroySurfaceKHR(ctx.instance, ctx.surface, nullptr);
    vkDestroyInstance(ctx.instance, nullptr);
    ctx = {};
}
