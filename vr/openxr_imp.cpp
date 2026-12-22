#include "stdafx.h"
#include "openxr_imp.h"
#include "utilities/Logs.h"
#include "utilities/Globals.h"
#include "rendering/renderer.h"
#include "simulation/simulation.h"
#include "vehicle/Train.h"
#include "application/application.h"

#include <glm/gtc/quaternion.hpp>

#include <algorithm>
#include <cmath>
#include <cstring>
#include <format>
#include <ranges>
#include <string_view>

namespace
{

constexpr XrPosef identityPose{{0.f, 0.f, 0.f, 1.f}, {0.f, 0.f, 0.f}};
constexpr XrViewConfigurationType stereo{XR_VIEW_CONFIGURATION_TYPE_PRIMARY_STEREO};

glm::mat4 matrixOf(XrPosef const &Pose)
{
    auto const rotation{glm::mat4_cast(glm::quat{Pose.orientation.w, Pose.orientation.x, Pose.orientation.y, Pose.orientation.z})};
    return glm::translate(glm::mat4{1.f}, glm::vec3{Pose.position.x, Pose.position.y, Pose.position.z}) * rotation;
}

bool tracks(XrSpaceLocationFlags const Flags)
{
    constexpr XrSpaceLocationFlags valid{XR_SPACE_LOCATION_ORIENTATION_VALID_BIT | XR_SPACE_LOCATION_POSITION_VALID_BIT};
    return (Flags & valid) == valid;
}

// the names of a list separated by spaces, ended with a zero, as the runtime gives the extensions of vulkan
std::vector<std::string> extensionNames(std::string Names)
{
    if (auto const end{Names.find('\0')}; end != std::string::npos)
        Names.resize(end);
    std::vector<std::string> result;
    for (auto const name : std::views::split(Names, ' '))
    {
        if (false == std::ranges::empty(name))
            result.emplace_back(std::ranges::begin(name), std::ranges::end(name));
    }
    return result;
}

} // namespace

vr_openxr::vr_openxr()
{
    views.fill(XrView{XR_TYPE_VIEW, nullptr, identityPose, {-0.8f, 0.8f, 0.8f, -0.8f}});
    if (false == createInstance())
        return;
    XrSystemGetInfo info{XR_TYPE_SYSTEM_GET_INFO};
    info.formFactor = XR_FORM_FACTOR_HEAD_MOUNTED_DISPLAY;
    if (auto const result{xrGetSystem(instance, &info, &system)}; XR_FAILED(result))
    {
        system = XR_NULL_SYSTEM_ID;
        ErrorLog(result == XR_ERROR_FORM_FACTOR_UNAVAILABLE ? std::string{"openxr: no headset is connected"} : std::format("openxr: no headset (error {})", static_cast<int>(result)));
        return;
    }
    std::uint32_t count{0};
    std::array<XrViewConfigurationView, 2> sizes{};
    sizes.fill(XrViewConfigurationView{XR_TYPE_VIEW_CONFIGURATION_VIEW});
    if (false == check(xrEnumerateViewConfigurationViews(instance, system, stereo, 2, &count, sizes.data()), "the size of the eyes"))
    {
        system = XR_NULL_SYSTEM_ID;
        return;
    }
    // one size for both, the renderers draw them alike
    targetSize = glm::ivec2{std::max(sizes[0].recommendedImageRectWidth, sizes[1].recommendedImageRectWidth), std::max(sizes[0].recommendedImageRectHeight, sizes[1].recommendedImageRectHeight)};
    if (false == createActions())
        system = XR_NULL_SYSTEM_ID;
}

vr_openxr::~vr_openxr()
{
    // the images, the spaces, the actions and the session go with the instance
    if (instance != XR_NULL_HANDLE)
        xrDestroyInstance(instance);
}

std::unique_ptr<vr_interface> vr_openxr::create_func()
{
    auto backend{std::make_unique<vr_openxr>()};
    if (backend->system == XR_NULL_SYSTEM_ID)
        return nullptr;
    return backend;
}

bool vr_openxr::check(XrResult const Result, char const *What) const
{
    if (XR_SUCCEEDED(Result))
        return true;
    std::array<char, XR_MAX_RESULT_STRING_SIZE> name{};
    if ((instance == XR_NULL_HANDLE) || XR_FAILED(xrResultToString(instance, Result, name.data())))
        name.fill('\0');
    ErrorLog(std::format("openxr: {} failed: {} ({})", What, name.data(), static_cast<int>(Result)));
    return false;
}

template <class Function> Function vr_openxr::load(char const *Name) const
{
    PFN_xrVoidFunction function{nullptr};
    if (false == check(xrGetInstanceProcAddr(instance, Name, &function), Name))
        return nullptr;
    return reinterpret_cast<Function>(function);
}

bool vr_openxr::createInstance()
{
    std::uint32_t count{0};
    if (XR_FAILED(xrEnumerateInstanceExtensionProperties(nullptr, 0, &count, nullptr)))
    {
        ErrorLog("openxr: no runtime is set as the active one on this computer");
        return false;
    }
    std::vector<XrExtensionProperties> available(count, XrExtensionProperties{XR_TYPE_EXTENSION_PROPERTIES});
    if (false == check(xrEnumerateInstanceExtensionProperties(nullptr, count, &count, available.data()), "the list of extensions"))
        return false;

    std::vector<char const *> extensions;
    auto const enable = [&available, &extensions](char const *Name) {
        auto const found{std::ranges::any_of(available, [Name](XrExtensionProperties const &Entry) { return std::string_view{Entry.extensionName} == Name; })};
        if (found)
            extensions.push_back(Name);
        return found;
    };
#ifdef XR_USE_GRAPHICS_API_OPENGL
    openglEnabled = enable(XR_KHR_OPENGL_ENABLE_EXTENSION_NAME);
#endif
#ifdef XR_USE_GRAPHICS_API_VULKAN
    vulkanEnabled = enable(XR_KHR_VULKAN_ENABLE_EXTENSION_NAME);
#endif
    visibilityMask = enable(XR_KHR_VISIBILITY_MASK_EXTENSION_NAME);
    handTracking = enable(XR_EXT_HAND_TRACKING_EXTENSION_NAME);

    XrInstanceCreateInfo info{XR_TYPE_INSTANCE_CREATE_INFO};
    std::strcpy(info.applicationInfo.applicationName, "MaSzyna");
    std::strcpy(info.applicationInfo.engineName, "eu07");
    info.applicationInfo.apiVersion = XR_API_VERSION_1_0;
    info.enabledExtensionCount = static_cast<std::uint32_t>(extensions.size());
    info.enabledExtensionNames = extensions.data();
    if (false == check(xrCreateInstance(&info, &instance), "the connection to the runtime"))
    {
        instance = XR_NULL_HANDLE;
        return false;
    }
    if (XrInstanceProperties properties{XR_TYPE_INSTANCE_PROPERTIES}; XR_SUCCEEDED(xrGetInstanceProperties(instance, &properties)))
    {
        WriteLog(std::format("openxr: runtime {} {}.{}.{}", properties.runtimeName, XR_VERSION_MAJOR(properties.runtimeVersion), XR_VERSION_MINOR(properties.runtimeVersion),
                             XR_VERSION_PATCH(properties.runtimeVersion)));
    }
    return true;
}

void vr_openxr::suggestBindings(char const *Profile, std::vector<std::pair<XrAction, char const *>> const &Bindings) const
{
    std::vector<XrActionSuggestedBinding> suggested;
    for (auto const &[action, path] : Bindings)
    {
        auto &binding{suggested.emplace_back()};
        binding.action = action;
        xrStringToPath(instance, path, &binding.binding);
    }
    XrInteractionProfileSuggestedBinding info{XR_TYPE_INTERACTION_PROFILE_SUGGESTED_BINDING};
    xrStringToPath(instance, Profile, &info.interactionProfile);
    info.countSuggestedBindings = static_cast<std::uint32_t>(suggested.size());
    info.suggestedBindings = suggested.data();
    check(xrSuggestInteractionProfileBindings(instance, &info), Profile);
}

bool vr_openxr::createActions()
{
    xrStringToPath(instance, "/user/hand/left", &controllers[0].hand);
    xrStringToPath(instance, "/user/hand/right", &controllers[1].hand);
    std::array const hands{controllers[0].hand, controllers[1].hand};

    XrActionSetCreateInfo setinfo{XR_TYPE_ACTION_SET_CREATE_INFO};
    std::strcpy(setinfo.actionSetName, "main");
    std::strcpy(setinfo.localizedActionSetName, "Main");
    if (false == check(xrCreateActionSet(instance, &setinfo, &actionSet), "the set of actions"))
        return false;

    auto const make = [this, &hands](char const *Name, char const *Description, XrActionType const Type, XrAction &Action) {
        XrActionCreateInfo info{XR_TYPE_ACTION_CREATE_INFO};
        std::strcpy(info.actionName, Name);
        std::strcpy(info.localizedActionName, Description);
        info.actionType = Type;
        info.countSubactionPaths = static_cast<std::uint32_t>(hands.size());
        info.subactionPaths = hands.data();
        return check(xrCreateAction(actionSet, &info, &Action), Name);
    };
    if ((false == make("primary", "Primary action", XR_ACTION_TYPE_BOOLEAN_INPUT, primaryAction)) || (false == make("secondary", "Secondary action", XR_ACTION_TYPE_BOOLEAN_INPUT, secondaryAction)) ||
        (false == make("aim", "Pointer", XR_ACTION_TYPE_POSE_INPUT, aimAction)) || (false == make("grip", "Hand", XR_ACTION_TYPE_POSE_INPUT, gripAction)) ||
        (false == make("squeeze", "Hold a lever", XR_ACTION_TYPE_FLOAT_INPUT, squeezeAction)) || (false == make("trigger", "Close the index finger", XR_ACTION_TYPE_FLOAT_INPUT, triggerAction)) ||
        (false == make("buzz", "Vibration", XR_ACTION_TYPE_VIBRATION_OUTPUT, buzzAction)))
        return false;

    std::pair const leftaim{aimAction, "/user/hand/left/input/aim/pose"};
    std::pair const rightaim{aimAction, "/user/hand/right/input/aim/pose"};
    suggestBindings("/interaction_profiles/khr/simple_controller",
                    {leftaim, rightaim,
                     {gripAction, "/user/hand/left/input/grip/pose"}, {gripAction, "/user/hand/right/input/grip/pose"},
                     {buzzAction, "/user/hand/left/output/haptic"}, {buzzAction, "/user/hand/right/output/haptic"},
                     {primaryAction, "/user/hand/left/input/select/click"}, {primaryAction, "/user/hand/right/input/select/click"},
                     {secondaryAction, "/user/hand/left/input/menu/click"}, {secondaryAction, "/user/hand/right/input/menu/click"}});
    suggestBindings("/interaction_profiles/oculus/touch_controller",
                    {leftaim, rightaim,
                     {gripAction, "/user/hand/left/input/grip/pose"}, {gripAction, "/user/hand/right/input/grip/pose"},
                     {buzzAction, "/user/hand/left/output/haptic"}, {buzzAction, "/user/hand/right/output/haptic"},
                     {squeezeAction, "/user/hand/left/input/squeeze/value"}, {squeezeAction, "/user/hand/right/input/squeeze/value"},
                     {triggerAction, "/user/hand/left/input/trigger/value"}, {triggerAction, "/user/hand/right/input/trigger/value"},
                     {primaryAction, "/user/hand/left/input/trigger/value"}, {primaryAction, "/user/hand/right/input/trigger/value"},
                     {primaryAction, "/user/hand/left/input/x/click"}, {primaryAction, "/user/hand/right/input/a/click"},
                     {secondaryAction, "/user/hand/left/input/y/click"}, {secondaryAction, "/user/hand/right/input/b/click"}});
    suggestBindings("/interaction_profiles/valve/index_controller",
                    {leftaim, rightaim,
                     {gripAction, "/user/hand/left/input/grip/pose"}, {gripAction, "/user/hand/right/input/grip/pose"},
                     {buzzAction, "/user/hand/left/output/haptic"}, {buzzAction, "/user/hand/right/output/haptic"},
                     {squeezeAction, "/user/hand/left/input/squeeze/value"}, {squeezeAction, "/user/hand/right/input/squeeze/value"},
                     {triggerAction, "/user/hand/left/input/trigger/value"}, {triggerAction, "/user/hand/right/input/trigger/value"},
                     {primaryAction, "/user/hand/left/input/trigger/click"}, {primaryAction, "/user/hand/right/input/trigger/click"},
                     {primaryAction, "/user/hand/left/input/a/click"}, {primaryAction, "/user/hand/right/input/a/click"},
                     {secondaryAction, "/user/hand/left/input/b/click"}, {secondaryAction, "/user/hand/right/input/b/click"}});
    suggestBindings("/interaction_profiles/htc/vive_controller",
                    {leftaim, rightaim,
                     {gripAction, "/user/hand/left/input/grip/pose"}, {gripAction, "/user/hand/right/input/grip/pose"},
                     {buzzAction, "/user/hand/left/output/haptic"}, {buzzAction, "/user/hand/right/output/haptic"},
                     {squeezeAction, "/user/hand/left/input/squeeze/click"}, {squeezeAction, "/user/hand/right/input/squeeze/click"},
                     {triggerAction, "/user/hand/left/input/trigger/value"}, {triggerAction, "/user/hand/right/input/trigger/value"},
                     {primaryAction, "/user/hand/left/input/trigger/click"}, {primaryAction, "/user/hand/right/input/trigger/click"},
                     {secondaryAction, "/user/hand/left/input/trackpad/click"}, {secondaryAction, "/user/hand/right/input/trackpad/click"}});
    suggestBindings("/interaction_profiles/microsoft/motion_controller",
                    {leftaim, rightaim,
                     {gripAction, "/user/hand/left/input/grip/pose"}, {gripAction, "/user/hand/right/input/grip/pose"},
                     {buzzAction, "/user/hand/left/output/haptic"}, {buzzAction, "/user/hand/right/output/haptic"},
                     {squeezeAction, "/user/hand/left/input/squeeze/click"}, {squeezeAction, "/user/hand/right/input/squeeze/click"},
                     {triggerAction, "/user/hand/left/input/trigger/value"}, {triggerAction, "/user/hand/right/input/trigger/value"},
                     {primaryAction, "/user/hand/left/input/trigger/value"}, {primaryAction, "/user/hand/right/input/trigger/value"},
                     {secondaryAction, "/user/hand/left/input/trackpad/click"}, {secondaryAction, "/user/hand/right/input/trackpad/click"}});
    return true;
}

bool vr_openxr::StartOpenGL()
{
#ifdef XR_USE_GRAPHICS_API_OPENGL
    if (false == openglEnabled)
    {
        ErrorLog("openxr: the runtime doesn't take the images of opengl, use gfxrenderer vulkan");
        return false;
    }
    // the runtime wants the question asked, whatever the answer
    XrGraphicsRequirementsOpenGLKHR requirements{XR_TYPE_GRAPHICS_REQUIREMENTS_OPENGL_KHR};
    if (auto const ask{load<PFN_xrGetOpenGLGraphicsRequirementsKHR>("xrGetOpenGLGraphicsRequirementsKHR")}; (ask == nullptr) || (false == check(ask(instance, system, &requirements), "the version of opengl")))
        return false;
    XrGraphicsBindingOpenGLWin32KHR binding{XR_TYPE_GRAPHICS_BINDING_OPENGL_WIN32_KHR};
    binding.hDC = wglGetCurrentDC();
    binding.hGLRC = wglGetCurrentContext();
    return startSession(&binding, {GL_SRGB8_ALPHA8});
#else
    ErrorLog("openxr: with opengl only on windows, use gfxrenderer vulkan");
    return false;
#endif
}

std::vector<std::string> vr_openxr::VulkanInstanceExtensions()
{
#ifdef XR_USE_GRAPHICS_API_VULKAN
    if (false == vulkanEnabled)
        return {};
    auto const ask{load<PFN_xrGetVulkanInstanceExtensionsKHR>("xrGetVulkanInstanceExtensionsKHR")};
    std::uint32_t size{0};
    if ((ask == nullptr) || (false == check(ask(instance, system, 0, &size, nullptr), "the extensions of the vulkan instance")))
        return {};
    std::string names(size, '\0');
    check(ask(instance, system, size, &size, names.data()), "the extensions of the vulkan instance");
    return extensionNames(std::move(names));
#else
    return {};
#endif
}

VkPhysicalDevice_T *vr_openxr::VulkanDevice(VkInstance_T *Instance)
{
    VkPhysicalDevice_T *device{nullptr};
#ifdef XR_USE_GRAPHICS_API_VULKAN
    if (false == vulkanEnabled)
        return nullptr;
    if (auto const ask{load<PFN_xrGetVulkanGraphicsDeviceKHR>("xrGetVulkanGraphicsDeviceKHR")}; (ask == nullptr) || (false == check(ask(instance, system, Instance, &device), "the gpu of the headset")))
        return nullptr;
#endif
    return device;
}

std::vector<std::string> vr_openxr::VulkanDeviceExtensions()
{
#ifdef XR_USE_GRAPHICS_API_VULKAN
    if (false == vulkanEnabled)
        return {};
    auto const ask{load<PFN_xrGetVulkanDeviceExtensionsKHR>("xrGetVulkanDeviceExtensionsKHR")};
    std::uint32_t size{0};
    if ((ask == nullptr) || (false == check(ask(instance, system, 0, &size, nullptr), "the extensions of the vulkan device")))
        return {};
    std::string names(size, '\0');
    check(ask(instance, system, size, &size, names.data()), "the extensions of the vulkan device");
    return extensionNames(std::move(names));
#else
    return {};
#endif
}

bool vr_openxr::StartVulkan(vr_vulkan_device const &Device)
{
#ifdef XR_USE_GRAPHICS_API_VULKAN
    if (false == vulkanEnabled)
    {
        ErrorLog("openxr: the runtime doesn't take the images of vulkan, use gfxrenderer default");
        return false;
    }
    XrGraphicsRequirementsVulkanKHR requirements{XR_TYPE_GRAPHICS_REQUIREMENTS_VULKAN_KHR};
    if (auto const ask{load<PFN_xrGetVulkanGraphicsRequirementsKHR>("xrGetVulkanGraphicsRequirementsKHR")}; (ask == nullptr) || (false == check(ask(instance, system, &requirements), "the version of vulkan")))
        return false;
    XrGraphicsBindingVulkanKHR binding{XR_TYPE_GRAPHICS_BINDING_VULKAN_KHR};
    binding.instance = Device.instance;
    binding.physicalDevice = Device.physicalDevice;
    binding.device = Device.device;
    binding.queueFamilyIndex = Device.queueFamily;
    binding.queueIndex = 0;
    usesVulkan = true;
    return startSession(&binding, {VK_FORMAT_R8G8B8A8_SRGB, VK_FORMAT_B8G8R8A8_SRGB});
#else
    return false;
#endif
}

bool vr_openxr::startSession(void const *Binding, std::vector<std::int64_t> const &Formats)
{
    XrSessionCreateInfo info{XR_TYPE_SESSION_CREATE_INFO};
    info.next = Binding;
    info.systemId = system;
    if (false == check(xrCreateSession(instance, &info, &session), "the session"))
        return false;

    XrSessionActionSetsAttachInfo attach{XR_TYPE_SESSION_ACTION_SETS_ATTACH_INFO};
    attach.countActionSets = 1;
    attach.actionSets = &actionSet;
    check(xrAttachSessionActionSets(session, &attach), "the buttons of the controllers");
    for (auto &controller : controllers)
    {
        XrActionSpaceCreateInfo aim{XR_TYPE_ACTION_SPACE_CREATE_INFO};
        aim.action = aimAction;
        aim.subactionPath = controller.hand;
        aim.poseInActionSpace = identityPose;
        check(xrCreateActionSpace(session, &aim, &controller.aim), "the pointer of a controller");
        aim.action = gripAction;
        check(xrCreateActionSpace(session, &aim, &controller.grip), "the place of a controller");
    }
    createTrackers();

    XrReferenceSpaceCreateInfo space{XR_TYPE_REFERENCE_SPACE_CREATE_INFO};
    space.poseInReferenceSpace = identityPose;
    space.referenceSpaceType = XR_REFERENCE_SPACE_TYPE_LOCAL;
    if (false == check(xrCreateReferenceSpace(session, &space, &world), "the space of the headset"))
        return false;
    space.referenceSpaceType = XR_REFERENCE_SPACE_TYPE_VIEW;
    if (false == check(xrCreateReferenceSpace(session, &space, &head), "the space of the head"))
        return false;

    std::uint32_t count{0};
    if (false == check(xrEnumerateSwapchainFormats(session, 0, &count, nullptr), "the formats of the images"))
        return false;
    std::vector<std::int64_t> available(count);
    if (false == check(xrEnumerateSwapchainFormats(session, count, &count, available.data()), "the formats of the images"))
        return false;
    auto const format{std::ranges::find_first_of(Formats, available)};
    if (format == Formats.end())
    {
        ErrorLog("openxr: the runtime has no images of 8 bits a channel in srgb");
        return false;
    }
    return std::ranges::all_of(eyes, [this, &format](eye_state &Eye) { return createSwapchain(Eye, *format); });
}

bool vr_openxr::createSwapchain(eye_state &Eye, std::int64_t const Format) const
{
    XrSwapchainCreateInfo info{XR_TYPE_SWAPCHAIN_CREATE_INFO};
    info.usageFlags = XR_SWAPCHAIN_USAGE_COLOR_ATTACHMENT_BIT | XR_SWAPCHAIN_USAGE_TRANSFER_DST_BIT;
    info.format = Format;
    info.sampleCount = 1;
    info.width = static_cast<std::uint32_t>(targetSize.x);
    info.height = static_cast<std::uint32_t>(targetSize.y);
    info.faceCount = 1;
    info.arraySize = 1;
    info.mipCount = 1;
    std::uint32_t count{0};
    if ((false == check(xrCreateSwapchain(session, &info, &Eye.swapchain), "the images of an eye")) || (false == check(xrEnumerateSwapchainImages(Eye.swapchain, 0, &count, nullptr), "the images of an eye")))
        return false;
#ifdef XR_USE_GRAPHICS_API_VULKAN
    if (usesVulkan)
    {
        std::vector<XrSwapchainImageVulkanKHR> images(count, XrSwapchainImageVulkanKHR{XR_TYPE_SWAPCHAIN_IMAGE_VULKAN_KHR});
        if (false == check(xrEnumerateSwapchainImages(Eye.swapchain, count, &count, reinterpret_cast<XrSwapchainImageBaseHeader *>(images.data())), "the images of an eye"))
            return false;
        for (auto const &image : images)
            Eye.images.push_back(reinterpret_cast<std::uint64_t>(image.image));
        return true;
    }
#endif
#ifdef XR_USE_GRAPHICS_API_OPENGL
    std::vector<XrSwapchainImageOpenGLKHR> images(count, XrSwapchainImageOpenGLKHR{XR_TYPE_SWAPCHAIN_IMAGE_OPENGL_KHR});
    if (false == check(xrEnumerateSwapchainImages(Eye.swapchain, count, &count, reinterpret_cast<XrSwapchainImageBaseHeader *>(images.data())), "the images of an eye"))
        return false;
    for (auto const &image : images)
        Eye.images.push_back(image.image);
#endif
    return true;
}

glm::ivec2 vr_openxr::get_target_size()
{
    return targetSize;
}

viewport_proj_config vr_openxr::get_proj_config(eye_e const Eye)
{
    auto const &view{views[Eye]};
    // the eye in the axes of the head
    auto const eye{glm::inverse(headPose) * matrixOf(view.pose)};
    auto const left{std::tan(view.fov.angleLeft)};
    auto const right{std::tan(view.fov.angleRight)};
    auto const up{std::tan(view.fov.angleUp)};
    auto const down{std::tan(view.fov.angleDown)};

    viewport_proj_config proj;
    proj.pe = eye * glm::vec4(0.0f, 0.0f, 0.0f, 1.0f);
    proj.pa = eye * glm::vec4(left, down, -1.0f, 1.0f);
    proj.pb = eye * glm::vec4(right, down, -1.0f, 1.0f);
    proj.pc = eye * glm::vec4(left, up, -1.0f, 1.0f);
    return proj;
}

std::unique_ptr<TModel3d> vr_openxr::createHiddenArea(eye_e const Eye) const
{
    auto const ask{load<PFN_xrGetVisibilityMaskKHR>("xrGetVisibilityMaskKHR")};
    if (ask == nullptr)
        return nullptr;
    XrVisibilityMaskKHR mask{XR_TYPE_VISIBILITY_MASK_KHR};
    if ((false == check(ask(session, stereo, Eye, XR_VISIBILITY_MASK_TYPE_HIDDEN_TRIANGLE_MESH_KHR, &mask), "the hidden area of an eye")) || (mask.indexCountOutput == 0))
        return nullptr;
    std::vector<XrVector2f> points(mask.vertexCountOutput);
    std::vector<std::uint32_t> indices(mask.indexCountOutput);
    mask.vertexCapacityInput = mask.vertexCountOutput;
    mask.vertices = points.data();
    mask.indexCapacityInput = mask.indexCountOutput;
    mask.indices = indices.data();
    if (false == check(ask(session, stereo, Eye, XR_VISIBILITY_MASK_TYPE_HIDDEN_TRIANGLE_MESH_KHR, &mask), "the hidden area of an eye"))
        return nullptr;

    // the points are on the plane a metre ahead of the eye, the renderers take them in the image: from 0 to 1, from the left and up
    auto const &fov{views[Eye].fov};
    glm::vec2 const low{std::tan(fov.angleLeft), std::tan(fov.angleDown)};
    glm::vec2 const high{std::tan(fov.angleRight), std::tan(fov.angleUp)};
    gfx::vertex_array vertices;
    vertices.reserve(indices.size());
    for (auto const index : indices)
        vertices.emplace_back(glm::vec3{(glm::vec2{points[index].x, points[index].y} - low) / (high - low), 0.0f}, glm::vec3{0.0f}, glm::vec2{0.0f});

    auto model{std::make_unique<TModel3d>()};
    model->AppendChildFromGeometry("__root", "none", vertices, gfx::index_array());
    model->Init();
    return model;
}

TModel3d *vr_openxr::get_hiddenarea_mesh(eye_e const Eye)
{
    auto &eye{eyes[Eye]};
    // made once the headset told how wide the eyes see
    if (visibilityMask && viewsLocated && (false == eye.hiddenAreaMade))
    {
        eye.hiddenAreaMade = true;
        eye.hiddenArea = createHiddenArea(Eye);
    }
    return eye.hiddenArea.get();
}

void vr_openxr::changeState(XrSessionState const State)
{
    switch (State)
    {
    case XR_SESSION_STATE_READY:
    {
        XrSessionBeginInfo info{XR_TYPE_SESSION_BEGIN_INFO};
        info.primaryViewConfigurationType = stereo;
        running = check(xrBeginSession(session, &info), "the start of the session");
        break;
    }
    case XR_SESSION_STATE_STOPPING:
        running = false;
        check(xrEndSession(session), "the end of the session");
        break;
    case XR_SESSION_STATE_EXITING:
        running = false;
        Application.queue_quit(true);
        break;
    case XR_SESSION_STATE_LOSS_PENDING:
        running = false;
        ErrorLog("openxr: the connection to the headset was lost, the game goes on in the window");
        break;
    default:
        break;
    }
}

void vr_openxr::pollEvents()
{
    XrEventDataBuffer event{XR_TYPE_EVENT_DATA_BUFFER};
    while (xrPollEvent(instance, &event) == XR_SUCCESS)
    {
        if (event.type == XR_TYPE_EVENT_DATA_SESSION_STATE_CHANGED)
        {
            auto const state{reinterpret_cast<XrEventDataSessionStateChanged const *>(&event)->state};
            WriteLog(std::format("openxr: session state {}", static_cast<int>(state)));
            changeState(state);
        }
        else if (event.type == XR_TYPE_EVENT_DATA_VISIBILITY_MASK_CHANGED_KHR)
        {
            for (auto &eye : eyes)
                eye.hiddenAreaMade = false;
        }
        else if (event.type == XR_TYPE_EVENT_DATA_INSTANCE_LOSS_PENDING)
        {
            changeState(XR_SESSION_STATE_LOSS_PENDING);
        }
        event = XrEventDataBuffer{XR_TYPE_EVENT_DATA_BUFFER};
    }
}

void vr_openxr::locateViews()
{
    XrViewLocateInfo info{XR_TYPE_VIEW_LOCATE_INFO};
    info.viewConfigurationType = stereo;
    info.displayTime = frame.predictedDisplayTime;
    info.space = world;
    XrViewState state{XR_TYPE_VIEW_STATE};
    std::array<XrView, 2> located{};
    located.fill(XrView{XR_TYPE_VIEW});
    std::uint32_t count{0};
    XrSpaceLocation headlocation{XR_TYPE_SPACE_LOCATION};
    constexpr XrViewStateFlags valid{XR_VIEW_STATE_ORIENTATION_VALID_BIT | XR_VIEW_STATE_POSITION_VALID_BIT};
    // without the tracking the views stay where they were
    if (XR_FAILED(xrLocateViews(session, &info, &state, 2, &count, located.data())) || ((state.viewStateFlags & valid) != valid) ||
        XR_FAILED(xrLocateSpace(head, world, frame.predictedDisplayTime, &headlocation)) || (false == tracks(headlocation.locationFlags)))
        return;
    views = located;
    viewsLocated = true;
    headPose = matrixOf(headlocation.pose);
    Global.viewport_move = glm::vec3(headPose[3]);
    Global.viewport_rotate = glm::mat3(headPose);
}

void vr_openxr::updateControllers()
{
    XrActiveActionSet const active{actionSet, XR_NULL_PATH};
    XrActionsSyncInfo sync{XR_TYPE_ACTIONS_SYNC_INFO};
    sync.countActiveActionSets = 1;
    sync.activeActionSets = &active;
    xrSyncActions(session, &sync);

    for (auto &controller : controllers)
    {
        XrSpaceLocation location{XR_TYPE_SPACE_LOCATION};
        controller.tracked = (controller.aim != XR_NULL_HANDLE) && XR_SUCCEEDED(xrLocateSpace(controller.aim, world, frame.predictedDisplayTime, &location)) && tracks(location.locationFlags);
        if (false == controller.tracked)
            continue;
        controller.pose = matrixOf(location.pose);
        if (controller.pointer == nullptr)
        {
            // openxr gives no models of the controllers: only the pointer, seen from both sides
            glm::vec3 const ahead{0.0f, 0.0f, -2.0f};
            gfx::vertex_array vertices;
            // two ribbons across each other, so that one of them is seen from any side
            for (auto const &aside : {glm::vec3{0.0012f, 0.0f, 0.0f}, glm::vec3{0.0f, 0.0012f, 0.0f}})
            {
                for (auto const &point : {aside, -aside, ahead, ahead, -aside, aside})
                    vertices.emplace_back(point, glm::vec3{0.0f, 1.0f, 0.0f}, glm::vec2{0.0f});
            }
            controller.pointer = std::make_unique<TModel3d>();
            controller.pointer->AppendChildFromGeometry("__root", "none", gfx::vertex_array(), gfx::index_array());
            auto *line{controller.pointer->AppendChildFromGeometry("__pointer", "__root", vertices, gfx::index_array())};
            // bright by itself, at night too
            line->f4Diffuse = glm::vec4{0.35f, 0.75f, 1.0f, 1.0f};
            line->f4Emision = line->f4Diffuse;
            line->fLight = 10.0f;
            controller.pointer->Init();
        }
        // the renderers draw it around the head
        controller.pointer->GetSMRoot()->ReplaceMatrix(glm::translate(glm::mat4{1.f}, glm::vec3(controller.pose[3]) - Global.viewport_move) * glm::mat4(glm::mat3(controller.pose)));
    }
}

float vr_openxr::squeezed(XrAction const Action, XrPath const Hand, bool &Active) const
{
    XrActionStateGetInfo info{XR_TYPE_ACTION_STATE_GET_INFO};
    info.action = Action;
    info.subactionPath = Hand;
    XrActionStateFloat state{XR_TYPE_ACTION_STATE_FLOAT};
    Active = XR_SUCCEEDED(xrGetActionStateFloat(session, &info, &state)) && (state.isActive == XR_TRUE);
    return Active ? state.currentState : 0.f;
}

// where the runtime follows the fingers, of a bare hand or of one on a controller
void vr_openxr::createTrackers()
{
    if (false == handTracking)
        return;
    XrSystemHandTrackingPropertiesEXT hands{XR_TYPE_SYSTEM_HAND_TRACKING_PROPERTIES_EXT};
    XrSystemProperties properties{XR_TYPE_SYSTEM_PROPERTIES, &hands};
    auto const create{load<PFN_xrCreateHandTrackerEXT>("xrCreateHandTrackerEXT")};
    locateHandJoints = load<PFN_xrLocateHandJointsEXT>("xrLocateHandJointsEXT");
    if ((create == nullptr) || (locateHandJoints == nullptr) || XR_FAILED(xrGetSystemProperties(instance, system, &properties)) || (hands.supportsHandTracking != XR_TRUE))
    {
        handTracking = false;
        return;
    }
    for (auto &controller : controllers)
    {
        XrHandTrackerCreateInfoEXT info{XR_TYPE_HAND_TRACKER_CREATE_INFO_EXT};
        info.hand = &controller == &controllers.front() ? XR_HAND_LEFT_EXT : XR_HAND_RIGHT_EXT;
        info.handJointSet = XR_HAND_JOINT_SET_DEFAULT_EXT;
        check(create(session, &info, &controller.tracker), "following the fingers");
    }
}

bool vr_openxr::locateJoints(controller const &Controller, hand_joints &Joints) const
{
    if ((false == handTracking) || (Controller.tracker == XR_NULL_HANDLE))
        return false;
    XrHandJointsLocateInfoEXT info{XR_TYPE_HAND_JOINTS_LOCATE_INFO_EXT};
    info.baseSpace = world;
    info.time = frame.predictedDisplayTime;
    static_assert(hand_joint::count == XR_HAND_JOINT_COUNT_EXT);
    std::array<XrHandJointLocationEXT, hand_joint::count> places{};
    XrHandJointLocationsEXT located{XR_TYPE_HAND_JOINT_LOCATIONS_EXT};
    located.jointCount = static_cast<std::uint32_t>(places.size());
    located.jointLocations = places.data();
    if (XR_FAILED(locateHandJoints(Controller.tracker, &info, &located)) || (located.isActive != XR_TRUE) || (false == std::ranges::all_of(places, tracks, &XrHandJointLocationEXT::locationFlags)))
        return false;
    for (std::size_t i = 0; i < places.size(); ++i)
    {
        auto const &position{places[i].pose.position};
        Joints[i] = glm::vec3{position.x, position.y, position.z};
    }
    return true;
}

// the hand on the controller, or the bare one: where it is, how far it's closed, and its joints
void vr_openxr::updateHand(controller &Controller, hand_joints &Joints) const
{
    auto &hand{Controller.held};
    XrSpaceLocation location{XR_TYPE_SPACE_LOCATION};
    auto const holds{(Controller.grip != XR_NULL_HANDLE) && XR_SUCCEEDED(xrLocateSpace(Controller.grip, world, frame.predictedDisplayTime, &location)) && tracks(location.locationFlags)};
    auto const seen{locateJoints(Controller, Joints)};
    hand.tracked = holds || seen;
    Controller.trigger = 0.f;
    if (false == hand.tracked)
        return;

    bool squeezes{false};
    bool triggers{false};
    auto const squeeze{squeezed(squeezeAction, Controller.hand, squeezes)};
    Controller.trigger = squeezed(triggerAction, Controller.hand, triggers);
    hand.closed = (squeezes || (false == seen)) ? squeeze : HandClosed(Joints);
    if (holds)
    {
        hand.pose = matrixOf(location.pose);
    }
    else
    {
        // the axes of a grip, from the joints: the fingers along -y, the thumb at -z
        auto const palm{Joints[hand_joint::palm]};
        auto const up{glm::normalize(Joints[hand_joint::wrist] - Joints[hand_joint::middleFinger + 1])};
        auto const across{Joints[hand_joint::littleFinger + 1] - Joints[hand_joint::indexFinger + 1]};
        auto const back{glm::normalize(across - up * glm::dot(across, up))};
        hand.pose = glm::mat4{glm::mat3{glm::cross(up, back), up, back}};
        // the middle of the closed hand is before the palm
        constexpr float hollow{0.03f};
        auto const inside{(&Controller == &controllers.front() ? 1.f : -1.f) * glm::vec3{hand.pose[0]}};
        hand.pose[3] = glm::vec4{palm + hollow * inside, 1.f};
    }
    if (false == seen)
    {
        Joints = PoseHand(&Controller == &controllers.front(), Controller.trigger, squeeze);
        for (auto &joint : Joints)
            joint = glm::vec3{hand.pose * glm::vec4{joint, 1.f}};
    }
}

void vr_openxr::buzz(controller const &Controller) const
{
    if (Controller.atCab.buzz <= 0.f)
        return;
    XrHapticActionInfo info{XR_TYPE_HAPTIC_ACTION_INFO};
    info.action = buzzAction;
    info.subactionPath = Controller.hand;
    XrHapticVibration vibration{XR_TYPE_HAPTIC_VIBRATION};
    vibration.amplitude = Controller.atCab.buzz;
    vibration.duration = 25'000'000; // ns
    vibration.frequency = XR_FREQUENCY_UNSPECIFIED;
    xrApplyHapticFeedback(session, &info, reinterpret_cast<XrHapticBaseHeader const *>(&vibration));
}

// the hands taken to the levers of the cab, and drawn there
void vr_openxr::updateHands()
{
    std::array<hand_joints, 2> joints{};
    std::array<cab_hands::hand, 2> held;
    for (std::size_t i = 0; i < controllers.size(); ++i)
    {
        updateHand(controllers[i], joints[i]);
        held[i] = controllers[i].held;
    }
    auto const states{cabHands.Update(held)};
    for (std::size_t i = 0; i < controllers.size(); ++i)
    {
        auto &controller{controllers[i]};
        controller.atCab = states[i];
        buzz(controller);
        if (false == controller.held.tracked)
            continue;
        if (controller.model == nullptr)
            controller.model = std::make_unique<hand_model>();
        // the renderers draw it around the head
        for (auto &joint : joints[i])
            joint += controller.atCab.shift - Global.viewport_move;
        controller.model->Place(joints[i]);
    }
}

bool vr_openxr::buttonHeld(XrAction const Action, XrPath const Hand, bool &Pressed) const
{
    XrActionStateGetInfo info{XR_TYPE_ACTION_STATE_GET_INFO};
    info.action = Action;
    info.subactionPath = Hand;
    XrActionStateBoolean state{XR_TYPE_ACTION_STATE_BOOLEAN};
    auto const held{XR_SUCCEEDED(xrGetActionStateBoolean(session, &info, &state)) && (state.isActive == XR_TRUE) && (state.currentState == XR_TRUE)};
    Pressed = held && (state.changedSinceLastSync == XR_TRUE);
    return held;
}

void vr_openxr::updateButtons()
{
    bool pressed{false};
    if (activeCommand != user_command::none)
    {
        if (false == buttonHeld(activePrimary ? primaryAction : secondaryAction, controllers[activeHand].hand, pressed))
        {
            command_relay const relay;
            relay.post(activeCommand, 0, 0, GLFW_RELEASE, 0);
            activeCommand = user_command::none;
        }
        return;
    }
    for (std::size_t hand = 0; hand < controllers.size(); ++hand)
    {
        // a hand on a lever closes its fingers around it, it presses nothing
        if (controllers[hand].atCab.holds)
            continue;
        for (auto const primary : {true, false})
        {
            buttonHeld(primary ? primaryAction : secondaryAction, controllers[hand].hand, pressed);
            if (pressed)
            {
                pressButton(hand, primary);
                return;
            }
        }
    }
}

void vr_openxr::pressButton(std::size_t const Hand, bool const Primary)
{
    activeHand = Hand;
    activePrimary = Primary;
    GfxRenderer->Pick_Control_Callback([this, Primary](TSubModel const *control, glm::vec2 const pos) {
        if ((activeCommand != user_command::none) || (control == nullptr))
            return;
        if (control->screen_touch_list)
            control->screen_touch_list->emplace_back(pos);
        auto const bindings{buttonBindings.find(simulation::Train->GetLabel(control))};
        if (bindings == buttonBindings.end())
            return;
        activeCommand = Primary ? bindings->second.primary : bindings->second.secondary;
        command_relay const relay;
        relay.post(activeCommand, 0, 0, GLFW_PRESS, 0);
    });
}

void vr_openxr::begin_frame()
{
    // a frame which didn't get to its end
    finish_frame();
    pollEvents();
    if (false == running)
        return;
    frame = XrFrameState{XR_TYPE_FRAME_STATE};
    if (false == check(xrWaitFrame(session, nullptr, &frame), "waiting for a frame"))
        return;
    frameBegun = check(xrBeginFrame(session, nullptr), "the start of a frame");
    locateViews();
    updateControllers();
    updateHands();
    updateButtons();
}

bool vr_openxr::acquireImage(eye_state &Eye) const
{
    if ((false == frameBegun) || (frame.shouldRender != XR_TRUE) || Eye.acquired)
        return false;
    if (false == check(xrAcquireSwapchainImage(Eye.swapchain, nullptr, &Eye.image), "the next image of an eye"))
        return false;
    Eye.acquired = true;
    XrSwapchainImageWaitInfo wait{XR_TYPE_SWAPCHAIN_IMAGE_WAIT_INFO};
    wait.timeout = XR_INFINITE_DURATION;
    return check(xrWaitSwapchainImage(Eye.swapchain, &wait), "waiting for the image of an eye");
}

void vr_openxr::submit(eye_e const Eye, unsigned int const Framebuffer)
{
    auto &eye{eyes[Eye]};
    if (false == acquireImage(eye))
        return;
    GLuint target{0};
    ::glCreateFramebuffers(1, &target);
    ::glNamedFramebufferTexture(target, GL_COLOR_ATTACHMENT0, static_cast<GLuint>(eye.images[eye.image]), 0);
    ::glDisable(GL_SCISSOR_TEST);
    ::glBlitNamedFramebuffer(Framebuffer, target, 0, 0, targetSize.x, targetSize.y, 0, 0, targetSize.x, targetSize.y, GL_COLOR_BUFFER_BIT, GL_NEAREST);
    ::glDeleteFramebuffers(1, &target);
}

std::uint64_t vr_openxr::VulkanTarget(eye_e const Eye)
{
    auto &eye{eyes[Eye]};
    return acquireImage(eye) ? eye.images[eye.image] : 0;
}

void vr_openxr::finish_frame()
{
    auto const drawn{std::ranges::all_of(eyes, &eye_state::acquired)};
    for (auto &eye : eyes)
    {
        if (eye.acquired)
            check(xrReleaseSwapchainImage(eye.swapchain, nullptr), "handing over the image of an eye");
        eye.acquired = false;
    }
    if (false == frameBegun)
        return;
    frameBegun = false;

    std::array<XrCompositionLayerProjectionView, 2> shown{};
    for (std::size_t i = 0; i < shown.size(); ++i)
    {
        shown[i] = XrCompositionLayerProjectionView{XR_TYPE_COMPOSITION_LAYER_PROJECTION_VIEW};
        shown[i].pose = views[i].pose;
        shown[i].fov = views[i].fov;
        shown[i].subImage.swapchain = eyes[i].swapchain;
        shown[i].subImage.imageRect.extent = {targetSize.x, targetSize.y};
    }
    XrCompositionLayerProjection layer{XR_TYPE_COMPOSITION_LAYER_PROJECTION};
    layer.space = world;
    layer.viewCount = static_cast<std::uint32_t>(shown.size());
    layer.views = shown.data();
    std::array const layers{reinterpret_cast<XrCompositionLayerBaseHeader const *>(&layer)};

    XrFrameEndInfo end{XR_TYPE_FRAME_END_INFO};
    end.displayTime = frame.predictedDisplayTime;
    end.environmentBlendMode = XR_ENVIRONMENT_BLEND_MODE_OPAQUE;
    end.layerCount = (drawn && viewsLocated) ? 1 : 0;
    end.layers = layers.data();
    check(xrEndFrame(session, &end), "the end of a frame");
}

std::vector<TModel3d *> vr_openxr::get_render_models()
{
    std::vector<TModel3d *> models;
    for (auto const &controller : controllers)
    {
        if (false == running)
            continue;
        // the hand is enough to see where it is: the pointer shows only while the trigger is pulled, to aim at a control before it's
        // pressed, and not at a lever. without a hand drawn it's all there is
        constexpr float aiming{0.05f};
        if (controller.tracked && ((false == controller.held.tracked) || ((controller.trigger > aiming) && (false == controller.atCab.atLever))))
            models.push_back(controller.pointer.get());
        if (controller.held.tracked && (controller.model != nullptr))
            models.push_back(controller.model->Model());
    }
    return models;
}

glm::mat4 vr_openxr::get_pick_transform()
{
    return controllers[activeHand].pose;
}

std::unordered_map<std::string, vr_openxr::button_bindings> const vr_openxr::buttonBindings =
{
    /*{ "jointctrl:", {
        user_command::jointcontrollerset,
        user_command::none } },*/
    { "mainctrl:", {
        user_command::mastercontrollerincrease,
        user_command::mastercontrollerdecrease } },
    { "scndctrl:", {
        user_command::secondcontrollerincrease,
        user_command::secondcontrollerdecrease } },
    { "shuntmodepower:", {
        user_command::secondcontrollerincrease,
        user_command::secondcontrollerdecrease } },
    { "tempomat_sw:", {
        user_command::tempomattoggle,
        user_command::none } },
    { "dirkey:", {
        user_command::reverserincrease,
        user_command::reverserdecrease } },
    { "dirforward_bt:", {
        user_command::reverserforward,
        user_command::none } },
    { "dirneutral_bt:", {
        user_command::reverserneutral,
        user_command::none } },
    { "dirbackward_bt:", {
        user_command::reverserbackward,
        user_command::none } },
    { "brakectrl:", {
        user_command::trainbrakeincrease,
        user_command::trainbrakedecrease } },
    { "localbrake:", {
        user_command::independentbrakeincrease,
        user_command::independentbrakedecrease } },
    { "manualbrake:", {
        user_command::manualbrakeincrease,
        user_command::manualbrakedecrease } },
    { "alarmchain:", {
        user_command::alarmchaintoggle,
        user_command::none } },
    { "alarmchainon:", {
        user_command::alarmchainenable,
        user_command::none} },
    { "alarmchainoff:", {
        user_command::alarmchainenable,
        user_command::none} },
    { "brakeprofile_sw:", {
        user_command::brakeactingspeedincrease,
        user_command::brakeactingspeeddecrease } },
    // TODO: dedicated methods for braking speed switches
    { "brakeprofileg_sw:", {
        user_command::brakeactingspeedsetcargo,
        user_command::brakeactingspeedsetpassenger } },
    { "brakeprofiler_sw:", {
        user_command::brakeactingspeedsetrapid,
        user_command::brakeactingspeedsetpassenger } },
    { "brakeopmode_sw:", {
        user_command::trainbrakeoperationmodeincrease,
        user_command::trainbrakeoperationmodedecrease } },
    { "maxcurrent_sw:", {
        user_command::motoroverloadrelaythresholdtoggle,
        user_command::none } },
    { "waterpumpbreaker_sw:", {
        user_command::waterpumpbreakertoggle,
        user_command::none } },
    { "waterpump_sw:", {
        user_command::waterpumptoggle,
        user_command::none } },
    { "waterheaterbreaker_sw:", {
        user_command::waterheaterbreakertoggle,
        user_command::none } },
    { "waterheater_sw:", {
        user_command::waterheatertoggle,
        user_command::none } },
    { "fuelpump_sw:", {
        user_command::fuelpumptoggle,
        user_command::none } },
    { "oilpump_sw:", {
        user_command::oilpumptoggle,
        user_command::none } },
    { "oilfuelpump_sw:", {
        user_command::oilfuelpumptoggle,
        user_command::none } },
    { "motorblowersfront_sw:", {
        user_command::motorblowerstogglefront,
        user_command::none } },
    { "motorblowersrear_sw:", {
        user_command::motorblowerstogglerear,
        user_command::none } },
    { "motorblowersalloff_sw:", {
        user_command::motorblowersdisableall,
        user_command::none } },
    { "coolingfans_sw:", {
        user_command::coolingfanstoggle,
        user_command::none } },
    { "main_off_bt:", {
        user_command::linebreakeropen,
        user_command::none } },
    { "main_on_bt:",{
        user_command::linebreakerclose,
        user_command::none } },
    { "mainb_off_bt:", {
        user_command::linebreakeropenb,
        user_command::none } },
    { "mainb_on_bt:", {
        user_command::linebreakercloseb,
        user_command::none } },
    { "mainc_off_bt:", {
        user_command::linebreakeropenc,
        user_command::none } },
    { "mainc_on_bt:", {
        user_command::linebreakerclosec,
        user_command::none } },
    { "security_reset_bt:", {
        user_command::alerteracknowledge,
        user_command::none } },
    { "shp_reset_bt:", {
        user_command::cabsignalacknowledge,
        user_command::none } },
    { "releaser_bt:", {
        user_command::independentbrakebailoff,
        user_command::none } },
    { "springbraketoggle_bt:",{
        user_command::springbraketoggle,
        user_command::none } },
    { "springbrakeon_bt:",{
        user_command::springbrakeenable,
        user_command::none } },
    { "springbrakeoff_bt:",{
        user_command::springbrakedisable,
        user_command::none } },
    { "universalbrake1_bt:",{
        user_command::universalbrakebutton1,
        user_command::none } },
    { "universalbrake2_bt:",{
        user_command::universalbrakebutton2,
        user_command::none } },
    { "universalbrake3_bt:",{
        user_command::universalbrakebutton3,
        user_command::none } },
    { "epbrake_bt:",{
        user_command::epbrakecontroltoggle,
        user_command::none } },
    { "sand_bt:", {
        user_command::sandboxactivate,
        user_command::none } },
    { "antislip_bt:", {
        user_command::wheelspinbrakeactivate,
        user_command::none } },
    { "horn_bt:", {
        user_command::hornhighactivate,
        user_command::hornlowactivate } },
    { "hornlow_bt:", {
        user_command::hornlowactivate,
        user_command::none } },
    { "hornhigh_bt:", {
        user_command::hornhighactivate,
        user_command::none } },
    { "whistle_bt:", {
        user_command::whistleactivate,
        user_command::none } },
    { "fuse_bt:", {
        user_command::motoroverloadrelayreset,
        user_command::none } },
    { "converterfuse_bt:", {
        user_command::converteroverloadrelayreset,
        user_command::none } },
    { "relayreset1_bt:", {
        user_command::universalrelayreset1,
        user_command::none } },
    { "relayreset2_bt:", {
        user_command::universalrelayreset2,
        user_command::none } },
    { "relayreset3_bt:", {
        user_command::universalrelayreset3,
        user_command::none } },
    { "stlinoff_bt:", {
        user_command::motorconnectorsopen,
        user_command::none } },
    { "doorleftpermit_sw:", {
        user_command::doorpermitleft,
        user_command::none } },
    { "doorrightpermit_sw:", {
        user_command::doorpermitright,
        user_command::none } },
    { "doorpermitpreset_sw:", {
        user_command::doorpermitpresetactivatenext,
        user_command::doorpermitpresetactivateprevious } },
    { "door_left_sw:", {
        user_command::doortoggleleft,
        user_command::none } },
    { "door_right_sw:", {
        user_command::doortoggleright,
        user_command::none } },
    { "doorlefton_sw:", {
        user_command::dooropenleft,
        user_command::none } },
    { "doorrighton_sw:", {
        user_command::dooropenright,
        user_command::none } },
    { "doorleftoff_sw:", {
        user_command::doorcloseleft,
        user_command::none } },
    { "doorrightoff_sw:", {
        user_command::doorcloseright,
        user_command::none } },
    { "doorallon_sw:", {
        user_command::dooropenall,
        user_command::none } },
    { "dooralloff_sw:", {
        user_command::doorcloseall,
        user_command::none } },
    { "doorstep_sw:", {
        user_command::doorsteptoggle,
        user_command::none } },
    { "doormode_sw:", {
        user_command::doormodetoggle,
        user_command::none } },
    { "departure_signal_bt:", {
        user_command::departureannounce,
        user_command::none } },
    { "upperlight_sw:", {
        user_command::headlighttoggleupper,
        user_command::none } },
    { "leftlight_sw:", {
        user_command::headlighttoggleleft,
        user_command::none } },
    { "rightlight_sw:", {
        user_command::headlighttoggleright,
        user_command::none } },
    { "dimheadlights_sw:", {
        user_command::headlightsdimtoggle,
        user_command::none } },
    { "leftend_sw:", {
        user_command::redmarkertoggleleft,
        user_command::none } },
    { "rightend_sw:", {
        user_command::redmarkertoggleright,
        user_command::none } },
    { "lights_sw:", {
        user_command::lightspresetactivatenext,
        user_command::lightspresetactivateprevious } },
    { "rearupperlight_sw:", {
        user_command::headlighttogglerearupper,
        user_command::none } },
    { "rearleftlight_sw:", {
        user_command::headlighttogglerearleft,
        user_command::none } },
    { "rearrightlight_sw:", {
        user_command::headlighttogglerearright,
        user_command::none } },
    { "rearleftend_sw:", {
        user_command::redmarkertogglerearleft,
        user_command::none } },
    { "rearrightend_sw:", {
        user_command::redmarkertogglerearright,
        user_command::none } },
    { "compressor_sw:", {
        user_command::compressortoggle,
        user_command::none } },
    { "compressorlocal_sw:", {
        user_command::compressortogglelocal,
        user_command::none } },
    { "compressorlist_sw:", {
        user_command::compressorpresetactivatenext,
        user_command::compressorpresetactivateprevious } },
    { "converter_sw:", {
        user_command::convertertoggle,
        user_command::none } },
    { "converterlocal_sw:", {
        user_command::convertertogglelocal,
        user_command::none } },
    { "converteroff_sw:", {
        user_command::convertertoggle,
        user_command::none } }, // TODO: dedicated converter shutdown command
    { "main_sw:", {
        user_command::linebreakertoggle,
        user_command::none } },
    { "mainb_sw:", {
        user_command::linebreakertoggleb,
        user_command::none } },
    { "mainc_sw:", {
        user_command::linebreakertogglec,
        user_command::none } },
    { "radio_sw:", {
        user_command::radiotoggle,
        user_command::none } },
    { "radioon_sw:", {
        user_command::radioenable,
        user_command::none } },
    { "radiooff_sw:", {
        user_command::radiodisable,
        user_command::none } },
    { "radiofuse_sw:", {
        user_command::radiofusetoggle,
        user_command::none } },
    { "radiofuseon_sw:", {
        user_command::radiofuseenable,
        user_command::none } },
    { "radiofuseoff_sw:", {
        user_command::radiofusedisable,
        user_command::none } },
    { "radiochannel_sw:", {
        user_command::radiochannelincrease,
        user_command::radiochanneldecrease } },
    { "radiochannelprev_sw:", {
        user_command::radiochanneldecrease,
        user_command::none } },
    { "radiochannelnext_sw:", {
        user_command::radiochannelincrease,
        user_command::none } },
    { "radiostop_sw:", {
        user_command::radiostopsend,
        user_command::none } },
    { "radiostopon_sw:", {
        user_command::radiostopenable,
        user_command::none } },
    { "radiostopoff_sw:", {
        user_command::radiostopdisable,
        user_command::none } },
    { "radiotest_sw:", {
        user_command::radiostoptest,
        user_command::none } },
	{ "radiocall1_sw:", {
		user_command::radiocall1send,
		user_command::none } },
	{ "radiocall3_sw:", {
		user_command::radiocall3send,
		user_command::none } },
    { "radiovolume_sw:",{
        user_command::radiovolumeincrease,
        user_command::radiovolumedecrease } },
    { "radiovolumeprev_sw:",{
        user_command::radiovolumedecrease,
        user_command::none } },
    { "radiovolumenext_sw:",{
        user_command::radiovolumeincrease,
        user_command::none } },
    { "pantfront_sw:", {
        user_command::pantographtogglefront,
        user_command::none } },
    { "pantrear_sw:", {
        user_command::pantographtogglerear,
        user_command::none } },
    { "pantfrontoff_sw:", {
        user_command::pantographlowerfront,
        user_command::none } },
    { "pantrearoff_sw:", {
        user_command::pantographlowerrear,
        user_command::none } },
    { "pantalloff_sw:", {
        user_command::pantographlowerall,
        user_command::none } },
    { "pantselected_sw:", {
        user_command::pantographtoggleselected,
        user_command::none } }, // TBD: bind lowerselected in case of toggle switch
    { "pantselectedoff_sw:", {
        user_command::pantographlowerselected,
        user_command::none } },
    { "pantselect_sw:", {
        user_command::pantographselectnext,
        user_command::pantographselectprevious } },
    { "pantcompressor_sw:", {
        user_command::pantographcompressoractivate,
        user_command::none } },
    { "pantcompressorvalve_sw:", {
        user_command::pantographcompressorvalvetoggle,
        user_command::none } },
    { "trainheating_sw:", {
        user_command::heatingtoggle,
        user_command::none } },
    { "signalling_sw:", {
        user_command::mubrakingindicatortoggle,
        user_command::none } },
    { "door_signalling_sw:", {
        user_command::doorlocktoggle,
        user_command::none } },
    { "nextcurrent_sw:", {
        user_command::mucurrentindicatorothersourceactivate,
        user_command::none } },
    { "distancecounter_sw:", {
        user_command::distancecounteractivate,
        user_command::none } },
    { "instrumentlight_sw:", {
        user_command::instrumentlighttoggle,
        user_command::none } },
    { "dashboardlight_sw:", {
        user_command::dashboardlighttoggle,
        user_command::none } },
    { "dashboardlighton_sw:", {
        user_command::dashboardlightenable,
        user_command::none } },
    { "dashboardlightoff_sw:", {
        user_command::dashboardlightdisable,
        user_command::none } },
    { "timetablelight_sw:", {
        user_command::timetablelighttoggle,
        user_command::none } },
    { "timetablelighton_sw:", {
        user_command::timetablelightenable,
        user_command::none } },
    { "timetablelightoff_sw:", {
        user_command::timetablelightdisable,
        user_command::none } },
    { "cablight_sw:", {
        user_command::interiorlighttoggle,
        user_command::none } },
    { "cablightdim_sw:", {
        user_command::interiorlightdimtoggle,
        user_command::none } },
    { "compartmentlights_sw:", {
        user_command::compartmentlightstoggle,
        user_command::none } },
    { "compartmentlightson_sw:", {
        user_command::compartmentlightsenable,
        user_command::none } },
    { "compartmentlightsoff_sw:", {
        user_command::compartmentlightsdisable,
        user_command::none } },
    { "battery_sw:", {
        user_command::batterytoggle,
        user_command::none } },
    { "batteryon_sw:", {
        user_command::batteryenable,
        user_command::none } },
    { "batteryoff_sw:", {
        user_command::batterydisable,
        user_command::none } },
    { "couplingdisconnect_sw:",{
        user_command::occupiedcarcouplingdisconnect,
        user_command::none } },
    { "universal0:", {
        user_command::generictoggle0,
        user_command::none } },
    { "universal1:", {
        user_command::generictoggle1,
        user_command::none } },
    { "universal2:", {
        user_command::generictoggle2,
        user_command::none } },
    { "universal3:", {
        user_command::generictoggle3,
        user_command::none } },
    { "universal4:", {
        user_command::generictoggle4,
        user_command::none } },
    { "universal5:", {
        user_command::generictoggle5,
        user_command::none } },
    { "universal6:", {
        user_command::generictoggle6,
        user_command::none } },
    { "universal7:", {
        user_command::generictoggle7,
        user_command::none } },
    { "universal8:", {
        user_command::generictoggle8,
        user_command::none } },
    { "universal9:", {
        user_command::generictoggle9,
        user_command::none } },
    { "speedinc_bt:",{
        user_command::speedcontrolincrease,
        user_command::none } },
    { "speeddec_bt:",{
        user_command::speedcontroldecrease,
        user_command::none } },
    { "speedctrlpowerinc_bt:",{
        user_command::speedcontrolpowerincrease,
        user_command::none } },
    { "speedctrlpowerdec_bt:",{
        user_command::speedcontrolpowerdecrease,
        user_command::none } },
    { "speedbutton0:",{
        user_command::speedcontrolbutton0,
        user_command::none } },
    { "speedbutton1:",{
        user_command::speedcontrolbutton1,
        user_command::none } },
    { "speedbutton2:",{
        user_command::speedcontrolbutton2,
        user_command::none } },
    { "speedbutton3:",{
        user_command::speedcontrolbutton3,
        user_command::none } },
    { "speedbutton4:",{
        user_command::speedcontrolbutton4,
        user_command::none } },
    { "speedbutton5:",{
        user_command::speedcontrolbutton5,
        user_command::none } },
    { "speedbutton6:",{
        user_command::speedcontrolbutton6,
        user_command::none } },
    { "speedbutton7:",{
        user_command::speedcontrolbutton7,
        user_command::none } },
    { "speedbutton8:",{
        user_command::speedcontrolbutton8,
        user_command::none } },
    { "speedbutton9:",{
        user_command::speedcontrolbutton9,
        user_command::none } },
    { "inverterenable1_bt:",{
        user_command::inverterenable1,
        user_command::none } },
    { "inverterenable2_bt:",{
        user_command::inverterenable2,
        user_command::none } },
    { "inverterenable3_bt:",{
        user_command::inverterenable3,
        user_command::none } },
    { "inverterenable4_bt:",{
        user_command::inverterenable4,
        user_command::none } },
    { "inverterenable5_bt:",{
        user_command::inverterenable5,
        user_command::none } },
    { "inverterenable6_bt:",{
        user_command::inverterenable6,
        user_command::none } },
    { "inverterenable7_bt:",{
        user_command::inverterenable7,
        user_command::none } },
    { "inverterenable8_bt:",{
        user_command::inverterenable8,
        user_command::none } },
    { "inverterenable9_bt:",{
        user_command::inverterenable9,
        user_command::none } },
    { "inverterenable10_bt:",{
        user_command::inverterenable10,
        user_command::none } },
    { "inverterenable11_bt:",{
        user_command::inverterenable11,
        user_command::none } },
    { "inverterenable12_bt:",{
        user_command::inverterenable12,
        user_command::none } },
    { "inverterdisable1_bt:",{
        user_command::inverterdisable1,
        user_command::none } },
    { "inverterdisable2_bt:",{
        user_command::inverterdisable2,
        user_command::none } },
    { "inverterdisable3_bt:",{
        user_command::inverterdisable3,
        user_command::none } },
    { "inverterdisable4_bt:",{
        user_command::inverterdisable4,
        user_command::none } },
    { "inverterdisable5_bt:",{
        user_command::inverterdisable5,
        user_command::none } },
    { "inverterdisable6_bt:",{
        user_command::inverterdisable6,
        user_command::none } },
    { "inverterdisable7_bt:",{
        user_command::inverterdisable7,
        user_command::none } },
    { "inverterdisable8_bt:",{
        user_command::inverterdisable8,
        user_command::none } },
    { "inverterdisable9_bt:",{
        user_command::inverterdisable9,
        user_command::none } },
    { "inverterdisable10_bt:",{
        user_command::inverterdisable10,
        user_command::none } },
    { "inverterdisable11_bt:",{
        user_command::inverterdisable11,
        user_command::none } },
    { "inverterdisable12_bt:",{
        user_command::inverterdisable12,
        user_command::none } },
    { "invertertoggle1_bt:",{
        user_command::invertertoggle1,
        user_command::none } },
    { "invertertoggle2_bt:",{
        user_command::invertertoggle2,
        user_command::none } },
    { "invertertoggle3_bt:",{
        user_command::invertertoggle3,
        user_command::none } },
    { "invertertoggle4_bt:",{
        user_command::invertertoggle4,
        user_command::none } },
    { "invertertoggle5_bt:",{
        user_command::invertertoggle5,
        user_command::none } },
    { "invertertoggle6_bt:",{
        user_command::invertertoggle6,
        user_command::none } },
    { "invertertoggle7_bt:",{
        user_command::invertertoggle7,
        user_command::none } },
    { "invertertoggle8_bt:",{
        user_command::invertertoggle8,
        user_command::none } },
    { "invertertoggle9_bt:",{
        user_command::invertertoggle9,
        user_command::none } },
    { "invertertoggle10_bt:",{
        user_command::invertertoggle10,
        user_command::none } },
    { "invertertoggle11_bt:",{
        user_command::invertertoggle11,
        user_command::none } },
    { "invertertoggle12_bt:",{
        user_command::invertertoggle12,
        user_command::none } },
};

bool const vr_openxr::registered = vr_interface_factory::get_instance()->register_backend("openxr", vr_openxr::create_func);
