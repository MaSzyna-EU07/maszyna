#include "stdafx.h"
#include "openxr_imp.h"
#include "utilities/Logs.h"
#include "utilities/Globals.h"
#include "rendering/renderer.h"
#include "simulation/simulation.h"
#include "vehicle/Train.h"

#include <glm/gtc/quaternion.hpp>

#include <algorithm>
#include <cmath>
#include <format>
#include <ranges>
#include <string_view>
#include <utility>

namespace
{

constexpr XrPosef identityPose{{0.f, 0.f, 0.f, 1.f}, {0.f, 0.f, 0.f}};
constexpr XrViewConfigurationType stereo{XR_VIEW_CONFIGURATION_TYPE_PRIMARY_STEREO};
// how long the view in the window takes to follow the head, s, so that those who watch it don't see it tremble
constexpr float windowSmoothing{0.2f};

glm::mat4 matrixOf(XrPosef const &Pose)
{
    auto const rotation{glm::mat4_cast(glm::quat{Pose.orientation.w, Pose.orientation.x, Pose.orientation.y, Pose.orientation.z})};
    return glm::translate(glm::mat4{1.f}, glm::vec3{Pose.position.x, Pose.position.y, Pose.position.z}) * rotation;
}

// Text into a field of a structure of OpenXR, cut to what it takes
template <std::size_t Size_> void putText(char (&Field)[Size_], std::string_view const Text)
{
    Field[Text.copy(Field, Size_ - 1)] = '\0';
}

bool finite(XrPosef const &Pose)
{
    auto const &[orientation, position]{Pose};
    return std::isfinite(orientation.x + orientation.y + orientation.z + orientation.w + position.x + position.y + position.z);
}

// whether the runtime knows the place (XrSpaceLocation, XrHandJointLocationEXT)
template <class Location> bool tracks(Location const &Place)
{
    constexpr XrSpaceLocationFlags valid{XR_SPACE_LOCATION_ORIENTATION_VALID_BIT | XR_SPACE_LOCATION_POSITION_VALID_BIT};
    return ((Place.locationFlags & valid) == valid) && finite(Place.pose);
}

// whether a picture can be drawn for the view: the angles of a headset which isn't ready may be all 0
bool sees(XrView const &View)
{
    auto const &fov{View.fov};
    constexpr float widest{1.55f}; // rad, short of a right angle
    return finite(View.pose) && (fov.angleRight > fov.angleLeft) && (fov.angleUp > fov.angleDown) && (std::max(fov.angleRight, fov.angleUp) < widest) && (std::min(fov.angleLeft, fov.angleDown) > -widest);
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
    std::vector available(count, XrExtensionProperties{XR_TYPE_EXTENSION_PROPERTIES});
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
    offered.opengl = enable(XR_KHR_OPENGL_ENABLE_EXTENSION_NAME);
#endif
#ifdef XR_USE_GRAPHICS_API_VULKAN
    offered.vulkan = enable(XR_KHR_VULKAN_ENABLE_EXTENSION_NAME);
#endif
    offered.visibilityMask = enable(XR_KHR_VISIBILITY_MASK_EXTENSION_NAME);
    offered.handTracking = enable(XR_EXT_HAND_TRACKING_EXTENSION_NAME);
    offered.handSource = offered.handTracking && enable(XR_EXT_HAND_TRACKING_DATA_SOURCE_EXTENSION_NAME);

    XrInstanceCreateInfo info{XR_TYPE_INSTANCE_CREATE_INFO};
    putText(info.applicationInfo.applicationName, "MaSzyna");
    putText(info.applicationInfo.engineName, "eu07");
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
    putText(setinfo.actionSetName, "main");
    putText(setinfo.localizedActionSetName, "Main");
    if (false == check(xrCreateActionSet(instance, &setinfo, &actions.set), "the set of actions"))
        return false;

    auto const make = [this, &hands](char const *Name, char const *Description, XrActionType const Type, XrAction &Action) {
        XrActionCreateInfo info{XR_TYPE_ACTION_CREATE_INFO};
        putText(info.actionName, Name);
        putText(info.localizedActionName, Description);
        info.actionType = Type;
        info.countSubactionPaths = static_cast<std::uint32_t>(hands.size());
        info.subactionPaths = hands.data();
        return check(xrCreateAction(actions.set, &info, &Action), Name);
    };
    if ((false == make("primary", "Primary action", XR_ACTION_TYPE_BOOLEAN_INPUT, actions.primary)) || (false == make("secondary", "Secondary action", XR_ACTION_TYPE_BOOLEAN_INPUT, actions.secondary)) ||
        (false == make("aim", "Pointer", XR_ACTION_TYPE_POSE_INPUT, actions.aim)) || (false == make("grip", "Hand", XR_ACTION_TYPE_POSE_INPUT, actions.grip)) ||
        (false == make("squeeze", "Hold a lever", XR_ACTION_TYPE_FLOAT_INPUT, actions.squeeze)) || (false == make("trigger", "Close the index finger", XR_ACTION_TYPE_FLOAT_INPUT, actions.trigger)) ||
        (false == make("buzz", "Vibration", XR_ACTION_TYPE_VIBRATION_OUTPUT, actions.buzz)))
        return false;

    std::pair const leftaim{actions.aim, "/user/hand/left/input/aim/pose"};
    std::pair const rightaim{actions.aim, "/user/hand/right/input/aim/pose"};
    suggestBindings("/interaction_profiles/khr/simple_controller",
                    {leftaim, rightaim,
                     {actions.grip, "/user/hand/left/input/grip/pose"}, {actions.grip, "/user/hand/right/input/grip/pose"},
                     {actions.buzz, "/user/hand/left/output/haptic"}, {actions.buzz, "/user/hand/right/output/haptic"},
                     {actions.primary, "/user/hand/left/input/select/click"}, {actions.primary, "/user/hand/right/input/select/click"},
                     {actions.secondary, "/user/hand/left/input/menu/click"}, {actions.secondary, "/user/hand/right/input/menu/click"}});
    suggestBindings("/interaction_profiles/oculus/touch_controller",
                    {leftaim, rightaim,
                     {actions.grip, "/user/hand/left/input/grip/pose"}, {actions.grip, "/user/hand/right/input/grip/pose"},
                     {actions.buzz, "/user/hand/left/output/haptic"}, {actions.buzz, "/user/hand/right/output/haptic"},
                     {actions.squeeze, "/user/hand/left/input/squeeze/value"}, {actions.squeeze, "/user/hand/right/input/squeeze/value"},
                     {actions.trigger, "/user/hand/left/input/trigger/value"}, {actions.trigger, "/user/hand/right/input/trigger/value"},
                     {actions.primary, "/user/hand/left/input/trigger/value"}, {actions.primary, "/user/hand/right/input/trigger/value"},
                     {actions.primary, "/user/hand/left/input/x/click"}, {actions.primary, "/user/hand/right/input/a/click"},
                     {actions.secondary, "/user/hand/left/input/y/click"}, {actions.secondary, "/user/hand/right/input/b/click"}});
    suggestBindings("/interaction_profiles/valve/index_controller",
                    {leftaim, rightaim,
                     {actions.grip, "/user/hand/left/input/grip/pose"}, {actions.grip, "/user/hand/right/input/grip/pose"},
                     {actions.buzz, "/user/hand/left/output/haptic"}, {actions.buzz, "/user/hand/right/output/haptic"},
                     {actions.squeeze, "/user/hand/left/input/squeeze/value"}, {actions.squeeze, "/user/hand/right/input/squeeze/value"},
                     {actions.trigger, "/user/hand/left/input/trigger/value"}, {actions.trigger, "/user/hand/right/input/trigger/value"},
                     {actions.primary, "/user/hand/left/input/trigger/click"}, {actions.primary, "/user/hand/right/input/trigger/click"},
                     {actions.primary, "/user/hand/left/input/a/click"}, {actions.primary, "/user/hand/right/input/a/click"},
                     {actions.secondary, "/user/hand/left/input/b/click"}, {actions.secondary, "/user/hand/right/input/b/click"}});
    suggestBindings("/interaction_profiles/htc/vive_controller",
                    {leftaim, rightaim,
                     {actions.grip, "/user/hand/left/input/grip/pose"}, {actions.grip, "/user/hand/right/input/grip/pose"},
                     {actions.buzz, "/user/hand/left/output/haptic"}, {actions.buzz, "/user/hand/right/output/haptic"},
                     {actions.squeeze, "/user/hand/left/input/squeeze/click"}, {actions.squeeze, "/user/hand/right/input/squeeze/click"},
                     {actions.trigger, "/user/hand/left/input/trigger/value"}, {actions.trigger, "/user/hand/right/input/trigger/value"},
                     {actions.primary, "/user/hand/left/input/trigger/click"}, {actions.primary, "/user/hand/right/input/trigger/click"},
                     {actions.secondary, "/user/hand/left/input/trackpad/click"}, {actions.secondary, "/user/hand/right/input/trackpad/click"}});
    suggestBindings("/interaction_profiles/microsoft/motion_controller",
                    {leftaim, rightaim,
                     {actions.grip, "/user/hand/left/input/grip/pose"}, {actions.grip, "/user/hand/right/input/grip/pose"},
                     {actions.buzz, "/user/hand/left/output/haptic"}, {actions.buzz, "/user/hand/right/output/haptic"},
                     {actions.squeeze, "/user/hand/left/input/squeeze/click"}, {actions.squeeze, "/user/hand/right/input/squeeze/click"},
                     {actions.trigger, "/user/hand/left/input/trigger/value"}, {actions.trigger, "/user/hand/right/input/trigger/value"},
                     {actions.primary, "/user/hand/left/input/trigger/value"}, {actions.primary, "/user/hand/right/input/trigger/value"},
                     {actions.secondary, "/user/hand/left/input/trackpad/click"}, {actions.secondary, "/user/hand/right/input/trackpad/click"}});
    return true;
}

bool vr_openxr::StartOpenGL()
{
#ifdef XR_USE_GRAPHICS_API_OPENGL
    if (false == offered.opengl)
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
    if (false == offered.vulkan)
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
    if (false == offered.vulkan)
        return nullptr;
    if (auto const ask{load<PFN_xrGetVulkanGraphicsDeviceKHR>("xrGetVulkanGraphicsDeviceKHR")}; (ask == nullptr) || (false == check(ask(instance, system, Instance, &device), "the gpu of the headset")))
        return nullptr;
#endif
    return device;
}

std::vector<std::string> vr_openxr::VulkanDeviceExtensions()
{
#ifdef XR_USE_GRAPHICS_API_VULKAN
    if (false == offered.vulkan)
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
    if (false == offered.vulkan)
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
    attach.actionSets = &actions.set;
    check(xrAttachSessionActionSets(session, &attach), "the buttons of the controllers");
    for (auto &controller : controllers)
    {
        XrActionSpaceCreateInfo aim{XR_TYPE_ACTION_SPACE_CREATE_INFO};
        aim.action = actions.aim;
        aim.subactionPath = controller.hand;
        aim.poseInActionSpace = identityPose;
        check(xrCreateActionSpace(session, &aim, &controller.aim), "the pointer of a controller");
        aim.action = actions.grip;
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
        std::vector images(count, XrSwapchainImageVulkanKHR{XR_TYPE_SWAPCHAIN_IMAGE_VULKAN_KHR});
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

glm::mat3 vr_openxr::WindowView(float const Aspect)
{
    auto const &view{views[eye_left]};
    if (false == windowKnowsEye)
    {
        window.Eye({std::tan(view.fov.angleLeft), std::tan(view.fov.angleDown), std::tan(view.fov.angleRight), std::tan(view.fov.angleUp)}, eyes[eye_left].hiddenTriangles);
        // the headset may not have told yet how wide the eyes see
        windowKnowsEye = progress.viewsLocated;
    }
    auto const now{std::chrono::steady_clock::now()};
    std::chrono::duration<float> const passed{now - std::exchange(windowShown, now)};
    auto const &turn{view.pose.orientation};
    return window.View(Aspect, glm::quat{turn.w, turn.x, turn.y, turn.z}, passed.count(), windowSmoothing);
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

std::unique_ptr<TModel3d> vr_openxr::createHiddenArea(eye_e const Eye)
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
    auto &triangles{eyes[Eye].hiddenTriangles};
    for (auto const index : indices)
    {
        auto const &place{triangles.emplace_back((glm::vec2{points[index].x, points[index].y} - low) / (high - low))};
        vertices.emplace_back(glm::vec3{place, 0.0f}, glm::vec3{0.0f}, glm::vec2{0.0f});
    }

    auto model{std::make_unique<TModel3d>()};
    model->AppendChildFromGeometry("__root", "none", vertices, gfx::index_array());
    model->Init();
    return model;
}

TModel3d *vr_openxr::get_hiddenarea_mesh(eye_e const Eye)
{
    auto &eye{eyes[Eye]};
    // made once the headset told how wide the eyes see
    if (offered.visibilityMask && progress.viewsLocated && (false == eye.hiddenAreaMade))
    {
        eye.hiddenAreaMade = true;
        eye.hiddenTriangles.clear();
        windowKnowsEye = false;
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
        progress.running = check(xrBeginSession(session, &info), "the start of the session");
        break;
    }
    case XR_SESSION_STATE_STOPPING:
        progress.running = false;
        check(xrEndSession(session), "the end of the session");
        break;
    case XR_SESSION_STATE_EXITING:
        // the drive, or what's edited, isn't lost with the headset
        progress.running = false;
        WriteLog("openxr: the headset ended the session, the game goes on in the window");
        break;
    case XR_SESSION_STATE_LOSS_PENDING:
        progress.running = false;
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
    // without the tracking the views stay where they were
    if (constexpr XrViewStateFlags valid{XR_VIEW_STATE_ORIENTATION_VALID_BIT | XR_VIEW_STATE_POSITION_VALID_BIT};
        XR_FAILED(xrLocateViews(session, &info, &state, 2, &count, located.data())) || ((state.viewStateFlags & valid) != valid) ||
        XR_FAILED(xrLocateSpace(head, world, frame.predictedDisplayTime, &headlocation)) || (false == tracks(headlocation)) || (false == std::ranges::all_of(located, sees)))
        return;
    views = located;
    progress.viewsLocated = true;
    headPose = matrixOf(headlocation.pose);
    Global.viewport_move = glm::vec3(headPose[3]);
    Global.viewport_rotate = glm::mat3(headPose);
}

void vr_openxr::updateControllers()
{
    XrActiveActionSet const active{actions.set, XR_NULL_PATH};
    XrActionsSyncInfo sync{XR_TYPE_ACTIONS_SYNC_INFO};
    sync.countActiveActionSets = 1;
    sync.activeActionSets = &active;
    xrSyncActions(session, &sync);

    for (auto &controller : controllers)
    {
        XrSpaceLocation location{XR_TYPE_SPACE_LOCATION};
        controller.tracked = (controller.aim != XR_NULL_HANDLE) && XR_SUCCEEDED(xrLocateSpace(controller.aim, world, frame.predictedDisplayTime, &location)) && tracks(location);
        if (false == controller.tracked)
            continue;
        controller.pose = matrixOf(location.pose);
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
    if (false == offered.handTracking)
        return;
    XrSystemHandTrackingPropertiesEXT hands{XR_TYPE_SYSTEM_HAND_TRACKING_PROPERTIES_EXT};
    XrSystemProperties properties{XR_TYPE_SYSTEM_PROPERTIES, &hands};
    auto const create{load<PFN_xrCreateHandTrackerEXT>("xrCreateHandTrackerEXT")};
    offered.locateHandJoints = load<PFN_xrLocateHandJointsEXT>("xrLocateHandJointsEXT");
    if ((create == nullptr) || (offered.locateHandJoints == nullptr) || XR_FAILED(xrGetSystemProperties(instance, system, &properties)) || (hands.supportsHandTracking != XR_TRUE))
    {
        offered.handTracking = false;
        return;
    }
    for (auto &controller : controllers)
    {
        XrHandTrackerCreateInfoEXT info{XR_TYPE_HAND_TRACKER_CREATE_INFO_EXT};
        info.hand = &controller == &controllers.front() ? XR_HAND_LEFT_EXT : XR_HAND_RIGHT_EXT;
        info.handJointSet = XR_HAND_JOINT_SET_DEFAULT_EXT;
        // asked for both, the runtime tells which it's from
        std::array sources{XR_HAND_TRACKING_DATA_SOURCE_UNOBSTRUCTED_EXT, XR_HAND_TRACKING_DATA_SOURCE_CONTROLLER_EXT};
        XrHandTrackingDataSourceInfoEXT source{XR_TYPE_HAND_TRACKING_DATA_SOURCE_INFO_EXT};
        source.requestedDataSourceCount = static_cast<std::uint32_t>(sources.size());
        source.requestedDataSources = sources.data();
        if (offered.handSource)
            info.next = &source;
        check(create(session, &info, &controller.tracker), "following the fingers");
    }
}

bool vr_openxr::locateJoints(controller const &Controller, hand_joints &Joints, bool &Bare) const
{
    if ((false == offered.handTracking) || (Controller.tracker == XR_NULL_HANDLE))
        return false;
    XrHandJointsLocateInfoEXT info{XR_TYPE_HAND_JOINTS_LOCATE_INFO_EXT};
    info.baseSpace = world;
    info.time = frame.predictedDisplayTime;
    static_assert(hand_joint::count == XR_HAND_JOINT_COUNT_EXT);
    std::array<XrHandJointLocationEXT, hand_joint::count> places{};
    XrHandJointLocationsEXT located{XR_TYPE_HAND_JOINT_LOCATIONS_EXT};
    XrHandTrackingDataSourceStateEXT source{XR_TYPE_HAND_TRACKING_DATA_SOURCE_STATE_EXT};
    if (offered.handSource)
        located.next = &source;
    located.jointCount = static_cast<std::uint32_t>(places.size());
    located.jointLocations = places.data();
    if (XR_FAILED(offered.locateHandJoints(Controller.tracker, &info, &located)) || (located.isActive != XR_TRUE) || (false == std::ranges::all_of(places, tracks<XrHandJointLocationEXT>)))
        return false;
    for (std::size_t i = 0; i < places.size(); ++i)
    {
        auto const &position{places[i].pose.position};
        Joints[i] = glm::vec3{position.x, position.y, position.z};
    }
    if (offered.handSource && (source.isActive == XR_TRUE))
        Bare = source.dataSource == XR_HAND_TRACKING_DATA_SOURCE_UNOBSTRUCTED_EXT;
    return true;
}

// the hand on the controller, or the bare one: where it is, how far it's closed, and its joints
void vr_openxr::updateHand(controller &Controller, hand_joints &Joints) const
{
    auto &hand{Controller.held};
    XrSpaceLocation location{XR_TYPE_SPACE_LOCATION};
    auto const holds{(Controller.grip != XR_NULL_HANDLE) && XR_SUCCEEDED(xrLocateSpace(Controller.grip, world, frame.predictedDisplayTime, &location)) && tracks(location)};
    // a runtime which doesn't tell where the fingers are from: a hand without a controller is bare
    auto bare{false == holds};
    auto const seen{locateJoints(Controller, Joints, bare)};
    Controller.bare = seen && bare;
    auto const left{&Controller == &controllers.front()};
    if (holds && (false == Controller.bare))
        hand.pose = matrixOf(location.pose);
    auto const grip{(seen && (Controller.bare || (false == holds))) ? GripPose(left, Joints) : std::nullopt};
    if (grip)
        hand.pose = *grip;
    // joints which don't make a hand are none
    hand.tracked = grip || (holds && (false == Controller.bare));
    Controller.trigger = 0.f;
    if (false == hand.tracked)
    {
        Controller.aims = false;
        Controller.clicks = false;
        Controller.clicked = false;
        return;
    }

    bool squeezes{false};
    bool triggers{false};
    auto const squeeze{squeezed(actions.squeeze, Controller.hand, squeezes)};
    Controller.trigger = squeezed(actions.trigger, Controller.hand, triggers);
    hand.closed = ((squeezes && (false == Controller.bare)) || (false == seen)) ? squeeze : HandClosed(Joints);
    // where the thumb and the index finger meet, and how far they did: a bare hand shows it, one on a controller holds as half closed
    // fingers would, and pinches with the trigger
    if (Controller.bare)
    {
        auto const thumb{Joints[hand_joint::thumb + 3]};
        auto const index{Joints[hand_joint::indexFinger + 4]};
        constexpr float apart{0.055f}; // m
        constexpr float together{0.018f};
        hand.fingers = (thumb + index) * 0.5f;
        hand.pinched = std::clamp((apart - glm::distance(thumb, index)) / (apart - together), 0.f, 1.f);
    }
    else
    {
        auto const half{PoseHand(left, {0.4f, 0.4f, 0.4f, 0.4f, 0.4f})};
        hand.fingers = glm::vec3{hand.pose * glm::vec4{(half[hand_joint::thumb + 3] + half[hand_joint::indexFinger + 4]) * 0.5f, 1.f}};
        hand.pinched = Controller.trigger;
    }
    if (false == seen)
    {
        Joints = PoseHand(left, {squeeze, Controller.trigger, squeeze, squeeze, squeeze});
        for (auto &joint : Joints)
            joint = glm::vec3{hand.pose * glm::vec4{joint, 1.f}};
    }
    updateGesture(Controller, Joints);
}

// what the hand makes: the shape it pushes with, and for a bare one the aiming with the index finger and the thumb
void vr_openxr::updateGesture(controller &Controller, hand_joints const &Joints) const
{
    Controller.shape = ShapeOf(Joints, Controller.shape);
    Controller.held.shape = Controller.shape;
    if (false == Controller.bare)
    {
        Controller.aims = false;
        Controller.clicks = false;
        Controller.clicked = false;
        return;
    }
    auto const was{std::exchange(Controller.thumbDown, ThumbDown(Joints, Controller.thumbDown))};
    auto const points{Controller.shape == hand_shape::pointing};
    // a thumb which lay on the fingers from the start presses nothing
    Controller.clicked = points && Controller.aims && Controller.thumbDown && (false == was);
    Controller.clicks = points && Controller.thumbDown && (Controller.clicks || Controller.clicked);
    Controller.aims = points && ((false == Controller.thumbDown) || Controller.clicks);
    auto const knuckle{Joints[hand_joint::indexFinger + 1]};
    auto const tip{Joints[hand_joint::fingers[1].tip]};
    auto const pointer{points ? PointerPose(knuckle, tip, Controller.held.pose) : std::nullopt};
    Controller.tracked = pointer.has_value();
    if (pointer)
        Controller.pose = *pointer;
}

// the fingers drawn around what the hand holds. they go there and back within a moment
void vr_openxr::placeFingers(controller &Controller, hand_joints &Joints) const
{
    if (Controller.atCab.around)
        Controller.around = *Controller.atCab.around;
    constexpr float moment{0.12f}; // s
    auto const step{std::clamp(static_cast<float>(frame.predictedDisplayPeriod) * 1e-9f / moment, 0.f, 1.f)};
    Controller.wrapped = std::clamp(Controller.wrapped + (Controller.atCab.around ? step : -step), 0.f, 1.f);
    if (Controller.wrapped <= 0.f)
        return;
    auto const fitted{PoseHand(&Controller == &controllers.front(), Controller.around)};
    for (std::size_t joint = 0; joint < Joints.size(); ++joint)
        Joints[joint] = glm::mix(Joints[joint], glm::vec3{Controller.held.pose * glm::vec4{fitted[joint], 1.f}}, Controller.wrapped);
}

void vr_openxr::buzz(controller const &Controller) const
{
    if (Controller.atCab.buzz <= 0.f)
        return;
    XrHapticActionInfo info{XR_TYPE_HAPTIC_ACTION_INFO};
    info.action = actions.buzz;
    info.subactionPath = Controller.hand;
    XrHapticVibration vibration{XR_TYPE_HAPTIC_VIBRATION};
    vibration.amplitude = Controller.atCab.buzz;
    vibration.duration = 25'000'000; // ns
    vibration.frequency = XR_FREQUENCY_UNSPECIFIED;
    xrApplyHapticFeedback(session, &info, reinterpret_cast<XrHapticBaseHeader const *>(&vibration));
}

void vr_openxr::placePointer(controller &Controller) const
{
    if (Controller.pointer == nullptr)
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
        Controller.pointer = std::make_unique<TModel3d>();
        Controller.pointer->AppendChildFromGeometry("__root", "none", gfx::vertex_array(), gfx::index_array());
        auto *line{Controller.pointer->AppendChildFromGeometry("__pointer", "__root", vertices, gfx::index_array())};
        // bright by itself, at night too
        line->f4Diffuse = glm::vec4{0.35f, 0.75f, 1.0f, 1.0f};
        line->f4Emision = line->f4Diffuse;
        line->fLight = 10.0f;
        Controller.pointer->Init();
    }
    // the renderers draw it around the head
    Controller.pointer->GetSMRoot()->ReplaceMatrix(glm::translate(glm::mat4{1.f}, glm::vec3(Controller.pose[3]) - Global.viewport_move) * glm::mat4(glm::mat3(Controller.pose)));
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
        held[i].joints = joints[i];
    }
    auto const states{cabHands.Update(held)};
    for (std::size_t i = 0; i < controllers.size(); ++i)
    {
        auto &controller{controllers[i]};
        controller.atCab = states[i];
        buzz(controller);
        if (controller.tracked)
            placePointer(controller);
        if (false == controller.held.tracked)
            continue;
        if (controller.model == nullptr)
            controller.model = std::make_unique<hand_model>();
        placeFingers(controller, joints[i]);
        // the renderers draw it around the head
        for (auto &joint : joints[i])
            joint += controller.atCab.shift - Global.viewport_move;
        controller.model->Place(joints[i]);
    }
}

bool vr_openxr::buttonHeld(controller const &Controller, bool const Primary, bool &Pressed) const
{
    if (Controller.bare)
    {
        // a runtime may make buttons of the gestures of a bare hand, which would work what it only takes or touches
        Pressed = Primary && Controller.clicked;
        return Primary && Controller.clicks;
    }
    XrActionStateGetInfo info{XR_TYPE_ACTION_STATE_GET_INFO};
    info.action = Primary ? actions.primary : actions.secondary;
    info.subactionPath = Controller.hand;
    XrActionStateBoolean state{XR_TYPE_ACTION_STATE_BOOLEAN};
    auto const held{XR_SUCCEEDED(xrGetActionStateBoolean(session, &info, &state)) && (state.isActive == XR_TRUE) && (state.currentState == XR_TRUE)};
    Pressed = held && (state.changedSinceLastSync == XR_TRUE);
    return held;
}

void vr_openxr::updateButtons()
{
    bool pressed{false};
    if (pointing.command != user_command::none)
    {
        if (false == buttonHeld(controllers[pointing.hand], pointing.primary, pressed))
        {
            command_relay const relay;
            relay.post(pointing.command, 0, 0, GLFW_RELEASE, 0);
            pointing.command = user_command::none;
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
            buttonHeld(controllers[hand], primary, pressed);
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
    pointing.hand = Hand;
    pointing.primary = Primary;
    GfxRenderer->Pick_Control_Callback([this, Primary](TSubModel const *control, glm::vec2 const pos) {
        // the answer may come once the headset is off
        if ((pointing.command != user_command::none) || (control == nullptr) || (false == progress.running))
            return;
        if (control->screen_touch_list)
            control->screen_touch_list->emplace_back(pos);
        auto const bindings{CabBindings(simulation::Train->GetLabel(control))};
        pointing.command = Primary ? bindings.primary : bindings.secondary;
        if (pointing.command == user_command::none)
            return;
        command_relay const relay;
        relay.post(pointing.command, 0, 0, GLFW_PRESS, 0);
    });
}

// the headset shows nothing any more: nothing stays pressed, and the view in the window isn't turned by it
void vr_openxr::leaveHands()
{
    cabHands.Release();
    if (pointing.command != user_command::none)
    {
        command_relay const relay;
        relay.post(pointing.command, 0, 0, GLFW_RELEASE, 0);
        pointing.command = user_command::none;
    }
    Global.viewport_move = glm::vec3{0.f};
    Global.viewport_rotate = glm::mat3{1.f};
}

void vr_openxr::begin_frame()
{
    // a frame which didn't get to its end
    finish_frame();
    auto const ran{progress.running};
    pollEvents();
    if (false == progress.running)
    {
        if (ran)
            leaveHands();
        return;
    }
    frame = XrFrameState{XR_TYPE_FRAME_STATE};
    if (false == check(xrWaitFrame(session, nullptr, &frame), "waiting for a frame"))
        return;
    progress.frameBegun = check(xrBeginFrame(session, nullptr), "the start of a frame");
    locateViews();
    updateControllers();
    updateHands();
    updateButtons();
}

bool vr_openxr::acquireImage(eye_state &Eye) const
{
    if ((false == progress.frameBegun) || (frame.shouldRender != XR_TRUE) || Eye.acquired)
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
    if (false == progress.frameBegun)
        return;
    progress.frameBegun = false;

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
    end.layerCount = (drawn && progress.viewsLocated) ? 1 : 0;
    end.layers = layers.data();
    check(xrEndFrame(session, &end), "the end of a frame");
}

std::vector<TModel3d *> vr_openxr::get_render_models()
{
    std::vector<TModel3d *> models;
    for (auto const &controller : controllers)
    {
        if (false == progress.running)
            continue;
        // the hand is enough to see where it is: the pointer shows only while the trigger is pulled or a bare hand aims, before a control is
        // pressed, and not at a lever. without a hand drawn it's all there is
        if (constexpr float aiming{0.05f}; controller.tracked && ((false == controller.held.tracked) || (((controller.trigger > aiming) || controller.aims) && (false == controller.atCab.atLever))))
            models.push_back(controller.pointer.get());
        if (controller.held.tracked && (controller.model != nullptr))
            models.push_back(controller.model->Model());
    }
    return models;
}

glm::mat4 vr_openxr::get_pick_transform()
{
    return controllers[pointing.hand].pose;
}

bool const vr_openxr::registered = vr_interface_factory::get_instance()->register_backend("openxr", vr_openxr::create_func);
