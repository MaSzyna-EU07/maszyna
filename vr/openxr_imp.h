#pragma once
#include "vr_interface.h"
#include "rendering/common/vrview.h"
#include "vr/cabbindings.h"
#include "vr/cabhands.h"
#include "vr/handmodel.h"
#include "input/command.h"

#ifdef _WIN32
#include <windows.h>
#include <unknwn.h>
#define XR_USE_PLATFORM_WIN32
#define XR_USE_GRAPHICS_API_OPENGL
#endif
#ifdef WITH_VULKAN
#ifndef VK_NO_PROTOTYPES
#define VK_NO_PROTOTYPES
#endif
#include <vulkan/vulkan.h>
#define XR_USE_GRAPHICS_API_VULKAN
#endif
#include <openxr/openxr.h>
#include <openxr/openxr_platform.h>

#include <array>
#include <chrono>
#include <memory>
#include <string>
#include <utility>
#include <vector>

// the vr headset through openxr: whichever runtime is set as the active one on the machine (steamvr, the one of the headset). the
// runtime owns the images the headset shows; the renderer copies the images of the eyes into them
class vr_openxr : public vr_interface
{
public:
    vr_openxr();
    vr_openxr(vr_openxr const &) = delete;
    vr_openxr &operator=(vr_openxr const &) = delete;
    ~vr_openxr() override;

    bool StartOpenGL() override;
    std::vector<std::string> VulkanInstanceExtensions() override;
    VkPhysicalDevice_T *VulkanDevice(VkInstance_T *Instance) override;
    std::vector<std::string> VulkanDeviceExtensions() override;
    bool StartVulkan(vr_vulkan_device const &Device) override;

    viewport_proj_config get_proj_config(eye_e) override;
    glm::ivec2 get_target_size() override;
    glm::mat3 WindowView(float Aspect) override;
    void begin_frame() override;
    bool Running() const override { return progress.running; }
    void submit(eye_e, unsigned int Framebuffer) override;
    std::uint64_t VulkanTarget(eye_e Eye) override;
    std::vector<TModel3d *> get_render_models() override;
    TModel3d *get_hiddenarea_mesh(eye_e) override;
    glm::mat4 get_pick_transform() override;
    void finish_frame() override;

    static std::unique_ptr<vr_interface> create_func();

private:
    // the image chain of an eye, and the area of it the headset doesn't show
    struct eye_state
    {
        XrSwapchain swapchain{XR_NULL_HANDLE};
        std::vector<std::uint64_t> images; // VkImage, or the name of an opengl texture
        std::uint32_t image{0};
        bool acquired{false};
        std::unique_ptr<TModel3d> hiddenArea;
        bool hiddenAreaMade{false};
        std::vector<glm::vec2> hiddenTriangles; // of the area, in the picture
    };
    struct controller
    {
        XrPath hand{XR_NULL_PATH};
        XrSpace aim{XR_NULL_HANDLE};
        glm::mat4 pose{1.f};
        bool tracked{false};
        std::unique_ptr<TModel3d> pointer;
        // the hand which holds it, or the bare hand the headset sees
        XrSpace grip{XR_NULL_HANDLE};
        XrHandTrackerEXT tracker{XR_NULL_HANDLE};
        cab_hands::hand held;
        float trigger{0.f}; // how far it's pulled, from 0 to 1
        bool bare{false}; // there's no controller in the hand
        hand_shape shape{hand_shape::other};
        // a bare hand which points clicks with its thumb: raised to aim, down to press
        bool thumbDown{false};
        bool aims{false};
        bool clicks{false};
        bool clicked{false}; // in this frame
        float wrapped{0.f}; // how far the fingers drawn went from where they are to around what the hand holds, from 0 to 1
        finger_bends around{};
        cab_hands::state atCab;
        std::unique_ptr<hand_model> model;
    };

    // whether the call went well; what failed goes to the log
    bool check(XrResult Result, char const *What) const;
    template <class Function> Function load(char const *Name) const;
    bool createInstance();
    bool createActions();
    // the buttons of the controllers of Profile; where they point, where they're held and their vibration are added to each
    void suggestBindings(char const *Profile, std::vector<std::pair<XrAction, char const *>> const &Buttons) const;
    // the session on the graphics api of Binding, the spaces and the images of the eyes, in the first of Formats the runtime has
    bool startSession(void const *Binding, std::vector<std::int64_t> const &Formats);
    bool createSwapchain(eye_state &Eye, std::int64_t Format) const;
    void pollEvents();
    void changeState(XrSessionState State);
    void locateViews();
    void updateControllers();
    void createTrackers();
    void updateHands();
    void leaveHands();
    // the joints of the hand as the headset sees them, false when it doesn't
    bool locateJoints(controller const &Controller, hand_joints &Joints, bool &Bare) const;
    void updateHand(controller &Controller, hand_joints &Joints) const;
    void updateGesture(controller &Controller, hand_joints const &Joints) const;
    void placeFingers(controller &Controller, hand_joints &Joints) const;
    void placePointer(controller &Controller) const;
    float squeezed(XrAction Action, XrPath Hand, bool &Active) const;
    void buzz(controller const &Controller) const;
    void updateButtons();
    void pressButton(std::size_t Hand, bool Primary);
    bool buttonHeld(controller const &Controller, bool Primary, bool &Pressed) const;
    // the next image of the eye, waited for; false when the frame isn't shown
    bool acquireImage(eye_state &Eye) const;
    std::unique_ptr<TModel3d> createHiddenArea(eye_e Eye);

    // what the runtime of the headset offers
    struct extension_set {
        [[maybe_unused]] bool opengl{false}; // read only where the game is built with opengl
        bool vulkan{false};
        bool visibilityMask{false};
        bool handTracking{false};
        bool handSource{false};
        PFN_xrLocateHandJointsEXT locateHandJoints{nullptr};
    };
    struct session_progress {
        bool running{false};
        bool frameBegun{false};
        bool viewsLocated{false};
    };
    struct action_set {
        XrActionSet set{XR_NULL_HANDLE};
        XrAction primary{XR_NULL_HANDLE};
        XrAction secondary{XR_NULL_HANDLE};
        XrAction aim{XR_NULL_HANDLE};
        XrAction grip{XR_NULL_HANDLE};
        XrAction squeeze{XR_NULL_HANDLE};
        XrAction trigger{XR_NULL_HANDLE};
        XrAction buzz{XR_NULL_HANDLE};
    };
    // the hand which points, and what its button does now
    struct active_pointer {
        std::size_t hand{1};
        bool primary{true};
        user_command command{user_command::none};
    };

    XrInstance instance{XR_NULL_HANDLE};
    XrSystemId system{XR_NULL_SYSTEM_ID};
    XrSession session{XR_NULL_HANDLE};
    XrSpace world{XR_NULL_HANDLE}; // where the headset was at the start (or was centred to), standing or sitting
    XrSpace head{XR_NULL_HANDLE};
    extension_set offered;
    bool usesVulkan{false};
    glm::ivec2 targetSize{0};

    session_progress progress;
    XrFrameState frame{XR_TYPE_FRAME_STATE};
    std::array<XrView, 2> views{};
    glm::mat4 headPose{1.f};
    gfx::vr_window window;
    bool windowKnowsEye{false};
    std::chrono::steady_clock::time_point windowShown{std::chrono::steady_clock::now()};
    std::array<eye_state, 2> eyes;

    action_set actions;
    std::array<controller, 2> controllers; // the left and the right one
    cab_hands cabHands;
    active_pointer pointing;

    static bool const registered;
};
