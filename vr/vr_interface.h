#pragma once
#include "vehicle/Camera.h"
#include "utilities/stringhash.h"
#include "model/Model3d.h"
#include "model/Texture.h"

#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <vector>

// the objects of the vulkan api, named as the vulkan headers name them (this header doesn't include them)
struct VkInstance_T;
struct VkPhysicalDevice_T;
struct VkDevice_T;

// the device the vulkan renderer draws with, and the family of its graphics queue (the first one of it)
struct vr_vulkan_device
{
    VkInstance_T *instance{nullptr};
    VkPhysicalDevice_T *physicalDevice{nullptr};
    VkDevice_T *device{nullptr};
    std::uint32_t queueFamily{0};
};

class vr_interface
{
public:
    enum class eye_e : std::size_t {
        eye_left,
        eye_right
    };
    using enum eye_e;

    virtual viewport_proj_config get_proj_config(eye_e) = 0;
    virtual TModel3d* get_hiddenarea_mesh(eye_e) = 0;
    virtual glm::ivec2 get_target_size() = 0;
    // the picture of the left eye as the window of the proportions Aspect shows it, once a frame (gfx::vr_window::View())
    virtual glm::mat3 WindowView(float Aspect) = 0;
    virtual void begin_frame() = 0;
    // the headset shows the pictures of the eyes: from the start of its session till it ends or the headset is lost. the game goes on in
    // the window otherwise, with the view of the window
    virtual bool Running() const = 0;
    // the opengl renderer: the headset takes the images of the context current now, false when it can't; then the picture of an eye
    // in Framebuffer, of the target size
    virtual bool StartOpenGL() = 0;
    virtual void submit(eye_e, unsigned int Framebuffer) = 0;
    // the vulkan renderer: the extensions the instance and the device are made with, the gpu of the headset (null: not known), and the
    // device once it's made, false when the headset can't take its images
    virtual std::vector<std::string> VulkanInstanceExtensions() = 0;
    virtual VkPhysicalDevice_T *VulkanDevice(VkInstance_T *Instance) = 0;
    virtual std::vector<std::string> VulkanDeviceExtensions() = 0;
    virtual bool StartVulkan(vr_vulkan_device const &Device) = 0;
    // the image (VkImage) of the headset the picture of an eye goes to in this frame, of the target size, 8 bits a channel in srgb, its
    // first row the top one; its content isn't kept, and it's handed back in VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL by finish_frame(),
    // once the commands went to the queue. 0: the frame isn't shown
    virtual std::uint64_t VulkanTarget(eye_e Eye) = 0;
    virtual std::vector<TModel3d*> get_render_models() = 0;
    virtual glm::mat4 get_pick_transform() = 0;
    virtual void finish_frame() = 0;
    virtual ~vr_interface() = 0;
};

class vr_interface_factory
{
public:
    using create_method = std::function<std::unique_ptr<vr_interface>()>;

    bool register_backend(const std::string &backend, create_method func);
    std::unique_ptr<vr_interface> create(const std::string &name);

    static vr_interface_factory* get_instance();

private:
    std::unordered_map<std::string, create_method, string_hash, std::equal_to<>> backends;
};
