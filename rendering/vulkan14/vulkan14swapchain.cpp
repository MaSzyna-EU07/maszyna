/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "rendering/vulkan14/vulkan14swapchain.h"
#include "application/framebuffersize.h"
#include "application/scriptedinput.h"
#include "rendering/vulkan14/vulkan14commands.h"
#include "rendering/vulkan14/vulkan14instance.h"
#include "rendering/vulkan14/vulkan14device.h"
#include "utilities/globalgraphics.h"

#include <algorithm>
#include <format>
#include <iterator>
#include <string_view>
#include <vector>

namespace vk14
{

namespace
{

char const *present_mode_string(VkPresentModeKHR const Mode)
{
	switch (Mode)
	{
	case VK_PRESENT_MODE_IMMEDIATE_KHR:
		return "immediate";
	case VK_PRESENT_MODE_MAILBOX_KHR:
		return "mailbox";
	case VK_PRESENT_MODE_FIFO_KHR:
		return "fifo";
	case VK_PRESENT_MODE_FIFO_RELAXED_KHR:
		return "fifo relaxed";
	default:
		break;
	}
	return "other";
}

bool is_srgb(VkFormat const Format)
{
	switch (Format)
	{
	case VK_FORMAT_B8G8R8A8_SRGB:
	case VK_FORMAT_R8G8B8A8_SRGB:
	case VK_FORMAT_A8B8G8R8_SRGB_PACK32:
		return true;
	default:
		break;
	}
	return false;
}

// the settings the swapchain follows: vsync, and whether the shaders write gamma themselves (as GLFW_SRGB_CAPABLE in opengl)
bool wanted_vsync()
{
	return Global.VSync;
}

bool wanted_srgb()
{
	return (false == Global.gfx_shadergamma);
}

// the size of the images: the window's, unless the surface says its own
VkExtent2D fit_extent(VkSurfaceCapabilitiesKHR const &Capabilities, int const Width, int const Height)
{
	VkExtent2D extent{static_cast<std::uint32_t>(Width), static_cast<std::uint32_t>(Height)};
	if (Capabilities.currentExtent.width != 0xFFFFFFFFu)
	{
		extent = Capabilities.currentExtent;
	}
	extent.width = std::clamp(extent.width, Capabilities.minImageExtent.width, Capabilities.maxImageExtent.width);
	extent.height = std::clamp(extent.height, Capabilities.minImageExtent.height, Capabilities.maxImageExtent.height);
	return extent;
}

// with the generated frames one image more for each of them: all the images of a frame are acquired at once
std::uint32_t image_count(VkSurfaceCapabilitiesKHR const &Capabilities, std::uint32_t const Generated)
{
	auto imagecount{Capabilities.minImageCount + 1 + Generated};
	if (Capabilities.maxImageCount > 0)
	{
		imagecount = std::min(imagecount, Capabilities.maxImageCount);
	}
	return imagecount;
}

// the format: srgb when the shaders write linear colours (gfx.shadergamma no), as GLFW_SRGB_CAPABLE in opengl
VkSurfaceFormatKHR choose_format(std::vector<VkSurfaceFormatKHR> const &Formats, bool const Srgb, std::string_view const Name)
{
	std::vector<VkFormat> const wanted{Srgb ? std::vector<VkFormat>{VK_FORMAT_B8G8R8A8_SRGB, VK_FORMAT_R8G8B8A8_SRGB, VK_FORMAT_A8B8G8R8_SRGB_PACK32} : std::vector<VkFormat>{VK_FORMAT_B8G8R8A8_UNORM, VK_FORMAT_R8G8B8A8_UNORM, VK_FORMAT_A8B8G8R8_UNORM_PACK32}};
	if ((Formats.size() == 1) && (Formats.front().format == VK_FORMAT_UNDEFINED))
	{
		// any format will do
		return {wanted.front(), VK_COLOR_SPACE_SRGB_NONLINEAR_KHR};
	}
	for (auto const format : wanted)
	{
		if (auto const lookup{std::ranges::find_if(Formats, [format](VkSurfaceFormatKHR const &Entry) { return (Entry.format == format) && (Entry.colorSpace == VK_COLOR_SPACE_SRGB_NONLINEAR_KHR); })}; lookup != Formats.end())
		{
			return *lookup;
		}
	}
	auto const chosen{Formats.front()};
	log_warning(std::format("{}: no {} 8 bit format of the surface, using format {}", Name, (Srgb ? "srgb" : "unorm"), static_cast<int>(chosen.format)));
	return chosen;
}

bool isEightBit(VkFormat const format)
{
	switch (format)
	{
	case VK_FORMAT_B8G8R8A8_SRGB:
	case VK_FORMAT_B8G8R8A8_UNORM:
	case VK_FORMAT_R8G8B8A8_SRGB:
	case VK_FORMAT_R8G8B8A8_UNORM:
		return true;
	default:
		return false;
	}
}

// the presentation: vsync waits for the screen (fifo, always there), without vsync mailbox, or else immediate
VkPresentModeKHR choose_present_mode(std::vector<VkPresentModeKHR> const &Modes, bool const Vsync)
{
	if (Vsync)
	{
		return VK_PRESENT_MODE_FIFO_KHR;
	}
	for (auto const mode : {VK_PRESENT_MODE_MAILBOX_KHR, VK_PRESENT_MODE_IMMEDIATE_KHR})
	{
		if (std::ranges::find(Modes, mode) != Modes.end())
		{
			return mode;
		}
	}
	return VK_PRESENT_MODE_FIFO_KHR;
}

VkCompositeAlphaFlagBitsKHR choose_composite_alpha(VkCompositeAlphaFlagsKHR const Supported)
{
	if ((Supported & VK_COMPOSITE_ALPHA_OPAQUE_BIT_KHR) != 0)
	{
		return VK_COMPOSITE_ALPHA_OPAQUE_BIT_KHR;
	}
	for (auto const alpha : {VK_COMPOSITE_ALPHA_INHERIT_BIT_KHR, VK_COMPOSITE_ALPHA_PRE_MULTIPLIED_BIT_KHR, VK_COMPOSITE_ALPHA_POST_MULTIPLIED_BIT_KHR})
	{
		if ((Supported & alpha) != 0)
		{
			return alpha;
		}
	}
	return VK_COMPOSITE_ALPHA_OPAQUE_BIT_KHR;
}

// reflex (VK_NV_low_latency2) for the swapchain just made; true when it's on
bool turn_on_low_latency(VkDevice const Device, VkSwapchainKHR const Swapchain, int const Level, std::string_view const Name)
{
	VkLatencySleepModeInfoNV mode{};
	mode.sType = VK_STRUCTURE_TYPE_LATENCY_SLEEP_MODE_INFO_NV;
	mode.lowLatencyMode = VK_TRUE;
	mode.lowLatencyBoost = (Level > 1 ? VK_TRUE : VK_FALSE);
	mode.minimumIntervalUs = 0;
	if (auto const latencyresult{vkSetLatencySleepModeNV(Device, Swapchain, &mode)}; latencyresult != VK_SUCCESS)
	{
		log_warning(std::format("{}: reflex can't be turned on ({})", Name, result_string(latencyresult)));
		return false;
	}
	return true;
}

} // namespace

swapchain::~swapchain()
{
	destroy();
}

bool swapchain::create(instance const &Instance, device const &Device, GLFWwindow *Window, std::string const &Name, std::uint32_t const Frames, std::string &Reason)
{
	m_instance = &Instance;
	m_device = &Device;
	m_window = Window;
	m_name = Name;

	if (!VK14_VERIFY(glfwCreateWindowSurface(Instance.handle(), Window, nullptr, &m_surface)))
	{
		m_surface = VK_NULL_HANDLE;
		Reason = "the window of " + Name + " gives no vulkan surface";
		return false;
	}
	Instance.set_object_name(Device.handle(), VK_OBJECT_TYPE_SURFACE_KHR, reinterpret_cast<std::uint64_t>(m_surface), Name + " surface");
#ifdef __APPLE__
	// glfw made the layer anew, at the scale 1
	macos::ApplyFramebufferScale(Window);
#endif

	if (VkBool32 present{VK_FALSE}; !VK14_VERIFY(vkGetPhysicalDeviceSurfaceSupportKHR(Device.physical(), Device.families().graphics, m_surface, &present)) || (present == VK_FALSE))
	{
		Reason = "the gpu can't show images in the window of " + Name;
		return false;
	}

	VkSemaphoreCreateInfo semaphoreinfo{};
	semaphoreinfo.sType = VK_STRUCTURE_TYPE_SEMAPHORE_CREATE_INFO;
	m_semaphores.acquire.assign(Frames * (1 + m_extra.capacity), VK_NULL_HANDLE);
	for (std::uint32_t i = 0; i < m_semaphores.acquire.size(); ++i)
	{
		if (!VK14_VERIFY(vkCreateSemaphore(Device.handle(), &semaphoreinfo, nullptr, &m_semaphores.acquire[i])))
		{
			Reason = "no semaphores for " + Name;
			return false;
		}
		Instance.set_object_name(Device.handle(), VK_OBJECT_TYPE_SEMAPHORE, reinterpret_cast<std::uint64_t>(m_semaphores.acquire[i]), std::format("{} acquire {}", Name, i));
	}

	return build(Reason);
}

bool swapchain::outdated() const
{
	if (m_rebuild || (m_swapchain == VK_NULL_HANDLE) || (m_made.vsync != wanted_vsync()) || (m_made.srgb != wanted_srgb()))
	{
		return true;
	}
	int width{0};
	int height{0};
	GetFramebufferSize(m_window, &width, &height);
	return (width != m_made.framebuffer.x) || (height != m_made.framebuffer.y);
}

bool swapchain::build(std::string &Reason)
{
	auto const physical{m_device->physical()};
	auto const device{m_device->handle()};

	int width{0};
	int height{0};
	GetFramebufferSize(m_window, &width, &height);
	if ((width <= 0) || (height <= 0))
	{
		// minimized: no swapchain of 0x0, the window is skipped until it comes back
		m_rebuild = true;
		return true;
	}

	if (m_lost.surface && (false == restore_surface(Reason)))
	{
		return false;
	}

	VkSurfaceCapabilitiesKHR capabilities{};
	if (auto const result{vkGetPhysicalDeviceSurfaceCapabilitiesKHR(physical, m_surface, &capabilities)}; result != VK_SUCCESS)
	{
		Reason = std::string("the surface of ") + m_name + " can't be queried (" + result_string(result) + ")";
		note_failure(result);
		return false;
	}

	auto const extent{fit_extent(capabilities, width, height)};
	if ((extent.width == 0) || (extent.height == 0))
	{
		m_rebuild = true;
		return true;
	}

	auto const srgb{wanted_srgb()};
	std::uint32_t formatcount{0};
	vkGetPhysicalDeviceSurfaceFormatsKHR(physical, m_surface, &formatcount, nullptr);
	std::vector<VkSurfaceFormatKHR> formats(formatcount);
	vkGetPhysicalDeviceSurfaceFormatsKHR(physical, m_surface, &formatcount, formats.data());
	if (formats.empty())
	{
		Reason = "the surface of " + m_name + " has no formats";
		return false;
	}
	auto const chosen{choose_format(formats, srgb, m_name)};

	auto const vsync{wanted_vsync()};
	std::uint32_t modecount{0};
	vkGetPhysicalDeviceSurfacePresentModesKHR(physical, m_surface, &modecount, nullptr);
	std::vector<VkPresentModeKHR> modes(modecount);
	vkGetPhysicalDeviceSurfacePresentModesKHR(physical, m_surface, &modecount, modes.data());
	auto const presentmode{choose_present_mode(modes, vsync)};

	auto const imagecount{image_count(capabilities, m_extra.capacity)};

	auto const compositealpha{choose_composite_alpha(capabilities.supportedCompositeAlpha)};

	// the images still in use by the frames in flight and the presentation have to be done with before they go
	auto const oldswapchain{m_swapchain};
	if (oldswapchain != VK_NULL_HANDLE)
	{
		std::scoped_lock const lock{m_device->queue_mutex()};
		vkQueueWaitIdle(m_device->graphics_queue());
		release_images();
	}

	VkSwapchainCreateInfoKHR create{};
	create.sType = VK_STRUCTURE_TYPE_SWAPCHAIN_CREATE_INFO_KHR;
	create.surface = m_surface;
	create.minImageCount = imagecount;
	create.imageFormat = chosen.format;
	create.imageColorSpace = chosen.colorSpace;
	create.imageExtent = extent;
	create.imageArrayLayers = 1;
	// drawn into as a colour attachment; the frame is copied into it at the end (flipped, see K8 of the plan)
	create.imageUsage = VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_TRANSFER_DST_BIT;
	// read back only for the screenshots of the diagnostic channel, so that a player's swapchain is made as before; the
	// screenshot copies 4 bytes a pixel, so only the 8 bit formats
	readableImages = (selftest_script("EU07_DIAGNOSTICS_PORT") != nullptr) && ((capabilities.supportedUsageFlags & VK_IMAGE_USAGE_TRANSFER_SRC_BIT) != 0) && isEightBit(chosen.format);
	if (readableImages)
		create.imageUsage |= VK_IMAGE_USAGE_TRANSFER_SRC_BIT;
	create.imageSharingMode = VK_SHARING_MODE_EXCLUSIVE;
	create.preTransform = capabilities.currentTransform;
	create.compositeAlpha = compositealpha;
	create.presentMode = presentmode;
	create.clipped = VK_TRUE;
	create.oldSwapchain = oldswapchain;
	// reflex (VK_NV_low_latency2) is told about the swapchain when it's made
	VkSwapchainLatencyCreateInfoNV latency{};
	latency.sType = VK_STRUCTURE_TYPE_SWAPCHAIN_LATENCY_CREATE_INFO_NV;
	latency.latencyModeEnable = VK_TRUE;
	auto const lowlatency{(m_reflex.mode > 0) && m_device->low_latency_enabled()};
	if (lowlatency)
	{
		create.pNext = &latency;
	}

	VkSwapchainKHR swapchain{VK_NULL_HANDLE};
	auto const created{vkCreateSwapchainKHR(device, &create, nullptr, &swapchain)};
	if (oldswapchain != VK_NULL_HANDLE)
	{
		vkDestroySwapchainKHR(device, oldswapchain, nullptr);
	}
	m_swapchain = VK_NULL_HANDLE;
	if (created != VK_SUCCESS)
	{
		Reason = "the swapchain of " + m_name + " can't be made (" + result_string(created) + ")";
		note_failure(created);
		return false;
	}
	m_swapchain = swapchain;
	m_reflex.on = false;
	if (lowlatency && (vkSetLatencySleepModeNV != nullptr))
	{
		m_reflex.on = turn_on_low_latency(device, m_swapchain, m_reflex.mode, m_name);
	}
	m_made.format = chosen.format;
	m_made.colorspace = chosen.colorSpace;
	m_made.presentmode = presentmode;
	m_made.extent = extent;
	m_made.framebuffer = {width, height};
	m_made.vsync = vsync;
	m_made.srgb = srgb;
	m_rebuild = false;
	m_instance->set_object_name(device, VK_OBJECT_TYPE_SWAPCHAIN_KHR, reinterpret_cast<std::uint64_t>(m_swapchain), m_name + " swapchain");

	std::uint32_t count{0};
	vkGetSwapchainImagesKHR(device, m_swapchain, &count, nullptr);
	m_images.resize(count);
	vkGetSwapchainImagesKHR(device, m_swapchain, &count, m_images.data());
	// the images the program may hold acquired at once (an acquire which waits without end may be done only within them)
	m_extra.acquirable = (count > capabilities.minImageCount ? count - capabilities.minImageCount : 1);
	m_extra.timeouts = 0;
	m_extra.skipped = 0;
	m_states.assign(count, image_state{});

	VkSemaphoreCreateInfo semaphoreinfo{};
	semaphoreinfo.sType = VK_STRUCTURE_TYPE_SEMAPHORE_CREATE_INFO;
	m_views.assign(count, VK_NULL_HANDLE);
	m_semaphores.present.assign(count, VK_NULL_HANDLE);
	for (std::uint32_t i = 0; i < count; ++i)
	{
		VkImageViewCreateInfo view{};
		view.sType = VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO;
		view.image = m_images[i];
		view.viewType = VK_IMAGE_VIEW_TYPE_2D;
		view.format = m_made.format;
		view.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};
		if (!VK14_VERIFY(vkCreateImageView(device, &view, nullptr, &m_views[i])) || !VK14_VERIFY(vkCreateSemaphore(device, &semaphoreinfo, nullptr, &m_semaphores.present[i])))
		{
			Reason = "the images of the swapchain of " + m_name + " can't be used";
			return false;
		}
		m_instance->set_object_name(device, VK_OBJECT_TYPE_IMAGE, reinterpret_cast<std::uint64_t>(m_images[i]), std::format("{} image {}", m_name, i));
		m_instance->set_object_name(device, VK_OBJECT_TYPE_SEMAPHORE, reinterpret_cast<std::uint64_t>(m_semaphores.present[i]), std::format("{} present {}", m_name, i));
	}

	log_info(std::format("swapchain of {}: {}x{}, {} images, {} format {}, present mode {}{}", m_name, m_made.extent.width, m_made.extent.height, count, (is_srgb(m_made.format) ? "srgb" : "unorm"), static_cast<int>(m_made.format), present_mode_string(m_made.presentmode), (m_made.vsync ? " (vsync)" : "")));
	return true;
}

std::optional<swapchain::acquire_result> swapchain::rebuildForAcquire()
{
	if (std::string reason; false == build(reason))
	{
		if (m_lost.device)
		{
			log_error(reason);
			return acquire_result::failed;
		}
		// a surface or a swapchain which can't be had now (lost, or the window changed meanwhile) is tried again with the next
		// frame, the window isn't drawn till then. said once
		if (false == m_lost.failing)
		{
			log_warning(reason + ", trying again with the next frames");
			m_lost.failing = true;
		}
		m_rebuild = true;
		return acquire_result::skipped;
	}
	if (m_lost.failing && (m_swapchain != VK_NULL_HANDLE))
	{
		log_info(m_name + ": the swapchain is back");
		m_lost.failing = false;
	}
	return std::nullopt;
}

bool swapchain::acquireGeneratedImage(std::uint32_t const Frame, std::uint32_t const Index)
{
	// the images held are this frame's: the one drawn and the generated ones so far. past those the swapchain keeps free for
	// the program, a timeout (the valid usage of vkAcquireNextImageKHR), and none in time leaves the frame with fewer
	constexpr std::uint64_t wait{50'000'000}; // ns
	auto const guaranteed{1 + Index < m_extra.acquirable};
	std::uint32_t image{0};
	auto const extra{vkAcquireNextImageKHR(m_device->handle(), m_swapchain, guaranteed ? UINT64_MAX : wait, generated_acquire_semaphore(Frame, Index), VK_NULL_HANDLE, &image)};
	if ((extra == VK_TIMEOUT) || (extra == VK_NOT_READY))
	{
		++m_extra.timeouts;
		if (m_extra.timeouts == extra_patience)
		{
			log_info(std::format("{}: the swapchain gave no image for a generated frame {} times in a row, it's asked again once in {} frames", m_name, extra_patience, extra_retry));
		}
		return false;
	}
	if (false == guaranteed)
	{
		m_extra.timeouts = 0;
	}
	if ((extra != VK_SUCCESS) && (extra != VK_SUBOPTIMAL_KHR))
	{
		m_rebuild = true;
		return false;
	}
	if (extra == VK_SUBOPTIMAL_KHR)
	{
		m_rebuild = true;
	}
	m_states[image] = image_state{VK_IMAGE_LAYOUT_UNDEFINED, VK_PIPELINE_STAGE_2_COLOR_ATTACHMENT_OUTPUT_BIT, VK_ACCESS_2_NONE};
	m_extra.images.push_back(image);
	return true;
}

// the images of the generated frames, shown before the one drawn; the swapchain has one image more for each of them, so the
// images of a frame can all be acquired. one which can't be had leaves fewer of them
void swapchain::acquireGenerated(std::uint32_t const Frame, std::uint32_t const Generated)
{
	auto room{std::min(std::min(Generated, m_extra.capacity), generatedLimit() - 1)};
	if (m_extra.timeouts >= extra_patience)
	{
		// a surface which keeps the image to itself would cost the wait in every frame: past the images it keeps free it's asked
		// only once in a while
		++m_extra.skipped;
		if (m_extra.skipped < extra_retry)
		{
			room = std::min(room, m_extra.acquirable - 1);
		}
		else
		{
			m_extra.skipped = 0;
		}
	}
	for (std::uint32_t i = 0; i < room; ++i)
	{
		if (false == acquireGeneratedImage(Frame, i))
		{
			break;
		}
	}
}

swapchain::acquire_result swapchain::acquire(std::uint32_t const Frame, std::uint32_t const Generated)
{
	return isLent ? acquire_result::skipped : acquireImages(Frame, Generated);
}

swapchain::acquire_result swapchain::acquireImages(std::uint32_t const Frame, std::uint32_t const Generated)
{
	m_extra.images.clear();
	if (outdated())
	{
		if (auto const ended{rebuildForAcquire()}; ended.has_value())
		{
			return *ended;
		}
	}
	if ((m_swapchain == VK_NULL_HANDLE) || m_rebuild)
	{
		return acquire_result::skipped;
	}

	auto const result{vkAcquireNextImageKHR(m_device->handle(), m_swapchain, UINT64_MAX, acquire_semaphore(Frame), VK_NULL_HANDLE, &m_image)};
	if ((result == VK_SUCCESS) || (result == VK_SUBOPTIMAL_KHR))
	{
		// what the image held is of no use; its use waits for the acquire semaphore, which the submit waits for at the colour output
		if (m_states.size() < m_images.size())
		{
			m_states.resize(m_images.size());
		}
		m_states[m_image] = image_state{VK_IMAGE_LAYOUT_UNDEFINED, VK_PIPELINE_STAGE_2_COLOR_ATTACHMENT_OUTPUT_BIT, VK_ACCESS_2_NONE};
		++m_acquired;
		destroy_retired(false);
	}
	if ((result == VK_SUCCESS) || (result == VK_SUBOPTIMAL_KHR))
	{
		acquireGenerated(Frame, Generated);
	}
	using enum acquire_result;
	switch (result)
	{
	case VK_SUCCESS:
		return ready;
	case VK_SUBOPTIMAL_KHR:
		// the image is acquired and its semaphore will be signalled, so it's drawn and shown; the swapchain is made anew after
		m_rebuild = true;
		return ready;
	case VK_ERROR_OUT_OF_DATE_KHR:
		m_rebuild = true;
		return skipped;
	case VK_ERROR_DEVICE_LOST:
		log_error(std::string("vkAcquireNextImageKHR of ") + m_name + " failed with " + result_string(result));
		return failed;
	default:
		break;
	}
	// the surface lost, the exclusive fullscreen taken away and the like: the swapchain (with its surface, when that's what is lost) is
	// made anew for the next frame, as build() does when it fails. said once
	if (false == m_lost.failing)
	{
		log_warning(std::string("vkAcquireNextImageKHR of ") + m_name + " failed with " + result_string(result) + ", the swapchain is made anew");
		m_lost.failing = true;
	}
	note_failure(result);
	m_rebuild = true;
	return acquire_result::skipped;
}

bool swapchain::minimized() const
{
	if (m_window == nullptr)
	{
		return true;
	}
	int width{0};
	int height{0};
	GetFramebufferSize(m_window, &width, &height);
	return (width <= 0) || (height <= 0);
}

void swapchain::note_failure(VkResult const Result)
{
	if (Result == VK_ERROR_DEVICE_LOST)
	{
		m_lost.device = true;
	}
	else if (Result == VK_ERROR_SURFACE_LOST_KHR)
	{
		m_lost.surface = true;
	}
}

bool swapchain::restore_surface(std::string &Reason)
{
	auto const device{m_device->handle()};
	// the swapchain goes before its surface, once the frames in flight and the presentation are done with its images
	if (m_swapchain != VK_NULL_HANDLE)
	{
		std::scoped_lock const lock{m_device->queue_mutex()};
		vkQueueWaitIdle(m_device->graphics_queue());
		release_images();
		vkDestroySwapchainKHR(device, m_swapchain, nullptr);
		m_swapchain = VK_NULL_HANDLE;
	}
	if (m_surface != VK_NULL_HANDLE)
	{
		vkDestroySurfaceKHR(m_instance->handle(), m_surface, nullptr);
		m_surface = VK_NULL_HANDLE;
	}
	if (auto const result{glfwCreateWindowSurface(m_instance->handle(), m_window, nullptr, &m_surface)}; result != VK_SUCCESS)
	{
		m_surface = VK_NULL_HANDLE;
		Reason = "the window of " + m_name + " gives no vulkan surface (" + result_string(result) + ")";
		note_failure(result);
		return false;
	}
	m_instance->set_object_name(device, VK_OBJECT_TYPE_SURFACE_KHR, reinterpret_cast<std::uint64_t>(m_surface), m_name + " surface");
#ifdef __APPLE__
	macos::ApplyFramebufferScale(m_window);
#endif
	VkBool32 present{VK_FALSE};
	if (auto const result{vkGetPhysicalDeviceSurfaceSupportKHR(m_device->physical(), m_device->families().graphics, m_surface, &present)}; (result != VK_SUCCESS) || (present == VK_FALSE))
	{
		Reason = "the gpu can't show images in the window of " + m_name;
		note_failure(result);
		return false;
	}
	m_lost.surface = false;
	return true;
}

bool swapchain::latency_sleep(VkSemaphore const Semaphore, std::uint64_t const Value) const
{
	if ((false == low_latency()) || (m_swapchain == VK_NULL_HANDLE) || (vkLatencySleepNV == nullptr))
	{
		return false;
	}
	// minimized: nothing is presented, the driver has nothing to measure (the main thread, as glfw wants)
	if (minimized())
	{
		return false;
	}
	VkLatencySleepInfoNV info{};
	info.sType = VK_STRUCTURE_TYPE_LATENCY_SLEEP_INFO_NV;
	info.signalSemaphore = Semaphore;
	info.value = Value;
	return (vkLatencySleepNV(m_device->handle(), m_swapchain, &info) == VK_SUCCESS);
}

void swapchain::latency_marker(std::uint64_t const PresentId, VkLatencyMarkerNV const Marker) const
{
	if ((false == low_latency()) || (m_swapchain == VK_NULL_HANDLE) || (vkSetLatencyMarkerNV == nullptr))
	{
		return;
	}
	VkSetLatencyMarkerInfoNV info{};
	info.sType = VK_STRUCTURE_TYPE_SET_LATENCY_MARKER_INFO_NV;
	info.presentID = PresentId;
	info.marker = Marker;
	vkSetLatencyMarkerNV(m_device->handle(), m_swapchain, &info);
}

void swapchain::presented(VkResult const Result)
{
	if ((Result == VK_SUBOPTIMAL_KHR) || (Result == VK_ERROR_OUT_OF_DATE_KHR) || (Result == VK_ERROR_SURFACE_LOST_KHR) || (Result == VK_ERROR_FULL_SCREEN_EXCLUSIVE_MODE_LOST_EXT))
	{
		m_rebuild = true;
	}
	note_failure(Result);
}

void swapchain::release_images()
{
	auto const device{m_device != nullptr ? m_device->handle() : VK_NULL_HANDLE};
	if (device == VK_NULL_HANDLE)
	{
		return;
	}
	for (auto view : m_views)
	{
		if (view != VK_NULL_HANDLE)
		{
			vkDestroyImageView(device, view, nullptr);
		}
	}
	// the presentation may still wait for the semaphores after the queue is idle: kept till an image of the next swapchain comes back
	std::ranges::copy_if(m_semaphores.present, std::back_inserter(m_semaphores.retired), [](VkSemaphore const Semaphore) { return Semaphore != VK_NULL_HANDLE; });
	m_acquired = 0;
	m_views.clear();
	m_semaphores.present.clear();
	m_images.clear();
	m_states.clear();
}

void swapchain::renewAcquireSemaphore(std::uint32_t const Frame)
{
	VkSemaphoreCreateInfo info{};
	info.sType = VK_STRUCTURE_TYPE_SEMAPHORE_CREATE_INFO;
	VkSemaphore fresh{VK_NULL_HANDLE};
	if (!VK14_VERIFY(vkCreateSemaphore(m_device->handle(), &info, nullptr, &fresh)))
	{
		return;
	}
	// the acquire may still be about to signal the old one: it goes with the present semaphores
	auto &semaphore{m_semaphores.acquire[Frame * (1 + m_extra.capacity)]};
	m_semaphores.retired.push_back(semaphore);
	semaphore = fresh;
}

void swapchain::destroy_retired(bool const Now)
{
	// an image acquired more times than the swapchain has of them was acquired twice, and so came back from a present queued after
	// those of the swapchains before
	if (m_semaphores.retired.empty() || ((false == Now) && (m_acquired <= m_images.size())))
	{
		return;
	}
	auto const device{m_device != nullptr ? m_device->handle() : VK_NULL_HANDLE};
	if (device == VK_NULL_HANDLE)
	{
		return;
	}
	for (auto const semaphore : m_semaphores.retired)
	{
		vkDestroySemaphore(device, semaphore, nullptr);
	}
	m_semaphores.retired.clear();
}

void swapchain::destroy() noexcept
{
	// everything goes at once here, so the present semaphores aren't kept for later like in release_images(): nothing to allocate,
	// which the destructor can't afford
	if (auto const device{m_device != nullptr ? m_device->handle() : VK_NULL_HANDLE}; device != VK_NULL_HANDLE)
	{
		for (auto const view : m_views)
		{
			if (view != VK_NULL_HANDLE)
			{
				vkDestroyImageView(device, view, nullptr);
			}
		}
		for (auto const semaphore : m_semaphores.present)
		{
			if (semaphore != VK_NULL_HANDLE)
			{
				vkDestroySemaphore(device, semaphore, nullptr);
			}
		}
		for (auto const semaphore : m_semaphores.retired)
		{
			vkDestroySemaphore(device, semaphore, nullptr);
		}
		if (m_swapchain != VK_NULL_HANDLE)
		{
			vkDestroySwapchainKHR(device, m_swapchain, nullptr);
		}
		for (auto semaphore : m_semaphores.acquire)
		{
			if (semaphore != VK_NULL_HANDLE)
			{
				vkDestroySemaphore(device, semaphore, nullptr);
			}
		}
	}
	m_acquired = 0;
	m_views.clear();
	m_semaphores.present.clear();
	m_semaphores.retired.clear();
	m_images.clear();
	m_states.clear();
	m_swapchain = VK_NULL_HANDLE;
	m_semaphores.acquire.clear();
	m_extra.images.clear();
	if ((m_surface != VK_NULL_HANDLE) && (m_instance != nullptr) && (m_instance->handle() != VK_NULL_HANDLE))
	{
		vkDestroySurfaceKHR(m_instance->handle(), m_surface, nullptr);
	}
	m_surface = VK_NULL_HANDLE;
	m_window = nullptr;
}

} // namespace vk14
