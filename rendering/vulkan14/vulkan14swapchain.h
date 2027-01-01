/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// a window the renderer shows images in: its surface and swapchain, made anew when the window changes size, when the driver
// says the swapchain is out of date, and when vsync or gfx.shadergamma change. a minimized window (0x0) is skipped until
// it comes back

#pragma once

#include "rendering/vulkan14/vulkan14common.h"
#include "rendering/vulkan14/vulkan14passes.h"

#include <algorithm>
#include <optional>

namespace vk14
{

class instance;
class device;

class swapchain
{
  public:
	enum class acquire_result
	{
		ready, // an image to draw into, its acquire semaphore will be signalled
		skipped, // nothing to draw this frame (minimized, made anew, or its surface or swapchain can't be had now and is tried again)
		failed // the device is gone
	};

	swapchain() = default;
	swapchain(swapchain const &) = delete;
	swapchain &operator=(swapchain const &) = delete;
	~swapchain();

	// the surface of the window and, when the window isn't minimized, the swapchain. Frames: frames in flight
	bool create(instance const &Instance, device const &Device, GLFWwindow *Window, std::string const &Name, std::uint32_t const Frames, std::string &Reason);
	// before create(): the most images generated (dlss frame generation) shown with each frame drawn, which the swapchain has room
	// for, and the low latency mode of reflex (0 off, 1 on, 2 boost; where the device has VK_NV_low_latency2)
	void set_generated(std::uint32_t const Count)
	{
		m_extra.capacity = Count;
	}
	void set_low_latency(int const Mode)
	{
		m_reflex.mode = Mode;
	}
	// reflex is on for the swapchain
	bool low_latency() const
	{
		return m_reflex.on && (false == isLent);
	}
	// reflex: the sleep of the driver before the simulation of a frame (once between two presents), Semaphore (a timeline) gets
	// Value when it's over; false: no sleep, nothing to wait for. the main thread only
	bool latency_sleep(VkSemaphore Semaphore, std::uint64_t Value) const;
	// reflex: the point Marker of the frame with the id PresentId reached
	void latency_marker(std::uint64_t PresentId, VkLatencyMarkerNV Marker) const;
	void destroy() noexcept;

	// the image of the frame Frame (index of the frame in flight), and Generated more for the frames generated from it, which are
	// shown before it (as many of them as there is room for, generated_count())
	acquire_result acquire(std::uint32_t const Frame, std::uint32_t const Generated = 0);
	// lent to the thread of the loading screen (vulkan14loading.cpp): the renderer has no images of the window until it's back, the
	// thread acquires them with AcquireLent(). the queue is idle when it goes either way
	void Lend(bool const Lent)
	{
		isLent = Lent;
	}
	bool Lent() const
	{
		return isLent;
	}
	acquire_result AcquireLent(std::uint32_t const Frame)
	{
		return acquireImages(Frame, 0);
	}
	// the window has no size to draw into (minimized); the main thread only, as glfw wants
	bool minimized() const;
	// the image acquired and its view
	VkImage image() const
	{
		return m_images[m_image];
	}
	VkImageView view() const
	{
		return m_views[m_image];
	}
	// a use of the image acquired by a pass (vk14::pass_list); the image starts the frame undefined, after the acquire semaphore
	image_use use(VkImageLayout Layout, VkPipelineStageFlags2 Stage, VkAccessFlags2 Access)
	{
		return image_use{m_images[m_image], VK_IMAGE_ASPECT_COLOR_BIT, &m_states[m_image], Layout, Stage, Access};
	}
	// the semaphore signalled when the image of the frame Frame is acquired
	VkSemaphore acquire_semaphore(std::uint32_t const Frame) const
	{
		return m_semaphores.acquire[Frame * (1 + m_extra.capacity)];
	}
	// the semaphore the presentation of the acquired image waits for
	VkSemaphore present_semaphore() const
	{
		return m_semaphores.present[m_image];
	}
	VkSwapchainKHR handle() const
	{
		return m_swapchain;
	}
	std::uint32_t image_index() const
	{
		return m_image;
	}
	// the result of the presentation of the image: out of date or suboptimal makes the swapchain anew before the next image
	void presented(VkResult const Result);
	// the images acquired for a frame left out aren't presented: they stay acquired and their present semaphores signalled, so the
	// swapchain is made anew before the next image
	void drop_images()
	{
		m_rebuild = true;
	}
	// nothing could be made to wait for the semaphore of the image acquired for the frame Frame: a new one in its place
	void renewAcquireSemaphore(std::uint32_t Frame);
	// the most images of the generated frames it can acquire with an image (as made, within what the program may hold at once)
	std::uint32_t generated_room() const
	{
		return std::min(m_extra.capacity, generatedLimit() - 1);
	}
	// the images acquired for the generated frames of the frame, in the order they are shown
	std::uint32_t generated_count() const
	{
		return static_cast<std::uint32_t>(m_extra.images.size());
	}
	VkImage generated_image(std::uint32_t const Index) const
	{
		return m_images[m_extra.images[Index]];
	}
	VkImageView generated_view(std::uint32_t const Index) const
	{
		return m_views[m_extra.images[Index]];
	}
	std::uint32_t generated_index(std::uint32_t const Index) const
	{
		return m_extra.images[Index];
	}
	image_use generated_use(std::uint32_t const Index, VkImageLayout Layout, VkPipelineStageFlags2 Stage, VkAccessFlags2 Access)
	{
		return image_use{m_images[m_extra.images[Index]], VK_IMAGE_ASPECT_COLOR_BIT, &m_states[m_extra.images[Index]], Layout, Stage, Access};
	}
	VkSemaphore generated_acquire_semaphore(std::uint32_t const Frame, std::uint32_t const Index) const
	{
		return m_semaphores.acquire[Frame * (1 + m_extra.capacity) + 1 + Index];
	}
	VkSemaphore generated_present_semaphore(std::uint32_t const Index) const
	{
		return m_semaphores.present[m_extra.images[Index]];
	}

	GLFWwindow *window() const
	{
		return m_window;
	}
	VkExtent2D extent() const
	{
		return m_made.extent;
	}
	VkFormat format() const
	{
		return m_made.format;
	}
	VkPresentModeKHR present_mode() const
	{
		return m_made.presentmode;
	}
	bool srgb() const
	{
		return m_made.srgb;
	}
	// the images can be copied from (a screenshot of the window as shown)
	bool Readable() const
	{
		return readableImages;
	}

  private:
	// false: no swapchain, Reason says why (m_lost.device: the device is gone, anything else may be tried again); a minimized window
	// gives true with no swapchain
	bool build(std::string &Reason);
	// the surface of the window made anew after it was lost, the swapchain of the old one gone with it
	bool restore_surface(std::string &Reason);
	// what a result of the surface, the swapchain or a present says of them: the device or the surface is lost
	void note_failure(VkResult Result);
	// the views of the images go, their present semaphores are kept till the presentation is done with them (destroy_retired())
	void release_images();
	// the present semaphores of the swapchains before this one, once an image of this one came back from the presentation: the
	// presents queued before it are done by then. all of them with Now
	void destroy_retired(bool Now);
	// whether the swapchain has to be made anew before the next image
	bool outdated() const;
	// the outdated swapchain made anew for acquire(): what acquire() ends with when it can't be had now, nothing when it goes on
	std::optional<acquire_result> rebuildForAcquire();
	// the images of the generated frames of the frame, acquired after the one drawn
	void acquireGenerated(std::uint32_t Frame, std::uint32_t Generated);
	acquire_result acquireImages(std::uint32_t Frame, std::uint32_t Generated);
	// one of them; false: there's none, the ones after it aren't asked for
	bool acquireGeneratedImage(std::uint32_t Frame, std::uint32_t Index);

	instance const *m_instance{nullptr};
	device const *m_device{nullptr};
	GLFWwindow *m_window{nullptr};
	std::string m_name;
	VkSurfaceKHR m_surface{VK_NULL_HANDLE};
	VkSwapchainKHR m_swapchain{VK_NULL_HANDLE};
	struct made_state
	{
		VkFormat format{VK_FORMAT_UNDEFINED};
		VkColorSpaceKHR colorspace{VK_COLOR_SPACE_SRGB_NONLINEAR_KHR};
		VkPresentModeKHR presentmode{VK_PRESENT_MODE_FIFO_KHR};
		VkExtent2D extent{0, 0};
		// the size of the window the swapchain was made for; the swapchain itself may be clamped to the limits of the surface
		glm::ivec2 framebuffer{0, 0};
		// the settings the swapchain was made for
		bool vsync{false};
		bool srgb{false};
	};
	made_state m_made;
	bool readableImages{false};
	bool m_rebuild{false};
	bool isLent{false}; // of the main thread
	struct lost_state
	{
		// the surface was lost and is made anew with the swapchain; the device is gone; the swapchain couldn't be had with the last frame
		// (said in the log once)
		bool surface{false};
		bool device{false};
		bool failing{false};
	};
	lost_state m_lost;

	std::vector<VkImage> m_images;
	// the states of the images for the barriers of the passes
	std::vector<image_state> m_states;
	std::vector<VkImageView> m_views;
	struct semaphore_lists
	{
		// one per image: a semaphore given to the presentation can be reused only once the image comes back
		std::vector<VkSemaphore> present;
		// those of the swapchains before this one: a wait of the queue doesn't say the presentation is done with them (that only
		// VK_KHR_swapchain_maintenance1 tells, which the device isn't made with), an image of this one acquired twice does
		std::vector<VkSemaphore> retired;
		// one per frame in flight (and one more for each generated frame): free again once the frame which waited for it is done
		std::vector<VkSemaphore> acquire;
	};
	semaphore_lists m_semaphores;
	std::size_t m_acquired{0}; // the images acquired from this swapchain so far
	std::uint32_t m_image{0};
	struct generated_images
	{
		// the generated frames: room for them, the images acquired for them in this frame
		std::uint32_t capacity{0};
		std::uint32_t acquirable{1};
		std::uint32_t timeouts{0};
		std::uint32_t skipped{0};
		std::vector<std::uint32_t> images;
	};
	generated_images m_extra;
	// the images a frame may hold with the generated ones: past m_extra.acquirable (moltenvk has 3 images, 2 of them the least it keeps) an
	// acquire may wait without end, so those are acquired with a timeout, and one image is always left to the presentation
	std::uint32_t generatedLimit() const
	{
		return std::max(m_extra.acquirable, m_images.size() > 1 ? static_cast<std::uint32_t>(m_images.size()) - 1 : 1u);
	}
	// the acquires past m_extra.acquirable which timed out in a row; from extra_patience on they are tried once in extra_retry frames
	// (acquireGenerated())
	static constexpr std::uint32_t extra_patience{8};
	static constexpr std::uint32_t extra_retry{120};
	struct reflex_state
	{
		// reflex: asked for, and on for the swapchain made
		int mode{0};
		bool on{false};
	};
	reflex_state m_reflex;
};

} // namespace vk14
