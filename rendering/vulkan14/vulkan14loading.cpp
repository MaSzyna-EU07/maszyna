/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the main window lent to the thread of the loading screen (gfx::loading_canvas): the thread draws the user interface to the images of
// its swapchain with the device of the renderer, with command buffers, a ring and images of its own. the renderer leaves the window out
// of its frames meanwhile, as one which is minimized; the queue is shared (device::queue_mutex())

#include "stdafx.h"
#include "rendering/vulkan14/vulkan14context.h"
#include "rendering/vulkan14/vulkan14commands.h"
#include "rendering/common/loadingcanvas.h"
#include "imgui/imgui.h"

namespace
{

// the vertices and the indices of the loading screen in a frame
constexpr VkDeviceSize ringSize{4 * 1024 * 1024};

// the parts of the renderer the thread uses, each of which may be used by any thread
struct Parts
{
	vk14::device const &device;
	vk14::allocator &memory;
	vk14::samplers const &sampling;
	vk14::shader_library &shaders;
	vk14::pipeline_library &pipelines;
	vk14::swapchain &window;
	std::uint32_t frames;
};

class Canvas final : public gfx::loading_canvas
{
  public:
	explicit Canvas(Parts const &rendererParts) : parts{rendererParts} { parts.window.Lend(true); }
	Canvas(Canvas const &) = delete;
	Canvas &operator=(Canvas const &) = delete;
	~Canvas() override;

	// main thread; false: Reason says why it can't draw
	bool Create(std::string &reason);

	bool Begin() override { return imgui.Init(); }
	void End() override
	{
		waitForFrames();
		imgui.destroy();
	}
	std::uint64_t MakeImage(std::uint8_t const *Rgba, int Width, int Height, bool Srgb) override
	{
		imgui_renderer::image_options options;
		options.srgb = Srgb;
		return imgui.Create_Image(Rgba, Width, Height, options);
	}
	glm::ivec2 BeginFrame() override;
	void EndFrame(ImDrawData *Data) override;

  private:
	struct Frame
	{
		VkCommandPool pool{VK_NULL_HANDLE};
		VkCommandBuffer buffer{VK_NULL_HANDLE};
		VkFence done{VK_NULL_HANDLE};
		std::uint64_t number{0};
		bool isSubmitted{false}; // or the fence would never come
	};

	void waitForFrame(Frame const &frame) const;
	void waitForFrames() const;
	void drawWindow(ImDrawData const *data);
	void record(Frame const &frame, bool uploaded, bool drawn) const;
	bool submit(Frame const &frame, std::uint32_t slot) const;
	// a frame which couldn't be submitted left out: its uploads alone go, and the semaphore of its image is waited for
	bool skip(Frame const &frame, std::uint32_t slot, bool uploaded) const;

	Parts parts;
	std::vector<Frame> frames;
	std::uint64_t number{1}; // of the frame being made
	bool isFailed{false}; // the queue takes nothing any more
	vk14::deletion_queue deletions;
	vk14::uploader uploads;
	vk14::image_table images;
	vk14::frame_ring ring;
	vk14::resources resources;
	vk14::command_stream copies;
	vk14::command_stream draws;
	vk14::imgui_backend imgui;
};

bool Canvas::Create(std::string &reason)
{
	auto const device{parts.device.handle()};
	uploads.init(parts.memory, deletions, parts.device.physical());
	if (false == ring.create(parts.memory, ringSize, parts.frames, VK_BUFFER_USAGE_VERTEX_BUFFER_BIT | VK_BUFFER_USAGE_INDEX_BUFFER_BIT, "loading screen ring"))
	{
		reason = "no memory for its frames";
		return false;
	}
	for (std::uint32_t slot{0}; slot < parts.frames; ++slot)
	{
		auto &frame{frames.emplace_back()};
		VkCommandPoolCreateInfo pool{};
		pool.sType = VK_STRUCTURE_TYPE_COMMAND_POOL_CREATE_INFO;
		pool.flags = VK_COMMAND_POOL_CREATE_TRANSIENT_BIT;
		pool.queueFamilyIndex = parts.device.families().graphics;
		VkFenceCreateInfo fence{};
		fence.sType = VK_STRUCTURE_TYPE_FENCE_CREATE_INFO;
		fence.flags = VK_FENCE_CREATE_SIGNALED_BIT;
		if (!VK14_VERIFY(vkCreateCommandPool(device, &pool, nullptr, &frame.pool)) || !VK14_VERIFY(vkCreateFence(device, &fence, nullptr, &frame.done)))
		{
			reason = "no command pool or fence";
			return false;
		}
		VkCommandBufferAllocateInfo buffer{};
		buffer.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO;
		buffer.commandPool = frame.pool;
		buffer.level = VK_COMMAND_BUFFER_LEVEL_PRIMARY;
		buffer.commandBufferCount = 1;
		if (!VK14_VERIFY(vkAllocateCommandBuffers(device, &buffer, &frame.buffer)))
		{
			reason = "no command buffer";
			return false;
		}
	}
	resources.gpu = &parts.device;
	resources.memory = &parts.memory;
	resources.uploads = &uploads;
	resources.deletions = &deletions;
	resources.sampling = &parts.sampling;
	resources.images = &images;
	return imgui.create(resources, parts.shaders, parts.pipelines, ring, reason);
}

Canvas::~Canvas()
{
	auto const device{parts.device.handle()};
	waitForFrames();
	imgui.destroy();
	uploads.reset();
	images.clear();
	deletions.flush();
	for (auto const &frame : frames)
	{
		vkDestroyFence(device, frame.done, nullptr);
		vkDestroyCommandPool(device, frame.pool, nullptr);
	}
	parts.window.Lend(false);
}

void Canvas::waitForFrames() const
{
	for (auto const &frame : frames)
		waitForFrame(frame);
}

void Canvas::waitForFrame(Frame const &frame) const
{
	if (frame.isSubmitted)
		VK14_VERIFY(vkWaitForFences(parts.device.handle(), 1, &frame.done, VK_TRUE, UINT64_MAX));
}

glm::ivec2 Canvas::BeginFrame()
{
	auto const slot{static_cast<std::uint32_t>(number % frames.size())};
	auto const &frame{frames[slot]};
	waitForFrame(frame);
	deletions.collect(frame.number);
	if (isFailed)
		return {0, 0};
	if (parts.window.AcquireLent(slot) != vk14::swapchain::acquire_result::ready)
		return {0, 0};
	ring.begin_frame(slot);
	copies.clear();
	uploads.begin_frame(&copies, number);
	imgui.BeginFrame();
	auto const extent{parts.window.extent()};
	return {static_cast<int>(extent.width), static_cast<int>(extent.height)};
}

void Canvas::EndFrame(ImDrawData *const Data)
{
	auto const slot{static_cast<std::uint32_t>(number % frames.size())};
	auto &frame{frames[slot]};
	drawWindow(Data);
	auto const uploaded{uploads.end_frame()};
	record(frame, uploaded, true);
	ring.flush();
	frame.number = number;
	++number;
	frame.isSubmitted = submit(frame, slot);
	if (false == frame.isSubmitted)
	{
		// the semaphore of the image acquired is signalled still, and can't be given to another acquire before something waits for it
		frame.isSubmitted = skip(frame, slot, uploaded);
		if (false == frame.isSubmitted)
		{
			// the renderer acquires with the semaphores of the window once it has it back
			parts.window.renewAcquireSemaphore(slot);
			isFailed = true;
		}
		parts.window.drop_images();
	}
}

void Canvas::drawWindow(ImDrawData const *const data)
{
	auto &window{parts.window};
	draws.clear();
	vk14::barriers(&draws, {window.use(VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL, VK_PIPELINE_STAGE_2_COLOR_ATTACHMENT_OUTPUT_BIT,
	                                   VK_ACCESS_2_COLOR_ATTACHMENT_WRITE_BIT | VK_ACCESS_2_COLOR_ATTACHMENT_READ_BIT)});
	VkRenderingAttachmentInfo attachment{};
	attachment.sType = VK_STRUCTURE_TYPE_RENDERING_ATTACHMENT_INFO;
	attachment.imageView = window.view();
	attachment.imageLayout = VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL;
	attachment.loadOp = VK_ATTACHMENT_LOAD_OP_CLEAR;
	attachment.storeOp = VK_ATTACHMENT_STORE_OP_STORE;
	attachment.clearValue.color = {{0.f, 0.f, 0.f, 1.f}};
	VkRenderingInfo rendering{};
	rendering.sType = VK_STRUCTURE_TYPE_RENDERING_INFO;
	rendering.renderArea = {{0, 0}, window.extent()};
	rendering.layerCount = 1;
	rendering.colorAttachmentCount = 1;
	rendering.pColorAttachments = &attachment;
	draws.begin_rendering(&rendering);
	if (data != nullptr)
	{
		imgui.Render();
		imgui.record(&draws, window.extent(), window.format(), window.srgb());
	}
	draws.end_rendering();
	vk14::barriers(&draws, {window.use(VK_IMAGE_LAYOUT_PRESENT_SRC_KHR, VK_PIPELINE_STAGE_2_NONE, VK_ACCESS_2_NONE)});
	draws.finish();
	copies.finish();
}

void Canvas::record(Frame const &frame, bool const uploaded, bool const drawn) const
{
	VK14_VERIFY(vkResetCommandPool(parts.device.handle(), frame.pool, 0));
	VkCommandBufferBeginInfo begin{};
	begin.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO;
	begin.flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT;
	VK14_VERIFY(vkBeginCommandBuffer(frame.buffer, &begin));
	if (uploaded)
		copies.replay(frame.buffer);
	if (drawn)
		draws.replay(frame.buffer);
	VK14_VERIFY(vkEndCommandBuffer(frame.buffer));
}

bool Canvas::submit(Frame const &frame, std::uint32_t const slot) const
{
	auto &window{parts.window};
	VkSemaphoreSubmitInfo wait{};
	wait.sType = VK_STRUCTURE_TYPE_SEMAPHORE_SUBMIT_INFO;
	wait.semaphore = window.acquire_semaphore(slot);
	wait.stageMask = VK_PIPELINE_STAGE_2_COLOR_ATTACHMENT_OUTPUT_BIT;
	auto const presented{window.present_semaphore()};
	VkSemaphoreSubmitInfo signal{};
	signal.sType = VK_STRUCTURE_TYPE_SEMAPHORE_SUBMIT_INFO;
	signal.semaphore = presented;
	signal.stageMask = VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT;
	VkCommandBufferSubmitInfo buffer{};
	buffer.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_SUBMIT_INFO;
	buffer.commandBuffer = frame.buffer;
	VkSubmitInfo2 info{};
	info.sType = VK_STRUCTURE_TYPE_SUBMIT_INFO_2;
	info.waitSemaphoreInfoCount = 1;
	info.pWaitSemaphoreInfos = &wait;
	info.commandBufferInfoCount = 1;
	info.pCommandBufferInfos = &buffer;
	info.signalSemaphoreInfoCount = 1;
	info.pSignalSemaphoreInfos = &signal;
	auto const swapchain{window.handle()};
	auto const image{window.image_index()};
	VkPresentInfoKHR present{};
	present.sType = VK_STRUCTURE_TYPE_PRESENT_INFO_KHR;
	present.waitSemaphoreCount = 1;
	present.pWaitSemaphores = &presented;
	present.swapchainCount = 1;
	present.pSwapchains = &swapchain;
	present.pImageIndices = &image;

	VK14_VERIFY(vkResetFences(parts.device.handle(), 1, &frame.done));
	std::scoped_lock const lock{parts.device.queue_mutex()};
	if (!VK14_VERIFY(vkQueueSubmit2(parts.device.graphics_queue(), 1, &info, frame.done)))
		return false;
	window.presented(vkQueuePresentKHR(parts.device.graphics_queue(), &present));
	return true;
}

bool Canvas::skip(Frame const &frame, std::uint32_t const slot, bool const uploaded) const
{
	record(frame, uploaded, false);
	VkSemaphoreSubmitInfo wait{};
	wait.sType = VK_STRUCTURE_TYPE_SEMAPHORE_SUBMIT_INFO;
	wait.semaphore = parts.window.acquire_semaphore(slot);
	wait.stageMask = VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT;
	VkCommandBufferSubmitInfo buffer{};
	buffer.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_SUBMIT_INFO;
	buffer.commandBuffer = frame.buffer;
	VkSubmitInfo2 info{};
	info.sType = VK_STRUCTURE_TYPE_SUBMIT_INFO_2;
	info.waitSemaphoreInfoCount = 1;
	info.pWaitSemaphoreInfos = &wait;
	info.commandBufferInfoCount = 1;
	info.pCommandBufferInfos = &buffer;
	// the fence is as the failed submit left it, not signalled
	std::scoped_lock const lock{parts.device.queue_mutex()};
	return VK14_VERIFY(vkQueueSubmit2(parts.device.graphics_queue(), 1, &info, frame.done));
}

} // namespace

std::unique_ptr<gfx::loading_canvas> vulkan14_renderer::Lend_Window()
{
#ifdef __APPLE__
	// not tried with moltenvk, whose layer glfw and macoswindow.mm change on the main thread
	return nullptr;
#else
	// the images of a headset go through the queue in the calls of its library, which know nothing of the mutex
	if (!m_context || m_context->devicelost || m_context->windows.empty() || vrBackend)
		return nullptr;
	auto &ctx{*m_context};
	if (auto const *failure{ctx.drain()})
	{
		report_device_lost(failure);
		return nullptr;
	}
	{
		// the semaphores of the window are free again once its frames are done
		std::scoped_lock const lock{ctx.device.queue_mutex()};
		VK14_VERIFY(vkQueueWaitIdle(ctx.device.graphics_queue()));
	}
	auto result{std::make_unique<Canvas>(Parts{ctx.device, ctx.memory, ctx.sampling, ctx.shaders, ctx.pipelines, *ctx.windows.front(), static_cast<std::uint32_t>(ctx.frames.size())})};
	if (std::string reason; false == result->Create(reason))
	{
		vk14::log_warning("the loading screen has no thread of its own: " + reason);
		return nullptr;
	}
	return result;
#endif
}
