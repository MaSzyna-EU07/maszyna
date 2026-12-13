/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// built with automatic reference counting (-fobjc-arc, CMakeLists.txt): the metal objects of the state are released with it

#include "stdafx.h"
#include "rendering/vulkan14/vulkan14metalfx.h"

#import <Metal/Metal.h>
#import <MetalFX/MetalFX.h>

#include <vulkan/vulkan_metal.h>

#include <algorithm>
#include <atomic>
#include <cmath>
#include <format>
#include <mutex>
#include <string>
#include <string_view>
#include <utility>

namespace vk14
{

struct metalfx::state
{
	VkDevice device{VK_NULL_HANDLE};
	PFN_vkExportMetalObjectsEXT export_objects{nullptr};
	VkSemaphore semaphore{VK_NULL_HANDLE};
	id<MTLSharedEvent> event{nil};
	id<MTLDevice> metal{nil};
	id<MTLCommandQueue> queue{nil};
	// the listener the cpu signals the event with, where no command buffer could be had
	MTLSharedEventListener *listener{nil};
	// the render thread's
	id<MTLFXTemporalScaler> scaler{nil};
	bool available{false};
	glm::ivec2 plan_render{0};
	glm::ivec2 plan_output{0};
	std::atomic<bool> failed{false};
	std::mutex error_lock;
	std::string error;

	void fail(std::string_view const Message)
	{
		std::scoped_lock lock{error_lock};
		if (error.empty() && (false == failed.load()))
		{
			error = Message;
		}
		failed = true;
	}

	id<MTLTexture> texture(VkImage const Image) const
	{
		if (Image == VK_NULL_HANDLE)
		{
			return nil;
		}
		// moltenvk hands the texture out without a retain (MVKDevice::getMetalObjects()), and vulkan_metal.h declares the field
		// __unsafe_unretained: the strong reference the caller keeps is the only one taken
		VkExportMetalTextureInfoEXT exported{};
		exported.sType = VK_STRUCTURE_TYPE_EXPORT_METAL_TEXTURE_INFO_EXT;
		exported.image = Image;
		exported.plane = VK_IMAGE_ASPECT_PLANE_0_BIT;
		VkExportMetalObjectsInfoEXT objects{};
		objects.sType = VK_STRUCTURE_TYPE_EXPORT_METAL_OBJECTS_INFO_EXT;
		objects.pNext = &exported;
		export_objects(device, &objects);
		return exported.mtlTexture;
	}

	// the scaler for the textures of the frame, made anew when their sizes or formats change
	bool make_scaler(id<MTLTexture> const Colour, id<MTLTexture> const Depth, id<MTLTexture> const Motion, id<MTLTexture> const Output)
	{
		if ((scaler != nil) && (scaler.inputWidth == Colour.width) && (scaler.inputHeight == Colour.height) && (scaler.outputWidth == Output.width) && (scaler.outputHeight == Output.height) &&
		    (scaler.colorTextureFormat == Colour.pixelFormat) && (scaler.depthTextureFormat == Depth.pixelFormat) && (scaler.motionTextureFormat == Motion.pixelFormat) && (scaler.outputTextureFormat == Output.pixelFormat))
		{
			return true;
		}
		auto *descriptor{[MTLFXTemporalScalerDescriptor new]};
		descriptor.colorTextureFormat = Colour.pixelFormat;
		descriptor.depthTextureFormat = Depth.pixelFormat;
		descriptor.motionTextureFormat = Motion.pixelFormat;
		descriptor.outputTextureFormat = Output.pixelFormat;
		descriptor.inputWidth = Colour.width;
		descriptor.inputHeight = Colour.height;
		descriptor.outputWidth = Output.width;
		descriptor.outputHeight = Output.height;
		// the pipelines compiled at once, not the slower interim scaler of the first frames
		descriptor.requiresSynchronousInitialization = YES;
		// the command buffers of the frames before it hold the old one as long as they need it
		scaler = [descriptor newTemporalScalerWithDevice:metal];
		if (scaler == nil)
		{
			fail(std::format("metalfx: no temporal scaler from {}x{} to {}x{}", Colour.width, Colour.height, Output.width, Output.height));
			return false;
		}
		auto const fits = [](id<MTLTexture> const Texture, MTLTextureUsage const Usage) { return (Texture.usage & Usage) == Usage; };
		if ((false == fits(Colour, scaler.colorTextureUsage)) || (false == fits(Depth, scaler.depthTextureUsage)) || (false == fits(Motion, scaler.motionTextureUsage)) ||
		    (false == fits(Output, scaler.outputTextureUsage)) || (Output.storageMode != MTLStorageModePrivate))
		{
			fail("metalfx: the images of the frame lack the uses the temporal scaler needs");
			scaler = nil;
			return false;
		}
		scaler.depthReversed = YES;
		log_info(std::format("metalfx: the temporal scaler made, {}x{} to {}x{}", Colour.width, Colour.height, Output.width, Output.height));
		return true;
	}
};

metalfx::metalfx() : m_state{std::make_unique<state>()} {}

metalfx::~metalfx()
{
	shutdown();
}

char const *metalfx::device_extension()
{
	return VK_EXT_METAL_OBJECTS_EXTENSION_NAME;
}

bool metalfx::init(VkDevice const Device, std::string &Reason)
{
	auto &s{*m_state};
	s.device = Device;
	s.export_objects = reinterpret_cast<PFN_vkExportMetalObjectsEXT>(vkGetDeviceProcAddr(Device, "vkExportMetalObjectsEXT"));
	if (s.export_objects == nullptr)
	{
		Reason = "the vulkan driver doesn't export its metal objects (VK_EXT_metal_objects)";
		return false;
	}
	VkExportMetalObjectCreateInfoEXT exported{};
	exported.sType = VK_STRUCTURE_TYPE_EXPORT_METAL_OBJECT_CREATE_INFO_EXT;
	exported.exportObjectType = VK_EXPORT_METAL_OBJECT_TYPE_METAL_SHARED_EVENT_BIT_EXT;
	VkSemaphoreTypeCreateInfo type{};
	type.sType = VK_STRUCTURE_TYPE_SEMAPHORE_TYPE_CREATE_INFO;
	type.pNext = &exported;
	type.semaphoreType = VK_SEMAPHORE_TYPE_TIMELINE;
	VkSemaphoreCreateInfo info{};
	info.sType = VK_STRUCTURE_TYPE_SEMAPHORE_CREATE_INFO;
	info.pNext = &type;
	if (vkCreateSemaphore(Device, &info, nullptr, &s.semaphore) != VK_SUCCESS)
	{
		Reason = "its timeline semaphore can't be made";
		return false;
	}
	VkExportMetalSharedEventInfoEXT event{};
	event.sType = VK_STRUCTURE_TYPE_EXPORT_METAL_SHARED_EVENT_INFO_EXT;
	event.semaphore = s.semaphore;
	// the instance is made with VkExportMetalObjectCreateInfoEXT for it (instance_config::metal_device); the objects come back
	// without a retain, as in texture()
	VkExportMetalDeviceInfoEXT metal{};
	metal.sType = VK_STRUCTURE_TYPE_EXPORT_METAL_DEVICE_INFO_EXT;
	metal.pNext = &event;
	VkExportMetalObjectsInfoEXT objects{};
	objects.sType = VK_STRUCTURE_TYPE_EXPORT_METAL_OBJECTS_INFO_EXT;
	objects.pNext = &metal;
	s.export_objects(Device, &objects);
	s.event = event.mtlSharedEvent;
	s.metal = metal.mtlDevice;
	if ((s.event == nil) || (s.metal == nil))
	{
		Reason = "the metal objects of the device can't be had";
		return false;
	}
	if (false == [MTLFXTemporalScalerDescriptor supportsDevice:s.metal])
	{
		Reason = std::format("the temporal scaler isn't available on {}", s.metal.name.UTF8String);
		return false;
	}
	s.queue = [s.metal newCommandQueue];
	s.listener = [MTLSharedEventListener new];
	if ((s.queue == nil) || (s.listener == nil))
	{
		Reason = "its metal queue can't be made";
		return false;
	}
	s.queue.label = @"metalfx";
	s.available = true;
	return true;
}

void metalfx::shutdown()
{
	auto &s{*m_state};
	s.scaler = nil;
	s.queue = nil;
	s.listener = nil;
	s.event = nil;
	s.metal = nil;
	if (s.semaphore != VK_NULL_HANDLE)
	{
		vkDestroySemaphore(s.device, s.semaphore, nullptr);
		s.semaphore = VK_NULL_HANDLE;
	}
	s.available = false;
}

bool metalfx::available() const
{
	return m_state->available;
}

bool metalfx::plan(glm::ivec2 const &Output, float const Scale, glm::ivec2 &Render)
{
	auto &s{*m_state};
	if (false == s.available)
	{
		return false;
	}
	// the scales are the size of the output over the size of the input
	auto const smallest{[MTLFXTemporalScalerDescriptor supportedInputContentMinScaleForDevice:s.metal]};
	auto const largest{[MTLFXTemporalScalerDescriptor supportedInputContentMaxScaleForDevice:s.metal]};
	auto const scale{std::clamp(1.f / std::max(Scale, 0.01f), std::max(smallest, 1.f), std::max(largest, 1.f))};
	Render = glm::max(glm::ivec2{glm::round(glm::vec2{Output} / scale)}, glm::ivec2{1});
	s.plan_render = Render;
	s.plan_output = Output;
	log_info(std::format("metalfx: the scene drawn at {}x{} for the window of {}x{} (the gpu upscales {:.2f} to {:.2f} times)", Render.x, Render.y, Output.x, Output.y, smallest, largest));
	return true;
}

float metalfx::lod_bias() const
{
	auto const &s{*m_state};
	if ((s.plan_output.x <= 0) || (s.plan_render.x <= 0))
	{
		return 0.f;
	}
	// the textures sampled as at the size of the window
	return std::log2(static_cast<float>(s.plan_render.x) / static_cast<float>(s.plan_output.x));
}

std::uint32_t metalfx::jitter_phases() const
{
	auto const &s{*m_state};
	if ((s.plan_output.x <= 0) || (s.plan_render.x <= 0))
	{
		return 8;
	}
	// 8 offsets for each pixel of the window, as for dlss
	auto const ratio{static_cast<float>(s.plan_output.x) / static_cast<float>(s.plan_render.x)};
	return static_cast<std::uint32_t>(std::clamp(std::ceil(8.f * ratio * ratio), 8.f, 128.f));
}

VkSemaphore metalfx::semaphore() const
{
	return m_state->semaphore;
}

void metalfx::encode(frame_inputs const &Inputs, std::uint64_t const Wait, std::uint64_t const Signal)
{
	auto &s{*m_state};
	auto const buffer{[s.queue commandBuffer]};
	if (buffer == nil)
	{
		// the second submit is let go by the cpu once the first one is done; it shows the last frame's output, or an unwritten
		// image on the first, once, before metalfx is off
		s.fail("metalfx: no metal command buffer");
		auto *const event{s.event};
		[event notifyListener:s.listener atValue:Wait block:^(id<MTLSharedEvent> Event, std::uint64_t) { Event.signaledValue = Signal; }];
		return;
	}
	buffer.label = @"metalfx";
	[buffer encodeWaitForEvent:s.event value:Wait];
	if (false == s.failed.load())
	{
		auto const colour{s.texture(Inputs.colour)};
		auto const depth{s.texture(Inputs.depth)};
		auto const motion{s.texture(Inputs.motion)};
		auto const output{s.texture(Inputs.output)};
		auto const exposure{s.texture(Inputs.exposure)};
		if ((colour == nil) || (depth == nil) || (motion == nil) || (output == nil) || (exposure == nil))
		{
			s.fail("metalfx: the metal textures of the images of the frame can't be had");
		}
		else if (s.make_scaler(colour, depth, motion, output))
		{
			auto *const scaler{s.scaler};
			scaler.colorTexture = colour;
			scaler.depthTexture = depth;
			scaler.motionTexture = motion;
			scaler.outputTexture = output;
			scaler.exposureTexture = exposure;
			scaler.inputContentWidth = colour.width;
			scaler.inputContentHeight = colour.height;
			scaler.jitterOffsetX = Inputs.jitter.x;
			scaler.jitterOffsetY = Inputs.jitter.y;
			// the velocities are parts of the image, metalfx takes pixels of the colour
			scaler.motionVectorScaleX = static_cast<float>(colour.width);
			scaler.motionVectorScaleY = static_cast<float>(colour.height);
			scaler.reset = Inputs.reset;
			[scaler encodeToCommandBuffer:buffer];
		}
	}
	[buffer encodeSignalEvent:s.event value:Signal];
	[buffer commit];
}

std::string metalfx::sync()
{
	auto &s{*m_state};
	std::scoped_lock lock{s.error_lock};
	return std::exchange(s.error, std::string{});
}

bool metalfx::failed() const
{
	return m_state->failed.load();
}

std::string metalfx::info() const
{
	auto const &s{*m_state};
	return std::format("metalfx {}x{} to {}x{}", s.plan_render.x, s.plan_render.y, s.plan_output.x, s.plan_output.y);
}

} // namespace vk14
