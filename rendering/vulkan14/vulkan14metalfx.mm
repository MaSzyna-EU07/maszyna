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
#include <array>
#include <atomic>
#include <cmath>
#include <format>
#include <memory>
#include <mutex>
#include <string>
#include <string_view>
#include <tuple>
#include <utility>

namespace vk14
{

struct MetalFx::State
{
	VkDevice device{VK_NULL_HANDLE};
	PFN_vkExportMetalObjectsEXT exportObjects{nullptr};
	VkSemaphore semaphore{VK_NULL_HANDLE};
	id<MTLSharedEvent> event{nil};
	id<MTLDevice> metal{nil};
	id<MTLCommandQueue> queue{nil};
	// the listener the cpu signals the event with, where no command buffer could be had
	MTLSharedEventListener *listener{nil};
	// the render thread's
	id<MTLFXTemporalScaler> scaler{nil};
	bool available{false};
	glm::ivec2 planRender{0};
	glm::ivec2 planOutput{0};
	std::atomic<bool> failed{false};
	std::mutex errorLock;
	std::string error;
	// the frame interpolation (macOS 26): there, failed, and the interpolator of the render thread
	bool interpolation{false};
	std::atomic<bool> interpolationFailed{false};
	id interpolator{nil};
	// the gpu time of the command buffers of the scaler and of the interpolation, milliseconds, smoothed over the frames; shared with
	// the handlers, which may run after the state is gone
	std::shared_ptr<std::atomic<double>> scalerTime{std::make_shared<std::atomic<double>>(0.0)};
	std::shared_ptr<std::atomic<double>> interpolationTime{std::make_shared<std::atomic<double>>(0.0)};

	// the gpu time of buffer goes into time once it's done
	static void measure(id<MTLCommandBuffer> const buffer, std::shared_ptr<std::atomic<double>> const &shared)
	{
		std::shared_ptr<std::atomic<double>> time{shared};
		[buffer addCompletedHandler:^(id<MTLCommandBuffer> done) {
			if (done.status != MTLCommandBufferStatusCompleted)
			{
				return;
			}
			auto const spent{(done.GPUEndTime - done.GPUStartTime) * 1000.0};
			auto const before{time->load()};
			*time = (before > 0.0) ? 0.95 * before + 0.05 * spent : spent;
		}];
	}

	void fail(std::string_view const message)
	{
		std::scoped_lock lock{errorLock};
		if (error.empty() && (false == failed.load()))
		{
			error = message;
		}
		failed = true;
	}

	void failInterpolation(std::string_view const message)
	{
		std::scoped_lock lock{errorLock};
		if (error.empty() && (false == interpolationFailed.load()))
		{
			error = message;
		}
		interpolationFailed = true;
	}

	// the cpu lets the value go once the gpu reached the one waited for, where no command buffer could be had
	void signalLater(std::uint64_t const waitValue, std::uint64_t const signalValue)
	{
		auto *const shared{event};
		[shared notifyListener:listener atValue:waitValue block:^(id<MTLSharedEvent> reached, std::uint64_t) { reached.signaledValue = signalValue; }];
	}

	id<MTLTexture> texture(VkImage const image) const
	{
		if (image == VK_NULL_HANDLE)
		{
			return nil;
		}
		// moltenvk hands the texture out without a retain (MVKDevice::getMetalObjects()), and vulkan_metal.h declares the field
		// __unsafe_unretained: the strong reference the caller keeps is the only one taken
		VkExportMetalTextureInfoEXT exported{};
		exported.sType = VK_STRUCTURE_TYPE_EXPORT_METAL_TEXTURE_INFO_EXT;
		exported.image = image;
		exported.plane = VK_IMAGE_ASPECT_PLANE_0_BIT;
		VkExportMetalObjectsInfoEXT objects{};
		objects.sType = VK_STRUCTURE_TYPE_EXPORT_METAL_OBJECTS_INFO_EXT;
		objects.pNext = &exported;
		exportObjects(device, &objects);
		return exported.mtlTexture;
	}

	// the scaler for the textures of the frame, made anew when their sizes or formats change
	bool makeScaler(id<MTLTexture> const colour, id<MTLTexture> const depth, id<MTLTexture> const motion, id<MTLTexture> const output)
	{
		if ((scaler != nil) && (scaler.inputWidth == colour.width) && (scaler.inputHeight == colour.height) && (scaler.outputWidth == output.width) && (scaler.outputHeight == output.height) &&
		    (scaler.colorTextureFormat == colour.pixelFormat) && (scaler.depthTextureFormat == depth.pixelFormat) && (scaler.motionTextureFormat == motion.pixelFormat) && (scaler.outputTextureFormat == output.pixelFormat))
		{
			return true;
		}
		auto *descriptor{[MTLFXTemporalScalerDescriptor new]};
		descriptor.colorTextureFormat = colour.pixelFormat;
		descriptor.depthTextureFormat = depth.pixelFormat;
		descriptor.motionTextureFormat = motion.pixelFormat;
		descriptor.outputTextureFormat = output.pixelFormat;
		descriptor.inputWidth = colour.width;
		descriptor.inputHeight = colour.height;
		descriptor.outputWidth = output.width;
		descriptor.outputHeight = output.height;
		// the pipelines compiled at once, not the slower interim scaler of the first frames
		descriptor.requiresSynchronousInitialization = YES;
		// the command buffers of the frames before it hold the old one as long as they need it
		scaler = [descriptor newTemporalScalerWithDevice:metal];
		if (scaler == nil)
		{
			fail(std::format("metalfx: no temporal scaler from {}x{} to {}x{}", colour.width, colour.height, output.width, output.height));
			return false;
		}
		auto const fits = [](id<MTLTexture> const candidate, MTLTextureUsage const needed) { return (candidate.usage & needed) == needed; };
		if ((false == fits(colour, scaler.colorTextureUsage)) || (false == fits(depth, scaler.depthTextureUsage)) || (false == fits(motion, scaler.motionTextureUsage)) ||
		    (false == fits(output, scaler.outputTextureUsage)) || (output.storageMode != MTLStorageModePrivate))
		{
			fail("metalfx: the images of the frame lack the uses the temporal scaler needs");
			scaler = nil;
			return false;
		}
		scaler.depthReversed = YES;
		log_info(std::format("metalfx: the temporal scaler made, {}x{} to {}x{}", colour.width, colour.height, output.width, output.height));
		return true;
	}

	// the interpolator for the textures of the frame, made anew when their sizes or formats change
	API_AVAILABLE(macos(26.0))
	bool makeInterpolator(id<MTLTexture> const colour, id<MTLTexture> const previous, id<MTLTexture> const depth, id<MTLTexture> const motion, id<MTLTexture> const output)
	{
		if (id<MTLFXFrameInterpolator> const current{interpolator};
		    (current != nil) && (current.inputWidth == depth.width) && (current.inputHeight == depth.height) && (current.outputWidth == output.width) && (current.outputHeight == output.height) &&
		    (current.colorTextureFormat == colour.pixelFormat) && (current.depthTextureFormat == depth.pixelFormat) && (current.motionTextureFormat == motion.pixelFormat) && (current.outputTextureFormat == output.pixelFormat))
		{
			return true;
		}
		interpolator = nil;
		auto *descriptor{[MTLFXFrameInterpolatorDescriptor new]};
		descriptor.colorTextureFormat = colour.pixelFormat;
		descriptor.outputTextureFormat = output.pixelFormat;
		descriptor.depthTextureFormat = depth.pixelFormat;
		descriptor.motionTextureFormat = motion.pixelFormat;
		descriptor.inputWidth = depth.width;
		descriptor.inputHeight = depth.height;
		descriptor.outputWidth = output.width;
		descriptor.outputHeight = output.height;
		id<MTLFXFrameInterpolator> const made{[descriptor newFrameInterpolatorWithDevice:metal]};
		if (made == nil)
		{
			failInterpolation(std::format("metalfx: no frame interpolator from {}x{} to {}x{}", depth.width, depth.height, output.width, output.height));
			return false;
		}
		// the first image without a use the interpolator needs (MTLTextureUsage bits), or none
		std::array const needs{std::tuple{"colour", colour, made.colorTextureUsage}, std::tuple{"previous colour", previous, made.colorTextureUsage}, std::tuple{"depth", depth, made.depthTextureUsage}, std::tuple{"velocity", motion, made.motionTextureUsage},
		                       std::tuple{"output", output, made.outputTextureUsage}};
		for (auto const &[name, candidate, needed] : needs)
		{
			if ((candidate.usage & needed) != needed)
			{
				failInterpolation(std::format("metalfx: the {} image of the frame interpolation has the uses {}, it needs {}", name, static_cast<unsigned>(candidate.usage), static_cast<unsigned>(needed)));
				return false;
			}
		}
		if (output.storageMode != MTLStorageModePrivate)
		{
			failInterpolation("metalfx: the output of the frame interpolation isn't private to the gpu");
			return false;
		}
		interpolator = made;
		log_info(std::format("metalfx: the frame interpolator made, {}x{} to {}x{}", depth.width, depth.height, output.width, output.height));
		return true;
	}

	// the frame between the frame before and this one encoded into buffer, unless the interpolator can't be had. returns: whether
	// it was
	API_AVAILABLE(macos(26.0))
	bool interpolate(InterpolationInputs const &inputs, id<MTLCommandBuffer> const buffer)
	{
		auto const colour{texture(inputs.colour)};
		auto const previous{texture(inputs.previous)};
		auto const depth{texture(inputs.depth)};
		auto const motion{texture(inputs.motion)};
		auto const output{texture(inputs.output)};
		if ((colour == nil) || (previous == nil) || (depth == nil) || (motion == nil) || (output == nil))
		{
			failInterpolation("metalfx: the metal textures of the images of the frame interpolation can't be had");
			return false;
		}
		if (false == makeInterpolator(colour, previous, depth, motion, output))
		{
			return false;
		}
		id<MTLFXFrameInterpolator> const current{interpolator};
		current.colorTexture = colour;
		current.prevColorTexture = previous;
		current.depthTexture = depth;
		current.motionTexture = motion;
		current.outputTexture = output;
		current.uiTexture = nil;
		// the velocities are parts of the image, as for the scaler
		current.motionVectorScaleX = static_cast<float>(depth.width);
		current.motionVectorScaleY = static_cast<float>(depth.height);
		current.jitterOffsetX = inputs.jitter.x;
		current.jitterOffsetY = inputs.jitter.y;
		current.deltaTime = inputs.deltaTime;
		current.fieldOfView = inputs.fieldOfView;
		current.aspectRatio = inputs.aspect;
		current.nearPlane = inputs.znear;
		current.farPlane = inputs.zfar;
		current.depthReversed = YES;
		current.shouldResetHistory = inputs.reset;
		[current encodeToCommandBuffer:buffer];
		return true;
	}

	// where no frame was interpolated, its image gets the frame drawn, which is then shown twice rather than what the memory of the
	// image held
	void copyDrawn(InterpolationInputs const &inputs, id<MTLCommandBuffer> const buffer)
	{
		auto const colour{texture(inputs.colour)};
		auto const output{texture(inputs.output)};
		if ((colour == nil) || (output == nil) || (colour.pixelFormat != output.pixelFormat) || (colour.width != output.width) || (colour.height != output.height))
		{
			return;
		}
		id<MTLBlitCommandEncoder> const blit{[buffer blitCommandEncoder]};
		[blit copyFromTexture:colour toTexture:output];
		[blit endEncoding];
	}
};

MetalFx::MetalFx() : state{std::make_unique<State>()} {}

MetalFx::~MetalFx()
{
	Shutdown();
}

char const *MetalFx::DeviceExtension()
{
	return VK_EXT_METAL_OBJECTS_EXTENSION_NAME;
}

bool MetalFx::Init(VkDevice const device, std::string &reason)
{
	auto &s{*state};
	s.device = device;
	s.exportObjects = reinterpret_cast<PFN_vkExportMetalObjectsEXT>(vkGetDeviceProcAddr(device, "vkExportMetalObjectsEXT"));
	if (s.exportObjects == nullptr)
	{
		reason = "the vulkan driver doesn't export its metal objects (VK_EXT_metal_objects)";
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
	if (vkCreateSemaphore(device, &info, nullptr, &s.semaphore) != VK_SUCCESS)
	{
		reason = "its timeline semaphore can't be made";
		return false;
	}
	VkExportMetalSharedEventInfoEXT event{};
	event.sType = VK_STRUCTURE_TYPE_EXPORT_METAL_SHARED_EVENT_INFO_EXT;
	event.semaphore = s.semaphore;
	// the instance is made with VkExportMetalObjectCreateInfoEXT for it (instance_config::metalDevice); the objects come back
	// without a retain, as in State::texture()
	VkExportMetalDeviceInfoEXT metal{};
	metal.sType = VK_STRUCTURE_TYPE_EXPORT_METAL_DEVICE_INFO_EXT;
	metal.pNext = &event;
	VkExportMetalObjectsInfoEXT objects{};
	objects.sType = VK_STRUCTURE_TYPE_EXPORT_METAL_OBJECTS_INFO_EXT;
	objects.pNext = &metal;
	s.exportObjects(device, &objects);
	s.event = event.mtlSharedEvent;
	s.metal = metal.mtlDevice;
	if ((s.event == nil) || (s.metal == nil))
	{
		reason = "the metal objects of the device can't be had";
		return false;
	}
	if (false == [MTLFXTemporalScalerDescriptor supportsDevice:s.metal])
	{
		reason = std::format("the temporal scaler isn't available on {}", s.metal.name.UTF8String);
		return false;
	}
	s.queue = [s.metal newCommandQueue];
	s.listener = [MTLSharedEventListener new];
	if ((s.queue == nil) || (s.listener == nil))
	{
		reason = "its metal queue can't be made";
		return false;
	}
	s.queue.label = @"metalfx";
	s.available = true;
	return true;
}

void MetalFx::Shutdown()
{
	auto &s{*state};
	s.interpolator = nil;
	s.interpolation = false;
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

bool MetalFx::Available() const
{
	return state->available;
}

bool MetalFx::Plan(glm::ivec2 const &output, float const scale, glm::ivec2 &render)
{
	auto &s{*state};
	if (false == s.available)
	{
		return false;
	}
	// the scales are the size of the output over the size of the input
	auto const smallest{[MTLFXTemporalScalerDescriptor supportedInputContentMinScaleForDevice:s.metal]};
	auto const largest{[MTLFXTemporalScalerDescriptor supportedInputContentMaxScaleForDevice:s.metal]};
	auto const upscale{std::clamp(1.f / std::max(scale, 0.01f), std::max(smallest, 1.f), std::max(largest, 1.f))};
	render = glm::max(glm::ivec2{glm::round(glm::vec2{output} / upscale)}, glm::ivec2{1});
	s.planRender = render;
	s.planOutput = output;
	log_info(std::format("metalfx: the scene drawn at {}x{} for the window of {}x{} (the gpu upscales {:.2f} to {:.2f} times)", render.x, render.y, output.x, output.y, smallest, largest));
	return true;
}

float MetalFx::LodBias() const
{
	auto const &s{*state};
	if ((s.planOutput.x <= 0) || (s.planRender.x <= 0))
	{
		return 0.f;
	}
	// the textures sampled as at the size of the window
	return std::log2(static_cast<float>(s.planRender.x) / static_cast<float>(s.planOutput.x));
}

std::uint32_t MetalFx::JitterPhases() const
{
	auto const &s{*state};
	if ((s.planOutput.x <= 0) || (s.planRender.x <= 0))
	{
		return 8;
	}
	// 8 offsets for each pixel of the window, as for dlss
	auto const ratio{static_cast<float>(s.planOutput.x) / static_cast<float>(s.planRender.x)};
	return static_cast<std::uint32_t>(std::clamp(std::ceil(8.f * ratio * ratio), 8.f, 128.f));
}

VkSemaphore MetalFx::Semaphore() const
{
	return state->semaphore;
}

void MetalFx::Encode(FrameInputs const &inputs, std::uint64_t const waitValue, std::uint64_t const signalValue)
{
	auto &s{*state};
	auto const buffer{[s.queue commandBuffer]};
	if (buffer == nil)
	{
		// the second submit is let go by the cpu once the first one is done; it shows the last frame's output, or an unwritten
		// image on the first, once, before metalfx is off
		s.fail("metalfx: no metal command buffer");
		s.signalLater(waitValue, signalValue);
		return;
	}
	buffer.label = @"metalfx";
	[buffer encodeWaitForEvent:s.event value:waitValue];
	if (false == s.failed.load())
	{
		auto const colour{s.texture(inputs.colour)};
		auto const depth{s.texture(inputs.depth)};
		auto const motion{s.texture(inputs.motion)};
		auto const output{s.texture(inputs.output)};
		auto const exposure{s.texture(inputs.exposure)};
		if ((colour == nil) || (depth == nil) || (motion == nil) || (output == nil) || (exposure == nil))
		{
			s.fail("metalfx: the metal textures of the images of the frame can't be had");
		}
		else if (s.makeScaler(colour, depth, motion, output))
		{
			auto *const scaler{s.scaler};
			scaler.colorTexture = colour;
			scaler.depthTexture = depth;
			scaler.motionTexture = motion;
			scaler.outputTexture = output;
			scaler.exposureTexture = exposure;
			scaler.inputContentWidth = colour.width;
			scaler.inputContentHeight = colour.height;
			scaler.jitterOffsetX = inputs.jitter.x;
			scaler.jitterOffsetY = inputs.jitter.y;
			// the velocities are parts of the image, metalfx takes pixels of the colour
			scaler.motionVectorScaleX = static_cast<float>(colour.width);
			scaler.motionVectorScaleY = static_cast<float>(colour.height);
			scaler.reset = inputs.reset;
			[scaler encodeToCommandBuffer:buffer];
			State::measure(buffer, s.scalerTime);
		}
	}
	[buffer encodeSignalEvent:s.event value:signalValue];
	[buffer commit];
}

std::string MetalFx::Sync()
{
	auto &s{*state};
	std::scoped_lock lock{s.errorLock};
	return std::exchange(s.error, std::string{});
}

bool MetalFx::Failed() const
{
	return state->failed.load();
}

std::string MetalFx::Info() const
{
	auto const &s{*state};
	auto info{std::format("metalfx {}x{} to {}x{}, the scaler {:.2f} ms on the gpu", s.planRender.x, s.planRender.y, s.planOutput.x, s.planOutput.y, s.scalerTime->load())};
	if (s.interpolation)
	{
		info += std::format(", the frame interpolation {:.2f} ms", s.interpolationTime->load());
	}
	return info;
}

bool MetalFx::InitInterpolation(std::string &reason)
{
	auto &s{*state};
	if (false == s.available)
	{
		reason = "metalfx isn't there";
		return false;
	}
	if (@available(macOS 26.0, *))
	{
		if (false == [MTLFXFrameInterpolatorDescriptor supportsDevice:s.metal])
		{
			reason = std::format("the frame interpolation of metalfx isn't available on {}", s.metal.name.UTF8String);
			return false;
		}
		s.interpolation = true;
		return true;
	}
	reason = "the frame interpolation of metalfx needs macOS 26";
	return false;
}

bool MetalFx::Interpolating() const
{
	auto const &s{*state};
	return s.interpolation && (false == s.failed.load()) && (false == s.interpolationFailed.load());
}

void MetalFx::EncodeInterpolation(InterpolationInputs const &inputs, std::uint64_t const waitValue, std::uint64_t const signalValue)
{
	auto &s{*state};
	auto const buffer{[s.queue commandBuffer]};
	if (buffer == nil)
	{
		// the third submit is let go by the cpu: the frame generated is the one of the frame before, once, before it's off
		s.failInterpolation("metalfx: no metal command buffer for the frame interpolation");
		s.signalLater(waitValue, signalValue);
		return;
	}
	buffer.label = @"metalfx frame interpolation";
	[buffer encodeWaitForEvent:s.event value:waitValue];
	auto interpolated{false};
	if (@available(macOS 26.0, *))
	{
		if (Interpolating())
		{
			interpolated = s.interpolate(inputs, buffer);
			State::measure(buffer, s.interpolationTime);
		}
	}
	if (false == interpolated)
	{
		s.copyDrawn(inputs, buffer);
	}
	[buffer encodeSignalEvent:s.event value:signalValue];
	[buffer commit];
}

} // namespace vk14
