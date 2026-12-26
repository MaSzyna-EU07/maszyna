/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// apple metalfx (the temporal scaler) of the main viewport on macOS, gfx.antialiasing metalfx: the colour of the scene with its
// depth and velocities, drawn at the size gfx.buffer.percent gives, anti-aliased and upscaled to the size of the window. it takes
// the inputs dlss takes, from the same images (vulkan14dlss.h).
//
// metalfx encodes into a metal command buffer, which moltenvk doesn't give out for a vulkan one (VK_EXT_metal_objects exports
// the device, queues, textures and shared events only). so the frame goes to the queue in two submits, split where the scaler
// runs (command_stream::split()), and the scaler runs on a metal queue of its own between them: the first submit signals a value
// of a timeline semaphore, the metal command buffer waits for it on the gpu, scales and signals the next value, which the second
// submit waits for. the timeline semaphore is a MTLSharedEvent in moltenvk (VK_EXT_metal_objects exports it), so the waits are
// on the gpu, and the cpu doesn't wait. its own queue can't deadlock with the queue of vulkan whatever order the command buffers
// are committed in. only built on apple (vulkan14metalfx.mm)
//
// the frame interpolation of metalfx (macOS 26, gfx.framegeneration x2) makes a frame between the frame before and this one, from
// their outputs (tonemapped, without the user interface) and the depth and the velocities of this one the scaler took. it runs on
// the same metal queue at a second split of the frame (command_stream::splitAgain()): the second submit signals another value, the
// interpolation waits for it and signals the last, which the third submit, the user interface over both frames, waits for. so a
// frame takes four values of the semaphore

#pragma once

#include "rendering/vulkan14/vulkan14common.h"

#include <glm/glm.hpp>

#include <cstdint>
#include <memory>
#include <string>

namespace vk14
{

class MetalFx
{
  public:
	// what a frame gives it, the images in the states the scaler takes them in (the barriers of the frame before the split). the
	// images are made with VkExportMetalObjectCreateInfoEXT (image_desc::metal)
	struct FrameInputs
	{
		VkImage colour{VK_NULL_HANDLE}; // hdr, linear, before the exposure
		VkImage depth{VK_NULL_HANDLE}; // reverse z
		VkImage motion{VK_NULL_HANDLE}; // the velocities to the last frame, in parts of the image (uv)
		VkImage exposure{VK_NULL_HANDLE}; // 1x1 r16, the exposure the tonemapping applies
		VkImage output{VK_NULL_HANDLE}; // the size of the window
		// the offset of the projection of the frame in pixels of the colour, along its columns and rows
		glm::vec2 jitter{0.f};
		bool reset{false}; // the last frames have nothing to do with this one
	};

	// what the frame interpolation of a frame is given, the images in the states it takes them in (the barriers before the second
	// split), made with VkExportMetalObjectCreateInfoEXT
	struct InterpolationInputs
	{
		VkImage colour{VK_NULL_HANDLE}; // the output of the frame, tonemapped, without the user interface, the size of the window
		VkImage previous{VK_NULL_HANDLE}; // the same of the frame before
		VkImage depth{VK_NULL_HANDLE}; // of the scene, as the scaler takes it
		VkImage motion{VK_NULL_HANDLE};
		VkImage output{VK_NULL_HANDLE}; // the frame between the two, the size and the format of colour
		glm::vec2 jitter{0.f}; // as for the scaler
		float deltaTime{0.f}; // seconds from the frame before
		float fieldOfView{60.f}; // vertical, degrees
		float aspect{1.f};
		float znear{0.1f};
		float zfar{1000.f};
		bool reset{false}; // previous isn't the frame before
	};

	MetalFx();
	~MetalFx();
	MetalFx(MetalFx const &) = delete;
	MetalFx &operator=(MetalFx const &) = delete;

	// the device extension it needs, asked for before the device is made
	static char const *DeviceExtension();
	// the timeline semaphore shared with metal, the metal queue, and whether the gpu has the temporal scaler. false: reason tells why
	bool Init(VkDevice device, std::string &reason);
	// the gpu is done with everything (the device is idle)
	void Shutdown();
	bool Available() const;
	// the size the scene is drawn at for the window of the size output and the part scale of it, kept within the scales the gpu
	// takes. false: it can't upscale to output
	bool Plan(glm::ivec2 const &output, float scale, glm::ivec2 &render);
	// for the sizes planned: the bias of the mipmaps of the textures of the scene, the number of the offsets the jitter goes through
	float LodBias() const;
	std::uint32_t JitterPhases() const;
	// the timeline semaphore the two submits of a frame signal and wait for
	VkSemaphore Semaphore() const;
	// the render thread, once the first submit of the frame is made: the scaler on the metal queue, after the gpu reached waitValue of
	// the semaphore. it signals signalValue whatever happens, so that the second submit never waits for ever
	void Encode(FrameInputs const &inputs, std::uint64_t waitValue, std::uint64_t signalValue);
	// what went wrong on the render thread, the first time, or empty; the main thread takes it once the render thread is done
	std::string Sync();
	// the scaler couldn't be made or run: metalfx stays off from then on
	bool Failed() const;
	// the sizes, for the statistics
	std::string Info() const;

	// the frame interpolation, after Init(): whether the system and the gpu have it; false: reason tells why
	bool InitInterpolation(std::string &reason);
	// it's there and neither it nor the scaler failed
	bool Interpolating() const;
	// the render thread, once the second submit of the frame is made: the frame between the two on the metal queue, after the gpu
	// reached waitValue. it signals signalValue whatever happens, as Encode()
	void EncodeInterpolation(InterpolationInputs const &inputs, std::uint64_t waitValue, std::uint64_t signalValue);

  private:
	struct State;
	std::unique_ptr<State> state;
};

} // namespace vk14
