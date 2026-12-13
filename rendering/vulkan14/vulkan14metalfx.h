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

#pragma once

#include "rendering/vulkan14/vulkan14common.h"

#include <glm/glm.hpp>

#include <cstdint>
#include <memory>
#include <string>

namespace vk14
{

class metalfx
{
  public:
	// what a frame gives it, the images in the states the scaler takes them in (the barriers of the frame before the split). the
	// images are made with VkExportMetalObjectCreateInfoEXT (image_desc::metal)
	struct frame_inputs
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

	metalfx();
	~metalfx();
	metalfx(metalfx const &) = delete;
	metalfx &operator=(metalfx const &) = delete;

	// the device extension it needs, asked for before the device is made
	static char const *device_extension();
	// the timeline semaphore shared with metal, the metal queue, and whether the gpu has the temporal scaler. false: Reason tells why
	bool init(VkDevice Device, std::string &Reason);
	// the gpu is done with everything (the device is idle)
	void shutdown();
	bool available() const;
	// the size the scene is drawn at for the window of the size Output and the part Scale of it, kept within the scales the gpu
	// takes. false: it can't upscale to Output
	bool plan(glm::ivec2 const &Output, float Scale, glm::ivec2 &Render);
	// for the sizes planned: the bias of the mipmaps of the textures of the scene, the number of the offsets the jitter goes through
	float lod_bias() const;
	std::uint32_t jitter_phases() const;
	// the timeline semaphore the two submits of a frame signal and wait for
	VkSemaphore semaphore() const;
	// the render thread, once the first submit of the frame is made: the scaler on the metal queue, after the gpu reached Wait of the
	// semaphore. it signals Signal whatever happens, so that the second submit never waits for ever
	void encode(frame_inputs const &Inputs, std::uint64_t Wait, std::uint64_t Signal);
	// what went wrong on the render thread, the first time, or empty; the main thread takes it once the render thread is done
	std::string sync();
	// the scaler couldn't be made or run: metalfx stays off from then on
	bool failed() const;
	// the sizes, for the statistics
	std::string info() const;

	struct state;

  private:
	std::unique_ptr<state> m_state;
};

} // namespace vk14
