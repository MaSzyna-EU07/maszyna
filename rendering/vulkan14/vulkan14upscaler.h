/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// what the renderer asks of the temporal upscaler of the main viewport, dlss (vulkan14dlss.h) or fsr (vulkan14fsr.h): the scene drawn
// smaller with the jitter of the temporal anti-aliasing, anti-aliased and upscaled to the size of the window

#pragma once

#include "rendering/vulkan14/vulkan14common.h"

#include <glm/glm.hpp>

#include <cstdint>
#include <string>

namespace vk14
{

class command_stream;
class image;
class deletion_queue;

class Upscaler
{
  public:
	// what a frame gives it, the images in the states the evaluation takes (the inputs read by the shaders, the output a storage
	// image in the general layout)
	struct frame_inputs
	{
		image *colour{nullptr}; // hdr, linear, before the exposure
		image *depth{nullptr}; // reverse z
		image *motion{nullptr}; // the velocities to the last frame, in parts of the image (uv), without the offset of the frame
		image *exposure{nullptr}; // 1x1, the exposure the tonemapping applies; null: the upscaler works it out itself
		image *output{nullptr}; // the size of the window
		// the offset of the projection of the frame in pixels of the colour, along its columns and rows
		glm::vec2 jitter{0.f};
		bool reset{false}; // the last frames have nothing to do with this one
		float frame_time{0.f}; // milliseconds
		// the camera: the planes of its projection and its vertical field of view in radians (fsr takes them, dlss doesn't)
		float znear{0.1f};
		float zfar{1000.f};
		float fov{1.f};
	};

	Upscaler() = default;
	virtual ~Upscaler() = default;
	Upscaler(Upscaler const &) = delete;
	Upscaler &operator=(Upscaler const &) = delete;

	virtual bool available() const = 0;
	// the size the scene is drawn at for the window of the size Output and the part Scale of it (1: the native anti-aliasing at the
	// size of the window), kept within what the upscaler takes. false: it can't upscale to Output
	virtual bool plan(glm::ivec2 const &Output, float Scale, glm::ivec2 &Render) = 0;
	// for the sizes planned: the bias of the mipmaps of the textures of the scene, the number of the offsets the jitter goes through
	virtual float lod_bias() const = 0;
	virtual std::uint32_t jitter_phases() const = 0;
	// the evaluation recorded to Commands (the replay does it on the command buffer of the frame); what it made for other sizes or
	// settings goes once the gpu is past Value of the timeline
	virtual void evaluate(command_stream &Commands, frame_inputs const &Inputs, deletion_queue &Deletions, std::uint64_t Value) = 0;
	// what the replay of the last frame left taken over for the main thread, once the replay is done; what went wrong, the first time,
	// or empty
	virtual std::string sync() = 0;
	// it couldn't upscale: it stays off from then on (as of the last sync())
	virtual bool failed() const = 0;
	// the name in the log, and the mode and the sizes for the statistics (as of the last sync())
	virtual char const *name() const = 0;
	virtual std::string info() const = 0;
	// the part of the debug window
	virtual void draw_debug_ui() = 0;
};

} // namespace vk14
