/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// amd fsr 3.1 (the upscaling of the fidelityfx sdk, built with WITH_FSR) of the main viewport, gfx.antialiasing fsr: the colour of the
// scene with its depth and velocities, drawn at the size gfx.buffer.percent gives, anti-aliased and upscaled to the size of the window.
// fsraa is the same at the full size. it runs on any gpu and takes the inputs dlss takes, from the same images (vulkan14dlss.h). the
// headers of the sdk aren't part of the repository (tools/fetch_fsr_sdk.cmake, FSR_SDK_ROOT), the library of the sdk
// (amd_fidelityfx_vk.dll) is loaded from the directory of the program when the renderer starts; without either fsr is never
// available and the renderer takes taa

#pragma once

#include "rendering/vulkan14/vulkan14common.h"

#include <glm/glm.hpp>

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace vk14
{

class command_stream;
class image;
class deletion_queue;

class Fsr
{
  public:
	// what a frame gives it, the images in the states the dispatch takes (the inputs read by the shaders, the output a storage
	// image in the general layout)
	struct FrameInputs
	{
		image *colour{nullptr}; // hdr, linear, before the exposure
		image *depth{nullptr}; // reverse z
		image *motion{nullptr}; // the velocities to the last frame, in parts of the image (uv), without the offset of the frame
		image *exposure{nullptr}; // 1x1, the exposure the tonemapping applies; null: fsr works it out itself
		image *reactive{nullptr}; // 0..1, how little of the history a pixel is to take (gfx.upscaler.reactivemask); null: none
		image *output{nullptr}; // the size of the window
		// the offset of the projection of the frame in pixels of the colour, along its columns and rows
		glm::vec2 jitter{0.f};
		bool reset{false}; // the last frames have nothing to do with this one
		float frameTime{0.f}; // milliseconds
		// the camera: the planes of its projection and its vertical field of view in radians
		float znear{0.1f};
		float zfar{1000.f};
		float fov{1.f};
	};

	Fsr();
	~Fsr();
	Fsr(Fsr const &) = delete;
	Fsr &operator=(Fsr const &) = delete;

	// whether the program was built with the sdk (WITH_FSR); without it fsr is never available
	static bool Compiled();
	// the extensions of the device the library takes for granted, asked for before the device is made
	static void DeviceExtensions(std::vector<std::string> &extensions);
	// the library of the sdk loaded for the device. false: reason tells why
	bool Init(VkPhysicalDevice physical, VkDevice device, std::string &reason);
	// the gpu is done with everything (the device is idle)
	void Shutdown();
	bool Available() const;
	// the size the scene is drawn at for the window of the size output and the part scale of it (1: the native anti-aliasing), kept
	// within the ratios of the quality modes of fsr; the context of fsr is made here for them. false: it can't upscale to output
	// with frames on the gpu the context there before goes once it's past value of the timeline (deletions)
	bool Plan(glm::ivec2 const &output, float scale, glm::ivec2 &render, deletion_queue *deletions = nullptr, std::uint64_t value = 0);
	// for the sizes planned: the bias of the mipmaps of the textures of the scene, the number of the offsets the jitter goes through
	float LodBias() const;
	std::uint32_t JitterPhases() const;
	// the dispatch recorded to commands (the replay does it on the command buffer of the frame). the context is made anew for other
	// sizes, the old one goes once the gpu is past value of the timeline
	void Evaluate(command_stream &commands, FrameInputs const &inputs, deletion_queue &deletions, std::uint64_t value);
	// what the replay of the last frame left taken over for the main thread, once the replay is done; what went wrong, the first
	// time, or empty
	std::string Sync();
	// the context couldn't be made or dispatched: fsr stays off from then on (as of the last Sync())
	bool Failed() const;
	// the mode and the sizes, for the statistics (as of the last Sync())
	std::string Info() const;
	// the part of the debug window
	void DrawDebugUi();

  private:
	struct State;
	std::unique_ptr<State> state;
};

} // namespace vk14
