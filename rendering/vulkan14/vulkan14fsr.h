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
// fsraa is the same at the full size. it runs on any gpu. the headers of the sdk aren't part of the repository
// (tools/fetch_fsr_sdk.cmake, FSR_SDK_ROOT), the library of the sdk (amd_fidelityfx_vk.dll) is loaded from the directory of the
// program when the renderer starts; without either fsr is never available and the renderer takes taa

#pragma once

#include "rendering/vulkan14/vulkan14upscaler.h"

#include <memory>
#include <string>
#include <vector>

namespace vk14
{

class Fsr final : public Upscaler
{
  public:
	Fsr();
	~Fsr() override;

	// the program was built with the sdk
	static bool Compiled();
	// the extensions of the device the library takes for granted, asked for before the device is made
	static void DeviceExtensions(std::vector<std::string> &Extensions);
	// the library of the sdk loaded for the device. false: Reason tells why
	bool Init(VkPhysicalDevice Physical, VkDevice Device, std::string &Reason);
	// the gpu is done with everything (the device is idle)
	void Shutdown();

	bool available() const override;
	// the context of fsr is made here, for the sizes planned
	bool plan(glm::ivec2 const &Output, float Scale, glm::ivec2 &Render) override;
	float lod_bias() const override;
	std::uint32_t jitter_phases() const override;
	void evaluate(command_stream &Commands, frame_inputs const &Inputs, deletion_queue &Deletions, std::uint64_t Value) override;
	std::string sync() override;
	bool failed() const override;
	char const *name() const override
	{
		return "fsr";
	}
	std::string info() const override;
	void draw_debug_ui() override;

	struct State;

  private:
	std::unique_ptr<State> m_state;
};

} // namespace vk14
