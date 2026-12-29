/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <array>
#include <memory>

#include "rendering/common/drivercrashguard.h"
#include "rendering/common/windscreenwater.h"
#include "gl/shader.h"
#include "gl/ssbo.h"
#include "gl/ubo.h"

// the water on the windscreens for the opengl 4.6 renderer (gfx::windscreen_water): the storage of the water, the block of the
// step and the compute programs
class opengl46_windscreen_water : public gfx::windscreen_water
{
  public:
	opengl46_windscreen_water() = default;
	~opengl46_windscreen_water() override = default;

	// the storage bound to its point for the glasses drawn next (the bindings are kept by every context of its own). the cells
	// of the rain are always there and bound, made at the first call
	void bind();
	// the drops and the rivulets of the cells of the glasses with rain (mat_rain_windscreen, rain_cells.comp) worked out for the
	// time of the frame (scene_ubs.time), once a frame before the passes; nothing while it doesn't rain
	void update_rain_cells(float Time, float Rain);
	// whether the cells were worked out in this frame (the last update_rain_cells()): only then the glasses read them
	// (scene_ubs.rain_state.w)
	bool rain_cells_valid() const
	{
		return m_raincellsvalid;
	}
	// the next of the programs of the simulation compiled ahead of its first step (a few seconds each where the driver has none
	// of them kept, at the first start of a new version), so the loading screen stays while they're made. false once all are
	bool prepare_next();
	static constexpr std::size_t program_count() { return pass::count + 1; } // the passes and the cells of the rain

  protected:
	bool gpu_init() override;
	void gpu_setup(std::size_t Slot, std::vector<glm::vec4> const &Axes) override;
	bool gpu_bake(std::size_t Slot, texture_handle Mask, gl::water_ubs const &Block) override;
	void gpu_step(gl::water_ubs const &Block, std::uint32_t Tries) override;
	bool gpu_snow_layer(std::size_t Slot, texture_handle Atlas, texture_handle Normal, gl::water_ubs const &Block) override;

  private:
	// the passes of the step, in their order
	enum pass
	{
		trail,
		spawn,
		move,
		clear,
		grid,
		merge,
		gather,
		settle,
		bake,
		snow,
		snowlayer,
		count
	};
	std::array<std::unique_ptr<gl::program>, pass::count> m_programs;
	std::unique_ptr<gl::ssbo> m_storage;
	std::unique_ptr<gl::ubo> m_block;
	std::unique_ptr<gl::program> m_raincellprogram;
	std::unique_ptr<gl::ssbo> m_raincells;
	bool m_raincelltried{false};
	bool m_raincellsvalid{false}; // the cells worked out in this frame
	bool m_nosnow{false}; // a pass of the snow didn't compile: the snow is left out
	// the programs are made under the guard against the driver crashing on them (the compiler of the NVIDIA driver 610.88 did on
	// water_snowlayer.comp), started with the first of them, in the context of the driver
	gfx::DriverCrashGuard crashGuard;
	bool crashGuardStarted{false};

	bool make_program(std::size_t Index);
	// the program of a pass made under crashGuard; false when the driver crashed on it, now or before. throws gl::shader_exception
	bool makeGuardedProgram(std::size_t index);
	void make_rain_cells_program();
	// the storage bound for the passes, both its views (water.glsl)
	void bind_storage() const;
	// the storage of the cells made, once, cleared
	void make_rain_cells_storage();
};
