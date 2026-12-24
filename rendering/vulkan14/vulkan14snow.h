/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the snow lying around the camera in the vulkan renderer (environment/snowcover.h, Global.gfx_snow; opengl46_snow): the images the
// drifts are worked out into. gfx::SnowDrifts says when and which rows of the maps of the occlusion of the sky are worked out,
// the renderer runs snow_drift.comp and snow_settle.comp over them (vulkan14_renderer::update_snow()) into the cells every pass
// reads (bindings::SNOW_CELLS_TEX, snow.glsl), and draws the surface of the drifts (render_snow()). without the maps
// (gfx.skyvisibility no) the snow lies evenly on the surfaces turned up, and there are no drifts

#pragma once

#include "rendering/common/snowdrifts.h"
#include "rendering/vulkan14/vulkan14memory.h"

#include <memory>

namespace vk14
{

class sky_occlusion_maps;

class SnowCells
{
  public:
	SnowCells() = default;
	~SnowCells();
	SnowCells(SnowCells const &) = delete;
	SnowCells &operator=(SnowCells const &) = delete;

	// Memory, Deletions: what the images are made and let go with; called once
	void Init(allocator &Memory, deletion_queue &Deletions);
	// the images go (the device is about to)
	void Destroy();
	// the value of the timeline the gpu reaches when it's done with the frame being recorded
	void BeginFrame(std::uint64_t const Value)
	{
		value = Value;
	}
	// the rows of the drifts to work out in this frame, from the maps as they are after their update; none, and no drifts read,
	// without the snow, the maps, or the images
	gfx::SnowDrifts::Work Plan(sky_occlusion_maps const &Maps, glm::dvec3 const &Camera);
	// no drifts, the kernels can't be used
	void Reset()
	{
		drifts.Reset();
	}
	// the cells holding the drifts, null without them (the stand-in is read then)
	image *Cells() const
	{
		return drifts.Active() ? cells.get() : nullptr;
	}
	// the cells and the depths snow_drift.comp works out, for the kernels
	image *CellsTarget() const
	{
		return cells.get();
	}
	image *Drifted() const
	{
		return drifted.get();
	}
	gfx::SnowDrifts const &Drifts() const
	{
		return drifts;
	}

  private:
	bool allocate(int const Side);
	void letGo();

	allocator *memory{nullptr};
	deletion_queue *deletions{nullptr};
	std::uint64_t value{0};
	std::shared_ptr<image> cells; // four floats each (RGBA32F), snow.glsl
	std::shared_ptr<image> drifted; // RG32F, what snow_drift.comp works out
	int side{0};
	gfx::SnowDrifts drifts;
};

} // namespace vk14
