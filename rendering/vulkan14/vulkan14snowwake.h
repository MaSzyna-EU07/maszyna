/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the map of the haze of the snow the vehicles throw up in the vulkan renderer (gfx::snow_wake_field, opengl46_snow_wake): the
// image of the map. the rectangles it is given in a frame are copied at once from one staging buffer, with the commands of the
// frame (flush()), as the maps of the occlusion of the sky are (vk14::sky_occlusion_maps)

#pragma once

#include "rendering/common/snowwakefield.h"
#include "rendering/vulkan14/vulkan14memory.h"

#include <memory>

namespace vk14
{

class command_stream;

class snow_wake_map : public gfx::snow_wake_field
{
  public:
	snow_wake_map() = default;
	~snow_wake_map() override;
	// Memory, Deletions: what the map is made and let go with; called once
	void init(allocator &Memory, deletion_queue &Deletions);
	// the map goes (the device is about to)
	void destroy();
	// the value of the timeline the gpu reaches when it's done with the frame being recorded
	void begin_frame(std::uint64_t const Value)
	{
		m_value = Value;
	}
	// the rectangles given in the frame copied to the map, which is left in the layout the fog reads it in
	void flush(command_stream *Commands);
	// the map once it was written, for the pass sets; null: the stand-in is read
	image *map() const
	{
		return m_ready ? m_map.get() : nullptr;
	}

  protected:
	bool gpu_allocate(int const Side) override;
	void gpu_release() override;
	void gpu_upload(int const X, int const Y, int const Width, int const Height, std::uint16_t const *Texels) override;

  private:
	void let_go();

	allocator *m_memory{nullptr};
	deletion_queue *m_deletions{nullptr};
	std::uint64_t m_value{0};
	std::shared_ptr<image> m_map;
	bool m_ready{false};
	bool m_fresh{false}; // just made: cleared before the first copy
	// the rectangles waiting for the copy: where, and their data one after another
	struct patch
	{
		int x;
		int y;
		int width;
		int height;
		std::size_t offset; // in m_data
	};
	std::vector<patch> m_patches;
	std::vector<std::uint8_t> m_data;
};

} // namespace vk14
