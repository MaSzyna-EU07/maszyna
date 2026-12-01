/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the map of the haze of the snow the vehicles throw up in the vulkan renderer (gfx::snow_wake_field, opengl46_snow_wake): the
// image of the map. the rectangles it is given in a frame are copied at once with the commands of the frame (flush()), from a
// staging buffer of the slot of the frame, made once as large as the map and used again when the slot comes round: the map
// changes every frame for a while after each train

#pragma once

#include "rendering/common/snowwakefield.h"
#include "rendering/vulkan14/vulkan14memory.h"

#include <memory>
#include <vector>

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
	// Value: of the timeline the gpu reaches when it's done with the frame being recorded, Slot: the frame in flight it is recorded
	// in, whose staging buffer the gpu is done with by now
	void begin_frame(std::uint64_t const Value, std::uint32_t const Slot)
	{
		m_value = Value;
		m_slot = Slot;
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
	// the staging buffer of the slot of the frame, large enough for Size bytes; null when it can't be made
	buffer *staging(VkDeviceSize const Size);

	allocator *m_memory{nullptr};
	deletion_queue *m_deletions{nullptr};
	std::uint64_t m_value{0};
	std::uint32_t m_slot{0};
	std::shared_ptr<image> m_map;
	std::vector<std::unique_ptr<buffer>> m_staging; // by the slot of the frame
	bool m_stagingfailed{false}; // logged once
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
