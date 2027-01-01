/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "rendering/vulkan14/vulkan14water.h"
#include "rendering/vulkan14/vulkan14commands.h"
#include "utilities/Logs.h"

#include <algorithm>

#include <cstring>
#include <format>
#include <utility>

namespace vk14
{

namespace
{

std::uint32_t groups(std::size_t const Count)
{
	return static_cast<std::uint32_t>((Count + gl::WATER_GROUP_SIZE - 1) / gl::WATER_GROUP_SIZE);
}

VkBufferUsageFlags constexpr storage_usage{VK_BUFFER_USAGE_STORAGE_BUFFER_BIT | VK_BUFFER_USAGE_TRANSFER_DST_BIT | VK_BUFFER_USAGE_TRANSFER_SRC_BIT};

} // namespace

windscreen_water::~windscreen_water()
{
	// the materials may be gone already
	set_host({});
	destroy();
}

bool windscreen_water::init(compute_resources const &Resources, host Host)
{
	m_device = Resources.device;
	m_pipelines = &Resources.pipelines;
	m_shaders = &Resources.shaders;
	m_passlayout = Resources.passlayout;
	m_memory = &Resources.memory;
	m_uploads = &Resources.uploads;
	m_deletions = &Resources.deletions;
	m_ring = &Resources.ring;
	m_alignment = std::max<VkDeviceSize>(Resources.alignment, 16);
	m_host = std::move(Host);
	// the cells of the rain: the pass sets hold their buffer from the start (made later, the sets of the passes and of the cullings
	// would have to be written anew in the middle of a frame). without it a small stand-in, which no glass reads (the glasses with
	// rain stay dry, the rest of the simulation works on)
	m_raincells = std::make_shared<buffer>();
	m_raincellsfull = m_raincells->create(Resources.memory, static_cast<VkDeviceSize>(gl::RAIN_CELLS_COUNT * 16), storage_usage, memory_kind::device, "rain cells");
	if (false == m_raincellsfull)
	{
		ErrorLog(std::format("rain cells: no storage of {} MiB, the glasses with rain stay dry", gl::RAIN_CELLS_COUNT * 16 / (1024 * 1024)));
		m_raincells = std::make_shared<buffer>();
		if (false == m_raincells->create(Resources.memory, 65536, storage_usage, memory_kind::device, "rain cells"))
		{
			m_raincells.reset();
			return false;
		}
	}
	// the pass sets need a buffer to hold: a small one, which no glass reads (none gets a slot)
	m_full = false;
	m_storage = std::make_shared<buffer>();
	if (false == m_storage->create(Resources.memory, 65536, storage_usage, memory_kind::device, "windscreen water"))
	{
		m_storage.reset();
		return false;
	}
	return true;
}

bool windscreen_water::makeStorage(command_stream *const Commands, bool const Layer)
{
	auto const size{static_cast<VkDeviceSize>(Layer ? gl::WATER_STORAGE_SIZE : gl::WATER_LAYER_OFFSET)};
	if (m_full && (m_storage->size() >= size))
	{
		return true;
	}
	auto made{std::make_shared<buffer>()};
	if (false == made->create(*m_memory, size, storage_usage, memory_kind::device, "windscreen water"))
	{
		ErrorLog(std::format("windscreen water: no storage of {} MiB, {}", size / (1024 * 1024), Layer ? "the glasses of the snow go without its layer" : "the windscreens make their water up"));
		return false;
	}
	auto const before{std::exchange(m_storage, std::move(made))};
	auto const kept{std::exchange(m_full, true)};
	m_cleared = false;
	begin(Commands);
	if (kept)
	{
		// the glasses set up already: after the fill above and after what the kernels wrote into the old storage
		memory_barrier(Commands, VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT, VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT | VK_ACCESS_2_TRANSFER_WRITE_BIT, VK_PIPELINE_STAGE_2_COPY_BIT,
		               VK_ACCESS_2_TRANSFER_READ_BIT | VK_ACCESS_2_TRANSFER_WRITE_BIT);
		VkBufferCopy2 region{};
		region.sType = VK_STRUCTURE_TYPE_BUFFER_COPY_2;
		region.size = before->size();
		VkCopyBufferInfo2 copy{};
		copy.sType = VK_STRUCTURE_TYPE_COPY_BUFFER_INFO_2;
		copy.srcBuffer = before->handle();
		copy.dstBuffer = m_storage->handle();
		copy.regionCount = 1;
		copy.pRegions = &region;
		Commands->copy_buffer2(&copy);
		memory_barrier(Commands, VK_PIPELINE_STAGE_2_COPY_BIT, VK_ACCESS_2_TRANSFER_WRITE_BIT, VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT,
		               VK_ACCESS_2_SHADER_STORAGE_READ_BIT | VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT | VK_ACCESS_2_TRANSFER_WRITE_BIT);
	}
	m_deletions->push(m_uploads->current_value(), [before]() { /* destroyed with the capture once the frames in flight are done */ });
	return true;
}

void windscreen_water::destroy()
{
	if (m_device == VK_NULL_HANDLE)
	{
		return;
	}
	for (auto &kernel : m_kernels)
	{
		kernel.destroy(m_device);
	}
	m_raincellkernel.destroy(m_device);
	m_raincelltried = false;
	m_raincellsfull = false;
	m_raincellsvalid = false;
	m_raincells.reset();
	m_storage.reset();
	m_full = false;
	m_device = VK_NULL_HANDLE;
	m_cleared = false;
	m_snowkernels = true;
	reset();
}

bool windscreen_water::gpu_init()
{
	if ((m_device == VK_NULL_HANDLE) || (false == bool(m_host.commands)) || (false == bool(m_host.texture)))
	{
		return false;
	}
	std::array<char const *, pass::count> const names{"water_trail.comp", "water_spawn.comp", "water_move.comp", "water_clear.comp", "water_grid.comp",
	                                                  "water_merge.comp", "water_gather.comp", "water_settle.comp", "water_bake.comp", "water_snow.comp",
	                                                  "water_snowlayer.comp"};
	// makes the kernel of a pass, under the guard against the driver crashing on it (the compiler of the NVIDIA driver 610.88 did on
	// water_snowlayer.comp): the glasses then go without the snow, or without the simulation. false when it's one of the snow and
	// can't be made: those are optional, without them the glasses of the snow stay clear and the rain works on. the others throw then
	auto const makekernel = [this, &names](std::size_t const Pass) {
		try
		{
			if (false == m_kernels[Pass].create(m_device, *m_pipelines, m_shaders->get(names[Pass]), m_passlayout, {}, names[Pass], PipelineGuard::driverCrash))
			{
				throw gfx::shader_exception(std::string("no compute pipeline of ") + names[Pass]);
			}
			return true;
		}
		catch (gfx::shader_exception const &e)
		{
			if (Pass < pass::snow)
			{
				throw;
			}
			ErrorLog("windscreen water: can't use " + std::string(names[Pass]) + ", the glasses of the snow stay clear: " + std::string(e.what()));
			m_snowkernels = false;
			return false;
		}
	};
	try
	{
		for (std::size_t i = 0; i < names.size(); ++i)
		{
			if (false == makekernel(i))
			{
				break;
			}
		}
	}
	catch (gfx::shader_exception const &e)
	{
		ErrorLog("windscreen water: can't use the programs of the simulation: " + std::string(e.what()));
		return false;
	}
	return true;
}

void windscreen_water::begin(command_stream *const Commands)
{
	// the glasses of the frames before read the storage, the fills and the copies write it
	memory_barrier(Commands, VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT, VK_ACCESS_2_SHADER_STORAGE_READ_BIT | VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT | VK_ACCESS_2_TRANSFER_WRITE_BIT,
	               VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT | VK_PIPELINE_STAGE_2_CLEAR_BIT, VK_ACCESS_2_SHADER_STORAGE_READ_BIT | VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT | VK_ACCESS_2_TRANSFER_WRITE_BIT);
	if (false == m_cleared)
	{
		// nothing in the storage yet
		m_cleared = true;
		Commands->fill_buffer(m_storage->handle(), 0, VK_WHOLE_SIZE, 0);
		compute_barrier(Commands);
	}
}

void windscreen_water::gpu_setup(std::size_t const Slot, std::vector<glm::vec4> const &Axes)
{
	auto const commands{m_host.commands()};
	if ((commands == nullptr) || (false == makeStorage(commands, false)))
	{
		return;
	}
	auto info{layer_info(Slot, Axes)};
	if (std::ranges::any_of(info, [](std::uint32_t const Word) { return Word != 0; }) && (false == makeStorage(commands, true)))
	{
		info.fill(0);
	}
	begin(commands);
	// the drops, the grid, the paths, the header and the counts of the slot cleared with the commands of the frame
	auto const parts{gl::water_slot_parts(Slot)};
	for (std::size_t part = 0; part < parts.size(); ++part)
	{
		if (part != 1)
		{
			commands->fill_buffer(m_storage->handle(), static_cast<VkDeviceSize>(parts[part].first), static_cast<VkDeviceSize>(parts[part].second), 0);
		}
	}
	// where the layer of its snow lies, a word at a time
	for (std::size_t word = 0; word < info.size(); ++word)
	{
		commands->fill_buffer(m_storage->handle(), static_cast<VkDeviceSize>(gl::WATER_LAYER_INFO_OFFSET + gl::WATER_LAYER_INFO_SIZE * Slot + 4 * word), 4, info[word]);
	}
	// the axes of the map copied after that, from a staging buffer kept until the gpu is done with the frame
	auto const size{std::min<VkDeviceSize>(static_cast<VkDeviceSize>(parts[1].second), static_cast<VkDeviceSize>(Axes.size() * sizeof(glm::vec4)))};
	auto staging{std::make_shared<buffer>()};
	if ((false == staging->create(*m_memory, size, VK_BUFFER_USAGE_TRANSFER_SRC_BIT, memory_kind::upload, "windscreen water map")) || (staging->mapped() == nullptr))
	{
		ErrorLog("windscreen water: no staging buffer for the map of a glass");
		compute_barrier(commands);
		return;
	}
	std::memcpy(staging->mapped(), Axes.data(), static_cast<std::size_t>(size));
	staging->flush(0, size);
	VkBufferCopy2 region{};
	region.sType = VK_STRUCTURE_TYPE_BUFFER_COPY_2;
	region.dstOffset = static_cast<VkDeviceSize>(parts[1].first);
	region.size = size;
	VkCopyBufferInfo2 copy{};
	copy.sType = VK_STRUCTURE_TYPE_COPY_BUFFER_INFO_2;
	copy.srcBuffer = staging->handle();
	copy.dstBuffer = m_storage->handle();
	copy.regionCount = 1;
	copy.pRegions = &region;
	commands->copy_buffer2(&copy);
	compute_barrier(commands);
	m_deletions->push(m_uploads->current_value(), [staging]() { /* destroyed with the capture once the frames in flight are done */ });
}

void windscreen_water::update_rain_cells(float const Time, float const Rain)
{
	m_raincellsvalid = false;
	if ((m_device == VK_NULL_HANDLE) || (false == bool(m_raincells)) || (false == m_raincellsfull) || (Rain <= 0.f) || (false == bool(m_host.commands)))
	{
		return;
	}
	if (false == m_raincelltried)
	{
		m_raincelltried = true;
		try
		{
			if (false == m_raincellkernel.create(m_device, *m_pipelines, m_shaders->get("rain_cells.comp"), m_passlayout, {}, "rain_cells.comp"))
			{
				ErrorLog("rain cells: no compute pipeline of rain_cells.comp, the glasses with rain stay dry");
			}
		}
		catch (gfx::shader_exception const &e)
		{
			ErrorLog("rain cells: can't use rain_cells.comp: " + std::string(e.what()));
		}
	}
	if (false == bool(m_raincellkernel))
	{
		return;
	}
	auto const commands{m_host.commands()};
	if (commands == nullptr)
	{
		return;
	}
	// the glasses of the frames before read the cells, this one writes them
	memory_barrier(commands, VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT, VK_ACCESS_2_SHADER_STORAGE_READ_BIT | VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT, VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
	               VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT);
	struct constants
	{
		float time;
		float rain;
		std::int32_t pass;
		float pad;
	};
	auto const groups = [](std::size_t const Count) { return static_cast<std::uint32_t>((Count + gl::RAIN_CELLS_GROUP_SIZE - 1) / gl::RAIN_CELLS_GROUP_SIZE); };
	std::vector const descriptors{buffer_descriptor(m_raincells->handle(), 0, VK_WHOLE_SIZE)};
	// the cells, then the reach of the drops into the quarters of each drop cell, which reads them
	m_raincellkernel.dispatch(commands, descriptors, constants{Time, Rain, 0, 0.f}, groups(gl::RAIN_MASK_BASE));
	compute_barrier(commands);
	m_raincellkernel.dispatch(commands, descriptors, constants{Time, Rain, 1, 0.f}, groups(gl::RAIN_CELLS_COUNT - gl::RAIN_MASK_BASE));
	compute_barrier(commands);
	m_raincellsvalid = true;
}

ring_slice windscreen_water::block(gl::water_ubs const &Block)
{
	auto const slice{m_ring->allocate(sizeof(gl::water_ubs), m_alignment)};
	if (slice)
	{
		std::memcpy(slice.data, &Block, sizeof(gl::water_ubs));
	}
	return slice;
}

bool windscreen_water::gpu_bake(std::size_t const Slot, texture_handle const Mask, gl::water_ubs const &Block)
{
	auto const commands{m_host.commands()};
	if ((commands == nullptr) || (false == m_full) || (Mask == null_handle))
	{
		return false;
	}
	VkImageView view{VK_NULL_HANDLE};
	VkSampler sampler{VK_NULL_HANDLE};
	if ((false == m_host.texture(Mask, view, sampler)) || (view == VK_NULL_HANDLE))
	{
		return false;
	}
	auto const slice{block(Block)};
	if (false == bool(slice))
	{
		return false;
	}
	begin(commands);
	m_kernels[pass::bake].run(commands,
	                          {buffer_descriptor(m_storage->handle(), 0, VK_WHOLE_SIZE), buffer_descriptor(slice.buffer, slice.offset, sizeof(gl::water_ubs)), buffer_descriptor(m_storage->handle(), 0, VK_WHOLE_SIZE),
	                           image_descriptor(sampler, view, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL)},
	                          groups(static_cast<std::size_t>(gl::WATER_MAP) * gl::WATER_MAP));
	compute_barrier(commands);
	return true;
}

bool windscreen_water::gpu_snow_layer(std::size_t const Slot, texture_handle const Atlas, texture_handle const Normal, gl::water_ubs const &Block)
{
	auto const commands{m_host.commands()};
	if ((commands == nullptr) || (false == m_full) || (m_storage->size() < gl::WATER_STORAGE_SIZE) || (false == m_snowkernels) || (Slot >= gl::WATER_SLOTS))
	{
		return false;
	}
	VkImageView atlasview{VK_NULL_HANDLE};
	VkSampler atlassampler{VK_NULL_HANDLE};
	VkImageView normalview{VK_NULL_HANDLE};
	VkSampler normalsampler{VK_NULL_HANDLE};
	if ((false == m_host.texture(Atlas, atlasview, atlassampler)) || (atlasview == VK_NULL_HANDLE) || (false == m_host.texture(Normal, normalview, normalsampler)) ||
	    (normalview == VK_NULL_HANDLE))
	{
		return false;
	}
	auto const slice{block(Block)};
	if (false == bool(slice))
	{
		return false;
	}
	begin(commands);
	m_kernels[pass::snowlayer].run(commands,
	                               {buffer_descriptor(m_storage->handle(), 0, VK_WHOLE_SIZE), buffer_descriptor(slice.buffer, slice.offset, sizeof(gl::water_ubs)), buffer_descriptor(m_storage->handle(), 0, VK_WHOLE_SIZE),
	                                image_descriptor(atlassampler, atlasview, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL), image_descriptor(normalsampler, normalview, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL)},
	                               groups(gl::WATER_LAYER_TEXELS));
	compute_barrier(commands);
	return true;
}

void windscreen_water::gpu_step(gl::water_ubs const &Block, std::uint32_t const Tries)
{
	auto const commands{m_host.commands()};
	if ((commands == nullptr) || (false == m_full))
	{
		return;
	}
	auto const slice{block(Block)};
	if (false == bool(slice))
	{
		return;
	}
	begin(commands);
	std::vector const descriptors{buffer_descriptor(m_storage->handle(), 0, VK_WHOLE_SIZE), buffer_descriptor(slice.buffer, slice.offset, sizeof(gl::water_ubs)), buffer_descriptor(m_storage->handle(), 0, VK_WHOLE_SIZE)};
	auto const run = [&](pass const Pass, std::uint32_t const Groups) {
		if (Groups == 0)
		{
			return;
		}
		m_kernels[Pass].run(commands, descriptors, Groups, gl::WATER_SLOTS);
		compute_barrier(commands);
	};
	auto const drops{groups(gl::WATER_DROPS)};
	auto const cells{groups(static_cast<std::size_t>(gl::WATER_GRID) * gl::WATER_GRID)};
	// the drops only where a glass of the water is (the glasses of the snow have passes of their own)
	auto const water{std::ranges::any_of(Block.slots, [](glm::vec4 const &Slot) { return Slot.z > 0.5f; })};
	auto const drop_groups{water ? drops : 0u};
	auto const cell_groups{water ? cells : 0u};
	// the wetted paths the blades went over in the step wiped
	if (water && (Block.blades != Block.blades_before))
	{
		run(pass::trail, groups(static_cast<std::size_t>(gl::WATER_TRAIL) * gl::WATER_TRAIL));
	}
	run(pass::spawn, water ? groups(Tries) : 0u);
	run(pass::move, drop_groups);
	run(pass::clear, cell_groups);
	run(pass::grid, drop_groups);
	run(pass::merge, drop_groups);
	run(pass::gather, drop_groups);
	run(pass::settle, drop_groups);
	run(pass::clear, cell_groups);
	run(pass::grid, drop_groups);
	// the snow of the glasses of the snow, a texel of their maps a thread
	if ((Block.snow_slots != glm::vec4{0.f}) && m_snowkernels)
	{
		run(pass::snow, groups(static_cast<std::size_t>(gl::WATER_MAP) * gl::WATER_MAP));
	}
}

} // namespace vk14
