/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "rendering/vulkan14/vulkan14snowwake.h"

#include "rendering/vulkan14/vulkan14commands.h"
#include "utilities/Logs.h"

#include <cstring>

namespace vk14
{

namespace
{

// the compute pass of the fog reads it; the other stages have it in their pass sets
VkPipelineStageFlags2 const READ_STAGES{VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT | VK_PIPELINE_STAGE_2_VERTEX_SHADER_BIT | VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT};

} // namespace

SnowWakeMap::~SnowWakeMap()
{
	letGo();
}

void SnowWakeMap::Init(allocator &Memory, deletion_queue &Deletions)
{
	m_memory = &Memory;
	m_deletions = &Deletions;
}

void SnowWakeMap::Destroy()
{
	// the device is idle: the map and the staging buffers go at once
	m_deletions = nullptr;
	letGo();
	m_staging.clear();
	m_memory = nullptr;
}

bool SnowWakeMap::gpuAllocate(int const Side)
{
	letGo();
	if ((m_memory == nullptr) || (Side <= 0))
	{
		return false;
	}
	image_desc desc;
	desc.format = VK_FORMAT_R16G16B16A16_SFLOAT;
	desc.extent = {static_cast<std::uint32_t>(Side), static_cast<std::uint32_t>(Side), 1};
	desc.usage = VK_IMAGE_USAGE_SAMPLED_BIT | VK_IMAGE_USAGE_TRANSFER_DST_BIT;
	m_map = std::make_shared<image>();
	if (false == m_map->create(*m_memory, desc, "snow wake"))
	{
		m_map.reset();
		return false;
	}
	m_ready = false;
	m_fresh = true;
	return true;
}

void SnowWakeMap::gpuRelease()
{
	letGo();
}

void SnowWakeMap::letGo()
{
	m_ready = false;
	m_fresh = false;
	m_patches.clear();
	m_data.clear();
	if ((m_deletions != nullptr) && m_map)
	{
		// the frames in flight may still read it: the deletion only holds it until they are done
		m_deletions->push(m_value, [map = std::move(m_map)]() { /* the image goes with the lambda */ });
	}
	m_map.reset();
}

buffer *SnowWakeMap::staging(VkDeviceSize const Size)
{
	if (m_slot >= m_staging.size())
	{
		m_staging.resize(static_cast<std::size_t>(m_slot) + 1);
	}
	auto &slot{m_staging[m_slot]};
	if (slot && (slot->size() >= Size))
	{
		return slot.get();
	}
	// the gpu is done with the frame which used the slot before, so the smaller buffer can go at once. the new one is as large as
	// a whole map of the level, the most a frame gives
	auto const side{static_cast<VkDeviceSize>(LayoutOf(snow_wake::LEVEL_MAX).side)};
	auto made{std::make_unique<buffer>()};
	if ((false == made->create(*m_memory, std::max(Size, side * side * 4 * sizeof(std::uint16_t)), VK_BUFFER_USAGE_TRANSFER_SRC_BIT, memory_kind::upload, "snow wake upload")) || (made->mapped() == nullptr))
	{
		if (false == m_stagingfailed)
		{
			ErrorLog("snow wake: no staging buffer for the map");
			m_stagingfailed = true;
		}
		return nullptr;
	}
	slot = std::move(made);
	return slot.get();
}

void SnowWakeMap::gpuUpload(int const X, int const Y, int const Width, int const Height, std::uint16_t const *Texels)
{
	if ((false == bool(m_map)) || (Width <= 0) || (Height <= 0))
	{
		return;
	}
	auto const size{static_cast<std::size_t>(Width) * Height * 4 * sizeof(std::uint16_t)};
	auto const offset{m_data.size()};
	m_data.resize(offset + size);
	std::memcpy(m_data.data() + offset, Texels, size);
	m_patches.emplace_back(X, Y, Width, Height, offset);
}

void SnowWakeMap::Flush(command_stream *Commands)
{
	if ((Commands == nullptr) || (false == bool(m_map)) || (m_patches.empty() && (false == m_fresh)))
	{
		return;
	}
	transition(Commands, *m_map, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, VK_PIPELINE_STAGE_2_COPY_BIT | VK_PIPELINE_STAGE_2_CLEAR_BIT, VK_ACCESS_2_TRANSFER_WRITE_BIT);
	if (m_fresh)
	{
		// nothing of the haze where no rectangle was given yet
		VkClearColorValue const none{};
		VkImageSubresourceRange const all{VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};
		Commands->clear_color_image(m_map->handle(), VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, &none, 1, &all);
		m_fresh = false;
	}
	if (false == m_patches.empty())
	{
		if (auto const *source{staging(static_cast<VkDeviceSize>(m_data.size()))}; source != nullptr)
		{
			std::memcpy(source->mapped(), m_data.data(), m_data.size());
			source->flush(0, static_cast<VkDeviceSize>(m_data.size()));
			std::vector<VkBufferImageCopy2> regions;
			regions.reserve(m_patches.size());
			for (auto const &entry : m_patches)
			{
				VkBufferImageCopy2 region{};
				region.sType = VK_STRUCTURE_TYPE_BUFFER_IMAGE_COPY_2;
				region.bufferOffset = static_cast<VkDeviceSize>(entry.offset);
				region.imageSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 1};
				region.imageOffset = {entry.x, entry.y, 0};
				region.imageExtent = {static_cast<std::uint32_t>(entry.width), static_cast<std::uint32_t>(entry.height), 1};
				regions.push_back(region);
			}
			VkCopyBufferToImageInfo2 info{};
			info.sType = VK_STRUCTURE_TYPE_COPY_BUFFER_TO_IMAGE_INFO_2;
			info.srcBuffer = source->handle();
			info.dstImage = m_map->handle();
			info.dstImageLayout = VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL;
			info.regionCount = static_cast<std::uint32_t>(regions.size());
			info.pRegions = regions.data();
			Commands->copy_buffer_to_image2(&info);
		}
		else
		{
			// the rectangles are lost, and with them what the map held where the haze was and is no more: the field takes them
			// as given, so nothing of the haze is drawn rather than what is left of an old one
			VkClearColorValue const none{};
			VkImageSubresourceRange const all{VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};
			Commands->clear_color_image(m_map->handle(), VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, &none, 1, &all);
		}
	}
	transition(Commands, *m_map, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL, READ_STAGES, VK_ACCESS_2_SHADER_SAMPLED_READ_BIT);
	m_patches.clear();
	m_data.clear();
	m_ready = true;
}

} // namespace vk14
