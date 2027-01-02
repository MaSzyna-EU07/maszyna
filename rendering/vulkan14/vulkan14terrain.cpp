/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "rendering/vulkan14/vulkan14terrain.h"
#include "rendering/vulkan14/vulkan14commands.h"
#include "rendering/vulkan14/vulkan14device.h"
#include "utilities/Logs.h"

#include <algorithm>
#include <array>
#include <iterator>
#include <memory>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace vk14
{

namespace
{

// the use the memory of the maps of the terrain counts to: they are named after the textures they're made for
constexpr std::string_view terrainMemoryUse{"terrain maps"};

std::uint32_t mip_count(std::uint32_t const Size)
{
	return static_cast<std::uint32_t>(std::floor(std::log2(std::max(Size, 1u)))) + 1;
}

// a transition of a range of the levels of the layers of a map: the layouts, and the stages and accesses of the commands before and
// after it
struct level_transition
{
	std::uint32_t level;
	std::uint32_t count;
	VkImageLayout from;
	VkImageLayout to;
	VkPipelineStageFlags2 srcstage;
	VkAccessFlags2 srcaccess;
	VkPipelineStageFlags2 dststage;
	VkAccessFlags2 dstaccess;
};

void transition_levels(command_stream *Commands, image const &Map, std::uint32_t const Layers, level_transition const &Step)
{
	VkImageMemoryBarrier2 entry{};
	entry.sType = VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER_2;
	entry.srcStageMask = Step.srcstage;
	entry.srcAccessMask = Step.srcaccess;
	entry.dstStageMask = Step.dststage;
	entry.dstAccessMask = Step.dstaccess;
	entry.oldLayout = Step.from;
	entry.newLayout = Step.to;
	entry.srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
	entry.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
	entry.image = Map.handle();
	entry.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, Step.level, Step.count, 0, Layers};
	VkDependencyInfo dependency{};
	dependency.sType = VK_STRUCTURE_TYPE_DEPENDENCY_INFO;
	dependency.imageMemoryBarrierCount = 1;
	dependency.pImageMemoryBarriers = &entry;
	Commands->pipeline_barrier2(&dependency);
}

// where a level of an image is in a buffer, which has the levels one after another
struct LevelPlace
{
	std::uint32_t width; // in texels
	std::uint32_t height;
	VkDeviceSize offset; // in cells
};

// Cell: the side of a cell of the buffer, a texel (1) or a block (4). Cells: how many of them the levels take
std::vector<LevelPlace> placeLevels(image_desc const &Desc, std::uint32_t const Cell, VkDeviceSize &Cells)
{
	std::vector<LevelPlace> levels;
	Cells = 0;
	for (std::uint32_t level = 0; level < Desc.mips; ++level)
	{
		auto const width{std::max(Desc.extent.width >> level, 1u)};
		auto const height{std::max(Desc.extent.height >> level, 1u)};
		levels.emplace_back(width, height, Cells);
		Cells += static_cast<VkDeviceSize>((width + Cell - 1) / Cell) * ((height + Cell - 1) / Cell);
	}
	return levels;
}

// the array left as it is: in blocks the noise of the normal maps of grass and gravel is some 5 of 255 off
constexpr std::size_t normalMaps{1};

constexpr std::uint32_t blockSide{4};
constexpr VkDeviceSize blockBytes{16};
constexpr VkDeviceSize texelBytes{4};
constexpr std::uint32_t encoderGroup{8}; // local_size_x and y of bc7_encode.comp

// the levels of a layer of an image in a buffer, for the copies between the two
std::vector<VkBufferImageCopy2> levelCopies(std::vector<LevelPlace> const &Levels, VkDeviceSize const CellBytes, std::uint32_t const Layer)
{
	std::vector<VkBufferImageCopy2> regions;
	for (std::uint32_t level = 0; level < Levels.size(); ++level)
	{
		VkBufferImageCopy2 region{};
		region.sType = VK_STRUCTURE_TYPE_BUFFER_IMAGE_COPY_2;
		region.bufferOffset = Levels[level].offset * CellBytes;
		region.imageSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, level, Layer, 1};
		region.imageExtent = {Levels[level].width, Levels[level].height, 1};
		regions.push_back(region);
	}
	return regions;
}

// the blocks of Source into Target (in TRANSFER_DST_OPTIMAL)
void copyBlocks(command_stream &Commands, buffer const &Source, image const &Target, std::vector<VkBufferImageCopy2> const &Regions)
{
	VkCopyBufferToImageInfo2 info{};
	info.sType = VK_STRUCTURE_TYPE_COPY_BUFFER_TO_IMAGE_INFO_2;
	info.srcBuffer = Source.handle();
	info.dstImage = Target.handle();
	info.dstImageLayout = VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL;
	info.regionCount = static_cast<std::uint32_t>(Regions.size());
	info.pRegions = Regions.data();
	Commands.copy_buffer_to_image2(&info);
}

// a map of a layer Side texels wide and high, drawn to
image_desc drawnDescription(int const Side, bool const Srgb)
{
	image_desc desc;
	desc.format = (Srgb ? VK_FORMAT_R8G8B8A8_SRGB : VK_FORMAT_R8G8B8A8_UNORM);
	desc.extent = {static_cast<std::uint32_t>(Side), static_cast<std::uint32_t>(Side), 1};
	desc.mips = mip_count(static_cast<std::uint32_t>(Side));
	desc.usage = VK_IMAGE_USAGE_SAMPLED_BIT | VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_TRANSFER_SRC_BIT | VK_IMAGE_USAGE_TRANSFER_DST_BIT;
	return desc;
}

bool isBlocks(VkFormat const Format)
{
	return (Format == VK_FORMAT_BC7_SRGB_BLOCK) || (Format == VK_FORMAT_BC7_UNORM_BLOCK);
}

// the layers of From into the first ones of To (in TRANSFER_DST_OPTIMAL), of the same size and format, with their mipmaps
void copy_layers(command_stream &Commands, image &From, image const &To)
{
	transition(&Commands, From, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, VK_PIPELINE_STAGE_2_COPY_BIT, VK_ACCESS_2_TRANSFER_READ_BIT);
	std::vector<VkImageCopy2> regions;
	for (std::uint32_t level = 0; level < From.desc().mips; ++level)
	{
		VkImageCopy2 region{};
		region.sType = VK_STRUCTURE_TYPE_IMAGE_COPY_2;
		region.srcSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, level, 0, From.desc().layers};
		region.dstSubresource = region.srcSubresource;
		region.extent = {std::max(From.desc().extent.width >> level, 1u), std::max(From.desc().extent.height >> level, 1u), 1};
		regions.push_back(region);
	}
	VkCopyImageInfo2 info{};
	info.sType = VK_STRUCTURE_TYPE_COPY_IMAGE_INFO_2;
	info.srcImage = From.handle();
	info.srcImageLayout = VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL;
	info.dstImage = To.handle();
	info.dstImageLayout = VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL;
	info.regionCount = static_cast<std::uint32_t>(regions.size());
	info.pRegions = regions.data();
	Commands.copy_image2(&info);
}

} // namespace

terrain_materials::~terrain_materials()
{
	destroy();
}

void terrain_materials::init(resources const &Resources, copy_draw Draw)
{
	m_resources = &Resources;
	m_draw = std::move(Draw);
}

void terrain_materials::InitEncoder(pipeline_library &Pipelines, shader_library &Shaders, VkDescriptorSetLayout const Passlayout)
{
	try
	{
		if (false == encoder.create(m_resources->gpu->handle(), Pipelines, Shaders.get("bc7_encode.comp"), Passlayout, {}, "terrain layers"))
		{
			ErrorLog("vulkan: no compute pipeline for the maps of the terrain, they aren't compressed");
		}
	}
	catch (gfx::shader_exception const &e)
	{
		ErrorLog(std::string("vulkan: invalid shader for the maps of the terrain, they aren't compressed: ") + e.what());
	}
}

void terrain_materials::destroy()
{
	if (m_resources == nullptr)
	{
		return;
	}
	auto const device{m_resources->gpu->handle()};
	for (auto &images : m_images)
	{
		for (auto *view : images.layers)
		{
			vkDestroyImageView(device, view, nullptr);
		}
		images = array_images{};
	}
	encoder.destroy(device);
	m_resources = nullptr;
}

bool terrain_materials::gpu_init()
{
	return (m_resources != nullptr) && bool(m_draw);
}

vulkan14_texture &terrain_materials::texture(texture_handle const Handle)
{
	return static_cast<vulkan14_texture &>(m_textures.texture(Handle));
}

std::shared_ptr<image> terrain_materials::make_image(VkFormat const Format, std::uint32_t const Width, std::uint32_t const Height, std::uint32_t const Mips, char const *Name) const
{
	image_desc desc;
	desc.format = Format;
	desc.extent = {Width, Height, 1};
	desc.mips = Mips;
	desc.usage = VK_IMAGE_USAGE_SAMPLED_BIT | VK_IMAGE_USAGE_TRANSFER_DST_BIT | VK_IMAGE_USAGE_TRANSFER_SRC_BIT;
	auto result{std::make_shared<image>()};
	if (false == result->create(*m_resources->memory, desc, Name, terrainMemoryUse))
	{
		ErrorLog(std::string("heightmap terrain: no gpu image for ") + Name);
		return nullptr;
	}
	return result;
}

void terrain_materials::upload(texture_handle const Texture, VkFormat const Format, std::uint32_t const Width, std::uint32_t const Height, std::span<std::byte const> const Data, bool const Mips, VkSampler const Sampler)
{
	auto &target{texture(Texture)};
	auto map{target.adopted()};
	auto const generate{Mips && m_resources->uploads->can_blit(Format)};
	if (auto const mips{generate ? mip_count(std::max(Width, Height)) : 1u}; (map == nullptr) || (map->desc().format != Format) || (map->desc().extent.width != Width) || (map->desc().extent.height != Height) || (map->desc().mips != mips))
	{
		map = make_image(Format, Width, Height, mips, target.name.c_str());
		if (map == nullptr)
		{
			return;
		}
	}
	// the frames sent before are done with the content the upload replaces before it's written (the barrier of the upload)
	if (m_resources->uploads->upload(map, Data.data(), Data.size(), {{0, {Width, Height, 1}}}, generate))
	{
		target.adopt(map, Sampler);
	}
}

void terrain_materials::gpu_white(texture_source &Texture)
{
	std::array<std::uint8_t, 4> const texel{255, 255, 255, 255};
	auto &target{static_cast<vulkan14_texture &>(Texture)};
	auto map{make_image(VK_FORMAT_R8G8B8A8_UNORM, 1, 1, 1, target.name.c_str())};
	if ((map != nullptr) && m_resources->uploads->upload(map, texel.data(), sizeof(texel), {{0, {1, 1, 1}}}, false))
	{
		target.adopt(map, m_resources->sampling->repeat_nearest, Texture.data_alphakept.value_or(false));
	}
}

void terrain_materials::gpu_storage(texture_array const &Array, int const Layers, bool const Fresh)
{
	auto const index{static_cast<std::size_t>(&Array - arrays().data())};
	auto &images{m_images[index]};
	// one made since the last frame has nothing of its own yet, only what it was to take over
	auto const previous{images.clear ? images.previous : images.map};
	let_go(images);
	auto desc{drawnDescription(Array.size, Array.srgb)};
	desc.layers = static_cast<std::uint32_t>(Layers);
	desc.view_type = VK_IMAGE_VIEW_TYPE_2D_ARRAY;
	auto &target{texture(Array.handle)};
	if (encoder && (index != normalMaps))
	{
		// the layers are drawn apart and copied here as blocks
		desc.format = (Array.srgb ? VK_FORMAT_BC7_SRGB_BLOCK : VK_FORMAT_BC7_UNORM_BLOCK);
		desc.usage &= ~VkImageUsageFlags{VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT};
	}
	if (false == makeDrawn(images, desc, target.name))
	{
		return;
	}
	// filled by the next frame, before anything reads it
	images.clear = true;
	images.previous = previous;
	target.adopt(images.map, m_resources->sampling->repeat_aniso);
}

bool terrain_materials::makeDrawn(array_images &Images, image_desc const &Desc, std::string const &Name) const
{
	auto map{std::make_shared<image>()};
	if (false == map->create(*m_resources->memory, Desc, Name, terrainMemoryUse))
	{
		ErrorLog("heightmap terrain: no gpu image for the layers of \"" + Name + "\"");
		return false;
	}
	Images.map = map;
	auto const device{m_resources->gpu->handle()};
	auto const views{(Desc.usage & VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT) != 0 ? Desc.layers : 0u};
	for (std::uint32_t layer = 0; layer < views; ++layer)
	{
		VkImageViewCreateInfo info{};
		info.sType = VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO;
		info.image = map->handle();
		info.viewType = VK_IMAGE_VIEW_TYPE_2D;
		info.format = Desc.format;
		info.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, layer, 1};
		VkImageView view{VK_NULL_HANDLE};
		if (vkCreateImageView(device, &info, nullptr, &view) != VK_SUCCESS)
		{
			ErrorLog("heightmap terrain: no view of a layer of \"" + Name + "\"");
			// the views made of the layers before it go with it
			for (auto const made : Images.layers)
			{
				vkDestroyImageView(device, made, nullptr);
			}
			Images.layers.clear();
			break;
		}
		Images.layers.push_back(view);
	}
	return true;
}

bool terrain_materials::prepareWorkshop(workshop &Workshop, texture_array const &Array) const
{
	if (Workshop.drawn.map != nullptr)
	{
		return true;
	}
	auto const desc{drawnDescription(Array.size, Array.srgb)};
	VkDeviceSize texels{0};
	placeLevels(desc, 1, texels);
	VkDeviceSize blocks{0};
	placeLevels(desc, blockSide, blocks);
	Workshop.texels = std::make_shared<buffer>();
	Workshop.blocks = std::make_shared<buffer>();
	if (Workshop.texels->create(*m_resources->memory, texels * texelBytes, VK_BUFFER_USAGE_STORAGE_BUFFER_BIT | VK_BUFFER_USAGE_TRANSFER_DST_BIT, memory_kind::device, "terrain layer texels") &&
	    Workshop.blocks->create(*m_resources->memory, blocks * blockBytes, VK_BUFFER_USAGE_STORAGE_BUFFER_BIT | VK_BUFFER_USAGE_TRANSFER_SRC_BIT, memory_kind::device, "terrain layer blocks") &&
	    makeDrawn(Workshop.drawn, desc, "terrain layer"))
	{
		return true;
	}
	Workshop = workshop{};
	return false;
}

void terrain_materials::encodeLayer(workshop const &Workshop, image &Map, std::uint32_t const Layer)
{
	auto &drawn{*Workshop.drawn.map};
	make_mipmaps(drawn);
	VkDeviceSize cells{0};
	auto const texels{placeLevels(drawn.desc(), 1, cells)};
	auto const blocks{placeLevels(drawn.desc(), blockSide, cells)};
	// the layer before this one may still be read from the buffers
	memory_barrier(m_commands, VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT | VK_PIPELINE_STAGE_2_COPY_BIT, VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT | VK_ACCESS_2_TRANSFER_WRITE_BIT, VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT | VK_PIPELINE_STAGE_2_COPY_BIT,
	               VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT | VK_ACCESS_2_TRANSFER_WRITE_BIT);
	transition(m_commands, drawn, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, VK_PIPELINE_STAGE_2_COPY_BIT, VK_ACCESS_2_TRANSFER_READ_BIT);
	auto const regions{levelCopies(texels, texelBytes, 0)};
	VkCopyImageToBufferInfo2 info{};
	info.sType = VK_STRUCTURE_TYPE_COPY_IMAGE_TO_BUFFER_INFO_2;
	info.srcImage = drawn.handle();
	info.srcImageLayout = VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL;
	info.dstBuffer = Workshop.texels->handle();
	info.regionCount = static_cast<std::uint32_t>(regions.size());
	info.pRegions = regions.data();
	m_commands->copy_image_to_buffer2(&info);
	memory_barrier(m_commands, VK_PIPELINE_STAGE_2_COPY_BIT, VK_ACCESS_2_TRANSFER_WRITE_BIT, VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT, VK_ACCESS_2_SHADER_STORAGE_READ_BIT);
	for (std::size_t level = 0; level < texels.size(); ++level)
	{
		auto const &[width, height, offset]{texels[level]};
		auto const groups = [](std::uint32_t const Size) {
			return (Size + blockSide * encoderGroup - 1) / (blockSide * encoderGroup);
		};
		glm::uvec4 const constants{width, height, static_cast<std::uint32_t>(offset), static_cast<std::uint32_t>(blocks[level].offset)};
		encoder.dispatch(m_commands, {buffer_descriptor(Workshop.texels->handle(), 0, VK_WHOLE_SIZE), buffer_descriptor(Workshop.blocks->handle(), 0, VK_WHOLE_SIZE)}, constants, groups(width), groups(height));
	}
	memory_barrier(m_commands, VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT, VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT, VK_PIPELINE_STAGE_2_COPY_BIT, VK_ACCESS_2_TRANSFER_READ_BIT);
	transition(m_commands, Map, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, VK_PIPELINE_STAGE_2_COPY_BIT, VK_ACCESS_2_TRANSFER_WRITE_BIT);
	copyBlocks(*m_commands, *Workshop.blocks, Map, levelCopies(blocks, blockBytes, Layer));
}

void terrain_materials::blankLayers(image const &Map, std::uint32_t const First) const
{
	VkDeviceSize cells{0};
	auto const levels{placeLevels(Map.desc(), blockSide, cells)};
	auto zeros{std::make_shared<buffer>()};
	if (false == zeros->create(*m_resources->memory, cells * blockBytes, VK_BUFFER_USAGE_TRANSFER_SRC_BIT | VK_BUFFER_USAGE_TRANSFER_DST_BIT, memory_kind::device, "terrain layer blocks"))
	{
		return;
	}
	// a block of zeros reads as black, and no such image can be cleared
	m_commands->fill_buffer(zeros->handle(), 0, VK_WHOLE_SIZE, 0);
	memory_barrier(m_commands, VK_PIPELINE_STAGE_2_ALL_TRANSFER_BIT, VK_ACCESS_2_TRANSFER_WRITE_BIT, VK_PIPELINE_STAGE_2_COPY_BIT, VK_ACCESS_2_TRANSFER_READ_BIT);
	std::vector<VkBufferImageCopy2> regions;
	for (auto layer = First; layer < Map.desc().layers; ++layer)
	{
		std::ranges::copy(levelCopies(levels, blockBytes, layer), std::back_inserter(regions));
	}
	copyBlocks(*m_commands, *zeros, Map, regions);
	m_resources->deletions->push(m_value, [zeros]() { /* the capture is held until the gpu is done with the copy */ });
}

void terrain_materials::let_go(array_images &Images) const
{
	if (Images.layers.empty() && (Images.map == nullptr))
	{
		return;
	}
	// the frames in flight may still read them
	m_resources->deletions->push(m_resources->uploads->current_value(), [device = m_resources->gpu->handle(), views = std::move(Images.layers), map = std::move(Images.map)]() {
		for (auto *view : views)
		{
			vkDestroyImageView(device, view, nullptr);
		}
	});
	Images = array_images{};
}

void terrain_materials::gpu_blank(slot const &Slot)
{
	std::array<std::uint8_t, 4> const blank{0, 0, 0, 0};
	for (auto const handle : Slot.weights)
	{
		upload(handle, VK_FORMAT_R8G8B8A8_UNORM, 1, 1, std::as_bytes(std::span{blank}), true, m_resources->sampling->clamp_linear);
	}
	std::array<float, max_layers * 2 * 4> const zeros{};
	upload(Slot.table, VK_FORMAT_R32G32B32A32_SFLOAT, static_cast<std::uint32_t>(max_layers), 2, std::as_bytes(std::span{zeros}), false, m_resources->sampling->clamp_nearest);
	// led between the samples, so the edges of the holes run smoothly across the cells
	std::uint8_t const none{0};
	upload(Slot.holes, VK_FORMAT_R8_UNORM, 1, 1, std::as_bytes(std::span{&none, 1}), false, m_resources->sampling->clamp_linear);
}

void terrain_materials::gpu_weights(texture_handle const Texture, int const Side, std::uint8_t const *Texels)
{
	auto const side{static_cast<std::uint32_t>(Side)};
	upload(Texture, VK_FORMAT_R8G8B8A8_UNORM, side, side, std::as_bytes(std::span{Texels, static_cast<std::size_t>(side) * side * 4}), true, m_resources->sampling->clamp_linear);
}

void terrain_materials::gpu_table(texture_handle const Texture, float const *Table, int const Width, int const Height)
{
	auto const width{static_cast<std::uint32_t>(Width)};
	auto const height{static_cast<std::uint32_t>(Height)};
	upload(Texture, VK_FORMAT_R32G32B32A32_SFLOAT, width, height, std::as_bytes(std::span{Table, static_cast<std::size_t>(width) * height * 4}), false, m_resources->sampling->clamp_nearest);
}

void terrain_materials::gpu_holes(texture_handle const Texture, int const Side, std::uint8_t const *Samples)
{
	auto const side{static_cast<std::uint32_t>(Side)};
	upload(Texture, VK_FORMAT_R8_UNORM, side, side, std::as_bytes(std::span{Samples, static_cast<std::size_t>(side) * side}), false, m_resources->sampling->clamp_linear);
}

void terrain_materials::begin_frame(command_stream *const Commands, std::uint64_t const Value)
{
	m_commands = Commands;
	m_value = Value;
	for (auto &images : m_images)
	{
		if ((false == images.clear) || (images.map == nullptr))
		{
			continue;
		}
		images.clear = false;
		transition(Commands, *images.map, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, VK_PIPELINE_STAGE_2_CLEAR_BIT | VK_PIPELINE_STAGE_2_COPY_BIT, VK_ACCESS_2_TRANSFER_WRITE_BIT);
		// the arrays only grow
		auto const kept{images.previous ? images.previous->desc().layers : 0u};
		if (images.previous)
		{
			copy_layers(*Commands, *images.previous, *images.map);
			m_resources->deletions->push(Value, [previous = std::move(images.previous)]() { /* the capture is held until the gpu is done with the copy */ });
			images.previous.reset();
		}
		// the layers not copied yet read black, as the storage of opengl starts out on most drivers
		if (isBlocks(images.map->desc().format))
		{
			blankLayers(*images.map, kept);
		}
		else
		{
			VkClearColorValue const zero{};
			VkImageSubresourceRange const range{VK_IMAGE_ASPECT_COLOR_BIT, 0, VK_REMAINING_MIP_LEVELS, kept, VK_REMAINING_ARRAY_LAYERS};
			Commands->clear_color_image(images.map->handle(), VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, &zero, 1, &range);
		}
		transition(Commands, *images.map, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL, VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT, VK_ACCESS_2_SHADER_SAMPLED_READ_BIT);
	}
}

void terrain_materials::gpu_begin_copies()
{
	for (auto &images : m_images)
	{
		images.drawn = false;
	}
}

void terrain_materials::gpu_copy(texture_array const &Array, int const Layer, texture_source *Source, std::array<float, 4> const &Default)
{
	auto const index{static_cast<std::size_t>(&Array - arrays().data())};
	auto &images{m_images[index]};
	if ((m_commands == nullptr) || (images.map == nullptr) || (static_cast<std::uint32_t>(Layer) >= images.map->desc().layers))
	{
		return;
	}
	if (isBlocks(images.map->desc().format))
	{
		if (auto &workshop{workshops[index]}; prepareWorkshop(workshop, Array) && (false == workshop.drawn.layers.empty()))
		{
			images.drawn = true;
			transition(m_commands, *workshop.drawn.map, VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL, VK_PIPELINE_STAGE_2_COLOR_ATTACHMENT_OUTPUT_BIT, VK_ACCESS_2_COLOR_ATTACHMENT_WRITE_BIT);
			drawLayer(workshop.drawn, 0, Source, Default);
			encodeLayer(workshop, *images.map, static_cast<std::uint32_t>(Layer));
		}
		return;
	}
	if (static_cast<std::size_t>(Layer) >= images.layers.size())
	{
		return;
	}
	if (false == images.drawn)
	{
		images.drawn = true;
		transition(m_commands, *images.map, VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL, VK_PIPELINE_STAGE_2_COLOR_ATTACHMENT_OUTPUT_BIT, VK_ACCESS_2_COLOR_ATTACHMENT_WRITE_BIT);
	}
	drawLayer(images, static_cast<std::size_t>(Layer), Source, Default);
}

void terrain_materials::drawLayer(array_images const &Images, std::size_t const Layer, texture_source const *Source, std::array<float, 4> const &Default) const
{
	auto const view{Images.layers[Layer]};
	auto const format{Images.map->desc().format};
	VkExtent2D const extent{Images.map->desc().extent.width, Images.map->desc().extent.height};
	if (Source != nullptr)
	{
		auto const *entry{m_resources->images->find(static_cast<vulkan14_texture const &>(*Source).get_id())};
		if (entry != nullptr)
		{
			m_draw(m_commands, view, format, extent, entry->target->view(), entry->sampler);
			return;
		}
	}
	// a map the layer doesn't have; one which failed reads as the texture 0 of opengl
	VkRenderingAttachmentInfo attachment{};
	attachment.sType = VK_STRUCTURE_TYPE_RENDERING_ATTACHMENT_INFO;
	attachment.imageView = view;
	attachment.imageLayout = VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL;
	attachment.loadOp = VK_ATTACHMENT_LOAD_OP_CLEAR;
	attachment.storeOp = VK_ATTACHMENT_STORE_OP_STORE;
	if (Source == nullptr)
	{
		std::ranges::copy(Default, attachment.clearValue.color.float32);
	}
	else
	{
		attachment.clearValue.color = VkClearColorValue{{0.f, 0.f, 0.f, 1.f}};
	}
	VkRenderingInfo rendering{};
	rendering.sType = VK_STRUCTURE_TYPE_RENDERING_INFO;
	rendering.renderArea = {{0, 0}, extent};
	rendering.layerCount = 1;
	rendering.colorAttachmentCount = 1;
	rendering.pColorAttachments = &attachment;
	m_commands->begin_rendering(&rendering);
	m_commands->end_rendering();
}

void terrain_materials::gpu_end_copies(bool const Copied)
{
	for (auto &images : m_images)
	{
		if ((false == images.drawn) || (images.map == nullptr))
		{
			continue;
		}
		images.drawn = false;
		// one of blocks got the mipmaps of its layers with them
		if (Copied && (false == isBlocks(images.map->desc().format)) && (images.map->desc().mips > 1) && m_resources->uploads->can_blit(images.map->desc().format))
		{
			make_mipmaps(*images.map);
		}
		else
		{
			transition(m_commands, *images.map, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL, VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT, VK_ACCESS_2_SHADER_SAMPLED_READ_BIT);
		}
	}
	// several MiB, needed again only with new layers
	for (auto &workshop : workshops)
	{
		if (workshop.drawn.map == nullptr)
		{
			continue;
		}
		m_resources->deletions->push(m_value, [device = m_resources->gpu->handle(), old = std::exchange(workshop, {})]() {
			for (auto *view : old.drawn.layers)
			{
				vkDestroyImageView(device, view, nullptr);
			}
		});
	}
}

// the other levels of every layer made by blits, each from the one before it (glGenerateMipmap of the opengl renderer)
void terrain_materials::make_mipmaps(image &Map)
{
	auto const commands{m_commands};
	auto const layers{Map.desc().layers};
	auto const mips{Map.desc().mips};
	auto const extent{Map.desc().extent};
	// the first level drawn, the others written by the blits
	transition_levels(commands, Map, layers, {0, 1, VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, VK_PIPELINE_STAGE_2_COLOR_ATTACHMENT_OUTPUT_BIT, VK_ACCESS_2_COLOR_ATTACHMENT_WRITE_BIT, VK_PIPELINE_STAGE_2_BLIT_BIT, VK_ACCESS_2_TRANSFER_READ_BIT});
	transition_levels(commands, Map, layers, {1, mips - 1, VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, VK_PIPELINE_STAGE_2_COLOR_ATTACHMENT_OUTPUT_BIT, VK_ACCESS_2_NONE, VK_PIPELINE_STAGE_2_BLIT_BIT, VK_ACCESS_2_TRANSFER_WRITE_BIT});
	for (std::uint32_t level = 1; level < mips; ++level)
	{
		if (level > 1)
		{
			transition_levels(commands, Map, layers, {level - 1, 1, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, VK_PIPELINE_STAGE_2_BLIT_BIT, VK_ACCESS_2_TRANSFER_WRITE_BIT, VK_PIPELINE_STAGE_2_BLIT_BIT, VK_ACCESS_2_TRANSFER_READ_BIT});
		}
		VkImageBlit2 blit{};
		blit.sType = VK_STRUCTURE_TYPE_IMAGE_BLIT_2;
		blit.srcSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, level - 1, 0, layers};
		blit.srcOffsets[1] = {static_cast<std::int32_t>(std::max(extent.width >> (level - 1), 1u)), static_cast<std::int32_t>(std::max(extent.height >> (level - 1), 1u)), 1};
		blit.dstSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, level, 0, layers};
		blit.dstOffsets[1] = {static_cast<std::int32_t>(std::max(extent.width >> level, 1u)), static_cast<std::int32_t>(std::max(extent.height >> level, 1u)), 1};
		VkBlitImageInfo2 info{};
		info.sType = VK_STRUCTURE_TYPE_BLIT_IMAGE_INFO_2;
		info.srcImage = Map.handle();
		info.srcImageLayout = VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL;
		info.dstImage = Map.handle();
		info.dstImageLayout = VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL;
		info.regionCount = 1;
		info.pRegions = &blit;
		info.filter = VK_FILTER_LINEAR;
		commands->blit_image2(&info);
	}
	transition_levels(commands, Map, layers, {0, mips - 1, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL, VK_PIPELINE_STAGE_2_BLIT_BIT, VK_ACCESS_2_NONE, VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT, VK_ACCESS_2_SHADER_SAMPLED_READ_BIT});
	transition_levels(commands, Map, layers, {mips - 1, 1, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL, VK_PIPELINE_STAGE_2_BLIT_BIT, VK_ACCESS_2_TRANSFER_WRITE_BIT, VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT, VK_ACCESS_2_SHADER_SAMPLED_READ_BIT});
	Map.state = image_state{VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL, VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT, VK_ACCESS_2_SHADER_SAMPLED_READ_BIT};
}

} // namespace vk14
