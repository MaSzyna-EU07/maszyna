/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "rendering/vulkan14/vulkan14texture.h"
#include "rendering/common/texturealpha.h"
#include "rendering/vulkan14/vulkan14commands.h"
#include "rendering/vulkan14/vulkan14device.h"
#include "rendering/vulkan14/vulkan14tasks.h"
#include "utilities/globalgraphics.h"
#include "utilities/Logs.h"

#include <algorithm>
#include <array>
#include <cstring>
#include <exception>
#include <format>
#include <memory>
#include <optional>
#include <span>
#include <string_view>

namespace vk14
{

namespace
{

// the use the memory of the images of the textures counts to: they are named after their files
constexpr std::string_view textureMemoryUse{"textures"};

// how long to wait before each new try of a texture there was no memory for, seconds. it's given up after the last one
constexpr std::array<int, 10> memoryRetryDelays{1, 2, 4, 8, 16, 32, 60, 60, 60, 60};

// the data a texture is made of, for the alpha test of the shadow maps
struct alpha_source
{
	std::uint8_t const *data{nullptr};
	VkDeviceSize size{0};
	// what the worker thread which read the data found (texture_source::data_alphakept)
	std::optional<bool> known;
	// the texels may be checked here: a background thread makes the texture. the thread of the renderer doesn't wait for that, the
	// texture keeps the test
	bool scan{false};
};

// whether the alpha test of the shadow maps keeps every texel of the data of the levels: the alpha the material reads is one, or
// that of each texel passes the test (the mipmaps the gpu makes of a single level only mix its texels)
bool texels_pass_alpha_test(texture_format const &Format, alpha_source const &Source)
{
	if ((Format.components.a == VK_COMPONENT_SWIZZLE_ONE) || Format.expand_rgb)
	{
		return true;
	}
	if (Format.components.a != VK_COMPONENT_SWIZZLE_IDENTITY)
	{
		return false;
	}
	if (Source.known.has_value())
	{
		return *Source.known;
	}
	if (false == Source.scan)
	{
		return false;
	}
	std::span const data{Source.data, static_cast<std::size_t>(Source.size)};
	using enum gfx::alpha_layout;
	switch (Format.format)
	{
	case VK_FORMAT_BC1_RGBA_SRGB_BLOCK:
	case VK_FORMAT_BC1_RGBA_UNORM_BLOCK:
		return gfx::texels_pass_alpha_test(gfx::alpha_layout::bc1, data);
	case VK_FORMAT_BC2_SRGB_BLOCK:
	case VK_FORMAT_BC2_UNORM_BLOCK:
		return gfx::texels_pass_alpha_test(gfx::alpha_layout::bc2, data);
	case VK_FORMAT_BC3_SRGB_BLOCK:
	case VK_FORMAT_BC3_UNORM_BLOCK:
		return gfx::texels_pass_alpha_test(gfx::alpha_layout::bc3, data);
	case VK_FORMAT_BC7_SRGB_BLOCK:
	case VK_FORMAT_BC7_UNORM_BLOCK:
		return gfx::texels_pass_alpha_test(gfx::alpha_layout::bc7, data);
	case VK_FORMAT_R8G8B8A8_SRGB:
	case VK_FORMAT_R8G8B8A8_UNORM:
	case VK_FORMAT_B8G8R8A8_SRGB:
	case VK_FORMAT_B8G8R8A8_UNORM:
		return gfx::texels_pass_alpha_test(gfx::alpha_layout::rgba8, data);
	default:
		return false;
	}
}

// a job of a texture given to the background threads: when it's let go of without having been run, the state of the texture goes back
// to the one given, so nothing waits for the job
struct job_ticket
{
	job_ticket(std::atomic<int> &State, int const Idle) : state{State}, idle{Idle} {}
	job_ticket(job_ticket const &) = delete;
	job_ticket &operator=(job_ticket const &) = delete;
	~job_ticket()
	{
		if (false == taken)
		{
			state = idle;
			state.notify_all();
		}
	}
	std::atomic<int> &state;
	int idle;
	std::atomic<bool> taken{false};
};

// the sampler of a texture of the scene by the traits of its file: s clamps u, t clamps v, each on its own (opengl_texture sets
// GL_TEXTURE_WRAP_S and GL_TEXTURE_WRAP_T apart). a forest wall with the t trait repeats along its length
VkSampler scene_sampler(samplers const &Samplers, std::string_view const Traits)
{
	auto const clamps{Traits.find('s') != std::string_view::npos};
	auto const clampt{Traits.find('t') != std::string_view::npos};
	if (clamps && clampt)
	{
		return Samplers.clamp_aniso;
	}
	if (clamps)
	{
		return Samplers.clamp_s_aniso;
	}
	if (clampt)
	{
		return Samplers.clamp_t_aniso;
	}
	return Samplers.repeat_aniso;
}

// the image of a texture. one to be filled by the host (HostCopy) which can't be made is tried again to be filled through a staging
// buffer, HostCopy cleared. only when that one can be made is it the host transfer the driver can't do, and the next images of the
// format are filled through staging buffers too; when it can't either, it's something else (the memory ran out) and the format keeps
// the host copy
bool createTextureImage(image &Target, allocator const &Memory, uploader &Uploads, image_desc &Desc, std::string const &Name, bool &HostCopy)
{
	if (Target.create(Memory, Desc, Name, textureMemoryUse))
	{
		return true;
	}
	if (false == HostCopy)
	{
		return false;
	}
	Desc.usage &= ~VkImageUsageFlags{VK_IMAGE_USAGE_HOST_TRANSFER_BIT};
	if (false == Target.create(Memory, Desc, Name, textureMemoryUse))
	{
		return false;
	}
	HostCopy = false;
	Uploads.RefuseHostCopy(Desc.format);
	return true;
}

// a barrier of levels of an image between two uses: the layouts, and the stages and accesses on both sides
struct level_barrier
{
	VkImageLayout from{VK_IMAGE_LAYOUT_UNDEFINED};
	VkImageLayout to{VK_IMAGE_LAYOUT_UNDEFINED};
	VkPipelineStageFlags2 srcStage{VK_PIPELINE_STAGE_2_NONE};
	VkAccessFlags2 srcAccess{VK_ACCESS_2_NONE};
	VkPipelineStageFlags2 dstStage{VK_PIPELINE_STAGE_2_NONE};
	VkAccessFlags2 dstAccess{VK_ACCESS_2_NONE};
};

// the levels of the data of a texture, the bytes they take and where they are read from: rgb texels made rgba into expanded
struct texel_levels
{
	std::vector<uploader::level> levels;
	std::vector<std::uint8_t> expanded;
	VkDeviceSize bytes{0};
	// rgb data shorter than its size needs
	bool cutShort{false};
};

// the levels of compressed data, each half the one before it, as many as the data holds: the bytes they take
VkDeviceSize compressed_levels(std::size_t const Bytes, unsigned int const Count, unsigned int Width, unsigned int Height, int const BlockBytes, std::vector<uploader::level> &Levels)
{
	VkDeviceSize offset{0};
	auto last{false};
	for (unsigned int level = 0; level < Count; ++level)
	{
		auto const levelsize{static_cast<VkDeviceSize>((std::max(Width, 4u) + 3) / 4) * ((std::max(Height, 4u) + 3) / 4) * BlockBytes};
		if (last || (offset + levelsize > Bytes))
		{
			break;
		}
		Levels.push_back({offset, {Width, Height, 1}});
		offset += levelsize;
		// the last level an image of the size has, whatever the count the file gives
		last = ((Width == 1) && (Height == 1));
		Width = std::max(Width / 2, 1u);
		Height = std::max(Height / 2, 1u);
	}
	return offset;
}

texel_levels levels_of(texture_format const &Format, std::vector<unsigned char> const &Data, unsigned int const Width, unsigned int const Height, unsigned int const Count)
{
	texel_levels result;
	result.bytes = static_cast<VkDeviceSize>(Width) * Height * 4;
	if (Format.compressed)
	{
		result.bytes = compressed_levels(Data.size(), Count, Width, Height, Format.block_bytes, result.levels);
		return result;
	}
	if (Format.expand_rgb)
	{
		auto const pixels{static_cast<std::size_t>(Width) * Height};
		if (Data.size() < pixels * 3)
		{
			// a file cut short: not read past what it holds
			result.cutShort = true;
			return result;
		}
		result.expanded.resize(pixels * 4);
		for (std::size_t i = 0; i < pixels; ++i)
		{
			result.expanded[i * 4 + 0] = Data[i * 3 + 0];
			result.expanded[i * 4 + 1] = Data[i * 3 + 1];
			result.expanded[i * 4 + 2] = Data[i * 3 + 2];
			result.expanded[i * 4 + 3] = 0xff;
		}
	}
	result.levels.push_back({0, {Width, Height, 1}});
	return result;
}

// the levels copied by the host straight to the layout the image is sampled in: no command buffer, nothing for the frames to wait for
bool copy_by_host(VkDevice const Device, image &Image, image_desc const &Desc, std::vector<uploader::level> const &Levels, std::uint8_t const *Source)
{
	VkHostImageLayoutTransitionInfo transition{};
	transition.sType = VK_STRUCTURE_TYPE_HOST_IMAGE_LAYOUT_TRANSITION_INFO;
	transition.image = Image.handle();
	transition.oldLayout = VK_IMAGE_LAYOUT_UNDEFINED;
	transition.newLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
	transition.subresourceRange = {Image.aspect(), 0, Desc.mips, 0, Desc.layers};
	std::vector<VkMemoryToImageCopy> regions(Levels.size());
	for (std::size_t i = 0; i < Levels.size(); ++i)
	{
		auto &region{regions[i]};
		region.sType = VK_STRUCTURE_TYPE_MEMORY_TO_IMAGE_COPY;
		region.pHostPointer = Source + Levels[i].offset;
		region.imageSubresource = {Image.aspect(), static_cast<std::uint32_t>(i), 0, Desc.layers};
		region.imageExtent = Levels[i].extent;
	}
	VkCopyMemoryToImageInfo copy{};
	copy.sType = VK_STRUCTURE_TYPE_COPY_MEMORY_TO_IMAGE_INFO;
	copy.dstImage = Image.handle();
	copy.dstImageLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
	copy.regionCount = static_cast<std::uint32_t>(regions.size());
	copy.pRegions = regions.data();
	if ((false == VK14_VERIFY(vkTransitionImageLayout(Device, 1, &transition))) || (false == VK14_VERIFY(vkCopyMemoryToImage(Device, &copy))))
	{
		return false;
	}
	Image.state = image_state{VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL, VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT, VK_ACCESS_2_SHADER_SAMPLED_READ_BIT};
	return true;
}

} // namespace

// uploader

void uploader::init(allocator const &Allocator, deletion_queue &Deletions, VkPhysicalDevice Physical)
{
	m_allocator = &Allocator;
	m_deletions = &Deletions;
	m_physical = Physical;
}

void uploader::reset()
{
	std::scoped_lock lock(m_mutex);
	m_allocator = nullptr;
	m_deletions = nullptr;
	m_physical = VK_NULL_HANDLE;
	m_commands = nullptr;
	m_value = 0;
	m_recorded = false;
	m_buffercopies = false;
	m_pending.clear();
	m_uploaded = 0;
	m_blittable.clear();
	m_hostcopy = false;
	m_hostcopyable.clear();
}

bool uploader::can_blit(VkFormat Format) const
{
	std::scoped_lock lock(m_mutex);
	if (auto const lookup{m_blittable.find(Format)}; lookup != m_blittable.end())
	{
		return lookup->second;
	}
	VkFormatProperties properties{};
	vkGetPhysicalDeviceFormatProperties(m_physical, Format, &properties);
	auto const needed{VK_FORMAT_FEATURE_BLIT_SRC_BIT | VK_FORMAT_FEATURE_BLIT_DST_BIT | VK_FORMAT_FEATURE_SAMPLED_IMAGE_FILTER_LINEAR_BIT};
	auto const result{(properties.optimalTilingFeatures & needed) == needed};
	m_blittable.emplace(Format, result);
	return result;
}

bool uploader::can_host_copy(VkFormat Format, VkExtent3D const &Extent, std::uint32_t const Mips) const
{
	if (false == m_hostcopy)
	{
		return false;
	}
	auto const limits{hostCopyLimits(Format)};
	return limits.usable && (Extent.width <= limits.maxExtent.width) && (Extent.height <= limits.maxExtent.height) && (Extent.depth <= limits.maxExtent.depth) &&
	       (Mips <= limits.maxMips);
}

void uploader::RefuseHostCopy(VkFormat Format)
{
	auto refused{false};
	{
		std::scoped_lock lock(m_mutex);
		auto &limits{m_hostcopyable[Format]};
		refused = limits.usable;
		limits.usable = false;
	}
	if (refused)
	{
		log_warning(std::format("the textures of format {} are filled through staging buffers: the driver can't make their images to be filled by the host, although it says it can (the error above, recovered from)", static_cast<int>(Format)));
	}
}

uploader::HostCopyLimits uploader::hostCopyLimits(VkFormat Format) const
{
	{
		std::scoped_lock lock(m_mutex);
		if (auto const lookup{m_hostcopyable.find(Format)}; lookup != m_hostcopyable.end())
		{
			return lookup->second;
		}
	}
	// asked outside of the lock (the allocator makes a trial image); two threads asking at once find the same, the first one kept
	auto const limits{probeHostCopy(Format)};
	std::scoped_lock lock(m_mutex);
	return m_hostcopyable.try_emplace(Format, limits).first->second;
}

uploader::HostCopyLimits uploader::probeHostCopy(VkFormat Format) const
{
	HostCopyLimits limits;
	if (m_allocator == nullptr)
	{
		return limits;
	}
	// the format filled by the host, and an image which can be is as fast for the gpu as one which can't
	VkFormatProperties3 properties3{};
	properties3.sType = VK_STRUCTURE_TYPE_FORMAT_PROPERTIES_3;
	VkFormatProperties2 properties{};
	properties.sType = VK_STRUCTURE_TYPE_FORMAT_PROPERTIES_2;
	properties.pNext = &properties3;
	vkGetPhysicalDeviceFormatProperties2(m_physical, Format, &properties);
	if ((properties3.optimalTilingFeatures & VK_FORMAT_FEATURE_2_HOST_IMAGE_TRANSFER_BIT) == 0)
	{
		return limits;
	}
	auto const usage{VK_IMAGE_USAGE_SAMPLED_BIT | VK_IMAGE_USAGE_TRANSFER_DST_BIT | VK_IMAGE_USAGE_HOST_TRANSFER_BIT};
	VkHostImageCopyDevicePerformanceQuery performance{};
	performance.sType = VK_STRUCTURE_TYPE_HOST_IMAGE_COPY_DEVICE_PERFORMANCE_QUERY;
	VkImageFormatProperties2 imageproperties{};
	imageproperties.sType = VK_STRUCTURE_TYPE_IMAGE_FORMAT_PROPERTIES_2;
	imageproperties.pNext = &performance;
	VkPhysicalDeviceImageFormatInfo2 formatinfo{};
	formatinfo.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_IMAGE_FORMAT_INFO_2;
	formatinfo.format = Format;
	formatinfo.type = VK_IMAGE_TYPE_2D;
	formatinfo.tiling = VK_IMAGE_TILING_OPTIMAL;
	formatinfo.usage = usage;
	if ((vkGetPhysicalDeviceImageFormatProperties2(m_physical, &formatinfo, &imageproperties) != VK_SUCCESS) || (performance.optimalDeviceAccess != VK_TRUE))
	{
		return limits;
	}
	auto const &formatlimits{imageproperties.imageFormatProperties};
	if ((formatlimits.maxExtent.width == 0) || (formatlimits.maxExtent.height == 0) || (formatlimits.maxMipLevels == 0))
	{
		return limits;
	}
	// the memory: the host transfer usage is among what decides the memory types an image can be in (its size and levels aren't), and
	// a driver can have none for it although the format allows the usage (a geforce gtx 1050 with the driver 582.28 did). the allocator
	// makes a trial image of the textures' kind and finds the memory it would go to
	VkImageCreateInfo imageinfo{};
	imageinfo.sType = VK_STRUCTURE_TYPE_IMAGE_CREATE_INFO;
	imageinfo.imageType = VK_IMAGE_TYPE_2D;
	imageinfo.format = Format;
	imageinfo.extent = {std::min(64u, formatlimits.maxExtent.width), std::min(64u, formatlimits.maxExtent.height), 1};
	imageinfo.mipLevels = 1;
	imageinfo.arrayLayers = 1;
	imageinfo.samples = VK_SAMPLE_COUNT_1_BIT;
	imageinfo.tiling = VK_IMAGE_TILING_OPTIMAL;
	imageinfo.usage = usage;
	imageinfo.sharingMode = m_allocator->sharing(false, imageinfo.queueFamilyIndexCount, imageinfo.pQueueFamilyIndices);
	imageinfo.initialLayout = VK_IMAGE_LAYOUT_UNDEFINED;
	VmaAllocationCreateInfo allocation{};
	allocation.usage = VMA_MEMORY_USAGE_AUTO_PREFER_DEVICE;
	std::uint32_t memorytype{0};
	if (auto const result{vmaFindMemoryTypeIndexForImageInfo(m_allocator->handle(), &imageinfo, &allocation, &memorytype)}; result != VK_SUCCESS)
	{
		log_info(std::format("the textures of format {} are filled through staging buffers: no memory for images filled by the host (vkresult {})", static_cast<int>(Format), static_cast<int>(result)));
		return limits;
	}
	VkMemoryPropertyFlags memoryflags{0};
	vmaGetMemoryTypeProperties(m_allocator->handle(), memorytype, &memoryflags);
	if ((memoryflags & VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT) == 0)
	{
		// in the memory of the host the gpu would read them slower than the copies of staging buffers
		log_info(std::format("the textures of format {} are filled through staging buffers: images filled by the host go to the memory of the host", static_cast<int>(Format)));
		return limits;
	}
	// without resizable bar the device memory the host sees is a window of a few hundred megabytes: the textures filled by the host
	// fill it, and the ones after them go to the memory of the host, where every frame reads them across the bus. a discrete card
	// goes to the staging buffers by the rule below anyway; this one keeps any other device with such a window (a virtual gpu)
	VkPhysicalDeviceMemoryProperties const *memory{nullptr};
	vmaGetMemoryProperties(m_allocator->handle(), &memory);
	auto const heap{memory->memoryHeaps[memory->memoryTypes[memorytype].heapIndex].size};
	if (auto const largest{std::ranges::max(std::span{memory->memoryHeaps, memory->memoryHeapCount}, {}, [](VkMemoryHeap const &Heap) { return ((Heap.flags & VK_MEMORY_HEAP_DEVICE_LOCAL_BIT) != 0) ? Heap.size : VkDeviceSize{0}; })};
	    (largest.flags & VK_MEMORY_HEAP_DEVICE_LOCAL_BIT) != 0 && (heap < largest.size / 2))
	{
		log_info(std::format("the textures of format {} are filled through staging buffers: images filled by the host go to a window of the device memory of {} MiB", static_cast<int>(Format), heap >> 20));
		return limits;
	}
	if ((memoryflags & VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT) != 0)
	{
		// on a graphics card of its own that is the part of its memory the host can write to (resizable bar): each new block of it the
		// allocator takes while the game runs held up the next present for 60-90 ms (a geforce rtx 5060 laptop gpu)
		VkPhysicalDeviceProperties physical{};
		vkGetPhysicalDeviceProperties(m_physical, &physical);
		if (physical.deviceType == VK_PHYSICAL_DEVICE_TYPE_DISCRETE_GPU)
		{
			log_info(std::format("the textures of format {} are filled through staging buffers: images filled by the host go to the memory of the graphics card the host can write to", static_cast<int>(Format)));
			return limits;
		}
	}
#ifdef __APPLE__
	// moltenvk copies the contents of mapped memory into the texture when an image is bound to it, with a row of the image's level
	// size over its height in texels, which is too short for the rows of blocks of a compressed format (the AGX driver asserts
	// bytes_per_row >= used_bytes_per_row for each level). The images of the host copy are in such memory
	log_info(std::format("the textures of format {} are filled through staging buffers: moltenvk reads the memory of images filled by the host with a row too short", static_cast<int>(Format)));
	return limits;
#endif
	log_info(std::format("the textures of format {} are filled by the host (memory type {})", static_cast<int>(Format), memorytype));
	limits.usable = true;
	limits.maxExtent = formatlimits.maxExtent;
	limits.maxMips = formatlimits.maxMipLevels;
	return limits;
}

void uploader::begin_frame(command_stream *Commands, std::uint64_t Value)
{
	std::scoped_lock lock(m_mutex);
	m_commands = Commands;
	m_value = Value;
	m_recorded = false;
	auto pending{std::move(m_pending)};
	m_pending.clear();
	for (auto &job : pending)
	{
		record(job);
	}
}

bool uploader::end_frame()
{
	std::scoped_lock lock(m_mutex);
	if (m_buffercopies && (m_commands != nullptr))
	{
		// the draws of the frame read what was copied
		VkMemoryBarrier2 barrier{};
		barrier.sType = VK_STRUCTURE_TYPE_MEMORY_BARRIER_2;
		barrier.srcStageMask = VK_PIPELINE_STAGE_2_COPY_BIT;
		barrier.srcAccessMask = VK_ACCESS_2_TRANSFER_WRITE_BIT;
		barrier.dstStageMask = VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT;
		barrier.dstAccessMask = VK_ACCESS_2_MEMORY_READ_BIT;
		VkDependencyInfo dependency{};
		dependency.sType = VK_STRUCTURE_TYPE_DEPENDENCY_INFO;
		dependency.memoryBarrierCount = 1;
		dependency.pMemoryBarriers = &barrier;
		m_commands->pipeline_barrier2(&dependency);
	}
	m_buffercopies = false;
	m_commands = nullptr;
	return m_recorded;
}

bool uploader::upload_buffer(std::shared_ptr<buffer> const &Target, void const *Data, VkDeviceSize Size, std::vector<std::pair<VkDeviceSize, VkDeviceSize>> const &Parts) // NOSONAR: bytes of any kind, copied as they are (memcpy) into the staging buffer
{
	if ((Target == nullptr) || (Size == 0))
	{
		return true;
	}
	job upload;
	upload.buffertarget = Target;
	upload.parts = Parts;
	if (upload.parts.empty())
	{
		upload.parts.emplace_back(0, Size);
	}
	upload.staging = std::make_shared<buffer>();
	if ((false == upload.staging->create(*m_allocator, Size, VK_BUFFER_USAGE_TRANSFER_SRC_BIT, memory_kind::upload, "upload staging")) || (upload.staging->mapped() == nullptr))
	{
		log_error("no staging buffer of " + memory_size_string(Size) + " for an upload");
		return false;
	}
	std::memcpy(upload.staging->mapped(), Data, static_cast<std::size_t>(Size));
	upload.staging->flush(0, Size);
	m_uploaded += Size;
	Target->CountUpload(Size);
	std::scoped_lock lock(m_mutex);
	if (m_commands != nullptr)
	{
		record(upload);
	}
	else
	{
		m_pending.emplace_back(std::move(upload));
	}
	return true;
}

bool uploader::upload(std::shared_ptr<image> const &Image, void const *Data, VkDeviceSize Size, std::vector<level> const &Levels, bool const Mipmaps) // NOSONAR: bytes of any kind, copied as they are (memcpy) into the staging buffer
{
	prepared upload;
	if (false == prepare(Image, Data, Size, Levels, Mipmaps, upload))
	{
		return false;
	}
	submit(std::move(upload));
	return true;
}

bool uploader::prepare(std::shared_ptr<image> const &Image, void const *Data, VkDeviceSize Size, std::vector<level> const &Levels, bool const Mipmaps, prepared &Upload, // NOSONAR: bytes of any kind, copied as they are (memcpy) into the staging buffer
                       std::shared_ptr<buffer> const &Staging)
{
	Upload.target = Image;
	Upload.levels = Levels;
	Upload.mipmaps = Mipmaps;
	Upload.staging = Staging;
	if ((Upload.staging == nullptr) || (Upload.staging->size() < Size))
	{
		Upload.staging = std::make_shared<buffer>();
		if ((false == Upload.staging->create(*m_allocator, Size, VK_BUFFER_USAGE_TRANSFER_SRC_BIT, memory_kind::upload, "upload staging")) || (Upload.staging->mapped() == nullptr))
		{
			log_error("no staging buffer of " + memory_size_string(Size) + " for an upload");
			auto const reason{Upload.staging->Result()};
			Upload = prepared{};
			// a buffer made but not mapped: no room for it in what the cpu sees
			Upload.result = (reason == VK_SUCCESS ? VK_ERROR_MEMORY_MAP_FAILED : reason);
			return false;
		}
	}
	std::memcpy(Upload.staging->mapped(), Data, static_cast<std::size_t>(Size));
	Upload.staging->flush(0, Size);
	m_uploaded += Size;
	if (Image != nullptr)
	{
		Image->CountUpload(Size);
	}
	return true;
}

void uploader::submit(prepared &&Upload)
{
	if ((Upload.target == nullptr) || (Upload.staging == nullptr))
	{
		return;
	}
	job upload;
	upload.target = std::move(Upload.target);
	upload.staging = std::move(Upload.staging);
	upload.levels = std::move(Upload.levels);
	upload.mipmaps = Upload.mipmaps;
	std::scoped_lock lock(m_mutex);
	if (m_commands != nullptr)
	{
		record(upload);
	}
	else
	{
		m_pending.emplace_back(std::move(upload));
	}
}

void uploader::record(job &Job)
{
	if (Job.buffertarget != nullptr)
	{
		if (false == m_buffercopies)
		{
			// the frames sent before may still read the buffers the copies write to
			VkMemoryBarrier2 barrier{};
			barrier.sType = VK_STRUCTURE_TYPE_MEMORY_BARRIER_2;
			barrier.srcStageMask = VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT;
			barrier.srcAccessMask = VK_ACCESS_2_NONE;
			barrier.dstStageMask = VK_PIPELINE_STAGE_2_COPY_BIT;
			barrier.dstAccessMask = VK_ACCESS_2_TRANSFER_WRITE_BIT;
			VkDependencyInfo dependency{};
			dependency.sType = VK_STRUCTURE_TYPE_DEPENDENCY_INFO;
			dependency.memoryBarrierCount = 1;
			dependency.pMemoryBarriers = &barrier;
			m_commands->pipeline_barrier2(&dependency);
			m_buffercopies = true;
		}
		std::vector<VkBufferCopy2> regions;
		VkDeviceSize source{0};
		for (auto const &[destination, length] : Job.parts)
		{
			VkBufferCopy2 region{};
			region.sType = VK_STRUCTURE_TYPE_BUFFER_COPY_2;
			region.srcOffset = source;
			region.dstOffset = destination;
			region.size = length;
			regions.push_back(region);
			source += length;
		}
		VkCopyBufferInfo2 copy{};
		copy.sType = VK_STRUCTURE_TYPE_COPY_BUFFER_INFO_2;
		copy.srcBuffer = Job.staging->handle();
		copy.dstBuffer = Job.buffertarget->handle();
		copy.regionCount = static_cast<std::uint32_t>(regions.size());
		copy.pRegions = regions.data();
		m_commands->copy_buffer2(&copy);
		m_recorded = true;
		m_deletions->push(m_value, [staging = Job.staging, target = Job.buffertarget]() { /* the captures are held until the gpu is done with the frames which used them */ });
		return;
	}
	auto &target{*Job.target};
	auto const commands{m_commands};
	auto const aspect{target.aspect()};
	auto const layers{target.desc().layers};
	auto const mips{target.desc().mips};

	transition(commands, target, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, VK_PIPELINE_STAGE_2_COPY_BIT | VK_PIPELINE_STAGE_2_BLIT_BIT, VK_ACCESS_2_TRANSFER_WRITE_BIT);

	std::vector<VkBufferImageCopy2> regions;
	for (std::size_t i = 0; i < Job.levels.size(); ++i)
	{
		VkBufferImageCopy2 region{};
		region.sType = VK_STRUCTURE_TYPE_BUFFER_IMAGE_COPY_2;
		region.bufferOffset = Job.levels[i].offset;
		region.imageSubresource = {aspect, static_cast<std::uint32_t>(i), 0, layers};
		region.imageExtent = Job.levels[i].extent;
		regions.push_back(region);
	}
	VkCopyBufferToImageInfo2 copy{};
	copy.sType = VK_STRUCTURE_TYPE_COPY_BUFFER_TO_IMAGE_INFO_2;
	copy.srcBuffer = Job.staging->handle();
	copy.dstImage = target.handle();
	copy.dstImageLayout = VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL;
	copy.regionCount = static_cast<std::uint32_t>(regions.size());
	copy.pRegions = regions.data();
	commands->copy_buffer_to_image2(&copy);

	if (auto const given{static_cast<std::uint32_t>(Job.levels.size())}; Job.mipmaps && (mips > given) && (given > 0))
	{
		// the other levels made by blits, each from the one before it
		auto barrier = [&target, commands, aspect, layers](std::uint32_t const Level, std::uint32_t const Count, level_barrier const &Step) {
			VkImageMemoryBarrier2 entry{};
			entry.sType = VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER_2;
			entry.srcStageMask = Step.srcStage;
			entry.srcAccessMask = Step.srcAccess;
			entry.dstStageMask = Step.dstStage;
			entry.dstAccessMask = Step.dstAccess;
			entry.oldLayout = Step.from;
			entry.newLayout = Step.to;
			entry.srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
			entry.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
			entry.image = target.handle();
			entry.subresourceRange = {aspect, Level, Count, 0, layers};
			VkDependencyInfo dependency{};
			dependency.sType = VK_STRUCTURE_TYPE_DEPENDENCY_INFO;
			dependency.imageMemoryBarrierCount = 1;
			dependency.pImageMemoryBarriers = &entry;
			commands->pipeline_barrier2(&dependency);
		};
		auto const extent{target.desc().extent};
		for (std::uint32_t level = given; level < mips; ++level)
		{
			barrier(level - 1, 1, {VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, VK_PIPELINE_STAGE_2_COPY_BIT | VK_PIPELINE_STAGE_2_BLIT_BIT, VK_ACCESS_2_TRANSFER_WRITE_BIT, VK_PIPELINE_STAGE_2_BLIT_BIT,
			                        VK_ACCESS_2_TRANSFER_READ_BIT});
			VkImageBlit2 blit{};
			blit.sType = VK_STRUCTURE_TYPE_IMAGE_BLIT_2;
			blit.srcSubresource = {aspect, level - 1, 0, layers};
			blit.srcOffsets[1] = {static_cast<std::int32_t>(std::max(extent.width >> (level - 1), 1u)), static_cast<std::int32_t>(std::max(extent.height >> (level - 1), 1u)), 1};
			blit.dstSubresource = {aspect, level, 0, layers};
			blit.dstOffsets[1] = {static_cast<std::int32_t>(std::max(extent.width >> level, 1u)), static_cast<std::int32_t>(std::max(extent.height >> level, 1u)), 1};
			VkBlitImageInfo2 info{};
			info.sType = VK_STRUCTURE_TYPE_BLIT_IMAGE_INFO_2;
			info.srcImage = target.handle();
			info.srcImageLayout = VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL;
			info.dstImage = target.handle();
			info.dstImageLayout = VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL;
			info.regionCount = 1;
			info.pRegions = &blit;
			info.filter = VK_FILTER_LINEAR;
			commands->blit_image2(&info);
		}
		barrier(0, mips - 1, {VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL, VK_PIPELINE_STAGE_2_BLIT_BIT, VK_ACCESS_2_NONE, VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT, VK_ACCESS_2_SHADER_SAMPLED_READ_BIT});
		barrier(mips - 1, 1, {VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL, VK_PIPELINE_STAGE_2_BLIT_BIT, VK_ACCESS_2_TRANSFER_WRITE_BIT, VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT,
		                      VK_ACCESS_2_SHADER_SAMPLED_READ_BIT});
		target.state = image_state{VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL, VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT, VK_ACCESS_2_SHADER_SAMPLED_READ_BIT};
	}
	else
	{
		transition(commands, target, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL, VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT, VK_ACCESS_2_SHADER_SAMPLED_READ_BIT);
	}
	m_recorded = true;
	// the staging buffer goes, and the image may, once the gpu is done with the frame
	m_deletions->push(m_value, [staging = Job.staging, image = Job.target]() { /* the captures are held until the gpu is done with the frames which used them */ });
}

// image table

std::uint64_t image_table::add(std::shared_ptr<image> const &Image, VkSampler Sampler)
{
	std::scoped_lock lock(m_mutex);
	std::uint64_t id;
	if (false == m_free.empty())
	{
		id = m_free.back();
		m_free.pop_back();
	}
	else
	{
		id = m_entries.size();
		m_entries.emplace_back();
	}
	m_entries[id] = entry{Image, Sampler};
	return id;
}

void image_table::replace(std::uint64_t Id, std::shared_ptr<image> const &Image, VkSampler Sampler)
{
	std::scoped_lock lock(m_mutex);
	if ((Id > 0) && (Id < m_entries.size()))
	{
		m_entries[Id] = entry{Image, Sampler};
	}
}

void image_table::remove(std::uint64_t Id, deletion_queue &Deletions, std::uint64_t Value)
{
	std::scoped_lock lock(m_mutex);
	if ((Id == 0) || (Id >= m_entries.size()) || (m_entries[Id].target == nullptr))
	{
		return;
	}
	Deletions.push(Value, [image = std::move(m_entries[Id].target)]() { /* the captures are held until the gpu is done with the frames which used them */ });
	m_entries[Id] = entry{};
	m_free.push_back(Id);
}

image_table::entry const *image_table::find(std::uint64_t Id) const
{
	std::scoped_lock lock(m_mutex);
	if ((Id == 0) || (Id >= m_entries.size()) || (m_entries[Id].target == nullptr))
	{
		return nullptr;
	}
	return &m_entries[Id];
}

void image_table::clear()
{
	std::scoped_lock lock(m_mutex);
	m_entries.assign(1, entry{});
	m_free.clear();
}

// formats

namespace
{

// the compressed formats only the ktx2 files give, which hold no alpha: it reads 1 as it does in opengl, so the alpha test of the
// shadow maps keeps every texel. bc4, bc5 and bc6h have no srgb variants, their values are taken as they are (as in the opengl
// renderer). nothing for the other formats
// the format of 8 bit rgba (or rgb, made rgba) and bgra texels
VkFormat rgba8_format(bool const Bgra, bool const Srgb)
{
	if (Bgra)
	{
		return (Srgb ? VK_FORMAT_B8G8R8A8_SRGB : VK_FORMAT_B8G8R8A8_UNORM);
	}
	return (Srgb ? VK_FORMAT_R8G8B8A8_SRGB : VK_FORMAT_R8G8B8A8_UNORM);
}

std::optional<texture_format> alphaless_format_of(GLint const Format, bool const Srgb)
{
	texture_format result;
	result.compressed = true;
	result.components.a = VK_COMPONENT_SWIZZLE_ONE;
	switch (Format)
	{
	case GL_COMPRESSED_SRGB_S3TC_DXT1_EXT:
	case GL_COMPRESSED_RGB_S3TC_DXT1_EXT:
		result.format = ((Srgb || (Format == GL_COMPRESSED_SRGB_S3TC_DXT1_EXT)) ? VK_FORMAT_BC1_RGB_SRGB_BLOCK : VK_FORMAT_BC1_RGB_UNORM_BLOCK);
		result.block_bytes = 8;
		return result;
	case GL_COMPRESSED_RED_RGTC1:
	case GL_COMPRESSED_SIGNED_RED_RGTC1:
		result.format = (Format == GL_COMPRESSED_RED_RGTC1 ? VK_FORMAT_BC4_UNORM_BLOCK : VK_FORMAT_BC4_SNORM_BLOCK);
		result.block_bytes = 8;
		return result;
	case GL_COMPRESSED_RG_RGTC2:
	case GL_COMPRESSED_SIGNED_RG_RGTC2:
		result.format = (Format == GL_COMPRESSED_RG_RGTC2 ? VK_FORMAT_BC5_UNORM_BLOCK : VK_FORMAT_BC5_SNORM_BLOCK);
		result.block_bytes = 16;
		return result;
	case GL_COMPRESSED_RGB_BPTC_UNSIGNED_FLOAT:
	case GL_COMPRESSED_RGB_BPTC_SIGNED_FLOAT:
		result.format = (Format == GL_COMPRESSED_RGB_BPTC_UNSIGNED_FLOAT ? VK_FORMAT_BC6H_UFLOAT_BLOCK : VK_FORMAT_BC6H_SFLOAT_BLOCK);
		result.block_bytes = 16;
		return result;
	default:
		return std::nullopt;
	}
}

} // namespace

texture_format texture_format_of(GLint Format, GLint Hint)
{
	// (etc2 of the ktx files isn't mapped: the desktop gpus don't sample it, and the feature isn't enabled on the device; the
	// opengl driver decodes it. the bc formats of the ktx2 files are: all of them are part of textureCompressionBC)
	// the material wants srgb colours (the default), or values: the compressed formats keep their alpha either way, as in the
	// opengl renderer (opengl_texture::mapping)
	auto const srgb{(Hint == 0) || (Hint == GL_SRGB_ALPHA) || (Hint == GL_SRGB)};
	texture_format result;
	switch (Format)
	{
	case GL_COMPRESSED_SRGB_ALPHA_S3TC_DXT1_EXT:
	case GL_COMPRESSED_RGBA_S3TC_DXT1_EXT:
		result.format = ((srgb || (Format == GL_COMPRESSED_SRGB_ALPHA_S3TC_DXT1_EXT)) ? VK_FORMAT_BC1_RGBA_SRGB_BLOCK : VK_FORMAT_BC1_RGBA_UNORM_BLOCK);
		result.compressed = true;
		result.block_bytes = 8;
		return result;
	case GL_COMPRESSED_SRGB_ALPHA_S3TC_DXT3_EXT:
	case GL_COMPRESSED_RGBA_S3TC_DXT3_EXT:
		result.format = ((srgb || (Format == GL_COMPRESSED_SRGB_ALPHA_S3TC_DXT3_EXT)) ? VK_FORMAT_BC2_SRGB_BLOCK : VK_FORMAT_BC2_UNORM_BLOCK);
		result.compressed = true;
		result.block_bytes = 16;
		return result;
	case GL_COMPRESSED_SRGB_ALPHA_S3TC_DXT5_EXT:
	case GL_COMPRESSED_RGBA_S3TC_DXT5_EXT:
		result.format = ((srgb || (Format == GL_COMPRESSED_SRGB_ALPHA_S3TC_DXT5_EXT)) ? VK_FORMAT_BC3_SRGB_BLOCK : VK_FORMAT_BC3_UNORM_BLOCK);
		result.compressed = true;
		result.block_bytes = 16;
		return result;
	case GL_COMPRESSED_SRGB_ALPHA_BPTC_UNORM:
	case GL_COMPRESSED_RGBA_BPTC_UNORM:
		// bc7 dds files, sampled as they are: part of textureCompressionBC, which the device requires
		result.format = ((srgb || (Format == GL_COMPRESSED_SRGB_ALPHA_BPTC_UNORM)) ? VK_FORMAT_BC7_SRGB_BLOCK : VK_FORMAT_BC7_UNORM_BLOCK);
		result.compressed = true;
		result.block_bytes = 16;
		return result;
	default:
		break;
	}
	if (auto const alphaless{alphaless_format_of(Format, srgb)}; alphaless.has_value())
	{
		return *alphaless;
	}
	switch (Format)
	{
	case GL_RGBA:
	case GL_BGRA:
	case GL_RGB:
		result.format = rgba8_format(Format == GL_BGRA, srgb);
		// rgb texels aren't sampled by every gpu, they are made rgba
		result.expand_rgb = (Format == GL_RGB);
		break;
	default:
		return result;
	}
	// what the material takes of the colour, as the internal formats of opengl give it (GL_SRGB8, GL_RG8, GL_R8: the missing
	// channels read 0, the alpha 1)
	switch (Hint)
	{
	case GL_SRGB:
	case GL_RGB:
		result.components.a = VK_COMPONENT_SWIZZLE_ONE;
		break;
	case GL_RG:
		result.components.b = VK_COMPONENT_SWIZZLE_ZERO;
		result.components.a = VK_COMPONENT_SWIZZLE_ONE;
		break;
	case GL_RED:
		result.components.g = VK_COMPONENT_SWIZZLE_ZERO;
		result.components.b = VK_COMPONENT_SWIZZLE_ZERO;
		result.components.a = VK_COMPONENT_SWIZZLE_ONE;
		break;
	default:
		break;
	}
	return result;
}

void RelieveMemory(texture_bank &Textures, resources const &Resources)
{
	auto &pending{*Resources.pending};
	auto const missing{pending.missingBytes.exchange(0)};
	// something isn't there for want of memory: what was drawn a few seconds ago goes too
	std::chrono::seconds const idle{missing > 0 ? 3 : 10};
	auto const now{std::chrono::steady_clock::now()};
	auto const relieved{Textures.release_longest_unused(pending.relief.Wanted(Resources.memory->LargestHeap(), missing, now), idle)};
	pending.relief.Released(relieved.bytes, now);
	if ((relieved.count > 0) && (pending.relievedCount == 0))
	{
		log_info(std::format("the device memory runs short: {} textures unused the longest let go of ({}), told once", relieved.count, memory_size_string(relieved.bytes)));
	}
	pending.relievedCount += relieved.count;
}

// texture

vulkan14_texture::~vulkan14_texture()
{
	// a background thread making the texture is done with it first
	wait_job();
	if (m_resources.pending != nullptr)
	{
		std::scoped_lock lock(m_resources.pending->mutex);
		for (auto *list : {&m_resources.pending->textures, &m_resources.pending->made})
		{
			std::erase(*list, this);
		}
	}
}

void vulkan14_texture::wait_job() const
{
	for (auto state{m_job.load()}; (state == job_running) || (state == job_making); state = m_job.load())
	{
		m_job.wait(state);
	}
}

bool vulkan14_texture::claim()
{
	auto const renderer{std::this_thread::get_id() == m_resources.thread};
	while (true)
	{
		auto state{m_job.load()};
		if (state == job_done)
		{
			if (false == renderer)
			{
				// what a background thread made is taken over by the thread of the renderer
				return false;
			}
			// the draw waits for the texture: whatever the copies of the frame come to
			publish(true);
			continue;
		}
		if (state != job_none)
		{
			// made by another thread at the moment (a background thread, or the walk of a pass on another thread)
			m_job.wait(state);
			continue;
		}
		if (m_job.compare_exchange_weak(state, job_making))
		{
			return true;
		}
	}
}

bool vulkan14_texture::create(bool const Static)
{
	if (Static)
	{
		// whoever makes it, before or after this
		is_static = true;
	}
	if (m_made)
	{
		return true;
	}
	if ((type == "make:") && (std::this_thread::get_id() != m_resources.thread))
	{
		// the request of the generated content goes from the thread of the renderer
		return false;
	}
	if (waitsForMemory())
	{
		return false;
	}
	if (false == claim())
	{
		return false;
	}
	auto const result{make(false)};
	auto ready{true};
	using enum make_result;
	switch (result)
	{
	case none:
		ready = false;
		break;
	case done:
		break;
	case failed:
		is_ready = true;
		break;
	case made:
		if (type == "make:")
		{
			// for generated textures send a request to have the actual content of the texture generated
			make_request();
		}
		is_ready = true;
		break;
	}
	setJob(job_none);
	return ready;
}

bool vulkan14_texture::request_background(bool const Draw)
{
	if (m_made)
	{
		return true;
	}
	auto state{m_job.load()};
	if ((state == job_done) && (std::this_thread::get_id() == m_resources.thread))
	{
		// made meanwhile by a background thread
		publish();
		if (m_made)
		{
			return true;
		}
		state = m_job.load();
	}
	if (state != job_none)
	{
		// being made, or made and waiting for the thread of the renderer
		if (Draw && (m_resources.pending != nullptr))
		{
			++m_resources.pending->late_count;
		}
		return false;
	}
	if (waitsForMemory())
	{
		return false;
	}
	if ((m_resources.background == nullptr) || (false == m_resources.background->running()) || (m_resources.pending == nullptr))
	{
		return create();
	}
	// asked for by one of the threads walking the passes at a time
	if (false == m_job.compare_exchange_strong(state, job_running))
	{
		if (Draw)
		{
			++m_resources.pending->late_count;
		}
		return false;
	}
	if (Draw)
	{
		++m_resources.pending->late_count;
	}
	if (CompressesTga() && (request != nullptr))
	{
		// the workers of the texture loader read the data (decode, scale down and compress a tga file) meanwhile, many at a time: the
		// background threads, which are few, only wait for it
		prefetch();
	}
	// the texture outlives the job: its destruction waits for it (the background threads are stopped before the bank goes, too). a job
	// the threads let go of without running it (they were stopped with it in their queue) leaves the texture as it was before it
	auto const ticket{std::make_shared<job_ticket>(m_job, job_none)};
	m_resources.background->add([this, ticket]() {
		ticket->taken = true;
		make_job();
	});
	return false;
}

void vulkan14_texture::make_job()
{
	auto result{make_result::failed};
	try
	{
		result = make(true);
	}
	catch (std::exception const &Error) // NOSONAR: whatever stops the making, the job ends, or the frames would wait for it for ever
	{
		// counted as made, without an image: nothing waits for a job which never ends
		log_error("the texture " + name + " couldn't be made: " + Error.what());
		m_madeimage.reset();
		m_madeupload = uploader::prepared{};
		m_madestaged = false;
		on_failed();
	}
	m_madefailed = (result == make_result::failed);
	m_madeempty = (result == make_result::none);
	std::scoped_lock lock(m_resources.pending->mutex);
	setJob(job_done);
	m_resources.pending->made.push_back(this);
}

void vulkan14_texture::publish(bool const Force)
{
	if (int expected{job_done}; false == m_job.compare_exchange_strong(expected, job_making))
	{
		return;
	}
	if ((false == Force) && (m_madeimage != nullptr) && m_madestaged && (m_resources.pending != nullptr))
	{
		// the copy of the staging buffer goes with the uploads of a frame; the first of a frame whatever its size
		auto &budget{m_resources.pending->upload_budget};
		if (budget <= 0)
		{
			setJob(job_done);
			return;
		}
		budget -= static_cast<std::int64_t>(m_madeupload.staging ? m_madeupload.staging->size() : 0);
	}
	if (m_madeimage != nullptr)
	{
		if (m_madestaged)
		{
			m_resources.uploads->submit(std::move(m_madeupload));
		}
		if (m_replacing)
		{
			// under the same id: what is to be drawn holds it
			m_resources.deletions->push(m_resources.uploads->current_value(), [old = m_image]() { /* the captures are held until the gpu is done with the frames which used them */ });
			m_resources.images->replace(m_id, m_madeimage, m_madesampler);
			m_image = std::move(m_madeimage);
		}
		else
		{
			m_image = std::move(m_madeimage);
			m_id = m_resources.images->add(m_image, m_madesampler);
		}
		m_made = true;
		if (type == "make:")
		{
			make_request();
		}
		is_ready = true;
		++m_resources.pending->made_count;
	}
	else if (m_madefailed)
	{
		// counted as made, without an image (on_failed())
		is_ready = true;
	}
	// otherwise there was no data yet: asked for again by the next draw
	m_madeimage.reset();
	m_madeupload = uploader::prepared{};
	m_madestaged = false;
	m_madefailed = false;
	m_madeempty = false;
	m_replacing = false;
	setJob(job_none);
}

vulkan14_texture::make_result vulkan14_texture::make(bool const Background)
{
	if ((data_state == resource_state::none) && (true == reload_on_use))
	{
		// the data was dropped along with the gpu image when the texture was far away
		reload_on_use = false;
		load();
	}
	if ((data_state == resource_state::loading) && (request != nullptr))
	{
		complete_data(Background);
	}
	if (m_made && (false == m_replacing))
	{
		// made before, or failed while the data was read (on_failed() of a texture without an id leaves the table alone)
		return make_result::done;
	}
	if (data_state != resource_state::good)
	{
		// don't bother until we have useful texture data
		return make_result::none;
	}

	auto const format{texture_format_of(data_format, components_hint != 0 ? components_hint : GL_SRGB_ALPHA)};
	VkFormatProperties properties{};
	if (format.format != VK_FORMAT_UNDEFINED)
	{
		vkGetPhysicalDeviceFormatProperties(m_resources.gpu->physical(), format.format, &properties);
	}
	if ((format.format == VK_FORMAT_UNDEFINED) || ((properties.optimalTilingFeatures & VK_FORMAT_FEATURE_SAMPLED_IMAGE_BIT) == 0))
	{
		ErrorLog("Bad texture: the format of \"" + name + "\" can't be sampled by the gpu", logtype::texture);
		on_failed();
		return make_result::failed;
	}
	return make_image(format, Background);
}

vulkan14_texture::make_result vulkan14_texture::make_image(texture_format const &format, bool const Background)
{
	auto const failed = [this]() {
		on_failed();
		return make_result::failed;
	};
	auto const texels{levels_of(format, data, data_width, data_height, data_mapcount)};
	if (texels.cutShort)
	{
		ErrorLog("Bad texture: \"" + name + "\" holds less data than its size needs", logtype::texture);
		return failed();
	}
	auto const &levels{texels.levels};
	auto const uploadSize{texels.bytes};
	std::uint8_t const *source{texels.expanded.empty() ? data.data() : texels.expanded.data()};
	if (auto const available{texels.expanded.empty() ? data.size() : texels.expanded.size()}; levels.empty() || (uploadSize > available) || (data_width == 0) || (data_height == 0))
	{
		ErrorLog("Bad texture: \"" + name + "\" holds less data than its size needs", logtype::texture);
		return failed();
	}

	// published by m_made (made now, or by publish() of the thread of the renderer)
	m_passesalphatest = texels_pass_alpha_test(format, alpha_source{source, uploadSize, data_alphakept, Background});

	// a single level is made into the whole chain on the gpu, as glGenerateMipmap() does for the opengl renderer
	auto const generate{(levels.size() == 1) && (false == format.compressed) && m_resources.uploads->can_blit(format.format)};
	// the levels the file gives are filled by the host where it can, by a background thread (what the gpu makes goes through the
	// commands of a frame)
	image_desc desc;
	desc.format = format.format;
	desc.extent = {data_width, data_height, 1};
	desc.mips = (generate ? static_cast<std::uint32_t>(std::floor(std::log2(std::max(data_width, data_height)))) + 1 : static_cast<std::uint32_t>(levels.size()));
	auto hostcopy{Background && (false == generate) && m_resources.uploads->can_host_copy(format.format, desc.extent, desc.mips)};
	desc.usage = VK_IMAGE_USAGE_SAMPLED_BIT | VK_IMAGE_USAGE_TRANSFER_DST_BIT | (generate ? VK_IMAGE_USAGE_TRANSFER_SRC_BIT : 0) | (hostcopy ? VK_IMAGE_USAGE_HOST_TRANSFER_BIT : 0);
	desc.components = format.components;
	auto image{std::make_shared<vk14::image>()};
	if (false == createTextureImage(*image, *m_resources.memory, *m_resources.uploads, desc, name, hostcopy))
	{
		return refused(image->Result(), uploadSize);
	}
	auto staged{false};
	if (hostcopy)
	{
		if (false == copy_by_host(m_resources.gpu->handle(), *image, desc, levels, source))
		{
			ErrorLog("Bad texture: \"" + name + "\" couldn't be copied to its gpu image", logtype::texture);
			return failed();
		}
	}
	else if (Background)
	{
		// the staging buffer filled here, the copies recorded by the thread of the renderer
		if (false == m_resources.uploads->prepare(image, source, uploadSize, levels, generate, m_madeupload))
		{
			return refused(m_madeupload.result, uploadSize);
		}
		staged = true;
	}
	else
	{
		uploader::prepared upload;
		if (false == m_resources.uploads->prepare(image, source, uploadSize, levels, generate, upload))
		{
			// never filled, so never sampled
			return refused(upload.result, uploadSize);
		}
		m_resources.uploads->submit(std::move(upload));
	}
	memoryFailures = 0;
	memoryRetry = 0;

	// the traits of the file: clamped along s, along t or both, each axis on its own as in the opengl renderer
	auto const sampler{scene_sampler(*m_resources.sampling, traits)};
	if (Background)
	{
		// the thread of the renderer puts it in the table (publish())
		m_madeimage = image;
		m_madesampler = sampler;
		m_madestaged = staged;
	}
	else
	{
		m_image = image;
		m_id = m_resources.images->add(image, sampler);
		m_made = true;
	}

	if (true == streamed())
	{
		// read from the file again when it's needed after a release
		data = std::vector<unsigned char>();
		data_state = resource_state::none;
	}
	return make_result::made;
}

vulkan14_texture::make_result vulkan14_texture::refused(VkResult const Reason, VkDeviceSize const Bytes)
{
	if ((Reason == VK_ERROR_OUT_OF_DEVICE_MEMORY) || (Reason == VK_ERROR_OUT_OF_HOST_MEMORY) || (Reason == VK_ERROR_MEMORY_MAP_FAILED))
	{
		return outOfMemory(Bytes);
	}
	ErrorLog(std::format("Bad texture: no gpu image for \"{}\" ({})", name, result_string(Reason)), logtype::texture);
	on_failed();
	memoryFailures = 0;
	memoryRetry = 0;
	return make_result::failed;
}

vulkan14_texture::make_result vulkan14_texture::outOfMemory(VkDeviceSize const Bytes)
{
	// the next RelieveMemory() makes room for it
	m_resources.pending->missingBytes += Bytes;
	if (memoryFailures >= memoryRetryDelays.size())
	{
		ErrorLog("Bad texture: no gpu image for \"" + name + "\"", logtype::texture);
		on_failed();
		memoryFailures = 0;
		memoryRetry = 0;
		return make_result::failed;
	}
	if (memoryFailures == 0)
	{
		log_warning("no memory for the texture \"" + name + "\" (" + memory_size_string(Bytes) + "), trying again in a while");
	}
	auto const due{std::chrono::steady_clock::now() + std::chrono::seconds{memoryRetryDelays[memoryFailures]}};
	++memoryFailures;
	memoryRetry = due.time_since_epoch().count();
	return make_result::none;
}

bool vulkan14_texture::waitsForMemory() const
{
	auto const due{memoryRetry.load()};
	return (due != 0) && (std::chrono::steady_clock::now().time_since_epoch().count() < due);
}

bool vulkan14_texture::CompressesTga() const
{
	return Global.compress_tex;
}

bool vulkan14_texture::TakeDds()
{
	if ((false == m_made) || (type == ".dds"))
	{
		return true;
	}
	if ((m_resources.background == nullptr) || (false == m_resources.background->running()) || (m_resources.pending == nullptr))
	{
		// made by the next draw, which waits for it
		release();
		if (false == m_made)
		{
			describe_dds();
		}
		return true;
	}
	if (false == beginReplacing())
	{
		return false;
	}
	describe_dds();
	makeReplacement();
	return true;
}

bool vulkan14_texture::ChangeLevels(int const Levels)
{
	if ((false == m_made) || (m_id == 0) || (m_resources.background == nullptr) || (false == m_resources.background->running()) || (m_resources.pending == nullptr))
	{
		return false;
	}
	if (false == beginReplacing())
	{
		return false;
	}
	leftout = Levels;
	describe_again();
	makeReplacement();
	return true;
}

bool vulkan14_texture::beginReplacing()
{
	if (int expected{job_none}; false == m_job.compare_exchange_strong(expected, job_running))
	{
		return false;
	}
	m_replacing = true;
	return true;
}

void vulkan14_texture::makeReplacement()
{
	auto const ticket{std::make_shared<job_ticket>(m_job, job_none)};
	m_resources.background->add([this, ticket]() {
		ticket->taken = true;
		make_job();
	});
}

void vulkan14_texture::release()
{
	if (false == m_made)
	{
		return;
	}
	if (kept())
	{
		return;
	}
	if (true == read_again())
	{
		// no copy of the data is kept, it's read from the file again when the texture is needed (prefetch(), create())
		data = std::vector<unsigned char>();
		data_state = resource_state::none;
		reload_on_use = true;
	}
	else if (data_state != resource_state::good)
	{
		if (type == "make:")
		{
			// auto generated textures only store a stub
			make_stub();
		}
		else if (type != "internalsrc:")
		{
			// the data went after the upload: read from the file again
			reload_on_use = true;
		}
	}
	m_resources.images->remove(m_id, *m_resources.deletions, m_resources.uploads->current_value());
	m_image.reset();
	m_staging.reset();
	m_id = 0;
	m_made = false;
	m_passesalphatest = false;
	is_ready = false;
}

void vulkan14_texture::destroy()
{
	wait_job();
	if (m_job == job_done)
	{
		// made and not taken over: what was made goes now
		if (m_resources.pending != nullptr)
		{
			std::scoped_lock lock(m_resources.pending->mutex);
			auto &list{m_resources.pending->made};
			std::erase(list, this);
		}
		m_madeimage.reset();
		m_madeupload = uploader::prepared{};
		setJob(job_none);
	}
	if (m_id != 0)
	{
		m_resources.images->remove(m_id, *m_resources.deletions, m_resources.uploads->current_value());
	}
	m_image.reset();
	m_staging.reset();
	m_id = 0;
	m_made = false;
	m_passesalphatest = false;
}

void vulkan14_texture::on_failed()
{
	if (m_replacing)
	{
		// the image it has stays
		return;
	}
	// the texture counts as made, without an image (the id 0), as with the opengl renderer
	if (m_id != 0)
	{
		m_resources.images->remove(m_id, *m_resources.deletions, m_resources.uploads->current_value());
	}
	m_image.reset();
	m_id = 0;
	m_passesalphatest = false;
	m_made = true;
}

void vulkan14_texture::update_from_memory(size_t width, size_t height, const uint8_t *raw)
{
	if (std::this_thread::get_id() != m_resources.thread)
	{
		// the renderer takes it over in its frame (apply_pending())
		std::scoped_lock lock(m_pendingmutex);
		m_pending.assign(raw, raw + width * height * 4);
		m_pendingwidth = width;
		m_pendingheight = height;
		if (m_resources.pending != nullptr)
		{
			std::scoped_lock listlock(m_resources.pending->mutex);
			auto &list{m_resources.pending->textures};
			if (std::ranges::find(list, this) == list.end())
			{
				list.push_back(this);
			}
		}
		return;
	}
	upload_rgba(raw, width, height);
}

void vulkan14_texture::apply_pending()
{
	std::vector<std::uint8_t> pending;
	std::size_t width{0};
	std::size_t height{0};
	{
		std::scoped_lock lock(m_pendingmutex);
		pending.swap(m_pending);
		width = m_pendingwidth;
		height = m_pendingheight;
	}
	if (false == pending.empty())
	{
		upload_rgba(pending.data(), width, height);
	}
}

void vulkan14_texture::adopt(std::shared_ptr<image> const &Image, VkSampler const Sampler, bool const PassesAlphaTest)
{
	if (m_id != 0)
	{
		if (m_image != Image)
		{
			m_resources.deletions->push(m_resources.uploads->current_value(), [old = m_image]() { /* the captures are held until the gpu is done with the frames which used them */ });
		}
		m_resources.images->replace(m_id, Image, Sampler);
	}
	else
	{
		m_id = m_resources.images->add(Image, Sampler);
	}
	m_image = Image;
	// filled by the renderer, not from a file: what it holds is known only to the one who gave it
	m_passesalphatest = PassesAlphaTest;
	m_made = true;
	if (Image)
	{
		data_width = Image->desc().extent.width;
		data_height = Image->desc().extent.height;
	}
	is_ready = true;
	is_static = true;
}

void vulkan14_texture::upload_rgba(std::uint8_t const *Data, std::size_t Width, std::size_t Height)
{
	// as the opengl renderer: srgb rgba with mipmaps, the image made anew when the size changes
	auto const width{static_cast<std::uint32_t>(Width)};
	auto const height{static_cast<std::uint32_t>(Height)};
	auto const format{VK_FORMAT_R8G8B8A8_SRGB};
	auto const generate{m_resources.uploads->can_blit(format)};
	auto target{m_image};
	auto const fresh{(m_image == nullptr) || (m_image->desc().extent.width != width) || (m_image->desc().extent.height != height) || (m_image->desc().format != format)};
	if (fresh)
	{
		image_desc desc;
		desc.format = format;
		desc.extent = {width, height, 1};
		desc.mips = (generate ? static_cast<std::uint32_t>(std::floor(std::log2(std::max(width, height)))) + 1 : 1);
		desc.usage = VK_IMAGE_USAGE_SAMPLED_BIT | VK_IMAGE_USAGE_TRANSFER_DST_BIT | (generate ? VK_IMAGE_USAGE_TRANSFER_SRC_BIT : 0);
		target = std::make_shared<vk14::image>();
		if (false == target->create(*m_resources.memory, desc, name, textureMemoryUse))
		{
			return;
		}
	}
	// a new image goes to the table only once it has its content. the image filled again keeps the staging buffer for the next time: the
	// one of the last time is filled again once only this texture holds it (the uploads and the deletion queue let go of it when the
	// gpu is done with the copy)
	uploader::prepared upload;
	if (auto const reusable{(m_staging != nullptr) && (m_staging.use_count() == 1)};
	    false == m_resources.uploads->prepare(target, Data, static_cast<VkDeviceSize>(width) * height * 4, {{0, {width, height, 1}}}, generate, upload, reusable ? m_staging : nullptr))
	{
		return;
	}
	m_staging = (fresh ? nullptr : upload.staging);
	m_resources.uploads->submit(std::move(upload));
	if (fresh)
	{
		auto const sampler{m_resources.sampling->repeat_aniso};
		if (m_id != 0)
		{
			// the old image goes once the frames which drew it are done
			m_resources.deletions->push(m_resources.uploads->current_value(), [old = m_image]() { /* the captures are held until the gpu is done with the frames which used them */ });
			m_resources.images->replace(m_id, target, sampler);
		}
		else
		{
			m_id = m_resources.images->add(target, sampler);
		}
		m_image = target;
	}
	data_width = width;
	data_height = height;
	data_format = GL_SRGB8_ALPHA8;
	data_components = GL_RGBA;
	// content given from memory, not checked
	m_passesalphatest = false;
	m_made = true;
	// the content given straight to the gpu can't be read again: released by the garbage sweep, the texture would come back as
	// the grey stub
	if (type == "internalsrc:")
	{
		is_static = true;
		is_ready = true;
	}
}

} // namespace vk14
