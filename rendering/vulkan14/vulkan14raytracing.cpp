/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "rendering/vulkan14/vulkan14raytracing.h"
#include "rendering/vulkan14/vulkan14device.h"
#include "rendering/vulkan14/vulkan14commands.h"
#include "rendering/vulkan14/vulkan14texture.h"
#include "rendering/vulkan14/vulkan14bindings.h"

#include <algorithm>
#include <bit>
#include <cstring>
#include <format>

namespace vk14
{

namespace
{

// the record of an instance the shading reads (shaders/vk14/rt_reflections.glsl, rt_record)
struct record
{
	VkDeviceAddress vertices;
	VkDeviceAddress indices;
	std::uint32_t texture;
	std::uint32_t flags;
	float cutoff;
	float glow;
	glm::vec4 colour;
};
static_assert(sizeof(record) == 48, "the record of an instance of the ray tracing doesn't match the shaders");

std::uint32_t constexpr record_alpha{1};
// a chunk of the heightmap terrain: texture holds the index of its first weights, the bits of cutoff the second weights, the bits of
// glow the table of its layers, colour the placement of the chunk (param[2] of its material)
std::uint32_t constexpr record_terrain{2};
// the bottom level structures built in a frame at most, and their triangles: the rest waits for the next frames
std::uint32_t constexpr builds_per_frame{96};
// the structures which couldn't be made (no memory for them) a frame gives up after
std::uint32_t constexpr failures_per_frame{4};
std::uint64_t constexpr triangles_per_frame{2000000};
// the structures of the figures moved by the gpu which are updated in a frame at most (those updated longest ago first), and how far
// from the camera, m: farther ones keep the pose they had
std::uint32_t constexpr updatesPerFrame{64};
float constexpr updateRange{100.f};
// the instances of the top level structure at most (the records take 24 bits of the custom index)
std::uint32_t constexpr max_instances{1u << 20};
// a bottom level structure not met in this many frames goes, and a texture keeps its index in the array this long
std::uint64_t constexpr bottom_lifetime{1800};
std::uint64_t constexpr texture_lifetime{600};
// the size of the vertices of the banks (gfx::basic_vertex)
VkDeviceSize constexpr vertex_stride{48};
// a bank of the compact layout (the EU07M models): the positions apart (12 bytes), the attributes (gfx::compact_attributes, 16 bytes)
VkDeviceSize constexpr compact_position_stride{sizeof(glm::vec3)};
VkDeviceSize constexpr compact_attribute_stride{sizeof(gfx::compact_attributes)};
// the vertices of the record are the attributes of the compact layout (rt_reflections.glsl, RT_FLAG_COMPACT)
std::uint32_t constexpr record_compact{4};

VkDeviceSize grow(VkDeviceSize const Needed, VkDeviceSize const Current)
{
	return std::max(Needed, Current + Current / 2);
}

void destroy_structure(VkDevice const Device, VkAccelerationStructureKHR const Structure)
{
	if (Structure != VK_NULL_HANDLE)
	{
		vkDestroyAccelerationStructureKHR(Device, Structure, nullptr);
	}
}

VkDeviceAddress addressOf(VkDevice const Device, VkAccelerationStructureKHR const Structure)
{
	VkAccelerationStructureDeviceAddressInfoKHR info{};
	info.sType = VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_DEVICE_ADDRESS_INFO_KHR;
	info.accelerationStructure = Structure;
	return vkGetAccelerationStructureDeviceAddressKHR(Device, &info);
}

// waits for the writes of the builds before the structures are read: by the builds which follow and by the shaders
void build_barrier(command_stream *Commands, VkPipelineStageFlags2 const Source, VkAccessFlags2 const SourceAccess, VkPipelineStageFlags2 const Destination, VkAccessFlags2 const DestinationAccess)
{
	VkMemoryBarrier2 barrier{};
	barrier.sType = VK_STRUCTURE_TYPE_MEMORY_BARRIER_2;
	barrier.srcStageMask = Source;
	barrier.srcAccessMask = SourceAccess;
	barrier.dstStageMask = Destination;
	barrier.dstAccessMask = DestinationAccess;
	VkDependencyInfo dependency{};
	dependency.sType = VK_STRUCTURE_TYPE_DEPENDENCY_INFO;
	dependency.memoryBarrierCount = 1;
	dependency.pMemoryBarriers = &barrier;
	Commands->pipeline_barrier2(&dependency);
}

// a write to the set of a frame, to be filled in with what goes there
VkWriteDescriptorSet &add_write(std::vector<VkWriteDescriptorSet> &Writes, VkDescriptorSet const Set, std::uint32_t const Binding, VkDescriptorType const Type)
{
	auto &write{Writes.emplace_back()};
	write.sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
	write.dstSet = Set;
	write.dstBinding = Binding;
	write.descriptorCount = 1;
	write.descriptorType = Type;
	return write;
}

// the triangles of a chunk drawn as a list, a strip or a fan
std::uint32_t trianglesOf(chunk_source const &Source)
{
	if ((Source.topology == VK_PRIMITIVE_TOPOLOGY_TRIANGLE_STRIP) || (Source.topology == VK_PRIMITIVE_TOPOLOGY_TRIANGLE_FAN))
	{
		return (Source.count >= 3 ? Source.count - 2 : 0);
	}
	return Source.count / 3;
}

VkDeviceSize alignedTo(VkDeviceSize const Size, VkDeviceSize const Alignment)
{
	return (Size + Alignment - 1) / Alignment * Alignment;
}

// the instance of a draw, its record under Index
VkAccelerationStructureInstanceKHR instance_of(ray_draw const &Draw, std::uint32_t const Index, bool const Alpha, VkDeviceAddress const Structure)
{
	VkAccelerationStructureInstanceKHR instance{};
	// the rows of the transform, which glm keeps by the columns
	for (int row = 0; row < 3; ++row)
	{
		for (int column = 0; column < 4; ++column)
		{
			instance.transform.matrix[row][column] = Draw.transform[column][row];
		}
	}
	instance.instanceCustomIndex = Index;
	// the shaders tell the alpha tested ones by the mask (shaders/vk14/rt_reflections.glsl, RT_MASK_*)
	instance.mask = (Alpha ? 0x02 : 0x01);
	instance.instanceShaderBindingTableRecordOffset = 0;
	// the models have faces of one side, seen from both in the reflections; an alpha tested texture leaves holes in its faces
	instance.flags = VK_GEOMETRY_INSTANCE_TRIANGLE_FACING_CULL_DISABLE_BIT_KHR | (Alpha ? VK_GEOMETRY_INSTANCE_FORCE_NO_OPAQUE_BIT_KHR : VK_GEOMETRY_INSTANCE_FORCE_OPAQUE_BIT_KHR);
	instance.accelerationStructureReference = Structure;
	return instance;
}

} // namespace

ray_tracing::~ray_tracing()
{
	destroy();
}

bool ray_tracing::init(device const &Device, allocator &Memory, deletion_queue &Deletions, std::uint32_t const Frames, std::string &Reason)
{
	using namespace vk14::bindings;
	m_device = &Device;
	m_memory = &Memory;
	m_deletions = &Deletions;
	m_scratchalignment = Device.caps().rays.scratch_alignment;
	m_texturecount = std::min<std::uint32_t>(Device.caps().rays.max_indexed_textures, 16384);
	auto const handle{Device.handle()};

	// the structure, the records, the layers of the terrain (written once a chunk of it is met) and the textures, the last binding as
	// many as the set is made with and partly bound
	static_assert((RT_TERRAIN == 2) && (RT_TEXTURES == 3), "the bindings of the set of the ray tracing go in this order");
	std::array<VkDescriptorSetLayoutBinding, 4> bindings{{{RT_SCENE, VK_DESCRIPTOR_TYPE_ACCELERATION_STRUCTURE_KHR, 1, VK_SHADER_STAGE_FRAGMENT_BIT, nullptr},
	                                                       {RT_RECORDS, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 1, VK_SHADER_STAGE_FRAGMENT_BIT, nullptr},
	                                                       {RT_TERRAIN, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1, VK_SHADER_STAGE_FRAGMENT_BIT, nullptr},
	                                                       {RT_TEXTURES, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, m_texturecount, VK_SHADER_STAGE_FRAGMENT_BIT, nullptr}}};
	std::array<VkDescriptorBindingFlags, 4> const flags{0, 0, VK_DESCRIPTOR_BINDING_PARTIALLY_BOUND_BIT, VK_DESCRIPTOR_BINDING_PARTIALLY_BOUND_BIT | VK_DESCRIPTOR_BINDING_VARIABLE_DESCRIPTOR_COUNT_BIT};
	VkDescriptorSetLayoutBindingFlagsCreateInfo bindingflags{};
	bindingflags.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_BINDING_FLAGS_CREATE_INFO;
	bindingflags.bindingCount = static_cast<std::uint32_t>(flags.size());
	bindingflags.pBindingFlags = flags.data();
	VkDescriptorSetLayoutCreateInfo layout{};
	layout.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO;
	layout.pNext = &bindingflags;
	layout.bindingCount = static_cast<std::uint32_t>(bindings.size());
	layout.pBindings = bindings.data();
	if (!VK14_VERIFY(vkCreateDescriptorSetLayout(handle, &layout, nullptr, &m_layout)))
	{
		m_layout = VK_NULL_HANDLE;
		Reason = "no layout of the set of the ray tracing";
		return false;
	}
	name_object(handle, VK_OBJECT_TYPE_DESCRIPTOR_SET_LAYOUT, handle_value(m_layout), "ray tracing set");

	std::array<VkDescriptorPoolSize, 3> const sizes{{{VK_DESCRIPTOR_TYPE_ACCELERATION_STRUCTURE_KHR, Frames}, {VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, Frames}, {VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, (m_texturecount + 1) * Frames}}};
	VkDescriptorPoolCreateInfo pool{};
	pool.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO;
	pool.maxSets = Frames;
	pool.poolSizeCount = static_cast<std::uint32_t>(sizes.size());
	pool.pPoolSizes = sizes.data();
	if (!VK14_VERIFY(vkCreateDescriptorPool(handle, &pool, nullptr, &m_pool)))
	{
		m_pool = VK_NULL_HANDLE;
		Reason = "no pool of the sets of the ray tracing";
		return false;
	}
	m_frames.resize(Frames);
	std::vector const layouts(Frames, m_layout);
	std::vector const counts(Frames, m_texturecount);
	std::vector<VkDescriptorSet> sets(Frames, VK_NULL_HANDLE);
	VkDescriptorSetVariableDescriptorCountAllocateInfo variable{};
	variable.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_VARIABLE_DESCRIPTOR_COUNT_ALLOCATE_INFO;
	variable.descriptorSetCount = Frames;
	variable.pDescriptorCounts = counts.data();
	VkDescriptorSetAllocateInfo allocation{};
	allocation.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO;
	allocation.pNext = &variable;
	allocation.descriptorPool = m_pool;
	allocation.descriptorSetCount = Frames;
	allocation.pSetLayouts = layouts.data();
	if (!VK14_VERIFY(vkAllocateDescriptorSets(handle, &allocation, sets.data())))
	{
		Reason = "no sets of the ray tracing";
		return false;
	}
	for (std::uint32_t frame = 0; frame < Frames; ++frame)
	{
		m_frames[frame].set = sets[frame];
		m_frames[frame].written_textures.assign(m_texturecount, {});
		VkQueryPoolCreateInfo queries{};
		queries.sType = VK_STRUCTURE_TYPE_QUERY_POOL_CREATE_INFO;
		queries.queryType = VK_QUERY_TYPE_ACCELERATION_STRUCTURE_COMPACTED_SIZE_KHR;
		queries.queryCount = builds_per_frame;
		if (!VK14_VERIFY(vkCreateQueryPool(handle, &queries, nullptr, &m_frames[frame].compactedSizes)))
		{
			// the structures stay of the size they were built with
			m_frames[frame].compactedSizes = VK_NULL_HANDLE;
		}
	}
	// the index 0 is the white texture of the records without one
	m_textureowners.assign(m_texturecount, 0);
	m_textureused.assign(m_texturecount, 0);
	m_freetextures.clear();
	for (std::uint32_t index = m_texturecount; index > 1; --index)
	{
		m_freetextures.push_back(index - 1);
	}
	log_info(std::format("ray traced reflections: up to {} textures of the scenery, {} sets", m_texturecount, Frames));
	return true;
}

void ray_tracing::destroy()
{
	if (m_device == nullptr)
	{
		return;
	}
	auto const handle{m_device->handle()};
	for (auto &[bottomkey, bottomstructure] : m_bottoms)
	{
		destroy_structure(handle, bottomstructure.handle);
	}
	m_bottoms.clear();
	m_bottombytes = 0;
	for (auto &frame : m_frames)
	{
		destroy_structure(handle, frame.top);
		vkDestroyQueryPool(handle, frame.compactedSizes, nullptr);
	}
	m_frames.clear();
	if (m_pool != VK_NULL_HANDLE)
	{
		vkDestroyDescriptorPool(handle, m_pool, nullptr);
		m_pool = VK_NULL_HANDLE;
	}
	if (m_layout != VK_NULL_HANDLE)
	{
		vkDestroyDescriptorSetLayout(handle, m_layout, nullptr);
		m_layout = VK_NULL_HANDLE;
	}
	m_textureindices.clear();
	m_device = nullptr;
}

void ray_tracing::clear(std::uint64_t const Value)
{
	if (m_device == nullptr)
	{
		return;
	}
	auto const handle{m_device->handle()};
	for (auto &[bottomkey, bottomstructure] : m_bottoms)
	{
		m_deletions->push(Value, [handle, structure = bottomstructure.handle, storage = bottomstructure.storage, indices = bottomstructure.indices]() { destroy_structure(handle, structure); });
	}
	m_bottoms.clear();
	m_bottombytes = 0;
	movedChunks.clear();
}

void ray_tracing::NoteMoved(std::uint64_t const Key)
{
	movedChunks.insert(Key);
	if (auto const lookup{m_bottoms.find(Key)}; lookup != m_bottoms.end())
	{
		lookup->second.moved = true;
	}
}

bool ray_tracing::ensure(std::shared_ptr<buffer> &Buffer, VkDeviceSize const Size, VkBufferUsageFlags const Usage, memory_kind const Kind, char const *Name, std::uint64_t const Value)
{
	if (Buffer && (Buffer->size() >= Size))
	{
		return true;
	}
	auto const current{Buffer ? Buffer->size() : 0};
	auto made{std::make_shared<buffer>()};
	if (false == made->create(*m_memory, grow(Size, current), Usage, Kind, Name))
	{
		return false;
	}
	if (Buffer)
	{
		m_deletions->push(Value, [old = std::move(Buffer)]() { /* the captured objects are released here */ });
	}
	Buffer = std::move(made);
	return true;
}

VkDeviceAddress ray_tracing::aligned_scratch(frame_data const &Frame) const
{
	auto const address{Frame.scratch->address()};
	auto const alignment{static_cast<VkDeviceAddress>(m_scratchalignment)};
	return (address + alignment - 1) / alignment * alignment;
}

void ray_tracing::begin_frame(command_stream *Commands, std::uint32_t const Slot, std::uint64_t const Value)
{
	if ((m_device == nullptr) || (Slot >= m_frames.size()) || (m_frames[Slot].top != VK_NULL_HANDLE) || (m_white == VK_NULL_HANDLE))
	{
		return;
	}
	// the shaders statically use the set: it gets an empty structure, a record and the white texture before anything else
	auto &frame{m_frames[Slot]};
	if (false == ensure(frame.records, sizeof(record), VK_BUFFER_USAGE_STORAGE_BUFFER_BIT, memory_kind::upload, "ray tracing records", Value))
	{
		return;
	}
	std::memset(frame.records->mapped(), 0, sizeof(record));
	frame.records->flush(0, sizeof(record));
	if (false == build_top(Commands, frame, 0, Value))
	{
		return;
	}
	// the build of the frame later on reuses the structure and the scratch
	build_barrier(Commands, VK_PIPELINE_STAGE_2_ACCELERATION_STRUCTURE_BUILD_BIT_KHR, VK_ACCESS_2_ACCELERATION_STRUCTURE_WRITE_BIT_KHR,
	              VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT | VK_PIPELINE_STAGE_2_ACCELERATION_STRUCTURE_BUILD_BIT_KHR, VK_ACCESS_2_ACCELERATION_STRUCTURE_READ_BIT_KHR | VK_ACCESS_2_ACCELERATION_STRUCTURE_WRITE_BIT_KHR);
	VkWriteDescriptorSetAccelerationStructureKHR structure{};
	structure.sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET_ACCELERATION_STRUCTURE_KHR;
	structure.accelerationStructureCount = 1;
	structure.pAccelerationStructures = &frame.top;
	VkDescriptorBufferInfo const records{frame.records->handle(), 0, VK_WHOLE_SIZE};
	VkDescriptorImageInfo const white{m_whitesampler, m_white, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL};
	std::array<VkWriteDescriptorSet, 3> writes{};
	for (auto &write : writes)
	{
		write.sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
		write.dstSet = frame.set;
		write.descriptorCount = 1;
	}
	writes[0].pNext = &structure;
	writes[0].dstBinding = vk14::bindings::RT_SCENE;
	writes[0].descriptorType = VK_DESCRIPTOR_TYPE_ACCELERATION_STRUCTURE_KHR;
	writes[1].dstBinding = vk14::bindings::RT_RECORDS;
	writes[1].descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
	writes[1].pBufferInfo = &records;
	writes[2].dstBinding = vk14::bindings::RT_TEXTURES;
	writes[2].descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
	writes[2].pImageInfo = &white;
	vkUpdateDescriptorSets(m_device->handle(), static_cast<std::uint32_t>(writes.size()), writes.data(), 0, nullptr);
	frame.written_top = frame.top;
	frame.written_records = frame.records->handle();
	frame.written_textures[0] = {m_white, m_whitesampler, {}};
}

bool ray_tracing::build_top(command_stream *Commands, frame_data &Frame, std::uint32_t const Count, std::uint64_t const Value)
{
	auto const handle{m_device->handle()};
	// the instances: room for the count, kept from frame to frame
	if (auto const capacity{std::max<std::uint32_t>(Count, 1)}; false == ensure(Frame.instances, sizeof(VkAccelerationStructureInstanceKHR) * capacity, VK_BUFFER_USAGE_SHADER_DEVICE_ADDRESS_BIT | VK_BUFFER_USAGE_ACCELERATION_STRUCTURE_BUILD_INPUT_READ_ONLY_BIT_KHR,
	                    memory_kind::upload, "ray tracing instances", Value))
	{
		return false;
	}
	VkAccelerationStructureGeometryKHR geometry{};
	geometry.sType = VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_GEOMETRY_KHR;
	geometry.geometryType = VK_GEOMETRY_TYPE_INSTANCES_KHR;
	geometry.geometry.instances.sType = VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_GEOMETRY_INSTANCES_DATA_KHR;
	geometry.geometry.instances.arrayOfPointers = VK_FALSE;
	geometry.geometry.instances.data.deviceAddress = Frame.instances->address();
	VkAccelerationStructureBuildGeometryInfoKHR info{};
	info.sType = VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_BUILD_GEOMETRY_INFO_KHR;
	info.type = VK_ACCELERATION_STRUCTURE_TYPE_TOP_LEVEL_KHR;
	info.flags = VK_BUILD_ACCELERATION_STRUCTURE_PREFER_FAST_TRACE_BIT_KHR;
	info.mode = VK_BUILD_ACCELERATION_STRUCTURE_MODE_BUILD_KHR;
	info.geometryCount = 1;
	info.pGeometries = &geometry;
	// the structure is made for more instances than the frame has, so it lasts a while as the count changes
	auto count{Count};
	if ((Frame.top == VK_NULL_HANDLE) || (Count > Frame.top_capacity))
	{
		auto const room{std::max<std::uint32_t>(static_cast<std::uint32_t>(grow(Count, Frame.top_capacity)), 64)};
		VkAccelerationStructureBuildSizesInfoKHR sizes{};
		sizes.sType = VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_BUILD_SIZES_INFO_KHR;
		vkGetAccelerationStructureBuildSizesKHR(handle, VK_ACCELERATION_STRUCTURE_BUILD_TYPE_DEVICE_KHR, &info, &room, &sizes);
		auto storage{std::make_shared<buffer>()};
		VkAccelerationStructureKHR made{VK_NULL_HANDLE};
		auto ok{storage->create(*m_memory, sizes.accelerationStructureSize, VK_BUFFER_USAGE_ACCELERATION_STRUCTURE_STORAGE_BIT_KHR | VK_BUFFER_USAGE_SHADER_DEVICE_ADDRESS_BIT, memory_kind::device,
		                        "ray tracing top level")};
		if (ok)
		{
			VkAccelerationStructureCreateInfoKHR create{};
			create.sType = VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_CREATE_INFO_KHR;
			create.buffer = storage->handle();
			create.size = sizes.accelerationStructureSize;
			create.type = VK_ACCELERATION_STRUCTURE_TYPE_TOP_LEVEL_KHR;
			ok = VK14_VERIFY(vkCreateAccelerationStructureKHR(handle, &create, nullptr, &made));
		}
		if (ok)
		{
			name_object(handle, VK_OBJECT_TYPE_ACCELERATION_STRUCTURE_KHR, handle_value(made), "ray tracing top level");
			if (Frame.top != VK_NULL_HANDLE)
			{
				m_deletions->push(Value, [handle, structure = Frame.top, oldstorage = Frame.storage]() { destroy_structure(handle, structure); });
			}
			Frame.top = made;
			Frame.storage = std::move(storage);
			Frame.top_capacity = room;
			Frame.top_scratch = sizes.buildScratchSize + m_scratchalignment;
		}
		else
		{
			// no memory for a bigger one: the old one (the set holds it) with as many instances as it has room for
			if (Frame.top == VK_NULL_HANDLE)
			{
				return false;
			}
			count = Frame.top_capacity;
		}
	}
	if (false == ensure(Frame.scratch, Frame.top_scratch, VK_BUFFER_USAGE_STORAGE_BUFFER_BIT | VK_BUFFER_USAGE_SHADER_DEVICE_ADDRESS_BIT, memory_kind::device, "ray tracing scratch", Value))
	{
		return false;
	}
	info.dstAccelerationStructure = Frame.top;
	info.scratchData.deviceAddress = aligned_scratch(Frame);
	VkAccelerationStructureBuildRangeInfoKHR range{};
	range.primitiveCount = count;
	VkAccelerationStructureBuildRangeInfoKHR const *ranges{&range};
	Commands->build_acceleration_structures(1, &info, &ranges);
	return true;
}

std::uint32_t ray_tracing::texture_index(std::uint64_t const Id, std::uint64_t const Frame)
{
	if (Id == 0)
	{
		return 0;
	}
	if (auto const lookup{m_textureindices.find(Id)}; lookup != m_textureindices.end())
	{
		m_textureused[lookup->second] = Frame;
		return lookup->second;
	}
	if (m_freetextures.empty())
	{
		// the indices not used for a while are taken back (the sets write them anew before they're read again)
		for (std::uint32_t index = 1; index < m_texturecount; ++index)
		{
			if ((m_textureowners[index] != 0) && (m_textureused[index] + texture_lifetime < Frame))
			{
				m_textureindices.erase(m_textureowners[index]);
				m_textureowners[index] = 0;
				m_freetextures.push_back(index);
			}
		}
		if (m_freetextures.empty())
		{
			return 0;
		}
	}
	auto const index{m_freetextures.back()};
	m_freetextures.pop_back();
	m_textureindices.emplace(Id, index);
	m_textureowners[index] = Id;
	m_textureused[index] = Frame;
	return index;
}

// a bottom level structure to be built in the frame
struct ray_tracing::pending_build
{
	VkAccelerationStructureGeometryKHR geometry;
	VkAccelerationStructureBuildRangeInfoKHR range;
	VkAccelerationStructureBuildGeometryInfoKHR info;
	VkDeviceSize scratch;
	std::uint64_t key; // the chunk
};

// the structures of the draws of a frame, and the builds of those not there yet
struct ray_tracing::build_pass
{
	std::uint64_t value; // of the timeline, when the gpu is done with the frame
	std::uint64_t frame;
	std::vector<pending_build> builds;
	std::uint64_t triangles{0};
	std::uint32_t waiting{0};
	// the structures which couldn't be made (no memory for them) count as built: the others like them wait for the next frames, they
	// aren't all tried in this one
	std::uint32_t failed{0};
	VkDeviceSize scratchsize{0};
	// the structures whose vertices moved, with a draw of each, and how many of them the builds update
	std::vector<std::pair<bottom *, ray_draw const *>> moved;
	std::uint32_t updates{0};
	// the structure of each draw, looked up once (null: none, the draw is left out); the map keeps its entries in place
	std::vector<bottom const *> found;

	bool full() const
	{
		return (builds.size() + failed >= builds_per_frame) || (triangles >= triangles_per_frame) || (failed >= failures_per_frame);
	}
	// the build of a structure from the triangles of the chunk, or from the indices made for its strip or fan
	static pending_build describe(chunk_source const &Source, std::uint32_t const Primitives, std::shared_ptr<buffer> const &Generated)
	{
		pending_build build{};
		build.geometry.sType = VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_GEOMETRY_KHR;
		build.geometry.geometryType = VK_GEOMETRY_TYPE_TRIANGLES_KHR;
		auto &triangles_data{build.geometry.geometry.triangles};
		triangles_data.sType = VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_GEOMETRY_TRIANGLES_DATA_KHR;
		triangles_data.vertexFormat = VK_FORMAT_R32G32B32_SFLOAT;
		auto const stride{Source.compact ? compact_position_stride : vertex_stride};
		triangles_data.vertexData.deviceAddress = Source.vertex_address + stride * Source.vertexfirst;
		triangles_data.vertexStride = stride;
		triangles_data.maxVertex = Source.vertexcount - 1;
		triangles_data.indexType = (((Source.indices != VK_NULL_HANDLE) || Generated) ? VK_INDEX_TYPE_UINT32 : VK_INDEX_TYPE_NONE_KHR);
		auto const sourceindices{Source.indices != VK_NULL_HANDLE ? Source.index_address + sizeof(std::uint32_t) * Source.first : 0};
		triangles_data.indexData.deviceAddress = (Generated ? Generated->address() : sourceindices);
		build.range.primitiveCount = Primitives;
		build.info.sType = VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_BUILD_GEOMETRY_INFO_KHR;
		build.info.type = VK_ACCELERATION_STRUCTURE_TYPE_BOTTOM_LEVEL_KHR;
		build.info.flags = VK_BUILD_ACCELERATION_STRUCTURE_PREFER_FAST_TRACE_BIT_KHR;
		build.info.mode = VK_BUILD_ACCELERATION_STRUCTURE_MODE_BUILD_KHR;
		build.info.geometryCount = 1;
		return build;
	}
};

// the textures and the records of the draws of a frame
struct ray_tracing::shading_pass
{
	ray_tracing &owner;
	image_table const &images;
	std::uint64_t frame;
	std::vector<std::uint32_t> usedtextures;
	// the texture array of the layers of the terrain the chunks read: a 2d array of the image table, or the chunks shade with their
	// colour (the binding is read only for the chunks marked as terrain)
	std::uint64_t terrainlayers{0};
	std::uint64_t checkedlayers{0};
	image_table::entry const *layersentry{nullptr};
	std::uint64_t lasttextureid{0};
	std::uint32_t lasttexture{0};

	bool layers_valid(std::uint64_t Id);
	std::uint32_t texture_of(ray_draw const &Draw);
	void shade_terrain(ray_draw const &Draw, record &Entry);
	record shade(ray_draw const &Draw, bottom const &Built);
};

bool ray_tracing::shading_pass::layers_valid(std::uint64_t const Id)
{
	if (Id != checkedlayers)
	{
		checkedlayers = Id;
		layersentry = images.find(Id);
		if ((layersentry != nullptr) && ((false == bool(layersentry->target)) || (layersentry->target->desc().view_type != VK_IMAGE_VIEW_TYPE_2D_ARRAY) || (layersentry->sampler == VK_NULL_HANDLE)))
		{
			layersentry = nullptr;
		}
	}
	return (layersentry != nullptr) && ((terrainlayers == 0) || (terrainlayers == Id));
}

std::uint32_t ray_tracing::shading_pass::texture_of(ray_draw const &Draw)
{
	// the instances of a model come one after another with the same texture: it's looked up and noted once for the run of them (a
	// texture which got no index is asked for again, an index may have come free since)
	if (auto const textureid{Draw.terrain_table != 0 ? Draw.terrain_weights[0] : Draw.texture}; (textureid != lasttextureid) || ((lasttexture == 0) && (textureid != 0)))
	{
		lasttextureid = textureid;
		lasttexture = owner.texture_index(textureid, frame);
		if ((lasttexture != 0) && (usedtextures.empty() || (usedtextures.back() != lasttexture)))
		{
			usedtextures.push_back(lasttexture);
		}
	}
	return lasttexture;
}

// the shading blends the layers as the terrain shader does, from the weights and the table (indices in the bits of the floats)
void ray_tracing::shading_pass::shade_terrain(ray_draw const &Draw, record &Entry)
{
	auto const weights{owner.texture_index(Draw.terrain_weights[1], frame)};
	auto const table{owner.texture_index(Draw.terrain_table, frame)};
	for (auto const index : {weights, table})
	{
		if (index != 0)
		{
			usedtextures.push_back(index);
		}
	}
	if ((Entry.texture != 0) && (weights != 0) && (table != 0) && (Draw.terrain_layers != 0) && layers_valid(Draw.terrain_layers))
	{
		Entry.flags = record_terrain;
		Entry.cutoff = std::bit_cast<float>(weights);
		Entry.glow = std::bit_cast<float>(table);
		Entry.colour = Draw.placement;
		terrainlayers = Draw.terrain_layers;
	}
	else
	{
		Entry.texture = 0;
	}
}

record ray_tracing::shading_pass::shade(ray_draw const &Draw, bottom const &Built)
{
	// made here and copied whole: the buffers are write-combined memory of the upload heap, where setting the bit fields of
	// an instance in place reads the memory back, which takes a few microseconds for each draw
	record entry{};
	auto const &source{Draw.source};
	// the shading reads the normals and the texture coordinates: basic_vertex, or the attributes of the compact layout
	entry.vertices = (source.compact ? source.attribute_address + compact_attribute_stride * source.vertexfirst : source.vertex_address + vertex_stride * source.vertexfirst);
	auto const sourceindices{source.indices != VK_NULL_HANDLE ? source.index_address + sizeof(std::uint32_t) * source.first : 0};
	entry.indices = (Built.index_address != 0 ? Built.index_address : sourceindices);
	entry.texture = texture_of(Draw);
	auto const terrain{Draw.terrain_table != 0};
	auto const alpha{(false == terrain) && (entry.texture != 0) && (Draw.cutoff > 0.f)};
	entry.flags = (alpha ? record_alpha : 0) | (source.compact ? record_compact : 0);
	entry.cutoff = Draw.cutoff;
	entry.glow = Draw.glow;
	entry.colour = glm::vec4{Draw.colour, 1.f};
	if (terrain)
	{
		shade_terrain(Draw, entry);
	}
	return entry;
}

// the structure goes once the frames which read it are done
void ray_tracing::retire(bottom const &Structure, std::uint64_t const Value)
{
	m_bottombytes -= Structure.bytes;
	m_deletions->push(Value, [handle = m_device->handle(), old = Structure.handle, oldstorage = Structure.storage, oldindices = Structure.indices]() { destroy_structure(handle, old); });
}

// the triangles of a strip or a fan as indices; none: no memory for them
std::shared_ptr<buffer> ray_tracing::make_indices(std::uint32_t const Primitives, bool const Strip) const
{
	auto const bytes{sizeof(std::uint32_t) * 3 * static_cast<VkDeviceSize>(Primitives)};
	auto generated{std::make_shared<buffer>()};
	if ((false == generated->create(*m_memory, bytes, VK_BUFFER_USAGE_SHADER_DEVICE_ADDRESS_BIT | VK_BUFFER_USAGE_ACCELERATION_STRUCTURE_BUILD_INPUT_READ_ONLY_BIT_KHR, memory_kind::upload, "ray tracing strip indices")) ||
	    (generated->mapped() == nullptr))
	{
		return nullptr;
	}
	auto *indices{reinterpret_cast<std::uint32_t *>(generated->mapped())};
	for (std::uint32_t triangle = 0; triangle < Primitives; ++triangle)
	{
		indices[triangle * 3 + 0] = (Strip ? triangle : 0);
		indices[triangle * 3 + 1] = triangle + 1;
		indices[triangle * 3 + 2] = triangle + 2;
	}
	generated->flush(0, bytes);
	return generated;
}

std::pair<std::shared_ptr<buffer>, VkAccelerationStructureKHR> ray_tracing::makeBottom(VkDeviceSize const Size, memory_kind const Kind) const
{
	auto storage{std::make_shared<buffer>()};
	if (false == storage->create(*m_memory, Size, VK_BUFFER_USAGE_ACCELERATION_STRUCTURE_STORAGE_BIT_KHR | VK_BUFFER_USAGE_SHADER_DEVICE_ADDRESS_BIT, Kind, "ray tracing bottom level"))
	{
		return {nullptr, VK_NULL_HANDLE};
	}
	VkAccelerationStructureCreateInfoKHR create{};
	create.sType = VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_CREATE_INFO_KHR;
	create.buffer = storage->handle();
	create.size = Size;
	create.type = VK_ACCELERATION_STRUCTURE_TYPE_BOTTOM_LEVEL_KHR;
	VkAccelerationStructureKHR structure{VK_NULL_HANDLE};
	if (!VK14_VERIFY(vkCreateAccelerationStructureKHR(m_device->handle(), &create, nullptr, &structure)))
	{
		return {nullptr, VK_NULL_HANDLE};
	}
	return {std::move(storage), structure};
}

// the structure of the draw made anew and its build added to the pass; none: it can't have one, or there is no memory for it
ray_tracing::bottom const *ray_tracing::make_structure(ray_draw const &Draw, build_pass &Pass)
{
	auto const handle{m_device->handle()};
	auto const &source{Draw.source};
	auto const indexed{source.indices != VK_NULL_HANDLE};
	// the strips and the fans (the tracks and the roads are strips) get triangles of their own, as indices kept with the structure
	auto const strip{source.topology == VK_PRIMITIVE_TOPOLOGY_TRIANGLE_STRIP};
	auto const fan{source.topology == VK_PRIMITIVE_TOPOLOGY_TRIANGLE_FAN};
	if ((strip || fan) && indexed)
	{
		return nullptr;
	}
	auto const primitives{trianglesOf(source)};
	if ((primitives == 0) || (source.vertex_address == 0) || (indexed && (source.index_address == 0)) || (source.vertexcount == 0))
	{
		return nullptr;
	}
	std::shared_ptr<buffer> generated;
	if (strip || fan)
	{
		generated = make_indices(primitives, strip);
		if (generated == nullptr)
		{
			++Pass.failed;
			return nullptr;
		}
	}
	auto build{build_pass::describe(source, primitives, generated)};
	auto const updatable{movedChunks.contains(Draw.key)};
	if (updatable)
	{
		build.info.flags |= VK_BUILD_ACCELERATION_STRUCTURE_ALLOW_UPDATE_BIT_KHR;
	}
	else
	{
		build.info.flags |= VK_BUILD_ACCELERATION_STRUCTURE_ALLOW_COMPACTION_BIT_KHR;
	}
	VkAccelerationStructureBuildSizesInfoKHR sizes{};
	sizes.sType = VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_BUILD_SIZES_INFO_KHR;
	build.info.pGeometries = &build.geometry;
	vkGetAccelerationStructureBuildSizesKHR(handle, VK_ACCELERATION_STRUCTURE_BUILD_TYPE_DEVICE_KHR, &build.info, &primitives, &sizes);
	build.info.pGeometries = nullptr;
	auto [storage, structure]{makeBottom(sizes.accelerationStructureSize, updatable ? memory_kind::device : memory_kind::brief)};
	if (structure == VK_NULL_HANDLE)
	{
		++Pass.failed;
		return nullptr;
	}
	if (auto const outdated{m_bottoms.find(Draw.key)}; outdated != m_bottoms.end())
	{
		// the data of the chunk changed
		retire(outdated->second, Pass.value);
	}
	auto &entry{m_bottoms[Draw.key]};
	entry.storage = std::move(storage);
	entry.handle = structure;
	entry.address = addressOf(handle, structure);
	entry.generation = source.generation;
	entry.used = Pass.frame;
	entry.bytes = sizes.accelerationStructureSize + (generated ? generated->size() : 0);
	entry.index_address = (generated ? generated->address() : 0);
	entry.indices = std::move(generated);
	entry.updatable = updatable;
	entry.moved = false;
	entry.updated = Pass.frame;
	entry.updateScratch = sizes.updateScratchSize;
	m_bottombytes += entry.bytes;
	build.info.dstAccelerationStructure = structure;
	build.key = Draw.key;
	build.scratch = Pass.scratchsize;
	Pass.scratchsize += alignedTo(sizes.buildScratchSize, m_scratchalignment);
	Pass.builds.push_back(build);
	Pass.triangles += primitives;
	return &entry;
}

// the structure of the draw, made when it isn't there or is out of date, as many as a frame lets; none: the draw is left out
ray_tracing::bottom const *ray_tracing::findStructure(ray_draw const &Draw, build_pass &Pass)
{
	auto const lookup{m_bottoms.find(Draw.key)};
	if ((lookup == m_bottoms.end()) || (lookup->second.generation != Draw.source.generation))
	{
		if (Pass.full())
		{
			++Pass.waiting;
			return nullptr;
		}
		return make_structure(Draw, Pass);
	}
	auto &found{lookup->second};
	auto const met{found.used == Pass.frame};
	found.used = Pass.frame;
	if (met || (false == found.moved) || (glm::length(glm::vec3{Draw.transform[3]}) > updateRange))
	{
		return &found;
	}
	if (found.updatable)
	{
		Pass.moved.emplace_back(&found, &Draw);
	}
	else if (false == Pass.full())
	{
		// built before the gpu moved the chunk the first time: once more, to be updated from then on
		if (auto const *made{make_structure(Draw, Pass)}; made != nullptr)
		{
			return made;
		}
	}
	return &found;
}

// the updates of the structures whose vertices moved added to the builds of the pass
void ray_tracing::updateMoved(build_pass &Pass) const
{
	auto &moved{Pass.moved};
	if (moved.size() > updatesPerFrame)
	{
		std::ranges::nth_element(moved, moved.begin() + updatesPerFrame, {}, [](auto const &Item) { return Item.first->updated; });
		moved.resize(updatesPerFrame);
	}
	for (auto const &[structure, draw] : moved)
	{
		auto build{build_pass::describe(draw->source, trianglesOf(draw->source), structure->indices)};
		build.info.flags |= VK_BUILD_ACCELERATION_STRUCTURE_ALLOW_UPDATE_BIT_KHR;
		build.info.mode = VK_BUILD_ACCELERATION_STRUCTURE_MODE_UPDATE_KHR;
		build.info.srcAccelerationStructure = structure->handle;
		build.info.dstAccelerationStructure = structure->handle;
		build.scratch = Pass.scratchsize;
		Pass.scratchsize += alignedTo(structure->updateScratch, m_scratchalignment);
		Pass.builds.push_back(build);
		structure->moved = false;
		structure->updated = Pass.frame;
	}
	Pass.updates = static_cast<std::uint32_t>(moved.size());
}

// the bottom level structures the draws need: the ones not there yet or out of date are made, as many as a frame lets
void ray_tracing::find_structures(std::vector<ray_draw> const &Draws, build_pass &Pass)
{
	Pass.found.assign(Draws.size(), nullptr);
	// the instances of a model come one after another with the same chunk: its structure is looked up once for the run of them
	bottom const *last{nullptr};
	std::uint64_t lastkey{0};
	for (std::size_t drawindex = 0; drawindex < Draws.size(); ++drawindex)
	{
		auto const &draw{Draws[drawindex]};
		if ((last != nullptr) && (draw.key == lastkey) && (last->generation == draw.source.generation))
		{
			Pass.found[drawindex] = last;
			continue;
		}
		if (auto const *structure{findStructure(draw, Pass)}; structure != nullptr)
		{
			Pass.found[drawindex] = structure;
			last = structure;
			lastkey = draw.key;
		}
	}
}

// no memory for the builds: the structures made for them go, they're tried again
void ray_tracing::give_up_builds(build_pass &Pass)
{
	for (auto const &build : Pass.builds)
	{
		auto const made{std::ranges::find_if(m_bottoms, [&build](auto const &Item) { return Item.second.handle == build.info.dstAccelerationStructure; })};
		if (made == m_bottoms.end())
		{
			continue;
		}
		if (build.info.mode == VK_BUILD_ACCELERATION_STRUCTURE_MODE_UPDATE_KHR)
		{
			// it stays as it was
			made->second.moved = true;
			continue;
		}
		retire(made->second, Pass.value);
		std::ranges::replace(Pass.found, static_cast<bottom const *>(&made->second), static_cast<bottom const *>(nullptr));
		m_bottoms.erase(made);
	}
	Pass.builds.clear();
}

void ray_tracing::record_builds(command_stream *Commands, frame_data &Frame, build_pass &Pass)
{
	if (Pass.builds.empty())
	{
		return;
	}
	// the vertices and the indices copied to the banks in this frame (the uploads go to the queue before the frame) are read by the builds
	build_barrier(Commands, VK_PIPELINE_STAGE_2_ALL_TRANSFER_BIT, VK_ACCESS_2_TRANSFER_WRITE_BIT, VK_PIPELINE_STAGE_2_ACCELERATION_STRUCTURE_BUILD_BIT_KHR, VK_ACCESS_2_SHADER_READ_BIT);
	if (false == ensure(Frame.scratch, Pass.scratchsize + static_cast<VkDeviceSize>(m_scratchalignment), VK_BUFFER_USAGE_STORAGE_BUFFER_BIT | VK_BUFFER_USAGE_SHADER_DEVICE_ADDRESS_BIT, memory_kind::device, "ray tracing scratch", Pass.value))
	{
		give_up_builds(Pass);
		return;
	}
	if (Pass.updates > 0)
	{
		// the frames before are done with the structures updated in place: their rays, and the builds which read them
		build_barrier(Commands, VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT | VK_PIPELINE_STAGE_2_ACCELERATION_STRUCTURE_BUILD_BIT_KHR, VK_ACCESS_2_ACCELERATION_STRUCTURE_WRITE_BIT_KHR,
		              VK_PIPELINE_STAGE_2_ACCELERATION_STRUCTURE_BUILD_BIT_KHR, VK_ACCESS_2_ACCELERATION_STRUCTURE_READ_BIT_KHR | VK_ACCESS_2_ACCELERATION_STRUCTURE_WRITE_BIT_KHR);
	}
	auto const scratchbase{aligned_scratch(Frame)};
	std::vector<VkAccelerationStructureBuildGeometryInfoKHR> infos;
	std::vector<VkAccelerationStructureBuildRangeInfoKHR const *> ranges;
	infos.reserve(Pass.builds.size());
	ranges.reserve(Pass.builds.size());
	for (auto &build : Pass.builds)
	{
		build.info.pGeometries = &build.geometry;
		build.info.scratchData.deviceAddress = scratchbase + build.scratch;
		infos.push_back(build.info);
		ranges.push_back(&build.range);
	}
	Commands->build_acceleration_structures(static_cast<std::uint32_t>(infos.size()), infos.data(), ranges.data());
	// the top level structure reads them, and its build uses the scratch memory again
	build_barrier(Commands, VK_PIPELINE_STAGE_2_ACCELERATION_STRUCTURE_BUILD_BIT_KHR, VK_ACCESS_2_ACCELERATION_STRUCTURE_WRITE_BIT_KHR, VK_PIPELINE_STAGE_2_ACCELERATION_STRUCTURE_BUILD_BIT_KHR,
	              VK_ACCESS_2_ACCELERATION_STRUCTURE_READ_BIT_KHR | VK_ACCESS_2_ACCELERATION_STRUCTURE_WRITE_BIT_KHR);
	measure(Commands, Frame, Pass);
}

void ray_tracing::measure(command_stream *Commands, frame_data &Frame, build_pass const &Pass) const
{
	if (Frame.compactedSizes == VK_NULL_HANDLE)
	{
		return;
	}
	std::vector<VkAccelerationStructureKHR> structures;
	for (auto const &build : Pass.builds)
	{
		if ((build.info.flags & VK_BUILD_ACCELERATION_STRUCTURE_ALLOW_COMPACTION_BIT_KHR) != 0)
		{
			structures.push_back(build.info.dstAccelerationStructure);
			Frame.measured.emplace_back(build.key, build.info.dstAccelerationStructure);
		}
	}
	if (structures.empty())
	{
		return;
	}
	Commands->reset_query_pool(Frame.compactedSizes, 0, static_cast<std::uint32_t>(structures.size()));
	Commands->WriteCompactedSizes(structures, Frame.compactedSizes);
}

void ray_tracing::compact(command_stream *Commands, frame_data &Frame, std::uint64_t const Value)
{
	auto const measured{std::exchange(Frame.measured, {})};
	std::vector<VkDeviceSize> sizes(measured.size());
	if (measured.empty() || (vkGetQueryPoolResults(m_device->handle(), Frame.compactedSizes, 0, static_cast<std::uint32_t>(sizes.size()), sizes.size() * sizeof(VkDeviceSize), sizes.data(), sizeof(VkDeviceSize), VK_QUERY_RESULT_64_BIT) != VK_SUCCESS))
	{
		return;
	}
	auto copied{false};
	for (std::size_t index = 0; index < measured.size(); ++index)
	{
		auto const &[key, handle]{measured[index]};
		auto const lookup{m_bottoms.find(key)};
		// one made anew since is measured by itself
		if ((lookup == m_bottoms.end()) || (lookup->second.handle != handle) || (sizes[index] == 0))
		{
			continue;
		}
		auto [storage, structure]{makeBottom(sizes[index], memory_kind::device)};
		if (structure == VK_NULL_HANDLE)
		{
			break;
		}
		Commands->CopyCompacted(handle, structure);
		copied = true;
		auto &entry{lookup->second};
		retire(entry, Value);
		entry.bytes = entry.bytes - entry.storage->size() + storage->size();
		m_bottombytes += entry.bytes;
		entry.storage = std::move(storage);
		entry.handle = structure;
		entry.address = addressOf(m_device->handle(), structure);
	}
	if (copied)
	{
		build_barrier(Commands, VK_PIPELINE_STAGE_2_ACCELERATION_STRUCTURE_BUILD_BIT_KHR, VK_ACCESS_2_ACCELERATION_STRUCTURE_WRITE_BIT_KHR, VK_PIPELINE_STAGE_2_ACCELERATION_STRUCTURE_BUILD_BIT_KHR,
		              VK_ACCESS_2_ACCELERATION_STRUCTURE_READ_BIT_KHR | VK_ACCESS_2_ACCELERATION_STRUCTURE_WRITE_BIT_KHR);
	}
}

// the buffers of the records and the instances of the frame, for Count of them; returns for how many there is memory
std::size_t ray_tracing::make_room(frame_data &Frame, std::size_t const Count, std::uint64_t const Value)
{
	if ((false == ensure(Frame.records, sizeof(record) * std::max<std::size_t>(Count, 1), VK_BUFFER_USAGE_STORAGE_BUFFER_BIT, memory_kind::upload, "ray tracing records", Value)) ||
	    (false == ensure(Frame.instances, sizeof(VkAccelerationStructureInstanceKHR) * std::max<std::size_t>(Count, 1),
	                     VK_BUFFER_USAGE_SHADER_DEVICE_ADDRESS_BIT | VK_BUFFER_USAGE_ACCELERATION_STRUCTURE_BUILD_INPUT_READ_ONLY_BIT_KHR, memory_kind::upload, "ray tracing instances", Value)))
	{
		return 0;
	}
	return (Frame.records->mapped() != nullptr) && (Frame.instances->mapped() != nullptr) ? Count : 0;
}

// the records and the instances of the draws with their structures; returns how many
std::uint32_t ray_tracing::write_instances(frame_data &Frame, std::vector<ray_draw> const &Draws, build_pass const &Pass, shading_pass &Shading)
{
	auto const wanted{static_cast<std::size_t>(std::ranges::count_if(Pass.found, [](bottom const *Built) { return Built != nullptr; }))};
	auto const instancecount{make_room(Frame, std::min<std::size_t>(wanted, max_instances), Pass.value)};
	auto *records{reinterpret_cast<record *>(Frame.records ? Frame.records->mapped() : nullptr)};
	auto *instances{reinterpret_cast<VkAccelerationStructureInstanceKHR *>(Frame.instances ? Frame.instances->mapped() : nullptr)};
	std::uint32_t written{0};
	for (std::size_t drawindex = 0; (drawindex < Draws.size()) && (written < instancecount); ++drawindex)
	{
		auto const *built{Pass.found[drawindex]};
		if (built == nullptr)
		{
			continue;
		}
		auto const &draw{Draws[drawindex]};
		auto const entry{Shading.shade(draw, *built)};
		records[written] = entry;
		instances[written] = instance_of(draw, written, (entry.flags & record_alpha) != 0, built->address);
		++written;
	}
	if (written > 0)
	{
		Frame.records->flush(0, sizeof(record) * written);
		Frame.instances->flush(0, sizeof(VkAccelerationStructureInstanceKHR) * written);
	}
	return written;
}

// the set of the frame: what changed in it
void ray_tracing::write_set(frame_data &Frame, shading_pass &Shading)
{
	std::vector<VkWriteDescriptorSet> writes;
	std::vector<VkDescriptorImageInfo> images;
	auto &usedtextures{Shading.usedtextures};
	images.reserve(usedtextures.size());
	VkWriteDescriptorSetAccelerationStructureKHR structure{};
	structure.sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET_ACCELERATION_STRUCTURE_KHR;
	structure.accelerationStructureCount = 1;
	structure.pAccelerationStructures = &Frame.top;
	VkDescriptorBufferInfo const recordsinfo{Frame.records ? Frame.records->handle() : VK_NULL_HANDLE, 0, VK_WHOLE_SIZE};
	if ((Frame.top != VK_NULL_HANDLE) && (Frame.top != Frame.written_top))
	{
		add_write(writes, Frame.set, vk14::bindings::RT_SCENE, VK_DESCRIPTOR_TYPE_ACCELERATION_STRUCTURE_KHR).pNext = &structure;
		Frame.written_top = Frame.top;
	}
	if (Frame.records && (Frame.records->handle() != Frame.written_records))
	{
		add_write(writes, Frame.set, vk14::bindings::RT_RECORDS, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER).pBufferInfo = &recordsinfo;
		Frame.written_records = Frame.records->handle();
	}
	std::ranges::sort(usedtextures);
	usedtextures.erase(std::ranges::unique(usedtextures).begin(), usedtextures.end());
	for (auto const index : usedtextures)
	{
		// the texture as its material samples it; a texture which isn't a plain 2d image (or is gone) reads as white
		auto view{m_white};
		auto sampler{m_whitesampler};
		std::shared_ptr<image> source;
		if (auto const *entry{Shading.images.find(m_textureowners[index])}; (entry != nullptr) && entry->target && (entry->target->desc().view_type == VK_IMAGE_VIEW_TYPE_2D) && (entry->sampler != VK_NULL_HANDLE))
		{
			view = entry->target->view();
			sampler = entry->sampler;
			source = entry->target;
		}
		auto &cached{Frame.written_textures[index]};
		if ((cached.view == view) && (cached.sampler == sampler) && (cached.source.lock() == source))
		{
			continue;
		}
		cached = {view, sampler, source};
		images.emplace_back(sampler, view, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL);
		auto &write{add_write(writes, Frame.set, vk14::bindings::RT_TEXTURES, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER)};
		write.dstArrayElement = index;
		write.pImageInfo = &images.back();
	}
	VkDescriptorImageInfo terraininfo{};
	if ((Shading.terrainlayers != 0) && Shading.layers_valid(Shading.terrainlayers))
	{
		auto const &target{Shading.layersentry->target};
		auto &cached{Frame.written_terrain};
		if ((cached.view != target->view()) || (cached.sampler != Shading.layersentry->sampler) || (cached.source.lock() != target))
		{
			cached = {target->view(), Shading.layersentry->sampler, target};
			terraininfo = {Shading.layersentry->sampler, target->view(), VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL};
			add_write(writes, Frame.set, vk14::bindings::RT_TERRAIN, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER).pImageInfo = &terraininfo;
		}
	}
	if (false == writes.empty())
	{
		vkUpdateDescriptorSets(m_device->handle(), static_cast<std::uint32_t>(writes.size()), writes.data(), 0, nullptr);
	}
}

void ray_tracing::build(command_stream *Commands, std::uint32_t const Slot, std::uint64_t const Value, std::uint64_t const Frame, std::vector<ray_draw> const &Draws, image_table const &Images)
{
	if ((m_device == nullptr) || (Slot >= m_frames.size()))
	{
		return;
	}
	auto &frame{m_frames[Slot]};

	compact(Commands, frame, Value);
	build_pass pass{.value = Value, .frame = Frame};
	find_structures(Draws, pass);
	updateMoved(pass);
	record_builds(Commands, frame, pass);

	shading_pass shading{.owner = *this, .images = Images, .frame = Frame};
	auto const written{write_instances(frame, Draws, pass, shading)};
	if (build_top(Commands, frame, written, Value))
	{
		build_barrier(Commands, VK_PIPELINE_STAGE_2_ACCELERATION_STRUCTURE_BUILD_BIT_KHR, VK_ACCESS_2_ACCELERATION_STRUCTURE_WRITE_BIT_KHR, VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT,
		              VK_ACCESS_2_ACCELERATION_STRUCTURE_READ_BIT_KHR);
	}

	write_set(frame, shading);

	// the structures not met for a while go
	std::erase_if(m_bottoms, [this, Frame, Value](auto const &Item) {
		auto const &structure{Item.second};
		if (structure.used + bottom_lifetime >= Frame)
		{
			return false;
		}
		retire(structure, Value);
		movedChunks.erase(Item.first);
		return true;
	});

	m_lastinstances = written;
	m_lastrecords = written;
	// none of them where there was no memory for the builds
	lastUpdated = std::min(pass.updates, static_cast<std::uint32_t>(pass.builds.size()));
	m_lastbuilt = static_cast<std::uint32_t>(pass.builds.size()) - lastUpdated;
	m_lastwaiting = pass.waiting;
	m_lasttextures = static_cast<std::uint32_t>(shading.usedtextures.size());
}

std::string ray_tracing::info() const
{
	return std::format("ray traced reflections: {} instances, {} chunks ({}), built {}, updated {}, waiting {}, textures {}", m_lastinstances, m_bottoms.size(), memory_size_string(m_bottombytes), m_lastbuilt, lastUpdated, m_lastwaiting,
	                   m_lasttextures);
}

} // namespace vk14
