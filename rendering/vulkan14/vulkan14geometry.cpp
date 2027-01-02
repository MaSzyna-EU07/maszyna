/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "rendering/vulkan14/vulkan14geometry.h"
#include "rendering/vulkan14/vulkan14texture.h"

#include <atomic>
#include <format>
#include <numeric>

namespace vk14
{

namespace
{

// what opengl reads for the user data of a vertex without any (the attribute isn't given)
gfx::vertex_userdata const no_userdata{glm::vec4{0.f, 0.f, 0.f, 1.f}};

// the numbers the data of the banks get, unique across the banks (a bank made where another one was gets a new one)
std::uint64_t next_generation()
{
	static std::atomic<std::uint64_t> generation{0};
	return ++generation;
}

// set when a variant of a program for the compact layout didn't compile (compact_layout_failed())
std::atomic<bool> &compact_failed()
{
	static std::atomic<bool> failed{false};
	return failed;
}

} // namespace

void compact_layout_failed(std::string_view const Program, std::string_view const Reason)
{
	if (false == compact_failed().exchange(true))
	{
		log_error(std::format("the compact vertex variant of \"{}\" {}; EU07M models are drawn from basic_vertex from now on", Program, Reason));
	}
}

bool compact_layout_usable()
{
	return false == compact_failed().load();
}

VkPrimitiveTopology topology_of(unsigned int const Type)
{
	switch (Type)
	{
	case GL_POINTS:
		return VK_PRIMITIVE_TOPOLOGY_POINT_LIST;
	case GL_LINES:
		return VK_PRIMITIVE_TOPOLOGY_LINE_LIST;
	case GL_LINE_STRIP:
	case GL_LINE_LOOP:
		return VK_PRIMITIVE_TOPOLOGY_LINE_STRIP;
	case GL_TRIANGLE_STRIP:
		return VK_PRIMITIVE_TOPOLOGY_TRIANGLE_STRIP;
	case GL_TRIANGLE_FAN:
		return VK_PRIMITIVE_TOPOLOGY_TRIANGLE_FAN;
	case GL_TRIANGLES:
	default:
		return VK_PRIMITIVE_TOPOLOGY_TRIANGLE_LIST;
	}
}

std::shared_ptr<buffer> default_userdata::get(resources const &Resources, std::size_t const Count)
{
	std::scoped_lock lock(m_mutex);
	if (m_buffer && (m_count >= Count))
	{
		return m_buffer;
	}
	// the banks made before keep the smaller one they were given; twice as long each time, so few are made
	constexpr std::size_t smallest{65536};
	auto const count{std::max({Count, 2 * m_count, smallest})};
	std::vector const userdata(count, no_userdata);
	auto const bytes{static_cast<VkDeviceSize>(count * sizeof(gfx::vertex_userdata))};
	auto made{std::make_shared<buffer>()};
	if ((false == made->create(*Resources.memory, bytes, VK_BUFFER_USAGE_VERTEX_BUFFER_BIT | VK_BUFFER_USAGE_TRANSFER_DST_BIT, memory_kind::device, "default user data")) ||
	    (false == Resources.uploads->upload_buffer(made, userdata.data(), bytes)))
	{
		return nullptr;
	}
	m_buffer = std::move(made);
	m_count = count;
	return m_buffer;
}

void default_userdata::reset()
{
	std::scoped_lock lock(m_mutex);
	m_buffer.reset();
	m_count = 0;
}

vulkan14_geometrybank::~vulkan14_geometrybank()
{
	vulkan14_geometrybank::release_();
}

void vulkan14_geometrybank::create_(gfx::geometry_handle const &Geometry)
{
	// a new chunk: the buffers are made anew with it
	m_layoutdirty = true;
}

void vulkan14_geometrybank::replace_(gfx::geometry_handle const &Geometry)
{
	// a chunk of the compact layout is changed as basic_vertex (geometry_bank::make_plain()): the bank isn't of the compact layout
	// any more, its buffers are made anew
	if (m_layoutdirty || m_compact)
	{
		m_layoutdirty = true;
		return;
	}
	auto const index{Geometry.chunk - 1};
	if (index >= m_places.size())
	{
		m_layoutdirty = true;
		return;
	}
	auto const &chunk{gfx::geometry_bank::chunk(Geometry)};
	auto &place{m_places[index]};
	if ((false == place.ownuserdata) && (false == chunk.userdata.empty()))
	{
		// the first user data of the chunk: it gets a place among those which have it
		m_layoutdirty = true;
		return;
	}
	auto const loop{chunk.type == GL_LINE_LOOP};
	auto const vertexcount{static_cast<std::uint32_t>(chunk.vertices.size()) + ((loop && chunk.indices.empty() && (false == chunk.vertices.empty())) ? 1u : 0u)};
	if (auto const indexcount{static_cast<std::uint32_t>(chunk.indices.size()) + ((loop && (false == chunk.indices.empty())) ? 1u : 0u)}; (vertexcount != place.vertexcount) || (indexcount != place.indexcount))
	{
		// it doesn't fit in its place any more
		m_layoutdirty = true;
		return;
	}
	place.dirty = true;
	m_chunksdirty = true;
}

void vulkan14_geometrybank::release_()
{
	if (auto *deletions{m_resources.deletions}; (deletions != nullptr) && (m_resources.uploads != nullptr) && (m_vertices || m_userdata || m_attributes || m_indices))
	{
		deletions->push(m_resources.uploads->current_value(),
		                [vertices = std::move(m_vertices), userdata = std::move(m_userdata), defaultuserdata = std::move(m_defaultuserdata), attributes = std::move(m_attributes), indices = std::move(m_indices)]() { /* the captured objects are released here */ });
	}
	m_vertices.reset();
	m_userdata.reset();
	m_defaultuserdata.reset();
	m_attributes.reset();
	m_indices.reset();
	m_places.clear();
	m_bytes = 0;
	m_layoutdirty = true;
	m_chunksdirty = false;
}

void vulkan14_geometrybank::gpu_userdata(geometry_chunk const &Chunk, std::size_t const Count, bool const Closed, std::vector<gfx::vertex_userdata> &Userdata)
{
	auto const target{Userdata.size() + Count};
	Userdata.insert(Userdata.end(), Chunk.userdata.begin(), Chunk.userdata.begin() + std::min(Count, Chunk.userdata.size()));
	Userdata.resize(target, no_userdata);
	if (Closed)
	{
		Userdata.push_back(Chunk.userdata.empty() ? no_userdata : Chunk.userdata.front());
	}
}

void vulkan14_geometrybank::gpu_vertices(geometry_chunk const &Chunk, bool const Ownuserdata, std::vector<gfx::basic_vertex> &Vertices, std::vector<gfx::vertex_userdata> &Userdata)
{
	Vertices.insert(Vertices.end(), Chunk.vertices.begin(), Chunk.vertices.end());
	// back to the first vertex
	auto const closed{(Chunk.type == GL_LINE_LOOP) && Chunk.indices.empty() && (false == Chunk.vertices.empty())};
	if (closed)
	{
		Vertices.push_back(Chunk.vertices.front());
	}
	if (Ownuserdata)
	{
		gpu_userdata(Chunk, Chunk.vertices.size(), closed, Userdata);
	}
}

void vulkan14_geometrybank::gpu_compact(geometry_chunk const &Chunk, bool const Ownuserdata, gfx::position_array &Positions, gfx::compact_array &Attributes, std::vector<gfx::vertex_userdata> &Userdata)
{
	Positions.insert(Positions.end(), Chunk.positions.begin(), Chunk.positions.end());
	Attributes.insert(Attributes.end(), Chunk.attributes.begin(), Chunk.attributes.end());
	// back to the first vertex
	auto const closed{(Chunk.type == GL_LINE_LOOP) && Chunk.indices.empty() && (false == Chunk.positions.empty())};
	if (closed)
	{
		Positions.push_back(Chunk.positions.front());
		Attributes.push_back(Chunk.attributes.front());
	}
	if (Ownuserdata)
	{
		gpu_userdata(Chunk, Chunk.positions.size(), closed, Userdata);
	}
}

void vulkan14_geometrybank::reserve_build(std::vector<gfx::basic_vertex> &Vertices, gfx::position_array &Positions, gfx::compact_array &Attributes, std::vector<gfx::vertex_userdata> &Userdata,
                                          std::vector<gfx::basic_index> &Indices) const
{
	// one more of each for a line loop closed (gpu_vertices())
	auto vertices{chunks().size()};
	auto indices{chunks().size()};
	std::size_t userdata{0};
	for (auto const &chunk : chunks())
	{
		auto const count{m_compact ? chunk.positions.size() : chunk.vertices.size()};
		vertices += count;
		indices += chunk.indices.size();
		userdata += (chunk.userdata.empty() ? 0 : count + 1);
	}
	Userdata.reserve(userdata);
	if (indices > chunks().size())
	{
		Indices.reserve(indices);
	}
	if (m_compact)
	{
		Positions.reserve(vertices);
		Attributes.reserve(vertices);
	}
	else
	{
		Vertices.reserve(vertices);
	}
}

bool vulkan14_geometrybank::build()
{
	// there was no memory for the buffers a moment ago: tried again after a while, not by every draw of every chunk of the bank
	if (m_failed && (std::chrono::steady_clock::now() - m_failedat < std::chrono::seconds{1}))
	{
		return false;
	}
	release_();

	// the compact layout when every chunk of the bank is of it (an EU07M model); otherwise its chunks go as basic_vertex. a chunk emptied
	// (geometry_bank::erase(), the shapes of a tile let go of) is of either
	m_compact = compact_layout_usable() && (false == chunks().empty()) && std::ranges::all_of(chunks(), [](geometry_chunk const &Chunk) { return Chunk.compact() || Chunk.vertices.empty(); });
	if (false == m_compact)
	{
		for (auto &chunk : chunks())
		{
			make_plain(chunk);
		}
	}
	// the chunks with user data go first, so that its buffer ends with the last of them: most of the vertices have none
	std::vector<std::size_t> order(chunks().size());
	std::iota(order.begin(), order.end(), std::size_t{0});
	std::ranges::stable_partition(order, [this](std::size_t const Index) { return false == chunks()[Index].userdata.empty(); });
	std::vector<gfx::basic_vertex> vertices;
	gfx::position_array positions;
	gfx::compact_array attributes;
	std::vector<gfx::vertex_userdata> userdata;
	std::vector<gfx::basic_index> indices;
	reserve_build(vertices, positions, attributes, userdata, indices);
	m_places.resize(chunks().size());
	auto const vertexcount = [this, &vertices, &positions]() { return static_cast<std::uint32_t>(m_compact ? positions.size() : vertices.size()); };
	for (auto const i : order)
	{
		auto const &chunk{chunks()[i]};
		auto &place{m_places[i]};
		place.ownuserdata = (false == chunk.userdata.empty());
		place.vertexfirst = vertexcount();
		place.indexfirst = static_cast<std::uint32_t>(indices.size());
		if (m_compact)
		{
			gpu_compact(chunk, place.ownuserdata, positions, attributes, userdata);
		}
		else
		{
			gpu_vertices(chunk, place.ownuserdata, vertices, userdata);
		}
		place.vertexcount = vertexcount() - place.vertexfirst;
		indices.insert(indices.end(), chunk.indices.begin(), chunk.indices.end());
		if ((chunk.type == GL_LINE_LOOP) && (false == chunk.indices.empty()))
		{
			indices.push_back(chunk.indices.front());
		}
		place.indexcount = static_cast<std::uint32_t>(indices.size()) - place.indexfirst;
		place.dirty = false;
		place.generation = next_generation();
	}
	m_layoutdirty = false;
	m_chunksdirty = false;
	if (vertexcount() == 0)
	{
		return false;
	}
	if (auto const made{m_compact ? make_buffers(positions.data(), positions.size() * sizeof(glm::vec3), userdata, &attributes, indices)
	                              : make_buffers(vertices.data(), vertices.size() * sizeof(gfx::basic_vertex), userdata, nullptr, indices)};
	    false == made)
	{
		if (false == m_failed)
		{
			log_error(std::format("no memory for the geometry of a bank of {} vertices, trying again every second", vertexcount()));
		}
		release_();
		// room for it made by letting go of textures (RelieveMemory())
		m_resources.pending->missingBytes += vertexcount() * sizeof(gfx::basic_vertex) + userdata.size() * sizeof(gfx::vertex_userdata) + indices.size() * sizeof(gfx::basic_index);
		// tried again when it's drawn after a while
		m_layoutdirty = true;
		m_failed = true;
		m_failedat = std::chrono::steady_clock::now();
		return false;
	}
	m_failed = false;
	return true;
}

bool vulkan14_geometrybank::make_buffers(void const *Vertices, VkDeviceSize const VertexBytes, std::vector<gfx::vertex_userdata> const &Userdata, gfx::compact_array const *Attributes,
                                         std::vector<gfx::basic_index> const &Indices)
{
	auto const &memory{*m_resources.memory};
	auto &uploads{*m_resources.uploads};
	// with the ray tracing the vertices and the indices are built into acceleration structures, and the shading reads them
	auto const raytracing{m_resources.raytracing ? (VK_BUFFER_USAGE_SHADER_DEVICE_ADDRESS_BIT | VK_BUFFER_USAGE_ACCELERATION_STRUCTURE_BUILD_INPUT_READ_ONLY_BIT_KHR) : 0};
	auto const make = [this, &memory, &uploads, raytracing](std::shared_ptr<buffer> &Buffer, void const *Data, VkDeviceSize const Size, VkBufferUsageFlags const Usage, char const *Name) {
		Buffer = std::make_shared<buffer>();
		if ((false == Buffer->create(memory, Size, Usage | VK_BUFFER_USAGE_TRANSFER_DST_BIT | raytracing, memory_kind::device, Name)) || (false == uploads.upload_buffer(Buffer, Data, Size)))
		{
			Buffer.reset();
			return false;
		}
		m_bytes += Size;
		return true;
	};
	// the vertices of the plain layout of the bank of the skinned geometry are written by the skinning in a compute shader
	// (vulkan14skinning.cpp)
	VkBufferUsageFlags vertexusage{VK_BUFFER_USAGE_VERTEX_BUFFER_BIT};
	if (m_skinned && (Attributes == nullptr))
	{
		vertexusage |= VK_BUFFER_USAGE_STORAGE_BUFFER_BIT;
	}
	auto ok{make(m_vertices, Vertices, VertexBytes, vertexusage, Attributes != nullptr ? "geometry positions" : "geometry vertices")};
	if (auto const count{VertexBytes / (Attributes != nullptr ? sizeof(glm::vec3) : sizeof(gfx::basic_vertex))}; ok && (Userdata.size() < count))
	{
		m_defaultuserdata = m_resources.defaultuserdata->get(m_resources, count);
		ok = (m_defaultuserdata != nullptr);
	}
	if (ok && (false == Userdata.empty()))
	{
		ok = make(m_userdata, Userdata.data(), Userdata.size() * sizeof(gfx::vertex_userdata), VK_BUFFER_USAGE_VERTEX_BUFFER_BIT, "geometry user data");
	}
	if (ok && (Attributes != nullptr))
	{
		ok = make(m_attributes, Attributes->data(), Attributes->size() * sizeof(gfx::compact_attributes), VK_BUFFER_USAGE_VERTEX_BUFFER_BIT, "geometry attributes");
	}
	if (ok && (false == Indices.empty()))
	{
		ok = make(m_indices, Indices.data(), Indices.size() * sizeof(gfx::basic_index), VK_BUFFER_USAGE_INDEX_BUFFER_BIT, "geometry indices");
	}
	return ok;
}

void vulkan14_geometrybank::update()
{
	m_chunksdirty = false;
	// a bank of the compact layout is made anew when a chunk changes (replace_())
	if ((false == bool(m_vertices)) || m_compact)
	{
		return;
	}
	std::vector<gfx::basic_vertex> vertices;
	std::vector<gfx::vertex_userdata> userdata;
	std::vector<gfx::basic_index> indices;
	std::vector<std::pair<VkDeviceSize, VkDeviceSize>> vertexparts;
	std::vector<std::pair<VkDeviceSize, VkDeviceSize>> userdataparts;
	std::vector<std::pair<VkDeviceSize, VkDeviceSize>> indexparts;
	for (std::size_t i = 0; i < m_places.size(); ++i)
	{
		auto &place{m_places[i]};
		if (false == place.dirty)
		{
			continue;
		}
		place.dirty = false;
		place.generation = next_generation();
		auto const &chunk{chunks()[i]};
		gpu_vertices(chunk, place.ownuserdata, vertices, userdata);
		vertexparts.emplace_back(place.vertexfirst * sizeof(gfx::basic_vertex), place.vertexcount * sizeof(gfx::basic_vertex));
		if (place.ownuserdata)
		{
			userdataparts.emplace_back(place.vertexfirst * sizeof(gfx::vertex_userdata), place.vertexcount * sizeof(gfx::vertex_userdata));
		}
		if ((place.indexcount > 0) && m_indices)
		{
			indices.insert(indices.end(), chunk.indices.begin(), chunk.indices.end());
			if (chunk.type == GL_LINE_LOOP)
			{
				indices.push_back(chunk.indices.front());
			}
			indexparts.emplace_back(place.indexfirst * sizeof(gfx::basic_index), place.indexcount * sizeof(gfx::basic_index));
		}
	}
	auto &uploads{*m_resources.uploads};
	if (false == vertices.empty())
	{
		uploads.upload_buffer(m_vertices, vertices.data(), vertices.size() * sizeof(gfx::basic_vertex), vertexparts);
	}
	if (false == userdata.empty())
	{
		uploads.upload_buffer(m_userdata, userdata.data(), userdata.size() * sizeof(gfx::vertex_userdata), userdataparts);
	}
	if (false == indices.empty())
	{
		uploads.upload_buffer(m_indices, indices.data(), indices.size() * sizeof(gfx::basic_index), indexparts);
	}
}

bool vulkan14_geometrybank::source(gfx::geometry_handle const &Geometry, chunk_source &Source)
{
	if ((Geometry.chunk == 0) || (Geometry.chunk > chunks().size()))
	{
		return false;
	}
	// a streamed bank without its data draws nothing meanwhile; it's asked of the streamer
	if (false == ready())
	{
		return false;
	}
	std::scoped_lock lock(build_mutex());
	// a bank of the compact layout whose programs can't be had is made anew of basic_vertex
	if (m_layoutdirty || (m_compact && (false == compact_layout_usable())))
	{
		build();
	}
	else if (m_chunksdirty)
	{
		update();
	}
	auto const index{Geometry.chunk - 1};
	if ((false == bool(m_vertices)) || (index >= m_places.size()))
	{
		return false;
	}
	auto const &place{m_places[index]};
	Source.vertices = m_vertices->handle();
	auto const &userdata{place.ownuserdata ? m_userdata : m_defaultuserdata};
	Source.userdata = (userdata ? userdata->handle() : VK_NULL_HANDLE); // none for an empty chunk
	Source.compact = m_compact && m_attributes;
	Source.attributes = Source.compact ? m_attributes->handle() : VK_NULL_HANDLE;
	Source.topology = topology_of(chunks()[index].type);
	Source.vertexfirst = place.vertexfirst;
	Source.vertexcount = place.vertexcount;
	Source.generation = place.generation;
	if (m_resources.raytracing)
	{
		Source.vertex_address = m_vertices->address();
		Source.attribute_address = (Source.compact ? m_attributes->address() : 0);
		Source.index_address = (m_indices ? m_indices->address() : 0);
	}
	if (place.indexcount > 0)
	{
		Source.indices = m_indices->handle();
		Source.count = place.indexcount;
		Source.first = place.indexfirst;
		Source.basevertex = static_cast<std::int32_t>(place.vertexfirst);
	}
	else
	{
		Source.indices = VK_NULL_HANDLE;
		Source.count = place.vertexcount;
		Source.first = place.vertexfirst;
		Source.basevertex = 0;
	}
	return Source.count > 0;
}

bool vulkan14_geometrybank::indirect_source_(gfx::geometry_handle const &Geometry, gfx::indirect_source &Source)
{
	chunk_source chunk;
	if (false == source(Geometry, chunk))
	{
		return false;
	}
	Source.count = chunk.count;
	Source.first = chunk.first;
	Source.basevertex = chunk.basevertex;
	Source.indexed = (chunk.indices != VK_NULL_HANDLE);
	Source.type = chunks()[Geometry.chunk - 1].type;
	return true;
}

} // namespace vk14
