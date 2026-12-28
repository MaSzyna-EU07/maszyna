/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the geometry banks of the opengl renderer and the draws of their chunks

#include "stdafx.h"
#include "rendering/opengl46/opengl46renderer.h"
#include "model/AnimModel.h"
#include "rendering/common/memoryreport.h"
#include "rendering/opengl46/opengl46geometrybank.h"
#include "utilities/Globals.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <iterator>
#include <limits>
#include <memory>
#include <string>
#include <utility>
#include <vector>

// geometry methods
// creates a new geometry bank. returns: handle to the bank or NULL
gfx::geometrybank_handle opengl46_renderer::Create_Bank()
{
        return m_geometry.register_bank(std::make_unique<gfx::opengl46_vaogeometrybank>());
}

// creates a new indexed geometry chunk of specified type from supplied data, in specified bank. returns: handle to the chunk or NULL
gfx::geometry_handle opengl46_renderer::Insert(gfx::index_array &Indices, gfx::vertex_array &Vertices, gfx::userdata_array &Userdata, gfx::geometrybank_handle const &Geometry, int const Type)
{
    // NOTE: we expect indexed geometry to come with calculated tangents
    return m_geometry.create_chunk( Indices, Vertices, Userdata, Geometry, Type );
}

// creates a new geometry chunk of specified type from supplied data, in specified bank. returns: handle to the chunk or NULL
gfx::geometry_handle opengl46_renderer::Insert(gfx::vertex_array &Vertices, gfx::userdata_array &Userdata, gfx::geometrybank_handle const &Geometry, int const Type)
{
	gfx::calculate_tangents(Vertices, gfx::index_array(), Type);

	return m_geometry.create_chunk(Vertices, Userdata, Geometry, Type);
}

gfx::geometry_handle opengl46_renderer::Insert_Compact(gfx::index_array &Indices, gfx::position_array &Positions, gfx::compact_array &Attributes, gfx::userdata_array &Userdata, gfx::geometrybank_handle const &Geometry, int const Type)
{
	return m_geometry.create_chunk_compact(Indices, Positions, Attributes, Userdata, Geometry, Type);
}

bool opengl46_renderer::Keeps_Compact() const
{
	return gfx::opengl46_vaogeometrybank::CompactUsable();
}

// the streaming of the geometry (modelstreaming): the banks of the streamed models get their data as basic_vertex, made by the threads
// of the streamer
std::vector<std::string> opengl46_renderer::Memory_Lines()
{
	return gfx::memory_report( &m_textures, m_geometry );
}

bool opengl46_renderer::Streams_Geometry() const
{
	// only the models of the .ng3d files are streamed: with modelformat legacy there's nothing to stream
	return Global.modelformat_eu07m && Global.modelstreaming;
}

void opengl46_renderer::Stream_Bank( gfx::geometrybank_handle const &Bank, std::shared_ptr<gfx::geometry_source const> Source )
{
	m_geometry.stream( Bank, std::move( Source ) );
}

gfx::geometry_handle opengl46_renderer::Insert_Streamed( gfx::geometrybank_handle const &Bank, int const Type )
{
	return m_geometry.create_chunk_streamed( Bank, Type );
}

void opengl46_renderer::Pin_Bank( gfx::geometrybank_handle const &Bank )
{
	m_geometry.pin( Bank );
}

void opengl46_renderer::Touch_Bank( gfx::geometrybank_handle const &Bank, float const Priority )
{
	m_geometry.touch( Bank, Priority );
}

bool opengl46_renderer::Streams_Banks() const
{
	return true;
}

bool opengl46_renderer::Bank_Settled( gfx::geometrybank_handle const &Bank, float const Priority )
{
	return m_geometry.settled( Bank, Priority );
}

bool opengl46_renderer::Supply_Bank( gfx::geometrybank_handle const &Bank, gfx::bank_data &Data )
{
	return m_geometry.supply( Bank, Data );
}

// replaces data of specified chunk with the supplied vertex data, starting from specified offset
bool opengl46_renderer::Replace(gfx::vertex_array &Vertices, gfx::userdata_array &Userdata, gfx::geometry_handle const &Geometry, int const Type, const std::size_t Offset)
{
	gfx::calculate_tangents(Vertices, gfx::index_array(), Type);

	m_chunkspheres.erase(static_cast<std::uint64_t>(Geometry));
	return m_geometry.replace(Vertices, Userdata, Geometry, Offset);
}

// replaces the index and the vertex data of specified indexed chunk with the supplied data of the same counts
bool opengl46_renderer::Replace_Indexed(gfx::index_array &Indices, gfx::vertex_array &Vertices, gfx::userdata_array &Userdata, gfx::geometry_handle const &Geometry)
{
	// NOTE: we expect indexed geometry to come with calculated tangents
	m_chunkspheres.erase(static_cast<std::uint64_t>(Geometry));
	return m_geometry.replace(Indices, Vertices, Userdata, Geometry);
}

// adds supplied vertex data at the end of specified chunk
bool opengl46_renderer::Append(gfx::vertex_array &Vertices, gfx::userdata_array &Userdata, gfx::geometry_handle const &Geometry, int const Type)
{
	gfx::calculate_tangents(Vertices, gfx::index_array(), Type);

	m_chunkspheres.erase(static_cast<std::uint64_t>(Geometry));
	return m_geometry.append(Vertices, Userdata, Geometry);
}

void opengl46_renderer::Erase(gfx::geometry_handle const &Geometry)
{
	m_chunkspheres.erase(static_cast<std::uint64_t>(Geometry));
	m_geometry.erase(Geometry);
}

void opengl46_renderer::ClearBank(gfx::geometrybank_handle const &Bank)
{
	m_geometry.clear(Bank);
}

// provides direct access to index data of specfied chunk
gfx::index_array const & opengl46_renderer::Indices(gfx::geometry_handle const &Geometry) const 
{
    return m_geometry.indices(Geometry);
}

// provides direct access to vertex data of specfied chunk
gfx::vertex_array const &opengl46_renderer::Vertices(gfx::geometry_handle const &Geometry) const
{
	return m_geometry.vertices(Geometry);
}

gfx::userdata_array const &opengl46_renderer::UserData(const gfx::geometry_handle &Geometry) const
{
	return m_geometry.userdata(Geometry);
}

int opengl46_renderer::Primitive(gfx::geometry_handle const &Geometry) const
{
	auto const primitive{m_geometry.primitive(Geometry)};
	return primitive == gfx::geometry_bank::no_primitive ? -1 : static_cast<int>(primitive);
}

void opengl46_renderer::Update_AnimModel(TAnimModel *model) const
{
	model->RaAnimate(m_framestamp);
}

void opengl46_renderer::Draw_Geometry(std::vector<gfx::geometrybank_handle>::iterator begin, std::vector<gfx::geometrybank_handle>::iterator end)
{
	if (begin == end)
	{
		return;
	}
	// the handles are handed over as a whole, so chunks kept in the same bank can be drawn with fewer calls
	auto const *first{std::to_address(begin)};
	m_geometry.draw_batch(first, first + std::distance(begin, end));
}

void opengl46_renderer::Draw_Geometry(const gfx::geometrybank_handle &handle)
{
	m_geometry.draw(handle);
}

void opengl46_renderer::draw(const gfx::geometry_handle &handle)
{
	model_ubs.set_modelview(OpenGLMatrices.data(GL_MODELVIEW));
	if( m_indirectrecording ) {
		// the walk of Render_Instances_Indirect(): the draw is made later, from the gpu culling, with this state
		Record_Indirect_Draw( handle );
		return;
	}
	if( m_scenerecording ) {
		// the recorded walk of Render_Scene_Depth(): the depth pass and the colour pass draw it later, with this state
		Record_Scene_Draw( { &handle, 1 }, false );
		return;
	}
	if( ( m_scenedepthpass || m_cabprobepass ) && ( false == Scene_Depth_Draws( handle ) ) ) {
		return;
	}
	model_ubo->update(model_ubs);

	if( m_current_instance_count > 0 ) {
		// inside Render_Instanced(): one GL instanced draw replaces what would
		// otherwise be N regular draws (one per instance) at this submodel
		m_geometry.draw_instanced( handle, m_current_instance_count, m_current_instance_base );
	}
	else {
		m_geometry.draw( handle );
	}
}

void opengl46_renderer::draw(std::vector<gfx::geometrybank_handle>::iterator it, std::vector<gfx::geometrybank_handle>::iterator end)
{
	model_ubs.set_modelview(OpenGLMatrices.data(GL_MODELVIEW));
	if( m_scenerecording ) {
		if( it != end ) {
			Record_Scene_Draw( { it, end }, true );
		}
		return;
	}
	if( ( m_scenedepthpass || m_cabprobepass ) && ( ( it == end ) || ( false == Scene_Depth_Draws( *it ) ) ) ) {
		return;
	}
	model_ubo->update(model_ubs);

	Draw_Geometry(it, end);
}

// places supplied modelview matrices in the instance buffer of the frame. returns: base instance of the first of them
std::uint32_t opengl46_renderer::Upload_Instance_Modelviews( glm::mat4 const *Modelviews, std::size_t const Count )
{
	auto const generation { m_instancestream->generation() };
	auto const offset { m_instancestream->push( Modelviews, static_cast<GLsizeiptr>( Count * sizeof( glm::mat4 ) ) ) };
	if( m_instancestream->generation() != generation ) {
		// the draws issued with the replaced buffer keep it until the gpu is done with them. the new one starts with identity
		Bind_Instance_Stream();
	}
	return static_cast<std::uint32_t>( offset / static_cast<GLintptr>( sizeof( glm::mat4 ) ) );
}

std::uint32_t opengl46_renderer::Reserve_Instance_Modelviews( std::size_t const Count )
{
	auto const generation { m_instancestream->generation() };
	auto const offset { m_instancestream->reserve( static_cast<GLsizeiptr>( Count * sizeof( glm::mat4 ) ) ) };
	if( m_instancestream->generation() != generation ) {
		Bind_Instance_Stream();
	}
	return static_cast<std::uint32_t>( offset / static_cast<GLintptr>( sizeof( glm::mat4 ) ) );
}

void opengl46_renderer::Bind_Instance_Stream() const
{
	GLuint const buffer { m_instancestream->buffer() };
	::glBindBuffersBase( GL_SHADER_STORAGE_BUFFER, gl::INSTANCE_SSBO_BINDING, 1, &buffer );
}

glm::vec4 const &opengl46_renderer::Chunk_Sphere( gfx::geometry_handle const &Geometry )
{
	auto const key { static_cast<std::uint64_t>( Geometry ) };
	if( auto const lookup { m_chunkspheres.find( key ) }; lookup != m_chunkspheres.end() ) {
		return lookup->second;
	}
	glm::vec4 sphere { 0.f, 0.f, 0.f, -1.f };
	if( auto const &vertices { m_geometry.vertices( Geometry ) }; false == vertices.empty() ) {
		glm::vec3 low { std::numeric_limits<float>::max() };
		glm::vec3 high { std::numeric_limits<float>::lowest() };
		for( auto const &vertex : vertices ) {
			low = glm::min( low, vertex.position );
			high = glm::max( high, vertex.position );
		}
		glm::vec3 const centre { ( low + high ) * 0.5f };
		auto radius { 0.f };
		for( auto const &vertex : vertices ) {
			radius = std::max( radius, glm::length2( vertex.position - centre ) );
		}
		sphere = glm::vec4{ centre, std::sqrt( radius ) };
	}
	return m_chunkspheres.try_emplace( key, sphere ).first->second;
}
