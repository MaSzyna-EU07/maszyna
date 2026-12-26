/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "rendering/opengl46/opengl46geometrybank.h"

#include "utilities/Logs.h"
#include "utilities/Globals.h"
#include "gl/shader.h"

#include <algorithm>
#include <atomic>
#include <format>
#include <map>

namespace gfx {

// a vertex and an index buffer shared by banks, with the vao they're drawn with. the banks take parts of them, given back when the
// bank lets its buffers go (a chunk added or resized, the bank released); the free parts are kept by their place, joined with the
// neighbouring ones when given back
struct opengl46_geometry_page {
    // the size of a page: 4M vertices (192 MiB) and 12M indices (48 MiB). a bank larger than that gets a page of its own size
    static constexpr std::size_t VERTICES { 4u << 20 };
    static constexpr std::size_t INDICES { 12u << 20 };

    gl::buffer vertices;
    gl::buffer indices;
    gl::vao vao;
    std::size_t vertexcapacity { 0 };
    std::size_t indexcapacity { 0 };
    std::map<std::size_t, std::size_t> freevertices; // place -> count
    std::map<std::size_t, std::size_t> freeindices;
    std::size_t users { 0 }; // banks with a part of the page
    std::uint32_t id { 0 };
};

namespace {

std::vector<std::unique_ptr<opengl46_geometry_page>> &geometry_pages() {
    static std::vector<std::unique_ptr<opengl46_geometry_page>> pages;
    return pages;
}

// takes Count elements from the free parts, the first one large enough. returns: false if there's none
bool take_part( std::map<std::size_t, std::size_t> &Free, std::size_t const Count, std::size_t &Offset ) {

    if( Count == 0 ) {
        Offset = 0;
        return true;
    }
    auto part { Free.begin() };
    while( part != Free.end() ) {
        if( part->second < Count ) {
            ++part;
            continue;
        }
        Offset = part->first;
        auto const rest { part->second - Count };
        Free.erase( part );
        if( rest > 0 ) {
            Free.emplace( Offset + Count, rest );
        }
        return true;
    }
    return false;
}

// gives back Count elements from Offset, joined with the free parts next to them
void give_part( std::map<std::size_t, std::size_t> &Free, std::size_t const Offset, std::size_t const Count ) {

    if( Count == 0 ) { return; }
    auto part { Free.emplace( Offset, Count ).first };
    if( auto const next { std::next( part ) }; ( next != Free.end() ) && ( part->first + part->second == next->first ) ) {
        part->second += next->second;
        Free.erase( next );
    }
    if( part != Free.begin() ) {
        auto const previous { std::prev( part ) };
        if( previous->first + previous->second == part->first ) {
            previous->second += part->second;
            Free.erase( part );
        }
    }
}

// set when a program couldn't be had in its variant for the compact layout (opengl46_vaogeometrybank::CompactUsable()): on the render
// thread, read by the workers of the geometry streamer too
std::atomic<bool> &compactFailed() {
    static std::atomic<bool> failed { false };
    return failed;
}

// the vertices of a chunk, in either layout
std::size_t vertexCount( std::vector<glm::vec3> const &positions, std::vector<basic_vertex> const &vertices ) {
    return ( positions.empty() ? vertices.size() : positions.size() );
}

std::uint32_t next_page_id() {
    static std::uint32_t id { 0 };
    return ++id;
}

// the page with room for the vertices and the indices of a bank, their parts taken from it; nullptr when no page has it
opengl46_geometry_page *takePagePart( std::vector<std::unique_ptr<opengl46_geometry_page>> const &pages, std::size_t const vertexcount, std::size_t const indexcount, std::size_t &vertexoffset, std::size_t &indexoffset ) {
    for( auto const &candidate : pages ) {
        if( false == take_part( candidate->freevertices, vertexcount, vertexoffset ) ) { continue; }
        if( false == take_part( candidate->freeindices, indexcount, indexoffset ) ) {
            give_part( candidate->freevertices, vertexoffset, vertexcount );
            continue;
        }
        return candidate.get();
    }
    return nullptr;
}

// a new page added to the pages, large enough for the vertices and the indices of a bank, their parts taken from it
opengl46_geometry_page *makePage( std::vector<std::unique_ptr<opengl46_geometry_page>> &pages, std::size_t const vertexcount, std::size_t const indexcount, std::size_t &vertexoffset, std::size_t &indexoffset ) {
    auto newpage { std::make_unique<opengl46_geometry_page>() };
    newpage->id = next_page_id();
    newpage->vertexcapacity = std::max( opengl46_geometry_page::VERTICES, vertexcount );
    newpage->indexcapacity = std::max( opengl46_geometry_page::INDICES, indexcount );
    newpage->vao.bind();
    newpage->indices.allocate( gl::buffer::targets::ELEMENT_ARRAY_BUFFER, static_cast<GLsizeiptr>( newpage->indexcapacity * sizeof( gfx::basic_index ) ), GL_STATIC_DRAW );
    if( ::glGetError() == GL_OUT_OF_MEMORY ) {
        ErrorLog( "openGL error: out of memory; failed to create a shared geometry index buffer" );
        throw std::bad_alloc();
    }
    newpage->vao.setup_ebo( newpage->indices );
    newpage->vertices.allocate( gl::buffer::targets::ARRAY_BUFFER, static_cast<GLsizeiptr>( newpage->vertexcapacity * sizeof( gfx::basic_vertex ) ), GL_STATIC_DRAW );
    if( ::glGetError() == GL_OUT_OF_MEMORY ) {
        ErrorLog( "openGL error: out of memory; failed to create a shared geometry buffer" );
        throw std::bad_alloc();
    }
    auto &vao { newpage->vao };
    auto &buffer { newpage->vertices };
    vao.setup_attrib( buffer, 0, 3, GL_FLOAT, sizeof( basic_vertex ), offsetof( basic_vertex, position ) );
    // NOTE: normal and color streams share the data
    vao.setup_attrib( buffer, 1, 3, GL_FLOAT, sizeof( basic_vertex ), offsetof( basic_vertex, normal ) );
    vao.setup_attrib( buffer, 2, 2, GL_FLOAT, sizeof( basic_vertex ), offsetof( basic_vertex, texture ) );
    vao.setup_attrib( buffer, 3, 4, GL_FLOAT, sizeof( basic_vertex ), offsetof( basic_vertex, tangent ) );
    newpage->freevertices.emplace( 0, newpage->vertexcapacity );
    newpage->freeindices.emplace( 0, newpage->indexcapacity );
    take_part( newpage->freevertices, vertexcount, vertexoffset );
    take_part( newpage->freeindices, indexcount, indexoffset );
    auto *page { newpage.get() };
    pages.emplace_back( std::move( newpage ) );
    return page;
}

} // namespace

// opengl vao/vbo-based variant of the geometry bank

// create() subclass details
void
opengl46_vaogeometrybank::create_( gfx::geometry_handle const &Geometry ) {
    // adding a chunk means we'll be (re)building the buffer, which will fill the chunk records, amongst other things.
    // thus we don't need to initialize the values here
    m_chunkrecords.emplace_back();
    // kiss the existing buffer goodbye, new overall data size means we'll be making a new one
    delete_buffer();
}

// replace() subclass details
void
opengl46_vaogeometrybank::replace_( gfx::geometry_handle const &Geometry ) {

    auto &chunkrecord = m_chunkrecords[ Geometry.chunk - 1 ];
    chunkrecord.is_good = false;
    // a bank of the compact layout is made anew: the chunk was turned into basic_vertex before it was changed
    if( m_compact ) {
        delete_buffer();
        return;
    }
    // if the overall length of the chunk didn't change we can get away with reusing the old buffer...
    if( ( geometry_bank::chunk( Geometry ).vertices.size() != chunkrecord.vertex_count )
     || ( geometry_bank::chunk( Geometry ).userdata.empty() == chunkrecord.has_userdata ) ) {
        // ...but otherwise we'll need to allocate a new one
        // TBD: we could keep and reuse the old buffer also if the new chunk is smaller than the old one,
        // but it'd require some extra tracking and work to keep all chunks up to date; also wasting vram; may be not worth it?
        delete_buffer();
    }
}

void opengl46_vaogeometrybank::setup_buffer()
{
    if( has_buffer() ) { return; }
    // if there's no buffer, we'll have to make one
    // NOTE: this isn't exactly optimal in terms of ensuring the gfx card doesn't stall waiting for the data
    // may be better to initiate upload earlier (during update phase) and trust this effort won't go to waste
    if( true == m_chunks.empty() ) { return; }

    // the compact layout when every chunk of the bank is of it (an EU07M model, the shapes of a section); otherwise its chunks go as
    // basic_vertex. a chunk emptied (geometry_bank::erase(), the shapes of a tile let go of) is of either
    m_compact = CompactUsable() && std::ranges::all_of( m_chunks, []( geometry_chunk const &Chunk ) { return Chunk.compact() || Chunk.vertices.empty(); } );
    if( false == m_compact ) {
        for( auto &chunk : m_chunks ) {
            make_plain( chunk );
        }
    }

    std::size_t vertexcount{ 0 };
    std::size_t indexcount{ 0 };
    auto chunkiterator = m_chunks.cbegin();
	bool has_userdata{ false };
    for( auto &chunkrecord : m_chunkrecords ) {
        // fill records for all chunks, based on the chunk data
        chunkrecord.is_good = false; // if we're re-creating buffer, chunks might've been uploaded in the old one
        chunkrecord.vertex_offset = vertexcount;
        chunkrecord.vertex_count = vertexCount( chunkiterator->positions, chunkiterator->vertices );
        vertexcount += chunkrecord.vertex_count;
        chunkrecord.index_offset = indexcount;
        chunkrecord.index_count = chunkiterator->indices.size();
		chunkrecord.has_userdata = !chunkiterator->userdata.empty();
        indexcount += chunkrecord.index_count;
		has_userdata |= chunkrecord.has_userdata;
        ++chunkiterator;
    }
    // the odds for all created chunks to get replaced with empty ones are quite low, but the possibility does exist
    if( vertexcount == 0 ) { return; }

    if( Global.gfx_geometry_shared && ( false == has_userdata ) && ( false == m_compact ) ) {
        // a part of the shared buffers: of a page with room for it, or of a new one
        auto &pages { geometry_pages() };
        std::size_t vertexoffset { 0 };
        std::size_t indexoffset { 0 };
        auto *page { takePagePart( pages, vertexcount, indexcount, vertexoffset, indexoffset ) };
        if( page == nullptr ) {
            page = makePage( pages, vertexcount, indexcount, vertexoffset, indexoffset );
        }
        ++page->users;
        m_page = page;
        m_pagevertexoffset = vertexoffset;
        m_pagevertexcount = vertexcount;
        m_pageindexoffset = indexoffset;
        m_pageindexcount = indexcount;
        // the chunks lie in the shared buffers after one another, from the place of the bank
        for( auto &chunkrecord : m_chunkrecords ) {
            chunkrecord.vertex_offset += vertexoffset;
            chunkrecord.index_offset += indexoffset;
        }
        m_vertex_count = static_cast<int>( vertexcount );
        return;
    }

    if( !m_vao ) {
        m_vao.emplace();
    }
    m_vao->bind();
    // try to set up the buffers we need:
    // optional index buffer...
    if( indexcount > 0 ) {
        m_indexbuffer.emplace();
        m_indexbuffer->allocate( gl::buffer::targets::ELEMENT_ARRAY_BUFFER, indexcount * sizeof( gfx::basic_index ), GL_STATIC_DRAW );
        if( ::glGetError() == GL_OUT_OF_MEMORY ) {
            ErrorLog( "openGL error: out of memory; failed to create a geometry index buffer" );
            throw std::bad_alloc();
        }
        m_vao->setup_ebo( *m_indexbuffer );
    }
    else {
        gl::buffer::unbind( gl::buffer::targets::ELEMENT_ARRAY_BUFFER );
    }
    // ...and geometry buffer
	m_vertexbuffer.emplace();
    // NOTE: we're using static_draw since it's generally true for all we have implemented at the moment
    // GE#702: allow to specify usage hint at the object creation, and pass it here
	auto const vertex_size { vertex_stride() + ( has_userdata ? sizeof( gfx::vertex_userdata ) : 0 ) };
    m_vertexbuffer->allocate( gl::buffer::targets::ARRAY_BUFFER, static_cast<int>(vertexcount * vertex_size), GL_STATIC_DRAW );
    if( ::glGetError() == GL_OUT_OF_MEMORY ) {
        ErrorLog( "openGL error: out of memory; failed to create a geometry buffer" );
        throw std::bad_alloc();
    }
	m_vertex_count = static_cast<int>(vertexcount);

    setup_attrib();
	if(has_userdata)
		setup_userdata();
}

std::size_t
opengl46_vaogeometrybank::vertex_stride() const {

    return ( m_compact ? sizeof( glm::vec3 ) + sizeof( compact_attributes ) : sizeof( basic_vertex ) );
}

void
opengl46_vaogeometrybank::setup_attrib(size_t offset)
{
    if( m_compact ) {
        // the positions, then the attributes: the texture coordinates where basic_vertex has them, the tangent frame as a quaternion
        // of normalised shorts at a location of its own (5), which the COMPACT_VERTEX variants of the shaders read
        auto const attributes { m_vertex_count * sizeof( glm::vec3 ) + offset * sizeof( compact_attributes ) };
        m_vao->setup_attrib( *m_vertexbuffer, 0, 3, GL_FLOAT, sizeof( glm::vec3 ), static_cast<int>( offset * sizeof( glm::vec3 ) ) );
        m_vao->setup_attrib( *m_vertexbuffer, 2, 2, GL_FLOAT, sizeof( compact_attributes ), static_cast<int>( attributes + offsetof( compact_attributes, texture ) ) );
        m_vao->setup_attrib( *m_vertexbuffer, 5, 4, GL_SHORT, sizeof( compact_attributes ), static_cast<int>( attributes + offsetof( compact_attributes, qtangent ) ), true );
        return;
    }
    m_vao->setup_attrib( *m_vertexbuffer, 0, 3, GL_FLOAT, sizeof( basic_vertex ), static_cast<int>( offsetof(basic_vertex, position) + offset * sizeof( basic_vertex ) ) );
    // NOTE: normal and color streams share the data
    m_vao->setup_attrib( *m_vertexbuffer, 1, 3, GL_FLOAT, sizeof( basic_vertex ), static_cast<int>( offsetof(basic_vertex, normal) + offset * sizeof( basic_vertex ) ) );
    m_vao->setup_attrib( *m_vertexbuffer, 2, 2, GL_FLOAT, sizeof( basic_vertex ), static_cast<int>( offsetof(basic_vertex, texture) + offset * sizeof( basic_vertex ) ) );
	m_vao->setup_attrib( *m_vertexbuffer, 3, 4, GL_FLOAT, sizeof( basic_vertex ), static_cast<int>( offsetof(basic_vertex, tangent) + offset * sizeof( basic_vertex ) ) );
}

// a line for the debug panel: the pages of the shared buffers and how much of them the banks take
std::string
opengl46_vaogeometrybank::shared_info() {

    auto const &pages { geometry_pages() };
    if( pages.empty() ) { return {}; }
    std::size_t users { 0 };
    std::size_t vertices { 0 };
    std::size_t vertexcapacity { 0 };
    std::size_t indices { 0 };
    std::size_t indexcapacity { 0 };
    std::size_t parts { 0 };
    for( auto const &page : pages ) {
        users += page->users;
        vertexcapacity += page->vertexcapacity;
        indexcapacity += page->indexcapacity;
        vertices += page->vertexcapacity;
        indices += page->indexcapacity;
        for( auto const &[partoffset, partsize] : page->freevertices ) { vertices -= partsize; }
        for( auto const &[partoffset, partsize] : page->freeindices ) { indices -= partsize; }
        parts += page->freevertices.size();
    }
    auto const mib = []( std::size_t const Bytes ) { return std::format( "{} MiB", ( Bytes + ( 1u << 19 ) ) >> 20 ); };
    return std::format(
        " shared geometry buffers: {} pages, {} banks, vertices {} of {}, indices {} of {}, {} free parts\n",
        pages.size(), users, mib( vertices * sizeof( basic_vertex ) ), mib( vertexcapacity * sizeof( basic_vertex ) ),
        mib( indices * sizeof( basic_index ) ), mib( indexcapacity * sizeof( basic_index ) ), parts );
}

// binds the vao the bank is drawn with: the one of its page of the shared buffers, or its own
void
opengl46_vaogeometrybank::bind_vao() {

    if( m_page != nullptr ) { m_page->vao.bind(); }
    else                    { m_vao->bind(); }
}

// sends the data of a chunk to the buffers, unless they hold it already
void
opengl46_vaogeometrybank::upload_chunk( chunk_record &Record, geometry_chunk const &Chunk ) {

    if( Record.is_good ) { return; }
    if( m_page != nullptr ) {
        // straight to the shared buffers, without binding them: the element buffer is a part of whichever vao is bound
        if( Record.index_count > 0 ) {
            ::glNamedBufferSubData( m_page->indices.Handle(), static_cast<GLintptr>( Record.index_offset * sizeof( gfx::basic_index ) ), static_cast<GLsizeiptr>( Record.index_count * sizeof( gfx::basic_index ) ), Chunk.indices.data() );
        }
        ::glNamedBufferSubData( m_page->vertices.Handle(), static_cast<GLintptr>( Record.vertex_offset * sizeof( gfx::basic_vertex ) ), static_cast<GLsizeiptr>( Record.vertex_count * sizeof( gfx::basic_vertex ) ), Chunk.vertices.data() );
        Record.is_good = true;
        return;
    }
    m_vao->bind();
    // we may potentially need to upload new buffer data before we can draw it
    if( Record.index_count > 0 ) {
        m_indexbuffer->upload( gl::buffer::targets::ELEMENT_ARRAY_BUFFER, Chunk.indices.data(), static_cast<int>( Record.index_offset * sizeof( gfx::basic_index ) ), Record.index_count * sizeof( gfx::basic_index ) );
    }
    if( m_compact ) {
        m_vertexbuffer->upload( gl::buffer::targets::ARRAY_BUFFER, Chunk.positions.data(), static_cast<int>( Record.vertex_offset * sizeof( glm::vec3 ) ), static_cast<int>( Record.vertex_count * sizeof( glm::vec3 ) ) );
        m_vertexbuffer->upload( gl::buffer::targets::ARRAY_BUFFER, Chunk.attributes.data(),
            static_cast<int>( m_vertex_count * sizeof( glm::vec3 ) + Record.vertex_offset * sizeof( gfx::compact_attributes ) ),
            static_cast<int>( Record.vertex_count * sizeof( gfx::compact_attributes ) ) );
    }
    else {
        m_vertexbuffer->upload( gl::buffer::targets::ARRAY_BUFFER, Chunk.vertices.data(), static_cast<int>( Record.vertex_offset * sizeof( gfx::basic_vertex ) ), Record.vertex_count * sizeof( gfx::basic_vertex ) );
    }
    if( Record.has_userdata ) {
        m_vertexbuffer->upload( gl::buffer::targets::ARRAY_BUFFER, Chunk.userdata.data(),
            static_cast<int>( m_vertex_count * vertex_stride() + Record.vertex_offset * sizeof( gfx::vertex_userdata ) ),
            static_cast<int>( Record.vertex_count * sizeof( gfx::vertex_userdata ) ) );
    }
    Record.is_good = true;
}

// draw_group() subclass details
std::uint32_t
opengl46_vaogeometrybank::draw_group_() const {

    return ( m_page != nullptr ? m_page->id : 0 );
}

void opengl46_vaogeometrybank::setup_userdata(size_t offset) {
	const size_t offset_evaluated = m_vertex_count * vertex_stride() + offset * sizeof( vertex_userdata );
	m_vao->setup_attrib( *m_vertexbuffer, 4, 4, GL_FLOAT, sizeof( vertex_userdata ), static_cast<int>( offsetof(vertex_userdata, data) + offset_evaluated ) );}

bool
opengl46_vaogeometrybank::CompactUsable() {

    return false == compactFailed().load();
}

void
opengl46_vaogeometrybank::bindLayoutProgram() {

    auto *const bound { gl::program::bound() };
    if( bound == nullptr ) { return; }
    if( false == m_compact ) {
        if( auto *const full { bound->FullLayout() }; full != nullptr ) {
            full->bind();
        }
        return;
    }
    std::string reason;
    if( auto *const compact { bound->CompactLayout( reason ) }; compact != nullptr ) {
        compact->bind();
        return;
    }
    // without the variant the bank would be left out for good: the banks of the compact layout go back to basic_vertex, this one now
    if( false == compactFailed().exchange( true ) ) {
        ErrorLog( std::format( "the compact vertex variant of a program {}; EU07M models and the shapes of the scenery are drawn from basic_vertex from now on", reason ) );
    }
    delete_buffer();
    setup_buffer();
    bound->bind();
}

// draw() subclass details
// NOTE: units and stream parameters are unused, but they're part of (legacy) interface
// TBD: specialized bank/manager pair without the cruft?
std::size_t
opengl46_vaogeometrybank::draw_( gfx::geometry_handle const &Geometry, gfx::stream_units const &Units, unsigned int const Streams )
{
    setup_buffer();
    bindLayoutProgram();

    auto &chunkrecord = m_chunkrecords.at(Geometry.chunk - 1);
	// sanity check; shouldn't be needed but, eh
	if( chunkrecord.vertex_count == 0 )
		return 0;

    auto const &chunk = gfx::geometry_bank::chunk( Geometry );
    upload_chunk( chunkrecord, chunk );
    // render
    if( chunkrecord.index_count > 0 ) {
        bind_vao();
        ::glDrawRangeElementsBaseVertex(
            chunk.type,
            0, static_cast<GLuint>( chunkrecord.vertex_count ),
            static_cast<GLsizei>( chunkrecord.index_count ), GL_UNSIGNED_INT, reinterpret_cast<void const *>( chunkrecord.index_offset * sizeof( gfx::basic_index ) ),
            static_cast<GLint>( chunkrecord.vertex_offset ) );
    }
    else {
        bind_vao();
        ::glDrawArrays( chunk.type, static_cast<GLint>( chunkrecord.vertex_offset ), static_cast<GLsizei>( chunkrecord.vertex_count ) );
    }
    auto const vertexcount { ( chunkrecord.index_count > 0 ? chunkrecord.index_count : chunkrecord.vertex_count ) };
    switch( chunk.type ) {
        case GL_TRIANGLES:      { return vertexcount / 3; }
        case GL_TRIANGLE_STRIP: { return vertexcount - 2; }
        default:                { return 0; }
    }
}

// draw_instanced() subclass details — single GL instanced draw for InstanceCount instances.
// The vertex shader reads per-instance modelview from instance_ssbo[gl_BaseInstance + gl_InstanceID].
std::size_t
opengl46_vaogeometrybank::draw_instanced_( gfx::geometry_handle const &Geometry, gfx::stream_units const &Units, std::size_t const InstanceCount, std::uint32_t const BaseInstance, unsigned int const Streams )
{
    setup_buffer();
    bindLayoutProgram();

    auto &chunkrecord = m_chunkrecords.at(Geometry.chunk - 1);
    if( chunkrecord.vertex_count == 0 ) { return 0; }

    auto const &chunk = gfx::geometry_bank::chunk( Geometry );
    upload_chunk( chunkrecord, chunk );

    auto const inst_count = static_cast<GLsizei>(InstanceCount);

    if( chunkrecord.index_count > 0 ) {
        bind_vao();
        ::glDrawElementsInstancedBaseVertexBaseInstance(
            chunk.type,
            static_cast<GLsizei>( chunkrecord.index_count ), GL_UNSIGNED_INT,
            reinterpret_cast<void const *>( chunkrecord.index_offset * sizeof( gfx::basic_index ) ),
            inst_count,
            static_cast<GLint>( chunkrecord.vertex_offset ),
            BaseInstance );
    }
    else {
        bind_vao();
        ::glDrawArraysInstancedBaseInstance( chunk.type, static_cast<GLint>( chunkrecord.vertex_offset ), static_cast<GLsizei>( chunkrecord.vertex_count ), inst_count, BaseInstance );
    }

    auto const vertexcount { ( chunkrecord.index_count > 0 ? chunkrecord.index_count : chunkrecord.vertex_count ) };
    std::size_t prims = 0;
    switch( chunk.type ) {
        case GL_TRIANGLES:      prims = vertexcount / 3; break;
        case GL_TRIANGLE_STRIP: prims = ( vertexcount > 2 ? vertexcount - 2 : 0 ); break;
        default:                prims = 0; break;
    }
    return prims * InstanceCount;
}

// indirect_source() subclass details — the chunk is uploaded first if needed, as by a draw, so that an indirect draw
// command made from what this tells finds it in place
bool
opengl46_vaogeometrybank::indirect_source_( gfx::geometry_handle const &Geometry, gfx::indirect_source &Source )
{
    setup_buffer();

    auto &chunkrecord = m_chunkrecords.at(Geometry.chunk - 1);
    if( chunkrecord.vertex_count == 0 ) { return false; }

    auto const &chunk = gfx::geometry_bank::chunk( Geometry );
    upload_chunk( chunkrecord, chunk );

    Source.indexed = ( chunkrecord.index_count > 0 );
    Source.count = static_cast<std::uint32_t>( Source.indexed ? chunkrecord.index_count : chunkrecord.vertex_count );
    Source.first = static_cast<std::uint32_t>( Source.indexed ? chunkrecord.index_offset : chunkrecord.vertex_offset );
    Source.basevertex = static_cast<std::int32_t>( Source.indexed ? chunkrecord.vertex_offset : 0 );
    Source.type = chunk.type;
    return true;
}

// draw_indirect() subclass details — the command comes from the bound draw indirect buffer
void
opengl46_vaogeometrybank::draw_indirect_( gfx::geometry_handle const &Geometry, std::intptr_t const Offset, unsigned int const /*Streams*/ )
{
    setup_buffer();
    bindLayoutProgram();

    auto const &chunkrecord = m_chunkrecords.at(Geometry.chunk - 1);
    if( chunkrecord.vertex_count == 0 ) { return; }

    auto const &chunk = gfx::geometry_bank::chunk( Geometry );
    bind_vao();
    if( chunkrecord.index_count > 0 ) {
        ::glDrawElementsIndirect( chunk.type, GL_UNSIGNED_INT, reinterpret_cast<void const *>( Offset ) );
    }
    else {
        ::glDrawArraysIndirect( chunk.type, reinterpret_cast<void const *>( Offset ) );
    }
}

// draw_indirect_multi() subclass details — the commands come from the bound draw indirect buffer, the chunk tells the type
// and whether they're indexed
bool
opengl46_vaogeometrybank::draw_indirect_multi_( gfx::geometry_handle const &Geometry, std::intptr_t const Offset, std::uint32_t const Count, std::uint32_t const Stride )
{
    setup_buffer();
    bindLayoutProgram();

    // the counts of the chunks are in the commands, which may be for chunks other than this one
    if( ( false == has_buffer() ) || ( Count == 0 ) ) { return true; }

    auto const &chunkrecord = m_chunkrecords.at(Geometry.chunk - 1);
    auto const &chunk = gfx::geometry_bank::chunk( Geometry );
    bind_vao();
    if( chunkrecord.index_count > 0 ) {
        ::glMultiDrawElementsIndirect( chunk.type, GL_UNSIGNED_INT, reinterpret_cast<void const *>( Offset ), static_cast<GLsizei>( Count ), static_cast<GLsizei>( Stride ) );
    }
    else {
        ::glMultiDrawArraysIndirect( chunk.type, reinterpret_cast<void const *>( Offset ), static_cast<GLsizei>( Count ), static_cast<GLsizei>( Stride ) );
    }
    return true;
}

// draw_batch() subclass details — neighbouring non-indexed chunks of the same type are sent with a single GL call.
// The chunks are drawn in the supplied order, same as with a draw_() call for each of them.
std::size_t
opengl46_vaogeometrybank::draw_batch_( gfx::geometry_handle const *First, gfx::geometry_handle const *Last, gfx::stream_units const &Units, unsigned int const Streams )
{
    std::size_t count { 0 };

    setup_buffer();
    bindLayoutProgram();

    std::array<GLint, 64> offsets;
    std::array<GLsizei, 64> sizes;
    GLsizei pending { 0 };
    unsigned int pendingtype { 0 };

    auto const flush = [ & ]() {
        if( pending == 0 ) { return; }
        bind_vao();
        if( pending == 1 ) { ::glDrawArrays( pendingtype, offsets[ 0 ], sizes[ 0 ] ); }
        else               { ::glMultiDrawArrays( pendingtype, offsets.data(), sizes.data(), pending ); }
        pending = 0;
    };

    for( ; First != Last; ++First ) {

        auto const &chunkrecord = m_chunkrecords.at( First->chunk - 1 );
        if( ( false == chunkrecord.is_good )
         || ( chunkrecord.index_count > 0 ) ) {
            // chunks which wait for upload of their data and indexed chunks take the regular route
            flush();
            count += draw_( *First, Units, Streams );
            continue;
        }

        auto const type { gfx::geometry_bank::chunk( *First ).type };
        if( ( pending == static_cast<GLsizei>( offsets.size() ) )
         || ( ( pending > 0 ) && ( type != pendingtype ) ) ) {
            flush();
        }
        pendingtype = type;
        offsets[ pending ] = static_cast<GLint>( chunkrecord.vertex_offset );
        sizes[ pending ] = static_cast<GLsizei>( chunkrecord.vertex_count );
        ++pending;

        switch( type ) {
            case GL_TRIANGLES:      { count += chunkrecord.vertex_count / 3; break; }
            case GL_TRIANGLE_STRIP: { count += ( chunkrecord.vertex_count > 2 ? chunkrecord.vertex_count - 2 : 0 ); break; }
            default:                { break; }
        }
    }
    flush();

    return count;
}

// release () subclass details
void
opengl46_vaogeometrybank::release_() {

    delete_buffer();
}

// clear() subclass details
void
opengl46_vaogeometrybank::clear_() {

    m_chunkrecords.clear();
    delete_buffer();
}

void
opengl46_vaogeometrybank::delete_buffer() {

    if( m_page != nullptr ) {
        // the part of the shared buffers goes back; a page nobody has a part of goes, as the buffers of a bank did
        give_part( m_page->freevertices, m_pagevertexoffset, m_pagevertexcount );
        give_part( m_page->freeindices, m_pageindexoffset, m_pageindexcount );
        if( --m_page->users == 0 ) {
            auto &pages { geometry_pages() };
            auto const *const emptied { m_page };
            std::erase_if( pages, [ emptied ]( std::unique_ptr<opengl46_geometry_page> const &Page ) { return Page.get() == emptied; } );
        }
        m_page = nullptr;
        m_pagevertexoffset = 0;
        m_pagevertexcount = 0;
        m_pageindexoffset = 0;
        m_pageindexcount = 0;
    }
	m_vao.reset();
	m_vertexbuffer.reset();
    m_indexbuffer.reset();
    // NOTE: since we've deleted the buffer all chunks it held were rendered invalid as well
    // instead of clearing their state here we're delaying it until new buffer is created to avoid looping through chunk records twice
}

} // namespace gfx
