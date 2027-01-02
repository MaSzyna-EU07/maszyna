/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "rendering/geometrybank.h"
#include "rendering/geometrystreamer.h"
#include "rendering/common/walksync.h"
#include "model/vertex.h"

#include "scene/sn_utils.h"
#include "utilities/Logs.h"
#include "utilities/Globals.h"

#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <limits>
#include <ranges>
#include <tuple>
#include <utility>

namespace gfx {

basic_vertex basic_vertex::convert(world_vertex const &world, glm::dvec3 const& origin)
{
	basic_vertex vertex{};
	vertex.position = static_cast<glm::vec3>(world.position - origin);
	vertex.normal = world.normal;
	vertex.texture = world.texture;
	return vertex;
}

world_vertex basic_vertex::to_world(const glm::dvec3 &origin) const
{
	world_vertex vertex{};

	vertex.position = static_cast<glm::dvec3>(position) + origin;
	vertex.normal = normal;
	vertex.texture = texture;

	return vertex;
}

void
basic_vertex::serialize( std::ostream &s, bool const Tangent ) const {

    sn_utils::s_vec3( s, position );
    sn_utils::s_vec3( s, normal );
    sn_utils::ls_float32( s, texture.x );
    sn_utils::ls_float32( s, texture.y );
    if( Tangent ) {
        sn_utils::s_vec4( s, tangent );
    }
}

void
basic_vertex::deserialize( std::istream &s, bool const Tangent ) {

    position = sn_utils::d_vec3( s );
    normal = sn_utils::d_vec3( s );
    texture.x = sn_utils::ld_float32( s );
    texture.y = sn_utils::ld_float32( s );
    if( Tangent ) {
        tangent = sn_utils::d_vec4( s );
    }
}

void
basic_vertex::serialize_packed( std::ostream &s, bool const Tangent ) const {

    sn_utils::ls_uint64( s, glm::packHalf4x16( { position, 0.f } ) );
    sn_utils::ls_uint32( s, glm::packSnorm3x10_1x2( { normal, 0.f } ) );
    sn_utils::ls_uint16( s, glm::packHalf1x16( texture.x ) );
    sn_utils::ls_uint16( s, glm::packHalf1x16( texture.y ) );
    if( Tangent ) {
        sn_utils::ls_uint32( s, glm::packSnorm3x10_1x2( tangent ) );
    }
}

void
basic_vertex::deserialize_packed( std::istream &s, bool const Tangent ) {

    position = glm::unpackHalf4x16( sn_utils::ld_uint64( s ) );
    normal = glm::unpackSnorm3x10_1x2( sn_utils::ld_uint32( s ) );
    texture.x = glm::unpackHalf1x16( sn_utils::ld_uint16( s ) );
    texture.y = glm::unpackHalf1x16( sn_utils::ld_uint16( s ) );
    if( Tangent ) {
        tangent = glm::unpackSnorm3x10_1x2( sn_utils::ld_uint32( s ) );
    }
}

namespace {

// the tangent of a vertex across its normal, from the direction the texture of its faces runs in
glm::vec3 tangent_across( glm::vec3 const &Normal, glm::vec3 const &Texture ) {

    if( auto const tangent { Texture - Normal * glm::dot( Normal, Texture ) };
        glm::dot( tangent, tangent ) > 1e-12f ) {
        return tangent;
    }
    // the texture of the faces gives the vertex no direction, as where they all have one spot of it like the cut ends of the rails;
    // normalized, nothing would be NaN and the pixels black whatever the light and fog, any direction across the normal does
    if( auto const tangent { glm::cross( Normal, ( std::abs( Normal.x ) < 0.9f ? glm::vec3 { 1.f, 0.f, 0.f } : glm::vec3 { 0.f, 1.f, 0.f } ) ) };
        glm::dot( tangent, tangent ) > 1e-12f ) {
        return tangent;
    }
    return { 1.f, 0.f, 0.f };
}

} // namespace

// based on
// Lengyel, Eric. “Computing Tangent Space Basis Vectors for an Arbitrary Mesh”.
// Terathon Software, 2001. http://terathon.com/code/tangent.html
void calculate_tangents(vertex_array &vertices, index_array const &indices, int const type)
{
    size_t vertex_count = vertices.size();

    if (!vertex_count || vertices[0].tangent.w != 0.0f)
        return;

    size_t triangle_count;
    size_t tri_count_base = indices.empty() ? vertex_count : indices.size();

    if (type == GL_TRIANGLES)
        triangle_count = tri_count_base / 3;
    else if (type == GL_TRIANGLE_STRIP)
        triangle_count = tri_count_base - 2;
    else if (type == GL_TRIANGLE_FAN)
        triangle_count = tri_count_base - 2;
    else
        return;

    std::vector<glm::vec3> tan(vertex_count * 2);

    for (size_t a = 0; a < triangle_count; a++)
    {
        size_t i1;
        size_t i2;
        size_t i3;
        if (type == GL_TRIANGLES)
        {
            i1 = a * 3;
            i2 = a * 3 + 1;
            i3 = a * 3 + 2;
        }
        else if (type == GL_TRIANGLE_STRIP)
        {
            if (a % 2 == 0)
            {
                i1 = a;
                i2 = a + 1;
            }
            else
            {
                i1 = a + 1;
                i2 = a;
            }
            i3 = a + 2;
        }
        else if (type == GL_TRIANGLE_FAN)
        {
            i1 = 0;
            i2 = a + 1;
            i3 = a + 2;
        }

        if (!indices.empty()) {
            i1 = indices[i1];
            i2 = indices[i2];
            i3 = indices[i3];
        }

        const glm::vec3 &v1 = vertices[i1].position;
        const glm::vec3 &v2 = vertices[i2].position;
        const glm::vec3 &v3 = vertices[i3].position;

        const glm::vec2 &w1 = vertices[i1].texture;
        const glm::vec2 &w2 = vertices[i2].texture;
        const glm::vec2 &w3 = vertices[i3].texture;

        float x1 = v2.x - v1.x;
        float x2 = v3.x - v1.x;
        float y1 = v2.y - v1.y;
        float y2 = v3.y - v1.y;
        float z1 = v2.z - v1.z;
        float z2 = v3.z - v1.z;

        float s1 = w2.x - w1.x;
        float s2 = w3.x - w1.x;
        float t1 = w2.y - w1.y;
        float t2 = w3.y - w1.y;

		float ri = (s1 * t2 - s2 * t1);
		if (ri == 0.0f) {
			//ErrorLog("Bad model: failed to generate tangent vectors for vertices: " +
			//         std::to_string(i1) + ", " + std::to_string(i2) + ", " + std::to_string(i3));
			// useless error, as we don't have name of problematic model here
			// why does it happen?
			ri = 1.0f;
		}

		float r = 1.0f / ri;
        glm::vec3 sdir((t2 * x1 - t1 * x2) * r, (t2 * y1 - t1 * y2) * r,
            (t2 * z1 - t1 * z2) * r);
        glm::vec3 tdir((s1 * x2 - s2 * x1) * r, (s1 * y2 - s2 * y1) * r,
            (s1 * z2 - s2 * z1) * r);

        tan[i1] += sdir;
        tan[i2] += sdir;
        tan[i3] += sdir;

        tan[vertex_count + i1] += tdir;
        tan[vertex_count + i2] += tdir;
        tan[vertex_count + i3] += tdir;
    }

    for (size_t a = 0; a < vertex_count; a++)
    {
        const glm::vec3 &n = vertices[a].normal;
        const glm::vec3 &t = tan[a];
        const glm::vec3 &t2 = tan[vertex_count + a];

        vertices[a].tangent =
            glm::vec4(
                glm::normalize( tangent_across( n, t ) ),
                (glm::dot(glm::cross(n, t), t2) < 0.0F) ?
                   -1.0F :
                    1.0F);
    }
}

void repair_tangents( vertex_array &Vertices ) {

    for( auto &vertex : Vertices ) {
        auto const stored { glm::vec3 { vertex.tangent } };
        // what the vertex shader makes of it; false for a NaN as well
        if( auto const across { stored - vertex.normal * glm::dot( vertex.normal, stored ) };
            ( glm::dot( across, across ) > 1e-12f ) && std::isfinite( glm::dot( stored, stored ) ) ) {
            continue;
        }
        vertex.tangent = glm::vec4 {
            glm::normalize( tangent_across( vertex.normal, glm::vec3 { 0.f } ) ),
            ( vertex.tangent.w < 0.f ? -1.f : 1.f ) };
    }
}

std::vector<int> vertices_at_same_place( vertex_array const &Vertices, std::size_t const Count ) {

    std::vector next( Count, -1 );
    // the vertices ordered by their places, the ones of a place by their numbers
    std::vector<int> order;
    order.reserve( Count );
    for( std::size_t idx = 0; idx < Count; ++idx ) {
        // a place which isn't a number equals no other, and would break the ordering
        if( false == glm::any( glm::isnan( Vertices[ idx ].position ) ) ) {
            order.emplace_back( static_cast<int>( idx ) );
        }
    }
    std::ranges::sort( order, [ &Vertices ]( int const Left, int const Right ) {
        auto const &left { Vertices[ Left ].position };
        auto const &right { Vertices[ Right ].position };
        return std::tie( left.x, left.y, left.z, Left ) < std::tie( right.x, right.y, right.z, Right ); } );
    for( std::size_t idx = 1; idx < order.size(); ++idx ) {
        if( Vertices[ order[ idx - 1 ] ].position == Vertices[ order[ idx ] ].position ) {
            next[ order[ idx - 1 ] ] = order[ idx ];
        }
    }
    return next;
}

void calculate_indices( index_array &Indices, vertex_array &Vertices, userdata_array &Userdata, float tolerancescale ) {

    Indices.resize( Vertices.size() );
    std::iota( std::begin( Indices ), std::end( Indices ), 0 );
    // gather instances of used vertices, replace the original vertex bank with it after you're done
    vertex_array indexedvertices{};
	userdata_array indexeduserdata{};
    indexedvertices.reserve( std::max<size_t>( 100, Vertices.size() / 3 ) ); // optimistic guesstimate, but should reduce re-allocation somewhat
	bool has_userdata = !Userdata.empty();
	if (has_userdata)
		indexeduserdata.reserve(std::max<size_t>(100, Userdata.size() / 3));
	auto const matchtolerance { 1e-5f * tolerancescale };
    for( auto idx = 0; idx < Indices.size(); ++idx ) {
        if( Indices[ idx ] < idx ) {
            // this index is pointing to a vertex out of linear order, i.e. it's an already processed duplicate we can skip
            continue;
        }
        // due to duplicate removal our vertex will likely have different index in the processed set
        Indices[ idx ] = static_cast<gfx::basic_index>( indexedvertices.size() );
        // see if there's any pointers in the remaining index subrange to similar enough vertices
        // if found, remap these to use our current vertex instead
        const auto& vertex { Vertices[ idx ] };
		const auto* userdata{ has_userdata ? &Userdata[idx] : nullptr };
        auto matchiter { std::cbegin( Vertices ) + idx };
		auto matchuserdata = userdata;
        for( auto matchidx = idx + 1; matchidx < Indices.size() && matchidx < idx + Global.iConvertIndexRange; ++matchidx ) {
            ++matchiter;
			++matchuserdata;
            // most of the vertices are told apart by the first number already
            if( false == ( std::abs( vertex.position.x - matchiter->position.x ) < matchtolerance ) ) { continue; }
            if( ( glm::all( glm::epsilonEqual( vertex.position, matchiter->position, matchtolerance ) ) )
             && ( glm::all( glm::epsilonEqual( vertex.normal,   matchiter->normal, matchtolerance ) ) )
             && ( glm::all( glm::epsilonEqual( vertex.texture,  matchiter->texture, matchtolerance ) ) )
			 && ( !userdata || glm::all( glm::epsilonEqual( userdata->data, matchuserdata->data, matchtolerance ) ) ) ) {
                Indices[ matchidx ] = Indices[ idx ];
            }
        }
        indexedvertices.emplace_back( vertex );
		if(userdata)
			indexeduserdata.emplace_back( *userdata );
    }
    // done indexing, swap the source vertex bank with the processed one
    Vertices.swap( indexedvertices );
	Userdata.swap( indexeduserdata );
}

// generic geometry bank class, allows storage, update and drawing of geometry chunks

// creates a new geometry chunk of specified type from supplied data. returns: handle to the chunk or NULL
gfx::geometry_handle
geometry_bank::create( gfx::vertex_array &Vertices, userdata_array &Userdata, unsigned int const Type ) {

    if(Vertices.empty()) { return { 0, 0 }; }

    m_chunks.emplace_back( Vertices, Userdata, Type );
    // NOTE: handle is effectively (index into chunk array + 1) this leaves value of 0 to serve as error/empty handle indication
    gfx::geometry_handle chunkhandle { 0, static_cast<std::uint32_t>(m_chunks.size()) };
    // template method implementation
    create_( chunkhandle );
    // all done
    return chunkhandle;
}

// creates a new indexed geometry chunk of specified type from supplied data. returns: handle to the chunk or NULL
gfx::geometry_handle
geometry_bank::create( gfx::index_array &Indices, gfx::vertex_array &Vertices, userdata_array &Userdata, unsigned int const Type ) {

    if(Vertices.empty()) { return { 0, 0 }; }

    m_chunks.emplace_back( Indices, Vertices, Userdata, Type );
    // NOTE: handle is effectively (index into chunk array + 1) this leaves value of 0 to serve as error/empty handle indication
    gfx::geometry_handle chunkhandle { 0, static_cast<std::uint32_t>(m_chunks.size()) };
    // template method implementation
    create_( chunkhandle );
    // all done
    return chunkhandle;
}

auto
decode_compact( position_array const &Positions, compact_array const &Attributes ) -> vertex_array {

    vertex_array vertices;
    auto const count { std::min( Positions.size(), Attributes.size() ) };
    vertices.reserve( count );
    for( std::size_t idx = 0; idx < count; ++idx ) {
        // the first and the third column of the rotation matrix of the quaternion, made unit by 2 / |q|^2 (eu07m::decode_qtangent)
        auto const &packed { Attributes[ idx ].qtangent };
        auto const x { packed[ 0 ] / 32767.f };
        auto const y { packed[ 1 ] / 32767.f };
        auto const z { packed[ 2 ] / 32767.f };
        auto const w { packed[ 3 ] / 32767.f };
        auto const norm { x * x + y * y + z * z + w * w };
        auto const s { norm > 1e-12f ? 2.f / norm : 0.f };
        basic_vertex vertex;
        vertex.position = Positions[ idx ];
        vertex.normal = norm > 1e-12f ? glm::vec3 { s * ( x * z + w * y ), s * ( y * z - w * x ), 1.f - s * ( x * x + y * y ) } : glm::vec3 { 0.f, 0.f, 1.f };
        vertex.tangent = glm::vec4 {
            norm > 1e-12f ? glm::vec3 { 1.f - s * ( y * y + z * z ), s * ( x * y + w * z ), s * ( x * z - w * y ) } : glm::vec3 { 1.f, 0.f, 0.f },
            w < 0.f ? -1.f : 1.f };
        vertex.texture = Attributes[ idx ].texture;
        vertices.push_back( vertex );
    }
    return vertices;
}

namespace {

// the corners of the triangle of specified number, as indices into the sequence of the vertices drawn
std::array<std::size_t, 3> cornersOf( std::size_t const Triangle, unsigned int const Type ) {

    switch( Type ) {
        case GL_TRIANGLE_STRIP: { return { Triangle, Triangle + 1, Triangle + 2 }; }
        case GL_TRIANGLE_FAN: { return { 0, Triangle + 1, Triangle + 2 }; }
        default: { return { 3 * Triangle, 3 * Triangle + 1, 3 * Triangle + 2 }; }
    }
}

// values above zero with their weights, gathered by their size, eight steps to the double
class spread {

public:
    void add( float const Value, float const Weight ) {
        // the exponent and the three highest bits of the mantissa, from 2^-16 on
        auto const size { static_cast<int>( std::bit_cast<std::uint32_t>( Value ) >> 20 ) - ( ( 127 - 16 ) << 3 ) };
        auto &entry { m_steps[ static_cast<std::size_t>( std::clamp( size, 0, static_cast<int>( m_steps.size() ) - 1 ) ) ] };
        entry.weight += Weight;
        entry.largest = std::max( entry.largest, Value );
    }
    // the largest of the values, those of a hundredth of the whole weight left out, to a step
    float largest_but_few( float const Weight ) const {
        auto left { 0.01f * Weight };
        for( auto const &step : m_steps | std::views::reverse ) {
            left -= step.weight;
            if( left < 0.f ) { return step.largest; }
        }
        return 0.f;
    }

private:
    struct step {
        float weight { 0.f };
        float largest { 0.f };
    };
    std::array<step, 256> m_steps {};
};

// Position, Texture: of the vertex of an index
template <typename Position_, typename Texture_>
TextureSpan spanOf( index_array const &Indices, std::size_t const Vertexcount, unsigned int const Type, Position_ const &Position, Texture_ const &Texture ) {

    auto const count { Indices.empty() ? Vertexcount : Indices.size() };
    if( ( ( Type != GL_TRIANGLES ) && ( Type != GL_TRIANGLE_STRIP ) && ( Type != GL_TRIANGLE_FAN ) ) || ( count < 3 ) ) {
        auto constexpr endless { std::numeric_limits<float>::infinity() };
        return { endless, endless, endless, endless };
    }
    auto const triangles { Type == GL_TRIANGLES ? count / 3 : count - 2 };
    // the metres of a repeat in the order of TextureSpan, by the area
    std::array<spread, 4> metres;
    auto area { 0.f };
    for( std::size_t triangle = 0; triangle < triangles; ++triangle ) {
        auto corners { cornersOf( triangle, Type ) };
        if( false == Indices.empty() ) {
            std::ranges::transform( corners, corners.begin(), [ &Indices ]( std::size_t const Corner ) { return static_cast<std::size_t>( Indices[ Corner ] ); } );
        }
        if( std::ranges::max( corners ) >= Vertexcount ) { continue; } // the restart of a strip
        glm::vec3 const side1 { Position( corners[ 1 ] ) - Position( corners[ 0 ] ) };
        glm::vec3 const side2 { Position( corners[ 2 ] ) - Position( corners[ 0 ] ) };
        glm::vec2 const shift1 { Texture( corners[ 1 ] ) - Texture( corners[ 0 ] ) };
        glm::vec2 const shift2 { Texture( corners[ 2 ] ) - Texture( corners[ 0 ] ) };
        auto const size { glm::length( glm::cross( side1, side2 ) ) };
        auto const turn { shift1.x * shift2.y - shift1.y * shift2.x };
        // one of no area isn't seen, and one which shows a spot or a line of the texture shows no detail of it
        if( ( false == ( size > 1e-10f ) ) || ( false == ( std::abs( turn ) > 1e-12f ) ) ) { continue; }
        area += size;
        auto const u { glm::length( side1 * shift2.y - side2 * shift1.y ) / std::abs( turn ) };
        auto const v { glm::length( side2 * shift1.x - side1 * shift2.x ) / std::abs( turn ) };
        metres[ 0 ].add( std::min( u, v * largestAnisotropy ), size );
        metres[ 1 ].add( std::min( v, u * largestAnisotropy ), size );
        metres[ 2 ].add( std::min( u, v * largestAnisotropy * largestAspect ), size );
        metres[ 3 ].add( std::min( v, u * largestAnisotropy * largestAspect ), size );
    }
    return { metres[ 0 ].largest_but_few( area ), metres[ 1 ].largest_but_few( area ), metres[ 2 ].largest_but_few( area ), metres[ 3 ].largest_but_few( area ) };
}

} // namespace

auto
SpanOf( index_array const &Indices, position_array const &Positions, compact_array const &Attributes, unsigned int const Type ) -> TextureSpan {

    return spanOf(
        Indices, std::min( Positions.size(), Attributes.size() ), Type,
        [ &Positions ]( std::size_t const Vertex ) { return Positions[ Vertex ]; },
        [ &Attributes ]( std::size_t const Vertex ) { return Attributes[ Vertex ].texture; } );
}

auto
SpanOf( index_array const &Indices, vertex_array const &Vertices, unsigned int const Type ) -> TextureSpan {

    return spanOf(
        Indices, Vertices.size(), Type,
        [ &Vertices ]( std::size_t const Vertex ) { return Vertices[ Vertex ].position; },
        [ &Vertices ]( std::size_t const Vertex ) { return Vertices[ Vertex ].texture; } );
}

auto
MeshSpanOf( index_array const &Indices, position_array const &Positions, compact_array const &Attributes, unsigned int const Type ) -> MeshSpan {

    MeshSpan result { .texture = SpanOf( Indices, Positions, Attributes, Type ) };
    for( auto const &position : Positions ) {
        result.low = glm::min( result.low, position );
        result.high = glm::max( result.high, position );
    }
    return result;
}

auto
MeshSpanOf( index_array const &Indices, vertex_array const &Vertices, unsigned int const Type ) -> MeshSpan {

    MeshSpan result { .texture = SpanOf( Indices, Vertices, Type ) };
    for( auto const &vertex : Vertices ) {
        result.low = glm::min( result.low, vertex.position );
        result.high = glm::max( result.high, vertex.position );
    }
    return result;
}

std::optional<gfx::MeshSpan>
geometry_bank::span( gfx::geometry_handle const &Geometry ) {

    if( ( Geometry.chunk == 0 ) || ( Geometry.chunk > m_chunks.size() ) ) { return std::nullopt; }
    auto &chunk { geometry_bank::chunk( Geometry ) };
    if( ( false == chunk.span.has_value() ) && ( false == streamed() ) ) {
        // small enough to be worked out when it's asked for, as the source of a streamed one does when it reads it
        chunk.span = ( chunk.compact() ? MeshSpanOf( chunk.indices, chunk.positions, chunk.attributes, chunk.type ) : MeshSpanOf( chunk.indices, chunk.vertices, chunk.type ) );
    }
    return chunk.span;
}

// creates a new chunk of the compact layout
gfx::geometry_handle
geometry_bank::create_compact( gfx::index_array &Indices, gfx::position_array &Positions, gfx::compact_array &Attributes, gfx::userdata_array &Userdata, unsigned int const Type ) {

    if( Positions.empty() || ( Positions.size() != Attributes.size() ) ) { return { 0, 0 }; }

    gfx::vertex_array noUserdata;
    m_chunks.emplace_back( Indices, noUserdata, Userdata, Type );
    auto &chunk { m_chunks.back() };
    chunk.positions.swap( Positions );
    chunk.attributes.swap( Attributes );
    gfx::geometry_handle chunkhandle { 0, static_cast<std::uint32_t>( m_chunks.size() ) };
    create_( chunkhandle );
    return chunkhandle;
}

void
geometry_bank::make_plain( geometry_chunk &Chunk ) const {

    if( false == Chunk.compact() ) { return; }
    std::scoped_lock lock { m_decodemutex };
    if( Chunk.vertices.empty() ) {
        Chunk.vertices = decode_compact( Chunk.positions, Chunk.attributes );
    }
    gfx::position_array().swap( Chunk.positions );
    gfx::compact_array().swap( Chunk.attributes );
}

// replaces data of specified chunk with the supplied vertex data, starting from specified offset
bool
geometry_bank::replace( gfx::vertex_array &Vertices, userdata_array &Userdata, gfx::geometry_handle const &Geometry, std::size_t const Offset ) {

    if( ( Geometry.chunk == 0 ) || ( Geometry.chunk > m_chunks.size() ) ) { return false; }

    auto &chunk = gfx::geometry_bank::chunk( Geometry );
    make_plain( chunk );

    if( Offset == 0 ) {
        // the whole chunk: a simple swap
        chunk.vertices.swap( Vertices );
		chunk.userdata.swap( Userdata );
    }
    else {
        // ...otherwise we need to do some legwork
        // NOTE: if the offset is larger than existing size of the chunk, it'll bridge the gap with 'blank' vertices
        // TBD: we could bail out with an error instead if such request occurs
        chunk.vertices.resize( Offset + Vertices.size(), gfx::basic_vertex() );
		chunk.userdata.resize( Offset + Userdata.size(), gfx::vertex_userdata() );
        std::ranges::copy( Vertices, std::begin( chunk.vertices ) + Offset );
		std::ranges::copy( Userdata, std::begin( chunk.userdata ) + Offset );
    }
    // template method implementation
    replace_( Geometry );
    // all done
    return true;
}

// replaces the index and the vertex data of specified indexed chunk with the supplied data of the same counts
bool
geometry_bank::replace( gfx::index_array &Indices, gfx::vertex_array &Vertices, userdata_array &Userdata, gfx::geometry_handle const &Geometry ) {

    if( ( Geometry.chunk == 0 ) || ( Geometry.chunk > m_chunks.size() ) ) { return false; }

    auto &chunk = gfx::geometry_bank::chunk( Geometry );
    make_plain( chunk );
    // the place of the chunk in the buffers of the bank is kept, so the sizes have to stay
    if( ( Indices.size() != chunk.indices.size() )
     || ( Vertices.size() != chunk.vertices.size() )
     || ( Userdata.size() != chunk.userdata.size() ) ) {
        return false;
    }
    chunk.indices.swap( Indices );
    chunk.vertices.swap( Vertices );
    chunk.userdata.swap( Userdata );
    // template method implementation; the chunk is uploaded whole the next time it's drawn
    replace_( Geometry );
    return true;
}

// adds supplied vertex data at the end of specified chunk
bool
geometry_bank::append( gfx::vertex_array &Vertices, userdata_array &Userdata, gfx::geometry_handle const &Geometry ) {

    if( ( Geometry.chunk == 0 ) || ( Geometry.chunk > m_chunks.size() ) ) { return false; }

    make_plain( gfx::geometry_bank::chunk( Geometry ) );
    return replace( Vertices, Userdata, Geometry, gfx::geometry_bank::chunk( Geometry ).vertices.size() );
}

void
geometry_bank::erase( gfx::geometry_handle const &Geometry ) {

    if( ( Geometry.chunk == 0 ) || ( Geometry.chunk > m_chunks.size() ) ) { return; }

    auto &chunk = gfx::geometry_bank::chunk( Geometry );
    if( chunk.vertices.empty() && chunk.indices.empty() && ( false == chunk.compact() ) ) { return; }

    gfx::position_array().swap( chunk.positions );
    gfx::compact_array().swap( chunk.attributes );
    gfx::vertex_array().swap( chunk.vertices );
    gfx::index_array().swap( chunk.indices );
    gfx::userdata_array().swap( chunk.userdata );
    replace_( Geometry );
}

// draws geometry stored in specified chunk
std::size_t
geometry_bank::draw( gfx::geometry_handle const &Geometry, gfx::stream_units const &Units, unsigned int const Streams ) {
    // template method implementation
    return draw_( Geometry, Units, Streams );
}

// draws geometry stored in specified chunk InstanceCount times via instanced draw call
std::size_t
geometry_bank::draw_instanced( gfx::geometry_handle const &Geometry, gfx::stream_units const &Units, std::size_t const InstanceCount, std::uint32_t const BaseInstance, unsigned int const Streams ) {
    if( InstanceCount == 0 ) { return 0; }
    return draw_instanced_( Geometry, Units, InstanceCount, BaseInstance, Streams );
}

// draws geometry stored in supplied sequence of chunks of the bank
std::size_t
geometry_bank::draw_batch( gfx::geometry_handle const *First, gfx::geometry_handle const *Last, gfx::stream_units const &Units, unsigned int const Streams ) {
    // template method implementation
    return draw_batch_( First, Last, Units, Streams );
}

// makes the data of specified chunk ready for drawing and tells where it lies
bool
geometry_bank::indirect_source( gfx::geometry_handle const &Geometry, gfx::indirect_source &Source ) {
    // template method implementation
    return indirect_source_( Geometry, Source );
}

// draws geometry stored in specified chunk with the command at Offset in the bound draw indirect buffer
void
geometry_bank::draw_indirect( gfx::geometry_handle const &Geometry, std::intptr_t const Offset, unsigned int const Streams ) {
    // template method implementation
    draw_indirect_( Geometry, Offset, Streams );
}

// draws chunks of the bank with Count commands from Offset in the bound draw indirect buffer, in one call
bool
geometry_bank::draw_indirect_multi( gfx::geometry_handle const &Geometry, std::intptr_t const Offset, std::uint32_t const Count, std::uint32_t const Stride ) {
    // template method implementation
    return draw_indirect_multi_( Geometry, Offset, Count, Stride );
}

// the buffers the bank keeps its geometry in, when they're shared with other banks, 0 otherwise
std::uint32_t
geometry_bank::draw_group() const {
    // template method implementation
    return draw_group_();
}

// whether the chunk is drawn from other buffers than the rest of the bank
bool
geometry_bank::drawn_apart( gfx::geometry_handle const &Geometry ) const {
    // template method implementation
    return drawn_apart_( Geometry );
}

// lets go of every chunk of the bank, for the bank to be filled anew
void
geometry_bank::clear() {

    if( streamed() ) { return; }
    m_chunks.clear();
    clear_();
}

// frees subclass-specific resources associated with the bank, typically called when the bank wasn't in use for a period of time
void
geometry_bank::release() {
    // template method implementation
    release_();
}

// provides direct access to indexdata of specfied chunk
index_array const &
geometry_bank::indices( gfx::geometry_handle const &Geometry ) {

    // the data of a streamed bank is loaded for those who read it
    if( state() != residency::resident ) { load_now( false ); }
    return geometry_bank::chunk( Geometry ).indices;
}

// the positions of the vertices of specified chunk: of a chunk of the compact layout its stream as it is, without making the
// basic_vertex of it which vertices() keeps for good
position_array
geometry_bank::positions( gfx::geometry_handle const &Geometry ) {

    // the data of a streamed bank is loaded for those who read it, as for vertices()
    if( state() != residency::resident ) { load_now( false ); }
    auto const &chunk { geometry_bank::chunk( Geometry ) };
    std::scoped_lock lock { m_decodemutex };
    if( chunk.compact() ) {
        return chunk.positions;
    }
    position_array positions;
    positions.reserve( chunk.vertices.size() );
    for( auto const &vertex : chunk.vertices ) {
        positions.push_back( vertex.position );
    }
    return positions;
}

// provides direct access to vertex data of specfied chunk
vertex_array const &
geometry_bank::vertices( gfx::geometry_handle const &Geometry ) {

    if( state() != residency::resident ) { load_now( false ); }
    auto const &chunk { geometry_bank::chunk( Geometry ) };
    // made from the compact streams the first time something reads them (the simulation, the editor, the picking). under the lock
    // also for a chunk which isn't compact (any more): make_plain() may be turning it into basic_vertex on a thread drawing the bank
    std::scoped_lock lock { m_decodemutex };
    if( chunk.compact() && chunk.vertices.empty() ) {
        chunk.vertices = decode_compact( chunk.positions, chunk.attributes );
    }
    return chunk.vertices;
}

// primitive type of specified chunk, 0 if there's no such chunk
unsigned int
geometry_bank::type( gfx::geometry_handle const &Geometry ) const {

    if( ( Geometry.chunk == 0 ) || ( Geometry.chunk > m_chunks.size() ) ) { return 0; }
    return geometry_bank::chunk( Geometry ).type;
}

// kind of geometry of specified chunk
unsigned int
geometry_bank::primitive( gfx::geometry_handle const &Geometry ) const {

    if( ( Geometry.chunk == 0 ) || ( Geometry.chunk > m_chunks.size() ) ) { return no_primitive; }

    return geometry_bank::chunk( Geometry ).type;
}

// provides direct access to vertex user data of specfied chunk
userdata_array const &
geometry_bank::userdata( gfx::geometry_handle const &Geometry ) {

    if( state() != residency::resident ) { load_now( false ); }
	return geometry_bank::chunk( Geometry ).userdata;
}

// the streaming of the geometry

void
geometry_bank::stream_from( std::shared_ptr<geometry_source const> Source ) {

    m_source = std::move( Source );
    m_residency.store( m_source != nullptr ? residency::absent : residency::resident );
}

// an empty chunk of a streamed bank, filled with the data of the bank
gfx::geometry_handle
geometry_bank::create_streamed( unsigned int const Type ) {

    gfx::index_array indices;
    gfx::vertex_array vertices;
    gfx::userdata_array userdata;
    m_chunks.emplace_back( indices, vertices, userdata, Type );
    gfx::geometry_handle chunkhandle { 0, static_cast<std::uint32_t>( m_chunks.size() ) };
    create_( chunkhandle );
    return chunkhandle;
}

// a bank about to be drawn
bool
geometry_bank::ready( float const Priority ) {

    if( false == streamed() ) { return true; }
    touch( Priority );
    return ( state() == residency::resident );
}

// a bank what is drawn with needn't wait for
bool
geometry_bank::settled( float const Priority ) {

    if( false == streamed() ) { return true; }
    touch( Priority );
    // a failed bank tried again stays settled while it loads: the failures are reset only when it gets its data
    return ( state() == residency::resident ) || ( failures() > 0 );
}

// a streamed bank noted as used, and asked of the streamer when its data isn't there
void
geometry_bank::touch( float const Priority ) {
    using enum residency;

    if( false == streamed() ) { return; }
    m_lastused.store( geometry_streamer::now() );
    auto current { state() };
    // a bank whose load failed is asked for again once in a while: a read error that passes (an antivirus, a lock of the file)
    // doesn't leave the model undrawn till a restart
    if( ( current == failed ) && retry_due_() ) {
        auto expected { failed };
        if( m_residency.compare_exchange_strong( expected, absent ) ) {
            current = absent;
        }
    }
    // a bank being loaded is asked for again only when it's wanted sooner, so the queue of the streamer isn't locked by every draw
    if( ( current == absent )
     || ( ( current == loading ) && ( Priority < requested_priority() ) ) ) {
        geometry_streamer::instance().request( *this, Priority );
    }
}

void
geometry_bank::note_failure_() {

    m_failedat.store( geometry_streamer::now() );
    m_failures.fetch_add( 1 );
    m_epoch.fetch_add( 1 );
    m_residency.store( residency::failed );
}

bool
geometry_bank::retry_due_() const {

    if( ( m_source != nullptr ) && m_source->FailsForGood() ) { return false; }
    auto const failures { m_failures.load() };
    auto const doublings { std::min<std::uint32_t>( failures > 0 ? failures - 1 : 0, 6 ) };
    auto const wait { std::min<std::uint32_t>( 5'000u << doublings, 300'000u ) };
    // the clock of the streamer counts milliseconds; the difference holds across its wrap
    return ( geometry_streamer::now() - m_failedat.load() ) >= wait;
}

// the streamer: a load begun for an absent bank
bool
geometry_bank::begin_load( float const Priority ) {

    m_priority.store( Priority );
    auto expected { residency::absent };
    return m_residency.compare_exchange_strong( expected, residency::loading );
}

// the data taken by the chunks, with the locks held
void
geometry_bank::take_( bank_data &Data ) {

    std::size_t bytes { 0 };
    for( std::size_t idx = 0; idx < m_chunks.size(); ++idx ) {
        auto &chunk { m_chunks[ idx ] };
        auto &data { Data[ idx ] };
        chunk.indices.swap( data.indices );
        chunk.positions.swap( data.positions );
        chunk.attributes.swap( data.attributes );
        chunk.vertices.swap( data.vertices );
        chunk.userdata.swap( data.userdata );
        if( data.span.has_value() ) {
            chunk.span = data.span;
        }
        bytes += memory_of( chunk.indices ) + memory_of( chunk.positions ) + memory_of( chunk.attributes ) + memory_of( chunk.vertices ) + memory_of( chunk.userdata );
    }
    m_databytes.store( bytes );
    m_lastused.store( geometry_streamer::now() );
    m_failures.store( 0 );
    // a load begun before is of no use now
    m_epoch.fetch_add( 1 );
    m_residency.store( residency::resident );
    adopted_();
}

// the streamer: the data of a load taken, unless the bank was let go of or loaded since
bool
geometry_bank::adopt( bank_data &Data, std::uint32_t const Epoch ) {

    std::scoped_lock lock { m_buildmutex, m_decodemutex };
    if( ( epoch() != Epoch )
     || ( state() != residency::loading )
     || ( Data.size() != m_chunks.size() ) ) {
        return false;
    }
    take_( Data );
    return true;
}

// the streamer: the load failed
bool
geometry_bank::fail_load( std::uint32_t const Epoch ) {

    std::scoped_lock lock { m_buildmutex, m_decodemutex };
    if( ( epoch() != Epoch ) || ( state() != residency::loading ) ) { return false; }
    note_failure_();
    return true;
}

// the data of a streamed bank let go of
void
geometry_bank::evict() {

    std::scoped_lock lock { m_buildmutex, m_decodemutex };
    if( ( false == streamed() ) || pinned() || ( state() != residency::resident ) ) { return; }
    for( auto &chunk : m_chunks ) {
        gfx::index_array().swap( chunk.indices );
        gfx::position_array().swap( chunk.positions );
        gfx::compact_array().swap( chunk.attributes );
        gfx::vertex_array().swap( chunk.vertices );
        gfx::userdata_array().swap( chunk.userdata );
    }
    m_databytes.store( 0 );
    m_epoch.fetch_add( 1 );
    m_residency.store( residency::absent );
    release_();
}

// the data of a streamed bank loaded now by the thread which asks
void
geometry_bank::load_now( bool const Pin ) {

    if( false == streamed() ) { return; }
    std::scoped_lock loadlock { m_loadmutex };
    if( Pin ) {
        m_pinned.store( true );
    }
    // a failed bank is read again here as touch() would ask for it again: once in a while
    if( auto const current { state() }; ( current == residency::resident ) || ( ( current == residency::failed ) && ( false == retry_due_() ) ) ) { return; }
    bank_data data;
    std::string error;
    auto const loaded { m_source->load( data, plain_layout(), error ) };
    // made while no walk of the passes draws (gfx::walk_sync)
    gfx::walk_sync::change change;
    std::scoped_lock lock { m_buildmutex, m_decodemutex };
    if( state() == residency::resident ) { return; }
    if( ( false == loaded ) || ( data.size() != m_chunks.size() ) ) {
        note_failure_();
        if( failures() == 1 ) {
            geometry_streamer::instance().report_failure( m_source->name(), loaded ? std::string { "its parts aren't those it had when it was loaded" } : error );
        }
        return;
    }
    take_( data );
    geometry_streamer::instance().register_resident( *this );
}

// the data of a streamed bank given by the thread which read it
bool
geometry_bank::supply( bank_data &Data ) {

    if( false == streamed() ) { return false; }
    // made while no walk of the passes draws (gfx::walk_sync)
    gfx::walk_sync::change change;
    std::scoped_lock lock { m_buildmutex, m_decodemutex };
    if( ( state() == residency::resident ) || ( Data.size() != m_chunks.size() ) ) { return false; }
    take_( Data );
    geometry_streamer::instance().register_resident( *this );
    return true;
}

// geometry bank manager, holds collection of geometry banks

// performs a resource sweep
// what the chunks keep in the process, added to the counts
void
geometry_bank::count_memory( memory_count &Vertices, memory_count &Indices, memory_count &Userdata ) const {

    for( auto const &chunk : m_chunks ) {
        ++Vertices.count;
        Vertices.bytes += memory_of( chunk.vertices ) + memory_of( chunk.positions ) + memory_of( chunk.attributes );
        Indices.bytes += memory_of( chunk.indices );
        Userdata.bytes += memory_of( chunk.userdata );
    }
    Userdata.count = Vertices.count;
    Indices.count = Userdata.count;
}

// what the banks keep in the process, for the debug panel
auto
geometrybank_manager::memory() const -> memory_data {

    memory_data result;
    for( auto const &[bankptr, bankstamp] : m_geometrybanks ) {
        if( bankptr == nullptr ) { continue; }
        ++result.banks;
        bankptr->count_memory( result.vertices, result.indices, result.userdata );
    }
    return result;
}

void
geometrybank_manager::update() {

    m_garbagecollector.sweep();
}

// creates a new geometry bank. returns: handle to the bank or NULL
gfx::geometrybank_handle
geometrybank_manager::register_bank(std::unique_ptr<geometry_bank> bank) {
    m_geometrybanks.emplace_back(std::move(bank), std::chrono::steady_clock::time_point() );

    // NOTE: handle is effectively (index into chunk array + 1) this leaves value of 0 to serve as error/empty handle indication
    return { static_cast<std::uint32_t>( m_geometrybanks.size() ), 0 };
}

// creates a new geometry chunk of specified type from supplied data, in specified bank. returns: handle to the chunk or NULL
gfx::geometry_handle
geometrybank_manager::create_chunk(vertex_array &Vertices, userdata_array &Userdata, gfx::geometrybank_handle const &Geometry, int const Type ) {

    auto const newchunkhandle = bank( Geometry ).first->create( Vertices, Userdata, Type );

    if( newchunkhandle.chunk != 0 ) { return { Geometry.bank, newchunkhandle.chunk }; }
    else                            { return { 0, 0 }; }
}

// creates a new indexed geometry chunk of specified type from supplied data, in specified bank. returns: handle to the chunk or NULL
gfx::geometry_handle
geometrybank_manager::create_chunk( gfx::index_array &Indices, gfx::vertex_array &Vertices, userdata_array &Userdata, gfx::geometrybank_handle const &Geometry, unsigned int const Type ) {

    auto const newchunkhandle = bank( Geometry ).first->create( Indices, Vertices, Userdata, Type );

    if( newchunkhandle.chunk != 0 ) { return { Geometry.bank, newchunkhandle.chunk }; }
    else                            { return { 0, 0 }; }
}

// creates a new chunk of the compact layout in specified bank. returns: handle to the chunk or NULL
gfx::geometry_handle
geometrybank_manager::create_chunk_compact( gfx::index_array &Indices, gfx::position_array &Positions, gfx::compact_array &Attributes, userdata_array &Userdata, gfx::geometrybank_handle const &Geometry, unsigned int const Type ) {

    auto const newchunkhandle = bank( Geometry ).first->create_compact( Indices, Positions, Attributes, Userdata, Type );

    if( newchunkhandle.chunk != 0 ) { return { Geometry.bank, newchunkhandle.chunk }; }
    else                            { return { 0, 0 }; }
}

// replaces data of specified chunk with the supplied vertex data, starting from specified offset
bool
geometrybank_manager::replace( gfx::vertex_array &Vertices, userdata_array &Userdata, gfx::geometry_handle const &Geometry, std::size_t const Offset ) {

    return bank( Geometry ).first->replace( Vertices, Userdata, Geometry, Offset );
}

// replaces the index and the vertex data of specified indexed chunk with the supplied data of the same counts
bool
geometrybank_manager::replace( gfx::index_array &Indices, gfx::vertex_array &Vertices, userdata_array &Userdata, gfx::geometry_handle const &Geometry ) {

    return bank( Geometry ).first->replace( Indices, Vertices, Userdata, Geometry );
}

// adds supplied vertex data at the end of specified chunk
bool
geometrybank_manager::append( gfx::vertex_array &Vertices, userdata_array &Userdata, gfx::geometry_handle const &Geometry ) {

    return bank( Geometry ).first->append( Vertices, Userdata, Geometry );
}

void
geometrybank_manager::erase( gfx::geometry_handle const &Geometry ) {

    if( ( Geometry.bank == 0 ) || ( Geometry.bank > m_geometrybanks.size() ) ) { return; }

    bank( Geometry ).first->erase( Geometry );
}

void
geometrybank_manager::clear( gfx::geometrybank_handle const &Bank ) {

    if( ( Bank.bank == 0 ) || ( Bank.bank > m_geometrybanks.size() ) ) { return; }

    bank( Bank ).first->clear();
}
// draws geometry stored in specified chunk
void
geometrybank_manager::draw( gfx::geometry_handle const &Geometry, unsigned int const Streams ) {

    if( Geometry == null_handle ) { return; }

    auto &[bankptr, bankstamp] = bank( Geometry );

    bankstamp = m_garbagecollector.timestamp();
    // a streamed bank without its data draws nothing meanwhile
    if( false == bankptr->ready() ) { return; }
    m_primitivecount += bankptr->draw( Geometry, m_units, Streams );
}

// draws geometry stored in specified chunk InstanceCount times via instanced draw call
void
geometrybank_manager::draw_instanced( gfx::geometry_handle const &Geometry, std::size_t const InstanceCount, std::uint32_t const BaseInstance, unsigned int const Streams ) {

    if( Geometry == null_handle ) { return; }
    if( InstanceCount == 0 ) { return; }

    auto &[bankptr, bankstamp] = bank( Geometry );

    bankstamp = m_garbagecollector.timestamp();
    if( false == bankptr->ready() ) { return; }
    m_primitivecount += bankptr->draw_instanced( Geometry, m_units, InstanceCount, BaseInstance, Streams );
}

// draws geometry stored in supplied sequence of chunks
void
geometrybank_manager::draw_batch( gfx::geometry_handle const *First, gfx::geometry_handle const *Last, unsigned int const Streams ) {

    while( First != Last ) {

        if( *First == null_handle ) {
            ++First;
            continue;
        }
        // neighbouring chunks stored in the same bank go to the bank together
        auto const *last { First + 1 };
        while( ( last != Last )
            && ( last->bank == First->bank ) ) {
            ++last;
        }

        auto &[bankptr, bankstamp] = bank( *First );

        bankstamp = m_garbagecollector.timestamp();
        if( true == bankptr->ready() ) {
            m_primitivecount += bankptr->draw_batch( First, last, m_units, Streams );
        }

        First = last;
    }
}

// makes the data of specified chunk ready for an indirect draw and tells where it lies
bool
geometrybank_manager::indirect_source( gfx::geometry_handle const &Geometry, gfx::indirect_source &Source ) {

    if( Geometry == null_handle ) { return false; }

    auto &[bankptr, bankstamp] = bank( Geometry );

    bankstamp = m_garbagecollector.timestamp();
    if( false == bankptr->ready() ) { return false; }
    return bankptr->indirect_source( Geometry, Source );
}

// marks the bank of the chunk as used, as the draws do
void
geometrybank_manager::mark_used( gfx::geometry_handle const &Geometry ) {

    if( false == valid( Geometry ) ) { return; }

    bank( Geometry ).second = m_garbagecollector.timestamp();
}

// the streaming of the geometry: the chunks of the bank take their data from Source
void
geometrybank_manager::stream( gfx::geometrybank_handle const &Bank, std::shared_ptr<geometry_source const> Source ) {

    if( false == valid( Bank ) ) { return; }
    bank( Bank ).first->stream_from( std::move( Source ) );
}

// an empty chunk of a streamed bank
gfx::geometry_handle
geometrybank_manager::create_chunk_streamed( gfx::geometrybank_handle const &Bank, unsigned int const Type ) {

    if( false == valid( Bank ) ) { return { 0, 0 }; }
    auto const newchunkhandle { bank( Bank ).first->create_streamed( Type ) };
    if( newchunkhandle.chunk != 0 ) { return { Bank.bank, newchunkhandle.chunk }; }
    else                            { return { 0, 0 }; }
}

// the data of a streamed bank loaded now and kept for good
void
geometrybank_manager::pin( gfx::geometrybank_handle const &Bank ) {

    if( false == valid( Bank ) ) { return; }
    bank( Bank ).first->load_now( true );
}

// a streamed bank noted as used and asked for ahead of its drawing
void
geometrybank_manager::touch( gfx::geometrybank_handle const &Bank, float const Priority ) {

    if( false == valid( Bank ) ) { return; }
    bank( Bank ).first->touch( Priority );
}

// whether what is drawn with the bank needn't wait for it
bool
geometrybank_manager::settled( gfx::geometrybank_handle const &Bank, float const Priority ) {

    if( false == valid( Bank ) ) { return true; }
    return bank( Bank ).first->settled( Priority );
}

// the data of a streamed bank given by the thread which read it
bool
geometrybank_manager::supply( gfx::geometrybank_handle const &Bank, bank_data &Data ) {

    if( false == valid( Bank ) ) { return false; }
    return bank( Bank ).first->supply( Data );
}

// whether the bank is streamed
bool
geometrybank_manager::streamed( gfx::geometrybank_handle const &Bank ) const {

    return valid( Bank ) && bank( Bank ).first->streamed();
}

// draws geometry stored in specified chunk with the command at Offset in the bound draw indirect buffer
void
geometrybank_manager::draw_indirect( gfx::geometry_handle const &Geometry, std::intptr_t const Offset, unsigned int const Streams ) {

    if( Geometry == null_handle ) { return; }

    auto &[bankptr, bankstamp] = bank( Geometry );

    bankstamp = m_garbagecollector.timestamp();
    if( false == bankptr->ready() ) { return; }
    bankptr->draw_indirect( Geometry, Offset, Streams );
}

// draws chunks of the bank of the specified one with Count commands from Offset in the bound draw indirect buffer, in one call
bool
geometrybank_manager::draw_indirect_multi( gfx::geometry_handle const &Geometry, std::intptr_t const Offset, std::uint32_t const Count, std::uint32_t const Stride ) {

    if( Geometry == null_handle ) { return false; }

    auto &[bankptr, bankstamp] = bank( Geometry );

    bankstamp = m_garbagecollector.timestamp();
    // nothing drawn, though the commands were taken: they're of chunks which aren't there
    if( false == bankptr->ready() ) { return true; }
    return bankptr->draw_indirect_multi( Geometry, Offset, Count, Stride );
}

// what the chunks of a multi draw have to share: the shared buffers of the bank of the chunk, or the bank itself. the groups of
// shared buffers have the highest bit set, apart from the numbers of the banks, and the chunks of a bank drawn apart the one below it
std::uint32_t
geometrybank_manager::draw_group( gfx::geometry_handle const &Geometry ) const {

    if( Geometry == null_handle ) { return 0; }

    auto const &chunkbank { bank( Geometry ).first };
    if( auto const group { chunkbank->draw_group() }; group != 0 ) { return group | 0x80000000u; }
    return ( chunkbank->drawn_apart( Geometry ) ? ( Geometry.bank | 0x40000000u ) : Geometry.bank );
}

// provides direct access to index data of specfied chunk
gfx::index_array const &
geometrybank_manager::indices( gfx::geometry_handle const &Geometry ) const {

    return bank( Geometry ).first->indices( Geometry );
}

// provides direct access to vertex data of specfied chunk
gfx::position_array
geometrybank_manager::positions( gfx::geometry_handle const &Geometry ) const {

    return bank( Geometry ).first->positions( Geometry );
}

gfx::vertex_array const &
geometrybank_manager::vertices( gfx::geometry_handle const &Geometry ) const {

    return bank( Geometry ).first->vertices( Geometry );
}

// primitive type of specified chunk, 0 if there's no such chunk
unsigned int
geometrybank_manager::type( gfx::geometry_handle const &Geometry ) const {

    if( false == valid( Geometry ) ) { return 0; }
    return bank( Geometry ).first->type( Geometry );
}

// what a repeat of the texture takes on specified chunk
std::optional<gfx::MeshSpan>
geometrybank_manager::span( gfx::geometry_handle const &Geometry ) const {

    if( false == valid( Geometry ) ) { return std::nullopt; }
    return bank( Geometry ).first->span( Geometry );
}

// kind of geometry of specified chunk
unsigned int
geometrybank_manager::primitive( gfx::geometry_handle const &Geometry ) const {

    if( ( Geometry.bank == 0 ) || ( Geometry.bank > m_geometrybanks.size() ) ) { return geometry_bank::no_primitive; }

    return bank( Geometry ).first->primitive( Geometry );
}

// provides direct access to vertex user data of specfied chunk
gfx::userdata_array const &
geometrybank_manager::userdata( gfx::geometry_handle const &Geometry ) const {

	return bank( Geometry ).first->userdata( Geometry );
}

void vertex_userdata::serialize(std::ostream &s) const
{
	sn_utils::s_vec4(s, data);
}

void vertex_userdata::deserialize(std::istream &s)
{
	data = sn_utils::d_vec4(s);
}

void vertex_userdata::serialize_packed(std::ostream &s) const
{
	sn_utils::ls_uint64(s, glm::packHalf4x16(data));
}

void vertex_userdata::deserialize_packed(std::istream &s)
{
	data = glm::unpackHalf4x16(sn_utils::ld_uint64(s));
}

} // namespace gfx
