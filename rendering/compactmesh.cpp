/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "rendering/compactmesh.h"

#include "model/eu07m/eu07m_build.h"

#include "meshoptimizer.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <type_traits>

namespace gfx {

namespace {

static_assert( std::is_same_v<basic_index, unsigned int>, "meshoptimizer takes the indices as unsigned int" );

template <glm::length_t length>
bool isFinite( glm::vec<length, float> const &value ) {
    for( glm::length_t idx = 0; idx < length; ++idx ) {
        if( false == std::isfinite( value[ idx ] ) ) { return false; }
    }
    return true;
}

// whether the gpu can be given the vertex: a NaN or an infinity in a position or a transform has been seen to hang it
bool isUsable( basic_vertex const &vertex ) {
    return isFinite( vertex.position ) && isFinite( vertex.normal ) && isFinite( vertex.texture ) && isFinite( vertex.tangent );
}

// the stream put in the order the remap table gives, its elements past the count of the table dropped
template <typename Element>
void remapStream( std::vector<Element> &stream, std::vector<unsigned int> const &remap, std::size_t const count ) {
    std::vector<Element> remapped( count );
    meshopt_remapVertexBuffer( remapped.data(), stream.data(), stream.size(), sizeof( Element ), remap.data() );
    stream.swap( remapped );
}

} // namespace

bool MakeCompactMesh( vertex_array const &vertices, userdata_array const &userdata, bool const keepOrder, CompactMesh &mesh ) {

    mesh = {};
    auto const count { vertices.size() };
    if( ( count == 0 ) || ( count % 3 != 0 ) || ( count > std::numeric_limits<basic_index>::max() )
     || ( ( false == userdata.empty() ) && ( userdata.size() != count ) )
     || ( false == std::ranges::all_of( vertices, isUsable ) ) ) {
        return false;
    }
    // the streams as the gpu takes them, a vertex for each corner of each triangle
    mesh.positions.reserve( count );
    mesh.attributes.reserve( count );
    for( auto const &vertex : vertices ) {
        mesh.positions.emplace_back( vertex.position );
        mesh.attributes.emplace_back( eu07m::encode_qtangent( { vertex.normal, glm::vec3 { vertex.tangent }, vertex.tangent.w } ), vertex.texture );
    }
    mesh.userdata = userdata;
    // the corners the same in every bit of every stream become one vertex
    std::vector<meshopt_Stream> streams {
        { mesh.positions.data(), sizeof( glm::vec3 ), sizeof( glm::vec3 ) },
        { mesh.attributes.data(), sizeof( compact_attributes ), sizeof( compact_attributes ) } };
    if( false == mesh.userdata.empty() ) {
        streams.emplace_back( mesh.userdata.data(), sizeof( vertex_userdata ), sizeof( vertex_userdata ) );
    }
    std::vector<unsigned int> remap( count );
    auto const unique { meshopt_generateVertexRemapMulti( remap.data(), nullptr, count, count, streams.data(), streams.size() ) };
    mesh.indices.resize( count );
    meshopt_remapIndexBuffer( mesh.indices.data(), nullptr, count, remap.data() );
    remapStream( mesh.positions, remap, unique );
    remapStream( mesh.attributes, remap, unique );
    if( false == mesh.userdata.empty() ) {
        remapStream( mesh.userdata, remap, unique );
    }
    if( false == keepOrder ) {
        meshopt_optimizeVertexCache( mesh.indices.data(), mesh.indices.data(), count, unique );
    }
    // the vertices in the order the triangles first use them, for the fetches of the gpu; the triangles keep their order
    meshopt_optimizeVertexFetchRemap( remap.data(), mesh.indices.data(), count, unique );
    meshopt_remapIndexBuffer( mesh.indices.data(), mesh.indices.data(), count, remap.data() );
    remapStream( mesh.positions, remap, unique );
    remapStream( mesh.attributes, remap, unique );
    if( false == mesh.userdata.empty() ) {
        remapStream( mesh.userdata, remap, unique );
    }
    return true;
}

CompactMeshStats &CompactShapeStats() {

    static CompactMeshStats stats;
    return stats;
}

} // namespace gfx
