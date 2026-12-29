/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "rendering/meshlevels.h"

#include "meshoptimizer.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>

namespace gfx {

namespace {

// how far from the full mesh the levels may lie, metres: about a pixel of a 1080 lines high view at 7, 26, 100 and 420 m
constexpr std::array levelErrors { 0.005f, 0.02f, 0.08f, 0.32f };
// a mesh of fewer triangles is left alone: its draw call costs more than its triangles
constexpr std::size_t smallestIndexCount { 3 * 64 };
// a level is kept when it has at most this part of the triangles of the one before
constexpr float worthwhile { 0.75f };
// how many metres a turn of the normal by its whole length counts as: a flattened round surface is seen in its light
constexpr float normalWeight { 0.02f };

bool isUsable( basic_vertex const &vertex ) {
    auto const finite { []( auto const &value ) {
        for( glm::length_t idx = 0; idx < value.length(); ++idx ) {
            if( false == std::isfinite( value[ idx ] ) ) { return false; }
        }
        return true; } };
    return finite( vertex.position ) && finite( vertex.normal ) && finite( vertex.texture ) && finite( vertex.tangent );
}

// how many units of the mesh the texture runs over in a unit of its coordinates, for its slide over the surface to count as a distance
float textureScale( vertex_array const &vertices, index_array const &indices ) {
    auto surface { 0.0 };
    auto texture { 0.0 };
    for( std::size_t idx = 0; idx + 2 < indices.size(); idx += 3 ) {
        auto const &a { vertices[ indices[ idx ] ] };
        auto const &b { vertices[ indices[ idx + 1 ] ] };
        auto const &c { vertices[ indices[ idx + 2 ] ] };
        surface += glm::length( glm::cross( b.position - a.position, c.position - a.position ) );
        auto const u { b.texture - a.texture };
        auto const v { c.texture - a.texture };
        texture += std::abs( u.x * v.y - u.y * v.x );
    }
    return texture > 0.0 ? static_cast<float>( std::sqrt( surface / texture ) ) : 0.f;
}

// the vertices the indices use, alone and in the order of their first use
SimplifiedMesh compacted( vertex_array const &vertices, index_array indices, float const error ) {
    std::vector<unsigned int> remap( vertices.size() );
    auto const used { meshopt_optimizeVertexFetchRemap( remap.data(), indices.data(), indices.size(), vertices.size() ) };
    SimplifiedMesh mesh { .error = error, .indices = std::move( indices ), .vertices = vertex_array( used ) };
    meshopt_remapIndexBuffer( mesh.indices.data(), mesh.indices.data(), mesh.indices.size(), remap.data() );
    for( std::size_t idx = 0; idx < vertices.size(); ++idx ) {
        if( remap[ idx ] != ~0u ) { mesh.vertices[ remap[ idx ] ] = vertices[ idx ]; }
    }
    return mesh;
}

} // namespace

void OrderTriangles( index_array &indices, std::size_t const vertexCount ) {

    if( ( indices.size() % 3 != 0 ) || std::ranges::any_of( indices, [ vertexCount ]( basic_index const index ) { return index >= vertexCount; } ) ) { return; }
    meshopt_optimizeVertexCache( indices.data(), indices.data(), indices.size(), vertexCount );
}

std::vector<SimplifiedMesh> MakeMeshLevels( vertex_array const &vertices, index_array const &indices, float const scale ) {

    std::vector<SimplifiedMesh> levels;
    if( ( indices.size() < smallestIndexCount ) || ( indices.size() % 3 != 0 ) || ( false == std::isfinite( scale ) ) || ( scale <= 0.f )
     || std::ranges::any_of( indices, [ &vertices ]( basic_index const index ) { return index >= vertices.size(); } )
     || ( false == std::ranges::all_of( vertices, isUsable ) ) ) {
        return levels;
    }
    auto const *positions { &vertices.front().position.x };
    // the attributes are weighed in the extent of the mesh, which the simplifier brings it to
    auto const extent { meshopt_simplifyScale( positions, vertices.size(), sizeof( basic_vertex ) ) };
    if( extent <= 0.f ) { return levels; }
    // the normal and the texture lie one after the other in the vertex
    static_assert( offsetof( basic_vertex, texture ) == offsetof( basic_vertex, normal ) + 3 * sizeof( float ) );
    auto const normal { normalWeight / ( scale * extent ) };
    auto const texture { textureScale( vertices, indices ) / extent };
    std::array const weights { normal, normal, normal, texture, texture };

    auto current { indices };
    auto error { 0.f };
    for( auto const target : levelErrors ) {
        // each level is made of the one before, so the errors add up
        auto const left { target / scale - error };
        if( left <= 0.f ) { continue; }
        index_array simplified( current.size() );
        auto made { 0.f };
        simplified.resize( meshopt_simplifyWithAttributes(
            simplified.data(), current.data(), current.size(), positions, vertices.size(), sizeof( basic_vertex ), &vertices.front().normal.x, sizeof( basic_vertex ),
            weights.data(), weights.size(), nullptr, 0, left, meshopt_SimplifyErrorAbsolute | meshopt_SimplifyPrune, &made ) );
        if( static_cast<float>( simplified.size() ) > worthwhile * static_cast<float>( current.size() ) ) { continue; }
        // nothing left of a mesh smaller than the error: the level before is its last
        if( simplified.empty() ) { return levels; }
        error += made;
        current = simplified;
        OrderTriangles( simplified, vertices.size() );
        levels.emplace_back( compacted( vertices, std::move( simplified ), error * scale ) );
        if( current.size() < smallestIndexCount ) { break; }
    }
    return levels;
}

geometry_handle LevelWithin( std::span<MeshLevel const> const levels, geometry_handle const &own, float const allowed ) {

    auto handle { own };
    for( auto const &level : levels ) {
        if( level.error > allowed ) { break; }
        handle = level.handle;
    }
    return handle;
}

float AllowedError( float const distance, float const boundingRadius, float const scale, float const angle ) {

    return ( distance - boundingRadius * scale ) * angle / scale;
}

} // namespace gfx
