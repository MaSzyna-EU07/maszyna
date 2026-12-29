#include "stdafx.h"

#include "doctest.h"

#include "rendering/meshlevels.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <vector>

namespace {

struct Mesh {
    gfx::vertex_array vertices;
    gfx::index_array indices;
};

// a grid of size x size squares of a metre, bent up into a wave of the given height
Mesh grid( int const size, float const height ) {
    Mesh mesh;
    for( int row = 0; row <= size; ++row ) {
        for( int column = 0; column <= size; ++column ) {
            auto const x { static_cast<float>( column ) };
            auto const z { static_cast<float>( row ) };
            mesh.vertices.emplace_back( glm::vec3 { x, height * std::sin( x ), z }, glm::normalize( glm::vec3 { -height * std::cos( x ), 1.f, 0.f } ), glm::vec2 { x * 0.1f, z * 0.1f } );
            mesh.vertices.back().tangent = { 1.f, 0.f, 0.f, 1.f };
        }
    }
    auto const at { [ size ]( int const row, int const column ) { return static_cast<gfx::basic_index>( row * ( size + 1 ) + column ); } };
    for( int row = 0; row < size; ++row ) {
        for( int column = 0; column < size; ++column ) {
            for( auto const index : { at( row, column ), at( row + 1, column ), at( row, column + 1 ), at( row, column + 1 ), at( row + 1, column ), at( row + 1, column + 1 ) } ) {
                mesh.indices.emplace_back( index );
            }
        }
    }
    return mesh;
}

bool isWhole( gfx::SimplifiedMesh const &level ) {
    return ( level.indices.size() % 3 == 0 ) && ( false == level.indices.empty() )
        && std::ranges::all_of( level.indices, [ &level ]( gfx::basic_index const index ) { return index < level.vertices.size(); } );
}

} // namespace

TEST_CASE( "mesh levels: a flat mesh keeps its outline and loses its inside" ) {
    auto const mesh { grid( 20, 0.f ) };
    auto const levels { gfx::MakeMeshLevels( mesh.vertices, mesh.indices, 1.f ) };
    REQUIRE( false == levels.empty() );
    auto const &finest { levels.front() };
    CHECK( isWhole( finest ) );
    CHECK( finest.indices.size() * 10 < mesh.indices.size() );
    CHECK( finest.error <= 0.005f );
    // the corners are still there
    for( auto const corner : { glm::vec3 { 0.f, 0.f, 0.f }, glm::vec3 { 20.f, 0.f, 20.f } } ) {
        CHECK( std::ranges::any_of( finest.vertices, [ corner ]( gfx::basic_vertex const &vertex ) { return glm::distance( vertex.position, corner ) < 1e-4f; } ) );
    }
}

TEST_CASE( "mesh levels: each is coarser than the one before, within the largest error" ) {
    auto const mesh { grid( 40, 0.1f ) };
    auto const levels { gfx::MakeMeshLevels( mesh.vertices, mesh.indices, 1.f ) };
    REQUIRE( false == levels.empty() );
    auto count { mesh.indices.size() };
    auto error { 0.f };
    for( auto const &level : levels ) {
        CHECK( isWhole( level ) );
        CHECK( level.indices.size() < count );
        CHECK( level.error >= error );
        CHECK( level.error <= 0.321f );
        count = level.indices.size();
        error = level.error;
    }
}

TEST_CASE( "mesh levels: the errors are in metres whatever the units of the mesh" ) {
    auto mesh { grid( 40, 0.1f ) };
    auto const metres { gfx::MakeMeshLevels( mesh.vertices, mesh.indices, 1.f ) };
    for( auto &vertex : mesh.vertices ) { vertex.position *= 1000.f; }
    auto const millimetres { gfx::MakeMeshLevels( mesh.vertices, mesh.indices, 0.001f ) };
    REQUIRE( metres.size() == millimetres.size() );
    for( std::size_t idx = 0; idx < metres.size(); ++idx ) {
        CHECK( millimetres[ idx ].error == doctest::Approx( metres[ idx ].error ).epsilon( 0.05 ) );
    }
}

TEST_CASE( "mesh levels: none for a small or a broken mesh" ) {
    auto const tiny { grid( 3, 0.f ) };
    CHECK( gfx::MakeMeshLevels( tiny.vertices, tiny.indices, 1.f ).empty() );
    auto broken { grid( 20, 0.f ) };
    CHECK( gfx::MakeMeshLevels( broken.vertices, broken.indices, 0.f ).empty() );
    broken.vertices[ 7 ].position.x = std::numeric_limits<float>::quiet_NaN();
    CHECK( gfx::MakeMeshLevels( broken.vertices, broken.indices, 1.f ).empty() );
    broken = grid( 20, 0.f );
    broken.indices.back() = static_cast<gfx::basic_index>( broken.vertices.size() );
    CHECK( gfx::MakeMeshLevels( broken.vertices, broken.indices, 1.f ).empty() );
}

TEST_CASE( "mesh levels: the triangles are the same in their new order" ) {
    auto const mesh { grid( 10, 0.1f ) };
    auto const sorted { []( gfx::index_array const &indices ) {
        std::vector<std::array<gfx::basic_index, 3>> triangles;
        for( std::size_t idx = 0; idx < indices.size(); idx += 3 ) {
            std::array triangle { indices[ idx ], indices[ idx + 1 ], indices[ idx + 2 ] };
            std::ranges::rotate( triangle, std::ranges::min_element( triangle ) );
            triangles.emplace_back( triangle );
        }
        std::ranges::sort( triangles );
        return triangles; } };
    auto ordered { mesh.indices };
    gfx::OrderTriangles( ordered, mesh.vertices.size() );
    CHECK( sorted( ordered ) == sorted( mesh.indices ) );
}

TEST_CASE( "mesh levels: the coarsest one within the allowed error is drawn" ) {
    gfx::geometry_handle const own { 1, 1 };
    std::vector<gfx::MeshLevel> const levels { { 0.01f, { 1, 2 } }, { 0.05f, { 1, 3 } } };
    CHECK( gfx::LevelWithin( levels, own, 0.f ).chunk == 1 );
    CHECK( gfx::LevelWithin( levels, own, 0.02f ).chunk == 2 );
    CHECK( gfx::LevelWithin( levels, own, 1.f ).chunk == 3 );
    CHECK( gfx::LevelWithin( {}, own, 1.f ).chunk == 1 );
}

TEST_CASE( "mesh levels: a model drawn larger is allowed a smaller error, from its near end" ) {
    // 100 m away, 10 m of radius, 0.001 m for each metre
    CHECK( gfx::AllowedError( 100.f, 10.f, 1.f, 0.001f ) == doctest::Approx( 0.09f ) );
    // three times as large: the near end 70 m away, and an error of the model seen three times as large
    CHECK( gfx::AllowedError( 100.f, 10.f, 3.f, 0.001f ) == doctest::Approx( 0.07f / 3.f ) );
    // the camera within the larger model: its own mesh is drawn
    gfx::geometry_handle const own { 1, 1 };
    std::vector<gfx::MeshLevel> const levels { { 0.f, { 1, 2 } } };
    CHECK( gfx::LevelWithin( levels, own, gfx::AllowedError( 20.f, 10.f, 3.f, 0.001f ) ).chunk == 1 );
}
