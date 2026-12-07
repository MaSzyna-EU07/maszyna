#include "stdafx.h"

#include "doctest.h"

#include "model/eu07m/eu07m_build.h"
#include "rendering/compactmesh.h"

#include <algorithm>
#include <array>
#include <bit>
#include <cstdint>
#include <limits>
#include <utility>

namespace {

// a vertex of a shape as the renderer gets it: the normal up, the texture laid on the ground, the tangent along it as the renderer
// works it out of the triangles (gfx::calculate_tangents())
gfx::basic_vertex groundVertex( float const x, float const z ) {
    gfx::basic_vertex vertex { { x, 0.25f * x - 0.1f * z, z }, { 0.f, 1.f, 0.f }, { x * 0.5f, z * 0.5f } };
    vertex.tangent = { 1.f, 0.f, 0.f, 1.f };
    return vertex;
}

// a grid of size x size squares, two triangles each, every corner of every triangle a vertex of its own, as the triangles of a .scn
// come
gfx::vertex_array groundGrid( int const size ) {
    gfx::vertex_array vertices;
    for( int row = 0; row < size; ++row ) {
        for( int column = 0; column < size; ++column ) {
            auto const x { static_cast<float>( column ) };
            auto const z { static_cast<float>( row ) };
            for( auto const &[ cx, cz ] : std::array<std::pair<float, float>, 6> { { { x, z }, { x, z + 1 }, { x + 1, z }, { x + 1, z }, { x, z + 1 }, { x + 1, z + 1 } } } ) {
                vertices.push_back( groundVertex( cx, cz ) );
            }
        }
    }
    return vertices;
}

// the compact attributes of a vertex as the mesh has to keep them
gfx::compact_attributes attributesOf( gfx::basic_vertex const &vertex ) {
    return { eu07m::encode_qtangent( { vertex.normal, glm::vec3 { vertex.tangent }, vertex.tangent.w } ), vertex.texture };
}

// whether two floats are the same in every bit (a +0 and a -0 aren't)
bool sameBits( float const left, float const right ) {
    return std::bit_cast<std::uint32_t>( left ) == std::bit_cast<std::uint32_t>( right );
}

bool sameBits( glm::vec3 const &left, glm::vec3 const &right ) {
    return sameBits( left.x, right.x ) && sameBits( left.y, right.y ) && sameBits( left.z, right.z );
}

bool sameBits( gfx::compact_attributes const &left, gfx::compact_attributes const &right ) {
    return ( left.qtangent == right.qtangent ) && sameBits( left.texture.x, right.texture.x ) && sameBits( left.texture.y, right.texture.y );
}

// whether the corner of the mesh at index is in every bit the vertex given
bool cornerIs( gfx::CompactMesh const &mesh, std::size_t const index, gfx::basic_vertex const &vertex ) {
    auto const corner { mesh.indices[ index ] };
    return ( corner < mesh.positions.size() ) && sameBits( mesh.positions[ corner ], vertex.position )
        && sameBits( mesh.attributes[ corner ], attributesOf( vertex ) );
}

// whether the triangle at first of the mesh is the triangle of the vertices at source, with its corners turned round or not but in the
// same winding
bool triangleIs( gfx::CompactMesh const &mesh, std::size_t const first, gfx::vertex_array const &vertices, std::size_t const source ) {
    for( std::size_t turn = 0; turn < 3; ++turn ) {
        if( cornerIs( mesh, first, vertices[ source + turn ] ) && cornerIs( mesh, first + 1, vertices[ source + ( turn + 1 ) % 3 ] )
         && cornerIs( mesh, first + 2, vertices[ source + ( turn + 2 ) % 3 ] ) ) {
            return true;
        }
    }
    return false;
}

// the first of the vertices whose triangle is the triangle at first of the mesh and isn't found yet; vertices.size() if none
std::size_t sourceOf( gfx::CompactMesh const &mesh, std::size_t const first, gfx::vertex_array const &vertices, std::vector<bool> const &found ) {
    std::size_t source = 0;
    while( ( source < vertices.size() ) && ( found[ source / 3 ] || ( false == triangleIs( mesh, first, vertices, source ) ) ) ) {
        source += 3;
    }
    return source;
}

} // namespace

TEST_CASE( "compact mesh: the corners the same in every bit are welded, and every triangle reads back as it was" ) {
    auto const vertices { groundGrid( 8 ) };
    for( auto const keepOrder : { true, false } ) {
        CAPTURE( keepOrder );
        gfx::CompactMesh mesh;
        REQUIRE( gfx::MakeCompactMesh( vertices, {}, keepOrder, mesh ) );
        CHECK( mesh.indices.size() == vertices.size() );
        CHECK( mesh.attributes.size() == mesh.positions.size() );
        CHECK( mesh.userdata.empty() );
        // the corners of a grid of 8 x 8 on a plane, the tangents of all its triangles the same: 9 x 9 vertices
        CHECK( mesh.positions.size() == 81 );
        CHECK( std::ranges::all_of( mesh.indices, [ &mesh ]( gfx::basic_index const index ) { return index < mesh.positions.size(); } ) );
        if( keepOrder ) {
            // the triangles in their order, each corner where it was
            for( std::size_t index = 0; index < vertices.size(); ++index ) {
                CHECK( cornerIs( mesh, index, vertices[ index ] ) );
            }
        }
        else {
            // the same triangles in another order, each of them once
            std::vector<bool> found( vertices.size() / 3, false );
            for( std::size_t first = 0; first < mesh.indices.size(); first += 3 ) {
                auto const source { sourceOf( mesh, first, vertices, found ) };
                REQUIRE( source < vertices.size() );
                found[ source / 3 ] = true;
            }
        }
    }
}

TEST_CASE( "compact mesh: corners differing in the normal, the texture, the tangent or the user data aren't welded" ) {
    gfx::vertex_array vertices;
    for( int idx = 0; idx < 2; ++idx ) {
        vertices.push_back( groundVertex( 0.f, 0.f ) );
        vertices.push_back( groundVertex( 0.f, 1.f ) );
        vertices.push_back( groundVertex( 1.f, 0.f ) );
    }
    gfx::CompactMesh mesh;
    REQUIRE( gfx::MakeCompactMesh( vertices, {}, true, mesh ) );
    CHECK( mesh.positions.size() == 3 );

    auto normal { vertices };
    normal[ 3 ].normal = glm::normalize( glm::vec3 { 0.f, 1.f, 0.01f } );
    REQUIRE( gfx::MakeCompactMesh( normal, {}, true, mesh ) );
    CHECK( mesh.positions.size() == 4 );

    auto texture { vertices };
    texture[ 4 ].texture.x += 1.f;
    REQUIRE( gfx::MakeCompactMesh( texture, {}, true, mesh ) );
    CHECK( mesh.positions.size() == 4 );

    auto tangent { vertices };
    tangent[ 5 ].tangent.w = -tangent[ 5 ].tangent.w;
    REQUIRE( gfx::MakeCompactMesh( tangent, {}, true, mesh ) );
    CHECK( mesh.positions.size() == 4 );

    gfx::userdata_array userdata( vertices.size(), gfx::vertex_userdata { glm::vec4 { 0.f } } );
    userdata[ 3 ].data = { 1.f, 0.f, 0.f, 1.f };
    REQUIRE( gfx::MakeCompactMesh( vertices, userdata, true, mesh ) );
    CHECK( mesh.positions.size() == 4 );
    REQUIRE( mesh.userdata.size() == 4 );
    // the corner with its own user data keeps it
    CHECK( mesh.userdata[ mesh.indices[ 3 ] ].data == glm::vec4 { 1.f, 0.f, 0.f, 1.f } );
    CHECK( mesh.userdata[ mesh.indices[ 0 ] ].data == glm::vec4 { 0.f } );
}

TEST_CASE( "compact mesh: what isn't whole triangles of finite numbers is refused, and left to the plain path" ) {
    auto const vertices { groundGrid( 1 ) };
    gfx::CompactMesh mesh;
    CHECK_FALSE( gfx::MakeCompactMesh( {}, {}, false, mesh ) );

    auto cut { vertices };
    cut.pop_back();
    CHECK_FALSE( gfx::MakeCompactMesh( cut, {}, false, mesh ) );

    auto const nan { std::numeric_limits<float>::quiet_NaN() };
    auto const infinity { std::numeric_limits<float>::infinity() };
    for( auto const &spoil : std::array<void ( * )( gfx::basic_vertex &, float, float ), 4> {
             []( gfx::basic_vertex &vertex, float const bad, float ) { vertex.position.y = bad; },
             []( gfx::basic_vertex &vertex, float const bad, float ) { vertex.normal.x = bad; },
             []( gfx::basic_vertex &vertex, float, float const bad ) { vertex.texture.y = bad; },
             []( gfx::basic_vertex &vertex, float const bad, float ) { vertex.tangent.z = bad; } } ) {
        auto spoiled { vertices };
        spoil( spoiled[ 4 ], nan, infinity );
        CHECK_FALSE( gfx::MakeCompactMesh( spoiled, {}, false, mesh ) );
        CHECK( mesh.indices.empty() );
        CHECK( mesh.positions.empty() );
    }

    gfx::vertex_userdata const none { glm::vec4 { 0.f } };
    CHECK_FALSE( gfx::MakeCompactMesh( vertices, gfx::userdata_array( vertices.size() - 1, none ), false, mesh ) );
    CHECK( mesh.positions.empty() );
    CHECK( gfx::MakeCompactMesh( vertices, gfx::userdata_array( vertices.size(), none ), false, mesh ) );
}

TEST_CASE( "compact mesh: the tangent frame of a corner comes back from its quaternion" ) {
    gfx::vertex_array vertices { groundVertex( 0.f, 0.f ), groundVertex( 0.f, 1.f ), groundVertex( 1.f, 0.f ) };
    vertices[ 1 ].normal = glm::normalize( glm::vec3 { 0.3f, 1.f, -0.2f } );
    vertices[ 2 ].tangent = { 0.f, 0.f, 1.f, -1.f };
    gfx::CompactMesh mesh;
    REQUIRE( gfx::MakeCompactMesh( vertices, {}, true, mesh ) );
    REQUIRE( mesh.positions.size() == 3 );
    for( std::size_t index = 0; index < vertices.size(); ++index ) {
        auto const &vertex { vertices[ index ] };
        auto const frame { eu07m::decode_qtangent( mesh.attributes[ mesh.indices[ index ] ].qtangent ) };
        CHECK( glm::length( frame.normal - vertex.normal ) < 1e-3f );
        // the tangent as the shader takes it: square to the normal
        auto const tangent { glm::normalize( glm::vec3 { vertex.tangent } - vertex.normal * glm::dot( vertex.normal, glm::vec3 { vertex.tangent } ) ) };
        CHECK( glm::length( frame.tangent - tangent ) < 1e-3f );
        CHECK( frame.handedness == vertex.tangent.w );
        CHECK( mesh.attributes[ mesh.indices[ index ] ].texture == vertex.texture );
    }
}
