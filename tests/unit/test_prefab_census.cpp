#include "stdafx.h"

#include "doctest.h"

#include "scratch.h"

#include "model/vertex.h"
#include "scene/prefabcensus.h"
#include "utilities/parser.h"

#include <stack>
#include <string>
#include <vector>

using namespace scene::prefab_census;

namespace {

// a triangle of a shape in its own frame
std::vector<world_vertex> triangle( double const Size ) {
    return {
        { { 0.0, 0.0, 0.0 }, { 0.f, 1.f, 0.f }, { 0.f, 0.f } },
        { { Size, 0.0, 0.0 }, { 0.f, 1.f, 0.f }, { 1.f, 0.f } },
        { { 0.0, 0.0, Size }, { 0.f, 1.f, 0.f }, { 0.f, 1.f } } };
}

// the key of an instance of two nodes, the second placed against the first
std::uint64_t pairKey( Placement const &First, Placement const &Second ) {
    auto const geometry { GeometryHash( triangle( 1.0 ), Look {} ) };
    return InstanceKey( { MakeNodeKey( geometry, First, First ), MakeNodeKey( geometry, First, Second ) } );
}

Placement placed( glm::dvec3 const Offset, float const Angle, glm::vec3 const Scale = glm::vec3 { 1.f } ) {
    return { Offset, { 0.f, Angle, 0.f }, Scale };
}

// the vertices of a shape of triangles, read up to its endtri
std::vector<world_vertex> readTriangles( cParser &Input ) {
    std::vector<double> values;
    for( auto value { Input.getToken<std::string>() }; value != "endtri"; value = Input.getToken<std::string>() ) {
        if( value != "end" ) { values.push_back( std::stod( value ) ); }
    }
    std::vector<world_vertex> vertices;
    for( std::size_t index = 0; index + 8 <= values.size(); index += 8 ) {
        vertices.push_back( { { values[ index ], values[ index + 1 ], values[ index + 2 ] },
                              { values[ index + 3 ], values[ index + 4 ], values[ index + 5 ] },
                              { values[ index + 6 ], values[ index + 7 ] } } );
    }
    return vertices;
}

// reads the scenery as the loader does for the census: the transformations, and the shapes of triangles with the root template
// instance each comes from
Summary readScenery( test::scratch_folder const &Folder, std::string const &File ) {
    cParser input { File, cParser::buffer_FILE, Folder.path(), true };
    std::stack<glm::dvec3> offsets;
    glm::vec3 rotation { 0.f };
    Census census;
    auto token { input.getToken<std::string>() };
    while( false == token.empty() ) {
        if( token == "origin" ) {
            glm::dvec3 offset;
            input.getTokens( 3 );
            input >> offset.x >> offset.y >> offset.z;
            offsets.push( offset + ( offsets.empty() ? glm::dvec3 { 0.0 } : offsets.top() ) );
        }
        else if( token == "endorigin" ) {
            offsets.pop();
        }
        else if( token == "rotate" ) {
            input.getTokens( 3 );
            input >> rotation.x >> rotation.y >> rotation.z;
        }
        else if( token == "node" ) {
            input.getTokens( 4 ); // the ranges, the name, the type
            auto texture { input.getToken<std::string>() };
            auto const vertices { readTriangles( input ) };
            Look look;
            look.material = texture;
            auto const instance { input.RootTemplate() };
            census.Add( instance.number, instance.file, vertices, look, { offsets.empty() ? glm::dvec3 { 0.0 } : offsets.top(), rotation, glm::vec3 { 1.f } } );
        }
        token = input.getToken<std::string>();
    }
    return census.Summarise( 5 );
}

// grass.inc of the game data, its triangles cut down: texture, x, y, z, angle, name
constexpr char const *grassTemplate {
    "origin (p2) (p3) (p4)\nrotate 0 (p5) 0\n"
    "node 300 0 (p6) triangles (p1)\n"
    "-1 1.5 1 0 0 1 0 1 end\n-1 0 1 0 0 1 0 0 end\n1 1.5 -1 0 0 1 1 1\nendtri\n"
    "rotate 0 0 0\nendorigin\n" };
// krzak.inc of the game data: three of grass.inc in a row, each turned by its own angle of 0, whatever the angle of the bush
constexpr char const *bushTemplate {
    "origin (p2) (p3) (p4)\nrotate 0 (p5) 0\n"
    "include grass.inc (p1) 0 0 1.25 0 a end\n"
    "include grass.inc (p1) 0 0 0 0 b end\n"
    "include grass.inc (p1) 0 0 -1.25 0 c end\n"
    "rotate 0 0 0\nendorigin\n" };

} // namespace

TEST_CASE( "a template placed anywhere, or turned as a whole, makes the same geometry" ) {
    auto const here { pairKey( placed( { 0.0, 0.0, 0.0 }, 0.f ), placed( { 2.0, 0.0, 0.0 }, 0.f ) ) };
    // moved
    CHECK( pairKey( placed( { 1000.0, 5.0, -300.0 }, 0.f ), placed( { 1002.0, 5.0, -300.0 }, 0.f ) ) == here );
    // turned about Y as a whole: the second node is where the turn takes it
    auto const angle { 37.f };
    auto const turned { glm::rotateY( glm::dvec3 { 2.0, 0.0, 0.0 }, static_cast<double>( glm::radians( angle ) ) ) };
    CHECK( pairKey( placed( { 50.0, 0.0, 50.0 }, angle ), placed( glm::dvec3 { 50.0, 0.0, 50.0 } + turned, angle ) ) == here );
    // the second node somewhere else, or turned against the first
    CHECK( pairKey( placed( { 0.0, 0.0, 0.0 }, 0.f ), placed( { 2.0, 0.0, 0.5 }, 0.f ) ) != here );
    CHECK( pairKey( placed( { 0.0, 0.0, 0.0 }, 0.f ), placed( { 2.0, 0.0, 0.0 }, 90.f ) ) != here );
    // the order the nodes come in doesn't matter
    auto const geometry { GeometryHash( triangle( 1.0 ), Look {} ) };
    auto const first { placed( { 0.0, 0.0, 0.0 }, 0.f ) };
    auto const second { placed( { 2.0, 0.0, 0.0 }, 0.f ) };
    CHECK( InstanceKey( { MakeNodeKey( geometry, first, second ), MakeNodeKey( geometry, first, first ) } ) == here );
}

TEST_CASE( "the scale of the scenery doesn't split the geometry, as the loader doesn't scale shapes" ) {
    auto const here { pairKey( placed( { 0.0, 0.0, 0.0 }, 0.f ), placed( { 2.0, 0.0, 0.0 }, 0.f ) ) };
    CHECK( pairKey( placed( { 0.0, 0.0, 0.0 }, 0.f, { 2.f, 1.f, 3.f } ), placed( { 2.0, 0.0, 0.0 }, 0.f, { 2.f, 1.f, 3.f } ) ) == here );
}

TEST_CASE( "the vertices and the look split the geometry" ) {
    auto const plain { GeometryHash( triangle( 1.0 ), Look {} ) };
    CHECK( GeometryHash( triangle( 1.0 ), Look {} ) == plain );
    CHECK( GeometryHash( triangle( 1.5 ), Look {} ) != plain );
    Look textured;
    textured.material = "wiejskie/pole";
    CHECK( GeometryHash( triangle( 1.0 ), textured ) != plain );
    Look same;
    same.material = "wiejskie/pole";
    CHECK( GeometryHash( triangle( 1.0 ), same ) == GeometryHash( triangle( 1.0 ), textured ) );
    Look farther;
    farther.rangeMaxSquared = 300.0 * 300.0;
    CHECK( GeometryHash( triangle( 1.0 ), farther ) != plain );
}

TEST_CASE( "an INST carries a scale per axis only where it gives what the scenery's scale gives" ) {
    CHECK( InstCarries( placed( {}, 37.f ) ) );
    CHECK( InstCarries( placed( {}, 37.f, { 2.f, 2.f, 2.f } ) ) );
    CHECK( InstCarries( placed( {}, 37.f, { 2.f, 5.f, 2.f } ) ) );
    CHECK( InstCarries( placed( {}, 90.f, { 2.f, 1.f, 3.f } ) ) );
    CHECK( InstCarries( placed( {}, -180.f, { 2.f, 1.f, 3.f } ) ) );
    CHECK_FALSE( InstCarries( placed( {}, 37.f, { 2.f, 1.f, 3.f } ) ) );
    CHECK_FALSE( InstCarries( { {}, { 10.f, 0.f, 0.f }, { 2.f, 5.f, 2.f } } ) );
    CHECK( InstCarries( { {}, { 10.f, 0.f, 0.f }, { 2.f, 2.f, 2.f } } ) );
}

TEST_CASE( "the census groups the root template instances by the geometry they make" ) {
    test::scratch_folder const folder { "prefab_census" };
    folder.write( "grass.inc", grassTemplate );
    folder.write( "krzak.inc", bushTemplate );
    folder.write( "main.scn",
        // two bushes far apart, turned differently: the angle of krzak.inc never reaches a triangle, as each grass.inc sets its own
        "include krzak.inc trawa.dds 100 0 100 0 end\n"
        "include krzak.inc trawa.dds -500 3 20 73.5 end\n"
        // grass with other names only, placed and turned anywhere: one geometry
        "include grass.inc trawa.dds 10 0 10 0 first end\n"
        "include grass.inc trawa.dds 40 1 -10 15 second end\n"
        // another texture: another geometry
        "include grass.inc kwiaty.dds 10 0 10 0 third end\n"
        // a shape of no template
        "node 100 0 loose triangles ziemia.dds 0 0 0 0 1 0 0 0 end 1 0 0 0 1 0 1 0 end 0 0 1 0 1 0 0 1 endtri\n" );
    auto const summary { readScenery( folder, "main.scn" ) };
    CHECK( summary.instances == 5 );
    CHECK( summary.geometries == 3 );
    CHECK( summary.templateCorners == 2 * 9 + 3 * 3 );
    CHECK( summary.otherCorners == 3 );
    REQUIRE( summary.top.size() == 2 );
    CHECK( summary.top[ 0 ].file == "krzak.inc" );
    CHECK( summary.top[ 0 ].instances == 2 );
    CHECK( summary.top[ 0 ].geometries == 1 );
    CHECK( summary.top[ 1 ].file == "grass.inc" );
    CHECK( summary.top[ 1 ].instances == 3 );
    CHECK( summary.top[ 1 ].geometries == 2 );
    // a geometry of 3 welded vertices and 3 corners for grass (two of them), 9 for a bush; 32 B for each instance
    CHECK( summary.basicBytes == summary.templateCorners * 48 );
    CHECK( summary.compactBytes == 3 * ( 3 * 28 + 3 * 4 ) + 2 * ( 9 * 28 + 9 * 4 ) );
    CHECK( summary.prefabBytes == 2 * ( 3 * 28 + 3 * 2 ) + ( 9 * 28 + 9 * 2 ) + 5 * 32 );
    CHECK( summary.uncarried == 0 );
    CHECK( SummaryLines( summary ).size() == 4 );
}

TEST_CASE( "consecutive instances of the same template are told apart" ) {
    test::scratch_folder const folder { "prefab_census_instances" };
    folder.write( "grass.inc", grassTemplate );
    folder.write( "main.scn",
        "include grass.inc trawa.dds 0 0 0 0 a end\ninclude grass.inc trawa.dds 0 0 0 0 b end\ninclude grass.inc trawa.dds 0 0 0 0 c end\n" );
    auto const summary { readScenery( folder, "main.scn" ) };
    CHECK( summary.instances == 3 );
    CHECK( summary.geometries == 1 );
}
