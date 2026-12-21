#include "stdafx.h"
#include "doctest.h"

#include <cmath>
#include <memory>
#include <numbers>
#include <string>

#include "rendering/common/wireice.h"
#include "utilities/parser.h"
#include "world/Traction.h"
#include "world/worldimport.h"

// what is made of a scenery read onto a body (world.planet) later than its points: the spans of the catenary keep the points of the
// scenery their catenary works in, the wind blows the wires across them in the plan, and a model made after the load stands upright on
// the body. on the plane each of them is what it always was

using namespace world_geometry;

namespace {

constexpr double degree { std::numbers::pi / 180.0 };

// the unit across a span as wire_sway_axis() of wire_sway.glsl works it out of param[1].xy, in floats as the shader does
glm::vec3 shader_axis( glm::vec3 const &Param ) {
    auto const level { Param.x * Param.x + Param.y * Param.y };
    return { Param.x, level < 0.99999f ? std::sqrt( 1.f - level ) : 0.f, Param.y };
}

// a span of the old catenary read from the text of its entry, as the catenary files make theirs (catenary_span_create())
std::unique_ptr<TTraction> span_from( glm::dvec3 const &Start, glm::dvec3 const &End ) {
    auto const point = []( glm::dvec3 const &Point ) { return std::to_string( Point.x ) + " " + std::to_string( Point.y ) + " " + std::to_string( Point.z ) + " "; };
    auto const rope { glm::dvec3 { 0.0, 1.4, 0.0 } };
    auto const body { "none 3000 800 0.01 cu 1.0 0 " + point( Start ) + point( End ) + point( Start + rope ) + point( End + rope ) + "1.0 5.0 2 0.0 vis endtraction" };
    scene::node_data const data;
    auto span { std::make_unique<TTraction>( data ) };
    cParser parser( body );
    span->Load( &parser, glm::dvec3 { 0.0 } );
    return span;
}

// the body and the placement of a scenery at the default anchor, with the plan of the fields over it, as the loader sets them
struct planet_scenery {
    scenery_placement placement { body::fictional_planet(), DefaultAnchor() };
    planet_scenery() {
        set_current_body( placement.Body );
        set_scenery_placement( placement );
        set_plan_anchor( placement.place( glm::dvec3 { 0.0 } ), glm::transpose( placement.frame( glm::dvec3 { 0.0 } ) ) );
    }
    ~planet_scenery() {
        clear_scenery_placement();
        clear_plan_anchor();
        set_current_body( body::plane() );
    }
    planet_scenery( planet_scenery const & ) = delete;
    planet_scenery &operator=( planet_scenery const & ) = delete;
};

} // namespace

TEST_SUITE( "planet placement" ) {

TEST_CASE( "a span read on the plane keeps its points: the catenary reads them, the wind blows it across in the world plan" ) {
    auto const span { span_from( { 10.0, 5.6, 20.0 }, { 40.0, 5.8, 60.0 } ) };
    CHECK_FALSE( span->HasSceneryAxes() );
    CHECK( span->SceneryPoint( 0 ) == span->pPoint1 );
    CHECK( span->SceneryPoint( 1 ) == span->pPoint2 );
    CHECK( span->SceneryPoint( 2 ) == span->pPoint3 );
    CHECK( span->SceneryPoint( 3 ) == span->pPoint4 );
    glm::dvec3 const inside { 25.0, 6.0, 41.0 };
    CHECK( span->SceneryToWorld( inside ) == inside );
    // the very numbers of the old sway axis
    auto const along { glm::dvec2 { span->pPoint2.x - span->pPoint1.x, span->pPoint2.z - span->pPoint1.z } };
    auto const length { glm::length( along ) };
    CHECK( span->sway_axis() == glm::dvec3 { -along.y / length, 0.0, along.x / length } );
}

TEST_CASE( "a span read onto the planet goes where the scenery puts it and keeps the points the catenary works in" ) {
    planet_scenery const scenery;
    glm::dvec3 const start { -300.0, 5.6, 200.0 };
    glm::dvec3 const end { -360.0, 5.8, 200.0 };
    auto const span { span_from( start, end ) };
    REQUIRE( span->HasSceneryAxes() );
    CHECK( span->SceneryPoint( 0 ) == start );
    CHECK( span->SceneryPoint( 1 ) == end );
    CHECK( glm::length( span->pPoint1 - scenery.placement.place( start ) ) < 1e-6 );
    CHECK( glm::length( span->pPoint2 - scenery.placement.place( end ) ) < 1e-6 );
    // a point of the catenary by the span goes to the world within a fraction of a millimetre of the placement
    CHECK( glm::length( span->SceneryToWorld( start ) - span->pPoint1 ) < 1e-9 );
    glm::dvec3 const hanger { -330.0, 6.9, 200.3 };
    CHECK( glm::length( span->SceneryToWorld( hanger ) - scenery.placement.place( hanger ) ) < 1e-3 );
}

TEST_CASE( "the wind blows a span on the planet across it and level, whichever way it runs" ) {
    planet_scenery const scenery;
    for( auto const heading : { 0.0, 30.0, 90.0, 135.0 } ) {
        glm::dvec3 const way { std::sin( heading * degree ), 0.0, std::cos( heading * degree ) };
        glm::dvec3 const start { 120.0, 5.6, -80.0 };
        auto const span { span_from( start, start + way * 60.0 ) };
        auto const axis { span->sway_axis() };
        auto const up { scenery.placement.Body.up( span->pPoint1 ) };
        CAPTURE( heading );
        CHECK( glm::length( axis ) == doctest::Approx( 1.0 ) );
        // level and across the span: before, a span running north was blown mostly up and down, into the pantographs
        CHECK( std::abs( glm::dot( axis, up ) ) < 1e-4 );
        CHECK( std::abs( glm::dot( axis, glm::normalize( span->pPoint2 - span->pPoint1 ) ) ) < 1e-3 );
    }
}

TEST_CASE( "the axes of the plan for a model made after the load: none on the plane, upright on the planet" ) {
    CHECK( PlanAxes( glm::dvec3 { 1.0e3, 2.0, -5.0e2 } ) == glm::dmat3 { 1.0 } );
    planet_scenery const scenery;
    auto const point { scenery.placement.place( glm::dvec3 { 2000.0, 0.0, -1500.0 } ) };
    auto const axes { PlanAxes( point ) };
    auto const up { scenery.placement.Body.up( point ) };
    CHECK( glm::length( axes[ 1 ] - up ) < 1e-12 );
    CHECK( glm::dot( axes[ 0 ], axes[ 2 ] ) == doctest::Approx( 0.0 ).epsilon( 1e-12 ) );
    CHECK( glm::length( glm::cross( axes[ 0 ], axes[ 1 ] ) - axes[ 2 ] ) < 1e-12 );
    // the north of the plan, the north of the scenery near its zero: within the turn of the vertical over the distance
    auto const frame { scenery.placement.frame( glm::dvec3 { 2000.0, 0.0, -1500.0 } ) };
    CHECK( glm::dot( axes[ 2 ], frame[ 2 ] ) > std::cos( 0.05 * degree ) );
}

TEST_CASE( "the drawn sway on the plane: the very param[1] of before, the shader's unit level" ) {
    for( auto const heading : { 0.0, 30.0, 90.0, 135.0, 200.0, 290.0 } ) {
        glm::dvec3 const axis { -std::cos( heading * degree ), 0.0, std::sin( heading * degree ) };
        auto const param { gfx::WireSwayParam( axis, 0.37 ) };
        CAPTURE( heading );
        // what scenewalk.cpp gave the shader before
        CHECK( param == glm::vec3 { static_cast<float>( axis.x ), static_cast<float>( axis.z ), 0.37f } );
        CHECK( shader_axis( param ) == glm::vec3 { param.x, 0.f, param.y } );
    }
    // a span shorter than a centimetre has no unit across it: nothing to blow
    CHECK( gfx::WireSwayParam( glm::dvec3 { 0.0 }, 0.37 ) == glm::vec3 { 0.f } );
}

TEST_CASE( "the drawn sway on the planet goes where the pantographs meet the wire, level and across the span" ) {
    planet_scenery const scenery;
    for( auto const heading : { 0.0, 30.0, 90.0, 135.0 } ) {
        glm::dvec3 const way { std::sin( heading * degree ), 0.0, std::cos( heading * degree ) };
        glm::dvec3 const start { 120.0, 5.6, -80.0 };
        auto const span { span_from( start, start + way * 60.0 ) };
        auto const axis { span->sway_axis() };
        for( auto const sway : { 0.4, -0.4 } ) {
            auto const param { gfx::WireSwayParam( axis, sway ) };
            auto const drawn { glm::dvec3 { shader_axis( param ) } * static_cast<double>( param.z ) };
            CAPTURE( heading );
            CAPTURE( sway );
            // the blow of the middle of the span the physics has (TTraction::sway_at()), to a fraction of a millimetre
            CHECK( glm::length( drawn - axis * sway ) < 1e-4 );
        }
    }
}

TEST_CASE( "a placement kept from the load is set again for a while, and only where none is set" ) {
    scenery_placement const kept { body::fictional_planet(), DefaultAnchor() };
    REQUIRE( current_scenery_placement() == nullptr );
    {
        PlacementResume const resumed { kept };
        REQUIRE( current_scenery_placement() != nullptr );
        CHECK( scenery_point( glm::dvec3 { 0.0 } ) == kept.place( glm::dvec3 { 0.0 } ) );
    }
    CHECK( current_scenery_placement() == nullptr );
    {
        PlacementResume const none { std::nullopt };
        CHECK( current_scenery_placement() == nullptr );
    }
    set_scenery_placement( { body::fictional_planet(), eu07_424_anchor(), glm::dvec3 { 100.0, 0.0, 0.0 } } );
    {
        PlacementResume const inner { kept };
        // the placement being read stays as it is
        CHECK( current_scenery_placement()->shift.x == 100.0 );
    }
    CHECK( current_scenery_placement() != nullptr );
    clear_scenery_placement();
}

}
