#include "stdafx.h"
#include "doctest.h"
#include "world/switchside.h"
#include "world/worldgeometry.h"

// the side a switch turns off to (world/switchside.h), which puts its blades and its trackbed on their sides: on the plane, and with
// the scenery on a curved body (world.planet), where the chords of the paths are of the world, not of the plane of the scenery

namespace {

// the switch zwr01 of td.scn (zwrl34r300): from the points along +z, the first path straight on for 34 m, the second one turning off
// to +x, to the left in the axes of the scenery (x west, y up, z north)
glm::dvec3 const start { 0.396825, 0.2, 336.111 };
glm::dvec3 const straight { 0.0, 0.0, 34.0 };
glm::dvec3 const left { 1.924595, 0.0, 33.927 };
glm::dvec3 const right { -1.924595, 0.0, 33.927 };

// a point or a chord of the scenery as the placement of world.planet puts it on the planet, its zero at latitude 0, longitude 0: there
// the vertical is +x of the body, the west -y, the north +z
glm::dvec3 on_planet( glm::dvec3 const &Scenery, double const Radius ) {
    return { Radius + Scenery.y, -Scenery.x, Scenery.z };
}

} // namespace

TEST_CASE( "switch side: the side the second path turns off to, on the plane" ) {
    using namespace world_geometry;
    REQUIRE( current_body() == body::plane() );
    CHECK_FALSE( switch_side::TurnsRight( start, straight, left ) );
    CHECK( switch_side::TurnsRight( start, straight, right ) );
    // turned by a half turn, along -z, where the headings go over from pi to -pi, it still turns off to the same side
    CHECK_FALSE( switch_side::TurnsRight( start, -straight, -left ) );
    CHECK( switch_side::TurnsRight( start, -straight, -right ) );
}

TEST_CASE( "switch side: on a curved body the side is the one of the plane of the scenery" ) {
    using namespace world_geometry;
    set_current_body( body::fictional_planet() );
    auto const radius { current_body().a };
    auto const at { on_planet( start, radius ) };
    // the chords of the world, with the drop of the surface over the length of the paths, as they come from the scenery put onto the planet
    auto const drop { glm::dvec3 { -( 370.0 * 370.0 - 336.0 * 336.0 ) / ( 2.0 * radius ), 0.0, 0.0 } };
    auto const chord = [ radius, drop ]( glm::dvec3 const &Scenery ) {
        return on_planet( Scenery, radius ) - on_planet( glm::dvec3 { 0.0 }, radius ) + drop; };
    // in the world the vertical is x: the heading taken from x and z, as on the plane, doesn't tell the sides apart
    CHECK_FALSE( switch_side::TurnsRight( at, chord( straight ), chord( left ) ) );
    CHECK( switch_side::TurnsRight( at, chord( straight ), chord( right ) ) );
    CHECK_FALSE( switch_side::TurnsRight( at, -chord( straight ), -chord( left ) ) );
    CHECK( switch_side::TurnsRight( at, -chord( straight ), -chord( right ) ) );
    // in a view of the thread the chords are in its local axes already, as on the plane
    {
        view_scope const view { at };
        CHECK_FALSE( switch_side::TurnsRight( view_point( at ), view_vector( chord( straight ) ), view_vector( chord( left ) ) ) );
        CHECK( switch_side::TurnsRight( view_point( at ), view_vector( chord( straight ) ), view_vector( chord( right ) ) ) );
    }
    set_current_body( body::plane() );
}
