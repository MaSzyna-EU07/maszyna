/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "world/catenary_span.h"

#include <algorithm>
#include <format>
#include <iterator>
#include <array>
#include <chrono>
#include <cstddef>
#include <functional>
#include <filesystem>
#include <map>
#include <ranges>
#include <numbers>
#include <numeric>
#include <memory>

#include "world/Traction.h"
#include "world/catenary_network.h"
#include "utilities/globalgraphics.h"
#include "utilities/Logs.h"
#include "rendering/renderer.h"
#include "utilities/utilities.h"
#include "world/worldgeometry.h"

#include <fstream>
#include <locale>
#include <sstream>

catenary_settings CatenarySettings;
catenary_fitting_hooks CatenaryFittings;

catenary_crossing_candidates &
catenary_crossing_hook() {
    static catenary_crossing_candidates hook { nullptr };
    return hook;
}

// bank for the solids of a span with the chunks made in it so far: when the solids are loaded again the same chunks are filled (emptied when
// released), new ones are made only the first time - the bank doesn't grow each time the camera comes near
struct solid_bank {
    gfx::geometrybank_handle handle;
    gfx::geometrybank_handle textured; // of the fittings from models, made anew by the distance without the rest of the solids
    catenary_solid chunks;
};

// parts of a single model in a span
struct fitting_batch {
    std::string model;
    std::vector<catenary_fitting_place> places;
};

// state of a span drawn by the type of the catenary
struct catenary_span {
    std::string symbol;                                         // type of the catenary of the word "type"
    catenary::network_definition const *definition { nullptr }; // description of the type in the catalogue; nullptr when there is none or the span can't be computed
    std::vector<double> hangergaps;                             // distances of the droppers chosen for the length of the span; empty = a section without droppers
    solid_bank solidbank;                                       // separate bank for the solids of this span
    catenary_solid solid;                                       // solids to be seen from near
    bool solidloaded { false };
    bool solidprofiled { false };                               // the contact wire of the solids has the section Djp, not a hexagon
    int solidlod { -1 };                                        // LOD of the fittings from models in the solids (0-3); -1 - without models
    std::vector<fitting_batch> clamps;                          // places of the fittings from models in the solids, the same at every LOD
    std::array<std::vector<catenary::solid_vertex>, kRopeLooks> attached; // attached steel solids (rope of an anchoring) by the bucket of the steel, axes of the scenery
    std::vector<catenary::solid_vertex> attached_copper;        // attached solid in the colour of the wires (cords of cantilevers), axes of the scenery
    std::array<std::vector<catenary::solid_vertex>, kAluStates> attached_alu;   // attached aluminium solids (AFL wires, LPN cables) by their state
    std::array<std::vector<catenary::solid_vertex>, kPaintLooks> attached_paint; // number plates of masts by the bucket of the paint
    std::vector<catenary::vec3> attached_lines;                 // attached cords as sections (pairs of points) in the lines of the span - from afar
    std::shared_ptr<catenary::network_definition> own;          // copy of the type with the tension of the word "tension"
    std::array<bool, 2> rope2set { false, false };                        // ends of the second messenger wire of the word "rope2"
    std::array<catenary::vec3, 2> rope2;
    std::array<double, 2> spread { 0.0, 0.0 };                            // spacing of the contact wires in the clamps at the ends of the word "spread"
    bool pulled { false };                                      // part of a distance divided by pull-offs (the word "pull")
    std::array<double, 2> pull { 0.0, 0.0 };                              // start of the span from the first suspension of the distance and the length of the distance
    std::array<bool, 2> gapped { false, false };                          // gap for a section insulator: [0] contact wires, [1] messenger wire
    std::array<std::array<double, 2>, 2> gap {};          // from - to, in the plan from pPoint1
    std::array<bool, 2> anchored { false, false };                        // the end of the span at an anchoring (the word "anchored")
    bool undropped { false };                                             // its droppers aren't drawn (catenary_span_undropped())
    bool held { false };                                                  // its contact wires hang on another chain, bent at the ends (catenary_span_bends())
    std::array<double, 2> bends { 0.0, 0.0 };
    std::array<bool, 2> no_y { false, false };                            // mast without Y at the end of the span (the word "noy")
};

namespace {


catenary::network_definition const *
definition( TTraction const &Traction ) {
    return ( Traction.m_catenaryspan ? Traction.m_catenaryspan->definition : nullptr );
}

catenary::span_points
points( TTraction const &Traction ) {
    catenary::span_points result {
        { Traction.SceneryPoint( 0 ).x, Traction.SceneryPoint( 0 ).y, Traction.SceneryPoint( 0 ).z },
        { Traction.SceneryPoint( 1 ).x, Traction.SceneryPoint( 1 ).y, Traction.SceneryPoint( 1 ).z },
        { Traction.SceneryPoint( 2 ).x, Traction.SceneryPoint( 2 ).y, Traction.SceneryPoint( 2 ).z },
        { Traction.SceneryPoint( 3 ).x, Traction.SceneryPoint( 3 ).y, Traction.SceneryPoint( 3 ).z } };
    if( Traction.m_catenaryspan ) {
        auto const &span { *Traction.m_catenaryspan };
        result.messenger2_start_set = span.rope2set[ 0 ];
        result.messenger2_end_set = span.rope2set[ 1 ];
        result.messenger2_start = span.rope2[ 0 ];
        result.messenger2_end = span.rope2[ 1 ];
        result.contact_spread[ 0 ] = span.spread[ 0 ];
        result.contact_spread[ 1 ] = span.spread[ 1 ];
    }
    return result;
}

// length of the Y suspension which the type of the catenary provides at the suspension at the end End (0: Point1, 1: Point2); 0 when there is none. With a system
// height below 1 m the shortest one of the table of the type, at a mast without Y (the word "noy") none (user 2026-12-13)
double
y_length( TTraction const &Traction, int const End ) {

    auto const *type { definition( Traction ) };
    if( type == nullptr ) { return 0.0; }
    if( Traction.m_catenaryspan->hangergaps.empty() ) { return 0.0; } // section without droppers
    if( type->type.y_tension <= 0.0 ) { return 0.0; }
    if( Traction.m_catenaryspan->no_y[ End ] ) { return 0.0; }
    auto const length { std::hypot( Traction.SceneryPoint( 1 ).x - Traction.SceneryPoint( 0 ).x, Traction.SceneryPoint( 1 ).z - Traction.SceneryPoint( 0 ).z ) };
    // span divided by a pull-off: the Y rope by the whole distance between the suspensions
    auto const span { Traction.m_catenaryspan->pulled ? Traction.m_catenaryspan->pull[ 1 ] : length };
    auto const height { End == 0 ? Traction.SceneryPoint( 2 ).y - Traction.SceneryPoint( 0 ).y : Traction.SceneryPoint( 3 ).y - Traction.SceneryPoint( 1 ).y };
    auto const ylength { type->type.y_length( span, height ) };
    return ( ylength < length ? ylength : 0.0 );
}

// the end of the span (0: Point1, 1: Point2) is at a pull-off, not at a suspension
bool
pull_end( TTraction const &Traction, int const End ) {
    if( !Traction.m_catenaryspan || false == Traction.m_catenaryspan->pulled ) { return false; }
    auto const &pull { Traction.m_catenaryspan->pull };
    auto const length { std::hypot( Traction.SceneryPoint( 1 ).x - Traction.SceneryPoint( 0 ).x, Traction.SceneryPoint( 1 ).z - Traction.SceneryPoint( 0 ).z ) };
    return ( End == 0 ? pull[ 0 ] > 0.01 : pull[ 0 ] + length < pull[ 1 ] - 0.01 );
}

// gap for a section insulator (contact or messenger wire) nearer to the suspension at the end End than Reach (in the plan)
bool
gap_within( TTraction const &Traction, int const End, double const Reach ) {
    if( false == static_cast<bool>( Traction.m_catenaryspan ) ) { return false; }
    auto const &span { *Traction.m_catenaryspan };
    auto const length { std::hypot( Traction.SceneryPoint( 1 ).x - Traction.SceneryPoint( 0 ).x, Traction.SceneryPoint( 1 ).z - Traction.SceneryPoint( 0 ).z ) };
    for( int which = 0; which < 2; ++which ) {
        if( false == span.gapped[ which ] ) { continue; }
        auto const closest { End == 0 ? span.gap[ which ][ 0 ] : length - span.gap[ which ][ 1 ] };
        if( closest < Reach ) { return true; }
    }
    return false;
}

// whether there is a Y rope common with the neighbouring span at the suspension on the side of the given end (0: Point1, 1: Point2).
// a Y rope is a single rope for two spans, so it is there only when both spans provide it, of the same length
// and of the same wires, and their messenger wires meet at one point
bool
y_at( TTraction const &Traction, int const End ) {

    auto const ylength { y_length( Traction, End ) };
    if( ylength <= 0.0 ) { return false; }
    // there is no Y rope at a pull-off (a pull-off doesn't suspend the catenary)
    if( pull_end( Traction, End ) ) { return false; }
    auto const *neighbour { Traction.hvNext[ End ] };
    if( neighbour == nullptr ) { return false; }
    auto const neighbourend { Traction.iNext[ End ] };
    if( neighbour->hvNext[ neighbourend ] != &Traction ) { return false; }
    if( std::abs( y_length( *neighbour, neighbourend ) - ylength ) > 0.01 ) { return false; }
    auto const *own { definition( Traction ) };
    auto const *neighbourdefinition { definition( *neighbour ) };
    if( own == nullptr || neighbourdefinition == nullptr ) { return false; }
    auto const &type { own->type };
    if( auto const &neighbourtype { neighbourdefinition->type }; type.y_tension != neighbourtype.y_tension
     || type.y_mass != neighbourtype.y_mass
     || type.messenger_count != neighbourtype.messenger_count ) {
        return false;
    }
    // a section insulator (or the insulators of an insulated overlap) nearer to the suspension than the Y reaches, on either side: there is no Y at this
    // suspension - its rope would short the insulator (user 2026-11-22: "it is so in the field")
    if( gap_within( Traction, End, 0.5 * ylength ) || gap_within( *neighbour, neighbourend, 0.5 * ylength ) ) { return false; }
    auto const &rope { End == 0 ? Traction.SceneryPoint( 2 ) : Traction.SceneryPoint( 3 ) };
    auto const &neighbourrope { neighbourend == 0 ? neighbour->SceneryPoint( 2 ) : neighbour->SceneryPoint( 3 ) };
    return ( glm::length( rope - neighbourrope ) < 0.05 );
}

// the height over the straight line of contact wires bent at the ends of a span of the length Length: a parabola over kBendReach on each side of the
// bend (an ASSUMPTION, close to what the weight and the tension of two wires give)
double constexpr kBendReach { 5.0 };
double
bend_height( std::array<double, 2> const &Bends, double const Length, double const X ) {
    auto const reach { std::min( kBendReach, 0.5 * Length ) };
    auto const from_end = [ reach ]( double const Bend, double const Distance ) {
        auto const left { std::max( 0.0, reach - Distance ) };
        return Bend * left * left / ( 4.0 * reach );
    };
    return from_end( Bends[ 0 ], X ) + from_end( Bends[ 1 ], Length - X );
}

// computes the span alone, with the Y ropes where they are common with the neighbours; false when it can't (reports the error once)
bool
solve( TTraction const &Traction, catenary::span_solution &Solution ) {

    auto const *type { definition( Traction ) };
    if( type == nullptr ) { return false; }

    auto spanpoints { points( Traction ) };
    for( int end = 0; end < 2; ++end ) { spanpoints.y_length[ end ] = y_length( Traction, end ); }
    if( std::string error; false == catenary::solve_span_points( *type, Traction.m_catenaryspan->hangergaps, spanpoints, y_at( Traction, 0 ), y_at( Traction, 1 ), Solution, error ) ) {
        ErrorLog(
            "Bad scenario: traction piece \"" + Traction.name() + "\" of type \"" + Traction.m_catenaryspan->symbol + "\" at location " + to_string( Traction.SceneryPoint( 0 ) )
            + " can't be calculated, " + error + "; legacy geometry used instead" );
        Traction.m_catenaryspan->definition = nullptr;
        return false;
    }
    auto const &anchored { Traction.m_catenaryspan->anchored };
    if( Traction.m_catenaryspan->hangergaps.empty() && anchored[ 0 ] != anchored[ 1 ] ) {
        Solution.result.anchor_droppers = catenary::anchor_dropper_places( Solution.length, anchored[ 0 ] );
    }
    if( Traction.m_catenaryspan->held ) {
        auto &contact { Solution.result.contact };
        contact.clear();
        auto const pieces { std::max( 1, static_cast<int>( std::ceil( Solution.length ) ) ) };
        for( int piece = 0; piece <= pieces; ++piece ) {
            auto const x { Solution.length * piece / pieces };
            contact.push_back( { x, bend_height( Traction.m_catenaryspan->bends, Solution.length, x ) } );
        }
    }
    return true;
}

// half of the Y rope on the side of the given end, to be agreed with the neighbouring span; false when the span can't be computed
bool
y_half( TTraction const &Traction, int const End, catenary::y_half &Half ) {

    catenary::span_solution solution;
    if( false == solve( Traction, solution ) ) { return false; }
    Half = ( End == 0 ? solution.result.y_half_start : solution.result.y_half_end );
    return true;
}

// computes the span and makes the Y ropes agree with the neighbouring spans, so that the halves meet on the axis of the suspension
bool
solve_joined( TTraction const &Traction, catenary::span_solution &Solution ) {

    if( false == solve( Traction, Solution ) ) { return false; }
    int end { 0 };
    while( end < 2 ) {
        if( false == y_at( Traction, end ) ) { ++end; continue; }
        catenary::y_half neighbourhalf;
        if( y_half( *Traction.hvNext[ end ], Traction.iNext[ end ], neighbourhalf ) ) {
            catenary::join_y( *definition( Traction ), Solution, end == 1, neighbourhalf );
            ++end;
        }
        else {
            // the neighbour can't be computed after all and will be drawn in the old way, so there won't be a Y rope here
            if( false == solve( Traction, Solution ) ) { return false; }
            end = 0; // again, without this neighbour now
        }
    }
    return true;
}

// distance of a point in the plan from the first end of the span, along the span
double
plan_along( TTraction const &Traction, catenary::vec3 const &Point ) {
    auto const dx { Traction.SceneryPoint( 1 ).x - Traction.SceneryPoint( 0 ).x };
    auto const dz { Traction.SceneryPoint( 1 ).z - Traction.SceneryPoint( 0 ).z };
    auto const length { std::hypot( dx, dz ) };
    if( length < 1e-6 ) { return 0.0; }
    return ( ( Point.x - Traction.SceneryPoint( 0 ).x ) * dx + ( Point.z - Traction.SceneryPoint( 0 ).z ) * dz ) / length;
}

// whether a place lies in a gap for a section insulator: Which 0 - of the contact wires, 1 - of the messenger wire
bool
in_gap( catenary_span const &Span, int const Which, double const At ) {
    return Span.gapped[ Which ] && At > Span.gap[ Which ][ 0 ] && At < Span.gap[ Which ][ 1 ];
}

// a remnant of a wire beside a gap shorter than this isn't drawn: the trace left at a mast for the circuit (section_gap_text()), m
double constexpr kGapRemnant { 0.03 };

// section of a contact or messenger wire without its part in the gap; A, B - positions of its ends along the span
void
keep_outside_gap( catenary::span_element const &element, double const a, double const b, double const g0, double const g1, std::vector<catenary::span_element> &kept ) {
    auto const lo { std::min( a, b ) };
    auto const hi { std::max( a, b ) };
    if( hi <= g0 || lo >= g1 || hi - lo < 1e-9 ) { kept.push_back( element ); return; }
    auto const lerp = []( catenary::vec3 const &A, catenary::vec3 const &B, double const T ) {
        return catenary::vec3 { A.x + ( B.x - A.x ) * T, A.y + ( B.y - A.y ) * T, A.z + ( B.z - A.z ) * T };
    };
    // parts of the section before the gap and beyond it
    auto const at = [ & ]( double const D ) { return lerp( element.from, element.to, ( D - a ) / ( b - a ) ); };
    if( g0 - lo > kGapRemnant ) {
        auto piece { element };
        if( a < b ) { piece.to = at( g0 ); } else { piece.from = at( g0 ); }
        kept.push_back( piece );
    }
    if( hi - g1 > kGapRemnant ) {
        auto piece { element };
        if( a < b ) { piece.from = at( g1 ); } else { piece.to = at( g1 ); }
        kept.push_back( piece );
    }
}

// gaps for a section insulator: the sections of the contact wires and of the messenger wire in a gap cut out, the droppers and their clamps in the gaps removed
void
cut_gaps( TTraction const &Traction, catenary::span_geometry &Geometry ) {
    if( false == static_cast<bool>( Traction.m_catenaryspan ) ) { return; }
    auto const &span { *Traction.m_catenaryspan };
    if( false == span.gapped[ 0 ] && false == span.gapped[ 1 ] ) { return; }
    std::vector<catenary::span_element> kept;
    kept.reserve( Geometry.elements.size() );
    for( auto const &element : Geometry.elements ) {
        using enum catenary::element_kind;
        int which { -1 };
        if( element.kind == contact ) { which = 0; }
        else if( element.kind == messenger ) { which = 1; }
        auto const a { plan_along( Traction, element.from ) };
        auto const b { plan_along( Traction, element.to ) };
        if( which < 0 ) {
            // dropper from the messenger to the contact wire (or another link) in a gap of either of them - left out
            if( element.kind == hanger && ( in_gap( span, 0, a ) || in_gap( span, 1, a ) ) ) { continue; }
            kept.push_back( element );
            continue;
        }
        if( false == span.gapped[ which ] ) { kept.push_back( element ); continue; }
        keep_outside_gap( element, a, b, span.gap[ which ][ 0 ], span.gap[ which ][ 1 ], kept );
    }
    Geometry.elements.swap( kept );
    Geometry.fittings.erase(std::ranges::remove_if(Geometry.fittings, [ & ]( catenary::span_fitting const &F ) {
            auto const d { plan_along( Traction, F.position ) };
            using enum catenary::fitting_kind;
            return ( F.kind == rope_clamp || F.kind == wire_clamp || F.kind == spacer ) && ( in_gap( span, 0, d ) || in_gap( span, 1, d ) ); }).begin(), Geometry.fittings.end());
}

// collects the elements of the span: computed, with the Y ropes agreed with the neighbours in the plan too; Gaps - with the gaps for a section insulator
bool
build( TTraction const &Traction, catenary::span_geometry &Geometry, bool const Gaps = true ) {

    catenary::span_solution solution;
    if( false == solve_joined( Traction, solution ) ) { return false; }
    auto const spanpoints { points( Traction ) };
    // course of the Y ropes in the plan, common with the neighbouring span: on a curve the rope passes beside the bend of the messenger wire at the suspension
    std::array<catenary::y_plan, 2> plans;
    for( int end = 0; end < 2; ++end ) {
        if( false == y_at( Traction, end ) ) { continue; }
        auto const &neighbour { *Traction.hvNext[ end ] };
        catenary::span_solution neighboursolution;
        if( false == solve_joined( neighbour, neighboursolution ) ) { continue; }
        plans[ end ] =
            catenary::solve_y_plan(
                *definition( Traction ),
                catenary::make_y_side( solution, spanpoints, end == 1 ),
                catenary::make_y_side( neighboursolution, points( neighbour ), Traction.iNext[ end ] == 1 ) );
    }
    catenary::build_geometry( *definition( Traction ), solution, spanpoints, Traction.WireOffset, Geometry, plans[ 0 ], plans[ 1 ] );
    if( Gaps ) { cut_gaps( Traction, Geometry ); }
    if( Traction.m_catenaryspan->undropped ) {
        std::erase_if( Geometry.elements, []( catenary::span_element const &Element ) { return Element.kind == catenary::element_kind::hanger; } );
        std::erase_if( Geometry.fittings, []( catenary::span_fitting const &Fitting ) { return Fitting.kind == catenary::fitting_kind::rope_clamp || Fitting.kind == catenary::fitting_kind::wire_clamp; } );
    }
    return true;
}

// a point of the span (SceneryPoint()) as a vertex about the origin of the span: on a span put onto a body (world.planet) from the axes
// of the scenery through the world into the view of the thread, where its lines are made (world_geometry::insert_in_world() turns them
// back); as it is otherwise
gfx::basic_vertex
vertex( TTraction const &Traction, catenary::vec3 const &Point ) {
    glm::dvec3 at { Point.x, Point.y, Point.z };
    if( Traction.HasSceneryAxes() ) { at = world_geometry::view_point( Traction.SceneryToWorld( at ) ); }
    gfx::basic_vertex result;
    result.position =
        glm::vec3(
            at.x - Traction.m_origin.x,
            at.y - Traction.m_origin.y,
            at.z - Traction.m_origin.z );
    return result;
}

// changes solids into vertices for a geometry bank
gfx::vertex_array
vertices( TTraction const &Traction, std::vector<catenary::solid_vertex> const &Solid ) {
    gfx::vertex_array result;
    result.reserve( Solid.size() );
    for( auto const &point : Solid ) {
        auto item { vertex( Traction, point.position ) };
        item.normal = glm::vec3( point.normal.x, point.normal.y, point.normal.z );
        result.emplace_back( item );
    }
    return result;
}

// material of the solids of the spans (Jan, 2026-11-28: "properly, with an honest material"); taken once, with the first solid
struct solid_material {
    int handle { null_handle };
    bool fetched { false };
};
solid_material &
SolidMaterial() {
    static solid_material material;
    return material;
}

void
fetch_solid_material() {
    auto &material { SolidMaterial() };
    if( material.fetched ) { return; }
    material.fetched = true;
    // a material of our own only when it is in the data of the game: a missing file would give the error texture
    if( std::error_code error; std::filesystem::exists( "textures/siec_trakcyjna/przewody.mat", error ) ) { material.handle = GfxRenderer->Fetch_Material( "siec_trakcyjna/przewody" ); }
    if( material.handle == null_handle ) { material.handle = GfxRenderer->Fetch_Material( "colored" ); }
}

// empties a chunk of geometry and frees its memory
void
release( gfx::geometry_handle const &Geometry ) {
    if( Geometry == null_handle ) { return; }
    gfx::vertex_array empty;
    gfx::userdata_array userdata;
    GfxRenderer->Replace( empty, userdata, Geometry, GL_TRIANGLES );
}

// banks of the solids of spans which were removed or loaded again, to be used again. The bank manager doesn't remove banks, and the editor
// made a span anew each frame while a slider was dragged - each with a new bank of its own (2026-11-06)
std::vector<solid_bank> &
SolidBanks() {
    static std::vector<solid_bank> banks;
    return banks;
}

// solid in a chunk of the bank of the span: a chunk made before gets it in place of its former content (emptied when it was released),
// a new one is made only the first time. Returns the handle for drawing; empty when there is nothing to draw
gfx::geometry_handle
fill_chunk( gfx::geometrybank_handle const &Bank, gfx::geometry_handle &Chunk, gfx::vertex_array Data ) {
    if( Data.empty() ) { return {}; }
    gfx::userdata_array userdata;
    if( Chunk == null_handle ) {
        Chunk = GfxRenderer->Insert( Data, userdata, Bank, GL_TRIANGLES );
    }
    else {
        GfxRenderer->Replace( Data, userdata, Chunk, GL_TRIANGLES );
    }
    return Chunk;
}

// empties all the solids of a span
void
release_solid( catenary_solid const &Solid ) {
    release( Solid.wires );
    release( Solid.fittings );
    release( Solid.rope );
    for( auto const &aged : Solid.rope_aged ) { release( aged ); }
    release( Solid.copper );
    release( Solid.bronze );
    release( Solid.textured );
    for( auto const &alu : Solid.alu ) { release( alu ); }
    for( auto const &paint : Solid.paint ) { release( paint ); }
}

// the solids of a span emptied; the bank stays with the description (Keep) or goes back to the pool
void
give_back_solid( catenary_span &Span, bool const Keep ) {
    if( Span.solidloaded ) { release_solid( Span.solid ); }
    Span.solid = {};
    Span.solidloaded = false;
    if( Keep || Span.solidbank.handle == null_handle ) { return; }
    SolidBanks().push_back( Span.solidbank );
    Span.solidbank = {};
}

// look of the metal: [ metal: copper, aluminium, silicon bronze (messenger wires only) ][ wire, fitting ][ state: new, used, black, tarnished ]
// the fittings of a copper catenary are of bronze or brass. Black (Jan, 2026-11-01): matt, almost without gloss - values by eye
struct metal_table {
    std::array<std::array<std::array<catenary_metal, 4>, 2>, 3> look { {
        { { { { { { 0.89f, 0.59f, 0.50f }, 0.9f, 0.65f, 0.60f }, { { 0.50f, 0.30f, 0.16f }, 0.8f, 0.18f, 0.15f }, { { 0.11f, 0.09f, 0.08f }, 0.5f, 0.08f, 0.05f }, { { 0.30f, 0.52f, 0.46f }, 0.3f, 0.10f, 0.10f } } },
          { { { { 0.94f, 0.66f, 0.50f }, 0.85f, 0.55f, 0.50f }, { { 0.52f, 0.40f, 0.20f }, 0.8f, 0.15f, 0.15f }, { { 0.14f, 0.12f, 0.10f }, 0.5f, 0.08f, 0.05f }, { { 0.36f, 0.46f, 0.38f }, 0.4f, 0.10f, 0.10f } } } } },
        { { { { { { 0.80f, 0.81f, 0.83f }, 0.9f, 0.45f, 0.30f }, { { 0.55f, 0.55f, 0.56f }, 0.8f, 0.25f, 0.15f }, { { 0.16f, 0.16f, 0.16f }, 0.6f, 0.08f, 0.05f }, { { 0.30f, 0.30f, 0.31f }, 0.6f, 0.15f, 0.10f } } },
          { { { { 0.70f, 0.71f, 0.73f }, 0.9f, 0.35f, 0.30f }, { { 0.48f, 0.48f, 0.49f }, 0.8f, 0.20f, 0.15f }, { { 0.18f, 0.18f, 0.18f }, 0.6f, 0.08f, 0.05f }, { { 0.32f, 0.32f, 0.33f }, 0.6f, 0.15f, 0.10f } } } } },
        // silicon bronze (Jan, 2026-12-06): a new one almost as brass, a darkened one yellow-orange; the fittings as copper ones
        { { { { { { 0.88f, 0.72f, 0.38f }, 0.9f, 0.65f, 0.60f }, { { 0.62f, 0.41f, 0.15f }, 0.8f, 0.18f, 0.15f }, { { 0.13f, 0.10f, 0.06f }, 0.5f, 0.08f, 0.05f }, { { 0.40f, 0.44f, 0.30f }, 0.3f, 0.10f, 0.10f } } },
          { { { { 0.94f, 0.66f, 0.50f }, 0.85f, 0.55f, 0.50f }, { { 0.52f, 0.40f, 0.20f }, 0.8f, 0.15f, 0.15f }, { { 0.14f, 0.12f, 0.10f }, 0.5f, 0.08f, 0.05f }, { { 0.36f, 0.46f, 0.38f }, 0.4f, 0.10f, 0.10f } } } } } } };
    bool loaded { false };
};
metal_table &
Metals() {
    static metal_table table;
    return table;
}

// number of a word of the table; -1 when it isn't there
int
word_index( std::map<std::string, int, std::less<>> const &Words, std::string const &Word ) {
    auto const found { Words.find( Word ) };
    return ( found != Words.end() ? found->second : -1 );
}

// a single line of data/traction_materials.txt, already without its comment
void
read_metal( std::string const &Line, int const Linenumber ) {
    std::istringstream stream { Line };
    stream.imbue( std::locale::classic() );
    std::string metal;
    std::string part;
    std::string state;
    if( !( stream >> metal ) ) { return; } // empty line
    catenary_metal value {};
    stream >> part >> state >> value.color[ 0 ] >> value.color[ 1 ] >> value.color[ 2 ] >> value.metalness >> value.gloss >> value.reflection;
    static std::map<std::string, int, std::less<>> const metalindices { { "copper", 0 }, { "aluminium", 1 }, { "bronze", 2 } };
    static std::map<std::string, int, std::less<>> const partindices { { "wire", 0 }, { "fitting", 1 } };
    static std::map<std::string, int, std::less<>> const stateindices { { "new", 0 }, { "worn", 1 }, { "black", 2 }, { "tarnished", 3 } };
    auto const metalindex { word_index( metalindices, metal ) };
    auto const partindex { word_index( partindices, part ) };
    auto const stateindex { word_index( stateindices, state ) };
    if( stream.fail() || metalindex < 0 || partindex < 0 || stateindex < 0 ) {
        ErrorLog( std::format( "Bad file \"data/traction_materials.txt\" (line {}): expected <copper|aluminium|bronze> <wire|fitting> <new|worn|black|tarnished> and six numbers", Linenumber ) );
        return;
    }
    for( auto *number : { &value.color[ 0 ], &value.color[ 1 ], &value.color[ 2 ], &value.metalness, &value.gloss, &value.reflection } ) {
        *number = std::clamp( *number, 0.f, 1.f );
    }
    Metals().look[ metalindex ][ partindex ][ stateindex ] = value;
}

// reads data/traction_materials.txt if it exists. line: <copper|aluminium|bronze> <wire|fitting> <new|worn|black|tarnished> r g b metalness gloss reflection
void
load_metals() {

    Metals().loaded = true;
    std::ifstream file { "data/traction_materials.txt" };
    if( !file ) { return; }
    std::string line;
    int linenumber { 0 };
    while( std::getline( file, line ) ) {
        ++linenumber;
        if( auto const comment { line.find( "//" ) }; comment != std::string::npos ) { line.erase( comment ); }
        read_metal( line, linenumber );
    }
}

} // namespace

namespace {

// state of the entry of the span (new, used, black, tarnished): bit 0 tarnished, bit 1 used, bit 2 black; tarnished has
// precedence, then black
int
metal_state( TTraction const &Traction ) {
    if( ( Traction.DamageFlag & 1 ) != 0 ) { return 3; }
    if( ( Traction.DamageFlag & 4 ) != 0 ) { return 2; }
    return ( Traction.DamageFlag & 2 ) != 0 ? 1 : 0;
}

} // namespace

catenary_metal const &
catenary_bronze_metal( TTraction const &Traction ) {

    if( false == Metals().loaded ) { load_metals(); }
    return Metals().look[ 2 ][ 0 ][ metal_state( Traction ) ];
}

// look of the wires or of the fittings of a span with the given material and state from the entry of the scenery
catenary_metal const &
catenary_span_metal( TTraction const &Traction, bool const Fitting ) {

    if( false == Metals().loaded ) { load_metals(); }
    return Metals().look[ Traction.Material == 2 ? 1 : 0 ][ Fitting ? 1 : 0 ][ metal_state( Traction ) ];
}

namespace {

// tension of the word "tension" (daN): the span is computed with a copy of the type
void
use_own_tension( catenary_span &Span, double const Messenger, double const Contact ) {
    if( false == ( Messenger > 0.0 || Contact > 0.0 ) ) { return; }
    Span.own = std::make_shared<catenary::network_definition>( *Span.definition );
    if( Messenger > 0.0 ) { Span.own->type.messenger_tension = 10.0 * Messenger; }
    if( Contact > 0.0 && Span.own->type.contact_tension > 0.0 ) { Span.own->type.contact_tension = 10.0 * Contact; }
    Span.definition = Span.own.get();
}

// part of a distance divided by pull-offs: those droppers of the table of the whole distance which are on this span
void
hang_pulled( catenary_span &Span, double const *Pull, double const Length ) {
    Span.pulled = true;
    Span.pull[ 0 ] = Pull[ 0 ];
    Span.pull[ 1 ] = Pull[ 1 ];
    auto const gaps { catenary::types().hanger_gaps( Span.definition->hanger_table, Pull[ 1 ] ) };
    std::vector<double> inside;
    double at { 0.0 };
    for( std::size_t k = 0; k + 1 < gaps.size(); ++k ) {
        at += gaps[ k ];
        auto const local { at - Pull[ 0 ] };
        if( local > 0.05 && local < Length - 0.05 ) { inside.push_back( local ); }
    }
    double previous { 0.0 };
    for( auto const position : inside ) { Span.hangergaps.push_back( position - previous ); previous = position; }
    Span.hangergaps.push_back( Length - previous );
}

} // namespace

// gives a span the type of the catenary of the word "type" and chooses the spacing of the droppers
void
catenary_span_assign( TTraction &Traction, std::string const &Symbol, double const Messenger, double const Contact, catenary_span_extras const &Extra ) {

    // span loaded again (editor, catenary_span_reload): the bank of the solids goes to the new description, the solids will be made anew
    solid_bank bank;
    if( Traction.m_catenaryspan ) {
        give_back_solid( *Traction.m_catenaryspan, true );
        bank = Traction.m_catenaryspan->solidbank;
    }
    Traction.m_catenaryspan.reset();
    if( Symbol.empty() ) {
        if( bank.handle != null_handle ) { SolidBanks().push_back( bank ); }
        return;
    }

    auto span { std::make_shared<catenary_span>() };
    span->symbol = Symbol;
    span->solidbank = bank;
    for( int end = 0; end < 2 && Extra.rope2 != nullptr && Extra.rope2set != nullptr; ++end ) {
        span->rope2set[ end ] = Extra.rope2set[ end ];
        span->rope2[ end ] = catenary::vec3 { Extra.rope2[ end ].x, Extra.rope2[ end ].y, Extra.rope2[ end ].z };
    }
    if( Extra.anchored != nullptr ) { span->anchored = { Extra.anchored[ 0 ], Extra.anchored[ 1 ] }; }
    if( Extra.spread != nullptr ) { span->spread[ 0 ] = Extra.spread[ 0 ]; span->spread[ 1 ] = Extra.spread[ 1 ]; }
    Traction.m_catenaryspan = span;
    if( false == Global.CatenaryProcedural ) { return; }

    auto &registry { catenary::types() };
    if( false == registry.has_receiver() ) {
        registry.report_to( []( std::string const &Message ) { ErrorLog( Message ); } );
    }
    span->definition = registry.find( Symbol );
    if( span->definition == nullptr ) { return; } // the missing type was already reported, the span is drawn in the old way
    use_own_tension( *span, Messenger, Contact );
    // a distance of the droppers of 0 in the scenery means a section without droppers (to an anchoring or a tensioning device):
    // only the messenger and the contact wires are drawn, as many as the type has, and the spacing of the droppers stays empty
    if( Traction.iNumSections == 0 ) { return; }
    auto const length { std::hypot( Traction.SceneryPoint( 1 ).x - Traction.SceneryPoint( 0 ).x, Traction.SceneryPoint( 1 ).z - Traction.SceneryPoint( 0 ).z ) };
    if( Extra.pull != nullptr && Extra.pull[ 1 ] > length + 0.01 ) {
        hang_pulled( *span, Extra.pull, length );
        return;
    }
    span->hangergaps = registry.hanger_gaps( span->definition->hanger_table, length );
}

// look of a steel rope: new - zinc gone slightly matt (as so far); used - grey, matt; old - dark with a rusty coating;
// extreme - rusted (colours BY EYE, user 2026-12-19: the rope in the devices didn't get old with an old / extreme catenary)
catenary_metal const &
catenary_rope_metal( std::size_t const Look ) {
    static std::array<catenary_metal, kRopeLooks> const looks { {
        { { 0.56f, 0.57f, 0.58f }, 0.8f, 0.30f, 0.20f }, { { 0.46f, 0.46f, 0.45f }, 0.6f, 0.18f, 0.10f },
        { { 0.33f, 0.30f, 0.27f }, 0.35f, 0.10f, 0.04f }, { { 0.34f, 0.22f, 0.14f }, 0.15f, 0.06f, 0.02f } } };
    return looks[ std::min( Look, kRopeLooks - 1 ) ];
}

// look of the AFL wires (aluminium on a steel core, gone matt: a grey lighter and more matt than zinc)
catenary_metal const &
catenary_alu_metal( std::size_t const Bucket ) {
    static catenary_metal const alu { { 0.62f, 0.63f, 0.64f }, 0.7f, 0.25f, 0.15f };
    if( Bucket == 0 || Bucket >= kAluStates ) { return alu; }
    if( false == Metals().loaded ) { load_metals(); }
    // state of the wires of a section 0..3 (new, used, black, tarnished) -> state of the wires in the table (new, used, black, tarnished)
    return Metals().look[ 1 ][ 0 ][ Bucket - 1 ];
}

// paint of the number plates (BN-69/9317-75: bright yellow background, black digits); gloss by the state of the mast (user 2026-12-17: a new one
// is glossy, matt on a used one, in between on old ones - repainted). Paint, not metal: metalness zero
catenary_metal const &
catenary_paint_look( std::size_t const Bucket ) {
    static std::array<catenary_metal, kPaintLooks> const looks { {
        { { 0.95f, 0.78f, 0.02f }, 0.0f, 0.65f, 0.10f }, { { 0.90f, 0.74f, 0.04f }, 0.0f, 0.35f, 0.05f }, { { 0.86f, 0.71f, 0.06f }, 0.0f, 0.12f, 0.02f },
        { { 0.03f, 0.03f, 0.03f }, 0.0f, 0.65f, 0.10f }, { { 0.04f, 0.04f, 0.04f }, 0.0f, 0.35f, 0.05f }, { { 0.05f, 0.05f, 0.05f }, 0.0f, 0.12f, 0.02f } } };
    return looks[ std::min( Bucket, kPaintLooks - 1 ) ];
}

int
catenary_solid_material() {
    return SolidMaterial().handle;
}

// symbol of the type of the catenary given to the span; empty when there is none
std::string
catenary_span_symbol( TTraction const &Traction ) {
    return ( Traction.m_catenaryspan ? Traction.m_catenaryspan->symbol : std::string() );
}

int
catenary_span_code( TTraction const &Traction ) {
    auto const *type { definition( Traction ) };
    return ( type != nullptr ? type->type.code : -1 );
}

// sections of a span computed by the type of the catenary; false when the span is to be drawn in the old way
bool
catenary_span_lines( TTraction const &Traction, gfx::vertex_array &Vertices ) {

    if( definition( Traction ) == nullptr ) { return false; }
    catenary::span_geometry geometry;
    if( false == build( Traction, geometry ) ) { return false; }
    auto const &extra { Traction.m_catenaryspan->attached_lines };
    Vertices.reserve( Vertices.size() + 2 * geometry.elements.size() + extra.size() );
    for( auto const &element : geometry.elements ) {
        Vertices.emplace_back( vertex( Traction, element.from ) );
        Vertices.emplace_back( vertex( Traction, element.to ) );
    }
    // cords of cantilevers (Cu 9811, steel 4490) from afar, as wires: a section from end to end
    for( std::size_t k = 0; k + 1 < extra.size(); k += 2 ) {
        Vertices.emplace_back( vertex( Traction, extra[ k ] ) );
        Vertices.emplace_back( vertex( Traction, extra[ k + 1 ] ) );
    }
    return true;
}

namespace {
// contact wire with its section at this distance of the camera; Now - whether it has it now (it goes back to a hexagon only with a margin)
bool
profile_wanted( bool const Now, double const Distance ) {
    if( false == CatenarySettings.profiled_wire ) { return false; }
    auto const range { static_cast<double>( CatenarySettings.profile_range ) };
    return Now ? Distance <= range * 1.25 + 2.0 : Distance < range;
}

// clamp of a dropper on the contact wire (5420 = BN-65/9317-11, Jan, 2026-12-04: version 05 for every wire); the wire along X of the model
std::string const kWireClampModel { "siec_trakcyjna/components/5420-05.t3d" };

// clamp of a dropper on the messenger wire (KUCA 5440, Cu): version by the section of the wire - 2 L25, 3 L35, 6 L95, 7 L120, 8 L150, 9 L185 (the nearest one)
std::string
rope_clamp_model( catenary::wire_data const &Rope ) {
    std::array<std::pair<double, int>, 6> constexpr variants { { { 25.0, 2 }, { 35.0, 3 }, { 95.0, 6 }, { 120.0, 7 }, { 150.0, 8 }, { 185.0, 9 } } };
    auto const area { Rope.area > 0.0 ? Rope.area * 1e6 : 120.0 };
    auto best { variants[ 0 ] };
    for( auto const &variant : variants ) {
        if( std::abs( variant.first - area ) < std::abs( best.first - area ) ) { best = variant; }
    }
    return std::format( "siec_trakcyjna/components/5440-0{}.t3d", best.second );
}

// clamp of the Y rope on the messenger wire (KUCA 5520-16/17/18, CuNi2Si; Jan, 2026-12-04): version by the messenger wire - L25-95, L25-120, L25-150.
// Model: the messenger wire along X of the model from zero to "wire_1", the Y rope under it from "y_start" to "y_end" (+X - towards the suspension).
// An older catenary (Old: a black or tarnished span; Jan, 2026-12-05): the old clamps 5520-6/7/8 of the cards 23-0587 / 0588, the Y rope in them
// from "wire_2_start" to "wire_2_end" (versions by the wires as in KUCA - an ASSUMPTION)
std::string
y_clamp_model( catenary::wire_data const &Rope, bool const Old ) {
    auto const area { Rope.area > 0.0 ? Rope.area * 1e6 : 120.0 };
    int variant { 2 };
    if( area <= 95.0 + 1e-6 ) { variant = 0; }
    else if( area <= 120.0 + 1e-6 ) { variant = 1; }
    std::array<char const *, 3> const fresh { "5520-16", "5520-17", "5520-18" };
    std::array<char const *, 3> const older { "5520-06", "5520-07", "5520-08" };
    return std::string( "siec_trakcyjna/components/" ) + ( Old ? older : fresh )[ variant ] + ".t3d";
}

// spacer clamp of the contact wires (5310 = BN-79/9317-21): the wires along X of the model, "wire_1" / "wire_2" at its sides (spacing of 8 cm
// of the model), zero halfway between them on the axis of the wires
std::string const kSpacerModel { "siec_trakcyjna/components/5310-01.t3d" };
std::string const kThimbleModel { "siec_trakcyjna/components/6301-01.t3d" };
std::string const kCrimpModel { "siec_trakcyjna/components/6311-01.t3d" };
// clamp which joins two messenger wires (5430, version 07 - L120): zero on the axis of the upper one, "wire" - axis of the lower one (5 cm lower); the wire along X
// of the model
std::string const kLinkClampModel { "siec_trakcyjna/components/5430-07.t3d" };
// clamp in the place where the lower messenger wire leaves the upper one and goes on as the Y rope: the parallel clamp of two wires 5500
// (card 23-5500; an assumption: there is no card of the Y for two messenger wires, and nothing else uses this clamp), version 06 - L95,
// 07 - L120. Zero on the axis of the upper wire, "wire_2_start" - axis of the lower one (3 cm lower), the wires along X of the model
std::string
rope_pair_model( catenary::wire_data const &Rope ) {
    auto const thin { Rope.area > 0.0 && Rope.area * 1e6 <= 100.0 };
    return std::string( "siec_trakcyjna/components/" ) + ( thin ? "5500-06" : "5500-07" ) + ".t3d";
}
// clamp of the limiter at a crossing (5380 = BN-68/9317-43, card 0561): zero on the axis of the lower contact wire, "wire" - axis of the section
// of wire above it; the contact wire along X of the model
std::string const kLimiterClampModel { "siec_trakcyjna/components/5380-01.t3d" };

// place of a part whose wire goes along X of the model (5520, 5310, 5380): "along" of the part = up × direction of the wire Toward, then
// X of the model goes in Toward
catenary_fitting_place
place_along_x( glm::dvec3 const &Position, glm::dvec3 const &Toward ) {
    return { Position, glm::cross( glm::dvec3 { 0.0, 1.0, 0.0 }, glm::dvec3 { Toward.x, 0.0, Toward.z } ) };
}

double constexpr kCrimpGap { 0.015 };       // m - from the tip of the insert to the sleeve
double constexpr kCrimpLength { 0.020 };    // m - the sleeve 6311 in the model
double constexpr kThimbleTail { 0.06 };     // m - the tail beyond the sleeve

} // namespace

double
catenary_crimp_at( double const Tip ) { return Tip + kCrimpGap + 0.5 * kCrimpLength; }

std::vector<glm::dvec3>
catenary_thimble_path( glm::dvec3 const &Eye, glm::dvec3 const &Into, glm::dvec3 const &Side, double const Rope, double const Tip, double const Bend ) {
    auto const back { Into * -1.0 };
    auto const at = [ &Eye, &Side, &back ]( double const A, double const B ) { return Eye + Side * A + back * B; };
    auto const strand { Rope * 1.05 };
    auto const crimp { catenary_crimp_at( Tip ) };
    // tangents from the tip (+-strand, -Tip) to the circle Bend around the eye: on the right the angle alpha + acos( Bend / rho ), its mirror image on the left
    auto const rho { std::hypot( strand, Tip ) };
    auto const alpha { std::atan2( -Tip, strand ) };
    auto const right { alpha + std::acos( std::min( 1.0, Bend / rho ) ) };
    auto const left { std::numbers::pi - right };
    std::vector<glm::dvec3> points;
    points.push_back( at( -strand, -( crimp + 0.5 * kCrimpLength + kThimbleTail ) ) );
    points.push_back( at( -strand, -Tip ) );
    int constexpr steps { 10 };
    for( int step = 0; step <= steps; ++step ) {
        auto const angle { left + ( right - left ) * step / steps };
        points.push_back( at( Bend * std::cos( angle ), Bend * std::sin( angle ) ) );
    }
    points.push_back( at( strand, -Tip ) );
    points.push_back( at( strand, -( crimp + 0.5 * kCrimpLength + 0.005 ) ) );
    points.push_back( at( 0.0, -( crimp + 0.5 * kCrimpLength + 0.06 ) ) );
    return points;
}

namespace {

// point in the axes of a part (x across = up × along, y up, z along) at the place Place
glm::dvec3
fitting_point( catenary_fitting_place const &Place, glm::dvec3 const &Local ) {
    auto const up { glm::normalize( Place.up ) };
    auto along { Place.along - up * glm::dot( Place.along, up ) };
    if( glm::length( along ) < 1e-9 ) { return Place.position; }
    along = glm::normalize( along );
    auto const across { glm::cross( up, along ) };
    return Place.position + across * Local.x + up * Local.y + along * Local.z;
}

bool
same_point( catenary::vec3 const &A, glm::dvec3 const &B ) {
    return std::abs( A.x - B.x ) < 1e-6 && std::abs( A.y - B.y ) < 1e-6 && std::abs( A.z - B.z ) < 1e-6;
}

// state of the collecting of the parts from models in a single span
struct hanger_eye {
    glm::dvec3 at;      // middle of the hole of the eye of the clamp of a dropper
    glm::dvec3 along;   // direction of the contact / messenger wire in the clamp
};

struct clamp_taking {
    catenary::span_geometry &geometry;
    catenary::network_definition const &definition;
    bool old { false };     // older catenary: the old clamps of the Y rope
    std::vector<fitting_batch> batches;
    std::map<std::string, glm::dvec3, std::less<>> points;
    std::vector<hanger_eye> eyes {};

    bool point( std::string const &Model, std::string const &Name, glm::dvec3 &Point ) {
        auto const key { Model + "|" + Name };
        if( auto const found { points.find( key ) }; found != points.end() ) { Point = found->second; return true; }
        if( false == CatenaryFittings.point( Model, Name, Point ) ) { return false; }
        points.try_emplace( key, Point );
        return true;
    }
    void add( std::string const &Model, catenary_fitting_place const &Place ) {
        auto batch { std::ranges::find_if( batches, [ &Model ]( fitting_batch const &Batch ) { return Batch.model == Model; } ) };
        if( batch == batches.end() ) { batch = batches.insert( batches.end(), fitting_batch { Model, {} } ); }
        batch->places.push_back( Place );
    }
    // the droppers which end at Position (To - with their end "to", otherwise "from") moved to the eye At of its clamp. Two of them from one clamp (a span to
    // an anchoring: a cord to each contact wire) go side by side on the pin of the eye, each on the side of its wire
    void end_hangers( glm::dvec3 const &Position, bool const To, glm::dvec3 const &At, glm::dvec3 const &Along ) {
        auto const across { glm::normalize( glm::dvec3 { -Along.z, 0.0, Along.x } ) };
        std::vector<std::pair<double, catenary::vec3 *>> ends;
        for( auto &element : geometry.elements ) {
            auto &end { To ? element.to : element.from };
            auto const &far_end { To ? element.from : element.to };
            if( element.kind != catenary::element_kind::hanger || false == same_point( end, Position ) ) { continue; }
            ends.emplace_back( glm::dot( glm::dvec3 { far_end.x, far_end.y, far_end.z }, across ), &end );
        }
        std::ranges::sort( ends );
        double constexpr beside { 0.009 };      // m, the thickness of a thimble 6301-01
        for( std::size_t index = 0; index < ends.size(); ++index ) {
            auto const place { At + across * ( beside * ( static_cast<double>( index ) - 0.5 * static_cast<double>( ends.size() - 1 ) ) ) };
            *ends[ index ].second = catenary::vec3 { place.x, place.y, place.z };
            eyes.emplace_back( place, Along );
        }
    }
    // Y rope at the clamp 5520 (Jan, 2026-12-04: moving its end alone broke the line of the rope when the last section was shorter than the clamp): the points
    // of the rope nearer to the clamp than its "y_end" (in the direction of the suspension Toward, up to 1 m from the clamp) are dropped, the section which crosses this
    // limit ends at "y_end"
    void trim_y( glm::dvec3 const &Clamp, glm::dvec3 const &Toward, glm::dvec3 const &End ) {
        glm::dvec3 way { Toward.x, 0.0, Toward.z };
        if( glm::length( way ) < 1e-9 ) { return; }
        way = glm::normalize( way );
        auto const limit { glm::dot( End - Clamp, way ) };
        auto const inside = [ &Clamp, &way, limit ]( catenary::vec3 const &P ) {
            glm::dvec3 const d { P.x - Clamp.x, 0.0, P.z - Clamp.z };
            return glm::length( d ) < 1.0 && glm::dot( d, way ) < limit - 1e-6;
        };
        catenary::vec3 const end { End.x, End.y, End.z };
        std::erase_if( geometry.elements, [ &inside ]( catenary::span_element const &Element ) {
            return Element.kind == catenary::element_kind::y_rope && inside( Element.from ) && inside( Element.to ); } );
        for( auto &element : geometry.elements ) {
            if( element.kind != catenary::element_kind::y_rope ) { continue; }
            if( inside( element.to ) ) { element.to = end; }
            else if( inside( element.from ) ) { element.from = end; }
        }
    }
    // a dropper ends at this point of the Y rope
    bool near_hanger( catenary::vec3 const &P ) const {
        return std::ranges::any_of( geometry.elements, [ &P ]( catenary::span_element const &Element ) {
            if( Element.kind != catenary::element_kind::hanger ) { return false; }
            auto const close = [ &P ]( catenary::vec3 const &Q ) { return std::hypot( Q.x - P.x, Q.z - P.z ) < 0.1 && std::abs( Q.y - P.y ) < 0.15; };
            return close( Element.from ) || close( Element.to ); } );
    }
    // sections of the Y rope from the clamp to the first dropper on it, or to its end at the axis of the suspension
    struct y_chain {
        std::vector<std::size_t> elements;   // in the order from the clamp
        std::vector<glm::dvec3> nodes;       // the ends of the sections, from the clamp
        bool towardclamp { false };          // the rope goes towards the clamp (its end "to" at End)
        bool dropper { false };              // it ends at a dropper
    };
    // the next section of the Y rope with an end at the point At; the number of the elements when there is none
    std::size_t next_y( std::vector<std::size_t> const &Chain, glm::dvec3 const &At ) const {
        for( std::size_t index = 0; index < geometry.elements.size(); ++index ) {
            auto const &element { geometry.elements[ index ] };
            if( element.kind != catenary::element_kind::y_rope || std::ranges::find( Chain, index ) != Chain.end() ) { continue; }
            if( same_point( element.from, At ) || same_point( element.to, At ) ) { return index; }
        }
        return geometry.elements.size();
    }
    y_chain y_chain_from( glm::dvec3 const &End ) const {
        y_chain chain;
        chain.nodes.push_back( End );
        auto next { next_y( chain.elements, End ) };
        while( next != geometry.elements.size() ) {
            auto const &element { geometry.elements[ next ] };
            auto const tofirst { same_point( element.from, chain.nodes.back() ) };
            if( chain.elements.empty() ) { chain.towardclamp = false == tofirst; }
            auto const other { tofirst ? element.to : element.from };
            chain.elements.push_back( next );
            chain.nodes.emplace_back( other.x, other.y, other.z );
            chain.dropper = std::hypot( other.x - End.x, other.z - End.z ) > 0.3 && near_hanger( other );
            next = chain.dropper || chain.elements.size() >= 64 ? geometry.elements.size() : next_y( chain.elements, chain.nodes.back() );
        }
        return chain;
    }
    // the Y rope leaves the clamp at the angle of the clamp (Jan, 2026-12-04, 01:22: it went up and then broke down to the first dropper): from the end End
    // it starts in the direction Exit (y_start -> y_end of the clamp) and goes over smoothly into its line, lowered by what the clamp takes it down.
    // The lowering goes away evenly up to the first dropper, where the rope has its bend anyway; without a dropper on this half slower and slower up to
    // the axis of the suspension. It used to go away within 1.5 m, and the rope bent upwards there, which no loaded rope does (Jan, 2027-01-01)
    void bend_y( glm::dvec3 const &End, glm::dvec3 const &Exit ) {
        auto const chain { y_chain_from( End ) };
        auto const &nodes { chain.nodes };
        if( nodes.size() < 2 || glm::length( Exit ) < 1e-9 ) { return; }
        auto const away = [ &End ]( glm::dvec3 const &P ) { return std::hypot( P.x - End.x, P.z - End.z ); };
        auto const reach { away( nodes.back() ) };
        if( reach < 0.3 ) { return; }
        // Bézier arc End -> Q -> R, Q on the direction of the clamp, R on the lowered line
        auto const bend { std::min( 0.08, reach / 3.0 ) };
        auto const q { End + glm::normalize( Exit ) * bend };
        // the line of the rope before the change: the first section was moved to the clamp, so the next one tells it
        auto const &first { nodes[ 1 ] };
        auto const slope { nodes.size() > 2 ? ( nodes[ 2 ].y - first.y ) / std::max( 1e-6, away( nodes[ 2 ] ) - away( first ) ) : 0.0 };
        auto const lowered { nodes.size() > 2 ? q.y - ( first.y + slope * ( away( q ) - away( first ) ) ) : 0.0 };
        std::vector<glm::dvec3> line { q };
        for( auto const &node : nodes | std::views::drop( 1 ) ) {
            if( away( node ) < away( q ) + bend ) { continue; }
            auto const left { ( reach - away( node ) ) / ( reach - away( q ) ) };
            line.emplace_back( node.x, node.y + lowered * ( chain.dropper ? left : left * left ), node.z );
        }
        auto const r { q + glm::normalize( line[ 1 ] - q ) * std::min( bend, glm::length( line[ 1 ] - q ) ) };
        std::vector<glm::dvec3> curve;
        int constexpr steps { 6 };
        for( int step = 0; step <= steps; ++step ) {
            auto const t { static_cast<double>( step ) / steps };
            auto const u { 1.0 - t };
            curve.push_back( End * ( u * u ) + q * ( 2.0 * u * t ) + r * ( t * t ) );
        }
        curve.insert( curve.end(), line.begin() + 1, line.end() );
        replace_y( chain, curve );
    }
    // the sections Chain of the Y rope replaced with the line Curve, their direction as before the change
    void replace_y( y_chain const &Chain, std::vector<glm::dvec3> const &Curve ) {
        auto removed { Chain.elements };
        std::ranges::sort( removed, std::greater<>() );
        for( auto const index : removed ) { geometry.elements.erase( geometry.elements.begin() + static_cast<std::ptrdiff_t>( index ) ); }
        for( std::size_t index = 1; index < Curve.size(); ++index ) {
            catenary::vec3 const from { Curve[ index - 1 ].x, Curve[ index - 1 ].y, Curve[ index - 1 ].z };
            catenary::vec3 const to { Curve[ index ].x, Curve[ index ].y, Curve[ index ].z };
            if( Chain.towardclamp ) { geometry.elements.emplace_back( to, from, catenary::element_kind::y_rope ); }
            else { geometry.elements.emplace_back( from, to, catenary::element_kind::y_rope ); }
        }
    }
    // clamp of a dropper (5420 on the contact wire, 5440 on the messenger wire): the dropper ends in its eye
    bool hanger_clamp( catenary::span_fitting const &Fitting ) {
        auto const wire { Fitting.kind == catenary::fitting_kind::wire_clamp };
        auto const &rope { Fitting.on_y ? definition.y_wire : definition.messenger_wire };
        auto const model { wire ? kWireClampModel : rope_clamp_model( rope ) };
        glm::dvec3 eye;
        if( false == point( model, "eye", eye ) ) { return false; }
        // contact / messenger wire along X of the model (Jan, 2026-12-04: with Y they stood turned by 90°)
        auto const place { place_along_x( glm::dvec3 { Fitting.position.x, Fitting.position.y, Fitting.position.z }, glm::dvec3 { Fitting.along.x, Fitting.along.y, Fitting.along.z } ) };
        add( model, place );
        auto const at { fitting_point( place, eye ) };
        end_hangers( place.position, wire, at, glm::dvec3 { Fitting.along.x, Fitting.along.y, Fitting.along.z } );
        return true;
    }
    // end of a dropper at the eye Eye, going Into the dropper; Along - the wire in the clamp. Returns the path of the cord around the thimble
    std::vector<glm::dvec3> thimble_end( glm::dvec3 const &Eye, glm::dvec3 const &Into, glm::dvec3 const &Along ) {
        double constexpr eyebar { 0.0055 };
        double constexpr rope { 0.00205 };      // cord of a dropper 10 mm2 (about 4.1 mm)
        // insert in the plane of the wire and the dropper, the pin across the wire (Jan, 2026-12-04: they were turned by 90°)
        auto const side { glm::normalize( Along - Into * glm::dot( Along, Into ) ) };
        auto const pin { glm::normalize( glm::cross( side, Into ) ) };
        auto const center { Eye + Into * eyebar };
        add( kThimbleModel, catenary_fitting_place { center, pin, Into * -1.0 } );
        add( kCrimpModel, catenary_fitting_place { center + Into * catenary_crimp_at( kCatenaryThimbleSmallTip ), pin, Into * -1.0 } );
        return catenary_thimble_path( center, Into, side, rope, kCatenaryThimbleSmallTip, kCatenaryThimbleSmallBend );
    }
    // thimbles of the droppers (Jan, 2026-12-04, "what about the thimbles for spans and droppers"): a dropper between two eyes of the clamps goes at each
    // end around a thimble 6301-01 put on the bar of the eye (the thimble in the plane of the wire and the dropper, the pin across the wire), passes through a sleeve 6311 and ends with a tail. The middle of the thimble in the bar of the eye: kEyeBar from the middle of the hole
    // towards the dropper (an ASSUMPTION, from the dimensions of the eye in the models)
    void hanger_thimbles() {
        using catenary::element_kind;
        auto const eye_at = [ this ]( catenary::vec3 const &P, glm::dvec3 &Along ) {
            auto const found { std::ranges::find_if( eyes, [ &P ]( hanger_eye const &Eye ) { return same_point( P, Eye.at ); } ) };
            if( found == eyes.end() ) { return false; }
            Along = found->along;
            return true;
        };
        std::vector<catenary::span_element> dressed;
        std::erase_if( geometry.elements, [ this, &eye_at, &dressed ]( catenary::span_element const &Element ) {
            if( Element.kind != element_kind::hanger ) { return false; }
            glm::dvec3 alongfrom;
            glm::dvec3 alongto;
            if( false == eye_at( Element.from, alongfrom ) || false == eye_at( Element.to, alongto ) ) { return false; }
            glm::dvec3 const from { Element.from.x, Element.from.y, Element.from.z };
            glm::dvec3 const to { Element.to.x, Element.to.y, Element.to.z };
            auto const length { glm::length( to - from ) };
            if( length < 2.0 * ( catenary_crimp_at( kCatenaryThimbleSmallTip ) + 0.07 ) + 0.05 ) { return false; }
            auto const into { ( to - from ) / length };
            auto path { thimble_end( from, into, alongfrom ) };
            auto const other { thimble_end( to, into * -1.0, alongto ) };
            path.insert( path.end(), other.rbegin(), other.rend() );
            for( std::size_t index = 1; index < path.size(); ++index ) {
                dressed.emplace_back( catenary::vec3 { path[ index - 1 ].x, path[ index - 1 ].y, path[ index - 1 ].z },
                    catenary::vec3 { path[ index ].x, path[ index ].y, path[ index ].z }, element_kind::hanger );
            }
            return true; } );
        geometry.elements.insert( geometry.elements.end(), dressed.begin(), dressed.end() );
    }
    // model of the clamp of the Y rope with the places where the rope leaves it
    struct y_clamp_part {
        std::string model;
        glm::dvec3 yend;
        glm::dvec3 ystart;
        bool flip { false };    // model turned: the rope leaves it at its zero
    };
    // old clamp with the points "wire_2_start" / "wire_2_end" (the model turned by 180° relative to the new ones): the Y rope leaves the lower
    // end of the hole - the one towards the suspension (the model is turned when it lies at zero)
    bool old_y_clamp( y_clamp_part &Part ) {
        glm::dvec3 a;
        glm::dvec3 b;
        if( false == point( Part.model, "wire_2_start", a ) || false == point( Part.model, "wire_2_end", b ) || false == ( glm::length( a - b ) > 1e-6 ) ) { return false; }
        Part.yend = a.y < b.y ? a : b;
        Part.ystart = a.y < b.y ? b : a;
        Part.flip = glm::dot( Part.yend - Part.ystart, glm::dvec3 { -1.0, 0.0, 0.0 } ) < 0.0;   // X of the model (engine: -x)
        return true;
    }
    bool find_y_clamp( y_clamp_part &Part ) {
        Part.model = y_clamp_model( definition.messenger_wire, old );
        // old clamp described as the new ones ("y_start" / "y_end", Jan, 2026-12-06 is changing the models) - as the new ones
        auto const described { old && point( Part.model, "y_end", Part.yend ) };
        if( old && false == described && false == old_y_clamp( Part ) ) { Part.model = y_clamp_model( definition.messenger_wire, false ); }
        if( described || Part.model == y_clamp_model( definition.messenger_wire, false ) ) {
            if( false == point( Part.model, "y_end", Part.yend ) ) { return false; }
            if( false == point( Part.model, "y_start", Part.ystart ) ) { Part.ystart = Part.yend; }
        }
        return true;
    }
    // at which end of the span the clamp is: the Y rope ends in it ("to") - at the start, begins ("from") - at the end
    bool y_ends_at( glm::dvec3 const &Position ) const {
        return std::ranges::any_of( geometry.elements, [ &Position ]( catenary::span_element const &Element ) {
            return Element.kind == catenary::element_kind::y_rope && same_point( Element.to, Position ); } );
    }
    // the clamp 5500 on both wires, from the place where the lower one leaves into the span (there they run side by side). It stands level, so
    // at the height of the wires in the middle of its length
    bool lower_rope_clamp( catenary::span_fitting const &Fitting ) {
        auto const model { rope_pair_model( definition.messenger_wire ) };
        glm::dvec3 lower;
        glm::dvec3 end;
        if( false == point( model, "wire_2_start", lower ) || false == point( model, "wire_1_end", end ) ) { return false; }
        glm::dvec3 const position { Fitting.position.x, Fitting.position.y, Fitting.position.z };
        glm::dvec3 const along { Fitting.along.x, 0.0, Fitting.along.z };
        auto const atstart { y_ends_at( position ) };
        // the fall of the lower wire from the clamp into the span
        auto slope { 0.0 };
        for( auto const &element : geometry.elements ) {
            if( element.kind != catenary::element_kind::messenger || false == same_point( atstart ? element.from : element.to, position ) ) { continue; }
            auto const &next { atstart ? element.to : element.from };
            if( auto const run { std::hypot( next.x - position.x, next.z - position.z ) }; run > 1e-6 ) { slope = ( next.y - position.y ) / run; }
        }
        glm::dvec3 const up { 0.0, 0.5 * ( definition.type.y_junction_drop - lower.y ) + 0.5 * slope * glm::length( end ), 0.0 };
        add( model, place_along_x( position + up, atstart ? along : along * -1.0 ) );
        return true;
    }
    // clamp of the Y rope (5520): +X of the model towards the suspension (-along at the start of the span, +along at its end); the Y rope from the suspension
    // ends at "y_end". With two messenger wires the Y rope goes over into the lower one, so the clamp of both (5500) is here
    bool y_clamp( catenary::span_fitting const &Fitting ) {
        if( definition.type.messenger_count > 1 ) { return lower_rope_clamp( Fitting ); }
        y_clamp_part part;
        if( false == find_y_clamp( part ) ) { return false; }
        glm::dvec3 const position { Fitting.position.x, Fitting.position.y, Fitting.position.z };
        glm::dvec3 const along { Fitting.along.x, 0.0, Fitting.along.z };
        auto const toward { y_ends_at( position ) ? along * -1.0 : along };
        // X of the model (engine: -x) towards the suspension: "along" of the part = up × direction to the suspension
        // an old clamp whose rope leaves it at zero - X away from the suspension
        auto const place { place_along_x( position, part.flip ? toward * -1.0 : toward ) };
        add( part.model, place );
        auto const exit { fitting_point( place, part.yend ) };
        trim_y( position, toward, exit );
        // direction in which the rope leaves the clamp; without "y_start" (or at the same place) - horizontal towards the suspension
        auto direction { exit - fitting_point( place, part.ystart ) };
        if( glm::length( direction ) < 1e-6 ) { direction = toward; }
        bend_y( exit, direction );
        return true;
    }
    // spacer clamp (5310): in the place of the placeholder solid (halfway between the wires)
    bool spacer( catenary::span_fitting const &Fitting ) {
        if( glm::dvec3 side; false == point( kSpacerModel, "wire_1", side ) ) { return false; }
        add( kSpacerModel, place_along_x( glm::dvec3 { Fitting.position.x, Fitting.position.y, Fitting.position.z }, glm::dvec3 { Fitting.along.x, Fitting.along.y, Fitting.along.z } ) );
        return true;
    }
    // clamp which joins two messenger wires (5430): zero on the axis of the upper one (the placeholder solid was halfway between them); the link between the messenger wires
    // disappears at this place - the clamp replaces it
    bool link_clamp( catenary::span_fitting const &Fitting ) {
        auto const stack { definition.type.messenger_stack };
        if( glm::dvec3 lower; false == point( kLinkClampModel, "wire", lower ) ) { return false; }
        glm::dvec3 const top { Fitting.position.x, Fitting.position.y + 0.5 * stack, Fitting.position.z };
        // beside the clip of the hanger (5440), not in it: 5430 is 3.5 cm long, 5440 2.4 cm (an assumption)
        double constexpr aside { 0.04 };
        glm::dvec3 const along { Fitting.along.x, Fitting.along.y, Fitting.along.z };
        add( kLinkClampModel, place_along_x( top + aside * along, along ) );
        std::erase_if( geometry.elements, [ &top, stack ]( catenary::span_element const &Element ) {
            return Element.kind == catenary::element_kind::link && same_point( Element.to, top ) && std::abs( Element.to.y - Element.from.y - stack ) < 1e-6; } );
        return true;
    }
};

// parts drawn by models (Jan, 2026-12-04): clamps of the droppers on the contact wire 5420, on the messenger wire and the Y rope 5440 by the section,
// clamps of the Y rope 5520 by the messenger wire. Taken out of the placeholder solids of the span; the ends of the droppers and of the Y ropes moved to the points of the parts.
// A part without a model stays a placeholder solid
std::vector<fitting_batch>
take_clamps( catenary::span_geometry &Geometry, catenary::network_definition const &Definition, bool const Old ) {
    clamp_taking taking { Geometry, Definition, Old, {}, {}, {} };
    if( CatenaryFittings.point == nullptr ) { return {}; }
    std::vector<bool> taken( Geometry.fittings.size(), false );
    for( std::size_t k = 0; k < Geometry.fittings.size(); ++k ) {
        auto const &fitting { Geometry.fittings[ k ] };
        using enum catenary::fitting_kind;
        switch( fitting.kind ) {
            case wire_clamp:
            case rope_clamp: { taken[ k ] = taking.hanger_clamp( fitting ); break; }
            case y_clamp: { taken[ k ] = taking.y_clamp( fitting ); break; }
            case spacer: { taken[ k ] = taking.spacer( fitting ); break; }
            case link_clamp: { taken[ k ] = taking.link_clamp( fitting ); break; }
            default: { break; }
        }
    }
    taking.hanger_thimbles();
    std::size_t index { 0 };
    std::erase_if( Geometry.fittings, [ &taken, &index ]( catenary::span_fitting const & ) { return taken[ index++ ]; } );
    return taking.batches;
}

// LOD of the fittings from models at this distance of the camera from the span (Jan, 2026-12-04; small things: LOD0-3), with a margin of 2 m at a change, so that
// the solids aren't put together again at the limit; Now - the present one (-1 - none)
int
fitting_lod( int const Now, double const Distance ) {
    std::array<double, 3> constexpr limits { 12.0, 30.0, 70.0 };
    auto lod { 0 };
    while( lod < 3 && Distance >= limits[ static_cast<std::size_t>( lod ) ] ) { ++lod; }
    if( Now < 0 || Now == lod ) { return lod; }
    // stays with the present one as long as the distance is in its range widened by 2 m
    auto const low { Now == 0 ? 0.0 : limits[ static_cast<std::size_t>( Now - 1 ) ] - 2.0 };
    auto const high { Now == 3 ? 1e9 : limits[ static_cast<std::size_t>( Now ) ] + 2.0 };
    return ( Distance >= low && Distance < high ) ? Now : lod;
}

// wear of the contact wire by pantographs by the state of the span (an ASSUMPTION, by eye): black (much traffic) 2.5 mm, used 1.2 mm,
// tarnished (little traffic) 0.6 mm, new 0.3 mm (a fresh strip after the first trains)
double
contact_wear( TTraction const &Traction ) {
    // tarnished has precedence as in catenary_span_metal (patina - pantographs don't run there)
    if( ( Traction.DamageFlag & 1 ) != 0 ) { return 0.0006; }
    if( ( Traction.DamageFlag & 4 ) != 0 ) { return 0.0025; }
    if( ( Traction.DamageFlag & 2 ) != 0 ) { return 0.0012; }
    return 0.0003;
}

// distance of the camera from the span, with the zoom taken into account
double
camera_distance( TTraction const &Traction, glm::dvec3 const &Camera ) {
    // distance of the camera from the section which joins the ends of the contact wire
    auto const axis { Traction.pPoint2 - Traction.pPoint1 };
    auto const lengthsquared { glm::dot( axis, axis ) };
    auto const t { lengthsquared > 0.0 ? std::clamp( glm::dot( Camera - Traction.pPoint1, axis ) / lengthsquared, 0.0, 1.0 ) : 0.0 };
    // the zoom of the camera and the resolution shorten the distance in the same way as with the choice of the detail of the rest of the scenery
    return
        glm::length( Camera - ( Traction.pPoint1 + axis * t ) )
        / ( std::max( 0.01, static_cast<double>( Global.ZoomFactor ) ) * std::sqrt( std::max( 0.01, static_cast<double>( Global.fDistanceFactor ) ) ) );
}

// steel messenger wire: separate, in the group of the steel ropes (attached solids); a silicon bronze one in its own
void
build_messenger( catenary::network_definition const &Definition, catenary::contact_profile const &Profile, catenary::span_geometry &Geometry,
    std::vector<catenary::solid_vertex> &Steel, std::vector<catenary::solid_vertex> &Bronze ) {
    auto const metal { Definition.messenger_metal };
    if( metal == catenary::rope_metal::copper ) { return; }
    auto const is_messenger = []( auto const &Element ) { return Element.kind == catenary::element_kind::messenger; };
    catenary::span_geometry messenger;
    std::ranges::copy_if( Geometry.elements, std::back_inserter( messenger.elements ), is_messenger );
    std::erase_if( Geometry.elements, is_messenger );
    std::vector<catenary::solid_vertex> none;
    catenary::build_solid( Definition, messenger, metal == catenary::rope_metal::steel ? Steel : Bronze, none, Profile );
}

// limiter at a crossing over a switch (33-0561): the wires of two chains cross in the plan nearer than 3 cm vertically.
// Which span is the lower one (of the main track - the limiter is on it) is decided once by the whole section of both chains around the crossing (this span
// with its neighbours and the spans of the other chain with theirs): the sum of the differences of the heights at all the crossings - not each crossing
// separately, as the wire of the diverging track in a "V" (it passes over those of the main track and soon comes back, user 2026-11-16) was lower at one crossing
// and the limiter jumped onto it. Crossings on the same lower wire - a single limiter from the first to
// the last one; it is drawn by the span where its middle lies (the limiter may reach over the end of the span)
class crossing_limiters {
public:
    crossing_limiters( TTraction &Traction, catenary::span_geometry const &Geometry, catenary::contact_profile const &Profile, int const Lod,
        std::vector<catenary::solid_vertex> &Wires, std::vector<catenary::solid_vertex> &Fittings, std::vector<fitting_batch> &Clamps )
        : traction( Traction ), geometry( Geometry ), profile( Profile ), lod( Lod ), radius( 0.5 * catenary::wire_diameter( definition( Traction )->contact_wire ) ),
          wires( Wires ), fittings( Fittings ), clamps( Clamps ) {}

    void place() {
        add_mine( &traction );
        add_mine( traction.hvNext[ 0 ] );
        add_mine( traction.hvNext[ 1 ] );
        find_others();
        // division into continuous sections (spans joined by their ends) - each section of the other chain separately
        std::vector<bool> used( others.size(), false );
        for( std::size_t start = 0; start < others.size(); ++start ) {
            if( used[ start ] ) { continue; }
            place_over( connected( start, used ) );
        }
    }

private:
    // span of this chain with its geometry
    void add_mine( TTraction *Span ) {
        if( Span == nullptr || definition( *Span ) == nullptr || is_mine( Span ) ) { return; }
        catenary::span_geometry built;
        if( Span == &traction ) { built = geometry; }
        else if( false == build( *Span, built ) ) { return; }
        mine.emplace_back( Span, std::move( built ) );
    }
    bool is_mine( TTraction const *Span ) const { return std::ranges::any_of(mine, [ Span ]( auto const &M ) { return M.first == Span; } ); }
    void add_other( TTraction *Span ) {
        if( Span == nullptr || is_mine( Span ) || definition( *Span ) == nullptr ) { return; }
        if( std::ranges::find(others, Span ) == others.end() ) { others.push_back( Span ); }
    }
    // spans of other chains at this section, with their neighbours
    void find_others() {
        for( auto const &[ ownspan, ownshape ] : mine ) {
            for( auto *other : catenary_crossing_hook()( *ownspan ) ) {
                add_other( other );
                if( other != nullptr ) { add_other( other->hvNext[ 0 ] ); add_other( other->hvNext[ 1 ] ); }
            }
        }
    }
    static bool joined( TTraction const *a, TTraction const *b ) { return a->hvNext[ 0 ] == b || a->hvNext[ 1 ] == b || b->hvNext[ 0 ] == a || b->hvNext[ 1 ] == a; }
    // numbers of the spans joined with Start which don't belong to any section yet
    std::vector<std::size_t> connected( std::size_t const Start, std::vector<bool> &Used ) const {
        std::vector part { Start };
        Used[ Start ] = true;
        std::size_t k { 0 };
        while( k < part.size() ) { // grows as it goes
            for( std::size_t j = 0; j < others.size(); ++j ) {
                if( Used[ j ] || false == joined( others[ part[ k ] ], others[ j ] ) ) { continue; }
                Used[ j ] = true;
                part.push_back( j );
            }
            ++k;
        }
        return part;
    }
    // limiters at the crossings with a single section of the other chain
    void place_over( std::vector<std::size_t> const &Part ) {
        std::vector<catenary::crossing_raw> points;
        std::vector<TTraction const *> owners;
        for( auto const index : Part ) {
            catenary::span_geometry othergeometry;
            if( false == build( *others[ index ], othergeometry ) ) { continue; }
            for( auto const &[ ownspan, ownshape ] : mine ) {
                catenary::crossing_points( ownshape, othergeometry, catenary::kCrossingLimiterGap, points );
                owners.resize( points.size(), ownspan );
            }
        }
        if( points.empty() ) { return; }
        // this span is the lower one when the other chain goes higher on average (a tie - decided by the name, so that both chains agree)
        auto sum { 0.0 };
        for( auto const &point : points ) { sum += point.gap; }
        if( auto const lower { sum > 1e-6 || ( std::abs( sum ) <= 1e-6 && traction.m_name < others[ Part.front() ]->m_name ) }; false == lower ) { return; }
        std::vector<catenary::crossing_point> crossings;
        catenary::group_crossings( points, crossings );
        for( auto const &crossing : crossings ) {
            if( owners[ nearest_point( crossing, points ) ] == &traction ) { place_limiter( crossing ); }
        }
    }
    // middle of the limiter - in which span of this chain (the nearest point of the crossing)
    static std::size_t nearest_point( catenary::crossing_point const &Crossing, std::vector<catenary::crossing_raw> const &Points ) {
        auto const &a { Crossing.position };
        auto const &b { Crossing.spread ? Crossing.last : Crossing.position };
        catenary::vec3 const middle { 0.5 * ( a.x + b.x ), 0.5 * ( a.y + b.y ), 0.5 * ( a.z + b.z ) };
        std::size_t nearest { 0 };
        auto best { 1e30 };
        for( std::size_t k = 0; k < Points.size(); ++k ) {
            auto const &p { Points[ k ].position };
            auto const distance { std::hypot( p.x - middle.x, p.z - middle.z ) };
            if( distance < best ) { best = distance; nearest = k; }
        }
        return nearest;
    }
    // point of the upper wire in the model: "wire" or "wire_1" (Jan, 2026-12-04)
    static bool limiter_point( glm::dvec3 &Wire ) {
        return CatenaryFittings.point( kLimiterClampModel, "wire", Wire ) && ( Wire.y > 0.0 || ( CatenaryFittings.point( kLimiterClampModel, "wire_1", Wire ) && Wire.y > 0.0 ) );
    }
    void place_limiter( catenary::crossing_point const &Crossing ) {
        // clamps 5380 from the model (Jan, 2026-12-04): places for the textured solid, the section above the lower wire by the point "wire" of the clamp
        glm::dvec3 limiterwire;
        if( lod < 0 || CatenaryFittings.point == nullptr || false == limiter_point( limiterwire ) ) {
            catenary::build_crossing_limiter( Crossing, radius, wires, fittings, nullptr, 0.0, &profile );
            return;
        }
        std::vector<catenary::span_fitting> limiters;
        catenary::build_crossing_limiter( Crossing, radius, wires, fittings, &limiters, limiterwire.y, &profile );
        fitting_batch batch { kLimiterClampModel, {} };
        for( auto const &limiter : limiters ) {
            batch.places.push_back( place_along_x( glm::dvec3 { limiter.position.x, limiter.position.y, limiter.position.z }, glm::dvec3 { limiter.along.x, limiter.along.y, limiter.along.z } ) );
        }
        clamps.push_back( batch );
    }

    TTraction &traction;
    catenary::span_geometry const &geometry;
    catenary::contact_profile const &profile;
    int const lod;
    double const radius;
    std::vector<catenary::solid_vertex> &wires;
    std::vector<catenary::solid_vertex> &fittings;
    std::vector<fitting_batch> &clamps;
    std::vector<std::pair<TTraction *, catenary::span_geometry>> mine;
    std::vector<TTraction *> others;
};

// bank of the solids of a span: from the pool, when there is a free one, or a new one
void
take_solid_bank( catenary_span &Span ) {
    if( Span.solidbank.handle != null_handle ) { return; }
    if( false == SolidBanks().empty() ) {
        Span.solidbank = SolidBanks().back();
        SolidBanks().pop_back();
    }
    else {
        Span.solidbank.handle = GfxRenderer->Create_Bank();
        Span.solidbank.textured = GfxRenderer->Create_Bank();
    }
}

// solid of the fittings from models, textured
void
fill_textured( TTraction const &Traction, int const Lod, catenary_span &Span ) {
    if( Span.clamps.empty() ) { return; }
    gfx::vertex_array data;
    for( auto const &batch : Span.clamps ) { CatenaryFittings.build( batch.model, Lod, batch.places, Traction.m_origin, data ); }
    if( data.empty() ) { return; }
    Span.solid.textured = fill_chunk( Span.solidbank.textured, Span.solidbank.chunks.textured, std::move( data ) );
    Span.solid.textured_material = CatenaryFittings.material( Traction.DamageFlag );
}

bool
any_solid( catenary_solid const &Solid ) {
    return ( Solid.wires != null_handle || Solid.fittings != null_handle || Solid.textured != null_handle
          || Solid.rope != null_handle || Solid.copper != null_handle || Solid.bronze != null_handle
          || std::ranges::any_of( Solid.rope_aged, []( gfx::geometry_handle const &Aged ) { return Aged != null_handle; } )
          || std::ranges::any_of( Solid.alu, []( gfx::geometry_handle const &Alu ) { return Alu != null_handle; } )
          || std::ranges::any_of( Solid.paint, []( gfx::geometry_handle const &Paint ) { return Paint != null_handle; } ) );
}

// the pace the solids are made at when they're spread over the frames: at a station the camera comes near the spans of all its tracks
// at once, and the solids of all of them in one frame held it up by tens of milliseconds
class solid_pace {
public:
    using clock = std::chrono::steady_clock;
    // the next solids can be made: some time after the last ones went by, as long as they took for the spans nearby and a few times
    // that for the ones farther off
    bool due( double const Distance ) const { return clock::now() - m_made >= m_took * ( Distance < kNearby ? 1 : kRest ); }
    void made( clock::time_point const Start ) {
        m_made = clock::now();
        m_took = m_made - Start;
    }

private:
    static double constexpr kNearby { 40.0 };   // m
    static int constexpr kRest { 4 };
    clock::time_point m_made;
    clock::duration m_took { 0 };
};

solid_pace &
SolidPace() {
    static solid_pace pace;
    return pace;
}

// what the solids of a span are to be now: made one after another over the frames (spread), the kind of the contact wire, LOD of the fittings
struct solid_wanted {
    double distance;    // m, from the camera
    bool spread;
    bool profiled;
    int lod;
};

// whether the solids a span has stay in use, with the fittings from models made anew when only their LOD changes; false: all of them have to be made anew
bool
keep_solid( TTraction const &Traction, catenary_span &Span, solid_wanted const &Wanted ) {
    auto const sameprofile { Wanted.profiled == Span.solidprofiled };
    if( sameprofile && Wanted.lod == Span.solidlod ) { return true; }
    if( Wanted.spread && false == SolidPace().due( Wanted.distance ) ) { return true; }
    if( false == sameprofile || Wanted.lod < 0 || Span.solidlod < 0 ) { return false; }
    // only the fittings from models by the distance, on the places they have
    auto const start { solid_pace::clock::now() };
    release( Span.solid.textured );
    Span.solid.textured = {};
    fill_textured( Traction, Wanted.lod, Span );
    Span.solidlod = Wanted.lod;
    SolidPace().made( start );
    return true;
}

// whether anything from outside of the span is drawn along with it
bool
has_attached( catenary_span const &Span ) {
    auto const filled = []( auto const &Bucket ) { return false == Bucket.empty(); };
    return ( false == Span.attached_copper.empty() || std::ranges::any_of( Span.attached, filled )
          || std::ranges::any_of( Span.attached_alu, filled ) || std::ranges::any_of( Span.attached_paint, filled ) );
}

// triangles made for a span, beside those attached to it
struct solid_parts {
    std::vector<catenary::solid_vertex> const &wires;
    std::vector<catenary::solid_vertex> const &fittings;
    std::vector<catenary::solid_vertex> const &steel;
    std::vector<catenary::solid_vertex> const &bronze;
};

// the solids of a span put in the chunks of its bank
void
fill_solid( TTraction const &Traction, int const Lod, solid_parts const &Parts, catenary_span &Span ) {
    auto const &bank { Span.solidbank.handle };
    auto &chunks { Span.solidbank.chunks };
    Span.solid.wires = fill_chunk( bank, chunks.wires, vertices( Traction, Parts.wires ) );
    Span.solid.fittings = fill_chunk( bank, chunks.fittings, vertices( Traction, Parts.fittings ) );
    fill_textured( Traction, Lod, Span );
    Span.solid.rope = fill_chunk( bank, chunks.rope, vertices( Traction, Parts.steel ) );
    for( std::size_t look = 1; look < kRopeLooks; ++look ) {
        Span.solid.rope_aged[ look - 1 ] = fill_chunk( bank, chunks.rope_aged[ look - 1 ], vertices( Traction, Span.attached[ look ] ) );
    }
    Span.solid.bronze = fill_chunk( bank, chunks.bronze, vertices( Traction, Parts.bronze ) );
    Span.solid.copper = fill_chunk( bank, chunks.copper, vertices( Traction, Span.attached_copper ) );
    for( std::size_t bucket = 0; bucket < kAluStates; ++bucket ) {
        Span.solid.alu[ bucket ] = fill_chunk( bank, chunks.alu[ bucket ], vertices( Traction, Span.attached_alu[ bucket ] ) );
    }
    for( std::size_t bucket = 0; bucket < kPaintLooks; ++bucket ) {
        Span.solid.paint[ bucket ] = fill_chunk( bank, chunks.paint[ bucket ], vertices( Traction, Span.attached_paint[ bucket ] ) );
    }
}

} // namespace

// solids of a span to be seen from near; made when the camera is near the span and released when it goes away
catenary_solid
catenary_span_solid( TTraction &Traction, glm::dvec3 const &Camera, bool const Spread ) {

    if( definition( Traction ) == nullptr ) { return {}; }
    // on a curved body the solids aren't made yet: they're laid out from the points in the world with +y as up, and so would stand
    // askew there. the lines of the span, turned into the world as the rest of the traction, show it from every distance
    if( true == world_geometry::current_body().curved() ) { return {}; }
    auto &span { *Traction.m_catenaryspan };
    auto const distance { camera_distance( Traction, Camera ) };
    // the solids are made within the range of the settings and released with a margin, so that they don't flicker at the limit
    auto const loaddistance { static_cast<double>( CatenarySettings.solid_range ) };
    auto const releasedistance { loaddistance * 1.25 + 10.0 };

    // contact wire with its section (Jan, 2026-12-03, "gfx.catenary.profiled_wire" in eu07.ini): from near, a hexagon further away; with a margin at a change
    auto const profiled { profile_wanted( span.solidprofiled, distance ) };
    // fittings from models (clamps of the droppers): LOD by the distance; -1 without models (placeholder solids). The source of the models registers itself
    // with the first solid (world/catenary_fittings.cpp in the exe, a mock in the tests)
    static bool const registered { []() { catenary_fittings_register(); return true; }() };
    static_cast<void>( registered );
    auto const modelled { CatenaryFittings.build != nullptr && CatenaryFittings.material != nullptr && CatenaryFittings.material( Traction.DamageFlag ) > 0 };
    auto const lod { modelled ? fitting_lod( span.solidlod, distance ) : -1 };

    if( span.solidloaded ) {
        auto const away { distance > releasedistance || loaddistance <= 0.0 };
        if( false == away && keep_solid( Traction, span, { distance, Spread, profiled, lod } ) ) { return span.solid; }
        // camera far away: the memory is freed, the lines are enough; another kind of the contact wire: the solids anew
        give_back_solid( span, true );
        if( away ) { return {}; }
    }
    if( loaddistance <= 0.0 || distance > loaddistance ) { return {}; }
    if( Spread && false == SolidPace().due( distance ) ) { return {}; }
    auto const start { solid_pace::clock::now() };

    catenary::span_geometry geometry;
    if( false == build( Traction, geometry ) ) { return {}; }
    std::vector<catenary::solid_vertex> wires;
    std::vector<catenary::solid_vertex> fittings;
    // clamps of the droppers from a model: off the list of the placeholder solids, the dropper ends in the eye of the clamp (Jan, 2026-12-04)
    std::vector<fitting_batch> clamps;
    // older catenary (black, tarnished): the old clamps of the Y rope
    if( lod >= 0 ) { clamps = take_clamps( geometry, *definition( Traction ), ( Traction.DamageFlag & ( 1 | 4 ) ) != 0 ); }
    catenary::contact_profile profile;
    profile.profiled = profiled;
    profile.wear = contact_wear( Traction );
    auto steel { span.attached[ 0 ] };
    std::vector<catenary::solid_vertex> bronze;
    build_messenger( *definition( Traction ), profile, geometry, steel, bronze );
    catenary::build_solid( *definition( Traction ), geometry, wires, fittings, profile );
    span.solidprofiled = profiled;
    span.solidlod = lod;
    // without the wires (catenary dismantled or under construction - a carrier with its wires in the gap) the attached solids remain: cords of cantilevers with thimbles,
    // earthing, reinforcing feeders (Jan, 2026-12-06: with a catenary under construction there were no cords with thimbles at all)
    if( wires.empty() && steel.empty() && bronze.empty() && false == has_attached( span ) ) { return {}; }
    if( catenary_crossing_hook() != nullptr ) { crossing_limiters( Traction, geometry, profile, lod, wires, fittings, clamps ).place(); }
    take_solid_bank( span );
    fetch_solid_material();
    span.clamps = std::move( clamps );
    fill_solid( Traction, lod, { wires, fittings, steel, bronze }, span );
    // span without wires (carrier of a catenary under construction / dismantled - all of it in the gap): the attached solids alone (cords of cantilevers, wires
    // of the earthing); without it the cords were only lines (Jan, 2026-12-05)
    span.solidloaded = any_solid( span.solid );
    SolidPace().made( start );
    return ( span.solidloaded ? span.solid : catenary_solid() );
}

namespace {

// the solids of a span released; they will be made anew when the camera comes near
void
drop_solid( TTraction const &Traction ) {
    if( false == static_cast<bool>( Traction.m_catenaryspan ) ) { return; }
    auto &span { *Traction.m_catenaryspan };
    if( false == span.solidloaded ) { return; }
    release_solid( span.solid );
    span.solid = {};
    span.solidloaded = false;
}

} // namespace

// span after a change of its neighbours (a span next to it made or removed in the editor): the lines computed anew, the solids to be made
// anew. the shape of a span depends on its neighbours (common Y ropes), and the lines are made once, with the geometry of the section,
// and the solids are kept too as long as the camera is near – without this they remained as computed for the former neighbours
void
catenary_span_refresh( TTraction const &Traction ) {
    drop_solid( Traction );
    if( Traction.m_geometry == null_handle ) { return; }
    gfx::vertex_array vertices;
    if( false == catenary_span_lines( Traction, vertices ) ) { return; }
    gfx::userdata_array userdata;
    GfxRenderer->Replace( vertices, userdata, Traction.m_geometry, GL_LINES );
}

// releases the lines and the solids of a span being removed
void
catenary_span_release( TTraction const &Traction ) {
    if( Traction.m_catenaryspan ) { give_back_solid( *Traction.m_catenaryspan, false ); }
    release( Traction.m_geometry );
}

// solid from outside of the span drawn along with it (rope of an anchoring); it will be made when the camera comes near next time
bool
catenary_span_attach( TTraction const &Traction, std::array<std::vector<catenary::solid_vertex>, kRopeLooks> const &Triangles, std::vector<catenary::solid_vertex> const &Copper,
    std::array<std::vector<catenary::solid_vertex>, kAluStates> const &Alu, std::vector<catenary::vec3> const &Lines,
    std::array<std::vector<catenary::solid_vertex>, kPaintLooks> const &Paint ) {
    if( false == static_cast<bool>( Traction.m_catenaryspan ) ) { return false; }
    drop_solid( Traction );
    Traction.m_catenaryspan->attached = Triangles;
    Traction.m_catenaryspan->attached_copper = Copper;
    Traction.m_catenaryspan->attached_alu = Alu;
    Traction.m_catenaryspan->attached_paint = Paint;
    // cords from afar: the lines of the span anew when they changed (they are made once, with the geometry)
    auto &lines { Traction.m_catenaryspan->attached_lines };
    if( auto const same { lines.size() == Lines.size() && std::equal( lines.begin(), lines.end(), Lines.begin(), []( catenary::vec3 const &A, catenary::vec3 const &B ) {
        return A.x == B.x && A.y == B.y && A.z == B.z; } ) }; false == same ) {
        lines = Lines;
        if( Traction.m_geometry != null_handle ) {
            gfx::vertex_array vertices;
            gfx::userdata_array userdata;
            if( catenary_span_lines( Traction, vertices ) ) { GfxRenderer->Replace( vertices, userdata, Traction.m_geometry, GL_LINES ); }
        }
    }
    return ( Traction.m_catenaryspan->definition != nullptr );
}

// gaps for a section insulator (the word "gap"); the lines and the solids will be made anew with the geometry
void
catenary_span_gaps( TTraction const &Traction, double const *Contact, double const *Messenger ) {
    if( false == static_cast<bool>( Traction.m_catenaryspan ) ) { return; }
    auto &span { *Traction.m_catenaryspan };
    std::array<double const *, 2> given { Contact, Messenger };
    for( int which = 0; which < 2; ++which ) {
        span.gapped[ which ] = ( given[ which ] != nullptr && given[ which ][ 1 ] > given[ which ][ 0 ] );
        if( span.gapped[ which ] ) { span.gap[ which ][ 0 ] = given[ which ][ 0 ]; span.gap[ which ][ 1 ] = given[ which ][ 1 ]; }
    }
}

void
catenary_span_undropped( TTraction &Traction ) {
    if( false == static_cast<bool>( Traction.m_catenaryspan ) ) { return; }
    Traction.m_catenaryspan->undropped = true;
    if( Traction.m_geometry != null_handle ) { catenary_span_refresh( Traction ); }
}

void
catenary_span_bends( TTraction &Traction, double const Atstart, double const Atend ) {
    if( false == static_cast<bool>( Traction.m_catenaryspan ) ) { return; }
    Traction.m_catenaryspan->held = true;
    Traction.m_catenaryspan->bends = { Atstart, Atend };
    if( Traction.m_geometry != null_handle ) { catenary_span_refresh( Traction ); }
}

void
catenary_span_keep_clear( TTraction &Traction, double const From, double const To ) {
    if( false == static_cast<bool>( Traction.m_catenaryspan ) || Traction.m_catenaryspan->hangergaps.size() < 2 ) { return; }
    auto &gaps { Traction.m_catenaryspan->hangergaps };
    auto const length { std::accumulate( gaps.begin(), gaps.end(), 0.0 ) };
    double constexpr fromend { 0.3 };       // m, no dropper nearer to the end of the span
    double constexpr apart { 0.5 };         // m, nor nearer to another one
    std::vector<double> places;
    auto at { 0.0 };
    for( std::size_t index = 0; index + 1 < gaps.size(); ++index ) {
        at += gaps[ index ];
        auto place { at };
        if( at > From && at < To ) {
            auto const before { at - From < To - at };
            place = ( before && From > fromend ) || To > length - fromend ? From : To;
        }
        if( place < fromend || place > length - fromend || ( false == places.empty() && place - places.back() < apart ) ) { continue; }
        places.push_back( place );
    }
    if( places.empty() ) { return; }
    gaps.clear();
    auto previous { 0.0 };
    for( auto const place : places ) { gaps.push_back( place - previous ); previous = place; }
    gaps.push_back( length - previous );
    if( Traction.m_geometry != null_handle ) { catenary_span_refresh( Traction ); }
}

// masts without Y at the ends of the span (the word "noy"); the lines and the solids will be made anew with the geometry
void
catenary_span_no_y( TTraction const &Traction, bool const Start, bool const End ) {
    if( false == static_cast<bool>( Traction.m_catenaryspan ) ) { return; }
    Traction.m_catenaryspan->no_y[ 0 ] = Start;
    Traction.m_catenaryspan->no_y[ 1 ] = End;
}

bool
catenary_span_contact_gap( TTraction const &Traction, double &From, double &To ) {
    if( false == static_cast<bool>( Traction.m_catenaryspan ) || false == Traction.m_catenaryspan->gapped[ 0 ] ) { return false; }
    From = Traction.m_catenaryspan->gap[ 0 ][ 0 ];
    To = Traction.m_catenaryspan->gap[ 0 ][ 1 ];
    return true;
}

std::vector<glm::dvec3>
catenary_span_hangers( TTraction const &Traction ) {
    std::vector<glm::dvec3> hangers;
    if( definition( Traction ) == nullptr ) { return hangers; }
    catenary::span_geometry geometry;
    if( false == build( Traction, geometry, false ) ) { return hangers; }
    for( auto const &element : geometry.elements ) {
        if( element.kind != catenary::element_kind::hanger ) { continue; }
        hangers.emplace_back( 0.5 * ( element.from.x + element.to.x ), 0.5 * ( element.from.y + element.to.y ), 0.5 * ( element.from.z + element.to.z ) );
    }
    return hangers;
}

bool
catenary_span_messenger_solid( TTraction const &Traction, double const Lift, bool const Hangers, std::vector<catenary::solid_vertex> &Solid ) {
    if( definition( Traction ) == nullptr ) { return false; }
    catenary::span_geometry geometry;
    if( false == build( Traction, geometry, false ) ) { return false; }
    // ASSUMPTION: the shape of the messenger wire as with the contact wires (without them it would sag a little less) - good enough by eye
    catenary::span_geometry kept;
    for( auto element : geometry.elements ) {
        using enum catenary::element_kind;
        if( auto const take { element.kind == messenger || element.kind == y_rope || ( Hangers && element.kind == hanger ) }; false == take ) { continue; }
        element.from.y += Lift;
        element.to.y += Lift;
        kept.elements.push_back( element );
    }
    for( auto fitting : geometry.fittings ) {
        using enum catenary::fitting_kind;
        if( auto const take { fitting.kind == y_clamp || fitting.kind == link_clamp || ( Hangers && ( fitting.kind == rope_clamp || fitting.kind == wire_clamp ) ) };
            false == take ) { continue; }
        fitting.position.y += Lift;
        kept.fittings.push_back( fitting );
    }
    std::vector<catenary::solid_vertex> fittings;
    catenary::contact_profile const profile {};
    catenary::build_solid( *definition( Traction ), kept, Solid, fittings, profile );
    Solid.insert( Solid.end(), fittings.begin(), fittings.end() );
    return true;
}

// point of the messenger wire or of the axis of the contact wires at the distance Along in the plan from the first end (the mean of the wires which are there)
bool
catenary_span_point( TTraction const &Traction, double const Along, bool const Messenger, glm::dvec3 &Point, int const Index ) {
    if( definition( Traction ) == nullptr ) { return false; }
    catenary::span_geometry geometry;
    if( false == build( Traction, geometry, false ) ) { return false; }
    auto const kind { Messenger ? catenary::element_kind::messenger : catenary::element_kind::contact };
    std::array<double, 3> sum { 0.0, 0.0, 0.0 };
    int count { 0 };
    int skip { std::max( 0, Index ) };  // contact / messenger wires in the order of the span (messenger wires: the upper one, then the lower one)
    for( auto const &element : geometry.elements ) {
        if( element.kind != kind ) { continue; }
        auto const a { plan_along( Traction, element.from ) };
        auto const b { plan_along( Traction, element.to ) };
        if( std::abs( b - a ) < 1e-9 || Along < std::min( a, b ) || Along > std::max( a, b ) ) { continue; }
        if( skip > 0 ) { --skip; continue; }
        auto const t { ( Along - a ) / ( b - a ) };
        sum[ 0 ] += element.from.x + ( element.to.x - element.from.x ) * t;
        sum[ 1 ] += element.from.y + ( element.to.y - element.from.y ) * t;
        sum[ 2 ] += element.from.z + ( element.to.z - element.from.z ) * t;
        ++count;
        // messenger wire or the chosen contact wire: only the one asked for
        if( Messenger || Index >= 0 ) { break; }
    }
    if( count == 0 ) { return false; }
    Point.x = sum[ 0 ] / count;
    Point.y = sum[ 1 ] / count;
    Point.z = sum[ 2 ] / count;
    return true;
}
