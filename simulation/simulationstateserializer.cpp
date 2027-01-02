/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "simulation/simulationstateserializer.h"
#include "simulation/scenariovalues.h"
#include "simulation/sceneryexport.h"

#include "utilities/Globals.h"
#include "utilities/datanumber.h"
#include "simulation/simulation.h"
#include "world/Track.h"
#include "world/Traction.h"
#include "simulation/simulationtime.h"
#include "simulation/simulationsounds.h"
#include "simulation/simulationenvironment.h"
#include "environment/liveweather.h"
#include "environment/georeference.h"
#include "simulation/simulationtest.h"
#include "simulation/includedsbt.h"
#include "scene/nodewords.h"
#include "scene/scenenodegroups.h"
#include "scene/scenelayers.h"
#include "scene/sceneterrain.h"
#include "scene/farterrain.h"
#include "scene/placedblocks.h"
#include "rendering/particles.h"
#include "world/Event.h"
#include "world/MemCell.h"
#include "world/MemCellReading.h"
#include "world/launcherwords.h"
#include "vehicle/Driver.h"
#include "vehicle/DynObj.h"
#include "model/AnimModel.h"
#include "model/TextModelsAhead.h"
#include "utilities/filesopenedahead.h"
#include "model/MdlMngr.h"
#include "model/TreeGenXModels.h"
#include "world/trees/treeclassic.h"
#include "rendering/lightarray.h"
#include "world/TractionPower.h"
#include "world/TractionReading.h"
#include "world/TrackReading.h"
#include "world/SweepReading.h"
#include "world/catenary_scene.h"
#include "world/unreferrednames.h"
#include "world/catenary_arcing.h"
#include "world/Road.h"
#include "world/Sweep.h"
#include "world/RoadPoint.h"
#include "world/TrackPoint.h"
#include "world/powerline_directives.h"
#include "world/powerline_node.h"
#include "world/powerline_pole.h"
#include "application/application.h"
#include "rendering/renderer.h"
#include "utilities/Logs.h"
#include "utilities/Timer.h"
#include "utilities/utilities.h"
#include "utilities/lazyrandom.h"
#include "utilities/uuid.hpp"
#include "version_info.h"
#include <set>
#include <tuple>
#include <unordered_map>
#include "world/worldlogiccache.h"
#include "world/worldsource.h"
#include "world/worldload.h"
#include "world/worldsourceprefab.h"
#include "world/worldsourceprefabrecords.h"
#include "world/worldsourcerecord.h"
#include "world/RailProfileFile.h"
#include "world/worldsourcechecks.h"
#include "world/worldsourcesignal.h"
#include "simulation/signals.h"
#include "world/worldsourceeditor.h"
#include "world/scenarioindex.h"
#include "world/tractionreach.h"
#include "world/worldtiles.h"
#include "scene/scenerychunks.h"
#include "simulation/scenerychunks.h"
#include "simulation/keptmodels.h"
#ifdef WITH_LUA
#include "scripting/lua.h"
#endif
#include "world/worldimport.h"
#include "editor/editorTerrainStreamer.hpp"
#include "scene/heightlayer.h"
#include "scene/sharedcache.h"
#include "physics/vehicle.h"
#include "utilities/mappedfile.h"
#include "simulation/logicregions.h"
#include "world/SleeperWorker.h"
#include "simulation/simulationsnapshotworld.h"
#include "vehicle/crew.h"
#include "vehicle/trainsetcrew.h"
#include "rendering/common/watersurroundings.h"

#include <algorithm>
#include <filesystem>
#include <format>
#include <functional>
#include <fstream>
#include <iterator>
#include <array>
#include <map>
#include <numeric>
#include <optional>
#include <mutex>
#include <ranges>
#include <span>
#include <string_view>
#include <type_traits>
#include <unordered_set>

namespace simulation {

namespace {

// the key of the place of the scenery on the planet, for the caches made of it there (world_logic_cache::load_settings::planetPlacement):
// set with the body, empty on the plane
std::string &planetPlacementKey() {

    static std::string key;
    return key;
}

// what the log says of the placement the //$g line of the main scenery file gave
std::string placementSource( world_geometry::SceneryGeoreference const &Georeference, world_geometry::scenery_placement const &Placement ) {

    using enum world_geometry::SceneryGrid;
    switch( Georeference.grid ) {
        case puwg1992:
            return std::format( "by its //$g PUWG 1992 line ({:.3f} km E, {:.3f} km N), the north of the grid {:.4f} degrees east of the true north",
                Georeference.east / 1000.0, Georeference.north / 1000.0, glm::degrees( Placement.Placement.azimuth ) );
        case eu07424:
            return std::format( "by its //$g EU07-424 line ({:g} km E, {:g} km N), in the grid of the fictional sceneries", Georeference.east, Georeference.north );
        case none:
            break;
    }
    return "with no georeference, at the default place";
}

// sets the body of the scenery about to be read, and the placement on it: the fictional planet with world.planet (not in the
// editor, which would save the scenery in the axes of the planet), the plane otherwise. returns whether it goes onto the planet
bool place_on_planet( std::string_view const Scenariofile ) {

    auto const onplanet { Global.world_planet && false == Global.editor_session && Scenariofile != "$.scn" };
    if( Global.world_planet && false == onplanet ) {
        WriteLog( "world.planet: the scenery stays on the plane in the editor" );
    }
    planetPlacementKey().clear();
    if( false == onplanet ) {
        world_geometry::set_current_body( world_geometry::body::plane() );
        world_geometry::forget_scenery_placement();
        world_geometry::clear_plan_anchor();
        return false;
    }
    auto const planet { Global.world_planet_radius > 0.0 ?
        world_geometry::body::fictional_planet( Global.world_planet_radius ) :
        world_geometry::body::fictional_planet() };
    world_geometry::set_current_body( planet );
    auto const shape { Global.world_planet_radius > 0.0 ? std::format( "a sphere of {:.0f} m", Global.world_planet_radius ) : std::string { "the WGS84 ellipsoid" } };
    if( Global.world_planet_ecef ) {
        // a scenery made on the body: its points are the points of the planet, no projection. the plan the fields and the map are read
        // in is the tangent plane at latitude 0, longitude 0
        world_geometry::forget_scenery_placement();
        world_geometry::set_plan_anchor( planet.surface_along( glm::dvec3 { 1.0, 0.0, 0.0 } ) );
        planetPlacementKey() = std::format( "ecef {:a} {:a}", planet.a, planet.b );
        WriteLog( std::format( "world.planet: the scenery is read in the coordinates of the fictional planet ({}), with no projection", shape ) );
        return true;
    }
    // the //$g line of the main scenery file puts it at its place: PUWG 1992 where it lies, EU07-424 in the shared grid of the fictional
    // sceneries, and a scenery without one at the default anchor, in the centre of Poland, where the sun of the plane is
    auto const grid { georeference::MainFileGeoreference( std::string { Scenariofile } ) };
    auto const placement { world_geometry::PlacementOf( planet, grid ) };
    world_geometry::set_scenery_placement( placement );
    planetPlacementKey() = world_geometry::PlacementKey( planet, grid );
    // the fields over the scenery are read in the tangent plane at its zero, in the axes of the scenery there
    world_geometry::set_plan_anchor( placement.place( glm::dvec3 { 0.0 } ), glm::transpose( placement.frame( glm::dvec3 { 0.0 } ) ) );
    auto const zero { world_geometry::to_geodetic( planet, placement.place( glm::dvec3 { 0.0 } ) ) };
    WriteLog( std::format( "world.planet: the scenery goes onto the fictional planet ({}) {}, its zero at latitude {:.5f}, longitude {:.5f}",
        shape, placementSource( grid, placement ), glm::degrees( zero.latitude ), glm::degrees( zero.longitude ) ) );
    return true;
}

// the point of the scenery a point of the world is at: on a scenery put onto a body (world.planet), where the placement takes it from, as
// the regions of the logic and the tiles of the surroundings are of the plane of the scenery
std::optional<glm::dvec3>
scenery_location( std::optional<glm::dvec3> const &World ) {

    auto const *placement { world_geometry::session_scenery_placement() };
    if( ( false == World.has_value() ) || ( placement == nullptr ) ) { return World; }
    return placement->locate( *World );
}

// world.planet: whether the shapes of the cache of the shapes can go onto the body with their sections (scene/placedblocks.h): a scenery
// put onto it, not one read in its coordinates (world.planet.ecef), on a body large enough for a section to bend little over it
bool
placed_sections_fit() {

    auto const *placement { world_geometry::current_scenery_placement() };
    if( placement == nullptr ) {
        WriteLog( "world.planet: the shape cache isn't used, the scenery is read in the coordinates of the body" );
        return false;
    }
    if( auto const bend { scene::placed_blocks::SectionBend( *placement, scene::EU07_SECTIONSIZE / 2.0 ) }; bend > scene::placed_blocks::sectionBendLimit ) {
        WriteLog( std::format( "world.planet: the shape cache isn't used, a section put onto the body whole would bend {:.2f} m from its place at a corner", bend ) );
        return false;
    }
    return true;
}

// a model at a point of the scenery: put into the world, and with world.planet given the axes of the scenery there
void place_instance( TAnimModel &Instance, glm::dvec3 const &Local ) {

    Instance.location( world_geometry::scenery_point( Local ) );
    if( auto const *placement { world_geometry::current_scenery_placement() }; placement != nullptr ) {
        Instance.basis( placement->frame( Local ) );
    }
}

double vehicle_length( std::string const &Folder, std::string const &Type ) {

    physics::Vehicle probe( 0.0, Type, Type, 0 );
    return probe.LoadFIZ( paths::dynamic + Folder + "/" ) ? probe.Dim.L : 0.0;
}

// with world.regions the statement of a catenary stays with the whole package, loaded at the start and never let go of, rather than
// going into the region of the first thing it made: its spans reach over many regions, and the catenary keeps their addresses.
// splitting it by the regions is left to whoever needs it: the chains, the anchors and the power circuit cross their edges
void package_wide_catenary() {
    simulation::Region->take_insert();
}

// the catenary straight in the scenery file belongs to the file (layer) it's in, the scenery save writes it there
std::string catenary_file( cParser const &Input ) {

    auto const layer { scene::Layers.handle() };
    return ( ( layer != null_handle && Input.InLayerFile() ) ? scene::Layers.layer( layer ).name : Input.Name() );
}

// checks the definition of trainsets to be placed while the simulation runs. it can hold only what a scenery file has
// from "trainset" to "endtrainset", each trainset on a track which exists, with vehicles of names not in use yet
class trainset_check {

public:
    explicit trainset_check( std::string const &Definition ) :
        m_input( Definition, cParser::buffer_TEXT, Global.asCurrentSceneryPath, Global.bLoadTraction )
    {}
    // returns: what keeps the definition from being placed, or nothing if it can be
    std::string fault() {
        auto token { m_input.getToken<std::string>() };
        while( false == token.empty() && true == m_fault.empty() ) {
            statement( token );
            token = m_input.getToken<std::string>();
        }
        if( false == m_fault.empty() ) { return m_fault; }
        if( true == m_open ) { return "the last trainset doesn't end with \"endtrainset\""; }
        if( m_trainsets == 0 ) { return "no trainset is defined"; }
        return {};
    }

private:
    void statement( std::string const &Token ) {
        if( Token == "trainset" ) { header(); }
        else if( Token == "reversed" ) { reversed(); }
        else if( Token == "assignment" ) { assignment(); }
        else if( Token == "node" ) { vehicle(); }
        else if( Token == "endtrainset" ) { close(); }
        else { m_fault = std::format( "unexpected token \"{}\"", Token ); }
    }
    void header() {
        if( true == m_open ) {
            m_fault = "a trainset begins before the previous one ends";
            return;
        }
        std::string name;
        std::string track;
        m_input.getTokens( 4 );
        m_input >> name >> track;
        if( simulation::Paths.find( track ) == nullptr ) {
            m_fault = std::format( R"(track "{}" of trainset "{}" doesn't exist)", track, name );
            return;
        }
        m_open = true;
        m_vehicles = 0;
    }
    void reversed() {
        if( false == m_open || m_vehicles > 0 ) {
            m_fault = "\"reversed\" has to follow the trainset header, ahead of its vehicles";
        }
    }
    void assignment() {
        if( false == m_open ) {
            m_fault = "\"assignment\" outside of a trainset";
            return;
        }
        skip_until( "endassignment" );
    }
    void vehicle() {
        if( false == m_open ) {
            m_fault = "a node outside of a trainset";
            return;
        }
        std::string rangemax;
        std::string rangemin;
        std::string name;
        std::string type;
        m_input.getTokens( 4 );
        m_input >> rangemax >> rangemin >> name >> type;
        if( type != "dynamic" ) {
            m_fault = std::format( R"(node "{}" of type "{}", only vehicles can be placed)", name, type );
            return;
        }
        skip_until( "enddynamic" );
        ++m_vehicles;
        if( name.empty() || name == "none" ) { return; }
        if( simulation::Vehicles.find( name ) != nullptr || false == m_names.insert( name ).second ) {
            m_fault = std::format( "vehicle name \"{}\" is in use", name );
        }
    }
    void close() {
        if( false == m_open ) {
            m_fault = "\"endtrainset\" outside of a trainset";
            return;
        }
        if( m_vehicles == 0 ) {
            m_fault = "a trainset without vehicles";
            return;
        }
        m_open = false;
        ++m_trainsets;
    }
    void skip_until( std::string_view Token ) {
        auto token { m_input.getToken<std::string>() };
        while( false == token.empty() && token != Token ) {
            token = m_input.getToken<std::string>();
        }
    }

    cParser m_input;
    std::string m_fault;
    bool m_open { false };
    int m_vehicles { 0 };
    int m_trainsets { 0 };
    std::unordered_set<std::string, transparent_string_hash, std::equal_to<>> m_names;
};

// the power lines and their poles are placed by the offset of the block they're in alone: a rotation or a scale of the
// block isn't applied to them, which the log tells
void reportUnturned( std::string_view const Kind, std::string const &Name, function_ref<std::string()> const Place, scene::scratch_data const &Scratchpad ) {

    auto const &location { Scratchpad.location };
    // a block scaled by 1 1 1 changes nothing: the top of the stack is the whole scale
    if( bool const unscaled { location.scale.empty() || location.scale.top() == glm::vec3( 1.f ) }; location.rotation == glm::vec3( 0.f ) && unscaled ) { return; }
    ErrorLog( std::format( R"(Bad scenario: {} "{}" in {} is in a rotated or scaled block: only the offset of the block is applied to it)", Kind, Name, Place()) );
}

// a release before the power lines reads the words of an entry one by one: a pole named as a directive of its starts one
void reportDirectivePoles( powerline::LineDefinition const &Line, std::string const &Name, function_ref<std::string()> const Place ) {

    auto const found { std::ranges::find_if( Line.points, []( powerline::LinePoint const &Point ) { return powerline::IsSceneryDirective( Point.pole ); } ) };
    if( found == Line.points.end() ) { return; }
    ErrorLog( std::format( R"(Bad scenario: power line "{}" in {} names a pole "{}", which an older release takes for a directive)", Name, Place(), found->pole ) );
}

} // namespace

namespace {

// the transformations a statement is read with
world_logic_cache::context
transformations_of( scene::scratch_data::location_data const &Location ) {

    world_logic_cache::context context;
    context.has_offset = ( false == Location.offset.empty() );
    if( context.has_offset ) {
        context.offset_x = Location.offset.top().x;
        context.offset_y = Location.offset.top().y;
        context.offset_z = Location.offset.top().z;
    }
    context.has_scale = ( false == Location.scale.empty() );
    if( context.has_scale ) {
        context.scale_x = Location.scale.top().x;
        context.scale_y = Location.scale.top().y;
        context.scale_z = Location.scale.top().z;
    }
    context.rotation_x = Location.rotation.x;
    context.rotation_y = Location.rotation.y;
    context.rotation_z = Location.rotation.z;
    return context;
}

// sets the transformations a statement was read with, for a statement read out of the order of the file
void
restore_transformations( scene::scratch_data::location_data &Location, world_logic_cache::context const &Context ) {

    Location.offset = {};
    if( Context.has_offset ) {
        Location.offset.emplace( Context.offset_x, Context.offset_y, Context.offset_z );
    }
    Location.scale = {};
    if( Context.has_scale ) {
        Location.scale.emplace( Context.scale_x, Context.scale_y, Context.scale_z );
    }
    Location.rotation = { Context.rotation_x, Context.rotation_y, Context.rotation_z };
}

// the order to replay the statements in, asked for by EU07_WORLD_REPLAY_ORDER, a debugging aid for the loading by regions of the next
// steps and not a setting for players: "file", the order of the file, by seeks on the tape; "regions", the statements of the whole
// package first, then those of each region; "regions-first", the regions first. the region orders don't load a real scenery yet:
// the vehicles and the groups are of the whole package, and come before or after the tracks and nodes they need. none with no
// variable or no table: then the tape plays through as it was recorded
std::vector<std::size_t>
replay_order( world_logic_cache::statement_table const &Table ) {

    std::vector<std::size_t> order;
    auto const *asked { std::getenv( "EU07_WORLD_REPLAY_ORDER" ) };
    if( asked == nullptr || Table.statements.empty() ) {
        return order;
    }
    if( std::string_view const mode { asked }; mode == "file" ) {
        for( std::size_t index = 0; index < Table.statements.size(); ++index ) {
            order.push_back( index );
        }
    }
    else if( mode == "regions" || mode == "regions-first" ) {
        // the statements of the whole package ahead of the regions, or after them
        std::vector<std::size_t> package;
        std::map<std::uint64_t, std::vector<std::size_t>> regions;
        for( std::size_t index = 0; index < Table.statements.size(); ++index ) {
            if( Table.statements[ index ].region == 0 ) {
                package.push_back( index );
            }
            else {
                regions[ Table.statements[ index ].region ].push_back( index );
            }
        }
        if( mode == "regions" ) {
            order = package;
        }
        for( auto const &[ region, indices ] : regions ) {
            order.insert( order.end(), indices.begin(), indices.end() );
        }
        if( mode == "regions-first" ) {
            order.insert( order.end(), package.begin(), package.end() );
        }
    }
    return order;
}

// binds the two regions, noting what bound them when the pair is new
void
bind_noted( deserializer_state &Loading, std::uint64_t const First, std::uint64_t const Second, std::string_view const Reason, std::string_view const Name ) {

    auto const before { Loading.statements.bindings.size() };
    world_logic_cache::bind_regions( Loading.statements, First, Second );
    if( Loading.statements.bindings.size() != before ) {
        Loading.bindingsources.emplace_back( Reason, std::string { Name }, First, Second );
    }
}

// how far apart two regions are, in regions along x or z, whichever is more
std::uint32_t
region_distance( std::uint64_t const First, std::uint64_t const Second ) {

    auto const first { world_geometry::tile_id::from_raw( First ).to_face_ij() };
    auto const second { world_geometry::tile_id::from_raw( Second ).to_face_ij() };
    auto const apart = []( std::uint32_t const A, std::uint32_t const B ) { return ( A > B ? A - B : B - A ); };
    return std::max( apart( first.i, second.i ), apart( first.j, second.j ) );
}

// what bound the regions, for the log: the pairs by their reason, then the pairs farthest apart with what bound them
std::string
bindings_text( std::vector<deserializer_state::binding_source> Sources ) {

    std::map<std::string_view, std::size_t> reasons;
    for( auto const &source : Sources ) {
        ++reasons[ source.reason ];
    }
    std::string text { "regions bound by" };
    for( auto const &[ reason, count ] : reasons ) {
        text += std::format( " {}: {} pairs;", reason, count );
    }
    std::ranges::stable_sort( Sources, std::ranges::greater {}, []( deserializer_state::binding_source const &Source ) { return region_distance( Source.first, Source.second ); } );
    text += " the farthest apart:";
    for( auto const &source : Sources | std::views::take( 20 ) ) {
        text += std::format( " {} \"{}\" ({} regions apart);", source.reason, source.name, region_distance( source.first, source.second ) );
    }
    return text;
}

// the region of the statement that made the node or sound of the address (of its scene::basic_node); none (0) for one no statement
// made, as the cells built into the simulation, and for one a statement of the whole package made, as a power source
std::uint64_t
region_made_in( deserializer_state const &Loading, void const *Node ) {

    if( Node == nullptr ) {
        return 0;
    }
    auto const lookup { Loading.nodestatements.find( Node ) };
    return ( lookup == Loading.nodestatements.end() ? 0 : world_logic_cache::region_of_statement( Loading.statements, lookup->second ) );
}

std::uint64_t
node_region( deserializer_state const &Loading, scene::basic_node const *Node ) {

    return region_made_in( Loading, static_cast<void const *>( Node ) );
}

// a launcher of the whole package: a global one, set off by the time, or one driven by radio. its statement is of the whole package
// wherever it stands, and it sets off its event wherever that is
bool
launches_package_wide( TEventLauncher const &Launcher ) {

    return Launcher.IsGlobal() || Launcher.IsRadioActivated();
}

// puts the statement of each event which refers to nodes made by statements of regions into the first of those regions, binding the
// others to it, so the event loads with what it acts on, reads and tests (world_logic_cache::place_events()); an event which refers to
// nothing in a region, or whose name more than one statement gives, stays with the whole package. the events in regions which the
// events and the launchers of the whole package set off are deferred. returns: the number of events placed
std::size_t
place_events( deserializer_state &Loading ) {

    auto const &sequence { simulation::Events.sequence() };
    std::vector<world_logic_cache::event_references> events;
    events.reserve( sequence.size() );
    std::unordered_map<basic_event const *, std::size_t> indexof;
    for( auto const *event : sequence ) {
        auto const lookup { Loading.eventstatements.find( event->name() ) };
        indexof.emplace( event, events.size() );
        auto &item { events.emplace_back() };
        item.name = event->name();
        item.statement = ( lookup == Loading.eventstatements.end() ? std::string::npos : lookup->second );
    }
    for( std::size_t index = 0; index < sequence.size(); ++index ) {
        basic_event::references references;
        sequence[ index ]->collect_references( references );
        for( auto const *node : references.nodes ) {
            events[ index ].regions.push_back( region_made_in( Loading, node ) );
        }
        for( auto const *child : references.events ) {
            if( auto const lookup { indexof.find( child ) }; lookup != indexof.end() ) {
                events[ index ].children.push_back( lookup->second );
            }
        }
    }
    std::vector<std::size_t> launched;
    for( auto const *launcher : simulation::Events.launchers() ) {
        if( false == launches_package_wide( *launcher ) ) {
            continue;
        }
        for( auto const *event : { launcher->first_event(), launcher->second_event() } ) {
            if( auto const lookup { indexof.find( event ) }; lookup != indexof.end() ) {
                launched.push_back( lookup->second );
            }
        }
    }
    auto const placement { world_logic_cache::place_events( Loading.statements, events, launched ) };
    for( auto const &binding : placement.bindings ) {
        Loading.bindingsources.emplace_back(
            binding.children ? "the events an event sets off" : "the places an event refers to",
            events[ binding.event ].name, binding.first, binding.second );
    }
    return placement.placed;
}

using name_set = std::unordered_set<std::string, transparent_string_hash, std::equal_to<>>;

// the names the logic loaded refers to but by its events: the tracks of the memory cells and of the vehicles, the cells of the event
// launchers and of the friction of the tracks, the tracks with isolated sections, the parallel runs of the traction
name_set
node_referred_names() {

    name_set referred;
    auto const refer = [ &referred ]( scene::basic_node const *Node ) {
        if( Node != nullptr ) {
            referred.insert( Node->name() );
        } };
    for( auto const *cell : simulation::Memory.sequence() ) {
        refer( cell->Track );
    }
    for( auto const *launcher : simulation::Events.launchers() ) {
        refer( launcher->memory_cell() );
    }
    for( auto const *track : simulation::Paths.sequence() ) {
        refer( track->m_friction.second );
        if( false == track->Isolated.empty() ) {
            refer( track );
        }
    }
    for( auto *vehicle : simulation::Vehicles.sequence() ) {
        refer( vehicle->MyTrack );
        refer( vehicle->GetTrack() );
    }
    for( auto const *traction : simulation::Traction.sequence() ) {
        // the catenary deletes and makes anew some of its spans while loading, which leaves empty places in the table
        if( traction != nullptr ) { referred.insert( traction->asParallel ); }
    }
    return referred;
}

// the names the logic loaded refers to: the target nodes, the sounds and the input cells of the events, and node_referred_names()
name_set
referred_names() {

    auto referred { node_referred_names() };
    for( auto const *event : simulation::Events.sequence() ) {
        basic_event::references references;
        event->collect_references( references );
        referred.insert( references.names.begin(), references.names.end() );
    }
    return referred;
}

// binds the regions of the nodes of a repeated name when something refers to that name (referred_names()). a load by regions then finds
// the same node of the name as the whole logic does; a name nothing refers to (as the names the editor gives) binds nothing
void
bind_repeated_names( deserializer_state &Loading ) {

    if( Loading.repeatednames.empty() ) {
        return;
    }
    auto const referred { referred_names() };
    for( auto const &pair : Loading.repeatednames ) {
        if( referred.contains( pair.name ) ) {
            bind_noted( Loading, pair.first, pair.second, pair.reason, pair.name );
        }
    }
}

// the groups of bound regions for the log: how many, and how many regions the largest holds
std::string
groups_text( std::vector<std::vector<std::uint64_t>> const &Groups ) {

    std::size_t largest { 0 };
    for( auto const &group : Groups ) {
        largest = std::max( largest, group.size() );
    }
    return std::format( "{} groups, the largest of {} regions", Groups.size(), largest );
}

// the region of the statement of the event, 0 for none
std::uint64_t
event_region( deserializer_state const &Loading, basic_event const *Event ) {

    if( Event == nullptr ) {
        return 0;
    }
    auto const &statements { Loading.statements.statements };
    auto const lookup { Loading.eventstatements.find( Event->name() ) };
    return ( lookup == Loading.eventstatements.end() || lookup->second >= statements.size() ? 0 : statements[ lookup->second ].region );
}

// binds the region of the track to those of its events and of its friction cell, and of the events and the memory cells of its isolated
// sections
void
bind_track_references( deserializer_state &Loading, TTrack const &Track ) {

    auto const region { node_region( Loading, &Track ) };
    for( auto const *sequence : { &Track.m_events0, &Track.m_events1, &Track.m_events2, &Track.m_events0all, &Track.m_events1all, &Track.m_events2all } ) {
        for( auto const &[ eventname, event ] : *sequence ) {
            bind_noted( Loading, region, event_region( Loading, event ), "the events of a track", Track.name() );
        }
    }
    bind_noted( Loading, region, node_region( Loading, Track.m_friction.second ), "the friction cell of a track", Track.name() );
    for( auto const *isolated : Track.Isolated ) {
        for( auto const *event : { isolated->evBusy, isolated->evFree, isolated->evInc, isolated->evDec } ) {
            bind_noted( Loading, region, event_region( Loading, event ), "an isolated section", isolated->asName );
        }
        if( isolated->pMemCell != nullptr && isolated->pMemCell->is_exportable ) {
            bind_noted( Loading, region, node_region( Loading, isolated->pMemCell ), "an isolated section", isolated->asName );
        }
    }
}

// places the isolated ... endisolated statements in the region of their tracks. returns: the number of them
std::size_t
place_isolated( deserializer_state &Loading ) {

    auto &table { Loading.statements };
    std::size_t placed { 0 };
    for( auto const &[ index, regions ] : Loading.isolatedstatements ) {
        if( index >= table.statements.size() || table.statements[ index ].region != 0 ) {
            continue;
        }
        auto const first { std::ranges::min( regions ) };
        for( auto const region : regions ) {
            bind_noted( Loading, first, region, "an isolated statement", "" );
        }
        table.statements[ index ].region = first;
        ++placed;
    }
    return placed;
}

// binds the region of each node to the regions of what it refers to by name and binds when it is initialized: the events and the
// friction cell of the tracks, the events and the memory cells of their isolated sections, the events and the cells of the event
// launchers, the tracks and the events of the memory cells. a load by regions then makes them together. the isolated ... endisolated
// statements go into the region of their tracks. the launchers of the whole package bind nothing: their events are deferred
// (place_events()). call after place_events(). returns: the number of isolated statements placed
std::size_t
bind_references( deserializer_state &Loading ) {

    for( auto const *track : simulation::Paths.sequence() ) {
        bind_track_references( Loading, *track );
    }
    for( auto const *launcher : simulation::Events.launchers() ) {
        if( launches_package_wide( *launcher ) ) {
            continue;
        }
        auto const region { node_region( Loading, launcher ) };
        bind_noted( Loading, region, event_region( Loading, launcher->first_event() ), "an event launcher", launcher->name() );
        bind_noted( Loading, region, event_region( Loading, launcher->second_event() ), "an event launcher", launcher->name() );
        bind_noted( Loading, region, node_region( Loading, launcher->memory_cell() ), "an event launcher", launcher->name() );
    }
    for( auto const *cell : simulation::Memory.sequence() ) {
        auto const region { node_region( Loading, cell ) };
        bind_noted( Loading, region, node_region( Loading, cell->Track ), "a memory cell", cell->name() );
        bind_noted( Loading, region, event_region( Loading, cell->sent_event() ), "a memory cell", cell->name() );
    }
    return place_isolated( Loading );
}

// the folder of the cache file, which holds the folder of the shared segments
std::string
cache_folder( std::string_view const Cachefile ) {

    auto const split { Cachefile.find_last_of( "/\\" ) };
    return ( split == std::string_view::npos ? std::string {} : std::string { Cachefile.substr( 0, split + 1 ) } );
}

// whether what was written before (the shared segments of the logic cache, the packages of the maps) may be taken over as it was:
// only in the editor's compile after a save (--build-caches --reuse-segments). a game load and the compile for the release packages
// make it all
bool
reuse_asked() {

    return true == Global.test.build_caches && true == Global.test.reuse_segments;
}

// the shared segments of the logic cache written before which the split may take over, as they were: only for the editor's compile
// after a save (reuse_asked())
world_logic_cache::earlier_cache
earlier_segments( std::string const &Cachefile, std::uint64_t const Engine ) {

    world_logic_cache::earlier_cache earlier;
    if( true == reuse_asked() ) {
        world_logic_cache::read_earlier( Cachefile, cache_folder( Cachefile ), Engine, earlier );
    }
    return earlier;
}

// how many shared segments the split took over from the cache written before, for the log
void
log_taken_segments( std::vector<world_logic_cache::segment> const &Segments ) {

    if( auto const taken { std::ranges::count_if( Segments, []( world_logic_cache::segment const &Part ) { return Part.taken != 0; } ) }; taken > 0 ) {
        WriteLog( std::format( "Logic cache: {} shared segments taken over from the cache written before, as they were", taken ) );
    }
}

// the segments of a cache for the log: how many are shared and how many bytes they hold, and the same of those of the scenario
std::string
segments_text( std::vector<world_logic_cache::segment> const &Segments ) {

    std::size_t shared { 0 };
    std::size_t sharedbytes { 0 };
    std::size_t ownbytes { 0 };
    for( auto const &part : Segments ) {
        // the tape of a segment written out to a file is there
        std::error_code ignored;
        auto size { part.file.empty() ? part.Size() : static_cast<std::size_t>( std::filesystem::file_size( std::filesystem::path { part.file }, ignored ) ) };
        if( part.taken != 0 ) {
            // taken over from the cache written before, in its file
            size = part.taken;
        }
        if( part.shared != 0 ) {
            ++shared;
            sharedbytes += size;
        }
        else {
            ownbytes += size;
        }
    }
    return std::format( "{} shared segments of {} bytes, {} of the scenario of {} bytes", shared, sharedbytes, Segments.size() - shared, ownbytes );
}

// the source hash of the logic cache in the file, current as it was just read; 0 when it can't be had
std::uint64_t
logicSource( std::string const &Cachefile ) {

    std::ifstream input( Cachefile, std::ios::binary );
    world_cache::reader cache;
    if( ( false == input.is_open() ) || ( false == cache.open( input ).empty() ) ) { return 0; }
    return cache.header().source_hash;
}

// the engine hash of the cache of the shapes which holds them whole (world.terrain): of the build. the translucency of a shape and the
// clamping of its texture coordinates follow its texture, which the null renderer of the game describes as the others read it
// (null_renderer::Init()), so the cache is the same whichever renderer made it. the word keeps it apart from the blocks of
// gfx.geometry.compact.cache, which go into a file of the same name. with world.terrain.prefabs, of the prefabs too, so that a cache
// made with the switch set otherwise is made anew
std::uint64_t
shapeCacheEngine( std::uint64_t const Logicengine ) {

    auto const engine { world_logic_cache::fnv1a( "textures", scene::shape_blocks::EngineHash( Logicengine ) ) };
    return ( Global.world_terrain_prefabs ? world_logic_cache::fnv1a( "prefabs 1", engine ) : engine );
}

// opens the cache of the shapes of the scenario if it's current. returns: the empty string when it is, the reason why not otherwise
std::string
openShapeCache( std::string const &Scenariofile, bool const Chosentrainsets, std::uint64_t const Engine, std::uint64_t const Source, std::shared_ptr<scene::shape_blocks::Reader> &Reader ) {

    auto reader { std::make_shared<scene::shape_blocks::Reader>() };
    if( auto const reason { reader->Open( FileOnDisk( scene::shape_blocks::FileName( Global.asCurrentSceneryPath, Scenariofile, Chosentrainsets ) ), Engine, Source ) }; false == reason.empty() ) {
        return reason;
    }
    Reader = std::move( reader );
    return {};
}

// the pack files of the heightmap terrain of the scenery, those named after the packs they hold
std::vector<std::string>
heightmapPacks() {

    std::vector<std::string> packs;
    if( false == EditorTerrain.active() ) { return packs; }
    std::error_code error;
    for( std::filesystem::directory_iterator item { EditorTerrain.directory(), error }; ( false == static_cast<bool>( error ) ) && ( item != std::filesystem::directory_iterator {} ); item.increment( error ) ) {
        if( item->path().extension() == ".tch" ) {
            packs.push_back( EditorTerrain.directory() + item->path().filename().string() );
        }
    }
    std::ranges::sort( packs );
    return packs;
}

// the height layer is made with the cache of the shapes: asked for (world.terrain.heights), or to be drawn (gfx.terrain.far)
bool
heightLayerWanted() {
    return Global.world_terrain_heights || Global.gfx_terrain_far;
}

// the heightmap terrain of the scenery, its chunks read from their packs, for the height layer
scene::height_layer::Heightmap
heightLayerTerrain() {

    scene::height_layer::Heightmap terrain;
    auto files { std::make_shared<std::map<heightmap::pack_key, heightmap::pack_file>>() };
    for( auto const &path : heightmapPacks() ) {
        heightmap::pack_file file;
        if( std::string error; false == file.open( path, &error ) ) {
            ErrorLog( "Bad file: " + error, logtype::file );
            continue;
        }
        // the terrain reads a pack only from the file named after it
        auto const key { file.key() };
        if( std::filesystem::path( path ).filename().string() != heightmap::pack_file_name( key ) ) { continue; }
        auto const chunks { file.chunks() };
        terrain.chunks.insert( terrain.chunks.end(), chunks.begin(), chunks.end() );
        files->emplace( key, std::move( file ) );
    }
    terrain.read = [ files ]( heightmap::chunk_key const &Key ) -> std::shared_ptr<heightmap::chunk_data const> {
        auto const file { files->find( heightmap::pack_of( Key ) ) };
        return ( file != files->end() ? file->second.read( Key ) : nullptr );
    };
    for( auto const &layer : EditorTerrain.manifest().layers ) {
        terrain.layers.push_back( layer.material );
    }
    return terrain;
}

// world.terrain: the shapes read while the tape was recorded go to the cache of the shapes. with world.terrain.heights the height layer
// is made of them once that cache is there, before they're let go of
void
storeShapeCache( deserializer_state &Loading, std::uint64_t const Engine, std::uint64_t const Heightsengine ) {

    auto const chosentrainsets { false == Loading.cachesettings.trainset_overrides.empty() };
    auto const filename { scene::shape_blocks::FileName( Global.asCurrentSceneryPath, Loading.scenariofile, chosentrainsets ) };
    // the logic cache recorded replays only with it: for --build-caches the caches weren't built without it
    if( false == Region->StoreShapes( filename, Engine, Loading.logicsource ) ) {
        Loading.cachefailures.emplace_back( std::format( "the cache of the shapes {} wasn't written", filename ) );
        return;
    }
    if( Loading.census.has_value() ) {
        for( auto const &line : scene::prefab_census::SummaryLines( Loading.census->Summarise( 5 ) ) ) {
            WriteLog( line );
        }
    }
    if( auto const reason { openShapeCache( Loading.scenariofile, chosentrainsets, Engine, Loading.logicsource, Loading.shapes ) }; false == reason.empty() ) {
        ErrorLog( std::format( "Bad shape cache: \"{}\" written can't be read: {}", filename, reason ) );
        Loading.cachefailures.emplace_back( std::format( "the cache of the shapes {} written can't be read: {}", filename, reason ) );
        return;
    }
    Loading.cachefiles.emplace_back( filename );
    // and the shared file it stands for (scene/sharedcache.h)
    Loading.cachefiles.emplace_back( Loading.shapes->FileName() );
    if( true == Loading.scratchpad.binary.terrain_heights ) {
        auto const heights { scene::height_layer::FileName( Global.asCurrentSceneryPath, Loading.scenariofile, chosentrainsets ) };
        using enum scene::basic_region::HeightsStored;
        if( auto const stored { Region->StoreHeights( heights, Heightsengine, Loading.logicsource, heightLayerTerrain() ) }; stored == written ) {
            Loading.cachefiles.emplace_back( heights );
            Loading.cachefiles.emplace_back( scene::shared_cache::Resolve( FileOnDisk( heights ), Heightsengine, Loading.logicsource ).file );
        }
        else if( stored == failed ) {
            // the replay goes on without it, but the package would be missing it
            Loading.cachefailures.emplace_back( std::format( "the height layer {} wasn't written", heights ) );
        }
    }
    Region->ReleaseStoredShapes();
}

// world.terrain: the shapes read while the tape was recorded go to the cache of the shapes (storeShapeCache()), and the sections of the
// cache get their shapes from it. without a tape recorded, or a cache of the shapes written and read back, the shapes stay with their
// sections, made as always: those waiting in the spill of the first load (world.streaming) are put back there
void
attachShapeCache( deserializer_state &Loading, std::uint64_t const Engine, std::uint64_t const Heightsengine ) {

    if( ( nullptr == Loading.shapes ) && ( Loading.logicsource != 0 ) ) {
        storeShapeCache( Loading, Engine, Heightsengine );
    }
    Region->RestoreSpilledShapes();
    if( nullptr != Loading.shapes ) {
        Region->AttachStoredShapes( Loading.shapes );
    }
}

// the settings of the load which decide the tokens the scenery gives besides its files, for the hash of its sources
world_logic_cache::load_settings
current_load_settings( bool const Binaryterrain ) {

    world_logic_cache::load_settings settings;
    settings.load_traction = Global.bLoadTraction;
    settings.binary_terrain = Binaryterrain;
    settings.file_binary_terrain = Global.file_binary_terrain;
    settings.planet = Global.world_planet;
    settings.planetPlacement = planetPlacementKey();
    settings.classicTrees = Global.treegenx_classic;
    settings.prepend = Global.prepend_scn;
    std::vector<std::pair<int, std::string>> overrides { Global.trainset_overrides.begin(), Global.trainset_overrides.end() };
    std::ranges::sort( overrides );
    for( auto const &[ line, text ] : overrides ) {
        settings.trainset_overrides += std::format( "{}={};", line, text );
    }
    return settings;
}

// the package of the source of the world format (world/worldsource.h) written as a scenery is recorded into the logic cache
// (world.binary), asked for by --build-caches, the entry of the compiler for the release packages (docs/world-format-eu07.md,
// section 13), or by EU07_WORLD_SOURCE=write, a debugging aid, not a setting for players. the package is read with world.source in
// eu07.ini
bool
world_source_write_asked() {

    if( true == Global.test.build_caches ) { return true; }
    auto const *asked { std::getenv( "EU07_WORLD_SOURCE" ) };
    return asked != nullptr && std::string_view { asked } == "write";
}

// a scenario whose file isn't there, but its stored scenario is (world_source::StoreScenario(), stage E3): it's read from the world
// source alone, whatever world.source says, its maps from the packages whose files aren't there (as with world.binary.standalone). so
// is a starter's copy of such a scenario ($ ahead of its name), written from its text (eu07 -scenario-text)
bool
stored_scenario_only( std::string_view const Scenariofile ) {

    return world_source::StoredOnly( Global.asCurrentSceneryPath, Scenariofile, []( std::string const &Path ) { return FileOnDisk( Path ); } );
}

bool
read_scenery_file( std::string const &Name, std::string &Bytes ) {

    std::ifstream file { FileOnDisk( Name ), std::ios_base::binary };
    if( false == file.is_open() ) { return false; }
    Bytes.assign( std::istreambuf_iterator<char> { file }, std::istreambuf_iterator<char> {} );
    return false == file.bad();
}

// the maps of the scenario are read from their packages where they're current: with world.source, for a stored scenario only, or with
// world.source.read when the scenario includes a file with a package it can read (world_source::IncludesPackages()). not in the editor, nor for a Rainsted
// override, nor where the load is to write the packages anew (EU07_WORLD_SOURCE=write), which a recorded load does. it looks into the
// folder of the packages and the scenario file, so a load asks it once (scene::scratch_data::worldSource)
bool
world_source_load( std::string_view const Scenariofile ) {

    if( true == Global.editor_session || Scenariofile == "$.scn" ) {
        return false;
    }
    if( true == Global.world_source || true == stored_scenario_only( Scenariofile ) ) {
        return true;
    }
    if( false == Global.world_source_read || true == world_source_write_asked() ) {
        return false;
    }
    if( std::error_code error; false == std::filesystem::is_directory( std::filesystem::path { Global.asCurrentSceneryPath + "source" }, error ) ) {
        return false;
    }
    if( std::string text; false == read_scenery_file( std::format( "{}{}", Global.asCurrentSceneryPath, Scenariofile ), text )
     || false == world_source::IncludesPackages( Global.asCurrentSceneryPath, text ) ) {
        return false;
    }
    WriteLog( std::format( "World source: \"{}\" includes maps with packages, read from them (world.source.read): without the logic cache, the binary terrain files, "
                           "world.terrain, world.streaming and world.regions", Scenariofile ) );
    return true;
}

// whether the file is read from its stored file for the first time in the run: a template is read at each of its includes, and on the
// thread of the read-ahead of the text models too
bool
firstStoredRead( std::string const &Name ) {

    static std::mutex mutex;
    static std::set<std::string, std::less<>> read;
    std::scoped_lock const lock { mutex };
    return read.insert( Name ).second;
}

// a file of the scenery that isn't on the disk, from its stored file of the world source (cParser::ReadStoredFiles()); in the editor
// the file of a map only the packages hold first, as the text of its runs (world_source_editor::MapStore); a template whose instance
// record a package read names from the definition of the prefab. Text: the text of a definition of records made of them, which only
// the parser reads; without it the answer and the log are the same
bool
read_stored( std::string const &Name, std::string &Bytes, bool const Text ) {

    auto *maps { dynamic_cast<world_source_editor::MapStore *>( scene::Layers.Store() ) };
    auto const relative { Name.starts_with( Global.asCurrentSceneryPath ) ? Name.substr( Global.asCurrentSceneryPath.size() ) : std::string {} };
    if( maps != nullptr && false == relative.empty() ) {
        if( auto const text { maps->Text( relative ) }; text != nullptr ) {
            Bytes = *text;
            return true;
        }
    }
    // what the file is read from, for the log
    std::string source { "the definition of its prefab" };
    if( world_source_prefab::Definition definition; true == world_source_prefab::ReadNoted( Global.asCurrentSceneryPath, Name, []( std::string const &Path ) { return FileOnDisk( Path ); }, Bytes, &definition, Text ) ) {
        // its instances are made of the definition as records (world/worldsourceprefabrecords.h)
        if( true == Global.world_prefab_records ) {
            if( auto const records { world_source_prefab_records::NoteRead( std::string_view { Name }.substr( Global.asCurrentSceneryPath.size() ), definition ) }; records.has_value() ) {
                WriteLog( std::format( "World source: the instances of \"{}\" are made of the {} records of its definition (world.prefab.records)", Name, *records ) );
            }
        }
    }
    else {
        auto const stored { world_source::StoredFileName( Global.asCurrentSceneryPath, Name ) };
        if( stored.empty() || false == world_source::ReadStoredFile( FileOnDisk( stored ), Bytes ) ) {
            return false;
        }
        source = std::format( "its stored file \"{}\"", stored );
    }
    if( maps != nullptr && false == relative.empty() ) {
        // written as a text by "Export to .scn", from the definition or the stored file as here
        maps->NoteStored( relative );
    }
    if( false == Global.world_binary_standalone && true == firstStoredRead( Name ) && false == stored_scenario_only( Global.SceneryFile ) ) {
        // where the files aren't meant to be gone (not for a stored scenario only), a file deleted by mistake shows in the log
        WriteLog( std::format( "World source: \"{}\" isn't there, read from {}", Name, source ) );
    }
    return true;
}

bool
read_stored_file( std::string const &Name, std::string &Bytes ) {

    return read_stored( Name, Bytes, true );
}

// the answers of stored_file_there() while a scenery loads, by the name of the file
struct stored_checks {
    std::mutex lock;
    bool loading { false };
    std::unordered_map<std::string, bool, transparent_string_hash, std::equal_to<>> answers;
};

stored_checks &
storedChecks() {

    static stored_checks checks;
    return checks;
}

// whether read_stored_file() gives the file (cParser::StoredThere()), as the loader of the records asks it of the template of each
// instance it makes of records: the same answer and the same log, without the text of a definition of records. while a scenery loads
// once for a file, as nothing it reads changes in a load; after the load every time, so that the editor sees a file changed
bool
stored_file_there( std::string const &Name ) {

    auto &checks { storedChecks() };
    {
        std::scoped_lock const lock { checks.lock };
        if( auto const found { checks.answers.find( Name ) }; found != checks.answers.end() ) {
            return found->second;
        }
    }
    std::string bytes;
    auto const there { read_stored( Name, bytes, false ) };
    std::scoped_lock const lock { checks.lock };
    if( false == checks.loading ) {
        return there;
    }
    return checks.answers.try_emplace( Name, there ).first->second;
}

// the answers of stored_file_there() kept from the start of a load (true) to its end (false), none before nor after
void
rememberStoredChecks( bool const Loading ) {

    auto &checks { storedChecks() };
    std::scoped_lock const lock { checks.lock };
    checks.loading = Loading;
    checks.answers.clear();
}

// whether the editor reads the maps whose files are gone from their packages, and the files of the scenery which aren't on the disk
// from their stored files: with world.source and world.binary.standalone, or with world.source.read
bool
editorReadsPackages() {

    return ( true == Global.world_source && true == Global.world_binary_standalone ) || true == Global.world_source_read;
}

// whether a load reads the files of the scenery which aren't on the disk from their stored files (read_stored_file()): with world.source
// and world.binary.standalone, or with world.source.read where its maps are read from their packages (Worldsource, world_source_load()),
// in the editor as editorReadsPackages() says, and for a stored scenario only (stored_scenario_only()) whatever the settings
bool
storedFilesRead( bool const Worldsource, std::string_view const Scenariofile ) {

    return ( true == Global.world_source && true == Global.world_binary_standalone )
        || ( true == Worldsource && ( true == Global.world_binary_standalone || true == Global.world_source_read ) )
        || ( true == Global.editor_session && true == editorReadsPackages() )
        || true == stored_scenario_only( Scenariofile );
}

// whether the file of the scenery (as the parser names it) has a stored file of the world source the parser reads when it isn't on the
// disk (read_stored_file()), in the load of the scenario as storedFilesRead() decides for it
bool
storedFilePresent( std::string const &Name, bool const Worldsource, std::string_view const Scenariofile ) {

    if( false == storedFilesRead( Worldsource, Scenariofile ) ) {
        return false;
    }
    auto const stored { world_source::StoredFileName( Global.asCurrentSceneryPath, Name ) };
    std::error_code error;
    return false == stored.empty() && std::filesystem::is_regular_file( FileOnDisk( stored ), error );
}

// in the editor with the packages the source of the maps (editorReadsPackages(), or a stored scenario only), those of the maps of the
// scenario whose files aren't there are read and saved through their packages, and a stored scenario only through its stored scenario
void
openMapStore( std::string const &Scenariofile ) {

    auto const storedonly { stored_scenario_only( Scenariofile ) };
    if( ( false == editorReadsPackages() && false == storedonly ) || Scenariofile == "$.scn" ) {
        return;
    }
    // of a stored scenario, its text (world_source::StoreScenario())
    std::string scenario;
    if( false == read_scenery_file( Global.asCurrentSceneryPath + Scenariofile, scenario )
     && ( false == storedonly || false == read_stored_file( Global.asCurrentSceneryPath + Scenariofile, scenario ) ) ) {
        return;
    }
    auto maps { std::make_shared<world_source_editor::MapStore>() };
    auto const report { maps->Open( Global.asCurrentSceneryPath, scenario ) };
    // read and saved through its stored scenario; a starter's copy ($) there is read and saved as a file
    if( std::error_code error; true == storedonly && false == std::filesystem::exists( FileOnDisk( Global.asCurrentSceneryPath + Scenariofile ), error ) ) {
        if( auto const failure { maps->OpenScenario( Scenariofile ) }; false == failure.empty() ) {
            ErrorLog( std::format( "Bad world source: {}, the scenario can't be saved", failure ) );
        }
        else {
            WriteLog( std::format( "World source: the editor reads and saves \"{}\" through its stored scenario", Scenariofile ) );
        }
    }
    if( true == maps->Empty() ) {
        return;
    }
    WriteLog( std::format( "World source: the editor reads the maps from the packages: {}", report ) );
    scene::Layers.UseStore( std::move( maps ) );
}

// the templates whose definitions this load made of records alone (version 8), and those nested in a definition, with the templates
// whose definitions include them
struct made_templates {
    std::set<std::string, std::less<>> records;
    std::map<std::string, std::set<std::string, std::less<>>, std::less<>> nested;
};
made_templates &
record_templates() {

    static made_templates made;
    return made;
}

// the definition of the prefab of the template the directive names (world_source_prefab::MakeDefinitions()), made of its file, or of
// what stands for it where it isn't there, and written into the store of the prefabs unless it holds it already (a template the records
// of the packages read name keeps that definition: world_source_prefab::Made()). none if the template can't be read (an error in the
// log), or its instances stay directives (MakeDefinition())
std::optional<std::uint64_t>
make_prefab_definition( std::string const &File ) {

    auto name { File };
    std::ranges::replace( name, '\\', '/' );
    name = Global.asCurrentSceneryPath + name;
    std::string bytes;
    if( false == read_scenery_file( name, bytes ) && false == read_stored_file( name, bytes ) ) {
        ErrorLog( std::format( "Bad world source: the template \"{}\" can't be read, its include directives stay text", File ) );
        return std::nullopt;
    }
    world_source_prefab::Definition definition;
    if( false == world_source_prefab::MakeDefinition( bytes, &world_source_prefab::Made, definition ).empty() ) {
        // its instances stay directives, its text is read: the templates it includes are read from their files
        world_source_prefab::CountTextUses( bytes );
        return std::nullopt;
    }
    // what the template is, for the settings of the picture, where its name tells
    if( auto const category { budget_category::CategoryOf( File ) }; category != budget_category::Category::none ) {
        definition.category = category;
    }
    auto const hash { world_source_prefab::Name( definition ) };
    // its body as records, without the text, where no statement of it stays text (world.prefab.records)
    if( true == Global.world_prefab_records && true == world_source_prefab_records::ToRecords( definition ) ) {
        record_templates().records.insert( world_source_prefab::TextUseName( File ) );
    }
    for( auto const &nested : definition.nested ) {
        record_templates().nested[ world_source_prefab::TextUseName( nested.file ) ].insert( world_source_prefab::TextUseName( File ) );
    }
    auto const packed { world_source_prefab::Pack( definition ) };
    world_source::write_counts counts;
    if( true == packed.empty() ) { return std::nullopt; }
    if( auto const failure { world_source::StorePacked( FileOnDiskToWrite( world_source_prefab::StoreName( Global.asCurrentSceneryPath, hash ) ), packed, counts ) }; false == failure.empty() ) {
        ErrorLog( std::format( "Bad world source: the definition of the prefab of \"{}\": {}", File, failure ) );
        return std::nullopt;
    }
    return hash;
}

// the census of the prefabs the packages written hold (docs/world-format-eu07.md, section 13, "Prefabs in the packages")
void
log_prefab_census( world_source_prefab::Census const &census ) {

    if( census.instances == 0 && census.kept.empty() ) { return; }
    std::size_t sets { 0 };
    for( auto const &[ definition, parameters ] : census.parameterSets ) {
        sets += parameters.size();
    }
    WriteLog( std::format( "World source: the prefabs: {} instance records of {} templates, {} sets of the values of their parameters", census.instances, census.uses.size(), sets ) );
    if( census.numbers + census.texts > 0 ) {
        WriteLog( std::format( "World source: the prefabs: the values of the parameters of the instance records: {} numbers, {} texts", census.numbers, census.texts ) );
    }
    for( auto const &[ reason, count ] : census.kept ) {
        WriteLog( std::format( "World source: the prefabs: {} include directives stay text: {}", count, reason ) );
    }
}

// the census of the prefabs of a later write (the stored files) counted into the one taken before, for the log
void
add_prefab_census( world_source_prefab::Census &into, world_source_prefab::Census const &taken ) {

    into.instances += taken.instances;
    for( auto const &[ reason, count ] : taken.kept ) {
        into.kept[ reason ] += count;
    }
    for( auto const &[ definition, count ] : taken.uses ) {
        into.uses[ definition ] += count;
    }
    for( auto const &[ definition, sets ] : taken.parameterSets ) {
        into.parameterSets[ definition ].insert( sets.begin(), sets.end() );
    }
    into.numbers += taken.numbers;
    into.texts += taken.texts;
}

// the census of the records the packages written hold (or, What, the stored files), and of the statements which stay text, by their
// reasons and kinds: what is still to become records (docs/world-format-eu07.md, section 13, "Records")
void
log_record_census( std::string_view const What, world_source_record::Census const &census ) {

    for( auto const &[ type, count ] : census.records ) {
        WriteLog( std::format( "World source: {}: {} of the type {}", What, count, type ) );
    }
    for( auto const &[ reason, count ] : census.kept ) {
        WriteLog( std::format( "World source: {}: {} statements stay text, {}", What, count, reason ) );
    }
    for( auto const &[ kind, count ] : census.untyped ) {
        WriteLog( std::format( "World source: {}: {} statements of no type of records yet stay text: {}", What, count, kind ) );
    }
    if( census.moved > 0 ) {
        WriteLog( std::format( "World source: {}: {} comments inside their statements moved ahead of them", What, census.moved ) );
    }
    if( census.dropped > 0 ) {
        WriteLog( std::format( "World source: {}: {} words the game reads to no effect left out of their records, written in a comment ahead of them", What, census.dropped ) );
    }
    if( census.replaced > 0 ) {
        WriteLog( std::format( "World source: {}: {} words the game reads as others written in their records as it reads them, with the words in a comment ahead of them", What, census.replaced ) );
    }
    for( auto const &note : census.notes ) {
        WriteLog( std::format( "World source: {}: {}", What, note ) );
    }
}

void
log_record_census( std::string_view const What = "the records" ) {

    log_record_census( What, world_source_record::TakeCensus() );
}

// the census of the definitions of the prefabs made records (world_source_prefab_records::ToRecords()): how many are records, how many
// keep their text, and the records of the templates with what of them stays text
void
log_template_census() {

    auto const census { world_source_prefab_records::TakeTemplateCensus() };
    if( census.definitions.records == 0 && census.definitions.text == 0 ) { return; }
    WriteLog( std::format( "World source: the definitions of the prefabs: {} of records, {} keep the text of their templates, a statement of them staying text", census.definitions.records, census.definitions.text ) );
    log_record_census( "the records of the templates", census.records );
}

// the hash of the settings in force at an include directive which decide the tokens of its files: those of the load, with what the
// scenario changed of them on the way (config)
std::uint64_t
directive_settings( deserializer_state const &Loading ) {

    auto settings { Loading.cachesettings };
    settings.load_traction = Global.bLoadTraction;
    settings.file_binary_terrain = Global.file_binary_terrain;
    settings.planet = Global.world_planet;
    settings.planetPlacement = planetPlacementKey();
    settings.switchTrackbeds = Global.CreateSwitchTrackbeds;
    return world_logic_cache::settings_hash( settings );
}

// asked at each include directive of the scenario file while the tape is recorded: the tape of the shared segment of the cache taken
// over which holds the same include, to be replayed in place of its files, or none, the include being noted then where it opens
std::shared_ptr<parser_tape::reader>
tape_of_include( deserializer_state &Loading, std::string const &File, std::vector<std::string> const &Parameters ) {

    auto const key { world_logic_cache::include_key( File, Parameters, transformations_of( Loading.scratchpad.location ), directive_settings( Loading ), Loading.scratchpad.binary.terrain ) };
    if( Loading.reused.has_value() && Loading.reusefailure.empty() ) {
        auto const &cache { *Loading.reused };
        if( auto const lookup { cache.includes.find( key ) }; lookup != cache.includes.end() ) {
            // the statement whose keyword the include gives is the next one of the table
            Loading.reusedruns.emplace_back( Loading.statements.statements.size(), 0, lookup->second, cache.first[ lookup->second ] );
            return std::make_shared<parser_tape::reader>( cache.segments[ lookup->second ].bytes() );
        }
    }
    Loading.includekeys.insert_or_assign( Loading.recorder.position(), key );
    return nullptr;
}

// counts the statement just read, which began at a token of a tape taken over or not (Reused) with the given number of runs taken
// over, into its run. a statement which ended on the other side of the boundary of a tape taken over, or within another one, has no
// place on a tape, and the tape recorded can't be written
void
count_reused( deserializer_state &Loading, bool const Reused, std::size_t const Runs ) {

    if( Runs == 0 && Loading.reusedruns.empty() && false == Reused ) { return; }
    if( auto const consistent {
            Loading.input.tapeIncluded() == Reused
         && Loading.reusedruns.size() == Runs
         && ( false == Reused || ( Runs > 0 && Loading.reusedruns.back().first + Loading.reusedruns.back().count == Loading.statements.statements.size() ) ) };
        false == consistent ) {
        if( true == Loading.reusefailure.empty() ) {
            Loading.reusefailure = std::format( "statement {} crosses the boundary of an include taken over", Loading.statements.statements.size() );
        }
        return;
    }
    if( true == Reused ) {
        ++Loading.reusedruns.back().count;
    }
}

// the logic caches whose includes a recording of the scenario may take over: its own, out of date, the one of the scenario without the
// trainsets chosen in the launcher, and that of the scenario the launcher wrote this one from ($ put ahead of its name). Noassets: those
// of a test run without the assets (world_logic_cache::load_settings::noAssets)
std::vector<std::string>
reusable_caches( std::string const &Scenariofile, std::string const &Cachefile, bool const Noassets ) {

    std::vector<std::string> caches { Cachefile };
    auto base { Scenariofile };
    auto const name { base.find_last_of( "/\\" ) + 1 };
    base.erase( name, base.find_first_not_of( '$', name ) - name );
    for( auto const &scenario : { Scenariofile, base } ) {
        if( auto const cache { FileOnDisk( world_logic_cache::file_name( Global.asCurrentSceneryPath, scenario, false, Noassets ) ) }; std::ranges::find( caches, cache ) == caches.end() ) {
            caches.push_back( cache );
        }
    }
    return caches;
}

// takes over the includes of the first of the caches which has any as they were, for the recording of the state
void
take_over_includes( deserializer_state &Loading, std::vector<std::string> const &Caches, std::uint64_t const Engine ) {

    for( auto const &cache : Caches ) {
        if( std::error_code error; false == std::filesystem::exists( std::filesystem::path { cache }, error ) ) { continue; }
        world_logic_cache::reusable_cache reusable;
        if( auto const reason { world_logic_cache::read_reusable( cache, cache_folder( cache ), Engine, Loading.cachesettings, reusable ) }; false == reason.empty() ) {
            WriteLog( std::format( "Logic cache: the includes of \"{}\" not taken over ({})", cache, reason ) );
            continue;
        }
        WriteLog( std::format( "Logic cache: the includes of \"{}\" held by its {} shared segments stand in for those of the scenario which are the same, only the rest is read and recorded", cache, reusable.includes.size() ) );
        Loading.reused = std::move( reusable );
        Loading.reusefile = cache;
        return;
    }
}

// why no package is made of the load: a package holds every statement of its map, as a load with world.source reads it whatever its
// settings (world_source::MapSettings()), so none is made of a tape which misses some. the empty string if they can be
std::string
world_source_unwritten( deserializer_state const &Loading ) {

    if( false == Loading.cachesettings.load_traction ) {
        return "World source not written: the traction isn't loaded (loadtraction no), and the packages hold it";
    }
    if( ( Global.file_binary_terrain_skipped > 0 ) || ( true == Global.test.skip_assets() ) ) {
        return "World source not written: includes of terrain were left out (a binary terrain file, test.noassets), and the packages hold them";
    }
    return {};
}

name_set streamed_models( deserializer_state const &Loading );

// the names of the logic of the load recorded, for the index of the scenario: what the tables of the simulation hold under each name, one
// entry a name, for the item the table finds by it (the later of a repeated one, basic_table::insert()), with the region of the statement
// that made that item. an event whose name more than one statement gives is of the whole package (place_events()); the model instances
// which went into the surroundings (unreferred_models()) are left out
std::vector<scenario_index::Name>
logic_names( deserializer_state const &Loading ) {

    using scenario_index::NameKind;
    std::vector<scenario_index::Name> names;
    // Found: whether the table finds the item by its name
    auto const add = [ &names, &Loading ]( NameKind const Kind, std::string const &Name, void const *Node, bool const Found ) {
        if( false == Name.empty() && Found ) {
            names.emplace_back( Kind, Name, region_made_in( Loading, Node ) );
        } };
    for( auto const *path : simulation::Paths.sequence() ) {
        add( NameKind::track, path->name(), static_cast<scene::basic_node const *>( path ), simulation::Paths.find( path->name() ) == path );
    }
    for( auto const *span : simulation::Traction.sequence() ) {
        add( NameKind::traction, span->name(), static_cast<scene::basic_node const *>( span ), simulation::Traction.find( span->name() ) == span );
    }
    for( auto const *cell : simulation::Memory.sequence() ) {
        add( NameKind::memoryCell, cell->name(), static_cast<scene::basic_node const *>( cell ), simulation::Memory.find( cell->name() ) == cell );
    }
    for( auto const *instance : simulation::Instances.sequence() ) {
        if( auto const lookup { Loading.nodestatements.find( static_cast<scene::basic_node const *>( instance ) ) };
            lookup != Loading.nodestatements.end() && lookup->second < Loading.surroundings.size()
         && Loading.surroundings[ lookup->second ].part == world_source::surroundings_part::instance ) {
            continue;
        }
        add( NameKind::model, instance->name(), static_cast<scene::basic_node const *>( instance ), simulation::Instances.find( instance->name() ) == instance );
    }
    auto const streamed { streamed_models( Loading ) };
    for( auto &name : names ) {
        name.streamed = ( name.kind == NameKind::model && streamed.contains( name.name ) );
    }
    for( auto const *sound : simulation::Sounds.sequence() ) {
        add( NameKind::sound, sound->name(), sound, simulation::Sounds.find( sound->name() ) == sound );
    }
    for( auto const *launcher : simulation::Events.launchers() ) {
        add( NameKind::launcher, launcher->name(), static_cast<scene::basic_node const *>( launcher ), simulation::Events.FindEventlauncher( launcher->name() ) == launcher );
    }
    for( auto const &[ name, statement ] : Loading.eventstatements ) {
        names.emplace_back( NameKind::event, name, statement == std::string::npos ? 0 : world_logic_cache::region_of_statement( Loading.statements, statement ) );
    }
    std::ranges::sort( names, []( scenario_index::Name const &Left, scenario_index::Name const &Right ) {
        return std::tie( Left.kind, Left.name ) < std::tie( Right.kind, Right.name ); } );
    return names;
}

// writes the index of the scenario for the starters beside the packages of its maps (world/scenarioindex.h): its trainsets, those of the
// files it includes with trainsets, and the files the packages hold. none of a scenario the launcher wrote ($ ahead of its name), which no
// starter lists. a file the scenario includes is read from its stored file where it isn't there, and keeps its trainsets from the index
// before where it has none.
// Stored: the files it reads from their stored files, if they're all known
void
writeScenarioIndex( deserializer_state const &Loading, std::vector<world_source::package> const &Packages, std::optional<std::vector<std::string>> Stored ) {

    auto const &scenario { Loading.scenariofile };
    if( auto const name { scenario.find_last_of( "/\\" ) + 1 }; name >= scenario.size() || scenario[ name ] == '$' ) { return; }
    std::vector<std::string> held;
    for( auto const &package : Packages ) {
        for( auto const &file : package.files ) {
            if( file.starts_with( Global.asCurrentSceneryPath ) ) { held.push_back( file.substr( Global.asCurrentSceneryPath.size() ) ); }
        }
    }
    auto const file { FileOnDiskToWrite( scenario_index::FileName( Global.asCurrentSceneryPath, scenario ) ) };
    scenario_index::Index earlier;
    auto const hasearlier { scenario_index::Read( file, earlier ).empty() };
    auto const reader { scenario_index::SceneryFiles( Global.asCurrentSceneryPath, []( std::string const &Path ) { return FileOnDisk( Path ); } ) };
    scenario_index::Index index;
    if( auto const failure { scenario_index::Make( scenario, reader, std::move( held ), hasearlier ? &earlier : nullptr, index ) }; false == failure.empty() ) {
        ErrorLog( std::format( R"(Bad world source: the index of "{}" couldn't be made: {})", scenario, failure ) );
        return;
    }
    index.stored = std::move( Stored );
    index.names = logic_names( Loading );
    if( auto const failure { scenario_index::Write( file, index ) }; false == failure.empty() ) {
        ErrorLog( std::format( "Bad world source: the index of the scenario: {}", failure ) );
        return;
    }
    WriteLog( std::format( R"(World source: the index of the scenario written: "{}", {} trainsets, {} names of the logic)", file, index.trainsets.size(), index.names.size() ) );
    // beside it, the reach of the cells of the catenary, for a load which streams the surroundings (world/tractionreach.h): those of the
    // plane, as the planet's come from a pass of their own (writePlanetReach())
    if( false == planetPlacementKey().empty() ) {
        WriteLog( "World source: the reach of the cells of the catenary on the plane isn't written, the scenery is loaded on the planet (world.planet)" );
        return;
    }
    std::filesystem::path const reachfile { FileOnDiskToWrite( traction_reach::FileName( Global.asCurrentSceneryPath, scenario ) ) };
    if( auto const failure { traction_reach::Write( reachfile, Loading.scratchpad.tractionreach ) }; false == failure.empty() ) {
        ErrorLog( std::format( "Bad world source: the reach of the cells of the catenary: {}", failure ) );
        return;
    }
    WriteLog( std::format( R"(World source: the reach of the cells of the catenary written: "{}", {} cells)", reachfile.string(), Loading.scratchpad.tractionreach.size() ) );
}

// the pass of --build-caches for the planet (--world-reach-only): the reach of the cells of the catenary as the planet has them, with every
// model and shape in them, written with the placement they were made at
void
writePlanetReach( deserializer_state &Loading ) {

    std::filesystem::path const file { FileOnDiskToWrite( traction_reach::FileName( Global.asCurrentSceneryPath, Loading.scenariofile, true ) ) };
    auto const &reach { Loading.scratchpad.tractionreach };
    if( auto const failure { traction_reach::Write( file, reach, planetPlacementKey() ) }; false == failure.empty() ) {
        Loading.cachefailures.push_back( failure );
        return;
    }
    Loading.cachefiles.push_back( file.string() );
    WriteLog( std::format( R"(World source: the reach of the cells of the catenary on the planet written: "{}", {} cells)", file.string(), reach.size() ) );
}

// a load which streams the surroundings: the cells of the catenary made to reach as far as the load of the text had them, from the file
// its packages were made with. without it, or with a file which can't be read, the catenary is joined by what the cells hold now. on the
// planet the file of the planet; packages made without it have only that of the plane, whose cells are mostly of no cell there
void
raise_traction_reach() {

    auto file { traction_reach::FileName( Global.asCurrentSceneryPath, Global.SceneryFile, true ) };
    auto placement { planetPlacementKey() };
    if( placement.empty() || FileCased( file ).empty() ) {
        file = traction_reach::FileName( Global.asCurrentSceneryPath, Global.SceneryFile );
        placement.clear();
    }
    std::vector<traction_reach::Cell> reach;
    if( auto const failure { traction_reach::Read( FileOnDisk( file ), reach, placement ) }; false == failure.empty() ) {
        WriteLog( std::format( "World tiles: the reach of the cells of the catenary isn't there ({}): the catenary is joined as the models made so far let it, maybe otherwise than from the text", failure ) );
        return;
    }
    if( auto const refused { simulation::Region->RaiseCellReach( reach ) }; refused != 0 ) {
        // an edit since the packages were made (the editor, eu07-package) moves the catenary without making the file anew
        WriteLog( std::format( R"(World tiles: {} of the {} cells in "{}" are of no cell of the catenary here, they're left out: the catenary may be joined otherwise than from the text)", refused, reach.size(), file ) );
    }
}

// the files which go into their stored files with world.binary.standalone: those the packages and the scenario read as files (the
// templates, the text terrain files, those of the runs which got no package) and the files of the catenary, as the tape names them,
// each once
std::vector<std::string>
storedSources( std::vector<std::string> files ) {

    for( auto const &catenary : catenary_scene_files() ) {
        files.push_back( Global.asCurrentSceneryPath + catenary );
    }
    std::ranges::sort( files );
    auto const repeated { std::ranges::unique( files ) };
    files.erase( repeated.begin(), repeated.end() );
    return files;
}

// the files of the scenery the scenario reads from their stored files, as the index lists them (scenario_index::Index::stored): those of
// the sources (storedSources()) and the files of the packages, as those of a package taken over aren't read again
// (split_result::readAsFiles) and its header lists them
std::vector<std::string>
storedListing( std::vector<std::string> const &Sources, std::vector<world_source::package> const &Packages ) {

    auto files { Sources };
    for( auto const &package : Packages ) {
        files.insert( files.end(), package.files.begin(), package.files.end() );
    }
    std::vector<std::string> listed;
    for( auto const &file : files ) {
        if( false == world_source::StoredFileName( Global.asCurrentSceneryPath, file ).empty() ) {
            listed.push_back( file.substr( Global.asCurrentSceneryPath.size() ) );
        }
    }
    std::ranges::sort( listed );
    auto const repeated { std::ranges::unique( listed ) };
    listed.erase( repeated.begin(), repeated.end() );
    return listed;
}

// the profiles of the rails read from their texts go into their files of the binary form (world/RailProfileFile.h), so that the tracks
// get them where the texts aren't there
void
writeRailProfiles() {

    world_source::write_counts counts;
    for( auto const &[ name, points ] : rail_profile::Noted() ) {
        auto const path { rail_profile::StoredName( Global.asCurrentSceneryPath, name ) };
        if( auto const failure { world_source::StorePacked( FileOnDiskToWrite( path ), rail_profile::Pack( points ), counts ) }; false == failure.empty() ) {
            ErrorLog( std::format( "Bad world source: {}", failure ) );
        }
    }
    WriteLog( std::format( "World source: the profiles of the rails stored: {} written, {} as they were", counts.written, counts.kept ) );
}

// the templates of records alone leave the files (Files: named as the tape names them, or relative to the folder of the sceneries):
// the definition is the whole of each, and the parser reads its text from it (read_stored_file()). not one which an include directive
// staying text names, nor where one names a template the census can't tell, nor one read by a package taken over, whose directives
// this load didn't see; nor one nested in a definition where a template including it stays, whose text reads its directive as text
// (reading a definition notes those nested in it). Their stored files go with -prune-stored-files, as no index lists them
std::size_t
dropRecordTemplates( std::vector<std::string> &Files, world_source_prefab::Census const &Census, std::vector<world_source::package> const &Packages ) {

    auto const &made { record_templates() };
    if( true == Census.unnamedTextUse || true == made.records.empty() ) { return 0; }
    auto const relative = []( std::string_view const File ) {
        return world_source_prefab::TextUseName( File.starts_with( Global.asCurrentSceneryPath ) ? File.substr( Global.asCurrentSceneryPath.size() ) : File );
    };
    std::set<std::string, std::less<>> kept;
    for( auto const &package : Packages ) {
        if( false == package.taken ) { continue; }
        for( auto const &file : package.files ) {
            kept.insert( relative( file ) );
        }
    }
    std::set<std::string, std::less<>> leaving;
    std::ranges::copy_if( made.records, std::inserter( leaving, leaving.end() ), [ &Census, &kept ]( std::string const &Name ) {
        return false == Census.textUses.contains( Name ) && false == kept.contains( Name ); } );
    // a nested one stays with any template including it that stays, until none more does
    auto const staysNested { [ &made, &leaving ]( std::string const &Name ) {
        auto const found { made.nested.find( Name ) };
        return found != made.nested.end() && std::ranges::any_of( found->second, [ &leaving ]( std::string const &Outer ) { return false == leaving.contains( Outer ); } ); } };
    while( std::erase_if( leaving, staysNested ) > 0 ) {
        // the condition takes them out
    }
    return std::erase_if( Files, [ &leaving, &relative ]( std::string const &File ) { return leaving.contains( relative( File ) ); } );
}

// the templates the stored files name in their include directives, which stay text there, into the text uses of the census; not those
// of the templates of records alone, which go if nothing else reads them, and whose directives the definitions hold (dropRecordTemplates())
void
countStoredTextUses( std::vector<std::string> const &Files, world_source_prefab::Census &Census ) {

    auto const &made { record_templates() };
    for( auto const &file : Files ) {
        if( auto const name { file.starts_with( Global.asCurrentSceneryPath ) ? file.substr( Global.asCurrentSceneryPath.size() ) : file };
            true == made.records.contains( world_source_prefab::TextUseName( name ) ) ) { continue; }
        if( std::string bytes; true == read_scenery_file( file, bytes ) ) {
            world_source_prefab::CountTextUses( bytes, Census );
        }
    }
}

// the files of the sources (storedSources()) go into their stored files, so that the scenery loads with none of its files but the
// scenario file; each with its statements as records, where the writes make them (the files of the maps, the templates, the catenary
// and the terrain files alike). a file that isn't there keeps the stored file it has
void
writeStoredFiles( std::vector<std::string> const &files ) {

    world_source::write_counts counts;
    std::size_t absent { 0 };
    auto const records { world_source_record::Making() ? world_source::StoredRecords::made : world_source::StoredRecords::none };
    for( auto const &file : files ) {
        auto const stored { world_source::StoredFileName( Global.asCurrentSceneryPath, file ) };
        if( true == stored.empty() ) { continue; }
        std::string bytes;
        if( false == read_scenery_file( file, bytes ) ) {
            ++absent;
            continue;
        }
        auto const name { file.substr( Global.asCurrentSceneryPath.size() ) };
        if( auto const failure { world_source::StoreFile( FileOnDiskToWrite( stored ), name, bytes, counts, records ) }; false == failure.empty() ) {
            ErrorLog( std::format( "Bad world source: {}", failure ) );
        }
    }
    WriteLog( std::format( "World source: the files read as files stored: {} written, {} as they were, {} not there, their stored files kept", counts.written, counts.kept, absent ) );
}

// the scenario file into its stored scenario (world_source::StoreScenario()), the runs of the packages written by their names, so that
// the scenario loads with its file gone too (stage E3). not a starter's copy ($), which is made anew for each start
void
writeStoredScenario( deserializer_state const &Loading, std::vector<world_source::package> const &Packages ) {

    auto const &scenario { Loading.scenariofile };
    if( auto const name { scenario.find_last_of( "/\\" ) + 1 }; name >= scenario.size() || scenario[ name ] == '$' ) { return; }
    auto const file { Global.asCurrentSceneryPath + scenario };
    std::string bytes;
    if( false == read_scenery_file( file, bytes ) ) {
        ErrorLog( std::format( R"(Bad world source: the scenario "{}" can't be stored, it can't be read)", file ) );
        return;
    }
    std::vector<world_source::stored_run> runs;
    for( auto const &package : Packages ) {
        auto const folder { world_source::PackageFolder( Global.asCurrentSceneryPath, package ) };
        if( world_source::package header; false == folder.empty() && true == world_source::read_header( FileOnDiskToWrite( folder ), header ) ) {
            runs.emplace_back( folder.substr( Global.asCurrentSceneryPath.size() ), header.stands_for );
        }
    }
    auto const stored { world_source::StoredFileName( Global.asCurrentSceneryPath, file ) };
    world_source::write_counts counts;
    if( auto const failure { world_source::StoreScenario( FileOnDiskToWrite( stored ), scenario, bytes, runs, counts, world_source_record::Making() ? world_source::StoredRecords::made : world_source::StoredRecords::none ) }; false == failure.empty() ) {
        ErrorLog( std::format( "Bad world source: {}", failure ) );
        return;
    }
    WriteLog( std::format( R"(World source: the scenario stored: "{}", the runs of {} packages by their names, {})", stored, runs.size(), counts.written > 0 ? "written" : "as it was" ) );
}

// what the Lua scripts of the scenario may name a node by: the files it runs and the others of their folders, which these may load.
// false if one of the files can't be read
bool
read_script_names( std::vector<std::string> const &Files, unreferred_names::ScriptNames &Names ) {

    std::set<std::filesystem::path> files;
    for( auto const &file : Files ) {
        std::filesystem::path const path { FileOnDisk( Global.asCurrentSceneryPath + file ) };
        files.insert( path );
        std::error_code error;
        std::filesystem::recursive_directory_iterator entry { path.parent_path(), error };
        for( ; false == static_cast<bool>( error ) && entry != std::filesystem::recursive_directory_iterator {}; entry.increment( error ) ) {
            if( entry->is_regular_file() && ToLower( entry->path().extension().string() ) == ".lua" ) {
                files.insert( entry->path() );
            }
        }
    }
    for( auto const &path : files ) {
        std::ifstream file { path, std::ios_base::binary };
        if( false == file.is_open() ) {
            return false;
        }
        Names.Add( ToLower( std::string { std::istreambuf_iterator<char> { file }, std::istreambuf_iterator<char> {} } ) );
    }
    return true;
}

// the names the scenario may refer to a model instance by, besides those of the logic (referred_names()): the turntables, whose tracks
// bind the model of their name, the supports of the suspensions of the catenary, the models the signals light, and the texts of the
// memory cells, which a script or a vehicle may read a name from
void
add_model_referrers( name_set &Referred ) {

    for( auto const *track : simulation::Paths.sequence() ) {
        if( track->eType == tt_Table ) {
            Referred.insert( track->name() );
        }
    }
    for( std::size_t index = 0; index < catenary_scene_size(); ++index ) {
        if( auto const *suspension { catenary_scene_get( index ) }; suspension != nullptr ) {
            Referred.insert( suspension->support );
        }
    }
    // in lower case, as the names of the models are
    for( auto const *cell : simulation::Memory.sequence() ) {
        Referred.insert( ToLower( cell->Text() ) );
    }
    for( auto &model : simulation::Signals().Models() ) {
        Referred.insert( std::move( model ) );
    }
}

// whether a file the load depends on can hold a word of the scenery: not a model, nor the terrain, nor one that isn't there (an
// include not found, the forms of a model besides the one it's made of)
bool
scenery_text_file( std::string const &Name ) {

    auto const extension { ToLower( std::filesystem::path { Name }.extension().string() ) };
    if( constexpr std::array skipped { ".t3d", ".e3d", ".ng3d", ".sbt", ".txtf", ".tch", ".yaml" };
        std::ranges::find( skipped, extension ) != skipped.end() ) {
        return false;
    }
    std::error_code error;
    return std::filesystem::is_regular_file( FileOnDisk( Name ), error );
}

// the model instances which would be of the surroundings but for their name go there when nothing refers to the name: nothing of the
// logic (referred_names(), add_model_referrers()), no other word of the text files of the scenario but that of their own statement, and no
// Lua script, by the whole name or by a literal it may be built of. a repeated name, or one the files don't hold as it is (made of the
// parameters of a template), stays with the logic. the name stays in the statement. returns: how many went there
std::size_t
unreferred_models( deserializer_state &Loading, std::vector<std::string> const &Files ) {

    if( Loading.namedmodels.empty() ) {
        return 0;
    }
    auto referred { referred_names() };
    add_model_referrers( referred );
    for( auto const &repeated : Loading.repeatednames ) {
        referred.insert( repeated.name );
    }
    std::unordered_map<std::string_view, std::size_t> counts;
    for( auto const &model : Loading.namedmodels ) {
        if( false == referred.contains( model.name ) ) {
            counts.try_emplace( model.name, 0 );
        }
    }
    std::string bytes;
    for( auto const &file : Files ) {
        if( false == scenery_text_file( file ) ) {
            continue;
        }
        if( false == read_scenery_file( file, bytes ) ) {
            // what can't be read may refer to any of them
            return 0;
        }
        unreferred_names::CountWords( bytes, counts );
    }
    unreferred_names::ScriptNames lua;
    if( false == read_script_names( Loading.luafiles, lua ) ) {
        return 0;
    }
    std::size_t placed { 0 };
    for( auto const &model : Loading.namedmodels ) {
        if( auto const found { counts.find( model.name ) };
            found == counts.end() || found->second != 1 || lua.Name( model.name ) || model.statement >= Loading.surroundings.size() ) {
            continue;
        }
        Loading.surroundings[ model.statement ] = { world_source::surroundings_part::instance, model.tile };
        ++placed;
    }
    return placed;
}

// whether the event only sets what a model the streaming makes later keeps while it isn't made (simulation/keptmodels.h): its lights,
// whether it's visible, a skin, a part turned or moved
bool
sets_kept_state( basic_event const &Event ) {

    if( auto const *animation { dynamic_cast<animation_event const *>( &Event ) }; animation != nullptr ) {
        return animation->MovesParts();
    }
    return dynamic_cast<lights_event const *>( &Event ) != nullptr
        || dynamic_cast<visible_event const *>( &Event ) != nullptr
        || dynamic_cast<texture_event const *>( &Event ) != nullptr;
}

// the models the event of the name may be of, set off by the end of an animation of their part (<model>.<part>:done)
void
add_done_model( std::string_view const Event, name_set &Others ) {

    if( false == Event.ends_with( ":done" ) ) { return; }
    for( auto dot { Event.find( '.' ) }; dot != std::string_view::npos; dot = Event.find( '.', dot + 1 ) ) {
        Others.emplace( Event.substr( 0, dot ) );
    }
}

// the names of the models of the logic the streaming may make later (scenario_index::Name::streamed): those the events which set
// only what is kept of a model refer to, and nothing else does. not those another event, a node, a turntable, a support of the catenary,
// the text of a memory cell or a Lua script may name, nor a repeated name, nor one with an animated part whose end sets off an event
// (<name>.<part>:done). none when a Lua script can't be read
name_set
streamed_models( deserializer_state const &Loading ) {

    name_set acted;
    auto others { node_referred_names() };
    add_model_referrers( others );
    for( auto const &repeated : Loading.repeatednames ) {
        others.insert( repeated.name );
    }
    for( auto const *event : simulation::Events.sequence() ) {
        basic_event::references references;
        event->collect_references( references );
        auto &names { sets_kept_state( *event ) ? acted : others };
        names.insert( references.names.begin(), references.names.end() );
    }
    for( auto const &name : Loading.eventstatements | std::views::keys ) {
        add_done_model( name, others );
    }
    unreferred_names::ScriptNames lua;
    if( false == read_script_names( Loading.luafiles, lua ) ) {
        return {};
    }
    std::erase_if( acted, [ &others, &lua ]( std::string const &Name ) { return others.contains( Name ) || lua.Name( Name ); } );
    return acted;
}

// of the models a load left to the streaming, those the scenery read refers to by more than the index of the scenario knew when it was
// made (streamed_models()): a package, a definition or a script was edited since. Luafiles: the scripts the load ran. all of them when
// one of these can't be read. in the order of their names
std::vector<std::string>
referred_streamed_models( world_load::LeftModels const &Left, std::vector<std::string> const &Luafiles ) {

    auto others { node_referred_names() };
    add_model_referrers( others );
    std::vector<std::string> names;
    for( auto const *event : simulation::Events.sequence() ) {
        add_done_model( event->name(), others );
        if( false == sets_kept_state( *event ) ) {
            // as written: the events have looked for nothing yet
            event->collect_names( names );
        }
    }
    others.insert( std::make_move_iterator( names.begin() ), std::make_move_iterator( names.end() ) );
    unreferred_names::ScriptNames lua;
    auto const read { read_script_names( Luafiles, lua ) };
    std::vector<std::string> referred;
    std::ranges::copy_if( Left.names, std::back_inserter( referred ), [ &Left, &others, &lua, read ]( std::string const &Name ) {
        return false == read || Left.repeated.contains( Name ) || others.contains( Name ) || lua.Name( Name )
            || simulation::Instances.find( Name ) != nullptr; } );
    return referred;
}

// whether the event finds the target of the name as it's prepared (init())
bool
finds_target( basic_event const &Event, std::string const &Name ) {

    if( Name.empty() || Name == "none" || kept_models::Expected( Name ) || simulation::Instances.find( Name ) != nullptr ) { return true; }
    if( dynamic_cast<visible_event const *>( &Event ) != nullptr ) {
        return simulation::Paths.find( Name ) != nullptr || simulation::Traction.find( Name ) != nullptr;
    }
    // the cell its data comes from
    return dynamic_cast<texture_event const *>( &Event ) != nullptr && simulation::Memory.find( Name ) != nullptr;
}

// the turntables with no model, but for those the index of the scenario knew: a model of their name would be of the logic. they are the
// derailers, which have none
void
add_new_turntables( std::string const &Scenariofile, name_set &Names ) {

    name_set tables;
    for( auto const *track : simulation::Paths.sequence() ) {
        if( track->eType == tt_Table && false == track->name().empty() && simulation::Instances.find( track->name() ) == nullptr ) {
            tables.insert( track->name() );
        }
    }
    if( tables.empty() ) { return; }
    if( scenario_index::Index index; scenario_index::Read( scenario_index::FileName( Global.asCurrentSceneryPath, Scenariofile ), index ).empty() ) {
        for( auto const &name : index.names ) {
            if( name.kind == scenario_index::NameKind::track ) { tables.erase( name.name ); }
        }
    }
    Names.merge( tables );
}

// the models the scenery refers to by names no instance has: of the events, the signals, the supports of the catenary, the turntables
// and the scripts (Lua)
name_set
missing_models( std::string const &Scenariofile, unreferred_names::ScriptNames const &Scripts ) {

    name_set missing;
    for( auto const *event : simulation::Events.sequence() ) {
        if( false == sets_kept_state( *event ) && dynamic_cast<animation_event const *>( event ) == nullptr ) { continue; }
        std::vector<std::string> names;
        event->collect_names( names );
        std::ranges::copy_if( names, std::inserter( missing, missing.end() ), [ event ]( std::string const &Name ) { return false == finds_target( *event, Name ); } );
    }
    name_set others;
    for( auto &model : simulation::Signals().Models() ) {
        others.insert( std::move( model ) );
    }
    for( std::size_t index = 0; index < catenary_scene_size(); ++index ) {
        if( auto const *suspension { catenary_scene_get( index ) }; suspension != nullptr ) {
            others.insert( suspension->support );
        }
    }
    others.insert( Scripts.SkinnedModels().begin(), Scripts.SkinnedModels().end() );
    std::erase_if( others, []( std::string const &Name ) { return Name.empty() || kept_models::Expected( Name ) || simulation::Instances.find( Name ) != nullptr; } );
    missing.merge( others );
    add_new_turntables( Scenariofile, missing );
    return missing;
}

// writes a package of the maps of the scenario, or takes over the one written before; the folder written and the failures go to the state
void
write_package( deserializer_state &Loading, world_source::package &Package, world_logic_cache::load_settings const &Settings ) {

    if( true == Package.taken ) {
        auto const folder { world_source::PackageFolder( Global.asCurrentSceneryPath, Package ) };
        WriteLog( std::format( R"(World source: "{}" taken over from the package written before, as it was, {} files)", folder, Package.files.size() ) );
        Loading.cachefiles.emplace_back( folder );
        return;
    }
    for( auto const &catenary : Package.catenaries ) {
        if( auto const name { Global.asCurrentSceneryPath + catenary }; std::ranges::find( Package.files, name ) == Package.files.end() ) {
            Package.files.push_back( name );
        }
    }
    Package.stamps = world_logic_cache::stamp_files( Package.files );
    Package.source = world_logic_cache::source_hash( Package.files, Package.stamps, Settings );
    auto const folder { world_source::PackageFolder( Global.asCurrentSceneryPath, Package ) };
    if( true == folder.empty() ) {
        WriteLog( "World source: no package for the includes of " + Package.file + ", which is outside the folder of the sceneries" );
        return;
    }
    world_source::package existing;
    auto const before { world_source::read_header( FileOnDiskToWrite( folder ), existing ) };
    if( true == Global.world_binary_standalone && true == before && true == world_source::Standalone( existing ) ) {
        // the package is the source of its map (stage E3), and a load without the files of the map can't make it anew
        WriteLog( std::format( R"(World source: "{}" is the source of its map, whose files aren't there; it isn't made anew)", folder ) );
        return;
    }
    // in the binary form where the package is to stand for its map with the files of the map gone (stage E3), in the text one otherwise
    // the model of its tracks, which only the editor makes, stays with it, and only the binary form holds one
    if( true == before ) { Package.model = std::move( existing.model ); }
    Package.binary = Global.world_binary_standalone || false == Package.model.empty();
    world_source::write_counts written;
    if( auto const failure { world_source::write( FileOnDiskToWrite( folder ), Package, &written ) }; false == failure.empty() ) {
        ErrorLog( std::format( R"(Bad world source: "{}" couldn't be written: {})", folder, failure ) );
        Loading.cachefailures.emplace_back( std::format( "{} couldn't be written: {}", folder, failure ) );
        return;
    }
    // the key of its run, which the next compile of the editor takes it over by, apart from the package
    if( Package.key != 0 && false == world_source::WriteKey( FileOnDiskToWrite( world_source::KeyFile( Global.asCurrentSceneryPath, folder ) ), Package ) ) {
        WriteLog( std::format( R"(World source: the key of "{}" couldn't be kept; the editor's next compile makes it anew)", folder ) );
    }
    std::set<std::uint64_t> tiles;
    for( auto const &run : Package.runs ) {
        if( true == run.surroundings ) { tiles.insert( run.region ); }
    }
    WriteLog( std::format( R"(World source written: "{}", {} runs from {} files; the surroundings in {} tiles; its files: {} written, {} as they were, {} removed)", folder, Package.runs.size(), Package.files.size(), tiles.size(), written.written, written.kept, written.removed ) );
    Loading.cachefiles.emplace_back( folder );
}

// writes the packages of the maps of the scenario recorded on the tape; the folders written and the failures go to the state. Includes:
// where the outermost parser opened its includes on the tape; Engine: the hash of the build, which the packages written before have to
// be made by to be taken over
void
write_world_source( deserializer_state &Loading, std::string_view const Tape, std::vector<std::string> const &Files, std::vector<std::size_t> const &Includes, std::uint64_t const Engine ) {

    if( auto const unwritten { world_source_unwritten( Loading ) }; false == unwritten.empty() ) {
        WriteLog( unwritten );
        return;
    }
    if( false == Loading.namedmodels.empty() ) {
        auto const placed { unreferred_models( Loading, Files ) };
        WriteLog( std::format( "World source: {} of {} named model instances which nothing refers to go into the surroundings", placed, Loading.namedmodels.size() ) );
    }
    auto const settings { world_source::MapSettings() };
    // the tables of a scenery of millions of statements grew by doubling: the room they don't use goes ahead of the packages made
    Loading.statements.statements.shrink_to_fit();
    Loading.surroundings.shrink_to_fit();
    // every package gets the key of its run; in the editor's compile (reuse_asked()) the packages written before whose runs are as
    // they were are taken over, rather than made again
    world_source::earlier_packages earlier;
    earlier.engine = Engine;
    earlier.includes = Includes;
    if( true == reuse_asked() ) {
        // of the form the packages are written in: one of the other form is made anew in this one
        earlier.read = [ &settings ]( std::string const &File ) {
            auto found { world_source::EarlierPackages( Global.asCurrentSceneryPath, File, settings ) };
            std::erase_if( found, []( world_source::package const &Package ) { return Package.binary != Global.world_binary_standalone; } );
            return found;
        };
    }
    world_source::split_result result;
    static_cast<void>( world_source_prefab::TakeCensus() );
    static_cast<void>( world_source_record::TakeCensus() );
    if( auto const failure { world_source::split( Tape, Files, Loading.statements, read_scenery_file, result, Loading.surroundings, &earlier ) }; false == failure.empty() ) {
        ErrorLog( std::format( R"(Bad world source: the maps of "{}" couldn't be split: {})", Loading.scenariofile, failure ) );
        Loading.cachefailures.emplace_back( "the maps couldn't be split into packages: " + failure );
        return;
    }
    std::map<std::string, std::size_t, std::less<>> reasons;
    for( auto const &[ file, reason ] : result.skipped ) {
        ++reasons[ reason ];
    }
    for( auto const &[ reason, count ] : reasons ) {
        WriteLog( std::format( "World source: {} runs of includes of the scenario got no package: {}", count, reason ) );
    }
    for( auto &package : result.packages ) {
        write_package( Loading, package, settings );
    }
    std::vector<std::string> stored;
    std::optional<std::vector<std::string>> listed;
    // the stored scenario ahead of the stored files: its include directives of templates become instance records, whose definitions
    // this makes, so that those templates leave the stored files as the others do. its records are counted with the packages' at the end
    std::optional<world_source_record::Census> scenarioRecords;
    if( true == Global.world_binary_standalone ) {
        auto const packages { world_source_record::TakeCensus() };
        writeStoredScenario( Loading, result.packages );
        scenarioRecords = world_source_record::TakeCensus();
        world_source_record::AddToCensus( packages );
    }
    auto prefabs { world_source_prefab::TakeCensus() };
    if( true == Global.world_binary_standalone ) {
        stored = storedSources( std::move( result.readAsFiles ) );
        countStoredTextUses( stored, prefabs );
        if( auto const dropped { dropRecordTemplates( stored, prefabs, result.packages ) }; dropped > 0 ) {
            WriteLog( std::format( "World source: {} templates of records alone, which their definitions hold whole, aren't stored as files", dropped ) );
        }
        listed = storedListing( stored, result.packages );
        static_cast<void>( dropRecordTemplates( *listed, prefabs, result.packages ) );
    }
    writeScenarioIndex( Loading, result.packages, std::move( listed ) );
    if( true == Global.world_binary_standalone ) {
        writeStoredFiles( stored );
        // their instance records and the directives which stay text in them, with those of the packages
        add_prefab_census( prefabs, world_source_prefab::TakeCensus() );
        writeRailProfiles();
        log_record_census( "the records of the stored files" );
    }
    if( true == scenarioRecords.has_value() ) {
        world_source_record::AddToCensus( *scenarioRecords );
    }
    // the census of the packages and the stored scenario together
    log_prefab_census( prefabs );
    log_template_census();
    log_record_census();
}

// places the statements of each trainset (world_logic_cache::PlaceTrainset()): those of a consist standing with no driver go into the
// first region of its vehicles, binding the others to it; those of every other trainset go with the whole package, all of them.
// returns: the number of consists placed
std::size_t
place_trainsets( deserializer_state &Loading ) {

    std::size_t placed { 0 };
    for( auto const &trainset : Loading.trainsets.Trainsets() ) {
        auto const regions { world_logic_cache::PlaceTrainset( Loading.statements, trainset ) };
        if( true == regions.empty() ) {
            continue;
        }
        auto const region { regions.front() };
        for( auto const other : regions ) {
            bind_noted( Loading, region, other, "a standing consist", "" );
        }
        ++placed;
    }
    std::ranges::sort( Loading.statements.parked_vehicles );
    return placed;
}

// a trainset whose statements are split across regions, or across the vehicles flag, once the statements are placed is a fault of the
// placement: a load by regions would make its vehicles with no trainset open. it is logged, and the trainset goes with the whole package
// (world_logic_cache::CheckTrainsets(), defensive: the ranges recorded for the trainsets don't overlap)
void
checkTrainsets( deserializer_state &state ) {

    for( auto const &vehicle : world_logic_cache::CheckTrainsets( state.statements, state.trainsets.Trainsets() ) ) {
        ErrorLog( std::format( R"(Bad logic cache: the statements of the trainset of vehicle "{}" were split across regions, it goes with the whole package)", vehicle ) );
    }
}

// the regions a load by regions starts with: those around the vehicles which keep regions loaded, those of the parked vehicles the
// crew commands of the events name ("Crew:<vehicle>"), which may get a driver whenever an event sets them off, and those of the cells
// the launchers of the whole package test whenever they are looked at. call after place_trainsets()
std::vector<std::uint64_t>
starting_regions( deserializer_state const &Loading ) {

    auto const &table { Loading.statements };
    auto regions { regions_around_vehicles() };
    for( auto const *launcher : simulation::Events.launchers() ) {
        if( launches_package_wide( *launcher ) ) {
            regions.push_back( node_region( Loading, launcher->memory_cell() ) );
        }
    }
    for( auto const *event : simulation::Events.sequence() ) {
        auto const *values { dynamic_cast<putvalues_event const *>( event ) };
        if( values == nullptr ) {
            continue;
        }
        if( auto const text { values->input_text() }; crew::is_command( text ) ) {
            regions.push_back( world_logic_cache::parked_vehicle_region( table, crew::parse( text, 0.0, 0.0 ).vehicle ) );
        }
    }
    return world_logic_cache::with_bound_regions( table, std::move( regions ) );
}

// with world.regions and no EU07_WORLD_REPLAY_ORDER: the statements of the start regions of the table, in the order of the tape, then
// those of the whole package, as "regions-first" plays them; the other regions are left out. none when the table has no start regions.
// on the body (world.planet) the regions loaded later are placed as the start ones (state_serializer::load_regions())
std::vector<std::size_t>
start_order( world_logic_cache::statement_table const &Table ) {

    std::vector<std::size_t> order;
    if( false == Global.world_regions || std::getenv( "EU07_WORLD_REPLAY_ORDER" ) != nullptr || Table.start_regions.empty() ) {
        return order;
    }
    if( snapshot::requested_whole_logic() ) {
        // the tables of the scenery fill in the order the statements load, and the snapshot holds the places in them
        WriteLog( "world.regions: the whole logic is loaded, as the snapshot to be loaded was taken in a session which loaded it whole" );
        return order;
    }
    return world_logic_cache::start_statements( Table );
}

// the statements replayed are those of the start regions (world.regions): the events of the others wait for their regions
void
order_by_regions( deserializer_state &Loading, world_logic_cache::statement_table const &Table ) {

    Loading.partial = true;
    std::set<std::uint64_t> regions;
    std::set<std::uint64_t> loaded;
    for( auto const &item : Table.statements ) {
        if( item.region == 0 ) { continue; }
        regions.insert( item.region );
        if( std::ranges::binary_search( Table.start_regions, item.region ) ) { loaded.insert( item.region ); }
    }
    WriteLog( std::format(
        "Logic cache: loaded by regions (world.regions), {} of {} statements replayed, {} of {} regions of 8192 m: those around the vehicles and bound to them",
        Loading.order.size(), Table.statements.size(), loaded.size(), regions.size() ) );
    // the events of the regions left out which events of the whole package set off wait for their regions
    event_manager::deferred_events deferred;
    for( auto const &[ name, region ] : Table.deferred_events ) {
        if( false == std::ranges::binary_search( Table.start_regions, region ) ) {
            deferred.try_emplace( name, region );
        }
    }
    simulation::Events.defer( std::move( deferred ) );
}

// the order the statements of the tape are replayed in: that of EU07_WORLD_REPLAY_ORDER, of the start regions (world.regions), or
// of the tape
void
order_replay( deserializer_state &Loading, world_logic_cache::statement_table const &Table ) {

    Loading.order = replay_order( Table );
    if( false == Loading.order.empty() ) {
        WriteLog( std::format( "Logic cache: {} statements replayed in the order of EU07_WORLD_REPLAY_ORDER={}", Loading.order.size(), std::getenv( "EU07_WORLD_REPLAY_ORDER" ) ) );
    }
    else {
        Loading.order = start_order( Table );
        if( false == Loading.order.empty() ) {
            order_by_regions( Loading, Table );
        }
    }
    if( true == Loading.order.empty() ) {
        // the statements in the order of the tape
        Loading.order.resize( Table.statements.size() );
        std::iota( Loading.order.begin(), Loading.order.end(), std::size_t { 0 } );
    }
    // a statement of the whole package is replayed once, at the start. a region loaded later replays only the statements of regions
    Loading.lastReplayed.assign( Loading.segments.size(), std::string::npos );
    for( std::size_t place = 0; place < Loading.order.size(); ++place ) {
        if( auto const index { Loading.order[ place ] }; index < Table.statements.size() && Table.statements[ index ].segment < Loading.lastReplayed.size() ) {
            Loading.lastReplayed[ Table.statements[ index ].segment ] = place;
        }
    }
    if( true == Loading.partial ) {
        for( auto const &item : Table.statements ) {
            if( item.region != 0 && item.segment < Loading.lastReplayed.size() ) {
                Loading.lastReplayed[ item.segment ] = std::string::npos;
            }
        }
    }
}

} // namespace

// the hash of this build for the logic cache: the tokens the loader asks for may change with any version. not a version number of
// the format bumped by hand: the tape holds the tokens as the loader asked for them (lowercased or not, up to which marks, skipped),
// and the code which asks is that of every node, event and vehicle the scenery has, so no change of it could be told from the others
std::uint64_t
state_serializer::logic_cache_engine() {
    return world_logic_cache::engine_hash( std::string { GIT_HASH } + " " + SRC_DATE );
}

std::uint64_t
state_serializer::ShapeCacheEngine() {
    return shapeCacheEngine( logic_cache_engine() );
}

std::uint64_t
state_serializer::HeightLayerEngine() {
    return scene::height_layer::EngineHash( logic_cache_engine() );
}

world_logic_cache::load_settings
state_serializer::logic_cache_settings( bool const Binaryterrain, bool const Terrainblocks ) {

    auto settings { current_load_settings( Binaryterrain ) };
    settings.terrain = Terrainblocks;
    settings.switchTrackbeds = Global.CreateSwitchTrackbeds;
    settings.terrain_heights = heightLayerWanted();
    // the source of the world format written from the tape (EU07_WORLD_SOURCE=write) needs all of it
    settings.noAssets = Global.test.skip_assets() && false == world_source_write_asked();
    return settings;
}

namespace {

// with the streaming, the named model instances of the logic the index of the scenario marks as ones it may make later
// (scenario_index::Name::streamed): their statements are left to it (world_load::Streamed()), and the events keep what they set of them
// till they're made (kept_models::Expect()). none otherwise, nor with an index which doesn't mark them
void stream_named_models( std::string const &Scenariofile ) {

    std::vector<std::string> names;
    if( scenario_index::Index index;
        stream_surroundings()
     && world_load::Enabled()
     && scenario_index::Read( scenario_index::FileName( Global.asCurrentSceneryPath, Scenariofile ), index ).empty() ) {
        for( auto const &name : index.names ) {
            if( name.kind != scenario_index::NameKind::model || false == name.streamed ) { continue; }
            kept_models::Expect( name.name );
            names.push_back( name.name );
        }
    }
    world_load::StreamNames( std::move( names ) );
}

// the state of a load with world.source. Standalone: a package whose map files aren't there is read in place of them
std::shared_ptr<deserializer_state>
packages_state( std::string const &Scenariofile, bool const Standalone ) {

    // the scenario from its file and its maps from their packages, where they're current; no logic cache then
    auto state { std::make_shared<deserializer_state>( Scenariofile, cParser::buffer_FILE, Global.asCurrentSceneryPath, Global.bLoadTraction ) };
    state->scratchpad.worldSource = true;
    // with the transformations the loader has at the include (the rotation, the origin and the scale of the blocks of the scenario
    // open there), which the package has to have been made with (the state holds the parser)
    // with world.load.records the packages of the binary form are made from their records (make_packages()) rather than their text
    // the tiles of its surroundings are left to the streaming (simulation/scenerychunks.h), except in the editor
    stream_named_models( Scenariofile );
    auto const records { [ packages = &state->recordpackages, streamed = stream_surroundings() ]( std::string const &Folder ) {
        if( false == world_load::Enabled() || false == world_load::PackageLoad::Takes( Folder ) ) {
            return false;
        }
        // its region files read here, on threads: one which can't be read leaves the package to the text way, which says why
        auto package { std::make_unique<world_load::PackageLoad>( Folder, false == streamed ) };
        if( false == package->Failure().empty() ) {
            WriteLog( std::format( R"(World load: the package "{}" is read from its text, its records can't be: {})", Folder, package->Failure() ) );
            return false;
        }
        add_surroundings( Folder, package->Surroundings() );
        packages->push_back( std::move( package ) );
        return true; } };
    state->input.substituteIncludes( [ settings = world_source::MapSettings(), location = &state->scratchpad.location, Standalone, records ]( std::string const &File, std::string_view const Text ) {
        return world_source::substitute( Global.asCurrentSceneryPath, File, Text, transformations_of( *location ), settings, Standalone, records ); } );
    return state;
}

// the logic cache looked for: of which scenario file, in which file, and how the load goes with the shapes and the binary terrain file
struct sought_cache {
    std::string const &scenariofile;
    std::string const &file;
    bool terrainblocks { false };
    bool classicterrain { false };
};

// reads the logic cache made with the settings, which change to those of the cache read where world.terrain gave way to an included SBT
// file, and with world.terrain the cache of the shapes made with it. returns: why it can't be used, empty when it's current
std::string
read_logic_cache( sought_cache const &Cache, world_logic_cache::load_settings &Settings, std::vector<world_logic_cache::segment> &Segments, world_logic_cache::statement_table &Table, std::shared_ptr<scene::shape_blocks::Reader> &Shapes ) {

    auto reason { world_logic_cache::read_split( Cache.file, cache_folder( Cache.file ), state_serializer::logic_cache_engine(), Settings, Segments, Table, Global.world_binary_standalone ) };
    if( ( false == reason.empty() ) && ( true == Cache.terrainblocks ) ) {
        // recorded where world.terrain gave way to an included SBT file (include_binary_terrain()): no cache of the shapes goes with it,
        // and the load went on as without the key, with the default binary terrain file where there is one
        auto sbtsettings { Settings };
        sbtsettings.includedSbt = true;
        sbtsettings.binary_terrain = Cache.classicterrain;
        if( world_logic_cache::read_split( Cache.file, cache_folder( Cache.file ), state_serializer::logic_cache_engine(), sbtsettings, Segments, Table, Global.world_binary_standalone ).empty() ) {
            Settings = std::move( sbtsettings );
            reason.clear();
        }
    }
    else if( ( true == reason.empty() ) && ( true == Cache.terrainblocks ) ) {
        // the tape holds no shapes: it's replayed only with the cache of the shapes made with it
        if( auto const shapesreason { openShapeCache( Cache.scenariofile, false == Settings.trainset_overrides.empty(), shapeCacheEngine( state_serializer::logic_cache_engine() ), logicSource( Cache.file ), Shapes ) }; false == shapesreason.empty() ) {
            reason = std::format( "the cache of the shapes isn't current, {}", shapesreason );
        }
    }
    return reason;
}

} // namespace

// the state of a scenery load: from the files, or with world.binary from the tape of the logic cache while it's current, recording
// the tape anew when it isn't. not in the editor, which keeps track of the files of the nodes, nor for a Rainsted override
std::shared_ptr<deserializer_state>
state_serializer::make_deserializer_state( std::string const &Scenariofile, bool const Binaryterrain, bool const Terrainblocks, bool const Classicterrain, bool const Worldsource ) {

    // with the packages the source of their maps (stage E3), a file of the scenery that isn't there is read from its stored file, and
    // a package whose map files aren't there is read in place of them; so for a stored scenario only (stored_scenario_only())
    auto const storedonly { stored_scenario_only( Scenariofile ) };
    auto const standalone { true == Global.world_binary_standalone || ( true == Worldsource && true == Global.world_source_read ) || true == storedonly };
    rememberStoredChecks( true );
    if( true == storedFilesRead( Worldsource, Scenariofile ) ) {
        cParser::ReadStoredFiles( &read_stored_file, &stored_file_there );
    }
    else {
        cParser::ReadStoredFiles( nullptr );
    }
    // and so a profile of the rails whose text isn't there
    rail_profile::ReadStored( storedFilesRead( Worldsource, Scenariofile ), Global.asCurrentSceneryPath );
    if( true == Worldsource ) {
        return packages_state( Scenariofile, standalone );
    }
    if( auto const cached { true == Global.world_binary && false == Global.editor_session && Scenariofile != "$.scn" }; false == cached ) {
        return std::make_shared<deserializer_state>( Scenariofile, cParser::buffer_FILE, Global.asCurrentSceneryPath, Global.bLoadTraction );
    }
    auto settings { logic_cache_settings( Binaryterrain, Terrainblocks ) };
    auto const cachefile { FileOnDisk( world_logic_cache::file_name( Global.asCurrentSceneryPath, Scenariofile, settings ) ) };
    std::vector<world_logic_cache::segment> segments;
    world_logic_cache::statement_table table;
    std::shared_ptr<scene::shape_blocks::Reader> shapes;
    std::string reason;
    // the check of the files may read them: the cache shipped in a package carries the times of another machine
    auto const checkstart { std::chrono::steady_clock::now() };
    if( true == Global.test.build_caches ) {
        // the caches are written anew, whatever is there
        WriteLog( "Logic cache built: the scenery is read from its files and recorded (--build-caches)" );
    }
    else {
        reason = read_logic_cache( { Scenariofile, cachefile, Terrainblocks, Classicterrain }, settings, segments, table, shapes );
    }
    if( false == Global.test.build_caches && true == reason.empty() ) {
        WriteLog( std::format( "Logic cache current: \"{}\", the scenery is replayed from it ({}); read and checked in {:.2f} s", cachefile, segments_text( segments ),
            std::chrono::duration<double>( std::chrono::steady_clock::now() - checkstart ).count() ) );
        auto state { std::make_shared<deserializer_state>( Scenariofile, std::move( segments ) ) };
        state->logicsource = logicSource( cachefile );
        state->shapes = std::move( shapes );
        state->cachesettings = std::move( settings );
        order_replay( *state, table );
        // each statement replays with its order (replay_statement()), so the first event of a repeated name is known before it loads
        simulation::Events.FirstOfRepeatedNames( table.repeated_events );
        state->replaytable = std::move( table );
        return state;
    }
    if( false == Global.test.build_caches ) {
        WriteLog( std::format( "Logic cache not used ({}), the scenery is read from its files and recorded", reason ) );
    }
    auto state { std::make_shared<deserializer_state>( Scenariofile, cParser::buffer_FILE, Global.asCurrentSceneryPath, Global.bLoadTraction ) };
    state->cachesettings = std::move( settings );
    if( false == state->input.ok() ) {
        return state;
    }
    // the tape goes out to a file next to the cache as it's recorded. a folder where it can't, can't take the cache either: the
    // scenery is read from its files then, as with world.binary no, rather than recorded for nothing on every start
    std::ofstream tape;
    auto tapefile { world_logic_cache::OpenTapeFile( FileOnDiskToWrite( cachefile ), tape ) };
    if( true == tapefile.empty() ) {
        WriteLog( std::format( "Logic cache not recorded: \"{}\" can't be written there, the scenery is read from its files", cachefile ) );
        state->cachefailures.emplace_back( std::format( "{} can't be written", cachefile ) );
        return state;
    }
    state->input.startRecording( state->recorder );
    state->input.skipUnrecorded = state->cachesettings.noAssets;
    state->recording = true;
    state->tapefile = std::move( tapefile );
    state->tapestream.emplace( std::move( tape ) );
    state->recorder.spill( *state->tapestream );
    // the includes are noted as they open, for their shared segments to be taken over by a load of another version of the scenario.
    // with the shapes kept off the tape (world.terrain) a segment doesn't hold all of its include, and the source of the world format
    // splits a tape which has all of them
    state->input.tapeIncludes( [ recorded = state.get() ]( std::string const &File, std::vector<std::string> const &Parameters ) {
        return tape_of_include( *recorded, File, Parameters ); } );
    if( ( false == Terrainblocks ) && ( false == world_source_write_asked() ) && ( false == Global.test.build_caches ) ) {
        take_over_includes( *state, reusable_caches( Scenariofile, cachefile, state->cachesettings.noAssets ), logic_cache_engine() );
    }
    return state;
}

deserializer_state::~deserializer_state() {

    if( false == tapefile.empty() ) {
        // the stream goes first, closing its file, and nothing here throws
        tapestream.reset();
        std::error_code ignored;
        std::filesystem::remove( tapefile, ignored );
    }
}

namespace {

// what an include reads in place of its file: with treegenx.classic the classic trees as trees of TreeGenX, the include files opened as
// they were; with world.prefab.records an instance of a template read from the definition of its prefab, of the definition as records
// (world/worldsourceprefabrecords.h)
void
read_rewritten_includes( cParser &Parser ) {

    Parser.rewriteIncludes( []( std::string const &File, std::vector<std::string> const &Parameters ) -> std::optional<std::string> {
        if( true == Global.treegenx_classic ) {
            if( auto text { trees::classic_tree_text( File, Parameters, trees::pool_settings{} ) }; text.has_value() ) {
                return text;
            }
        }
        if( false == Global.world_prefab_records ) {
            return std::nullopt;
        }
        return world_source_prefab_records::InstanceText( File, Parameters ); } );
}

// the files a tape was split into (world_logic_cache::split_tape) go once the cache is written, or failed to be
void
remove_segment_files( std::vector<world_logic_cache::segment> const &Segments ) {

    for( auto const &segment : Segments ) {
        if( false == segment.file.empty() ) {
            std::error_code ignored;
            std::filesystem::remove( std::filesystem::path { segment.file }, ignored );
        }
    }
}

} // namespace

namespace {

// where the shapes of the scenery about to be read go: into the sections, the cache of the shapes (world.terrain) or nowhere.
// Classicterrain: the scenery has a default binary terrain file it could be read with
void
prepare_shapes( deserializer_state &Loading, bool const Onplanet, bool const Classicterrain ) {

    auto const terrainblocks { Loading.scratchpad.binary.terrainBlocks };
    if( terrainblocks && Onplanet ) {
        // the shapes for the cache stay in the axes of the scenery, as on the plane, so the cache holds the same blocks either way
        Region->KeepShapesFlat();
    }
    if( SourcePassLeavesShapesOut( Global, Onplanet ) ) {
        WriteLog( "World source: the shapes aren't kept, as nothing this pass writes on the planet holds them (--world-source-only)" );
        Region->LeaveShapesOut();
    }
    // what the load without world.terrain would have, for an included SBT file world.terrain gives way to
    Loading.scratchpad.binary.terrainClassic = Classicterrain && ( false == Global.test.skip_assets() );
	Loading.scratchpad.binary.terrain_heights = terrainblocks && heightLayerWanted();
	if( terrainblocks && Loading.recording ) {
		// the shapes are read from the text for the cache of the shapes: the census of the prefabs counts them on the way, and with
		// world.terrain.prefabs the shapes of template instances are noted for the prefabs of that cache
		Loading.census.emplace();
		Loading.scratchpad.binary.prefabs = Global.world_terrain_prefabs;
	}
	if( terrainblocks && Loading.recording && Global.world_streaming ) {
		// world.streaming: the shapes to go into the cache of the shapes wait in the spill rather than in their sections, until
		// attachShapeCache() writes that cache. the height layer is made of the terrain shapes the blocks of that cache are made with
		auto const chosentrainsets { false == Loading.cachesettings.trainset_overrides.empty() };
		std::string heightsfile;
		if( true == Loading.scratchpad.binary.terrain_heights ) {
			heightsfile = FileOnDiskToWrite( scene::height_layer::FileName( Global.asCurrentSceneryPath, Loading.scenariofile, chosentrainsets ) );
		}
		Region->SpillShapes( FileOnDiskToWrite( scene::shape_blocks::FileName( Global.asCurrentSceneryPath, Loading.scenariofile, chosentrainsets ) ), heightsfile );
	}
}

// starts reading what the load of the scenario needs ahead of it
void
read_ahead( std::string const &Scenariofile ) {

    // the files the last load of the scenario opened, opened ahead of this one; noted from here on, so that the list has the scenario file
    // and what the threads of the text models read too
    if( true == Global.file_open_ahead ) {
        if( auto const list { files_opened_ahead::ListFile( Scenariofile ) }; false == list.empty() ) {
            files_opened_ahead::Begin( list );
        }
    }
    // the text models the scenery names are parsed on the other processors while it loads (models.asyncload)
    if( Global.modelsAsyncLoad ) {
        text_models_ahead::Start( Scenariofile );
    }
}

} // namespace

void
state_serializer::clearScenery() {

    // drop any streamed editor terrain from a previously loaded scenery before the old region (and
    // its sections, which those chunks referenced) is destroyed below
    EditorTerrain.reset();
    scene::FarTerrain().Close();
    // and the map of the water around the camera, made of the shapes of that region
    gfx::water_surroundings::instance().clear();
    scene::terrain_file::references().clear();

    // podwieszenia sieci trakcyjnej poprzedniej scenerii
    catenary_scene_clear();
    catenary_arcing::clear();
    // the trees of TreeGenX the previous scenery asked for, and the time of the year they were made for
    treegenx::reset();

    SafeDelete( Region );
    Region = new scene::basic_region();
    // the instances made from the tiles of the old scenery were in the old region, which is gone
    clear_chunks();
    // nor what the events set of the models of the old one the streaming made later
    kept_models::Clear();
    world_load::StreamNames( {} );
    m_leftregions.clear();
    m_luafiles.clear();
    Application.KeepLoadingScreen();

    simulation::State.init_scripting_interface();
    // the weather section of the previous scenery doesn't carry over
    simulation::Environment.weather().reset();
}

std::shared_ptr<deserializer_state>
state_serializer::deserialize_begin( std::string const &Scenariofile ) {

    crashreport_add_info("scenario", Scenariofile);

    clearScenery();
    treegenx::Loading( Scenariofile );

    // world.planet: the scenery goes onto the fictional planet as it is read. its binary files hold it on the plane, so they're
    // neither read nor written then. the cache of the shapes holds it on the plane too, and its sections go onto the body whole
    auto const onplanet { place_on_planet( Scenariofile ) };
    auto placedcache { true };
    if( onplanet && Global.world_terrain ) {
        placedcache = placed_sections_fit();
    }

    // compilation to binary file isn't supported for rainsted-created overrides
    // NOTE: we postpone actual loading of the scene until we process time, season and weather data
    // the caches installed with other times than their stamps are checked by the bytes of their files once, then by the memo: the
    // packages already in world_source_load()
    world_logic_cache::use_stamp_memo( user_cache_path( "file_stamps.txt" ) );
    // world.terrain: the shapes are kept in the cache of the shapes beside the logic cache, so not where there's no logic cache (nor with
    // world.source, which reads none), nor on a planet its sections can't go onto whole, nor in a test run without the assets, which has
    // no shapes. the binary terrain files are neither read nor written then
    auto const worldsource { world_source_load( Scenariofile ) };
    Application.KeepLoadingScreen();
    if( true == world_source_write_asked() && false == Global.editor_session && true == stored_scenario_only( Scenariofile ) ) {
        // the load reads the packages it would write: they're written from the text
        WriteLog( std::format( "World source: \"{}\" is stored only, its scenario file isn't there, so its packages aren't written anew: "
                               "export it to .scn first (eu07 -scenario-text, or Export to .scn in the editor)", Scenariofile ) );
    }
    auto terrainblocks {
        true == Global.world_terrain && true == Global.world_binary && false == worldsource && false == Global.editor_session && true == placedcache && Scenariofile != "$.scn"
        && false == Global.test.skip_assets() };
    // treegenx.classic: the scenario's own binary terrain file holds the quads of the classic trees, or lacks them when written with the
    // key on, so it's neither read nor written while the key is on, and the file of a load without the key stays as it was. nor with
    // world.source: the packages hold the geometry the file would stand in for (world_source::MapSettings())
    auto const classicterrain {
        true == Global.file_binary_terrain && false == Global.treegenx_classic && false == onplanet && false == worldsource && Scenariofile != "$.scn"
        && Region->is_scene( Scenariofile ) };
    auto binaryterrain { false == terrainblocks && classicterrain };

    scene::Layers.clear();
    // the packages written in the binary form (a --build-caches load, which has world.source off, or a save of the editor) keep the
    // directives of the templates as instance records of their prefabs (version 6). the records of the packages read are noted from here
    // on, the editor's map store's too, for the parser to read their templates from their definitions
    world_source_prefab::MakeDefinitions( true == Global.world_binary_standalone ? &make_prefab_definition : nullptr );
    record_templates() = {};
    world_source_prefab::Forget();
    world_source_prefab_records::ForgetRead();
    world_load::ForgetTemplates();
    // and the statements of the types of records as records (version 7), checked by the game's own reading of them
    world_source_checks::Register();
    world_source_record::MakeRecords( Global.world_binary_standalone );
    if( true == Global.editor_session ) {
        // the maps the packages hold before the read-ahead of the text models, which reads them on its thread (read_stored_file())
        openMapStore( Scenariofile );
    }
    read_ahead( Scenariofile );
	Application.KeepLoadingScreen();
	std::shared_ptr<deserializer_state> state { make_deserializer_state( Scenariofile, binaryterrain, terrainblocks, classicterrain, worldsource ) };
	Application.KeepLoadingScreen();
    if( ( true == terrainblocks ) && ( false == state->input.taped() ) ) {
        // world.terrain needs the logic cache: where it's neither replayed nor recorded (a folder that can't be written), the load goes as
        // without world.terrain, rather than the scenery read from its text on every start: with the binary terrain files, and with the
        // logic cache recorded without the key (of a release package built without it, or of the player's starts before the key) when
        // that one is current
        terrainblocks = false;
        binaryterrain = classicterrain;
        WriteLog( "Shape cache not used: no logic cache is recorded, the binary terrain files are used as without world.terrain" );
        state.reset();
        state = make_deserializer_state( Scenariofile, binaryterrain, terrainblocks, classicterrain, worldsource );
    }
    if( ( true == terrainblocks ) && ( true == state->cachesettings.includedSbt ) ) {
        // the logic cache was recorded where world.terrain gave way to an included SBT file: the load goes as without world.terrain from
        // the start, as it went from that file on, before which no shape was read
        terrainblocks = false;
        binaryterrain = classicterrain;
        WriteLog( "Shape cache not used: an included SBT file gives the geometry of the scenery, as without world.terrain" );
    }

	state->scratchpad.name = Scenariofile;
    read_rewritten_includes( state->input );
	state->scratchpad.binary.terrainBlocks = terrainblocks;
    prepare_shapes( *state, onplanet, classicterrain );
    if( true == Global.file_binary_terrain
     && Scenariofile != "$.scn" ) {
		state->scratchpad.binary.terrain = binaryterrain;
		state->scratchpad.binary.terrain_default = state->scratchpad.binary.terrain;
    }
	Global.file_binary_terrain_skipped = 0;
    if( true == Global.test.skip_assets() ) {
        // a test run without the assets (test.noassets) has no terrain: the geometry cache of the scenery isn't read
        state->scratchpad.binary.terrain = false;
        state->scratchpad.binary.terrain_default = false;
    }

	if (false != state->scratchpad.binary.terrain)
	{
		Global.file_binary_terrain_state = true;
		WriteLog("Default SBT present");
    }
	else
	{
		Global.file_binary_terrain_state = false;
		WriteLog("Default SBT absent");
    }
    scene::Groups.create();

    if( true == Global.editor_session ) {
        // scenery opened for editing: keep track of which scenery file defines each node.
        // the scenario file itself is the root layer, and the default target for nodes created in the editor
        state->input.sceneryLayers = true;
        scene::Layers.active( scene::Layers.open( Scenariofile ) );
    }

	if( false == state->input.ok() )
		throw invalid_scenery_exception();

	// the load keeps what it reads of the disk until it ends (load_cache): the .fiz and .mmd of a vehicle read once for all of its
	// kind. not in the editor, which writes the files of the scenery while it's open, nor with file.loadcache no
	load_cache::enable(load_cache::ForLoad());

	bind_statements( *state );

    if (!Global.prepend_scn.empty()) {
        state->input.injectString(Global.prepend_scn);
    }

	return state;
}

// binds the functions of the keywords of the statements to the parser and the scratchpad of the state
void
state_serializer::bind_statements( deserializer_state &Loading ) {

	// the deserialization function table
	// since all methods use the same objects, we can have simple, hard-coded binds or lambdas for the task
	using deserializefunction = void( state_serializer::*)(cParser &, scene::scratch_data &);
	std::vector<
	    std::pair<
	        std::string,
	        deserializefunction> > functionlist = {
	            // a key added here is added to world_source_record's loaderReads() too (test_world_source_record.cpp reads this table)
	            { "area",        &state_serializer::deserialize_area },
	            { "isolated",    &state_serializer::deserialize_isolated },
	            { "assignment",  &state_serializer::deserialize_assignment },
	            { "atmo",        &state_serializer::deserialize_atmo },
	            { "camera",      &state_serializer::deserialize_camera },
	            { "config",      &state_serializer::deserialize_config },
	            { "description", &state_serializer::deserialize_description },
	            { "event",       &state_serializer::deserialize_event },
	            { "lua",         &state_serializer::deserialize_lua },
	            { "firstinit",   &state_serializer::deserialize_firstinit },
	            { "group",       &state_serializer::deserialize_group },
	            { "endgroup",    &state_serializer::deserialize_endgroup },
	            { "light",       &state_serializer::deserialize_light },
	            { "node",        &state_serializer::deserialize_node },
	            { "origin",      &state_serializer::deserialize_origin },
	            { "endorigin",   &state_serializer::deserialize_endorigin },
	            { "scale",       &state_serializer::deserialize_scale },
	            { "endscale",    &state_serializer::deserialize_endscale },
	            { "rotate",      &state_serializer::deserialize_rotate },
	            { "sky",         &state_serializer::deserialize_sky },
	            { "test",        &state_serializer::deserialize_test },
	            { "time",        &state_serializer::deserialize_time },
	            { "trainset",    &state_serializer::deserialize_trainset },
	            { "weather",     &state_serializer::deserialize_weather },
	            { "terrain",     &state_serializer::deserialize_terrain },
	            { "heightmap_terrain", &state_serializer::deserialize_heightmapterrain },
	            { "editorterrain", &state_serializer::deserialize_editorterrain },
	            { "endtrainset", &state_serializer::deserialize_endtrainset },
	            { "reversed", &state_serializer::deserialize_reversed } };

	for( auto const &[ keyword, function ] : functionlist ) {
		Loading.functionmap.try_emplace( keyword, std::bind_front( function, this, std::ref( Loading.input ), std::ref( Loading.scratchpad ) ) );
	}
}

void
state_serializer::deserialize_text( std::string const &Text, scene::scratch_data &Scratchpad, std::string const &Package, include_substitute::run_place const &Place ) {

	deserializer_state state { Text, cParser::buffer_TEXT, Global.asCurrentSceneryPath, Global.bLoadTraction };
	state.input.PlaceRuns( Package, { Place } );
	// its includes are rewritten as those of the package's text are (cParser::mRewrite)
	read_rewritten_includes( state.input );
	bind_statements( state );
	std::swap( state.scratchpad, Scratchpad );
	for( auto token { state.input.getToken<std::string>() }; false == token.empty(); token = state.input.getToken<std::string>() ) {
		deserialize_statement( state, token );
	}
	std::swap( state.scratchpad, Scratchpad );
}

} // namespace simulation

void
world_load::MakeText( Context &Load, std::string const &Text, Origin const &Where ) {

    Load.serializer.deserialize_text( Text, Load.scratchpad, std::string { Where.package }, { 1, std::string { Where.file }, std::string { Where.region }, Where.line } );
}

void
world_load::TemplateGroup( bool const Open ) {

    if( Open ) {
        scene::Groups.create();
    }
    else {
        scene::Groups.close();
    }
}

namespace simulation {

bool
state_serializer::make_packages( deserializer_state &Loading ) {

    auto const until { std::chrono::steady_clock::now() + std::chrono::milliseconds { 200 } };
    // the instances made take the model and the skin of the first of theirs, as deserialize_models() does, while this runs
    struct twins_scope {
        model_twin_map *&twins;
        ~twins_scope() { twins = nullptr; }
    } const twinsscope { m_modeltwins };
    m_modeltwins = &Loading.modeltwins;
    // with the streaming, what only shows of the regions of the logic is made as the camera comes near (add_shows())
    auto const streamed { stream_surroundings() };
    while( false == Loading.recordpackages.empty() ) {
        Loading.recordsloaded = true;
        scene::node_data const node;
        world_load::Context context { *this, Loading.scratchpad, node };
        auto &package { *Loading.recordpackages.front() };
        if( false == package.Make( context, streamed ? world_load::Part::logic : world_load::Part::all, until - std::chrono::steady_clock::now() ) ) {
            return false;
        }
        if( streamed && Loading.scratchpad.initialized ) {
            add_shows( std::move( package.Regions() ) );
        }
        else if( streamed ) {
            // once FirstInit knows what refers to their models (make_referred_models())
            std::ranges::move( package.Regions(), std::back_inserter( m_leftregions ) );
        }
        Loading.recordpackages.erase( Loading.recordpackages.begin() );
    }
    Loading.modeltwins.clear();
    return true;
}

void
state_serializer::make_surroundings_models( std::string const &Scenariofile ) {

    auto const files { SurroundingsFiles() };
    if( files.empty() ) { return; }
    unreferred_names::ScriptNames lua;
    // a script which can't be read names nothing: it doesn't run either
    static_cast<void>( read_script_names( m_luafiles, lua ) );
    auto const missing { missing_models( Scenariofile, lua ) };
    if( missing.empty() && false == lua.SkinsBuiltNames() ) { return; }
    auto const start { std::chrono::steady_clock::now() };
    auto const wanted { [ &missing, &lua ]( std::string_view const Name ) { return missing.contains( Name ) || ( lua.SkinsBuiltNames() && lua.Name( Name ) ); } };
    auto const found { world_load::FindModels( files, wanted ) };
    // each run begins with no placement, as in the streaming
    scene::scratch_data placement;
    scene::node_data const node;
    world_load::Context context { *this, placement, node };
    std::set<std::string, std::less<>> made;
    // takes none, so that it's given each of the names of a statement
    auto const note { [ &made, &wanted ]( std::string_view const Name ) {
        if( wanted( Name ) ) { made.emplace( Name ); }
        return false; } };
    std::vector<std::size_t> whole;
    for( auto const &tile : found ) {
        // the statements of a text are known only as it's read by the parser: its tile is made whole, and not streamed
        if( tile.text ) { whole.push_back( tile.file ); }
        world_load::VisitStatements( *tile.region,
            [ &tile, &wanted ]( world_load::Statement const &Statement ) { return tile.text || world_load::MakesModel( Statement, wanted ); },
            [ &placement ]() { placement = scene::scratch_data {}; },
            [ &context, &note ]( world_load::Statement &Statement ) {
                Statement.Make( context );
                world_load::MakesModel( Statement, note ); } );
    }
    WriteLog( std::format( "World load: {} names of models not found looked for in {} files of the tiles of the surroundings in {} ms: {} models made at the start, {} tiles made whole",
        missing.size(), files.size(), std::chrono::duration_cast<std::chrono::milliseconds>( std::chrono::steady_clock::now() - start ).count(), made.size(), whole.size() ) );
    world_load::MakeAtStart( std::move( made ) );
    leave_out_surroundings( whole );
}

void
state_serializer::make_referred_models( std::string const &Scenariofile ) {

    auto regions { std::exchange( m_leftregions, {} ) };
    if( auto const left { world_load::ModelsLeft( regions ) }; false == left.names.empty() ) {
        if( auto const referred { referred_streamed_models( left, m_luafiles ) }; false == referred.empty() ) {
            world_load::KeepFromStreaming( referred );
            for( auto const &name : referred ) {
                kept_models::Unexpect( name );
            }
            // each run begins with no placement, as in the streaming
            scene::scratch_data placement;
            scene::node_data const node;
            world_load::Context context { *this, placement, node };
            for( auto const &region : regions ) {
                world_load::VisitStatements( *region,
                    [ &referred ]( world_load::Statement const &Statement ) { return std::ranges::binary_search( referred, Statement.ModelName(), std::less<> {} ); },
                    [ &placement ]() { placement = scene::scratch_data {}; },
                    [ &context ]( world_load::Statement &Statement ) { Statement.Make( context ); } );
            }
            WriteLog( std::format( "World load: {} of {} model instances left to the streaming made at the start: more refers to them than when the scenario was compiled", referred.size(), left.names.size() ) );
        }
    }
    make_surroundings_models( Scenariofile );
    add_shows( std::move( regions ) );
}

// continues deserialization for given context, amount limited by time, returns true if needs to be called again
// the statement the keyword begins: the deserializer of the keyword, the catenary, the default skin of its suspensions, or a fault
void
state_serializer::deserialize_statement( deserializer_state &Loading, std::string const &Token ) {

    auto &Input { Loading.input };
	auto lookup = Loading.functionmap.find( Token );
	if( lookup != Loading.functionmap.end() ) {
        lookup->second();
    }
    else if( Token == "catenary" ) {
        // sieć trakcyjna: plik z podwieszeniami, "catenary <plik> endcatenary"
        // punkty pliku względem bloku "origin", w którym stoi dyrektywa
        auto const &location { Loading.scratchpad.location };
        auto const offset { location.offset.empty() ? glm::dvec3 { 0.0 } : glm::dvec3 { location.offset.top() } };
        std::array<double, 3> const shift { offset.x, offset.y, offset.z };
        catenary_scene_load( Input, shift.data() );
        package_wide_catenary();
    }
    else if( Token == "skin" ) {
        // domyślna tekstura podwieszeń sieci z tego pliku: plik sieci z dyrektywy "catenary" dołączony jako warstwa
        catenary_scene_skin( Input, catenary_file( Input ) );
    }
    else {
        ErrorLog(std::format(R"(Bad scenario: unexpected token "{}" defined in {})", Token, Input.Place(Input.Line() - 1)));
    }
}

namespace {

// lets go of the tape of the segment of the statement just replayed at the start when it was the last of the segment to be replayed
// (deserializer_state::lastReplayed): the tapes of a large scenery aren't held all at once
void
letGoOfReplayed( deserializer_state &loading, std::size_t const index ) {

    if( index >= loading.replaytable.statements.size() ) { return; }
    auto const segment { loading.replaytable.statements[ index ].segment };
    if( segment >= loading.lastReplayed.size() || loading.lastReplayed[ segment ] != loading.ordercursor ) { return; }
    world_logic_cache::LetGoOfSegment( loading.segments[ segment ] );
    if( loading.replaysegment == segment ) {
        // the reader read the bytes let go of: the next statement opens its segment anew
        loading.replayer = parser_tape::reader {};
        loading.replaysegment = static_cast<std::size_t>( -1 );
    }
}

} // namespace

// replays the statements of the tape in the order of the state, each from its own place on the tape with the transformations it was
// read with. returns: true if it has to be called again, false once every statement was read
bool
state_serializer::deserialize_ordered( deserializer_state &Loading, std::chrono::steady_clock::time_point const Started ) {

    while( Loading.ordercursor < Loading.order.size() ) {
        auto const index { Loading.order[ Loading.ordercursor ] };
        replay_statement( Loading, index );
        letGoOfReplayed( Loading, index );
        ++Loading.ordercursor;
        if( std::chrono::duration_cast<std::chrono::milliseconds>( std::chrono::steady_clock::now() - Started ).count() >= 200 ) {
            Application.set_progress( static_cast<float>( 100 * Loading.ordercursor / Loading.order.size() ), static_cast<float>( 100 * Loading.ordercursor / Loading.order.size() ) );
            return true;
        }
    }
    return false;
}

// what the statement just read made of the surroundings, for the source of the world format (world/worldsource.h): a node of one
// model instance of the surroundings, or a node of geometry, in the tile it went into, or with the binary terrain, which leaves the
// geometry out, in the tile of the origin it was read in
world_source::statement_surroundings
state_serializer::made_surroundings( std::string_view const Token, std::optional<glm::dvec3> const &Location, world_logic_cache::context const &Context ) const {

    world_source::statement_surroundings result;
    if( Token != "node" ) { return result; }
    if( m_statementmade.models == 1 && m_statementmade.tile != 0 ) {
        result.part = world_source::surroundings_part::instance;
        result.tile = m_statementmade.tile;
    }
    else if( m_statementmade.models == 0 && true == m_statementmade.geometry ) {
        result.part = world_source::surroundings_part::geometry;
        if( Location.has_value() ) {
            result.tile = world_source::surroundings_tile( Location->x, Location->z );
        }
        else if( true == Context.has_offset ) {
            result.tile = world_source::surroundings_tile( Context.offset_x, Context.offset_z );
        }
    }
    return result;
}

namespace {

// the sizes of the tables a region of the logic fills, in the order note_made() reads them: tracks, traction, memory cells, model
// instances, sounds, events, launchers driven by input and by radio
std::vector<std::size_t>
table_sizes() {

    auto const [ inputlaunchers, radiolaunchers ] { simulation::Events.launcher_counts() };
    return {
        simulation::Paths.sequence().size(), simulation::Traction.sequence().size(), simulation::Memory.sequence().size(),
        simulation::Instances.sequence().size(), simulation::Sounds.sequence().size(), simulation::Events.sequence().size(),
        inputlaunchers, radiolaunchers };
}

// the items of the sequence from one place to another added to the list. returns: whether there were any
template <typename Sequence_, typename Item_>
bool
add_from( Sequence_ const &Sequence, std::size_t const From, std::size_t const To, std::vector<Item_ *> &Into ) {

    auto added { false };
    for( auto index { From }; index < To; ++index ) {
        if( Sequence[ index ] != nullptr ) {
            Into.push_back( Sequence[ index ] );
            added = true;
        }
    }
    return added;
}

} // namespace

void
state_serializer::note_made( std::uint64_t const RegionId, std::size_t const Index, std::vector<std::size_t> const &Before, bool const Isolated ) {

    auto const after { table_sizes() };
    auto &made { m_made[ RegionId ] };
    auto &objects { made.objects };
    auto added { add_from( simulation::Paths.sequence(), Before[ 0 ], after[ 0 ], objects.tracks ) };
    added = add_from( simulation::Traction.sequence(), Before[ 1 ], after[ 1 ], objects.traction ) || added;
    added = add_from( simulation::Memory.sequence(), Before[ 2 ], after[ 2 ], objects.cells ) || added;
    added = add_from( simulation::Instances.sequence(), Before[ 3 ], after[ 3 ], objects.models ) || added;
    added = add_from( simulation::Sounds.sequence(), Before[ 4 ], after[ 4 ], objects.sounds ) || added;
    added = add_from( simulation::Events.sequence(), Before[ 5 ], after[ 5 ], objects.events ) || added;
    // the launchers driven by input, then those driven by radio
    auto const launchers { simulation::Events.launchers() };
    added = add_from( launchers, Before[ 6 ], after[ 6 ], objects.launchers ) || added;
    added = add_from( launchers, after[ 6 ] + Before[ 7 ], after[ 6 ] + after[ 7 ], objects.launchers ) || added;
    // an isolated statement makes nothing of its own, but the tracks made anew need their sections again
    if( added || Isolated ) {
        made.statements.push_back( Index );
    }
}

namespace {

// the statement of the index, from the table while the scenery loads, and from the statements kept for the regions once it's loaded
// (state_serializer::trimRegions()); nothing for one the state doesn't hold
std::optional<world_logic_cache::StatementToReplay>
to_replay( deserializer_state const &Loading, std::size_t const Index ) {

    return world_logic_cache::ToReplay( Loading.replaytable, Loading.kept, Loading.segments, Index );
}

} // namespace

void
state_serializer::replay_statement( deserializer_state &Loading, std::size_t const Index ) {

    auto const replayed { to_replay( Loading, Index ) };
    if( false == replayed.has_value() ) {
        ErrorLog( std::format( "Bad logic regions: the statement {} isn't kept any more, it can't be replayed", Index ) );
        return;
    }
    auto const &item { *replayed->item };
    auto &segment { Loading.segments[ item.segment ] };
    // the tape of a shared segment is read once a statement of it is replayed, mapped once the start is loaded and only the statements
    // kept for the regions are left (trimRegions())
    if( auto const error { world_logic_cache::ReadSegment( segment, logic_cache_engine(), false == Loading.kept.indices.empty() ) }; false == error.empty() ) {
        ErrorLog( std::format( "Bad logic cache: the statement {} can't be replayed, {}", Index, error ) );
        return;
    }
    if( Loading.replaysegment != item.segment ) {
        Loading.replayer = parser_tape::reader { segment.bytes() };
        Loading.replaysegment = item.segment;
    }
    Loading.replayer.seek( static_cast<std::size_t>( item.offset ), replayed->end, item.start, segment.files );
    restore_transformations( Loading.scratchpad.location, *replayed->transformations );
    // a repeated name goes to the item of the later statement in the file, whatever the order they load in (D4)
    table_statement_order() = Index;
    // the statement, and what follows it up to the next one, as the loop over the tape plays it: a stray token is a keyword there
    // too. the read that ends the part replays what the tape holds after the statement (the closes of the files it ends), so the
    // order of the file gives the order of the tape
    auto const before { table_sizes() };
    auto const isolatedbefore { m_isolatedread };
    for( auto token { Loading.input.getToken<std::string>() }; false == token.empty(); token = Loading.input.getToken<std::string>() ) {
        deserialize_statement( Loading, token );
    }
    table_statement_order().reset();
    if( item.region != 0 && Global.world_regions ) {
        note_made( item.region, Index, before, m_isolatedread != isolatedbefore );
    }
}

void
state_serializer::keep_regions( std::shared_ptr<deserializer_state> const &Loading ) {

    m_regions = {};
    m_lateregions.reset();
    m_released.clear();
    m_regionseen.clear();
    m_regiontried.clear();
    m_regionrefused.clear();
    if( false == Loading->partial ) {
        m_made.clear();
        return;
    }
    // the regions loaded with the scenery put their plain model instances into the tiles of the surroundings (world.chunks)
    for( auto &[ region, made ] : m_made ) {
        made.chunked = true;
    }
    m_lateregions.emplace();
    auto const &table { Loading->replaytable };
    for( std::size_t index = 0; index < table.statements.size(); ++index ) {
        auto const region { table.statements[ index ].region };
        if( region != 0 && false == std::ranges::binary_search( table.start_regions, region ) ) {
            m_regions.waiting[ region ].push_back( index );
        }
    }
    if( false == m_regions.waiting.empty() ) {
        m_regions.state = Loading;
    }
    // the snapshot to be put over the scenery was taken with these regions loaded after the start, in this order: they load so
    // again, so the tables of the scenery fill as they did then
    load_region_groups( snapshot::requested_region_groups() );
#ifdef WITH_LUA
    if( simulation::Lua.scripted() && false == m_regions.waiting.empty() ) {
        // the scripts find tracks, events and memory cells by name whenever they run, as in a scenery loaded whole
        WriteLog( "Logic regions: the scenery runs scripts, all its regions load at once (world.regions)" );
        load_waiting_regions();
    }
#endif
    load_start_vehicle_region();
    trimRegions();
}

namespace {

// whether a region of the logic loaded may be let go of again: world.regions.release, unless the scenery runs scripts, which may keep
// the addresses of tracks, events and memory cells
bool
regionsLetGo() {

#ifdef WITH_LUA
    if( simulation::Lua.scripted() ) {
        return false;
    }
#endif
    return Global.world_regions_release;
}

// what the regions made, once nothing loads later: their objects stay, for the state a snapshot put over the scenery gives them
// (state_serializer::release_restored()), their statements go
template <typename Made>
void
drop_statements( Made &Regions ) {

    for( auto &made : Regions | std::views::values ) {
        std::vector<std::size_t> {}.swap( made.statements );
    }
}

} // namespace

void
state_serializer::trimRegions() {

    if( m_regions.state == nullptr ) {
        // nothing loads later, and so nothing is let go of
        drop_statements( m_made );
        return;
    }
    std::vector<std::size_t> statements;
    for( auto const &[ region, indices ] : m_regions.waiting ) {
        statements.insert( statements.end(), indices.begin(), indices.end() );
    }
    auto const waiting { statements.size() };
    if( regionsLetGo() ) {
        // a region let go of loads anew from its statements
        for( auto const &[ region, made ] : m_made ) {
            statements.insert( statements.end(), made.statements.begin(), made.statements.end() );
        }
    }
    else {
        // no region is let go of, and so none loads anew from the statements it made
        drop_statements( m_made );
    }
    if( statements.empty() ) {
        WriteLog( "Logic regions: every region is loaded and none is let go of, the state of the load goes (world.regions)" );
        m_regions.state.reset();
        drop_statements( m_made );
        return;
    }
    auto &state { *m_regions.state };
    auto &table { state.replaytable };
    auto const whole { table.statements.size() };
    auto const tablebytes = []( std::size_t const Statements, std::size_t const Contexts, std::size_t const Indices ) {
        return static_cast<double>(
            Statements * sizeof( world_logic_cache::statement ) + Contexts * sizeof( world_logic_cache::context ) + Indices * ( sizeof( std::size_t ) + sizeof( std::uint64_t ) ) ) / 1048576.0; };
    auto const before { tablebytes( table.statements.capacity(), table.contexts.capacity(), 0 ) };
    auto const used { world_logic_cache::SegmentsInUse( table, state.segments.size(), statements ) };
    std::vector<std::size_t> sizes;
    sizes.reserve( state.segments.size() );
    std::ranges::transform( state.segments, std::back_inserter( sizes ), []( world_logic_cache::segment const &Segment ) { return Segment.Size(); } );
    state.kept = world_logic_cache::KeepStatements( table, std::move( statements ), sizes );
    std::vector<world_logic_cache::statement> {}.swap( table.statements );
    std::vector<world_logic_cache::context> {}.swap( table.contexts );
    // the temporary files of the tapes are named after the cache, and those an earlier run that crashed left go first
    auto const cachefile { FileOnDiskToWrite( world_logic_cache::file_name( Global.asCurrentSceneryPath, state.scenariofile, state.cachesettings ) ) };
    world_logic_cache::RemoveStaleTapeFiles( cachefile );
    auto const tapes { world_logic_cache::KeepSegments( state.segments, used, cachefile ) };
    // the reader read the bytes where they were: the next statement replayed opens its segment anew
    state.replaysegment = static_cast<std::size_t>( -1 );
    // the start is replayed: the order it was replayed in goes
    std::vector<std::size_t> {}.swap( state.order );
    WriteLog( std::format(
        "Logic regions: {} regions wait with {} statements (world.regions); kept for them and for the regions let go of: {} of {} "
        "statements, {:.1f} of {:.1f} MB of the table; of the tapes {:.1f} MB let go of, {:.1f} MB mapped from temporary files, {:.1f} MB "
        "left in memory",
        m_regions.waiting.size(), waiting, state.kept.indices.size(), whole,
        tablebytes( state.kept.statements.capacity(), state.kept.contexts.capacity(), state.kept.indices.capacity() ), before,
        static_cast<double>( tapes.dropped ) / 1048576.0, static_cast<double>( tapes.mapped ) / 1048576.0, static_cast<double>( tapes.held ) / 1048576.0 ) );
}

void
state_serializer::load_start_vehicle_region() {

    if( m_regions.state == nullptr ) {
        return;
    }
    auto const &table { m_regions.state->replaytable };
    auto const region { world_logic_cache::parked_vehicle_region( table, Global.local_start_vehicle ) };
    if( region == 0 ) {
        return;
    }
    if( auto const waiting { waiting_among( world_logic_cache::with_bound_regions( table, { region } ) ) }; false == waiting.empty() ) {
        WriteLog( std::format( "Logic regions: the region of the start vehicle \"{}\" loads at once (world.regions)", Global.local_start_vehicle ) );
        load_regions( waiting );
    }
}

void
state_serializer::load_region_groups( std::vector<std::vector<std::uint64_t>> const &Groups ) {

    for( auto const &group : Groups ) {
        if( auto const waiting { waiting_among( group ) }; false == waiting.empty() ) {
            load_regions( waiting );
        }
    }
}

void
state_serializer::load_launched_regions() {

    auto const &launches { simulation::Events.deferred_launches() };
    std::vector<std::uint64_t> launched;
    launched.reserve( launches.size() );
    std::ranges::copy( std::views::keys( launches ), std::back_inserter( launched ) );
    auto const waiting { world_logic_cache::LaunchRegions( m_regions.state->replaytable, std::move( launched ), m_regions.waiting ) };
    if( waiting.empty() ) {
        return;
    }
    WriteLog( std::format( "Logic regions: {} load for the events launched in them (world.regions)", waiting.size() ) );
    load_regions( waiting );
    // no vehicle may be near them: they stay as long as a region a vehicle left does
    auto const now { Timer::GetTime() };
    for( auto const region : waiting ) {
        m_regionseen[ region ] = now;
    }
}

std::vector<std::uint64_t>
state_serializer::waiting_among( std::vector<std::uint64_t> const &Regions ) const {

    std::vector<std::uint64_t> waiting;
    std::ranges::copy_if( Regions, std::back_inserter( waiting ), [ this ]( std::uint64_t const RegionId ) { return m_regions.waiting.contains( RegionId ); } );
    return waiting;
}

void
state_serializer::release_restored( std::map<std::uint64_t, region_release::region_state> States ) {

    // a region is let go of only while the regions may be let go of, and the state of the load is there to load it anew; otherwise it
    // stays loaded and gets the state the snapshot kept for it, below
    if( auto const *loadState { m_regions.state.get() }; loadState != nullptr && regionsLetGo() ) {
        auto const now { Timer::GetTime() };
        auto const &table { loadState->replaytable };
        for( auto const &[ region, state ] : States ) {
            // let go of with its group already, or not loaded
            if( m_made.contains( region ) ) {
                release_group( world_logic_cache::with_bound_regions( table, { region } ), now );
            }
        }
    }
    for( auto &[ region, state ] : States ) {
        if( auto const released { m_released.find( region ) }; released != m_released.end() ) {
            // what it kept when it was let go of in the session the snapshot was taken in
            released->second.state = std::move( state );
            continue;
        }
        auto const made { m_made.find( region ) };
        if( made == m_made.end() ) {
            continue;
        }
        // kept now by what points at it: its objects get the state, and the launches of its events kept for it run
        if( false == region_release::restore( state, made->second.objects ) ) {
            ErrorLog( std::format( "Logic regions: the region {:#x} of the snapshot made other objects than it let go of, its state is lost", region ) );
        }
        std::array const regions { region };
        simulation::Events.release_deferred( regions );
        WriteLog( std::format( "Logic regions: the region {:#x}, let go of when the snapshot was taken, stays loaded", region ) );
    }
}

void
state_serializer::load_waiting_regions() {

    if( m_regions.waiting.empty() ) {
        return;
    }
    std::vector<std::uint64_t> regions;
    regions.reserve( m_regions.waiting.size() );
    std::ranges::copy( std::views::keys( m_regions.waiting ), std::back_inserter( regions ) );
    load_regions( regions );
}

void
state_serializer::update_regions( double const Deltatime ) {

    if( m_regions.state == nullptr ) {
        return;
    }
    // the events launched in regions which wait run in the next frame, as in a scenery loaded whole, not once a vehicle comes near
    load_launched_regions();
    m_regions.sincecheck += Deltatime;
    if( m_regions.sincecheck < 1.0 ) {
        return;
    }
    m_regions.sincecheck = 0.0;
    std::vector<std::uint64_t> missing;
    for( auto const region : world_logic_cache::with_bound_regions( m_regions.state->replaytable, regions_around_vehicles() ) ) {
        if( m_regions.waiting.contains( region ) ) {
            missing.push_back( region );
        }
    }
    if( false == missing.empty() ) {
        load_regions( missing );
    }
    release_regions();
}

void
state_serializer::UpdateCameraRegions( glm::dvec3 const &Camera, double const RealTime ) {

    if( m_regions.state == nullptr ) {
        return;
    }
    m_regions.sinceCameraCheck += RealTime;
    if( m_regions.sinceCameraCheck < 1.0 ) {
        return;
    }
    m_regions.sinceCameraCheck = 0.0;
    auto const around { world_logic_cache::with_bound_regions( m_regions.state->replaytable, RegionsAround( Camera ) ) };
    if( auto const waiting { waiting_among( around ) }; false == waiting.empty() ) {
        load_regions( waiting );
    }
    auto const now { Timer::GetTime() };
    for( auto const region : around ) {
        m_regionseen[ region ] = now;
    }
}

namespace {

// how long a region of the logic stays loaded with no vehicle needing it [s of the simulation]; EU07_WORLD_RELEASE_AFTER gives another
// time, for checks
double
release_delay() {

    if( auto const *text { std::getenv( "EU07_WORLD_RELEASE_AFTER" ) }; text != nullptr ) {
        try {
            return std::max( 0.0, std::stod( text ) );
        }
        catch( std::exception const & ) {
            ErrorLog( std::format( "EU07_WORLD_RELEASE_AFTER \"{}\" is not a number of seconds", text ) );
        }
    }
    return 300.0;
}

} // namespace

void
state_serializer::release_regions() {

    if( false == regionsLetGo() ) {
        return;
    }
    auto const now { Timer::GetTime() };
    auto const &table { m_regions.state->replaytable };
    for( auto const region : world_logic_cache::with_bound_regions( table, regions_around_vehicles() ) ) {
        m_regionseen[ region ] = now;
    }
    auto const after { release_delay() };
    std::vector<std::uint64_t> due;
    for( auto const &[ region, made ] : m_made ) {
        if( made.objects.empty() ) {
            continue;
        }
        if( auto const seen { m_regionseen.find( region ) }; now - ( seen != m_regionseen.end() ? seen->second : 0.0 ) < after ) {
            continue;
        }
        if( auto const tried { m_regiontried.find( region ) }; tried != m_regiontried.end() && now - tried->second < after ) {
            continue;
        }
        due.push_back( region );
    }
    for( auto const region : due ) {
        if( false == m_made.contains( region ) ) {
            // let go of with its group already
            continue;
        }
        auto const group { world_logic_cache::with_bound_regions( table, { region } ) };
        auto const ready { std::ranges::all_of( group, [ this, &due ]( std::uint64_t const RegionId ) {
            return false == m_made.contains( RegionId ) || std::ranges::find( due, RegionId ) != due.end(); } ) };
        if( ready ) {
            release_group( group, now );
        }
    }
}

bool
state_serializer::release_group( std::vector<std::uint64_t> const &Group, double const Now ) {

    auto const started { std::chrono::steady_clock::now() };
    region_release::region_objects objects;
    std::vector<std::uint64_t> regions;
    for( auto const region : Group ) {
        if( auto const lookup { m_made.find( region ) }; lookup != m_made.end() ) {
            objects.append( lookup->second.objects );
            regions.push_back( region );
        }
    }
    if( regions.empty() ) {
        return false;
    }
    if( auto const reason { region_release::refusal( objects ) }; false == reason.empty() ) {
        for( auto const region : regions ) {
            m_regiontried[ region ] = Now;
        }
        // a consist parked in a region keeps it for good: it's told once, not at each try
        if( auto &told { m_regionrefused[ regions.front() ] }; told != reason ) {
            WriteLog( std::format( "Logic regions: {} kept (world.regions), as {}", regions.size(), reason ) );
            told = reason;
        }
        return false;
    }
    for( auto const region : regions ) {
        auto const &made { m_made[ region ] };
        auto &released { m_released[ region ] };
        released.state = region_release::keep( made.objects );
        released.births = region_release::births( made.objects );
        released.tally = region_release::tally( made.objects, released.births );
        released.statements = made.statements;
        released.chunked = made.chunked;
    }
    m_released[ regions.front() ].unbound = region_release::release( objects, regions.front() );
    for( auto const region : regions ) {
        m_regions.waiting[ region ] = m_released[ region ].statements;
        m_made.erase( region );
        m_regionseen.erase( region );
        m_regiontried.erase( region );
        m_regionrefused.erase( region );
    }
    WriteLog( std::format(
        "Logic regions: {} let go of (world.regions), {} tracks, {} events, {} memory cells, {} models in {} ms",
        regions.size(), objects.tracks.size(), objects.events.size(), objects.cells.size(), objects.models.size(),
        std::chrono::duration_cast<std::chrono::milliseconds>( std::chrono::steady_clock::now() - started ).count() ) );
    return true;
}

namespace {

// the geometry of the paths and the traction pieces added from the indices on, in the sections which made theirs already; the others
// make it with the rest of theirs when they are first drawn
void
create_added_geometry( std::size_t const Firstpath, std::size_t const Firsttraction ) {

    auto const &paths { simulation::Paths.sequence() };
    for( auto index { Firstpath }; index < paths.size(); ++index ) {
        // a path of a cell made in part is made by the cell (basic_section::GeometryMadeFor())
        if( auto &section { simulation::Region->section( paths[ index ]->location() ) }; section.GeometryMadeFor( *paths[ index ] ) ) {
            paths[ index ]->create_geometry( section.m_geometrybank );
        }
    }
    auto const &traction { simulation::Traction.sequence() };
    for( auto index { Firsttraction }; index < traction.size(); ++index ) {
        if( traction[ index ] == nullptr ) { continue; }
        if( auto &section { simulation::Region->section( traction[ index ]->location() ) }; section.GeometryMadeAt( traction[ index ]->location() ) ) {
            traction[ index ]->create_geometry( section.m_geometrybank );
        }
    }
}

// the layouts of the 3D sleepers worked out before the regions came hold no more: the tracks the regions made join the old ones, change
// their links and the cant at their ends, and run beside them. the beams of the old tracks near the new ones are laid anew
void
unsettle_added_tracks( std::size_t const Firstpath ) {

    track_sleepers::outdate_layouts();
    auto const &paths { simulation::Paths.sequence() };
    for( auto index { Firstpath }; index < paths.size(); ++index ) {
        track_sleepers::unsettle_around( *paths[ index ] );
    }
}

} // namespace

void
state_serializer::load_regions( std::vector<std::uint64_t> const &Regions ) {

    auto const started { std::chrono::steady_clock::now() };
    // world.planet: the statements go onto the body where the load put the rest of the scenery
    world_geometry::scenery_placement_scope const placed;
    std::vector<std::size_t> indices;
    for( auto const region : Regions ) {
        auto const lookup { m_regions.waiting.find( region ) };
        indices.insert( indices.end(), lookup->second.begin(), lookup->second.end() );
        m_regions.waiting.erase( lookup );
    }
    if( m_lateregions.has_value() ) {
        // a region let go of loading anew goes back to its places in the tables (region_release::settle()), as if it never left: only the
        // regions loaded for the first time make a group
        std::vector<std::uint64_t> first;
        std::ranges::copy_if( Regions, std::back_inserter( first ), [ this ]( std::uint64_t const RegionId ) { return false == m_released.contains( RegionId ); } );
        if( false == first.empty() ) {
            m_lateregions->push_back( std::move( first ) );
        }
    }
    std::ranges::sort( indices );
    // a statement the state no longer holds can't be replayed: it is left out, as its region couldn't load anew
    if( auto const lost { std::erase_if( indices, [ this ]( std::size_t const Index ) { return false == to_replay( *m_regions.state, Index ).has_value(); } ) }; lost > 0 ) {
        ErrorLog( std::format( "Bad logic regions: {} statements of the regions to load aren't kept any more, they are left out", lost ) );
    }
    // the consists after the rest, in the order of the tape, and only once the tracks of the regions are joined, as the firstinit of a
    // scenery comes before its trainsets: a vehicle placed back from the start of its track goes onto the track before it
    auto const consists { std::ranges::stable_partition( indices, [ this ]( std::size_t const Index ) {
        auto const replayed { to_replay( *m_regions.state, Index ) };
        return replayed.has_value() && false == replayed->item->vehicles; } ) };
    auto const firstconsist { static_cast<std::size_t>( consists.begin() - indices.begin() ) };
    auto const firstpath { simulation::Paths.sequence().size() };
    auto const firsttraction { simulation::Traction.sequence().size() };
    auto const firstevent { simulation::Events.sequence().size() };
    auto const firstcell { simulation::Memory.sequence().size() };
    auto const firstlaunchers { simulation::Events.launcher_counts() };
    // the thread laying out the sleepers reads the links of the tracks with no lock: it finishes what it's on and takes nothing new
    // while the old tracks are joined to the new ones
    track_sleepers::settle_background();
    for( auto const index : std::span { indices }.first( firstconsist ) ) {
        // a region let go of makes again only the objects it let go of, and its events named onstart don't run again
        auto const replayed { to_replay( *m_regions.state, index ) };
        auto const released { m_released.find( replayed.has_value() ? replayed->item->region : 0 ) };
        m_reloading = ( released != m_released.end() );
        m_reloadchunked = m_reloading && released->second.chunked;
        simulation::Events.quiet_start( m_reloading );
        replay_statement( *m_regions.state, index );
    }
    m_reloading = false;
    m_reloadchunked = false;
    simulation::Events.quiet_start( false );
    // what the end of a load does, for what the regions made, in the order it does it
    simulation::Paths.InitTracks( firstpath );
    simulation::Traction.InitTraction( firsttraction );
    catenary_scene_resolve();
    simulation::Events.InitEvents( firstevent, reloaded_events( Regions ) );
    simulation::Events.InitLaunchers( firstlaunchers );
    simulation::Memory.InitCells( firstcell );
    for( auto const index : std::span { indices }.subspan( firstconsist ) ) {
        replay_statement( *m_regions.state, index );
    }
    auto const [ rebornobjects, births ] { restore_released( Regions ) };
    // the models of the signals may have come with the regions. after the lights they were let go of with: a signal may show another
    // aspect by now
    simulation::Signals().LightMissing();
    simulation::Events.release_deferred( Regions );
    unsettle_added_tracks( firstpath );
    create_added_geometry( firstpath, firsttraction );
    // the level crossings near the tracks the regions made take them among their rails, and those which lost the memory cell of the
    // scenery get it back. ahead of settle(), which moves the tracks made anew from the end of the table of the paths
    simulation::Roadpoints.bind_added( firstpath );
    // what went by the places from the end of the tables on is done: the objects made anew go where they were
    region_release::settle( rebornobjects, births );
    if( false == regionsLetGo() ) {
        // no region is let go of, and so none loads anew from the statements it made
        drop_statements( m_made );
    }
    WriteLog( std::format(
        "Logic regions: {} loaded (world.regions), {} statements, {} tracks, {} events, {} memory cells in {} ms; {} regions left",
        Regions.size(), indices.size(), simulation::Paths.sequence().size() - firstpath, simulation::Events.sequence().size() - firstevent,
        simulation::Memory.sequence().size() - firstcell,
        std::chrono::duration_cast<std::chrono::milliseconds>( std::chrono::steady_clock::now() - started ).count(), m_regions.waiting.size() ) );
}

std::unordered_set<basic_event const *>
state_serializer::reloaded_events( std::vector<std::uint64_t> const &Regions ) const {

    std::unordered_set<basic_event const *> events;
    for( auto const region : Regions ) {
        if( false == m_released.contains( region ) ) {
            continue;
        }
        if( auto const made { m_made.find( region ) }; made != m_made.end() ) {
            events.insert( made->second.objects.events.begin(), made->second.objects.events.end() );
        }
    }
    return events;
}

std::pair<region_release::region_objects, region_release::region_births>
state_serializer::restore_released( std::vector<std::uint64_t> const &Regions ) {

    std::pair<region_release::region_objects, region_release::region_births> reborn;
    for( auto const region : Regions ) {
        auto const released { m_released.find( region ) };
        if( released == m_released.end() ) {
            continue;
        }
        if( auto const made { m_made.find( region ) }; made == m_made.end() || false == region_release::restore( released->second.state, made->second.objects ) ) {
            ErrorLog( std::format( "Logic regions: the region {:#x} loaded anew made other objects than it let go of, its state is lost", region ) );
        }
        else {
            made->second.chunked = released->second.chunked;
            reborn.first.append( made->second.objects );
            reborn.second.append( released->second.births );
        }
        for( auto *isolated : released->second.unbound ) {
            path_table::BindIsolated( isolated );
        }
        m_released.erase( released );
    }
    return reborn;
}

template <typename Table_, typename Item_>
bool
state_serializer::insert_named( Table_ &Table, Item_ *Item ) {

    // only the nodes which go into the region while their statement is read note their repeated names: the statements of the others
    // (roads, sweeps, junctions, road points, power sources, given their place after the load or none) are of the whole package
    constexpr bool notes {
        std::is_same_v<Item_, TTrack> || std::is_same_v<Item_, TTraction> || std::is_same_v<Item_, TMemCell>
        || std::is_same_v<Item_, sound_source> || std::is_same_v<Item_, TAnimModel> };
    auto const inserted { world_logic_cache::insert_noting(
        Table, Item, notes && m_recording != nullptr,
        [ this ]( Item_ const &Earlier, Item_ const &Later ) {
            m_recording->repeatednames.push_back( {
                "a repeated name", Later.name(),
                simulation::LogicRegionOf( Earlier.location() ),
                simulation::LogicRegionOf( Later.location() ) } );
        } ) };
    if( inserted ) {
        if constexpr( std::is_convertible_v<Item_ *, scene::basic_node const *> ) {
            note_statement( static_cast<scene::basic_node const *>( Item ) );
        }
        else {
            note_statement( Item );
        }
    }
    return inserted;
}

void
state_serializer::note_statement( void const *Node ) {

    if( m_recording != nullptr ) {
        // the statement being read is the next one of the table
        m_recording->nodestatements.try_emplace( Node, m_recording->statements.statements.size() );
    }
}

namespace {

// the tape of a load as it was recorded: its bytes, the files it was read from, where the outermost parser opened its includes on it, the
// file of the logic cache made of it and the start of the names of the files the shared segments it splits into go to
struct recorded_tape {
    std::string_view bytes;
    std::vector<std::string> const &files;
    std::vector<std::size_t> const &includes;
    std::string const &cachefile;
    std::string const &spillfiles;
};

// the tape split into segments, with the runs of statements taken over from another cache put in between. Logiccache: whether the run
// writes the logic cache, Sources: the files the cache depends on. returns: the reason of the failure, empty on success
std::string
split_recorded( deserializer_state &Loading, recorded_tape const &Tape, bool const Logiccache, std::vector<std::string> &Sources, std::vector<world_logic_cache::segment> &Segments ) {

    if( false == Loading.reusefailure.empty() ) {
        return Loading.reusefailure;
    }
    if( false == Loading.reusedruns.empty() ) {
        for( auto const &name : std::span { Loading.reused->files }.subspan( 1 ) ) {
            if( std::ranges::find( Sources, name ) == Sources.end() ) {
                Sources.push_back( name );
            }
        }
        return world_logic_cache::split_reused( {Tape.bytes, Tape.files, Tape.includes}, Loading.reusedruns, Loading.reused->segments, Loading.reused->statements, Loading.statements, Segments, Tape.spillfiles );
    }
    if( true == Logiccache ) {
        // the shared segments of the cache written before which are as they were (after an edit of another part of the scenery)
        // are taken over rather than made again, in the editor's compile
        auto const earlier { earlier_segments( Tape.cachefile, state_serializer::logic_cache_engine() ) };
        return world_logic_cache::split_tape( {Tape.bytes, Tape.files, Tape.includes}, Loading.statements, Segments, Tape.spillfiles, &earlier );
    }
    return {};
}

// what the log tells of the logic cache written
struct cache_counts {
    std::string folder; // of the shared segments
    std::size_t entries { 0 };
    std::size_t files { 0 };
    std::size_t bytes { 0 };
    std::string segments;
    std::size_t placedevents { 0 };
    std::size_t placedtrainsets { 0 };
    std::size_t placedisolated { 0 };
    std::size_t statements { 0 }; // recorded, with those the split left out
};

// notes the files of the logic cache just written, for the caches which go with it and for the end of --build-caches, and tells the log of it
void
note_written_cache( deserializer_state &Loading, std::string const &Cachefile, std::vector<world_logic_cache::segment> const &Segments, cache_counts const &Counts ) {

    // the source hash of the cache as it was written, which the cache of the shapes goes with
    Loading.logicsource = logicSource( Cachefile );
    Loading.cachefiles.emplace_back( Cachefile );
    for( auto const &part : Segments ) {
        if( part.shared != 0 ) {
            Loading.cachefiles.emplace_back( world_logic_cache::segment_file_name( Counts.folder, part.shared ) );
        }
    }
    std::set<std::uint64_t> regions;
    std::size_t packagewide { 0 };
    for( auto const &item : Loading.statements.statements ) {
        if( item.region == 0 ) { ++packagewide; }
        else { regions.insert( item.region ); }
    }
    WriteLog( std::format(
        "Logic cache written: \"{}\", {} entries from {} files, {} bytes ({}); {} statements in {} regions of 8192 m, {} of the whole package, {} changes of the transformations; "
        "{} pairs of regions bound by repeated names, events and references, in {}; {} events placed in the regions of their targets; "
        "{} consists standing with no driver placed in the regions of their tracks; {} isolated sections placed in the regions of their tracks",
        Cachefile, Counts.entries, Counts.files, Counts.bytes, Counts.segments, Loading.statements.statements.size(), regions.size(), packagewide, Loading.statements.contexts.size(),
        Loading.statements.bindings.size(), groups_text( world_logic_cache::bound_regions( Loading.statements ) ), Counts.placedevents, Counts.placedtrainsets, Counts.placedisolated ) );
    WriteLog( "Logic cache: " + bindings_text( Loading.bindingsources ) );
    log_taken_segments( Segments );
    if( false == Loading.reusedruns.empty() ) {
        std::size_t taken { 0 };
        for( auto const &run : Loading.reusedruns ) {
            taken += run.count;
        }
        WriteLog( std::format( "Logic cache: {} statements of {} includes taken over from \"{}\", not recorded", taken, Loading.reusedruns.size(), Loading.reusefile ) );
    }
    if( auto const leftout { Counts.statements - Loading.statements.statements.size() }; leftout > 0 ) {
        WriteLog( std::format( "Logic cache: {} statements of the shapes of the cache of the shapes left off its tapes (world.terrain)", leftout ) );
    }
}

// the scenery is loaded: its tape goes into the logic cache, to be replayed on the next load
void
write_logic_cache( deserializer_state &Loading ) {

    if( true == Loading.scratchpad.binary.terrainGaveWay ) {
        // world.terrain gave way to an included SBT file (include_binary_terrain()): the cache says so, as no cache of the shapes goes
        // with it, and that the load went on as without the key, with the default binary terrain file where there is one
        Loading.cachesettings.includedSbt = true;
        Loading.cachesettings.binary_terrain = Loading.scratchpad.binary.terrainClassic;
    }
    auto const cachefile { world_logic_cache::file_name( Global.asCurrentSceneryPath, Loading.scenariofile, Loading.cachesettings ) };
    // the events go with their targets, then what a load by regions starts with (world.regions), kept whether that is on or not
    bind_repeated_names( Loading );
    auto const placedevents { place_events( Loading ) };
    auto const placedtrainsets { place_trainsets( Loading ) };
    auto const placedisolated { bind_references( Loading ) };
    checkTrainsets( Loading );
    Loading.statements.start_regions = starting_regions( Loading );
    auto const entries { Loading.recorder.entries() };
    auto const files { Loading.recorder.files() };
    auto const includes { Loading.recorder.includes() };
    auto const bytes { Loading.recorder.finish() };
    // the tape recorded into its file is read from there, and the shared segments it splits into go to files of their own, so
    // that no copy of a tape of gigabytes is held in memory
    auto const writtenfile { FileOnDiskToWrite( cachefile ) };
    std::string error;
    std::optional<MappedFile> spilled;
    std::string_view tape { bytes };
    if( false == Loading.tapefile.empty() ) {
        Loading.tapestream->close();
        spilled.emplace( Loading.tapefile );
        tape = spilled->Bytes();
        if( Loading.tapestream->fail() || false == spilled->IsMapped() ) {
            error = std::format( "its tape couldn't be recorded into file \"{}\"", Loading.tapefile.string() );
        }
    }
    // the tape in segments: the runs of statements of the included files (the map) go into files shared by the scenarios
    std::vector<world_logic_cache::segment> segments;
    // what the packages are hashed with decides, not whether the shapes are still kept off the tape: a world.terrain load whose
    // included SBT file took over (terrainGaveWay) has them on its tape again, but its settings still say world.terrain
    if( true == error.empty() && true == world_source_write_asked() && false == Loading.cachesettings.terrain ) {
        // ahead of the split, which moves the statements of the table onto the tapes of the segments
        write_world_source( Loading, tape, files, includes, state_serializer::logic_cache_engine() );
    }
    else if( true == world_source_write_asked() && true == Loading.cachesettings.terrain ) {
        // the shapes kept off the tape leave the runs which hold them out of the packages, and the settings of the load aren't those
        // of a world.source load, which reads them, made without world.terrain
        WriteLog( "World source not written: the load keeps the shapes off its tape (world.terrain); --build-caches writes the packages in a pass without it" );
    }
    // the pass of --build-caches which writes the packages only: the logic cache is that of the run with world.terrain
    auto const logiccache { false == Global.test.world_source_only };
    auto const spillfiles { spilled.has_value() ? std::format( "{}.segment", Loading.tapefile.string() ) : std::string {} };
    // the files the cache depends on: those of the tape, and with includes taken over all those of the cache they come from but its
    // scenario file, as which of them the includes read isn't known
    auto sources { files };
    // the split leaves out the statements of the shapes of the cache of the shapes (world.terrain)
    auto const recordedstatements { Loading.statements.statements.size() };
    if( true == error.empty() ) {
        error = split_recorded( Loading, { tape, files, includes, writtenfile, spillfiles }, logiccache, sources, segments );
    }
    world_logic_cache::name_includes( segments, Loading.includekeys );
    if( true == error.empty() && true == logiccache ) {
        error = world_logic_cache::write_split( writtenfile, cache_folder( writtenfile ), segments, sources, state_serializer::logic_cache_engine(), Loading.cachesettings, Loading.statements );
    }
    auto const tapesize { tape.size() };
    auto const segmentstext { segments_text( segments ) };
    remove_segment_files( segments );
    // the file of the tape goes once it isn't mapped any more
    spilled.reset();
    if( false == Loading.tapefile.empty() ) {
        Loading.tapestream.reset();
        std::error_code ignored;
        std::filesystem::remove( Loading.tapefile, ignored );
        Loading.tapefile.clear();
    }
    if( false == error.empty() ) {
        ErrorLog( "Bad logic cache: \"" + cachefile + "\" couldn't be written: " + error );
        Loading.cachefailures.emplace_back( std::format( "{} couldn't be written: {}", cachefile, error ) );
    }
    else if( false == logiccache ) {
        WriteLog( "Logic cache not written: this pass of --build-caches writes the packages of the source only (--world-source-only)" );
    }
    else {
        note_written_cache( Loading, cachefile, segments, { cache_folder( writtenfile ), entries, files.size(), tapesize, segmentstext, placedevents, placedtrainsets, placedisolated, recordedstatements } );
    }
}

// whether the load leaves a binary version of the scenario files for future use
bool
writes_binary_terrain( deserializer_state const &Loading ) {

    return true == Global.file_binary_terrain
        && false == Global.treegenx_classic
        && false == Loading.partial
        && false == Loading.scratchpad.binary.terrain
        && false == Loading.scratchpad.binary.terrainBlocks
        && true == Loading.scratchpad.binary.terrain_textfiles.empty()
        && false == world_geometry::current_body().curved()
        && Loading.scenariofile != "$.scn"
        // a test run without the assets left the geometry out, the cache made of what it has would be missing it
        && false == Global.test.skip_assets()
        // a load with world.source doesn't read the file
        && false == Loading.scratchpad.worldSource;
}

// the signals which name what isn't there
void
report_signals() {

    for( auto const &[ signal, model ] : simulation::Signals().Missing() ) {
        ErrorLog( std::format( R"(Bad scenario: signal "{}" lights the model instance "{}", which doesn't exist)", signal, model ) );
    }
    for( auto const &[ signal, told ] : simulation::Signals().Untold() ) {
        ErrorLog( std::format( R"(Bad scenario: signal "{}" tells "{}" what it shows, which is no warning disc nor repeater)", signal, told ) );
    }
}

} // namespace

bool
state_serializer::deserialize_statements( deserializer_state &Loading, std::chrono::steady_clock::time_point const Started ) {

    auto &input { Loading.input };
    // where the statement begins on the tape being recorded, and where its first node went
    auto statementstart { Loading.recording ? Loading.recorder.position() : 0 };
    auto statementstate { Loading.recording ? Loading.recorder.last_state() : parser_tape::state {} };
    // the statement read after the includes of packages being made from their records waits for them
    std::string token { Loading.heldtoken.has_value() ? std::move( *Loading.heldtoken ) : input.getToken<std::string>() };
    Loading.heldtoken.reset();
    if( false == make_packages( Loading ) ) {
        Loading.heldtoken = std::move( token );
        return true;
    }
    while( false == token.empty() ) {

        world_logic_cache::context context;
        // the statement comes from a tape taken over in place of an include, and the runs of such so far, the read of its keyword
        // having begun one perhaps. its place on that tape is set as the tape recorded is split
        auto const reused { input.tapeIncluded() };
        auto const runs { Loading.reusedruns.size() };
        if( true == Loading.recording ) {
            simulation::Region->take_insert();
            context = transformations_of( Loading.scratchpad.location );
            m_statementmade = {};
        }
        deserialize_statement( Loading, token );

        if( true == Loading.recording ) {
            count_reused( Loading, reused, runs );
            world_logic_cache::statement item;
            item.offset = statementstart;
            item.start = statementstate;
            auto const location { scenery_location( simulation::Region->take_insert() ) };
            if( location.has_value() ) {
                item.region = world_logic_cache::statement_region( location->x, location->z );
            }
            item.context = Loading.statements.context_index( context );
            item.cachedShapes = m_statementmade.cachedShapes;
            Loading.statements.statements.push_back( item );
            Loading.surroundings.push_back( made_surroundings( token, location, context ) );
            if( token == "node" && m_statementmade.models == 1 && m_statementmade.namedTile != 0 ) {
                Loading.namedmodels.emplace_back( Loading.statements.statements.size() - 1, std::move( m_statementmade.name ), m_statementmade.namedTile );
            }
            statementstart = Loading.recorder.position();
            statementstate = Loading.recorder.last_state();
        }

        if( auto const timenow { std::chrono::steady_clock::now() }; std::chrono::duration_cast<std::chrono::milliseconds>( timenow - Started ).count() >= 200 ) {
            Application.set_progress( static_cast<float>( input.getProgress() ), static_cast<float>( input.getFullProgress() ) );
            return true;
        }

        token = input.getToken<std::string>();
        if( false == make_packages( Loading ) ) {
            Loading.heldtoken = std::move( token );
            Application.set_progress( static_cast<float>( input.getProgress() ), static_cast<float>( input.getFullProgress() ) );
            return true;
        }
    }
    return false;
}

bool
state_serializer::deserialize_continue(std::shared_ptr<deserializer_state> state) {
	cParser &Input = state->input;
	scene::scratch_data &Scratchpad = state->scratchpad;
    // the nodes inserted while the tape is recorded note the regions their repeated names bind, the ones made later don't
    class recording_scope {
    public:
        explicit recording_scope( deserializer_state *&Target ) : target { Target } {}
        recording_scope( recording_scope const & ) = delete;
        recording_scope &operator=( recording_scope const & ) = delete;
        ~recording_scope() { target = nullptr; }

    private:
        deserializer_state *&target;
    };
    recording_scope const recordingscope { m_recording };
    m_recording = ( state->recording ? state.get() : nullptr );
    class census_scope {
    public:
        explicit census_scope( scene::prefab_census::Census *&Target ) : target { Target } {}
        census_scope( census_scope const & ) = delete;
        census_scope &operator=( census_scope const & ) = delete;
        ~census_scope() { target = nullptr; }

    private:
        scene::prefab_census::Census *&target;
    };
    census_scope const censusscope { prefabCensus };
    prefabCensus = ( state->census.has_value() ? &*state->census : nullptr );

    // deserialize content from the provided input
	auto const timelast { std::chrono::steady_clock::now() };
    if( false == state->order.empty() ) {
        // the statements of the tape one by one, in the order asked for (EU07_WORLD_REPLAY_ORDER)
        if( true == deserialize_ordered( *state, timelast ) ) {
            return true;
        }
    }
    else if( true == deserialize_statements( *state, timelast ) ) {
        return true;
    }
    if( true == state->recordsloaded ) {
        world_load::Log( world_load::TakeCensus() );
    }

    if( false == Scratchpad.initialized ) {
        // manually perform scenario initialization
        deserialize_firstinit( Input, Scratchpad );
    }
    if( true == Global.test.world_reach_only ) {
        writePlanetReach( *state );
    }

    scene::Groups.close();
    scene::Layers.close();
    text_models_ahead::Stop();
    // the trees planted from here on (the editor) are made one by one
    treegenx::Loading( {} );
    // the free camera of a scenery which sets none starts at the zero of the scenery: at 0, 0, 0 of the world on the plane, as always,
    // and at the zero placed on the body otherwise, not at the middle of the body
    if( world_geometry::current_scenery_placement() != nullptr && Global.FreeCameraInit[ 0 ] == glm::dvec3 { 0.0 } ) {
        Global.FreeCameraInit[ 0 ] = world_geometry::scenery_point( glm::dvec3 { 0.0 } );
    }
    // what is made from here on is made from what was placed already
    world_geometry::clear_scenery_placement();
    Application.KeepLoadingScreen();

	if( writes_binary_terrain( *state ) ) {
		// if we didn't find usable binary version of the scenario files, create them now for future use
		// as long as the scenario file wasn't rainsted-created base file override.
		// NOTE: this is done only for the sceneries which don't refer to terrain files (.txtf, .btf). these get binary
		// versions of their terrain files instead, and a file holding all geometry of the scenery would only get in their way
        // ahead of the logic cache: a load which wrote the file leaves the cache to a load which reads it
		state->binaryTerrainWritten = Region->serialize( state->scenariofile );
	}
    if( true == Global.test.build_caches && ( true == state->binaryTerrainWritten || true == state->cachesettings.binary_terrain ) ) {
        state->binaryTerrain = FileOnDisk( scene::region_file_name( state->scenariofile ) );
    }
    if( true == state->binaryTerrainWritten && true == state->recording ) {
        // the caches stand for a load with the file the next load has: those recorded without it would be out of date at once, and the
        // ones already there (of a release package, made for a load with the file) are current for the next load
        WriteLog( "Logic cache not written: the binary terrain file of the scenery was written by this load, the cache is recorded by a load which reads it" );
        state->recording = false;
    }

    if( true == state->recording ) {
        write_logic_cache( *state );
        state->recording = false;
    }
    // the segments taken over, mapped from their temporary files, go
    state->reused.reset();
    Application.KeepLoadingScreen();

	scene::Groups.update_map();
	// the geometry of the tracks for the map is made when the map is first drawn (ui::map_panel)

	if( true == state->scratchpad.binary.terrainBlocks ) {
		// world.terrain: where the binary file of the scenery would be, before the roads and the sweeps make their shapes each load
		attachShapeCache( *state, shapeCacheEngine( logic_cache_engine() ), scene::height_layer::EngineHash( logic_cache_engine() ) );
		// logged with the cache of the shapes, or not at all
		state->census.reset();
		if( true == Global.gfx_terrain_far ) {
			// the height layer made with the cache of the shapes, now or before, drawn beyond the sections
			scene::FarTerrain().Open(
				scene::height_layer::FileName( Global.asCurrentSceneryPath, state->scenariofile, false == state->cachesettings.trainset_overrides.empty() ), scene::height_layer::EngineHash( logic_cache_engine() ), state->logicsource );
		}
	}
	Application.KeepLoadingScreen();
	// world.planet: the sections of the plane of the scenery the cache didn't put onto the body go there now, with what they hold
	Region->PlaceFlatSections();

    // with world.chunks: the tiles of the surroundings go to their cache file, and the ones around the camera are made. after the
    // binary file of the scenery is written, so that it holds what it holds without the key
    finish_chunks( FileOnDiskToWrite( scene::surroundings_file_name( Global.asCurrentSceneryPath, state->scenariofile ) ) );
    // the tiles of the surroundings of the packages of version 8 made from their records: the ring around the camera
    finish_surroundings( *this );
	Application.KeepLoadingScreen();

	// geometry of the roads is generated on each load instead of being kept in the binary terrain file,
	// so it's inserted in the region only after that file had its chance to be written
	simulation::Roads.create_geometry( Scratchpad );
	simulation::Junctions.create_geometry( Scratchpad );
	simulation::Roadpoints.create_geometry();
	simulation::TrackPoints.CreateModels();
	simulation::PowerLines.CreateGeometry();
	Application.KeepLoadingScreen();
	simulation::Sweeps.create_geometry( Scratchpad );
	Application.KeepLoadingScreen();

	// the shapes of the sections from the blocks of their cache (gfx.geometry.compact.cache), made now when it isn't current: with the
	// logic cache, once all the shapes are in place
	if( Global.gfx_geometry_compact_cache && ( state->logicsource != 0 ) && scene::shape_node::CompactGeometry() && ( false == state->scratchpad.binary.terrainBlocks ) ) {
		Region->AttachShapeBlocks(
			scene::shape_blocks::FileName( Global.asCurrentSceneryPath, state->scenariofile, false == state->cachesettings.trainset_overrides.empty() ), scene::shape_blocks::EngineHash( logic_cache_engine() ), state->logicsource );
	}

	keep_regions( state );
	// the regions left to load may hold the models which aren't there
	if( m_regions.waiting.empty() ) {
		report_signals();
	}
	load_cache::enable(false);
	files_opened_ahead::End();
	rememberStoredChecks(false);

	if( Scratchpad.skipped_road_vehicles > 0 ) {
		WriteLog( std::format( "test: {} road vehicles left out (test.roadtraffic)", Scratchpad.skipped_road_vehicles ) );
	}
	for( auto const &[ file, count ] : Scratchpad.origins_given_again ) {
		ErrorLog( std::format( R"(Bad scenario: file "{}" gives the place of its events once more within its origin, instead of 0 0 0: {} putvalues event(s) far from where they belong)", file, count ) );
	}

	return false;
}

void
state_serializer::deserialize_isolated( cParser &Input, scene::scratch_data & /*Scratchpad*/ ) {
    // first parameter specifies name of parent piece...
    auto const name { Input.getToken<std::string>() };
    // ...followed by list of its tracks
    std::vector<std::string> tracks;
    for( auto token { Input.getToken<std::string>() }; false == token.empty() && token != "endisolated"; token = Input.getToken<std::string>() ) {
        tracks.push_back( token );
    }
    LoadIsolated( name, tracks );
}

void
state_serializer::LoadIsolated( std::string const &Name, std::vector<std::string> const &Tracks ) {
    ++m_isolatedread;
    auto *groupowner { TIsolated::Find( Name ) };
    // the regions of its tracks, for the logic cache being recorded
    std::vector<std::uint64_t> regions;
    for( auto const &token : Tracks ) {
        auto *track { simulation::Paths.find( token ) };
        if( track != nullptr ) {
            track->AddIsolated( groupowner );
            regions.push_back( simulation::LogicRegionOf( track->location() ) );
        }
        else
            ErrorLog( "Bad scenario: track \"" + token + "\" not found" );
    }
    if( m_recording != nullptr && false == regions.empty() ) {
        // the statement being read is the next one of the table
        m_recording->isolatedstatements.emplace_back( m_recording->statements.statements.size(), std::move( regions ) );
    }
}

void
state_serializer::deserialize_area( cParser &Input, scene::scratch_data & /*Scratchpad*/ ) {
    // first parameter specifies name of parent piece...
    auto token { Input.getToken<std::string>() };
    auto *groupowner { TIsolated::Find( token ) };
    // ...followed by list of its children
    while( false == (token = Input.getToken<std::string>()).empty()
        && token != "endarea" ) {
        // bind the children with their parent
        auto *isolated { TIsolated::Find( token ) };
        isolated->parent( groupowner );
    }
}

// the checker of the records of its statement reads the same tokens: readTrainset() in world/worldsourcechecks.cpp
void
state_serializer::deserialize_assignment( cParser &Input, scene::scratch_data &Scratchpad ) {

    LoadAssignment( scenario_values::ReadAssignment( Input ), Scratchpad );
}

void
state_serializer::LoadAssignment( scenario_values::Assignment const &Values, scene::scratch_data &Scratchpad ) const {

    for( auto const &[ language, text ] : Values.texts ) {
        // the assignment is only shown to the player, so it's kept with its letters, in utf-8 as the user interface takes it
        Scratchpad.trainset.assignment.try_emplace( language, data_text_to_utf8( text ) );
    }
}

// the checker of the records of its statement reads the same tokens: readAtmo() in world/worldsourcechecks.cpp
void
state_serializer::deserialize_atmo( cParser &Input, scene::scratch_data & /*Scratchpad*/ ) {

    std::string where;
    auto const values { scenario_values::ReadAtmo( Input, where ) };
    scenario_values::ApplyAtmo( values, [ &where ]() { return where; } );
}

// the checker of the records of its statement reads the same tokens: readCamera() in world/worldsourcechecks.cpp
void
state_serializer::deserialize_camera( cParser &Input, scene::scratch_data & /*Scratchpad*/ ) {

    scenario_values::ApplyCamera( scenario_values::ReadCamera( Input ) );
}

// the checker of the records of its statement reads the same tokens: readSection<config_end>() in world/worldsourcechecks.cpp
void
state_serializer::deserialize_config( cParser &Input, scene::scratch_data & /*Scratchpad*/ ) {

    // config parameters (re)definition, but for what only eu07.ini sets: programs to run, connections, the sandbox of
    // the scripts (utilities/inionlysettings.h)
    Global.ConfigParse( Input, config_source::scenery );
    // nor does it turn on what the simple shading can't draw
    Global.LimitToSimpleShading();
    if( Global.test.enabled ) {
        // a scenery doesn't get to turn on what a test keeps off
        simulation::apply_test_mode_settings();
    }
}

// the checker of the records of its statement reads the same tokens: readSection<description_end>() in world/worldsourcechecks.cpp
void
state_serializer::deserialize_description( cParser &Input, scene::scratch_data & /*Scratchpad*/ ) {

    // legacy section, never really used;
    skip_until( Input, "enddescription" );
}

void
state_serializer::deserialize_event( cParser &Input, scene::scratch_data &Scratchpad ) {

    // GE#677: refactor event class and its de/serialization. do offset and rotation after deserialization is done
    auto *event = make_event( Input, Scratchpad );
    if( event == nullptr ) {
        // something went wrong at initial stage, move on
        skip_until( Input, "endevent" );
        return;
    }

    event->deserialize( Input, Scratchpad );
    add_event( event );
}

void
state_serializer::add_event( basic_event *event ) {

    if( m_recording != nullptr ) {
        // the statement being read is the next one of the table
        if( auto const [ entry, added ] { m_recording->eventstatements.try_emplace( event->name(), m_recording->statements.statements.size() ) }; false == added ) {
            if( entry->second != std::string::npos ) {
                // the first event of the name leads it
                m_recording->statements.repeated_events.emplace_back( event->name(), entry->second );
            }
            entry->second = std::string::npos;
        }
    }
    if( true == simulation::Events.insert( event ) ) {
        scene::Groups.insert( scene::Groups.handle(), event );
        scene::Layers.count( scene::Layers.handle(), scene::layer_item::event );
    }
    else {
        delete event;
    }
}

// the checker of the records of its statement reads the same tokens: readLua() in world/worldsourcechecks.cpp
void state_serializer::deserialize_lua( cParser &Input, scene::scratch_data & /*Scratchpad*/ )
{
       auto const values { scenario_values::ReadLua( Input ) };
       if( m_recording != nullptr ) {
           m_recording->luafiles.push_back( values.file );
       }
       LoadLua( values );
}

void state_serializer::LoadLua( scenario_values::Lua const &Values )
{
       m_luafiles.push_back( Values.file );
#ifdef WITH_LUA
       // the file is relative to the scenery folder, and stays inside it
       simulation::Lua.interpret(Global.asCurrentSceneryPath, Values.file);
#else
       ErrorLog(Values.file + ": lua scripts not supported in this build.");
#endif
}

// the checker of the records of its statement reads the same tokens: readFirstInit() in world/worldsourcechecks.cpp
void
state_serializer::deserialize_firstinit( cParser &Input, scene::scratch_data &Scratchpad ) {

    if( true == Scratchpad.initialized ) { return; }

    // scenery opened for editing: what the editor adds to the scenery files is kept ahead of the initialization
    scene::Layers.initialization( { Input.TokenBegin(), Input.TokenEnd() }, Input.InLayerFile() );
    LoadFirstInit( Scratchpad );
}

// the scene made of what the scenario defined so far, at FirstInit: the terrain, the tracks, the roads, the catenary, the events
void
state_serializer::LoadFirstInit( scene::scratch_data &Scratchpad ) {

    if( true == Scratchpad.initialized ) { return; }

    if( true == Scratchpad.binary.terrain ) {
        // at this stage it should be safe to import terrain from the binary scene file
        // TBD: postpone loading furter and only load required blocks during the simulation?
		if (false == Scratchpad.binary.terrain_included)
		{
			if (false == Region->deserialize(Scratchpad.name))
			{
				// the file looked whole to is_scene() but its content is damaged. the geometry it holds is missing from this
				// session, as the text definitions were skipped already. the file is the game's own copy of the text, so it
				// goes, and the next start loads the text and writes it anew
				Region->discard_scene(Scratchpad.name);
			}
		}
		else
		{
			// files named by terrain directives are loaded here rather than on the spot, as by this point
			// it's known whether all of them can be used. the list holds each file once
			for (auto const &terrainfile : Scratchpad.binary.terrain_files)
			{
				Region->deserialize(terrainfile, false);
			}
		}
			
    }
    // binary versions of terrain files only announce what they hold at this point, the sections of the scene load it when they need it.
    // scenery opened for editing gets it all at once, the editor works with complete geometry
    for( auto const &terrainfile : Scratchpad.binary.terrain_binaryfiles ) {
        scene::terrain_file::attach( terrainfile, *Region, false == Global.editor_session );
    }
    Scratchpad.binary.terrain_binaryfiles.clear();

    // ahead of what looks for the models by their names
    make_referred_models( Scratchpad.name );
    simulation::Paths.InitTracks();
    if( Global.track_check ) {
        simulation::Paths.CheckTracks();
    }
    // the buffer stops at the free ends the joining left
    simulation::Paths.InitBufferStops();
    // the roads tie up their own lanes where they gain or lose some, the junctions tie the lanes of the roads together,
    // what's left loose after that gets closed by the roads
    simulation::Roads.InitLanes();
    simulation::Junctions.InitJunctions();
    simulation::Roads.InitRoads();
    // crossings and traffic points go by the lanes, which are complete at this point
    simulation::Roadpoints.InitRoadpoints();
    // the points of the train protection lie on the tracks, which are complete at this point
    simulation::TrackPoints.Bind();
    // the catenary entries of the scenery files make their spans before these get tied together
    catenary_scene_loaded();
    // the catenary is joined as from the text, whose cells hold every model when it is: a load which streams the surroundings makes them
    // reach as far as the load of the text had them; that load notes how far they reach, for the packages it makes (world/tractionreach.h)
    if( simulation::StreamedTiles() != 0 ) {
        raise_traction_reach();
    }
    else {
        Scratchpad.tractionreach = simulation::Region->TractionCellReach();
    }
    simulation::Traction.InitTraction();
    catenary_scene_resolve();
    package_wide_catenary();
    // ahead of the events, which tell by its cell whether a reading of it is a signal to be scanned
    simulation::Signals().ShowAll();
    simulation::Events.InitEvents();
    simulation::Events.InitLaunchers();
    simulation::Memory.InitCells();

	if (!Scratchpad.time_initialized)
		init_time();

    Scratchpad.initialized = true;
}

void state_serializer::init_time() {
	// the scenery of a saved game is moved in time as it was then, whatever the clock of the system and the settings say now
	if( auto const offset { simulation::snapshot::requested_time_offset() }; offset.has_value() ) {
		Global.ScenarioTimeOffset = *offset;
		return;
	}
	auto const &time = simulation::Time.data();
	// the live weather is the weather of now: the clock of the scenario goes by the one of the system too
	if( ( true == Global.ScenarioTimeCurrent ) || live_weather::active() ) {
		// calculate time shift required to match scenario time with local clock
		auto const localtime = utc_tm( Global.starting_timestamp );
		Global.ScenarioTimeOffset = static_cast<float>( localtime.tm_hour * 60 + localtime.tm_min - ( time.wHour * 60 + time.wMinute ) ) / 60.f;
	}
	else if( false == std::isnan( Global.ScenarioTimeOverride ) ) {
		// scenario time override takes precedence over scenario time offset
		Global.ScenarioTimeOffset = (Global.ScenarioTimeOverride * 60 - ( time.wHour * 60 + time.wMinute ) ) / 60.f;
	}
}

void
state_serializer::deserialize_group( cParser & /*Input*/, scene::scratch_data & /*Scratchpad*/ ) {

    // a group of the scenery stands by itself, rather than being a part of the file it's in (e.g. made in the editor)
    scene::Groups.create( true );
}

void
state_serializer::deserialize_endgroup( cParser & /*Input*/, scene::scratch_data & /*Scratchpad*/ ) {

    scene::Groups.close();
}

// the checker of the records of its statement reads the same tokens: readSection<light_end>() in world/worldsourcechecks.cpp
void
state_serializer::deserialize_light( cParser &Input, scene::scratch_data & /*Scratchpad*/ ) {

    // legacy section, no longer used nor supported;
    skip_until( Input, "endlight" );
}

namespace {

// with world.regions, the draws of Random() a vehicle or a trainset makes as it loads come from an engine of its own, keyed by the
// name of the vehicle: which vehicles the regions loaded ahead of it, and whether it loads at the start or with its region later,
// don't change what it draws, nor what the others draw after it
class own_load_draws {
public:
    own_load_draws( std::string_view const Name, std::uint32_t const Phase ) {
        if( false == ( Global.world_binary && Global.world_regions ) ) { return; }
        // frame 0: the engines of the frames of the run (vehicle_table, event_manager) start at frame 1
        m_engine.seed[ 0 ] = own_draw_seed( 0, Phase );
        m_engine.seed[ 1 ] = own_draw_key( Name );
        m_previous = thread_lazy_random_engine();
        set_thread_lazy_random_engine( &m_engine );
        m_active = true;
    }
    ~own_load_draws() {
        if( m_active ) { set_thread_lazy_random_engine( m_previous ); }
    }
    own_load_draws( own_load_draws const & ) = delete;
    own_load_draws &operator=( own_load_draws const & ) = delete;

private:
    lazy_random_engine m_engine;
    lazy_random_engine *m_previous { nullptr };
    bool m_active { false };
};

// whether the Text with its ascii letters made lower case is the Keyword
bool lowered_equal( std::string_view const Text, std::string_view const Keyword ) {

    return std::ranges::equal( Text, Keyword, []( char const Left, char const Right ) {
        return ( ( Left >= 'A' && Left <= 'Z' ) ? static_cast<char>( Left - 'A' + 'a' ) : Left ) == Right; } );
}

// the ascii letters of the Text made lower case, as the parser gives the tokens
void lower_ascii( std::string &Text ) {

    for( auto &character : Text ) {
        if( character >= 'A' && character <= 'Z' ) { character = static_cast<char>( character - 'A' + 'a' ); }
    }
}

bool is_separator( char const Character ) {

    return Character == ' ' || Character == '\n' || Character == '\r' || Character == '\t' || Character == ';';
}

// the end of the token of the Text which begins at Begin; npos when it holds a quote or a mark of a comment
std::size_t token_end( std::string_view const Text, std::size_t const Begin ) {

    auto const size { Text.size() };
    auto position { Begin };
    while( position < size && false == is_separator( Text[ position ] ) ) {
        if( auto const character { Text[ position ] };
            character == '"'
         || ( character == '/' && position + 1 < size && ( Text[ position + 1 ] == '/' || Text[ position + 1 ] == '*' ) ) ) {
            return std::string_view::npos;
        }
        ++position;
    }
    return position;
}

// moves the parser past the next token equal to Token straight in the text, the way skip_until() gets there token by token,
// for the definitions a test run without the assets leaves out (the terrain, the decoration, the geometry of the switches in
// the files included with parameters). a tape being recorded for such a run gets only Token (cParser::skipUnrecorded). returns:
// false, the parser left where it was, if the text can't be taken that way (cParser::remainingTextToSkip()), or a quote, a block
// comment, an include directive, a comment mark in the middle of a token, or a parameter whose value could make up Token comes
// first: things the parser may take otherwise than as they're written
bool skip_text_until( cParser &Input, std::string_view const Token ) {

    std::vector<std::string const *> parameters;
    auto const text { Input.remainingTextToSkip( &parameters ) };
    // a token with a parameter in it becomes the value put in: it can be Token only if a value is a part of Token
    auto const parameterrisk { std::ranges::any_of( parameters, [ Token ]( std::string const *Parameter ) {
        auto value { *Parameter };
        lower_ascii( value );
        return Token.find( value ) != std::string_view::npos; } ) };
    auto const size { text.size() };
    std::size_t position { 0 };
    std::size_t linebreaks { 0 };
    while( position < size ) {
        auto const character { text[ position ] };
        if( is_separator( character ) ) {
            if( character == '\n' ) { ++linebreaks; }
            ++position;
            continue;
        }
        if( character == '/' && position + 1 < size && text[ position + 1 ] == '/' ) {
            // a line comment, up to the line break
            position = text.find( '\n', position );
            if( position == std::string_view::npos ) { return false; }
            continue;
        }
        auto const begin { position };
        position = token_end( text, begin );
        if( position == std::string_view::npos ) { return false; }
        auto const token { text.substr( begin, position - begin ) };
        if( lowered_equal( token, "include" )
         || ( parameterrisk && token.find( "(p" ) != std::string_view::npos ) ) {
            return false;
        }
        // the parser gives the tokens in lower case, which goes only for the ascii letters
        if( lowered_equal( token, Token ) ) {
            Input.skipTextUnrecorded( position, linebreaks, Token );
            return true;
        }
    }
    return false;
}

// the files a model is loaded from (TModel3d::LoadFromFile()) into the list of the files of the tape being recorded: the triangles of a
// 3d terrain model go into the cache of the shapes (world.terrain), so the cache follows the changes of its files as it follows the
// terrain files
void
recordModelFiles( cParser const &Input, std::string const &Model ) {

    for( auto const *extension : { ".t3d", ".e3d", ".ng3d" } ) {
        auto const file { Model + extension };
        auto const cased { FileCased( file ) };
        Input.recordFile( cased.empty() ? file : cased );
    }
}

// the shape read, for the census of the prefabs: the root template instance it comes from, what it looks like and where the loader
// puts it
void
noteShape( scene::prefab_census::Census &Census, cParser::TemplateInstance const &Root, scene::scratch_data const &Scratchpad, scene::shape_node const &Shape ) {

    auto const &data { Shape.data() };
    scene::prefab_census::Look const look { GfxRenderer->Material( data.material )->GetName(), data.rangesquared_min, data.rangesquared_max, data.lighting.diffuse, data.lighting.ambient, data.lighting.specular };
    scene::prefab_census::Placement const where {
        ( Scratchpad.location.offset.empty() ? glm::dvec3 { 0.0 } : Scratchpad.location.offset.top() ),
        Scratchpad.location.rotation,
        ( Scratchpad.location.scale.empty() ? glm::vec3 { 1.f } : Scratchpad.location.scale.top() ) };
    Census.Add( Root.number, Root.file, data.vertices, look, where );
}

// whether the shapes of the file are left out: all of them come from the binary version of the file, or it holds the geometry of
// the trackbeds of switches, which the simulator makes (a crude way to detect it)
bool
skipsShapes( scene::scratch_data const &Scratchpad, std::string_view const File ) {

    return true == Scratchpad.binary.terrain
        || ( true == Global.CreateSwitchTrackbeds
          && File.size() >= 15
          && File.starts_with( "scenery/zwr" )
          && File.ends_with( ".inc" ) );
}

// puts the shape into the region: File, the file it is written in, Root, the template instance it comes from (none for a shape of a
// record); the census of the prefabs counts it, if one is taken
void
placeTriangleShape( scene::shape_node Shape, scene::scratch_data &Scratchpad, std::string_view const File, cParser::TemplateInstance const &Root, scene::prefab_census::Census *Census ) {

    ++Scratchpad.binary.geometry_imported;
    if( Census != nullptr ) {
        noteShape( *Census, Root, Scratchpad, Shape );
    }
    if( true == Global.editor_session ) {
        Shape.source_file( scene::terrain_file::reference_of( std::string { File } ) );
    }
    if( true == Scratchpad.binary.terrain_heights ) {
        // the height layer is made of the shapes of the terrain files (world.terrain.heights)
        Shape.terrain( scene::height_layer::TerrainFile( File ) );
    }
    // world.terrain.prefabs: a shape of a template instance is noted for its prefab as it's placed
    Scratchpad.binary.templateShape = Scratchpad.binary.prefabs && ( Root.number != 0 );
    simulation::Region->insert(
        Shape,
        Scratchpad,
        true );
    Scratchpad.binary.templateShape = false;
}

// reads the shape of the node and puts it in the region; the census of the prefabs counts it, if one is taken
void
importTriangleShape( cParser &Input, scene::scratch_data &Scratchpad, scene::node_data const &Nodedata, material_handle &Material, scene::prefab_census::Census *Census ) {

    auto shape { scene::shape_node().import_from( Input, Nodedata ) };
    Material = shape.data().material;
    placeTriangleShape( std::move( shape ), Scratchpad, Input.Name(), Input.RootTemplate(), Census );
}

// reads the shape of the node and puts it in the region. with world.terrain it goes from there into the cache of the shapes, and the
// tape being recorded gets only the end of the node; the replay of that tape passes over it, as the shape comes from the cache. the
// logic cache leaves the statement out altogether (world_logic_cache::split_tape)
void
readTriangleShape( cParser &Input, scene::scratch_data &Scratchpad, scene::node_data const &Nodedata, material_handle &Material, scene::prefab_census::Census *Census ) {

    if( ( true == Scratchpad.binary.terrainBlocks ) && Input.replaying() ) {
        Input.SkipUntil( "endtri" );
        return;
    }
    if( true == Scratchpad.binary.terrainBlocks ) {
        Input.ReadUnrecorded( "endtri", [ &Input, &Scratchpad, &Nodedata, &Material, Census ]() { importTriangleShape( Input, Scratchpad, Nodedata, Material, Census ); } );
    }
    else {
        importTriangleShape( Input, Scratchpad, Nodedata, Material, Census );
    }
}

} // namespace

namespace {

// the tree of TreeGenX a classic tree placed as a model is drawn as (treegenx.classicmodels). none in a scenery opened for editing,
// whose files are written from its instances, and for an instance with a name, which the events may ask for
std::optional<trees::placement>
classicModelTree( scene::node_data const &Nodedata, std::string_view const Model, std::string_view const Skin, float const HeightScale, glm::dvec3 const &Local ) {

    if( false == Global.treegenxClassicModels || Nodedata.layer != null_handle || false == Nodedata.name.empty() || Nodedata.range_min < 0.0 ) {
        return std::nullopt;
    }
    return trees::ClassicModelTree( Model, Skin, HeightScale, Local.x, Local.z, trees::pool_settings {} );
}

// gives the instance the model of the tree in place of its own, at the turn it has. Twin: an instance of that model, if there's one.
// returns: false with the instance left as it was where the model isn't there and can't be made
bool
loadTree( TAnimModel &Instance, trees::placement const &Tree, TAnimModel const *Twin ) {

    auto const model { Tree.model.model() };
    if( Twin == nullptr && TModelsManager::GetModel( model, false, false, 0, true ) == nullptr ) { return false; }
    Instance.Load( model, "none", Twin, nullptr, nullptr, true );
    Instance.Scale( Tree.scale );
    Instance.Angles( Instance.Angles() + glm::vec3 { 0.f, Tree.yaw, 0.f } );
    return true;
}

} // namespace

namespace {

// where the entries of the scenario open at the moment go: the zero of the scenery with no origin given
glm::dvec3
scenery_offset( scene::scratch_data const &Scratchpad ) {

    return Scratchpad.location.offset.empty() ? glm::dvec3 { 0.0 } : Scratchpad.location.offset.top();
}

} // namespace

bool
state_serializer::read_vehicle( node_statement const &Node ) {

    if( m_recording != nullptr && true == Node.scratchpad.trainset.is_open ) {
        // the statement being read is the next one of the table
        m_recording->trainsets.AddVehicle( m_recording->statements.statements.size() );
    }
    auto *vehicle { deserialize_dynamic( Node.input, Node.scratchpad, Node.data ) };
    // vehicle import can potentially fail
    if( vehicle == nullptr ) { return false; }
    AddVehicle( *vehicle, [ &Node ]() { return Node.input.Place( Node.line ); } );
    return true;
}

bool
state_serializer::read_track( node_statement const &Node ) {

    track_reading::Statement statement;
    static_cast<void>( track_reading::Read( Node.input, statement ) );
    auto const *path { LoadTrack( statement, Node.data, Node.scratchpad, [ &Node ]() { return Node.input.Place( Node.line ); } ) };
    if( path == nullptr ) { return false; }
    scene::Layers.track( path, { Node.begin, Node.input.TokenEnd() } );
    return true;
}

bool
state_serializer::read_road( node_statement const &Node ) {

    track_reading::Path axis;
    track_reading::ReadPath( Node.input, axis );
    auto const entries { node_entries::Read( Node.input, node_entries::RoadProperties, "endroad" ) };
    auto const *road { LoadRoad( axis, entries, Node.data, Node.scratchpad, [ &Node ]() { return Node.input.Place( Node.line ); } ) };
    scene::Layers.track( road, { Node.begin, Node.input.TokenEnd() } );
    return true;
}

bool
state_serializer::read_catenary_node( node_statement const &Node ) {

    // the names are referred to by the other entries as they're written, the parser gives them in lower case
    auto name { Node.data.name };
    if( false == Node.header.empty() ) {
        std::array<std::string_view, 4> words;
        auto const breaks { std::string_view { "\n\r\t ;" } };
        std::size_t position { 0 };
        for( auto &word : words ) {
            position = std::min( Node.header.find_first_not_of( breaks, position ), Node.header.size() );
            auto const end { std::min( Node.header.find_first_of( breaks, position ), Node.header.size() ) };
            word = Node.header.substr( position, end - position );
            position = end;
        }
        auto lower { std::string { words[ 2 ] } };
        std::ranges::transform( lower, lower.begin(), []( unsigned char const C ) { return static_cast<char>( std::tolower( C ) ); } );
        auto type { std::string { words[ 3 ] } };
        std::ranges::transform( type, type.begin(), []( unsigned char const C ) { return static_cast<char>( std::tolower( C ) ); } );
        if( false == name.empty() && lower == name && type == Node.data.type ) {
            name = words[ 2 ];
        }
    }
    auto const offset { scenery_offset( Node.scratchpad ) };
    std::array<double, 3> const shift { offset.x, offset.y, offset.z };
    catenary_scene_node( Node.input, Node.data.type, Node.data.range_max, Node.data.range_min, name, catenary_file( Node.input ), shift.data() );
    package_wide_catenary();
    return true;
}

bool
state_serializer::read_sweep( node_statement const &Node ) {

    sweep_reading::Statement statement;
    static_cast<void>( sweep_reading::Read( Node.input, statement ) );
    for( auto const &token : statement.unknown ) {
        ErrorLog( "Bad sweep: unknown property \"" + token + "\" of \"" + Node.data.name + "\" in file \"" + Node.input.Name() + "\"" );
    }
    auto const *sweep { LoadSweep( statement, Node.data, Node.scratchpad, [ &Node ]() { return Node.input.Place( Node.line ); } ) };
    scene::Layers.track( sweep, { Node.begin, Node.input.TokenEnd() } );
    return true;
}

bool
state_serializer::read_junction( node_statement const &Node ) {

    glm::dvec3 centre { 0.0 };
    Node.input.getTokens( 3 );
    Node.input >> centre.x >> centre.y >> centre.z;
    auto const entries { node_entries::Read( Node.input, node_entries::JunctionProperties, "endjunction" ) };
    auto const *node { LoadJunction( centre, entries, Node.data, Node.scratchpad, [ &Node ]() { return Node.input.Place( Node.line ); } ) };
    scene::Layers.track( node, { Node.begin, Node.input.TokenEnd() } );
    return true;
}

bool
state_serializer::read_roadpoint( node_statement const &Node ) {

    // level crossing, or a point where road vehicles appear or are taken away
    roadpoint_reading::Statement statement;
    roadpoint_reading::Read( Node.input, Node.data.type, roadpoint_reading::Label( Node.data.type, Node.data.name ), statement );
    auto const *point { LoadRoadPoint( statement, Node.data, Node.scratchpad, [ &Node ]() { return Node.input.Place( Node.line ); } ) };
    scene::Layers.track( point, { Node.begin, Node.input.TokenEnd() } );
    return true;
}

bool
state_serializer::read_trackpoint( node_statement const &Node ) {

    // a point of the train protection on a track: an SHP resonator, a balise
    std::vector<std::string> problems;
    auto definition { ReadTrackPoint( Node.input, problems ) };
    auto const *point { LoadTrackPoint( std::move( definition ), problems, Node.data, Node.scratchpad, [ &Node ]() { return Node.input.Place( Node.line ); } ) };
    scene::Layers.track( point, { Node.begin, Node.input.TokenEnd() } );
    return true;
}

bool
state_serializer::read_powerline( node_statement const &Node ) {

    // a conductor of a power line hung from point to point (world/powerline_line.h)
    powerline::LineDefinition definition;
    std::string error;
    static_cast<void>( powerline::ReadLine( Node.input, scenery_offset( Node.scratchpad ), definition, error ) );
    auto const end { Node.input.Place( Node.input.Line() ) };
    auto const *line { LoadPowerLine( std::move( definition ), error, Node.data, Node.scratchpad, [ &Node ]() { return Node.input.Place( Node.line ); }, end ) };
    if( line == nullptr ) { return false; }
    scene::Layers.track( line, { Node.begin, Node.input.TokenEnd() } );
    return true;
}

bool
state_serializer::read_powerpole( node_statement const &Node ) {

    // a pole of a power line, showing the model the editor made of it (world/powerline_poleentry.h)
    powerline::PoleEntry definition;
    std::string error;
    static_cast<void>( powerline::ReadPole( Node.input, scenery_offset( Node.scratchpad ), definition, error ) );
    auto const end { Node.input.Place( Node.input.Line() ) };
    auto const *pole { LoadPowerPole( definition, error, Node.data, Node.scratchpad, [ &Node ]() { return Node.input.Place( Node.line ); }, end ) };
    if( pole == nullptr ) { return false; }
    scene::Layers.track( pole, { Node.begin, Node.input.TokenEnd() } );
    return true;
}

bool
state_serializer::read_traction( node_statement const &Node ) {

    // traction loading is optional
    if( false == Global.bLoadTraction ) {
        skip_until( Node.input, "endtraction" );
        return false;
    }
    traction_reading::Statement statement;
    static_cast<void>( traction_reading::Read( Node.input, scenery_offset( Node.scratchpad ), statement ) );
    auto const *traction { LoadTraction( statement, Node.data, Node.scratchpad, [ &Node ]() { return Node.input.Place( Node.line ); } ) };
    scene::Layers.track( traction, { Node.begin, Node.input.TokenEnd() } );
    return true;
}

bool
state_serializer::read_tractionpowersource( node_statement const &Node ) {

    // traction loading is optional
    if( false == Global.bLoadTraction ) {
        skip_until( Node.input, "end" );
        return false;
    }
    traction_reading::PowerSource source;
    static_cast<void>( traction_reading::ReadPowerSource( Node.input, source ) );
    static_cast<void>( LoadPowerSource( source, Node.data, Node.scratchpad, [ &Node ]() { return Node.input.Place( Node.line ); } ) );
    return true;
}

bool
state_serializer::read_model( node_statement const &Node ) {

    if( true == Global.test.skip_assets() && ( Node.data.range_min < 0.0 || true == Node.data.name.empty() ) ) {
        // 3d terrain and decoration, which a test run without the assets (test.noassets) leaves out, see deserialize_models()
        if( false == skip_text_until( Node.input, "endmodel" ) ) {
            skip_until( Node.input, "endmodel" );
        }
        return true;
    }
    if( Node.data.range_min < 0.0 ) {
        // 3d terrain. model import can potentially fail
        if( false == readTerrainModel( Node.input, Node.scratchpad, Node.data ) ) { return false; }
    }
    else {
        // regular instance of 3d mesh
        glm::dvec3 local { 0.0 };
        auto *instance { deserialize_model( Node.input, Node.scratchpad, Node.data, &local ) };
        // model import can potentially fail
        if( instance == nullptr ) { return false; }
        if( instance->Model() != nullptr ) {
            if( auto const tree { classicModelTree( Node.data, instance->Model()->NameGet(), instance->exportedSkin(), instance->Scale().y, local ) }; tree.has_value() ) {
                static_cast<void>( loadTree( *instance, *tree, nullptr ) );
            }
        }

        insert_model( instance, local, [ &Node ]() { return Node.input.Place( Node.line ); }, { Node.begin, Node.input.TokenEnd() } );
    }
    return true;
}

bool
state_serializer::read_triangles( node_statement const &Node ) {

    if( true == Global.test.skip_assets() ) {
        // the terrain and other static geometry, which a test run without the assets (test.noassets) leaves out
        if( false == skip_text_until( Node.input, "endtri" ) ) {
            skip_until( Node.input, "endtri" );
        }
        return true;
    }
    auto const skip { skipsShapes( Node.scratchpad, Node.input.Name() ) };

    material_handle material { null_handle };
    if( false == skip ) {
        readTriangleShape( Node.input, Node.scratchpad, Node.data, material, prefabCensus );
        // with world.terrain the shape went to the cache of the shapes: the statement is left off the logic cache
        m_statementmade.cachedShapes = ( m_recording != nullptr ) && Node.scratchpad.binary.terrainBlocks;
    }
    else {
        if( true == Node.scratchpad.binary.terrain ) {
            ++Node.scratchpad.binary.geometry_skipped;
        }
        if( Node.data.layer != null_handle && Node.input.InLayerFile() ) {
            // the editor wants to know the material even of the shapes which come from the binary terrain
            auto token { Node.input.getToken<std::string>() };
            if( token == "material" ) {
                skip_until( Node.input, "endmaterial" );
                token = Node.input.getToken<std::string>();
            }
            replace_slashes( token );
            material = GfxRenderer->Fetch_Material( token );
        }
        if( true == Node.scratchpad.binary.terrain ) {
            Node.input.SkipUntil( "endtri" );
        }
        else {
            // the geometry of the switches is left out by a setting the logic cache doesn't follow, so its tape keeps it whole
            skip_until( Node.input, "endtri" );
        }
    }
    if( Node.data.layer != null_handle && Node.input.InLayerFile() ) {
        scene::Layers.shape( material, { Node.begin, Node.input.TokenEnd() } );
    }
    return true;
}

bool
state_serializer::read_lines( node_statement const &Node ) {

    if( true == Global.test.skip_assets() ) {
        if( false == skip_text_until( Node.input, "endline" ) ) {
            skip_until( Node.input, "endline" );
        }
        return true;
    }
    if( false == Node.scratchpad.binary.terrain ) {

        scene::node_words::LinesSource source;
        scene::node_words::ReadLines( Node.input, source );
        LoadLines( source, Node.data, Node.scratchpad, Node.input.Place( Node.input.Line() - 1 ) );
    }
    else {
        // all lines were already loaded from the binary version of the file
        ++Node.scratchpad.binary.geometry_skipped;
        Node.input.SkipUntil( "endline" );
    }
    return true;
}

bool
state_serializer::read_memcell( node_statement const &Node ) {

    auto *memorycell { deserialize_memorycell( Node.input, Node.scratchpad, Node.data ) };
    add_memorycell( memorycell, Node.input.Place( Node.line ), { Node.begin, Node.input.TokenEnd() } );
    return true;
}

bool
state_serializer::read_signal( node_statement const &Node ) {

    deserialize_signal( Node.input, Node.scratchpad, Node.data, Node.line );
    return true;
}

bool
state_serializer::read_eventlauncher( node_statement const &Node ) {

    auto *eventlauncher { deserialize_eventlauncher( Node.input, Node.scratchpad, Node.data ) };
    add_eventlauncher( eventlauncher, Node.input.Place( Node.line ), { Node.begin, Node.input.TokenEnd() } );
    return true;
}

bool
state_serializer::read_sound( node_statement const &Node ) {

    auto *sound { deserialize_sound( Node.input, Node.scratchpad, Node.data ) };
    add_sound( sound, Node.input.Place( Node.line ) );
    return true;
}

void
state_serializer::deserialize_node( cParser &Input, scene::scratch_data &Scratchpad ) {

    using node_reader = bool ( state_serializer::* )( node_statement const & );
    static std::unordered_map<std::string, node_reader, transparent_string_hash, std::equal_to<>> const nodereaders {
        { "dynamic", &state_serializer::read_vehicle },
        { "track", &state_serializer::read_track },
        { "road", &state_serializer::read_road },
        { "suspension", &state_serializer::read_catenary_node },
        { "chain", &state_serializer::read_catenary_node },
        { "gantry", &state_serializer::read_catenary_node },
        { "anchor", &state_serializer::read_catenary_node },
        { "earthing", &state_serializer::read_catenary_node },
        { "disconnector", &state_serializer::read_catenary_node },
        { "substation", &state_serializer::read_catenary_node },
        { "sweep", &state_serializer::read_sweep },
        { "junction", &state_serializer::read_junction },
        { "trackpoint", &state_serializer::read_trackpoint },
        { "powerline", &state_serializer::read_powerline },
        { "powerpole", &state_serializer::read_powerpole },
        { "traction", &state_serializer::read_traction },
        { "tractionpowersource", &state_serializer::read_tractionpowersource },
        { "model", &state_serializer::read_model },
        { "triangles", &state_serializer::read_triangles },
        { "triangle_strip", &state_serializer::read_triangles },
        { "triangle_fan", &state_serializer::read_triangles },
        { "lines", &state_serializer::read_lines },
        { "line_strip", &state_serializer::read_lines },
        { "line_loop", &state_serializer::read_lines },
        { "memcell", &state_serializer::read_memcell },
        { "signal", &state_serializer::read_signal },
        { "eventlauncher", &state_serializer::read_eventlauncher },
        { "sound", &state_serializer::read_sound } };

    auto const inputline = Input.Line(); // cache in case we need to report error
    auto const sourcebegin = Input.TokenBegin(); // location of the node definition, for scenery opened for editing

    scene::node_data nodedata;
    nodedata.layer = scene::Layers.handle();
    if( ( nodedata.layer != null_handle ) && ( false == Input.InLayerFile() ) ) {
        // defined by a template, or by something else which isn't a scenery layer file
        nodedata.instance = ( scene::Layers.instance() != 0 ? scene::Layers.instance() : scene::untracked_instance );
    }
    // a run of plain model instances is taken straight from the text, instead of token by token
    if( true == deserialize_models( Input, Scratchpad, nodedata, inputline, sourcebegin ) ) { return; }
    // the text of the header as written, for the entries which need the case of their names: its four words (also when the
    // parser records or replays a tape, utilities/parsertape.h)
    auto const header { Input.headerText( 4 ) };
    // common data and node type indicator
    Input.getTokens( 4 );
    Input
        >> nodedata.range_max
        >> nodedata.range_min
        >> nodedata.name
        >> nodedata.type;
    if( m_recording != nullptr ) {
        // shapes and lines, for the source of the world format, see made_surroundings()
        m_statementmade.geometry = ( nodedata.type.starts_with( "triangle" ) || nodedata.type.starts_with( "line" ) );
    }
    if( m_tilemade != nullptr && nodedata.type != "model" && false == nodedata.type.starts_with( "triangle" ) && false == nodedata.type.starts_with( "line" ) ) {
        // a node of a tile of the surroundings other than a model instance or shapes (3d terrain is made into shapes too, which go with the
        // tile: basic_region::OwnShapes()) stays in the scene
        m_tilemade->stays = true;
    }
    nodedata.name = NodeName( std::move( nodedata.name ) );
    // type-based deserialization. not elegant but it'll do
    node_statement const node { Input, Scratchpad, nodedata, inputline, sourcebegin, header };
    if( roadpoint_node::is_keyword( nodedata.type ) ) {
        if( false == read_roadpoint( node ) ) { return; }
    }
    else if( auto const reader { nodereaders.find( nodedata.type ) }; reader != nodereaders.end() && false == ( this->*reader->second )( node ) ) {
        // a node which failed to load isn't counted
        return;
    }

    if( nodedata.layer != null_handle ) {
        using enum scene::layer_item;
        // scenery opened for editing: keep count of what the scenery file contains
        static std::unordered_map<std::string, scene::layer_item, transparent_string_hash, std::equal_to<>> const itemtypes {
            { "dynamic", vehicle },
            { "track", track },
            { "road", track },
            { "junction", track },
            { "crossing", track },
            { "spawn", track },
            { "despawn", track },
            { "crosswalk", track },
            { "trackpoint", track },
            { "traction", traction },
            { "tractionpowersource", powersource },
            { "model", model },
            { "triangles", shape },
            { "triangle_strip", shape },
            { "triangle_fan", shape },
            { "lines", lines },
            { "line_strip", lines },
            { "line_loop", lines },
            { "memcell", memcell },
            { "eventlauncher", launcher },
            { "sound", sound } };
        auto const lookup { itemtypes.find( nodedata.type ) };
        if( lookup != itemtypes.end() ) {
            scene::Layers.count(
                nodedata.layer,
                // models with negative minimum range are 3d terrain, converted to shapes
                ( lookup->second == scene::layer_item::model && nodedata.range_min < 0.0 ) ?
                    scene::layer_item::shape :
                    lookup->second );
        }
    }
}

namespace {

// the sources of smoke the model of the instance has
void
insert_smoke( TAnimModel const *Instance ) {

    if( Instance->Model() == nullptr ) { return; }
    for( auto const &[ sourcename, offset ] : Instance->Model()->smoke_sources() ) {
        particles().insert(
            sourcename,
            Instance,
            offset );
    }
}

} // namespace

// makes model instance defined by a scenery file a part of the simulation, or with world.chunks puts it into a tile of the
// surroundings and deletes it. returns: whether the instance is a part of the simulation now
bool
state_serializer::insert_model( TAnimModel *Instance, glm::dvec3 const &Local, function_ref<std::string()> const Place, scene::source_span const &Span ) {

    if( m_recording != nullptr ) {
        // where the source of the world format puts the statement, see made_surroundings()
        ++m_statementmade.models;
        if( m_statementmade.models == 1 && true == surroundings_instance( *Instance ) ) {
            m_statementmade.tile = world_source::surroundings_tile( Local.x, Local.z );
        }
        else if( m_statementmade.models == 1 && true == named_surroundings_instance( *Instance ) ) {
            m_statementmade.namedTile = world_source::surroundings_tile( Local.x, Local.z );
            m_statementmade.name = Instance->name();
        }
    }
    // a named instance of the logic the streaming makes: into the tables, with what the events set of it while it wasn't made
    auto const streamednamed { m_tilemade != nullptr && false == Instance->name().empty() && world_load::Streamed( Instance->name() ) };
    if( m_tilemade != nullptr && false == streamednamed ) {
        // a tile of the surroundings being made by the streaming: its instances go into the region alone, their names into no table, to be
        // let go of with it. an instance of another kind stays as one of the scenery file does
        if( true == tile_instance( *Instance ) ) {
            simulation::Region->insert( Instance );
            m_tilemade->models.push_back( Instance );
            return true;
        }
        if( true == keptPart( Instance ) ) { return false; }
    }
    else if( streamednamed && false == plain_model( *Instance ) && true == keptPart( Instance ) ) {
        return false;
    }
    if( true == chunk_instance( *Instance, Local ) || ( m_reloadchunked && chunk_candidate( *Instance ) ) ) {
        // a region loaded with the scenery and let go of keeps its plain instances in the tiles when it loads anew
        delete Instance;
        return false;
    }

    insert_smoke( Instance );
    if( false == insert_named( simulation::Instances, Instance ) ) {
        ErrorLog(std::format(R"(Bad scenario: duplicate 3d model instance name "{}" defined in {})", Instance->name(), Place()));
    }
    scene::Groups.insert( scene::Groups.handle(), Instance );
    simulation::Region->insert( Instance );
    scene::Layers.track( Instance, Span, Instance->Angles(), Instance->Scale() );
    // the lookup by uuid serves the scenery editor. it's filled only for a scenery opened for editing, as with a lot
    // of instances it takes more time than everything else done for an instance put together
    if( true == Global.editor_session ) {
        scene::Hierarchy[ Instance->uuid.to_string() ] = Instance;
    }
    if( streamednamed ) {
        kept_models::ApplyKeptModel( *Instance );
        // smoke and platforms aren't let go of (plain_model())
        if( true == plain_model( *Instance ) ) {
            m_tilemade->named.push_back( Instance );
        }
    }
    return true;
}

bool
state_serializer::keptPart( TAnimModel *Instance ) {

    if( m_tilemade->again ) {
        delete Instance;
        return true;
    }
    ++m_tilemade->kept;
    return false;
}

void
state_serializer::MakeModel( model_record Model, scene::scratch_data &Scratchpad, std::function<std::string()> const &Place ) {

    Model.node.layer = scene::Layers.handle();
    if( Model.node.layer != null_handle ) {
        // defined by a template, or by something else which isn't a scenery layer file
        Model.node.instance = ( scene::Layers.instance() != 0 ? scene::Layers.instance() : scene::untracked_instance );
    }
    if( true == Model.node.name.empty() && true == Global.test.skip_assets() ) {
        // decoration, which a test run without the assets (test.noassets) leaves out, see deserialize_models()
        return;
    }
    // what follows is what deserialize_model() does
    auto *instance = new TAnimModel( Model.node );
    instance->Angles( Scratchpad.location.rotation + glm::vec3 { 0.f, Model.angle, 0.f } );
    if( false == Scratchpad.location.scale.empty() ) {
        instance->Scale( Scratchpad.location.scale.top() );
    }
    auto &values { Model.values };
    TAnimModel const **twin { nullptr };
    if( false == values.lights.empty() || false == values.colours.empty() ) {
        instance->Load( values, Place );
    }
    else {
        // as deserialize_models() loads it: the model and the skin of the first instance of theirs while the packages are made,
        // whose lookup the next ones skip
        replace_slashes( values.model );
        replace_slashes( values.skin );
        if( m_modeltwins != nullptr ) {
            twin = &( *m_modeltwins )[ std::format( "{}\n{}", values.model, values.skin ) ];
        }
        instance->Load(
            values.model, values.skin, ( twin != nullptr ? *twin : nullptr ),
            ( values.angles.has_value() ? &*values.angles : nullptr ),
            ( values.scale.has_value() ? &*values.scale : nullptr ),
            values.transition );
    }
    auto const local { origin_transform( Model.location, Scratchpad ) };
    place_instance( *instance, local );
    // an instance put into a tile of the surroundings is gone, the next ones locate their model and skin themselves
    if( true == insert_model( instance, local, Place, {} ) && twin != nullptr && *twin == nullptr ) {
        *twin = instance;
    }
}

void
state_serializer::place_model_entry( cParser const &Input, scene::scratch_data const &Scratchpad, scene::node_data const &Nodedata, scene::model_entry_block const &Block, scene::model_entry const &Entry, model_twins &Twins, model_place const &Place ) {

    // what follows is what deserialize_model() does
    auto *instance = new TAnimModel( Nodedata );
    instance->Angles( Scratchpad.location.rotation + glm::vec3 { 0.f, Entry.angle, 0.f } );
    if( false == Scratchpad.location.scale.empty() ) {
        instance->Scale( Scratchpad.location.scale.top() );
    }
    auto const &appearance { Block.appearances[ Entry.appearance ] };
    auto const local { scene::origin_transform( Entry.location, Scratchpad ) };
    auto const tree { classicModelTree(
        Nodedata, appearance.model, appearance.texture,
        instance->Scale().y * ( Entry.has_scale && Entry.scale.y > 0.f ? Entry.scale.y : 1.f ), local ) };
    auto &twin { tree.has_value() ? Twins.trees[ tree->model.name() ] : Twins.plain[ Entry.appearance ] };
    if( Entry.has_angles && tree.has_value() ) { instance->Angles( Entry.angles ); }
    auto const grown { tree.has_value() && loadTree( *instance, *tree, twin ) };
    if( false == grown ) {
        instance->Load(
            appearance.model, appearance.texture, ( tree.has_value() ? nullptr : twin ),
            ( Entry.has_angles ? &Entry.angles : nullptr ),
            ( Entry.has_scale ? &Entry.scale : nullptr ),
            false == Entry.notransition );
    }
    place_instance( *instance, local );

    // an instance put into a tile of the surroundings is gone, the next ones locate their model and skin themselves
    // nor does a classic tree whose tree of TreeGenX couldn't be made stand for that tree
    if( auto const kept { insert_model( instance, local, [ &Input, line = Place.line ]() { return Input.Place( line ); }, Place.span ) };
        kept && twin == nullptr && grown == tree.has_value() ) {
        twin = instance;
    }
}

// loads a run of model instances straight from the text of the scenery file, starting with the instance whose node keyword
// was just read. the text is taken apart by a reader made for these definitions, with a few threads sharing the work; the
// instances are then created here one by one, in the order of the text. returns: true if any instances were loaded, false
// if the definition at hand has to go through the parser
bool
state_serializer::deserialize_models( cParser &Input, scene::scratch_data &Scratchpad, scene::node_data &Nodedata, std::size_t const Line, std::streamoff const Sourcebegin ) {

    auto const text { Input.remainingText() };
    if( true == text.empty() ) { return false; }

    auto const run { scene::read_model_entries( text, true ) };
    if( true == run.blocks.empty() ) { return false; }
    // NOTE: the parser moves on but the text stays where it is, the definitions refer to it
    Input.skipText( run.length, run.linebreaks, std::string_view { "endmodel" }.size() );
    auto const textbegin { Input.TokenEnd() - static_cast<std::streamoff>( run.length ) };

    Nodedata.type = "model";
    auto loaded { 0 };
    auto firstentry { true };
    for( auto const &block : run.blocks ) {
        // instances of the same model with the same skin are set up after the first one of them
        model_twins twins { std::vector<TAnimModel const *>( block.appearances.size(), nullptr ), {} };
        for( auto const &entry : block.entries ) {

            Nodedata.range_max = entry.range_max;
            Nodedata.range_min = entry.range_min;
            // the parser supplies the names in lower case, which goes only for the ascii letters
            Nodedata.name.assign( entry.name );
            lower_ascii( Nodedata.name );
            if( Nodedata.name == "none" ) { Nodedata.name.clear(); }
            // location of the first definition is known from its node keyword, which went through the parser
            auto const first { std::exchange( firstentry, false ) };
            if( true == Nodedata.name.empty() && true == Global.test.skip_assets() ) {
                // a test run without the assets (test.noassets) has no use for decoration: an instance without a name is
                // out of reach of the events, the only way the simulation has to it. its uuid draws from an engine of its
                // own (UID::random()), so leaving it out changes none of the random numbers of the simulation
                continue;
            }

            place_model_entry(
                Input, Scratchpad, Nodedata, block, entry, twins,
                { ( first ? Line : Line + entry.line ),
                  { ( first ? Sourcebegin : textbegin + static_cast<std::streamoff>( entry.begin ) ), textbegin + static_cast<std::streamoff>( entry.end ) } } );
            ++loaded;
        }
    }
    if( Nodedata.layer != null_handle ) {
        // scenery opened for editing: keep count of what the scenery file contains
        scene::Layers.count( Nodedata.layer, scene::layer_item::model, loaded );
    }

    return true;
}

namespace {

// passes the placement in effect to the layer bookkeeping of scenery opened for editing
void
sync_layer_context( scene::scratch_data const &Scratchpad ) {

    if( true == scene::Layers.empty() ) { return; }

    scene::Layers.context( {
        ( Scratchpad.location.offset.empty() ? glm::dvec3{ 0.0 } : Scratchpad.location.offset.top() ),
        Scratchpad.location.rotation,
        ( Scratchpad.location.scale.empty() ? glm::vec3{ 1.f } : Scratchpad.location.scale.top() ) } );
}

} // namespace

void
state_serializer::deserialize_origin( cParser &Input, scene::scratch_data &Scratchpad ) {

    glm::dvec3 offset;
    Input.getTokens( 3 );
    Input
        >> offset.x
        >> offset.y
        >> offset.z;
    LoadOrigin( offset, Scratchpad );
}

void
state_serializer::LoadOrigin( glm::dvec3 const &Offset, scene::scratch_data &Scratchpad ) {

    // sumowanie całkowitego przesunięcia
    Scratchpad.location.offset.emplace(
        Offset + (
            Scratchpad.location.offset.empty() ?
                glm::dvec3() :
                Scratchpad.location.offset.top() ) );
    sync_layer_context( Scratchpad );
}

void
state_serializer::deserialize_endorigin( cParser &Input, scene::scratch_data &Scratchpad ) {

    LoadEndOrigin( Scratchpad, [ &Input ]() { return Input.Place( Input.Line() - 1 ); } );
}

void
state_serializer::LoadEndOrigin( scene::scratch_data &Scratchpad, function_ref<std::string()> const Place ) {

    if( false == Scratchpad.location.offset.empty() ) {
        Scratchpad.location.offset.pop();
    }
    else if( false == made_again() ) {
        ErrorLog(std::format("Bad origin: endorigin instruction with empty origin stack in {}", Place()));
    }
    sync_layer_context( Scratchpad );
}

void
state_serializer::deserialize_scale( cParser &Input, scene::scratch_data &Scratchpad ) {
    // Syntax: `scale <x> <y> <z>` (three tokens, mirroring `rotate`/`angles`).
    // For uniform scaling write the same value three times (e.g. `scale 2 2 2`).
    // Affects both:
    //   1. positions of nodes inside the block (transform() multiplies offset by scale)
    //   2. the per-instance m_scale stamped onto each TAnimModel created inside the block
    // The two together let you scale a multi-node-model group built around a common
    // origin: positions of the parts spread out by the factor AND each part is itself
    // scaled by the same factor, preserving the visual shape of the assembly.
    glm::vec3 factor;
    Input.getTokens( 3 );
    Input >> factor.x >> factor.y >> factor.z;
    LoadScale( factor, Scratchpad, [ &Input ]() { return Input.Place( Input.Line() - 1 ); } );
}

void
state_serializer::LoadScale( glm::vec3 Factor, scene::scratch_data &Scratchpad, function_ref<std::string()> const Place ) {

    if( Factor.x <= 0.0f || Factor.y <= 0.0f || Factor.z <= 0.0f ) {
        if( false == made_again() ) {
            ErrorLog( std::format( "Bad scale: non-positive scale factor in {}; scale (1,1,1) used", Place() ) );
        }
        Factor = glm::vec3( 1.0f );
    }
    // scales compose component-wise, mirroring how origin offsets compose additively.
    glm::vec3 const parent = Scratchpad.location.scale.empty() ? glm::vec3(1.0f) : Scratchpad.location.scale.top();
    Scratchpad.location.scale.emplace( Factor * parent );
    sync_layer_context( Scratchpad );
}

void
state_serializer::deserialize_endscale( cParser &Input, scene::scratch_data &Scratchpad ) {

    LoadEndScale( Scratchpad, [ &Input ]() { return Input.Place( Input.Line() - 1 ); } );
}

void
state_serializer::LoadEndScale( scene::scratch_data &Scratchpad, function_ref<std::string()> const Place ) {

    if( false == Scratchpad.location.scale.empty() ) {
        Scratchpad.location.scale.pop();
    }
    else if( false == made_again() ) {
        ErrorLog(std::format("Bad scale: endscale instruction with empty scale stack in {}", Place()));
    }
    sync_layer_context( Scratchpad );
}

void
state_serializer::deserialize_rotate( cParser &Input, scene::scratch_data &Scratchpad ) {

    // a word which isn't a number leaves the turn about its axis as it was
    glm::vec3 rotation { Scratchpad.location.rotation };
    Input.getTokens( 3 );
    Input
        >> rotation.x
        >> rotation.y
        >> rotation.z;
    LoadRotate( rotation, Scratchpad );
}

void
state_serializer::LoadRotate( glm::vec3 const &Rotation, scene::scratch_data &Scratchpad ) {

    Scratchpad.location.rotation = Rotation;
    sync_layer_context( Scratchpad );
}

// the checker of the records of its statement reads the same tokens: readSky() in world/worldsourcechecks.cpp
void
state_serializer::deserialize_sky( cParser &Input, scene::scratch_data & /*Scratchpad*/ ) {

    // sky model
    auto const values { scenario_values::ReadSky( Input ) };
    // anything else left in the section has no defined meaning
    skip_until( Input, "endsky" );
    scenario_values::ApplySky( values );
}

void
state_serializer::deserialize_weather( cParser &Input, scene::scratch_data & /*Scratchpad*/ ) {

    // clouds, fog and precipitation, see environment/weather.h. wins over the atmo section
    simulation::Environment.weather().deserialize( Input );
}

// the checker of the records of its statement reads the same tokens: readSection<test_end>() in world/worldsourcechecks.cpp
void
state_serializer::deserialize_test( cParser &Input, scene::scratch_data & /*Scratchpad*/ ) {

    // legacy section, no longer supported;
    skip_until( Input, "endtest" );
}

// the checker of the records of its statement reads the same tokens: readTime() in world/worldsourcechecks.cpp
void
state_serializer::deserialize_time( cParser &Input, scene::scratch_data &Scratchpad ) {

    // current scenario time
    auto const values { scenario_values::ReadTime( Input ) };
    // remaining sunrise and sunset parameters are no longer used, as they're now calculated dynamically
    // anything else left in the section has no defined meaning
    skip_until( Input, "endtime" );
    LoadTime( values, Scratchpad );
}

void
state_serializer::LoadTime( scenario_values::Time const &Values, scene::scratch_data &Scratchpad ) {

    scenario_values::ApplyTime( Values );
    Scratchpad.time_initialized = true;
    init_time();
}

// the checker of the records of its statement reads the same tokens: readTrainset() in world/worldsourcechecks.cpp
void
state_serializer::deserialize_trainset( cParser &Input, scene::scratch_data &Scratchpad ) {

	if (int line = Input.LineMain(); line != -1) {
		auto it = Global.trainset_overrides.find(line);
		if (it != Global.trainset_overrides.end()) {
			skip_until(Input, "endtrainset");
			Input.injectString(it->second);
			return;
		}
	}

    auto const leftopen { Scratchpad.trainset.is_open };
	open_trainset( Input, Scratchpad );
    if( m_recording != nullptr ) {
        // the statement being read is the next one of the table
        m_recording->trainsets.Open( m_recording->statements.statements.size(), leftopen );
    }
}

void
state_serializer::open_trainset( cParser &Input, scene::scratch_data &Scratchpad ) {

    // the place ahead of the header, where the trainset still open is closed
    auto const line { Input.Line() };
    LoadTrainset(
        scenario_values::ReadTrainset( Input ), Scratchpad,
        [ &Input, line ]() { return Input.Place( line ); },
        [ &Input, line ]() { return Input.Place( line - 1 ); } );
}

void
state_serializer::LoadTrainset( scenario_values::Trainset const &Values, scene::scratch_data &Scratchpad, function_ref<std::string()> const Place, function_ref<std::string()> const Before ) {

    if( true == Scratchpad.trainset.is_open ) {
        // shouldn't happen but if it does wrap up currently open trainset and report an error
        LoadEndTrainset( Scratchpad, Before );
        ErrorLog(std::format("Bad scenario: encountered nested trainset definitions in {}", Place()));
    }

	Scratchpad.trainset = scene::scratch_data::trainset_data();
	Scratchpad.trainset.is_open = true;
    Scratchpad.trainset.name = Values.name;
    Scratchpad.trainset.track = Values.track;
    Scratchpad.trainset.offset = Values.offset;
    Scratchpad.trainset.velocity = Values.velocity;
}

namespace {

// what include_binary_terrain() decides on: the state of the load at an included SBT file
simulation::IncludedSbtState
included_sbt_state( std::string const &File, scene::scratch_data const &Scratchpad ) {

    auto const &binary { Scratchpad.binary };
    auto const terrainfiles { false == binary.terrain_textfiles.empty() };
    auto const alreadyused { std::ranges::find( binary.terrain_files, File ) != binary.terrain_files.end() };
    return simulation::IncludedSbtState {
        // the file is read only where it matters, as before
        .usable = ( false == terrainfiles ) && ( false == alreadyused ) && simulation::Region->is_scene( File ),
        .terrainFiles = terrainfiles,
        .alreadyUsed = alreadyused,
        .othersInUse = false == binary.terrain_files.empty(),
        .initialized = Scratchpad.initialized,
        .defaultSbt = binary.terrain_default,
        .terrain = binary.terrain,
        .includedInUse = binary.terrain_included,
        .nothingSkipped = ( binary.geometry_skipped == 0 ) && ( Global.file_binary_terrain_skipped == 0 ),
        .geometryImported = binary.geometry_imported > 0 };
}

// carries out what include_binary_terrain() decided of an included SBT file other than taking it: the log, and the fallback where the
// file can't be used. true if the file is taken
bool
apply_included_sbt_decision( simulation::IncludedSbtDecision const Decision, std::string const &File, scene::scratch_data &Scratchpad ) {

    auto &binary { Scratchpad.binary };
    switch( Decision ) {
        using enum simulation::IncludedSbtDecision;
        case ignoredForTerrainFiles:
            // the scenery keeps its terrain in files of the current format, which don't mix with a file holding all of its geometry
            WriteLog( "Included SBT file: " + File + " ignored, the scenery uses terrain files" );
            return false;
        case ignoredAlreadyUsed:
            WriteLog( "Included SBT file: " + File + " is already in use, ignored" );
            return false;
        case ignoredUnusable:
            // the file is missing, or of a type or version we can't read. nothing changes: the default file if there's one, or the text
            // otherwise, remains the source of the geometry
            WriteLog( "Included SBT file: " + File + " can't be used, ignored" );
            return false;
        case missingTooLate:
            // the other named files are loaded already, it's too late to give up on them
        case missing:
            ErrorLog( "Bad scenario: included SBT file \"" + File + "\" can't be used, the geometry it should provide will be missing" );
            return false;
        case fallBackOnDefault:
            // the default file was made out of the complete text of this scenario, so it can stand in for the incomplete set
            binary.terrain_files.clear();
            binary.terrain_included = false;
            WriteLog( "Included SBT file: " + File + " can't be used, falling back on the default SBT" );
            return false;
        case fallBackOnText:
            // none of the text definitions was skipped so far, so the whole scenery can still be read from the text
            binary.terrain_files.clear();
            binary.terrain_included = false;
            binary.terrain = false;
            Global.file_binary_terrain_state = false;
            WriteLog( "Included SBT file: " + File + " can't be used, the scenery will be loaded from the text files" );
            return false;
        case ignoredForText:
            // part of the geometry was read from the text already, and the binary file would bring it in for the second time
            WriteLog( "Included SBT file: " + File + " ignored, the scenery geometry is already being loaded from the text files" );
            return false;
        case ignoredForDefault:
            // likewise if the default file was loaded by now
            WriteLog( "Included SBT file: " + File + " ignored, the scenery geometry is already loaded from the default SBT" );
            return false;
        case taken:
            return true;
    }
    return false;
}

// processes binary terrain file named by a terrain directive.
// a binary terrain file holds all static geometry of the scenery it was written for, and while one is in use
// the text definitions of that geometry are skipped, wherever they are. the two can't be mixed without some
// of the geometry showing up twice or not at all. thus the named files are used only if nothing was read from
// the text yet and every one of them is usable, each is loaded once, and if that can't be done the scenery
// falls back on the default binary file of the scenario, or on the text.
void
include_binary_terrain( std::string File, scene::scratch_data &Scratchpad, bool const Replaying ) {

    auto &binary { Scratchpad.binary };

    replace_slashes( File );
    if( nullptr != world_geometry::current_scenery_placement() ) {
        // the file holds the geometry on the plane, and the scenery goes onto the planet
        WriteLog( "Included SBT file: " + File + " ignored, the scenery goes onto the planet (world.planet)" );
        return;
    }
    if( true == Scratchpad.worldSource ) {
        // the packages of the maps hold the geometry the file would stand in for (world_source::MapSettings())
        WriteLog( "Included SBT file: " + File + " ignored, the maps are read from their world source (world.source)" );
        return;
    }
    auto state { included_sbt_state( File, Scratchpad ) };
    if( true == binary.terrainBlocks ) {
        // a replay meets the file only where the recording went on with world.terrain, and its count of the shapes misses those of the cache
        if( false == simulation::TerrainGivesWay( state, binary.terrainClassic, Replaying ) ) {
            // the shapes are read from the text into the cache of the shapes, the file would bring them in twice
            WriteLog( std::format( "Included SBT file: {} ignored, the shapes come from the cache of the shapes (world.terrain)", File ) );
            return;
        }
        // the load without world.terrain takes the file, and no shape was read yet: world.terrain gives way to it, so that the scenery
        // looks as without the key. from here on the load goes as without the key, with the default binary terrain file of the scenario
        // where there is one, which stands in for the included files if one of them can't be used. no cache of the shapes goes with the
        // logic cache (load_settings::includedSbt)
        binary.terrainBlocks = false;
        binary.terrain_heights = false;
        // no cache of the shapes, so no prefabs either (world.terrain.prefabs)
        binary.prefabs = false;
        binary.terrainGaveWay = true;
        binary.terrain = binary.terrainClassic;
        binary.terrain_default = binary.terrainClassic;
        Global.file_binary_terrain_state = binary.terrainClassic;
        state = simulation::WithoutTerrainKey( state, binary.terrainClassic );
        WriteLog( std::format( "Included SBT file: {}: world.terrain gives way to it, the shapes are read as without the key", File ) );
    }
    if( false == apply_included_sbt_decision( simulation::DecideIncludedSbt( state ), File, Scratchpad ) ) {
        return;
    }

    binary.terrain_files.emplace_back( File );
    binary.terrain_included = true;
    binary.terrain = true;
    Global.file_binary_terrain_state = true;
    Scratchpad.terrain_name = File;
    WriteLog( "Included SBT file: " + File );
    if( true == Scratchpad.initialized ) {
        // past the initialization there's nothing to wait for
        simulation::Region->deserialize( File, false );
    }
}

// processes terrain file named by a terrain directive: static geometry kept as text (.txtf), with binary version (.btf)
// made out of it and loaded in its place. unlike the legacy binary terrain above, the binary file stands in
// only for the text file of the same name, and has no bearing on how the rest of the scenery is loaded.
// what is to be read after the directive goes to Followups; Input, the parser of the text, which a recorded tape follows (none for a record)
void
include_terrain_file( std::string File, std::vector<terrain_followup> &Followups, scene::scratch_data &Scratchpad, cParser const *Input ) {

    auto &binary { Scratchpad.binary };

    replace_slashes( File );
    erase_extension( File );
    // the name comes from the data: a terrain file leading out of the folder of the simulator isn't read
    if( false == DataPathAllowed( Global.asCurrentSceneryPath, File ) ) {
        return;
    }
    // the parser gives the name in lowercase, the files may be named in another case; the binary file is made next to the text
    File = FileStemOnDisk( Global.asCurrentSceneryPath, File, { ".txtf", ".btf" } );
    if( std::ranges::find( binary.terrain_textfiles, File ) != binary.terrain_textfiles.end() ) {
        WriteLog( "Terrain file: " + File + " is already in use, ignored" );
        return;
    }
    binary.terrain_textfiles.emplace_back( File );
    // the editor converts the triangles of the terrain files to heightmap terrain, it has to know them and where they're placed
    scene::terrain_file::references().emplace_back(
        File,
        ( Scratchpad.location.offset.empty() ? glm::dvec3( 0.0 ) : Scratchpad.location.offset.top() ),
        Scratchpad.location.rotation );

    auto const textfile { Global.asCurrentSceneryPath + File + ".txtf" };
    auto const binaryfile { Global.asCurrentSceneryPath + File + scene::binary_terrain_extension() };
    // what the directive gives the parser depends on both files, so a recorded tape follows the changes of both
    if( Input != nullptr ) {
        Input->recordFile( textfile );
        Input->recordFile( binaryfile );
    }
    // not on the disk, the text is read from its stored file of the world source, if it has one
    auto const textpresent { FileExists( textfile ) || storedFilePresent( textfile, Scratchpad.worldSource, Scratchpad.name ) };
    // binary file holds the geometry where the text alone puts it, it can't stand in for a file placed with an offset or rotation,
    // nor on the planet (world.planet)
    auto const relocated {
        ( false == Scratchpad.location.offset.empty() && Scratchpad.location.offset.top() != glm::dvec3( 0.0 ) )
     || ( Scratchpad.location.rotation != glm::vec3( 0.f ) )
     || ( nullptr != world_geometry::current_scenery_placement() ) };

    auto state { scene::terrain_file::state::text };
    if( true == relocated ) {
        if( false == textpresent ) {
            ErrorLog( "Bad scenario: terrain file \"" + File + "\" placed with an offset or rotation can be loaded only from the text, which is missing" );
            return;
        }
    }
    else if( ( false == textpresent )
          || ( ( false == Global.editor_session ) && ( true == Global.file_binary_terrain ) && ( false == binary.terrainBlocks ) ) ) {
        // NOTE: scenery opened for editing works on its text files, the text is left as is also if binary terrain is turned off.
        // a binary file which is all there is gets loaded regardless. with world.terrain the text goes into the cache of the shapes
        state = scene::terrain_file::prepare( textfile, binaryfile );
    }

    switch( state ) {
        case scene::terrain_file::state::binary: {
            if( true == binary.terrain ) {
                // legacy binary terrain file is in use, expected to hold all static geometry of the scenery, this terrain likely included
                if( ( false == Scratchpad.initialized )
                 && ( binary.geometry_skipped == 0 )
                 && ( Global.file_binary_terrain_skipped == 0 ) ) {
                    // nothing was left out on account of that file yet, so the scenery can still do without it
                    binary.terrain = false;
                    binary.terrain_included = false;
                    binary.terrain_default = false;
                    binary.terrain_files.clear();
                    Global.file_binary_terrain_state = false;
                    WriteLog( "Terrain file: " + File + " in use, SBT of the scenery is ignored" );
                }
                else {
                    ErrorLog( "Bad scenario: terrain file \"" + File + "\" ignored, the scenery geometry already comes from an SBT file. Remove the SBT file to have the terrain file used" );
                    return;
                }
            }
            if( true == Scratchpad.initialized ) {
                scene::terrain_file::attach( binaryfile, *simulation::Region, false == Global.editor_session );
            }
            else {
                binary.terrain_binaryfiles.emplace_back( binaryfile );
            }
            Followups.emplace_back( scene::terrain_file::extra( binaryfile ), std::string{} );
            break;
        }
        case scene::terrain_file::state::text: {
            // read the way any other scenery file is
            WriteLog( "Terrain file: " + File + " loaded as text" );
            Followups.emplace_back( std::string{}, File + ".txtf" );
            break;
        }
        default: {
            ErrorLog( "Bad scenario: terrain file \"" + File + "\" not found" );
            break;
        }
    }
}

// whether the file can be used decides which terrain includes the scenery skips, so a recorded tape follows it. the file the loader
// reads is the one with the region extension (.unbounded.sbt with world.binary), so that one is watched, and the classic one too,
// which stands in while the unbounded one isn't there
void
record_binary_terrain( std::string File, cParser const &Input ) {

    replace_slashes( File );
    erase_extension( File );
    Input.recordFile( FileOnDisk( Global.asCurrentSceneryPath + File + scene::region_file_extension() ) );
    if( false == scene::region_bounded() ) {
        Input.recordFile( FileOnDisk( Global.asCurrentSceneryPath + File + scene::classic_region_file_extension() ) );
    }
}

} // namespace

void
state_serializer::deserialize_reversed( cParser &Input, scene::scratch_data &Scratchpad ) {

    LoadReversed( Scratchpad, [ &Input ]() { return Input.Place( Input.Line() - 1 ); } );
}

void
state_serializer::LoadReversed( scene::scratch_data &Scratchpad, function_ref<std::string()> const Place ) const {

    if( false == Scratchpad.trainset.is_open
     || false == Scratchpad.trainset.vehicles.empty() ) {
        ErrorLog(std::format(R"(Bad trainset: "reversed" has to follow the trainset header, ahead of its vehicles, in {})", Place()));
        return;
    }
    Scratchpad.trainset.reversed = true;
}

void 
state_serializer::deserialize_terrain(cParser &Input, scene::scratch_data &Scratchpad)
{
	// the directive names a terrain file, or a number of them
	// NOTE: the directive is read to its end first, as processing of a terrain file can leave content for the parser to go through next
	std::vector<std::string> files;
	std::string token;
	while (false == (token = Input.getToken<std::string>()).empty() && token != "endterrain")
	{
		files.emplace_back(token);
	}
	// the text terrain files go to the parser, as the text of includes, in the order the directive names them
	std::string includes;
	for (auto const &followup : LoadTerrain(files, Scratchpad, &Input))
	{
		if (followup.file.empty())
			includes += followup.text + ' ';
		else
			includes += std::format("include \"{}{}\" end ", Global.asCurrentSceneryPath, followup.file);
	}
	if (false == includes.empty())
	{
		Input.injectString(includes);
	}
}

std::vector<terrain_followup>
state_serializer::LoadTerrain(std::vector<std::string> const &files, scene::scratch_data &Scratchpad, cParser const *Input)
{
	if (Global.test.skip_assets())
	{
		// a test run without the assets (test.noassets) has no terrain: neither the files nor what they'd make are loaded
		for (auto const &file : files)
		{
			WriteLog("Terrain file: " + file + " left out (test.noassets)");
		}
		return {};
	}

	std::vector<terrain_followup> followups; // what is to be read after the directive, in the order it names the files
	for (auto const &file : files)
	{
		if (file.ends_with(".txtf") || file.ends_with(".btf"))
		{
			include_terrain_file(file, followups, Scratchpad, Input);
		}
		else if (Global.file_binary_terrain && file.ends_with(".sbt"))
		{
			if (Input != nullptr)
			{
				record_binary_terrain(file, *Input);
			}
			include_binary_terrain(file, Scratchpad, Input != nullptr && Input->replaying());
		}
		else if (false == file.ends_with(".sbt"))
		{
			ErrorLog("Bad scenario: the terrain file \"" + file + "\" named in file \"" + (Input != nullptr ? Input->Name() : std::string{}) + "\" isn't a .txtf, .btf or .sbt one, it's left out");
		}
	}
	return followups;
}

void
state_serializer::deserialize_heightmapterrain(cParser &Input, scene::scratch_data &Scratchpad)
{
	// heightmap terrain, kept in terrain/<name>/ of the simulator. format:
	//   heightmap_terrain [name] endheightmap_terrain
	// without the name the terrain is named after the scenery file. the chunks are loaded around the camera in every mode
	std::vector<std::string> words;
	while( true ) {
		auto token { Input.getToken<std::string>( false ) };
		if( token.empty() || token == "endheightmap_terrain" ) {
			break;
		}
		words.emplace_back( std::move( token ) );
	}
	LoadHeightmapTerrain( words, Scratchpad, &Input );
}

void
state_serializer::LoadHeightmapTerrain( std::vector<std::string> const &Words, scene::scratch_data &Scratchpad, cParser *Input )
{
	std::string name;
	if( auto const first { std::ranges::find_if( Words, []( std::string_view const Word ) { return false == Word.empty(); } ) }; first != Words.end() ) {
		name = *first;
	}
	if( name.empty() ) {
		name = Global.SceneryFile;
		if( auto const slash { name.find_last_of( "/\\" ) }; slash != std::string::npos ) {
			name.erase( 0, slash + 1 );
		}
		erase_extension( name );
	}
	scene::Layers.terrain_directive(true);
	if( true == Global.test.skip_assets() ) {
		// a test run without the assets (test.noassets) has no terrain
		WriteLog( "Heightmap terrain " + name + " left out (test.noassets)" );
	}
	else if( false == name.empty() ) {
		EditorTerrain.open( name );
		if( true == Scratchpad.binary.terrain_heights && Input != nullptr ) {
			// the height layer is made of the packs too (world.terrain.heights), so a recorded tape follows their changes
			Input->recordFile( EditorTerrain.directory() + "terrain.yaml" );
			for( auto const &pack : heightmapPacks() ) {
				Input->recordFile( pack );
			}
		}
	}
}

void
state_serializer::LoadShape( scene::node_words::ShapeSource const &Source, scene::node_data const &Nodedata, scene::scratch_data &Scratchpad, std::string_view const File )
{
    // the terrain and other static geometry, which a test run without the assets (test.noassets) leaves out
    if( true == Global.test.skip_assets() ) { return; }
    if( true == skipsShapes( Scratchpad, File ) ) {
        if( true == Scratchpad.binary.terrain ) {
            ++Scratchpad.binary.geometry_skipped;
        }
        return;
    }
    scene::shape_node shape;
    shape.make( Source, Nodedata );
    placeTriangleShape( std::move( shape ), Scratchpad, File, {}, prefabCensus );
}

void
state_serializer::LoadLines( scene::node_words::LinesSource const &Source, scene::node_data const &Nodedata, scene::scratch_data &Scratchpad, std::string_view const Place )
{
    if( true == Global.test.skip_assets() ) { return; }
    if( true == Scratchpad.binary.terrain ) {
        // all lines were already loaded from the binary version of the file
        ++Scratchpad.binary.geometry_skipped;
        return;
    }
    ++Scratchpad.binary.geometry_imported;
    simulation::Region->insert( scene::lines_node().make( Source, Nodedata, Place ), Scratchpad );
}

void
state_serializer::deserialize_editorterrain(cParser &Input, scene::scratch_data & /*Scratchpad*/)
{
	// the chunk files of the first editor terrain were replaced with the heightmap terrain before they were used in sceneries
	skip_until(Input, "endeditorterrain");
	WriteLog(R"(Bad scenario: obsolete "editorterrain" directive ignored, the editor terrain is "heightmap_terrain" now)", logtype::generic);
}

namespace {

// the regions of the statements of the tracks the vehicle stands on: the one it was put on and those under its axles. a consist
// standing with no driver goes with them (place_trainsets()), so a load by regions finds its tracks there when it makes it
void
add_track_regions( std::vector<std::uint64_t> &Regions, TDynamicObject const &Vehicle ) {

    for( auto const *track : { Vehicle.initial_track, Vehicle.Axle0.GetTrack(), Vehicle.Axle1.GetTrack() } ) {
        if( track != nullptr ) {
            Regions.push_back( simulation::LogicRegionOf( track->location() ) );
        }
    }
}

// the vehicle whose driver drives the trainset, nullptr for a trainset without a driver
TDynamicObject *
leading_vehicle( scene::scratch_data const &Scratchpad ) {

    auto const &trainset { Scratchpad.trainset };
    std::vector<TDynamicObject *> crewed;
    std::vector<trainset_crew::Driver> drivers;
    for( auto *vehicle : trainset.vehicles ) {
        if( vehicle->Mechanik == nullptr
         || false == vehicle->Mechanik->primary() ) {
            continue;
        }
        crewed.push_back( vehicle );
        // the cab in the frame of the vehicle, and the vehicle in that of the trainset
        auto const facesalong { vehicle->physics->CabOccupied() * vehicle->DirectionGet() > 0 };
        drivers.push_back( { .facesFront = facesalong != trainset.reversed } );
    }
    return crewed.empty() ? nullptr : crewed[ trainset_crew::Leading( drivers, trainset.velocity, trainset.reversed ) ];
}

// leaves the train to its driver: the others in it do nothing until they're given it. the driver of a train under way has seen to
// it already (TController::CheckVehicles()), the one of a train standing couldn't yet, without a direction, and the others would
// prepare the train as well meanwhile
void
stand_down_others( std::span<TDynamicObject *const> const Coupled, TDynamicObject const &Leading ) {

    for( auto const *vehicle : Coupled ) {
        auto *other { vehicle->Mechanik };
        if( other == nullptr
         || other == Leading.Mechanik
         || false == other->primary()
         || vehicle->ctOwner != Leading.Mechanik ) { // in another train, not coupled to the driver's
            continue;
        }
        other->primary( false );
        auto &occupied { *vehicle->physics };
        occupied.DecLocalBrakeLevel( LocalBrakePosNo );
        occupied.BrakeLevelSet( occupied.brakes.driverValve->GetPos( bh_NP ) );
        WriteLog( "Trainset: the driver of [" + vehicle->name() + "] leaves the train to the one of [" + Leading.name() + "]" );
    }
}

} // namespace

// the checker of the records of its statement reads the same tokens: readTrainset() in world/worldsourcechecks.cpp, and
// readTrainsetEnd() for an endtrainset alone
void
state_serializer::deserialize_endtrainset( cParser &Input, scene::scratch_data &Scratchpad ) {

    LoadEndTrainset( Scratchpad, [ &Input ]() { return Input.Place( Input.Line() - 1 ); } );
}

void
state_serializer::LoadEndTrainset( scene::scratch_data &Scratchpad, function_ref<std::string()> const Place ) {

    if( true == Scratchpad.trainset.is_open
     && true == Scratchpad.trainset.vehicles.empty()
     && Scratchpad.trainset.skipped > 0 ) {
        // a trainset of road vehicles, left out (test.roadtraffic)
        Scratchpad.trainset.is_open = false;
        return;
    }
    if( false == Scratchpad.trainset.is_open
     || true == Scratchpad.trainset.vehicles.empty() ) {
        // not bloody likely but we better check for it just the same
        ErrorLog(std::format("Bad trainset: empty trainset defined in {}", Place()));
        Scratchpad.trainset.is_open = false;
        return;
    }

    own_load_draws const draws { Scratchpad.trainset.vehicles.front()->name(), 6 };
    std::size_t vehicleindex { 0 };
    for( auto *vehicle : Scratchpad.trainset.vehicles ) {
        // go through list of vehicles in the trainset, coupling them together
        if( vehicleindex > 0 ) {
            // from second vehicle on couple it with the previous one
            if( Scratchpad.trainset.reversed ) {
                vehicle->AttachNext(
                    Scratchpad.trainset.vehicles[ vehicleindex - 1 ],
                    Scratchpad.trainset.couplings[ vehicleindex - 1 ] );
            }
            else {
                Scratchpad.trainset.vehicles[ vehicleindex - 1 ]->AttachNext(
                    vehicle,
                    Scratchpad.trainset.couplings[ vehicleindex - 1 ] );
            }
        }
        ++vehicleindex;
    }

    // the driver of the train will receive the timetable for this trainset
    Scratchpad.trainset.driver = leading_vehicle( Scratchpad );
    if( Scratchpad.trainset.driver != nullptr ) {
        auto *controller = Scratchpad.trainset.driver->Mechanik;
        // they'll also receive assignment data if there's any
        if( auto const lookup { Scratchpad.trainset.assignment.find( Global.asLang ) }; lookup != Scratchpad.trainset.assignment.end() ) {
            controller->assignment() = lookup->second;
        }
        // if present, send timetable to the driver
        // wysłanie komendy "Timetable" ustawia odpowiedni tryb jazdy
            controller->DirectionInitial();
            stand_down_others( Scratchpad.trainset.vehicles, *Scratchpad.trainset.driver );
            controller->PutCommand(
                "Timetable:" + Scratchpad.trainset.name,
                Scratchpad.trainset.velocity,
                0,
                nullptr );
    }
    if( Scratchpad.trainset.couplings.back() == 0 ) { // no coupling
        // jeśli ostatni pojazd ma sprzęg 0 to założymy mu końcówki blaszane (jak AI się odpali, to sobie poprawi)
        // place end signals only on trains without a driver, activate markers otherwise
        Scratchpad.trainset.vehicles.back()->RaLightsSet(
            -1,
            Scratchpad.trainset.driver != nullptr ? light::redmarker_left | light::redmarker_right | light::rearendsignals : light::rearendsignals );
    }
    if( m_recording != nullptr ) {
        // where the consist stands, for a load by regions (world.regions)
        world_logic_cache::RecordedTrainset record;
        for( auto const *vehicle : Scratchpad.trainset.vehicles ) {
            record.regions.push_back( simulation::LogicRegionOf( vehicle->GetPosition() ) );
            add_track_regions( record.regions, *vehicle );
            record.vehicles.push_back( vehicle->name() );
            record.keeps = record.keeps || keeps_regions( *vehicle );
        }
        m_recording->trainsets.Close( m_recording->statements.statements.size(), std::move( record ) );
    }
    // all done
    Scratchpad.trainset.is_open = false;
}

// creates path and its wrapper, restoring class data from provided stream
TTrack *
state_serializer::LoadTrack( track_reading::Statement const &Statement, scene::node_data const &Nodedata, scene::scratch_data const &Scratchpad, function_ref<std::string()> const Place ) {

    auto made { std::make_unique<TTrack>( Nodedata ) };
    made->Load( Statement, scenery_offset( Scratchpad ) );
    if( made->eType == tt_Unknown ) {
        // with no path made it can't be joined nor drawn, and nothing could run on it: it goes with its holder
        ErrorLog( std::format( R"(Bad scenario: track "{}" of an unknown type defined in {} left out)", made->name(), Place() ) );
        return nullptr;
    }
    // from here on the scene owns it
    auto *path { made.release() };
    // duplicates of named tracks are currently experimentally allowed
    if( false == insert_named( simulation::Paths, path ) ) {
        ErrorLog( std::format( R"(Bad scenario: duplicate track name "{}" defined in {})", path->name(), Place() ) );
    }
    scene::Groups.insert( scene::Groups.handle(), path );
    simulation::Region->insert_and_register( path );
    return path;
}

TTraction *
state_serializer::LoadTraction( traction_reading::Statement const &Statement, scene::node_data const &Nodedata, scene::scratch_data const &Scratchpad, function_ref<std::string()> const Place ) {

    // traction loading is optional
    if( false == Global.bLoadTraction ) { return nullptr; }
    auto *traction { new TTraction( Nodedata ) };
    traction->Load( Statement, scenery_offset( Scratchpad ) );
    if( false == insert_named( simulation::Traction, traction ) ) {
        ErrorLog( std::format( R"(Bad scenario: duplicate traction piece name "{}" defined in {})", traction->name(), Place() ) );
    }
    scene::Groups.insert( scene::Groups.handle(), traction );
    simulation::Region->insert_and_register( traction );
    return traction;
}

TTractionPowerSource *
state_serializer::LoadPowerSource( traction_reading::PowerSource const &Source, scene::node_data const &Nodedata, scene::scratch_data const &Scratchpad, function_ref<std::string()> const Place ) {

    // traction loading is optional
    if( false == Global.bLoadTraction ) { return nullptr; }
    auto *powersource { new TTractionPowerSource( Nodedata ) };
    powersource->Load( Source );
    // adjust location
    powersource->location( transform( powersource->location(), Scratchpad ) );
    if( false == insert_named( simulation::Powergrid, powersource ) ) {
        ErrorLog( std::format( R"(Bad scenario: duplicate power grid source name "{}" defined in {})", powersource->name(), Place() ) );
    }
    // not put into the region: a power source has no shape to draw or click and no ends to join at a point, and all that uses it
    // finds it by name in the power grid (the traction pieces it feeds, voltage events, the catenary power, the snapshot), which
    // the export of the scenery goes through as well
    return powersource;
}

road_node *
state_serializer::LoadRoad( track_reading::Path const &Axis, std::vector<node_entries::Entry> const &Entries, scene::node_data const &Nodedata, scene::scratch_data const &Scratchpad, function_ref<std::string()> const Place ) {

    auto *road { new road_node( Nodedata ) };
    road->import_from( Axis, Entries, scenery_offset( Scratchpad ) );
    if( false == insert_named( simulation::Roads, road ) ) {
        ErrorLog(std::format(R"(Bad scenario: duplicate road name "{}" defined in {})", road->name(), Place()));
    }
    scene::Groups.insert( scene::Groups.handle(), road );
    // the lanes are regular paths, registered right away so they get joined with their neighbours along with the tracks
    road->create_lanes();
    return road;
}

scene::basic_node *
state_serializer::LoadJunction( glm::dvec3 const &Centre, std::vector<node_entries::Entry> const &Entries, scene::node_data Nodedata, scene::scratch_data const &Scratchpad, function_ref<std::string()> const Place ) {

    auto *junction { new junction_node( Nodedata ) };
    junction->import_from( Centre, Entries, scenery_offset( Scratchpad ) );
    if( road_node::state stretch; junction->as_road( stretch ) ) {
        // a junction of two roads is where a road changes its lanes, which used to take a junction and is done by a road now.
        // it's loaded as the road it would be, and marked as changed so it's written as one when the scenery is saved
        delete junction;
        Nodedata.type = "road";
        auto *road { new road_node( Nodedata ) };
        road->define( stretch );
        if( false == insert_named( simulation::Roads, road ) ) {
            ErrorLog(std::format(R"(Bad scenario: duplicate road name "{}" defined in {})", road->name(), Place()));
        }
        scene::Groups.insert( scene::Groups.handle(), road );
        road->create_lanes();
        road->mark_dirty();
        return road;
    }
    if( false == insert_named( simulation::Junctions, junction ) ) {
        ErrorLog(std::format(R"(Bad scenario: duplicate junction name "{}" defined in {})", junction->name(), Place()));
    }
    scene::Groups.insert( scene::Groups.handle(), junction );
    return junction;
}

roadpoint_node *
state_serializer::LoadRoadPoint( roadpoint_reading::Statement const &Statement, scene::node_data const &Nodedata, scene::scratch_data const &Scratchpad, function_ref<std::string()> const Place ) {

    auto *point { new roadpoint_node( Nodedata ) };
    point->import_from( Statement, scenery_offset( Scratchpad ) );
    if( false == insert_named( simulation::Roadpoints, point ) ) {
        ErrorLog(std::format(R"(Bad scenario: duplicate road point name "{}" defined in {})", point->name(), Place()));
    }
    scene::Groups.insert( scene::Groups.handle(), point );
    return point;
}

powerline_node *
state_serializer::LoadPowerLine( powerline::LineDefinition Definition, std::string_view const Error, scene::node_data const &Nodedata, scene::scratch_data const &Scratchpad, function_ref<std::string()> const Place, std::string_view const End ) {

    auto *line { new powerline_node( Nodedata ) };
    if( false == line->ImportFrom( std::move( Definition ), Error, End ) ) {
        // the reason is in the log; a broken entry isn't drawn nor written back
        delete line;
        return nullptr;
    }
    reportUnturned( "power line", line->name(), Place, Scratchpad );
    reportDirectivePoles( line->Definition(), line->name(), Place );
    if( false == simulation::PowerLines.insert( line ) ) {
        ErrorLog(std::format(R"(Bad scenario: duplicate power line name "{}" defined in {})", line->name(), Place()));
    }
    scene::Groups.insert( scene::Groups.handle(), line );
    return line;
}

powerpole_node *
state_serializer::LoadPowerPole( powerline::PoleEntry const &Definition, std::string_view const Error, scene::node_data const &Nodedata, scene::scratch_data const &Scratchpad, function_ref<std::string()> const Place, std::string_view const End ) {

    auto *pole { new powerpole_node( Nodedata ) };
    if( false == pole->ImportFrom( Definition, Error, End ) ) {
        // the reason is in the log; a broken entry isn't shown nor written back
        delete pole;
        return nullptr;
    }
    reportUnturned( "power pole", pole->name(), Place, Scratchpad );
    auto const inserted { simulation::PowerPoles.insert( pole ) };
    if( false == inserted ) {
        ErrorLog( std::format( R"(Bad scenario: duplicate power pole name "{}" defined in {})", pole->name(), Place() ) );
    }
    scene::Groups.insert( scene::Groups.handle(), pole );
    if( inserted ) {
        // the model of the pole is there before the events look for their targets (deserialize_firstinit), as the
        // model of a model node is, so that a lights event naming the pole finds it
        pole->Show();
    }
    return pole;
}

sweep_node *
state_serializer::LoadSweep( sweep_reading::Statement const &Statement, scene::node_data const &Nodedata, scene::scratch_data const &Scratchpad, function_ref<std::string()> const Place ) {

    auto *sweep { new sweep_node( Nodedata ) };
    sweep->import_from( Statement, scenery_offset( Scratchpad ) );
    if( false == insert_named( simulation::Sweeps, sweep ) ) {
        ErrorLog( std::format( R"(Bad scenario: duplicate sweep name "{}" defined in {})", sweep->name(), Place() ) );
    }
    scene::Groups.insert( scene::Groups.handle(), sweep );
    return sweep;
}

TrackPoint *
state_serializer::LoadTrackPoint( TrackPointDefinition Definition, std::vector<std::string> const &Problems, scene::node_data const &Nodedata, scene::scratch_data const &Scratchpad, function_ref<std::string()> const Place ) {

    auto *point { new TrackPoint( Nodedata ) };
    point->ImportFrom( std::move( Definition ), Problems, scenery_offset( Scratchpad ) );
    if( false == simulation::TrackPoints.insert( point ) ) {
        ErrorLog( std::format( R"(Bad scenario: duplicate track point name "{}" defined in {})", point->name(), Place() ) );
    }
    scene::Groups.insert( scene::Groups.handle(), point );
    return point;
}

void
state_serializer::LoadCatenary( std::vector<std::string> const &Tokens, std::string const &File, scene::scratch_data const &Scratchpad ) {

    auto const offset { scenery_offset( Scratchpad ) };
    std::array<double, 3> const shift { offset.x, offset.y, offset.z };
    catenary_scene_entry( Tokens, File, shift.data() );
    package_wide_catenary();
}

void
state_serializer::LoadCatenaryFile( std::string const &Filename, scene::scratch_data const &Scratchpad ) {

    // the points of the file are in the origin the directive stands in
    auto const offset { scenery_offset( Scratchpad ) };
    std::array<double, 3> const shift { offset.x, offset.y, offset.z };
    catenary_scene_load( Filename, shift.data() );
    package_wide_catenary();
}

TMemCell *
state_serializer::deserialize_memorycell( cParser &Input, scene::scratch_data const &Scratchpad, scene::node_data const &Nodedata ) {

    return make_memorycell( Nodedata, ReadMemCellWords( Input ), Scratchpad );
}

TMemCell *
state_serializer::make_memorycell( scene::node_data const &Nodedata, MemCellWords const &Words, scene::scratch_data const &Scratchpad ) {

    auto *memorycell = new TMemCell( Nodedata );
    memorycell->Load( Words );
    // adjust location
    memorycell->location( transform( memorycell->location(), Scratchpad ) );

    return memorycell;
}

// a signal, with the memory cell and the events the scenery knows a signal by (simulation/signals.h)
void
state_serializer::deserialize_signal( cParser &Input, scene::scratch_data &Scratchpad, scene::node_data const &Nodedata, std::size_t const Line ) {

    world_source_signal::PlacedSignal placed;
    if( auto const fault { world_source_signal::ReadSignal( Input, Nodedata.name, placed ) }; false == fault.empty() ) {
        ErrorLog( std::format( R"(Bad scenario: signal "{}" defined in file "{}" (line {}): {})", Nodedata.name, Input.Name(), Line, fault ) );
        return;
    }
    placed.position = transform( placed.position, Scratchpad );
    placed.heading += Scratchpad.location.rotation.y;
    auto const name { placed.definition.name };
    auto const position { placed.position };
    if( placed.definition.head.arms > 0 ) {
        WriteLog( std::format( "Signal \"{}\": the arms of its model aren't moved by it yet", name ) );
    }
    if( false == simulation::Signals().Add( std::move( placed ) ) ) {
        ErrorLog( std::format( R"(Bad scenario: duplicate signal name "{}" defined in file "{}" (line {}))", name, Input.Name(), Line ) );
        return;
    }
    for( auto const &aspect : simulation::Signals().UnusedAspects( name ) ) {
        ErrorLog( std::format( R"(Bad scenario: signal "{}" defined in file "{}" (line {}) can't show the aspect "{}" its statement describes)", name, Input.Name(), Line, aspect ) );
    }
    if( auto const suffix { simulation::Signals().CellSuffix( name ) }; false == suffix.empty() ) {
        auto *cell { new TMemCell( { 0, -1, std::format( "{}{}", name, suffix ), "memcell" } ) };
        cell->location( position );
        cell->is_exportable = false;
        if( false == insert_named( simulation::Memory, cell ) ) {
            ErrorLog( std::format( R"(Bad scenario: duplicate memory cell name "{}" defined in file "{}" (line {}))", cell->name(), Input.Name(), Line ) );
        }
        // the map of the driver finds the signals by the cells of the groups, and their models and events in the same group
        scene::Groups.insert( scene::Groups.handle(), cell );
        cParser reading { std::format( "{}{} getvalues 1.0 {} endevent", name, simulation::Signals().ReadingSuffix( name ), cell->name() ) };
        auto *event { make_event( reading, Scratchpad ) };
        event->deserialize( reading, Scratchpad );
        event->m_exportable = false;
        insert_signal_event( event );
    }
    for( auto const alias : simulation::Signals().EventsOf( name ) ) {
        insert_signal_event( new simulation::SignalEvent( name, std::string { alias } ) );
    }
}

void
state_serializer::insert_signal_event( basic_event *Event ) {

    if( simulation::Events.insert( Event ) ) {
        scene::Groups.insert( scene::Groups.handle(), Event );
    }
    else {
        delete Event;
    }
}

void
state_serializer::add_memorycell( TMemCell *memorycell, std::string_view const Place, scene::source_span const &Span ) {

    if( false == insert_named( simulation::Memory, memorycell ) ) {
        ErrorLog(std::format(R"(Bad scenario: duplicate memory cell name "{}" defined in {})", memorycell->name(), Place));
    }
    scene::Groups.insert( scene::Groups.handle(), memorycell );
    simulation::Region->insert( memorycell );
    scene::Layers.track( memorycell, Span );
}

void
state_serializer::add_eventlauncher( TEventLauncher *eventlauncher, std::string_view const Place, scene::source_span const &Span ) {

    if( false == simulation::Events.insert( eventlauncher ) ) {
        ErrorLog(std::format(R"(Bad scenario: duplicate event launcher name "{}" defined in {})", eventlauncher->name(), Place));
    }
    else {
        note_statement( static_cast<scene::basic_node const *>( eventlauncher ) );
    }
        // event launchers can be either global, or local with limited range of activation
        // each gets assigned different caretaker
    if( true == eventlauncher->IsGlobal() ) {
        simulation::Events.queue( eventlauncher );
    }
    else {
        scene::Groups.insert( scene::Groups.handle(), eventlauncher );
        if( false == eventlauncher->IsRadioActivated() ) {
            // NOTE: radio-activated launchers due to potentially large activation radius are resolved on global level rather than put in a region cell
            simulation::Region->insert( eventlauncher );
        }
    }
    scene::Layers.track( eventlauncher, Span );
}

void
state_serializer::add_sound( sound_source *sound, std::string_view const Place ) {

    if( false == insert_named( simulation::Sounds, sound ) ) {
        ErrorLog(std::format(R"(Bad scenario: duplicate sound node name "{}" defined in {})", sound->name(), Place));
    }
    simulation::Region->insert( sound );
}

TEventLauncher *
state_serializer::deserialize_eventlauncher( cParser &Input, scene::scratch_data const &Scratchpad, scene::node_data const &Nodedata ) {

    glm::dvec3 location;
    Input.getTokens( 3 );
    Input
        >> location.x
        >> location.y
        >> location.z;

    return make_eventlauncher( Nodedata, location, launcher_words::Read( Input ), Scratchpad );
}

TEventLauncher *
state_serializer::make_eventlauncher( scene::node_data const &Nodedata, glm::dvec3 const &Location, launcher_words::Definition const &Definition, scene::scratch_data const &Scratchpad ) {

    auto *eventlauncher = new TEventLauncher( Nodedata );
    eventlauncher->Load( Definition );
    eventlauncher->location( transform( Location, Scratchpad ) );

    return eventlauncher;
}

TAnimModel *
state_serializer::deserialize_model( cParser &Input, scene::scratch_data &Scratchpad, scene::node_data const &Nodedata, glm::dvec3 *Local ) {

    glm::dvec3 location;
    glm::vec3 rotation;
    Input.getTokens( 4 );
    Input
        >> location.x
        >> location.y
        >> location.z
        >> rotation.y;

    auto *instance = new TAnimModel( Nodedata );
    instance->Angles( Scratchpad.location.rotation + rotation ); // dostosowanie do pochylania linii
    // pick up the scale active at this point in the scenario stream — outer
    // `scale`/`endscale` blocks compose multiplicatively in the scratchpad.
    // Load() may further multiply this by an inline `scale <factor>` token.
    if( false == Scratchpad.location.scale.empty() ) {
        instance->Scale( Scratchpad.location.scale.top() );
    }

    if( instance->Load( &Input, false ) ) {
        auto const local { scene::origin_transform( location, Scratchpad ) };
        place_instance( *instance, local );
        if( Local != nullptr ) {
            *Local = local;
        }
    }
    else {
        // model nie wczytał się - ignorowanie node
        SafeDelete( instance );
    }

    return instance;
}

bool
state_serializer::readTerrainModel( cParser &Input, scene::scratch_data &Scratchpad, scene::node_data const &Nodedata ) {

    if( true == Scratchpad.binary.terrainBlocks ) {
        if( Input.replaying() ) {
            // its shapes come from the cache of the shapes (world.terrain), the tape holds only the end of the node
            Input.SkipUntil( "endmodel" );
        }
        else {
            // its shapes go to the cache of the shapes, not onto the tape. a model that can't be loaded leaves nothing out of the tape
            // that the replay would read. the statement is left off the logic cache (world_logic_cache::split_tape)
            Input.ReadUnrecorded( "endmodel", [ this, &Input, &Scratchpad, &Nodedata ]() { static_cast<void>( importTerrainModel( Input, Scratchpad, Nodedata ) ); } );
            m_statementmade.cachedShapes = ( m_recording != nullptr );
        }
        return true;
    }
    if( true == Scratchpad.binary.terrain ) {
        // if binary terrain file was present, we already have this data
        ++Scratchpad.binary.geometry_skipped;
        Input.SkipUntil( "endmodel" );
        return true;
    }
    // if we're loading data from text .scn file convert and import
    return importTerrainModel( Input, Scratchpad, Nodedata );
}

bool
state_serializer::importTerrainModel( cParser &Input, scene::scratch_data &Scratchpad, scene::node_data const &Nodedata ) {

    ++Scratchpad.binary.geometry_imported;
    auto *instance = deserialize_model( Input, Scratchpad, Nodedata );
    // model import can potentially fail
    if( instance == nullptr ) { return false; }
    if( ( true == Scratchpad.binary.terrainBlocks ) && ( instance->Model() != nullptr ) ) {
        recordModelFiles( Input, instance->Model()->NameGet() );
    }
    // go through submodels, and import them as shapes
    auto const cellcount = instance->TerrainCount() + 1; // zliczenie submodeli
    for( auto i = 1; i < cellcount; ++i ) {
        auto *submodel = instance->TerrainSquare( i - 1 );
        simulation::Region->insert(
            scene::shape_node().convert( submodel ),
            Scratchpad,
            false );
        // if there's more than one group of triangles in the cell they're held as children of the primary submodel
        submodel = submodel->ChildGet();
        while( submodel != nullptr ) {
            simulation::Region->insert(
                scene::shape_node().convert( submodel ),
                Scratchpad,
                false );
            submodel = submodel->NextGet();
        }
    }
    // with the import done we can get rid of the source model
    delete instance;
    return true;
}

namespace {

// whether the vehicle is one of the road traffic a test run without the assets leaves out (test.roadtraffic)
bool
left_out_road_vehicle( TTrack const &Path, std::string const &Name ) {

    return Global.test.skip_road_traffic()
        && ( Path.iCategoryFlag & 1 ) == 0
        && ( Path.iCategoryFlag & 2 ) != 0
        && std::ranges::find( Global.test.vehicles, Name ) == std::ranges::end( Global.test.vehicles );
}

// moves the trainset, before its first vehicle is placed, off the start of a track with an event for standing vehicles
void
clear_first_event( scene::scratch_data::trainset_data &Trainset, TTrack const &Path, float const Velocity ) {

    if( true == Trainset.vehicles.empty() // jeśli pierwszy pojazd,
     && false == Path.m_events0.empty() // tor ma Event0
     && std::abs( Velocity ) <= 1.f // a skład stoi
     && Trainset.offset >= 0.0 // ale może nie sięgać na owy tor
     && Trainset.offset < 8.0 ) { // i raczej nie sięga
        // przesuwamy około pół EU07 dla wstecznej zgodności
        Trainset.offset = 8.0;
    }
}

// the entry of a vehicle as it's read, up to the load
struct vehicle_words {
    std::string datafolder;
    std::string skinfile;
    std::string mmdfile;
    std::string pathname;
    double offset { 0.0 };
    std::string drivertype;
    float velocity { 0.f };
    int coupling { 0 };
    std::string params; // of the coupling
    int loadcount { 0 };
    std::string loadtype;
};

// the entry of a vehicle as its values give it, what the trainset gives for all of its vehicles taken from it
vehicle_words
vehicle_words_of( scenario_values::Vehicle const &Values, scene::scratch_data::trainset_data const &Trainset ) {

    vehicle_words words;
    // basic attributes
    words.datafolder = Values.folder;
    words.skinfile = Values.skin;
    words.mmdfile = Values.mmd;
    replace_slashes( words.datafolder );
    replace_slashes( words.skinfile );
    replace_slashes( words.mmdfile );
    words.pathname = Trainset.is_open ? Trainset.track : Values.track;
    words.offset = Values.offset;
    words.drivertype = Values.driver;
    words.velocity = Trainset.is_open ? Trainset.velocity : Values.velocity;
    // coupling type and optional parameters
    words.coupling = Values.coupling;
    if( words.coupling < 0 ) {
        // sprzęg zablokowany (pojazdy nierozłączalne przy manewrach)
        words.coupling = ( CouplingSet::FromBits( -words.coupling ) | Coupling::permanent ).Bits();
    }
    if( words.offset != -1.0
     && std::abs( words.offset ) > 0.5 ) { // maksymalna odległość między sprzęgami - do przemyślenia
        // likwidacja sprzęgu, jeśli odległość zbyt duża - to powinno być uwzględniane w fizyce sprzęgów...
        words.coupling = 0; // no coupling
    }
    words.params = Values.parameters;
    // load amount and type
    words.loadcount = Values.loadCount;
    words.loadtype = Values.loadType;
    return words;
}

// the coupling of the vehicle, made permanent for the couplers which specify it in their definitions
int
permanent_coupling( vehicle_words const &Words, TDynamicObject const &Vehicle ) {

    if( Words.coupling != 0
     && Vehicle.physics->Couplers[ Words.offset == -1.0 ? VehicleEnd::front : VehicleEnd::rear ].AllowedFlag & Coupling::permanent ) {
        return ( CouplingSet::FromBits( Words.coupling ) | Coupling::permanent ).Bits();
    }
    return Words.coupling;
}

} // namespace

// the checker of the records of its statement reads the same tokens: readVehicleWords() in world/worldsourcechecks.cpp
TDynamicObject *
state_serializer::deserialize_dynamic( cParser &Input, scene::scratch_data &Scratchpad, scene::node_data const &Nodedata ) {

    // cache in case of errors
    auto const inputline { Input.Line() };
    auto ended { false };
    auto const values { scenario_values::ReadVehicle( Input, Scratchpad.trainset.is_open, ended ) };
    auto *vehicle { MakeVehicle( values, Scratchpad, Nodedata, [ &Input, inputline ]() { return Input.Place( inputline ); } ) };
    if( vehicle == nullptr ) {
        // the end of the entry, read already in place of the type of the load: the input isn't skipped to the next one
        if( false == ended ) {
            skip_until( Input, "enddynamic" );
        }
        return nullptr;
    }
    if( auto const destination { ended ? std::string { "enddynamic" } : Input.getToken<std::string>() }; destination != "enddynamic" ) {
        // optional vehicle destination parameter
        vehicle->asDestination = Input.getToken<std::string>();
        skip_until( Input, "enddynamic" );
    }
    return vehicle;
}

std::string
state_serializer::NodeName( std::string Name ) {

    if( Name == "none" ) { Name.clear(); }
    return Name;
}

// a vehicle made goes into the scene: its smoke, the vehicles of the simulation, and the lights where it has headlights
void
state_serializer::AddVehicle( TDynamicObject &Vehicle, function_ref<std::string()> const Place ) const {

    auto *vehicle { &Vehicle };
    if( vehicle->mdModel != nullptr ) {
        for( auto const &[ sourcename, offset ] : vehicle->mdModel->smoke_sources() ) {
            particles().insert(
                sourcename,
                vehicle,
                offset );
        }
    }

    if( false == simulation::Vehicles.insert( vehicle ) ) {

        ErrorLog(std::format(R"(Bad scenario: duplicate vehicle name "{}" defined in {})", vehicle->name(), Place()));
    }

    if( vehicle->physics->CategoryFlag == 1 // trains only
     && ( (vehicle->LightList(VehicleEnd::front) & (light::headlight_left | light::headlight_right | light::headlight_upper)) != 0
       || (vehicle->LightList(VehicleEnd::rear) & (light::headlight_left | light::headlight_right | light::headlight_upper)) != 0 ) ) {
        simulation::Lights.insert( vehicle );
    }
}

TDynamicObject *
state_serializer::MakeVehicle( scenario_values::Vehicle const &Values, scene::scratch_data &Scratchpad, scene::node_data const &Nodedata, function_ref<std::string()> const Place ) {

    own_load_draws const draws { Nodedata.name, 5 };

    if( false == Scratchpad.trainset.is_open ) {
        // part of trainset data is used when loading standalone vehicles, so clear it just in case
        Scratchpad.trainset = scene::scratch_data::trainset_data();
    }
    auto const words { vehicle_words_of( Values, Scratchpad.trainset ) };

    auto *path = Scratchpad.trainset.path != nullptr ? Scratchpad.trainset.path : simulation::Paths.find( words.pathname );
    if( path == nullptr ) {

        ErrorLog(std::format(R"(Bad scenario: vehicle "{}" placed on nonexistent path "{}" in {})", Nodedata.name, words.pathname, Place()));
        return nullptr;
    }
    if( true == left_out_road_vehicle( *path, Nodedata.name ) ) {
        // a road vehicle of a test run without the assets, left out (test.roadtraffic): a road doesn't join the rails, so the
        // trains neither meet it nor see it
        ++Scratchpad.skipped_road_vehicles;
        if( true == Scratchpad.trainset.is_open ) {
            ++Scratchpad.trainset.skipped;
        }
        return nullptr;
    }

    auto const reversedset { Scratchpad.trainset.is_open && Scratchpad.trainset.reversed };
    if( false == reversedset ) {
        clear_first_event( Scratchpad.trainset, *path, words.velocity );
    }

    auto *vehicle = new TDynamicObject();

    auto const gap { words.offset == -1.0 ? 0.0 : words.offset };
    auto const turned { ( words.offset == -1.0 ) != reversedset };
    auto const expected { reversedset ? vehicle_length( words.datafolder, words.mmdfile ) : 0.0 };
    auto const length =
        vehicle->Init(
            Nodedata.name,
            words.datafolder, words.skinfile, words.mmdfile,
            path,
            reversedset ? Scratchpad.trainset.offset + gap + expected : Scratchpad.trainset.offset - gap,
            words.drivertype,
            words.velocity,
            Scratchpad.trainset.name,
            static_cast<float>( words.loadcount ), words.loadtype,
            turned,
            words.params );

    if( length == 0.0 ) { // zero oznacza błąd
        if( vehicle->MyTrack != nullptr ) {
            // rare failure case where vehicle with length of 0 is added to the track,
            // treated as error code and consequently deleted, but still remains on the track
            vehicle->MyTrack->RemoveDynamicObject( vehicle );
        }
        delete vehicle;
        return nullptr;
    }
    if( reversedset ) {
        if( std::abs( length - expected ) > 0.01 ) {
            vehicle->place_on_track( path, Scratchpad.trainset.offset + gap + length, turned );
        }
        Scratchpad.trainset.offset = static_cast<float>( Scratchpad.trainset.offset + length );
    }
    else {
        // przesunięcie dla kolejnego, minus bo idziemy w stronę punktu 1
        Scratchpad.trainset.offset = static_cast<float>( Scratchpad.trainset.offset - length );
    }
    if( true == Scratchpad.trainset.is_open ) {
        Scratchpad.trainset.vehicles.emplace_back( vehicle );
        Scratchpad.trainset.couplings.emplace_back( permanent_coupling( words, *vehicle ) );
    }
    if( Values.destination.has_value() ) {
        vehicle->asDestination = *Values.destination;
    }
    return vehicle;
}

sound_source *
state_serializer::deserialize_sound( cParser &Input, scene::scratch_data const &Scratchpad, scene::node_data const &Nodedata ) {

    glm::dvec3 location;
    Input.getTokens( 3 );
    Input
        >> location.x
        >> location.y
        >> location.z;
    auto *sound { make_sound( Nodedata, location, Scratchpad ) };
    sound->deserialize( Input, sound_type::single );

    skip_until( Input, "endsound" );

    return sound;
}

sound_source *
state_serializer::make_sound( scene::node_data const &Nodedata, glm::dvec3 const &Location, scene::scratch_data const &Scratchpad ) {

    auto *sound = new sound_source( sound_placement::external, static_cast<float>( Nodedata.range_max ) );
    // adjust location
    sound->offset( transform( Location, Scratchpad ) );
    sound->name( Nodedata.name );

    return sound;
}

// skips content of stream until specified token
void
state_serializer::skip_until( cParser &Input, std::string_view const Token ) {

    std::string token { Input.getToken<std::string>() };
    while( false == token.empty()
        && token != Token ) {

        token = Input.getToken<std::string>();
    }
}

// transforms provided location by specifed rotation, scale and offset
glm::dvec3
state_serializer::transform( glm::dvec3 Location, scene::scratch_data const &Scratchpad ) {

    // with world.planet the point goes onto the body
    return world_geometry::scenery_point( scene::origin_transform( Location, Scratchpad ) );
}

// stores class data in specified file, in legacy (text) format
std::string
state_serializer::export_as_text(std::string const &Scenariofile) const {

    if( Scenariofile == "$.scn" ) {
        ErrorLog( "Bad file: scenery export not supported for file \"$.scn\"" );
    }
    else {
        WriteLog( "Scenery data export in progress..." );
    }

	auto filename { Scenariofile };
	while( filename[ 0 ] == '$' ) {
        // trim leading $ char rainsted utility may add to the base name for modified .scn files
		filename.erase( 0, 1 );
    }
	erase_extension( filename );
	auto absfilename = Global.asCurrentSceneryPath + filename + "_export";

	// composed in memory: the files of the previous export give way only to whole ones (WriteExported())
	std::ostringstream scmdirtyfile;
	export_nodes_to_stream(scmdirtyfile, true);

	std::ostringstream scmfile;
	export_nodes_to_stream(scmfile, false);

	// sounds
	// NOTE: sounds currently aren't included in groups
	scmfile << "// sounds\n";
	Region->export_as_text( scmfile );

	// heightmap terrain: the directive which opens its folder, so the scenery streams it on load (in every mode)
	if( EditorTerrain.active() ) {
		scmfile << "// heightmap terrain\nheightmap_terrain " << EditorTerrain.name() << " endheightmap_terrain\n";
	}

	scmfile << "// modified objects\ninclude " << filename << "_export_dirty.scm\n";

	std::ostringstream ctrfile;
	// a place far from the origin would lose centimetres to metres with the six digits a stream writes by default
	ctrfile.precision( std::numeric_limits<double>::digits10 );
	// mem cells
	ctrfile << "// memory cells\n";
	for( auto const *memorycell : Memory.sequence() ) {
		if( memorycell != nullptr
		 && true == memorycell->is_exportable
		 && memorycell->group() == null_handle) {
			memorycell->export_as_text( ctrfile );
		}
	}

	// signals, ahead of the events which name theirs
	ctrfile << "// signals\n";
	Signals().ExportAsText( ctrfile );

	// events
	Events.export_as_text( ctrfile );

    std::array const files {
        ExportedFile { absfilename + "_dirty.scm", &scmdirtyfile },
        ExportedFile { absfilename + ".scm", &scmfile },
        ExportedFile { absfilename + ".ctr", &ctrfile } };
    auto failed { WriteExported( files ) };
    if( failed.empty() ) {
        WriteLog( "Scenery data export done." );
    }
    return failed;
}

namespace {

// writes the nodes of the Sequence which belong to no group, those changed or those not changed as Dirty says, of the ones Kept takes
template <typename Sequence_, typename Kept_>
void
export_sequence( std::ostream &Output, Sequence_ const &Sequence, bool const Dirty, Kept_ const &Kept ) {

    for( auto const *node : Sequence ) {
        if( node != nullptr && Kept( *node ) && node->dirty() == Dirty && node->group() == null_handle ) {
            node->export_as_text( Output );
        }
    }
}

} // namespace

void
state_serializer::export_nodes_to_stream(std::ostream &scmfile, bool Dirty) const {
	auto const present = []( auto const &Node ) { return false == Node.m_editorremoved; };
	auto const every = []( auto const & ) { return true; };
	// groups
	scmfile << "// groups\n";
	scene::Groups.export_as_text( scmfile, Dirty );

	// tracks
	scmfile << "// paths\n";
	// lanes are generated anew from their road
	export_sequence( scmfile, Paths.sequence(), Dirty, []( TTrack const &Path ) { return false == Path.m_editorremoved && Path.m_road == nullptr; } );
	// roads
	scmfile << "// roads\n";
	export_sequence( scmfile, Roads.sequence(), Dirty, present );
	export_sequence( scmfile, Junctions.sequence(), Dirty, present );
	export_sequence( scmfile, Roadpoints.sequence(), Dirty, present );
	export_sequence( scmfile, TrackPoints.sequence(), Dirty, present );
	export_sequence( scmfile, Sweeps.sequence(), Dirty, present );
	// power lines and their poles
	export_sequence( scmfile, PowerlineEntries(), Dirty, []( powerline_entry const &Entry ) { return false == Entry.EditorRemoved(); } );
	// traction
	scmfile << "// traction\n";
	export_sequence( scmfile, Traction.sequence(), Dirty, every );
	// power grid
	scmfile << "// traction power sources\n";
	// one the simulation made for a wire naming a source the scenery lacks isn't the scenery's: written out, it would load back
	// as a source with the default values and hide the error of the missing one
	export_sequence( scmfile, Powergrid.sequence(), Dirty, []( TTractionPowerSource const &Source ) { return false == Source.IsAutogenerated; } );
	// models
	scmfile << "// instanced models\n";
	export_sequence( scmfile, Instances.sequence(), Dirty, every );
}

TAnimModel *state_serializer::create_model(const std::string &src, std::string_view const name, const glm::dvec3 &position, scene::layer_handle const Layer) {
	cParser parser(src);
	parser.getTokens(); // "node"
	parser.getTokens(2); // ranges

	scene::node_data nodedata;
	parser >> nodedata.range_max >> nodedata.range_min;

	parser.getTokens(2); // name, type
	nodedata.name = name;
	nodedata.type = "model";
	// null_handle unless the scenery was opened for editing
	nodedata.layer = Layer != null_handle ? Layer : scene::Layers.active();

	scene::scratch_data scratch;

	TAnimModel *cloned = deserialize_model(parser, scratch, nodedata);

	if (!cloned)
		return nullptr;

	cloned->mark_dirty();
	if (world_geometry::current_scenery_placement() != nullptr) {
		// made of a point of the scenery being read onto a body (the parts of its catenary): put there, in its axes
		place_instance(*cloned, position);
	}
	else {
		cloned->location(position);
		// made at a point of the world on a curved body after the load (an animal, a model put in by a command): its angles turn about
		// the vertical there and the north of the plan, as those of the models read with the scenery
		if (world_geometry::current_body().curved()) {
			cloned->basis(world_geometry::PlanAxes(position));
		}
	}
	simulation::Instances.insert(cloned);
	simulation::Region->insert(cloned);
	scene::Layers.count(cloned->layer(), scene::layer_item::model);

	return cloned;
}

std::vector<TDynamicObject *> state_serializer::insert_trainset(std::string_view const Name, TTrack *Path, double const Offset, std::string const &Consist, bool const Reversed) {
	scene::scratch_data scratch;
	scratch.trainset.is_open = true;
	scratch.trainset.name = Name;
	scratch.trainset.track = Path != nullptr ? Path->name() : std::string{};
	scratch.trainset.path = Path;
	scratch.trainset.offset = static_cast<float>(Offset);
	scratch.trainset.reversed = Reversed;
	cParser parser(Consist, cParser::buffer_TEXT, Global.asCurrentSceneryPath, Global.bLoadTraction);
	auto token { parser.getToken<std::string>() };
	while (false == token.empty()) {
		if (token == "node") { deserialize_node(parser, scratch); }
		token = parser.getToken<std::string>();
	}
	auto const vehicles { scratch.trainset.vehicles };
	if (false == vehicles.empty()) { deserialize_endtrainset(parser, scratch); }
	return vehicles;
}

std::vector<TDynamicObject *> state_serializer::insert_trainsets(std::string const &Definition) {
	// checked in full first, so that nothing is placed when a part of it can't be
	if (auto const fault { trainset_check(Definition).fault() }; false == fault.empty()) {
		ErrorLog(std::format("Bad trainset: {}, the trainsets given while the simulation runs weren't placed", fault));
		return {};
	}
	scene::scratch_data scratch;
	cParser parser(Definition, cParser::buffer_TEXT, Global.asCurrentSceneryPath, Global.bLoadTraction);
	std::vector<TDynamicObject *> vehicles;
	auto token { parser.getToken<std::string>() };
	while (false == token.empty()) {
		// the check leaves nothing else to come across. the header is read without the overrides of the scenario
		// starter, which go by the line of the scenario file
		if (token == "trainset") { open_trainset(parser, scratch); }
		else if (token == "reversed") { deserialize_reversed(parser, scratch); }
		else if (token == "assignment") { deserialize_assignment(parser, scratch); }
		else if (token == "node") { deserialize_node(parser, scratch); }
		else if (token == "endtrainset") {
			std::ranges::copy(scratch.trainset.vehicles, std::back_inserter(vehicles));
			deserialize_endtrainset(parser, scratch);
		}
		token = parser.getToken<std::string>();
	}
	return vehicles;
}

std::pair<int, int> state_serializer::preview_node(cParser &Input, scene::scratch_data &Scratchpad, scene::layer_handle const Layer, scene::instance_handle const Instance) {
	// the types of the nodes with the tokens ending them
	static std::unordered_map<std::string, std::string, transparent_string_hash, std::equal_to<>> const nodeends {
	    { "dynamic", "enddynamic" }, { "track", "endtrack" }, { "road", "endroad" }, { "junction", "endjunction" }, { "crossing", "endcrossing" }, { "spawn", "endspawn" }, { "despawn", "enddespawn" },
	    { "crosswalk", "endcrosswalk" }, { "traction", "endtraction" }, { "tractionpowersource", "end" }, { "model", "endmodel" },
	    { "triangles", "endtri" }, { "triangle_strip", "endtri" }, { "triangle_fan", "endtri" }, { "lines", "endline" }, { "line_strip", "endline" }, { "line_loop", "endline" },
	    { "memcell", "endmemcell" }, { "signal", "endsignal" }, { "eventlauncher", "end" }, { "sound", "endsound" }, { "powerline", "endpowerline" }, { "powerpole", "endpowerpole" } };
	scene::node_data nodedata;
	Input.getTokens(4);
	Input >> nodedata.range_max >> nodedata.range_min >> nodedata.name >> nodedata.type;
	if (nodedata.name == "none") { nodedata.name.clear(); }
	nodedata.layer = Layer;
	nodedata.instance = Instance;
	if (auto *instance { (nodedata.type == "model" && nodedata.range_min >= 0.0) ? deserialize_model(Input, Scratchpad, nodedata) : nullptr }; instance != nullptr) {
		// NOTE: unlike for a model loaded with the scenery, smoke sources of the model aren't set up.
		// they'd be left with a dangling owner when the model is replaced after a change of the include
		instance->m_preview = true;
		simulation::Instances.insert(instance);
		simulation::Region->insert(instance);
		scene::Hierarchy[instance->uuid.to_string()] = instance;
		scene::Layers.count(Layer, scene::layer_item::model);
		return { 1, 0 };
	}
	if (nodedata.type != "model" || nodedata.range_min < 0.0) {
		// NOTE: a model which failed to load is consumed up to its end already
		if (auto const lookup { nodeends.find(nodedata.type) }; lookup != nodeends.end()) { skip_until(Input, lookup->second); }
		return { 0, 1 };
	}
	return { 0, 0 };
}

std::pair<int, int> state_serializer::preview_include(std::string const &Directive, scene::layer_context const &Context, scene::layer_handle Layer, scene::instance_handle Instance) {
	// statements which take more than a single token, with the tokens ending them
	static std::unordered_map<std::string, std::string, transparent_string_hash, std::equal_to<>> const statementends {
	    { "event", "endevent" }, { "trainset", "endtrainset" }, { "isolated", "endisolated" }, { "area", "endarea" }, { "assignment", "endassignment" },
	    { "atmo", "endatmo" }, { "camera", "endcamera" }, { "config", "endconfig" }, { "description", "enddescription" }, { "light", "endlight" },
	    { "sky", "endsky" }, { "weather", "endweather" }, { "test", "endtest" }, { "time", "endtime" }, { "terrain", "endterrain" }, { "heightmap_terrain", "endheightmap_terrain" }, { "editorterrain", "endeditorterrain" } };

	cParser parser(Directive, cParser::buffer_TEXT, Global.asCurrentSceneryPath, Global.bLoadTraction);
	// a classic tree edited stays the tree of TreeGenX it was loaded as, a template read from its definition is made of it as records
	read_rewritten_includes(parser);
	// the template is processed with the placement its directive is going to be loaded with
	scene::scratch_data scratch;
	scratch.location.offset.emplace(Context.offset);
	scratch.location.rotation = Context.rotation;
	scratch.location.scale.emplace(Context.scale);

	auto created { 0 };
	auto skipped { 0 };
	auto token { parser.getToken<std::string>() };
	while (false == token.empty()) {
		if (token == "origin") { deserialize_origin(parser, scratch); }
		else if (token == "endorigin") { deserialize_endorigin(parser, scratch); }
		else if (token == "scale") { deserialize_scale(parser, scratch); }
		else if (token == "endscale") { deserialize_endscale(parser, scratch); }
		else if (token == "rotate") { deserialize_rotate(parser, scratch); }
		else if (token == "node") {
			auto const [ made, passed ] { preview_node(parser, scratch, Layer, Instance) };
			created += made;
			skipped += passed;
		}
		else if (token == "lua") {
			parser.getTokens(1, false);
			++skipped;
		}
		else {
			auto const lookup { statementends.find(token) };
			if (lookup != statementends.end()) {
				skip_until(parser, lookup->second);
				++skipped;
			}
			// anything else is a single token with no parameters, or something the loader wouldn't recognize either
		}
		token = parser.getToken<std::string>();
	}
	return { created, skipped };
}

TEventLauncher *state_serializer::create_eventlauncher(const std::string &src, std::string_view const name, const glm::dvec3 &position) {
	cParser parser(src);
	parser.getTokens(); // "node"
	parser.getTokens(2); // ranges

	scene::node_data nodedata;
	parser >> nodedata.range_max >> nodedata.range_min;

	parser.getTokens(2); // name, type
	nodedata.name = name;
	nodedata.type = "eventlauncher";

	scene::scratch_data scratch;

	TEventLauncher *launcher = deserialize_eventlauncher(parser, scratch, nodedata);

	if (!launcher)
		return nullptr;

	launcher->first_event( simulation::Events.FindEvent( launcher->first_event_name() ) );
	launcher->location(position);
	simulation::Events.insert(launcher);
	simulation::Region->insert(launcher);

	return launcher;
}

} // simulation

  //---------------------------------------------------------------------------
