/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// Parts of the cantilevers of the catenary as objects of the scenery: detaching from the file of the scenery and removal.
// Separate from catenary_scene.cpp, so that tests outside the simulator can put a mock in its place

#include "stdafx.h"

#include "model/AnimModel.h"
#include "model/MdlMngr.h"
#include "rendering/renderer.h"
#include "scene/scene.h"
#include "scene/scenelayers.h"
#include "simulation/simulation.h"
#include "utilities/Logs.h"
#include "utilities/parser.h"
#include "utilities/utilities.h"
#include "audio/sound.h"
#include <array>
#include "world/Traction.h"
#include "world/TractionPower.h"
#include "world/catenary_span.h"
#include "world/catenary_power_scene.h"
#include "world/worldimport.h"
#include "vehicle/DynObj.h"

// a part belongs to the file of the catenary, not to the scenery file which happens to hold the directive: without a layer the saving of the scenery
// in the editor doesn't write it (otherwise each part of a cantilever would get into the scenery as an ordinary model)
void
catenary_part_detach( TAnimModel *Model ) {

    if( Model == nullptr ) { return; }
    scene::Layers.count( Model->layer(), scene::layer_item::model, -1 );
    Model->layer( null_handle );
    // the editor doesn't touch it as an ordinary model (moved or removed alone it would come off the catenary which holds it)
    Model->m_catenary = true;
}

// model with the levels of detail "_LOD<n>" (Model3d.cpp, assign_lod_ranges); loaded the way a node model entry loads it later
bool
catenary_model_phases( std::string const &Model ) {

    auto const *model { TModelsManager::GetModel( Model + ".t3d", false, true, 0, true ) };
    return model != nullptr && model->has_lod_phases();
}

// height of the rail head at the mast of a part (the zero of the mast): the dust of the shaders lies by the height over it (world/catenary_dust.h).
// Written right after the part is put, before the renderer makes the copies of the instances (scene::basic_cell::instance_record)
void
catenary_part_rail( TAnimModel *Model, double const Rail ) {

    if( Model == nullptr ) { return; }
    Model->m_dustrail = Rail;
    Model->m_hasdustrail = true;
}

// swinging of a loose cantilever: the part at a new place; the renderer renews the copies of the instances after a change of node_state_version
void
catenary_part_place( TAnimModel *Model, glm::dvec3 const &Location, glm::dvec3 const &Angles ) {

    if( Model == nullptr ) { return; }
    // world.planet: the place in the scenery put onto the body, the angles about its axes there (catenary_scene.cpp keeps the placement)
    Model->location( world_geometry::scenery_point( Location ) );
    if( auto const *placement { world_geometry::current_scenery_placement() }; placement != nullptr ) { Model->basis( placement->frame( Location ) ); }
    Model->Angles( glm::vec3 { Angles } );
    ++scene::node_state_version;
}

// creaking of a hinge: the file sounds/siec_trakcyjna/skrzypienie (.ogg, .flac or .wav) of the data of the game; without the file - silence (once in the log)
void
catenary_part_creak( int const Slot, glm::dvec3 const &Where, float const Gain ) {

    static std::array<sound_source, 2> creaks { sound_source { sound_placement::external, 60.f }, sound_source { sound_placement::external, 60.f } };
    static int loaded { 0 };   // 0 - not looked for yet, 1 - it is there, -1 - no file
    if( loaded == 0 ) {
        auto const [ file, extension ] { FileExists( { std::string { paths::sounds } + "siec_trakcyjna/skrzypienie" }, { ".ogg", ".flac", ".wav" } ) };
        if( file.empty() ) {
            loaded = -1;
            WriteLog( "Catenary: no sound sounds/siec_trakcyjna/skrzypienie (.ogg, .flac, .wav) - the loose cantilevers sway quietly" );
        }
        else {
            for( auto &creak : creaks ) { creak.deserialize( file + extension, sound_type::single ); }
            loaded = 1;
        }
    }
    if( loaded < 0 || Slot < 0 || Slot >= static_cast<int>( creaks.size() ) ) { return; }
    auto &creak { creaks[ static_cast<std::size_t>( Slot ) ] };
    if( creak.is_playing() ) { return; }
    creak.offset( glm::vec3 { world_geometry::scenery_point( Where ) } );
    creak.gain( std::clamp( Gain, 0.2f, 1.0f ) );
    creak.play();
}

void
catenary_part_delete( TAnimModel *Model ) {

    if( Model == nullptr ) { return; }
    simulation::State.delete_unreferenced_model( Model );
}

// spans next to a changed one: the lines anew. Two spans on each side – the shape of a span (sag, half of the Y rope) depends on its neighbour,
// and the half of the Y of the neighbour on its other neighbour; with one level the lines of the span two further kept the old half of the Y and stuck out
// of the freshly computed solids (Jan, 2026-11-06: "GL_LINES at a Y on one side")
static void
refresh_around( std::vector<TTraction *> const &Neighbours, TTraction const *Changed ) {
    std::vector<TTraction *> done;
    auto const refresh = [ & ]( TTraction *Span ) {
        if( Span == nullptr || Span == Changed || std::ranges::find( done, Span ) != done.end() ) { return; }
        done.push_back( Span );
        catenary_span_refresh( *Span );
    };
    for( auto *neighbour : Neighbours ) { refresh( neighbour ); }
    for( auto const *neighbour : Neighbours ) {
        if( neighbour == nullptr ) { continue; }
        for( auto *further : neighbour->hvNext ) { refresh( further ); }
    }
}

// span of a chain as an ordinary TTraction, loaded from the content of a node traction entry. Without a layer of the scenery: the saving of the scenery
// in the editor doesn't write it, the spans of a chain are saved in the file of the catenary as a single entry
// spans which cross the changed one over a switch: their solids anew, as the limiter 33-0561 is drawn by the lower one of the two
static void
refresh_crossings( TTraction const &Span ) {
    auto const candidates { catenary_crossing_hook() };
    if( candidates == nullptr ) { return; }
    for( auto const *other : candidates( Span ) ) {
        if( other != nullptr && other != &Span ) { catenary_span_refresh( *other ); }
    }
}

TTraction *
catenary_span_create( std::string_view const Name, double const RangeMax, double const RangeMin, std::string const &Body, bool const Link ) {

    scene::node_data nodedata;
    nodedata.name = Name;
    nodedata.type = "traction";
    nodedata.range_max = RangeMax;
    nodedata.range_min = RangeMin;
    cParser parser( Body );
    auto owned { std::make_unique<TTraction>( nodedata ) };
    auto *span { owned.get() };
    span->Load( &parser, glm::dvec3() );
    span->m_catenary = true;
    catenary_power_changed();
    if( false == simulation::Traction.insert( owned.release() ) ) {
        ErrorLog( "Bad scenario: duplicate traction piece name \"" + span->name() + "\" made by a catenary chain" );
    }
    simulation::Region->insert_and_register( span );
    if( false == Link ) { return span; }
    // after the scenery is initialised: the power supply and the neighbouring spans, the way InitTraction does it during the loading
    if( auto *powersource { simulation::Powergrid.find( span->asPowerSupplyName ) }; powersource != nullptr ) {
        span->PowerSet( powersource );
    }
    std::vector<TTraction *> neighbours;
    for( int end = 0; end < 2; ++end ) {
        auto const [ matching, connection ] = simulation::Region->find_traction( end == 0 ? span->pPoint1 : span->pPoint2, span );
        if( matching != nullptr && ( connection == 0 || connection == 1 ) && matching->hvNext[ connection ] == nullptr ) {
            span->Connect( end, matching, connection );
            if( span->psSection == nullptr && matching->psSection != nullptr ) { span->PowerSet( matching->psSection ); }
            neighbours.push_back( matching );
        }
    }
    // common running (overlap): in a ring with the other span, the way InitTraction joins them
    if( false == span->asParallel.empty() && span->asParallel != "none" && span->asParallel != "*" && span->hvParallel == nullptr ) {
        if( auto *other { simulation::Traction.find( span->asParallel ) }; other != nullptr && other != span ) {
            span->hvParallel = ( other->hvParallel != nullptr ? other->hvParallel : other );
            other->hvParallel = span;
        }
        // with itself (common running turned on by hand, without another span beside it): the pantograph looks for a wire each frame anyway
        else if( other == span ) { span->hvParallel = span; }
    }
    if( auto &section { simulation::Region->section( span->location() ) }; section.GeometryMadeAt( span->location() ) ) {
        span->create_geometry( section.m_geometrybank );
    }
    // the neighbours now have a span on this side (e.g. a common Y rope): their lines and solids anew
    refresh_around( neighbours, span );
    refresh_crossings( *span );
    return span;
}

// a span which already stands in the scenery loaded again from new content, without removing the object: its chunk of lines in the bank
// of the section, the bank of its solids and the connections with its neighbours remain. A removal and a new span added a chunk to the geometry bank of the section, and in
// the GL 4.6 renderer this drops the buffer of the whole section and sends it to the graphics card again - each frame with a slider in the editor (2026-11-06).
// Now only the chunk of this span goes to the graphics card (when the number of the vertices is the same).
// false: it can't be done so (another section, another name, another common running or power supply, a span drawn in the old way) - the span is
// then loaded and registered with the new content, but it has to be removed and made anew (catenary_span_delete / _create)
bool
catenary_span_reload( TTraction *Span, std::string_view const Name, std::string const &Body ) {

    if( Span == nullptr || Span->m_geometry == null_handle || Span->name() != Name ) { return false; }
    auto const &location { Span->location() };
    if( false == simulation::Region->point_inside( location ) ) { return false; }
    auto const *const section { &simulation::Region->section( location ) };
    auto const parallel { Span->asParallel };
    auto const supply { Span->asPowerSupplyName };
    catenary_power_changed();
    // the ends from before the change unregistered (the directory of the spans in the cells goes by their ends)
    simulation::Region->erase_and_unregister( Span );
    Span->asParallel.clear();
    cParser parser( Body );
    Span->Load( &parser, glm::dvec3() );
    simulation::Region->insert_and_register( Span );
    if( false == simulation::Region->point_inside( Span->location() )
     || &simulation::Region->section( Span->location() ) != section
     || Span->asParallel != parallel
     || Span->asPowerSupplyName != supply ) {
        return false;
    }
    gfx::vertex_array vertices;
    if( false == catenary_span_lines( *Span, vertices ) ) { return false; }
    gfx::userdata_array userdata;
    GfxRenderer->Replace( vertices, userdata, Span->m_geometry, GL_LINES );
    // neighbours: the common Y rope and the ends depend on this span
    refresh_around( { Span->hvNext[ 0 ], Span->hvNext[ 1 ] }, Span );
    refresh_crossings( *Span );
    return true;
}

// the pantographs which touch the span lose it: each looks for the wire over it anew (vehicle_table::update_traction())
static void
leave_pantographs( TTraction const *Span ) {

    for( auto const *vehicle : simulation::Vehicles.sequence() ) {
        if( vehicle == nullptr || vehicle->pants == nullptr ) { continue; }
        for( int index = 0; index < vehicle->iAnimType[ ANIM_PANTS ]; ++index ) {
            if( auto *pantograph { vehicle->pants[ index ].fParamPants }; pantograph != nullptr && pantograph->hvPowerWire == Span ) {
                pantograph->hvPowerWire = nullptr;
            }
        }
    }
}

void
catenary_span_delete( TTraction *Span ) {

    if( Span == nullptr ) { return; }
    leave_pantographs( Span );
    catenary_power_changed();
    // the neighbouring spans lose the connection with this one, and with it e.g. the common Y rope: their lines and solids anew
    std::vector<TTraction *> neighbours;
    for( auto *neighbour : Span->hvNext ) {
        if( neighbour == nullptr ) { continue; }
        for( auto *&next : neighbour->hvNext ) {
            if( next == Span ) {
                next = nullptr;
                neighbour->iLast = 1;
            }
        }
        neighbours.push_back( neighbour );
    }
    refresh_around( neighbours, Span );
    refresh_crossings( *Span );
    // out of the ring of the common running: the previous one points beyond the one being removed (and when it remains alone - to nothing)
    if( Span->hvParallel != nullptr ) {
        auto *previous { Span->hvParallel };
        while( previous->hvParallel != nullptr && previous->hvParallel != Span ) { previous = previous->hvParallel; }
        if( previous->hvParallel == Span ) { previous->hvParallel = ( Span->hvParallel == previous ? nullptr : Span->hvParallel ); }
        Span->hvParallel = nullptr;
    }
    catenary_span_release( *Span );
    simulation::Region->erase_and_unregister( Span );
    auto const name { Span->name() }; // NOSONAR: a copy on purpose, purge() deletes the span and its name
    simulation::Traction.purge( Span );
    // the name led to the removed span: released, so that a new span of this name can be found
    if( false == name.empty() && simulation::Traction.find( name ) == nullptr ) { simulation::Traction.detach( name ); }
}
