/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "simulation/scenerychunks.h"

#include "scene/scenerychunks.h"
#include "simulation/simulation.h"
#include "model/AnimModel.h"
#include "model/Model3d.h"
#include "rendering/renderer.h"
#include "utilities/Globals.h"
#include "utilities/Logs.h"
#include "utilities/utilities.h"
#include "world/worldgeometry.h"
#include "world/worldimport.h"

#include <cmath>
#include <format>
#include <map>
#include <unordered_map>
#include <utility>
#include <vector>

namespace simulation {

namespace {

// metres beyond its reach a tile keeps its instances, so that a camera going to and fro at the edge doesn't make them anew each time
constexpr double drop_margin { 250.0 };
// the most tiles made in a frame; the ones the camera is deepest within come first
constexpr std::size_t tiles_per_frame { 2 };
// frames an instance taken out of the scene waits before it's deleted: the renderer can hold on to it for a few frames
constexpr int retire_frames { 8 };

struct chunk_state {
    scene::chunk_store store;
    // the instances made from each tile, by the index of the tile
    std::unordered_map<std::size_t, std::vector<TAnimModel *>> made;
    // instances out of the scene, with the frames left before they're deleted
    std::vector<std::pair<TAnimModel *, int>> retired;
    std::size_t kept { 0 }; // instances which could have gone into a tile but stayed, beyond what a tile holds
    std::size_t madecount { 0 };
};

chunk_state &state() {
    static chunk_state chunks;
    return chunks;
}

// on a curved body only for a scenery put onto it (world.planet): the tiles are those of the plane of the scenery, and an instance made of
// a record goes where the placement puts it
bool chunking() {
    return Global.world_chunks
        && false == Global.editor_session
        && ( false == world_geometry::current_body().curved() || world_geometry::session_scenery_placement() != nullptr );
}

// how far the renderer draws an instance, as a part of its range: the zoom and the distance factor (rendering/common/scenewalk.cpp)
double range_scale() {
    return std::max( 1.0, static_cast<double>( Global.ZoomFactor ) ) * std::sqrt( std::max( 1.0, static_cast<double>( Global.fDistanceFactor ) ) );
}

// makes the instances of the tile and puts them into the scene
void make_tile( chunk_state &Chunks, std::size_t const Tile ) {

    auto &made { Chunks.made[ Tile ] };
    // the instances of the same model and skin take what the first of them located
    std::map<std::pair<std::uint32_t, std::uint32_t>, TAnimModel const *> twins;
    for( auto const &record : Chunks.store.instances_of( Tile ) ) {
        scene::node_data nodedata;
        nodedata.range_max = record.range_max;
        nodedata.range_min = record.range_min;
        nodedata.type = "model";
        auto *instance { new TAnimModel( nodedata ) };
        instance->Angles( record.angles );
        instance->Scale( record.scale );
        auto &twin { twins[ { record.model, record.skin } ] };
        instance->Load( Chunks.store.name( record.model ), Chunks.store.name( record.skin ), twin, nullptr, nullptr, record.transition );
        if( instance->Model() == nullptr ) {
            delete instance;
            continue;
        }
        if( twin == nullptr ) { twin = instance; }
        if( auto const *placement { world_geometry::session_scenery_placement() }; placement != nullptr ) {
            // as the load places an instance of the scenery (place_instance() of the serializer)
            instance->location( placement->place( record.location ) );
            instance->basis( placement->frame( record.location ) );
        }
        else {
            instance->location( record.location );
        }
        Region->insert( instance );
        made.push_back( instance );
    }
    // what was put into the scene now isn't a statement of the scenery file (scene::basic_region::note_insert)
    Region->take_insert();
    Chunks.madecount += made.size();
    Chunks.store.loaded( Tile, true );
}

// takes the instances of the tile out of the scene; they're deleted some frames later
void drop_tile( chunk_state &Chunks, std::size_t const Tile ) {

    if( auto lookup { Chunks.made.find( Tile ) }; lookup != Chunks.made.end() ) {
        for( auto *instance : lookup->second ) {
            if( GfxRenderer ) {
                GfxRenderer->Forget_Node( instance );
            }
            Region->erase( instance );
            Chunks.retired.emplace_back( instance, retire_frames );
        }
        Chunks.madecount -= lookup->second.size();
        Chunks.made.erase( lookup );
    }
    Chunks.store.loaded( Tile, false );
}

void delete_retired( chunk_state &Chunks ) {

    std::erase_if( Chunks.retired, []( std::pair<TAnimModel *, int> &Item ) {
        if( --Item.second <= 0 ) {
            delete Item.first;
            return true;
        }
        return false; } );
}

// a model of a platform or of what stands on one: peron in the name of its file or of its folder (peronowe/). the deer look for them
// among the instances of the cells (world/deer.cpp, platform_model), farther than a tile may be made, so they stay out of the tiles
bool platform_model( TModel3d const &Model ) {

    return ToLower( Model.NameGet() ).find( "peron" ) != std::string::npos;
}

void update_tiles( chunk_state &Chunks, std::size_t const Budget ) {

    // the tiles are of the plane of the scenery, where the camera is located on a scenery put onto a body
    auto const *placement { world_geometry::session_scenery_placement() };
    auto const plan { Chunks.store.update( placement != nullptr ? placement->locate( Global.pCamera.Pos ) : Global.pCamera.Pos, range_scale(), drop_margin, Budget ) };
    for( auto const tile : plan.drop ) {
        drop_tile( Chunks, tile );
    }
    for( auto const tile : plan.load ) {
        make_tile( Chunks, tile );
    }
}

// an instance of a model with no smoke, which isn't a platform
bool plain_model( TAnimModel const &Instance ) {

    return Instance.Model() != nullptr && Instance.Model()->smoke_sources().empty() && false == platform_model( *Instance.Model() );
}

// an instance with no name and a model with no smoke, which isn't a platform: what a tile may keep, if a record holds all of it
bool unnamed_plain_model( TAnimModel const &Instance ) {

    return Instance.name().empty() && plain_model( Instance );
}

} // namespace

bool surroundings_instance( TAnimModel const &Instance ) {

    return unnamed_plain_model( Instance ) && Instance.surroundings().has_value();
}

bool named_surroundings_instance( TAnimModel const &Instance ) {

    return false == Instance.name().empty() && plain_model( Instance ) && Instance.surroundings().has_value();
}

namespace {

// how the instance looks in a tile, if it's of the kind the tiles take
auto candidate_appearance( TAnimModel const &Instance ) -> decltype( Instance.surroundings() ) {

    if( false == chunking() || false == unnamed_plain_model( Instance ) ) { return {}; }
    return Instance.surroundings();
}

} // namespace

bool chunk_candidate( TAnimModel const &Instance ) {

    return candidate_appearance( Instance ).has_value();
}

bool chunk_instance( TAnimModel const &Instance, glm::dvec3 const &Local ) {

    auto const appearance { candidate_appearance( Instance ) };
    if( false == appearance.has_value() ) { return false; }

    auto &chunks { state() };
    // an instance of a region of the logic loaded during the simulation, once the tiles are written, is made as it is
    if( chunks.store.spilled() ) { return false; }
    scene::chunk_instance record;
    record.model = chunks.store.name( appearance->model );
    record.skin = chunks.store.name( appearance->skin );
    record.location = Local;
    record.angles = Instance.Angles();
    record.scale = Instance.Scale();
    record.range_max = appearance->range_max;
    record.range_min = appearance->range_min;
    record.transition = Instance.transition();
    if( false == chunks.store.add( record ) ) {
        ++chunks.kept;
        return false;
    }
    return true;
}

void finish_chunks( std::string const &File ) {

    auto &chunks { state() };
    if( chunks.store.instances() == 0 ) { return; }
    if( auto const failure { chunks.store.spill( File ) }; false == failure.empty() ) {
        ErrorLog( "Bad surroundings cache: \"" + File + "\" couldn't be written (" + failure + "), the tiles stay in memory" );
    }
    WriteLog( std::format(
        "world.chunks: {} model instances in {} tiles of 1024 m{}; {} could go into no tile and stay as they were",
        chunks.store.instances(), chunks.store.chunks(),
        ( chunks.store.spilled() ? std::format( ", read from \"{}\"", File ) : std::string { ", kept in memory" } ),
        chunks.kept ) );
    // the tiles around the camera, all of them, before the first frame. the test mode makes none: it measures the run, and the tiles
    // would only depend on where its camera was
    if( false == Global.test.enabled ) {
        update_tiles( chunks, chunks.store.chunks() );
    }
}

void update_chunks() {

    auto &chunks { state() };
    if( chunks.store.chunks() == 0 || Global.test.enabled ) { return; }
    delete_retired( chunks );
    update_tiles( chunks, tiles_per_frame );
}

void clear_chunks() {

    auto &chunks { state() };
    for( auto const &[ tile, instances ] : chunks.made ) {
        for( auto *instance : instances ) {
            if( GfxRenderer ) {
                GfxRenderer->Forget_Node( instance );
            }
            delete instance;
        }
    }
    for( auto const &[ instance, frames ] : chunks.retired ) {
        delete instance;
    }
    chunks.made.clear();
    chunks.retired.clear();
    chunks.store.clear();
    chunks.kept = 0;
    chunks.madecount = 0;
}

std::string chunks_report() {

    auto const &chunks { state() };
    if( chunks.store.chunks() == 0 ) { return {}; }
    return std::format(
        "chunks of the surroundings: {} tiles, {} with their instances made; {} of {} instances made, {:.1f} MB of records in memory",
        chunks.store.chunks(), chunks.store.loaded_chunks(), chunks.madecount, chunks.store.instances(),
        static_cast<double>( chunks.store.memory() ) / ( 1024.0 * 1024.0 ) );
}

} // simulation
