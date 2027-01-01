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
#include "simulation/simulationsnapshotworld.h"
#include "simulation/simulationstateserializer.h"
#include "model/AnimModel.h"
#include "model/Model3d.h"
#include "rendering/renderer.h"
#include "utilities/Globals.h"
#include "utilities/Logs.h"
#include "utilities/utilities.h"
#include "world/worldgeometry.h"
#include "world/worldimport.h"
#include "world/worldload.h"
#include "world/worldtiles.h"
#include "utilities/workerpool.h"
#include "simulation/keptmodels.h"
#include "vehicle/DynObj.h"

#include <algorithm>
#include <charconv>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <deque>
#include <format>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <ranges>
#include <span>
#include <stop_token>
#include <string_view>
#include <thread>
#include <unordered_map>
#include <unordered_set>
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

// the side of a tile of the surroundings of version 8, as of the tiles of world.chunks
constexpr double tile_side { 1024.0 };
// the side of a region of the logic (world_geometry::logic_region_level), whose statements that only show are made as the camera comes
constexpr double logic_side { 8192.0 };
// the side given a region of the logic which isn't a tile of the plane: whatever the camera's place, it's made and kept
constexpr double everywhere_side { 1.0e12 };
// the time of a frame the statements of the tiles of version 8 are made in
constexpr std::chrono::milliseconds make_budget { 4 };
// the threads which read the files of the tiles, and the most files asked of them at a time
constexpr std::size_t reader_threads { 2 };
constexpr std::size_t reads_asked { 4 };
// a camera which moved farther than this between two frames jumped: the ring around it is made at once
constexpr double jump_distance { 2.0 * tile_side };

// the files of the tiles read on threads of their own: asked by the main thread, read with nothing shared (world_load::ReadRegionFile()),
// taken back by the main thread
class tile_reader {
public:
    struct read {
        std::size_t tile { 0 };
        std::unique_ptr<world_load::ReadRegion> region;
    };

    tile_reader() = default;
    tile_reader( tile_reader const & ) = delete;
    tile_reader &operator=( tile_reader const & ) = delete;
    ~tile_reader() { stop(); }

    void ask( std::size_t const Tile, std::string Package, std::string File ) {
        if( m_threads.empty() ) {
            for( std::size_t index = 0; index < reader_threads; ++index ) {
                m_threads.emplace_back( [ this ]( std::stop_token const Stop ) { work( Stop ); } );
            }
        }
        {
            std::scoped_lock const lock { m_lock };
            m_jobs.emplace_back( Tile, std::move( Package ), std::move( File ) );
            ++m_pending;
        }
        m_wake.notify_one();
    }
    // the files read since the last call
    std::vector<read> take() {
        std::scoped_lock const lock { m_lock };
        m_pending -= m_done.size();
        return std::exchange( m_done, {} );
    }
    // the files asked and not taken yet
    std::size_t pending() const {
        std::scoped_lock const lock { m_lock };
        return m_pending;
    }
    // waits till all the files asked are read; then take() gives them all
    void finish() {
        std::unique_lock lock { m_lock };
        m_idle.wait( lock, [ this ] { return m_jobs.empty() && m_working == 0; } );
    }
    void stop() {
        for( auto &thread : m_threads ) {
            thread.request_stop();
        }
        m_wake.notify_all();
        m_threads.clear();
        std::scoped_lock const lock { m_lock };
        m_jobs.clear();
        m_done.clear();
        m_pending = 0;
    }

private:
    struct job {
        std::size_t tile { 0 };
        std::string package;
        std::string file;
    };

    void work( std::stop_token const Stop ) {
        while( true ) {
            job next;
            if( std::unique_lock lock { m_lock }; m_wake.wait( lock, Stop, [ this ] { return false == m_jobs.empty(); } ) ) {
                next = std::move( m_jobs.front() );
                m_jobs.pop_front();
                ++m_working;
            }
            else {
                return;
            }
            auto region { world_load::ReadRegionFile( next.package, next.file ) };
            {
                std::scoped_lock const lock { m_lock };
                m_done.emplace_back( next.tile, std::move( region ) );
                --m_working;
            }
            m_idle.notify_all();
        }
    }

    mutable std::mutex m_lock;
    std::condition_variable_any m_wake;
    std::condition_variable m_idle;
    std::deque<job> m_jobs;
    std::vector<read> m_done;
    std::size_t m_working { 0 };
    std::size_t m_pending { 0 };
    std::vector<std::jthread> m_threads;
};

// a tile of the surroundings of version 8: its file, where it is, and what of it is made
struct stream_tile {
    std::string package;
    std::string file;
    std::unique_ptr<world_load::ReadRegion> region; // read, while it waits to be made and while it is made
    // where the making goes on from: the run, the statement in it, and the statement counted over the runs
    std::size_t run { 0 };
    std::size_t statement { 0 };
    std::size_t counted { 0 };
    // what each statement made the first time, by the count over the runs: 0 not made yet, 1 the model instances of the surroundings
    // alone, made anew each time, 2 something which stays in the scene (shapes, lines, an instance of another kind), made once
    std::vector<std::uint8_t> kinds;
    std::vector<TAnimModel *> made; // the instances let go of with the tile
    std::vector<TAnimModel *> kept; // the instances of the surroundings the statements made once made, which stay
    // the named instances of the logic made with it (world_load::Streamed()), in simulation::Instances while they're made
    std::vector<TAnimModel *> named;
    std::size_t shapes { 0 }; // the shapes and lines its statements put into the region, which go with it (basic_region::OwnShapes())
    scene::tile_request request; // whether the camera wants it, and whether its file is being read
    // a region of the logic, made with the scenery but for its statements that only show (world_load::Part::shows), which are made here.
    // its file is read again as the camera comes, as a tile's is: its statements read stay in memory only while it's made
    bool logic { false };
};

// the streaming of the tiles of the surroundings of version 8
struct surroundings_stream {
    std::vector<stream_tile> tiles;
    std::vector<glm::dvec3> middles; // of the tiles, in the plane of the scenery
    std::vector<double> sides; // of the tiles: a tile of the surroundings, or a region of the logic
    std::vector<bool> loaded; // stream_tile::loaded of each, for scene::ask_tiles()
    tile_reader reader;
    state_serializer *serializer { nullptr };
    // the tiles read, to be made in turn, and the placement of the run being made of the first of them
    std::deque<std::size_t> making;
    scene::scratch_data scratchpad;
    std::optional<glm::dvec3> camera; // where the camera was at the last update
    std::size_t madecount { 0 }; // instances made, of the tiles made now
    std::size_t keptcount { 0 }; // instances of the surroundings which stay
    std::size_t keptstatements { 0 }; // statements of the tiles made once, which stay: they make more than the models of the tiles
    std::size_t madeshapes { 0 }; // shapes and lines, of the tiles made now
    std::size_t reads { 0 }; // files of the tiles read
    std::size_t startreads { 0 }; // of these, before the first frame
    // when the log last told of the files read, and how many were read then
    std::chrono::steady_clock::time_point logged {};
    std::size_t loggedreads { 0 };
};

struct chunk_state {
    scene::chunk_store store;
    surroundings_stream stream;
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
        && state().stream.tiles.empty()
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
        auto instance { std::make_unique<TAnimModel>( nodedata ) };
        instance->Angles( record.angles );
        instance->Scale( record.scale );
        auto &twin { twins[ { record.model, record.skin } ] };
        instance->Load( Chunks.store.name( record.model ), Chunks.store.name( record.skin ), twin, nullptr, nullptr, record.transition );
        if( instance->Model() == nullptr ) {
            continue;
        }
        if( twin == nullptr ) { twin = instance.get(); }
        if( auto const *placement { world_geometry::session_scenery_placement() }; placement != nullptr ) {
            // as the load places an instance of the scenery (place_instance() of the serializer)
            instance->location( placement->place( record.location ) );
            instance->basis( placement->frame( record.location ) );
        }
        else {
            instance->location( record.location );
        }
        Region->insert( instance.get() );
        made.push_back( instance.release() );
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
        if( --Item.second > 0 ) {
            return false;
        }
        std::unique_ptr<TAnimModel> const owned { Item.first };
        return true; } );
}

// deletes the instances, which the renderer lets go of first
void delete_instances( std::vector<TAnimModel *> const &Made ) {

    for( auto *instance : Made ) {
        std::unique_ptr<TAnimModel> const owned { instance };
        if( GfxRenderer ) {
            GfxRenderer->Forget_Node( instance );
        }
    }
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

// what a statement of a tile of version 8 made the first time (stream_tile::kinds)
constexpr std::uint8_t kind_unknown { 0 };
constexpr std::uint8_t kind_each { 1 };
constexpr std::uint8_t kind_once { 2 };
// the owner of the shapes and lines of the statement being made (basic_region::OwnShapes()), till it's known whether they go with its tile
constexpr std::uint32_t statement_owner { 0xffff'ffff };

// the owner of the shapes and lines of the tile, which go with it: one more than its place in the stream, 0 being the scenery's
std::uint32_t tile_owner( surroundings_stream const &Stream, stream_tile const &Tile ) {
    return static_cast<std::uint32_t>( &Tile - Stream.tiles.data() ) + 1;
}

// the middle of the tile whose file has the name (surroundings/<tile>.eu07), in the plane of the scenery; none for another name
std::optional<glm::dvec3> file_tile_middle( std::string_view const File ) {

    auto name { File.substr( File.find_last_of( '/' ) + 1 ) };
    if( false == name.ends_with( ".eu07" ) ) { return {}; }
    name.remove_suffix( std::string_view { ".eu07" }.size() );
    std::uint64_t raw { 0 };
    if( auto const [ end, error ] { std::from_chars( name.data(), name.data() + name.size(), raw, 16 ) }; error != std::errc {} || end != name.data() + name.size() ) {
        return {};
    }
    auto const tile { world_geometry::tile_id::from_raw( raw ) };
    if( false == tile.valid() || false == tile.planar() || tile.level() != world_geometry::surroundings_tile_level ) { return {}; }
    return world_geometry::to_metres( world_geometry::plane_tile_centre( tile ) );
}

// the camera in the plane of the scenery, and the point it goes to: a tile ahead in the direction it looks, and where it moves in 20 s
glm::dvec3 stream_camera() {

    auto const *placement { world_geometry::session_scenery_placement() };
    return placement != nullptr ? placement->locate( Global.pCamera.Pos ) : Global.pCamera.Pos;
}

glm::dvec3 stream_ahead() {

    auto ahead { Global.pCamera.Pos + Global.pCamera.Velocity * 20.0 };
    if( auto const look { Global.pCamera.LookAt - Global.pCamera.Pos }; glm::length( look ) > 0.0 ) {
        ahead += glm::normalize( look ) * tile_side;
    }
    auto const *placement { world_geometry::session_scenery_placement() };
    return placement != nullptr ? placement->locate( ahead ) : ahead;
}

// how far from the camera the tiles are made: as far as the walk draws anything (rendering/common/scenewalk.cpp), and one tile more
double stream_reach() {
    return static_cast<double>( Global.BaseDrawRange ) * Global.fDistanceFactor + 250.0 + tile_side;
}

// the serializer notes what the statements make while it is set (state_serializer::make_into()), till the end of the scope
class making_into {
public:
    making_into( state_serializer &Serializer, state_serializer::tile_made &Made ) : m_serializer { Serializer } { m_serializer.make_into( &Made ); }
    making_into( making_into const & ) = delete;
    making_into &operator=( making_into const & ) = delete;
    ~making_into() { m_serializer.make_into( nullptr ); }

private:
    state_serializer &m_serializer;
};

// makes the statement of the tile: the first time always, then unless what it made stays in the scene
void make_statement( surroundings_stream &Stream, stream_tile &Tile, world_load::Statement &Statement ) {

    // of a region of the logic, what places and what only shows: the rest was made with the scenery
    if( Tile.logic && false == ( Statement.Shows() || Statement.Places() ) ) { return; }
    if( Tile.counted < Tile.kinds.size() && Tile.kinds[ Tile.counted ] == kind_once ) { return; }
    // a model the scenery refers to since it was compiled stands already (state_serializer::make_surroundings_models())
    if( world_load::MadeAtStart( Statement ) ) { return; }
    state_serializer::tile_made made;
    made.again = Tile.counted < Tile.kinds.size() && Tile.kinds[ Tile.counted ] != kind_unknown;
    auto &region { *Region };
    auto const owned { region.OwnedInserted() };
    region.OwnShapes( statement_owner );
    {
        making_into const noting { *Stream.serializer, made };
        scene::node_data const node;
        world_load::Context context { *Stream.serializer, Stream.scratchpad, node };
        Statement.Make( context );
    }
    region.OwnShapes( 0 );
    auto const shapes { region.OwnedInserted() - owned };
    if( Tile.kinds.size() <= Tile.counted ) {
        Tile.kinds.resize( Tile.counted + 1, kind_unknown );
    }
    // the parts that stay (a lamp, smoke, a platform) are made the first time alone, into the tables (state_serializer::tile_made::kept)
    Stream.keptcount += made.kept;
    // a statement of what the text way marks as staying, or with nothing which goes with the tile, is made once
    if( made.stays || ( made.models.empty() && made.named.empty() && shapes == 0 && ( Statement.Shows() || made.kept != 0 ) ) ) {
        region.AdoptShapes( statement_owner, 0 );
        Tile.kinds[ Tile.counted ] = kind_once;
        Tile.kept.insert( Tile.kept.end(), made.models.begin(), made.models.end() );
        Stream.keptcount += made.models.size();
        ++Stream.keptstatements;
        return;
    }
    region.AdoptShapes( statement_owner, tile_owner( Stream, Tile ) );
    Tile.shapes += shapes;
    Stream.madeshapes += shapes;
    Tile.kinds[ Tile.counted ] = kind_each;
    Tile.made.insert( Tile.made.end(), made.models.begin(), made.models.end() );
    Tile.named.insert( Tile.named.end(), made.named.begin(), made.named.end() );
    Stream.madecount += made.models.size() + made.named.size();
}

// makes the statements of the tile from where it stopped, till the time runs out (none: all of them). returns: whether all are made
bool make_tile_part( surroundings_stream &Stream, stream_tile &Tile, std::optional<std::chrono::steady_clock::time_point> const &Until ) {

    auto const &runs { Tile.region->runs };
    for( ; Tile.run < runs.size(); ++Tile.run, Tile.statement = 0 ) {
        if( Tile.statement == 0 ) {
            // each run begins with no placement
            Stream.scratchpad = scene::scratch_data {};
        }
        auto const &statements { runs[ Tile.run ].statements };
        for( ; Tile.statement < statements.size(); ++Tile.statement, ++Tile.counted ) {
            if( Until.has_value() && std::chrono::steady_clock::now() >= *Until ) { return false; }
            make_statement( Stream, Tile, *statements[ Tile.statement ] );
        }
    }
    return true;
}

// makes the tiles read, in turn, till the time runs out (none: all of them)
void make_tiles( surroundings_stream &Stream, std::optional<std::chrono::steady_clock::time_point> const &Until ) {

    // world.planet: the statements go onto the body where the load put the rest of the scenery
    world_geometry::scenery_placement_scope const placed;
    while( false == Stream.making.empty() ) {
        auto &tile { Stream.tiles[ Stream.making.front() ] };
        auto const done { make_tile_part( Stream, tile, Until ) };
        // what was put into the scene now isn't a statement of the scenery file (scene::basic_region::note_insert)
        Region->take_insert();
        if( false == done ) { return; }
        // the shapes of all its statements merged, their geometry made
        Region->MakeOwnedGeometry( tile_owner( Stream, tile ) );
        tile.region.reset();
        tile.run = 0;
        tile.statement = 0;
        tile.counted = 0;
        Stream.making.pop_front();
    }
}

// the file of a tile read: to be made, if the camera still wants the tile
void accept_read( surroundings_stream &Stream, std::size_t const Index, std::unique_ptr<world_load::ReadRegion> Read ) {

    auto &tile { Stream.tiles[ Index ] };
    ++Stream.reads;
    if( false == tile.request.Read() ) { return; }
    if( false == Read->failure.empty() ) {
        // it stays asked for, with nothing made of it, so that it isn't read again and again
        ErrorLog( std::format( R"(Bad scenario: the tile of the surroundings "{}/{}" can't be read: {})", tile.package, tile.file, Read->failure ) );
        return;
    }
    tile.region = std::move( Read );
    Stream.making.push_back( Index );
}

// the named instances of the logic of the tile: their state kept by their names, out of the scene and of the table of the instances
void drop_named( chunk_state &Chunks, stream_tile &Tile ) {

    if( Tile.named.empty() ) { return; }
    for( auto *instance : Tile.named ) {
        kept_models::KeepModel( *instance );
        if( GfxRenderer ) {
            GfxRenderer->Forget_Node( instance );
        }
        Region->erase( instance );
    }
    std::unordered_set<TAnimModel const *> const named { Tile.named.begin(), Tile.named.end() };
    for( auto *instance : Instances.take_out( [ &named ]( TAnimModel const *Instance ) { return named.contains( Instance ); } ) ) {
        Chunks.retired.emplace_back( instance, retire_frames );
    }
    Chunks.stream.madecount -= Tile.named.size();
    Tile.named.clear();
}

// takes the instances of the tile out of the scene, they're deleted some frames later, and lets go of what was read of it. the parts of its
// named instances on the move are brought to their ends (SettleParts()); a tile with one whose event waits for the end stays till it stops
void drop_stream_tile( chunk_state &Chunks, std::size_t const Index ) {

    auto &stream { Chunks.stream };
    auto &tile { stream.tiles[ Index ] };
    auto waits { false };
    for( auto const *instance : tile.named ) {
        waits = SettleParts( *instance ) || waits;
    }
    if( waits ) { return; }
    drop_named( Chunks, tile );
    tile.request.loaded = false;
    stream.loaded[ Index ] = false;
    tile.region.reset();
    tile.run = 0;
    tile.statement = 0;
    tile.counted = 0;
    std::erase( stream.making, Index );
    for( auto *instance : tile.made ) {
        if( GfxRenderer ) {
            GfxRenderer->Forget_Node( instance );
        }
        Region->erase( instance );
        Chunks.retired.emplace_back( instance, retire_frames );
    }
    stream.madecount -= tile.made.size();
    tile.made.clear();
    Region->DropShapes( tile_owner( stream, tile ) );
    stream.madeshapes -= tile.shapes;
    tile.shapes = 0;
}

// asks for the file of the tile
void ask_tile( surroundings_stream &Stream, std::size_t const Index ) {

    auto &tile { Stream.tiles[ Index ] };
    Stream.loaded[ Index ] = true;
    if( tile.request.Want() ) {
        Stream.reader.ask( Index, tile.package, tile.file );
    }
}

// the ring around the camera at once: the tiles it wants read, on the threads of a pool and of the reader, and all of the tiles read made
void make_ring( chunk_state &Chunks, glm::dvec3 const &Camera ) {

    auto &stream { Chunks.stream };
    auto const ask { scene::ask_tiles( stream.middles, stream.loaded, stream.sides, Camera, Camera, stream_reach(), tile_side ) };
    for( auto const index : ask.drop ) {
        drop_stream_tile( Chunks, index );
    }
    // a tile whose file the reader reads already comes with the files asked before
    std::vector<std::size_t> reads;
    for( auto const index : ask.load ) {
        stream.loaded[ index ] = true;
        if( stream.tiles[ index ].request.Want() ) {
            reads.push_back( index );
        }
    }
    std::vector<std::unique_ptr<world_load::ReadRegion>> read( reads.size() );
    worker_pool pool { std::chrono::microseconds { 0 } };
    pool.run( reads.size(), worker_pool::capacity(), [ &stream, &reads, &read ]( std::size_t const Index ) {
        auto const &tile { stream.tiles[ reads[ Index ] ] };
        read[ Index ] = world_load::ReadRegionFile( tile.package, tile.file ); } );
    for( std::size_t index = 0; index < read.size(); ++index ) {
        accept_read( stream, reads[ index ], std::move( read[ index ] ) );
    }
    // the files asked before, of the tiles the camera still wants
    stream.reader.finish();
    for( auto &done : stream.reader.take() ) {
        accept_read( stream, done.tile, std::move( done.region ) );
    }
    make_tiles( stream, std::nullopt );
}

// the tiles of version 8 the camera at its place now asks for: read on the threads of the reader, made a portion a frame; after a jump
// the ring at once
void update_stream( chunk_state &Chunks ) {

    auto &stream { Chunks.stream };
    auto const camera { stream_camera() };
    auto const jumped { stream.camera.has_value() && glm::length( camera - *stream.camera ) > jump_distance };
    stream.camera = camera;
    if( jumped ) {
        make_ring( Chunks, camera );
        return;
    }
    for( auto &done : stream.reader.take() ) {
        accept_read( stream, done.tile, std::move( done.region ) );
    }
    auto const ask { scene::ask_tiles( stream.middles, stream.loaded, stream.sides, camera, stream_ahead(), stream_reach(), tile_side ) };
    for( auto const index : ask.drop ) {
        drop_stream_tile( Chunks, index );
    }
    for( auto const index : ask.load ) {
        if( stream.reader.pending() >= reads_asked ) { break; }
        ask_tile( stream, index );
    }
    auto const now { std::chrono::steady_clock::now() };
    make_tiles( stream, now + make_budget );
    if( stream.reads != stream.loggedreads && now - stream.logged >= std::chrono::minutes { 1 } ) {
        stream.logged = now;
        stream.loggedreads = stream.reads;
        WriteLog( std::format(
            "World tiles: {} files of the tiles of the surroundings read since the first frame; {} tiles made now, {} model instances and {} shapes and lines in them; {} statements made once and kept, with {} model instances",
            stream.reads - stream.startreads, std::ranges::count( stream.loaded, true ), stream.madecount, stream.madeshapes, stream.keptstatements, stream.keptcount ) );
    }
}

// an instance with no name and a model with no smoke, which isn't a platform: what a tile may keep, if a record holds all of it
bool unnamed_plain_model( TAnimModel const &Instance ) {

    if( false == Instance.name().empty() ) { return false; }
    return plain_model( Instance );
}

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

bool stream_surroundings() {

    return Global.world_load_records
        && Global.world_load_tiles
        && false == Global.editor_session
        && false == Global.test.build_caches
        // the buffer stops by the models at the free ends (physics.bufferstops auto) look for every model at the start
        && Global.buffer_stops != global_settings::bufferstop_mode::automatic
        && ( false == world_geometry::current_body().curved() || world_geometry::session_scenery_placement() != nullptr );
}

void add_surroundings( std::string const &Package, std::vector<std::string> const &Files ) {

    auto &stream { state().stream };
    for( auto const &file : Files ) {
        auto const middle { file_tile_middle( file ) };
        if( false == middle.has_value() ) {
            ErrorLog( std::format( R"(Bad scenario: the file of the surroundings "{}/{}" isn't named as a tile, it is left out)", Package, file ) );
            continue;
        }
        auto &tile { stream.tiles.emplace_back() };
        tile.package = Package;
        tile.file = file;
        stream.middles.push_back( *middle );
        stream.sides.push_back( tile_side );
        stream.loaded.push_back( false );
    }
}

std::vector<std::pair<std::string, std::string>> SurroundingsFiles() {

    std::vector<std::pair<std::string, std::string>> files;
    for( auto const &tile : state().stream.tiles ) {
        files.emplace_back( tile.package, tile.file );
    }
    return files;
}

void leave_out_surroundings( std::vector<std::size_t> const &Places ) {

    auto &stream { state().stream };
    for( auto const place : Places | std::views::reverse ) {
        auto const offset { static_cast<std::ptrdiff_t>( place ) };
        stream.tiles.erase( stream.tiles.begin() + offset );
        stream.middles.erase( stream.middles.begin() + offset );
        stream.sides.erase( stream.sides.begin() + offset );
        stream.loaded.erase( stream.loaded.begin() + offset );
    }
}

namespace {

// whether any statement of the run only shows
bool any_shows( world_load::ReadRegion::Run const &Run ) {

    return std::ranges::any_of( Run.statements, []( std::unique_ptr<world_load::Statement> const &Statement ) { return Statement->Shows(); } );
}

} // namespace

void add_shows( std::vector<std::unique_ptr<world_load::ReadRegion>> &&Regions ) {

    // taken over, so that they are let go of here
    auto const regions { std::move( Regions ) };
    auto &stream { state().stream };
    for( auto const &region : regions ) {
        if( false == std::ranges::any_of( region->runs, &any_shows ) ) { continue; }
        auto const tile { world_geometry::tile_id::from_raw( region->region ) };
        auto const ofplane { tile.valid() && tile.planar() && tile.level() == world_geometry::logic_region_level };
        auto &unit { stream.tiles.emplace_back() };
        unit.package = region->package;
        unit.file = region->file;
        unit.logic = true;
        stream.middles.push_back( ofplane ? world_geometry::to_metres( world_geometry::plane_tile_centre( tile ) ) : glm::dvec3 { 0.0 } );
        stream.sides.push_back( ofplane ? logic_side : everywhere_side );
        stream.loaded.push_back( false );
    }
}

void finish_surroundings( state_serializer &Serializer ) {

    auto &chunks { state() };
    auto &stream { chunks.stream };
    if( stream.tiles.empty() ) { return; }
    stream.serializer = &Serializer;
    auto const start { std::chrono::steady_clock::now() };
    // the camera isn't placed yet: the ring is made where the player sees first
    std::optional<glm::dvec3> vehicle;
    if( Global.local_start_vehicle != "ghostview" ) {
        if( auto const *found { Vehicles.find( Global.local_start_vehicle ) }; found != nullptr ) {
            vehicle = found->GetPosition();
        }
    }
    stream.camera = scene::stream_start( vehicle, snapshot::start_camera().position, world_geometry::session_scenery_placement() );
    make_ring( chunks, *stream.camera );
    stream.startreads = stream.reads;
    auto const logic { static_cast<std::size_t>( std::ranges::count_if( stream.tiles, []( stream_tile const &Tile ) { return Tile.logic; } ) ) };
    if( logic != 0 ) {
        auto const made { std::ranges::count_if( stream.tiles, []( stream_tile const &Tile ) { return Tile.logic && Tile.request.loaded; } ) };
        WriteLog( std::format( "World tiles: what only shows of {} of the {} regions of the logic made before the first frame", made, logic ) );
    }
    WriteLog( std::format(
        "World tiles: {} of the {} files of the tiles of the surroundings read and made before the first frame, {} model instances in them; {} statements made once and kept, with {} model instances; in {} ms, around {:.0f} {:.0f} of the plane ({})",
        stream.startreads, stream.tiles.size() - logic, stream.madecount, stream.keptstatements, stream.keptcount,
        std::chrono::duration_cast<std::chrono::milliseconds>( std::chrono::steady_clock::now() - start ).count(),
        stream.camera->x, stream.camera->z, vehicle.has_value() ? Global.local_start_vehicle : std::string { "the free camera" } ) );
}

void update_chunks() {

    auto &chunks { state() };
    if( Global.test.enabled ) { return; }
    delete_retired( chunks );
    if( false == chunks.stream.tiles.empty() && chunks.stream.serializer != nullptr ) {
        update_stream( chunks );
    }
    // the instances world.chunks took into its tiles before the first package of version 8 came
    if( chunks.store.chunks() != 0 ) {
        update_tiles( chunks, tiles_per_frame );
    }
}

std::size_t StreamedTiles() {

    return state().stream.tiles.size();
}

void ForgetStreamed( TAnimModel const *Instance ) {

    auto &stream { state().stream };
    for( auto &tile : stream.tiles ) {
        if( std::erase( tile.named, Instance ) != 0 ) {
            --stream.madecount;
            return;
        }
    }
}

void clear_chunks() {

    auto &chunks { state() };
    for( auto const &[ tile, instances ] : chunks.made ) {
        delete_instances( instances );
    }
    for( auto const &[ instance, frames ] : chunks.retired ) {
        std::unique_ptr<TAnimModel> const owned { instance };
    }
    chunks.made.clear();
    chunks.retired.clear();
    chunks.store.clear();
    // the tiles of version 8: the threads stopped first, then their instances, the ones which stay too
    auto &stream { chunks.stream };
    stream.reader.stop();
    for( auto const &tile : stream.tiles ) {
        delete_instances( tile.made );
        delete_instances( tile.kept );
        // the named ones are deleted with the table of the instances
    }
    stream.tiles.clear();
    stream.middles.clear();
    stream.sides.clear();
    stream.loaded.clear();
    stream.making.clear();
    stream.serializer = nullptr;
    stream.camera.reset();
    stream.madecount = 0;
    stream.keptcount = 0;
    stream.keptstatements = 0;
    stream.madeshapes = 0;
    stream.reads = 0;
    stream.startreads = 0;
    stream.logged = {};
    stream.loggedreads = 0;
    chunks.kept = 0;
    chunks.madecount = 0;
}

std::string chunks_report() {

    auto const &chunks { state() };
    if( auto const &stream { chunks.stream }; false == stream.tiles.empty() ) {
        return std::format(
            "tiles of the surroundings of version 8: {} tiles and regions of the logic, {} made or being made; {} instances and {} shapes and lines made with them, {} instances which stay; {} files read, {} of them before the first frame",
            stream.tiles.size(), std::ranges::count( stream.loaded, true ), stream.madecount, stream.madeshapes, stream.keptcount, stream.reads, stream.startreads );
    }
    if( chunks.store.chunks() == 0 ) { return {}; }
    return std::format(
        "chunks of the surroundings: {} tiles, {} with their instances made; {} of {} instances made, {:.1f} MB of records in memory",
        chunks.store.chunks(), chunks.store.loaded_chunks(), chunks.madecount, chunks.store.instances(),
        static_cast<double>( chunks.store.memory() ) / ( 1024.0 * 1024.0 ) );
}

} // simulation
