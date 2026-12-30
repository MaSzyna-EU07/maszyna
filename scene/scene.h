/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <atomic>
#include <chrono>
#include <limits>
#include <numbers>
#include <vector>
#include <deque>
#include <array>
#include <span>
#include <stack>
#include <string_view>
#include <unordered_set>
#include <unordered_map>
#include <map>
#include <memory>
#include <optional>
#include <span>
#include <utility>

#include "utilities/Classes.h"
#include "rendering/geometrybank.h"
#include "scene/scenenode.h"
#include "scene/shapeblocks.h"
#include "scene/shapespill.h"
#include "scene/routeprefetch.h"
#include "scene/sectiongrid.h"
#include "scene/nodeends.h"
#include "world/tractionreach.h"
#include "input/command.h"
#include "utilities/utilities.h"
#include "utilities/detachedcache.h"
#include "utilities/transparenthash.h"
#include "world/worldimport.h"

class opengl46_renderer;
struct map_colored_paths; // world/Segment.h

namespace ai_wire {
struct pantograph_place;
}

namespace scene {

namespace height_layer {
struct Heightmap;
}

int constexpr EU07_CELLSIZE = 250;
int constexpr EU07_SECTIONSIZE = 1000;
// the side of the cubes of space the sections on the tiles of a curved body are looked up by, metres
double constexpr EU07_TILECUBESIZE = 2048.0;
int constexpr EU07_REGIONSIDESECTIONCOUNT = 500; // number of sections along a side of square region
// on a curved body (docs/world-format-eu07.md, step 4) a section is a tile of the cube of this level, 0.6 to 0.85 km across on the
// Earth: within the 1 km of the cells of a section, laid out in the local axes of the body at its middle
int constexpr EU07_SECTIONTILELEVEL = 14;

// a section of the region by its row (along z) and column (along x), counted with the middle of the region at 250, 250 as the region
// always counted them. the region keeps only the sections that hold something, in a map of these keys, ordered row by row: the same
// order as the index of the classic square of 500 x 500 sections, which the binary files (.sbt, .btf) keep
//
// on a curved body the row is the j and the column the i of a tile of the cube of EU07_SECTIONTILELEVEL, and face its face (0 to 5).
// the face is 6 for the sections of the plane, the face of the plane in world_geometry's tiles, so a key of the plane is the one
// it always was and comes in the same order
struct section_key {
    std::int32_t row { 0 };
    std::int32_t column { 0 };
    std::int32_t face { 6 };

    friend constexpr auto operator<=>( section_key const &, section_key const & ) = default;
};
// the section of the point
section_key section_key_at( glm::dvec3 const &Location );
// the middle of the section
glm::dvec3 section_center( section_key const Key );
// the count of the sections of the classic square, and the index of a section in it, as the binary files keep it
std::uint32_t constexpr classic_section_count { static_cast<std::uint32_t>( EU07_REGIONSIDESECTIONCOUNT * EU07_REGIONSIDESECTIONCOUNT ) };
section_key classic_section_key( std::uint32_t const Index );
std::uint32_t classic_section_index( section_key const Key );
// whether the section lies in the classic square, the only ones the binary files can keep
bool classic_section( section_key const Key );
// the region ends at the classic square, unless world.binary (the new world format) lets it reach as far as its nodes do
bool region_bounded();
// the first and the last row or column of a run of them, cut to the region
int region_index_low( int const Index );
int region_index_high( int const Index );
// whether the row and the column lie in the region
bool section_in_region( int const Row, int const Column );
// whether the sections are tiles of the cube of a curved body rather than the squares of the plane; then the sections near a point
// are found by the cubes of space their centres lie in, not by rows and columns around it
bool sections_on_tiles();
// the extensions of the binary files of the scenery (.sbt) and of its terrain files (.btf). an unbounded region keeps its own
// (.unbounded.sbt, .unbounded.btf): a file made with the region ending at +-250 km has the nodes beyond left out or put at the edge,
// and must not stand in for them, nor the other way round. while the unbounded .sbt isn't there, the classic one with nothing at
// the edge of the square is read in its place (basic_region::is_scene(), deserialize())
std::string region_file_extension();
std::string binary_terrain_extension();
// the extension of the binary files of the scenery of the classic square (.sbt)
std::string classic_region_file_extension();
// the binary file of the scenery (.sbt) kept for the scenario file, in the folder of the sceneries, with the extension of the
// region's own files or the one given
std::string region_file_name(std::string const &Scenariofile, std::string_view Extension = region_file_extension());

struct scratch_data {

    struct binary_data {

        bool terrain{ false }; // static geometry comes from binary terrain, its text definitions are skipped
		bool terrain_included{false}; // binary terrain comes from the files named by terrain directives instead of the default one
        bool terrain_default{ false }; // the scenario has usable binary terrain file of its own
        // world.terrain: the shapes go to the cache of the shapes as they're read while the tape is recorded, and come from it while
        // the tape is replayed; never from binary terrain
        bool terrainBlocks{ false };
        // world.terrain.heights: with terrainBlocks, the height layer is made of the terrain while the tape is recorded
        bool terrain_heights{ false };
        // world.terrain.prefabs: with terrainBlocks, while the tape is recorded, the shapes of template instances are noted as they're
        // placed, for the prefabs of the cache of the shapes (scene/prefabblocks.h)
        bool prefabs{ false };
        // with prefabs, the shape being put in the region comes from a template instance
        bool templateShape{ false };
        // the scenario has a usable binary terrain file of its own, which the load without world.terrain would read
        bool terrainClassic{ false };
        // world.terrain gave way to an included SBT file, and the load went on as without the key (include_binary_terrain())
        bool terrainGaveWay{ false };
        std::vector<std::string> terrain_files; // files named by terrain directives; each one is loaded once
        std::size_t geometry_imported{ 0 }; // pieces of static geometry read from the text definitions so far
        std::size_t geometry_skipped{ 0 }; // pieces of static geometry left out so far, as provided by binary terrain
        std::vector<std::string> terrain_textfiles; // terrain files (.txtf with binary .btf version) named by terrain directives so far
        std::vector<std::string> terrain_binaryfiles; // binary versions of these, to be put to use once the scenery is initialized
    };
    binary_data binary;

    struct location_data {

        std::stack<glm::dvec3> offset;
        // per-axis scale stack — mirrors `offset` for the `scale`/`endscale`
        // scenario directives. Effective scale at any nesting depth is the
        // component-wise product of all stack entries (outer `scale 2 2 2` ×
        // inner `scale 1.5 1.5 1.5` yields (3,3,3)). Empty stack means (1,1,1).
        std::stack<glm::vec3> scale;
        glm::vec3 rotation;
    };
    location_data location;

    struct trainset_data {

        std::string name;
        std::string track;
        float offset { 0.f };
        float velocity { 0.f };
        std::vector<TDynamicObject *> vehicles;
        std::vector<int> couplings;
        TDynamicObject * driver { nullptr };
        TTrack * path { nullptr }; // given directly, for a trainset placed in the editor on a path which may have no name
        bool is_open { false };
        bool reversed { false };
        std::unordered_map<std::string, std::string, transparent_string_hash, std::equal_to<>> assignment;
        int skipped { 0 }; // the road vehicles of the trainset left out (test.roadtraffic)
    };
    trainset_data trainset;
    std::size_t skipped_road_vehicles { 0 }; // the road vehicles of the scenery left out (test.roadtraffic)
    std::map<std::string, std::size_t, std::less<>> origins_given_again; // the events gives_origin_again() is true for, counted by the file

    std::string name;
    std::string terrain_name;
    // the maps of the scenario are read from the packages of the source of the world format where they're current (world.source,
    // world.source.read), which hold the geometry a binary terrain file would stand in for
    bool worldSource { false };

    bool initialized { false };
	bool time_initialized { false };
    // the reach of the cells of the catenary as the load of the text had it when it joined the catenary, for the packages it makes
    // (world/tractionreach.h); none of a load which streams the surroundings
    std::vector<traction_reach::Cell> tractionreach;
};

// the turn, the scale and the origin which hold where a point of the scenery is read applied to it, before it goes into the world
inline glm::dvec3 origin_transform( glm::dvec3 Location, scratch_data const &Scratchpad ) {

    if( Scratchpad.location.rotation != glm::vec3( 0, 0, 0 ) ) {
        auto const rotation = glm::radians( Scratchpad.location.rotation );
        Location = glm::rotateY<double>( Location, rotation.y ); // Ra 2014-11: uwzględnienie rotacji
    }
    // Scale applies in local origin space — positions inside a `scale 2 2 2` block
    // are pushed twice as far from the local origin along each axis, so a
    // multi-node-model group (e.g. a building made of separate node models built
    // around a shared origin) ends up looking uniformly scaled rather than just
    // having one piece grow. Per-axis values stretch the assembly anisotropically.
    if( false == Scratchpad.location.scale.empty() ) {
        auto const &s = Scratchpad.location.scale.top();
        Location.x *= static_cast<double>( s.x );
        Location.y *= static_cast<double>( s.y );
        Location.z *= static_cast<double>( s.z );
    }
    if( false == Scratchpad.location.offset.empty() ) {
        Location += Scratchpad.location.offset.top();
    }
    return Location;
}

// whether a point read in an include is the place of the include given once more, where one relative to it belongs.
// a run of a package of the world source has the origins around it as one, their sum (run_opening(), world/worldsource.cpp): an
// include within the origin of another of the same map isn't told there, and its event goes elsewhere than from the text files
inline bool gives_origin_again( glm::dvec3 const &Location, scratch_data const &Scratchpad ) {

    auto offset { Scratchpad.location.offset };
    if( offset.empty() || glm::length( Location ) < 0.01 ) { return false; }
    // the origins add up in the stack: the include's own is what the last one added
    auto origin { offset.top() };
    offset.pop();
    if( false == offset.empty() ) {
        origin -= offset.top();
    }
    return glm::distance( Location, origin ) < 0.01;
}

struct terrain_source;

// a section of the region file (.sbt) waiting to be loaded: with world.binary the file is only looked through as the scenery loads,
// and each section takes its geometry when it comes into use (docs/world-format-eu07.md, step 3)
struct region_block {

    std::shared_ptr<std::string const> file; // the name of the file, shared by its sections
    std::uint64_t offset { 0 }; // the data of the section in the file, after its index and size
    std::uint32_t size { 0 };
    bool own { false }; // the game's own region file of the scenario, which goes when it's found damaged; not a file a scenery names
};

// piece of a binary terrain file holding geometry of a single section, waiting to be loaded
struct terrain_block {

    std::shared_ptr<terrain_source> source; // the file and data shared by its pieces
    std::uint64_t offset { 0 }; // location of the piece in the file
    std::uint32_t size { 0 };
};

// the wire over a pantograph, as far as it was looked for
struct found_wire {

    TTraction *wire { nullptr };
    double height { std::numeric_limits<double>::max() }; // over the base point of the pantograph [m]
};

// basic element of rudimentary partitioning scheme for the section. fixed size, no further subdivision
// TBD, GE#670: replace with quadtree scheme?
class basic_cell {

    friend opengl46_renderer;

public:
// constructors
    basic_cell() = default;
// methods
    // potentially activates event handler with the same name as provided node, and within handler activation range
    void
        on_click( TAnimModel const *Instance ) const;
    // legacy method, finds and assigns traction piece to specified pantograph of provided vehicle
    void
        update_traction( TDynamicObject *Vehicle, int const Pantographindex, ai_wire::pantograph_place const &Place ) const;
    // the lowest wire of the cell over the pantograph at Place, within Halfwidth of its middle, when it's lower than the one found already
    void
        wire_above( ai_wire::pantograph_place const &Place, double const Halfwidth, found_wire &Found ) const;
    // checks whether a wire, not broken, is within reach of a pantograph at specified point: the plane of the pantograph's
    // movement, normal to Front, crosses it over the slide of half width Halfwidth, between Minheight and Maxheight along Up
    bool
        wire_over( glm::dvec3 const &Point, glm::dvec3 const &Front, glm::dvec3 const &Up, glm::dvec3 const &Left, double const Halfwidth, double const Minheight, double const Maxheight ) const;
    // legacy method, polls event launchers within radius around specified point
    void
        update_events() const;
    // legacy method, updates sounds within radius around specified point
    void
        update_sounds() const;
    // legacy method, triggers radio-stop procedure for all vehicles located on paths in the cell
    void
        radio_stop() const;
    // legacy method, adds specified path to the list of pieces undergoing state change
    bool
        RaTrackAnimAdd( TTrack *Track );
    // legacy method, updates geometry for pieces in the animation list
    void
        RaAnimate( unsigned int const Framestamp );
    // whether RaAnimate() has anything to update in the frame
    bool
        animation_pending( unsigned int const Framestamp ) const {
            return ( tTrackAnim != nullptr ) && ( Framestamp != m_framestamp ); }
    // sends content of the class to provided stream
    void
        serialize( std::ostream &Output ) const;
    // restores content of the class from provided stream
    void
        deserialize( std::istream &Input );
    // takes over the content restored from a file into another cell, as deserialize() would have added it to this one
    void
        merge( basic_cell &&Other );
    // sends content of the class in legacy (text) format to provided stream
    void
        export_as_text( std::ostream &Output ) const;
    // adds provided shape to the cell. Candidates: the shapes of the list of the cell the shape goes to (opaque or translucent), to
    // find the one it merges into among them rather than by going through the list; they're kept up to date
    void
        insert( shape_node Shape, shape_spill::MergeCandidates *Candidates = nullptr );
    // what insert() does to the cell for the shape besides holding it: active, its area stretched over the shape
    void
        Stretch( shape_node &Shape );
    // adds provided lines to the cell
    void
        insert( lines_node Lines );
    // world.load.tiles: the shapes and lines of the Owner (shape_node::Owner()) let go of, with their geometry. returns: how many
    std::size_t
        DropOwned( std::uint32_t Owner );
    // the shapes and lines of the owner From given to the owner To, each merged into one of To it would have gone into had it come so
    void
        Adopt( std::uint32_t From, std::uint32_t To );
    // makes the geometry of the shapes and lines which came after those of the cell were made
    void
        MakeLateGeometry( gfx::geometrybank_handle const &Bank, gfx::geometrybank_handle const &shapeBank );
    // adds provided path to the cell
    void
        insert( TTrack *Path );
    // adds provided path to the cell
    void
        insert( TTraction *Traction );
    // adds provided model instance to the cell
    void
        insert( TAnimModel *Instance );
    // adds provided sound instance to the cell
    void
        insert( sound_source *Sound );
    // adds provided event launcher to the cell
    void
        insert( TEventLauncher *Launcher );
    // adds provided memory cell to the cell
    void
        insert( TMemCell *Memorycell );
    // registers provided path in the lookup directory of the cell
    void
        register_end( TTrack *Path );
    // registers provided traction piece in the lookup directory of the cell
    void
        register_end( TTraction *Traction );
    // whether an end of a traction piece is registered in the cell, which find_traction() then looks at
    bool
        holds_traction_end() const {
            return false == m_directories.traction.empty(); }
    // makes the area of the cell reach at least as far from its middle as given (basic_region::RaiseCellReach())
    void
        reach( float const Radius ) {
            m_area.radius = std::max( m_area.radius, Radius ); }
    void
        erase( TTrack *Path );
    void
        unregister_end( TTrack *Path );
    // removes provided model instance from the cell
    void
        erase( TAnimModel *Instance );
    // removes provided memory cell from the cell
    void
        erase( TMemCell const *Memorycell );
    // removes provided traction piece from the cell
    void
        erase( TTraction *Traction );
    void
        unregister_end( TTraction *Traction );
    // removes provided event launcher from the cell
    void
        erase( TEventLauncher *Launcher );
    // removes provided sound source from the cell
    void
        erase( sound_source *Sound );
    // find a vehicle located nearest to specified point, within specified radius. reurns: located vehicle and distance
    std::tuple<TDynamicObject *, float>
        find( glm::dvec3 const &Point, float const Radius, bool const Onlycontrolled, bool const Findbycoupler ) const;
    // finds a path with one of its ends located in specified point. returns: located path and id of the matching endpoint
    std::tuple<TTrack *, int>
        find( glm::dvec3 const &Point, TTrack const *Exclude ) const;
    // finds a traction piece with one of its ends located in specified point. returns: located traction piece and id of the matching endpoint
    std::tuple<TTraction *, int>
        find( glm::dvec3 const &Point, TTraction const *Exclude ) const;
    // finds a traction piece located nearest to specified point, sharing section with specified other piece and powered in specified direction. returns: located traction piece
    std::tuple<TTraction *, int, float>
        find( glm::dvec3 const &Point, TTraction const *Other, int const Currentdirection ) const;
    // sets center point of the cell
    void
        center( glm::dvec3 Center );
    // the paths of the cell
    std::span<TTrack *const>
        paths() const {
            return m_paths; }
	// generates renderable version of held non-instanced geometry in specified geometry bank, the shapes in shapeBank
    void
        create_geometry( gfx::geometrybank_handle const &Bank, gfx::geometrybank_handle const &shapeBank );
    // makes what create_geometry() makes, the paths one after another till the Deadline passes, at least one; the next call goes on
    // where this one stopped, the traction and the lines are made with the last path. returns: whether it's all made
    bool
        MakeGeometry( gfx::geometrybank_handle const &Bank, gfx::geometrybank_handle const &shapeBank, std::chrono::steady_clock::time_point Deadline );
    // whether the geometry of the Path is made, the cell made whole or in part (MakeGeometry())
    bool
        PathMade( TTrack const &Path ) const;
	// the planes of the clumps of grass moved out of the shapes, to be drawn as the blades of the grass near (scene/grassclumps.h)
	void
	    TakeGrassClumps();
	void
	    create_map_geometry(std::vector<gfx::basic_vertex> &Bank, const gfx::geometrybank_handle Extra) const;
	void
	    get_map_active_paths(map_colored_paths &handles) const;
	glm::vec3 find_nearest_track_point(const glm::dvec3 &pos) const;
    // provides access to bounding area data
    bounding_area const &
        area() const {
            return m_area; }
//private:
// types
    using path_sequence = std::vector<TTrack *>;
    using shapenode_sequence = std::vector<shape_node>;
    using linesnode_sequence = std::vector<lines_node>;
    using traction_sequence = std::vector<TTraction *>;
    using instance_sequence = std::vector<TAnimModel *>;
    // Composite key: instances of the same TModel3d sharing the same replacable
    // skin set can be GPU-batched together, but instances with different skins
    // must go to different buckets so each batched draw call uses one consistent
    // material binding. Sub-bucketing here keeps Render_Instanced correct without
    // forcing per-instance material switching inside a single batch.
    struct instance_bucket_key {
        TModel3d *pModel { nullptr };
        std::array<material_handle, 5> skins {};
        // an instance drawn on its own (not instanceable) culled on the gpu as a bucket of its own: it isn't drawn
        // together with other instances of the model, as its submodel tree is prepared and walked for it alone
        TAnimModel const *instance { nullptr };

        bool operator==( instance_bucket_key const &other ) const = default;
    };
    struct instance_bucket_key_hash {
        std::size_t operator()( instance_bucket_key const &k ) const {
            std::size_t h = std::hash<TModel3d *>()( k.pModel );
            for( auto s : k.skins ) {
                // boost-style hash combine
                h ^= std::hash<int>()( s ) + 0x9e3779b9 + ( h << 6 ) + ( h >> 2 );
            }
            h ^= std::hash<TAnimModel const *>()( k.instance ) + 0x9e3779b9 + ( h << 6 ) + ( h >> 2 );
            return h;
        }
    };
    using instance_bucket_map = std::unordered_map< instance_bucket_key, std::vector<TAnimModel *>, instance_bucket_key_hash >;
    // what it takes to cull and place an instance, copied from the instance.
    // a cell can hold thousands of instances, each of them large and placed wherever the memory was free, and a render
    // pass rejects most of them. the renderer makes the copies and goes by them, and reads the instance itself only
    // for the first one of a batch drawn. the layout follows std430, for the copies to be handed to the gpu as they are
    struct instance_record {
        packed_vec3 position { 0.f }; // location of the instance, relative to the origin of the records of its bucket
        float radius { 0.f };
        float rangesquaredmin { 0.f }; // visibility range of the instance
        float rangesquaredmax { 0.f };
        std::uint32_t flags { 0 }; // instance_visible and the others below
        std::uint32_t pad { 0 }; // the copy of the gpu culling keeps there whether the instance was seen in the last frame
        // columns of rotation and scale of the instance; their w: the light state of a lit instance (gfx.instancedlights), and the
        // rails of the dust of a part of the catenary, 1 when known and their height above the origin of the instance
        std::array<glm::vec4, 3> rotationscale {};
    };
    static_assert( sizeof( instance_record ) == 80, "instance_record has to keep its std430 layout" );
    static_assert( offsetof( instance_record, radius ) == 12, "instance_record has to keep its std430 layout" );
    static_assert( offsetof( instance_record, flags ) == 24, "instance_record has to keep its std430 layout" );
    static_assert( offsetof( instance_record, rotationscale ) == 32, "instance_record has to keep its std430 layout" );
    // the flags of an instance_record, one bit each
    static constexpr std::uint32_t instance_visible { 1 << 0 };
    static constexpr std::uint32_t instance_instanceable { 1 << 1 }; // false once an event gave the instance animations or a skin of its own
    static constexpr std::uint32_t instance_lightpoints { 1 << 2 }; // the model has light points seen from afar (TModel3d::HasLightPoints())
    static constexpr std::uint32_t instance_keep_small { 1 << 3 }; // not left out for its small size on screen: a part of the catenary, which has lod ranges of its own
    // caches of a bucket owned by the renderer; emptied whenever the content of the bucket changes
    struct instance_bucket_cache {
        std::vector<instance_record> records; // copies for the instances, in the same order
        glm::dvec3 recordorigin { 0.0 }; // the records hold locations relative to it
        float lodrangesquared { 0.f }; // past it no submodel of the model of the bucket is drawn
        float rangesquared { std::numeric_limits<float>::max() }; // past it no instance of the bucket is drawn: the largest range of its instances, within lodrangesquared
        // bounds of the visible instances of the records, for the tests of a whole bucket: a sphere around their locations
        // (recordcenter, recordlocationradius), the radius of the sphere which holds the instances whole (negative when none
        // of them is visible), and the largest radius of an instance
        glm::dvec3 recordcenter { 0.0 };
        float recordlocationradius { 0.f };
        float recordradius { -1.f };
        float recordradiusmax { 0.f };
        bool recordlightpoints { false }; // the model of the bucket has light points seen from afar
        bool recordkeepsmall { false }; // a visible record has instance_keep_small: the bucket isn't left out for its size
        unsigned int recordsversion { 0 };
        // the frame the light states of the instances of a model with lights were last put in the records (gfx.instancedlights).
        // written last, with the model held (gfx::walk_sync::model_hold), read without it by the walkers to tell whether to take it
        std::atomic<unsigned int> lightsframe { 0 };
        // place of the records in the record buffer of the gpu culling: first record, room, and the generation of
        // the buffer it is good for. gpustale: the records changed since they were sent
        std::uint32_t gpufirst { 0 };
        std::uint32_t gpucapacity { 0 };
        unsigned int gpugeneration { 0 };
        bool gpustale { true };
    };
    struct instance_bucket {
        std::vector<TAnimModel *> instances;
        // the walks of the renderer (gfx::scene_walk, gfx::instance_cull) change the caches through a const bucket. with the
        // walks run in parallel they change them only under the walk lock held exclusive (gfx::walk_sync::change), and the
        // walks which read them hold it shared; otherwise only the thread of the renderer gets to them
        detached_cache<instance_bucket_cache> cache;
    };
    using instance_bucketdata_map = std::unordered_map< instance_bucket_key, instance_bucket, instance_bucket_key_hash >;
    using sound_sequence = std::vector<sound_source *>;
    using eventlauncher_sequence = std::vector<TEventLauncher *>;
    using memorycell_sequence = std::vector<TMemCell *>;
// methods
    void
	    launch_event(TEventLauncher const *Launcher, bool local_only) const;
    void
        enclose_area( scene::basic_node *Node );
// members
    scene::bounding_area m_area { glm::dvec3(), static_cast<float>( 0.5 * std::numbers::sqrt2 * EU07_CELLSIZE ) };
    bool m_active { false }; // whether the cell holds any actual data content
    shapenode_sequence m_shapesopaque; // opaque pieces of geometry
    shapenode_sequence m_shapestranslucent; // translucent pieces of geometry
    linesnode_sequence m_lines;
    path_sequence m_paths; // path pieces
    instance_sequence m_instancesopaque;
    // the instances of m_instancesopaque drawn each on its own (TAnimModel::m_instanceable false), in the same order: the walks
    // go through these instead of reading every instance of the cell in each pass. made by the walks for the version of the
    // instance records they go by and the changes of the instances of the cell they were made after
    // (gfx::scene_walk::Single_Instances())
    struct single_instances {
        instance_sequence instances;
        unsigned int version { 0 };
        std::size_t source { 0 };
    };
    // instances drawn on their own put into the cell or taken out of it so far: one taken out and another put in keep the count of
    // the instances, not this
    std::size_t m_instancechanges { 0 };
    // the walks make the list through a const cell, under the walk lock held exclusive (gfx::walk_sync::change)
    detached_cache<single_instances> m_instancessingle;
    instance_sequence m_instancetranslucent;
    // batched instance buckets keyed by shared TModel3d*; populated alongside
    // m_instancesopaque for nodes whose TAnimModel::m_instanceable == true.
    // The renderer uses these to amortise per-model state setup across many instances.
    instance_bucketdata_map m_instancebuckets_opaque;
    traction_sequence m_traction;
    sound_sequence m_sounds;
    eventlauncher_sequence m_eventlaunchers;
    memorycell_sequence m_memorycells;
    // search helpers
    struct lookup_data {
        path_sequence paths;
        traction_sequence traction;
    };
    lookup_data m_directories;
    // how far the geometry of the cell is made (MakeGeometry())
    struct MadeState {
        // animation of owned items (legacy code, clean up along with track refactoring)
        bool geometry { false };
        bool shapes { false }; // the geometry of the shapes is made
        bool all { false }; // MakeGeometry() is through with the cell, whatever it held
        std::size_t paths { 0 }; // the paths whose geometry is made, the first of m_paths, while the cell is made in part
    };
    MadeState made;
	unsigned int m_framestamp { 0 }; // id of last rendered gfx frame
    TTrack *tTrackAnim = nullptr; // obiekty do przeliczenia animacji
	[[no_unique_address]] command_relay m_relay;
};

// basic scene partitioning structure, holds terrain geometry and collection of cells
class basic_section {

    friend opengl46_renderer;

public:
// constructors
    basic_section() = default;
// methods
    // potentially activates event handler with the same name as provided node, and within handler activation range
    void
        on_click( TAnimModel const *Instance );
    // legacy method, finds and assigns traction piece to specified pantograph of provided vehicle
    void
        update_traction( TDynamicObject *Vehicle, int const Pantographindex, ai_wire::pantograph_place const &Place ) const;
    // the lowest wire of the section over the pantograph at Place, as basic_cell::wire_above()
    void
        wire_above( ai_wire::pantograph_place const &Place, double const Halfwidth, found_wire &Found ) const;
    // checks whether a wire, not broken, is within reach of a pantograph at specified point: the plane of the pantograph's
    // movement, normal to Front, crosses it over the slide of half width Halfwidth, between Minheight and Maxheight along Up
    bool
        wire_over( glm::dvec3 const &Point, glm::dvec3 const &Front, glm::dvec3 const &Up, glm::dvec3 const &Left, double const Halfwidth, double const Minheight, double const Maxheight ) const;
    // legacy method, updates sounds and polls event launchers within radius around specified point
    void
        update_events( glm::dvec3 const &Location, float const Radius ) const;
    // legacy method, updates sounds and polls event launchers within radius around specified point
    void
        update_sounds( glm::dvec3 const &Location, float const Radius ) const;
    // legacy method, triggers radio-stop procedure for all vehicles in 2km radius around specified location
    void
        radio_stop( glm::dvec3 const &Location, float const Radius ) const;
    // sends content of the class to provided stream
    void
        serialize( std::ostream &Output ) const;
    // restores content of the class from provided stream
    void
        deserialize( std::istream &Input );
    // takes over the content restored from a file into another section, as deserialize() would have added it to this one
    void
        merge( basic_section &&Other );
    // sends content of the class in legacy (text) format to provided stream
    void
        export_as_text( std::ostream &Output ) const;
    // adds provided shape to the section
    void
        insert( shape_node Shape );
    // adds provided shape to the section, the shape of a cell it merges into found among Candidates: two for each cell, of its opaque
    // and of its translucent shapes (basic_cell::insert())
    void
        insert( shape_node Shape, std::vector<shape_spill::MergeCandidates> &Candidates );
    // what insert() does to the section for the shape besides holding it: its area stretched over the shape
    void
        Stretch( shape_node &Shape );
    // world.streaming: puts the shape into the spill of the first load rather than into the section (scene/shapespill.h). the section,
    // and the cell the shape goes to, are stretched as insert() stretches them, and the section keeps a record of it
    void
        Spill( shape_node &Shape, shape_spill::Spill &File );
    // world.streaming: puts the shapes of the spill into the section, in the order they came, as insert() would have put them then.
    // the records stay, for the shapes to be put back again (basic_region::RestoreSpilledShapes()). returns: false when one can't be
    // read back
    bool
        Unspill( shape_spill::Spill const &File );
    // adds provided lines to the section
    void
        insert( lines_node const &Lines );
    // adds provided node to the section
    template <class Type_>
    void
        insert( Type_ *Node ) {
            auto &targetcell { cell( Node->location() ) };
            targetcell.insert( Node );
            // some node types can extend bounding area of the target cell
            m_area.radius = std::max(
                m_area.radius,
                static_cast<float>( glm::length( m_area.center - targetcell.area().center ) + targetcell.area().radius ) );
            note_radius( m_area.radius ); }
    // erases provided node from the section
    template <class Type_>
    void
        erase( Type_ *Node ) {
            auto &targetcell { cell( Node->location() ) };
            // NOTE: the bounding area of the section isn't shrunk, it only ever grows, as the area of the cell does
            // (basic_cell::erase()): too large an area costs some culling and nothing else
            targetcell.erase( Node ); }
    // registers provided node in the lookup directory of the section enclosing specified point
    template <class Type_>
    void
        register_node( Type_ *Node, glm::dvec3 const &Point ) {
            cell( Point ).register_end( Node ); }
    template <class Type_>
    void
        unregister_node( Type_ *Node, glm::dvec3 const &Point ) {
            cell( Point ).unregister_end( Node ); }
    // find a vehicle located nearest to specified point, within specified radius. reurns: located vehicle and distance
    std::tuple<TDynamicObject *, float>
        find( glm::dvec3 const &Point, float const Radius, bool const Onlycontrolled, bool const Findbycoupler ) const;
    // finds a path with one of its ends located in specified point. returns: located path and id of the matching endpoint
    std::tuple<TTrack *, int>
        find( glm::dvec3 const &Point, TTrack const *Exclude );
    // finds a traction piece with one of its ends located in specified point. returns: located traction piece and id of the matching endpoint
    std::tuple<TTraction *, int>
        find( glm::dvec3 const &Point, TTraction const *Exclude );
    // finds a traction piece located nearest to specified point, sharing section with specified other piece and powered in specified direction. returns: located traction piece
    std::tuple<TTraction *, int, float>
        find( glm::dvec3 const &Point, TTraction const *Other, int const Currentdirection ) const;
    // sets center point of the section
    void
        center( glm::dvec3 Center );
    // on a curved body, a section of the plane of the scenery (world.planet with world.terrain, scene/placedblocks.h): its cells are laid
    // out in the axes of the scenery as on the plane, and it holds the shapes for the cache of the shapes as they are there, until it goes
    // onto the body (PlaceOnBody()). before its center() is set
    void
        KeepFlat() {
            flatOnBody = true; }
    bool
        Flat() const {
            return flatOnBody; }
    // the section of the plane put onto the body whole by the frame: its area and its cells moved, turned with the frame. what it holds
    // goes with it by its owner (basic_region::placeFlatSection())
    void
        PlaceOnBody( world_geometry::block_frame const &Frame );
    // the frame the section of the plane went onto the body with, none before and for any other section
    std::optional<world_geometry::block_frame> const &
        BodyFrame() const {
            return bodyFrame; }
	// generates renderable version of held non-instanced geometry
    void
        create_geometry();
    // makes what create_geometry() makes, the cells one after another till the Deadline passes, at least one. returns: whether it's all
    // made. world.streaming (S4) makes the tracks, the traction and the lines of the sections ahead between frames this way, a few cells a
    // frame, so the walks don't
    bool
        MakeGeometry( std::chrono::steady_clock::time_point Deadline );
    // makes what create_geometry() makes first, what the section holds itself (the geometry of the region file and of the binary
    // terrain files, its shapes), not the geometry of its cells
    void
        MakeShapeGeometry();
    // world.load.tiles: the shapes and lines of the Owner let go of, those of the section and of its cells (basic_cell::DropOwned())
    std::size_t
        DropOwned( std::uint32_t Owner );
    // the shapes and lines of the owner From given to the owner To (basic_cell::Adopt())
    void
        Adopt( std::uint32_t From, std::uint32_t To );
    // makes the geometry of the shapes and lines which came after that of the section, or of its cell, was made
    void
        MakeLateGeometry();
    // whether the geometry of the cell of Location is made: what is added there makes its own then, what is added to a cell not made yet
    // is made with the cell (MakeGeometry() makes the cells one after another, so a section can be made only in part)
    bool
        GeometryMadeAt( glm::dvec3 const &Location );
    // whether the geometry of the Path is made: GeometryMadeAt() its location, and in a cell made in part, the path among those made
    // (basic_cell::MakeGeometry()). a path not made yet is made with the rest of its cell, it isn't to be made anew before that
    bool
        GeometryMadeFor( TTrack const &Path );
    // makes the geometry of the shapes from the block of the cache of the shapes of the section, if it has one that goes with the
    // shapes loaded; the shapes it doesn't make are made as always
    void
        CreateShapesFromBlock();
    // the bank the geometry of the shapes goes to: one of their own when they go in the compact layout (shape_node::CompactGeometry()),
    // the bank of the section otherwise. made with the geometry of the section
    gfx::geometrybank_handle const &
        ShapeBank() const {
            return ( shapeBank != null_handle ? shapeBank : m_geometrybank ); }
    // the shapes of the section in the order it makes their geometry: its own, then those of its cells, opaque and translucent (the
    // blocks of the cache of the shapes keep them in this order)
    std::vector<shape_node *>
        ShapesInOrder();
    // the block of the cache of the shapes of the section, waiting for its geometry (scene/shapeblocks.h): the file and the tile
    struct ShapeBlockSource {
        std::shared_ptr<shape_blocks::Reader> reader;
        world_geometry::tile_id tile;
        // the block holds the shapes of the section whole, which the scenery didn't load (world.terrain)
        bool whole { false };
        // world.planet: the frame of the section of the plane the block goes onto the body with as it's read (scene/placedblocks.h)
        std::optional<world_geometry::block_frame> frame;
    };
    std::optional<ShapeBlockSource> shapeBlock;
    // world.terrain: makes the shapes of the section, with their geometry, of the block which holds them whole, ahead of the shapes
    // the section has. a block that can't be read leaves the section without them, and its file goes with the region
    void
        RestoreShapes( ShapeBlockSource const &Source );
    // lets go of the shapes of the section, kept in the cache of the shapes (world.terrain); the areas they stretched stay
    void
        ReleaseShapes();
    // world.streaming (docs/world-streaming.md, S3): the shapes of a section whose block of the cache holds them whole are made of it on
    // a thread of the geometry streamer when the section is first wanted, rather than by the walk which draws it first, and their meshes
    // go into a streamed bank of their own: let go of when the section wasn't wanted for modelstreaming.evictafter seconds, read from the
    // block again when it is. on with world.streaming, world.binary and world.terrain, a renderer which streams banks, out of the editor
    static
    bool
        StreamsShapes();
    // whether the section is drawn: always, unless its shapes stream and aren't made yet, their bank has no data and is being loaded, or
    // it's a section of the ring whose geometry isn't made yet (MakeGeometry()); the shapes are asked for then, the sooner the lower
    // Priority (the distance), and the section is drawn whole once it's all there. a bank whose load failed leaves the section drawn
    // without its shapes till a load gives them; a section outside the ring has its geometry made by the walk which draws it. any walk
    bool
        ShapesReady( float Priority ) const;
    // the main view left out Count sections in view as they weren't there yet (ShapesReady()): counted for the log at the end
    static
    void
        NoteWaiting( std::size_t Count );
    // the frames of the main view which left out a section in view, and the sections left out in them all
    static
    std::pair<std::uint64_t, std::uint64_t>
        Waiting();
    // the streaming shapes asked for ahead of their drawing (the ring around the camera, basic_region::PrefetchShapes()), the sooner the
    // lower Priority
    void
        PrefetchShapes( float Priority ) const;
    // whether the section has its shapes to make its geometry with: always when its shapes don't stream (no block of the cache holds
    // them, or the section was drawn before the cache was attached), else once the geometry streamer made them
    bool
        ShapesMade() const;
    // the streaming shapes made at once by the thread which asks, unless they're made: for what reads them besides the walks (the sky
    // occlusion). their bank loads its data when it's read (geometry_bank::load_now())
    void
        MakeShapesNow();
    // the range of the sections drawn by the main view, noted by its walk: the ring of the streaming shapes reaches a section farther
    static
    void
        NoteDrawRange( float Range );
    struct StreamedShapes;
    // the made shapes of a section whose shapes stream, the block of the cache they're made of and their bank
    std::shared_ptr<StreamedShapes> streamedShapes;
    // the streaming shapes made of the block read (Read; the Reason when it couldn't be) and their meshes given to their bank, unless
    // they're made. the main thread. returns: the bytes of the meshes given
    std::size_t
        MakeStreamedShapes( shape_blocks::SectionBlock const &Block, gfx::bank_data &Meshes, bool Read, std::string const &Reason );
    // the shapes of the block placed ahead of those the section has, their geometry made of the meshes of the block, or empty chunks of
    // the bank of Streamed. returns: false, the section left without them and the file of the block noted as damaged, when the block
    // couldn't be read whole or places a shape outside the section
    bool
        PlaceShapes( ShapeBlockSource const &Source, shape_blocks::SectionBlock const &Block, bool Read, std::string const &Reason, StreamedShapes *Streamed );
    // world.terrain: the block of the cache of the shapes whose meshes are the ground of the logic of the shapes of the section
    std::optional<ShapeBlockSource> groundBlock;
    // world.terrain: the ground of the logic of the shapes of the section, read from its block the first time it's asked for, whatever
    // was drawn; it stands for the shapes made of the block (shape_node::Restored()). nullptr when the section has no such block: its
    // shapes are its ground then, as without world.terrain. a block that can't be read gives no ground, and its file goes with the region
    std::vector<shape_blocks::GroundShape> const *
        StoredGround();
    // whether create_geometry() has anything to make or to load
    bool
        geometry_pending() const {
            return ( false == m_terrain.empty() ) || ( false == m_regionblocks.empty() ) || ( false == m_geometrycreated ) || ( cellsMade < m_cells.size() ); }
    // loads geometry of the section kept in binary terrain files, if any is waiting
    void
        load_terrain();
    // loads the geometry of the section kept in the region file, if it waits there (world.binary); the simulation calls it too before
    // it reads the ground of the section, so what it does doesn't depend on what was drawn
    void
        load_region_blocks();
    // reads the geometry of the section waiting in the region file and in binary terrain files into Apart, an empty section, and
    // leaves the section waiting for it: for a section which holds no shapes yet, so that the shapes of Apart (ShapesInOrder()) are
    // the ones load_region_blocks() and load_terrain() would give it, in the same order. returns: false, Apart not to be used, when
    // the section isn't such or a block of the region file can't be read whole
    bool
        ReadDeferredGeometry( basic_section &Apart ) const;
    // adds a section of the region file to be loaded when the section comes into use, its bounding area taken over at once
    void
        defer( region_block Block, bounding_area const &Area );
	void
	    create_map_geometry(const gfx::geometrybank_handle handle);
	void
	    get_map_active_paths(map_colored_paths &handles) const;
    // provides access to bounding area data
    bounding_area const &
        area() const {
            return m_area; }
    // the cells with an end of a traction piece registered in them (basic_region::TractionCellReach())
    std::vector<basic_cell *>
        TractionEndCells();
    // makes the area of the cell reach at least as far as given, and the area of the section enclose it, as a node put in the cell does
    void
        RaiseCellReach( basic_cell &Cell, float Radius );
    // the largest radius any section has reached, the reach the lookup of the sections near a point on the tiles of a curved body adds
    // to the radius it looks in
    static
    float
        largest_radius();
    // takes the radius a section reached into the largest one
    static
    void
        note_radius( float Radius );

    gfx::geometrybank_handle get_map_geometry() const
	    { return m_map_geometryhandle;}
	glm::vec3 find_nearest_track_point(const glm::dvec3 &point);

//private:
// types
    using cell_array = std::array<basic_cell, EU07_SECTIONSIZE / EU07_CELLSIZE * (EU07_SECTIONSIZE / EU07_CELLSIZE)>;
    using shapenode_sequence = std::vector<shape_node>;
// methods
    // provides access to section enclosing specified point
    basic_cell &
	    cell(glm::dvec3 const &Location, const glm::ivec2 &offset = glm::ivec2(0));
    // the point in the axes the cells are laid out in: the point itself on the plane and in a flat section, the local axes of the body at
    // the middle of a section of a tile, the axes of the scenery in a section of the plane put onto the body
    glm::dvec3
        cellLocal( glm::dvec3 const &Location ) const;
// members
    // placement and visibility

    scene::bounding_area m_area { glm::dvec3(), static_cast<float>( 0.5 * std::numbers::sqrt2 * EU07_SECTIONSIZE ) };
    // content
    cell_array m_cells; // partitioning scheme
    shapenode_sequence m_shapes; // large pieces of opaque geometry and (legacy) terrain
    std::vector<terrain_block> m_terrain; // geometry in binary terrain files, loaded when the section comes into use
    std::vector<region_block> m_regionblocks; // geometry in the region file, loaded when the section comes into use (world.binary)
    std::vector<shape_spill::Record> spilledShapes; // see Spill()
    // TODO: implement dedicated, higher fidelity, fixed resolution terrain mesh item
	// gfx renderer data
    gfx::geometrybank_handle m_geometrybank;
    gfx::geometrybank_handle shapeBank; // see ShapeBank()
    bool m_geometrycreated { false };
    std::size_t cellsMade { 0 }; // the cells whose geometry is made (MakeGeometry())
    std::optional<std::vector<shape_blocks::GroundShape>> storedGround; // see StoredGround()
    bool flatOnBody { false }; // see KeepFlat()
    std::optional<world_geometry::block_frame> bodyFrame; // see BodyFrame()

    gfx::geometrybank_handle m_map_geometryhandle;
};

// top-level of scene spatial structure, holds collection of sections
class basic_region {

    friend opengl46_renderer;

public:
// constructors
    basic_region();
// destructor
    ~basic_region();
// methods
    // potentially activates event handler with the same name as provided node, and within handler activation range
    void
        on_click( TAnimModel const *Instance );
    // legacy method, finds and assigns traction piece to specified pantograph of provided vehicle
    void
        update_traction( TDynamicObject *Vehicle, int const Pantographindex );
    // the lowest wire over the pantograph at Place, within Halfwidth of its middle, nullptr with none: the one update_traction()
    // would give it, found without touching the pantograph
    TTraction *
        wire_above( ai_wire::pantograph_place const &Place, double const Halfwidth ) const;
    // checks whether there's a contact wire, not broken, over specified point of a track with heading Front, within reach of
    // a pantograph there: over its slide of half width Halfwidth, between Minheight and Maxheight above the point. the
    // geometry is the one the pantographs find their wire with (ai_wire::span_contact), with the vertical up
    bool
        wire_over( glm::dvec3 const &Point, glm::dvec3 const &Front, double const Halfwidth, double const Minheight, double const Maxheight ) const;
    // legacy method, polls event launchers around camera
    void
        update_events();
    // legacy method, updates sounds around camera
    void
        update_sounds();
    // checks whether specified file is a valid region data file
    bool
        is_scene( std::string const &Scenariofile ) const;
    // stores content of the class in file with specified name. returns: true if the file was written, false otherwise
    bool
        serialize( std::string const &Scenariofile ) const;
    // restores content of the class from file with specified name. returns: true on success, false otherwise
    bool
        deserialize( std::string const &Scenariofile, bool const Ownfile = true );
    // removes the region file of specified scenario file, which turned out to be damaged, so the next start writes it anew
    void
        discard_scene( std::string const &Scenariofile ) const;
    // sends content of the class in legacy (text) format to provided stream
    void
        export_as_text( std::ostream &Output ) const;
    // legacy method, links specified path piece with potential neighbours
    void
        TrackJoin( TTrack *Track );
    // legacy method, triggers radio-stop procedure for all vehicles in 2km radius around specified location
    void
        RadioStop( glm::dvec3 const &Location );
    // inserts provided shape in the region
    void
        insert( shape_node const &Shape, scratch_data &Scratchpad, bool const Transform );
    // inserts provided lines in the region
    void
        insert( lines_node Lines, scratch_data &Scratchpad );
    // world.load.tiles: the shapes and lines inserted from now on belong to the Owner (shape_node::Owner()), 0 to the scenery
    void
        OwnShapes( std::uint32_t const Owner ) {
            shapeOwner = Owner; }
    // how many shapes and lines went in for an owner other than the scenery so far
    std::size_t
        OwnedInserted() const {
            return ownedInserted; }
    // the shapes and lines of the owner From given to the owner To, merged as they'd have been had they come so. given to the scenery
    // (To 0), the geometry of those in sections whose geometry is made is made at once; for another owner by MakeOwnedGeometry()
    void
        AdoptShapes( std::uint32_t From, std::uint32_t To );
    // the geometry of the shapes and lines of the Owner in sections whose geometry is made, once all of them are in: the ones which come
    // later merge with those which came before till then
    void
        MakeOwnedGeometry( std::uint32_t Owner );
    // the shapes and lines of the Owner let go of, with their geometry. returns: how many
    std::size_t
        DropShapes( std::uint32_t Owner );
    // inserts provided node in the region
    template <class Type_>
    void
        insert( Type_ *Node ) {
            auto const location { Node->location() };
            note_insert( location );
            if( false == point_inside( location ) ) {
                // NOTE: nodes placed outside of region boundaries are discarded
                if( false == works_outside( *Node ) ) { note_outside( Node, Node->name(), location ); }
                return; }
            section( location ).insert( Node ); }
    // inserts provided node in the region and registers its ends in lookup directory
    template <class Type_>
    void
        insert_and_register( Type_ *Node ) {
            insert( Node );
            node_ends::Register( *this, Node ); }
    // where the first node or shape inserted since the last take_insert() went, for the region of the statement of the scenery that
    // put it there (the logic cache, world/worldlogiccache.h)
    void
        note_insert( glm::dvec3 const &Location ) {
            if( false == m_lastinsert.has_value() ) {
                m_lastinsert = Location; } }
    std::optional<glm::dvec3>
        take_insert() {
            return std::exchange( m_lastinsert, std::nullopt ); }
    // removes specified node from the region
    template <class Type_>
    void
        erase( Type_ *Node ) {
            auto const location{ Node->location() };
            if( point_inside( location ) ) {
                section( location ).erase( Node ); } }
    template <class Type_>
    void
        erase_and_unregister( Type_ *Node ) {
            node_ends::Unregister( *this, Node );
            erase( Node ); }
    // find a vehicle located nearest to specified point, within specified radius. reurns: located vehicle and distance
    std::tuple<TDynamicObject *, float>
        find_vehicle( glm::dvec3 const &Point, float const Radius, bool const Onlycontrolled, bool const Findbycoupler );
    // finds a path with one of its ends located in specified point. returns: located path and id of the matching endpoint
    std::tuple<TTrack *, int>
        find_path( glm::dvec3 const &Point, TTrack const *Exclude );
    // finds a traction piece with one of its ends located in specified point. returns: located traction piece and id of the matching endpoint
    std::tuple<TTraction *, int>
        find_traction( glm::dvec3 const &Point, TTraction const *Exclude );
    // finds a traction piece located nearest to specified point, sharing section with specified other piece and powered in specified direction. returns: located traction piece
    std::tuple<TTraction *, int>
        find_traction( glm::dvec3 const &Point, TTraction const *Other, int const Currentdirection );
    // the reach of a cell with an end of a traction piece in it: its middle and the radius of its area. find_traction() above looks for the
    // partner of the end of a section only in the cells whose area reaches the end, and the area grows with every node put in the cell, the
    // models and the shapes too, so the catenary is joined by what else the cells hold when InitTraction() runs
    using cell_reach = traction_reach::Cell;
    // the reach of the cells with an end of a traction piece in them, in the order of their sections and cells
    std::vector<cell_reach>
        TractionCellReach();
    // makes the area of each cell named by its middle reach at least as far as given (the reach of a load with every node of the
    // scenery in it, TractionCellReach()). returns how many are refused: no cell with an end of a traction piece and that middle here, or
    // a radius which is not finite, negative or larger than any cell gets
    std::size_t
        RaiseCellReach( std::span<cell_reach const> Reach );
    // finds sections inside specified sphere. returns: list of sections
    std::vector<basic_section *> const &
        sections( glm::dvec3 const &Point, float const Radius );
    // finds sections inside specified sphere, put in the list given in place of what it held. unlike the one above it shares no list
    // of its own, so it's safe while other threads look for sections too
    void
        sections( glm::dvec3 const &Point, float const Radius, std::vector<basic_section *> &Sections ) const;
    // world.streaming: the shapes of the sections the walks of the main view of Point go through and a section beyond them (the square
    // of the grid around the section of Point, or the sections within the range on the tiles) asked for ahead of their drawing, the
    // nearest first, so they're made and their banks have their data before the walks draw them, whichever way the
    // camera looks (basic_section::StreamsShapes()); then those the Route meets beyond that ring, in the order it meets them
    // (route_prefetch::Requests()). the geometry of the sections of the ring whose shapes are made is made too, those without streaming
    // shapes among them, the nearest first, while the Budget lasts (basic_section::ShapesMade(), basic_section::MakeGeometry())
    void
        PrefetchShapes( glm::dvec3 const &Point, std::vector<route_prefetch::RoutePoint> const &Route, std::chrono::steady_clock::duration Budget ) const;
    // the cells of the sections around Point (the ring of PrefetchShapes()) whose own shapes are made but not all of their cells
    // (basic_section::MakeShapeGeometry()), made the nearest first while the Budget lasts. a walk which reaches such a section first
    // makes the rest of it at once, as before
    void
        MakeCellsAhead( glm::dvec3 const &Point, std::chrono::steady_clock::duration Budget ) const;
    // world.streaming: the route ahead of the Vehicle, the way it moved since it was asked last, as far as it gets within the horizon at
    // its speed (route_prefetch::Reach()), a point every route_prefetch::step metres; none while it stands or for none
    std::vector<route_prefetch::RoutePoint>
        RouteAhead( TDynamicObject *Vehicle );
	void
	    create_map_geometry();
	void
	    update_poi_geometry();
    // loads all geometry kept in binary terrain files which wasn't needed so far
    void
        load_terrain() const;
    // the blocks of the cache of the shapes (gfx.geometry.compact with world.binary, scene/shapeblocks.h): read from the file if it's
    // current, otherwise made of the shapes of all the sections (those waiting in the region and terrain files loaded for it) and
    // written first. the sections whose geometry isn't made yet get their blocks. Source: the source hash of the logic cache the
    // scenery was loaded with
    void
        AttachShapeBlocks( std::string const &Filename, std::uint64_t Engine, std::uint64_t Source ) const;
    // world.terrain: writes the shapes of all the sections, with what places them, into the cache of the shapes of the scenario; the
    // sections keep them until ReleaseStoredShapes(). returns: whether it was written; when not, the sections keep their shapes and
    // make them as always
    bool
        StoreShapes( std::string const &Filename, std::uint64_t Engine, std::uint64_t Source );
    // world.terrain: lets go of the shapes StoreShapes() wrote, which the sections make of the cache then. a section whose geometry is
    // made already keeps them, as it won't make it again. the spill goes with them (SpillShapes())
    void
        ReleaseStoredShapes();
    // world.streaming: the shapes put into the region from now on go into the spill of the first load, a scratch file next to the cache
    // of the shapes Cachefile (scene/shapespill.h), rather than into their sections, until StoreShapes() reads them back into the
    // blocks of that cache. with the height layer Heightsfile (none: no height layer), StoreShapes() also writes the terrain shapes of
    // the sections to a scratch file next to it, which StoreHeights() makes the height layer of. for an empty region. returns: whether
    // the files were opened; when not, the shapes go into their sections as always
    bool
        SpillShapes( std::string const &Cachefile, std::string const &Heightsfile );
    // world.streaming: the shapes still in the spill put back into their sections, as they'd be without it, and the spill closed:
    // where the cache of the shapes wasn't written and read back, or a write to the spill failed. nothing without a spill
    void
        RestoreSpilledShapes();
    // the shapes put into the region from now on go nowhere: where they'd go is noted (take_insert()), but no section keeps them. for
    // a load nothing of which holds the shapes (simulation::SourcePassLeavesShapesOut())
    void
        LeaveShapesOut() {
            shapesLeftOut = true; }
    // what became of the height layer StoreHeights() writes: written, nothing to write (no terrain), or it couldn't be written
    enum class HeightsStored { written, nothing, failed };
    // world.terrain: writes the height layer of the shapes of the terrain files and of the heightmap terrain into its cache file
    // (scene/heightlayer.h), while the sections hold their shapes, or of the terrain of the spill StoreShapes() wrote (SpillShapes()).
    // nothing is written when there's neither
    HeightsStored
        StoreHeights( std::string const &Filename, std::uint64_t Engine, std::uint64_t Source, height_layer::Heightmap const &Terrain );
    // world.terrain: the sections of the cache of the shapes, made where the region has none, take the radii of their areas from it
    // and get their shapes from their blocks when their geometry is made
    void
        AttachStoredShapes( std::shared_ptr<shape_blocks::Reader> const &Reader );
    // world.terrain: whether the ground of the logic of the sections comes from the cache of the shapes (AttachStoredShapes()), so it
    // is read whatever was drawn
    bool
        StoresGround() const {
            return storesGround; }
    // world.planet with world.terrain: the shapes read for the cache of the shapes stay in the axes of the scenery, in the sections of its
    // plane, as they are on the plane (scene/placedblocks.h), so the cache holds the same blocks either way. they go onto the body with
    // their sections, AttachStoredShapes() and PlaceFlatSections()
    void
        KeepShapesFlat() {
            shapesFlat = true; }
    // world.planet: the sections of the plane of the scenery not put onto the body yet go there whole, with the shapes they hold (those
    // the cache of the shapes couldn't take), and the shapes read from then on go onto the body one vertex at a time
    void
        PlaceFlatSections();
    // looks through the region file, the sections loading their geometry as they come into use (world.binary)
    bool
        defer_sections( std::ifstream &Input, std::string const &Filename, std::uint32_t const Sectionlimit, bool const Ownfile );
    // the section of the index of the classic square, if the region has it
    basic_section* get_section(size_t section)
	    { return find_section( classic_section_key( static_cast<std::uint32_t>( section ) ) ); }
    // the section of the key, if the region has it
    basic_section *
        find_section( section_key const Key ) const;
    basic_section *
        find_section( int const Row, int const Column ) const {
            return find_section( section_key { Row, Column } ); }
    // every section the region has, row by row
    std::map<section_key, std::unique_ptr<basic_section>> const &
        all_sections() const {
            return m_sections; }
	gfx::geometrybank_handle
	    get_map_poi_geometry() const { return m_map_poipoints; }
	glm::vec3 find_nearest_track_point(const glm::dvec3 &pos)
	    { return section(pos).find_nearest_track_point(pos); }

//private:
// types
    using section_array = std::map<section_key, std::unique_ptr<basic_section>>;

    struct region_scratchpad {

        std::vector<basic_section *> sections;
    };

    gfx::geometrybank_handle m_map_geometrybank;
	gfx::geometrybank_handle m_map_poipoints;

// methods
    // checks whether specified point is within boundaries of the region
    bool
        point_inside( glm::dvec3 const &Location ) const;
    // legacy method, trims provided shape to fit into a section. adds trimmed part at the end of provided list, returns true if changes were made
    // the triangles cut by the squares of the plane: on the plane, and in the axes of the scenery (Plane) on a curved body
    static
    bool
        RaTriangleDivider( shape_node &Shape, std::deque<shape_node> &Shapes, bool Plane );
	// provides access to section enclosing specified point
	basic_section &
	    section( glm::dvec3 const &Location );
    // on a curved body, the section of the plane of the scenery enclosing the point of the scenery, for the shapes kept flat
    // (KeepShapesFlat()); made flat where there is none
    basic_section &
        flatSection( glm::dvec3 const &Location );
    // on a curved body: the section of the plane of the scenery put onto the body whole, where the placement of the session puts its
    // middle, with the shapes it holds, and found by its place from then on. a section put there already stays as it is
    void
        placeFlatSection( section_key const &Key, basic_section &Section );
    // puts a piece of an inserted shape into its section, or into the spill. Flat: a shape for the cache, in the axes of the scenery
    void
        insert_piece( shape_node &Piece, bool Flat );
    // puts the shape into the spill through its section (SpillShapes()); a write that failed puts the shapes back
    void
        SpillShape( shape_node &Shape, basic_section &Section );
    // takes a section made on the tiles of a curved body into the cubes of space sections() looks in
    void
        index_section( section_key const &Key, basic_section *Section );
    // the sections in the cube of space given by its key, for sections() on the tiles of a curved body: where there is no grid of rows
    // and columns to look the sections up by, as the tiles have none across the edges of the faces of the cube
    void
        gather_tile_sections( std::uint64_t Cube, glm::dvec3 const &Point, float Radius, std::vector<std::pair<section_key, basic_section *>> &Found ) const;

    // whether a node left out of the region does its work all the same: the events find the memory cells by their names, and play a sound
    // without a range, also as a message of the radio, wherever it is
    template <class Type_>
    static bool
        works_outside( Type_ const & ) { return false; }
    static bool
        works_outside( TMemCell const & ) { return true; }
    static bool
        works_outside( sound_source const &Sound );
    // tells the log of a node placed outside the boundaries of the region, once however often it's moved there (the animals are, at
    // each frame), and of the first few alone
    void
        note_outside( void const *Node, std::string const &Name, glm::dvec3 const &Location );

// members
    section_array m_sections;
    // the sections on the tiles of a curved body by the cube of space (EU07_TILECUBESIZE on a side) their centres lie in
    std::unordered_map<std::uint64_t, std::vector<std::pair<section_key, basic_section *>>> m_tilecubes;
    region_scratchpad m_scratchpad;
    std::optional<glm::dvec3> m_lastinsert;
    std::unordered_set<void const *> outsideNodes; // the nodes the log was told of, see note_outside()
    bool storesGround { false }; // see StoresGround()
    bool shapesFlat { false }; // see KeepShapesFlat()
    bool shapesLeftOut { false }; // see LeaveShapesOut()
    std::unique_ptr<shape_spill::Spill> shapeSpill; // see SpillShapes()
    // notes that the section holds shapes or lines of the owner inserted now (OwnShapes())
    void
        noteOwned( basic_section &Section );
    std::uint32_t shapeOwner { 0 }; // see OwnShapes()
    std::size_t ownedInserted { 0 }; // see OwnedInserted()
    // the sections which hold shapes or lines of each owner other than the scenery
    std::unordered_map<std::uint32_t, std::vector<basic_section *>> ownedSections;
    std::unique_ptr<shape_spill::TerrainSpill> terrainSpill; // see SpillShapes()
    // world.terrain.prefabs: the geometries of the shapes of template instances placed while the tape is recorded, for StoreShapes()
    prefab_blocks::Library prefabLibrary;
    // the way the vehicle RouteAhead() was asked for last moves
    route_prefetch::Heading<TDynamicObject> routeHeading;

};

// global hierarchy map for scene nodes
extern std::map<std::string, basic_node *, std::less<>> Hierarchy;

// whether the name of a material has in it that of a texture of the old trackbeds of the switches, which the trackbed made by the
// game replaces (createswitchtrackbeds)
bool OldSwitchTrackbedTexture( std::string_view Name );
} // scene

//---------------------------------------------------------------------------
