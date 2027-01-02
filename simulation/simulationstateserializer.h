/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include "utilities/parser.h"
#include "utilities/functionref.h"
#include "utilities/transparenthash.h"
#include "world/worldlogiccache.h"
#include "world/worldsource.h"
#include "world/worldload.h"
#include "model/modelwords.h"
#include "simulation/regionrelease.h"
#include "simulation/scenariovalues.h"
#include "scene/scene.h"
#include "scene/scenelayers.h"
#include "scene/scenemodelentries.h"
#include "scene/prefabcensus.h"

#include <chrono>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <string_view>
#include <vector>

struct MemCellWords;
namespace launcher_words {
struct Definition;
}
namespace track_reading {
struct Statement;
struct Path;
}
namespace traction_reading {
struct Statement;
struct PowerSource;
}
namespace sweep_reading {
struct Statement;
}
class sweep_node;
class TrackPoint;
struct TrackPointDefinition;
class powerline_node;
class powerpole_node;
class roadpoint_node;
class road_node;
namespace roadpoint_reading {
struct Statement;
}
namespace node_entries {
struct Entry;
}
namespace powerline {
struct LineDefinition;
struct PoleEntry;
}

namespace simulation {

// of each model and skin (their names in one text), the instance made first
using model_twin_map = std::unordered_map<std::string, TAnimModel const *, transparent_string_hash, std::equal_to<>>;

struct deserializer_state {
	std::string scenariofile;
	// the file the tape being recorded goes out to as it's recorded, next to the cache, rather than held in memory: the tape of a
	// scenery whose geometry is read from its text holds every token of it. none when no tape is recorded
	std::filesystem::path tapefile;
	std::optional<std::ofstream> tapestream;
	// with world.binary: the tape of the logic cache the parser records, to be written when the scenery is loaded, or the bytes of
	// the tape it replays and their reader
	parser_tape::writer recorder;
	// the statements of the scenery on the tape being recorded, with their regions
	world_logic_cache::statement_table statements;
	// what each of those statements made of the surroundings, for the source of the world format (world/worldsource.h)
	std::vector<world_source::statement_surroundings> surroundings;
	// the statement of each event recorded, by its name; npos for a name more than one statement gives
	std::unordered_map<std::string, std::size_t, transparent_string_hash, std::equal_to<>> eventstatements;
	// the trainsets recorded
	world_logic_cache::TrainsetRecording trainsets;
	// what bound each pair of regions, for the log of the recording: the reason, the name of what bound it, the two regions
	struct binding_source {
		std::string_view reason;
		std::string name;
		std::uint64_t first { 0 };
		std::uint64_t second { 0 };
	};
	std::vector<binding_source> bindingsources;
	// the pairs of regions holding nodes of the same name, bound at the write only when something refers to that name
	std::vector<binding_source> repeatednames;
	// the statements of one model instance which would be one of the surroundings but for its name: the statement, the name and its tile.
	// the source of the world format puts those whose name nothing refers to into the surroundings (unreferred_models())
	struct named_model {
		std::size_t statement { 0 };
		std::string name;
		std::uint64_t tile { 0 };
	};
	std::vector<named_model> namedmodels;
	// the Lua scripts the scenario runs, as its lua statements name them, which may refer to those names
	std::vector<std::string> luafiles;
	// the statements isolated ... endisolated recorded, with the regions of their tracks
	std::vector<std::pair<std::size_t, std::vector<std::uint64_t>>> isolatedstatements;
	// the statement that made each node (by the address of its scene::basic_node) and each sound recorded: what refers to it goes by
	// the region of that statement. the nodes made by no statement, as the cells built into the simulation, aren't here
	std::unordered_map<void const *, std::size_t> nodestatements;
	// while the tape is recorded: the include of the scenario file which opened at each place on it, as world_logic_cache::include_key()
	// names it, so that its shared segment can stand in for it in a load of another version of the scenario file
	std::map<std::size_t, std::uint64_t> includekeys;
	// the logic cache whose shared segments stand in for the includes of the scenario file which are as they were, while only the rest
	// is recorded: one out of date of the scenario, or that of the scenario the launcher wrote this one from. the runs of statements
	// taken from them so far, and why the tape recorded with them can't be written after all
	std::string reusefile;
	std::optional<world_logic_cache::reusable_cache> reused;
	std::vector<world_logic_cache::reused_run> reusedruns;
	std::string reusefailure;
	// replaying the cache statement by statement: its table, the segments of its tape, the order to replay the statements in (that of
	// the tape, of EU07_WORLD_REPLAY_ORDER or of world.regions), the place in it, the segment the reader is on, and the reader
	world_logic_cache::statement_table replaytable;
	// with world.regions, once the start is loaded: the statements the regions loaded later and let go of can still replay, cut out of
	// the table, whose statements and contexts go (state_serializer::trimRegions())
	world_logic_cache::KeptStatements kept;
	std::vector<world_logic_cache::segment> segments;
	std::vector<std::size_t> order;
	// for each segment, the place in the order of the last statement replayed from it, after which its tape goes; npos for a segment
	// with a statement of a region, which a region loaded later may replay
	std::vector<std::size_t> lastReplayed;
	std::size_t ordercursor { 0 };
	std::size_t replaysegment { static_cast<std::size_t>( -1 ) };
	parser_tape::reader replayer;
	bool recording { false };
	bool replaying { false };
	// loaded by regions (world.regions): some regions were left out, so nothing made of the whole scenery may be written
	bool partial { false };
	// the settings the tape depends on besides the files (world/worldlogiccache.h)
	world_logic_cache::load_settings cachesettings;
	// the source hash of the logic cache the scenery was replayed from or recorded into, 0 without it; the cache of the shapes goes
	// with it (scene/shapeblocks.h)
	std::uint64_t logicsource { 0 };
	// world.terrain: the cache of the shapes, current with the logic cache replayed; none while the tape is recorded, until the
	// shapes read with it are written there
	std::shared_ptr<scene::shape_blocks::Reader> shapes;
	// world.terrain, while the tape is recorded: the census of the prefabs of the shapes read, logged when the cache of the shapes is
	// written (scene/prefabcensus.h)
	std::optional<scene::prefab_census::Census> census;
	// the files and folders of the caches the load wrote (the logic cache, its shared segments, the packages of the source) and what
	// of them failed, for --build-caches
	std::vector<std::string> cachefiles;
	std::vector<std::string> cachefailures;
	// for --build-caches: the binary terrain file (.sbt) of the scenery the caches stand for, which the package carries with them. and
	// whether the load wrote it, which leaves the caches to a load which reads it
	std::string binaryTerrain;
	bool binaryTerrainWritten { false };
	// with world.load.records: the packages whose includes were passed over, read, to be made from their records ahead of the statement
	// read after them (heldtoken, held while they're made)
	std::vector<std::unique_ptr<world_load::PackageLoad>> recordpackages;
	std::optional<std::string> heldtoken;
	// while they're made: of each model and skin, the instance made first, whose model and skin the next ones take (TAnimModel::Load())
	model_twin_map modeltwins;
	bool recordsloaded { false };
	cParser input;
	scene::scratch_data scratchpad;
	using deserializefunctionbind = std::function<void()>;
	std::unordered_map<
	    std::string,
	    deserializefunctionbind,
	    transparent_string_hash,
	    std::equal_to<>> functionmap;

	deserializer_state(std::string const &File, cParser::buffertype const Type, const std::string &Path, bool const Loadtraction)
	    : scenariofile(File), input(File, Type, Path, Loadtraction) { }
	// replays the segments of the logic cache instead of reading the files
	deserializer_state(std::string const &File, std::vector<world_logic_cache::segment> &&Segments)
	    : scenariofile(File), segments(std::move(Segments)), replaying(true), input(replayer) { }
	deserializer_state(deserializer_state const &) = delete;
	deserializer_state &operator=(deserializer_state const &) = delete;
	deserializer_state(deserializer_state &&) = delete;
	deserializer_state &operator=(deserializer_state &&) = delete;
	// the file of the tape of a load that ended before the tape was written into the cache goes
	~deserializer_state();
};

// what a terrain directive leaves to be read after it, for one of its text terrain files: the editor data its binary file holds, as
// text, or the text file itself (File, from the scenery folder), read the way any other scenery file is
struct terrain_followup {
	std::string text;
	std::string file;
};

// with world.regions: what a region let go of keeps: the state of its objects, their births in the tables, what they count in the
// fingerprint of a snapshot, its statements and the isolated sections to be bound again when it loads anew
struct released_region {
	region_release::region_state state;
	region_release::region_births births;
	region_release::region_tally tally;
	std::vector<std::size_t> statements;
	std::vector<TIsolated *> unbound;
	bool chunked { false };
};

class state_serializer {

public:

// methods
	// starts deserialization from specified file, returns context pointer on success, throws otherwise
	std::shared_ptr<deserializer_state>
	    deserialize_begin(std::string const &Scenariofile);
	// continues deserialization for given context, amount limited by time, returns true if needs to be called again
	bool
	    deserialize_continue(std::shared_ptr<deserializer_state> state);
	// a model instance of the values of a record (world/worldloadreaders.cpp), made and inserted as deserialize_node() makes and
	// inserts one of the words: its node (the ranges and the name, lower case, none as empty), where it is and its turn about the
	// vertical, before the placement, and what follows them. Place: where it is defined, for the log
	struct model_record {
		scene::node_data node;
		glm::dvec3 location { 0.0 };
		float angle { 0.f };
		model_words::record_values values;
	};
	void MakeModel( model_record Model, scene::scratch_data &Scratchpad, std::function<std::string()> const &Place );
	// the placement of what follows, of the values of an origin, an endorigin, a scale, an endscale and a rotate, as the text way reads
	// them (deserialize_origin() and the rest). Place: where the statement is, for the log
	void LoadOrigin( glm::dvec3 const &Offset, scene::scratch_data &Scratchpad );
	void LoadEndOrigin( scene::scratch_data &Scratchpad, function_ref<std::string()> Place );
	void LoadScale( glm::vec3 Factor, scene::scratch_data &Scratchpad, function_ref<std::string()> Place );
	void LoadEndScale( scene::scratch_data &Scratchpad, function_ref<std::string()> Place );
	void LoadRotate( glm::vec3 const &Rotation, scene::scratch_data &Scratchpad );
	// the statements of a scenario, of the values the text way reads (simulation/scenariovalues.h) or the reader of their records: a
	// trainset opened (Before: the place for the message of a trainset still open, which it closes), the word reversed, the assignment,
	// its end; the time; FirstInit, which makes the scene of what came before it; a vehicle, nullptr where it can't be made (logged),
	// and one made put into the scene. Place: where the statement is, for the log
	void LoadTrainset( scenario_values::Trainset const &Values, scene::scratch_data &Scratchpad, function_ref<std::string()> Place, function_ref<std::string()> Before );
	void LoadReversed( scene::scratch_data &Scratchpad, function_ref<std::string()> Place ) const;
	void LoadAssignment( scenario_values::Assignment const &Values, scene::scratch_data &Scratchpad ) const;
	void LoadEndTrainset( scene::scratch_data &Scratchpad, function_ref<std::string()> Place );
	void LoadTime( scenario_values::Time const &Values, scene::scratch_data &Scratchpad );
	void LoadFirstInit( scene::scratch_data &Scratchpad );
	void LoadLua( scenario_values::Lua const &Values );
	TDynamicObject * MakeVehicle( scenario_values::Vehicle const &Values, scene::scratch_data &Scratchpad, scene::node_data const &Nodedata, function_ref<std::string()> Place );
	void AddVehicle( TDynamicObject &Vehicle, function_ref<std::string()> Place ) const;
	// the name of a node as the loader keeps it: none is no name
	static std::string NodeName( std::string Name );
	// the objects of the statements read, made and put into the scene as the text way makes them of its words (deserialize_node(),
	// deserialize_isolated()), with the placement of the scratchpad. Place: where the statement is, for the log. returns: the object made,
	// null where it is left out (a track of an unknown type, the catenary not loaded)
	TTrack *LoadTrack( track_reading::Statement const &Statement, scene::node_data const &Nodedata, scene::scratch_data const &Scratchpad, function_ref<std::string()> Place );
	TTraction *LoadTraction( traction_reading::Statement const &Statement, scene::node_data const &Nodedata, scene::scratch_data const &Scratchpad, function_ref<std::string()> Place );
	TTractionPowerSource *LoadPowerSource( traction_reading::PowerSource const &Source, scene::node_data const &Nodedata, scene::scratch_data const &Scratchpad, function_ref<std::string()> Place );
	sweep_node *LoadSweep( sweep_reading::Statement const &Statement, scene::node_data const &Nodedata, scene::scratch_data const &Scratchpad, function_ref<std::string()> Place );
	TrackPoint *LoadTrackPoint( TrackPointDefinition Definition, std::vector<std::string> const &Problems, scene::node_data const &Nodedata, scene::scratch_data const &Scratchpad, function_ref<std::string()> Place );
	// a road of its axis and its entries as they are read (track_reading::ReadPath(), node_entries::Read())
	road_node *LoadRoad( track_reading::Path const &Axis, std::vector<node_entries::Entry> const &Entries, scene::node_data const &Nodedata, scene::scratch_data const &Scratchpad, function_ref<std::string()> Place );
	// a junction of its centre and its entries as they are read (node_entries::Read()); a junction of two roads is made the road it is.
	// returns the node made
	scene::basic_node *LoadJunction( glm::dvec3 const &Centre, std::vector<node_entries::Entry> const &Entries, scene::node_data Nodedata, scene::scratch_data const &Scratchpad, function_ref<std::string()> Place );
	// a point of the roads (a crossing, a spawn point, a despawn point, a crosswalk) as it is read (roadpoint_reading::Read())
	roadpoint_node *LoadRoadPoint( roadpoint_reading::Statement const &Statement, scene::node_data const &Nodedata, scene::scratch_data const &Scratchpad, function_ref<std::string()> Place );
	// a power line or a pole as it is read, moved by the offset of the scratchpad (powerline::ReadLine(), powerline::ReadPole()), or the
	// error of its reading, told as of End (where the reading stopped)
	powerline_node *LoadPowerLine( powerline::LineDefinition Definition, std::string_view Error, scene::node_data const &Nodedata, scene::scratch_data const &Scratchpad, function_ref<std::string()> Place, std::string_view End );
	powerpole_node *LoadPowerPole( powerline::PoleEntry const &Definition, std::string_view Error, scene::node_data const &Nodedata, scene::scratch_data const &Scratchpad, function_ref<std::string()> Place, std::string_view End );
	// an entry of the catenary of its words (catenary_scene_entry()), of the file (the layer) it belongs to
	void LoadCatenary( std::vector<std::string> const &Tokens, std::string const &File, scene::scratch_data const &Scratchpad );
	// the directive catenary of the name of its file
	void LoadCatenaryFile( std::string const &Filename, scene::scratch_data const &Scratchpad );
	// an isolated circuit of its name and the names of its tracks, in lower case as the parser gives them
	void LoadIsolated( std::string const &Name, std::vector<std::string> const &Tracks );
	// the shapes, the lines and the terrain of the values read, from the text or from a record (world/worldload.h), as the text way
	// makes them: File, the file the shape is written in (its terrain, the switches left out); Place, where the lines are, for the log;
	// Input, the parser of the text, which the tape being recorded follows; a record has none. LoadTerrain() gives back what is to be
	// read after the directive, in the order of its files, which the text way passes to the parser
	void LoadShape( scene::node_words::ShapeSource const &Source, scene::node_data const &Nodedata, scene::scratch_data &Scratchpad, std::string_view File );
	void LoadLines( scene::node_words::LinesSource const &Source, scene::node_data const &Nodedata, scene::scratch_data &Scratchpad, std::string_view Place );
	std::vector<terrain_followup> LoadTerrain( std::vector<std::string> const &Files, scene::scratch_data &Scratchpad, cParser const *Input );
	// the heightmap terrain by the words of its directive: its name the first of them
	void LoadHeightmapTerrain( std::vector<std::string> const &Words, scene::scratch_data &Scratchpad, cParser *Input );
	// the statements of the text, read by the parser as a scenery file holds them, with the placement and the group of the scratchpad:
	// the text way of a load from records (world/worldload.h), for a record no reader takes, a text of a run, an include
	// Package and Place: where the text is, as a parser of the text of the package names it (cParser::PlaceRuns())
	void
	    deserialize_text( std::string const &Text, scene::scratch_data &Scratchpad, std::string const &Package, include_substitute::run_place const &Place );
    // what the statements of a tile of the surroundings made while the streaming makes them (simulation/scenerychunks.h): the model
    // instances of the surroundings, which go into the region alone and are let go of with the tile, and whether anything which stays
    // in the scene was made (shapes, lines, 3d terrain, an instance of another kind)
    struct tile_made {
        std::vector<TAnimModel *> models;
        // the named instances the streaming makes and lets go of (world_load::Streamed()): in the tables, as those of the scenery file
        std::vector<TAnimModel *> named;
        // the instances which stay in the scene as those of the scenery file do (a lamp, smoke, a platform), in the tables: made the first
        // time alone, the statement made again leaves them out
        std::size_t kept { 0 };
        // the statement stays whole: made once (a node of the text way of another kind than a model, triangles or lines)
        bool stays { false };
        // the statement was made before (the tile or region is made anew): what it logs was logged then, once for its place
        bool again { false };
    };
    // the statements made from now on note there what they make; nullptr: they don't any more
    void
        make_into( tile_made *Made ) { m_tilemade = Made; }
    // stores class data in specified file, in legacy (text) format. the path of the file which couldn't be written, empty when all are
    [[nodiscard]] std::string
        export_as_text( std::string const &Scenariofile ) const;
	// create new model from node stirng
	// the model goes to the layer given, or to the active one with none given
	TAnimModel * create_model(std::string const &src, std::string_view name, const glm::dvec3 &position, scene::layer_handle Layer = null_handle);
	// places the vehicles, given as their node statements, as a trainset on the path, while the simulation runs. returns: the vehicles made
	std::vector<TDynamicObject *> insert_trainset(std::string_view Name, TTrack *Path, double const Offset, std::string const &Consist, bool const Reversed = false);
	// places the trainsets of the definition, written as in a scenery file (trainset ... endtrainset), while the simulation runs.
	// nothing is placed if the definition holds anything else, or names a track which doesn't exist or a vehicle name in use.
	// returns: the vehicles made
	std::vector<TDynamicObject *> insert_trainsets(std::string const &Definition);
    // what the text of a statement and its record of version 8 (world/worldloadlogic.cpp) both end in: the object made of the values
    // read, and put into the simulation. Place, where the statement is (cParser::Place(), world_load::Origin::Text()), goes to the
    // log; Span is its text, invalid for a record
    void add_event( basic_event *Event );
    TMemCell * make_memorycell( scene::node_data const &Nodedata, MemCellWords const &Words, scene::scratch_data const &Scratchpad );
    void add_memorycell( TMemCell *Cell, std::string_view Place, scene::source_span const &Span );
    TEventLauncher * make_eventlauncher( scene::node_data const &Nodedata, glm::dvec3 const &Location, launcher_words::Definition const &Definition, scene::scratch_data const &Scratchpad );
    void add_eventlauncher( TEventLauncher *Launcher, std::string_view Place, scene::source_span const &Span );
    sound_source * make_sound( scene::node_data const &Nodedata, glm::dvec3 const &Location, scene::scratch_data const &Scratchpad );
    void add_sound( sound_source *Sound, std::string_view Place );
	// create new eventlauncher from node stirng
	TEventLauncher * create_eventlauncher(std::string const &src, std::string_view name, const glm::dvec3 &position);
	// creates model instances defined by an include directive placed or changed in the scenery editor, to show the outcome.
	// everything else the included template defines is left out, and takes effect when the saved scenery is loaded.
	// Context: placement in effect at the location of the directive. returns: number of created models and of skipped statements
	std::pair<int, int> preview_include(std::string const &Directive, scene::layer_context const &Context, scene::layer_handle Layer, scene::instance_handle Instance);
	// with world.regions: loads from the logic cache the regions around the vehicles which aren't loaded yet, looking once a second of
	// the simulation time, so every run looks at the same moments, and in every frame the regions which wait with launches of their
	// events kept. nothing once all are loaded, nor for a scenery loaded whole
	void update_regions( double Deltatime );
	// with world.regions: loads the regions around the camera which aren't loaded yet, looking once a second of the real time, so that
	// a free camera flown away from the vehicles finds the scenery also while the game is paused, and keeps them from being let go of
	void UpdateCameraRegions( glm::dvec3 const &Camera, double RealTime );
	// with world.regions: the regions loaded after the start of a scenery loaded by regions, in groups each loaded at once, in the order
	// they were loaded in; nullopt for a scenery loaded whole. a snapshot keeps them, as the tables of the scenery fill in that order
	std::optional<std::vector<std::vector<std::uint64_t>>> const &late_regions() const { return m_lateregions; }
	// with world.regions: loads every region of the logic still waiting, at once. nothing for a scenery loaded whole
	void load_waiting_regions();
	// with world.regions: the regions let go of, for a snapshot
	std::map<std::uint64_t, released_region> const &released_regions() const { return m_released; }
	// with world.regions: lets go of again the regions a snapshot put over the scenery had let go of, with the state they kept then. a
	// region something points at now stays, with that state put over its objects
	void release_restored( std::map<std::uint64_t, region_release::region_state> States );

    // the hash of this build for the logic cache
    static std::uint64_t logic_cache_engine();
    // the hashes of this build for the cache of the shapes and for the height layer, which a load takes only of it
    static std::uint64_t ShapeCacheEngine();
    static std::uint64_t HeightLayerEngine();
    // the settings of a load which go into the source hash of the logic cache, for a load with the binary terrain file or not, and with
    // the shapes in the cache of the shapes or not (world.terrain)
    static world_logic_cache::load_settings logic_cache_settings( bool const Binaryterrain, bool const Terrainblocks );

private:
// methods
    // the state of a scenery load: from its files, or from the tape of its logic cache (world.binary)
    // Terrainblocks: the shapes are kept in the cache of the shapes rather than on the tape (world.terrain), so the tape is replayed only
    // with that cache current
    static std::shared_ptr<deserializer_state> make_deserializer_state( std::string const &Scenariofile, bool const Binaryterrain, bool const Terrainblocks, bool const Classicterrain, bool const Worldsource );
    // with world.load.records: makes the packages the includes of the scenario stand for from their records, ahead of the statement read
    // after their include, a slice of the time of a step at a time. returns: whether they are made
    bool make_packages( deserializer_state &State );
    // at FirstInit, ahead of what looks for the models by their names: makes the models left to the streaming which more refers to than
    // the index of the scenario knew, and leaves what else only shows of the regions of the packages to it (add_shows())
    void make_referred_models( std::string const &Scenariofile );
    // the models of the names looked for which lie in the tiles of the surroundings, as nothing referred to them when the scenario was
    // compiled: made at the start, their tiles leaving them out
    void make_surroundings_models( std::string const &Scenariofile );
    // binds the functions of the keywords of the statements to the parser and the scratchpad of the state
    void bind_statements( deserializer_state &State );
    // the statement the keyword begins
    void deserialize_statement( deserializer_state &State, std::string const &Token );
    // reads the statements of the scenery one by one, noting them while the tape is recorded. returns: whether the time of the call ran out
    // before the last of them
    bool deserialize_statements( deserializer_state &Loading, std::chrono::steady_clock::time_point const Started );
    // replays the statements of the tape in the order of the state
    bool deserialize_ordered( deserializer_state &State, std::chrono::steady_clock::time_point const Started );
    // replays the statement of the table of the state, of the given index
    void replay_statement( deserializer_state &State, std::size_t Index );
    // with world.regions: keeps the state of a load by regions for the regions left out, if there are any
    void keep_regions( std::shared_ptr<deserializer_state> const &State );
    // with world.regions, once the start is loaded: what is kept for the regions loaded later and let go of, and only that. the state of
    // the load goes when nothing is left to load later; otherwise the statements no region can replay any more and their tapes go, and
    // the tapes kept in memory are mapped from temporary files (world_logic_cache::KeepStatements(), KeepSegments())
    void trimRegions();
    // replays the statements of the regions, in the order of the tape, and initializes what they made
    void load_regions( std::vector<std::uint64_t> const &Regions );
    // with world.regions: lets go of the regions of the logic no vehicle has needed for a while (simulation/regionrelease.h)
    void release_regions();
    // lets go of the group of bound regions, if nothing outside it points at its objects. returns: whether it went
    bool release_group( std::vector<std::uint64_t> const &Group, double const Now );
    // puts back the state of the regions let go of which just loaded anew, and binds their isolated sections again. returns: the
    // objects they made anew, with the births of those they let go of, for region_release::settle()
    std::pair<region_release::region_objects, region_release::region_births> restore_released( std::vector<std::uint64_t> const &Regions );
    // with world.regions: notes what the statement of the index made, from the sizes of the tables before it (table_sizes()), and
    // the statement itself if it made something or is an isolated statement (Isolated)
    void note_made( std::uint64_t Region, std::size_t Index, std::vector<std::size_t> const &Before, bool Isolated );
    // the events made by those of the regions which were let go of and load anew
    std::unordered_set<basic_event const *> reloaded_events( std::vector<std::uint64_t> const &Regions ) const;
    // loads the regions of each group which still wait, each group at once, in the order given
    void load_region_groups( std::vector<std::vector<std::uint64_t>> const &Groups );
    // loads the region of the vehicle the player starts in (-v, humanctrlvehicle, the snapshot), with the regions bound to it, if
    // it's a parked vehicle of a region which waits
    void load_start_vehicle_region();
    // loads the regions which wait with the launches of their events kept (event_manager::launch_deferred()), with the regions bound
    // to them, so the launches run in the next frame rather than when a vehicle comes near
    void load_launched_regions();
    // the regions given which still wait, in their order
    std::vector<std::uint64_t> waiting_among( std::vector<std::uint64_t> const &Regions ) const;
    // lets go of the region of the scenery loaded before and of what was kept for it outside the tables of the simulation, and makes
    // an empty region for the next one to be read into
    void clearScenery();
    // restores class data from provided stream
    void deserialize_area( cParser &Input, scene::scratch_data &Scratchpad );
    void deserialize_isolated( cParser &Input, scene::scratch_data &Scratchpad );
    void deserialize_assignment( cParser &Input, scene::scratch_data &Scratchpad );
    void deserialize_atmo( cParser &Input, scene::scratch_data &Scratchpad );
    void deserialize_camera( cParser &Input, scene::scratch_data &Scratchpad );
    void deserialize_config( cParser &Input, scene::scratch_data &Scratchpad );
    void deserialize_description( cParser &Input, scene::scratch_data &Scratchpad );
    void deserialize_event( cParser &Input, scene::scratch_data &Scratchpad );
    void deserialize_lua( cParser &Input, scene::scratch_data &Scratchpad );
    void deserialize_firstinit( cParser &Input, scene::scratch_data &Scratchpad );
    void deserialize_group( cParser &Input, scene::scratch_data &Scratchpad );
    void deserialize_endgroup( cParser &Input, scene::scratch_data &Scratchpad );
    void deserialize_light( cParser &Input, scene::scratch_data &Scratchpad );
	void deserialize_node( cParser &Input, scene::scratch_data &Scratchpad );
    // a node statement whose header is read: what it's read from and into, the common data, the line it begins at, for the errors, its
    // place in the file, for scenery opened for editing, and the text of its header as written
    struct node_statement {
        cParser &input;
        scene::scratch_data &scratchpad;
        scene::node_data const &data;
        std::size_t line { 0 };
        std::streamoff begin { 0 };
        std::string_view header;
    };
    // the nodes by their types, for deserialize_node(). returns: false for a node which couldn't be loaded
    bool read_vehicle( node_statement const &Node );
    bool read_track( node_statement const &Node );
    bool read_road( node_statement const &Node );
    bool read_catenary_node( node_statement const &Node );
    bool read_sweep( node_statement const &Node );
    bool read_junction( node_statement const &Node );
    bool read_roadpoint( node_statement const &Node );
    bool read_trackpoint( node_statement const &Node );
    bool read_powerline( node_statement const &Node );
    bool read_powerpole( node_statement const &Node );
    bool read_traction( node_statement const &Node );
    bool read_tractionpowersource( node_statement const &Node );
    bool read_model( node_statement const &Node );
    bool read_triangles( node_statement const &Node );
    bool read_lines( node_statement const &Node );
    bool read_memcell( node_statement const &Node );
    bool read_signal( node_statement const &Node );
    bool read_eventlauncher( node_statement const &Node );
    bool read_sound( node_statement const &Node );
    void deserialize_origin( cParser &Input, scene::scratch_data &Scratchpad );
    void deserialize_endorigin( cParser &Input, scene::scratch_data &Scratchpad );
    void deserialize_scale( cParser &Input, scene::scratch_data &Scratchpad );
    void deserialize_endscale( cParser &Input, scene::scratch_data &Scratchpad );
    void deserialize_rotate( cParser &Input, scene::scratch_data &Scratchpad );
    void deserialize_sky( cParser &Input, scene::scratch_data &Scratchpad );
    void deserialize_weather( cParser &Input, scene::scratch_data &Scratchpad );
    void deserialize_test( cParser &Input, scene::scratch_data &Scratchpad );
    void deserialize_time( cParser &Input, scene::scratch_data &Scratchpad );
    void deserialize_trainset( cParser &Input, scene::scratch_data &Scratchpad );
    // opens the trainset whose header follows in the input
    void open_trainset( cParser &Input, scene::scratch_data &Scratchpad );
    void deserialize_terrain( cParser &Input, scene::scratch_data &Scratchpad );
    void deserialize_heightmapterrain( cParser &Input, scene::scratch_data &Scratchpad );
    void deserialize_editorterrain( cParser &Input, scene::scratch_data &Scratchpad );
    void deserialize_endtrainset( cParser &Input, scene::scratch_data &Scratchpad );
    void deserialize_reversed( cParser &Input, scene::scratch_data &Scratchpad );
    TMemCell * deserialize_memorycell( cParser &Input, scene::scratch_data const &Scratchpad, scene::node_data const &Nodedata );
    void deserialize_signal( cParser &Input, scene::scratch_data &Scratchpad, scene::node_data const &Nodedata, std::size_t Line );
    static void insert_signal_event( basic_event *Event );
    TEventLauncher * deserialize_eventlauncher( cParser &Input, scene::scratch_data const &Scratchpad, scene::node_data const &Nodedata );
	// Local, when given: where the instance is in the axes of the scenery, which on the plane is its location
	TAnimModel * deserialize_model( cParser &Input, scene::scratch_data &Scratchpad, scene::node_data const &Nodedata, glm::dvec3 *Local = nullptr );
	// the 3d terrain model of the node: imported as shapes of the region, or passed over where its shapes come from elsewhere (the binary
	// terrain, the cache of the shapes). returns: false when the model couldn't be loaded
	bool readTerrainModel( cParser &Input, scene::scratch_data &Scratchpad, scene::node_data const &Nodedata );
	// imports the 3d terrain model of the node as shapes of the region. returns: false when the model couldn't be loaded
	bool importTerrainModel( cParser &Input, scene::scratch_data &Scratchpad, scene::node_data const &Nodedata );
	// loads a run of model instances straight from the text. returns: true if any were loaded, false if the definition at hand is left to the parser
	bool deserialize_models( cParser &Input, scene::scratch_data &Scratchpad, scene::node_data &Nodedata, std::size_t Line, std::streamoff Sourcebegin );
	// the first instances of the models of a run, by their appearances, which the next ones are set up after; those of the classic trees
	// drawn as TreeGenX by the variant
	struct model_twins {
		std::vector<TAnimModel const *> plain;
		std::map<std::string, TAnimModel const *, std::less<>> trees;
	};
	struct model_place {
		std::size_t line{0};
		scene::source_span span;
	};
	// makes the instance of an entry of such a run
	void place_model_entry( cParser const &Input, scene::scratch_data const &Scratchpad, scene::node_data const &Nodedata, scene::model_entry_block const &Block, scene::model_entry const &Entry, model_twins &Twins, model_place const &Place );
	// makes model instance defined by a scenery file a part of the simulation; Local: where it is in the axes of the scenery
	// Place: where it is defined, for the log
	bool insert_model( TAnimModel *Instance, glm::dvec3 const &Local, function_ref<std::string()> Place, scene::source_span const &Span );
    // an instance of a tile the streaming makes which stays in the scene (tile_made::kept): counted the first time, deleted when the
    // statement is made again, as the one made the first time stays. returns: whether it was deleted
    bool keptPart( TAnimModel *Instance );
	// what the statement just read made of the surroundings, while the tape is recorded
	world_source::statement_surroundings made_surroundings( std::string_view Token, std::optional<glm::dvec3> const &Location, world_logic_cache::context const &Context ) const;
    TDynamicObject * deserialize_dynamic( cParser &Input, scene::scratch_data &Scratchpad, scene::node_data const &Nodedata );
    sound_source * deserialize_sound( cParser &Input, scene::scratch_data const &Scratchpad, scene::node_data const &Nodedata );
    // shows the model of a node statement of an included template, whose keyword was read (preview_include()), and passes over any other
    // node. returns: number of created models and of skipped statements
    std::pair<int, int> preview_node( cParser &Input, scene::scratch_data &Scratchpad, scene::layer_handle Layer, scene::instance_handle Instance );
    void init_time();
    // skips content of stream until specified token
    void skip_until( cParser &Input, std::string_view Token );
    // transforms provided location by specifed rotation and offset
    glm::dvec3 transform( glm::dvec3 Location, scene::scratch_data const &Scratchpad );
    void export_nodes_to_stream( std::ostream &, bool Dirty ) const;
    // adds the node to its table. when the name is taken and the logic cache is being recorded, the regions of the two nodes are
    // noted (world_logic_cache::insert_noting), to be bound if something refers to the name, for the nodes which go into the region as their statement is read: the
    // tracks, the traction, the memory cells, the sounds and the model instances. returns: false if the name was taken
    template <typename Table_, typename Item_>
    bool insert_named( Table_ &Table, Item_ *Item );
    // while the logic cache is recorded: notes the statement being read as the one which made the node, given by the address of its
    // scene::basic_node, or of a sound
    void note_statement( void const *Node );

// members
    // the state of the load whose logic cache is being recorded, while deserialize_continue() runs; nullptr otherwise
    deserializer_state *m_recording { nullptr };
    // the census of the prefabs of that load (deserializer_state::census), while deserialize_continue() runs; nullptr otherwise
    scene::prefab_census::Census *prefabCensus { nullptr };
    // while it's recorded, what the statement being read made: the model instances, the tile of the first if it is one of the
    // surroundings, or the tile and the name of the first if it would be one but for its name, whether it is a node of geometry, and
    // whether one whose shapes went to the cache of the shapes (world.terrain)
    struct statement_made {
        std::size_t models { 0 };
        std::uint64_t tile { 0 };
        std::uint64_t namedTile { 0 };
        std::string name;
        bool geometry { false };
        bool cachedShapes { false };
    };
    statement_made m_statementmade;
    // while the streaming makes a tile of the surroundings, what its statement made (make_into())
    tile_made *m_tilemade { nullptr };
    // whether the statement being made is made again by the streaming: a fault of the data it has is logged once
    bool made_again() const { return m_tilemade != nullptr && m_tilemade->again; }
    // while the packages are made from their records: the instances whose model and skin the next ones take (make_packages())
    model_twin_map *m_modeltwins { nullptr };
    // till FirstInit: the regions of the logic whose models the streaming makes later, and the Lua scripts the scenario ran
    std::vector<std::unique_ptr<world_load::ReadRegion>> m_leftregions;
    std::vector<std::string> m_luafiles;
    // with world.regions: the state of the load, its tape and table, kept for the regions loaded later, the statements of each of
    // those not loaded yet, in the order of the tape, and the simulation time since the vehicles were last looked at [s]
    struct region_source {
        std::shared_ptr<deserializer_state> state;
        std::map<std::uint64_t, std::vector<std::size_t>> waiting;
        double sincecheck { 0.0 };
        double sinceCameraCheck { 0.0 }; // the real time since the camera was last looked at [s]
    };
    region_source m_regions;
    // with world.regions: the groups of regions loaded after the start (late_regions())
    std::optional<std::vector<std::vector<std::uint64_t>>> m_lateregions;
    // with world.regions: what the statements of each region loaded made, the statements which made it, and whether the region loaded
    // with the scenery, its plain model instances going into the tiles of the surroundings (world.chunks)
    struct region_made {
        region_release::region_objects objects;
        std::vector<std::size_t> statements;
        bool chunked { false };
    };
    std::map<std::uint64_t, region_made> m_made;
    // with world.regions: the regions let go of
    std::map<std::uint64_t, released_region> m_released;
    std::map<std::uint64_t, double> m_regionseen; // the simulation time each region loaded was last needed at
    std::map<std::uint64_t, double> m_regiontried; // when each region was last kept by something pointing at it
    std::map<std::uint64_t, std::string> m_regionrefused; // why the group of each region was last kept, as the log told it
    std::size_t m_isolatedread { 0 }; // the isolated statements read, by which note_made() tells one
    // the statement being replayed is of a region let go of which loads anew, and its plain model instances are in the tiles
    bool m_reloading { false };
    bool m_reloadchunked { false };
};

} // simulation

//---------------------------------------------------------------------------
