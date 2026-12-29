/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <compare>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <unordered_map>
#include <utility>
#include <vector>

#include "utilities/parsertape.h"
#include "world/worldcache.h"

class MappedFile;

// the cache of the logic of a scenery on the plane body (docs/world-format-eu07.md, sections 7 and 13, step 2): the tape of what the
// scenery parser gave the loader (utilities/parsertape.h), kept in a cache file of the logic layer next to the scenery. the loader
// replays it through the same parsers when it is current, so the scenery it builds is the same bit for bit, with no include
// expanded. until the logic is split into regions (step 3) the tape is one, in package blocks of the file
namespace world_logic_cache {

inline constexpr std::uint32_t tape_tag{world_cache::four_cc('T', 'A', 'P', 'E')};
inline constexpr std::uint32_t statements_tag{world_cache::four_cc('S', 'T', 'M', 'T')};
// the segments of a split cache, and the names of the files its tapes were recorded from
inline constexpr std::uint32_t segments_tag{world_cache::four_cc('S', 'E', 'G', 'S')};
inline constexpr std::uint32_t files_tag{world_cache::four_cc('F', 'I', 'L', 'E')};
// the keys of the runs of statements of the segments of a split cache (segment::key), for the next split to take over those as they were
inline constexpr std::uint32_t keys_tag{world_cache::four_cc('S', 'K', 'E', 'Y')};
// the files of each segment of a split cache, by their indices among the files of the whole tape: what the patch of the cache after an
// edit (world/worldlogicpatch.h) finds the segments of an edited file by, without unpacking the shared ones
inline constexpr std::uint32_t segment_files_tag{world_cache::four_cc('S', 'F', 'I', 'L')};
// the includes the segments of a split cache hold whole (segment::include), with the settings which decided their tokens (settings_hash())
inline constexpr std::uint32_t includes_tag{world_cache::four_cc('I', 'N', 'C', 'L')};

// a statement of the scenery on the tape: where its first entry is, and the region of the logic it belongs to, a tile of level 10 of
// the plane body (8192 m) where it put its first node or shape, or none (0) for a statement of the whole package: an event with no
// place, the time, the weather, a trainset. the logic still loads whole, in the order of the tape; the table is what loading it by
// regions will go by (section 13, D4)
struct statement {
	// where its first entry is, on the tape of its segment (see segment)
	std::uint64_t offset{0};
	std::uint64_t region{0};
	// the index of the transformations the statement was read with, in the list of contexts
	std::uint32_t context{0};
	// the state of the tape at the start of the statement, for a reader moved there (parser_tape::reader::seek)
	parser_tape::state start;
	// the index of its segment
	std::uint32_t segment{0};
	// a statement of a trainset (trainset, its vehicles, endtrainset) put into the region of its track, as the consist stands with no
	// driver: a load by regions makes it with the package, in the order of the tape, when its region is one it starts with
	bool vehicles{false};
	// a node of a shape the cache of the shapes holds (world.terrain): its replay makes nothing, so split_tape() leaves it out of the
	// table and of the tapes of the segments. never in a table written
	bool cachedShapes{false};

	friend bool operator==(statement const &, statement const &) = default;
};

// the transformations in force as a statement is read: the top of the origin stack and of the scale stack, if any, and the rotation;
// what a region loaded on its own has to set before each of its statements, the directives that set them being of the whole package.
// kept as the bits of the numbers, so they come back exactly
struct context {
	bool has_offset{false};
	double offset_x{0.0};
	double offset_y{0.0};
	double offset_z{0.0};
	bool has_scale{false};
	float scale_x{1.0f};
	float scale_y{1.0f};
	float scale_z{1.0f};
	float rotation_x{0.0f};
	float rotation_y{0.0f};
	float rotation_z{0.0f};

	friend bool operator==(context const &, context const &) = default;
};

// two regions of the logic which hold objects of the same name (section 13, D4): which of them the name leads to, and so what refers
// to it, depends on the order they load in, so they load together and in the order of the tape. the lower region first
struct region_binding {
	std::uint64_t first{0};
	std::uint64_t second{0};

	friend auto operator<=>(region_binding const &, region_binding const &) = default;
};

// the statements and the contexts they refer to, and the regions bound by repeated names, sorted and each pair once
struct statement_table {
	std::vector<statement> statements;
	std::vector<context> contexts;
	std::vector<region_binding> bindings;
	// the regions a load by regions starts with: those around the vehicles of the scenery, with the regions bound to them; sorted
	std::vector<std::uint64_t> start_regions;
	// the events placed in regions which events of the whole package set off, each with its region, sorted by the name: a load by
	// regions keeps a launch of one whose region isn't loaded until it is
	std::vector<std::pair<std::string, std::uint64_t>> deferred_events;
	// the vehicles of the consists standing with no driver which went into regions, each with the region of its consist, sorted by
	// the name: a load by regions loads the region of the vehicle the player starts in, and starts with those of the vehicles the
	// crew commands of the events name
	std::vector<std::pair<std::string, std::uint64_t>> parked_vehicles;
	// the events whose name more than one statement gives, each with the statement of the first of them, which leads the name
	// (repeated_names): a load by statements keeps it the lead whatever order the events load in
	std::vector<std::pair<std::string, std::uint64_t>> repeated_events;

	friend bool operator==(statement_table const &, statement_table const &) = default;
	// the index of the context, added when it differs from the last one
	std::uint32_t context_index(context const &Context);
};
// the region of a statement that put its first node or shape at the point, in metres of the scenery
std::uint64_t statement_region(double X, double Z);
// notes that the two regions hold objects of the same name. nothing for one region, or for a statement of the whole package (0)
void bind_regions(statement_table &Table, std::uint64_t First, std::uint64_t Second);
// adds the item to its table. when its name is taken and Noting is set, Repeated(earlier, item) is called with the earlier item of
// the name, which keeps it. returns: false if the name was taken. the table has find(name) and insert(item), the items name()
template <typename Table_, typename Item_, typename Repeated_>
bool insert_noting(Table_ &Table, Item_ *Item, bool const Noting, Repeated_ const &Repeated) {
	Item_ const *earlier{Noting ? Table.find(Item->name()) : nullptr};
	if (true == Table.insert(Item))
		return true;
	if (earlier != nullptr && earlier != Item)
		Repeated(*earlier, *Item);
	return false;
}
// the regions the bindings join, in groups which have to load together: each group sorted, the groups by their first region
std::vector<std::vector<std::uint64_t>> bound_regions(statement_table const &Table);
// the regions with all those bound to any of them by repeated names, sorted, each once. none (0) is left out
std::vector<std::uint64_t> with_bound_regions(statement_table const &Table, std::vector<std::uint64_t> Regions);
// the regions to load for the launches of events kept until their regions load (event_manager::launch_deferred()): the regions of the
// launches with the regions bound to them, those of them which still wait (Waiting), sorted
std::vector<std::uint64_t> LaunchRegions(statement_table const &Table, std::vector<std::uint64_t> Launched, std::map<std::uint64_t, std::vector<std::size_t>> const &Waiting);
// the region of the consist of the vehicle of the name among the parked vehicles of the table; none (0) for a vehicle which isn't
// one of them
std::uint64_t parked_vehicle_region(statement_table const &Table, std::string_view Name);
// the region of the statement of the index; none (0) for an index past the table, as std::string::npos
std::uint64_t region_of_statement(statement_table const &Table, std::size_t Index);
// whether the statements from first to last, those of a trainset (trainset, its vehicles, endtrainset), have one region and one
// vehicles flag: a load by regions replays a vehicle apart from its trainset otherwise, and makes it with no trainset open
bool StatementsTogether(statement_table const &table, std::size_t first, std::size_t last);
// puts the statements from first to last, those of a trainset, with the whole package unless they're together already. the statement
// of a vehicle gets a region of its own when the vehicle made a track on the run at the free end of its track (TTrack::NullCreate()).
// returns: whether it moved them
bool KeepTogether(statement_table &table, std::size_t first, std::size_t last);
// a trainset as the recording of the scenery saw it: its first statement (trainset) and last (endtrainset), the statements of its
// vehicles (made or not), the regions of its vehicles and of the tracks under them, the names of the vehicles, and whether any of
// those keeps regions loaded (simulation::keeps_regions)
struct RecordedTrainset {
	std::size_t first{0};
	std::size_t last{0};
	std::vector<std::size_t> vehicleStatements;
	std::vector<std::uint64_t> regions;
	std::vector<std::string> vehicles;
	bool keeps{false};
};
// the trainsets as the recording of the scenery reads their statements, each given by its index in the table
class TrainsetRecording {
public:
	// a trainset statement opens one. leftOpen: the one before had no endtrainset, and was closed (Close()) as this one opened, at
	// this statement: it ends with the statement ahead of this one. an older record, as when the one left open was empty and wasn't
	// recorded, stays as it was
	void Open(std::size_t index, bool leftOpen);
	// a vehicle of the open trainset, made or not: the region its statement gets is one of the consist's own (PlaceTrainset())
	void AddVehicle(std::size_t index);
	// the statement closes the open trainset, recorded with its regions, vehicles and keeps as the record gives them
	void Close(std::size_t index, RecordedTrainset record);
	std::vector<RecordedTrainset> const &Trainsets() const { return trainsets; }

private:
	std::size_t first{0};
	std::vector<std::size_t> vehicleStatements;
	std::vector<RecordedTrainset> trainsets;
};
// places the statements of the trainset, all of them together. those of a consist standing with no driver go into the first of its
// regions, so that a load by regions makes the consist with its tracks, and only the vehicles which drive or move keep regions loaded:
// the regions of its vehicles, of the tracks under them and of the statements of its vehicles (a vehicle which made a track at the
// free end of its own, TTrack::NullCreate()). its vehicles are added to the parked ones with that region, unsorted. those of a consist
// with a driver, or with no regions, or with a region on a statement other than those of its vehicles go with the whole package.
// returns: the regions of a consist placed, in their order, the first the one it went into, to be bound to it; nothing for one of the
// whole package
std::vector<std::uint64_t> PlaceTrainset(statement_table &table, RecordedTrainset const &trainset);
// puts with the whole package the trainsets whose statements are split across regions, or across the vehicles flag, once they were
// placed (PlaceTrainset()): defensive, as a range of statements recorded for each trainset alone is together then. returns: the first
// vehicle of each
std::vector<std::string> CheckTrainsets(statement_table &table, std::vector<RecordedTrainset> const &trainsets);

// an event recorded, as its placement in the regions sees it: the statement that gave it (npos for a name more than one statement
// gives), the regions of the statements that made what it refers to (none, 0, for what no statement of a region made: a node of the
// whole package, a cell built into the simulation, a power source, which are there whatever regions load), and the events it sets
// off, by their indices among the events
struct event_references {
	std::string name;
	std::size_t statement{std::string::npos};
	std::vector<std::uint64_t> regions;
	std::vector<std::size_t> children;
};
// what placing the events did: how many it put into regions, and each pair of regions it bound anew, with the index of the event
// which bound it and whether by the events that event sets off rather than by what it refers to
struct event_placement {
	struct binding {
		std::size_t event{0};
		bool children{false};
		std::uint64_t first{0};
		std::uint64_t second{0};

		friend bool operator==(binding const &, binding const &) = default;
	};
	std::size_t placed{0};
	std::vector<binding> bindings;
};
// the regions an event goes into by the regions of the statements that made what it refers to: those regions, sorted, each once,
// none (0) left out, as what no statement of a region made is always there; empty for an event which stays with the whole package
std::vector<std::uint64_t> event_regions(std::vector<std::uint64_t> Regions);
// puts the statement of each event of the whole package which refers to something in regions into the first of its event_regions(),
// binding the others to it; then binds the region of each event put into a region to the regions of the events it sets off. the
// events in regions which an event of the whole package sets off, or a launcher of the whole package (Launched, by their indices among
// the events), go into the deferred events of the table: a load by regions keeps their launches until their regions load
event_placement place_events(statement_table &Table, std::vector<event_references> const &Events, std::vector<std::size_t> const &Launched);
// the statements a load by regions starts with, in the order to replay them: those of the start regions in the order of the tape,
// then those of the whole package in that order, with the consists of the start regions (statement::vehicles) among them, as the
// vehicles were made in that order with every region loaded. empty for a table with no start regions
std::vector<std::size_t> start_statements(statement_table const &Table);
// the table as bytes: the contexts with the bits of their numbers, then the statements, the offsets as differences, then the
// bindings and the start regions, in variable-length integers. a cache of another build is never read (the engine hash), so its layout needs no reading
std::string encode_statements(statement_table const &Table);
// returns false, leaving the table as it was, if the bytes aren't a whole table
bool decode_statements(std::string_view Bytes, statement_table &Table);
// the tape goes into package blocks of this size at most
inline constexpr std::size_t tape_part_size{64u * 1024u * 1024u};

// a part of the tape of a scenario, a tape of its own with its own table of files: a run of statements read from the included files
// (the map, the same for every scenario which includes it the same way) or a run of those of the scenario file itself. a shared
// segment starts with nothing of the scenario file which led to it, and goes into a file of its own named after the hash of its
// bytes, so every scenario whose tape has the same run uses the same file; the others are kept in the cache of the scenario
struct segment {
	std::string tape;
	// the file the tape is in instead, when split_tape() wrote it out there (a shared segment of a tape too large to be held whole)
	std::string file;
	// the tape mapped from a temporary file instead, when read_split() unpacked it there (a shared segment larger than
	// mapped_segment_minimum); the file goes with the mapping
	std::shared_ptr<MappedFile const> mapped;
	// the names of the files of the tape, in the order of their indices (parser_tape::check gives them)
	std::vector<std::string> files;
	// the hash of the bytes of a shared segment, 0 for one of the scenario
	std::uint64_t shared{0};
	// of a shared segment: the key of its run of statements on the tape recorded whole, what split_tape() makes its tape of
	std::uint64_t key{0};
	// of a shared segment taken over from the cache written before (earlier_cache), whose file holds it already: the size of its
	// tape, which isn't held. 0 for a segment the split made
	std::size_t taken{0};
	// the include of the scenario file the shared segment holds whole, as include_key() names it (the INCL block); 0 for a segment which doesn't
	std::uint64_t include{0};
	// where on the tape recorded whole the include opened whose statements the shared segment holds, all of them and nothing else:
	// split_tape() sets it, for the key to be given by the include noted there. npos for a segment which isn't such
	std::size_t opening{static_cast<std::size_t>(-1)};
	// a shared segment whose tape is left in its file until a statement of it is replayed (read_split(), ReadSegment()): the file, and
	// the size of the tape. empty and 0 while the tape is held or mapped
	std::string stored;
	std::size_t unread{0};

	// the bytes of the tape held in memory or mapped
	std::string_view bytes() const;
	// the size of the tape, read or not
	std::size_t Size() const;
};
// a shared segment of more bytes than this is read from the cache into a temporary file and mapped, rather than held in memory
inline constexpr std::size_t mapped_segment_minimum{64u * 1024u * 1024u};
// a run of statements of the included files smaller than this stays in the cache of the scenario, rather than a file of its own
inline constexpr std::size_t shared_segment_minimum{64u * 1024u};
// the most statements of a run of the included files: a longer run is cut into runs of this many, each a segment of its own, so that
// the patch of a segment after an edit (world/worldtapepatch.h) reads and writes some tens of megabytes rather than the half a
// gigabyte of the templates of a large scenery. a count of statements rather than of bytes, as an edit of numbers changes the bytes
// but not the statements: the text edited is cut where the text before it was
inline constexpr std::size_t shared_run_statements{8192};
// a shared segment of the cache of the scenario written before, which a split can take over: the size of its tape, and where each of
// its statements begins on it, with the state there, in their order
struct earlier_segment {
	std::uint64_t shared{0};
	std::size_t size{0};
	std::vector<std::pair<std::uint64_t, parser_tape::state>> statements;
	// the names of the files of its tape (segment::files)
	std::vector<std::string> files;
	// the cache named an include it held whole (segment::include): none of its tokens is of the scenario file
	bool whole{false};
};
// the shared segments of the cache of the scenario written before which a split can take over, by their keys: a run of statements
// of the included files as it was then, after an edit of another part of the scenery (docs/world-format-eu07.md, section 10, E2)
struct earlier_cache {
	std::unordered_map<std::uint64_t, earlier_segment> segments;
};
// reads the shared segments of the cache which a split can take over: those with a key, whose file is there and was made by this
// build, of some bytes and with every statement within them, and with the files of their tapes listed. the cache needn't be current. returns the empty string when it was read, the reason why nothing can be taken otherwise
std::string read_earlier(std::string const &Filename, std::string const &Sceneryfolder, std::uint64_t Engine, earlier_cache &Earlier);
// a tape recorded whole: its bytes, the names of the files it was recorded from, and the places the outermost parser opened its
// includes at (parser_tape::writer::includes())
struct tape_source {
	std::string_view bytes;
	std::vector<std::string> const &files;
	std::vector<std::size_t> const &includes;
};
// splits the tape recorded whole into its segments, and moves the statements of the table to them: their segment, their offset
// and their start state on its tape. the statements of the shapes of the cache (statement::cachedShapes) are left out: of the table,
// and of the tapes but for the entries they hold besides their tokens (the groups of the templates opened and closed on the way),
// which go with the statement after them. a run of them alone keeps its last one, which holds those entries. the statements the
// repeated events name (statement_table::repeated_events) are renumbered as those before them are left out. returns the empty
// string on success, the reason of the failure otherwise. the include entries go onto the tapes of the segments too, but those of the
// includes the scenario file opens itself and the ends of the includes: what the patch of a tape after an edit finds the statements of
// the templates by (world/worldtapepatch.h)
// at the includes of the tape a run of the included files ends and another begins, though no statement of the scenario file stands
// between them
// Spillfiles: given, the tapes of the shared segments are written out as they are made, each into the file of this name with the
// index of the segment after it (segment::file), rather than held in memory; for a tape of gigabytes. the caller removes the files
// Earlier: given, a run of statements of the included files whose key is that of a shared segment of the cache written before is
// taken over from it (segment::taken) rather than made again: the same key stands for the same tape, so the segments and the table
// are those the split would make
// Cuts: the indices of the statements of the table, sorted, which begin a segment whatever comes before them: those which follow a run
// of statements taken over from another cache, which isn't on the tape (split_reused())
std::string split_tape(tape_source const &Tape, statement_table &Table, std::vector<segment> &Segments, std::string const &Spillfiles = {}, earlier_cache const *Earlier = nullptr, std::vector<std::size_t> const &Cuts = {});
// gives the shared segments split_tape() found to hold an include whole the key of the include noted at the place it opened, by that
// place on the tape recorded whole
void name_includes(std::vector<segment> &Segments, std::map<std::size_t, std::uint64_t> const &Keys);

// the name of an include of the scenario file, for its segment to be taken over by a load of another version of the scenario file:
// the file and the parameters of the directive, the transformations in force at it, and the settings in force at it which decide the
// tokens of its files (settings_hash()), with whether the binary terrain stands in for the geometry there (Binaryterrain)
std::uint64_t include_key(std::string_view File, std::vector<std::string> const &Parameters, context const &Context, std::uint64_t Settings, bool Binaryterrain);

// a run of statements of the table taken over from a shared segment of another cache rather than recorded: where in the table it is,
// the segment it comes from, among those given to split_reused(), and its first statement in the table of that cache
struct reused_run {
	std::size_t first{0};
	std::size_t count{0};
	std::size_t segment{0};
	std::size_t source{0};
};
// split_tape() for a tape recorded with runs of statements taken over from the shared segments of another cache, which aren't on the
// tape: splits the statements recorded and puts the segments taken over (moved from Reused) in between, in the order of the table,
// each statement on its segment. no statement is left out, so the repeated events (statement_table::repeated_events) keep their
// statements: one of the shapes of the cache (statement::cachedShapes) is refused. Source: the table of the cache the runs come from.
// returns the empty string on success, the reason of the failure otherwise
std::string split_reused(tape_source const &Tape, std::vector<reused_run> const &Runs, std::vector<segment> &Reused, statement_table const &Source, statement_table &Table, std::vector<segment> &Segments, std::string const &Spillfiles = {});
// the file the tape of the cache is recorded into as it's recorded (parser_tape::writer::spill), next to the cache: a name of its own,
// as two games may record the same scenery at once. the Spillfiles of split_tape() are this name with ".segment" after it
std::string TapeFileName(std::string const &Cachefile);
// removes the files of the tapes of the cache (TapeFileName()) and of their segments (split_tape()) left next to it by a load the game
// ended during. on Windows a file another game is still writing is open, and stays
void RemoveStaleTapeFiles(std::string const &Cachefile);
// opens a new file for the tape of the cache (TapeFileName()), after removing the stale ones (RemoveStaleTapeFiles()). returns its
// name, or an empty path when it can't be written: then the folder of the cache can't be written, and the cache neither
std::filesystem::path OpenTapeFile(std::string const &Cachefile, std::ofstream &Output);
// the file of a shared segment, in the folder of the sceneries
std::string segment_file_name(std::string const &Sceneryfolder, std::uint64_t Hash);

// what decides the tokens a scenery gives besides its files, so a part of the source hash: the traction loaded or not, the binary
// terrain file standing in for the terrain includes or not, the text put ahead of the scenery and the trainsets put in place of
// those of the scenario
struct load_settings {
	bool load_traction{true};
	bool binary_terrain{false};
	// file.binary.terrain: whether the terrain files of a terrain directive load from their binary files, which decides what the
	// directive gives the parser
	bool file_binary_terrain{false};
	// world.planet: the scenery is placed on a planet, which puts its nodes, and so the regions of its statements, elsewhere
	bool planet{false};
	// and where on the planet (world_geometry::PlacementKey(), the body, the anchor and the //$g line of the scenery): empty on the plane
	std::string planetPlacement;
	// world.terrain: the shapes are left off the tape, as the cache of the shapes of the scenario holds them
	bool terrain{false};
	// the setting which leaves out the fixed trackbeds of the switches (CreateSwitchTrackbeds): with world.terrain the shapes it leaves
	// in are in the cache of the shapes, so it decides what that cache holds
	bool switchTrackbeds{false};
	// world.terrain.heights: with world.terrain the height layer is made only while the tape is recorded, and its sources (the
	// heightmap packs) are among the files of the tape, so turning it on records the tape anew
	bool terrain_heights{false};
	// with world.terrain: an included .sbt file gave the geometry of the scenery as it does without the key, so the shapes were read
	// as without it and no cache of the shapes goes with the tape. known only once the load meets the file, so it's set for the cache
	// written at the end, and the next load tries it where the cache doesn't read with the settings of world.terrain alone
	bool includedSbt{false};
	// treegenx.classic: the classic trees of tree.inc and the like are read as trees of TreeGenX (world/trees/treeclassic.h)
	bool classicTrees{false};
	// test.noassets: the geometry a test run without the assets passes over (the shapes, the lines, the 3d terrain, the decoration) is
	// on the tape only by its end mark, so a load with the assets can't replay the tape: the cache has a name of its own (file_name())
	bool noAssets{false};
	std::string prepend;
	std::string trainset_overrides;
};
// the hash of the settings which decide the tokens of the files the scenario file includes: all but the text put ahead of the scenario
// and the trainsets put in place of its own, which concern only the scenario file
std::uint64_t settings_hash(load_settings const &Settings);

// the cache of the scenario file: its name without the extension, in the folder of the sceneries, with .logic.eu07 after it. the $
// marks Rainsted puts ahead stay, as a scenario written with them holds other trainsets and another time than the one without.
// Chosentrainsets: the trainsets chosen in the launcher stand in for those of the scenario (load_settings::trainset_overrides); the
// cache is then .trainsets.logic.eu07, one file for any such choice, so that a choice doesn't write over the cache of the scenario
// as it comes. Noassets: the cache of a test run without the assets (load_settings::noAssets), .noassets.logic.eu07
std::string file_name(std::string const &Sceneryfolder, std::string const &Scenariofile, bool Chosentrainsets = false, bool Noassets = false);
// the cache of the scenario file loaded with the settings: with the trainsets chosen in the launcher if the settings hold any, and of a
// test run without the assets if the settings say so
std::string file_name(std::string const &Sceneryfolder, std::string const &Scenariofile, load_settings const &Settings);

// FNV-1a, 64 bits
std::uint64_t fnv1a(std::string_view Bytes, std::uint64_t Hash = 0xCBF2'9CE4'8422'2325ULL);
// the hash with a number added, its bytes little-endian
std::uint64_t mix(std::uint64_t Hash, std::uint64_t Value);
// a hash of the bytes quick enough for the gigabytes of the tape of a large scenery, 8 of them at a time. each step is a bijection
// of the hash for a given word, so two spans which differ in one word never meet
std::uint64_t quick_hash(std::string_view Bytes, std::uint64_t Hash);
// the hash with a state of the tape added, every field of it
std::uint64_t mix_state(std::uint64_t Hash, parser_tape::state const &State);
// the names of the files of a tape, which its tokens are given by their indices
std::uint64_t files_hash(std::vector<std::string> const &Files);
// the hash of the engine's layout of the cache: the version of the build, as the way the loader reads its tokens may change with it
std::uint64_t engine_hash(std::string_view Version);

// FNV-1a of the bytes with each "\r\n" as "\n" (as world_source::LfLineEnds() has them): the hash of a file a stamp holds, so that a
// checkout with the other line ends (the scenery files of the SVN are svn:eol-style native) has the same
std::uint64_t text_hash(std::string_view Bytes);

// the stamp of a file the parser read: its size, the time of its last change and the hash of its text (text_hash()); all ones in each
// for a file that isn't there, all zeros for a name left empty, that of a text the program made. a file is as stamped when its size
// is the same and its time too, or, the time being another, its text hashes the same: an install by Steam or GOG, or a copy, doesn't
// keep the times of the files, so a cache shipped in a release package is checked by the text of its files. a stamp made before
// 21.12.2026 holds the hash of the bytes (fnv1a()), which is taken too
struct file_stamp {
	std::uint64_t size{0};
	std::uint64_t time{0};
	std::uint64_t content{0};

	friend bool operator==(file_stamp const &, file_stamp const &) = default;
};
inline constexpr std::uint32_t stamps_tag{world_cache::four_cc('S', 'T', 'M', 'P')};
// the stamps of the files, in their order; each file is read whole
std::vector<file_stamp> stamp_files(std::vector<std::string> const &Files);
// whether the stamp is that of the bytes: of their size, and of their text or, made before 21.12.2026, of the bytes themselves
bool stamp_of(file_stamp const &Stamp, std::string_view Bytes);
// whether the file is as stamped: the size and the time of the stamp make it the same; otherwise it's read and hashed, unless the
// memo of the stamps has the hashes of its bytes at this size and time. its text the same is enough at any size (the line ends of
// another checkout), the bytes the same at the size of the stamp
bool stamp_current(std::string const &Name, file_stamp const &Stamp);
// the memo of the stamps, a file of the player's own (user_cache_path): the size, the time and the hashes of the bytes of each file
// stamp_current() had to hash, by its full name, so that the next check of a cache installed with other times than its stamps (by
// Steam, GOG or an update) takes the hash from it rather than reading the file again. read when a check first needs it, written by
// sources_current() when a check added to it. one that isn't there or doesn't read whole is as empty; an empty name (the default)
// keeps no memo
void use_stamp_memo(std::filesystem::path File);
// the hash of the sources: each file the parser read (its name, and the size and the hash of the bytes of its stamp; the time not,
// which a copy doesn't keep) and the settings. names left empty are skipped
std::uint64_t source_hash(std::vector<std::string> const &Files, std::vector<file_stamp> const &Stamps, load_settings const &Settings);
// whether the files and the settings are those of the source hash: the stamps make the hash with the settings, and each file is as
// its stamp says. returns the empty string if so, the reason why not otherwise. AbsentStamped: a file that isn't there counts as
// stamped, as the cache is its only source (world.binary.standalone, docs/world-format-eu07.md, section 10, E3 (a)); a file that is
// there is checked all the same
std::string sources_current(std::vector<std::string> const &Files, std::vector<file_stamp> const &Stamps, load_settings const &Settings, std::uint64_t Source, bool AbsentStamped = false);

// writes the cache of the tape (its bytes, and the names of the files it was recorded from), through a temporary file. returns the
// empty string on success, the reason of the failure otherwise
std::string write(std::string const &Filename, std::string const &Tape, std::vector<std::string> const &Files, std::uint64_t Engine, load_settings const &Settings, statement_table const &Statements = {});
// reads the bytes of the tape of the cache, if the cache is there and current: of this engine, whole, and made from the files and
// settings as they are now. returns the empty string when the tape can be replayed, the reason why not otherwise
std::string read(std::string const &Filename, std::uint64_t Engine, load_settings const &Settings, std::string &Tape);
// as above, with the statement table of the cache and the names of the files of the tape, both empty when the cache has no table
std::string read(std::string const &Filename, std::uint64_t Engine, load_settings const &Settings, std::string &Tape, statement_table &Statements, std::vector<std::string> &Files);
// writes the split cache of a scenario: its segments (the shared ones into their files, unless those are there already; the tape
// of each from memory or from its file, segment::file), the names of the files of the whole tape and the statement table. returns the empty string on success, the reason of the failure otherwise
std::string write_split(std::string const &Filename, std::string const &Sceneryfolder, std::vector<segment> const &Segments, std::vector<std::string> const &Files, std::uint64_t Engine, load_settings const &Settings, statement_table const &Statements);
// the names of the files of a tape, with the stamps of them
struct stamped_files {
	std::vector<std::string> const &files;
	std::vector<file_stamp> const &stamps;
};
// as above, with the stamps of the files given rather than made by reading the files: for the patch of the cache after an edit
// (world/worldlogicpatch.h), which knows them
std::string write_split(std::string const &Filename, std::string const &Sceneryfolder, std::vector<segment> const &Segments, stamped_files const &Files, std::uint64_t Engine, load_settings const &Settings, statement_table const &Statements);
// the hash of the bytes of a shared segment, its name; never 0, which stands for a segment of the scenario
std::uint64_t segment_hash(std::string_view Tape);

// the blocks of a split cache as they are, for the patch of the cache after an edit (world/worldlogicpatch.h): of this build and read
// whole, but not checked against the files
struct split_blocks {
	// a segment of the list: its hash (0 for one of the scenario, whose tape is among the inline tapes), the size of its tape, its key,
	// the include it holds whole (segment::include) and the indices of its files among those of the whole tape
	struct listed {
		std::uint64_t shared{0};
		std::uint64_t size{0};
		std::uint64_t key{0};
		std::uint64_t include{0};
		std::vector<std::uint32_t> files;
	};
	std::uint64_t source{0};
	std::vector<std::string> files;
	std::vector<file_stamp> stamps;
	std::vector<listed> segments;
	// the tapes of the segments of the scenario, one after another
	std::string inline_tapes;
	statement_table statements;
};
// returns the empty string when the blocks were read, the reason why not otherwise
std::string read_split_blocks(std::string const &Filename, std::uint64_t Engine, split_blocks &Blocks);
// reads the tape of the shared segment of the hash from its file, of this build and checked against the hash and the size
std::string read_shared_segment(std::string const &Sceneryfolder, std::uint64_t Engine, std::uint64_t Shared, std::uint64_t Size, std::string &Tape);
// with world.regions, once a load by regions started: whether each of the segments holds one of the statements of the indices, those a
// region loaded later can still replay
std::vector<bool> SegmentsInUse(statement_table const &table, std::size_t segments, std::vector<std::size_t> const &statements);
// the statements a load by regions can still replay once it started, cut out of its table: each with its index in the whole table and
// where it ends on the tape of its segment, sorted by the index, and the contexts they refer to, renumbered
struct KeptStatements {
	std::vector<std::size_t> indices;
	std::vector<statement> statements;
	std::vector<std::uint64_t> ends;
	std::vector<context> contexts;

	// the place of the statement of the index among those kept; npos for one which isn't
	std::size_t Find(std::size_t index) const;
};
// the statements of the indices (each once, any order; those past the table left out). a statement ends where the next one of the whole
// table on its segment begins, or ahead of the end mark of the tape of the segment (sizes: the bytes of the tape of each segment)
KeptStatements KeepStatements(statement_table const &table, std::vector<std::size_t> indices, std::vector<std::size_t> const &sizes);
// what KeepSegments() did with the tapes, in bytes: those let go of, those moved out of memory into temporary files, and those which
// stayed in memory, as their file couldn't be written
struct KeptSegments {
	std::size_t dropped{0};
	std::size_t mapped{0};
	std::size_t held{0};
};
// keeps the tapes of the segments in use only: the others go, and those held in memory go into temporary files named after the file
// given as TapeFileName() names them, so that the next recording of the cache removes those a crash left (RemoveStaleTapeFiles()),
// and are mapped from there (segment::mapped), as a large shared segment is read: the system can drop their pages again. the bytes
// the replay reads stay the same; a tape whose file can't be written or mapped stays in memory, and the file goes
KeptSegments KeepSegments(std::vector<segment> &segments, std::vector<bool> const &used, std::string const &filename);
// a statement to be replayed: its entry, where it ends on the tape of its segment, and the transformations it was read with
struct StatementToReplay {
	statement const *item{nullptr};
	std::size_t end{0};
	context const *transformations{nullptr};
};
// the statement of the index: from the statements kept for a load by regions once there are any (KeepStatements()), from the table
// otherwise; nothing for an index neither holds
std::optional<StatementToReplay> ToReplay(statement_table const &table, KeptStatements const &kept, std::vector<segment> const &segments, std::size_t index);
// reads the split cache of a scenario, if the files of all its shared segments are there and current. the tapes of the shared segments
// stay in their files (segment::stored), each checked by its header and the CRC of its blocks, until ReadSegment() reads it; the names
// of the files of their tapes come from the cache. returns the empty string when the statements can be replayed, the reason why not
// otherwise. AbsentStamped: as for sources_current()
std::string read_split(std::string const &Filename, std::string const &Sceneryfolder, std::uint64_t Engine, load_settings const &Settings, std::vector<segment> &Segments, statement_table &Statements,
                       bool AbsentStamped = false);
// reads the tape of a shared segment read_split() left in its file (segment::stored), checked against its name and size. a tape larger
// than mapped_segment_minimum, or any with Mapped, is unpacked into a temporary file next to its own and mapped (segment::mapped).
// nothing for a segment whose tape is there. returns the empty string when the tape is there, the reason why not otherwise
std::string ReadSegment(segment &part, std::uint64_t engine, bool mapped);
// lets go of the tape of a shared segment, which stays in its file for ReadSegment() to read again; nothing for a segment of the
// scenario, whose tape is in the cache of the scenario
void LetGoOfSegment(segment &part);

// the includes of a split cache which a load of another version of its scenario file takes over: its segments (the tapes only of the
// shared ones which hold an include whole, segment::include, mapped), the statements of its table (their places on the tapes of the
// segments), the names of the files of its whole tape, and the segment of each include by its key
struct reusable_cache {
	std::vector<segment> segments;
	statement_table statements;
	std::vector<std::string> files;
	std::map<std::uint64_t, std::size_t> includes;
	// the first statement of each segment in the table, and how many it has
	std::vector<std::size_t> first;
	std::vector<std::size_t> count;
};
// reads what of the split cache a load of another version of its scenario file can take over, if it's of this engine and every file
// it was recorded from but its scenario file (the first) is as it was then, and the settings which decide the tokens of the includes
// (settings_hash()) are those of then. returns the empty string when an include can be taken over, the reason why none can otherwise
std::string read_reusable(std::string const &Filename, std::string const &Sceneryfolder, std::uint64_t Engine, load_settings const &Settings, reusable_cache &Cache);

} // namespace world_logic_cache
