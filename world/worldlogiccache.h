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
#include <string>
#include <string_view>
#include <vector>

#include "utilities/parsertape.h"
#include "world/worldcache.h"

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

	friend bool operator==(region_binding const &, region_binding const &) = default;
	friend auto operator<=>(region_binding const &, region_binding const &) = default;
};

// the statements and the contexts they refer to, and the regions bound by repeated names, sorted and each pair once
struct statement_table {
	std::vector<statement> statements;
	std::vector<context> contexts;
	std::vector<region_binding> bindings;

	friend bool operator==(statement_table const &, statement_table const &) = default;
	// the index of the context, added when it differs from the last one
	std::uint32_t context_index(context const &Context);
};
// the region of a statement that put its first node or shape at the point, in metres of the scenery
std::uint64_t statement_region(double X, double Z);
// notes that the two regions hold objects of the same name. nothing for one region, or for a statement of the whole package (0)
void bind_regions(statement_table &Table, std::uint64_t First, std::uint64_t Second);
// adds the item to its table. when its name is taken and Recording is given, the regions of the earlier item of the name and of
// this one are noted as bound. returns: false if the name was taken. the table has find(name) and insert(item), the items name()
// and location()
template <typename Table_, typename Item_>
bool insert_binding(Table_ &Table, Item_ *Item, statement_table *Recording) {
	Item_ const *earlier{Recording != nullptr ? Table.find(Item->name()) : nullptr};
	if (true == Table.insert(Item))
		return true;
	if (earlier != nullptr && earlier != Item)
		bind_regions(*Recording, statement_region(earlier->location().x, earlier->location().z), statement_region(Item->location().x, Item->location().z));
	return false;
}
// the regions the bindings join, in groups which have to load together: each group sorted, the groups by their first region
std::vector<std::vector<std::uint64_t>> bound_regions(statement_table const &Table);
// the table as bytes: the contexts with the bits of their numbers, then the statements, the offsets as differences, then the
// bindings, in variable-length integers. a cache of another build is never read (the engine hash), so its layout needs no reading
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
	// the names of the files of the tape, in the order of their indices (parser_tape::check gives them)
	std::vector<std::string> files;
	// the hash of the bytes of a shared segment, 0 for one of the scenario
	std::uint64_t shared{0};
};
// a run of statements of the included files smaller than this stays in the cache of the scenario, rather than a file of its own
inline constexpr std::size_t shared_segment_minimum{64u * 1024u};
// splits the tape recorded whole into its segments, and moves the statements of the table to them: their segment, their offset
// and their start state on its tape. returns the empty string on success, the reason of the failure otherwise
// Includes: the places the outermost parser opened its includes at (parser_tape::writer::includes()), where a run of the included
// files ends and another begins, though no statement of the scenario file stands between them
std::string split_tape(std::string_view Tape, std::vector<std::string> const &Files, std::vector<std::size_t> const &Includes, statement_table &Table, std::vector<segment> &Segments);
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
	std::string prepend;
	std::string trainset_overrides;
};

// the cache of the scenario file: its name without the extension, in the folder of the sceneries, with .logic.eu07 after it. the $
// marks Rainsted puts ahead stay, as a scenario written with them holds other trainsets and another time than the one without
std::string file_name(std::string const &Sceneryfolder, std::string const &Scenariofile);

// FNV-1a, 64 bits
std::uint64_t fnv1a(std::string_view Bytes, std::uint64_t Hash = 0xCBF2'9CE4'8422'2325ull);
// the hash of the engine's layout of the cache: the version of the build, as the way the loader reads its tokens may change with it
std::uint64_t engine_hash(std::string_view Version);

// the stamp of a file the parser read: its size, the time of its last change and the hash of its bytes (FNV-1a); all ones in each
// for a file that isn't there, all zeros for a name left empty, that of a text the program made. a file is as stamped when its size
// is the same and its time too, or, the time being another, its bytes hash the same: an install by Steam or GOG, or a copy, doesn't
// keep the times of the files, so a cache shipped in a release package is checked by the bytes of its files
struct file_stamp {
	std::uint64_t size{0};
	std::uint64_t time{0};
	std::uint64_t content{0};

	friend bool operator==(file_stamp const &, file_stamp const &) = default;
};
inline constexpr std::uint32_t stamps_tag{world_cache::four_cc('S', 'T', 'M', 'P')};
// the stamps of the files, in their order; each file is read whole
std::vector<file_stamp> stamp_files(std::vector<std::string> const &Files);
// whether the file is as stamped: a size of its own makes it changed without reading it, as the time of the stamp makes it the same;
// with another time it's read and hashed
bool stamp_current(std::string const &Name, file_stamp const &Stamp);
// the hash of the sources: each file the parser read (its name, and the size and the hash of the bytes of its stamp; the time not,
// which a copy doesn't keep) and the settings. names left empty are skipped
std::uint64_t source_hash(std::vector<std::string> const &Files, std::vector<file_stamp> const &Stamps, load_settings const &Settings);
// whether the files and the settings are those of the source hash: the stamps make the hash with the settings, and each file is as
// its stamp says. returns the empty string if so, the reason why not otherwise
std::string sources_current(std::vector<std::string> const &Files, std::vector<file_stamp> const &Stamps, load_settings const &Settings, std::uint64_t Source);

// writes the cache of the tape (its bytes, and the names of the files it was recorded from), through a temporary file. returns the
// empty string on success, the reason of the failure otherwise
std::string write(std::string const &Filename, std::string const &Tape, std::vector<std::string> const &Files, std::uint64_t Engine, load_settings const &Settings, statement_table const &Statements = {});
// reads the bytes of the tape of the cache, if the cache is there and current: of this engine, whole, and made from the files and
// settings as they are now. returns the empty string when the tape can be replayed, the reason why not otherwise
std::string read(std::string const &Filename, std::uint64_t Engine, load_settings const &Settings, std::string &Tape);
// as above, with the statement table of the cache and the names of the files of the tape, both empty when the cache has no table
std::string read(std::string const &Filename, std::uint64_t Engine, load_settings const &Settings, std::string &Tape, statement_table &Statements, std::vector<std::string> &Files);
// writes the split cache of a scenario: its segments (the shared ones into their files, unless those are there already), the names
// of the files of the whole tape and the statement table. returns the empty string on success, the reason of the failure otherwise
std::string write_split(std::string const &Filename, std::string const &Sceneryfolder, std::vector<segment> const &Segments, std::vector<std::string> const &Files, std::uint64_t Engine, load_settings const &Settings, statement_table const &Statements);
// reads the split cache of a scenario with the files of its shared segments, if all are there and current. returns the empty string
// when the statements can be replayed, the reason why not otherwise
std::string read_split(std::string const &Filename, std::string const &Sceneryfolder, std::uint64_t Engine, load_settings const &Settings, std::vector<segment> &Segments, statement_table &Statements);

} // namespace world_logic_cache
