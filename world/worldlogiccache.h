/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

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
// the tape goes into package blocks of this size at most
inline constexpr std::size_t tape_part_size{64u * 1024u * 1024u};

// what decides the tokens a scenery gives besides its files, so a part of the source hash: the traction loaded or not, the binary
// terrain file standing in for the terrain includes or not, the text put ahead of the scenery and the trainsets put in place of
// those of the scenario
struct load_settings {
	bool load_traction{true};
	bool binary_terrain{false};
	// file.binary.terrain: whether the terrain files of a terrain directive load from their binary files, which decides what the
	// directive gives the parser
	bool file_binary_terrain{false};
	std::string prepend;
	std::string trainset_overrides;
};

// the cache of the scenario file: its name without the extension (and without the $ marks Rainsted puts ahead), in the folder of
// the sceneries, with .logic.eu07 after it
std::string file_name(std::string const &Sceneryfolder, std::string const &Scenariofile);

// FNV-1a, 64 bits
std::uint64_t fnv1a(std::string_view Bytes, std::uint64_t Hash = 0xCBF2'9CE4'8422'2325ull);
// the hash of the engine's layout of the cache: the version of the build, as the way the loader reads its tokens may change with it
std::uint64_t engine_hash(std::string_view Version);
// the hash of the sources: each file the parser read (its name, size and time of the last change; a file that isn't there counts as
// such) and the settings. names left empty, those of the texts the program made, are skipped
std::uint64_t source_hash(std::vector<std::string> const &Files, load_settings const &Settings);

// writes the cache of the tape (its bytes, and the names of the files it was recorded from), through a temporary file. returns the
// empty string on success, the reason of the failure otherwise
std::string write(std::string const &Filename, std::string const &Tape, std::vector<std::string> const &Files, std::uint64_t Engine, load_settings const &Settings);
// reads the bytes of the tape of the cache, if the cache is there and current: of this engine, whole, and made from the files and
// settings as they are now. returns the empty string when the tape can be replayed, the reason why not otherwise
std::string read(std::string const &Filename, std::uint64_t Engine, load_settings const &Settings, std::string &Tape);

} // namespace world_logic_cache
