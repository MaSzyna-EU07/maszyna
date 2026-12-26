/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

// the cache of the shapes (<scenario>.shapes.eu07, scene/shapeblocks.h) and the height layer (<scenario>.heights.eu07,
// scene/heightlayer.h) shared by the scenarios which make the same bytes of them, as the scenarios of one map do
// (docs/world-format-eu07.md, section 10, "Shared caches of the shapes and the heights"). the whole file is kept once, in the folder
// shapes next to the files of the scenarios, named by the hash of its bytes (its key, which it holds as its source hash). the file of a
// scenario is an index of it: the header of the shared file with the source hash of the logic cache of the scenario, and a package
// block with the key. a load takes the shared file through the index, which is re-stamped after an editor save as the whole file was
// (scene/cachestamp.h), while the shared file, stamped with its key, never is

#include "utilities/functionref.h"
#include "world/worldcache.h"

#include <chrono>
#include <cstdint>
#include <filesystem>
#include <iosfwd>
#include <string>
#include <string_view>

namespace scene::shared_cache {

// the package block of an index: the key of the shared file, a little-endian uint64
inline constexpr std::uint32_t sharedTag { world_cache::four_cc( 'S', 'H', 'R', 'D' ) };
// the folder of the shared files, next to the files of the scenarios
inline constexpr std::string_view sharedFolder { "shapes" };
// a temporary file of the folder older than this is what a write cut short left, and goes. a shared file younger than this, which no
// index names, may be one another game has just put in place after its index, written after the indexes were listed, so it stays
inline constexpr std::chrono::hours staleAge { 1 };

// the shared file of the key for the file of a scenario: in the folder of the shared files next to it, the key in 16 hexadecimal digits
// and the last two extensions of the file of the scenario (.shapes.eu07 or .heights.eu07)
std::string SharedName( std::string const &file, std::uint64_t key );

// the file which holds the cache of the scenario, and the source hash it's checked by
struct Content {
    std::string file;
    std::uint64_t source { 0 };
};
// the file to read for the file of a scenario of the engine and the source: the shared file and its key when the file is an index of
// that engine and source, the file itself and the source otherwise (a whole file, as written before the caches were shared or by
// gfx.geometry.compact.cache, a stale index, or none), whose read then tells why it isn't current
Content Resolve( std::string const &file, std::uint64_t engine, std::uint64_t source );

// writes the whole cache with its source hash 0 into the stream; throws on a failure
using Writer = function_ref<void( std::ostream & )>;
// writes the cache of a scenario shared: the whole file (writer) into a temporary file of a name of its own in the folder of the shared
// files, its key (the hash of its bytes) put in as its source hash; then the index of the key with the source hash in place of the file
// of the scenario, and the temporary file renamed to the shared one (SharedName()). the same key stands for the same
// bytes, so a shared file another game put in place first, or holds open, is kept. last, the shared files no index of the folder names
// go (RemoveUnlisted()). returns: the empty string on success, the reason of the failure otherwise; shared: the shared file
std::string Write( std::string const &file, std::uint64_t source, Writer writer, std::string &shared );

// removes the shared files of the folder of the shared files in the folder which no index in the folder or below it names, of any
// build, and the temporary files, both once older than staleAge. a folder that can't be read through keeps them all
void RemoveUnlisted( std::filesystem::path const &folder );

} // namespace scene::shared_cache
