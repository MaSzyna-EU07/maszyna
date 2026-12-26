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
#include <iosfwd>
#include <optional>
#include <span>
#include <stdexcept>
#include <string>
#include <vector>

#include "world/worldgeometry.h"
#include "world/worldtiles.h"
#include "utilities/functionref.h"

// the cache file of the new world format (docs/world-format-eu07.md, section 7): one file per package and layer, so that a layer
// streams and rebuilds on its own. a header, a table of sections, the name table, the directory of tiles and the tile blocks. the
// cache is generated and can be thrown away: a different major version, engine hash or source hash means it is built again from the
// source. everything is little-endian and read field by field, never mapped as a struct
namespace world_cache {

constexpr std::uint32_t four_cc(char const A, char const B, char const C, char const D) {
	return static_cast<std::uint32_t>(static_cast<unsigned char>(A)) | static_cast<std::uint32_t>(static_cast<unsigned char>(B)) << 8 |
	       static_cast<std::uint32_t>(static_cast<unsigned char>(C)) << 16 | static_cast<std::uint32_t>(static_cast<unsigned char>(D)) << 24;
}

// as EU07_FILEHEADER of .sbt and .btf, then the type of the file
inline constexpr std::uint32_t file_magic{four_cc('E', 'U', '0', '7')};
inline constexpr std::uint32_t file_type{four_cc('E', 'W', 'P', '1')};
// a minor version adds sections, tags and fields an older reader skips; a major one is read by no older reader
inline constexpr std::uint16_t version_major{1};
inline constexpr std::uint16_t version_minor{0};

// the blocks start at multiples of 4 KB, and are packed with zstd in frames of about 64 KB, so that a large one can be unpacked in
// parallel
inline constexpr std::size_t block_alignment{4096};
inline constexpr std::size_t frame_size{64 * 1024};
// a directory entry: 38 bytes of fields and 2 of padding
inline constexpr std::size_t directory_entry_size{40};
// the most a block may unpack to; a larger size in the directory is a broken file, not a reason to allocate it
inline constexpr std::uint32_t block_size_limit{256u * 1024u * 1024u};

// the layers of a world (section 9)
enum class layer_kind : std::uint8_t {
	terrain_heights = 0,
	terrain_surface = 1,
	surroundings = 2,
	infrastructure = 3,
	ambient = 4,
	coarse_network = 5,
	logic = 6,
};

struct file_header {
	std::uint16_t major{version_major};
	std::uint16_t minor{version_minor};
	std::uint32_t flags{0};
	world_geometry::body body;
	// the id of the package in the name table, and the layer
	std::uint32_t package{0};
	layer_kind layer{layer_kind::surroundings};
	// the level of the layer's tiles, and the number of its levels of detail
	std::uint8_t tile_level{world_geometry::surroundings_tile_level};
	std::uint8_t lod_count{1};
	// the version of the engine's cache layout, and the hash of the package's sources
	std::uint64_t engine_hash{0};
	std::uint64_t source_hash{0};

	friend bool operator==(file_header const &, file_header const &) = default;
};

// where the source hash lies in the file: after the magic, the type, the versions, the flags, the body (17 bytes), the package,
// the layer, the tile level, the count of levels of detail and the engine hash. a little-endian uint64 no CRC covers
inline constexpr std::size_t source_hash_offset{48};

// a tagged chunk of a tile block, as in the .tch packs: a reader skips a tag it doesn't know
struct chunk {
	std::uint32_t tag{0};
	std::uint32_t flags{0};
	std::vector<std::byte> data;

	friend bool operator==(chunk const &, chunk const &) = default;
};

namespace entry_flags {
// the tile has nothing in this level of detail: no block is stored
inline constexpr std::uint8_t empty{1};
} // namespace entry_flags

// a tile in one level of detail, as the writer takes it
struct tile_block {
	world_geometry::tile_id tile;
	std::uint8_t lod{0};
	std::uint8_t flags{0};
	// metres in the tile's frame, for culling the tile before it loads
	float y_min{0.0f};
	float y_max{0.0f};
	std::vector<chunk> chunks;
};

// a tile in one level of detail, as the directory holds it
struct directory_entry {
	world_geometry::tile_id tile;
	std::uint8_t lod{0};
	std::uint8_t flags{0};
	std::uint64_t offset{0};
	std::uint32_t stored_size{0};
	std::uint32_t raw_size{0};
	float y_min{0.0f};
	float y_max{0.0f};
	std::uint32_t crc{0};

	friend bool operator==(directory_entry const &, directory_entry const &) = default;
};

// a block of the whole package rather than of a tile, read when the package loads (the coarse track network, or the tape of the
// logic until the logic is split into regions): a tag, and the data
struct package_block {
	std::uint32_t tag{0};
	std::vector<std::byte> data;
	// bytes kept elsewhere which the block stands for when its data is empty: a part of a tape of gigabytes, packed where it lies
	// rather than copied. they have to outlive the writing of the file
	std::span<std::byte const> view;

	// the bytes of the block
	std::span<std::byte const> bytes() const { return data.empty() ? view : std::span<std::byte const>{data}; }
};

// a package block as the file holds it; the blocks of one tag follow each other in the order they were given
struct package_entry {
	std::uint32_t tag{0};
	std::uint64_t offset{0};
	std::uint32_t stored_size{0};
	std::uint32_t raw_size{0};
	std::uint32_t crc{0};

	friend bool operator==(package_entry const &, package_entry const &) = default;
};

// what a cache file holds, for the writer
struct file_contents {
	file_header header;
	std::vector<std::string> names;
	std::vector<tile_block> tiles;
	std::vector<package_block> package;
};

// the zstd level of the blocks; fixed, so that the same contents give the same bytes
inline constexpr int compression_level{6};

// the reason write() gave for a file it failed to write, thrown by the writers which tell a failure by an exception
struct write_failure : std::runtime_error
{
	using std::runtime_error::runtime_error;
};

// writes the file: the tiles sorted by tile and level of detail, each stored once. returns the empty string on success, the reason
// of the failure otherwise (a tile repeated or not valid, a level of detail beyond the header's count, a chunk too large)
std::string write(std::ostream &Output, file_contents const &Contents);

// a tile block packed for the file, its directory entry without the offset: for a writer that makes many tiles and holds them only
// packed
struct PackedTile {
	directory_entry entry;
	std::vector<std::byte> bytes;
};
// packs the tile for a file of the count of levels of detail. returns the empty string on success, the reason of the failure
// otherwise, as write() above
std::string PackTile(tile_block const &Tile, std::uint8_t LodCount, PackedTile &Packed);
// writes the file as write() above, with its tiles packed ahead (PackTile()); the tiles of the contents aren't read
std::string write(std::ostream &Output, file_contents const &Contents, std::vector<PackedTile> Tiles);
// packs the tile Index of a file in the order of the file, for write() below. returns the empty string on success, the reason of the
// failure otherwise
using tile_packer = function_ref<std::string(std::size_t Index, PackedTile &Packed)>;
// writes the file as write() above, of Count tiles packed by Pack one at a time as they are written, in the order of the file (by
// tile and level of detail, each once), each let go of once written: a writer of many tiles holds only one of them packed. the tiles
// of the contents aren't read. returns the empty string on success, the reason of the failure otherwise (that of Pack, or a tile out
// of the order of the file)
std::string write(std::ostream &Output, file_contents const &Contents, std::size_t Count, tile_packer Pack);

// the threads the packing of the blocks runs now besides the threads which asked for it, of all the blocks being packed at once: a
// block of many frames is packed in slices on threads of their own, and those of all the blocks share worker_pool::capacity() - 1
std::size_t PackThreads();

// the CRC-32 (IEEE 802.3, as zlib computes it) of the bytes
std::uint32_t crc32(std::span<std::byte const> Data);

// reads the header, the name table and the directory, and checks how the file is laid out; the blocks are read one by one later
class reader {
public:
	// returns the empty string when the file can be used, the reason why not otherwise
	std::string open(std::istream &Input);

	file_header const &header() const { return m_header; }
	std::vector<std::string> const &names() const { return m_names; }
	std::vector<directory_entry> const &directory() const { return m_directory; }
	std::vector<package_entry> const &package() const { return m_package; }
	// whether the cache was made by this layout of the engine from these sources; when not, it is built again
	bool current(std::uint64_t Engine, std::uint64_t Source) const {
		return m_header.engine_hash == Engine && m_header.source_hash == Source;
	}
	// the entry of the tile in the level of detail, found by a binary search
	std::optional<directory_entry> find(world_geometry::tile_id Tile, std::uint8_t Lod) const;
	// reads the block of the entry, checks its CRC, unpacks it and splits it into chunks. returns the empty string on success, the
	// reason of the failure otherwise. an empty entry gives no chunks
	std::string read_block(std::istream &Input, directory_entry const &Entry, std::vector<chunk> &Chunks) const;
	// reads a package block, checks its CRC and unpacks it. returns the empty string on success, the reason of the failure otherwise
	std::string read_package_block(std::istream &Input, package_entry const &Entry, std::vector<std::byte> &Data) const;
	// reads a package block and checks its CRC only, without unpacking it: whether the block is whole, at a fraction of the cost of
	// reading it. returns the empty string when it is, the reason why not otherwise
	std::string check_package_block(std::istream &Input, package_entry const &Entry) const;

private:
	file_header m_header;
	std::vector<std::string> m_names;
	std::vector<directory_entry> m_directory;
	std::vector<package_entry> m_package;
	std::uint64_t m_size{0};
};

} // namespace world_cache
