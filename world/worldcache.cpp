/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "world/worldcache.h"

#include <algorithm>
#include <array>
#include <atomic>
#include <exception>
#include <format>
#include <istream>
#include <limits>
#include <ostream>
#include <thread>
#include <tuple>
#include <vector>

#include "scene/sn_utils.h"
#include "utilities/workerpool.h"
#include "zstd.h"

namespace world_cache {

namespace {

// the sections of the file
enum class section_id : std::uint32_t {
	names = 1,
	directory = 2,
	blocks = 3,
	package = 4,
};

// the fixed part of the header, before the count of sections: magic, type, versions, flags, the body (17), package, layer, tile
// level, LOD count and the two hashes
constexpr std::size_t header_size{4 + 4 + 2 + 2 + 4 + 17 + 4 + 1 + 1 + 1 + 8 + 8};
static_assert(header_size == source_hash_offset + 8, "the source hash ends the fixed part of the header");
// a section: its id, offset and size
constexpr std::size_t section_entry_size{4 + 8 + 8};
constexpr std::uint32_t section_limit{64};
// a chunk: its tag, flags and size, then its data padded to 4 bytes
constexpr std::size_t chunk_header_size{4 + 4 + 4};
// a package entry: its tag, offset, the stored and the raw size, and the CRC
constexpr std::size_t package_entry_size{4 + 8 + 4 + 4 + 4};

constexpr std::array<std::uint32_t, 256> crc_table() {
	std::array<std::uint32_t, 256> table{};
	for (std::uint32_t n = 0; n < 256; ++n) {
		auto value{n};
		for (int bit = 0; bit < 8; ++bit)
			value = (value & 1u) != 0 ? 0xEDB8'8320u ^ (value >> 1) : value >> 1;
		table[n] = value;
	}
	return table;
}

constexpr auto crc_lookup{crc_table()};

void put_zeros(std::ostream &Output, std::size_t Count) {
	constexpr std::array<char, 256> zeros{};
	while (Count > 0) {
		auto const step{std::min(Count, zeros.size())};
		Output.write(zeros.data(), static_cast<std::streamsize>(step));
		Count -= step;
	}
}

std::uint64_t aligned(std::uint64_t const Offset) {
	return (Offset + block_alignment - 1) / block_alignment * block_alignment;
}

// the chunks of a block one after another, as the block unpacks to
std::vector<std::byte> raw_block(std::vector<chunk> const &Chunks) {
	std::vector<std::byte> raw;
	auto const put32{[&raw](std::uint32_t const Value) {
		for (int shift = 0; shift < 32; shift += 8)
			raw.push_back(static_cast<std::byte>((Value >> shift) & 0xFFu));
	}};
	for (auto const &piece : Chunks) {
		put32(piece.tag);
		put32(piece.flags);
		put32(static_cast<std::uint32_t>(piece.data.size()));
		raw.insert(raw.end(), piece.data.begin(), piece.data.end());
		while (raw.size() % 4 != 0)
			raw.push_back(std::byte{0});
	}
	return raw;
}

// the frames of the block from First up to Last packed with zstd, appended one after another as zstd reads them
bool pack_frames(std::span<std::byte const> const Raw, std::size_t const First, std::size_t const Last, std::vector<std::byte> &Packed) {
	std::vector<std::byte> frame;
	for (auto start{First * frame_size}; start < std::min(Last * frame_size, Raw.size()); start += frame_size) {
		auto const length{std::min(frame_size, Raw.size() - start)};
		frame.resize(ZSTD_compressBound(length));
		auto const size{ZSTD_compress(frame.data(), frame.size(), Raw.data() + start, length, compression_level)};
		if (ZSTD_isError(size))
			return false;
		Packed.insert(Packed.end(), frame.begin(), frame.begin() + static_cast<std::ptrdiff_t>(size));
	}
	return true;
}

// the threads the packs of all the blocks run now besides the threads which asked for them: a block can be packed in a job of the pool,
// several at once, so their slices share capacity() - 1 threads rather than each block starting as many
std::atomic<std::size_t> &packing_threads() {
	static std::atomic<std::size_t> count{0};
	return count;
}

// threads taken for the slices of a block from those the packs share (packing_threads()), as many as are left up to the count wanted,
// and given back when it goes
class ThreadShare {
public:
	explicit ThreadShare(std::size_t const Wanted) {
		auto &count{packing_threads()};
		auto const limit{worker_pool::capacity() - 1};
		auto held{count.load()};
		do {
			taken = std::min(Wanted, limit - std::min(limit, held));
		} while (taken != 0 && !count.compare_exchange_weak(held, held + taken));
	}
	~ThreadShare() {
		if (taken != 0)
			packing_threads() -= taken;
	}
	ThreadShare(ThreadShare const &) = delete;
	ThreadShare &operator=(ThreadShare const &) = delete;

	std::size_t Taken() const { return taken; }

private:
	std::size_t taken{0};
};

// the block packed with zstd, a frame per 64 KB, the frames one after another as zstd reads them. the frames are independent of one
// another, so those of a large block are packed in slices on threads of their own (a slice of 16 frames at least, on as many threads
// as the block is worth, up to those left of the capacity() - 1 which the packs of all the blocks share), into the same bytes.
// threads of their own rather than the pool's, as a block can be packed in a job of the pool, which can't start another one. an
// exception thrown on a thread (no memory for a frame) is passed on once all of them are done, as the packing on one thread passes it
bool pack(std::span<std::byte const> const Raw, std::vector<std::byte> &Packed) {
	constexpr std::size_t frames_per_thread{16};
	Packed.clear();
	auto const frames{(Raw.size() + frame_size - 1) / frame_size};
	auto const wanted{std::min(worker_pool::capacity(), frames / frames_per_thread)};
	ThreadShare const share{wanted > 1 ? wanted - 1 : 0};
	auto const threads{share.Taken() + 1};
	if (threads <= 1)
		return pack_frames(Raw, 0, frames, Packed);
	std::vector<std::vector<std::byte>> slices(threads);
	// not a std::vector<bool>, whose elements the threads couldn't write at once
	std::vector<char> packed(threads, 0);
	std::vector<std::exception_ptr> failures(threads);
	auto const pack_slice{[Raw, frames, threads, &slices, &packed, &failures](std::size_t const Index) {
		try {
			packed[Index] = pack_frames(Raw, frames * Index / threads, frames * (Index + 1) / threads, slices[Index]) ? 1 : 0;
		}
		catch (...) {
			failures[Index] = std::current_exception();
		}
	}};
	{
		std::vector<std::jthread> workers;
		workers.reserve(threads - 1);
		for (std::size_t index = 1; index < threads; ++index)
			workers.emplace_back(pack_slice, index);
		pack_slice(0);
	}
	if (auto const failure{std::ranges::find_if(failures, [](std::exception_ptr const &Failure) { return Failure != nullptr; })}; failure != failures.end())
		std::rethrow_exception(*failure);
	if (std::ranges::find(packed, 0) != packed.end())
		return false;
	for (auto const &slice : slices)
		Packed.insert(Packed.end(), slice.begin(), slice.end());
	return true;
}

// the package block packed, with its entry but for its offset
std::string store_package_block(package_block const &Block, package_entry &Entry, std::vector<std::byte> &Packed) {
	auto const raw{Block.bytes()};
	Entry.tag = Block.tag;
	if (!pack(raw, Packed))
		return "a package block couldn't be packed";
	Entry.raw_size = static_cast<std::uint32_t>(raw.size());
	Entry.stored_size = static_cast<std::uint32_t>(Packed.size());
	Entry.crc = crc32(Packed);
	return {};
}

// unpacks stored bytes checked by their CRC
std::string unpack(std::vector<std::byte> const &Stored, std::uint32_t const Crc, std::vector<std::byte> &Raw) {
	if (crc32(Stored) != Crc)
		return "the CRC of a block doesn't match";
	if (!Raw.empty()) {
		auto const size{ZSTD_decompress(Raw.data(), Raw.size(), Stored.data(), Stored.size())};
		if (ZSTD_isError(size) || size != Raw.size())
			return "a block doesn't unpack to its size";
	}
	return {};
}


void write_header(std::ostream &Output, file_header const &Header) {
	sn_utils::ls_uint32(Output, file_magic);
	sn_utils::ls_uint32(Output, file_type);
	sn_utils::ls_uint16(Output, Header.major);
	sn_utils::ls_uint16(Output, Header.minor);
	sn_utils::ls_uint32(Output, Header.flags);
	world_geometry::write(Output, Header.body);
	sn_utils::ls_uint32(Output, Header.package);
	sn_utils::s_uint8(Output, static_cast<std::uint8_t>(Header.layer));
	sn_utils::s_uint8(Output, Header.tile_level);
	sn_utils::s_uint8(Output, Header.lod_count);
	sn_utils::ls_uint64(Output, Header.engine_hash);
	sn_utils::ls_uint64(Output, Header.source_hash);
}

void write_entry(std::ostream &Output, directory_entry const &Entry) {
	sn_utils::ls_uint64(Output, Entry.tile.raw());
	sn_utils::s_uint8(Output, Entry.lod);
	sn_utils::s_uint8(Output, Entry.flags);
	sn_utils::ls_uint64(Output, Entry.offset);
	sn_utils::ls_uint32(Output, Entry.stored_size);
	sn_utils::ls_uint32(Output, Entry.raw_size);
	sn_utils::ls_float32(Output, Entry.y_min);
	sn_utils::ls_float32(Output, Entry.y_max);
	sn_utils::ls_uint32(Output, Entry.crc);
	sn_utils::ls_uint16(Output, 0);
}

directory_entry read_entry(std::istream &Input) {
	directory_entry entry;
	entry.tile = world_geometry::tile_id::from_raw(sn_utils::ld_uint64(Input));
	entry.lod = sn_utils::d_uint8(Input);
	entry.flags = sn_utils::d_uint8(Input);
	entry.offset = sn_utils::ld_uint64(Input);
	entry.stored_size = sn_utils::ld_uint32(Input);
	entry.raw_size = sn_utils::ld_uint32(Input);
	entry.y_min = sn_utils::ld_float32(Input);
	entry.y_max = sn_utils::ld_float32(Input);
	entry.crc = sn_utils::ld_uint32(Input);
	sn_utils::ld_uint16(Input);
	return entry;
}

std::uint32_t read_u32_le(std::byte const *Data) {
	return static_cast<std::uint32_t>(Data[0]) | static_cast<std::uint32_t>(Data[1]) << 8 | static_cast<std::uint32_t>(Data[2]) << 16 |
	       static_cast<std::uint32_t>(Data[3]) << 24;
}

// the chunks of an unpacked block
std::string split_chunks(std::vector<std::byte> const &Raw, std::vector<chunk> &Chunks) {
	std::size_t position{0};
	while (position < Raw.size()) {
		if (Raw.size() - position < chunk_header_size)
			return "a chunk cut short";
		chunk piece;
		piece.tag = read_u32_le(Raw.data() + position);
		piece.flags = read_u32_le(Raw.data() + position + 4);
		auto const size{read_u32_le(Raw.data() + position + 8)};
		position += chunk_header_size;
		if (size > Raw.size() - position)
			return "a chunk longer than its block";
		piece.data.assign(Raw.begin() + static_cast<std::ptrdiff_t>(position), Raw.begin() + static_cast<std::ptrdiff_t>(position + size));
		position += (static_cast<std::size_t>(size) + 3) / 4 * 4;
		Chunks.push_back(std::move(piece));
	}
	return {};
}

} // namespace

std::size_t PackThreads() {
	return packing_threads().load();
}

std::uint32_t crc32(std::span<std::byte const> const Data) {
	std::uint32_t crc{0xFFFF'FFFFu};
	for (auto const octet : Data)
		crc = crc_lookup[(crc ^ static_cast<std::uint32_t>(octet)) & 0xFFu] ^ (crc >> 8);
	return crc ^ 0xFFFF'FFFFu;
}

std::string PackTile(tile_block const &Tile, std::uint8_t const LodCount, PackedTile &Packed) {
	if (!Tile.tile.valid())
		return "a tile of the cache isn't a valid tile";
	if (Tile.lod >= LodCount)
		return std::format("a level of detail {} beyond the count of {}", Tile.lod, LodCount);
	Packed = {};
	Packed.entry.tile = Tile.tile;
	Packed.entry.lod = Tile.lod;
	Packed.entry.flags = Tile.flags;
	Packed.entry.y_min = Tile.y_min;
	Packed.entry.y_max = Tile.y_max;
	auto const empty{(Tile.flags & entry_flags::empty) != 0};
	if (empty && !Tile.chunks.empty())
		return "a tile marked empty has chunks";
	if (!empty) {
		auto const raw{raw_block(Tile.chunks)};
		if (raw.size() > block_size_limit)
			return "a tile block over the size limit";
		if (!pack(raw, Packed.bytes))
			return "a tile block couldn't be packed";
		Packed.entry.raw_size = static_cast<std::uint32_t>(raw.size());
		Packed.entry.stored_size = static_cast<std::uint32_t>(Packed.bytes.size());
		Packed.entry.crc = crc32(Packed.bytes);
	}
	return {};
}

std::string write(std::ostream &Output, file_contents const &Contents) {
	std::vector<PackedTile> blocks;
	blocks.reserve(Contents.tiles.size());
	for (auto const &tile : Contents.tiles) {
		if (auto const error{PackTile(tile, Contents.header.lod_count, blocks.emplace_back())}; !error.empty())
			return error;
	}
	return write(Output, Contents, std::move(blocks));
}

namespace {

// where the parts of a file go: the names, the directory, the table of package blocks, the blocks from the first multiple of 4 KB
// after them, and the end of the blocks
struct file_layout {
	std::uint64_t names_offset{0};
	std::uint64_t names_size{0};
	std::uint64_t directory_offset{0};
	std::uint64_t directory_size{0};
	std::uint64_t package_offset{0};
	std::uint64_t package_size{0};
	std::uint64_t blocks_offset{0};
	std::uint64_t end{0};
};

// the header, the sections, the names, the directory and the table of package blocks: what comes ahead of the blocks
void write_tables(std::ostream &Output, file_contents const &Contents, file_layout const &Layout, std::vector<PackedTile> const &Blocks, std::vector<package_entry> const &Package) {
	constexpr std::uint32_t section_count{4};
	write_header(Output, Contents.header);
	sn_utils::ls_uint32(Output, section_count);
	auto const section{[&Output](section_id const Id, std::uint64_t const Offset, std::uint64_t const Size) {
		sn_utils::ls_uint32(Output, static_cast<std::uint32_t>(Id));
		sn_utils::ls_uint64(Output, Offset);
		sn_utils::ls_uint64(Output, Size);
	}};
	section(section_id::names, Layout.names_offset, Layout.names_size);
	section(section_id::directory, Layout.directory_offset, Layout.directory_size);
	section(section_id::package, Layout.package_offset, Layout.package_size);
	section(section_id::blocks, Layout.blocks_offset, Layout.end - Layout.blocks_offset);
	sn_utils::ls_uint32(Output, static_cast<std::uint32_t>(Contents.names.size()));
	for (auto const &name : Contents.names) {
		sn_utils::ls_uint32(Output, static_cast<std::uint32_t>(name.size()));
		Output.write(name.data(), static_cast<std::streamsize>(name.size()));
	}
	sn_utils::ls_uint32(Output, static_cast<std::uint32_t>(Blocks.size()));
	for (auto const &block : Blocks)
		write_entry(Output, block.entry);
	sn_utils::ls_uint32(Output, static_cast<std::uint32_t>(Package.size()));
	for (auto const &entry : Package) {
		sn_utils::ls_uint32(Output, entry.tag);
		sn_utils::ls_uint64(Output, entry.offset);
		sn_utils::ls_uint32(Output, entry.stored_size);
		sn_utils::ls_uint32(Output, entry.raw_size);
		sn_utils::ls_uint32(Output, entry.crc);
	}
}

// the place of a tile in the order of the file
std::tuple<std::uint64_t, std::uint8_t> tile_key(PackedTile const &Block) {
	return {Block.entry.tile.raw(), Block.entry.lod};
}

// whether the tile Index comes after the one ahead of it in the order of the file. returns the empty string when it does, the reason
// otherwise
std::string out_of_order(std::vector<PackedTile> const &Blocks, std::size_t const Index) {
	if (Index == 0)
		return {};
	auto const previous{tile_key(Blocks[Index - 1])};
	auto const current{tile_key(Blocks[Index])};
	if (previous == current)
		return "a tile repeated in the same level of detail";
	if (current < previous)
		return "a tile out of the order of the file";
	return {};
}

} // namespace

std::string write(std::ostream &Output, file_contents const &Contents, std::vector<PackedTile> Tiles) {
	auto &blocks{Tiles};
	std::ranges::sort(blocks, {}, tile_key);
	if (std::ranges::adjacent_find(blocks, {}, tile_key) != blocks.end())
		return "a tile repeated in the same level of detail";
	return write(Output, Contents, blocks.size(), [&blocks](std::size_t const Index, PackedTile &Packed) {
		Packed = std::move(blocks[Index]);
		return std::string{};
	});
}

std::string write(std::ostream &Output, file_contents const &Contents, std::size_t const Count, tile_packer const &Pack) {
	if (std::ranges::any_of(Contents.package, [](package_block const &Block) { return Block.bytes().size() > block_size_limit; }))
		return "a package block over the size limit";
	// the layout: the header, the sections, the names, the directory, the table of package blocks, then the blocks from the first
	// multiple of 4 KB, the tiles' first
	constexpr std::uint32_t section_count{4};
	file_layout layout;
	layout.names_size = 4;
	for (auto const &name : Contents.names)
		layout.names_size += 4 + name.size();
	layout.names_offset = header_size + 4 + section_count * section_entry_size;
	layout.directory_offset = layout.names_offset + layout.names_size;
	layout.directory_size = 4 + Count * directory_entry_size;
	layout.package_offset = layout.directory_offset + layout.directory_size;
	layout.package_size = 4 + Contents.package.size() * package_entry_size;
	layout.blocks_offset = aligned(layout.package_offset + layout.package_size);
	// the tiles and the package blocks are packed one at a time as they are written, rather than all of them first: neither the
	// tiles of a large scenery nor a tape of gigabytes is held packed whole. the tables ahead of the blocks go in with the room they
	// take, then again with the places and the sizes of the packed blocks. a tile keeps only its entry once written
	std::vector<PackedTile> blocks(Count);
	std::vector<package_entry> package(Contents.package.size());
	auto const start{Output.tellp()};
	if (start == std::ostream::pos_type(-1))
		return "the cache file couldn't be written";
	write_tables(Output, Contents, layout, blocks, package);
	auto written{layout.package_offset + layout.package_size};
	auto const put_block{[&Output, &written](std::uint64_t const Offset, std::span<std::byte const> const Bytes) {
		put_zeros(Output, Offset - written);
		Output.write(reinterpret_cast<char const *>(Bytes.data()), static_cast<std::streamsize>(Bytes.size()));
		written = Offset + Bytes.size();
	}};
	auto offset{layout.blocks_offset};
	for (std::size_t index = 0; index < Count; ++index) {
		auto &block{blocks[index]};
		if (auto const error{Pack(index, block)}; !error.empty())
			return error;
		if (auto const error{out_of_order(blocks, index)}; !error.empty())
			return error;
		if (block.bytes.empty())
			continue;
		block.entry.offset = offset;
		put_block(offset, block.bytes);
		offset = aligned(offset + block.bytes.size());
		std::vector<std::byte>().swap(block.bytes);
	}
	std::vector<std::byte> packed;
	for (std::size_t index = 0; index < package.size(); ++index) {
		if (auto const error{store_package_block(Contents.package[index], package[index], packed)}; !error.empty())
			return error;
		package[index].offset = offset;
		put_block(offset, packed);
		offset = aligned(offset + packed.size());
	}
	put_zeros(Output, offset - written);
	layout.end = offset;
	Output.seekp(start);
	write_tables(Output, Contents, layout, blocks, package);
	Output.seekp(start + static_cast<std::streamoff>(offset));
	if (!Output)
		return "the cache file couldn't be written";
	return {};
}

namespace {

struct reader_limits {
	std::uint8_t lod_count{1};
	std::uint64_t file_size{0};
};

std::string read_header(std::istream &Input, file_header &Header) {
	auto const magic{sn_utils::ld_uint32(Input)};
	if (auto const type{sn_utils::ld_uint32(Input)}; !Input || magic != file_magic || type != file_type)
		return "not a cache file of the world format";
	Header.major = sn_utils::ld_uint16(Input);
	Header.minor = sn_utils::ld_uint16(Input);
	if (!Input || Header.major != version_major)
		return std::format("a cache file of version {}, this game reads version {}", Header.major, version_major);
	Header.flags = sn_utils::ld_uint32(Input);
	if (!world_geometry::read(Input, Header.body))
		return "the body of the cache file isn't valid";
	Header.package = sn_utils::ld_uint32(Input);
	auto const layer{sn_utils::d_uint8(Input)};
	Header.tile_level = sn_utils::d_uint8(Input);
	Header.lod_count = sn_utils::d_uint8(Input);
	Header.engine_hash = sn_utils::ld_uint64(Input);
	Header.source_hash = sn_utils::ld_uint64(Input);
	if (!Input)
		return "the header of the cache file is cut short";
	if (layer > static_cast<std::uint8_t>(layer_kind::logic))
		return std::format("an unknown layer {}", layer);
	if (Header.tile_level > world_geometry::max_tile_level || Header.lod_count == 0)
		return "the tile level or the count of levels of detail isn't valid";
	Header.layer = static_cast<layer_kind>(layer);
	return {};
}

struct section_entry {
	std::uint64_t offset{0};
	std::uint64_t size{0};
	bool present{false};
};

struct sections {
	section_entry names;
	section_entry directory;
	section_entry package;
};

std::string read_sections(std::istream &Input, std::uint64_t const Filesize, sections &Sections) {
	auto const count{sn_utils::ld_uint32(Input)};
	if (!Input || count > section_limit)
		return "the table of sections isn't valid";
	for (std::uint32_t k = 0; k < count; ++k) {
		using enum section_id;
		auto const id{sn_utils::ld_uint32(Input)};
		section_entry entry;
		entry.offset = sn_utils::ld_uint64(Input);
		entry.size = sn_utils::ld_uint64(Input);
		entry.present = true;
		if (!Input || entry.offset > Filesize || entry.size > Filesize - entry.offset)
			return "a section lies beyond the end of the cache file";
		// a section of a newer minor version is skipped
		if (id == static_cast<std::uint32_t>(names))
			Sections.names = entry;
		else if (id == static_cast<std::uint32_t>(directory))
			Sections.directory = entry;
		else if (id == static_cast<std::uint32_t>(package))
			Sections.package = entry;
	}
	if (!Sections.names.present || !Sections.directory.present)
		return "the cache file has no name table or no directory";
	return {};
}

std::string read_names(std::istream &Input, section_entry const &Section, std::vector<std::string> &Names) {
	Input.seekg(static_cast<std::streamoff>(Section.offset));
	auto const count{sn_utils::ld_uint32(Input)};
	if (!Input || count > Section.size / 4)
		return "the name table isn't valid";
	std::uint64_t used{4};
	for (std::uint32_t k = 0; k < count; ++k) {
		auto const length{sn_utils::ld_uint32(Input)};
		used += 4;
		if (!Input || used > Section.size || length > Section.size - used)
			return "a name runs beyond the name table";
		std::string name(length, '\0');
		Input.read(name.data(), static_cast<std::streamsize>(length));
		used += length;
		Names.push_back(std::move(name));
	}
	return {};
}

// whether the entry stays within the file: an empty one stores nothing
bool entry_in_file(directory_entry const &Entry, std::uint64_t const Filesize) {
	if ((Entry.flags & entry_flags::empty) != 0)
		return Entry.stored_size == 0 && Entry.raw_size == 0;
	return Entry.offset <= Filesize && Entry.stored_size <= Filesize - Entry.offset && Entry.raw_size <= block_size_limit;
}

std::string read_directory(std::istream &Input, section_entry const &Section, reader_limits const &Limits, std::vector<directory_entry> &Directory) {
	Input.seekg(static_cast<std::streamoff>(Section.offset));
	auto const count{sn_utils::ld_uint32(Input)};
	if (!Input || Section.size < 4 || count > (Section.size - 4) / directory_entry_size)
		return "the directory isn't valid";
	Directory.reserve(count);
	for (std::uint32_t k = 0; k < count; ++k) {
		auto const entry{read_entry(Input)};
		if (!Input || !entry.tile.valid() || entry.lod >= Limits.lod_count)
			return "an entry of the directory isn't valid";
		if (!entry_in_file(entry, Limits.file_size))
			return "an entry of the directory points beyond the file";
		if (!Directory.empty() && std::tuple{Directory.back().tile.raw(), Directory.back().lod} >= std::tuple{entry.tile.raw(), entry.lod})
			return "the directory isn't sorted";
		Directory.push_back(entry);
	}
	return {};
}

// the table of package blocks; a file without one has none
std::string read_package(std::istream &Input, section_entry const &Section, std::uint64_t const Filesize, std::vector<package_entry> &Package) {
	if (!Section.present)
		return {};
	Input.seekg(static_cast<std::streamoff>(Section.offset));
	auto const count{sn_utils::ld_uint32(Input)};
	if (!Input || Section.size < 4 || count > (Section.size - 4) / package_entry_size)
		return "the table of package blocks isn't valid";
	for (std::uint32_t k = 0; k < count; ++k) {
		package_entry entry;
		entry.tag = sn_utils::ld_uint32(Input);
		entry.offset = sn_utils::ld_uint64(Input);
		entry.stored_size = sn_utils::ld_uint32(Input);
		entry.raw_size = sn_utils::ld_uint32(Input);
		entry.crc = sn_utils::ld_uint32(Input);
		if (!Input || entry.offset > Filesize || entry.stored_size > Filesize - entry.offset || entry.raw_size > block_size_limit)
			return "a package block points beyond the file";
		Package.push_back(entry);
	}
	return {};
}

} // namespace

std::string reader::open(std::istream &Input) {
	m_names.clear();
	m_directory.clear();
	m_package.clear();
	Input.seekg(0, std::ios::end);
	auto const end{Input.tellg()};
	Input.seekg(0, std::ios::beg);
	if (!Input || end < 0)
		return "the cache file can't be read";
	m_size = static_cast<std::uint64_t>(end);
	if (auto const error{read_header(Input, m_header)}; !error.empty())
		return error;
	sections found;
	if (auto const error{read_sections(Input, m_size, found)}; !error.empty())
		return error;
	if (auto const error{read_names(Input, found.names, m_names)}; !error.empty())
		return error;
	if (auto const error{read_directory(Input, found.directory, {m_header.lod_count, m_size}, m_directory)}; !error.empty())
		return error;
	return read_package(Input, found.package, m_size, m_package);
}

std::optional<directory_entry> reader::find(world_geometry::tile_id const Tile, std::uint8_t const Lod) const {
	auto const key{std::tuple{Tile.raw(), Lod}};
	auto const found{std::ranges::lower_bound(m_directory, key, {}, [](directory_entry const &Entry) { return std::tuple{Entry.tile.raw(), Entry.lod}; })};
	if (found == m_directory.end() || found->tile != Tile || found->lod != Lod)
		return std::nullopt;
	return *found;
}

std::string reader::read_block(std::istream &Input, directory_entry const &Entry, std::vector<chunk> &Chunks) const {
	Chunks.clear();
	if ((Entry.flags & entry_flags::empty) != 0)
		return {};
	std::vector<std::byte> stored(Entry.stored_size);
	Input.clear();
	Input.seekg(static_cast<std::streamoff>(Entry.offset));
	Input.read(reinterpret_cast<char *>(stored.data()), static_cast<std::streamsize>(stored.size()));
	if (!Input)
		return "a tile block couldn't be read";
	std::vector<std::byte> raw(Entry.raw_size);
	if (auto const error{unpack(stored, Entry.crc, raw)}; !error.empty())
		return error;
	return split_chunks(raw, Chunks);
}

std::string reader::read_package_block(std::istream &Input, package_entry const &Entry, std::vector<std::byte> &Data) const {
	std::vector<std::byte> stored(Entry.stored_size);
	Input.clear();
	Input.seekg(static_cast<std::streamoff>(Entry.offset));
	Input.read(reinterpret_cast<char *>(stored.data()), static_cast<std::streamsize>(stored.size()));
	if (!Input)
		return "a package block couldn't be read";
	Data.assign(Entry.raw_size, std::byte{0});
	return unpack(stored, Entry.crc, Data);
}

std::string reader::check_package_block(std::istream &Input, package_entry const &Entry) const {
	std::vector<std::byte> stored(Entry.stored_size);
	Input.clear();
	Input.seekg(static_cast<std::streamoff>(Entry.offset));
	Input.read(reinterpret_cast<char *>(stored.data()), static_cast<std::streamsize>(stored.size()));
	if (!Input)
		return "a package block couldn't be read";
	if (crc32(stored) != Entry.crc)
		return "the CRC of a block doesn't match";
	return {};
}

} // namespace world_cache
