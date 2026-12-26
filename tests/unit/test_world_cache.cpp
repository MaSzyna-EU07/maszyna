#include "stdafx.h"
#include "doctest.h"
#include "utilities/workerpool.h"
#include "world/worldcache.h"
#include "zstd.h"

#include <algorithm>
#include <atomic>
#include <cstring>
#include <sstream>
#include <string>
#include <string_view>
#include <thread>
#include <vector>

// the cache file of the new world format (docs/world-format-eu07.md, section 7): the header, the name table, the directory of tiles
// and the tile blocks packed with zstd, checked by CRC and split into tagged chunks
using namespace world_cache;
using world_geometry::tile_id;

namespace {

std::vector<std::byte> bytes_of(std::string_view const Text) {
	std::vector<std::byte> bytes(Text.size());
	std::memcpy(bytes.data(), Text.data(), Text.size());
	return bytes;
}

// a block of the size, its bytes not repeating much, so that zstd doesn't shrink it to nothing
std::vector<std::byte> noise(std::size_t const Size, std::uint32_t Seed) {
	std::vector<std::byte> bytes(Size);
	for (auto &value : bytes) {
		Seed = Seed * 1'664'525u + 1'013'904'223u;
		value = static_cast<std::byte>(Seed >> 24);
	}
	return bytes;
}

file_contents sample() {
	file_contents contents;
	contents.header.body = world_geometry::body::plane();
	contents.header.package = 1;
	contents.header.layer = layer_kind::surroundings;
	contents.header.lod_count = 2;
	contents.header.engine_hash = 0x1122'3344'5566'7788ULL;
	contents.header.source_hash = 0x99AA'BBCC'DDEE'FF00ULL;
	contents.names = {"", "linia053_wrzosy", "models/tree.t3d", "zażółć"};
	auto const a{world_geometry::plane_tile_at({}, 13)};
	auto const b{a.edge_neighbours()[1]};
	// out of order on purpose: the writer sorts them
	contents.tiles.push_back({b, 0, 0, -3.5f, 40.25f, {{four_cc('I', 'N', 'S', 'T'), 0, bytes_of("instances")}, {four_cc('X', 'Y', 'Z', 'W'), 7, bytes_of("unknown")}}});
	contents.tiles.push_back({a, 1, 0, 0.0f, 12.0f, {{four_cc('V', 'P', 'O', 'S'), 0, noise(200'000, 7)}}});
	contents.tiles.push_back({a, 0, 0, -1.0f, 1.0f, {{four_cc('T', 'I', 'N', 'F'), 0, bytes_of("a")}, {four_cc('E', 'M', 'P', 'T'), 0, {}}}});
	contents.tiles.push_back({b, 1, entry_flags::empty, 0.0f, 0.0f, {}});
	return contents;
}

std::string written(file_contents const &Contents) {
	std::ostringstream output;
	REQUIRE(write(output, Contents).empty());
	return output.str();
}

} // namespace

TEST_SUITE("world cache") {

TEST_CASE("the CRC-32 is zlib's") {
	auto const text{bytes_of("123456789")};
	CHECK(crc32(text) == 0xCBF4'3926u);
	CHECK(crc32(std::span<std::byte const>{}) == 0u);
}

TEST_CASE("a cache file is written and read back: header, names, directory and blocks") {
	auto const contents{sample()};
	auto const file{written(contents)};
	std::istringstream input{file};
	reader cache;
	REQUIRE(cache.open(input).empty());
	CHECK(cache.header() == contents.header);
	CHECK(cache.names() == contents.names);
	CHECK(cache.current(contents.header.engine_hash, contents.header.source_hash));
	CHECK_FALSE(cache.current(contents.header.engine_hash, contents.header.source_hash + 1));
	REQUIRE(cache.directory().size() == 4);
	// sorted by tile and level of detail, the blocks at multiples of 4 KB
	for (std::size_t k = 1; k < cache.directory().size(); ++k) {
		auto const &previous{cache.directory()[k - 1]};
		auto const &entry{cache.directory()[k]};
		CHECK((previous.tile.raw() < entry.tile.raw() || (previous.tile == entry.tile && previous.lod < entry.lod)));
	}
	for (auto const &entry : cache.directory())
		if ((entry.flags & entry_flags::empty) == 0)
			CHECK(entry.offset % block_alignment == 0);
	CHECK(file.size() % block_alignment == 0);
	for (auto const &tile : contents.tiles) {
		auto const entry{cache.find(tile.tile, tile.lod)};
		REQUIRE(entry.has_value());
		CHECK(entry->y_min == tile.y_min);
		CHECK(entry->y_max == tile.y_max);
		std::vector<chunk> chunks;
		REQUIRE(cache.read_block(input, *entry, chunks).empty());
		CHECK(chunks == tile.chunks);
	}
	CHECK_FALSE(cache.find(contents.tiles[0].tile, 5).has_value());
	CHECK_FALSE(cache.find(world_geometry::plane_tile_at({}, 12), 0).has_value());
}

TEST_CASE("a large block is packed in frames of 64 KB and shrinks; the same contents give the same bytes") {
	auto contents{sample()};
	auto const repeated{std::vector<std::byte>(300'000, std::byte{0x5A})};
	contents.tiles[1].chunks.emplace_back(four_cc('I', 'D', 'X', '4'), 0, repeated);
	auto const file{written(contents)};
	CHECK(file == written(contents));
	std::istringstream input{file};
	reader cache;
	REQUIRE(cache.open(input).empty());
	auto const entry{cache.find(contents.tiles[1].tile, contents.tiles[1].lod)};
	REQUIRE(entry.has_value());
	CHECK(entry->raw_size > 500'000);
	CHECK(entry->stored_size < entry->raw_size);
	std::vector<chunk> chunks;
	REQUIRE(cache.read_block(input, *entry, chunks).empty());
	CHECK(chunks == contents.tiles[1].chunks);
}

TEST_CASE("a block of many frames, packed in slices on threads, is the frames packed one after another") {
	auto contents{sample()};
	// 70 frames and a part of one: slices of 16 frames at least, the last frame short
	auto block{noise(70 * frame_size + 1234, 11)};
	for (std::size_t index = 0; index < block.size(); index += 3)
		block[index] = std::byte{0x20};
	contents.package.push_back({four_cc('T', 'A', 'P', 'E'), block, {}});
	auto const file{written(contents)};
	std::istringstream input{file};
	reader cache;
	REQUIRE(cache.open(input).empty());
	REQUIRE(cache.package().size() == 1);
	auto const &entry{cache.package().front()};
	std::vector<std::byte> expected;
	std::vector<std::byte> frame;
	for (std::size_t start = 0; start < block.size(); start += frame_size) {
		auto const length{std::min(frame_size, block.size() - start)};
		frame.resize(ZSTD_compressBound(length));
		auto const size{ZSTD_compress(frame.data(), frame.size(), block.data() + start, length, compression_level)};
		REQUIRE_FALSE(ZSTD_isError(size));
		expected.insert(expected.end(), frame.begin(), frame.begin() + static_cast<std::ptrdiff_t>(size));
	}
	REQUIRE(entry.stored_size == expected.size());
	CHECK(std::memcmp(file.data() + entry.offset, expected.data(), expected.size()) == 0);
	std::vector<std::byte> read;
	REQUIRE(cache.read_package_block(input, entry, read).empty());
	CHECK(read == block);
}

TEST_CASE("blocks of many frames packed in jobs of the pool at once share the threads of the machine, into the same bytes") {
	// as many jobs as the pool has threads, each packing a block of 64 frames: unbounded, each would start capacity() - 1 threads of
	// its own besides the threads of the pool
	auto const jobs{worker_pool::capacity()};
	auto contents{sample()};
	contents.package.push_back({four_cc('T', 'A', 'P', 'E'), noise(64 * frame_size, 13), {}});
	auto const alone{written(contents)};
	std::vector<std::string> files(jobs);
	std::atomic<bool> done{false};
	std::size_t most{0};
	{
		std::jthread const watch{[&done, &most] {
			while (!done.load())
				most = std::max(most, PackThreads());
		}};
		Workers().run(jobs, jobs, [&contents, &files](std::size_t const Index) {
			std::ostringstream output;
			if (write(output, contents).empty())
				files[Index] = output.str();
		});
		done = true;
	}
	CHECK(most <= jobs - 1);
	CHECK(PackThreads() == 0);
	CHECK(std::ranges::all_of(files, [&alone](std::string const &File) { return File == alone; }));
}

TEST_CASE("the tiles packed ahead give the same file as the tiles of the contents, and are refused as they are") {
	auto contents{sample()};
	std::vector<PackedTile> packed;
	for (auto const &tile : contents.tiles)
		REQUIRE(PackTile(tile, contents.header.lod_count, packed.emplace_back()).empty());
	auto const tiles{contents.tiles};
	contents.tiles.clear();
	std::ostringstream output;
	REQUIRE(write(output, contents, packed).empty());
	contents.tiles = tiles;
	CHECK(output.str() == written(contents));
	packed.push_back(packed.front());
	CHECK_FALSE(write(output, contents, packed).empty()); // a tile repeated
	PackedTile refused;
	auto beyond{tiles[0]};
	beyond.lod = 2;
	CHECK_FALSE(PackTile(beyond, contents.header.lod_count, refused).empty());
}

TEST_CASE("the writer refuses what the file can't hold") {
	auto contents{sample()};
	contents.tiles.push_back(contents.tiles[0]);
	std::ostringstream output;
	CHECK_FALSE(write(output, contents).empty()); // a tile repeated
	contents = sample();
	contents.tiles[0].lod = 2;
	CHECK_FALSE(write(output, contents).empty()); // beyond the count of levels of detail
	contents = sample();
	contents.tiles[0].tile = tile_id{};
	CHECK_FALSE(write(output, contents).empty()); // no tile
	contents = sample();
	contents.tiles[3].chunks.push_back({1, 0, {}});
	CHECK_FALSE(write(output, contents).empty()); // an empty tile with chunks
}

TEST_CASE("a broken cache file doesn't open, and a broken block doesn't read") {
	auto const file{written(sample())};
	reader cache;
	SUBCASE("not a cache file") {
		auto broken{file};
		broken[4] = 'X';
		std::istringstream input{broken};
		CHECK_FALSE(cache.open(input).empty());
	}
	SUBCASE("another major version") {
		auto broken{file};
		broken[8] = 2;
		std::istringstream input{broken};
		CHECK_FALSE(cache.open(input).empty());
	}
	SUBCASE("a newer minor version still reads") {
		auto newer{file};
		newer[10] = 7;
		std::istringstream input{newer};
		CHECK(cache.open(input).empty());
		CHECK(cache.header().minor == 7);
	}
	SUBCASE("cut short") {
		for (auto const length : {std::size_t{10}, std::size_t{70}, std::size_t{200}}) {
			std::istringstream input{file.substr(0, length)};
			CHECK_FALSE(cache.open(input).empty());
		}
	}
	SUBCASE("a block that doesn't match its CRC") {
		std::istringstream input{file};
		REQUIRE(cache.open(input).empty());
		auto const entry{cache.directory().front()};
		auto broken{file};
		broken[static_cast<std::size_t>(entry.offset)] ^= 0x40;
		std::istringstream damaged{broken};
		std::vector<chunk> chunks;
		CHECK_FALSE(cache.read_block(damaged, entry, chunks).empty());
	}
}

} // TEST_SUITE
