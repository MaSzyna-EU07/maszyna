#include "stdafx.h"
#include "doctest.h"
#include "scratch.h"
#include "editor/editorForeign.hpp"

#define STB_IMAGE_WRITE_IMPLEMENTATION
#define STB_IMAGE_WRITE_STATIC
#include "stb/stb_image_write.h"

#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <format>
#include <fstream>
#include <functional>
#include <limits>
#include <numbers>
#include <optional>
#include <string>
#include <vector>

// the sources of terrain and imagery beyond geoportal.gov.pl, read from the answers a service gave: files of the cache, so nothing
// is fetched. the GeoTIFFs and tiles are made here byte by byte; what the sources put into the grid is the result

namespace
{

namespace fs = std::filesystem;

// the folder the sources file and the cache are looked for in is the current one: a folder of the scratch space of the tests
struct scratch_folder
{
	fs::path before{fs::current_path()};
	fs::path path{test::scratch_path("foreign")};
	scratch_folder()
	{
		std::error_code error;
		fs::remove_all(path, error);
		fs::create_directories(path / "editor", error);
		fs::current_path(path);
	}
	~scratch_folder()
	{
		std::error_code error;
		fs::current_path(before, error);
		fs::remove_all(path, error);
		editor_foreign::reload();
	}
	scratch_folder(scratch_folder const &) = delete;
	scratch_folder &operator=(scratch_folder const &) = delete;
};

std::uint64_t fnv(std::string const &Text)
{
	std::uint64_t hash{1469598103934665603ULL};
	for (unsigned char const letter : Text)
	{
		hash ^= letter;
		hash *= 1099511628211ULL;
	}
	return hash;
}

void write_bytes(fs::path const &Path, std::vector<std::uint8_t> const &Data)
{
	std::error_code error;
	fs::create_directories(Path.parent_path(), error);
	std::ofstream file{Path, std::ios::binary | std::ios::trunc};
	file.write(reinterpret_cast<char const *>(Data.data()), static_cast<std::streamsize>(Data.size()));
}

// the file of the cache the answer to a request for Url from the source Name is kept in
fs::path cached(std::string const &Name, std::string const &Url, char const *const Suffix)
{
	return editor_foreign::terrain_cache() / Name / std::format("{:016x}{}", fnv(Url), Suffix);
}

void write_sources(std::string const &Lines)
{
	std::ofstream{"editor/foreign_sources.txt", std::ios::binary | std::ios::trunc} << Lines;
	editor_foreign::reload();
}

// ---------------------------------------------------------------------------------------------
// a GeoTIFF of the heights (or the colours) of a raster, made as the reader of the editor wants it

struct tiff
{
	bool little{true};
	int width{12};
	int height{12};
	int bits{32};
	int format{3};  // 1 unsigned, 2 signed, 3 float
	int samples{1}; // 3 or 4: the colours of the imagery
	int compression{1};
	int predictor{1};
	int planar{1};
	bool tiled{false};
	int tile{8};
	int rows{5};
	bool counts{true}; // the lengths of the strips
	bool strips{true}; // the places of the strips or the tiles
	enum class placement
	{
		tie_point,
		matrix,
		none
	};
	placement placed{placement::tie_point};
	double x{499998.0}; // of the outer corner of the north-west pixel
	double y{400002.0};
	double step{1.0};
	std::optional<std::string> nodata;
	double (*value)(int, int){[](int const C, int const R) { return 100.0 + 2.0 * C + 3.0 * R; }};
	int truncate{0}; // bytes taken off the end of the file
	bool damage{false}; // the deflated blocks spoiled
	bool underfull{false}; // a pixel less in each block
	int declared_short{0}; // bytes taken off the length of each block as the table gives it
	int extra{0}; // blocks more than the picture has, the last one repeated
	bool junk{false}; // entries of the kinds the reader sizes, none of them its business
	bool scale_only{false}; // the scale of the pixels with no tie point
	bool flipped{false}; // a matrix turning the rows the other way
	int tie_column{0}; // the pixel the tie point is of
	int tie_row{0};
	std::size_t keep{0}; // the file cut to this many bytes, 0: whole
	bool short_matrix{false}; // a matrix of four numbers
	int clear_columns{0}; // imagery: the columns with no alpha
};

class writer
{
  public:
	explicit writer(bool const Little) : m_little{Little} {}
	void u8(std::uint8_t const Value) { m_bytes.push_back(Value); }
	void u16(std::uint32_t const Value) { put(Value, 2); }
	void u32(std::uint32_t const Value) { put(Value, 4); }
	void u64(std::uint64_t const Value) { put(Value, 8); }
	std::size_t size() const { return m_bytes.size(); }
	std::vector<std::uint8_t> &bytes() { return m_bytes; }

  private:
	void put(std::uint64_t const Value, int const Size)
	{
		for (int i = 0; i < Size; ++i)
			m_bytes.push_back(static_cast<std::uint8_t>(Value >> (8 * (m_little ? i : Size - 1 - i))));
	}
	bool m_little;
	std::vector<std::uint8_t> m_bytes;
};

// a value cast to a 32-bit integer as x86 does it: one out of the range (the holes of 1e31 and infinity) is INT32_MIN, which the
// cast leaves undefined and arm64 makes INT32_MAX instead, so the files written differed from platform to platform
std::int32_t truncated(double const Value)
{
	if (Value >= -2147483648.0 && Value < 2147483648.0)
		return static_cast<std::int32_t>(Value);
	return std::numeric_limits<std::int32_t>::min();
}

std::vector<std::uint8_t> pixel_bytes(tiff const &Tiff, double const Value, int const Column, int const Row)
{
	writer out{Tiff.little};
	if (Tiff.samples >= 3)
	{
		out.u8(static_cast<std::uint8_t>(Value));
		out.u8(static_cast<std::uint8_t>(Column * 10));
		out.u8(static_cast<std::uint8_t>(Row * 10));
		if (Tiff.samples == 4)
			out.u8(static_cast<std::uint8_t>(Column < Tiff.clear_columns ? 0 : 255 - Column));
		return out.bytes();
	}
	if (Tiff.format == 3 && Tiff.bits == 32)
		out.u32(std::bit_cast<std::uint32_t>(static_cast<float>(Value)));
	else if (Tiff.format == 3)
		out.u64(std::bit_cast<std::uint64_t>(Value));
	else if (Tiff.bits == 16)
		out.u16(static_cast<std::uint32_t>(truncated(Value)) & 0xFFFFu);
	else if (Tiff.bits == 32)
		out.u32(static_cast<std::uint32_t>(truncated(Value)));
	else
		out.u8(static_cast<std::uint8_t>(static_cast<std::uint32_t>(truncated(Value)) & 0xFFu));
	return out.bytes();
}

std::vector<std::uint8_t> deflated(tiff const &Tiff, std::vector<std::uint8_t> Block)
{
	if (Tiff.underfull)
		Block.resize(Block.size() - std::min<std::size_t>(Block.size(), static_cast<std::size_t>(Tiff.samples >= 3 ? Tiff.samples : Tiff.bits / 8)));
	if (Tiff.compression <= 1)
		return Block;
	int length{0};
	auto *packed{stbi_zlib_compress(Block.data(), static_cast<int>(Block.size()), &length, 8)};
	std::vector<std::uint8_t> result(packed, packed + length);
	STBIW_FREE(packed);
	if (Tiff.damage && result.size() > 6)
		for (std::size_t i = 2; i < result.size() - 4; ++i)
			result[i] = std::to_integer<std::uint8_t>(std::byte{result[i]} ^ std::byte{0x5A});
	return result;
}

struct entry
{
	std::uint32_t tag;
	std::uint32_t type; // 1 byte, 2 ascii, 3 short, 4 long, 12 double
	std::vector<std::uint8_t> data;
	std::uint32_t count;
};

// the pixels of the tile at Tx, Ty, row by row
std::vector<std::uint8_t> tile_pixels(tiff const &Tiff, int const Tx, int const Ty)
{
	std::vector<std::uint8_t> block;
	for (int row = 0; row < Tiff.tile; ++row)
		for (int column = 0; column < Tiff.tile; ++column)
		{
			auto const c{Tx * Tiff.tile + column};
			auto const r{Ty * Tiff.tile + row};
			auto const pixel{pixel_bytes(Tiff, Tiff.value(c, r), c, r)};
			block.insert(block.end(), pixel.begin(), pixel.end());
		}
	return block;
}

// the pixels of the strip of the rows from First on
std::vector<std::uint8_t> strip_pixels(tiff const &Tiff, int const First)
{
	std::vector<std::uint8_t> block;
	for (int r = First; r < std::min(Tiff.height, First + Tiff.rows); ++r)
		for (int c = 0; c < Tiff.width; ++c)
		{
			auto const pixel{pixel_bytes(Tiff, Tiff.value(c, r), c, r)};
			block.insert(block.end(), pixel.begin(), pixel.end());
		}
	return block;
}

// the blocks of the picture: its tiles or its strips, and the extra ones after them
std::vector<std::vector<std::uint8_t>> picture_blocks(tiff const &Tiff)
{
	std::vector<std::vector<std::uint8_t>> blocks;
	if (Tiff.tiled && Tiff.tile > 0)
	{
		int const across{(Tiff.width + Tiff.tile - 1) / Tiff.tile};
		int const down{(Tiff.height + Tiff.tile - 1) / Tiff.tile};
		for (int ty = 0; ty < down; ++ty)
			for (int tx = 0; tx < across; ++tx)
				blocks.push_back(deflated(Tiff, tile_pixels(Tiff, tx, ty)));
	}
	else if (false == Tiff.tiled)
	{
		for (int first = 0; first < Tiff.height; first += Tiff.rows)
			blocks.push_back(deflated(Tiff, strip_pixels(Tiff, first)));
	}
	for (int i = 0; i < Tiff.extra && false == blocks.empty(); ++i)
		blocks.push_back(blocks.back());
	return blocks;
}

void add_numbers(std::vector<entry> &Entries, bool const Little, std::uint32_t const Tag, std::uint32_t const Type, std::vector<std::uint32_t> const &Values)
{
	writer out{Little};
	for (auto const value : Values)
		Type == 3 ? out.u16(value) : out.u32(value);
	Entries.emplace_back(Tag, Type, out.bytes(), static_cast<std::uint32_t>(Values.size()));
}

void add_reals(std::vector<entry> &Entries, bool const Little, std::uint32_t const Tag, std::vector<double> const &Values)
{
	writer out{Little};
	for (auto const value : Values)
		out.u64(std::bit_cast<std::uint64_t>(value));
	Entries.emplace_back(Tag, 12u, out.bytes(), static_cast<std::uint32_t>(Values.size()));
}

// the size of the picture, its samples and how its blocks are made
void add_picture_entries(std::vector<entry> &Entries, tiff const &Tiff)
{
	bool const little{Tiff.little};
	add_numbers(Entries, little, 256, 4, {static_cast<std::uint32_t>(Tiff.width)});
	add_numbers(Entries, little, 257, 3, {static_cast<std::uint32_t>(Tiff.height)});
	add_numbers(Entries, little, 258, 3, {static_cast<std::uint32_t>(Tiff.bits)});
	add_numbers(Entries, little, 259, 3, {static_cast<std::uint32_t>(Tiff.compression)});
	add_numbers(Entries, little, 277, 3, {static_cast<std::uint32_t>(Tiff.samples)});
	add_numbers(Entries, little, 284, 3, {static_cast<std::uint32_t>(Tiff.planar)});
	if (Tiff.predictor != 1)
		add_numbers(Entries, little, 317, 3, {static_cast<std::uint32_t>(Tiff.predictor)});
	if (Tiff.format != 1)
		add_numbers(Entries, little, 339, 3, {static_cast<std::uint32_t>(Tiff.format)});
	if (Tiff.tiled)
	{
		add_numbers(Entries, little, 322, 3, {static_cast<std::uint32_t>(Tiff.tile)});
		add_numbers(Entries, little, 323, 3, {static_cast<std::uint32_t>(Tiff.tile)});
	}
	else
		add_numbers(Entries, little, 278, 3, {static_cast<std::uint32_t>(Tiff.rows)});
}

// where the picture is: a tie point with the scale of the pixels, or a matrix
void add_placement_entries(std::vector<entry> &Entries, tiff const &Tiff)
{
	bool const little{Tiff.little};
	switch (Tiff.placed)
	{
	case tiff::placement::tie_point:
		add_reals(Entries, little, 33550, {Tiff.step, Tiff.step, 0.0});
		if (false == Tiff.scale_only)
			add_reals(Entries, little, 33922, {static_cast<double>(Tiff.tie_column), static_cast<double>(Tiff.tie_row), 0.0, Tiff.x, Tiff.y, 0.0});
		break;
	case tiff::placement::matrix:
		if (Tiff.short_matrix)
			add_reals(Entries, little, 34264, {Tiff.step, 0.0, 0.0, Tiff.x});
		else
			add_reals(Entries, little, 34264, {Tiff.step, 0.0, 0.0, Tiff.x, 0.0, Tiff.flipped ? Tiff.step : -Tiff.step, 0.0, Tiff.y, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0});
		break;
	case tiff::placement::none:
		break;
	}
}

// the entries of the table but the places and lengths of the blocks
std::vector<entry> tiff_entries(tiff const &Tiff)
{
	std::vector<entry> entries;
	add_picture_entries(entries, Tiff);
	add_placement_entries(entries, Tiff);
	if (Tiff.junk)
	{
		entries.emplace_back(305u, 2u, std::vector<std::uint8_t>{'s', 'o', 'f', 't', 'w', 'a', 'r', 'e', 0}, 9u);
		entries.push_back({50000, 1, {1, 2, 3, 4, 5, 6, 7, 8}, 8});
		entries.push_back({50001, 7, {1, 2}, 2});
		entries.push_back({50002, 8, {1, 2, 3, 4, 5, 6}, 3});
		entries.push_back({50003, 5, {1, 2, 3, 4, 5, 6, 7, 8}, 1});
		entries.push_back({50004, 16, {1, 2, 3, 4}, 1});
		entries.push_back({50005, 3, {1, 0}, 1});
	}
	if (Tiff.nodata.has_value())
	{
		std::vector<std::uint8_t> text{Tiff.nodata->begin(), Tiff.nodata->end()};
		text.push_back(0);
		entries.emplace_back(42113u, 2u, text, static_cast<std::uint32_t>(text.size()));
	}
	return entries;
}

// the places of the parts of the file, known once the layout is: the header, the table, the entries' data, the blocks
struct tiff_layout
{
	std::uint32_t strips_tag{0};
	std::uint32_t counts_tag{0};
	std::size_t table_entries{0};
	std::vector<std::size_t> places; // of the data of the entries
	std::size_t blocks_table{0};
	std::size_t counts_table{0};
	std::vector<std::size_t> block_at;
};

tiff_layout lay_out(tiff const &Tiff, std::vector<entry> const &Entries, std::vector<std::vector<std::uint8_t>> const &Blocks)
{
	tiff_layout layout;
	layout.strips_tag = Tiff.tiled ? 324u : 273u;
	layout.counts_tag = Tiff.tiled ? 325u : 279u;
	layout.table_entries = Entries.size() + 1 + (Tiff.counts ? 1 : 0);
	std::size_t data_at{8 + 2 + layout.table_entries * 12 + 4};
	layout.places.resize(Entries.size());
	for (std::size_t i = 0; i < Entries.size(); ++i)
	{
		layout.places[i] = data_at;
		if (Entries[i].data.size() > 4)
			data_at += Entries[i].data.size() + (Entries[i].data.size() & 1);
	}
	layout.blocks_table = data_at;
	data_at += Blocks.size() * 4;
	layout.counts_table = data_at;
	data_at += Blocks.size() * 4;
	for (auto const &block : Blocks)
	{
		layout.block_at.push_back(data_at);
		data_at += block.size() + (block.size() & 1);
	}
	return layout;
}

struct table_row
{
	std::uint32_t tag;
	std::uint32_t type;
	std::uint32_t count;
	std::vector<std::uint8_t> inline_data;
	std::size_t at;
};

// the table by tag, as the format asks
std::vector<table_row> table_rows(tiff const &Tiff, std::vector<entry> const &Entries, std::size_t const Blocks, tiff_layout const &Layout)
{
	std::vector<table_row> rows;
	for (std::size_t i = 0; i < Entries.size(); ++i)
		rows.emplace_back(Entries[i].tag, Entries[i].type, Entries[i].count, Entries[i].data, Layout.places[i]);
	if (Tiff.strips)
		rows.push_back({Layout.strips_tag, 4, static_cast<std::uint32_t>(Blocks), {}, Layout.blocks_table});
	else
		rows.push_back({999, 4, 1, {}, 0});
	if (Tiff.counts)
		rows.push_back({Layout.counts_tag, 4, static_cast<std::uint32_t>(Blocks), {}, Layout.counts_table});
	std::ranges::sort(rows, {}, &table_row::tag);
	return rows;
}

void write_row(writer &Out, table_row const &Item, tiff const &Tiff, std::vector<std::vector<std::uint8_t>> const &Blocks, tiff_layout const &Layout)
{
	Out.u16(Item.tag);
	Out.u16(Item.type);
	Out.u32(Item.count);
	if (Item.inline_data.empty() || Item.inline_data.size() > 4)
	{
		if (Item.inline_data.empty() && Item.tag != Layout.strips_tag && Item.tag != Layout.counts_tag)
			Out.u32(0);
		else if (Item.inline_data.empty() && Blocks.size() == 1)
			Out.u32(static_cast<std::uint32_t>(Item.tag == Layout.strips_tag ? Layout.block_at[0] : Blocks[0].size() - static_cast<std::size_t>(Tiff.declared_short)));
		else
			Out.u32(static_cast<std::uint32_t>(Item.at));
	}
	else
	{
		for (std::size_t i = 0; i < 4; ++i)
			Out.u8(i < Item.inline_data.size() ? Item.inline_data[i] : 0);
	}
}

// the data of the entries too long for the table
void write_entry_data(writer &Out, std::vector<entry> const &Entries)
{
	for (auto const &item : Entries)
	{
		if (item.data.size() <= 4)
			continue;
		for (auto const byte : item.data)
			Out.u8(byte);
		if (item.data.size() & 1)
			Out.u8(0);
	}
}

// the places and the lengths of the blocks, and the blocks
void write_blocks(writer &Out, tiff const &Tiff, std::vector<std::vector<std::uint8_t>> const &Blocks, tiff_layout const &Layout)
{
	for (std::size_t i = 0; i < Blocks.size(); ++i)
		Out.u32(static_cast<std::uint32_t>(Layout.block_at[i]));
	for (auto const &block : Blocks)
		Out.u32(static_cast<std::uint32_t>(block.size() - static_cast<std::size_t>(Tiff.declared_short)));
	for (auto const &block : Blocks)
	{
		for (auto const byte : block)
			Out.u8(byte);
		if (block.size() & 1)
			Out.u8(0);
	}
}

std::vector<std::uint8_t> make_tiff(tiff const &Tiff)
{
	bool const little{Tiff.little};
	auto const blocks{picture_blocks(Tiff)};
	// the entries: the long ones outside of the table go after the blocks
	auto const entries{tiff_entries(Tiff)};
	auto const layout{lay_out(Tiff, entries, blocks)};
	writer out{little};
	out.u8(little ? 'I' : 'M');
	out.u8(little ? 'I' : 'M');
	out.u16(42);
	out.u32(8);
	out.u16(static_cast<std::uint32_t>(layout.table_entries));
	for (auto const &item : table_rows(Tiff, entries, blocks.size(), layout))
		write_row(out, item, Tiff, blocks, layout);
	out.u32(0);
	write_entry_data(out, entries);
	write_blocks(out, Tiff, blocks, layout);
	auto result{std::move(out.bytes())};
	result.resize(result.size() - std::min<std::size_t>(result.size(), static_cast<std::size_t>(Tiff.truncate)));
	if (Tiff.keep > 0 && Tiff.keep < result.size())
		result.resize(Tiff.keep);
	return result;
}

// ---------------------------------------------------------------------------------------------

std::string rounded_values(std::vector<float> const &Values)
{
	std::string text;
	for (auto const value : Values)
		text += std::isnan(value) ? " nan" : std::format(" {:.2f}", std::round(value * 100.0) / 100.0 + 0.0);
	return text;
}

struct terrain_answer
{
	bool ok;
	std::string error;
	std::string values;
};

// the heights the terrain source gives for an area of 6 x 6 pixels of a metre, the north-west corner of it at 500000, 400000 (PUWG 1992)
terrain_answer ask_terrain(std::string const &Options, std::vector<std::uint8_t> const &File, float const Start = -101.f)
{
	std::string const url{"https://source.invalid/terrain.tif"};
	write_sources("terrain case wcs crs=2180 offset=0 url=" + url + " " + Options + "\n");
	write_bytes(cached("case", url, ".tif"), File);
	editor_http::client client;
	std::vector heights(36, Start);
	std::string error;
	auto const ok{editor_foreign::terrain(client, 500000.0, 400000.0, 1.0, 6, 6, heights, -100.f, error, [] { return false; })};
	return {ok, error, rounded_values(heights)};
}


struct scenario
{
	std::string name;
	std::string options;
	std::vector<std::uint8_t> file;
};

template <typename Change>
tiff changed(Change const &Modify)
{
	tiff result;
	Modify(result);
	return result;
}

double with_holes(int const C, int const R)
{
	if (C == 3 && R == 4)
		return -9999.0;
	if (C == 6 && R == 6)
		return 0.0;
	if (C == 7 && R == 4)
		return 1e31;
	if (C == 4 && R == 8)
		return std::numeric_limits<double>::infinity();
	if (C == 8 && R == 3)
		return 150.0;
	return 100.0 + 2.0 * C + 3.0 * R;
}

std::vector<scenario> terrain_scenarios()
{
	std::vector<scenario> list;
	auto const add = [&list](std::string const &Name, tiff const &Tiff, std::string const &Options = {}) { list.emplace_back(Name, Options, make_tiff(Tiff)); };
	add("float32 in strips", tiff{});
	add("float32 big endian", changed([](tiff &T) { T.little = false; }));
	add("float64", changed([](tiff &T) { T.bits = 64; }));
	add("float64 big endian", changed([](tiff &T) {
		T.bits = 64;
		T.little = false;
	}));
	add("signed 16", changed([](tiff &T) {
		T.bits = 16;
		T.format = 2;
	}));
	add("signed 32", changed([](tiff &T) {
		T.bits = 32;
		T.format = 2;
	}));
	add("unsigned 16", changed([](tiff &T) {
		T.bits = 16;
		T.format = 1;
	}));
	add("unsigned 32 big endian", changed([](tiff &T) {
		T.bits = 32;
		T.format = 1;
		T.little = false;
	}));
	add("signed 16 big endian negative", changed([](tiff &T) {
		T.bits = 16;
		T.format = 2;
		T.little = false;
		T.value = [](int const C, int const R) { return -300.0 + 2.0 * C + 3.0 * R; };
	}));
	add("tiles", changed([](tiff &T) { T.tiled = true; }));
	add("tiles big endian float64", changed([](tiff &T) {
		T.tiled = true;
		T.little = false;
		T.bits = 64;
	}));
	add("tiles of 5", changed([](tiff &T) {
		T.tiled = true;
		T.tile = 5;
	}));
	add("deflated strips", changed([](tiff &T) { T.compression = 8; }));
	add("deflated strips (old code)", changed([](tiff &T) { T.compression = 32946; }));
	add("deflated tiles", changed([](tiff &T) {
		T.compression = 8;
		T.tiled = true;
	}));
	add("one strip", changed([](tiff &T) { T.rows = 12; }));
	add("strip a row", changed([](tiff &T) { T.rows = 1; }));
	add("strips of 7 rows", changed([](tiff &T) { T.rows = 7; }));
	add("no lengths of the strips", changed([](tiff &T) { T.counts = false; }));
	add("no lengths of the strips, deflated", changed([](tiff &T) {
		T.counts = false;
		T.compression = 8;
	}));
	add("no lengths of the tiles", changed([](tiff &T) {
		T.counts = false;
		T.tiled = true;
	}));
	add("more strips than the picture has", changed([](tiff &T) { T.extra = 3; }));
	add("more tiles than the picture has", changed([](tiff &T) {
		T.extra = 2;
		T.tiled = true;
	}));
	add("strips declared shorter", changed([](tiff &T) { T.declared_short = 4; }));
	add("tiles declared shorter", changed([](tiff &T) {
		T.declared_short = 4;
		T.tiled = true;
	}));
	add("deflated blocks a pixel short", changed([](tiff &T) {
		T.compression = 8;
		T.underfull = true;
	}));
	add("deflated blocks spoiled", changed([](tiff &T) {
		T.compression = 8;
		T.damage = true;
	}));
	add("file cut short", changed([](tiff &T) { T.truncate = 100; }));
	add("file cut in the last tile", changed([](tiff &T) {
		T.truncate = 100;
		T.tiled = true;
	}));
	add("entries of every size", changed([](tiff &T) { T.junk = true; }));
	add("entries of every size, big endian", changed([](tiff &T) {
		T.junk = true;
		T.little = false;
	}));
	add("no strips nor tiles", changed([](tiff &T) { T.strips = false; }));
	add("tiles of no size", changed([](tiff &T) {
		T.tiled = true;
		T.tile = 0;
	}));
	add("compressed with LZW", changed([](tiff &T) { T.compression = 5; }));
	add("predictor", changed([](tiff &T) { T.predictor = 2; }));
	add("planes apart", changed([](tiff &T) { T.planar = 2; }));
	add("two samples", changed([](tiff &T) { T.samples = 2; }));
	add("colour as terrain", changed([](tiff &T) { T.samples = 3; }));
	add("colour with alpha as terrain", changed([](tiff &T) { T.samples = 4; }));
	add("8 bit heights", changed([](tiff &T) {
		T.bits = 8;
		T.format = 1;
	}));
	add("16 bit floats", changed([](tiff &T) {
		T.bits = 16;
		T.format = 3;
	}));
	add("64 bit unsigned", changed([](tiff &T) {
		T.bits = 64;
		T.format = 1;
	}));
	add("no width", changed([](tiff &T) { T.width = 0; }));
	add("no height", changed([](tiff &T) { T.height = 0; }));
	add("a picture too wide", changed([](tiff &T) { T.width = 16385; T.rows = 1; T.height = 1; }));
	add("a picture too high", changed([](tiff &T) { T.height = 16385; T.width = 1; T.rows = 16385; }));
	add("the biggest side taken", changed([](tiff &T) { T.width = 16384; T.height = 1; T.rows = 1; T.value = [](int, int) { return 100.0; }; }));
	add("placed by a matrix", changed([](tiff &T) { T.placed = tiff::placement::matrix; }));
	add("placed by a matrix turned the other way", changed([](tiff &T) {
		T.placed = tiff::placement::matrix;
		T.flipped = true;
	}));
	add("not placed", changed([](tiff &T) { T.placed = tiff::placement::none; }));
	add("scale with no tie point", changed([](tiff &T) { T.scale_only = true; }));
	add("tie point of another pixel", changed([](tiff &T) {
		T.tie_column = 3;
		T.tie_row = 2;
		T.x = 500001.0;
		T.y = 400004.0;
	}));
	add("a pixel of no size", changed([](tiff &T) { T.step = 0.0; }));
	add("a pixel of negative size", changed([](tiff &T) { T.step = -1.0; }));
	add("a pixel of two metres", changed([](tiff &T) {
		T.step = 2.0;
		T.x = 499996.0;
		T.y = 400004.0;
	}));
	add("a pixel of a half metre", changed([](tiff &T) {
		T.step = 0.5;
		T.width = 24;
		T.height = 24;
		T.x = 499999.0;
		T.y = 400001.0;
	}));
	add("a place beside the grid", changed([](tiff &T) {
		T.x = 600000.0;
		T.y = 500000.0;
	}));
	add("a place half over the grid", changed([](tiff &T) {
		T.x = 500003.0;
		T.y = 400002.0;
	}));
	add("holes, nodata of the file", changed([](tiff &T) {
		T.value = with_holes;
		T.nodata = "-9999";
	}));
	add("holes, nodata of the source", changed([](tiff &T) { T.value = with_holes; }), "nodata=150");
	add("holes, both", changed([](tiff &T) {
		T.value = with_holes;
		T.nodata = "-9999";
	}), "nodata=150");
	add("holes, nodata given as nonsense", changed([](tiff &T) {
		T.value = with_holes;
		T.nodata = "nan";
	}));
	add("holes, nodata not a number", changed([](tiff &T) {
		T.value = with_holes;
		T.nodata = "none";
	}));
	add("holes, nodata of the file as a number with a fraction", changed([](tiff &T) {
		T.value = with_holes;
		T.nodata = "-9999.5";
	}));
	add("holes in 16 bits", changed([](tiff &T) {
		T.value = with_holes;
		T.bits = 16;
		T.format = 2;
		T.nodata = "-32768";
	}));
	add("constant heights", changed([](tiff &T) { T.value = [](int, int) { return 12.5; }; }));
	add("compression 0 is none", changed([](tiff &T) { T.compression = 0; }));
	add("a matrix of four numbers", changed([](tiff &T) {
		T.placed = tiff::placement::matrix;
		T.short_matrix = true;
	}));
	for (std::size_t const keep : {4u, 10u, 60u, 214u, 260u, 400u})
		add(std::format("file of {} bytes", keep), changed([keep](tiff &T) { T.keep = keep; }));
	add("colour of 8 bits as terrain", changed([](tiff &T) {
		T.samples = 3;
		T.format = 1;
		T.bits = 8;
	}));
	add("colour with alpha of 8 bits as terrain", changed([](tiff &T) {
		T.samples = 4;
		T.format = 1;
		T.bits = 8;
	}));
	add("colour in tiles as terrain", changed([](tiff &T) {
		T.samples = 3;
		T.format = 1;
		T.bits = 8;
		T.tiled = true;
	}));
	return list;
}

// the sum of the text of an answer
std::uint64_t hash_of(std::string const &Text)
{
	std::uint64_t hash{14695981039346656037ULL};
	for (unsigned char const letter : Text)
	{
		hash ^= letter;
		hash *= 1099511628211ULL;
	}
	return hash;
}

// ---------------------------------------------------------------------------------------------
// imagery and the tiles of the world-wide services

using files_t = std::vector<std::pair<fs::path, std::vector<std::uint8_t>>>;

std::vector<std::uint8_t> png(int const Size, int const Seed, int const Width = 0)
{
	auto const width{Width > 0 ? Width : Size};
	std::vector<std::uint8_t> pixels;
	for (int y = 0; y < Size; ++y)
		for (int x = 0; x < width; ++x)
		{
			pixels.push_back(static_cast<std::uint8_t>(40 + Seed * 7 + x * 20));
			pixels.push_back(static_cast<std::uint8_t>(60 + y * 25));
			pixels.push_back(static_cast<std::uint8_t>(200 - Seed * 9));
			pixels.push_back(static_cast<std::uint8_t>(Seed % 5 == 4 ? 128 : 255));
		}
	std::vector<std::uint8_t> result;
	stbi_write_png_to_func(
	    [](void *Context, void *Data, int Length) {
		    auto &bytes{*static_cast<std::vector<std::uint8_t> *>(Context)};
		    bytes.insert(bytes.end(), static_cast<std::uint8_t *>(Data), static_cast<std::uint8_t *>(Data) + Length);
	    },
	    &result, width, Size, 4, pixels.data(), width * 4);
	return result;
}

// the tiles of a level of an XYZ service: every one of them, a picture of Size pixels each, the ones named in Odd made otherwise
files_t tiles_of(fs::path const &Name, int const Zoom, int const Size, std::vector<std::pair<std::pair<int, int>, std::vector<std::uint8_t>>> const &Odd = {})
{
	files_t files;
	// the ones around the place the grids of the tests are at (tile_corner)
	auto const centre_x{static_cast<int>(std::round((22.5 / 360.0 + 0.5) * (1 << Zoom)))};
	auto const centre_y{static_cast<int>(std::round((0.5 - std::log(std::tan(std::numbers::pi / 4.0 + 49.6 * std::numbers::pi / 360.0)) / (2.0 * std::numbers::pi)) * (1 << Zoom)))};
	for (int tx = centre_x - 3; tx <= centre_x + 3; ++tx)
		for (int ty = centre_y - 3; ty <= centre_y + 3; ++ty)
		{
			auto const path{editor_foreign::terrain_cache() / Name / std::to_string(Zoom) / std::to_string(tx) / std::format("{}.img", ty)};
			auto const odd{std::ranges::find_if(Odd, [&](auto const &Item) { return Item.first == std::pair{tx, ty}; })};
			files.emplace_back(path, odd != Odd.end() ? odd->second : png(Size, tx * 3 + ty));
		}
	return files;
}

std::string bytes_text(std::vector<std::uint8_t> const &Values)
{
	std::string text;
	for (auto const value : Values)
		text += std::format(" {}", static_cast<int>(value));
	return text;
}

struct imagery_answer
{
	bool ok;
	std::string error;
	std::string values;
};

// the imagery of the area of 6 x 6 pixels with the north-west corner at West, North
imagery_answer ask_ortho(std::string const &Sources, files_t const &Files, double const West = 500000.0, double const North = 400000.0)
{
	write_sources(Sources);
	for (auto const &[path, data] : Files)
		write_bytes(path, data);
	editor_http::client client;
	std::vector<std::uint8_t> rgba;
	std::string error;
	auto const ok{editor_foreign::ortho(client, {West, North - 6.0, West + 6.0, North}, 6, rgba, editor_foreign::terrain_cache(), error, [] { return false; })};
	return {ok, error, bytes_text(rgba)};
}

struct source_files
{
	std::string name;
	std::string options;
	files_t files;
};

std::vector<scenario> imagery_scenarios()
{
	std::vector<scenario> list;
	auto const add = [&list](std::string const &Name, tiff const &Tiff) { list.emplace_back(Name, "", make_tiff(Tiff)); };
	auto const rgb = [](tiff &T) {
		T.samples = 3;
		T.format = 1;
		T.bits = 8;
	};
	auto const rgba = [](tiff &T) {
		T.samples = 4;
		T.format = 1;
		T.bits = 8;
	};
	add("rgb strips", changed(rgb));
	add("rgba strips", changed(rgba));
	add("rgb big endian", changed([&rgb](tiff &T) {
		rgb(T);
		T.little = false;
	}));
	add("rgba tiles", changed([&rgba](tiff &T) {
		rgba(T);
		T.tiled = true;
	}));
	add("rgb deflated", changed([&rgb](tiff &T) {
		rgb(T);
		T.compression = 8;
	}));
	add("rgba deflated tiles", changed([&rgba](tiff &T) {
		rgba(T);
		T.compression = 32946;
		T.tiled = true;
	}));
	add("rgb with the matrix", changed([&rgb](tiff &T) {
		rgb(T);
		T.placed = tiff::placement::matrix;
	}));
	add("rgb not placed", changed([&rgb](tiff &T) {
		rgb(T);
		T.placed = tiff::placement::none;
	}));
	add("rgb cut short", changed([&rgb](tiff &T) {
		rgb(T);
		T.truncate = 60;
	}));
	add("rgb of 16 bits", changed([&rgb](tiff &T) {
		rgb(T);
		T.bits = 16;
	}));
	add("rgba with transparent columns", changed([&rgba](tiff &T) {
		rgba(T);
		T.clear_columns = 5;
	}));
	add("rgba all transparent", changed([&rgba](tiff &T) {
		rgba(T);
		T.clear_columns = 99;
	}));
	add("rgb as floats", changed([&rgb](tiff &T) {
		rgb(T);
		T.format = 3;
	}));
	add("heights as imagery", tiff{});
	add("a pixel beside the picture", changed([&rgba](tiff &T) {
		rgba(T);
		T.x = 500003.0;
		T.y = 400003.0;
	}));
	add("a coarse picture", changed([&rgba](tiff &T) {
		rgba(T);
		T.step = 2.0;
		T.x = 499996.0;
		T.y = 400004.0;
	}));
	return list;
}

imagery_answer ask_imagery(scenario const &Item)
{
	std::string const url{"https://source.invalid/imagery.tif"};
	return ask_ortho("ortho case wcs crs=2180 url=" + url + " " + Item.options + "\n", {{cached("case", url, ".img"), Item.file}});
}


// the corner of four tiles of an XYZ service at Zoom, as a place of the grid of 6 x 6 m: its north-west corner
void tile_corner(int const Zoom, double &West, double &North)
{
	auto const world{2.0 * std::numbers::pi * 6378137.0};
	auto const size{world / (1 << Zoom)};
	double east{0.0};
	double north{0.0};
	// the tile boundaries nearest to 22.5 degrees east, 49.6 degrees north
	auto const x{-world / 2.0 + std::round((22.5 / 360.0 + 0.5) * (1 << Zoom)) * size};
	auto const y{world / 2.0 - std::round((0.5 - std::log(std::tan(std::numbers::pi / 4.0 + 49.6 * std::numbers::pi / 360.0)) / (2.0 * std::numbers::pi)) * (1 << Zoom)) * size};
	REQUIRE(editor_foreign::to_puwg(3857, x, y, east, north));
	West = east - 3.0;
	North = north + 3.0;
}

struct tile_case
{
	std::string name;
	std::string source; // the options of the line of the source
	files_t files;
	bool terrain{false};
	bool stop{false};
	int zoom{5};
	int pixels{6};
	int rows{6}; // of the grid of the heights
	double pixel{1.0}; // of the heights, metres
	std::vector<int> window; // the levels of which the tiles around the middle of the grid are made
};

std::vector<tile_case> tile_cases()
{
	std::vector<tile_case> list;
	auto const corner = [](int const Zoom, int const Dx, int const Dy) {
		// the tile to the south-east of the corner (Dx = Dy = 0) and the ones around it
		auto const count{1 << Zoom};
		auto const tx{static_cast<int>(std::round((22.5 / 360.0 + 0.5) * count)) + Dx};
		auto const ty{static_cast<int>(std::round((0.5 - std::log(std::tan(std::numbers::pi / 4.0 + 49.6 * std::numbers::pi / 360.0)) / (2.0 * std::numbers::pi)) * count)) + Dy};
		return std::pair{tx, ty};
	};
	auto const [x0, y0] = corner(5, 0, 0);
	auto const odd = [&](int const Dx, int const Dy, std::vector<std::uint8_t> const &Data) { return std::pair{std::pair{x0 + Dx, y0 + Dy}, Data}; };
	std::string const line{"zoom=5 url=https://tiles.invalid/{z}/{x}/{y}.png"};
	list.emplace_back("all tiles", line, tiles_of("case", 5, 4));
	list.emplace_back("a tile empty", line, tiles_of("case", 5, 4, {odd(-1, -1, {})}));
	list.emplace_back("every tile empty", line, tiles_of("case", 5, 4, {odd(-1, -1, {}), odd(0, -1, {}), odd(-1, 0, {}), odd(0, 0, {})}));
	std::vector<std::uint8_t> garbage{0x89, 'P', 'N', 'G', 1, 2, 3, 4, 5, 6, 7, 8};
	list.emplace_back("a tile spoiled", line, tiles_of("case", 5, 4, {odd(0, -1, garbage)}));
	list.emplace_back("a tile not square", line, tiles_of("case", 5, 4, {odd(-1, 0, png(4, 1, 6))}));
	list.emplace_back("a tile of another size", line, tiles_of("case", 5, 4, {odd(0, 0, png(8, 2))}));
	list.emplace_back("the first tile bigger", line, tiles_of("case", 5, 4, {odd(-1, -1, png(8, 2))}));
	list.emplace_back("the tiles bigger than any", line, tiles_of("case", 5, 8));
	{
		auto stop{tile_case{"a tile missing and the transfer given up", line, tiles_of("case", 5, 4, {})}};
		stop.stop = true;
		stop.files.clear();
		list.push_back(stop);
	}
	// the grid over more tiles than are asked for at once
	{
		tile_case big{"a grid over more tiles than are asked for at once", "encoding=terrarium zoom=20 url=https://tiles.invalid/{z}/{x}/{y}.png", {}, true};
		big.zoom = 5;
		big.pixel = 100.0;
		big.window = {18};
		list.push_back(big);
	}
	// terrain tiles
	list.emplace_back("terrarium", "encoding=terrarium zoom=5 url=https://tiles.invalid/{z}/{x}/{y}.png", tiles_of("case", 5, 4), true);
	list.emplace_back("terrarium, a tile empty", "encoding=terrarium zoom=5 url=https://tiles.invalid/{z}/{x}/{y}.png", tiles_of("case", 5, 4, {odd(-1, -1, {})}), true);
	list.emplace_back("terrain tiles not terrarium", "zoom=5 url=https://tiles.invalid/{z}/{x}/{y}.png", tiles_of("case", 5, 4), true);
	list.emplace_back("terrarium, a tile of another size", "encoding=terrarium zoom=5 url=https://tiles.invalid/{z}/{x}/{y}.png", tiles_of("case", 5, 4, {odd(0, 0, png(8, 2))}), true);
	list.emplace_back("terrarium, a tile spoiled", "encoding=terrarium zoom=5 url=https://tiles.invalid/{z}/{x}/{y}.png", tiles_of("case", 5, 4, {odd(0, 0, garbage)}), true);
	return list;
}

struct tile_answer
{
	bool ok;
	std::string error;
	std::string values;
};

tile_answer ask_tiles(tile_case const &Case)
{
	double west{0.0};
	double north{0.0};
	tile_corner(Case.zoom, west, north);
	auto const kind{Case.terrain ? "terrain" : "ortho"};
	write_sources(std::format("{} case xyz {}\n", kind, Case.source));
	auto files{Case.files};
	// every tile around the middle of the grid, at the levels it is taken at
	{
		for (int level : Case.window)
			for (int dx = -7; dx <= 7; ++dx)
				for (int dy = -7; dy <= 7; ++dy)
				{
					auto const world{2.0 * std::numbers::pi * 6378137.0};
					double mx{0.0};
					double my{0.0};
					REQUIRE(editor_foreign::from_puwg(3857, west + Case.pixels * Case.pixel * 0.5, north - Case.rows * Case.pixel * 0.5, mx, my));
					auto const tx{static_cast<int>(std::floor((mx + world / 2.0) / (world / (1 << level)))) + dx};
					auto const ty{static_cast<int>(std::floor((world / 2.0 - my) / (world / (1 << level)))) + dy};
					files.emplace_back(editor_foreign::terrain_cache() / "case" / std::to_string(level) / std::to_string(tx) / std::format("{}.img", ty), png(4, dx + dy + 20));
				}
	}
	for (auto const &[path, data] : files)
		write_bytes(path, data);
	editor_http::client client;
	std::function<bool()> const stop{[&Case] { return Case.stop; }};
	std::string error;
	if (Case.terrain)
	{
		std::vector heights(static_cast<std::size_t>(Case.pixels) * Case.rows, -101.f);
		auto const ok{editor_foreign::terrain(client, west, north, Case.pixel, Case.pixels, Case.rows, heights, -100.f, error, stop)};
		return {ok, error, rounded_values(heights)};
	}
	std::vector<std::uint8_t> rgba;
	auto const ok{editor_foreign::ortho(client, {west, north - Case.pixels, west + Case.pixels, north}, Case.pixels, rgba, editor_foreign::terrain_cache(), error, stop)};
	return {ok, error, bytes_text(rgba)};
}


// ---------------------------------------------------------------------------------------------
// the heights which are there already, and what the sources add to them

enum class given
{
	none,
	everything,
	left_half,
	top,
	corner,
	all_but_one,
	odd_values,
	nothing_at_all // not even the grid
};

// the odd values: no number, the value of nothing, an infinite one and the ground, one after another
float odd_value(int const Column, int const Row, float const Ground)
{
	switch ((Column + Row) % 4)
	{
	case 0:
		return std::numeric_limits<float>::quiet_NaN();
	case 1:
		return -100.f;
	case 2:
		return std::numeric_limits<float>::infinity();
	default:
		return Ground;
	}
}

// the height at Column and Row which is there already: the Ground, or -101 where there is none
float given_value(given const Given, int const Column, int const Row, float const Ground)
{
	using enum given;
	switch (Given)
	{
	case everything:
		return Ground;
	case left_half:
		return Column < 3 ? Ground : -101.f;
	case top:
		return Row < 2 ? Ground : -101.f;
	case corner:
		return Column == 0 && Row == 0 ? Ground : -101.f;
	case all_but_one:
		return Column == 3 && Row == 3 ? -101.f : Ground;
	case odd_values:
		return odd_value(Column, Row, Ground);
	default:
		return -101.f;
	}
}

std::vector<float> heights_given(given const Given)
{
	if (Given == given::nothing_at_all)
		return {};
	std::vector heights(36, -101.f);
	for (int row = 0; row < 6; ++row)
		for (int column = 0; column < 6; ++column)
		{
			auto const ground{200.f + static_cast<float>(column) + 0.5f * static_cast<float>(row)};
			heights[static_cast<std::size_t>(row) * 6 + column] = given_value(Given, column, row, ground);
		}
	return heights;
}

std::string source_url(std::string const &Name)
{
	return "https://source.invalid/" + Name + ".tif";
}

struct fill_case
{
	std::string name;
	std::string sources;
	files_t files;
	given start;
};

fill_case fill(std::string const &Name, given const Start, std::vector<std::pair<std::string, std::vector<std::uint8_t>>> const &Sources, std::string const &Options = "offset=0")
{
	fill_case result{Name, {}, {}, Start};
	int priority{10};
	for (auto const &[name, data] : Sources)
	{
		result.sources += std::format("terrain {} wcs crs=2180 priority={} url={} {}\n", name, priority, source_url(name), Options);
		result.files.emplace_back(cached(name, source_url(name), ".tif"), data);
		priority += 10;
	}
	return result;
}

std::vector<fill_case> fill_cases()
{
	std::vector<fill_case> list;
	auto const base{make_tiff(tiff{})};
	auto const holes{make_tiff(changed([](tiff &T) { T.value = with_holes; }))};
	auto const beside{make_tiff(changed([](tiff &T) { T.x = 500003.0; }))};
	auto const other{make_tiff(changed([](tiff &T) { T.value = [](int const C, int const R) { return 300.0 + C - R; }; }))};
	std::vector<std::uint8_t> const spoiled{'I', 'I', 42, 0, 8, 0, 0, 0, 0, 0, 0, 0};
	list.push_back(fill("everything there already", given::everything, {{"a", base}}));
	list.push_back(fill("no sources", given::none, {}));
	list.push_back(fill("the whole grid from one source", given::none, {{"a", base}}));
	list.push_back(fill("a grid of no size given", given::nothing_at_all, {{"a", base}}));
	list.push_back(fill("the left half there, no blending", given::left_half, {{"a", base}}, "offset=0 blend=0"));
	list.push_back(fill("the left half there, blended", given::left_half, {{"a", base}}));
	list.push_back(fill("the left half there, shifted by 5", given::left_half, {{"a", base}}, "offset=5 blend=0"));
	list.push_back(fill("the left half there, a shift of its own", given::left_half, {{"auto-left", base}}, "offset=auto"));
	list.push_back(fill("the top there, a shift of its own", given::top, {{"auto-top", base}}, "offset=auto blend=3"));
	list.push_back(fill("the corner there", given::corner, {{"a", base}}));
	list.push_back(fill("the corner there, a shift of its own", given::corner, {{"auto-corner", base}}, "offset=auto"));
	list.push_back(fill("all but one there", given::all_but_one, {{"a", base}}));
	list.push_back(fill("all but one there, a shift of its own", given::all_but_one, {{"auto-one", base}}, "offset=auto blend=2"));
	list.push_back(fill("all but one there, a source with holes", given::all_but_one, {{"a", holes}}));
	list.push_back(fill("the left half there, a source with holes", given::left_half, {{"a", holes}}));
	list.push_back(fill("the top there, a source with holes, a shift of its own", given::top, {{"auto-holes", holes}}, "offset=auto"));
	list.push_back(fill("nothing there, a source with holes", given::none, {{"a", holes}}));
	list.push_back(fill("odd values there", given::odd_values, {{"a", base}}));
	list.push_back(fill("odd values there, a shift of its own", given::odd_values, {{"auto-odd", base}}, "offset=auto"));
	list.push_back(fill("a source over half of it, the other one the rest", given::none, {{"a", beside}, {"b", other}}));
	list.push_back(fill("a source over half of it, then one for the rest with the half there", given::left_half, {{"a", beside}, {"b", other}}));
	list.push_back(fill("the first source gives it all, the second is left alone", given::none, {{"a", base}, {"b-never-asked", {}}}));
	list.push_back(fill("the first source has nothing there", given::none, {{"a", {}}, {"b", other}}));
	list.push_back(fill("the first source is no GeoTIFF", given::none, {{"a", spoiled}, {"b", other}}));
	list.push_back(fill("no source is a GeoTIFF", given::none, {{"a", spoiled}, {"b", spoiled}}));
	list.push_back(fill("every source has nothing there", given::none, {{"a", {}}, {"b", {}}}));
	{
		auto narrow{fill("a source of another area", given::none, {{"a", base}})};
		narrow.sources = std::format("terrain a wcs crs=2180 priority=10 area=-10,-10,-9,-9 url={} offset=0\n", source_url("a"));
		list.push_back(narrow);
	}
	return list;
}

struct fill_answer
{
	bool ok;
	std::string error;
	std::string values;
};

fill_answer run_fill(fill_case const &Case)
{
	write_sources(Case.sources);
	for (auto const &[path, data] : Case.files)
		write_bytes(path, data);
	editor_http::client client;
	auto heights{heights_given(Case.start)};
	std::string error;
	auto const ok{editor_foreign::terrain(client, 500000.0, 400000.0, 1.0, 6, 6, heights, -100.f, error, [] { return false; })};
	return {ok, error, rounded_values(heights)};
}


// ---------------------------------------------------------------------------------------------
// what the unmodified code gives: a head of the answer and a hash of all of it

struct expectation
{
	char const *name;
	bool ok;
	char const *error;
	char const *start;
	std::uint64_t hash;
};

template <typename Cases, typename Table, typename Run> void check_table(Cases const &Items, Table const &Golden, Run const &Ask)
{
	REQUIRE(Items.size() == std::size(Golden));
	for (std::size_t index = 0; index < Items.size(); ++index)
	{
		auto const &item{Items[index]};
		auto const &golden{Golden[index]};
		CAPTURE(item.name);
		REQUIRE(item.name == std::string{golden.name});
		scratch_folder folder;
		auto const answer{Ask(item)};
		CHECK(answer.ok == golden.ok);
		CHECK(answer.error == std::string{golden.error});
		CHECK(answer.values.substr(0, 40) == std::string{golden.start});
		CHECK(hash_of(answer.values) == golden.hash);
	}
}

auto const terrain_golden = std::to_array<expectation>({
	{"float32 in strips", true, "", " 110.00 112.00 114.00 116.00 118.00 120.", 0x4e3ea283e876365cULL},
	{"float32 big endian", true, "", " 110.00 112.00 114.00 116.00 118.00 120.", 0x4e3ea283e876365cULL},
	{"float64", true, "", " 110.00 112.00 114.00 116.00 118.00 120.", 0x4e3ea283e876365cULL},
	{"float64 big endian", true, "", " 110.00 112.00 114.00 116.00 118.00 120.", 0x4e3ea283e876365cULL},
	{"signed 16", true, "", " 110.00 112.00 114.00 116.00 118.00 120.", 0x4e3ea283e876365cULL},
	{"signed 32", true, "", " 110.00 112.00 114.00 116.00 118.00 120.", 0x4e3ea283e876365cULL},
	{"unsigned 16", true, "", " 110.00 112.00 114.00 116.00 118.00 120.", 0x4e3ea283e876365cULL},
	{"unsigned 32 big endian", true, "", " 110.00 112.00 114.00 116.00 118.00 120.", 0x4e3ea283e876365cULL},
	{"signed 16 big endian negative", true, "", " -290.00 -288.00 -286.00 -284.00 -282.00", 0x01baf4b4cb72be60ULL},
	{"tiles", true, "", " 110.00 112.00 114.00 116.00 118.00 120.", 0x4e3ea283e876365cULL},
	{"tiles big endian float64", true, "", " 110.00 112.00 114.00 116.00 118.00 120.", 0x4e3ea283e876365cULL},
	{"tiles of 5", true, "", " 110.00 112.00 114.00 116.00 118.00 120.", 0x4e3ea283e876365cULL},
	{"deflated strips", true, "", " 110.00 112.00 114.00 116.00 118.00 120.", 0x4e3ea283e876365cULL},
	{"deflated strips (old code)", true, "", " 110.00 112.00 114.00 116.00 118.00 120.", 0x4e3ea283e876365cULL},
	{"deflated tiles", true, "", " 110.00 112.00 114.00 116.00 118.00 120.", 0x4e3ea283e876365cULL},
	{"one strip", true, "", " 110.00 112.00 114.00 116.00 118.00 120.", 0x4e3ea283e876365cULL},
	{"strip a row", true, "", " 110.00 112.00 114.00 116.00 118.00 120.", 0x4e3ea283e876365cULL},
	{"strips of 7 rows", true, "", " 110.00 112.00 114.00 116.00 118.00 120.", 0x4e3ea283e876365cULL},
	{"no lengths of the strips", true, "", " 110.00 112.00 114.00 116.00 118.00 120.", 0x4e3ea283e876365cULL},
	{"no lengths of the strips, deflated", false, "case: the terrain of case isn't a GeoTIFF this can read", " -101.00 -101.00 -101.00 -101.00 -101.00", 0x56394a4d52870525ULL},
	{"no lengths of the tiles", false, "case: the terrain of case isn't a GeoTIFF this can read", " -101.00 -101.00 -101.00 -101.00 -101.00", 0x56394a4d52870525ULL},
	{"more strips than the picture has", true, "", " 110.00 112.00 114.00 116.00 118.00 120.", 0x4e3ea283e876365cULL},
	{"more tiles than the picture has", true, "", " 110.00 112.00 114.00 116.00 118.00 120.", 0x4e3ea283e876365cULL},
	{"strips declared shorter", false, "case: the terrain of case isn't a GeoTIFF this can read", " -101.00 -101.00 -101.00 -101.00 -101.00", 0x56394a4d52870525ULL},
	{"tiles declared shorter", false, "case: the terrain of case isn't a GeoTIFF this can read", " -101.00 -101.00 -101.00 -101.00 -101.00", 0x56394a4d52870525ULL},
	{"deflated blocks a pixel short", false, "case: the terrain of case isn't a GeoTIFF this can read", " -101.00 -101.00 -101.00 -101.00 -101.00", 0x56394a4d52870525ULL},
	{"deflated blocks spoiled", false, "case: the terrain of case isn't a GeoTIFF this can read", " -101.00 -101.00 -101.00 -101.00 -101.00", 0x56394a4d52870525ULL},
	{"file cut short", false, "case: the terrain of case isn't a GeoTIFF this can read", " -101.00 -101.00 -101.00 -101.00 -101.00", 0x56394a4d52870525ULL},
	{"file cut in the last tile", false, "case: the terrain of case isn't a GeoTIFF this can read", " -101.00 -101.00 -101.00 -101.00 -101.00", 0x56394a4d52870525ULL},
	{"entries of every size", true, "", " 110.00 112.00 114.00 116.00 118.00 120.", 0x4e3ea283e876365cULL},
	{"entries of every size, big endian", true, "", " 110.00 112.00 114.00 116.00 118.00 120.", 0x4e3ea283e876365cULL},
	{"no strips nor tiles", false, "case: the terrain of case isn't a GeoTIFF this can read", " -101.00 -101.00 -101.00 -101.00 -101.00", 0x56394a4d52870525ULL},
	{"tiles of no size", false, "case: the terrain of case isn't a GeoTIFF this can read", " -101.00 -101.00 -101.00 -101.00 -101.00", 0x56394a4d52870525ULL},
	{"compressed with LZW", false, "case: the terrain of case isn't a GeoTIFF this can read", " -101.00 -101.00 -101.00 -101.00 -101.00", 0x56394a4d52870525ULL},
	{"predictor", false, "case: the terrain of case isn't a GeoTIFF this can read", " -101.00 -101.00 -101.00 -101.00 -101.00", 0x56394a4d52870525ULL},
	{"planes apart", false, "case: the terrain of case isn't a GeoTIFF this can read", " -101.00 -101.00 -101.00 -101.00 -101.00", 0x56394a4d52870525ULL},
	{"two samples", false, "case: the terrain of case isn't a GeoTIFF this can read", " -101.00 -101.00 -101.00 -101.00 -101.00", 0x56394a4d52870525ULL},
	{"colour as terrain", false, "case: the terrain of case isn't a GeoTIFF this can read", " -101.00 -101.00 -101.00 -101.00 -101.00", 0x56394a4d52870525ULL},
	{"colour with alpha as terrain", false, "case: the terrain of case isn't a GeoTIFF this can read", " -101.00 -101.00 -101.00 -101.00 -101.00", 0x56394a4d52870525ULL},
	{"8 bit heights", false, "case: the terrain of case isn't a GeoTIFF this can read", " -101.00 -101.00 -101.00 -101.00 -101.00", 0x56394a4d52870525ULL},
	{"16 bit floats", false, "case: the terrain of case isn't a GeoTIFF this can read", " -101.00 -101.00 -101.00 -101.00 -101.00", 0x56394a4d52870525ULL},
	{"64 bit unsigned", false, "case: the terrain of case isn't a GeoTIFF this can read", " -101.00 -101.00 -101.00 -101.00 -101.00", 0x56394a4d52870525ULL},
	{"no width", false, "case: the terrain of case isn't a GeoTIFF this can read", " -101.00 -101.00 -101.00 -101.00 -101.00", 0x56394a4d52870525ULL},
	{"no height", false, "case: the terrain of case isn't a GeoTIFF this can read", " -101.00 -101.00 -101.00 -101.00 -101.00", 0x56394a4d52870525ULL},
	{"a picture too wide", false, "case: the terrain of case isn't a GeoTIFF this can read", " -101.00 -101.00 -101.00 -101.00 -101.00", 0x56394a4d52870525ULL},
	{"a picture too high", false, "case: the terrain of case isn't a GeoTIFF this can read", " -101.00 -101.00 -101.00 -101.00 -101.00", 0x56394a4d52870525ULL},
	{"the biggest side taken", true, "", " -101.00 -101.00 -101.00 -101.00 -101.00", 0x56394a4d52870525ULL},
	{"placed by a matrix", true, "", " 110.00 112.00 114.00 116.00 118.00 120.", 0x4e3ea283e876365cULL},
	{"placed by a matrix turned the other way", false, "case: the terrain of case isn't a GeoTIFF this can read", " -101.00 -101.00 -101.00 -101.00 -101.00", 0x56394a4d52870525ULL},
	{"not placed", false, "case: the terrain of case isn't a GeoTIFF this can read", " -101.00 -101.00 -101.00 -101.00 -101.00", 0x56394a4d52870525ULL},
	{"scale with no tie point", false, "case: the terrain of case isn't a GeoTIFF this can read", " -101.00 -101.00 -101.00 -101.00 -101.00", 0x56394a4d52870525ULL},
	{"tie point of another pixel", true, "", " 122.00 124.00 126.00 128.00 130.00 132.", 0x9f62cf8f65698023ULL},
	{"a pixel of no size", false, "case: the terrain of case isn't a GeoTIFF this can read", " -101.00 -101.00 -101.00 -101.00 -101.00", 0x56394a4d52870525ULL},
	{"a pixel of negative size", false, "case: the terrain of case isn't a GeoTIFF this can read", " -101.00 -101.00 -101.00 -101.00 -101.00", 0x56394a4d52870525ULL},
	{"a pixel of two metres", true, "", " 108.75 109.75 110.75 111.75 112.75 113.", 0x69e612c523f3fd2bULL},
	{"a pixel of a half metre", true, "", " 112.50 116.50 120.50 124.50 128.50 132.", 0x968a5cde46bdef80ULL},
	{"a place beside the grid", true, "", " -101.00 -101.00 -101.00 -101.00 -101.00", 0x56394a4d52870525ULL},
	{"a place half over the grid", true, "", " -101.00 -101.00 -101.00 106.00 108.00 1", 0x13f0bfff8edff912ULL},
	{"holes, nodata of the file", true, "", " 110.00 112.00 114.00 116.00 118.00 120.", 0x961a3a06c26b7d6bULL},
	{"holes, nodata of the source", true, "", " 110.00 112.00 114.00 116.00 118.00 120.", 0xcb15e59bd05ae323ULL},
	{"holes, both", true, "", " 110.00 112.00 114.00 116.00 118.00 120.", 0x961a3a06c26b7d6bULL},
	{"holes, nodata given as nonsense", true, "", " 110.00 112.00 114.00 116.00 118.00 120.", 0xcb15e59bd05ae323ULL},
	{"holes, nodata not a number", true, "", " 110.00 112.00 114.00 116.00 118.00 120.", 0xdddf6bcafa8bc7e2ULL},
	{"holes, nodata of the file as a number with a fraction", true, "", " 110.00 112.00 114.00 116.00 118.00 120.", 0xcb15e59bd05ae323ULL},
	{"holes in 16 bits", true, "", " 110.00 112.00 114.00 116.00 118.00 120.", 0xdb8becff14228f15ULL},
	{"constant heights", true, "", " 12.50 12.50 12.50 12.50 12.50 12.50 12.", 0xf5d31b8ddab5009dULL},
	{"compression 0 is none", true, "", " 110.00 112.00 114.00 116.00 118.00 120.", 0x4e3ea283e876365cULL},
	{"a matrix of four numbers", false, "case: the terrain of case isn't a GeoTIFF this can read", " -101.00 -101.00 -101.00 -101.00 -101.00", 0x56394a4d52870525ULL},
	{"file of 4 bytes", false, "case: the terrain of case isn't a GeoTIFF this can read", " -101.00 -101.00 -101.00 -101.00 -101.00", 0x56394a4d52870525ULL},
	{"file of 10 bytes", false, "case: the terrain of case isn't a GeoTIFF this can read", " -101.00 -101.00 -101.00 -101.00 -101.00", 0x56394a4d52870525ULL},
	{"file of 60 bytes", false, "case: the terrain of case isn't a GeoTIFF this can read", " -101.00 -101.00 -101.00 -101.00 -101.00", 0x56394a4d52870525ULL},
	{"file of 214 bytes", false, "case: the terrain of case isn't a GeoTIFF this can read", " -101.00 -101.00 -101.00 -101.00 -101.00", 0x56394a4d52870525ULL},
	{"file of 260 bytes", false, "case: the terrain of case isn't a GeoTIFF this can read", " -101.00 -101.00 -101.00 -101.00 -101.00", 0x56394a4d52870525ULL},
	{"file of 400 bytes", false, "case: the terrain of case isn't a GeoTIFF this can read", " -101.00 -101.00 -101.00 -101.00 -101.00", 0x56394a4d52870525ULL},
	{"colour of 8 bits as terrain", false, "case: the terrain of case isn't a GeoTIFF this can read", " -101.00 -101.00 -101.00 -101.00 -101.00", 0x56394a4d52870525ULL},
	{"colour with alpha of 8 bits as terrain", false, "case: the terrain of case isn't a GeoTIFF this can read", " -101.00 -101.00 -101.00 -101.00 -101.00", 0x56394a4d52870525ULL},
	{"colour in tiles as terrain", false, "case: the terrain of case isn't a GeoTIFF this can read", " -101.00 -101.00 -101.00 -101.00 -101.00", 0x56394a4d52870525ULL},
});

auto const imagery_golden = std::to_array<expectation>({
	{"rgb strips", true, "", " 110 20 20 255 112 30 20 255 114 40 20 2", 0x86f26c1fee4a2b62ULL},
	{"rgba strips", true, "", " 110 20 20 253 112 30 20 252 114 40 20 2", 0x69a78900fd84ea2aULL},
	{"rgb big endian", true, "", " 110 20 20 255 112 30 20 255 114 40 20 2", 0x86f26c1fee4a2b62ULL},
	{"rgba tiles", true, "", " 110 20 20 253 112 30 20 252 114 40 20 2", 0x69a78900fd84ea2aULL},
	{"rgb deflated", true, "", " 110 20 20 255 112 30 20 255 114 40 20 2", 0x86f26c1fee4a2b62ULL},
	{"rgba deflated tiles", true, "", " 110 20 20 253 112 30 20 252 114 40 20 2", 0x69a78900fd84ea2aULL},
	{"rgb with the matrix", true, "", " 110 20 20 255 112 30 20 255 114 40 20 2", 0x86f26c1fee4a2b62ULL},
	{"rgb not placed", false, "case: the imagery of case is a TIFF this can't read (8-bit RGB/RGBA, not compressed or deflated)", " 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0", 0x5102f00da1e789a5ULL},
	{"rgb cut short", false, "case: the imagery of case is a TIFF this can't read (8-bit RGB/RGBA, not compressed or deflated)", " 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0", 0x5102f00da1e789a5ULL},
	{"rgb of 16 bits", false, "case: the imagery of case is a TIFF this can't read (8-bit RGB/RGBA, not compressed or deflated)", " 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0", 0x5102f00da1e789a5ULL},
	{"rgba with transparent columns", true, "", " 0 0 0 0 0 0 0 0 0 0 0 0 116 50 20 250 1", 0x5ade997866f0b663ULL},
	{"rgba all transparent", true, "", " 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0", 0x5102f00da1e789a5ULL},
	{"rgb as floats", false, "case: the imagery of case is a TIFF this can't read (8-bit RGB/RGBA, not compressed or deflated)", " 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0", 0x5102f00da1e789a5ULL},
	{"heights as imagery", false, "case: the imagery of case is a TIFF this can't read (8-bit RGB/RGBA, not compressed or deflated)", " 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0", 0x5102f00da1e789a5ULL},
	{"a pixel beside the picture", true, "", " 0 0 0 0 0 0 0 0 0 0 0 0 109 0 30 255 11", 0xcde80340b9c5f9c2ULL},
	{"a coarse picture", true, "", " 109 17 18 253 110 22 18 253 111 27 18 2", 0x9d8bc037f8b8f831ULL},
});

auto const tiles_golden = std::to_array<expectation>({
	{"all tiles", true, "", " 112 92 146 223 112 92 146 223 112 92 14", 0xae780aac045984a1ULL},
	{"a tile empty", true, "", " 151 75 140 159 151 75 140 159 151 75 14", 0x04a9a478bd24ddddULL},
	{"every tile empty", true, "", " 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0", 0x5102f00da1e789a5ULL},
	{"a tile spoiled", false, "case: a tile of case couldn't be decoded", " 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0", 0x5102f00da1e789a5ULL},
	{"a tile not square", false, "case: a tile of case couldn't be decoded", " 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0", 0x5102f00da1e789a5ULL},
	{"a tile of another size", true, "", " 61 105 154 160 61 105 154 160 61 105 15", 0x2f7b2233d841e2bdULL},
	{"the first tile bigger", true, "", " 194 235 182 64 194 235 182 64 194 235 1", 0xa84cf2f58a495159ULL},
	{"the tiles bigger than any", true, "", " 158 135 146 223 158 135 146 223 158 135", 0x7de21e8643a302b5ULL},
	{"a tile missing and the transfer given up", false, "case: cancelled", " 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0", 0x5102f00da1e789a5ULL},
	{"a grid over more tiles than are asked for at once", true, "", " 11001.19 12643.02 14284.86 15926.70 175", 0x4d9ea092528943b6ULL},
	{"terrarium", true, "", " -158.60 -158.33 -158.06 -157.79 -157.52", 0xfc67106ba28594cdULL},
	{"terrarium, a tile empty", true, "", " -101.00 -101.00 -101.00 26759.53 26759.", 0x3ca1035a15f762bfULL},
	{"terrain tiles not terrarium", true, "", " -101.00 -101.00 -101.00 -101.00 -101.00", 0x56394a4d52870525ULL},
	{"terrarium, a tile of another size", true, "", " -28792.36 -28792.36 -28792.36 26759.53 ", 0x8540904cba94e0c3ULL},
	{"terrarium, a tile spoiled", false, "case: a tile of case couldn't be decoded", " -101.00 -101.00 -101.00 -101.00 -101.00", 0x56394a4d52870525ULL},
});

auto const fills_golden = std::to_array<expectation>({
	{"everything there already", true, "", " 200.00 201.00 202.00 203.00 204.00 205.", 0x6fa8555113d84ad7ULL},
	{"no sources", true, "", " -101.00 -101.00 -101.00 -101.00 -101.00", 0x56394a4d52870525ULL},
	{"the whole grid from one source", true, "", " 110.00 112.00 114.00 116.00 118.00 120.", 0x4e3ea283e876365cULL},
	{"a grid of no size given", true, "", " 110.00 112.00 114.00 116.00 118.00 120.", 0x4e3ea283e876365cULL},
	{"the left half there, no blending", true, "", " 200.00 201.00 202.00 116.00 118.00 120.", 0xea583fa2eb7174e5ULL},
	{"the left half there, blended", true, "", " 200.00 201.00 202.00 202.25 201.38 200.", 0xaaaf681c676178e5ULL},
	{"the left half there, shifted by 5", true, "", " 200.00 201.00 202.00 121.00 123.00 125.", 0x02cb7e7f934c496aULL},
	{"the left half there, a shift of its own", true, "", " 200.00 201.00 202.00 202.25 204.07 205.", 0x3e4b2e0ed094d62fULL},
	{"the top there, a shift of its own", true, "", " 200.00 201.00 202.00 203.00 204.00 205.", 0x6f020e41b486c0e1ULL},
	{"the corner there", true, "", " 200.00 200.00 199.07 198.13 197.20 196.", 0x2c2587ec695917fdULL},
	{"the corner there, a shift of its own", true, "", " 200.00 200.00 201.98 203.97 205.95 207.", 0x54f5d328cb8515e0ULL},
	{"all but one there", true, "", " 200.00 201.00 202.00 203.00 204.00 205.", 0x6fa8555113d84ad7ULL},
	{"all but one there, a shift of its own", true, "", " 200.00 201.00 202.00 203.00 204.00 205.", 0x6fa8555113d84ad7ULL},
	{"all but one there, a source with holes", true, "", " 200.00 201.00 202.00 203.00 204.00 205.", 0x6fa8555113d84ad7ULL},
	{"the left half there, a source with holes", true, "", " 200.00 201.00 202.00 202.25 201.38 200.", 0xe91feba5a9846e57ULL},
	{"the top there, a source with holes, a shift of its own", true, "", " 200.00 201.00 202.00 203.00 204.00 205.", 0xd61d7f0c2f398787ULL},
	{"nothing there, a source with holes", true, "", " 110.00 112.00 114.00 116.00 118.00 120.", 0xcb15e59bd05ae323ULL},
	{"odd values there", true, "", " 197.48 202.50 202.75 203.00 203.00 202.", 0xd936d876af63685eULL},
	{"odd values there, a shift of its own", true, "", " 200.19 202.50 202.75 203.00 203.00 204.", 0x28b783fdf35a636dULL},
	{"a source over half of it, the other one the rest", true, "", " 300.00 301.00 302.00 106.00 108.00 110.", 0xe7d3713c761936a1ULL},
	{"a source over half of it, then one for the rest with the half there", true, "", " 200.00 201.00 202.00 202.25 201.04 199.", 0x9b6bf0626c1cea7aULL},
	{"the first source gives it all, the second is left alone", true, "", " 110.00 112.00 114.00 116.00 118.00 120.", 0x4e3ea283e876365cULL},
	{"the first source has nothing there", true, "", " 300.00 301.00 302.00 303.00 304.00 305.", 0x03f5e30859c81c7dULL},
	{"the first source is no GeoTIFF", false, "a: the terrain of a isn't a GeoTIFF this can read", " 300.00 301.00 302.00 303.00 304.00 305.", 0x03f5e30859c81c7dULL},
	{"no source is a GeoTIFF", false, "b: the terrain of b isn't a GeoTIFF this can read", " -101.00 -101.00 -101.00 -101.00 -101.00", 0x56394a4d52870525ULL},
	{"every source has nothing there", true, "", " -101.00 -101.00 -101.00 -101.00 -101.00", 0x56394a4d52870525ULL},
	{"a source of another area", true, "", " -101.00 -101.00 -101.00 -101.00 -101.00", 0x56394a4d52870525ULL},
});

// ---------------------------------------------------------------------------------------------
// several sources of imagery one under the other, under what was there before them (compose in editorForeign.cpp)

struct compose_case
{
	std::string name;
	std::string sources; // the lines of the sources file
	files_t files;
	std::vector<std::uint8_t> given; // what was there, empty: nothing
	std::string layer; // a map layer asked for by its name, empty: the orthophoto
};

std::string const kComposeA{"https://source.invalid/a.tif"};
std::string const kComposeB{"https://source.invalid/b.tif"};

std::vector<std::uint8_t> imagery_of(int const ClearColumns, bool const Alpha, bool const Other = false, bool const Black = false)
{
	tiff picture;
	picture.samples = Alpha ? 4 : 3;
	picture.format = 1;
	picture.bits = 8;
	picture.clear_columns = ClearColumns;
	if (Other)
		picture.value = [](int const C, int const R) { return 30.0 + 5.0 * C + R; };
	if (Black)
		picture.value = [](int, int) { return 0.0; };
	return make_tiff(picture);
}

std::vector<std::uint8_t> spoiled_imagery()
{
	tiff picture;
	picture.samples = 3;
	picture.format = 1;
	picture.bits = 8;
	picture.truncate = 60;
	return make_tiff(picture);
}

// the opacity of the column of what was there: whole left of Opaque, half at Opaque, nothing right of it
std::uint8_t givenAlpha(int const Column, int const Opaque)
{
	if (Column < Opaque)
		return 255;
	return Column == Opaque ? 128 : 0;
}

// what was there: the columns left of Opaque whole, the one at Opaque half, the rest nothing
std::vector<std::uint8_t> given_imagery(int const Opaque)
{
	std::vector<std::uint8_t> rgba;
	for (int row = 0; row < 6; ++row)
		for (int column = 0; column < 6; ++column)
		{
			rgba.push_back(static_cast<std::uint8_t>(200 - row * 10));
			rgba.push_back(static_cast<std::uint8_t>(20 + column * 30));
			rgba.push_back(90);
			rgba.push_back(givenAlpha(column, Opaque));
		}
	return rgba;
}

std::string two_sources(std::string const &Options = "")
{
	return "ortho a wcs crs=2180 priority=1 url=" + kComposeA + " " + Options + "\northo b wcs crs=2180 priority=2 url=" + kComposeB + " " + Options + "\n";
}

std::vector<compose_case> compose_cases()
{
	std::vector<compose_case> list;
	auto const files = [](std::vector<std::uint8_t> const &A, std::vector<std::uint8_t> const &B) {
		return files_t{{cached("a", kComposeA, ".img"), A}, {cached("b", kComposeB, ".img"), B}};
	};
	list.emplace_back("the first source with clear columns, the second under it", two_sources(), files(imagery_of(3, true), imagery_of(0, false, true)));
	list.emplace_back("the first source opaque, the second not asked", two_sources(), files(imagery_of(0, false), spoiled_imagery()));
	list.emplace_back("the first source failing, the second fills", two_sources(), files(spoiled_imagery(), imagery_of(0, false, true)));
	list.emplace_back("the first source with nothing there, the second fills", two_sources(), files({}, imagery_of(0, false, true)));
	list.emplace_back("no source gives all of it", two_sources(), files(imagery_of(2, true), imagery_of(4, true, true)));
	list.emplace_back("under what was there, its edge faded", two_sources(), files(imagery_of(2, true), imagery_of(0, false, true)), given_imagery(3));
	list.emplace_back("under what was there, no fading", two_sources("feather=0"), files(imagery_of(2, true), imagery_of(0, false, true)), given_imagery(3));
	list.emplace_back("what was there over all of it", two_sources(), files(spoiled_imagery(), spoiled_imagery()), given_imagery(6));
	list.emplace_back("a black picture of the orthophoto", two_sources(), files(imagery_of(0, false, false, true), imagery_of(0, false, true)));
	{
		compose_case map{"a black picture of a map layer", "map m wcs crs=2180 url=" + kComposeA + "\nmap n wcs crs=2180 url=" + kComposeB + "\n", {}, {}, "m"};
		map.files = {{editor_foreign::terrain_cache() / "maps" / "m" / std::format("{:016x}.img", fnv(kComposeA)), imagery_of(0, false, false, true)},
		             {editor_foreign::terrain_cache() / "maps" / "n" / std::format("{:016x}.img", fnv(kComposeB)), spoiled_imagery()}};
		list.push_back(map);
	}
	return list;
}

imagery_answer ask_compose(compose_case const &Case)
{
	write_sources(Case.sources);
	for (auto const &[path, data] : Case.files)
		write_bytes(path, data);
	editor_http::client client;
	auto rgba{Case.given};
	std::string error;
	editor_foreign::area const area{500000.0, 400000.0 - 6.0, 500006.0, 400000.0};
	auto const stop{[] { return false; }};
	auto const ok{Case.layer.empty() ? editor_foreign::ortho(client, area, 6, rgba, editor_foreign::terrain_cache(), error, stop)
	                                 : editor_foreign::layer(client, Case.layer, area, 6, rgba, editor_foreign::terrain_cache(), error, stop)};
	return {ok, error, bytes_text(rgba)};
}

auto const compose_golden = std::to_array<expectation>({
	{"the first source with clear columns, the second under it", true, "", " 42 20 20 255 111 30 20 255 113 40 20 25", 0xf1c8710ab0ed4e02ULL},
	{"the first source opaque, the second not asked", true, "", " 110 20 20 255 112 30 20 255 114 40 20 2", 0x86f26c1fee4a2b62ULL},
	{"the first source failing, the second fills", false, "a: the imagery of a is a TIFF this can't read (8-bit RGB/RGBA, not compressed or deflated)", " 42 20 20 255 47 30 20 255 52 40 20 255 ", 0xee06a8803b034712ULL},
	{"the first source with nothing there, the second fills", true, "", " 42 20 20 255 47 30 20 255 52 40 20 255 ", 0xee06a8803b034712ULL},
	{"no source gives all of it", true, "", " 110 20 20 253 112 30 20 252 113 40 20 2", 0x122483e8768c7804ULL},
	{"under what was there, its edge faded", true, "", " 136 20 41 255 129 34 34 255 122 44 27 2", 0x1d66bad919a39c7cULL},
	{"under what was there, no fading", true, "", " 200 20 90 255 200 50 90 255 200 80 90 2", 0xe27457f08eccfda8ULL},
	{"what was there over all of it", true, "", " 200 20 90 255 200 50 90 255 200 80 90 2", 0x3f9ad2005205bd35ULL},
	{"a black picture of the orthophoto", true, "", " 0 20 20 255 0 30 20 255 0 40 20 255 0 5", 0xdc26e0ae49507139ULL},
	{"a black picture of a map layer", true, "", " 0 20 20 255 0 30 20 255 0 40 20 255 0 5", 0xdc26e0ae49507139ULL},
});

} // namespace

TEST_CASE("foreign terrain: the GeoTIFF reader keeps its answers")
{
	auto const items{terrain_scenarios()};
	check_table(items, terrain_golden, [](scenario const &Item) { return ask_terrain(Item.options, Item.file); });
}

TEST_CASE("foreign terrain: a plain GeoTIFF gives the heights it holds")
{
	scratch_folder folder;
	auto const answer{ask_terrain("", make_tiff(tiff{}))};
	REQUIRE(answer.ok);
	CHECK(answer.values.substr(0, 20) == " 110.00 112.00 114.0");
}

TEST_CASE("foreign imagery: the GeoTIFF reader keeps its answers")
{
	auto const items{imagery_scenarios()};
	check_table(items, imagery_golden, [](scenario const &Item) { return ask_imagery(Item); });
}

TEST_CASE("foreign imagery and terrain: tiles of the world-wide services keep their answers")
{
	auto const items{tile_cases()};
	check_table(items, tiles_golden, [](tile_case const &Item) { return ask_tiles(Item); });
}

TEST_CASE("foreign terrain: filling what is missing keeps its answers")
{
	auto const items{fill_cases()};
	check_table(items, fills_golden, [](fill_case const &Item) { return run_fill(Item); });
}

TEST_CASE("foreign imagery: several sources one under the other keep their answers")
{
	auto const items{compose_cases()};
	check_table(items, compose_golden, [](compose_case const &Item) { return ask_compose(Item); });
}
