#include "stdafx.h"
#include "doctest.h"
#include "editor/editorGeoTiff.hpp"

#include <algorithm>
#include <cstdint>
#include <cstring>
#include <vector>

namespace {

struct raster {
	int width{0};
	int height{0};
	std::vector<float> heights;
	double pixel{0.0};
	double east{0.0};
	double north{0.0};
};

float constexpr missing{-1001.f};

struct tag_value {
	std::uint32_t tag;
	std::uint32_t type;
	std::uint32_t count;
	std::uint32_t value;
};

// what a GeoTIFF is made of, to be bent one way at a time: the byte order, the header, the band and the scale of the pixel
struct spec {
	bool little{true};
	std::uint32_t magic{42};
	int width{5};
	int height{4};
	std::uint32_t rows{2};
	std::uint32_t bits{32};
	std::uint32_t compression{1};
	std::uint32_t format{3};
	double pixel{2.5};
	double tie_column{10.0};
	double tie_row{20.0};
	double tie_east{1000.0};
	double tie_north{2000.0};
	std::vector<std::uint32_t> omitted; // the tags left out of the directory
};

class stream {
  public:
	explicit stream(bool const Little) : m_little{Little} {}
	void put16(std::uint32_t const Value) {
		for (int i = 0; i < 2; ++i)
			m_out.push_back(static_cast<std::uint8_t>(Value >> (8 * (m_little ? i : 1 - i))));
	}
	void put32(std::uint32_t const Value) {
		for (int i = 0; i < 4; ++i)
			m_out.push_back(static_cast<std::uint8_t>(Value >> (8 * (m_little ? i : 3 - i))));
	}
	void put64(double const Value) {
		std::uint64_t bits;
		std::memcpy(&bits, &Value, sizeof(bits));
		for (int i = 0; i < 8; ++i)
			m_out.push_back(static_cast<std::uint8_t>(bits >> (8 * (m_little ? i : 7 - i))));
	}
	void put8(std::uint8_t const Value) { m_out.push_back(Value); }
	std::vector<std::uint8_t> &bytes() { return m_out; }

  private:
	bool m_little;
	std::vector<std::uint8_t> m_out;
};

bool is_short(tag_value const &Entry) {
	return Entry.type == 3;
}

// the entries of the directory are 12 bytes: the tag, the type, the count and the value (or where it lies); a value of a short
// type stands at the start of the four bytes
void put_entry(stream &Out, tag_value const &Entry) {
	Out.put16(Entry.tag);
	Out.put16(Entry.type);
	Out.put32(Entry.count);
	if (is_short(Entry)) {
		Out.put16(Entry.value);
		Out.put16(0);
	} else
		Out.put32(Entry.value);
}

std::vector<std::uint8_t> geotiff(spec const &Spec) {
	stream out{Spec.little};
	auto const perStrip{std::max(1u, Spec.rows)}; // no rows given: one at a time
	std::uint32_t const strips{(static_cast<std::uint32_t>(Spec.height) + perStrip - 1) / perStrip};
	auto const rows{std::min<std::uint32_t>(perStrip, Spec.height)};
	std::uint32_t const ifd{8};
	auto const omitted = [&](std::uint32_t const Tag) { return std::ranges::find(Spec.omitted, Tag) != Spec.omitted.end(); };
	std::uint32_t const count{static_cast<std::uint32_t>(9 - std::ranges::count_if(std::vector<std::uint32_t>{256, 257, 258, 259, 273, 278, 339, 33550, 33922}, omitted))};
	std::uint32_t const offsets{ifd + 2 + count * 12 + 4};
	std::uint32_t const scale{offsets + 4 * strips};
	std::uint32_t const tie{scale + 3 * 8};
	std::uint32_t const pixels{tie + 6 * 8};
	if (Spec.little) {
		out.put8('I');
		out.put8('I');
	} else {
		out.put8('M');
		out.put8('M');
	}
	out.put16(Spec.magic);
	out.put32(ifd);
	out.put16(count);
	// the tags go in order, as a directory has them
	std::vector<tag_value> const entries{
	    {256, 4, 1, static_cast<std::uint32_t>(Spec.width)},
	    {257, 4, 1, static_cast<std::uint32_t>(Spec.height)},
	    {258, 3, 1, Spec.bits},
	    {259, 3, 1, Spec.compression},
	    {273, 4, strips, strips == 1 ? pixels : offsets},
	    {278, 4, 1, Spec.rows},
	    {339, 3, 1, Spec.format},
	    {33550, 12, 3, scale},
	    {33922, 12, 6, tie},
	};
	for (auto const &entry : entries)
		if (false == omitted(entry.tag))
			put_entry(out, entry);
	out.put32(0);
	for (std::uint32_t strip = 0; strip < strips; ++strip)
		out.put32(pixels + strip * rows * Spec.width * 4);
	for (double const value : {Spec.pixel, Spec.pixel, 0.0})
		out.put64(value);
	for (double const value : {Spec.tie_column, Spec.tie_row, 0.0, Spec.tie_east, Spec.tie_north, 0.0})
		out.put64(value);
	for (int row = 0; row < Spec.height; ++row)
		for (int column = 0; column < Spec.width; ++column) {
			float const height{static_cast<float>(row * 10 + column)};
			std::uint32_t bits;
			std::memcpy(&bits, &height, sizeof(bits));
			out.put32(bits);
		}
	return std::move(out.bytes());
}

// the raster the default spec makes, for comparing the whole of it
void check_default_raster(raster const &Square) {
	CHECK(Square.width == 5);
	CHECK(Square.height == 4);
	REQUIRE(Square.heights.size() == 20);
	for (int row = 0; row < 4; ++row)
		for (int column = 0; column < 5; ++column)
			CHECK(Square.heights[static_cast<std::size_t>(row) * 5 + column] == static_cast<float>(row * 10 + column));
	CHECK(Square.pixel == 2.5);
	// the tie point (10, 20) in the pixels at 1000, 2000: the corner is 10 pixels west and 20 pixels north of it
	CHECK(Square.east == 975.0);
	CHECK(Square.north == 2050.0);
}

bool reads(spec const &Spec, raster &Square) {
	return editor_geotiff::read(geotiff(Spec), Square, missing);
}

} // namespace

TEST_CASE("geotiff characterisation: little and big endian files give the same raster") {
	raster little;
	raster big;
	REQUIRE(reads(spec{}, little));
	spec bigspec;
	bigspec.little = false;
	REQUIRE(reads(bigspec, big));
	check_default_raster(little);
	check_default_raster(big);
}

TEST_CASE("geotiff characterisation: strips of every size") {
	for (std::uint32_t const rows : {1u, 2u, 3u, 4u, 9u}) {
		spec s;
		s.rows = rows;
		raster square;
		REQUIRE(reads(s, square));
		check_default_raster(square);
	}
	spec s;
	s.rows = 0; // no rows given: one at a time
	raster square;
	REQUIRE(reads(s, square));
	check_default_raster(square);
}

TEST_CASE("geotiff characterisation: what isn't a GeoTIFF of the service") {
	raster square;
	SUBCASE("too short") {
		CHECK_FALSE(editor_geotiff::read(std::vector<std::uint8_t>(7, 0), square, missing));
	}
	SUBCASE("neither byte order") {
		auto data{geotiff(spec{})};
		data[0] = 'X';
		CHECK_FALSE(editor_geotiff::read(data, square, missing));
	}
	SUBCASE("mixed byte order marks") {
		auto data{geotiff(spec{})};
		data[1] = 'M';
		CHECK_FALSE(editor_geotiff::read(data, square, missing));
	}
	SUBCASE("not the magic number of TIFF") {
		spec s;
		s.magic = 43;
		CHECK_FALSE(reads(s, square));
	}
	SUBCASE("not 32 bits a sample") {
		spec s;
		s.bits = 16;
		CHECK_FALSE(reads(s, square));
	}
	SUBCASE("samples which aren't floats") {
		spec s;
		s.format = 1;
		CHECK_FALSE(reads(s, square));
	}
	SUBCASE("compressed") {
		spec s;
		s.compression = 5;
		CHECK_FALSE(reads(s, square));
	}
	SUBCASE("a pixel of no size") {
		spec s;
		s.pixel = 0.0;
		CHECK_FALSE(reads(s, square));
	}
	SUBCASE("a negative pixel") {
		spec s;
		s.pixel = -1.0;
		CHECK_FALSE(reads(s, square));
	}
	SUBCASE("a width of one") {
		spec s;
		s.width = 1;
		CHECK_FALSE(reads(s, square));
	}
	SUBCASE("a height of one") {
		spec s;
		s.height = 1;
		CHECK_FALSE(reads(s, square));
	}
	SUBCASE("too wide") {
		spec s;
		s.width = 8193;
		CHECK_FALSE(reads(s, square));
	}
	SUBCASE("too high") {
		spec s;
		s.height = 8193;
		CHECK_FALSE(reads(s, square));
	}
	SUBCASE("no width") {
		spec s;
		s.omitted = {256};
		CHECK_FALSE(reads(s, square));
	}
	SUBCASE("no height") {
		spec s;
		s.omitted = {257};
		CHECK_FALSE(reads(s, square));
	}
	SUBCASE("no sample size") {
		spec s;
		s.omitted = {258};
		CHECK_FALSE(reads(s, square));
	}
	SUBCASE("no sample format") {
		spec s;
		s.omitted = {339};
		CHECK_FALSE(reads(s, square));
	}
	SUBCASE("no strips") {
		spec s;
		s.omitted = {273};
		CHECK_FALSE(reads(s, square));
	}
	SUBCASE("no pixel scale") {
		spec s;
		s.omitted = {33550};
		CHECK_FALSE(reads(s, square));
	}
	SUBCASE("no tie point") {
		spec s;
		s.omitted = {33922};
		CHECK_FALSE(reads(s, square));
	}
}

TEST_CASE("geotiff characterisation: no compression tag means none, no rows tag means a row to a strip") {
	raster square;
	spec s;
	s.omitted = {259};
	REQUIRE(reads(s, square));
	check_default_raster(square);
	raster whole;
	spec w;
	w.omitted = {278};
	w.rows = 1; // a strip of a row, four of them
	REQUIRE(reads(w, whole));
	check_default_raster(whole);
}

TEST_CASE("geotiff characterisation: compression 0 is read as none") {
	raster square;
	spec s;
	s.compression = 0;
	REQUIRE(reads(s, square));
	check_default_raster(square);
}

TEST_CASE("geotiff characterisation: a file cut short isn't read, in either byte order") {
	for (bool const little : {true, false}) {
		spec s;
		s.little = little;
		auto data{geotiff(s)};
		raster square;
		data.pop_back();
		CHECK_FALSE(editor_geotiff::read(data, square, missing));
		data.resize(60);
		CHECK_FALSE(editor_geotiff::read(data, square, missing));
	}
}
