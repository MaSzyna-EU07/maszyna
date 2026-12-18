// ZIELSKO: the sheet of the map a point lies on, the county package the WMS answers with, the trees of the GML of a sheet and the
// file of a county kept beside the terrain (editor/editorZielsko.cpp)

#include "stdafx.h"
#include "editor/editorZielsko.hpp"

#include "doctest.h"

#include <algorithm>
#include <array>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <format>
#include <string>
#include <unordered_set>
#include <vector>

TEST_CASE("zielsko: a point on the central meridian of PUWG 1992 lies on it and on the sheet of its grid")
{
	double latitude{0.0};
	double longitude{0.0};
	zielsko::geographic(500000.0, 500000.0, latitude, longitude);
	CHECK(longitude == doctest::Approx(19.0).epsilon(1e-9));
	CHECK(latitude == doctest::Approx(52.366).epsilon(1e-3));
	auto const sheet{zielsko::sheet_of(500000.0, 500000.0)};
	// N (52-56 N), zone 34 (18-24 E), the 123rd sheet of 1:100 000, then five halvings
	CHECK(sheet.rfind("N-34-123-", 0) == 0);
	CHECK(std::count(sheet.begin(), sheet.end(), '-') == 7);
}

TEST_CASE("zielsko: the county package is read from the answer of the WMS")
{
	zielsko::county county;
	CHECK(zielsko::county_of_answer("<a href=\"https://opendata.geoportal.gov.pl/InneDane/Drzewa3D/LOD1/2023/02/0219.zip\">0219</a>", county));
	CHECK(county.teryt == "0219");
	CHECK(county.url == "https://opendata.geoportal.gov.pl/InneDane/Drzewa3D/LOD1/2023/02/0219.zip");
	zielsko::county none;
	CHECK_FALSE(zielsko::county_of_answer("<html>no features</html>", none));
}

TEST_CASE("zielsko: a county code that isn't digits is refused, as it names a file")
{
	zielsko::county county;
	CHECK_FALSE(zielsko::county_of_answer("https://example.org/Drzewa3D/LOD1/2023/02/..\\..\\evil.zip", county));
	CHECK_FALSE(zielsko::county_of_answer("https://example.org/Drzewa3D/LOD1/2023/02/02a9.zip", county));
	CHECK(zielsko::teryt_valid("0219"));
	CHECK_FALSE(zielsko::teryt_valid(""));
	CHECK_FALSE(zielsko::teryt_valid(".."));
	CHECK_FALSE(zielsko::teryt_valid("123456789"));
}

namespace
{
// the local header of a stored entry of a zip with the sizes given, and its bytes
std::vector<std::uint8_t> zipEntry(std::string_view const Name, std::string_view const Bytes, std::uint32_t const Packed, std::uint32_t const Unpacked, std::uint16_t const Flags = 0)
{
	std::vector<std::uint8_t> out;
	auto const put16{[&out](std::uint16_t const Value) {
		out.push_back(static_cast<std::uint8_t>(Value & 0xff));
		out.push_back(static_cast<std::uint8_t>(Value >> 8));
	}};
	auto const put32{[&put16](std::uint32_t const Value) {
		put16(static_cast<std::uint16_t>(Value & 0xffff));
		put16(static_cast<std::uint16_t>(Value >> 16));
	}};
	put32(0x04034b50);
	put16(20);
	put16(Flags);
	put16(0); // stored
	put32(0); // time and date
	put32(0); // crc
	put32(Packed);
	put32(Unpacked);
	put16(static_cast<std::uint16_t>(Name.size()));
	put16(0);
	out.insert(out.end(), Name.begin(), Name.end());
	out.insert(out.end(), Bytes.begin(), Bytes.end());
	return out;
}
} // namespace

TEST_CASE("zielsko: a zip is read as it comes, and what can't be bounded is refused")
{
	std::vector<std::string> names;
	std::string error;
	auto const good{zipEntry("0219/0219_N-34-123-A-a-1-1-1.gml", "abc", 3, 3)};
	CHECK(zielsko::zip_names(good.data(), good.size(), names, error));
	CHECK(names == std::vector<std::string>{"0219/0219_N-34-123-A-a-1-1-1.gml"});
	// an entry whose bytes haven't all come yet is waited for
	names.clear();
	CHECK(zielsko::zip_names(good.data(), good.size() - 1, names, error));
	CHECK(names.empty());
	// zip64, sizes after the data and an entry over the limit can't be read on
	auto const zip64{zipEntry("a.gml", "", 0xffffffffu, 0xffffffffu)};
	CHECK_FALSE(zielsko::zip_names(zip64.data(), zip64.size(), names, error));
	CHECK_FALSE(error.empty());
	auto const late{zipEntry("a.gml", "abc", 3, 3, 0x8)};
	CHECK_FALSE(zielsko::zip_names(late.data(), late.size(), names, error));
	auto const huge{zipEntry("a.gml", "", 0x7fffffffu, 0x7fffffffu)};
	CHECK_FALSE(zielsko::zip_names(huge.data(), huge.size(), names, error));
	CHECK(names.empty());
}

namespace
{
// a trunk of the GML: its foot ring a square of 2 m around (East, North)
std::string trunk(double const East, double const North, double const Height)
{
	auto const ring{std::format("{} {} 100 {} {} 100 {} {} 100 {} {} 100 {} {} 100", East - 1, North - 1, East + 1, North - 1, East + 1, North + 1, East - 1, North + 1,
	                            East - 1, North - 1)};
	return std::format("<veg:SolitaryVegetationObject><veg:height uom=\"m\">{}</veg:height><gml:Polygon><gml:posList>{}</gml:posList></gml:Polygon>"
	                   "</veg:SolitaryVegetationObject>",
	                   Height, ring);
}
} // namespace

TEST_CASE("zielsko: the trees of a sheet are read once each, where their foot stands")
{
	auto const text{trunk(600000.0, 400000.0, 12.5) + trunk(600010.0, 400000.0, 8.0) + trunk(600000.0, 400000.0, 12.5)};
	std::unordered_set<std::uint64_t> seen;
	std::vector<zielsko::tree> trees;
	CHECK(zielsko::read_sheet(text.data(), text.size(), seen, trees) == 2);
	REQUIRE(trees.size() == 2);
	CHECK(trees[0].east == doctest::Approx(600000.0));
	CHECK(trees[0].north == doctest::Approx(400000.0));
	CHECK(trees[0].height == doctest::Approx(12.5f));
	// the same sheet read again adds nothing
	CHECK(zielsko::read_sheet(text.data(), text.size(), seen, trees) == 0);
	// a text cut in the middle of a number, with nothing after it, and numbers that aren't finite: nothing read, nothing past the end
	std::string const whole{trunk(600100.0, 400100.0, 9.0)};
	for (std::size_t length = 0; length < whole.size(); length += 7)
	{
		std::vector<char> const cut(whole.begin(), whole.begin() + static_cast<std::ptrdiff_t>(length));
		CHECK(zielsko::read_sheet(cut.data(), cut.size(), seen, trees) == 0);
	}
	std::string const tail{"<veg:SolitaryVegetationObject><gml:Polygon><veg:height>12"};
	std::vector<char> const exact(tail.begin(), tail.end());
	CHECK(zielsko::read_sheet(exact.data(), exact.size(), seen, trees) == 0);
	auto const endless{std::string{"<veg:SolitaryVegetationObject><veg:height>5</veg:height><gml:Polygon><gml:posList>nan 1 1 inf 2 2 3 3 3 4 4 4</gml:posList>"} + "</gml:Polygon></veg:SolitaryVegetationObject>"};
	CHECK(zielsko::read_sheet(endless.data(), endless.size(), seen, trees) == 0);
}

TEST_CASE("zielsko: the file of a county keeps its sheets and trees")
{
	auto const folder{std::filesystem::current_path() / "eu07_unit_zielsko"};
	auto const path{(folder / "0219.drz").string()};
	zielsko::county_cache cache;
	cache.complete = true;
	cache.sheets = {"N-34-123-A-a-1-1-1", "N-34-123-A-a-1-1-2"};
	cache.trees.emplace_back(600000.1, 400000.2, 12.34f);
	REQUIRE(zielsko::write_cache(path, cache));
	zielsko::county_cache read;
	REQUIRE(zielsko::read_cache(path, read));
	CHECK(read.complete);
	CHECK_FALSE(read.band);
	CHECK(read.sheets == cache.sheets);
	REQUIRE(read.trees.size() == 1);
	CHECK(read.trees[0].east == doctest::Approx(600000.1));
	CHECK(read.trees[0].north == doctest::Approx(400000.2));
	CHECK(read.trees[0].height == doctest::Approx(12.34f));
	// a file declaring more trees than it holds is refused before anything is allocated for them
	{
		std::ofstream bad{path, std::ios::binary | std::ios::trunc};
		std::array<std::uint32_t, 5> const head{0x4b534c5a, 2, 1, 0, 0xffffffffu};
		bad.write(reinterpret_cast<char const *>(head.data()), sizeof(head));
	}
	CHECK_FALSE(zielsko::read_cache(path, read));
	std::error_code error;
	std::filesystem::remove_all(folder, error);
}
