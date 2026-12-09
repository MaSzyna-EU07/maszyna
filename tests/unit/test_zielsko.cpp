// ZIELSKO: the sheet of the map a point lies on, the county package the WMS answers with, the trees of the GML of a sheet and the
// file of a county kept beside the terrain (editor/editorZielsko.cpp)

#include "stdafx.h"
#include "editor/editorZielsko.hpp"

#include <doctest/doctest.h>

#include <algorithm>
#include <filesystem>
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
}

TEST_CASE("zielsko: the file of a county keeps its sheets and trees")
{
	auto const folder{std::filesystem::temp_directory_path() / "eu07_test_zielsko"};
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
	std::error_code error;
	std::filesystem::remove_all(folder, error);
}
