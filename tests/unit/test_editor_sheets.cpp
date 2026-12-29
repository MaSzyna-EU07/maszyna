#include "stdafx.h"
#include "doctest.h"
#include "editor/editorSheets.hpp"

#include <algorithm>
#include <string>
#include <utility>
#include <vector>

namespace {

using namespace editor_sheets;

std::string member(std::string const &Year, std::string const &Format, std::string const &Cell, std::string const &System, std::string const &Heights, std::string const &Outline) {
	return "<wfs:member><gugik:SkorowidzNMT" + Year + " gml:id=\"x\"><gugik:msGeometry><gml:posList srsDimension=\"2\">" + Outline + "</gml:posList></gugik:msGeometry><gugik:godlo>N-34</gugik:godlo><gugik:akt_rok>" + Year +
	       "</gugik:akt_rok><gugik:format>" + Format + "</gugik:format><gugik:char_przestrz>" + Cell + " m</gugik:char_przestrz><gugik:blad_sr_wys>0.05</gugik:blad_sr_wys><gugik:uklad_xy>" + System +
	       "</gugik:uklad_xy><gugik:uklad_h>" + Heights + "</gugik:uklad_h><gugik:url_do_pobrania>https://opendata.geoportal.gov.pl/NumDaneWys/NMT/1/1_2_N-34.asc</gugik:url_do_pobrania><gugik:zrodlo_danych>Skaning laserowy</gugik:zrodlo_danych></wfs:member>";
}

std::string const west{"0 0 0 100 100 100 100 0 0 0"};
std::string const east{"0 100 0 200 100 200 100 100 0 100"};
std::string const asc{"ARC/INFO ASCII GRID"};

} // namespace

TEST_CASE("terrain sheets: the index read, the northing first") {
	auto const sheets{parse_index(member("2025", asc, "1.00", "PL-1992", "PL-EVRF2007-NH", east) + member("2018", asc, "0.50", "PL-2000:S7", "PL-KRON86-NH", west))};
	REQUIRE(sheets.size() == 2);
	CHECK(sheets[0].year == 2025);
	CHECK(sheets[0].laser);
	CHECK(sheets[0].evrf);
	CHECK(sheets[0].zone == 0);
	CHECK(sheets[0].error == doctest::Approx(0.05));
	CHECK(sheets[0].file() == "1_2_N-34.asc");
	CHECK(sheets[0].outline[1] == glm::dvec2{200.0, 0.0});
	CHECK(sheets[1].zone == 7);
	CHECK(sheets[1].cell == doctest::Approx(0.5));
	CHECK_FALSE(sheets[1].evrf);
}

TEST_CASE("terrain sheets: other formats, coarse grids and unknown systems left out") {
	CHECK(parse_index(member("2017", "ASCII XYZ GRID", "1.00", "PL-1992", "PL-KRON86-NH", west)).empty());
	CHECK(parse_index(member("2024", asc, "5.00", "PL-1992", "PL-EVRF2007-NH", west)).empty());
	CHECK(parse_index(member("2024", asc, "1.00", "PL-1965", "PL-EVRF2007-NH", west)).empty());
	CHECK(parse_index("<html>down for maintenance</html>").empty());
}

TEST_CASE("terrain sheets: the years of the index") {
	CHECK(parse_layers("<Name>gugik:SkorowidzNMT2018</Name><x>gugik:SkorowidzNMT2025</x><Name>gugik:SkorowidzNMT2018</Name><Name>gugik:SkorowidzNMT</Name>") ==
	      std::vector<std::string>{"gugik:SkorowidzNMT2018", "gugik:SkorowidzNMT2025"});
}

TEST_CASE("terrain sheets: by the year, the newest first, with the part of the area covered") {
	auto const sheets{parse_index(member("2018", asc, "1.00", "PL-1992", "PL-KRON86-NH", west) + member("2025", asc, "1.00", "PL-1992", "PL-EVRF2007-NH", west) + member("2025", asc, "1.00", "PL-1992", "PL-EVRF2007-NH", east) +
	                              member("2012", asc, "1.00", "PL-1992", "PL-KRON86-NH", "900 900 900 999 999 999 999 900 900 900"))};
	auto const surveys{group(sheets, {{0.0, 0.0}, {200.0, 0.0}, {200.0, 100.0}, {0.0, 100.0}})};
	REQUIRE(surveys.size() == 2);
	CHECK(surveys[0].year == 2025);
	CHECK(surveys[0].sheets.size() == 2);
	CHECK(surveys[0].covered == doctest::Approx(1.0));
	CHECK(surveys[0].name() == "2025_1.00_laser");
	CHECK(surveys[1].covered == doctest::Approx(0.5));
}

TEST_CASE("terrain sheets: of the box around a slanting line only the sheets which reach it") {
	auto const sheet_at = [](std::string const &West, std::string const &East, std::string const &South, std::string const &North) {
		return member("2025", asc, "1.00", "PL-1992", "PL-EVRF2007-NH", South + " " + West + " " + South + " " + East + " " + North + " " + East + " " + North + " " + West + " " + South + " " + West);
	};
	// a triangle over the first one alone; the second lies in its box, past the squares it touches
	std::vector<glm::dvec2> const area{{100.0, 100.0}, {2900.0, 100.0}, {100.0, 2900.0}};
	auto const surveys{group(parse_index(sheet_at("0", "2000", "0", "2000") + sheet_at("2600", "4000", "2600", "4000")), area)};
	REQUIRE(surveys.size() == 1);
	CHECK(surveys[0].sheets.size() == 1);
}

TEST_CASE("terrain sheets: a square at the edge of the area is made whole, of the sheets past the area too") {
	// the area ends at 1400, its last square at 1500 and the pixel beside it at 1501
	std::vector<glm::dvec2> const area{{100.0, 100.0}, {1400.0, 100.0}, {1400.0, 400.0}, {100.0, 400.0}};
	auto const sheets{parse_index(member("2025", asc, "1.00", "PL-1992", "PL-EVRF2007-NH", "0 0 0 1450 500 1450 500 0 0 0") + member("2025", asc, "1.00", "PL-1992", "PL-EVRF2007-NH", "0 1450 0 3000 500 3000 500 1450 0 1450") +
	                              member("2025", asc, "1.00", "PL-1992", "PL-EVRF2007-NH", "0 1600 0 3000 500 3000 500 1600 0 1600"))};
	auto const surveys{group(sheets, area)};
	REQUIRE(surveys.size() == 1);
	CHECK(surveys[0].sheets.size() == 2);
	CHECK(surveys[0].covered == doctest::Approx(1.0));
}

TEST_CASE("terrain sheets: the squares next to those of the area have their sheets too, apart from its own") {
	// the area touches the square 0,0 alone; a chunk of the terrain at its edge reaches into the square 1,0
	std::vector<glm::dvec2> const area{{100.0, 100.0}, {490.0, 100.0}, {490.0, 400.0}, {100.0, 400.0}};
	auto const sheets{parse_index(member("2025", asc, "1.00", "PL-1992", "PL-EVRF2007-NH", "0 0 0 510 500 510 500 0 0 0") + member("2025", asc, "1.00", "PL-1992", "PL-EVRF2007-NH", "0 510 0 990 500 990 500 510 0 510") +
	                              member("2025", asc, "1.00", "PL-1992", "PL-EVRF2007-NH", "0 1010 0 2000 500 2000 500 1010 0 1010"))};
	auto const surveys{group(sheets, area)};
	REQUIRE(surveys.size() == 1);
	CHECK(surveys[0].sheets.size() == 1);
	REQUIRE(surveys[0].beside.size() == 1);
	CHECK(surveys[0].beside[0].outline[0].x == doctest::Approx(510.0));
	// whole for the nine squares around, in the order they're looked up in; not for those further away
	CHECK(surveys[0].squares.size() == 9);
	CHECK(std::ranges::is_sorted(surveys[0].squares));
	CHECK(std::ranges::binary_search(surveys[0].squares, std::pair{1, 0}));
	CHECK_FALSE(std::ranges::binary_search(surveys[0].squares, std::pair{2, 0}));
}

TEST_CASE("terrain sheets: a grid read, its heights between the pixels") {
	grid read_in;
	REQUIRE(read("ncols 3\r\nnrows 2\r\nxllcenter 10.00\r\nyllcenter 20.00\r\ncellsize 1.00\r\nnodata_value -9999\r\n1 2 3\r\n5 6 -9999\r\n", read_in));
	CHECK(read_in.north == doctest::Approx(21.0));
	float height{0.f};
	REQUIRE(read_in.at(10.5, 20.5, height));
	CHECK(height == doctest::Approx(3.5f));
	// beside one with no height: the nearest one
	REQUIRE(read_in.at(11.2, 20.3, height));
	CHECK(height == doctest::Approx(6.f));
	CHECK_FALSE(read_in.at(11.8, 20.2, height));
	// the strip up to the next sheet has a height, further there's none
	REQUIRE(read_in.at(9.4, 20.5, height));
	CHECK(height == doctest::Approx(3.f));
	CHECK_FALSE(read_in.at(9.0, 20.5, height));
	CHECK_FALSE(read_in.at(10.5, 22.0, height));
	// by the corner of the pixel rather than its middle
	grid cornered;
	REQUIRE(read("ncols 2\nnrows 2\nxllcorner 10\nyllcorner 20\ncellsize 2\n1 2\n3 4\n", cornered));
	CHECK(cornered.west == doctest::Approx(11.0));
	CHECK(cornered.north == doctest::Approx(23.0));
	CHECK_FALSE(read("ncols 3\nnrows 2\nxllcenter 10\nyllcenter 20\ncellsize 1\n1 2 3 5 6\n", cornered)); // cut short
	CHECK_FALSE(read("<html>error</html>", cornered));
}

TEST_CASE("terrain sheets: a sheet in a zone of PUWG 2000") {
	sheet item;
	item.zone = 7;
	// a corner of the sheet 7.173.20.09 (1:2000, 1600 x 1000 m) as the index has it in PUWG 1992, and the one across its side
	auto const first{in_system(item, {633336.841368, 487189.033170})};
	auto const second{in_system(item, {634935.588845, 487233.167468})};
	CHECK(first.x == doctest::Approx(7500000.0 + 1600.0 * std::round((first.x - 7500000.0) / 1600.0)).epsilon(1e-9));
	CHECK(second.x - first.x == doctest::Approx(1600.0).epsilon(1e-4));
	CHECK(std::abs(second.y - first.y) < 0.05);
}

TEST_CASE("terrain sheets: the axes of a file the other way round are put right") {
	sheet item;
	item.outline = {{634000.0, 486000.0}, {634002.0, 486000.0}, {634002.0, 486002.0}, {634000.0, 486002.0}};
	grid swapped;
	REQUIRE(read("ncols 3\nnrows 3\nxllcenter 486000\nyllcenter 634000\ncellsize 1\n1 1 1 1 1 1 1 1 1\n", swapped));
	place(item, swapped);
	CHECK(swapped.west == doctest::Approx(634000.0));
	CHECK(swapped.north == doctest::Approx(486002.0));
	auto const right{swapped};
	place(item, swapped);
	CHECK(swapped.west == right.west);
}
