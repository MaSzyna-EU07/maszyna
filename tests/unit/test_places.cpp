#include "stdafx.h"
#include "doctest.h"
#include "editor/editorPlaces.hpp"

#include <algorithm>
#include <sstream>
#include <string>
#include <vector>

namespace
{

// a few lines as tools/places/make_places.py writes them, the towns first
std::string const kFile{"# a comment\n"
                        "Łódź\tpow. Łódź, woj. łódzkie\t517592\t194560\t1\n"
                        "Warszawa\tpow. Warszawa, woj. mazowieckie\t522297\t210122\t1\n"
                        "Ząbkowice Śląskie\tpow. ząbkowicki, woj. dolnośląskie\t505897\t168125\t1\r\n"
                        "Boguszów-Gorce\tpow. wałbrzyski, woj. dolnośląskie\t507553\t161957\t1\n"
                        "Nowa Wieś\tpow. a, woj. b\t520000\t200000\t0\n"
                        "Nowa Wieś Wielka\tpow. c, woj. d\t530000\t180000\t0\n"
                        "Warszawka\tpow. e, woj. f\t510000\t210000\t0\n"
                        "Podgórze Górne\tpow. g, woj. h\t500000\t200000\t0\n"
                        "Górno\tpow. i, woj. j\t508000\t207000\t0\n"
                        "Zagórze\tpow. k, woj. l\t502000\t190000\t0\n"};

editor_places::table places()
{
	std::istringstream input{kFile};
	return editor_places::table{editor_places::read(input)};
}

std::string first_found(editor_places::table const &Places, std::string_view const Query)
{
	auto const found{Places.find(Query, 10)};
	return found.empty() ? std::string{} : Places.all()[found.front()].name;
}

std::vector<std::string> names_found(editor_places::table const &Places, std::string_view const Query)
{
	std::vector<std::string> result;
	for (auto const index : Places.find(Query, 10))
		result.push_back(Places.all()[index].name);
	return result;
}

} // namespace

TEST_CASE("places: a file is read a place a line, the comments and a line break of Windows ignored")
{
	auto const table{places()};
	REQUIRE(table.all().size() == 10);
	auto const &first{table.all().front()};
	CHECK(first.name == "Łódź");
	CHECK(first.where == "pow. Łódź, woj. łódzkie");
	CHECK(first.latitude == 517592);
	CHECK(first.longitude == 194560);
	CHECK(first.town);
	CHECK(table.all()[2].name == "Ząbkowice Śląskie");
	CHECK(table.all()[2].longitude == 168125);
	CHECK_FALSE(table.all()[4].town);
}

TEST_CASE("places: a line which isn't a place, or isn't in Poland, is left out")
{
	std::istringstream input{"\n"
	                         "#\tx\t1\t1\t1\n"
	                         "\tno name\t520000\t200000\t1\n"
	                         "Few\tfields\t520000\n"
	                         "Many\tfields\t520000\t200000\t1\t1\n"
	                         "Text\tlatitude\tfifty\t200000\t1\n"
	                         "Half\tlatitude\t520000.5\t200000\t1\n"
	                         "Huge\tlatitude\t99999999999\t200000\t1\n"
	                         "Kind\tunknown\t520000\t200000\t2\n"
	                         "Paris\tfrance\t488566\t23522\t1\n"
	                         "Zero\tzero\t0\t0\t0\n"
	                         "Kept\tpow. a, woj. b\t520000\t200000\t0\n"};
	auto const read{editor_places::read(input)};
	REQUIRE(read.size() == 1);
	CHECK(read.front().name == "Kept");
	std::istringstream empty;
	CHECK(editor_places::read(empty).empty());
	CHECK(editor_places::table{}.find("warszawa", 10).empty());
}

TEST_CASE("places: a position outside the box of Poland is none")
{
	CHECK_FALSE(editor_places::degrees({"x", "y", 0, 0, false}).has_value());
	CHECK_FALSE(editor_places::degrees({"x", "y", 600000, 200000, false}).has_value());
	CHECK_FALSE(editor_places::degrees({"x", "y", 520000, 300000, false}).has_value());
	CHECK(editor_places::degrees({"x", "y", 522297, 210122, false}).has_value());
}

TEST_CASE("places: the name is folded to lower case without the Polish marks, the spaces and hyphens made one space")
{
	CHECK(editor_places::folded("Ząbkowice Śląskie") == "zabkowice slaskie");
	CHECK(editor_places::folded("  ŁÓDŹ  ") == "lodz");
	CHECK(editor_places::folded("Boguszów-Gorce") == "boguszow gorce");
	CHECK(editor_places::folded("a \t - b") == "a b");
	CHECK(editor_places::folded("") == "");
	CHECK(editor_places::folded("   ") == "");
	// bytes that aren't text, a letter cut in half among them, stay and don't throw
	CHECK(editor_places::folded("\xC4") == "\xC4");
	CHECK(editor_places::folded("\xFF\xFEx") == "\xFF\xFEx");
}

TEST_CASE("places: the search finds a town typed without its marks, the town of a name before the villages")
{
	auto const table{places()};
	CHECK(first_found(table, "zabkowice slaskie") == "Ząbkowice Śląskie");
	CHECK(first_found(table, "WARSZAWA") == "Warszawa");
	CHECK(first_found(table, "lodz") == "Łódź");
	CHECK(first_found(table, "boguszow gorce") == "Boguszów-Gorce");
	CHECK(names_found(table, "warsz") == std::vector<std::string>{"Warszawa", "Warszawka"});
	CHECK(names_found(table, "nowa wies") == std::vector<std::string>{"Nowa Wieś", "Nowa Wieś Wielka"});
}

TEST_CASE("places: a word of the name the query starts counts, though the query is found inside another word first")
{
	auto const table{places()};
	// "gor" is found inside "podgorze" before "gorne", and inside "zagorze" alone: the name starting with it first, then the
	// names with a word starting with it (the town first), then the one with it only inside a word
	CHECK(names_found(table, "gor") == std::vector<std::string>{"Górno", "Boguszów-Gorce", "Podgórze Górne", "Zagórze"});
}

TEST_CASE("places: a query too short, empty, of white space or of nothing found gives nothing")
{
	auto const table{places()};
	CHECK(table.find("", 10).empty());
	CHECK(table.find("a", 10).empty());
	CHECK(table.find("  w  ", 10).empty());
	CHECK(table.find("qqqxxzz", 10).empty());
	CHECK(table.find("\xFF\xFE\xFD", 10).empty());
	CHECK(table.find("warszawa", 0).empty());
}

TEST_CASE("places: the search gives at most as many as asked, each once")
{
	auto const table{places()};
	auto const found{table.find("ow", 3)};
	CHECK(found.size() == 3);
	auto sorted{found};
	std::ranges::sort(sorted);
	CHECK(std::ranges::adjacent_find(sorted) == sorted.end());
	for (auto const index : found)
		CHECK(index < table.all().size());
}
