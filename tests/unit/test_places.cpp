#include "stdafx.h"
#include "doctest.h"
#include "editor/editorPlaces.hpp"

#include <algorithm>
#include <cmath>
#include <string>

namespace
{

std::string first_found(std::string_view const Query)
{
	auto const found{editor_places::find(Query, 10)};
	return found.empty() ? std::string{} : std::string{editor_places::all()[found.front()].name};
}

} // namespace

TEST_CASE("places: every place has a name and a finite position in Poland")
{
	auto const places{editor_places::all()};
	CHECK(places.size() > 40000);
	std::size_t broken{0};
	for (auto const &place : places)
	{
		auto const degrees{editor_places::degrees(place)};
		if (place.name == nullptr || place.where == nullptr || place.name[0] == '\0' || false == degrees.has_value() || false == std::isfinite(degrees->x) || false == std::isfinite(degrees->y))
			++broken;
	}
	CHECK(broken == 0);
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
	CHECK(first_found("zabkowice slaskie") == "Ząbkowice Śląskie");
	CHECK(first_found("WARSZAWA") == "Warszawa");
	CHECK(first_found("lodz") == "Łódź");
	auto const found{editor_places::find("nowa wies", 200)};
	REQUIRE(false == found.empty());
	CHECK(std::string{editor_places::all()[found.front()].name}.starts_with("Nowa Wieś"));
}

TEST_CASE("places: a query too short, empty, of white space or of nothing found gives nothing")
{
	CHECK(editor_places::find("", 10).empty());
	CHECK(editor_places::find("a", 10).empty());
	CHECK(editor_places::find("  w  ", 10).empty());
	CHECK(editor_places::find("qqqxxzz", 10).empty());
	CHECK(editor_places::find("\xFF\xFE\xFD", 10).empty());
	CHECK(editor_places::find("warszawa", 0).empty());
}

TEST_CASE("places: the search gives at most as many as asked, each once")
{
	auto const found{editor_places::find("ow", 50)};
	CHECK(found.size() == 50);
	auto sorted{found};
	std::ranges::sort(sorted);
	CHECK(std::ranges::adjacent_find(sorted) == sorted.end());
	for (auto const index : found)
		CHECK(index < editor_places::all().size());
}
