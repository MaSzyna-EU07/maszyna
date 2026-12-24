#include "stdafx.h"
#include "doctest.h"
#include "editor/editorPlaces.hpp"

#include <limits>
#include <string>
#include <string_view>

namespace
{

// an answer in the form the geocoding service of GUGiK gives for a name, trimmed to the fields read: the results keyed by their
// numbers as text, the positions as text. "10" stands before "2" in the order of text, so the order of the server must be put
// back; there's a result with a broken position, one outside Poland, one without a name and a key which isn't a number
std::string_view constexpr kAnswer{R"({"type":"city","found objects":12,"results":{
  "1":{"city":"Nowa Wieś","voivodeship":"dolnośląskie","county":"bolesławiecki","commune":"Bolesławiec",
       "x":"263939.62","y":"390333.13"},
  "10":{"city":"Nowa Wieś","voivodeship":"mazowieckie","county":"grodziski","commune":"Grodzisk Mazowiecki",
        "x":"615000","y":"480000"},
  "2":{"city":"Kraków","voivodeship":"małopolskie","county":"Kraków","commune":"Kraków",
       "x":567069.04,"y":244248.55},
  "3":{"city":"Bez liczb","x":"nan","y":"244248.55"},
  "4":{"city":"Za granicą","x":"100000","y":"244248.55"},
  "5":{"city":"Zła liczba","x":"567069.04x","y":"244248.55"},
  "6":{"voivodeship":"małopolskie","x":"567069.04","y":"244248.55"},
  "7":{"city":"Bez północy","x":"567069.04"},
  "request":{"city":"Nie numer","x":"567069.04","y":"244248.55"},
  "8":"not a result"
},"request time":0.0005})"};

} // namespace

TEST_CASE("places: an answer of the service gives its places in its order, the commune, the county and the province of each")
{
	auto const found{editor_places::read_answer(kAnswer)};
	REQUIRE(found.has_value());
	REQUIRE(found->size() == 3);
	CHECK((*found)[0].name == "Nowa Wie\xC5\x9B");
	CHECK((*found)[0].where == "Boles\xC5\x82" "awiec, boles\xC5\x82" "awiecki, dolno\xC5\x9Bl\xC4\x85skie");
	CHECK((*found)[0].east == doctest::Approx(263939.62));
	CHECK((*found)[0].north == doctest::Approx(390333.13));
	// the position given as numbers is read too, and a name given twice in a row is written once
	CHECK((*found)[1].name == "Krak\xC3\xB3w");
	CHECK((*found)[1].where == "Krak\xC3\xB3w, ma\xC5\x82opolskie");
	CHECK((*found)[1].east == doctest::Approx(567069.04));
	// "10" after "2"
	CHECK((*found)[2].where == "Grodzisk Mazowiecki, grodziski, mazowieckie");
}

TEST_CASE("places: an address gives the street and the number with the town")
{
	auto const found{editor_places::read_answer(R"({"type":"address","results":{"1":{"city":"Białystok","street":"Lipowa",
	  "number":"10","x":"777897.93","y":"593360.46"}}})")};
	REQUIRE(found.has_value());
	REQUIRE(found->size() == 1);
	CHECK((*found)[0].name == "Bia\xC5\x82ystok, Lipowa 10");
}

TEST_CASE("places: nothing found is an empty list, a text which isn't an answer of the service is none")
{
	auto const nothing{editor_places::read_answer(R"({"type":"city","found objects":0,"results":null,"request time":0.0006})")};
	REQUIRE(nothing.has_value());
	CHECK(nothing->empty());
	CHECK_FALSE(editor_places::read_answer("").has_value());
	CHECK_FALSE(editor_places::read_answer("<html>503 Service Unavailable</html>").has_value());
	CHECK_FALSE(editor_places::read_answer(R"({"error": "bad request"})").has_value());
	CHECK_FALSE(editor_places::read_answer(R"({"results": [1, 2]})").has_value());
	CHECK_FALSE(editor_places::read_answer(R"({"results": {"1": {"city": "Krak)").has_value());
	CHECK_FALSE(editor_places::read_answer("[]").has_value());
}

TEST_CASE("places: a position outside the box of Poland, or not a number, is none")
{
	editor_places::place place{"Z\xC4\x85" "bkowice \xC5\x9Al\xC4\x85skie", "", 331000.0, 296000.0};
	REQUIRE(editor_places::position(place).has_value());
	CHECK(editor_places::position(place)->x == doctest::Approx(331000.0));
	CHECK(editor_places::position(place)->y == doctest::Approx(296000.0));
	place.east = 100000.0;
	CHECK_FALSE(editor_places::position(place).has_value());
	place.east = 331000.0;
	place.north = 850000.0;
	CHECK_FALSE(editor_places::position(place).has_value());
	place.north = std::numeric_limits<double>::quiet_NaN();
	CHECK_FALSE(editor_places::position(place).has_value());
}

TEST_CASE("places: the query is trimmed, its inner white space made one space")
{
	CHECK(editor_places::trimmed("  Nowa \t Wie\xC5\x9B \r\n") == "Nowa Wie\xC5\x9B");
	CHECK(editor_places::trimmed("\xC5\x81\xC3\xB3" "d\xC5\xBA") == "\xC5\x81\xC3\xB3" "d\xC5\xBA");
	CHECK(editor_places::trimmed(" \t ").empty());
	CHECK(editor_places::trimmed("").empty());
}

TEST_CASE("places: the address of a search asks the service for PUWG 1992, the query written as %XX")
{
	auto const url{editor_places::search_url(editor_places::server, " \xC5\x81\xC3\xB3" "d\xC5\xBA  Kaliska&x=1 ")};
	CHECK(url == "https://services.gugik.gov.pl/uug/?request=GetAddress&srid=2180&address=%C5%81%C3%B3d%C5%BA%20Kaliska%26x%3D1");
	CHECK(editor_places::search_url("https://example.org/uug/", "a-b_c.d~e").ends_with("&address=a-b_c.d~e"));
}
