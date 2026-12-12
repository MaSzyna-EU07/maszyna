#include "stdafx.h"
#include "doctest.h"
#include "editor/editorPlaces.hpp"

#include <limits>
#include <string>
#include <string_view>

namespace
{

// an answer in the form Nominatim gives with format=jsonv2&addressdetails=1, trimmed to the fields read: the positions as text,
// a city, a village, a result with no name of its own, a county, and ones whose position can't be used
std::string_view constexpr kAnswer{R"([
  {"name": "Łódź", "display_name": "Łódź, województwo łódzkie, Polska", "lat": "51.7687323", "lon": "19.4569911",
   "addresstype": "city", "address": {"city": "Łódź", "state": "województwo łódzkie", "country_code": "pl"}},
  {"name": "Nowa Wieś", "lat": "52.1000000", "lon": "20.5000000", "addresstype": "village",
   "address": {"village": "Nowa Wieś", "county": "powiat grodziski", "state": "województwo mazowieckie"}},
  {"name": "", "display_name": "Górno, gmina Górno, powiat kielecki", "lat": 50.8461, "lon": 20.8317, "addresstype": "village",
   "address": {"county": "powiat kielecki", "state": "województwo świętokrzyskie"}},
  {"name": "powiat ząbkowicki", "lat": "50.5567621", "lon": "16.8564374", "addresstype": "county"},
  {"name": "Berlin", "lat": "52.5170365", "lon": "13.3888599", "addresstype": "city"},
  {"name": "Bez liczb", "lat": "nan", "lon": "19.0", "addresstype": "town"},
  {"name": "Bez długości", "lat": "51.0", "addresstype": "town"},
  {"name": "Zła liczba", "lat": "51.0x", "lon": "19.0", "addresstype": "town"},
  "not a result"
])"};

} // namespace

TEST_CASE("places: an answer of the server gives its places, the county and the province of each, the towns marked")
{
	auto const found{editor_places::read_answer(kAnswer)};
	REQUIRE(found.size() == 3);
	CHECK(found[0].name == "Łódź");
	CHECK(found[0].where == "województwo łódzkie");
	CHECK(found[0].town);
	CHECK(found[0].latitude == doctest::Approx(51.7687323));
	CHECK(found[0].longitude == doctest::Approx(19.4569911));
	CHECK(found[1].name == "Nowa Wieś");
	CHECK(found[1].where == "powiat grodziski, województwo mazowieckie");
	CHECK_FALSE(found[1].town);
	// no name of its own: the first part of the name shown, and the position given as numbers is read too
	CHECK(found[2].name == "Górno");
	CHECK(found[2].latitude == doctest::Approx(50.8461));
}

TEST_CASE("places: a text which isn't an answer of the server gives no places")
{
	CHECK(editor_places::read_answer("").empty());
	CHECK(editor_places::read_answer("<html>Bandwidth limit exceeded</html>").empty());
	CHECK(editor_places::read_answer(R"({"error": "Unable to geocode"})").empty());
	CHECK(editor_places::read_answer(R"([{"name": "Łódź", "lat": )").empty());
	CHECK(editor_places::read_answer("[]").empty());
}

TEST_CASE("places: a position outside the box of Poland, or not a number, is none")
{
	editor_places::place place{"Ząbkowice Śląskie", "", 50.5897, 16.8125, true};
	REQUIRE(editor_places::degrees(place).has_value());
	CHECK(editor_places::degrees(place)->x == doctest::Approx(50.5897));
	place.longitude = 13.0;
	CHECK_FALSE(editor_places::degrees(place).has_value());
	place.longitude = 16.8;
	place.latitude = 56.0;
	CHECK_FALSE(editor_places::degrees(place).has_value());
	place.latitude = std::numeric_limits<double>::quiet_NaN();
	CHECK_FALSE(editor_places::degrees(place).has_value());
}

TEST_CASE("places: the query is trimmed, its inner white space made one space")
{
	CHECK(editor_places::trimmed("  Nowa \t Wieś \r\n") == "Nowa Wieś");
	CHECK(editor_places::trimmed("Łódź") == "Łódź");
	CHECK(editor_places::trimmed(" \t ").empty());
	CHECK(editor_places::trimmed("").empty());
}

TEST_CASE("places: the address of a search asks for the settlements of Poland in Polish, the query written as %XX")
{
	auto const url{editor_places::search_url(editor_places::default_server, " Łódź  Kaliska&x=1 ")};
	CHECK(url == "https://nominatim.openstreetmap.org/search?format=jsonv2&addressdetails=1&countrycodes=pl&accept-language=pl"
	             "&featureType=settlement&limit=20&q=%C5%81%C3%B3d%C5%BA%20Kaliska%26x%3D1");
	CHECK(editor_places::search_url("https://example.org/search", "a-b_c.d~e").ends_with("&q=a-b_c.d~e"));
}
