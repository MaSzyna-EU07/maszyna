#include "stdafx.h"
#include "doctest.h"
#include "editor/editorParcel.hpp"

TEST_CASE("parcel: the answer of ULDK read into the outer ring of the parcel") {
	parcel::found found;
	std::string error;
	REQUIRE(parcel::read_answer("0\n021903_2.0003.176/5|SRID=2180;POLYGON((0 0,10 0,10 20,0 20,0 0),(2 2,3 2,3 3,2 2))\n", found, error));
	CHECK(found.id == "021903_2.0003.176/5");
	REQUIRE(found.ring.size() == 4); // the closing point dropped, the hole left out
	CHECK(found.ring[2] == glm::dvec2{10.0, 20.0});
}

TEST_CASE("parcel: of a parcel in several parts the largest") {
	parcel::found found;
	std::string error;
	REQUIRE(parcel::read_answer("0\nX|SRID=2180;MULTIPOLYGON(((0 0,1 0,1 1,0 1,0 0)),((5 5,15 5,15 15,5 15,5 5)))", found, error));
	REQUIRE(found.ring.size() == 4);
	CHECK(found.ring[0] == glm::dvec2{5.0, 5.0});
}

TEST_CASE("parcel: an answer of nothing found tells why") {
	parcel::found found;
	std::string error;
	CHECK_FALSE(parcel::read_answer("-1 brak wyników\n", found, error));
	CHECK(error == "-1 brak wyników");
	CHECK_FALSE(parcel::read_answer("0\nX|nothing\n", found, error));
}

TEST_CASE("parcel: the queries") {
	CHECK(parcel::url_at(500000.0, 600000.126) == "https://uldk.gugik.gov.pl/?request=GetParcelByXY&xy=500000.00,600000.13,2180&result=id,geom_wkt&srid=2180");
	CHECK(parcel::url_of("021903_2.0003.176/5") == "https://uldk.gugik.gov.pl/?request=GetParcelById&id=021903_2.0003.176%2F5&result=id,geom_wkt&srid=2180");
}

TEST_CASE("parcel: two parcels side by side made one, a parcel apart refused") {
	std::vector<glm::dvec2> merged;
	std::vector<std::vector<glm::dvec2>> const pair{{{0, 0}, {10, 0}, {10, 10}, {0, 10}}, {{10, 0}, {20, 0}, {20, 10}, {10, 10}}};
	REQUIRE(parcel::merge(pair, merged));
	CHECK(merged.size() == 6);
	std::vector<std::vector<glm::dvec2>> const apart{{{0, 0}, {10, 0}, {10, 10}, {0, 10}}, {{30, 0}, {40, 0}, {40, 10}, {30, 10}}};
	CHECK_FALSE(parcel::merge(apart, merged));
}

TEST_CASE("parcel: an outline with a number that isn't one, or with more points than a parcel has, is refused") {
	parcel::found found;
	std::string error;
	CHECK_FALSE(parcel::read_answer("0\n021903_2.0003.176/5|SRID=2180;POLYGON((1 1,2 nan,3 3,1 1))", found, error));
	CHECK_FALSE(parcel::read_answer("0\n021903_2.0003.176/5|SRID=2180;POLYGON((1 1,2 1e999,3 3,1 1))", found, error));
	CHECK_FALSE(parcel::read_answer("0\n021903_2.0003.176/5|SRID=2180;POLYGON((1 1,2 2x,3 3,1 1))", found, error));
	std::string many{"0\n021903_2.0003.176/5|SRID=2180;POLYGON(("};
	for (int i = 0; i < 20002; ++i)
		many += std::to_string(i) + " " + std::to_string(i % 7) + ",";
	many += "0 0))";
	CHECK_FALSE(parcel::read_answer(many, found, error));
}
