#include "stdafx.h"
#include "doctest.h"

// the formations of the tracks found in the terrain by the names of the tracks, or by where they lie (editor/editorFormationNames.hpp)

#include "editor/editorFormationNames.hpp"

namespace
{

heightmap::modifier formation(std::string_view const Name, std::vector<glm::dvec2> const &Axis = {})
{
	heightmap::modifier made;
	made.name = Name;
	for (auto const &point : Axis)
		made.points.emplace_back(point, 10.0, 3.5);
	return made;
}

std::string const old_place{formation_names::lying({0.0, 5.0, 0.0}, {0.0, 5.0, 100.0})};
std::string const new_place{formation_names::lying({4.0, 5.0, 0.0}, {4.0, 5.0, 100.0})};

} // namespace

TEST_CASE("formation names: a track with no name goes by its ends in the plan")
{
	CHECK(old_place == "@0.00,0.00>0.00,100.00");
	CHECK(formation_names::lying({-1.005, 7.0, 2.5}, {3.25, -7.0, -4.126}) == "@-1.00,2.50>3.25,-4.13");
	CHECK(formation_names::is_lying(old_place));
	CHECK_FALSE(formation_names::is_lying("tor1"));
}

TEST_CASE("formation names: the formations of a track are those of its paths and pieces too, not of another whose name starts the same")
{
	CHECK(formation_names::of("nmt tor1", "tor1"));
	CHECK(formation_names::of("nmt tor1 1", "tor1"));
	CHECK(formation_names::of("nmt tor1 #2", "tor1"));
	CHECK_FALSE(formation_names::of("nmt tor12", "tor1"));
	CHECK_FALSE(formation_names::of("route tor1", "tor1"));
	CHECK_FALSE(formation_names::of("nmt ", ""));
	CHECK(formation_names::of("nmt " + old_place + " 0 #1", old_place));
}

TEST_CASE("formation names: the formations of a track with no name go along with it")
{
	std::vector const formations{formation("nmt " + old_place + " 0"), formation("nmt " + old_place + " 1 #2"), formation("nmt tor1"), formation("route a - b")};
	auto const carried{formation_names::carry(formations, {{old_place, new_place}})};
	CHECK(carried.gone.empty());
	REQUIRE(carried.renamed.size() == 2);
	CHECK(carried.renamed.at("nmt " + old_place + " 0") == "nmt " + new_place + " 0");
	CHECK(carried.renamed.at("nmt " + old_place + " 1 #2") == "nmt " + new_place + " 1 #2");
	// a track which got a name, and one which stayed
	CHECK(formation_names::carry(formations, {{old_place, "tor2"}}).renamed.at("nmt " + old_place + " 0") == "nmt tor2 0");
	CHECK(formation_names::carry(formations, {{old_place, old_place}}).renamed.empty());
	CHECK(formation_names::carry(formations, {}).renamed.empty());
}

TEST_CASE("formation names: two tracks with no name moved at once, one to where the other lay")
{
	auto const third_place{formation_names::lying({8.0, 5.0, 0.0}, {8.0, 5.0, 100.0})};
	std::vector const formations{formation("nmt " + old_place), formation("nmt " + new_place)};
	auto const both{formation_names::carry(formations, {{old_place, new_place}, {new_place, third_place}})};
	CHECK(both.gone.empty());
	CHECK(both.renamed.at("nmt " + old_place) == "nmt " + new_place);
	CHECK(both.renamed.at("nmt " + new_place) == "nmt " + third_place);
	// onto one which stays: the name is taken
	auto const onto{formation_names::carry(formations, {{old_place, new_place}})};
	CHECK(onto.renamed.empty());
	CHECK(onto.gone == std::vector<std::string>{"nmt " + old_place});
}

TEST_CASE("formation names: a piece of a track lies on the formation of all of it, a track beside it doesn't")
{
	auto const bent{formation("nmt tor1", {{0.0, 0.0}, {0.0, 50.0}, {30.0, 90.0}})};
	CHECK(formation_names::lies_on(bent, {0.2, 25.0}, 0.5));
	CHECK(formation_names::lies_on(bent, {15.0, 70.0}, 0.5));
	CHECK_FALSE(formation_names::lies_on(bent, {4.5, 25.0}, 0.5));
	CHECK_FALSE(formation_names::lies_on(bent, {0.0, -2.0}, 0.5));
	CHECK_FALSE(formation_names::lies_on(formation("nmt tor2"), {0.0, 0.0}, 0.5));
}
