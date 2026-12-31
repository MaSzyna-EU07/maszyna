// what a track keeps its region of the logic from being let go of for (simulation/regiontrack.cpp)

#include "stdafx.h"
#include "doctest.h"
#include "engine.h"
#include "tracks.h"

#include "simulation/regiontrack.h"

#include <string>
#include <unordered_set>

using simulation::region_release::refusal_of_inside_track;

TEST_CASE("region let go of: a track with nothing on it doesn't keep its region")
{
	test::reset_engine();
	test::Railway railway;
	auto &track{railway.add("free")};
	railway.isolate(track, "section");
	CHECK(refusal_of_inside_track(&track, {}).empty());
}

TEST_CASE("region let go of: a lane of a road keeps its region, as the road and the junctions go on looking at it")
{
	test::reset_engine();
	test::Railway railway;
	auto &lane{railway.add("lane")};
	auto &road{railway.add("road")}; // any node does, only its address counts
	lane.m_road = &road;
	CHECK(refusal_of_inside_track(&lane, {}) == "its track \"lane\" is a lane of a road");
	lane.m_road = nullptr;
	CHECK(refusal_of_inside_track(&lane, {}).empty());
}

TEST_CASE("region let go of: an isolated section shared with the tracks outside keeps the region")
{
	test::reset_engine();
	test::Railway railway;
	auto &track{railway.add("inside")};
	railway.isolate(track, "section");
	std::unordered_set<TIsolated const *> const shared{track.Isolated.begin(), track.Isolated.end()};
	CHECK(refusal_of_inside_track(&track, shared) == "its isolated section \"section\" reaches tracks outside it");
}

TEST_CASE("region let go of: a switch on the move keeps the region")
{
	test::reset_engine();
	test::Railway railway;
	auto &turnout{railway.turnout("switch", {0.0, 0.0, 0.0}, {0.0, 0.0, 30.0}, {3.0, 0.0, 30.0})};
	REQUIRE(turnout.SwitchExtension != nullptr);
	turnout.SwitchExtension->bMovement = true;
	CHECK(refusal_of_inside_track(&turnout, {}) == "its track \"switch\" is moving");
	turnout.SwitchExtension->bMovement = false;
	CHECK(refusal_of_inside_track(&turnout, {}).empty());
}

TEST_CASE("region let go of: a track buckled during the game keeps the region, as it would come back straight")
{
	test::reset_engine();
	test::Railway railway;
	auto &track{railway.add("curve")};
	track.m_buckledeclared.amplitude = 200.f;
	CHECK(refusal_of_inside_track(&track, {}) == "its track \"curve\" was buckled or straightened during the game");
}
