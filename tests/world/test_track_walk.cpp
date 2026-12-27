#include "stdafx.h"
#include "doctest.h"

#include "engine.h"
#include "tracks.h"
#include "vehicles.h"
#include "vehicle/dynamic/trackwalk.h"
#include "world/TrkFoll.h"
#include "world/crossways.h"

#include <algorithm>
#include <cstdlib>
#include <format>
#include <optional>
#include <string>
#include <vector>

// where a search along the tracks (TDynamicObject::find_vehicle(), FindClosedCrossing()) goes at the crossroads of roads, and that it
// goes along the rails as it did before it knew them (vehicle/dynamic/trackwalk.h, world/crossways.h)

namespace {

using doctest::Approx;
using test::Car;
using test::PathEnd;
using test::Railway;
using vehicle_dynamic::TrackWalk;

// crossroads of three or four roads 40 m long, every other one laid towards it, as a scenery joins them
struct Crossing
{
	explicit Crossing(int const Roads)
	{
		std::vector<glm::dvec3> const ways{{0.0, 0.0, -1.0}, {0.2, 0.0, 1.0}, {-1.0, 0.0, 0.1}, {1.0, 0.0, 0.0}};
		std::vector<glm::dvec3> ends;
		for (auto end = 0; end < Roads; ++end)
		{
			ends.push_back((5.0 + end) * glm::normalize(ways[end]));
		}
		crossing = &railway.crossroads("crossing", ends);
		for (auto end = 0; end < Roads; ++end)
		{
			auto const farend{ends[end] + 40.0 * glm::normalize(ways[end])};
			auto const name{std::format("road{}", end)};
			auto const outwards{leads_away(end)};
			auto &road{outwards ? railway.straight(name, ends[end], farend) : railway.straight(name, farend, ends[end])};
			road.iCategoryFlag = 2;
			railway.join_road(road, outwards ? PathEnd::start : PathEnd::end, *crossing, end);
			// the end of the crossroads the road is joined to, as TTrack::ConnectNextNext() and the like put it down
			(outwards ? road.iPrevDirection : road.iNextDirection) = end;
			roads.push_back(&road);
		}
		test::take_journal();
	}
	static bool leads_away(int const End) { return End % 2 == 0; }
	// the walk of a vehicle on the road of the End which goes to the crossing
	TrackWalk from(int const End) const { return {roads[End], leads_away(End) ? -1 : 1, 0}; }

	Railway railway;
	TTrack *crossing{nullptr};
	std::vector<TTrack *> roads;
};

// goes with the walk to the first track Sought, the way the driver wishes. returns: how far its start is from the end of the first track
template <typename Sought_> std::optional<double> distance_to(TrackWalk Walk, int const Wish, Sought_ const &Sought)
{
	auto covered{0.0};
	while (Walk.Next([Wish](TTrack const &) { return Wish; }))
	{
		if (Sought(*Walk.Track()))
		{
			return covered;
		}
		covered += Walk.Length();
	}
	return std::nullopt;
}

// the names of the tracks of the walk on from the first one, with the direction it goes along each
std::string tracks_of(TrackWalk Walk)
{
	std::string text;
	while (Walk.Next([](TTrack const &) { return 0; }))
	{
		text += std::format("{}{} ", Walk.Direction() > 0 ? "+" : "-", Walk.Track()->name());
	}
	return text;
}

// the codes of the ways through a crossroads which start at the end From
std::vector<int> ways_from(int const Roads, int const From)
{
	std::vector<int> ways;
	for (auto way = -cross_ways::Count(Roads); way <= cross_ways::Count(Roads); ++way)
	{
		if (way != 0 && cross_ways::End(Roads, -way) == From)
		{
			ways.push_back(way);
		}
	}
	return ways;
}

// a real axle goes over the crossroads from the road of the End by the Way, and the walk has to get where it got
void check_against_axle(int const Roads, int const End, int const Way)
{
	CAPTURE(Roads);
	CAPTURE(End);
	CAPTURE(Way);
	test::reset_engine();
	Crossing const place{Roads};
	Car car{"car"};
	test::wish_way(car, Way);
	auto &axle{car.object().Axle0};
	auto const away{Crossing::leads_away(End)};
	axle.Init(place.roads[End], &car.object(), away ? -1.0 : 1.0);
	// 5 m short of the crossing, and over it: no way of it is longer than 17 m
	REQUIRE(axle.Move(away ? -5.0 : 35.0, false));
	REQUIRE(axle.Move(30.0, false));

	// the way told the other way round, as one come by is, leads to the same road
	for (auto const wish : {Way, -Way})
	{
		auto walk{place.from(End)};
		REQUIRE(walk.Next([wish](TTrack const &) { return wish; }));
		CHECK(walk.Track() == place.crossing);
		CHECK(walk.Way() == Way);
		REQUIRE(walk.Next([wish](TTrack const &) { return wish; }));
		CHECK(walk.Track() == axle.GetTrack());
		CHECK(walk.Direction() == (axle.GetDirection() > 0.0 ? 1 : -1));
	}
}

// the walk along the rails makes the very steps of NextTrack(), to the end of the line
void check_against_next_track(TTrack const &Track, int const Direction)
{
	TrackWalk walk{&Track, Direction, 0};
	TTrack const *next{&Track};
	auto going{Direction};
	while (next != nullptr)
	{
		next = vehicle_dynamic::NextTrack(next, going);
		CHECK(walk.Next([](TTrack const &) { return 0; }) == (next != nullptr));
		CHECK(walk.Track() == next);
		CHECK(walk.Direction() == going);
		CHECK(walk.Way() == 0);
		CHECK_FALSE(walk.Crossed());
	}
}

} // namespace

TEST_CASE("track walk: a vehicle ahead is found on the road turned into, and not on the ones passed by") {
	test::reset_engine();
	Crossing const place{3};
	Car standing{"standing"};
	auto const occupied = [](TTrack const &Track) { return false == Track.Dynamics.empty(); };
	// it stands on the road of the end 2, off the first path of the crossroads (0 to 1)
	place.roads[2]->Dynamics.push_back(&standing.object());

	auto const turning{distance_to(place.from(1), 3, occupied)};
	REQUIRE(turning.has_value());
	CHECK(*turning == Approx(place.crossing->SwitchExtension->Segments[2]->GetLength()));
	CHECK(distance_to(place.from(0), -2, occupied).has_value());
	// straight on it's out of the way
	CHECK_FALSE(distance_to(place.from(1), -1, occupied).has_value());
	CHECK_FALSE(distance_to(place.from(0), 1, occupied).has_value());

	// and on the straight road it matters to the one going there only
	place.roads[2]->Dynamics.clear();
	place.roads[0]->Dynamics.push_back(&standing.object());
	CHECK(distance_to(place.from(1), -1, occupied).has_value());
	CHECK_FALSE(distance_to(place.from(1), 3, occupied).has_value());
	place.roads[0]->Dynamics.clear();
}

TEST_CASE("track walk: a closed level crossing is found on the road turned into, and not on the ones passed by") {
	test::reset_engine();
	Crossing place{3};
	// the crossing lies past a short piece of the road of the end 2, laid against it
	auto const joint{place.roads[2]->Segment->FastGetPoint_1()};
	auto &beyond{place.railway.straight("beyond", joint + glm::dvec3{-30.0, 0.0, 0.0}, joint)};
	beyond.iCategoryFlag = 2;
	place.railway.join(*place.roads[2], PathEnd::end, beyond, PathEnd::end);
	auto const closed = [&beyond](TTrack const &Track) { return &Track == &beyond; };

	auto const turning{distance_to(place.from(1), 3, closed)};
	REQUIRE(turning.has_value());
	CHECK(*turning == Approx(place.crossing->SwitchExtension->Segments[2]->GetLength() + 40.0));
	CHECK_FALSE(distance_to(place.from(1), -1, closed).has_value());
	CHECK_FALSE(distance_to(place.from(0), 1, closed).has_value());

	// the walk tells that a crossroads was passed, for the distances to be measured along the road from there on
	auto walk{place.from(1)};
	auto const wish = [](TTrack const &) { return 3; };
	CHECK_FALSE(walk.Crossed());
	REQUIRE(walk.Next(wish));
	CHECK(walk.Way() == 3);
	CHECK_FALSE(walk.Crossed());
	REQUIRE(walk.Next(wish));
	CHECK(walk.Way() == 0);
	CHECK(walk.Crossed());
	REQUIRE(walk.Next(wish));
	CHECK(walk.Direction() == -1);
	CHECK_FALSE(walk.Next(wish));
	CHECK(walk.Track() == nullptr);
}

TEST_CASE("track walk: it goes where the axles of the vehicle go, from every road by every way") {
	for (auto const roads : {3, 4})
	{
		for (auto end = 0; end < roads; ++end)
		{
			for (auto const way : ways_from(roads, end))
			{
				check_against_axle(roads, end, way);
			}
		}
	}
}

TEST_CASE("track walk: with no way picked it goes straight on") {
	test::reset_engine();
	Crossing const place{4};
	struct Case
	{
		int end;
		int wish;
		int straight; // the end it gets to
	};
	// 0: none picked; the way 5 doesn't touch the end 1, and 7 is no way at all
	for (auto const &entry : {Case{0, 0, 1}, Case{1, 0, 0}, Case{2, 0, 3}, Case{3, 0, 2}, Case{1, 5, 0}, Case{0, 7, 1}})
	{
		auto const wish{entry.wish};
		CAPTURE(entry.end);
		CAPTURE(wish);
		auto walk{place.from(entry.end)};
		REQUIRE(walk.Next([wish](TTrack const &) { return wish; }));
		REQUIRE(walk.Next([wish](TTrack const &) { return wish; }));
		CHECK(walk.Track() == place.roads[entry.straight]);
	}
}

TEST_CASE("track walk: it starts on the crossroads by the way the vehicle is on, and sets nothing") {
	test::reset_engine();
	Crossing const place{3};
	auto const noway = [](TTrack const &) { return 0; };
	// another vehicle drove the first way last
	auto const *const set{place.crossing->Segment.get()};
	for (auto const way : {1, -1, 2, -2, 3, -3})
	{
		CAPTURE(way);
		TrackWalk walk{place.crossing, way > 0 ? 1 : -1, way};
		CHECK(walk.Length() == Approx(place.crossing->SwitchExtension->Segments[std::abs(way) - 1]->GetLength()));
		REQUIRE(walk.Next(noway));
		CHECK(walk.Track() == place.roads[cross_ways::End(3, way)]);
		CHECK(walk.Crossed());
	}
	CHECK(place.crossing->Segment.get() == set);
	CHECK(test::take_journal().empty());
}

TEST_CASE("track walk: along the rails it goes from track to track as before, by the way a switch is set to") {
	test::reset_engine();
	Railway railway;
	using enum PathEnd;
	auto &approach{railway.straight("approach", {0.0, 0.0, 0.0}, {0.0, 0.0, 64.0})};
	auto &points{railway.turnout("points", {0.0, 0.0, 64.0}, {0.0, 0.0, 96.0}, {3.0, 0.0, 96.0})};
	auto &straight{railway.straight("straight", {0.0, 0.0, 96.0}, {0.0, 0.0, 160.0})};
	// this one laid towards the switch
	auto &siding{railway.straight("siding", {9.0, 0.0, 160.0}, {3.0, 0.0, 96.0})};
	railway.join(approach, end, points, start);
	railway.join(points, end, straight, start);
	railway.join(points, diverging, siding, end);

	test::set_switch(points, 0);
	CHECK(tracks_of({&approach, 1, 0}) == "+points +straight ");
	CHECK(tracks_of({&straight, -1, 0}) == "-points -approach ");
	test::set_switch(points, 1);
	CHECK(tracks_of({&approach, 1, 0}) == "+points -siding ");
	CHECK(tracks_of({&siding, 1, 0}) == "-points -approach ");

	// the very steps of NextTrack(), which is what the searches along the rails went by
	for (auto const state : {0, 1})
	{
		test::set_switch(points, state);
		for (auto const &track : railway.tracks())
		{
			check_against_next_track(*track, 1);
			check_against_next_track(*track, -1);
		}
	}
	CHECK(test::take_journal().empty());
}

TEST_CASE("crossroads: a vehicle on another way of it is placed by the end the two ways have in common") {
	using cross_ways::PlaceOn;
	// three roads: 1 leads from the end 0 to 1, 3 from 1 to 2, 2 from 2 to 0
	// the same way, the same way round and the other way round
	auto place{PlaceOn(3, 1, 20.0, 1, 5.0, 20.0)};
	REQUIRE(place.has_value());
	CHECK(place->along == Approx(5.0));
	CHECK(place->sense == 1);
	place = PlaceOn(3, -1, 20.0, 1, 5.0, 20.0);
	REQUIRE(place.has_value());
	CHECK(place->along == Approx(15.0));
	CHECK(place->sense == -1);
	// both start at the end 1: from it by -1 to the end 0, the other one by 3 to the end 2, 4 m on
	place = PlaceOn(3, -1, 20.0, 3, 4.0, 14.0);
	REQUIRE(place.has_value());
	CHECK(place->along == Approx(4.0));
	CHECK(place->sense == 1);
	// both lead to the end 1: by 1 from the end 0, the other one by 3 the other way round, 4 m short of that end
	place = PlaceOn(3, 1, 20.0, 3, 4.0, 14.0);
	REQUIRE(place.has_value());
	CHECK(place->along == Approx(16.0));
	CHECK(place->sense == -1);
	// four roads: 1 and 2 only cross each other
	CHECK_FALSE(PlaceOn(4, 1, 20.0, 2, 4.0, 20.0).has_value());
	CHECK_FALSE(PlaceOn(4, 3, 20.0, 5, 4.0, 20.0).has_value());
}

TEST_CASE("crossroads: every end is reached from every other one by one way, and the wish counts only where it touches the end") {
	for (auto const roads : {3, 4})
	{
		for (auto from = 0; from < roads; ++from)
		{
			for (auto to = 0; to < roads; ++to)
			{
				auto const ways{ways_from(roads, from)};
				auto const reach = [roads, to](int const Way) { return cross_ways::End(roads, Way) == to; };
				CHECK(std::ranges::count_if(ways, reach) == (from == to ? 0 : 1));
			}
		}
	}
	CHECK(cross_ways::End(4, 0) == -1);
	CHECK(cross_ways::End(4, 7) == -1);
	CHECK(cross_ways::Route(3, 1, 3) == 3);
	CHECK(cross_ways::Route(3, 2, 3) == -3);
	CHECK(cross_ways::Route(3, 0, 3) == 1);
	CHECK(cross_ways::Route(3, 2, 0) == 2);
	CHECK(cross_ways::Route(3, 0, 5) == 1);
	CHECK(cross_ways::Route(4, 0, 5) == 5);
}
