/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "doctest.h"

#include "engine.h"
#include "network/mp_tracks.h"
#include "tracks.h"
#include "vehicles.h"

#include <algorithm>
#include <string>

// the events of the tracks the vehicle of another player goes over (network::TrackEvents): the same ones, in the same order, as in the
// game of that player, whose vehicle runs along the tracks

namespace {

using network::TrackEvents;
using test::Car;
using test::PathEnd;
using test::Railway;

// an event of each kind on the track
void give_events(TTrack &Track)
{
	Track.m_events = true;
	auto const named = [&Track](std::string const &Kind) { return TTrack::event_sequence{{Track.name() + Kind, nullptr}}; };
	Track.m_events0 = named("0");
	Track.m_events0all = named("0all");
	Track.m_events1 = named("1");
	Track.m_events1all = named("1all");
	Track.m_events2 = named("2");
	Track.m_events2all = named("2all");
}

// a long track, one of 5 m the train goes over between two states, one laid the other way, and a long one
struct Line
{
	Line()
	{
		using enum PathEnd;
		first = &railway.straight("first", {0.0, 0.0, 0.0}, {0.0, 0.0, 64.0});
		tiny = &railway.straight("tiny", {0.0, 0.0, 64.0}, {0.0, 0.0, 69.0});
		turned = &railway.straight("turned", {0.0, 0.0, 133.0}, {0.0, 0.0, 69.0});
		last = &railway.straight("last", {0.0, 0.0, 133.0}, {0.0, 0.0, 333.0});
		railway.join(*first, end, *tiny, start);
		railway.join(*tiny, end, *turned, end);
		railway.join(*turned, start, *last, start);
		for (auto *track : {first, tiny, turned, last})
		{
			give_events(*track);
		}
	}
	Railway railway;
	TTrack *first{nullptr};
	TTrack *tiny{nullptr};
	TTrack *turned{nullptr};
	TTrack *last{nullptr};
};

// the events out of the journal, without what else is told and without those of the tracks a vehicle is only put on
std::string events_told()
{
	std::string events;
	std::string const journal{test::take_journal()};
	std::size_t from{0};
	while (from < journal.size())
	{
		auto const end{journal.find('\n', from)};
		from = std::min(journal.find_first_not_of(' ', from), end); // the lines are indented
		auto const line{journal.substr(from, end - from)};
		if (auto const place{line.find(" for ")}; place != std::string::npos && line.find(" up to ") == std::string::npos)
		{
			events += line.substr(0, place) + ' ';
		}
		from = end == std::string::npos ? journal.size() : end + 1;
	}
	return events;
}

// a vehicle at the front of the line, going along z
void put(Car &Vehicle, TTrack &Track)
{
	auto &object{Vehicle.object()};
	object.Axle0.Belong(&object);
	object.Axle1.Belong(&object);
	REQUIRE(object.PlaceAxles({AxlePlace{&Track, 0, 20.0, 1.0, 3, 3}, AxlePlace{&Track, 0, 12.0, 1.0, 3, 3}}));
	object.vFront = {0.0, 0.0, 1.0};
	test::take_journal();
}

// takes both cars along by the Step so many times: the own one runs, the other one is put where it is
void ride(Car &Own, Car &Other, TrackEvents &Events, double const Step, int const Times, bool const Driver)
{
	std::string own;
	std::string other;
	for (int i = 0; i < Times; ++i)
	{
		auto &object{Own.object()};
		object.Axle0.Move(Step, Step > 0.0);
		object.Axle1.Move(Step, Step < 0.0);
		own += events_told();
		REQUIRE(Other.object().PlaceAxles(object.AxlePlaces()));
		events_told();
		Events.Placed(Other.object(), Step / 0.05, Driver);
		other += events_told();
	}
	CHECK_FALSE(own.empty());
	CHECK(other == own);
}

} // namespace

TEST_CASE("remote events: the train of another player sets off the events of the tracks as its own game does")
{
	test::reset_engine();
	Line line;
	Car own{"own"};
	Car other{"other"};
	bool driver{true};
	SUBCASE("with its driver")
	{
		own.driven(true);
	}
	SUBCASE("a wagon")
	{
		driver = false;
	}
	put(own, *line.first);
	put(other, *line.first);
	own.runs(10.0);
	TrackEvents events;
	events.Placed(other.object(), 10.0, driver);
	CHECK(events_told().empty());
	// 7 m at a step: over the short track in one
	ride(own, other, events, 7.0, 20, driver);

	own.object().LiftAxles();
	other.object().LiftAxles();
	test::take_journal();
}

TEST_CASE("remote events: once for a track, again on the way back, and none for a jump")
{
	test::reset_engine();
	Line line;
	Car car{"other"};
	auto &vehicle{car.object()};
	TrackEvents events;
	auto const stand{[&](TTrack &Track, double const Distance, double const Speed) {
		REQUIRE(vehicle.PlaceAxles({AxlePlace{&Track, 0, Distance, 1.0, 0, 0}, AxlePlace{&Track, 0, Distance - 8.0, 1.0, 0, 0}}));
		vehicle.vFront = {0.0, 0.0, 1.0};
		test::take_journal();
		events.Placed(vehicle, Speed, true);
		return events_told();
	}};
	CHECK(stand(*line.first, 20.0, 5.0).empty());
	CHECK(stand(*line.first, 21.0, 5.0) == "first2 first2all ");
	CHECK(stand(*line.first, 22.0, 5.0).empty());
	CHECK(stand(*line.first, 21.0, -5.0) == "first1 first1all ");
	CHECK(stand(*line.first, 20.0, -5.0).empty());
	// standing: for each axle, as long as it stands
	CHECK(stand(*line.first, 20.0, 0.0) == "first0 first0all first0 first0all ");
	// put on the last track: nothing in between is passed, and the events there wait until it goes on
	CHECK(stand(*line.last, 100.0, 5.0).empty());
	CHECK(stand(*line.last, 101.0, 5.0) == "last2 last2all ");

	vehicle.LiftAxles();
	test::take_journal();
}

TEST_CASE("remote events: over a switch set the other way here, the track it's on now still tells")
{
	test::reset_engine();
	Railway railway;
	using enum PathEnd;
	auto &approach{railway.straight("approach", {0.0, 0.0, 0.0}, {0.0, 0.0, 64.0})};
	auto &points{railway.turnout("points", {0.0, 0.0, 64.0}, {0.0, 0.0, 74.0}, {1.0, 0.0, 74.0})};
	auto &straight{railway.straight("straight", {0.0, 0.0, 74.0}, {0.0, 0.0, 138.0})};
	auto &siding{railway.straight("siding", {1.0, 0.0, 74.0}, {5.0, 0.0, 138.0})};
	railway.join(approach, end, points, start);
	railway.join(points, end, straight, start);
	railway.join(points, diverging, siding, start);
	for (auto *track : {&approach, &points, &straight, &siding})
	{
		give_events(*track);
	}
	test::set_switch(points, 0);
	Car car{"other"};
	auto &vehicle{car.object()};
	vehicle.vFront = {0.0, 0.0, 1.0};
	TrackEvents events;
	REQUIRE(vehicle.PlaceAxles({AxlePlace{&approach, 0, 60.0, 1.0, 0, 0}, AxlePlace{&approach, 0, 52.0, 1.0, 0, 0}}));
	events.Placed(vehicle, 20.0, true);
	REQUIRE(vehicle.PlaceAxles({AxlePlace{&siding, 0, 4.0, 1.0, 0, 0}, AxlePlace{&points, 1, 6.0, 1.0, 0, 0}}));
	vehicle.vFront = {0.0, 0.0, 1.0};
	test::take_journal();
	events.Placed(vehicle, 20.0, true);
	auto const told{test::take_journal()};
	CHECK(told.find("siding2 for") != std::string::npos);
	CHECK(told.find("straight") == std::string::npos);
	// the switch isn't thrown for it
	CHECK(told.find("forced") == std::string::npos);
	CHECK(points.GetSwitchState() == 0);

	vehicle.LiftAxles();
	test::take_journal();
}
