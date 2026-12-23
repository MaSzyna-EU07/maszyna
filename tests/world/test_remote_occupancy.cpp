#include "stdafx.h"
#include "doctest.h"

#include "engine.h"
#include "tracks.h"
#include "vehicles.h"
#include "world/TrkFoll.h"

#include <array>
#include <string>

// the axles of a vehicle put at given places and taken off again (vehicle/dynamic/trackplace.cpp), as the vehicles of the other
// players of a multiplayer session and the vehicles of the scenery they stand in for are: every axle is counted in its section
// once, and each section is back at none when the vehicle is gone

namespace {

using test::Car;
using test::PathEnd;
using test::Railway;

// three tracks in a line, 64 m each, each a section of its own
struct Line
{
	Line()
	{
		first = &railway.straight("first", {0.0, 0.0, 0.0}, {0.0, 0.0, 64.0});
		middle = &railway.straight("middle", {0.0, 0.0, 64.0}, {0.0, 0.0, 128.0});
		last = &railway.straight("last", {0.0, 0.0, 128.0}, {0.0, 0.0, 192.0});
		railway.join(*first, PathEnd::end, *middle, PathEnd::start);
		railway.join(*middle, PathEnd::end, *last, PathEnd::start);
		for (auto *track : {first, middle, last})
		{
			railway.isolate(*track, "section-" + track->name());
		}
	}

	std::array<int, 3> counts() const
	{
		return {first->Isolated.front()->axles(), middle->Isolated.front()->axles(), last->Isolated.front()->axles()};
	}

	Railway railway;
	TTrack *first{nullptr};
	TTrack *middle{nullptr};
	TTrack *last{nullptr};
};

std::array<AxlePlace, 2> at(TTrack *Front, double const Frontdistance, TTrack *Rear, double const Reardistance)
{
	return {AxlePlace{Front, 0, Frontdistance, 1.0, 0, 0}, AxlePlace{Rear, 0, Reardistance, 1.0, 0, 0}};
}

} // namespace

TEST_CASE("remote occupancy: placed, moved across the tracks and removed, every section is back at none")
{
	test::reset_engine();
	Line line;
	Car car{"remote"};
	auto &vehicle{car.object()};
	using counts = std::array<int, 3>;

	REQUIRE(vehicle.PlaceAxles(at(line.first, 40.0, line.first, 30.0)));
	CHECK(line.counts() == counts{2, 0, 0});
	CHECK(vehicle.MyTrack == line.first);

	// over the joint: one axle in each section
	REQUIRE(vehicle.PlaceAxles(at(line.middle, 5.0, line.first, 59.0)));
	CHECK(line.counts() == counts{1, 1, 0});
	CHECK(vehicle.MyTrack == line.middle);

	// a jump of a whole track, as after a gap in what the player sent
	REQUIRE(vehicle.PlaceAxles(at(line.last, 20.0, line.last, 10.0)));
	CHECK(line.counts() == counts{0, 0, 2});
	CHECK(vehicle.MyTrack == line.last);

	// placed again where it is: nothing counted twice
	REQUIRE(vehicle.PlaceAxles(at(line.last, 20.0, line.last, 10.0)));
	CHECK(line.counts() == counts{0, 0, 2});

	vehicle.LiftAxles();
	CHECK(line.counts() == counts{0, 0, 0});
	CHECK(vehicle.MyTrack == nullptr);
	CHECK(line.last->Dynamics.empty());
	test::take_journal();
}

TEST_CASE("remote occupancy: a hidden vehicle is counted out, and back where it was when it comes back")
{
	test::reset_engine();
	Line line;
	Car car{"scenery"};
	auto &vehicle{car.object()};
	using counts = std::array<int, 3>;

	REQUIRE(vehicle.PlaceAxles(at(line.middle, 5.0, line.first, 59.0)));
	vehicle.Hide();
	CHECK(vehicle.IsHidden());
	CHECK_FALSE(vehicle.bEnabled);
	CHECK(line.counts() == counts{0, 0, 0});
	CHECK(vehicle.MyTrack == nullptr);

	// hidden twice: nothing counted out twice
	vehicle.Hide();
	CHECK(line.counts() == counts{0, 0, 0});

	REQUIRE(vehicle.Show());
	CHECK_FALSE(vehicle.IsHidden());
	CHECK(vehicle.bEnabled);
	CHECK(line.counts() == counts{1, 1, 0});
	auto const places{vehicle.AxlePlaces()};
	CHECK(places[0].track == line.middle);
	CHECK(places[0].distance == doctest::Approx(5.0));
	CHECK(places[1].track == line.first);
	CHECK(places[1].distance == doctest::Approx(59.0));

	vehicle.LiftAxles();
	CHECK(line.counts() == counts{0, 0, 0});
	test::take_journal();
}
