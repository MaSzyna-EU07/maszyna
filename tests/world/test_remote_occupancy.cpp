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
#include "tracks.h"
#include "vehicles.h"
#include "vehicle/dynamic/cutcouplings.h"
#include "world/TrkFoll.h"

#include <array>
#include <limits>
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

TEST_CASE("remote occupancy: a vehicle shown elsewhere stands there with its body")
{
	test::reset_engine();
	Line line;
	Car car{"scenery"};
	auto &vehicle{car.object()};

	REQUIRE(vehicle.PlaceAxles(at(line.first, 40.0, line.first, 30.0)));
	CHECK(vehicle.GetPosition().z == doctest::Approx(35.0));
	// hidden on the move
	car.runs(15.0);
	vehicle.Hide();
	REQUIRE(vehicle.ShowAt(at(line.last, 40.0, line.last, 30.0)));
	CHECK(vehicle.GetPosition().z == doctest::Approx(163.0));
	CHECK(car.physics().Loc().Y == doctest::Approx(163.0));
	CHECK(car.physics().V() == 0.0);
	CHECK(car.physics().Vel == 0.0);
	// one which wasn't hidden too
	REQUIRE(vehicle.PlaceAxles(at(line.middle, 40.0, line.middle, 30.0)));
	CHECK(vehicle.GetPosition().z == doctest::Approx(99.0));

	vehicle.LiftAxles();
	test::take_journal();
}

TEST_CASE("remote occupancy: a vehicle counted out as it went through a portal isn't counted out again")
{
	test::reset_engine();
	Line line;
	Car car{"gone"};
	auto &vehicle{car.object()};

	REQUIRE(vehicle.PlaceAxles(at(line.first, 40.0, line.first, 30.0)));
	vehicle.Axle0.CountOut();
	vehicle.Axle1.CountOut();
	CHECK(line.counts() == std::array{0, 0, 0});
	vehicle.LiftAxles();
	CHECK(line.counts() == std::array{0, 0, 0});
	test::take_journal();
}

TEST_CASE("remote occupancy: the axles sent have to be where the body is")
{
	test::reset_engine();
	Line line;
	using enum TDynamicObject::PlacesFit;
	using counts = std::array<int, 3>;
	glm::dvec3 const front{0.0, 0.0, 1.0};
	auto const places{at(line.first, 40.0, line.first, 30.0)};

	CHECK(TDynamicObject::FitOf(places, {0.0, 0.0, 35.0}, front) == exact);
	CHECK(TDynamicObject::FitOf(places, {0.5, 0.0, 35.0}, front) == exact);
	// beside the track, as a car on a road or a vehicle off the rails, or facing elsewhere: drawn, but in no collision
	CHECK(TDynamicObject::FitOf(places, {3.0, 0.0, 35.0}, front) == beside);
	CHECK(TDynamicObject::FitOf(places, {0.0, 0.0, 35.0}, {1.0, 0.0, 0.0}) == beside);
	CHECK(TDynamicObject::FitOf(places, {0.0, 0.0, 35.0}, -front) == beside);
	// a section occupied away from the place the train is drawn at
	CHECK(TDynamicObject::FitOf(at(line.last, 40.0, line.last, 30.0), {0.0, 0.0, 35.0}, front) == elsewhere);
	CHECK(TDynamicObject::FitOf(places, {0.0, 0.0, 50.0}, front) == elsewhere);
	// one axle far off, both at one point, on no track, and a place that isn't one
	CHECK(TDynamicObject::FitOf(at(line.first, 60.0, line.first, 10.0), {0.0, 0.0, 35.0}, front) == elsewhere);
	CHECK(TDynamicObject::FitOf(at(line.last, 60.0, line.first, 4.0), {0.0, 0.0, 96.0}, front) == elsewhere);
	CHECK(TDynamicObject::FitOf(at(line.first, 35.0, line.first, 35.0), {0.0, 0.0, 35.0}, front) == elsewhere);
	CHECK(TDynamicObject::FitOf(at(nullptr, 40.0, line.first, 30.0), {0.0, 0.0, 35.0}, front) == elsewhere);
	CHECK(TDynamicObject::FitOf(places, glm::dvec3{std::numeric_limits<double>::quiet_NaN()}, front) == elsewhere);

	// looking changes nothing on the tracks
	CHECK(line.counts() == counts{0, 0, 0});
	CHECK(test::take_journal().empty());
}

TEST_CASE("remote occupancy: a vehicle longer than its first track is put on it without a switch thrown or a track made")
{
	test::reset_engine();
	Railway railway;
	auto &shorttrack{railway.straight("short", {0.0, 0.0, 0.0}, {0.0, 0.0, 6.0})};
	// joined by the end of its straight way, and set for the other one: an axle running onto it from there would throw it
	auto &turnout{railway.turnout("switch", {0.0, 0.0, 46.0}, {0.0, 0.0, 6.0}, {4.0, 0.0, 6.0})};
	railway.join(shorttrack, PathEnd::end, turnout, PathEnd::end);
	test::set_switch(turnout, 1);
	Car car{"remote"};
	auto &vehicle{car.object()};
	vehicle.fAxleDist = 12.f;
	auto const forced = [] {
		return test::take_journal().find("forced") != std::string::npos;
	};

	// as Init() moves the axles of the vehicles of the scenery, from the start of the track
	vehicle.Axle0.Init(&shorttrack, &vehicle, 1.0);
	vehicle.Axle0.Move(9.0, false);
	CHECK(vehicle.Axle0.GetTrack() == &turnout);
	CHECK(turnout.GetSwitchState() == 0);
	CHECK(forced());
	vehicle.LiftAxles();
	test::set_switch(turnout, 1);
	test::take_journal();

	for (auto const distance : {-20.0, 0.0, 3.0, 6.0, 100.0})
	{
		for (auto const direction : {1, 0})
		{
			vehicle.iDirection = direction;
			REQUIRE(vehicle.PlaceInside(shorttrack, distance));
			auto const places{vehicle.AxlePlaces()};
			CHECK(places[0].track == &shorttrack);
			CHECK(places[1].track == &shorttrack);
			CHECK(places[0].distance - places[1].distance == doctest::Approx(direction != 0 ? 6.0 : -6.0));
			CHECK(vehicle.MyTrack == &shorttrack);
			vehicle.LiftAxles();
		}
	}
	CHECK(turnout.GetSwitchState() == 1);
	auto const journal{test::take_journal()};
	CHECK(journal.find("forced") == std::string::npos);
	CHECK(journal.find("track made") == std::string::npos);

	// on a longer one where it's told to
	auto &longtrack{railway.straight("long", {10.0, 0.0, 0.0}, {10.0, 0.0, 64.0})};
	vehicle.iDirection = 1;
	REQUIRE(vehicle.PlaceInside(longtrack, 30.0));
	CHECK(vehicle.AxlePlaces()[0].distance == doctest::Approx(36.0));
	CHECK(vehicle.AxlePlaces()[1].distance == doctest::Approx(24.0));
	vehicle.LiftAxles();
	test::take_journal();
}

namespace {

// a wagon and a locomotive coupled on the first track of the line, the locomotive ahead
struct Coupled
{
	Coupled()
	{
		REQUIRE(wagon.object().PlaceAxles(at(line.first, 20.0, line.first, 10.0)));
		REQUIRE(loco.object().PlaceAxles(at(line.first, 40.0, line.first, 30.0)));
		REQUIRE(loco.physics().Attach(VehicleEnd::rear, VehicleEnd::front, &wagon.physics(), flags, true, false));
		auto &ahead{wagon.physics().Neighbours[VehicleEnd::front]};
		ahead.vehicle = &loco.object();
		ahead.vehicle_end = NumberOf(VehicleEnd::rear);
		auto &behind{loco.physics().Neighbours[VehicleEnd::rear]};
		behind.vehicle = &wagon.object();
		behind.vehicle_end = NumberOf(VehicleEnd::front);
	}
	~Coupled()
	{
		loco.object().LiftAxles();
		wagon.object().LiftAxles();
		test::take_journal();
	}
	Coupled(Coupled const &) = delete;
	Coupled &operator=(Coupled const &) = delete;

	bool coupled()
	{
		auto const &rear{loco.physics().Couplers[VehicleEnd::rear]};
		auto const &front{wagon.physics().Couplers[VehicleEnd::front]};
		return rear.Connected == &wagon.physics() && front.Connected == &loco.physics() && rear.CouplingFlag == flags && front.CouplingFlag == flags;
	}
	bool apart()
	{
		return loco.physics().Couplers[VehicleEnd::rear].Connected == nullptr && wagon.physics().Couplers[VehicleEnd::front].Connected == nullptr;
	}

	CouplingSet const flags{Coupling::coupler | Coupling::brakeHose | Coupling::heating};
	Line line;
	Car wagon{"wagon"};
	Car loco{"loco"};
	CutCouplings cut;
};

} // namespace

TEST_CASE("remote occupancy: a locomotive hidden is uncoupled from its wagon, and coupled again as it was when it comes back")
{
	test::reset_engine();
	Coupled train;
	// stretched, as a screw coupler can't be uncoupled by hand
	train.loco.physics().Neighbours[VehicleEnd::rear].distance = 0.1f;
	train.cut.Cut(train.loco.object(), VehicleEnd::rear);
	CHECK(train.apart());
	train.loco.object().Hide();

	SUBCASE("both where they were")
	{
		// not while it's away
		CHECK(train.cut.Restore().empty());
		CHECK(train.apart());
		// what the wagon found ahead of it in the meantime
		train.wagon.physics().Neighbours[VehicleEnd::front] = {};
		REQUIRE(train.loco.object().Show());
		auto const vehicles{train.cut.Restore()};
		REQUIRE(vehicles.size() == 1);
		CHECK(vehicles.front() == &train.loco.object());
		CHECK(train.coupled());
		CHECK(train.wagon.physics().Neighbours[VehicleEnd::front].vehicle == &train.loco.object());
		// once
		train.loco.physics().Dettach(VehicleEnd::rear, true);
		CHECK(train.cut.Restore().empty());
		CHECK(train.apart());
	}
	SUBCASE("the wagon went elsewhere")
	{
		REQUIRE(train.wagon.object().PlaceAxles(at(train.line.first, 18.0, train.line.first, 8.0)));
		REQUIRE(train.loco.object().Show());
		CHECK(train.cut.Restore().empty());
		CHECK(train.apart());
		// also when it's back later
		REQUIRE(train.wagon.object().PlaceAxles(at(train.line.first, 20.0, train.line.first, 10.0)));
		CHECK(train.cut.Restore().empty());
	}
	SUBCASE("the wagon is on its way through")
	{
		train.wagon.runs(5.0);
		REQUIRE(train.loco.object().Show());
		CHECK(train.cut.Restore().empty());
		CHECK(train.apart());
	}
	SUBCASE("something else was coupled to the wagon")
	{
		Car other{"other"};
		REQUIRE(other.physics().Attach(VehicleEnd::rear, VehicleEnd::front, &train.wagon.physics(), Coupling::coupler, true, false));
		REQUIRE(train.loco.object().Show());
		CHECK(train.cut.Restore().empty());
		CHECK(train.wagon.physics().Couplers[VehicleEnd::front].Connected == &other.physics());
		other.physics().Dettach(VehicleEnd::rear, true);
	}
	SUBCASE("the wagon hidden for another player when the locomotive comes back")
	{
		train.wagon.object().Hide();
		REQUIRE(train.loco.object().Show());
		CHECK(train.cut.Restore().empty());
		REQUIRE(train.wagon.object().Show());
		CHECK(train.cut.Restore().size() == 1);
		CHECK(train.coupled());
	}
}
