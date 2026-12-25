#include "stdafx.h"
#include "doctest.h"

#include "utilities/utilities.h"
#include "vehicle/Driver.h"
#include "world/Track.h"
#include "world/roadturn.h"

#include <cmath>
#include <numbers>

// the speed the AI turns with at crossroads (world/roadturn.h), and what the speed table makes of it (TSpeedPos::Update())

namespace {

using std::numbers::pi;

// crossroads with a straight way (1) and a turn by 90 degrees (3), an arc of the radius
struct crossroads {
	explicit crossroads(double const Radius) {
		track.eType = tt_Cross;
		track.iCategoryFlag = 2;
		track.Init();
		auto &segments{track.SwitchExtension->Segments};
		segments[0]->Init({0.0, 0.0, 0.0}, {0.0, 0.0, 20.0}, 1.0);
		auto const control{4.0 / 3.0 * std::tan(pi / 8.0) * Radius};
		segments[2]->Init({0.0, 0.0, 0.0}, {0.0, 0.0, control}, {Radius - control, 0.0, Radius}, {Radius, 0.0, Radius}, 1.0);
	}
	double speed(int const Route) {
		TSpeedPos point;
		point.flags = SpeedPointFlag::enabled | SpeedPointFlag::track;
		point.trTrack = &track;
		point.crossRoute = Route;
		point.Update();
		return point.fVelNext;
	}
	TTrack track{scene::node_data{}};
};

} // namespace

TEST_CASE("road turn: the speed goes with the square root of the mean radius, between 10 and 30 km/h") {
	auto const quarter{[](double const Radius) { return road_turn::Speed({0.5 * pi * Radius, 0.5 * pi}); }};
	CHECK(quarter(10.0) == doctest::Approx(18.0));
	CHECK(quarter(20.0) == doctest::Approx(3.6 * std::sqrt(50.0)));
	CHECK(quarter(1.0) == doctest::Approx(10.0));
	CHECK(quarter(100.0) == doctest::Approx(30.0));
	// to the other side
	CHECK(road_turn::Speed({0.5 * pi * 10.0, -0.5 * pi}) == doctest::Approx(18.0));
	// straight on across the main road, or no way known: the one speed there was
	CHECK(road_turn::Speed({20.0, 0.0}) == doctest::Approx(30.0));
	CHECK(road_turn::Speed({}) == doctest::Approx(30.0));
}

TEST_CASE("road turn: the way through the crossroads is read from their segments") {
	crossroads place{10.0};
	auto const turn{place.track.CrossingWay(3)};
	CHECK(turn.length == doctest::Approx(0.5 * pi * 10.0).epsilon(0.01));
	CHECK(turn.turn == doctest::Approx(0.5 * pi).epsilon(0.03));
	auto const back{place.track.CrossingWay(-3)};
	CHECK(back.length == doctest::Approx(turn.length));
	CHECK(back.turn == doctest::Approx(turn.turn));
	CHECK(place.track.CrossingWay(1).turn == doctest::Approx(0.0));
	// no route, a segment never made, and one there can't be
	CHECK(place.track.CrossingWay(0).length == doctest::Approx(0.0));
	CHECK(place.track.CrossingWay(5).length == doctest::Approx(0.0));
	CHECK(place.track.CrossingWay(-8).length == doctest::Approx(0.0));
}

TEST_CASE("road turn: the speed table slows a car for the turn and never lifts the limit of the crossroads") {
	crossroads place{10.0};
	CHECK(place.speed(3) == doctest::Approx(18.0).epsilon(0.03));
	CHECK(place.speed(-3) == doctest::Approx(18.0).epsilon(0.03));
	// straight on
	CHECK(place.speed(1) == doctest::Approx(-1.0));
	place.track.VelocitySet(50.f);
	CHECK(place.speed(1) == doctest::Approx(50.0));
	CHECK(place.speed(3) == doctest::Approx(18.0).epsilon(0.03));
	place.track.VelocitySet(12.f);
	CHECK(place.speed(3) == doctest::Approx(12.0));
	// closed by the scenery: 30 km/h went over the stop before
	place.track.VelocitySet(0.f);
	CHECK(place.speed(3) == doctest::Approx(0.0));
	// a wide turn
	CHECK(crossroads{60.0}.speed(3) == doctest::Approx(30.0));
}
