#include "stdafx.h"
#include "doctest.h"

#include "world/Segment.h"
#include "world/Track.h"
#include "world/roadturn.h"

#include <array>
#include <cmath>
#include <memory>
#include <numbers>

// the speed the AI turns with at crossroads (world/roadturn.h)

namespace {

using std::numbers::pi;

// crossroads with a straight way (1) and a turn by 90 degrees (3), an arc of the radius; the other segments are never made
struct crossroads {
	explicit crossroads(double const Radius) {
		track.eType = tt_Cross;
		for (auto &segment : segments) {
			segment = std::make_shared<TSegment>(&track);
		}
		segments[0]->Init({0.0, 0.0, 0.0}, {0.0, 0.0, 20.0}, 1.0);
		auto const control{4.0 / 3.0 * std::tan(pi / 8.0) * Radius};
		segments[2]->Init({0.0, 0.0, 0.0}, {0.0, 0.0, control}, {Radius - control, 0.0, Radius}, {Radius, 0.0, Radius}, 1.0);
		segments[5].reset();
	}
	road_turn::Way through(int const Route) const { return road_turn::Through(segments, Route); }

	TTrack track{scene::node_data{}};
	std::array<std::shared_ptr<TSegment>, 6> segments;
};

double speed(double const Allowed, double const Radius, int const Route) { return road_turn::Limit(Allowed, Route, crossroads{Radius}.through(Route)); }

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
	crossroads const place{10.0};
	auto const turn{place.through(3)};
	CHECK(turn.length == doctest::Approx(0.5 * pi * 10.0).epsilon(0.01));
	CHECK(turn.turn == doctest::Approx(0.5 * pi).epsilon(0.03));
	auto const back{place.through(-3)};
	CHECK(back.length == doctest::Approx(turn.length));
	CHECK(back.turn == doctest::Approx(turn.turn));
	CHECK(place.through(1).turn == doctest::Approx(0.0));
	// no route, a segment never made, one missing, and one there can't be
	CHECK(place.through(0).length == doctest::Approx(0.0));
	CHECK(place.through(5).length == doctest::Approx(0.0));
	CHECK(place.through(6).length == doctest::Approx(0.0));
	CHECK(place.through(-8).length == doctest::Approx(0.0));
}

TEST_CASE("road turn: a car slows down for the turn, which never lifts the limit of the crossroads") {
	CHECK(speed(-1.0, 10.0, 3) == doctest::Approx(18.0).epsilon(0.03));
	CHECK(speed(-1.0, 10.0, -3) == doctest::Approx(18.0).epsilon(0.03));
	// straight on, and no route picked yet
	CHECK(speed(-1.0, 10.0, 1) == doctest::Approx(-1.0));
	CHECK(speed(50.0, 10.0, 1) == doctest::Approx(50.0));
	CHECK(speed(50.0, 10.0, 0) == doctest::Approx(50.0));
	// straight on from the other end counts as a turn: the one speed there was
	CHECK(speed(50.0, 10.0, -1) == doctest::Approx(30.0));
	CHECK(speed(50.0, 10.0, 3) == doctest::Approx(18.0).epsilon(0.03));
	CHECK(speed(12.0, 10.0, 3) == doctest::Approx(12.0));
	// closed by the scenery: 30 km/h went over the stop before
	CHECK(speed(0.0, 10.0, 3) == doctest::Approx(0.0));
	// a wide turn
	CHECK(speed(-1.0, 60.0, 3) == doctest::Approx(30.0));
}
