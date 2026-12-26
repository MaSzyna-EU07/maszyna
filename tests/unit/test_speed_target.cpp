#include "stdafx.h"
#include "doctest.h"

#include "vehicle/speedtarget.h"

#include <utility>
#include <vector>

// what the AI makes for when the railway ends ahead of it: the speed table gone through as TController::TableUpdate()
// does it, with tracks alone. the numbers are those of the code before the rules were moved out of the driver

namespace {

constexpr double no_limit{-1.0};
constexpr double preferred{0.5}; // [m/s2]
constexpr double scan_range{1000.0}; // [m]

double braking_to_stop(double const Velocity, double const Distance) {
	return -Velocity * Velocity / (25.92 * Distance);
}

struct result {
	double desired{100.0};
	double distance{scan_range};
	double velocity{no_limit};
	double acceleration{preferred};
	std::pair<double, double> limit{100.0, -1.0};
	bool passenger_stop{false};
};

speed_target::train running(double const Velocity) {
	return {Velocity, 100.0 /* m long */, preferred, 8.0, 50.0};
}

speed_target::position track(double const Distance, double const Length, double const Velocity, speed_target::train const &Train) {
	speed_target::position position;
	position.distance = Distance;
	position.velocity = Velocity;
	// 0.5 m/s2 of the brakes, with a fifth to spare
	position.braking_distance = 1.2 * Train.velocity * Train.velocity / 25.92 / 0.5;
	position.track_length = Length;
	position.is_track = true;
	position.is_passed = Distance < 0.0;
	return position;
}

// the last track, with nothing past it
std::vector<speed_target::position> last_track(double const Distance, double const Length, double const Velocity, speed_target::train const &Train) {
	auto position{track(Distance, Length, Velocity, Train)};
	position.is_railway_end = true;
	return {position};
}

result go_through(std::vector<speed_target::position> const &Table, speed_target::train const &Train) {
	result result;
	speed_target::state state{result.desired, result.distance, result.velocity, result.acceleration, result.limit, result.passenger_stop};
	for (auto const &position : Table) {
		if (position.velocity < 0.0 && false == position.is_railway_end) {
			continue;
		}
		if (false == speed_target::take(state, position, Train) && result.velocity == 0.0) {
			break;
		}
	}
	return result;
}

} // namespace

TEST_CASE("speed target: a train running to the end of the railway makes for a stop there") {
	auto const train{running(60.0)};
	SUBCASE("on the track before the last one") {
		auto const target{go_through(last_track(150.0, 250.0, no_limit, train), train)};
		CHECK(target.velocity == 0.0);
		CHECK(target.distance == doctest::Approx(400.0));
		CHECK(target.acceleration == doctest::Approx(braking_to_stop(60.0, 400.0)));
		CHECK(target.desired == 100.0);
	}
	SUBCASE("on the last track") {
		auto const target{go_through(last_track(-150.0, 250.0, no_limit, train), train)};
		CHECK(target.velocity == 0.0);
		CHECK(target.distance == doctest::Approx(100.0));
		CHECK(target.acceleration == doctest::Approx(braking_to_stop(60.0, 100.0)));
		CHECK(target.desired == 100.0);
	}
}

TEST_CASE("speed target: the speed of the last track holds on it, and the train stops at its end") {
	auto const train{running(40.0)};
	auto const target{go_through(last_track(-150.0, 250.0, 40.0, train), train)};
	CHECK(target.desired == 40.0);
	CHECK(target.velocity == 0.0);
	CHECK(target.distance == doctest::Approx(100.0));
	CHECK(target.acceleration == doctest::Approx(braking_to_stop(40.0, 100.0)));
}

TEST_CASE("speed target: close to the end of the railway the train is to stand") {
	auto const train{running(5.0)};
	CHECK(go_through(last_track(-245.0, 250.0, 40.0, train), train).desired == 0.0);
	// the last metres, farther than the 8 m the train is to stop within
	CHECK(go_through(last_track(-240.0, 250.0, 40.0, train), train).desired == 40.0);
}

TEST_CASE("speed target: a standing train sees the end of the railway, and isn't held by it from afar") {
	auto const train{running(0.0)};
	auto const target{go_through(last_track(8.0, 216.0, no_limit, train), train)};
	CHECK(target.velocity == 0.0);
	CHECK(target.distance == doctest::Approx(224.0));
	CHECK(target.acceleration == 0.0);
	CHECK(target.desired == 100.0);
}

TEST_CASE("speed target: a lower speed of the last track, close ahead, comes before its end") {
	auto const train{running(80.0)};
	auto const target{go_through(last_track(100.0, 900.0, 40.0, train), train)};
	CHECK(target.velocity == 40.0);
	CHECK(target.distance == doctest::Approx(100.0));
	CHECK(target.acceleration == doctest::Approx((40.0 * 40.0 - 80.0 * 80.0) / (25.92 * 100.0)));
}

TEST_CASE("speed target: a limit before the last track is lost when that track has no speed of its own") {
	// not as it should be, but how it is: the last track takes the place of the limit with no speed at all, 300 m ahead
	auto const train{running(80.0)};
	auto table{last_track(300.0, 600.0, no_limit, train)};
	table.insert(table.begin(), track(100.0, 200.0, 40.0, train));
	auto const target{go_through(table, train)};
	CHECK(target.velocity == no_limit);
	CHECK(target.distance == doctest::Approx(300.0));
	CHECK(target.acceleration == doctest::Approx((40.0 * 40.0 - 80.0 * 80.0) / (25.92 * 100.0)));
}

TEST_CASE("speed target: a closed last track") {
	// from afar the end of it is the target, though the train is to stop at its beginning
	auto const train{running(40.0)};
	auto const afar{go_through(last_track(700.0, 200.0, 0.0, train), train)};
	CHECK(afar.velocity == 0.0);
	CHECK(afar.distance == doctest::Approx(900.0));
	CHECK(afar.acceleration == doctest::Approx(braking_to_stop(40.0, 900.0)));
	// once it has to brake for it, its beginning
	auto const close_by{go_through(last_track(100.0, 200.0, 0.0, train), train)};
	CHECK(close_by.velocity == 0.0);
	CHECK(close_by.distance == doctest::Approx(100.0));
	CHECK(close_by.acceleration == doctest::Approx(braking_to_stop(40.0, 100.0)));
}

TEST_CASE("speed target: a stop before the end of the railway comes first") {
	auto const train{running(40.0)};
	auto table{last_track(-20.0, 400.0, 40.0, train)};
	speed_target::position stop;
	stop.distance = 200.0;
	stop.velocity = 0.0;
	stop.braking_distance = table.front().braking_distance;
	stop.is_passenger_stop = true;
	stop.carries_limit = true;
	table.insert(table.begin(), stop); // the events of a track are before it in the table
	auto const target{go_through(table, train)};
	CHECK(target.distance == doctest::Approx(200.0));
	CHECK(target.velocity == 0.0);
	CHECK(target.passenger_stop);
}
