#include "stdafx.h"
#include "doctest.h"

#include "vehicle/trackend.h"

// the end of the railway track as the place where the AI is to stop (TController::tableUpdateTrackEnd). the table
// of an SM42 standing 4 m before a derailer which opens: the derailer, then the last track, 8 m ahead of the head
// and 216 m long, ending in nothing. neither of them imposes a speed, so nothing before the end asks for any
// acceleration (0)

TEST_CASE("track end: a standing train takes the end of the track as its stop") {
	auto const stop{track_end::stop_acceleration(0.0 /* km/h */, 8.0 + 216.0 /* m */)};
	CHECK(stop == 0.0);
	// before, the end didn't count here: the last track became the target with no speed at its beginning, 8 m
	// ahead, closer than the 11 m within which a single locomotive shunting takes no power, and the train stood
	CHECK(track_end::is_target(stop, 0.0));
}

TEST_CASE("track end: a moving train takes the end of the track as its stop") {
	auto const stop{track_end::stop_acceleration(25.0 /* km/h */, 224.0 /* m */)};
	CHECK(stop == doctest::Approx(-25.0 * 25.0 / (25.92 * 224.0)));
	CHECK(track_end::is_target(stop, 0.0));
	// a position before it with a harder stop or a harder slowing down stays the target
	CHECK_FALSE(track_end::is_target(stop, -0.5));
}

TEST_CASE("track end: a position ahead asking for acceleration doesn't hide the end") {
	// a limit of 25 km/h 4 m ahead of a standing train asks for acceleration: the end, asking for none, comes first
	CHECK(track_end::is_target(track_end::stop_acceleration(0.0, 224.0), 6.0));
}
