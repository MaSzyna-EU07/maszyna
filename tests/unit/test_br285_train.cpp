#include "stdafx.h"

#include <cstddef>
#include <format>
#include <string>
#include <vector>

#include "doctest.h"
#include "br285.h"
#include "consist.h"
#include "physics/brakes.h"

// the BR 285 (Bombardier TRAXX F140 DE) at the head of a train: docs/br285_v1/br285.fiz read by the parser of the game,
// with wagons of the tests' data behind it

using test::definition;
using namespace test::br285;

namespace {

// when the brake of each vehicle behind the locomotive came on, from the moment the locomotive vents its pipe [s]: its
// pipe 0.5 bar under what it was charged to, its cylinders over 0.1 bar; under 0 not yet
struct arrival {
	std::vector<double> pipe;
	std::vector<double> cylinder;
};

} // namespace

TEST_CASE("br285: brake pipe wave in a 600 m train") {
	// br285.md 9.2 T24: 40 wagons of 15 m behind the locomotive, an emergency application; the reference model has the
	// wave of the pipe run at 250 m/s (UIC 540), the last wagon braking 2.45 s after the locomotive's valve, the first
	// one after 0.11 s. the game has no speed of a wave: the pipe of a train is the pipes of its vehicles exchanging air
	// through their hoses (physics::Vehicle::UpdatePipeCouplers()), shared by every train, so the delay is what that
	// exchange and the wagons' distributors give, measured here and printed. the shared pneumatics are not tuned for
	// the BR 285. the reference model's time is when the force of a wagon begins to rise (x / 250 m/s), here when its
	// cylinders pass 0.1 bar; its 250 m/s is the least UIC 540 lets the signal of an emergency application run at (Z-36;
	// L: 200 to 280 m/s). held: the last wagon brakes after the first, and the signal runs the 600 m at no less than
	// 250 m/s. measured (21.12.2026): the cylinders of the first wagon over 0.1 bar after 0.66 s, the 10th 0.82 s, the
	// 20th 1.17 s, the 30th 1.74 s, the last 2.03 s (296 m/s; -17 % of the 2.45 s); the pipe of the last wagon 0.5 bar
	// down after 2.59 s (an ESt3 begins to fill its cylinders on a smaller drop than 0.5 bar)
	test::consist train;
	train.add(definition::source(br285_fiz), 1);
	constexpr int wagons{40};
	for (int i = 0; i < wagons; ++i) {
		// a two-axle freight wagon with an ESt3, 15 m long, set to P
		auto &wagon{train.add(definition::fiz("3wl_v2/3wl").set("Dimensions", "L", 15.0))};
		REQUIRE(wagon->Dim.L == doctest::Approx(15.0));
		wagon->BrakeDelaySwitch(bdelay_P);
	}
	// the driver's valve of the locomotive in the running position: the train charged and its brakes off
	train[0].hold_brake_pipe(5.0);
	train.run(300.0);
	std::vector<double> charged(train.size());
	for (std::size_t i = 1; i < train.size(); ++i) {
		CAPTURE(i);
		charged[i] = train[i]->brakePipe.Pressure();
		REQUIRE(charged[i] > 4.8);
		REQUIRE(train[i]->brakes.cylinderPressure < 0.05);
	}
	// the emergency application: the locomotive vents its pipe
	train[0].hold_brake_pipe(0.0);
	arrival came{std::vector<double>(train.size(), -1.0), std::vector<double>(train.size(), -1.0)};
	auto time{0.0};
	while (time < 30.0 && (came.cylinder.back() < 0.0 || came.pipe.back() < 0.0)) {
		train.step();
		time += 0.01;
		for (std::size_t i = 1; i < train.size(); ++i) {
			if (came.pipe[i] < 0.0 && train[i]->brakePipe.Pressure() < charged[i] - 0.5) {
				came.pipe[i] = time;
			}
			if (came.cylinder[i] < 0.0 && train[i]->brakes.cylinderPressure > 0.1) {
				came.cylinder[i] = time;
			}
		}
	}
	auto const first{came.cylinder[1]};
	auto const last{came.cylinder.back()};
	MESSAGE(std::format("40 wagons of 15 m, emergency: the pipe 0.5 bar down at the first wagon after {:.2f} s, at the 10th {:.2f} s, the 20th {:.2f} s, the 30th {:.2f} s, the last {:.2f} s (the "
	                    "pipe wave of the reference model at 250 m/s: the first 0.11 s, the last 2.45 s); the cylinders over 0.1 bar at the first after {:.2f} s, the last {:.2f} s",
	                    came.pipe[1], came.pipe[10], came.pipe[20], came.pipe[30], came.pipe.back(), first, last));
	MESSAGE(std::format("the cylinders over 0.1 bar at the 5th {:.2f} s, 10th {:.2f} s, 15th {:.2f} s, 20th {:.2f} s, 25th {:.2f} s, 30th {:.2f} s, 35th {:.2f} s", came.cylinder[5], came.cylinder[10], came.cylinder[15], came.cylinder[20], came.cylinder[25], came.cylinder[30], came.cylinder[35]));
	REQUIRE(first > 0.0);
	REQUIRE(last > 0.0);
	CHECK(last > first);
	// UIC 540: no less than 250 m/s
	MESSAGE(std::format("the signal along the 600 m at {:.0f} m/s", 600.0 / last));
	CHECK(last <= 600.0 / 250.0);
	// the wave goes back along the train: no wagon's pipe falls before that of the one ahead of it
	for (std::size_t i = 2; i < train.size(); ++i) {
		CAPTURE(i);
		CHECK(came.pipe[i] >= came.pipe[i - 1]);
	}
}
