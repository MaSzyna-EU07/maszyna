#include "stdafx.h"
#include "doctest.h"

#include <algorithm>
#include <cmath>

#include "drive.h"
#include "vehicle.h"

// the energy of the electrodynamic brake of an induction motor drive: what the motors take off the wheels, what they give
// back to the line, and the losses of the gear between them (TransEff) and of the motors

using test::definition;
using test::vehicle;

namespace {

test::track const wired{0.3, 0.0, test::catenary_3kv};

// a Traxx, running with its electrodynamic brake at the share asked of it for a second
struct braking_car {
	explicit braking_car(definition const &Definition, double const Velocity, double const Share = 1.0) : car{Definition, 0.0, "eu47", 1} {
		ready = test::start_up(test::driving(car), wired);
		while (car->DirActive <= 0 && car->DirectionForward()) {
			// up to forward
		}
		test::release_brakes(car.physics());
		car.run(5.0, wired);
		car->SetAnPos(Share);
		for (auto step{0}; step < 200; ++step) {
			// the speed held, so that the drive settles
			car->SetV(Velocity / 3.6);
			car.step(wired);
		}
	}
	auto const &state() { return car->inductionMotor.state; }
	// the power the brake takes off the wheels [kW]
	double wheel_power() { return std::abs(car->Ft() * car->V()) * 0.001; }
	// the power of the current given back, without the one the drive draws with no load [kW]
	double returned_power() {
		return -(state().lineCurrent - car->inductionMotor.converter.noLoadCurrent) * car->EngineVoltage * 0.001;
	}
	vehicle car;
	bool ready{false};
};

definition traxx() { return definition::fiz("e186_v2/eu47"); }

} // namespace

TEST_CASE("induction brake: less energy goes back to the line than the wheels give") {
	for (auto const *type : {"e186_v2/eu47", "e6act_v2/e6acta", "vectron_v1/wariant_7w"}) {
		for (auto const speed : {40.0, 60.0, 90.0, 120.0}) {
			CAPTURE(type);
			CAPTURE(speed);
			braking_car braked{definition::fiz(type), speed};
			REQUIRE(braked.ready);
			REQUIRE(braked.wheel_power() > 100.0);
			// the losses of the motors of these are some 4% of what the wheels give, and those of their slip
			auto const returned{braked.returned_power() / braked.wheel_power()};
			CHECK(returned < 0.97);
			CHECK(returned > 0.9);
		}
	}
}
