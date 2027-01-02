#include "stdafx.h"
#include "doctest.h"
#include "drive.h"

// the Pesa Gama 111Ed of docs/gama111ed_v1/gama111ed.fiz, that very file, against the charts of the maker's presentation
// (docs/gama111ed-physics.md): the tractive force from the catenary (slide 19, read from the vectors of the chart) and from
// the genset (slide 20, read from its raster, 0.34 kN a pixel)

using test::definition;
using test::track;
using test::vehicle;
using traction_mode = physics::Vehicle::traction_mode;

namespace {

// on a rig: the speed is held, and the wheels are kept from slipping. 300 kN of an 80 t locomotive is more than a dry rail
// takes for sure
track const rig{0.6, 0.0, test::catenary_3kv};
track const rig_no_wire{0.6, 0.0, 0.0};

struct point {
	double speed; // [km/h]
	double force; // [kN]
};

definition gama111ed() {
	return definition::source("docs/gama111ed_v1/gama111ed.fiz");
}

// the speed held for the given time, the vigilance acknowledged; returns the tractive force at the end [kN]
double hold(vehicle &Vehicle, double const Speed, double const Seconds, track const &Track) {
	constexpr double dt{0.01};
	auto const steps{std::lround(Seconds / dt)};
	for (auto step = 0L; step < steps; ++step) {
		if (step % 100 == 0) {
			if (Vehicle->SecuritySystem.is_cabsignal_blinking() && Vehicle->SecuritySystem.has_separate_acknowledge()) {
				Vehicle->SecuritySystem.cabsignal_reset();
			}
			Vehicle->SecuritySystemReset();
		}
		Vehicle->SetSpeedForTest(Speed);
		Vehicle.step(Track, dt);
	}
	return Vehicle->Ft() / 1000.0;
}

void full_power(physics::Vehicle &Cab) {
	for (int i = 0; i < 60 && false == Cab.IsMainCtrlMaxPowerPos(); ++i) {
		Cab.IncMainCtrl(1);
	}
}

void no_power(physics::Vehicle &Cab) {
	while (Cab.DecMainCtrl(2)) {
		// down to zero
	}
}

// under way by the catenary, the pantographs up and the brakes off
void start_on_catenary(vehicle &Vehicle) {
	REQUIRE(test::start_up(test::driving(Vehicle), rig));
	test::release_brakes(Vehicle.physics());
	// the train brake releases in half a minute, and the motors brake until it has
	hold(Vehicle, 0.0, 60.0, rig);
	REQUIRE(Vehicle->brakes.cylinderPressure < 0.1);
}

// from the catenary over to the genset, past the end of the wire
void change_to_genset(vehicle &Vehicle) {
	auto &cab{Vehicle.physics()};
	no_power(cab);
	cab.MainSwitch(false);
	REQUIRE(cab.TractionModeSwitch(traction_mode::genset));
	cab.GensetSwitch(true);
	hold(Vehicle, 0.0, 15.0, rig_no_wire);
	REQUIRE(cab.Genset.is_active);
	cab.RelayReset(relay_t::maincircuitground | relay_t::tractionnmotoroverload | relay_t::primaryconverteroverload);
	cab.MainSwitch(true);
	hold(Vehicle, 0.0, 5.0, rig_no_wire);
	REQUIRE(cab.lineBreaker.IsClosed());
}

} // namespace

TEST_CASE("gama 111Ed: the tractive force from the catenary is the maker's") {
	vehicle loco{gama111ed(), 0.0, "gama", 1};
	start_on_catenary(loco);
	full_power(loco.physics());
	// slide 19; the start is the 300 kN of slide 18
	for (auto const &chart : {point{0.02, 300.0}, point{69.974, 270.71}, point{80.151, 236.78}, point{89.993, 210.70}, point{99.835, 189.26}, point{119.909, 158.16}, point{139.928, 135.36}, point{158.046, 120.04}}) {
		auto const force{hold(loco, chart.speed, 15.0, rig)};
		CAPTURE(chart.speed);
		CHECK(force == doctest::Approx(chart.force).epsilon(0.01));
	}
}

TEST_CASE("gama 111Ed: the tractive force from the genset is the maker's, and ends at 40 km/h") {
	vehicle loco{gama111ed(), 0.0, "gama", 1};
	start_on_catenary(loco);
	change_to_genset(loco);
	full_power(loco.physics());
	// slide 20
	for (auto const &chart : {point{1.0, 300.0}, point{2.999, 203.859}, point{4.999, 121.644}, point{8.011, 76.342}, point{10.01, 60.906}, point{14.996, 40.436}, point{20.007, 30.705}, point{24.993, 24.329}, point{30.004, 20.302}, point{34.99, 17.282}, point{38.989, 15.604}}) {
		auto const force{hold(loco, chart.speed, 15.0, rig_no_wire)};
		CAPTURE(chart.speed);
		CHECK(force == doctest::Approx(chart.force).epsilon(0.03));
	}
	CHECK(std::abs(hold(loco, 41.0, 5.0, rig_no_wire)) < 0.1);
	// under the threshold again it pulls as before
	CHECK(hold(loco, 30.004, 15.0, rig_no_wire) == doctest::Approx(20.302).epsilon(0.03));
}

TEST_CASE("gama 111Ed: the spring brake lets go") {
	vehicle loco{gama111ed(), 0.0, "gama", 1};
	start_on_catenary(loco);
	CHECK_FALSE(loco->brakes.spring.isActive);
	CHECK(loco->brakes.spring.pressure > loco->brakes.spring.minForcePressure);
}

TEST_CASE("gama 111Ed: the 40 km/h of the genset is no limit on the catenary") {
	vehicle loco{gama111ed(), 0.0, "gama", 1};
	start_on_catenary(loco);
	full_power(loco.physics());
	CHECK(hold(loco, 45.0, 15.0, rig) > 270.0);
}
