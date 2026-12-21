#pragma once

// what the tests of the BR 285 (test_br285.cpp, test_br285_brake.cpp) do alike: docs/br285_v1/br285.fiz read by the
// parser of the game, its main circuit, the air of the reference model's runs, the controller put to its ends

#include "doctest.h"
#include "dieselelectric.h"
#include "drive.h"
#include "physics/components/br285/maincircuit.h"
#include "utilities/Globals.h"
#include "vehicle.h"

namespace test::br285 {

inline constexpr char const *br285_fiz{"docs/br285_v1/br285.fiz"};

// the air of the reference model's runs, put back afterwards
struct air_temperature {
	float const saved{Global.AirTemperature};
	explicit air_temperature(float const Value) { Global.AirTemperature = Value; }
	~air_temperature() { Global.AirTemperature = saved; }
	air_temperature(air_temperature const &) = delete;
	air_temperature &operator=(air_temperature const &) = delete;
};

// the BR 285's circuit of the vehicle
inline physics::br285::MainCircuit const &circuit_of(vehicle &Loco) {
	auto const *main{dynamic_cast<physics::br285::MainCircuit const *>(Loco->DieselCircuit())};
	REQUIRE(main != nullptr);
	return *main;
}

// the BR 285's own cooling of its engine (TraxxCooling:), which its circuit holds
inline physics::br285::EngineCooling const &cooling_of(vehicle &Loco) {
	return circuit_of(Loco).Cooling();
}

// the temperatures of its cooling set outright [deg C]: the water of the engine with its block, the oil, the water of
// the second circuit, for a test in the conditions of a measurement
inline void set_cooling(vehicle &Loco, double const Water, double const Oil, double const OilWater) {
	auto *main{dynamic_cast<physics::br285::MainCircuit *>(Loco->DieselCircuitForTest())};
	REQUIRE(main != nullptr);
	main->SetCoolingForTest(Water, Oil, OilWater);
}

// the master controller where the game puts it as it makes a vehicle (vehicle/dynamic/lifecycle.cpp): at the position
// of no effort. a vehicle of a test is made with it at 0, and starting it up puts it there to close the line breaker,
// which on this controller is the full dynamic brake
inline void no_effort(physics::Vehicle &Loco) {
	Loco.SetMainCtrlPos(Loco.MainCtrlNoPowerPos());
}

// started, the brakes released, forward, the controller at no effort. the brake pipe is waited for: until it is full
// the train brake is still on, and the motors brake by it
inline void make_ready(driven const &Driven) {
	MakeReady(Driven);
	no_effort(Driven.controlling);
	auto const &loco{Driven.controlling};
	// the brake pipe charged and, as a driver waits for its lamp to go out, the spring brake wholly released (S1 4-2: up
	// to about 30 s)
	auto const springHolds{[&loco] { return false == loco.brakes.spring.activate && loco.brakes.spring.cylinder->P() < loco.brakes.spring.minForcePressure; }};
	for (int second = 0; second < 120 && (loco.brakePipe.Pressure() < loco.brakes.config.pipeHighPressure - 0.05 || springHolds()); ++second) {
		Driven.run(1.0, heldTrack);
	}
	REQUIRE(loco.brakePipe.Pressure() >= loco.brakes.config.pipeHighPressure - 0.05);
	REQUIRE_FALSE(springHolds());
}

// the brakes released as the shared helper does, then, as a driver waits for its lamp to go out, the spring brake wholly
// released (S1 4-2: up to about 30 s)
inline void release_brakes(driven const &Driven) {
	test::release_brakes(Driven.cab);
	auto const &loco{Driven.controlling};
	for (int second = 0; second < 60 && loco.brakes.spring.cylinder->P() < loco.brakes.spring.minForcePressure; ++second) {
		Driven.run(1.0, heldTrack);
	}
}

// the master controller to its last position, where the effort set goes up to the whole
inline void full_effort(driven const &Driven) {
	auto &loco{Driven.controlling};
	for (int i = 0; i < 10 && loco.MainCtrlPos() < loco.MainCtrlPosNo; ++i) {
		loco.IncMainCtrl(1);
	}
	REQUIRE(loco.MainCtrlPos() == loco.MainCtrlPosNo);
}

// the master controller to its first position, where the effort set goes down to the whole dynamic brake
inline void full_brake(driven const &Driven) {
	auto &loco{Driven.controlling};
	for (int i = 0; i < 10 && loco.MainCtrlPos() > 0; ++i) {
		loco.DecMainCtrl(1);
	}
	REQUIRE(loco.MainCtrlPos() == 0);
}

// the tractive effort isn't cut by the adhesion, and the compressor stays out with the main reservoir full: held over
// the 10 bar its governor cuts it out at, where it takes no power
inline void rig(vehicle &Loco) {
	Loco->WheelsetsForTest().config.dry.mu0 = 5.0;
	Loco.hold_main_reservoir(10.05);
}

} // namespace test::br285
