#pragma once

#include <cmath>
#include <functional>

#include "doctest.h"
#include "drive.h"
#include "vehicle.h"

#include "physics/brakes.h"

namespace test {

// a locomotive with an induction motor drive under the catenary, ready to run, its speed held as on a roller rig
class held_locomotive {
public:
	explicit held_locomotive(definition const &Definition) :
	    loco{Definition, 0.0, "test", 1} {
		REQUIRE(start_up(driving(loco), {0.15, 0.0, catenary_3kv}));
		release_brakes(cab());
		for (int i = 0; i < 3 && cab().DirActive <= 0; ++i) {
			cab().DirectionForward();
		}
		// the train brake releases in half a minute, and the motors brake until it has
		hold(0.0, 60.0);
		REQUIRE(cab().brakes.cylinderPressure < 0.1);
	}
	physics::Vehicle &cab() { return loco.physics(); }
	// runs for Seconds at the speed [km/h] with the voltage of the line [V], each step told to Each
	void hold(double const Speed, double const Seconds, double const Voltage = catenary_3kv, std::function<void()> const &Each = {}) {
		constexpr double dt{0.01};
		auto const steps{std::lround(Seconds / dt)};
		for (auto step = 0L; step < steps; ++step) {
			if (step % 100 == 0) {
				attend();
			}
			cab().SetSpeedForTest(Speed);
			loco.step({0.15, 0.0, Voltage}, dt);
			if (Each) {
				Each();
			}
		}
	}
	// left to itself on a slope for Seconds
	void roll(double const Gradient, double const Seconds) {
		constexpr double dt{0.01};
		auto const steps{std::lround(Seconds / dt)};
		for (auto step = 0L; step < steps; ++step) {
			if (step % 100 == 0) {
				attend();
			}
			loco.step({0.15, Gradient, catenary_3kv}, dt);
		}
	}
	// the lever of the electrodynamic brake
	void lever(double const Setting) {
		while (cab().DecMainCtrl(1)) {
			// down to zero
		}
		REQUIRE(cab().DynamicBrakeLevelSet(Setting));
	}
	void full_power() {
		REQUIRE(cab().DynamicBrakeLevelSet(0.0));
		for (int i = 0; i < 60 && false == cab().IsMainCtrlMaxPowerPos(); ++i) {
			cab().IncMainCtrl(1);
		}
	}
	// the inverters past the first Count switched off, the others on
	void keep_inverters(int const Count) {
		for (auto index = 0; index < cab().inductionMotor.inverterCount; ++index) {
			cab().SwitchInverter(static_cast<std::size_t>(index), index < Count);
		}
	}
	// a press of the universal brake button, let go after
	void press(int const Button) {
		cab().UniversalBrakeButton(Button, 1);
		cab().UniversalBrakeButton(Button, 0);
	}
	// the force of the motors at the wheels forward [kN]
	double force() { return cab().Ft() * 0.001; }

	vehicle loco;

private:
	void attend() {
		if (cab().SecuritySystem.is_cabsignal_blinking() && cab().SecuritySystem.has_separate_acknowledge()) {
			cab().SecuritySystem.cabsignal_reset();
		}
		if (cab().SecuritySystem.is_blinking()) {
			cab().SecuritySystemReset();
		}
	}
};

} // namespace test
