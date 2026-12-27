#pragma once

#include <cmath>
#include <functional>

#include "doctest.h"
#include "dieselelectric.h"
#include "drive.h"
#include "vehicle.h"

#include "physics/brakes.h"
#include "physics/consistbraking.h"

namespace test {

// a locomotive with an induction motor drive under the catenary, ready to run, its speed held as on a roller rig
class HeldLocomotive {
public:
	explicit HeldLocomotive(definition const &Definition) :
	    loco{Definition, 0.0, "test", 1} {
		MakeReady(driving(loco), {0.15, 0.0, catenary_3kv});
		// the train brake releases in half a minute, and the motors brake until it has
		hold(0.0, 60.0);
		REQUIRE(cab().brakes.cylinderPressure < 0.1);
	}
	physics::Vehicle &cab() { return loco.physics(); }
	// runs for Seconds at the speed [km/h] with the voltage of the line [V], each step told to Each
	void hold(double const Speed, double const Seconds, double const Voltage = catenary_3kv, std::function<void()> const &Each = {}) {
		HoldSpeed(
		    driving(loco), Speed, Seconds,
		    [this, &Each](double) {
			    acknowledge_cabsignal();
			    blend();
			    if (Each) {
				    Each();
			    }
		    },
		    {0.15, 0.0, Voltage});
	}
	// left to itself on a slope for Seconds
	void roll(double const Gradient, double const Seconds) {
		auto const steps{std::lround(Seconds / heldStep)};
		for (auto step = 0L; step < steps; ++step) {
			acknowledge_cabsignal();
			if (cab().SecuritySystem.is_blinking()) {
				cab().SecuritySystemReset();
			}
			loco.step({0.15, Gradient, catenary_3kv}, heldStep);
			blend();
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
	// the braking blended after each step, as the vehicle with the driver does it in the game
	// (TDynamicObject::distributeInductionBraking())
	bool blended{false};
	bool aiDriving{false}; // blended as with the AI for the driver

private:
	void blend() {
		if (blended) {
			blending.Update(cab(), {&cab()}, {.aiDriving = aiDriving}, heldStep);
		}
	}
	void acknowledge_cabsignal() {
		if (cab().SecuritySystem.is_cabsignal_blinking() && cab().SecuritySystem.has_separate_acknowledge()) {
			cab().SecuritySystem.cabsignal_reset();
		}
	}
	physics::ConsistBrakeBlending blending;
};

} // namespace test
