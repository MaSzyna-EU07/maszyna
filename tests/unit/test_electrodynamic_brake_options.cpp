#include "stdafx.h"
#include "doctest.h"
#include "dieselelectric.h"
#include "heldlocomotive.h"

// the optional keys of the electrodynamic brake of an induction motor drive: EDInverterLoss, EDFList, EDLimitPN and
// EDEmergencyOff of the .fiz (physics/components/inductionmotor.h), on the game's E6ACT given six inverters and a lever of
// the brake: 200 kN and 3000 kW

using test::definition;
using test::held_locomotive;

namespace {

definition locomotive() {
	return definition::fiz("e6act_v2/e6acta").set("Engine", "InvNo", 6).set("Cntrl", "SplitEDPneumaticBrake", "Yes").set("Cntrl", "DBPN", 10);
}

// the force at the full lever at the speed [kN]
double braking(held_locomotive &Rig, double const Speed) {
	Rig.lever(1.0);
	Rig.hold(Speed, 8.0);
	return -Rig.force();
}

// how the locomotive brakes by the train brake at 60 km/h with some of its inverters on: the motors [kN], the cylinders [bar]
struct train_braking {
	double motors;
	double cylinders;
};
train_braking service_braking(definition const &Definition, int const Inverters) {
	test::reseed_random();
	held_locomotive rig{Definition};
	rig.keep_inverters(Inverters);
	auto &cab{rig.cab()};
	cab.BrakeLevelSet(cab.brakes.driverValve->GetPos(bh_FB));
	rig.hold(60.0, 40.0);
	return {-rig.force(), cab.brakes.cylinderPressure};
}

} // namespace

TEST_CASE("electrodynamic brake: with inverters out") {
	for (auto const *loss : {"", "Off", "Proportional", "Half"}) {
		CAPTURE(loss);
		auto definition{locomotive()};
		if (*loss != 0) {
			definition.set("Engine", "EDInverterLoss", loss);
		}
		held_locomotive rig{definition};
		auto const proportional{std::string_view{loss} == "Proportional"};
		// under the limit of the power, 54 km/h, and over it
		for (auto const speed : {40.0, 90.0}) {
			CAPTURE(speed);
			rig.keep_inverters(6);
			auto const full{braking(rig, speed)};
			CHECK(full == doctest::Approx(std::min(200.0, 3000.0 * 3.6 / speed)).epsilon(0.01));
			for (auto const working : {5, 3, 1, 0}) {
				CAPTURE(working);
				rig.keep_inverters(working);
				CHECK(braking(rig, speed) == doctest::Approx(proportional ? full * working / 6.0 : 0.0).epsilon(0.001));
			}
		}
	}
}

TEST_CASE("electrodynamic brake: the air makes up for the inverters out") {
	auto const all{service_braking(locomotive(), 6)};
	auto const cut{service_braking(locomotive(), 3)};
	auto proportional{locomotive().set("Engine", "EDInverterLoss", "Proportional")};
	auto const whole{service_braking(proportional, 6)};
	auto const half{service_braking(proportional, 3)};
	MESSAGE("cylinders: all ", all.cylinders, " bar, half of the inverters ", cut.cylinders, ", with the key ", half.cylinders);
	// with every inverter the key changes nothing
	CHECK(whole.motors == all.motors);
	CHECK(whole.cylinders == all.cylinders);
	CHECK(cut.motors == doctest::Approx(0.0));
	CHECK(half.motors == doctest::Approx(0.5 * all.motors).epsilon(0.01));
	CHECK(half.cylinders > all.cylinders + 0.5);
	CHECK(half.cylinders < cut.cylinders - 0.5);
}
