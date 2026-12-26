#include "stdafx.h"
#include "doctest.h"
#include "vehicle.h"

// the circuits of the power couplings (3 kV, 110 V, 24 V): the voltage a vehicle puts on them (LocalPowerVoltage()), the one it
// passes on (PowerCouplersVoltage()) and the current drawn through them (PowerCouplersCurrent()), one vehicle and one step at a
// time. the expected values are worked out by hand from the rules

using test::definition;
using test::vehicle;

namespace {

// a wagon behind the locomotive, joined by the couplings given; nothing else around
class two_vehicles {
public:
	explicit two_vehicles(CouplingSet const Couplings) {
		join(*locomotive, VehicleEnd::rear, *wagon, VehicleEnd::front, Couplings);
		join(*wagon, VehicleEnd::front, *locomotive, VehicleEnd::rear, Couplings);
	}

	vehicle first{definition::load("diesel_electric"), 0.0, "locomotive"};
	vehicle second{definition::load("wagon"), 0.0, "wagon"};
	physics::Vehicle *locomotive{&first.physics()};
	physics::Vehicle *wagon{&second.physics()};
	TCoupling &locomotive_front{locomotive->Couplers[VehicleEnd::front]};
	TCoupling &locomotive_rear{locomotive->Couplers[VehicleEnd::rear]};
	TCoupling &wagon_front{wagon->Couplers[VehicleEnd::front]};
	TCoupling &wagon_rear{wagon->Couplers[VehicleEnd::rear]};

private:
	static void join(physics::Vehicle &Vehicle, VehicleEnd const End, physics::Vehicle &Other, VehicleEnd const OtherEnd, CouplingSet const Couplings) {
		auto &coupler{Vehicle.Couplers[End]};
		coupler.Connected = &Other;
		coupler.ConnectedNr = static_cast<int>(OtherEnd);
		coupler.CouplingFlag = Couplings;
	}
};

} // namespace

TEST_CASE("power couplers: the voltage of the vehicle's own sources, 3 kV") {
	vehicle loco{definition::load("diesel_electric")};
	loco->TotalCurrent = 100.0;

	SUBCASE("the generator of the heating, less by the current drawn, with the heating on") {
		loco->HeatingPowerSource.SourceType = TPowerSource::Generator;
		loco->HeatingPowerSource.EngineGenerator.voltage = 1000.0;
		loco->trainHeating.SetOn(false);
		CHECK(loco->LocalPowerVoltage(Coupling::highVoltage) == doctest::Approx(0.0));
		loco->trainHeating.SetOn(true);
		CHECK(loco->LocalPowerVoltage(Coupling::highVoltage) == doctest::Approx(998.0)); // 1000 - 100 * 0.02
	}
	SUBCASE("the pantographs of the heating") {
		loco->HeatingPowerSource.SourceType = TPowerSource::CurrentCollector;
		loco->pantographCircuit.SetSupplyVoltage(2900.0);
		loco->trainHeating.SetOn(true);
		CHECK(loco->LocalPowerVoltage(Coupling::highVoltage) == doctest::Approx(2900.0));
	}
	SUBCASE("the main circuit, once closed") {
		loco->HeatingPowerSource.SourceType = TPowerSource::Main;
		loco->pantographCircuit.SetSupplyVoltage(2900.0);
		loco->trainHeating.SetOn(true);
		loco->lineBreaker.Open();
		CHECK(loco->LocalPowerVoltage(Coupling::highVoltage) == doctest::Approx(0.0));
		loco->lineBreaker.Close();
		CHECK(loco->LocalPowerVoltage(Coupling::highVoltage) == doctest::Approx(2900.0));
	}
	SUBCASE("no source of the heating") {
		loco->HeatingPowerSource.SourceType = TPowerSource::PowerCable;
		loco->trainHeating.SetOn(true);
		CHECK(loco->LocalPowerVoltage(Coupling::highVoltage) == doctest::Approx(0.0));
	}
	SUBCASE("the pantographs of the drive, whatever the heating") {
		vehicle electric{definition::fiz("4e_v1/4e")};
		REQUIRE(electric->EnginePowerSource.SourceType == TPowerSource::CurrentCollector);
		electric->pantographCircuit.SetSupplyVoltage(2900.0);
		electric->trainHeating.SetOn(false);
		CHECK(electric->LocalPowerVoltage(Coupling::highVoltage) == doctest::Approx(2900.0));
	}
}

TEST_CASE("power couplers: the voltage of the vehicle's own sources, 110 V and 24 V, noted for its circuits") {
	vehicle loco{definition::load("diesel_electric")};
	loco->lowVoltage.SetBattery(110.0);
	loco->lowVoltage.DrainBattery(10.0);

	loco->converter.SetRunningForTest(false);
	CHECK(loco->LocalPowerVoltage(Coupling::power110v) == doctest::Approx(0.0));
	CHECK(loco->PowerCircuits[1].first == doctest::Approx(0.0));
	loco->converter.SetRunningForTest(true);
	CHECK(loco->LocalPowerVoltage(Coupling::power110v) == doctest::Approx(110.0));
	CHECK(loco->PowerCircuits[1].first == doctest::Approx(110.0));

	loco->lowVoltage.SetBatteryOnForTest(false);
	CHECK(loco->LocalPowerVoltage(Coupling::power24v) == doctest::Approx(0.0));
	CHECK(loco->PowerCircuits[0].first == doctest::Approx(0.0));
	loco->lowVoltage.SetBatteryOnForTest(true);
	CHECK(loco->LocalPowerVoltage(Coupling::power24v) == doctest::Approx(100.0));
	CHECK(loco->PowerCircuits[0].first == doctest::Approx(100.0));

	// not a circuit of a vehicle's own source
	CHECK(loco->LocalPowerVoltage(Coupling::power3x400v) == doctest::Approx(0.0));
}

TEST_CASE("power couplers: which current goes with which coupling") {
	vehicle loco{definition::load("diesel_electric")};
	CHECK(loco->PowerCircuitCurrent(Coupling::highVoltage) == &loco->TotalCurrent);
	CHECK(loco->PowerCircuitCurrent(Coupling::power110v) == &loco->PowerCircuits[1].second);
	CHECK(loco->PowerCircuitCurrent(Coupling::power24v) == &loco->PowerCircuits[0].second);
	CHECK(loco->PowerCircuitCurrent(Coupling::brakeHose) == nullptr);
}

TEST_CASE("power couplers: the high voltage put on the train and passed on") {
	SUBCASE("through the heating coupling, with the heating on") {
		two_vehicles train{Coupling::coupler | Coupling::heating};
		train.locomotive->trainHeating.SetOn(true);
		train.locomotive->PowerCouplersVoltage(Coupling::highVoltage, 3000.0, true);
		CHECK(train.locomotive_rear.power_high.voltage == doctest::Approx(3000.0));
		CHECK(train.locomotive_rear.power_high.is_local);
		CHECK(train.locomotive_rear.power_high.is_live);
		// nothing coupled there
		CHECK(train.locomotive_front.power_high.voltage == doctest::Approx(3000.0));
		CHECK_FALSE(train.locomotive_front.power_high.is_live);

		// through the wagon, less by the current drawn at its front: 3000 - 500 * 0.02
		train.wagon_front.power_high.current = 500.0;
		train.wagon->PowerCouplersVoltage(Coupling::highVoltage, 0.0, false);
		CHECK(train.wagon_rear.power_high.voltage == doctest::Approx(2990.0));
		CHECK_FALSE(train.wagon_rear.power_high.is_local);
		CHECK_FALSE(train.wagon_rear.power_high.is_live); // the last one
		// the locomotive gets nothing back from it
		CHECK(train.wagon_front.power_high.voltage == doctest::Approx(0.0));
		CHECK_FALSE(train.wagon_front.power_high.is_live);

		// with the heating coupled to one more it's live there too
		train.wagon_rear.CouplingFlag = Coupling::coupler | Coupling::heating;
		train.wagon->PowerCouplersVoltage(Coupling::highVoltage, 0.0, false);
		CHECK(train.wagon_rear.power_high.is_live);
	}
	SUBCASE("not with the heating off") {
		two_vehicles train{Coupling::coupler | Coupling::heating};
		train.locomotive->trainHeating.SetOn(false);
		train.locomotive->PowerCouplersVoltage(Coupling::highVoltage, 3000.0, true);
		CHECK_FALSE(train.locomotive_rear.power_high.is_live);
		train.wagon->PowerCouplersVoltage(Coupling::highVoltage, 0.0, false);
		CHECK(train.wagon_rear.power_high.voltage == doctest::Approx(0.0));
	}
	SUBCASE("the coupling of the traction supply is live whatever the heating") {
		two_vehicles train{Coupling::coupler | Coupling::highVoltage};
		train.locomotive->trainHeating.SetOn(false);
		train.locomotive->PowerCouplersVoltage(Coupling::highVoltage, 3000.0, true);
		CHECK(train.locomotive_rear.power_high.is_live);
	}
	SUBCASE("a source of its own weaker than the train's") {
		two_vehicles train{Coupling::coupler | Coupling::highVoltage};
		train.locomotive->PowerCouplersVoltage(Coupling::highVoltage, 3000.0, true);
		train.wagon_front.power_high.current = 100.0;
		train.wagon->PowerCouplersVoltage(Coupling::highVoltage, 1000.0, true);
		CHECK(train.wagon_rear.power_high.voltage == doctest::Approx(2998.0));
		CHECK(train.wagon_rear.power_high.is_local);
	}
}

TEST_CASE("power couplers: the low voltage goes through the couplings and the ends which carry it") {
	for (auto const kind : {Coupling::power110v, Coupling::power24v}) {
		CAPTURE(static_cast<unsigned>(kind));
		auto const live = [kind](CouplingSet const Couplings, CouplingSet const Needed, CouplingSet const Carried) {
			two_vehicles train{Couplings};
			train.locomotive_rear.PowerCoupling = Needed;
			train.locomotive_rear.PowerFlag = Carried;
			train.locomotive->PowerCouplersVoltage(kind, 100.0, true);
			CHECK(train.locomotive_rear.power(kind)->voltage == doctest::Approx(100.0));
			return train.locomotive_rear.power(kind)->is_live;
		};
		auto const both{Coupling::power110v | Coupling::power24v};
		CHECK(live(Coupling::coupler | Coupling::permanent, Coupling::permanent, both));
		CHECK_FALSE(live(Coupling::coupler | Coupling::control, Coupling::permanent, both));
		CHECK(live(Coupling::coupler | Coupling::control, Coupling::control, both));
		CHECK_FALSE(live(Coupling::coupler | Coupling::permanent, Coupling::permanent, Coupling::highVoltage));
	}
}

TEST_CASE("power couplers: the current") {
	two_vehicles train{Coupling::coupler | Coupling::heating};

	SUBCASE("a vehicle without a source draws it through its couplers, shared by their voltages") {
		train.wagon->TotalCurrent = 90.0;
		train.wagon_front.power_high.voltage = 2000.0;
		train.wagon_rear.power_high.voltage = 1000.0;
		train.wagon_rear.power_high.current = 7.0;
		train.locomotive_front.power_high.current = 5.0;
		train.wagon->PowerCouplersCurrent(Coupling::highVoltage, false);
		CHECK(train.wagon_front.power_high.current == doctest::Approx(60.0));
		CHECK(train.wagon_rear.power_high.current == doctest::Approx(0.0)); // nothing coupled there
		CHECK(train.wagon->TotalCurrent == doctest::Approx(90.0));
		// through a live one goes also what the other end of the vehicle there draws
		train.wagon_front.power_high.is_live = true;
		train.wagon->PowerCouplersCurrent(Coupling::highVoltage, false);
		CHECK(train.wagon_front.power_high.current == doctest::Approx(65.0));
	}
	SUBCASE("none without a voltage") {
		train.wagon->TotalCurrent = 90.0;
		train.wagon_front.power_high.voltage = 0.4;
		train.wagon_rear.power_high.voltage = 0.4;
		train.wagon->PowerCouplersCurrent(Coupling::highVoltage, false);
		CHECK(train.wagon_front.power_high.current == doctest::Approx(0.0));
	}
	SUBCASE("a vehicle with a source of its own takes what the other end of the next vehicle draws, through a live coupler") {
		train.locomotive->TotalCurrent = 100.0;
		train.wagon_rear.power_high.current = 40.0;
		train.locomotive_rear.power_high.is_live = false;
		train.locomotive->PowerCouplersCurrent(Coupling::highVoltage, true);
		CHECK(train.locomotive->TotalCurrent == doctest::Approx(100.0));
		train.locomotive_rear.power_high.is_live = true;
		train.locomotive->PowerCouplersCurrent(Coupling::highVoltage, true);
		CHECK(train.locomotive->TotalCurrent == doctest::Approx(140.0));
	}
	SUBCASE("the low voltage ones have currents of their own") {
		train.wagon->PowerCircuits[0].second = 10.0;
		train.wagon->PowerCircuits[1].second = 20.0;
		train.wagon_front.power_24v.voltage = 24.0;
		train.wagon_front.power_110v.voltage = 110.0;
		train.wagon->PowerCouplersCurrent(Coupling::power24v, false);
		train.wagon->PowerCouplersCurrent(Coupling::power110v, false);
		CHECK(train.wagon_front.power_24v.current == doctest::Approx(10.0));
		CHECK(train.wagon_front.power_110v.current == doctest::Approx(20.0));
	}
}

TEST_CASE("power couplers: a whole check, and none for a coupling which carries no power") {
	two_vehicles train{Coupling::coupler | Coupling::heating};
	train.locomotive->HeatingPowerSource.SourceType = TPowerSource::CurrentCollector;
	train.locomotive->pantographCircuit.SetSupplyVoltage(2900.0);
	train.locomotive->trainHeating.SetOn(true);
	train.locomotive->PowerCouplersCheck(0.01, Coupling::heating);
	CHECK(train.locomotive_rear.power_high.voltage == doctest::Approx(0.0));
	train.locomotive->PowerCouplersCheck(0.01, Coupling::highVoltage);
	CHECK(train.locomotive_rear.power_high.voltage == doctest::Approx(2900.0));
	CHECK(train.locomotive_rear.power_high.is_live);
	// a voltage of 1 V or less isn't a source
	train.locomotive->pantographCircuit.SetSupplyVoltage(1.0);
	train.locomotive->PowerCouplersCheck(0.01, Coupling::highVoltage);
	CHECK_FALSE(train.locomotive_rear.power_high.is_local);
	CHECK_FALSE(train.locomotive_rear.power_high.is_live);
}
