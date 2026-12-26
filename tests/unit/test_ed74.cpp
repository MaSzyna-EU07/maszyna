#include "stdafx.h"
#include "doctest.h"
#include "consist.h"
#include "drive.h"

#include "physics/brakes.h"
#include "physics/consistbraking.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <string>
#include <vector>

// the ED74 (Pesa 16WEk) as this branch proposes it for the SVN: docs/ed74_v1/*.fiz themselves, read through the parser of the
// game, and the two parts it needs which nothing had: the emergency brake position of the universal controller
// (EIMCtrlMainEmergency of the EIMCtrlType 3) and the most power of the whole train (TrainPmax). the figures and their
// sources are in docs/ed74-physics.md

using test::definition;

namespace {

constexpr int emergency{0}; // the positions of the controller: R, BP, V, J, S of the driver's manual
constexpr int brakeMore{1};
constexpr int neutral{2};
constexpr int hold{3};
constexpr int driveMore{4};

definition motor_car() {
	return definition::source("docs/ed74_v1/310b.fiz");
}
definition trailer() {
	return definition::source("docs/ed74_v1/411b.fiz");
}

// units of four cars coupled in multiple and driven from the front one, stepped as the game steps them
struct ed74_train {
	explicit ed74_train(int const Units, double const Voltage = test::catenary_3kv) : line{0.3, 0.0, Voltage} {
		auto const multiple{Coupling::coupler | Coupling::brakeHose | Coupling::mainHose | Coupling::control};
		for (auto index = 0; index < Units; ++index) {
			train.add(motor_car(), index == 0 ? 1 : 0, index == 0 ? test::consist::full_coupling : multiple);
			train.add(trailer());
			train.add(trailer());
			train.add(motor_car());
		}
		ready = test::start_up(test::driving(train), line);
		for (auto index = 0; index < 3 && cab().DirActive <= 0; ++index) {
			cab().DirectionForward();
		}
		test::release_brakes(cab());
		for (std::size_t index = 0; index < train.size(); ++index) {
			cars.push_back(&train[index].physics());
		}
		cab().SetMainCtrlPos(hold); // the start leaves it at the lowest position, the emergency brake
		// a train of three takes its time to charge and let go; it moves, as the holding brake keeps a standing one
		for (auto wait = 0; wait < 300 && false == released(); ++wait) {
			run_at(30.0, 1.0);
		}
		ready = ready && released();
	}
	bool released() const {
		return std::ranges::all_of(cars, [](auto const *Car) { return Car->brakes.cylinderPressure < 0.15 && Car->brakePipe.Pressure() > 4.8; });
	}
	physics::Vehicle &cab() { return train[0].physics(); }
	void speed(double const Kmh) {
		for (auto *car : cars) {
			car->SetV(Kmh / 3.6);
			car->Vel = Kmh;
		}
	}
	void run(double const Seconds) {
		for (auto left{std::lround(Seconds * 100.0)}; left > 0; --left) {
			if (cab().SecuritySystem.is_blinking()) {
				cab().SecuritySystemReset();
			}
			train.step(line);
			blending.Update(cab(), cars, {}, 0.01);
		}
	}
	// the same with the speed held, as on a test stand
	void run_at(double const Kmh, double const Seconds) {
		for (auto left{std::lround(Seconds * 10.0)}; left > 0; --left) {
			speed(Kmh);
			run(0.1);
		}
	}
	// the tractive force of the train [kN], negative when braking with the motors
	double force() const {
		auto sum{0.0};
		for (auto const *car : cars) {
			sum += car->Ft() * 0.001;
		}
		return sum;
	}
	// what the train takes from the line [kW]
	double line_power() const {
		auto sum{0.0};
		for (auto const *car : cars) {
			sum += car->Itot * car->EngineVoltage * 0.001;
		}
		return sum;
	}
	double inverter_force() const {
		auto sum{0.0};
		for (auto const *car : cars) {
			sum += car->inductionMotor.state.maxForce;
		}
		return sum;
	}
	test::consist train;
	test::track line;
	std::vector<physics::Vehicle *> cars;
	physics::ConsistBrakeBlending blending;
	bool ready{false};
};

} // namespace

TEST_CASE("ed74: a universal controller has an emergency brake position only with EIMCtrlMainEmergency") {
	// a vehicle of the game with such a controller, whose lowest position is no emergency brake
	test::vehicle plain{definition::fiz("sa134_v1/218mc_a"), 0.0, "plain", 1};
	REQUIRE(plain->EIMCtrlType == 3);
	CHECK(plain->EIMCtrlEmergencyPositions() == 0);
	plain->SetMainCtrlPos(0);
	CHECK_FALSE(plain->IsMainCtrlEmergencyPos());
	CHECK_FALSE(plain->IsMainCtrlEmergencyLoop());

	test::vehicle fitted{definition::fiz("sa134_v1/218mc_a").set("Cntrl", "EIMCtrlMainEmergency", "Yes"), 0.0, "fitted", 1};
	CHECK(fitted->EIMCtrlEmergencyPositions() == 1);
	CHECK(fitted->MainCtrlPosNo == plain->MainCtrlPosNo); // the rows of the UCList count it already
	fitted->SetMainCtrlPos(0);
	CHECK(fitted->IsMainCtrlEmergencyPos());
	CHECK_FALSE(fitted->IsMainCtrlEmergencyLoop()); // it vents the brake pipe, as the Elf's does
	fitted->SetMainCtrlPos(1);
	CHECK_FALSE(fitted->IsMainCtrlEmergencyPos());

	// the other keys of the position work for the Elf's controller too
	test::vehicle elf{definition::fiz("elf_v1/21we-a").set("Cntrl", "EIMCtrlMainEmergency", "Yes").set("Cntrl", "EIMCtrlEmergencyVent", "No"), 0.0, "elf", 1};
	REQUIRE(elf->EIMCtrlType == 2);
	elf->SetMainCtrlPos(0);
	CHECK(elf->IsMainCtrlEmergencyLoop());
}

TEST_CASE("ed74: EIMCtrlEmergencyVent decides whether the emergency brake position empties the brake pipe") {
	for (auto const *vent : {"Yes", "No"}) {
		CAPTURE(vent);
		// its own controller works the train brake as well (IntegratedBrakePN), which would vent the pipe either way
		test::vehicle railcar{definition::fiz("sa134_v1/218mc_a").set("Cntrl", "EIMCtrlMainEmergency", "Yes").set("Cntrl", "EIMCtrlEmergencyVent", vent).set("UCList", "IntegratedBrakePN", "No"), 0.0, "railcar", 1};
		REQUIRE(test::start_up(test::driving(railcar), {}));
		test::release_brakes(railcar.physics());
		railcar->SetMainCtrlPos(railcar->MainCtrlNoPowerPos());
		test::drive(test::driving(railcar), {}, 120.0);
		auto const charged{railcar->brakePipe.Pressure()};
		REQUIRE(charged > 4.5);
		railcar->SetMainCtrlPos(0);
		test::drive(test::driving(railcar), {}, 5.0);
		if (vent == std::string{"Yes"}) {
			CHECK(railcar->brakePipe.Pressure() < 1.0);
		}
		else {
			CHECK(railcar->brakePipe.Pressure() == doctest::Approx(charged).epsilon(0.05));
		}
	}
}

TEST_CASE("ed74: R brakes with the friction brake in full at once, without the motors and with the brake pipe charged") {
	ed74_train unit{1};
	REQUIRE(unit.ready);
	auto &cab{unit.cab()};
	cab.SetMainCtrlPos(neutral);
	unit.run_at(100.0, 10.0);
	auto const charged{cab.brakePipe.Pressure()};

	// the service braking, all of it: both brakes give what MED_amax allows
	cab.SetMainCtrlPos(brakeMore);
	unit.run_at(100.0, 10.0);
	auto const service{unit.blending.Figures()[2]};
	CHECK(cab.eimic == doctest::Approx(-1.0));
	CHECK(unit.inverter_force() < -90.0);

	cab.SetMainCtrlPos(hold); // takes the braking off; V would keep it
	unit.run_at(100.0, 10.0);
	REQUIRE(cab.eimic == doctest::Approx(0.0));
	cab.SetMainCtrlPos(emergency);
	unit.run_at(100.0, 0.1);
	CHECK(cab.eimic == doctest::Approx(-1.0)); // at once, not at the pace of BP
	unit.run_at(100.0, 5.0);
	CHECK(unit.blending.Figures()[2] > 1.05 * service);
	CHECK(unit.inverter_force() == doctest::Approx(0.0));
	CHECK(cab.brakePipe.Pressure() == doctest::Approx(charged).epsilon(0.05));
	for (auto const *car : unit.cars) {
		CAPTURE(car->Name);
		CHECK(car->brakes.cylinderPressure > 2.5);
	}

	// it is a stable position, and the way out of it is J, which takes the braking off
	CHECK(cab.MainCtrlPos() == emergency);
	cab.SetMainCtrlPos(hold);
	unit.run_at(100.0, 10.0);
	CHECK(cab.eimic == doctest::Approx(0.0));
}

TEST_CASE("ed74: the tractive force of one unit follows the characteristic of the documentation") {
	ed74_train unit{1};
	REQUIRE(unit.ready);
	unit.cab().SetMainCtrlPos(driveMore);
	unit.run_at(20.0, 15.0);
	REQUIRE(unit.cab().eimic == doctest::Approx(1.0));
	// the force of the unit [kN] at the speed [km/h], one unit at 3 kV
	struct point { double speed; double force; };
	for (auto const &[speed, force] : {point{20.0, 203.05}, point{40.0, 203.05}, point{60.0, 153.93}, point{80.0, 115.28}, point{98.5, 93.55}, point{120.0, 62.97}, point{140.0, 45.45}, point{160.0, 35.66}}) {
		CAPTURE(speed);
		unit.run_at(speed, 5.0);
		CHECK(unit.force() == doctest::Approx(force).epsilon(0.04));
	}
}

TEST_CASE("ed74: the train takes no more than TrainPmax from the line, whatever its length") {
	// the force of each unit [kN] at 60 km/h in a train of one, two and three of them limited to 4 MW: a single one is under the
	// limit, the others share it out
	double const expected[]{153.4, 96.6, 59.8};
	for (auto units = 1; units <= 3; ++units) {
		CAPTURE(units);
		ed74_train train{units};
		REQUIRE(train.ready);
		train.cab().SetMainCtrlPos(driveMore);
		train.run_at(60.0, 15.0);
		REQUIRE(train.cab().eimic == doctest::Approx(1.0));
		CHECK(train.force() / units == doctest::Approx(expected[units - 1]).epsilon(0.03));
		if (units > 1) {
			CHECK(train.line_power() == doctest::Approx(4000.0).epsilon(0.02));
		}
		// the same for every motor car of the train
		for (auto const *car : train.cars) {
			if (car->Power > 1.0) {
				CAPTURE(car->Name);
				CHECK(car->Ft() * 0.001 == doctest::Approx(0.5 * expected[units - 1]).epsilon(0.03));
			}
		}
		// the start isn't limited
		train.run_at(10.0, 5.0);
		CHECK(train.force() / units == doctest::Approx(203.1).epsilon(0.02));
	}
}

TEST_CASE("ed74: the power of the inverters cut out goes to the others") {
	ed74_train train{3};
	REQUIRE(train.ready);
	train.cab().SetMainCtrlPos(driveMore);
	train.run_at(60.0, 15.0);
	REQUIRE(train.cars[0]->Ft() * 0.001 == doctest::Approx(29.9).epsilon(0.03));
	auto const cut_out = [&train](std::size_t const Car, std::size_t const Inverter) { train.cars[Car]->inductionMotor.inverters[Inverter].Activate = false; };

	// the whole last unit: the two others share what is left, which its auxiliaries still take a part of
	for (std::size_t const car : {8, 11}) {
		cut_out(car, 0);
		cut_out(car, 1);
	}
	train.run_at(60.0, 5.0);
	CHECK(train.cars[8]->WorkingTractionPower() == 0.0);
	CHECK(train.cars[8]->Ft() == doctest::Approx(0.0));
	CHECK(train.cars[0]->Ft() * 0.001 == doctest::Approx(44.8).epsilon(0.03));
	CHECK(train.line_power() == doctest::Approx(4000.0).epsilon(0.02));

	// and one of the two of the first car: it gives half of what the others do, and the train still takes the same
	cut_out(0, 0);
	train.run_at(60.0, 5.0);
	CHECK(train.cars[0]->WorkingTractionPower() == doctest::Approx(639.0));
	CHECK(train.cars[3]->Ft() > 1.1 * 44800.0);
	CHECK(train.cars[0]->Ft() / train.cars[3]->Ft() == doctest::Approx(0.5).epsilon(0.1));
	CHECK(train.line_power() == doctest::Approx(4000.0).epsilon(0.02));
}

TEST_CASE("ed74: without TrainPmax there is no limit of the train") {
	test::vehicle dragon{definition::fiz("e6act_v2/e6acta")};
	CHECK(dragon->inductionMotor.traction.trainMaxPower == 0.0);
	CHECK(dragon->TrainTractionPowerLimit() == std::numeric_limits<double>::max());
}

TEST_CASE("ed74: the motors brake down to 8 km/h, let go by 5 km/h and the friction brake takes over") {
	ed74_train unit{1};
	REQUIRE(unit.ready);
	unit.cab().SetMainCtrlPos(neutral);
	unit.run_at(40.0, 5.0);
	unit.cab().SetMainCtrlPos(brakeMore);
	unit.run_at(40.0, 15.0);
	CHECK(unit.inverter_force() == doctest::Approx(-186.4).epsilon(0.03));
	unit.run_at(100.0, 5.0);
	CHECK(unit.inverter_force() == doctest::Approx(-3.6 * 2883.0 / 100.0).epsilon(0.03));
	unit.run_at(4.0, 5.0);
	CHECK(unit.inverter_force() == doctest::Approx(0.0));
	CHECK(unit.cars[1]->brakes.cylinderPressure > 1.0);
}
