#include "stdafx.h"
#include "doctest.h"

#include "consist.h"
#include "drive.h"

#include "physics/consistbraking.h"

#include <algorithm>
#include <cmath>
#include <utility>
#include <vector>

// the files proposed for the Newag Impuls 36WEa (docs/36wea), against its technical and operating documentation (DTR
// NS/36WEa/2509/14) and what docs/36wea-physics.md works out of it

using test::definition;

namespace {

// the three cars ready to run, driven from the front cab. people: 345 aboard (135 t with them), or none (107 t)
struct unit_36wea {
	explicit unit_36wea(bool const People) {
		for (auto const *car : {"docs/36wea/36wea-a.fiz", "docs/36wea/36wea-b.fiz", "docs/36wea/36wea-c.fiz"}) {
			unit.add(definition::source(car), unit.size() == 0 ? 1 : 0);
		}
		if (People) {
			simulation::Weights.insert_or_assign("passengers", 80.f); // [kg]
			for (std::size_t index = 0; index < unit.size(); ++index) {
				unit[index]->AssignLoad("passengers", unit[index]->MaxLoad());
			}
		}
		ready = test::start_up(test::driving(unit), line);
		while (cab().DirActive <= 0 && cab().DirectionForward()) {
			// up to forward
		}
		test::release_brakes(cab());
		for (std::size_t index = 0; index < unit.size(); ++index) {
			cars.emplace_back(&unit[index].physics());
			unit[index].hold_brake_pipe(5.0); // nobody minds the vigilance device
			unit[index].hold_main_reservoir(9.0); // the compressor has run for long
		}
		step(20.0);
	}
	physics::Vehicle &cab() { return unit[0].physics(); }
	void step(double const Seconds) {
		auto const steps{std::lround(Seconds / 0.01)};
		for (long count = 0; count < steps; ++count) {
			unit.step(line, 0.01);
			blending.Update(cab(), cars, {}, 0.01);
		}
	}
	~unit_36wea() { simulation::Weights.erase("passengers"); }
	unit_36wea(unit_36wea const &) = delete;
	unit_36wea &operator=(unit_36wea const &) = delete;
	void emergency() {
		for (std::size_t index = 0; index < unit.size(); ++index) {
			unit[index].hold_brake_pipe(-1.0);
		}
		cab().BrakeLevelSet(cab().brakes.driverValve->GetPos(bh_EB));
	}
	void drive() { cab().SetMainCtrlPos(cab().MainCtrlPosNo); }
	void brake() {
		cab().SetMainCtrlPos(0);
		cab().brakes.SetIndependentPosition(LocalBrakePosNo);
	}
	void set_speed(double const Velocity) {
		for (auto *car : cars) {
			car->SetSpeedForTest(Velocity);
		}
	}
	// the force of the motors on the wheels at the speed held for three seconds [kN]
	double force_at(double const Velocity) {
		for (auto count{0}; count < 300; ++count) {
			set_speed(Velocity);
			step(0.01);
		}
		auto force{0.0};
		for (auto const *car : cars) {
			force += car->Ft() * 0.001;
		}
		return force;
	}
	test::consist unit;
	test::track line{0.3, 0.0, test::catenary_3kv};
	std::vector<physics::Vehicle *> cars;
	physics::ConsistBrakeBlending blending;
	bool ready{false};
};

} // namespace

TEST_CASE("36WEa: the tractive and the electrodynamic force on the wheels") {
	unit_36wea unit{false};
	REQUIRE(unit.ready);
	unit.drive();
	CHECK(unit.force_at(5.0) == doctest::Approx(155.7).epsilon(0.01));
	CHECK(unit.force_at(50.0) == doctest::Approx(111.7).epsilon(0.01));
	CHECK(unit.force_at(100.0) == doctest::Approx(55.9).epsilon(0.01));
	CHECK(unit.force_at(160.0) == doctest::Approx(34.9).epsilon(0.01));
	unit.brake();
	CHECK(unit.force_at(100.0) == doctest::Approx(-57.6).epsilon(0.01)); // 1600 kW
	CHECK(unit.force_at(40.0) == doctest::Approx(-100.0).epsilon(0.01));
}

TEST_CASE("36WEa: from a standstill to 50 km/h") {
	// the times of the equations of motion, on the level at 3000 V
	for (auto const &[people, expected] : {std::pair{false, 11.4}, std::pair{true, 14.0}}) {
		CAPTURE(people);
		unit_36wea unit{people};
		REQUIRE(unit.ready);
		unit.drive();
		auto time{0.0};
		while (time < 60.0 && unit.cab().Vel < 50.0) {
			unit.step(0.05);
			time += 0.05;
		}
		CHECK(time == doctest::Approx(expected).epsilon(0.05));
		if (false == people) {
			CHECK(50.0 / 3.6 / time >= 1.0); // [m/s2], as the DTR has it on average, without the load it's for
		}
	}
}

TEST_CASE("36WEa: the service braking even down to the stop as the ED brake is handed over") {
	for (auto const people : {false, true}) {
		CAPTURE(people);
		unit_36wea unit{people};
		REQUIRE(unit.ready);
		unit.brake();
		unit.set_speed(60.0);
		auto time{0.0};
		auto steady{0.0}; // the deceleration with the ED brake in full, just before it's handed over
		auto least{10.0};
		auto most{0.0};
		while (time < 60.0 && unit.cab().Vel > 1.5) {
			auto const before{unit.cab().V()};
			unit.step(0.2);
			time += 0.2;
			auto const deceleration{(before - unit.cab().V()) / 0.2};
			if (unit.cab().Vel > 9.0) {
				steady = deceleration;
			}
			else {
				least = std::min(least, deceleration);
				most = std::max(most, deceleration);
			}
		}
		REQUIRE(unit.cab().Vel <= 1.5);
		CHECK(steady > 0.9);
		CHECK(steady < 1.2); // the most the DTR allows, in an emergency
		CHECK(least > 0.88 * steady);
		CHECK(most < 1.12 * steady);
		CHECK(-unit.cab().inductionMotor.state.maxForce < 1.0); // the ED brake is out
	}
}

TEST_CASE("36WEa: the emergency braking from 160 km/h") {
	for (auto const people : {false, true}) {
		CAPTURE(people);
		unit_36wea unit{people};
		REQUIRE(unit.ready);
		unit.set_speed(160.0);
		unit.emergency();
		auto time{0.0};
		auto distance{0.0};
		while (time < 120.0 && unit.cab().Vel > 0.1) {
			unit.step(0.1);
			time += 0.1;
			distance += unit.cab().V() * 0.1;
		}
		REQUIRE(unit.cab().Vel <= 0.1);
		// the DTR allows 1.2 m/s2 at most, taken here as the average of the braking
		auto const average{160.0 / 3.6 * 160.0 / 3.6 / 2.0 / distance};
		CHECK(average < 1.2);
		CHECK(average > 1.12);
	}
}

TEST_CASE("36WEa: starts on 40 per mille with 345 people without rolling back") {
	unit_36wea unit{true};
	REQUIRE(unit.ready);
	unit.brake();
	unit.step(5.0);
	unit.line.gradient = -0.04; // uphill
	auto position{0.0};
	auto back{0.0};
	auto const run = [&](double const Seconds) {
		for (auto time{0.0}; time < Seconds; time += 0.1) {
			unit.step(0.1);
			position += unit.cab().V() * 0.1;
			back = std::min(back, position);
		}
	};
	run(8.0);
	CHECK(unit.cab().ShuntMode);
	CHECK(std::abs(position) < 0.01);
	unit.cab().brakes.SetIndependentPosition(0.0);
	unit.drive();
	run(15.0);
	CHECK(position > 20.0);
	CHECK(back > -0.01);
}

TEST_CASE("36WEa: the spring brakes alone hold 345 people on 40 per mille") {
	unit_36wea unit{true};
	REQUIRE(unit.ready);
	// without the blending, whose holding brake would help them with the air
	for (auto *car : unit.cars) {
		car->brakes.spring.activate = true;
		car->brakes.SetIndependentPositionEim(0.0);
	}
	auto position{0.0};
	auto const run = [&](double const Seconds) {
		for (auto time{0.0}; time < Seconds; time += 0.01) {
			unit.unit.step(unit.line, 0.01);
			position += unit.cab().V() * 0.01;
		}
	};
	run(30.0);
	REQUIRE(unit.cab().brakes.cylinderPressure < 0.1);
	position = 0.0;
	unit.line.gradient = -0.04; // uphill
	run(20.0);
	REQUIRE(unit.cab().brakes.cylinderPressure < 0.1);
	CHECK(std::abs(position) < 0.05);
}

TEST_CASE("36WEa: hauled dead and empty of air by a locomotive, the brake pipe charges and the brakes let go") {
	test::consist train;
	train.add(definition::fiz("4e_v1/4e"), 1);
	train[0].hold_main_reservoir(8.0);
	train.add(definition::source("docs/36wea/36wea-a.fiz"), 0, Coupling::coupler | Coupling::brakeHose);
	train.add(definition::source("docs/36wea/36wea-b.fiz"));
	train.add(definition::source("docs/36wea/36wea-c.fiz"));
	for (std::size_t index = 1; index < train.size(); ++index) {
		train[index]->mainPipe.reservoir->CreatePress(0.0);
		train[index]->mainPipe.SetPressure(0.0);
		train[index]->air.Fill(0.0);
		REQUIRE(train[index]->PulleeModeSwitch(true));
	}
	test::track const line{0.3, 0.0, test::catenary_3kv};
	auto &cab{train[0].physics()};
	cab.BatterySwitch(true);
	cab.CabActivisation();
	test::release_brakes(cab);
	test::drive(test::driving(train), line, 180.0);
	CHECK(cab.brakePipe.Pressure() > 4.7);
	for (std::size_t index = 1; index < train.size(); ++index) {
		CAPTURE(index);
		CHECK(train[index]->brakePipe.Pressure() > 4.7);
		CHECK(train[index]->brakes.cylinderPressure < 0.2);
		CHECK(train[index]->mainPipe.Pressure() > 4.0); // the air for the next braking
	}
}
