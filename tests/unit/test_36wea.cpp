#include "stdafx.h"
#include "doctest.h"

#include "consist.h"
#include "drive.h"

#include "physics/consistbraking.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <utility>
#include <vector>

// the files proposed for the Newag Impuls 36WEa (docs/36wea), against its technical and operating documentation (DTR
// NS/36WEa/2509/14) and what docs/36wea-physics.md works out of it

using test::definition;

namespace {

enum class driven_from { front, rear };

// the three cars ready to run, driven from the front cab, or from the rear one with everything the other way: the speeds and
// the grades are those along the cars then. people: 345 aboard (135 t with them), or none (107 t). hauled: another unit with
// as many behind it, prepared for hauling and coupled by its automatic coupler, the control among the rest
struct unit_36wea {
	explicit unit_36wea(bool const People, driven_from const Cab = driven_from::front, bool const Hauled = false) : lead{Cab == driven_from::front ? 0u : 2u}, way{Cab == driven_from::front ? 1.0 : -1.0} {
		for (std::size_t index = 0; index < (Hauled ? 6u : 3u); ++index) {
			std::array<char const *, 3> const files{"docs/36wea/36wea-a.fiz", "docs/36wea/36wea-b.fiz", "docs/36wea/36wea-c.fiz"};
			unit.add(definition::source(files[index % 3]), index == lead ? static_cast<int>(way) : 0);
			if (index >= 3) {
				REQUIRE(unit[index]->PulleeModeSwitch(true));
			}
		}
		if (People) {
			simulation::Weights.insert_or_assign("passengers", 80.f); // [kg]
			for (std::size_t index = 0; index < unit.size(); ++index) {
				unit[index]->AssignLoad("passengers", unit[index]->MaxLoad());
			}
		}
		ready = test::start_up({cab(), cab(), unit[0].physics(), [this](double const Seconds, test::track const &Track) { unit.run(Seconds, Track); }}, line);
		while (cab().DirActive <= 0 && cab().DirectionForward()) {
			// up to forward
		}
		test::release_brakes(cab());
		for (std::size_t index = 0; index < unit.size(); ++index) {
			cars.emplace_back(&unit[way > 0.0 ? index : unit.size() - 1 - index].physics());
			unit[index].hold_brake_pipe(5.0); // nobody minds the vigilance device
			unit[index].hold_main_reservoir(9.0); // the compressor has run for long
		}
		step(20.0);
	}
	physics::Vehicle &cab() { return unit[lead].physics(); }
	double speed() { return cab().V() * way; } // the way it's driven [m/s]
	void set_uphill(double const Gradient) { line.gradient = -Gradient * way; }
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
	void set_speed(double const Velocity) const {
		for (auto *car : cars) {
			car->SetSpeedForTest(Velocity * way);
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
	std::size_t lead; // the car with the driver
	double way; // 1 front first, -1 rear first
	test::consist unit;
	test::track line{0.3, 0.0, test::catenary_3kv};
	std::vector<physics::Vehicle *> cars;
	physics::ConsistBrakeBlending blending;
	bool ready{false};
};

// the unit held on 40 per mille uphill, then all the power asked for 15 s
struct hill_start {
	explicit hill_start(unit_36wea &Unit) {
		REQUIRE(Unit.ready);
		Unit.brake();
		Unit.step(5.0);
		Unit.set_uphill(0.04);
		auto const run = [&](int const Steps) {
			for (auto count{0}; count < Steps; ++count) {
				Unit.step(0.1);
				position += Unit.speed() * 0.1;
				back = std::min(back, position);
			}
		};
		run(81); // 8.1 s
		CHECK(Unit.cab().ShuntMode);
		CHECK(std::abs(position) < 0.01);
		Unit.cab().brakes.SetIndependentPosition(0.0);
		Unit.drive();
		run(151); // 15.1 s
		for (auto const *car : Unit.cars) {
			force += std::abs(car->Ft()) * 0.001;
		}
	}
	double position{0.0}; // at the end, up the grade [m]
	double back{0.0}; // the furthest it rolled back [m]
	double force{0.0}; // of all the motors at the end [kN]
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

TEST_CASE("36WEa: the electrodynamic brake stays with the line lifted over 3600 V") {
	unit_36wea unit{false};
	REQUIRE(unit.ready);
	unit.line.voltage = 3850.0; // what a unit giving its energy back alone makes of an open line of some 3600 V
	unit.brake();
	CHECK(unit.force_at(40.0) == doctest::Approx(-100.0).epsilon(0.01));
	for (auto const *car : unit.cars) {
		CHECK((car->Power < 1.0 || car->lineBreaker.IsClosed()));
	}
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
	for (auto const &[people, from] : {std::pair{false, driven_from::front}, std::pair{true, driven_from::front}, std::pair{true, driven_from::rear}}) {
		CAPTURE(people);
		CAPTURE(static_cast<int>(from));
		unit_36wea unit{people, from};
		REQUIRE(unit.ready);
		unit.brake();
		unit.set_speed(60.0);
		auto time{0.0};
		auto steady{0.0}; // the deceleration with the ED brake in full, just before it's handed over
		auto least{10.0};
		auto most{0.0};
		while (time < 60.0 && unit.cab().Vel > 1.5) {
			auto const before{unit.speed()};
			unit.step(0.2);
			time += 0.2;
			auto const deceleration{(before - unit.speed()) / 0.2};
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

TEST_CASE("36WEa: the EP brake comes in first and lets go as the ED brake takes over") {
	unit_36wea unit{false};
	REQUIRE(unit.ready);
	// the most in the cylinders, braking by half from 80 km/h, the lever moved there in the given steps of 0.2 s
	auto const peak = [&](int const Steps) {
		unit.cab().brakes.SetIndependentPosition(0.0);
		unit.set_speed(80.0);
		unit.step(5.0); // the holding brake, and the braking before, are off
		REQUIRE(unit.cab().brakes.cylinderPressure < 0.15);
		auto most{0.0};
		for (auto count{0}; count < 50; ++count) {
			unit.cab().brakes.SetIndependentPosition(0.5 * std::min(1.0, (1.0 + count / 2) / Steps));
			unit.step(0.1);
			most = std::max(most, unit.cab().brakes.cylinderPressure);
		}
		CHECK(unit.cab().brakes.cylinderPressure < 0.15);
		CHECK(unit.cab().Ft() < -25000.0);
		return most;
	};
	// without the delays of the ED brake 0.24 for the lever moved in steps
	CHECK(peak(1) == doctest::Approx(0.65).epsilon(0.05)); // asked for at once, the first braking isn't delayed
	CHECK(peak(1) == doctest::Approx(1.03).epsilon(0.05));
	CHECK(peak(5) == doctest::Approx(0.55).epsilon(0.05));
}

TEST_CASE("36WEa: the holding brake keeps 2 bar in the cylinders") {
	for (auto const &[people, pressure] : {std::pair{false, 2.03}, std::pair{true, 2.47}}) {
		CAPTURE(people);
		unit_36wea unit{people};
		REQUIRE(unit.ready);
		unit.brake();
		unit.step(5.0);
		unit.cab().brakes.SetIndependentPosition(0.0);
		unit.step(20.0);
		for (auto const *car : unit.cars) {
			CHECK(car->brakes.cylinderPressure == doctest::Approx(pressure).epsilon(0.02));
		}
	}
}

TEST_CASE("36WEa: both compressors work up to 8 bar, then the one opposite to the active cab, and the screen counts on both") {
	constexpr auto counted{0.00001}; // the least the cab takes for a compressor (readPantographsAndCompressors())
	for (auto const from : {driven_from::front, driven_from::rear}) {
		CAPTURE(static_cast<int>(from));
		unit_36wea unit{false, from};
		REQUIRE(unit.ready);
		auto const &occupied{unit.cars.front()->air.compressor}; // of the car driven from
		auto const &opposite{unit.cars.back()->air.compressor};
		CHECK(occupied.config.speed > counted);
		CHECK(unit.cars[1]->air.compressor.config.speed < counted);
		CHECK(opposite.config.speed > counted);
		struct state {
			double pressure;
			bool occupiedWorks;
			bool oppositeWorks;
		};
		// one after another: filled from empty, then the air used
		for (auto const &[pressure, occupiedWorks, oppositeWorks] :
		     {state{7.0, true, true}, state{7.9, true, true}, state{8.1, false, true}, state{9.9, false, true}, state{10.1, false, false}, state{8.6, false, false},
		      state{8.4, false, true}, state{7.8, false, true}, state{7.6, true, true}}) {
			CAPTURE(pressure);
			for (std::size_t index = 0; index < unit.unit.size(); ++index) {
				unit.unit[index].hold_main_reservoir(pressure);
			}
			unit.step(3.0);
			CHECK(occupied.IsRunning() == occupiedWorks);
			CHECK(opposite.IsRunning() == oppositeWorks);
		}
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
		auto most{0.0}; // the deceleration for a moment
		while (time < 120.0 && unit.cab().Vel > 0.1) {
			auto const before{unit.speed()};
			unit.step(0.1);
			most = std::max(most, (before - unit.speed()) / 0.1);
			time += 0.1;
			distance += unit.cab().V() * 0.1;
		}
		REQUIRE(unit.cab().Vel <= 0.1);
		// the DTR allows 1.2 m/s2 at most, taken here as the average of the braking
		auto const average{160.0 / 3.6 * 160.0 / 3.6 / 2.0 / distance};
		CHECK(average < 1.2);
		CHECK(average > 1.12);
		CHECK(most == doctest::Approx(1.27).epsilon(0.01));
	}
}

TEST_CASE("36WEa: starts on 40 per mille with 345 people without rolling back") {
	for (auto const from : {driven_from::front, driven_from::rear}) {
		CAPTURE(static_cast<int>(from));
		unit_36wea unit{true, from};
		hill_start const start{unit};
		CHECK(start.position > 20.0);
		CHECK(start.back > -0.01);
	}
}

TEST_CASE("36WEa: hauling another unit up 40 per mille the holding brake waits for the force both need") {
	// 2 x 135 t pull back with 106 kN. the motors give 81 kN: enough for one of the units, not for both
	unit_36wea weak{true, driven_from::front, true};
	REQUIRE(weak.cars.size() == 6);
	REQUIRE(weak.cars.back()->DirAbsolute == 0);
	for (auto *car : weak.cars) {
		car->inductionMotor.traction.startingForce = std::min(car->inductionMotor.traction.startingForce, 42.0);
	}
	hill_start const waiting{weak};
	CHECK(waiting.force > 60.0);
	CHECK(waiting.force < 100.0);
	CHECK(std::abs(waiting.position) < 0.02);
	unit_36wea strong{true, driven_from::front, true};
	hill_start const starting{strong};
	CHECK(starting.position > 5.0);
	CHECK(starting.back > -0.02);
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
	auto const run = [&](int const Steps) {
		for (auto count{0}; count < Steps; ++count) {
			unit.unit.step(unit.line, 0.01);
			position += unit.cab().V() * 0.01;
		}
	};
	run(3000); // 30 s
	REQUIRE(unit.cab().brakes.cylinderPressure < 0.1);
	position = 0.0;
	unit.line.gradient = -0.04; // uphill
	run(2000); // 20 s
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
