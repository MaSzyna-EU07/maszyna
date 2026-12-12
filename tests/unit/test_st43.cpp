#include "stdafx.h"

#include <array>
#include <cmath>
#include <functional>

#include "doctest.h"
#include "drive.h"
#include "physics/components/dieselcircuit.h"

// the ST43 of dynamic/pkp/st43_v1 as this branch proposes it for the SVN: docs/st43_v1/st43.fiz itself, read by the parser
// of the game, with the main circuit of its own parts (physics/components/dieselcircuit.h), against the book (J. Gronowicz,
// H. Obremski, "Lokomotywy spalinowe serii ST43") and the physics model built from it, as docs/st43-physics.md describes

using test::definition;
using test::vehicle;

namespace {

constexpr char const *st43_fiz{"docs/st43_v1/st43.fiz"};
constexpr double step_time{0.01};
test::track const level{0.15, 0.0};
constexpr double kilogram_force{9.80665};

// the vehicle's speed held, as on a roller rig, with the vigilance acknowledged once a second
void hold_speed(test::driven const &Driven, double const Speed, double const Seconds, std::function<void(double)> const &Each = {}) {
	auto const steps{static_cast<int>(std::lround(Seconds / step_time))};
	auto const steps_a_second{static_cast<int>(std::lround(1.0 / step_time))};
	for (int i = 0; i < steps; ++i) {
		if (i % steps_a_second == 0 && Driven.cab.SecuritySystem.is_blinking()) {
			Driven.cab.SecuritySystemReset();
		}
		Driven.controlling.SetSpeedForTest(Speed);
		Driven.run(step_time, level);
		if (Each) {
			Each((i + 1) * step_time);
		}
	}
}

// started, the brakes released, forward
void make_ready(test::driven const &Driven) {
	REQUIRE(test::start_up(Driven, level));
	test::release_brakes(Driven.cab);
	for (int i = 0; i < 3 && Driven.controlling.DirActive <= 0; ++i) {
		Driven.controlling.DirectionForward();
	}
}

// the controller up to the position, two positions a second, with the speed held
void notch_up_held(test::driven const &Driven, int const Position, double const Speed) {
	auto &loco{Driven.controlling};
	for (int i = 0; i < 200 && loco.MainCtrlPowerPos() < Position; ++i) {
		loco.IncMainCtrl(1);
		hold_speed(Driven, Speed, 0.5);
	}
}

// the mean of a value over the seconds of a run at the speed held
double mean_held(test::driven const &Driven, double const Speed, double const Seconds, std::function<double()> const &Value) {
	auto sum{0.0};
	auto count{0};
	hold_speed(Driven, Speed, Seconds, [&sum, &count, &Value](double) {
		sum += Value();
		++count;
	});
	return sum / count;
}

// a point of the book's tractive effort on the last position, fig. 1-10 (tyres half worn, the full fuel)
struct effort {
	double speed; // [km/h]
	double force; // [kG]
};
constexpr std::array book_effort{effort{15.0, 25200.0}, effort{20.0, 21058.0}, effort{30.0, 15104.0}, effort{40.0, 11143.0}, effort{60.0, 7520.0}, effort{80.0, 5692.0}, effort{100.0, 4615.0}};

// the ST43 of the definition of the game's parts alone, for the circuit by itself
void define(physics::DieselElectricCircuit &Circuit, vehicle &Loco) {
	Circuit.motor.config = Loco->Circuit().motor.config;
	Circuit.generator.config = Loco->Circuit().generator.config;
	Circuit.regulator.config = Loco->Circuit().regulator.config;
	Circuit.groups.config = Loco->Circuit().groups.config;
	Circuit.weakening.config = Loco->Circuit().weakening.config;
	Circuit.config = Loco->Circuit().config;
}

} // namespace

TEST_CASE("st43: the file reads, with every part of its main circuit") {
	vehicle loco{definition::source(st43_fiz), 0.0, "st43", 1};
	CHECK(loco->EngineType == TEngineType::DieselElectric);
	CHECK(loco->MainCtrlPosNo == 24);
	CHECK(loco->DElist[24].RPM == doctest::Approx(750.0));
	CHECK(loco->NPoweredAxles() == 6);
	auto const &circuit{loco->Circuit()};
	REQUIRE(circuit.IsDefined());
	CHECK(circuit.groups.config.groups == 3);
	CHECK(circuit.groups.config.inSeries == 2);
	CHECK(circuit.groups.Stages() == 3);
	CHECK(circuit.groups.FieldShare(3) == doctest::Approx(0.40));
	CHECK(circuit.regulator.config.steps.size() == 40);
	CHECK(circuit.regulator.config.steps.back() == doctest::Approx(8.44));
	CHECK(circuit.config.schedule.size() == 25);
	CHECK(circuit.Schedule(24) == doctest::Approx(1544.5));
	CHECK(circuit.generator.config.seriesTurns == doctest::Approx(0.006082));
	CHECK(circuit.weakening.config.stagePlates[0] == 5);
	CHECK(circuit.config.idlePipePressure == doctest::Approx(1.0));
	CHECK(loco->Governor().config.enabled);
	CHECK(loco->Wheelsets().config.enabled);
}

TEST_CASE("st43 circuit: the groups of motors on the generator, against the physics model") {
	vehicle loco{definition::source(st43_fiz), 0.0, "st43", 1};
	physics::DieselElectricCircuit circuit;
	define(circuit, loco);
	// the currents of the separate and the shunt winding, the speed, the stage, the temperature of the motors; then what the
	// model (its main circuit, steady) gives: the current of the first group, the voltage and the
	// moment of the first motor. the motors of the wheelsets turn 1 % faster each than the one before
	struct point {
		double field, shunt, speed;
		int stage;
		double temperature, current, voltage, moment;
	};
	// NOTE: the file rounds the constants of the curves, so the tolerance is that of the rounding
	constexpr std::array points{
	    point{18.4, 1.95, 20.0, 0, 90.0, 890.58, 527.484, 4231.8},
	    point{23.0, 3.3, 45.0, 0, 90.0, 502.47, 875.008, 1874.1},
	    point{20.0, 3.1, 60.0, 3, 90.0, 724.11, 760.392, 1732.1},
	    point{26.0, 3.4, 100.0, 3, 90.0, 501.38, 910.253, 870.7},
	    point{15.0, 2.5, 30.0, 1, 90.0, 689.25, 600.195, 2579.7},
	    point{15.0, 2.5, 30.0, 2, 90.0, 765.04, 540.881, 2553.6},
	};
	for (auto const &at : points) {
		CAPTURE(at.speed);
		CAPTURE(at.stage);
		circuit.generator.Restore({at.field, at.shunt, 75.0});
		physics::MotorGroups::State state;
		state.temperatures.fill(at.temperature);
		circuit.groups.Restore(state);
		physics::MotorGroups::Inputs in;
		in.stage = at.stage;
		in.generatorRpm = 1080.0;
		in.dt = 1e9; // steady: no inductance
		in.closed = {true, true, true, false};
		for (std::size_t k = 0; k < 6; ++k) {
			in.omega[k] = at.speed / 3.6 / (1.055 / 2.0) * 4.6 * (1.0 + 0.01 * static_cast<double>(k));
		}
		auto const result{circuit.groups.Update(in, circuit.generator, circuit.motor)};
		CHECK(circuit.groups.Current(0) == doctest::Approx(at.current).epsilon(0.001));
		CHECK(result.voltage == doctest::Approx(at.voltage).epsilon(0.001));
		CHECK(result.moments[0] == doctest::Approx(at.moment).epsilon(0.002));
		// the second motor of the group turns faster, so it takes more of the voltage
		CHECK(circuit.groups.SlipVoltage(0) > 0.0);
		CHECK_FALSE(circuit.groups.IsSlipping());
	}
}

TEST_CASE("st43 circuit: a wheelset spinning picks its wheel-slip relay up") {
	vehicle loco{definition::source(st43_fiz), 0.0, "st43", 1};
	physics::DieselElectricCircuit circuit;
	define(circuit, loco);
	circuit.generator.Restore({20.0, 2.0, 75.0});
	physics::MotorGroups::Inputs in;
	in.generatorRpm = 1080.0;
	in.dt = 0.01;
	in.closed = {true, true, true, false};
	in.omega.fill(20.0 / 3.6 / (1.055 / 2.0) * 4.6);
	for (int i = 0; i < 300; ++i) {
		circuit.groups.Update(in, circuit.generator, circuit.motor);
	}
	REQUIRE_FALSE(circuit.groups.IsSlipping());
	// the first wheelset runs away: its motor, in series with the fourth one, takes the voltage of the group
	in.omega[0] *= 1.6;
	for (int i = 0; i < 100; ++i) {
		circuit.groups.Update(in, circuit.generator, circuit.motor);
	}
	CHECK(circuit.groups.SlipVoltage(0) > 45.0);
	CHECK(circuit.groups.IsSlipping());
	CHECK(circuit.groups.SlipVoltage(1) < 5.0);
}

TEST_CASE("st43 circuit: the generator bends its voltage down to the short circuit") {
	vehicle loco{definition::source(st43_fiz), 0.0, "st43", 1};
	physics::DieselElectricCircuit circuit;
	define(circuit, loco);
	// the separate winding at its most when warm, 23.6 A, the shunt one at what the voltage gives it (book, fig. 3-7)
	circuit.generator.Restore({23.6, 3.7, 75.0});
	CHECK(circuit.generator.TerminalVoltage(1080.0, 0.0) == doctest::Approx(987.0).epsilon(0.03));
	auto shorted{0.0};
	for (auto current{3000.0}; current < 4500.0 && shorted == 0.0; current += 10.0) {
		circuit.generator.Restore({23.6, std::max(circuit.generator.TerminalVoltage(1080.0, current), 0.0) / 266.76, 75.0});
		if (circuit.generator.TerminalVoltage(1080.0, current) <= 0.0) {
			shorted = current;
		}
	}
	MESSAGE("short circuit at ", shorted, " A");
	CHECK(shorted == doctest::Approx(3880.0).epsilon(0.05));
}

TEST_CASE("st43: started, the engine idles at 350 rpm and the generator gives nothing") {
	vehicle loco{definition::source(st43_fiz), 0.0, "st43", 1};
	auto const driven{test::driving(loco)};
	REQUIRE(test::start_up(driven, level));
	test::drive(driven, level, 20.0);
	MESSAGE("idling at ", 60.0 * loco->enrot, " rpm, rack ", loco->Governor().Rack(), ", fuel ", loco->diesel.fuelConsumptionActual, " l/h");
	CHECK(60.0 * loco->enrot == doctest::Approx(350.0).epsilon(0.01));
	CHECK(loco->Circuit().Current() == doctest::Approx(0.0));
	CHECK(loco->Ft() == doctest::Approx(0.0));
	CHECK(loco->Circuit().regulator.Contact() == doctest::Approx(40.0));
}

TEST_CASE("st43: on the last position the tractive effort is the book's, fig. 1-10") {
	for (auto const &book : book_effort) {
		CAPTURE(book.speed);
		vehicle loco{definition::source(st43_fiz), 0.0, "st43", 1};
		auto const driven{test::driving(loco)};
		make_ready(driven);
		notch_up_held(driven, 24, book.speed);
		REQUIRE(loco->IsMainCtrlMaxPowerPos());
		hold_speed(driven, book.speed, 25.0);
		auto const force{mean_held(driven, book.speed, 5.0, [&loco] { return loco->Ft(); }) / kilogram_force};
		auto const &circuit{loco->Circuit()};
		auto const power{0.001 * circuit.Voltage() * circuit.Current()};
		MESSAGE(book.speed, " km/h: ", force, " kG (book ", book.force, "), ", circuit.Voltage(), " V, ", circuit.Current(), " A, ", power, " kW, stage ", circuit.Stage(), ", contact ",
		        circuit.regulator.Contact(), ", ", 60.0 * loco->enrot, " rpm, rack ", loco->Governor().Rack());
		CHECK_FALSE(circuit.IsIdleForced());
		CHECK(force == doctest::Approx(book.force).epsilon(0.09));
		// the generator gives about 1350 kW at its terminals (book, p. 109), the engine holds its 750 rpm
		CHECK(power == doctest::Approx(1350.0).epsilon(0.05));
		CHECK(60.0 * loco->enrot == doctest::Approx(750.0).epsilon(0.02));
		// the voltmeter and the ammeters show the generator and each group of motors, as on the desk
		CHECK(loco->EngineVoltage == doctest::Approx(circuit.Voltage()));
		CHECK(loco->ShowCurrent(1) + loco->ShowCurrent(2) + loco->ShowCurrent(3) == doctest::Approx(circuit.Current()).epsilon(0.01));
		CHECK(loco->ShowCurrent(1) == doctest::Approx(circuit.Current() / 3.0).epsilon(0.02));
	}
}

TEST_CASE("st43: each position holds the power of the engine the book gives it, fig. 2-34") {
	// the position, the revolutions and the power of the engine [KM]
	struct notch {
		int position;
		double rpm;
		double power;
	};
	constexpr std::array notches{notch{6, 385.0, 465.0}, notch{10, 452.0, 833.0}, notch{14, 527.0, 1122.0}, notch{18, 612.0, 1487.0}, notch{22, 698.0, 1914.0}, notch{24, 750.0, 2100.0}};
	for (auto const &book : notches) {
		CAPTURE(book.position);
		vehicle loco{definition::source(st43_fiz), 0.0, "st43", 1};
		auto const driven{test::driving(loco)};
		make_ready(driven);
		notch_up_held(driven, book.position, 40.0);
		hold_speed(driven, 40.0, 60.0);
		auto const power{mean_held(driven, 40.0, 5.0, [&loco] { return loco->Governor().ShaftPower(); }) / 0.73549875};
		MESSAGE("position ", book.position, ": ", 60.0 * loco->enrot, " rpm, ", power, " KM (book ", book.power, "), contact ", loco->Circuit().regulator.Contact(), ", stage ", loco->Circuit().Stage());
		CHECK(60.0 * loco->enrot == doctest::Approx(book.rpm).epsilon(0.02));
		CHECK(power == doctest::Approx(book.power).epsilon(0.06));
	}
}

TEST_CASE("st43: the starting positions keep the engine idling and the regulator at the least excitation") {
	// the force standing, read off fig. 1-10 [kG]
	constexpr std::array book{2000.0, 7000.0, 11200.0};
	vehicle loco{definition::source(st43_fiz), 0.0, "st43", 1};
	auto const driven{test::driving(loco)};
	make_ready(driven);
	for (int position = 1; position <= 3; ++position) {
		notch_up_held(driven, position, 0.5);
		hold_speed(driven, 0.5, 12.0);
		auto const force{loco->Ft() / kilogram_force};
		MESSAGE("position ", position, ": ", force, " kG (book about ", book[static_cast<std::size_t>(position) - 1], "), ", loco->Circuit().Current(), " A");
		CHECK(force == doctest::Approx(book[static_cast<std::size_t>(position) - 1]).epsilon(0.2));
		CHECK(60.0 * loco->enrot == doctest::Approx(350.0).epsilon(0.03));
		CHECK(loco->Circuit().regulator.Contact() == doctest::Approx(40.0));
	}
}

TEST_CASE("st43: the stages of field shunting come in as the regulator runs out of excitation, and go out by the current") {
	vehicle loco{definition::source(st43_fiz), 0.0, "st43", 1};
	auto const driven{test::driving(loco)};
	make_ready(driven);
	notch_up_held(driven, 24, 30.0);
	hold_speed(driven, 30.0, 20.0);
	CHECK(loco->Circuit().Stage() == 0);
	// the speed rising half a km/h a second
	std::array<double, 4> in{};
	auto stage{0};
	for (auto speed{30.0}; speed < 100.0; speed += 0.5) {
		hold_speed(driven, speed, 1.0);
		if (loco->Circuit().Stage() > stage) {
			stage = loco->Circuit().Stage();
			in[static_cast<std::size_t>(stage)] = speed;
		}
	}
	MESSAGE("the stages came in at ", in[1], ", ", in[2], " and ", in[3], " km/h");
	CHECK(stage == 3);
	CHECK(loco->ScndCtrlPos() == 3);
	// the model: 46, 56 and 70 km/h with the separate winding warm
	CHECK(in[1] == doctest::Approx(46.0).epsilon(0.1));
	CHECK(in[2] == doctest::Approx(56.0).epsilon(0.1));
	CHECK(in[3] == doctest::Approx(70.0).epsilon(0.1));
	// slowed down under load, the current of the generator reaches 2500 A and the relays take the stages out
	for (auto speed{100.0}; speed > 18.0; speed -= 0.5) {
		hold_speed(driven, speed, 1.0);
	}
	CHECK(loco->Circuit().Stage() == 0);
	CHECK_FALSE(loco->Circuit().IsIdleForced());
}

TEST_CASE("st43: the overcurrent relay of a group takes the engine to idling until the controller is back at 0") {
	vehicle loco{definition::source(st43_fiz), 0.0, "st43", 1};
	auto const driven{test::driving(loco)};
	make_ready(driven);
	// the controller thrown to the last position at walking pace
	auto most{0.0};
	for (int i = 0; i < 60 && false == loco->Circuit().IsIdleForced(); ++i) {
		loco->IncMainCtrl(1);
		hold_speed(driven, 3.0, 0.5, [&loco, &most](double) { most = std::max(most, loco->Circuit().groups.GreatestCurrent()); });
	}
	MESSAGE("tripped on position ", loco->MainCtrlPowerPos(), " at ", most, " A in a group");
	REQUIRE(loco->Circuit().IsIdleForced());
	CHECK(most > 1250.0);
	CHECK(loco->FuseFlag);
	// the engine coasts down from its 750 rpm on its own friction, then the governor holds it idling
	hold_speed(driven, 3.0, 40.0);
	MESSAGE("after the trip: ", 60.0 * loco->enrot, " rpm, ", loco->Circuit().Current(), " A");
	CHECK(60.0 * loco->enrot == doctest::Approx(350.0).epsilon(0.03));
	CHECK(std::abs(loco->Circuit().Current()) < 50.0);
	CHECK_FALSE(loco->Circuit().IsExcited());
	// back at 0 the relays drop out, and the positions give their force again
	while (loco->MainCtrlPowerPos() > 0) {
		loco->DecMainCtrl(1);
	}
	hold_speed(driven, 3.0, 2.0);
	CHECK_FALSE(loco->Circuit().IsIdleForced());
	CHECK_FALSE(loco->FuseFlag);
	notch_up_held(driven, 6, 3.0);
	hold_speed(driven, 3.0, 10.0);
	CHECK(loco->Ft() > 50000.0);
}

TEST_CASE("st43: with the brake pipe emptied the emergency contactor takes the power away") {
	vehicle loco{definition::source(st43_fiz), 0.0, "st43", 1};
	auto const driven{test::driving(loco)};
	make_ready(driven);
	notch_up_held(driven, 12, 40.0);
	hold_speed(driven, 40.0, 20.0);
	REQUIRE(loco->Ft() > 20000.0);
	// the emergency braking empties the brake pipe under 1 bar
	for (int i = 0; i < 12; ++i) {
		driven.cab.IncBrakeLevel();
	}
	hold_speed(driven, 40.0, 20.0);
	MESSAGE("brake pipe at ", loco->brakePipe.Pressure(), " bar, ", 60.0 * loco->enrot, " rpm, ", loco->Ft(), " N");
	REQUIRE(loco->brakePipe.Pressure() < 1.0);
	CHECK(loco->Circuit().IsIdleForced());
	CHECK((loco->Circuit().IdleCauses() & static_cast<unsigned>(physics::DieselElectricCircuit::IdleCause::pipePressure)) != 0);
	CHECK(60.0 * loco->enrot == doctest::Approx(350.0).epsilon(0.03));
	CHECK(loco->Ft() < 2000.0);
}

TEST_CASE("st43: without the blowers of the motors the engine only idles") {
	vehicle loco{definition::source(st43_fiz), 0.0, "st43", 1};
	auto const driven{test::driving(loco)};
	make_ready(driven);
	for (auto const side : {VehicleEnd::front, VehicleEnd::rear}) {
		driven.cab.MotorBlowersSwitch(false, side);
		driven.cab.MotorBlowersSwitchOff(true, side);
	}
	hold_speed(driven, 20.0, 5.0);
	REQUIRE_FALSE(loco->MotorBlowers[VehicleEnd::front].is_active);
	notch_up_held(driven, 16, 20.0);
	hold_speed(driven, 20.0, 15.0);
	MESSAGE("blowers off on position 16: ", 60.0 * loco->enrot, " rpm, ", loco->Ft(), " N");
	CHECK(loco->Circuit().IsEngineHeldIdling());
	CHECK(60.0 * loco->enrot == doctest::Approx(350.0).epsilon(0.03));
	CHECK(loco->Ft() < 5000.0);
}

TEST_CASE("st43: started from rest alone, it gets away and reaches its top speed") {
	vehicle loco{definition::source(st43_fiz), 0.0, "st43", 1};
	auto const driven{test::driving(loco)};
	make_ready(driven);
	// a position a second while the current of the groups stays under their relays
	auto time{0.0};
	auto at60{0.0};
	while (time < 240.0 && loco->V() * 3.6 < 98.0) {
		if (loco->MainCtrlPowerPos() < 24 && loco->Circuit().groups.GreatestCurrent() < 1100.0) {
			loco->IncMainCtrl(1);
		}
		test::drive(driven, level, 1.0);
		time += 1.0;
		if (at60 == 0.0 && loco->V() * 3.6 >= 60.0) {
			at60 = time;
		}
	}
	MESSAGE("60 km/h after ", at60, " s, ", loco->V() * 3.6, " km/h after ", time, " s, stage ", loco->Circuit().Stage());
	CHECK_FALSE(loco->Circuit().IsIdleForced());
	CHECK(at60 > 0.0);
	CHECK(at60 < 90.0);
	CHECK(loco->V() * 3.6 >= 98.0);
	CHECK(loco->Circuit().Stage() == 3);
}

TEST_CASE("st43: on R the second stage of the brake comes in over 60 km/h and stays until 50 km/h") {
	vehicle loco{definition::source(st43_fiz), 0.0, "st43", 1};
	auto const driven{test::driving(loco)};
	make_ready(driven);
	REQUIRE(loco->BrakeDelaySwitch(bdelay_R));
	hold_speed(driven, 80.0, 10.0);
	// the full service braking
	for (int i = 0; i < 4; ++i) {
		driven.cab.IncBrakeLevel();
	}
	hold_speed(driven, 80.0, 30.0);
	auto const fast{loco->brakes.cylinderPressure};
	// still the second stage between the two speeds, coming down
	hold_speed(driven, 55.0, 20.0);
	auto const between{loco->brakes.cylinderPressure};
	hold_speed(driven, 45.0, 30.0);
	auto const slow{loco->brakes.cylinderPressure};
	// and going up again, the first stage until 60 km/h
	hold_speed(driven, 55.0, 20.0);
	auto const rising{loco->brakes.cylinderPressure};
	MESSAGE("cylinders at 80 km/h ", fast, " bar, at 55 km/h coming down ", between, ", at 45 km/h ", slow, ", at 55 km/h going up ", rising);
	CHECK(fast == doctest::Approx(6.0).epsilon(0.06));
	CHECK(between == doctest::Approx(6.0).epsilon(0.06));
	CHECK(slow == doctest::Approx(4.0).epsilon(0.06));
	CHECK(rising == doctest::Approx(4.0).epsilon(0.06));
}
