#include "stdafx.h"
#include "doctest.h"
#include "consist.h"
#include "drive.h"
#include "logcapture.h"
#include "scratch.h"

#include "physics/consistbraking.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <string>
#include <vector>

// the blending of the brakes of a consist driven by induction motors (physics::ConsistBrakeBlending, the MED of the
// .fiz), which the game runs from the vehicle with the driver (TDynamicObject::distributeInductionBraking())

using test::definition;

namespace {

// a three-car Elf ready to run, standing with its brakes released, driven from the front cab of the head car
struct elf {
	// Engine: more keys of the Engine: line of each car
	explicit elf(std::vector<std::pair<char const *, nlohmann::ordered_json>> const &Engine = {}) {
		for (auto const *path : {"elf_v1/21we-a", "elf_v1/21we-b", "elf_v1/21we-c"}) {
			auto car{definition::fiz(path)};
			for (auto const &[key, value] : Engine) {
				car.set("Engine", key, value);
			}
			unit.add(car, unit.size() == 0 ? 1 : 0);
		}
		ready = test::start_up(test::driving(unit), line);
		for (int i = 0; i < 3 && cab().DirActive <= 0; ++i) {
			cab().DirectionForward();
		}
		test::release_brakes(cab());
		for (std::size_t index = 0; index < unit.size(); ++index) {
			cars.emplace_back(&unit[index].physics());
		}
	}
	physics::Vehicle &cab() { return unit[0].physics(); }
	// the steps of the game: the physics of the cars, then the blending from the head car
	double step(double Seconds, double Dt = 0.01) {
		auto amax{0.0};
		// steps of Dt while the time summed so far is short of Seconds, as the cases were written; the time isn't a loop counter
		// (S2193)
		auto time{0.0};
		while (time < Seconds) {
			unit.step(line, Dt);
			amax = blending.Update(cab(), cars, {}, Dt);
			time += Dt;
		}
		return amax;
	}
	test::consist unit;
	test::track line{0.0, 0.0, test::catenary_3kv};
	std::vector<physics::Vehicle *> cars;
	physics::ConsistBrakeBlending blending;
	bool ready{false};
};

// the figures of the debug screen, by their labels
constexpr std::size_t mass{0}; // [t]
constexpr std::size_t deceleration{1}; // the most of the service braking [m/s2]
constexpr std::size_t demand{2}; // [kN]
constexpr std::size_t electrodynamic{4}; // the most of the ED brakes [kN]
constexpr std::size_t saturated{7}; // the vehicles taking no more of the EP force

// where the electropneumatic brakes of the cars stand at full braking at a standstill, with the most each takes set to the
// deceleration given for it [m/s2], and how many of them are over it
struct limited_braking {
	explicit limited_braking(std::array<double, 3> const &Decelerations) {
		elf unit;
		REQUIRE(unit.ready);
		REQUIRE(unit.cars.size() == Decelerations.size());
		for (std::size_t index = 0; index < Decelerations.size(); ++index) {
			unit.cars[index]->inductionMotor.braking.maxEpDeceleration = Decelerations[index];
		}
		unit.cab().SetMainCtrlPos(0);
		unit.step(2.0);
		for (auto const *car : unit.cars) {
			positions.push_back(car->brakes.IndependentPositionEim());
		}
		over = unit.blending.Figures()[saturated];
	}
	std::vector<double> positions;
	double over{0.0};
};

// full braking at 60 km/h
struct running_braking {
	explicit running_braking(elf &Unit) {
		Unit.cab().SetMainCtrlPos(0);
		for (int step = 0; step < 1500; ++step) {
			for (auto *car : Unit.cars) {
				car->SetSpeedForTest(60.0);
			}
			Unit.step(0.005);
		}
		most = Unit.blending.Figures()[electrodynamic];
		for (auto const *car : Unit.cars) {
			motors -= car->Ft() * 0.001;
			cylinders += car->brakes.cylinderPressure;
		}
	}
	double most{0.0}; // of the ED brakes, as the blending counts it [kN]
	double motors{0.0}; // what they give [kN]
	double cylinders{0.0}; // the sum of the pressures [bar]
};

// the inverters past the first half of each car switched off
void halve_inverters(elf const &Unit) {
	for (auto *car : Unit.cars) {
		auto const count{car->inductionMotor.inverterCount};
		for (auto index = 0; index < count; ++index) {
			car->SwitchInverter(static_cast<std::size_t>(index), 2 * index < count);
		}
	}
}

} // namespace

TEST_CASE("consist braking: the full braking position demands the most deceleration of the consist, over all its mass") {
	elf unit;
	REQUIRE(unit.ready);
	unit.cab().SetMainCtrlPos(0); // the full braking position of the Elf's controller
	auto const amax{unit.step(2.0)};
	CHECK(amax > 0.0);
	CHECK(amax <= unit.cab().brakes.blending.maxDeceleration);
	auto const &figures{unit.blending.Figures()};
	CHECK(figures[deceleration] == doctest::Approx(amax));
	auto mass_t{0.0};
	for (auto const *car : unit.cars) {
		mass_t += car->TotalMass() * 0.001;
	}
	CHECK(figures[mass] == doctest::Approx(mass_t));
	// the holding brake standing still asks for no more than the service braking does
	CHECK(figures[demand] == doctest::Approx(amax * mass_t));
}

TEST_CASE("consist braking: the full braking position demands it at once, and the driver's aid shows as much (eu07/maszyna#738)") {
	elf unit;
	REQUIRE(unit.ready);
	unit.cab().SetMainCtrlPos(unit.cab().MainCtrlNoPowerPos());
	unit.step(10.0);
	REQUIRE(unit.cab().eimic == doctest::Approx(0.0));
	// what the consist of a mass and of the most deceleration of the service braking is asked for, of the whole of it
	auto const share = [&unit]() {
		auto const &figures{unit.blending.Figures()};
		return figures[demand] / (figures[deceleration] * figures[mass]);
	};
	for (auto *car : unit.cars) {
		car->SetSpeedForTest(50.0);
	}
	unit.cab().SetMainCtrlPos(0);
	unit.blending.Update(unit.cab(), unit.cars, {}, 0.01);
	CHECK(unit.cab().EimicReal() == doctest::Approx(-1.0));
	CHECK(share() == doctest::Approx(1.0));
	// the holding position keeps it
	unit.cab().SetMainCtrlPos(2);
	unit.blending.Update(unit.cab(), unit.cars, {}, 0.01);
	CHECK(unit.cab().EimicReal() == doctest::Approx(-1.0));
	CHECK(share() == doctest::Approx(1.0));
}

TEST_CASE("consist braking: standing at full braking, every car brakes with its electropneumatic brake") {
	elf unit;
	REQUIRE(unit.ready);
	unit.cab().SetMainCtrlPos(0);
	unit.step(2.0);
	for (auto const *car : unit.cars) {
		CAPTURE(car->Name);
		CHECK(car->brakes.IndependentPositionEim() > 0.0);
		CHECK(car->brakes.IndependentPositionEim() <= 1.0);
		// the shunting mode (the holding brake) of the head car goes to all of them
		CHECK(car->ShuntMode == unit.cab().ShuntMode);
	}
}

TEST_CASE("consist braking: with the controller at neutral and the train released, moving, nothing is demanded") {
	elf unit;
	REQUIRE(unit.ready);
	while (unit.cab().MainCtrlPos() < unit.cab().MainCtrlNoPowerPos() && unit.cab().IncMainCtrl(1)) {
		// up to neutral
	}
	// the controller's demand comes back from full braking to nothing gradually
	unit.step(10.0);
	REQUIRE(unit.cab().eimic == doctest::Approx(0.0));
	for (auto *car : unit.cars) {
		car->SetV(10.0); // [m/s], above the speed the holding brake comes in at
		car->Vel = 36.0;
	}
	unit.blending.Update(unit.cab(), unit.cars, {}, 0.01);
	CHECK(unit.blending.Figures()[demand] == doctest::Approx(0.0));
	for (auto const *car : unit.cars) {
		CAPTURE(car->Name);
		CHECK(car->brakes.IndependentPositionEim() == doctest::Approx(0.0));
	}
}

TEST_CASE("consist braking: the force over what a car takes goes to the other cars") {
	limited_braking const free{{10.0, 10.0, 10.0}};
	CHECK(free.over == 0.0);
	for (auto const position : free.positions) {
		CHECK(position == doctest::Approx(0.716803));
	}
	limited_braking const limited{{10.0, 0.2, 10.0}};
	CHECK(limited.over == 1.0);
	CHECK(limited.positions[1] == doctest::Approx(0.166916));
	CHECK(limited.positions[0] > free.positions[0]);
	CHECK(limited.positions[2] == doctest::Approx(limited.positions[0]));
	CHECK(limited.positions[0] == doctest::Approx(1.266691));
}

TEST_CASE("consist braking: the cars taking the force of another one go no further than they take themselves") {
	// the force moved from the middle car puts the two others over what they take too
	limited_braking const limited{{1.5, 0.2, 1.5}};
	CHECK(limited.over == 3.0);
	CHECK(limited.positions[0] == doctest::Approx(1.07776));
	CHECK(limited.positions[1] == doctest::Approx(0.166916));
	CHECK(limited.positions[2] == doctest::Approx(1.07776));
	limited_braking const low{{0.2, 0.2, 0.2}};
	CHECK(low.over == 3.0);
	CHECK(low.positions[0] == doctest::Approx(0.184425));
	CHECK(low.positions[1] == doctest::Approx(0.166916));
	CHECK(low.positions[2] == doctest::Approx(0.184425));
}

namespace {

// what the cases below run on: the Elf with rails which hold it, and air in the brake pipe, which nobody minding the
// vigilance device would lose (the ED brake of the Elf goes out with it)
void put_on_rails(elf &Unit) {
	Unit.line.friction = 1.0;
	for (std::size_t index = 0; index < Unit.unit.size(); ++index) {
		Unit.unit[index].hold_brake_pipe(5.0);
	}
}

// the Elf at full service braking from 50 km/h to a stop, its ED brake giving its whole force down to 8 km/h: the
// decelerations of the tenths of a second from there to 1.5 km/h
struct stop_run {
	stop_run(double const FadeRate, double const FadeDelay) {
		elf unit;
		REQUIRE(unit.ready);
		put_on_rails(unit);
		unit.cab().brakes.blending.edFadeRate = FadeRate;
		unit.cab().brakes.blending.edFadeDelay = FadeDelay;
		unit.cab().SetMainCtrlPos(0);
		for (auto *car : unit.cars) {
			car->inductionMotor.braking.fullSpeed = 8.0;
			car->SetSpeedForTest(50.0);
		}
		while (time < 60.0 && unit.cab().Vel > 1.5) {
			auto const before{unit.cab().V()};
			unit.step(0.095);
			time += 0.1;
			if (unit.cab().Vel > 8.0) {
				continue;
			}
			auto const slowing{(before - unit.cab().V()) / 0.1};
			least = std::min(least, slowing);
			most = std::max(most, slowing);
			handedOver = unit.cab().brakes.blending.edFadeTime >= 0.0;
		}
		edLeft = -std::min(unit.cab().inductionMotor.state.maxForce, 0.0);
	}
	double time{0.0};
	double least{100.0};
	double most{0.0};
	double edLeft{0.0}; // of the head car at the end [kN]
	bool handedOver{false};
};

} // namespace

TEST_CASE("consist braking: the ED brake is handed over to the EP one by time, the EP one ahead for its cylinders to fill") {
	// by the speed, from Vh1 to Vh0: some of the ED brake is left down to 2 km/h
	stop_run const byspeed{0.0, 0.0};
	CHECK_FALSE(byspeed.handedOver);
	stop_run const together{0.7, 0.0};
	stop_run const ahead{0.7, 0.2};
	CHECK(together.handedOver);
	CHECK(ahead.handedOver);
	CHECK(ahead.edLeft < 0.001);
	// started together the EP brake is late, and the unit brakes weaker in the middle of it
	CAPTURE(together.least);
	CAPTURE(ahead.least);
	CHECK(ahead.least > together.least + 0.08);
	CHECK(ahead.least > byspeed.least);
	CHECK(ahead.most < 1.2);
}

TEST_CASE("consist braking: the ED brake stays handed over until the braking ends or the unit is faster again") {
	elf unit;
	REQUIRE(unit.ready);
	put_on_rails(unit);
	unit.cab().brakes.blending.edFadeRate = 5.0;
	unit.cab().SetMainCtrlPos(0);
	auto const run_at = [&unit](double const Speed, double const Seconds) {
		auto time{0.0};
		while (time < Seconds) {
			for (auto *car : unit.cars) {
				car->SetSpeedForTest(Speed);
			}
			unit.step(0.005);
			time += 0.01;
		}
		return unit.cab().AnPos();
	};
	CHECK(run_at(30.0, 5.0) == doctest::Approx(1.0));
	CHECK(run_at(4.0, 2.0) == 0.0);
	CHECK(run_at(4.0, 5.0) == 0.0);
	for (auto const *car : unit.cars) {
		CHECK(car->brakes.blending.edFading);
	}
	CHECK(run_at(6.0, 2.0) == 0.0); // a little over the 5 km/h it was handed over at
	CHECK(unit.cab().brakes.blending.edFading);
	CHECK(run_at(7.5, 5.0) == doctest::Approx(1.0));
	CHECK_FALSE(unit.cab().brakes.blending.edFading);
	CHECK(run_at(6.0, 2.0) == doctest::Approx(1.0)); // and back, not under it yet
}

TEST_CASE("consist braking: the ED brake handed over stays so with the ED brake alone (ScndS) too, and the EP one brakes") {
	elf unit;
	REQUIRE(unit.ready);
	put_on_rails(unit);
	unit.cab().brakes.blending.edFadeRate = 5.0;
	unit.cab().ScndS = true;
	unit.cab().SetMainCtrlPos(0);
	auto const run_at = [&unit](double const Speed, int const Steps) {
		for (auto count{0}; count < Steps; ++count) {
			for (auto *car : unit.cars) {
				car->SetSpeedForTest(Speed);
			}
			unit.step(0.005);
		}
	};
	run_at(30.0, 501);
	CHECK_FALSE(unit.cab().brakes.blending.edFading);
	run_at(4.0, 501);
	CHECK(unit.cab().brakes.blending.edFading);
	run_at(6.0, 501); // over the 5 km/h it was handed over at
	CHECK(unit.cab().brakes.blending.edFading);
	CHECK(unit.cab().AnPos() == 0.0);
	CHECK(unit.cab().brakes.cylinderPressure > 0.5);
	run_at(7.5, 501);
	CHECK_FALSE(unit.cab().brakes.blending.edFading);
}

TEST_CASE("consist braking: the ED brake handed over by time gives nothing under Vh0, however slow the handing over") {
	elf unit;
	REQUIRE(unit.ready);
	put_on_rails(unit);
	unit.step(12.0); // the air of the train brake let out, which keeps the ED brake off
	unit.cab().brakes.blending.edFadeRate = 0.01;
	for (auto *car : unit.cars) {
		car->inductionMotor.braking.offSpeed = 5.0;
		car->inductionMotor.braking.fullSpeed = 8.0;
	}
	unit.cab().SetMainCtrlPos(0);
	auto const force_at = [&unit](double const Speed) {
		for (auto count{0}; count < 500; ++count) {
			for (auto *car : unit.cars) {
				car->SetSpeedForTest(Speed);
			}
			unit.step(0.005);
		}
		return -std::min(unit.cab().inductionMotor.state.maxForce, 0.0);
	};
	force_at(30.0);
	CHECK(force_at(5.1) > 40.0); // hardly any of it handed over yet
	CHECK(unit.cab().brakes.blending.edFading);
	CHECK(force_at(4.9) < 0.001);
	CHECK(unit.cab().brakes.blending.edFading);
	CHECK(unit.cab().brakes.cylinderPressure > 0.5); // the EP brake gives all of it
}

namespace {

constexpr auto fade_ignored{"EdFadeRate ignored"};

bool logged(test::log_capture const &Log, std::string_view const Text) {
	auto const lines{Log.lines()};
	return std::ranges::any_of(lines, [Text](std::string_view const Line) { return Line.find(Text) != std::string::npos; });
}

// the ED brake of a Vectron, which has a lever of its own for it, at full with the speed held: its force at each of the speeds [kN]
std::vector<double> lever_braking(definition const &Definition) {
	test::consist train;
	train.add(Definition, 1);
	test::track const line{1.0, 0.0, test::catenary_3kv};
	auto &loco{train[0].physics()};
	REQUIRE(test::start_up(test::driving(train), line));
	test::release_brakes(loco);
	train[0].hold_brake_pipe(5.0);
	std::vector const cars{&loco};
	physics::ConsistBrakeBlending blending;
	REQUIRE(loco.DynamicBrakeLevelSet(1.0));
	std::vector<double> forces;
	for (auto const speed : {30.0, 9.0, 7.0, 6.0}) {
		for (auto count{0}; count < 1000; ++count) {
			loco.SetSpeedForTest(speed);
			train.step(line, 0.01);
			blending.Update(loco, cars, {}, 0.01);
		}
		CHECK_FALSE(loco.brakes.blending.edFading);
		forces.push_back(-loco.inductionMotor.state.maxForce);
	}
	return forces;
}

} // namespace

TEST_CASE("consist braking: the ED brake with a lever of its own isn't handed over by time, whatever the order of the .fiz") {
	auto const plain{definition::fiz("vectron_v1/wariant_7w")};
	auto both{plain};
	both.set("Blending", "EdFadeRate", 0.7);
	// the same with the section of the blending read before the one with the lever
	auto text{both.text()};
	auto const start{text.find("Blending:")};
	REQUIRE(start != std::string::npos);
	REQUIRE(start > text.find("SplitEDPneumaticBrake"));
	auto const end{text.find('\n', start)};
	auto const section{text.substr(start, end - start)};
	text.erase(start, section.size());
	test::scratch_folder const folder{"ed_fade_split"};
	auto const turned{definition::source(folder.write("turned.fiz", section + "\n" + text))};

	auto const expected{lever_braking(plain)};
	REQUIRE(expected.front() > 50.0);
	REQUIRE(expected[2] > 1.0); // some of it left between Vh0 and Vh1
	for (auto const &fading : {both, turned}) {
		test::log_capture const log;
		test::vehicle loco{fading};
		REQUIRE(loco->brakes.electrodynamic.splitFromPneumatic);
		CHECK(loco->brakes.blending.edFadeRate == 0.0);
		CHECK(logged(log, fade_ignored));
		CHECK(lever_braking(fading) == expected);
	}
	// without the lever the key stays, and nothing is logged
	auto joint{both};
	joint.set("Cntrl", "SplitEDPneumaticBrake", "No");
	test::log_capture const log;
	test::vehicle loco{joint};
	CHECK(loco->brakes.blending.edFadeRate == 0.7);
	CHECK_FALSE(logged(log, fade_ignored));
}

TEST_CASE("consist braking: a vehicle the blending no longer reaches has its ED brake fade with the speed again") {
	elf unit;
	REQUIRE(unit.ready);
	put_on_rails(unit);
	unit.step(12.0); // the air of the train brake let out, which keeps the ED brake off
	unit.cab().brakes.blending.edFadeRate = 0.01;
	unit.cab().SetMainCtrlPos(0);
	auto const hold = [&unit](double const Speed, auto &&Step) {
		for (auto count{0}; count < 500; ++count) {
			for (auto *car : unit.cars) {
				car->SetSpeedForTest(Speed);
			}
			Step();
		}
	};
	auto const blended = [&unit]() { unit.step(0.005); };
	hold(30.0, blended);
	hold(4.0, blended);
	auto &last{*unit.cars.back()};
	REQUIRE(last.brakes.blending.edFading);
	auto const full{-last.inductionMotor.state.maxForce};
	REQUIRE(full > 40.0);
	hold(4.0, [&unit]() { unit.unit.step(unit.line, 0.01); }); // 5 s without the blending
	CHECK_FALSE(last.brakes.blending.edFading);
	CHECK(-last.inductionMotor.state.maxForce == doctest::Approx(full * 2.0 / 3.0).epsilon(0.02)); // of Vh0 2 to Vh1 5
}

namespace {

// the Elf held by its holding brake on a grade of 20 per mille against it, then power demanded for 20 s, each motor car
// giving at most Force [kN]; the grade pulls it back with some 21 kN
struct hill_start {
	hill_start(double const Release, double const Force) {
		elf unit;
		REQUIRE(unit.ready);
		put_on_rails(unit);
		unit.line.gradient = -0.02;
		unit.cab().brakes.holding.releaseForce = Release;
		for (auto *car : unit.cars) {
			car->inductionMotor.traction.startingForce = std::min(car->inductionMotor.traction.startingForce, Force);
		}
		unit.cab().SetMainCtrlPos(0);
		unit.step(5.0);
		held = unit.cab().ShuntMode;
		unit.cab().SetMainCtrlPos(unit.cab().MainCtrlPosNo);
		auto time{0.0};
		while (time < 20.0) {
			unit.step(0.095);
			time += 0.1;
			position += unit.cab().V() * 0.1;
			back = std::min(back, position);
		}
	}
	bool held{false};
	double position{0.0}; // at the end, up the grade [m]
	double back{0.0}; // the furthest it rolled back [m]
};

} // namespace

TEST_CASE("consist braking: the holding brake waits for the motors to hold the consist on the grade") {
	// motors too weak for the grade: let go of, the unit rolls back
	hill_start const rolling{0.0, 8.0};
	CHECK(rolling.held);
	CHECK(rolling.back < -1.0);
	hill_start const waiting{1.1, 8.0};
	CHECK(waiting.held);
	CHECK(waiting.back > -0.02);
	CHECK(waiting.position < 0.02);
	// strong enough, it starts
	hill_start const starting{1.1, 75.0};
	CHECK(starting.back > -0.02);
	CHECK(starting.position > 20.0);
}

TEST_CASE("consist braking: the pull of the grade is the one on the whole train, the vehicles turned round and the hauled ones too") {
	using enum VehicleEnd;
	test::vehicle lead{definition::fiz("elf_v1/21we-a"), 0.0, "lead", 1};
	test::vehicle hauled{definition::fiz("4e_v1/4e")}; // the heavier one
	REQUIRE(hauled->TotalMassxg > lead->TotalMassxg);
	lead->DirAbsolute = 1;
	lead->brakes.holding.releaseForce = 1.1;
	REQUIRE(hauled->DirAbsolute == 0);
	auto const holds = [&](double const Lead, double const Hauled) {
		lead->RunningShape.dHtrack = Lead;
		hauled->RunningShape.dHtrack = Hauled;
		return physics::ConsistBrakeBlending::HoldsGrade(lead.physics());
	};
	CHECK_FALSE(holds(-0.02, 0.0)); // uphill, and no force of the motors
	CHECK(holds(0.02, 0.0));
	CHECK(holds(0.02, -0.02)); // not coupled yet
	auto const couple = [&](VehicleEnd const End) {
		lead->Attach(rear, End, &hauled.physics(), Coupling::coupler, true, false);
		hauled->Attach(End, rear, &lead.physics(), Coupling::coupler, true, false);
	};
	couple(front); // the same way round: the same sign of the grade
	CHECK_FALSE(holds(0.0, -0.02));
	CHECK_FALSE(holds(0.02, -0.02));
	CHECK(holds(-0.02, 0.04));
	lead->Dettach(rear);
	REQUIRE(lead->Couplers[rear].CouplingFlag.Empty());
	hauled->Dettach(front);
	couple(rear); // the other way round
	CHECK_FALSE(holds(0.0, 0.02));
	CHECK(holds(0.0, -0.02));
	// no key, no waiting
	lead->brakes.holding.releaseForce = 0.0;
	CHECK(holds(-0.02, 0.02));
}

namespace {

// the Elf held by its holding brake, on the level or a grade, then power demanded, with the state of the start every 0.1 s
struct held_start {
	struct moment {
		double shown{0.0}; // the demand of the controller, as the cab shows it
		double force{0.0}; // of all the motors [kN]
		double current{0.0}; // the most of the motor currents [A]
		double inverter{0.0}; // the frequency the sound of the inverters goes by
		double speed{0.0}; // [km/h]
	};
	held_start(double const Delay, double const Release, double const Gradient = 0.0) {
		elf unit;
		REQUIRE(unit.ready);
		put_on_rails(unit);
		unit.line.gradient = Gradient;
		unit.cab().brakes.holding.releaseDelay = Delay;
		unit.cab().brakes.holding.releaseForce = Release;
		unit.cab().SetMainCtrlPos(0);
		unit.step(5.0);
		// the driver waits at neutral, held by the holding brake. straight from braking the ED brake would keep the motors for a while
		unit.cab().SetMainCtrlPos(unit.cab().MainCtrlNoPowerPos());
		unit.step(5.0);
		REQUIRE(unit.cab().ShuntMode);
		REQUIRE(unit.cab().brakes.cylinderPressure > 1.0);
		unit.cab().SetMainCtrlPos(unit.cab().MainCtrlPosNo);
		for (int tenth = 0; tenth < 120; ++tenth) {
			unit.step(0.095);
			moment now;
			now.shown = unit.cab().EimicReal();
			now.speed = unit.cab().Vel;
			position += unit.cab().V() * 0.1;
			back = std::min(back, position);
			for (auto const *car : unit.cars) {
				now.force += std::abs(car->Ft()) * 0.001;
				now.current = std::max(now.current, std::abs(car->inductionMotor.state.fieldCurrent));
				now.inverter = std::max(now.inverter, car->inductionMotor.inverterFrequency);
			}
			run.emplace_back(now);
		}
	}
	moment const &at(double const Seconds) const { return run[static_cast<std::size_t>(std::lround(Seconds * 10.0)) - 1]; }
	std::vector<moment> run;
	double position{0.0}; // at the end [m]
	double back{0.0}; // the furthest it rolled back [m]
};

} // namespace

TEST_CASE("consist braking: the motors stay off until the holding brake lets go, then come in from nothing") {
	// as the EN76 starts: the demand rises after 1 s, the brake lets go after 2 s
	held_start const start{2.0, 0.0};
	for (auto const second : {0.2, 0.9, 1.5, 1.9, 2.1, 2.5, 3.0, 3.5, 4.0, 6.0, 8.0}) {
		auto const &now{start.at(second)};
		MESSAGE(second << " s: demand " << now.shown << ", " << now.force << " kN, " << now.current << " A, inverter " << now.inverter << ", " << now.speed << " km/h");
	}
	for (int tenth = 1; tenth < 20; ++tenth) {
		CAPTURE(tenth);
		CHECK(start.at(0.1 * tenth).force < 0.1);
		CHECK(start.at(0.1 * tenth).current < 1.0);
		CHECK(start.at(0.1 * tenth).inverter < 0.001);
		CHECK(start.at(0.1 * tenth).speed < 0.01);
	}
	// the demand shown isn't held back
	CHECK(start.at(1.9).shown > 0.1);
	// no jump as the brake lets go, nor anywhere on the way to the demand
	auto const full{start.at(12.0).force};
	for (std::size_t index = 1; index < start.run.size(); ++index) {
		CAPTURE(index);
		CHECK(start.run[index].force - start.run[index - 1].force < 0.1 * full);
	}
	CHECK(start.at(2.5).force > 1.0);
	CHECK(start.at(8.0).speed > 5.0);
}

TEST_CASE("consist braking: the motors of a holding brake without a delay, or one waiting for them, aren't held back") {
	held_start const undelayed{0.0, 0.0};
	CHECK(undelayed.at(0.5).force > 0.5);
	// the brake waits for the force of the motors: without it, it would never let go
	held_start const waiting{2.0, 1.1};
	CHECK(waiting.at(1.9).force > 1.0);
	CHECK(waiting.at(8.0).speed > 5.0);
}

TEST_CASE("consist braking: with the motors off until the holding brake lets go, the unit starts up a grade of 20 permille") {
	held_start const start{2.0, 0.0, -0.02};
	MESSAGE("back " << start.back << " m, at the end " << start.position << " m, " << start.at(12.0).speed << " km/h");
	CHECK(start.back > -0.05);
	CHECK(start.position > 5.0);
}

TEST_CASE("consist braking: the motors follow the demand at once under way") {
	elf unit;
	REQUIRE(unit.ready);
	put_on_rails(unit);
	unit.cab().brakes.holding.releaseDelay = 2.0;
	for (auto *car : unit.cars) {
		car->SetSpeedForTest(40.0);
	}
	unit.cab().SetMainCtrlPos(unit.cab().MainCtrlNoPowerPos());
	unit.step(5.0);
	REQUIRE_FALSE(unit.cab().ShuntMode);
	unit.cab().SetMainCtrlPos(unit.cab().MainCtrlPosNo);
	// short of the delay, with what was left of the braking before gone
	unit.step(1.5);
	for (auto const *car : unit.cars) {
		CHECK(car->brakes.holding.tractionLimit == 1.0);
	}
	CHECK(unit.cab().Ft() > 10000.0);
}

TEST_CASE("consist braking: the holding brake comes in under its speed and is off over twice of it") {
	auto const shunting = [](double const HoldingSpeed, double const Speed, bool const Before) {
		elf unit;
		REQUIRE(unit.ready);
		unit.cab().brakes.holding.speed = HoldingSpeed;
		unit.cab().ShuntMode = Before;
		unit.cab().eimic = -1.0;
		unit.cab().SetMainCtrlPos(0);
		unit.cab().SetSpeedForTest(Speed);
		unit.blending.Update(unit.cab(), unit.cars, {}, 0.01);
		return unit.cab().ShuntMode;
	};
	// as before without the key
	CHECK(physics::HoldingBrake{}.speed == 0.5);
	CHECK(shunting(0.5, 0.4, false));
	CHECK_FALSE(shunting(0.5, 0.9, false));
	CHECK(shunting(0.5, 0.9, true));
	CHECK_FALSE(shunting(0.5, 1.1, true));
	// the unit's own
	CHECK(shunting(1.0, 0.9, false));
	CHECK(shunting(1.0, 1.9, true));
	CHECK_FALSE(shunting(1.0, 2.1, true));
}

TEST_CASE("consist braking: half of the inverters out, the others brake with EDInverterLoss and the air makes up for the rest") {
	elf whole{{{"InvNo", 2}}};
	elf cut{{{"InvNo", 2}}};
	elf halved{{{"InvNo", 2}, {"EDInverterLoss", "Proportional"}}};
	REQUIRE(whole.ready);
	REQUIRE(cut.ready);
	REQUIRE(halved.ready);
	halve_inverters(cut);
	halve_inverters(halved);
	running_braking const all{whole};
	running_braking const none{cut};
	running_braking const half{halved};
	REQUIRE(all.motors > 50.0);
	CHECK(none.most == 0.0);
	CHECK(none.motors == doctest::Approx(0.0));
	CHECK(half.most == doctest::Approx(0.5 * all.most));
	CHECK(half.motors == doctest::Approx(0.5 * all.motors).epsilon(0.05));
	CHECK(half.cylinders > all.cylinders);
	CHECK(half.cylinders < none.cylinders);
}

TEST_CASE("consist braking: the driver's limit cuts the ED brakes and the air makes up for it") {
	elf plain;
	elf limited{{{"EDLimitPN", 20}}};
	REQUIRE(plain.ready);
	REQUIRE(limited.ready);
	for (auto *car : limited.cars) {
		car->inductionMotor.ToggleBrakingLimit();
	}
	running_braking const all{plain};
	running_braking const cut{limited};
	CHECK(cut.motors > 0.0);
	CHECK(cut.motors < 20.5 * 3.0);
	CHECK(cut.motors < all.motors);
	CHECK(cut.cylinders > all.cylinders);
}

TEST_CASE("consist braking: a control car takes the lever of the car it drives with, between its positions too") {
	elf unit;
	REQUIRE(unit.ready);
	auto &lead{unit.cab()};
	lead.Power = 0.0;
	lead.EIMCtrlType = 0;
	auto &driven{*unit.cars[1]};
	driven.MainCtrlPosNo = lead.MainCtrlPosNo;
	physics::ConsistBrakeBlending::Inputs given;
	given.owner = &driven;

	driven.SetMainCtrlPos(3);
	driven.HoldMainCtrlAt(3.5);
	unit.blending.Update(lead, unit.cars, given, 0.01);
	CHECK(lead.MainCtrlPos() == 3);
	CHECK(lead.MainCtrlPosSmooth() == doctest::Approx(3.5));

	driven.SetMainCtrlPos(3);
	unit.blending.Update(lead, unit.cars, given, 0.01);
	CHECK(lead.MainCtrlPosSmooth() == 3.0);
}

TEST_CASE("consist braking: an emergency braking goes by the air alone with EDEmergencyOff") {
	for (auto const threshold : {0.0, 3.0}) {
		CAPTURE(threshold);
		elf unit{{{"EDEmergencyOff", threshold}}};
		REQUIRE(unit.ready);
		unit.blending.Update(unit.cab(), unit.cars, {}, 0.01);
		auto const before{unit.blending.Figures()[electrodynamic]};
		CHECK(before > 0.0);
		for (auto *car : unit.cars) {
			car->brakePipe.SetPressure(2.0);
		}
		REQUIRE(unit.cab().brakePipe.Pressure() < 3.0);
		unit.blending.Update(unit.cab(), unit.cars, {}, 0.01);
		CHECK(unit.blending.Figures()[electrodynamic] == (threshold > 0.0 ? 0.0 : before));
	}
}
