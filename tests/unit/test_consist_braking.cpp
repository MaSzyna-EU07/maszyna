#include "stdafx.h"
#include "doctest.h"
#include "consist.h"
#include "drive.h"

#include "physics/consistbraking.h"

#include <array>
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
		for (auto *car : Unit.cars) {
			motors -= car->Ft() * 0.001;
			cylinders += car->brakes.cylinderPressure;
		}
	}
	double most{0.0}; // of the ED brakes, as the blending counts it [kN]
	double motors{0.0}; // what they give [kN]
	double cylinders{0.0}; // the sum of the pressures [bar]
};

// the inverters past the first half of each car switched off
void halve_inverters(elf &Unit) {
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
