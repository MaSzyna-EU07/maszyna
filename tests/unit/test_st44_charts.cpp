#include "stdafx.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <stdexcept>
#include <string>

#include "consist.h"
#include "doctest.h"
#include "drive.h"

#include "physics/components/st44/maincircuit.h"

// the data of the charts of the ST44 against its book, written to ST44_CHART_DIR; run by hand:
// ST44_CHART_DIR=<folder> eu07_unit_tests -tc="st44 charts*" --no-skip; the author's model of the ST44 draws them against the book

using test::definition;
using test::vehicle;

namespace {

struct no_st44_circuit : std::logic_error {
	no_st44_circuit() : std::logic_error("the vehicle has no main circuit of the ST44") {}
};

test::track const flat{0.15, 0.0};
constexpr double dt{0.01};

// the ST44's main circuit of the vehicle (physics/components/st44/maincircuit.h)
physics::st44::MainCircuit const &circuit_of(physics::Vehicle const &Mover) {
	auto const *circuit{dynamic_cast<physics::st44::MainCircuit const *>(Mover.DieselCircuit())};
	if (circuit == nullptr) {
		throw no_st44_circuit{};
	}
	return *circuit;
}

// for a test: the ST44's main circuit set otherwise
physics::st44::MainCircuit &circuit_for_test(physics::Vehicle &Mover) {
	auto *circuit{dynamic_cast<physics::st44::MainCircuit *>(Mover.DieselCircuitForTest())};
	if (circuit == nullptr) {
		throw no_st44_circuit{};
	}
	return *circuit;
}
// ST44_FIZ: another file to compare, the one of the game say
char const *fiz() {
	auto const *other{std::getenv("ST44_FIZ")};
	return other ? other : "docs/st44_v2/st44.fiz.inc";
}
constexpr double windings{110.0};

std::string out(std::string const &Name) {
	auto const *dir{std::getenv("ST44_CHART_DIR")};
	return std::string(dir ? dir : ".") + "/" + Name;
}

template <typename State>
void hold(test::driven const &Driven, double const Speed, double const Seconds, State const &Each, test::vehicle &Loco) {
	auto const steps{static_cast<int>(std::lround(Seconds / dt))};
	for (int i = 0; i < steps; ++i) {
		if (i % 100 == 0) {
			if (Driven.cab.SecuritySystem.is_blinking()) {
				Driven.cab.SecuritySystemReset();
			}
			Each(Loco);
		}
		Driven.controlling.SetSpeedForTest(Speed);
		Driven.run(dt, flat);
	}
}

// table 11-2 on the locomotive: hot, the fan of the radiators at its full, the compressor cut out
void loco_state(test::vehicle &Loco) {
	Loco->SetCoolingForTest(86.0, 69.0, 60.0);
	circuit_for_test(Loco.physics()).SetTemperatureForTest(windings);
	Loco->air.AddAir(std::max(0.0, 8.6 * Loco->air.config.mainReservoirVolume - Loco->air.CompressedVolume()));
}

// table 11-2 on the stand (p. 401): the auxiliaries off but the fan of the generator and the water pumps
void stand_state(test::vehicle &Loco) {
	Loco->SetCoolingForTest(70.0, 60.0, 50.0);
	circuit_for_test(Loco.physics()).SetTemperatureForTest(windings);
	Loco->air.AddAir(std::max(0.0, 8.6 * Loco->air.config.mainReservoirVolume - Loco->air.CompressedVolume()));
}

void make_stand(test::vehicle &Loco) {
	auto &guard{Loco->EngineGuardForTest()};
	guard.auxiliaryCubic = 8.8 + 22.0; // the fan of the generator, the two water pumps (A, p. 17)
	guard.compressorPower = 0.0;
}

// the generator on a resistor: no shunting, no slip relays
void on_resistor(test::vehicle &Loco) {
	Loco->ShuntResistanceForTest().config.pickUp = {1e9, 1e9};
	circuit_for_test(Loco.physics()).CircuitForTest().config.slipRelay.voltage = 0.0;
	Loco->WheelsetsForTest().config.dry.mu0 = 5.0;
}

template <typename State>
void start(test::driven const &Driven, test::vehicle &Loco, double const Speed, int const Position, State const &Each) {
	REQUIRE(test::start_up(Driven, flat));
	test::release_brakes(Driven.cab);
	for (int i = 0; i < 3 && Driven.controlling.DirActive <= 0; ++i) {
		Driven.controlling.DirectionForward();
	}
	test::drive(Driven, flat, 20.0);
	for (int i = 0; i < 60 && Driven.controlling.MainCtrlPowerPos() < Position; ++i) {
		Driven.controlling.IncMainCtrl(1);
		hold(Driven, Speed, 1.0, Each, Loco);
	}
}

// the speed at which the generator gives the current, found on a roller rig
template <typename State>
void at_current(test::driven const &Driven, test::vehicle &Loco, double const Current, State const &Each, double &Speed) {
	auto low{0.5};
	auto high{80.0};
	for (int i = 0; i < 16; ++i) {
		hold(Driven, Speed, 12.0, Each, Loco);
		if (Loco->Im > Current) {
			low = Speed;
		}
		else {
			high = Speed;
		}
		Speed = 0.5 * (low + high);
	}
	hold(Driven, Speed, 20.0, Each, Loco);
}

} // namespace

TEST_CASE("st44 charts: force" * doctest::skip()) {
	vehicle loco{definition::source(fiz()), 5.0, "st44", 1};
	auto const driven{test::driving(loco)};
	start(driven, loco, 5.0, 15, loco_state);
	hold(driven, 5.0, 20.0, loco_state, loco);
	std::ofstream csv{out("force.csv")};
	csv << "v_km_h;F_kN;U_V;I_A;P_kW;stage;slipping\n";
	auto speed{5.0};
	while (speed < 100.01) {
		hold(driven, speed, 1.0, loco_state, loco);
		if (std::abs(speed - std::round(speed)) < 1e-6) {
			// the mean of 4 s
			double f{0.0};
			double u{0.0};
			double i{0.0};
			double slip{0.0};
			for (int k = 0; k < 400; ++k) {
				hold(driven, speed, dt, loco_state, loco);
				f += loco->Ft() / 400.0;
				u += loco->EngineVoltage / 400.0;
				i += loco->Im / 400.0;
				slip += (circuit_of(loco.physics()).MotorCircuit().IsSlipping() ? 1.0 : 0.0) / 400.0;
			}
			csv << speed << ';' << f / 1000.0 << ';' << u << ';' << i << ';' << u * i / 1000.0 << ';' << loco->ScndCtrlPos() << ';' << slip << '\n';
		}
		speed = std::round((speed + 0.25) * 100.0) / 100.0;
	}
}

TEST_CASE("st44 charts: power on the positions" * doctest::skip()) {
	auto const loco_current{std::to_array<double>({1000, 1500, 1700, 2000, 2100, 2200, 2300, 2400, 2500, 2700, 2800, 2900, 3000, 3100, 3600})};
	auto const stand_current{std::to_array<double>({790, 1025, 1240, 1410, 1540, 1674, 1820, 1940, 2050, 2160, 2270, 2360, 2450, 2550, 2740})};
	std::ofstream csv{out("positions.csv")};
	csv << "position;where;I_A;U_V;P_kW;v_km_h;rpm\n";
	for (int position = 1; position <= 15; ++position) {
		for (int where = 0; where < 2; ++where) {
			vehicle loco{definition::source(fiz()), 15.0, "st44", 1};
			auto const driven{test::driving(loco)};
			on_resistor(loco);
			if (where == 1) {
				make_stand(loco);
			}
			auto *const state{where == 0 ? loco_state : stand_state};
			auto speed{15.0};
			start(driven, loco, speed, position, state);
			auto const current{where == 0 ? loco_current[position - 1] : stand_current[position - 1]};
			at_current(driven, loco, current, state, speed);
			csv << position << ';' << (where == 0 ? "loco" : "stand") << ';' << loco->Im << ';' << loco->EngineVoltage << ';' << loco->EngineVoltage * loco->Im / 1000.0 << ';' << speed << ';' << 60.0 * loco->enrot << '\n';
		}
	}
}

TEST_CASE("st44 charts: generator" * doctest::skip()) {
	std::ofstream csv{out("generator.csv")};
	csv << "position;I_A;U_V;v_km_h\n";
	for (int position : {1, 3, 6, 9, 12, 15}) {
		vehicle loco{definition::source(fiz()), 0.3, "st44", 1};
		auto const driven{test::driving(loco)};
		on_resistor(loco);
		make_stand(loco);
		start(driven, loco, 0.3, position, stand_state);
		hold(driven, 0.3, 20.0, stand_state, loco);
		auto speed{0.3};
		while (speed < 60.0 && loco->Im > 300.0) {
			hold(driven, speed, 2.0, stand_state, loco);
			csv << position << ';' << loco->Im << ';' << loco->EngineVoltage << ';' << speed << '\n';
			speed += speed < 3.0 ? 0.1 : 0.5;
		}
	}
}


TEST_CASE("st44 charts: a train of 1500 t" * doctest::skip()) {
	test::consist train;
	train.add(definition::source(fiz()), 1);
	for (int i = 0; i < 25; ++i) {
		train.add(definition::load("wagon").set("Param", "M", 60000));
	}
	auto const driven{test::driving(train)};
	REQUIRE(test::start_up(driven, flat));
	test::release_brakes(driven.cab);
	for (int i = 0; i < 3 && driven.controlling.DirActive <= 0; ++i) {
		driven.controlling.DirectionForward();
	}
	test::drive(driven, flat, 180.0); // the brake pipe of the train filled
	auto &loco{driven.controlling};
	std::ofstream csv{out("train.csv")};
	csv << "t_s;v_km_h;F_kN;I_A;U_V;stage;position;rpm\n";
	for (int t = 0; t < 1200 && loco.V() * 3.6 < 90.0; ++t) {
		if (loco.MainCtrlPowerPos() < 15 && t % 3 == 0) {
			loco.IncMainCtrl(1);
		}
		if (driven.cab.SecuritySystem.is_blinking()) {
			driven.cab.SecuritySystemReset();
		}
		test::drive(driven, flat, 1.0);
		csv << t + 1 << ';' << loco.V() * 3.6 << ';' << loco.Ft() / 1000.0 << ';' << loco.Im << ';' << loco.EngineVoltage << ';' << loco.ScndCtrlPos() << ';' << loco.MainCtrlPowerPos() << ';' << 60.0 * loco.enrot << '\n';
	}
}
