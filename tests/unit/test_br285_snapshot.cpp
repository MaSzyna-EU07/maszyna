#include "stdafx.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <format>
#include <map>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "doctest.h"
#include "br285.h"
#include "dieselelectric.h"
#include "drive.h"
#include "logcapture.h"
#include "physics/components/br285/brakingresistor.h"
#include "physics/components/drive.h"
#include "physics/components/br285/maincircuit.h"
#include "scratch.h"
#include "simulation/simulationsnapshot.h"
#include "simulation/simulationsnapshotmover.h"
#include "vehicle/smoke.h"

// the BR 285 (Bombardier TRAXX F140 DE) saved in a snapshot and restored from it, and what it shows: the current of a
// phase of its motors, the keys of the dictionary of the Python screens its circuit and its engine give, the smoke of
// its engine and the revolutions the AI waits for before it sets off. docs/br285_v1/br285.fiz read by the parser of
// the game

using test::definition;
using test::vehicle;
using namespace test::br285;

namespace {

// the locomotive started, rolling on a rig, the controller at no effort
struct rolling {
	vehicle loco{definition::source(br285_fiz), 0.0, "br285", 1};
	test::driven driven{test::driving(loco)};
	rolling() {
		rig(loco);
		make_ready(driven);
	}
	physics::br285::MainCircuit const &circuit() { return circuit_of(loco); }
	physics::br285::MainCircuit &circuit_for_test() {
		auto *main{dynamic_cast<physics::br285::MainCircuit *>(loco->DieselCircuitForTest())};
		REQUIRE(main != nullptr);
		return *main;
	}
};

std::string br285_changed(test::scratch_folder const &Folder, std::vector<std::pair<std::string, std::string>> const &Changes) {
	return test::FizChanged(Folder, br285_fiz, "br285.fiz", Changes);
}

// the moment at the shaft of a motor of the BR 285 for the force at the rims of the four [N m]: the wheels of 1.21 m,
// the gear 115:22 with its losses, the motors driving
double motor_moment(double const Force) {
	return Force / 4.0 * 0.605 / (115.0 / 22.0) / 0.98;
}

// the random numbers as they were when the first vehicle was made
struct reseeded {
	reseeded() { test::reseed_random(); }
};

// a vehicle restored from the snapshot of the one given, as it would be loaded: made anew, the random numbers as they
// were made for the first one
struct restored {
	reseeded seed;
	vehicle loco{definition::source(br285_fiz), 0.0, "br285", 1};
	test::driven driven{test::driving(loco)};
	explicit restored(simulation::snapshot::record const &Saved) {
		rig(loco);
		simulation::snapshot::apply_mover(loco.physics(), Saved);
	}
};

// the two vehicles run on side by side at the speed, a step at a time, and are in the same state after each one: the
// numbers of the circuit, its force, the revolutions of the engine and the temperature of its water bit for bit
void same_steps_further(test::driven const &First, test::driven const &Second, double const Speed, int const Steps) {
	auto const &first{First.controlling};
	auto const &second{Second.controlling};
	for (int step = 0; step < Steps; ++step) {
		test::HoldSpeed(First, Speed, test::heldStep);
		test::HoldSpeed(Second, Speed, test::heldStep);
		CAPTURE(step);
		REQUIRE(second.DieselCircuit()->SaveNumbers() == first.DieselCircuit()->SaveNumbers());
		REQUIRE(second.Ft() == first.Ft());
		REQUIRE(second.enrot == first.enrot);
		REQUIRE(second.CoolingInUse()->EngineWater() == first.CoolingInUse()->EngineWater());
		REQUIRE(second.brakes.cylinderPressure == first.brakes.cylinderPressure);
	}
}

// the keys and values of the indications of the vehicle
std::map<std::string, double, std::less<>> indications_of(physics::Vehicle const &Loco) {
	std::map<std::string, double, std::less<>> keys;
	for (auto const &[key, value] : Loco.DieselCircuitIndications()) {
		REQUIRE(keys.emplace(std::string{key}, value).second);
	}
	return keys;
}

} // namespace

TEST_CASE("br285: snapshot round trip") {
	// T29: a snapshot taken while the locomotive brakes with its motors and its resistor is hot, or drives with a
	// converter switched off and its motors hot; a vehicle restored from it runs on the same step further, exactly
	air_temperature const air{20.f};
	test::reseed_random();
	rolling first;
	auto const &circuit{first.circuit()};
	SUBCASE("braking with the motors, the resistor hot") {
		full_brake(first.driven);
		test::HoldSpeed(first.driven, 80.0, 120.0);
		REQUIRE(first.loco->brakes.electrodynamic.on);
		REQUIRE(circuit.Resistor().Temperature() > 150.0);
		REQUIRE(circuit.BrakingResistorFanStage() == 2);
		REQUIRE(circuit.MotorsHeat().Temperature() > 25.0);
		auto const saved{test::SnapshotOf(first.loco.physics())};
		REQUIRE(saved.has("dieselcircuit"));
		restored second{saved};
		auto const &restoredCircuit{circuit_of(second.loco)};
		CHECK(restoredCircuit.SaveNumbers() == circuit.SaveNumbers());
		CHECK(restoredCircuit.Resistor().Temperature() == circuit.Resistor().Temperature());
		CHECK(restoredCircuit.MotorsHeat().Temperature() == circuit.MotorsHeat().Temperature());
		CHECK(restoredCircuit.InvertersHeat().Temperature(1) == circuit.InvertersHeat().Temperature(1));
		MESSAGE(std::format("saved at 80 km/h: {:.3f} kN, the resistor {:.2f} deg C, the motors {:.2f} deg C, the converters {:.2f} deg C",
		                    first.loco->Ft() / 1000.0, circuit.Resistor().Temperature(), circuit.MotorsHeat().Temperature(), circuit.InvertersHeat().Temperature(0)));
		same_steps_further(first.driven, second.driven, 80.0, 1000);
		CHECK(second.loco->brakes.electrodynamic.on);
		CHECK(second.loco->brakes.electrodynamic.resistorFansRunning);
	}
	SUBCASE("driving with a converter switched off, the motors hot") {
		full_effort(first.driven);
		test::HoldSpeed(first.driven, 60.0, 30.0);
		auto &main{first.circuit_for_test()};
		main.SetInverterTemperatureForTest(0, 160.0);
		main.SetMotorTemperatureForTest(185.0);
		test::HoldSpeed(first.driven, 60.0, 5.0);
		REQUIRE(circuit.InvertersHeat().IsOff(0));
		REQUIRE(circuit.MotorsHeat().ForceLimit() < 1.0);
		auto const saved{test::SnapshotOf(first.loco.physics())};
		restored second{saved};
		auto const &restoredCircuit{circuit_of(second.loco)};
		CHECK(restoredCircuit.SaveNumbers() == circuit.SaveNumbers());
		CHECK(restoredCircuit.InvertersHeat().IsOff(0));
		CHECK_FALSE(restoredCircuit.InvertersHeat().IsOff(1));
		CHECK(restoredCircuit.InvertersHeat().Share() == 0.5);
		CHECK(restoredCircuit.MotorMoment(0) == 0.0);
		MESSAGE(std::format("saved at 60 km/h: {:.3f} kN, the motors {:.2f} deg C, the converters {:.2f} / {:.2f} deg C", first.loco->Ft() / 1000.0,
		                    circuit.MotorsHeat().Temperature(), circuit.InvertersHeat().Temperature(0), circuit.InvertersHeat().Temperature(1)));
		same_steps_further(first.driven, second.driven, 60.0, 1000);
		CHECK(circuit_of(second.loco).InvertersHeat().IsOff(0));
	}
	SUBCASE("driving with the engine held cold over the speed of the train protection") {
		// the cold engine and the train protection are what the next step goes by before it works them out again
		full_effort(first.driven);
		auto const cold{[&first](double) { test::br285::set_cooling(first.loco, 30.0, test::br285::cooling_of(first.loco).Oil(), test::br285::cooling_of(first.loco).OilWater()); }};
		test::HoldSpeed(first.driven, 146.0, 10.0, cold);
		REQUIRE(circuit.Controller().IsEngineCold());
		REQUIRE(circuit.BrakesForOverspeed());
		auto const saved{test::SnapshotOf(first.loco.physics())};
		restored second{saved};
		auto const &restoredCircuit{circuit_of(second.loco)};
		CHECK(restoredCircuit.Controller().IsEngineCold());
		CHECK(restoredCircuit.BrakesForOverspeed());
		CHECK(restoredCircuit.SaveNumbers() == circuit.SaveNumbers());
	}
	static_cast<void>(simulation::snapshot::take_refusals());
}

TEST_CASE("br285: the numbers of the heat, of the cold engine and of the train protection in a snapshot are checked") {
	air_temperature const air{20.f};
	rolling run;
	full_effort(run.driven);
	test::HoldSpeed(run.driven, 60.0, 30.0);
	auto &main{run.circuit_for_test()};
	main.SetInverterTemperatureForTest(1, 160.0);
	test::HoldSpeed(run.driven, 60.0, 1.0);
	auto const numbers{run.circuit().SaveNumbers()};
	REQUIRE(numbers.size() == physics::br285::MainCircuit::snapshotNumbers);
	REQUIRE(numbers.size() == 44);
	// the cooling of the engine at the end: the circuit keeps it, the vehicle's record of CoolingModel doesn't
	auto const &cooling{run.circuit().Cooling()};
	CHECK(numbers[36] == cooling.EngineWater());
	CHECK(numbers[37] == cooling.Oil());
	CHECK(numbers[38] == cooling.OilWater());
	CHECK(numbers[42] == cooling.ChargeAir());
	CHECK(numbers[43] == cooling.Block());
	CHECK(test::SnapshotOf(run.loco.physics()).text("cooling").empty());
	// the order of the numbers is that of the record from now on
	CHECK(numbers[18] == run.circuit().MotorsHeat().Temperature());
	CHECK(numbers[19] == 1.0);
	CHECK(numbers[20] == run.circuit().InvertersHeat().Temperature(0));
	CHECK(numbers[21] == run.circuit().InvertersHeat().Temperature(1));
	CHECK(numbers[22] == 0.0);
	CHECK(numbers[23] == 1.0);
	CHECK(numbers[24] == 1.0);
	CHECK(numbers[25] == 0.0);
	CHECK(numbers[26] == run.circuit().Controller().PowerShare());
	CHECK(numbers[27] == 0.0);
	CHECK(numbers[28] == run.circuit().SlipControl().Slip(0));
	CHECK(numbers[29] == run.circuit().SlipControl().Slip(1));
	CHECK(numbers[30] == run.circuit().DiscsHeat().SurfaceTemperature());
	CHECK(numbers[31] == run.circuit().DiscsHeat().CoreTemperature());
	CHECK(numbers[32] == 1.0);
	CHECK(numbers[33] == 0.0);
	CHECK(numbers[34] == 0.0);
	CHECK(numbers[35] == 0.0);
	vehicle other{definition::source(br285_fiz), 0.0, "br285", 1};
	auto *taking{dynamic_cast<physics::br285::MainCircuit *>(other->DieselCircuitForTest())};
	REQUIRE(taking != nullptr);
	CHECK(taking->NumbersOf(numbers).count == numbers.size());
	// the record of 18 numbers the circuit kept before its heat was in it is no state of it
	CHECK(taking->NumbersOf(std::span{numbers}.first(18)).count == 0);
	CHECK(taking->NumbersOf(std::span{numbers}.first(29)).count == 0);
	// nor the record of 30 numbers before the brake discs were in it
	CHECK(taking->NumbersOf(std::span{numbers}.first(30)).count == 0);
	// nor the record of 33 numbers before the interlock of the handle was in it
	CHECK(taking->NumbersOf(std::span{numbers}.first(33)).count == 0);
	// nor that of 34 numbers before the precedence of the dynamic brake was in it
	CHECK(taking->NumbersOf(std::span{numbers}.first(34)).count == 0);
	for (std::size_t const index : std::array<std::size_t, 10>{19, 22, 23, 24, 25, 27, 32, 33, 34, 35}) {
		CAPTURE(index);
		auto wrong{numbers};
		wrong[index] = 0.5;
		CHECK(taking->NumbersOf(wrong).count == 0);
	}
	auto wrong{numbers};
	wrong[26] = 1.5;
	CHECK(taking->NumbersOf(wrong).count == 0);
	wrong[26] = -0.1;
	CHECK(taking->NumbersOf(wrong).count == 0);
	wrong = numbers;
	wrong[18] = std::nan("");
	CHECK(taking->NumbersOf(wrong).count == 0);
	// the temperatures of the resistor, of the motors, of the converters and of the brake discs: from the absolute zero
	// to 1000 deg C
	for (std::size_t const index : std::array<std::size_t, 6>{6, 18, 20, 21, 30, 31}) {
		CAPTURE(index);
		wrong = numbers;
		wrong[index] = 1.0e6;
		CHECK(taking->NumbersOf(wrong).count == 0);
		wrong[index] = -300.0;
		CHECK(taking->NumbersOf(wrong).count == 0);
		wrong[index] = -273.15;
		CHECK(taking->NumbersOf(wrong).count == numbers.size());
		wrong[index] = 1000.0;
		CHECK(taking->NumbersOf(wrong).count == numbers.size());
	}
}

TEST_CASE("br285: the current of a phase of a motor goes with its moment") {
	// 250 A at the rated 7088 N m (RatedMoment, PhaseCurrent of TraxxMotors:), shown as the current of the vehicle's
	// motors (Im), under 0 while they brake
	air_temperature const air{20.f};
	SUBCASE("at the continuous force") {
		rolling run;
		full_effort(run.driven);
		test::HoldSpeed(run.driven, 30.64, 60.0);
		auto const force{run.loco->Ft()};
		REQUIRE(force / 1000.0 == doctest::Approx(240.0).epsilon(0.002));
		MESSAGE(std::format("{:.3f} kN at 30.64 km/h: {:.2f} N m at the shaft of a motor, {:.2f} A", force / 1000.0, run.circuit().MotorMoment(0), run.loco->Im));
		CHECK(run.circuit().MotorMoment(0) == doctest::Approx(motor_moment(force)).epsilon(1e-6));
		CHECK(run.loco->Im == doctest::Approx(250.0 * motor_moment(force) / 7088.0).epsilon(1e-6));
		CHECK(run.loco->Im == doctest::Approx(250.0).epsilon(0.003));
		CHECK(run.circuit().GreatestMotorCurrent() == run.loco->Im);
	}
	SUBCASE("starting with the whole envelope") {
		rolling run;
		full_effort(run.driven);
		test::HoldSpeed(run.driven, 0.5, 10.0);
		auto const force{run.loco->Ft()};
		REQUIRE(force / 1000.0 == doctest::Approx(300.0912 - 1.053428 * 0.5).epsilon(0.002));
		CHECK(run.loco->Im == doctest::Approx(250.0 * motor_moment(force) / 7088.0).epsilon(1e-6));
	}
	SUBCASE("braking: the motors give the power back") {
		rolling run;
		full_brake(run.driven);
		test::HoldSpeed(run.driven, 60.0, 10.0);
		REQUIRE(run.loco->Ft() < 0.0);
		auto const moment{std::abs(run.circuit().MotorMoment(0))};
		CHECK(run.loco->Im < 0.0);
		CHECK(run.loco->Im == doctest::Approx(-250.0 * moment / 7088.0).epsilon(1e-9));
	}
	SUBCASE("a converter switched off: the motors left carry the force") {
		rolling run;
		full_effort(run.driven);
		test::HoldSpeed(run.driven, 60.0, 30.0);
		run.circuit_for_test().SetInverterTemperatureForTest(0, 160.0);
		test::HoldSpeed(run.driven, 60.0, 5.0);
		REQUIRE(run.circuit().MotorMoment(0) == 0.0);
		CHECK(run.loco->Im == doctest::Approx(250.0 * run.circuit().MotorMoment(3) / 7088.0).epsilon(1e-9));
		CHECK(run.circuit().MotorMoment(3) == doctest::Approx(2.0 * motor_moment(run.loco->Ft())).epsilon(1e-6));
	}
	SUBCASE("idling: none") {
		rolling run;
		test::HoldSpeed(run.driven, 0.0, 5.0);
		CHECK(run.loco->Im == 0.0);
	}
}

TEST_CASE("br285: the current of a phase is the file's to give") {
	test::scratch_folder const folder{"br285_snapshot"};
	air_temperature const air{20.f};
	SUBCASE("without its keys the current of a motor is its share of the DC link's, as before") {
		auto const file{br285_changed(folder, {{" RatedMoment=7088 PhaseCurrent=250", ""}})};
		test::log_capture const log;
		vehicle loco{definition::source(file), 0.0, "br285", 1};
		CHECK_FALSE(test::Logged(log, "the main circuit of the BR 285 needs"));
		REQUIRE(circuit_of(loco).IsDefined());
		auto const driven{test::driving(loco)};
		rig(loco);
		make_ready(driven);
		full_effort(driven);
		test::HoldSpeed(driven, 60.0, 20.0);
		auto const &circuit{circuit_of(loco)};
		CHECK(loco->Im == circuit.Link().TractionCurrent() / 4.0);
		CHECK(loco->Im > 0.0);
	}
	for (auto const *const key : {" RatedMoment=7088", " PhaseCurrent=250"}) {
		CAPTURE(key);
		test::log_capture const log;
		vehicle loco{definition::source(br285_changed(folder, {{key, ""}})), 0.0, "br285", 1};
		CHECK(test::Logged(log, "needs RatedMoment and PhaseCurrent of TraxxMotors: together"));
		CHECK_FALSE(circuit_of(loco).IsDefined());
	}
}

TEST_CASE("br285: the screens of the cab get what the circuit and its engine show") {
	air_temperature const air{20.f};
	rolling run;
	full_brake(run.driven);
	test::HoldSpeed(run.driven, 80.0, 60.0);
	auto const &circuit{run.circuit()};
	auto const keys{indications_of(run.loco.physics())};
	auto const value{[&keys](std::string_view const key) {
		auto const found{keys.find(key)};
		REQUIRE(found != keys.end());
		return found->second;
	}};
	CHECK(keys.size() == 11);
	CHECK(value("engine_power_limit") == circuit.Controller().PowerShare());
	CHECK(value("engine_power_limit") == 1.0);
	CHECK(value("t_motor") == circuit.MotorsHeat().Temperature());
	CHECK(value("t_inverter1") == circuit.InvertersHeat().Temperature(0));
	CHECK(value("t_inverter2") == circuit.InvertersHeat().Temperature(1));
	CHECK(value("t_brake_resistor") == circuit.Resistor().Temperature());
	CHECK(value("t_brake_resistor") > 100.0);
	CHECK(value("brake_resistor_fan") == 2.0);
	CHECK(value("slip_bogie1") == circuit.SlipControl().Slip(0) * 3.6);
	CHECK(value("slip_bogie2") == circuit.SlipControl().Slip(1) * 3.6);
	CHECK(value("t_nt") == test::br285::cooling_of(run.loco).OilWater());
	CHECK(value("t_charge_air") == test::br285::cooling_of(run.loco).ChargeAir());
	CHECK(value("fuel_rate_lh") == run.loco->diesel.fuelConsumptionActual);
	CHECK(value("fuel_rate_lh") > 0.0);
	SUBCASE("the share of the power is that the charge air leaves the engine") {
		full_effort(run.driven);
		test::HoldSpeed(run.driven, 60.0, 30.0, [&run](double) { test::br285::set_cooling(run.loco, test::br285::cooling_of(run.loco).EngineWater(), test::br285::cooling_of(run.loco).Oil(), 62.0); });
		REQUIRE(circuit.Controller().IsChargeAirAlarm());
		CHECK(indications_of(run.loco.physics()).at("engine_power_limit") == 0.8);
	}
	SUBCASE("another diesel-electric shows none of them") {
		vehicle other{definition::source("docs/sp32_v1/sp32.fiz"), 0.0, "sp32", 1};
		REQUIRE(other->DieselCircuit() != nullptr);
		CHECK(other->DieselCircuitIndications().empty());
	}
	SUBCASE("a circuit left undefined shows none") {
		test::scratch_folder const folder{"br285_snapshot"};
		vehicle undefined{definition::source(br285_changed(folder, {{" F0=300.0912", ""}})), 0.0, "br285", 1};
		REQUIRE_FALSE(circuit_of(undefined).IsDefined());
		CHECK(undefined->DieselCircuitIndications().empty());
	}
}

TEST_CASE("br285: the row of the force of the cab gets the force the control sets and gives") {
	air_temperature const air{20.f};
	rolling run;
	auto const &circuit{run.circuit()};
	auto const &control{circuit.Controller()};
	SUBCASE("in traction the force asked for, given and at full effort") {
		full_effort(run.driven);
		test::HoldSpeed(run.driven, 60.0, 30.0);
		auto const drive{run.loco->DieselCircuitDrive()};
		REQUIRE(drive.has_value());
		auto const speed{std::abs(run.loco->V())};
		CHECK(run.loco->EimicReal() == 1.0);
		CHECK(drive->asked == control.Demand());
		CHECK(drive->asked > 0.0);
		CHECK(drive->given == control.Force() * circuit.ForceShare());
		CHECK(drive->full == control.Envelope(speed, control.config.wheelPower));
		CHECK(drive->given / drive->full == doctest::Approx(1.0).epsilon(0.02));
		CHECK(drive->current == circuit.Link().Current());
		MESSAGE("60 km/h full effort: effort ", run.loco->EimicReal(), ", asked ", drive->asked / 1000.0, " kN, given ", drive->given / 1000.0, " kN, full ", drive->full / 1000.0, " kN, DC link ", drive->current, " A");
	}
	SUBCASE("with the dynamic brake the force under 0 and the envelope of the brake") {
		full_brake(run.driven);
		test::HoldSpeed(run.driven, 80.0, 30.0);
		auto const drive{run.loco->DieselCircuitDrive()};
		REQUIRE(drive.has_value());
		REQUIRE(control.IsBraking());
		auto const speed{std::abs(run.loco->V())};
		CHECK(run.loco->EimicReal() == -1.0);
		CHECK(drive->asked == -control.BrakeDemand());
		CHECK(drive->asked < 0.0);
		CHECK(drive->given < 0.0);
		CHECK(drive->full == control.BrakeEnvelope(speed));
		CHECK(-drive->given / drive->full == doctest::Approx(1.0).epsilon(0.02));
		MESSAGE("80 km/h full dynamic brake: asked ", drive->asked / 1000.0, " kN, given ", drive->given / 1000.0, " kN, full ", drive->full / 1000.0, " kN");
	}
	SUBCASE("another diesel-electric gives none, and its row stays as it was") {
		vehicle other{definition::source("docs/sp32_v1/sp32.fiz"), 0.0, "sp32", 1};
		REQUIRE(other->DieselCircuit() != nullptr);
		CHECK_FALSE(other->DieselCircuitDrive().has_value());
	}
}

TEST_CASE("br285: the fan of the braking resistor stands without the DC link") {
	// the fan takes its power from the DC link: with the main switch open the engine idles off its governor, the DC
	// link has no voltage, and the hot resistor cools by the air alone
	air_temperature const air{20.f};
	SUBCASE("the part") {
		vehicle loco{definition::source(br285_fiz), 0.0, "br285", 1};
		physics::br285::BrakingResistor resistor;
		resistor.config = circuit_of(loco).Resistor().config;
		REQUIRE(resistor.config.IsValid());
		resistor.SetTemperatureForTest(200.0);
		resistor.Update({.power = 0.0, .ambient = 20.0, .dt = 0.01});
		REQUIRE(resistor.FanState() != physics::br285::BrakingResistor::Fan::standing);
		resistor.Update({.power = 0.0, .ambient = 20.0, .dt = 0.01, .supplied = false});
		CHECK(resistor.FanState() == physics::br285::BrakingResistor::Fan::standing);
		CHECK(resistor.FanDraw() == 0.0);
	}
	SUBCASE("the vehicle with its main switch open") {
		rolling run;
		full_brake(run.driven);
		test::HoldSpeed(run.driven, 80.0, 60.0);
		REQUIRE(run.circuit().BrakingResistorFanStage() == 2);
		run.loco->MainSwitch(false);
		test::HoldSpeed(run.driven, 80.0, 10.0);
		INFO(60.0 * run.loco->enrot, " rpm");
		REQUIRE(run.circuit().Link().Voltage() == 0.0);
		CHECK(run.circuit().BrakingResistorFanStage() == 0);
		CHECK_FALSE(run.loco->brakes.electrodynamic.resistorFansRunning);
		CHECK(run.circuit().Resistor().Temperature() > 60.0);
	}
}

TEST_CASE("br285: a whole record of the earlier layout of 18 numbers restores nothing") {
	// the circuit's 18 numbers of before the heat went into the record, followed by the vehicle's shares of the force
	// and its fuse, as a record of that build had them
	air_temperature const air{20.f};
	test::reseed_random();
	rolling first;
	full_brake(first.driven);
	test::HoldSpeed(first.driven, 80.0, 60.0);
	auto saved{test::SnapshotOf(first.loco.physics())};
	auto const numbers{simulation::snapshot::text_numbers(saved.text("dieselcircuit"))};
	REQUIRE(numbers.size() > physics::br285::MainCircuit::snapshotNumbers);
	std::vector<double> older{numbers.begin(), numbers.begin() + 18};
	older.insert(older.end(), numbers.begin() + physics::br285::MainCircuit::snapshotNumbers, numbers.end());
	saved.set("dieselcircuit", simulation::snapshot::numbers_text(older));
	vehicle fresh{definition::source(br285_fiz), 0.0, "br285", 1};
	rig(fresh);
	auto const before{fresh->DieselCircuit()->SaveNumbers()};
	simulation::snapshot::apply_mover(fresh.physics(), saved);
	CHECK(fresh->DieselCircuit()->SaveNumbers() == before);
	CHECK(circuit_of(fresh).Resistor().Temperature() != first.circuit().Resistor().Temperature());
	static_cast<void>(simulation::snapshot::take_refusals());
}

TEST_CASE("br285: the smoke of its engine goes by the revolutions its circuit sets, and on while its motors brake") {
	// the BR 285 has no table of the positions (WWList): the rated revolutions are those of its load line
	air_temperature const air{20.f};
	rolling run;
	auto const &loco{run.loco.physics()};
	REQUIRE(loco.DElist[loco.MainCtrlPosNo].RPM == 0.0);
	CHECK(loco.EngineMaxRPM() == 1800.0);
	CHECK(loco.Drive().SmokeRatedRpm(loco) == 1800.0);
	smoke::spawn_rate const source{0.f, 20.f, 1.f, 100.f};
	auto const steady{source.rate * 0.1};
	SUBCASE("idling: the engine smokes over the steady rate of the source, as any other diesel does") {
		REQUIRE(loco.enrot * 60.0 > 0.8 * 600.0);
		REQUIRE(loco.EnginePower > 0.0);
		CHECK(smoke::vehicle_spawn_count(loco, true, source, 0.1) > steady);
	}
	SUBCASE("braking with the motors at 80 km/h, and after") {
		full_brake(run.driven);
		test::HoldSpeed(run.driven, 80.0, 10.0);
		REQUIRE(loco.Im < 0.0);
		REQUIRE(loco.DirAbsolute != 0);
		auto const braking{smoke::vehicle_spawn_count(loco, true, source, 0.1)};
		MESSAGE(std::format("braking with the motors at 80 km/h: Im {:.3f} A, the engine {:.1f} rpm and {:.3f} kW, {:.6f} to spawn", loco.Im, 60.0 * loco.enrot, loco.EnginePower, braking));
		CHECK(std::isfinite(braking));
		// not under the steady rate of the source; over it by as much as the engine works
		CHECK(braking >= steady);
		// carried over as what is pending, the next count is a number too
		auto const next{smoke::vehicle_spawn_count(loco, true, smoke::spawn_rate{braking - static_cast<float>(std::floor(braking)), 20.f, 1.f, 100.f}, 0.1)};
		CHECK(std::isfinite(next));
		no_effort(run.driven.controlling);
		test::HoldSpeed(run.driven, 80.0, 10.0);
		CHECK(std::isfinite(smoke::vehicle_spawn_count(loco, true, source, 0.1)));
	}
}

TEST_CASE("br285: the AI waits for the idling revolutions its circuit sets, every other engine for those it waited for") {
	// TController::determine_consist_state() takes an engine as started over 0.8 of these
	SUBCASE("the BR 285: those of its load line, 600 rpm, not those of its empty first position") {
		air_temperature const air{20.f};
		rolling run;
		auto const &loco{run.loco.physics()};
		REQUIRE(loco.DElist[0].RPM == 0.0);
		CHECK(run.circuit().IdleRevolutions() == 600.0);
		CHECK(loco.Drive().AiIdleRevolutions(loco) == doctest::Approx(10.0));
		CHECK(loco.enrot > 0.8 * loco.Drive().AiIdleRevolutions(loco));
	}
	SUBCASE("a diesel-electric with a table of the positions: its first row") {
		vehicle loco{definition::load("diesel_electric")};
		REQUIRE(loco->EngineType == TEngineType::DieselElectric);
		REQUIRE(loco->DElist[0].RPM == 696.0);
		CHECK(loco->Drive().AiIdleRevolutions(loco.physics()) == loco->DElist[0].RPM / 60.0);
		CHECK(loco->Drive().SmokeRatedRpm(loco.physics()) == loco->DElist[loco->MainCtrlPosNo].RPM);
	}
	SUBCASE("a diesel engine: its own idling revolutions") {
		vehicle loco{definition::load("diesel_shunter")};
		REQUIRE(loco->EngineType == TEngineType::DieselEngine);
		CHECK(loco->Drive().AiIdleRevolutions(loco.physics()) == loco->diesel.minRevolutions);
		CHECK(loco->diesel.minRevolutions == doctest::Approx(900.0 / 60.0));
		CHECK(loco->Drive().SmokeRatedRpm(loco.physics()) == loco->DElist[loco->MainCtrlPosNo].RPM);
	}
	SUBCASE("a wagon: the first row of DElist, none") {
		vehicle wagon{definition::load("wagon")};
		CHECK(wagon->Drive().AiIdleRevolutions(wagon.physics()) == 0.0);
	}
}

TEST_CASE("br285: the engine counts as starting until it is near the idling revolutions of its circuit") {
	// the smoke and the exhaust of a start go by this (smoke::engine_load(), TDynamicObject::ExhaustScales()); taken
	// against the empty first row of DElist it ended in the step it began
	air_temperature const air{20.f};
	vehicle loco{definition::source(br285_fiz), 0.0, "br285", 1};
	auto const driven{test::driving(loco)};
	REQUIRE(loco->DElist[0].RPM == 0.0);
	auto const idle{loco->Drive().AiIdleRevolutions(loco.physics())};
	REQUIRE(idle == doctest::Approx(10.0));
	// a round of the driver's actions and a second of running at a time, as test::start_up() goes
	auto starting{0};
	auto seconds{0};
	for (; seconds < 120 && loco->enrot < 0.95 * idle; ++seconds) {
		test::start_up(driven, test::heldTrack, 1.0);
		if (loco->diesel.spinningUp) {
			++starting;
			CHECK(loco->enrot < idle);
		}
	}
	REQUIRE(loco->enrot >= 0.95 * idle);
	MESSAGE(std::format("idling after {} s, of them {} s counted as starting", seconds, starting));
	CHECK(starting > 0);
	test::start_up(driven, test::heldTrack, 1.0);
	CHECK_FALSE(loco->diesel.spinningUp);
}
