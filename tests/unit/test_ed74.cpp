#include "stdafx.h"
#include "doctest.h"
#include "consist.h"
#include "drive.h"
#include "dieselelectric.h"

#include "physics/brakes.h"
#include "physics/consistbraking.h"
#include "vehicle/universalpositions.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <string>
#include <vector>

// the ED74 (Pesa 16WEk) as this branch proposes it for the SVN: the .fiz files of docs/ed74_v1 themselves, read through the parser of the
// game, and the two parts it needs which nothing had: the emergency brake position of the universal controller
// (UniCtrlEmergency) and the most power of the whole train (TrainPmax). where the figures come
// from, and which of them are assumed, is in docs/ed74-physics.md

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
	explicit ed74_train(int const Units, double const Voltage = test::catenary_3kv, definition const &Motorcar = motor_car(), definition const &Trailer = trailer()) : line{0.3, 0.0, Voltage} {
		using enum Coupling;
		auto const multiple{coupler | brakeHose | mainHose | control};
		for (auto index = 0; index < Units; ++index) {
			train.add(Motorcar, index == 0 ? 1 : 0, index == 0 ? test::consist::full_coupling : multiple);
			train.add(Trailer);
			train.add(Trailer);
			train.add(Motorcar);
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
	void speed(double const Kmh) const {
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
	// what the friction brakes give [kN]
	double friction_force() const {
		auto sum{0.0};
		for (auto const *car : cars) {
			sum += std::abs(car->Fb()) * 0.001;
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

TEST_CASE("ed74: a universal controller has an emergency brake position only with UniCtrlEmergency") {
	// a vehicle of the game with such a controller, whose lowest position is no emergency brake. the key of the Elf's controller
	// does nothing to it, nor does a value the key doesn't have
	auto const railcar{definition::fiz("sa134_v1/218mc_a")};
	for (auto const &plain : {railcar, definition{railcar}.set("Cntrl", "EIMCtrlMainEmergency", "Yes"), definition{railcar}.set("Cntrl", "UniCtrlEmergency", "Yes")}) {
		test::vehicle vehicle{plain, 0.0, "plain", 1};
		REQUIRE(vehicle->EIMCtrlType == 3);
		CHECK(vehicle->EIMCtrlEmergencyPositions() == 0);
		CHECK(vehicle->UniCtrlEmergencyPositions() == 0);
		vehicle->SetMainCtrlPos(0);
		CHECK_FALSE(vehicle->IsMainCtrlEmergencyPos());
		CHECK_FALSE(vehicle->IsMainCtrlEmergencyLoop());
	}

	test::vehicle fitted{definition{railcar}.set("Cntrl", "UniCtrlEmergency", "BrakePipe"), 0.0, "fitted", 1};
	CHECK(fitted->UniCtrlEmergencyPositions() == 1);
	CHECK(fitted->EIMCtrlEmergencyPositions() == 0);
	fitted->SetMainCtrlPos(0);
	CHECK(fitted->IsMainCtrlEmergencyPos());
	CHECK_FALSE(fitted->IsMainCtrlEmergencyLoop()); // it vents the brake pipe
	fitted->SetMainCtrlPos(1);
	CHECK_FALSE(fitted->IsMainCtrlEmergencyPos());
}

TEST_CASE("ed74: the controller of the Elf takes nothing of UniCtrlEmergency") {
	for (auto const *mainemergency : {"No", "Yes"}) {
		CAPTURE(mainemergency);
		auto const elf{definition::fiz("elf_v1/21we-a").set("Cntrl", "EIMCtrlMainEmergency", mainemergency)};
		test::vehicle plain{elf, 0.0, "plain", 1};
		test::vehicle given{definition{elf}.set("Cntrl", "UniCtrlEmergency", "Blending"), 0.0, "given", 1};
		REQUIRE(plain->EIMCtrlType == 2);
		CHECK(given->UniCtrlEmergencyPositions() == 0);
		CHECK(given->EIMCtrlEmergencyPositions() == plain->EIMCtrlEmergencyPositions());
		plain->SetMainCtrlPos(0);
		given->SetMainCtrlPos(0);
		CHECK(given->IsMainCtrlEmergencyPos() == plain->IsMainCtrlEmergencyPos());
		CHECK_FALSE(given->IsMainCtrlEmergencyLoop());
	}
}

TEST_CASE("ed74: the positions of a universal controller go to the coupled vehicles as they are") {
	for (auto const *key : {"", "BrakePipe", "Blending"}) {
		CAPTURE(key);
		test::vehicle railcar{definition::fiz("sa134_v1/218mc_a").set("Cntrl", "UniCtrlEmergency", key), 0.0, "railcar", 1};
		for (auto position{0}; position <= railcar->MainCtrlPosNo; ++position) {
			railcar->SetMainCtrlPos(position);
			CHECK(railcar->MainCtrlPosForCoupled() == position);
			CHECK(railcar->MainCtrlPosFromCoupled(position) == position);
		}
	}
}

namespace {

// the positions the AI chose before there was UniCtrlEmergency, word for word (vehicle/ai/controls.cpp at c6fbc0937)
struct positions_before {
	explicit positions_before(physics::Vehicle const &Vehicle) {
		auto const PosInc{Vehicle.MainCtrlPosNo};
		for (int i = PosInc; i >= 0; --i) {
			if (Vehicle.UniCtrlList[i].SetCtrlVal <= 0 && Vehicle.UniCtrlList[i].SpeedDown > 0.01) {
				down = i;
				break;
			}
		}
		downfast = down;
		if (downfast > 0) {
			downfast -= 1;
		}
		holding = Vehicle.MainCtrlPosNo - 1;
		for (int i = Vehicle.MainCtrlPosNo; i >= 0; i--) {
			if (Vehicle.UniCtrlList[i].SetCtrlVal <= 0 && Vehicle.UniCtrlList[i].SpeedDown < 0.01) {
				holding = i;
				break;
			}
		}
		for (int i = PosInc; i >= 0; --i) {
			if (Vehicle.UniCtrlList[i].SetCtrlVal <= 0) {
				if (Vehicle.UniCtrlList[i].SpeedDown == 0.0) {
					electrickeep = i;
				}
				if (Vehicle.UniCtrlList[i].SpeedDown > 0.01) {
					electricdown = i;
					break;
				}
			}
		}
	}
	int down{0};
	int downfast{0};
	int holding{0};
	int electrickeep{0};
	int electricdown{0};
};

// the settings and the rates of a row of the controller which the choices tell apart
constexpr std::array row_settings{-1.0, 0.0, 1.0};
constexpr std::array row_rates{0.0, 0.005, 0.01, 0.25};
constexpr int row_kinds{static_cast<int>(row_settings.size() * row_rates.size())};

// the controller given the table of the number, of the rows up to the last one
void set_table(physics::Vehicle &Vehicle, int const Last, int const Table) {
	auto rest{Table};
	for (auto row{0}; row <= Last; ++row) {
		auto const kind{static_cast<std::size_t>(rest % row_kinds)};
		rest /= row_kinds;
		Vehicle.UniCtrlList[row].SetCtrlVal = row_settings[kind % row_settings.size()];
		Vehicle.UniCtrlList[row].SpeedDown = row_rates[kind / row_settings.size()];
	}
}

bool chosen_as_before(physics::Vehicle const &Vehicle) {
	using namespace universalpositions;
	positions_before const before{Vehicle};
	auto const [keep, down]{PowerSettling(Vehicle)};
	return PowerDown(Vehicle) == before.down && PowerDownFast(Vehicle) == before.downfast && PowerHold(Vehicle) == before.holding && keep == before.electrickeep && down == before.electricdown;
}

// whether any of the positions the AI chooses is the lowest one
bool chooses_lowest(physics::Vehicle const &Vehicle) {
	using namespace universalpositions;
	auto const [keep, down]{PowerSettling(Vehicle)};
	return std::min({PowerDown(Vehicle), PowerDownFast(Vehicle), PowerHold(Vehicle), keep, down}) < 1;
}

} // namespace

TEST_CASE("ed74: the AI goes to the positions of a universal controller it went to before, and never to its emergency brake") {
	test::vehicle plain{definition::fiz("sa134_v1/218mc_a"), 0.0, "plain", 1};
	test::vehicle fitted{definition::fiz("sa134_v1/218mc_a").set("Cntrl", "UniCtrlEmergency", "BrakePipe"), 0.0, "fitted", 1};
	REQUIRE(fitted->UniCtrlEmergencyPositions() == 1);
	CHECK(universalpositions::FullBrake(plain.physics()) == 0);
	CHECK(universalpositions::FullBrake(fitted.physics()) == 1);
	// every table of up to five rows
	auto differences{0};
	auto emergencies{0};
	auto tables{0};
	for (auto last{0}; last < 5; ++last) {
		plain->MainCtrlPosNo = last;
		fitted->MainCtrlPosNo = last;
		auto const count{static_cast<int>(std::lround(std::pow(row_kinds, last + 1)))};
		for (auto table{0}; table < count; ++table) {
			set_table(plain.physics(), last, table);
			set_table(fitted.physics(), last, table);
			++tables;
			if (false == chosen_as_before(plain.physics())) {
				++differences;
			}
			// the key needs a position without power above the emergency brake, and one which gives it
			if (last > 1 && chooses_lowest(fitted.physics())) {
				++emergencies;
			}
		}
	}
	CHECK(tables == 271452);
	CHECK(differences == 0);
	CHECK(emergencies == 0);
}

TEST_CASE("ed74: UniCtrlEmergency needs a position without power above it") {
	auto const railcar = [](nlohmann::ordered_json const &Rows) {
		return definition::fiz("sa134_v1/218mc_a").set("Cntrl", "UniCtrlEmergency", "BrakePipe").set("Cntrl", "MCPN", Rows.size() - 1).set("UCList", "Size", Rows.size() - 1).set("UCList", "rows", Rows);
	};
	SUBCASE("the row 1 gives power") {
		test::vehicle vehicle{railcar({{0, 0, -1, -1, -1, 1.0, 1.0, 0, 1, 0}, {1, 0, 0, 1, 0, 0.0, 0.0, 1, 2, 0}, {2, 0, 0, 1, 1, 0.15, 0.0, 1, 2, 1}}), 0.0, "vehicle", 1};
		CHECK(vehicle->UniCtrlEmergencyPositions() == 0);
		vehicle->SetMainCtrlPos(0);
		CHECK_FALSE(vehicle->IsMainCtrlEmergencyPos());
	}
	SUBCASE("only the last one does") {
		test::vehicle vehicle{railcar({{0, 0, -1, -1, -1, 1.0, 1.0, 0, 1, 0}, {1, 0, -1, 0, -1, 0.0, 0.25, 2, 2, 0}, {2, 0, -1, 0, 0, 0.0, 0.0, 2, 3, 1}, {3, 0, 0, 1, 1, 0.15, 0.0, 2, 3, 2}}), 0.0, "vehicle", 1};
		CHECK(vehicle->UniCtrlEmergencyPositions() == 1);
		CHECK(vehicle->MainCtrlNoPowerPos() == 2);
	}
}

TEST_CASE("ed74: a diesel with an emergency brake position vents the brake pipe, UniCtrlEmergency=Blending or not") {
	// its brakes aren't blended: with the pipe charged nothing would brake
	for (auto const *brake : {"BrakePipe", "Blending"}) {
		CAPTURE(brake);
		// its own controller works the train brake as well (IntegratedBrakePN), which would vent the pipe either way
		test::vehicle railcar{definition::fiz("sa134_v1/218mc_a").set("Cntrl", "UniCtrlEmergency", brake).set("UCList", "IntegratedBrakePN", "No"), 0.0, "railcar", 1};
		REQUIRE(test::start_up(test::driving(railcar), {}));
		test::release_brakes(railcar.physics());
		railcar->SetMainCtrlPos(railcar->MainCtrlNoPowerPos());
		test::drive(test::driving(railcar), {}, 120.0);
		REQUIRE(railcar->brakePipe.Pressure() > 4.5);
		railcar->SetMainCtrlPos(0);
		CHECK_FALSE(railcar->IsMainCtrlEmergencyLoop());
		test::drive(test::driving(railcar), {}, 5.0);
		CHECK(railcar->brakePipe.Pressure() < 1.0);
		CHECK(railcar->brakes.cylinderPressure > 2.0);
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

	// the brakes give what is asked of them
	CHECK(unit.friction_force() == doctest::Approx(unit.blending.Figures()[2]).epsilon(0.1));

	// the train brake on top of it takes nothing of the emergency brake away
	cab.BrakeLevelSet(cab.brakes.driverValve->GetPos(bh_FB));
	unit.run_at(100.0, 5.0);
	CHECK(cab.eimic == doctest::Approx(-1.0));
	CHECK(unit.friction_force() > 1.05 * service);
	cab.BrakeLevelSet(cab.brakes.driverValve->GetPos(bh_RP));

	// it is a stable position, and the way out of it is J, which takes the braking off
	CHECK(cab.MainCtrlPos() == emergency);
	cab.SetMainCtrlPos(hold);
	unit.run_at(100.0, 10.0);
	CHECK(cab.eimic == doctest::Approx(0.0));
}

TEST_CASE("ed74: with UniCtrlEmergency=BrakePipe R vents the brake pipe, from the vehicle driven from alone") {
	test::scratch_folder const folder{"ed74_brakepipe"};
	std::vector<std::pair<std::string, std::string>> const venting{{"UniCtrlEmergency=Blending", "UniCtrlEmergency=BrakePipe"}};
	auto const car = [&](std::string_view const path, std::string const &name) {
		return definition::source(test::FizChanged(folder, path, name, venting));
	};
	ed74_train unit{1, test::catenary_3kv, car("docs/ed74_v1/310b.fiz", "310b.fiz"), car("docs/ed74_v1/411b.fiz", "411b.fiz")};
	REQUIRE(unit.ready);
	auto &cab{unit.cab()};
	cab.SetMainCtrlPos(neutral);
	unit.run_at(100.0, 10.0);

	// the controllers of the others show the same, and vent nothing
	for (auto *other : unit.cars) {
		if (other != &cab) {
			other->SetMainCtrlPos(emergency);
			CHECK(other->IsMainCtrlEmergencyPos());
		}
	}
	unit.run_at(100.0, 5.0);
	for (auto const *each : unit.cars) {
		CHECK(each->brakePipe.Pressure() > 4.8);
	}

	cab.SetMainCtrlPos(emergency);
	CHECK_FALSE(cab.IsMainCtrlEmergencyLoop());
	unit.run_at(100.0, 10.0);
	for (auto const *each : unit.cars) {
		CAPTURE(each->Name);
		CHECK(each->brakePipe.Pressure() < 1.0);
		CHECK(each->brakes.cylinderPressure > 2.5);
	}
}

TEST_CASE("ed74: driven from a car without an engine, R vents the brake pipe with UniCtrlEmergency=Blending too") {
	// nothing blends the brakes of a unit driven from there
	for (auto const position : {hold, emergency}) {
		CAPTURE(position);
		test::log_capture const log;
		test::vehicle car{trailer(), 0.0, "car", 1};
		REQUIRE(car->EngineType == TEngineType::None);
		CHECK_FALSE(test::Logged(log, "UniCtrlEmergency")); // the key is right in a part of a unit
		car->BatterySwitch(true);
		car->CabActivisation();
		REQUIRE(car->IsCabMaster());
		car->SetMainCtrlPos(position);
		car->brakes.SetHandlePosition(static_cast<int>(car->brakes.driverValve->GetPos(bh_NP)));
		car->brakePipe.SetPressure(5.0);
		car.step({});
		CHECK_FALSE(car->IsMainCtrlEmergencyLoop());
		// the valve alone: with no compressor in the car its pipe empties by the handle too
		CHECK((car->brakes.emergencyValve.flow != 0.0) == (position == emergency));
	}
}

TEST_CASE("ed74: UniCtrlEmergency on another controller does nothing, and the log says so") {
	for (auto const *path : {"elf_v1/21we-a", "vectron_v1/wariant_7w", "21xm_v1/214ma"}) {
		for (auto const *key : {"", "BrakePipe", "Blending"}) {
			CAPTURE(path);
			CAPTURE(key);
			test::log_capture const log;
			auto changed{definition::fiz(path)};
			if (*key != 0) {
				changed.set("Cntrl", "UniCtrlEmergency", key);
			}
			test::vehicle vehicle{changed, 0.0, "vehicle", 1};
			auto const universal{vehicle->EIMCtrlType == 3};
			CHECK((vehicle->UniCtrlEmergencyPositions() == 1) == (universal && *key != 0));
			CHECK(test::Logged(log, "UniCtrlEmergency ignored in") == (false == universal && *key != 0));
			CHECK(test::Logged(log, "taken as BrakePipe") == (universal && std::string_view{key} == "Blending"));
		}
	}
}

TEST_CASE("ed74: the AI taking the power off from another car leaves the controller out of the emergency brake") {
	auto const railcar{definition::fiz("sa134_v1/218mc_a")};
	test::vehicle plain{railcar, 0.0, "plain", 1};
	test::vehicle before{railcar, 0.0, "before", 1};
	test::vehicle fitted{definition{railcar}.set("Cntrl", "UniCtrlEmergency", "BrakePipe"), 0.0, "fitted", 1};
	for (auto *vehicle : {&plain, &before, &fitted}) {
		(*vehicle)->BatterySwitch(true);
		(*vehicle)->CabActivisation();
		REQUIRE((*vehicle)->CabActive != 0);
	}
	auto const off{fitted->MainCtrlNoPowerPos()};
	REQUIRE(off > 0);
	CHECK(universalpositions::PowerOff(plain.physics()) == 0);
	CHECK(universalpositions::PowerOff(fitted.physics()) == off);
	for (auto position{0}; position <= plain->MainCtrlPosNo; ++position) {
		CAPTURE(position);
		for (auto const amount : {0, 1, 2, 3}) {
			CAPTURE(amount);
			for (auto *vehicle : {&plain, &before, &fitted}) {
				(*vehicle)->SetMainCtrlPos(position);
			}
			auto const moved{before->DecMainCtrl(amount)};
			CHECK(universalpositions::StepDown(plain.physics(), amount) == moved);
			CHECK(plain->MainCtrlPos() == before->MainCtrlPos());
			auto const stepped{universalpositions::StepDown(fitted.physics(), amount)};
			CHECK(fitted->MainCtrlPos() == std::max(before->MainCtrlPos(), std::min(off, position)));
			CHECK(stepped == (fitted->MainCtrlPos() != position)); // the AI repeats it as long as it is true
		}
		for (auto *vehicle : {&plain, &fitted}) {
			(*vehicle)->SetMainCtrlPos(position);
			universalpositions::SwitchPowerOff(vehicle->physics());
		}
		CHECK(plain->MainCtrlPos() == 0);
		CHECK(fitted->MainCtrlPos() == std::min(off, position)); // a braking position stays
	}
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
	std::array const expected{153.4, 96.6, 59.8};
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

TEST_CASE("ed74: a unit with its line breaker open takes nothing of the power of the train") {
	ed74_train train{3};
	REQUIRE(train.ready);
	train.cab().SetMainCtrlPos(driveMore);
	train.run_at(60.0, 15.0);
	for (std::size_t const car : {8, 11}) {
		train.cars[car]->MainSwitch(false, range_t::local);
	}
	train.run_at(60.0, 5.0);
	REQUIRE_FALSE(train.cars[8]->lineBreaker.IsClosed());
	CHECK(train.cars[0]->Ft() * 0.001 == doctest::Approx(48.3).epsilon(0.03)); // as in a train of two
	CHECK(train.line_power() == doctest::Approx(4000.0).epsilon(0.02));
}

TEST_CASE("ed74: the lowest TrainPmax of the train counts, and a vehicle without the key is outside it") {
	ed74_train train{3};
	REQUIRE(train.ready);
	train.cab().SetMainCtrlPos(driveMore);
	SUBCASE("the lowest") {
		train.cars[4]->inductionMotor.traction.trainMaxPower = 3000.0;
		train.run_at(60.0, 15.0);
		CHECK(train.line_power() == doctest::Approx(3000.0).epsilon(0.02));
	}
	SUBCASE("one without the key in the middle") {
		train.cars[4]->inductionMotor.traction.trainMaxPower = 0.0;
		train.run_at(60.0, 15.0);
		CHECK(train.cars[4]->Ft() * 0.001 == doctest::Approx(76.7).epsilon(0.03)); // as in a train of one
		auto const &outside{*train.cars[4]};
		CHECK(train.line_power() - outside.Itot * outside.EngineVoltage * 0.001 == doctest::Approx(4000.0).epsilon(0.02));
	}
}

TEST_CASE("ed74: a vehicle running on its genset is outside TrainPmax") {
	test::vehicle dual{definition::fiz("e6act_v2/e6acta").set("Power", "GensetPower", 520).set("Engine", "TrainPmax", 100), 0.0, "dual", 1};
	for (auto &inverter : dual->inductionMotor.inverters) {
		inverter.IsActive = true;
	}
	CHECK(dual->TrainTractionPowerLimit() < 100.0);
	REQUIRE(dual->TractionModeSwitch(physics::Vehicle::traction_mode::genset));
	CHECK(dual->TrainTractionPowerLimit() == std::numeric_limits<double>::max());
}

TEST_CASE("ed74: a train coupled into a ring is counted once") {
	ed74_train train{2};
	REQUIRE(train.ready);
	auto const open{train.cars[0]->TrainTractionPowerLimit()};
	auto &first{train.cars.front()->Couplers[VehicleEnd::front]};
	auto &last{train.cars.back()->Couplers[VehicleEnd::rear]};
	first.Connected = train.cars.back();
	first.ConnectedNr = 1;
	first.CouplingFlag = Coupling::control;
	last.Connected = train.cars.front();
	last.ConnectedNr = 0;
	last.CouplingFlag = Coupling::control;
	CHECK(train.cars[0]->TrainTractionPowerLimit() == doctest::Approx(open));
	CHECK(train.cars[4]->TrainTractionPowerLimit() == doctest::Approx(open));
	first.Connected = nullptr;
	last.Connected = nullptr;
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
