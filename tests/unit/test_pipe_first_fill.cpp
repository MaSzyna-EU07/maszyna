#include "stdafx.h"
#include "doctest.h"

#include "consist.h"
#include "dieselelectric.h"

#include "physics/components/braking.h"
#include "simulation/simulationsnapshot.h"
#include "simulation/simulationsnapshotmover.h"
#include "vehicle/handover.h"

#include <string>

// the first filling of the brake pipe since the low voltage came on, held off until the button is pressed
// (FirstPipeFillByButton), in a unit with the lock of the pipe (LPOn, LPOff) its handle undoes (HandlePipeUnlockPos)

using test::definition;
using test::vehicle;

namespace {

// two cars with a cab, the pipe empty, as a unit standing cold, its low voltage on
struct cold_unit {
	explicit cold_unit(bool const Key) {
		for (auto const *name : {"impuls_v1/31we-a_pr", "impuls_v1/31we-d_pr"}) {
			auto car{definition::fiz(name).set("Brake", "HandlePipeUnlockPos", 2).remove("Security")}; // nobody minds the vigilance device
			if (Key) {
				car.set("Brake", "FirstPipeFillByButton", "Yes");
			}
			unit.add(car, 0);
		}
		for (std::size_t index = 0; index < unit.size(); ++index) {
			unit[index]->brakePipe.reservoir->CreatePress(0.0);
			unit[index]->brakes.SetIndependentPosition(0.0); // its end vents the pipe (EIMCtrlEmergency)
			unit[index].hold_main_reservoir(9.0);
		}
		battery(true);
		unit.run(1.0);
		man(0);
		handle(bh_EB);
		unit.run(5.0);
		REQUIRE(unit[0]->lowVoltage.Is24vAvailable());
		REQUIRE(unit[0]->brakes.pipeLock.locked);
	}
	// the driver in the cab of the car
	void man(std::size_t const Index) {
		handle(bh_NP); // as ChangeCab() leaves it: at the emergency position it would go on venting the pipe
		cab().CabDeactivisation(true);
		cab().SetCabOccupied(0);
		lead = Index;
		cab().SetCabOccupied(Index == 0 ? 1 : -1);
		cab().CabActivisation(true);
	}
	void battery(bool const State) {
		for (std::size_t index = 0; index < unit.size(); ++index) {
			unit[index]->lowVoltage.SwitchBattery(State);
		}
	}
	physics::Vehicle &cab() { return unit[lead].physics(); }
	void handle(int const Function) { cab().BrakeLevelSet(cab().brakes.driverValve->GetPos(Function)); }
	// the pressure after the handle has been in the running position for the time
	double release(double const Seconds) {
		handle(bh_RP);
		unit.run(Seconds);
		return cab().brakePipe.Pressure();
	}
	void emergency() {
		handle(bh_EB);
		unit.run(30.0);
		REQUIRE(cab().brakePipe.Pressure() < 2.0);
	}
	test::consist unit;
	std::size_t lead{0};
};

} // namespace

TEST_CASE("first fill of the brake pipe: it takes the button held until the pipe has its pressure, then the handle does") {
	cold_unit cold{true};
	CHECK(cold.release(60.0) < 0.5);
	// let go too soon, the pipe stays locked
	cold.cab().UniversalBrakeButton(0, 1);
	for (auto count{0}; count < 600 && cold.cab().brakePipe.Pressure() < 3.0; ++count) {
		cold.unit.run(0.1);
	}
	REQUIRE(cold.cab().brakePipe.Pressure() >= 3.0);
	cold.cab().UniversalBrakeButton(0, 0);
	CHECK(cold.release(60.0) < 4.0);
	CHECK(cold.cab().brakes.pipeLock.locked);
	cold.cab().UniversalBrakeButton(0, 1);
	CHECK(cold.release(60.0) > 4.8);
	cold.cab().UniversalBrakeButton(0, 0);
	// after an emergency braking the handle is enough, in the other cab too
	cold.emergency();
	CHECK(cold.release(60.0) > 4.8);
	cold.emergency();
	cold.man(1);
	CHECK(cold.release(60.0) > 4.8);
	// the low voltage off: the next filling is a first one again
	cold.emergency();
	cold.battery(false);
	cold.unit.run(5.0);
	cold.battery(true);
	CHECK(cold.release(60.0) < 2.0);
	cold.cab().UniversalBrakeButton(0, 1);
	CHECK(cold.release(60.0) > 4.8);
}

TEST_CASE("first fill of the brake pipe: without the key the handle fills it from the start") {
	cold_unit cold{false};
	CHECK(cold.release(60.0) > 4.8);
}

TEST_CASE("first fill of the brake pipe: air left in the pipe as the low voltage comes on counts as a filling") {
	cold_unit cold{true};
	cold.battery(false);
	for (std::size_t index = 0; index < cold.unit.size(); ++index) {
		cold.unit[index].hold_brake_pipe(5.0);
	}
	cold.unit.run(1.0);
	CHECK_FALSE(cold.cab().brakes.pipeLock.filled);
	cold.battery(true);
	cold.unit.run(1.0);
	CHECK(cold.cab().brakes.pipeLock.filled);
}

TEST_CASE("first fill of the brake pipe: some air left in the pipe, between LPOn and LPOff, doesn't do without the button") {
	for (auto const key : {true, false}) {
		CAPTURE(key);
		cold_unit cold{key};
		cold.cab().UniversalBrakeButton(0, 1);
		REQUIRE(cold.release(60.0) > 4.8);
		cold.cab().UniversalBrakeButton(0, 0);
		cold.handle(bh_FB);
		cold.unit.run(30.0);
		cold.battery(false);
		cold.unit.run(5.0);
		REQUIRE_FALSE(cold.cab().lowVoltage.Is24vAvailable());
		cold.battery(true);
		cold.unit.run(1.0);
		REQUIRE(cold.cab().brakePipe.Pressure() > 2.8);
		REQUIRE(cold.cab().brakePipe.Pressure() < 4.3);
		CHECK(cold.cab().brakes.pipeLock.locked == key);
		auto const pressure{cold.release(60.0)};
		CHECK((pressure < 4.0) == key);
		cold.cab().UniversalBrakeButton(0, 1);
		CHECK(cold.release(60.0) > 4.8);
	}
}

TEST_CASE("first fill of the brake pipe: the key is ignored without the button or an LPOff the pipe gets to, and the log says so") {
	struct setting {
		char const *key;
		double value;
		bool taken;
	};
	for (auto const &[key, value, taken] : {setting{"LPOff", 4.3, true}, setting{"LPOff", 4.9, true}, setting{"LPOff", 5.0, false}, setting{"LPOff", 43.0, false},
	                                        setting{"LPOff", 0.0, false}, setting{"LPOff", -1.0, false}, setting{"UBB1", 0.0, false}}) {
		CAPTURE(key);
		CAPTURE(value);
		test::log_capture const log;
		vehicle loco{definition::fiz("impuls_v1/31we-a_pr").set("Brake", "FirstPipeFillByButton", "Yes").set("Brake", "HiPP", 5).set("Brake", key, value)};
		CHECK(test::Logged(log, "FirstPipeFillByButton ignored in") != taken);
		CHECK(loco->brakes.pipeLock.firstFillByButton == taken);
	}
}

TEST_CASE("first fill of the brake pipe: a battery switched off changes nothing while the other car feeds the 24 V circuit") {
	cold_unit cold{true};
	cold.cab().UniversalBrakeButton(0, 1);
	REQUIRE(cold.release(60.0) > 4.8);
	cold.cab().UniversalBrakeButton(0, 0);
	cold.emergency();
	cold.cab().lowVoltage.SwitchBattery(false);
	cold.unit.run(5.0);
	REQUIRE(cold.cab().lowVoltage.Is24vAvailable());
	CHECK(cold.release(60.0) > 4.8);
}

TEST_CASE("first fill of the brake pipe: it is remembered as long as there is either voltage the button works with") {
	vehicle car{definition::fiz("impuls_v1/31we-a_pr").set("Brake", "FirstPipeFillByButton", "Yes")};
	auto const &lock{car->brakes.pipeLock};
	auto const after = [&](bool const Has24v, bool const Has110v, double const Pressure) {
		car->lowVoltage.Set24vAvailableForTest(Has24v);
		car->lowVoltage.Set110vAvailableForTest(Has110v);
		car->brakePipe.SetPressure(Pressure);
		car->MainValveSupply();
		return lock.filled;
	};
	CHECK(after(false, true, 5.0));
	CHECK(after(false, true, 0.0)); // an emergency braking
	CHECK(after(true, false, 0.0));
	CHECK_FALSE(after(false, false, 0.0));
	CHECK_FALSE(after(true, true, 0.0));
	CHECK(lock.locked);
}

TEST_CASE("first fill of the brake pipe: the button held by the AI as a person takes over doesn't go on filling") {
	cold_unit cold{true};
	cold.cab().UniversalBrakeButton(0, 1);
	handover::release_ai_controls(cold.cab(), cold.cab());
	CHECK(cold.release(60.0) < 2.0);
}

TEST_CASE("first fill of the brake pipe: the button works as long as it's pressed and there is the low voltage") {
	vehicle car{definition::fiz("impuls_v1/31we-a_pr").set("Brake", "FirstPipeFillByButton", "Yes")};
	auto const unlocks = [&](bool const Power24v, bool const Power110v) {
		car->lowVoltage.Set24vAvailableForTest(Power24v);
		car->lowVoltage.Set110vAvailableForTest(Power110v);
		car->MainValveSupply();
		return car->brakes.pipeLock.unlockPressed;
	};
	REQUIRE_FALSE(unlocks(false, false));
	car->UniversalBrakeButton(0, 1); // pressed before the voltage comes on
	CHECK_FALSE(unlocks(false, false));
	CHECK(unlocks(true, false));
	CHECK_FALSE(unlocks(false, false)); // held as the voltage goes off
	CHECK(unlocks(false, true));
	CHECK(unlocks(true, true));
	car->UniversalBrakeButton(0, 0);
	CHECK_FALSE(unlocks(true, true));
	// a snapshot written before, with the button held: nobody holds it after the loading
	simulation::snapshot::record entry{"vehicle", car->Name};
	entry.set("unlockpipe", true).set("power24v", true);
	simulation::snapshot::apply_mover(car.physics(), entry);
	CHECK_FALSE(unlocks(true, true));
}

TEST_CASE("first fill of the brake pipe: a snapshot of the simulation keeps it") {
	vehicle first{definition::fiz("impuls_v1/31we-a_pr")};
	first->brakes.pipeLock.filled = true;
	simulation::snapshot::record entry{"vehicle", first->Name};
	simulation::snapshot::capture_mover(entry, first.physics());

	vehicle second{definition::fiz("impuls_v1/31we-a_pr")};
	REQUIRE_FALSE(second->brakes.pipeLock.filled);
	simulation::snapshot::apply_mover(second.physics(), entry);
	CHECK(second->brakes.pipeLock.filled);
}

TEST_CASE("first fill of the brake pipe: a snapshot from before it was kept counts a pipe not locked as filled") {
	struct entry_case {
		bool locked;
		bool power;
		bool filled;
	};
	for (auto const &[locked, power, filled] : {entry_case{false, true, true}, entry_case{true, true, false}, entry_case{false, false, false}}) {
		CAPTURE(locked);
		CAPTURE(power);
		vehicle car{definition::fiz("impuls_v1/31we-a_pr").set("Brake", "FirstPipeFillByButton", "Yes")};
		simulation::snapshot::record entry{"vehicle", car->Name};
		entry.set("lockpipe", locked).set("power24v", power);
		simulation::snapshot::apply_mover(car.physics(), entry);
		CHECK(car->brakes.pipeLock.filled == filled);
		// with the air a service braking leaves, between LPOn and LPOff, the pipe stays as it was saved
		car->brakes.pipeLock.Update(3.5, power);
		CHECK(car->brakes.pipeLock.locked == !filled);
	}
	// an entry which has it is taken as it is
	vehicle car{definition::fiz("impuls_v1/31we-a_pr").set("Brake", "FirstPipeFillByButton", "Yes")};
	simulation::snapshot::record entry{"vehicle", car->Name};
	entry.set("lockpipe", false).set("power24v", true).set("pipefilled", false);
	simulation::snapshot::apply_mover(car.physics(), entry);
	CHECK_FALSE(car->brakes.pipeLock.filled);
}
