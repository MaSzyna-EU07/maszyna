#include "stdafx.h"
#include "doctest.h"
#include "consist.h"
#include "physics/vehicle.h"
#include "simulation/simulationsnapshot.h"
#include "vehicle/gensettakeover.h"

// when the AI driver of a dual-mode vehicle changes between the wire and the genset (vehicle/gensettakeover.h)

using genset_takeover::Driver;
using genset_takeover::Step;
using genset_takeover::probeTime;
using genset_takeover::takeDelay;

namespace {

genset_takeover::State const under_wire{.fitted = true, .standing = true, .runnable = true, .wire = true, .voltage = true};
genset_takeover::State const stalled{.fitted = true, .standing = true, .stalled = true, .runnable = true};
genset_takeover::State const on_genset{.fitted = true, .selected = true, .standing = true, .runnable = true, .asked = true};

Driver taken() {
	Driver driver;
	driver.Took();
	return driver;
}

} // namespace

TEST_CASE("genset takeover: a vehicle without a genset waits for the voltage as before") {
	Driver driver;
	auto state{stalled};
	state.fitted = false;
	for (auto now = 0; now < 600; ++now) {
		REQUIRE(driver.Look(state, now) == Step::none);
	}
	CHECK_FALSE(driver.HasTaken());
	CHECK_FALSE(driver.KeepsPantographsDown());
}

TEST_CASE("genset takeover: standing without the voltage it takes the genset after a while") {
	Driver driver;
	CHECK(driver.Look(under_wire, 0.0) == Step::none);
	CHECK(driver.Look(stalled, 100.0) == Step::none);
	CHECK(driver.Look(stalled, 100.0 + takeDelay - 0.1) == Step::none);
	SUBCASE("still none") {
		CHECK(driver.Look(stalled, 100.0 + takeDelay) == Step::to_genset);
		// asked again until it's done
		CHECK(driver.Look(stalled, 101.0 + takeDelay) == Step::to_genset);
		driver.Took();
		CHECK(driver.HasTaken());
		CHECK(driver.KeepsPantographsDown());
	}
	SUBCASE("the voltage came back meanwhile") {
		CHECK(driver.Look(under_wire, 100.0 + takeDelay) == Step::none);
		CHECK(driver.Look(stalled, 101.0 + takeDelay) == Step::none);
	}
	SUBCASE("no fuel") {
		auto empty{stalled};
		empty.runnable = false;
		CHECK(driver.Look(empty, 500.0) == Step::none);
	}
}

TEST_CASE("genset takeover: a genset selected by the scenery stays selected") {
	Driver driver;
	auto state{on_genset};
	state.wire = true;
	state.voltage = true;
	for (auto now = 0; now < 60; ++now) {
		REQUIRE(driver.Look(state, now) == Step::none);
	}
	CHECK_FALSE(driver.KeepsPantographsDown());
}

TEST_CASE("genset takeover: a genset selected but not started is started after the same while") {
	Driver driver;
	auto state{on_genset};
	state.asked = false;
	SUBCASE("the vehicle has another power, from the line of the train") {
		CHECK(driver.Look(state, 0.0) == Step::none);
		CHECK(driver.Look(state, 100.0) == Step::none);
	}
	SUBCASE("it waits for the voltage") {
		state.stalled = true;
		CHECK(driver.Look(state, 0.0) == Step::none);
		CHECK(driver.Look(state, takeDelay - 0.1) == Step::none);
		CHECK(driver.Look(state, takeDelay) == Step::start);
		// it stays the one of who selected it
		CHECK_FALSE(driver.HasTaken());
		state.asked = true;
		CHECK(driver.Look(state, takeDelay + 1.0) == Step::none);
	}
	SUBCASE("with no fuel it's of no use, the wire is") {
		state.runnable = false;
		state.stalled = true;
		CHECK(driver.Look(state, 100.0) == Step::none);
		state.voltage = true;
		CHECK(driver.Look(state, 101.0) == Step::to_catenary);
		state.standing = false;
		state.stalled = false;
		CHECK(driver.Look(state, 102.0) == Step::none);
	}
}

TEST_CASE("genset takeover: the genset it has taken is started again after a player has stopped it") {
	auto driver{taken()};
	auto state{on_genset};
	state.asked = false;
	CHECK(driver.Look(state, 0.0) == Step::start);
	state.standing = false;
	CHECK(driver.Look(state, 1.0) == Step::start);
	// but standing under a live wire there's no need of it
	state.standing = true;
	state.voltage = true;
	CHECK(driver.Look(state, 2.0) == Step::to_catenary);
}

TEST_CASE("genset takeover: it goes back at a stop under a live wire") {
	auto driver{taken()};
	auto state{on_genset};
	// moving under the wire: the pantographs stay down
	state.standing = false;
	state.wire = true;
	CHECK(driver.Look(state, 0.0) == Step::none);
	CHECK(driver.KeepsPantographsDown());
	// standing there: they go up, and with the voltage it changes over
	state.standing = true;
	CHECK(driver.Look(state, 10.0) == Step::none);
	CHECK_FALSE(driver.KeepsPantographsDown());
	state.voltage = true;
	CHECK(driver.Look(state, 15.0) == Step::to_catenary);
	driver.GaveBack();
	CHECK_FALSE(driver.HasTaken());
}

TEST_CASE("genset takeover: a dead wire is tried once at each stop") {
	auto driver{taken()};
	auto state{on_genset};
	state.wire = true;
	CHECK(driver.Look(state, 10.0) == Step::none);
	CHECK(driver.Look(state, 10.0 + probeTime) == Step::none);
	CHECK(driver.KeepsPantographsDown());
	CHECK(driver.Look(state, 500.0) == Step::none);
	CHECK(driver.KeepsPantographsDown());
	state.standing = false;
	CHECK(driver.Look(state, 510.0) == Step::none);
	state.standing = true;
	CHECK(driver.Look(state, 600.0) == Step::none);
	CHECK_FALSE(driver.KeepsPantographsDown());
}

TEST_CASE("genset takeover: at a stop on a section run without power the wire isn't tried") {
	auto driver{taken()};
	auto state{on_genset};
	state.wire = true;
	state.coasting = true;
	CHECK(driver.Look(state, 10.0) == Step::none);
	CHECK(driver.KeepsPantographsDown());
	// nor is the voltage the pantographs still collect on their way down taken
	state.voltage = true;
	CHECK(driver.Look(state, 11.0) == Step::none);
	SUBCASE("but a genset which can't run is of no use there either") {
		state.runnable = false;
		CHECK(driver.Look(state, 12.0) == Step::to_catenary);
	}
	SUBCASE("past the section it is") {
		state.coasting = false;
		state.voltage = false;
		CHECK(driver.Look(state, 12.0) == Step::none);
		CHECK_FALSE(driver.KeepsPantographsDown());
	}
}

TEST_CASE("genset takeover: out of fuel, or with the selector moved by somebody else, it's an electric vehicle again") {
	auto driver{taken()};
	auto state{on_genset};
	SUBCASE("out of fuel") {
		state.runnable = false;
		CHECK(driver.Look(state, 1.0) == Step::to_catenary);
	}
	SUBCASE("out of fuel on the move") {
		state.runnable = false;
		state.standing = false;
		CHECK(driver.Look(state, 1.0) == Step::none);
	}
	SUBCASE("the selector moved") {
		state.selected = false;
		CHECK(driver.Look(state, 1.0) == Step::none);
		CHECK_FALSE(driver.HasTaken());
	}
}

TEST_CASE("genset takeover: after a player had the controls it waits from the start") {
	Driver driver;
	CHECK(driver.Look(stalled, 0.0) == Step::none);
	// the player takes over, and gives the train back ten minutes later
	driver.Leave(false);
	CHECK(driver.Look(stalled, 600.0) == Step::none);
	CHECK(driver.Look(stalled, 600.0 + takeDelay) == Step::to_genset);
}

TEST_CASE("genset takeover: the genset it has taken is its own after a player too, unless they moved the selector") {
	auto driver{taken()};
	driver.SetHeatingOff(true);
	SUBCASE("left on the genset") {
		driver.Leave(true);
		CHECK(driver.HasTaken());
		CHECK(driver.HeatingOff());
		CHECK_FALSE(driver.HeatingDue());
		CHECK(driver.KeepsPantographsDown());
		auto live{on_genset};
		live.wire = true;
		live.voltage = true;
		CHECK(driver.Look(live, 0.0) == Step::to_catenary);
	}
	SUBCASE("moved to the catenary, and to the genset again") {
		driver.Leave(false);
		driver.Leave(true);
		CHECK_FALSE(driver.HasTaken());
		CHECK_FALSE(driver.HeatingOff());
		// it's for the driver to switch on when it's back
		CHECK(driver.HeatingDue());
		simulation::snapshot::record entry{"driver", "test"};
		genset_takeover::save(entry, driver);
		Driver again;
		genset_takeover::load(entry, again);
		CHECK(again.HeatingDue());
		CHECK_FALSE(again.HeatingOff());
	}
}

TEST_CASE("genset takeover: the voltage is looked for at the pantographs of the car which has them") {
	auto const locomotive{test::definition::fiz("e6act_v2/e6acta")};
	test::vehicle motorcar{test::definition{locomotive}.set("Power", "GensetPower", 370).set("Power", "CollectorsNo", 0).set("AI", "GensetTakeover", "Yes"), 0.0, "motor", 1};
	test::vehicle carrier{locomotive};
	auto &pantographs{carrier.physics()};
	CHECK_FALSE(genset_takeover::vehicle_state(motorcar.physics(), pantographs).voltage);
	pantographs.pantographCircuit.SetSupplyVoltage(3000.0);
	auto const state{genset_takeover::vehicle_state(motorcar.physics(), pantographs)};
	CHECK(state.fitted);
	CHECK(state.runnable);
	CHECK_FALSE(state.selected);
	CHECK(state.voltage);
	// the other way round there's no genset
	CHECK_FALSE(genset_takeover::vehicle_state(pantographs, motorcar.physics()).fitted);
}

TEST_CASE("genset takeover: an engine in multiple which needs the wire keeps the train off the genset") {
	using enum Coupling;
	auto const locomotive{test::definition::fiz("e6act_v2/e6acta").set("BuffCoupl", "AllowedFlag", 255)};
	auto const dual{test::definition{locomotive}.set("Power", "GensetPower", 370).set("Power", "GensetFuelCapacity", 100).set("AI", "GensetTakeover", "Yes")};
	auto const runnable = [](test::consist &Train) { return genset_takeover::vehicle_state(Train[0].physics(), Train[0].physics()).runnable; };
	auto const cable{coupler | brakeHose | control};
	SUBCASE("one without a genset") {
		test::consist train;
		train.add(dual, 1);
		train.add(locomotive, 0, cable);
		CHECK_FALSE(runnable(train));
	}
	SUBCASE("the last of three") {
		test::consist train;
		train.add(dual, 1);
		train.add(dual, 0, cable);
		train.add(locomotive, 0, cable);
		CHECK_FALSE(runnable(train));
	}
	SUBCASE("one fed by the high voltage line") {
		test::consist train;
		train.add(dual, 1);
		train.add(locomotive, 0, cable | highVoltage);
		CHECK(runnable(train));
	}
	SUBCASE("one hauled, not driven from the cab") {
		test::consist train;
		train.add(dual, 1);
		train.add(locomotive, 0, coupler | brakeHose);
		CHECK(runnable(train));
	}
	SUBCASE("one with a genset, as long as it has fuel") {
		test::consist train;
		train.add(dual, 1);
		auto &second{train.add(dual, 0, cable).physics()};
		CHECK(runnable(train));
		REQUIRE(second.GensetFuel(0.0));
		CHECK_FALSE(runnable(train));
	}
}

TEST_CASE("genset takeover: a genset is asked to start by its switch, or by the selector where it starts on its own") {
	for (auto const *start : {"Manual", "Automatic"}) {
		CAPTURE(start);
		test::vehicle locomotive{test::definition::fiz("e6act_v2/e6acta").set("Power", "GensetPower", 370).set("Cntrl", "GensetStart", start), 0.0, "test", 1};
		auto &cab{locomotive.physics()};
		CHECK_FALSE(genset_takeover::vehicle_state(cab, cab).asked);
		REQUIRE(cab.TractionModeSwitch(physics::Vehicle::traction_mode::genset));
		CHECK(genset_takeover::vehicle_state(cab, cab).asked == (cab.Genset.start_type == start_t::automatic));
		cab.GensetSwitch(true);
		CHECK(genset_takeover::vehicle_state(cab, cab).asked);
	}
}

TEST_CASE("genset takeover: the AI takes only the genset of a vehicle which says so") {
	auto const locomotive{test::definition::fiz("e6act_v2/e6acta")};
	test::vehicle genset_alone{test::definition{locomotive}.set("Power", "GensetPower", 370), 0.0, "alone", 1};
	REQUIRE(genset_alone->Genset.fitted());
	CHECK_FALSE(genset_alone->AIHintGensetTakeover());
	CHECK_FALSE(genset_takeover::vehicle_state(genset_alone.physics(), genset_alone.physics()).fitted);
	// nor is there one to take without GensetPower
	test::vehicle key_alone{test::definition{locomotive}.set("AI", "GensetTakeover", "Yes"), 0.0, "key", 1};
	CHECK_FALSE(key_alone->AIHintGensetTakeover());
	test::vehicle both{test::definition{locomotive}.set("Power", "GensetPower", 370).set("AI", "GensetTakeover", "Yes"), 0.0, "both", 1};
	CHECK(both->AIHintGensetTakeover());
}

TEST_CASE("genset takeover: the heating takes too much over half of the genset") {
	test::vehicle locomotive{test::definition::fiz("e6act_v2/e6acta").set("Power", "GensetPower", 370), 0.0, "test", 1};
	auto &cab{locomotive.physics()};
	cab.Genset.auxiliary_load = 190.0;
	CHECK_FALSE(genset_takeover::heating_takes_too_much(cab, 400.0));
	REQUIRE(cab.TractionModeSwitch(physics::Vehicle::traction_mode::genset));
	CHECK(genset_takeover::heating_takes_too_much(cab, 400.0));
	// the rest is the traction of another motor car on the line: with less heating, or none, there's nothing to switch off
	CHECK_FALSE(genset_takeover::heating_takes_too_much(cab, 80.0));
	CHECK_FALSE(genset_takeover::heating_takes_too_much(cab, 0.0));
	CHECK(genset_takeover::heating_on_genset(cab, 80.0) == 80.0);
	cab.Genset.auxiliary_load = 180.0;
	CHECK_FALSE(genset_takeover::heating_takes_too_much(cab, 400.0));
}

TEST_CASE("genset takeover: a train of heated coaches takes too much of the genset") {
	using enum Coupling;
	test::track const no_wire{0.15, 0.0, 0.0};
	auto const takes_too_much = [&no_wire](int const Coaches) {
		test::consist train;
		auto &cab{train.add(test::definition::fiz("e6act_v2/e6acta").set("Power", "GensetPower", 370).set("Power", "GensetHeating", "Yes").set("BuffCoupl", "AllowedFlag", 47), 1).physics()};
		for (int index = 0; index < Coaches; ++index) {
			auto &coach{train.add(test::definition::fiz("bdhpumn_v3/bdhpumn").set("Param", "HeatingP", 40), 0, coupler | brakeHose | highVoltage).physics()};
			coach.HeatingSwitch(true);
		}
		cab.BatterySwitch(true);
		REQUIRE(cab.TractionModeSwitch(physics::Vehicle::traction_mode::genset));
		cab.GensetSwitch(true);
		train.run(20.0, no_wire);
		REQUIRE(cab.Genset.is_active);
		CAPTURE(cab.Genset.auxiliary_load);
		// the line leaves its last car out
		CHECK(cab.Genset.auxiliary_load == doctest::Approx(40.0 * (Coaches - 1)).epsilon(0.02));
		return genset_takeover::heating_takes_too_much(cab, 40.0 * Coaches);
	};
	CHECK_FALSE(takes_too_much(5));
	CHECK(takes_too_much(6));
	CHECK(takes_too_much(10));
}

TEST_CASE("genset takeover: a snapshot keeps what the driver did by itself") {
	auto driver{taken()};
	driver.SetHeatingOff(true);
	simulation::snapshot::record entry{"driver", "test"};
	genset_takeover::save(entry, driver);
	Driver again;
	genset_takeover::load(entry, again);
	CHECK(again.HasTaken());
	CHECK(again.HeatingOff());
	// a driver who did nothing leaves nothing, and a saved game from before has nothing
	simulation::snapshot::record empty{"driver", "test"};
	genset_takeover::save(empty, Driver{});
	CHECK_FALSE(empty.has("gensettaken"));
	CHECK_FALSE(empty.has("gensetheatingdue"));
	CHECK_FALSE(empty.has("gensetheatingoff"));
	genset_takeover::load(empty, again);
	CHECK_FALSE(again.HasTaken());
	CHECK_FALSE(again.HeatingOff());
}
