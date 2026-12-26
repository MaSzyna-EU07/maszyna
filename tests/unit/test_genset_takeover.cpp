#include "stdafx.h"
#include "doctest.h"
#include "vehicle/gensettakeover.h"

// when the AI driver of a dual-mode vehicle changes between the wire and the genset (vehicle/gensettakeover.h)

using genset_takeover::Driver;
using genset_takeover::Step;
using genset_takeover::probeTime;
using genset_takeover::takeDelay;

namespace {

genset_takeover::State const under_wire{.fitted = true, .standing = true, .runnable = true, .wire = true, .voltage = true};
genset_takeover::State const stalled{.fitted = true, .standing = true, .stalled = true, .runnable = true};
genset_takeover::State const on_genset{.fitted = true, .selected = true, .standing = true, .runnable = true};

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
	for (auto now = 0.0; now < 600.0; now += 1.0) {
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
	for (auto now = 0.0; now < 60.0; now += 1.0) {
		REQUIRE(driver.Look(state, now) == Step::none);
	}
	CHECK_FALSE(driver.KeepsPantographsDown());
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
