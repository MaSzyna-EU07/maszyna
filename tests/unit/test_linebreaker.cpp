#include "stdafx.h"
#include "doctest.h"
#include "consist.h"
#include "drive.h"

#include "vehicle/linebreaker.h"

// the line breaker (WS) controls of the cab (eu07/maszyna#394)

using test::consist;
using test::definition;
using linebreaker::state;

namespace {

// the line breaker lever of the EP05 (main_sw), a single two-state lever, the way TTrain works it: the state
// the cab keeps of the line breaker follows the vehicle, the breaker closes while the lever is on and can close
struct lever {
	physics::Vehicle &physics;
	state breaker{state::open}; // as TTrain::m_linebreakerstate
	bool on{false};

	void press() {
		switch (linebreaker::pressed(breaker, true, on)) {
		case linebreaker::toggle::close:
			on = true;
			break;
		case linebreaker::toggle::open:
			on = false;
			if (breaker == state::closed && physics.MainSwitch(false)) {
				breaker = state::open;
			}
			break;
		default:
			break;
		}
	}
	// TTrain::Update()
	void update() {
		using enum linebreaker::state;
		if (breaker == open && physics.lineBreaker.IsClosed()) {
			breaker = closed;
		}
		if (breaker == closed && false == physics.lineBreaker.IsClosed()) {
			breaker = open;
		}
		if (on && breaker == open && physics.MainSwitchCheck()) {
			breaker = physics.MainSwitch(true) ? closed : open;
		}
	}
};

} // namespace

TEST_CASE("line breaker: a press of the toggle closes an open breaker and opens a closed one") {
	using enum linebreaker::toggle;
	for (auto const latching : {false, true}) {
		CHECK(linebreaker::pressed(state::open, latching, false) == close);
		CHECK(linebreaker::pressed(state::closed, latching, true) == open);
		CHECK(linebreaker::pressed(state::closed, latching, false) == open);
		// freshly closed, the cab finishes closing it first
		CHECK(linebreaker::pressed(state::closing, latching, true) == none);
	}
	// a lever left on over an open breaker goes off; push buttons have no position to keep
	CHECK(linebreaker::pressed(state::open, true, true) == open);
	CHECK(linebreaker::pressed(state::open, false, true) == close);
}

TEST_CASE("line breaker: the EP05's lever goes off with the converter overload relay tripped (eu07/maszyna#394)") {
	consist train;
	auto &ep05{train.add(definition::fiz("ep05_v2/ep05"), 1).physics()};
	test::track const line{0.15, 0.0, test::catenary_3kv};
	auto const driverHandle{test::driving(train)};
	REQUIRE(test::start_up(driverHandle, line));
	REQUIRE(ep05.lineBreaker.IsClosed());
	REQUIRE(ep05.converter.IsRunning());
	lever ws{ep05, state::closed, true};

	// the converter overload relay knocks the line breaker out, as the cab does it when the converter is
	// switched on together with the compressor; the lever stays on
	ep05.converter.Overload();
	ep05.MainSwitch(false, range_t::local);
	ws.update();
	REQUIRE_FALSE(ep05.lineBreaker.IsClosed());
	REQUIRE(ws.breaker == state::open);
	CHECK(ws.on);
	// with the relay tripped the breaker doesn't close
	test::drive(driverHandle, line, 5.0);
	CHECK_FALSE(ep05.MainSwitchCheck());

	// nothing holds the lever: it goes off, and on again, though the breaker stays open
	ws.press();
	CHECK_FALSE(ws.on);
	ws.press();
	CHECK(ws.on);
	ws.update();
	CHECK_FALSE(ep05.lineBreaker.IsClosed());
	ws.press();
	CHECK_FALSE(ws.on);

	// the relay reset, with the converter switched off, the lever put on closes the breaker again
	ep05.ConverterSwitch(false, range_t::local);
	test::drive(driverHandle, line, 1.0);
	CHECK(ep05.RelayReset(relay_t::primaryconverteroverload, range_t::local));
	CHECK_FALSE(ep05.converter.IsOverloaded());
	ws.update();
	CHECK_FALSE(ep05.lineBreaker.IsClosed()); // the lever is off
	ws.press();
	ws.update();
	CHECK(ep05.lineBreaker.IsClosed());
	CHECK(ws.breaker == state::closed);
	// and the next press opens it
	ws.press();
	CHECK_FALSE(ws.on);
	CHECK_FALSE(ep05.lineBreaker.IsClosed());
}
