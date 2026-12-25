#include "stdafx.h"
#include "doctest.h"

#include "vehicle/timebrakevalve.h"

// an independent brake valve worked by time (LocBrakeHandle=Knorr): the AI asks for a pressure and moves the handle to
// fill, lap or release towards it. worked like a valve that sets the pressure, an ET21 shunting released its brake until
// the handle got past the middle, braked 4.5-6 s after it was to, and passed a signal at stop

using time_brake_valve::fillPosition;
using time_brake_valve::HandlePosition;
using time_brake_valve::HandOverPosition;
using time_brake_valve::lapPosition;
using time_brake_valve::releasePosition;
using time_brake_valve::TakeOverPosition;

TEST_CASE("an independent brake valve worked by time fills towards a higher pressure") {

	// the full brake asked for at once, the cylinder empty: the handle goes to fill, not through release first
	CHECK(HandlePosition(5.0, 0.0, 0.0, 0.4) == doctest::Approx(fillPosition));
	CHECK(HandlePosition(2.0, 1.9, 1.9, 0.4) == doctest::Approx(fillPosition));
}

TEST_CASE("an independent brake valve worked by time laps at the pressure asked for") {

	CHECK(HandlePosition(2.0, 2.0, 2.0, 0.4) == doctest::Approx(lapPosition));
	CHECK(HandlePosition(2.0, 2.04, 2.04, 0.4) == doctest::Approx(lapPosition));
	CHECK(HandlePosition(2.0, 1.96, 1.96, 0.4) == doctest::Approx(lapPosition));
	// lap is just above the middle: at the middle the valve lets the cylinder down
	CHECK(lapPosition > 0.5);
	CHECK(lapPosition < 0.51);
}

TEST_CASE("an independent brake valve worked by time stays at release with no braking asked for") {

	CHECK(HandlePosition(0.0, 0.0, 0.0, 0.4) == doctest::Approx(releasePosition));
	CHECK(HandlePosition(0.03, 0.0, 0.0, 0.4) == doctest::Approx(releasePosition));
}

TEST_CASE("an independent brake valve worked by time releases when no braking is asked for") {

	CHECK(HandlePosition(0.0, 4.0, 4.0, 0.4) == doctest::Approx(releasePosition));
	// a little less braking asked for: it keeps what there is
	CHECK(HandlePosition(2.0, 2.3, 2.3, 0.4) == doctest::Approx(lapPosition));
}

TEST_CASE("an independent brake valve worked by time lets down a cylinder with over a step too much") {

	CHECK(HandlePosition(2.0, 3.0, 3.0, 0.4) == doctest::Approx(releasePosition));
	// it stops at lap, well above where it would fill again
	CHECK(HandlePosition(2.0, 2.35, 2.35, 0.4) == doctest::Approx(lapPosition));
	// the cylinder still filling: the valve would go down to what it has, and would have to fill again
	CHECK(HandlePosition(2.0, 3.0, 0.1, 0.4) == doctest::Approx(lapPosition));
	// the pressure in the cylinder is that of the train brake, not of this valve
	CHECK(HandlePosition(2.0, 2.0, 3.8, 0.4) == doctest::Approx(lapPosition));
}

TEST_CASE("an independent brake valve worked by time handed over keeps its pressure") {

	// the AI held the vehicle with 1.5 bar, asking for a position in the release half of the handle: put back, that
	// position would let the cylinder down
	CHECK(HandOverPosition(1.5, 1.5) == doctest::Approx(lapPosition));
	CHECK(HandOverPosition(1.5, 0.0) == doctest::Approx(releasePosition));
	// no brake asked for, as after taking over from a player whose handle was at release: the pressure left in the
	// cylinder by an applied train brake goes with it, as on release, rather than held at lap
	CHECK(HandOverPosition(0.0, 2.0) == doctest::Approx(releasePosition));
}

TEST_CASE("an independent brake valve worked by time is asked for the pressure it holds when the AI takes over") {

	// a handle a player left in the release half asked for no brake, whatever its position: not 30 % of the maximum
	CHECK(TakeOverPosition(0.3, 0.0, 3.8) == doctest::Approx(releasePosition));
	CHECK(TakeOverPosition(0.5, 0.4, 3.8) == doctest::Approx(releasePosition));
	// at lap, as the AI leaves it handing over: the pressure it holds, not about half the maximum
	CHECK(TakeOverPosition(lapPosition, 1.9, 3.8) == doctest::Approx(0.5));
	CHECK(TakeOverPosition(lapPosition, 0.38, 3.8) == doctest::Approx(0.1));
	CHECK(TakeOverPosition(fillPosition, 4.0, 3.8) == doctest::Approx(fillPosition));
}
