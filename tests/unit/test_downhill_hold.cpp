#include "stdafx.h"
#include "doctest.h"

#include "vehicle/downhillhold.h"

// downhill, the AI holds its speed below the limit from the speed it forecasts the train to have once the brake has
// responded. the numbers are those of a 45WE on 9 per mille, 75 km/h below an 80 km/h limit: the gradient pulls it
// with 0.088 m/s2, the power on the first notch speeds it up by 0.3 m/s2, the brake on slows it down by 0.13 m/s2,
// and the brake takes 7.5 s to respond, of which an electro-pneumatic brake needs 2 s to act again (the AI holds it
// 1 km/h below the limit, at 79 km/h)

using downhill_hold::ForecastSpeed;
using downhill_hold::HandOffTime;
using downhill_hold::LastingAcceleration;
using downhill_hold::LastingTime;
using downhill_hold::RemainingDelay;

namespace {

double const gravity{0.088}; // [m/s2]
double const velocity{75.0}; // [km/h]
double const horizon{7.5}; // [s]
double const holdSpeed{79.0}; // [km/h]

} // namespace

TEST_CASE("downhill, the power is no part of the acceleration that lasts") {

	double const underPower{0.3};
	CHECK(LastingAcceleration(underPower, gravity) == doctest::Approx(gravity));
}

TEST_CASE("downhill, the braking lasts until the brake acts again") {

	double const braked{-0.13};
	CHECK(LastingAcceleration(braked, gravity) == doctest::Approx(braked));
}

TEST_CASE("downhill, a coasting train keeps what it has") {

	// the resistance takes part of the pull of the gradient
	double const coasting{0.05};
	CHECK(LastingAcceleration(coasting, gravity) == doctest::Approx(coasting));
}

TEST_CASE("downhill, an electro-pneumatic brake acts again within 2 s") {

	// a pneumatic brake takes the whole horizon to change what it does
	CHECK(LastingTime(horizon, false) == doctest::Approx(horizon));
	// an electro-pneumatic or electric brake acts again within 2 s: on 20 per mille, the gradient counted over the
	// whole 7.5 s put the forecast 5.3 km/h above the speed, and an EN57 held 3 km/h lower than it was to
	CHECK(LastingTime(horizon, true) == doctest::Approx(2.0));
	CHECK(LastingTime(1.0, true) == doctest::Approx(1.0));
}

TEST_CASE("downhill, a train under power below the limit isn't forecast above the hold speed") {

	// counted in over the whole horizon, the power put the forecast at 83.1 km/h, and the AI braked; with the brake
	// on, at 71.5 km/h, and it took the power again, every half second
	double const underPower{0.3};
	double const braked{-0.13};
	CHECK(ForecastSpeed(velocity, underPower, underPower, horizon, horizon, 0.0) > holdSpeed);
	CHECK(ForecastSpeed(velocity, braked, braked, horizon, horizon, 0.0) < velocity - 3.0);

	// without the power, and for the 2 s an electro-pneumatic brake takes to act again, both are close below the
	// speed, and below the hold speed
	auto const lasting{LastingTime(horizon, true)};
	double const powered{ForecastSpeed(velocity, underPower, LastingAcceleration(underPower, gravity), lasting, horizon, 0.0)};
	double const released{ForecastSpeed(velocity, braked, LastingAcceleration(braked, gravity), lasting, horizon, 0.0)};
	CHECK(powered == doctest::Approx(75.6336));
	CHECK(released == doctest::Approx(74.064));
	CHECK(powered < holdSpeed);
	CHECK(powered - released < 2.0);
}

TEST_CASE("downhill, a controller that runs the power down adds the delay and half the run down") {

	// an Elf (EIMCtrlType 2): 1 s before the controller acts, then 0.2 of full power a second. from 0.6 of full power
	// the run down takes 3 s, in which the power falls evenly to none: as much as 1.5 s at the present power
	double const delay{1.0};
	double const rate{0.2};
	CHECK(HandOffTime(0.6, rate, delay) == doctest::Approx(2.5));
	CHECK(HandOffTime(0.0, rate, delay) == doctest::Approx(0.0));
	CHECK(HandOffTime(-0.3, rate, delay) == doctest::Approx(0.0));
}

TEST_CASE("downhill, a controller with no rate to run the power down keeps it") {

	// SCDelay missing from the data: the controller at its hold position never moves eimic, so the power lasts the
	// whole forecast
	double const power{0.6};
	CHECK(HandOffTime(power, 0.0, 1.0) > 1000.0);
	CHECK(ForecastSpeed(velocity, 0.3, gravity, 2.0, horizon, HandOffTime(power, 0.0, 1.0))
	      == doctest::Approx(ForecastSpeed(velocity, 0.3, gravity, 2.0, horizon, horizon)));
}

TEST_CASE("downhill, only what is left of the delay of the controller counts") {

	// still at a power position, the delay starts once the controller is moved
	CHECK(RemainingDelay(1.0, 5.0, false) == doctest::Approx(1.0));
	// moved to the hold position 0.4 s ago, 0.6 s of it is left; once it is over, none
	CHECK(RemainingDelay(1.0, 0.4, true) == doctest::Approx(0.6));
	CHECK(RemainingDelay(1.0, 3.0, true) == doctest::Approx(0.0));
	// the power running down after the delay counts only for half its run down
	CHECK(HandOffTime(0.4, 0.2, RemainingDelay(1.0, 3.0, true)) == doctest::Approx(1.0));
}

TEST_CASE("downhill, a stepped controller runs the power down at once at a steady pace") {

	// a TRAXX (EIMCtrlType 1): set to T- the power runs down at 0.14 of full power a second, with no delay; from 0.7 of
	// full power it takes 5 s, as much as 2.5 s at the present power. a TRAXX with coaches under power on 4 per mille
	// gained 2.4 km/h in the 5.3 s its power took, and went past an 80 km/h limit
	CHECK(HandOffTime(0.7, 0.14, 0.0) == doctest::Approx(2.5));
	CHECK(HandOffTime(0.0, 0.14, 0.0) == doctest::Approx(0.0));
}

TEST_CASE("downhill, the power is forecast for as long as it takes to come off") {

	// the Elf on full power, 0.9 m/s2, at 72 km/h: the gradient alone puts it below the hold speed, but its power
	// takes 4 s to come off and takes it past the limit meanwhile
	double const fullPower{0.9};
	double const at{72.0};
	auto const lasting{LastingAcceleration(fullPower, gravity)};
	auto const lastingTime{LastingTime(horizon, true)};
	CHECK(ForecastSpeed(at, fullPower, lasting, lastingTime, horizon, 0.0) < holdSpeed);
	CHECK(ForecastSpeed(at, fullPower, lasting, lastingTime, horizon, 4.0)
	      == doctest::Approx(at + 3.6 * (lastingTime * gravity + 4.0 * (fullPower - gravity))));
	CHECK(ForecastSpeed(at, fullPower, lasting, lastingTime, horizon, 4.0) > 80.0);
	// the power counts for 4 s even though the gradient counts for 2: the power isn't cut by the shorter time
	CHECK(ForecastSpeed(at, fullPower, lasting, lastingTime, horizon, 4.0)
	      > ForecastSpeed(at, fullPower, lasting, lastingTime, horizon, lastingTime));
	// never for longer than the brake takes to respond
	CHECK(ForecastSpeed(at, fullPower, lasting, 2.0, 2.0, 4.0) == doctest::Approx(at + 3.6 * 2.0 * fullPower));
	// braking, there is no power to take off, however long it would take
	CHECK(ForecastSpeed(at, -0.13, -0.13, lastingTime, horizon, 4.0)
	      == doctest::Approx(ForecastSpeed(at, -0.13, -0.13, lastingTime, horizon, 0.0)));
}
