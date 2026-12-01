#include "stdafx.h"
#include "doctest.h"

#include "vehicle/downhillhold.h"

// downhill, the AI holds its speed below the limit from the speed it forecasts the train to have once the brake has
// responded. the numbers are those of a 45WE on 9 per mille, 75 km/h below an 80 km/h limit: the gradient pulls it
// with 0.088 m/s2, the power on the first notch speeds it up by 0.3 m/s2, and the electro-pneumatic brake takes
// 7.5 s of the forecast (the AI holds it 1 km/h below the limit, at 79 km/h)

using downhill_hold::ForecastSpeed;
using downhill_hold::HandOffTime;
using downhill_hold::LastingAcceleration;

namespace {

double const gravity{0.088}; // [m/s2]
double const velocity{75.0}; // [km/h]
double const horizon{7.5}; // [s]
double const holdSpeed{79.0}; // [km/h]

} // namespace

TEST_CASE("downhill, the power is no part of the acceleration that lasts") {

	double const underPower{0.3};

	SUBCASE("with an electro-pneumatic brake") {
		CHECK(LastingAcceleration(underPower, gravity, false) == doctest::Approx(gravity));
	}
	SUBCASE("with a pneumatic brake") {
		CHECK(LastingAcceleration(underPower, gravity, true) == doctest::Approx(gravity));
	}
}

TEST_CASE("downhill, the braking lasts with a pneumatic brake only") {

	double const braked{-0.13};

	SUBCASE("an electro-pneumatic brake lets go at once") {
		CHECK(LastingAcceleration(braked, gravity, false) == doctest::Approx(gravity));
	}
	SUBCASE("a pneumatic brake takes long to release") {
		CHECK(LastingAcceleration(braked, gravity, true) == doctest::Approx(braked));
	}
}

TEST_CASE("downhill, a coasting train keeps what it has") {

	// the resistance takes part of the pull of the gradient
	double const coasting{0.05};

	CHECK(LastingAcceleration(coasting, gravity, true) == doctest::Approx(coasting));
}

TEST_CASE("downhill, a train under power below the limit isn't forecast above the hold speed") {

	// counted in, the power put the forecast at 83.1 km/h, and the AI braked; with the brake on, at 71.5 km/h, and
	// it took the power again, every half second
	double const underPower{0.3};
	double const braked{-0.13};
	CHECK(ForecastSpeed(velocity, underPower, underPower, horizon, 0.0) > holdSpeed);
	CHECK(ForecastSpeed(velocity, braked, braked, horizon, 0.0) < velocity - 3.0);

	double const powered{ForecastSpeed(velocity, underPower, LastingAcceleration(underPower, gravity, false), horizon, 0.0)};
	double const released{ForecastSpeed(velocity, braked, LastingAcceleration(braked, gravity, false), horizon, 0.0)};
	CHECK(powered == doctest::Approx(77.376));
	CHECK(powered < holdSpeed);
	CHECK(released == doctest::Approx(powered));
}

TEST_CASE("downhill, a controller that runs the power down takes the delay and the run down to take it off") {

	// an Elf (EIMCtrlType 2): 1 s before the controller acts, then 0.2 of full power a second
	double const delay{1.0};
	double const rate{0.2};
	CHECK(HandOffTime(0.6, rate, delay) == doctest::Approx(4.0));
	CHECK(HandOffTime(0.0, rate, delay) == doctest::Approx(0.0));
	CHECK(HandOffTime(-0.3, rate, delay) == doctest::Approx(0.0));
	CHECK(HandOffTime(0.6, 0.0, delay) == doctest::Approx(delay));
}

TEST_CASE("downhill, a stepped controller runs the power down at once at a steady pace") {

	// a TRAXX (EIMCtrlType 1): set to T- the power runs down at 0.14 of full power a second, with no delay; at 0.7 of
	// full power it takes 5 s, in which a train under power on 3 to 4 per mille gained 2.4 km/h and went past an
	// 80 km/h limit
	CHECK(HandOffTime(0.7, 0.14, 0.0) == doctest::Approx(5.0));
	CHECK(HandOffTime(0.0, 0.14, 0.0) == doctest::Approx(0.0));
}

TEST_CASE("downhill, the power is forecast for as long as it takes to come off") {

	// the Elf on full power, 0.9 m/s2, at 72 km/h: the gradient alone puts it below the hold speed, but its power
	// takes 4 s to come off and takes it past the limit meanwhile
	double const fullPower{0.9};
	double const at{72.0};
	auto const lasting{LastingAcceleration(fullPower, gravity, false)};
	CHECK(ForecastSpeed(at, fullPower, lasting, horizon, 0.0) < holdSpeed);
	CHECK(ForecastSpeed(at, fullPower, lasting, horizon, 4.0) == doctest::Approx(at + 3.6 * (horizon * gravity + 4.0 * (fullPower - gravity))));
	CHECK(ForecastSpeed(at, fullPower, lasting, horizon, 4.0) > 80.0);
	// never for longer than the forecast itself
	CHECK(ForecastSpeed(at, fullPower, lasting, 2.0, 4.0) == doctest::Approx(at + 3.6 * 2.0 * fullPower));
	// the braking of an electro-pneumatic brake doesn't count, however long the power would take
	CHECK(ForecastSpeed(at, -0.13, gravity, horizon, 4.0) == doctest::Approx(ForecastSpeed(at, gravity, gravity, horizon, 0.0)));
}
