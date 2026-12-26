// characterisation of what the sun and the moon have in common (environment/celestialbody.h): the days their orbits are reckoned
// from, the place over the horizon, the refraction, the way to the body and the light. the expected values come from the geometry of
// the sphere and from the examples published with the formulas

#include "stdafx.h"
#include "doctest.h"

#include "environment/celestialbody.h"
#include "simulation/simulationtime.h"

#include <cmath>

namespace {

// a body placed on the sky by hand
class Body : public celestial_body {
  public:
	using celestial_body::day_number;
	using celestial_body::elements;
	using celestial_body::irradiance;
	using celestial_body::place_over_horizon;
	using celestial_body::refract;
	using celestial_body::update_direction;

	// placed at the hour angle, degrees west of the south, at the time of day_number()
	void place(double const Hourangle, double const Declination) {
		auto const day{day_number()};
		place_over_horizon(day);
		elements().declin = Declination;
		elements().rascen = getSiderealTime() - Hourangle;
		place_over_horizon(day);
	}
	// the correction of the elevation by the refraction, degrees
	double refraction(double const Elevation) {
		elements().elevetr = Elevation;
		refract();
		return elements().elevref - Elevation;
	}
	glm::vec3 directionAt(double const Hourangle, double const Declination, double const Elevation) {
		elements().hrang = Hourangle;
		elements().declin = Declination;
		elements().elevref = Elevation;
		update_direction();
		return getDirection();
	}
};

// the clock of the simulation at a date for the life of the object
class Clock {
  public:
	Clock(int const Year, int const Month, int const Day, int const Hour = 0, int const Minute = 0, int const Second = 0) {
		auto &time{simulation::Time.data()};
		time.wYear = static_cast<WORD>(Year);
		time.wMonth = static_cast<WORD>(Month);
		time.wDay = static_cast<WORD>(Day);
		time.wHour = static_cast<WORD>(Hour);
		time.wMinute = static_cast<WORD>(Minute);
		time.wSecond = static_cast<WORD>(Second);
	}
	~Clock() { simulation::Time.data() = m_before; }
	Clock(Clock const &) = delete;
	Clock &operator=(Clock const &) = delete;

  private:
	SYSTEMTIME m_before{simulation::Time.data()};
};

double dayOf(int const Year, int const Month, int const Day, int const Hour = 0) {
	Clock const clock{Year, Month, Day, Hour};
	Body body;
	return body.day_number();
}

void checkDirection(glm::vec3 const &Is, glm::vec3 const &Expected) {
	CAPTURE(Is.x);
	CAPTURE(Is.y);
	CAPTURE(Is.z);
	CHECK(glm::distance(Is, Expected) < 1e-5f);
}

} // namespace

TEST_CASE("celestial body: the days are counted from the last day of 1999") {
	CHECK(dayOf(2000, 1, 1) == doctest::Approx(1.0));
	CHECK(dayOf(1990, 4, 19) == doctest::Approx(-3543.0)); // the example of the formula
	CHECK(dayOf(2000, 1, 1, 12) == doctest::Approx(1.5));
	// one after another over the ends of the months and of the year
	CHECK(dayOf(2024, 2, 29) - dayOf(2024, 2, 28) == doctest::Approx(1.0));
	CHECK(dayOf(2024, 3, 1) - dayOf(2024, 2, 29) == doctest::Approx(1.0));
	CHECK(dayOf(2023, 3, 1) - dayOf(2023, 2, 28) == doctest::Approx(1.0));
	CHECK(dayOf(2025, 1, 1) - dayOf(2024, 12, 31) == doctest::Approx(1.0));
}

TEST_CASE("celestial body: a time set goes before the clock, each part of it by itself") {
	Clock const clock{2000, 1, 1, 6, 30, 36};
	Body body;
	CHECK((body.day_number() - 1.0) * 24.0 == doctest::Approx(6.51));
	body.setTime(18, -1, -1);
	CHECK((body.day_number() - 1.0) * 24.0 == doctest::Approx(18.51));
	body.setTime(-1, 0, 0);
	CHECK((body.day_number() - 1.0) * 24.0 == doctest::Approx(6.0));
	// out of the range: the nearest time there is, and the clock for what is below none
	body.setTime(40, 90, -7);
	CHECK((body.day_number() - 1.0) * 24.0 == doctest::Approx(23.0 + 59.0 / 60.0 + 0.01));
}

TEST_CASE("celestial body: the stars turn with the place and the day") {
	Clock const clock{2000, 1, 1};
	Body body;
	body.set_observer(0.0, 52.0);
	auto const day{body.day_number()};
	body.place_over_horizon(day);
	auto const greenwich{body.getSiderealTime()};
	CHECK(greenwich == doctest::Approx(6.6645 * 15.0).epsilon(1e-3)); // of the almanac, at 0 h
	body.set_observer(19.5, 52.0);
	body.place_over_horizon(day);
	CHECK(body.getSiderealTime() - greenwich == doctest::Approx(19.5));
	body.place_over_horizon(day + 1.0);
	CHECK(body.getSiderealTime() - greenwich == doctest::Approx(19.5 + 360.0 / 365.2422).epsilon(1e-4));
}

TEST_CASE("celestial body: the place of the scenery has minutes after the point") {
	Body body;
	body.setLocation(19.30f, 52.15f);
	CHECK(body.getLatitude() == doctest::Approx(52.25).epsilon(1e-6));
	body.setLocation(-19.30f, -52.15f);
	CHECK(body.getLatitude() == doctest::Approx(-52.25).epsilon(1e-6));
	body.set_observer(19.30, 52.15);
	CHECK(body.getLatitude() == doctest::Approx(52.15));
}

TEST_CASE("celestial body: the elevation over the horizon") {
	Clock const clock{2024, 6, 21, 10};
	Body body;
	body.set_observer(19.0, 52.0);
	SUBCASE("in the south at its highest") {
		body.place(0.0, 23.4);
		CHECK(std::abs(body.elements().hrang) < 1e-9);
		CHECK(body.elements().elevetr == doctest::Approx(90.0 - 52.0 + 23.4));
		CHECK(body.elements().zenetr == doctest::Approx(52.0 - 23.4));
	}
	SUBCASE("in the north at its lowest") {
		body.place(180.0, 23.4);
		CHECK(body.elements().elevetr == doctest::Approx(52.0 + 23.4 - 90.0));
	}
	SUBCASE("six hours before and after") {
		auto const elevation{glm::degrees(std::asin(std::sin(glm::radians(23.4)) * std::sin(glm::radians(52.0))))};
		body.place(-90.0, 23.4);
		CHECK(body.elements().elevetr == doctest::Approx(elevation));
		body.place(90.0, 23.4);
		CHECK(body.elements().elevetr == doctest::Approx(elevation));
	}
	SUBCASE("the hour angle is kept within half a turn") {
		body.place(270.0, 0.0);
		CHECK(body.elements().hrang == doctest::Approx(-90.0));
		body.place(-270.0, 0.0);
		CHECK(body.elements().hrang == doctest::Approx(90.0));
	}
}

TEST_CASE("celestial body: the refraction lifts what is low") {
	Body body;
	// 15 degrees C and 1013 mb, as it starts
	auto const air{283.0 / 288.0 / 3600.0};
	CHECK(body.refraction(90.0) == 0.0);
	CHECK(body.refraction(86.0) == 0.0);
	CHECK(body.refraction(45.0) == doctest::Approx(58.030086 * air).epsilon(1e-6));
	CHECK(body.refraction(0.0) == doctest::Approx(1735.0 * air).epsilon(1e-6));
	CHECK(body.elements().zenref == doctest::Approx(90.0 - body.elements().elevref));
	CHECK(body.refraction(-5.0) == doctest::Approx(20.774 / std::tan(glm::radians(5.0)) * air).epsilon(1e-6));
	// the formulas of the parts meet within a few seconds of arc
	CHECK(std::abs(body.refraction(5.0) - body.refraction(4.9999)) < 3.0 / 3600.0);
	// less in thin and in warm air
	auto const horizon{body.refraction(0.0)};
	body.setPressure(506.5f);
	CHECK(body.refraction(0.0) == doctest::Approx(horizon * 0.5));
	body.setPressure(1013.f);
	body.setTemperature(303.f);
	CHECK(body.refraction(0.0) == doctest::Approx(horizon * 0.5));
}

TEST_CASE("celestial body: the way to it, x to the west and z to the north") {
	Body body;
	body.set_observer(19.0, 52.0);
	auto const low{std::sin(glm::radians(30.f))};
	auto const wide{std::cos(glm::radians(30.f))};
	checkDirection(body.directionAt(0.0, 0.0, 30.0), {0.f, low, -wide});
	checkDirection(body.directionAt(-90.0, 0.0, 30.0), {-wide, low, 0.f});
	checkDirection(body.directionAt(90.0, 0.0, 30.0), {wide, low, 0.f});
	checkDirection(body.directionAt(180.0, 60.0, 30.0), {0.f, low, wide});
	CHECK(body.getAngle() == doctest::Approx(30.0));
	// straight overhead or underfoot there is no side
	body.set_observer(19.0, 0.0);
	checkDirection(body.directionAt(0.0, 0.0, 90.0), {0.f, 1.f, 0.f});
	checkDirection(body.directionAt(0.0, 0.0, -90.0), {0.f, -1.f, 0.f});
}

TEST_CASE("celestial body: the light falls with the angle and is none below the horizon") {
	Body body;
	body.elements().zenref = 0.0;
	auto const overhead{body.irradiance()};
	CHECK(overhead == doctest::Approx(1367.0 * body.elements().erv));
	// the distance of the earth changes the light by up to three and a half percent
	CHECK(body.elements().erv > 0.96);
	CHECK(body.elements().erv < 1.04);
	body.elements().zenref = 60.0;
	CHECK(body.irradiance() == doctest::Approx(overhead * 0.5));
	CHECK(body.elements().etrn == doctest::Approx(overhead));
	body.elements().zenref = 91.0;
	CHECK(body.irradiance() == 0.0);
	CHECK(body.elements().etrn == 0.0);
}
