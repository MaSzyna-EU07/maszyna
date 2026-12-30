#include "stdafx.h"
#include "doctest.h"

#include "simulation/yearday.h"

// the date the clock of the scenario takes for a day of the year (movelight of eu07.ini, the day set in the time panel)

namespace {

void check_date(int const Yearday, bool const Leap, int const Day, int const Month) {
	CAPTURE(Yearday);
	CAPTURE(Leap);
	auto const date{calendar::date_of_day(Yearday, Leap)};
	CHECK(date.day == Day);
	CHECK(date.month == Month);
}

} // namespace

TEST_CASE("day of the year: the last day of a month belongs to that month") {
	check_date(1, false, 1, 1);
	check_date(31, false, 31, 1);
	check_date(32, false, 1, 2);
	check_date(59, false, 28, 2);
	check_date(60, false, 1, 3);
	check_date(60, true, 29, 2);
	check_date(61, true, 1, 3);
	check_date(334, false, 30, 11);
	check_date(365, false, 31, 12);
	check_date(365, true, 30, 12);
	check_date(366, true, 31, 12);
}

TEST_CASE("day of the year: one the year doesn't have gives the nearest it has") {
	check_date(0, false, 1, 1);
	check_date(-5, true, 1, 1);
	check_date(366, false, 31, 12);
	check_date(100000, true, 31, 12);
}

TEST_CASE("day of the year: the day of a date is the one the date is made of") {
	for (bool const leap : {false, true}) {
		for (int yearday{1}; yearday <= (leap ? 366 : 365); ++yearday) {
			CAPTURE(yearday);
			CHECK(calendar::day_of_date(calendar::date_of_day(yearday, leap), leap) == yearday);
		}
	}
	CHECK(calendar::leap_year(2024));
	CHECK(calendar::leap_year(2000));
	CHECK_FALSE(calendar::leap_year(2026));
	CHECK_FALSE(calendar::leap_year(1900));
}
