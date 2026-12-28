#include "stdafx.h"
#include "doctest.h"
#include "vehicle.h"

#include "vehicle/heatingswitch.h"

// the heating switch of a cab entered was set by whether the heating had power, so after a change of the cab with no line
// voltage it showed off with the heating switched on, and the first click on it switched the heating off with no movement seen

using test::definition;
using test::vehicle;

TEST_CASE("heating switch: a cab entered shows it as it was switched, with no voltage of the line as well") {
	vehicle car{definition::fiz("elf_v1/21we-a")};
	car->HeatingCheck(0.01);
	CHECK_FALSE(heating_switch::shown_on(car->trainHeating));

	car->HeatingSwitch(true);
	car->HeatingCheck(0.01);
	REQUIRE_FALSE(car->trainHeating.IsOn()); // no voltage, no heating
	CHECK(heating_switch::shown_on(car->trainHeating));

	car->HeatingSwitch(false);
	car->HeatingCheck(0.01);
	CHECK_FALSE(heating_switch::shown_on(car->trainHeating));
}
