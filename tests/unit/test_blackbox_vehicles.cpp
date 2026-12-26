#include "stdafx.h"
#include "doctest.h"
#include "vehicle.h"
#include "consist.h"

#include "vehicle/blackboxcab.h"

// which vehicle of a unit the black box takes the train protection and the acceleration from: the one the cab is in, not the one with
// the motors

using test::definition;
using test::vehicle;

TEST_CASE("blackbox: the train protection is of the occupied vehicle")
{
	vehicle occupied{definition::fiz("4e_v1/4e"), 0.0, "occupied", 1};
	vehicle controlling{definition::fiz("4e_v1/4e"), 0.0, "controlling"};
	occupied->Attach(VehicleEnd::rear, VehicleEnd::rear, &controlling.physics(), test::consist::full_coupling, true, false);
	occupied->CabActivisation(true);
	// the supply comes on: the cab signalling asks for an acknowledgement, where the protection is on
	occupied->SecuritySystem.update(0.1, 0.0, true, 1);
	controlling->SecuritySystem.update(0.1, 0.0, true, 0);
	REQUIRE(occupied->SecuritySystem.is_blinking());
	REQUIRE_FALSE(controlling->SecuritySystem.is_blinking());

	blackbox::cab_sample sample;
	sample.flags = blackbox::cab_flags::in_cab;
	blackbox::take_vehicles(sample, occupied.physics(), controlling.physics());
	CHECK((sample.flags & blackbox::cab_flags::alerter_blinking) != 0);
	CHECK((sample.flags & blackbox::cab_flags::in_cab) != 0); // what the user tells is kept
	CHECK(sample.security != 0);

	// the other way round there's nothing to tell
	blackbox::cab_sample other;
	blackbox::take_vehicles(other, controlling.physics(), occupied.physics());
	CHECK((other.flags & blackbox::cab_flags::alerter_blinking) == 0);
	CHECK(other.security == 0);
}

TEST_CASE("blackbox: the acceleration is of the occupied vehicle")
{
	// one runs on and slows down, the other stands
	vehicle occupied{definition::fiz("4e_v1/4e"), 60.0, "occupied"};
	vehicle controlling{definition::fiz("4e_v1/4e"), 0.0, "controlling"};
	occupied.run(1.0);
	controlling.run(1.0);
	REQUIRE(occupied->AccS() < -0.005);
	REQUIRE(controlling->AccS() == doctest::Approx(0.0));

	blackbox::cab_sample sample;
	blackbox::take_vehicles(sample, occupied.physics(), controlling.physics());
	CHECK(sample.acceleration == doctest::Approx(occupied->AccS()));
}
