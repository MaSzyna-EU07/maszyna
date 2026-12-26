#include "stdafx.h"
#include "doctest.h"
#include "vehicle.h"
#include "consist.h"

#include <array>

// the switch of the motor blowers of a cab works the blowers of the vehicles driven along with it: those switched by hand follow
// it, those which start on their own (with the converter) don't take it

using test::definition;
using test::vehicle;

TEST_CASE("motor blowers: the ones switched by hand follow the switch of the vehicle driven from")
{
	for (auto const *path : {"su45_v2/301d", "su46_v2/303d"})
	{
		CAPTURE(path);
		vehicle driven{definition::fiz(path), 0.0, "driven", 1};
		vehicle next{definition::fiz(path), 0.0, "next"};
		driven->Attach(VehicleEnd::rear, VehicleEnd::front, &next.physics(), test::consist::full_coupling, true, false);
		driven->CabActivisation(true);
		REQUIRE(driven->CabActive == 1);
		for (auto const side : std::array{VehicleEnd::front, VehicleEnd::rear})
		{
			REQUIRE(next->MotorBlowers[side].start_type == start_t::manual);
			REQUIRE_FALSE(next->MotorBlowers[side].is_enabled);
			driven->MotorBlowersSwitch(true, side, range_t::consist);
			CHECK(driven->MotorBlowers[side].is_enabled);
			CHECK(next->MotorBlowers[side].is_enabled);
			driven->MotorBlowersSwitch(false, side, range_t::consist);
			CHECK_FALSE(next->MotorBlowers[side].is_enabled);

			REQUIRE_FALSE(next->MotorBlowers[side].is_disabled);
			driven->MotorBlowersSwitchOff(true, side, range_t::consist);
			CHECK(next->MotorBlowers[side].is_disabled);
			driven->MotorBlowersSwitchOff(false, side, range_t::consist);
			CHECK_FALSE(next->MotorBlowers[side].is_disabled);
		}
	}
}

TEST_CASE("motor blowers: the ones starting on their own don't take the command")
{
	vehicle car{definition::fiz("elf_v1/21we-a")};
	for (auto const &[command, side] : {std::pair{VehicleCommand::motorBlowersFrontSwitch, VehicleEnd::front}, std::pair{VehicleCommand::motorBlowersRearSwitch, VehicleEnd::rear}})
	{
		REQUIRE(car->MotorBlowers[side].start_type == start_t::converter);
		auto const enabled{car->MotorBlowers[side].is_enabled};
		car->RunCommand(command, enabled ? 0 : 1, 1);
		CHECK(car->MotorBlowers[side].is_enabled == enabled);
	}
}
