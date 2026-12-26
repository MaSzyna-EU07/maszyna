#include "stdafx.h"
#include "doctest.h"
#include "consist.h"
#include "drive.h"

// the pressure switch of the pantographs of an electric multiple unit locks its heating with the converter, until the air of the
// pantographs is back (eu07/maszyna#620). the switch of the heating stays as the driver left it

using test::definition;

namespace {

constexpr test::track wire{0.15, 0.0, test::catenary_3kv};

} // namespace

TEST_CASE("heating of a multiple unit: off while the pantographs' pressure switch locks it, and back on its own") {
	test::consist elf;
	elf.add(definition::fiz("elf_v1/21we-a"), 1);
	elf.add(definition::fiz("elf_v1/21we-b"));
	elf.add(definition::fiz("elf_v1/21we-c"));
	REQUIRE(test::start_up(test::driving(elf), wire));
	auto &cab{elf[0].physics()};
	cab.HeatingSwitch(true);
	elf.run(10.0, wire); // till the main reservoir is over the 4.6 bar which prime the switch
	REQUIRE(cab.trainHeating.IsOn());
	REQUIRE(cab.pantographAir.IsPressureSwitchPrimed());

	// the air gone, the switch trips
	cab.pantographAir.SetForTest(0.0, true);
	cab.PantPressureSwitchCheck();
	REQUIRE(cab.pantographAir.IsPressureLockActive());
	cab.HeatingCheck(0.01);
	CHECK_FALSE(cab.trainHeating.IsOn());
	CHECK(cab.trainHeating.IsAllowed());

	// the main reservoir pipe fills the pantographs again, which takes the lock off
	elf.run(1.0, wire);
	REQUIRE_FALSE(cab.pantographAir.IsPressureLockActive());
	CHECK(cab.trainHeating.IsOn());
}
