#include "stdafx.h"
#include "doctest.h"
#include "heldlocomotive.h"
#include "real_vehicles.h"

// AutoSand of the .fiz: whether slipping wheels of an induction motor drive get sand by themselves

using test::definition;
using test::held_locomotive;

namespace {

definition locomotive() {
	return definition::fiz("e6act_v2/e6acta").set("Cntrl", "SplitEDPneumaticBrake", "Yes").set("Cntrl", "DBPN", 10);
}

// whether the wheels slipped and got sand in twenty seconds of full power on a slippery rail, from a standstill
struct slip {
	bool slipped{false};
	bool sanded{false};
};
slip slipping(held_locomotive &Rig) {
	slip result;
	Rig.full_power();
	for (int step = 0; step < 2000; ++step) {
		Rig.loco.step({0.03, 0.0, test::catenary_3kv});
		result.slipped = result.slipped || Rig.cab().SlippingWheels();
		result.sanded = result.sanded || Rig.cab().SandDose();
	}
	return result;
}

} // namespace

TEST_CASE("sand: slipping wheels get it by themselves, unless the vehicle has AutoSand=No") {
	held_locomotive plain{locomotive()};
	auto const byitself{slipping(plain)};
	REQUIRE(byitself.slipped);
	CHECK(byitself.sanded);

	held_locomotive bare{locomotive().set("Param", "AutoSand", "No")};
	auto const without{slipping(bare)};
	REQUIRE(without.slipped);
	CHECK_FALSE(without.sanded);
	// the driver's button still works, slipping or not
	bare.cab().SandboxManual(true);
	CHECK(bare.cab().SandDose());
	bare.loco.step({0.03, 0.0, test::catenary_3kv});
	CHECK(bare.cab().SandDose());
	bare.cab().SandboxManual(false);
	CHECK_FALSE(bare.cab().SandDose());
}

TEST_CASE("sand: the vehicles of the game sand by themselves as before") {
	for (auto const &path : test::real_vehicles()) {
		CAPTURE(path);
		test::vehicle vehicle{definition::fiz(path)};
		CHECK(vehicle->SandsBySlip());
	}
}
