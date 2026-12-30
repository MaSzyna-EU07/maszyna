#include "stdafx.h"
#include "doctest.h"
#include "heldlocomotive.h"
#include "real_vehicles.h"

#include "simulation/simulationsnapshot.h"
#include "simulation/simulationsnapshotmover.h"

// AutoSand of the .fiz: whether slipping wheels of an induction motor drive get sand by themselves

using test::definition;
using test::HeldLocomotive;

namespace {

definition locomotive() {
	return definition::fiz("e6act_v2/e6acta").set("Cntrl", "SplitEDPneumaticBrake", "Yes").set("Cntrl", "DBPN", 10);
}

// whether the wheels slipped and got sand in twenty seconds of full power on a slippery rail, from a standstill
struct slip {
	bool slipped{false};
	bool sanded{false};
};
slip slipping(HeldLocomotive &Rig) {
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
	HeldLocomotive plain{locomotive()};
	auto const byitself{slipping(plain)};
	REQUIRE(byitself.slipped);
	CHECK(byitself.sanded);

	HeldLocomotive bare{locomotive().set("Param", "AutoSand", "No")};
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

TEST_CASE("sand: with AutoSand=No the sand the AI asks for stays on until the AI takes it off") {
	// the AI has no button, it drives the sandbox itself (sandingon and sandingoff in application/driverhints.cpp)
	HeldLocomotive bare{locomotive().set("Param", "AutoSand", "No")};
	bare.full_power();
	auto slipped{false};
	for (int step = 0; step < 2000; ++step) {
		bare.loco.step({0.03, 0.0, test::catenary_3kv});
		if (bare.cab().SlippingWheels()) {
			slipped = true;
			break;
		}
	}
	REQUIRE(slipped);
	REQUIRE_FALSE(bare.cab().SandDose());
	bare.cab().Sandbox(true);
	for (int step = 0; step < 500; ++step) {
		bare.loco.step({0.03, 0.0, test::catenary_3kv});
		REQUIRE(bare.cab().SandDose());
	}
	bare.cab().Sandbox(false);
	bare.loco.step({0.03, 0.0, test::catenary_3kv});
	CHECK_FALSE(bare.cab().SandDose());
}

TEST_CASE("sand: with AutoSand=No the driver's button takes off the sand of a drive saved while it sanded by itself") {
	// saved before the vehicle got the key
	HeldLocomotive plain{locomotive()};
	plain.full_power();
	for (int step = 0; step < 2000 && false == plain.cab().SandDoseAuto; ++step) {
		plain.loco.step({0.03, 0.0, test::catenary_3kv});
	}
	REQUIRE(plain.cab().SandDoseAuto);
	REQUIRE(plain.cab().SandDose());
	simulation::snapshot::record saved{"vehicle", plain.cab().Name};
	simulation::snapshot::capture_mover(saved, plain.cab());

	HeldLocomotive bare{locomotive().set("Param", "AutoSand", "No")};
	simulation::snapshot::apply_mover(bare.cab(), saved);
	REQUIRE(bare.cab().SandDoseAuto);
	REQUIRE(bare.cab().SandDose());
	bare.loco.step({0.15, 0.0, test::catenary_3kv});
	bare.cab().SandboxManual(true);
	CHECK(bare.cab().SandDose());
	bare.cab().SandboxManual(false);
	CHECK_FALSE(bare.cab().SandDose());
	bare.loco.step({0.15, 0.0, test::catenary_3kv});
	CHECK_FALSE(bare.cab().SandDose());
}

TEST_CASE("sand: without the key the drive goes on taking off the sand of wheels which grip, whoever asked for it") {
	HeldLocomotive plain{locomotive()};
	plain.cab().Sandbox(true);
	REQUIRE(plain.cab().SandDose());
	plain.loco.step({0.15, 0.0, test::catenary_3kv});
	REQUIRE_FALSE(plain.cab().SlippingWheels());
	CHECK_FALSE(plain.cab().SandDose());
}

TEST_CASE("sand: the vehicles of the game sand by themselves as before") {
	for (auto const &path : test::real_vehicles()) {
		CAPTURE(path);
		test::vehicle vehicle{definition::fiz(path)};
		CHECK(vehicle->SandsBySlip());
	}
}
