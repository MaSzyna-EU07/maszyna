#include "stdafx.h"
#include "doctest.h"
#include "vehicle.h"

// a step of the relays of the series motors' controller at a time (AutoRelayMainStep()), on a table of positions of the test's own:
// two positions with resistors and one without in series, the same in parallel. the expected values are worked out by hand
// from the rules. whole starts are in test_camshaft.cpp and in the runs of test_consist.cpp

using test::definition;
using test::vehicle;

namespace {

// positions 1 to 3 series, 4 to 6 parallel, the 3rd and the 6th without resistors
void set_positions(physics::Vehicle &Loco) {
	Loco.RList = TSchemeTable{};
	Loco.RlistSize = 6;
	for (int position = 0; position <= 6; ++position) {
		auto &row{Loco.RList[position]};
		row.Relay = position;
		row.R = position % 3 == 0 ? 0.0 : 1.0;
		row.Bn = position < 4 ? 1 : 2;
		row.Mn = position < 4 ? 4 : 2;
	}
	Loco.CtrlDelay = 0.5;
	Loco.CtrlDownDelay = 0.2;
	Loco.DirActive = 1;
	Loco.SetScndCtrlPos(0);
	Loco.ScndCtrlActualPos = 0;
}

// a step Seconds after the last one, from the position the relays are at to the one of the controller
bool stepped(physics::Vehicle &Loco, int const Controller, double const Seconds) {
	Loco.SetMainCtrlPos(Controller);
	Loco.lineContactors.RestartSwitchTimer();
	Loco.lineContactors.AdvanceSwitchTimer(Seconds);
	Loco.ClearSoundFlags();
	return Loco.AutoRelayMainStep(true);
}

} // namespace

TEST_CASE("main relays: up a position after the delay, down after the shorter one") {
	vehicle loco{definition::fiz("4e_v1/4e").remove("Cntrl", "FSCircuit")};
	set_positions(loco.physics());
	loco->MainCtrlActualPos = 1;

	CHECK_FALSE(stepped(loco.physics(), 6, 0.5)); // the delay isn't over at it
	CHECK(loco->MainCtrlActualPos == 1);
	CHECK(stepped(loco.physics(), 6, 0.6));
	CHECK(loco->MainCtrlActualPos == 2);
	CHECK(loco->SoundFlag() == sound::none);
	// onto the position without resistors
	CHECK(stepped(loco.physics(), 6, 0.6));
	CHECK(loco->MainCtrlActualPos == 3);
	CHECK(loco->SoundFlag() == (sound::parallel | sound::loud));
	// into parallel
	CHECK(stepped(loco.physics(), 6, 0.6));
	CHECK(loco->MainCtrlActualPos == 4);
	CHECK(loco->SoundFlag() == sound::parallel);

	// at the controller's position: nothing
	CHECK_FALSE(stepped(loco.physics(), 4, 0.6));
	CHECK(loco->MainCtrlActualPos == 4);

	CHECK_FALSE(stepped(loco.physics(), 1, 0.2));
	CHECK(stepped(loco.physics(), 1, 0.3));
	CHECK(loco->MainCtrlActualPos == 3);
	CHECK(loco->SoundFlag() == sound::parallel);
	CHECK(stepped(loco.physics(), 1, 0.3));
	CHECK(loco->MainCtrlActualPos == 2);
	CHECK(loco->SoundFlag() == sound::none);
}

TEST_CASE("main relays: the shunt field goes off on a position with resistors") {
	vehicle loco{definition::fiz("4e_v1/4e").remove("Cntrl", "FSCircuit")};
	set_positions(loco.physics());
	loco->MainCtrlActualPos = 2;
	loco->ScndCtrlActualPos = 2;
	CHECK_FALSE(stepped(loco.physics(), 2, 0.2));
	CHECK(loco->ScndCtrlActualPos == 2);
	CHECK(stepped(loco.physics(), 2, 0.3));
	CHECK(loco->ScndCtrlActualPos == 1);
	CHECK(loco->MainCtrlActualPos == 2);
	CHECK(loco->SoundFlag() == sound::shuntfield);
}

TEST_CASE("main relays: backwards not into more branches than allowed") {
	vehicle loco{definition::fiz("4e_v1/4e").remove("Cntrl", "FSCircuit")};
	set_positions(loco.physics());
	loco->BackwardsBranchesAllowed = 1;
	loco->DirActive = -1;
	loco->MainCtrlActualPos = 2;
	CHECK(stepped(loco.physics(), 6, 0.6));
	CHECK(loco->MainCtrlActualPos == 3);
	CHECK_FALSE(stepped(loco.physics(), 6, 0.6));
	CHECK(loco->MainCtrlActualPos == 3);
}

TEST_CASE("main relays: the group switch of the ET22 goes into parallel in two steps") {
	vehicle loco{definition::fiz("et22_v3/201e-rn").remove("Cntrl", "FSCircuit")};
	REQUIRE(loco->TrainType() == train_type::et22);
	set_positions(loco.physics());
	loco->MainCtrlActualPos = 3;
	REQUIRE_FALSE(loco->DelayCtrlFlag());

	// the switch starts over
	CHECK(stepped(loco.physics(), 5, 0.6));
	CHECK(loco->MainCtrlActualPos == 4);
	CHECK(loco->DelayCtrlFlag());
	// under way for four delays, the controller held or not
	CHECK_FALSE(stepped(loco.physics(), 5, 2.0));
	CHECK_FALSE(stepped(loco.physics(), 4, 2.0));
	CHECK(loco->MainCtrlActualPos == 4);
	CHECK(loco->DelayCtrlFlag());
	// over: at the position it came to
	CHECK(stepped(loco.physics(), 5, 2.1));
	CHECK(loco->MainCtrlActualPos == 4);
	CHECK_FALSE(loco->DelayCtrlFlag());
	// and on, as any other
	CHECK(stepped(loco.physics(), 5, 0.6));
	CHECK(loco->MainCtrlActualPos == 5);
	CHECK_FALSE(loco->DelayCtrlFlag());
}

TEST_CASE("main relays: a fast series circuit (FSCircuit) runs up to the position without resistors, no delay") {
	vehicle loco{definition::fiz("4e_v1/4e").set("Cntrl", "FSCircuit", "Yes")};
	REQUIRE(loco->MainCtrlPosNo > 6);
	set_positions(loco.physics());
	loco->MainCtrlActualPos = 0;
	// a step tells it moved from the last but one on, for the sound of the relays to go once
	CHECK_FALSE(stepped(loco.physics(), 3, 0.0));
	CHECK(loco->MainCtrlActualPos == 1);
	CHECK(stepped(loco.physics(), 3, 0.0));
	CHECK(loco->MainCtrlActualPos == 2);
	CHECK(loco->SoundFlag() == sound::none);
	CHECK(stepped(loco.physics(), 3, 0.0));
	CHECK(loco->MainCtrlActualPos == 3);
	CHECK(loco->SoundFlag() == (sound::parallel | sound::loud));
	// and down to it the same way
	loco->MainCtrlActualPos = 5;
	CHECK(stepped(loco.physics(), 3, 0.0));
	CHECK(loco->MainCtrlActualPos == 4);
	CHECK(loco->SoundFlag() == sound::none);
	CHECK(stepped(loco.physics(), 3, 0.0));
	CHECK(loco->MainCtrlActualPos == 3);
	CHECK(loco->SoundFlag() == sound::parallel);
}
