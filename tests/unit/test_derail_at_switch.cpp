#include "stdafx.h"
#include "doctest.h"
#include "logcapture.h"
#include "vehicle.h"

#include "physics/derailment.h"
#include "vehicle/derailmotion.h"

#include <algorithm>
#include <string>
#include <string_view>

// a vehicle put off the rails at a switch (derail_at_switch(), derail_forked()) and the end of one crushed in a road collision
// (CrushEnd()): what the vehicle comes to by the call alone, without the switch and the road

using test::definition;
using test::vehicle;

namespace {

// how many of the lines hold the text
auto told(test::log_capture const &Log, std::string_view const Text) {
	auto const lines{Log.lines()};
	return std::ranges::count_if(lines, [Text](std::string_view const Line) { return Line.find(Text) != std::string_view::npos; });
}

} // namespace

TEST_CASE("derailed at a switch: running, with the reason") {
	vehicle loco{definition::fiz("4e_v1/4e"), 0.0, "test"};
	loco->SetSpeedForTest(40.0);
	auto const wheels{loco->nrot()};
	REQUIRE(wheels != 0.0);
	loco->lineBreaker.Close();
	loco->Couplers[VehicleEnd::rear].CouplingFlag = Coupling::coupler | Coupling::brakeHose;
	loco->ClearEventFlag();
	REQUIRE_FALSE(loco->brakes.alarmChain);

	test::log_capture log;
	loco->derail_at_switch(-1, derailment::reason::run_through, "at the switch 5");
	CHECK(loco->DamageFlag.HasAll(VehicleDamage::derailed));
	CHECK(loco->Derailed() == derailment::outcome::off_rails);
	CHECK(loco->DerailCause() == derail_motion::cause::off_rails);
	CHECK(loco->DerailedBy() == derailment::reason::run_through);
	CHECK(loco->DerailSide() == -1);
	CHECK(loco->EventFlag());
	CHECK_FALSE(loco->lineBreaker.IsClosed());
	CHECK(loco->brakes.alarmChain); // the brake hose torn
	CHECK(loco->nrot() == doctest::Approx(wheels)); // it slides on, the wheels still turning
	CHECK(told(log, "Bad driving: test derailed at the switch 5") == 1);

	// once derailed, nothing more
	loco->ClearEventFlag();
	loco->derail_at_switch(1, derailment::reason::split_switch, "at the switch 6");
	CHECK(loco->DerailedBy() == derailment::reason::run_through);
	CHECK(loco->DerailSide() == -1);
	CHECK_FALSE(loco->EventFlag());
	CHECK(told(log, "at the switch 6") == 0);
}

TEST_CASE("derailed at a switch: slowly, the wheels stop") {
	vehicle loco{definition::fiz("4e_v1/4e"), 0.0, "test"};
	SUBCASE("under 5 km/h") {
		loco->SetSpeedForTest(4.9);
		REQUIRE(loco->nrot() != 0.0);
		loco->derail_at_switch(1, derailment::reason::run_through, "slowly");
		CHECK(loco->nrot() == 0.0);
		CHECK_FALSE(loco->SlippingWheels());
	}
	SUBCASE("not from it up") {
		loco->SetSpeedForTest(5.0);
		loco->derail_at_switch(1, derailment::reason::run_through, "a little faster");
		CHECK(loco->nrot() != 0.0);
	}
	// no hose was coupled, so none is torn
	CHECK_FALSE(loco->brakes.alarmChain);
	CHECK(loco->DerailSide() == 1);
}

TEST_CASE("derailed at a switch: running forked, the reason stays the one noted before") {
	vehicle wagon{definition::load("wagon"), 0.0, "test"};
	REQUIRE(wagon->DerailedBy() == derailment::reason::none);
	test::log_capture log;
	wagon->derail_forked(1, "at the switch 7");
	CHECK(wagon->DamageFlag.HasAll(VehicleDamage::derailed));
	CHECK(wagon->Derailed() == derailment::outcome::off_rails);
	CHECK(wagon->DerailSide() == 1);
	CHECK(wagon->DerailedBy() == derailment::reason::none);
	CHECK(told(log, "Bad driving: test derailed running forked, at the switch 7") == 1);
}

TEST_CASE("the end crushed in a road collision: deeper by each hit, up to its limit") {
	vehicle loco{definition::fiz("4e_v1/4e"), 0.0, "test"};
	auto const limit{loco->crush_curve_at(VehicleEnd::front).limit};
	REQUIRE(limit > 0.4);
	auto const &front{loco->Couplers[VehicleEnd::front]};
	REQUIRE(front.crush == 0.0);
	test::log_capture log;

	loco->CrushEnd(VehicleEnd::front, 0.25, "hit by a lorry");
	CHECK(front.crush == doctest::Approx(0.25));
	CHECK(told(log, "Bad driving: the front end of test crushed to 0.25 m in a road collision, hit by a lorry") == 1);
	loco->CrushEnd(VehicleEnd::front, 0.125, "again");
	CHECK(front.crush == doctest::Approx(0.375));
	// nothing, or less than nothing: as it was, and nothing in the log
	loco->CrushEnd(VehicleEnd::front, 0.0, "a touch");
	loco->CrushEnd(VehicleEnd::front, -1.0, "a pull");
	CHECK(front.crush == doctest::Approx(0.375));
	CHECK(told(log, "a touch") == 0);
	CHECK(told(log, "a pull") == 0);
	loco->CrushEnd(VehicleEnd::front, 100.0, "the last one");
	CHECK(front.crush == doctest::Approx(limit));
	loco->CrushEnd(VehicleEnd::front, 1.0, "one too many");
	CHECK(front.crush == doctest::Approx(limit));
	CHECK(told(log, "one too many") == 0);

	// the other end on its own
	CHECK(loco->Couplers[VehicleEnd::rear].crush == 0.0);
	loco->CrushEnd(VehicleEnd::rear, 0.25, "from behind");
	CHECK(loco->Couplers[VehicleEnd::rear].crush == doctest::Approx(0.25));
	CHECK(told(log, "the rear end of test crushed to 0.25 m") == 1);
}
