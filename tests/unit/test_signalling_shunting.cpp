#include "stdafx.h"
#include "doctest.h"

#include "signalling/systems/plir9.h"

#include <chrono>
#include <string_view>
#include <vector>

// shunting in the words of no country (signalling/shunting.h): the permission of the signalman and the order of the
// shunting leader; and the rules of Ir-9 (signalling/systems/plir9.h): the speeds, what may roll off on its own, the brakes
// of a shunting train, the movement onto the line, the cut list

namespace {

using namespace signalling;

PlIr9 const ir9;

ShuntPermission permission()
{
	return {};
}

} // namespace

TEST_CASE("shunting: a movement needs the permission of the signalman and the order of the shunting leader")
{
	// a shunting signal at proceed alone doesn't move the shunting train (Ir-9 § 10 ust. 1)
	CHECK_FALSE(MayMove(permission(), std::nullopt));
	CHECK(MayMove(permission(), ShuntOrder::awayFromGiver));
	CHECK(MayMove(permission(), ShuntOrder::towardsGiver));
	CHECK(MayMove(permission(), ShuntOrder::pressUp));
	// nor the order without the permission (§ 10 ust. 15, 20)
	CHECK_FALSE(MayMove(std::nullopt, ShuntOrder::awayFromGiver));
	// without a crew the permission is the order (§ 6 ust. 2, § 10 ust. 28)
	auto alone{permission()};
	alone.withoutCrew = true;
	CHECK(MayMove(alone, std::nullopt));
	// stop and slow down never start a movement, whoever gives them (§ 9 ust. 6)
	CHECK_FALSE(MayMove(alone, ShuntOrder::stop));
	CHECK_FALSE(MayMove(permission(), ShuntOrder::release));
	CHECK_FALSE(MayMove(permission(), ShuntOrder::slowDown));
	// the shunting is broken off for a train only with all four (Ir-9 § 15 ust. 2)
	ShuntingBreak broken{true, true, true, false};
	CHECK_FALSE(broken.Done());
	broken.reported = true;
	CHECK(broken.Done());
	CHECK(FindShuntingRules("pl.ir9") != nullptr);
	CHECK(FindShuntingRules("de.ril408") == nullptr);
	CHECK(FindShuntingRules("pl.ir9")->ValidFrom() == std::chrono::year{2026} / std::chrono::July / 19);
	// one edition known: every day gets it
	CHECK(FindShuntingRules("pl.ir9", std::chrono::year{1995} / std::chrono::January / 1) == FindShuntingRules("pl.ir9"));
}

TEST_CASE("Ir-9: the speeds of shunting")
{
	Movement moving;
	CHECK(ir9.Speed(moving) == 25.0);
	// a light engine on a free track, the driver told: 40, but not over the points nor pushing
	moving.freeTrack = true;
	CHECK(ir9.Speed(moving) == 40.0);
	moving.overPoints = true;
	CHECK(ir9.Speed(moving) == 25.0);
	moving.overPoints = false;
	moving.unprotectedCrossing = true;
	CHECK(ir9.Speed(moving) == 20.0);
	Movement pushed;
	pushed.pushing = true;
	pushed.freeTrack = true;
	CHECK(ir9.Speed(pushed) == 15.0);
	pushed.precededOnFoot = true;
	CHECK(ir9.Speed(pushed) == 5.0);
	pushed.approachingStanding = true;
	CHECK(ir9.Speed(pushed) == 3.0);
	Movement passengers;
	passengers.passengers = true;
	CHECK(ir9.Speed(passengers) == 10.0);
	Movement behind;
	behind.behindTrain = true;
	CHECK(ir9.Speed(behind) == 20.0);
	// the hump: closing up at 10 (Ie-1 Rt5 gives 15), pushing moderately at 5, slowly at 3, not at all at Rt1
	Movement hump;
	hump.pushing = true;
	hump.hump = Hump::closeUp;
	CHECK(ir9.Speed(hump) == 10.0);
	hump.hump = Hump::pushModerately;
	CHECK(ir9.Speed(hump) == 5.0);
	hump.hump = Hump::pushSlowly;
	CHECK(ir9.Speed(hump) == 3.0);
	hump.hump = Hump::pushForbidden;
	CHECK(ir9.Speed(hump) == 0.0);
	hump.hump = Hump::pullBack;
	CHECK(ir9.Speed(hump) == 15.0);
	// the station may set less
	Movement local;
	local.localLimit = 10;
	CHECK(ir9.Speed(local) == 10.0);
	Movement road;
	road.roadVehicle = true;
	CHECK(ir9.Speed(road) == 5.0);
	CHECK(ir9.CutArrival(false) == 3.6);
	CHECK(ir9.CutArrival(true) == 5.4);
}

TEST_CASE("Ir-9: what may be flung or rolled off a hump")
{
	std::vector<CutVehicle> const coal(2);
	ReleaseTarget const sorting;
	CHECK(ir9.MayRelease(coal, ReleaseWay::hump, sorting) == ReleaseVerdict::allowed);
	auto careful{coal};
	careful[1].cautionMark = true;
	CHECK(ir9.MayRelease(careful, ReleaseWay::fling, sorting) == ReleaseVerdict::braked);
	auto heavy{coal};
	heavy[0].grossTonnes = 125;
	CHECK(ir9.MayRelease(heavy, ReleaseWay::hump, sorting) == ReleaseVerdict::forbidden);
	auto marked{coal};
	marked[0].noReleaseMark = true;
	CHECK(ir9.MayRelease(marked, ReleaseWay::fling, sorting) == ReleaseVerdict::forbidden);
	auto passengers{coal};
	passengers[1].passengers = true;
	CHECK(ir9.MayRelease(passengers, ReleaseWay::hump, sorting) == ReleaseVerdict::forbidden);
	// the track: falling more than 2.5 ‰, rising more than 3.5 ‰, a siding 3.5 ‰ either way, where people work, loading
	auto steep{sorting};
	steep.gradient = 3.0;
	CHECK(ir9.MayRelease(coal, ReleaseWay::fling, steep) == ReleaseVerdict::forbidden);
	steep.siding = true;
	CHECK(ir9.MayRelease(coal, ReleaseWay::fling, steep) == ReleaseVerdict::allowed);
	auto rising{sorting};
	rising.gradient = -3.5;
	CHECK(ir9.MayRelease(coal, ReleaseWay::fling, rising) == ReleaseVerdict::allowed);
	rising.gradient = -4.0;
	CHECK(ir9.MayRelease(coal, ReleaseWay::fling, rising) == ReleaseVerdict::forbidden);
	auto working{sorting};
	working.peopleWorking = true;
	CHECK(ir9.MayRelease(coal, ReleaseWay::hump, working) == ReleaseVerdict::forbidden);
	auto loading{sorting};
	loading.loadingTrack = true;
	CHECK(ir9.MayRelease(coal, ReleaseWay::fling, loading) == ReleaseVerdict::forbidden);
	CHECK(ir9.UnbrakedCut(ReleaseWay::fling) == 3);
}

TEST_CASE("Ir-9: the brakes of a shunting train and the movement onto the line")
{
	// 20 wagons on the level without a brake manned, one brake more for each 20 begun beyond
	CHECK(ir9.BrakesNeeded(20, 0.0) == 0);
	CHECK(ir9.BrakesNeeded(21, 0.0) == 1);
	CHECK(ir9.BrakesNeeded(40, 0.5) == 1);
	CHECK(ir9.BrakesNeeded(41, 1.0) == 2);
	CHECK(ir9.BrakesNeeded(15, 2.5) == 0);
	CHECK(ir9.BrakesNeeded(16, -2.0) == 1);
	CHECK(ir9.BrakesNeeded(12, 4.0) == 0);
	CHECK(ir9.BrakesNeeded(11, 9.0) == 2);
	CHECK(ir9.BrakesNeeded(4, 12.0) == 1);
	// the right track worked one way: oral; any other, a written order (Ir-1 § 12 ust. 4, 5)
	CHECK(ir9.OntoLine(LineTrack::withDirectionOneWay) == LineAccess::oral);
	CHECK(ir9.OntoLine(LineTrack::single) == LineAccess::writtenOrder);
	CHECK(ir9.OntoLine(LineTrack::againstDirection) == LineAccess::writtenOrder);
	CHECK(ir9.OntoLine(LineTrack::withDirectionBothWays) == LineAccess::writtenOrder);
}

TEST_CASE("Ir-9: the cut list reads as the example of annex 1")
{
	auto const cut{[](std::string_view const Line) {
		auto const read{ir9.ReadCut(Line)};
		REQUIRE(read.has_value());
		return *read;
	}};
	auto const one{cut("/ 36 45")};
	CHECK(one.wagons == 1);
	CHECK(one.loaded == 1);
	CHECK(one.grossTonnes == 36);
	CHECK(one.track == 45);
	CHECK(cut("/// 108 52").wagons == 3);
	auto const empties{cut("000 30 44")};
	CHECK(empties.wagons == 3);
	CHECK(empties.loaded == 0);
	auto const mixed{cut("//X 144 78")};
	CHECK(mixed.wagons == 3);
	CHECK(mixed.loaded == 3);
	CHECK(cut("v 20 63").loaded == 0);
	CHECK(cut("VV 40 63").wagons == 2);
	auto const four{cut("4 144 72")};
	CHECK(four.wagons == 4);
	CHECK(four.loaded == 4);
	CHECK(cut("04 40 44").wagons == 4);
	CHECK(cut("04 40 44").loaded == 0);
	CHECK(cut("05 50 44").wagons == 5);
	auto const braked{cut("12h3 432 76")};
	CHECK(braked.wagons == 12);
	CHECK(braked.handBrakes == 3);
	CHECK(cut("/h 36 77").handBrakes == 1);
	CHECK(cut("//u 72 62").twoSkids);
	CHECK(cut("Xz 72 64").noRelease);
	auto const out{cut("/zp 36")};
	CHECK(out.offBeforeCrest);
	CHECK_FALSE(out.track.has_value());
	auto const mixedEmpty{cut("/000 66 53")};
	CHECK(mixedEmpty.wagons == 4);
	CHECK(mixedEmpty.loaded == 1);
	CHECK(cut("Xd\xc5\x82 72 64").longWagon);
	CHECK(cut("/4 144 72").wagons == 4);
	// the end of the list and what doesn't read
	CHECK_FALSE(ir9.ReadCut("K").has_value());
	CHECK_FALSE(ir9.ReadCut("/ 36 45 9").has_value());
	CHECK_FALSE(ir9.ReadCut("/? 36 45").has_value());
	CHECK_FALSE(ir9.ReadCut("/ t 45").has_value());
	CHECK_FALSE(ir9.ReadCut("h 10 45").has_value());
}

TEST_CASE("shunting: the command Shunt v1 v2 of today reads as steps")
{
	using enum ShuntStepKind;
	auto const kinds{[](std::vector<ShuntStep> const &Steps) {
		std::vector<ShuntStepKind> result;
		for (auto const &step : Steps)
			result.push_back(step.kind);
		return result;
	}};
	// -1 0: shunting as it is
	CHECK(LegacyShunt(-1, 0, false).empty());
	// 0 0: uncouple the engine; 2 0: with two wagons
	auto const two{LegacyShunt(2, 0, false)};
	REQUIRE(two.size() == 1);
	CHECK(two[0].kind == uncouple);
	CHECK(two[0].keep == 2);
	// -1 3: couple with the couplings 3 and go on; -1 -3: and go back
	auto const coupled{LegacyShunt(-1, 3, false)};
	CHECK(kinds(coupled) == std::vector{couple});
	CHECK(coupled[0].couplings == 3);
	CHECK(kinds(LegacyShunt(-1, -3, false)) == std::vector{couple, reverse});
	// -2 3: couple and wait; -2 -3: couple, reverse and wait; -3 -3: and become a train
	CHECK(kinds(LegacyShunt(-2, 3, false)) == std::vector{couple, wait});
	CHECK(kinds(LegacyShunt(-2, -3, false)) == std::vector{couple, reverse, wait});
	CHECK(kinds(LegacyShunt(-3, -3, false)) == std::vector{couple, reverse, wait, becomeTrain});
	CHECK(kinds(LegacyShunt(-2, 0, false)) == std::vector{wait});
	// 4 -3: couple, then draw 4 wagons and leave the rest
	auto const take{LegacyShunt(4, -3, false)};
	CHECK(kinds(take) == std::vector{couple, reverse, uncouple});
	CHECK(take[2].keep == 4);
	// Loose_shunt 4 3 pushes on after it; Shunt 4 3 doesn't
	CHECK(kinds(LegacyShunt(4, 3, true)) == std::vector{couple, reverse, uncouple, reverse});
	CHECK(kinds(LegacyShunt(4, 3, false)) == std::vector{couple, reverse, uncouple});
	CHECK(LegacyShunt(4, 3, true)[0].loose);
}
