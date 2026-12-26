#include "stdafx.h"
#include "doctest.h"
#include "world/switchjoints.h"

#include <array>
#include <memory>

// the joints of a switch kept in the slots of its paths (world/switchjoints.h), as a region of the logic loaded during the simulation
// joins the tracks at its edge to the switches loaded before (path_table::InitTracks(First), world.regions): a switch in use stays set
// as it was, and its other path keeps its neighbours

namespace sj = switch_joints;

namespace {

struct slots;

// what of a track the joints are: TTrack's members of the same names
struct track {
	track *trPrev{nullptr};
	track *trNext{nullptr};
	int iPrevDirection{0};
	int iNextDirection{0};
	std::unique_ptr<slots> SwitchExtension;
};

// what of a switch the joints are: TSwitchExtension's members of the same names
struct slots {
	std::array<track *, 2> pNexts{nullptr, nullptr};
	std::array<track *, 2> pPrevs{nullptr, nullptr};
	std::array<int, 2> iNextDirection{0, 0};
	std::array<int, 2> iPrevDirection{0, 0};
	int CurrentIndex{0};
};

// a switch with a track before its start and one after the end of its first path, set to its Position
struct layout {
	track points;
	track before;
	track ahead;

	explicit layout(int const Position) {
		points.SwitchExtension = std::make_unique<slots>();
		sj::JoinSetSwitch(before, 1, points, 2);
		sj::JoinSetSwitch(ahead, 0, points, 3);
		points.SwitchExtension->CurrentIndex = Position;
		sj::BindSwitch(points);
	}
};

} // namespace

TEST_CASE("switch joints: the codes of the ends of a switch, as the track joined there has them") {
	// the start of either path: a vehicle going on keeps its direction
	CHECK(sj::JoinedEndCode(2) == 0);
	CHECK(sj::JoinedEndCode(4) == 0);
	// the end of the first path, of the second one
	CHECK(sj::JoinedEndCode(3) == 1);
	CHECK(sj::JoinedEndCode(5) == 3);
}

TEST_CASE("switch joints: a track joined at the end of the path the switch is set to") {
	layout set{1};
	REQUIRE(set.points.trNext == nullptr);
	REQUIRE(set.points.trPrev == &set.before);
	track aside;
	sj::JoinSetSwitch(aside, 0, set.points, 5);
	// still set for the second path, which leads onto the new track now
	CHECK(set.points.SwitchExtension->CurrentIndex == 1);
	CHECK(set.points.trNext == &aside);
	CHECK(set.points.iNextDirection == 0);
	CHECK(set.points.trPrev == &set.before);
	// the first path keeps its neighbour: it isn't given those of the second one
	CHECK(set.points.SwitchExtension->pNexts[0] == &set.ahead);
	CHECK(set.points.SwitchExtension->pNexts[1] == &aside);
	CHECK(aside.trPrev == &set.points);
	CHECK(aside.iPrevDirection == 3);
}

TEST_CASE("switch joints: a track joined at the end of the path the switch isn't set to") {
	layout set{1};
	track ahead;
	set.points.SwitchExtension->pNexts[0] = nullptr;
	sj::JoinSetSwitch(ahead, 1, set.points, 3);
	// the way set stays as it was, the free end of the second path
	CHECK(set.points.SwitchExtension->CurrentIndex == 1);
	CHECK(set.points.trNext == nullptr);
	CHECK(set.points.SwitchExtension->pNexts[0] == &ahead);
	// joined by its end: the switch has the code of that end
	CHECK(set.points.SwitchExtension->iNextDirection[0] == 1);
	CHECK(ahead.trNext == &set.points);
	CHECK(ahead.iNextDirection == 1);
	// thrown over, the first path leads onto it
	set.points.SwitchExtension->CurrentIndex = 0;
	sj::BindSwitch(set.points);
	CHECK(set.points.trNext == &ahead);
	CHECK(set.points.iNextDirection == 1);
}

TEST_CASE("switch joints: a track joined at the start goes to both paths") {
	track points;
	points.SwitchExtension = std::make_unique<slots>();
	points.SwitchExtension->CurrentIndex = 1;
	track before;
	sj::JoinSetSwitch(before, 1, points, 4);
	CHECK(points.SwitchExtension->pPrevs[0] == &before);
	CHECK(points.SwitchExtension->pPrevs[1] == &before);
	CHECK(points.SwitchExtension->iPrevDirection[0] == 1);
	CHECK(points.SwitchExtension->iPrevDirection[1] == 1);
	CHECK(points.trPrev == &before);
	CHECK(before.trNext == &points);
	CHECK(before.iNextDirection == 0);
	CHECK(points.SwitchExtension->CurrentIndex == 1);
}

TEST_CASE("switch joints: a portal is a track named *... with its start free and its end joined") {
	CHECK(sj::IsPortal("*portal", false, true));
	// joined at its start too, by a region loaded later: no more
	CHECK_FALSE(sj::IsPortal("*portal", true, true));
	CHECK_FALSE(sj::IsPortal("*portal", false, false));
	CHECK_FALSE(sj::IsPortal("portal", false, true));
	CHECK_FALSE(sj::IsPortal("", false, true));
}
