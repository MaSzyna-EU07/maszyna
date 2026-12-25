#include "stdafx.h"
#include "doctest.h"

#include "simulation/simulationsnapshotplace.h"

#include <optional>
#include <string>

// where the things without a name stand in a simulation snapshot (simulation/simulationsnapshotplace.cpp)

namespace {

namespace snapshot = simulation::snapshot;

snapshot::record through_text(snapshot::thing_place const &Place)
{
	snapshot::document document;
	document.add("snapshot", "1");
	snapshot::set_place(document.add("trackplace", "#12"), Place);
	auto const read{snapshot::parse(snapshot::to_text(document))};
	REQUIRE(read.problems.empty());
	REQUIRE(read.records.size() == 2);
	return read.records[1];
}

snapshot::thing_place track()
{
	return {"switch 1", {-1250.125, 0.2, 3000.1, -1250.0, 0.2, 3033.2, -1250.125, 0.2, 3000.1, -1248.2, 0.2, 3033.1}, {33.1002, 33.0951}};
}

} // namespace

TEST_CASE("snapshot: a place comes back the same through the text of the file")
{
	auto const entry{through_text(track())};
	CHECK(entry.name == "#12");
	CHECK(snapshot::read_place(entry) == track());
	// a wire, which has no kind and no sizes
	snapshot::thing_place const wire{{}, {1.0, 5.6, -3.0, 1.0 / 3.0, 5.6, 57.0}, {}};
	CHECK(snapshot::read_place(through_text(wire)) == wire);
	CHECK(snapshot::take_refusals().empty());
}

TEST_CASE("snapshot: the same place is told with a tolerance")
{
	auto other{track()};
	CHECK(snapshot::same_place(track(), other));
	other.points[4] += 0.005;
	other.sizes[1] -= 0.005;
	CHECK(snapshot::same_place(track(), other));
	other.points[4] += 0.02;
	CHECK_FALSE(snapshot::same_place(track(), other));
}

TEST_CASE("snapshot: another kind, another length or another number of ways is another thing")
{
	auto other{track()};
	other.kind = "normal 1";
	CHECK_FALSE(snapshot::same_place(track(), other));
	other = track();
	other.sizes[0] += 0.5;
	CHECK_FALSE(snapshot::same_place(track(), other));
	other = track();
	other.points.resize(6);
	other.sizes.resize(1);
	CHECK_FALSE(snapshot::same_place(track(), other));
}

TEST_CASE("snapshot: a place which isn't one is refused")
{
	snapshot::record entry{"modelplace", "#3"};
	CHECK_FALSE(snapshot::read_place(entry).has_value());
	entry.set("points", "1,2");
	CHECK_FALSE(snapshot::read_place(entry).has_value());
	entry.set("points", "1,2,nan");
	CHECK_FALSE(snapshot::read_place(entry).has_value());
	entry.set("points", "1,2,3").set("sizes", "a");
	CHECK_FALSE(snapshot::read_place(entry).has_value());
	entry.set("sizes", "0");
	CHECK(snapshot::read_place(entry).has_value());
	CHECK(snapshot::take_refusals().size() == 4);
}
