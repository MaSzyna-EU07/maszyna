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

TEST_CASE("snapshot: a thing is found by where it stands only if it's the only one there")
{
	snapshot::place_index index;
	auto moved{track()};
	for (auto &number : moved.points)
		number += 5.0;
	index.add(3, moved);
	index.add(7, track());
	auto close_by{track()};
	close_by.points[0] += 0.009;
	auto const found{index.find(close_by)};
	CHECK(found.count == 1);
	CHECK(found.thing == 7);
	close_by.points[0] += 0.005;
	CHECK(index.find(close_by).count == 0);
	// another one put in the same place, wherever in the scenery it comes
	index.add(1, track());
	CHECK(index.find(track()).count == 2);
	// one of another length begins where the others do
	auto longer{track()};
	longer.sizes[0] += 1.0;
	CHECK(index.find(longer).count == 0);
	index.add(9, longer);
	CHECK(index.find(longer).count == 1);
	CHECK(index.find(track()).count == 2);
}

TEST_CASE("snapshot: a thing without a point is nowhere")
{
	snapshot::place_index index;
	index.add(0, {"switch 1", {}, {}});
	CHECK(index.find({"switch 1", {}, {}}).count == 0);
	CHECK(index.find(track()).count == 0);
}
