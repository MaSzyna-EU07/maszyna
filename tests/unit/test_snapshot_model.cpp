#include "stdafx.h"
#include "doctest.h"

#include "simulation/simulationsnapshotmodel.h"

#include <limits>
#include <string>
#include <vector>

// what the events of a scenery changed of a model in a simulation snapshot (simulation/simulationsnapshotmodel.cpp), through the
// text of the file

namespace {

namespace snapshot = simulation::snapshot;

snapshot::record through_text(snapshot::model_state const &State)
{
	snapshot::document document;
	document.add("snapshot", "1");
	snapshot::set_model_state(document.add("modelstate", "Przejazd 1_rog01"), State);
	auto const read{snapshot::parse(snapshot::to_text(document))};
	REQUIRE(read.problems.empty());
	REQUIRE(read.records.size() == 2);
	return read.records[1];
}

part_motion closing()
{
	// a barrier on its way down, its counterweight on its way up
	return {3, {-45.3f, 0.f, 0.1f}, {-90.f, 0.f, 0.f}, 15.0, {0.125, 1.0 / 3.0, -2.0}, {0.125, 0.5, -2.0}, 0.122};
}

} // namespace

TEST_CASE("snapshot: the parts of a model on the move and its skins come back the same")
{
	snapshot::model_state state;
	CHECK(state.empty());
	state.parts.emplace_back("ramie01", closing());
	// open for good, and a fan which never stops
	state.parts.emplace_back("ramie gorne", part_motion{1, {0.f, 45.f, 0.f}, {0.f, 45.f, 0.f}});
	state.parts.emplace_back("wiatrak", part_motion{0, {}, {0.f, 0.f, 36000000.f}, -720.0});
	state.skins[0] = "tabl/a 12";
	state.skins[3] = "";
	CHECK_FALSE(state.empty());

	auto const entry{through_text(state)};
	CHECK(entry.name == "Przejazd 1_rog01");
	CHECK(snapshot::read_model_state(entry) == state);
	CHECK(snapshot::take_refusals().empty());
}

TEST_CASE("snapshot: a model with its skins alone changed has no parts in its entry")
{
	snapshot::model_state state;
	state.skins[1] = "tabl/k-1m";
	auto const entry{through_text(state)};
	CHECK_FALSE(entry.has("parts"));
	CHECK(entry.fields.size() == 1);
	CHECK(snapshot::read_model_state(entry) == state);
}

TEST_CASE("snapshot: a turntable comes back where it was, and one with a damaged entry isn't taken")
{
	snapshot::turntable_state const turning{false, 0.0, -45.3f, {0.125, 0.0, 1.0 / 3.0}, {{"dzwigar", closing()}}};
	auto const through = [](snapshot::turntable_state const &State) {
		snapshot::document document;
		document.add("snapshot", "1");
		snapshot::set_turntable_state(document.add("turntable", "obrotnica"), State);
		return snapshot::parse(snapshot::to_text(document)).records.at(1);
	};
	auto const entry{through(turning)};
	CHECK(snapshot::read_turntable_state(entry) == turning);
	// one the events never moved
	CHECK(snapshot::read_turntable_state(through({})) == snapshot::turntable_state{});
	CHECK(snapshot::take_refusals().empty());

	for (auto const &[key, value] : {std::pair{"state", "2"}, {"velocity", "fast"}, {"lies", "90,0,0"}, {"lies", "90,0,0,1e9"}, {"lies", "nan,0,0,0"}})
	{
		CAPTURE(key);
		CAPTURE(value);
		auto damaged{entry};
		damaged.set(key, value);
		CHECK_FALSE(snapshot::read_turntable_state(damaged).has_value());
		CHECK_FALSE(snapshot::take_refusals().empty());
	}
}

TEST_CASE("snapshot: a part of a model with a damaged motion is refused, the others stay")
{
	snapshot::model_state state;
	state.parts.emplace_back("ramie01", closing());
	state.parts.emplace_back("ramie02", closing());
	auto const good{through_text(state)};
	snapshot::take_refusals();
	std::vector<double> const numbers{snapshot::text_numbers(good.text("part0motion"))};
	REQUIRE(numbers.size() == 15);
	auto const with = [&numbers](std::size_t const Index, double const Value) {
		auto changed{numbers};
		changed[Index] = Value;
		return snapshot::numbers_text(changed);
	};
	for (auto const &motion : {std::string{}, std::string{"1,2,3"}, with(0, 4.0), with(0, 0.5), with(1, 1e30), with(5, std::numeric_limits<double>::infinity()),
	                           with(7, std::numeric_limits<double>::quiet_NaN())})
	{
		CAPTURE(motion);
		auto damaged{good};
		damaged.set("part0motion", motion);
		auto const read{snapshot::read_model_state(damaged)};
		REQUIRE(read.parts.size() == 1);
		CHECK(read.parts[0] == state.parts[1]);
		CHECK(snapshot::take_refusals().size() == 1);
	}
	auto nameless{good};
	nameless.set("part1", "");
	CHECK(snapshot::read_model_state(nameless).parts.size() == 1);
	// more parts than the entry can list
	auto many{good};
	many.set("parts", 1000000);
	CHECK(snapshot::read_model_state(many).parts.empty());
	CHECK(snapshot::take_refusals().size() == 2);
}
