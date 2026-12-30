#include "stdafx.h"
#include "doctest.h"

#include "simulation/simulationsnapshotcab.h"

#include <string>
#include <utility>

// the cab of the player in a simulation snapshot (simulation/simulationsnapshotcab.cpp), through the text of the file

namespace {

namespace snapshot = simulation::snapshot;

snapshot::record through_text(cab_state const &State)
{
	snapshot::document document;
	document.add("snapshot", "1");
	snapshot::set_cab(document.add("player", "EP07-424"), State);
	auto const read{snapshot::parse(snapshot::to_text(document))};
	REQUIRE(read.problems.empty());
	REQUIRE(read.records.size() == 2);
	return read.records[1];
}

cab_state at_night()
{
	cab_state state;
	state.lights[1] = {true, true};
	state.lights[2] = {false, true};
	state.instruments = true;
	state.timetable = true;
	state.radio_volume = 0.375f;
	state.fm_power = true;
	state.fm_volume = 0.1f;
	state.fm_dial = 33.3f;
	return state;
}

} // namespace

TEST_CASE("snapshot: the lights and the radio of the cab come back the same")
{
	auto const state{at_night()};
	auto const entry{through_text(state)};
	CHECK(entry.name == "EP07-424");
	CHECK(snapshot::read_cab(entry, {}) == state);
	// what the cab was just made with gives way to it, the lights lit as well
	cab_state lit;
	lit.lights[0].on = true;
	lit.desk = true;
	lit.radio_volume = 0.75f;
	CHECK(snapshot::read_cab(entry, lit) == state);
	CHECK(snapshot::take_refusals().empty());
}

TEST_CASE("snapshot: the AI goes on driving only the vehicle it drove")
{
	snapshot::document document;
	document.add("snapshot", "1");
	document.add("driver", "ep07-424").set("ai", true);
	document.add("driver", "en57-636ra").set("ai", false);
	document.add("driver", "sm42-001");
	document.add("driver", "sm42-002").set("ai", "maybe");
	document.add("player", "ep07-424");
	auto const read{snapshot::parse(snapshot::to_text(document))};
	REQUIRE(read.problems.empty());
	CHECK(snapshot::driven_by_ai(read, "ep07-424"));
	CHECK_FALSE(snapshot::driven_by_ai(read, "en57-636ra"));
	// a driver whose entry doesn't tell, or tells neither, and a vehicle with no driver: the player takes it over, as ever
	CHECK_FALSE(snapshot::driven_by_ai(read, "sm42-001"));
	CHECK_FALSE(snapshot::driven_by_ai(read, "sm42-002"));
	CHECK_FALSE(snapshot::driven_by_ai(read, "ep07-425"));
	CHECK(snapshot::take_refusals().empty());
}

TEST_CASE("snapshot: the free camera comes back where it was")
{
	snapshot::free_camera const camera{{-12345.678901234, 187.25, 1.0 / 3.0}, {-0.1f, 3.0415927f, 0.f}};
	snapshot::document document;
	document.add("snapshot", "1");
	snapshot::set_free_camera(document.add("camera", "free"), camera);
	auto const read{snapshot::parse(snapshot::to_text(document))};
	REQUIRE(read.problems.empty());
	CHECK(snapshot::read_free_camera(read) == camera);
	CHECK(snapshot::take_refusals().empty());
}

TEST_CASE("snapshot: without the whole place of the free camera there's none")
{
	// a file written before the camera was kept, and one with the player in a vehicle
	CHECK_FALSE(snapshot::read_free_camera(snapshot::parse("snapshot 1 endsnapshot player ep07-424 endplayer")).has_value());
	CHECK_FALSE(snapshot::read_free_camera(snapshot::parse("snapshot 1 endsnapshot camera free x 1 y 2 pitch 0 yaw 0 roll 0 endcamera")).has_value());
	CHECK(snapshot::take_refusals().empty());
	CHECK_FALSE(snapshot::read_free_camera(snapshot::parse("snapshot 1 endsnapshot camera free x 1 y nan z 3 pitch 0 yaw 0 roll 0 endcamera")).has_value());
	CHECK(snapshot::take_refusals().size() == 1);
}

TEST_CASE("snapshot: the receiver of the cab nobody tuned yet stays so")
{
	auto state{at_night()};
	state.fm_dial.reset();
	auto const entry{through_text(state)};
	CHECK_FALSE(entry.has("fmdial"));
	CHECK(snapshot::read_cab(entry, {}) == state);
}

TEST_CASE("snapshot: a file written before the cab was kept leaves it as it is")
{
	snapshot::record const entry{"player", "EP07-424"};
	auto const state{at_night()};
	CHECK(snapshot::read_cab(entry, state) == state);
	CHECK(snapshot::take_refusals().empty());
}

TEST_CASE("snapshot: a damaged value of the cab is refused, the others are taken")
{
	auto const state{at_night()};
	auto const good{through_text(state)};
	snapshot::take_refusals();
	cab_state now;
	now.radio_volume = 0.75f;
	for (auto const &[key, value] : {std::pair{"radiovolume", "1.5"}, std::pair{"radiovolume", "nan"}, std::pair{"radiovolume", "loud"}})
	{
		CAPTURE(value);
		auto damaged{good};
		damaged.set(key, std::string{value});
		auto expected{state};
		expected.radio_volume = now.radio_volume;
		CHECK(snapshot::read_cab(damaged, now) == expected);
		CHECK(snapshot::take_refusals().size() == 1);
	}
	auto dial{good};
	dial.set("fmdial", -1.f);
	CHECK_FALSE(snapshot::read_cab(dial, now).fm_dial.has_value());
	CHECK(snapshot::take_refusals().size() == 1);
}
