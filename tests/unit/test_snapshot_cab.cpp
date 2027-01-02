#include "stdafx.h"
#include "doctest.h"

#include "simulation/simulationsnapshotcab.h"

#include <algorithm>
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
	state.blinds[1] = {0.25f, 0.f, 1.f};
	state.blinds[2] = {0.123456f};
	state.instruments = true;
	state.timetable = true;
	state.radio_volume = 0.375f;
	state.fm_power = true;
	state.fm_volume = 0.1f;
	state.fm_dial = 33.3f;
	state.measured_distance = 123.45f;
	state.measurement_press = 0.7f;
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

TEST_CASE("snapshot: the blinds of a cab without them, of an older file and damaged ones")
{
	// a vehicle without blinds: its entry is the same as before there were any
	auto const entry{through_text({})};
	CHECK(std::ranges::none_of(entry.fields, [](auto const &Field) { return Field.first.starts_with("blinds"); }));
	// without an entry the blinds stay as they are
	cab_state now;
	now.blinds[1] = {0.5f, 0.75f};
	CHECK(snapshot::read_cab(entry, now).blinds == now.blinds);
	CHECK(snapshot::take_refusals().empty());
	for (std::string const damaged : {"0.5,1.5", "-0.1", "0.5,x", "nan"})
	{
		CAPTURE(damaged);
		auto const read{snapshot::parse("snapshot 1 endsnapshot player ep07-424 blinds1 " + damaged + " endplayer")};
		REQUIRE(read.records.size() == 2);
		CHECK(snapshot::read_cab(read.records[1], now).blinds == now.blinds);
		CHECK(snapshot::take_refusals().size() == 1);
	}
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

TEST_CASE("snapshot: an AI driver is made only from an entry which tells what the driver does")
{
	auto const entry = [](std::string const &Fields) {
		auto const read{snapshot::parse("snapshot 1 endsnapshot driver ep07-424 " + Fields + " enddriver")};
		REQUIRE(read.problems.empty());
		REQUIRE(read.records.size() == 2);
		return read.records[1];
	};
	CHECK(snapshot::makes_ai_driver(entry("ai 1 orders 0,4,32 orderpos 2 flags 924454")));
	// past the last order, where the driver waits for the next ones; the top bit of the flags makes them negative
	CHECK(snapshot::makes_ai_driver(entry("ai 1 orders 0 orderpos 1 flags -2147483648")));
	// a player, or an entry which doesn't tell who drives
	CHECK_FALSE(snapshot::makes_ai_driver(entry("ai 0 orders 0,4,32 orderpos 2 flags 924454")));
	CHECK_FALSE(snapshot::makes_ai_driver(entry("orders 0,4,32 orderpos 2 flags 924454")));
	for (std::string const damaged : {"ai 1 orderpos 2 flags 924454", "ai 1 orders <> orderpos 0 flags 924454", "ai 1 orders 0,x,32 orderpos 2 flags 924454",
	                                  "ai 1 orders 0,4.5 orderpos 1 flags 924454", "ai 1 orders 0,-1 orderpos 1 flags 924454", "ai 1 orders 0,1024 orderpos 1 flags 924454",
	                                  "ai 1 orders 0,4,32 flags 924454", "ai 1 orders 0,4,32 orderpos 4 flags 924454", "ai 1 orders 0,4,32 orderpos -1 flags 924454",
	                                  "ai 1 orders 0,4,32 orderpos nan flags 924454", "ai 1 orders 0,4,32 orderpos 2", "ai 1 orders 0,4,32 orderpos 2 flags 1e30"})
	{
		CAPTURE(damaged);
		CHECK_FALSE(snapshot::makes_ai_driver(entry(damaged)));
	}
	// told of by the driver, once, as the entry is loaded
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

TEST_CASE("snapshot: the measurement of the length of the train goes on only when it was under way")
{
	auto state{at_night()};
	state.measured_distance.reset();
	state.measurement_press.reset();
	auto const off{through_text(state)};
	CHECK_FALSE(off.has("measureddistance"));
	CHECK_FALSE(off.has("measurementpress"));
	CHECK(snapshot::read_cab(off, {}) == state);
	// started just now: the train hasn't moved yet
	state.measured_distance = 0.f;
	CHECK(snapshot::read_cab(through_text(state), {}) == state);
	// the first press alone, waiting for the second one
	state.measured_distance.reset();
	state.measurement_press = 0.25f;
	CHECK(snapshot::read_cab(through_text(state), {}) == state);
	CHECK(snapshot::take_refusals().empty());
}

TEST_CASE("snapshot: a damaged measurement of the length of the train is off")
{
	auto const good{through_text(at_night())};
	for (std::string const damaged : {"-1", "nan", "1e9", "far"})
	{
		CAPTURE(damaged);
		auto entry{good};
		entry.set("measureddistance", damaged).set("measurementpress", damaged);
		auto expected{at_night()};
		expected.measured_distance.reset();
		expected.measurement_press.reset();
		CHECK(snapshot::read_cab(entry, {}) == expected);
		CHECK(snapshot::take_refusals().size() == 2);
	}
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
