#include "stdafx.h"
#include "doctest.h"
#include "scratch.h"

#include "physics/bufferstop.h"
#include "simulation/simulationsnapshot.h"
#include "utilities/parser.h"
#include "world/JunctionSignals.h"
#include "world/RoadBusService.h"
#include "world/TrackBuckle.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <filesystem>
#include <format>
#include <fstream>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

// the text of a simulation snapshot (simulation/simulationsnapshot.cpp): entries written and read back, what the
// reader makes of a damaged file, the names of the things of the scenery, the couplings to change

namespace {

namespace snapshot = simulation::snapshot;

snapshot::document sample()
{
	snapshot::document document;
	document.add("snapshot", std::to_string(snapshot::format_version)).set("scenery", "td.scn").set("seed", 1234567890U).set("tracks", 812);
	document.add("time", "now").set("year", 2026).set("month", 11).set("day", 18).set("hour", 10).set("minute", 32).set("second", 15.125);
	document.add("memcell", "sem_a").set("text", "SetVelocity").set("value1", 40.0).set("value2", -1.0);
	document.add("memcell", "status").set("text", "").set("value1", 0.1).set("value2", 1e-300);
	document.add("switch", "#17").set("state", 1);
	document.add("event", "sem_a_s1").set("sibling", 0).set("delay", 12.5).set("activator", "EU07-424");
	return document;
}

} // namespace

TEST_CASE("snapshot: a document written and read back is the same, and so is its text")
{
	auto const document{sample()};
	auto const text{snapshot::to_text(document)};
	auto const read{snapshot::parse(text)};
	CHECK(read.problems.empty());
	CHECK(read.records == document.records);
	CHECK(snapshot::to_text(read) == text);
	CHECK(read.version() == snapshot::format_version);
	REQUIRE(read.header() != nullptr);
	CHECK(read.header()->text("scenery") == "td.scn");
	CHECK(read.header()->value("seed", 0U) == 1234567890U);
}

namespace {

// values of every kind put into the document, with a key given again and some looked for on the way
void fill(snapshot::document &Document)
{
	enum class few : unsigned char { none, some = 200 };
	auto &numbers{Document.add("vehicle", "a name")};
	numbers.set("yes", true).set("no", false).set("enum", few::some).set("letter", 'a').set("small", static_cast<signed char>(-3));
	numbers.set("least", std::numeric_limits<long long>::min()).set("most", std::numeric_limits<unsigned long long>::max()).set("short", static_cast<unsigned short>(65535));
	for (auto const value : {0.0, -0.0, 0.1, 1.0 / 3.0, -1e-300, 5e-324, 1e300, 1e16, 123456789.125, std::numeric_limits<double>::infinity(), -std::numeric_limits<double>::infinity(), std::nan("")})
	{
		auto const index{numbers.name.size()};
		numbers.set(std::format("double{}", index), value).set(std::format("float{}", index), static_cast<float>(value));
		numbers.name += 'x';
	}
	numbers.set_numbers("list", std::array{1.0, 0.1, -2.5e-9}).set_numbers("one", std::array{7.0}).set_numbers("nothing", {});
	auto &texts{Document.add("driver", "")};
	std::string const zero{"a\0b", 3};
	texts.set("empty", "").set("spaces", "two words").set("word", std::string{"enddriver"}).set("view", std::string_view{"quote\"inside"}).set("zero", zero).set("", "no key");
	// a key given again keeps its place, whatever its values are, and one which only starts alike is another
	texts.set("again", 1).set("agai", 2).set("again", "text").set_numbers("again", std::array{0.5, 2.0}).set("last", 1.5f);
	Document.add("memcell", "nothing in it");
	// what's looked for ends the gathering of what there is so far, and more can come after it
	auto &asked{Document.add("event", "e")};
	asked.set("at", 12.5).set("left", 3);
	CHECK(asked.value("at", 0.0) == 12.5);
	CHECK_FALSE(asked.has("sibling"));
	asked.set("sibling", 4).set("at", 13.5);
}

} // namespace

TEST_CASE("snapshot: the values put away while the state is gathered give the same text, byte for byte")
{
	snapshot::document plain;
	fill(plain);
	snapshot::document gathered;
	gathered.gathering = true;
	fill(gathered);
	// nothing is made into text yet
	CHECK(gathered.records.front().fields.empty());
	auto const text{snapshot::to_text(plain)};
	CHECK(snapshot::to_text(gathered) == text);
	CHECK(snapshot::to_text(gathered) == text);
	CHECK(gathered.records == plain.records);

	snapshot::document again;
	again.gathering = true;
	fill(again);
	CHECK(again.records == plain.records);
	auto const moved{std::move(again)};
	CHECK(snapshot::to_text(moved) == text);
	// a copy taken before the text is made has all of it
	snapshot::document copied;
	copied.gathering = true;
	fill(copied);
	auto const copy{copied};
	CHECK(snapshot::to_text(copied) == text);
	CHECK(snapshot::to_text(copy) == text);
}

TEST_CASE("snapshot: the values keep their case, their spaces and whatever else they hold")
{
	std::vector<std::string> const values{
	    "plain",
	    "MiXeD_Case",
	    "",
	    "<>",
	    "<",
	    "<<double",
	    "two words",
	    " leading and trailing ",
	    "semi;colon",
	    "quote\"inside",
	    "back\\slash",
	    "ends with backslash\\",
	    "not.a//comment",
	    "a /* b */ c",
	    "tab\there",
	    "line\nbreak",
	    "include",
	    "endmemcell",
	    "none",
	    "Nowa Wie\xc5\x9b",
	    "(p1)",
	    "#12",
	    "$name",
	};
	snapshot::document document;
	document.add("snapshot", "1");
	auto &entry{document.add("memcell", "cell with a space")};
	auto index{0};
	for (auto const &value : values)
		entry.set(std::format("key{}", index++), value);

	auto const text{snapshot::to_text(document)};
	auto const read{snapshot::parse(text)};
	CAPTURE(text);
	CHECK(read.problems.empty());
	REQUIRE(read.records.size() == 2);
	CHECK(read.records[1].name == "cell with a space");
	REQUIRE(read.records[1].fields.size() == values.size());
	index = 0;
	for (auto const &value : values)
	{
		CAPTURE(index);
		CHECK(read.records[1].fields[index].second == value);
		++index;
	}
	CHECK(snapshot::to_text(read) == text);
}

TEST_CASE("snapshot: numbers read back as the very same values")
{
	std::vector const values{
	    0.0,
	    -0.0,
	    1.0,
	    -1.0,
	    0.1,
	    1.0 / 3.0,
	    5.000000000000001,
	    123456789.123456789,
	    1e-300,
	    1e300,
	    std::numeric_limits<double>::min(),
	    std::numeric_limits<double>::max(),
	    std::numeric_limits<double>::denorm_min(),
	    std::numeric_limits<double>::epsilon(),
	    std::numeric_limits<double>::infinity(),
	    -std::numeric_limits<double>::infinity(),
	};
	for (auto const value : values)
	{
		auto const text{snapshot::number_text(value)};
		CAPTURE(text);
		auto const read{snapshot::text_number(text)};
		REQUIRE(read.has_value());
		CHECK(*read == value);
		CHECK(std::signbit(*read) == std::signbit(value));
	}
	auto const nan{snapshot::text_number(snapshot::number_text(std::nan("")))};
	REQUIRE(nan.has_value());
	CHECK(std::isnan(*nan));

	// single precision values are written as short as they can be, and read back the same
	for (auto const value : {0.1f, 1.435f, 3.4028235e38f, 1.17549435e-38f, -2.5f})
	{
		snapshot::record entry{"vehicle", "test"};
		entry.set("value", value);
		CAPTURE(entry.text("value"));
		CHECK(entry.value("value", 0.f) == value);
	}
	// whole numbers stay whole
	CHECK(snapshot::number_text(5.0) == "5");
	CHECK(snapshot::number_text(-120.0) == "-120");

	CHECK_FALSE(snapshot::text_number("").has_value());
	CHECK_FALSE(snapshot::text_number("abc").has_value());
	CHECK_FALSE(snapshot::text_number("12abc").has_value());
	CHECK_FALSE(snapshot::text_number("1 2").has_value());
	CHECK(snapshot::text_number("+2.5") == 2.5);
}

TEST_CASE("snapshot: an entry gives its values in the type asked for, and leaves alone what it doesn't have")
{
	snapshot::take_refusals();
	snapshot::record entry{"vehicle", "eu07-424"};
	entry.set("battery", true).set("mains", false).set("mainctrl", 12).set("pipe", 4.85).set("load", "coal").set("direction", -1);
	CHECK(entry.value("battery", false));
	CHECK_FALSE(entry.value("mains", true));
	CHECK(entry.value("mainctrl", 0) == 12);
	CHECK(entry.value("pipe", 0.0) == 4.85);
	CHECK(entry.text("load") == "coal");
	CHECK(entry.value("direction", 0) == -1);

	// a key the entry doesn't have
	auto untouched{7};
	CHECK_FALSE(entry.get("scndctrl", untouched));
	CHECK(untouched == 7);
	CHECK(entry.value("scndctrl", 3) == 3);
	CHECK(entry.text("destination", "none") == "none");
	// a value which isn't a number, asked for as one
	CHECK_FALSE(entry.get("load", untouched));
	CHECK(untouched == 7);
	CHECK(snapshot::take_refusals().size() == 1);

	// a key set again keeps its place
	entry.set("mains", true);
	CHECK(entry.fields[1].first == "mains");
	CHECK(entry.fields[1].second == "1");
	CHECK(entry.fields.size() == 6);

	enum class mode { off, on, automatic };
	entry.set("mode", mode::automatic);
	CHECK(entry.value("mode", mode::off) == mode::automatic);
}

TEST_CASE("snapshot: the reader says what's wrong with a damaged file and keeps what it could read")
{
	SUBCASE("no header")
	{
		auto const read{snapshot::parse("memcell a text x value1 1 value2 2 endmemcell")};
		CHECK(read.version() == 0);
		REQUIRE(read.problems.size() == 1);
		CHECK(read.problems[0].find("snapshot") != std::string::npos);
		CHECK(read.records.size() == 1);
	}
	SUBCASE("empty file")
	{
		auto const read{snapshot::parse("// nothing here\n")};
		CHECK(read.records.empty());
		CHECK(read.problems.size() == 1);
	}
	SUBCASE("cut in the middle of an entry")
	{
		auto const read{snapshot::parse("snapshot 1 scenery td.scn endsnapshot memcell a text x value1")};
		REQUIRE(read.records.size() == 2);
		CHECK(read.records[1].text("text") == "x");
		REQUIRE(read.problems.size() == 1);
		CHECK(read.problems[0].find("value1") != std::string::npos);
	}
	SUBCASE("entry not closed")
	{
		auto const read{snapshot::parse("snapshot 1 endsnapshot memcell a text x")};
		REQUIRE(read.problems.size() == 1);
		CHECK(read.problems[0].find("endmemcell") != std::string::npos);
	}
	SUBCASE("key without a value")
	{
		auto const read{snapshot::parse("snapshot 1 endsnapshot memcell a text endmemcell switch s state 1 endswitch")};
		REQUIRE(read.problems.size() == 1);
		// the entries after it are read all the same
		REQUIRE(read.records.size() == 3);
		CHECK(read.records[2].value("state", 0) == 1);
	}
	SUBCASE("newer version")
	{
		// it may hold a state this reader knows nothing of
		auto const read{snapshot::parse("snapshot 99 endsnapshot")};
		CHECK(read.version() == 99);
		REQUIRE(read.problems.size() == 1);
		CHECK(read.problems[0].find("version 99") != std::string::npos);
	}
	SUBCASE("missing file")
	{
		auto const read{snapshot::load("no/such/file.snapshot")};
		CHECK(read.records.empty());
		CHECK(read.problems.size() == 1);
	}
}

TEST_CASE("snapshot: entries and keys of a newer version pass through a reader which doesn't know them")
{
	auto const text{std::string{"snapshot 1 scenery td.scn endsnapshot\n"
	                            "hologram deck3 brightness 0.5 endhologram\n"
	                            "memcell a text x value1 1 value2 2 colour red endmemcell\n"}};
	auto const read{snapshot::parse(text)};
	CHECK(read.problems.empty());
	REQUIRE(read.records.size() == 3);
	CHECK(read.of("hologram").size() == 1);
	REQUIRE(read.find("memcell", "a") != nullptr);
	CHECK(read.find("memcell", "a")->text("colour") == "red");
	CHECK(read.find("memcell", "b") == nullptr);
	// comments, line breaks and the semicolons of the scenery files are all the same to the reader
	auto const loose{snapshot::parse("snapshot 1 scenery td.scn endsnapshot // header\n\n/* the cells */ memcell a\n\ttext x;\n value1 1 value2 2 colour red\nendmemcell")};
	CHECK(loose.problems.empty());
	REQUIRE(loose.records.size() == 2);
	CHECK(loose.records[1] == *read.find("memcell", "a"));
}

TEST_CASE("snapshot: a level crossing of a road comes back as its last look at the rails left it")
{
	snapshot::level_crossing const waiting{.closed = true, .hold = 3.8000000000000003, .look = 0.12, .seen = {{"EU07-424", 312.5}, {"#17", 330.25}}};
	SUBCASE("through the text of the file")
	{
		snapshot::document document;
		document.add("snapshot", "1").set("scenery", "td.scn");
		snapshot::set_level_crossing(document.add("levelcrossing", "autotest_crossing"), waiting);
		snapshot::set_level_crossing(document.add("levelcrossing", "open"), {.hold = -1234.5});
		auto const read{snapshot::parse(snapshot::to_text(document))};
		CHECK(read.problems.empty());
		REQUIRE(read.records.size() == 3);
		CHECK(snapshot::read_level_crossing(read.records[1]) == waiting);
		CHECK(snapshot::read_level_crossing(read.records[2]) == snapshot::level_crossing{.hold = -1234.5});
		CHECK(snapshot::take_refusals().empty());
	}
	SUBCASE("a time no crossing has isn't taken, nor is an entry without a word of it being closed")
	{
		for (auto const &[key, value] : {std::pair{"hold", "1e6"}, std::pair{"hold", "nan"}, std::pair{"look", "5"}, std::pair{"look", "soon"}, std::pair{"closed", "word"}})
		{
			CAPTURE(key);
			CAPTURE(value);
			snapshot::record entry{"levelcrossing", "autotest_crossing"};
			snapshot::set_level_crossing(entry, waiting);
			entry.set(key, std::string{value});
			CHECK_FALSE(snapshot::read_level_crossing(entry).has_value());
			CHECK_FALSE(snapshot::take_refusals().empty());
		}
		CHECK_FALSE(snapshot::read_level_crossing(snapshot::record{"levelcrossing", "autotest_crossing"}).has_value());
	}
	SUBCASE("a train at a place it can't be at is left out, and a count past the entry takes none")
	{
		snapshot::record entry{"levelcrossing", "autotest_crossing"};
		snapshot::set_level_crossing(entry, waiting);
		entry.set("seen1at", -5.0);
		auto const crossing{snapshot::read_level_crossing(entry)};
		REQUIRE(crossing.has_value());
		REQUIRE(crossing->seen.size() == 1);
		CHECK(crossing->seen.front().first == "#17");
		CHECK_FALSE(snapshot::take_refusals().empty());
		entry.set("seen", 1000000);
		auto const none{snapshot::read_level_crossing(entry)};
		REQUIRE(none.has_value());
		CHECK(none->seen.empty());
		CHECK_FALSE(snapshot::take_refusals().empty());
	}
}

TEST_CASE("snapshot: a point the cars of the roads appear at comes back with its cars and the time to the next one")
{
	snapshot::road_spawn const spawn{.timer = 12.300000000000001, .draws = 4000000000u, .cars = {{"spawn_5:8", 0.0}, {"spawn_5:3", 14.98}}};
	SUBCASE("through the text of the file")
	{
		snapshot::document document;
		document.add("snapshot", "1").set("scenery", "td.scn");
		snapshot::set_road_spawn(document.add("spawn", "spawn_5"), spawn);
		snapshot::set_road_spawn(document.add("spawn", "empty"), {});
		auto const read{snapshot::parse(snapshot::to_text(document))};
		CHECK(read.problems.empty());
		REQUIRE(read.records.size() == 3);
		CHECK(snapshot::read_road_spawn(read.records[1]) == spawn);
		CHECK(snapshot::read_road_spawn(read.records[2]) == snapshot::road_spawn{});
		CHECK(snapshot::take_refusals().empty());
	}
	SUBCASE("an entry with a number no point has isn't taken: the point starts anew")
	{
		for (auto const &[key, value] : {std::pair{"timer", "-1"}, std::pair{"timer", "nan"}, std::pair{"timer", "1e6"}, std::pair{"draws", "-3"}, std::pair{"cars", "1000000"},
		                                 std::pair{"car2standing", "600"}, std::pair{"car1standing", "soon"}})
		{
			CAPTURE(key);
			CAPTURE(value);
			snapshot::record entry{"spawn", "spawn_5"};
			snapshot::set_road_spawn(entry, spawn);
			entry.set(key, std::string{value});
			CHECK_FALSE(snapshot::read_road_spawn(entry).has_value());
			CHECK_FALSE(snapshot::take_refusals().empty());
		}
		CHECK_FALSE(snapshot::read_road_spawn(snapshot::record{"spawn", "spawn_5"}).has_value());
	}
}

TEST_CASE("snapshot: a state of another type of vehicle is told, but for one which isn't put back")
{
	snapshot::record entry{"vehicle", "autotest_cars:1"};
	entry.set("type", std::string{"dynamic/road/berliet/pr110"});
	CHECK_FALSE(snapshot::of_another_type(entry, "dynamic/road/berliet/pr110", false));
	CHECK(snapshot::of_another_type(entry, "dynamic/road/golf/golf", false));
	// a car waiting at its spawn point takes no state, so any will do
	CHECK_FALSE(snapshot::of_another_type(entry, "dynamic/road/golf/golf", true));
	// an entry without a type has none to compare
	CHECK_FALSE(snapshot::of_another_type(snapshot::record{"vehicle", "autotest_cars:1"}, "dynamic/road/golf/golf", false));
}

TEST_CASE("snapshot: a car of the road traffic is told by its key, or by the name of its spawn point")
{
	auto const isspawn = [](std::string_view const Name) { return Name == "spawn_5" || Name == "a:b"; };
	auto const told = [&isspawn](std::string_view const Name) { return snapshot::of_road_traffic(snapshot::record{"vehicle", Name}, isspawn); };
	// a snapshot which keeps it needs no point of the name
	snapshot::record kept{"vehicle", "gone:3"};
	CHECK_FALSE(snapshot::of_road_traffic(kept, isspawn));
	kept.set("traffic", true);
	CHECK(snapshot::of_road_traffic(kept, isspawn));
	// an older one
	CHECK(told("spawn_5:12"));
	CHECK(told("a:b:1"));
	CHECK_FALSE(told("spawn_6:12"));
	CHECK_FALSE(told("spawn_5"));
	CHECK_FALSE(told("spawn_5:"));
	CHECK_FALSE(told("spawn_5:12a"));
	CHECK_FALSE(told(":12"));
}

TEST_CASE("snapshot: what a junction keeps of a lane comes back, and a damaged entry leaves it as it was")
{
	junction_signals::LaneMemory const waiting{.velocity = 0.0, .sign = 1, .blocked = true, .stopped = true, .waited = 12.200000000000003};
	junction_signals::LaneMemory const going{.velocity = 0.0, .sign = 2, .alone = true, .committed = true, .idle = 0.4, .light = {.closed = false, .decided = true, .passing = true, .redTime = 1.2}};
	SUBCASE("through the text of the file, each lane under its own key")
	{
		snapshot::document document;
		document.add("snapshot", "1").set("scenery", "td.scn");
		auto &entry{document.add("junction", "autotest_junction")};
		snapshot::set_junction_lane(entry, 0, waiting);
		snapshot::set_junction_lane(entry, 1, going);
		snapshot::set_junction_lane(entry, 2, {});
		auto const read{snapshot::parse(snapshot::to_text(document))};
		CHECK(read.problems.empty());
		auto const *back{read.find("junction", "autotest_junction")};
		REQUIRE(back != nullptr);
		for (auto const &[lane, saved] : {std::pair{std::size_t{0}, waiting}, std::pair{std::size_t{1}, going}, std::pair{std::size_t{2}, junction_signals::LaneMemory{}}})
		{
			CAPTURE(lane);
			junction_signals::LaneMemory memory{.velocity = 30.0, .stopped = true, .waited = 5.0};
			REQUIRE(snapshot::read_junction_lane(*back, lane, memory));
			CHECK(memory == saved);
		}
		junction_signals::LaneMemory none{.waited = 5.0};
		CHECK_FALSE(snapshot::read_junction_lane(*back, 3, none));
		CHECK(none.waited == 5.0);
		CHECK(snapshot::take_refusals().empty());
	}
	SUBCASE("values which can't be ones of a lane are refused whole")
	{
		for (auto const *damaged : {"0,1,0", "0,3,0,1,0,1,12,0,0,0,0,0", "0,0.5,0,1,0,1,12,0,0,0,0,0", "-5,1,0,1,0,1,12,0,0,0,0,0", "1e9,1,0,1,0,1,12,0,0,0,0,0", "0,1,0,1,0,1,-12,0,0,0,0,0",
		                            "0,1,0,1,0,1,12,-1,0,0,0,0", "0,1,0,1,0,1,12,0,0,0,0,-1", "nan,1,0,1,0,1,12,0,0,0,0,0", "word"})
		{
			CAPTURE(damaged);
			snapshot::record entry{"junction", "autotest_junction"};
			entry.set("lane1", std::string{damaged});
			auto memory{waiting};
			CHECK_FALSE(snapshot::read_junction_lane(entry, 0, memory));
			CHECK(memory == waiting);
			CHECK_FALSE(snapshot::take_refusals().empty());
		}
	}
}

TEST_CASE("snapshot: a buffer stop a vehicle met comes back as it was left, one of an older snapshot as built")
{
	SUBCASE("a demolished stop and one in the middle of a hit, through the text of the file")
	{
		bufferstop::state demolished;
		demolished.crush = 0.62;
		demolished.demolished = true;
		demolished.climbed = true;
		demolished.peak_force = 3.4e6;
		bufferstop::state sliding;
		sliding.slid = 2.5;
		sliding.sliding = true;
		sliding.absorbed = 41.0e3;
		sliding.elastic.force = 120.0e3;
		sliding.elastic.deflection = 0.07;
		sliding.peak_force = 240.0e3;
		snapshot::document document;
		document.add("snapshot", "1").set("scenery", "td.scn");
		auto &entry{document.add("bufferstop", "autotest_stub")};
		snapshot::set_buffer_stop(entry, 0, sliding);
		snapshot::set_buffer_stop(entry, 1, demolished);
		auto const read{snapshot::parse(snapshot::to_text(document))};
		CHECK(read.problems.empty());
		auto const *back{read.find("bufferstop", "autotest_stub")};
		REQUIRE(back != nullptr);
		bufferstop::state first;
		bufferstop::state second;
		REQUIRE(snapshot::read_buffer_stop(*back, 0, first));
		REQUIRE(snapshot::read_buffer_stop(*back, 1, second));
		CHECK(first.slid == sliding.slid);
		CHECK(first.sliding);
		CHECK(first.absorbed == sliding.absorbed);
		CHECK(first.elastic.force == sliding.elastic.force);
		CHECK(first.elastic.deflection == sliding.elastic.deflection);
		CHECK_FALSE(first.spent());
		CHECK(second.crush == demolished.crush);
		CHECK(second.demolished);
		CHECK(second.climbed);
		CHECK_FALSE(second.overrun);
		CHECK(second.peak_force == demolished.peak_force);
		CHECK(second.spent());
	}
	SUBCASE("a stop no vehicle met has no key, as the snapshots before had it")
	{
		snapshot::record entry{"bufferstop", "#17"};
		snapshot::set_buffer_stop(entry, 0, {});
		snapshot::set_buffer_stop(entry, 1, {});
		CHECK(entry.fields.empty());
		bufferstop::state state;
		state.crush = 0.3;
		CHECK_FALSE(snapshot::read_buffer_stop(entry, 0, state));
		CHECK(state.crush == 0.3);
	}
	SUBCASE("damaged values are refused and told of, the stop left as built")
	{
		static_cast<void>(snapshot::take_refusals());
		auto const read{snapshot::parse("snapshot 1 endsnapshot bufferstop tor1 end1 0,0,0.5 end2 0,0,-0.5,0,0,0,0,0,0,0,0 endbufferstop")};
		REQUIRE(read.find("bufferstop", "tor1") != nullptr);
		bufferstop::state state;
		CHECK_FALSE(snapshot::read_buffer_stop(*read.find("bufferstop", "tor1"), 0, state));
		CHECK_FALSE(snapshot::read_buffer_stop(*read.find("bufferstop", "tor1"), 1, state));
		CHECK_FALSE(state.touched());
		CHECK(snapshot::take_refusals().size() == 2);
	}
	SUBCASE("the hit of an end of a vehicle under way, and a vehicle of an older snapshot in none")
	{
		snapshot::buffer_stop_hit hit;
		hit.track = "autotest_stub";
		hit.end = 1;
		hit.speed = 14.0;
		hit.worst = static_cast<int>(bufferstop::outcome::damaged);
		hit.crush = 0.12;
		hit.reported = true;
		hit.pending = true;
		snapshot::document document;
		document.add("snapshot", "1").set("scenery", "td.scn");
		auto &vehicle{document.add("vehicle", "autotest_off")};
		snapshot::set_buffer_stop_hit(vehicle, 0, hit);
		auto const read{snapshot::parse(snapshot::to_text(document))};
		auto const *back{read.find("vehicle", "autotest_off")};
		REQUIRE(back != nullptr);
		CHECK(snapshot::read_buffer_stop_hit(*back, 0) == hit);
		CHECK_FALSE(snapshot::read_buffer_stop_hit(*back, 1).has_value());
		static_cast<void>(snapshot::take_refusals());
		auto const damaged{snapshot::parse("snapshot 1 endsnapshot vehicle v bufferstop0 t bufferstop0hit 2,14,3,0,0,0 bufferstop1 t bufferstop1hit 1,14,9,0,0,0 endvehicle")};
		REQUIRE(damaged.find("vehicle", "v") != nullptr);
		CHECK_FALSE(snapshot::read_buffer_stop_hit(*damaged.find("vehicle", "v"), 0).has_value());
		CHECK_FALSE(snapshot::read_buffer_stop_hit(*damaged.find("vehicle", "v"), 1).has_value());
		CHECK(snapshot::take_refusals().size() == 2);
	}
}

TEST_CASE("snapshot: a switch run through comes back damaged, one of an older snapshot undamaged")
{
	SUBCASE("run through, its refused throw told in the log: both come back from the text of the file")
	{
		snapshot::document document;
		document.add("snapshot", "1").set("scenery", "td.scn");
		snapshot::set_switch_damage(document.add("switch", "zwr02").set("state", 1).set("velocity", -1.0), {true, true});
		auto const text{snapshot::to_text(document)};
		CHECK(text.find("runthrough 1") != std::string::npos);
		CHECK(text.find("runthroughtold 1") != std::string::npos);
		auto const read{snapshot::parse(text)};
		CHECK(read.problems.empty());
		REQUIRE(read.find("switch", "zwr02") != nullptr);
		CHECK(snapshot::read_switch_damage(*read.find("switch", "zwr02")) == snapshot::switch_damage{true, true});
		CHECK(read.find("switch", "zwr02")->value("state", 0) == 1);
	}
	SUBCASE("run through under monitor, a split on it told: told once, after the snapshot too")
	{
		snapshot::document document;
		document.add("snapshot", "1").set("scenery", "td.scn");
		snapshot::set_switch_damage(document.add("switch", "zwr02").set("state", 0), {true, false, true});
		auto const text{snapshot::to_text(document)};
		CHECK(text.find("runthroughsplittold 1") != std::string::npos);
		CHECK(text.find("runthroughtold") == std::string::npos);
		auto const read{snapshot::parse(text)};
		CHECK(read.problems.empty());
		REQUIRE(read.find("switch", "zwr02") != nullptr);
		CHECK(snapshot::read_switch_damage(*read.find("switch", "zwr02")) == snapshot::switch_damage{true, false, true});
	}
	SUBCASE("run through, no throw of it refused yet")
	{
		snapshot::record entry{"switch", "zwr02"};
		snapshot::set_switch_damage(entry, {true, false});
		CHECK(entry.has("runthrough"));
		CHECK_FALSE(entry.has("runthroughtold"));
		CHECK(snapshot::read_switch_damage(entry) == snapshot::switch_damage{true, false});
	}
	SUBCASE("a switch which wasn't run through has no keys for it, its entry as the snapshots before had it")
	{
		snapshot::record entry{"switch", "#17"};
		entry.set("state", 1);
		auto const before{entry};
		snapshot::set_switch_damage(entry, {});
		CHECK(entry == before);
		CHECK(snapshot::read_switch_damage(entry) == snapshot::switch_damage{});
	}
	SUBCASE("an older snapshot, without the keys: the switch comes back undamaged, nothing refused")
	{
		static_cast<void>(snapshot::take_refusals());
		auto const read{snapshot::parse("snapshot 1 scenery td.scn endsnapshot switch zwr02 state 1 velocity -1 endswitch")};
		CHECK(read.problems.empty());
		REQUIRE(read.find("switch", "zwr02") != nullptr);
		CHECK(snapshot::read_switch_damage(*read.find("switch", "zwr02")) == snapshot::switch_damage{});
		CHECK(snapshot::take_refusals().empty());
	}
	SUBCASE("a refusal told of a switch which wasn't run through is left out")
	{
		auto const read{snapshot::parse("snapshot 1 endsnapshot switch zwr02 state 0 runthrough 0 runthroughtold 1 endswitch")};
		REQUIRE(read.find("switch", "zwr02") != nullptr);
		CHECK(snapshot::read_switch_damage(*read.find("switch", "zwr02")) == snapshot::switch_damage{});
	}
	SUBCASE("a damaged value is refused and told of, the switch taken as undamaged")
	{
		static_cast<void>(snapshot::take_refusals());
		auto const read{snapshot::parse("snapshot 1 endsnapshot switch zwr02 state 0 runthrough yes endswitch")};
		REQUIRE(read.find("switch", "zwr02") != nullptr);
		CHECK(snapshot::read_switch_damage(*read.find("switch", "zwr02")) == snapshot::switch_damage{});
		auto const refusals{snapshot::take_refusals()};
		REQUIRE(refusals.size() == 1);
		CHECK(refusals.front().find("runthrough") != std::string::npos);
	}
}

TEST_CASE("snapshot: things of the scenery are named by their own names, or by their place in the table")
{
	CHECK(snapshot::reference("tor_12", 5, true) == "tor_12");
	// a name which doesn't lead to the thing, as a shared one or none at all
	CHECK(snapshot::reference("tor_12", 5, false) == "#5");
	CHECK(snapshot::reference("", 0, true) == "#0");
	// a name which reads as a place
	CHECK(snapshot::reference("#3", 9, true) == "#9");

	CHECK(snapshot::reference_index("#5") == 5U);
	CHECK(snapshot::reference_index("#0") == 0U);
	CHECK_FALSE(snapshot::reference_index("tor_12").has_value());
	CHECK_FALSE(snapshot::reference_index("#").has_value());
	CHECK_FALSE(snapshot::reference_index("#1a").has_value());
	CHECK_FALSE(snapshot::reference_index("").has_value());
}

TEST_CASE("snapshot: the hash of the names tells sceneries apart")
{
	auto const hash{[](std::vector<std::string> const &Names) {
		snapshot::name_hash result;
		for (auto const &name : Names)
			result.add(name);
		return result.text();
	}};
	CHECK(hash({"a", "b"}) == hash({"a", "b"}));
	CHECK(hash({"a", "b"}) != hash({"b", "a"}));
	CHECK(hash({"ab", "c"}) != hash({"a", "bc"}));
	CHECK(hash({"a"}) != hash({"a", ""}));
	CHECK(hash({}).size() == 16);
}

TEST_CASE("snapshot: the couplings of the scenery are changed into the ones of the snapshot")
{
	using link = snapshot::coupling_link;
	constexpr int full{3};
	std::vector<std::string> const present{"loco", "w1", "w2", "w3", "other"};

	SUBCASE("nothing to do when they agree, whichever end a link is given from")
	{
		std::vector<link> const current{{"loco", 1, "w1", 0, full}, {"w1", 1, "w2", 0, full}};
		std::vector<link> const wanted{{"loco", 0, "", 0, 0}, {"loco", 1, "w1", 0, full}, {"w1", 0, "loco", 1, full}, {"w1", 1, "w2", 0, full},
		                               {"w2", 0, "w1", 1, full}, {"w2", 1, "", 0, 0}};
		auto const plan{snapshot::plan_couplings(current, wanted, present)};
		CHECK(plan.part.empty());
		CHECK(plan.join.empty());
		CHECK(plan.change.empty());
		CHECK(plan.missing.empty());
	}
	SUBCASE("a wagon left behind is parted")
	{
		std::vector<link> const current{{"loco", 1, "w1", 0, full}, {"w1", 1, "w2", 0, full}};
		std::vector<link> const wanted{{"loco", 0, "", 0, 0}, {"loco", 1, "w1", 0, full}, {"w1", 0, "loco", 1, full}, {"w1", 1, "", 0, 0},
		                               {"w2", 0, "", 0, 0}, {"w2", 1, "", 0, 0}};
		auto const plan{snapshot::plan_couplings(current, wanted, present)};
		REQUIRE(plan.part.size() == 1);
		CHECK(plan.part[0] == link{"w1", 1, "w2", 0, full});
		CHECK(plan.join.empty());
	}
	SUBCASE("a wagon picked up is joined, once")
	{
		std::vector<link> const current{{"loco", 1, "w1", 0, full}};
		std::vector<link> const wanted{{"loco", 1, "w1", 0, full}, {"w1", 0, "loco", 1, full}, {"w1", 1, "w3", 1, 1}, {"w3", 1, "w1", 1, 1}, {"w3", 0, "", 0, 0}};
		auto const plan{snapshot::plan_couplings(current, wanted, present)};
		CHECK(plan.part.empty());
		REQUIRE(plan.join.size() == 1);
		CHECK(plan.join[0] == link{"w1", 1, "w3", 1, 1});
	}
	SUBCASE("a locomotive run round its train parts at one end and joins at the other")
	{
		std::vector<link> const current{{"loco", 1, "w1", 0, full}, {"w1", 1, "w2", 0, full}};
		std::vector<link> const wanted{{"loco", 0, "w2", 1, full}, {"loco", 1, "", 0, 0}, {"w1", 0, "", 0, 0}, {"w1", 1, "w2", 0, full},
		                               {"w2", 0, "w1", 1, full}, {"w2", 1, "loco", 0, full}};
		auto const plan{snapshot::plan_couplings(current, wanted, present)};
		REQUIRE(plan.part.size() == 1);
		CHECK(plan.part[0] == link{"loco", 1, "w1", 0, full});
		REQUIRE(plan.join.size() == 1);
		CHECK(plan.join[0] == link{"loco", 0, "w2", 1, full});
	}
	SUBCASE("hoses taken off change the coupling without parting it")
	{
		std::vector<link> const current{{"loco", 1, "w1", 0, full}};
		std::vector<link> const wanted{{"loco", 1, "w1", 0, 1}, {"w1", 0, "loco", 1, 1}};
		auto const plan{snapshot::plan_couplings(current, wanted, present)};
		CHECK(plan.part.empty());
		CHECK(plan.join.empty());
		REQUIRE(plan.change.size() == 1);
		CHECK(plan.change[0] == link{"loco", 1, "w1", 0, 1});
	}
	SUBCASE("a coupler taken by a vehicle the snapshot doesn't know is freed for the one it wants there")
	{
		std::vector<link> const current{{"other", 1, "w1", 0, full}};
		std::vector<link> const wanted{{"loco", 1, "w1", 0, full}, {"w1", 0, "loco", 1, full}};
		auto const plan{snapshot::plan_couplings(current, wanted, present)};
		REQUIRE(plan.part.size() == 1);
		CHECK(plan.part[0] == link{"other", 1, "w1", 0, full});
		REQUIRE(plan.join.size() == 1);
	}
	SUBCASE("couplings between vehicles the snapshot doesn't know stay")
	{
		std::vector<link> const current{{"other", 1, "w3", 0, full}, {"loco", 1, "w1", 0, full}};
		std::vector<link> const wanted{{"loco", 1, "w1", 0, full}, {"w1", 0, "loco", 1, full}};
		auto const plan{snapshot::plan_couplings(current, wanted, present)};
		CHECK(plan.part.empty());
		CHECK(plan.join.empty());
	}
	SUBCASE("a vehicle the scenery no longer has can't be coupled to")
	{
		std::vector<link> const current{{"loco", 1, "w1", 0, full}};
		std::vector<link> const wanted{{"loco", 1, "gone", 0, full}, {"gone", 0, "loco", 1, full}, {"w1", 0, "", 0, 0}};
		auto const plan{snapshot::plan_couplings(current, wanted, present)};
		REQUIRE(plan.part.size() == 1);
		CHECK(plan.join.empty());
		REQUIRE(plan.missing.size() == 1);
		CHECK(plan.missing[0].other == "gone");
	}
	SUBCASE("a vehicle which stays where the scenery put it is parted from the ones put where the snapshot has them")
	{
		// w1 couldn't be put where the snapshot has it: it's left out of Present, and its entry out of Wanted
		std::vector<std::string> const placed{"loco", "w2", "w3", "other"};
		std::vector<link> const current{{"loco", 1, "w1", 0, full}, {"w1", 1, "w2", 0, full}};
		std::vector<link> const wanted{{"loco", 0, "", 0, 0}, {"loco", 1, "w1", 0, full}, {"w2", 0, "w1", 1, full}, {"w2", 1, "", 0, 0}};
		auto const plan{snapshot::plan_couplings(current, wanted, placed)};
		REQUIRE(plan.part.size() == 2);
		CHECK(plan.part[0] == link{"loco", 1, "w1", 0, full});
		CHECK(plan.part[1] == link{"w1", 1, "w2", 0, full});
		CHECK(plan.join.empty());
		CHECK(plan.change.empty());
		CHECK(plan.missing.size() == 2);
	}
	SUBCASE("a vehicle which stays where the scenery put it keeps the vehicles the snapshot doesn't know")
	{
		std::vector<std::string> const placed{"loco", "w2", "w3", "other"};
		std::vector<link> const current{{"other", 1, "w1", 0, full}, {"loco", 1, "w2", 0, full}};
		std::vector<link> const wanted{{"loco", 1, "w2", 0, full}, {"w2", 0, "loco", 1, full}};
		auto const plan{snapshot::plan_couplings(current, wanted, placed)};
		CHECK(plan.part.empty());
		CHECK(plan.join.empty());
		CHECK(plan.missing.empty());
	}
}

TEST_CASE("snapshot: the command line says which snapshot to load and when to take others")
{
	auto const parse{[](std::vector<char const *> Arguments) {
		Arguments.insert(Arguments.begin(), "eu07");
		return snapshot::parse_command_line(Arguments);
	}};
	SUBCASE("none asked for")
	{
		auto const line{parse({"-s", "td.scn", "--test"})};
		CHECK(line.load.empty());
		CHECK(line.saves.empty());
		CHECK(line.error.empty());
	}
	SUBCASE("one to load, two to take")
	{
		auto const line{parse({"--test", "-s", "td.scn", "--load-snapshot", "saves/a.snapshot", "--snapshot-at", "120", "b.snapshot", "--snapshot-at", "60.5", "c.snapshot"})};
		CHECK(line.error.empty());
		CHECK(line.load == "saves/a.snapshot");
		REQUIRE(line.saves.size() == 2);
		CHECK(line.saves[0].time == 120.0);
		CHECK(line.saves[0].file == "b.snapshot");
		CHECK(line.saves[1].time == 60.5);
		CHECK(line.saves[1].file == "c.snapshot");
	}
	SUBCASE("the values of other options aren't taken for options")
	{
		auto const line{parse({"-s", "--load-snapshot", "-v", "--snapshot-at", "-ini", "--load-snapshot", "--test-timeout", "--snapshot-at"})};
		CHECK(line.load.empty());
		CHECK(line.saves.empty());
		CHECK(line.error.empty());
	}
	SUBCASE("a file name is missing")
	{
		CHECK_FALSE(parse({"--load-snapshot"}).error.empty());
		CHECK_FALSE(parse({"--snapshot-at", "60"}).error.empty());
		CHECK_FALSE(parse({"--snapshot-at"}).error.empty());
	}
	SUBCASE("the time isn't a number of seconds")
	{
		CHECK_FALSE(parse({"--snapshot-at", "soon", "a.snapshot"}).error.empty());
		CHECK_FALSE(parse({"--snapshot-at", "-5", "a.snapshot"}).error.empty());
		CHECK_FALSE(parse({"--snapshot-at", "nan", "a.snapshot"}).error.empty());
		CHECK(parse({"--snapshot-at", "0", "a.snapshot"}).error.empty());
	}
	SUBCASE("how many values the options of the simulator take")
	{
		CHECK(snapshot::option_value_count("-s") == 1);
		CHECK(snapshot::option_value_count("--load-snapshot") == 1);
		CHECK(snapshot::option_value_count("--snapshot-at") == 2);
		CHECK(snapshot::option_value_count("--test") == 0);
		CHECK(snapshot::option_value_count("td.scn") == 0);
	}
}

namespace {

// whether one of the refusals told of names the key
bool refused(std::vector<std::string> const &Refusals, std::string_view const Key)
{
	return std::ranges::any_of(Refusals, [&](std::string_view const Line) { return Line.find(Key) != std::string_view::npos; });
}

// a vehicle entry with the couplings given as text, as a damaged file can have them
snapshot::record coupled(std::string const &Name, std::string const &End, std::string const &Flags)
{
	snapshot::record entry{"vehicle", Name};
	entry.fields.emplace_back("coupler0", "other");
	entry.fields.emplace_back("coupler0end", End);
	entry.fields.emplace_back("coupler0flags", Flags);
	return entry;
}

std::string file_text(std::filesystem::path const &File)
{
	std::ifstream input{File, std::ios::binary};
	std::ostringstream text;
	text << input.rdbuf();
	return text.str();
}

} // namespace

TEST_CASE("snapshot: a value out of the range of what it's read into is refused and told of")
{
	snapshot::take_refusals();
	snapshot::record entry{"vehicle", "eu07-424"};
	entry.fields = {{"huge", "1e18"}, {"nan", "nan"}, {"fraction", "2.5"}, {"negative", "-1"}, {"inf", "inf"}, {"big", "1e300"}, {"three", "3"}};

	SUBCASE("a whole number has to be whole and fit its type")
	{
		auto number{7};
		CHECK_FALSE(entry.get("huge", number));
		CHECK_FALSE(entry.get("nan", number));
		CHECK_FALSE(entry.get("fraction", number));
		CHECK_FALSE(entry.get("inf", number));
		CHECK(number == 7);
		std::size_t count{7};
		CHECK_FALSE(entry.get("negative", count));
		CHECK(count == 7);
		CHECK(entry.get("huge", count));
		CHECK(count == 1000000000000000000ULL);
		auto flag{false};
		CHECK_FALSE(entry.get("nan", flag));
		enum class mode { off, on };
		auto setting{mode::off};
		CHECK_FALSE(entry.get("huge", setting));
		CHECK(setting == mode::off);
		auto const refusals{snapshot::take_refusals()};
		CHECK(refusals.size() == 7);
		CHECK(refused(refusals, "huge \"1e18\""));
		CHECK(refused(refusals, "eu07-424"));
	}
	SUBCASE("a measure has to be finite, and not more than its type holds")
	{
		auto value{2.0};
		CHECK_FALSE(entry.get("nan", value));
		CHECK_FALSE(entry.get("inf", value));
		CHECK_FALSE(entry.get_clamped("inf", value, 0.0, 1.0));
		CHECK(value == 2.0);
		CHECK(entry.get("big", value));
		CHECK(value == 1e300);
		auto single{1.f};
		CHECK_FALSE(entry.get("nan", single));
		CHECK_FALSE(entry.get("big", single));
		CHECK(single == 1.f);
		CHECK(snapshot::take_refusals().size() == 5);
	}
	SUBCASE("a list with something else in it than finite numbers is refused whole")
	{
		entry.set("good", "1,-2.5,3").set("lone", "4").set("empty", "").set("hasnan", "1,nan,3").set("hasinf", "1,2,-inf").set("word", "1,x,3").set("gap", "1,,3");
		CHECK(entry.numbers("good") == std::vector<double>{1.0, -2.5, 3.0});
		CHECK(entry.numbers("lone") == std::vector<double>{4.0});
		CHECK(entry.numbers("empty").empty());
		CHECK(entry.numbers("notthere").empty());
		CHECK(snapshot::take_refusals().empty());
		for (auto const *key : {"hasnan", "hasinf", "word", "gap"})
		{
			CAPTURE(key);
			CHECK(entry.numbers(key).empty());
			auto const refusals{snapshot::take_refusals()};
			REQUIRE(refusals.size() == 1);
			CHECK(refused(refusals, key));
		}
	}
	SUBCASE("a value which has to be in a range")
	{
		auto end{0};
		CHECK_FALSE(entry.get("three", end, 0, 1));
		CHECK(end == 0);
		auto measure{0.5};
		CHECK_FALSE(entry.get("nan", measure, 0.0, 1.0));
		// an infinity is taken where the range ends with it: some measures of a driver without a train are infinite
		auto endless{0.5};
		CHECK(entry.get("inf", endless, -HUGE_VAL, HUGE_VAL));
		CHECK(std::isinf(endless));
		CHECK(measure == 0.5);
		CHECK(entry.value("three", -1, 0, 1) == -1);
		CHECK(entry.value("three", -1, 0, 5) == 3);
		auto const refusals{snapshot::take_refusals()};
		REQUIRE(refusals.size() == 3);
		CHECK(refused(refusals, "0 .. 1"));
	}
	SUBCASE("a value brought into its range")
	{
		auto position{0};
		CHECK(entry.get_clamped("three", position, 0, 2));
		CHECK(position == 2);
		CHECK(entry.get_clamped("negative", position, 0, 2));
		CHECK(position == 0);
		CHECK_FALSE(entry.get_clamped("huge", position, 0, 2));
		CHECK(position == 0);
		auto const refusals{snapshot::take_refusals()};
		REQUIRE(refusals.size() == 3);
		CHECK(refused(refusals, "2 is taken"));
	}
	SUBCASE("a number of a list as a whole number")
	{
		CHECK(snapshot::whole_number(3.0, 0, 5) == 3);
		CHECK_FALSE(snapshot::whole_number(3.5, 0, 5).has_value());
		CHECK_FALSE(snapshot::whole_number(6.0, 0, 5).has_value());
		CHECK_FALSE(snapshot::whole_number(std::nan(""), 0, 5).has_value());
		CHECK_FALSE(snapshot::whole_number(1e18, std::numeric_limits<int>::min(), std::numeric_limits<int>::max()).has_value());
	}
	SUBCASE("a great many refusals are counted, not listed")
	{
		for (auto index{0}; index < 150; ++index)
			entry.refuse("huge", "a test");
		auto const refusals{snapshot::take_refusals()};
		REQUIRE(refusals.size() == 101);
		CHECK(refusals.back() == "and 50 more values refused");
		CHECK(snapshot::take_refusals().empty());
	}
}

TEST_CASE("snapshot: the couplings of a damaged file are refused where they'd point past a vehicle's couplers")
{
	snapshot::take_refusals();
	std::vector const entries{
	    coupled("end3", "3", "3"),        // past the two couplers: an index past the array of them
	    coupled("end2", "2", "3"),        // the same
	    coupled("endminus", "-1", "3"),   //
	    coupled("endnan", "nan", "3"),    //
	    coupled("endhuge", "1e18", "3"),  //
	    coupled("endhalf", "0.5", "3"),   //
	    coupled("flagsbig", "1", "4096"), // not a flag of the couplings
	    coupled("flagsminus", "1", "-1"), //
	    coupled("good", "1", "3"),        // the one which stays
	};
	std::vector<snapshot::record const *> pointers;
	for (auto const &entry : entries)
		pointers.emplace_back(&entry);
	auto const links{snapshot::read_couplings(pointers)};
	REQUIRE(links.size() == 1);
	CHECK(links[0] == snapshot::coupling_link{"good", 0, "other", 1, 3});
	auto const refusals{snapshot::take_refusals()};
	CHECK(refusals.size() == 8);
	CHECK(refused(refusals, "end3"));
	CHECK(refused(refusals, "flagsbig"));
}

TEST_CASE("snapshot: couplings which would close a ring of vehicles are refused")
{
	using link = snapshot::coupling_link;
	std::vector<std::string> const present{"a", "b", "c"};
	SUBCASE("two vehicles coupled at both ends")
	{
		std::vector<link> const wanted{{"a", 1, "b", 0, 3}, {"b", 1, "a", 0, 3}};
		auto const plan{snapshot::plan_couplings({}, wanted, present)};
		CHECK(plan.join.size() == 1);
		REQUIRE(plan.refused.size() == 1);
		CHECK(plan.refused[0] == link{"b", 1, "a", 0, 3});
	}
	SUBCASE("a vehicle coupled to itself")
	{
		auto const plan{snapshot::plan_couplings({}, {{"a", 0, "a", 1, 3}}, present)};
		CHECK(plan.join.empty());
		CHECK(plan.refused.size() == 1);
	}
	SUBCASE("the last of a consist the scenery made to its first")
	{
		std::vector<link> const current{{"a", 1, "b", 0, 3}, {"b", 1, "c", 0, 3}};
		auto const plan{snapshot::plan_couplings(current, {{"c", 1, "a", 0, 3}}, present)};
		CHECK(plan.join.empty());
		CHECK(plan.refused.size() == 1);
	}
	SUBCASE("a consist turned round is no ring: the old link is parted first")
	{
		std::vector<link> const current{{"a", 1, "b", 0, 3}};
		std::vector<link> const wanted{{"a", 0, "b", 1, 3}, {"a", 1, "", 0, 0}, {"b", 0, "", 0, 0}};
		auto const plan{snapshot::plan_couplings(current, wanted, present)};
		CHECK(plan.part.size() == 1);
		CHECK(plan.join.size() == 1);
		CHECK(plan.refused.empty());
	}
}

TEST_CASE("snapshot: counts and indices of a damaged file stay within what the entry holds")
{
	snapshot::take_refusals();
	snapshot::record entry{"driver", "eu07-424"};
	entry.fields = {{"table", "3"}, {"p0", "x"}, {"p1", "x"}, {"p2", "x"}, {"semnext", "2"}, {"semnextstop", "3"}};
	SUBCASE("a count of what the entry lists")
	{
		CHECK(snapshot::read_count(entry, "table") == 3u);
		for (auto const *value : {"1e18", "-1", "nan", "inf", "2.5", "7", "huge"})
		{
			CAPTURE(value);
			entry.fields[0].second = value;
			CHECK_FALSE(snapshot::read_count(entry, "table").has_value());
		}
		// the count can't be past the keys of the entry
		entry.fields[0].second = "6";
		CHECK(snapshot::read_count(entry, "table") == 6u);
		CHECK_FALSE(snapshot::read_count(entry, "limits").has_value());
		CHECK(snapshot::take_refusals().size() == 7);
	}
	SUBCASE("an index into a table")
	{
		CHECK(snapshot::read_index(entry, "semnext", 3) == 2u);
		CHECK_FALSE(snapshot::read_index(entry, "semnextstop", 3).has_value());
		CHECK_FALSE(snapshot::read_index(entry, "semnext", 0).has_value());
		CHECK_FALSE(snapshot::read_index(entry, "absent", 3).has_value());
		auto const refusals{snapshot::take_refusals()};
		REQUIRE(refusals.size() == 2);
		CHECK(refused(refusals, "past the end"));
	}
}

TEST_CASE("snapshot: a damaged file isn't put over the scenery unless that's forced")
{
	auto document{sample()};
	document.records.front().set("entries", document.records.size());
	auto const text{snapshot::to_text(document)};
	SUBCASE("a whole file is used")
	{
		auto const read{snapshot::parse(text)};
		CHECK(read.problems.empty());
		CHECK(snapshot::accepted(read, false));
	}
	SUBCASE("a file cut in the middle of an entry")
	{
		auto const read{snapshot::parse(text.substr(0, text.find("endmemcell")))};
		CHECK_FALSE(read.problems.empty());
		CHECK_FALSE(snapshot::accepted(read, false));
		CHECK(snapshot::accepted(read, true));
		// what could be read is there for --load-snapshot-force
		CHECK(read.find("memcell", "sem_a") != nullptr);
	}
	SUBCASE("a file cut between two entries, which reads without a fault but for the count of its header")
	{
		auto const read{snapshot::parse(text.substr(0, text.find("switch")))};
		REQUIRE(read.problems.size() == 1);
		CHECK(read.problems[0].find("cut short") != std::string::npos);
		CHECK_FALSE(snapshot::accepted(read, false));
		CHECK(snapshot::accepted(read, true));
	}
	SUBCASE("a file without a header isn't a snapshot, forced or not")
	{
		auto const read{snapshot::parse("memcell a text x endmemcell")};
		CHECK_FALSE(snapshot::accepted(read, false));
		CHECK_FALSE(snapshot::accepted(read, true));
		CHECK_FALSE(snapshot::accepted(snapshot::load("no/such/file.snapshot"), true));
	}
	SUBCASE("a file of an older version is used")
	{
		auto const read{snapshot::parse("snapshot 1 endsnapshot memcell a text x endmemcell")};
		CHECK(read.problems.empty());
		REQUIRE(read.warnings.size() == 1);
		CHECK(read.warnings[0].find("version 1") != std::string::npos);
		CHECK(snapshot::accepted(read, false));
		CHECK(snapshot::parse(text).warnings.empty());
	}
	SUBCASE("a file of a newer version is used only when it's forced, for what it holds that's known")
	{
		auto const read{snapshot::parse(std::format("snapshot {} endsnapshot memcell a text x endmemcell", snapshot::format_version + 1))};
		CHECK_FALSE(snapshot::accepted(read, false));
		CHECK(snapshot::accepted(read, true));
		CHECK(read.find("memcell", "a") != nullptr);
	}
	SUBCASE("the switch which forces it, beside the file to load")
	{
		std::vector<char const *> const arguments{"eu07", "--load-snapshot", "a.snapshot", "--load-snapshot-force"};
		auto const line{snapshot::parse_command_line(arguments)};
		CHECK(line.error.empty());
		CHECK(line.load == "a.snapshot");
		CHECK(line.force);
		CHECK(snapshot::option_value_count("--load-snapshot-force") == 0);
		std::vector<char const *> const plain{"eu07", "--load-snapshot", "a.snapshot"};
		CHECK_FALSE(snapshot::parse_command_line(plain).force);
	}
}

TEST_CASE("snapshot: a file is written whole or not at all")
{
	test::scratch_folder const scratch{"snapshot_write"};
	auto const &folder{scratch.root()};
	auto const file{folder / "state.snapshot"};
	auto const temporary{folder / "state.snapshot.tmp"};
	auto const document{sample()};

	// a new file
	CHECK(snapshot::write_file(file.string(), document).empty());
	CHECK(file_text(file) == snapshot::to_text(document));
	CHECK_FALSE(std::filesystem::exists(temporary));
	// one written over another
	auto other{sample()};
	other.add("memcell", "more").set("text", "x");
	CHECK(snapshot::write_file(file.string(), other).empty());
	CHECK(file_text(file) == snapshot::to_text(other));
	CHECK_FALSE(std::filesystem::exists(temporary));

	SUBCASE("the stream fails half way: the file stays as it was, and nothing's left beside it")
	{
		auto const error{snapshot::write_file(file.string(), [](std::ostream &Output) {
			Output << "snapshot 1 scenery td.scn endsnapshot\nmemcell a te";
			Output.setstate(std::ios::badbit);
		})};
		CHECK_FALSE(error.empty());
		CHECK(file_text(file) == snapshot::to_text(other));
		CHECK_FALSE(std::filesystem::exists(temporary));
	}
	SUBCASE("an exception ends the writing: it gets to the caller, the file stays as it was, and nothing's left beside it")
	{
		CHECK_THROWS_AS(snapshot::write_file(file.string(),
		                                     [](std::ostream &Output) {
			                                     Output << "snapshot 1 scenery td.scn endsnapshot\nmemcell a te";
			                                     throw std::runtime_error{"out of memory"};
		                                     }),
		                std::runtime_error);
		CHECK(file_text(file) == snapshot::to_text(other));
		CHECK_FALSE(std::filesystem::exists(temporary));
	}
	SUBCASE("the file can't be made at all: the old one stays")
	{
		std::filesystem::create_directory(temporary);
		CHECK_FALSE(snapshot::write_file(file.string(), document).empty());
		CHECK(file_text(file) == snapshot::to_text(other));
		std::filesystem::remove(temporary);
	}
	SUBCASE("a folder which isn't there")
	{
		CHECK_FALSE(snapshot::write_file((folder / "no" / "such.snapshot").string(), document).empty());
		CHECK_FALSE(std::filesystem::exists(folder / "no"));
	}
}

TEST_CASE("snapshot: a vehicle put further than a metre from the place in the world its entry gives isn't where it was")
{
	snapshot::record entry{"vehicle", "eu07-424"};
	entry.set("x", 1200.5).set("y", 3.25).set("z", -840.0);
	CHECK(snapshot::placed_where_saved(entry, 1200.5, 3.25, -840.0));
	CHECK(snapshot::placed_where_saved(entry, 1201.0, 3.25, -840.5));
	// a track named "#12" which is another one after a track was added before it in the scenery
	CHECK_FALSE(snapshot::placed_where_saved(entry, 1202.0, 3.25, -840.0));
	CHECK_FALSE(snapshot::placed_where_saved(entry, 1200.5, 3.25, -2840.0));
	CHECK_FALSE(snapshot::placed_where_saved(entry, std::nan(""), 3.25, -840.0));
	// an entry which doesn't say where it is can't tell
	snapshot::record unsaid{"vehicle", "eu07-424"};
	CHECK(snapshot::placed_where_saved(unsaid, 0.0, 0.0, 0.0));
	unsaid.set("x", 1.0).set("y", 2.0);
	CHECK(snapshot::placed_where_saved(unsaid, 500.0, 0.0, 0.0));
	// one whose place isn't made of numbers isn't taken at its word
	for (auto const *damaged : {"nan", "inf", "x"})
	{
		snapshot::record broken{"vehicle", "eu07-424"};
		broken.set("x", 1.0).set("y", 2.0).set("z", damaged);
		CHECK_FALSE(snapshot::placed_where_saved(broken, 1.0, 2.0, 0.0));
	}
	CHECK(snapshot::take_refusals().size() == 3);
}

TEST_CASE("snapshot: the fingerprint of a changed scenery says what changed")
{
	snapshot::record saved{"snapshot", "1"};
	saved.set("scenery", "td.scn").set("tracks", 812).set("events", 300).set("names", "0123456789abcdef");
	snapshot::record now;
	now.set("tracks", 812).set("events", 300).set("names", "0123456789abcdef");
	CHECK(snapshot::fingerprint_changes(saved, now).empty());
	// a track added to the scenery
	now.set("tracks", 813).set("names", "fedcba9876543210");
	CHECK(snapshot::fingerprint_changes(saved, now) == "tracks 813 (snapshot 812), names fedcba9876543210 (snapshot 0123456789abcdef)");
	// a snapshot which doesn't say goes by what it says
	snapshot::record older{"snapshot", "1"};
	CHECK(snapshot::fingerprint_changes(older, now).empty());
}

TEST_CASE("snapshot: the time the frames of the simulation hadn't run yet goes into the header and comes back as it was")
{
	snapshot::take_refusals();
	// physics.fixedstep: a drawn frame of 30 ms leaves 10 ms of every other one to the next one, in frames of 20 ms
	snapshot::document document;
	snapshot::set_frame_leftover(document.add("snapshot", "1").set("timer", 60.02), 0.01);
	auto const read{snapshot::parse(snapshot::to_text(document))};
	REQUIRE(read.header() != nullptr);
	CHECK(snapshot::frame_leftover(*read.header()) == 0.01);
	// a snapshot taken by a simulator which didn't keep it, or without physics.fixedstep, goes on from a whole frame
	snapshot::record older{"snapshot", "1"};
	CHECK(snapshot::frame_leftover(older) == 0.0);
	CHECK(snapshot::take_refusals().empty());
	// what can't be one is refused, and the run goes on from a whole frame
	for (std::string_view const damaged : {"-0.01", "nan", "1e9", "inf", "x"})
	{
		snapshot::record header{"snapshot", "1"};
		header.fields = {{"frameleftover", std::string{damaged}}};
		CHECK(snapshot::frame_leftover(header) == 0.0);
		CHECK(snapshot::take_refusals().size() == 1);
	}
}

TEST_CASE("snapshot: the regions loaded after the start go into the header and come back in their groups and order")
{
	std::vector<std::vector<std::uint64_t>> const groups{{0x2a00000000000001ULL, 0x2a00000000000002ULL}, {0x1f}, {0x2a00000000000003ULL}};
	auto const text{snapshot::region_groups_text(groups)};
	CHECK(text == "start|2a00000000000001,2a00000000000002|1f|2a00000000000003");
	CHECK(snapshot::region_groups(text) == groups);
	// a session loaded by regions which loaded none later
	CHECK(snapshot::region_groups_text({}) == "start");
	REQUIRE(snapshot::region_groups("start").has_value());
	CHECK(snapshot::region_groups("start")->empty());
	// the text goes through the file as a plain token
	snapshot::document document;
	document.add("snapshot", "1").set("regions", text);
	auto const read{snapshot::parse(snapshot::to_text(document))};
	REQUIRE(read.header() != nullptr);
	CHECK(read.header()->text("regions") == text);
	// what isn't such a list
	for (std::string_view const damaged : {"", "1f", "start|", "start||1f", "start|1f,", "start|,1f", "start|xyz", "start|1f;2a", "begin|1f"})
		CHECK_FALSE(snapshot::region_groups(damaged).has_value());
}

TEST_CASE("snapshot: the flank contacts going on come back, a vehicle of an older snapshot is in none")
{
	snapshot::flank_contact const into{"ET41-001", 1.25, 0.0, 0.375, 1.5e6, 1.3125, 0.5};
	snapshot::flank_contact const along{"#12", 0.0, 0.0, 0.0625, 0.25e6, 0.25, 0.75};
	SUBCASE("two contacts of a vehicle: they come back from the text of the file the very same")
	{
		snapshot::document document;
		document.add("snapshot", "1").set("scenery", "td.scn");
		auto &entry{document.add("vehicle", "EN57-1001").set("track0", "tor_12").set("at0", 12.5)};
		snapshot::set_flank_contacts(entry, {into, along});
		auto const text{snapshot::to_text(document)};
		CHECK(text.find("flankcontacts 2") != std::string::npos);
		CHECK(text.find("flankcontact0 ET41-001") != std::string::npos);
		static_cast<void>(snapshot::take_refusals());
		auto const read{snapshot::parse(text)};
		CHECK(read.problems.empty());
		REQUIRE(read.find("vehicle", "EN57-1001") != nullptr);
		CHECK(snapshot::read_flank_contacts(*read.find("vehicle", "EN57-1001")) == std::vector{into, along});
		CHECK(read.find("vehicle", "EN57-1001")->text("track0") == "tor_12");
		CHECK(snapshot::take_refusals().empty());
	}
	SUBCASE("a vehicle in no contact has no keys for it, its entry as the snapshots before had it")
	{
		snapshot::record entry{"vehicle", "#3"};
		entry.set("track0", "tor_12");
		auto const before{entry};
		snapshot::set_flank_contacts(entry, {});
		CHECK(entry == before);
		CHECK(snapshot::read_flank_contacts(entry).empty());
	}
	SUBCASE("an older snapshot, without the keys: no contacts, nothing refused")
	{
		static_cast<void>(snapshot::take_refusals());
		auto const read{snapshot::parse("snapshot 1 scenery td.scn endsnapshot vehicle EN57-1001 track0 tor_12 at0 12.5 endvehicle")};
		CHECK(read.problems.empty());
		REQUIRE(read.find("vehicle", "EN57-1001") != nullptr);
		CHECK(snapshot::read_flank_contacts(*read.find("vehicle", "EN57-1001")).empty());
		CHECK(snapshot::take_refusals().empty());
	}
	SUBCASE("a damaged contact is refused and told of, the others of the vehicle kept")
	{
		static_cast<void>(snapshot::take_refusals());
		auto const read{snapshot::parse(
		    "snapshot 1 endsnapshot vehicle EN57-1001 flankcontacts 4"
		    " flankcontact0 ET41-001 flankcontact0state 1.25,0,0.375,1500000,1.3125,0.5"
		    " flankcontact1 #12 flankcontact1state 0,0,x,250000,0.25,0.75"
		    " flankcontact2 #13 flankcontact2state 0,0,0.1,-5,0.25,0.75"
		    " flankcontact3 #14 flankcontact3state 0,0,0.1,inf,0.25 endvehicle")};
		REQUIRE(read.find("vehicle", "EN57-1001") != nullptr);
		CHECK(snapshot::read_flank_contacts(*read.find("vehicle", "EN57-1001")) == std::vector{into});
		auto const refusals{snapshot::take_refusals()};
		REQUIRE(refusals.size() == 3);
		CHECK(refusals[0].find("flankcontact1state") != std::string::npos);
		CHECK(refusals[1].find("flankcontact2state") != std::string::npos);
		CHECK(refusals[2].find("flankcontact3state") != std::string::npos);
	}
	SUBCASE("a contact without the other vehicle, or a count which isn't one, is refused")
	{
		static_cast<void>(snapshot::take_refusals());
		auto const read{snapshot::parse(
		    "snapshot 1 endsnapshot vehicle a flankcontacts 1 flankcontact0state 0,0,0.1,1,0.25,0.75 endvehicle"
		    " vehicle b flankcontacts lots endvehicle vehicle c flankcontacts 1000 endvehicle")};
		for (auto const *name : {"a", "b", "c"})
		{
			REQUIRE(read.find("vehicle", name) != nullptr);
			CHECK(snapshot::read_flank_contacts(*read.find("vehicle", name)).empty());
		}
		auto const refusals{snapshot::take_refusals()};
		REQUIRE(refusals.size() == 3);
		CHECK(refusals[0].find("flankcontact0") != std::string::npos);
		CHECK(refusals[1].find("flankcontacts") != std::string::npos);
		CHECK(refusals[2].find("flankcontacts") != std::string::npos);
	}
}

TEST_CASE("snapshot: a snapshot saved where one of the same name is takes a name of its own")
{
	test::scratch_folder const scratch{"snapshot_names"};
	auto const &folder{scratch.root()};
	auto const file{(folder / "td_2026-11-24_10-32-15.snapshot").generic_string()};
	CHECK(snapshot::free_file(file) == file);
	std::ofstream{file} << "snapshot 1 endsnapshot";
	auto const second{snapshot::free_file(file)};
	CHECK(second == (folder / "td_2026-11-24_10-32-15_2.snapshot").generic_string());
	std::ofstream{second} << "snapshot 1 endsnapshot";
	CHECK(snapshot::free_file(file) == (folder / "td_2026-11-24_10-32-15_3.snapshot").generic_string());
	// a name without an extension
	auto const bare{(folder / "state").generic_string()};
	std::ofstream{bare} << "snapshot 1 endsnapshot";
	CHECK(snapshot::free_file(bare) == bare + "_2");
}

TEST_CASE("snapshot: what a region let go of keeps reads back the same through the text of the file")
{
	namespace region_release = simulation::region_release;
	region_release::region_state state;
	state.tracks.emplace_back( 1, 40.0, 0, true, false, true, true );
	state.tracks.emplace_back( -1, 0.1, 2, false, false, false, false );
	state.traction = {true, false, true};
	state.cells.emplace_back( "SetVelocity 40", 40.0, -1.0, true, true );
	state.cells.emplace_back( "", 1e-300, 0.1, false, false );
	region_release::region_state::model model;
	model.lights = {std::optional<float>{0.25f}, std::nullopt, std::optional<float>{1.0f}};
	model.poses.emplace_back( "ramie gorne", 1, glm::vec3{0.0f, 45.5f, -0.1f}, glm::dvec3{0.0, 0.0, 0.0} );
	model.poses.emplace_back( "szlaban", 3, glm::vec3{0.0f, 0.0f, 90.0f}, glm::dvec3{0.125, 1.0 / 3.0, -2.0} );
	model.skins = {0, 7, 0, 9};
	model.visible = false;
	state.models.push_back(model);
	state.models.emplace_back();
	state.launchers = {0.0, 12.5};
	auto const names = [](int const Handle) { return Handle == 0 ? std::string{} : std::format("skins/s{}", Handle); };
	auto const handles = [](std::string const &Name) { return std::stoi(Name.substr(7)); };
	snapshot::document document;
	document.add("snapshot", "1").set("scenery", "country.scn");
	snapshot::write_region_state(document.add("released", "1f4a"), state, names);
	auto const read{snapshot::parse(snapshot::to_text(document))};
	REQUIRE(read.problems.empty());
	auto const entries{read.of("released")};
	REQUIRE(entries.size() == 1);
	auto const back{snapshot::read_region_state(*entries.front(), handles)};
	REQUIRE(back.has_value());
	REQUIRE(back->tracks.size() == 2);
	CHECK(back->tracks[0].switchstate == 1);
	CHECK(back->tracks[0].runthrough);
	CHECK(back->tracks[0].splittold);
	CHECK(back->tracks[1].switchstate == -1);
	CHECK(back->tracks[1].velocity == 0.1);
	CHECK(back->tracks[1].damage == 2);
	CHECK_FALSE(back->tracks[1].visible);
	CHECK(back->traction == state.traction);
	REQUIRE(back->cells.size() == 2);
	CHECK(back->cells[0].text == "SetVelocity 40");
	CHECK(back->cells[1].text.empty());
	CHECK(back->cells[1].value1 == 1e-300);
	CHECK(back->cells[0].sent);
	CHECK_FALSE(back->cells[1].visible);
	REQUIRE(back->models.size() == 2);
	CHECK(back->models[0].lights == model.lights);
	REQUIRE(back->models[0].poses.size() == 2);
	CHECK(back->models[0].poses[0].part == "ramie gorne");
	CHECK(back->models[0].poses[0].angles == model.poses[0].angles);
	CHECK(back->models[0].poses[1].kinds == 3);
	CHECK(back->models[0].poses[1].shift == model.poses[1].shift);
	CHECK(back->models[0].skins == model.skins);
	CHECK_FALSE(back->models[0].visible);
	CHECK(back->models[1].poses.empty());
	CHECK(back->models[1].visible);
	CHECK(back->launchers == state.launchers);
}

TEST_CASE("snapshot: a region let go of with numbers its things can't have is refused")
{
	auto const read = [](std::string_view const Key, std::string_view const Value) {
		snapshot::record entry{"released", "2"};
		entry.set("tracks", 1).set("track0", "1,40,0,0,0,0,1").set("traction", "f").set("cells", 1).set("cell0text", "").set("cell0", "0,0,0,1");
		entry.set("models", 1).set("model0", 1).set("model0lights", "1").set("model0lit", "f1").set("model0poses", 1);
		entry.set("model0pose0part", "ramie").set("model0pose0", "1,0,45,0,0,0,0").set("launchers", "");
		entry.set(Key, Value);
		return snapshot::read_region_state(entry, [](std::string const &) { return 0; }).has_value();
	};
	(void)snapshot::take_refusals();
	CHECK(read("launchers", "1,2"));
	CHECK(snapshot::take_refusals().empty());
	using change = std::pair<std::string_view, std::string_view>;
	for (auto const &[key, value] : {change{"track0", "nan,40,0,0,0,0,1"}, change{"track0", "1e300,40,0,0,0,0,1"}, change{"track0", "2,40,0,0,0,0,1"}, change{"track0", "1,inf,0,0,0,0,1"},
	                                 change{"track0", "1,40,1e18,0,0,0,1"}, change{"cell0", "nan,0,0,1"}, change{"model0lights", "1e300"}, change{"model0pose0", "7,0,45,0,0,0,0"},
	                                 change{"model0pose0", "1,0,nan,0,0,0,0"}, change{"model0pose0", "1,0,45,0,1e300,0,0"}, change{"tracks", "1000000000"}, change{"models", "-1"}})
	{
		CAPTURE(key);
		CAPTURE(value);
		CHECK_FALSE(read(key, value));
		CHECK_FALSE(snapshot::take_refusals().empty());
	}
}

TEST_CASE("snapshot: a file larger than any the game writes isn't read")
{
	test::scratch_folder const scratch{"snapshot_large"};
	auto const file{(scratch.root() / "large.snapshot").string()};
	std::ofstream{file} << "snapshot 5 endsnapshot";
	CHECK(snapshot::load(file).problems.empty());
	std::filesystem::resize_file(file, snapshot::largest_file + 1);
	constexpr std::array<std::string_view, 1> types{"time"};
	for (auto const &document : {snapshot::load(file), snapshot::load_until(file, types)})
	{
		REQUIRE(document.problems.size() == 1);
		CHECK(document.problems.front().find("bytes") != std::string::npos);
		CHECK_FALSE(snapshot::accepted(document, false));
		CHECK_FALSE(snapshot::accepted(document, true));
	}
}

TEST_CASE("snapshot: what's told of a damaged file doesn't repeat the whole of it")
{
	std::string const word(100000, 'x');
	for (auto const &text : {word, word + " a", "vehicle " + word + " x 1", "vehicle a " + word + " endvehicle"})
	{
		auto const document{snapshot::parse(text)};
		REQUIRE_FALSE(document.problems.empty());
		CHECK_FALSE(snapshot::accepted(document, false));
		for (auto const &problem : document.problems)
			CHECK(problem.size() < 400);
	}
}

TEST_CASE("snapshot: a region let go of whose entry lists less than it counts is refused")
{
	snapshot::document document;
	document.add("released", "2").set("tracks", 1).set("cells", 0).set("models", 0).set("traction", "f").set("launchers", "");
	(void)snapshot::take_refusals();
	CHECK_FALSE(snapshot::read_region_state(*document.of("released").front(), [](std::string const &) { return 0; }).has_value());
	CHECK_FALSE(snapshot::take_refusals().empty());
}

TEST_CASE("snapshot: how far a stop in a bay got with its bus comes back, and a damaged entry gives none")
{
	using road_busstop::phase;
	road_busstop::service_memory const standing{.now = phase::standing, .settled = 5.1000000000000005, .stood = 41.3};
	road_busstop::service_memory const paused{.now = phase::waiting, .stood = 60.0, .waited = -58.7, .idle = 10.1, .pause = 60.0};
	SUBCASE("through the text of the file")
	{
		snapshot::document document;
		document.add("snapshot", "1").set("scenery", "td.scn");
		snapshot::set_bus_stop(document.add("busstop", "autotest_road"), standing);
		snapshot::set_bus_stop(document.add("busstop", "autotest_road"), paused);
		auto const read{snapshot::parse(snapshot::to_text(document))};
		CHECK(read.problems.empty());
		REQUIRE(read.records.size() == 3);
		CHECK(snapshot::read_bus_stop(read.records[1]) == standing);
		CHECK(snapshot::read_bus_stop(read.records[2]) == paused);
		CHECK(snapshot::take_refusals().empty());
	}
	SUBCASE("a phase or a time no stop has isn't taken")
	{
		for (auto const &[key, value] : {std::pair{"phase", "4"}, std::pair{"phase", "-1"}, std::pair{"phase", "1.5"}, std::pair{"settled", "-1"}, std::pair{"stood", "nan"}, std::pair{"stood", "soon"},
		                                 std::pair{"waited", "-601"}, std::pair{"idle", "-0.1"}, std::pair{"pause", "601"}})
		{
			CAPTURE(key);
			CAPTURE(value);
			snapshot::record entry{"busstop", "autotest_road"};
			snapshot::set_bus_stop(entry, paused);
			entry.set(key, std::string{value});
			CHECK_FALSE(snapshot::read_bus_stop(entry).has_value());
			CHECK_FALSE(snapshot::take_refusals().empty());
		}
		CHECK_FALSE(snapshot::read_bus_stop(snapshot::record{"busstop", "autotest_road"}).has_value());
	}
}

TEST_CASE("snapshot: the buckle of a track comes back as it was, and a damaged entry gives none")
{
	track_buckle::shape const buckled{.amplitude = -0.6, .length = 8.0, .centre = 79.400000000000006};
	SUBCASE("through the text of the file, a straightened track too")
	{
		snapshot::document document;
		document.add("snapshot", "1").set("scenery", "td.scn");
		snapshot::set_buckle(document.add("trackbuckle", "tdo_n222"), buckled);
		snapshot::set_buckle(document.add("trackbuckle", "#17"), {});
		auto const read{snapshot::parse(snapshot::to_text(document))};
		CHECK(read.problems.empty());
		REQUIRE(read.records.size() == 3);
		CHECK(snapshot::read_buckle(read.records[1]) == buckled);
		CHECK(snapshot::read_buckle(read.records[2]) == track_buckle::shape{});
		CHECK(snapshot::take_refusals().empty());
	}
	SUBCASE("a size or a place no buckle has isn't taken")
	{
		for (auto const &[key, value] : {std::pair{"amplitude", "1.01"}, std::pair{"amplitude", "nan"}, std::pair{"length", "0"}, std::pair{"length", "61"}, std::pair{"centre", "-1"},
		                                 std::pair{"centre", "middle"}})
		{
			CAPTURE(key);
			CAPTURE(value);
			snapshot::record entry{"trackbuckle", "tdo_n222"};
			snapshot::set_buckle(entry, buckled);
			entry.set(key, std::string{value});
			CHECK_FALSE(snapshot::read_buckle(entry).has_value());
			CHECK_FALSE(snapshot::take_refusals().empty());
		}
		CHECK_FALSE(snapshot::read_buckle(snapshot::record{"trackbuckle", "tdo_n222"}).has_value());
	}
}
