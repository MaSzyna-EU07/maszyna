#include "stdafx.h"
#include "doctest.h"
#include "simulation/signals.h"
#include "utilities/parser.h"
#include "world/worldsourcesignal.h"

#include <algorithm>
#include <functional>
#include <map>
#include <optional>
#include <set>
#include <span>
#include <sstream>
#include <string>
#include <string_view>
#include <vector>

// the signals of the scenery in the game (simulation/signals.h): the cell written, the events of the aspects, the statement exported

namespace {

using simulation::SignalTable;

world_source_signal::PlacedSignal placed(std::string const &Name, std::string const &Words) {
	cParser parser{Words + " endsignal", cParser::buffer_TEXT};
	world_source_signal::PlacedSignal signal;
	REQUIRE(world_source_signal::ReadSignal(parser, Name, signal).empty());
	return signal;
}

using signalling::SignalCell;
using Lamps = std::vector<int>;

// keeps what the signals write
class Written : public simulation::SignalOutput {
public:
	void WriteCell(std::string const &Cell, SignalCell const &Values) override { cells[Cell] = Values; }
	bool Light(std::string const &Model, std::span<int const> const Values) override {
		if (Model == "missing" || Model == away)
			return false;
		lights[Model].assign(Values.begin(), Values.end());
		return true;
	}

	bool Knows(std::string const &Event) const override { return events.contains(Event); }
	void Launch(std::string const &Event) override { launched.push_back(Event); }

	std::map<std::string, SignalCell, std::less<>> cells;
	std::map<std::string, Lamps, std::less<>> lights;
	// a model whose region isn't loaded
	std::string away;
	// the events the scenery has besides those of the signals, and those launched
	std::set<std::string, std::less<>> events;
	std::vector<std::string> launched;
};

bool holds(std::vector<std::string_view> const &Names, std::string_view const Name) {
	return std::ranges::find(Names, Name) != Names.end();
}

} // namespace

TEST_CASE("a signal of the scenery writes to its cell and lights in its model what the old events of its template did") {
	Written written;
	SignalTable signals{written};
	REQUIRE(signals.Add(placed("a", "0 0 0 0 kind main lamps zpcpb stripes z traits shunting refersto b model lamps Head_A model stripes stripe_a")));
	REQUIRE(signals.Add(placed("b", "0 0 0 0 kind main lamps zxcpb model lamps b")));
	REQUIRE(signals.Add(placed("to_a", "0 0 0 0 kind distant lamps zp distance 700 refersto a")));
	CHECK_FALSE(signals.Add(placed("a", "0 0 0 0 kind main lamps zc")));
	CHECK(signals.ReadingSuffix("a") == "_sem_info");
	CHECK(signals.ReadingSuffix("to_a") == "_sem_distinfo");
	signals.ShowAll();
	CHECK(signals.Missing().empty());
	CHECK(written.cells.at("a_sem_mem") == SignalCell{"SetVelocity", 0.0, 0.0});
	CHECK(written.cells.at("to_a_sem_distmem") == SignalCell{"SetProximityVelocity", 700.0, 0.0});
	CHECK(written.lights.at("head_a") == Lamps{0, 0, 1, 0, 0});
	// the stripe is a model of its own, and a chamber without a lamp has no light
	CHECK(written.lights.at("stripe_a") == Lamps{0});
	CHECK(written.lights.at("b") == Lamps{0, 1, 0, 0});
	// only the models it names are lit
	CHECK(written.lights.size() == 3);

	CHECK(signals.AskByAlias("a", "s2"));
	CHECK(written.cells.at("a_sem_mem") == SignalCell{"SetVelocity", -1.0, 0.0});
	CHECK(written.lights.at("head_a") == Lamps{0, 1, 0, 0, 0});
	CHECK(written.cells.at("to_a_sem_distmem") == SignalCell{"SetProximityVelocity", 700.0, -1.0});
	// a shows what the signal it refers to does
	CHECK(signals.AskByAlias("b", "s2"));
	CHECK(written.cells.at("a_sem_mem") == SignalCell{"SetVelocity", -1.0, -1.0});
	CHECK(written.lights.at("head_a") == Lamps{1, 0, 0, 0, 0});
	CHECK(signals.AskByAlias("a", "ms2"));
	CHECK(written.cells.at("a_sem_mem") == SignalCell{"ShuntVelocity", 25.0, 0.0});
	CHECK_FALSE(signals.AskByAlias("c", "s2"));
}

TEST_CASE("a signal has the events of the aspects its head shows") {
	Written written;
	SignalTable signals{written};
	REQUIRE(signals.Add(placed("a", "0 0 0 0 kind main lamps zpcpb traits shunting")));
	REQUIRE(signals.Add(placed("d", "0 0 0 0 kind distant lamps zp")));
	REQUIRE(signals.Add(placed("r", "0 0 0 0 kind repeater lamps pzb")));
	auto const main{signals.EventsOf("a")};
	for (auto const *const event : {"s1", "s2", "s5", "s10", "s13", "sz1", "ms2", "m40", "uszk"})
		CHECK(holds(main, event));
	CHECK_FALSE(holds(main, "s10a"));
	CHECK_FALSE(holds(main, "os1"));
	CHECK_FALSE(holds(main, "w24"));
	CHECK(holds(signals.EventsOf("d"), "os2"));
	CHECK_FALSE(holds(signals.EventsOf("d"), "s2"));
	// a repeater has no cell
	CHECK(signals.CellSuffix("r").empty());
	CHECK(signals.ReadingSuffix("r").empty());
}

TEST_CASE("a block signal starts at proceed, as its templates do") {
	Written written;
	SignalTable signals{written};
	REQUIRE(signals.Add(placed("a", "0 0 0 0 kind block lamps zcp")));
	signals.ShowAll();
	CHECK(written.cells.at("a_sem_mem") == SignalCell{"SetVelocity", -1.0, -1.0});
	CHECK(signals.AskByAlias("a", "s1"));
	CHECK(written.cells.at("a_sem_mem") == SignalCell{"SetVelocity", 0.0, 20.0});
	// the green comes only after the orange
	CHECK(signals.AskByAlias("a", "s2"));
	CHECK(written.cells.at("a_sem_mem") == SignalCell{"SetVelocity", 0.0, 20.0});
}

TEST_CASE("a signal lights only the models it names, each with its part, and tells of those which aren't there") {
	Written written;
	SignalTable signals{written};
	REQUIRE(signals.Add(placed("a", "0 0 0 0 kind main lamps zpcpb")));
	REQUIRE(signals.Add(placed("b", "0 0 0 0 kind main lamps zpcpb traits lefttrack model lamps head model lefttrack w24 model lamps missing")));
	signals.ShowAll();
	// the models a load may not leave to the streaming, there or not
	CHECK(signals.Models() == std::vector<std::string>{"head", "w24", "missing"});
	auto const missing{signals.Missing()};
	REQUIRE(missing.size() == 1);
	CHECK(missing.front().first == "b");
	CHECK(missing.front().second == "missing");
	CHECK(written.lights.size() == 2);
	CHECK(written.lights.at("w24") == Lamps{0});
	CHECK(signals.AskByAlias("b", "s10"));
	CHECK(signals.AskByAlias("b", "w24"));
	CHECK(written.lights.at("w24") == Lamps{1});
	CHECK(written.lights.at("head") == Lamps{1, 0, 0, 1, 0});
	CHECK(signals.AskByAlias("b", "s1"));
	CHECK(written.lights.at("w24") == Lamps{0});
}

TEST_CASE("a region which comes lights the models its signals missed, and nothing else of the signals") {
	Written written;
	SignalTable signals{written};
	REQUIRE(signals.Add(placed("a", "0 0 0 0 kind main lamps zpcpb traits lefttrack model lamps head model lefttrack w24")));
	REQUIRE(signals.Add(placed("b", "0 0 0 0 kind main lamps zcb model lamps b")));
	// the region of the head isn't there as the scenery starts
	written.away = "head";
	signals.ShowAll();
	CHECK(written.lights.contains("w24"));
	CHECK_FALSE(written.lights.contains("head"));
	CHECK(signals.Missing().size() == 1);
	// what the events of the scenery wrote and lit themselves stays
	SignalCell const own{"SetVelocity", 33.0, 44.0};
	written.cells["a_sem_mem"] = own;
	written.cells["b_sem_mem"] = own;
	written.lights["w24"] = {7};
	written.lights["b"] = {7};
	written.away.clear();
	signals.LightMissing();
	CHECK(signals.Missing().empty());
	CHECK(written.lights.at("head") == Lamps{0, 0, 1, 0, 0});
	CHECK(written.lights.at("w24") == Lamps{7});
	CHECK(written.lights.at("b") == Lamps{7});
	CHECK(written.cells.at("a_sem_mem") == own);
	CHECK(written.cells.at("b_sem_mem") == own);

	// the signal changes with the region let go of; the model comes back with the lights it was let go of with
	written.away = "head";
	CHECK(signals.AskByAlias("a", "s2"));
	CHECK(written.lights.at("head") == Lamps{0, 0, 1, 0, 0});
	written.away.clear();
	signals.LightMissing();
	CHECK(written.lights.at("head") == Lamps{1, 0, 0, 0, 0});
	// one which didn't change meanwhile keeps the lights the scenery gave it
	written.lights["head"] = {7};
	signals.LightMissing();
	CHECK(written.lights.at("head") == Lamps{7});
}

TEST_CASE("a signal launches the event of the disc it tells for what it shows, as the templates do") {
	Written written;
	written.events = {"disc_os1", "disc_os2", "disc_os3", "disc_os4", "rep_sp1", "rep_sp2", "rep_sp3", "rep_sp4"};
	SignalTable signals{written};
	REQUIRE(signals.Add(placed("a", "0 0 0 0 kind main lamps zpcpb stripes z traits shunting lefttrack tells disc tells rep tells none tells lost")));
	using Events = std::vector<std::string>;
	auto const told{[&written, &signals](std::string_view const Event) {
		written.launched.clear();
		CHECK(signals.AskByAlias("a", Event));
		return written.launched;
	}};
	// the scenery places its discs itself
	signals.ShowAll();
	CHECK(written.launched.empty());
	CHECK(told("s2") == Events{"disc_os2", "rep_sp2"});
	CHECK(told("s5") == Events{"disc_os2", "rep_sp2"});
	CHECK(told("s7") == Events{"disc_os3", "rep_sp3"});
	CHECK(told("s10") == Events{"disc_os4", "rep_sp4"});
	CHECK(told("w24").empty());
	CHECK(told("sz1") == Events{"disc_os1", "rep_sp1"});
	CHECK(told("ms2") == Events{"disc_os1", "rep_sp1"});
	CHECK(told("s1") == Events{"disc_os1", "rep_sp1"});
	CHECK(told("uszk") == Events{"disc_os1", "rep_sp1"});
	// a repeater passes on what it is told by os1 to os4, and keeps what it is told by sp1 to sp4
	REQUIRE(signals.Add(placed("last", "0 0 0 0 kind repeater lamps pzb tells rep")));
	written.launched.clear();
	CHECK(signals.AskByAlias("last", "sp2"));
	CHECK(written.launched.empty());
	CHECK(signals.AskByAlias("last", "os3"));
	CHECK(written.launched == Events{"rep_sp3"});
	// a name which leads nowhere is told of, a parameter left out isn't
	auto const untold{signals.Untold()};
	REQUIRE(untold.size() == 1);
	CHECK(untold.front().first == "a");
	CHECK(untold.front().second == "lost");
	// what a snapshot puts back the discs have in it themselves
	written.launched.clear();
	CHECK(signals.Restore("a", signals.Find("a")->asked, std::nullopt));
	CHECK(written.launched.empty());
}

TEST_CASE("a warning disc passes on to its repeater what it announces") {
	Written written;
	written.events = {"rep_sp1", "rep_sp2", "rep_sp3", "rep_sp4"};
	SignalTable signals{written};
	REQUIRE(signals.Add(placed("d", "0 0 0 0 kind distant lamps zp tells rep")));
	for (auto const &[event, launched] : std::map<std::string, std::string>{{"os1", "rep_sp1"}, {"os2", "rep_sp2"}, {"os3", "rep_sp3"}, {"os4", "rep_sp4"}, {"uszk", "rep_sp1"}}) {
		written.launched.clear();
		CHECK(signals.AskByAlias("d", event));
		CHECK(written.launched == std::vector<std::string>{launched});
	}
}

TEST_CASE("the cell of a signal tells its indication only while it holds what the signal wrote") {
	Written written;
	SignalTable signals{written};
	REQUIRE(signals.Add(placed("a", "0 0 0 0 kind main lamps zpcpb aspect Sz cell SetVelocity 20 0")));
	CHECK(signals.AskByAlias("a", "s10"));
	auto const told{signals.ToldBy("a_sem_mem", {"SetVelocity", 40.0, -1.0})};
	REQUIRE(told.has_value());
	CHECK(told->indication.scope == signalling::Scope::untilSwitchesCleared);
	CHECK(told->head.lamps == "zpcpb");
	// an event of the scenery wrote another speed to it
	CHECK_FALSE(signals.ToldBy("a_sem_mem", {"SetVelocity", 60.0, -1.0}).has_value());
	CHECK_FALSE(signals.ToldBy("a_sem_distmem", {"SetVelocity", 40.0, -1.0}).has_value());
	CHECK_FALSE(signals.ToldBy("b_sem_mem", {"SetVelocity", 40.0, -1.0}).has_value());
	CHECK_FALSE(signals.ToldBy("a", {"SetVelocity", 40.0, -1.0}).has_value());
	// the speed the signal writes in its own way is its own too
	CHECK(signals.AskByAlias("a", "sz1"));
	CHECK(signals.ToldBy("a_sem_mem", {"SetVelocity", 20.0, 0.0}).has_value());
}

TEST_CASE("the aspects a statement describes which its signal never shows are told") {
	Written written;
	SignalTable signals{written};
	REQUIRE(signals.Add(placed("a", "0 0 0 0 kind main lamps zpcpb aspect S2 lights 1 0 0 0 0 aspect sz lights 0 0 0 0 2 aspect S10a lights 1 0 0 0 0 aspect dark lights 0 0 0 0 0")));
	CHECK(signals.UnusedAspects("a") == std::vector<std::string>{"S10a", "sz"});
	CHECK(signals.UnusedAspects("b").empty());
}

TEST_CASE("what is asked of a signal comes back from a snapshot") {
	Written written;
	SignalTable signals{written};
	REQUIRE(signals.Add(placed("a", "0 0 0 0 kind main lamps zpcpb refersto b")));
	REQUIRE(signals.Add(placed("b", "0 0 0 0 kind main lamps zpcpb")));
	CHECK(signals.AskByAlias("a", "s10"));
	CHECK(signals.AskByAlias("b", "sz1"));
	SignalTable loaded{written};
	REQUIRE(loaded.Add(placed("a", "0 0 0 0 kind main lamps zpcpb refersto b")));
	REQUIRE(loaded.Add(placed("b", "0 0 0 0 kind main lamps zpcpb")));
	for (auto const name : signals.Names()) {
		auto const &state{*signals.Find(name)};
		REQUIRE(loaded.Restore(name, state.asked, state.substituteUntil));
	}
	for (auto const name : signals.Names()) {
		CHECK(loaded.Find(name)->shown == signals.Find(name)->shown);
		CHECK(loaded.Find(name)->substituteUntil == signals.Find(name)->substituteUntil);
	}
	CHECK_FALSE(loaded.Restore("c", {}, std::nullopt));
}

TEST_CASE("a signal is exported at the place it has in the scenery") {
	Written written;
	SignalTable signals{written};
	auto signal{placed("a", "1 2 3 45 kind main lamps zc refersto b")};
	signal.position += glm::dvec3{100.0, 0.0, 0.5};
	signal.heading += 90.0;
	REQUIRE(signals.Add(signal));
	std::ostringstream text;
	signals.ExportAsText(text);
	CHECK(text.str() == "node -1 0 a signal 101 2 3.5 135 kind main lamps zc refersto b endsignal\n");
}
