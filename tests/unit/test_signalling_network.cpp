#include "stdafx.h"
#include "doctest.h"

#include "signalling/signalnetwork.h"
#include "signalling/systems/plie1.h"

#include <algorithm>
#include <string>
#include <string_view>
#include <vector>

// the signals of a scenery as objects (signalling/signalnetwork.h): the aspect worked out of the signal
// it refers to, the warning discs and the repeaters following, the events of the templates and the memory cell of old

namespace {

using namespace signalling;

PlIe1 const ie1;

SignalDefinition light(std::string_view const Name, SignalKind const Kind, std::string_view const Lamps)
{
	SignalDefinition definition;
	definition.name = Name;
	definition.head.kind = Kind;
	definition.head.lamps = Lamps;
	definition.head.shunting = Kind == SignalKind::main;
	return definition;
}

SignalRequest proceed(SpeedLimit const Speed)
{
	SignalRequest request;
	request.intent.kind = IntentKind::proceed;
	request.intent.speed = Speed;
	return request;
}

std::string shown(SignalNetwork const &Signals, std::string_view const Name)
{
	return Signals.Find(Name)->shown.name;
}

SignalCell cell(std::string const &Command, double const Value1, double const Value2)
{
	return {Command, Value1, Value2};
}

// an entry A with its warning disc and its repeater, and the exit B after it. Next is the signal A names, if any
SignalNetwork station(std::string_view const Next = {})
{
	SignalNetwork signals{ie1};
	auto disc{light("ToA", SignalKind::distant, "zp")};
	disc.refersTo = "A";
	auto repeater{light("IA", SignalKind::repeater, "pzb")};
	repeater.refersTo = "A";
	// the disc before the signal it belongs to, as a scenery may have them
	signals.Add(disc);
	auto entry{light("A", SignalKind::main, "zpcpb")};
	entry.refersTo = Next;
	signals.Add(entry);
	signals.Add(light("B", SignalKind::main, "zpcpb"));
	signals.Add(repeater);
	return signals;
}

} // namespace

TEST_CASE("a signal follows the one it names, and its warning disc and repeater follow it")
{
	auto signals{station("B")};
	CHECK(shown(signals, "A") == "S1");
	CHECK(shown(signals, "ToA") == "Os1");
	CHECK(shown(signals, "IA") == "Sp1");

	CHECK(signals.Ask("A", proceed(SpeedLimit::Of(40)), 0.0));
	CHECK(shown(signals, "A") == "S13");
	CHECK(shown(signals, "ToA") == "Os4");
	CHECK(shown(signals, "IA") == "Sp4");

	CHECK(signals.Ask("B", proceed(SpeedLimit::Line()), 1.0));
	CHECK(shown(signals, "A") == "S10");
	CHECK(signals.Ask("B", proceed(SpeedLimit::Of(40)), 2.0));
	CHECK(shown(signals, "A") == "S12");
	CHECK(signals.Ask("B", SignalRequest{}, 3.0));
	CHECK(shown(signals, "A") == "S13");
}

TEST_CASE("a head which doesn't tell what the next signal shows isn't held at stop by the one it names")
{
	auto signals{station()};
	// the exit without an orange lamp, as ss3zcbi: it can't show S5
	auto exit{light("E", SignalKind::main, "zcb")};
	exit.refersTo = "B";
	exit.head.dependentOnNext = false;
	signals.Add(exit);
	CHECK(shown(signals, "B") == "S1");
	CHECK(signals.AskByAlias("E", "s2", 0.0));
	CHECK(shown(signals, "E") == "S2");
	CHECK(signals.Ask("E", proceed(SpeedLimit::Line()), 1.0));
	CHECK(shown(signals, "E") == "S2");
	CHECK(signals.Ask("B", proceed(SpeedLimit::Line()), 2.0));
	CHECK(shown(signals, "E") == "S2");
}

TEST_CASE("the events of the templates ask for their aspect, and for an intent where the signal names another")
{
	auto signals{station()};
	CHECK(signals.AskByAlias("A", "s10", 0.0));
	CHECK(shown(signals, "A") == "S10");
	CHECK(signals.Cell("A") == cell("SetVelocity", 40.0, -1.0));
	CHECK(signals.Cell("ToA") == cell("SetProximityVelocity", 500.0, 40.0));
	CHECK_FALSE(signals.Cell("IA").has_value());
	// whatever B shows, as A doesn't name it
	CHECK(signals.AskByAlias("B", "s2", 0.0));
	CHECK(shown(signals, "A") == "S10");

	// it names B, at stop
	auto named{station("B")};
	CHECK(named.AskByAlias("A", "s10", 0.0));
	CHECK(shown(named, "A") == "S13");
	CHECK(named.Cell("A") == cell("SetVelocity", 40.0, 0.0));
	CHECK(named.AskByAlias("A", "s2", 1.0));
	CHECK(shown(named, "A") == "S5");
	// not an aspect of the signal, and an aspect it has no stripe for: it stays at what it showed
	CHECK_FALSE(signals.AskByAlias("A", "dzwiek", 2.0));
	CHECK_FALSE(signals.AskByAlias("A", "s10a", 2.0));
	CHECK_FALSE(signals.AskByAlias("C", "s2", 2.0));
	CHECK(shown(signals, "A") == "S10");
}

TEST_CASE("a signal naming one the scenery doesn't have shows the aspect its event asks for")
{
	auto signals{station("missing")};
	CHECK(signals.AskByAlias("A", "s2", 0.0));
	CHECK(shown(signals, "A") == "S2");
	CHECK(shown(signals, "ToA") == "Os2");
}

TEST_CASE("the substitute signal goes out after 90 seconds, unless something else was asked meanwhile")
{
	auto signals{station()};
	CHECK(signals.AskByAlias("A", "sz1", 10.0));
	CHECK(shown(signals, "A") == "Sz");
	CHECK(signals.Cell("A") == cell("SetVelocity", 40.0, 0.0));
	CHECK(signals.Lights("A") == std::vector<int>{0, 0, 1, 0, 2});
	signals.Update(99.9);
	CHECK(shown(signals, "A") == "Sz");
	signals.Update(100.0);
	CHECK(shown(signals, "A") == "S1");

	// the same with all the lamps lit by a fault: the red with the white blinking is still the substitute signal
	CHECK(signals.AskByAlias("A", "sz2", 100.0));
	CHECK(shown(signals, "A") == "Sz");
	CHECK(signals.Cell("A") == cell("SetVelocity", 40.0, 0.0));
	CHECK(signals.Lights("A") == std::vector<int>{1, 1, 1, 2, 2});
	CHECK(shown(signals, "ToA") == "Os1");
	signals.Update(190.0);
	CHECK(shown(signals, "A") == "S1");
	CHECK(signals.Lights("A") == std::vector<int>{0, 0, 1, 0, 0});

	CHECK(signals.AskByAlias("A", "sz1", 200.0));
	CHECK(signals.AskByAlias("A", "s10", 210.0));
	signals.Update(300.0);
	CHECK(shown(signals, "A") == "S10");
}

TEST_CASE("shunting: the speed given goes to the cell, and the signal in the rear announces the stop")
{
	auto signals{station("B")};
	CHECK(signals.Ask("A", proceed(SpeedLimit::Line()), 0.0));
	CHECK(signals.AskByAlias("B", "ms2", 0.0));
	CHECK(signals.Cell("B") == cell("ShuntVelocity", 25.0, 0.0));
	CHECK(shown(signals, "A") == "S5");
	signals.TakeChanged();
	CHECK(signals.AskByAlias("B", "m40", 1.0));
	CHECK(signals.Cell("B") == cell("ShuntVelocity", 40.0, 0.0));
	// the aspect is the same and the cell isn't
	CHECK(signals.TakeChanged() == std::vector<std::string>{"B"});
	CHECK(signals.TakeChanged().empty());
}

TEST_CASE("block signals naming each other follow what is asked of one, on a line closed into a loop too")
{
	SignalNetwork signals{ie1};
	std::vector<std::string> const names{"1", "2", "3", "4", "5"};
	for (std::size_t index{0}; index < names.size(); ++index)
	{
		auto block{light(names[index], SignalKind::block, "zcp")};
		block.head.fourAspectBlock = true;
		block.refersTo = names[(index + 1) % names.size()];
		signals.Add(block);
	}
	for (auto const &name : names)
		CHECK(signals.Ask(name, proceed(SpeedLimit::Line()), 0.0));
	auto const line{[&signals, &names]()
	{
		std::string result;
		for (auto const &name : names)
			result += shown(signals, name) + " ";
		return result;
	}};
	CHECK(line() == "S2 S2 S2 S2 S2 ");
	CHECK(signals.Ask("4", SignalRequest{}, 1.0));
	CHECK(line() == "S2 S3 S5 S1 S2 ");
	CHECK(signals.Cell("4") == cell("SetVelocity", 0.0, 20.0));
	CHECK(signals.Cell("2") == cell("SetVelocity", -1.0, 100.0));
	CHECK(signals.Ask("5", SignalRequest{}, 2.0));
	CHECK(signals.Ask("4", proceed(SpeedLimit::Line()), 2.0));
	CHECK(line() == "S2 S2 S3 S5 S1 ");
	CHECK(signals.Ask("5", proceed(SpeedLimit::Line()), 3.0));
	CHECK(line() == "S2 S2 S2 S2 S2 ");
}

TEST_CASE("the events of the automatic block work only from the aspect before, as in the templates")
{
	SignalNetwork signals{ie1};
	signals.Add(light("1", SignalKind::block, "zcp"));
	// at stop: the green comes only after the orange
	CHECK(signals.AskByAlias("1", "s2", 0.0));
	CHECK(shown(signals, "1") == "S1");
	CHECK(signals.AskByAlias("1", "s5", 0.0));
	CHECK(shown(signals, "1") == "S5");
	CHECK(signals.AskByAlias("1", "s2", 0.0));
	CHECK(shown(signals, "1") == "S2");
	CHECK(signals.AskByAlias("1", "s5", 0.0));
	CHECK(shown(signals, "1") == "S2");
	// a dark one isn't lit by its stop, only by the orange
	CHECK(signals.AskByAlias("1", "ciemny", 0.0));
	CHECK(signals.AskByAlias("1", "s1", 0.0));
	CHECK(shown(signals, "1").empty());
	CHECK(signals.AskByAlias("1", "s5", 0.0));
	CHECK(shown(signals, "1") == "S5");
}

TEST_CASE("a dark signal, and the lamps and the cell a template has of its own")
{
	auto signals{station()};
	auto rear{light("D", SignalKind::main, "zpcpb")};
	rear.refersTo = "A";
	signals.Add(rear);
	CHECK(signals.Ask("D", proceed(SpeedLimit::Line()), 0.0));
	CHECK(signals.AskByAlias("A", "uszk", 0.0));
	CHECK(shown(signals, "A").empty());
	CHECK(signals.Lights("A") == std::vector<int>{0, 0, 0, 0, 0});
	CHECK(signals.Cell("A") == cell("SetVelocity", 0.0, 0.0));
	CHECK(shown(signals, "ToA") == "Os1");
	CHECK(shown(signals, "D") == "S5");

	auto own{light("C", SignalKind::main, "zpcpb")};
	own.overrides["Sz"] = {cell("SetVelocity", 20.0, 0.0), {0, 0, 0, 0, 2}};
	signals.Add(own);
	CHECK(signals.AskByAlias("C", "sz1", 0.0));
	CHECK(signals.Cell("C") == cell("SetVelocity", 20.0, 0.0));
	CHECK(signals.Lights("C") == std::vector<int>{0, 0, 0, 0, 2});
}

TEST_CASE("a signal is added once, and the names of the changed ones are told once")
{
	auto signals{station()};
	CHECK_FALSE(signals.Add(light("A", SignalKind::main, "zc")));
	auto changed{signals.TakeChanged()};
	std::ranges::sort(changed);
	CHECK(changed == std::vector<std::string>{"A", "B", "IA", "ToA"});
	CHECK(signals.Ask("A", proceed(SpeedLimit::Line()), 0.0));
	changed = signals.TakeChanged();
	std::ranges::sort(changed);
	CHECK(changed == std::vector<std::string>{"A", "IA", "ToA"});
	CHECK_FALSE(signals.Ask("C", SignalRequest{}, 0.0));
	CHECK(signals.Find("C") == nullptr);
}

TEST_CASE("the indicator of the track of the other direction stays lit until the stop or its own event")
{
	SignalNetwork signals{ie1};
	auto exit{light("A", SignalKind::main, "zpcpb")};
	CHECK_FALSE(ReadAlias("w24", ie1, exit.head).has_value());
	exit.head.leftTrackIndicator = true;
	signals.Add(exit);
	CHECK(signals.AskByAlias("A", "s10", 0.0));
	CHECK(signals.AskByAlias("A", "w24", 0.0));
	CHECK(shown(signals, "A") == "S10");
	CHECK(signals.IndicationOf("A")->leftTrack);
	CHECK(signals.AskByAlias("A", "s2", 0.0));
	CHECK(signals.IndicationOf("A")->leftTrack);
	CHECK(signals.AskByAlias("A", "w24off", 0.0));
	CHECK_FALSE(signals.IndicationOf("A")->leftTrack);
	// lit before the signal goes to proceed, it waits for that
	CHECK(signals.AskByAlias("A", "s1", 0.0));
	CHECK(signals.AskByAlias("A", "w24", 0.0));
	CHECK_FALSE(signals.IndicationOf("A")->leftTrack);
	CHECK(signals.AskByAlias("A", "s10", 0.0));
	CHECK(signals.IndicationOf("A")->leftTrack);
	CHECK(signals.AskByAlias("A", "s1", 0.0));
	CHECK(signals.AskByAlias("A", "s10", 0.0));
	CHECK_FALSE(signals.IndicationOf("A")->leftTrack);
	// it doesn't light the substitute signal anew
	CHECK(signals.AskByAlias("A", "sz1", 0.0));
	CHECK(signals.AskByAlias("A", "w24", 50.0));
	signals.Update(90.0);
	CHECK(shown(signals, "A") == "S1");
}

TEST_CASE("the names the older templates have for the stop of the shunting and for the last signal of the automatic block")
{
	auto signals{station()};
	CHECK(signals.AskByAlias("A", "ms2", 0.0));
	CHECK(signals.AskByAlias("A", "ms1", 0.0));
	CHECK(shown(signals, "A") == "S1");

	auto last{light("1", SignalKind::block, "zcp")};
	last.head.lastAutomatic = true;
	signals.Add(last);
	CHECK(signals.AskByAlias("1", "s5", 0.0));
	CHECK(signals.AskByAlias("1", "os2", 0.0));
	CHECK(shown(signals, "1") == "S2");
}
