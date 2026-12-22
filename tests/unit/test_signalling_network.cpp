#include "stdafx.h"
#include "doctest.h"

#include "signalling/signalnetwork.h"
#include "signalling/systems/plie1.h"

#include <algorithm>
#include <string>
#include <string_view>
#include <vector>

// the signals of a scenery as objects (signalling/signalnetwork.h): the aspect worked out of the next signal, the warning
// discs and the repeaters following, the events of the templates and the memory cell of old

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

// an entry A with its warning disc and its repeater, and the exit B after it
SignalNetwork station(bool const Compose)
{
	SignalNetwork signals{ie1, Compose};
	auto disc{light("ToA", SignalKind::distant, "zp")};
	disc.belongsTo = "A";
	auto repeater{light("IA", SignalKind::repeater, "pzb")};
	repeater.belongsTo = "A";
	// the disc before the signal it belongs to, as a scenery may have them
	signals.Add(disc);
	signals.Add(light("A", SignalKind::main, "zpcpb"));
	signals.Add(light("B", SignalKind::main, "zpcpb"));
	signals.Add(repeater);
	return signals;
}

} // namespace

TEST_CASE("a signal follows the next one, and its warning disc and repeater follow it")
{
	auto signals{station(true)};
	CHECK(shown(signals, "A") == "S1");
	CHECK(shown(signals, "ToA") == "Os1");
	CHECK(shown(signals, "IA") == "Sp1");

	signals.SetNext("A", "B");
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
	// the route on from A not known any more
	signals.SetNext("A", "");
	CHECK(signals.Ask("B", proceed(SpeedLimit::Line()), 4.0));
	CHECK(shown(signals, "A") == "S13");
}

TEST_CASE("the events of the templates ask for an intent, and for their aspect while the next signal isn't known")
{
	auto signals{station(true)};
	CHECK(signals.AskByAlias("A", "s10", 0.0));
	CHECK(shown(signals, "A") == "S10");
	CHECK(signals.Cell("A") == cell("SetVelocity", 40.0, -1.0));
	CHECK(signals.Cell("ToA") == cell("SetProximityVelocity", 500.0, 40.0));
	CHECK_FALSE(signals.Cell("IA").has_value());
	// B at stop is known now
	signals.SetNext("A", "B");
	CHECK(shown(signals, "A") == "S13");
	CHECK(signals.Cell("A") == cell("SetVelocity", 40.0, 0.0));
	CHECK(signals.AskByAlias("A", "s2", 1.0));
	CHECK(shown(signals, "A") == "S5");
	// not an aspect of the signal, and an aspect it has no stripe for: it stays at what it showed
	CHECK_FALSE(signals.AskByAlias("A", "dzwiek", 2.0));
	CHECK_FALSE(signals.AskByAlias("A", "s10a", 2.0));
	CHECK_FALSE(signals.AskByAlias("C", "s2", 2.0));
	CHECK(shown(signals, "A") == "S5");
}

TEST_CASE("with the composing turned off a signal shows the aspect its event asks for")
{
	auto signals{station(false)};
	signals.SetNext("A", "B");
	CHECK(signals.AskByAlias("A", "s2", 0.0));
	CHECK(shown(signals, "A") == "S2");
	// the warning disc keeps to its own events, but follows its signal until one comes
	CHECK(shown(signals, "ToA") == "Os2");
	CHECK(signals.AskByAlias("ToA", "os1", 0.0));
	CHECK(shown(signals, "ToA") == "Os1");
}

TEST_CASE("the substitute signal goes out after 90 seconds, unless something else was asked meanwhile")
{
	auto signals{station(true)};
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
	auto signals{station(true)};
	signals.SetNext("A", "B");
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

TEST_CASE("the automatic block follows its occupancy, on a line closed into a loop too")
{
	SignalNetwork signals{ie1, true};
	std::vector<std::string> const names{"1", "2", "3", "4", "5"};
	for (auto const &name : names)
	{
		auto block{light(name, SignalKind::block, "zcp")};
		block.head.fourAspectBlock = true;
		signals.Add(block);
	}
	for (std::size_t index{0}; index < names.size(); ++index)
	{
		signals.SetNext(names[index], names[(index + 1) % names.size()]);
		CHECK(signals.Ask(names[index], proceed(SpeedLimit::Line()), 0.0));
	}
	auto const line{[&signals, &names]()
	{
		std::string result;
		for (auto const &name : names)
			result += shown(signals, name) + " ";
		return result;
	}};
	CHECK(line() == "S2 S2 S2 S2 S2 ");
	signals.SetOccupied("4", true);
	CHECK(line() == "S2 S3 S5 S1 S2 ");
	CHECK(signals.Cell("4") == cell("SetVelocity", 0.0, 20.0));
	CHECK(signals.Cell("2") == cell("SetVelocity", -1.0, 100.0));
	signals.SetOccupied("5", true);
	signals.SetOccupied("4", false);
	CHECK(line() == "S2 S2 S3 S5 S1 ");
	signals.SetOccupied("5", false);
	CHECK(line() == "S2 S2 S2 S2 S2 ");
}

TEST_CASE("the events of the automatic block work only from the aspect before, as in the templates")
{
	SignalNetwork signals{ie1, false};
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
	auto signals{station(true)};
	signals.SetNext("B", "A");
	CHECK(signals.Ask("B", proceed(SpeedLimit::Line()), 0.0));
	CHECK(signals.AskByAlias("A", "uszk", 0.0));
	CHECK(shown(signals, "A").empty());
	CHECK(signals.Lights("A") == std::vector<int>{0, 0, 0, 0, 0});
	CHECK(signals.Cell("A") == cell("SetVelocity", 0.0, 0.0));
	CHECK(shown(signals, "ToA") == "Os1");
	CHECK(shown(signals, "B") == "S5");

	auto own{light("C", SignalKind::main, "zpcpb")};
	own.overrides["Sz"] = {cell("SetVelocity", 20.0, 0.0), {0, 0, 0, 0, 2}};
	signals.Add(own);
	CHECK(signals.AskByAlias("C", "sz1", 0.0));
	CHECK(signals.Cell("C") == cell("SetVelocity", 20.0, 0.0));
	CHECK(signals.Lights("C") == std::vector<int>{0, 0, 0, 0, 2});
}

TEST_CASE("a signal is added once, and the names of the changed ones are told once")
{
	auto signals{station(true)};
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
	SignalNetwork signals{ie1, true};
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
	auto signals{station(true)};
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
