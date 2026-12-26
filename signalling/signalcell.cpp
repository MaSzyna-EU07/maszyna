/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "signalling/signalcell.h"

#include <algorithm>
#include <array>
#include <iterator>
#include <memory>
#include <span>
#include <utility>

namespace signalling {

namespace {

// the value of the cell for the line speed, and for what the signal doesn't tell
double constexpr noLimit{-1.0};

double valueOf(std::optional<SpeedLimit> const &Speed)
{
	return Speed.has_value() && Speed->kmh.has_value() ? *Speed->kmh : noLimit;
}

double valueOf(Expectation const &Ahead)
{
	using enum Expect;
	switch (Ahead.expect)
	{
	case stop:
		return 0.0;
	case speed:
		return Ahead.speed;
	case lineSpeed:
		// S3 of the automatic block tells of two blocks free, which the templates write as 100
		return Ahead.blocksFree > 0 ? 100.0 : noLimit;
	default:
		return noLimit;
	}
}

// the stop of a signal and the shunting: the trains and the shunting share the one command of the cell
std::optional<SignalCell> shuntingCell(Indication const &Told, CellContext const &Context)
{
	if (Told.shunting == Shunting::permitted)
		return SignalCell{"ShuntVelocity", static_cast<double>(Told.shuntingSpeed.value_or(Context.shuntingSpeed)), 0.0};
	if (Told.shunting == Shunting::forbidden)
		return SignalCell{"ShuntVelocity", 0.0, 0.0};
	return std::nullopt;
}

struct AliasSpec
{
	std::string_view event;
	std::string_view aspect;
	int shuntingSpeed{0}; // [km/h] 0: not given
};

std::array<AliasSpec, 40> const mainAliases{{{"s1", "S1"},
                                             {"s1a", "S1a"},
                                             {"s2", "S2"},
                                             {"s3", "S3"},
                                             {"s4", "S4"},
                                             {"s5", "S5"},
                                             {"s5a", "S5"},
                                             {"s6", "S6"},
                                             {"s7", "S7"},
                                             {"s8", "S8"},
                                             {"s9", "S9"},
                                             {"s10", "S10"},
                                             {"s11", "S11"},
                                             {"s12", "S12"},
                                             {"s13", "S13"},
                                             {"s10a", "S10a"},
                                             {"s11a", "S11a"},
                                             {"s12a", "S12a"},
                                             {"s13a", "S13a"},
                                             {"sbls2", "S2"},
                                             {"sbls10", "S10"},
                                             {"s4new", "S4"},
                                             {"s4old", "S-odw2"},
                                             {"sv40", "S-odw1"},
                                             {"sr1", "Sr1"},
                                             {"sr2", "Sr2"},
                                             {"sr3", "Sr3"},
                                             {"sz", "Sz"},
                                             {"sz1", "Sz"},
                                             {"sz2", "Sz"},
                                             {"ms1", "Ms1"},
                                             {"ms2", "Ms2", 25},
                                             {"ms15", "Ms2", 15},
                                             {"m40", "Ms2", 40},
                                             {"m1", "M1"},
                                             {"m2", "M2", 25},
                                             {"z1", "Z1"},
                                             {"z2", "Z2", 25},
                                             {"osp1", "Osp1"},
                                             {"osp2", "Osp2"}}};

std::array<AliasSpec, 5> const shapedDistantAliases{{{"od1", "Od1"}, {"od2", "Od2"}, {"ot1", "Ot1"}, {"ot2", "Ot2"}, {"ot3", "Ot3"}}};

AliasSpec const *specOf(std::span<AliasSpec const> const Specs, std::string_view const Event)
{
	auto const found{std::ranges::find(Specs, Event, &AliasSpec::event)};
	return found != Specs.end() ? std::to_address(found) : nullptr;
}

// the aspect of a warning disc or a repeater: the templates name both by the aspect of the disc (os1), the repeaters by their
// own too (sp1). a disc without the lamps of the aspect shows the next more restrictive one: os2 of a disc of one orange lamp
// lights Os4
std::optional<std::string> discAspect(std::string_view const Event, SignallingSystem const &System, Head const &Signal)
{
	if (Signal.arms > 0)
	{
		auto const *spec{specOf(shapedDistantAliases, Event)};
		return spec != nullptr && System.CanShow(spec->aspect, Signal) ? std::optional{std::string{spec->aspect}} : std::nullopt;
	}
	if (Event.size() < 3 || false == (Event.starts_with("os") || Event.starts_with("sp")))
		return std::nullopt;
	std::string const prefix{Signal.kind == SignalKind::repeater ? "Sp" : "Os"};
	auto const number{Event.substr(2)};
	if (number == "4old")
	{
		auto const old{prefix + "-odw"};
		return System.CanShow(old, Signal) ? std::optional{old} : std::nullopt;
	}
	// from the line speed to the stop
	std::string_view constexpr order{"2341"};
	for (auto place{number.size() == 1 ? order.find(number) : std::string_view::npos}; place < order.size(); ++place)
	{
		if (auto aspect{prefix + order[place]}; System.CanShow(aspect, Signal))
			return aspect;
	}
	return std::nullopt;
}

// the shaped shunting disc answers to the names of the light one, and a main signal to the end of the shunting by its stop
std::string_view shuntingAspect(std::string_view const Name, Head const &Signal)
{
	if (Signal.kind == SignalKind::main && Name == "Ms1")
		return "S1";
	if (Signal.kind != SignalKind::shunting || false == Signal.lamps.empty())
		return Name;
	if (Name == "Ms1")
		return "M1";
	return Name == "Ms2" ? "M2" : Name;
}

// the templates of the old head of two green lamps name the reduced speed by both of them as S10
std::string_view oldAspect(std::string_view const Name, SignallingSystem const &System, Head const &Signal)
{
	return Name == "S10" && false == System.CanShow(Name, Signal) && System.CanShow("S-odw1", Signal) ? "S-odw1" : Name;
}

// the last signal of the automatic block is spoken to as the warning disc of the entry signal as well
std::string_view blockEvent(std::string_view const Event, Head const &Signal)
{
	static std::array<std::pair<std::string_view, std::string_view>, 4> const events{{{"os1", "s5"}, {"os2", "s2"}, {"os3", "s3"}, {"os4", "s4"}}};
	if (Signal.kind != SignalKind::block || false == Signal.lastAutomatic)
		return Event;
	auto const found{std::ranges::find(events, Event, &std::pair<std::string_view, std::string_view>::first)};
	return found != events.end() ? found->second : Event;
}

// the events of the automatic block work only from the aspect before, so that one coming late changes nothing
CellCondition conditionOf(std::string_view const Event, Head const &Signal)
{
	if (Event == "sbls2")
		return {noLimit, 0.0};
	if (Event == "sbls10")
		return {40.0, 0.0};
	if (Signal.kind != SignalKind::block)
		return {};
	if (Event == "s1")
		return {noLimit, std::nullopt};
	if (Event == "s2")
		return {noLimit, Signal.fourAspectBlock ? 100.0 : 0.0};
	if (Event == "s3")
		return {noLimit, 0.0};
	if (Event == "s5")
		return {0.0, 20.0};
	if (Event == "s5a")
		return {0.0, std::nullopt};
	return {};
}

} // namespace

std::optional<SignalCell> CellOf(Indication const &Told, SignalKind const Kind, CellContext const &Context)
{
	if (Kind == SignalKind::repeater)
		return std::nullopt;
	if (Kind == SignalKind::distant)
		return SignalCell{"SetProximityVelocity", Context.distance, valueOf(Told.ahead)};
	if (Kind == SignalKind::crossing)
		return SignalCell{"PointVelocity", Told.crossingSpeed.has_value() ? *Told.crossingSpeed : noLimit, Context.distance};
	using enum Authority;
	switch (Told.train)
	{
	case none:
		return shuntingCell(Told, Context);
	case stop:
		if (Told.shunting == Shunting::permitted)
			return shuntingCell(Told, Context);
		return SignalCell{"SetVelocity", 0.0, 0.0};
	case stopThenOnSight:
		// the AI goes on at 20 km/h
		return SignalCell{"SetVelocity", 0.0, 20.0};
	case onSight:
		// the dark last signal of the automatic block gives no speed: that of the stop of the automatic block
		return SignalCell{"SetVelocity", Told.speed.has_value() ? valueOf(Told.speed) : 20.0, 0.0};
	default:
		return SignalCell{"SetVelocity", valueOf(Told.speed), valueOf(Told.ahead)};
	}
}

int AnnouncingEvent(Indication const &Told, SignalKind const Kind)
{
	auto const ahead{Kind == SignalKind::distant || Kind == SignalKind::repeater ? Told.ahead : ExpectationOf(Told)};
	using enum Expect;
	switch (ahead.expect)
	{
	case proceed:
	case lineSpeed:
		return 2;
	case speed:
		return ahead.speed >= 100 ? 3 : 4;
	default:
		return 1;
	}
}

bool CellCondition::Holds(std::optional<SignalCell> const &Cell) const
{
	if (false == value1.has_value() && false == value2.has_value())
		return true;
	return Cell.has_value() && value1.value_or(Cell->value1) == Cell->value1 && value2.value_or(Cell->value2) == Cell->value2;
}

std::optional<SignalAlias> ReadAlias(std::string_view const Event, SignallingSystem const &System, Head const &Signal)
{
	SignalAlias result;
	if (Event == "uszk" || Event == "ciemny" || (Event == "off" && Signal.kind == SignalKind::crossing))
	{
		result.request.dark = true;
		return result;
	}
	if (Event == "w24" || Event == "w24off")
	{
		if (false == Signal.leftTrackIndicator)
			return std::nullopt;
		result.leftTrack = Event == "w24";
		return result;
	}
	std::string name;
	if (Signal.kind == SignalKind::distant || Signal.kind == SignalKind::repeater)
	{
		auto aspect{discAspect(Event, System, Signal)};
		if (false == aspect.has_value())
			return std::nullopt;
		name = std::move(*aspect);
	}
	else
	{
		auto const *spec{specOf(mainAliases, blockEvent(Event, Signal))};
		if (spec == nullptr)
			return std::nullopt;
		name = oldAspect(shuntingAspect(spec->aspect, Signal), System, Signal);
		if (false == System.CanShow(name, Signal))
			return std::nullopt;
		if (Event == "sz2")
		{
			// the fault is drawn for the head of five lamps only
			if (Signal.lamps != "zpcpb")
				return std::nullopt;
			result.request.lights = {1, 1, 1, 2, 2};
		}
		if (spec->shuntingSpeed > 0)
			result.request.shuntingSpeed = spec->shuntingSpeed;
	}
	result.request.aspect = Aspect{name};
	result.request.intent = IntentOf(System.Interpret(*result.request.aspect, Signal));
	result.condition = conditionOf(Event, Signal);
	return result;
}

std::vector<std::string_view> AliasesOf(SignallingSystem const &System, Head const &Signal)
{
	// those which stand for no aspect of their own, and those of the warning discs and the repeaters, which discAspect() reads
	static std::vector<std::string_view> const known{[]()
	{
		std::vector<std::string_view> names{"uszk", "ciemny", "off", "w24", "w24off", "os1", "os2", "os3", "os4", "os4old", "sp1", "sp2", "sp3", "sp4", "sp4old"};
		std::ranges::transform(mainAliases, std::back_inserter(names), &AliasSpec::event);
		std::ranges::transform(shapedDistantAliases, std::back_inserter(names), &AliasSpec::event);
		return names;
	}()};
	std::vector<std::string_view> result;
	std::ranges::copy_if(known, std::back_inserter(result), [&System, &Signal](std::string_view const Event) { return ReadAlias(Event, System, Signal).has_value(); });
	return result;
}

} // namespace signalling
