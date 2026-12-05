/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// what a balise group of the ETCS transmits, read from the data of its trackpoint and written into it

#include "stdafx.h"
#include "world/EtcsBalise.h"

#include "world/TrackPointDefinition.h"

#include <algorithm>
#include <array>
#include <cstdlib>
#include <format>

namespace
{

struct ConditionName
{
	physics::EtcsTrackConditionKind kind;
	std::string_view name;
};

using enum physics::EtcsTrackConditionKind;

constexpr std::array<ConditionName, 14> kConditionNames{{{nonStoppingArea, "non_stopping"},
                                                         {tunnelStoppingArea, "tunnel_stopping"},
                                                         {soundHorn, "sound_horn"},
                                                         {lowerPantograph, "lower_pantograph"},
                                                         {mainSwitchOff, "main_switch_off"},
                                                         {radioHole, "radio_hole"},
                                                         {airTightness, "air_tightness"},
                                                         {regenerativeBrakeOff, "regenerative_brake_off"},
                                                         {eddyCurrentBrakeOff, "eddy_current_brake_off"},
                                                         {magneticShoeBrakeOff, "magnetic_shoe_brake_off"},
                                                         {bigMetalMasses, "big_metal_masses"},
                                                         {tractionSystem, "traction_system"},
                                                         {currentLimit, "current_limit"},
                                                         {stationPlatform, "platform"}}};

// the keys of the data of the ETCS: the others a point may have are kept as they are
constexpr std::array<std::string_view, 10> kKeys{"release", "overlap", "level", "distance", "rbc", "condition", "tsr", "mode", "text", "authority"};

// the parts of a value, by the colons between them
std::vector<std::string> parts(std::string const &Value)
{
	std::vector<std::string> result;
	std::size_t from{0};
	while (true)
	{
		auto const colon{Value.find(':', from)};
		result.push_back(Value.substr(from, colon == std::string::npos ? std::string::npos : colon - from));
		if (colon == std::string::npos)
			return result;
		from = colon + 1;
	}
}

double number(std::vector<std::string> const &Parts, std::size_t const Index, double const Default = 0.0)
{
	return Index < Parts.size() && false == Parts[Index].empty() ? std::atof(Parts[Index].c_str()) : Default;
}

std::string metres(double const Value)
{
	return std::format("{:g}", Value);
}

void readLevel(std::string const &Value, EtcsBaliseContent &Content)
{
	auto const level{Value == "shp" ? std::optional<physics::EtcsLevel>{physics::EtcsLevel::ntc} : physics::EtcsLevelNamed(Value)};
	if (false == level.has_value())
		return;
	if (false == Content.levelOrder.has_value())
		Content.levelOrder.emplace();
	Content.levelOrder->level = *level;
}

void readCondition(std::string const &Value, EtcsBaliseContent &Content)
{
	auto const bits{parts(Value)};
	auto const kind{EtcsTrackConditionNamed(bits.front())};
	if (false == kind.has_value())
		return;
	Content.conditions.push_back({*kind, number(bits, 1), number(bits, 2), static_cast<int>(number(bits, 3))});
}

void readRestriction(std::string const &Value, EtcsBaliseContent &Content)
{
	auto const bits{parts(Value)};
	Content.restrictions.push_back({number(bits, 1), number(bits, 2), number(bits, 0)});
}

void readMode(std::string const &Value, EtcsBaliseContent &Content)
{
	auto const bits{parts(Value)};
	auto const shunting{bits.front() == "sh"};
	if (false == shunting && bits.front() != "os")
		return;
	physics::EtcsModeArea area;
	area.mode = shunting ? physics::EtcsMode::shunting : physics::EtcsMode::onSight;
	area.start = number(bits, 1);
	area.length = number(bits, 2);
	area.speed = number(bits, 3, 30.0);
	Content.modeAreas.push_back(area);
}

void readEntry(std::string const &Key, std::string const &Value, EtcsBaliseContent &Content)
{
	if (Key == "release")
		Content.releaseSpeed = std::atof(Value.c_str());
	else if (Key == "overlap")
		Content.overlap = std::atof(Value.c_str());
	else if (Key == "authority")
		Content.authority = Value != "0";
	else if (Key == "level")
		readLevel(Value, Content);
	else if (Key == "distance" || Key == "rbc")
	{
		if (false == Content.levelOrder.has_value())
			Content.levelOrder.emplace();
		if (Key == "distance")
			Content.levelOrder->distance = std::atof(Value.c_str());
		else
			Content.levelOrder->rbc = std::atoi(Value.c_str());
	}
	else if (Key == "condition")
		readCondition(Value, Content);
	else if (Key == "tsr")
		readRestriction(Value, Content);
	else if (Key == "mode")
		readMode(Value, Content);
	else if (Key == "text")
		Content.text = Value;
}

std::string levelValue(physics::EtcsLevel const Level)
{
	return Level == physics::EtcsLevel::ntc ? std::string{"shp"} : std::string{physics::EtcsLevelName(Level)};
}

} // namespace

std::string_view EtcsTrackConditionName(physics::EtcsTrackConditionKind const Kind)
{
	auto const found{std::ranges::find(kConditionNames, Kind, &ConditionName::kind)};
	return found != kConditionNames.end() ? found->name : std::string_view{};
}

std::optional<physics::EtcsTrackConditionKind> EtcsTrackConditionNamed(std::string_view const Name)
{
	auto const found{std::ranges::find(kConditionNames, Name, &ConditionName::name)};
	if (found == kConditionNames.end())
		return std::nullopt;
	return found->kind;
}

bool EtcsTrackConditionValued(physics::EtcsTrackConditionKind const Kind)
{
	return Kind == tractionSystem || Kind == currentLimit || Kind == stationPlatform;
}

EtcsBaliseContent ReadEtcsBalise(TrackPointDefinition const &Point)
{
	EtcsBaliseContent content;
	content.authority = false == Point.signal.empty() || Point.kind == "signal";
	for (auto const &[key, value] : Point.data)
		readEntry(key, value, content);
	// a level order without its level isn't one
	if (content.levelOrder.has_value() && std::ranges::none_of(Point.data, [](auto const &Entry) { return Entry.first == "level"; }))
		content.levelOrder.reset();
	return content;
}

void WriteEtcsBalise(EtcsBaliseContent const &Content, TrackPointDefinition &Point)
{
	std::erase_if(Point.data, [](auto const &Entry) { return std::ranges::find(kKeys, Entry.first) != kKeys.end(); });
	Point.kind = Content.authority ? "signal" : "info";
	auto &data{Point.data};
	// a group at a signal gives the authority unless told not to
	if (false == Content.authority && false == Point.signal.empty())
		data.emplace_back("authority", "0");
	if (Content.authority)
	{
		data.emplace_back("release", metres(Content.releaseSpeed));
		data.emplace_back("overlap", metres(Content.overlap));
	}
	if (Content.levelOrder.has_value())
	{
		data.emplace_back("level", levelValue(Content.levelOrder->level));
		data.emplace_back("distance", metres(Content.levelOrder->distance));
		if (Content.levelOrder->level == physics::EtcsLevel::level2)
			data.emplace_back("rbc", std::to_string(Content.levelOrder->rbc));
	}
	for (auto const &condition : Content.conditions)
	{
		auto value{std::format("{}:{}:{}", EtcsTrackConditionName(condition.kind), metres(condition.start), metres(condition.length))};
		if (EtcsTrackConditionValued(condition.kind))
			value += std::format(":{}", condition.value);
		data.emplace_back("condition", value);
	}
	for (auto const &restriction : Content.restrictions)
		data.emplace_back("tsr", std::format("{}:{}:{}", metres(restriction.speed), metres(restriction.start), metres(restriction.length)));
	for (auto const &area : Content.modeAreas)
		data.emplace_back("mode", std::format("{}:{}:{}:{}", area.mode == physics::EtcsMode::shunting ? "sh" : "os", metres(area.start), metres(area.length), metres(area.speed)));
	if (false == Content.text.empty())
		data.emplace_back("text", Content.text);
}
