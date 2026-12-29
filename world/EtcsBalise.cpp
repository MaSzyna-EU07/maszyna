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

#include "physics/etcs/etcscurves.h"

#include "utilities/utilities.h"
#include "world/TrackPointDefinition.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdlib>
#include <format>
#include <limits>
#include <string_view>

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
constexpr std::array<std::string_view, 19> kKeys{"release",   "overlap",   "level",       "distance",   "rbc", "ack",
                                                 "condition", "tsr",       "mode",        "text",       "authority", "tsrrevoke",
                                                 "textclass", "textconfirm", "textlength", "lx",         "lxprotected", "shunting", "crossing"};
// the variants sent as the route runs over a track: "route:<track>"
constexpr std::string_view kRoutePrefix{"route:"};
// the keys of the authority, which a variant doesn't change: the signal does, by its aspect
constexpr std::array<std::string_view, 3> kCommonKeys{"release", "overlap", "authority"};

// a key of the data split into its name and the variant it belongs to, after "@": none for the content always sent
struct VariantKey
{
	std::string_view name;
	std::string_view variant;
};

VariantKey variantKey(std::string const &Key)
{
	std::string_view const key{Key};
	auto const at{key.find('@')};
	if (at == std::string_view::npos)
		return {key, {}};
	return {key.substr(0, at), key.substr(at + 1)};
}

bool etcsKey(std::string_view const Name)
{
	return std::ranges::find(kKeys, Name) != kKeys.end();
}

bool commonKey(std::string_view const Name)
{
	return std::ranges::find(kCommonKeys, Name) != kCommonKeys.end();
}

// the parts of a value, by the colons (or the Separator) between them
std::vector<std::string> parts(std::string_view const Value, char const Separator = ':')
{
	std::vector<std::string> result;
	std::size_t from{0};
	while (true)
	{
		auto const colon{Value.find(Separator, from)};
		result.emplace_back(Value.substr(from, colon == std::string::npos ? std::string::npos : colon - from));
		if (colon == std::string::npos)
			return result;
		from = colon + 1;
	}
}

// a number of the data; one that is not finite ("nan", "inf") is taken as the default
double numberOf(std::string const &Value, double const Default = 0.0)
{
	auto const value{std::atof(Value.c_str())};
	return std::isfinite(value) ? value : Default;
}

double number(std::vector<std::string> const &Parts, std::size_t const Index, double const Default = 0.0)
{
	return Index < Parts.size() && false == Parts[Index].empty() ? numberOf(Parts[Index], Default) : Default;
}

// a whole number of the data, held within the range of an int
int integer(std::vector<std::string> const &Parts, std::size_t const Index)
{
	auto const value{number(Parts, Index)};
	return static_cast<int>(std::clamp(value, static_cast<double>(std::numeric_limits<int>::min()), static_cast<double>(std::numeric_limits<int>::max())));
}

std::string metres(double const Value)
{
	return std::format("{:g}", Value);
}

std::optional<physics::EtcsLevel> levelNamed(std::string const &Name)
{
	return Name == "shp" ? std::optional<physics::EtcsLevel>{physics::EtcsLevel::ntc} : physics::EtcsLevelNamed(Name);
}

// the levels in their priority, by the commas between them; the ones not known left out
void readLevel(std::string const &Value, EtcsBaliseContent &Content)
{
	std::vector<physics::EtcsLevel> levels;
	for (auto const &name : parts(Value, ','))
		if (auto const level{levelNamed(name)}; level.has_value() && std::ranges::find(levels, *level) == levels.end())
			levels.push_back(*level);
	if (levels.empty())
		return;
	if (false == Content.levelOrder.has_value())
		Content.levelOrder.emplace();
	Content.levelOrder->level = levels.front();
	Content.levelOrder->alternatives.assign(levels.begin() + 1, levels.end());
}

// a value of the level order: its distance, its radio block centre, its acknowledgement window
void readLevelValue(std::string_view const Key, std::string const &Value, EtcsBaliseContent &Content)
{
	if (false == Content.levelOrder.has_value())
		Content.levelOrder.emplace();
	if (Key == "distance")
		Content.levelOrder->distance = numberOf(Value);
	else if (Key == "rbc")
		Content.levelOrder->rbc = std::atoi(Value.c_str());
	else
		Content.levelOrder->acknowledge = numberOf(Value);
}

void readCondition(std::string const &Value, EtcsBaliseContent &Content)
{
	auto const bits{parts(Value)};
	auto const kind{EtcsTrackConditionNamed(bits.front())};
	if (false == kind.has_value())
		return;
	Content.conditions.emplace_back(*kind, number(bits, 1), number(bits, 2), integer(bits, 3));
}

void readRestriction(std::string const &Value, EtcsBaliseContent &Content)
{
	auto const bits{parts(Value)};
	Content.restrictions.emplace_back(number(bits, 1), number(bits, 2), number(bits, 0), integer(bits, 3));
}

struct ModeAreaName
{
	physics::EtcsMode mode;
	std::string_view name;
	double speed; // [km/h] of an area which gives none: the national value
};

constexpr std::array<ModeAreaName, 3> kModeAreaNames{{{physics::EtcsMode::onSight, "os", physics::etcsvalues::onSightSpeed},
                                                      {physics::EtcsMode::shunting, "sh", physics::etcsvalues::shuntingSpeed},
                                                      {physics::EtcsMode::limitedSupervision, "ls", physics::etcsvalues::limitedSupervisionSpeed}}};

void readMode(std::string const &Value, EtcsBaliseContent &Content)
{
	auto const bits{parts(Value)};
	auto const named{std::ranges::find(kModeAreaNames, std::string_view{bits.front()}, &ModeAreaName::name)};
	if (named == kModeAreaNames.end())
		return;
	physics::EtcsModeArea area;
	area.mode = named->mode;
	area.start = number(bits, 1);
	area.length = number(bits, 2);
	area.speed = number(bits, 3, named->speed);
	Content.modeAreas.push_back(area);
}

std::string_view modeAreaName(physics::EtcsMode const Mode)
{
	auto const named{std::ranges::find(kModeAreaNames, Mode, &ModeAreaName::mode)};
	return named != kModeAreaNames.end() ? named->name : kModeAreaNames.front().name;
}

void readCrossing(std::string const &Value, bool const Protected, EtcsBaliseContent &Content)
{
	auto const bits{parts(Value)};
	physics::EtcsLevelCrossing crossing;
	crossing.id = integer(bits, 0);
	crossing.isProtected = Protected;
	if (false == Protected)
	{
		crossing.start = number(bits, 1);
		crossing.length = number(bits, 2);
		crossing.speed = number(bits, 3);
		crossing.stopArea = number(bits, 4, -1.0);
	}
	Content.levelCrossings.push_back(crossing);
}

// a value of the text message: its class, its acknowledgement, its length
void readText(std::string_view const Key, std::string const &Value, EtcsBaliseContent &Content)
{
	if (Key == "text")
		Content.text.text = Value;
	else if (Key == "textclass")
		Content.text.important = std::atoi(Value.c_str()) != 0;
	else if (Key == "textconfirm")
		Content.text.confirm = std::clamp(std::atoi(Value.c_str()), 0, 3);
	else
		Content.text.length = numberOf(Value);
}

// "disc", or "disc:<from m>:<length m>" with the place of the crossing
void readCrossingDisc(std::string const &Value, EtcsBaliseContent &Content)
{
	auto const bits{parts(Value)};
	Content.crossingDisc = false == bits.empty() && bits.front() == "disc";
	if (bits.size() < 2)
		return;
	Content.crossingStart = number(bits, 1, -1.0);
	Content.crossingLength = number(bits, 2, Content.crossingLength);
}

EtcsBaliseShunting shuntingNamed(std::string_view const Name)
{
	using enum EtcsBaliseShunting;
	if (Name == "signal")
		return signal;
	if (Name == "stop")
		return stop;
	return none;
}

void readEntry(std::string_view const Key, std::string const &Value, EtcsBaliseContent &Content)
{
	if (Key == "release")
		Content.releaseSpeed = numberOf(Value);
	else if (Key == "overlap")
		Content.overlap = numberOf(Value);
	else if (Key == "authority")
		Content.authority = Value != "0";
	else if (Key == "level")
		readLevel(Value, Content);
	else if (Key == "distance" || Key == "rbc" || Key == "ack")
		readLevelValue(Key, Value, Content);
	else if (Key == "condition")
		readCondition(Value, Content);
	else if (Key == "tsr")
		readRestriction(Value, Content);
	else if (Key == "lx" || Key == "lxprotected")
		readCrossing(Value, Key == "lxprotected", Content);
	else if (Key == "tsrrevoke")
		Content.revokedRestrictions.push_back(std::atoi(Value.c_str()));
	else if (Key == "mode")
		readMode(Value, Content);
	else if (Key == "shunting")
		Content.shunting = shuntingNamed(Value);
	else if (Key == "crossing")
		readCrossingDisc(Value, Content);
	else if (Key.starts_with("text"))
		readText(Key, Value, Content);
}

std::string levelValue(physics::EtcsLevel const Level)
{
	return Level == physics::EtcsLevel::ntc ? std::string{"shp"} : std::string{physics::EtcsLevelName(Level)};
}

// the levels of the order in their priority
std::string levelsValue(EtcsBaliseLevelOrder const &Order)
{
	auto value{levelValue(Order.level)};
	for (auto const level : Order.alternatives)
		value += "," + levelValue(level);
	return value;
}

// the entries of the variant read into the content. returns: true if one of them gives a level
bool readVariant(TrackPointDefinition const &Point, std::string_view const Variant, EtcsBaliseContent &Content)
{
	auto levelGiven{false};
	for (auto const &[key, value] : Point.data)
	{
		auto const split{variantKey(key)};
		if (split.variant != Variant || (false == Variant.empty() && commonKey(split.name)))
			continue;
		readEntry(split.name, value, Content);
		levelGiven = levelGiven || split.name == "level";
	}
	return levelGiven;
}

// [bits] of the packets the content makes, about: SUBSET-026 chapter 7
int contentBits(EtcsBaliseContent const &Content)
{
	auto const count = [](auto const &Items) { return static_cast<int>(Items.size()); };
	auto bits{0};
	if (Content.authority)
		bits += 450; // the authority (12), the speed profile (27), the gradients (21), stop if in staff responsible (137)
	if (Content.levelOrder.has_value())
		bits += Content.levelOrder->Orders(physics::EtcsLevel::level2) ? 175 : 60; // the order (41), the session and network (42, 45)
	if (false == Content.conditions.empty())
		bits += 50 + 35 * count(Content.conditions);
	bits += 70 * count(Content.restrictions) + 30 * count(Content.revokedRestrictions) + 75 * count(Content.levelCrossings);
	if (false == Content.modeAreas.empty())
		bits += 50 + 45 * count(Content.modeAreas);
	if (false == Content.text.text.empty())
		bits += 100 + 8 * static_cast<int>(Content.text.text.size());
	if (Content.shunting != EtcsBaliseShunting::none)
		bits += 24; // danger for shunting (132)
	if (Content.crossingDisc)
		bits += 75; // the crossing of the disc (88)
	return bits;
}

// the content is one missing which could be dangerous (SUBSET-091 ETCS_TR07)
bool critical(EtcsBaliseContent const &Content)
{
	return Content.levelOrder.has_value() || false == Content.restrictions.empty() || false == Content.revokedRestrictions.empty();
}

// the name of a key of the variant
std::string keyOf(std::string_view const Name, std::string_view const Variant)
{
	return Variant.empty() ? std::string{Name} : std::format("{}@{}", Name, Variant);
}

// the text message, with those of its values which differ from the default
template <typename Data>
void writeText(physics::EtcsTrackText const &Text, Data &Entries, std::string_view const Variant)
{
	if (Text.text.empty())
		return;
	Entries.emplace_back(keyOf("text", Variant), Text.text);
	if (Text.important)
		Entries.emplace_back(keyOf("textclass", Variant), "1");
	if (Text.confirm > 0)
		Entries.emplace_back(keyOf("textconfirm", Variant), std::to_string(Text.confirm));
	if (Text.length >= 0.0)
		Entries.emplace_back(keyOf("textlength", Variant), metres(Text.length));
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

EtcsBaliseContent ReadEtcsBalise(TrackPointDefinition const &Point, std::vector<std::string> const &Variants)
{
	EtcsBaliseContent content;
	content.authority = false == Point.signal.empty() || Point.kind == "signal";
	auto levelGiven{readVariant(Point, {}, content)};
	// each variant adds its lists to those always sent, and gives its level order and text instead of theirs
	for (auto const &name : Variants)
	{
		if (name.empty())
			continue;
		EtcsBaliseContent variant;
		if (readVariant(Point, name, variant))
		{
			content.levelOrder = variant.levelOrder;
			levelGiven = true;
		}
		content.conditions.insert(content.conditions.end(), variant.conditions.begin(), variant.conditions.end());
		content.restrictions.insert(content.restrictions.end(), variant.restrictions.begin(), variant.restrictions.end());
		content.modeAreas.insert(content.modeAreas.end(), variant.modeAreas.begin(), variant.modeAreas.end());
		content.revokedRestrictions.insert(content.revokedRestrictions.end(), variant.revokedRestrictions.begin(), variant.revokedRestrictions.end());
		content.levelCrossings.insert(content.levelCrossings.end(), variant.levelCrossings.begin(), variant.levelCrossings.end());
		if (false == variant.text.text.empty())
			content.text = variant.text;
	}
	// a level order without its level isn't one
	if (false == levelGiven)
		content.levelOrder.reset();
	return content;
}

EtcsBaliseContent ReadEtcsBalise(TrackPointDefinition const &Point, std::string_view const Variant)
{
	return ReadEtcsBalise(Point, Variant.empty() ? std::vector<std::string>{} : std::vector<std::string>{std::string{Variant}});
}

std::string_view EtcsRouteVariantTrack(std::string_view const Variant)
{
	return Variant.starts_with(kRoutePrefix) ? Variant.substr(kRoutePrefix.size()) : std::string_view{};
}

std::string EtcsRouteVariant(std::string_view const Track)
{
	return std::format("{}{}", kRoutePrefix, ToLower(std::string{Track}));
}

EtcsBaliseContent ReadEtcsBaliseVariant(TrackPointDefinition const &Point, std::string_view const Variant)
{
	if (Variant.empty())
		return ReadEtcsBalise(Point);
	EtcsBaliseContent content;
	if (false == readVariant(Point, Variant, content))
		content.levelOrder.reset();
	return content;
}

std::vector<std::string> EtcsBaliseVariants(TrackPointDefinition const &Point)
{
	std::vector<std::string> variants;
	for (auto const &[key, value] : Point.data)
	{
		auto const split{variantKey(key)};
		if (false == split.variant.empty() && etcsKey(split.name) && std::ranges::find(variants, split.variant) == variants.end())
			variants.emplace_back(split.variant);
	}
	return variants;
}

namespace
{

// what a group alone is written with: its kind, and what its authority is
void writeGroup(EtcsBaliseContent const &Content, TrackPointDefinition &Point)
{
	auto &data{Point.data};
	// a stop marker stays one
	if (Point.kind != kEtcsMarkerKind)
		Point.kind = Content.authority ? "signal" : "info";
	// a group at a signal gives the authority unless told not to
	if (false == Content.authority && false == Point.signal.empty())
		data.emplace_back("authority", "0");
	if (Content.authority)
	{
		data.emplace_back("release", metres(Content.releaseSpeed));
		data.emplace_back("overlap", metres(Content.overlap));
	}
}

template <typename Data> void writeLevelOrder(EtcsBaliseLevelOrder const &Order, Data &Entries, std::string_view const Variant)
{
	Entries.emplace_back(keyOf("level", Variant), levelsValue(Order));
	Entries.emplace_back(keyOf("distance", Variant), metres(Order.distance));
	if (Order.Orders(physics::EtcsLevel::level2))
		Entries.emplace_back(keyOf("rbc", Variant), std::to_string(Order.rbc));
	if (Order.acknowledge >= 0.0)
		Entries.emplace_back(keyOf("ack", Variant), metres(Order.acknowledge));
}

template <typename Data> void writeLevelCrossings(std::vector<physics::EtcsLevelCrossing> const &Crossings, Data &Entries, std::string_view const Variant)
{
	for (auto const &crossing : Crossings)
	{
		if (crossing.isProtected)
		{
			Entries.emplace_back(keyOf("lxprotected", Variant), std::to_string(crossing.id));
			continue;
		}
		auto value{std::format("{}:{}:{}:{}", crossing.id, metres(crossing.start), metres(crossing.length), metres(crossing.speed))};
		if (crossing.stopArea >= 0.0)
			value += std::format(":{}", metres(crossing.stopArea));
		Entries.emplace_back(keyOf("lx", Variant), value);
	}
}

} // namespace

void WriteEtcsBalise(EtcsBaliseContent const &Content, TrackPointDefinition &Point, std::string_view const Variant)
{
	std::erase_if(Point.data, [Variant](auto const &Entry) {
		auto const split{variantKey(Entry.first)};
		return split.variant == Variant && etcsKey(split.name);
	});
	auto &data{Point.data};
	if (Variant.empty())
		writeGroup(Content, Point);
	if (Content.levelOrder.has_value())
		writeLevelOrder(*Content.levelOrder, data, Variant);
	for (auto const &condition : Content.conditions)
	{
		auto value{std::format("{}:{}:{}", EtcsTrackConditionName(condition.kind), metres(condition.start), metres(condition.length))};
		if (EtcsTrackConditionValued(condition.kind))
			value += std::format(":{}", condition.value);
		data.emplace_back(keyOf("condition", Variant), value);
	}
	for (auto const &restriction : Content.restrictions)
	{
		auto value{std::format("{}:{}:{}", metres(restriction.speed), metres(restriction.start), metres(restriction.length))};
		if (restriction.id != 0)
			value += std::format(":{}", restriction.id);
		data.emplace_back(keyOf("tsr", Variant), value);
	}
	for (auto const id : Content.revokedRestrictions)
		data.emplace_back(keyOf("tsrrevoke", Variant), std::to_string(id));
	writeLevelCrossings(Content.levelCrossings, data, Variant);
	for (auto const &area : Content.modeAreas)
		data.emplace_back(keyOf("mode", Variant), std::format("{}:{}:{}:{}", modeAreaName(area.mode), metres(area.start), metres(area.length), metres(area.speed)));
	writeText(Content.text, data, Variant);
	if (Content.shunting != EtcsBaliseShunting::none)
		data.emplace_back(keyOf("shunting", Variant), Content.shunting == EtcsBaliseShunting::signal ? "signal" : "stop");
	if (Content.crossingDisc)
	{
		auto value{std::string{"disc"}};
		if (Content.crossingStart >= 0.0)
			value += std::format(":{}:{}", metres(Content.crossingStart), metres(Content.crossingLength));
		data.emplace_back(keyOf("crossing", Variant), value);
	}
}

EtcsBaliseGroupSize EtcsBaliseCount(TrackPointDefinition const &Point)
{
	int constexpr telegramBits{830};
	int constexpr mostBalises{8};
	EtcsBaliseGroupSize size;
	auto const always{ReadEtcsBalise(Point)};
	auto const variants{EtcsBaliseVariants(Point)};
	size.critical = critical(always);
	size.switchable = always.authority || false == variants.empty();
	auto largest{0};
	for (auto const &variant : variants)
	{
		auto const content{ReadEtcsBaliseVariant(Point, variant)};
		size.critical = size.critical || critical(content);
		largest = std::max(largest, contentBits(content));
	}
	size.bits = contentBits(always) + largest;
	auto const least{size.critical || size.switchable ? 2 : 1};
	size.count = std::clamp(std::max(least, (size.bits + telegramBits - 1) / telegramBits), 1, mostBalises);
	return size;
}

void RemoveEtcsBaliseVariant(TrackPointDefinition &Point, std::string_view const Variant)
{
	if (Variant.empty())
		return;
	std::erase_if(Point.data, [Variant](auto const &Entry) { return variantKey(Entry.first).variant == Variant; });
}
