/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the telegram of a balise group of the ETCS in the panel of the ATP tool

#include "stdafx.h"
#include "application/editormodeatpetcs.h"
#include "application/editormodeshared.h"

#include "editor/editorFormat.hpp"
#include "imgui/imgui.h"
#include "utilities/translation.h"
#include "world/TrackPointDefinition.h"

#include <algorithm>
#include <array>
#include <cstddef>
#include <format>
#include <string>
#include <vector>

namespace
{

using physics::EtcsTrackConditionKind;

float constexpr kNumberWidth{80.0f};

// a number typed into its field: true once the field is left with a changed value
bool numberField(char const *Label, double &Value, double const Low, double const High, char const *Format)
{
	ImGui::SetNextItemWidth(kNumberWidth);
	ImGui::InputDouble(Label, &Value, 0.0, 0.0, Format);
	if (false == ImGui::IsItemDeactivatedAfterEdit())
		return false;
	Value = std::clamp(Value, Low, High);
	return true;
}

template <std::size_t Size_> bool comboField(char const *Label, int &Value, std::array<char const *, Size_> const &Items, float const Width)
{
	ImGui::SetNextItemWidth(Width);
	return ImGui::Combo(Label, &Value, Items.data(), static_cast<int>(Items.size()));
}

// the kinds of the track conditions, in the order of physics::EtcsTrackConditionKind, with the signs of the PKP PLK (Ie-1) which
// stand at them
std::array<char const *, 14> conditionLabels()
{
	return {STR_C("Non-stopping area"),
	        STR_C("Tunnel stopping area (W ETCS 14)"),
	        STR_C("Sound horn (W 6, W 6b, W 7, W ETCS 13)"),
	        STR_C("Powerless: lower the pantograph (We 1, We 2 ... We 3)"),
	        STR_C("Neutral section: main switch off (We 8 ... We 9)"),
	        STR_C("Radio hole"),
	        STR_C("Air tightness"),
	        STR_C("Regenerative brake off (W ETCS 15)"),
	        STR_C("Eddy current brake off (W ETCS 15)"),
	        STR_C("Magnetic shoe brake off (W ETCS 15)"),
	        STR_C("Big metal masses"),
	        STR_C("Change of the traction system (We 10)"),
	        STR_C("Allowed current"),
	        STR_C("Station platform")};
}

// the conditions which start at a place and have no length
bool atPlace(EtcsTrackConditionKind const Kind)
{
	return Kind == EtcsTrackConditionKind::tractionSystem || Kind == EtcsTrackConditionKind::currentLimit;
}

// a button which starts picking the place on the tracks, or gives it up when it's picked already
void pickButton(char const *Id, std::optional<EtcsPick> &Pick, EtcsPick const &What)
{
	ImGui::SameLine();
	auto const active{Pick == What};
	if (active)
		ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.85f, 0.55f, 0.1f, 1.0f));
	if (ImGui::SmallButton(std::format("{}##{}", STR_C("Pick##track"), Id).c_str()))
		Pick = active ? std::nullopt : std::optional<EtcsPick>{What};
	if (active)
		ImGui::PopStyleColor();
	item_tooltip("Picks the place by a click on the tracks ahead of the group, along the route the switches are set to; once more gives it up");
}

bool renderAuthority(EtcsBaliseContent &Content, bool const BoundToSignal)
{
	ImGui::SeparatorText(STR_C("Movement authority"));
	auto changed{ImGui::Checkbox(STR_C("The authority of the route ahead"), &Content.authority)};
	item_tooltip("The group gives the trains the authority of the route set ahead of it: up to the first signal at stop, with the speeds of the tracks and their gradients, as the encoder at a signal does (packets 12, 21, 27). "
	             "A train in staff responsible passing it while the signal shows stop trips (packet 137). On for a group at a signal");
	if (BoundToSignal && false == Content.authority)
		ImGui::TextDisabled("%s", STR_C("It belongs to a signal, but gives no authority"));
	if (false == Content.authority)
		return changed;
	changed = numberField(STR_C("Release speed (km/h)"), Content.releaseSpeed, 0.0, 40.0, "%.0f") || changed;
	item_tooltip("The speed the train may approach the end of the authority at, close to it: 15 km/h; 0 to work it out on board");
	changed = numberField(STR_C("Overlap (m)"), Content.overlap, 0.0, 300.0, "%.0f") || changed;
	item_tooltip("The danger point beyond the end of the authority: the overlap behind the signal, 50 m, 100 m for an entry faster than 60 km/h (Ie-4)");
	return changed;
}

int levelIndex(physics::EtcsLevel const Level)
{
	switch (Level)
	{
	case physics::EtcsLevel::level0: return 0;
	case physics::EtcsLevel::level2: return 2;
	case physics::EtcsLevel::ntc: return 3;
	default: return 1;
	}
}

physics::EtcsLevel levelOfIndex(int const Index)
{
	std::array const levels{physics::EtcsLevel::level0, physics::EtcsLevel::level1, physics::EtcsLevel::level2, physics::EtcsLevel::ntc};
	return levels[std::clamp(Index, 0, 3)];
}

bool renderLevelOrder(EtcsBaliseContent &Content, std::optional<EtcsPick> &Pick)
{
	ImGui::SeparatorText(STR_C("Level transition"));
	auto ordered{Content.levelOrder.has_value()};
	auto changed{false};
	if (ImGui::Checkbox(STR_C("Order a level transition"), &ordered))
	{
		if (ordered)
			Content.levelOrder.emplace();
		else
			Content.levelOrder.reset();
		changed = true;
	}
	item_tooltip("The trains change to the level given past the border, the distance given ahead of the group (packet 41), as the signs W ETCS 4/5 (level 1), 7/8 (level 2) and 6/9 (leaving the ETCS) mark it. "
	             "Into level 2 the train calls the radio block centre given (packet 42). A transition to SHP or level 0 is acknowledged by the driver");
	if (false == Content.levelOrder.has_value())
		return changed;
	auto &order{*Content.levelOrder};
	std::array const levels{STR_C("Level 0"), STR_C("Level 1"), STR_C("Level 2"), STR_C("SHP (national system)")};
	auto level{levelIndex(order.level)};
	if (comboField(STR_C("Level##transition"), level, levels, 160.0f))
	{
		order.level = levelOfIndex(level);
		changed = true;
	}
	changed = numberField(STR_C("m to the border"), order.distance, 0.0, 5000.0, "%.0f") || changed;
	pickButton("border", Pick, {EtcsPick::List::levelBorder, 0, false});
	if (order.level != physics::EtcsLevel::level2)
		return changed;
	ImGui::SetNextItemWidth(kNumberWidth);
	ImGui::InputInt(STR_C("Radio block centre"), &order.rbc, 0, 0);
	if (ImGui::IsItemDeactivatedAfterEdit())
	{
		order.rbc = std::max(order.rbc, 1);
		changed = true;
	}
	return changed;
}

bool renderConditionValue(physics::EtcsTrackCondition &Condition)
{
	switch (Condition.kind)
	{
	case EtcsTrackConditionKind::tractionSystem:
	{
		std::array const systems{STR_C("Not electrified"), STR_C("AC 25 kV 50 Hz"), STR_C("AC 15 kV 16.7 Hz"), STR_C("DC 3 kV"), STR_C("DC 1.5 kV"), STR_C("DC 600/750 V")};
		Condition.value = std::clamp(Condition.value, 0, 5);
		return comboField(STR_C("System"), Condition.value, systems, 160.0f);
	}
	case EtcsTrackConditionKind::currentLimit:
	{
		auto current{static_cast<double>(Condition.value)};
		if (false == numberField(STR_C("Current (A)"), current, 0.0, 10000.0, "%.0f"))
			return false;
		Condition.value = static_cast<int>(current);
		return true;
	}
	case EtcsTrackConditionKind::stationPlatform:
	{
		std::array const sides{STR_C("On the left"), STR_C("On the right"), STR_C("On both sides")};
		auto side{std::clamp(Condition.value, 1, 3) - 1};
		if (false == comboField(STR_C("Side"), side, sides, 160.0f))
			return false;
		Condition.value = side + 1;
		return true;
	}
	default: return false;
	}
}

// a condition of the list: its kind, where it is, its value. Erase: set when it's to go
bool renderCondition(physics::EtcsTrackCondition &Condition, bool &Erase, std::optional<EtcsPick> &Pick, int const Index)
{
	auto const labels{conditionLabels()};
	auto kind{static_cast<int>(Condition.kind)};
	auto changed{false};
	if (comboField("##kind", kind, labels, 300.0f))
	{
		Condition.kind = static_cast<EtcsTrackConditionKind>(kind);
		changed = true;
	}
	ImGui::SameLine();
	Erase = ImGui::SmallButton("x");
	changed = numberField(STR_C("m from the group"), Condition.start, 0.0, 10000.0, "%.0f") || changed;
	pickButton("start", Pick, {EtcsPick::List::condition, Index, false});
	if (false == atPlace(Condition.kind))
	{
		changed = numberField(STR_C("m long"), Condition.length, 0.0, 10000.0, "%.0f") || changed;
		pickButton("end", Pick, {EtcsPick::List::condition, Index, true});
	}
	return renderConditionValue(Condition) || changed;
}

bool renderConditions(EtcsBaliseContent &Content, std::optional<EtcsPick> &Pick)
{
	ImGui::SeparatorText(STR_C("Track conditions"));
	item_tooltip("What the trains are to do over a stretch ahead of the group (packets 39, 40, 67, 68, 69): the ETCS announces it on the DMI as the train comes near, and the driver acts on it; a train whose interface carries it out lowers the pantographs by itself. "
	             "The conditions a group gives replace those the train has from where the first of them starts");
	auto changed{false};
	auto erased{-1};
	for (int i = 0; i < static_cast<int>(Content.conditions.size()); ++i)
	{
		ImGui::PushID(i);
		auto erase{false};
		changed = renderCondition(Content.conditions[i], erase, Pick, i) || changed;
		if (erase)
			erased = i;
		ImGui::PopID();
	}
	if (erased >= 0)
	{
		Content.conditions.erase(Content.conditions.begin() + erased);
		changed = true;
	}
	if (ImGui::SmallButton(STR_C("Add a track condition")))
	{
		physics::EtcsTrackCondition condition;
		condition.kind = EtcsTrackConditionKind::mainSwitchOff;
		condition.start = 200.0;
		condition.length = 100.0;
		Content.conditions.push_back(condition);
		changed = true;
	}
	return changed;
}

bool renderRestrictions(EtcsBaliseContent &Content, std::optional<EtcsPick> &Pick)
{
	ImGui::SeparatorText(STR_C("Temporary speed restrictions"));
	item_tooltip("A speed the trains keep over a stretch ahead of the group, until the whole train is past it (packet 65): the speed of a restriction signed W 8, W 9 and W 14. "
	             "A restriction given again over the same stretch replaces the one there");
	auto changed{false};
	auto erased{-1};
	for (int i = 0; i < static_cast<int>(Content.restrictions.size()); ++i)
	{
		ImGui::PushID(i);
		auto &restriction{Content.restrictions[i]};
		changed = numberField(STR_C("km/h"), restriction.speed, 5.0, 300.0, "%.0f") || changed;
		ImGui::SameLine();
		if (ImGui::SmallButton("x"))
			erased = i;
		changed = numberField(STR_C("m from the group##tsr"), restriction.start, 0.0, 10000.0, "%.0f") || changed;
		pickButton("start", Pick, {EtcsPick::List::restriction, i, false});
		changed = numberField(STR_C("m long##tsr"), restriction.length, 1.0, 20000.0, "%.0f") || changed;
		pickButton("end", Pick, {EtcsPick::List::restriction, i, true});
		ImGui::PopID();
	}
	if (erased >= 0)
	{
		Content.restrictions.erase(Content.restrictions.begin() + erased);
		changed = true;
	}
	if (ImGui::SmallButton(STR_C("Add a restriction")))
	{
		Content.restrictions.emplace_back(500.0, 300.0, 40.0);
		changed = true;
	}
	return changed;
}

bool renderModeArea(physics::EtcsModeArea &Area, bool &Erase, std::optional<EtcsPick> &Pick, int const Index)
{
	std::array const modes{STR_C("On sight (OS)"), STR_C("Shunting (SH)")};
	auto mode{Area.mode == physics::EtcsMode::shunting ? 1 : 0};
	auto changed{false};
	if (comboField("##mode", mode, modes, 160.0f))
	{
		Area.mode = mode == 1 ? physics::EtcsMode::shunting : physics::EtcsMode::onSight;
		changed = true;
	}
	ImGui::SameLine();
	changed = numberField(STR_C("km/h##mode"), Area.speed, 5.0, 60.0, "%.0f") || changed;
	ImGui::SameLine();
	Erase = ImGui::SmallButton("x");
	changed = numberField(STR_C("m from the group##mode"), Area.start, 0.0, 10000.0, "%.0f") || changed;
	pickButton("start", Pick, {EtcsPick::List::modeArea, Index, false});
	if (Area.mode == physics::EtcsMode::onSight)
	{
		changed = numberField(STR_C("m long##mode"), Area.length, 1.0, 10000.0, "%.0f") || changed;
		pickButton("end", Pick, {EtcsPick::List::modeArea, Index, true});
	}
	return changed;
}

bool renderModeAreas(EtcsBaliseContent &Content, std::optional<EtcsPick> &Pick)
{
	ImGui::SeparatorText(STR_C("Mode profile"));
	item_tooltip("Where the trains in full supervision change to on sight, as on a partly occupied track or on the substitute signal Sz, or to shunting, at the speed given (packet 80). "
	             "The driver acknowledges the mode; without it the service brake applies after 5 s");
	auto changed{false};
	auto erased{-1};
	for (int i = 0; i < static_cast<int>(Content.modeAreas.size()); ++i)
	{
		ImGui::PushID(i);
		auto erase{false};
		changed = renderModeArea(Content.modeAreas[i], erase, Pick, i) || changed;
		if (erase)
			erased = i;
		ImGui::PopID();
	}
	if (erased >= 0)
	{
		Content.modeAreas.erase(Content.modeAreas.begin() + erased);
		changed = true;
	}
	if (ImGui::SmallButton(STR_C("Add an area")))
	{
		physics::EtcsModeArea area;
		area.start = 100.0;
		area.length = 300.0;
		area.speed = 40.0;
		Content.modeAreas.push_back(area);
		changed = true;
	}
	return changed;
}

bool renderText(EtcsBaliseContent &Content)
{
	ImGui::SeparatorText(STR_C("Text message"));
	std::array<char, 256> buffer{};
	Content.text.copy(buffer.data(), std::min(Content.text.size(), buffer.size() - 1));
	ImGui::SetNextItemWidth(-1.0f);
	ImGui::InputText("##etcstext", buffer.data(), buffer.size());
	item_tooltip("A text the DMI shows the driver as the train passes the group (packet 72): a crossing, works on the track. Empty for none");
	if (false == ImGui::IsItemDeactivatedAfterEdit())
		return false;
	Content.text = buffer.data();
	return true;
}

} // namespace

bool RenderEtcsBalise(EtcsBaliseContent &Content, bool const BoundToSignal, bool const Variant, std::optional<EtcsPick> &Pick)
{
	auto changed{false == Variant && renderAuthority(Content, BoundToSignal)};
	changed = renderLevelOrder(Content, Pick) || changed;
	changed = renderConditions(Content, Pick) || changed;
	changed = renderRestrictions(Content, Pick) || changed;
	changed = renderModeAreas(Content, Pick) || changed;
	return renderText(Content) || changed;
}

namespace
{

// the stretch of an entry with the place picked: its start, the length kept, or its end
void pickStretch(double &Start, double &Length, bool const End, double const Distance)
{
	if (End)
		Length = std::max(Distance - Start, 0.0);
	else
		Start = Distance;
}

} // namespace

void ApplyEtcsPick(EtcsBaliseContent &Content, EtcsPick const &Pick, double const Distance)
{
	auto const index{static_cast<std::size_t>(std::max(Pick.index, 0))};
	switch (Pick.list)
	{
	case EtcsPick::List::condition:
		if (index < Content.conditions.size())
			pickStretch(Content.conditions[index].start, Content.conditions[index].length, Pick.end, Distance);
		break;
	case EtcsPick::List::restriction:
		if (index < Content.restrictions.size())
			pickStretch(Content.restrictions[index].start, Content.restrictions[index].length, Pick.end, Distance);
		break;
	case EtcsPick::List::modeArea:
		if (index < Content.modeAreas.size())
			pickStretch(Content.modeAreas[index].start, Content.modeAreas[index].length, Pick.end, Distance);
		break;
	case EtcsPick::List::levelBorder:
		if (Content.levelOrder.has_value())
			Content.levelOrder->distance = Distance;
		break;
	default: break;
	}
}

char const *EtcsTrackConditionLabel(physics::EtcsTrackConditionKind const Kind)
{
	auto const labels{conditionLabels()};
	return labels[std::min(static_cast<std::size_t>(Kind), labels.size() - 1)];
}

std::string EtcsBaliseSummary(TrackPointDefinition const &Point)
{
	auto const content{ReadEtcsBalise(Point)};
	std::vector<std::string> parts;
	if (content.authority)
		parts.emplace_back(STR("authority"));
	if (content.levelOrder.has_value())
	{
		std::array const levels{"L0", "L1", "L2", "SHP"};
		parts.push_back(format(STR_C("%s at %.0f m"), levels[levelIndex(content.levelOrder->level)], content.levelOrder->distance));
	}
	if (false == content.conditions.empty())
		parts.push_back(format(STR_C("conditions: %zu"), content.conditions.size()));
	if (false == content.restrictions.empty())
		parts.push_back(format(STR_C("TSR: %zu"), content.restrictions.size()));
	if (false == content.modeAreas.empty())
		parts.push_back(format(STR_C("mode areas: %zu"), content.modeAreas.size()));
	if (false == content.text.empty())
		parts.emplace_back(STR("text"));
	if (auto const variants{EtcsBaliseVariants(Point).size()}; variants > 0)
		parts.push_back(format(STR_C("variants: %zu"), variants));
	if (parts.empty())
		return STR("nothing");
	std::string summary;
	for (auto const &part : parts)
		summary += (summary.empty() ? "" : ", ") + part;
	return summary;
}
