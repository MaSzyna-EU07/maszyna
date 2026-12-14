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
	item_tooltip("The speed the train may approach the end of the authority at, close to it: 20 km/h, the national value V_NVREL of the PKP PLK; 0 to work it out on board");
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

// a group ordering level 1 gives the authority the train takes before the border, so it enters level 1 in full supervision: ticked
// for it, to be unticked where another group gives the authority
void authorityForLevel1(EtcsBaliseContent &Content, bool const Variant)
{
	if (false == Variant && Content.levelOrder.has_value() && Content.levelOrder->Orders(physics::EtcsLevel::level1))
		Content.authority = true;
}

// the levels of lower priority of the order: a train not fitted for the level takes the first of them it is fitted for
bool renderLowerLevels(EtcsBaliseLevelOrder &Order, std::array<char const *, 4> const &Levels)
{
	auto changed{false};
	for (std::size_t i = 0; i < Order.alternatives.size(); ++i)
	{
		ImGui::PushID(static_cast<int>(i));
		auto level{levelIndex(Order.alternatives[i])};
		if (comboField(STR_C("Else level"), level, Levels, 160.0f))
		{
			Order.alternatives[i] = levelOfIndex(level);
			changed = true;
		}
		item_tooltip("A train not fitted for the levels above takes this one");
		ImGui::SameLine();
		auto const removed{ImGui::SmallButton("x")};
		ImGui::PopID();
		if (removed)
		{
			Order.alternatives.erase(Order.alternatives.begin() + static_cast<std::ptrdiff_t>(i));
			return true;
		}
	}
	if (Order.alternatives.size() < 3 && ImGui::SmallButton(STR_C("+ Level of lower priority")))
	{
		Order.alternatives.push_back(physics::EtcsLevel::level0);
		changed = true;
	}
	item_tooltip("The order lists the levels in their priority (packet 41): a train takes the first one it is fitted for, as level 2, else level 1, else SHP. A train fitted for none of them leaves the order");
	// a level twice: the later one is never taken
	std::vector<physics::EtcsLevel> seen{Order.level};
	std::erase_if(Order.alternatives, [&seen](physics::EtcsLevel const Level) {
		if (std::ranges::find(seen, Level) != seen.end())
			return true;
		seen.push_back(Level);
		return false;
	});
	return changed;
}

bool renderLevelOrder(EtcsBaliseContent &Content, std::optional<EtcsPick> &Pick, bool const Variant)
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
		authorityForLevel1(Content, Variant);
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
		authorityForLevel1(Content, Variant);
		changed = true;
	}
	if (renderLowerLevels(order, levels))
	{
		authorityForLevel1(Content, Variant);
		changed = true;
	}
	changed = numberField(STR_C("m to the border"), order.distance, 0.0, 5000.0, "%.0f") || changed;
	pickButton("border", Pick, {EtcsPick::List::levelBorder, 0, false});
	// the window of the acknowledgement: the whole distance stands for "as the order comes"
	auto window{order.acknowledge < 0.0 ? order.distance : order.acknowledge};
	if (numberField(STR_C("m acknowledged before the border"), window, 0.0, 5000.0, "%.0f"))
	{
		order.acknowledge = window >= order.distance ? -1.0 : window;
		changed = true;
	}
	item_tooltip("A transition to SHP or to level 0 is acknowledged by the driver, one to level 1 or 2 is not (SUBSET-026 5.10.4.1):the DMI shows the announcement as the order comes and asks for the acknowledgement once the train is so far before the border (L_ACKLEVELTR). The whole distance asks for it at once. Not acknowledged 5 s past the border, the service brake applies");
	if (false == order.Orders(physics::EtcsLevel::level2))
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

// the numbers of the temporary restrictions the group revokes (packet 66)
bool renderRevoked(EtcsBaliseContent &Content)
{
	auto changed{false};
	auto erased{-1};
	for (int i = 0; i < static_cast<int>(Content.revokedRestrictions.size()); ++i)
	{
		ImGui::PushID(1000 + i);
		auto id{static_cast<double>(Content.revokedRestrictions[i])};
		if (numberField(STR_C("number revoked##tsr"), id, 1.0, 254.0, "%.0f"))
		{
			Content.revokedRestrictions[i] = static_cast<int>(id);
			changed = true;
		}
		ImGui::SameLine();
		if (ImGui::SmallButton("x"))
			erased = i;
		ImGui::PopID();
	}
	if (erased >= 0)
	{
		Content.revokedRestrictions.erase(Content.revokedRestrictions.begin() + erased);
		changed = true;
	}
	if (ImGui::SmallButton(STR_C("Revoke a restriction")))
	{
		Content.revokedRestrictions.push_back(1);
		changed = true;
	}
	item_tooltip("The restriction of the number given is taken away as the train passes the group (packet 66), the works over");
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
		auto id{static_cast<double>(restriction.id)};
		if (numberField(STR_C("number##tsr"), id, 0.0, 254.0, "%.0f"))
		{
			restriction.id = static_cast<int>(id);
			changed = true;
		}
		item_tooltip("NID_TSR: a restriction of the same number replaces it, a group revoking the number takes it away (packet 66). 0 for none: it replaces a restriction it overlaps");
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
	return renderRevoked(Content) || changed;
}

bool renderModeArea(physics::EtcsModeArea &Area, bool &Erase, std::optional<EtcsPick> &Pick, int const Index)
{
	std::array const modes{STR_C("On sight (OS)"), STR_C("Shunting (SH)"), STR_C("Limited supervision (LS)")};
	std::array const kinds{physics::EtcsMode::onSight, physics::EtcsMode::shunting, physics::EtcsMode::limitedSupervision};
	auto mode{static_cast<int>(std::ranges::find(kinds, Area.mode) - kinds.begin()) % static_cast<int>(kinds.size())};
	auto changed{false};
	if (comboField("##mode", mode, modes, 200.0f))
	{
		Area.mode = kinds[static_cast<std::size_t>(mode)];
		changed = true;
	}
	ImGui::SameLine();
	changed = numberField(STR_C("km/h##mode"), Area.speed, 5.0, Area.mode == physics::EtcsMode::limitedSupervision ? 160.0 : 60.0, "%.0f") || changed;
	ImGui::SameLine();
	Erase = ImGui::SmallButton("x");
	changed = numberField(STR_C("m from the group##mode"), Area.start, 0.0, 10000.0, "%.0f") || changed;
	pickButton("start", Pick, {EtcsPick::List::modeArea, Index, false});
	if (Area.mode != physics::EtcsMode::shunting)
	{
		changed = numberField(STR_C("m long##mode"), Area.length, 1.0, 100000.0, "%.0f") || changed;
		pickButton("end", Pick, {EtcsPick::List::modeArea, Index, true});
	}
	return changed;
}

bool renderModeAreas(EtcsBaliseContent &Content, std::optional<EtcsPick> &Pick)
{
	ImGui::SeparatorText(STR_C("Mode profile"));
	item_tooltip("Where the trains in full supervision change to on sight, as on a partly occupied track or on the substitute signal Sz, to shunting, or to limited "
	             "supervision, the level 1 LS the signs W ETCS 1-3 mark, at the speed given (packet 80). The driver acknowledges the mode; without it the service brake "
	             "applies after 5 s");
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

bool renderCrossing(physics::EtcsLevelCrossing &Crossing, bool &Erase, std::optional<EtcsPick> &Pick, int const Index)
{
	auto id{static_cast<double>(Crossing.id)};
	auto changed{false};
	if (numberField(STR_C("number##lx"), id, 0.0, 255.0, "%.0f"))
	{
		Crossing.id = static_cast<int>(id);
		changed = true;
	}
	ImGui::SameLine();
	changed = ImGui::Checkbox(STR_C("Protected##lx"), &Crossing.isProtected) || changed;
	item_tooltip("Q_LXSTATUS: a protected crossing is passed as the line; the variant of the cell for the crossing at fault sends it not protected");
	ImGui::SameLine();
	Erase = ImGui::SmallButton("x");
	if (Crossing.isProtected)
		return changed;
	changed = numberField(STR_C("km/h##lx"), Crossing.speed, 5.0, 160.0, "%.0f") || changed;
	changed = numberField(STR_C("m from the group##lx"), Crossing.start, 0.0, 10000.0, "%.0f") || changed;
	pickButton("start", Pick, {EtcsPick::List::crossing, Index, false});
	changed = numberField(STR_C("m long##lx"), Crossing.length, 1.0, 1000.0, "%.0f") || changed;
	pickButton("end", Pick, {EtcsPick::List::crossing, Index, true});
	auto stop{Crossing.stopArea >= 0.0};
	if (ImGui::Checkbox(STR_C("Stop before it##lx"), &stop))
	{
		Crossing.stopArea = stop ? 50.0 : -1.0;
		changed = true;
	}
	item_tooltip("Q_STOPLX: the train stops in the area so long before the crossing, then passes it at its speed");
	if (stop)
	{
		ImGui::SameLine();
		changed = numberField(STR_C("m area##lx"), Crossing.stopArea, 0.0, 500.0, "%.0f") || changed;
	}
	return changed;
}

bool renderCrossings(EtcsBaliseContent &Content, std::optional<EtcsPick> &Pick)
{
	ImGui::SeparatorText(STR_C("Level crossings"));
	item_tooltip("A level crossing not protected (packet 88): its start is the end of the authority till the train slowed down to its speed, or stopped before it where that's asked for, then it passes it at the speed, Ir-1b § 25");
	auto changed{false};
	auto erased{-1};
	for (int i = 0; i < static_cast<int>(Content.levelCrossings.size()); ++i)
	{
		ImGui::PushID(2000 + i);
		auto erase{false};
		changed = renderCrossing(Content.levelCrossings[i], erase, Pick, i) || changed;
		if (erase)
			erased = i;
		ImGui::PopID();
	}
	if (erased >= 0)
	{
		Content.levelCrossings.erase(Content.levelCrossings.begin() + erased);
		changed = true;
	}
	if (ImGui::SmallButton(STR_C("Add a level crossing")))
	{
		physics::EtcsLevelCrossing crossing;
		crossing.id = 1;
		crossing.start = 500.0;
		crossing.length = 20.0;
		crossing.speed = 20.0;
		Content.levelCrossings.push_back(crossing);
		changed = true;
	}
	return changed;
}

// how the text is shown: important or auxiliary, acknowledged or not, over a length
bool renderTextValues(physics::EtcsTrackText &Text)
{
	auto changed{ImGui::Checkbox(STR_C("Important"), &Text.important)};
	item_tooltip("Shown in bold with the sound; an auxiliary one comes without the sound (Q_TEXTCLASS)");
	ImGui::SameLine();
	std::array const confirms{STR_C("Not acknowledged"), STR_C("Acknowledged"), STR_C("Acknowledged, else the service brake"), STR_C("Acknowledged, else the emergency brake")};
	changed = comboField("##textconfirm", Text.confirm, confirms, 260.0f) || changed;
	item_tooltip("Q_TEXTCONFIRM: the driver acknowledges it; not acknowledged by its end, the brake given applies till it is");
	auto shown{Text.length >= 0.0};
	if (ImGui::Checkbox(STR_C("Over a length"), &shown))
	{
		Text.length = shown ? 1000.0 : -1.0;
		changed = true;
	}
	item_tooltip("L_TEXTDISPLAY: shown until the train ran so far from the group; without it until acknowledged, or for 30 s");
	if (shown)
	{
		ImGui::SameLine();
		changed = numberField(STR_C("m##textlength"), Text.length, 0.0, 30000.0, "%.0f") || changed;
	}
	return changed;
}

bool renderText(EtcsBaliseContent &Content)
{
	ImGui::SeparatorText(STR_C("Text message"));
	std::array<char, 256> buffer{};
	Content.text.text.copy(buffer.data(), std::min(Content.text.text.size(), buffer.size() - 1));
	ImGui::SetNextItemWidth(-1.0f);
	ImGui::InputText("##etcstext", buffer.data(), buffer.size());
	item_tooltip("A text the DMI shows the driver as the train passes the group (packet 72): a crossing, works on the track. Empty for none");
	auto changed{false};
	if (ImGui::IsItemDeactivatedAfterEdit())
	{
		Content.text.text = buffer.data();
		changed = true;
	}
	if (Content.text.text.empty())
		return changed;
	return renderTextValues(Content.text) || changed;
}

// danger for shunting (packet 132): what the group tells a train in shunting
bool renderShunting(EtcsBaliseContent &Content)
{
	ImGui::SeparatorText(STR_C("Shunting"));
	std::array const labels{STR_C("Nothing"), STR_C("The aspect of its signal"), STR_C("Stop: the border of a shunting area")};
	auto value{static_cast<int>(Content.shunting)};
	auto const changed{comboField(STR_C("Danger for shunting"), value, labels, ImGui::GetContentRegionAvail().x * 0.6f)};
	item_tooltip("What the group tells a train in shunting mode (packet 132): the aspect of its signal, the first one within 100 m, stop at a shunting disc showing Ms1 or a signal at stop without Ms2; or stop always, at the border of a shunting area. A train in shunting trips at a stop, Ir-1a § 3.7 puts groups at the shunting discs");
	if (changed)
		Content.shunting = static_cast<EtcsBaliseShunting>(value);
	return changed;
}

// the crossing of the crossing warning disc of the group (packet 88), and its place where the cell of the disc doesn't tell it
bool renderCrossingDisc(EtcsBaliseContent &Content, std::optional<EtcsPick> &Pick)
{
	auto changed{ImGui::Checkbox(STR_C("The crossing of its crossing warning disc (Osp)"), &Content.crossingDisc)};
	item_tooltip("The group reads the crossing warning disc within 100 m ahead of it, as its encoder does (Ir-1b § 2): at Osp1 and with the disc dark it tells the train of the crossing not protected, at 20 km/h where the disc says it is; at Osp2 that it's protected (packet 88). Its groups are required, Ir-1a § 3.7");
	if (false == Content.crossingDisc)
		return changed;
	auto given{Content.crossingStart >= 0.0};
	if (ImGui::Checkbox(STR_C("The place of the crossing##disc"), &given))
	{
		Content.crossingStart = given ? 500.0 : -1.0;
		changed = true;
	}
	item_tooltip("Where the crossing is, from the group. Unticked: where the memory cell of the disc says, which the older templates (top.inc, tsosp.inc) give as 500 m whatever the crossing; pick it on the track then");
	if (false == given)
		return changed;
	changed = numberField(STR_C("m from the group##disc"), Content.crossingStart, 0.0, 10000.0, "%.0f") || changed;
	pickButton("start", Pick, {EtcsPick::List::crossingDisc, 0, false});
	changed = numberField(STR_C("m long##disc"), Content.crossingLength, 1.0, 1000.0, "%.0f") || changed;
	pickButton("end", Pick, {EtcsPick::List::crossingDisc, 0, true});
	return changed;
}

} // namespace

bool RenderEtcsBalise(EtcsBaliseContent &Content, bool const BoundToSignal, bool const Variant, std::optional<EtcsPick> &Pick)
{
	// each section in an id scope of its own: their rows, numbered alike, have the same buttons (x, Pick)
	auto const section = [](char const *Id, auto const &Render) {
		ImGui::PushID(Id);
		auto const result{Render()};
		ImGui::PopID();
		return result;
	};
	auto changed{false == Variant && section("authority", [&Content, BoundToSignal]() { return renderAuthority(Content, BoundToSignal); })};
	changed = section("level", [&Content, &Pick, Variant]() { return renderLevelOrder(Content, Pick, Variant); }) || changed;
	changed = section("conditions", [&Content, &Pick]() { return renderConditions(Content, Pick); }) || changed;
	changed = section("restrictions", [&Content, &Pick]() { return renderRestrictions(Content, Pick); }) || changed;
	changed = section("modes", [&Content, &Pick]() { return renderModeAreas(Content, Pick); }) || changed;
	changed = section("crossings", [&Content, &Pick]() { return renderCrossings(Content, Pick); }) || changed;
	changed = section("shunting", [&Content]() { return renderShunting(Content); }) || changed;
	changed = section("disc", [&Content, &Pick]() { return renderCrossingDisc(Content, Pick); }) || changed;
	return section("text", [&Content]() { return renderText(Content); }) || changed;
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
	case EtcsPick::List::crossing:
		if (index < Content.levelCrossings.size())
			pickStretch(Content.levelCrossings[index].start, Content.levelCrossings[index].length, Pick.end, Distance);
		break;
	case EtcsPick::List::levelBorder:
		if (Content.levelOrder.has_value())
			Content.levelOrder->distance = Distance;
		break;
	case EtcsPick::List::crossingDisc:
		if (Content.crossingDisc)
			pickStretch(Content.crossingStart, Content.crossingLength, Pick.end && Content.crossingStart >= 0.0, Distance);
		break;
	default: break;
	}
}

void RenderEtcsBaliseGroup(TrackPointDefinition const &Point)
{
	auto const size{EtcsBaliseCount(Point)};
	ImGui::TextUnformatted(format(STR_C("Balises in the group: %d"), size.count).c_str());
	item_tooltip("Worked out from what the group sends, and drawn one by one 3 m apart, the way the trains it faces run");
	if (size.critical)
		ImGui::BulletText("%s", STR_C("at least two: missing the group could be dangerous (SUBSET-091 ETCS_TR07)"));
	else if (size.switchable)
		ImGui::BulletText("%s", STR_C("two: a fixed balise and one switched by the signal or the cell"));
	ImGui::BulletText("%s", format(STR_C("its content takes about %d bits, 830 a balise"), size.bits).c_str());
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
		std::string ordered{levels[levelIndex(content.levelOrder->level)]};
		for (auto const level : content.levelOrder->alternatives)
			ordered += std::string{"/"} + levels[levelIndex(level)];
		parts.push_back(format(STR_C("%s at %.0f m"), ordered.c_str(), content.levelOrder->distance));
	}
	if (false == content.conditions.empty())
		parts.push_back(format(STR_C("conditions: %zu"), content.conditions.size()));
	if (false == content.restrictions.empty())
		parts.push_back(format(STR_C("TSR: %zu"), content.restrictions.size()));
	if (false == content.modeAreas.empty())
		parts.push_back(format(STR_C("mode areas: %zu"), content.modeAreas.size()));
	if (false == content.levelCrossings.empty())
		parts.push_back(format(STR_C("level crossings: %zu"), content.levelCrossings.size()));
	if (false == content.revokedRestrictions.empty())
		parts.push_back(format(STR_C("TSR revoked: %zu"), content.revokedRestrictions.size()));
	if (false == content.text.text.empty())
		parts.emplace_back(STR("text"));
	if (content.shunting != EtcsBaliseShunting::none)
		parts.emplace_back(STR("danger for shunting"));
	if (content.crossingDisc)
		parts.emplace_back(STR("crossing disc"));
	if (auto const variants{EtcsBaliseVariants(Point).size()}; variants > 0)
		parts.push_back(format(STR_C("variants: %zu"), variants));
	if (parts.empty())
		return STR("nothing");
	std::string summary;
	for (auto const &part : parts)
		summary += (summary.empty() ? "" : ", ") + part;
	return summary;
}
