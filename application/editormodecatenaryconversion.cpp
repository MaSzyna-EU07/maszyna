/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// The conversion of the old catenary in the catenary tool: the scenery analysed (world/catenary_conversion.h) in the background, the
// doubts listed by kind, each place shown in the view and flown to, and the choices for it (keep the old include, another card,
// another pole) taken into the next analysis. Nothing is written into the scenery here.

#include "stdafx.h"
#include "application/editormodecatenary.h"
#include "application/editorprojection.h"
#include "application/editormodeshared.h"
#include "editor/editorFormat.hpp"
#include "utilities/Globals.h"
#include "utilities/Logs.h"
#include "world/catenary_scene.h"
#include "world/catenary_suspension.h"

#include <algorithm>
#include <chrono>
#include <format>
#include <sstream>

namespace {

using catenary::conversion::Item;
using catenary::conversion::ItemKind;

ImU32 colour_of(Item const &Entry)
{
	using enum ItemKind;
	if (Entry.kind == kept)
		return IM_COL32(235, 80, 60, 230);
	if (false == Entry.doubts.empty())
		return IM_COL32(245, 190, 60, 230);
	switch (Entry.kind)
	{
	case chain:
		return IM_COL32(90, 160, 255, 200);
	case substation:
		return IM_COL32(220, 110, 240, 230);
	case gantry:
		return IM_COL32(80, 220, 220, 210);
	default:
		return IM_COL32(90, 210, 110, 190);
	}
}

char const *kind_name(ItemKind const Kind)
{
	using enum ItemKind;
	switch (Kind)
	{
	case suspension:
		return STR_C("cantilever");
	case gantry:
		return STR_C("gantry");
	case anchor:
		return STR_C("anchor");
	case chain:
		return STR_C("chain");
	case substation:
		return STR_C("substation");
	default:
		return STR_C("old include left");
	}
}

glm::dvec3 point_of(Item const &Entry)
{
	return {Entry.at[0], Entry.at[1], Entry.at[2]};
}

// the entry of a suspension as the catenary reads it; nothing when it can't be read
std::optional<catenary::suspension> suspension_of(std::string const &Line)
{
	std::vector<std::string> tokens;
	std::istringstream words{Line};
	for (std::string word; words >> word;)
		tokens.push_back(word);
	catenary::suspension_file file;
	std::vector<std::string> errors;
	catenary::parse_suspensions(tokens, "conversion", file, errors, false);
	if (file.entries.empty())
		return std::nullopt;
	return file.entries.front();
}

bool includes(std::vector<std::string> const &Doubts, std::string_view const Text)
{
	return std::ranges::find(Doubts, Text) != Doubts.end();
}

} // namespace

// the analysis of the loaded scenery with the choices made so far, in the background
void catenary_editor::catenary_conversion_analyse()
{
	auto &state{m_conversion};
	auto const *catalog{catenary_scene_catalog()};
	if (catalog == nullptr || state.pending.valid())
		return;
	state.catalogue = catenary::conversion::CatalogueOf(*catalog);
	catenary::conversion::Settings settings{catenary::conversion::PrefixOf(Global.SceneryFile), std::nullopt, state.overrides};
	state.pending = std::async(std::launch::async, [scenery = Global.SceneryFile, folder = Global.asCurrentSceneryPath, catalogue = state.catalogue, settings]() {
		return catenary::conversion::Convert(scenery, catalogue, catenary::conversion::FolderReader(folder), settings);
	});
}

// takes the result of the analysis once it's done; the item selected before stays selected when it's still there
bool catenary_editor::catenary_conversion_collect(bool const Wait)
{
	auto &state{m_conversion};
	if (false == state.pending.valid())
		return false;
	if (false == Wait && state.pending.wait_for(std::chrono::seconds{0}) != std::future_status::ready)
		return false;
	std::optional<catenary::conversion::Source> selected;
	if (state.result.has_value() && state.selected >= 0 && state.selected < static_cast<int>(state.result->items.size()))
		selected = state.result->items[static_cast<std::size_t>(state.selected)].source;
	state.result = state.pending.get();
	state.selected = -1;
	if (selected.has_value())
	{
		auto const &items{state.result->items};
		auto const found{std::ranges::find(items, *selected, &Item::source)};
		if (found != items.end())
			state.selected = static_cast<int>(std::distance(items.begin(), found));
	}
	WriteLog(std::format("Catenary conversion: {} files read, {} spans, {} pole includes; {} entries, {} spans taken out, {} kinds of problems, {} choices made by hand",
	    state.result->files, state.result->spans, state.result->poles, state.result->lines.size(), state.result->convertedSpans, state.result->problems.size(),
	    state.overrides.size()));
	return true;
}

void catenary_editor::catenary_conversion_fly(std::size_t const Index)
{
	auto &state{m_conversion};
	if (false == state.result.has_value() || Index >= state.result->items.size())
		return;
	state.selected = static_cast<int>(Index);
	auto const target{point_of(state.result->items[Index])};
	auto way{target - glm::dvec3{Global.pCamera.Pos}};
	way.y = 0.0;
	way = glm::length(way) > 1.0 ? glm::normalize(way) : glm::dvec3{0.0, 0.0, 1.0};
	e.fly_to(target, glm::normalize(glm::dvec3{way.x, -0.45, way.z}), 30.0);
}

// the card of the cantilever: the cards of its family, the ones whose band of A holds its reach marked
void catenary_editor::render_catenary_conversion_card(Item const &Entry, catenary::conversion::Override &Choice)
{
	auto const start{catenary::conversion::FamilyStart(Entry.curve, Entry.toward)};
	auto const label{Choice.card > 0 ? format("%d / %d", Choice.card, Choice.execution > 0 ? Choice.execution : Entry.execution) : format(STR_C("picked by A: %d / %d"), Entry.card, Entry.cardExecution)};
	if (false == ImGui::BeginCombo(STR_C("Card"), label.c_str()))
		return;
	if (ImGui::Selectable(STR_C("picked by A"), Choice.card == 0))
	{
		Choice.card = 0;
		Choice.execution = 0;
	}
	for (auto const &scheme : m_conversion.catalogue.schemes)
	{
		if (scheme.card < start || scheme.card >= start + 10)
			continue;
		auto const fits{scheme.reachMin <= Entry.reach && Entry.reach < scheme.reachMax};
		auto const text{format(STR_C("%d / %d   A %.2f - %.2f m%s"), scheme.card, scheme.execution, scheme.reachMin, scheme.reachMax, fits ? STR_C("   (fits)") : "")};
		if (ImGui::Selectable(text.c_str(), Choice.card == scheme.card && Choice.execution == scheme.execution))
		{
			Choice.card = scheme.card;
			Choice.execution = scheme.execution;
		}
	}
	ImGui::EndCombo();
}

void catenary_editor::render_catenary_conversion_pole(Item const &Entry, catenary::conversion::Override &Choice)
{
	auto const label{Choice.pole.empty() ? format(STR_C("picked: %s"), Entry.pole.c_str()) : Choice.pole};
	if (false == ImGui::BeginCombo(STR_C("Pole"), label.c_str()))
		return;
	if (ImGui::Selectable(STR_C("picked"), Choice.pole.empty()))
		Choice.pole.clear();
	for (auto const &name : m_catenary.poles)
		if (ImGui::Selectable(name.c_str(), Choice.pole == name))
			Choice.pole = name;
	ImGui::EndCombo();
}

// what's known about the selected place and what can be chosen for it
void catenary_editor::render_catenary_conversion_item(Item const &Entry)
{
	auto &state{m_conversion};
	ImGui::SeparatorText(STR_C("Selected place"));
	ImGui::TextUnformatted(format("%s  %s", kind_name(Entry.kind), Entry.name.empty() ? Entry.include.c_str() : Entry.name.c_str()).c_str());
	if (false == Entry.include.empty() && false == Entry.name.empty())
		ImGui::TextDisabled("%s", format(STR_C("from %s"), Entry.include.c_str()).c_str());
	ImGui::TextDisabled("%s", format(STR_C("%s, at byte %zu;  x %.1f  z %.1f"), Entry.source.file.c_str(), Entry.source.begin, Entry.at[0], Entry.at[2]).c_str());
	for (auto const &doubt : Entry.doubts)
		ImGui::TextColored(ImVec4(1.0f, 0.75f, 0.3f, 1.0f), "%s", doubt.c_str());
	if (Entry.kind == ItemKind::suspension)
		ImGui::TextUnformatted(format(STR_C("A %.2f m, %s, %s"), Entry.reach, Entry.curve ? STR_C("curve") : STR_C("straight"), Entry.toward ? STR_C("short cantilever (towards the pole)") : STR_C("long cantilever (away from the pole)")).c_str());
	if (Entry.line.has_value() && *Entry.line < state.result->lines.size())
		ImGui::TextWrapped("%s", state.result->lines[*Entry.line].c_str());
	if (false == state.warnings.empty())
		for (auto const &warning : state.warnings)
			ImGui::TextColored(ImVec4(1.0f, 0.55f, 0.4f, 1.0f), "%s", warning.c_str());
	if (Entry.kind == ItemKind::chain || Entry.kind == ItemKind::substation)
		return;
	// the choices: they apply from the next analysis
	auto choice{state.overrides.contains(Entry.source) ? state.overrides.at(Entry.source) : catenary::conversion::Override{}};
	auto const before{choice};
	ImGui::Checkbox(STR_C("Keep the old include"), &choice.keepOld);
	item_tooltip("The include stays as it is, and the wires hanging on it stay old traction");
	if (false == choice.keepOld && (Entry.kind == ItemKind::suspension || Entry.kind == ItemKind::kept))
	{
		render_catenary_conversion_card(Entry, choice);
		render_catenary_conversion_pole(Entry, choice);
	}
	auto const same{before.keepOld == choice.keepOld && before.card == choice.card && before.execution == choice.execution && before.pole == choice.pole};
	if (same)
		return;
	if (false == choice.keepOld && choice.card == 0 && choice.pole.empty())
		state.overrides.erase(Entry.source);
	else
		state.overrides[Entry.source] = choice;
	state.changed = true;
}

// the solver's remarks on the cantilever of the selected suspension, as it would be put together
void catenary_editor::catenary_conversion_probe()
{
	auto &state{m_conversion};
	state.warnings.clear();
	state.probed = state.selected;
	if (false == state.result.has_value() || state.selected < 0)
		return;
	auto const &entry{state.result->items[static_cast<std::size_t>(state.selected)]};
	if (entry.kind != ItemKind::suspension || false == entry.line.has_value())
		return;
	auto const data{suspension_of(state.result->lines[*entry.line])};
	if (false == data.has_value())
		return;
	catenary::cantilever_result probe;
	if (false == catenary_scene_probe(*data, probe) && probe.warnings.empty())
		state.warnings.emplace_back(STR("The cantilever can't be put together"));
	state.warnings.insert(state.warnings.end(), probe.warnings.begin(), probe.warnings.end());
}

void catenary_editor::render_catenary_conversion_groups()
{
	auto &state{m_conversion};
	auto const &result{*state.result};
	ImGui::SeparatorText(STR_C("Doubts"));
	if (result.problems.empty())
		ImGui::TextColored(ImVec4(0.4f, 0.9f, 0.5f, 1.0f), "%s", STR_C("None: everything was converted as the table says"));
	ImGui::BeginChild("conversion_groups", ImVec2(0.0f, 160.0f), ImGuiChildFlags_Borders);
	for (auto const &[text, count] : result.problems)
		if (ImGui::Selectable(format("%6d  %s", count, text.c_str()).c_str(), state.group == text))
			state.group = text;
	ImGui::EndChild();
	if (state.group.empty())
		return;
	// the places of the doubt chosen; a click selects one and flies to it
	ImGui::BeginChild("conversion_items", ImVec2(0.0f, 160.0f), ImGuiChildFlags_Borders);
	std::optional<std::size_t> clicked;
	for (std::size_t index = 0; index < result.items.size(); ++index)
	{
		auto const &entry{result.items[index]};
		if (false == includes(entry.doubts, state.group))
			continue;
		auto const label{format("%s  %s  (%.0f, %.0f)##%zu", kind_name(entry.kind), entry.name.empty() ? entry.include.c_str() : entry.name.c_str(), entry.at[0], entry.at[2], index)};
		if (ImGui::Selectable(label.c_str(), state.selected == static_cast<int>(index)))
			clicked = index;
	}
	ImGui::EndChild();
	if (clicked.has_value())
		catenary_conversion_fly(*clicked);
}

void catenary_editor::render_catenary_conversion_ui()
{
	auto &state{m_conversion};
	catenary_conversion_collect(false);
	ImGui::SeparatorText(STR_C("Conversion of the old catenary"));
	ImGui::TextWrapped("%s", STR_C("The old spans (traction) and the pole includes of tr/ and tra/ turned into the new catenary, as build/siec-konw/convert_catenary.py "
	                               "does it. The doubtful places are listed by kind: a click flies to one, and what is chosen for it counts from the next analysis. "
	                               "Nothing is written into the scenery yet."));
	auto const running{state.pending.valid()};
	if (running)
		ImGui::BeginDisabled();
	if (ImGui::Button(state.result.has_value() ? STR_C("Analyse again") : STR_C("Analyse the scenery")))
	{
		catenary_conversion_analyse();
		state.changed = false;
	}
	if (running)
	{
		ImGui::EndDisabled();
		ImGui::SameLine();
		ImGui::TextDisabled("%s", STR_C("analysing..."));
	}
	item_tooltip("Reads the scenery files from the scenario on; a large scenery takes a while (Tomaszewo about 15 s)");
	if (false == state.overrides.empty())
	{
		ImGui::SameLine();
		if (ImGui::Button(STR_C("Forget the choices")))
		{
			state.overrides.clear();
			state.changed = true;
		}
	}
	if (state.changed && state.result.has_value())
		ImGui::TextColored(ImVec4(1.0f, 0.75f, 0.3f, 1.0f), "%s", STR_C("The choices changed: analyse again to see them"));
	if (false == state.result.has_value())
		return;
	auto const &result{*state.result};
	ImGui::TextUnformatted(format(STR_C("%zu old spans, %zu pole includes in %zu files; %zu entries, %zu spans taken out"), result.spans, result.poles, result.files,
	    result.lines.size(), result.convertedSpans).c_str());
	if (false == state.overrides.empty())
		ImGui::TextDisabled("%s", format(STR_C("%zu places chosen by hand"), state.overrides.size()).c_str());
	ImGui::Checkbox(STR_C("Places in the view"), &state.markers);
	item_tooltip("Green: converted, yellow: converted with a doubt, red: left old, blue: chains, violet: substations");
	render_catenary_conversion_groups();
	if (state.selected < 0 || state.selected >= static_cast<int>(result.items.size()))
		return;
	if (state.probed != state.selected)
		catenary_conversion_probe();
	render_catenary_conversion_item(result.items[static_cast<std::size_t>(state.selected)]);
}

// the places in the view: a dot each, the selected one ringed with its new pole and cantilever drawn
void catenary_editor::draw_catenary_conversion_overlay() const
{
	auto const &state{m_conversion};
	if (false == state.result.has_value() || false == state.markers)
		return;
	screen_projection const projection;
	auto *drawlist{ImGui::GetBackgroundDrawList(ImGui::GetMainViewport())};
	glm::dvec3 const camera{Global.pCamera.Pos};
	auto const &items{state.result->items};
	for (auto const &entry : items)
	{
		auto const point{point_of(entry)};
		if (glm::length(point - camera) > 1500.0)
			continue;
		if (ImVec2 screen; projection.project(point, screen))
			drawlist->AddCircleFilled(screen, entry.doubts.empty() ? 3.5f : 5.0f, colour_of(entry));
	}
	if (state.selected < 0 || state.selected >= static_cast<int>(items.size()))
		return;
	auto const &entry{items[static_cast<std::size_t>(state.selected)]};
	if (ImVec2 screen; projection.project(point_of(entry), screen))
		drawlist->AddCircle(screen, 11.0f, IM_COL32(255, 255, 255, 255), 24, 2.5f);
	if (entry.kind != ItemKind::suspension || false == entry.line.has_value())
		return;
	auto const data{suspension_of(state.result->lines[*entry.line])};
	if (false == data.has_value() || false == data->has_pole)
		return;
	// the new pole up from its foot and the cantilever across to the wire
	auto const *catalog{catenary_scene_catalog()};
	auto const *pole{catalog != nullptr ? catalog->pole(data->pole_type) : nullptr};
	glm::dvec3 const foot{data->pole[0], data->pole[1], data->pole[2]};
	glm::dvec3 const wire{data->at[0], data->at[1], data->at[2]};
	auto const top{pole == nullptr ? 7.0 : (pole->drop.empty() ? pole->top : -pole->length)};
	auto const colour{IM_COL32(255, 255, 255, 220)};
	projection.line(drawlist, foot, foot + glm::dvec3{0.0, top, 0.0}, colour, 3.0f);
	projection.line(drawlist, glm::dvec3{foot.x, wire.y + 1.2, foot.z}, wire + glm::dvec3{0.0, 1.2, 0.0}, colour, 2.0f);
	projection.line(drawlist, glm::dvec3{foot.x, wire.y, foot.z}, wire, colour, 2.0f);
}

// the self-test of the review: catreview (analyse, waiting for it), catreviewgroup <n> (the n-th kind of doubt, from 1), catreviewitem <n>
// (the n-th place of it, flown to), catreviewset keep | card <card> <execution> | pole <name> | clear (the choice for the selected place)
bool catenary_editor::catenary_conversion_selftest(std::string const &Command, std::istringstream &Words)
{
	auto &state{m_conversion};
	if (Command == "catreview")
	{
		catenary_choose_page(7);
		catenary_conversion_analyse();
		catenary_conversion_collect(true);
		return true;
	}
	if (false == state.result.has_value())
		return false;
	auto const &result{*state.result};
	if (Command == "catreviewgroup")
	{
		std::size_t number{0};
		Words >> number;
		state.group = number >= 1 && number <= result.problems.size() ? result.problems[number - 1].first : std::string{};
		WriteLog(std::format("SELFTEST catreviewgroup: {}", state.group));
		return true;
	}
	if (Command == "catreviewitem")
	{
		std::size_t number{0};
		Words >> number;
		std::size_t seen{0};
		for (std::size_t index = 0; index < result.items.size(); ++index)
		{
			if (false == includes(result.items[index].doubts, state.group) || ++seen != number)
				continue;
			catenary_conversion_fly(index);
			auto const &entry{result.items[index]};
			WriteLog(std::format("SELFTEST catreviewitem: {} {} at {:.1f} {:.1f} {:.1f}{}", kind_name(entry.kind), entry.name.empty() ? entry.include : entry.name, entry.at[0],
			    entry.at[1], entry.at[2], entry.line.has_value() ? ": " + result.lines[*entry.line] : std::string{}));
			break;
		}
		return true;
	}
	if (Command == "catreviewset" && state.selected >= 0)
	{
		auto const &entry{result.items[static_cast<std::size_t>(state.selected)]};
		std::string what;
		Words >> what;
		auto &choice{state.overrides[entry.source]};
		if (what == "keep")
			choice.keepOld = true;
		else if (what == "card")
			Words >> choice.card >> choice.execution;
		else if (what == "pole")
			Words >> choice.pole;
		else
			state.overrides.erase(entry.source);
		catenary_conversion_analyse();
		catenary_conversion_collect(true);
		if (state.selected >= 0)
		{
			auto const &now{state.result->items[static_cast<std::size_t>(state.selected)]};
			WriteLog(std::format("SELFTEST catreviewset: {} {}{}", kind_name(now.kind), now.name.empty() ? now.include : now.name,
			    now.line.has_value() ? ": " + state.result->lines[*now.line] : std::string{}));
		}
		return true;
	}
	return false;
}
