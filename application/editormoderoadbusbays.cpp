/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// F4 Roads, the selected piece: the bays for the buses beside the road (world/RoadBusBay.h), and the models of their shelters

#include "stdafx.h"
#include "application/editormode.h"
#include "application/editoruilayer.h"
#include "application/editormodeshared.h"
#include "editor/editorFormat.hpp"
#include "editor/editorInfra.hpp"
#include "editor/editorRoad.hpp"
#include "model/AnimModel.h"
#include "model/MdlMngr.h"
#include "model/Model3d.h"
#include "scene/sceneeditor.h"
#include "scene/scenelayers.h"
#include "simulation/simulation.h"
#include "utilities/translation.h"
#include "world/Road.h"

#include "imgui/imgui.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <format>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace
{

// what the names of the models of the shelters begin with; one word of a node header
constexpr std::string_view shelter_prefix{"busshelter_"};

// the shelters which come with the game data
struct shelter_model
{
	char const *file; // under models/, without the extension
	char const *title;
	double turn; // degrees from the way its model faces to the way it's open
	float halfdepth; // m
};
constexpr std::array<shelter_model, 2> shelter_models{shelter_model{"miejskie/wiata_szyby", "Shelter with glass panes##busbay", 180.0, 1.0f},
                                                      shelter_model{"miejskie/wiata_blaszana", "Shelter of corrugated steel##busbay", 0.0, 1.5f}};

constexpr float shelter_half_depth{1.0f}; // of a shelter which isn't one of these

// a file of a model without its extension, with the slashes the scenery has
std::string bare_file(std::string File)
{
	std::ranges::replace(File, '\\', '/');
	for (auto const extension : {std::string_view{".t3d"}, std::string_view{".e3d"}})
	{
		if (File.ends_with(extension))
			File.resize(File.size() - extension.size());
	}
	return File;
}

bool model_exists(std::string const &File)
{
	return false == TModelsManager::find_on_disk(File).empty();
}

double shelter_turn(std::string const &File)
{
	auto const known{std::ranges::find_if(shelter_models, [&File](shelter_model const &Model) { return File == Model.file; })};
	return known != shelter_models.end() ? known->turn : 0.0;
}

float shelter_depth(std::string const &File)
{
	auto const known{std::ranges::find_if(shelter_models, [&File](shelter_model const &Model) { return File == Model.file; })};
	return known != shelter_models.end() ? known->halfdepth : shelter_half_depth;
}

// the least there's to be from the edge of a bay to the middle of a shelter, so it stands behind the sidewalk and not on it
float shelter_gap(road_node::state const &Road, bool const Onleft, std::string const &File)
{
	auto const side{Onleft ? 0 : 1};
	if (Road.sides[side].type != road_node::side_type::sidewalk)
		return 0.f;
	return (Road.kerbs[side] ? Road.kerbwidth : 0.f) + Road.sides[side].width + shelter_depth(File);
}

// the file of the model which stands in the scenery, the way the list has it
std::string file_of(TAnimModel const &Model)
{
	if (Model.Model() == nullptr)
		return {};
	auto file{bare_file(Model.Model()->NameGet())};
	if (std::string_view const folder{"models/"}; file.starts_with(folder))
		file.erase(0, folder.size());
	return file;
}

bool busbay_number(char const *Label, float &Value)
{
	return number_field(Label, Value, 0.5f, "%.2f");
}

// true if a bay of any road has a shelter of that name, even one which was deleted by hand
bool shelter_named(std::string const &Name)
{
	return std::ranges::any_of(simulation::Roads.sequence(), [&Name](road_node const *Road) {
		return Road != nullptr && std::ranges::find(Road->definition().busbays, Name, &road_busbay::entry::shelter) != Road->definition().busbays.end();
	});
}

// why the buses don't drive into a bay they're to stop in
char const *bay_without_way(road_node::state const &Road)
{
	if (Road.changing())
		return STR_C("The buses pass the bay by: the piece gains or loses lanes");
	return STR_C("The buses pass the bay by: it has to lie on this piece whole, be 2.5 m deep, with 10 m to stop and 10 m to drive in and out, and not across from another bay on the same lane, nor less than 20 m after one");
}

// moves the bay along the piece so none of it lies past the ends of the road. returns: false if there's no room for it
bool fit_on_road(road_node const &Road, road_busbay::entry &Bay)
{
	auto const length{static_cast<float>(Road.definition().length())};
	Bay.at = std::clamp(Bay.at, 0.f, length);
	auto const excess{Road.bay_excess(Bay)};
	if (excess[0] <= 0.0 && excess[1] <= 0.0)
		return true;
	if (excess[0] > 0.0 && excess[1] > 0.0)
		return false;
	Bay.at += static_cast<float>(excess[0] - excess[1]);
	if (Bay.at < 0.f || Bay.at > length)
		return false;
	auto const left{Road.bay_excess(Bay)};
	return left[0] < 0.01 && left[1] < 0.01;
}

// what stands in the way of a bay, empty if nothing does. Without: the bay it's there in place of. File: of its shelter, empty without one
std::string busbay_issue(road_node const &Road, road_busbay::entry const &Bay, road_busbay::entry const *Without, std::string const &File)
{
	if (Road.bay_overlaps(Bay, Without))
		return STR_C("The bay would lie over another bay");
	auto const on_bridge = [](auto const &Place) {
		auto const &state{Place.first->definition()};
		return road_bridge::overlaps(state.bridges, state.length(), Place.second.from, Place.second.to());
	};
	if (std::ranges::any_of(Road.bay_spans(Bay), on_bridge))
		return STR_C("The bay would lie on a bridge");
	auto const shelter{File.empty() ? 0.0 : static_cast<double>(Bay.gap + shelter_depth(File))};
	if (auto const *other{editor_road::beside_busbay(Road, Bay, shelter)}; other != nullptr)
		return format(STR_C("The bay would get into the road \"%s\" or its sidewalk"), other->name().c_str());
	return {};
}

// true if the two take up different places along the road
bool lies_differently(road_busbay::entry const &First, road_busbay::entry const &Second)
{
	return First.where != Second.where || First.at != Second.at || First.start != Second.start || First.length != Second.length || First.end != Second.end;
}

// fits a changed bay on the road. one which doesn't fit is let through as it is if less of it lies past the ends than of the
// bay it was, so a bay whose road was made shorter can be cut down step by step. returns: false if the change can't be made
bool fit_changed(road_node const &Road, road_busbay::entry const &Before, road_busbay::entry &Bay)
{
	auto fitted{Bay};
	if (fit_on_road(Road, fitted))
	{
		Bay = fitted;
		return true;
	}
	auto const before{Road.bay_excess(Before)};
	auto const after{Road.bay_excess(Bay)};
	return after[0] + after[1] < before[0] + before[1] - 0.001;
}

} // namespace

// the bays for the buses beside the selected piece. like the barriers they're changed apart from its layout; vehicles on the
// road stand in the way of that only where the paths of the buses change
void editor_mode::render_road_busbays()
{
	auto const &tool{m_roadtool};
	if (tool.selected == nullptr || false == ImGui::CollapsingHeader(STR_C("Bus bays##busbays")))
		return;
	if (ImGui::Button(STR_C("Add on the left##busbay")))
		road_busbay_add(true);
	ImGui::SameLine();
	if (ImGui::Button(STR_C("Add on the right##busbay")))
		road_busbay_add(false);
	item_tooltip("A bay for the buses to stop in, on either side of the road or on both. The edge of the road is led around it\nwith its kerb, sidewalk, shoulder and bank, and a safety barrier is broken along it. A bay longer than the piece\ngoes on along the pieces next to it. It keeps 15 m from a junction, and clear of the other roads and bays.\nLeft and right are told facing along the axis of the piece, as its sides are");
	// a change makes the bays anew, so the list isn't gone through any further then
	auto const bays{tool.selected->definition().busbays};
	for (std::size_t index = 0; index < bays.size() && bays == tool.selected->definition().busbays; ++index)
	{
		ImGui::PushID(static_cast<int>(index));
		render_road_busbay(index);
		ImGui::PopID();
	}
}

void editor_mode::render_road_busbay(std::size_t const Index)
{
	auto const &road{m_roadtool.selected->definition()};
	auto bay{road.busbays[Index]};
	auto const title{format(bay.where == road_busbay::side::left ? STR_C("Bay %d, on the left at %.0f m") : STR_C("Bay %d, on the right at %.0f m"), static_cast<int>(Index) + 1, bay.at)};
	// the number after ### keeps the row the same one as its text changes
	if (false == ImGui::TreeNodeEx((title + "###busbay").c_str(), ImGuiTreeNodeFlags_DefaultOpen | ImGuiTreeNodeFlags_SpanAvailWidth))
		return;
	render_road_busbay_fields(Index, bay);
	ImGui::TreePop();
}

void editor_mode::render_road_busbay_fields(std::size_t const Index, road_busbay::entry &Bay)
{
	auto const &road{m_roadtool.selected->definition()};
	render_road_busbay_warnings(road.busbays[Index]);
	if (render_road_busbay_shape(Bay, road))
	{
		road_busbay_change(Index, Bay);
		return;
	}
	if (ImGui::Checkbox(STR_C("The buses stop here##busbay"), &Bay.stops))
	{
		road_busbay_change(Index, Bay);
		return;
	}
	item_tooltip("The buses driven by the computer turn into the bay, stand there for 60 s and come back to the lane once the traffic lets them.\nA bus is a vehicle with PublicTransport=Yes in its .fiz, or without that key a road vehicle for 15 passengers or more");
	if (auto const ways{road.bay_ways()}; Bay.stops && std::ranges::find(ways, Index, &road_busbay::way::bay) == ways.end())
		ImGui::TextWrapped("%s", bay_without_way(road));
	render_road_busbay_shelter(Index, road.busbays[Index]);
	// each bay has a button of its own: Del takes the selected road
	if (ImGui::Button(STR_C("Remove the bay##busbay")))
		road_busbay_remove(Index);
}

// tells what's wrong with a bay which was fine once: the road, or what's around it, was changed since, or it's from a file
void editor_mode::render_road_busbay_warnings(road_busbay::entry const &Bay)
{
	auto const look = [this](road_node const &Road, road_busbay::entry const &Entry) { return road_busbay_look(Road, Entry); };
	for (auto const &warning : m_busbay_notes.lines(*m_roadtool.selected, Bay, ImGui::GetTime(), look))
		ImGui::TextWrapped("%s", warning.c_str());
}

// what's wrong with a bay of the piece
std::vector<std::string> editor_mode::road_busbay_look(road_node const &road, road_busbay::entry const &Bay) const
{
	auto const *model{road_busbay_model(Bay)};
	auto const file{model != nullptr ? file_of(*model) : std::string{}};
	std::vector<std::string> warnings;
	if (model == nullptr && Bay.shelter != "none")
		warnings.emplace_back(STR_C("The shelter of this bay is gone: its model was deleted, or it was given a name with a colon. Pick a shelter again, or none"));
	if (auto const excess{road.bay_excess(Bay)}; excess[0] + excess[1] > 0.01)
		warnings.emplace_back(STR_C("It reaches past an end of the road, or it's closer than 15 m to a junction"));
	if (auto const issue{busbay_issue(road, Bay, &Bay, file)}; false == issue.empty())
		warnings.emplace_back(issue);
	if (model != nullptr && Bay.gap < shelter_gap(road.definition(), Bay.where == road_busbay::side::left, file) - 0.01f)
		warnings.emplace_back(STR_C("The shelter stands on the sidewalk: move it further from the edge"));
	return warnings;
}

// returns: true if the bay was changed
bool editor_mode::render_road_busbay_shape(road_busbay::entry &Bay, road_node::state const &Road)
{
	auto changed{false};
	auto const onleft{Bay.where == road_busbay::side::left};
	std::array<char const *, 2> const sides{STR_C("Left side##busbay"), STR_C("Right side##busbay")};
	auto side{onleft ? 0 : 1};
	ImGui::SetNextItemWidth(120.0f);
	if (ImGui::Combo(STR_C("Side##busbay"), &side, sides.data(), static_cast<int>(sides.size())) && (side == 0) != onleft)
	{
		Bay.where = (side == 0 ? road_busbay::side::left : road_busbay::side::right);
		// the way in is as long as it was, for the traffic of that side
		if (Road.goes_along(true) != Road.goes_along(false))
			std::swap(Bay.start, Bay.end);
		return true;
	}
	changed = busbay_number(STR_C("Middle at [m]##busbay"), Bay.at) || changed;
	item_tooltip("Distance from the start of the axis of the piece to the middle of the part the buses stop at");
	changed = busbay_number(STR_C("Stopping length [m]##busbay"), Bay.length) || changed;
	changed = busbay_number(STR_C("Depth [m]##busbay"), Bay.depth) || changed;
	auto const along{Road.goes_along(onleft)};
	changed = busbay_number(STR_C("Way in [m]##busbay"), along ? Bay.start : Bay.end) || changed;
	changed = busbay_number(STR_C("Way out [m]##busbay"), along ? Bay.end : Bay.start) || changed;
	return changed;
}

void editor_mode::render_road_busbay_shelter(std::size_t const Index, road_busbay::entry const &Bay)
{
	auto const *model{road_busbay_model(Bay)};
	auto const file{model != nullptr ? file_of(*model) : std::string{}};
	auto const known{std::ranges::find_if(shelter_models, [&file](shelter_model const &Model) { return file == Model.file; })};
	std::string preview{STR_C("No shelter##busbay")};
	if (known != shelter_models.end())
		preview = STR_C(known->title);
	else if (model != nullptr)
		preview = file;
	// the part of a text past ## tells apart the items of the window, a preview is shown as it is
	preview.resize(std::min(preview.find("##"), preview.size()));
	ImGui::SetNextItemWidth(220.0f);
	if (ImGui::BeginCombo(STR_C("Shelter##busbay"), preview.c_str()))
	{
		std::optional<std::string> picked;
		if (ImGui::Selectable(STR_C("No shelter##busbay"), model == nullptr))
			picked = std::string{};
		for (auto const &entry : shelter_models)
		{
			if (ImGui::Selectable(STR_C(entry.title), file == entry.file))
				picked = entry.file;
		}
		ImGui::EndCombo();
		// a shelter deleted by hand leaves its name in the bay: picking none clears it
		if (picked.has_value() && (*picked != file || (picked->empty() && Bay.shelter != "none")))
		{
			road_busbay_shelter(Index, *picked);
			return;
		}
	}
	std::array<char, 256> typed{};
	m_busbay_model.copy(typed.data(), typed.size() - 1);
	ImGui::SetNextItemWidth(220.0f);
	auto const confirmed{ImGui::InputTextWithHint(STR_C("Other model##busbay"), STR_C("a file under models/"), typed.data(), typed.size(), ImGuiInputTextFlags_EnterReturnsTrue)};
	m_busbay_model = typed.data();
	if (confirmed && false == m_busbay_model.empty())
	{
		road_busbay_shelter(Index, bare_file(m_busbay_model));
		return;
	}
	if (model == nullptr)
		return;
	auto bay{Bay};
	if (busbay_number(STR_C("From the edge to the shelter [m]##busbay"), bay.gap))
	{
		road_busbay_change(Index, bay);
		return;
	}
	item_tooltip("From the edge of the bay to the middle of the shelter");
	if (ImGui::Button(STR_C("Put the shelter back in its place##busbay")))
		road_busbay_shelter_back(Index);
	item_tooltip("The shelter is an ordinary model of the scenery: it goes along with a change of the bay, and can be moved and turned by hand.\nThis puts it behind the middle of the bay again, for example after the road was moved");
}

TAnimModel *editor_mode::road_busbay_model(road_busbay::entry const &Bay) const
{
	return Bay.shelter == "none" ? nullptr : simulation::Instances.find(Bay.shelter);
}

// where the shelter of a bay stands: behind the middle of the bay, facing the road
editor_mode::roadside_place editor_mode::road_busbay_place(road_node const &Road, road_busbay::entry const &Bay) const
{
	auto const &state{Road.definition()};
	auto const onleft{Bay.where == road_busbay::side::left};
	auto const side{onleft ? 0 : 1};
	auto const direction{onleft ? 1.0 : -1.0};
	auto const length{state.length()};
	auto const edge{0.5 * state.span(length > 0.0 ? Bay.at / length : 0.0) + Bay.depth};
	glm::dvec3 outwards;
	roadside_place place;
	place.position = state.beside(Bay.at, direction * (edge + Bay.gap), outwards);
	place.angle = infra::heading(glm::dvec2{-outwards.x, -outwards.z} * direction);
	auto const &lining{state.sides[side]};
	auto const kerb{state.kerbs[side] ? state.kerbwidth : 0.f};
	auto const *model{road_busbay_model(Bay)};
	auto const front{Bay.gap - (model != nullptr ? shelter_depth(file_of(*model)) : shelter_half_depth)};
	if (lining.type != road_node::side_type::none && front <= kerb + lining.width + 0.01f)
	{
		// its front is on what lies beside the bay, so it's level with that
		if (lining.type == road_node::side_type::sidewalk)
			place.position.y += state.kerbheight;
		return place;
	}
	place.position.y = ground_heights({place.position}, true).front();
	return place;
}

// true if what's built along the selected piece, its bays and bridges, can be changed; tells why where they can't
bool editor_mode::road_restyle_allowed()
{
	auto &tool{m_roadtool};
	if (tool.selected == nullptr)
		return false;
	std::string reason;
	if (editor_road::can_restyle(*tool.selected, &reason))
		return true;
	tool.status = cannot_change(tool.selected->name(), reason);
	return false;
}

// returns: false if the change can't be made; tells why then
bool editor_mode::road_busbays_apply(std::vector<road_busbay::entry> const &Bays)
{
	auto &tool{m_roadtool};
	auto *road{tool.selected};
	auto state{road->definition()};
	state.busbays = Bays;
	state.normalize();
	if (state.busbays == road->definition().busbays)
		return true;
	// the lanes are made anew where the buses get other paths, which can't be done under the vehicles
	if (std::string reason; editor_road::moves_bus_paths(*road, state) && false == editor_road::can_edit(*road, &reason))
	{
		tool.status = cannot_change(road->name(), reason);
		return false;
	}
	editor_road::record record;
	record.look_only = true;
	record.roads.emplace_back(road, road->definition());
	editor_road::apply_look(std::vector<std::pair<road_node *, road_node::state>>{{road, state}});
	push_road_snapshot(std::move(record));
	tool.settings.busbays = road->definition().busbays;
	tool.status = STR_C("Bus bays changed, Ctrl+Z takes it back");
	return true;
}

// adds the bay where there's room for it along the selected piece. Forbuses: only where the buses get ways through it. false if there's no such place
bool editor_mode::road_busbay_try(road_busbay::entry Bay, bool const Forbuses)
{
	auto const &road{*m_roadtool.selected};
	auto const &state{road.definition()};
	for (auto const place : road_busbay::places(Bay, road.bays(), state.length()))
	{
		Bay.at = place;
		if (false == fit_on_road(road, Bay))
			continue;
		if (Forbuses)
			Bay.at = road_busbay::kept_inside(Bay, state.length());
		auto wanted{state};
		wanted.busbays.emplace_back(Bay);
		if (auto const ways{wanted.bay_ways()}; Forbuses && std::ranges::find(ways, wanted.busbays.size() - 1, &road_busbay::way::bay) == ways.end())
			continue;
		if (auto const excess{road.bay_excess(Bay)}; excess[0] + excess[1] > 0.01 || false == busbay_issue(road, Bay, nullptr, {}).empty())
			continue;
		// a refusal says why in the panel, so there's nothing more to try
		road_busbays_apply(wanted.busbays);
		return true;
	}
	return false;
}

void editor_mode::road_busbay_add(bool const Onleft)
{
	if (false == road_restyle_allowed())
		return;
	auto &tool{m_roadtool};
	auto const &road{tool.selected->definition()};
	road_busbay::entry bay;
	bay.where = (Onleft ? road_busbay::side::left : road_busbay::side::right);
	// the way in is the longer one
	if (false == road.goes_along(Onleft))
		std::swap(bay.start, bay.end);
	// the buses stop in a bay which lies on the piece as a whole, so one is made shorter for a short piece
	if (road_busbay_try(bay, true) || road_busbay_try(road_busbay::shortened(bay, road.length()), true) || road_busbay_try(bay, false))
		return;
	tool.status = STR_C("There's no free place for the bay along this piece: it can't lie over another bay or road, reach past an end of the road or be closer than 15 m to a junction");
}

void editor_mode::road_busbay_change(std::size_t const Index, road_busbay::entry Bay)
{
	if (false == road_restyle_allowed())
		return;
	auto &tool{m_roadtool};
	auto &road{*tool.selected};
	auto const present{road.definition().busbays[Index]};
	// within the limits first, so it's fitted the way it's going to be
	std::vector fitted{Bay};
	road_busbay::normalize(fitted, road.definition().length());
	// only what lies along the road is fitted to it: a change of the depth leaves a bay which got past an end where it is
	if (lies_differently(present, fitted.front()) && false == fit_changed(road, present, fitted.front()))
	{
		tool.status = STR_C("The bay would reach past an end of the road or be closer than 15 m to a junction, or its middle would leave this piece");
		return;
	}
	if (fitted.front() == present)
		return;
	auto *model{road_busbay_model(present)};
	auto const &own{road.definition().busbays[Index]};
	auto const file{model != nullptr ? file_of(*model) : std::string{}};
	// one which is in the way of something already can still be changed
	if (auto const issue{busbay_issue(road, fitted.front(), &own, file)}; false == issue.empty() && busbay_issue(road, present, &own, file).empty())
	{
		tool.status = issue;
		return;
	}
	auto const shifted{std::abs(fitted.front().at - Bay.at) > 0.005f};
	auto const before{history_room(2)};
	auto const from{road_busbay_place(road, present)};
	auto bays{road.definition().busbays};
	bays[Index] = fitted.front();
	if (false == road_busbays_apply(bays))
		return;
	if (shifted)
		tool.status = STR_C("The bay was moved along the road to fit on it, Ctrl+Z takes it back");
	if (model != nullptr && false == scene::Layers.editable(model))
		tool.status = STR_C("Bus bays changed, but the shelter is on a locked layer and stays as it was");
	else if (model != nullptr)
	{
		// the shelter goes along, with whatever it was moved and turned by
		auto const to{road_busbay_place(road, fitted.front())};
		push_snapshot(model);
		scene::basic_editor::place(model, model->location() + to.position - from.position);
		auto angles{model->Angles()};
		angles.y = static_cast<float>(std::remainder(angles.y + to.angle - from.angle, 360.0));
		model->Angles(angles);
		model->mark_dirty();
	}
	history_join_since(before);
}

void editor_mode::road_busbay_remove(std::size_t const Index)
{
	if (false == road_restyle_allowed())
		return;
	auto bays{m_roadtool.selected->definition().busbays};
	auto *model{road_busbay_model(bays[Index])};
	bays.erase(bays.begin() + static_cast<std::ptrdiff_t>(Index));
	auto const before{history_room(2)};
	if (false == road_busbays_apply(bays))
		return;
	if (model != nullptr && false == scene::Layers.editable(model))
		m_roadtool.status = STR_C("Bus bays changed, but the shelter is on a locked layer and stays as it was");
	else if (model != nullptr)
		delete_model(model, false);
	history_join_since(before);
}

// gives a bay a shelter in place of the one it has. File: of the model, under models/, without the extension; empty for none
void editor_mode::road_busbay_shelter(std::size_t const Index, std::string const &File)
{
	if (false == road_restyle_allowed())
		return;
	auto &tool{m_roadtool};
	// a name in a line of the scenery ends at a space
	if (false == File.empty() && (File.find_first_of(" \t\"") != std::string::npos || false == model_exists(File)))
	{
		tool.status = format(STR_C("There's no model %s to be put in"), File.c_str());
		return;
	}
	auto bays{tool.selected->definition().busbays};
	auto &bay{bays[Index]};
	auto *old{road_busbay_model(bay)};
	if (std::string reason; old != nullptr && false == scene::Layers.editable(old, &reason))
	{
		tool.status = cannot_change(old->name(), reason);
		return;
	}
	if (false == File.empty())
	{
		auto const &road{*tool.selected};
		auto const &own{road.definition().busbays[Index]};
		bay.gap = std::max(bay.gap, shelter_gap(road.definition(), bay.where == road_busbay::side::left, File));
		if (auto const issue{busbay_issue(road, bay, &own, File)}; false == issue.empty() && busbay_issue(road, own, &own, {}).empty())
		{
			tool.status = issue;
			return;
		}
	}
	auto const before{history_room(3)};
	TAnimModel *placed{nullptr};
	if (false == File.empty())
	{
		static int counter{0};
		std::string name;
		do
		{
			name = std::format("{}{}", shelter_prefix, ++counter);
		} while (simulation::Instances.find(name) != nullptr || shelter_named(name));
		auto const place{road_busbay_place(*tool.selected, bay)};
		placed = simulation::State.create_model("node -1 0 none model 0 0 0 0 " + File + ".t3d none endmodel", name, place.position);
		if (placed == nullptr)
		{
			tool.status = format(STR_C("There's no model %s to be put in"), File.c_str());
			return;
		}
		placed->Angles(glm::vec3{0.f, static_cast<float>(std::remainder(place.angle - shelter_turn(File), 360.0)), 0.f});
		placed->mark_dirty();
		add_to_hierarchy(placed);
		push_snapshot(placed, EditorSnapshot::Action::Add);
	}
	if (old != nullptr)
		delete_model(old, false);
	bay.shelter = (placed != nullptr ? placed->name() : std::string{"none"});
	road_busbays_apply(bays);
	history_join_since(before);
}

void editor_mode::road_busbay_shelter_back(std::size_t const Index)
{
	auto &tool{m_roadtool};
	auto const &bay{tool.selected->definition().busbays[Index]};
	auto *model{road_busbay_model(bay)};
	if (model == nullptr)
		return;
	if (std::string reason; false == scene::Layers.editable(model, &reason))
	{
		tool.status = cannot_change(model->name(), reason);
		return;
	}
	auto const place{road_busbay_place(*tool.selected, bay)};
	push_snapshot(model);
	scene::basic_editor::place(model, place.position);
	model->Angles(glm::vec3{0.f, static_cast<float>(std::remainder(place.angle - shelter_turn(file_of(*model)), 360.0)), 0.f});
	model->mark_dirty();
	tool.status = STR_C("The shelter is back in its place, Ctrl+Z takes it back");
}
