/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// F4 Roads, the selected piece: the road signs beside the road (editor/editorRoadSign.hpp). a sign is an ordinary model of the scenery

#include "stdafx.h"
#include "application/editormode.h"
#include "application/editoruilayer.h"
#include "application/editormodeshared.h"
#include "editor/editorFormat.hpp"
#include "editor/editorInfra.hpp"
#include "editor/editorRoad.hpp"
#include "editor/editorRoadSign.hpp"
#include "model/AnimModel.h"
#include "model/MdlMngr.h"
#include "rendering/renderer.h"
#include "scene/sceneeditor.h"
#include "scene/scenelayers.h"
#include "simulation/simulation.h"
#include "utilities/translation.h"
#include "world/Road.h"

#include "imgui/imgui.h"
#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <filesystem>
#include <format>
#include <string>
#include <string_view>
#include <system_error>
#include <unordered_set>
#include <vector>

namespace
{

// what the names of the models of the signs begin with; one word of a node header
constexpr std::string_view sign_prefix{"roadsign_"};
constexpr double sign_gap{0.5}; // from what's built along the road to the pole
constexpr double sign_reach{8.0}; // a sign this far past that isn't of this road any more

std::string lower(std::string Text)
{
	std::ranges::transform(Text, Text.begin(), [](unsigned char const Letter) { return static_cast<char>(std::tolower(Letter)); });
	return Text;
}

// the name as plain text, in small letters; empty for one with letters the signs have none of
std::string plain(std::filesystem::path const &Name)
{
	auto const name{Name.u8string()};
	if (std::ranges::any_of(name, [](char8_t const Letter) { return Letter > 0x7f; }))
		return {};
	return lower(std::string{name.begin(), name.end()});
}

// the signs there are both an image and a model for
std::vector<std::string> signs_on_disk()
{
	std::vector<std::string> codes;
	std::error_code error;
	for (std::filesystem::directory_iterator it{"textures/znaki", error}; false == static_cast<bool>(error) && it != std::filesystem::directory_iterator{}; it.increment(error))
	{
		auto const extension{plain(it->path().extension())};
		if (extension != ".dds" && extension != ".mat" && extension != ".png" && extension != ".tga")
			continue;
		auto const code{plain(it->path().stem())};
		if (code.empty())
			continue;
		// the texture is asked for by the name in small letters, which matters where the names of files are told apart by case
		if (false == std::filesystem::exists(it->path().parent_path() / std::filesystem::path{code}.concat(it->path().extension().u8string()), error))
			continue;
		if (auto const model{road_sign::model_of(code)}; model.empty() || TModelsManager::find_on_disk(model).empty())
			continue;
		if (std::ranges::find(codes, code) == codes.end())
			codes.emplace_back(code);
	}
	std::ranges::sort(codes, road_sign::ahead);
	return codes;
}

// the sign the way it's shown in a list: its code and what it says
std::string sign_label(std::string const &Code)
{
	auto label{Code};
	if (false == label.empty())
		label.front() = static_cast<char>(std::toupper(static_cast<unsigned char>(label.front())));
	std::string meaning{road_sign::meaning_of(Code)};
	if (meaning.empty())
		return label;
	meaning = STR(meaning);
	// the part of a text past ## tells apart texts which are alike
	meaning.resize(std::min(meaning.find("##"), meaning.size()));
	return label + ", " + meaning;
}

// the sign a model shows, by the image put on it
std::string code_of(TAnimModel const &Model)
{
	auto const skin{Model.Material()->replacable_skins[1]};
	if (skin == null_handle)
		return {};
	return lower(std::filesystem::path{std::string{GfxRenderer->Material(skin)->GetName()}}.stem().string());
}

} // namespace

// where a sign stands: past all that's built along the road, facing the traffic of that side
editor_mode::roadside_place editor_mode::road_sign_place(road_node const &Road, bool const Onleft, double const Station) const
{
	auto const &state{Road.definition()};
	auto const length{state.length()};
	glm::dvec3 outwards;
	roadside_place place;
	place.position = state.beside(Station, (Onleft ? 1.0 : -1.0) * (Road.reach_beside(Station, Onleft) + sign_gap), outwards);
	auto const tangent{state.tangent(length > 0.0 ? editor_road::nearest_parameter(state, state.beside(Station, 0.0, outwards)) : 0.0)};
	place.angle = infra::heading(glm::dvec2{tangent.x, tangent.z} * (state.goes_along(Onleft) ? -1.0 : 1.0));
	place.position.y = ground_heights({place.position}, true).front();
	return place;
}

// the signs which stand beside the selected piece, in their order along it
std::vector<editor_mode::placed_sign> editor_mode::road_signs() const
{
	std::vector<placed_sign> signs;
	auto const &road{*m_roadtool.selected};
	auto const &state{road.definition()};
	auto const length{state.length()};
	for (auto *model : simulation::Instances.sequence())
	{
		if (model == nullptr || false == model->name().starts_with(sign_prefix) || glm::distance(model->location(), road.location()) > length + 50.0)
			continue;
		auto const t{editor_road::nearest_parameter(state, model->location())};
		auto const offset{model->location() - state.point(t)};
		auto const tangent{glm::normalize(state.tangent(t))};
		auto const onleft{offset.x * tangent.z - offset.z * tangent.x > 0.0};
		auto const station{editor_road::station(state, t)};
		// past an end of the piece a sign is of the next one
		if (std::abs(offset.x * tangent.x + offset.z * tangent.z) > 0.5 || std::hypot(offset.x, offset.z) > road.reach_beside(station, onleft) + sign_reach)
			continue;
		signs.push_back({model, code_of(*model), onleft, static_cast<float>(station)});
	}
	std::ranges::sort(signs, {}, &placed_sign::at);
	return signs;
}

// a list of all the signs. returns: true if one was picked
bool editor_mode::road_sign_combo(char const *Label, std::string &Code)
{
	if (false == m_signs.searched)
	{
		m_signs.codes = signs_on_disk();
		m_signs.searched = true;
	}
	auto picked{false};
	ImGui::SetNextItemWidth(260.0f);
	if (false == ImGui::BeginCombo(Label, sign_label(Code).c_str(), ImGuiComboFlags_HeightLarge))
		return false;
	std::array<char const *, static_cast<std::size_t>(road_sign::family::count)> const families{STR_C("Warning signs (A)"), STR_C("Prohibitions (B)"), STR_C("Mandatory signs (C)"),
	                                                                                      STR_C("Information signs (D)"), STR_C("At level crossings (G)")};
	auto family{road_sign::family::count};
	for (auto const &code : m_signs.codes)
	{
		if (auto const next{road_sign::family_of(code)}; next != family)
		{
			family = next;
			ImGui::SeparatorText(families[static_cast<std::size_t>(family)]);
		}
		if (ImGui::Selectable(sign_label(code).c_str(), code == Code) && code != Code)
		{
			Code = code;
			picked = true;
		}
	}
	ImGui::EndCombo();
	return picked;
}

// the signs beside the selected piece for the panel: the models of the scenery aren't gone through by their names with every frame
std::vector<editor_mode::placed_sign> const &editor_mode::road_signs_listed()
{
	auto &list{m_sign_list};
	// a model can be gone in the meantime, with a tile of the scenery as well, which doesn't tell the editor
	std::unordered_set<TAnimModel const *> missing;
	for (auto const &sign : list.signs)
		missing.emplace(sign.model);
	if (false == missing.empty())
	{
		for (auto const *model : simulation::Instances.sequence())
			missing.erase(model);
	}
	if (auto const now{ImGui::GetTime()}; list.road != m_roadtool.selected || now > list.until || false == missing.empty())
		list = {m_roadtool.selected, now + 1.0, road_signs()};
	return list.signs;
}

void editor_mode::render_road_signs()
{
	auto &tool{m_roadtool};
	if (tool.selected == nullptr || false == ImGui::CollapsingHeader(STR_C("Road signs##roadsigns")))
		return;
	road_sign_combo(STR_C("Sign##newroadsign"), m_signs.code);
	if (m_signs.codes.empty())
		ImGui::TextWrapped("%s", STR_C("There are no road signs in textures/znaki and models/znaki"));
	auto const length{static_cast<float>(tool.selected->definition().length())};
	m_signs.at = std::min(m_signs.at, length);
	number_field(STR_C("At [m]##newroadsign"), m_signs.at, 5.0f, "%.1f", ImGuiInputTextFlags_None);
	m_signs.at = std::clamp(m_signs.at, 0.f, length);
	item_tooltip("Distance from the start of the axis of the piece");
	if (ImGui::Button(STR_C("Add on the left##roadsign")))
	{
		road_sign_add(m_signs.code, true, m_signs.at);
		m_sign_list.until = 0.0;
	}
	ImGui::SameLine();
	if (ImGui::Button(STR_C("Add on the right##roadsign")))
	{
		road_sign_add(m_signs.code, false, m_signs.at);
		m_sign_list.until = 0.0;
	}
	item_tooltip("The sign stands past the sidewalk, the shoulder and the barrier, facing the traffic of its side.\nIt's an ordinary model of the scenery, so it can be moved and turned by hand as well.\nThe signs are for show: the traffic goes by the speed limit and the junctions set in the roads");
	auto const signs{road_signs_listed()};
	for (std::size_t index = 0; index < signs.size(); ++index)
	{
		ImGui::PushID(static_cast<int>(index));
		auto const changed{render_road_sign(signs[index])};
		ImGui::PopID();
		// the models can be gone after a change, so the list isn't gone through any further
		if (changed)
		{
			m_sign_list.until = 0.0;
			break;
		}
	}
}

// returns: true if the sign was changed
bool editor_mode::render_road_sign(placed_sign const &Sign)
{
	auto const title{format(Sign.onleft ? STR_C("%s, on the left at %.0f m") : STR_C("%s, on the right at %.0f m"), sign_label(Sign.code).c_str(), Sign.at)};
	if (false == ImGui::TreeNodeEx((title + "###" + Sign.model->name()).c_str(), ImGuiTreeNodeFlags_SpanAvailWidth))
		return false;
	auto changed{false};
	auto code{Sign.code};
	auto at{Sign.at};
	if (road_sign_combo(STR_C("Sign##roadsign"), code))
	{
		road_sign_replace(Sign, code);
		changed = true;
	}
	else if (number_field(STR_C("At [m]##roadsign"), at, 1.0f, "%.1f"))
	{
		road_sign_move(Sign, Sign.onleft, at);
		changed = true;
	}
	else if (ImGui::Button(STR_C("To the other side##roadsign")))
	{
		road_sign_move(Sign, false == Sign.onleft, Sign.at);
		changed = true;
	}
	ImGui::SameLine();
	if (false == changed && ImGui::Button(STR_C("Turn round##roadsign")))
	{
		road_sign_turn(Sign);
		changed = true;
	}
	ImGui::SameLine();
	if (false == changed && ImGui::Button(STR_C("Remove the sign##roadsign")))
	{
		if (road_sign_changeable(Sign))
			delete_model(Sign.model, false);
		changed = true;
	}
	ImGui::TreePop();
	return changed;
}

bool editor_mode::road_sign_changeable(placed_sign const &Sign)
{
	std::string reason;
	if (scene::Layers.editable(Sign.model, &reason))
		return true;
	m_roadtool.status = cannot_change(Sign.model->name(), reason);
	return false;
}

// tells why a sign can't stand at a place, empty if it can
std::string editor_mode::road_sign_issue(double const Station, glm::dvec3 const &Position) const
{
	auto const &state{m_roadtool.selected->definition()};
	if (road_bridge::overlaps(state.bridges, state.length(), Station - 0.5, Station + 0.5))
		return STR_C("A sign can't stand on a bridge");
	if (auto const *road{editor_road::occupying(Position, *m_roadtool.selected)}; road != nullptr)
		return format(STR_C("The sign would stand on the road \"%s\""), road->name().c_str());
	return {};
}

// makes a model of a sign. returns: nullptr if there's none for it
TAnimModel *editor_mode::road_sign_create(std::string const &Code, glm::dvec3 const &Position, glm::vec3 const &Angles)
{
	auto const file{road_sign::model_of(Code)};
	static int counter{0};
	std::string name;
	do
	{
		name = std::format("{}{}", sign_prefix, ++counter);
	} while (simulation::Instances.find(name) != nullptr);
	auto *model{file.empty() || TModelsManager::find_on_disk(file).empty() ? nullptr
	                                                                        : simulation::State.create_model("node 1000 0 none model 0 0 0 0 " + file + ".t3d znaki/" + Code + " endmodel", name, Position)};
	if (model == nullptr)
	{
		m_roadtool.status = format(STR_C("There's no model for the sign %s"), Code.c_str());
		return nullptr;
	}
	model->Angles(Angles);
	model->mark_dirty();
	add_to_hierarchy(model);
	push_snapshot(model, EditorSnapshot::Action::Add);
	return model;
}

void editor_mode::road_sign_add(std::string const &Code, bool const Onleft, double const Station)
{
	auto const place{road_sign_place(*m_roadtool.selected, Onleft, Station)};
	if (auto const issue{road_sign_issue(Station, place.position)}; false == issue.empty())
	{
		m_roadtool.status = issue;
		return;
	}
	if (road_sign_create(Code, place.position, glm::vec3{0.f, static_cast<float>(std::remainder(place.angle, 360.0)), 0.f}) != nullptr)
		m_roadtool.status = STR_C("Sign added, Ctrl+Z takes it back");
}

// another sign in the same place, the way that one was put by hand if it was
void editor_mode::road_sign_replace(placed_sign const &Sign, std::string const &Code)
{
	if (false == road_sign_changeable(Sign))
		return;
	auto const before{history_room(2)};
	if (road_sign_create(Code, Sign.model->location(), Sign.model->Angles()) == nullptr)
		return;
	delete_model(Sign.model, false);
	history_join_since(before);
	m_roadtool.status = STR_C("Sign changed, Ctrl+Z takes it back");
}

void editor_mode::road_sign_move(placed_sign const &Sign, bool const Onleft, double const Station)
{
	if (false == road_sign_changeable(Sign))
		return;
	auto const station{std::clamp(Station, 0.0, m_roadtool.selected->definition().length())};
	auto const place{road_sign_place(*m_roadtool.selected, Onleft, station)};
	if (auto const issue{road_sign_issue(station, place.position)}; false == issue.empty())
	{
		m_roadtool.status = issue;
		return;
	}
	push_snapshot(Sign.model);
	scene::basic_editor::place(Sign.model, place.position);
	Sign.model->Angles(glm::vec3{0.f, static_cast<float>(std::remainder(place.angle, 360.0)), 0.f});
	Sign.model->mark_dirty();
	m_roadtool.status = STR_C("Sign changed, Ctrl+Z takes it back");
}

void editor_mode::road_sign_turn(placed_sign const &Sign)
{
	if (false == road_sign_changeable(Sign))
		return;
	push_snapshot(Sign.model);
	auto angles{Sign.model->Angles()};
	angles.y = static_cast<float>(std::remainder(angles.y + 180.0, 360.0));
	Sign.model->Angles(angles);
	Sign.model->mark_dirty();
	m_roadtool.status = STR_C("Sign changed, Ctrl+Z takes it back");
}
