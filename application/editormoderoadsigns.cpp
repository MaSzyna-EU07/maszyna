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
#include "application/editormoderoad.h"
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

// the code of the sign the file is the image of; empty when it's of none, or there is no model for it
std::string sign_of(std::filesystem::path const &File)
{
	if (auto const extension{plain(File.extension())}; extension != ".dds" && extension != ".mat" && extension != ".png" && extension != ".tga")
		return {};
	auto const code{plain(File.stem())};
	if (code.empty())
		return {};
	// the texture is asked for by the name in small letters, which matters where the names of files are told apart by case
	if (std::error_code error; false == std::filesystem::exists(File.parent_path() / std::filesystem::path{code}.concat(File.extension().u8string()), error))
		return {};
	auto const model{road_sign::model_of(code)};
	return model.empty() || TModelsManager::find_on_disk(model).empty() ? std::string{} : code;
}

// the signs there are both an image and a model for
std::vector<std::string> signs_on_disk()
{
	std::vector<std::string> codes;
	std::error_code error;
	std::filesystem::directory_iterator entry{"textures/znaki", error};
	while (false == static_cast<bool>(error) && entry != std::filesystem::directory_iterator{})
	{
		if (auto const code{sign_of(entry->path())}; false == code.empty() && std::ranges::find(codes, code) == codes.end())
			codes.emplace_back(code);
		entry.increment(error);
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
RoadTool::RoadsidePlace RoadTool::signPlace(road_node const &Road, bool const Onleft, double const Station) const
{
	auto const &state{Road.definition()};
	auto const length{state.length()};
	glm::dvec3 outwards;
	RoadsidePlace place;
	place.position = state.beside(Station, (Onleft ? 1.0 : -1.0) * (Road.reach_beside(Station, Onleft) + sign_gap), outwards);
	auto const tangent{state.tangent(length > 0.0 ? editor_road::nearest_parameter(state, state.beside(Station, 0.0, outwards)) : 0.0)};
	place.angle = infra::heading(glm::dvec2{tangent.x, tangent.z} * (state.goes_along(Onleft) ? -1.0 : 1.0));
	auto const level{glm::normalize(glm::dvec3{tangent.x, 0.0, tangent.z})};
	place.outwards = glm::dvec3{level.z, 0.0, -level.x} * (Onleft ? 1.0 : -1.0);
	place.onwards = level * (state.goes_along(Onleft) ? 1.0 : -1.0);
	place.position.y = services.ground_heights({place.position}, true).front();
	return place;
}

// the signs which stand beside the selected piece, in their order along it
std::vector<RoadTool::PlacedSign> RoadTool::signsBeside() const
{
	std::vector<PlacedSign> signs;
	auto const &road{*toolState.selected};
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
		signs.emplace_back(model, code_of(*model), onleft, static_cast<float>(station));
	}
	std::ranges::sort(signs, {}, &PlacedSign::at);
	return signs;
}

// a list of all the signs. returns: true if one was picked
bool RoadTool::signCombo(char const *Label, std::string &Code)
{
	if (false == signChoice.searched)
	{
		signChoice.codes = signs_on_disk();
		signChoice.searched = true;
	}
	auto picked{false};
	ImGui::SetNextItemWidth(260.0f);
	if (false == ImGui::BeginCombo(Label, sign_label(Code).c_str(), ImGuiComboFlags_HeightLarge))
		return false;
	std::array<char const *, static_cast<std::size_t>(road_sign::family::count)> const families{STR_C("Warning signs (A)"), STR_C("Prohibitions (B)"), STR_C("Mandatory signs (C)"),
	                                                                                      STR_C("Information signs (D)"), STR_C("At level crossings (G)")};
	auto family{road_sign::family::count};
	for (auto const &code : signChoice.codes)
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
std::vector<RoadTool::PlacedSign> const &RoadTool::signsListed()
{
	auto &list{signList};
	// a model can be gone in the meantime, with a tile of the scenery as well, which doesn't tell the editor
	std::unordered_set<TAnimModel const *> missing;
	for (auto const &sign : list.signs)
		missing.emplace(sign.model);
	if (false == missing.empty())
	{
		for (auto const *model : simulation::Instances.sequence())
			missing.erase(model);
	}
	if (auto const now{ImGui::GetTime()}; list.road != toolState.selected || now > list.until || false == missing.empty())
		list = {toolState.selected, now + 1.0, signsBeside()};
	return list.signs;
}

void RoadTool::renderSigns()
{
	auto const &tool{toolState};
	if (tool.selected == nullptr || false == ImGui::CollapsingHeader(STR_C("Road signs##roadsigns")))
		return;
	signCombo(STR_C("Sign##newroadsign"), signChoice.code);
	if (signChoice.codes.empty())
		ImGui::TextWrapped("%s", STR_C("There are no road signs in textures/znaki and models/znaki"));
	auto const length{static_cast<float>(tool.selected->definition().length())};
	signChoice.at = std::min(signChoice.at, length);
	number_field(STR_C("At [m]##newroadsign"), signChoice.at, 5.0f, "%.1f", ImGuiInputTextFlags_None);
	signChoice.at = std::clamp(signChoice.at, 0.f, length);
	item_tooltip("Distance from the start of the axis of the piece");
	if (ImGui::Button(STR_C("Add on the left##roadsign")))
	{
		signAdd(signChoice.code, true, signChoice.at);
		signList.until = 0.0;
	}
	ImGui::SameLine();
	if (ImGui::Button(STR_C("Add on the right##roadsign")))
	{
		signAdd(signChoice.code, false, signChoice.at);
		signList.until = 0.0;
	}
	item_tooltip("The sign stands past the sidewalk, the shoulder and the barrier, facing the traffic of its side.\nIt's an ordinary model of the scenery, so it can be moved and turned by hand as well.\nThe signs are for show: the traffic goes by the speed limit and the junctions set in the roads");
	auto const signs{signsListed()};
	for (std::size_t index = 0; index < signs.size(); ++index)
	{
		ImGui::PushID(static_cast<int>(index));
		auto const changed{renderSign(signs[index])};
		ImGui::PopID();
		// the models can be gone after a change, so the list isn't gone through any further
		if (changed)
		{
			signList.until = 0.0;
			break;
		}
	}
}

// returns: true if the sign was changed
bool RoadTool::renderSign(PlacedSign const &Sign)
{
	if (auto const title{format(Sign.onleft ? STR_C("%s, on the left at %.0f m") : STR_C("%s, on the right at %.0f m"), sign_label(Sign.code).c_str(), Sign.at)};
	    false == ImGui::TreeNodeEx((title + "###" + Sign.model->name()).c_str(), ImGuiTreeNodeFlags_SpanAvailWidth))
		return false;
	auto changed{false};
	auto code{Sign.code};
	auto at{Sign.at};
	if (signCombo(STR_C("Sign##roadsign"), code))
	{
		signReplace(Sign, code);
		changed = true;
	}
	else if (number_field(STR_C("At [m]##roadsign"), at, 1.0f, "%.1f"))
	{
		signMove(Sign, Sign.onleft, at);
		changed = true;
	}
	else if (ImGui::Button(STR_C("To the other side##roadsign")))
	{
		signMove(Sign, false == Sign.onleft, Sign.at);
		changed = true;
	}
	ImGui::SameLine();
	if (false == changed && ImGui::Button(STR_C("Turn round##roadsign")))
	{
		signTurn(Sign);
		changed = true;
	}
	ImGui::SameLine();
	if (false == changed && ImGui::Button(STR_C("Remove the sign##roadsign")))
	{
		if (signChangeable(Sign))
			services.delete_model(Sign.model, false);
		changed = true;
	}
	ImGui::TreePop();
	return changed;
}

bool RoadTool::signChangeable(PlacedSign const &Sign)
{
	std::string reason;
	if (scene::Layers.editable(Sign.model, &reason))
		return true;
	toolState.status = cannot_change(Sign.model->name(), reason);
	return false;
}

// tells why a sign can't stand at a place, empty if it can
std::string RoadTool::signIssue(double const Station, glm::dvec3 const &Position) const
{
	if (auto const &state{toolState.selected->definition()}; road_bridge::overlaps(state.bridges, state.length(), Station - 0.5, Station + 0.5))
		return STR_C("A sign can't stand on a bridge");
	if (auto const *road{editor_road::occupying(Position, *toolState.selected)}; road != nullptr)
		return format(STR_C("The sign would stand on the road \"%s\""), road->name().c_str());
	return {};
}

// makes a model of a sign. returns: nullptr if there's none for it
TAnimModel *RoadTool::signCreate(std::string const &Code, glm::dvec3 const &Position, glm::vec3 const &Angles, TAnimModel const *Like)
{
	auto const file{road_sign::model_of(Code)};
	static int counter{0};
	std::string name;
	do
	{
		name = std::format("{}{}", sign_prefix, ++counter);
	} while (simulation::Instances.find(name) != nullptr);
	TAnimModel *model{nullptr};
	if (false == file.empty() && false == TModelsManager::find_on_disk(file).empty())
	{
		auto const layer{Like != nullptr ? Like->layer() : scene::layer_handle{null_handle}};
		model = simulation::State.create_model("node 1000 0 none model 0 0 0 0 " + file + ".t3d znaki/" + Code + " endmodel", name, Position, layer);
	}
	if (model == nullptr)
	{
		toolState.status = format(STR_C("There's no model for the sign %s"), Code.c_str());
		return nullptr;
	}
	model->Angles(Angles);
	if (Like != nullptr)
		scene::basic_editor::scale(model, Like->Scale());
	model->mark_dirty();
	services.model_added(*model);
	return model;
}

void RoadTool::signAdd(std::string const &Code, bool const Onleft, double const Station)
{
	auto const place{signPlace(*toolState.selected, Onleft, Station)};
	if (auto const issue{signIssue(Station, place.position)}; false == issue.empty())
	{
		toolState.status = issue;
		return;
	}
	if (signCreate(Code, place.position, glm::vec3{0.f, static_cast<float>(std::remainder(place.angle, 360.0)), 0.f}) != nullptr)
		toolState.status = STR_C("Sign added, Ctrl+Z takes it back");
}

// another sign in the same place, the way that one was put by hand if it was
void RoadTool::signReplace(PlacedSign const &Sign, std::string const &Code)
{
	if (false == signChangeable(Sign))
		return;
	auto const before{services.history_room(2)};
	if (signCreate(Code, Sign.model->location(), Sign.model->Angles(), Sign.model) == nullptr)
		return;
	services.delete_model(Sign.model, false);
	services.history_join_since(before);
	toolState.status = STR_C("Sign changed, Ctrl+Z takes it back");
}

void RoadTool::signMove(PlacedSign const &Sign, bool const Onleft, double const Station)
{
	if (false == signChangeable(Sign))
		return;
	auto const station{std::clamp(Station, 0.0, toolState.selected->definition().length())};
	// what it was moved and turned by from its place by hand goes along with it
	auto const from{signPlace(*toolState.selected, Sign.onleft, Sign.at)};
	auto const to{signPlace(*toolState.selected, Onleft, station)};
	auto const shift{Sign.model->location() - from.position};
	auto const position{to.position + to.outwards * glm::dot(shift, from.outwards) + to.onwards * glm::dot(shift, from.onwards) + glm::dvec3{0.0, shift.y, 0.0}};
	if (auto const issue{signIssue(station, position)}; false == issue.empty())
	{
		toolState.status = issue;
		return;
	}
	services.model_changes(*Sign.model);
	scene::basic_editor::place(Sign.model, position);
	auto angles{Sign.model->Angles()};
	angles.y = static_cast<float>(std::remainder(angles.y + to.angle - from.angle, 360.0));
	Sign.model->Angles(angles);
	Sign.model->mark_dirty();
	toolState.status = STR_C("Sign changed, Ctrl+Z takes it back");
}

void RoadTool::signTurn(PlacedSign const &Sign)
{
	if (false == signChangeable(Sign))
		return;
	services.model_changes(*Sign.model);
	auto angles{Sign.model->Angles()};
	angles.y = static_cast<float>(std::remainder(angles.y + 180.0, 360.0));
	Sign.model->Angles(angles);
	Sign.model->mark_dirty();
	toolState.status = STR_C("Sign changed, Ctrl+Z takes it back");
}
