/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the card of the selected element, opened by a click of the right mouse button in the view (View > Interface > Context card on right click):
// its most used properties to the left, its commands in named groups to the right

#include "stdafx.h"
#include "application/editormode.h"
#include "application/editormodeshared.h"
#include "application/editoruilayer.h"
#include "application/editorprojection.h"
#include "application/editorcommandmenu.h"
#include "editor/editorContextClick.hpp"
#include "editor/editorFormat.hpp"
#include "editor/editorSettings.hpp"

#include "model/AnimModel.h"
#include "model/Model3d.h"
#include "rendering/renderer.h"
#include "scene/scenenode.h"
#include "utilities/Globals.h"
#include "utilities/translation.h"
#include "imgui/imgui.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <string>
#include <string_view>
#include <vector>

namespace
{

char const *const cardPopup{"##contextcard"};

// one node, or the nodes of one group, which the editor moves and deletes as one
bool oneElement(std::vector<scene::basic_node *> const &Nodes)
{
	if (Nodes.size() <= 1)
		return Nodes.size() == 1;
	auto const group{Nodes.front()->group()};
	// NOTE: the groups up to the first one stand for no group, see scene::basic_editor
	return group > 1 && std::ranges::all_of(Nodes, [group](scene::basic_node const *Node) { return Node->group() == group; });
}

// the title of the card of a node: the file of a model, the name of anything else
std::string cardTitle(scene::basic_node const &Node)
{
	auto const *const model{dynamic_cast<TAnimModel const *>(&Node)};
	if (model == nullptr || model->pModel == nullptr)
		return name_of(Node);
	auto file{model->pModel->NameGet()};
	if (file.starts_with(paths::models))
		file.erase(0, std::string_view{paths::models}.size());
	return format(STR_C("Model: %s"), file.c_str());
}

// the size of a card that isn't laid out yet: about that of the card of a model
ImVec2 cardSizeGuess()
{
	auto const font{ImGui::GetFontSize()};
	return {font * 45.0f, font * 20.0f};
}

// where the card goes: beside what the node takes of the screen, so that the card doesn't cover it; to its right, or to its left
// where the right has no room; by the cursor where neither has, or with no node to go by
ImVec2 cardPlace(scene::basic_node const *const Node, glm::vec2 const &Mouse, ImVec2 const &size)
{
	auto const low{editor_ui::view_min()};
	auto const high{editor_ui::view_max()};
	auto const gap{ImGui::GetFontSize()};
	ImVec2 place{Mouse.x + gap, Mouse.y - size.y * 0.5f};
	if (place.x + size.x > high.x)
		place.x = Mouse.x - gap - size.x;
	screen_projection const projection;
	if (ImVec2 centre; Node != nullptr && projection.project(Node->location(), centre))
	{
		// the bounding sphere of the node as the camera sees it: its radius to the right of its centre, on the screen
		auto const view{GfxRenderer->Camera_View_Matrix()};
		glm::dvec3 const right{view[0][0], view[1][0], view[2][0]};
		ImVec2 edge;
		auto const reach{projection.project(Node->location() + right * static_cast<double>(Node->radius()), edge) ? std::abs(edge.x - centre.x) : 0.0f};
		if (centre.x + reach + gap + size.x <= high.x && centre.x + reach + gap >= low.x)
			place = {centre.x + reach + gap, centre.y - size.y * 0.5f};
		else if (centre.x - reach - gap - size.x >= low.x && centre.x - reach - gap <= high.x)
			place = {centre.x - reach - gap - size.x, centre.y - size.y * 0.5f};
	}
	place.x = std::clamp(place.x, low.x, std::max(low.x, high.x - size.x));
	place.y = std::clamp(place.y, low.y, std::max(low.y, high.y - size.y));
	return place;
}

// the name of a group of commands of the card, over its commands
void cardGroup(char const *const Name, bool const First)
{
	if (false == First)
		ImGui::Separator();
	ImGui::TextDisabled("%s", Name);
}

} // namespace

void editor_mode::contextCardPress()
{
	auto &card{contextCard};
	auto const &io{ImGui::GetIO()};
	card.armed = true;
	card.pressed = std::chrono::steady_clock::now();
	card.angle = Camera.Angle;
	card.position = Camera.Pos;
	card.mouse = {io.MousePos.x, io.MousePos.y};
}

void editor_mode::contextCardRelease()
{
	auto &card{contextCard};
	if (false == card.armed)
		return;
	card.armed = false;
	card.pending = editor_context::IsClick({std::chrono::steady_clock::now() - card.pressed, glm::length(Camera.Angle - card.angle), glm::length(Camera.Pos - card.position)});
}

bool editor_mode::contextCardDrawing() const
{
	return m_brush_stroke || false == m_brush_line.empty() || false == m_fill_points.empty() || m_bend.picking;
}

void editor_mode::openContextCard()
{
	auto &card{contextCard};
	// a tool in the middle of its work keeps the click from the card: Enter and Esc end what it draws
	if (contextCardDrawing())
		return;
	auto const include{m_node == nullptr && m_instance != 0};
	if (false == include && false == oneElement(selected_nodes()))
	{
		ui()->set_status(STR("Select one element with LMB first: the right mouse button opens the card of the one selected element"));
		return;
	}
	card.node = m_node;
	card.instance = include ? m_instance : 0;
	ImGui::OpenPopup(cardPopup);
}

void editor_mode::renderContextCardCommands()
{
	using enum editor_commands::command;
	if (contextCard.node == nullptr)
	{
		cardGroup(STR_C("This template"), true);
		command_menu_item(fly_to);
		command_menu_item(delete_selection);
		return;
	}
	if (dynamic_cast<TAnimModel *>(contextCard.node) != nullptr)
	{
		cardGroup(STR_C("This model"), true);
		command_menu_item(drop_to_ground);
		command_menu_item(area_models);
		command_menu_item(fly_to);
		cardGroup(STR_C("Selection"), false);
		command_menu_item(copy);
		command_menu_item(contextCard.node->group() > 1 ? ungroup_selection : group_selection);
		command_menu_item(delete_selection);
		return;
	}
	cardGroup(STR_C("Selection"), true);
	command_menu_item(fly_to);
	command_menu_item(delete_selection);
}

void editor_mode::renderContextCard()
{
	auto &card{contextCard};
	if (card.pending)
	{
		card.pending = false;
		openContextCard();
	}
	// the card is of what was selected as it opened. with another selection, or none, its node may be deleted already (Del, an
	// undo of its insertion), so nothing below reads the node unless it is still the selected one
	auto const same{m_node == card.node && (card.node != nullptr || m_instance == card.instance)};
	// placed by the size it had a frame ago; the first frame of a popup isn't drawn, so the guess of that frame doesn't show
	if (ImGui::IsPopupOpen(cardPopup))
		ImGui::SetNextWindowPos(cardPlace(same ? card.node : nullptr, card.mouse, card.shown ? ImVec2{card.high.x - card.low.x, card.high.y - card.low.y} : cardSizeGuess()));
	card.shown = false;
	if (false == ImGui::BeginPopup(cardPopup))
		return;
	if (false == same || (ImGui::IsKeyPressed(ImGuiKey_Escape) && false == ImGui::IsAnyItemActive()))
	{
		card.node = nullptr;
		card.instance = 0;
		ImGui::CloseCurrentPopup();
		ImGui::EndPopup();
		return;
	}
	card.shown = true;
	auto const font{ImGui::GetFontSize()};
	if (card.node != nullptr)
	{
		ImGui::TextUnformatted(cardTitle(*card.node).c_str());
		if (auto const count{selection_with_groups().size()}; count > 1)
			ImGui::TextDisabled(STR_P("a group of %d model", "a group of %d models", static_cast<long long>(count)), static_cast<int>(count));
		ImGui::Separator();
	}
	if (ImGui::BeginTable("##cardcolumns", 2, ImGuiTableFlags_BordersInnerV | ImGuiTableFlags_SizingFixedFit))
	{
		ImGui::TableSetupColumn("##fields", ImGuiTableColumnFlags_WidthFixed, font * 24.0f);
		ImGui::TableSetupColumn("##commands", ImGuiTableColumnFlags_WidthFixed, font * 20.0f);
		ImGui::TableNextColumn();
		ImGui::TextDisabled("%s", STR_C("Properties"));
		ImGui::PushItemWidth(font * 15.0f);
		if (false == ui()->RenderCardFields())
			ImGui::TextDisabled("%s", STR_C("The properties of this element are in the inspector"));
		ImGui::PopItemWidth();
		ImGui::TableNextColumn();
		renderContextCardCommands();
		ImGui::EndTable();
	}
	ImGui::Separator();
	// not an entry of a menu: its long name would push the keys of the commands above out of their column
	if (ImGui::Selectable(STR_C("All properties in the inspector")) && false == command_on(editor_commands::command::inspector))
		run_command(editor_commands::command::inspector);
	item_tooltip("Opens the inspector, which has all the properties of the selected element; the card has the most used ones");
	auto const place{ImGui::GetWindowPos()};
	auto const size{ImGui::GetWindowSize()};
	card.low = {place.x, place.y};
	card.high = {place.x + size.x, place.y + size.y};
	ImGui::EndPopup();
}
