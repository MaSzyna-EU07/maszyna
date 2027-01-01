/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "application/editoruilayer.h"
#include "application/application.h"
#include "application/editorcommandmenu.h"
#include "application/editormodeshared.h"

#include "utilities/globalsession.h"
#include "utilities/utilities.h"
#include "scene/scenenode.h"
#include "scene/scenelayers.h"
#include "scene/scene.h"
#include "rendering/renderer.h"
#include "utilities/translation.h"
#include "imgui/imgui_internal.h"
#include "editor/editorSettings.hpp"
#include "editor/editorIcons.hpp"
#include "editor/editorFormat.hpp"
#include "application/uidescription.h"

#include <algorithm>
#include <array>
#include <cfloat>
#include <cstdio>
#include <format>
#include <limits>
#include <string>
#include <string_view>

glm::vec2 editor_ui::m_viewmin{0.0f};
glm::vec2 editor_ui::m_viewmax{0.0f};
glm::vec2 editor_ui::m_viewclipmin{0.0f};
glm::vec2 editor_ui::m_viewclipmax{0.0f};

editor_ui::editor_ui()
{

	clear_panels();
	// bind the panels with ui object. maybe not the best place for this but, eh

	add_external_panel(&m_nodebankpanel);
	add_external_panel(&m_layerspanel);
	add_external_panel(&m_includespanel);
	add_external_panel(&m_memcellspanel);
	// the log (F9), which clear_panels() took away with the panels of the driving mode
	// the log of the editor is opened with F9, not there from the start
	m_logpanel.is_open = false;
	add_external_panel(&m_logpanel);

	// the menu is a part of the layout of the editor, not a pop-up as in the driver mode
	m_menu_always = true;
	// the window menu of the docks can unpin them
	GImGui->DockNodeWindowMenuHandler = &editor_ui::autohide_menu;
}

void editor_ui::render_dockspace()
{
	// windows of the editor are docked around the 3d view, which is left free in the middle
	auto const *viewport{ImGui::GetMainViewport()};
	auto const dockspace{ImGui::GetID("###editordockspace")};
	m_dockspace = dockspace;
	if (islands())
	{
		render_islands_dockspace(dockspace);
		return;
	}
	if (m_layoutreset || ImGui::DockBuilderGetNode(dockspace) == nullptr)
	{
		m_layoutreset = false;
		// the windows go to their default docks, none is left unpinned
		m_autohide.clear();
		m_autohideshown = 0;
		ImGui::MarkIniSettingsDirty();
		build_default_layout(dockspace);
	}
	autohide_begin();
	ImGui::DockSpaceOverViewport(dockspace, viewport, ImGuiDockNodeFlags_PassthruCentralNode);
	if (auto const *central{ImGui::DockBuilderGetCentralNode(dockspace)}; central != nullptr)
	{
		m_viewmin = {central->Pos.x, central->Pos.y};
		m_viewmax = {central->Pos.x + central->Size.x, central->Pos.y + central->Size.y};
	}
	else
	{
		m_viewmin = {viewport->WorkPos.x, viewport->WorkPos.y};
		m_viewmax = {viewport->WorkPos.x + viewport->WorkSize.x, viewport->WorkPos.y + viewport->WorkSize.y};
	}
	// the docks hide what is around the view, so it is seen where the overlays are placed
	m_viewclipmin = m_viewmin;
	m_viewclipmax = m_viewmax;
	autohide_place();
}

void editor_ui::build_default_layout(unsigned int const Dockspace) const
{
	auto const *viewport{ImGui::GetMainViewport()};
	ImGui::DockBuilderRemoveNode(Dockspace);
	ImGui::DockBuilderAddNode(Dockspace, static_cast<ImGuiDockNodeFlags>(ImGuiDockNodeFlags_DockSpace) | ImGuiDockNodeFlags_PassthruCentralNode);
	ImGui::DockBuilderSetNodePos(Dockspace, viewport->WorkPos);
	ImGui::DockBuilderSetNodeSize(Dockspace, viewport->WorkSize);
	// widths in pixels the windows need, as parts of the room there is
	auto const width{std::max(viewport->WorkSize.x, 1.0f)};
	auto const height{std::max(viewport->WorkSize.y, 1.0f)};
	auto const left_width{std::min(400.0f * Global.ui_scale, width * 0.3f)};
	auto const right_width{std::min(460.0f * Global.ui_scale, width * 0.3f)};
	auto const bottom_height{std::min(280.0f * Global.ui_scale, height * 0.35f)};
	ImGuiID center{Dockspace};
	auto const right{ImGui::DockBuilderSplitNode(center, ImGuiDir_Right, right_width / width, nullptr, &center)};
	auto const left{ImGui::DockBuilderSplitNode(center, ImGuiDir_Left, left_width / (width - right_width), nullptr, &center)};
	auto const bottom{ImGui::DockBuilderSplitNode(center, ImGuiDir_Down, bottom_height / height, nullptr, &center)};
	// left: settings of the tool in use above, the scenery below
	ImGuiID lefttop{left};
	auto const leftbottom{ImGui::DockBuilderSplitNode(lefttop, ImGuiDir_Down, 0.5f, nullptr, &lefttop)};
	// windows are found by the stable part of their names, after ###
	ImGui::DockBuilderDockWindow("###tooloptions", lefttop);
	for (auto const *window : {"###scenetree", "###Layers", "###scenehierarchy"})
		ImGui::DockBuilderDockWindow(window, leftbottom);
	for (auto const *window : {"###inspector", "###editorsettings", "###Include database", "###orthophoto", "###environment"})
		ImGui::DockBuilderDockWindow(window, right);
	// bottom: the node bank, and the model sets by its side, the models are dragged from the one to the other
	ImGuiID bottomleft{bottom};
	auto const bottomright{ImGui::DockBuilderSplitNode(bottomleft, ImGuiDir_Right, 0.45f, nullptr, &bottomleft)};
	for (auto const *window : {"###Node bank", "###profilestrip", "###trackanalysis", "###structuregauge", "###editorhistory"})
		ImGui::DockBuilderDockWindow(window, bottomleft);
	ImGui::DockBuilderDockWindow("###modelsets", bottomright);
	ImGui::DockBuilderFinish(Dockspace);
}

namespace
{
// whether the window floats over the view by itself and is to be kept on the screen: drawn in the last frame, not docked, not a part
// of another window, nor a tooltip or a menu, which ImGui puts on the screen itself
bool floats_free(ImGuiWindow const &Window)
{
	constexpr ImGuiWindowFlags placed_elsewhere{ImGuiWindowFlags_ChildWindow | ImGuiWindowFlags_Tooltip | ImGuiWindowFlags_ChildMenu};
	return Window.WasActive && false == Window.Hidden && false == Window.DockIsActive && (Window.Flags & placed_elsewhere) == 0;
}

// every window and popup of the editor floating over the view stays whole on the screen: no larger than the
// screen, and moved back in where it went past an edge (one which sizes itself to what's in it is only moved)
void keep_windows_on_screen()
{
	auto const *viewport{ImGui::GetMainViewport()};
	// the whole screen: the bar of the main menu and the host of the docks are windows too, lying at its top
	auto const low{viewport->Pos};
	auto const room{viewport->Size};
	for (auto *window : ImGui::GetCurrentContext()->Windows)
	{
		if (window == nullptr || false == floats_free(*window))
			continue;
		auto size{window->Size};
		if ((window->Flags & ImGuiWindowFlags_AlwaysAutoResize) == 0 && (size.x > room.x || size.y > room.y))
		{
			size = ImVec2(std::min(size.x, room.x), std::min(size.y, room.y));
			ImGui::SetWindowSize(window, size, ImGuiCond_Always);
		}
		ImVec2 const position{std::clamp(window->Pos.x, low.x, std::max(low.x, low.x + room.x - size.x)),
		                      std::clamp(window->Pos.y, low.y, std::max(low.y, low.y + room.y - size.y))};
		if (position.x != window->Pos.x || position.y != window->Pos.y)
			ImGui::SetWindowPos(window, position, ImGuiCond_Always);
	}
}

// the islands are laid out at the scale the tools of the editor are drawn at
float island_scale()
{
	return std::max(1.0f, Global.ui_scale);
}

ImVec2 to_imvec(glm::vec2 const Point)
{
	return {Point.x, Point.y};
}

// the part of the main window the islands are laid out in, under the menu
ImVec2 work_min()
{
	return ImGui::GetMainViewport()->WorkPos;
}
ImVec2 work_max()
{
	auto const *viewport{ImGui::GetMainViewport()};
	return {viewport->WorkPos.x + viewport->WorkSize.x, viewport->WorkPos.y + viewport->WorkSize.y};
}

// the dockspace of the editor no longer holds a layout worth putting back: it was left without docks
bool docks_empty(unsigned int const Dockspace)
{
	auto const *node{ImGui::DockBuilderGetNode(Dockspace)};
	return node == nullptr || node->IsLeafNode();
}
} // namespace

bool editor_ui::islands()
{
	return layout_of(palette_set()) == layout_mode::islands;
}

editor_islands::rect const &editor_ui::island_rect(island const Which)
{
	switch (Which)
	{
	case island::capsule:
		return m_islandlayout.capsule;
	case island::rail:
		return m_islandlayout.rail;
	case island::tool:
		return m_islandlayout.tool;
	case island::inspector:
		return m_islandlayout.inspector;
	case island::drawer:
		return m_islandlayout.drawer;
	case island::bank:
		return m_islandlayout.bank;
	case island::sets:
		return m_islandlayout.sets;
	}
	return m_islandlayout.view;
}

bool editor_ui::place_island(island const Which)
{
	if (false == islands())
		return false;
	auto const &rect{island_rect(Which)};
	ImGui::SetNextWindowViewport(ImGui::GetMainViewport()->ID);
	ImGui::SetNextWindowDockID(0, ImGuiCond_Always);
	ImGui::SetNextWindowPos(to_imvec(rect.min), ImGuiCond_Always);
	// the capsule and the rail are as large as their content. an island with no room left (a very small window) is a pixel
	// large: ImGui takes a size of 0 for "as large as the content", which would lay the island over the others
	if (Which != island::capsule && Which != island::rail)
		ImGui::SetNextWindowSize(ImVec2(std::max(rect.size().x, 1.0f), std::max(rect.size().y, 1.0f)), ImGuiCond_Always);
	return true;
}

int editor_ui::island_flags()
{
	return ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoDocking | ImGuiWindowFlags_NoCollapse | ImGuiWindowFlags_NoSavedSettings;
}

namespace
{
// whether the strip from Min to Max reaches into the island; a closed one has no room of its own
bool reaches_into(ImVec2 const Min, ImVec2 const Max, editor_islands::rect const &Island)
{
	if (Island.max.x <= Island.min.x || Island.max.y <= Island.min.y)
		return false;
	return Min.x < Island.max.x && Max.x > Island.min.x && Min.y < Island.max.y && Max.y > Island.min.y;
}

// the position of something Size long kept between Low and High; at Low when it is longer than the room
float clamp_into(float const Position, float const Size, float const Low, float const High)
{
	return std::clamp(Position, Low, std::max(Low, High - Size));
}
} // namespace

void editor_ui::keep_title_reachable(char const *Name)
{
	auto const *window{ImGui::FindWindowByName(Name)};
	if (window == nullptr || window->DockIsActive || GImGui->MovingWindow == window)
		return;
	auto const display{glm::vec2{ImGui::GetIO().DisplaySize.x, ImGui::GetIO().DisplaySize.y}};
	auto &seen{m_reachabledisplay[window->ID]};
	auto const resized{seen.x > 0.0f && seen != display};
	seen = display;
	auto const size{window->Size};
	auto const title{window->TitleBarHeight};
	// the free part of the 3d view: between the islands, or between the docked windows
	auto const free_min{islands() ? m_islandlayout.view.min : m_viewmin};
	auto const free_max{islands() ? m_islandlayout.view.max : m_viewmax};
	ImVec2 position{window->Pos};
	if (resized)
		position = ImVec2((free_min.x + free_max.x - size.x) * 0.5f, (free_min.y + free_max.y - size.y) * 0.5f);
	// the title bar under the main menu, the window on the screen as far as it fits
	auto const low{work_min()};
	auto const high{work_max()};
	position.x = clamp_into(position.x, size.x, low.x, high.x);
	position.y = clamp_into(position.y, size.y, low.y, high.y);
	// a title bar under an island can be neither grabbed nor closed: it goes into the free view
	if (islands())
	{
		ImVec2 const bar_min{position};
		ImVec2 const bar_max{position.x + size.x, position.y + title};
		using enum island;
		if (std::ranges::any_of(std::array{capsule, rail, tool, inspector, drawer, bank, sets}, [&](island const Which) { return reaches_into(bar_min, bar_max, island_rect(Which)); }))
		{
			position.x = clamp_into(position.x, size.x, free_min.x, free_max.x);
			position.y = clamp_into(position.y, title, free_min.y, free_max.y);
		}
	}
	// the window no higher than the room under its title bar: a taller one keep_windows_on_screen() would lift back at the end
	// of the frame, its title bar under the islands again, and the two would move it to and fro in every frame. the constraints
	// the window was given before are kept within it
	auto const &next{GImGui->NextWindowData};
	ImVec2 smallest{0.0f, 0.0f};
	ImVec2 largest{FLT_MAX, FLT_MAX};
	if ((next.HasFlags & ImGuiNextWindowDataFlags_HasSizeConstraint) != 0)
	{
		smallest = next.SizeConstraintRect.Min;
		largest = next.SizeConstraintRect.Max;
	}
	largest.y = std::min(largest.y, std::max(title * 2.0f, high.y - position.y));
	smallest.y = std::min(smallest.y, largest.y);
	ImGui::SetNextWindowSizeConstraints(smallest, largest);
	if (position.x == window->Pos.x && position.y == window->Pos.y)
		return;
	ImGui::SetNextWindowPos(position, ImGuiCond_Always);
	// moved, it comes over the islands, so what was under them is seen
	ImGui::SetNextWindowFocus();
}

namespace
{
// whether the window is to be placed by place_new_windows(): shown now for the first time, with no place from imgui.ini or from a
// condition its code gave, and one the user moves, not a popup which ImGui puts where it was opened
bool waits_for_place(ImGuiWindow const &Window)
{
	constexpr ImGuiWindowFlags placed_elsewhere{ImGuiWindowFlags_NoMove | ImGuiWindowFlags_Popup | ImGuiWindowFlags_Modal};
	return floats_free(Window) && (Window.SetWindowPosAllowFlags & ImGuiCond_FirstUseEver) != 0 && (Window.Flags & placed_elsewhere) == 0;
}

// a floating window the user put somewhere, which a new one would rather not cover
bool worth_keeping_clear(ImGuiWindow const &Window, ImGuiWindow const &Placed)
{
	return &Window != &Placed && floats_free(Window) && (Window.Flags & (ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoBackground)) == 0 && Window.RootWindow == &Window;
}

// area of the rectangle of the window covered by the rectangle Min to Max
float covered(ImGuiWindow const &Window, ImVec2 const Min, ImVec2 const Max)
{
	auto const width{std::min(Max.x, Window.Pos.x + Window.Size.x) - std::max(Min.x, Window.Pos.x)};
	auto const height{std::min(Max.y, Window.Pos.y + Window.Size.y) - std::max(Min.y, Window.Pos.y)};
	return width > 0.0f && height > 0.0f ? width * height : 0.0f;
}

// area of the other floating windows a window placed from Min to Max would cover
float cover_of(ImGuiWindow const &Placed, ImVec2 const Min, ImVec2 const Max)
{
	auto cover{0.0f};
	for (auto const *other : ImGui::GetCurrentContext()->Windows)
	{
		if (other != nullptr && worth_keeping_clear(*other, Placed))
			cover += covered(*other, Min, Max);
	}
	return cover;
}

// the place in the free part of the view, from Low to High, where a window of Size covers the least of the other floating windows;
// of the places which cover as little, the one nearest the middle
ImVec2 free_place(ImGuiWindow const &Placed, ImVec2 const Size, ImVec2 const Low, ImVec2 const High)
{
	ImVec2 const middle{(Low.x + High.x - Size.x) * 0.5f, (Low.y + High.y - Size.y) * 0.5f};
	ImVec2 const span{std::max(0.0f, High.x - Low.x - Size.x), std::max(0.0f, High.y - Low.y - Size.y)};
	constexpr int steps{8};
	auto best{middle};
	auto bestcover{FLT_MAX};
	auto bestdistance{FLT_MAX};
	for (int row = 0; row <= steps; ++row)
	{
		for (int column = 0; column <= steps; ++column)
		{
			ImVec2 const position{Low.x + span.x * static_cast<float>(column) / steps, Low.y + span.y * static_cast<float>(row) / steps};
			auto const cover{cover_of(Placed, position, ImVec2(position.x + Size.x, position.y + Size.y))};
			auto const distance{std::abs(position.x - middle.x) + std::abs(position.y - middle.y)};
			// covers within one square pixel of each other count as the same, so rounding of the float sizes doesn't choose the place
			if (cover + 1.0f < bestcover || (cover <= bestcover + 1.0f && distance < bestdistance))
			{
				best = position;
				bestcover = cover;
				bestdistance = distance;
			}
		}
	}
	return best;
}
} // namespace

void editor_ui::place_new_windows()
{
	auto const free_min{islands() ? m_islandlayout.view.min : m_viewmin};
	auto const free_max{islands() ? m_islandlayout.view.max : m_viewmax};
	if (free_max.x - free_min.x < 1.0f || free_max.y - free_min.y < 1.0f)
		return;
	ImVec2 const freelow{free_min.x, free_min.y};
	ImVec2 const freehigh{free_max.x, free_max.y};
	auto const *viewport{ImGui::GetMainViewport()};
	ImVec2 const worklow{viewport->WorkPos};
	ImVec2 const workhigh{viewport->WorkPos.x + viewport->WorkSize.x, viewport->WorkPos.y + viewport->WorkSize.y};
	for (auto *window : ImGui::GetCurrentContext()->Windows)
	{
		if (window == nullptr || false == waits_for_place(*window))
			continue;
		auto size{window->Size};
		// a window larger than the free view goes over the docks at its own size, in the work area of the screen, as it did before
		auto const fits{size.x <= freehigh.x - freelow.x && size.y <= freehigh.y - freelow.y};
		auto const low{fits ? freelow : worklow};
		auto const high{fits ? freehigh : workhigh};
		// made smaller only when it doesn't fit even the screen
		if ((window->Flags & ImGuiWindowFlags_AlwaysAutoResize) == 0 && high.x - low.x >= 1.0f && high.y - low.y >= 1.0f && (size.x > high.x - low.x || size.y > high.y - low.y))
		{
			size = ImVec2(std::min(size.x, high.x - low.x), std::min(size.y, high.y - low.y));
			ImGui::SetWindowSize(window, size, ImGuiCond_Always);
		}
		// placed with the condition of the first use, which is then spent: the window stays wherever it's moved later
		ImGui::SetWindowPos(window, free_place(*window, size, low, high), ImGuiCond_FirstUseEver);
	}
}

void editor_ui::island_shadow()
{
	// behind every window: the islands lift off the 3d view
	ui_style::DrawShadow(*ImGui::GetBackgroundDrawList(ImGui::GetWindowViewport()), ImGui::GetWindowPos(), ImGui::GetWindowSize(), ImGui::GetStyle().WindowRounding, island_scale(), ui_layer::palette_set() == ui_style::dark);
}

void editor_ui::before_frame()
{
	auto const now{islands()};
	if (now == m_islandsbefore)
		return;
	m_islandsbefore = now;
	if (now)
	{
		// the islands come: the layout of the docks is kept to be put back when they go. not before imgui.ini is read, which
		// brings the one kept in an earlier session, nor over one kept already, nor when there are no docks to keep
		if (auto const *context{ImGui::GetCurrentContext()}; context != nullptr && context->SettingsLoaded && m_docksnapshot.empty() && (false == docks_empty(m_dockspace) || false == m_autohide.empty()))
			m_docksnapshot = ImGui::SaveIniSettingsToMemory();
		m_islandsteardown = true;
		return;
	}
	// the islands go: the windows go back to the docks they had, or to the default ones if none were kept
	if (m_docksnapshot.empty())
	{
		m_layoutreset = true;
		return;
	}
	// loading the settings clears the kept layout through its handler, so it is loaded from a copy
	std::string const snapshot{std::move(m_docksnapshot)};
	m_docksnapshot.clear();
	ImGui::LoadIniSettingsFromMemory(snapshot.data(), snapshot.size());
	ImGui::MarkIniSettingsDirty();
	m_autohideshown = 0;
	if (docks_empty(m_dockspace) && m_autohide.empty())
		m_layoutreset = true;
}

std::string editor_ui::docks_report()
{
	auto const dock = [](char const *Name) {
		auto const *window{ImGui::FindWindowByName(Name)};
		return window != nullptr ? window->DockId : 0u;
	};
	auto const *node{ImGui::DockBuilderGetNode(m_dockspace)};
	std::string_view dockspace{"none"};
	if (node != nullptr)
		dockspace = node->IsLeafNode() ? "leaf" : "split";
	return std::format("islands {} snapshot {} dockspace {} autohide {} tool 0x{:08X} inspector 0x{:08X} scene 0x{:08X} bank 0x{:08X} view {:.0f} {:.0f} {:.0f} {:.0f}", islands() ? 1 : 0, m_docksnapshot.size(),
	                   dockspace, m_autohide.size(), dock("###tooloptions"), dock("###inspector"), dock("###scenetree"), dock("###Node bank"), m_viewmin.x, m_viewmin.y, m_viewmax.x, m_viewmax.y);
}

void editor_ui::lay_islands() const
{
	editor_islands::input in;
	auto const min{work_min()};
	auto const max{work_max()};
	in.work_min = {min.x, min.y};
	in.work_max = {max.x, max.y};
	in.scale = island_scale();
	in.capsule_width = m_capsulewidth;
	in.capsule_height = m_capsuleheight;
	in.tool_content = m_toolheight;
	in.tray = m_trayshown && false == m_nodebankpanel.suppressed; // the track mode hides the bank, so the tray takes no room there
	in.sets = m_setsshown;
	in.tool_shown = m_tooloptionsopen;
	auto const tracks{mode() == nodebank_panel::TRACK};
	in.inspector_shown = m_inspectoropen && (false == tracks || m_inspectoroffered);
	in.inspector_content = tracks ? m_inspectorheight : 0.0f;
	m_islandlayout = editor_islands::compute(in);
}

void editor_ui::render_islands_dockspace(unsigned int const Dockspace)
{
	if (m_islandsteardown || ImGui::DockBuilderGetNode(Dockspace) == nullptr)
	{
		// the docks are taken apart once, their layout kept by before_frame(): their windows float, those of the islands are placed by place_island()
		m_islandsteardown = false;
		m_autohide.clear();
		m_autohideshown = 0;
		auto const *viewport{ImGui::GetMainViewport()};
		ImGui::DockBuilderRemoveNode(Dockspace);
		ImGui::DockBuilderAddNode(Dockspace, static_cast<ImGuiDockNodeFlags>(ImGuiDockNodeFlags_DockSpace) | ImGuiDockNodeFlags_PassthruCentralNode);
		ImGui::DockBuilderSetNodePos(Dockspace, viewport->WorkPos);
		ImGui::DockBuilderSetNodeSize(Dockspace, viewport->WorkSize);
		ImGui::DockBuilderFinish(Dockspace);
		ImGui::MarkIniSettingsDirty();
	}
	// the other windows can still be docked by hand, the 3d view is the whole window
	ImGui::DockSpaceOverViewport(Dockspace, ImGui::GetMainViewport(), ImGuiDockNodeFlags_PassthruCentralNode);
	auto const current{mode()};
	m_trayshown = m_trayforced || current == nodebank_panel::ADD || current == nodebank_panel::BRUSH || current == nodebank_panel::FILL;
	lay_islands();
	// the overlays of the 3d view go between the islands
	m_viewmin = m_islandlayout.view.min;
	m_viewmax = m_islandlayout.view.max;
	// the 3d view is seen around the islands and between them too, so what's drawn over it goes as far as the window does
	auto const workmin{work_min()};
	auto const workmax{work_max()};
	m_viewclipmin = {workmin.x, workmin.y};
	m_viewclipmax = {workmax.x, workmax.y};
}

void editor_ui::render_capsule() const
{
	if (false == place_island(island::capsule))
		return;
	auto const s{island_scale()};
	ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(5.0f * s, 5.0f * s));
	ImGui::PushStyleVar(ImGuiStyleVar_WindowRounding, 14.0f * s);
	auto const open{ImGui::Begin("##editorcapsule", nullptr, island_flags() | ImGuiWindowFlags_AlwaysAutoResize | ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse | ImGuiWindowFlags_NoFocusOnAppearing)};
	ImGui::PopStyleVar(2);
	if (open)
	{
		island_shadow();
		if (m_capsule)
			m_capsule();
	}
	// the column on the right moves under the capsule when the capsule would reach into it, in the next frame; and what is
	// under the capsule moves down when its tools go into a second row
	m_capsulewidth = ImGui::GetWindowSize().x;
	m_capsuleheight = ImGui::GetWindowSize().y;
	ImGui::End();
}

namespace
{
// the descriptions of the windows shown both from the rail and from the windows menu, the same in both. each text stands in its
// STR_C(), where the translations are gathered from
char const *scene_description()
{
	return STR_C("What the scene holds, by its kind and name, with a search. From here you select an object without looking for it in the view.");
}

char const *layers_description()
{
	return STR_C("The files the scenery is made of (the scenery and its includes) and the base layers of the map. Here you choose which file new objects go to, hide a layer and save.");
}

char const *bank_description()
{
	return STR_C("The bank of what can be placed: models, tracks and scenery templates, in groups with previews. Choose one, then click in the view to put it there.");
}

// the strength of the picture of a button of the rail which isn't chosen
float rail_alpha(bool const Hovered, bool const Usable)
{
	if (false == Usable)
		return 0.3f;
	return Hovered ? 1.0f : 0.7f;
}

// a button of the rail: a square with a picture drawn by Draw, filled when it's chosen, faint and not clicked when it can't be used
bool rail_button(char const *Id, char const *Tooltip, char const *Description, bool const Chosen, void (*Draw)(ImDrawList *, ImVec2, float, ImU32), bool const Usable = true)
{
	auto const s{island_scale()};
	auto const side{38.0f * s};
	auto const position{ImGui::GetCursorScreenPos()};
	auto const clicked{ImGui::InvisibleButton(Id, ImVec2(side, side)) && Usable};
	auto const hovered{ImGui::IsItemHovered()};
	auto *list{ImGui::GetWindowDrawList()};
	ImVec2 const end{position.x + side, position.y + side};
	if (Chosen)
		list->AddRectFilled(position, end, ImGui::GetColorU32(ImGuiCol_Text), 10.0f * s);
	else if (hovered && Usable)
		list->AddRectFilled(position, end, ImGui::GetColorU32(ImGuiCol_FrameBg), 10.0f * s);
	auto const colour{Chosen ? ImGui::GetColorU32(ImGuiCol_WindowBg, 1.0f) : ImGui::GetColorU32(ImGuiCol_Text, rail_alpha(hovered, Usable))};
	Draw(list, ImVec2(position.x + side * 0.5f, position.y + side * 0.5f), s, colour);
	if (hovered)
		ImGui::SetTooltip("%s", Tooltip);
	ui::rest_description(Description, Tooltip, ui_look::font_bold);
	return clicked;
}

void draw_scene(ImDrawList *List, ImVec2 const C, float const S, ImU32 const Colour)
{
	// a tree: a stem with two branches ending in boxes
	auto const w{1.6f * S};
	List->AddLine(ImVec2(C.x - 7.0f * S, C.y - 7.0f * S), ImVec2(C.x - 7.0f * S, C.y + 6.0f * S), Colour, w);
	List->AddLine(ImVec2(C.x - 7.0f * S, C.y - 1.0f * S), ImVec2(C.x - 1.0f * S, C.y - 1.0f * S), Colour, w);
	List->AddLine(ImVec2(C.x - 7.0f * S, C.y + 6.0f * S), ImVec2(C.x - 1.0f * S, C.y + 6.0f * S), Colour, w);
	List->AddRect(ImVec2(C.x, C.y - 3.5f * S), ImVec2(C.x + 7.0f * S, C.y + 1.5f * S), Colour, 1.5f * S, 0, w);
	List->AddRect(ImVec2(C.x, C.y + 3.5f * S), ImVec2(C.x + 7.0f * S, C.y + 8.5f * S), Colour, 1.5f * S, 0, w);
	List->AddLine(ImVec2(C.x - 9.0f * S, C.y - 7.0f * S), ImVec2(C.x - 3.0f * S, C.y - 7.0f * S), Colour, w);
}

void draw_layers(ImDrawList *List, ImVec2 const C, float const S, ImU32 const Colour)
{
	// three sheets lying on each other
	auto const w{1.6f * S};
	for (int sheet = 0; sheet < 3; ++sheet)
	{
		auto const y{C.y - 5.0f * S + static_cast<float>(sheet) * 4.5f * S};
		List->AddQuad(ImVec2(C.x, y - 3.5f * S), ImVec2(C.x + 8.0f * S, y), ImVec2(C.x, y + 3.5f * S), ImVec2(C.x - 8.0f * S, y), Colour, w);
	}
}

void draw_bank(ImDrawList *List, ImVec2 const C, float const S, ImU32 const Colour)
{
	// a grid of four cards
	auto const w{1.6f * S};
	for (int row = 0; row < 2; ++row)
		for (int column = 0; column < 2; ++column)
		{
			ImVec2 const a{C.x - 7.5f * S + static_cast<float>(column) * 8.0f * S, C.y - 7.5f * S + static_cast<float>(row) * 8.0f * S};
			List->AddRect(a, ImVec2(a.x + 6.5f * S, a.y + 6.5f * S), Colour, 1.5f * S, 0, w);
		}
}
} // namespace

void editor_ui::render_rail() const
{
	if (false == place_island(island::rail))
		return;
	auto const s{island_scale()};
	ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(5.0f * s, 5.0f * s));
	ImGui::PushStyleVar(ImGuiStyleVar_ItemSpacing, ImVec2(2.0f * s, 2.0f * s));
	ImGui::PushStyleVar(ImGuiStyleVar_WindowRounding, 14.0f * s);
	auto const open{ImGui::Begin("##editorrail", nullptr, island_flags() | ImGuiWindowFlags_AlwaysAutoResize | ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse | ImGuiWindowFlags_NoFocusOnAppearing)};
	ImGui::PopStyleVar(3);
	if (open)
	{
		island_shadow();
		auto const toggle = [](drawer const Which) { m_drawer = m_drawer == Which ? drawer::none : Which; };
		if (rail_button("##railscene", STR_C("Scene"), scene_description(), m_drawer == drawer::scene, &draw_scene))
			toggle(drawer::scene);
		if (rail_button("##raillayers", STR_C("Layers"), layers_description(), m_drawer == drawer::layers, &draw_layers))
			toggle(drawer::layers);
		// the track tools don't lay the models of the bank, it isn't shown with them
		auto const usable{false == m_nodebankpanel.suppressed};
		if (rail_button("##railbank", usable ? STR_C("Node bank") : STR_C("Node bank: not used by the track tools"), bank_description(), usable && m_trayshown, &draw_bank, usable))
			m_trayforced = false == m_trayshown;
	}
	ImGui::End();
	// Esc puts the drawer away, when nothing is typed into and it didn't close a list or menu in this frame
	if (m_drawer != drawer::none && false == m_escapetaken && ImGui::IsKeyPressed(ImGuiKey_Escape, false) && false == ImGui::GetIO().WantTextInput && false == ImGui::IsPopupOpen("", ImGuiPopupFlags_AnyPopupId | ImGuiPopupFlags_AnyPopupLevel))
		m_drawer = drawer::none;
}

bool editor_ui::drawer_takes_escape()
{
	// the conditions of render_rail() above, as they stand when the key comes: the rail is there only with the islands
	return islands() && m_drawer != drawer::none && false == ImGui::GetIO().WantTextInput;
}

void editor_ui::render_islands_status() const
{
	auto const s{island_scale()};
	ImVec2 const padding{10.0f * s, 4.0f * s};
	// above the strip of the hints of the tool, where it was drawn in this frame or the last one
	auto const bottom{ImGui::GetFrameCount() - m_bottomframe <= 1 ? std::min(m_viewmax.y, m_bottomtaken - padding.y) : m_viewmax.y};
	auto const top{render_islands_caption(padding, bottom)};
	// what the mode has to tell for as long as it lasts, with its button, as a small window over the caption
	if (false == static_cast<bool>(m_statusextra) || false == m_statusextrashown())
		return;
	ImGui::SetNextWindowViewport(ImGui::GetMainViewport()->ID);
	ImGui::SetNextWindowPos(ImVec2(m_viewmin.x, top - padding.y), ImGuiCond_Always, ImVec2(0.0f, 1.0f));
	ImGui::SetNextWindowBgAlpha(0.85f);
	ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, padding);
	ImGui::PushStyleVar(ImGuiStyleVar_WindowMinSize, ImVec2(1.0f, 1.0f));
	auto const flags{ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_AlwaysAutoResize | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoSavedSettings | ImGuiWindowFlags_NoDocking | ImGuiWindowFlags_NoFocusOnAppearing | ImGuiWindowFlags_NoNav};
	if (ImGui::Begin("##islandsstatus", nullptr, flags))
		m_statusextra();
	ImGui::End();
	ImGui::PopStyleVar(2);
}

float editor_ui::render_islands_caption(ImVec2 const &padding, float const bottom) const
{
	// the outcome of the last operation and the selected node, as a caption at the bottom left of the 3d view
	std::string text{m_layerspanel.status};
	if (m_node != nullptr)
	{
		auto const name{m_node->name().empty() ? std::string{STR_C("(no name)")} : m_node->name()};
		if (false == text.empty())
			text += "   ";
		text += std::string{STR_C("Selected:")} + " " + name;
	}
	if (text.empty())
		return bottom;
	auto *list{ImGui::GetBackgroundDrawList(ImGui::GetMainViewport())};
	auto const size{ImGui::CalcTextSize(text.c_str())};
	ImVec2 const position{m_viewmin.x, bottom - size.y - 2.0f * padding.y};
	list->AddRectFilled(position, ImVec2(position.x + size.x + 2.0f * padding.x, position.y + size.y + 2.0f * padding.y), ImGui::GetColorU32(ImGuiCol_WindowBg, 0.85f), 999.0f);
	auto colour{ImGui::GetColorU32(ImGuiCol_Text)};
	if (m_layerspanel.status_error && false == m_layerspanel.status.empty())
		colour = IM_COL32(220, 60, 50, 255);
	else if (m_layerspanel.status_warning && false == m_layerspanel.status.empty())
		colour = IM_COL32(205, 125, 20, 255);
	list->AddText(ImVec2(position.x + padding.x, position.y + padding.y), colour, text.c_str());
	return position.y;
}

// unpinned docks. imgui has no auto-hide of its own: the windows of an unpinned dock are undocked, kept hidden while they aren't shown,
// and the one shown is placed over the edge of the 3d view its dock was at. a window docked again by hand is pinned again
std::vector<editor_ui::autohide_group> editor_ui::m_autohide;
unsigned int editor_ui::m_dockspace{0};

namespace
{

// of the tab of a hidden window
ImGuiCol autohide_tab_color(bool const Shown, bool const Hovered)
{
	if (Shown)
		return ImGuiCol_TabSelected;
	return Hovered ? ImGuiCol_TabHovered : ImGuiCol_Tab;
}

// imgui math operators aren't defined here, imgui.h is included before imgui_internal.h asks for them
ImVec2 vec_add(ImVec2 const A, ImVec2 const B)
{
	return {A.x + B.x, A.y + B.y};
}
ImVec2 vec_sub(ImVec2 const A, ImVec2 const B)
{
	return {A.x - B.x, A.y - B.y};
}
ImVec2 vec_mul(ImVec2 const A, float const B)
{
	return {A.x * B, A.y * B};
}

bool autohide_vertical(int const Edge)
{
	return Edge == ImGuiDir_Left || Edge == ImGuiDir_Right;
}

// leaf nodes of the dockspace which hold windows, the central node aside
void autohide_leaves(ImGuiDockNode *Node, std::vector<ImGuiDockNode *> &Leaves)
{
	if (Node == nullptr)
		return;
	if (Node->IsLeafNode())
	{
		if (false == Node->IsCentralNode() && Node->Windows.Size > 0)
			Leaves.push_back(Node);
		return;
	}
	autohide_leaves(Node->ChildNodes[0], Leaves);
	autohide_leaves(Node->ChildNodes[1], Leaves);
}

// edge of the central node the node lies at
int autohide_edge(ImGuiDockNode const *Node, ImGuiDockNode const *Central)
{
	if (Central == nullptr)
		return ImGuiDir_Left;
	auto const center{vec_add(Node->Pos, vec_mul(Node->Size, 0.5f))};
	if (center.x < Central->Pos.x)
		return ImGuiDir_Left;
	if (center.x > Central->Pos.x + Central->Size.x)
		return ImGuiDir_Right;
	if (center.y > Central->Pos.y + Central->Size.y)
		return ImGuiDir_Down;
	return ImGuiDir_Up;
}

// pin drawn with primitives, there's no icon font; a pinned one stands, an unpinned one lies
void autohide_draw_pin(ImDrawList *List, ImRect const &Rect, bool const Pinned, bool const Hovered)
{
	auto const color{ImGui::GetColorU32(ImGuiCol_Text)};
	if (Hovered)
		List->AddRectFilled(Rect.Min, Rect.Max, ImGui::GetColorU32(ImGuiCol_ButtonHovered), 2.0f);
	auto const center{Rect.GetCenter()};
	auto const s{Rect.GetWidth()};
	// along the pin: from the head to the point, and across it
	ImVec2 const along{Pinned ? ImVec2(0.0f, 1.0f) : ImVec2(-1.0f, 0.0f)};
	ImVec2 const across{along.y, -along.x};
	auto const head{vec_sub(center, vec_mul(along, s * 0.30f))};
	auto const collar{vec_add(center, vec_mul(along, s * 0.05f))};
	auto const point{vec_add(center, vec_mul(along, s * 0.40f))};
	auto const half{vec_mul(across, s * 0.16f)};
	auto const guard{vec_mul(across, s * 0.30f)};
	// the head and the collar the needle comes out of
	List->AddQuadFilled(vec_sub(head, half), vec_add(head, half), vec_add(collar, half), vec_sub(collar, half), color);
	List->AddLine(vec_sub(collar, guard), vec_add(collar, guard), color, 1.5f);
	List->AddLine(collar, point, color, 1.0f);
}

// text turned to read from the top down, for the strips at the sides
void autohide_vertical_text(ImDrawList *List, ImVec2 const Position, ImU32 const Color, char const *Begin, char const *End)
{
	auto const height{ImGui::GetFontSize()};
	auto const first{List->VtxBuffer.Size};
	// the glyphs are laid out across first, from the left edge of the main window: out of the clip rectangle or the screen
	// they'd be left out, as they would at the right edge
	ImVec2 const origin{ImGui::GetMainViewport()->Pos.x, Position.y};
	List->PushClipRectFullScreen();
	List->AddText(origin, Color, Begin, End);
	List->PopClipRect();
	for (auto index = first; index < List->VtxBuffer.Size; ++index)
	{
		auto &position{List->VtxBuffer[index].pos};
		auto const offset{vec_sub(position, origin)};
		position = ImVec2(Position.x + height - offset.y, Position.y + offset.x);
	}
}

// the tab of a hidden window, at the position, which goes on past it. returns: whether the cursor is over it
bool autohide_tab(ImGuiWindow const &Window, bool const Vertical, float const Thickness, bool const Shown, ImVec2 &Position)
{
	auto const &style{ImGui::GetStyle()};
	auto const padding{style.FramePadding.x};
	auto *list{ImGui::GetWindowDrawList()};
	auto const *end{ImGui::FindRenderedTextEnd(Window.Name)};
	auto const text{ImGui::CalcTextSize(Window.Name, end)};
	ImVec2 const size{Vertical ? ImVec2(Thickness, text.x + padding * 2.0f) : ImVec2(text.x + padding * 2.0f, Thickness)};
	ImGui::SetCursorScreenPos(Position);
	ImGui::PushID(static_cast<int>(Window.ID));
	ImGui::InvisibleButton("##tab", size);
	ImGui::PopID();
	auto const over{ImGui::IsItemHovered()};
	auto const color{autohide_tab_color(Shown, over)};
	list->AddRectFilled(Position, vec_add(Position, size), ImGui::GetColorU32(color), style.TabRounding);
	if (Vertical)
		autohide_vertical_text(list, vec_add(Position, ImVec2((Thickness - ImGui::GetFontSize()) * 0.5f, padding)), ImGui::GetColorU32(ImGuiCol_Text), Window.Name, end);
	else
		list->AddText(vec_add(Position, ImVec2(padding, style.FramePadding.y)), ImGui::GetColorU32(ImGuiCol_Text), Window.Name, end);
	Position = vec_add(Position, Vertical ? ImVec2(0.0f, size.y + 4.0f) : ImVec2(size.x + 4.0f, 0.0f));
	return over;
}

} // namespace

std::size_t editor_ui::autohide_group_of(unsigned int const Window)
{
	for (std::size_t index = 0; index < m_autohide.size(); ++index)
		if (std::ranges::find(m_autohide[index].windows, Window) != m_autohide[index].windows.end())
			return index;
	return static_cast<std::size_t>(-1);
}

void editor_ui::autohide_node(ImGuiDockNode *Node)
{
	if (Node == nullptr || Node->Windows.Size == 0 || Node->IsCentralNode())
		return;
	autohide_group group;
	group.edge = autohide_edge(Node, ImGui::DockNodeGetRootNode(Node)->CentralNode);
	group.size = autohide_vertical(group.edge) ? Node->Size.x : Node->Size.y;
	// place in the column of docks at that edge; a dock alone there goes back before the one which comes back to it
	auto const along{autohide_vertical(group.edge) ? ImGuiAxis_Y : ImGuiAxis_X};
	group.first = true;
	if (auto const *parent{Node->ParentNode}; parent != nullptr && parent->SplitAxis == along)
	{
		group.first = parent->ChildNodes[0] == Node;
		group.share = along == ImGuiAxis_Y ? Node->Size.y / std::max(parent->Size.y, 1.0f) : Node->Size.x / std::max(parent->Size.x, 1.0f);
	}
	// docks split along the edge make one column; the docks put back all at once are put back from the outer columns in,
	// so each spans as far as it did
	auto const *column{Node};
	while (column->ParentNode != nullptr && column->ParentNode->SplitAxis == along)
		column = column->ParentNode;
	for (auto const *parent{column->ParentNode}; parent != nullptr; parent = parent->ParentNode)
		++group.depth;
	for (auto *window : Node->Windows)
	{
		group.windows.push_back(window->ID);
		// carried out at the start of the next frame
		ImGui::DockContextQueueUndockWindow(GImGui, window);
	}
	m_autohide.push_back(std::move(group));
	ImGui::MarkIniSettingsDirty();
}

// a new node for the windows of the group at its edge. returns: its id, 0 for none
unsigned int editor_ui::autohide_dock(autohide_group const &Group, ImGuiDockNode const &Central)
{
	// the node went with its last window, and its id may have been given to another one since: another dock at that edge
	// gets split, so that docks taken there one by one come back the way they were, or the room of the view does
	std::vector<ImGuiDockNode *> leaves;
	autohide_leaves(ImGui::DockBuilderGetNode(m_dockspace), leaves);
	ImGuiDockNode const *neighbour{nullptr};
	for (auto const *leaf : leaves)
		if (autohide_edge(leaf, &Central) == Group.edge)
			neighbour = leaf;
	ImGuiID rest{0};
	if (neighbour != nullptr)
	{
		auto const vertical{autohide_vertical(Group.edge)};
		auto const before{vertical ? ImGuiDir_Up : ImGuiDir_Left};
		auto const after{vertical ? ImGuiDir_Down : ImGuiDir_Right};
		auto const direction{Group.first ? before : after};
		return ImGui::DockBuilderSplitNode(neighbour->ID, direction, std::clamp(Group.share, 0.15f, 0.85f), nullptr, &rest);
	}
	auto const room{std::max(autohide_vertical(Group.edge) ? Central.Size.x : Central.Size.y, 1.0f)};
	return ImGui::DockBuilderSplitNode(Central.ID, static_cast<ImGuiDir>(Group.edge), std::clamp(Group.size / room, 0.1f, 0.45f), nullptr, &rest);
}

void editor_ui::autohide_pin(std::size_t const Group) const
{
	if (Group >= m_autohide.size())
		return;
	auto const &group{m_autohide[Group]};
	auto const *central{ImGui::DockBuilderGetCentralNode(m_dockspace)};
	auto const target{central != nullptr ? autohide_dock(group, *central) : 0u};
	if (target == 0)
		return;
	for (auto const id : group.windows)
		if (auto const *window{ImGui::FindWindowByID(id)}; window != nullptr)
			ImGui::DockBuilderDockWindow(window->Name, target);
	ImGui::DockBuilderFinish(m_dockspace);
	ImGui::MarkIniSettingsDirty();
}

void editor_ui::autohide_show(unsigned int const Window, bool const Focus)
{
	m_autohideshown = Window;
	m_autohideappear = true;
	m_autohidefocus = Focus;
	m_autohideleft = -1.0;
}

// all docks unpinned, or all pinned back when none is left, once it was asked for. returns: whether they are to be unpinned
bool editor_ui::autohide_toggle_docks()
{
	if (false == m_dockstoggle)
		return false;
	m_dockstoggle = false;
	std::vector<ImGuiDockNode *> leaves;
	autohide_leaves(ImGui::DockBuilderGetNode(m_dockspace), leaves);
	if (false == leaves.empty())
		return true;
	for (std::size_t index = 0; index < m_autohide.size(); ++index)
		m_autohidepin.push_back(index);
	std::ranges::stable_sort(m_autohidepin, [](std::size_t const Left, std::size_t const Right) { return m_autohide[Left].depth < m_autohide[Right].depth; });
	return false;
}

// windows docked again, by the pin or by hand, are pinned
void editor_ui::autohide_drop_docked()
{
	auto changed{false};
	for (auto &group : m_autohide)
	{
		auto const count{group.windows.size()};
		std::erase_if(group.windows, [](unsigned int const Id) {
			auto const *window{ImGui::FindWindowByID(Id)};
			return window != nullptr && window->DockId != 0;
		});
		changed |= group.windows.size() != count;
	}
	std::erase_if(m_autohide, [](autohide_group const &Group) { return Group.windows.empty(); });
	if (changed)
		ImGui::MarkIniSettingsDirty();
}

// the shown window goes back when the cursor has been away from it for a while, or at once on a click elsewhere;
// it stays while it's in use: a button held, a field being typed in, a popup open, a drag
void editor_ui::autohide_put_away()
{
	auto const *shown{m_autohideshown != 0 ? ImGui::FindWindowByID(m_autohideshown) : nullptr};
	if (shown == nullptr || m_autohideappear)
		return;
	auto const &g{*GImGui};
	auto const &io{ImGui::GetIO()};
	auto area{shown->Rect()};
	area.Expand(8.0f);
	auto const over{area.Contains(io.MousePos) || m_autohidestrip};
	auto const popup{ImGui::IsPopupOpen("", ImGuiPopupFlags_AnyPopupId | ImGuiPopupFlags_AnyPopupLevel)};
	auto const typing{io.WantTextInput && g.ActiveIdWindow != nullptr && g.ActiveIdWindow->RootWindow == shown};
	auto const busy{ImGui::IsAnyMouseDown() || g.MovingWindow != nullptr || popup || typing || ImGui::IsDragDropActive()};
	if (false == over && false == popup && (ImGui::IsMouseClicked(ImGuiMouseButton_Left) || ImGui::IsMouseClicked(ImGuiMouseButton_Right)))
		m_autohideshown = 0;
	else if (over || busy)
		m_autohideleft = -1.0;
	else if (m_autohideleft < 0.0)
		m_autohideleft = ImGui::GetTime();
	else if (ImGui::GetTime() - m_autohideleft > 0.5)
		m_autohideshown = 0;
}

// the rest stay hidden. the count goes down in Begin before it's checked, so it's set to 2 to hide the window in this frame
void editor_ui::autohide_hide_rest() const
{
	for (auto const &group : m_autohide)
		for (auto const id : group.windows)
			if (auto *window{id != m_autohideshown ? ImGui::FindWindowByID(id) : nullptr}; window != nullptr)
				window->HiddenFramesCanSkipItems = static_cast<ImS8>(std::max<int>(window->HiddenFramesCanSkipItems, 2));
}

void editor_ui::autohide_begin()
{
	// the unpinned docks are undocked at the start of the next frame
	auto const unpinall{autohide_toggle_docks()};
	for (auto const index : m_autohidepin)
		autohide_pin(index);
	m_autohidepin.clear();
	autohide_drop_docked();
	if (autohide_group_of(m_autohideshown) == static_cast<std::size_t>(-1))
		m_autohideshown = 0;
	autohide_put_away();
	autohide_hide_rest();
	// after the check above, the windows are still docked until the next frame
	if (unpinall)
	{
		std::vector<ImGuiDockNode *> leaves;
		autohide_leaves(ImGui::DockBuilderGetNode(m_dockspace), leaves);
		for (auto *leaf : leaves)
			autohide_node(leaf);
	}
}

void editor_ui::autohide_place()
{
	auto *shown{m_autohideshown != 0 ? ImGui::FindWindowByID(m_autohideshown) : nullptr};
	if (shown == nullptr)
		return;
	auto &group{m_autohide[autohide_group_of(m_autohideshown)]};
	auto const vertical{autohide_vertical(group.edge)};
	// the size the user gave it by dragging its edge is kept for the next time
	if (false == m_autohideappear)
		group.size = vertical ? shown->SizeFull.x : shown->SizeFull.y;
	auto const room{vertical ? m_viewmax.x - m_viewmin.x : m_viewmax.y - m_viewmin.y};
	auto const size{std::clamp(group.size, std::min(120.0f, room), std::max(room * 0.85f, 1.0f))};
	ImVec2 position{m_viewmin.x, m_viewmin.y};
	ImVec2 extent{vertical ? size : m_viewmax.x - m_viewmin.x, vertical ? m_viewmax.y - m_viewmin.y : size};
	if (group.edge == ImGuiDir_Right)
		position.x = m_viewmax.x - size;
	else if (group.edge == ImGuiDir_Down)
		position.y = m_viewmax.y - size;
	ImGui::SetWindowCollapsed(shown, false, ImGuiCond_Always);
	ImGui::SetWindowSize(shown, extent, ImGuiCond_Always);
	// dragged by its title it may be docked somewhere, it's left to go
	if (GImGui->MovingWindow != shown)
		ImGui::SetWindowPos(shown, position, ImGuiCond_Always);
	if (m_autohideappear)
	{
		m_autohideappear = false;
		ImGui::BringWindowToDisplayFront(shown);
		if (m_autohidefocus)
			ImGui::FocusWindow(shown);
	}
}

// the active windows hidden at the edge, in the order of their groups
std::vector<ImGuiWindow *> editor_ui::autohide_windows(int const Edge)
{
	std::vector<ImGuiWindow *> windows;
	for (auto const &group : m_autohide)
	{
		if (group.edge != Edge)
			continue;
		for (auto const id : group.windows)
			if (auto *window{ImGui::FindWindowByID(id)}; window != nullptr && window->Active)
				windows.push_back(window);
	}
	return windows;
}

// a click on the tab drawn last shows its window and gives it the focus, or puts it away; pointing at the tab for a while shows it
// too
void editor_ui::autohide_tab_input(unsigned int const Window, bool const Hovered)
{
	if (ImGui::IsItemClicked(ImGuiMouseButton_Left))
	{
		// shown by pointing at it, the click keeps it out and gives it the focus
		if (m_autohideshown == Window && m_autohidefocus)
			m_autohideshown = 0;
		else
			autohide_show(Window, true);
		m_autohidehovered = Window;
		m_autohidehovertime = std::numeric_limits<double>::max();
	}
	else if (Hovered && false == ImGui::IsAnyMouseDown())
	{
		if (m_autohidehovered != Window)
		{
			m_autohidehovered = Window;
			m_autohidehovertime = ImGui::GetTime();
		}
		else if (m_autohideshown != Window && ImGui::GetTime() - m_autohidehovertime >= 0.25)
			autohide_show(Window, false);
	}
}

void editor_ui::autohide_strips()
{
	auto *viewport{ImGui::GetMainViewport()};
	auto const thickness{ImGui::GetFrameHeight()};
	auto hovered{false};
	m_autohidestrip = false;
	for (auto const edge : {ImGuiDir_Left, ImGuiDir_Right, ImGuiDir_Up, ImGuiDir_Down})
	{
		auto const windows{autohide_windows(edge)};
		if (windows.empty())
			continue;
		auto const vertical{autohide_vertical(edge)};
		ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(0.0f, 0.0f));
		ImGui::PushStyleVar(ImGuiStyleVar_WindowBorderSize, 0.0f);
		if (auto const name{std::format("##autohidestrip{}", static_cast<int>(edge))}; ImGui::BeginViewportSideBar(name.c_str(), viewport, edge, thickness, ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse | ImGuiWindowFlags_NoSavedSettings | ImGuiWindowFlags_NoFocusOnAppearing))
		{
			auto position{vec_add(ImGui::GetCursorScreenPos(), vertical ? ImVec2(0.0f, 4.0f) : ImVec2(4.0f, 0.0f))};
			for (auto const *window : windows)
			{
				auto const over{autohide_tab(*window, vertical, thickness, m_autohideshown == window->ID, position)};
				autohide_tab_input(window->ID, over);
				hovered = hovered || over;
				m_autohidestrip = m_autohidestrip || over;
			}
		}
		ImGui::End();
		ImGui::PopStyleVar(2);
	}
	if (false == hovered)
		m_autohidehovered = 0;
}

void editor_ui::autohide_pins()
{
	auto const &g{*GImGui};
	auto const &style{g.Style};
	auto const size{g.FontSize};
	auto const popup{ImGui::IsPopupOpen("", ImGuiPopupFlags_AnyPopupId | ImGuiPopupFlags_AnyPopupLevel)};
	// pins of the docks, in their tab bars by the close button, where the tabs leave room for them; the window menu of a dock
	// (the arrow at the left of its tabs) unpins it too
	std::vector<ImGuiDockNode *> leaves;
	autohide_leaves(ImGui::DockBuilderGetNode(m_dockspace), leaves);
	for (auto *node : leaves)
	{
		if (node->HostWindow == nullptr || false == node->IsVisible || node->IsHiddenTabBar() || node->IsNoTabBar() || node->TabBar == nullptr)
			continue;
		auto const x{node->Pos.x + node->Size.x - style.WindowBorderSize - style.FramePadding.x - (node->HasCloseButton ? size + style.ItemInnerSpacing.x : 0.0f) - size};
		if (node->TabBar->BarRect.Min.x + node->TabBar->WidthAllTabsIdeal + style.ItemInnerSpacing.x > x)
			continue;
		ImRect const rect{ImVec2(x, node->Pos.y + style.FramePadding.y), ImVec2(x + size, node->Pos.y + style.FramePadding.y + size)};
		auto const over{false == popup && g.HoveredWindow != nullptr && g.HoveredWindow->RootWindowDockTree == node->HostWindow->RootWindowDockTree && ImGui::IsMouseHoveringRect(rect.Min, rect.Max, false)};
		auto *list{node->HostWindow->DrawList};
		list->PushClipRect(node->Pos, vec_add(node->Pos, node->Size), false);
		autohide_draw_pin(list, rect, true, over);
		list->PopClipRect();
		if (over)
		{
			ImGui::SetTooltip("%s", format(STR_C("Unpin: the dock hides at the edge of the window, its tabs show it over the view (%s: all docks)"), editor_commands::key_text(editor_commands::command::docks)).c_str());
			if (ImGui::IsMouseClicked(ImGuiMouseButton_Left))
				autohide_node(node);
		}
	}
	// the pin of the shown window puts its dock back
	auto *shown{m_autohideshown != 0 ? ImGui::FindWindowByID(m_autohideshown) : nullptr};
	if (shown == nullptr || false == shown->Active || shown->Hidden || shown->DockIsActive || (shown->Flags & ImGuiWindowFlags_NoTitleBar) != 0)
		return;
	auto const title{shown->TitleBarRect()};
	auto const x{title.Max.x - style.FramePadding.x - (shown->HasCloseButton ? size + style.ItemInnerSpacing.x : 0.0f) - size};
	ImRect const rect{ImVec2(x, title.Min.y + style.FramePadding.y), ImVec2(x + size, title.Min.y + style.FramePadding.y + size)};
	auto const over{false == popup && g.HoveredWindow == shown && ImGui::IsMouseHoveringRect(rect.Min, rect.Max, false)};
	shown->DrawList->PushClipRect(title.Min, title.Max, false);
	autohide_draw_pin(shown->DrawList, rect, false, over);
	shown->DrawList->PopClipRect();
	if (over)
	{
		ImGui::SetTooltip("%s", STR_C("Pin: the dock goes back to its place"));
		if (ImGui::IsMouseClicked(ImGuiMouseButton_Left))
			m_autohidepin.push_back(autohide_group_of(m_autohideshown));
	}
}

void editor_ui::autohide_menu(ImGuiContext *Context, ImGuiDockNode *Node, ImGuiTabBar *TabBar)
{
	ImGui::DockNodeWindowMenuHandler_Default(Context, Node, TabBar);
	if (m_dockspace == 0 || Node == nullptr || Node->IsCentralNode() || ImGui::DockNodeGetRootNode(Node)->ID != m_dockspace)
		return;
	ImGui::Separator();
	if (ImGui::MenuItem(STR_C("Unpin (hide at the edge)")))
		autohide_node(Node);
}

// a line of the settings of a group
void editor_ui::autohide_read(autohide_group &Group, char const *Line)
{
	int edge{0};
	unsigned int id{0};
	// whole numbers only, the decimal point of the locale doesn't matter then
	if (std::sscanf(Line, "Edge=%d", &edge) == 1)
		Group.edge = std::clamp(edge, static_cast<int>(ImGuiDir_Left), static_cast<int>(ImGuiDir_Down));
	else if (std::sscanf(Line, "Size=%d", &edge) == 1)
		Group.size = static_cast<float>(edge);
	else if (std::sscanf(Line, "First=%d", &edge) == 1)
		Group.first = edge != 0;
	else if (std::sscanf(Line, "Share=%d", &edge) == 1)
		Group.share = static_cast<float>(edge) / 1000.0f;
	else if (std::sscanf(Line, "Depth=%d", &edge) == 1)
		Group.depth = edge;
	else if (std::sscanf(Line, "Window=0x%X", &id) == 1)
		Group.windows.push_back(id);
}

void editor_ui::register_settings()
{
	ImGuiSettingsHandler handler;
	handler.TypeName = "MaSzynaAutoHide";
	handler.TypeHash = ImHashStr(handler.TypeName);
	handler.ClearAllFn = [](ImGuiContext *, ImGuiSettingsHandler *) { m_autohide.clear(); };
	handler.ReadOpenFn = [](ImGuiContext *, ImGuiSettingsHandler *, char const *) -> void * {
		m_autohide.emplace_back();
		return &m_autohide.back();
	};
	handler.ReadLineFn = [](ImGuiContext *, ImGuiSettingsHandler *, void *Entry, char const *Line) { autohide_read(*static_cast<autohide_group *>(Entry), Line); };
	handler.ApplyAllFn = [](ImGuiContext *, ImGuiSettingsHandler *) {
		std::erase_if(m_autohide, [](autohide_group const &Group) { return Group.windows.empty(); });
	};
	handler.WriteAllFn = [](ImGuiContext *, ImGuiSettingsHandler *Handler, ImGuiTextBuffer *Buffer) {
		for (auto const &group : m_autohide)
		{
			if (group.windows.empty())
				continue;
			Buffer->appendf("[%s][Dock]\nEdge=%d\nSize=%d\nFirst=%d\nShare=%d\nDepth=%d\n", Handler->TypeName, group.edge, static_cast<int>(group.size), group.first ? 1 : 0, static_cast<int>(group.share * 1000.0f), group.depth);
			for (auto const id : group.windows)
				Buffer->appendf("Window=0x%08X\n", id);
			Buffer->append("\n");
		}
	};
	ImGui::AddSettingsHandler(&handler);

	// the layout of the docks kept while the islands are shown, a line of its own settings in each Line= entry
	ImGuiSettingsHandler docks;
	docks.TypeName = "MaSzynaDocks";
	docks.TypeHash = ImHashStr(docks.TypeName);
	docks.ClearAllFn = [](ImGuiContext *, ImGuiSettingsHandler *) { m_docksnapshot.clear(); };
	docks.ReadOpenFn = [](ImGuiContext *, ImGuiSettingsHandler *, char const *Name) -> void * { return std::string_view{Name} == "Snapshot" ? &m_docksnapshot : nullptr; };
	docks.ReadLineFn = [](ImGuiContext *, ImGuiSettingsHandler *, void *, char const *Line) {
		constexpr std::string_view prefix{"Line="};
		if (std::string_view const line{Line}; line.starts_with(prefix))
		{
			m_docksnapshot.append(line.substr(prefix.size()));
			m_docksnapshot.push_back('\n');
		}
	};
	docks.WriteAllFn = [](ImGuiContext *, ImGuiSettingsHandler *Handler, ImGuiTextBuffer *Buffer) {
		if (m_docksnapshot.empty())
			return;
		Buffer->appendf("[%s][Snapshot]\n", Handler->TypeName);
		std::string_view rest{m_docksnapshot};
		while (false == rest.empty())
		{
			auto const end{std::min(rest.find('\n'), rest.size())};
			auto const line{rest.substr(0, end)};
			Buffer->appendf("Line=%.*s\n", static_cast<int>(line.size()), line.data());
			rest.remove_prefix(std::min(end + 1, rest.size()));
		}
		Buffer->append("\n");
	};
	ImGui::AddSettingsHandler(&docks);
}

void editor_ui::saveQueued()
{
	// the keys don't get to the editor from a field being typed in: Ctrl+S leaves the field, what was typed is taken, then the scenery saved
	if (ImGui::GetIO().WantTextInput && false == ImGui::GetIO().KeyShift && (ImGui::IsKeyDown(ImGuiKey_LeftCtrl) || ImGui::IsKeyDown(ImGuiKey_RightCtrl)) && ImGui::IsKeyPressed(ImGuiKey_S, false))
	{
		ImGui::ClearActiveID();
		m_savequeued = ImGui::GetFrameCount() + 2;
	}
	if (m_savequeued != 0 && ImGui::GetFrameCount() >= m_savequeued)
	{
		m_savequeued = 0;
		if (m_save)
			m_save();
	}
}

void editor_ui::renderWorkspacebar() const
{
	// the fields of work of the editor under the menu, in a row twice as high; the tools of the one chosen in the toolbar under it
	ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(0.0f, 0.0f));
	ImGui::PushStyleVar(ImGuiStyleVar_ItemSpacing, ImVec2(0.0f, 0.0f));
	// opaque as the toolbar under it: the bright sky through it leaves its names unreadable
	ImGui::PushStyleColor(ImGuiCol_WindowBg, ImGui::GetStyleColorVec4(ImGuiCol_MenuBarBg));
	auto const workspaces{ImGui::BeginViewportSideBar("##editorworkspaces", ImGui::GetMainViewport(), ImGuiDir_Up, ImGui::GetFrameHeight() * 2.0f, ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoSavedSettings | ImGuiWindowFlags_NoScrollWithMouse)};
	ImGui::PopStyleColor();
	if (workspaces)
		m_workspacebar();
	ImGui::End();
	ImGui::PopStyleVar(2);
}

void editor_ui::renderToolbar() const
{
	// toolbar under them: the tools of the field of work, as buttons with their icons, high enough for them.
	// the buttons are laid out by hand, the padding is given back for their tooltips
	ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(0.0f, 0.0f));
	ImGui::PushStyleColor(ImGuiCol_WindowBg, ImGui::GetStyleColorVec4(ImGuiCol_MenuBarBg));
	auto const toolbarheight{std::max(ImGui::GetFrameHeight(), editor_icons::size() + 12.0f * std::max(1.0f, Global.ui_scale))};
	auto const toolbar{ImGui::BeginViewportSideBar("##editortoolbar", ImGui::GetMainViewport(), ImGuiDir_Up, toolbarheight, ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoSavedSettings | ImGuiWindowFlags_NoScrollWithMouse)};
	ImGui::PopStyleColor();
	ImGui::PopStyleVar();
	if (toolbar && m_toolbaroptions)
		m_toolbaroptions();
	ImGui::End();
}

void editor_ui::renderStatusbar() const
{
	// status bar: the outcome of the last operation, and the selected node
	if (auto const flags{ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoSavedSettings | ImGuiWindowFlags_MenuBar};
	    ImGui::BeginViewportSideBar("##editorstatusbar", ImGui::GetMainViewport(), ImGuiDir_Down, ImGui::GetFrameHeight(), flags) && ImGui::BeginMenuBar())
	{
		if (false == m_layerspanel.status.empty())
		{
			if (m_layerspanel.status_error)
				ImGui::TextColored(ui_style::Ink(ImVec4(1.0f, 0.45f, 0.4f, 1.0f)), "%s", m_layerspanel.status.c_str());
			else if (m_layerspanel.status_warning)
				ImGui::TextColored(ui_style::Ink(ImVec4(1.0f, 0.68f, 0.25f, 1.0f)), "%s", m_layerspanel.status.c_str());
			else
				ImGui::TextUnformatted(m_layerspanel.status.c_str());
			// a long one goes past the edge of the bar
			if (ImGui::IsItemHovered())
				ImGui::SetTooltip("%s", m_layerspanel.status.c_str());
		}
		if (m_statusextra && m_statusextrashown())
		{
			ImGui::SameLine(0.0f, ImGui::GetFontSize());
			m_statusextra();
		}
		if (m_node != nullptr)
		{
			auto const name{m_node->name().empty() ? std::string{STR_C("(no name)")} : m_node->name()};
			auto const label{std::string{STR_C("Selected:")} + " " + name};
			ImGui::SameLine(std::max(ImGui::GetCursorPosX(), ImGui::GetWindowWidth() - ImGui::CalcTextSize(label.c_str()).x - ImGui::GetStyle().ItemSpacing.x * 2.0f));
			ImGui::TextUnformatted(label.c_str());
		}
		ImGui::EndMenuBar();
	}
	ImGui::End();
}

void editor_ui::render_()
{
	// the keyboard navigation of ImGui is off, so Esc would not close an open list or menu by itself.
	// that Esc is spent on the list: the drawer it was opened in stays
	m_escapetaken = ImGui::IsKeyPressed(ImGuiKey_Escape, false) && ImGui::IsPopupOpen("", ImGuiPopupFlags_AnyPopupId | ImGuiPopupFlags_AnyPopupLevel);
	if (m_escapetaken)
		ImGui::ClosePopupsExceptModals();
	saveQueued();
	if (islands())
	{
		// the islands: no bars, the capsule and the rail float over the 3d view, the status is a caption in it
		render_capsule();
		render_rail();
		render_tool_options();
		render_inspector();
		render_scene();
		render_islands_status();
		render_refusal();
		place_new_windows();
		return;
	}
	if (m_workspacebar)
		renderWorkspacebar();
	renderToolbar();
	render_tool_options();
	render_inspector();
	render_scene();
	m_modelpanel.update(m_node, m_workspace == workspace::models);
	renderStatusbar();
	// strips of the unpinned docks, inside the toolbar and the status bar; the pins over the tab bars drawn by now
	autohide_strips();
	autohide_pins();
	render_refusal();
	place_new_windows();
	keep_windows_on_screen();
}

// updates state of UI elements
void editor_ui::update()
{

	set_tooltip("");

	if (Global.ControlPicking && DebugModeFlag)
	{
		const auto sceneryNode = GfxRenderer->Pick_Node();
		const std::string content = sceneryNode ? sceneryNode->tooltip() : "";
		set_tooltip(content);
	}

	ui_layer::update();
	m_itempropertiespanel.update(m_node);
	m_functionspanel.update(m_node);
}

void editor_ui::render_mode_options(nodebank_panel::edit_mode const Mode)
{
	switch (Mode)
	{
	case nodebank_panel::MODIFY:
		ImGui::TextDisabled("%s", STR_C("LMB: select node   F: focus   End: drop to ground   Del: delete"));
		break;
	case nodebank_panel::COPY:
		ImGui::TextDisabled("%s", STR_C("LMB: copy the clicked model to the node bank"));
		break;
	case nodebank_panel::ADD:
	{
		ImGui::TextDisabled("%s", STR_C("LMB: insert a model at the cursor"));
		ImGui::Checkbox(STR_C("Random model from set"), &m_insertrandom);
		item_tooltip("Each click inserts a model picked at random from the set chosen below, instead of the template selected in the node bank");
		if (m_insertrandom)
		{
			m_nodebankpanel.set_combo(STR_C("Set##insert"), m_insertset, nullptr);
			auto const count{m_nodebankpanel.set_entries(m_insertset).size()};
			ImGui::TextDisabled(STR_C("%zu templates in set%s"), count, count == 0 ? STR_C(", the node bank selection is used") : "");
		}
		else
		{
			ImGui::TextDisabled("%s", STR_C("Inserts the template selected in the node bank"));
		}
		m_functionspanel.render_controls();
		break;
	}
	case nodebank_panel::BRUSH:
		// the brush turns the models itself (Turn), the rotation settings of the insert mode don't apply to it
		m_brushobjects.render_options(m_nodebankpanel);
		break;
	case nodebank_panel::FILL:
		if (m_filloptions)
			m_filloptions();
		break;
	default:
		break;
	}
}

char const *editor_ui::toolOptionsName(nodebank_panel::edit_mode const Mode, workspace const Active) const
{
	using enum workspace;
	if (Active == roads)
		return STR_C("Roads");
	if (Active == terrain)
		return STR_C("Terrain");
	if (Active == models)
		return STR_C("Models");
	if (Active == power)
		return STR_C("Power lines");
	if (Active == geotools)
		return STR_C("GeoTools");
	switch (Mode)
	{
	case nodebank_panel::ADD:
		return STR_C("Insert");
	case nodebank_panel::BRUSH:
		return STR_C("Brush");
	case nodebank_panel::FILL:
		return STR_C("Area fill");
	case nodebank_panel::COPY:
		return STR_C("Copy to bank");
	case nodebank_panel::TRACK:
		return m_tracktitle.empty() ? STR_C("Tracks") : m_tracktitle.c_str();
	default:
		return STR_C("Select");
	}
}

void editor_ui::renderActiveTools(nodebank_panel::edit_mode const Mode, workspace const Active)
{
	if (Active != workspace::none)
	{
		if (auto const &tools{m_workspacetools[static_cast<std::size_t>(Active)]}; tools)
			tools();
	}
	else if (Mode != nodebank_panel::TRACK)
		render_mode_options(Mode);
	else if (m_tracktools)
		m_tracktools();
}

void editor_ui::renderGizmoOptions() const
{
	auto const gizmoopen{ImGui::CollapsingHeader(STR_C("Gizmo"))};
	item_tooltip("The top view and the gizmo: whether it moves, turns or scales the selection, its axes and the snap");
	if (gizmoopen && m_gizmooptions)
		m_gizmooptions();
}

void editor_ui::render_tool_options()
{
	if (false == m_tooloptionsopen)
		return;
	auto const island{place_island(island::tool)};
	if (false == island)
		ImGui::SetNextWindowSize(ImVec2S(400, 300), ImGuiCond_FirstUseEver);
	auto const current{mode()};
	using enum workspace;
	auto const active{m_workspace == terrain || m_workspace == models || ((m_workspace == roads || m_workspace == power || m_workspace == geotools) && current != nodebank_panel::TRACK) ? m_workspace : none};
	// a field of work without tool options of its own has the window left out
	if ((active != none) && (false == static_cast<bool>(m_workspacetools[static_cast<std::size_t>(active)])))
	{
		return;
	}
	// a change of the mode brings the window forward, in case it shares its dock with another one
	if (auto const shown{active != none ? 100 + static_cast<int>(active) : static_cast<int>(current)}; shown != m_toolmode)
	{
		m_toolmode = shown;
		if (false == island)
			ImGui::SetNextWindowFocus();
	}
	if (auto const flags{island ? island_flags() | ImGuiWindowFlags_NoFocusOnAppearing : ImGuiWindowFlags_NoFocusOnAppearing | ImGuiWindowFlags_NoCollapse}; ImGui::Begin((std::string(STR_C("Tool options")) + "###tooloptions").c_str(), island ? nullptr : &m_tooloptionsopen, flags))
	{
		if (island)
			island_shadow();
		auto const *name{toolOptionsName(current, active)};
		if (island)
			island_heading(STR_C("Tool options"), name, &m_tooloptionsopen);
		else
			ImGui::SeparatorText(name);
		renderActiveTools(current, active);
		// the models have a gizmo of their own, over the part picked
		if (active != workspace::models && (current != nodebank_panel::TRACK || active != workspace::none || m_gizmooffered))
			renderGizmoOptions();
		// the island is as high as its content, in the next frame
		if (island)
			m_toolheight = ImGui::GetCursorPosY() + ImGui::GetStyle().WindowPadding.y;
	}
	ImGui::End();
}

void editor_ui::island_heading(char const *Kind, char const *Name, bool *const Open)
{
	ui_style::IslandHeading(Kind, Name, ui_look::font_bold);
	if (Open == nullptr)
		return;
	// the button to close the window, at its top right corner; the window comes back from the View menu
	auto const cursor{ImGui::GetCursorPos()};
	auto const &style{ImGui::GetStyle()};
	ImGui::SetCursorPos(ImVec2(ImGui::GetWindowWidth() - ImGui::GetFrameHeight() - style.WindowPadding.x, style.WindowPadding.y));
	ImGui::PushID(Kind);
	if (ImGui::SmallButton("x"))
		*Open = false;
	ImGui::PopID();
	if (ImGui::IsItemHovered())
		ImGui::SetTooltip("%s", STR_C("Close the window; it comes back from View > Interface > Windows"));
	ImGui::SetCursorPos(cursor);
}

void editor_ui::renderSelection()
{
	if (mode() == nodebank_panel::TRACK)
	{
		// in the track mode the selection is a path
		if (m_trackselection)
			m_trackselection();
		return;
	}
	if (auto const &selection{m_workspaceselection[static_cast<std::size_t>(m_workspace)]})
	{
		selection();
		return;
	}
	if (m_editmodel && m_modelpanel.editable(m_node) && ImGui::Button(STR_C("Edit this model (F7)")))
		m_editmodel();
	auto const propertiesopen{ImGui::CollapsingHeader(STR_C("Node properties"), ImGuiTreeNodeFlags_DefaultOpen)};
	item_tooltip("The name, the position and the other properties of the selected node; a change goes into the scene at once");
	if (propertiesopen)
	{
		ImGui::Indent();
		m_itempropertiespanel.render_body();
		ImGui::Unindent();
	}
	auto const arrayopen{ImGui::CollapsingHeader(STR_C("Array"))};
	item_tooltip("Copies of the selected model set out in a row: their count or length, the distance and the turn between them");
	if (arrayopen && m_arrayoptions)
		m_arrayoptions();
	if (m_bendexpand)
	{
		ImGui::SetNextItemOpen(true);
		m_bendexpand = false;
	}
	auto const bendopen{ImGui::CollapsingHeader(STR_C("Bend along the track"))};
	item_tooltip("Models bent along the curve of the selected track, such as platforms, fences or walls, and copied along it");
	if (bendopen && m_bendoptions)
		m_bendoptions();
}

void editor_ui::render_inspector()
{
	if (false == m_inspectoropen || (islands() && mode() == nodebank_panel::TRACK && false == m_inspectoroffered))
		return;
	auto const island{place_island(island::inspector)};
	if (false == island)
		ImGui::SetNextWindowSize(ImVec2S(420, 480), ImGuiCond_FirstUseEver);
	if (auto const flags{island ? island_flags() | ImGuiWindowFlags_NoFocusOnAppearing : ImGuiWindowFlags_NoFocusOnAppearing | ImGuiWindowFlags_NoCollapse}; ImGui::Begin((std::string(STR_C("Inspector")) + "###inspector").c_str(), island ? nullptr : &m_inspectoropen, flags))
	{
		if (island)
		{
			island_shadow();
			std::string name;
			if (false == m_selectiontitle.empty())
				name = m_selectiontitle;
			else if (m_node != nullptr)
				name = m_node->name().empty() ? std::string{STR_C("(no name)")} : m_node->name();
			island_heading(STR_C("Inspector"), name.c_str(), &m_inspectoropen);
		}
		renderSelection();
		// in the tracks the island is as high as its content, in the next frame
		if (island && mode() == nodebank_panel::TRACK)
			m_inspectorheight = ImGui::GetCursorPosY() + ImGui::GetStyle().WindowPadding.y;
	}
	ImGui::End();
}

void editor_ui::scene_rebuild()
{
	m_sceneentries.clear();
	m_sceneentries.reserve(scene::Hierarchy.size());
	for (auto const &[entryFirst, entrySecond] : scene::Hierarchy)
	{
		if (entrySecond == nullptr)
			continue;
		m_sceneentries.emplace_back(entryFirst, entrySecond->layer(), entrySecond->group(), entrySecond->name());
	}
	std::ranges::sort(m_sceneentries, [](scene_entry const &Left, scene_entry const &Right) {
		if (Left.layer != Right.layer)
			return Left.layer < Right.layer;
		if (Left.group != Right.group)
			return Left.group < Right.group;
		return Left.name < Right.name;
	});
	m_scenesize = scene::Hierarchy.size();
	m_scenefilterused = "\x01"; // matches are found again
}

void editor_ui::scene_row(std::size_t const Entry)
{
	auto const &entry{m_sceneentries[Entry]};
	// the node is looked up again, it may have been removed since the list was made
	auto const lookup{scene::Hierarchy.find(entry.uuid)};
	auto *node{lookup != scene::Hierarchy.end() ? lookup->second : nullptr};
	if (node == nullptr)
	{
		ImGui::TextDisabled("%s", entry.name.c_str());
		return;
	}
	if (auto const label{(node->name().empty() ? std::string{STR_C("(no name)")} : node->name()) + "##" + entry.uuid}; ImGui::Selectable(label.c_str(), node == m_node, ImGuiSelectableFlags_AllowDoubleClick) && m_sceneselect)
		m_sceneselect(node, ImGui::IsMouseDoubleClicked(ImGuiMouseButton_Left));
	if (ImGui::IsItemHovered())
	{
		auto const &location{node->location()};
		ImGui::SetTooltip("%s\n%.1f, %.1f, %.1f\n%s", entry.uuid.c_str(), location.x, location.y, location.z, STR_C("Double click: fly to it"));
	}
}

void editor_ui::renderSceneMatches(std::string const &Filter)
{
	// a flat list of what matches the filter
	if (Filter != m_scenefilterused)
	{
		m_scenematches.clear();
		for (std::size_t idx = 0; idx < m_sceneentries.size(); ++idx)
			if (contains(m_sceneentries[idx].name, Filter) || contains(m_sceneentries[idx].uuid, Filter))
				m_scenematches.push_back(idx);
		m_scenefilterused = Filter;
	}
	ImGuiListClipper clipper;
	clipper.Begin(static_cast<int>(m_scenematches.size()));
	while (clipper.Step())
		for (int row = clipper.DisplayStart; row < clipper.DisplayEnd; ++row)
			scene_row(m_scenematches[row]);
}

void editor_ui::renderSceneRows(std::size_t const From, std::size_t const To)
{
	ImGuiListClipper clipper;
	clipper.Begin(static_cast<int>(To - From));
	while (clipper.Step())
		for (int row = clipper.DisplayStart; row < clipper.DisplayEnd; ++row)
			scene_row(From + row);
}

void editor_ui::renderSceneGroups(std::size_t const From, std::size_t const To)
{
	auto groupstart{From};
	while (groupstart < To)
	{
		auto const group{m_sceneentries[groupstart].group};
		auto groupend{groupstart};
		while (groupend < To && m_sceneentries[groupend].group == group)
			++groupend;
		if (group == null_handle)
			renderSceneRows(groupstart, groupend);
		else if (auto const grouplabel{std::format("{} {} ({})##group{}", STR_C("Group"), group, groupend - groupstart, group)}; ImGui::TreeNode(grouplabel.c_str()))
		{
			renderSceneRows(groupstart, groupend);
			ImGui::TreePop();
		}
		groupstart = groupend;
	}
}

void editor_ui::renderSceneLayers()
{
	// layers, in them the groups (made by the includes), in these the models
	std::size_t layerstart{0};
	while (layerstart < m_sceneentries.size())
	{
		auto const layer{m_sceneentries[layerstart].layer};
		auto layerend{layerstart};
		while (layerend < m_sceneentries.size() && m_sceneentries[layerend].layer == layer)
			++layerend;
		auto const layername{scene::Layers.valid(layer) ? scene::Layers.layer(layer).name : std::string{STR_C("(no layer)")}};
		if (auto const layerlabel{std::format("{} ({})##layer{}", layername, layerend - layerstart, layer)}; ImGui::TreeNodeEx(layerlabel.c_str(), m_sceneentries.size() == layerend - layerstart ? ImGuiTreeNodeFlags_DefaultOpen : 0))
		{
			renderSceneGroups(layerstart, layerend);
			ImGui::TreePop();
		}
		layerstart = layerend;
	}
}

void editor_ui::render_scene()
{
	auto const island{islands()};
	// with the islands the scene is a drawer by the rail, shown from it
	if (island ? m_drawer != drawer::scene : false == m_sceneopen)
		return;
	if (island)
		place_island(island::drawer);
	else
		ImGui::SetNextWindowSize(ImVec2S(400, 420), ImGuiCond_FirstUseEver);
	if (auto const flags{island ? island_flags() : ImGuiWindowFlags_NoFocusOnAppearing | ImGuiWindowFlags_NoCollapse}; ImGui::Begin((std::string(STR_C("Scene")) + "###scenetree").c_str(), island ? nullptr : &m_sceneopen, flags))
	{
		if (island)
		{
			island_shadow();
			island_heading(STR_C("Scene"), m_sceneentries.empty() ? "" : std::format("{}", m_sceneentries.size()).c_str());
		}
		if (m_scenesize != scene::Hierarchy.size())
			scene_rebuild();
		if (ImGui::Button(STR_C("Refresh")))
			scene_rebuild();
		ImGui::SameLine();
		ImGui::SetNextItemWidth(-FLT_MIN);
		ImGui::InputTextWithHint("##scenefilter", STR_C("Filter: name or uuid"), m_scenefilter.data(), m_scenefilter.size());
		ImGui::TextDisabled(STR_C("%zu models"), m_sceneentries.size());
		if (ImGui::BeginChild("##scenelist", ImVec2(0.0f, 0.0f), ImGuiChildFlags_Borders))
		{
			if (std::string const filter{m_scenefilter.data()}; filter.empty())
				renderSceneLayers();
			else
				renderSceneMatches(filter);
		}
		ImGui::EndChild();
	}
	ImGui::End();
}

void editor_ui::command_item(editor_commands::command const Id) const
{
	if (m_commanditem)
		m_commanditem(Id);
}

void editor_ui::render_menu_contents()
{
	using enum editor_commands::command;
	auto const menu_file{ImGui::BeginMenu(STR_C("File"))};
	ui::note_menu_title("File");
	if (menu_file)
	{
		command_item(new_scenery);
		command_item(open_scenery);
		if (ImGui::MenuItem(STR_C("Merge sceneries...")) && m_mergesceneries)
			m_mergesceneries();
		ImGui::Separator();
		command_item(save);
		command_item(save_version);
		if (ImGui::MenuItem(STR_C("Drive the nearest vehicle"), STR_C("Shift+F11")) && m_drive)
			m_drive();
		if (ImGui::IsItemHovered())
			ImGui::SetTooltip("%s", STR_C("Leaves the editor straight into the cab of the vehicle nearest to the camera, within 50 m"));
		command_item(export_dump);
		if (m_exportscnavailable && m_exportscnavailable())
		{
			if (ImGui::MenuItem(STR_C("Export to .scn")) && m_exportscn)
				m_exportscn();
			if (ImGui::IsItemHovered())
				ImGui::SetTooltip("%s", STR_C("Writes the scenario, the files of its maps from their packages and the files stored beside them as text into the folder export of the game"));
		}
		ImGui::EndMenu();
	}
	if (m_editmenu)
		m_editmenu();
	auto const menu_general{ImGui::BeginMenu(STR_C("General"))};
	ui::note_menu_title("General");
	if (menu_general)
	{
		command_item(logging);
		command_item(screenshot);
		command_item(debug_mode);
		ImGui::Separator();
		command_item(leave_editor);
		command_item(quit);
		ImGui::EndMenu();
	}
	if (m_toolsmenu)
	{
		auto const menu_tools{ImGui::BeginMenu(STR_C("Tools"))};
		ui::note_menu_title("Tools");
		if (menu_tools)
		{
			m_toolsmenu();
			ImGui::EndMenu();
		}
	}
	// the windows are in the View menu, with the rest of what is about the looks of the editor
	if (m_menuoptions)
		m_menuoptions();
	render_window_buttons();
}

namespace
{
// the mark on a button of the window. 0: minimise, 1: the whole screen or back, 2: close
void window_mark(ImDrawList &List, int const Which, ImVec2 const Middle, float const R, ImU32 const Ink)
{
	if (Which == 0)
		List.AddLine(ImVec2(Middle.x - R, Middle.y + R * 0.6f), ImVec2(Middle.x + R, Middle.y + R * 0.6f), Ink, 1.4f);
	else if (Which == 1 && Application.window_fullscreen())
	{
		// back to the window: two squares one over the other
		List.AddRect(ImVec2(Middle.x - R, Middle.y - R * 0.4f), ImVec2(Middle.x + R * 0.4f, Middle.y + R), Ink, 0.0f, 0, 1.3f);
		List.AddRect(ImVec2(Middle.x - R * 0.4f, Middle.y - R), ImVec2(Middle.x + R, Middle.y + R * 0.4f), Ink, 0.0f, 0, 1.3f);
	}
	else if (Which == 1)
		List.AddRect(ImVec2(Middle.x - R, Middle.y - R), ImVec2(Middle.x + R, Middle.y + R), Ink, 0.0f, 0, 1.3f);
	else
	{
		List.AddLine(ImVec2(Middle.x - R, Middle.y - R), ImVec2(Middle.x + R, Middle.y + R), Ink, 1.4f);
		List.AddLine(ImVec2(Middle.x - R, Middle.y + R), ImVec2(Middle.x + R, Middle.y - R), Ink, 1.4f);
	}
}
} // namespace

void editor_ui::render_window_buttons() const
{
	auto const &style{ImGui::GetStyle()};
	auto const side{ImGui::GetFrameHeight()};
	ImVec2 const size{side * 1.5f, side};
	auto const room{size.x * 3.0f + style.ItemSpacing.x * 2.0f};
	// at the right end of the bar, the way the caption of a window has them
	ImGui::SameLine(std::max(ImGui::GetCursorPosX(), ImGui::GetWindowWidth() - room - style.WindowPadding.x));
	auto *list{ImGui::GetWindowDrawList()};
	auto const ink{ImGui::GetColorU32(ImGuiCol_Text)};
	// 0: minimise, 1: the whole screen or back, 2: close
	auto const button = [&](int const Which, char const *Id, char const *Tip) {
		if (Which > 0)
			ImGui::SameLine();
		if (Which == 2)
			ImGui::PushStyleColor(ImGuiCol_ButtonHovered, ImVec4(0.8f, 0.15f, 0.15f, 1.0f));
		auto const clicked{ImGui::Button(Id, size)};
		if (Which == 2)
			ImGui::PopStyleColor();
		if (ImGui::IsItemHovered())
			ImGui::SetTooltip("%s", Tip);
		auto const min{ImGui::GetItemRectMin()};
		auto const max{ImGui::GetItemRectMax()};
		window_mark(*list, Which, ImVec2((min.x + max.x) * 0.5f, (min.y + max.y) * 0.5f), side * 0.2f, ink);
		return clicked;
	};
	if (button(0, "##windowminimise", STR_C("Minimise the window")))
		Application.minimize_window();
	if (button(1, "##windowscreen", Application.window_fullscreen() ? STR_C("Back to the window") : STR_C("The whole screen")))
		Application.toggle_window_fullscreen();
	// the question about what isn't saved is the editor's own, asked by the mode; without changes the window closes at once
	if (button(2, "##windowclose", STR_C("Close the simulator")))
		Application.queue_quit(false);
}

// the windows of the editor, each an entry of the table; those of the docks only where the docks are
void editor_ui::render_windows_entries()
{
	using enum editor_commands::command;
	command_item(log);
	render_hierarchy_entry();
	command_item(change_history);
	command_item(editor_settings);
	render_debug_windows_entries();
	ImGui::Separator();
	command_item(tool_options);
	command_item(inspector);
	command_item(scene);
	command_item(node_bank);
	command_item(model_sets);
	command_item(layers);
	command_item(include_database);
	command_item(memory_cells);
	if (islands())
		return;
	ImGui::Separator();
	command_item(reset_layout);
	command_item(docks);
}

bool editor_ui::window_command(editor_commands::command const Id)
{
	using enum editor_commands::command;
	if (false == window_command_enabled(Id))
		return false;
	auto const island{islands()};
	switch (Id)
	{
	case log:
		m_logpanel.is_open = false == m_logpanel.is_open;
		return true;
	case quit:
		toggle_quit();
		return true;
	case layers:
		if (island)
			m_drawer = m_drawer == drawer::layers ? drawer::none : drawer::layers;
		else if (m_layerspanel.is_open)
			m_layerspanel.is_open = false;
		else
			show_layers();
		return true;
	case scene:
		if (island)
			m_drawer = m_drawer == drawer::scene ? drawer::none : drawer::scene;
		else
			m_sceneopen = false == m_sceneopen;
		return true;
	case node_bank:
		if (island)
			m_trayforced = false == m_trayshown;
		else
			m_nodebankpanel.is_open = false == m_nodebankpanel.is_open;
		return true;
	case model_sets:
		if (island && false == m_trayshown)
			m_trayforced = true;
		m_nodebankpanel.open_sets_window();
		return true;
	case include_database:
		m_includespanel.is_open = false == m_includespanel.is_open;
		return true;
	case memory_cells:
		m_memcellspanel.is_open = false == m_memcellspanel.is_open;
		return true;
	case tool_options:
		m_tooloptionsopen = false == m_tooloptionsopen;
		return true;
	case inspector:
		m_inspectoropen = false == m_inspectoropen;
		return true;
	case reset_layout:
		m_layoutreset = true;
		return true;
	case docks:
		toggle_docks();
		return true;
	default:
		return false;
	}
}

bool editor_ui::window_command_on(editor_commands::command const Id) const
{
	using enum editor_commands::command;
	auto const island{islands()};
	switch (Id)
	{
	case log:
		return m_logpanel.is_open;
	case quit:
		return quit_asked();
	case layers:
		return island ? m_drawer == drawer::layers : m_layerspanel.is_open;
	case scene:
		return island ? m_drawer == drawer::scene : m_sceneopen;
	case node_bank:
		return island ? m_trayshown && false == m_nodebankpanel.suppressed : m_nodebankpanel.is_open;
	case include_database:
		return m_includespanel.is_open;
	case memory_cells:
		return m_memcellspanel.is_open;
	case tool_options:
		return m_tooloptionsopen;
	case inspector:
		return m_inspectoropen;
	case docks:
		// the docks unpinned, hidden at the edges
		return false == island && false == m_autohide.empty();
	default:
		return false;
	}
}

bool editor_ui::window_command_enabled(editor_commands::command const Id) const
{
	using enum editor_commands::command;
	switch (Id)
	{
	case node_bank:
		// in insert, brush and area fill the mode keeps the tray shown
		return false == islands() || m_trayforced || false == m_trayshown;
	case reset_layout:
	case docks:
		// the islands have no docks
		return false == islands();
	case tool_options:
	case inspector:
	case log:
	case quit:
	case layers:
	case scene:
	case model_sets:
	case include_database:
	case memory_cells:
		return true;
	default:
		return false;
	}
}

void editor_ui::ShowModelOnly()
{
	m_layerspanel.is_open = false;
	m_nodebankpanel.is_open = false;
	m_sceneopen = false;
	m_trayshown = false;
	m_drawer = drawer::none;
}

int editor_ui::palette() const
{
	return EditorSettings.palette();
}

int editor_ui::accent() const
{
	return m_accentsource ? m_accentsource() : -1;
}

void editor_ui::set_file_actions(std::function<void()> Save, std::function<void()> Export)
{
	m_save = Save;
	m_export = std::move(Export);
	m_layerspanel.save = std::move(Save);
}

void editor_ui::set_status(std::string_view const Status, bool const Error)
{
	m_layerspanel.status = Status;
	m_layerspanel.status_error = Error;
	m_layerspanel.status_warning = false;
	if (ImGui::GetCurrentContext() != nullptr)
		m_statustime = ImGui::GetTime();
	if (Error && false == Status.empty())
	{
		m_refusal = Status;
		m_refusaltime = ImGui::GetTime();
		m_refusalnotice = false;
	}
}

void editor_ui::set_warning(std::string_view const Status)
{
	set_status(Status, false);
	m_layerspanel.status_warning = true;
}

void editor_ui::set_notice(std::string const &Notice)
{
	if (Notice.empty() || ImGui::GetCurrentContext() == nullptr)
		return;
	// the status of the operation it follows, told a moment ago, stays above it
	if (auto &status{m_layerspanel.status}; ImGui::GetTime() - m_statustime < 1.0 && false == status.empty())
		status += "\n" + Notice;
	else
	{
		status = Notice;
		m_layerspanel.status_error = false;
	}
	m_statustime = ImGui::GetTime();
	m_refusal = Notice;
	m_refusaltime = ImGui::GetTime();
	m_refusalnotice = true;
}

void editor_ui::set_refusal(std::string_view const Refusal)
{
	if (Refusal.empty() || ImGui::GetCurrentContext() == nullptr)
		return;
	m_refusal = Refusal;
	m_refusaltime = ImGui::GetTime();
	m_refusalnotice = false;
}

void editor_ui::drop_error()
{
	if (m_layerspanel.status_error)
	{
		m_layerspanel.status.clear();
		m_layerspanel.status_error = false;
	}
	if (false == m_refusalnotice)
		m_refusal.clear();
}

std::string editor_ui::refusal_shown() const
{
	if (ImGui::GetCurrentContext() == nullptr || ImGui::GetTime() - m_refusaltime > (m_refusalnotice ? 7.0 : 4.0))
		return {};
	return m_refusal;
}

void editor_ui::render_refusal() const
{
	auto const age{ImGui::GetTime() - m_refusaltime};
	auto const shown{m_refusalnotice ? 7.0 : 4.0};
	if (m_refusal.empty() || age > shown)
		return;
	auto const &io{ImGui::GetIO()};
	auto const alpha{static_cast<float>(std::clamp(shown - age, 0.0, 1.0))};
	auto const wrap{std::round(ImGui::GetFontSize() * 30.0f)};
	auto const size{ImGui::CalcTextSize(m_refusal.c_str(), nullptr, false, wrap)};
	ImVec2 at{io.MousePos.x + 20.0f, io.MousePos.y - 24.0f - size.y};
	at.x = std::clamp(at.x, 10.0f, std::max(10.0f, io.DisplaySize.x - size.x - 10.0f));
	at.y = std::clamp(at.y, 10.0f, std::max(10.0f, io.DisplaySize.y - size.y - 10.0f));
	auto *draw{ImGui::GetForegroundDrawList(ImGui::GetMainViewport())};
	draw->AddRectFilled(ImVec2(at.x - 6.0f, at.y - 4.0f), ImVec2(at.x + size.x + 6.0f, at.y + size.y + 4.0f), m_refusalnotice ? IM_COL32(45, 32, 0, static_cast<int>(215 * alpha)) : IM_COL32(40, 0, 0, static_cast<int>(210 * alpha)), 4.0f);
	draw->AddText(ImGui::GetFont(), ImGui::GetFontSize(), at, m_refusalnotice ? IM_COL32(255, 205, 110, static_cast<int>(255 * alpha)) : IM_COL32(255, 150, 130, static_cast<int>(255 * alpha)), m_refusal.c_str(), nullptr, wrap);
}

void editor_ui::render_rotation_controls()
{
	m_functionspanel.render_controls();
}

void editor_ui::set_node(scene::basic_node *Node)
{
	m_node = Node;
	m_itempropertiespanel.update(m_node);
	m_functionspanel.update(m_node);
}

void editor_ui::set_include(include_selection *Include)
{
	m_itempropertiespanel.include(Include);
}

void editor_ui::add_node_template(const std::string &desc)
{
	m_nodebankpanel.add_template(desc);
}

std::string const *editor_ui::get_active_node_template(bool bypassRandom)
{
	if (!bypassRandom)
	{
		// random pick from the active tool's set; an empty set falls back to the node bank selection
		std::string const *pick{nullptr};
		if (m_nodebankpanel.mode == nodebank_panel::BRUSH && m_brushobjects.useRandom)
		{
			if (m_brushobjects.source.kind == model_set_ref::source::manual)
				pick = m_brushobjects.Objects.empty() ? nullptr : m_brushobjects.GetRandomObject();
			else
				pick = m_nodebankpanel.random_template(m_brushobjects.source);
		}
		else if (m_nodebankpanel.mode == nodebank_panel::ADD && m_insertrandom)
		{
			pick = m_nodebankpanel.random_template(m_insertset);
		}
		if (pick != nullptr)
			return pick;
	}
	return m_nodebankpanel.get_active_template();
}

bool editor_ui::bank_picked()
{
	auto const picked{m_nodebankpanel.take_picked()};
	if (picked && (m_nodebankpanel.mode == nodebank_panel::MODIFY || m_nodebankpanel.mode == nodebank_panel::ADD))
		m_insertrandom = false;
	return picked;
}

nodebank_panel::edit_mode editor_ui::mode() const
{
	return m_track ? nodebank_panel::TRACK : m_nodebankpanel.mode;
}
void editor_ui::set_mode(nodebank_panel::edit_mode const Mode)
{
	m_nodebankpanel.mode = Mode;
	m_nodebankpanel.is_open = true;
}
brush_object_list const &editor_ui::brush() const
{
	return m_brushobjects;
}

functions_panel::rotation_mode editor_ui::rot_mode() const
{
	return m_functionspanel.rot_mode;
}
float editor_ui::rot_val() const
{
	return m_functionspanel.rot_value;
}
bool editor_ui::rot_from_last() const
{
	return m_functionspanel.rot_from_last;
}
