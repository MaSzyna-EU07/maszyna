/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// over the 3d view: the tools of the field of work along its left edge, the modes of the gizmo at its top, the axes of the
// world and the top view in its top right corner. the same tools in the toolbar under the menu, with their names

#include "stdafx.h"
#include "application/editormode.h"
#include "application/editormodeterraintools.h"
#include "application/editormoderoad.h"
#include "application/editormoderails.h"
#include "application/editoruilayer.h"
#include "application/editormodeshared.h"
#include "editor/editorFormat.hpp"
#include "editor/editorIcons.hpp"
#include "editor/editorSettings.hpp"
#include "model/AnimModel.h"
#include "rendering/renderer.h"
#include "utilities/globalsession.h"
#include "utilities/translation.h"
#include "imgui/imgui.h"
#include "application/uidescription.h"

#include <algorithm>
#include <array>
#include <cfloat>
#include <cmath>
#include <format>
#include <functional>
#include <iterator>
#include <string_view>
#include <vector>

struct editor_tool_button
{
	editor_icons::icon picture; // icon::count if it has none: then it's only in the toolbar, as its name
	char const *label;
	char const *key; // nullptr if there's none
	char const *tooltip; // nullptr if the label says enough
	bool chosen;
	std::function<void()> action;
	bool group{false}; // a gap before it, it starts another group
	bool enabled{true};
	ImU32 accent{0}; // the colour of the family of the tool, 0 if it has none
	char const *description{nullptr}; // how the tool works, shown once the cursor has rested on it; nullptr: the tooltip is shown then
	bool listed{false}; // in the list under More with its name, in the row only while in use
};

namespace
{

using editor_icons::icon;
using tool_button = editor_tool_button;

float scale()
{
	return std::max(1.0f, Global.ui_scale);
}

bool &terrain_tools_more()
{
	static bool more{false};
	return more;
}

// side of a button, the icon with some room around it
float button_side()
{
	return editor_icons::size() + 10.0f * scale();
}

// a window of no looks of its own, for the buttons over the 3d view; it takes the mouse only where it lies
bool begin_overlay(char const *Name, ImVec2 const &Position, ImVec2 const &Size)
{
	ImGui::SetNextWindowViewport(ImGui::GetMainViewport()->ID);
	ImGui::SetNextWindowPos(Position);
	ImGui::SetNextWindowSize(Size);
	ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(0.0f, 0.0f));
	ImGui::PushStyleVar(ImGuiStyleVar_WindowBorderSize, 0.0f);
	ImGui::PushStyleVar(ImGuiStyleVar_WindowMinSize, ImVec2(1.0f, 1.0f));
	auto const flags{ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoSavedSettings | ImGuiWindowFlags_NoDocking | ImGuiWindowFlags_NoFocusOnAppearing | ImGuiWindowFlags_NoNav |
	                 ImGuiWindowFlags_NoBackground | ImGuiWindowFlags_NoBringToFrontOnFocus | ImGuiWindowFlags_NoScrollWithMouse};
	auto const open{ImGui::Begin(Name, nullptr, flags)};
	ImGui::PopStyleVar(3);
	return open;
}

// the name of the tool with its key
std::string button_title(tool_button const &Button)
{
	return Button.key != nullptr ? std::format("{}  [{}]", Button.label, Button.key) : std::string{Button.label};
}

// the name of the tool with its key, and what it does, at once; how it works once the cursor has rested on it
void button_tooltip(tool_button const &Button)
{
	auto const title{button_title(Button)};
	if (Button.tooltip != nullptr)
		ImGui::SetTooltip("%s\n%s", title.c_str(), Button.tooltip);
	else
		ImGui::SetTooltip("%s", title.c_str());
	if (Button.description != nullptr)
		ui::rest_description(Button.description, title, ui_look::font_bold);
}

// a hook of an arrow: back to the left for undo, on to the right for redo, R its size from the centre
void draw_history_arrow(ImDrawList *List, ImVec2 const &Centre, float const R, bool const Redo, ImU32 const Colour)
{
	ui_style::DrawHistoryArrow(*List, Centre, R, Redo, Colour, scale());
}

ImU32 colour_of(int const Rgb, float const Alpha = 1.0f)
{
	return IM_COL32((Rgb >> 16) & 0xff, (Rgb >> 8) & 0xff, Rgb & 0xff, static_cast<int>(std::lround(Alpha * 255.0f)));
}

// a key of the keyboard as a small cap with its name, its left edge at the point, centred on its line; returns its width
float key_cap(ImDrawList *List, ImVec2 const &Position, char const *Key, ImU32 const Colour)
{
	return ui_style::DrawKeyCap(*List, Position, Key, Colour, scale());
}

float key_cap_width(char const *Key)
{
	return ui_style::KeyCapWidth(Key, scale());
}

// the first letters of the label in place of the icon, if the renderer can't show images
void icon_or_letters(ImDrawList *List, tool_button const &Button, ImVec2 const &Center, ImU32 const Color)
{
	if (editor_icons::draw(List, Button.picture, Center, Color))
		return;
	char const text[]{Button.label[0], (Button.label[0] != '\0' ? Button.label[1] : '\0'), '\0'};
	auto const size{ImGui::CalcTextSize(text)};
	List->AddText(ImVec2(Center.x - size.x * 0.5f, Center.y - size.y * 0.5f), Color, text);
}

// the button with the icon at the place; the label stands in for the icon if the renderer can't show images
void icon_button(tool_button const &Button, ImVec2 const &Position, int const Id)
{
	auto const side{button_side()};
	ImGui::SetCursorScreenPos(Position);
	ImGui::PushID(Id);
	auto const clicked{ImGui::InvisibleButton("##tool", ImVec2(side, side))};
	ImGui::PopID();
	auto const hovered{ImGui::IsItemHovered()};
	auto *list{ImGui::GetWindowDrawList()};
	ImVec2 const end{Position.x + side, Position.y + side};
	auto const rounding{4.0f * scale()};
	auto background{IM_COL32(24, 26, 30, 200)};
	if (Button.chosen)
		background = ImGui::GetColorU32(ImGuiCol_ButtonActive);
	else if (hovered && Button.enabled)
		background = ImGui::GetColorU32(ImGuiCol_ButtonHovered);
	list->AddRectFilled(Position, end, background, rounding);
	if (Button.chosen)
		list->AddRect(Position, end, ImGui::GetColorU32(ImGuiCol_CheckMark), rounding, 0, 1.5f * scale());
	auto color{IM_COL32(150, 150, 150, 110)};
	if (Button.enabled)
		color = Button.chosen || hovered ? IM_COL32(255, 255, 255, 255) : IM_COL32(215, 220, 225, 235);
	icon_or_letters(list, Button, ImVec2(Position.x + side * 0.5f, Position.y + side * 0.5f), color);
	if (hovered)
		button_tooltip(Button);
	if (clicked && Button.enabled && Button.action)
		Button.action();
}


// the room the end of a row of the capsule keeps free, at scale 1: the line and the buttons of undo and redo after the last tool,
// the padding of the window and the margin of the islands
constexpr float capsule_history_room{128.0f};

// the width of a tool of the capsule: the chosen tool with its name and key, the others as icons; a tool with no icon always by its name
float capsule_button_width(tool_button const &Button, float const Height)
{
	if (false == Button.chosen && Button.picture != icon::count)
		return Height;
	auto const s{scale()};
	auto width{2.0f * 10.0f * s + ImGui::CalcTextSize(Button.label).x};
	if (Button.picture != icon::count)
		width += editor_icons::size() + 7.0f * s;
	if (Button.chosen && Button.key != nullptr)
		width += 7.0f * s + key_cap_width(Button.key);
	return width;
}

// the background of a tool of the capsule: filled when it's chosen, lighter under the cursor
void capsule_button_background(ImDrawList *List, tool_button const &Button, ImVec2 const &Min, ImVec2 const &Max, bool const Hovered)
{
	auto const rounding{10.0f * scale()};
	if (Button.chosen)
		List->AddRectFilled(Min, Max, ImGui::GetColorU32(ImGuiCol_Header), rounding);
	else if (Hovered && Button.enabled)
		List->AddRectFilled(Min, Max, ImGui::GetColorU32(ImGuiCol_FrameBg), rounding);
}

ImU32 capsule_text_colour(tool_button const &Button, bool const Hovered)
{
	if (false == Button.enabled)
		return ImGui::GetColorU32(ImGuiCol_TextDisabled);
	return ImGui::GetColorU32(ImGuiCol_Text, Button.chosen || Hovered ? 1.0f : 0.72f);
}

// a tool of the capsule with its name: the icon in the colour of the mode if it's the chosen one, the name, the key of the chosen one
void capsule_button_name(ImDrawList *List, tool_button const &Button, ImVec2 const &At, ImU32 const Text, ImU32 const Accent)
{
	auto const s{scale()};
	auto const spacing{7.0f * s};
	auto x{At.x + 10.0f * s};
	if (Button.picture != icon::count)
	{
		auto const iconside{editor_icons::size()};
		editor_icons::draw(List, Button.picture, ImVec2(x + iconside * 0.5f, At.y), Button.chosen ? Accent : Text);
		x += iconside + spacing;
	}
	List->AddText(ImVec2(x, std::round(At.y - ImGui::GetFontSize() * 0.5f)), Text, Button.label);
	if (Button.chosen && Button.key != nullptr)
		key_cap(List, ImVec2(x + ImGui::CalcTextSize(Button.label).x + spacing, At.y), Button.key, ImGui::GetColorU32(ImGuiCol_TextDisabled));
}

// one tool of the capsule; its name and key at once under the cursor, how it works when the cursor rests on it. true when clicked
bool capsule_button(tool_button const &Button, int const Id, ImU32 const Accent)
{
	auto const height{42.0f * scale()};
	auto const width{capsule_button_width(Button, height)};
	auto const position{ImGui::GetCursorScreenPos()};
	ImGui::PushID(Id);
	auto const clicked{ImGui::InvisibleButton("##capsuletool", ImVec2(width, height))};
	ImGui::PopID();
	auto const hovered{ImGui::IsItemHovered()};
	auto *list{ImGui::GetWindowDrawList()};
	capsule_button_background(list, Button, position, ImVec2(position.x + width, position.y + height), hovered);
	auto const text{capsule_text_colour(Button, hovered)};
	auto const middle{position.y + height * 0.5f};
	if (Button.chosen || Button.picture == icon::count)
		capsule_button_name(list, Button, ImVec2(position.x, middle), text, Accent);
	else
		icon_or_letters(list, Button, ImVec2(position.x + width * 0.5f, middle), text);
	auto const title{button_title(Button)};
	if (hovered)
		ImGui::SetTooltip("%s", title.c_str());
	if (auto const *const description{Button.description != nullptr ? Button.description : Button.tooltip}; description != nullptr)
		ui::rest_description(description, title, ui_look::font_bold);
	return clicked;
}

} // namespace

void editor_mode::render_viewport_overlays()
{
	auto const width{editor_ui::view_max().x - editor_ui::view_min().x};
	// a view squeezed between the docks has no room for them
	if (auto const height{editor_ui::view_max().y - editor_ui::view_min().y}; width < 8.0f * button_side() || height < 6.0f * button_side())
		return;
	render_viewport_gizmo();
	render_view_axes();
}

void editor_mode::power_tools(std::vector<tool_button> &Buttons)
{
	// the pages by the voltage, then the tools, the same on each
	auto const page{power_page()};
	Buttons.emplace_back(icon::power_low, STR_C("nN"), nullptr, STR_C("Low voltage (0.4 kV): the lines of the insulated bundles and the street lighting, their poles and conductors"), page == 0,
	                     [this]() { power_choose_page(0); });
	Buttons.emplace_back(icon::power_medium, STR_C("SN"), nullptr, STR_C("Medium voltage (15 kV): the lines of the bare conductors on crossarms, their poles and conductors"), page == 1, [this]() { power_choose_page(1); });
	Buttons.emplace_back(icon::power_high, STR_C("WN"), nullptr, STR_C("High voltage (110 to 400 kV): the lattice towers with their insulators, the conductors of the phases and the earth wires"), page == 2, [this]() { power_choose_page(2); });
	auto const tool{power_tool_index()};
	Buttons.emplace_back(icon::select, STR_C("Select"), nullptr, STR_C("LMB picks a pole or a line: its settings in the inspector, Del deletes it"), tool == 0, [this]() { power_choose_tool(0); }, true);
	Buttons.emplace_back(icon::power_pole, STR_C("Pole"), editor_commands::key_text(editor_commands::command::power_pole), STR_C("LMB on the ground puts a pole down; with the conductor carried on, the line runs on to it"), tool == 1,
	                   [this]() { power_choose_tool(1); });
	Buttons.back().description = STR_C(editor_commands::of(editor_commands::command::power_pole).description);
	Buttons.emplace_back(icon::power_wire, STR_C("Conductor"), editor_commands::key_text(editor_commands::command::power_wire), STR_C("LMB on the poles one after another hangs the conductor between them"), tool == 2,
	                   [this]() { power_choose_tool(2); });
	Buttons.back().description = STR_C(editor_commands::of(editor_commands::command::power_wire).description);
}

void editor_mode::geotools_tools(std::vector<tool_button> &Buttons)
{
	using enum geotools_page;
	Buttons.emplace_back(icon::orthophoto_settings, STR_C("External data"), nullptr, STR_C("The aerial photos and the terrain model from the internet: where the scenery lies, the download area, what's downloaded and how far it got"),
	                     m_geotools_page == external, [this]() { choose_geotools_page(external); });
	Buttons.emplace_back(icon::map_layers, STR_C("Map layers"), nullptr, STR_C("Maps shown on the ground: roads, tracks, forests, parcels, networks, old maps, the relief"), m_geotools_page == layers,
	                     [this]() { choose_geotools_page(layers); });
	Buttons.emplace_back(icon::map_insert, STR_C("Insert from the map"), nullptr, STR_C("Roads, forests, bushes and tracks laid from the map on the chunk under the camera or in an area drawn"), m_geotools_page == insert,
	                     [this]() { choose_geotools_page(insert); });
	Buttons.emplace_back(icon::field_photos, STR_C("Field photos"), nullptr, STR_C("The photos taken with a phone along the line, as pins where they were taken"), m_geotools_page == photos,
	                     [this]() { choose_geotools_page(photos); });
	Buttons.emplace_back(icon::green_strips, STR_C("Green strips"), nullptr, STR_C("The textures of the ground, the 3D grass and the bushes along a line, in zones from the edge of the track bed"), m_geotools_page == verge,
	                     [this]() { choose_geotools_page(verge); });
}

void editor_mode::surroundingsTools(std::vector<tool_button> &Buttons)
{
	struct mode
	{
		icon picture;
		char const *label;
		char const *key;
		nodebank_panel::edit_mode which;
		char const *description;
	};
	std::array<mode, 5> const modes{{
	    {icon::select, STR_C("Select"), "1", nodebank_panel::MODIFY,
	     STR_C("LMB selects a model, Shift+LMB adds another one to the selection. The gizmo moves, turns and scales what is selected, and its properties are on the right.")},
	    {icon::insert, STR_C("Insert"), "2", nodebank_panel::ADD,
	     STR_C("LMB puts the model chosen in the node bank where you click. The node bank opens at the bottom.")},
	    {icon::brush, STR_C("Brush"), "3", nodebank_panel::BRUSH,
	     STR_C("Puts models of the node bank on the ground, in the way chosen in the tool options. Single model: each LMB click puts one at the cross. Many models in a circle: dragged with LMB, it scatters them along the cursor's path, and one Ctrl+Z takes the whole stroke back. Many models along a line: LMB clicks the points of a line on the ground, Enter fills a band along it, Backspace takes the last point back and Esc drops the line.")},
	    {icon::area_fill, STR_C("Area fill"), "4", nodebank_panel::FILL,
	     STR_C("LMB adds the points of the outline of an area, which is then filled with the models of the node bank, spread over it as the tool options set.")},
	    {icon::copy_to_bank, STR_C("Copy to bank"), "5", nodebank_panel::COPY,
	     STR_C("LMB on a model in the scene copies it into the node bank, to be put down again elsewhere.")}}};
	for (auto const &entry : modes)
	{
		Buttons.emplace_back(entry.picture, entry.label, entry.key, nullptr, ui()->mode() == entry.which, [this, which = entry.which]() { choose_edit_mode(which); });
		Buttons.back().description = entry.description;
	}
	// the vegetation: the trees of TreeGenX, from the data of the trees of GUGiK (ZIELSKO) and the forest data, or by a brush
	Buttons.emplace_back(icon::grass, STR_C("Vegetation"), nullptr, nullptr, m_treegenx_open, [this]() { m_treegenx_open = !m_treegenx_open; }, true);
	Buttons.back().description = STR_C("The window of TreeGenX: the trees of the generator planted on the scenery where the trees of the data of GUGiK (ZIELSKO) stand, "
	                                   "with the species of the forest data and the kinds of place, or by a brush where the data don't reach");
}

void editor_mode::trackTools(std::vector<tool_button> &Buttons)
{
	auto const vehicle{m_track_tab == track_tab::lineside && m_vehicle.tab().open};
	auto const add = [&](track_tab const Tab, bool const Group) {
		auto const &modes{track_modes()};
		auto const found{std::ranges::find_if(modes, [&](track_mode const &Mode) { return Mode.tab == Tab; })};
		if (found == modes.end())
			return;
		// a tool chosen again gives way to the select one
		auto const chosen{(m_track_tab == Tab || (Tab == track_tab::straights && track_plan_tab())) && false == (Tab == track_tab::lineside && vehicle)};
		Buttons.emplace_back(found->picture, STR_C(found->label), found->key, STR_C(found->tooltip), chosen, [this, Tab, chosen]() {
			                   show_track_tab(chosen ? track_tab::path : Tab);
			                   // Posts opens on the posts, whichever part of the tab was left open
			                   if (Tab == track_tab::lineside && false == chosen)
				                   m_hekto.tab().expand = true;
		                   }, Group);
		Buttons.back().accent = family_colour(found->family);
	};
	// the tools of laying track first and the signals; the others behind More, shown while one of them is in use
	add(track_tab::path, false);
	add(track_tab::lay, false);
	add(track_tab::trace, false);
	add(track_tab::straights, false);
	add(track_tab::profile, false);
	add(track_tab::turnout, false);
	add(track_tab::parallel, false);
	add(track_tab::signals, true);
	// the photo the tracks are laid over, shown or hidden for the scenery, at hand
	auto const photo{m_orthophoto.enabled()};
	Buttons.emplace_back(icon::orthophoto, STR_C("Photo"), editor_commands::key_text(editor_commands::command::orthophoto), STR_C("The aerial photo of geoportal.gov.pl under the scenery, shown or hidden in this scenery"), photo,
	                   [this, photo]() { choose_orthophoto(false == photo); });
	Buttons.emplace_back(icon::more, STR_C("More"), nullptr, STR_C("The tools used now and then: stations, the km and the posts, the trainset, the profile, the checks"), false, nullptr, true);
	auto const first{Buttons.size()};
	// From data: the lines of a railway map designed by the norms and laid as tracks
	Buttons.emplace_back(icon::profile, STR_C("Railway map"), nullptr,
	                   STR_C("The lines of a railway map within the chunks round the camera designed by the norms and laid as tracks on the ground"), m_railmap->IsOpen(),
	                   [this]() { m_railmap->Toggle(); }, true);
	add(track_tab::kilometrage, false);
	add(track_tab::lineside, false);
	add(track_tab::turntable, false);
	add(track_tab::station, false);
	add(track_tab::station_signals, false);
	add(track_tab::line_block, false);
	add(track_tab::atp, false);
	Buttons.emplace_back(icon::vehicle, STR_C("Trainset"), nullptr, STR_C("A trainset on the selected track: written to the scenery on save, and to drive at once"), vehicle, [this, vehicle]() {
		                   show_track_tab(vehicle ? track_tab::path : track_tab::lineside);
		                   m_vehicle.tab().expand = false == vehicle;
	                   });
	Buttons.back().accent = family_colour(1);
	add(track_tab::speed, true);
	add(track_tab::joints, false);
	add(track_tab::norms, false);
	Buttons.emplace_back(icon::gauge, STR_C("Structure gauge"), nullptr, STR_C("Checks which models enter the structure gauge of the tracks and the clearance over the roads (skrajnia budowli)"), m_gauge.is_open(),
	                   [this]() { m_gauge.toggle(); });
	Buttons.back().accent = family_colour(2);
	for (auto index{first}; index < Buttons.size(); ++index)
		Buttons[index].listed = true;
}

void editor_mode::catenaryTools(std::vector<tool_button> &Buttons)
{
	// the pages of the catenary: poles with cantilevers, gantries, the wires of the chains
	auto const page{catenary_page()};
	Buttons.emplace_back(icon::catenary, STR_C("Poles"), nullptr, STR_C("Poles with cantilevers: LMB by a track places one (Ins: editing only), LMB on a pole selects it"), page == 0, [this]() { catenary_choose_page(0); });
	// the gantries and the semi-gantries on one page, switched in its panel (the user 2026-12-18)
	Buttons.emplace_back(icon::gantry, STR_C("Gantries"), nullptr, STR_C("Gantries and semi-gantries: masts and beams, the cantilevers on their drops and masts"), page == 1 || page == 4, [this]() { catenary_choose_page(catenary_gantry_page()); });
	Buttons.emplace_back(icon::anchor, STR_C("Anchors"), nullptr, STR_C("The anchors of the chain selected: at its ends (tensioning devices, fixed) and the middle anchor"), page == 5, [this]() { catenary_choose_page(5); });
	Buttons.emplace_back(icon::earthing, STR_C("Earthing"), nullptr, STR_C("Group earthing: the rope over the tops of the poles in sections of about 3 km (cards 0805-0807)"), page == 3, [this]() { catenary_choose_page(3); });
	Buttons.emplace_back(icon::wires, STR_C("Wires"), nullptr, STR_C("The chains: the type of the network, the wires, the spans between the poles"), page == 2, [this]() { catenary_choose_page(2); });
	Buttons.emplace_back(icon::power, STR_C("Power"), nullptr, STR_C("Substations and section cabins placed on the map, the section insulators and the disconnectors"), page == 6, [this]() { catenary_choose_page(6); });
	Buttons.emplace_back(icon::copy_to_bank, STR_C("Conversion"), nullptr, STR_C("The old catenary of the scenery (traction spans, tr/ pole includes) turned into the new one: the doubtful places listed, shown and chosen for"), page == 7, [this]() { catenary_choose_page(7); });
}

void editor_mode::roadTools(std::vector<tool_button> &Buttons)
{
	auto &tool{*roadTool};
	Buttons.emplace_back(icon::select, STR_C("Select"), nullptr, STR_C("LMB: a road piece, a junction, a point where pieces meet, a level crossing or a traffic point"), tool.Chosen() == 0, [&tool]() { tool.Choose(0); });
	Buttons.emplace_back(icon::road, STR_C("Build"), nullptr, STR_C("LMB: start a road, then each next point; on a loose end, the side of a road or a junction it's joined to them"), tool.Chosen() == 1, [&tool]() { tool.Choose(1); });
	Buttons.emplace_back(icon::place, STR_C("Place"), nullptr, STR_C("Level crossings, and the points where vehicles appear on the roads or are taken off them"), tool.Chosen() == 2, [&tool]() { tool.Choose(2); });
	if (tool.Chosen() == 2)
	{
		// what the place tool puts
		std::array const kinds = {STR_C("Level crossing"), STR_C("Spawn point"), STR_C("Removal point"), STR_C("Pedestrian crossing")};
		std::array const descriptions = {STR_C("LMB where a road crosses a track puts a level crossing there."),
		                                    STR_C("LMB on a road puts a point where the road vehicles appear and drive into the scenery."),
		                                    STR_C("LMB on a road puts a point where the road vehicles leave the scenery and are taken off it."),
		                                    STR_C("LMB on a road puts a pedestrian crossing across it.")};
		for (int index = 0; index < static_cast<int>(std::size(kinds)); ++index)
		{
			Buttons.emplace_back(icon::count, kinds[index], nullptr, nullptr, tool.PlacedKind() == index, [&tool, index]() { tool.ChoosePlaced(index); }, index == 0);
			Buttons.back().description = descriptions[index];
		}
	}
	Buttons.emplace_back(icon::road_profile, STR_C("Profile"), editor_commands::key_text(editor_commands::command::roads_profile), STR_C("The vertical profile of the selected road in a window of its own: its nodes dragged, levelled, given a grade or a vertical curve"),
	                   tool.ProfileShown(), [&tool]() { tool.ToggleProfile(); }, true);
	Buttons.emplace_back(icon::lanes, STR_C("Show lanes"), nullptr, STR_C("The lanes of the roads drawn as the paths the vehicles take"), tool.LanesShown(), [&tool]() { tool.ToggleLanes(); }, true);
}

void editor_mode::terrainTools(std::vector<tool_button> &Buttons)
{
	using terrain_tool = TerrainTool::ToolKind;
	// what the left button does on the terrain
	auto const choose = [this](terrain_tool const Tool) {
		return [this, Tool]() { terrainTool->Choose(Tool); };
	};
	auto const chosen = [this](terrain_tool const Tool) { return terrainTool->Chosen() == Tool; };
	Buttons.emplace_back(icon::select, STR_C("Select"), nullptr, STR_C("LMB picks the models, as in the surroundings"), chosen(terrain_tool::none), choose(terrain_tool::none));
	Buttons.emplace_back(icon::sculpt, STR_C("Sculpt"), nullptr, STR_C("LMB raises the terrain under the brush, Shift+LMB lowers it"), chosen(terrain_tool::sculpt), choose(terrain_tool::sculpt));
	Buttons.emplace_back(icon::smooth, STR_C("Smooth"), nullptr, STR_C("LMB evens the terrain out under the brush"), chosen(terrain_tool::smooth), choose(terrain_tool::smooth));
	Buttons.emplace_back(icon::terrain_level, STR_C("Level"), nullptr, STR_C("LMB leads the terrain under the brush to the target height, Ctrl+LMB takes the target height from what's under the cursor"),
	                   chosen(terrain_tool::level), choose(terrain_tool::level));
	Buttons.emplace_back(icon::terrain_paint, STR_C("Paint"), nullptr, STR_C("LMB paints the material chosen in the palette, Shift+LMB the first material of the palette, Alt+LMB picks the material under the cursor"), chosen(terrain_tool::paint), choose(terrain_tool::paint));
	Buttons.emplace_back(icon::grass, STR_C("Grass"), nullptr, STR_C("LMB grows the kind of grass chosen in the grass palette, Shift+LMB takes the grass away, Alt+LMB picks the kind under the cursor. "
	                                                                 "In the tool options the grass can be grown along a path instead"), chosen(terrain_tool::grass),
	                     choose(terrain_tool::grass));
	Buttons.emplace_back(icon::chunks, STR_C("Chunks"), nullptr, STR_C("LMB adds a chunk next to the clicked one, Shift+LMB removes it"), chosen(terrain_tool::chunks), choose(terrain_tool::chunks));
	Buttons.emplace_back(icon::terrain_water, STR_C("Water"), nullptr, STR_C("LMB adds a point of the outline of a body of water, Shift+LMB takes the last one back"), chosen(terrain_tool::water), choose(terrain_tool::water));
	Buttons.emplace_back(icon::terrain_fill, STR_C("Fill"), nullptr, STR_C("LMB adds a point of the outline of an area to fill with a material, Shift+LMB takes the last one back"), chosen(terrain_tool::fill),
	                   choose(terrain_tool::fill));
	Buttons.emplace_back(icon::terrain_fields, STR_C("Fields"), nullptr,
	                     STR_C("LMB adds a point of the outline of a field: a surface cut out of the terrain with a material of its own, the ground under it made wavy if wanted; "
	                           "Shift+LMB takes the last one back"),
	                     chosen(terrain_tool::fields), choose(terrain_tool::fields));
	Buttons.emplace_back(icon::hole, STR_C("Holes"), nullptr, STR_C("LMB cuts a hole in the terrain under the brush (portals of tunnels), Shift+LMB closes it"), chosen(terrain_tool::holes),
	                     choose(terrain_tool::holes));
	auto const orthophoto{m_orthophoto.enabled()};
	Buttons.emplace_back(icon::orthophoto, STR_C("Orthophoto"), nullptr, STR_C("Aerial imagery of geoportal.gov.pl under the scenery, laid out by the origin of the scenery"), orthophoto,
	                   [this, orthophoto]() { choose_orthophoto(false == orthophoto); }, true);
	auto const advanced{chosen(terrain_tool::spacing) || chosen(terrain_tool::restore)};
	Buttons.emplace_back(icon::more, terrain_tools_more() ? STR_C("Less") : STR_C("More"), nullptr, STR_C("Point spacing, restoring the terrain"), terrain_tools_more(),
	                   []() { terrain_tools_more() = false == terrain_tools_more(); }, true);
	if (false == terrain_tools_more() && false == advanced)
		return;
	Buttons.emplace_back(icon::count, STR_C("Point spacing"), nullptr, STR_C("LMB selects the clicked chunk, Ctrl+LMB adds one or takes it away; the tool options convert the point spacing of the selected"),
	                   chosen(terrain_tool::spacing), choose(terrain_tool::spacing), true);
	Buttons.emplace_back(icon::terrain_restore, STR_C("Restore terrain"), nullptr, STR_C("LMB takes back the touch-ups made over the tracks: the terrain returns to the shape the tracks give it"), chosen(terrain_tool::restore),
	                   choose(terrain_tool::restore));
}

void editor_mode::work_area_tools(std::vector<tool_button> &Buttons)
{
	using enum work_area;
	switch (current_work_area())
	{
	case surroundings:
		surroundingsTools(Buttons);
		break;
	case tracks:
		trackTools(Buttons);
		break;
	case catenary:
		catenaryTools(Buttons);
		break;
	case power:
		power_tools(Buttons);
		break;
	case geotools:
		geotools_tools(Buttons);
		break;
	case roads:
		roadTools(Buttons);
		break;
	case models:
		model_tools(Buttons);
		break;
	case terrain:
		terrainTools(Buttons);
		break;
	}
}

bool editor_mode::press_toolbar(std::string_view const Name)
{
	std::vector<tool_button> buttons;
	work_area_tools(buttons);
	auto const named = [Name](tool_button const &Button) { return (Button.key != nullptr && Name == Button.key) || Name == Button.label; };
	auto const found{std::ranges::find_if(buttons, named)};
	if (found == buttons.end() || false == found->enabled || false == static_cast<bool>(found->action))
		return false;
	found->action();
	return true;
}

void editor_mode::model_tools(std::vector<tool_button> &Buttons)
{
	using model_tool = eu07m_model_panel::tool;
	auto &panel{ui()->model_panel()};
	auto const add = [&Buttons, &panel](icon const Picture, char const *Label, char const *Tooltip, model_tool const Tool) {
		Buttons.emplace_back(Picture, Label, nullptr, Tooltip, panel.current_tool() == Tool, [&panel, Tool]() { panel.choose_tool(Tool); });
	};
	add(icon::light, STR_C("Lights"), STR_C("The light sources of the model: change them, add them by a click on the model"), model_tool::lights);
	if (panel.has_vehicle())
		add(icon::pantograph, STR_C("Vehicle parts"), STR_C("Pantographs up or down, lamps lit or off, couplers and hoses connected or not"), model_tool::parts);
	add(icon::parts_tree, STR_C("All parts"), STR_C("All the parts of the model as a tree, with a search by name"), model_tool::elements);
	auto const turning{panel.turning()};
	auto const animating{panel.Animating()};
	auto const pivoting{panel.Pivoting()};
	// the gizmo of the editor follows them while it moves the whole model
	Buttons.emplace_back(icon::translate, STR_C("Move"), nullptr, STR_C("The arrows in the view move the part picked"), (false == turning) && (false == animating) && (false == pivoting), [this, &panel]() {
		                   panel.set_turning(false);
		                   m_gizmo_op = gizmo_operation::translate;
	                   }, true);
	Buttons.emplace_back(icon::rotate, STR_C("Turn"), nullptr, STR_C("The rings in the view turn the part picked"), turning, [this, &panel]() {
		                   panel.set_turning(true);
		                   m_gizmo_op = gizmo_operation::rotate;
	                   });
	Buttons.emplace_back(icon::local_space, STR_C("Pivot"), nullptr, STR_C("The arrows in the view move the pivot of the part picked, the point it turns about in the game; the part stays where it is"), pivoting,
	                   [&panel]() { panel.SetPivoting(); });
	Buttons.emplace_back(icon::animation, STR_C("Animate"), nullptr, STR_C("Grab a part which moves in the game and drag it up or down to see how it moves; nothing of it goes into the file"), animating,
	                   [&panel]() { panel.SetAnimating(); });
	auto const whole{panel.moves_whole()};
	Buttons.emplace_back(icon::objects, STR_C("Whole model"), nullptr, STR_C("The gizmo moves or turns the whole model in the scenery, not its part; the change is one of the scenery, saved with it"), whole,
	                   [this, &panel, whole]() {
		                   panel.set_whole(false == whole);
		                   m_gizmo_op = panel.turning() ? gizmo_operation::rotate : gizmo_operation::translate;
	                   });
	Buttons.back().enabled = (dynamic_cast<TAnimModel *>(m_node) != nullptr);
	auto const marks{panel.marks_shown()};
	Buttons.emplace_back(icon::select, STR_C("Light marks"), nullptr, STR_C("The round marks of the light sources in the view; a click on one picks the light"), marks,
	                   [&panel, marks]() { panel.show_marks(false == marks); }, true);
}

void editor_mode::render_toolbar_caption(char const *Text)
{
	// as wide in both rows, so the buttons of the rows start one under the other. the rows are drawn with no spacing of items
	auto const margin{std::round(ImGui::GetFontSize() * 0.75f)};
	auto const width{std::max(ImGui::CalcTextSize(STR_C("Work modes")).x, ImGui::CalcTextSize(STR_C("Tools")).x) + 2.0f * margin};
	auto const position{ImGui::GetWindowPos()};
	auto const height{ImGui::GetWindowHeight()};
	auto *list{ImGui::GetWindowDrawList()};
	auto const text{ImGui::CalcTextSize(Text)};
	list->AddText(ImVec2(position.x + margin, std::round(position.y + (height - text.y) * 0.5f)), ImGui::GetColorU32(ImGuiCol_TextDisabled), Text);
	list->AddLine(ImVec2(position.x + width, position.y + height * 0.2f), ImVec2(position.x + width, position.y + height * 0.8f), ImGui::GetColorU32(ImGuiCol_Separator));
	ImGui::SetCursorScreenPos(position);
	ImGui::Dummy(ImVec2(width + margin * 0.5f, height));
	ImGui::SameLine(0.0f, 0.0f);
}

namespace
{

// the names of the tools next to their icons if there's room for them; if there isn't, the name of the chosen tool only, or none
enum class ToolNames
{
	all,
	chosen,
	none
};

// the sizes of the row of the tools
struct ToolRow
{
	float unit{scale()};
	float iconside{editor_icons::size()};
	float pad{7.0f * unit}; // inside the button, at its ends
	float spacing{5.0f * unit}; // between the icon and the name
	float gap{3.0f * unit};
	float groupgap{15.0f * unit};
	float rounding{3.0f * unit};
	float buttonheight;

	explicit ToolRow(float const ButtonHeight) : buttonheight{ButtonHeight} {}
	float width(tool_button const &Button, ToolNames const Names) const;
	float total(std::vector<tool_button> const &Buttons, ToolNames const Names) const;
};

bool toolNamed(tool_button const &Button, ToolNames const Names)
{
	return Button.picture == icon::count || Names == ToolNames::all || (Names == ToolNames::chosen && Button.chosen);
}

float ToolRow::width(tool_button const &Button, ToolNames const Names) const
{
	if (false == toolNamed(Button, Names))
		return std::max(buttonheight, iconside + pad);
	auto result{2.0f * pad + ImGui::CalcTextSize(Button.label).x};
	if (Button.picture != icon::count)
		result += iconside + spacing;
	return result;
}

float ToolRow::total(std::vector<tool_button> const &Buttons, ToolNames const Names) const
{
	auto result{0.0f};
	for (std::size_t index = 0; index < Buttons.size(); ++index)
	{
		auto before{Buttons[index].group ? groupgap : gap};
		if (index == 0)
			before = 0.0f;
		result += width(Buttons[index], Names) + before;
	}
	return result;
}

// the field of a button from Position to End, the chosen one standing out as the chosen field of work does
void drawToolField(ImDrawList *List, ToolRow const &Row, tool_button const &Button, ImVec2 const &Position, ImVec2 const &End, bool const Hovered)
{
	auto background{ImGui::GetColorU32(ImGuiCol_FrameBg)};
	if (Button.chosen)
		background = ImGui::GetColorU32(ImGuiCol_Header);
	else if (Hovered && Button.enabled)
		background = ImGui::GetColorU32(ImGuiCol_HeaderHovered);
	List->AddRectFilled(Position, End, background, Row.rounding);
	if (Button.chosen)
		List->AddRectFilled(ImVec2(Position.x, End.y - (Button.accent != 0 ? 3.0f : 2.0f) * Row.unit), End, Button.accent != 0 ? Button.accent : ImGui::GetColorU32(ImGuiCol_CheckMark), Row.rounding, ImDrawFlags_RoundCornersBottom);
	else if (Button.accent != 0)
		List->AddRectFilled(ImVec2(Position.x + Row.rounding, End.y - 1.0f * Row.unit), ImVec2(End.x - Row.rounding, End.y), (Button.accent & ~IM_COL32_A_MASK) | (IM_COL32(0, 0, 0, Hovered ? 200 : 90) & IM_COL32_A_MASK));
}

// the icon of a button and its name, or one of them
void drawToolFace(ImDrawList *List, ToolRow const &Row, tool_button const &Button, ImVec2 const &Position, ImVec2 const &Size, bool const Named, bool const Hovered)
{
	auto const strength{Button.chosen || Hovered ? 1.0f : 0.85f};
	auto const color{Button.enabled ? ImGui::GetColorU32(ImGuiCol_Text, strength) : ImGui::GetColorU32(ImGuiCol_TextDisabled)};
	auto const center{Position.y + Size.y * 0.5f};
	if (false == Named)
	{
		icon_or_letters(List, Button, ImVec2(Position.x + Size.x * 0.5f, center), color);
		return;
	}
	auto textx{Position.x + Row.pad};
	if (Button.picture != icon::count)
	{
		editor_icons::draw(List, Button.picture, ImVec2(textx + Row.iconside * 0.5f, center), Button.chosen && Button.accent != 0 ? Button.accent : color);
		textx += Row.iconside + Row.spacing;
	}
	List->AddText(ImVec2(textx, std::round(center - ImGui::GetFontSize() * 0.5f)), color, Button.label);
}

// one button of the row at the position given; clicked, it does what it's for
void renderToolButton(ToolRow const &Row, tool_button const &Button, int const Index, ImVec2 const &Position, ToolNames const Names)
{
	auto *list{ImGui::GetWindowDrawList()};
	auto const size{ImVec2(Row.width(Button, Names), Row.buttonheight)};
	ImGui::SetCursorScreenPos(Position);
	ImGui::PushID(Index);
	auto const clicked{ImGui::InvisibleButton("##tool", size)};
	ImGui::PopID();
	auto const hovered{ImGui::IsItemHovered()};
	drawToolField(list, Row, Button, Position, ImVec2(Position.x + size.x, Position.y + size.y), hovered);
	drawToolFace(list, Row, Button, Position, size, toolNamed(Button, Names), hovered);
	if (hovered)
		button_tooltip(Button);
	if (clicked && Button.enabled && Button.action)
		Button.action();
}

// whether the button opens the list of the tools used now and then
bool opensList(tool_button const &Button)
{
	return Button.picture == icon::more && false == static_cast<bool>(Button.action);
}

// the list under More: the tools with their icons and names
void renderToolList(std::vector<tool_button> const &Listed)
{
	// under the bar, not over the button which opened it
	ImGui::SetNextWindowPos(ImVec2(ImGui::GetMousePos().x, ImGui::GetWindowPos().y + ImGui::GetWindowHeight()), ImGuiCond_Appearing);
	if (false == ImGui::BeginPopup("##moretools"))
		return;
	auto const side{editor_icons::size()};
	auto const pad{std::round(ImGui::GetFontSize() * 0.5f)};
	for (auto const &button : Listed)
	{
		if (button.group && &button != &Listed.front())
			ImGui::Separator();
		auto const at{ImGui::GetCursorScreenPos()};
		auto const height{std::round(ImGui::GetFontSize() * 1.9f)};
		ImGui::PushID(button.label);
		auto const clicked{ImGui::Selectable("##tool", button.chosen, 0, ImVec2(side + ImGui::CalcTextSize(button.label).x + 3.0f * pad, height))};
		ImGui::PopID();
		if (ImGui::IsItemHovered())
			button_tooltip(button);
		auto *list{ImGui::GetWindowDrawList()};
		auto const middle{at.y + height * 0.5f};
		icon_or_letters(list, button, ImVec2(at.x + pad + side * 0.5f, middle), button.accent != 0 ? button.accent : ImGui::GetColorU32(ImGuiCol_Text));
		list->AddText(ImVec2(at.x + 2.0f * pad + side, std::round(middle - ImGui::GetFontSize() * 0.5f)), ImGui::GetColorU32(ImGuiCol_Text), button.label);
		if (clicked && button.action)
			button.action();
	}
	ImGui::EndPopup();
}

// the tools which are only in the list taken out of the row: what's left is the row
std::vector<tool_button> takeListed(std::vector<tool_button> &Buttons)
{
	std::vector<tool_button> listed;
	std::ranges::copy_if(Buttons, std::back_inserter(listed), &tool_button::listed);
	std::erase_if(Buttons, [](tool_button const &Button) { return Button.listed && false == Button.chosen; });
	return listed;
}

} // namespace

void editor_mode::render_toolbar_tools()
{
	render_toolbar_caption(STR_C("Tools"));
	std::vector<tool_button> buttons;
	buttons.reserve(24);
	work_area_tools(buttons);
	if (buttons.empty())
		return;
	auto const listed{takeListed(buttons)};

	auto const s{scale()};
	auto const margin{3.0f * s}; // over and under the buttons
	ToolRow const row{ImGui::GetWindowHeight() - 2.0f * margin};
	auto const left{ImGui::GetCursorScreenPos().x};
	auto const top{ImGui::GetWindowPos().y + margin};
	// undo and redo at the right end of the row, the tools before them
	auto const history_width{2.0f * row.buttonheight + row.gap};
	auto const history_left{ImGui::GetWindowPos().x + ImGui::GetWindowWidth() - 4.0f * s - history_width};
	auto const norms_width{current_work_area() == work_area::tracks ? setup_button_width(row.buttonheight) + row.groupgap : 0.0f};
	auto const right{history_left - row.groupgap - norms_width};
	auto shown{ToolNames::none};
	for (auto const option : {ToolNames::all, ToolNames::chosen})
		if (left + row.total(buttons, option) <= right)
		{
			shown = option;
			break;
		}

	auto x{left};
	for (std::size_t index = 0; index < buttons.size(); ++index)
	{
		auto const &button{buttons[index]};
		if (index > 0)
			x += button.group ? row.groupgap : row.gap;
		if (index > 0 && button.group)
			ImGui::GetWindowDrawList()->AddLine(ImVec2(std::round(x - row.groupgap * 0.5f), top + row.buttonheight * 0.15f), ImVec2(std::round(x - row.groupgap * 0.5f), top + row.buttonheight * 0.85f), ImGui::GetColorU32(ImGuiCol_Separator));
		// measured first: what the click does may change the button
		auto const width{row.width(button, shown)};
		renderToolButton(row, button, static_cast<int>(index), ImVec2(x, top), shown);
		if (opensList(button) && ImGui::IsItemClicked())
			ImGui::OpenPopup("##moretools");
		x += width;
	}
	if (norms_width > 0.0f)
	{
		ImGui::SetCursorScreenPos(ImVec2(history_left - norms_width, top));
		render_setup_button(row.buttonheight);
	}
	renderToolbarHistory(ImVec2(history_left, top), row.buttonheight, row.gap, row.rounding);
	// the row is drawn with no spacing of items, the list has the usual one
	ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(6.0f * s, 6.0f * s));
	renderToolList(listed);
	ImGui::PopStyleVar();
}

bool editor_mode::historyFree() const
{
	// not in the middle of a drag, it would go on from the state which was undone
	auto const dragging{m_track_gizmo_using || m_track_set_using || m_straights.dragging || m_extend.active || m_switch.placing || m_point_drag.active || m_handle_drag.active};
	return false == dragging && false == m_history_busy;
}

void editor_mode::renderToolbarHistory(ImVec2 const &Corner, float const Side, float const Gap, float const Rounding)
{
	// undo and redo, as Ctrl+Z and Ctrl+Y
	auto *list{ImGui::GetWindowDrawList()};
	for (int index = 0; index < 2; ++index)
	{
		auto const redo{index == 1};
		auto const steps{redo ? g_redo.size() : m_history.size()};
		auto const enabled{steps > 0 && historyFree()};
		ImVec2 const position{Corner.x + static_cast<float>(index) * (Side + Gap), Corner.y};
		ImVec2 const end{position.x + Side, position.y + Side};
		ImGui::SetCursorScreenPos(position);
		ImGui::PushID(redo ? "##redo" : "##undo");
		auto const clicked{ImGui::InvisibleButton("##history", ImVec2(Side, Side))};
		ImGui::PopID();
		auto const hovered{ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled)};
		list->AddRectFilled(position, end, hovered && enabled ? ImGui::GetColorU32(ImGuiCol_HeaderHovered) : ImGui::GetColorU32(ImGuiCol_FrameBg), Rounding);
		auto const strength{hovered ? 1.0f : 0.85f};
		auto const colour{enabled ? ImGui::GetColorU32(ImGuiCol_Text, strength) : ImGui::GetColorU32(ImGuiCol_TextDisabled, 0.6f)};
		// a hook of an arrow: back to the left for undo, on to the right for redo
		draw_history_arrow(list, ImVec2(position.x + Side * 0.5f, position.y + Side * 0.5f), Side * 0.22f, redo, colour);
		if (hovered)
			ImGui::SetTooltip("%s", (redo ? format(STR_C("Redo (Ctrl+Y): %zu steps"), steps) : format(STR_C("Undo (Ctrl+Z): %zu steps"), steps)).c_str());
		if (clicked && enabled)
		{
			if (redo)
				redo_last();
			else
				undo_last();
		}
	}
}

void editor_mode::render_capsule()
{
	render_mode_plate();
	ImGui::SameLine(0.0f, 6.0f * scale());
	render_capsule_tools();
	// undo and redo after a line
	auto const s{scale()};
	auto const side{42.0f * s};
	ImGui::SameLine(0.0f, 6.0f * s);
	auto const position{ImGui::GetCursorScreenPos()};
	ImGui::GetWindowDrawList()->AddLine(ImVec2(position.x, position.y + side * 0.25f), ImVec2(position.x, position.y + side * 0.75f), ImGui::GetColorU32(ImGuiCol_Separator), 1.0f * s);
	ImGui::Dummy(ImVec2(1.0f * s, side));
	ImGui::SameLine(0.0f, 6.0f * s);
	render_history_button(false, side);
	ImGui::SameLine(0.0f, 2.0f * s);
	render_history_button(true, side);
	if (current_work_area() != work_area::tracks)
		return;
	// what the tracks are drawn to, apart from the tools
	ImGui::SameLine(0.0f, 14.0f * s);
	render_setup_button(side);
}

void editor_mode::render_mode_plate()
{
	struct area
	{
		char const *label;
		work_area which;
		icon picture;
		char const *key;
		char const *description;
	};
	// the descriptions as those of the row of the work modes of the flat palettes, see render_workspaces()
	std::array<area, 8> const areas{{
	    {STR_C("Surroundings"), work_area::surroundings, icon::work_surroundings, editor_commands::key_text(editor_commands::command::area_surroundings), STR_C("Models around the line: select, insert, brush, area fill, copy to the node bank")},
	    {STR_C("Tracks"), work_area::tracks, icon::work_tracks, editor_commands::key_text(editor_commands::command::area_tracks), STR_C("Tracks and switches, signals, kilometrage and posts along the track, checks of the line")},
	    {STR_C("Roads"), work_area::roads, icon::work_roads, editor_commands::key_text(editor_commands::command::area_roads), STR_C("Roads and junctions, level crossings, the points where the traffic comes and goes")},
	    {STR_C("Terrain"), work_area::terrain, icon::work_terrain, editor_commands::key_text(editor_commands::command::area_terrain), STR_C("Heightmap terrain: chunks, sculpting, painting, water, orthophoto")},
	    {STR_C("Catenary"), work_area::catenary, icon::work_catenary, editor_commands::key_text(editor_commands::command::area_catenary), STR_C("The overhead catenary: poles with cantilevers, gantries, the wires of the chains")},
	    {STR_C("Models"), work_area::models, icon::work_models, editor_commands::key_text(editor_commands::command::area_models), STR_C("The models of the vehicles and of the scenery: their lights, the parts of a vehicle, moving and turning their parts")},
	    {STR_C("Power lines"), work_area::power, icon::work_power, editor_commands::key_text(editor_commands::command::area_power), STR_C("The power lines by their voltage: nN with the street lighting, SN, WN; their poles and conductors")},
	    {STR_C("GeoTools"), work_area::geotools, icon::work_geotools, editor_commands::key_text(editor_commands::command::area_geotools), STR_C("The maps and what is made from them: the layers of the map services, the roads, the forests and the tracks laid from the map, the photos taken in the field")},
	}};
	auto const s{scale()};
	auto const dark{EditorSettings.palette() == 3};
	auto const current{current_work_area()};
	auto const *chosen{&areas[0]};
	for (auto const &entry : areas)
		if (entry.which == current)
			chosen = &entry;
	// the plate in the colour of the mode: its icon, its name in the bold font, its key under it
	auto *font{ui_look::font_bold != nullptr ? ui_look::font_bold : ImGui::GetFont()};
	auto const fontsize{font->FontSize * font->Scale * ImGui::GetIO().FontGlobalScale};
	auto const name{font->CalcTextSizeA(fontsize, FLT_MAX, 0.0f, chosen->label)};
	auto const iconside{editor_icons::size()};
	auto const height{42.0f * s};
	auto const pad{11.0f * s};
	auto const width{pad + iconside + 9.0f * s + std::max(name.x, ImGui::CalcTextSize(chosen->key).x) + 10.0f * s + 10.0f * s + pad};
	auto const position{ImGui::GetCursorScreenPos()};
	if (ImGui::InvisibleButton("##modeplate", ImVec2(width, height)))
		ImGui::OpenPopup("##modes");
	auto const hovered{ImGui::IsItemHovered()};
	auto *list{ImGui::GetWindowDrawList()};
	auto const accent{work_area_colour(current, dark)};
	list->AddRectFilled(position, ImVec2(position.x + width, position.y + height), colour_of(accent, hovered ? 0.88f : 1.0f), 10.0f * s);
	auto const white{IM_COL32(255, 255, 255, 255)};
	auto const middle{position.y + height * 0.5f};
	editor_icons::draw(list, chosen->picture, ImVec2(position.x + pad + iconside * 0.5f, middle), white);
	auto const textx{position.x + pad + iconside + 9.0f * s};
	auto const keysize{ImGui::GetFontSize() * 0.85f};
	auto const top{middle - (fontsize + keysize) * 0.5f};
	list->AddText(font, fontsize, ImVec2(textx, top), white, chosen->label);
	if (ui_look::font_bold == nullptr)
		list->AddText(font, fontsize, ImVec2(textx + 1.0f, top), white, chosen->label);
	list->AddText(ImGui::GetFont(), keysize, ImVec2(textx, top + fontsize), IM_COL32(255, 255, 255, 200), chosen->key);
	// a chevron: the list of the modes opens from it
	auto const cx{position.x + width - pad - 4.0f * s};
	list->AddTriangleFilled(ImVec2(cx - 4.0f * s, middle - 2.0f * s), ImVec2(cx + 4.0f * s, middle - 2.0f * s), ImVec2(cx, middle + 3.0f * s), IM_COL32(255, 255, 255, 210));
	draw_download_mark(position, ImVec2(position.x + width, position.y + height));
	if (hovered)
		ImGui::SetTooltip("%s", STR_C("Work modes"));
	ui::rest_description(std::format("{}\n\n{}", chosen->description, STR_C("A click opens the list of the work modes; F2 to F6 switch to them at once.")), std::format("{}  [{}]", chosen->label, chosen->key),
	                     ui_look::font_bold);
	if (false == ImGui::BeginPopup("##modes"))
		return;
	ImGui::TextDisabled("%s", STR_C("Work modes"));
	for (auto const &entry : areas)
	{
		auto const row{ImGui::GetCursorScreenPos()};
		auto const rowheight{30.0f * s};
		auto const rowwidth{std::max(240.0f * s, ImGui::GetContentRegionAvail().x)};
		ImGui::PushID(static_cast<int>(entry.which));
		auto const picked{ImGui::Selectable("##mode", entry.which == current, 0, ImVec2(rowwidth, rowheight))};
		ui::rest_description(entry.description, std::format("{}  [{}]", entry.label, entry.key), ui_look::font_bold);
		ImGui::PopID();
		auto *popup{ImGui::GetWindowDrawList()};
		auto const square{26.0f * s};
		ImVec2 const squaremin{row.x + 2.0f * s, row.y + (rowheight - square) * 0.5f};
		popup->AddRectFilled(squaremin, ImVec2(squaremin.x + square, squaremin.y + square), colour_of(work_area_colour(entry.which, dark)), 8.0f * s);
		editor_icons::draw(popup, entry.picture, ImVec2(squaremin.x + square * 0.5f, squaremin.y + square * 0.5f), white);
		popup->AddText(ImVec2(squaremin.x + square + 10.0f * s, row.y + (rowheight - ImGui::GetFontSize()) * 0.5f), ImGui::GetColorU32(ImGuiCol_Text), entry.label);
		key_cap(popup, ImVec2(row.x + rowwidth - key_cap_width(entry.key) - 4.0f * s, row.y + rowheight * 0.5f), entry.key, ImGui::GetColorU32(ImGuiCol_TextDisabled));
		if (picked)
		{
			choose_work_area(entry.which);
			ImGui::CloseCurrentPopup();
		}
	}
	ImGui::EndPopup();
}

void editor_mode::render_capsule_tools()
{
	std::vector<tool_button> buttons;
	buttons.reserve(24);
	work_area_tools(buttons);
	auto const listed{takeListed(buttons)};
	auto const s{scale()};
	auto const accent{colour_of(work_area_colour(current_work_area(), EditorSettings.palette() == 3))};
	// in a window too narrow for all the tools in a row (the tracks with More at 1366 px) they go on in the next row, under the
	// plate of the mode. each row keeps the room of the undo and redo, which follow the last tool
	auto const height{42.0f * s};
	auto const *viewport{ImGui::GetMainViewport()};
	auto const rowend{viewport->WorkPos.x + viewport->WorkSize.x - capsule_history_room * s};
	for (std::size_t index = 0; index < buttons.size(); ++index)
	{
		auto const &button{buttons[index]};
		if (auto const gap{button.group ? 12.0f * s : 2.0f * s}; index > 0 && ImGui::GetItemRectMax().x + gap + capsule_button_width(button, height) <= rowend)
			ImGui::SameLine(0.0f, gap);
		// a tool of a family of its own (the kinds of track, the roads) keeps the colour it has in the flat toolbar
		if (capsule_button(button, static_cast<int>(index), button.accent != 0 ? button.accent : accent) && button.enabled)
		{
			if (button.action)
				button.action();
			else if (opensList(button))
				ImGui::OpenPopup("##moretools");
		}
	}
	renderToolList(listed);
}

void editor_mode::render_history_button(bool const Redo, float const Side)
{
	// as Ctrl+Z and Ctrl+Y
	auto const steps{Redo ? g_redo.size() : m_history.size()};
	auto const enabled{steps > 0 && historyFree()};
	auto const position{ImGui::GetCursorScreenPos()};
	auto const clicked{ImGui::InvisibleButton(Redo ? "##capsuleredo" : "##capsuleundo", ImVec2(Side, Side))};
	auto const hovered{ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled)};
	auto *list{ImGui::GetWindowDrawList()};
	if (hovered && enabled)
		list->AddRectFilled(position, ImVec2(position.x + Side, position.y + Side), ImGui::GetColorU32(ImGuiCol_FrameBg), 10.0f * scale());
	auto const strength{hovered ? 1.0f : 0.72f};
	auto const colour{enabled ? ImGui::GetColorU32(ImGuiCol_Text, strength) : ImGui::GetColorU32(ImGuiCol_TextDisabled, 0.6f)};
	draw_history_arrow(list, ImVec2(position.x + Side * 0.5f, position.y + Side * 0.5f), Side * 0.2f, Redo, colour);
	if (hovered)
		ImGui::SetTooltip("%s", (Redo ? format(STR_C("Redo (Ctrl+Y): %zu steps"), steps) : format(STR_C("Undo (Ctrl+Z): %zu steps"), steps)).c_str());
	// the same descriptions as those of the edit menu
	if (Redo)
		ui::rest_description(STR_C("Makes the change taken back with Ctrl+Z again, one by one, in the order they were taken back."), STR_C("Redo  [Ctrl+Y]"), ui_look::font_bold);
	else
		ui::rest_description(STR_C("Takes back the last change made in the editor, such as a move, an object added or deleted, or a change of the tracks or the terrain. Pressed again, it goes further back. Ctrl+Y makes a change taken back again."),
		                     STR_C("Undo  [Ctrl+Z]"), ui_look::font_bold);
	if (false == clicked || false == enabled)
		return;
	if (Redo)
		redo_last();
	else
		undo_last();
}

void editor_mode::render_viewport_gizmo()
{
	// the gizmo moves the models and the tracks; on the terrain the mouse is the brush's
	// in the tracks the row stays with the gizmo hidden, so it can be brought out with a click
	auto const tracks{ui()->mode() == nodebank_panel::TRACK};
	if ((false == tracks && false == m_gizmo_enabled) || current_work_area() == work_area::terrain || current_work_area() == work_area::models || (tracks && track_plan_tab()))
		return;
	auto const tooltip{STR_C("What the handles of the gizmo on the selection do when dragged; Ctrl held snaps the values")};
	auto const on{gizmo_shown()};
	auto const choose = [this](gizmo_operation const Operation) {
		m_gizmo_op = Operation;
		if (ui()->mode() == nodebank_panel::TRACK)
			m_track_gizmo_on = true;
	};
	std::vector<tool_button> buttons;
	if (tracks)
		buttons.emplace_back(icon::no_gizmo, STR_C("No gizmo"), nullptr, STR_C("The gizmo hidden: a track is changed by dragging its ends, and won't move nor bend by chance; its control vectors come out with the gizmo"), false == on, [this]() { m_track_gizmo_on = false; });
	buttons.emplace_back(icon::translate, STR_C("Translate"), editor_commands::key_text(editor_commands::command::gizmo_translate), tooltip, on && m_gizmo_op == gizmo_operation::translate, [choose]() { choose(gizmo_operation::translate); }, tracks);
	buttons.emplace_back(icon::rotate, STR_C("Rotate"), editor_commands::key_text(editor_commands::command::gizmo_rotate), tooltip, on && m_gizmo_op == gizmo_operation::rotate, [choose]() { choose(gizmo_operation::rotate); });
	buttons.emplace_back(icon::scale, STR_C("Scale"), editor_commands::key_text(editor_commands::command::gizmo_scale), tooltip, on && m_gizmo_op == gizmo_operation::scale, [choose]() { choose(gizmo_operation::scale); });
	// the gizmo always scales along the axes of the model
	buttons.emplace_back(icon::local_space, STR_C("Local space"), editor_commands::key_text(editor_commands::command::gizmo_local), STR_C("The handles along the axes of the selected model instead of the axes of the world"), on && (m_gizmo_local || m_gizmo_op == gizmo_operation::scale),
	                   [this]() { m_gizmo_local = !m_gizmo_local; }, true, on && m_gizmo_op != gizmo_operation::scale);
	// in a row at the top, in the middle
	auto const side{button_side()};
	auto const gap{2.0f * scale()};
	auto const groupgap{8.0f * scale()};
	auto const margin{8.0f * scale()};
	auto const pad{3.0f * scale()};
	float width{0.0f};
	for (auto const &button : buttons)
	{
		auto before{button.group ? groupgap : gap};
		if (&button == &buttons.front())
			before = 0.0f;
		width += side + before;
	}
	m_gizmo_right = std::round((editor_ui::view_min().x + editor_ui::view_max().x + width) * 0.5f) + pad;
	if (ImVec2 const origin{std::round((editor_ui::view_min().x + editor_ui::view_max().x - width) * 0.5f), editor_ui::view_min().y + margin}; begin_overlay("##viewportgizmo", ImVec2(origin.x - pad, origin.y - pad), ImVec2(width + 2.0f * pad, side + 2.0f * pad)))
	{
		ImGui::GetWindowDrawList()->AddRectFilled(ImVec2(origin.x - pad, origin.y - pad), ImVec2(origin.x + width + pad, origin.y + side + pad), IM_COL32(16, 18, 21, 140), 6.0f * scale());
		auto x{origin.x};
		for (std::size_t index = 0; index < buttons.size(); ++index)
		{
			if (buttons[index].group)
				x += groupgap - gap;
			icon_button(buttons[index], ImVec2(x, origin.y), static_cast<int>(index));
			x += side + gap;
		}
	}
	ImGui::End();
}

namespace
{

// an end of an axis of the world as the camera sees it
struct view_axis_end
{
	int axis{0};
	bool positive{false};
	glm::vec3 seen{0.0f};
};

// the ends of the axes, the farther ones first, the nearer ones over them
std::array<view_axis_end, 6> view_axis_ends(glm::mat3 const &View)
{
	std::array<view_axis_end, 6> ends;
	for (int axis = 0; axis < 3; ++axis)
	{
		glm::vec3 direction{0.0f};
		direction[axis] = 1.0f;
		auto const seen{View * direction};
		ends[axis * 2] = {axis, true, seen};
		ends[axis * 2 + 1] = {axis, false, -seen};
	}
	std::ranges::sort(ends, [](view_axis_end const &Left, view_axis_end const &Right) { return Left.seen.z < Right.seen.z; });
	return ends;
}

// the place of the end of an axis on the screen
ImVec2 view_axis_place(view_axis_end const &End, ImVec2 const &Center, float const Reach)
{
	return {Center.x + End.seen.x * Reach, Center.y - End.seen.y * Reach};
}

// the end of an axis under the mouse, the nearest one, as it's drawn over the others; null for none
view_axis_end const *pointed_view_axis_end(std::array<view_axis_end, 6> const &Ends, ImVec2 const &Center, float const Reach, float const Scale)
{
	view_axis_end const *pointed{nullptr};
	auto const mouse{ImGui::GetIO().MousePos};
	for (auto const &entry : Ends)
	{
		auto const at{view_axis_place(entry, Center, Reach)};
		auto const dot{(entry.positive ? 8.0f : 6.0f) * Scale};
		if ((mouse.x - at.x) * (mouse.x - at.x) + (mouse.y - at.y) * (mouse.y - at.y) <= (dot + 2.0f * Scale) * (dot + 2.0f * Scale))
			pointed = &entry;
	}
	return pointed;
}

// the end of an axis at its place, in the scale of the ui, ringed when it's the one pointed at
void draw_view_axis_end(ImDrawList *List, view_axis_end const &End, ImVec2 const &Center, ImVec2 const &At, char const *Name, float const Scale, bool const Pointed)
{
	std::array const colors{IM_COL32(230, 70, 80, 255), IM_COL32(130, 200, 40, 255), IM_COL32(60, 135, 235, 255)};
	auto const color{colors[End.axis]};
	if (End.positive)
	{
		List->AddLine(Center, At, color, 2.0f * Scale);
		List->AddCircleFilled(At, 8.0f * Scale, color, 24);
		auto const text{ImGui::CalcTextSize(Name)};
		List->AddText(ImVec2(At.x - text.x * 0.5f, At.y - text.y * 0.5f), IM_COL32(20, 20, 20, 255), Name);
	}
	else
	{
		List->AddCircleFilled(At, 6.0f * Scale, (color & ~IM_COL32_A_MASK) | IM_COL32(0, 0, 0, 90), 24);
		List->AddCircle(At, 6.0f * Scale, color, 24, 1.5f * Scale);
	}
	if (Pointed)
		List->AddCircle(At, (End.positive ? 9.5f : 7.5f) * Scale, IM_COL32(255, 255, 255, 255), 24, 1.5f * Scale);
}

} // namespace

void editor_mode::render_view_axes()
{
	// the axes of the world as the camera sees them, as in blender: a click on one looks along it
	auto const s{scale()};
	auto const radius{40.0f * s};
	auto const margin{8.0f * s};
	auto const side{button_side()};
	auto const size{2.0f * radius};
	if (ImVec2 const origin{editor_ui::view_max().x - margin - size, editor_ui::view_min().y + margin}; begin_overlay("##viewaxes", origin, ImVec2(size, size + 6.0f * s + side)))
	{
		auto *list{ImGui::GetWindowDrawList()};
		ImVec2 const center{origin.x + radius, origin.y + radius};
		ImGui::SetCursorScreenPos(origin);
		ImGui::InvisibleButton("##axes", ImVec2(size, size));
		auto const hovered{ImGui::IsItemHovered()};
		auto const clicked{ImGui::IsItemClicked(ImGuiMouseButton_Left)};
		if (hovered)
			list->AddCircleFilled(center, radius, IM_COL32(255, 255, 255, 28), 48);
		// the view matrix is of the camera turned only, the axes go through it as they are
		glm::mat3 const view{GfxRenderer->Camera_View_Matrix()};
		auto const ends{view_axis_ends(view)};
		std::array const names{"X", "Y", "Z"};
		auto const reach{radius - 10.0f * s};
		auto const *pointed{hovered ? pointed_view_axis_end(ends, center, reach, s) : nullptr};
		for (auto const &entry : ends)
			draw_view_axis_end(list, entry, center, view_axis_place(entry, center, reach), names[entry.axis], s, &entry == pointed);
		if (pointed != nullptr)
		{
			ImGui::SetTooltip(STR_C("Look along %s%s; from over the scenery it's the top view"), pointed->positive ? "-" : "+", names[pointed->axis]);
			if (clicked)
				look_along_axis(pointed->axis, pointed->positive);
		}
		// the top view, under the axes
		tool_button const ortho{Global.EditorOrtho ? icon::ortho : icon::perspective,
		                        STR_C("Top view, orthographic"),
		                        "O",
		                        STR_C("The view straight down without perspective, as on a map; again for the camera as it was"),
		                        Global.EditorOrtho,
		                        [this]() { toggle_ortho(); }};
		icon_button(ortho, ImVec2(std::round(center.x - side * 0.5f), origin.y + size + 6.0f * s), 0);
	}
	ImGui::End();
}

void editor_mode::look_along_axis(int const Axis, bool const Positive)
{
	m_focus_active = false;
	if (Axis == 1)
	{
		if (Positive)
		{
			// from over the scenery: the top view
			if (false == Global.EditorOrtho)
				toggle_ortho();
			return;
		}
		if (Global.EditorOrtho)
			toggle_ortho();
		Camera.Angle.x = 0.5f * std::numbers::pi_v<float>;
		Camera.Angle.z = 0.0;
		return;
	}
	if (Global.EditorOrtho)
		toggle_ortho();
	// from the side of the axis the camera's on, towards the other one; the yaw as the camera works it out of where it looks
	glm::dvec3 where{0.0};
	where[Axis] = Positive ? -1.0 : 1.0;
	Camera.Angle.y = static_cast<float>(std::atan2(-where.x, -where.z));
	Camera.Angle.x = 0.0;
	Camera.Angle.z = 0.0;
}
