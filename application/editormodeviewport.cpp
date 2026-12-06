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
#include "application/editoruilayer.h"
#include "application/editormodeshared.h"
#include "editor/editorFormat.hpp"
#include "editor/editorIcons.hpp"
#include "editor/editorSettings.hpp"
#include "rendering/renderer.h"
#include "utilities/Globals.h"
#include "utilities/translation.h"
#include "imgui/imgui.h"
#include "application/uidescription.h"

#include <algorithm>
#include <array>
#include <cfloat>
#include <cmath>
#include <format>
#include <functional>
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
	// a slider of the value 0..1 in its place, its label and the value in per cent in it: the action applies the value as it's
	// dragged, Done once it's let go
	float *value{nullptr};
	std::function<void()> done;
	char const *description{nullptr}; // how the tool works, shown once the cursor has rested on it; nullptr: the tooltip is shown then
};

namespace
{
// how a tool of the surroundings works, shown once the cursor has rested on it in the capsule
char const *surroundings_description(nodebank_panel::edit_mode const Mode)
{
	switch (Mode)
	{
	case nodebank_panel::ADD:
		return STR_C("LMB puts the model chosen in the node bank where you click. The node bank opens at the bottom.");
	case nodebank_panel::BRUSH:
		return STR_C("Dragged with LMB, it scatters the models chosen in the node bank over the ground, as the tool options set.");
	case nodebank_panel::FILL:
		return STR_C("LMB adds the points of the outline of an area, which is then filled with the models of the node bank, spread over it as the tool options set.");
	case nodebank_panel::COPY:
		return STR_C("LMB on a model in the scene copies it into the node bank, to be put down again elsewhere.");
	default:
		return STR_C("LMB selects a model, Shift+LMB adds another one to the selection. The gizmo moves, turns and scales what is selected, and its properties are on the right.");
	}
}


using editor_icons::icon;
using tool_button = editor_tool_button;

float scale()
{
	return std::max(1.0f, Global.ui_scale);
}

bool terrain_tools_more{false};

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
		ui::rest_description(Button.description, title, ui_layer::font_bold);
}

// a hook of an arrow: back to the left for undo, on to the right for redo, R its size from the centre
void draw_history_arrow(ImDrawList *List, ImVec2 const &Centre, float const R, bool const Redo, ImU32 const Colour)
{
	auto const s{scale()};
	auto const direction{Redo ? -1.0f : 1.0f};
	ImVec2 const from{Centre.x + direction * R, Centre.y + R * 0.9f};
	ImVec2 const to{Centre.x - direction * R * 0.2f, Centre.y - R * 0.55f};
	List->AddBezierCubic(from, ImVec2(Centre.x + direction * R * 1.6f, Centre.y + R * 0.2f), ImVec2(Centre.x + direction * R * 1.2f, Centre.y - R * 0.6f), to, Colour, 1.8f * s);
	List->AddLine(to, ImVec2(to.x - direction * R * 0.9f, to.y), Colour, 1.8f * s);
	List->AddTriangleFilled(ImVec2(to.x - direction * R * 1.45f, to.y), ImVec2(to.x - direction * R * 0.75f, to.y - R * 0.5f), ImVec2(to.x - direction * R * 0.75f, to.y + R * 0.5f), Colour);
}

ImU32 colour_of(int const Rgb, float const Alpha = 1.0f)
{
	return IM_COL32((Rgb >> 16) & 0xff, (Rgb >> 8) & 0xff, Rgb & 0xff, static_cast<int>(std::lround(Alpha * 255.0f)));
}

// a key of the keyboard as a small cap with its name, its left edge at the point, centred on its line; returns its width
float key_cap(ImDrawList *List, ImVec2 const &Position, char const *Key, ImU32 const Colour)
{
	auto const s{scale()};
	auto const text{ImGui::CalcTextSize(Key)};
	auto const padx{4.0f * s};
	auto const pady{1.0f * s};
	ImVec2 const min{Position.x, Position.y - text.y * 0.5f - pady};
	ImVec2 const max{Position.x + text.x + 2.0f * padx, Position.y + text.y * 0.5f + pady + 1.0f * s};
	List->AddRect(min, max, (Colour & ~IM_COL32_A_MASK) | IM_COL32(0, 0, 0, 90), 4.0f * s, 0, 1.0f * s);
	List->AddText(ImVec2(min.x + padx, min.y + pady), Colour, Key);
	return max.x - min.x;
}

float key_cap_width(char const *Key)
{
	return ImGui::CalcTextSize(Key).x + 8.0f * scale();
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
	auto const background{Button.chosen                 ? ImGui::GetColorU32(ImGuiCol_ButtonActive) :
	                      hovered && Button.enabled ? ImGui::GetColorU32(ImGuiCol_ButtonHovered) :
	                                                    IM_COL32(24, 26, 30, 200)};
	list->AddRectFilled(Position, end, background, rounding);
	if (Button.chosen)
		list->AddRect(Position, end, ImGui::GetColorU32(ImGuiCol_CheckMark), rounding, 0, 1.5f * scale());
	auto const color{Button.enabled ? (Button.chosen || hovered ? IM_COL32(255, 255, 255, 255) : IM_COL32(215, 220, 225, 235)) : IM_COL32(150, 150, 150, 110)};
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
		ui::rest_description(description, title, ui_layer::font_bold);
	return clicked;
}

} // namespace

void editor_mode::render_viewport_overlays()
{
	auto const width{editor_ui::view_max().x - editor_ui::view_min().x};
	auto const height{editor_ui::view_max().y - editor_ui::view_min().y};
	// a view squeezed between the docks has no room for them
	if (width < 8.0f * button_side() || height < 6.0f * button_side())
		return;
	render_viewport_gizmo();
	render_view_axes();
}

void editor_mode::power_tools(std::vector<tool_button> &Buttons)
{
	// the pages by the voltage, then the tools of the page
	auto const page{power_page()};
	Buttons.emplace_back(icon::power_low, STR_C("nN"), nullptr, STR_C("Low voltage (0.4 kV): the lines of the insulated bundles and the street lighting, their poles and conductors"), page == 0,
	                     [this]() { power_choose_page(0); });
	Buttons.emplace_back(icon::power_medium, STR_C("SN"), nullptr, STR_C("Medium voltage (15 to 30 kV): no tools yet"), page == 1, [this]() { power_choose_page(1); });
	Buttons.emplace_back(icon::power_high, STR_C("WN"), nullptr, STR_C("High voltage (110 kV and over): no tools yet"), page == 2, [this]() { power_choose_page(2); });
	if (page != 0)
		return;
	auto const tool{power_tool_index()};
	Buttons.push_back({icon::select, STR_C("Select"), nullptr, STR_C("LMB picks a pole or a line: its settings in the inspector, Del deletes it"), tool == 0, [this]() { power_choose_tool(0); }, true});
	Buttons.push_back({icon::power_pole, STR_C("Pole"), editor_commands::key_text(editor_commands::command::power_pole), STR_C("LMB on the ground puts a pole down; with the conductor carried on, the line runs on to it"), tool == 1,
	                   [this]() { power_choose_tool(1); }});
	Buttons.back().description = STR_C(editor_commands::of(editor_commands::command::power_pole).description);
	Buttons.push_back({icon::power_wire, STR_C("Conductor"), editor_commands::key_text(editor_commands::command::power_wire), STR_C("LMB on the poles one after another hangs the conductor between them"), tool == 2,
	                   [this]() { power_choose_tool(2); }});
	Buttons.back().description = STR_C(editor_commands::of(editor_commands::command::power_wire).description);
}

void editor_mode::work_area_tools(std::vector<tool_button> &Buttons)
{
	switch (current_work_area())
	{
	case work_area::surroundings:
		for (auto const which : {nodebank_panel::MODIFY, nodebank_panel::ADD, nodebank_panel::BRUSH, nodebank_panel::FILL, nodebank_panel::COPY})
		{
			auto const &tool{surroundings_tool(which)};
			Buttons.push_back({tool.picture, STR_C(tool.label), tool.key, STR_C(tool.tooltip), ui()->mode() == which, [this, which]() { choose_edit_mode(which); }});
			Buttons.back().description = surroundings_description(which);
		}
		break;
	case work_area::tracks:
	{
		auto const vehicle{m_track_tab == track_tab::lineside && m_vehicle.tab().open};
		auto const add = [&](track_tab const Tab, bool const Group) {
			auto const &modes{track_modes()};
			auto const found{std::find_if(modes.begin(), modes.end(), [&](track_mode const &Mode) { return Mode.tab == Tab; })};
			if (found == modes.end())
				return;
			// a tool chosen again gives way to the select one
			auto const chosen{(m_track_tab == Tab || (Tab == track_tab::straights && track_plan_tab())) && false == (Tab == track_tab::lineside && vehicle)};
			Buttons.push_back({found->picture, STR_C(found->label), found->key, STR_C(found->tooltip), chosen, [this, Tab, chosen]() {
				                   show_track_tab(chosen ? track_tab::path : Tab);
				                   // Posts opens on the posts, whichever part of the tab was left open
				                   if (Tab == track_tab::lineside && false == chosen)
					                   m_hekto.tab().expand = true;
			                   }, Group});
			Buttons.back().accent = family_colour(found->family);
		};
		// the tools of laying track first, then the signals, the km and the posts a plain line needs; the others behind More, shown while one of them is in use
		add(track_tab::path, false);
		add(track_tab::lay, false);
		add(track_tab::straights, false);
		add(track_tab::turnout, false);
		add(track_tab::parallel, false);
		add(track_tab::signals, true);
		add(track_tab::kilometrage, false);
		add(track_tab::lineside, false);
		// the photo the tracks are laid over: shown or hidden for the scenery (~), and how much it covers, at hand
		auto const photo{m_orthophoto.enabled()};
		Buttons.push_back({icon::orthophoto, STR_C("Photo"), editor_commands::key_text(editor_commands::command::orthophoto), STR_C("The aerial photo of geoportal.gov.pl under the scenery, shown or hidden in this scenery"), photo,
		                   [this, photo]() { choose_orthophoto(false == photo); }, true});
		if (photo && false == m_orthophoto.settings().in_scene)
		{
			static float opacity{0.6f};
			opacity = m_orthophoto.settings().opacity;
			Buttons.push_back({icon::count, STR_C("Opacity"), nullptr, STR_C("How much the photo covers the scenery under it"), false, [this]() {
				                   auto config{m_orthophoto.settings()};
				                   config.opacity = opacity;
				                   m_orthophoto.settings(config);
			                   }});
			Buttons.back().value = &opacity;
			Buttons.back().done = [this]() { save_orthophoto_settings(); };
		}
		auto const advanced{m_track_tab == track_tab::turntable || srk_tab() || vehicle || m_track_tab == track_tab::profile || m_track_tab == track_tab::speed || m_track_tab == track_tab::joints || m_track_tab == track_tab::norms || m_gauge.is_open()};
		auto const more{EditorSettings.track_tools_more()};
		Buttons.push_back({icon::more, more ? STR_C("Less") : STR_C("More"), nullptr, STR_C("Turntable, stations and their signals, line block, trainset, profile, speed, joints, gauge"), more, [more]() {
			                   EditorSettings.track_tools_more(false == more);
			                   EditorSettings.save();
		                   }, true});
		if (false == more && false == advanced)
			break;
		add(track_tab::turntable, true);
		add(track_tab::station, false);
		add(track_tab::station_signals, false);
		add(track_tab::line_block, false);
		Buttons.push_back({icon::vehicle, STR_C("Trainset"), nullptr, STR_C("A trainset on the selected track: written to the scenery on save, and to drive at once"), vehicle, [this, vehicle]() {
			                   show_track_tab(vehicle ? track_tab::path : track_tab::lineside);
			                   m_vehicle.tab().expand = false == vehicle;
		                   }});
		Buttons.back().accent = family_colour(1);
		add(track_tab::profile, true);
		add(track_tab::speed, false);
		add(track_tab::joints, false);
		add(track_tab::norms, false);
		Buttons.push_back({icon::gauge, STR_C("Structure gauge"), nullptr, STR_C("Checks which models enter the structure gauge of the tracks and the clearance over the roads (skrajnia budowli)"), m_gauge.is_open(),
		                   [this]() { m_gauge.toggle(); }});
		Buttons.back().accent = family_colour(2);
		break;
	}
	case work_area::catenary:
	{
		// the pages of the catenary: poles with cantilevers, gantries, the wires of the chains
		auto const page{catenary_page()};
		Buttons.emplace_back(icon::catenary, STR_C("Poles"), nullptr, STR_C("Poles with cantilevers: LMB by a track places one, LMB on a pole selects it"), page == 0, [this]() { catenary_choose_page(0); });
		Buttons.emplace_back(icon::gantry, STR_C("Gantries"), nullptr, STR_C("Gantries: masts and beams, the cantilevers on their drops and masts"), page == 1, [this]() { catenary_choose_page(1); });
		Buttons.emplace_back(icon::wires, STR_C("Wires"), nullptr, STR_C("The chains: the type of the network, the wires, the spans between the poles"), page == 2, [this]() { catenary_choose_page(2); });
		break;
	}
	case work_area::power:
		power_tools(Buttons);
		break;
	case work_area::roads:
	{
		auto &tool{m_roadtool};
		for (int index = 0; index < 3; ++index)
		{
			auto const entry{road_tool_entry(index)};
			Buttons.push_back({entry.picture, STR_C(entry.label), entry.key, STR_C(entry.tooltip), tool.tool == index, [this, index]() { road_choose_tool(index); }});
		}
		if (tool.tool == 2)
		{
			// what the place tool puts
			char const *const kinds[] = {STR_C("Level crossing"), STR_C("Spawn point"), STR_C("Removal point"), STR_C("Pedestrian crossing")};
			char const *const descriptions[] = {STR_C("LMB where a road crosses a track puts a level crossing there."),
			                                    STR_C("LMB on a road puts a point where the road vehicles appear and drive into the scenery."),
			                                    STR_C("LMB on a road puts a point where the road vehicles leave the scenery and are taken off it."),
			                                    STR_C("LMB on a road puts a pedestrian crossing across it.")};
			for (int index = 0; index < static_cast<int>(std::size(kinds)); ++index)
			{
				Buttons.push_back({icon::count, kinds[index], nullptr, nullptr, tool.placekind == index, [&tool, index]() { tool.placekind = index; }, index == 0});
				Buttons.back().description = descriptions[index];
			}
		}
		Buttons.push_back({icon::road_profile, STR_C("Profile"), editor_commands::key_text(editor_commands::command::roads_profile), STR_C("The vertical profile of the selected road in a window of its own: its nodes dragged, levelled, given a grade or a vertical curve"),
		                   m_road_profile.open, [this]() { road_profile_window_toggle(); }, true});
		Buttons.push_back({icon::lanes, STR_C("Show lanes"), nullptr, STR_C("The lanes of the roads drawn as the paths the vehicles take"), tool.lanes, [&tool]() { tool.lanes = !tool.lanes; }, true});
		break;
	}
	case work_area::terrain:
	{
		// what the left button does on the terrain
		// another tool than the fields: the field picked with "Outline it again" no longer waits for its outline, which the fill can use up
		auto const choose = [this](terrain_tool const Tool) {
			return [this, Tool]() {
				if (Tool != terrain_tool::fields)
					m_patch_reoutline.clear();
				m_terrain_tool = Tool;
			};
		};
		auto const chosen = [this](terrain_tool const Tool) { return m_terrain_tool == Tool; };
		Buttons.push_back({icon::select, STR_C("Select"), nullptr, STR_C("LMB picks the models, as in the surroundings"), chosen(terrain_tool::none), choose(terrain_tool::none)});
		Buttons.push_back({icon::sculpt, STR_C("Sculpt"), nullptr, STR_C("LMB raises the terrain under the brush, Shift+LMB lowers it"), chosen(terrain_tool::sculpt), choose(terrain_tool::sculpt)});
		Buttons.push_back({icon::smooth, STR_C("Smooth"), nullptr, STR_C("LMB evens the terrain out under the brush"), chosen(terrain_tool::smooth), choose(terrain_tool::smooth)});
		Buttons.push_back({icon::terrain_level, STR_C("Level"), nullptr, STR_C("LMB leads the terrain under the brush to the target height, Ctrl+LMB takes the target height from what's under the cursor"),
		                   chosen(terrain_tool::level), choose(terrain_tool::level)});
		Buttons.push_back({icon::terrain_paint, STR_C("Paint"), nullptr, STR_C("LMB paints the material chosen in the palette, Shift+LMB the first material of the palette"), chosen(terrain_tool::paint), choose(terrain_tool::paint)});
		Buttons.emplace_back(icon::grass, STR_C("Grass"), nullptr, STR_C("LMB grows the kind of grass chosen in the grass palette, Shift+LMB takes the grass away"), chosen(terrain_tool::grass),
		                     choose(terrain_tool::grass));
		Buttons.push_back({icon::chunks, STR_C("Chunks"), nullptr, STR_C("LMB adds a chunk next to the clicked one, Shift+LMB removes it"), chosen(terrain_tool::chunks), choose(terrain_tool::chunks)});
		Buttons.push_back({icon::terrain_water, STR_C("Water"), nullptr, STR_C("LMB adds a point of the outline of a body of water, Shift+LMB takes the last one back"), chosen(terrain_tool::water), choose(terrain_tool::water)});
		Buttons.push_back({icon::terrain_fill, STR_C("Fill"), nullptr, STR_C("LMB adds a point of the outline of an area to fill with a material, Shift+LMB takes the last one back"), chosen(terrain_tool::fill),
		                   choose(terrain_tool::fill)});
		Buttons.emplace_back(icon::terrain_fields, STR_C("Fields"), nullptr,
		                     STR_C("LMB adds a point of the outline of a field: a surface cut out of the terrain with a material of its own, the ground under it made wavy if wanted; "
		                           "Shift+LMB takes the last one back"),
		                     chosen(terrain_tool::fields), choose(terrain_tool::fields));
		Buttons.emplace_back(icon::hole, STR_C("Holes"), nullptr, STR_C("LMB cuts a hole in the terrain under the brush (portals of tunnels), Shift+LMB closes it"), chosen(terrain_tool::holes),
		                     choose(terrain_tool::holes));
		auto const orthophoto{m_orthophoto.enabled()};
		Buttons.push_back({icon::orthophoto, STR_C("Orthophoto"), nullptr, STR_C("Aerial imagery of geoportal.gov.pl under the scenery, laid out by the origin of the scenery"), orthophoto,
		                   [this, orthophoto]() { choose_orthophoto(false == orthophoto); }, true});
		auto const advanced{m_terrain_tool == terrain_tool::spacing || m_terrain_tool == terrain_tool::restore || orthophoto_settings_open()};
		Buttons.push_back({icon::more, terrain_tools_more ? STR_C("Less") : STR_C("More"), nullptr, STR_C("Point spacing, restoring the terrain, orthophoto settings"), terrain_tools_more,
		                   []() { terrain_tools_more = false == terrain_tools_more; }, true});
		if (false == terrain_tools_more && false == advanced)
			break;
		Buttons.push_back({icon::count, STR_C("Point spacing"), nullptr, STR_C("LMB selects the clicked chunk, Ctrl+LMB adds one or takes it away; the tool options convert the point spacing of the selected"),
		                   chosen(terrain_tool::spacing), choose(terrain_tool::spacing), true});
		Buttons.push_back({icon::terrain_restore, STR_C("Restore terrain"), nullptr, STR_C("LMB takes back the touch-ups made over the tracks: the terrain returns to the shape the tracks give it"), chosen(terrain_tool::restore),
		                   choose(terrain_tool::restore)});
		// in a window of their own, the button opens it and closes it
		Buttons.push_back({icon::count, STR_C("Orthophoto settings..."), nullptr, nullptr, m_orthophoto_window, [this]() { m_orthophoto_window = !m_orthophoto_window; }});
		Buttons.back().description = STR_C("Opens the window of the settings of the orthophoto, and closes it.");
		break;
	}
	}
}

bool editor_mode::press_toolbar(std::string const &Name)
{
	std::vector<tool_button> buttons;
	work_area_tools(buttons);
	for (auto const &button : buttons)
		if ((button.key != nullptr && Name == button.key) || Name == button.label)
		{
			if (false == button.enabled || false == static_cast<bool>(button.action))
				return false;
			button.action();
			return true;
		}
	return false;
}

editor_mode::section_tool const &editor_mode::surroundings_tool(nodebank_panel::edit_mode const Mode)
{
	// in the order of the edit modes: select, copy to bank, insert, brush, area fill
	static std::array<section_tool, 5> const tools{{
	    {icon::select,
	     STRN("Select"),
	     editor_commands::key_text(editor_commands::command::surroundings_select),
	     STRN("Picks the models of the scenery: their properties show in the inspector, the gizmo moves them"),
	     {{"LMB on a model", "selects it"},
	      {"Shift+LMB", "adds a model to the selection, or takes it out"},
	      {editor_commands::key_text(editor_commands::command::fly_to), "flies to the selected"},
	      {editor_commands::key_text(editor_commands::command::drop_to_ground), "drops the selected onto the ground"},
	      {"Del", "deletes the selected"},
	      {"Ctrl+C", "copies the selected, Ctrl+V pastes them at the cursor"},
	      {"Ctrl+RMB", "the menu of the selection at the cursor"}}},
	    {icon::copy_to_bank, STRN("Copy to bank"), editor_commands::key_text(editor_commands::command::surroundings_copy_to_bank), STRN("Takes a model of the scenery into the node bank, to insert it elsewhere"), {{"LMB on a model", "copies it to the node bank"}}},
	    {icon::insert,
	     STRN("Insert"),
	     editor_commands::key_text(editor_commands::command::surroundings_insert),
	     STRN("Puts the model chosen in the node bank where the cursor points"),
	     {{"LMB", "inserts the model at the cursor"}, {"Click in the node bank", "the model inserted next"}, {editor_commands::key_text(editor_commands::command::surroundings_select), "back to Select"}}},
	    {icon::brush, STRN("Brush"), editor_commands::key_text(editor_commands::command::surroundings_brush), STRN("Paints the models of the node bank or of a set along the path of the cursor"), {{"Hold LMB", "paints models along the cursor path"}, {"Click in the node bank", "the model painted"}}},
	    {icon::area_fill, STRN("Area fill"), editor_commands::key_text(editor_commands::command::surroundings_fill), STRN("Scatters the models of a set over an area outlined in the view"), {{"LMB", "adds a point of the outline"}, {"Backspace", "takes the last point back"}, {"Enter", "fills and finishes"}, {"Esc", "drops the outline"}}},
	}};
	return tools[static_cast<std::size_t>(std::clamp(static_cast<int>(Mode), 0, static_cast<int>(tools.size()) - 1))];
}

editor_mode::section_tool editor_mode::road_tool_entry(int const Tool) const
{
	auto const &tool{m_roadtool};
	if (Tool == 1)
		return {icon::road, STRN("Build"), nullptr, STRN("LMB: start a road, then each next point; on a loose end, the side of a road or a junction it's joined to them"),
		        tool.ring ? std::vector<key_hint>{{"LMB", "a roundabout around the cursor"}} :
		                    std::vector<key_hint>{{"LMB", "the start, then each next point"}, {"Ctrl", "straight ahead"}, {"Esc", "finish the road"}, {"LMB on a road or a junction", "the new road is joined to it there"}}};
	if (Tool == 2)
	{
		section_tool place{icon::place, STRN("Place"), nullptr, STRN("Level crossings, and the points where vehicles appear on the roads or are taken off them"), {}};
		switch (std::clamp(tool.placekind, 0, 3))
		{
		case 0: place.hints = {{"LMB on a road", "where the rails cross it; the vehicles stop ahead of the rails while a train is coming"}}; break;
		case 1: place.hints = {{"LMB on a lane", "the vehicles of the set appear there one by one and drive the way the lane goes"}}; break;
		case 3: place.hints = {{"LMB on a road", "stripes are painted across it there"}}; break;
		default: place.hints = {{"LMB on a lane", "the vehicles getting there are taken off the road; put one where the road leaves the scenery"}}; break;
		}
		return place;
	}
	return {icon::select,
	        STRN("Select"),
	        nullptr,
	        STRN("LMB: a road piece, a junction, a point where pieces meet, a level crossing or a traffic point"),
	        {{"LMB", "a road piece, a junction, a point or a crossing"}, {"Shift+LMB", "adds a point, or takes it out"}, {editor_commands::key_text(editor_commands::command::roads_split), "on a selected piece: a point at the cursor"}, {"Del", "deletes the selected"}}};
}

editor_mode::section_tool const &editor_mode::terrain_tool_entry(terrain_tool const Tool)
{
	// in the order of terrain_tool
	static std::array<section_tool, 13> const tools{{
	    {icon::select, STRN("Select"), nullptr, STRN("LMB picks the models, as in the surroundings"), {{"LMB", "picks a model, as in the surroundings"}}},
	    {icon::chunks, STRN("Chunks"), nullptr, STRN("LMB adds a chunk next to the clicked one, Shift+LMB removes it"), {{"LMB", "adds a chunk next to the clicked one"}, {"Shift+LMB", "removes the chunk"}}},
	    {icon::sculpt, STRN("Sculpt"), nullptr, STRN("LMB raises the terrain under the brush, Shift+LMB lowers it"), {{"LMB", "raises the terrain under the brush"}, {"Shift+LMB", "lowers it"}}},
	    {icon::smooth, STRN("Smooth"), nullptr, STRN("LMB evens the terrain out under the brush"), {{"LMB", "evens the terrain out under the brush"}}},
	    {icon::terrain_level,
	     STRN("Level"),
	     nullptr,
	     STRN("LMB leads the terrain under the brush to the target height, Ctrl+LMB takes the target height from what's under the cursor"),
	     {{"LMB", "leads the terrain under the brush to the target height"}, {"Ctrl+LMB", "takes the target height from what's under the cursor"}}},
	    {icon::terrain_paint,
	     STRN("Paint"),
	     nullptr,
	     STRN("LMB paints the material chosen in the palette, Shift+LMB the first material of the palette"),
	     {{"LMB", "paints the material chosen in the palette"}, {"Shift+LMB", "paints the first material of the palette"}}},
	    {icon::count,
	     STRN("Point spacing"),
	     nullptr,
	     STRN("LMB selects the clicked chunk, Ctrl+LMB adds one or takes it away; the tool options convert the point spacing of the selected"),
	     {{"LMB", "selects the clicked chunk"}, {"Ctrl+LMB", "adds a chunk to the selection, or takes it out"}, {"Del", "removes the selected chunks"}}},
	    {icon::terrain_water,
	     STRN("Water"),
	     nullptr,
	     STRN("LMB adds a point of the outline of a body of water, Shift+LMB takes the last one back"),
	     {{"LMB", "adds a point of the outline of a body of water"}, {"Shift+LMB", "takes the last point back"}}},
	    {icon::terrain_restore,
	     STRN("Restore terrain"),
	     nullptr,
	     STRN("LMB takes back the touch-ups made over the tracks: the terrain returns to the shape the tracks give it"),
	     {{"LMB", "takes back the touch-ups made over the tracks"}}},
	    {icon::terrain_fill,
	     STRN("Area fill"),
	     nullptr,
	     STRN("LMB adds a point of the outline of an area to fill with a material, Shift+LMB takes the last one back"),
	     {{"LMB", "adds a point of the outline of an area to fill with a material"}, {"Shift+LMB", "takes the last point back"}}},
	    {icon::hole,
	     STRN("Holes"),
	     nullptr,
	     STRN("LMB cuts a hole in the terrain under the brush (portals of tunnels), Shift+LMB closes it"),
	     {{"LMB", "cuts a hole in the terrain under the brush"}, {"Shift+LMB", "closes it"}}},
	    {icon::grass,
	     STRN("Grass"),
	     nullptr,
	     STRN("LMB grows the kind of grass chosen in the grass palette, Shift+LMB takes the grass away"),
	     {{"LMB", "grows the kind of grass chosen in the grass palette"}, {"Shift+LMB", "takes the grass away"}}},
	    {icon::terrain_fields,
	     STRN("Fields"),
	     nullptr,
	     STRN("LMB adds a point of the outline of a field: a surface cut out of the terrain with a material of its own, the ground under it made wavy if wanted; "
	          "Shift+LMB takes the last one back"),
	     {{"LMB", "adds a point of the outline of a field"}, {"Shift+LMB", "takes the last point back"}}},
	}};
	static_assert(std::tuple_size_v<decltype(tools)> == static_cast<std::size_t>(terrain_tool::fields) + 1, "an entry for each terrain tool");
	return tools[static_cast<std::size_t>(Tool)];
}

void editor_mode::render_section_card(section_tool const &Tool)
{
	tool_card card;
	card.picture = Tool.picture;
	card.name = STR_C(Tool.label);
	card.key = Tool.key;
	card.tooltip = Tool.tooltip;
	card.hints = translated_hints(Tool.hints);
	render_tool_card(card);
	ImGui::Spacing();
}

void editor_mode::render_surroundings_card()
{
	render_section_card(surroundings_tool(ui()->mode()));
}

void editor_mode::render_road_card()
{
	render_section_card(road_tool_entry(m_roadtool.tool));
}

void editor_mode::render_terrain_card()
{
	render_section_card(terrain_tool_entry(m_terrain_tool));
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

void editor_mode::render_toolbar_tools()
{
	render_toolbar_caption(STR_C("Tools"));
	std::vector<tool_button> buttons;
	buttons.reserve(24);
	work_area_tools(buttons);
	if (buttons.empty())
		return;

	auto const s{scale()};
	auto const iconside{editor_icons::size()};
	auto const height{ImGui::GetWindowHeight()};
	auto const margin{3.0f * s}; // over and under the buttons
	auto const pad{7.0f * s}; // inside the button, at its ends
	auto const spacing{5.0f * s}; // between the icon and the name
	auto const gap{3.0f * s};
	auto const groupgap{15.0f * s};
	auto const buttonheight{height - 2.0f * margin};
	auto const left{ImGui::GetCursorScreenPos().x};
	auto const top{ImGui::GetWindowPos().y + margin};
	// undo and redo at the right end of the row, the tools before them
	auto const history_width{2.0f * buttonheight + gap};
	auto const right{ImGui::GetWindowPos().x + ImGui::GetWindowWidth() - 4.0f * s - history_width - groupgap};
	// the names next to the icons if there's room for them; if there isn't, the name of the chosen tool only, or none
	enum class names
	{
		all,
		chosen,
		none
	};
	auto const named = [](tool_button const &Button, names const Names) {
		return Button.picture == icon::count || Names == names::all || (Names == names::chosen && Button.chosen);
	};
	auto const width = [&](tool_button const &Button, names const Names) {
		// a slider keeps its width, its label in it
		if (Button.value != nullptr)
			return std::round(std::max(96.0f * s, ImGui::CalcTextSize(Button.label).x + ImGui::CalcTextSize(" 100%").x + 2.0f * pad));
		if (false == named(Button, Names))
			return std::max(buttonheight, iconside + pad);
		auto result{2.0f * pad + ImGui::CalcTextSize(Button.label).x};
		if (Button.picture != icon::count)
			result += iconside + spacing;
		return result;
	};
	auto const total = [&](names const Names) {
		auto result{0.0f};
		for (std::size_t index = 0; index < buttons.size(); ++index)
			result += width(buttons[index], Names) + (index == 0 ? 0.0f : buttons[index].group ? groupgap : gap);
		return result;
	};
	auto shown{names::none};
	for (auto const option : {names::all, names::chosen})
		if (left + total(option) <= right)
		{
			shown = option;
			break;
		}

	auto *list{ImGui::GetWindowDrawList()};
	auto const rounding{3.0f * s};
	auto x{left};
	for (std::size_t index = 0; index < buttons.size(); ++index)
	{
		auto const &button{buttons[index]};
		if (index > 0)
		{
			x += button.group ? groupgap : gap;
			if (button.group)
				list->AddLine(ImVec2(std::round(x - groupgap * 0.5f), top + buttonheight * 0.15f), ImVec2(std::round(x - groupgap * 0.5f), top + buttonheight * 0.85f), ImGui::GetColorU32(ImGuiCol_Separator));
		}
		auto const size{ImVec2(width(button, shown), buttonheight)};
		ImVec2 const position{x, top};
		if (button.value != nullptr)
		{
			// in the middle of the row, as high as a field
			ImGui::SetCursorScreenPos(ImVec2(position.x, std::round(top + (buttonheight - ImGui::GetFrameHeight()) * 0.5f)));
			ImGui::PushID(static_cast<int>(index));
			ImGui::SetNextItemWidth(size.x);
			int percent{static_cast<int>(std::lround(*button.value * 100.0f))};
			if (ImGui::SliderInt("##value", &percent, 0, 100, (std::string{button.label} + " %d%%").c_str()))
			{
				*button.value = static_cast<float>(percent) / 100.0f;
				if (button.action)
					button.action();
			}
			if (ImGui::IsItemDeactivatedAfterEdit() && button.done)
				button.done();
			if (ImGui::IsItemHovered() && false == ImGui::IsItemActive())
				button_tooltip(button);
			ImGui::PopID();
			x = position.x + size.x;
			continue;
		}
		ImGui::SetCursorScreenPos(position);
		ImGui::PushID(static_cast<int>(index));
		auto const clicked{ImGui::InvisibleButton("##tool", size)};
		ImGui::PopID();
		auto const hovered{ImGui::IsItemHovered()};
		ImVec2 const end{position.x + size.x, position.y + size.y};
		// the chosen one stands out as the chosen field of work does, the others as buttons
		auto const background{button.chosen ? ImGui::GetColorU32(ImGuiCol_Header) : hovered && button.enabled ? ImGui::GetColorU32(ImGuiCol_HeaderHovered) : ImGui::GetColorU32(ImGuiCol_FrameBg)};
		list->AddRectFilled(position, end, background, rounding);
		if (button.chosen)
			list->AddRectFilled(ImVec2(position.x, end.y - (button.accent != 0 ? 3.0f : 2.0f) * s), end, button.accent != 0 ? button.accent : ImGui::GetColorU32(ImGuiCol_CheckMark), rounding, ImDrawFlags_RoundCornersBottom);
		else if (button.accent != 0)
			list->AddRectFilled(ImVec2(position.x + rounding, end.y - 1.0f * s), ImVec2(end.x - rounding, end.y), (button.accent & ~IM_COL32_A_MASK) | (IM_COL32(0, 0, 0, hovered ? 200 : 90) & IM_COL32_A_MASK));
		auto const color{button.enabled ? ImGui::GetColorU32(ImGuiCol_Text, button.chosen || hovered ? 1.0f : 0.85f) : ImGui::GetColorU32(ImGuiCol_TextDisabled)};
		auto const center{position.y + size.y * 0.5f};
		if (named(button, shown))
		{
			auto textx{position.x + pad};
			if (button.picture != icon::count)
			{
				editor_icons::draw(list, button.picture, ImVec2(textx + iconside * 0.5f, center), button.chosen && button.accent != 0 ? button.accent : color);
				textx += iconside + spacing;
			}
			list->AddText(ImVec2(textx, std::round(center - ImGui::GetFontSize() * 0.5f)), color, button.label);
		}
		else
			icon_or_letters(list, button, ImVec2(position.x + size.x * 0.5f, center), color);
		if (hovered)
			button_tooltip(button);
		if (clicked && button.enabled && button.action)
			button.action();
		x = end.x;
	}

	// undo and redo, as Ctrl+Z and Ctrl+Y: not in the middle of a drag, it would go on from the state which was undone
	auto const dragging{m_track_gizmo_using || m_track_set_using || m_straights.dragging || m_extend.active || m_switch.placing || m_point_drag.active || m_handle_drag.active};
	auto const history_left{ImGui::GetWindowPos().x + ImGui::GetWindowWidth() - 4.0f * s - history_width};
	for (int index = 0; index < 2; ++index)
	{
		auto const redo{index == 1};
		auto const steps{redo ? g_redo.size() : m_history.size()};
		auto const enabled{steps > 0 && false == dragging && false == m_history_busy};
		ImVec2 const position{history_left + index * (buttonheight + gap), top};
		ImVec2 const end{position.x + buttonheight, position.y + buttonheight};
		ImGui::SetCursorScreenPos(position);
		ImGui::PushID(redo ? "##redo" : "##undo");
		auto const clicked{ImGui::InvisibleButton("##history", ImVec2(buttonheight, buttonheight))};
		ImGui::PopID();
		auto const hovered{ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled)};
		list->AddRectFilled(position, end, hovered && enabled ? ImGui::GetColorU32(ImGuiCol_HeaderHovered) : ImGui::GetColorU32(ImGuiCol_FrameBg), rounding);
		auto const colour{enabled ? ImGui::GetColorU32(ImGuiCol_Text, hovered ? 1.0f : 0.85f) : ImGui::GetColorU32(ImGuiCol_TextDisabled, 0.6f)};
		// a hook of an arrow: back to the left for undo, on to the right for redo
		draw_history_arrow(list, ImVec2(position.x + buttonheight * 0.5f, position.y + buttonheight * 0.5f), buttonheight * 0.22f, redo, colour);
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
	std::array<area, 6> const areas{{
	    {STR_C("Surroundings"), work_area::surroundings, icon::work_surroundings, editor_commands::key_text(editor_commands::command::area_surroundings), STR_C("Models around the line: select, insert, brush, area fill, copy to the node bank")},
	    {STR_C("Tracks"), work_area::tracks, icon::work_tracks, editor_commands::key_text(editor_commands::command::area_tracks), STR_C("Tracks and switches, signals, kilometrage and posts along the track, checks of the line")},
	    {STR_C("Roads"), work_area::roads, icon::work_roads, editor_commands::key_text(editor_commands::command::area_roads), STR_C("Roads and junctions, level crossings, the points where the traffic comes and goes")},
	    {STR_C("Terrain"), work_area::terrain, icon::work_terrain, editor_commands::key_text(editor_commands::command::area_terrain), STR_C("Heightmap terrain: chunks, sculpting, painting, water, orthophoto")},
	    {STR_C("Catenary"), work_area::catenary, icon::work_catenary, editor_commands::key_text(editor_commands::command::area_catenary), STR_C("The overhead catenary: poles with cantilevers, gantries, the wires of the chains")},
	    {STR_C("Power lines"), work_area::power, icon::work_power, editor_commands::key_text(editor_commands::command::area_power), STR_C("The power lines by their voltage: nN with the street lighting, SN, WN; their poles and conductors")},
	}};
	auto const s{scale()};
	auto const dark{EditorSettings.palette() == 3};
	auto const current{current_work_area()};
	auto const *chosen{&areas[0]};
	for (auto const &entry : areas)
		if (entry.which == current)
			chosen = &entry;
	// the plate in the colour of the mode: its icon, its name in the bold font, its key under it
	auto *font{ui_layer::font_bold != nullptr ? ui_layer::font_bold : ImGui::GetFont()};
	auto const fontsize{font->FontSize};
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
	if (ui_layer::font_bold == nullptr)
		list->AddText(font, fontsize, ImVec2(textx + 1.0f, top), white, chosen->label);
	list->AddText(ImGui::GetFont(), keysize, ImVec2(textx, top + fontsize), IM_COL32(255, 255, 255, 200), chosen->key);
	// a chevron: the list of the modes opens from it
	auto const cx{position.x + width - pad - 4.0f * s};
	list->AddTriangleFilled(ImVec2(cx - 4.0f * s, middle - 2.0f * s), ImVec2(cx + 4.0f * s, middle - 2.0f * s), ImVec2(cx, middle + 3.0f * s), IM_COL32(255, 255, 255, 210));
	if (hovered)
		ImGui::SetTooltip("%s", STR_C("Work modes"));
	ui::rest_description(std::format("{}\n\n{}", chosen->description, STR_C("A click opens the list of the work modes; F2 to F6 switch to them at once.")), std::format("{}  [{}]", chosen->label, chosen->key),
	                     ui_layer::font_bold);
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
		ui::rest_description(entry.description, std::format("{}  [{}]", entry.label, entry.key), ui_layer::font_bold);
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
		auto const gap{button.group ? 12.0f * s : 2.0f * s};
		if (index > 0 && ImGui::GetItemRectMax().x + gap + capsule_button_width(button, height) <= rowend)
			ImGui::SameLine(0.0f, gap);
		// a tool of a family of its own (the kinds of track, the roads) keeps the colour it has in the flat toolbar
		if (capsule_button(button, static_cast<int>(index), button.accent != 0 ? button.accent : accent) && button.enabled && button.action)
			button.action();
	}
}

void editor_mode::render_history_button(bool const Redo, float const Side)
{
	// as Ctrl+Z and Ctrl+Y: not in the middle of a drag, it would go on from the state which was undone
	auto const dragging{m_track_gizmo_using || m_track_set_using || m_straights.dragging || m_extend.active || m_switch.placing || m_point_drag.active || m_handle_drag.active};
	auto const steps{Redo ? g_redo.size() : m_history.size()};
	auto const enabled{steps > 0 && false == dragging && false == m_history_busy};
	auto const position{ImGui::GetCursorScreenPos()};
	auto const clicked{ImGui::InvisibleButton(Redo ? "##capsuleredo" : "##capsuleundo", ImVec2(Side, Side))};
	auto const hovered{ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled)};
	auto *list{ImGui::GetWindowDrawList()};
	if (hovered && enabled)
		list->AddRectFilled(position, ImVec2(position.x + Side, position.y + Side), ImGui::GetColorU32(ImGuiCol_FrameBg), 10.0f * scale());
	auto const colour{enabled ? ImGui::GetColorU32(ImGuiCol_Text, hovered ? 1.0f : 0.72f) : ImGui::GetColorU32(ImGuiCol_TextDisabled, 0.6f)};
	draw_history_arrow(list, ImVec2(position.x + Side * 0.5f, position.y + Side * 0.5f), Side * 0.2f, Redo, colour);
	if (hovered)
		ImGui::SetTooltip("%s", (Redo ? format(STR_C("Redo (Ctrl+Y): %zu steps"), steps) : format(STR_C("Undo (Ctrl+Z): %zu steps"), steps)).c_str());
	// the same descriptions as those of the edit menu
	if (Redo)
		ui::rest_description(STR_C("Makes the change taken back with Ctrl+Z again, one by one, in the order they were taken back."), STR_C("Redo  [Ctrl+Y]"), ui_layer::font_bold);
	else
		ui::rest_description(STR_C("Takes back the last change made in the editor, such as a move, an object added or deleted, or a change of the tracks or the terrain. Pressed again, it goes further back. Ctrl+Y makes a change taken back again."),
		                     STR_C("Undo  [Ctrl+Z]"), ui_layer::font_bold);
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
	if ((false == tracks && false == m_gizmo_enabled) || current_work_area() == work_area::terrain || (tracks && track_plan_tab()))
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
		buttons.push_back({icon::no_gizmo, STR_C("No gizmo"), nullptr, STR_C("The gizmo hidden: a track is changed by dragging its ends, and won't move nor bend by chance; its control vectors come out with the gizmo"), false == on, [this]() { m_track_gizmo_on = false; }});
	buttons.push_back({icon::translate, STR_C("Translate"), editor_commands::key_text(editor_commands::command::gizmo_translate), tooltip, on && m_gizmo_op == gizmo_operation::translate, [choose]() { choose(gizmo_operation::translate); }, tracks});
	buttons.push_back({icon::rotate, STR_C("Rotate"), editor_commands::key_text(editor_commands::command::gizmo_rotate), tooltip, on && m_gizmo_op == gizmo_operation::rotate, [choose]() { choose(gizmo_operation::rotate); }});
	buttons.push_back({icon::scale, STR_C("Scale"), editor_commands::key_text(editor_commands::command::gizmo_scale), tooltip, on && m_gizmo_op == gizmo_operation::scale, [choose]() { choose(gizmo_operation::scale); }});
	// the gizmo always scales along the axes of the model
	buttons.push_back({icon::local_space, STR_C("Local space"), editor_commands::key_text(editor_commands::command::gizmo_local), STR_C("The handles along the axes of the selected model instead of the axes of the world"), on && (m_gizmo_local || m_gizmo_op == gizmo_operation::scale),
	                   [this]() { m_gizmo_local = !m_gizmo_local; }, true, on && m_gizmo_op != gizmo_operation::scale});
	// in a row at the top, in the middle
	auto const side{button_side()};
	auto const gap{2.0f * scale()};
	auto const groupgap{8.0f * scale()};
	auto const margin{8.0f * scale()};
	auto const pad{3.0f * scale()};
	float width{0.0f};
	for (auto const &button : buttons)
		width += side + (&button == &buttons.front() ? 0.0f : button.group ? groupgap : gap);
	ImVec2 const origin{std::round((editor_ui::view_min().x + editor_ui::view_max().x - width) * 0.5f), editor_ui::view_min().y + margin};
	if (begin_overlay("##viewportgizmo", ImVec2(origin.x - pad, origin.y - pad), ImVec2(width + 2.0f * pad, side + 2.0f * pad)))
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

void editor_mode::render_view_axes()
{
	// the axes of the world as the camera sees them, as in blender: a click on one looks along it
	auto const s{scale()};
	auto const radius{40.0f * s};
	auto const margin{8.0f * s};
	auto const side{button_side()};
	auto const size{2.0f * radius};
	ImVec2 const origin{editor_ui::view_max().x - margin - size, editor_ui::view_min().y + margin};
	if (begin_overlay("##viewaxes", origin, ImVec2(size, size + 6.0f * s + side)))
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
		struct end
		{
			int axis;
			bool positive;
			glm::vec3 seen;
		};
		std::array<end, 6> ends;
		for (int axis = 0; axis < 3; ++axis)
		{
			glm::vec3 direction{0.0f};
			direction[axis] = 1.0f;
			auto const seen{view * direction};
			ends[axis * 2] = {axis, true, seen};
			ends[axis * 2 + 1] = {axis, false, -seen};
		}
		// the farther ones first, the nearer ones over them
		std::sort(ends.begin(), ends.end(), [](end const &Left, end const &Right) { return Left.seen.z < Right.seen.z; });
		ImU32 const colors[]{IM_COL32(230, 70, 80, 255), IM_COL32(130, 200, 40, 255), IM_COL32(60, 135, 235, 255)};
		char const *const names[]{"X", "Y", "Z"};
		auto const reach{radius - 10.0f * s};
		auto const mouse{ImGui::GetIO().MousePos};
		end const *pointed{nullptr};
		auto const place = [&](end const &End) { return ImVec2(center.x + End.seen.x * reach, center.y - End.seen.y * reach); };
		for (auto const &entry : ends)
		{
			auto const at{place(entry)};
			auto const dot{(entry.positive ? 8.0f : 6.0f) * s};
			if (hovered && (mouse.x - at.x) * (mouse.x - at.x) + (mouse.y - at.y) * (mouse.y - at.y) <= (dot + 2.0f * s) * (dot + 2.0f * s))
				pointed = &entry; // the nearest one under the mouse, as it's drawn over the others
		}
		for (auto const &entry : ends)
		{
			auto const at{place(entry)};
			auto const color{colors[entry.axis]};
			if (entry.positive)
			{
				list->AddLine(center, at, color, 2.0f * s);
				list->AddCircleFilled(at, 8.0f * s, color, 24);
				auto const text{ImGui::CalcTextSize(names[entry.axis])};
				list->AddText(ImVec2(at.x - text.x * 0.5f, at.y - text.y * 0.5f), IM_COL32(20, 20, 20, 255), names[entry.axis]);
			}
			else
			{
				list->AddCircleFilled(at, 6.0f * s, (color & ~IM_COL32_A_MASK) | IM_COL32(0, 0, 0, 90), 24);
				list->AddCircle(at, 6.0f * s, color, 24, 1.5f * s);
			}
			if (&entry == pointed)
				list->AddCircle(at, (entry.positive ? 9.5f : 7.5f) * s, IM_COL32(255, 255, 255, 255), 24, 1.5f * s);
		}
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
		Camera.Angle.x = M_PI_2;
		Camera.Angle.z = 0.0;
		return;
	}
	if (Global.EditorOrtho)
		toggle_ortho();
	// from the side of the axis the camera's on, towards the other one; the yaw as the camera works it out of where it looks
	glm::dvec3 where{0.0};
	where[Axis] = Positive ? -1.0 : 1.0;
	Camera.Angle.y = std::atan2(-where.x, -where.z);
	Camera.Angle.x = 0.0;
	Camera.Angle.z = 0.0;
}
