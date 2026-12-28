/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the commands of the table of the editor (editor/editorCommands.hpp): what each does, whether it can be done now, and the keys
// which run them

#include "stdafx.h"
#include "application/editormode.h"
#include "application/editormodeterraintools.h"
#include "application/editormoderoad.h"
#include "application/editormodetracknames.h"
#include "application/editormodepower.h"
#include "application/editoruilayer.h"
#include "application/editorcommandmenu.h"
#include "application/application.h"
#include "editor/editorSettings.hpp"
#include "model/AnimModel.h"
#include "world/Track.h"
#include "utilities/globalgraphics.h"
#include "utilities/translation.h"

#include <GLFW/glfw3.h>

namespace
{

namespace keys = editor_commands::keys;

// the keys of the table are numbered as glfw numbers them
static_assert(keys::space == GLFW_KEY_SPACE && keys::apostrophe == GLFW_KEY_APOSTROPHE && keys::comma == GLFW_KEY_COMMA);
static_assert(keys::minus == GLFW_KEY_MINUS && keys::period == GLFW_KEY_PERIOD && keys::slash == GLFW_KEY_SLASH);
static_assert(keys::digit_0 == GLFW_KEY_0 && keys::digit(9) == GLFW_KEY_9 && keys::semicolon == GLFW_KEY_SEMICOLON);
static_assert(keys::equal == GLFW_KEY_EQUAL && keys::letter_a == GLFW_KEY_A && keys::letter('Z') == GLFW_KEY_Z);
static_assert(keys::left_bracket == GLFW_KEY_LEFT_BRACKET && keys::backslash == GLFW_KEY_BACKSLASH && keys::right_bracket == GLFW_KEY_RIGHT_BRACKET);
static_assert(keys::grave_accent == GLFW_KEY_GRAVE_ACCENT && keys::escape == GLFW_KEY_ESCAPE && keys::enter == GLFW_KEY_ENTER);
static_assert(keys::tab == GLFW_KEY_TAB && keys::backspace == GLFW_KEY_BACKSPACE && keys::insert == GLFW_KEY_INSERT);
static_assert(keys::del == GLFW_KEY_DELETE && keys::home == GLFW_KEY_HOME && keys::end == GLFW_KEY_END);
static_assert(keys::print_screen == GLFW_KEY_PRINT_SCREEN && keys::f1 == GLFW_KEY_F1 && keys::function(12) == GLFW_KEY_F12);

// what is held with a key, as the table knows it; nullopt for what the table has no keys with (Alt, Shift alone)
std::optional<editor_commands::held> held_of(int const Mods)
{
	auto const ctrl{(Mods & GLFW_MOD_CONTROL) != 0};
	auto const shift{(Mods & GLFW_MOD_SHIFT) != 0};
	if ((Mods & (GLFW_MOD_ALT | GLFW_MOD_SUPER)) != 0)
		return std::nullopt;
	if (ctrl && shift)
		return editor_commands::held::ctrl_shift;
	if (ctrl)
		return editor_commands::held::ctrl;
	if (shift)
		return std::nullopt;
	return editor_commands::held::nothing;
}

} // namespace

std::uint16_t editor_mode::command_scopes() const
{
	std::uint16_t scopes{0};
	switch (current_work_area())
	{
	case work_area::surroundings:
		scopes = editor_commands::surroundings;
		break;
	case work_area::tracks:
		scopes = editor_commands::tracks;
		break;
	case work_area::roads:
		scopes = editor_commands::roads;
		break;
	case work_area::terrain:
		scopes = editor_commands::terrain;
		break;
	case work_area::catenary:
		scopes = editor_commands::catenary;
		break;
	case work_area::models:
		scopes = editor_commands::model_editor;
		break;
	case work_area::power:
		scopes = editor_commands::power;
		break;
	case work_area::geotools:
		scopes = editor_commands::geotools;
		break;
	}
	if (m_ride.active())
		scopes |= editor_commands::ride;
	return scopes;
}

bool editor_mode::command_enabled(editor_commands::command const Id) const
{
	using enum editor_commands::command;
	auto const models{dynamic_cast<TAnimModel *>(m_node) != nullptr && ui()->mode() != nodebank_panel::TRACK};
	// not in the middle of a drag, it would go on from the state which was undone
	auto const dragging{m_track_gizmo_using || m_track_set_using || m_straights.dragging || m_extend.active || m_switch.placing || m_point_drag.active || m_handle_drag.active || roadTool->IsLifting()};
	switch (Id)
	{
	case save_version:
	case repository:
		// a version needs the files the scenery was loaded from, as a save does, and so does a commit
		return false == scene::Layers.empty();
	case save:
		// save() itself tells a scenery not opened with -edit how to open it so
		return true;
	case undo:
		// not only the history: the catenary tool's own steps and a terrain change still pending are taken back too
		return false == dragging;
	case redo:
		return false == dragging && (false == g_redo.empty() || (ui()->mode() == nodebank_panel::TRACK && m_track_tab == track_tab::catenary && catenary_can_redo()));
	case delete_selection:
		// the selections of the roads and the catenary aren't m_node; delete_selected() finds what there is to delete
		return true;
	case ride_start:
		// not with the left button held: a drag going on would lose its release to the ride
		return m_ride.active() || m_input.mouse.button(GLFW_MOUSE_BUTTON_LEFT) != GLFW_PRESS;
	case copy:
		return models;
	case paste:
		return false == m_clipboard.empty();
	case group_selection:
		return models && selected_nodes().size() > 1;
	case ungroup_selection:
		return m_node != nullptr && m_node->group() > 1;
	case drop_to_ground:
	case fly_to:
		return m_node != nullptr;
	case bend_along:
		return ui()->mode() != nodebank_panel::TRACK;
	case drop_instances:
	{
		auto const *selected{dynamic_cast<TAnimModel const *>(m_node)};
		return selected != nullptr && selected->Model() != nullptr;
	}
	case tracks_throw_switch:
	{
		auto const *track{selected_track()};
		return track != nullptr && track->eType == tt_Switch;
	}
	case tracks_split:
		return selected_track() != nullptr;
	case tracks_paste_properties:
		return false == m_track_style.values.empty();
	case log:
	case quit:
	case layers:
	case scene:
	case node_bank:
	case model_sets:
	case include_database:
	case memory_cells:
	case tool_options:
	case inspector:
	case reset_layout:
	case docks:
		return ui()->window_command_enabled(Id);
	default:
		return true;
	}
}

bool editor_mode::command_on(editor_commands::command const Id) const
{
	using enum editor_commands::command;
	// the commands of the fields of work are in the order of work_area, one after another
	static_assert(static_cast<int>(area_models) - static_cast<int>(area_surroundings) == static_cast<int>(work_area::models));
	switch (Id)
	{
	case help:
		return m_shortcuts_open;
	case area_surroundings:
	case area_tracks:
	case area_roads:
	case area_terrain:
	case area_catenary:
	case area_models:
	case area_power:
	case area_geotools:
		return current_work_area() == static_cast<work_area>(static_cast<int>(Id) - static_cast<int>(area_surroundings));
	case top_view:
		return Global.EditorOrtho;
	case orthophoto:
		return m_orthophoto.enabled();
	case minimap:
		return m_minimap.is_open();
	case track_labels:
		return m_track_labels;
	case show_lanes:
		return roadTool->LanesShown();
	case cursor_capture:
		return m_draw_cursor;
	case structure_gauge:
		return m_gauge.is_open();
	case weather_time:
		return m_environment_open;
	case wireframe:
		return Global.bWireFrame;
	case context_card:
		return EditorSettings.context_card();
	case orthophoto_settings:
		return m_orthophoto_window;
	case project_setup:
		return m_setup_window;
	case tutorial:
		return m_first_steps_open;
	case editor_settings:
		return m_settings_open;
	case change_history:
		return m_change_history;
	case ascii_names:
		return trackNames->IsOpen();
	case logging:
		return (Global.iWriteLogEnabled & 1) != 0;
	case debug_mode:
		return DebugModeFlag;
	case gizmo_translate:
		return m_gizmo_op == gizmo_operation::translate;
	case gizmo_rotate:
		return m_gizmo_op == gizmo_operation::rotate;
	case gizmo_scale:
		return m_gizmo_op == gizmo_operation::scale;
	case gizmo_local:
		return m_gizmo_local;
	case surroundings_select:
		return ui()->mode() == nodebank_panel::MODIFY;
	case surroundings_insert:
		return ui()->mode() == nodebank_panel::ADD;
	case surroundings_brush:
		return ui()->mode() == nodebank_panel::BRUSH;
	case surroundings_fill:
		return ui()->mode() == nodebank_panel::FILL;
	case surroundings_copy_to_bank:
		return ui()->mode() == nodebank_panel::COPY;
	case tracks_tape:
		return m_tape.active;
	case ride_start:
		return m_ride.active();
	case power_pole:
		return m_power_open && power_page() == 0 && power_tool_index() == static_cast<int>(power_editor::tool::pole);
	case power_wire:
		return m_power_open && power_page() == 0 && power_tool_index() == static_cast<int>(power_editor::tool::wire);
	default:
		break;
	}
	// the tools of the tracks: the one whose panel is open
	if (editor_commands::of(Id).in == editor_commands::group::tracks_tools)
	{
		auto const open = [this, Id](track_mode const &Mode) {
			return Mode.command == Id && m_track_window_open && (m_track_tab == Mode.tab || (Mode.tab == track_tab::straights && track_plan_tab()));
		};
		return ui()->mode() == nodebank_panel::TRACK && std::ranges::any_of(track_modes(), open);
	}
	return ui()->window_command_on(Id);
}

void editor_mode::undo_command()
{
	// in the power lines and the catenary tool their own changes are taken back first
	if (m_power_open && power_undo())
		return;
	if (ui()->mode() == nodebank_panel::TRACK && m_track_tab == track_tab::catenary && catenary_undo())
		return;
	undo_last();
}

void editor_mode::redo_command()
{
	// in the catenary tool its own changes taken back are done again first
	if (ui()->mode() == nodebank_panel::TRACK && m_track_tab == track_tab::catenary && catenary_redo())
		return;
	redo_last();
}

void editor_mode::delete_command()
{
	// the chunks of the terrain selected, where the terrain is the field of work; else what's selected in the scenery
	if (m_terrain_open && terrainTool->HasSelection())
		terrainTool->RemoveSelected();
	else
		delete_selected();
}

bool editor_mode::run_command(editor_commands::command const Id)
{
	using enum editor_commands::command;
	if (false == command_enabled(Id))
		return false;
	// the gizmo: in the tracks it is also brought out, hidden until then
	auto const gizmo = [this](gizmo_operation const Operation) {
		m_gizmo_op = Operation;
		m_track_gizmo_on |= ui()->mode() == nodebank_panel::TRACK;
	};
	switch (Id)
	{
	case help:
		m_shortcuts_open = false == m_shortcuts_open;
		return true;
	case area_surroundings:
	case area_tracks:
	case area_roads:
	case area_terrain:
	case area_catenary:
	case area_models:
	case area_power:
	case area_geotools:
		choose_work_area(static_cast<work_area>(static_cast<int>(Id) - static_cast<int>(area_surroundings)));
		return true;
	case top_view:
		toggle_ortho();
		return true;
	case orthophoto:
		// as the button of the toolbar: the scenery's, and the terrain model doesn't turn it on again behind the user
		choose_orthophoto(false == m_orthophoto.enabled());
		ui()->set_status(m_orthophoto.enabled() ? STR("Orthophoto on") : STR("Orthophoto off"));
		return true;
	case leave_editor:
		Application.pop_mode();
		return true;
	case minimap:
		m_minimap.toggle();
		return true;
	case new_scenery:
		m_newscenery_asked = true;
		return true;
	case open_scenery:
		ask_open_scenery();
		return true;
	case save:
		this->save();
		return true;
	case save_version:
		m_saveversion.asked = true;
		return true;
	case repository:
		repositoryWindow.asked = true;
		return true;
	case export_dump:
		export_scenery();
		return true;
	case undo:
		undo_command();
		return true;
	case redo:
		redo_command();
		return true;
	case delete_selection:
		delete_command();
		return true;
	case copy:
		copy_selection();
		return true;
	case paste:
		paste_clipboard(cursor_ground());
		return true;
	case group_selection:
		this->group_selection();
		return true;
	case ungroup_selection:
		this->ungroup_selection();
		return true;
	case drop_to_ground:
		drop_selection_to_ground();
		return true;
	case fly_to:
		start_focus(m_node, 0.6);
		return true;
	case find_track:
		terrain_workspace(false);
		show_track_tab(m_track_window_open ? m_track_tab : track_tab::path);
		m_track_search.focus = true;
		return true;
	case bend_along:
		return bend_shortcut();
	case top_view_tracks:
		Global.EditorOrthoTracks = (std::clamp(Global.EditorOrthoTracks, 0, 2) + 1) % 3;
		EditorSettings.top_tracks(Global.EditorOrthoTracks);
		EditorSettings.save();
		return true;
	case track_colours:
		m_track_colouring = static_cast<track_colouring>((static_cast<int>(m_track_colouring) + 1) % 4);
		return true;
	case track_labels:
		m_track_labels = false == m_track_labels;
		return true;
	case show_lanes:
		roadTool->ToggleLanes();
		return true;
	case cursor_capture:
		m_draw_cursor = false == m_draw_cursor;
		ui_layer::draw_cursor(m_draw_cursor);
		return true;
	case structure_gauge:
		m_gauge.toggle();
		return true;
	case weather_time:
		m_environment_open = false == m_environment_open;
		return true;
	case wireframe:
		Global.bWireFrame = false == Global.bWireFrame;
		return true;
	case context_card:
		EditorSettings.context_card(false == EditorSettings.context_card());
		EditorSettings.save();
		contextCard.armed = false;
		return true;
	case orthophoto_first:
		orthophoto_hurry();
		return true;
	case orthophoto_settings:
		m_orthophoto_window = false == m_orthophoto_window;
		return true;
	case project_setup:
		m_setup_edit = setup_now();
		m_setup_window = false == m_setup_window;
		return true;
	case drop_instances:
		drop_model_instances();
		return true;
	case tutorial:
		m_first_steps_open = false == m_first_steps_open;
		return true;
	case editor_settings:
		m_settings_open = false == m_settings_open;
		return true;
	case change_history:
		m_change_history = false == m_change_history;
		return true;
	case ascii_names:
		if (false == trackNames->IsOpen())
			trackNames->Check(false);
		trackNames->Toggle();
		return true;
	case logging:
		Global.iWriteLogEnabled ^= 1;
		return true;
	case screenshot:
		Application.queue_screenshot();
		return true;
	case debug_mode:
		DebugModeFlag = false == DebugModeFlag;
		return true;
	case gizmo_translate:
		gizmo(gizmo_operation::translate);
		return true;
	case gizmo_rotate:
		gizmo(gizmo_operation::rotate);
		return true;
	case gizmo_scale:
		gizmo(gizmo_operation::scale);
		return true;
	case gizmo_local:
		m_gizmo_local = false == m_gizmo_local;
		return true;
	case surroundings_select:
		choose_edit_mode(nodebank_panel::MODIFY);
		return true;
	case surroundings_insert:
		choose_edit_mode(nodebank_panel::ADD);
		return true;
	case surroundings_brush:
		choose_edit_mode(nodebank_panel::BRUSH);
		return true;
	case surroundings_fill:
		choose_edit_mode(nodebank_panel::FILL);
		return true;
	case surroundings_copy_to_bank:
		choose_edit_mode(nodebank_panel::COPY);
		return true;
	case tracks_split:
	{
		auto const under{split_spot()};
		if (under.track == nullptr)
			return false;
		split_track_at(*under.track, under.point, false);
		return true;
	}
	case tracks_take_properties:
	{
		// the selected track, or the one under the cursor when there are more of them
		auto const tracks{selected_tracks()};
		auto const *from{tracks.size() == 1 ? tracks.front() : m_hover.track};
		if (from == nullptr)
		{
			ui()->set_status(STR_C("Select one track, or point at one, to take its properties"), true);
			return false;
		}
		copy_track_style(*from);
		return true;
	}
	case tracks_paste_properties:
	{
		auto const tracks{selected_tracks()};
		if (tracks.empty())
		{
			ui()->set_status(STR_C("Select the tracks to set the properties on"), true);
			return false;
		}
		paste_track_style(tracks);
		return true;
	}
	case roads_profile:
		roadTool->ToggleProfile();
		return true;
	case roads_split:
		return roadTool->Split();
	case catenary_continue:
	case catenary_swap:
	case catenary_span_step:
	case catenary_hang:
	case catenary_next_remark:
		return catenary_command(Id);
	case power_pole:
	case power_wire:
		return power_command(Id);
	case ride_start:
		if (m_ride.active())
			m_ride.leave();
		else
			ride_enter();
		return true;
	case ride_way:
		return m_ride.choose_way();
	default:
		break;
	}
	// the tools of the tracks open as their buttons do
	if (editor_commands::of(Id).in == editor_commands::group::tracks_tools)
		return false == m_track_gizmo_using && false == m_straights.dragging && false == m_switch.placing && track_shortcut(Id);
	return ui()->window_command(Id);
}

bool editor_mode::command_menu_item(editor_commands::command const Id)
{
	auto const checked{editor_commands::toggles(Id) ? std::optional<bool>{command_on(Id)} : std::nullopt};
	return ui::command_menu_item(Id, command_enabled(Id), checked) && run_command(Id);
}

bool editor_mode::command_key(int const Key, int const Mods)
{
	auto const with{held_of(Mods)};
	if (false == with.has_value() || ImGui::GetIO().WantTextInput)
		return false;
	// while the camera flies (the right button held) Ctrl and Shift speed it up: the letters held with them are its own then
	auto const flying{m_input.mouse.button(GLFW_MOUSE_BUTTON_RIGHT) == GLFW_PRESS};
	editor_commands::chord key{Key, *with};
	// a letter, a digit or End alone, the camera not flown nor a drag going on, stands for its Ctrl+Shift key, as before the table
	if (auto const bare{editor_commands::from_bare(Key)}; bare.has_value() && *with == editor_commands::held::nothing && false == flying && m_input.mouse.button(GLFW_MOUSE_BUTTON_LEFT) != GLFW_PRESS)
		key = *bare;
	auto const *found{editor_commands::find(key, command_scopes())};
	if (found == nullptr)
		return false;
	if (auto const letter{Key >= GLFW_KEY_A && Key <= GLFW_KEY_Z}; flying && letter && *with == editor_commands::held::ctrl_shift)
		return false;
	if (false == run_command(found->id) && false == command_enabled(found->id))
		ui()->set_status(std::format("{}: {}", STR(found->label), STR("can't be done now")), true);
	return true;
}
