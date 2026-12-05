/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "editor/editorCommands.hpp"

#include <array>
#include <format>

namespace editor_commands
{

namespace
{

using editor_icons::icon;

constexpr chord fkey(int const Number)
{
	return {keys::function(Number), held::nothing};
}
constexpr chord ctrl(char const Letter)
{
	return {keys::letter(Letter), held::ctrl};
}
constexpr chord cs(int const Key)
{
	return {Key, held::ctrl_shift};
}
constexpr chord cs(char const Letter)
{
	return {keys::letter(Letter), held::ctrl_shift};
}
constexpr chord csd(int const Digit)
{
	return {keys::digit(Digit), held::ctrl_shift};
}
constexpr chord csf(int const Number)
{
	return {keys::function(Number), held::ctrl_shift};
}

// the msgids are marked for the translations (STRN) and looked up where they're shown
#ifndef STRN
#define STRN(x) x
#endif

constexpr std::array<entry, static_cast<std::size_t>(command::count)> table{{
    // the main functions
    {command::help, STRN("Keyboard shortcuts"), STRN("The window with every key and mouse action of the editor, grouped by the field of work. Press again to close it."), icon::help, fkey(1), everywhere, group::help},
    {command::area_surroundings, STRN("Surroundings"), STRN("The field of work of the models of the scenery: buildings, trees, everything that isn't a track, a road or the terrain."), icon::work_surroundings, fkey(2), everywhere, group::work_areas},
    {command::area_tracks, STRN("Tracks"), STRN("The field of work of the tracks: laying, plan, switches, signals, the kilometrage and the checks of the line."), icon::work_tracks, fkey(3), everywhere, group::work_areas},
    {command::area_roads, STRN("Roads"), STRN("The field of work of the roads: building them, junctions, level crossings and the points where the road vehicles come and go."), icon::work_roads, fkey(4), everywhere, group::work_areas},
    {command::area_terrain, STRN("Terrain"), STRN("The field of work of the terrain: shaping it, its materials, grass, water, holes and the chunks it is made of."), icon::work_terrain, fkey(5), everywhere, group::work_areas},
    {command::area_catenary, STRN("Catenary"), STRN("The field of work of the catenary: poles with cantilevers, gantries and the wires between them."), icon::work_catenary, fkey(6), everywhere, group::work_areas},
    {command::top_view, STRN("Top view, orthographic"), STRN("The view from straight above, without perspective, as a map. Press again for the view in perspective."), icon::ortho, fkey(7), everywhere, group::view},
    {command::orthophoto, STRN("Orthophoto"), STRN("The aerial photo of geoportal.gov.pl laid under the scenery by its place on the map. It is downloaded around the camera and kept on the disk."), icon::orthophoto, fkey(8), everywhere, group::map},
    {command::log, STRN("Log"), STRN("The window of the log: what the simulator and the editor wrote, the warnings and the errors."), icon::log, fkey(9), everywhere, group::windows},
    {command::quit, STRN("Quit"), STRN("Asks whether to close the simulator. What isn't saved is lost."), icon::quit, fkey(10), everywhere, group::general},
    {command::leave_editor, STRN("Leave the editor"), STRN("Back to the simulator, the scenery as it is now. What isn't saved stays only until the simulator is closed."), icon::leave_editor, fkey(11), everywhere, group::general},
    {command::minimap, STRN("Minimap"), STRN("The map of the scenery around the camera with the names of the stations; a click on it takes the camera there."), icon::minimap, fkey(12), everywhere, group::map},
    // file
    {command::new_scenery, STRN("New scenery..."), STRN("Starts a new, empty scenery. The simulator is started again for it; the scenery open now is closed."), icon::new_scenery, cs(keys::insert), everywhere, group::file},
    {command::open_scenery, STRN("Open scenery..."), STRN("Opens another scenery in the editor. The simulator is started again for it; the scenery open now is closed."), icon::open_scenery, cs(keys::home), everywhere, group::file},
    {command::save, STRN("Save"), STRN("Writes the changes into the files of the scenery. Only what was changed is written again, the rest of the files stays byte for byte."), icon::save, ctrl('S'), everywhere, group::file},
    {command::export_dump, STRN("Export scenery dump"), STRN("Writes the whole scenery as it is loaded into one text file, to look for faults in it. The files of the scenery aren't changed."), icon::export_dump, csf(11), everywhere, group::file},
    // edit
    {command::undo, STRN("Undo"), STRN("Takes the last change back. Not while something is being dragged."), icon::undo, ctrl('Z'), everywhere, group::edit},
    {command::redo, STRN("Redo"), STRN("Makes the change taken back again."), icon::redo, ctrl('Y'), everywhere, group::edit},
    {command::delete_selection, STRN("Delete"), STRN("Deletes what is selected: models, a track or tracks, a road, a pole, a signal or the chunks of the terrain."), icon::delete_selection, {keys::del, held::nothing}, everywhere, group::edit},
    {command::copy, STRN("Copy"), STRN("Copies the selected models, to be pasted elsewhere."), icon::copy, ctrl('C'), models, group::edit},
    {command::paste, STRN("Paste"), STRN("Pastes the models copied where the cursor points on the ground."), icon::paste, ctrl('V'), models, group::edit},
    {command::group_selection, STRN("Group together"), STRN("Joins the selected models into a group, selected and moved as one."), icon::group, cs('G'), models, group::edit},
    {command::ungroup_selection, STRN("Ungroup"), STRN("Takes the selected group apart into its models."), icon::ungroup, cs('U'), models, group::edit},
    {command::drop_to_ground, STRN("Drop to the ground"), STRN("Puts the selected models down onto the ground or the surface under them."), icon::drop_to_ground, cs(keys::end), everywhere, group::edit},
    {command::fly_to, STRN("Fly to the selected"), STRN("The camera flies to what is selected and looks at it."), icon::fly_to, cs('F'), everywhere, group::edit},
    {command::find_track, STRN("Find a track by its name"), STRN("Puts the cursor into the search of the tracks: a track found by its name is selected and the camera flies to it."), icon::find_track, ctrl('F'), track_tools, group::edit},
    {command::bend_along, STRN("Bend the selected along the track"), STRN("Bends the selected model along the track under it, as a fence or a platform edge follows the curve."), icon::bend_along, cs('B'), models, group::edit},
    // view
    {command::top_view_tracks, STRN("Tracks in the top view"), STRN("How the tracks are drawn in the top view, in turn: whole, without the ballast, the rails only."), icon::ortho_tracks, csf(7), everywhere, group::view},
    {command::track_colours, STRN("Track colours"), STRN("What the colour of a track tells, in turn: nothing, its radius in m, its speed in km/h, its grade in per mille."), icon::track_colours, csd(6), everywhere, group::view},
    {command::track_labels, STRN("Track labels in the top view"), STRN("The names of the tracks written over them in the top view."), icon::track_labels, csd(7), everywhere, group::view},
    {command::show_lanes, STRN("Show lanes"), STRN("The lanes of the roads drawn as the paths the road vehicles take."), icon::lanes, csd(8), everywhere, group::view},
    {command::cursor_capture, STRN("Cursor drawn into the picture (streams)"), STRN("The cursor drawn into the picture of the editor, so a stream or a recording of the window shows it."), icon::cursor_capture, csd(9), everywhere, group::view},
    {command::structure_gauge, STRN("Structure gauge"), STRN("The window of the structure gauge: the outline the vehicles need, checked along the selected track against what stands by it."), icon::gauge, csd(0), everywhere, group::view},
    {command::weather_time, STRN("Weather and time"), STRN("The window of the weather and the time of the day in the editor: the hour, the date, the clouds, the fog, the rain or snow."), icon::weather, csf(4), everywhere, group::view},
    // map
    {command::orthophoto_first, STRN("Download what the camera sees first"), STRN("The tiles of the orthophoto the camera looks at are downloaded before all the others waiting."), icon::download_first, cs(keys::grave_accent), everywhere, group::map},
    {command::orthophoto_settings, STRN("Orthophoto settings..."), STRN("The window of the settings of the orthophoto: its opacity, the range downloaded and further WMS layers of your own."), icon::orthophoto_settings, csf(8), everywhere, group::map},
    {command::drop_instances, STRN("Put all instances of the selected model on the ground"), STRN("Every model of the scenery of the same file as the selected one is put down onto the ground under it."), icon::drop_instances, cs(keys::slash), models, group::map},
    // windows
    {command::tutorial, STRN("Tutorial"), STRN("Short lessons, each with a picture of the keys and the mouse, from the camera and the first track to a whole line, the terrain and saving."), icon::tutorial, csf(1), everywhere, group::help},
    {command::editor_settings, STRN("Editor Settings"), STRN("The window of the settings of the editor: the camera, the colours, the keys of flying, the terrain and the tracks."), icon::settings, csf(2), everywhere, group::windows},
    {command::change_history, STRN("Change History"), STRN("The window with the list of the changes made, which Undo takes back one by one, and how many are kept."), icon::history, csf(3), everywhere, group::windows},
    {command::layers, STRN("Layers"), STRN("The files the scenery is made of, the layer new things go into, and the base layers under the scenery."), icon::layers, csf(5), everywhere, group::windows},
    {command::scene, STRN("Scene"), STRN("The objects of the scenery by layer and group, found by name or uuid: a click selects one, a double click flies to it."), icon::scene, csf(6), everywhere, group::windows},
    {command::node_bank, STRN("Node bank"), STRN("The models to put into the scenery, found by name and kept in groups."), icon::node_bank, cs(keys::left_bracket), everywhere, group::windows},
    {command::model_sets, STRN("Model sets"), STRN("Sets of models put down at random, such as several kinds of trees or houses: at each click one model of the set is picked."), icon::model_sets, cs(keys::right_bracket), everywhere, group::windows},
    {command::include_database, STRN("Include database"), STRN("The descriptions of the scenery templates (includes): their parameters and what they mean, shown as named fields."), icon::include_database, cs(keys::backslash), everywhere, group::windows},
    {command::memory_cells, STRN("Memory cells"), STRN("The memory cells of the scenery and what they hold, for the events and the scenarios."), icon::memory_cells, cs(keys::semicolon), everywhere, group::windows},
    {command::tool_options, STRN("Tool options"), STRN("The settings of the tool in use, such as the radius of a track, the profile of a road or the brush of the terrain."), icon::tool_options, cs(keys::comma), everywhere, group::windows},
    {command::inspector, STRN("Inspector"), STRN("The properties of what is selected: its position and turn, the model and its textures, the parameters of a track."), icon::inspector, cs(keys::period), everywhere, group::windows},
    {command::reset_layout, STRN("Reset window layout"), STRN("The windows docked back in their first places, at the sizes they had."), icon::reset_layout, cs(keys::minus), everywhere, group::windows},
    {command::docks, STRN("Unpin all docks"), STRN("All the docked windows hidden at the edges of the window, for the most of the view, or pinned back."), icon::docks, cs(keys::space), everywhere, group::windows},
    {command::ascii_names, STRN("Track names outside of ASCII..."), STRN("Lists the tracks whose names have letters beyond ASCII, which older programs read wrong, and renames them."), icon::ascii_names, cs(keys::apostrophe), everywhere, group::windows},
    // general
    {command::logging, STRN("Logging to log.txt"), STRN("What the log shows is written into the file log.txt as well."), icon::logging, csf(9), everywhere, group::general},
    {command::screenshot, STRN("Screenshot"), STRN("A picture of the window written into the folder of the screenshots."), icon::screenshot, csf(10), everywhere, group::general},
    {command::debug_mode, STRN("Debug mode"), STRN("The debug mode of the simulator: windows and information for looking for faults."), icon::debug_mode, csf(12), everywhere, group::general},
    // the gizmo
    {command::gizmo_translate, STRN("Translate"), STRN("The gizmo moves what is selected: drag an arrow along its axis or a square in its plane, in m."), icon::translate, cs('Q'), everywhere, group::gizmo},
    {command::gizmo_rotate, STRN("Rotate"), STRN("The gizmo turns what is selected: drag a ring around its axis, in degrees."), icon::rotate, cs('W'), everywhere, group::gizmo},
    {command::gizmo_scale, STRN("Scale"), STRN("The gizmo scales what is selected: drag a box along its axis, 1 is the size of the model."), icon::scale, cs('E'), everywhere, group::gizmo},
    {command::gizmo_local, STRN("Local space"), STRN("The axes of the gizmo along the model turned, or along the axes of the world."), icon::local_space, cs('R'), everywhere, group::gizmo},
    // the tools of the surroundings
    {command::surroundings_select, STRN("Select"), STRN("LMB selects a model, Shift+LMB adds another one to the selection. The gizmo moves, turns and scales what is selected."), icon::select, csd(1), models, group::surroundings_tools},
    {command::surroundings_insert, STRN("Insert"), STRN("LMB puts the model chosen in the node bank where you click."), icon::insert, csd(2), models, group::surroundings_tools},
    {command::surroundings_brush, STRN("Brush"), STRN("Dragged with LMB, it scatters the models chosen in the node bank over the ground, as the tool options set."), icon::brush, csd(3), models, group::surroundings_tools},
    {command::surroundings_fill, STRN("Area fill"), STRN("LMB adds the points of the outline of an area, which is then filled with the models of a set."), icon::area_fill, csd(4), models, group::surroundings_tools},
    {command::surroundings_copy_to_bank, STRN("Copy to bank"), STRN("LMB on a model in the scene copies it into the node bank, to be put down again elsewhere."), icon::copy_to_bank, csd(5), models, group::surroundings_tools},
    // the tools of the tracks
    {command::tracks_lay, STRN("Lay track"), STRN("Lays new track through the clicked points, on the ground or from a free end of a track."), icon::lay_track, cs('L'), tracks, group::tracks_tools},
    {command::tracks_plan, STRN("Plan"), STRN("The plan of the line laid: LMB on a straight drags its ends or the middle, on a curve its vertex and radius."), icon::curve, cs('G'), tracks, group::tracks_tools},
    {command::tracks_switch, STRN("Switch"), STRN("Puts switches into a straight or a curve: press on it and drag along the way the switch goes."), icon::turnout, cs('T'), tracks, group::tracks_tools},
    {command::tracks_parallel, STRN("Parallel"), STRN("A second track beside a track: LMB on it, then the side and the spacing in m."), icon::parallel, cs('N'), tracks, group::tracks_tools},
    {command::tracks_turntable, STRN("Turntable"), STRN("Places a turntable, leads tracks out of it and fits the tracks around to it."), icon::turntable, cs('U'), tracks, group::tracks_tools},
    {command::tracks_signals, STRN("Signals"), STRN("Signals placed by hand from the templates: LMB by a track places the one chosen, a signal dragged slides along its track."), icon::signal, cs('I'), tracks, group::tracks_tools},
    {command::tracks_kilometrage, STRN("Kilometrage"), STRN("The km of the railway lines: LMB on a track puts a point of the km there, a jump of the km too."), icon::kilometrage, cs('X'), tracks, group::tracks_tools},
    {command::tracks_posts, STRN("Posts"), STRN("Along the track: the hectometre posts every 100 m, the W17 fouling point markers, trainsets."), icon::objects, cs('B'), tracks, group::tracks_tools},
    {command::tracks_profile, STRN("Profile"), STRN("The vertical profile of the line: its grades in per mille and the vertical curves, in a window under the view."), icon::profile, cs('P'), tracks, group::tracks_tools},
    {command::tracks_speed, STRN("Speed"), STRN("The speed limits of the tracks in km/h against the speed their geometry allows."), icon::speed, cs('S'), tracks, group::tracks_tools},
    {command::tracks_joints, STRN("Joints"), STRN("Ends of the tracks which almost meet, steps, kinks, jumps of the cant and of the grade at the joints."), icon::joints, cs('J'), tracks, group::tracks_tools},
    {command::tracks_tape, STRN("Tape measure"), STRN("Measures in the view: LMB at the start and at the end, the distance in m and the difference of the heights."), icon::tape_measure, cs('M'), track_tools, group::tracks_tools},
    {command::tracks_throw_switch, STRN("Throw the switch"), STRN("The selected switch thrown over to its other way."), icon::throw_switch, cs('H'), tracks, group::tracks_tools},
    {command::tracks_split, STRN("Split here"), STRN("The selected track split in two at the spot under the cursor."), icon::split, cs('K'), tracks, group::tracks_tools},
    {command::tracks_take_properties, STRN("Take its properties"), STRN("Takes the properties of the selected track, or of the one under the cursor: its textures, the trackbed, the speed."), icon::take_properties, cs('C'), tracks, group::tracks_tools},
    {command::tracks_paste_properties, STRN("Paste the properties"), STRN("Sets the properties taken from a track on the selected tracks."), icon::paste_properties, cs('V'), tracks, group::tracks_tools},
    // the roads
    {command::roads_profile, STRN("Profile of the road"), STRN("The vertical profile of the selected road in a window of its own: its nodes dragged, levelled, given a grade in per cent or a vertical curve."), icon::road_profile, cs('P'), roads, group::roads_tools},
    {command::roads_split, STRN("Split the road"), STRN("The selected road split at the cursor, or a point of the road made there."), icon::road_split, cs('K'), roads, group::roads_tools},
    // the catenary
    {command::catenary_continue, STRN("Continue the chain"), STRN("The chain of the poles goes on from the selected pole."), icon::chain_continue, cs('C'), catenary, group::catenary_tools},
    {command::catenary_swap, STRN("Swap the cantilevers"), STRN("The short and the long cantilever swapped: of the selected pole, the anchor, the gantry, or of the next pole."), icon::cantilever_swap, cs('X'), catenary, group::catenary_tools},
    {command::catenary_span_step, STRN("Next span"), STRN("Where the next pole goes, in turn: at the cursor, at the recommended span from the last one, at the span set in the panel, in m."), icon::span_step, cs('D'), catenary, group::catenary_tools},
    // the ride along a track
    {command::ride_start, STRN("Ride along the track"), STRN("The camera rides along the track under the cursor, as a train would: W and S drive, A and D go to the track alongside. Press again to leave it."), icon::ride, cs('Y'), everywhere, group::ride},
    {command::ride_way, STRN("Choose the way at the switch"), STRN("Which way the ride goes at the next switch ahead."), icon::ride_way, cs('Z'), ride, group::ride},
}};

// the table is in the order of the commands, so a command is found by its number
constexpr bool in_order()
{
	for (std::size_t index = 0; index < table.size(); ++index)
		if (table[index].id != static_cast<command>(index))
			return false;
	return true;
}
static_assert(in_order(), "the table of the commands is in the order of the enum");

std::string key_name(int const Key)
{
	if (Key >= keys::letter_a && Key <= keys::letter('Z'))
		return std::string(1, static_cast<char>('A' + (Key - keys::letter_a)));
	if (Key >= keys::digit_0 && Key <= keys::digit(9))
		return std::string(1, static_cast<char>('0' + (Key - keys::digit_0)));
	if (Key >= keys::f1 && Key <= keys::function(12))
		return std::format("F{}", Key - keys::f1 + 1);
	switch (Key)
	{
	case keys::space:
		return "Space";
	case keys::apostrophe:
		return "'";
	case keys::comma:
		return ",";
	case keys::minus:
		return "-";
	case keys::period:
		return ".";
	case keys::slash:
		return "/";
	case keys::semicolon:
		return ";";
	case keys::equal:
		return "=";
	case keys::left_bracket:
		return "[";
	case keys::backslash:
		return "\\";
	case keys::right_bracket:
		return "]";
	case keys::grave_accent:
		return "`";
	case keys::escape:
		return "Esc";
	case keys::enter:
		return "Enter";
	case keys::tab:
		return "Tab";
	case keys::backspace:
		return "Backspace";
	case keys::insert:
		return "Insert";
	case keys::del:
		return "Del";
	case keys::home:
		return "Home";
	case keys::end:
		return "End";
	case keys::print_screen:
		return "PrtScr";
	default:
		return "?";
	}
}

} // namespace

std::span<entry const> all()
{
	return table;
}

entry const &of(command const Id)
{
	return table[static_cast<std::size_t>(Id)];
}

entry const *find(chord const &Key, std::uint8_t const Active)
{
	if (Key.key == 0)
		return nullptr;
	for (auto const &item : table)
		if (item.key == Key && (item.where & Active) != 0)
			return &item;
	return nullptr;
}

std::string text(chord const &Key)
{
	if (Key.key == 0)
		return {};
	switch (Key.with)
	{
	case held::ctrl:
		return "Ctrl+" + key_name(Key.key);
	case held::ctrl_shift:
		return "Ctrl+Shift+" + key_name(Key.key);
	default:
		return key_name(Key.key);
	}
}

bool allowed(chord const &Key)
{
	switch (Key.with)
	{
	case held::nothing:
		return (Key.key >= keys::f1 && Key.key <= keys::function(12)) || Key.key == keys::del;
	case held::ctrl:
		for (char const letter : {'C', 'V', 'Z', 'Y', 'X', 'A', 'S', 'F'})
			if (Key.key == keys::letter(letter))
				return true;
		return false;
	default:
		return Key.key != 0;
	}
}

std::string scopes_text(std::uint8_t const Where)
{
	if ((Where & everywhere) == everywhere)
		return "everywhere";
	std::string result;
	auto const add = [&result, Where](std::uint8_t const Bit, char const *Name) {
		if ((Where & Bit) == 0)
			return;
		if (false == result.empty())
			result += ", ";
		result += Name;
	};
	add(surroundings, "surroundings");
	add(tracks, "tracks");
	add(roads, "roads");
	add(terrain, "terrain");
	add(catenary, "catenary");
	add(ride, "ride");
	return result;
}

} // namespace editor_commands
