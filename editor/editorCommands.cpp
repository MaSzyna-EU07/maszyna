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

#include <algorithm>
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
    {command::help, STRN("Keyboard shortcuts"), STRN("A window with all the keys and mouse actions of the editor, grouped by mode of work. F1 opens and closes it at any time."), icon::help, fkey(1), everywhere, group::help},
    {command::area_surroundings, STRN("Surroundings"), STRN("The field of work of the models of the scenery: buildings, trees, everything that isn't a track, a road or the terrain."), icon::work_surroundings, fkey(2), everywhere, group::work_areas},
    {command::area_tracks, STRN("Tracks"), STRN("The field of work of the tracks: laying, plan, switches, signals, the kilometrage and the checks of the line."), icon::work_tracks, fkey(3), everywhere, group::work_areas},
    {command::area_roads, STRN("Roads"), STRN("The field of work of the roads: building them, junctions, level crossings and the points where the road vehicles come and go."), icon::work_roads, fkey(4), everywhere, group::work_areas},
    {command::area_terrain, STRN("Terrain"), STRN("The field of work of the terrain: shaping it, its materials, grass, water, holes and the chunks it is made of."), icon::work_terrain, fkey(5), everywhere, group::work_areas},
    {command::area_catenary, STRN("Catenary"), STRN("The field of work of the catenary: poles with cantilevers, gantries and the wires between them."), icon::work_catenary, fkey(6), everywhere, group::work_areas},
    {command::area_models, STRN("Models"), STRN("The models of the vehicles and of the scenery: their lights, the parts of a vehicle, moving and turning their parts"), icon::work_models, fkey(7), everywhere, group::work_areas},
    {command::area_power, STRN("Power lines"), STRN("The field of work of the power lines (energetyka), by their voltage: nN, the low voltage lines and the street lighting; SN, the medium voltage; WN, the lattice towers of the high voltage. Each with its poles and conductors."), icon::work_power, fkey(8), everywhere, group::work_areas},
    {command::area_geotools, STRN("GeoTools"), STRN("The field of work of the maps: the layers of the map services shown on the ground, the roads, the forests and the tracks laid from the map, the photos taken in the field with a phone."), icon::work_geotools, fkey(10), everywhere, group::work_areas},
    {command::top_view, STRN("Top view, orthographic"), STRN("Switches between the perspective camera and the view straight down without perspective, as on a map. Pressed again, it brings the camera back as it was. In the top view the wheel zooms."), icon::ortho, cs('A'), everywhere, group::view},
    {command::orthophoto, STRN("Orthophoto"), STRN("Turns on the aerial imagery of geoportal.gov.pl under the scenery. It is downloaded around the camera, kept in a cache on the disk and laid out by the origin of the scenery, its place on the map."), icon::orthophoto, {keys::grave_accent, held::nothing}, everywhere, group::map},
    {command::log, STRN("Log"), STRN("The window with the messages of the simulator as they are written to its log file, the newest at the bottom. Warnings and errors of the scenery show up here too."), icon::log, fkey(9), everywhere, group::windows},
    {command::quit, STRN("Quit"), STRN("Asks whether to quit the simulator: Y or Yes quits, N or No leaves the question."), icon::quit, {}, everywhere, group::general},
    {command::leave_editor, STRN("Leave the editor"), STRN("Back to the simulator, the scenery as it is now. What isn't saved stays only until the simulator is closed."), icon::leave_editor, {}, everywhere, group::general},
    {command::minimap, STRN("Minimap"), STRN("A small map of the whole scenery in its own window: the tracks and the camera. A click on it takes the camera there, and the stations (W4) can be found by name."), icon::minimap, fkey(12), everywhere, group::map},
    // file
    {command::new_scenery, STRN("New scenery..."), STRN("Closes this scenery and starts the editor again with the wizard of a new scenery, where you give its name and its place on the map. Save first with Ctrl+S what you want to keep."), icon::new_scenery, cs(keys::insert), everywhere, group::file},
    {command::open_scenery, STRN("Open scenery..."), STRN("Starts the editor again with another scenery, chosen from the scenery folder. Next to the list it shows the description of the scenery chosen and the changelog of its versions, opens one of the versions and deletes a scenery into the recycle bin. With anything here not saved it asks first. Esc closes it."), icon::open_scenery, chord{}, everywhere, group::file},
    {command::save, STRN("Save"), STRN("Writes the changes into the scenery files they came from. The definitions you didn't change stay in the files byte for byte, an edited object is written anew. It works when the scenery was loaded with -edit."), icon::save, ctrl('S'), everywhere, group::file},
    {command::save_version, STRN("Save version..."), STRN("Saves the scenery and makes a version of it in its changelog: a time stamp given at the save, which stays, and a text of what changed since the last version, suggested from the files. It is confirmed before anything is written. Open scenery shows the changelog and goes back to a version."), icon::save_version, chord{}, everywhere, group::file},
    {command::repository, STRN("Repository..."), STRN("Commits the files of this scenery to the repository the game folder is in, git or a working copy of svn: its scenery files, the catenary files, the files the editor makes for it and its heightmap terrain, never the rest of the simulator. The changes are listed with check boxes and the message is suggested from the changelog. git and svn run with your own settings and credentials."), icon::repository, chord{}, everywhere, group::file},
    {command::export_dump, STRN("Export scenery dump"), STRN("Writes the whole scene as the editor holds it to files with _export in their names, next to the scenario. The scenery files aren't changed. Useful to see what the editor has loaded, or as a start for another scenery."), icon::export_dump, csf(11), everywhere, group::file},
    // edit
    {command::undo, STRN("Undo"), STRN("Takes back the last change made in the editor, such as a move, an object added or deleted, or a change of the tracks or the terrain. Pressed again, it goes further back. Ctrl+Y makes a change taken back again."), icon::undo, ctrl('Z'), everywhere, group::edit},
    {command::redo, STRN("Redo"), STRN("Makes the change taken back with Ctrl+Z again, one by one, in the order they were taken back."), icon::redo, ctrl('Y'), everywhere, group::edit},
    {command::delete_selection, STRN("Delete"), STRN("Deletes what's selected: a model, tracks, a piece or a point of a road, a signal or an included scenery template. Ctrl+Z brings it back."), icon::delete_selection, {keys::del, held::nothing}, everywhere, group::edit},
    {command::copy, STRN("Copy"), STRN("Copies the selected models, with all the models of their groups, to the clipboard of the editor. Ctrl+V puts them at the cursor, Ctrl+RMB at the point clicked in the view."), icon::copy, ctrl('C'), models, group::edit},
    {command::paste, STRN("Paste"), STRN("Puts new copies of the copied models at the cursor, set around it as they were around the selected one. Ctrl+RMB in the view pastes them where you click. Each paste makes new copies."), icon::paste, ctrl('V'), models, group::edit},
    {command::group_selection, STRN("Group together"), STRN("Ties the selected models into a group: from now on they move and turn together, and a click on one of them selects them all. First select the models with Shift+LMB."), icon::group, cs('G'), models, group::edit},
    {command::ungroup_selection, STRN("Ungroup"), STRN("Breaks the group of the selected model: each of its models is selected and moved by itself again."), icon::ungroup, cs('U'), models, group::edit},
    {command::drop_to_ground, STRN("Drop to the ground"), STRN("Moves each selected model, and each model of their groups, straight down or up onto the terrain or the object under it. The turn of the models stays as it was."), icon::drop_to_ground, cs(keys::end), everywhere, group::edit},
    {command::fly_to, STRN("Fly to the selected"), STRN("The camera flies smoothly to the selected object and stops a little way off, looking at it."), icon::fly_to, cs('F'), everywhere, group::edit},
    {command::find_track, STRN("Find a track by its name"), STRN("Opens the track panel at the search field: type the name of a track, Polish letters too, and the editor finds it and takes the camera there."), icon::find_track, ctrl('F'), track_tools, group::edit},
    {command::bend_along, STRN("Bend the selected along the track"), STRN("Bends the selected model, such as a platform edge or a fence, along the nearest track, so it follows the curve. How it bends is set in the inspector."), icon::bend_along, cs('B'), models, group::edit},
    // view
    {command::top_view_tracks, STRN("Tracks in the top view"), STRN("How the tracks are drawn in the top view, in turn: whole, without the ballast, the rails only."), icon::ortho_tracks, cs(keys::equal), everywhere, group::view},
    {command::track_colours, STRN("Track colours"), STRN("What the colour of a track tells, in turn: nothing, its radius in m, its speed in km/h, its grade in per mille."), icon::track_colours, csd(6), everywhere, group::view},
    {command::track_labels, STRN("Track labels in the top view"), STRN("In the top view, zoomed in, the curves show their radius and length and the switches their name and type, as on a track plan. Where labels would overlap, some are left out."), icon::track_labels, csd(7), everywhere, group::view},
    {command::show_lanes, STRN("Show lanes"), STRN("Draws on the roads the lanes the road vehicles drive along, so you can check where they go at junctions and roundabouts."), icon::lanes, csd(8), everywhere, group::view},
    {command::cursor_capture, STRN("Cursor drawn into the picture (streams)"), STRN("The editor draws the mouse pointer into the picture itself, so it is seen by those who watch a stream or a recording of the window: Discord, OBS and the capture of the system leave the pointer of the system out."), icon::cursor_capture, csd(9), everywhere, group::view},
    {command::structure_gauge, STRN("Structure gauge"), STRN("A window that checks the models along the tracks against the structure gauge and over the roads against the clearance, and lists those that stick into them, so they can be moved."), icon::gauge, csd(0), everywhere, group::view},
    {command::weather_time, STRN("Weather and time"), STRN("Sets the time of day, the day of the year, the visibility, the clouds and the air temperature, to see the scenery in the editor as it will look at that time. It doesn't change the scenery files."), icon::weather, csf(4), everywhere, group::view},
    {command::wireframe, STRN("Wireframe"), STRN("Draws the scene as the edges of its triangles, to see where the surfaces really lie: the ballast against the terrain, say. Pressed again, it draws them whole."), icon::wireframe, cs('O'), everywhere, group::view},
    {command::context_card, STRN("Context card on right click"), STRN("A short click of the right mouse button in the view opens a card of the one selected element beside it: its most used properties to change, and its commands. Held, the button turns the camera as before. Off, the right button works as it did without the card."), icon::context_card, cs(keys::home), everywhere, group::view},
    // map
    {command::orthophoto_first, STRN("Download what the camera sees first"), STRN("The tiles of the orthophoto the camera looks at are downloaded before all the others waiting."), icon::download_first, cs(keys::grave_accent), everywhere, group::map},
    {command::orthophoto_settings, STRN("External data..."), STRN("Opens External data in GeoTools: where the scenery lies, the download area, the aerial photos and the terrain model."), icon::orthophoto_settings, csf(8), everywhere, group::map},
    {command::drop_instances, STRN("Put all instances of the selected model on the ground"), STRN("Every model in the scenery made from the same file as the selected one is moved straight down or up to the ground under it. Useful after the terrain has changed under many copies of one model."), icon::drop_instances, cs(keys::slash), models, group::map},
    // windows
    {command::tutorial, STRN("Tutorial"), STRN("Short lessons, each with a picture of the keys and the mouse, from the camera and the first track to a whole line, the terrain and saving. The lessons done are ticked off."), icon::tutorial, csf(1), everywhere, group::help},
    {command::editor_settings, STRN("Editor Settings"), STRN("The settings of the editor, such as the colours of the interface, the node bank and the signals. They are kept in eu07_editor.ini in the user's profile and come back at the next start."), icon::settings, csf(2), everywhere, group::windows},
    {command::change_history, STRN("Change History"), STRN("The window of the changes made in this session, the newest at the end, which Ctrl+Z takes back one by one. In it you set how many changes are kept and how far from the camera an object may be placed."), icon::history, csf(3), everywhere, group::windows},
    {command::layers, STRN("Layers"), STRN("The files the scenery is made of (the scenery and its includes) and the base layers of the map. Here you choose which file new objects go to, hide a layer and save."), icon::layers, csf(5), everywhere, group::windows},
    {command::scene, STRN("Scene"), STRN("What the scene holds, by its kind and name, with a search. From here you select an object without looking for it in the view."), icon::scene, csf(6), everywhere, group::windows},
    {command::node_bank, STRN("Node bank"), STRN("The bank of what can be placed: models, tracks and scenery templates, in groups with previews. Choose one, then click in the view to put it there."), icon::node_bank, cs(keys::left_bracket), everywhere, group::windows},
    {command::model_sets, STRN("Model sets"), STRN("Sets of models put down at random, such as several kinds of trees or houses: at each click one model of the set is picked, so the place doesn't look copied."), icon::model_sets, cs(keys::right_bracket), everywhere, group::windows},
    {command::include_database, STRN("Include database"), STRN("The descriptions of the scenery templates (includes): what parameters they take and what the parameters mean, so the editor shows them as named fields. Only the descriptions are kept, the templates aren't changed."), icon::include_database, cs(keys::backslash), everywhere, group::windows},
    {command::memory_cells, STRN("Memory cells"), STRN("Looks up the memory cells of the scenery, shows what's in them and sets it by hand"), icon::memory_cells, cs(keys::semicolon), everywhere, group::windows},
    {command::tool_options, STRN("Tool options"), STRN("The settings of the tool in use, such as the radius and the type of a track, the profile of a road or the brush of the terrain. What it shows changes with the tool."), icon::tool_options, cs(keys::comma), everywhere, group::windows},
    {command::inspector, STRN("Inspector"), STRN("The properties of what is selected: its position and turn, the model and its textures, the parameters of a track and more. A change made here goes into the scene at once and Ctrl+Z takes it back."), icon::inspector, cs(keys::period), everywhere, group::windows},
    {command::reset_layout, STRN("Reset window layout"), STRN("Puts all the windows and docks of the editor back where they are at the first start."), icon::reset_layout, cs(keys::minus), everywhere, group::windows},
    {command::docks, STRN("Unpin all docks"), STRN("Unpinned, the docks hide at the edges of the screen and slide out when the cursor comes to them, leaving more room for the view. Pinned, they stay open."), icon::docks, cs(keys::space), everywhere, group::windows},
    {command::ascii_names, STRN("Track names outside of ASCII..."), STRN("The tracks whose names have Polish letters or other characters outside of ASCII, and what an ASCII name would collide with; nothing is changed"), icon::ascii_names, cs(keys::apostrophe), everywhere, group::windows},
    // general
    {command::logging, STRN("Logging to log.txt"), STRN("Writes the messages of the simulator to its log file: log.txt in the game folder, or a file for each run in the logs folder when the simulator keeps them apart. Turned off, nothing more is written there until it's turned on again. The choice lasts until the simulator is closed."), icon::logging, csf(9), everywhere, group::general},
    {command::screenshot, STRN("Screenshot"), STRN("Saves the picture of the window as a PNG file in the screenshots folder, named by the date and time. The file is written in the background, a moment after the click."), icon::screenshot, csf(10), everywhere, group::general},
    {command::debug_mode, STRN("Debug mode"), STRN("Turns the debug mode of the simulator on or off. It shows more in the windows and the log and allows the debug commands, such as the jump in time. In View > Interface > Windows it adds the ImGui Demo and the Headlight config."), icon::debug_mode, csf(12), everywhere, group::general},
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
    {command::tracks_station, STRN("Station"), STRN("A station of the scenery: LMB on a switch lays it out as a schematic. Its name and code, the numbers of its switches and tracks, its track circuits"), icon::station, csd(1), tracks, group::tracks_tools},
    {command::tracks_station_signals, STRN("Station signals"), STRN("The signals of a whole station placed at once, named after its code, and what its signalling lacks: LMB on a switch opens the station"), icon::station_signals, csd(2), tracks, group::tracks_tools},
    {command::tracks_line_block, STRN("Line block"), STRN("The block of the lines out of a station: its block signals, warning discs and block sections"), icon::line_block, csd(3), tracks, group::tracks_tools},
    // the roads
    {command::roads_profile, STRN("Profile of the road"), STRN("The vertical profile of the selected road in a window of its own: its nodes dragged, levelled, given a grade in per cent or a vertical curve."), icon::road_profile, cs('P'), roads, group::roads_tools},
    {command::roads_split, STRN("Split the road"), STRN("The selected road split at the cursor, or a point of the road made there."), icon::road_split, cs('K'), roads, group::roads_tools},
    // the catenary
    {command::catenary_continue, STRN("Continue the chain"), STRN("The chain of the poles goes on from the selected pole."), icon::chain_continue, cs('C'), catenary, group::catenary_tools},
    {command::catenary_swap, STRN("Swap the cantilevers"), STRN("The short and the long cantilever swapped: of the selected pole, the anchor, the gantry, or of the next pole."), icon::cantilever_swap, cs('X'), catenary, group::catenary_tools},
    {command::catenary_span_step, STRN("Next span"), STRN("Where the next pole goes, in turn: at the cursor, at the recommended span from the last one, at the span set in the panel, in m."), icon::span_step, cs('D'), catenary, group::catenary_tools},
    // the ride along a track
    {command::ride_start, STRN("Ride along the track"), STRN("The camera rides along the track under the cursor, as a train would: W and S drive, A and D go to the track alongside. Press again to leave it."), icon::ride, cs('Y'), everywhere, group::ride_tools},
    {command::ride_way, STRN("Choose the way at the switch"), STRN("Which way the ride goes at the next switch ahead."), icon::ride_way, cs('Z'), ride, group::ride_tools},
    // the power lines
    {command::power_pole, STRN("Pole"), STRN("LMB on the ground puts the pole chosen in the tool options there; with the conductor carried on, the line runs on to it from the pole put down before."), icon::power_pole, cs('S'), power, group::power_tools},
    {command::power_wire, STRN("Conductor"), STRN("The poles clicked one after another with LMB get the conductor chosen in the tool options hung between them; Enter or Esc ends the line."), icon::power_wire, cs('P'), power, group::power_tools},
    {command::catenary_hang, STRN("Hang the wires to another pole"), STRN("The span from the selected pole is hung to the poles clicked after it; pressed again, it stops."), icon::wires, cs('H'), catenary, group::catenary_tools},
    {command::catenary_next_remark, STRN("Next remark"), STRN("The camera flies to the pole of the next remark of the checks of the catenary, in turn."), icon::place, cs('N'), catenary, group::catenary_tools},
    // of the menus and the toolbar alone
    {command::tracks_norms, STRN("Norms check"), STRN("The geometry of the tracks checked against the norms of the line: which straights, curves, ramps and grades don't meet them, and by how much. Nothing is changed by it."), icon::norms, {}, tracks, group::tracks_tools},
    {command::project_setup, STRN("Norms..."), STRN("The norms, the speed of the line, the traffic, the kind of the track, the gauge and the rail the track tools go by. Kept with the scenery."), icon::project_setup, {}, everywhere, group::map},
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

entry const *find(chord const &Key, std::uint16_t const Active)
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

std::optional<chord> from_bare(int const Key)
{
	if (Key == keys::letter('O'))
		return cs('A');
	if (Key == keys::letter('V'))
		return cs('S');
	if (Key == keys::letter('A') || Key == keys::letter('S'))
		return std::nullopt;
	if ((Key >= keys::letter_a && Key <= keys::letter('Z')) || (Key >= keys::digit_0 && Key <= keys::digit(9)) || Key == keys::end)
		return chord{Key, held::ctrl_shift};
	return std::nullopt;
}

std::string shown(chord const &Key)
{
	if (Key.with != held::ctrl_shift)
		return text(Key);
	if (Key.key == keys::letter('A'))
		return "O";
	if (Key.key == keys::letter('S'))
		return "V";
	if (Key.key != keys::letter('O') && Key.key != keys::letter('V') && from_bare(Key.key).has_value())
		return key_name(Key.key);
	return text(Key);
}

char const *key_text(command const Id)
{
	// built once, on the first call: the table doesn't change while the editor runs
	static auto const texts{[]() {
		std::array<std::string, table.size()> result;
		for (std::size_t index = 0; index < table.size(); ++index)
			result[index] = shown(table[index].key);
		return result;
	}()};
	return texts[static_cast<std::size_t>(Id)].c_str();
}

bool allowed(chord const &Key)
{
	switch (Key.with)
	{
	case held::nothing:
		// the function keys, Delete and ~ (the orthophoto)
		return (Key.key >= keys::f1 && Key.key <= keys::function(12)) || Key.key == keys::del || Key.key == keys::grave_accent;
	case held::ctrl:
		for (char const letter : {'C', 'V', 'Z', 'Y', 'X', 'A', 'S', 'F'})
			if (Key.key == keys::letter(letter))
				return true;
		return false;
	default:
		return Key.key != 0;
	}
}

bool toggles(command const Id)
{
	using enum command;
	// what's done once; every other command turns something on and off
	static constexpr std::array once{new_scenery,
	                                 open_scenery,
	                                 save,
	                                 save_version,
	                                 repository,
	                                 export_dump,
	                                 undo,
	                                 redo,
	                                 delete_selection,
	                                 copy,
	                                 paste,
	                                 group_selection,
	                                 ungroup_selection,
	                                 drop_to_ground,
	                                 fly_to,
	                                 find_track,
	                                 bend_along,
	                                 top_view_tracks,
	                                 track_colours,
	                                 orthophoto_first,
	                                 drop_instances,
	                                 model_sets,
	                                 reset_layout,
	                                 screenshot,
	                                 leave_editor,
	                                 tracks_throw_switch,
	                                 tracks_split,
	                                 tracks_take_properties,
	                                 tracks_paste_properties,
	                                 roads_split,
	                                 catenary_continue,
	                                 catenary_swap,
	                                 catenary_span_step,
                                 catenary_hang,
                                 catenary_next_remark,
	                                 ride_way};
	return std::ranges::find(once, Id) == once.end();
}

std::string scopes_text(std::uint16_t const Where)
{
	if ((Where & everywhere) == everywhere)
		return "everywhere";
	std::string result;
	auto const add = [&result, Where](std::uint16_t const Bit, char const *Name) {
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
	add(model_editor, "models");
	add(power, "power lines");
	add(geotools, "GeoTools");
	add(ride, "ride");
	return result;
}

} // namespace editor_commands
