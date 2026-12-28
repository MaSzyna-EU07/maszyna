/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

// the list of the icons of the scenery editor, without imgui, so the table of the commands and its tests can name them
namespace editor_icons
{

// in the order of the cells of editor_icons.png
enum class icon
{
	select,
	insert,
	brush,
	area_fill,
	copy_to_bank,
	translate,
	rotate,
	scale,
	local_space,
	ortho,
	perspective,
	sculpt,
	smooth,
	chunks,
	orthophoto,
	road,
	place,
	lanes,
	lay_track,
	turnout,
	straight,
	curve,
	signal,
	objects,
	vehicle,
	profile,
	speed,
	joints,
	infra,
	gauge,
	turntable,
	parallel,
	station,
	kilometrage,
	more,
	// the fields of work
	work_surroundings,
	work_tracks,
	work_roads,
	work_terrain,
	// the tools of the signalling beside signal and station
	station_signals,
	line_block,
	// the tools of the terrain added later, at the end so the other cells stay where they were
	hole,
	grass,
	// the catenary, added after the terrain tools for the same reason
	catenary,
	work_catenary,
	gantry,
	wires,
	// the models, after the catenary for the same reason
	work_models,
	light,
	pantograph,
	parts_tree,
	animation,
	// the pages of the catenary that shared an icon (the user 2026-12-13), at the end for the same reason
	semi_gantry,
	anchor,
	earthing,
	power,
	// the commands of the editor (editor/editorCommands.hpp), added at the end for the same reason
	help,
	log,
	quit,
	leave_editor,
	minimap,
	export_dump,
	debug_mode,
	save,
	undo,
	redo,
	copy,
	paste,
	delete_selection,
	group,
	ungroup,
	fly_to,
	drop_to_ground,
	docks,
	ride,
	download_first,
	screenshot,
	new_scenery,
	open_scenery,
	tutorial,
	settings,
	history,
	weather,
	layers,
	scene,
	node_bank,
	model_sets,
	include_database,
	memory_cells,
	reset_layout,
	tool_options,
	inspector,
	track_labels,
	cursor_capture,
	track_colours,
	ortho_tracks,
	ascii_names,
	logging,
	drop_instances,
	orthophoto_settings,
	bend_along,
	find_track,
	tape_measure,
	throw_switch,
	split,
	take_properties,
	paste_properties,
	ride_way,
	no_gizmo,
	chain_continue,
	cantilever_swap,
	span_step,
	road_profile,
	road_split,
	track_presets,
	// the tools of the terrain
	terrain_paint,
	terrain_level,
	terrain_water,
	terrain_fill,
	terrain_fields,
	terrain_restore,
	// the wireframe of the scene, staging's F8 brought into the commands
	wireframe,
	// the power lines (energetyka): the field of work, its pages by the voltage, its tools
	work_power,
	power_low,
	power_medium,
	power_high,
	power_pole,
	power_wire,
	// File / Save version: a save with a time stamp and what changed, in the changelog of the scenery
	save_version,
	// File / Repository: the files of the scenery committed to git or svn
	repository,
	// View / Context card on right click
	context_card,
	// the track design: the geometry of the tracks checked against the norms, the assumptions of the project
	norms,
	project_setup,
	// the maps: the field of work, its pages
	work_geotools,
	map_layers,
	map_insert,
	field_photos,
	green_strips,
	count
};

} // namespace editor_icons
