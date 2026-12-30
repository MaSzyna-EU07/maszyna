/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include "editor/editorIconList.hpp"

#include <cstdint>
#include <optional>
#include <span>
#include <string>

// the commands of the scenery editor in one table: the name, the icon, what it does, its key and where it works. the keys of the
// editor, the tooltips, the menus, the capsule and the window of the shortcuts are all read from it, so a key can't be there without
// its description, nor a description without its key. without imgui and glfw, so the tests check the table itself
namespace editor_commands
{

// the keys as glfw numbers them (the editor checks they're the same, editormodecommands.cpp)
namespace keys
{
inline constexpr int space{32};
inline constexpr int apostrophe{39};
inline constexpr int comma{44};
inline constexpr int minus{45};
inline constexpr int period{46};
inline constexpr int slash{47};
inline constexpr int digit_0{48}; // up to 9 one after another
inline constexpr int semicolon{59};
inline constexpr int equal{61};
inline constexpr int letter_a{65}; // up to Z one after another
inline constexpr int left_bracket{91};
inline constexpr int backslash{92};
inline constexpr int right_bracket{93};
inline constexpr int grave_accent{96};
inline constexpr int escape{256};
inline constexpr int enter{257};
inline constexpr int tab{258};
inline constexpr int backspace{259};
inline constexpr int insert{260};
inline constexpr int del{261};
inline constexpr int home{268};
inline constexpr int end{269};
inline constexpr int print_screen{283};
inline constexpr int f1{290}; // up to F12 one after another

constexpr int letter(char const Letter)
{
	return letter_a + (Letter - 'A');
}
constexpr int digit(int const Digit)
{
	return digit_0 + Digit;
}
constexpr int function(int const Number)
{
	return f1 + Number - 1;
}
} // namespace keys

// what is held with the key
enum class held : std::uint8_t
{
	nothing, // F1-F12 of the main functions, and the keys of editing (Del)
	ctrl, // the keys every program has: Ctrl+C, V, Z, Y, X, A, S, F
	ctrl_shift // all the other functions
};

struct chord
{
	int key{0}; // 0: none
	held with{held::nothing};

	bool operator==(chord const &) const = default;
};

// where a command works: the fields of work of the editor, and the ride along a track, which takes the keys while it goes on; one bit
// each, put together in the scopes of a command
inline constexpr std::uint16_t surroundings{1 << 0};
inline constexpr std::uint16_t tracks{1 << 1};
inline constexpr std::uint16_t roads{1 << 2};
inline constexpr std::uint16_t terrain{1 << 3};
inline constexpr std::uint16_t catenary{1 << 4};
inline constexpr std::uint16_t ride{1 << 5};
inline constexpr std::uint16_t model_editor{1 << 6}; // the field of work of the models (EU07M) of the scenery and of the vehicles
inline constexpr std::uint16_t power{1 << 7}; // the power lines
inline constexpr std::uint16_t geotools{1 << 8}; // the maps
// all the fields of work
inline constexpr std::uint16_t everywhere{surroundings | tracks | roads | terrain | catenary | model_editor | power | geotools};
// where models are edited: not in the tracks, where the same keys work on the tracks
inline constexpr std::uint16_t models{surroundings | roads | terrain};
// the track tools, which the catenary shares
inline constexpr std::uint16_t track_tools{tracks | catenary};

// the menu or the bar a command is listed in, for the menus and the window of the shortcuts
enum class group : std::uint8_t
{
	file,
	edit,
	view,
	map,
	windows,
	help,
	general,
	work_areas,
	gizmo,
	surroundings_tools,
	tracks_tools,
	roads_tools,
	catenary_tools,
	ride_tools,
	power_tools,
};

enum class command : std::uint16_t
{
	// the main functions, F1-F12
	help,
	area_surroundings,
	area_tracks,
	area_roads,
	area_terrain,
	area_catenary,
	area_models,
	area_power,
	area_geotools,
	top_view,
	orthophoto,
	log,
	quit,
	leave_editor,
	minimap,
	// file
	new_scenery,
	open_scenery,
	save,
	save_version,
	repository,
	export_dump,
	// edit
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
	// view
	top_view_tracks,
	track_colours,
	track_labels,
	show_lanes,
	cursor_capture,
	structure_gauge,
	weather_time,
	wireframe,
	context_card,
	// map
	orthophoto_first,
	orthophoto_settings,
	drop_instances,
	// windows
	tutorial,
	editor_settings,
	change_history,
	layers,
	scene,
	node_bank,
	model_sets,
	include_database,
	memory_cells,
	tool_options,
	inspector,
	reset_layout,
	docks,
	ascii_names,
	// general
	logging,
	screenshot,
	debug_mode,
	// the gizmo
	gizmo_translate,
	gizmo_rotate,
	gizmo_scale,
	gizmo_local,
	// the tools of the surroundings
	surroundings_select,
	surroundings_insert,
	surroundings_brush,
	surroundings_fill,
	surroundings_copy_to_bank,
	// the tools of the tracks
	tracks_lay,
	tracks_plan,
	tracks_switch,
	tracks_parallel,
	tracks_turntable,
	tracks_signals,
	tracks_kilometrage,
	tracks_posts,
	tracks_profile,
	tracks_speed,
	tracks_joints,
	tracks_tape,
	tracks_throw_switch,
	tracks_split,
	tracks_take_properties,
	tracks_paste_properties,
	tracks_station,
	tracks_station_signals,
	tracks_line_block,
	// the roads
	roads_profile,
	roads_split,
	// the catenary
	catenary_continue,
	catenary_swap,
	catenary_span_step,
	// the ride along a track
	ride_start,
	ride_way,
	// the power lines
	power_pole,
	power_wire,
	// added later, at the end: the numbers of the commands before it stay (self-test scripts)
	catenary_hang,
	catenary_next_remark,
	// the norms of the geometry of the tracks, and what the scenery is drawn to: from the toolbar and the menus alone
	tracks_norms,
	project_setup,
	count
};

struct entry
{
	command id{command::count};
	char const *label{nullptr}; // the name in the menus and on the buttons, a msgid of the translations (STRN)
	char const *description{nullptr}; // what it does, with the units of what it sets; a msgid too
	editor_icons::icon picture{editor_icons::icon::count};
	chord key{};
	std::uint16_t where{everywhere}; // the scopes it works in
	group in{group::general};
};

// the whole table, in the order of the commands
std::span<entry const> all();
// one command
entry const &of(command const Id);
// the command a key held with these runs where the scopes active are, nullptr if none
entry const *find(chord const &Key, std::uint16_t const Active);
// the key as it's written for the user: "F7", "Ctrl+S", "Ctrl+Shift+L"; empty without a key
std::string text(chord const &Key);
// a key pressed alone, the camera not flown: the Ctrl+Shift key it stands for, as the keys were before the table (a letter, a
// digit or End for its own Ctrl+Shift key, O for the top view, V for the speed; A and S stay the camera's), none for the others
std::optional<chord> from_bare(int const Key);
// the key as the menus and the window of the shortcuts show it: the key alone where it works alone, else as text() has it
std::string shown(chord const &Key);
// the key of a command as text kept for the whole run, for the tables of the tools which hold their keys as C strings
char const *key_text(command const Id);
// whether the key keeps to the rules of the keys: F1-F12 alone for the main functions, Del alone, Ctrl only with the keys every
// program has, Ctrl+Shift for the rest
bool allowed(chord const &Key);
// whether the command turns something on and off (a window, a view, a mode), shown with a tick in the menus, rather than doing a thing once
bool toggles(command const Id);
// the name of the scopes, for the window of the shortcuts and the messages of the tests
std::string scopes_text(std::uint16_t const Where);

} // namespace editor_commands
