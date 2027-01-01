/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>
#include <map>
#include <set>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include <glm/glm.hpp>

#include "editor/editorTrack.hpp"
#include "utilities/Classes.h"

class TTrack;
class editor_nmt;
namespace ground_follow
{
struct grading; // editor/editorGroundFollow.hpp
}
namespace heightmap
{
struct modifier; // scene/heightmapterrain.h
}
class TAnimModel;
struct TrackPointChanges; // application/editormodeatp.h

enum class editor_selftest_result
{
	unhandled,
	handled,
	pause,
	again
};

// trace: a line traced on the photo laid; trace_points: three points clicked along the track on the photo
enum class editor_first_step { tracks, lay, laid, wheel, join, turnout, undo, save, drive, look, top, select, shape, profile, profile_point, profile_apply, terrain, nmt, plan, plan_band, plan_apply, signal, posts, bend, trace, gizmo, vector, template_open, template_clicked, ride, trace_points, count };

enum class editor_track_tab { straights, route, path, turnout, profile, speed, joints, infra, lay, lineside, turntable, parallel, signals, station, station_signals, line_block, kilometrage, catenary, atp, norms, trace };

struct track_hover
{
	TTrack *track{nullptr};
	int path{0};
	glm::dvec3 point{0.0};
	double since{0.0};
};

struct tool_tab
{
	bool open{false};
	bool expand{false};
};

// scenery templates standing by the track, placed and checked by the editor
struct template_item
{
	std::string file;
	glm::dvec3 location{0.0}; // world space
	double yaw{0.0};
	std::vector<std::string> rest; // parameters after the rotation
	bool described{false};
	std::string track;
	glm::dvec2 tilt{0.0}; // rot.x and rot.z of a described template, degrees
	std::map<std::string, std::string, std::less<>> values;
};
struct standing_template
{
	scene::instance_handle instance{0};
	std::string file; // lower case, forward slashes
	glm::dvec3 location{0.0};
	double yaw{0.0};
	std::vector<std::string> values;
};

// a signal to stand by a track, of the kind of the signal templates: main, shunt...
struct signal_order
{
	TTrack *track{nullptr};
	int path{0};
	glm::dvec3 point{0.0}; // on the axis
	int facing{1}; // the trains it faces run 1: towards the end of the path, -1: towards its start
	int side{1}; // 1: on the right of the path, -1: on the left
	std::string kind;
	std::string name;
	std::string plate; // the name on the plate under the head, when the template has one
	std::string linked{"none"}; // the signal before it, when the template takes one: a block signal shows its aspects by it
	std::string file; // the template, of its kind; empty for the one chosen for the kind
	std::string place{"none"}; // of a main signal: entry or exit, when the template takes it
};
struct signal_rename
{
	scene::instance_handle instance{0};
	std::string name;
	std::string plate;
	std::string linked; // the same, empty to keep the one it has
};
struct standing_signal
{
	scene::instance_handle instance{0};
	std::string name;
	std::string kind;
	glm::dvec3 position{0.0};
	double yaw{0.0};
	std::string linked; // of a template that takes one, else empty
	std::string file; // of its template
	TTrack *track{nullptr}; // the trains read it on, nullptr while none does
	int facing{0}; // the trains it faces run 1: towards the end of the path of the track, -1: towards its start, 0 unknown
	std::string read; // its event the trains read, empty for a template without one
};
// a signal template as the signalling picks one: the lights it has and the speeds its events show
struct signal_head
{
	std::string file;
	std::string name;
	std::string kind;
	std::string mount;
	std::string lamps; // its chambers from the top: z green, c red, p orange, b white, n blue, x blind
	std::vector<int> speeds; // of the signal itself, km/h: -1 the highest allowed, 20 the substitute signal
	bool chosen{false}; // chosen for its kind among the templates of the signals, placed by hand and with the signalling
	int aspects{0}; // of a block signal: 3, or 4 with the warning two signals ahead
	std::string lean; // its head leans towards the track: left, standing on the right of it, right, or none
	int arms{0}; // of a semaphore, 1 or 2: its aspects are the names below, not its lights
	std::vector<std::string> aspect_names; // the aspects its description lists: Sr1, Sr2, Sr3, Sz...; empty where it lists none
	// of a warning disc: its event for each speed class of the signal after it, stop, vmax, 100, 60, 40
	std::vector<std::pair<std::string, std::string>> repeats;
};
// one step of the history of the signalling: signals placed, standing ones renamed, other templates placed with them, the values
// of standing ones replaced
struct signal_changes
{
	std::vector<signal_order> placed;
	std::vector<signal_rename> renamed;
	std::vector<template_item> others;
	std::vector<std::pair<scene::instance_handle, std::vector<std::string>>> values;
	std::vector<std::pair<scene::instance_handle, std::string>> files; // standing signals given another template, of the same kind, their values kept
	std::vector<scene::instance_handle> removed; // includes taken away, the signals among them with their read events
};

struct nmt_place
{
	glm::dvec3 position{0.0}; // on the axis of the path
	double formation{0.0}; // the height of the formation under it, the foot of the ballast
	double crown{0.0}; // the height of the top of the ballast under the rails: what the terrain model measures on a track
	double half_width{3.0}; // from the axis to the foot of the ballast
	TTrack *track{nullptr};
	int path{0};
	bool shapes{true}; // not a bridge nor a tunnel
};

inline std::map<std::string, std::string, std::less<>> selftest_values(std::istringstream &Words)
{
	std::map<std::string, std::string, std::less<>> values;
	std::string pair;
	while (Words >> pair)
	{
		auto const equals{pair.find('=')};
		if (equals != std::string::npos)
			values[pair.substr(0, equals)] = pair.substr(equals + 1);
	}
	return values;
}

// the fields of work of the editor, in the row above the toolbar
enum class WorkArea
{
	surroundings,
	tracks,
	roads,
	terrain,
	catenary, // the catenary tool of the tracks, as a field of work of its own
	models,   // the EU07M models of the scenery and of the vehicles
	power,    // the power lines (energetyka), by their voltage: nN, SN, WN
	geotools  // the maps: their layers, what's laid from their data, the photos taken in the field
};

// a key and what it does now, for the hints at the bottom of the view
struct KeyHint
{
	char const *key;
	std::string action;
	char const *raw{nullptr}; // the key before it's translated, its gesture drawn from it
};

// what a click in the view would do now
struct TrackIntent
{
	enum class kind { none, gizmo, select, track_point, box, straight_set, straight_break, detour, straight_tool, straight_handle, route_vertex, route_grip, switch_at, switch_free, lay, lay_end, sweep, turntable_place, turntable_exit, turntable_fit, spread, extend_end, signal_place, signal_move, signal_read, switch_slide, pick_style, grade_line_pick, fouling, measure, route_trace, kilometrage, srk_boundary, srk_joint, catenary, atp };
	kind what{kind::none};
	TTrack *track{nullptr};
	int path{0};
	editor_track::point_ref point;
	int index{-1};
	glm::dvec3 position{0.0};
	editor_track::snap_target snap;
	std::string action;
	int detail{0}; // what the tool of the intent means by it (catenary: what was hit)
};

// a texture in use, offered first in the picker
struct TextureUse
{
	material_handle material{null_handle}; // null: its image is read by the name
	std::string name;
	int count{0}; // shown on its tile, 0: nothing
	std::string note; // what's said of it above the tiles
};
// what the picker of a texture offers besides every texture of the folder
struct TextureOffer
{
	char const *title; // the heading of the ones in use
	std::function<std::vector<TextureUse>()> used; // gathered when the picker opens
	char const *none; // the entry for no texture, nullptr: there's none
	char const *none_name; // the name that entry gives
};

class editor_selection
{
  public:
	virtual TTrack *selected_track() const = 0;
	virtual std::vector<TTrack *> const &track_set() const = 0;
	virtual track_hover const &hovered_track() const = 0;
	virtual void set_current_node(scene::basic_node *Node) = 0;
	virtual void clear_track_point() = 0;

  protected:
	~editor_selection() = default;
};

class editor_view
{
  public:
	virtual glm::dvec3 camera_position() const = 0;
	virtual glm::vec3 camera_angle() const = 0; // pitch, yaw, roll
	// the camera put there at once and left standing, a flight to another place given up
	virtual void place_camera(glm::dvec3 const &Position, glm::vec3 const &Angle) = 0;
	virtual void fly_to(glm::dvec3 const &Target, glm::dvec3 const &Look, double const Distance, double const Duration = 0.6) = 0;
	// flown to where the whole sphere is seen, from the side the camera looks from now
	virtual void focus_sphere(glm::dvec3 const &Center, double Radius, double Duration = 0.6) = 0;
	virtual void focus_track(TTrack &Track, int const Path, glm::dvec3 const &Point) = 0;
	virtual editor_track_tab current_track_tab() const = 0;
	virtual void show_track_tab(editor_track_tab const Wanted) = 0;

  protected:
	~editor_view() = default;
};

class editor_history
{
  public:
	// changes with each step of the history taken, undone or redone, also once the oldest steps are dropped
	virtual std::size_t history_revision() const = 0;
	virtual void push_track_snapshot(std::vector<std::pair<TTrack *, editor_track::state>> States, std::vector<TTrack *> Created = {}, std::vector<TTrack *> Removed = {}) = 0;
	// the changes of the kilometrage made since the last step: one step of the history
	virtual void push_kilometrage_snapshot() = 0;
	// the points of the train protection changed: one step of the history
	virtual void push_trackpoint_snapshot(TrackPointChanges Changes) = 0;
	// the change of the terrain begun before, if there's any, becomes a step of the history and the next one begins
	virtual void terrain_history_step() = 0;
	// room made in the history for so many steps, and its length then; the steps added since that length made one for Ctrl+Z
	virtual std::size_t history_room(std::size_t Steps) = 0;
	virtual void history_join_since(std::size_t Before) = 0;
	// the names of the models Ctrl+Z or Ctrl+Y may put back in the scene, among others
	virtual std::set<std::string, std::less<>> history_names() const = 0;

  protected:
	~editor_history() = default;
};

class editor_templates
{
  public:
	virtual std::vector<standing_template> standing_templates(std::function<bool(std::string const &)> const &Accept) const = 0;
	// the layer a tool keeps what it makes in, "<scenery>_<Part>.scm", or the one made for the part of the scenery a copy was saved
	// from, told by its first line; made when the scenery has none yet. returns: null_handle if there can't be one
	virtual scene::layer_handle output_layer(std::string const &Part) = 0;
	// in the active layer unless given another
	virtual std::size_t place_templates(std::vector<template_item> const &Items, std::string &Error, scene::layer_handle Layer = scene::layer_handle{}) = 0;
	virtual std::size_t move_templates(std::vector<std::pair<standing_template, template_item>> const &Moves) = 0;
	virtual std::size_t remove_templates(std::vector<scene::instance_handle> const &Instances) = 0;

  protected:
	~editor_templates() = default;
};

class editor_signals
{
  public:
	// false while the signal templates are still being looked for
	virtual bool standing_signals(std::vector<standing_signal> &Signals, bool const Wait) = 0;
	// the signals placed by the templates chosen for their kinds and the rest of the changes, with the tracks changed before: one
	// step of the history. returns: how many signals were placed
	virtual std::size_t signal_batch(signal_changes const &Changes, std::vector<std::pair<TTrack *, editor_track::state>> States, std::vector<TTrack *> Created, std::string &Error) = 0;
	// the error signal_batch would stop with for the signals given, a kind with no template, so a step finds it before it cuts any
	// track for them. returns: empty if each one has its template
	virtual std::string signal_templates_missing(std::vector<signal_order> const &Orders) = 0;
	// the signal templates with lights, false while they are still being looked for
	virtual bool signal_heads(std::vector<signal_head> &Heads, bool const Wait) = 0;
	// the mount of the signal template given, with none of the one chosen for the kind; empty for none
	virtual std::string signal_mount(std::string const &Kind, std::string const &File) = 0;
	// the signals given which no track reads, read again by the track they stand by: one step of the history. returns: how many
	virtual std::size_t signal_reattach(std::vector<scene::instance_handle> const &Instances) = 0;
	// the signal picked, its card at the top of the panel
	virtual void select_signal(scene::instance_handle const Instance) = 0;
	// the template chosen for each of the kinds given, which the signalling of a station places: the one the Signals tool places too
	virtual void render_signal_templates(std::vector<std::string> const &Kinds) = 0;

  protected:
	~editor_signals() = default;
};

class editor_ground
{
  public:
	virtual glm::dvec3 placement_on_ground(glm::dvec3 Location) = 0;
	virtual glm::dvec3 ground_at(glm::dvec3 Location) const = 0;
	virtual void nmt_locate() = 0;
	virtual std::vector<nmt_place> nmt_track_places(double const Step) const = 0;
	virtual editor_nmt &terrain_model() = 0;
	virtual double terrain_model_offset() const = 0;
	virtual bool terrain_model_fitted() const = 0;
	// height of the ground under each of the points, with the roads not taken for the ground. a point with nothing under it keeps its height
	// Found: set for the points which have the ground under them
	virtual std::vector<double> ground_heights(std::vector<glm::dvec3> const &Points, bool const Fresh, std::vector<char> *Found = nullptr) const = 0;
	// the heights of the ground looked up before are dropped, the terrain has changed
	virtual void forget_ground() = 0;
	// the natural look set for the slopes of the terrain given to the modifier
	virtual void shape_naturally(heightmap::modifier &Modifier) const = 0;

  protected:
	~editor_ground() = default;
};

class editor_track_design
{
  public:
	virtual bool track_editing() const = 0;
	virtual alignment::limits const &route_norms() const = 0;
	virtual bool digitize_drawn(std::vector<TTrack *> const &Created, bool const Alone = true) = 0;
	virtual void straight_refresh() = 0;
	// a track laid alongside a line of the model by its command, with the editing on the model: false where the source isn't a track of one,
	// for the old way. Status: what came of it; Error: why it was refused. Side: 1 to the right of the line, -1 to the left, as the parallel
	// tool takes them
	virtual bool model_parallel(TTrack &Source, double const Spacing, int const Side, std::string &Status, std::string &Error) = 0;

  protected:
	~editor_track_design() = default;
};

// how new tracks are laid: the norms, the shape of the transition curves and the style set for them, and the ground under them
class editor_laying
{
  public:
	virtual alignment::limits laying_norms() const = 0;
	virtual alignment::transition_shape laying_shape() const = 0;
	virtual editor_track::path_style const &laying_style() const = 0;
	virtual ground_follow::grading laying_grading(TTrack const *Style) const = 0;
	// the height of a track on the ground at the point, running along the direction; the same for many points at once
	virtual double bed_height(glm::dvec3 const &Point, glm::dvec2 const &Direction, TTrack const *Style) const = 0;
	virtual std::vector<double> bed_heights(std::vector<glm::dvec3> const &Points, std::vector<glm::dvec2> const &Directions, TTrack const *Style) const = 0;
	// Under: the tracks committed from now on are being laid and leave the terrain as it is, till it's called with false
	virtual void laying(bool const Under) = 0;

  protected:
	~editor_laying() = default;
};

// what the mouse and the keys are at in the view
class editor_cursor
{
  public:
	virtual TrackIntent const &mouse_intent() const = 0;
	// the point under the cursor: put on the ground, no farther than models are placed; the const one is the very point the renderer
	// found there, on the level of zero where it found none
	virtual glm::dvec3 cursor_ground() = 0;
	virtual glm::dvec3 cursor_ground() const = 0;
	// at the height given, and on the ground looked for from it
	virtual glm::dvec3 cursor_level(double const Height) const = 0;
	virtual glm::dvec3 cursor_terrain(double const Height) const = 0;
	// the numbers typed during a gesture
	virtual std::vector<double> typed_values() const = 0;
	virtual bool typed_any() const = 0;
	virtual void typed_clear() = 0;

  protected:
	~editor_cursor() = default;
};

class editor_workspace
{
  public:
	virtual void choose_work_area(WorkArea const Area) = 0;
	virtual bool power_open() const = 0; // the power lines are the field of work
	virtual editor_ui *ui() const = 0;

  protected:
	~editor_workspace() = default;
};

// the models a tool makes and takes away
class editor_models
{
  public:
	// a model just made, known by its id from now on
	virtual void add_model(TAnimModel &Model) = 0;
	virtual void push_models_snapshot(std::vector<TAnimModel *> const &Made) = 0; // one step of the history, none for no models
	// the model is about to be changed, or was just made: one step of the history for each
	virtual void model_changes(TAnimModel &Model) = 0;
	virtual void model_added(TAnimModel &Model) = 0;
	// one step of the history; Joined: it's undone together with the one before it
	virtual void delete_model(TAnimModel *Model, bool const Joined) = 0;
	// one step of the history, after the one of the terrain changed before
	virtual void remove_models(std::vector<TAnimModel *> const &Models) = 0;

  protected:
	~editor_models() = default;
};

class editor_textures
{
  public:
	// a field of a texture: its image and its name, a click opens the picker, a material of the texture browser can be dropped on it.
	// returns: true when another one was chosen, in Value
	virtual bool texture_field(char const *Label, float const Width, std::string &Value, TextureOffer const &Offer) = 0;
	// the same, for a name kept in a buffer
	virtual bool texture_field(char const *Label, float const Width, char *Buffer, std::size_t const Size, TextureOffer const &Offer) = 0;

  protected:
	~editor_textures() = default;
};

class editor_guide
{
  public:
	virtual void first_step_done(editor_first_step const Step) = 0;
	// the Kilometrage tool opened, from a panel which needs the km of a line
	virtual void open_kilometrage() = 0;

  protected:
	~editor_guide() = default;
};

class editor_services : public editor_selection, public editor_view, public editor_history, public editor_templates, public editor_signals, public editor_ground, public editor_track_design, public editor_laying, public editor_cursor, public editor_workspace, public editor_models, public editor_textures, public editor_guide
{
  protected:
	~editor_services() = default;
};

class editor_tool
{
  public:
	virtual ~editor_tool() = default;
	virtual void update() { /* nothing by default: a tool overrides it */ }
	virtual void draw_overlay() const { /* nothing by default: a tool overrides it */ }
	virtual void render_options() { /* nothing by default: a tool overrides it */ }
	virtual void render_windows() { /* nothing by default: a tool overrides it */ }
	virtual void forget(scene::basic_node const *Node) { /* nothing by default: a tool overrides it */ }
	virtual editor_selftest_result selftest(std::string const &Command, std::istringstream &Words) { return editor_selftest_result::unhandled; }
};
