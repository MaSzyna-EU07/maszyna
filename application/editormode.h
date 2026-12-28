/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <random>
#include <unordered_map>

#include "application/applicationmode.h"
#include "application/editoruipanels.h"
#include "application/editoruimodel.h"
#include "input/editormouseinput.h"
#include "input/editorkeyboardinput.h"
#include "input/driverkeyboardinput.h"
#include "vehicle/Camera.h"
#include "application/editormodegauge.h"
#include "application/editormoderide.h"
#include "application/editormodeminimap.h"
#include "application/editormodejoints.h"
#include "application/editormodelineside.h"
#include "application/editormodeparallel.h"
#include "application/editormodespeed.h"
#include "application/editormodenorms.h"
#include "application/editormodesrk.h"
#include "application/editormodeatp.h"
#include "application/editormodekm.h"
#include "application/editormodevehicle.h"
#include "application/editortool.h"
#include "application/editorsourcecompile.h"
#include "application/editorhistorywatch.h"
#include "scene/sceneeditor.h"
#include "scene/scenenode.h"
#include "editor/editorTerrain.hpp"
#include "editor/editorCommands.hpp"
#include "application/editorcommandmenu.h"
#include "editor/editorZielsko.hpp"
#include "editor/editorTreeGenX.hpp"
#include "world/trees/treeskeleton.h"
#include "editor/editorTerrainStreamer.hpp"
#include "editor/editorOrthophoto.hpp"
#include "editor/editorMinimap.hpp"
#include "editor/editorNmt.hpp"
#include "editor/editorGeoMap.hpp"
#include "editor/editorPlaces.hpp"
#include "editor/sceneryFiles.hpp"
#include "editor/sceneryVcs.hpp"
#include "editor/editorTrack.hpp"
#include "editor/editorTrackTrace.hpp"
#include "editor/editorConnections.hpp"
#include "editor/editorAlignment.hpp"
#include "editor/editorTrace.hpp"
#include "editor/editorTraceStation.hpp"
#include "editor/editorClickHeights.hpp"
#include "editor/editorAlignmentStore.hpp"
#include "editor/editorSwitchStore.hpp"
#include "editor/editorFillStore.hpp"
#include "editor/editorSwitchCurve.hpp"
#include "editor/editorSwitchDrives.hpp"
#include "editor/editorKilometrage.hpp"
#include "editor/editorSpeed.hpp"
#include "editor/editorRoad.hpp"
#include "editor/editorScatter.hpp"
#include "editor/editorTrackBed.hpp"
#include "editor/editorProfile.hpp"
#include "editor/editorProjectSetup.hpp"
#include "editor/editorRecords.hpp"
#include "editor/editorGroundFollow.hpp"
#include "editor/editorInfra.hpp"
#include "editor/editorGauge.hpp"
#include "editor/editorClips.hpp"
#include "editor/editorIcons.hpp"
#include "editor/editorParcel.hpp"
#include "editor/editorCrossing.hpp"
#include "editor/editorLevelCrossing.hpp"
#include "editor/editorRailData.hpp"
#include "editor/editorRailDesign.hpp"
#include "editor/layout/layoutCommands.hpp"
#include "application/scriptedinput.h"
#include "world/Sweep.h"
#include "utilities/functionref.h"
#include "utilities/transparenthash.h"

#include <array>
#include <cstdint>
#include <map>
#include <tuple>
#include <chrono>
#include <functional>
#include <atomic>
#include <future>
#include <thread>
#include <memory>
#include <optional>
#include <sstream>
#include <limits>
#include <set>
#include <span>
#include <string>
#include <string_view>
#include <span>
#include <utility>
#include <vector>

class TAnimModel;
// a tool of a field of work of the editor, a button in the toolbar and over the 3d view
struct editor_tool_button;
class TTrack;
class TDynamicObject;

struct catenary_editor; // application/editormodecatenary.h
struct power_editor; // application/editormodepower.h
class screen_projection; // application/editorprojection.h
struct editor_track_preset; // editor/editorTrackPresets.hpp

// the state of the editing through the model of the track geometry, editormodemodel.cpp
struct editor_model;
struct editor_model_deleter
{
	void operator()(editor_model *Model) const;
};

class editor_mode : public application_mode, private editor_track::observer, private editor_services
{

  public:
	// constructors
	editor_mode();
	~editor_mode() override;
	// methods
	// initializes internal data structures of the mode. returns: true on success, false otherwise
	bool init() override;
	// mode-specific update of simulation data. returns: false on error, true otherwise
	bool update() override;
	// maintenance method, called when the mode is activated
	void enter() override;
	// maintenance method, called when the mode is deactivated
	void exit() override;
	// input handlers
	void on_key(int Key, int Scancode, int Action, int Mods) override;
	void on_cursor_pos(double Horizontal, double Vertical) override;
	void on_mouse_button(int Button, int Action, int Mods) override;
	void on_scroll(double const Xoffset, double const Yoffset) override;
	void on_window_resize(int w, int h) override
	{
		// nothing depends on the size of the window
	}
	void on_event_poll() override;
	bool is_command_processor() const override;
	// takes the last change back; changes made together (e.g. to the models of a selection) are taken back together
	void undo_last();
	static void  set_focus_active(bool isActive);
	static TCamera& get_camera() { return Camera; }
	static glm::mat4 projection_matrix(float const Aspect);
	void toggle_ortho();
	// the commands of the table (editor/editorCommands.hpp): the scopes they work in now, run one, whether one can be run now and
	// whether what it switches is on; a key pressed with the modifiers held runs the command it belongs to. returns: false if the
	// command can't be run now (run_command), or no command has the key (command_key)
	std::uint8_t command_scopes() const;
	bool run_command(editor_commands::command const Id);
	void undo_command();
	void redo_command();
	void delete_command();
	bool command_enabled(editor_commands::command const Id) const;
	bool command_on(editor_commands::command const Id) const;
	bool command_key(int const Key, int const Mods);
	// the entry of a menu for a command, run when clicked: returns true when it ran
	bool command_menu_item(editor_commands::command const Id);
	static bool change_history() { return m_change_history; }
	static void set_change_history(bool enabled) { m_change_history = enabled; }
	static bool settings_open() { return m_settings_open; }
	static void set_settings_open(bool enabled) { m_settings_open = enabled; }
  private:
	// types
	struct editormode_input
	{

		editormouse_input mouse;
		editorkeyboard_input keyboard;

		bool init();
		void poll();
	};

	struct state_backup
	{

		TCamera camera;
		bool freefly;
		bool picking;
	};

	// grade lines designed in the editor, kept in the scenery files as "//$p" comment lines
	using stored_profile = editor_records::grade_profile;
	struct EditorSnapshot
	{
		enum class Action { Move, Rotate, Scale, Add, Delete, TrackEdit, Other, RoadEdit, Array, Bend, Terrain, Kilometrage, Lamps, TrackPoints, Fill, Properties };
		// copy of a model an array made
		struct array_copy
		{
			TAnimModel *model{nullptr}; // nullptr while the copy is out of the scene
			UID uuid;
			// what it takes to make the copy again, filled in when it's taken out of the scene
			std::string serialized;
			std::string name;
			glm::dvec3 position{0.0};
			glm::vec3 rotation{0.0f};
			glm::vec3 scale{1.0f};
			std::optional<scene::layer_handle> layer; // the layer it goes back to, kept as it's taken out; none: the one of the step
		};

		Action action{Action::Other};
		std::string node_name;          // node identifier (basic_node::name())
		// direct pointer to node when available; used for in-memory undo/redo lookup
		scene::basic_node *node_ptr{nullptr};
		std::string serialized;         // full text for recreate (used for Add/Delete)
		glm::dvec3 position{0.0, 0.0, 0.0};
		glm::vec3 rotation{0.0f, 0.0f, 0.0f};
		glm::vec3 scale{1.0f, 1.0f, 1.0f};
		UID uuid; // node UUID for reference, used as fallback lookup for deleted/recreated nodes
		scene::layer_handle layer{null_handle}; // scenery layer of the node, so a recreated node returns to it
		scene::instance_handle instance{0}; // include of a scenery template which was placed or removed, instead of a node
		std::vector<scene::instance_handle> instances; // includes placed or removed together
		std::vector<std::pair<scene::instance_handle, std::string>> directives; // includes changed together, with the directives to go back to
		std::vector<std::pair<sweep_node *, sweep_node::state>> sweeps; // models along curves changed, with the definitions to go back to
		std::vector<sweep_node *> sweeps_toggled; // models along curves made or removed: undo flips whether they're there
		std::vector<std::pair<TTrack *, editor_track::state>> tracks;
		std::vector<TTrack *> created;
		std::vector<TTrack *> removed;
		editor_road::record roads; // what a change of the roads comes to
		TrackPointChanges trackpoints; // what a change of the points of the train protection comes to (Action::TrackPoints)
		std::vector<infra::object_state> infra; // objects which followed the paths
		bool profiles{false}; // the stored grade line designs changed too, these were the ones before
		std::vector<stored_profile> profile_library;
		std::optional<std::vector<alignment_store::record>> alignments; // the kept horizontal alignments changed too, these were the ones before
		std::optional<std::vector<switch_store::record>> switch_records; // the kept switches changed too, these were the ones before
		std::optional<srk_hand_joints> hand_joints; // the joints of a station put by hand changed too, these were the ones before
		std::optional<kilometrage::state> kilometrage; // the kilometrage before the change (Action::Kilometrage)
		std::vector<float> lamps; // the states the lamps of a model start with in the scenery, before the change (Action::Lamps)
		std::vector<array_copy> copies; // models an array added to the one it was made of
		bool copies_removed{false}; // the step took the copies out of the scene instead: undo puts them back, redo takes them out
		bool joined{false}; // undone and redone together with the change before it
		std::uint64_t model_token{0}; // a command of the model of the track geometry this step is, taken back and brought again with it
		std::shared_ptr<terrain_streamer::change const> terrain; // the heightmap terrain from before the change (Action::Terrain)
		// a model of an area fill as it stood
		struct fill_model
		{
			std::string name;
			glm::dvec3 position{0.0};
			glm::vec3 rotation{0.0f};
			glm::vec3 scale{1.0f};
		};
		// an area fill made, changed or removed (Action::Fill): the area as it was before the step and as the step left it, none
		// where there was no area. its models aren't kept: the area gives the same ones again from its seed
		struct fill_change
		{
			std::string id;
			std::optional<fill_store::area> before;
			std::optional<fill_store::area> after;
			// the models of the area as they stood before the step, with what was removed or moved since it was filled: the seed
			// gives back the ones it was filled with, as they were placed
			std::vector<fill_model> models;
		};
		std::optional<fill_change> fill;
		std::uint64_t serial{next_serial()}; // of each step made, for the revision of the history
		static std::uint64_t next_serial()
		{
			static std::uint64_t counter{0};
			return ++counter;
		}
	};
	void push_snapshot(scene::basic_node *node, EditorSnapshot::Action Action = EditorSnapshot::Action::Move, std::string_view const Serialized = {});

	std::vector<EditorSnapshot> m_history; // history of changes to nodes, used for undo functionality
	std::vector<EditorSnapshot> g_redo;
	int m_track_edits{0};
	// methods
	void update_camera(double const Deltatime);
	// the camera onto the track under the cursor, or the nearest one, to ride along it
	void ride_enter();
	// the way the camera looks, in the plan
	glm::dvec3 camera_look() const;

	editor_ui *ui() const;
	void redo_last();
	// a single step of the history, see undo_last()
	void undo_one();
	void drop_step(std::size_t const Step);
	std::string refused(std::string Text);
	// a switch not laid: told in the panel of the switch tool, which shows the text returned, and by the cursor
	std::string switch_refused(std::string Text);
	void redo_one();
	// the changes of the heightmap terrain since the last step become a step of the history: a stroke of the brush,
	// or what a frame did; the next change is recorded from now on
	void terrain_history_step();
	// puts the terrain back as the step recorded it, the step left with the state it replaced
	void restore_terrain(EditorSnapshot &Snapshot);
	// swaps the kilometrage with the one the snapshot keeps
	void restore_kilometrage(EditorSnapshot &Snapshot) const;
	bool m_history_busy{false}; // undo or redo under way
	std::size_t m_history_changes{0}; // undos, redos and the steps dropped off the full history: with its size, a change of the history is seen by
	void handle_brush_mouse_hold(int Action, int Button);
	// the brush of models (editormodebrush.cpp): the press starts a stroke of many, or puts one model; the point on the ground under
	// the cursor, the height of the ground near a height, a model of the template the brush paints, turned and scaled as it says
	void brush_press();
	void end_brush_stroke();
	void draw_brush_cursor();
	bool brush_ground(glm::dvec3 &Point);
	double brush_height(glm::dvec2 const &Point, double Around);
	// one dab of the stroke of many models, at the cursor on the ground
	void brush_dab();
	// the step of the history of the stroke going on, looked up by its serial; Make: made if the stroke has none yet, with its
	// first model. nullptr: the stroke has no step (yet, or any more)
	EditorSnapshot *brush_step(bool Make);
	// the places (x, z) of the models of the scene within Reach of Centre
	std::vector<glm::dvec2> brush_standing(glm::dvec2 const &Centre, double Reach) const;
	// the many along a line: a point of it at the cursor, the models put along it, the line and its band drawn on the ground
	// the brush is the one of many models along a line: the keys of the line (Enter, Backspace, Esc) are its
	bool brush_on_line() const;
	void brush_line_point();
	void brush_line_finish();
	void draw_brush_line(glm::dvec3 const *Cursor);
	TAnimModel *place_brush_model(glm::dvec3 const &At, float Scale = 1.0f);
	void apply_rotation_for_new_node(scene::basic_node *node, functions_panel::rotation_mode rotation_mode, float fixed_rotation_value);
	// members
	state_backup m_statebackup; // helper, cached variables to be restored on mode exit
	editormode_input m_input;
	static TCamera Camera;

	// focus (smooth camera fly-to) state
	static bool m_focus_active;
	glm::dvec3 m_focus_start_pos{0.0,0.0,0.0};
	glm::dvec3 m_focus_target_pos{0.0,0.0,0.0};
	glm::vec3 m_focus_start_angle{0.0f};   // camera pitch/yaw/roll at focus start
	glm::vec3 m_focus_target_angle{0.0f};  // camera pitch/yaw/roll facing the focused object
	double m_focus_time{0.0};
	double m_focus_duration{0.6};
	// the last place and angles of the camera which were numbers: a camera gone to no finite place goes back there
	glm::dvec3 m_camera_finite_pos{0.0, 0.0, 0.0};
	glm::vec3 m_camera_finite_angle{0.0f};
	bool m_camera_finite{false};

	double fTime50Hz{0.0}; // bufor czasu dla komunikacji z PoKeys
	[[no_unique_address]] scene::basic_editor m_editor;
	scene::basic_node *m_node{nullptr}; // currently selected scene node
	scene::instance_handle m_instance{0}; // currently selected include of a scenery template; these are handled as a whole
	include_selection m_include; // parameters of the selected include, changed with the gizmo and in the node properties
	bool m_include_gesture{false}; // a change of the selected include is under way, and has its undo snapshot already
	std::vector<std::pair<TAnimModel *, int>> m_retired; // models replaced after changes of includes, with the frames left until they're destroyed
	bool m_takesnapshot{true}; // helper, hints whether snapshot of selected node(s) should be taken before modification
	bool m_dragging = false;
	glm::dvec3 oldPos; // world position of the last dab of the brush
	bool m_brush_has_last{false}; // false at the start of a brush stroke, so the first dab ignores the step
	bool m_brush_stroke{false}; // a stroke of the brush of many models is on
	std::uint64_t m_brush_step{0}; // the serial of the step of the history the stroke puts its models into, 0 before its first model
	scatter::stroke m_brush_done; // what the stroke has done so far: the places of its models and the circles of its dabs
	std::vector<glm::dvec3> m_brush_line; // the points of the line the brush of many puts models along, in the order clicked
	std::mt19937 m_brush_random{std::random_device{}()}; // NOSONAR(cpp:S2245) where the brush puts models, not security
	bool m_draw_cursor{false}; // the cursor drawn into the picture (View menu), on only while the editor is
	bool mouseHold{false};
	float kMaxPlacementDistance = 200.0f;
	static bool m_change_history;
	static bool m_settings_open;

	double m_ortho_pitch{0.0};
	bool m_ortho_pan{false};
	glm::dvec2 m_ortho_pan_cursor{0.0};
	double m_pan_metres{0.0}; // of the ground to a pixel, held by the panning in the perspective view
	void ortho_pan_to(double const Horizontal, double const Vertical);
	void ortho_pan_stop();
	// camera fly-mode (right mouse button held); used to flush motion when it's released
	[[no_unique_address]] command_relay m_camera_relay;
	bool m_camera_flying{false};

	// UI/history settings
	int m_max_history_size{200};
	int m_selected_history_idx{-1};
	glm::dvec3 clamp_mouse_offset_to_max(const glm::dvec3 &offset);
	// the ground under a point the cursor landed on, for things which are to stand on the ground
	glm::dvec3 placement_on_ground(glm::dvec3 Location) override;
	// the ground under a point, the point itself with none there
	glm::dvec3 ground_at(glm::dvec3 Location) const;
	// puts every instance of the model the selected node shows on the ground under it
	void drop_model_instances();
	void render_object_menu();
	// undo, redo and what can be done with the selection, with their keys
	void render_edit_menu();
	// the list of the keyboard shortcuts, opened from the help menu or by F1
	void render_help_menu();
	void render_shortcuts_window();
	bool m_shortcuts_open{false};
	using first_step = editor_first_step;
	// the tutorial: a window of lessons, each with a clip or a sketch, the mouse and the keys it teaches and the steps to try
	struct tutorial_lesson;
	static std::vector<tutorial_lesson> const &tutorial_lessons();
	// a lesson is done once all its steps are
	bool tutorial_done(tutorial_lesson const &Lesson) const;
	void render_first_steps();
	// the steps reached by what the editor is doing now
	void note_first_steps();
	// the lesson of the tool in use: the first of its lessons not done yet, or none
	char const *tutorial_of_tool();
	// the lesson the tool in use or a button of a panel asks for opened, and the clip of the lesson open loaded
	void follow_tutorial();
	void render_tutorial_media(tutorial_lesson const &Lesson, float const Width);
	void render_tutorial_goals(tutorial_lesson const &Lesson);
	// the button under a lesson, opening the tool it's about or switching the view
	void render_tutorial_trial(tutorial_lesson const &Lesson);
	// the buttons to the lesson before and after, and a dot for each lesson, green when it's done
	void render_tutorial_pages();
	void first_step_done(first_step const Step) override;
	void open_kilometrage() override;
	bool m_first_steps_open{false};
	// the norms, the speed and the rest the tracks are drawn to, set on the top bar: none until they're changed there;
	// the defaults meanwhile. Kept with the map: in its project file where it has one, else in the scenery (//$j)
	std::optional<project_setup::setup> m_setup;
	project_setup::setup m_setup_edit; // the fields of the window
	bool m_setup_read{false}; // read for the scenery open
	bool m_setup_changed{false}; // to be written with the scenery
	bool m_setup_marked{false}; // the scenery holds //$j lines
	bool m_setup_window{false};
	ImVec2 m_setup_corner{60.0f, 100.0f}; // where the window opens
	float m_gizmo_right{0.0f}; // where the buttons of the gizmo in the view end, which the window opens beside
	std::string m_setup_told; // what the change of them found among the lines laid before
	bool m_setup_checking{false}; // the lines of the scenery being checked against the assumptions changed
	project_setup::setup setup_now() const { return m_setup.value_or(project_setup::setup{}); }
	void setup_update();
	void setup_read();
	// the assumptions taken: the defaults of the tools from now on; Changed: said by the user, to be written with the scenery, the lines
	// laid before checked against them
	void setup_apply(project_setup::setup const &Setup, bool const Changed);
	// the defaults of the tools from the assumptions: the speed of the laying and of the plan, the gauge and the look of the tracks laid,
	// the norms checked against, the rail and the usual switch of the switch tool
	void setup_defaults(project_setup::setup const &Setup);
	void setup_store();
	void setup_keep_in_scenery();
	// the norms and the speed on the top bar, its window under it; the width it takes
	void render_setup_button(float const Height);
	float setup_button_width(float const Height) const;
	void render_setup_window();
	// the assumptions into the project of the map where it's open, the profile of its scenery with them; false where it isn't
	bool model_setup();
	editor_selftest_result selftest_setup(std::string const &command, std::istringstream &words);
	std::array<bool, static_cast<std::size_t>(first_step::count)> m_first_steps_done{};
	int m_tutorial_page{0};
	char const *m_tutorial_goto{nullptr}; // the lesson of this title opened by a button of a panel
	std::string m_tutorial_followed; // the lesson the tool in use asked for last: it's opened when that changes
	double m_tutorial_since{0.0};
	editor_clips::clip m_tutorial_clip;
	// deletes what's selected: a road piece or point, a signal, an include of a scenery template, a model, tracks (Del)
	void delete_selected();
	void delete_model(TAnimModel *Model, bool const Joined);

	// more models selected at once, in the surroundings: m_node is the one the gizmo is on, the others are in m_selection.
	// Shift+LMB adds a model or takes it out; a model of a group stands for the whole group
	std::vector<scene::basic_node *> m_selection;
	std::vector<scene::basic_node *> selected_nodes() const; // m_node first
	std::vector<scene::basic_node *> selection_with_groups() const; // and the other models of their groups
	void select_node(scene::basic_node *Node, bool const Additive);
	void draw_selection_overlay() const;
	// the other models of the selection follow m_node moved or turned by the gizmo
	void selection_snapshots(EditorSnapshot::Action const Action);
	void selection_follow(glm::dvec3 const &Moved, glm::vec3 const &Turned, glm::dvec3 const &Pivot);
	// clipboard (Ctrl+C, Ctrl+V): definitions of the models, placed around the cursor as they were around the selected one
	struct clipboard_entry
	{
		std::string definition;
		glm::dvec3 offset{0.0};
		glm::vec3 angles{0.0f};
		glm::vec3 scale{1.0f};
		int group{-1}; // models copied with their group are grouped again, each group anew
	};
	std::vector<clipboard_entry> m_clipboard;
	void copy_selection();
	void paste_clipboard(glm::dvec3 const &Location);
	glm::dvec3 cursor_ground(); // the point of the ground under the cursor
	// groups (Ctrl+G, Ctrl+Shift+G), written to the scenery as group ... endgroup
	void group_selection();
	void ungroup_selection() const;
	void drop_selection_to_ground();
	// menu at the cursor, Ctrl+RMB
	bool m_contextopen{false};
	glm::dvec3 m_contextpoint{0.0};
	void render_context_menu();
	// the card of the one selected element, opened by a click of the right mouse button while View > Context card on right click is
	// on (application/editormodecontext.cpp)
	struct ContextCard
	{
		std::chrono::steady_clock::time_point pressed;
		glm::vec3 angle{0.f}; // of the camera as the button went down
		glm::dvec3 position{0.0}; // of the camera then
		glm::vec2 mouse{0.f};
		bool armed{false};
		bool pending{false}; // the button was clicked: the card opens with the next frame, if there is one element to open it for
		bool shown{false}; // drawn in the last frame
		scene::basic_node *node{nullptr}; // what the card is of: the node selected as it opened,
		scene::instance_handle instance{0}; // or the include of a scenery template
		glm::vec2 low{0.f}; // the corners of the card on the screen
		glm::vec2 high{0.f};
	};
	ContextCard contextCard;
	void contextCardPress();
	void contextCardRelease();
	bool contextCardDrawing() const; // a tool is in the middle of drawing, the click isn't for the card
	void openContextCard();
	void renderContextCard();
	void renderContextCardCommands();

	// focus camera smoothly on specified node
	void start_focus(scene::basic_node *node, double duration = 0.6);
	// the camera flown to look at a sphere of the world, from the side it views it from now
	void focus_sphere(glm::dvec3 const &Center, double Radius, double Duration = 0.6);

	// drops the node straight down onto the nearest surface below (terrain or another object). its group goes along with it,
	// unless Alone: then the node goes by itself. Joined: undone together with the change before
	void snap_to_ground(scene::basic_node *node, bool const Alone = false, bool const Joined = false);

	// the heightmap terrain of the scenery (terrain/<name>/): chunks, sculpting, painting, water
	void render_terrain_ui();
	// the panels of render_terrain_ui: the settings of the terrain tool chosen, one panel a tool, then what all of them share
	void render_terrain_tool_panel();
	void render_terrain_chunks_panel();
	void render_terrain_spacing_panel();
	void render_terrain_brush_panel();
	void render_terrain_materials_panel();
	void render_terrain_fill_panel();
	// the outline of the fill cut as a hole or closed, grass grown in it or taken away
	void render_terrain_outline_tools();
	void render_terrain_water_panel();
	// the bodies of water made, the one chosen changed
	void render_terrain_water_list();
	void render_terrain_modifiers_panel();
	void render_terrain_files_panel();
	// the slopes of the formation modifiers made natural, in the panel of the modifiers
	void render_natural_slopes_ui();
	// the terrain as a field of work of its own: the terrain tools and the orthophoto in the tool options window
	void render_terrain_tool_options();
	// opens or leaves the terrain; leaving it puts the terrain tools away, so the mouse doesn't stay with them
	void terrain_workspace(bool const Open);
	// opens the heightmap terrain of the scenery for editing, named after the scenery, if the scenery has none yet. returns: true if it's open
	bool ensure_terrain();
	// adds chunks around the camera, Count along a side, at the height of the ground under each grid point where there's any
	void add_chunks_around(int const Count);
	// adds a chunk of the terrain shaped as the ground under it; where there's no ground, carried on level with the nearest point
	// of it, or at the base height. returns: false if there's a chunk already
	bool add_chunk_from_ground(heightmap::chunk_key const &Key, float const Spacing, std::uint16_t const Layer = 0);

	// the terrain from the digital terrain model of GUGiK (editormodenmt.cpp)
	using nmt_place = ::nmt_place;
	struct nmt_state
	{
		double offset{0.0}; // added to the heights of the model, so they meet the tracks of the scenery
		bool fitted{false};
		bool fitting{false}; // waiting for the model under the places of the tracks the offset is worked out from
		std::vector<nmt_place> fit;
		double spread{0.0}; // how much the tracks differ from the model about the offset, m
		std::size_t samples{0};
		double band{300.0}; // m from the tracks the chunks made along them reach
		bool shape{true}; // the formation and the slopes of the tracks as modifiers of the terrain
		bool local{false}; // the terrain under the tracks is made anew only around the camera
		// the model from the sheets downloaded by hand (.asc) in a folder, where they lie; kept per scenery
		std::string sheetscenery; // the scenery the settings below were read for
		bool sheets{false};
		char sheetfolder[512]{};
		float correction{0.0f}; // m added to the heights of the sheets
		bool grow{true}; // while a track is laid, the terrain is made around the cursor where there's none
		// the answer Without terrain for the scenery open: nothing of the model is made around the camera by itself, whatever the
		// settings, which stay as they were for the other sceneries
		bool declined{false};
		bool laying{false}; // the tracks committed are being laid: they leave the terrain as it is
		bool follow{true}; // a track with its formation edited takes it along, the formation led anew
		bool grown{false}; // the chunks waiting were all asked for by growing: the formations aren't made anew after them
		bool reshape{false}; // the formations of the tracks laid anew once the chunks waiting are made, as the tracks are put onto the terrain
		bool unfitted{false}; // the tracks put onto the terrain are only the ones whose grade line isn't fitted yet
		bool redo_hand{false}; // all anew takes the grade lines edited by hand too
		std::unordered_set<TTrack const *> stayed; // the tracks this putting onto the terrain leaves as they are
		double grow_time{-10.0};
		double slope{1.5};
		double reach{60.0};
		std::vector<heightmap::chunk_key> pending; // chunks to make once their model is in
		// the self-test holds the terrain back: the chunks waiting aren't made, the model isn't read for the ground, till it lets go
		bool held{false};
		// of the chunks waiting, those there already with flat ground, made without the model: the model fills their ground
		std::set<heightmap::chunk_key> refill;
		std::set<heightmap::chunk_key> given_up; // chunks the growing gave up, next to terrain not from the model: not asked for again
		std::size_t made{0};
		std::size_t empty{0}; // chunks not made: the model has no data there
		std::size_t foreign{0}; // chunks not made ahead: the terrain beside isn't of the model
		std::optional<double> ahead; // how much the terrain made ahead lies over the model
		std::set<TTrack *> changed; // tracks whose formations are to follow them
		std::set<std::string, std::less<>> gone; // names of the tracks removed, whose formations go with them
		// of the tracks with no name changed, whose formations go by where they lie, the place each lay at before
		// the uuid tells whether it's the track still: one of a region let go of may leave its address to another
		struct formation_kept
		{
			std::string name;
			UID uuid;
		};
		std::unordered_map<TTrack const *, formation_kept> formations_kept;
		double changed_time{0.0};
		bool restoring{false}; // the history is taken back or forward: the terrain comes back with it
		std::size_t shaped{0};
		std::string status;
		std::string error;
		bool common{true}; // the tracks nearly parallel under 5.1 m apart lie on one grade line
		static int constexpr grade_line_own{-1};
		static int constexpr grade_line_steep{-2};
		static int constexpr grade_line_off{-3}; // taken off a grade line by hand, stays on its own when the lines are worked out again
		static int constexpr grade_line_off_number{-10}; // this and below: taken off the grade line of this number less this
		std::map<std::string, int, std::less<>> grade_lines; // of each track the number of the grade line it shares, or one of those above
		std::set<std::string, std::less<>> grade_lines_hand; // the tracks put on their grade line by hand: they stay on it when the lines are worked out again
		bool grade_lines_loaded{false};
		bool grade_lines_dirty{false}; // the edits of the tracks carried their lines on: stored once, with the next frame
		std::unordered_map<TTrack const *, std::string> grade_line_keys; // of the tracks changed, the key each had last, to carry its line on to the next
		std::vector<std::pair<std::string, segment_data>> grade_line_replaced; // the first paths of the tracks of a line changed since the last frame: a new track on one takes its line
		std::unordered_set<TTrack const *> on_hump; // the tracks of the humps fitted to the model: no grade line shared levels them
		std::size_t grade_lines_changes{0};
		std::string explain; // a track whose run the next sharing of the grade lines tells of in the log, for a selftest
		struct surface_place
		{
			TTrack const *track;
			int path;
			double share;
			int surface;
		};
		std::vector<surface_place> surface_places; // what lies on the surface of each group on common timbers
		bool camera_check{false}; // chunks were made: the 3d camera may be under them now
		std::vector<std::string> buried; // the tracks just laid, when a part of them is hidden in the ground
		double buried_length{0.0}; // m of them hidden
		// the tracks of a scenery built at any height put onto the terrain model: the model offset to meet the scenery, then the grade
		// line of each line of tracks fitted to the model, the longest first, then the terrain made along them
		enum class automatic
		{
			idle,
			fetching, // the model under the tracks
			grading // the grade lines fitted, a few each frame
		};
		automatic stage{automatic::idle};
		std::vector<nmt_place> probes; // places of the tracks whose model is waited for
		std::size_t probes_kept{0}; // the last of the probes, on tracks fitted already: they tell the offset the model had
		std::size_t tracks{0}; // rail tracks when the grade lines began, and the paths the grade lines split off since
		std::size_t split{0};
		std::vector<TTrack *> left; // tracks whose grade line is still to be fitted
		std::vector<TTrack *> done; // tracks of the lines fitted already: the lines fitted later end on them and don't change them
		// the rail tops of the lines fitted already, in squares of the plan: the tracks of a station lie in one plane, a line laid
		// near them takes their height for its ground too, the more closely the nearer it is, and a line crossing one of them
		// on its level its height on the crossing
		struct laid_point
		{
			glm::dvec3 position{0.0};
			glm::dvec2 direction{0.0, 1.0};
			double grade{0.0};
			double was{0.0}; // the height before the line was fitted
			double rails{0.0}; // the height of the rails of the track
			TTrack const *track{nullptr};
		};
		std::map<std::pair<int, int>, std::vector<laid_point>> laid;
		// the points of all the paths as they were laid, for the crossings
		std::map<std::pair<int, int>, std::vector<laid_point>> paths;
		// ends which meet in the plan unlinked, laid apart in height, that the joining of the ends couldn't join as neither of
		// them can be changed alone, as of two switches: each with the other one, which a line ending there takes over
		std::map<std::tuple<TTrack const *, int, bool>, std::tuple<TTrack *, int, bool>> loose;
		// the points of the lines over a bridge or a viaduct, the model falling away under them: no formation is laid there
		std::map<std::pair<int, int>, std::vector<glm::dvec3>> bridged;
		// a turntable lies level in its pit, which the model has, at the height of the tracks running up to it: it isn't put onto
		// the model, and a line ending on its rim ends there level at its height, turning to the model away from it
		struct turntable
		{
			TTrack *table{nullptr};
			glm::dvec3 centre{0.0}; // at the height of its rails
			double rim{0.0}; // m from the centre
			std::vector<std::tuple<TTrack *, int, bool>> ends; // of the paths running up to it: track, path, at its end
		};
		std::vector<turntable> turntables;
		std::size_t levelled{0}; // turntables moved to the height of their tracks
		std::size_t lines{0}; // grade lines fitted and applied
		std::size_t refused{0}; // grade lines the checks didn't let apply
		std::size_t departures{0}; // grade lines parting from the terrain model by much
		// what the last putting of the tracks onto the terrain found, listed in the panel to be looked at: a line the checks
		// refused, a line parting from the model by much, a path which didn't take its line
		struct finding
		{
			enum class kind
			{
				refused,
				off,
				parted
			};
			kind what{kind::refused};
			TTrack *from{nullptr}; // the ends of the line, for its profile
			TTrack *to{nullptr};
			double length{0.0};
			glm::dvec3 where{0.0}; // the place to look at
			std::string text;
			double size{0.0}; // m the line or the path is off by: of one kind the worst told first
		};
		std::vector<finding> findings;
		bool result{false}; // the putting onto the terrain ended: what it did is told in the panel until the next one
		bool run{false}; // the tracks are being put onto the terrain, the chunks after the grade lines too: the steps told
		std::size_t fetch_most{0}; // the most squares of the model waited for since the loading began, for its progress
		// the terrain made under the tracks as they are: the model drawn to them by the difference found at the places along them,
		// fading out away from them into the offset of the whole scenery
		bool under{false};
		std::vector<glm::dvec3> anchors; // x, z of a place of the tracks, the formation there less the model
		std::map<std::pair<int, int>, std::vector<std::size_t>> anchor_cells; // the anchors in squares of the plan
		bool offered{false}; // the terrain was offered to the scenery begun without it
		bool prompt{false}; // the line of the offer is shown in the panel of the laying
		bool offer_loading{false}; // and the terrain of the offer is being loaded
		bool moving{false}; // the place being picked again
		bool chosen{false}; // a place was clicked on the map or typed in this panel, not just the old one shown
		char place[96]{}; // typed: degrees or PUWG 1992
		int shown{-1}; // the frame the terrain panel showed how far the work got
	};
	editor_nmt m_nmt;
	nmt_state m_nmt_state;
	editor_map m_nmt_map;
	// Map, Go to (editormodegoto.cpp): the map with the camera, the towns and villages found, the places of the camera kept
	struct camera_place
	{
		glm::dvec3 position{0.0};
		glm::dvec3 angle{0.0}; // pitch, yaw, roll
		std::string name;
	};
	bool m_goto_open{false};
	editor_map m_goto_map;
	std::array<char, 64> m_goto_query{};
	std::size_t m_goto_found{std::numeric_limits<std::size_t>::max()}; // of the places found, the one chosen: none before a search
	editor_places::search m_goto_towns; // the places found for the name, asked of GUGiK's UUG
	std::vector<camera_place> m_camera_places;
	std::string m_camera_places_of; // the scenery they were read for
	std::array<char, 64> m_camera_place_name{};
	void go_to_plan(glm::dvec2 const &Plan); // the camera taken to x, z of the scenery
	void read_camera_places();
	void write_camera_places() const;
	void render_go_to_map(std::optional<glm::dvec2> const &Origin);
	void render_go_to_towns(std::optional<glm::dvec2> const &Origin);
	// the list of the places found; a click shows one on the map, a double click goes there
	void render_go_to_found(std::optional<glm::dvec2> const &Origin);
	void render_camera_places();
	void render_go_to_window();
	std::vector<nmt_place> nmt_track_places(double const Step) const override;
	void nmt_locate() override;
	void nmt_fit();
	void nmt_finish_fit();
	// the terrain under the tracks, the tracks left as they are: the model drawn to each of them, its relief kept
	void nmt_under_start();
	void nmt_under_anchors();
	// added to the height of the model at the place: the offset of the scenery, drawn to the tracks near them
	double nmt_offset_at(double const X, double const Z) const;
	std::vector<heightmap::chunk_key> nmt_keys_around() const;
	std::vector<heightmap::chunk_key> nmt_keys_along_tracks() const;
	// only the chunks there are none of yet: a chunk there is, made from the model or by hand, edited or not, is never made anew.
	// Reshape: the formations of the tracks laid anew as the tracks lie now, as when they moved
	void nmt_make(std::vector<heightmap::chunk_key> const &Keys, bool const Reshape = false);
	enum class nmt_chunk
	{
		waiting, // for its squares of the model
		made,
		empty // the model has no data there
	};
	// Offset: the heights of the model go up or down by it in the whole chunk, in place of the offsets of the fit
	nmt_chunk add_chunk_from_nmt(heightmap::chunk_key const &Key, std::optional<double> const Offset = std::nullopt);
	// a chunk there with its ground level all over, as made where there was no ground and no model: none of the shape of the land
	bool nmt_flat_chunk(heightmap::chunk_key const &Key) const;
	// how much the terrain lies over the model at the points: none where there's too little terrain at them, nor where it
	// doesn't follow the model (Foreign), as one made by hand
	std::optional<double> nmt_terrain_offset(std::vector<glm::dvec2> const &Points, bool &Foreign) const;
	// the same along the edges the chunk shares with the chunks beside it in memory
	std::optional<double> nmt_seam_offset(heightmap::chunk_key const &Key, bool &Foreign) const;
	// the offset a chunk made from the model where there's no terrain gets: of the terrain made from the model beside it, empty
	// (the offset of the scenery) beside terrain made by hand or none
	std::optional<double> nmt_chunk_offset(heightmap::chunk_key const &Key) const;
	// the terrain beside the formation of the track is the one made from the model; Waiting: its squares of the model aren't in yet
	// the tracks changed by hand are told to the terrain: their formations laid anew, of the tracks removed taken away, a
	// track laid onto the terrain of the model given its own, once the mouse lets go; in the step of the history of the change
	void nmt_track_changed(std::vector<TTrack *> const &Tracks);
	void nmt_track_gone(TTrack const &Track);
	// a track about to be changed: where it lies, when it has no name, is what its formation is found by
	void nmt_track_captured(TTrack const &Track);
	// the name the formation of the track is under in the terrain, until it's laid anew
	std::string nmt_formation_kept(TTrack const &Track) const;
	bool nmt_has_formation(TTrack const &Track) const;
	void nmt_carry_formations(std::vector<TTrack *> const *Only);
	void nmt_follow_tracks();
	// the height the ground will have where the terrain is made ahead of the track laid and isn't there yet
	bool nmt_ahead(double const X, double const Z, double &Height) const;
	// the same, else the height of the model with the offset of the scenery where its square is in: the ground where there's no
	// terrain made yet, as under the base map of the top view
	bool nmt_ground(double const X, double const Z, double &Height) const;
	// the squares of the model under the rectangle are in, none of them waiting to be asked for again
	bool nmt_ready(glm::dvec2 const &Min, glm::dvec2 const &Max);
	// Only: the paths of these tracks are shaped anew, the modifiers of those removed taken away; null: all of them. the number
	// of the modifiers laid
	std::size_t nmt_shape_tracks(std::vector<TTrack *> const *Only = nullptr);
	void nmt_update();
	// the terrain of the scenery made from the model around the camera within the download area, a chunk at a time while nothing
	// else is done with the model and the frames are quick: edited chunks wait in memory to be saved, so not the whole area at once
	void nmt_area_terrain();
	void nmt_grow();
	void render_nmt_ui();
	// where the scenery lies: the map to click on, the place typed; true once it's placed
	bool render_nmt_place(bool const Moving, bool const Button);
	// the work under way: what's left of it and the button to stop it; Compact: one line, for the 3d view
	void render_nmt_progress(bool const Compact);
	// the formations of the tracks led into the terrain, down or up to it, or taken out of it; one step of the history each
	void nmt_pull_terrain(std::vector<TTrack *> const &Tracks);
	void nmt_restore_terrain(std::span<TTrack *const> const Tracks);
	// the terrain of the selected tracks in the panel of the tracks
	void render_track_terrain(std::vector<TTrack *> const &Tracks);
	// all the tracks of the scenery onto the terrain model, or it under them: step 2 of the terrain model (Terrain_panel), and in
	// the panel of the tracks
	void render_nmt_all_tracks(bool const Terrain_panel);
	// what the last putting of the tracks onto the terrain did, and the places it found to be looked at, each to be shown
	void render_nmt_result();
	// a line from From to To being put onto the terrain kept to be looked at: the place of it to show and what's wrong there
	void nmt_note(nmt_state::finding::kind const What, TTrack *From, TTrack *To, double const Length, glm::dvec3 const &Where, std::string Text, double const Size = 0.0);
	// the place found shown in the 3d view with the track there selected; Profile: the profile of its line opened too
	void nmt_show(nmt_state::finding const &Finding, bool const Profile);
	// the chunks waiting for the terrain model and the tiles of the imagery asked for outlined where they will be, so it's seen
	// what's on its way
	void draw_nmt_pending() const;
	// the download area: a polygon drawn on the map, the boundary of what the orthophoto and the terrain model download in the
	// background, none of them asking for anything outside it (application/editormodenmt.cpp)
	void area_start();
	// Keep: the area drawn taken, else the one before stays
	void area_finish(bool const Keep);
	// a press of the left button while drawing: a point added, or the one under the cursor taken to drag, Shift: removed
	void area_click(bool const Shift);
	void area_update();
	// a point of the area (x, z) where it's drawn: over the map of the top view, on the ground in the 3d view
	glm::dvec3 area_point(glm::dvec2 const &Point) const;
	void draw_download_area() const;
	void render_download_area_ui(editor_orthophoto::statistics const &Stats);
	// the download area a square of the side, km, around the camera
	void area_square(int const Side);
	// the chunk of the terrain (x, z) touches the area, or there's none
	bool in_download_area(glm::dvec2 const &Low, glm::dvec2 const &High) const;
	// over the 3d view while the terrain panel isn't seen
	void render_nmt_banner();
	// the grade lines fitted, the tracks nearly parallel under 5.1 m apart brought onto one, a track going away from them fading back onto its own
	void nmt_share_grades();
	void grade_lines_load();
	void grade_lines_store();
	bool on_route_grade_line(TTrack const &Track);
	std::vector<TTrack *> const &grade_line_beside();
	std::size_t grade_line_follow(std::vector<editor_track::route_sample> const &Before);
	void grade_line_take_off(bool const Off);
	// the grade line the route shares, by most of its paths; -1 when it shares none
	int route_grade_line();
	// the plain tracks from switch to switch the track is one of, a switch by itself; Alone: the track only
	static std::vector<TTrack *> grade_line_run(TTrack &Track, bool const Alone);
	// the run of the track clicked onto the grade line of the route by hand, or off it if it's on it; a route sharing none makes one with it
	void grade_line_pick(TTrack &Track, bool const Alone);
	// all the tracks of the grade line, wherever they are, for the view while they're picked
	std::vector<TTrack const *> const &grade_line_members(int const Number);
	void draw_grade_line_pick();
	// a piece split off a track lies on the grade line the track does
	void grade_line_split(TTrack const &Original, TTrack const &Created);
	// a track changed keeps its grade line under the key it has after it; a new one between two tracks of a line, a switch put into one, lies on it
	void grade_line_captured(TTrack const &Track);
	void grade_lines_committed(std::vector<TTrack *> const &Tracks);
	void grade_line_renamed(TTrack const &Track, std::string const &Old);
	void render_profile_grade_line();
	// the tracks laid since the step of the history hidden in the ground, told over the 3d view with the way to fit the ground to them
	void nmt_check_buried(std::size_t const From);
	void render_nmt_buried();
	// what to do first, in the middle of the view of a scenery with no tracks nor terrain
	void render_empty_scenery_hint() const;
	// the camera outside the download area: no photos there, told at the bottom of the view with the way to the area
	void render_outside_area_hint();
	// the 3d camera under the ground, as after the view from above or the terrain model made under it, lifted over it
	void camera_above_ground() const;
	bool nmt_busy() const;
	// the terrain made so far stays, what's waiting is dropped, the grade lines not fitted yet are left
	void nmt_stop();
	// a scenery begun from nothing, with no tracks nor terrain, has the terrain loaded in the background as the first track is laid,
	// where it lies on the map, with no question in the way: a line of the panel of the laying tells it, with the button to go without
	void nmt_offer();
	void nmt_offer_start();
	// the place picked in the terrain window: the terrain model and the orthophoto take it
	void nmt_place_scenery(glm::dvec2 const &Point);
	void nmt_accept_offer();
	// the answer without terrain: the tracks lie on the plane, nothing of the terrain model is loaded by itself any more, under the
	// tracks laid nor around the camera, in the scenery open; the settings stay as they are for the other sceneries
	void nmt_decline_offer();
	// the terrain of the download area made around the camera by itself: as the settings have it, unless declined for this scenery
	bool nmt_area() const;
	// the whole scenery: tracks, includes and models, moved up or down as one undo step
	std::size_t nmt_join_ends();
	// the turntables as they lie, each with the ends of the tracks running up to it on its rim
	std::vector<nmt_state::turntable> nmt_turntables() const;
	// each turntable level at the height of the tracks running up to it, its include with it, before the grade lines are fitted:
	// at the height of the ones fitted already, else of the terrain model beside its rim; the number of them moved
	std::size_t nmt_level_turntables();
	// Unfitted: only the tracks whose grade line isn't fitted yet, the scenery left at its height
	void nmt_auto_start(bool const Unfitted = false);
	void nmt_auto_step();
	// the grade line of the line of tracks through the track fitted to the terrain model and applied; false if it couldn't be.
	// The line runs over the tracks not Fitted, the ones fitted stay as they are and the line meets them. Where the model falls
	// away under the line by the abutments the tracks go over on a bridge; Laid: the tracks just laid, the formation fills it and
	// they are cut only where they can't follow the line otherwise
	bool nmt_fit_line(TTrack &Track, std::function<bool(TTrack const *)> const &Fitted, bool const Laid);
	// the tracks laid in one go since the history step From put onto the terrain model as one line, as the tracks go onto the
	// terrain: the track ending at End then the one the laying goes on from
	bool nmt_fit_laid(std::size_t const From, glm::dvec3 const End);
	// the tracks laid one after another on one straight or one arc, cut by the grade lines fitted before, made one again
	void nmt_merge_laid(std::unordered_set<TTrack const *> &Laid);
	// the points of the paths of the track about a metre apart, in squares of the plan
	static void nmt_sample_paths(TTrack const &Track, std::map<std::pair<int, int>, std::vector<nmt_state::laid_point>> &Points);
	// terrain and survey helpers (srk, nmt, infra, profile)
	struct nmt_line_fit; // what nmt_fit_line() works out step by step
	struct nmt_grade_share; // what nmt_share_grades() does
	struct area_sketch; // what draw_download_area() draws with
	struct pending_sketch; // what draw_nmt_pending() draws with
	struct infra_sketch; // what draw_infra_overlay() draws with
	struct point_gathering; // what infra_adopt() gathers the point objects with
	struct point_object;
	struct infra_recognition; // what infra_recognize() looks for the objects with
	void nmt_auto_offset(double const lift, std::vector<double> &kept);
	void nmt_auto_queue();
	void nmt_auto_begin();
	bool nmt_touches(TTrack *Track, std::unordered_set<TTrack const *> const &fitted) const;
	bool nmt_auto_line();
	static std::map<std::pair<int, int>, std::vector<nmt_state::laid_point>> nmt_sample_around(std::unordered_set<TTrack const *> const &laid);
	std::unordered_set<TTrack const *> nmt_laid_since(std::size_t const From) const;
	void nmt_rim_heights(nmt_state::turntable const &table, std::vector<double> &fitted, std::vector<double> &model);
	std::set<scene::instance_handle> nmt_table_includes(nmt_state::turntable const &table, double const rise, std::vector<standing_template> const &standing, std::vector<std::pair<standing_template, template_item>> &moves) const;
	void nmt_move_with_tables(std::vector<std::pair<standing_template, template_item>> const &moves, std::vector<std::pair<TAnimModel *, double>> const &models);
	void render_nmt_placed(bool const busy);
	void render_nmt_load(bool const busy);
	void render_nmt_sheets();
	void render_nmt_band(bool const tracks, bool const busy);
	void render_nmt_formation(bool const tracks, bool const busy);
	void render_nmt_settings(bool const tracks, bool const busy);
	void render_nmt_messages(bool const busy);
	void render_area_drawing();
	void render_area_square_popup();
	void render_area_squares();
	void render_area_progress(editor_orthophoto::statistics const &Stats);
	double nmt_pending_level(glm::dvec2 const &camera) const;
	static void render_nmt_finding(nmt_state::finding const &finding, std::size_t const index, std::optional<std::pair<std::size_t, bool>> &clicked);
	void render_nmt_all_anew(std::size_t const unfitted, std::size_t const all, std::size_t const hand, bool const ready);
	void select_unfitted();
	void render_nmt_unfitted(std::size_t const unfitted, std::size_t const all);
	bool nmt_make_pending_chunk(heightmap::chunk_key const key, bool const refilled, std::vector<heightmap::chunk_key> &changed);
	int nmt_make_pending(std::vector<heightmap::chunk_key> &changed);
	void nmt_chunks_made(std::vector<heightmap::chunk_key> const &changed);
	char const *nmt_area_reason() const;
	void nmt_area_held(char const *Reason);
	void nmt_area_list(heightmap::chunk_key const &centre);
	void nmt_area_chunk(heightmap::chunk_key const &key, double const now);
	void nmt_begin_formation(heightmap::modifier &modifier, nmt_place const &place, int const piece) const;
	std::map<std::tuple<TTrack *, int, int>, heightmap::modifier> nmt_formations(std::vector<TTrack *> const *Only, std::vector<nmt_place> &over) const;
	void nmt_drop_same(std::vector<TTrack *> const &Only, std::vector<heightmap::modifier> &laid);
	std::vector<std::string> nmt_formations_gone() const;
	std::vector<TTrack *> nmt_changed_shaped(std::vector<std::string> const &Dropped) const;
	static double nmt_usual_bed();
	static void nmt_path_places(TTrack *track, std::size_t const path, double const Step, double const usual, double const shallower, double const shoulder, std::vector<nmt_place> &result);
	void nmt_mark_over(std::vector<nmt_place> &result) const;
	std::vector<std::size_t> infra_along() const;
	void render_infra_bound_row(std::size_t const index, std::optional<std::size_t> &unbind) const;
	struct infra_candidate;
	bool infra_shown(infra_candidate const &Candidate) const;
	void infra_choose(std::optional<infra::category> const Group, bool const Chosen);
	void render_infra_filter();
	static std::string infra_candidate_text(infra_candidate const &candidate);
	void render_infra_candidate(int const i);
	void render_infra_group(infra::category const group, std::vector<int> const &rows);
	void infra_carry(infra::binding &binding, infra::binding &&moved, std::vector<glm::dvec3> const &standing, std::optional<double> const &facing);
	void infra_adopt_object(TTrack &Track, point_object const &object);
	struct profile_sketch; // what draw_profile_overlay() draws with
	struct profile_plot; // what draw_profile_canvas() draws with
	struct profile_canvas_editing; // what profile_canvas_edit() edits with
	void profile_drag_tooltip() const;
	struct profile_point_fields; // the fields of render_profile_point()
	void render_profile_joint() const;
	void render_profile_findings() const;
	void render_profile_tabs();
	std::vector<TTrack *> profile_tracks_changed(std::size_t const Edits) const;
	void profile_tell_applied(std::vector<editor_track::height_gap> const &gaps, std::size_t const changed, std::size_t const added, std::size_t const bridged);
	void profile_follow_beside(std::vector<editor_track::route_sample> const &before);
	void render_profile_shaping();
	void render_conversion_offer();
	void render_ground_file(std::size_t const index);
	void render_ground_materials();
	void profile_ballast_formations(std::vector<std::pair<double, double>> &beds) const;
	void profile_generate_chunk(heightmap::chunk_key const &key, std::vector<std::pair<double, double>> const &Beds, double const Reach, int &made, int &skipped);
	void profile_resample_beds();
	void profile_zone_switches();
	void profile_zone_timbers();
	profile::line profile_refit_line(profile::line const &Line) const;
	void profile_tell_unfitted(stored_profile const &entry, double const before) const;
	struct profile_joining; // what profile_restore_parts() puts the designs together with
	void fitted_mark_layer(scene::layer_handle const layer, std::set<std::pair<std::string, std::uint64_t>> const &standing) const;
	std::vector<std::string> profile_library_lines(scene::layer_handle const layer) const;
	// the tool of the terrain the left mouse button works
	enum class terrain_tool
	{
		none, // picks the models, as in the surroundings
		chunks, // adds a chunk, Shift: removes it
		sculpt, // raises the ground, Shift: lowers it
		smooth,
		level, // leads the ground to the target height, Ctrl: picks the target height under the cursor
		paint, // paints the chosen material, Shift: the first material of the palette
		spacing, // selects chunks (Ctrl: adds or takes away one), whose point spacing is then converted
		water, // outlines a body of water
		restore, // takes the touch-ups over the modifiers back
		fill, // outlines an area filled with a material
		holes, // cuts holes in the ground (portals of tunnels), Shift: closes them
		grass, // grows the chosen kind of grass, Shift: takes the grass away
		fields // outlines a field: a surface cut out of the terrain with a material of its own, the ground under it made wavy
	};
	terrain_tool m_terrain_tool{terrain_tool::none};
	bool terrain_brush() const
	{
		using enum terrain_tool;
		return m_terrain_tool == sculpt || m_terrain_tool == smooth || m_terrain_tool == level || m_terrain_tool == paint || m_terrain_tool == restore || m_terrain_tool == holes ||
		       (m_terrain_tool == grass && false == m_grass_path);
	}
	// the point of the ground of the terrain under the cursor, found along the ray through the cursor, so it's found also over
	// a hole and behind the grass. returns: false if the ray meets no terrain
	bool terrain_cursor(glm::dvec3 &World) const;
	// the grass of the terrain: the palette, the kind grown, presets
	void render_grass_ui();
	// the point of the ground under the cursor in this frame, for the points put on the ground (outlines, areas, brushes): along the ray
	// through the cursor to the terrain; the depth read back (a frame late, and stopped by the models over the ground) only where
	// there's none. false: nothing under the cursor
	bool cursor_on_ground(glm::dvec3 &World);
	// converts the point spacing of the selected chunks to m_terrain_convert_spacing
	void convert_selected_chunks();
	// the chunks selected with the spacing tool taken out of the terrain, in one step of the history
	void remove_selected_chunks();
	// takes the height of whatever is under the cursor (terrain, track, model) for the target of the level brush. returns: false if there's nothing
	bool pick_terrain_target();
	bool terrain_clicking() const
	{
		using enum terrain_tool;
		return m_terrain_tool == chunks || m_terrain_tool == spacing || m_terrain_tool == water || m_terrain_tool == fill ||
		       m_terrain_tool == fields || grass_on_path();
	}
	// the 3D grass tool grows the grass under the brush, or (m_grass_path) in a band along a path clicked on the ground
	bool grass_on_path() const { return m_terrain_tool == terrain_tool::grass && m_grass_path; }
	// the grass grown (or taken away, Erase) in the band along the path clicked, as one step of the history
	void grow_grass_along(bool Erase);
	void render_grass_path_ui();
	// Alt+LMB with the ground texture or the 3D grass: the material or the kind of grass under the cursor chosen in its palette
	void pick_terrain_under_cursor();
	// the kind of grass growing the densest under the cursor
	bool grass_at_cursor(std::uint16_t &Kind) const;
	// what's painted at the point of the terrain under the cursor: the materials with their share (%), the slots of the chunk in use
	bool paint_at_cursor(std::vector<std::pair<std::uint16_t, int>> &Weights, std::size_t &Used) const;
	// fills the outlined area with the material of the chosen palette entry, turned by m_paint_rotation
	void fill_terrain_area();
	// TreeGenX: the trees of the generator planted on the scenery
#include "application/editormodetreegenx.h"

	// the fields (editormodefields.cpp): surfaces cut out of the terrain within the outline of the Fill tool, each with a material
	// of its own, kept in a list to be changed later; painted into the paint of the chunks, or as a mesh of its own over a hole
	// (out of the 8 materials a chunk holds, its seam showing); the ground under them made wavy; the slopes of the formation
	// modifiers made natural
	struct field_settings
	{
		float feather{1.0f}; // metres the field blends into the ground around over
		float noise{0.3f}; // metres its edge wanders in and out by
		float noise_scale{4.0f}; // about how long the waves of the edge are
		int grass{-1}; // the 3D grass under it: -2 left, -1 taken away, 0 or more: that kind grown
		bool separate{false}; // a mesh of its own over a hole instead of the paint of the chunks
		bool everywhere{false}; // where the slopes are made natural: the whole scenery, or around the camera
		float radius{1500.0f};
	};
	field_settings m_field;
	// the ground under a field made wavy: rolling hills, furrows of a field, bumps, long waves, a hollow or a mound
	struct terrain_waves
	{
		enum kind { hills, furrows, bumps, waves, hollow, grid, strips, field, count };
		// the profile of a wave: rounded as a sine, sharp ridges, sharp valleys, terraces, flat tops; how sharp it goes
		enum profile { smooth, ridges, valleys, terraces, plateaus, profiles };
		bool on{false};
		int kind{hills};
		float height{0.4f}; // metres, from the lowest to the highest point of a wave; negative for the hollow, upside down
		float length{25.0f}; // metres, of a wave
		float angle{0.0f}; // degrees the furrows and the waves run at, counterclockwise from x
		float edge{6.0f}; // metres inside the outline over which the waves fade in from nothing
		float variation{0.35f}; // 0..1, how much the waves differ from one another
		int shape{smooth};
		float sharpness{0.5f}; // 0..1: 0 the profile still rounded, 1 its corners and edges as sharp as it gets
		int steps{4}; // of the terraces, from the bottom of a wave to its top
		float roughness{0.0f}; // 0..1, small bumps over the whole surface, as clods of a field
		// the cultivated field: the rows (height and length above) along the angle, or along the longest side of the outline
		bool auto_direction{true};
		float drift{0.8f}; // metres the rows wander sideways over a hundred, as a tractor drives them
		float lands{30.0f}; // metres, of the lands ploughed with a crown in the middle and a dead furrow between them; 0: none
		float land_height{0.12f}; // metres, of the crown of a land over its dead furrows
		float headland{18.0f}; // metres, of the headland along the edge, where the tractor turns and the rows go round; 0: none
		float tramlines{24.0f}; // metres between the tramlines, the two ruts of the sprayer; 0: none
		float ruts{0.07f}; // metres, how deep the ruts of the tramlines go
	};
	terrain_waves m_waves;
	// the crop sown in the field cut out: 0 none (the material of the palette, the grass chosen), else a preset of
	// editormodefields.cpp which gives the material, the 3D grass and the layout of the field
	int m_crop{0};
	float m_crop_sown{0.f}; // stalks per square metre of the crop sown in the field cut out, "dens=" of its field
	void render_crop_options();
	// the preset Crop put in the settings of the Fields: the waves of the ground, the edge
	void choose_crop(int Crop);
	// the kinds of the grass palette named as the crops take the plants of the presets as they are now
	void update_crop_kinds();
	void render_field_layout();
	// the crop chosen put on the field cut out: its texture (where the game has it), its 3D grass, its tramlines and the stalks sown
	void sow_crop(heightmap::surface_patch &Patch);
	// From data: the outline of the field taken from the cadastral parcels of ULDK (GUGiK), a click on the ground or the number
	bool m_parcel_click{false};
	std::array<char, 64> m_parcel_number{};
	std::vector<std::vector<glm::dvec2>> m_parcels; // taken so far, joined into the outline
	std::vector<std::string> m_parcel_ids;
	std::string m_parcel_status;
	void render_parcel_options();
	parcel::request m_parcel_request; // the parcel being fetched, in a thread of its own
	bool m_parcel_add{false}; // what's being fetched is joined to those taken
	// the parcel under World (or of Number when it isn't empty) asked for; Add: joined to those taken, or taken away when it's one
	// of them. The answer is taken by parcel_answer() once it has come
	void parcel_fetch(glm::dvec3 const &World, std::string const &Number, bool Add);
	void parcel_answer();
	// the grass of the field Patch grown in it: as dense as its field sows it, or fully
	void grow_patch_grass(heightmap::surface_patch const &Patch);
	// the tramlines of a field painted (heightmap::surface_patch::field): the soil in the ruts, the grass thinned
	void paint_tramlines(heightmap::surface_patch const &Patch);
	heightmap::modifier::natural_shape m_natural{0.8, 15.0, 0.15, 0.3, 0.08};
	int m_patch_selected{-1}; // field chosen in the list
	heightmap::surface_patch m_patch_edit; // its copy the widgets edit, kept while one of them is held
	int m_patch_edited{-1}; // which field m_patch_edit is of
	std::string m_patch_reoutline; // the field whose outline was put back to be drawn again: cutting out changes it
	void render_fields_ui();
	void cut_out_field();
	void render_waves_options();
	// the ground within Outline made wavy as m_waves says; returns true if it changed
	bool apply_waves(std::vector<glm::dvec2> const &Outline);
	// a combo of what's done with the grass; true if changed
	bool grass_choice(char const *Label, int &Choice) const;
	// a field painted into the chunks, with its grass
	bool paint_patch(heightmap::surface_patch const &Patch);
	// the list of the fields set to All, the ones of Changed painted again with the ones over them they touch, the ground under the
	// ones of Cleared given back the first material of the palette
	void repaint_patches(std::vector<heightmap::surface_patch> All, std::vector<std::size_t> const &Changed, std::vector<heightmap::surface_patch> const &Cleared = {});
	void render_patches_list();
	void naturalise_slopes(bool Natural);
	// the track bed, the embankments and the cuttings cut out along the formation modifiers as painted surfaces of their own
	// (editormodetrackbed_cut.cpp)
	struct TrackBedSettings
	{
		float length{100.0f}; // the longest piece along the axis
		float step{5.0f}; // between the points of the outlines along the axis
		float reach{60.0f}; // the farthest a slope goes from the edge of the track bed
		float tolerance{0.15f}; // how far off the slope of the modifier the ground may be, still the slope
		float leastSlope{0.5f}; // a narrower slope isn't made a piece of its own
		float radius{1000.0f}; // around the camera
		bool everywhere{false}; // all the modifiers of the terrain
		float bedFeather{0.5f}; // the transition of the track bed into the slopes
		float slopeFeather{1.5f}; // the transition of the slopes into the ground
		int bedGrass{-1}; // the grass on the track bed taken away
		int slopeGrass{-2}; // and on the slopes left
		float noise{0.3f}; // metres the edges wander by
		float noiseScale{4.0f}; // about how long their waves are
	};
	TrackBedSettings m_track_bed;
	void render_track_bed_options();
	std::vector<std::size_t> track_bed_modifiers() const;
	void cut_track_bed();
	// the pieces cut put in as painted surfaces after the ones that stay; how many of the track bed and of the slopes
	std::pair<std::size_t, std::size_t> track_bed_patches(std::vector<track_bed::Piece> &pieces, std::vector<heightmap::surface_patch> &patches, std::vector<std::size_t> &made) const;
	// the brush, the hovered chunk and the outlines of water drawn over the viewport
	void draw_terrain_overlay();
	// forgets what's known about the ground, after the terrain changed
	void forget_ground();
	// the ground gathered where the terrain changed in the rectangle (x, z) gathered again when asked for, the rest kept
	void forget_ground_in(glm::dvec2 const &Min, glm::dvec2 const &Max);
	// conversion of the ground of the terrain files of the scenery (terrain directive, .txtf/.btf) to heightmap terrain
	struct ground_conversion
	{
		struct source
		{
			std::string file; // as the terrain directive names it
			std::uint16_t reference{0}; // see scene::terrain_file::reference_of()
			bool text{false}; // read from the text file, rather than the binary one
			bool good{false};
			bool chosen{true};
			std::string message;
			std::size_t first{0}; // of its triangles
			std::size_t count{0};
		};
		bool open{false};
		std::vector<source> files;
		std::vector<std::array<glm::dvec3, 3>> triangles;
		std::vector<std::uint16_t> materials; // of the triangles: index of the name
		std::vector<std::string> names; // of the materials
		std::set<std::size_t> chosen; // materials to convert
		std::string status;
	};
	ground_conversion m_ground_conversion;
	// reads the triangles of the terrain files of the scenery for the conversion
	void load_ground_files();
	// the folder of the textures as a browser, in the window of the node bank while the terrain is edited: the textures and the
	// materials can be dragged onto the fields which take a material
	struct texture_browser
	{
		struct item
		{
			std::string name; // as the materials are named: relative to the folder of the textures, without the extension
			std::string label; // the file, without the folder
			bool material{false}; // there's a .mat file of the name
		};
		std::string folder; // relative to the folder of the textures, empty or with a trailing slash
		std::vector<std::string> folders; // under the current one
		std::vector<item> items;
		bool listed{false};
		std::array<char, 64> filter{};
		float size{96.f}; // of the images, pixels
		std::string selected;
		struct thumbnail
		{
			int texture{0}; // 0: none
			int material{0}; // the material the texture is the first of, 0: a texture alone
			double shown{0.0}; // when it was last asked for, ImGui time
		};
		std::map<std::string, thumbnail, std::less<>> thumbnails; // texture shown for the item of the name
		bool refresh{false}; // all the images to be let go of and read again
		int loads{0}; // textures read in the frame, a few at most so the browser doesn't stall the editor
		int loadsframe{-1};
	};
	texture_browser m_textures;
	void render_texture_browser();
	// texture of the image of the item of the browser, 0 while there's none
	std::uint64_t texture_thumbnail(texture_browser::item const &Item);
	// the textures of the images out of sight for a while taken out of the memory: a picker of thousands of them scrolled
	// through would keep them all, full size, until the memory ran out
	void thumbnails_trim();
	// takes a material dragged from the texture browser onto the item drawn last. returns: true if one was dropped, its name in Name
	static bool material_drop(std::string &Name);
	// the same, for a text field
	static bool material_drop(char *Buffer, std::size_t Size);
	// replaces the chosen triangles of the chosen terrain files with chunks of heightmap terrain of their shape, painted with
	// their materials; the files lose them on save. returns: summary for the user
	std::string convert_ground();
	// the conversion of the terrain files (.txtf/.btf) to heightmap terrain: its button, the choice of files and materials
	void render_terrain_conversion();
	// handles a click of the chunk, spacing and water tools (Shift: the other way round)
	void handle_terrain_click(bool const Shift);
	// writes the changes to the files of scenery opened for editing (Ctrl+S)
	bool save();
	// places include of specified scenery template at the cursor, in the active layer
	void place_include(std::string const &File, functions_panel::rotation_mode RotationMode, float FixedRotation);
	// undo and redo of placing or removing an include: brings removed include back, or removes it
	void toggle_include(scene::instance_handle Instance);
	// makes specified include the selected one, 0 clears the selection
	void select_include(scene::instance_handle Instance);
	// writes parameter values of the selected include to its directive, and shows the outcome in the scene
	void apply_include();
	// replaces directive of specified include, and the models shown for it
	void set_include_directive(scene::instance_handle Instance, std::string const &Directive);
	// undo and redo of an include snapshot
	void restore_include(EditorSnapshot &Snapshot);
	// undo and redo of the includes placed, removed or changed together
	void restore_includes(EditorSnapshot &Snapshot);
	// gizmo for the selected include, limited to what the parameters of its template can express
	void render_include_gizmo(glm::mat4 const &View, glm::mat4 const &Projection, glm::dvec3 const &Camerapos);
	// exports the scenery in legacy (text) format, with layers hidden in the editor left out of the picture
	void export_scenery();
	// "Export to .scn": the scenario with the files of its maps the packages of the world source hold, and the files stored beside them,
	// written as text into the folder export of the game (world_source_editor::MapStore::Export()); false if it failed or there's none
	bool exportScn();
	// leaves the editor into the cab of the vehicle nearest to the camera (Shift+F11), as F5 does in the free camera; false: none near
	bool drive_nearest_vehicle();
	// works the brush of the terrain under the cursor while the left mouse button is held
	void handle_terrain_brush(double Deltatime);
	// the chunk of the terrain (if any) covering the given world point
	editor_terrain *terrain_at(double X, double Z);
	// the chunks of the terrain held in memory
	std::vector<editor_terrain *> active_terrains() const;
	// samples the selected model instance's geometry into the chunks of the terrain it covers, then removes it
	void capture_terrain();
	bool m_terrain_open{false};       // the terrain is the field of work, chosen in the toolbar
	bool m_models_open{false};        // the models are the field of work, chosen in the toolbar
	// a model of the folder of the models put in the scenery and selected; Parameters go after its skin, such as "lights 3"
	void place_model_file(std::string const &File, std::string const &Parameters = {});
	// eu07 -model: the model of the file alone at the origin, the field of work of the models open on it
	void open_model_view();
	// the camera framing the model once its box is known, then turning slowly around it until the mouse is used; the skins
	// found in the sceneries taken in
	void update_model_view(double Delta);
	// the model shown and its skin, at the top of the inspector; false when the model couldn't be read, so that the inspector shows
	// nothing more of it
	bool render_model_view();
	// a click of the field of work of the models: true when it was all of it, false when the node clicked is to be selected
	bool modelsClick(scene::basic_node *Node);
	// the states of the lamps of the model, picked in the window of the models, made those it starts with in the scenery; Before are
	// those it had. false when the node can't be changed
	bool setDefaultLamps(TAnimModel &Model, std::vector<float> const &Before);
	// the lamps of the model of the snapshot (Action::Lamps) set as it has them, and the snapshot given those they had
	void swapLamps(EditorSnapshot &Snapshot);
	// the name, the place, the angles and the scale of the model of the snapshot (Action::Properties) set as it has them, and the
	// snapshot given those the model had. the rest of its group stays, as it does when they are changed in the inspector
	void swapProperties(EditorSnapshot &Snapshot);
	bool enter_cab(TDynamicObject &Vehicle); // the cab of the vehicle loaded as by getting in, the camera in the seat of the driver
	bool takeCab(TDynamicObject const &Vehicle, int Index); // another cab of the vehicle taken, the camera in the seat of its driver
	// the camera of the cab of the vehicle owning it at its place there, looking ahead of the cab
	void aim_cab_camera();
	// the cab model of the vehicle drawn in place of its low poly inside (none: the one drawn before as it was)
	void display_cab(TDynamicObject *Vehicle);
	// the vehicle driven before the first "Get in the cab" of the editor (its name; empty when none was), driven again as the editor
	// is left: the cab entered is the editor's, not the player's
	std::optional<std::string> m_driven_before_cab;
	bool m_cabview{false};            // the cab of the vehicle driven is drawn, as from the seat of the driver
	std::optional<std::pair<std::string, bool>> m_cabdisplayed; // the vehicle whose cab model is drawn for the editor, and whether it was before
	// the vehicles nobody drove whose front cab the editor took to get in, given back as the editor is left
	std::set<std::string, std::less<>> m_cabstaken;
	// the vehicles whose cab was changed in the editor, with the index of the cab they were in before (take_cab())
	std::map<std::string, int, std::less<>> cabsBefore;
	// the keys of the game, read from its file when the view of the cab first needs them: those of the lights of the cab switch them
	// there (cabLightKey())
	std::optional<driverkeyboard_input> cabKeys;
	bool cabLightKey(int Key, int Action, int Mods);
	float m_terrain_spacing{2.0f};    // point spacing of the chunks made and of the spacing tool
	float m_terrain_baseheight{0.0f}; // height of chunks made where there's no ground
	int m_terrain_add_count{4};       // chunks along a side added around the camera
	float m_terrain_brush_radius{12.0f};
	float m_terrain_brush_strength{4.0f}; // metres per second while held; for the paint, how fast it covers
	// each tool has its brush of its own: the radius and the strength above are those of the tool they were last synced for
	terrain_tool m_terrain_brush_of{terrain_tool::none};
	// takes the brush of the tool chosen now, keeping the one of the tool left; Store: the settings are written to the disk
	void terrain_brush_sync(bool const Store = false);
	// the level brush
	float m_terrain_target{0.0f}; // height the ground is led to
	int m_terrain_level_mode{0}; // 0: up and down, 1: only raises, 2: only lowers
	bool m_terrain_target_from_stroke{false}; // the target is the height where a stroke starts
	bool m_terrain_stroke{false}; // a stroke of the brush is under way
	bool m_terrain_picking{false}; // the next click picks the target height
	int m_terrain_layer{0};               // entry of the palette painted
	bool m_grass_path{false};             // the 3D grass along a path clicked, not under the brush
	std::vector<glm::dvec3> m_grass_path_points;
	scatter::band_settings m_grass_band{1.0, 1.0, 1.0}; // the band of the 3D grass along the path
	int m_grass_kind{0};                  // entry of the grass palette grown
	heightmap::grass_def m_grass_edit;    // the chosen kind of grass while it's edited
	int m_grass_edit_of{-1};              // the kind in m_grass_edit, -1: none
	bool m_grass_edit_active{false};      // a field of the chosen kind is being dragged
	std::array<char, 128> m_terrain_material{"grass"}; // material added to the palette
	float m_terrain_material_size{0.0f};   // metres its textures repeat at, 0: given by the material
	float m_terrain_layer_size{0.0f};      // repeat of the chosen palette entry, while it's dragged
	bool m_terrain_layer_size_dragged{false};
	float m_terrain_layer_rotation{0.0f};  // angle of the chosen palette entry, while it's dragged
	bool m_terrain_layer_rotation_dragged{false};
	std::vector<glm::dvec3> m_water_points; // outline of a body of water being drawn
	float m_water_level{0.0f};
	bool m_water_level_edited{false}; // the level was given by hand, the points clicked don't change it
	std::array<char, 128> m_water_material{""};
	int m_water_selected{-1};
	std::array<char, 128> m_water_selected_material{""}; // material of the chosen water, while it's edited
	int m_water_material_of{-1}; // the water whose material is in the field above
	float m_water_selected_size{0.0f}; // metres its texture repeats at, 0: given by the material
	std::set<heightmap::chunk_key> m_terrain_selection; // chunks chosen with the spacing tool
	float m_terrain_convert_spacing{1.0f}; // point spacing the selected chunks are converted to
	bool m_terrain_convert_paint{true}; // chunks converted to 0.5 m get paint samples every 0.5 m too
	std::vector<glm::dvec3> m_paint_outline; // of the area filled with a material
	float m_paint_feather{0.0f}; // metres the filled material blends in over across the outline, 0: sharp
	float m_paint_rotation{0.0f}; // degrees the textures of the filled material are turned by
	float m_water_selected_level{0.0f}; // level of the chosen water, while it's edited
	bool m_water_level_dragged{false};
	std::string m_terrain_status;
	// the window listing the chunks of the terrain, the files they're kept in and their triangles (editormodeterrainchunks.cpp)
	void render_terrain_chunks_window();
	// the camera brought over the chunk, to look at the whole of it
	void go_to_terrain_chunk(heightmap::chunk_key const &Key);
	struct terrain_chunk_row
	{
		heightmap::chunk_key key{0, 0};
		int cells{0}; // quads along a side; 0: unknown
		bool stored{false}; // in a pack file as it's on the disk
	};
	struct terrain_chunk_list
	{
		bool open{true};
		bool scanned{false}; // the pack files were read
		bool modified{false}; // the terrain had unsaved changes when last seen: once it hasn't, it was saved and the files are read again
		std::vector<std::pair<heightmap::chunk_key, int>> stored; // the chunks of the pack files, as read last
		std::vector<terrain_chunk_row> rows; // the chunks listed: of the files and of the memory, filtered and sorted
		std::size_t chunks{0}; // listed before the filter
		std::size_t files{0};
		std::size_t triangles{0}; // of the full grids of all the chunks
		double built{-1.0}; // when the rows were made
		bool resort{true};
		int sortcolumn{0};
		bool descending{false};
		std::array<char, 64> filter{};
		std::optional<heightmap::chunk_key> chosen; // outlined in the view
	};
	terrain_chunk_list m_chunklist;

	// the heightmap terrain, shared with the scenery loader so it shows in every mode
	terrain_streamer &m_streamer{EditorTerrain};
	// with world.source: the source and the caches of the scenery made anew after a save (E2, docs/world-format-eu07.md, section 10)
	EditorSourceCompile sourceCompile;

	// geoportal orthophoto layer drawn under the other viewport overlays
	void render_orthophoto_ui();
	void render_map_menu();
	bool m_newscenery_asked{false};
	void render_new_scenery_popup();
	bool restart_for_new_scenery();
	bool restart_editor(std::string const &Scenery);
	bool m_openscenery_asked{false};
	bool m_opened_at_track{false};
	// eu07 -model: the model shown, the skins to put on it, the scan of the sceneries for more, how the camera goes round it
	struct model_view_state
	{
		TAnimModel *model{nullptr};
		std::optional<eu07m_model_panel::facts> facts; // of the model as it was loaded
		std::vector<std::string> skins; // from textures, or from the folder of the textures of the model
		std::size_t skin{0};
		bool neutral{false}; // the grey put on for want of a skin
		std::future<std::vector<std::string>> scan;
		std::array<char, 256> own{};
		bool framed{false};
		bool orbit{true};
		glm::dvec3 centre{0.0};
		double distance{10.0};
		double turn{0.0};
		double shown{0.0}; // seconds since it was framed
		std::vector<std::string> problems; // the errors its loading logged
		bool failed{false}; // it couldn't be read at all
	};
	model_view_state m_model_view;
	// the tracks whose names have letters outside of ASCII, listed once the scenery is opened for editing and in a window of their
	// own: nothing is renamed, the names the scenery has go on working as they did; the editor gives no new name outside of ASCII
	struct track_name_entry
	{
		std::string name; // as it reads (UTF-8)
		std::string ascii; // the name without the letters outside of ASCII
		bool clash{false}; // another path has that name already, or another name gives the same
		bool include{false}; // given by a parameter of an include, which names more than the track with it
		bool written{true}; // in a file the editor writes
	};
	std::vector<track_name_entry> m_track_names;
	bool m_track_names_open{false};
	void check_track_names(bool Report);
	void render_track_names_window();
	bool m_turntable_included{false};
	bool turntable_controls(std::vector<std::string> &Rootstatements);
	bool m_nose_included{false};
	bool nose_controls(std::vector<std::string> &Rootstatements);
	void starter_trainset(std::vector<std::string> &Trailing);
	std::optional<std::pair<glm::dvec3, glm::vec3>> m_saved_camera;
	std::array<char, 64> m_openscenery_search{};
	std::vector<std::string> m_openscenery_list;
	std::string m_openscenery_choice;
	void ask_open_scenery();
	void render_open_scenery_popup();
	// File / Open scenery shows of the scenery chosen its description and the changelog of its versions, read only, with going back
	// to a version and the deletion asked about. File / Save version saves and makes a version: a time stamp and a text of what
	// changed, suggested from the files, confirmed before anything is written. both kept beside the scenery by the editor
	// (editor/sceneryJournal.hpp); a plain save makes no version. editormodeopenscenery.cpp
	struct open_scenery_line
	{
		int number{0};
		std::string time;
		std::string text;
		std::string files;
	};
	struct open_scenery_state
	{
		std::string read; // the choice the description and the changelog were read for
		std::string notes;
		std::vector<open_scenery_line> journal;
		int restore{0}; // the version to go back to, asked about
		bool restore_asked{false}; // the question is to be opened
		bool unsaved_asked{false}; // opening with what isn't saved, asked about
		std::vector<std::string> doomed; // what goes to the recycle bin with the scenery, asked about
		std::string error;
	};
	open_scenery_state m_openscenery;
	void open_scenery_scan();
	void open_scenery_read(std::string const &Name);
	void open_scenery_chosen();
	void render_open_scenery_list(std::string_view const Search, float Height);
	void render_open_scenery_details(float Height);
	void render_open_scenery_buttons();
	void render_open_scenery_unsaved();
	void render_open_scenery_restore();
	void render_open_scenery_delete();
	bool open_scenery_is_current(std::string const &Name) const;
	struct save_version_state
	{
		bool asked{false};
		bool confirming{false}; // the second step: what is written, the last word before it is
		std::string since; // the version the changes are counted from, or that this is the first one
		std::string suggestion;
		std::string text;
		std::string notes;
		std::optional<std::string> notes_read; // the description as the file had it, nothing if it couldn't be read
		bool notes_open{false};
		int number{0}; // of the version to be made
		std::vector<std::string> files; // waiting for the version, saved already
		std::string error;
	};
	save_version_state m_saveversion;
	void render_save_version_popup();
	void render_save_version_edit();
	void render_save_version_confirm();
	void save_version_prepare();
	bool save_version();
	// the description alone, when no file changed since the last version
	bool save_notes();
	// what isn't saved: a count of the changes of the history, a step made, taken back or done again, which clearing the history
	// doesn't touch, against the count at the last save. the serial of the last step at the save tells which steps came after it
	mutable editor_unsaved::HistoryWatch m_history_seen; // the rule: editor_unsaved::IsChange() // NOSONAR: touched by the UI thread only (the fitter threads work on copies)
	mutable std::uint64_t m_edits{0}; // NOSONAR: touched by the UI thread only (the fitter threads work on copies)
	std::optional<std::uint64_t> m_saved_edits;
	std::optional<std::pair<std::uint64_t, std::size_t>> m_saved_state;
	std::pair<std::uint64_t, std::size_t> history_state() const;
	// whether one step was made since the one of this serial was the last (history_steps::one_since())
	bool one_step_since(std::uint64_t Serial) const;
	void watch_history() const;
	void mark_saved();
	bool unsaved() const;
	// for the self-test: which of the windows of the scenery are open, and the text of Save version
	std::string scenery_windows_text() const;
	// the editor closing with what isn't saved: asked about, then confirmed (also by Open, New scenery and going back to a version,
	// which ask themselves)
	bool m_leave_asked{false};
	bool m_leave_confirmed{false};
	bool hold_quit() override;
	void render_leave_popup();
	// a plain save wrote these files: they wait for the next version
	void journal_saved(std::vector<std::string> const &Files, std::vector<std::optional<std::string>> const &Previous) const;
	// the same for the files of the binary format the save wrote (scene::save_result::stored)
	void journal_stored(std::vector<std::pair<std::string, std::optional<std::string>>> const &Files) const;
	// the files the save writes by itself beside the layers, relative to the scenery folder: the catenary files kept apart from
	// the scenery files, and the controls of the turntables and of the noses, named after the scenario file
	std::vector<std::string> filesBesideLayers() const;
	// what the version control of the scenery keeps of it: the files of its layers, those beside them which are there, and the
	// folder of its heightmap terrain
	scenery_files::Tracked trackedFiles() const;
	// File / Repository: the files of the scenery committed to the repository the game folder is in, git or svn (scenery_vcs).
	// git and svn run in the background, the window takes what they give back in the frame they are done
	struct RepositoryChange
	{
		scenery_vcs::Change change;
		bool chosen{true}; // goes into the commit
	};
	enum class RepositoryStep
	{
		read,
		commit,
		pull,
		push
	};
	struct RepositoryWindow
	{
		bool asked{false};
		bool read{false}; // a reply came since the window opened
		std::optional<scenery_vcs::Repository> repository;
		std::vector<RepositoryChange> changes;
		std::string message;
		std::string error;
		std::string progress; // what runs in the background
		std::string status; // how the last step went
		std::future<scenery_vcs::Status> pending;
		RepositoryStep step{RepositoryStep::read}; // of what is pending, or was the last
		std::optional<int> unpushed;
		// the files of the scenery a pull changed: until it is opened again the editor holds them as they were, and its save would
		// undo what came in, so it isn't saved
		std::vector<std::string> updated;
		bool reloadNeeded{false};
	};
	RepositoryWindow repositoryWindow;
	void renderRepositoryPopup();
	void renderRepositoryContent();
	void renderRepositoryChanges();
	void repositoryTakeReply();
	// the changes of the scenery read anew, or the chosen ones committed with the message first
	void repositoryRead(std::vector<scenery_vcs::Change> Commit = {});
	void repositoryCommit();
	void repositoryPull();
	void repositoryPush();
	// the paths of the scenery, its files and the folders it has whole, as the repository is asked about them
	std::vector<std::string> repositoryPaths() const;
	void renderRepositoryButtons();
	void renderRepositoryReload();
	// git: the repository is the game folder, not one above it which holds more (pull and push work on all of it)
	bool repositoryOwn() const;
	std::string repositorySuggestion() const;
	// the settings of the orthophoto: their window open, the frame they were last drawn in
	bool m_orthophoto_window{false};
	void render_orthophoto_window();
	// the user turned the orthophoto on or off, or the scenery keeps it so: the terrain model made, or the area drawn, leaves it as it
	// is then, it turns it on only where nobody chose
	bool m_orthophoto_chosen{false};
	// the user turns the orthophoto on or off: kept with the editor, for the scenery
	void choose_orthophoto(bool const On);
	// the 4K photos by themselves while the view is zoomed in to 15 cm a pixel; the m a pixel of the view, the top view's or of the
	// ground under the camera
	void orthophoto_zoom();
	double view_metres_per_pixel() const;
	// the download area carried along where the camera or the laying comes near its edge, told in the status line
	void area_grow();
	double m_area_grow_time{-100.0};
	bool m_area_grow_limited{false};
	// the tiles of the photo which failed: marked red in the view, counted in the status bar with the button trying them again
	void draw_orthophoto_failures() const;
	// the heights of the ground under the corners of the tiles which failed, outlined on it in the 3D view. A few tiles are asked for
	// each frame, and a tile whose corners were found only again once in a while, so that the outlines don't keep the tiles of the
	// ground in use every frame and their cache growing past its limit
	struct orthophoto_failure_ground
	{
		std::array<double, 4> heights{};
		std::array<bool, 4> found{};
		double asked{-1.0e9};
	};
	void ground_orthophoto_failures(std::vector<std::pair<glm::dvec2, glm::dvec2>> const &Failed) const;
	mutable std::map<std::pair<double, double>, orthophoto_failure_ground> m_orthophoto_failure_ground;
	std::size_t orthophoto_failed_tiles() const;
	void render_orthophoto_status();
	// the terrain loaded in the background as the first track of a new scenery is laid, told in a line of the panel of the laying with
	// the button to go without it
	void render_nmt_offer_line();
	int m_orthophoto_frame{-10};
	bool orthophoto_settings_open() const;
	// view menu: the top view, the lanes of the roads, the structure gauge, the environment
	void render_view_menu();
	// View > Camera speed: the speed of the free camera, the Ctrl multiplier, in the top view as fast as it's zoomed; kept in the
	// settings of the editor and handed to the camera
	void render_camera_settings();
	void apply_camera_settings();
	// ~ (Ctrl): the orthophoto of what the camera sees downloaded before the rest, the ones which failed tried again at once
	void orthophoto_hurry();
	// time of day, day of the year, visibility, clouds and air temperature, as the scenery is seen in the editor
	void render_environment_window();
	bool m_environment_open{false};
	// over the 3d view: the tools of the field of work along its left edge, the modes of the gizmo at its top, the axes of the
	// world and the top view in its top right corner
	void render_viewport_overlays();
	// the tools of the field of work, in the order of the toolbar
	void work_area_tools(std::vector<editor_tool_button> &Buttons);
	void surroundingsTools(std::vector<editor_tool_button> &Buttons);
	void trackTools(std::vector<editor_tool_button> &Buttons);
	void catenaryTools(std::vector<editor_tool_button> &Buttons);
	void roadTools(std::vector<editor_tool_button> &Buttons);
	void terrainTools(std::vector<editor_tool_button> &Buttons);
	void model_tools(std::vector<editor_tool_button> &Buttons); // the toolbar of the field of work of the models
	// the pages and the tools of the power lines (Ctrl+Shift+F7)
	void power_tools(std::vector<editor_tool_button> &Buttons);
	// the tools of the field of work in the toolbar, as icons with their names
	void render_toolbar_tools();
	// the button of the toolbar of the key or the name given clicked, for the self-test; false: none such
	bool press_toolbar(std::string_view const Name);
	// whether undo and redo can be used at the moment
	bool historyFree() const;
	// undo and redo at the end of the toolbar, two square buttons of the side given
	void renderToolbarHistory(ImVec2 const &Corner, float const Side, float const Gap, float const Rounding);
	// what the row of the toolbar holds, written at its left end: the fields of work, the tools
	static void render_toolbar_caption(char const *Text);
	void render_viewport_gizmo();
	void render_view_axes();
	// the camera looking along an axis of the world (0: x, 1: y, 2: z) from its positive or negative side
	void look_along_axis(int const Axis, bool const Positive);
	// origin of the scenery in PUWG 1992 the scenery file gives in its //$g line, if it does
	bool m_georeference_read{false};
	bool m_georeference{false};
	glm::dvec2 m_georeference_origin{0.0}; // northing, easting
	std::string m_georeference_line;
	// //$g and the origin remembered or the one of //$o were apart, by that many m; //$g taken. 0: they weren't
	double m_georeference_differs{0.0};
	void read_georeference();
	void read_georeference(std::vector<std::string> &Files, std::size_t Index);
	void draw_orthophoto();
	void draw_ortho_compass() const;
	// picks up the stored settings and the origin of the current scenery, and the offset of the terrain model the scenery has
	void load_orthophoto_settings();
	void save_orthophoto_settings();
	// the settings of the terrain model changed, kept with the editor, and the offset of the model with the scenery's
	void keep_nmt_settings();
	editor_orthophoto m_orthophoto;
	// the WMS layers of the user's over the orthophoto, the top one first, as the settings of the editor keep them; their tiles are
	// kept in memory only
	std::vector<std::unique_ptr<editor_orthophoto>> m_wms;
	// a WMS layer being added: the address typed, what its capabilities tell, read on a thread of its own, the layers ticked
	struct wms_adding
	{
		std::array<char, 512> url{};
		std::array<char, 64> filter{};
		// the reading is given up: the editor goes. before the reading, so it outlives the future waiting for the reading to end
		std::atomic<bool> closing{false};
		std::future<editor_orthophoto::service_info> reading;
		std::jthread worker; // reads them; declared after the future, so it is joined first
		std::optional<editor_orthophoto::service_info> info;
		std::string service; // the address the capabilities were read of
		std::vector<char> ticked;
	};
	wms_adding m_wms_adding;
	// the orthophoto and the WMS layers of the user's at the bottom of the layers window, with their settings
	void render_base_layers();
	void render_wms_adding();
	// the WMS layers as the settings have them, laid out by the origin and on the ground of the orthophoto, around the camera
	void update_wms_layers();
	// the ground the imagery is fitted onto, the same for the orthophoto and the WMS layers
	void ground_sources(editor_orthophoto &Layer);
	std::size_t m_ortho_resident{0}; // chunks of the terrain in memory, as the imagery last heard of them
	std::size_t m_ortho_waiting{0}; // squares of the terrain model asked for and not in yet, the same
	// the map layers of the foreign sources (editor/foreign_sources.txt) drawn under the tracks of the minimap, when it's asked for
	editor_minimap m_map_underlay;
	// the map above under the minimap of the tracks, at the place of the scenery the orthophoto has
	class map_underlay final : public minimap_underlay
	{
	  public:
		explicit map_underlay(editor_mode &Mode) : m_mode{Mode} {}
		bool controls() override;
		void draw(ImDrawList &Drawlist, std::function<ImVec2(glm::dvec2 const &)> const &Screen, glm::dvec2 const &Low, glm::dvec2 const &High, double const Scale) override;
		std::string status() override;
		void release() override;

	  private:
		editor_mode &m_mode;
	};
	map_underlay m_map_underlay_link{*this};
	std::string m_orthophoto_scenery;            // scenery whose origin is loaded
	std::string m_orthophoto_mark;
	std::vector<std::string> m_orthophoto_area_mark; // the lines of the download area as the scenery keeps them
	// the download area being drawn on the map: its points in the world (x, z), the one dragged
	struct area_drawing
	{
		bool active{false};
		std::vector<glm::dvec2> points;
		int dragged{-1};
	};
	area_drawing m_area_drawing;
	std::vector<glm::dvec2> m_nmt_prefetched; // the download area the terrain model was given
	bool m_area_paused{false}; // the download of the area held by the button; out of the editor it's held anyway
	// the terrain made around the camera within the area: the chunks there, nearest first, the next one looked at, when the next one
	// may be made, those made (or left: the model has no data there, or the chunk is outside the region) since the scenery opened
	struct area_terrain
	{
		std::vector<heightmap::chunk_key> keys;
		std::size_t next{0};
		heightmap::chunk_key centre{0, 0};
		bool listed{false};
		double resume{0.0};
		std::size_t made{0};
		std::size_t square_made{0}; // of them, in the square around the camera now
		bool refit{false};     // chunks made since the photos were last laid onto the ground
		double waiting{-1.0};  // since when the next chunk waits for its model; -1: it doesn't
		std::string held{"-"}; // what held it last, as logged; empty: nothing
		double took{0.0};      // s the chunks of the square around the camera took, all and the longest
		double took_most{0.0};
		std::set<heightmap::chunk_key> empty;
		std::optional<bool> run_only; // the selftest turned it on or off for its run, the setting left as it is
	};
	area_terrain m_area_terrain;
	int m_area_square{0};      // km, the side of the square around the camera waiting for its yes in place of the area there is
	bool m_outside_area_closed{false}; // the note of the camera outside the area closed; open again once it's back inside
	int m_empty_hint_frame{-10};       // the frame the panel of the empty scenery was last drawn in
	glm::dvec2 m_orthophoto_origin_edit{0.0};    // origin being typed in (northing, easting); applied when editing ends

	// hierarchy management
	void add_to_hierarchy(scene::basic_node *node);
	void remove_from_hierarchy(scene::basic_node const *node);
	void erase_model(TAnimModel *model);
	scene::basic_node* find_in_hierarchy(const std::string &uuid_str);
	scene::basic_node* find_node_by_any(scene::basic_node *node_ptr, const std::string &uuid_str, const std::string &name);

	// clear history/redo pointers that reference the given node (prevent dangling pointers)
	void nullify_history_pointers(scene::basic_node *node);
	void render_change_history();
	// the short name of a kind of step in the list of the history
	static char const *history_tag(EditorSnapshot::Action Action);
	void render_settings();
	// in the settings: the assumptions of the project, the editing on the model
	void render_model_settings();
	glm::dvec3 insert_point(std::string &Notice);

	// area fill: scatters models from a package over a polygon outlined in the viewport. a filled area goes on the list of the
	// panel (fill_store, kept in the scenery), to be picked up again later: its outline and settings back in the tool, filled anew
	void render_area_fill();
	void render_fill_area_list();
	void draw_area_fill_outline() const;
	void add_area_fill_point();
	// Enter: the outline filled and put on the list, the tool ready for the next one
	void finish_area_fill();
	// Esc: the outline dropped; an area picked up for a change stays as it was
	void cancel_area_fill();
	void edit_fill_area(std::string const &Id);
	void remove_fill_area(std::string const &Id);
	void show_fill_area(std::string const &Id);
	// the button of the tool: the last step of the area fills still in the history taken back, with the steps done since
	void undo_last_area_fill();
	// the last step of the area fills in the history, none if it holds no such step
	std::optional<std::size_t> last_fill_step() const;
	// a fill made, changed or removed becomes a step of the history: Ctrl+Z takes it back, Ctrl+Y makes it again
	void push_fill_step(std::string const &Id, std::optional<fill_store::area> Before, std::optional<fill_store::area> After, std::vector<EditorSnapshot::fill_model> Models);
	// the models of the area as they stand now
	std::vector<EditorSnapshot::fill_model> fill_models_now(std::string const &Id) const;
	// the models of the area, filled again from its seed, brought to how they stood: the ones not listed are removed, the others
	// put where they were. returns how many are left
	std::size_t keep_fill_models(std::string const &Id, std::vector<EditorSnapshot::fill_model> const &Models);
	// the name of an area changed in the list: the steps of the history which bring the area back bring it with this name
	void relabel_fill_steps(std::string const &Id, std::string const &Label);
	// the area of the step as it was before it (Back) or as the step left it, with its models
	void restore_fill(EditorSnapshot const &Snapshot, bool Back);
	// the settings of the tool as an area, without its outline, id and label
	fill_store::area fill_settings() const;
	// the models the area is filled with, from its seed: the same each time for the same area. returns how many were placed
	std::size_t place_fill_area(fill_store::area const &Area, std::size_t &Target, std::size_t &Unsupported);
	std::vector<TAnimModel *> fill_area_models(std::string const &Id) const;
	std::size_t erase_fill_area_models(std::string const &Id);
	std::vector<glm::dvec3> m_fill_points; // outline vertices (world space) in click order
	std::string m_fill_editing; // the listed area whose outline is in m_fill_points, empty for a new one
	// the rotation of the area picked up and the one of the Functions panel then: the area keeps its own unless it's changed in the tool
	float m_fill_editing_rotation{0.0f};
	int m_fill_editing_panel_mode{-1};
	float m_fill_editing_panel_value{0.0f};
	std::string m_fill_hover; // the area under the cursor in the list, drawn brighter
	std::vector<std::string> m_fill_custom; // user-assembled package of node templates
	int m_fill_custom_idx{-1};
	model_set_ref m_fill_source; // manual = m_fill_custom, otherwise a user set or node bank group
	float m_fill_density{200.0f}; // objects per hectare
	float m_fill_min_spacing{2.0f}; // minimal distance between placed objects (m)
	bool m_fill_random_rotation{true}; // random yaw; otherwise the Functions panel rotation settings apply
	float m_fill_scale_min{1.0f};
	float m_fill_scale_max{1.0f};
	bool m_fill_models_as_ground{true}; // large model instances (terrain tiles) count as ground
	std::string m_fill_status; // result of the last fill, shown in the panel

	// array: copies of the selected model set out in a row, after the array modifier of Blender
	struct array_settings
	{
		int fit{0}; // 0: fixed count, 1: as many as the length takes
		int count{2}; // the model itself included
		float length{10.0f}; // m
		bool relative{true};
		glm::vec3 relative_offset{1.0f, 0.0f, 0.0f}; // of the size of the model, along its axes
		bool constant{false};
		glm::vec3 constant_offset{1.0f, 0.0f, 0.0f}; // m, along the axes of the model
		float turn{0.0f}; // degrees around the vertical axis, each copy against the one before it
		bool ground{false}; // the copies are put as high over the ground as the model is
		bool operator==(array_settings const &) const = default;
	};
	struct array_tool
	{
		static constexpr int limit = 1000; // models in an array, so a slip of the finger doesn't freeze the editor
		static constexpr double minimal_step = 0.001; // m, copies any closer would sit in one another
		array_settings settings;
		// the array made last, which follows the settings until something else is selected or changed
		TAnimModel *base{nullptr}; // model it was made of, nullptr if there's none
		std::size_t step{0}; // size of the undo history with the array at its top
		array_settings applied; // what the copies were set out with
		glm::dvec3 location{0.0}; // of the model then
		glm::vec3 angles{0.0f};
		glm::vec3 scale{1.0f};
		// size of the model asked about last
		TModel3d const *sized{nullptr};
		glm::vec3 size{0.0f};
		std::string status; // outcome of the last operation, shown in the panel
	};
	array_tool m_array;
	void render_array();
	// size of the model of specified instance along its axes, the scale of the instance left out
	glm::vec3 array_size(TAnimModel const &Base);
	// offset of each copy from the one before it, along the axes of the model
	glm::dvec3 array_offset(TAnimModel const &Base);
	// number of the models in the array, the one it's made of included. Step: length of the offset
	int array_count(double const Step) const;
	// location and angles of each copy in turn
	std::vector<std::pair<glm::dvec3, glm::vec3>> array_placements(TAnimModel &Base);
	// true while the array made last follows the settings
	bool array_live() const;
	void make_array();
	// brings the copies of the array made last to what the settings ask for
	void shape_array();
	void update_array();
	void restore_array_snapshot(EditorSnapshot Snapshot, std::vector<EditorSnapshot> &Opposite, bool const Undo);

	// ImGuizmo-based transform gizmo for the selected node
	enum class gizmo_operation { translate, rotate, scale };
	void render_gizmo();
	// gizmo settings, drawn in the toolset window
	void render_gizmo_options();
	// how the top view draws the tracks: as a combo with the colour of the rails, or as items of a menu
	void render_top_tracks_choice(bool const Combo);
	// the tools of the field of work in the toolbar under the menu
	void render_toolbar();
	// an edit mode of the node bank as the field of work, from the toolbar or its key (1-5)
	void choose_edit_mode(nodebank_panel::edit_mode const Mode);
	// fields of work of the editor, in the row above the toolbar: the models around, the tracks, the roads, the terrain
	enum class work_area
	{
		surroundings,
		tracks,
		roads,
		terrain,
		catenary, // the catenary tool of the tracks, as a field of work of its own
		models,   // the EU07M models of the scenery and of the vehicles
		power     // the power lines (energetyka), by their voltage: nN, SN, WN
	};
	work_area current_work_area() const;
	// colour of a work mode as 0xRRGGBB, for the accents of the light or the dark palette
	static int work_area_colour(work_area const Area, bool const Dark);
	void choose_work_area(work_area const Area);
	void render_workspaces();
	// the capsule of the light and the dark palettes: the plate of the work mode with the list of the modes, its tools, undo and redo
	void render_capsule();
	void render_mode_plate();
	void render_capsule_tools();
	void render_history_button(bool const Redo, float const Side);
	bool m_gizmo_enabled{true};                                 // master switch for the in-viewport gizmo
	bool m_track_gizmo_on{false};                                // the gizmo in the tracks: off until Q, W or E, so a track isn't moved by chance
	bool gizmo_shown() const;                                    // the switch of the field of work in use
	bool m_gizmo_using{false};                                   // tracks an ongoing drag, so a single undo snapshot is taken per drag
	bool m_gizmo_local{false};                                   // manipulate in the object's local space instead of world space
	gizmo_operation m_gizmo_op{gizmo_operation::translate};      // current transform mode (translate/rotate/scale)
	float m_gizmo_snap{1.0f};                                    // translation snap step (metres) applied while Ctrl is held

	TTrack *selected_track() const override;
	bool track_editing() const override;
	std::size_t history_revision() const override;
	glm::dvec3 camera_position() const override;
	track_hover const &hovered_track() const override;
	std::vector<TTrack *> const &track_set() const override;
	editor_track_tab current_track_tab() const override;
	void render_path_ui();
	// the cant at an end of a path [mm] from its roll [deg] and back, as the inspector shows and takes it: over 1500 mm between the
	// rail axes
	static float cant_of_roll(float const Roll);
	static float roll_of_cant(float const Cant);
	// the cant of the track changed goes on into the tracks joined at its ends, as with the gizmo and the joints tool: the joints would
	// step otherwise. The track, whose state before the change is Before, and its neighbours go into one undo step
	void track_cant_commit(TTrack &Track, editor_track::state const &Before);
	void draw_track_overlay() const;
	editor_track::point_ref track_handle_hit() const;
	void select_track(scene::basic_node *Node);
	void render_track_gizmo();
	void commit_track_drag(bool const Force);
	void cancel_track_tools();
	void push_track_snapshot(std::vector<std::pair<TTrack *, editor_track::state>> States, std::vector<TTrack *> Created = {}, std::vector<TTrack *> Removed = {}) override;
	void push_kilometrage_snapshot() override;
	void push_trackpoint_snapshot(TrackPointChanges Changes) override;
	// the points of the train protection put back as the step of the history had them; the step left with them as they were
	void restore_trackpoints(EditorSnapshot &Snapshot, bool const Undo);
	void set_current_node(scene::basic_node *Node) override;
	alignment::limits const &route_norms() const override;
	void clear_track_point() override;
	editor_nmt &terrain_model() override;
	double terrain_model_offset() const override;
	bool terrain_model_fitted() const override;
	// false, with the reason, when one of the paths can't be changed, its file not taking the changes back
	static bool tracks_editable(std::span<TTrack *const> const Tracks, std::string &Reason);
	void trim_history();
	// the serial of the step on top of the history, 0 with none
	std::uint64_t history_top() const;
	void restore_track_snapshot(EditorSnapshot const &Snapshot, std::vector<EditorSnapshot> &Opposite, bool const Undo);
	// changes of the kept alignments and switches go into the last step of the history, made just before them
	void records_to_history();
	// the paths a drag of the gizmo takes, to tell after it what became of the kept alignments and switches
	struct record_watch
	{
		bool active{false};
		std::vector<TTrack *> moving;
		std::vector<std::pair<glm::dvec3, glm::dvec3>> before; // ends of the first path of each moving track
		std::map<int, std::vector<TTrack *>> on; // the kept alignments and the moving paths on them
		std::set<int> whole; // the kept alignments all of whose paths move
	};
	record_watch m_record_watch;
	void records_watch_begin();
	void records_watch_end();
	editor_track::point_ref m_track_point;
	std::vector<TTrack *> m_track_drag;
	std::vector<std::pair<TTrack *, editor_track::point_ref>> m_track_drag_points;
	std::vector<editor_track::joint> m_track_joints; // of the neighbours, following the whole track dragged
	editor_track::snap_target m_track_snap;
	glm::dvec3 m_track_pivot{0.0};
	glm::mat4 m_track_gizmo{1.0f};
	bool m_track_gizmo_using{false};
	struct track_gizmo_drag
	{
		gizmo_operation operation{gizmo_operation::translate};
		bool control{false};
		double angle{0.0};
		int path{-1};
		bool atend{true};
		std::size_t pieces{1};
		std::vector<segment_data> paths;
		editor_track::point_ref point;
		glm::dvec3 origin{0.0};
		glm::dvec3 axis{0.0};
		double grabbed{0.0};
		double length{0.0};
		double stretch{0.0};
		std::vector<std::pair<TTrack *, editor_track::point_ref>> partners;
		glm::dvec3 fixed{0.0};
		std::vector<std::pair<TTrack *, std::vector<int>>> held;
		std::vector<TTrack *> extra;
		int ring{-1};
		glm::dmat3 basis{1.0};
		glm::dvec3 pivot{0.0};
		double grade{0.0};
		double roll{0.0};
		double roll0{0.0};
		double pivot_chainage{0.0};
		std::vector<double> chainages;
		std::vector<double> lengths;
		struct switch_joint
		{
			TTrack *track{nullptr};
			editor_track::point_ref own;
			editor_track::point_ref theirs;
			glm::dvec3 point{0.0};
			glm::dvec3 tangent{0.0};
			double roll{0.0};
			bool moved{false};
			std::vector<std::pair<TTrack *, std::vector<segment_data>>> cluster;
			std::vector<std::pair<TTrack *, std::vector<editor_track::joint>>> joints;
		};
		std::vector<switch_joint> switches;
	};
	track_gizmo_drag m_track_gizmo_drag;
	gizmo_operation track_gizmo_operation(TTrack const &Track, bool const Pointmode) const;
	glm::mat4 track_gizmo_frame(TTrack const &Track, bool const Pointmode, gizmo_operation const Operation) const;
	void track_gizmo_hold();
	void track_gizmo_settle();
	void track_gizmo_stretch(TTrack &Track, double const Length);
	void track_gizmo_control(TTrack &Track, glm::dvec3 Control);
	void track_gizmo_point(TTrack &Track, glm::dvec3 const &Position) const;
	void track_gizmo_switches(TTrack const &Track);
	void track_gizmo_conform(TTrack &Track) const;
	bool track_gizmo_clustered(TTrack const *Track) const;
	void track_gizmo_spill(TTrack &Track, std::size_t const Pieces);
	void track_gizmo_carry(track_gizmo_drag::switch_joint const &Link, glm::dvec3 const &Point, glm::dvec3 const &From, glm::dvec3 const &To, double const Grade) const;
	void track_gizmo_roll_switch(track_gizmo_drag::switch_joint const &Link, double const Roll) const;
	void track_gizmo_take_joints(TTrack const &Track);
	void track_gizmo_take_points(TTrack const &Track);
	void track_gizmo_take_partners(TTrack &Track);
	void track_gizmo_take_switch_joints(TTrack const &Track, bool const Controlmode);
	track_gizmo_drag::switch_joint track_gizmo_link(TTrack const &Track, editor_track::point_ref const &Own, std::pair<TTrack *, editor_track::point_ref> const &Connection, std::function<bool(TTrack const *)> const &Movable);
	void track_gizmo_take_switches(TTrack const &Track);
	// the other switch of a double switch and the track between them go with the moved or turned switch as a whole
	void track_gizmo_take_double(TTrack const &Track);
	void track_gizmo_measure_rotation(TTrack &Track, bool const Pointmode);
	void track_gizmo_measure(TTrack &Track, bool const Pointmode, gizmo_operation const Operation);
	void track_gizmo_begin(TTrack &Track, bool const Pointmode, gizmo_operation const Operation);
	void track_gizmo_turn_direction(TTrack &Track, double const Angle);
	void track_gizmo_turn_grade(TTrack &Track, double const Angle);
	void track_gizmo_turn_cant(TTrack &Track, double const Angle);
	void track_gizmo_turn(TTrack &Track, int const Axis, double const Angle);
	void track_gizmo_rotated(TTrack &Track);
	void track_gizmo_scaled(TTrack &Track);
	void track_gizmo_moved_point(TTrack &Track, glm::dvec3 const &Position);
	void track_gizmo_length(TTrack &Track, double Length);
	void track_gizmo_end(TTrack &Track);
	bool m_track_dirty{false};
	bool m_track_drag_on_the_way{false}; // committed, but not as the end of the drag
	std::chrono::steady_clock::time_point m_track_last_commit;
	editor_track::state m_track_field_before;
	// the event to add to the path, typed
	TTrack const *m_track_events_for{nullptr};
	std::array<char, 128> m_track_event{};
	int m_track_event_list{0};
	std::string m_track_events_missing;
	void render_path_events(TTrack &Track);
	std::string m_track_mode_notice;
	struct route_design
	{
		TTrack *from{nullptr};
		TTrack *to{nullptr};
		editor_track::chain chain;
		std::string error;
		std::string status;
		alignment::design design;
		alignment::result result;
		int vertex{-1};
		int grip{-1};
		bool single{true}; // one curve between its straights, instead of the whole line
		bool relaying{false}; // the crossovers of the line were taken out, they go back once it's laid
		// crossovers taken out with a line which didn't fit it laid again, tried again as the other lines are laid
		struct crossover_out
		{
			int shape{-1};
			glm::dvec3 press{0.0};
			glm::dvec3 release{0.0};
			std::string name;
			std::vector<std::string> names; // of the switches at the press and at the release
		};
		std::vector<crossover_out> crossovers_out;
		double origin{0.0}; // km of the start, m
		int designed{0}; // vertices whose parameters came from the alignment kept in the scenery
		int departed{-1}; // alignment kept in the scenery near the fragment, which its paths no longer follow
		double departure{0.0};
		// the band of the curvature in the panel: the element under the mouse, the point of it, and what's dragged in it
		struct curvature_band
		{
			int hot{-1};
			double at{-1.0};
			int vertex{-1};
			int part{0}; // 1 the radius, 2 the transition in, 3 the transition out, 4 the transition between two arcs of a compound curve
			int arc{0}; // the arc of a compound curve the radius is of, 0 the first; of a transition between arcs the one after it
			double value{0.0};
			ImVec2 press{0.0f, 0.0f};
			float metres{1.0f}; // pixels of a metre and of a unit of the curvature, kept as the drag goes
			float curvature{1.0f};
		};
		curvature_band band;
		// the part of a curve whose field the mouse is over in the panel, or which is being edited there, shown in the view
		struct curve_focus
		{
			enum class part
			{
				whole,
				entry,
				exit,
				bend, // the arc of the radius `arc`, the first one 0
				between // the transition leading into the arc of the radius `arc`
			};
			int vertex{-1};
			part what{part::whole};
			int arc{0};
			bool held{false}; // by a field being edited, the mouse over the others doesn't move it
		};
		curve_focus focus;
		// the points clicked when the fragment was laid, kept with its design: the curves keep to them as their transitions and cants
		// change, while hold is on
		std::vector<glm::dvec3> clicks;
		// with no points clicked kept, points along the paths of the fragment as they were when it was selected: the curves keep to the
		// old track the same way, so new transitions and cants bring a curve the least away from where it was
		std::vector<glm::dvec3> old_line;
		bool hold{true};
		struct click_state
		{
			double offset{0.0}; // from the line, m
			int vertex{-1}; // whose curve it's a point of
			bool corner{false}; // a bend of straights clicked, the vertex itself rather than a point of its curve
		};
		std::vector<click_state> click_states; // as the line was at the revision measured
		int revision{0}; // of the result, counted as it's computed
		int measured{-1};
		// points clicked along the middle of the track seen on the orthophoto, the radii of the curves and their shares fitted to them after each click
		struct trace_state
		{
			bool active{false};
			int radii{0}; // 0: as many as the points need, up to three
			std::vector<glm::dvec3> points;
			alignment::design before; // taken back by Esc
			double rms{0.0};
			double worst{0.0};
		};
		trace_state trace;
	};
	void render_route_ui();
	// lets go of the line under the route tool, a track of it deleted; the norms set for laying stay
	void route_drop();
	bool render_route_band();
	bool render_route_parameters();
	bool render_route_vertices();
	bool render_route_vertex(int const Index);
	void render_route_result();
	void render_route_trace();
	// the camera over the stretch of the line between the chainages, a curve seen whole
	void route_show_curve(double const From, double const To);
	// the points the curves keep to: the ones clicked when the line was laid, else the old track
	std::vector<glm::dvec3> const &route_kept_points() const;
	// the departures of the points clicked from the line and the curves they belong to, measured again when the line changed
	void route_measure_clicks();
	// the points clicked along the curve of the vertex, in the plan, the bends of straights left out
	std::vector<glm::dvec2> route_clicks_of(int const Vertex) const;
	// the radii of the curve of the vertex fitted again to the points clicked along it, its transitions and cants as they are
	bool route_hold_clicks(int const Vertex);
	// the elements of the part of the curve in focus in the panel, in their order along the line
	std::vector<std::size_t> route_focused() const;
	void route_trace_start();
	void route_trace_fit();
	void route_trace_end(bool const Keep);
	int route_trace_hit() const;
	glm::dvec3 route_trace_cursor() const;
	void route_reset();
	void route_bind_ends();
	bool route_from_curve(TTrack &Track);
	bool route_from_line(TTrack &Track);
	// the first curve of the design and the last one going on from the curves of the tracks adjoining, where they turn their way: a
	// curve cut by a switch bent into it, say. Lays the design
	void route_curved_ends();
	alignment::vertex route_vertex_of(editor_track::curve const &Curve) const;
	bool route_load(TTrack &Track);
	void route_read_stored(TTrack &Track);
	void route_take_stored(int const Index);
	void record_switch(TTrack const &Track, editor_track::switch_template const &Shape) const;
	void record_double(TTrack const &First, TTrack const &Second, editor_track::switch_template const &Shape) const;
	// the two switches of a double switch and the plain track between them, found from any of the three
	struct double_switch
	{
		TTrack *first{nullptr};
		TTrack *link{nullptr};
		TTrack *second{nullptr};
	};
	std::optional<double_switch> double_of(TTrack const &Track) const;
	// a slip of the scenery the track is a part of: its switches, all its tracks, the switches among them, and its ends where it joins
	// the tracks around, A and B of its first track through, C and D of the other one, with the way into the slip at each
	struct slip_set
	{
		switch_store::record record;
		std::vector<TTrack *> switches;
		std::vector<TTrack *> parts;
		std::array<glm::dvec3, 4> ends{};
		std::array<glm::dvec2, 4> into{};
	};
	std::optional<slip_set> slip_of(TTrack const &Track) const;
	// the two tracks of the slip through it from end to end, as they cross where it's taken out
	static std::array<segment_data, 2> slip_throughs(slip_set const &Slip);
	// the slip taken out with its record, nothing of it put in the history yet; with Throughs its two tracks laid crossing in its
	// place, given back
	std::vector<TTrack *> slip_taken_out(slip_set const &Slip, bool const Throughs) const;
	// the record of the crossing of two plain tracks the track is one of
	std::optional<switch_store::record> crossing_record(TTrack const &Track) const;
	// the paths of the set in the order editor_track::place_switch gives them
	static std::vector<segment_data> double_paths(double_switch const &Set);
	// the switch of the template, or the two switches of a double one with the plain track between them, committed and recorded
	std::vector<TTrack *> create_switch_set(editor_track::switch_template const &Shape, std::vector<segment_data> const &Paths, TTrack const &Style, std::string const &Name);
	// with no Style, as the lay tool lays its tracks
	std::vector<TTrack *> create_switch_set(editor_track::switch_template const &Shape, std::vector<segment_data> const &Paths, TTrack const *Style, std::string const &Name);
	void record_slip(std::span<TTrack *const> const Parts, std::string_view const Kind, std::string_view const Type, double const Radius, double const Angle, std::string_view const Base, double const Middle = 0.0) const;
	void render_switch_record(TTrack const &Track) const;
	void route_store();
	bool digitize_drawn(std::vector<TTrack *> const &Created, bool const Alone = true) override;
	bool model_parallel(TTrack &Source, double const Spacing, int const Side, std::string &Status, std::string &Error) override;
	bool digitize_chain(editor_track::chain const &Chain, std::string *Reason = nullptr, TTrack **Culprit = nullptr) const;
	int digitize_parts(editor_track::chain const &Chain, std::string *Reason, int &Skipped);
	// the lines kept, the paths left out
	void digitize_all(int *Kept = nullptr, int *Failed = nullptr);
	// what the digitization of the scenery did, or would do
	struct digitize_report
	{
		int lines{0};
		int lines_failed{0};
		int switches{0};
		int known{0}; // kept in the scenery already
		int designed{0}; // of a template of the catalogue
		int measured{0};
		int slips{0};
		int unnamed{0}; // no record finds them
		int odd{0};
		int recorded{0};
		int crossovers{0};
		int crossovers_known{0};
		int crossovers_recorded{0};
		int crossovers_odd{0};
		int found{0};
		int bound{0};
		std::map<std::string, int, std::less<>> types; // of the catalogue
		std::map<std::string, int, std::less<>> shapes; // measured
		std::vector<std::string> notes;
	};
	// the switches without a type kept get the one of the catalogue they are of, or the size measured from their shape
	void digitize_switches(digitize_report &Report, bool const Write) const;
	// two switches facing each other from two tracks, their diverging tracks joined by a plain one, are kept as a crossover
	void digitize_crossovers(digitize_report &Report, bool const Write) const;
	// the lines, the switches, the crossovers and the objects along the tracks at one go; without Write only counts them
	std::string digitize_scenery(bool const Write);
	void render_route_stored();
	void route_update()
	{
		m_route.design.norms.checked = true;
		m_route.result = alignment::compute(m_route.design);
		++m_route.revision;
	}
	void route_apply();
	void route_lay();
	bool route_relay_through_switches(editor_track::chain const &Chain, std::vector<std::pair<TTrack *, editor_track::state>> &States, std::vector<TTrack *> &Created, TTrack *&Last);
	void route_recommend(alignment::vertex &Vertex) const;
	void draw_route_overlay() const;
	void render_route_gizmo();
	glm::dvec3 route_vertex_position(int const Vertex) const;
	bool route_active() const;
	route_design m_route;
	// route and geometry helpers (route, joints, gradeline, connection, speed, parallel)
	struct route_band_view;
	struct route_again; // a crossover of the line, to be laid again on it
	struct route_relay;
	bool route_ends_on_crossover(TTrack const &track, glm::dvec3 const &end);
	std::vector<route_again> route_crossovers(std::span<TTrack *const> const switches);
	void route_take_out_crossovers(std::span<TTrack *const> const switches);
	void route_refresh_chain();
	std::pair<std::string, std::string> route_put_crossovers_back(std::vector<route_again> const &crossovers);
	bool route_lay_crossovers(editor_track::chain const &chain);
	void route_cut_failed(editor_track::chain const &before, editor_track::chain const &chain, route_relay const &step, bool const found, double const startoff, double const endoff, std::string const &error);
	bool route_cut_straights(editor_track::chain &chain, route_relay &step);
	bool route_relay_paths(editor_track::chain const &chain, route_relay &step, std::vector<TTrack *> &relaid);
	void route_take_ends(route_relay const &step);
	void route_tell_laid(route_relay const &step, std::size_t const count, std::size_t const added, std::size_t const cleared);
	void route_retry_crossovers();
	struct route_pen;
	struct route_vertex_fields;
	bool digitize_vertices(editor_track::chain const &Chain, alignment::design &design, std::string *Reason, TTrack **Culprit) const;
	bool digitize_fit(editor_track::chain const &Chain, alignment::design &design, alignment::result &result, double &fit, std::string *Reason, TTrack **Culprit) const;
	bool route_goes_on(bool const Atend) const;
	void route_take_focused(alignment::element const &element, std::vector<double> const &radii, std::vector<std::size_t> const &own, std::size_t const i, std::vector<std::size_t> &found) const;
	void route_tell_stored(bool const digitized, bool const loose, int const parts, int const skipped, std::size_t const count, std::string const &failure);
	struct grade_line_carrier;
	int grade_line_of(TTrack const &Of) const;
	std::size_t grade_line_put_off(std::span<TTrack *const> const run, std::unordered_set<TTrack const *> const &route, int const number);
	int grade_line_make(std::unordered_set<TTrack const *> const &route);
	std::size_t grade_line_put_on(std::span<TTrack *const> const run, std::unordered_set<TTrack const *> const &route, int const number);
	void grade_line_add_surfaces(std::unordered_set<TTrack const *> const &route);
	void mark_connection(connection::kind const Kind);
	bool beside_curve(scene::basic_section const &section, glm::dvec3 const &mouse) const;
	void recognise_curved_connection();
	void recognise_crossover(TTrack *track, connection::line const &line, connection::line const &otherline, double const forward, double const press, double &nearest);
	void recognise_crossovers(connection::line const &line, connection::line const &otherline);
	struct connection_laying;
	struct connection_fan;
	void plan_connection_fan(connection::request &Request, connection::line const &target, glm::dvec2 const &travel, glm::dvec2 const &offset, std::vector<TTrack const *> const &exclude) const;
	void track_gizmo_fix_end(bool const own, editor_track::point_ref const &end, TTrack const *other, editor_track::point_ref const &theirs);

	struct straights_state
	{
		editor_track::straight_tolerance tolerance;
		double minimum_length{50.0};
		std::vector<editor_track::straight> found;
		int listed{-1};
		TTrack *current_for{nullptr};
		editor_track::straight current;
		std::vector<editor_track::straight> neighbours;
		std::vector<double> spacings{3.5, 4.0, 4.5, 4.75, 5.0, 5.5, 6.0};
		std::array<char, 32> filter{};
		int handle{-1};
		bool dragging{false};
		editor_track::straight drag_line;
		std::vector<editor_track::straight> set;
		std::vector<editor_track::straight> drag_lines;
		bool fitting{false};
		editor_track::curve fit_before;
		editor_track::curve fit_after;
		bool fit_has_before{false};
		bool fit_has_after{false};
		std::vector<std::pair<TTrack *, editor_track::state>> drag_states;
		std::size_t drag_step{0};
		glm::dvec3 preview_start{0.0};
		glm::dvec3 preview_end{0.0};
		glm::dvec3 edit_start{0.0};
		glm::dvec3 edit_end{0.0};
		double edit_length{0.0};
		double edit_azimuth{0.0};
		double distance{4.0};
		double curve_radius{0.0};
		bool auto_transitions{true};
		double transition{0.0};
		int tool{0};
		int tool_before{0};
		bool tool_mouse{false};
		std::vector<glm::dvec3> detour;
		editor_track::straight detour_line;
		glm::dvec3 detour_mouse{0.0};
		bool tool_placed{false};
		double tool_at{0.0};
		glm::dvec3 tool_point{0.0};
		glm::dvec3 tool_handle{0.0};
		editor_track::straight tool_line;
		std::string status;
	};
	void render_straights_ui();
	void draw_straights_overlay() const;
	editor_track::straight const &current_straight();
	bool straights_active();
	void render_straight_gizmo();
	void straight_apply(editor_track::straight const &Line, glm::dvec3 const &Start, glm::dvec3 const &End);
	void straights_apply(std::vector<editor_track::straight> const &Lines, std::vector<std::pair<glm::dvec3, glm::dvec3>> const &Ends);
	bool in_straight_set(editor_track::straight const &Line) const;
	bool place_straight_tool();
	void apply_straight_tool();
	double straight_tool_radius(editor_track::straight const &Line) const;
	void straight_reshape(editor_track::straight const &Line, double const From, double const To, function_ref<glm::dvec3(glm::dvec3 const &)> const Tail, double const Radius);
	void straight_refresh() override;
	bool start_curve_fit(editor_track::straight const &Line, int const Handle);
	void update_curve_fit(glm::dvec3 const &Start, glm::dvec3 const &End);
	void add_detour_point();
	void apply_detour();
	std::vector<glm::dvec3> detour_outline() const;
	void find_neighbour_straights();
	// listed spacing of a neighbouring straight the line can snap to, if it is close enough
	struct parallel_offer
	{
		bool nearby{false};
		bool snaps{false};
		double spacing{0.0};
		double distance{0.0};
		double angle{0.0}; // deg between the two straights
		double correction{0.0}; // m along the line normal to reach the spacing
		editor_track::straight const *neighbour{nullptr};
	};
	parallel_offer straight_parallel_offer(editor_track::straight const &Line, glm::dvec3 const &Offset) const;
	glm::dvec3 snap_straight_offset(editor_track::straight const &Line, glm::dvec3 const &Offset) const;
	glm::dvec3 snap_straight_direction(glm::dvec3 const &Pivot, glm::dvec3 const &Moved) const;
	straights_state m_straights;

	struct curve_sample
	{
		double station{0.0};
		glm::dvec3 position{0.0};
		glm::dvec2 tangent{0.0, 1.0};
		float roll{0.f};
		float radius{0.f};
	};
	// the line leaving an end of a switch off its main straight, taken before the switch moves: its paths up to the end of
	// the straight past the curve next to the switch. When the switch moves only the paths up to a joint on that straight
	// are laid again, so the curve keeps to the end of the switch and the rest of the network stays where it is
	struct switch_branch
	{
		std::size_t joint{0};
		editor_track::chain chain;
		std::size_t straight{0}; // the first path of the straight past the curve
		alignment::design design; // as the paths lie
		alignment::result result;
		// made for the new end of the switch
		editor_track::chain part; // the paths laid again
		std::vector<segment_data> pieces;
		alignment::design laid; // of the whole chain
		double factor{1.0}; // of the radius and the transitions of the curve
	};
	struct switch_tool
	{
		std::vector<std::string> keep_names; // the names the switches laid next take, before the ones of the tool
		std::string keep_slip; // the name the slip or the crossing laid next takes, of the one it's laid in place of
		bool curved{false};
		// a switch placed where there's no track: started on the ground, or at the free end it goes on from in its direction; the direction
		// of its main track taken from the drag once it's long enough, then the drag sideways gives the side of the diverging one
		bool free{false};
		editor_track::snap_target free_end;
		std::optional<glm::dvec2> free_heading;
		// from a free end, dragged on past its end: bent, its diverging track turning the other way than the main one, the same way with
		// Tab (one-sided)
		bool one_sided{false};
		std::vector<curve_sample> frame;
		std::vector<TTrack *> frame_tracks;
		std::vector<editor_track::switch_template> templates;
		bool collected{false};
		int armed{-1};
		int last{0}; // template armed the last time
		bool placing{false};
		// where it was pressed on the screen: let go no farther from there, the press places nothing, a click doesn't lay a switch by chance
		glm::vec2 pressed_at{0.f};
		double along{0.0};
		double pressed{0.0}; // along a curve: where the press was, the start of the switch drawn from it to the ends of the cant ramps
		glm::dvec3 point{0.0};
		glm::dvec3 mouse{0.0};
		editor_track::straight line;
		std::string status;
		std::string refusal; // the last of the statuses which told a switch refused, told in red while it's the status
		std::array<char, 64> name{};
		struct drive_family
		{
			std::string name;
			std::array<std::string, 4> files;
			std::array<double, 4> heights{};
			bool preferred{false};
		};
		std::vector<drive_family> drives;
		int drives_revision{-1}; // of the include bank the drives were read from
		int drive{-1};
		int drive_side{0};
		struct slide_state
		{
			bool active{false};
			TTrack *track{nullptr};
			glm::vec2 pressed{0.f};
			double grip{0.0};
			double low{0.0};
			double high{0.0};
			double distance{0.0};
			double length{0.0};
			std::vector<double> joints;
			// the lines leaving the switch off its straight: the joint they leave at, the path of the switch in the shown ones
			struct branch_line
			{
				editor_track::joint joint;
				std::size_t path{0};
				switch_branch branch;
			};
			std::vector<branch_line> branches;
			// a switch bent into a curve slides along it: the curve its main track and the tracks next to it make, where the switch
			// starts on it; low and high the distances it may go back and on
			std::vector<curve_sample> frame;
			double station{0.0};
		};
		slide_state slide;
		double slide_typed{0.0};
		int connection{-1};
		int connection_kind{0}; // the kind of connection chosen last, taken again when the connections are chosen
		std::string rail_pick{"60E1"}; // the rail whose templates are listed first where the track doesn't tell its rail
		int connection_second{-1};
		double connection_radius{0.0};
		double connection_gap{6.0};
		bool connection_together{false};
		std::array<char, 64> connection_spacings{"4.75;4.75;5.0"};
		double connection_stub{25.0};
		// the connection a switch dragged makes, as where it's let go tells it, in connection then: let go on the other track a
		// crossover, across the tracks between them a ladder; by a crossover there already turned the other way a double crossover
		// with it, over it a scissors one
		bool recognised{false};
		TTrack *partner{nullptr}; // a switch of the crossover there already
	};
	switch_tool m_switch;
	// what the switch tool places: a switch into a straight or a curve, a slip switch or a crossing at a crossing of two
	// straights, or a connection of tracks laid whole
	enum class switch_kind
	{
		single,
		slip,
		crossing,
		connection
	};
	switch_kind current_switch_kind() const;
	void choose_switch_kind(switch_kind const Kind);
	bool switch_kind_offered(switch_kind const Kind) const;
	bool plan_connection(connection::request &Request, connection::result &Result) const;
	// what the drag of the switch being placed makes, from where the cursor is: sets connection and partner of the tool
	void recognise_connection();
	// the double or the scissors crossover of the partner and the crossover dragged, on the lines of their tracks
	bool plan_partner_connection(connection::request &Request, connection::result &Result) const;
	void insert_partner_connection();
	// the switches and the inserts of the connection planned laid, one step of the history. false if they don't fit
	bool lay_planned_connection(connection::request const &Request, connection::result const &Plan, TTrack *Style);
	void insert_connection();
	void render_connection_options();
	// the name of a kind of connection of tracks, translated
	static char const *connection_name(int const Kind);
	// the name of a switch template for the lists: where it comes from and its name without the lengths
	static std::string switch_template_label(editor_track::switch_template const &Template);
	// the name of a switch template for the user: translated, with the speed on its diverging track
	static std::string template_name(editor_track::switch_template const &Template);
	// the template of the catalogue a record of the switches was laid of, -1 if none: Lengths compares a and b too, which the
	// record of a connection keeps for its spacing; Movable: the nose of the frog, either when not given
	int matching_template(switch_store::record const &Record, bool const Lengths, std::optional<bool> const Movable = std::nullopt) const;
	// the template the switch was laid of, -1 if none: a switch of the scenery of its own shape, say
	int switch_template_index(TTrack const &Switch) const;
	// the usual switch of the rail for the speed on its diverging track, as the assumptions of the project ask for one: the closest speed,
	// the skos usual for it; -1 for none
	int usual_switch(std::string const &Rail, double const Speed) const;
	// why the switch can't take another template here, empty when it can
	std::string template_change_blocked(TTrack const &Switch) const;
	// the template of the catalogue a slip or a crossing was laid of, of the rail before the others; -1 if none
	int slip_template_index(switch_store::record const &Record, std::string_view const Rail) const;
	// the switch of the template of the index in place: its start and its side kept, the tracks it joins following; a switch of a
	// crossover takes the crossover with it, laid again, a slip or a crossing is laid again where its tracks cross. One step of the
	// history; the status says how it went
	bool change_switch_template(TTrack &Switch, int const Index);
	bool change_slip_template(TTrack const &Part, int const Index);
	// the switch, or the double switch it's a part of, given the shape in place, straight or bent into the curve it lies in; Flip:
	// the diverging track to the other side. Notes: for the user
	bool apply_switch_template(TTrack &Switch, editor_track::switch_template const &Shape, bool const Flip, std::string &Notes);
	// the template to choose: the speeds on the diverging track as chips, the templates of the rail by their skos, all the others
	// folded under. Fits: those of the kind wanted; Rail: of the track, empty when it doesn't tell; Popup: inside a combo, with no
	// windows of its own. Gives the index picked, -1 while none is
	// in the panel (not Popup) the template chosen is a line, Unlisted where it's of none of them, which opens the list
	int render_template_picker(char const *Id, std::function<bool(editor_track::switch_template const &)> const &Fits, std::string const &Rail, int const Chosen, bool const Popup);
	// the template of the selected switch, slip or crossing, changed with a pick: in a combo for the inspector, else in full; nothing
	// for another track
	void render_switch_template(TTrack &Track, bool const Combo);
	std::string connection_readout(connection::result const &Plan) const;
	editor_track::straight straight_near(glm::dvec3 const &Point, std::vector<TTrack const *> const &Exclude, double const Reach) const;
	editor_track::straight straight_through(glm::dvec3 const &Point, glm::dvec2 const &Direction) const;
	void record_connection(connection::kind const Kind, std::vector<TTrack *> const &Switches, connection::result const &Plan, editor_track::switch_template const &Shape) const;
	bool switch_room(TTrack &Track, double &Low, double &High, std::string &Reason) const;
	bool switch_vacate(TTrack const &Track, glm::dvec3 const &From, glm::dvec3 const &To, double const Shift, editor_track::straight const &Line, editor_track::edit &Edit, std::string &Status);
	bool move_switch_paths(TTrack &Track, std::vector<segment_data> const &Paths, std::string &Status);
	std::optional<switch_branch> take_switch_branch(TTrack const &Track, editor_track::joint const &Joint, std::size_t const Index) const;
	// for the path of the switch the line leaves, as it'll lie
	bool plan_switch_branch(segment_data const &Path, editor_track::joint const &Joint, switch_branch &Branch) const;
	void lay_switch_branch(switch_branch const &Branch, editor_track::edit &Edit) const;
	// of the joints off the main straight of the switch, the neighbours in Skip left out
	std::vector<switch_branch> switch_branches(TTrack const &Track, std::vector<editor_track::joint> const &Joints, std::vector<TTrack const *> const &Skip = {}) const;
	// for the paths the switch has now; the joints of the branches which can be laid are handled, the others are left out. Gives the notes for the user
	std::string plan_switch_branches(TTrack const &Track, std::vector<editor_track::joint> const &Joints, std::vector<switch_branch> &Branches, std::vector<bool> &Handled) const;
	// room on the straight of the whole double switch along the axis of its first switch, and the length of the set
	bool double_room(double_switch const &Set, double &Low, double &High, double &Length, std::string &Reason) const;
	bool move_double_paths(double_switch const &Set, std::vector<segment_data> const &Paths, std::string &Status);
	bool slide_switch(TTrack &Track, double const Distance);
	bool switch_slides(TTrack const &Track) const;
	// a slip slid along its first track: the slip and the tracks its crossing track goes on into with their ends free move whole, the
	// straights of its first track before it and past it give and take the length. Low and High: how far back and on it may go
	struct slip_slide
	{
		glm::dvec3 shift{0.0}; // along its first track, a metre of it
		std::vector<TTrack *> movers;
		// where it joins the tracks of its first track before it and past it: at its ends A and B, or at the joints of its template
		// with the straights out to them going along; those tracks, the end of each there
		std::array<glm::dvec3, 2> joints{};
		std::array<std::pair<TTrack *, editor_track::point_ref>, 2> ends{};
		double low{0.0};
		double high{0.0};
	};
	bool slip_room(slip_set const &Slip, slip_slide &Slide, std::string &Reason) const;
	bool slide_slip(slip_set const &Slip, double const Distance);
	// a switch bent into a curve, its main track going on into a plain track at each end: the curve the three make, the two tracks,
	// where the switch starts on it; false for any other
	bool bent_switch_frame(TTrack const &Track, std::vector<curve_sample> &Frame, std::array<TTrack *, 2> &Sides, double &Station) const;
	// the paths of the switch moved along the curve by the distance, shaped as the curve is there
	std::vector<segment_data> bent_switch_paths(TTrack const &Track, std::vector<curve_sample> const &Frame, double const Station, double const Distance) const;
	bool slide_bent_switch(TTrack &Track, double const Distance);
	// the switch bent into a curve given the paths, along the curve of the bent_switch_frame: the tracks next to it laid along it up to
	// its new ends, one taken up whole going, the curve past the diverging track following. Notes: for the user
	bool lay_bent_switch(TTrack &Track, std::vector<curve_sample> const &Frame, std::array<TTrack *, 2> const &Sides, std::vector<segment_data> const &Paths, std::string &Notes);
	void switch_slide_start(TTrack &Track);
	void switch_slide_update();
	void switch_slide_finish();
	void draw_switch_slide() const;
	// reads the drives from the include bank once it changes; Wait: for the templates being looked for. true if it read them
	bool scan_switch_drives(bool Wait = true);
	std::string switch_name_for_new() const;
	bool place_switch_drive(TTrack const &Switch);
	bool flip_switch_drive(TTrack const &Switch);
	void advance_switch_name();
	void join_last_steps();
	bool render_switch_drive_choice();
	struct turntable_template
	{
		std::string file;
		std::string name;
		double length{0.0};
		int angles{0};
		int positions{0};
		int track{0};
		int yaw{0};
		std::vector<double> fixed;
	};
	struct turntable_fit
	{
		editor_track::snap_target end;
		double heading{0.0};
		double radius{0.0};
		double length{0.0};
		std::vector<segment_data> pieces;
		std::string issue;
		bool chosen{true};
		TTrack *replaces{nullptr};
	};
	struct turntable_tool
	{
		std::vector<turntable_template> templates;
		int revision{-1}; // of the include bank the templates were read from
		int chosen{-1};
		std::array<char, 64> name{};
		bool placing{false};
		glm::dvec3 centre{0.0};
		double yaw{0.0};
		glm::vec2 pressed{0.f};
		editor_track::snap_target snap;
		TTrack *table{nullptr};
		scene::instance_handle include{0};
		int kind{-1};
		double length{0.0};
		double table_yaw{0.0};
		std::vector<double> exits;
		float reach{80.f};
		float radius{150.f};
		float stub{25.f};
		float step{0.f};
		std::vector<turntable_fit> fits;
		int hovered{-1};
		double heading{0.0};
		double exit_length{0.0};
		std::string status;
		std::string error;
	};
	turntable_tool m_turntable;
	bool scan_turntables(bool Wait = true);
	std::string turntable_name_for_new() const;
	bool turntable_read(TTrack *Table);
	std::vector<scene::instance_handle> turntable_includes(TTrack const &Table);
	glm::dvec3 turntable_centre() const;
	std::vector<double> turntable_lines() const;
	double turntable_snap(double const Heading) const;
	void turntable_finish_placement();
	void turntable_place(glm::dvec3 const &Centre, double const Yaw);
	bool turntable_fit_end(editor_track::snap_target const &End, turntable_fit &Fit) const;
	void turntable_find_fits();
	void turntable_build(std::vector<turntable_fit const *> const &Fits);
	bool turntable_exit_at(glm::dvec3 const &Ground, double &Heading, double &Length) const;
	void turntable_store_exits();
	void render_turntable_ui();
	void draw_turntable_overlay() const;
	struct extend_tool
	{
		bool active{false};
		TTrack *track{nullptr};
		glm::dvec3 point{0.0};
		glm::dvec2 direction{0.0, 1.0};
		double grade{0.0};
		glm::dvec3 mouse{0.0};
		int path{0};
		bool atend{true};
		editor_track::snap_target origin;
		editor_track::snap_target snap;
		glm::vec2 pressed{0.f};
		std::vector<TTrack *> line;
	};
	extend_tool m_extend;
	// what a point clicked while laying is: a bend of the straights, eased with a large curve, or a point along the middle of the track
	// seen on the photo, the straights and the curves recognised from them (traced, "Po zdjęciu"); a curve traced between straights
	// clicked as bends (curve) is the shape of before, the self-test's alone
	enum class lay_mode
	{
		straights,
		curve,
		traced
	};
	// a curve traced on the photo as it's laid, how far the points clicked along it are from it
	struct lay_trace
	{
		std::vector<glm::dvec3> points;
		std::vector<double> offsets;
		double rms{0.0};
		double worst{0.0};
		std::size_t curves{0};
	};
	// the line the points clicked make: its design, the bends among its vertices, the curves traced
	struct lay_line_plan
	{
		alignment::design design;
		alignment::result shape;
		std::vector<char> corners;
		std::vector<lay_trace> traces;
		// the line traced on the photo: its straights and curves as recognised, the speeds of the curves slowed down, the points which
		// don't fit; refused where a curve is below the least radius of the kind of the track
		std::optional<trace::result> traced;
		// the straights of a fixed direction the next bend slides along: from a free end, out of a curve traced
		std::vector<std::pair<glm::dvec3, glm::dvec3>> guides;
		// where the grade breaks from point to point: the bends kept as such, at the heights clicked; a curve traced, or bends made
		// one curve, goes at one grade from end to end
		std::vector<glm::dvec3> knots;
	};
	// stations traced on the photo (Etap 5): the line traced from a click on a track starts with a turnout of the catalogue into that track,
	// fitted to the points clicked along its diverging track; one ending with a click on a track ends with one into it; from a click on a
	// track to one on a track running alongside it, with nothing but the turnouts between, a crossover of the solver of the connections. A run
	// of the points keeping one spacing from a track beside it is laid exactly alongside it, the spacing rounded to the usual ones
	struct traced_turnout
	{
		TTrack *track{nullptr}; // clicked on
		editor_track::straight line; // the straight of the main track it goes into
		int shape{-1}; // of the switch templates of the switch tool
		trace_station::turnout_fit fit; // along the line: its start, the way it runs from there and its side
		bool at_end{false}; // the one the line ends with: fitted to the points from the last one back
		double moved{0.0}; // m along the line, to keep the straight the norms ask from the turnout next to it
		double least{0.0}; // m, that straight
		double speed{0.0}; // km/h on its diverging track
		std::vector<segment_data> paths; // as it'd be laid
		trace::hold hold; // the end of its diverging track as the line runs: held where it starts, reached where it ends
		glm::dvec3 end{0.0}; // the end of its diverging track, at its height
		glm::dvec3 start{0.0}; // the tips of its blades on the main track
		std::string label; // "Rz 60E1-300-1:9 · 40 km/h"
		std::string note; // how far the norms moved it, and why
	};
	struct traced_alongside
	{
		std::size_t first{0}; // of the points the line is traced by, the last one in it
		std::size_t last{0};
		double spacing{0.0}; // m, to the left of the neighbour as its axis runs
		double measured{0.0};
		std::string neighbour; // the name of its track
		std::vector<glm::dvec2> axis; // of the neighbour, in the plan
		glm::dvec3 at{0.0}; // where it's told
	};
	struct traced_station
	{
		bool valid{false}; // a turnout or a crossover, or a run alongside a track
		std::optional<traced_turnout> start;
		std::optional<traced_turnout> end;
		bool crossover{false};
		connection::request request;
		connection::result connection;
		std::optional<traced_alongside> alongside;
		// the points the line between the turnouts is traced by, those alongside a track moved onto the spacing; the clicks they're of
		std::vector<glm::dvec3> points;
		std::vector<double> sigmas;
		std::vector<glm::dvec3> clicked;
		std::vector<std::size_t> indices; // of the clicks among the points given
		// a station track alongside a straight track from a turnout or into one, designed: the arcs joining the turnouts onto the straight
		// alongside, their radii fitted to the points along them
		std::optional<alignment::design> design;
		std::string refusal;
	};
	// lays new track through the clicked points, with no path needed to start from
	struct lay_tool
	{
		bool active{false};
		std::vector<glm::dvec3> points;
		std::vector<lay_mode> modes; // of the points, as each was clicked
		std::vector<double> sigmas; // m, the noise of each click: two pixels of the view at it
		// where the height of each point came from: one clicked before the terrain under it came takes it again once it's there
		std::vector<click_heights::source> heights;
		click_heights::source mouse_height{click_heights::source::ground}; // of the cursor, the next point
		// Enter waits for the terrain still coming under the points of a guessed height: since when (below 0: it doesn't), the free
		// end the line is to be laid to
		double terrain_wait{-1.0};
		editor_track::snap_target wait_end;
		// the user chose the heights in this run: traced on the photo too, else that one is fitted to the ground
		bool heights_chosen{false};
		double sigma_given{0.0}; // m, the noise of the clicks of a self-test, where above 0
		lay_mode mode{lay_mode::straights};
		// the shape the user chose with Tab or in the panel; until then it follows the photo: traced where it's on, the bends where not
		bool shape_chosen{false};
		// the line laid goes on: the end of the one laid last is the first point, its free end held, till Esc
		bool continuing{false};
		// a click near the edge of the view glides the view: towards where the camera goes, from when
		std::optional<glm::dvec2> glide;
		double glide_time{0.0};
		// a tool key pressed over points not laid only warns, the second press within 3 s goes
		int leave_key{0};
		double leave_time{-100.0};
		// the shapes switched with Tab and the lines laid with Enter, told to the self-test
		int tabs{0};
		int enters{0};
		int radii{0}; // of a curve traced: 0 as many as the points need, up to three
		bool straights_between{true}; // a curve traced may be two with a straight between them
		lay_line_plan plan; // of the line shown
		traced_station station; // of the line shown, traced on the photo: its turnouts, its run alongside a track
		editor_track::snap_target start; // free end the track starts from, if any
		glm::dvec3 mouse{0.0};
		editor_track::snap_target mouse_snap;
		std::vector<segment_data> preview;
		std::string preview_error;
		double preview_length{0.0};
		// the line worked out whole last, all its fits done: shown while the one of the cursor now still waits for them on the thread,
		// so that the curves don't jump from one fit to the next as each comes
		struct worked_out
		{
			std::vector<segment_data> preview;
			std::string error;
			double length{0.0};
			lay_line_plan plan;
			std::optional<alignment::lay_result> eased;
			alignment::join_result join;
			std::vector<glm::dvec3> points; // the ones clicked it was worked out for
		};
		std::optional<worked_out> shown;
		std::vector<double> traced_key; // what the line traced shown was worked out for: its points, the free end reached, the edits
		trace::settings traced_with; // and the settings of the trace: the setup, the norms
		// the cursor the line is being worked out for, kept till all its fits are done: what it was worked out from
		struct settling_cursor
		{
			glm::dvec3 mouse{0.0};
			editor_track::snap_target snap;
			std::vector<glm::dvec3> points;
			std::vector<lay_mode> modes;
			lay_mode mode{lay_mode::straights};
			int edits{0};
		};
		std::optional<settling_cursor> settling;
		bool whole{true}; // false: each fit shown as it comes, as before, for a selftest to compare
		double radius{500.0};
		double piece_length{100.0};
		bool copy_selected{false};
		editor_track::path_style style;
		bool own_speed{false}; // the speed of the style also where the track goes on from one with its own, the new tracks given it
		std::string status;
		double status_time{-100.0};
		// what Tab switched to, told by the cursor a while: the step at the top of the panel says it for good
		std::string hint;
		double hint_time{-100.0};
		std::string skew; // what Alt turned the straight to
		double escape_time{-100.0}; // when Esc was pressed over points not laid: the second Esc drops them
		std::size_t history{0}; // the step of the history the track laid last was begun at
		// the panel: the settings opened from the line of their summary while the points are clicked, the details of the line shown, the
		// notes of the line laid
		bool settings_open{false};
		bool details_open{false};
		bool notes_open{false};
		// the status tells of a line laid just now, as long as the history stays at the step it was laid with: the serial of the step on
		// top then, not the size of the history, which an undo and another step make the same again
		bool laid_now{false};
		std::uint64_t laid_step{0};
		// the line laid last, told in the inspector while the last of its tracks stays the selection the laying left
		struct laid_curve
		{
			std::string label;
			bool meets{true}; // the norms for the speed
		};
		struct laid_line
		{
			std::vector<TTrack *> tracks;
			double length{0.0};
			std::vector<laid_curve> curves;
			std::optional<trace::result> traced; // the line traced on the photo it was laid by
			std::optional<traced_station> station; // its turnouts, its run alongside a track
			std::vector<TTrack *> turnouts; // the switches laid with it
			bool crossover{false};
		};
		laid_line laid;
	};
	lay_tool m_lay;
	// the line laid last is told in the inspector in place of the sheet of its last track: that one is selected by the laying, not by
	// a click
	bool laid_shown() const;
	void render_laid_summary();
	alignment::limits laying_norms() const;
	glm::dvec3 lay_angle_snap(glm::dvec3 const &Mouse, std::string &Label) const;
	// the straight track Alt turns the laid straight to: the nearest one the straight from From to To crosses, or one along From
	TTrack const *skew_reference(glm::dvec3 const &From, glm::dvec3 const &To, double const Reach) const;
	void lay_after_history(bool const Undo);
	void lay_back();
	void lay_escape();
	std::size_t lay_pending() const; // the points clicked and not laid yet
	// the states of the panel of the lay tool, each with a step of its own: nothing clicked yet, the points being clicked, a line laid
	// just now (one line over the state of nothing clicked), the shape dragged out of a free end
	enum class lay_state
	{
		ready,
		clicking,
		laid,
		extending
	};
	lay_state lay_panel_state() const;
	// the states of the panels of the lay tool and of the switch tool in words, for the expectations of the self-test
	std::string shown_lay_panel() const;
	std::string shown_switch_panel() const;
	// the line shown at a glance: its length, its curves, the speed of the slowest one and how many are below the norms for the speed
	// it's designed for
	struct lay_quality
	{
		bool valid{false};
		double length{0.0};
		std::size_t curves{0};
		double slowest{0.0};
		std::size_t below{0};
		double speed{0.0};
	};
	lay_quality lay_quality_now() const;
	std::string lay_settings_summary() const;
	// what the cursor tells of the leg drawn to it, in a line or two
	std::vector<std::string> lay_leg() const;
	// why the line shown can't be laid, or what's told of a leg not of a design; empty where it only breaks the norms, which the details
	// of the panel list
	std::string lay_error() const;
	std::string lay_readout() const;
	// the same of the shape dragged out of a free end with the lay tool on: of Length, the sharpest arc of Radius, joined to Joined,
	// Warned of by the norms where it goes on from a switch
	std::string extend_leg(double const Length, double const Radius, TTrack const *Joined, bool const Warned) const;
	void render_lay_ui();
	void render_lay_step(lay_state const State);
	void render_lay_settings();
	void render_lay_radii();
	void render_lay_quality();
	void render_lay_details();
	void render_lay_buttons();
	void render_lay_more();
	void render_lay_status(lay_state const State);
	void render_lay_side_track();
	// a line laid by the lay tool, told in its panel: the length, the tracks, how to take it back
	void lay_told(double const Length, std::size_t const Tracks);
	void lay_click();
	void lay_add_point(glm::dvec3 const &Point, click_heights::source const Height);
	void lay_glide_to(glm::dvec3 const &Point);
	void lay_finish(editor_track::snap_target const &End);
	// the line laid once the terrain under its points of a guessed height is there, or at once if none is coming; Enter again doesn't wait
	void lay_finish_on_ground(editor_track::snap_target const &End);
	// the points clicked before the terrain under them came take its height, once a frame; the terrain still coming under one of them
	void lay_settle_heights();
	bool lay_terrain_coming() const;
	bool lay_terrain_coming_at(std::size_t Index) const;
	bool lay_waiting() const { return m_lay.terrain_wait >= 0.0; }
	// the heights the line is laid at, the setting or, traced on the photo, fitted to the ground till the user chooses (click_heights)
	editorSettings::lay_heights lay_heights_now() const;
	// the wait over: the terrain came, none is coming any more, or it took too long; Now: Enter again, laid without waiting
	void lay_wait_end(bool Now = false);
	void lay_cancel();
	void lay_enter();
	// Tab: the bends of straights or the line traced on the photo, for the points clicked so far and from now on
	void lay_switch_mode();
	void lay_choose_mode(lay_mode const Mode);
	// the shape the lay tool starts with: traced where the photo is on, else the bends, till the user chooses one
	void lay_shape_default();
	// the points the same in number as their modes, a point with none a bend of straights
	void lay_trim();
	// the track through the points clicked, each the way its mode says; End: the free end it finishes at, the last point then
	std::vector<segment_data> lay_pieces(std::vector<glm::dvec3> const &Points, std::vector<lay_mode> const &Modes, editor_track::snap_target const &End, double &Length, std::string &Error,
	                                     lay_line_plan *Plan = nullptr) const;
	// Adjoining: the curve next to a free end on a curve goes on from its curvature, where it turns its way; else from a straight there
	bool lay_line(std::vector<glm::dvec3> const &Points, std::vector<lay_mode> const &Modes, editor_track::snap_target const &End, lay_line_plan &Plan, std::string &Error, bool const Adjoining = true) const;
	// whether the points next to the start of the line, or to its end, AtEnd, a free end joined there, are clicked along a curve
	static bool traced_from(std::vector<glm::dvec3> const &Points, std::vector<lay_mode> const &Modes, bool const AtEnd);
	// the curves of a stretch traced, the ones fitted lately kept for the same points
	// none while the stretch the cursor moves along is still being fitted; Meanwhile: the fit done last of the same points but the one
	// at the cursor until then
	// Exact receives whether the fit is the one of these points, not one shown meanwhile; Going: the curve going on from the curve of the
	// free end Base starts at, alignment::fit_going_on
	std::optional<alignment::trace_stretch> traced_stretch(alignment::design const &Base, std::vector<glm::dvec2> const &Points, int const Radii, bool const Straights, bool const Meanwhile = true,
	                                                       bool *Exact = nullptr, bool const Going = false) const;
	// the curve through a row of bends clicked close along one, by traced_stretch
	alignment::stretch_fit bends_fit() const
	{
		return [this](alignment::design const &Base, std::vector<glm::dvec2> const &Points) { return traced_stretch(Base, Points, 0, false, false); };
	}
	mutable std::vector<std::pair<std::vector<double>, alignment::trace_stretch>> m_stretch_cache; // NOSONAR: touched by the UI thread only (the fitter threads work on copies)
	// the line traced on the photo click after click, the points of the lay tool given to it as they come; and the one ending at a free end
	// the cursor is over, kept for it
	mutable trace::tracer m_tracer; // NOSONAR: touched by the UI thread only
	mutable std::optional<std::pair<glm::dvec3, trace::result>> m_tracer_ended; // NOSONAR: touched by the UI thread only
	trace::settings trace_settings() const;
	std::optional<trace::hold> trace_start() const;
	// the line traced through the points, ending at the free end End where there's one
	bool traced_line(std::vector<glm::dvec3> const &Points, editor_track::snap_target const &End, lay_line_plan &Plan, std::string &Error) const;
	// what a curve traced on the photo is, told by the view and the cursor: "curve R 850 m", "nearly straight · curve R 9 km", "compound
	// curve R 600/450 m", "R 300 m · up to 70 km/h" in the colour of a warning, refused in the one of an error
	static std::string traced_label(trace::curve const &Curve);
	static ImU32 traced_colour(trace::curve const &Curve);
	// laying by the points traced on the photo: the shape of the points clicked now
	bool lay_traced() const { return m_lay.mode == lay_mode::traced; }
	// the noise of a click at the point, from the size of a pixel of the view there
	double click_sigma_at(glm::dvec3 const &Point) const;
	// the station the points clicked make, traced on the photo: the last of them may be the cursor over a track. Kept for the same
	// points, the same tracks
	traced_station const &traced_station_of(std::vector<glm::dvec3> const &Points) const;
	mutable std::optional<std::pair<std::vector<double>, traced_station>> m_station_memo; // NOSONAR: touched by the UI thread only
	// the plain track a point clicked lies on, within 1.5 m of its axis, away from its free ends: a turnout goes into it
	struct track_under
	{
		TTrack *track{nullptr};
		bool straight{false};
		editor_track::straight line;
	};
	track_under station_track_at(glm::dvec3 const &Point) const;
	// a click on a track ends the line traced with a turnout into it: not on the track the line starts off near its start
	bool station_end_at(glm::dvec3 const &Point) const;
	// the turnout of the catalogue fitted to the points, from the first one on the track Under, or from the last one back
	std::optional<traced_turnout> station_turnout(track_under const &Under, std::vector<glm::dvec3> const &Points, std::vector<double> const &Sigmas, bool const AtEnd, std::string &Refusal,
	                                              traced_turnout const *Other) const;
	// the templates of the switch tool the turnouts traced are fitted of: the plain ones of the rail, one of each shape
	struct station_catalogue
	{
		std::string rail;
		std::size_t templates{0};
		std::vector<int> index; // of the templates of the switch tool
		std::vector<trace_station::turnout_shape> shapes;
	};
	mutable station_catalogue m_station_catalogue; // NOSONAR: touched by the UI thread only
	station_catalogue const &station_shapes(std::string const &Rail) const;
	// the templates of the switch tool read, the turnouts traced are fitted of them
	void station_templates();
	// lays the turnouts of the station, then the line between them as the lay tool lays one from a free end, one step of the history; End:
	// the free end the line reached
	void lay_station(traced_station const &Station, editor_track::snap_target const &End);
	bool m_station_laying{false}; // the line of a station laid from the ends of its turnouts: no station looked for again
	std::optional<alignment::design> m_station_design; // the line designed of the station laid from the ends of its turnouts
	// the tracer of the points given, kept from one call to the next as long as they go on from the ones before
	// started anew where the hold it goes on from or the settings changed
	trace::tracer const &tracer_of(std::vector<glm::dvec2> const &Points, std::vector<double> const &Sigmas, std::optional<trace::hold> const &Start, trace::settings const &Settings) const;
	// the view glides on to bring the last point nearer to its middle
	void lay_glide();
	// the least radius of the norms the tracks are laid to, for the kind of the track given
	double least_radius(norms::track_kind const Track) const;
	// the stretch the cursor moves along is fitted on a thread, the frames drawn meanwhile with the fit done last
	mutable alignment::stretch_fitter m_stretch_fitter; // NOSONAR: touched by the UI thread only (the fitter threads work on copies)
	// a fit the line asked the thread for isn't done yet: the line is one of the fits meanwhile
	mutable bool m_fits_waiting{false}; // NOSONAR: touched by the UI thread only (the fitter threads work on copies)
	// the grade line of the line shown not fitted yet, a stopgap shown meanwhile
	mutable bool m_grades_waiting{false}; // NOSONAR: touched by the UI thread only (the fitter threads work on copies)
	// how much more the curve at the cursor was turned last to reach it, the first one tried for the next line
	mutable double m_turned_last{0.0}; // NOSONAR: touched by the UI thread only (the fitter threads work on copies)
	void render_switch_ui();
	// what the switch tool places, as a bar of its kinds
	// a switch dragged: the length of its template, the side its diverging track goes to and the speed on it, what keeps it from being
	// laid; the side 1 the right
	void render_switch_drag();
	int switch_drag_side(std::string &Refusal) const;
	// the track was made by the last step of the history, with those made together with it
	bool just_laid(TTrack const *Track) const;
	void render_switch_timbers();
	void render_rail_profile_hint(TTrack const &Track);
	bool start_switch_placement();
	void finish_switch_placement();
	// a switch with no track under it: a press on the ground starts it at the free end of a track within reach, none with no free end near
	editor_track::snap_target free_switch_end(glm::dvec3 const &Ground) const;
	bool free_switch_offered() const;
	void start_free_switch(glm::dvec3 const &Ground);
	// the start of the switch, the way its main track goes and the side of its diverging one, as the drag gives them so far
	void free_switch_pose(glm::dvec3 &Start, glm::dvec2 &Heading, int &Side, double &Grade) const;
	// a switch laid on from a free end, dragged on past its end: bent, its main track turning toward the cursor
	struct free_bend
	{
		double radius{0.0}; // of the main track
		int turn{1}; // the way the main track turns, 1 to the left
		int side{1}; // of the diverging track
		std::vector<curve_sample> frame; // the curve the switch is bent into
		std::vector<segment_data> paths;
		switch_curve::switch_report report;
		// a free end the cursor is at, which the main track leads into, the diverging one with Shift
		editor_track::snap_target target;
		bool diverging{false};
		editor_track::branch_link link;
		std::string problem; // why it can't lead into the target
	};
	// false where it isn't bent: near the switch, along the straight, or not from a free end
	bool free_switch_bend(free_bend &Bend) const;
	bool free_switch_bend_now(free_bend &Bend) const;
	// laid on from an end of a switch: what the norms say of the change of the curvature from that switch to the tracks of this one
	std::vector<std::string> free_switch_exits(std::vector<segment_data> const &Paths) const;
	std::vector<segment_data> free_switch_paths() const;
	void insert_free_switch();
	std::vector<segment_data> switch_preview() const;
	std::vector<segment_data> switch_preview_now() const;
	// where a switch can't go, or doesn't go where it's dragged: what's in the way blinking in the view, each point told what's there,
	// why by the cursor; while it's dragged, and a while after it's refused
	struct switch_problem
	{
		std::string text;
		std::vector<segment_data> paths;
		std::vector<std::pair<glm::dvec3, std::string>> marks;
	};
	// what's at the end of the straight: a curve beginning, a switch, the track ending
	std::string straight_end_note(editor_track::straight const &Line, bool const Far) const;
	std::optional<switch_problem> switch_drag_problem() const;
	std::optional<switch_problem> straight_switch_problem(editor_track::straight const &Line, double const Length, double const Along, int const Direction) const;
	// the hard rules of ST-T1-A6 the switch breaks, for the status: not Laid, or kept as it is when moved or given another template
	static std::string switch_refusal(std::vector<std::string> const &Refusals, bool const Laid);
	// the switch lying along the straight From to To, the cant of the line under it and near it (11.4 pkt 7, 9.6 pkt 16): what it breaks,
	// empty for nothing. Moving: the tracks of the switch moved along the straight, which the line is taken without
	std::string straight_switch_refusal(editor_track::straight const &Line, glm::dvec3 const &From, glm::dvec3 const &To, bool const Laid, std::vector<TTrack const *> const &Moving = {}) const;
	void flash_switch_problem(switch_problem Problem);
	void flash_switch_problem(std::string const &Text, std::vector<segment_data> Paths, std::vector<std::pair<glm::dvec3, std::string>> Marks = {});
	void draw_switch_problem(switch_problem const &Problem) const;
	switch_problem m_switch_flash;
	double m_switch_flash_until{-1.0};
	// a preview worked out once a frame for the drawing and the readouts which all show it: the frame and the state of the tool it
	// was worked out for
	template <typename Result> struct frame_memo
	{
		int frame{-1};
		std::vector<double> key;
		Result result{};
		bool fresh(std::vector<double> const &Key) const { return frame == ImGui::GetFrameCount() && key == Key; }
		void keep(std::vector<double> Key, Result const &Value)
		{
			frame = ImGui::GetFrameCount();
			key = std::move(Key);
			result = Value;
		}
	};
	std::vector<double> switch_memo_key() const;
	mutable frame_memo<std::vector<segment_data>> m_switch_memo; // NOSONAR: touched by the UI thread only (the fitter threads work on copies)
	mutable frame_memo<std::pair<bool, free_bend>> m_bend_memo; // NOSONAR: touched by the UI thread only (the fitter threads work on copies)
	mutable frame_memo<std::vector<segment_data>> m_extend_memo; // NOSONAR: touched by the UI thread only (the fitter threads work on copies)
	void insert_switch(editor_track::straight const &Line, double const Along, int const Direction, int const Side);
	void switch_placed(std::vector<TTrack *> const &Created);
	static std::vector<curve_sample> sample_chain(editor_track::chain const &Chain);
	static curve_sample sample_at(std::vector<curve_sample> const &Frame, double const Station);
	// the curve a switch goes into as the norms look at it: its headings and its cant along it
	std::vector<switch_curve::track_point> frame_points(std::vector<curve_sample> const &Frame) const;
	// the line of the chain as the norms look at it, the first path of each track the way the chain runs, and on over the plain tracks
	// joined past its ends as far as Beyond: the ends of the cant ramps near a switch; Offset: the station the chain starts at
	std::vector<switch_curve::track_point> line_points(editor_track::chain const &Chain, double const Beyond, double &Offset) const;
	// the tracks of the frame as a chain, each run the way the frame goes
	static editor_track::chain frame_chain(std::vector<curve_sample> const &Frame, std::vector<TTrack *> const &Tracks);
	// the tracks of the straight along their first paths as a chain, from its start on
	static editor_track::chain straight_chain(editor_track::straight const &Line);
	// the speed on the diverging track of the switch as it lies, km/h: the basic switch of Radius and 1:Ratio bent as its main track is
	// (table 11.8), the cant of its line with its sign, the cant deficiency its frog takes (formula 9.9, table 9.7), no more than the
	// basic switch has (table 11.2); Why receives how, for the status
	double branch_speed_of(TTrack const &Switch, double const Radius, double const Ratio, std::string *Why = nullptr) const;
	// that speed written into the switch for its diverging track, a lower limit of the main track kept for both; returns how, for the
	// status
	std::string write_switch_speed(TTrack &Switch, double const Radius, double const Ratio, double const Main);
	// a switch of the scenery bent into the curve of the Frame along its Tracks, its Paths where it's moved to, as ST-T1-A6 sees it
	switch_curve::switch_report bent_switch_report(TTrack const &Switch, std::vector<curve_sample> const &Frame, std::vector<TTrack *> const &Tracks, std::vector<segment_data> const &Paths) const;
	// the way the switch being placed into a curve goes along it and the side its diverging track leaves to, from the drag
	void curved_switch_pose(int &Direction, int &Side) const;
	// the start of the switch being placed into a curve: where it was pressed, drawn to where the switch meets an end of a cant ramp or
	// keeps 6 m off it; What receives which
	double curved_switch_start(int const Direction, std::string *What = nullptr) const;
	// the switch made of the paths, laid into the curve at the station, as ST-T1-A6 sees it; with the Tracks of the frame its cant is
	// looked at on past the ends of the curve too
	switch_curve::switch_report curved_switch_report(std::vector<segment_data> const &Paths, std::vector<curve_sample> const &Frame, double const Station, int const Direction, std::vector<TTrack *> const *Tracks = nullptr) const;
	static double nearest_station(std::vector<curve_sample> const &Frame, glm::dvec3 const &Point);
	static std::vector<segment_data> curved_switch_paths(editor_track::switch_template const &Shape, std::vector<curve_sample> const &Frame, double const Station, int const Direction, int const Side);
	// the path of a switch template laid into the curve: x of the template across the main track to the Side, z along it from the
	// Station on, going Direction along the curve; past Bent along it going on straight as the curve heads there. The heights and the
	// cant are those of the line where the point is along it
	static segment_data frame_path(segment_data const &Local, std::vector<curve_sample> const &Frame, double const Station, int const Direction, int const Side, std::optional<double> const &Bent = std::nullopt);
	void insert_curved_switch(int const Direction, int const Side);
	// a crossover between two tracks running side by side along a curve (editormodeconnectioncurve.cpp)
	struct curve_mapping;
	class CurvedCrossover;
	// Beyond: the straights past the ends of the curve go with it up to that far, and a straight track that near the curve is taken
	// as its part
	static bool curve_of(TTrack &Track, editor_track::straight_tolerance const &Tolerance, double const Gauge, std::vector<curve_sample> &Frame, std::vector<TTrack *> &Tracks, double const Beyond = 0.0);
	static void cut_curve(std::vector<TTrack *> &Candidates, std::vector<curve_sample> const &Frame, glm::dvec3 const &First, glm::dvec3 const &Second, std::vector<std::pair<TTrack *, editor_track::state>> &States, std::vector<TTrack *> &Created, std::vector<TTrack *> &Removed);
	void insert_curved_connection();
	struct curved_crossover
	{
		switch_store::record record;
		TTrack *first{nullptr};
		TTrack *second{nullptr};
		TTrack *insert{nullptr};
	};
	// the single crossover the switch is a part of, along a curve or straights
	std::optional<curved_crossover> crossover_of(TTrack const &Switch) const;
	bool take_out_crossover(curved_crossover const &Crossover, std::vector<std::pair<TTrack *, editor_track::state>> &States, std::vector<TTrack *> &Created, std::vector<TTrack *> &Removed, TTrack *&First, TTrack *&Second);
	bool slide_curved_connection(TTrack const &Switch, double const Distance, int const Shape = -1);
	// the template a crossover was laid of, -1 if it's not among the templates
	int crossover_template(switch_store::record const &Record);
	// a crossover laid again from the press on one track to the release by the other, as by the mouse. false if it doesn't fit
	// Names: of the switch at the press and of the one at the release, kept when a crossover is laid again
	bool lay_crossover(int const Shape, glm::dvec3 const &Press, glm::dvec3 const &Release, double const Reach = 3.0, std::vector<std::string> const &Names = {});
	// after the grade line of the open route went on its paths: the line on the other side of each crossover of the route
	// takes the same change of the heights where it runs beside, and its design with it. returns: how many lines followed
	std::size_t follow_crossovers(std::vector<editor_track::route_sample> const &Before);
	bool place_switch_on_straight(editor_track::straight const &Line, editor_track::switch_template const &Shape, TTrack const *Style, double const Along, int const Direction, int const Side, bool const Snap, std::vector<std::pair<TTrack *, editor_track::state>> &States, std::vector<TTrack *> &Created, std::vector<TTrack *> &Removed, std::string const &Name = {});
	struct crossover_plan
	{
		editor_track::straight target;
		editor_track::switch_template shape;
		double along{0.0};
		int direction{1};
		int side{1};
		std::vector<segment_data> inserts; // a straight one, or an aligning curve between straights onto a track not parallel
		std::vector<segment_data> paths;
		connection::result connection; // as it's kept with the two switches
	};
	bool plan_crossover(crossover_plan &Plan) const;
	struct switch_link
	{
		editor_track::snap_target target;
		editor_track::branch_link link;
		double along{0.0};
		int forward{1};
		int side{1};
		double moved{0.0};
		std::vector<segment_data> paths;
		std::string reason;
	};
	bool plan_switch_link(switch_link &Plan) const;
	void insert_linked_switch(switch_link const &Plan);
	bool plan_branch_link(editor_track::branch_link &Link, std::string &Reason) const;
	void finish_branch_link(editor_track::branch_link const &Link);
	std::string link_problem(editor_track::snap_target const &Target, editor_track::branch_link const &Link) const;
	bool stretchable(editor_track::snap_target const &Target) const;
	std::vector<TTrack *> link_tracks(editor_track::snap_target const &Target, editor_track::branch_link const &Link, TTrack const &Style, std::vector<std::pair<TTrack *, editor_track::state>> &States, std::vector<TTrack *> &Created);
	bool cut_straight(editor_track::straight const &Line, double const From, double const To, std::vector<std::pair<TTrack *, editor_track::state>> &States, std::vector<TTrack *> &Created, std::vector<TTrack *> &Removed, TTrack **Style);
	// where a slip or a crossing goes for the cursor at Point on the straight Line: the crossing of Line with the rail track
	// nearest the cursor, or the double slip there to be replaced. With no track crossing there and Side given (1 to the left, -1 to
	// the right of Line), the slip brings the crossing track along at its own angle, turning off to that side ahead
	struct slip_plan
	{
		std::string problem;
		std::string note;
		bool lone{false}; // no track crosses Line by the cursor
		TTrack *replaces{nullptr};
		TTrack *other{nullptr}; // the crossing track, none where the slip brings it along
		glm::dvec2 crossing{0.0};
		glm::dvec2 first{0.0, 1.0};
		glm::dvec2 direction{0.0, 1.0};
		double angle{0.0};
		double alongfirst{0.0};
		double half{0.0};
		// where the slip brings its crossing track along: from the crossing to the joints of its template, past the frogs of the diamond,
		// the straights of both tracks laid out that far; the ends of the straights there, in the order of the points
		double reach{0.0};
		std::array<glm::dvec3, 4> ends{};
		editor_track::slip_curve curve;
		std::array<glm::dvec3, 4> points{};
	};
	bool plan_double_slip(editor_track::straight const &Line, glm::dvec3 const &Point, editor_track::switch_template const &Shape, slip_plan &Plan, int const Side = 0) const;
	// a slip is made for its skos: where the tracks cross at another one, the refusal, which tells the template made for theirs; empty
	// where it fits, and for a crossing
	std::string slip_skew(editor_track::switch_template const &Shape, double const Angle) const;
	// the cursor where it points at the straight, at the height of the straight there
	glm::dvec3 cursor_on_straight(editor_track::straight const &Line) const;
	bool insert_double_slip(editor_track::straight const &Line, glm::dvec3 const &Point, editor_track::switch_template const &Shape, int const Side = 0);
	// the side a slip dragged out on a straight with no track crossing it brings its crossing track to: the one through the quarter of
	// the cursor
	int lone_slip_side() const;
	bool replace_double_slip(TTrack const &Part, editor_track::switch_template const &Shape);
	// Bend: what a path of the slip laid out as on straights turns into where it's bent into a curve
	std::vector<TTrack *> build_double_slip(glm::dvec3 const &PointA, glm::dvec3 const &PointB, glm::dvec3 const &PointC, glm::dvec3 const &PointD, glm::dvec2 const &Crossing, double const Height, glm::dvec2 const &First, glm::dvec2 const &Second, double const Angle, editor_track::slip_curve const &Curve, TTrack const &Style, std::string const &Type = "Rkpd",
	                                        std::function<segment_data(segment_data const &)> const &Bend = {});
	// a slip switch bent into a curve of a side track (ST-T1-A6 11.4 pkt 4b): laid out on the tangent to the curve at its crossing, where
	// it was pressed, and bent onto the curve as a switch laid into it is, its crossing track coming along with its ends free. Direction
	// and Side as of a switch dragged into a curve: the crossing track goes ahead to that side, through the quarter of the cursor, and the
	// slip curve of a single slip lies on that side
	struct curved_slip
	{
		std::string problem;
		std::string snapped; // what the ends of the slip were drawn to
		double middle{0.0}; // the station of the crossing along the curve
		double half{0.0}; // from the crossing to the ends of the slip
		double reach{0.0}; // from the crossing to the joints of the template, the straights of both tracks laid out that far
		int direction{1};
		double angle{0.0};
		editor_track::slip_curve curve;
		// as the slip is laid out on the tangent, before it's bent: its crossing, its tracks going Direction along the curve, its ends
		glm::dvec2 crossing{0.0};
		glm::dvec2 first{0.0, 1.0};
		glm::dvec2 second{0.0, 1.0};
		std::array<glm::dvec3, 4> points{};
	};
	bool plan_curved_slip(editor_track::switch_template const &Shape, int const Direction, int const Side, curved_slip &Plan) const;
	// the path of the slip laid out on the tangent, bent onto the curve
	segment_data bent_slip_path(curved_slip const &Plan, segment_data const &Path) const;
	// the two tracks through the slip and its slip curves, each from end to end, bent: the first track, the slip curve leaving it at its
	// start, the second track, the other slip curve of a double slip
	std::vector<segment_data> curved_slip_lines(curved_slip const &Plan, std::string_view const Type) const;
	// the straights of both tracks from the ends of the slip out to the joints of the template, bent
	std::vector<segment_data> curved_slip_reaches(curved_slip const &Plan) const;
	switch_curve::slip_report curved_slip_report(curved_slip const &Plan, std::string const &Type) const;
	// the radii of the slip and its cant, as the view and the status tell them
	static std::vector<std::string> slip_report_lines(switch_curve::slip_report const &Report);
	void insert_curved_slip(int const Direction, int const Side);
	// helpers of the placing of switches, in switchplace, straights, switchslide, switchtemplate and switchtool
	struct curved_switch_laying;
	static bool shape_slip(editor_track::straight const &Line, editor_track::switch_template const &Shape, double const Angle, double const Available, slip_plan &Plan);
	static bool plan_lone_slip(editor_track::straight const &Line, glm::dvec3 const &Point, editor_track::switch_template const &Shape, slip_plan &Plan, int const Side);
	struct slip_relaying;
	void find_bend_target(free_bend &Bend) const;
	static double curvature_into(glm::dvec3 const &start, glm::dvec2 const &heading, double const radius, double curvature, free_bend &Bend);
	static bool bend_curvature(glm::dvec3 const &start, glm::dvec2 const &heading, glm::dvec2 const &toward, double const along, editor_track::switch_template const &shape, free_bend &Bend, double &curvature);
	static void bend_frame(glm::dvec3 const &start, glm::dvec2 const &heading, double const grade, double const curvature, double const length, free_bend &Bend);
	void lead_bend_on(free_bend &Bend) const;
	static bool plan_facing_crossover(editor_track::switch_template const &shape, glm::dvec3 const &frog, glm::dvec2 const &tangent, glm::dvec3 const &origin, crossover_plan &Plan);
	bool plan_angled_crossover(editor_track::switch_template const &shape, segment_data const &main, glm::dvec2 const &axis, glm::dvec3 const &frog, glm::dvec3 const &ground, crossover_plan &Plan) const;
	bool start_curved_placement(TTrack *track, glm::dvec3 const &ground);
	void twofold_placed(std::vector<TTrack *> const &Created, TTrack const &First);
	struct straights_drawing;
	void reshape_design(double const Radius);
	bool start_straight_drag(editor_track::straight const &line);
	std::function<glm::dvec3(glm::dvec3 const &)> straight_shift(glm::dvec3 const &moved) const;
	std::function<glm::dvec3(glm::dvec3 const &)> straight_swing(glm::dvec3 moved) const;
	void drag_straight_to(glm::dvec3 const &handled);
	void finish_straight_drag();
	void render_straight_tools(editor_track::straight const &line);
	void render_straight_curves();
	void render_straight_values(editor_track::straight const &line);
	struct slip_movers;
	struct double_laying;
	static void follow_switch_branch(switch_branch const &Branch, std::size_t const index, bool const atstart);
	void start_slip_slide(slip_set const &Slip);
	void start_bent_slide(TTrack &Track);
	void collect_slide_joints(std::vector<TTrack *> const &members, editor_track::straight_axis const &axis);
	void collect_slide_branches(std::span<TTrack *const> members, std::optional<double_switch> const &set);
	std::vector<switch_branch> diverging_branches(TTrack const &Track, std::vector<editor_track::joint> const &joints) const;
	static segment_data path_along_curve(segment_data const &path, std::vector<curve_sample> const &Frame, glm::dvec3 const &joint, double const station, glm::dvec3 const &end);
	static bool lay_up_to_joint(alignment::design const &laid, alignment::result const &result, double const factor, glm::dvec3 const &start, switch_branch &Branch);
	void add_slide_members(std::vector<segment_data> &paths) const;
	bool apply_template_straight(TTrack &first, std::optional<double_switch> const &set, editor_track::switch_template const &Shape, bool const Flip, std::string &Notes);
	bool apply_template_bent(TTrack &first, editor_track::switch_template const &Shape, bool const Flip, std::string &Notes);
	std::vector<TTrack *> slip_to_throughs(std::optional<slip_set> const &slip, switch_store::record const &record, std::vector<TTrack *> const &parts);
	void select_slip_laid(std::string const &name);
	int pick_template_combo(std::function<bool(editor_track::switch_template const &)> const &fits, std::string const &rail, int const current, std::optional<switch_store::record> const &known, std::string const &blocked);
	bool tell_switch_template(int const current, std::optional<switch_store::record> const &known, std::string const &blocked) const;
	void render_switch_kinds(switch_kind const kind);
	void render_switch_settings(switch_kind const kind);
	bool start_extend(editor_track::snap_target const &End);
	void finish_extend();
	std::vector<segment_data> extend_pieces() const;
	// the same for the track shown while it's dragged: its grade line fitted on the thread of the fitter, the frame not waiting for it
	std::vector<segment_data> extend_preview() const;
	// the free end of the path as the start of a new track; false if it isn't free or has no direction
	static bool free_end(TTrack &Track, int const Path, bool const Atend, extend_tool &Tool);
	// the free end new pieces are added at: the selected point if it's one, else the end, else the start
	bool chosen_free_end(extend_tool &Tool) const;
	// adds a straight (Side 0) or a curve to the left (1) or the right (-1) at the free end of the selected track
	void extend_add(int const Side);
	void render_extend_ui();
	using track_layout = editor_track::layout;
	// the shape dragged from a free end, as the mode of laying has it: a straight in the one of the straights, an arc and a straight in
	// the one of a curve
	track_layout m_track_layout{track_layout::straight};
	double m_join_radius{0.0};
	int m_join_variant{0};
	TTrack const *m_join_track{nullptr};
	editor_track::point_ref m_join_point;
	mutable alignment::join_result m_join_last; // NOSONAR: touched by the UI thread only (the fitter threads work on copies)
	// the layout laid on from the end of From with the transition curves of the norms; none where it doesn't fit
	std::optional<alignment::lay_result> eased_layout(TTrack const *From, glm::dvec3 const &Point, glm::dvec2 const &Direction, glm::dvec3 const &Target, double const Radius) const;
	mutable std::optional<alignment::lay_result> m_eased_last; // NOSONAR: touched by the UI thread only (the fitter threads work on copies)
	mutable std::optional<std::pair<alignment::lay_request, std::optional<alignment::lay_result>>> m_eased_cache; // NOSONAR: touched by the UI thread only (the fitter threads work on copies)
	bool track_wheel(double const Offset);
	// a touchpad sends fractions of a notch: a choice moves a step for each whole notch gathered, and only one in a gesture when
	// Gesture; a pause, another key or the other way starts over
	struct wheel_state
	{
		double rest{0.0};
		double time{-10.0};
		int keys{0};
		bool spent{false};
	};
	wheel_state m_wheel;
	int wheel_step(double const Offset, bool const Gesture);
	std::string track_shaping(bool const Joined) const;
	double design_speed(TTrack const *From, TTrack const *To) const;
	// the track whose speed the design takes, none where it's the one set for the laying
	TTrack const *speed_track(TTrack const *From, TTrack const *To) const;
	// the tracks the laying under way goes on from and to
	std::pair<TTrack const *, TTrack const *> laying_ends() const;
	std::string design_speed_of(TTrack const *From, TTrack const *To) const;
	// what ST-T1-A6 says of the sudden changes of the cant deficiency right behind a switch the pieces laid come out of at Start (From),
	// or go into at End (To): of the end of its curve and the first sudden change of the pieces (9.11, tables 9.15, 9.16)
	std::vector<std::string> switch_exit_warnings(TTrack const *From, glm::dvec3 const &Start, TTrack const *To, glm::dvec3 const &End, std::vector<segment_data> const &Pieces) const;
	void give_own_speed(std::vector<TTrack *> const &Created) const;
	std::vector<segment_data> join_pieces(TTrack const *From, editor_track::point_ref const &Frompoint, glm::dvec3 const &Start, glm::dvec2 const &Direction, editor_track::snap_target const &End, double &Length,
	                                      std::string &Error) const;
	double m_extend_length{25.0};
	double m_extend_radius{300.0};
	bool extend_snap(editor_track::snap_target &Target) const;
	void update_build_tools();
	void draw_build_overlay() const;
	// the joint before the blades of the switch being placed or the one selected and the tips of its blades
	void draw_blade_tips() const;
	// modes of the track editor, one at a time: path is the plain selection
	using track_tab = editor_track_tab;
	struct track_mode
	{
		char const *label;
		char const *key;
		track_tab tab;
		char const *tooltip;
		editor_icons::icon picture;
		int family; // 0 builds the track, 1 equips it, 2 checks it
		editor_commands::command command{editor_commands::command::count}; // the one which opens it, count if none
	};
	static std::array<track_mode, 18> const &track_modes();
	bool track_plan_tab() const { return m_track_tab == track_tab::straights || m_track_tab == track_tab::route; }
	// a tool of the station: they share its schematic
	bool srk_tab() const { return m_track_tab == track_tab::station || m_track_tab == track_tab::station_signals || m_track_tab == track_tab::line_block; }
	track_tab plan_tab_for(TTrack const *Track) const;
	// the objects along the track: a tab for each tool
	int m_lineside_tab{0};
	void render_lineside_ui();
	void arm_switch();
	// the window of the switch templates: the catalogue and the own ones, made of straights, arcs and transition curves
	struct switch_designer
	{
		bool open{false};
		bool loaded{false};
		std::vector<switch_design::design> catalogue;
		std::vector<switch_design::design> own;
		bool from_catalogue{true};
		int selected{-1};
		bool dirty{false};
		bool stretched{true};
		double quick_radius{300.0};
		double quick_ratio{9.0};
		double quick_a{0.0};
		double quick_b{0.0};
		int fit_kind{3}; // of switch_design::tangent_fit
		double quick_first{0.0}; // the radius of the first arc of an arc, a straight and an arc, 0: the R
		bool picking{false}; // the switch clicked off the view, the orthophoto under it
		std::vector<glm::dvec3> clicks;
		bool on_view{true}; // the template shown in the view where its first points were clicked
		switch_design::design measured; // what the points clicked so far make
		bool measured_ready{false};
		std::string measured_text;
		int pointed{-1}; // the value under the mouse, its dimension shown on the drawing
		int pointed_test{-1};
		double blade_length{5.0};
		double blade_gap{0.15};
		std::string status;
	};
	switch_designer m_switch_designer;
	void switch_designs_load();
	// the list of the switch tool built again with the own templates, keeping the armed one or arming the one whose label starts with Arm
	void switch_templates_refresh(std::string const &Arm = {});
	void render_switch_designer();
	// the parts of its window: the list of the templates and the points clicked, the template chosen; the ones which edit a template tell
	// whether they changed it, Pointing: the value of it under the mouse
	void renderTemplateList();
	void renderClickingButton(); // turns the clicking of a switch off the view on and off
	void renderTemplateClicking();
	void renderTemplateEditor();
	bool copyCatalogueTemplate(switch_design::design const &Entry);
	bool renderQuickTemplate(switch_design::design &Entry, int &Pointing);
	bool renderStraightBlade(switch_design::design &Entry);
	bool renderTemplateMore(switch_design::design &Entry, bool const Editable, int &Pointing);
	void renderTemplateDrawing(switch_design::design const &Entry);
	void renderTemplateKeeping();
	void renderTemplatePlacing(switch_design::design const &Entry, bool const Editable);
	bool saveOwnTemplates();
	// saves them, puts them on the list of the switch tool and tells about it
	void listOwnTemplates();
	void switch_designer_click(glm::dvec3 const &Point);
	void switch_designer_measure();
	void switch_designer_finish();
	void draw_switch_designer_clicks() const;
	void draw_cursor_ring(glm::dvec3 const &Point) const;
	static std::string grade_line_key(TTrack const &Track);
	static std::string grade_line_key(std::string const &Name, TTrack const &Track);
	static void move_path_heights(segment_data &Path, double const First, double const Second, std::function<void(segment_data &)> const &After = {});
	bool m_track_window_open{false};
	// the inspector is pinned to the right edge of the screen, the profile strip to the bottom one, both resized from the inner edge
	void render_track_inspector();
	// the track tools in the tool options window, and the selected path in the inspector
	void render_track_tool_options();
	void render_track_selection();
	// the inspector with no track selected: in an empty scenery the one thing to do first
	void render_track_nothing_selected();
	void show_track_tab(track_tab const Wanted) override;
	bool track_analysis_tab() const { return m_track_tab == track_tab::profile || m_track_tab == track_tab::speed || m_track_tab == track_tab::joints || m_track_tab == track_tab::norms || m_track_tab == track_tab::infra; }
	bool track_shortcut(editor_commands::command const Command);
	bool lay_leave_warned(editor_commands::command const Command, char const *Key);
	bool track_busy() const; // something going on in the mode, which Esc drops before it leaves the mode
	std::string track_mode_name() const;
	void render_turnout_ui();
	struct track_name_edit
	{
		TTrack const *track{nullptr};
		std::string synced;
		std::array<char, 128> text{};
		editor_track::name_uses uses;
		std::string status;
	};
	track_name_edit m_track_name;
	void render_track_name(TTrack &Track);
	void render_straight_ui();
	track_tab m_track_tab{track_tab::path};
	// F3 Tracks, From data: the lines of a railway map designed by the norms and laid as tracks (editormoderails.cpp, editor/editorRailData.cpp, editor/editorRailDesign.cpp)
	struct rails_settings
	{
		int radius{1}; // chunks round the one under the camera
		float spacing{4.0f}; // m between the axes of the two tracks of a double line
		float piece{100.0f}; // m, the pieces of track no longer
		rail_data::stretch_settings data;
	};
	// a stretch of a line of the map in the plan of the scenery
	struct rails_line
	{
		rail_data::stretch stretch;
		std::vector<glm::dvec2> bends;
		std::vector<glm::dvec2> points; // of the map, the ones the stretch was made of
	};
	// a stretch designed as the axis of its line, in pieces
	struct rails_plan
	{
		std::size_t line{0};
		float spacing{4.0f}; // the settings it was designed with
		float piece{100.0f};
		alignment::limits norms;
		alignment::transition_shape shape{alignment::transition_shape::cubic_parabola};
		bool pair{false}; // two tracks, either side of the axis
		rail_design::plan design;
		rail_design::deviation deviation;
		std::vector<segment_data> axis;
		std::vector<double> speeds; // km/h, of the pieces
		std::vector<std::vector<segment_data>> tracks; // in the plan, not at their heights yet: the axis, or the two beside it
		std::size_t waiting{0}; // pieces within the area not laid yet
	};
	std::array<int, 3> m_rails_counted{0, 0, -1}; // the chunk of the camera and the radius the waiting pieces were counted for
	void rails_count();
	rails_settings m_rails;
	rail_data::stretch_settings m_rails_cut; // the settings the stretches were made with
	std::optional<glm::dvec2> m_rails_origin; // the origin of the scenery the lines were placed by
	rail_data::dataset m_rails_data;
	std::vector<rails_line> m_rails_lines;
	std::vector<rails_plan> m_rails_plans;
	bool m_rails_read{false};
	std::string m_rails_status;
	std::string rails_folder() const;
	glm::dvec2 rails_world(glm::dvec2 const &Map) const; // east and north of PUWG 1992 as x and z of the scenery
	void rails_read();
	void rails_make_lines();
	void rails_area(glm::dvec2 &Low, glm::dvec2 &High) const;
	std::vector<std::size_t> rails_lines_in_area() const;
	bool rails_current(rails_plan const &Plan) const; // designed with the settings there are now
	void rails_design();
	bool rails_laid(segment_data const &Piece) const;
	std::vector<std::pair<std::size_t, std::size_t>> rails_runs(rails_plan const &Plan) const;
	std::optional<editor_track::snap_target> rails_joint(glm::dvec2 const &At) const;
	bool rails_missed(glm::dvec2 const &At, glm::dvec2 const &Heading) const;
	std::size_t rails_heights(std::vector<segment_data> &Run, double Speed, double Offset) const;
	void rails_create(rails_plan const &Plan, std::vector<segment_data> const &Pieces, std::size_t Track, std::size_t First, std::vector<TTrack *> &Created) const;
	std::size_t rails_lay_plan(rails_plan const &Plan, std::vector<TTrack *> &Created, std::size_t &Missed) const;
	void rails_lay();
	using rails_pen = std::function<void(std::vector<glm::dvec2> const &, unsigned int, float)>; // draws a line on the ground
	void draw_rails_plan(rails_pen const &Line, rails_plan const &Plan) const;
	void draw_rails_preview(ImDrawList *Drawlist) const;
	void render_rails_lines();
	void render_rails_plans();
	void render_rails_settings();
	void render_rails_ui();
	void render_rails_window();
	bool m_rails_open{false}; // the window of the railway map, opened from the toolbar of the Tracks
	void delete_selected_track();
	// the switch thrown over to its other path in the editor, its blades going over as in the simulation; the scenery keeps no state of it
	void throw_switch(TTrack &Switch);
	// the blades of the switches thrown in the editor moved on by the time of the frame: the time of the simulation stands still in it
	void move_thrown_switches();
	std::vector<TTrack *> m_thrown_switches;
	std::string designs_trimmed(std::vector<TTrack *> const &Removed) const;
	void start_straight_gesture(int const Tool);
	void finish_straight_gesture();
	void toggle_straight_set(TTrack &Track);
	struct key_hint
	{
		char const *key;
		std::string action;
		char const *raw{nullptr}; // the key before it's translated, its gesture drawn from it
	};
	std::vector<key_hint> track_key_hints(bool const All) const;
	// the keys and the actions of the hints in the language of the editor, the keys as they were kept for their pictures
	static std::vector<key_hint> translated_hints(std::vector<key_hint> Hints);
	void render_track_guide();
	std::string track_readout() const;
	void draw_track_hints() const;
	// a scenery with no tracks yet: in the middle of the view, how the first one is laid
	void draw_empty_scenery_hint();
	// path under the cursor, outlined before a click so it's known which one the click takes
	track_hover m_hover;
	track_hover track_under_cursor(TTrack const *Only = nullptr, float const Pixels = 0.0f) const;
	track_hover split_spot() const;
	void update_track_hover();
	void draw_track_lines() const;
	mutable std::size_t m_track_lines_drawn{0}; // the paths draw_track_lines drew in the last frame, for the self-test
	// what the colours of the tracks in the view tell
	enum class track_colouring { plain, radius, speed, grade };
	track_colouring m_track_colouring{track_colouring::plain};
	void draw_track_legend() const;
	// the radii and lengths of the curves and the names and types of the switches written by them, from above, as on a plan
	bool m_track_labels{true};
	void draw_track_labels() const;
	void draw_track_hover() const;
	struct track_intent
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
	track_intent m_intent;
	// the measure between two points (M): on the ground, at a free end or on the axis of the track under the cursor
	struct tape_state
	{
		bool active{false};
		std::vector<glm::dvec3> points;
		glm::dvec3 mouse{0.0};
	};
	tape_state m_tape;
	void tape_update();
	std::string tape_readout() const;
	void draw_tape() const;
	track_intent track_intent_at(int const Mods);
	bool track_gesture_on() const;
	void update_track_intent();
	void track_press(track_intent const &Intent);
	void turntable_press(track_intent const &Intent);
	track_intent turntable_intent(glm::dvec3 const &Ground, bool const Shift);
	void draw_track_intent() const;
	editor_track::snap_target snap_free_end(glm::dvec3 const &Near, glm::vec2 const &Screen, TTrack const *Self, int const Category, std::vector<TTrack const *> const &Exclude) const;
	void draw_free_ends(TTrack const *Self, int const Category, std::span<TTrack const *const> const Exclude) const;
	// the free ends of the rail tracks around the camera, looked for again after an edit or once the camera leaves the place
	struct free_end_cache
	{
		int edits{-1};
		glm::dvec3 centre{0.0};
		double reach{0.0};
		std::vector<glm::dvec3> points;
	};
	mutable free_end_cache m_free_end_cache; // NOSONAR: touched by the UI thread only (the fitter threads work on copies)
	std::vector<glm::dvec3> const &free_end_points(glm::dvec3 const &Centre, double const Reach) const;
	struct point_drag
	{
		bool active{false};
		bool moved{false};
		glm::vec2 from{0.f};
		double height{0.0};
		std::size_t step{0};
	};
	point_drag m_point_drag;
	struct handle_drag
	{
		bool active{false};
		bool moved{false};
		glm::vec2 from{0.f};
		double height{0.0};
		glm::dvec3 offset{0.0};
		glm::dvec3 position{0.0};
	};
	handle_drag m_handle_drag;
	void handle_drag_start(glm::dvec3 const &Anchor);
	// Ground: the handle goes onto the ground, at the height of the ballast of the track, unless Shift is held
	bool handle_drag_step(glm::dvec3 &Position, TTrack const *Ground = nullptr);
	void point_drag_start(editor_track::point_ref const &Point);
	void point_drag_update();
	void point_drag_finish();
	bool route_hit(int &Vertex, int &Grip) const;
	int straight_handle_hit();
	bool switch_reach(glm::dvec3 const &Ground, glm::dvec3 &Point);
	glm::dvec3 cursor_ground() const;
	glm::dvec3 cursor_level(double const Height) const;
	glm::dvec3 cursor_terrain(double const Height) const;
	double bed_height(glm::dvec3 const &Point, glm::dvec2 const &Direction, TTrack const *Style) const;
	double nearby_ground(glm::dvec3 const &Point) const;
	static std::pair<double, double> trackbed(TTrack const *Style);
	std::vector<double> bed_heights(std::vector<glm::dvec3> const &Points, std::vector<glm::dvec2> const &Directions, TTrack const *Style) const;
	void follow_ground(std::vector<segment_data> &Pieces, double const Height0, double const Grade0, double const Height1, double const Grade1, TTrack const *Style) const;
	ground_follow::grading laying_grading(TTrack const *Style) const;
	// the grade lines of the tracks shown while they're laid are fitted on a thread of their own, not to hold up the frames
	mutable ground_follow::fitter m_fitter; // NOSONAR: touched by the UI thread only (the fitter threads work on copies)
	mutable bool m_follow_preview{false}; // NOSONAR: touched by the UI thread only (the fitter threads work on copies)
	glm::dvec3 lay_bed(glm::dvec3 const &Point, click_heights::source *Source = nullptr) const;
	std::optional<glm::dvec3> m_cursor_override;
	// menu of the path a click of the right mouse button lands on
	struct track_context
	{
		track_hover target;
		std::chrono::steady_clock::time_point pressed;
		glm::vec3 angle{0.f};
		glm::vec2 mouse{0.f};
		bool armed{false};
		bool pending{false};
	};
	track_context m_track_context;
	void track_context_press();
	void track_context_release();
	void render_track_context();
	void split_track_at(TTrack &Track, glm::dvec3 const &Point, bool const gradeBreak);
	void focus_track(TTrack &Track, int const Path, glm::dvec3 const &Point) override;
	// the camera flies over Duration seconds to the place Distance back from the target along Look, looking along it
	void fly_to(glm::dvec3 const &Target, glm::dvec3 const &Look, double const Distance, double const Duration = 0.6) override;
	// paths found by their names
	struct track_search
	{
		std::array<char, 64> text{};
		std::string searched;
		std::vector<TTrack *> found;
		std::size_t total{0};
		bool focus{false};
	};
	track_search m_track_search;
	void render_track_search();
	// paths selected together: Shift+LMB adds or takes one out, Shift+drag adds those in the box
	std::vector<TTrack *> m_track_set;
	struct track_box
	{
		bool active{false};
		bool replace{false}; // the tracks in the box become the selection, else they join it
		glm::vec2 from{0.f};
		glm::vec2 to{0.f};
		TTrack *hovered{nullptr};
	};
	track_box m_track_box;
	// which tracks a box or the spread along the joins takes into the selection: switches, plain straights, plain curves
	struct track_filter
	{
		bool switches{true};
		bool straights{true};
		bool curves{true};
		bool all() const { return switches && straights && curves; }
	};
	track_filter m_track_filter;
	bool track_filter_takes(TTrack const &Track) const;
	void render_track_filter_ui();
	// the plain tracks joined to the selected ones up to the switches on both sides. returns: false with no plain track selected
	bool select_between_switches(std::vector<TTrack *> const &Tracks);
	// the curve of the selected plain tracks and the size of the selected switches, roughly, with the speed of the switch from it
	void render_track_geometry(std::vector<TTrack *> const &Tracks);
	// the template of the catalogue a switch is of: the one it was laid by, or the nearest to its measured shape
	struct switch_reading
	{
		std::string name; // empty: none near enough
		double radius{0.0}; // [m] of the diverging path, measured where no template is near
		double ratio{0.0};
		bool measured{false}; // no template known for it, the nearest one by its shape
	};
	switch_reading read_switch(TTrack &Switch);
	// the speed of the diverging path of the switches set as their radius allows, in one step of the undo. returns: the switches
	// changed
	std::size_t switch_speeds_from_radius(std::vector<TTrack *> const &Switches);
	bool set_speed_from_radius(TTrack &Switch);
	void selftest_geometry(std::vector<TTrack *> const &Tracks);
	glm::mat4 m_track_set_gizmo{1.0f};
	bool m_track_set_using{false};
	glm::dvec3 m_track_set_pivot{0.0};
	std::vector<std::pair<TTrack *, std::vector<editor_track::joint>>> m_track_set_joints;
	bool in_track_set(TTrack const *Track) const;
	// the track is selected: alone or in the set
	bool track_selected(TTrack const *Track) const;
	// a click in the view: the track under the cursor becomes the selection, or nothing
	void track_click_select(TTrack *Hovered);
	bool track_set_begin(bool const Rotate);
	void track_set_turn(double const Angle);
	void track_set_move(glm::dvec3 const &Offset);
	void track_set_end();
	glm::dvec3 track_set_centre() const;
	void track_set_toggle(TTrack &Track);
	void track_set_prune();
	void start_track_box(bool const Replace = false);
	void finish_track_box();
	void draw_track_set() const;
	void render_track_set_ui();
	void render_track_set_gizmo();
	struct track_set_removal;
	void track_set_delete();
	struct track_spread
	{
		int stop{0};
		bool same_rails{false};
		bool same_bed{false};
		bool same_speed{false};
		float reach{0.f};
		TTrack const *from{nullptr};
		int signature{-1};
		std::vector<TTrack *> preview;
		double length{0.0};
	};
	mutable track_spread m_spread; // NOSONAR: touched by the UI thread only (the fitter threads work on copies)
	std::vector<TTrack *> track_spread_from(TTrack &Start) const;
	std::span<TTrack *const> track_spread_preview(TTrack &Start) const;
	void track_spread_apply(TTrack &Start);
	void track_set_grow();
	void render_track_spread_ui();
	void draw_track_spread() const;
	// the properties of the selected tracks in the inspector, one sheet for one track and for many; see editormodetrackprops.cpp
	// the set when there's one, the selected track otherwise
	std::vector<TTrack *> selected_tracks();
	void select_tracks(std::vector<TTrack *> const &Tracks);
	// selects the tracks of the route between the two of Tracks farthest apart, through the switches between them: a stretch of a
	// line marked by its first and its last track. returns: false when no route joins them, told in the status
	bool select_route_between(std::vector<TTrack *> const &Tracks);
	// changes each track which can be changed, in one step of the undo; false from Change: the track stays as it was
	std::size_t tracks_apply(std::vector<TTrack *> const &Tracks, std::function<bool(TTrack &)> const &Change, bool const Rebuild, char const *What);
	// the model of the timbers, with the fastenings where it has them, set on all the switches and crossings of the scenery, in one
	// step of the undo; empty: the one of eu07.ini. returns: the tracks changed
	std::size_t set_switch_timbers(std::string const &Model);
	int track_property_index(std::string_view const Key) const;
	std::size_t track_property_apply(int const Property, std::vector<TTrack *> const &Tracks, std::string const &Text);
	void track_field_finish();
	void track_field_settle();
	void track_textures_scan();
	// a texture in use, offered first in the picker
	struct texture_use
	{
		material_handle material{null_handle}; // null: its image is read by the name
		std::string name;
		int count{0}; // shown on its tile, 0: nothing
		std::string note; // what's said of it above the tiles
	};
	// what the picker of a texture offers besides every texture of the folder
	struct texture_offer
	{
		char const *title; // the heading of the ones in use
		std::function<std::vector<texture_use>()> used; // gathered when the picker opens
		char const *none; // the entry for no texture, nullptr: there's none
		char const *none_name; // the name that entry gives
	};
	// every texture and material under the folder of the textures, read on the first use of the picker
	void textures_index();
	// the picker of a texture, in an open combo. returns: true when one is chosen, its name in Chosen
	bool texture_picker(texture_offer const &Offer, std::string const &Current, bool const Mixed, std::string &Chosen);
	// the same, of a texture of the rails (Kind 0) or of the trackbed (1)
	bool track_texture_picker(int const Kind, std::string const &Current, bool const Mixed, std::string &Chosen);
	// image of the texture of the name, 0 while there's none
	std::uint64_t texture_image(std::vector<texture_use> const &Used, std::string const &Name);
	std::uint64_t track_texture_image(int const Kind, std::string const &Name);
	// a field of a texture: its image and its name, a click opens the picker, a material of the texture browser can be dropped on it.
	// returns: true when another one was chosen, in Value
	bool texture_field(char const *Label, float const Width, std::string &Value, texture_offer const &Offer);
	// the same, for a name kept in a buffer
	bool texture_field(char const *Label, float const Width, char *Buffer, std::size_t const Size, texture_offer const &Offer);
	// the textures of the roads and junctions of the scenery
	std::vector<texture_use> road_textures_used() const;
	// the textures of the palette and of the water of the terrain; None: the entry for no texture of its own, nullptr: there's none
	texture_offer terrain_texture_offer(char const *None);
	void render_track_properties(std::vector<TTrack *> const &Tracks);
	void render_track_set_header(std::vector<TTrack *> const &Tracks);
	void render_track_select_tools(std::vector<TTrack *> const &Tracks);
	void render_track_style(std::vector<TTrack *> const &Tracks);
	void copy_track_style(TTrack const &Track);
	std::size_t paste_track_style(std::vector<TTrack *> const &Tracks);
	// which groups of the properties are pasted or put on the tracks by a preset, in the order of the groups of editormodetrackprops.cpp
	using track_groups = std::array<bool, 13>;
	// the values of the properties of the chosen groups put on the tracks, in one step of the undo. returns: the number of the
	// tracks changed, none when no value is of the chosen groups
	std::optional<std::size_t> apply_track_values(std::vector<std::pair<std::string, std::string>> const &Values, track_groups const &Groups, std::vector<TTrack *> const &Tracks, char const *What);
	// presets of the properties of the tracks (editorTrackPresets), made from a track and put on the selected ones
	void render_track_presets(std::vector<TTrack *> const &Tracks);
	void render_track_presets_menu();
	std::size_t apply_track_preset(int const Id, std::vector<TTrack *> const &Tracks);
	std::vector<TTrack *> similar_tracks(int const Property, std::span<TTrack *const> const Tracks) const;
	// values of the properties over the selected tracks, each with the number of the tracks having it
	struct track_values
	{
		std::size_t signature{0};
		int generation{0};
		int generation_seen{-1};
		std::size_t history{0};
		int frame{-100};
		std::vector<std::vector<std::pair<std::string, int>>> values;
		std::vector<std::size_t> applies;
		std::size_t unsaved{0}; // of the tracks, changed since the file was written
	};
	track_values m_track_values;
	// how the last value given in the sheet went: on how many tracks, and why not on the others
	struct track_outcome
	{
		int property{-1};
		std::string text;
		bool refused{false}; // some tracks couldn't take it
		std::size_t signature{0}; // of the tracks it was given to
		std::size_t history{0};
		double time{0.0};
	};
	track_outcome m_track_outcome;
	// the lines under the rows of the sheet
	struct track_note
	{
		enum class kind
		{
			typing,
			done,
			refused
		};
		int property{-1};
		std::string text;
		kind type{kind::done};
	};
	std::vector<track_note> m_track_notes;
	// the field being typed in, with the tracks it was started on
	struct track_field
	{
		int property{-1};
		std::vector<TTrack *> tracks;
		std::array<char, 256> text{};
		std::string initial;
		int frame{0};
	};
	track_field m_track_field;
	std::array<std::vector<texture_use>, 2> m_track_textures; // of the rails, of the trackbed
	std::vector<texture_use> m_texture_used; // the ones in use the open picker offers
	std::array<char, 128> m_texture_filter{};
	struct texture_index_entry
	{
		std::string name; // as the materials are named: relative to the folder of the textures, without the extension
		std::string lowered;
		bool material{false}; // there's a .mat file of the name
	};
	std::vector<texture_index_entry> m_texture_index; // sorted by the name
	bool m_texture_indexed{false};
	std::string m_texture_hovered; // the tile under the mouse in the picker, shown large above them
	// properties taken from a track, to be set on the selected ones
	struct track_style
	{
		std::string from;
		std::vector<std::pair<std::string, std::string>> values;
		// ticked at first by their groups: speed, environment, overhead line, track circuits, rails, trackbed, its shape, sleepers, ride and
		// sound, frogs, sleeper placement, texture blending, gauge (not by default: the gauge of the track pasted onto stays)
		track_groups groups{false, false, false, false, true, true, true, true, false, true, true, true, false};
		std::map<std::string, bool, std::less<>> ticks; // changed by hand, by the keys of the properties
		bool picking{false}; // the next click on a track in the view takes its properties
		bool reveal{false};  // its section of the inspector opens, a track having been taken
	};
	track_style m_track_style;
	// a property of the track taken which the selected ones have otherwise
	struct track_style_line
	{
		int property{-1};
		std::string now;       // as the selected tracks have it, or how many values they have
		std::string taken;     // as the track taken has it
		std::size_t differ{0}; // of the selected tracks, the ones it changes
	};
	std::vector<track_style_line> track_style_lines(std::vector<TTrack *> const &Tracks) const;
	bool track_style_takes(std::string const &Key) const;
	struct track_presets_panel
	{
		int selected{0}; // id of the preset chosen in the inspector
		int nameid{0}; // the preset whose name is in the field
		std::array<char, 128> name{};
	};
	track_presets_panel m_track_presets;
	std::vector<std::vector<TTrack *>> m_track_similar;
	TTrack const *m_track_list_hover{nullptr}; // in the list of the selected tracks
	int m_track_list_hover_frame{-1};
	using template_item = ::template_item;
	using standing_template = ::standing_template;
	// includes of the templates whose file names the test accepts, with the location in p2..p4 and the rotation in p5
	std::vector<standing_template> standing_templates(std::function<bool(std::string const &)> const &Accept) const override;
	struct switch_drive
	{
		standing_template standing;
		int family{-1}; // -1: a drive not described for the editor, e.g. of Rainsted; it can be replaced, not turned over or moved
		int index{-1};
	};
	std::optional<switch_drive> find_switch_drive(TTrack const &Switch, bool Wait = true);
	// the drives standing in the scenery by the switch each is set to, read from the files once a frame for all the switches
	std::map<std::string, switch_drive, std::less<>> const &switch_drives_standing(bool Wait = true);
	struct drives_standing
	{
		std::map<std::string, switch_drive, std::less<>> by_switch;
		int frame{-1};
		int revision{-1}; // of the drives scanned
		std::size_t instances{0};
		std::size_t steps{0}; // of the history
	};
	std::optional<drives_standing> m_drives_standing; // emptied when an include changes
	std::string missing_drive_variant(int const Family, bool const Rightswitch, bool const Driveright) const;
	bool replace_switch_drive(TTrack const &Switch, int Family, bool Flip);
	void apply_switch_drive_choice(TTrack &Switch);
	void switch_drive_captured(TTrack const &Track);
	void switch_drives_committed(std::span<TTrack *const> const Tracks);
	// the drives of the switches deleted go with them, in the step of the undo history the deletion made last
	void drives_deleted(std::span<TTrack *const> const Switches);
	// the file of a drive not described for the editor throwing one of the switches, empty when there's none; also one the editor
	// kept beside a drive described for it
	std::string undescribed_drive(std::span<TTrack *const> const Switches);
	// the drives of all the switches of the scenery set at the tips of their blades, the ones the earlier versions of the editor set at the
	// joint before them too: once, as the scenery is opened, with no step of the undo history; how many moved
	std::size_t drives_to_blade_tips();
	bool m_drives_checked{false};
	// the file of each variant of the drives scanned: its family and its index in the family
	std::map<std::string, std::pair<int, int>, std::less<>> drive_variants() const;
	// the switches a template of a drive throws, by what follows its first parameter in their names: "" for a variant described for the
	// editor, and for any other template whose switch events throw the track named by its first parameter, as the drives of Rainsted do;
	// "a".."d" for one of a double switch, whose switches are named <name>a..<name>d. none for a template which isn't a drive. the ones not
	// described for the editor have no family (-1)
	std::vector<std::string> const &drive_switches(std::string const &File, std::map<std::string, std::pair<int, int>, std::less<>> const &Variants);
	switch_drives::template_switches m_drive_templates; // read once for each file, again when the templates change
	// a drive set to a switch the scenery hasn't got: left by a switch deleted or renamed by hand or in an earlier editor, its events
	// throw nothing
	struct stray_drive
	{
		scene::instance_handle instance{0};
		std::vector<std::string> switches; // the names of the switches it throws, as its include gives them
		std::string name; // of the switches missing from them
		std::string file;
		glm::dvec3 location{0.0};
	};
	// all the drives standing in the scenery, read from the files once while no include comes or goes
	struct drives_named
	{
		std::vector<stray_drive> drives;
		int revision{-1}; // of the drives scanned
		std::size_t instances{0};
	};
	std::optional<drives_named> m_drives_named;
	// the drives whose switch isn't in the scenery, for the list in the switch tool and the marks in the view: told again after a step
	// made, undone or redone, a track added or taken away, and at least once a second (a big scenery has too many tracks for each frame)
	struct drives_stray
	{
		std::vector<stray_drive> drives;
		std::optional<double> time; // [s] of the ui when told; none: to be told again
		std::size_t history{0}; // the revision of the undo history
		std::size_t tracks{0}; // in the scenery when told
	};
	drives_stray m_drives_stray;
	// the include of a drive or a template changed: what's kept of the drives standing is read again
	void drives_changed();
	// the drives whose switch isn't in the scenery, checked against the tracks again as drives_stray tells; Wait checks them now. the
	// list holds until the next call
	std::vector<stray_drive> const &stray_drives(bool Wait = false);
	void render_stray_drives();
	void draw_stray_drives();
	scene::layer_handle output_layer(std::string const &Part) override;
	// places them in the active layer or the given one, as one step of the undo. returns: how many were placed
	std::size_t place_templates(std::vector<template_item> const &Items, std::string &Error, scene::layer_handle Layer = scene::layer_handle{}) override;
	// moves them, as one step of the undo
	std::size_t move_templates(std::vector<std::pair<standing_template, template_item>> const &Moves) override;
	// takes them out, as one step of the undo
	std::size_t remove_templates(std::vector<scene::instance_handle> const &Instances) override;
	bool standing_signals(std::vector<standing_signal> &Signals, bool const Wait) override;
	std::size_t signal_batch(signal_changes const &Changes, std::vector<std::pair<TTrack *, editor_track::state>> States, std::vector<TTrack *> Created, std::string &Error) override;
	std::string signal_templates_missing(std::vector<signal_order> const &Orders) override;
	bool signal_heads(std::vector<signal_head> &Heads, bool const Wait) override;
	std::string signal_mount(std::string const &Kind, std::string const &File) override;
	std::size_t signal_reattach(std::vector<scene::instance_handle> const &Instances) override;
	void select_signal(scene::instance_handle const Instance) override;
	void render_signal_templates(std::vector<std::string> const &Kinds) override;

	struct signal_template
	{
		std::string file;
		std::string name;
		std::string description;
		std::string kind;
		std::string mount;
		std::string lamps;
		std::string lean;
		std::string read;
		int parameters{0};
		bool plate{false};
		bool linked{false};
		bool placed{false}; // takes whether it is an entry or an exit signal, the parameter kPlaceParameter
		std::vector<int> speeds;
		int aspects{0}; // of a block signal, 3 or 4
		int arms{0}; // of a semaphore, 1 or 2, from its description
		// m, of the zero of its model over the rail heads, from its description: where it stands by default
		double height{0.0};
		// m, how deep its model reaches under its zero, from its description: none, it isn't put on the ground
		std::optional<double> depth;
		// the aspects its description lists, by name (Sr1, Od2...) with the event giving each; empty for a template not described so
		std::vector<std::pair<std::string, std::string>> aspect_events;
		// of a warning disc: its event for each speed class of the signal after it, stop, vmax, 100, 60, 40
		std::vector<std::pair<std::string, std::string>> repeats;
	};
	// an indicator to put on a signal, a template described as one
	struct indicator_template
	{
		std::string file;
		std::string name;
		std::string description;
		std::string sign;
		std::string place; // "head": under the lights of the signal, one under another; "foot": by its foot, the place in its model
		std::vector<std::pair<std::string, std::string>> events;
	};
	struct signal_spot
	{
		TTrack *track{nullptr};
		int path{0};
		glm::dvec3 axis{0.0};
		glm::dvec2 travel{0.0, 1.0};
		int side{1};
		int list{2};
		double offset{0.0};
		glm::dvec3 position{0.0};
		double yaw{0.0};
		// the path and its list that read the signal: the track it stands by, or past the frog of a switch the track joined to the end
		// of its path, which only the trains of that path run on
		TTrack *reader{nullptr};
		int reader_list{2};
	};
	struct signal_standing
	{
		standing_template include;
		int kind{-1};
		std::string name;
		std::string read;
		TTrack *track{nullptr};
		int list{0};
		// every path and list having the read, the first of them in track and list
		std::vector<std::pair<TTrack *, int>> reads;
		// the indicators put on it: named after it, at its foot, the highest first
		std::vector<standing_template> indicators;
	};
	struct signal_tool
	{
		std::vector<signal_template> templates;
		std::vector<indicator_template> indicators;
		// the places of the templates and the indicators by their files, for the many includes of a big scenery looked up by the file
		std::unordered_map<std::string, std::size_t, transparent_string_hash, std::equal_to<>> template_at;
		std::unordered_map<std::string, std::size_t, transparent_string_hash, std::equal_to<>> indicator_at;
		int revision{-1};
		int kind{0};
		std::array<int, 8> chosen{-1, -1, -1, -1, -1, -1, -1, -1};
		bool armed{false}; // a click by a track places the chosen template
		std::array<char, 64> filter{};
		std::array<char, 64> name{"A"};
		std::array<char, 64> plate{};
		std::array<char, 3> plate_index{}; // the speed index of the drawn plate, "4" or "12" for 1/2
		bool plate_m{false}; // the drawn plate gets the "m" of a signal giving shunting signals too
		std::array<char, 64> linked{"none"};
		int place{0}; // of the main signal placed next: 0 not told, 1 an entry one, 2 an exit one
		float height{0.0f};
		bool placing{false};
		signal_spot press;
		signal_spot press_raw; // where the press was, before it went to a round distance to the switch ahead
		glm::vec2 pressed{0.f};
		int facing{0};
		std::vector<signal_standing> standing;
		std::size_t standing_history{static_cast<std::size_t>(-1)};
		double standing_time{-1.0};
		int hover{-1};
		scene::instance_handle selected{0};
		bool moving{false};
		glm::dvec2 grab{0.0};
		signal_spot home;
		bool home_valid{false};
		signal_spot moved;
		bool moved_valid{false};
		// a click on a track gives the read of the signal selected to it
		bool picking_read{false};
		// the entry of the selected signal into the gauge of the paths around it, measured again as the history or the selection changes
		struct
		{
			scene::instance_handle instance{0};
			std::size_t history{static_cast<std::size_t>(-1)};
			glm::dvec3 location{0.0}; // of the signal, which follows a dragged track without a new step of the history
			gauge_tool::gauge_hit hit;
		} gauge;
		// the signal the gizmo has taken: as it stood then, the frame of its models, the serial of the last step of the
		// history before the one of the gizmo and the directives of its indicators
		struct
		{
			scene::instance_handle instance{0};
			signal_standing from;
			glm::dmat3 frame{1.0};
			std::uint64_t history{0};
			std::vector<std::pair<scene::instance_handle, std::string>> directives;
		} gizmo;
		std::string status;
	};
	signal_tool m_signal;
	// the way from the spot of a signal along its track to the switch the trains it faces come to first
	track_trace::danger signal_danger(signal_spot const &Spot) const;
	// the spot moved along its track to a round distance to the switch ahead, 50 m, 100 m..., when it's that near one; Alt leaves it
	void signal_snap(signal_spot &Spot, signal_template const &Template) const;
	// of the selected signal: the spot it stands at and the way to the switch ahead of it, kept until it or the history changes
	struct signal_metre
	{
		scene::instance_handle instance{0};
		std::size_t history{static_cast<std::size_t>(-1)};
		glm::dvec3 location{0.0};
		double yaw{0.0};
		bool valid{false};
		signal_spot spot;
		track_trace::danger danger;
	};
	mutable signal_metre m_signal_metre; // NOSONAR: touched by the UI thread only (the fitter threads work on copies)
	signal_metre const &signal_metre_of(signal_standing const &Standing) const;
	bool signal_scan(bool Wait = true);
	signal_template const *signal_current() const;
	signal_template const *signal_armed() const;
	signal_template const *signal_template_of(std::string const &File) const;
	// the template it is placed by: the one of its file if that is of its kind, else the one chosen for its kind. returns: nullptr if none
	signal_template const *signal_template_for(signal_order const &Order) const;
	bool signal_spot_at(TTrack &Track, int const Path, glm::dvec3 const &Point, glm::dvec3 const &Cursor, int const Facing, int const Side, signal_template const &Template, signal_spot &Spot) const;
	void signal_refresh(bool const Force = false);
	// the signals standing, read by the tracks as they are now, the templates as found so far
	std::vector<signal_standing> signal_standing_now() const;
	int signal_hit() const;
	void signal_press(track_intent const &Intent);
	void signal_release();
	bool signal_place(signal_spot const &Spot, signal_template const &Template);
	void signal_move_update();
	// Moved: the signal moved from its track, the nearest track takes it if that's nearer by more than a little
	bool signal_standing_spot(signal_standing const &Standing, signal_spot &Spot, bool const Moved = false) const;
	bool signal_drop_at(signal_standing const &Standing, TTrack &Track, int const Path, glm::dvec3 const &Point, int const Side, signal_spot &Spot) const;
	bool signal_move_to(signal_standing const &Standing, signal_spot const &Spot, char const *Read, char const *Unread);
	indicator_template const *indicator_template_of(std::string const &File) const;
	// the indicator put on the signal, named after it: under its lights below the ones there, or at its foot. returns: false if it can't be
	bool signal_indicator_add(signal_standing const &Standing, indicator_template const &Indicator);
	bool signal_indicator_remove(scene::instance_handle const Indicator);
	// the indicators under the lights of the signal at Upper and Lower in its list, the highest first, swapped: each takes the place of the other
	bool signal_indicators_swap(signal_standing const &Standing, std::size_t const Upper, std::size_t const Lower);
	// the signal set the distance from the axis of its track in the plan and its height, raised over where it stands by default (over the rail heads, on a gantry), unless none
	bool signal_set_across(signal_standing const &Standing, std::optional<double> const Offset, std::optional<double> const Height);
	// the distance from the axis and the height over where it stands by default From has, carried to To, a spot of the same signal
	// along its track: a signal set across or raised by hand keeps it as it is dragged or snapped
	void signal_carry(signal_spot const &From, signal_spot &To, signal_template const &Template) const;
	// the height of the zero of the model of a signal at Position by the track of the axis at Axis, as it stands by default: as far over
	// the rail heads as its description gives, lower only where its bottom would hang over the ground; a gantry as high over the rails
	// as chosen
	double signal_default_height(signal_template const &Template, glm::dvec3 const &Axis, glm::dvec3 const &Position) const;
	// how much higher the default height of To is than of From at Position by the track of the axis at Axis: what a signal given the
	// template To in place of From goes up by, to stand as raised as it was
	double signal_default_change(signal_template const &From, signal_template const &To, glm::dvec3 const &Axis, glm::dvec3 const &Position) const;
	// the indicators of the signal moved after it to the place and the frame it has now, at the same place by it as they were, the
	// directives they had going to Directives
	void signal_indicators_follow(signal_standing const &Standing, glm::dmat3 const &Before, std::vector<std::pair<scene::instance_handle, std::string>> &Directives);
	bool render_signal_indicators(signal_standing const &Found);
	// the indicators put on the signal named Name standing at Location, as the scenery has them now, the highest first: the list of
	// the tool is kept up only while the tool is open
	std::vector<standing_template> signal_indicators_of(std::string const &Name, glm::dvec3 const &Location) const;
	// the indicators of the signal named Before at Location named After it, the directives they had going to Directives once each
	void signal_indicators_renamed(std::string const &Before, std::string_view const After, glm::dvec3 const &Location, std::vector<std::pair<scene::instance_handle, std::string>> &Directives);
	// the directives of more includes taken back by the step: one of a single include is made one of them
	void history_add_directives(EditorSnapshot &Step, std::vector<std::pair<scene::instance_handle, std::string>> const &Directives) const;
	// the signal of the selected include taken by the gizmo: its indicators go with it, and once it's let go it is moved as a drag of
	// the signal tool moves it, read by the path it stands by then, out of the gauge, as one step of the history
	void signal_gizmo_begin();
	void signal_gizmo_step();
	void signal_gizmo_end();
	// the height of the lowest lamp of the signal in the world, from the geometry of its lamps; 0 when it has none
	double signal_lowest_lamp(scene::instance_handle const Instance) const;
	// the deepest entry of the models of the signal into the gauge of the paths around it
	gauge_tool::gauge_hit signal_gauge(scene::instance_handle const Instance);
	// the signal just placed or moved, at Local in its file, taken across away from the axis of each path whose gauge it enters, a few
	// times at most, its directive changed with it. returns: the way it went, metres, and in Hit the entry it still makes
	double signal_off_gauge(scene::instance_handle const Instance, std::string const &File, std::vector<std::string> &Values, glm::dvec3 Local, gauge_tool::gauge_hit &Hit);
	// a sentence more to the status about it, none when the signal kept out of the gauge where it was put
	void signal_gauge_note(std::string &Status, double const Shift, gauge_tool::gauge_hit const &Hit, bool const Gantry) const;
	bool signal_flip(scene::instance_handle const Instance);
	bool signal_turn(scene::instance_handle const Instance);
	bool signal_swap(scene::instance_handle const Instance, std::string const &File);
	// the signal set to the aspect in the editor, as its event sets it in the game: only how it looks, nothing saved
	bool signal_show_aspect(scene::instance_handle const Instance, std::string const &Aspect, std::string const &Event);
	// the signal as the tools outside the signalling take it
	standing_signal atp_signal(signal_standing const &Standing) const;
	signal_standing const *signal_standing_of(scene::instance_handle const Instance) const;
	bool signal_delete(scene::instance_handle const Instance);
	void signal_detach_events(std::string const &Read, std::vector<std::pair<TTrack *, editor_track::state>> &States) const;
	// a track split in two: the reads of the signals placed since the scenery was opened, not bound yet, go to the piece by the signal
	void signal_split(TTrack &Original, TTrack &Created);
	// the list of a path the trains the signal faces read it from, as they run by the point of the path nearest to it
	int signal_read_list(signal_standing const &Standing, TTrack const &Track, int const Path) const;
	// the read of the signal in exactly these lists of these paths, as one step taken back by Ctrl+Z
	bool signal_read_set(signal_standing const &Standing, std::vector<std::pair<TTrack *, int>> const &Reads);
	// a click on a track while picking the path that reads the selected signal: its read goes there, or one more there with Add,
	// or off it with Add when it's there already
	bool signal_read_pick(TTrack &Track, int const Path, bool const Add);
	std::string signal_read_label(TTrack const &Track, int const Path, bool const Add) const;
	void signal_renamed(std::string const &Before, std::string const &After, EditorSnapshot &Snapshot) const;
	// the plate a signal of this name gets when none is picked: one drawn by python/local/signal_plate.py with the given style
	// ("look=toned", with "&index=12" and "&m=1" when it has them), or none for a name it can't carry
	static std::string signal_plate(std::string const &Name, std::string const &Style);
	// true for a plate signal_plate() gives, of any name and look
	static bool signal_plate_drawn(std::string_view Plate);
	static bool signal_plate_blank(std::string const &Name, std::string const &Plate);
	static std::string signal_plate_text(std::string const &Name);
	// what a drawn plate is drawn with but its name, kept through a rename; for one not drawn the look set in the editor
	static std::string signal_plate_style(std::string const &Plate);
	void signal_select(scene::instance_handle const Instance);
	std::string signal_next_name(std::string const &Name) const;
	void render_signal_ui();
	// More settings of the signals: the plate and the link of the one placed next, and the settings all the next ones take
	void render_signal_own_settings(signal_template const *Armed);
	// the fields of the plate of the signal placed next; true while a texture is typed or the one typed isn't there
	bool render_signal_plate_fields();
	void render_signal_defaults(signal_template const *Armed);
	void render_signal_palette();
	void render_signal_selected();
	// the paths reading the signal, each turned the other way or removed, a path picked or the one the editor gives. returns: true when they changed
	bool render_signal_reads(signal_standing const &Found);
	// of the signal selected: its template and another one for it, the aspects it can be set to; true when it got another one
	bool render_signal_template(signal_standing const &Found, signal_template const &Item);
	// the list of the templates the signal can take instead, Across those of another mount too: the file picked, empty for none
	std::string signal_swap_combo(signal_template const &Item, bool const Across) const;
	void render_signal_aspects(signal_standing const &Found, signal_template const &Item);
	void draw_signal_overlay() const;
	std::string signal_intent_label(signal_template const &Template, signal_spot const &Spot) const;
	std::string signal_variant(signal_template const &Template, signal_spot const &Spot) const;
	// the indicator or the signal the include of the file is described as, none for one not described as such
	static std::optional<indicator_template> indicator_template_read(std::string const &File);
	static std::optional<signal_template> signal_template_read(std::string const &File);
	// all the templates and the indicators found, read to the lists of the tool
	void signal_templates_read();
	// of the templates of the kind: the one of the file, else one of the tile with the most variants; -1 for none
	int signal_template_chosen(int const Kind, std::string_view const File) const;
	using track_states = std::vector<std::pair<TTrack *, editor_track::state>>;
	using include_directives = std::vector<std::pair<scene::instance_handle, std::string>>;
	// the event Read of the signal moved to Spot given to the path it stands by now, and in the paths picked by hand to read it; Before:
	// where it stood, none if by no track. the tracks changed go to States as they were
	void signal_move_reads(signal_standing const &Standing, signal_spot const &Spot, signal_spot const *Before, std::string const &Read, track_states &States) const;
	// the signal and its indicators taken up by a track aren't its any more
	void signal_let_go(scene::instance_handle const Instance, std::vector<standing_template> const &Indicators);
	// the move of the signal as one step of the history: its directive, the ones of its indicators and the tracks as they were
	void signal_move_step(scene::instance_handle const Instance, std::string Directive, include_directives const &Carried, std::string_view const Node, track_states States);
	// the place of an indicator to put under the lights of the signal of Models, the ones to stand under it moved down with the
	// directives they had going to Moved. returns: false if it is refused, told in the status
	bool signal_indicator_place(signal_standing const &Standing, indicator_template const &Indicator, std::vector<TAnimModel *> const &Models, glm::dvec3 &Location, include_directives &Moved);
	// the indicators under the lights from Place on, Heads the highest first, a place down each
	bool signal_indicators_down(std::vector<standing_template const *> const &Heads, std::size_t const Place, glm::dmat3 const &Frame, include_directives &Moved);
	// the indicator of the signal at Index in its list stands under the lights
	bool signal_indicator_head(signal_standing const &Found, std::size_t const Index) const;
	static void signal_indicator_tooltip(signal_standing const &Found, standing_template const &Mark, indicator_template const &Item);
	// the arrows of an indicator under the lights. returns: the index of the one it is to change places with, none if not clicked
	std::optional<std::size_t> render_signal_indicator_order(signal_standing const &Found, std::size_t const Index) const;
	// the list of the indicators to put on a signal: the one picked, nullptr for none
	indicator_template const *signal_indicator_combo() const;
	// what a step takes over from the tracks deleted, in editormodesignal.cpp
	struct orphan_record;
	struct orphan_takeover;
	// the signal reading the event of the name in small letters, nullptr if none; the signals are looked for once an event waits
	signal_standing const *orphan_reader(orphan_takeover &Takeover, std::string const &Name);
	// the list of Best the signal reads it from, Target if it can't stand by it; List: the one on the deleted track
	int orphan_read_list(signal_standing const &Standing, TTrack &Best, int const Path, int const List, int const Target) const;
	// the event of the deleted track Old given to the track lying in its place, Standing the signal reading it. returns: false if none lies there
	bool orphan_event_taken(orphan_takeover &Takeover, TTrack const &Old, std::string const &Name, int const List, signal_standing const *Standing) const;
	void orphan_events_taken(orphan_takeover &Takeover, orphan_record const &Record);
	static void orphan_circuits_taken(orphan_takeover &Takeover, orphan_record &Record, std::vector<TTrack *> const &Created);
	static std::string orphans_note(orphan_takeover const &Takeover, std::size_t const Deleted);
	// the signals to place with the event each is read by, none for one not read
	using signal_read_orders = std::vector<std::pair<signal_spot, std::string>>;
	// the step signal_batch() makes, in editormodesignal.cpp
	struct signal_batch_step;
	// the signals ordered as templates to place; Error: the kind of the first one with no template, none after it
	void signal_batch_orders(std::vector<signal_order> const &Orders, std::vector<template_item> &Items, signal_read_orders &Reads, std::string &Error) const;
	// the plate and the link in Values changed with the name of the signal, Named: the one it had, in small letters
	static void signal_rename_values(signal_template const &Item, signal_rename const &Rename, std::string const &Named, std::vector<std::string> &Values);
	// Temporary: given a name of its own first, else the one it is to have, its indicators with it
	void signal_batch_rename(signal_rename const &Rename, bool const Temporary, signal_batch_step &Batch);
	void signal_batch_indicators(signal_standing const &Standing, std::string_view const Name, signal_batch_step &Batch);
	void signal_batch_values(scene::instance_handle const Instance, std::vector<std::string> const &Values, signal_batch_step &Batch);
	void signal_batch_file(scene::instance_handle const Instance, std::string const &Wanted, signal_batch_step &Batch);
	// the values of a signal of the template Item for the template Variant put in its place, Stood: it stands by a track at Spot
	std::vector<std::string> signal_values_for(signal_template const &Item, signal_template const &Variant, std::vector<std::string> const &Values, bool const Stood, signal_spot const &Spot) const;
	// the read of the signal of the include taken off the tracks
	void signal_batch_detach(scene::instance_handle const Instance, signal_template const &Item, signal_batch_step &Batch) const;
	void signal_batch_remove(scene::instance_handle const Instance, signal_batch_step &Batch, std::vector<scene::instance_handle> &Removed) const;
	// the templates placed out of the history. returns: their includes, none if they can't be, the reads then gone too
	std::vector<scene::instance_handle> signal_batch_place(std::vector<template_item> const &Items, signal_read_orders &Reads, std::string &Error);
	static void signal_batch_read(signal_spot const &Spot, std::string const &Read, signal_batch_step &Batch);
	void signal_batch_push(signal_batch_step &Batch, std::vector<scene::instance_handle> const &Instances, std::vector<TTrack *> Created);
	// the templates of the chosen kind which pass the filter, by the tile they go to, and the keys of the tiles
	void signal_palette_groups(std::string_view const Filter, std::vector<std::vector<int>> &Groups, std::vector<std::string> &Keys) const;
	static void signal_tile_tooltip(signal_template const &First, std::size_t const Count, bool const Armed);
	// the tile of the templates of the group, Shown: the one drawn on it
	void render_signal_tile(ImDrawList *Draw, ImVec2 const &Tile, std::vector<int> const &Group, bool const Chosen, signal_template const &Shown);
	std::string signal_read_told(signal_template const &Current) const;
	// the templates of the tile Key of the current one
	void render_signal_variants(signal_template const &Current, std::string_view const Key);
	static bool signal_has_substitute(signal_template const &Item);
	// of the templates of the tile with the arms and with the substitute signal or without, the one leaning as the current one and most
	// like it by its name; -1 for none
	int signal_like(signal_template const &Current, std::string_view const Key, int const Arms, bool const Substitute) const;
	// a semaphore of Count arms, Found taken for it
	void render_signal_arm(int const Count, int const Arms, int const Found);
	void render_signal_arms(signal_template const &Current, std::string_view const Key);
	// where it stands: from the axis of its track, along it to the switch ahead, in the table begun for them. returns: true when it was
	// moved, the table ended
	bool render_signal_metre(signal_standing const &Found, signal_metre const &Metre);
	bool render_signal_height(signal_standing const &Found, signal_metre const &Metre, signal_template const *Shape, bool const Gantry);
	// its entry into the gauge of the tracks around. returns: true when it was taken off it
	bool render_signal_gauge(signal_standing const &Found);
	// the path at Index of those reading the signal. returns: true when Reads, a copy of them all, was changed by its buttons
	static bool render_signal_read(signal_standing const &Found, std::size_t const Index, std::vector<std::pair<TTrack *, int>> &Reads);
	// the template the signals of the kind are placed with, and the list of the others of the kind
	void render_signal_kind(int const Kind);
	void render_signal_kind_list(int const Kind, int const Chosen);
	// draws over the view: the projection, the list and the marks of the signals, in editormodesignal.cpp
	struct signal_pen;
	void draw_signal_reads(signal_pen const &Pen, signal_standing const &Standing, bool const Selected) const;
	// the signal at Index of the ones standing
	void draw_signal_standing(signal_pen const &Pen, int const Index) const;
	void draw_signal_preview(signal_pen const &Pen, signal_spot const &Spot, ImU32 const Colour, bool const Read) const;
	// the signal placed, dragged, or placed by a click at the cursor
	void draw_signal_placing(signal_pen const &Pen) const;
	void draw_signal_gauge(signal_pen const &Pen) const;
	// the step taken back, or made again unless Undone, when it takes one call and stays as it is for the other way. returns: false for
	// a step of the tracks, the roads and the nodes, its includes restored already
	bool restore_whole_step(EditorSnapshot &snap, bool const Undone);
	void redo_delete(EditorSnapshot const &snap);
	// the parts of update(), in the order they are done
	// the drives of the switches go to the tips of their blades, the ones without their switches are told; once
	void check_drives_once();
	void tell_orphan_note();
	// the buttons of the mouse let go where the editor didn't see it
	void release_missed_buttons();
	// the routines of the fixed step, 50 Hz
	void fixed_step();
	// the selection is dropped with its layer, a changed include applied, the models let go destroyed
	void settle_selection();
	void retire_models();
	void draw_terrain_aids(double const Deltatime);
	// chunks of the terrain which came since put the imagery onto them
	void ground_arrivals();
	void draw_track_aids();
	void update_track_tab_tools();
	void update_track_followers();
	void update_cab_view();
	void switch_cab_view(bool const Shown);
	void tell_workspace();
	// what follows the start of the frame: the catenary, the bindings and the templates looked for in the background
	void prepare_scene();
	// draws over the view: the projection, the list and the ground asked about, in editormode.cpp
	struct terrain_pen;
	static ImU32 terrain_brush_colour(terrain_tool const Tool);
	void draw_terrain_brush(terrain_pen const &Pen, glm::dvec3 const &Centre) const;
	void draw_terrain_level(terrain_pen const &Pen, std::span<glm::dvec3 const> const circle, glm::dvec3 const &circleCentre) const;
	void draw_terrain_chunks(terrain_pen const &Pen, glm::dvec3 const &cursor, bool const hovering) const;
	void draw_terrain_chunk_label(terrain_pen const &Pen, glm::dvec3 const &cursor, heightmap::chunk_key const &key) const;
	void draw_terrain_water(terrain_pen const &Pen) const;
	void draw_paint_outline(terrain_pen const &Pen) const;
	void draw_grass_path(terrain_pen const &Pen) const;
	void draw_water_outline(terrain_pen const &Pen) const;
	// the settings of the orthophoto as edited in this frame, in editormode.cpp
	struct orthophoto_edit;
	static void render_orthophoto_layer(orthophoto_edit &Edit);
	void render_orthophoto_origin(orthophoto_edit &Edit);
	static void render_orthophoto_look(orthophoto_edit &Edit);
	void render_orthophoto_height(orthophoto_edit &Edit);
	static void render_orthophoto_picture(orthophoto_edit &Edit);
	static void render_orthophoto_year(orthophoto_edit &Edit);
	void render_orthophoto_cache(editor_orthophoto::statistics const &stats);
	// a click of a tool of the terrain on the ground at the place; Shift takes back
	void click_terrain_chunk(glm::dvec3 const &world, bool const Shift);
	void click_terrain_spacing(glm::dvec3 const &world);
	void click_terrain_outline(glm::dvec3 const &world, bool const Shift);
	void click_grass_path(glm::dvec3 const &world, bool const Shift);
	void click_terrain_water(glm::dvec3 const &world, bool const Shift);
	// the triangles of the ground chosen to be converted, and the palette of their materials, in editormode.cpp
	struct chosen_ground;
	struct ground_palette;
	static chosen_ground choose_ground(ground_conversion const &conversion);
	bool convert_chunk(heightmap::chunk_key const &key, std::span<std::uint32_t const> const Indices, chosen_ground const &Chosen, ground_palette &Palette);
	// the layers of the scenery which hold the converted ground; counts the files read from their binary form
	static std::set<scene::layer_handle> ground_layers(ground_conversion const &conversion, std::size_t &binary);
	// what a save gathers and writes, in editormode.cpp
	struct save_pass;
	bool save_refused();
	bool catenary_names_valid();
	bool gather_catenary_blocks(save_pass &Pass);
	bool save_catenary_files(save_pass &Pass);
	// returns: false if the files of the terrain couldn't be written, with the reason in Error. A terrain whose description can't be
	// written over is left out, with the reason in the Pass: the rest of the scenery is saved without it
	bool save_heightmap(save_pass &Pass, std::string &Error);
	static void add_catenary_directives(save_pass &Pass);
	void mark_scenery_state();
	void settle_saved(save_pass const &Pass, scene::save_result const &result);
	void tell_saved(save_pass const &Pass, scene::save_result const &result);
	static void insert_starter_vehicle(std::span<std::string const> const trailing);
	// a signal whose directive is changed: what it's read by before and after, and the name it had if it's another now
	struct changed_signal
	{
		std::string read_before;
		std::string read_after;
		// a signal renamed: its indicators are named after it
		std::string name_before;
		glm::dvec3 standing{0.0};
	};
	// returns: false if a parameter would cut the directive short, the values of the directive are back then
	bool include_values_fit();
	void follow_signal_plate(std::string const &before);
	changed_signal signal_change(std::string const &before);
	void render_grass_kinds();
	void render_grass_kind_edit();
	// changes of the list of the WMS layers made by its buttons: the place of the layer swapped with the next one, and of the one removed
	void arrange_wms_layers(int const moved, int const removed);
	void render_orthophoto_row();
	// the layers of the service read, ticked to be added
	void render_wms_offer();
	void add_wms_layer(editor_orthophoto::service_info const &info, std::string const &layers);
	// the model turned and scaled as the area says, by the random numbers drawn for it
	void pose_fill_model(TAnimModel *cloned, fill_store::area const &Area, double const yaw, double const scale);
	// the area chosen by each button of the list
	struct fill_list_choice
	{
		std::string edit;
		std::string remove;
		std::string show;
	};
	// returns: false when the list changed under the row
	bool render_fill_area_row(fill_store::area const &area, fill_list_choice &Choice);
	// returns: true with the cursor over one of the buttons
	static bool render_fill_area_buttons(fill_store::area const &area, fill_list_choice &Choice);
	void render_array_count();
	void render_array_offsets();
	void render_ortho_options();
	void render_gizmo_settings();
	// what the gizmo does with the include selected, or that nothing is
	void render_gizmo_target() const;
	// the gizmo of the tool or of the track, or none to be shown. returns: false when the gizmo of a node or of an include is
	bool render_tool_gizmo();
	void render_node_gizmo(glm::mat4 const &view, glm::mat4 const &projection, glm::dvec3 const &camerapos);
	// the node moved, turned or scaled by the gizmo as far as Matrix says, by Delta in this frame
	void apply_node_gizmo(scene::basic_node &node, int const operation, glm::mat4 const &matrix, glm::mat4 const &delta, glm::dvec3 const &camerapos);
	// parameters of the template the gizmo can drive, as indices of their values; -1 where the template has none
	struct include_axes
	{
		std::array<int, 3> position{-1, -1, -1};
		std::array<int, 3> rotation{-1, -1, -1};
		std::array<double, 3> location{};
		std::array<double, 3> angles{};
		int positions{0};
		int rotations{0};
	};
	// the value of the include with the role, as a number. returns: its index, -1 with none or not a number
	int numeric_parameter(char const *Role, double &Value) const;
	include_axes read_include_axes() const;
	// the axes the gizmo may move or turn, as ImGuizmo takes them
	int include_gizmo_operation(include_axes const &Axes, bool const signal) const;
	void write_include_axes(include_axes const &Axes, glm::mat4 const &matrix, glm::dvec3 const &Camerapos);
	void render_terrain_material_rows();
	void render_terrain_material_fields();
	// the level, the material and the button of the chosen body of water. returns: true when it's to be removed
	bool render_chosen_water();
	// the level of the ground under the camera: the terrain, else the scenery; none if neither is below it
	std::optional<double> level_below(glm::dvec3 const &camera) const;
	// the camera put as the editor starts: out of the vehicle it was in, and where to look at a scenery just opened
	void leave_vehicle_view();
	void place_opening_camera();
	void restore_saved_camera();
	void show_first_track();
	void show_empty_origin();
	// the parts of on_key(). returns: true when the key was taken
	static void release_modifier(int const Key);
	bool ride_key(int const Key, int const Action, int const Mods);
	bool terrain_brush_key(int const Key, int const Action, int const Mods);
	bool models_key(int const Key, int const Action);
	bool tool_key(int const Key, int const Action, int const Mods);
	void escape_key(int const Action);
	// gives up what is being clicked. returns: false with nothing going on
	bool escape_outline();
	void escape_track_mode();
	void tab_key(int const Action, bool const anyModifier);
	void backspace_key(int const Action);
	void enter_key(int const Action);
	// what a node was picked for, as it was when the button was pressed: the pick comes a few frames later
	struct node_pick
	{
		nodebank_panel::edit_mode mode;
		functions_panel::rotation_mode rotation_mode;
		float fixed_rotation_value;
		bool additive;
	};
	// the parts of on_mouse_button()
	// a tool or a field of work which has the left button. returns: false if none has
	bool tool_takes_left(int const Action);
	bool workspace_takes_left(int const Action, int const Mods);
	bool terrain_takes_left(int const Action);
	void terrain_brush_left(int const Action);
	void road_left(int const Action);
	void left_pressed(int const Mods);
	void left_released();
	void switch_placing_released();
	// returns: true for the menu at the cursor, the mouse input doesn't get the button then
	bool right_button(int const Action, int const Mods);
	void middle_pressed();
	bool pick_in_reach(scene::basic_node const &node) const;
	void copy_picked(scene::basic_node const *node);
	void node_picked(scene::basic_node *node, node_pick const &Pick);
	// a node a tool of its own edits: a point of the train protection, a power pole, a part of the catenary. returns: true if taken
	bool pick_for_tool(scene::basic_node const *node);
	// returns: the node, nullptr if it can't be edited; its include is selected in place of a node of a template
	scene::basic_node *editable_pick(scene::basic_node *node);
	void place_picked(node_pick const &Pick);
	// what a deleted track carried and no other one took, its read events and track circuits, for a track laid in its place
	struct orphan_record
	{
		TTrack *track{nullptr}; // retired; the record waits while it stays so
		std::vector<std::pair<std::string, int>> events; // the name, the list it was on
		std::vector<std::string> circuits;
		// the tracks given the circuits: while one stays the circuits don't wait, once a step other than an undo removes one they
		// are its own
		std::vector<TTrack *> given;
		bool fresh{false}; // made by the step being taken
	};
	std::vector<orphan_record> m_orphans;
	std::string m_orphan_note; // shown by the cursor after the step which made it
	void orphans_register(std::vector<TTrack *> const &Removed, std::vector<TTrack *> const &Kept);
	// Created: made by the step, their circuits the ones of the tracks they were made from; Changed: the others it changed
	void orphans_take_over(std::vector<TTrack *> const &Created, std::vector<TTrack *> const &Changed);

	// track editing helpers (track, lay, trackux, trackprops)
	void draw_slip_selected(screen_projection const &projection, ImDrawList *drawlist) const;
	void draw_split_spot(screen_projection const &projection, ImDrawList *drawlist) const;
	void draw_track_joints(screen_projection const &projection, ImDrawList *drawlist, glm::dvec3 const &eye) const;
	void draw_loose_ends(screen_projection const &projection, ImDrawList *drawlist, glm::dvec3 const &eye) const;
	void draw_extend_overlay(screen_projection const &projection, ImDrawList *drawlist) const;
	void draw_connection_label(screen_projection const &projection, ImDrawList *drawlist, std::string const &Text, ImU32 const Colour) const;
	std::string connection_told(bool const valid, connection::result const &plan) const;
	void draw_connection_placing(screen_projection const &projection, ImDrawList *drawlist) const;
	void draw_slip_offer(screen_projection const &projection, ImDrawList *drawlist) const;
	static void draw_free_bend_target(screen_projection const &projection, ImDrawList *drawlist, free_bend const &bend, std::vector<std::pair<std::string, ImU32>> &lines);
	void draw_free_switch_readout(screen_projection const &projection, ImDrawList *drawlist, std::vector<segment_data> const &preview) const;
	void draw_curved_switch_readout(screen_projection const &projection, ImDrawList *drawlist, std::vector<segment_data> const &preview) const;
	void draw_switch_link(screen_projection const &projection, ImDrawList *drawlist) const;
	void draw_switch_placing(screen_projection const &projection, ImDrawList *drawlist) const;
	void draw_lay_curve_labels(screen_projection const &projection, ImDrawList *drawlist) const;
	double lay_departure(glm::dvec3 const &Point) const;
	void draw_lay_points(screen_projection const &projection, ImDrawList *drawlist) const;
	void draw_traced_point(ImDrawList *drawlist, std::size_t const Index, ImVec2 const &Screen) const;
	void draw_lay_station(screen_projection const &projection, ImDrawList *drawlist) const;
	void draw_traced_leg(screen_projection const &projection, ImDrawList *drawlist) const;
	void draw_lay_overlay(screen_projection const &projection, ImDrawList *drawlist) const;
	void draw_detour_overlay(screen_projection const &projection, ImDrawList *drawlist) const;
	track_tab shown_track_tab() const;
	void draw_cursor_readout() const;
	std::string extend_readout() const;
	std::string straight_tool_readout() const;
	std::string curve_fit_readout() const;
	std::string straight_drag_readout() const;
	std::string control_gizmo_readout(TTrack const &Track) const;
	std::string track_gizmo_readout(TTrack const &Track) const;
	void lay_key_hints(std::vector<key_hint> &hints) const;
	void extend_key_hints(std::vector<key_hint> &hints) const;
	void switch_placing_key_hints(std::vector<key_hint> &hints) const;
	bool turnout_key_hints(std::vector<key_hint> &hints) const;
	void profile_key_hints(std::vector<key_hint> &hints) const;
	void signal_key_hints(std::vector<key_hint> &hints) const;
	void turntable_key_hints(std::vector<key_hint> &hints) const;
	bool window_key_hints(std::vector<key_hint> &hints) const;
	void straight_key_hints(std::vector<key_hint> &hints) const;
	bool plan_key_hints(std::vector<key_hint> &hints) const;
	char const *point_gizmo_action(TTrack const *selected) const;
	bool selection_key_hints(std::vector<key_hint> &hints) const;
	static void hidden_gizmo_key_hints(std::vector<key_hint> &hints);
	void delete_double_switch(double_switch const &set);
	void delete_slip(slip_set const &slip);
	void delete_crossover(curved_crossover const &crossover);
	void render_path_tiles(TTrack const *track) const;
	void render_path_switch_buttons(TTrack *track);
	void finish_path_field(TTrack *track, editor_track::state const &before);
	void render_path_points(TTrack const *track, int const i);
	void render_path_point_fields(TTrack *track, segment_data &path, editor_track::state const &before);
	void render_path_cant_fields(TTrack *track, segment_data &path, editor_track::state const &before);
	void render_path_shape(TTrack *track, int const i, bool const geometry, editor_track::state const &before);
	void render_path_snapping(bool const geometry);
	void render_path_geometry(TTrack *track, bool const geometry);
	void path_events_changed(TTrack *track, editor_track::state const &before);
	bool render_path_event(TTrack *track, int const list, std::size_t const i, bool const editable_events, editor_track::state const &before);
	struct turnout_view;
	static void draw_turnout_plan(turnout_view const &view, std::string const &about);
	void render_standing_drive(TTrack &Switch, switch_drive const &drive);
	void render_turnout_drive(TTrack &Switch);
	// the drives and the timbers of the switch, the double switch, the slip or the crossing the track is part of, all in one place
	void render_switch_equipment(TTrack &Track);
	void render_equipment_plan(std::vector<TTrack *> const &Parts, std::vector<TTrack *> const &Switches);
	void point_at_switch(TTrack const &Switch);
	void render_equipment_drives(std::vector<TTrack *> const &Switches);
	void render_equipment_timbers(std::vector<TTrack *> const &Tracks);
	// a drive of the family put by each of the switches, in place of the one it has, in one step of the undo
	void set_switch_drives(std::vector<TTrack *> const &Switches, int const Family);
	void draw_switch_numbers(screen_projection const &projection, ImDrawList *drawlist, std::vector<TTrack *> const &Switches) const;
	TTrack const *m_equipment_hovered{nullptr}; // the switch whose row of the panel the mouse is over
	int m_equipment_frame{-1}; // the frame it was over it
	void render_turnout_frogs(TTrack *track);
	void flip_double_turnout(turnout_view const &view);
	void flip_turnout(turnout_view const &view);
	void render_turnout_flip(turnout_view const &view);
	void render_bent_turnout_slide(TTrack *track);
	void render_turnout_slide(turnout_view const &view);
	void render_drive_items(TTrack &Switch, int const family);
	void sync_track_name(TTrack const &Track, std::string const &current);
	void apply_track_name(TTrack &Track);
	void render_rename_button(TTrack &Track, std::string const &current, std::string const &typed);
	void render_name_refused(std::string const &reason, TTrack *owner);
	void open_track_tools();
	void render_track_analysis();
	void find_strip_top();
	void restore_snapshot_records(EditorSnapshot const &Snapshot, EditorSnapshot &current);
	static void restore_snapshot_names(EditorSnapshot const &Snapshot);
	void restore_route_chain();
	void draw_track_point(screen_projection const &projection, ImDrawList *drawlist, TTrack const *track, editor_track::point_ref const &point) const;
	void render_lay_curves(lay_line_plan const &plan) const;
	void render_lay_texture(int const Kind, char const *Label, std::string &Value, float const column);
	void render_lay_look();
	std::string laid_arcs_note(std::vector<TTrack *> const &created, editor_track::snap_target const &End) const;
	void lay_status_laid(std::vector<TTrack *> const &created, std::vector<segment_data> const &pieces, lay_line_plan const &plan, editor_track::snap_target const &End, double const length, std::string const &error, std::optional<alignment::lay_result> const &eased);
	bool stretch_fit_meanwhile(std::vector<double> const &key, alignment::trace_stretch &fit) const;
	struct line_layout;
	struct line_curve;
	std::vector<segment_data> lay_to_free_end(std::vector<glm::dvec3> const &Points, editor_track::snap_target const &End, double &Length, std::string &Error) const;
	std::size_t lay_piece_count(alignment::result const &Shape, alignment::design const &Design) const;
	std::optional<std::vector<segment_data>> lay_between_eases(lay_line_plan &plan, editor_track::snap_target const &End, editor_track::easing const &in, editor_track::easing const &out, double &Length, std::string &Error) const;
	void lay_line_heights(std::vector<segment_data> &pieces, std::vector<glm::dvec3> const &Points, editor_track::snap_target const &End, lay_line_plan const &plan) const;
	void connection_wheel(int const step);
	void speed_wheel(int const step);
	void radius_wheel(int const step, bool const joined);
	void extend_clicked();
	void finish_crossover(crossover_plan const &plan);
	bool extend_along_branch(std::vector<segment_data> &result) const;
	bool point_drag_begin(TTrack *track);
	struct lay_watch;
	void join_target(editor_track::snap_target const &Target);
	void update_extend_tool(glm::vec2 const &cursor, bool const pointing);
	void update_switch_tool();
	void update_lay_cursor(glm::dvec3 const &ground, glm::vec2 const &cursor, bool const pointing, lay_watch &watch);
	void settle_lay_cursor();
	void log_slow_lay(std::vector<lay_mode> const &modes, bool const joined, lay_watch const &watch) const;
	void update_lay_line(lay_watch &watch);
	bool spread_alike(TTrack const &Track, TTrack const &Start) const;
	std::vector<glm::dvec3> spread_exits(TTrack const &Track) const;
	bool spread_takes(TTrack const &Track, editor_track::point_ref const &point, TTrack const &Start) const;
	void render_context_alike(TTrack *track);
	void render_context_tools(TTrack *track, glm::dvec3 const &point, bool const normal);
	void render_context_track(TTrack *track, glm::dvec3 const &point, std::vector<TTrack *> const &tracks);
	static void draw_intent_mark(track_intent const &intent, ImDrawList *drawlist, ImVec2 const &at);
	std::string hover_details(TTrack const *track) const;
	void press_measure();
	void press_route_trace(track_intent const &Intent);
	void press_lay();
	void press_straight_set(TTrack *hovered);
	void press_switch_at(track_intent const &Intent);
	void press_switch_slide(track_intent const &Intent);
	void press_fouling(track_intent const &Intent);
	static bool offer_click(track_intent &intent, track_intent::kind const What, char const *Action);
	static bool offer_click_keyed(track_intent &intent, track_intent::kind const What, char const *Action, editor_commands::command const Key);
	bool tape_intent(track_intent &intent) const;
	bool lay_intent(track_intent &intent, bool const shift) const;
	bool tool_intent(track_intent &intent, glm::dvec3 const &ground, bool const shift);
	bool srk_intent(track_intent &intent, glm::dvec3 const &ground);
	bool signal_read_intent(track_intent &intent, bool const shift);
	bool signals_intent(track_intent &intent, bool const shift);
	bool marking_intent(track_intent &intent, glm::dvec3 const &ground);
	bool point_intent(track_intent &intent, TTrack *selected, editor_track::point_ref const &hit, bool const control) const;
	bool path_intent(track_intent &intent, TTrack *selected, bool const shift, bool const control, bool const alt) const;
	bool grade_line_intent(track_intent &intent, bool const shift);
	bool profile_intent(track_intent &intent, bool const shift);
	bool straight_handle_intent(track_intent &intent, int const hit);
	bool straights_intent(track_intent &intent, bool const shift, bool const control, bool const alt);
	bool route_intent(track_intent &intent, bool const control) const;
	bool straight_tool_intent(track_intent &intent, glm::dvec3 const &ground);
	bool switch_slide_intent(track_intent &intent) const;
	bool switch_intent(track_intent &intent, glm::dvec3 const &ground, TTrack *selected);
	bool fouling_intent(track_intent &intent);
	bool hover_intent(track_intent &intent) const;
	struct track_pen;
	void selftest_tracksel(std::istringstream &Words);
	void selftest_trackprop(std::istringstream &Words);
	void selftest_trackprops();
	void selftest_trackstyle_list();
	void selftest_trackstyle(std::istringstream &Words);
	void selftest_trackfilter(std::istringstream &Words);
	void render_listed_track(TTrack *track, float const column, TTrack *&removed, TTrack *&alone);
	void render_track_list(std::vector<TTrack *> const &Tracks, TTrack *&removed, TTrack *&alone);
	void render_style_pick();
	bool render_style_line(track_style_line const &line, std::size_t const selected);
	void render_style_lines(std::vector<TTrack *> const &Tracks);
	void render_preset_list(editor_track_preset const *selected);
	void render_preset_buttons(std::vector<TTrack *> const &Tracks, editor_track_preset const *selected, float const width);
	void render_preset_name(editor_track_preset const *&selected);
	void render_preset_changes(std::vector<TTrack *> const &Tracks, editor_track_preset const *selected, float const width);
	void gather_track_values(std::vector<TTrack *> const &Tracks, std::size_t const signature);
	void update_track_notes(std::size_t const signature);
	void property_row_help(std::vector<TTrack *> const &Tracks, std::size_t const Index) const;
	void render_property_label(std::vector<TTrack *> const &Tracks, std::size_t const Index) const;
	void render_property_text(std::vector<TTrack *> const &Tracks, std::size_t const Index);
	void render_property_slider(std::vector<TTrack *> const &Tracks, std::size_t const Index);
	void render_property_choice(std::vector<TTrack *> const &Tracks, std::size_t const Index);
	void render_property_check(std::vector<TTrack *> const &Tracks, std::size_t const Index);
	void render_property_texture(std::vector<TTrack *> const &Tracks, std::size_t const Index);
	bool any_property_in(int const Part, bool const More) const;
	void render_property_notes(std::size_t const i) const;
	void render_property_row(std::vector<TTrack *> const &Tracks, std::size_t const i);
	void render_property_rows(std::vector<TTrack *> const &Tracks, int const Part, bool const More);
	void render_more_properties(std::vector<TTrack *> const &Tracks, char const *Id, int const Part);
	void render_look_properties(std::vector<TTrack *> const &Tracks);
	struct texture_finds;
	struct texture_tiles;
	void texture_shown_note(std::string const &shown, std::string_view const current, bool const Mixed) const;
	void render_texture_shown(texture_offer const &Offer, std::string const &shown, std::string_view const first, std::string const &current, bool const typed, bool const Mixed);

	// catenary (sieć trakcyjna): the whole tool, its state and its workings are in application/editormodecatenary.h/.cpp;
	// here only the fixed hooks the rest of the editor calls, so changes of the tool rebuild only its own file
	friend struct catenary_editor;
	std::shared_ptr<catenary_editor> m_catenary_editor;
	catenary_editor &catenary_tool();
	void catenary_scan();
	bool catenary_intent(track_intent &Intent); // in the catenary tab: what a click would do; false: nothing
	void catenary_press(track_intent const &Intent);
	void catenary_release();
	bool catenary_dragging() const;
	void catenary_drag_update();
	void draw_catenary_overlay() const;
	void catenary_saved(); // the scenery saved: what the conversion page knew of the files is out of date
	void render_catenary_ui();
	bool catenary_delete_selected();
	bool catenary_undo(); // false: nothing of its own to take back
	bool catenary_redo(); // false: nothing of its own to do again
	bool catenary_can_redo() const;
	bool catenary_on_key(int const Key, int const Action, int const Mods); // true: the key was used by the tool
	bool catenary_command(editor_commands::command const Id); // false: it can't be run now
	std::string catenary_mode_name() const;
	void catenary_key_hints(std::vector<key_hint> &Hints) const;
	// the digits typed are the span of the next pole from the last one
	bool catenary_takes_typed() const;
	// a part of the catenary picked as a node: the catenary tool takes what it belongs to (the pole, the gantry, the anchor).
	// false when it belongs to none of them
	bool catenary_pick_part(scene::basic_node const *Node);
	// the page of the catenary field of work: 0 poles, 1 gantries, 2 wires
	int catenary_page();
	int catenary_gantry_page(); // the gantries (1) or the semi-gantries (4), whichever was open last
	void catenary_choose_page(int const Page);

	// the power lines (energetyka, Ctrl+Shift+F7): the whole tool is in application/editormodepower.h/.cpp, here its fixed hooks
	friend struct power_editor;
	std::shared_ptr<power_editor> m_power_editor;
	bool m_power_open{false}; // the power lines are the field of work
	power_editor &power_tool();
	void power_update(); // the hover and what's drawn over the view, each frame while it's the field of work
	void power_click(); // LMB in the view
	void render_power_tool_options();
	void render_power_selection();
	bool power_delete_selected(); // false: nothing of its own selected
	bool power_pick_instance(scene::basic_node const *Node); // true: the node is the model of a pole, selected in the tool
	bool power_undo(); // false: nothing of its own to take back
	bool power_has_undo() const;
	bool power_on_key(int const Key, int const Action, int const Mods); // true: the key was used by the tool
	bool power_command(editor_commands::command const Id);
	// the page of the field of work: 0 nN, 1 SN, 2 WN; the tool of nN: 0 select, 1 pole, 2 conductor
	int power_page() const;
	void power_choose_page(int const Page);
	int power_tool_index() const;
	void power_choose_tool(int const Tool);
	void power_leave() const; // the field of work is left: the line being hung ends

	// a model laid along the track: bent to follow it, or repeated along it
	struct sweep_tool
	{
		bool open{false};
		bool expand{false};
		std::array<char, 256> model{};
		std::array<char, 128> skin{"none"};
		std::array<char, 64> search{};
		std::vector<std::string> models;
		bool scanned{false};
		int revision{-1}; // of the include bank the templates were taken from
		// parameters of a template laid along the track, with their names
		std::string parameters_for;
		std::vector<std::array<char, 128>> parameters;
		std::vector<std::string> parameter_labels;
		std::vector<bool> parameter_placement; // filled in with zeros: the template is placed in its own space
		std::vector<std::vector<std::string>> parameter_choices; // variants of the textures a parameter is a part of the name of
		int length_mode{2}; // 0: one copy as long as the original, 1: the length given, 2: the whole stretch of the line
		double length{200.0};
		sweep_node::state settings;
		int axis{0}; // 0: the longer one of the model, 1: z, 2: x
		double model_length{0.0};
		std::string measured; // model the length is of
		// the curve: the axis of the track
		TTrack *curve_for{nullptr};
		std::size_t curve_history{0};
		struct piece
		{
			TTrack *track{nullptr};
			int path{0};
			bool forward{true};
		};
		std::vector<piece> curve_pieces;
		std::vector<segment_data> curve;
		double curve_length{0.0};
		std::vector<glm::dvec3> outline; // of the curve, for the preview
		std::vector<double> stations;
		// marking the stretch in the view: press where it starts, the distance from the track sets the offset, drag to the end
		bool marking{false};
		bool dragging{false};
		double anchor{0.0}; // station the drag started at
		sweep_node *edited{nullptr};
		std::string status;
	};
	sweep_tool m_sweep;
	// paths the models along curves were laid on, so they follow the changes of the paths
	struct sweep_link
	{
		sweep_node *sweep{nullptr};
		std::size_t piece{0};
		TTrack *track{nullptr};
		int path{0};
		bool reversed{false};
	};
	std::vector<sweep_link> m_sweep_links;
	void sweep_curve();
	void sweep_outline();
	bool sweep_extend(bool const Atend, glm::dvec3 const &Cursor);
	double sweep_station(glm::dvec3 const &Point, double &Lateral) const;
	void sweep_scan_models();
	void sweep_measure();
	sweep_node::state sweep_definition() const;
	void sweep_create();
	void sweep_delete(sweep_node &Sweep);
	std::vector<sweep_node *> sweeps_near(TTrack const &Track) const;
	bool sweep_press();
	void sweep_release();
	// the same at a point of the world: Anywhere takes the press however far from the track it is
	bool sweep_press_at(glm::dvec3 const &Point, bool const Anywhere);
	void sweep_drag_at(glm::dvec3 const &Point);
	void render_sweep_ui();
	void draw_sweep_overlay() const;
	void restore_sweeps(EditorSnapshot &Snapshot);
	void sweeps_captured(TTrack const &Track);
	void sweeps_committed(std::vector<TTrack *> const &Tracks);
	void sweeps_split(TTrack const &Original, TTrack &Created);

	struct bend_source
	{
		TAnimModel *model{nullptr};
		scene::instance_handle instance{0};
		std::string file;
		std::string skin{"none"};
		std::vector<std::string> parameters;
		glm::dmat4 transform{1.0};
		glm::dvec3 scale{1.0};
		scene::layer_handle layer{null_handle};
	};
	struct bend_tool
	{
		int axis{0};
		bool turned{false};
		int along_anchor{1};
		int side_anchor{0};
		int height_anchor{0};
		glm::dvec3 point{0.0};
		bool picking{false};
		void const *tracks_for{nullptr};
		glm::dvec3 tracks_at{0.0};
		std::vector<std::pair<TTrack *, double>> tracks;
		int track{0};
		sweep_node *edited{nullptr};
		std::string signature;
		bool marker_valid{false};
		glm::dvec3 marker{0.0};
		std::string status;
		int dragging{0}; // 1: the cross along and aside, 2: up, 3: only along, 4: the start of the model, 5: its end
		sweep_node::state drag_state;
		std::shared_ptr<sweep_node> drag_line; // the line as it was when the drag began
		double drag_first{0.0}; // m along it, where the model began and ended then
		double drag_last{0.0};
		glm::dvec3 drag_anchor{0.0};
		double drag_station{0.0};
		std::string drag_label;
		sweep_node *hover{nullptr};
		bool over_marker{false};
		int over_end{0}; // the handle under the cursor: 1 at the start of the model, 2 at its end
		std::string label;
		std::string details;
	};
	bend_tool m_bend;
	bool bend_drag_start(int const Mods);
	void bend_drag_update();
	sweep_node *sweep_under(glm::dvec3 const &Point) const;
	bool bend_click();
	bool bend_shortcut();
	bool bend_source_of_selection(bend_source &Source) const;
	void bend_find_tracks(glm::dvec3 const &Point, void const *Key);
	bool bend_definition(bend_source const &Source, TTrack &Track, sweep_node::state &State, std::vector<TTrack *> &Tracks);
	void bend_selection();
	void bend_edit(sweep_node::state const &State);
	void bend_reanchor(sweep_node::state &State, int const Side, int const Height, glm::dvec3 const &Point) const;
	double bend_fixed(sweep_node const &Sweep, glm::dvec3 const &Point) const;
	void bend_stretch(sweep_node const &Sweep, double const Fixed, double const Length, glm::dvec3 const &Point, sweep_node::state &State) const;
	// the model laid along another track: it stays where it stands, with its length
	void bend_retrack(sweep_node const &Sweep, TTrack const &Track, sweep_node::state &State) const;
	// the handles at the ends of the model, at the height and the side of its reference point
	std::array<glm::dvec3, 2> bend_ends(sweep_node const &Sweep) const;
	// a drag of the model begun: 1 the cross along and aside, 2 up, 3 only along, 4 the start, 5 the end
	void bend_drag_begin(int const Kind);
	// the end of the model taken to the point, the line lengthened through the tracks joined there; the length it has then
	double bend_end_to(bool const Atend, glm::dvec3 const &Point, sweep_node::state &State) const;
	std::string bend_selftest(std::string const &Command, std::istringstream &Words);
	void sweep_relink(sweep_node const &Sweep);
	void bend_pick(glm::dvec3 const &Point);
	glm::dvec3 bend_marker(sweep_node const &Sweep) const;
	void restore_bend(EditorSnapshot &Snapshot, bool const Undo);
	void render_bend();
	void draw_bend_overlay() const;

	// script of editor actions given in the EU07_EDITOR_SELFTEST file, run a step at a time, for testing without a person
	struct selftest
	{
		bool loaded{false};
		std::vector<std::string> lines;
		std::size_t next{0};
		int wait{0};
		bool quitting{false};
		scripted_input input;
		std::string badge; // the mouse or the keys drawn over the view, for the clips of the tutorial
		glm::vec2 badge_at{0.0f}; // its bottom left corner, in the pixels of the window
		std::map<std::string, double> marks; // the heights of the ends of tracks kept by mark, for expect lift
		std::optional<std::pair<bool, bool>> terrain_kept; // the terrain made while laying, and the answer without it, before nmtquestion
	};
	selftest m_selftest;
	using selftest_result = editor_selftest_result;
	// what the selftests of the scene, the switches, the joins and the terrain are made of
	selftest_result selftest_scene_camera(std::string_view const command, std::istringstream &words);
	selftest_result selftest_scene_tracks(std::string_view const command, std::istringstream &words);
	selftest_result selftest_scene_measure(std::string_view const command, std::istringstream &words);
	selftest_result selftest_scene_view(std::string_view const command, std::istringstream &words);
	selftest_result selftest_scene_input(std::string_view const command, std::istringstream &words);
	selftest_result selftest_scene_layers(std::string_view const command, std::istringstream &words);
	selftest_result selftest_scene_look(std::string_view const command, std::istringstream &words);
	selftest_result selftest_scene_menus(std::string_view const command, std::istringstream &words);
	selftest_result selftest_scene_commands(std::string_view const command, std::istringstream &words);
	selftest_result selftest_scene_map(std::string_view const command, std::istringstream &words);
	selftest_result selftest_scene_model_lights(std::string_view const command, std::istringstream &words);
	selftest_result selftest_scene_model_cab(std::string_view const command, std::istringstream &words);
	selftest_result selftest_scene_model_pose(std::string_view const command, std::istringstream &words);
	selftest_result selftest_scene_weather(std::string_view const command, std::istringstream &words);
	selftest_result selftest_scene_model_parts(std::string_view const command, std::istringstream &words);
	selftest_result selftest_scene_selection(std::string_view const command, std::istringstream &words);
	selftest_result selftest_scene_selection_keys(std::string_view const command, std::istringstream &words);
	selftest_result selftest_scene_include(std::string_view const command, std::istringstream &words);
	selftest_result selftest_scene_keys(std::string_view const command, std::istringstream &words);
	selftest_result selftest_scene_events(std::string_view const command, std::istringstream &words);
	selftest_result selftest_scene_streaming(std::string_view const command, std::istringstream &words);
	selftest_result selftest_scene_files(std::string_view const command, std::istringstream &words);
	selftest_result selftest_scene_repository(std::string_view const command, std::istringstream &words);
	selftest_result selftest_scene_windows(std::string_view const command, std::istringstream &words);
	selftest_result selftest_scene_history(std::string_view const command, std::istringstream &words);
	void selftest_log_drives();
	selftest_result selftest_switch_blades(std::string_view const command, std::istringstream &words);
	selftest_result selftest_switch_designer(std::string_view const command, std::istringstream &words);
	selftest_result selftest_switch_drawn(std::string_view const command, std::istringstream &words);
	selftest_result selftest_switch_layhold(std::string_view const command, std::istringstream &words);
	static void selftest_connection_options(std::istringstream &words, switch_tool &tool);
	selftest_result selftest_connection_drag();
	selftest_result selftest_connection_plan(std::string_view const command, std::string const &kindword);
	selftest_result selftest_connection(std::string_view const command, std::istringstream &words);
	selftest_result selftest_switch_connections(std::string_view const command, std::istringstream &words);
	selftest_result selftest_switch_walk(std::string_view const command, std::istringstream &words);
	selftest_result selftest_switch_throw(std::string_view const command, std::istringstream &words);
	selftest_result selftest_switch_drives(std::string_view const command, std::istringstream &words);
	selftest_result selftest_switch_free(std::string_view const command, std::istringstream &words);
	void selftest_log_curve_frame() const;
	void selftest_log_curved_slip() const;
	bool selftest_curve_place(TTrack *nearest, glm::dvec3 const &point, int const direction, int const side, std::string_view const snap);
	selftest_result selftest_switch_place(std::string_view const command, std::istringstream &words);
	selftest_result selftest_switch_placing(std::string_view const command, std::istringstream &words);
	selftest_result selftest_switch_link(std::string const &label, glm::dvec3 const &point, glm::dvec3 const &target);
	selftest_result selftest_branch_link(glm::dvec3 const &point, glm::dvec3 const &target);
	selftest_result selftest_switch_slide(TTrack *track, std::string const &name, std::istringstream &words);
	selftest_result selftest_switch_replace(TTrack *track, std::string const &name, std::istringstream &words);
	selftest_result selftest_switch_links(std::string_view const command, std::istringstream &words);
	selftest_result selftest_switch_paths(std::string_view const command, std::istringstream &words);
	selftest_result selftest_switch_catalogue(std::string_view const command, std::istringstream &words);
	struct selftest_drag;
	struct selftest_monkey_lines;
	selftest_result selftest_join_ends(std::string_view const command, std::istringstream &words);
	selftest_result selftest_join_checks(std::string_view const command, std::istringstream &words);
	selftest_result selftest_join_curves(std::string_view const command, std::istringstream &words);
	void selftest_lay_point(glm::dvec3 Point);
	void selftest_log_plan_vertex(lay_line_plan const &plan, std::size_t const k) const;
	void selftest_lay_report(std::string const &Label);
	selftest_result selftest_lay_walk(std::istringstream &words);
	selftest_result selftest_lay_bends(std::istringstream &words);
	selftest_result selftest_join_laying(std::string_view const command, std::istringstream &words);
	void selftest_lay_mode(std::string_view const Which);
	selftest_result selftest_lay_sample(std::istringstream &words);
	std::array<double, 4> selftest_preview_signature() const;
	void selftest_lay_drag_start(selftest_drag &drag, std::istringstream &words);
	selftest_result selftest_lay_drag(std::istringstream &words);
	selftest_result selftest_lay_chain(std::istringstream &words);
	selftest_result selftest_join_lines(std::string_view const command, std::istringstream &words);
	selftest_result selftest_lay_monkey(std::istringstream &words);
	void selftest_lay_clicked(glm::dvec3 point);
	std::vector<TTrack const *> selftest_laid_since(std::size_t const before) const;
	void selftest_ballast_foot(TTrack const *track, double &hanging, double &buried) const;
	selftest_result selftest_lay_clicks(std::istringstream &words);
	static gizmo_operation selftest_gizmo_operation(std::string_view const operation);
	void selftest_gizmo_set(std::istringstream &words);
	void selftest_gizmo_op(std::istringstream &words);
	void selftest_gizmo_begin(TTrack *track, std::istringstream &words);
	void selftest_gizmo_turn(TTrack *track, std::istringstream &words);
	selftest_result selftest_gizmo(std::istringstream &words);
	selftest_result selftest_join_clicks(std::string_view const command, std::istringstream &words);
	struct selftest_fit_places;
	selftest_result selftest_terrain_orthophoto(std::string_view const command, std::istringstream &words);
	void selftest_ortho_setting(editor_orthophoto::config &config, std::string_view const key, double const value);
	selftest_result selftest_ortho_settings(std::istringstream &words);
	void selftest_nmt_setting(std::string_view const key, double const value);
	selftest_result selftest_nmt_settings(std::istringstream &words);
	selftest_result selftest_terrain_layers(std::string_view const command, std::istringstream &words);
	void selftest_log_pending();
	selftest_result selftest_nmt_check(std::istringstream &words) const;
	double selftest_model_height(double const x, double const z) const;
	std::string selftest_model_text(std::vector<editor_track::route_sample> const &samples, double const chainage, double const rails) const;
	void selftest_log_table_track(nmt_state::turntable const &table, TTrack *track, int const path, bool const atend) const;
	void selftest_log_turntable(nmt_state::turntable const &table);
	selftest_result selftest_terrain_model(std::string_view const command, std::istringstream &words);
	selftest_result selftest_terrain_tracks(std::string_view const command, std::istringstream &words);
	selftest_result selftest_fitted_state(std::istringstream &words);
	selftest_result selftest_nmt_probe(std::istringstream &words) const;
	selftest_result selftest_terrain_fit(std::string_view const command, std::istringstream &words);
	void selftest_seam_step(glm::dvec2 const &corner, int const dx, int const dz, double &worst, glm::dvec2 &where) const;
	selftest_result selftest_terrain_seams() const;
	void selftest_count_held(std::span<TAnimModel *const> const sequence, std::set<TAnimModel const *> const &alive, std::size_t &held, std::size_t &gone, std::size_t &retired) const;
	selftest_result selftest_danglers() const;
	selftest_result selftest_terrain_chunks(std::string_view const command, std::istringstream &words);
	selftest_result selftest_track_bed_cut();
	selftest_result selftest_terrain_modifiers(std::string_view const command, std::istringstream &words);
	selftest_result selftest_terrain_water(std::string_view const command, std::istringstream &words);
	selftest_result selftest_terrain_selected(std::string_view const command, std::istringstream &words);
	selftest_result selftest_terrain_areas(std::string_view const command, std::istringstream &words);
	selftest_result selftest_fit_report(std::istringstream &words);
	void selftest_grade_line_part(std::istringstream &words, double const value);
	void selftest_grade_line_bump(std::istringstream &words, double const value);
	void selftest_grade_line_lift(double const value);
	void selftest_grade_line_move(std::string const &word, std::istringstream &words);
	void selftest_grade_line_of(std::string const &action, std::string const &word, std::istringstream &words);
	void selftest_grade_line_pick(std::istringstream &words, double const value);
	selftest_result selftest_grade_line(std::istringstream &words);
	char selftest_grade_mark(TTrack const &Track);
	selftest_result selftest_track_heights(std::istringstream &words);
	selftest_result selftest_profile_dump(std::istringstream &words);
	int selftest_line_of(TTrack const &Track);
	selftest_result selftest_beside_dump(std::istringstream &words);
	void selftest_log_departure(TTrack const *from, TTrack const *to, double const kept) const;
	selftest_result selftest_profile_audit();
	selftest_result selftest_grade_lines(std::istringstream &words);
	selftest_result selftest_terrain_reports(std::string_view const command, std::istringstream &words);
	selftest_result selftest_terrain_probe(std::istringstream &words) const;
	selftest_result selftest_terrain_convert();
	selftest_result selftest_terrain_ground(std::string_view const command, std::istringstream &words);
	selftest_result selftest_scene(std::string_view const command, std::istringstream &words);
	selftest_result selftest_sleepers(std::string_view const command, std::istringstream &words);
	selftest_result selftest_sweep(std::string_view const command, std::istringstream &words);
	selftest_result selftest_track(std::string_view const command, std::istringstream &words);
	selftest_result selftest_switch(std::string_view const command, std::istringstream &words);
	selftest_result selftest_rails(std::string_view const command, std::istringstream &words);
	selftest_result selftest_join(std::string_view const command, std::istringstream &words);
	selftest_result selftest_signal(std::string_view const command, std::istringstream &words);
	selftest_result selftest_terrain(std::string_view const command, std::istringstream &words);
	selftest_result selftest_props(std::string_view const command, std::istringstream &words);
	selftest_result selftest_monkey(std::string_view const command, std::istringstream &words);
	// the expectations of the script, which make the run fail (editormodeselftestexpect.cpp)
	selftest_result selftest_expect(std::string const &command, std::istringstream &words);
	// the commands and the expectations of the editing through the model of the track geometry (editormodemodel.cpp)
	selftest_result selftest_model(std::string const &command, std::istringstream &words);

	// the track geometry edited through the model (editor-tracks-domain.md §3, §4, §8, §9; stage E4, editormodemodel.cpp), with the
	// setting "Editing on the model (trial)" on: the project of the map opened with the scenery and written with it, a line laid by the
	// lay tool or applied by the route design a line of the model, its tracks made by the generator and marked as its; the edits of such a
	// line commands of the model, refused with the reasons or kept, one step of the history each; a line changed by hand written over only
	// when the user says so; a track the scenarios name taken away only when the user says so. The old tracks stay as they are, edited by
	// the old tools. Off, nothing of it runs
	struct managed_track
	{
		layout::line_id line{layout::line_id::none};
		std::size_t index{0}; // of the pieces of the line, from its start
		std::string text; // its entry as written while it's as it was made: the generator's, or the file's it was read from
		glm::dvec3 offset{0.0}; // of the placement the coordinates of the text are in
		std::string baseline; // its own export as it was made: another one tells a change by the other tools
		std::string kind{"track"}; // "switch": a switch track of a turnout, kept by the main track of the turnout (line)
		std::size_t of{0}; // the tracks the line was made of with it: fewer of them there, the others were taken away by another tool
	};
	// how a run of commands goes on: the lines the user let write over, what's done after the last one
	struct model_context
	{
		std::set<layout::line_id> overwrite;
		std::string surface; // of the tracks made, else the one of the tracks of the line, else the lay tool's
		std::function<void(std::vector<TTrack *> const &)> done; // with the tracks the last command made
		std::vector<TTrack *> replaced; // old tracks the line made takes the place of, taken away in its step
		bool joined{false}; // the step joined to the one before it: the commands of a batch after the first
	};
	// the project, the managed tracks, the question waiting for an answer, the scenario index (editormodemodel.cpp); made as it's needed
	friend struct editor_model;
	mutable std::unique_ptr<editor_model, editor_model_deleter> m_model;
	editor_model &model() const;
	// what the last command came to: refused, why; kept, what it did and what the norms tell of it
	bool model_refused() const;
	std::string model_message() const;
	std::vector<std::string> model_notices() const;
	std::string model_error() const;
	void model_forget(scene::basic_node const *Node);
	void model_plan_drop();
	// the setting is on and the project of the map is open
	bool model_on() const;
	bool model_taken() const; // the setting as it was taken when the scenery was opened, for the session
	// opens the project of the map once the scenery is there, and looks after the questions waiting for the scenario index
	void model_update();
	void model_open();
	// the managed track, nullptr for an old one
	managed_track const *model_track(TTrack const *Track) const;
	// the tracks of the line in the scene, from its start
	std::vector<TTrack *> model_line_tracks(layout::line_id const Line) const;
	// the lines whose tracks were changed by the other tools since they were made
	std::set<layout::line_id> model_seen_changed() const;
	// the commands carried out one after another, each one step of the history: a refusal ends the run with its reasons, a line changed by
	// hand asks first
	void model_run(std::vector<layout::command> Commands, model_context Context);
	// the tracks of the lines the command changed made again, those of the lines gone taken away: one step of the history with its token
	std::vector<TTrack *> model_tracks_after(std::uint64_t const Token, layout::network const &Before, std::set<layout::line_id> const &Changed, std::set<layout::line_id> const &Removed, model_context const &Context);
	void model_told(layout::outcome const &Outcome, bool const Refused, std::string const &What = {});
	// the editor's step of a command taken back or brought again
	void model_history(std::uint64_t const Token, bool const Undo);
	// the save: the text of a managed track as made; the model given to the store, to be written with the tracks (the layers the nodes
	// written go into: Written), returns the reason why it can't be; and what the save came to
	std::optional<std::string> model_path_text(TTrack const &Track, glm::dvec3 const &Offset);
	std::string model_before_store(std::map<scene::basic_node const *, scene::layer_handle> const &Written);
	void model_saved(bool const Success);
	// the line the lay tool shows laid as a line of the model; false where it isn't one (not the straights, a curve the model doesn't lay
	// yet), with why in Why, for the old way
	bool model_lay(lay_line_plan const &Plan, editor_track::snap_target const &End, std::vector<TTrack *> &Created, std::string &Why);
	// the route design open on the managed line, its curves as the model has them; its changes applied as commands of the model
	bool route_from_model(layout::line_id const Line);
	bool model_plan_apply();
	// the route design applied to old tracks made a line of the model in their place, where the model lays it; false where it doesn't,
	// with why in Why, for the old way
	bool model_plan_convert(std::string &Why);
	layout::line_id model_plan_line() const;
	void render_model_plan();
	// Del on a managed track takes its line away, a track the scenarios name goes only when the user says so; true: taken care of here
	bool model_delete(TTrack *Track);
	bool model_delete_set(std::vector<TTrack *> const &Tracks);
	void model_delete_line(layout::line_id const Line);
	// the tracks of the names go, or are renamed (Rename), only after the scenarios using the map are looked through, and the user says so
	// where any names them
	void model_check_users(std::vector<std::string> Names, std::function<void()> Then, bool const Rename = false);
	// the track given the name (valid), as the inspector renames it: a name the scenarios use goes only when the user says so
	void track_rename(TTrack &Track, std::string const &Name);
	void render_model_windows();
	std::string model_label(TTrack const *Track) const;
	layout::network const &model_network() const;
	// what the last command came to as the user reads it: the reasons and the notes of the norms in the language of the editor
	std::string model_shown() const;
	// a message of the model or of the norms, English as they make it, in the language of the editor
	static std::string model_tr(std::string const &Text);
	// the reasons of a refusal as the user reads them, the BLOCK limits of the norms of them formatted here
	static std::string model_reasons_shown(layout::outcome const &Outcome);
	static std::string model_notice_shown(layout::notice const &Notice);

	// the turnouts of the lines of the model through the switch tool (editormodemodelturnout.cpp, stage E4b): the turnout whose track the
	// managed track is, nullptr for none
	layout::turnout const *model_turnout(TTrack const *Track) const;
	// the type of the catalogue the template is of, empty for a template of the user's own
	static std::string model_type_of(editor_track::switch_template const &Template);
	// the line of the model one of the tracks of which runs through the point, within half a metre, and the chainage of the point on it
	bool model_line_at(glm::dvec3 const &Point, std::vector<TTrack *> const &Tracks, layout::line_id &Line, double &Chainage) const;
	// the turnout the switch dragged lays into a line of the model as it's let go now; none where it isn't dragged on a line of the model.
	// Why: what keeps the template from being laid there
	std::optional<layout::insert_turnout> model_switch_drag(std::string &Why) const;
	std::optional<layout::insert_turnout> model_switch_command(std::vector<TTrack *> const &Tracks, glm::dvec3 const &Start, glm::dvec2 const &Heading, int const Side, editor_track::switch_template const &Shape, std::string &Why) const;
	// the template armed laid as a turnout of the model, its start at the point running along the heading, its diverging track to the
	// side (1 as the switch tool has it on the right); false where the point isn't on a line of the model, for the old way
	bool model_switch_place(std::vector<TTrack *> const &Tracks, glm::dvec3 const &Start, glm::dvec2 const &Heading, int const Side);
	// the switch dragged let go on a line of the model: laid as a turnout of the model, or refused; false for the old way
	bool model_switch_finish();
	bool model_switch_run(std::optional<layout::insert_turnout> const &Command, std::string const &Why);
	void model_switch_done(std::vector<TTrack *> const &Created);
	// the switch track of a turnout of the model moved along its line, given another template: true, taken care of here
	bool model_switch_slide(TTrack &Switch, double const Distance);
	bool model_switch_template(TTrack &Switch, editor_track::switch_template const &Shape);
	void model_turnout_run(layout::command const &Command);
	void model_turnout_remove(layout::turnout_id const Turnout);
	// the crossover dragged between two lines of the model, as the solver of the connections plans it; false for the old way
	bool model_connection();
	// the first reason the switch dragged on a line of the model would be refused for as it's let go now, empty where it'd be laid
	std::string model_switch_trial() const;
	void render_model_turnout(TTrack &Track);

	// the rest of the editing of a line of the model (editormodemodeledit.cpp, stage E4b): the line of the model the profile is open on from
	// end to end, whether the route runs against it
	layout::line_id model_profile_line(bool &Reversed) const;
	// the profile opened on the whole line of the model of the track; false for an old track
	bool model_profile_open(TTrack &Track);
	// the grade line of the line of the model the profile is open on read from the model, applied as its command (set_grades)
	void model_profile_load();
	bool model_profile_apply();
	// the curves of the line of the model open in the route design: one added at the chainage, one taken out
	void model_vertex_add(double const Chainage);
	void model_vertex_remove(std::size_t const Index);
	void model_plan_reload(layout::line_id const Line);
	void render_model_curves();
	// the commands the changes of the route design come to, or why they can't be (English, model_tr shows it)
	bool model_plan_commands(layout::line_id const Line, std::vector<layout::command> &Commands, std::string &Why) const;
	// a handle of the route design dragged on a line of the model: tried as it goes, drawn by the line and the mouse
	void model_plan_preview();
	std::string model_plan_key() const; // the design of the route as the preview of the model was worked out for it
	void draw_model_plan_preview() const;
	bool m_model_delete_confirmed{false}; // the old delete let through, the scenarios looked through
	selftest_result selftest_dispatch(std::string const &command, std::istringstream &words);
	void selftest_step();
	// selftest helpers (rails, signal, monkey, sweep)
	using selftest_value_map = std::map<std::string, std::string, std::less<>>;
	void selftest_frogkey(std::istringstream &words);
	void selftest_sweep_make(std::istringstream &words);
	void selftest_sweep_drag(std::istringstream &words);
	void selftest_spread(std::istringstream &words);
	void selftest_turntable(std::istringstream &words);
	void selftest_bend(std::string_view const command, std::istringstream &words);
	void selftest_bend_new(selftest_value_map &values, int const along, int const side, int const height, glm::dvec3 const &point);
	void selftest_bend_set(sweep_node const &sweep, selftest_value_map &values, int const along, int const side, int const height, glm::dvec3 const &point);
	void selftest_bend_probe() const;
	void selftest_lineside(std::istringstream &words);
	static std::string selftest_signal_template_text(signal_template const &item);
	std::string selftest_signal_placed() const;
	void selftest_signal_templates(std::istringstream &words);
	void selftest_signal_aspect(std::istringstream &words);
	signal_standing const *selftest_signal_named(std::string const &Name) const;
	bool selftest_signal_spot(selftest_value_map &values, signal_template const &Template, int const Facing, int const Side, signal_spot &Spot) const;
	void selftest_signal_choose(signal_template const &item);
	void selftest_signal_snap(signal_spot &spot) const;
	void selftest_signal_place(selftest_value_map &values);
	void selftest_signal_move(selftest_value_map &values);
	void selftest_signal_turn(std::string const &command, selftest_value_map &values);
	void selftest_signal_select(std::string const &command, selftest_value_map &values);
	void selftest_signal_indicator(std::string const &command, selftest_value_map &values);
	void selftest_signal_indicators(std::string const &command, std::string const &name) const;
	void selftest_signal_across(std::string const &command, selftest_value_map &values);
	bool selftest_signal_read_change(std::string_view const command, selftest_value_map &values, signal_standing const &standing);
	void selftest_signal_read(std::string const &command, selftest_value_map &values);
	void selftest_signal_delete(selftest_value_map &values);
	void selftest_signal_gizmo(selftest_value_map &values);
	void selftest_signal_rename(selftest_value_map &values);
	std::string selftest_signal_reading(signal_standing const &standing) const;
	void selftest_signal_probe(signal_standing const &standing);
	void selftest_signal_probes(selftest_value_map &values);
	void selftest_signal_run(std::string const &command, selftest_value_map &values);
	// a value typed during a gesture, taken instead of the one the cursor gives
	std::string m_typed;
	// what the typed value sets in the gesture under way, nullptr when the gesture takes none
	char const *typed_meaning() const;
	std::vector<double> typed_values() const;
	bool typed_key(int const Key);
	glm::dvec3 typed_lay(glm::dvec3 const &Mouse) const;
	void typed_turn();
	bool m_route_tab{true};

	// vertical profile (grade line) along a route
	struct profile_state
	{
		bool open{false};
		TTrack *from{nullptr};
		TTrack *to{nullptr};
		TTrack *picked_from{nullptr};
		TTrack *picked_to{nullptr};
		double run_length{std::numeric_limits<double>::infinity()}; // the whole line through the track clicked
		std::vector<TTrack *> followed; // the selection the route was last taken from
		editor_track::route route;
		std::vector<editor_track::route_sample> samples;
		std::vector<TTrack *> created; // the paths the last apply split off the route
		std::vector<double> terrain; // NaN where there's no terrain
		std::vector<double> model; // the ground of the terrain model (NMT) as measured; NaN where it's not known
		bool model_waiting{false}; // squares of the model under the route still to come
		double model_polled{0.0};
		// what the joined ends take their height and grade from, when it's a switch: shown on the plot
		std::string start_inherits;
		std::string end_inherits;
		// depth of the formation under the grade line, the rail top, of the track of each sample: the formation, not the rails,
		// lies on the ground
		std::vector<double> beds;
		profile::line line;
		profile::context context;
		std::vector<profile::issue> issues;
		double origin{0.0}; // chainage of the start of the route
		double departure{0.0}; // largest difference between the grade line and the track
		profile::ground_fit fit;
		// the heightmap terrain led to the grade line by a modifier: formation under the track, slopes down or up to the ground
		struct earthworks_state
		{
			bool from_ballast{true};
			double depth{0.7}; // m, formation below the top of the rail
			double half_width{3.5}; // m, from the axis of the route to the edge of the formation
			double slope{1.5}; // horizontal run of the slopes per metre of height
			double reach{60.0}; // m, from the edge of the formation, where the slopes end even if they don't get to the ground
			double rounding{1.5}; // m, over which the slopes bend into the formation and into the ground
			bool generate{true};
			// chunks of terrain made under the route by the last shaping
			std::vector<std::pair<int, int>> generated;
			// the modifier of the terrain made by the last shaping
			std::string modifier;
		};
		earthworks_state earthworks;
		double view_from{0.0};
		double view_to{100.0};
		double view_centre{0.0};
		float exaggeration{20.0f};
		bool show_terrain{true};
		bool show_model{true};
		bool show_track{true};
		bool show_plan{true};
		bool whole_grade_line{true}; // applied, the tracks sharing the grade line of the route go with it
		profile::line line_read; // the line before it was edited
		bool fitting{false}; // the line comes from the fit to the terrain model: any error of it refuses it
		std::vector<TTrack *> beside; // those of them lying by it, for the route and the state of the tracks below
		std::tuple<TTrack const *, std::size_t, std::size_t, std::size_t> beside_of{nullptr, 0, 0, 0};
		bool picking{false}; // a click on a track in the view puts it on the grade line of the route or takes it off
		std::vector<TTrack const *> members; // of the grade line picked, wherever they are
		std::tuple<int, std::size_t, std::size_t> members_of{-1, 0, 0};
		int selected{-1};
		int dragging{-1};
		// where the point was grabbed: the mouse there, the point against the mouse; the point moves once the mouse does
		ImVec2 drag_press{0.0f, 0.0f};
		glm::dvec2 drag_grab{0.0};
		bool drag_moved{false};
		int curve_grip{-1};
		bool panning{false};
		bool changed{false};
		double hover{-1.0};
		// under the cursor in the strip
		int hover_point{-1};
		int hover_grip{-1};
		bool hover_line{false};
		int shown{-2}; // point in the side panel
		bool show_remarks{false};
		float strip_top{-1.0f}; // the top of the strip over the 3d view, -1 while it isn't shown
		int edits{-1}; // of the tracks, when the route was last read
		std::string status;
		std::string error;
	};
	profile_state m_profile;
	std::vector<stored_profile> m_profiles;
	bool m_profiles_loaded{false};
	void profile_library_load();
	void profile_library_mark(std::vector<scene::layer_handle> Layers) const;
	// the last step takes the kept grade lines back to the library given, as they were before it changed them
	void profiles_to_history(std::vector<stored_profile> Library);
	// the kept grade lines back to the library given, the step changing them given up before it went to the history
	void profiles_restore(std::vector<stored_profile> Library);
	// the tracks whose grade line was fitted, by name, with the shape they had then, kept as "//$t" comment lines: a track
	// changed since, by hand or taken back, isn't fitted any more
	struct fitted_mark
	{
		scene::layer_handle layer{null_handle};
		std::uint64_t shape{0};
		bool hand{false};
	};
	std::map<std::pair<std::string, std::uint64_t>, fitted_mark> m_fitted; // by the name and the shape: scenery files have names used twice
	bool m_fitted_loaded{false};
	void fitted_load();
	void fitted_set(std::span<TTrack *const> const Tracks, bool const Hand = false);
	bool grade_fitted(TTrack const &Track);
	bool grade_hand(TTrack const &Track); // its grade line was edited with the profile tool, and it wasn't changed since
	bool nmt_stays(TTrack const &Track); // this putting of the tracks onto the terrain leaves it as it is
	static std::uint64_t fitted_shape(TTrack const &Track);
	int profile_find(bool &Reversed) const;
	bool profile_restore();
	bool profile_restore_parts();
	// the route a kept design was laid over, as it runs now; none when its paths moved or are gone
	std::optional<editor_track::route> profile_stored_route(stored_profile const &Entry, TTrack **From = nullptr, TTrack **To = nullptr) const;
	// the kept designs over the tracks moved, as by the grade lines shared, laid anew onto them where they part from them; returns how
	// many were, how many couldn't be without an error and are left as they were
	std::pair<std::size_t, std::size_t> profile_refit_stored(std::unordered_set<TTrack const *> const &Moved);
	void profile_store();
	void profile_forget();
	void profile_open_stored(std::size_t const Index);
	void profile_edited();
	// the radii of its neighbours were for the breaks of the grade it made, they follow the limits after it
	void profile_remove_point(int const Index);
	void render_profile_body();
	void render_profile_strip();
	void render_profile_header();
	void render_profile_empty();
	void render_profile_toolbar();
	void render_profile_points();
	void render_profile_source();
	bool render_profile_parameters();
	void render_profile_issues();
	void profile_open(TTrack *From, TTrack *To);
	void profile_open_run(TTrack &Track);
	void profile_take(editor_track::route Route, TTrack *From, TTrack *To);
	void profile_open_selection(std::vector<TTrack *> const &Tracks);
	void profile_follow_selection();
	void profile_resample();
	// the ground of the terrain model under the route, as it was measured before any earthworks
	void profile_sample_model();
	void profile_recognize();
	void profile_fit_ground();
	// depth of the foot of the ballast under the rail top, and its distance from the axis
	static std::pair<double, double> profile_ballast(TTrack const &Track);
	// false for a track with no trackbed of its own, as the switches of the older sceneries whose bed is an include
	static bool profile_own_bed(TTrack const &Track);
	void profile_shape_ground();
	std::pair<int, int> profile_generate_ground(std::vector<std::pair<double, double>> const &Beds, double const Reach);
	void profile_restore_ground();
	void render_profile_earthworks();
	void profile_check();
	// Terrain: the heightmap terrain follows the tracks changed. Bridges: stretches of the route over a bridge or a viaduct, the
	// paths over them cut off at their ends and set to the bridge environment
	void profile_apply(bool const Terrain = false, std::vector<profile::departure> const &Bridges = {}, double const Fewest = 0.0);
	// the terrain under the tracks changed by the last Edits steps of the history which changed tracks
	void profile_follow_terrain(std::size_t const Edits);
	void profile_fit_view();
	// the camera to the part of the route the plot shows; the plot to the part of the route the camera shows, its zoom kept
	void profile_frame_view();
	void profile_to_camera();
	void profile_after_undo();
	void profile_follow_edits();
	struct profile_view;
	void render_profile_canvas(float const Height);
	void profile_fit_exaggeration(profile_view const &View);
	void profile_navigate(profile_view const &View, bool const Hovered);
	bool profile_canvas_edit(profile_view const &View, bool const Hovered);
	void draw_profile_canvas(profile_view const &View, ImDrawList &Draw) const;
	void profile_canvas_tooltip() const;
	void render_profile_point();
	void draw_profile_overlay() const;

	// infrastructure along the track: objects bound to the paths follow their changes. bindings are kept in the
	// scenery files as "//$b" comment lines
	struct infra_candidate
	{
		infra::binding binding;
		double offset{0.0}; // sideways from the axis
		std::string reason;
		bool chosen{false};
		bool bound{false};
		TTrack *reader{nullptr};
		std::string event; // of that path
		std::string cell;
		bool loose{false};
		TTrack *nearer{nullptr};
		glm::dvec3 nearer_foot{0.0};
		bool unread{false};
	};
	struct infra_window
	{
		bool open{false};
		int scope{1}; // 0: the selected path, 1: the line through it, 2: the route of the vertical profile
		float reach{1500.0f};
		float corridor{8.0f};
		bool follow{true};
		bool show{true};
		std::vector<infra::rule> rules{infra::default_rules()};
		std::vector<TTrack *> tracks; // of the scope
		std::vector<infra_candidate> candidates;
		int filter{0};
		int read{0};
		int overruled{0};
		int unread{0};
		int elsewhere{0};
		int hovered{-1};
		std::string status;
		std::string error;
	};
	infra_window m_infra;
	std::vector<infra::binding> m_bindings;
	std::vector<std::pair<scene::layer_handle, std::string>> m_bindings_unresolved; // lines kept as they are
	bool m_bindings_loaded{false};
	std::vector<infra::object_state> m_infra_buffer; // states of the objects before the change in progress
	std::vector<std::pair<scene::instance_handle, std::string>> m_drive_buffer;
	bool m_infra_suspended{false};
	// the point objects which go with a path: the signals and the warning discs it reads, the SHP resonators, and the controls of the
	// block sections, the signs and the posts by the path nearest to them
	struct point_object
	{
		scene::instance_handle include{0};
		glm::dvec3 location{0.0};
		TTrack *reader{nullptr};
		TTrack *nearest{nullptr}; // of one no path reads
		infra::category group{infra::category::other};
	};
	std::vector<point_object> m_point_objects;
	std::size_t m_point_objects_revision{static_cast<std::size_t>(-1)};
	std::size_t m_point_objects_count{0};
	void infra_adopt(TTrack &Track);
	int infra_bound_count() const; // by the infra tool, not the ones a change of their track took along
	std::set<std::pair<scene::basic_node const *, scene::instance_handle>> m_infra_carried; // the objects their tracks moved since the tool cleared it
	std::string infra_carried_note(); // a line of the status telling how many, empty for none; clears them
	void infra_load();
	void infra_store();
	void infra_forget(scene::basic_node const *Node);
	std::vector<TTrack *> infra_scope() const;
	void infra_recognize();
	void infra_bind_chosen();
	void infra_unbind(std::vector<std::size_t> Indices);
	infra::binding *infra_find(infra::binding const &Binding);
	infra::object_state infra_state_of(infra::binding const &Binding) const;
	void infra_restore_state(infra::object_state const &State);
	void infra_buffer(infra::binding const &Binding, bool const Refresh);
	// editor_track::observer
	void track_captured(TTrack const &Track) override;
	void tracks_committed(std::vector<TTrack *> const &Tracks) override;
	void track_retired(TTrack &Track) override;
	void track_split(TTrack &Original, TTrack &Created, segment_data const &First) override;
	void track_renamed(TTrack const &Track, std::string const &Old) override;
	void infra_move(infra::binding &Binding);
	void infra_attach(EditorSnapshot &Snapshot);
	void render_infra_body();

	gauge_tool m_gauge{*this, *this, *this, *this};
	speed_tool m_speed{*this, *this, *this, *this};
	joints_tool m_joints{*this, *this, *this, *this};
	norms_tool m_norms{*this, *this, *this};
	vehicle_tool m_vehicle{*this, *this};
	hekto_tool m_hekto{*this, *this, *this, *this, *this, *this};
	fouling_tool m_fouling{*this, *this, *this, *this, *this};
	parallel_tool m_parallel{*this, *this, *this, *this};
	srk_tool m_srk{*this, *this, *this, *this, *this, *this};
	km_tool m_km{*this, *this, *this};
	AtpTool m_atp{*this, *this, *this};
	track_ride m_ride;
	minimap_tool m_minimap{*this, *this, m_ride};
	std::vector<editor_tool *> m_tools{&m_gauge, &m_speed, &m_joints, &m_norms, &m_vehicle, &m_hekto, &m_fouling, &m_parallel, &m_srk, &m_km, &m_atp, &m_ride, &m_minimap};

	void infra_rebase();
	void render_infra_search();
	void render_infra_candidates();
	void render_infra_bound();
	void draw_infra_overlay() const;

	bool m_route_dragging{false};
	alignment::design m_route_drag_from;
	float m_track_snap_radius{1.0f};
	bool m_track_align_tangent{true};
	bool m_track_drag_connected{true};

	// roads: a menu and a window of their own, independent from the edit modes of the toolset
	// what a click of the build tool would make
	struct road_plan
	{
		std::vector<segment_data> pieces; // axes of the pieces, in the order they're laid
		editor_road::loose_end snap; // loose end of a road or arm of a junction the road is led to
		editor_road::branch start; // junction made, or given another arm, for a road led out of the side of a road or out of a junction
		bool hasstart{false};
		editor_road::branch end; // the same for a road led into the side of a road or into a junction
		bool hasend{false};
		std::string error; // why there's nothing to make
	};
	struct road_tool
	{
		bool window{false}; // the road window is open, the left mouse button belongs to its tools
		bool lanes{true}; // lanes of the roads are drawn as trajectories
		int tool{0}; // 0: select, 1: build, 2: place
		road_node *selected{nullptr};
		junction_node *junction{nullptr}; // selected junction
		roadpoint_node *marker{nullptr}; // selected level crossing or traffic point
		std::vector<glm::dvec3> points; // selected points where the pieces meet or end
		bool dragpoints{false}; // the points where the pieces meet or end can be dragged; off they're only selected
		bool held{false}; // the left mouse button is down over the view
		bool dragging{false}; // a point where the pieces meet or end is dragged to another place
		glm::dvec3 dragfrom{0.0}; // where the dragged point was
		road_node::state settings; // layout shown in the window: of the selected piece, or of the pieces about to be built
		bool whole{true}; // layout changes go to every piece of the road the selected one belongs to
		bool varied{false}; // the selected piece is shown with lanes of its own for its end
		bool chain{false}; // the point to build from is set
		glm::dvec3 point{0.0}; // where the next piece starts
		glm::dvec2 direction{0.0, 1.0}; // the way it has to leave that point
		bool hasdirection{false};
		bool reversed{false}; // the pieces are laid from their ends, to carry on a road from its start
		double grade{0.0}; // slope the next piece has to start with, to carry on what it's attached to
		bool hasgrade{false};
		// the road being built leaves the side of a road, or a junction between its roads. the point to build from is the centre
		// of the junction, which gets made, or gets another arm, along with the first piece
		road_node *branchroad{nullptr};
		double branchat{0.0}; // value of the curve parameter of the axis of that road
		junction_node *branchjunction{nullptr};
		float offset{0.1f}; // height above the ground the roads are built at
		bool follow{true}; // built roads are led over the ground between the clicked points
		float crossingspeed{30.f}; // speed limit on the junctions being made
		float heightstep{0.1f}; // how much the selected points are raised or lowered at a time
		// Alt+LMB on a point dragged up or down: the heights of the selected points changed by the drag, applied when let go
		bool lifting{false};
		float lift_mouse{0.0f}; // where on the screen the drag began, pixels down
		double lift_scale{0.0}; // metres for a pixel at the point picked
		std::vector<double> lift_from; // the heights of the selected points when the drag began
		bool every_road{false}; // the terrain led to all the roads of the scenery, not only to the selected one
		float terrain_beside{1.5f}; // m of flat ground past each edge of the road before the slope begins
		bool terrain_grass{true}; // the grass of the terrain taken away under the road, so it doesn't stand out of the surface
		// the structures where the road runs under the formation of a track
		int structure_type{1}; // crossing::kind: a pipe, a box culvert, an arch, a frame, a slab, deck plate girders, through plate girders, a truss
		float structure_clearance{3.5f}; // m over the road to the soffit, the crown or the lowest steel
		float structure_width{0.0f}; // m between the walls, 0: as the road
		float structure_tile{2.0f}; // m the texture of a structure repeats over
		int structure_spans{1}; // piers between them when more than one
		int structure_parapet{0}; // on top of the faces: 0 as the kind has it, 1 nothing, 2 a railing, 3 a wall
		bool structure_fit{true}; // a structure with no room for the clearance asked for is built as high as the formation lets
		std::string structure_material{"beton001"}; // the one texture of the whole structure
		std::vector<std::string> structure_textures; // found under textures/ to choose from
		std::string structure_steel; // the texture of the girders, the railings and the tube; empty: a plain colour
		std::string structure_earth; // the texture of the earth heaped along a structure; empty: the terrain's material there
		std::vector<std::string> earth_textures; // found under textures/ to choose from for it
		std::string structure_note; // why the last structures weren't built where they weren't, shown over the button
		// the profile of a road evened out: the steepest grade, the smallest radii of the vertical curves over a hilltop and in a dip
		float maxgrade{6.0f}; // %
		float crest{1500.0f}; // m
		float sag{800.0f}; // m
		std::optional<std::array<float, 3>> pavedlimits; // the three above as they were before the road was made dirt, to go back to
		bool ring{false}; // the build tool makes roundabouts
		float ringradius{15.f}; // of the middle of the road going around
		std::string island{"none"}; // what the middle of a roundabout is covered with
		float bankgrade{1.5f}; // metres a bank led to the ground runs for each metre it drops
		// level crossings and traffic points
		int placekind{0}; // what the place tool puts down: 0: level crossing, 1: spawn point, 2: removal point, 3: pedestrian crossing
		std::array<roadpoint_node::state, 4> placing; // what the next point of each kind is going to be like
		float stopmargin{5.f}; // distance from the outermost track of a new crossing to the places the vehicles stop at
		roadpoint_node::state target; // the point a click of the place tool would make at the moment
		bool hastarget{false};
		glm::dvec3 targetdirection{0.0}; // the way the traffic goes there
		std::string targetnote; // what's worth knowing about that point, or why there's none
		glm::dvec3 aimed{0.0}; // where the cursor was when the target was worked out, and for what kind of point
		int aimedkind{-1};
		std::array<char, 4096> vehicles{}; // vehicles to add to the set of a spawn point, written the way they're put in a scenery
		road_plan plan; // what a click would make at the moment, worked out once a frame for display
		glm::dvec3 hover{0.0}; // point of a road or a junction under the cursor a road can be led out of
		bool hashover{false};
		glm::dvec3 mouse{0.0};
		std::string status;
	};
	void render_road_tool_options();
	// the change of the road tool
	void road_choose_tool(int const Tool);
	void render_road_selection();
	bool render_road_layout(road_node::state &State);
	bool render_road_material(char const *Label, std::string &Value);
	static bool render_texture_angle(std::optional<float> &Angle);
	void road_surface_type_changed(road_node::state &State);
	bool render_road_unevenness(road_node::state &State) const;
	void render_junction_layout(junction_node &Junction);
	void junction_apply(junction_node &Junction, junction_node::state const &State);
	// leads the banks of the corners of a junction to the ground beside it
	void junction_bank_to_ground(junction_node &Junction);
	// how far from specified point, and how far down, a slope of the grade set for the banks gets to the ground.
	// Outwards: the way the slope leads, seen from above
	std::pair<float, float> bank_reach(glm::dvec3 const &Edge, glm::dvec3 const &Outwards) const;
	void draw_road_overlay() const;
	void update_road_tool();
	void road_click();
	// the point where pieces meet or end nearest to the cursor on the screen, within a few pixels; it's found under the
	// terrain too, where the click on the ground doesn't get near it
	bool road_joint_on_screen(glm::dvec3 &Joint) const;
	// Alt+LMB: the drag of the heights of the selected points begun on a point, and finished
	bool road_lift_start();
	void road_lift_finish();
	double road_lift_offset() const;
	// parts of the road, the sweep and the turntable tools: of their windows, their clicks and what they draw over the view
	// what's selected in the road tool, and what a road was to be led out of, forgotten once it's removed
	void road_forget_removed();
	bool render_spawn_set(roadpoint_node::state &State);
	bool render_junction_surface(junction_node::state &State);
	bool render_junction_kerb(junction_node::state &State);
	bool render_junction_side(junction_node::state &State);
	bool render_junction_banks(junction_node &Junction, junction_node::state &State, bool &Changed);
	bool render_junction_median(junction_node::state &State);
	// a road being led from the point to build from to the cursor
	struct road_lead;
	void road_click_joint(glm::dvec3 const &Joint);
	void road_click_select(glm::dvec3 const &Ground);
	bool road_carry_on(editor_road::loose_end const &End, glm::dvec2 const &Outwards);
	bool road_start_off(glm::dvec3 const &Ground);
	void road_click_start(glm::dvec3 const &Ground);
	void road_click_build();
	void road_bank_side(road_node::state &State, int const Side) const;
	bool render_road_end_lanes(road_node::state const &State, std::array<int, 2> &Counts);
	bool render_road_lane_counts(road_node::state &State);
	bool render_road_surface_type(road_node::state &State);
	bool render_road_surface(road_node::state &State);
	bool render_road_side(char const *Label, road_node::side_data &Data);
	bool render_road_kerbs(road_node::state &State);
	bool render_road_bank_lead();
	bool render_road_banks(road_node::state &State, bool &Changed);
	bool render_road_median(road_node::state &State);
	void render_road_build_options();
	void render_roadpoint_selection();
	void render_road_heights();
	void render_road_point_shape(editor_road::piece_end const &End);
	void render_road_points_selection();
	void render_junction_selection();
	void render_road_piece_selection();
	// what the road tools draw over the view
	struct road_overlay;
	void render_sweep_models();
	// finds the variants of the textures the Count parameters of the template are parts of the names of
	void sweep_template_variants(std::string const &Model, int const Count);
	void sweep_template_load(std::string const &Model);
	void render_sweep_parameter(std::size_t const Index);
	void render_sweep_parameters();
	void render_sweep_platform();
	void render_sweep_lay();
	void render_sweep_place();
	void render_sweep_flags();
	void render_sweep_stretch();
	void render_sweep_copies() const;
	// the line a model is laid on where it stands
	struct bend_line;
	bool render_bend_anchors();
	bool render_bend_track(sweep_node const &Sweep, sweep_node::state &State) const;
	bool render_bend_place(sweep_node const &Sweep, sweep_node::state &State, double const Stretch) const;
	bool render_bend_platform(sweep_node::state &State) const;
	bool render_bend_settings(sweep_node const &Sweep, sweep_node::state &State, double const Stretch);
	void render_bend_end(sweep_node &Sweep, float const Half);
	void render_bend_edited(sweep_node &Sweep);
	void render_bend_source_track();
	void render_bend_source_settings();
	void render_bend_source(bend_source const &Source);
	void render_bend_nearby(TTrack const *Track);
	void render_bend_new(TTrack const *Track);
	void bend_hover_handles(sweep_node const &Sweep);
	void bend_hover();
	void bend_drag_finish(sweep_node &Sweep);
	bool bend_drag_end(sweep_node::state &State);
	bool bend_drag_lift(sweep_node::state &State);
	bool bend_drag_along(sweep_node::state &State);
	void render_turntable_settings();
	void render_turntable_fit(int const Index);
	void render_turntable_fits();
	void render_turntable_selected(TTrack &Table);
	void render_turntable_templates();
	void render_turntable_new(TTrack const *Selected);
	// what the turntable tool draws over the view
	struct turntable_overlay;
	std::vector<int> turntable_slots(TTrack const &Table, std::string &Events);
	// the vertical profile of the selected road in a window of its own: the road and the ground along it, the nodes (the points
	// where its bezier parts meet or end) picked in the graph or in the view and dragged up or down, and what's made of them:
	// level, one grade, a vertical curve, over the ground, up or down by, evened out (editormoderoadprofile.cpp)
	struct road_profile_view
	{
		bool open{false};
		road_node *road{nullptr}; // the profile shown is of the road this piece belongs to
		// the id of that piece: another road made at the address of one which is gone (another scenery loaded) isn't taken for it
		UID road_id{};
		void follow(road_node *Road);
		std::vector<float> runs; // m from the start of the road, seen from above
		std::vector<float> heights; // of the road
		std::vector<float> ground_runs; // where the ground was looked up
		std::vector<float> ground; // under it, NaN where there's none
		std::vector<float> node_runs;
		std::vector<float> node_heights;
		std::vector<glm::dvec3> node_positions;
		std::vector<char> selected; // of the nodes
		std::vector<glm::dvec3> synced; // the points of the road tool as they were last matched to the nodes
		std::size_t history{0}; // length of the undo history the profile was read at
		std::size_t history_changes{0}; // and m_history_changes then
		int exaggeration{4}; // index of the stretch of the heights: fit, 1, 2, 5, 10, 20, 50
		bool dragging{false}; // nodes dragged up or down in the graph
		float drag_mouse{0.0f};
		float drag_scale{0.0f}; // metres for a pixel of the graph
		bool boxing{false}; // a stretch being boxed in the graph
		ImVec2 box_from{0.0f, 0.0f};
		int op{0}; // 0 level, 1 one grade, 2 a vertical curve, 3 over the ground, 4 up or down by, 5 evened out
		float level{0.0f}; // m
		float grade{2.0f}; // %
		bool grade_ends{true}; // the grade from the first selected node to the last, not the one typed in
		float radius{2000.0f}; // m, of the vertical curve
		float offset{0.3f}; // m over the ground
		float shift{-0.5f}; // m up or down
		int road_class{2};
	};
	road_profile_view m_road_profile;
	void road_profile_window_open();
	void road_profile_window_toggle();
	void road_profile_sample();
	void road_profile_select_points();
	// the heights and the grades of the nodes of the road written into its pieces, as one step of the history
	bool road_profile_commit(road_node *Road, std::vector<double> const &Heights, std::vector<double> const &Grades);
	// the whole road evened out by the grade and the radii set
	void road_profile_smooth();
	// the terrain shaped to the road with a modifier, the way the formation of a track does: under the roadway and its shoulders
	// flat at the surface, with slopes 1:n to the ground beside; of the selected road or of all of them
	void road_terrain(bool Remove);
	// at every crossing of the selected road with the formation of a track (a modifier of the terrain along it), where the road
	// runs under it: an arch, a frame viaduct or a box culvert with its faces along the track and the wing walls along the slopes,
	// the ground before the faces cut away; written as models of their own with the outlines of their holes beside them.
	// Remove: the ones of the road taken away and their holes closed
	void road_structures(bool Remove);
	// the roads the terrain is led to: all of them, or the selected one with the pieces it goes on in
	std::vector<road_node *> roads_chosen() const;
	// the modifiers a road shapes the terrain with, in parts where a stretch is left alone
	void road_modifiers(road_node const &Road, std::vector<heightmap::modifier> &Out, std::size_t &UnderTracks);
	// the terrain led to the selected road alone
	void road_lead_selected();
	// the models whose names begin with any of the prefixes taken away in a step of the history, the holes of them closed; how many
	std::size_t structures_remove(std::vector<std::string> const &prefixes, std::string const &Folder);
	// the model of a structure written and put in the scenery; nullptr if it couldn't be written
	TAnimModel *structure_write(std::string const &Folder, std::string const &Models, std::string const &Name, glm::dvec3 const &At, crossing::result const &Made);
	// the files of structures of this scenery no model uses deleted
	void structure_files_cleanup();
	// room made in the history for so many steps, and its length then; the steps added since that length made one for Ctrl+Z
	std::size_t history_room(std::size_t Steps);
	void history_join_since(std::size_t Before);
	// the terrain within the outline raised to the height at least: over a structure under an embankment
	// the ground of the cells of the grid cut out whole round the holes of a structure, put into its model: the terrain's own
	// triangles on its last heights, cut along the edges of the holes, textured with the material covering most of the chunk
	void ground_of_structure(crossing::result &Made);
	void raise_terrain(std::vector<glm::dvec2> const &Outline, double Height);
	// the textures of walls under textures/, to choose the one of the structures from
	void structure_textures_search(bool Earth);
	// the kind and the settings chosen as it will be built, turned round by dragging it
	static void render_structure_preview(crossing::options const &Options);
	// the sections of the road profile window: the terrain led to the road shown there, and the structures under the tracks
	void render_road_terrain_options(road_node *Road);
	void render_road_structure_options(road_node *Road);
	void render_structure_kind();
	void render_structure_textures();
	// What done with the road selected for it, the profile sampled anew afterwards
	void on_profile_road(road_node *Road, std::function<void()> const &What);
	// what's chosen in the window done to the selected nodes
	void road_profile_operation();
	void render_road_profile_window();
	void road_select(road_node *Road);
	void junction_select(junction_node *Junction);
	void road_apply();
	void render_road_barriers();
	void road_barriers_apply(std::vector<road_barrier::entry> const &Barriers);
	bool road_delete();
	bool road_split();
	void road_cancel();
	// sets the width of the road at the selected points, or the height of each of them
	void road_point_width(float const Width);
	void road_point_heights(std::vector<double> const &Heights);
	void road_drag_end();
	// the roll of the road at the selected points, % of the width: positive lowers the inside of the bend there (on a straight
	// the right side, going the way the first piece at the point goes); Auto: the roll the bend calls for at the speed of the road
	void road_point_roll(double const Percent, bool const Auto);
	bool road_points_apply(std::vector<std::pair<road_node *, road_node::state>> const &Changes, std::vector<std::pair<junction_node *, junction_node::state>> const &Junctions);
	// takes the selected points out of their roads
	bool road_points_delete();
	// puts a roundabout around specified point
	void road_roundabout(glm::dvec3 const &Ground);
	// leads the banks of the selected piece, or of the whole road, to the ground beside it
	void road_bank_to_ground();
	// level crossings and traffic points
	void roadpoint_select(roadpoint_node *Point);
	// works out the point a click of the place tool would make. Fresh: even if the cursor is where it was the last time
	void roadpoint_aim(bool const Fresh);
	void roadpoint_place();
	void roadpoint_apply(roadpoint_node &Point, roadpoint_node::state const &State);
	// Point: the point the controls are for, nullptr for the one about to be made
	bool render_roadpoint_layout(roadpoint_node::state &State, roadpoint_node const *Point);
	// Fresh: the ground which wasn't looked up yet is gathered on the spot, instead of a bit of it each frame
	road_plan road_preview(bool const Fresh);
	// Firstgrade, Lastgrade: slopes the road has to start and end with, nullptr for none
	void road_profile(std::vector<segment_data> &Pieces, double const *Firstgrade, double const *Lastgrade, bool const Fresh) const;
	// height of the ground under each of the points, with the roads not taken for the ground. a point with nothing under it keeps its height
	// Found: set for the points which have the ground under them
	std::vector<double> ground_heights(std::vector<glm::dvec3> const &Points, bool const Fresh, std::vector<char> *Found = nullptr) const;
	void push_road_snapshot(editor_road::record Record);
	void restore_road_snapshot(EditorSnapshot const &Snapshot, std::vector<EditorSnapshot> &Opposite, bool const Undo);
	road_tool m_roadtool;

	// level crossings (editormodecrossing.cpp): a road changed, or a rail track it crosses, brings the road to the rails once the change
	// is done (no button held): over each track in the plane of the heads of its rails, the approaches graded in (editorLevelCrossing.hpp),
	// as a step of the history joined to the change, and told in the status line. The roads of the scenery as it was opened stay as
	// they are until they or the tracks they cross are changed
	struct crossing_state
	{
		std::vector<road_node *> roads; // changed since the last look
		std::vector<TTrack *> tracks;
		std::vector<std::pair<glm::dvec3, TAnimModel const *>> panels; // crossing panels changed: where each was, and the model
		std::uint64_t serial{0}; // the last step of the history when the first of them was changed
		std::uint64_t armedserial{0}; // and when the scenery was open
		bool busy{false}; // the crossings being laid: their own step isn't a change to look at
		bool armed{false}; // the scenery is open: the tracks committed while it loads don't count
		std::string last; // what the last crossing laid told, for the self-test
		road_node *fixed{nullptr}; // the road whose refusal had its fix applied: its outcome told first by the next look
		// a crossing refused for the cant of a track: the fix offered, the cant of the track lowered to what the crossing allows
		struct cant_fix
		{
			TTrack *track{nullptr};
			road_node *road{nullptr};
			double cant{0.0}; // mm, as it is
			double allowed{0.0};
			double radius{0.0}; // m, of the track there, 0 straight
			double speed{-1.0}; // km/h the track can be run at with the cant lowered, -1: no limit
		};
		std::optional<cant_fix> fix;
		// a crossing refused for a cant ramp: the track, and how far along it the ramp goes either way from the crossing
		struct ramp_refusal
		{
			TTrack *track{nullptr};
			road_node *road{nullptr};
			double back{0.0}; // m along the track to where the ramp starts, against the way the track goes
			double ahead{0.0}; // to where it ends
		};
		std::optional<ramp_refusal> ramp;
		// a crossing refused for the break of the grade line of the road at the heads of two tracks side by side (Dz.U. 2025 poz. 1105, annex
		// 5 pt 3): the two fixes offered. The one track brought by its grade line to the level which puts the heads of both in one plane
		// (pt 1), or the cants of both lowered to what keeps the break to 5%
		struct break_refusal
		{
			road_node *road{nullptr};
			TTrack *first{nullptr}, *second{nullptr}; // in the order of the road
			double value{0.0}; // the break, a fraction
			// the level: the track moved, up by how much (m), where along it, the ramps either way; or why it can't be
			TTrack *moved{nullptr};
			glm::dvec3 point{0.0}; // where the road crosses it
			double raise{0.0};
			double flat{0.0}; // m either way of the crossing kept at the new level
			double ramp{0.0}; // m of each ramp
			std::string unlevelled;
			// the cants: the share of both kept, the most cant it leaves (mm), the speed it takes (km/h, -1 no limit)
			double share{1.0};
			double cant{0.0};
			double speed{-1.0};
		};
		std::optional<break_refusal> breaks;
		road_node *laid{nullptr}; // the road of the crossing laid last, for its panels
		int defects{-1}; // what the last check of a crossing found (crossingholes), -1: none checked
		int system{0}; // the panels offered for it: 0 CBP made of their drawings, 1 the models of the game
	};
	crossing_state m_crossing;
	void crossings_changed(std::vector<TTrack *> const &Tracks);
	void crossings_changed(editor_road::record const &Record);
	// a crossing panel about to be moved, added or taken away
	void crossings_changed(TAnimModel &Model);
	void crossings_update();
	// the roads made again, which cuts them along the rails where they lie in the plane of the heads (world/RoadCrossing.h)
	void crossings_reshow(std::vector<road_node *> const &Roads);
	// the roads across the tracks, and the ones cut along them before
	std::vector<road_node *> crossings_near(std::vector<TTrack *> const &Tracks) const;
	// after an undo or a redo: the roads across the tracks put back made again, nothing laid anew
	void crossings_after_history();
	std::string crossing_summary(level_crossing::design_result const &Result) const;
	// the window of a crossing refused for the cant, with its fix
	void render_crossing_fix();
	// the cant of the track lowered to what the crossing allows: over the curve it lies in, its ramps scaled with it, the speed of its tracks
	// limited to what the cant left takes, one step of the history; the crossing is laid then. returns: what was done, to tell
	std::string crossing_lower_cant();
	// the fixes of a crossing refused for the break of the grade line at the heads of two tracks side by side, one step of the history
	// each, the crossing laid then: the one track brought to the level of the plane of the other by its grade line, a level stretch over
	// the crossing and ramps within the norms of the track (PLK ST-T1-A6 tab. 10.1 and 10.2) either way of it; or the cants of both lowered
	// alike to what keeps the break to 5%, over their curves, as crossing_lower_cant() does. returns: what was done, to tell
	std::string crossing_level_tracks();
	std::string crossing_lower_for_breaks();
	// the cants of the curves the tracks lie in scaled by the share, the speed of each limited (Speeds, -1 none), one step of the history;
	// returns what was done, Allowed the cant it leaves to tell
	std::string crossing_scale_cants(std::vector<TTrack *> const &Tracks, double const Share, std::vector<double> const &Speeds, double const Allowed);
	// crossing panels on the crossing of the road, per track: the inner one between the rails, the outer ones outside each rail, each
	// bent along the track as a model laid along it (the bend tool), so it follows its curve, its grade and its cant; the road leaves its
	// surface out under them. Inner "cbp": the panels CBP made of their drawings (world/CrossingPanels.h), rows of 3 m panels long
	// enough for the road, their joints over the sleepers, on the curves of R 600 m and more; otherwise the models named. One step of
	// the history. returns: what was done, to tell
	std::string crossing_lay_panels(road_node &Road, std::string const &Inner, std::string const &Outer);
	selftest_result selftest_crossing(std::string const &command, std::istringstream &words);
};
