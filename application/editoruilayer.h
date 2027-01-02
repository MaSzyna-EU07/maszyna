/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include "application/uilayer.h"
#include "application/editoruipanels.h"
#include "application/editoruimodel.h"
#include "editor/editorIslands.hpp"
#include "editor/editorCommands.hpp"

#include <array>
#include <string>
#include <string_view>
#include <unordered_map>

namespace scene
{

class basic_node;

}

struct ImGuiDockNode;
struct ImGuiTabBar;
struct ImGuiWindow;

class editor_ui : public ui_layer
{

  public:
	// constructors
	editor_ui();
	// the windows of the editor, each an entry of the table; the View menu has them
	void render_windows_entries();
	// methods
	// updates state of UI elements
	void update() override;
	void set_node(scene::basic_node *Node);
	// eu07 -model: the model alone, the windows of the scenery (its layers, its tree, the node bank) closed for this session; the
	// menu opens them again, and the layout the editor keeps isn't changed
	void ShowModelOnly();
	scene::basic_node *node() const
	{
		return m_node;
	}
	// include of a scenery template to show in the node properties in place of a node; nullptr if there's none
	void set_include(include_selection *Include);
	void add_node_template(const std::string &desc);
	float rot_val() const;
	bool rot_from_last() const;
	functions_panel::rotation_mode rot_mode() const;
	const std::string *get_active_node_template(bool bypassRandom = false);
	nodebank_panel::edit_mode mode() const;
	void set_mode(nodebank_panel::edit_mode const Mode);
	// the settings of the brush of models
	brush_object_list const &brush() const;
	// node bank and model set access (set selection widgets, set contents)
	nodebank_panel &nodebank()
	{
		return m_nodebankpanel;
	}
	// a template was clicked in the node bank since the last call; the insert tool then inserts it, not a random one of its set
	bool bank_picked();
	// rotation settings widgets, for tools drawn by the editor mode
	void render_rotation_controls();
	// draws the area fill settings in its node bank tab (the fill state lives in the editor mode)
	void set_fill_options(std::function<void()> Renderer)
	{
		m_filloptions = std::move(Renderer);
	}
	// the open track window takes the mouse over, whichever toolset tab is chosen
	// the title of the tool options of the tracks; empty: "Tracks"
	// whether the tool in use has anything for the gizmo to move
	void set_gizmo_offered(bool const Offered) { m_gizmooffered = Offered; }
	// whether the tool of the tracks has anything to show of the selection: with nothing the island of the inspector isn't there
	void set_inspector_offered(bool const Offered) { m_inspectoroffered = Offered; }
	// the name over the selection where it isn't the one node picked; empty: the name of that node
	void set_selection_title(std::string Title) { m_selectiontitle = std::move(Title); }
	void set_track_title(std::string Title) { m_tracktitle = std::move(Title); }
	void set_track(bool const Track)
	{
		m_track = Track;
		// the models of the node bank aren't laid with the track tools
		m_nodebankpanel.suppressed = Track;
	}
	// draws menus of the editor mode in the menu bar, past the ones of the user interface
	void set_menu_options(std::function<void()> Renderer)
	{
		m_menuoptions = std::move(Renderer);
	}
	// draws the tools of the editor mode in the toolbar under the menu
	void set_toolbar_options(std::function<void()> Renderer)
	{
		m_toolbaroptions = std::move(Renderer);
	}
	// draws the edit menu of the editor mode, next to the file menu
	void set_edit_menu(std::function<void()> Renderer)
	{
		m_editmenu = std::move(Renderer);
	}
	// draws the items of the editor mode in the tools menu, after the common ones
	void set_tools_menu(std::function<void()> Renderer)
	{
		m_toolsmenu = std::move(Renderer);
	}
	// draws the entry of a menu for a command of the table and runs it when clicked (editor_mode::command_menu_item)
	void set_command_item(std::function<void(editor_commands::command)> Renderer)
	{
		m_commanditem = std::move(Renderer);
	}
	// draws the fields of work of the editor mode in a row above the toolbar
	// colour of the work mode as 0xRRGGBB, for the accents of the rounded palettes
	void set_accent_source(std::function<int()> Source)
	{
		m_accentsource = std::move(Source);
	}
	// the capsule of the islands: the plate of the work mode, its tools, undo and redo
	void set_capsule(std::function<void()> Renderer)
	{
		m_capsule = std::move(Renderer);
	}
	void set_workspace_bar(std::function<void()> Renderer)
	{
		m_workspacebar = std::move(Renderer);
	}
	// draws the gizmo settings in the toolset window (the gizmo state lives in the editor mode)
	void set_gizmo_options(std::function<void()> Renderer)
	{
		m_gizmooptions = std::move(Renderer);
	}
	// draws the array settings in the toolset window (the array state lives in the editor mode)
	void set_array_options(std::function<void()> Renderer)
	{
		m_arrayoptions = std::move(Renderer);
	}
	void set_bend_options(std::function<void()> Renderer)
	{
		m_bendoptions = std::move(Renderer);
	}
	void expand_bend()
	{
		m_bendexpand = true;
	}
	// actions of the file menu, performed by the editor mode
	void set_file_actions(std::function<void()> Save, std::function<void()> Export);
	// "Drive the nearest vehicle" of the File menu (Shift+F11)
	void set_drive_action(std::function<void()> Drive) { m_drive = std::move(Drive); }
	// "Export to .scn" of the File menu, shown while the maps of the scenery are read from the packages of the world source: whether
	// they are, and the export
	void set_export_scn_action(std::function<bool()> Available, std::function<void()> Export)
	{
		m_exportscnavailable = std::move(Available);
		m_exportscn = std::move(Export);
	}
	// "Merge sceneries..." of the File menu
	void SetMergeSceneries(std::function<void()> Merge) { m_mergesceneries = std::move(Merge); }
	void set_new_scenery(std::function<void()> New) { m_newscenery = std::move(New); }
	void set_open_scenery(std::function<void()> Open) { m_openscenery = std::move(Open); }
	// told of each change of a model made in the inspector, see itemproperties_panel::onChange
	void OnModelChange(std::function<void(TAnimModel &, std::string const &)> Change) { m_itempropertiespanel.onChange = std::move(Change); }
	// the fields of the selected element for its card, the same ones the inspector has
	bool RenderCardFields() { return m_itempropertiespanel.RenderCardFields(); }
	void set_memcell_focus(std::function<void(scene::basic_node *)> Focus) { m_memcellspanel.focus = std::move(Focus); }
	void set_model_focus(std::function<void(glm::dvec3 const &, double)> Focus) { m_modelpanel.focus = std::move(Focus); }
	// the window of an EU07M model shows its own gizmo, of the node picked in it, in place of the one of the editor
	bool model_gizmo_shown() const { return m_modelpanel.gizmo_shown(); }
	// the last press in the 3d view went to that gizmo or to a mark of a light of the model, not to picking a node
	bool model_took_press() const { return m_modelpanel.took_press(); }
	bool select_model_node(std::string_view Name) { return m_modelpanel.select_node(Name); }
	// the field of work of the models: the model shown and edited there
	eu07m_model_panel &model_panel() { return m_modelpanel; }
	// the inspector offers to edit the model selected in the field of work of the models
	void set_edit_model(std::function<void()> Edit) { m_editmodel = std::move(Edit); }
	// draws the base layers under the scenery at the bottom of the layers window (they live in the editor mode)
	void set_base_layers(std::function<void()> Renderer) { m_layerspanel.base_layers = std::move(Renderer); }
	void show_layers()
	{
		m_layerspanel.is_open = true;
		m_layerspanel.focus = true;
	}
	// the plain question of the simulator about quitting (F10) closed, for the editor to ask its own: true if it was open
	bool take_quit_question()
	{
		if (false == quit_asked())
			return false;
		toggle_quit();
		return true;
	}
	// part of the main window between the docked windows, where the 3d view is seen; for the overlays placed in it
	static glm::vec2 view_min()
	{
		return m_viewmin;
	}
	static glm::vec2 view_max()
	{
		return m_viewmax;
	}
	// the strip of the hints of the tool lies at the bottom of the view from this height up: the caption of the status goes above it
	static void bottom_taken(float const Top)
	{
		m_bottomtaken = Top;
		m_bottomframe = ImGui::GetFrameCount();
	}
	// part of the main window where the 3d view is seen, under the floating islands as well; what's drawn over the view is clipped
	// to it. without the islands it is the part between the docked windows, as view_min() and view_max()
	static glm::vec2 view_clip_min()
	{
		return m_viewclipmin;
	}
	static glm::vec2 view_clip_max()
	{
		return m_viewclipmax;
	}
	// in the light and the dark palettes the windows of the editor float over the 3d view at fixed places, as islands:
	// the capsule of the work mode and its tools at the top left, the rail of the scene windows under it, the tool and the
	// selection on the right, the scene or the layers as a drawer by the rail, the node bank as a tray at the bottom
	enum class island
	{
		capsule,
		rail,
		tool,
		inspector,
		drawer,
		bank,
		sets
	};
	enum class drawer
	{
		none,
		scene,
		layers
	};
	// how the windows of the editor are laid out: docked around the 3d view, or floating over it as islands
	enum class layout_mode
	{
		docks,
		islands
	};
	// the layout that goes with the colours: the flat palettes dock, the rounded ones lay out the islands
	static layout_mode layout_of(int const Palette)
	{
		return rounded_palette(Palette) ? layout_mode::islands : layout_mode::docks;
	}
	// the windows are islands, not docked
	static bool islands();
	// for the self-tests: the layout in use, the kept layout of the docks, the dock of each window of the editor and the free view
	static std::string docks_report();
	// places the window begun next as the island. returns: false if the windows are docked (the flat palettes)
	static bool place_island(island const Which);
	// flags of a window kept at its place
	static int island_flags();
	// a soft shadow under the window being drawn
	static void island_shadow();
	// called before the floating window Name (its stable name, "###...") is begun: its title bar stays where it can be grabbed
	// and its window closed. under the main menu and clear of the islands, and after the main window changed its size (windowed
	// and full screen) the window goes back to the middle of the free view. while it is being dragged it is left alone
	static void keep_title_reachable(char const *Name);
	// a floating window shown for the first time, with no place of its own kept in imgui.ini nor given by its code, goes into the
	// middle of the free part of the 3d view (between the islands, or between the docked windows), where it covers the least of
	// the other floating windows, and no larger than that part. moved afterwards, it is kept where it was put
	static void place_new_windows();
	static drawer shown_drawer()
	{
		return m_drawer;
	}
	// an Esc pressed now puts the open drawer of the rail away, and so isn't the editor's to act on
	static bool drawer_takes_escape();
	static void show_drawer(drawer const Which)
	{
		m_drawer = Which;
	}
	// the node bank is in the tray: for the modes which insert models, or brought there from the rail
	static bool tray_shown()
	{
		return m_trayshown;
	}
	// the model sets window shares the tray with the node bank
	static void sets_shown(bool const Shown)
	{
		m_setsshown = Shown;
	}
	// tools of the track mode in the tool options window, the selected path in the inspector
	void set_track_options(std::function<void()> Tools, std::function<void()> Selection)
	{
		m_tracktools = std::move(Tools);
		m_trackselection = std::move(Selection);
	}
	// fields of work of the editor mode besides the edit modes, chosen in its toolbar: their tools are drawn in the tool options window,
	// what they have selected in the inspector. the terrain is shown over the track mode, the roads give way to it
	enum class workspace
	{
		none,
		roads,
		terrain,
		models,
		power,
		geotools,
		count_
	};
	void set_workspace(workspace const Workspace)
	{
		m_workspace = Workspace;
		auto const &[content, title]{m_workspacebank[static_cast<std::size_t>(Workspace)]};
		m_nodebankpanel.stand_in(content, title);
	}
	// content of the window of the node bank while the field of work is chosen, in place of the node bank
	void set_workspace_bank(workspace const Workspace, std::function<void()> Content, std::string Title)
	{
		m_workspacebank[static_cast<std::size_t>(Workspace)] = {std::move(Content), std::move(Title)};
	}
	void set_workspace_options(workspace const Workspace, std::function<void()> Tools, std::function<void()> Selection = {})
	{
		m_workspacetools[static_cast<std::size_t>(Workspace)] = std::move(Tools);
		m_workspaceselection[static_cast<std::size_t>(Workspace)] = std::move(Selection);
	}
	// selection of a node in the scene window; Focus is set when the camera is to fly to it
	void set_scene_select(std::function<void(scene::basic_node *, bool)> Select)
	{
		m_sceneselect = std::move(Select);
	}
	// pins of the docks: an unpinned dock hides its windows in a strip at the edge of the main window, and they come out over the 3d view
	// when their tab in the strip is pointed at or clicked. the shortcut unpins all docks, or pins them back
	void toggle_docks()
	{
		// the islands have no docks to unpin (Ctrl+Space would only take apart the layout of the flat palettes, kept for them)
		if (false == islands())
			m_dockstoggle = true;
	}
	// the unpinned docks are kept in imgui.ini along with the layout; the handler has to be there before the file is read
	static void register_settings();
	// the commands of the windows of the editor (editor/editorCommands.hpp): run one, whether its window is open, whether it can be
	// run in the layout in use. returns: false if it isn't a command of the windows, or can't be run now
	bool window_command(editor_commands::command const Id);
	bool window_command_on(editor_commands::command const Id) const;
	bool window_command_enabled(editor_commands::command const Id) const;
	// shows outcome of an operation in the layers window
	void set_status(std::string_view const Status, bool const Error = false);
	// the same in the colour of a warning: allowed, with a condition told
	void set_warning(std::string_view const Status);
	// a warning after an operation done: added to its status, shown by the cursor for a while
	void set_notice(std::string const &Notice);
	// the refusal or warning by the cursor taken away before its time, when what it tells of was taken back
	void drop_refusal() { m_refusal.clear(); }
	// a refusal told by the cursor only, the tool that refused telling it in its own panel: not in the status line as well
	void set_refusal(std::string_view const Refusal);
	// an error told goes with the tool it was about, from the status line too
	void drop_error();
	// what the cursor tells while it's shown, and the status line; for the expectations of the self-test
	std::string refusal_shown() const;
	std::string const &status_line() const { return m_layerspanel.status; }
	// what the mode draws with the status, a lasting state with a button of its own, while Shown says there is one
	void set_status_extra(std::function<bool()> Shown, std::function<void()> Renderer)
	{
		m_statusextrashown = std::move(Shown);
		m_statusextra = std::move(Renderer);
	}

  private:
	// methods
	void render_refusal() const;
	void render_mode_options(nodebank_panel::edit_mode const Mode);
	// windows of the editor drawn by the user interface itself
	// saves the scenery with the queued Ctrl+S, once the field being typed in gave what was typed
	void saveQueued();
	void renderWorkspacebar() const;
	void renderToolbar() const;
	void renderStatusbar() const;
	void render_tool_options();
	// the heading of the tool options and the options themselves; Active: the field of work whose options they are, none for those of the mode
	char const *toolOptionsName(nodebank_panel::edit_mode const Mode, workspace const Active) const;
	void renderGizmoOptions() const;
	void renderActiveTools(nodebank_panel::edit_mode const Mode, workspace const Active);
	void render_inspector();
	// what the inspector tells of the selection
	void renderSelection();
	void render_scene();
	// the list of the models: those which match the filter, or all by their layers and groups; From, To: a range of the entries
	void renderSceneMatches(std::string const &Filter);
	void renderSceneLayers();
	void renderSceneGroups(std::size_t const From, std::size_t const To);
	void renderSceneRows(std::size_t const From, std::size_t const To);
	void scene_rebuild();
	void scene_row(std::size_t const Entry);
	void render_menu_contents() override;
	bool f10_asks_to_quit() const override { return false; }
	// the buttons of the window at the right end of the menu bar: minimise, full screen or back, close
	void render_window_buttons() const;
	// the entry of a menu for a command of the table, drawn and run by the editor mode
	void command_item(editor_commands::command const Id) const;
	int palette() const override;
	int accent() const override;
	// the docks and the islands change places before the frame, while imgui is between frames
	void before_frame() override;
	void render_dockspace() override;
	void render_() override;
	// docks the windows of the editor in their default places
	void build_default_layout(unsigned int const Dockspace) const;
	// unpinned docks: at the start of the frame the windows are hidden, docked back or placed over the view, at its end the strips and pins are drawn
	void autohide_begin();
	bool autohide_toggle_docks();
	static void autohide_drop_docked();
	void autohide_put_away();
	void autohide_hide_rest() const;
	void autohide_place();
	void autohide_strips();
	void autohide_tab_input(unsigned int const Window, bool const Hovered);
	void autohide_pins();
	void autohide_show(unsigned int const Window, bool const Focus);
	void autohide_pin(std::size_t const Group) const;
	static void autohide_node(ImGuiDockNode *Node);
	static std::size_t autohide_group_of(unsigned int const Window);
	static std::vector<ImGuiWindow *> autohide_windows(int const Edge);
	static void autohide_menu(ImGuiContext *Context, ImGuiDockNode *Node, ImGuiTabBar *TabBar);
	// members
	itemproperties_panel m_itempropertiespanel{"Node Properties", true}; // not a window of its own, drawn in the toolset window
	functions_panel m_functionspanel{"Functions", true}; // not a window of its own, its settings are drawn in the toolset tabs
	nodebank_panel m_nodebankpanel{"Node bank", true}; // templates to insert, paint or fill with
	layers_panel m_layerspanel{"Layers", true};
	includes_panel m_includespanel{"Include database", false};
	memcells_panel m_memcellspanel{"Memory cells", false};
	std::function<void()> m_save;
	std::function<void()> m_export;
	std::function<void()> m_drive;
	std::function<void()> m_mergesceneries;
	std::function<bool()> m_exportscnavailable;
	std::function<void()> m_exportscn;
	std::function<void()> m_newscenery;
	std::function<void()> m_openscenery;
	brush_object_list m_brushobjects;
	bool m_insertrandom{false}; // insert mode picks a random template from m_insertset
	model_set_ref m_insertset;
	std::function<void()> m_filloptions;
	std::function<void()> m_menuoptions;
	std::function<void()> m_toolbaroptions;
	std::function<void()> m_workspacebar;
	std::function<int()> m_accentsource;
	std::function<void()> m_editmenu;
	std::function<void()> m_toolsmenu;
	std::function<void(editor_commands::command)> m_commanditem;
	bool m_layoutreset{false}; // the default layout is to be built again on the next frame
	std::string m_refusal;
	double m_refusaltime{-100.0};
	bool m_refusalnotice{false}; // a warning rather than a refusal
	double m_statustime{-100.0};
	std::function<bool()> m_statusextrashown;
	std::function<void()> m_statusextra;
	int m_savequeued{0}; // the frame of a save asked for from a field being typed in
	bool m_escapetaken{false}; // the Esc of this frame closed an open list or menu
	bool m_tooloptionsopen{true};
	bool m_inspectoropen{true};
	bool m_sceneopen{true};
	std::function<void(scene::basic_node *, bool)> m_sceneselect;
	std::function<void()> m_tracktools;
	std::string m_tracktitle;
	std::string m_selectiontitle;
	bool m_gizmooffered{true};
	bool m_inspectoroffered{true};
	std::function<void()> m_trackselection;
	int m_toolmode{-1}; // edit mode or field of work the tool options were drawn for the last time
	workspace m_workspace{workspace::none};
	std::array<std::function<void()>, static_cast<std::size_t>(workspace::count_)> m_workspacetools;
	std::array<std::function<void()>, static_cast<std::size_t>(workspace::count_)> m_workspaceselection;
	std::array<std::pair<std::function<void()>, std::string>, static_cast<std::size_t>(workspace::count_)> m_workspacebank;
	// scene window: the models of the scenery by layer and group, rebuilt when their number changes
	struct scene_entry
	{
		std::string uuid; // key in scene::Hierarchy, the node is looked up by it when drawn
		scene::layer_handle layer;
		scene::group_handle group;
		std::string name;
	};
	std::vector<scene_entry> m_sceneentries;
	std::size_t m_scenesize{static_cast<std::size_t>(-1)};
	std::array<char, 64> m_scenefilter{};
	std::string m_scenefilterused;
	std::vector<std::size_t> m_scenematches;
	static glm::vec2 m_viewmin;
	static glm::vec2 m_viewmax;
	static inline float m_bottomtaken{0.0f};
	static inline int m_bottomframe{-1};
	static glm::vec2 m_viewclipmin;
	static glm::vec2 m_viewclipmax;
	// the islands of the light and the dark palettes, laid out once a frame by editor_islands::compute()
	static editor_islands::rect const &island_rect(island const Which);
	void lay_islands() const;
	void render_islands_status() const;
	// the caption of the status, its bottom at the height given; returns the height its top is at
	float render_islands_caption(ImVec2 const &padding, float const bottom) const;
	// the entry of the model sets of the windows menu, with its description
	static void island_heading(char const *Kind, char const *Name, bool *Open = nullptr);
	void render_islands_dockspace(unsigned int const Dockspace);
	void render_rail() const;
	void render_capsule() const;
	static inline drawer m_drawer{drawer::none};
	static inline bool m_trayforced{false}; // brought to the tray from the rail
	static inline bool m_trayshown{false};
	static inline bool m_setsshown{false};
	static inline float m_inspectorheight{0.0f}; // of the content of the inspector of the tracks in the frame before
	static inline float m_toolheight{0.0f}; // of the content of the tool window in the frame before
	static inline float m_capsulewidth{0.0f}; // of the capsule in the frame before
	static inline float m_capsuleheight{0.0f};
	static inline editor_islands::layout m_islandlayout;
	// the size of the main window each window kept by keep_title_reachable() was last seen at
	static inline std::unordered_map<unsigned int, glm::vec2> m_reachabledisplay;
	static inline bool m_islandsbefore{false}; // the frame before had the islands
	static inline bool m_islandsteardown{false}; // the islands came in this frame: the docks are taken apart
	// the layout of the docks as it was when the islands came, kept in imgui.ini until they go and it is put back
	static inline std::string m_docksnapshot;
	std::function<void()> m_capsule;
	std::function<void()> m_gizmooptions;
	std::function<void()> m_arrayoptions;
	std::function<void()> m_bendoptions;
	bool m_bendexpand{false};
	scene::basic_node *m_node{nullptr}; // currently bound scene node, if any
	eu07m_model_panel m_modelpanel; // the EU07M model of the selected instance or of a vehicle, in the field of work of the models
	std::function<void()> m_editmodel;
	bool m_track{false};
	// windows of an unpinned dock, and the edge they're hidden at
	struct autohide_group
	{
		int edge{0}; // ImGuiDir
		float size{300.0f}; // width of the side docks, height of the top and bottom ones, in pixels
		bool first{false}; // the node was above or left of the other one in its split, and took this share of it
		float share{0.5f};
		int depth{0}; // of the column of docks the node was in, in the tree of the dockspace; outer docks are put back first
		std::vector<unsigned int> windows;
	};
	static unsigned int autohide_dock(autohide_group const &Group, ImGuiDockNode const &Central);
	static void autohide_read(autohide_group &Group, char const *Line);
	static std::vector<autohide_group> m_autohide;
	static unsigned int m_dockspace;
	unsigned int m_autohideshown{0}; // window of an unpinned dock shown over the view
	bool m_autohideappear{false}; // the shown window is to be brought forward
	bool m_autohidefocus{false}; // and given the focus, it was clicked in the strip
	unsigned int m_autohidehovered{0}; // tab in the strips under the cursor, and since when
	double m_autohidehovertime{0.0};
	double m_autohideleft{-1.0}; // when the cursor left the shown window, -1 while it's over it
	bool m_autohidestrip{false}; // the cursor was over a tab of the strips in the last frame
	std::vector<std::size_t> m_autohidepin; // groups to be docked back at the start of the next frame
	bool m_dockstoggle{false};
};
