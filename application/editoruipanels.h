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
#include "utilities/Classes.h"
#include "editor/editorIncludeInfo.hpp"
#include "editor/editorPreviews.hpp"
#include "editor/editorScatter.hpp"
#include "utilities/transparenthash.h"

#include <array>
#include <functional>
#include <string_view>
#include <utility>

struct editor_model_set;

// include of a scenery template selected in the editor, with the values its directive passes to the template.
// owned by the editor mode; the node properties let the user change the values
struct include_selection
{
	scene::instance_handle instance{0};
	std::string target; // name of the template, the way the directive spells it
	include_info info; // description of the template
	std::vector<std::string> values; // value of each parameter in turn
	bool placement{false}; // the position and rotation parameters can be driven by the gizmo
	std::string issue; // why the values can't be changed, if they can't
	bool changed{false}; // set by the UI when a value was changed, cleared by the editor mode once the change is applied
	bool active{false}; // the UI is in the middle of changing a value
};

class itemproperties_panel : public ui_panel
{

  public:
	itemproperties_panel(std::string const &Name, bool const Isopen) : ui_panel(Name, Isopen) {}

	// non-const node pointer so the transform editor in render() can mutate
	// position/rotation/scale of TAnimModel nodes in place. Other node types
	// are still treated as read-only.
	void update(scene::basic_node *Node);
	// binds include of a scenery template to the panel, shown in place of a node; nullptr unbinds
	void include(include_selection *Include)
	{
		m_include = Include;
	}
	void render() override;
	// panel content without the window, also drawn inside the toolset window
	void render_body();
	// the most used fields of what the panel is bound to, for the card of the right mouse button: the name, the place, the angles
	// and the scale of a model, the parameters of an include of a scenery template. the same fields as render_body() draws.
	// false: nothing drawn, the card has no fields for what is selected
	bool RenderCardFields();

	// told of each change of the model made here, once for a whole drag of a field, to keep it in the history: the model still has
	// the place, the angles and the scale it had, Name is the name it had
	std::function<void(TAnimModel &Model, std::string const &Name)> onChange;

  private:
	// methods
	void update_group();
	// adds the lines about the node which are special to its kind: to a model, a track and a memory cell.
	// they are here and not in the classes of the nodes, which know nothing of the translated texts of the panels
	void describeModel(TAnimModel const &Model);
	void describeTrack(TTrack const &Track);
	void describeMemCell(TMemCell const &Cell);
	// gives the model the name typed in, or says why it can't have it
	void rename(TAnimModel &Picked);
	// called after each field of the transform; Changed: the field has a new value, about to be given to the model. tells of it,
	// once for the drag or the typing it's a part of, and returns Changed
	bool edited(TAnimModel &Model, bool const Changed);
	bool render_group() const;
	// renders DragFloat3/DragScalarN widgets for position, rotation and scale
	// of the currently bound TAnimModel; no-op for other node subclasses.
	void render_transform_editor();
	// the fields of render_transform_editor() alone, without the header they fold under
	void renderTransformFields(TAnimModel &Model);
	// renders the field with the name of the currently bound TAnimModel, which gives the instance another name; no-op for other node subclasses
	void render_name_editor();
	// renders widgets for the parameters of the bound include
	void render_include();

	// members
	scene::basic_node *m_node{nullptr}; // scene node bound to the panel
	scene::basic_node *m_namednode{nullptr}; // scene node whose name is held by the edit buffer
	std::array<char, 128> m_namebuffer{}; // name of the node, as shown and typed in
	ImGuiID nameField{0}; // the field the name is being typed in, of the inspector or of the card; 0: in none
	std::string m_nameissue; // why the name typed in wasn't taken
	bool editTold{false}; // the drag or the typing going on in a field of the transform has been told of
	include_selection *m_include{nullptr}; // include of a scenery template bound to the panel
	scene::group_handle m_grouphandle{null_handle}; // scene group bound to the panel
	std::string m_groupprefix;
	std::vector<text_line> m_grouplines;
};

// reference to a set of node templates, used by the random insert, the brush and the area fill
struct model_set_ref
{
	enum class source
	{
		manual, // list assembled by hand in the tool itself (or no set, where the tool has no such list)
		user, // user-defined set (see EditorModelSets), id == set id
		nodebank // node bank group, id == group index (as returned by nodebank_panel::group_names())
	};
	source kind{source::manual};
	int id{-1};
};

class nodebank_panel;

// brush settings, drawn inside the node bank window when the brush mode is active
class brush_object_list
{
  private:
	int idx{-1};

  public:
	void render_options(nodebank_panel &Bank);

	// one model where clicked, or many in the circle of the brush while the button is held
	enum class kind
	{
		single,
		multi,
	};

	// class use
	std::vector<std::string> Objects; // manual list, used when source is set to manual
	std::string *GetRandomObject();
	bool useRandom = {false};
	model_set_ref source;
	// the many put in the circle along the path of the cursor, or along a line clicked on the ground point by point
	enum class shape
	{
		circle,
		along_line,
	};

	kind way{kind::multi};
	shape stroke{shape::circle};
	scatter::dab_settings dab; // the circle of the many and how they fill it
	scatter::line_settings line; // the band along the line and how it's filled
	scatter::look_settings look; // the turn and the scale of each model

  private:
	void render_look();
	// the settings of the stroke of many models
	void render_dab();
	// the settings of the many along a line
	void render_line();
};

class nodebank_panel : public ui_panel
{

  public:
	enum class edit_mode
	{
		MODIFY,
		COPY,
		ADD,
		BRUSH,
		FILL,
		TRACK
	};
	using enum edit_mode;
	edit_mode mode = MODIFY;
	bool suppressed{false}; // the field of work has no use for it: not drawn, though it stays open for the others

	nodebank_panel(std::string const &Name, bool const Isopen);
	void nodebank_reload();
	void render() override;
	void add_template(const std::string &desc);
	const std::string *get_active_template() const;
	// nodebank groups (collapsing headers), in file order; entries listed before the first header form an unnamed group
	std::vector<std::string> group_names() const;

	// model sets (user-defined sets and node bank groups)
	// combo selecting a set. Manuallabel names the tool's own hand-made list; nullptr hides that choice. returns: true on change
	bool set_combo(char const *Label, model_set_ref &Ref, char const *Manuallabel) const;
	// list of templates assembled by hand, with buttons to add the node bank selection, remove entries and save it as a user set
	void manual_list(char const *Id, std::vector<std::string> &List, int &Selected);
	// node templates of referenced set; empty for the manual list or a set which no longer exists
	std::vector<std::string const *> set_entries(model_set_ref const &Ref) const;
	// random template from referenced set, or nullptr if the set is empty
	std::string const *random_template(model_set_ref const &Ref) const;
	std::string set_name(model_set_ref const &Ref, char const *Manuallabel) const;
	// shows the set manager window, optionally with specified user set selected
	void open_sets_window(int const Setid = 0);
	// content drawn in the window of the node bank in its place, with its own title (a field of work of the editor uses the window
	// for its own browser); none: the node bank
	void stand_in(std::function<void()> Content, std::string Title)
	{
		m_standin = std::move(Content);
		m_standintitle = std::move(Title);
	}
	// a template was clicked in the node bank since the last call: the select tool of the surroundings takes it as the one to insert
	bool take_picked() { return std::exchange(m_picked, false); }
	// the template of the node bank at the index, the headers of the groups left out, chosen as a click on its card chooses it; false
	// if there's none there. For the self-test
	bool pick(std::size_t const Index);


  private:
	// a group of the node bank: its name, its templates and how many of them match the search
	struct bank_group
	{
		std::string const *name;
		std::vector<std::pair<std::string, std::shared_ptr<std::string>> const *> entries;
		int matches{0};
	};
	// methods:
	// gives the window its place and size, returns its flags; Island: drawn as an island of the editor
	int place_window(bool const Island) const;
	// the content of the window: the bank with its settings and the search, or what stands in for it
	void render_bank();
	void render_stand_in(int const Flags, bool const Island) const;
	// what's under More settings: reloading and the size of the cards
	void render_settings(bool const Previews);
	void update_previews();
	// the groups in the order of the file; Ungrouped: the name of the one without a header, which has to outlive them
	std::vector<bank_group> listed_groups(std::string const &Ungrouped, std::string const &Filter) const;
	// the two panes: the groups, and the templates of the chosen one or those found, under the names of their groups
	void render_panes(bool const Previews);
	void render_groups(std::vector<bank_group> const &Groups, std::string_view const Filter);
	void render_entries(std::vector<bank_group> const &Groups, std::string const &Filter, bool const Previews);
	void render_found(std::vector<bank_group> const &Groups, std::string const &Filter, bool const Previews);
	void render_group_entries(std::vector<std::pair<std::string, std::shared_ptr<std::string>> const *> const &Entries, bool const Previews);
	std::string generate_node_label(std::string const &Input) const;
	void render_sets_window();
	// the parts of that window: the sets at the left with the button making a new one, the buttons of the set chosen (they return
	// it, or the copy made of it, or null once it's deleted), then its name, its templates and what's done with them
	void render_set_list(float const Buttonsheight);
	editor_model_set const *render_set_buttons(editor_model_set const &Edited);
	void render_set_name(editor_model_set const &Edited);
	void render_set_entries(editor_model_set const &Edited, float const Buttonsheight);
	void render_set_changes(int const Setid);
	void render_set_group(int const Setid);
	// finds the preview images of the entries, in the order of the file, as the generator names them
	void index_previews();
	// entries of a group as cards with their previews, in rows as many as fit the width
	void render_card(std::pair<std::string, std::shared_ptr<std::string>> const &Entry, ImVec2 const &Cell, float const Side);
	void render_cards(std::vector<std::pair<std::string, std::shared_ptr<std::string>> const *> const &Entries);
	// the same entries as a list, for when the previews are off
	void render_list(std::vector<std::pair<std::string, std::shared_ptr<std::string>> const *> const &Entries);
	// the scenery templates (.inc), as a list; they're placed with include directives, so they take a scenery opened for editing
	void render_templates_list(std::string const &Filter);
	// the entry dragged from the item drawn last, to drop it on a list of the model sets or of a tool
	void drag_entry(std::pair<std::string, std::shared_ptr<std::string>> const &Entry);
	// image of a node definition as the node bank has it, or an empty string
	std::string const &template_preview(std::string const &Template) const;
	// texture of the small preview of the image, 0 if there's none (yet)
	std::uint64_t preview_texture(std::string const &Path, char const *&Placeholder);
	// the templates of the edited model set as cards with their previews
	void render_set_cards(int const Setid);
	// the entry pointed at for a moment: a popup with its preview, big, and the model and skin it shows
	void preview_popup(std::pair<std::string, std::shared_ptr<std::string>> const &Entry);
	// true if the node bank selection is a definition of a node, which the hand-made lists and the model sets can take
	bool node_selected() const;
	// members:
	std::function<void()> m_standin;
	std::string m_standintitle;
	std::vector<std::pair<std::string, std::shared_ptr<std::string>>> m_nodebank;
	std::array<char, 128> m_nodesearch;
	std::shared_ptr<std::string> m_selectedtemplate;
	bool m_picked{false}; // a template clicked since take_picked() was called
	// previews of the models: image of each node definition, by its address, and the images read so far
	std::unordered_map<std::string const *, std::string> m_previewpaths;
	std::unique_ptr<editor_previews::image_cache> m_previews;
	std::unique_ptr<editor_previews::image_cache> m_largepreviews; // a few, for the popup
	bool m_previewfolder{false}; // the generator was run, there's the folder of the images
	std::unordered_map<std::string, std::string, transparent_string_hash, std::equal_to<>> m_templatepreviews; // images of the node definitions by their text, for the model sets
	// the group of the node bank shown, by its place among the groups; scenery_templates for the scenery templates
	static int constexpr scenery_templates{-1};
	int m_category{0};
	// set manager window
	bool m_setsopen{false};
	int m_setsselected{0}; // id of the user set being edited
	int m_setsentry{-1}; // selected template of the edited set
	int m_setsnameid{0}; // id of the set whose name is held in the edit buffer
	std::array<char, 128> m_setsname{};
	model_set_ref m_setsgroup{model_set_ref::source::nodebank, 0}; // node bank group to append to the edited set
};

// scenery layers of a scenery opened for editing: their visibility, selection lock, the layer receiving new nodes,
// and layer management. the changes are applied to the scenery files on save
class layers_panel : public ui_panel
{

  public:
	layers_panel(std::string const &Name, bool const Isopen) : ui_panel(Name, Isopen) {}

	void render() override;

	// saves the scenery; provided by the editor mode
	std::function<void()> save;
	// the base layers under the scenery, the orthophoto and the WMS layers of the user's, with their settings; provided by the
	// editor mode
	std::function<void()> base_layers;
	// the window brought to the front the next time it's drawn
	bool focus{false};
	// outcome of the most recent operation, shown at the bottom of the window
	std::string status;
	bool status_error{false};
	bool status_warning{false};

  private:
	// methods
	void render_layers();
	void render_buttons();
	void render_merge_button(bool const Selected, bool const Removed);
	void render_status() const;
	void render_list();
	// the boxes before the name of the layer: visible, locked, active
	void render_layer_flags(scene::layer_handle const Handle, bool const Active, bool const Removed);
	void render_catenary_files(scene::layer_handle const Handle);
	void render_popups();
	void renderNewLayer();
	void renderParentChoice();
	void renderRemoval();
	void renderMerge();
	// Reason: why the last layer asked about can't take the content
	void renderTargetChoice(std::string &Reason);
	void report(std::string_view const Status, bool const Error = false);
	// members
	scene::layer_handle m_selected{null_handle}; // layer the buttons act on
	std::array<char, 128> m_newname{}; // file name of the layer being created
	scene::layer_handle m_newparent{null_handle}; // layer which is going to include it
	scene::layer_handle m_mergetarget{null_handle};
	std::string m_popuperror;
};

// database of the *.inc scenery templates: the templates found in the scenery directory, with the editor of their
// descriptions (see editorIncludeInfo.hpp). templates whose descriptions are complete are offered by the node bank
class includes_panel : public ui_panel
{

  public:
	includes_panel(std::string const &Name, bool const Isopen) : ui_panel(Name, Isopen) {}

	void render() override;

  private:
	// methods
	void open(std::string const &File);
	bool render_list_filter();
	void update_listed();
	void render_list();
	void render_description();
	// members
	// template list
	std::array<char, 128> m_filter{};
	bool m_describedonly{false};
	bool m_usedonly{false};
	std::vector<std::size_t> m_listed; // entries of the template bank matching the filter
	int m_listrevision{-1}; // revision of the template bank the list was made for
	int m_described{0};
	// description editor
	std::string m_file; // template being edited, relative to the scenery directory
	include_info m_info;
	int m_parameters{0}; // number of parameters the template uses
	bool m_loaded{false};
	std::string m_status;
	bool m_statuserror{false};
};

// memory cells of the scenery: looked up by name or text, with what's in them, which can be set by hand while the scenery runs
class memcells_panel : public ui_panel
{

  public:
	memcells_panel(std::string const &Name, bool const Isopen) : ui_panel(Name, Isopen) {}

	void render() override;
	// panel content without the window, also drawn in the debug panel of the driver mode
	void render_body();

	// moves the camera to specified node; provided by the editor mode
	std::function<void(scene::basic_node *)> focus;
	// height of the list, 0: it takes what the window has left
	float listheight{0.0f};

  private:
	// methods
	void update_sorted();
	void update_listed();
	void render_list();
	// a row of the list, for the cell
	void renderListRow(TMemCell *Cell);
	void render_cell();
	void select(TMemCell *Cell);
	// members
	std::array<char, 128> m_filter{};
	bool m_searchtext{true}; // the filter is looked for in the texts of the cells as well as in their names
	std::vector<TMemCell *> m_sorted; // all cells, in the order of their names
	std::vector<TMemCell *> m_listed; // the ones matching the filter
	std::string m_listedfilter; // filter the list was made for
	double m_listedtime{-1.0}; // when it was made; the texts change, so it's made again now and then
	TMemCell *m_selected{nullptr};
	std::array<char, 256> m_text{}; // what's going to be put in the selected cell
	double m_value1{0.0};
	double m_value2{0.0};
	bool m_settext{true};
	bool m_setvalue1{true};
	bool m_setvalue2{true};
	bool m_add{false}; // the values are added to what the cell holds, the way an event with the add mode does
};

class functions_panel : public ui_panel
{

  public:
	enum class rotation_mode
	{
		RANDOM,
		FIXED,
		DEFAULT
	};
	using enum rotation_mode;
	rotation_mode rot_mode = DEFAULT;

	float rot_value = 0.0f;
	bool rot_from_last = false;

	functions_panel(std::string const &Name, bool const Isopen) : ui_panel(Name, Isopen) {}

	void update(scene::basic_node const *Node);
	void render() override;
	// rotation settings widgets, also drawn inside the node bank window
	void render_controls();

  private:
	// methods

	// members
	scene::basic_node const *m_node{nullptr}; // scene node bound to the panel
	std::string m_groupprefix;
	std::vector<text_line> m_grouplines;
};
