/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include "model/eu07m/eu07m_model.h"
#include "model/partposes.h"
#include "model/t3dedit.h"
#include "model/t3dusers.h"

#include <glm/gtc/quaternion.hpp>
#include <glm/mat4x4.hpp>
#include <glm/vec3.hpp>

#include <array>
#include <cstdint>
#include <functional>
#include <optional>
#include <string>
#include <string_view>
#include <unordered_map>
#include <utility>
#include <vector>

class TAnimModel;
class TDynamicObject;
class TModel3d;
class TSubModel;
class TTrain;
namespace scene
{
class basic_node;
}

// the field of work of the models in the editor: the model of a scenery model or of a vehicle, edited by someone who doesn't know
// the formats. for now only a model with a .t3d file is edited, and the changes go back into that .t3d and the .t3d files it includes
// (the .ng3d of EU07M isn't written here yet); a part of a file included says how many other models include that file too. the model is held as EU07M while it's edited, made of the model as the game has it; on Save only the values
// changed are written into the text of the .t3d (t3d_edit), the rest of the file stays as it was. the window of the node bank says
// what is edited and lets a vehicle be picked, the tool options hold the page of the tool chosen in the toolbar (the lights, the
// parts of the vehicle, all the parts of the model), the inspector the settings of the part picked. a click on the model picks its
// part, a light is put where the model is clicked, and the part picked is moved with a gizmo in the 3d view. what is edited shows
// on the model at once and is taken back with Ctrl+Z; the file is written on Save. with Animate a part which moves in the game is
// grabbed in the view and dragged up or down to see how it moves: that is shown on the instance only (part_poses), never saved, and
// goes back to rest when another tool is taken. the geometry, the mapping and the materials aren't edited here
class eu07m_model_panel
{
  public:
	enum class tool : int
	{
		lights,
		parts,
		elements
	};

	// once a frame, after the windows: the model of the scenery node selected, of the vehicle picked or of the vehicle driven. Active:
	// the field of work of the models is the one in use; only then is the model shown changed, and the 3d view drawn over
	void update(scene::basic_node *Selected, bool Active);
	// what is edited, and the vehicles to pick from: in the window of the node bank
	void render_bank();
	// the page of the tool chosen: in the tool options window
	// the settings of the part picked: in the inspector
	void render_selection();
	// the left button in the 3d view came down on Picked (none: nothing of the scenery, or a vehicle). true when the press picked a
	// part of the model shown or put a light on it, then it doesn't select anything in the scenery
	bool pick(scene::basic_node const *Picked);
	// the last change of the model taken back, or made again; false when there's none
	bool undo();
	bool redo();
	// the part picked taken out with what it draws, when it can be (Del)
	bool remove_selected();
	// a scenery model has a file which can be edited here: its .t3d
	bool editable(scene::basic_node const *Node) const;
	// a scenery model the surroundings can't select (of a template, of a locked layer, out of the reach of moving) shown here all
	// the same: its model is edited, the node stays as it is
	void PickInstance(TAnimModel &Instance);

	// the box of the model shown, in its own space, and the number of its triangles drawn close up: the most detailed level, none of the
	// parts shown only from further away (eu07 -model); none while it shows none
	struct facts
	{
		glm::dvec3 low;
		glm::dvec3 high;
		std::size_t triangles{0};
	};
	std::optional<facts> Facts() const;
	// the same of any model as it was loaded, whichever file it came from; none when it has nothing to draw
	static std::optional<facts> FactsOf(TModel3d &Model);

	tool current_tool() const { return m_tool; }
	void choose_tool(tool Tool);
	bool has_vehicle() const { return m_target.vehicle != nullptr; }
	// the parts and the pantographs held on the vehicle shown let go of: the editor is left, and the simulation goes on with the
	// vehicle as it sets them itself
	void release_holds();
	// the lamps of the cab lit to be looked at (renderLampTest()) shown lit, once the cab has set its lamps for the frame
	void ShowLampTests();
	// the lamp of the cab of the name lit to be looked at, or no longer, as its buttons do; false when the model has no such part (the
	// self-test of the editor)
	bool LampTestForTest(std::string const &Name, bool Lit);
	bool marks_shown() const { return m_marks; }
	void show_marks(bool Shown) { m_marks = Shown; }
	bool turning() const { return m_gizmo == gizmo::turn; }
	void set_turning(bool Turning);
	// a part which moves in the game is grabbed in the view and dragged up or down to see how it moves, in place of the gizmo
	bool Animating() const { return m_gizmo == gizmo::animate; }
	void SetAnimating();
	// the arrows in the view move the point the part picked turns about, its pivot; the part stays where it is
	bool Pivoting() const { return m_gizmo == gizmo::pivot; }
	void SetPivoting();

	// moves the camera to look at a point of the world, framing a sphere of the radius given
	std::function<void(glm::dvec3 const &, double)> focus;
	// puts a model of the file (relative to the folder of the models) in the scenery, in front of the camera, and selects it
	std::function<void(std::string const &)> place_model;
	// takes the editor to the tool which puts a vehicle on a track
	std::function<void()> place_vehicle;
	// loads the cab of the vehicle the way the game does when someone gets in, and puts the camera in the seat of the driver;
	// false when the vehicle has no cab of its own
	std::function<bool(TDynamicObject &)> enter_cab;
	// another cab of the vehicle taken (its index: 0 the engine room, 1 the front cab, 2 the rear one), the camera in the seat of its
	// driver; false when it can't be
	std::function<bool(TDynamicObject &, int)> take_cab;
	// the key of the game which switches the light of the cab (TTrain::cab_light), as the game shows it
	std::function<std::string(int)> cab_light_key;
	// the states of the lamps of the scenery model made those its node starts with in the scenery (its lights), a change of the
	// scenery taken back with Ctrl+Z of the editor; Before are the states it had. false when the node can't be changed
	std::function<bool(TAnimModel &, std::vector<float> const &Before)> set_default_lamps;
	// the cab of the vehicle shown is edited: the editor draws it, the camera may be in it
	bool shows_cab() const { return m_active && (m_target.vehicle != nullptr) && (m_target.part == 1); }
	TDynamicObject *vehicle() const { return m_target.vehicle; }
	// the model as a whole is moved with the gizmo of the editor, in place of its part picked
	bool moves_whole() const { return m_whole && (m_target.instance != nullptr) && (m_target.instance != pickedInstance); }
	void set_whole(bool Whole);
	// the gizmo of the part picked is shown in the 3d view, in place of the one of the editor
	bool gizmo_shown() const { return m_gizmoshown; }
	// the last press of the left button in the 3d view went to the gizmo or to a mark of a light, not to picking a node
	bool took_press() const { return m_tookpress; }
	// picks the first node of the name in the model shown; false when it has none (the self-test of the editor)
	bool select_node(std::string_view Name);
	// the first node of the name picked too, as a Ctrl+click picks it; false when it isn't picked then (the self-test of the editor)
	bool PickTooForTest(std::string_view Name);
	// the part a click at the point of the window would pick, by its name; empty when it would pick none
	std::string ClickForTest(glm::vec2 Point);
	// an empty point added under the part picked, or the part copied, as the buttons do; the name of the new part, none when it can't
	// be (the self-test of the editor)
	std::optional<std::string> EmptyForTest();
	std::optional<std::string> CopyForTest();
	// the part picked hung on the first part of the name, as a drop in the list does; false when it can't be (the self-test of the editor)
	bool ParentForTest(std::string_view Name);
	// the pivot of the part picked put at the origin of the first part of the name, as a drop on the pivot does (the self-test)
	bool PivotToForTest(std::string_view Name);
	// the parts as the model held and the game have them: each with what it hangs on in both (the self-test of the editor)
	std::string TreeForTest() const;
	// the texts Save would write, each with the name of its file from the folder of the game; none when it can't (the self-test of the
	// editor)
	std::optional<std::vector<std::pair<std::string, std::string>>> SavedTextsForTest();
	// the message of the window (the self-test of the editor)
	std::string const &MessageForTest() const { return m_message; }
	// the light sources picked, each with its name and brightness (the self-test of the editor)
	std::string LightsPickedForTest() const;
	// a light added in the middle of the part picked, as a click there adds it (the self-test of the editor)
	bool add_test_light(bool Spot);
	// the vehicle of the name picked, its body (0) or its cab (1), as a click in the list picks it (the self-test of the editor)
	bool pick_vehicle(std::string_view Name, int Part);
	// the cab of the vehicle shown, loaded when it isn't yet, as the button does
	bool open_cab();
	// the model written to its file, as Save the changes does; false when it isn't (the self-test of the editor)
	bool save_model();
	// the brightness of the light source picked, as its slider sets it; false when no light is picked (the self-test of the editor)
	bool set_brightness(float Brightness);
	// the part picked turned by Turn degrees about the vertical through it and moved by Offset in the world, as the gizmo turns and
	// moves it; false when it can't be (the self-test of the editor)
	bool MoveSelectedForTest(glm::dvec3 const &Offset, double Turn);
	// where in the world the part picked is, its origin, the way its -z points (the axis of a spot) and the way its x points; none
	// when nothing is picked (the self-test of the editor)
	std::optional<std::array<glm::dvec3, 3>> SelectedPlaceForTest() const;
	// the part picked, or the part above it which moves, shown moved by Value (degrees, or metres when it slides), as a drag in the
	// view moves it; the name of the part moved, none when it doesn't move in the game (the self-test of the editor)
	std::optional<std::string> PoseSelectedForTest(float Value);
	// the look of the part picked changed as in the inspector: map, diffuse r g b (0..1), glow, opacity, anim or name with its value;
	// the look as it is then as text, none when the part has no look to change (the self-test of the editor)
	std::optional<std::string> LookSelectedForTest(std::string_view Field, std::string const &Value);
	// a state of a lamp of the scenery model shown picked as in the list of its lamps; false when there's no such lamp, and the
	// states and the brightness of its lamps now, as text (the self-test of the editor)
	bool SetLampForTest(int Lamp, float State);
	std::string LampsForTest() const;

  private:
	enum class gizmo : int
	{
		move,
		turn,
		animate,
		pivot
	};
	// how a part which moves in the game is shown moving: turned about an axis of its own or slid along it, by Value
	struct Motion
	{
		bool slide{false};
		int axis{0}; // 0, 1, 2: x, y, z of the part; 3: the axis the game moves it about, when it's known
		float value{0.f}; // degrees, or metres when it slides
		bool operator==(Motion const &) const = default;
	};
	// what a press in the view hit: the part of the model, and the point of the world
	struct PickHit
	{
		std::optional<std::uint32_t> part;
		std::optional<glm::dvec3> point;
	};
	// the part grabbed in the view and dragged up or down
	struct PoseDrag
	{
		std::uint32_t node{0};
		float startY{0.f};
		float startValue{0.f};
	};
	using box = std::pair<glm::vec3, glm::vec3>;
	// what is edited: a scenery model, or the body or the cab of a vehicle
	struct target
	{
		TAnimModel *instance{nullptr};
		TDynamicObject *vehicle{nullptr};
		int part{0}; // of the vehicle: 0 the body, 1 the cab
		int cab{0}; // of the cab part: the index of the cab taken (TTrain::CabIndex())
		bool operator==(target const &) const = default;
	};
	// a change of the tree of the nodes: a light added or taken out, as the model the game has is to follow it
	struct tree_change
	{
		enum class kind : int
		{
			none,
			added,
			removed,
			moved
		};
		kind what{kind::none};
		std::uint32_t index{0}; // of the node
		TSubModel *submodel{nullptr};
		TSubModel *parent{nullptr};
		TSubModel *previous{nullptr}; // the child of the parent before it, none when it's the first
		std::vector<TSubModel *> subtree; // added: the submodels of the nodes from index on, the first one linked; empty for it alone
		// moved: the parent it hangs on after the move and the child before it there, the submodels of the nodes before and after
		TSubModel *movedParent{nullptr};
		TSubModel *movedPrevious{nullptr};
		std::vector<TSubModel *> before;
		std::vector<TSubModel *> after;
	};
	// how a submodel of the model the game has stands in the .t3d, as it was when the file was read or written last
	struct T3dLink
	{
		std::optional<std::size_t> record; // of the submodel in the text of its file; none when no file read has it, or its name and
		                                   // that of its parent are those of another one too
		std::size_t file{0}; // of t3dFiles, the one which writes it
		std::optional<glm::mat4> matrix; // its transform in the file; also without a record, when the submodels it may be have the same one
		bool turned{false}; // its transform is in the axes of the scenery where the file has those of the model (t3d_edit::AxesTurn)
		bool axesKnown{true}; // whether it is turned is known: the parts above it are written in the file, or don't pass the turn on
		bool turnsChildren{false}; // the game turned its children when it loaded the text
		TSubModel const *parent{nullptr}; // it hung on then; none at the top
		// the vertices of the part as the game has them made of those of its file (game = space * file): the game turns the axes of
		// the whole model once, into the vertices of the parts with no transform and into the transforms of the others, and may put a
		// transform into the vertices; none when the file of a part above it isn't known
		std::optional<glm::mat4> space;
		glm::mat4 local{1.f}; // its transform in its parent as the game had it then
		float rangeMinSq{0.f};
		float rangeMaxSq{0.f};
		std::optional<eu07m::payload::light> light;
	};
	// the model as it was before a change: the nodes and the components, or the whole of it when the tree changed
	struct snapshot
	{
		std::vector<eu07m::node_record> nodes;
		std::vector<eu07m::component_record> components;
		std::vector<std::byte> component_data;
		std::vector<eu07m::clip_record> clips;
		std::optional<eu07m::model> whole;
		tree_change change;
		std::unordered_map<TSubModel const *, glm::vec3> pivots; // see pivotShift
		std::unordered_map<TSubModel const *, t3d_edit::Look> looks; // see looks
		std::unordered_map<TSubModel const *, std::string> names; // see names
	};

	target wanted(scene::basic_node *Selected) const;
	void open(target const &Target);
	bool load(TModel3d &Model);
	// the submodels the game has tied to their places in the text read last; Keep: those tied before keep how their axes stand,
	// which is as the game loaded them, whatever the file says now
	void linkText(bool Keep);
	// whether the game turned the axes of the node, from the node above it
	void linkAxes(std::uint32_t Node, T3dLink &Link) const;
	// the files the file of t3dFiles includes read after it, and those they include, as the game reads them
	void readIncludes(std::size_t File, int Depth);
	// the changes of the node written as edits of the text of its file (Edits by the files of t3dFiles), or the text of a light added
	// to the .t3d of the model; false with Fault when it can't be
	bool nodeEdits(std::uint32_t Node, std::vector<bool> const &Relocated, std::vector<std::vector<t3d_edit::Edit>> &Edits, std::vector<std::string> &Appended, std::string &Fault) const;
	// the edits of the record of the node in its file which make it as the node is now: its place, range, light, pivot and, for a copy,
	// its look, name and parent; false with Fault when they can't be
	bool recordEdits(std::uint32_t Node, T3dLink const &Link, t3d_edit::Submodel const &Record, bool Copy, std::vector<t3d_edit::Edit> &Changes, std::string &Fault) const;
	// the text of a light or an empty point added here, appended; false with Fault when it can't be written
	bool addedText(std::uint32_t Node, std::string &Appended, std::string &Fault) const;
	// the text of a copy made here: that of the record of the part copied with the changes, appended
	bool copyText(std::uint32_t Node, TSubModel const *Source, std::string &Appended, std::string &Fault) const;
	// the record with the changes within it appended, the changes outside it put in Outside
	bool appendRecord(t3d_edit::Document const &File, t3d_edit::Submodel const &Record, std::vector<t3d_edit::Edit> Changes, std::vector<t3d_edit::Edit> &Outside, std::string &Appended,
	                  std::string &Fault) const;
	// the nodes whose records are written again at the end of the .t3d: those hung on a part the file writes after them, with the parts
	// under them
	std::vector<bool> relocations() const;
	// the part hangs on another part than when its file was read or written last
	bool reparented(std::uint32_t Node) const;
	// the parent: of the parts hung on another one, which stay where they are in the file
	void parentEdits(std::vector<bool> const &Relocated, std::vector<std::vector<t3d_edit::Edit>> &Edits) const;
	// the texts Save writes, the files of t3dFiles with their edits; false with the message saying why when they can't be made
	bool savedTexts(std::vector<std::pair<std::size_t, std::string>> &Written);
	// how the text writes the part: its own record, or for a copy made here that of the part copied; none when no file read has it
	T3dLink const *textLink(std::uint32_t Node) const;
	// an empty point added here, not yet written
	bool addedEmpty(std::uint32_t Node) const;
	// the space of the vertices of the part (T3dLink::space): that of its record, of the part copied, or none for a part added here
	// with no vertices; none when it isn't known
	std::optional<glm::mat4> vertexSpace(std::uint32_t Node) const;
	// the transform the file is to have for the part to be where it is now under its parent: written whole, for a part hung on
	// another one, copied or added; none when the space of either isn't known
	std::optional<glm::mat4> fileMatrix(std::uint32_t Node) const;
	// a name no part of the model has: the one given, or it with a number after it
	std::string freeName(std::string const &Base) const;
	// what the part picked hangs on, the empty point added under it, the copy of it: in the inspector
	void renderTree(std::uint32_t Index);
	void renderParent(std::uint32_t Index);
	// why the part can't be hung on Parent or copied; none when it can be
	std::optional<std::string> moveFault(std::uint32_t Node, std::uint32_t Parent) const;
	std::optional<std::string> copyFault(std::uint32_t Node) const;
	// the part hung on Parent where it is in the world, the empty point added under the part, the part copied with what hangs on it
	bool reparentNode(std::uint32_t Node, std::uint32_t Parent);
	std::optional<std::uint32_t> addEmpty(std::uint32_t Parent);
	std::optional<std::uint32_t> copyPart(std::uint32_t Node);
	// the pivot of the part put at the origin of the other part
	bool pivotTo(std::uint32_t Node, std::uint32_t Other);
	// a node of the list of all the parts dragged, and dropped on another one
	void treeDragDrop(std::uint32_t Index);
	// the edits which take out the parts taken out since the files were written; false with Fault when one of them isn't in them
	bool removedEdits(std::vector<std::vector<t3d_edit::Edit>> &Edits, std::string &Fault) const;
	// the file of t3dFiles which writes the part; none when no file read has it
	std::optional<std::size_t> fileOf(std::uint32_t Node) const;
	// the file a part picked comes from, when another file than the .t3d of the model, and the models which include it too
	void renderSource(std::uint32_t Node);
	// the texts of the files of t3dFiles with their Edits put in (a file with none left out, but for the .t3d of the model when
	// nothing changed at all); false with the message saying why when one can't be made or was changed on the disk since
	bool editedTexts(std::vector<std::vector<t3d_edit::Edit>> const &Edits, std::vector<std::pair<std::size_t, std::string>> &Written);
	// the texts of editedTexts written into their files, which are read again from them; false with the message saying which file
	// couldn't be written, and which were (when one was replaced before the fault, the parts are read again from the files)
	bool writeTexts(std::vector<std::pair<std::size_t, std::string>> const &Written);
	// what a save which wrote the files of t3dFiles given says
	std::string savedMessage(std::vector<std::pair<std::size_t, std::string>> const &Written) const;
	// the part can be changed and saved: one of the files read writes it, under a name no other part of the model has
	bool writable(std::uint32_t Node) const;
	// a light can be put on the part: the file can name it as the parent
	bool canHoldLight(std::uint32_t Node) const;
	std::optional<eu07m::payload::light> lightPayload(std::uint32_t Node) const;
	// the old .e3d beside the .t3d put aside, so that the game loads the .t3d saved; what the message of the save is to say of it,
	// empty when there was none
	std::string setBinaryAside() const;
	void render_unsaved_popup();
	// the body or the cab of the vehicle, or the button which gets in its cab
	void render_vehicle_part();
	// the models of the folder of the models to put in the scenery
	void render_insert();
	void render_header();
	// the list of the tool picked in the toolbar: the lights, the parts of the vehicle, or all the parts
	void renderList();
	// what is only shown (the lamps, the parts of the vehicle held, how the part moves) apart from what Save writes
	// what the part picked is, and the button taking the camera to it
	void renderKind(std::uint32_t Index) const;
	// a lamp of the cab, a part named ..._on, lit to be looked at, or no longer
	void renderLampTest(std::uint32_t Index);
	// all the lamps of the cab, each lit to be looked at or not, under the switches of its lights
	void renderCabLamps();
	// whether the part is a lamp of the cab: a part ..._on, which a button or an indicator of the cab shows lit
	bool cabLamp(std::uint32_t Node) const;
	void setLampTest(std::string const &Name, bool Lit);
	// every lamp lit to be looked at shown again as it was before, in the model it is of
	void undoLampTests();
	void renderPreview(std::optional<std::uint32_t> Picked);
	void renderChanges(std::optional<std::uint32_t> Picked);
	void renderHolds(TSubModel const &Target);
	void render_lights_page();
	void renderLightPlacing();
	void renderLightEntry(std::uint32_t const Index, std::vector<std::uint32_t> &Listed, std::optional<std::uint32_t> &Range);
	void render_parts_page() const;
	void render_elements_page();
	void render_tree_node(std::uint32_t Index);
	void render_light_settings(std::uint32_t Component);
	void render_place(std::uint32_t Index);
	// the pivot of the part: how it's moved, and the button which puts it in the middle of the part
	void renderPivot(std::uint32_t Index);
	// the lamps of the scenery model (its numbered lights): the state of each shown, and made the default of its node
	void renderLamps();
	void renderLamp(TAnimModel const *Instance, int const Index);
	// the record of the part in the text of its file; none when no file read has it alone
	t3d_edit::Submodel const *t3dRecord(std::uint32_t Node) const;
	// the look of the part as it is now, changed here or as its file has it; none when it isn't written alone in a file
	std::optional<t3d_edit::Look> lookOf(std::uint32_t Node) const;
	// the name of the part as it is now, changed here or as the model has it
	std::string nameOf(std::uint32_t Node) const;
	// the name and the look of the part picked, changed in the inspector and shown on the model the game has
	void renderName(std::uint32_t Index);
	void renderLook(std::uint32_t Index);
	bool renameNode(std::uint32_t Node, std::string const &Name);
	bool editMap(t3d_edit::Look &Look);
	// the text typed for the name and the map of the part picked, taken anew from it when another one is picked
	void syncTyped(std::uint32_t Index);
	// the looks and the names of the parts as the snapshot has them, shown on the model the game has
	void restoreLooks(std::unordered_map<TSubModel const *, t3d_edit::Look> const &Wanted);
	void restoreNames(std::unordered_map<TSubModel const *, std::string> const &Wanted);
	// the look and the name changed of the node written as edits of the text of its file
	void lookEdits(std::uint32_t Node, t3d_edit::Submodel const &Record, std::vector<t3d_edit::Submodel> const &Records, std::size_t RecordIndex,
	               std::vector<t3d_edit::Edit> &Changes) const;
	bool textChanged(std::uint32_t Node) const;
	// the look shown on the part of the model the game has; a map other than Before is looked for where the game looks for the
	// textures of the model
	void showLook(TSubModel &Part, t3d_edit::Look const &Look, t3d_edit::Look const &Before) const;
	// the lamps shown as they were before a state was picked here
	void restoreLamps();
	// the state of the lamp of the scenery model shown, picked: shown at once, the states before kept till it's made the default
	void pickLamp(int Lamp, float State);
	// the part can have its pivot moved: its vertices are written in the file and the game has them, and so are its children
	bool canPivot(std::uint32_t Node) const;
	// the pivot of the part moved by Offset in its space: its vertices move the other way, in the model the game has and in the model
	// held, and its transform and those of its children follow, so that nothing moves where it's drawn
	bool movePivot(std::uint32_t Node, glm::vec3 const &Offset);
	// the vertices of the part moved by Offset in its space, in the model the game has and in the model held; false when the game
	// has none it can change
	bool shiftVertices(std::uint32_t Node, glm::vec3 const &Offset, bool Held);
	// the file of t3dFiles was written: the pivots of the parts it writes are now as it has them
	void pivotsWritten(std::size_t File);
	// the button which takes the part out, greyed with the reason when it can't be; true when it was taken out
	bool render_remove(std::uint32_t Index);
	// the cab shown, as the driver has it: its train; none for any other model
	TTrain *cabTrain() const;
	// the part of the cab the lamp of the cab shows when lit, when a new light can hang on it
	std::optional<std::uint32_t> cabLampPart() const;
	// the parts of the lighting a light can hang on: those the game lights up as lamps (the lamps of a scenery model, the lamps and the
	// signals of a vehicle, the lamps of a cab); none when the model has none
	std::vector<std::uint32_t> lightingParts() const;
	// the part of the lighting a light put where the model was clicked hangs on: the one clicked or the one the part clicked is in, in
	// the cab its lamp, else the nearest one; none when the model has no lighting
	std::optional<std::uint32_t> lightingParent(std::optional<std::uint32_t> Clicked, glm::dvec3 const &Point) const;
	// the switches of the lights of the cab it has (TTrain::cab_light), under the choice of the cab
	void renderCabLights() const;
	// the cabs of the vehicle to pick from, those its .mmd defines, when it has more than one
	void renderCabChoice(TDynamicObject &Vehicle);
	// over the 3d view: the frame of the part picked, the marks of the light sources and the gizmo
	void render_view();
	// the marks of the light sources; a click on one picks its node
	void render_marks(glm::dmat4 const &Placement, bool Clicked);
	void render_gizmo(glm::dmat4 const &Placement, glm::dvec3 const &Camera);
	void select(std::uint32_t Node);
	// a click on a node: with Ctrl a light source is picked too, or no longer, beside the one picked
	void clicked(std::uint32_t Node);
	void pickToo(std::uint32_t Node);
	// the light sources of the list from the one picked to the one clicked picked too, as Shift+click picks them
	void pickRange(std::vector<std::uint32_t> const &Listed, std::uint32_t Node);
	// the node picked, or one of the light sources picked with it
	bool picked(std::uint32_t Node) const;
	// what a change made of the light picked, made of the light sources picked with it too
	void lightsChanged(eu07m::payload::light const &Before, eu07m::payload::light const &After);
	// the submodel of the node in the model the game has, or none when that model doesn't match the file
	TSubModel *submodel(std::uint32_t Node) const;
	// where the model is drawn: its space in the world
	std::optional<glm::dmat4> placement() const;
	// the part of the model at the point of the world: the smallest box of geometry holding it
	std::optional<std::uint32_t> node_at(glm::dvec3 const &Point) const;
	// the part the ray from Origin along Direction meets first, and where it meets it; with After, the part it meets next behind that
	// one (the first again past the last)
	std::optional<std::pair<std::uint32_t, glm::dvec3>> nodeOnRay(glm::dvec3 const &Origin, glm::dvec3 const &Direction, std::optional<std::uint32_t> After = std::nullopt) const;
	// how far along the ray it meets the part, by its triangles or, without any, by its box; none when it misses it
	std::optional<double> partOnRay(std::uint32_t Node, glm::dmat4 const &Placement, glm::dvec3 const &Origin, glm::dvec3 const &Direction) const;
	// what the press under the cursor hit: the part along the ray under the cursor first, as the depth the renderer reads there holds
	// the ground alone; else the point of the ground and the part holding it
	PickHit pickHit() const;
	// the press hit the vehicle shown before the node of the scenery picked under the cursor
	bool hidesNode(scene::basic_node const &Node) const;
	// the light source of the node, the first one when it has more
	std::optional<std::uint32_t> light_of(std::uint32_t Node) const;
	// the name of the part in words: the part of the vehicle it is, or the name of its node
	std::string part_name(std::uint32_t Node) const;
	// the change of a component shown on the model the game has
	void show_change(std::uint32_t Index) const;
	void moved(std::uint32_t Node);
	// a change made: the model before it kept to be taken back, once a press of the mouse or a drag
	void changed();
	snapshot take(bool Whole) const;
	void restore(snapshot const &Snapshot);
	void apply_tree(tree_change const &Change, bool Forward);
	void push_change(snapshot Snapshot);
	// takes back or does again the changes till the model is as it was saved last, or as it was opened
	void backToSaved();
	// after a change taken back or made again: the lights shown as they are, the next change kept from here
	void settled();
	void add_light(std::uint32_t Parent, glm::vec3 const &Position, glm::quat const &Rotation, bool Spot);
	void place_light(glm::dvec3 const &Point, std::optional<std::uint32_t> Part);
	void fly_to(std::uint32_t Node) const;
	void fly_to_vehicle(TDynamicObject const &Vehicle) const;
	void save();
	// the poses of the parts of what is shown: of the scenery model or of the vehicle; none when nothing is shown
	part_poses *poseHolder() const;
	// the part moves in the game, so it can be shown moving
	bool animatable(std::uint32_t Node) const;
	// the node, or the nearest one above it which moves in the game
	std::optional<std::uint32_t> movingPart(std::uint32_t Node) const;
	// the axis the game moves the part about or along, when it has set one
	std::optional<glm::vec3> gameAxis(std::uint32_t Node, bool Slide) const;
	Motion defaultMotion(std::uint32_t Node) const;
	// the part shown moved as Motion says
	void setMotion(std::uint32_t Node, Motion const &Moved);
	// the axis the part is turned about or slid along, in its space
	glm::vec3 motionAxis(std::uint32_t Node, Motion const &Moved) const;
	// over the 3d view: the axis the part picked moves about or along
	void renderMotionAxis(glm::dmat4 const &Placement) const;
	// every part shown moving taken back to rest
	void restPoses();
	// the movement of the part picked: in the inspector
	void renderMotion(std::uint32_t Index);
	// the part grabbed in the view and dragged: in the 3d view
	void renderPoseDrag();
	// the space of the submodel in the space of the model, with the parts shown moving moved
	glm::dmat4 posedSpace(TSubModel const &Submodel) const;

	bool m_active{false};
	target m_target; // shown
	std::optional<target> m_pending; // asked for while the one shown has changes not saved
	std::optional<target> m_kept; // the one shown kept although another was asked for: it isn't asked again until another one is
	TDynamicObject *m_pickedvehicle{nullptr}; // in the window of the node bank
	TAnimModel *pickedInstance{nullptr}; // clicked, though it isn't selected (PickInstance())
	int m_part{0}; // of a vehicle, the one wanted: 0 the body, 1 the cab
	scene::basic_node *m_lastselected{nullptr};
	TModel3d *m_source{nullptr}; // the model shown, as the game has it
	// the lamps of the cab lit to be looked at, by the names of their ..._on parts, with how the ..._on and the ..._off were shown before
	struct lamp_test
	{
		int on{0};
		int off{0};
	};
	std::map<std::string, lamp_test, std::less<>> lampTests;
	TModel3d *lampTestModel{nullptr}; // the model the lamps lit are of
	std::string m_path; // of the .t3d file, empty when the model has none
	std::string m_problem; // why the model shown can't be edited
	eu07m::model m_model;
	// a .t3d file the model is read from, as read or written last
	struct T3dFile
	{
		std::string path; // on the disk
		std::string name; // as the game names it, from its folder (t3d_edit::FileKey)
		t3d_edit::Document text;
	};
	std::vector<T3dFile> t3dFiles; // the .t3d of the model first, then the files it includes; empty when the model has none
	t3d_edit::IncludeIndex includeIndex; // which files of the game include which, read when a part of a file included is first picked
	std::unordered_map<TSubModel const *, T3dLink> t3dLinks; // the submodels the text had then, taken out since or not
	std::vector<TSubModel *> m_submodels; // of the nodes of the file, in the model the game has; empty when they don't match
	std::vector<std::optional<box>> m_boxes; // of the geometry of the nodes, each in its space
	bool m_dirty{false};
	std::string m_message;
	std::int64_t m_selected{-1}; // the node picked
	std::vector<std::uint32_t> m_together; // the light sources picked with the node picked, a light source too: changed with it
	bool m_scrolltoselected{false};
	tool m_tool{tool::lights};
	gizmo m_gizmo{gizmo::move};
	bool m_marks{true}; // the light sources marked in the 3d view
	bool m_gizmoshown{false};
	bool m_tookpress{false};
	std::optional<bool> m_placing; // a light to be put where the model is clicked: a spot or a point light
	std::vector<snapshot> m_undo;
	std::vector<snapshot> m_redo;
	std::optional<std::size_t> savedStep{0}; // how many changes there were to take back when the files were read or saved; none when the changes kept don't lead there
	snapshot m_before; // the model when no press or drag was going on
	bool m_changing{false}; // the press or the drag going on has changed the model, its change is kept
	std::optional<std::uint32_t> m_pick_after; // the part put back by the change taken back or made again, to be picked
	std::string m_filter; // of the parts in the list of all of them
	bool m_whole{false};
	bool m_scanned{false}; // the folder of the models was looked through
	std::vector<std::string> m_files; // of the models, relative to their folder
	std::vector<std::size_t> m_found; // those of them the search takes
	std::string m_filesearch;
	std::unordered_map<std::uint32_t, Motion> motions; // of the parts shown moving, by their nodes
	std::unordered_map<TSubModel const *, glm::dmat4> posedParts; // the poses of their submodels
	std::optional<PoseDrag> poseDrag;
	// how far the pivot of each part was moved since the model was opened, in its space as the game has it, and how far of it the files
	// had when they were written last
	std::unordered_map<TSubModel const *, glm::vec3> pivotShift;
	std::unordered_map<TSubModel const *, glm::vec3> savedPivots;
	std::unordered_map<TSubModel const *, t3d_edit::Look> looks; // of the parts changed here; the others are as their files have them
	std::unordered_map<TSubModel const *, std::string> names; // of the parts renamed here
	std::unordered_map<TSubModel const *, TSubModel const *> copies; // the parts copied here, not yet written, and the parts they're copies of
	std::optional<std::pair<std::uint32_t, std::uint32_t>> dropped; // a part dropped on another one in the list: to be hung on it
	std::string typedName;
	std::string typedMap;
	std::int64_t typedFor{-1}; // the node typedName and typedMap are of
	std::vector<float> lampDefaults; // the states of the lamps of the scenery model before one was picked here; empty when none was
	glm::vec2 pressAt{0.f}; // where the left button came down in the view last: the pick of the press comes a few frames later
	// the part the last click in the view hit, and where it was: a click again there goes on to the part behind it, as the needle
	// behind the glass of a gauge
	std::optional<std::uint32_t> lastHit;
	glm::vec2 lastHitAt{0.f};
};
