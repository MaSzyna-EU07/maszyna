/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include "application/editorroadhistory.h"
#include "application/editortool.h"
#include "editor/editorCrossing.hpp"
#include "editor/editorRoad.hpp"
#include "editor/editorTerrainStreamer.hpp"
#include "scene/heightmapterrain.h"
#include "utilities/functionref.h"
#include "world/Road.h"
#include "world/RoadBarrier.h"
#include "world/RoadBridge.h"
#include "world/RoadBusBay.h"
#include "world/RoadPoint.h"
#include "world/Segment.h"

#include "imgui/imgui.h"
#include <array>
#include <chrono>
#include <cstddef>
#include <functional>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include <glm/glm.hpp>

class TAnimModel;
namespace bridge_plan
{
class Decks; // editor/editorBridgePlan.hpp
}

// the field of work of the roads: the road pieces, the junctions, the level crossings and the traffic points selected, built and
// changed (editormoderoad.cpp), the vertical profile of a road (editormoderoadprofile.cpp), the terrain led to the roads and the
// structures under the tracks (editormoderoadstructures.cpp)
class RoadTool final : public editor_tool
{
  public:
	RoadTool(editor_services &Services, editor_road_history &History);
	void update() override;
	void draw_overlay() const override;
	void render_options() override;
	void render_windows() override;
	void RenderSelection();
	// the road window is open, the left mouse button belongs to its tools
	bool IsOpen() const { return toolState.window; }
	void Show(bool const Shown) { toolState.window = Shown; }
	bool LanesShown() const { return toolState.lanes; }
	void ToggleLanes() { toolState.lanes = false == toolState.lanes; }
	int Chosen() const { return toolState.tool; } // 0: select, 1: build, 2: place
	void Choose(int const Tool);
	int PlacedKind() const { return toolState.placekind; }
	void ChoosePlaced(int const Kind) { toolState.placekind = Kind; }
	bool ProfileShown() const { return profileView.open; }
	void ToggleProfile();
	void Click();
	// the same with a click which landed at specified point
	void ClickAt(glm::dvec3 const &Ground);
	std::string const &Status() const { return toolState.status; }
	// the left button pressed and let go over the view
	void Press() { toolState.held = true; }
	void Release();
	// Alt+LMB: the drag of the heights of the selected points begun on a point, and finished
	bool LiftStart();
	void LiftFinish();
	bool IsLifting() const { return toolState.lifting; }
	bool Delete();
	bool Split();
	// the menu of the piece of road a click of the right mouse button lands on, with the select tool: the button pressed and let go,
	// and the menu itself, drawn once a frame
	void ContextPress();
	void ContextRelease();
	void RenderContext();
	// Esc: what's going on given up. ToolToo: with the window open and nothing to give up, the tool gives way to the selection
	void Escape(bool ToolToo);
	// a step of the history undone or redone. returns: the record of the opposite step
	editor_road::record Restore(editor_road::record const &Record, bool Undo);
	// why a step of the history can't be undone or redone: it gives a road other ways for the buses while it has vehicles on it; empty if it can
	static std::string BusPathsInUse(editor_road::record const &Record);
	// what the panel says at its bottom
	void Tell(std::string Text) { toolState.status = std::move(Text); }
	editor_selftest_result selftest(std::string const &Command, std::istringstream &Words) override;

	// the model of a structure written and put in the scenery; nullptr if it couldn't be written. HolesKept: whether the outlines of its
	// holes were written beside it
	TAnimModel *WriteStructure(std::string const &Folder, std::string const &Models, std::string const &Name, glm::dvec3 const &At, crossing::result const &Made, bool &HolesKept);
	// the choice of the textures of the structures
	void RenderStructureTextures();
	// the textures chosen for the structures, and the metres one of them repeats over
	std::string const &StructureMaterial() const { return toolState.structure_material; }
	std::string const &StructureSteel() const { return toolState.structure_steel; }
	float StructureTile() const { return toolState.structure_tile; }
	float Offset() const { return toolState.offset; } // height above the ground the roads are built at

  private:
	void cancel();
	// what a click of the build tool would make
	struct Plan
	{
		std::vector<segment_data> pieces; // axes of the pieces, in the order they're laid
		editor_road::loose_end snap; // loose end of a road or arm of a junction the road is led to
		editor_road::branch start; // junction made, or given another arm, for a road led out of the side of a road or out of a junction
		bool hasstart{false};
		editor_road::branch end; // the same for a road led into the side of a road or into a junction
		bool hasend{false};
		std::string error; // why there's nothing to make
	};
	struct ToolState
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
		junction_node::traffic_control crossingcontrol{junction_node::traffic_control::none}; // the signs or the lights they get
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
		Plan plan; // what a click would make at the moment, worked out once a frame for display
		glm::dvec3 hover{0.0}; // point of a road or a junction under the cursor a road can be led out of
		bool hashover{false};
		glm::dvec3 mouse{0.0};
		std::string status;
	};
	bool renderLayout(road_node::state &State);
	// the textures of the roads and junctions of the scenery
	std::vector<TextureUse> texturesUsed() const;
	bool renderMaterial(char const *Label, std::string &Value);
	static bool renderTextureAngle(std::optional<float> &Angle);
	void surfaceTypeChanged(road_node::state &State);
	bool renderUnevenness(road_node::state &State) const;
	void renderJunctionLayout(junction_node &Junction);
	void junctionApply(junction_node &Junction, junction_node::state const &State);
	// leads the banks of the corners of a junction to the ground beside it
	void junctionBankToGround(junction_node &Junction);
	// how far from specified point, and how far down, a slope of the grade set for the banks gets to the ground.
	// Outwards: the way the slope leads, seen from above
	std::pair<float, float> bankReach(glm::dvec3 const &Edge, glm::dvec3 const &Outwards) const;
	// the point where pieces meet or end nearest to the cursor on the screen, within a few pixels; it's found under the
	// terrain too, where the click on the ground doesn't get near it
	bool jointOnScreen(glm::dvec3 &Joint) const;
	double liftOffset() const;
	// what's selected in the road tool, and what a road was to be led out of, forgotten once it's removed
	void forgetRemoved();
	bool renderSpawnSet(roadpoint_node::state &State);
	bool renderJunctionSurface(junction_node::state &State);
	bool renderJunctionKerb(junction_node::state &State);
	bool renderJunctionSide(junction_node::state &State);
	bool renderJunctionBanks(junction_node &Junction, junction_node::state &State, bool &Changed);
	bool renderJunctionMedian(junction_node::state &State);
	// a road being led from the point to build from to the cursor
	struct Lead;
	void clickJoint(glm::dvec3 const &Joint);
	void clickSelect(glm::dvec3 const &Ground);
	bool carryOn(editor_road::loose_end const &End, glm::dvec2 const &Outwards);
	bool startOff(glm::dvec3 const &Ground);
	void clickStart(glm::dvec3 const &Ground);
	void clickBuild();
	void bankSide(road_node::state &State, int const Side, std::vector<road_busbay::span> const &Bays) const;
	bool renderEndLanes(road_node::state const &State, std::array<int, 2> &Counts);
	bool renderLaneCounts(road_node::state &State);
	bool renderSurfaceType(road_node::state &State);
	bool renderSurface(road_node::state &State);
	bool renderSide(char const *Label, road_node::side_data &Data);
	bool renderKerbs(road_node::state &State);
	bool renderBankLead();
	bool renderBanks(road_node::state &State, bool &Changed);
	bool renderMedian(road_node::state &State);
	void renderBuildOptions();
	void renderRoadpointSelection();
	void renderHeights();
	void renderPointShape(editor_road::piece_end const &End);
	void renderPointsSelection();
	void renderJunctionSelection();
	void renderPieceSelection();
	// what the road tools draw over the view
	struct Overlay;
	// the vertical profile of the selected road in a window of its own: the road and the ground along it, the nodes (the points
	// where its bezier parts meet or end) picked in the graph or in the view and dragged up or down, and what's made of them:
	// level, one grade, a vertical curve, over the ground, up or down by, evened out (editormoderoadprofile.cpp)
	struct ProfileView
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
		std::size_t history{0}; // the revision of the history the profile was read at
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
	ProfileView profileView;
	void profileWindowOpen();
	void profileSample();
	void profileSelectPoints();
	// the heights and the grades of the nodes of the road written into its pieces, as one step of the history
	bool profileCommit(road_node *Road, std::vector<double> const &Heights, std::vector<double> const &Grades);
	// the whole road evened out by the grade and the radii set
	void profileSmooth();
	// the terrain shaped to the road with a modifier, the way the formation of a track does: under the roadway and its shoulders
	// flat at the surface, with slopes 1:n to the ground beside; of the selected road or of all of them
	void shapeTerrain(bool Remove);
	// at every crossing of the selected road with the formation of a track (a modifier of the terrain along it), where the road
	// runs under it: an arch, a frame viaduct or a box culvert with its faces along the track and the wing walls along the slopes,
	// the ground before the faces cut away; written as models of their own with the outlines of their holes beside them.
	// Remove: the ones of the road taken away and their holes closed
	void buildStructures(bool Remove);
	// the roads the terrain is led to: all of them, or the selected one with the pieces it goes on in
	std::vector<road_node *> roadsChosen() const;
	// the modifiers a road shapes the terrain with, in parts where a stretch is left alone
	void addModifiers(road_node const &Road, bridge_plan::Decks const &Bridges, std::vector<heightmap::modifier> &Out, std::size_t &UnderTracks);
	// the terrain led to the selected road alone
	void leadSelected();
	std::vector<heightmap::modifier> unleadSelected();
	void leadBack(std::vector<heightmap::modifier> Taken);
	// the models whose names begin with any of the prefixes taken away in a step of the history, the holes of them closed; how many
	std::size_t structuresRemove(std::vector<std::string> const &prefixes, std::string const &Folder);
	// the files of structures of this scenery deleted which no model uses, nor one Ctrl+Z or Ctrl+Y may put back
	void structureFilesCleanup();
	// the terrain within the outline raised to the height at least: over a structure under an embankment
	// the ground of the cells of the grid cut out whole round the holes of a structure, put into its model: the terrain's own
	// triangles on its last heights, cut along the edges of the holes, textured with the material covering most of the chunk
	void groundOfStructure(crossing::result &Made);
	void raiseTerrain(std::vector<glm::dvec2> const &Outline, double Height);
	// the textures of walls under textures/, to choose the one of the structures from
	void structureTexturesSearch(bool Earth);
	// the kind and the settings chosen as it will be built, turned round by dragging it
	static void renderStructurePreview(crossing::options const &Options);
	// the sections of the road profile window: the terrain led to the road shown there, and the structures under the tracks
	void renderTerrainOptions(road_node *Road);
	void renderStructureOptions(road_node *Road);
	void renderStructureKind();
	// What done with the road selected for it, the profile sampled anew afterwards
	void onProfile(road_node *Road, std::function<void()> const &What);
	// what's chosen in the window done to the selected nodes
	void profileOperation();
	void selectRoad(road_node *Road);
	void selectJunction(junction_node *Junction);
	void applySettings();
	void renderBarriers(bool Bare = false);
	void barriersApply(std::vector<road_barrier::entry> const &Barriers);
	// true if what's built along the selected piece can be changed
	bool restyleAllowed();
	struct RoadsidePlace
	{
		glm::dvec3 position{0.0};
		double angle{0.0}; // of the front of the model
		glm::dvec3 outwards{0.0}; // away from the road, level
		glm::dvec3 onwards{0.0}; // the way of the traffic of that side, level
	};
	// the bays for the buses along the selected piece, with the models of their shelters (editormoderoadbusbays.cpp)
	void renderBusbays();
	void renderBusbay(std::size_t Index);
	void renderBusbayFields(std::size_t Index, road_busbay::entry &Bay);
	void renderBusbayWarnings(road_busbay::entry const &Bay);
	std::vector<std::string> busbayLook(road_node const &Road, road_busbay::entry const &Bay) const;
	bool busbayTry(road_busbay::entry Bay, bool Forbuses);
	bool renderBusbayShape(road_busbay::entry &Bay, road_node::state const &Road) const;
	void renderBusbayShelter(std::size_t Index, road_busbay::entry const &Bay);
	void busbayAdd(bool Onleft);
	void busbayChange(std::size_t Index, road_busbay::entry const &Bay);
	void busbayRemove(std::size_t Index);
	void busbayShelter(std::size_t Index, std::string const &File);
	void busbayShelterBack(std::size_t Index);
	bool busbaysApply(std::vector<road_busbay::entry> const &Bays);
	RoadsidePlace busbayPlace(road_node const &Road, road_busbay::entry const &Bay) const;
	TAnimModel *busbayModel(road_busbay::entry const &Bay) const;
	std::string busbayModelFile; // file of a shelter typed in
	// the bridges of the selected piece (editormoderoadbridges.cpp)
	void renderBridges();
	void renderBridge(std::size_t Index);
	bool renderBridgeFields(road_bridge::entry &Bridge);
	std::vector<std::string> bridgeNotes(road_bridge::entry const &Bridge);
	std::vector<std::string> bridgeLook(road_node const &Road, road_bridge::entry const &Bridge) const;
	void bridgeFeet(road_node const &Road, road_bridge::entry &Bridge) const;
	void bridgesEdit(function_ref<bool(std::vector<road_bridge::entry> &)> Change);
	void bridgeAdd();
	road_bridge::entry bridgeFresh(road_node const &Road, std::pair<double, double> Under) const;
	void bridgeChange(std::size_t Index, road_bridge::entry const &Bridge);
	void bridgeFit(std::size_t Index);
	void bridgeRemove(std::size_t Index);
	// what the panel says of the bridges, or of the bays, of the selected piece, looked up once a second: the roads and the tracks aren't
	// gone through with every frame
	template <typename Entry_> struct PanelNotes
	{
		road_node const *road{nullptr};
		double until{0.0};
		std::vector<std::pair<Entry_, std::vector<std::string>>> entries;

		template <typename Look_> std::vector<std::string> lines(road_node const &Road, Entry_ const &Entry, double const Now, Look_ const &Look)
		{
			if (road != &Road || Now > until)
			{
				road = &Road;
				until = Now + 1.0;
				entries.clear();
			}
			for (auto const &[entry, known] : entries)
			{
				if (entry == Entry)
					return known;
			}
			return entries.emplace_back(Entry, Look(Road, Entry)).second;
		}
	};
	PanelNotes<road_bridge::entry> bridgeNotesKept;
	PanelNotes<road_busbay::entry> busbayNotesKept;
	// the road signs beside the selected piece (editormoderoadsigns.cpp)
	struct PlacedSign
	{
		TAnimModel *model{nullptr};
		std::string code;
		bool onleft{false};
		float at{0.f}; // m along the axis of the piece
	};
	RoadsidePlace signPlace(road_node const &Road, bool Onleft, double Station) const;
	std::vector<PlacedSign> signsBeside() const;
	bool signCombo(char const *Label, std::string &Code);
	void renderSigns();
	bool renderSign(PlacedSign const &Sign);
	bool signChangeable(PlacedSign const &Sign);
	std::string signIssue(double Station, glm::dvec3 const &Position) const;
	// Like: the sign it's put in place of, which it takes the layer, the place, the turn and the scale of
	TAnimModel *signCreate(std::string const &Code, glm::dvec3 const &Position, glm::vec3 const &Angles, TAnimModel const *Like = nullptr);
	void signAdd(std::string const &Code, bool Onleft, double Station);
	void signReplace(PlacedSign const &Sign, std::string const &Code);
	void signMove(PlacedSign const &Sign, bool Onleft, double Station);
	void signTurn(PlacedSign const &Sign);
	struct SignChoice
	{
		std::vector<std::string> codes; // of the signs in the game data
		bool searched{false};
		std::string code{"a-7"}; // the next sign put, and where
		float at{10.f};
	};
	SignChoice signChoice;
	// the signs the panel lists, looked up once a second and after each change made in it
	struct SignList
	{
		road_node const *road{nullptr};
		double until{0.0};
		std::vector<PlacedSign> signs;
	};
	SignList signList;
	std::vector<PlacedSign> const &signsListed();
	// the steps of the selftest script (editormoderoadselftest.cpp)
	road_node *selftestRoad(std::istringstream &Words, std::string &Action);
	void selftestBusbay(std::istringstream &Words);
	void selftestBridge(std::istringstream &Words);
	void selftestSign(std::istringstream &Words);
	// sets the width of the road at the selected points, or the height of each of them
	void pointWidth(float const Width);
	void pointHeights(std::vector<double> const &Heights);
	void dragEnd();
	// the roll of the road at the selected points, % of the width: positive lowers the inside of the bend there (on a straight
	// the right side, going the way the first piece at the point goes); Auto: the roll the bend calls for at the speed of the road
	void pointRoll(double const Percent, bool const Auto);
	bool pointsApply(std::vector<std::pair<road_node *, road_node::state>> const &Changes, std::vector<std::pair<junction_node *, junction_node::state>> const &Junctions);
	// takes the selected points out of their roads
	bool pointsDelete();
	// puts a roundabout around specified point
	void makeRoundabout(glm::dvec3 const &Ground);
	// leads the banks of the selected piece, or of the whole road, to the ground beside it
	void bankToGround();
	// level crossings and traffic points
	void selectRoadpoint(roadpoint_node *Point);
	// works out the point a click of the place tool would make. Fresh: even if the cursor is where it was the last time
	void roadpointAim(bool const Fresh);
	void roadpointPlace();
	void roadpointApply(roadpoint_node &Point, roadpoint_node::state const &State);
	// Point: the point the controls are for, nullptr for the one about to be made
	bool renderRoadpointLayout(roadpoint_node::state &State, roadpoint_node const *Point);
	// Fresh: the ground which wasn't looked up yet is gathered on the spot, instead of a bit of it each frame
	Plan planNext(bool const Fresh);
	// Firstgrade, Lastgrade: slopes the road has to start and end with, nullptr for none
	void leadOverGround(std::vector<segment_data> &Pieces, double const *Firstgrade, double const *Lastgrade, bool const Fresh) const;
	ToolState toolState;
	struct ContextMenu
	{
		glm::dvec3 ground{0.0};
		std::chrono::steady_clock::time_point pressed;
		glm::vec3 angle{0.f};
		glm::vec2 mouse{0.f};
		bool armed{false};
		bool pending{false};
	};
	ContextMenu contextMenu;
	std::optional<road_node::state> copiedLayout; // taken from a piece to be pasted on another

	editor_services &services;
	editor_road_history &history;
	terrain_streamer &streamer{EditorTerrain};
};
