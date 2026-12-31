/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include "application/editorterrainhost.h"
#include "application/editortool.h"
#include "editor/editorParcel.hpp"
#include "editor/editorScatter.hpp"
#include "editor/editorTerrain.hpp"
#include "editor/editorTerrainStreamer.hpp"
#include "editor/editorTrackBed.hpp"
#include "scene/heightmapterrain.h"

#include "imgui/imgui.h"
#include <array>
#include <cstddef>
#include <cstdint>
#include <set>
#include <span>
#include <string>
#include <utility>
#include <vector>

#include <glm/glm.hpp>

class TerrainChunkList;

// the field of work of the terrain: the chunks, the brushes, the materials, the water, the grass, the fields and the track bed cut out
class TerrainTool final : public editor_tool
{
  public:
	// the tool of the terrain the left mouse button works
	enum class ToolKind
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
	TerrainTool(editor_services &Services, editor_terrain_host &Host, TerrainChunkList &ChunkList);
	void draw_overlay() const override;
	void render_options() override;
	ToolKind Chosen() const { return tool; }
	void Choose(ToolKind Tool);
	void PutAway() { tool = ToolKind::none; } // the field of work left
	bool IsBrush() const
	{
		using enum ToolKind;
		return tool == sculpt || tool == smooth || tool == level || tool == paint || tool == restore || tool == holes ||
		       (tool == grass && false == grassPath);
	}
	bool IsClicking() const
	{
		using enum ToolKind;
		return tool == chunks || tool == spacing || tool == water || tool == fill ||
		       tool == fields || grassOnPath();
	}
	// the brush worked while the button is held; EndStroke: it isn't
	void Brush(double Deltatime);
	void EndStroke() { stroke = false; }
	void SetBrushRadius(float const Radius) { brushRadius = Radius; }
	// handles a click of the chunk, spacing and water tools (Shift: the other way round)
	void Click(bool const Shift);
	bool BrushKey(int const Key, int const Action, int const Mods);
	// Alt+LMB with the ground texture or the 3D grass: the material or the kind of grass under the cursor chosen in its palette
	void PickUnderCursor();
	// the point of the ground of the terrain under the cursor, found along the ray through the cursor, so it's found also over
	// a hole and behind the grass. returns: false if the ray meets no terrain
	bool Cursor(glm::dvec3 &World) const;
	// a press which picks the target height of the level brush, with Ctrl or after its button: true when it was one, it levels nothing then
	bool PickTarget();
	// the path of the 3D grass has points clicked
	bool HasGrassPath() const { return grassOnPath() && false == grassPathPoints.empty(); }
	void DropGrassPoint() { grassPathPoints.pop_back(); }
	void ClearGrassPath() { grassPathPoints.clear(); }
	// the grass grown (or taken away, Erase) in the band along the path clicked, as one step of the history
	void GrowGrassAlong(bool Erase);
	void ChooseGrassKind(int const Index) { grassKind = Index; }
	heightmap::modifier::natural_shape const &NaturalShape() const { return naturalShape; }
	// the material of the name put in the field of the new one; and in the palette, as the entry painted
	void ChooseMaterial(std::string const &Name);
	void AddMaterial(std::string const &Name);
	// the water chosen in the list let go, the terrain was put back to another state
	void ForgetWater();
	// the chunks chosen with the spacing tool
	bool HasSelection() const { return false == selection.empty(); }
	std::size_t SelectedCount() const { return selection.size(); }
	void Select(heightmap::chunk_key const &Key, bool Add);
	void SetConversion(float Spacing, bool Paint);
	// converts the point spacing of the selected chunks to convertSpacing
	void ConvertSelected();
	// the chunks selected with the spacing tool taken out of the terrain, in one step of the history
	void RemoveSelected();
	// adds chunks around the camera, Count along a side, at the height of the ground under each grid point where there's any
	void AddChunksAround(int const Count);
	void SetFill(int Entry, float Feather, float Rotation, std::vector<glm::dvec3> Outline);
	// fills the outlined area with the material of the chosen palette entry, turned by paintRotation
	void FillArea();
	void CutTrackBed();
	std::string const &Status() const { return status; }

  private:
	// the 3D grass tool grows the grass under the brush, or (grassPath) in a band along a path clicked on the ground
	bool grassOnPath() const { return tool == ToolKind::grass && grassPath; }
	// the panels of render_options(): the settings of the terrain tool chosen, one panel a tool, then what all of them share
	void renderToolPanel();
	void renderChunksPanel();
	void renderSpacingPanel();
	void renderBrushPanel();
	void renderMaterialsPanel();
	void renderFillPanel();
	// the outline of the fill cut as a hole or closed, grass grown in it or taken away
	void renderOutlineTools();
	void renderWaterPanel();
	// the bodies of water made, the one chosen changed
	void renderWaterList();
	void renderModifiersPanel();
	void renderFilesPanel();
	// the slopes of the formation modifiers made natural, in the panel of the modifiers
	void renderNaturalSlopesUi();
	ToolKind tool{ToolKind::none};
	// the grass of the terrain: the palette, the kind grown, presets
	void renderGrassUi();
	// takes the height of whatever is under the cursor (terrain, track, model) for the target of the level brush. returns: false if there's nothing
	bool pickTarget();
	void renderGrassPathUi();
	// the kind of grass growing the densest under the cursor
	bool grassAtCursor(std::uint16_t &Kind) const;
	// what's painted at the point of the terrain under the cursor: the materials with their share (%), the slots of the chunk in use
	bool paintAtCursor(std::vector<std::pair<std::uint16_t, int>> &Weights, std::size_t &Used) const;

	// the fields (editormodefields.cpp): surfaces cut out of the terrain within the outline of the Fill tool, each with a material
	// of its own, kept in a list to be changed later; painted into the paint of the chunks, or as a mesh of its own over a hole
	// (out of the 8 materials a chunk holds, its seam showing); the ground under them made wavy; the slopes of the formation
	// modifiers made natural
	struct FieldSettings
	{
		float feather{1.0f}; // metres the field blends into the ground around over
		float noise{0.3f}; // metres its edge wanders in and out by
		float noise_scale{4.0f}; // about how long the waves of the edge are
		int grass{-1}; // the 3D grass under it: -2 left, -1 taken away, 0 or more: that kind grown
		bool separate{false}; // a mesh of its own over a hole instead of the paint of the chunks
		bool everywhere{false}; // where the slopes are made natural: the whole scenery, or around the camera
		float radius{1500.0f};
	};
	FieldSettings fieldSettings;
	// the ground under a field made wavy: rolling hills, furrows of a field, bumps, long waves, a hollow or a mound
	struct WaveSettings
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
	WaveSettings waveSettings;
	// the crop sown in the field cut out: 0 none (the material of the palette, the grass chosen), else a preset of
	// editormodefields.cpp which gives the material, the 3D grass and the layout of the field
	int cropChosen{0};
	float cropSown{0.f}; // stalks per square metre of the crop sown in the field cut out, "dens=" of its field
	void renderCropOptions();
	// the preset Crop put in the settings of the Fields: the waves of the ground, the edge
	void chooseCrop(int Crop);
	// the kinds of the grass palette named as the crops take the plants of the presets as they are now
	void updateCropKinds();
	void renderFieldLayout();
	// the crop chosen put on the field cut out: its texture (where the game has it), its 3D grass, its tramlines and the stalks sown
	void sowCrop(heightmap::surface_patch &Patch);
	// From data: the outline of the field taken from the cadastral parcels of ULDK (GUGiK), a click on the ground or the number
	bool parcelClick{false};
	std::array<char, 64> parcelNumber{};
	std::vector<std::vector<glm::dvec2>> parcelsTaken; // taken so far, joined into the outline
	std::vector<std::string> parcelIds;
	std::string parcelStatus;
	void renderParcelOptions();
	parcel::request parcelRequest; // the parcel being fetched, in a thread of its own
	bool parcelAdd{false}; // what's being fetched is joined to those taken
	// the parcel under World (or of Number when it isn't empty) asked for; Add: joined to those taken, or taken away when it's one
	// of them. The answer is taken by parcelAnswer() once it has come
	void parcelFetch(glm::dvec3 const &World, std::string const &Number, bool Add);
	void parcelAnswer();
	// the grass of the field Patch grown in it: as dense as its field sows it, or fully
	void growPatchGrass(heightmap::surface_patch const &Patch);
	// the tramlines of a field painted (heightmap::surface_patch::field): the soil in the ruts, the grass thinned
	void paintTramlines(heightmap::surface_patch const &Patch);
	heightmap::modifier::natural_shape naturalShape{0.8, 15.0, 0.15, 0.3, 0.08};
	int patchSelected{-1}; // field chosen in the list
	heightmap::surface_patch patchEdit; // its copy the widgets edit, kept while one of them is held
	int patchEdited{-1}; // which field patchEdit is of
	std::string patchReoutline; // the field whose outline was put back to be drawn again: cutting out changes it
	void renderFieldsUi();
	void cutOutField();
	void renderWavesOptions();
	// the ground within Outline made wavy as waveSettings says; returns true if it changed
	bool applyWaves(std::vector<glm::dvec2> const &Outline);
	// a combo of what's done with the grass; true if changed
	bool grassChoice(char const *Label, int &Choice) const;
	// a field painted into the chunks, with its grass
	bool paintPatch(heightmap::surface_patch const &Patch);
	// the list of the fields set to All, the ones of Changed painted again with the ones over them they touch, the ground under the
	// ones of Cleared given back the first material of the palette
	void repaintPatches(std::vector<heightmap::surface_patch> All, std::vector<std::size_t> const &Changed, std::vector<heightmap::surface_patch> const &Cleared = {});
	void renderPatchesList();
	void naturaliseSlopes(bool Natural);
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
	TrackBedSettings trackBed;
	void renderTrackBedOptions();
	std::vector<std::size_t> trackBedModifiers() const;
	// the pieces cut put in as painted surfaces after the ones that stay; how many of the track bed and of the slopes
	std::pair<std::size_t, std::size_t> trackBedPatches(std::vector<track_bed::Piece> &pieces, std::vector<heightmap::surface_patch> &patches, std::vector<std::size_t> &made) const;
	float brushRadius{12.0f};
	float brushStrength{4.0f}; // metres per second while held; for the paint, how fast it covers
	// each tool has its brush of its own: the radius and the strength above are those of the tool they were last synced for
	ToolKind brushOf{ToolKind::none};
	// takes the brush of the tool chosen now, keeping the one of the tool left; Store: the settings are written to the disk
	void brushSync(bool const Store = false);
	// the level brush
	float levelTarget{0.0f}; // height the ground is led to
	int levelMode{0}; // 0: up and down, 1: only raises, 2: only lowers
	bool targetFromStroke{false}; // the target is the height where a stroke starts
	bool stroke{false}; // a stroke of the brush is under way
	bool picking{false}; // the next click picks the target height
	int paletteEntry{0};               // entry of the palette painted
	bool grassPath{false};             // the 3D grass along a path clicked, not under the brush
	std::vector<glm::dvec3> grassPathPoints;
	scatter::band_settings grassBand{1.0, 1.0, 1.0}; // the band of the 3D grass along the path
	int grassKind{0};                  // entry of the grass palette grown
	heightmap::grass_def grassEdit;    // the chosen kind of grass while it's edited
	int grassEditOf{-1};              // the kind in grassEdit, -1: none
	bool grassEditActive{false};      // a field of the chosen kind is being dragged
	std::array<char, 128> newMaterial{"grass"}; // material added to the palette
	float materialSize{0.0f};   // metres its textures repeat at, 0: given by the material
	float layerSize{0.0f};      // repeat of the chosen palette entry, while it's dragged
	bool layerSizeDragged{false};
	float layerRotation{0.0f};  // angle of the chosen palette entry, while it's dragged
	bool layerRotationDragged{false};
	std::vector<glm::dvec3> waterPoints; // outline of a body of water being drawn
	float waterLevel{0.0f};
	bool waterLevelEdited{false}; // the level was given by hand, the points clicked don't change it
	std::array<char, 128> waterMaterial{""};
	int waterSelected{-1};
	std::array<char, 128> waterSelectedMaterial{""}; // material of the chosen water, while it's edited
	int waterMaterialOf{-1}; // the water whose material is in the field above
	float waterSelectedSize{0.0f}; // metres its texture repeats at, 0: given by the material
	std::set<heightmap::chunk_key> selection; // chunks chosen with the spacing tool
	float convertSpacing{1.0f}; // point spacing the selected chunks are converted to
	bool convertPaint{true}; // chunks converted to 0.5 m get paint samples every 0.5 m too
	std::vector<glm::dvec3> paintOutline; // of the area filled with a material
	float paintFeather{0.0f}; // metres the filled material blends in over across the outline, 0: sharp
	float paintRotation{0.0f}; // degrees the textures of the filled material are turned by
	float waterSelectedLevel{0.0f}; // level of the chosen water, while it's edited
	bool waterLevelDragged{false};
	std::string status;
	// draws over the view: the projection, the list and the ground asked about, in editormodeterraintools.cpp
	struct OverlayPen;
	static ImU32 brushColour(ToolKind const Tool);
	void drawBrush(OverlayPen const &Pen, glm::dvec3 const &Centre) const;
	void drawLevel(OverlayPen const &Pen, std::span<glm::dvec3 const> const circle, glm::dvec3 const &circleCentre) const;
	void drawChunks(OverlayPen const &Pen, glm::dvec3 const &cursor, bool const hovering) const;
	void drawChunkLabel(OverlayPen const &Pen, glm::dvec3 const &cursor, heightmap::chunk_key const &key) const;
	void drawWater(OverlayPen const &Pen) const;
	void drawPaintOutline(OverlayPen const &Pen) const;
	void drawGrassPath(OverlayPen const &Pen) const;
	void drawWaterOutline(OverlayPen const &Pen) const;
	// a click of a tool of the terrain on the ground at the place; Shift takes back
	void clickChunk(glm::dvec3 const &world, bool const Shift);
	void clickSpacing(glm::dvec3 const &world);
	void clickOutline(glm::dvec3 const &world, bool const Shift);
	void clickGrassPath(glm::dvec3 const &world, bool const Shift);
	void clickWater(glm::dvec3 const &world, bool const Shift);
	// the level, the material and the button of the chosen body of water. returns: true when it's to be removed
	bool renderChosenWater();
	void renderGrassKindEdit();
	// what the fields of a part of a panel did in this frame: a value given for good, a field being edited
	struct FieldState
	{
		bool changed{false};
		bool active{false};
	};
	// the stems and the dead blades of the kind (gfx.grass.natural)
	FieldState renderSwardEdit(heightmap::grass_def &kind) const;
	void renderGrassKinds();
	void renderMaterialFields();
	void renderMaterialRows();
	// the textures of the palette and of the water of the terrain; None: the entry for no texture of its own, nullptr: there's none
	TextureOffer textureOffer(char const *None);

	editor_services &services;
	editor_terrain_host &host;
	TerrainChunkList &chunkList;
	terrain_streamer &streamer{EditorTerrain};
};
