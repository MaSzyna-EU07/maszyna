/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <array>
#include <cstdint>
#include <filesystem>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>
#include <glm/glm.hpp>

#include "rendering/geometrybank.h"
#include "rendering/grasskind.h"
#include "utilities/functionref.h"

// heightmap terrain: the ground of a scenery as a grid of square chunks of heights, kept in the folder
// terrain/<name>/ of the simulator: a description of the terrain (terrain.yaml) and pack files (.tch, terrain chunks)
// holding 16 x 16 chunks each. the chunks are loaded around the camera as they're needed.
//
// a chunk has its own point spacing (0.5, 1, 2 or 5 m), heights of its grid points including the points of its edges
// (shared with the neighbouring chunk), and weights of the materials painted over it, up to 8 of them per chunk.
namespace heightmap
{

double constexpr chunk_size{250.0}; // metres, side of a chunk; whole cells of every allowed spacing, and of the scene
int constexpr pack_side{16}; // chunks along the side of a pack file
double constexpr height_step{0.005}; // metres, quantum of the stored heights
std::size_t constexpr max_chunk_layers{8}; // materials painted over a single chunk
std::uint16_t constexpr no_layer{0xffff};
int constexpr default_paint_samples{250}; // paint samples along the side of a chunk, less one: a sample per metre
std::size_t constexpr max_chunk_grass{4}; // kinds of grass growing on a single chunk

// point spacings a chunk can have, finest first
std::array<float, 4> constexpr spacings{0.5f, 1.f, 2.f, 5.f};
float constexpr default_spacing{2.f};
// cells along the side of a chunk with specified point spacing
int cells_for(float const Spacing);
// the allowed spacing closest to specified one
float valid_spacing(float const Spacing);
// samples along the side of a chunk less one, of the holes and the grass of a chunk with specified cells: a sample a metre,
// or one at every grid point of a finer grid
int detail_samples(int const Cells);

using chunk_key = std::pair<int, int>;
using pack_key = std::pair<int, int>;

// chunk covering specified point
chunk_key chunk_at(double const X, double const Z);
// corner of the chunk with the lowest coordinates
glm::dvec2 chunk_corner(chunk_key const &Key);
// pack holding specified chunk
pack_key pack_of(chunk_key const &Key);
// corner of the pack with the lowest coordinates; texture coordinates of the terrain start over at it
glm::dvec2 pack_corner(pack_key const &Key);
// name of the file of specified pack
std::string pack_file_name(pack_key const &Key);

// what the ground of a chunk came from when it wasn't the sheets of a year (chunk_data::origin)
inline std::string const origin_service{"service"}; // the model of the service, of no year
inline std::string const origin_folder{"folder"}; // the sheets the user had in a folder

struct chunk_data
{
	chunk_key key{0, 0};
	int cells{0}; // quads along a side; (cells + 1)^2 grid points
	std::vector<float> heights; // world y of the grid points, rows of growing z, from the lowest x
	std::vector<float> base; // the heights before the modifiers were applied; empty where no modifier reaches the chunk
	// touch-ups made by hand over what the modifiers give, added to it: heights = modifiers(base) + adjust.
	// empty when there are none, and always when base is empty
	std::vector<float> adjust;
	int paint{0}; // paint samples along a side, less one. 0: the chunk is covered with its first layer alone
	std::array<std::uint16_t, max_chunk_layers> layers; // indices of the materials in the terrain palette, no_layer for unused
	// where the ground came from: the year of the terrain model it was made of (editor_sheets::survey::name), origin_service or
	// origin_folder; empty: not known, as of the terrain made before it was kept. By_hand: its shape was changed since
	std::string origin;
	bool by_hand{false};
	std::vector<std::uint8_t> weights; // planar, (paint + 1)^2 per used layer, rows like the heights; weights of a sample add up to 255
	// holes cut in the ground, for the portals of tunnels and the like: (holes + 1)^2 samples, rows like the heights, 255 where
	// the ground is cut and 0 where it stays. the surface is cut where the value led between the samples is over the half.
	// 0: no holes
	int holes{0};
	std::vector<std::uint8_t> hole_mask;
	// grass grown on the chunk by the renderer: the density (0..255) of up to 4 kinds of the grass palette at (grass + 1)^2
	// samples, planar per used kind, rows like the heights. the densities of a sample add up to 255 at most. 0: no grass
	int grass{0};
	std::array<std::uint16_t, max_chunk_grass> grass_kinds; // indices of the kinds in the grass palette, no_layer for unused
	std::vector<std::uint8_t> grass_density;

	chunk_data()
	{
		layers.fill(no_layer);
		grass_kinds.fill(no_layer);
	}

	int side() const { return cells + 1; }
	double spacing() const { return chunk_size / cells; }
	glm::dvec2 corner() const { return chunk_corner(key); }
	bool valid() const { return cells > 0 && heights.size() == static_cast<std::size_t>(side()) * side(); }
	// number of layers in use, the used ones come first
	std::size_t layer_count() const;
	float height(int const Ix, int const Iz) const { return heights[static_cast<std::size_t>(Iz) * side() + Ix]; }
	// height of the surface at specified world point, the way the full grid is triangulated; points outside are clamped to the chunk
	double height_at(double const X, double const Z) const;
	// height of the ground under what the modifiers shape
	double ground_at(double const X, double const Z) const { return height_in(base.empty() ? heights : base, X, Z); }
	// as above, from provided heights of the grid points of the chunk
	double height_in(std::vector<float> const &Heights, double const X, double const Z) const;
	// a grid point of the triangle height_in() reads a height from, and its share in that height
	struct TrianglePoint
	{
		glm::dvec2 at{0.0}; // x, z
		double weight{0.0};
	};
	std::array<TrianglePoint, 3> TriangleAt(double X, double Z) const;
	bool contains(double const X, double const Z) const;
	// a flat chunk of specified spacing at specified height, covered with the first material of the palette
	static std::shared_ptr<chunk_data> make_flat(chunk_key const &Key, float const Spacing, float const Height);
	// the same chunk with the grid of another spacing, heights and paint taken over. a coarser grid takes the average
	// of the ground around each of its points (the finer one only its own heights). Paint: paint samples along a side
	// less one the chunk gets, 0 keeps the ones it has
	std::shared_ptr<chunk_data> resampled(float const Spacing, int const Paint = 0) const;
	// weight of specified layer slot at paint sample (Ix, Iz)
	std::uint8_t weight(std::size_t const Slot, int const Ix, int const Iz) const;
	// layer slot of specified palette index, or -1
	int slot_of(std::uint16_t const Layer) const;
	// layer slot of the material covering the most of the chunk
	std::size_t dominant_slot() const;
	// gives the chunk paint samples (with its first layer as the only one painted) if it has none yet
	void ensure_paint(int const Samples = default_paint_samples);
	// drops the layers left without weight anywhere, and the paint samples altogether when a single layer is left
	void compact_layers();

	// holes
	bool has_holes() const { return holes > 0 && hole_mask.size() == static_cast<std::size_t>(holes + 1) * (holes + 1); }
	// 0..1, how much the point is cut, led between the samples; the surface is cut where it's over the half
	float hole_value(double const X, double const Z) const;
	bool hole_at(double const X, double const Z) const { return has_holes() && hole_value(X, Z) > 0.5f; }
	// true if the whole of the grid cells from (Ix0, Iz0) to (Ix1, Iz1) (exclusive) is cut out
	bool cut_cells(int const Ix0, int const Iz0, int const Ix1, int const Iz1) const;
	// gives the chunk a hole mask with nothing cut, if it has none
	void ensure_holes();
	// drops the hole mask if nothing is cut
	void compact_holes();

	// grass
	// number of kinds of grass in use, the used ones come first
	std::size_t grass_count() const;
	// grass slot of specified kind of the palette, or -1
	int grass_slot_of(std::uint16_t const Kind) const;
	// gives the chunk grass samples (with no kind) if it has none yet
	void ensure_grass();
	// drops the kinds left without density anywhere, and the samples altogether when no grass is left
	void compact_grass();
};

using chunk_ptr = std::shared_ptr<chunk_data const>;

// body of water: a level surface within an outline
struct water_body
{
	std::string name;
	double level{0.0};
	std::string material; // empty: the default water material
	float size{0.f}; // metres the texture repeats at; 0: the size given by the material, or 8 m
	std::vector<glm::dvec2> outline; // x, z
	// of a stream, whose surface goes down: the outline is one bank and then the other the way back, and these are the levels of the
	// pairs of its points across the stream, the first and the last, the second and the last but one...; empty: level all over
	std::vector<double> levels;

	// height of the surface at the point of the outline
	double level_at(std::size_t const Index) const { return levels.empty() ? level : levels[std::min(Index, outline.size() - 1 - Index)]; }
	// height of the surface at the place in the water
	double level_near(glm::dvec2 const &Place) const;
	// the surface moved to another level, that of a stream all along by as much
	void move_to(double Level);
};
// triangles (indices of the points of the outline, three to a triangle, as triangulate() turns them) covering the water
std::vector<std::uint32_t> water_triangles(water_body const &Water);

// piece of the ground cut out of the terrain and drawn on its own with a material of its own (a yard, a platform of beaten earth, a
// field of other crops): the terrain is cut away within the outline, the heights it had there are kept on a grid of the piece, so it
// lies where the ground was and stays as it was cut whatever happens to the terrain later
struct surface_patch
{
	std::string name;
	std::string material; // empty: the first material of the palette
	float size{0.f}; // metres the texture repeats at; 0: the size given by the material, or 8 m
	float rotation{0.f}; // degrees the texture is turned by, counterclockwise seen from above
	float lift{0.f}; // metres the surface lies over the heights kept
	std::vector<glm::dvec2> outline; // x, z
	glm::dvec2 origin{0.0}; // x, z of the first point of the grid
	double spacing{1.0};
	int columns{0}; // points along x
	int rows{0}; // points along z
	std::vector<float> heights; // rows of growing z
	// the surface follows the terrain under it (its heights, holes or not) instead of heights of its own, on a grid of the spacing
	// laid from 0; the grid and heights above are unused
	bool follow{false};
	// painted into the terrain instead (follow is true too): no hole and no mesh of its own, the material laid into the paint of
	// the chunks, blending over Feather metres across the outline, the edge shifted by up to Noise metres in waves of Noise_scale
	bool paint{false};
	float feather{1.f};
	float noise{0.f};
	float noise_scale{4.f};
	// the points it was drawn with and the options of its outline (curves, handles, along a track), for it to be outlined again as
	// it was drawn; empty: the outline itself
	std::string shape;
	// the 3D grass under a painted surface: -2 left as it grows, -1 taken away, 0 or more: that kind of the grass palette grown there
	int grass{-2};
	// a cultivated field: the tramlines and the headland painted over it and the stalks sown, as the Fields of the editor laid
	// it out, "tram=24 angle=12.5 head=18 drift=0.8 soil=uprawy/zbronowane dens=550"; empty: not a field
	std::string field;

	// height kept at specified point, interpolated between the points of the grid; false out of the grid
	bool height(double X, double Z, double &Height) const;
	// x, z of the corners of the box around the outline
	void bounds(glm::dvec2 &Low, glm::dvec2 &High) const;
};

// modifier of the terrain: a corridor along a line (axis of a track or a road) with a formation of specified
// height and width, and slopes from its edges to the ground
struct corridor_point
{
	glm::dvec2 position{0.0}; // x, z
	double formation{0.0}; // height of the formation
	double half_width{3.5}; // from the axis to the edge of the formation
};

struct modifier
{
	std::string name;
	double slope{1.5}; // horizontal run of the slopes per metre of height
	double reach{60.0}; // from the edge of the formation, where the slopes end even if they don't get to the ground
	double rounding{1.5}; // over which the slopes bend into the formation and into the ground
	// the formation and its slopes end square across the first or the last point, as against the abutment of a bridge or the
	// portal of a tunnel; otherwise they go round it
	bool open_start{false};
	bool open_end{false};
	// the slopes not drawn with a ruler: the formation and the edges of the track bed stay as designed, the slopes and their foot
	// wander and roll as the earth does. All 0: the slopes as designed
	struct natural_shape
	{
		double wander{0.0}; // metres the foot of the slopes wanders in and out by
		double scale{15.0}; // about how long the waves of it are along the line, metres
		double gentler{0.0}; // up to how much gentler the slopes get than designed, 0.2: up to 1:1.8 of 1:1.5 (never steeper)
		double soften{0.0}; // the foot rounded off more, metres of the bend a metre of the height of the slope
		double roughness{0.0}; // metres the face of the slope is bumpy by
		bool any() const { return wander > 0.0 || gentler > 0.0 || soften > 0.0 || roughness > 0.0; }
	};
	natural_shape natural;
	std::vector<corridor_point> points;

	// rectangle (x, z) the modifier can change the ground in
	std::pair<glm::dvec2, glm::dvec2> bounds() const;
};

// modifier prepared for many questions
class modifier_shape
{
  public:
	explicit modifier_shape(modifier const &Modifier);
	// leads Height at specified point the way the modifier does; returns: true if the height changed
	bool apply(double const X, double const Z, float &Height) const;
	// what the modifier makes of Ground at the point, and how far the point lies off the formation: 0 or less on it; none out of
	// its reach
	struct effect
	{
		double height{0.0};
		double outside{0.0};
		double distance{0.0}; // from the axis
	};
	std::optional<effect> evaluate(double const X, double const Z, double const Ground) const;
	bool reaches(glm::dvec2 const &Min, glm::dvec2 const &Max) const;

  private:
	modifier const &m_modifier;
	double m_widest{0.0};
	glm::dvec2 m_min{0.0};
	glm::dvec2 m_max{0.0};
	double m_cell{16.0};
	std::vector<std::pair<std::uint64_t, std::uint32_t>> m_grid; // (cell key, segment), sorted
};

// material of the palette, and the size (metres) its textures repeat at; 0: the size given by the material, or 8 m.
// the same material can be in the palette more than once, e.g. turned by another angle
struct layer_def
{
	std::string material;
	float size{0.f};
	float rotation{0.f}; // degrees the textures are turned by, counterclockwise seen from above
};

// the shape of the plants of a kind of grass. new kinds are added at the end: the number is written in terrain.yaml (by name)
enum class grass_archetype
{
	blade, // a blade of grass, narrowing to its tip
	cereal, // a stalk with an ear on top (wheat)
	awned, // an ear with awns, hanging as much as the droop says (barley, rye)
	panicle, // a stalk with loose spikelets hanging around its top (oats)
	rape, // a stalk with a cap of flowers or of pods on top
	stubble, // a stalk cut flat, the cut end lighter
	straw, // a stalk lying on the ground
	count
};
// the name of an archetype in terrain.yaml, and back (blade for a name not known)
std::string_view grass_archetype_name(grass_archetype Archetype);
grass_archetype grass_archetype_of(std::string_view Name);

// kind of grass of the grass palette: blades the renderer makes up where the grass is painted
struct grass_def
{
	std::string name;
	glm::vec3 base{0.22f, 0.33f, 0.09f}; // colour at the root of the blades, sRGB 0..1
	glm::vec3 tip{0.58f, 0.68f, 0.27f}; // colour at the tips
	float height{0.25f}; // metres, of an average blade
	float variation{0.45f}; // share of the height the blades differ by, either way
	float width{0.02f}; // metres, of a blade at its root
	float density{90.f}; // blades per square metre where the kind is painted fully
	float bend{0.3f}; // how far the tips lean over, share of the height
	glm::vec3 dry{0.74f, 0.66f, 0.40f}; // colour of the tips dried out, in autumn and winter, sRGB 0..1
	float seasonal{1.f}; // how much the kind follows the seasons: 0 the same all year, 1 fully
	// the plant; a blade (the default) with none of the following is the grass as it always was
	grass_archetype archetype{grass_archetype::blade};
	glm::vec3 head{0.f}; // colour of the ear, the panicle, the flowers or the cut end, sRGB 0..1
	float head_length{0.f}; // metres, of the ear (the panicle, the cap of flowers)
	float head_width{0.f}; // metres, of the ear (a flower, a spikelet)
	float head_droop{-1.f}; // how the ear bows: 0 upright .. 1 hanging down; below 0: not given, worked out for a grass and upright for a crop
	float awns{0.f}; // metres, of the awns over the ear
	float translucency{0.f}; // 0..1, how much the light of the sun comes through the leaves seen against it
	float sheen{0.f}; // 0..1, the sheen of the wax and the awns at grazing angles
	float reach{0.f}; // metres the kind is drawn up to (times gfx.grass.crops); 0: as far as the grass is
	// a blade with gfx.grass.natural: the flowering stems over the sward, with the head above. below 0: worked out of the rest
	float stems{-1.f}; // per square metre where the kind is painted fully
	float stemHeight{-1.f}; // metres, of an average stem
	float dead{-1.f}; // share of the blades which are dead
};

// a few kinds to start the palette with
std::vector<grass_def> const &grass_presets();
// a kind of the grass palette as the renderer takes it
gfx::grass_kind GrassKind(grass_def const &kind);

// description of the terrain, terrain.yaml
struct manifest
{
	int version{1};
	std::vector<layer_def> layers{{"grass", 0.f}}; // the palette of materials, the first covers new chunks
	std::string water_material{"water"}; // of the bodies of water which don't name their own
	bool compress{true}; // pack files store their data compressed with zstd
	float spacing{default_spacing}; // point spacing of new chunks
	std::vector<water_body> water;
	std::vector<surface_patch> patches;
	// file next to the manifest the patches are kept in, a line each (many of them, as cut along tracks, load faster so); empty:
	// in the manifest, unless there are more than patches_inline
	std::string patches_file;
	std::vector<modifier> modifiers;
	std::vector<grass_def> grass; // the grass palette
};

// past this many the patches are saved to their own file (manifest::patches_file)
std::size_t constexpr patches_inline{200};
// smooth noise of -1..1 in waves of about Scale metres, the same at the same place every time; Channel gives another one
double natural_noise(double X, double Z, double Scale, int Channel);
// a place the ground of a probe is made of
struct SlopeCorner
{
	double outside{0.0}; // metres out of the edge of the formation
	glm::dvec2 at{0.0}; // x, z
	double weight{1.0}; // its share in the ground of the probe
};
// a probe of SlopeKeptAlong(): the height of the ground there and, where they are known, the places it is made of: the grid points
// of the triangle it was read from (chunk_data::TriangleAt), or the probe itself where its ground is exact
struct SlopeProbe
{
	double ground{0.0};
	std::vector<SlopeCorner> corners;
};
// how far out of the edge of the formation the ground keeps to the slopes of the modifier along a ray: the farthest of Step,
// 2 Step, ... (Steps of them) at which the ground lies within Tolerance of the slope as modifier_shape::evaluate() shapes it, the
// bend into the formation and the soft foot included; 0 if not at the first. Fill: an embankment, the slope going down from
// Formation. Probe gives the ground at an offset out of the edge, nothing where there is none. The slope is taken at the corners of
// the probe and interpolated as its ground is, where the probe gives them; where it doesn't, the slope at the offset itself, the
// natural shape anywhere between the gentlest and the steepest it lets be
double SlopeKeptAlong(modifier const &Modifier, double Formation, bool Fill, double Tolerance, int Steps, double Step,
                      function_ref<std::optional<SlopeProbe>(double)> Probe);
// false when the file can't be read or a line of it isn't a whole patch, Error then tells which: Patches has all which can be drawn
bool load_patches(std::string const &Path, std::vector<surface_patch> &Patches, std::string *Error = nullptr);
bool save_patches(std::string const &Path, std::vector<surface_patch> const &Patches);
// the name for a file of the patches no file in the folder has: patches.txt, or patches_2.txt and so on
std::string UnusedPatchesFile(std::filesystem::path const &Folder);
// false also when only the file of the patches or some of the entries can't be read, Error then tells the first of them: Manifest has
// all the rest, but mustn't be written over the file
bool load_manifest(std::filesystem::path const &Path, manifest &Manifest, std::string *Error = nullptr);
bool save_manifest(std::filesystem::path const &Path, manifest const &Manifest, std::string *Error = nullptr);

// pack file (.tch), little endian:
//
//   header, 64 bytes: 'TCH1', uint32 version, int32 pack x, int32 pack z, uint32 chunks along a side, float chunk size,
//                     uint64 offset of the chunk index, reserved
//   chunk index: per chunk (rows of growing z): uint64 offset of its slice table (0: no chunk), uint32 slice count, uint32 reserved
//   slice tables: per slice: uint32 tag, uint32 codec (0: stored, 1: zstd), uint64 offset, uint32 stored size, uint32 size,
//                 uint32 crc-32 of the data, uint32 reserved
//   slice data
//
// slices of a chunk:
//   'CHNK' uint16 cells, uint16 paint samples less one, uint16 layers[8]
//   'HGHT' heights: uint8 encoding (0: int32 base and uint16 steps of height_step above it, delta coded in row order;
//          1: float32), then the values
//   'HBAS' heights before the modifiers, as 'HGHT'
//   'HADJ' touch-ups over the modifiers, as 'HGHT' (only with 'HBAS'; older versions skip it and keep the heights)
//   'ORGN' where the ground came from: uint8 changed by hand, then the name (only where known; older versions skip it)
//   'SPLT' paint weights: uint8 per sample per used layer, planar
//   'HOLE' holes: uint16 samples less one, then uint8 per sample (255: cut)
//   'GRAS' grass: uint16 samples less one, uint16 kinds[4], then uint8 density per sample per used kind, planar
// the heights as the 'HGHT' slice holds them, appended to Out: the encoding, then the values
void encode_heights(std::vector<float> const &Heights, std::vector<std::uint8_t> &Out);
// Count heights of the data of an 'HGHT' slice. returns: false when the data isn't that of Count heights
bool decode_heights(std::vector<std::uint8_t> const &Data, std::size_t const Count, std::vector<float> &Out);

class pack_file
{
  public:
	// reads the header and the index of specified file. returns: true on success
	bool open(std::string const &Path, std::string *Error = nullptr);
	bool has(chunk_key const &Key) const;
	// chunks the file holds
	std::vector<chunk_key> chunks() const;
	// the same, each with the cells along a side of the chunk, read from its header alone; 0 where the header can't be read
	std::vector<std::pair<chunk_key, int>> chunk_cells() const;
	// reads specified chunk. returns: the chunk, or null on failure
	std::shared_ptr<chunk_data> read(chunk_key const &Key, std::string *Error = nullptr) const;
	pack_key key() const { return m_key; }

  private:
	struct slice
	{
		std::uint32_t tag{0};
		std::uint32_t codec{0};
		std::uint64_t offset{0};
		std::uint32_t stored{0};
		std::uint32_t size{0};
		std::uint32_t crc{0};
	};
	std::string m_path;
	pack_key m_key{0, 0};
	std::array<std::vector<slice>, pack_side * pack_side> m_slices;
};

// writes specified chunks (all of the same pack) to the pack file. returns: true on success
bool write_pack(std::filesystem::path const &Path, pack_key const &Key, std::vector<chunk_ptr> const &Chunks, bool const Compress, std::string *Error = nullptr);

// triangles (indices of the points, three to a triangle) covering a simple polygon in the XZ plane
std::vector<std::uint32_t> triangulate(std::vector<glm::dvec2> const &Outline);

// samples the height of the ground outside of a chunk; returns false where it doesn't know
using height_source = std::function<bool(double const X, double const Z, double &Height)>;

// geometry of a chunk at specified level of detail: grid points taken every Stride points of the grid, with a skirt
// along the edges hiding the gaps to the neighbours drawn with another grid. positions relative to Origin
struct mesh
{
	gfx::vertex_array vertices;
	gfx::index_array indices;
	float radius{0.f}; // from the centre of the vertices
	glm::dvec3 centre{0.0};
	glm::dvec3 low{0.0};
	glm::dvec3 high{0.0}; // world bounds of the grid, the skirts included
	// the chunk has holes: the cells cut out are left out of the indices (their triangles made empty, so the count of the
	// indices is the same as without the holes), the indices are its own
	bool cut{false};
};
// strides the grid of a chunk with specified cells can be drawn with
int max_stride(int const Cells);
void build_mesh(chunk_data const &Chunk, int const Stride, glm::dvec3 const &Origin, height_source const &Outside, mesh &Out);
// indices of the mesh of a chunk with specified cells and stride; the same for every chunk of these
void build_indices(int const Cells, int const Stride, gfx::index_array &Out);
// leaves the cells of the chunk cut out entirely, and the skirts along them, out of the indices made by build_indices()
void cut_indices(chunk_data const &Chunk, int const Stride, gfx::index_array &Indices);
// vertices the mesh of a chunk with specified cells and stride has
std::size_t mesh_vertex_count(int const Cells, int const Stride);

} // namespace heightmap
