/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the Fields of the Terrain field of work: surfaces cut out of the terrain within an outline, each with a material of its own and
// kept in a list to be changed later, painted into the chunks or drawn as a mesh of their own over a hole; the ground under them
// made wavy (furrows, strips of fields, hills); the slopes of the formation modifiers made natural

#include "stdafx.h"
#include "application/editormodeterraintools.h"
#include "application/editormodeshared.h"
#include "application/uistyle.h"
#include "editor/editorFormat.hpp"
#include "editor/editorParcel.hpp"
#include "environment/georeference.h"
#include "rendering/renderer.h"
#include "utilities/globalsession.h"
#include "utilities/Logs.h"
#include "utilities/translation.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <format>
#include <limits>
#include <optional>
#include <sstream>
#include <string_view>
#include <unordered_map>

namespace
{
// the order the painted surfaces go on in: the slopes, then the track bed over them, then the ones drawn by hand over both
int paint_priority(heightmap::surface_patch const &Patch)
{
	if (Patch.name.find(" km ") != std::string::npos)
	{
		if (Patch.name.find(" torowisko ") != std::string::npos)
			return 1;
		if (Patch.name.find(" nasyp ") != std::string::npos || Patch.name.find(" przekop ") != std::string::npos)
			return 0;
	}
	return 2;
}

void reach_of(heightmap::surface_patch const &Patch, glm::dvec2 &Low, glm::dvec2 &High)
{
	Patch.bounds(Low, High);
	auto const margin{Patch.paint ? Patch.feather * 0.5 + Patch.noise + 1.0 : 1.0};
	Low -= glm::dvec2{margin};
	High += glm::dvec2{margin};
}

// every hole of a separate field has the same mark, so closing one field's hole closes it under another field over it as
// well: the separate fields left that overlap the closed outline are cut again (a cut leaves the holes there are as they are)
void recut_separate_over(terrain_streamer &Streamer, std::vector<heightmap::surface_patch> const &Patches, heightmap::surface_patch const &Closed)
{
	glm::dvec2 low;
	glm::dvec2 high;
	Closed.bounds(low, high);
	for (auto const &patch : Patches)
	{
		if (patch.paint || patch.outline.size() < 3)
			continue;
		glm::dvec2 otherlow;
		glm::dvec2 otherhigh;
		patch.bounds(otherlow, otherhigh);
		if (otherlow.x > high.x || otherhigh.x < low.x || otherlow.y > high.y || otherhigh.y < low.y)
			continue;
		Streamer.cut_field(patch.outline, true);
	}
}
} // namespace

namespace
{
// value noise of the waves, 0..1, smooth, the same for the same place: the waves of the ground don't change as it's cut again
double wave_hash(std::int64_t const X, std::int64_t const Z)
{
	auto h{static_cast<std::uint64_t>(X) * 0x9E3779B97F4A7C15ULL ^ static_cast<std::uint64_t>(Z) * 0xC2B2AE3D27D4EB4FULL};
	h ^= h >> 31;
	h *= 0xBF58476D1CE4E5B9ULL;
	h ^= h >> 29;
	return static_cast<double>(h & 0xffffff) / static_cast<double>(0xffffff);
}

double wave_noise(double const X, double const Z)
{
	auto const ix{static_cast<std::int64_t>(std::floor(X))};
	auto const iz{static_cast<std::int64_t>(std::floor(Z))};
	auto const fx{X - std::floor(X)};
	auto const fz{Z - std::floor(Z)};
	auto const sx{fx * fx * (3.0 - 2.0 * fx)};
	auto const sz{fz * fz * (3.0 - 2.0 * fz)};
	auto const a{wave_hash(ix, iz) + (wave_hash(ix + 1, iz) - wave_hash(ix, iz)) * sx};
	auto const b{wave_hash(ix, iz + 1) + (wave_hash(ix + 1, iz + 1) - wave_hash(ix, iz + 1)) * sx};
	return a + (b - a) * sz;
}

// a few octaves of it, 0..1
double wave_fractal(double const X, double const Z, int const Octaves)
{
	double sum{0.0};
	double weight{1.0};
	double total{0.0};
	double scale{1.0};
	for (int i = 0; i < Octaves; ++i)
	{
		sum += wave_noise(X * scale + i * 17.3, Z * scale - i * 9.1) * weight;
		total += weight;
		weight *= 0.5;
		scale *= 2.0;
	}
	return sum / total;
}
} // namespace


namespace
{
// what can be sown in a field cut out: its texture, its 3D grass, the shape of the ground under it
struct crop_preset
{
	char const *name;
	char const *about;
	char const *material; // of the textures of the simulator (uprawy/: made by tools/zielsko/uprawy.py from them)
	float size; // metres the texture repeats at
	// the 3D grass; a height of 0: none, the ground bare
	glm::vec3 base;
	glm::vec3 tip;
	float height;
	float variation;
	float width;
	float density;
	float bend;
	float seasonal;
	// the ground
	bool field; // the cultivated field of WaveSettings, or rolling hills
	float rows; // metres, of the rows from the furrow to the ridge
	float row_length; // metres, from a row to the next
	float roughness;
	float tramlines;
	float lands;
	float headland;
	// the plant of the 3D grass (heightmap::grass_def); a blade with nothing else: the grass as it always was
	heightmap::grass_archetype archetype{heightmap::grass_archetype::blade};
	glm::vec3 head{0.f};
	float head_length{0.f};
	float head_width{0.f};
	float head_droop{0.f};
	float awns{0.f};
	float translucency{0.f};
	float sheen{0.f};
	float reach{0.f};
	float sown{0.f}; // stalks per square metre sown by default, of the density at most; 0: the density
};


// a crop of the presets: its plant (the ear and the light of its canopy), its reach and the stalks sown, given after the field
crop_preset sown_crop(crop_preset Preset, heightmap::grass_archetype const Archetype, glm::vec3 const &Head, glm::vec4 const &Ear, glm::vec4 const &Canopy)
{
	Preset.archetype = Archetype;
	Preset.head = Head;
	Preset.head_length = Ear.x;
	Preset.head_width = Ear.y;
	Preset.head_droop = Ear.z;
	Preset.awns = Ear.w;
	Preset.translucency = Canopy.x;
	Preset.sheen = Canopy.y;
	Preset.reach = Canopy.z;
	Preset.sown = Canopy.w;
	return Preset;
}

std::array<crop_preset, 15> const &crop_presets()
{
	using enum heightmap::grass_archetype;
	// the colours: docs/koncepcje/pola-uprawy.md, 7; the stalks of the cereals as thin as they are, the ear on top, sown as dense
	// as a field is (the density is the most the field can be given, the stalks sown its default)
	static std::array<crop_preset, 15> const presets{{
	    {"Ploughed", "Turned over in autumn or before sowing: dark furrows of soil, clods, the lands with their dead furrows; no grass", "uprawy/zaorane", 6.f, {}, {}, 0.f, 0.f, 0.f, 0.f, 0.f, 0.f,
	     true, 0.16f, 1.5f, 0.5f, 0.f, 30.f, 12.f},
	    {"Harrowed and sown", "Smooth, crumbly soil just sown, the tramlines already driven", "uprawy/zbronowane", 6.f, {}, {}, 0.f, 0.f, 0.f, 0.f, 0.f, 0.f, true, 0.03f, 1.5f,
	     0.15f, 24.f, 30.f, 18.f},
	    sown_crop({"Winter crop, young", "Wheat, rye or barley sown in autumn: a low green carpet in rows over the soil, from October till April", "uprawy/ozimina", 6.f, {0.16f, 0.24f, 0.11f},
	          {0.36f, 0.48f, 0.24f}, 0.12f, 0.3f, 0.006f, 400.f, 0.25f, 0.3f, true, 0.03f, 1.5f, 0.1f, 24.f, 30.f, 18.f},
	         blade, {}, {}, {0.f, 0.f, 150.f, 300.f}),
	    sown_crop({"Cereal, green", "A cereal grown up but still green, May and June: dense knee-high stalks", "uprawy/zboze_zielone", 6.f, {0.16f, 0.25f, 0.11f}, {0.38f, 0.50f, 0.27f}, 0.6f, 0.12f,
	          0.004f, 800.f, 0.12f, 0.f, true, 0.03f, 1.5f, 0.1f, 24.f, 30.f, 18.f},
	         cereal, {0.42f, 0.54f, 0.30f}, {0.05f, 0.007f, 0.05f, 0.f}, {0.6f, 0.5f, 220.f, 550.f}),
	    sown_crop({"Cereal, heading", "Ears out, the green going yellow: the end of June", "uprawy/zboze_klos", 6.f, {0.22f, 0.32f, 0.13f}, {0.44f, 0.52f, 0.26f}, 0.85f, 0.10f, 0.004f, 800.f,
	          0.12f, 0.f, true, 0.03f, 1.5f, 0.1f, 24.f, 30.f, 18.f},
	         cereal, {0.60f, 0.62f, 0.38f}, {0.09f, 0.012f, 0.08f, 0.f}, {0.45f, 0.35f, 220.f, 550.f}),
	    sown_crop({"Wheat, ripe", "Golden, waist-high, ears upright: July and August till the harvest", "uprawy/pszenica_dojrzala", 6.f, {0.46f, 0.38f, 0.22f}, {0.74f, 0.62f, 0.40f}, 0.85f,
	          0.08f, 0.0035f, 800.f, 0.08f, 0.f, true, 0.03f, 1.5f, 0.1f, 24.f, 30.f, 18.f},
	         cereal, {0.80f, 0.63f, 0.36f}, {0.09f, 0.013f, 0.10f, 0.f}, {0.25f, 0.1f, 220.f, 600.f}),
	    sown_crop({"Barley, ripe", "Paler than wheat, lower, the ears bowed: ripe from the start of July", "uprawy/jeczmien_dojrzaly", 6.f, {0.52f, 0.46f, 0.30f}, {0.80f, 0.73f, 0.52f}, 0.7f,
	          0.10f, 0.0035f, 900.f, 0.3f, 0.f, true, 0.03f, 1.5f, 0.1f, 24.f, 30.f, 18.f},
	         awned, {0.88f, 0.80f, 0.58f}, {0.07f, 0.010f, 0.65f, 0.12f}, {0.3f, 0.45f, 220.f, 700.f}),
	    sown_crop({"Rye, ripe", "The tallest of them, greyish straw: a man's height, the poorer sandy soils", "uprawy/zyto_dojrzale", 6.f, {0.42f, 0.40f, 0.31f}, {0.66f, 0.63f, 0.50f}, 1.35f,
	          0.12f, 0.004f, 700.f, 0.2f, 0.f, true, 0.03f, 1.5f, 0.1f, 24.f, 30.f, 18.f},
	         awned, {0.62f, 0.60f, 0.50f}, {0.12f, 0.008f, 0.25f, 0.04f}, {0.25f, 0.25f, 220.f, 500.f}),
	    sown_crop({"Oats, ripe", "Light, loose panicles instead of ears, a greenish straw", "uprawy/owies_dojrzaly", 6.f, {0.48f, 0.50f, 0.36f}, {0.72f, 0.72f, 0.56f}, 0.95f, 0.12f, 0.0035f,
	          700.f, 0.25f, 0.f, true, 0.03f, 1.5f, 0.1f, 24.f, 30.f, 18.f},
	         panicle, {0.80f, 0.80f, 0.64f}, {0.2f, 0.007f, 0.85f, 0.f}, {0.3f, 0.1f, 220.f, 450.f}),
	    sown_crop({"Rape in flower", "Yellow over the whole field, high: the end of April and May", "uprawy/rzepak_kwitnacy", 6.f, {0.20f, 0.30f, 0.13f}, {0.30f, 0.42f, 0.18f}, 1.3f, 0.12f,
	          0.008f, 150.f, 0.15f, 0.f, true, 0.03f, 1.5f, 0.1f, 24.f, 30.f, 18.f},
	         rape, {0.95f, 0.85f, 0.14f}, {0.25f, 0.05f, 0.f, 0.f}, {0.5f, 0.f, 220.f, 80.f}),
	    sown_crop({"Rape, ripe", "Brown pods on dry stalks: July before the harvest", "uprawy/rzepak_dojrzaly", 6.f, {0.36f, 0.32f, 0.20f}, {0.52f, 0.45f, 0.28f}, 1.3f, 0.12f, 0.008f, 150.f,
	          0.15f, 0.f, true, 0.03f, 1.5f, 0.1f, 24.f, 30.f, 18.f},
	         rape, {0.48f, 0.42f, 0.27f}, {0.3f, 0.04f, 0.f, 0.f}, {0.1f, 0.f, 220.f, 80.f}),
	    sown_crop({"Stubble", "After the harvest: short straw in rows over the soil, the tramlines still there", "uprawy/sciernisko", 6.f, {0.62f, 0.57f, 0.43f}, {0.74f, 0.68f, 0.50f}, 0.15f,
	          0.25f, 0.004f, 700.f, 0.1f, 0.f, true, 0.02f, 1.5f, 0.15f, 24.f, 30.f, 18.f},
	         stubble, {0.84f, 0.78f, 0.60f}, {}, {0.1f, 0.f, 150.f, 450.f}),
	    {"High meadow", "Mown once or twice a year, the grass and the herbs up to the knees, the ground gently uneven", "uprawy/laka_wysoka", 5.f, {0.20f, 0.32f, 0.09f},
	     {0.55f, 0.62f, 0.28f}, 0.6f, 0.5f, 0.010f, 200.f, 0.45f, 1.f, false, 0.4f, 40.f, 0.3f, 0.f, 0.f, 0.f},
	    {"Low meadow, pasture", "Grazed or mown often: short dense grass, tussocks and trodden places", "uprawy/pastwisko", 5.f, {0.20f, 0.33f, 0.09f}, {0.45f, 0.60f, 0.22f}, 0.1f, 0.4f,
	     0.006f, 260.f, 0.3f, 1.f, false, 0.3f, 30.f, 0.45f, 0.f, 0.f, 0.f},
	    {"Fallow", "Left unsown: grass, weeds and dry stalks of last year, tussocks", "uprawy/ugor", 5.f, {0.30f, 0.33f, 0.15f}, {0.62f, 0.58f, 0.35f}, 0.45f, 0.6f, 0.010f, 150.f,
	     0.45f, 1.f, false, 0.3f, 25.f, 0.45f, 0.f, 0.f, 0.f},
	}};
	return presets;
}

// the kind of a crop among those of the palette. It's known by the name of the crop as the code has it; a kind made by an
// earlier build under the name translated is taken for it too
std::vector<heightmap::grass_def>::const_iterator crop_kind_of(std::vector<heightmap::grass_def> const &Kinds, crop_preset const &Preset)
{
	std::string const translated{STR(Preset.name)};
	return std::ranges::find_if(Kinds, [&Preset, &translated](heightmap::grass_def const &Kind) { return Kind.name == Preset.name || Kind.name == translated; });
}

// the kind of the grass palette of a crop
heightmap::grass_def crop_kind(crop_preset const &Preset)
{
	heightmap::grass_def kind;
	// the name is how the kind is found again, so it's the same whatever the language of the editor
	kind.name = Preset.name;
	kind.base = Preset.base;
	kind.tip = Preset.tip;
	kind.height = Preset.height;
	kind.variation = Preset.variation;
	kind.width = Preset.width;
	kind.density = Preset.density;
	kind.bend = Preset.bend;
	kind.dry = Preset.tip;
	kind.seasonal = Preset.seasonal;
	kind.archetype = Preset.archetype;
	kind.head = Preset.head;
	kind.head_length = Preset.head_length;
	kind.head_width = Preset.head_width;
	kind.head_droop = Preset.archetype == heightmap::grass_archetype::blade ? -1.f : Preset.head_droop;
	kind.awns = Preset.awns;
	kind.translucency = Preset.translucency;
	kind.sheen = Preset.sheen;
	kind.reach = Preset.reach;
	return kind;
}

// the angle of the longest side of Outline, degrees as WaveSettings::angle, kept within -90..90: the rows run either way along it
float longestSide(std::vector<glm::dvec2> const &Outline)
{
	double longest{0.0};
	double angle{0.0};
	for (std::size_t i = 0, j = Outline.size() - 1; i < Outline.size(); j = i++)
	{
		auto const run{Outline[i] - Outline[j]};
		if (auto const length{glm::length(run)}; length > longest)
		{
			longest = length;
			angle = glm::degrees(std::atan2(run.y, run.x));
		}
	}
	return static_cast<float>(std::remainder(angle, 180.0));
}

double smooth01(double T)
{
	T = std::clamp(T, 0.0, 1.0);
	return T * T * (3.0 - 2.0 * T);
}

// the layout of a cultivated field, the same for its relief and for its paint: the rows driven along the angle, never quite
// straight, the headland along the edge with its ragged inner side, the tramlines of the sprayer
struct field_layout
{
	glm::dvec2 centre{0.0};
	glm::dvec2 along{1.0, 0.0};
	glm::dvec2 across{0.0, 1.0};
	double drift{0.8};
	double headland{18.0};
	double tramlines{24.0};

	field_layout(std::vector<glm::dvec2> const &Outline, double const Angle, double const Drift, double const Headland, double const Tramlines)
	    : drift{std::max(0.0, Drift)}, headland{std::max(0.0, Headland)}, tramlines{std::max(0.0, Tramlines)}
	{
		glm::dvec2 low{std::numeric_limits<double>::max()};
		glm::dvec2 high{-std::numeric_limits<double>::max()};
		for (auto const &point : Outline)
		{
			low = glm::min(low, point);
			high = glm::max(high, point);
		}
		centre = (low + high) * 0.5;
		auto const radians{glm::radians(Angle)};
		along = {std::cos(radians), std::sin(radians)};
		across = {-along.y, along.x};
	}
	// metres across the rows, the rows wandering sideways as they were driven: a slow bend over a hundred metres or so
	double across_rows(glm::dvec2 const &Point) const
	{
		auto const u{glm::dot(Point - centre, across)};
		auto const v{glm::dot(Point - centre, along)};
		return u + drift * (wave_fractal(v / 110.0 + 0.31, u / 600.0 + 7.7, 2) * 2.0 - 1.0) * 1.6;
	}
	// how far in from the edge the headland goes here: its inner side ragged, where the rows end
	double headland_at(glm::dvec2 const &Point) const
	{
		return headland > 0.0 ? headland + 1.5 * (wave_noise(Point.x / 7.0 + 3.3, Point.y / 7.0 - 1.1) * 2.0 - 1.0) : 0.0;
	}
	// 0 in the headland, 1 in the body of the field, over 3 m between them
	double body(glm::dvec2 const &Point, double const Edge) const
	{
		return headland > 0.0 ? smooth01((Edge - headland_at(Point)) / 3.0 + 0.5) : 1.0;
	}
	// 0..1, how much of a rut of the tramlines lies at Point, Edge metres in from the outline: the two ruts 1.8 m apart, each
	// Width metres from its middle to where it ends; in the headland the tramline goes round the field in its middle
	double rut(glm::dvec2 const &Point, double const Edge, double const Width) const
	{
		if (tramlines <= 0.0)
			return 0.0;
		auto const ring{headland > 0.0 ? Edge - headland * 0.5 : 1e9};
		auto const u{across_rows(Point)};
		auto const line{u - tramlines * (std::floor(u / tramlines) + 0.5)};
		auto const at = [Width](double const D) { return smooth01(1.0 - std::abs(std::abs(D) - 0.9) / std::max(0.05, Width)); };
		auto const inner{body(Point, Edge)};
		return std::max(at(ring) * (1.0 - inner), Edge > headland ? at(line) * inner : 0.0);
	}
};

// the field of a surface, as heightmap::surface_patch::field keeps it: "tram=24 angle=12.5 head=18 drift=0.8 soil=farm03"
struct field_spec
{
	double tramlines{0.0};
	double angle{0.0};
	double headland{0.0};
	double drift{0.0};
	std::string soil{"farm03"};
	double sown{0.0}; // stalks per square metre of the crop, "dens="; 0: as dense as its kind is
};

field_spec read_field(std::string const &Text)
{
	field_spec spec;
	std::istringstream words{Text};
	std::string word;
	while (words >> word)
	{
		auto const equals{word.find('=')};
		if (equals == std::string::npos)
			continue;
		auto const key{word.substr(0, equals)};
		auto const value{word.substr(equals + 1)};
		if (key == "soil")
			spec.soil = value;
		else if (key == "tram")
			spec.tramlines = std::atof(value.c_str());
		else if (key == "angle")
			spec.angle = std::atof(value.c_str());
		else if (key == "head")
			spec.headland = std::atof(value.c_str());
		else if (key == "drift")
			spec.drift = std::atof(value.c_str());
		else if (key == "dens")
			spec.sown = std::max(0.0, std::atof(value.c_str()));
	}
	return spec;
}
} // namespace


void TerrainTool::renderFieldsUi()
{
	auto &settings{fieldSettings};
	auto const &layers{streamer.manifest().layers};
	ImGui::TextWrapped("%s", STR_C("LMB adds a point of the outline, Shift+LMB takes the last one back. The field gets the material chosen in the palette and is "
	                               "kept in the list below, where its material can be changed later"));
	if (false == layers.empty())
	{
		auto const &chosen{layers[std::clamp(paletteEntry, 0, static_cast<int>(layers.size()) - 1)]};
		ImGui::Text(STR_C("Material: %s (chosen in the palette above)"), chosen.material.c_str());
	}
	ImGui::Text(STR_C("Outline: %zu points"), paintOutline.size());
	item_tooltip("LMB adds a point of the outline, Shift+LMB takes the last one back; from the third point on it's closed");
	renderParcelOptions();
	int kind{settings.separate ? 1 : 0};
	ImGui::RadioButton(STR_C("Painted into the terrain##fields"), &kind, 0);
	item_tooltip("The material goes into the paint of the chunks: no seam, the edge blends into the ground around; a chunk holds up to 8 materials");
	ImGui::SameLine();
	ImGui::RadioButton(STR_C("A surface of its own##fields"), &kind, 1);
	item_tooltip("The ground is cut away within the outline and the field drawn over the hole as a mesh of its own, following the heights of the terrain:\n"
	             "it doesn't take one of the 8 materials of a chunk, but its edge is sharp and the seam can show");
	settings.separate = kind == 1;
	renderCropOptions();
	ImGui::SeparatorText(STR_C("Edge"));
	if (false == settings.separate)
	{
		ImGui::SetNextItemWidth(120.0f);
		ImGui::DragFloat(STR_C("Transition (m)##fields"), &settings.feather, 0.05f, 0.0f, 20.0f, settings.feather > 0.0f ? "%.2f" : STR_C("sharp"));
		settings.feather = std::max(0.0f, settings.feather);
		item_tooltip("Metres across the edge the material passes into the one around over, half of them inside the field.\n"
		             "The paint of the terrain is kept every metre (every 0.5 m in the chunks converted to 0.5 m), narrower comes out in steps");
		ImGui::SetNextItemWidth(120.0f);
		ImGui::DragFloat(STR_C("Noise of the edge (m)##fields"), &settings.noise, 0.05f, 0.0f, 10.0f, settings.noise > 0.0f ? "%.2f" : STR_C("none"));
		settings.noise = std::max(0.0f, settings.noise);
		item_tooltip("How far the edge wanders in and out of the outline, so it isn't drawn with a ruler");
		ImGui::SetNextItemWidth(120.0f);
		ImGui::DragFloat(STR_C("Waves of the noise (m)##fields"), &settings.noise_scale, 0.1f, 0.5f, 50.0f, "%.1f");
		settings.noise_scale = std::max(0.5f, settings.noise_scale);
		item_tooltip("About how long the waves of the edge are: small - frayed, large - gently wavy");
		if (cropChosen <= 0)
			grassChoice(STR_C("3D grass under it##fields"), settings.grass);
	}
	ImGui::SetNextItemWidth(120.0f);
	ImGui::SliderFloat(STR_C("Texture turned by (deg)##fields"), &paintRotation, -180.0f, 180.0f, "%.0f");
	// the field takes the angle of the entry of the palette and this one on top of it (cutOutField), where the Fill tool takes this one alone
	if (cropChosen > 0)
		item_tooltip("With a crop: turned from along the rows by this much (0: the rows of the texture along the rows of the field)");
	else
		item_tooltip("Degrees the texture of the field is turned by, on top of the angle the chosen material has in the palette. Ctrl+click to type it");
	renderWavesOptions();
	ImGui::Spacing();
	ImGui::BeginDisabled(paintOutline.size() < 3 || layers.empty());
	if (main_button(STR_C("Cut out the field"), ImVec2(-FLT_MIN, tall_button_height())))
		cutOutField();
	ImGui::EndDisabled();
	if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
		ImGui::SetTooltip("%s", STR_C("Makes the field of the outline with the settings above and puts it on the list below; it takes an outline of 3 points at least. Ctrl+Z puts it back"));
	if (ImGui::Button(STR_C("Clear the outline##fields"), ImVec2(-FLT_MIN, 0.0f)))
	{
		paintOutline.clear();
		patchReoutline.clear(); // the next cut is a new field
	}
	item_tooltip("Drops all the points of the outline; a field put back with Outline it again stays as it was");
	renderPatchesList();
}

void TerrainTool::renderNaturalSlopesUi()
{
	auto &settings{fieldSettings};
	ImGui::SeparatorText(STR_C("Track bed and slopes"));
	renderTrackBedOptions();

	ImGui::SeparatorText(STR_C("Natural slopes"));
	auto &natural{naturalShape};
	ImGui::TextWrapped("%s", STR_C("The embankments and the cuttings of the formation modifiers not drawn with a ruler: the formation and the edges of the track bed "
	                               "stay as designed, the slopes and their foot wander, get gentler here and there and meet the ground softly"));
	auto drag = [](char const *Label, double &Value, float Speed, float Low, float High, char const *Format, char const *Tip) {
		float value{static_cast<float>(Value)};
		ImGui::SetNextItemWidth(120.0f);
		if (ImGui::DragFloat(Label, &value, Speed, Low, High, Format))
			Value = std::clamp(static_cast<double>(value), static_cast<double>(Low), static_cast<double>(High));
		if (ImGui::IsItemHovered())
			ImGui::SetTooltip("%s", Tip);
	};
	drag(STR_C("Foot wanders by (m)"), natural.wander, 0.05f, 0.0f, 5.0f, "%.2f", STR_C("How far the foot of the slope goes in and out of the line of the slope"));
	drag(STR_C("Waves along the line (m)"), natural.scale, 0.5f, 2.0f, 100.0f, "%.0f", STR_C("About how long the waves of the foot are along the line"));
	drag(STR_C("Gentler by up to"), natural.gentler, 0.01f, 0.0f, 0.6f, "%.2f", STR_C("0.2: the slope 1:1.5 gets as gentle as 1:1.8 here and there, never steeper than designed"));
	drag(STR_C("Soft foot (m/m)"), natural.soften, 0.01f, 0.0f, 2.0f, "%.2f", STR_C("Metres the foot is rounded off over, for a metre of the height of the slope: high embankments meet the ground softer"));
	drag(STR_C("Bumps on the face (m)"), natural.roughness, 0.01f, 0.0f, 0.5f, "%.2f", STR_C("Metres the face of the slope is uneven by, as earth settled for years"));
	int scope{settings.everywhere ? 1 : 0};
	ImGui::RadioButton(STR_C("Around the camera##natural"), &scope, 0);
	item_tooltip("Only the modifiers which come within the distance beside it of the camera");
	ImGui::SameLine();
	ImGui::RadioButton(STR_C("The whole scenery##natural"), &scope, 1);
	item_tooltip("All the formation modifiers of the scenery");
	settings.everywhere = scope == 1;
	if (false == settings.everywhere)
	{
		ImGui::SameLine();
		ImGui::SetNextItemWidth(90.0f);
		ImGui::DragFloat(STR_C("m##natural"), &settings.radius, 10.0f, 100.0f, 20000.0f, "%.0f");
		item_tooltip("Metres from the camera a modifier has to come within to be changed");
	}
	ImGui::BeginDisabled(streamer.modifiers().empty());
	if (main_button(STR_C("Make the slopes natural"), ImVec2(-FLT_MIN, tall_button_height())))
		naturaliseSlopes(true);
	item_tooltip("The terrain under the modifiers is shaped anew; Ctrl+Z takes it back");
	if (ImGui::Button(STR_C("Back to the slopes as designed"), ImVec2(-FLT_MIN, 0.0f)))
		naturaliseSlopes(false);
	item_tooltip("The slopes of the same modifiers drawn as designed again, the terrain shaped anew; Ctrl+Z takes it back");
	ImGui::EndDisabled();
}


void TerrainTool::cutOutField()
{
	auto const &layers{streamer.manifest().layers};
	if (paintOutline.size() < 3 || layers.empty())
		return;
	auto const &settings{fieldSettings};
	// a copy: painting the field turned adds a layer to the list, which may move it
	auto const chosen{layers[std::clamp(paletteEntry, 0, static_cast<int>(layers.size()) - 1)]};
	heightmap::surface_patch patch;
	patch.material = chosen.material;
	patch.size = chosen.size;
	patch.rotation = static_cast<float>(std::remainder(static_cast<double>(chosen.rotation + paintRotation), 360.0));
	patch.follow = true;
	patch.paint = false == settings.separate;
	patch.feather = settings.feather;
	patch.noise = settings.noise;
	patch.noise_scale = settings.noise_scale;
	patch.grass = settings.grass;
	for (auto const &point : paintOutline)
		patch.outline.emplace_back(point.x, point.z);
	// the kind of grass a crop adds, the waves of the ground and the field are one step of the undo
	services.terrain_history_step();
	auto patches{streamer.patches()};
	// the outline of a field put back to be drawn again: that field gets it, the rest of it as it was
	auto const again{std::ranges::find_if(patches, [this](heightmap::surface_patch const &Other) { return Other.name == patchReoutline; })};
	patchReoutline.clear();
	if (again != patches.end())
	{
		auto const old{*again};
		auto const index{static_cast<std::size_t>(again - patches.begin())};
		auto outline{std::move(patch.outline)};
		patch = old;
		patch.outline = std::move(outline);
		// the field keeps its crop and its ruts, so the rows of the ground and the ruts pressed into it run as its painted ruts do:
		// the angle, the drift, the headland and the spacing of the tramlines of the field where it has them, else the way a new
		// field would get them; the waves set in the panel are left as they were
		auto const panel{waveSettings};
		if (false == old.field.empty())
		{
			auto const spec{read_field(old.field)};
			waveSettings.angle = static_cast<float>(spec.angle);
			waveSettings.drift = static_cast<float>(spec.drift);
			waveSettings.headland = static_cast<float>(spec.headland);
			waveSettings.tramlines = static_cast<float>(spec.tramlines);
		}
		else if (waveSettings.kind == WaveSettings::field && waveSettings.auto_direction)
			waveSettings.angle = longestSide(patch.outline);
		if (waveSettings.on && applyWaves(patch.outline))
			services.forget_ground();
		waveSettings = panel;
		auto const &name{patch.name};
		patches[index] = patch;
		if (false == patch.paint)
		{
			streamer.cut_field(old.outline, false);
			recut_separate_over(streamer, patches, old); // the others; this one already has its new outline in the list
			streamer.cut_field(patch.outline, true);
			streamer.patches(std::move(patches));
			services.forget_ground();
		}
		else
			repaintPatches(std::move(patches), {index}, {old});
		services.terrain_history_step();
		patchSelected = static_cast<int>(index);
		paintOutline.clear();
		status = format(STR_C("%s outlined again, Ctrl+Z puts it back"), name.c_str());
		return;
	}
	sowCrop(patch);
	// a name not taken yet
	for (int number = static_cast<int>(patches.size()) + 1;; ++number)
	{
		patch.name = format(STR_C("field %d"), number);
		if (std::ranges::none_of(patches, [&](heightmap::surface_patch const &Other) { return Other.name == patch.name; }))
			break;
	}
	auto const name{patch.name};
	auto const separate{false == patch.paint};
	if (waveSettings.on && applyWaves(patch.outline))
		services.forget_ground();
	auto const outline{patch.outline};
	patches.push_back(std::move(patch));
	auto const index{patches.size() - 1};
	if (separate)
	{
		// the ground cut away under it, the field drawn over the hole with the heights the terrain has there
		streamer.cut_field(outline, true);
		streamer.patches(std::move(patches));
		services.forget_ground();
	}
	else
		repaintPatches(std::move(patches), {index});
	services.terrain_history_step();
	patchSelected = static_cast<int>(index);
	paintOutline.clear();
	status = format(STR_C("Cut out as %s with %s, Ctrl+Z puts it back"), name.c_str(), chosen.material.c_str());
}


namespace
{
// the kind of the waves chosen in the list, with the sizes it usually has; Waves: TerrainTool::WaveSettings
template <typename Waves> void chooseWaveKind(Waves &waves, int const i)
{
	waves.kind = i;
	// the sizes a kind usually has
	static std::array const heights{0.6f, 0.25f, 0.2f, 1.0f, -0.8f, 0.3f, 0.6f, 0.0f};
	static std::array const lengths{40.0f, 1.5f, 3.0f, 60.0f, 0.0f, 6.0f, 25.0f, 1.5f};
	waves.height = heights[i];
	if (lengths[i] > 0.0f)
		waves.length = lengths[i];
}

template <typename Waves> void renderWaveKinds(Waves &waves)
{
	std::array<char const *, 8> const kinds{STR_C("Rolling hills"), STR_C("Furrows of a field"), STR_C("Bumps and molehills"), STR_C("Long waves"), STR_C("A hollow or a mound"),
	                          STR_C("A grid of hummocks"), STR_C("Strips of fields"), STR_C("A cultivated field")};
	std::array<char const *, 8> const tips{STR_C("Gentle hills of all sizes, as a meadow or a pasture has them"), STR_C("Ridges and furrows side by side, along the angle below, as a ploughed field or the beds of a garden"),
	                         STR_C("Small mounds scattered about, as molehills or tussocks"), STR_C("Long even waves across the angle below, as a field rolling over a hill or dunes"),
	                         STR_C("The middle lowered (a negative height raises it): a hollow by a pond, a dip in a field, or a mound"),
	                         STR_C("Waves along the angle and across it at once: hummocks in rows, as a drained meadow or an orchard on ridges"),
	                         STR_C("Long strips along the angle, each a little higher or lower than the next, with banks between them: the fields of a village cut up between farms"),
	                         STR_C("A field as it's worked: the rows never quite straight, the lands with a crown and dead furrows, the headland along the edge "
	                               "with the rows going round, the ruts of the tramlines; the direction along the longest side")};
	ImGui::SetNextItemWidth(180.0f);
	if (ImGui::BeginCombo(STR_C("Kind##waves"), kinds[std::clamp(waves.kind, 0, static_cast<int>(Waves::count) - 1)]))
	{
		for (int i = 0; i < Waves::count; ++i)
		{
			if (ImGui::Selectable(kinds[i], i == waves.kind))
				chooseWaveKind(waves, i);
			if (ImGui::IsItemHovered())
				ImGui::SetTooltip("%s", tips[i]);
		}
		ImGui::EndCombo();
	}
	item_tooltip("The kind of the waves; choosing one sets the height and the length it usually has");
}

// the profile of the waves, for the kinds which have one
template <typename Waves> void renderWaveProfile(Waves &waves)
{
	std::array<char const *, 5> const shapes{STR_C("Rounded"), STR_C("Sharp ridges"), STR_C("Sharp valleys"), STR_C("Terraces"), STR_C("Flat tops")};
	std::array<char const *, 5> const shape_tips{STR_C("Every wave a gentle curve, as before"), STR_C("Tops pointed, sides straight: ploughed ridges, a dune crest, a bank between fields"),
	                               STR_C("Bottoms pointed: drainage ditches, gullies cut by water, the furrow left by a plough"),
	                               STR_C("The slopes broken into flat steps: terraced fields on a hillside, a quarry, the shelves of a vineyard"),
	                               STR_C("Tops and bottoms cut flat with steep sides between: beds of a garden, fields on raised strips, plateaus")};
	ImGui::SetNextItemWidth(180.0f);
	if (ImGui::BeginCombo(STR_C("Profile##waves"), shapes[std::clamp(waves.shape, 0, static_cast<int>(Waves::profiles) - 1)]))
	{
		for (int i = 0; i < Waves::profiles; ++i)
		{
			if (ImGui::Selectable(shapes[i], i == waves.shape))
				waves.shape = i;
			if (ImGui::IsItemHovered())
				ImGui::SetTooltip("%s", shape_tips[i]);
		}
		ImGui::EndCombo();
	}
	item_tooltip("The cross-section of a wave; the rounded one makes the fields look soft, the others give them edges");
	if (waves.shape != Waves::smooth)
	{
		ImGui::SetNextItemWidth(120.0f);
		ImGui::SliderFloat(STR_C("Sharpness##waves"), &waves.sharpness, 0.0f, 1.0f, "%.2f");
		item_tooltip("0: the profile barely changed from the rounded one; 1: its edges and corners as sharp as they get");
	}
	if (waves.shape == Waves::terraces)
	{
		ImGui::SetNextItemWidth(120.0f);
		ImGui::SliderInt(STR_C("Steps##waves"), &waves.steps, 2, 12);
		item_tooltip("How many flat steps a slope is broken into, from the bottom of a wave to its top");
	}
}
} // namespace

void TerrainTool::renderWavesOptions()
{
	auto &waves{waveSettings};
	ImGui::SeparatorText(STR_C("Waves of the ground"));
	ImGui::Checkbox(STR_C("Make the ground under the surface wavy"), &waves.on);
	item_tooltip("The heights of the terrain within the outline get the waves chosen below, fading in from the edge: a field ploughed into furrows, a meadow of gentle hills, a hollow. Ctrl+Z takes them back with the surface");
	if (false == waves.on)
		return;
	renderWaveKinds(waves);
	ImGui::SetNextItemWidth(120.0f);
	ImGui::DragFloat(STR_C("Height (m)##waves"), &waves.height, 0.01f, -5.0f, 5.0f, "%.2f");
	item_tooltip("From the bottom of a wave to its top; for the hollow how deep its middle goes, negative: a mound");
	if (waves.kind != WaveSettings::hollow)
	{
		ImGui::SetNextItemWidth(120.0f);
		ImGui::DragFloat(STR_C("Length of a wave (m)##waves"), &waves.length, 0.1f, 0.5f, 300.0f, "%.1f");
		waves.length = std::clamp(waves.length, 0.5f, 300.0f);
		item_tooltip("From one top to the next: furrows 0.7-2 m, the beds of a garden 1.5-3 m, hills 20-100 m");
	}
	if (waves.kind == WaveSettings::field)
		renderFieldLayout();
	if (waves.kind == WaveSettings::furrows || waves.kind == WaveSettings::waves || waves.kind == WaveSettings::grid || waves.kind == WaveSettings::strips ||
	    (waves.kind == WaveSettings::field && false == waves.auto_direction))
	{
		ImGui::SetNextItemWidth(120.0f);
		ImGui::SliderFloat(STR_C("Direction (deg)##waves"), &waves.angle, -180.0f, 180.0f, "%.0f");
		// along = (cos, sin) in x, z (applyWaves); x of the scenery points west and z north, so the angle goes from the west towards the
		// north: clockwise seen from above
		item_tooltip("Which way the furrows or the ridges of the waves run, in degrees from the x axis of the scenery towards its z axis (from the west towards the north, clockwise seen from above); the texture turned by the same angle lies along them");
		ImGui::SameLine();
		if (ImGui::SmallButton(STR_C("as the texture")))
			waves.angle = paintRotation;
		item_tooltip("The direction takes the angle of Texture turned by above");
	}
	if (waves.kind != WaveSettings::hollow)
		renderWaveProfile(waves);
	ImGui::SetNextItemWidth(120.0f);
	ImGui::SliderFloat(STR_C("Roughness##waves"), &waves.roughness, 0.0f, 1.0f, "%.2f");
	// the clods are +-0.2 m times the roughness (applyWaves): up to 20 cm up and as much down
	item_tooltip("Clods and hummocks of about 3 m over the whole surface, the ground raised and lowered by up to 20 cm: a ploughed field, a trodden pasture.\n"
	             "The terrain under the surface gets a point every metre for them (and for waves shorter than 15 m), the files grow");
	ImGui::SetNextItemWidth(120.0f);
	ImGui::SliderFloat(STR_C("Differences between them##waves"), &waves.variation, 0.0f, 1.0f, "%.2f");
	item_tooltip("0: every wave alike, as drawn; 1: waves of quite different heights and places, as nature has them");
	ImGui::SetNextItemWidth(120.0f);
	ImGui::DragFloat(STR_C("Fading in from the edge (m)##waves"), &waves.edge, 0.1f, 0.0f, 100.0f, "%.1f");
	waves.edge = std::max(0.0f, waves.edge);
	item_tooltip("Metres inside the outline over which the waves grow from nothing, so the ground around meets the surface without a step");
}

namespace
{
// whether the point is within the outline, and how far it is from its edge
bool insideBy(std::vector<glm::dvec2> const &outline, glm::dvec2 const &point, double &distance)
{
	bool inside{false};
	auto nearest{std::numeric_limits<double>::max()};
	for (std::size_t i = 0, j = outline.size() - 1; i < outline.size(); j = i++)
	{
		auto const &a{outline[i]};
		auto const &b{outline[j]};
		if ((a.y > point.y) != (b.y > point.y) && point.x < (b.x - a.x) * (point.y - a.y) / (b.y - a.y) + a.x)
			inside = !inside;
		auto const run{b - a};
		auto const run2{glm::dot(run, run)};
		auto const t{run2 > 1e-12 ? std::clamp(glm::dot(point - a, run) / run2, 0.0, 1.0) : 0.0};
		nearest = std::min(nearest, glm::length(point - (a + run * t)));
	}
	distance = nearest;
	return inside;
}

// for the hollow: how far in the middle of it is, the most distance from the edge found in the outline, the edge at least
double deepestInside(std::vector<glm::dvec2> const &outline, glm::dvec2 const &low, glm::dvec2 const &high, double const edge)
{
	double deepest{edge};
	// a coarse look for the middle, every few metres
	auto const step{std::max(1.0, std::max(high.x - low.x, high.y - low.y) / 60.0)};
	auto const rows{static_cast<int>(std::floor((high.y - low.y) / step))};
	auto const columns{static_cast<int>(std::floor((high.x - low.x) / step))};
	for (int row = 0; row <= rows; ++row)
		for (int column = 0; column <= columns; ++column)
			if (double distance; insideBy(outline, {low.x + column * step, low.y + row * step}, distance))
				deepest = std::max(deepest, distance);
	return deepest;
}

// the waves of the ground within an outline, as applyWaves works them out of the settings before it reshapes the terrain,
// and the height they move a point of the terrain by. Waves: TerrainTool::WaveSettings
template <typename Waves> struct WaveShaper
{
	Waves waves;
	std::vector<glm::dvec2> const &outline;
	glm::dvec2 centre;
	glm::dvec2 along;
	glm::dvec2 across;
	double length;
	double variation;
	double edge;
	double deepest;
	double sharp;
	double steps;
	double rough;
	double half;
	field_layout layout; // the rows, the headland and the tramlines of the cultivated field

	double shape(glm::dvec2 const &point) const
	{
		auto const u{glm::dot(point - centre, across)}; // across the furrows and the ridges
		auto const v{glm::dot(point - centre, along)};
		switch (waves.kind)
		{
		case Waves::hills:
			return wave_fractal(point.x / length, point.y / length, variation > 0.0 ? 3 : 1) * 2.0 - 1.0;
		case Waves::furrows:
		{
			// the furrows wander a little sideways and change their depth along the field
			auto const wander{(wave_noise(v / (length * 12.0), u / (length * 40.0)) - 0.5) * length * variation};
			auto const depth{1.0 - variation * 0.5 * wave_noise(v / (length * 8.0) + 3.1, u / (length * 8.0))};
			return std::sin(glm::two_pi<double>() * (u + wander) / length) * depth;
		}
		case Waves::bumps:
		{
			auto const n{wave_fractal(point.x / length, point.y / length, 2)};
			auto const threshold{0.55 - 0.15 * variation};
			auto const t{std::clamp((n - threshold) / (1.0 - threshold), 0.0, 1.0)};
			return t * t * 2.0; // 0..2 of the half height: the ground between the bumps stays as it is
		}
		case Waves::waves:
		{
			auto const shift{(wave_noise(v / (length * 3.0), 0.37) - 0.5) * length * variation};
			auto const size{1.0 - variation * 0.6 * wave_noise(u / (length * 2.0), v / (length * 2.0) + 5.7)};
			return std::sin(glm::two_pi<double>() * (u + shift) / length) * size;
		}
		case Waves::grid:
		{
			auto const shift{(wave_noise(u / (length * 4.0), v / (length * 4.0) + 1.3) - 0.5) * length * variation};
			auto const a{std::sin(glm::two_pi<double>() * (u + shift) / length)};
			auto const b{std::sin(glm::two_pi<double>() * (v - shift) / length)};
			return a * b;
		}
		case Waves::strips:
		{
			// strips of about the length across, each of its own height, the banks between them as steep as the sharpness
			auto const width{length * (1.0 + variation * 0.6 * (wave_noise(v / (length * 10.0), 2.9) - 0.5))};
			auto const place{u / width};
			auto const strip{std::floor(place)};
			auto const in{place - strip};
			auto const level = [](double const S) { return wave_noise(S * 0.731 + 0.17, 4.4) * 2.0 - 1.0; };
			auto const bank{0.5 * (0.35 - 0.3 * static_cast<double>(waves.sharpness))}; // share of the strip each side of the edge
			auto const here{level(strip)};
			if (in < bank)
			{
				auto t{(in + bank) / (2.0 * bank)};
				t = t * t * (3.0 - 2.0 * t);
				return level(strip - 1.0) + (here - level(strip - 1.0)) * t;
			}
			if (in > 1.0 - bank)
			{
				auto t{(in - (1.0 - bank)) / (2.0 * bank)};
				t = t * t * (3.0 - 2.0 * t);
				return here + (level(strip + 1.0) - here) * t;
			}
			return here;
		}
		default:
			return 0.0;
		}
	}

	// the cross-section of a wave: the value -1..1 of the shape bent to the profile chosen
	double profile(double s) const
	{
		s = std::clamp(s, -1.0, 1.0);
		switch (waves.shape)
		{
		case Waves::ridges:
		case Waves::valleys:
		{
			// the sine straightened into a triangle (straight sides, corners at the top and the bottom) as far as it's sharp,
			// then the valleys widened under pointed ridges, or the other way round
			auto const triangle{std::asin(s) * 2.0 / glm::pi<double>()};
			auto const t{(s + (triangle - s) * sharp) * 0.5 + 0.5};
			auto const power{1.0 + 2.0 * sharp};
			auto const bent{waves.shape == Waves::ridges ? std::pow(t, power) : 1.0 - std::pow(1.0 - t, power)};
			return bent * 2.0 - 1.0;
		}
		case Waves::terraces:
		{
			auto const q{(s * 0.5 + 0.5) * steps};
			auto const step{std::floor(q)};
			auto const in{q - step};
			// the ramp between the flat steps narrows with the sharpness
			auto const ramp{std::max(0.04, 1.0 - sharp * 0.92)};
			auto t{std::clamp((in - (1.0 - ramp)) / ramp, 0.0, 1.0)};
			t = t * t * (3.0 - 2.0 * t);
			return std::clamp((step + t) / steps, 0.0, 1.0) * 2.0 - 1.0;
		}
		case Waves::plateaus:
		{
			// cut flat above and below: the sides steeper the sharper
			auto const gain{1.0 + sharp * 6.0};
			return std::tanh(s * gain) / std::tanh(gain);
		}
		default:
			return s;
		}
	}

	double shaped(glm::dvec2 const &point) const
	{
		double value;
		if (waves.kind == Waves::bumps)
			value = profile(shape(point) - 1.0) + 1.0; // the bumps stand on untouched ground: shaped from -1 up
		else if (waves.kind == Waves::strips)
			value = shape(point); // the strips have their own banks
		else
			value = profile(shape(point));
		return value;
	}

	// a grid point every 5 m can't carry waves of 3 m or clods: the chunks under the surface made as fine as they have to be
	// (the shortest wave three points, a clod of 3 m every metre), never coarser than they are
	float spacingNeeded() const
	{
		auto finest{5.0};
		if (waves.kind != Waves::hollow && std::abs(waves.height) >= 0.001f)
			finest = std::min(finest, length / 3.0);
		// a clod of 3 m, a rut of the tramlines: a point a metre
		if (rough > 0.0 || (waves.kind == Waves::field && waves.tramlines >= 1.0f && waves.ruts >= 0.001f))
			finest = std::min(finest, 1.0);
		float target{heightmap::spacings.front()};
		for (auto const spacing : heightmap::spacings)
			if (spacing <= finest + 1e-6)
				target = spacing;
		return target;
	}

	// the cultivated field at the point, Edge metres in from the outline: the rows across the body and round the headland along
	// the edge, the crowns of the lands, the ruts of the tramlines
	double fieldRelief(glm::dvec2 const &point, double const edgeDistance) const
	{
		auto const inner{layout.body(point, edgeDistance)};
		auto const u{layout.across_rows(point)};
		auto const row = [this, &point](double const distance) {
			auto const depth{1.0 - variation * 0.5 * wave_noise(point.x / (length * 30.0) + 3.1, point.y / (length * 30.0))};
			return profile(std::sin(glm::two_pi<double>() * distance / length) * depth);
		};
		auto value{(row(u) * inner + row(edgeDistance) * (1.0 - inner)) * half};
		if (auto const lands{static_cast<double>(waves.lands)}; lands >= 1.0)
		{
			// a crown in the middle of every land, the dead furrows between them, a little uneven along
			auto const crown{0.5 + 0.5 * std::cos(glm::two_pi<double>() * u / lands)};
			auto const uneven{1.0 + variation * 0.4 * (wave_noise(point.x / 40.0, point.y / 40.0 + 2.2) * 2.0 - 1.0)};
			value += (crown - 0.5) * static_cast<double>(waves.land_height) * uneven * inner;
		}
		value -= static_cast<double>(waves.ruts) * layout.rut(point, edgeDistance, 0.45);
		return value;
	}

	// the height of the terrain at x, z moved by the waves; false where they leave it as it is
	bool raise(double const x, double const z, float &height) const
	{
		glm::dvec2 const point{x, z};
		double distance;
		if (false == insideBy(outline, point, distance))
			return false;
		auto fade{edge > 0.0 ? std::clamp(distance / edge, 0.0, 1.0) : 1.0};
		fade = fade * fade * (3.0 - 2.0 * fade);
		double offset;
		if (waves.kind == Waves::hollow)
		{
			// lowered most in the middle, a smooth bowl to the edge, a little uneven
			auto t{std::clamp(distance / std::max(deepest, 0.5), 0.0, 1.0)};
			t = t * t * (3.0 - 2.0 * t);
			auto const uneven{1.0 + variation * 0.3 * (wave_noise(x / 10.0, z / 10.0) * 2.0 - 1.0)};
			offset = -static_cast<double>(waves.height) * t * uneven;
		}
		else if (waves.kind == Waves::field)
			offset = fieldRelief(point, distance) * fade;
		else
			offset = shaped(point) * half * fade;
		// clods and hummocks of about 3 m, up to 20 cm, whatever the waves (the grid made a point a metre for them)
		if (rough > 0.0)
			offset += (wave_fractal(x / 3.0 + 17.0, z / 3.0 - 5.0, 3) * 2.0 - 1.0) * 0.2 * rough * fade;
		if (std::abs(offset) < 1e-4)
			return false;
		height += static_cast<float>(offset);
		return true;
	}
};

// the waves as the settings have them, within the outline whose box is low..high
template <typename Waves> WaveShaper<Waves> waveShaper(Waves const &waves, std::vector<glm::dvec2> const &outline, glm::dvec2 const &low, glm::dvec2 const &high)
{
	auto const centre{(low + high) * 0.5};
	auto const radians{glm::radians(static_cast<double>(waves.angle))};
	glm::dvec2 const along{std::cos(radians), std::sin(radians)};
	glm::dvec2 const across{-along.y, along.x};
	auto const length{std::max(0.5, static_cast<double>(waves.length))};
	auto const variation{std::clamp(static_cast<double>(waves.variation), 0.0, 1.0)};
	auto const edge{std::max(0.0, static_cast<double>(waves.edge))};
	// for the hollow: how far in the middle of it is, the most distance from the edge found in the outline
	double deepest{edge};
	if (waves.kind == Waves::hollow)
		deepest = deepestInside(outline, low, high, edge);
	auto const sharp{std::clamp(static_cast<double>(waves.sharpness), 0.0, 1.0)};
	auto const steps{static_cast<double>(std::clamp(waves.steps, 2, 12))};
	auto const rough{std::clamp(static_cast<double>(waves.roughness), 0.0, 1.0)};
	auto const half{static_cast<double>(waves.height) * 0.5};
	return {.waves = waves,
	        .outline = outline,
	        .centre = centre,
	        .along = along,
	        .across = across,
	        .length = length,
	        .variation = variation,
	        .edge = edge,
	        .deepest = deepest,
	        .sharp = sharp,
	        .steps = steps,
	        .rough = rough,
	        .half = half,
	        .layout = field_layout{outline, static_cast<double>(waves.angle), static_cast<double>(waves.drift), static_cast<double>(waves.headland),
	                               static_cast<double>(waves.tramlines)}};
}

// the chunks from first to last made as fine as the target where they're coarser; true if any was
bool refineChunks(terrain_streamer &streamer, heightmap::chunk_key const &first, heightmap::chunk_key const &last, float const target)
{
	bool finer{false};
	for (int cx = std::min(first.first, last.first); cx <= std::max(first.first, last.first); ++cx)
		for (int cz = std::min(first.second, last.second); cz <= std::max(first.second, last.second); ++cz)
		{
			auto const centre{heightmap::chunk_corner({cx, cz}) + glm::dvec2{heightmap::chunk_size * 0.5}};
			auto const *chunk{streamer.terrain_at(centre.x, centre.y)};
			if (chunk != nullptr && chunk->data().spacing() > target + 1e-3 && streamer.spacing(cx, cz, target))
				finer = true;
		}
	return finer;
}
} // namespace

bool TerrainTool::applyWaves(std::vector<glm::dvec2> const &Outline)
{
	auto const flat{std::abs(waveSettings.height) < 0.001f && waveSettings.roughness < 0.001f};
	auto const lands{waveSettings.land_height >= 0.001f && waveSettings.lands >= 1.0f};
	if (auto const ruts{waveSettings.ruts >= 0.001f && waveSettings.tramlines >= 1.0f}; Outline.size() < 3 ||(flat && (waveSettings.kind != WaveSettings::field || (false == lands && false == ruts))))
		return false;
	glm::dvec2 low{std::numeric_limits<double>::max()};
	glm::dvec2 high{-std::numeric_limits<double>::max()};
	for (auto const &point : Outline)
	{
		low = glm::min(low, point);
		high = glm::max(high, point);
	}
	auto const shaper{waveShaper(waveSettings, Outline, low, high)};
	auto const first{heightmap::chunk_at(low.x, low.y)};
	if (auto const last{heightmap::chunk_at(high.x, high.y)}; refineChunks(streamer, first, last, shaper.spacingNeeded()))
	{
		// as after Point spacing: the tiles of the ground made from the old grid
		host.forget_ground_in(heightmap::chunk_corner(first), heightmap::chunk_corner(last) + glm::dvec2{heightmap::chunk_size});
	}
	return streamer.reshape(low, high, [&shaper](double const X, double const Z, float &Height) { return shaper.raise(X, Z, Height); });
}

bool TerrainTool::paintPatch(heightmap::surface_patch const &Patch)
{
	if (auto const &layers{streamer.manifest().layers}; Patch.outline.size() < 3 || layers.empty())
		return false;
	// the material as the palette has it, turned and repeated as the surface wants it: another entry of the palette when it differs
	std::uint16_t layer{0};
	if (false == Patch.material.empty())
		layer = streamer.layer(Patch.material, Patch.size, Patch.rotation);
	auto const painted{streamer.fill(Patch.outline, Patch.feather, layer, 1.0, Patch.noise, Patch.noise_scale)};
	// the 3D grass: the texture alone wouldn't do, the blades would go on growing over the gravel
	if (Patch.grass >= -1)
	{
		streamer.grass(Patch.outline, 0, true);
		if (Patch.grass >= 0 && Patch.grass < static_cast<int>(streamer.grass_kinds().size()))
			growPatchGrass(Patch);
	}
	if (Patch.paint && false == Patch.field.empty())
		paintTramlines(Patch);
	return painted;
}

bool TerrainTool::grassChoice(char const *Label, int &Choice) const
{
	auto const &kinds{streamer.grass_kinds()};
	auto const name = [&](int const Value) {
		if (Value == -2)
			return STR("left as it grows");
		if (Value == -1)
			return STR("taken away");
		// a kind of a crop is kept under the name the code gives it, and shown in the language of the editor
		return Value < static_cast<int>(kinds.size()) ? format(STR_C("grown: %s"), STR(kinds[Value].name).c_str()) : std::string{"?"};
	};
	bool changed{false};
	ImGui::SetNextItemWidth(160.0f);
	if (ImGui::BeginCombo(Label, name(Choice).c_str()))
	{
		for (int value = -2; value < static_cast<int>(kinds.size()); ++value)
			if (ImGui::Selectable(name(value).c_str(), value == Choice))
			{
				Choice = value;
				changed = true;
			}
		ImGui::EndCombo();
	}
	if (ImGui::IsItemHovered())
		ImGui::SetTooltip("%s", STR_C("The 3D grass under the surface: left as it grows, taken away (gravel, a yard), or another kind of the grass palette grown there instead"));
	return changed;
}

namespace
{
// the painted surfaces by the squares of 100 m their reach goes into, for the ones touching an area to be found
struct ReachGrid
{
	static double constexpr cell{100.0};
	std::vector<heightmap::surface_patch> const &all;
	std::unordered_map<std::int64_t, std::vector<std::size_t>> grid{};

	static std::int64_t key(double const x, double const z)
	{
		return (static_cast<std::int64_t>(std::floor(x / cell)) << 32) ^ (static_cast<std::int64_t>(std::floor(z / cell)) & 0xffffffff);
	}
	static std::int64_t cellOf(double const value) { return static_cast<std::int64_t>(std::floor(value / cell)); }

	void fill()
	{
		for (std::size_t i = 0; i < all.size(); ++i)
		{
			if (false == all[i].paint)
				continue;
			glm::dvec2 low;
			glm::dvec2 high;
			reach_of(all[i], low, high);
			for (auto z{cellOf(low.y)}; z <= cellOf(high.y); ++z)
				for (auto x{cellOf(low.x)}; x <= cellOf(high.x); ++x)
					grid[key(static_cast<double>(x) * cell, static_cast<double>(z) * cell)].push_back(i);
		}
	}

	// of the surfaces of a square, the ones whose reach overlaps the area
	template <typename Take> void takeOverlapping(std::vector<std::size_t> const &others, glm::dvec2 const &areaLow, glm::dvec2 const &areaHigh, Take const &take) const
	{
		for (auto const other : others)
		{
			glm::dvec2 low;
			glm::dvec2 high;
			reach_of(all[other], low, high);
			if (low.x <= areaHigh.x && high.x >= areaLow.x && low.y <= areaHigh.y && high.y >= areaLow.y)
				take(other);
		}
	}

	template <typename Take> void touching(glm::dvec2 const &areaLow, glm::dvec2 const &areaHigh, Take const &take) const
	{
		for (auto z{cellOf(areaLow.y)}; z <= cellOf(areaHigh.y); ++z)
			for (auto x{cellOf(areaLow.x)}; x <= cellOf(areaHigh.x); ++x)
			{
				auto const lookup{grid.find(key(static_cast<double>(x) * cell, static_cast<double>(z) * cell))};
				if (lookup == grid.end())
					continue;
				takeOverlapping(lookup->second, areaLow, areaHigh, take);
			}
	}
};

// the surfaces to paint again, in the order they go on in: the ones changed and the painted ones over them they touch, and
// the painted ones the cleared ones touched
std::vector<std::size_t> paintOrder(std::vector<heightmap::surface_patch> const &all, std::vector<std::size_t> const &changed, std::vector<heightmap::surface_patch> const &cleared)
{
	// the ones changed, and the painted ones over them they touch: the transitions between them made again
	std::vector<char> paint(all.size(), 0);
	ReachGrid reaches{all};
	if (false == changed.empty() || false == cleared.empty())
		reaches.fill();
	for (auto const index : changed)
	{
		if (index >= all.size() || false == all[index].paint)
			continue;
		paint[index] = 1;
		glm::dvec2 low;
		glm::dvec2 high;
		reach_of(all[index], low, high);
		auto const priority{paint_priority(all[index])};
		// over it: higher in the order, or the same and later in the list
		reaches.touching(low, high, [&all, &paint, priority, index](std::size_t const Other) {
			auto const other{paint_priority(all[Other])};
			if (other > priority || (other == priority && Other > index))
				paint[Other] = 1;
		});
	}
	for (auto const &gone : cleared)
	{
		glm::dvec2 low;
		glm::dvec2 high;
		reach_of(gone, low, high);
		// what was under it shows again; all the painted ones it touched get their edges back
		reaches.touching(low, high, [&paint](std::size_t const Other) { paint[Other] = 1; });
	}
	std::vector<std::size_t> order;
	for (std::size_t i = 0; i < all.size(); ++i)
		if (paint[i] != 0)
			order.push_back(i);
	std::ranges::stable_sort(order, [&](std::size_t const A, std::size_t const B) { return paint_priority(all[A]) < paint_priority(all[B]); });
	return order;
}
} // namespace

void TerrainTool::repaintPatches(std::vector<heightmap::surface_patch> All, std::vector<std::size_t> const &Changed, std::vector<heightmap::surface_patch> const &Cleared)
{
	auto const order{paintOrder(All, Changed, Cleared)};
	streamer.patches(All);
	for (auto const &gone : Cleared)
	{
		auto base{gone};
		base.material.clear(); // the first material of the palette, as the ground was
		base.size = 0.f;
		base.rotation = 0.f;
		base.field.clear(); // no crop on it: neither its ruts nor its grass
		// the grass back as the terrain grows it most: the first kind of the palette, where it was taken away
		if (gone.grass != -2)
			base.grass = streamer.grass_kinds().empty() ? -1 : 0;
		paintPatch(base);
	}
	std::size_t failed{0};
	for (auto const index : order)
		if (false == paintPatch(All[index]))
			++failed;
	if (failed > 0)
		WriteLog(format("Editor: %zu surfaces painted nothing: no chunk under them, or no room for another material in a chunk (8 at most)", failed));
	services.forget_ground();
}

namespace
{
// the words of the filter of the list of the fields, in lower case
std::vector<std::string> filterWords(char const *filter)
{
	std::vector<std::string> words;
	{
		std::istringstream split{std::string{filter}};
		std::string word;
		while (split >> word)
		{
			std::ranges::transform(word, word.begin(), [](unsigned char C) { return static_cast<char>(std::tolower(C)); });
			words.push_back(word);
		}
	}
	return words;
}

// the fields the filter shows, by their place in the list
std::vector<int> const &shownPatches(std::vector<heightmap::surface_patch> const &patches, char const *filter, std::vector<std::string> const &words)
{
	// filtered again only when the filter or the names change: tens of thousands of names a frame cost a frame. the names themselves
	// are compared, as another list may come to lie where the one before it was; without a filter all are shown, whatever their names
	static std::vector<int> shown;
	static std::string shown_filter;
	static std::vector<std::string> shown_names;
	static std::size_t shown_count{0};
	if (shown_filter != filter || shown_count != patches.size() || (false == words.empty() && false == std::ranges::equal(patches, shown_names, {}, &heightmap::surface_patch::name)))
	{
		shown_filter = filter;
		shown_count = patches.size();
		shown_names.clear();
		if (false == words.empty())
			std::ranges::transform(patches, std::back_inserter(shown_names), &heightmap::surface_patch::name);
		shown.clear();
		shown.reserve(patches.size());
		for (int i = 0; i < static_cast<int>(patches.size()); ++i)
		{
			auto name{patches[i].name};
			std::ranges::transform(name, name.begin(), [](unsigned char C) { return static_cast<char>(std::tolower(C)); });
			if (std::ranges::all_of(words, [&](std::string_view const Word) { return name.find(Word) != std::string::npos; }))
				shown.push_back(i);
		}
	}
	return shown;
}

// the material of the palette entry chosen to the fields shown, in the copy of the list; their places in it go to changed
void giveMaterial(std::vector<heightmap::surface_patch> &all, std::vector<std::size_t> &changed, std::vector<int> const &shown, heightmap::layer_def const &chosen)
{
	for (auto const index : shown)
	{
		all[index].material = chosen.material;
		all[index].size = chosen.size;
		all[index].rotation = chosen.rotation;
		changed.push_back(static_cast<std::size_t>(index));
	}
}

// the field at the place i of the list chosen
void choosePatch(std::size_t const i, int &selected, std::string &reoutline)
{
	if (static_cast<int>(i) != selected)
		reoutline.clear(); // another field chosen: the outline put back no longer stands for the one before
	selected = static_cast<int>(i);
}

// the list of the fields shown, the one clicked chosen; gives the place of the field a texture was dropped on, by
// materialDrop, with the texture
template <typename MaterialDrop>
std::optional<std::pair<std::size_t, std::string>> renderPatchEntries(std::vector<heightmap::surface_patch> const &patches, std::vector<int> const &shown, int &selected, std::string &reoutline,
                                                                    MaterialDrop const &materialDrop)
{
	std::optional<std::pair<std::size_t, std::string>> dropped;
	if (false == ImGui::BeginListBox("##patches", ImVec2(-FLT_MIN, std::min(8.0f, static_cast<float>(shown.size()) + 0.5f) * ImGui::GetTextLineHeightWithSpacing())))
		return dropped;
	ImGuiListClipper clipper;
	clipper.Begin(static_cast<int>(shown.size()));
	while (clipper.Step())
		for (int row = clipper.DisplayStart; row < clipper.DisplayEnd; ++row)
		{
			auto const i{static_cast<std::size_t>(shown[row])};
			ImGui::PushID(static_cast<int>(i));
			if (auto const material = patches[i].material.empty() ? std::string(STR_C("default material")) : patches[i].material; ImGui::Selectable(format(STR_C("%s, %zu points, %s"), patches[i].name.c_str(), patches[i].outline.size(), material.c_str()).c_str(), static_cast<int>(i) == selected))
				choosePatch(i, selected, reoutline);
			item_tooltip("Chooses this field, its settings are changed below; a texture dragged from the browser onto it becomes its material");
			// a texture dropped on an entry becomes the material of that surface
			if (std::string name; materialDrop(name))
				dropped = std::make_pair(i, name);
			ImGui::PopID();
		}
	ImGui::EndListBox();
	return dropped;
}

// the material of the field typed in; true when it was entered
bool renderPatchMaterial(heightmap::surface_patch &patch)
{
	bool changed{false};
	std::array<char, 256> buffer;
	auto const written{std::format_to_n(buffer.data(), static_cast<std::ptrdiff_t>(buffer.size()) - 1, "{}", patch.material)};
	*written.out = '\0';
	ImGui::SetNextItemWidth(220.0f);
	if (ImGui::InputText(STR_C("Material##patch"), buffer.data(), buffer.size(), ImGuiInputTextFlags_EnterReturnsTrue))
	{
		patch.material = buffer.data();
		changed = true;
	}
	item_tooltip("The material of the chosen field, given to it with Enter or by dragging a texture from the browser onto the field; empty: the first material of the palette");
	return changed;
}

// the material of the palette entry chosen, the repeat and the turn of the texture, the edge of a painted field or the lift
// of one of its own; true when any of them was changed
bool renderPatchValues(heightmap::surface_patch &patch, std::vector<heightmap::layer_def> const &layers, int const layer)
{
	bool changed{false};
	ImGui::SameLine();
	ImGui::BeginDisabled(layers.empty());
	if (ImGui::Button(STR_C("From the palette##patch")))
	{
		auto const &chosen = layers[std::clamp(layer, 0, static_cast<int>(layers.size()) - 1)];
		patch.material = chosen.material;
		patch.size = chosen.size;
		patch.rotation = chosen.rotation;
		changed = true;
	}
	ImGui::EndDisabled();
	if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
		ImGui::SetTooltip("%s", STR_C("The field takes the material chosen in the palette, with its repeat and its angle"));
	ImGui::SetNextItemWidth(120.0f);
	ImGui::DragFloat(STR_C("Repeat (m)##patch"), &patch.size, 0.1f, 0.0f, 500.0f, patch.size > 0.0f ? "%.1f" : STR_C("of the material"));
	changed |= ImGui::IsItemDeactivatedAfterEdit();
	item_tooltip("Metres the texture of the field repeats at; 0: as the material gives it, or 8 m");
	ImGui::SetNextItemWidth(120.0f);
	ImGui::SliderFloat(STR_C("Turned by (deg)##patch"), &patch.rotation, -180.0f, 180.0f, "%.0f");
	changed |= ImGui::IsItemDeactivatedAfterEdit();
	item_tooltip("Degrees the texture of the field is turned by, all told (the angle of the palette and the one added when it was cut out). Ctrl+click to type it");
	if (patch.paint)
	{
		ImGui::SetNextItemWidth(120.0f);
		ImGui::DragFloat(STR_C("Transition (m)##patch"), &patch.feather, 0.05f, 0.0f, 20.0f, patch.feather > 0.0f ? "%.2f" : STR_C("sharp"));
		changed |= ImGui::IsItemDeactivatedAfterEdit();
		item_tooltip("Metres across the edge the material passes into the one around over, half of them inside the field.\n"
		             "The paint of the terrain is kept every metre (every 0.5 m in the chunks converted to 0.5 m), narrower comes out in steps");
		ImGui::SetNextItemWidth(120.0f);
		ImGui::DragFloat(STR_C("Noise of the edge (m)##patch"), &patch.noise, 0.05f, 0.0f, 10.0f, patch.noise > 0.0f ? "%.2f" : STR_C("none"));
		changed |= ImGui::IsItemDeactivatedAfterEdit();
		item_tooltip("How far the edge wanders in and out of the outline, so it isn't drawn with a ruler");
		ImGui::SetNextItemWidth(120.0f);
		ImGui::DragFloat(STR_C("Waves of the noise (m)##patch"), &patch.noise_scale, 0.1f, 0.5f, 50.0f, "%.1f");
		changed |= ImGui::IsItemDeactivatedAfterEdit();
		item_tooltip("About how long the waves of the edge are: small - frayed, large - gently wavy");
	}
	else
	{
		ImGui::SetNextItemWidth(120.0f);
		ImGui::DragFloat(STR_C("Lift (m)##patch"), &patch.lift, 0.01f, -5.0f, 5.0f, "%.2f");
		changed |= ImGui::IsItemDeactivatedAfterEdit();
		if (ImGui::IsItemHovered())
			ImGui::SetTooltip("%s", STR_C("Metres the surface lies over the heights taken from the terrain"));
	}
	return changed;
}

// the button putting the outline of the field back as the outline being drawn, on the ground
void renderOutlineAgain(heightmap::surface_patch const &patch, terrain_streamer const &streamer, std::vector<glm::dvec3> &outline, std::string &reoutline)
{
	if (ImGui::Button(STR_C("Outline it again##patch")))
	{
		outline.clear();
		for (auto const &point : patch.outline)
		{
			// on the ground: a field following the terrain has no heights of its own
			double height{0.0};
			if (false == streamer.height_at(point.x, point.y, height))
				patch.height(point.x, point.y, height);
			outline.emplace_back(point.x, height, point.y);
		}
		// cutting it out again changes this field, not a new one
		reoutline = patch.name;
	}
	if (ImGui::IsItemHovered())
		ImGui::SetTooltip("%s", STR_C("Puts the outline of the field back as the outline being drawn; cut out again, it changes this field"));
}
} // namespace

void TerrainTool::renderPatchesList()
{
    auto const &patches = streamer.patches();
    if (patches.empty())
        return;
    ImGui::Text(STR_C("Fields: %zu"), patches.size());
    // a filter by name, for the many cut along the tracks (e.g. "nasyp", "L132 torowisko")
    static std::array<char, 96> filter{};
    ImGui::SetNextItemWidth(-FLT_MIN);
    ImGui::InputTextWithHint("##patchfilter", STR_C("Filter by name, words apart by spaces..."), filter.data(), filter.size());
    item_tooltip("Shows only the fields whose names hold all the words typed, in any case");
    auto const words{filterWords(filter.data())};
    auto const &shown{shownPatches(patches, filter.data(), words)};
    if (false == words.empty())
    {
        ImGui::TextDisabled(STR_C("%zu shown"), shown.size());
        auto const &layers = streamer.manifest().layers;
        ImGui::SameLine();
        ImGui::BeginDisabled(layers.empty() || shown.empty());
        if (ImGui::SmallButton(STR_C("Material of the palette to all shown")))
        {
            // a copy: painting the fields may add a layer to the list, which may move it
            auto const chosen = layers[std::clamp(paletteEntry, 0, static_cast<int>(layers.size()) - 1)];
            auto all{patches};
            std::vector<std::size_t> changed;
            giveMaterial(all, changed, shown, chosen);
            repaintPatches(std::move(all), changed);
            status = format(STR_C("%s given to %zu surfaces, Ctrl+Z takes it back"), chosen.material.c_str(), shown.size());
            ImGui::EndDisabled();
            return;
        }
        ImGui::EndDisabled();
        if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
            ImGui::SetTooltip("%s", STR_C("The material chosen in the palette, with its repeat and rotation, to all the surfaces the filter shows"));
    }
    if (auto const dropped{renderPatchEntries(patches, shown, patchSelected, patchReoutline, [](std::string &Name) { return MaterialDrop(Name); })}; dropped)
    {
        auto changed{patches};
        changed[dropped->first].material = dropped->second;
        repaintPatches(std::move(changed), {dropped->first});
        patchSelected = static_cast<int>(dropped->first);
        return;
    }
    if (patchSelected < 0 || patchSelected >= static_cast<int>(patches.size()))
        return;
    // the copy edited is kept from frame to frame while a widget is held, so a drag ends with the values dragged to; taken
    // anew from the list otherwise (another field chosen, an undo)
    if (false == ImGui::IsAnyItemActive() || patchEdited != patchSelected)
    {
        patchEdit = patches[patchSelected];
        patchEdited = patchSelected;
    }
    auto &patch{patchEdit};
    bool changed{renderPatchMaterial(patch)};
    if (std::string name; MaterialDrop(name))
    {
        patch.material = name;
        changed = true;
    }
    changed |= renderPatchValues(patch, streamer.manifest().layers, paletteEntry);
    if (patch.paint)
        changed |= grassChoice(STR_C("3D grass under it##patch"), patch.grass);
    if (changed)
    {
        patch.size = std::max(0.0f, patch.size);
        patch.feather = std::max(0.0f, patch.feather);
        patch.noise = std::max(0.0f, patch.noise);
        patch.noise_scale = std::max(0.5f, patch.noise_scale);
        auto all{patches};
        all[patchSelected] = patch;
        repaintPatches(std::move(all), {static_cast<std::size_t>(patchSelected)});
        return;
    }
    renderOutlineAgain(patch, streamer, paintOutline, patchReoutline);
    ImGui::SameLine();
    auto const give_back{ImGui::Button(STR_C("Give back to the terrain##patch"))};
    item_tooltip("Takes the field away: a painted one leaves the first material of the palette under it, a surface of its own closes its hole");
    if (give_back)
    {
        auto const &gone = patches[patchSelected];
        auto all{patches};
        all.erase(all.begin() + patchSelected);
        patchSelected = -1;
        if (gone.paint)
        {
            // the first material of the palette over it again, the ones around get their edges back
            repaintPatches(std::move(all), {}, {gone});
            status = STR_C("Surface removed, the ground under it has the first material of the palette again");
            return;
        }
        streamer.cut_field(gone.outline, false);
        recut_separate_over(streamer, all, gone);
        streamer.patches(std::move(all));
        services.forget_ground();
        status = STR_C("Surface removed, the hole under it closed");
    }
}

void TerrainTool::naturaliseSlopes(bool const Natural)
{
	auto const &settings{fieldSettings};
	glm::dvec2 const camera{services.camera_position().x, services.camera_position().z};
	std::vector<heightmap::modifier> changed;
	for (auto const &modifier : streamer.modifiers())
	{
		if (modifier.points.size() < 2)
			continue;
		if (false == settings.everywhere)
		{
			auto const [low, high]{modifier.bounds()};
			if (glm::distance(glm::clamp(camera, low, high), camera) > settings.radius)
				continue;
		}
		auto copy{modifier};
		copy.natural = Natural ? naturalShape : heightmap::modifier::natural_shape{};
		changed.push_back(std::move(copy));
	}
	if (changed.empty())
	{
		status = STR_C("No formation modifier there");
		return;
	}
	auto const count{changed.size()};
	streamer.modifiers(std::move(changed));
	services.forget_ground();
	status = format(Natural ? STR_C("The slopes of %zu modifiers made natural, the terrain shaped anew. Ctrl+Z takes it back")
	                                  : STR_C("The slopes of %zu modifiers as designed again. Ctrl+Z takes it back"),
	                          count);
	WriteLog("Editor: " + status);
}

void TerrainTool::sowCrop(heightmap::surface_patch &Patch)
{
	// the rows along the longest side, the texture along the rows (the rows of the textures of the fields run up the picture)
	if (waveSettings.on && waveSettings.kind == WaveSettings::field && waveSettings.auto_direction)
		waveSettings.angle = longestSide(Patch.outline);
	auto const &presets{crop_presets()};
	if (cropChosen <= 0 || cropChosen > static_cast<int>(presets.size()))
		return;
	auto const &preset{presets[cropChosen - 1]};
	// the texture of the crop where the game has it (textures/uprawy of tools/zielsko/uprawy.py), else the material of the palette
	if (GfxRenderer->Fetch_Material(preset.material) != null_handle)
	{
		Patch.material = preset.material;
		Patch.size = preset.size;
	}
	if (preset.field)
		Patch.rotation = static_cast<float>(std::remainder(static_cast<double>(waveSettings.angle) + 90.0 + paintRotation, 360.0));
	Patch.grass = -1;
	if (preset.height > 0.f)
	{
		// its grass from the palette, added the first time
		auto const &kinds{streamer.grass_kinds()};
		if (auto const found{crop_kind_of(kinds, preset)}; found != kinds.end())
			Patch.grass = static_cast<int>(found - kinds.begin());
		else
			Patch.grass = streamer.add_grass_kind(crop_kind(preset));
	}
	if (waveSettings.on && waveSettings.kind == WaveSettings::field && waveSettings.tramlines >= 1.0f && Patch.paint)
	{
		// the soil of the ruts: the harrowed soil of the crops, or the field soil the game has had all along
		std::string_view const soil{GfxRenderer->Fetch_Material("uprawy/zbronowane") != null_handle ? "uprawy/zbronowane" : "farm03"};
		Patch.field = std::format("tram={} angle={} head={} drift={} soil={}", waveSettings.tramlines, waveSettings.angle, waveSettings.headland, waveSettings.drift, soil);
	}
	// the stalks sown, where the crop has a plant of its own
	if (Patch.grass >= 0 && preset.sown > 0.f && cropSown > 0.f)
		Patch.field += std::format("{}dens={}", Patch.field.empty() ? "" : " ", cropSown);
}

void TerrainTool::chooseCrop(int const Crop)
{
	cropChosen = Crop;
	if (Crop <= 0 || Crop > static_cast<int>(crop_presets().size()))
		return;
	auto const &preset{crop_presets()[Crop - 1]};
	cropSown = preset.sown;
	auto &waves{waveSettings};
	waves.on = true;
	waves.kind = preset.field ? WaveSettings::field : WaveSettings::hills;
	waves.height = preset.rows;
	waves.length = preset.row_length;
	waves.roughness = preset.roughness;
	waves.tramlines = preset.tramlines;
	waves.lands = preset.lands;
	waves.land_height = preset.lands > 0.f ? 0.12f : 0.f;
	waves.headland = preset.headland;
	waves.shape = WaveSettings::smooth;
	waves.variation = 0.35f;
	waves.edge = preset.field ? 2.0f : 6.0f;
	fieldSettings.feather = preset.field ? 1.0f : 3.0f;
	fieldSettings.noise = preset.field ? 0.4f : 1.5f;
}

void TerrainTool::renderCropOptions()
{
	auto const &presets{crop_presets()};
	auto const name = [&presets](int const Crop) { return Crop <= 0 ? STR_C("none: the material of the palette") : STR_C(presets[Crop - 1].name); };
	ImGui::SeparatorText(STR_C("Crop##fields"));
	ImGui::SetNextItemWidth(220.0f);
	if (ImGui::BeginCombo(STR_C("Sown with##fields"), name(cropChosen)))
	{
		for (int crop = 0; crop <= static_cast<int>(presets.size()); ++crop)
		{
			if (ImGui::Selectable(name(crop), crop == cropChosen))
				chooseCrop(crop);
			if (crop > 0 && ImGui::IsItemHovered())
				ImGui::SetTooltip("%s", STR_C(presets[crop - 1].about));
		}
		ImGui::EndCombo();
	}
	item_tooltip("The field gets the texture of the crop instead of the material of the palette, its 3D grass (added to the grass palette the first time) "
	             "and the shape of the ground below; the texture lies along the rows. Each of them can be changed below before cutting out");
	if (cropChosen <= 0)
		return;
	auto const &preset{presets[cropChosen - 1]};
	if (GfxRenderer->Fetch_Material(preset.material) != null_handle)
		ImGui::TextColored(ui_style::Ink(ImVec4(0.96f, 0.79f, 0.24f, 1.0f)), STR_C("Texture: %s"), preset.material);
	else
		ImGui::TextDisabled(STR_C("Texture %s not in the game: the material of the palette"), preset.material);
	if (preset.sown > 0.f)
	{
		ImGui::SetNextItemWidth(160.0f);
		ImGui::DragFloat(STR_C("Stalks sown (per m2)##fields"), &cropSown, 5.0f, 10.0f, preset.density, "%.0f");
		item_tooltip("How dense the crop stands in this field, up to the most its kind of the grass palette can have. A poor soil or the edge of a field: fewer");
	}
	if (ImGui::Button(STR_C("Update the crops of the grass palette##fields")))
		updateCropKinds();
	item_tooltip("The kinds of the grass palette named as the crops take the plants of the crops as they are now: the ear, the colours, the light of the canopy, the reach. "
	             "The fields sown with them change with them");
}

void TerrainTool::updateCropKinds()
{
	auto const &kinds{streamer.grass_kinds()};
	for (auto const &preset : crop_presets())
	{
		if (preset.height <= 0.f)
			continue;
		if (auto const found{crop_kind_of(kinds, preset)}; found != kinds.end())
			streamer.grass_kind(static_cast<std::uint16_t>(found - kinds.begin()), crop_kind(preset));
	}
}

void TerrainTool::renderFieldLayout()
{
	auto &waves{waveSettings};
	ImGui::Checkbox(STR_C("Rows along the longest side##waves"), &waves.auto_direction);
	item_tooltip("The direction of the rows taken from the outline when it's cut out, as a farmer drives along the longest side; off: the direction below");
	ImGui::SetNextItemWidth(120.0f);
	ImGui::DragFloat(STR_C("Rows wander (m)##waves"), &waves.drift, 0.05f, 0.0f, 5.0f, "%.2f");
	item_tooltip("How far the rows bend sideways over a hundred metres or so: nothing in a field is drawn with a ruler. 0.5-1 m looks driven by hand");
	ImGui::SetNextItemWidth(120.0f);
	ImGui::DragFloat(STR_C("Lands (m)##waves"), &waves.lands, 0.5f, 0.0f, 100.0f, waves.lands > 0.0f ? "%.1f" : STR_C("none"));
	item_tooltip("The width of a land: ploughed towards its middle for years it has a crown, the dead furrows lie between them. 20-40 m; 0: none");
	if (waves.lands > 0.0f)
	{
		ImGui::SetNextItemWidth(120.0f);
		ImGui::DragFloat(STR_C("Crown of a land (m)##waves"), &waves.land_height, 0.01f, 0.0f, 1.0f, "%.2f");
	}
	ImGui::SetNextItemWidth(120.0f);
	ImGui::DragFloat(STR_C("Headland (m)##waves"), &waves.headland, 0.5f, 0.0f, 50.0f, waves.headland > 0.0f ? "%.1f" : STR_C("none"));
	item_tooltip("The strip along the edge where the tractor turns: its rows go round the field, its inner side ragged where the rows end. 12-24 m; 0: none");
	ImGui::SetNextItemWidth(120.0f);
	ImGui::DragFloat(STR_C("Tramlines every (m)##waves"), &waves.tramlines, 0.5f, 0.0f, 48.0f, waves.tramlines > 0.0f ? "%.1f" : STR_C("none"));
	item_tooltip("The two ruts of the sprayer, 1.8 m apart, across the field every 18, 24 or 36 m and round it in the middle of the headland: "
	             "the soil painted in them, the grass thinned. 0: none");
	if (waves.tramlines > 0.0f)
	{
		ImGui::SetNextItemWidth(120.0f);
		ImGui::DragFloat(STR_C("Ruts deep (m)##waves"), &waves.ruts, 0.005f, 0.0f, 0.3f, "%.3f");
		item_tooltip("How deep the ruts go into the ground; the terrain gets a point every metre under the field for them, so they come out as shallow wide "
		             "dips; the paint does the rest. 0: painted only");
	}
}

void TerrainTool::growPatchGrass(heightmap::surface_patch const &Patch)
{
	auto const kind{static_cast<std::uint16_t>(Patch.grass)};
	auto const most{streamer.grass_kinds()[kind].density};
	auto const sown{read_field(Patch.field).sown};
	if (sown <= 0.0 || most <= 0.f)
	{
		streamer.grass(Patch.outline, kind, false);
		return;
	}
	// the stalks sown, as a share of the most the kind has
	auto const share{std::clamp(sown / most, 0.0, 1.0)};
	glm::dvec2 low;
	glm::dvec2 high;
	Patch.bounds(low, high);
	streamer.grass_where(low, high, kind, false, [&Patch, share](double const X, double const Z) {
		double edge;
		return insideBy(Patch.outline, {X, Z}, edge) ? share : 0.0;
	});
}

void TerrainTool::paintTramlines(heightmap::surface_patch const &Patch)
{
	auto const spec{read_field(Patch.field)};
	if (spec.tramlines < 1.0)
		return;
	field_layout const layout{Patch.outline, spec.angle, spec.drift, spec.headland, spec.tramlines};
	glm::dvec2 low;
	glm::dvec2 high;
	Patch.bounds(low, high);
	// the soil in the ruts, as wide as the paint samples let it be, half of the way
	auto const soil{streamer.layer(spec.soil, 0.f, Patch.rotation)};
	auto const inRut = [&layout, &Patch](double const Width, double const Strength) {
		return [&layout, &Patch, Width, Strength](double const X, double const Z) {
			double edge;
			if (false == insideBy(Patch.outline, {X, Z}, edge) || edge < 1.0)
				return 0.0;
			return layout.rut({X, Z}, edge, Width) * Strength;
		};
	};
	streamer.paint_where(low, high, soil, inRut(0.75, 0.5));
	// thinned, not bare: from afar a darker stripe through the crop, not holes in it
	streamer.grass_where(low, high, 0, true, inRut(0.5, 0.65));
}

void TerrainTool::renderParcelOptions()
{
	parcelAnswer();
	ImGui::SeparatorText(STR_C("From data##fields"));
	ImGui::Checkbox(STR_C("A cadastral parcel (click it)##parcel"), &parcelClick);
	item_tooltip("A click on the ground takes the outline of the parcel there from the cadastre (ULDK of GUGiK), Shift+click adds the "
	             "parcel next to it or takes one away. Needs the scenery laid on the map (its origin in PUWG 1992)");
	if (false == parcelClick)
		return;
	ImGui::SetNextItemWidth(180.0f);
	ImGui::InputTextWithHint("##parcelnumber", "021903_2.0003.176/5", parcelNumber.data(), parcelNumber.size());
	ImGui::SameLine();
	if (ImGui::Button(STR_C("Fetch by the number##parcel")) && parcelNumber[0] != '\0')
		parcelFetch({}, std::string{parcelNumber.data()}, Global.shiftState);
	item_tooltip("The full number of the parcel: the district (TERYT), the precinct and the parcel; with Shift held it's added");
	for (auto const &id : parcelIds)
		ImGui::BulletText("%s", id.c_str());
	if (false == parcelStatus.empty())
		ImGui::TextWrapped("%s", parcelStatus.c_str());
}

void TerrainTool::parcelFetch(glm::dvec3 const &World, std::string const &Number, bool const Add)
{
	auto const origin{georeference::scenery_origin()};
	if (false == origin.has_value())
	{
		parcelStatus = STR("The scenery isn't laid on the map (no origin in PUWG 1992): set its origin first");
		return;
	}
	// the world x runs to the west and z to the north of the origin (north, east)
	auto const north0{origin->x};
	auto const east0{origin->y};
	parcelAdd = Add;
	parcelRequest.start(Number.empty() ? parcel::url_at(east0 - World.x, north0 + World.z) : parcel::url_of(Number));
	parcelStatus = STR_C("Asking for the parcel...");
}

void TerrainTool::parcelAnswer()
{
	parcel::found found;
	std::string error;
	std::string url;
	if (false == parcelRequest.take(found, error, url))
		return;
	if (false == error.empty())
	{
		parcelStatus = format(STR_C("No parcel: %s"), error.c_str());
		WriteLog("Editor: parcel " + url + ": " + error);
		return;
	}
	auto const origin{georeference::scenery_origin()};
	if (false == origin.has_value())
		return;
	auto const north0{origin->x};
	auto const east0{origin->y};
	auto const Add{parcelAdd};
	auto parcels{Add ? parcelsTaken : std::vector<std::vector<glm::dvec2>>{}};
	auto ids{Add ? parcelIds : std::vector<std::string>{}};
	// the one taken already is taken away again
	if (auto const known{std::ranges::find(ids, found.id)}; known != ids.end())
	{
		parcels.erase(parcels.begin() + (known - ids.begin()));
		ids.erase(known);
	}
	else
	{
		parcels.push_back(found.ring);
		ids.push_back(found.id);
	}
	std::vector<glm::dvec2> ring;
	if (parcels.size() == 1)
		ring = parcels.front();
	else if (parcels.size() > 1 && false == parcel::merge(parcels, ring))
	{
		parcelStatus = format(STR_C("%s doesn't touch the parcels taken before along a side: not added"), found.id.c_str());
		return;
	}
	parcelsTaken = std::move(parcels);
	parcelIds = std::move(ids);
	paintOutline.clear();
	for (auto const &point : ring)
	{
		glm::dvec3 const at{east0 - point.x, 0.0, point.y - north0};
		double height{0.0};
		streamer.height_at(at.x, at.z, height);
		paintOutline.emplace_back(at.x, height, at.z);
	}
	parcelStatus = parcelIds.empty() ? std::string{} : format(STR_C("%zu parcels, %zu points"), parcelIds.size(), paintOutline.size());
	WriteLog(std::format("Editor: parcel {}, {} points", found.id, found.ring.size()));
}

