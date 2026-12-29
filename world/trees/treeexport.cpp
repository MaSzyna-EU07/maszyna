/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "world/trees/treeexport.h"
#include "world/trees/treetexture.h"
#include "world/trees/treemath.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <filesystem>
#include <format>
#include <fstream>
#include <numbers>
#include <string>
#include <unordered_map>

namespace trees
{

namespace
{

// a point of the tree as one of a model: x the other way, the height third (as editorStructure.cpp writes them)
glm::vec3 model_axes(glm::vec3 const &Point)
{
	return {-Point.x, Point.z, Point.y};
}

// a number as short as it can be written to Digits places: the models are big, and most of their numbers are short
std::string compact(float const Value, int const Digits)
{
	auto text{std::format("{:.{}f}", Value, Digits)};
	if (auto const point{text.find('.')}; point != std::string::npos)
	{
		auto const last{text.find_last_not_of('0')};
		text.erase(last == point ? point : last + 1);
	}
	if (text == "-0")
		text = "0";
	return text;
}

glm::ivec3 mix(glm::ivec3 const &From, glm::ivec3 const &To, float const Share)
{
	glm::vec3 const from{From};
	glm::vec3 const to{To};
	return glm::ivec3{glm::vec3{lerp(from.r, to.r, Share), lerp(from.g, to.g, Share), lerp(from.b, to.b, Share)} + 0.5f};
}

// the colour of the branches: given, or the bark darker and greyer
glm::ivec3 twig_colour(species const &Species)
{
	if (Species.twig != glm::ivec3{0})
		return Species.twig;
	return mix(Species.bark, glm::ivec3{78, 70, 62}, 0.6f);
}

// the leaves are drawn in three shades, deep in the crown to its outside: the light the other leaves leave them
constexpr int leaf_shades{3};

int shade_of(float const Shade)
{
	if (Shade < 0.45f)
		return 0;
	return Shade < 0.72f ? 1 : 2;
}

glm::ivec3 darker(glm::ivec3 const &Colour, int const Shade)
{
	constexpr std::array light{0.75f, 0.88f, 1.f};
	return glm::ivec3{glm::vec3{Colour} * light[static_cast<std::size_t>(std::clamp(Shade, 0, leaf_shades - 1))] + 0.5f};
}

struct submodel
{
	std::string name;
	glm::ivec3 colour{255};
	float closest{0.f};
	float farthest{0.f};
	std::string map{"none"};
	// the wind (shaders tree_sway.glsl): the height of the tree, m, and the stiffness of its species
	float height{0.f};
	float stiffness{1.f};
};

glm::vec4 sway_of(vertex const &Vertex, submodel const &Model)
{
	auto sway{trees::sway_of(Vertex.position.y, Vertex.flex, Vertex.phase, Model.height, Model.stiffness)};
	sway.w += BranchSway(Vertex.swing, Vertex.bone);
	return sway;
}

// the vertices of a part taken into a submodel: each once, numbered in the order they were taken
struct taken_vertices
{
	std::vector<vertex> vertices;
	std::unordered_map<std::uint32_t, std::uint32_t> renumbered;

	// the number the vertex Index of the Source has in the submodel, taken into it when it wasn't yet
	std::uint32_t take(std::vector<vertex> const &Source, std::uint32_t const Index)
	{
		auto const [found, added]{renumbered.try_emplace(Index, static_cast<std::uint32_t>(vertices.size()))};
		if (added)
			vertices.push_back(Source[Index]);
		return found->second;
	}
};

// the triangles of a part the filter keeps, as a submodel; nothing is written when none is kept
template <class Filter_>
void write_part(std::ostream &Out, submodel const &Model, mesh_part const &Part, Filter_ const &Keep)
{
	std::vector<std::uint32_t> indices;
	taken_vertices taken;
	for (std::size_t index = 0; index + 2 < Part.indices.size(); index += 3)
	{
		if (false == Keep(Part.vertices[Part.indices[index]]))
			continue;
		auto const a{taken.take(Part.vertices, Part.indices[index])};
		auto const b{taken.take(Part.vertices, Part.indices[index + 1])};
		auto const c{taken.take(Part.vertices, Part.indices[index + 2])};
		indices.insert(indices.end(), {a, b, c});
	}
	auto &vertices{taken.vertices};
	if (indices.empty())
		return;
	// the back of a petal: the same triangles the other way round, facing the other way. the foliage lit as a body has the same
	// normals on its back, so it's written once and drawn without its faces culled (seen_from_both_sides())
	if (Part.two_sided && (false == Part.lit_as_crown))
	{
		auto const count{static_cast<std::uint32_t>(vertices.size())};
		for (std::uint32_t index = 0; index < count; ++index)
		{
			auto back{vertices[index]};
			back.normal = -back.normal;
			back.position -= vertices[index].normal * 0.0005f;
			vertices.push_back(back);
		}
		auto const triangles{indices.size()};
		for (std::size_t index = 0; index < triangles; index += 3)
			indices.insert(indices.end(), {indices[index] + count, indices[index + 2] + count, indices[index + 1] + count});
	}
	auto const &colour{Model.colour};
	Out << std::format("Parent: none\nType: Mesh\nName: {}\nAnim: false\nAmbient: {} {} {}\nDiffuse: {} {} {}\n", Model.name, colour.r, colour.g, colour.b, colour.r, colour.g, colour.b)
	    << "Specular: 0 0 0\nSelfIllum: false\nWire: false\nWireSize: 1\nOpacity: 1\n" << std::format("Map: {}\n", Model.map)
	    << std::format("MaxDistance: {}\nMinDistance: {}\n", Model.farthest, Model.closest) << "Transform:\n 1 0 0 0\n 0 1 0 0\n 0 0 1 0\n 0 0 0 1\n\n"
	    << "UserData: true\n"
	    << "NumIndices: " << indices.size() << "\n";
	for (std::size_t index = 0; index < indices.size(); index += 3)
		Out << std::format("{} {} {}\n", indices[index], indices[index + 1], indices[index + 2]);
	Out << "NumVerts: " << vertices.size() << "\n";
	for (auto const &point : vertices)
	{
		auto const position{model_axes(point.position)};
		auto const normal{model_axes(point.normal)};
		auto const tangent{model_axes(glm::vec3{point.tangent})};
		Out << compact(position.x, 3) << ' ' << compact(position.y, 3) << ' ' << compact(position.z, 3) << ' ' << compact(normal.x, 2) << ' ' << compact(normal.y, 2) << ' ' << compact(normal.z, 2)
		    << ' ' << compact(point.uv.x, 3) << ' ' << compact(point.uv.y, 3) << ' ' << compact(tangent.x, 2) << ' ' << compact(tangent.y, 2) << ' ' << compact(tangent.z, 2) << ' '
		    << compact(point.tangent.w, 0) << '\n';
	}
	for (auto const &point : vertices)
	{
		auto const sway{sway_of(point, Model)};
		Out << compact(sway.x, 3) << ' ' << compact(sway.y, 3) << ' ' << compact(sway.z, 2) << ' ' << compact(sway.w, 3) << '\n';
	}
	Out << "\n";
}

} // namespace

glm::vec4 sway_of(float const Up, float const Flex, float const Phase, float const Height, float const Stiffness)
{
	// w 2 as the models of the generator always had it; nothing reads it any more: what sways is told by the model drawn
	// (TModel3d::sways(), gl::model_ubs::swaying), not by a mark in the vertices, which the userdata of other geometry met
	auto const stiff{std::max(Stiffness, 0.2f)};
	auto const up{std::clamp(Up / std::max(Height, 1.f), 0.f, 1.f)};
	auto const bend{0.012f * Height * up * up / stiff};
	auto const flutter{0.05f * std::clamp(Flex, 0.f, 1.f) / stiff};
	return {bend, flutter, Phase, 2.f};
}

float BranchSway(float const swing, int const bone)
{
	if (swing <= 0.f)
		return 0.f;
	auto const phase{std::fmod(static_cast<float>(bone) * 0.618034f, 1.f)};
	return std::round(std::min(swing, 0.5f) * 100.f) + std::min(phase, 0.97f);
}

glm::vec2 BranchOf(float const w)
{
	auto const coded{std::max(w - 2.f, 0.f)};
	auto const centimetres{std::floor(coded)};
	return {centimetres * 0.01f, coded - centimetres};
}

float sway_reach(glm::vec4 const &Userdata)
{
	// for the vertices of a tree only (TModel3d::sways()), as tree_sway.glsl
	if (Userdata.x + Userdata.y <= 0.f)
		return 0.f;
	// the bend at its most along the wind and the flutter at its most across it, and the swing of the branch at its most, as if they
	// all went the same way
	return std::max(Userdata.x, 0.f) * sway_bend_most + std::max(Userdata.y, 0.f) * sway_flutter_most + BranchOf(Userdata.w).x * sway_bend_most;
}

glm::vec3 sway_shift(glm::vec4 const &Userdata, glm::vec3 const &Wind, float const Time, glm::vec2 const &Place, float const Gust)
{
	// tree_sway.glsl, line by line
	if (Userdata.x + Userdata.y <= 0.f)
		return glm::vec3{0.f};
	auto const speed{glm::length(Wind)};
	if (speed < 0.05f)
		return glm::vec3{0.f};
	auto const along{Wind / speed};
	constexpr float turn{2.f * std::numbers::pi_v<float> / 64.f};
	auto const apart{glm::dot(Place, glm::vec2{17.f, 23.f} * turn) + 1.7f * std::sin(glm::dot(Place, glm::vec2{-29.f, 13.f} * turn))};
	auto const pace{glm::dot(Place, glm::vec2{11.f, -31.f} * turn)};
	auto const strength{std::min(speed * speed / 100.f, sway_bend_most)};
	auto const infield{Gust >= 0.f};
	auto const gust{infield ? 0.3f + 0.7f * Gust : 0.8f + 0.2f * std::sin(Time * 0.31f + apart)};
	auto const swing{std::sin(Time * 1.4f + apart + 0.9f * std::sin(Time * 0.23f + pace))};
	auto shift{along * (Userdata.x * strength * gust * (0.6f + 0.4f * swing))};
	auto const side{glm::cross(glm::vec3{0.f, 1.f, 0.f}, along)};
	auto flutter{Userdata.y * std::min(speed / 8.f, sway_flutter_most) * std::sin(Time * 7.f + 18.849556f * Userdata.z + apart)};
	if (infield)
		flutter *= gust;
	shift += (side * 0.6f + glm::vec3{0.f, 0.8f, 0.f}) * flutter;
	// a branch swings on its own (treegenx.detail), faster than the crown, each in its own phase
	auto const branch{BranchOf(Userdata.w)};
	shift += (along * 0.7f + side * 0.4f + glm::vec3{0.f, 0.25f, 0.f})
	         * (branch.x * strength * gust * std::sin(Time * 3.1f + 6.2831853f * branch.y + apart));
	return shift;
}

bool seen_from_both_sides(std::string_view const Submodel)
{
	// lod<level>_leaves<shade>, lod<level>_leaves<shade>_near and lod<level>_twigs, as writeLevel() names them
	if (false == Submodel.starts_with("lod"))
		return false;
	auto const separator{Submodel.find('_')};
	if (separator == std::string_view::npos)
		return false;
	auto const part{Submodel.substr(separator + 1)};
	return part.starts_with("leaves") || (part == "twigs");
}

namespace
{

// the spring of a tree in more detail: as far on as its species is at the beginning of May, by the days its buds break and its leaves
// are full: the willow green already, the birch half out, the oak and the robinia hardly budding; the leaves the fresher the younger
void detailedSpring(season_look &look, species const &Species)
{
	constexpr float day{125.f};
	auto const out{std::clamp((day - Species.bud_day) / std::max(Species.full_leaf_day - Species.bud_day, 1.f), 0.f, 1.f)};
	look.leaves *= std::max(0.2f, out);
	look.last = mix(Species.leaf_spring, Species.leaf_summer, 0.4f * out);
}

// the autumn of a tree in more detail: as far on as its species is in the middle of October, by the days its leaves colour and fall:
// the oak green still, the maple red, the birch yellow and half bare
void detailedAutumn(season_look &look, species const &Species)
{
	constexpr float day{290.f};
	auto const on{std::clamp((day - Species.colour_day) / std::max(Species.fall_day - Species.colour_day, 1.f), 0.f, 1.f)};
	look.leaves = 1.f - 0.6f * on;
	look.first = mix(Species.leaf_summer, Species.leaf_autumn, 0.15f + 0.5f * on);
	look.last = mix(Species.leaf_summer, Species.leaf_autumn, 0.5f + 0.5f * on);
}

// the green of a species in more detail drawn further from the green of the others, so the light willow, the dark alder and the bluish
// pine are told apart from afar as they are in a real wood rather than merging into one green
glm::ivec3 apart(glm::ivec3 const &Colour)
{
	glm::vec3 const common{66.f, 97.f, 46.f}; // about the mean of the summer greens of the species built in
	auto const spread{common + 1.7f * (glm::vec3{Colour} - common)};
	// a dark green no darker than a little below its own: the dense needles and leaves shade each other into black otherwise
	return glm::ivec3{glm::clamp(glm::round(glm::max(spread, 0.85f * glm::vec3{Colour})), glm::vec3{16.f}, glm::vec3{255.f})};
}

// the needles of a conifer in more detail no darker than about the green of the pine: the summer green of the spruce, drawn in
// clusters as dense as they are, leaves it a black shape against the sky, where a real one is a dark green lit on its sunny side
glm::ivec3 needles(glm::ivec3 const &Colour)
{
	auto const colour{glm::vec3{Colour}};
	auto const light{glm::dot(colour, glm::vec3{0.3f, 0.59f, 0.11f})};
	return glm::ivec3{glm::min(glm::round(colour * std::max(1.f, 85.f / std::max(light, 1.f))), glm::vec3{255.f})};
}

} // namespace

season_look look_of(species const &Species, season const Season, bool const detailed)
{
	using enum season;
	season_look look;
	look.first = Species.leaf_summer;
	look.last = Species.leaf_summer;
	if (Species.evergreen)
	{
		look.last = mix(Species.leaf_summer, Species.leaf_spring, Season == spring ? 0.6f : 0.15f);
		if (detailed)
		{
			look.first = needles(apart(look.first));
			look.last = needles(apart(look.last));
		}
		return look;
	}
	switch (Season)
	{
	case spring:
		look.leaves = Species.flower_size > 0.f ? 0.45f : 0.8f;
		look.first = Species.leaf_spring;
		look.last = mix(Species.leaf_spring, Species.leaf_summer, 0.4f);
		look.flowers = Species.flower_size > 0.f;
		if (detailed)
			detailedSpring(look, Species);
		break;
	case autumn:
		look.leaves = 0.7f;
		look.first = mix(Species.leaf_summer, Species.leaf_autumn, 0.35f);
		look.last = Species.leaf_autumn;
		look.fruits = Species.fruit_size > 0.f;
		if (detailed)
			detailedAutumn(look, Species);
		break;
	case winter:
		look.leaves = Species.keeps_dry_leaves ? 0.55f : 0.f;
		look.first = glm::ivec3{150, 112, 72};
		look.last = glm::ivec3{128, 95, 62};
		break;
	case summer:
	default:
		look.last = mix(Species.leaf_summer, Species.leaf_spring, 0.2f);
		look.fruits = Species.fruit_size > 0.f && Species.fruit_day > 0.f && Species.fruit_day < 220.f;
		if (detailed)
		{
			look.first = apart(look.first);
			look.last = apart(look.last);
		}
		break;
	}
	return look;
}

namespace
{

// what the submodels of a level of detail share: the level in their names, the distances they're drawn between, the sway of the
// tree, and whether they get the textures of the species
struct level_submodels
{
	int level{0};
	float closest{0.f};
	float farthest{0.f};
	float height{0.f};
	float stiffness{1.f};
	bool textured{false};

	submodel named(std::string_view const Name, glm::ivec3 const &Colour) const
	{
		return submodel{std::format("lod{}_{}", level, Name), Colour, closest, farthest, "none", height, stiffness};
	}

	// a part with its texture, where the model is textured
	submodel mapped(species const &Species, std::string_view const Name, glm::ivec3 const &Colour, std::string_view const Texture) const
	{
		auto made{named(Name, Colour)};
		if (textured)
			made.map = texture_name(Species, Texture);
		return made;
	}
};

// the height of the tree, for its sway in the wind: the highest point of its nearest level
float tallest(std::vector<tree_mesh> const &Levels)
{
	float height{0.f};
	if (false == Levels.empty())
		for (auto const &part : Levels.front().parts)
			for (auto const &point : part.vertices)
				height = std::max(height, point.position.y);
	return height;
}

void writeLeaves(std::ostream &Out, level_submodels const &Submodels, mesh_part const &Leaves, species const &Species, season_look const &Look, std::string_view const suffix = "")
{
	// three shades, by how deep in the crown the leaves are, of those the time of the year leaves on (by their rank); the
	// colours of the season are in the texture
	auto const leavesOn{Look.leaves};
	for (int shade = 0; shade < leaf_shades; ++shade)
	{
		write_part(Out, Submodels.mapped(Species, std::format("leaves{}{}", shade, suffix), darker(mix(Look.first, Look.last, 0.5f), shade), std::format("leaves{}", shade)), Leaves,
		           [shade, leavesOn](vertex const &Vertex) { return Vertex.rank < leavesOn && shade_of(Vertex.shade) == shade; });
	}
}

// the submodels of a level of detail, drawn between the distances of the settings for it
void writeLevel(std::ostream &Out, tree_mesh const &Level, species const &Species, export_settings const &Settings, season_look const &Look, float const Height)
{
	auto const index{static_cast<std::size_t>(std::max(0, Level.level))};
	auto const closest{index == 0 || index > Settings.distances.size() ? 0.f : Settings.distances[index - 1]};
	auto const farthest{index < Settings.distances.size() ? Settings.distances[index] : 3000.f};
	level_submodels const submodels{Level.level, closest, farthest, Height, Species.stiffness, Settings.textured};
	if (auto const *bark{Level.find(part::bark)})
	{
		// the trunk in the colour of the bark, the branches in that of the twigs: the white birch has dark twigs
		write_part(Out, submodels.mapped(Species, "bark", Species.bark, "bark"), *bark, [](vertex const &Vertex) { return Vertex.flex <= 0.f; });
		write_part(Out, submodels.mapped(Species, "branches", twig_colour(Species), "twig"), *bark, [](vertex const &Vertex) { return Vertex.flex > 0.f; });
	}
	auto const *shaped{Level.find(part::shapedLeaves)};
	if (auto const *leaves{Level.find(part::leaves)}; leaves != nullptr && Look.leaves > 0.f)
	{
		// with the leaves in their outline (treegenx.detail) near by, these from where they end
		auto beyond{submodels};
		if (shaped != nullptr)
			beyond.closest = std::min(shaped_leaves_end, farthest);
		writeLeaves(Out, beyond, *leaves, Species, Look);
	}
	if (shaped != nullptr && Look.leaves > 0.f)
	{
		auto nearBy{submodels};
		nearBy.farthest = std::min(shaped_leaves_end, farthest);
		writeLeaves(Out, nearBy, *shaped, Species, Look, "_near");
	}
	if (auto const *twigs{Level.find(part::twigs)})
		write_part(Out, submodels.mapped(Species, "twigs", twig_colour(Species), "twig"), *twigs, [](vertex const &) { return true; });
	if (auto const *flowers{Level.find(part::flowers)}; flowers != nullptr && Look.flowers)
		write_part(Out, submodels.named("flowers", Species.flower), *flowers, [](vertex const &) { return true; });
	if (auto const *fruits{Level.find(part::fruits)}; fruits != nullptr && Look.fruits)
		write_part(Out, submodels.named("fruits", Species.fruit), *fruits, [](vertex const &) { return true; });
}

// the material which lays the relief on the bark (treegenx.detail), where it isn't there yet: found before the texture of the same
// name, beside the model (material_manager::find_on_disk()). written aside and renamed, so a material half written is never read
bool writeBarkMaterial(species const &Species, std::string const &Folder, std::string &Error)
{
	std::filesystem::path const material{Folder + texture_name(Species, "bark") + ".mat"};
	std::error_code error;
	if (std::filesystem::exists(material, error))
		return true;
	auto const part{std::filesystem::path{material}.concat(".part")};
	{
		std::ofstream out{part, std::ios::binary | std::ios::trunc};
		// no reflection: the shader takes it from the alpha of the normals, which the map hasn't, and the bark would mirror the sky
		out << std::format("shader: normalmap\ntexture_diffuse: {}\ntexture_normalmap: {}\nparam_reflection: 0\n", texture_name(Species, "bark"), texture_name(Species, "bark_normal"));
		if (false == out.good())
		{
			Error = std::format("can't write {}", part.string());
			return false;
		}
	}
	std::filesystem::rename(part, material, error);
	if (error)
	{
		Error = std::format("can't put {} in place: {}", material.string(), error.message());
		return false;
	}
	return true;
}

} // namespace

void write_t3d(std::ostream &Out, std::vector<tree_mesh> const &Levels, species const &Species, export_settings const &Settings)
{
	Out << std::format("// {} ({}), made by the tree generator of MaSzyna\n\n", Species.name, Species.id);
	auto const look{look_of(Species, Settings.time, Settings.detailed)};
	auto const height{tallest(Levels)};
	for (auto const &level : Levels)
		writeLevel(Out, level, Species, Settings, look, height);
}

bool write_textures(species const &Species, season const Season, std::string const &Folder, std::string &Error, bool const detailed)
{
	// a path the system can't tell of (a name it refuses, a folder it won't look into) is a texture missing, to be written and to
	// fail there with its reason: nothing is thrown
	auto const missing{[&Folder, &Species](std::string_view const Part)
	                   {
		                   std::error_code error;
		                   return false == std::filesystem::exists(Folder + texture_name(Species, Part) + ".tga", error);
	                   }};
	auto const write{[&Folder, &Species, &Error](std::string_view const Part, image const &Image) { return write_tga(Image, Folder + texture_name(Species, Part) + ".tga", Error); }};
	if (missing("bark") && false == write("bark", bark_image(Species, Species.bark, false)))
		return false;
	if (missing("twig") && false == write("twig", bark_image(Species, twig_colour(Species), true)))
		return false;
	if (detailed && missing("bark_normal") && false == write("bark_normal", BarkNormals(Species)))
		return false;
	if (detailed && false == writeBarkMaterial(Species, Folder, Error))
		return false;
	// the leaves in the colours of the time of the year, in the three shades of the depth in the crown write_t3d() gives them
	auto const look{look_of(Species, Season, detailed)};
	for (int shade = 0; shade < leaf_shades; ++shade)
	{
		auto const part{std::format("leaves{}", shade)};
		if (missing(part) && false == write(part, leaf_atlas(Species, darker(look.first, shade), darker(look.last, shade))))
			return false;
	}
	return true;
}

} // namespace trees
