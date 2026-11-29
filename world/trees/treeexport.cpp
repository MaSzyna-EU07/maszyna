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

#include <algorithm>
#include <array>
#include <cmath>
#include <filesystem>
#include <format>
#include <functional>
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
	return glm::ivec3{glm::vec3{std::lerp(from.r, to.r, Share), std::lerp(from.g, to.g, Share), std::lerp(from.b, to.b, Share)} + 0.5f};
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

// how a vertex goes in the wind, the userdata of the model the vertex shaders sway it by (tree_sway.glsl): x m it goes along a wind
// of 10 m/s, the crown bending the more the higher it is; y m its leaves and twigs flutter; z the phase of the flutter, 0..1; w 2,
// a vertex of a tree (a model without userdata reads the default of the attribute, w 1, and stays still)
glm::vec4 sway_of(vertex const &Vertex, submodel const &Model)
{
	auto const stiff{std::max(Model.stiffness, 0.2f)};
	auto const up{std::clamp(Vertex.position.y / std::max(Model.height, 1.f), 0.f, 1.f)};
	auto const bend{0.012f * Model.height * up * up / stiff};
	auto const flutter{0.05f * std::clamp(Vertex.flex, 0.f, 1.f) / stiff};
	return {bend, flutter, Vertex.phase, 2.f};
}

// the triangles of a part the filter keeps, as a submodel; nothing is written when none is kept
void write_part(std::ostream &Out, submodel const &Model, mesh_part const &Part, std::function<bool(vertex const &)> const &Keep)
{
	std::vector<std::uint32_t> indices;
	std::vector<vertex> vertices;
	std::unordered_map<std::uint32_t, std::uint32_t> renumbered;
	auto const take{[&renumbered, &vertices, &Part](std::uint32_t const Index)
	                {
		                auto const [found, added]{renumbered.try_emplace(Index, static_cast<std::uint32_t>(vertices.size()))};
		                if (added)
			                vertices.push_back(Part.vertices[Index]);
		                return found->second;
	                }};
	for (std::size_t index = 0; index + 2 < Part.indices.size(); index += 3)
	{
		if (false == Keep(Part.vertices[Part.indices[index]]))
			continue;
		auto const a{take(Part.indices[index])};
		auto const b{take(Part.indices[index + 1])};
		auto const c{take(Part.indices[index + 2])};
		indices.insert(indices.end(), {a, b, c});
	}
	if (indices.empty())
		return;
	// the back of a leaf: the same triangles the other way round, facing the other way
	if (Part.two_sided)
	{
		auto const count{static_cast<std::uint32_t>(vertices.size())};
		for (std::uint32_t index = 0; index < count; ++index)
		{
			auto back{vertices[index]};
			// foliage lit as a body keeps its normal out of the crown on the back as well; anything else faces the other way
			if (false == Part.lit_as_crown)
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
		Out << compact(sway.x, 3) << ' ' << compact(sway.y, 3) << ' ' << compact(sway.z, 2) << ' ' << compact(sway.w, 0) << '\n';
	}
	Out << "\n";
}

} // namespace

season_look look_of(species const &Species, season const Season)
{
	season_look look;
	look.first = Species.leaf_summer;
	look.last = Species.leaf_summer;
	if (Species.evergreen)
	{
		look.last = mix(Species.leaf_summer, Species.leaf_spring, Season == season::spring ? 0.6f : 0.15f);
		return look;
	}
	switch (Season)
	{
	case season::spring:
		look.leaves = Species.flower_size > 0.f ? 0.45f : 0.8f;
		look.first = Species.leaf_spring;
		look.last = mix(Species.leaf_spring, Species.leaf_summer, 0.4f);
		look.flowers = Species.flower_size > 0.f;
		break;
	case season::autumn:
		look.leaves = 0.7f;
		look.first = mix(Species.leaf_summer, Species.leaf_autumn, 0.35f);
		look.last = Species.leaf_autumn;
		look.fruits = Species.fruit_size > 0.f;
		break;
	case season::winter:
		look.leaves = Species.keeps_dry_leaves ? 0.55f : 0.f;
		look.first = glm::ivec3{150, 112, 72};
		look.last = glm::ivec3{128, 95, 62};
		break;
	case season::summer:
	default:
		look.last = mix(Species.leaf_summer, Species.leaf_spring, 0.2f);
		look.fruits = Species.fruit_size > 0.f && Species.fruit_day > 0.f && Species.fruit_day < 220.f;
		break;
	}
	return look;
}

void write_t3d(std::ostream &Out, std::vector<tree_mesh> const &Levels, species const &Species, export_settings const &Settings)
{
	Out << std::format("// {} ({}), made by the tree generator of MaSzyna\n\n", Species.name, Species.id);
	auto const look{look_of(Species, Settings.time)};
	// the height of the tree, for its sway in the wind: the highest point of its nearest level
	float height{0.f};
	if (false == Levels.empty())
		for (auto const &part : Levels.front().parts)
			for (auto const &point : part.vertices)
				height = std::max(height, point.position.y);
	for (auto const &level : Levels)
	{
		auto const index{static_cast<std::size_t>(std::max(0, level.level))};
		auto const closest{index == 0 || index > Settings.distances.size() ? 0.f : Settings.distances[index - 1]};
		auto const farthest{index < Settings.distances.size() ? Settings.distances[index] : 3000.f};
		auto const named{[&level, closest, farthest, height, &Species](std::string_view const Name, glm::ivec3 const &Colour)
		                 { return submodel{std::format("lod{}_{}", level.level, Name), Colour, closest, farthest, "none", height, Species.stiffness}; }};
		// a part with its texture, where the model is textured
		auto const mapped{[&Species, &Settings, &named](std::string_view const Name, glm::ivec3 const &Colour, std::string_view const Texture)
		                  {
			                  auto made{named(Name, Colour)};
			                  if (Settings.textured)
				                  made.map = texture_name(Species, Texture);
			                  return made;
		                  }};
		if (auto const *bark{level.find(part::bark)})
		{
			// the trunk in the colour of the bark, the branches in that of the twigs: the white birch has dark twigs
			write_part(Out, mapped("bark", Species.bark, "bark"), *bark, [](vertex const &Vertex) { return Vertex.flex <= 0.f; });
			write_part(Out, mapped("branches", twig_colour(Species), "twig"), *bark, [](vertex const &Vertex) { return Vertex.flex > 0.f; });
		}
		if (auto const *leaves{level.find(part::leaves)}; leaves != nullptr && look.leaves > 0.f)
		{
			// three shades, by how deep in the crown the leaves are, of those the time of the year leaves on (by their rank); the
				// colours of the season are in the texture
				auto const leaves_on{look.leaves};
				for (int shade = 0; shade < leaf_shades; ++shade)
				{
					write_part(Out, mapped(std::format("leaves{}", shade), darker(mix(look.first, look.last, 0.5f), shade), std::format("leaves{}", shade)), *leaves,
					           [shade, leaves_on](vertex const &Vertex) { return Vertex.rank < leaves_on && shade_of(Vertex.shade) == shade; });
				}
		}
		if (auto const *twigs{level.find(part::twigs)})
			write_part(Out, mapped("twigs", twig_colour(Species), "twig"), *twigs, [](vertex const &) { return true; });
		if (auto const *flowers{level.find(part::flowers)}; flowers != nullptr && look.flowers)
			write_part(Out, named("flowers", Species.flower), *flowers, [](vertex const &) { return true; });
		if (auto const *fruits{level.find(part::fruits)}; fruits != nullptr && look.fruits)
			write_part(Out, named("fruits", Species.fruit), *fruits, [](vertex const &) { return true; });
	}
}

bool write_textures(species const &Species, season const Season, std::string const &Folder, std::string &Error)
{
	auto const missing{[&Folder, &Species](std::string_view const Part) { return false == std::filesystem::exists(Folder + texture_name(Species, Part) + ".tga"); }};
	auto const write{[&Folder, &Species, &Error](std::string_view const Part, image const &Image) { return write_tga(Image, Folder + texture_name(Species, Part) + ".tga", Error); }};
	if (missing("bark") && false == write("bark", bark_image(Species, Species.bark, false)))
		return false;
	if (missing("twig") && false == write("twig", bark_image(Species, twig_colour(Species), true)))
		return false;
	// the leaves in the colours of the time of the year, in the three shades of the depth in the crown write_t3d() gives them
	auto const look{look_of(Species, Season)};
	for (int shade = 0; shade < leaf_shades; ++shade)
	{
		auto const part{std::format("leaves{}", shade)};
		if (missing(part) && false == write(part, leaf_atlas(Species, darker(look.first, shade), darker(look.last, shade))))
			return false;
	}
	return true;
}

} // namespace trees
