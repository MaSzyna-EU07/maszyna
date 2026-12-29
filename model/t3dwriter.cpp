/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "model/t3dwriter.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <format>
#include <fstream>
#include <map>
#include <numbers>
#include <random>
#include <stdexcept>
#include <string_view>
#include <system_error>
#include <tuple>

namespace t3d
{

namespace
{

glm::dvec3 const up{0.0, 1.0, 0.0};

// a token of the text: the parser splits at white space and ';', and a backslash of a path is read as a slash anyway
std::string tokenOf(std::string_view Text)
{
	std::string token{Text};
	std::ranges::replace_if(token, [](char const Letter) { return Letter == ' ' || Letter == '\t' || Letter == '\n' || Letter == '\r' || Letter == ';'; }, '_');
	std::ranges::replace(token, '\\', '/');
	return token;
}

// a number of the text: four places, and no "-0.0000" for what rounds to nothing. A value that isn't finite has no
// place in a model: the loader would read "nan" or "inf" as something else without a word
std::string number(double const Value)
{
	if (false == std::isfinite(Value))
	{
		throw std::invalid_argument("t3d: a value isn't finite");
	}
	return std::format("{:.4f}", std::abs(Value) < 0.00005 ? 0.0 : Value);
}

// the text of a part, or the error saying which part has a value that isn't finite
template <typename Make> std::string partText(std::string_view const Name, Make const &Text)
{
	try
	{
		return Text();
	}
	catch (std::invalid_argument const &)
	{
		throw std::invalid_argument(std::format(R"(t3d: a value of "{}" isn't finite)", Name));
	}
}

// a word of an include line: not empty, no spaces, not the keyword ending it
bool isWord(std::string const &Text)
{
	return false == Text.empty() && Text != "end" && std::ranges::none_of(Text, [](char const Letter) { return std::isspace(static_cast<unsigned char>(Letter)) != 0; });
}

// a point of the scenery as one of the model: x the other way, the height third
glm::dvec3 modelAxes(glm::dvec3 const &Point)
{
	return {-Point.x, Point.z, Point.y};
}

glm::dvec3 normalOf(glm::dvec3 const &A, glm::dvec3 const &B, glm::dvec3 const &C)
{
	auto const normal{glm::cross(B - A, C - A)};
	return glm::length(normal) > 1e-12 ? glm::normalize(normal) : up;
}

// the place of a point for the image: a face lying flat is mapped by its plan, a standing one by the way it runs and the height
glm::vec2 uvOf(glm::dvec3 const &Point, glm::dvec3 const &Normal, double const Tile)
{
	if (std::abs(Normal.y) > 0.7)
	{
		return {static_cast<float>(Point.x / Tile), static_cast<float>(Point.z / Tile)};
	}
	glm::dvec2 const along{glm::normalize(glm::dvec2{-Normal.z, Normal.x})};
	return {static_cast<float>((Point.x * along.x + Point.z * along.y) / Tile), static_cast<float>(Point.y / Tile)};
}

// the normals of the points of the part, averaged over the triangles meeting at a point when the part is smooth
std::vector<glm::dvec3> normalsOf(MeshPart const &Part)
{
	if (false == Part.smooth)
	{
		return Part.normals;
	}
	using key = std::tuple<long long, long long, long long>;
	auto const keyOf = [](glm::dvec3 const &Point) { return key{std::llround(Point.x * 1000.0), std::llround(Point.y * 1000.0), std::llround(Point.z * 1000.0)}; };
	std::map<key, glm::dvec3> sums;
	for (std::size_t i = 0; i < Part.points.size(); ++i)
	{
		sums[keyOf(Part.points[i])] += Part.normals[i];
	}
	std::vector<glm::dvec3> normals{Part.normals};
	for (std::size_t i = 0; i < Part.points.size(); ++i)
	{
		if (auto const sum{sums[keyOf(Part.points[i])]}; glm::length(sum) > 1e-9)
		{
			normals[i] = glm::normalize(sum);
		}
	}
	return normals;
}

std::string selfIllumText(double const Level)
{
	if (Level < 0.0)
	{
		return "false";
	}
	if (Level >= 1.0)
	{
		return "true";
	}
	return number(Level);
}

std::string colourText(glm::ivec3 const &Colour)
{
	return std::format("{} {} {}", Colour.r, Colour.g, Colour.b);
}

std::string transformText(glm::dmat4 const &Transform)
{
	// a row of the text is a column of the matrix: the last one the place
	std::string text{"Transform:\n"};
	for (int column = 0; column < 4; ++column)
	{
		text += std::format(" {} {} {} {}\n", number(Transform[column][0]), number(Transform[column][1]), number(Transform[column][2]), number(Transform[column][3]));
	}
	return text;
}

// the transform of a light in the axes of the models: it shines along its -z
glm::dmat4 lightTransform(SpotLight const &Light, glm::dvec3 const &Origin)
{
	auto const shine{glm::normalize(modelAxes(Light.direction))};
	auto const zAxis{-shine};
	glm::dvec3 const hint{std::abs(zAxis.y) < 0.999 ? glm::dvec3{0.0, 1.0, 0.0} : glm::dvec3{0.0, 0.0, 1.0}};
	auto const xAxis{glm::normalize(glm::cross(hint, zAxis))};
	auto const yAxis{glm::cross(zAxis, xAxis)};
	glm::dmat4 transform{1.0};
	transform[0] = glm::dvec4{xAxis, 0.0};
	transform[1] = glm::dvec4{yAxis, 0.0};
	transform[2] = glm::dvec4{zAxis, 0.0};
	transform[3] = glm::dvec4{modelAxes(Light.position - Origin), 1.0};
	return transform;
}

// the transform of a part placed by its frame, in the axes of the models
glm::dmat4 frameTransform(Frame const &Placed, glm::dvec3 const &Origin)
{
	auto const x{glm::normalize(modelAxes(Placed.along))};
	auto z{modelAxes(Placed.up)};
	z = glm::normalize(z - x * glm::dot(z, x));
	glm::dmat4 transform{1.0};
	transform[0] = glm::dvec4{x, 0.0};
	transform[1] = glm::dvec4{glm::cross(z, x), 0.0};
	transform[2] = glm::dvec4{z, 0.0};
	transform[3] = glm::dvec4{modelAxes(Placed.position - Origin), 1.0};
	return transform;
}

std::string meshText(MeshPart const &Part, std::string_view Parent, glm::dvec3 const &Origin)
{
	if (Part.frame.has_value() && false == Part.points.empty())
	{
		throw std::invalid_argument(std::format(R"(t3d: the placed part "{}" holds points of its own)", Part.name));
	}
	std::string text{std::format("Parent: {}\nType: Mesh\nName: {}\nAnim: false\n", Parent, Part.name)};
	text += std::format("Ambient: {0}\nDiffuse: {0}\nSpecular: 0 0 0\nSelfIllum: {1}\n", colourText(Part.colour), selfIllumText(Part.selfIllum));
	text += std::format("Wire: false\nWireSize: 1\nOpacity: 1\nMap: {}\n", Part.material.empty() ? std::string{"none"} : Part.material);
	text += std::format("MaxDistance: {}\nMinDistance: {}\n", number(Part.maxDistance), number(Part.minDistance));
	text += transformText(Part.frame.has_value() ? frameTransform(*Part.frame, Origin) : glm::dmat4{1.0});
	text += std::format("NumVerts: {}\n", Part.points.size());
	auto const normals{normalsOf(Part)};
	for (std::size_t i = 0; i < Part.points.size(); ++i)
	{
		if (i % 3 == 0)
		{
			text += "-1\n"; // the normals of the three points follow, not a smoothing group
		}
		auto const point{modelAxes(Part.points[i] - Origin)};
		auto const normal{modelAxes(normals[i])};
		text += std::format("{} {} {}  {} {} {}  {} {}\n", number(point.x), number(point.y), number(point.z), number(normal.x), number(normal.y), number(normal.z), number(Part.uvs[i].x),
		                    number(Part.uvs[i].y));
	}
	return text;
}

std::string lightText(SpotLight const &Light, glm::dvec3 const &Origin)
{
	std::string text{std::format("Parent: {}\nType: FreeSpotLight\nName: {}\nAnim: false\n", Light.parent, Light.name)};
	text += std::format("Diffuse: {} {} {}\nSelfIllum: true\n", number(Light.colour.r), number(Light.colour.g), number(Light.colour.b));
	text += std::format("NearAttenStart: 0\nNearAttenEnd: 0\nUseNearAtten: false\nFarAttenDecayType: 1\nFarDecayRadius: {}\n", number(Light.farDecayRadius));
	text += std::format("FalloffAngle: {}\nHotspotAngle: {}\nHotspotPower: {}\nLightOnly: {}\n", number(Light.falloffAngle), number(Light.hotspotAngle), number(Light.hotspotPower), Light.lightOnly ? "true" : "false");
	if (false == Light.castShadows)
	{
		text += "CastShadows: false\n";
	}
	text += std::format("MaxDistance: {}\nMinDistance: {}\n", number(Light.maxDistance), number(Light.minDistance));
	auto transform{lightTransform(Light, Origin)};
	if (Light.within.has_value())
	{
		transform = glm::inverse(frameTransform(*Light.within, Origin)) * transform;
	}
	text += transformText(transform);
	return text;
}

// v' of v turned the way From turns into To (both unit), about the axis square to them
glm::dvec3 carried(glm::dvec3 const &Vector, glm::dvec3 const &From, glm::dvec3 const &To)
{
	auto axis{glm::cross(From, To)};
	auto const sine{glm::length(axis)};
	if (sine < 1e-12)
	{
		return Vector;
	}
	axis /= sine;
	auto const cosine{glm::dot(From, To)};
	return Vector * cosine + glm::cross(axis, Vector) * sine + axis * glm::dot(axis, Vector) * (1.0 - cosine);
}

// the ring of a tube round Centre: the circle square to Way through the points Across and Other span, moved along Way
// onto the plane square to Plane (Way itself at an end, halfway between the pieces at a bend)
std::vector<glm::dvec3> tubeRing(glm::dvec3 const &Centre, glm::dvec3 const &Way, glm::dvec3 const &Across, glm::dvec3 const &Plane, double const Radius, int const Segments)
{
	auto const other{glm::cross(Way, Across)};
	std::vector<glm::dvec3> ring;
	ring.reserve(static_cast<std::size_t>(Segments));
	for (int i = 0; i < Segments; ++i)
	{
		auto const angle{2.0 * std::numbers::pi * i / Segments};
		auto const radial{(Across * std::cos(angle) + other * std::sin(angle)) * Radius};
		ring.push_back(Centre + radial - Way * (glm::dot(radial, Plane) / glm::dot(Way, Plane)));
	}
	return ring;
}

} // namespace

MeshPart &Model::Mesh(std::string_view Name, std::string_view Parent, std::string_view Material, glm::ivec3 const &Colour)
{
	auto const name{tokenOf(Name)};
	if (name.empty())
	{
		throw std::invalid_argument("t3d: a mesh without a name");
	}
	auto const parent{tokenOf(Parent)};
	auto const material{tokenOf(Material)};
	if (auto const found{std::ranges::find(meshList, name, &MeshPart::name)}; found != meshList.end())
	{
		// the same mesh asked for again; made with something else, it would come out of the text other than asked
		if (found->parent != parent || found->material != material || found->colour != Colour)
		{
			throw std::invalid_argument(std::format(R"(t3d: the mesh "{}" is made already under "{}" of "{}" coloured {} {} {})", name, found->parent, found->material, found->colour.r, found->colour.g, found->colour.b));
		}
		return *found;
	}
	if (false == parent.empty() && false == hasMesh(parent))
	{
		throw std::invalid_argument(std::format(R"(t3d: the parent "{}" of the mesh "{}" isn't made yet)", parent, name));
	}
	auto &made{meshList.emplace_back()};
	made.name = name;
	made.parent = parent;
	made.material = material;
	made.colour = Colour;
	return made;
}

void Model::Light(SpotLight const &Spot)
{
	auto light{Spot};
	light.name = tokenOf(Spot.name);
	light.parent = tokenOf(Spot.parent);
	if (light.name.empty() || (false == hasMesh(light.parent) && false == brought(light.parent)))
	{
		throw std::invalid_argument(std::format(R"(t3d: the light "{}" needs a name and a mesh made before to be under, not "{}")", light.name, light.parent));
	}
	lightList.push_back(std::move(light));
}

void Model::Include(Inclusion const &Taken)
{
	auto taken{Taken};
	taken.parent = tokenOf(Taken.parent);
	if (false == isWord(taken.file) || false == hasMesh(taken.parent) || false == std::ranges::all_of(taken.args, isWord))
	{
		throw std::invalid_argument(std::format(R"(t3d: the model "{}" taken in needs a file, a mesh made before to be under, not "{}", and words for its parameters)", taken.file, taken.parent));
	}
	inclusionList.push_back(std::move(taken));
}

bool Model::brought(std::string_view Name) const
{
	return std::ranges::any_of(inclusionList, [&Name](Inclusion const &Taken) { return std::ranges::find(Taken.parts, Name) != Taken.parts.end(); });
}

bool Model::hasMesh(std::string_view Name) const
{
	return std::ranges::find(meshList, Name, &MeshPart::name) != meshList.end();
}

bool Model::hasChildren(std::string_view Name) const
{
	return std::ranges::find(meshList, Name, &MeshPart::parent) != meshList.end() || std::ranges::find(lightList, Name, &SpotLight::parent) != lightList.end()
	    || std::ranges::find(inclusionList, Name, &Inclusion::parent) != inclusionList.end();
}

std::size_t Model::Triangles() const
{
	std::size_t count{0};
	for (auto const &part : meshList)
	{
		count += part.points.size() / 3;
	}
	return count;
}

std::string Model::Text(glm::dvec3 const &Origin) const
{
	std::string text{"// made by the editor of the simulator: the meshes, each under its parent, then the lights\n"};
	for (auto const &part : meshList)
	{
		// a part with nothing in it and nothing under it is left out
		if (part.points.empty() && false == hasChildren(part.name))
		{
			continue;
		}
		// a part without a parent is a root of the model: the loader keeps any number of them in its main chain
		// (TModel3d::AddTo), so no part is put under another it wasn't made under, which may be left out
		text += partText(part.name, [&part, &Origin] { return meshText(part, part.parent.empty() ? std::string{"none"} : part.parent, Origin); });
		text += "\n";
	}
	for (auto const &taken : inclusionList)
	{
		text += std::format("include {} {}", taken.file, taken.parent);
		for (auto const &arg : taken.args)
		{
			text += " " + arg;
		}
		text += " end\n\n";
	}
	for (auto const &light : lightList)
	{
		text += partText(light.name, [&light, &Origin] { return lightText(light, Origin); });
		text += "\n";
	}
	return text;
}

bool Model::Write(std::filesystem::path const &Path, glm::dvec3 const &Origin) const
{
	std::string text;
	try
	{
		text = Text(Origin);
	}
	catch (std::invalid_argument const &)
	{
		// a model with a value that isn't finite isn't written: what was there stays
		return false;
	}
	if (Path.has_parent_path())
	{
		std::error_code error;
		std::filesystem::create_directories(Path.parent_path(), error);
		if (error)
		{
			return false;
		}
	}
	// written whole under a name of its own first, then put in place: a model being read (by the game, while another
	// instance writes it) is never seen half written, and a write that fails leaves what was there. Windows doesn't
	// replace a file somebody holds open, so there the write fails
	auto temporary{Path};
	temporary += std::format(".{:08x}.tmp", std::random_device{}());
	{
		std::ofstream file{temporary, std::ios::binary};
		file << text;
		// closed before the check: the last block is written only now, and a full disk shows up here
		file.close();
		if (file.fail())
		{
			std::error_code ignored;
			std::filesystem::remove(temporary, ignored);
			return false;
		}
	}
	std::error_code error;
	std::filesystem::rename(temporary, Path, error);
	if (error)
	{
		std::error_code ignored;
		std::filesystem::remove(temporary, ignored);
		return false;
	}
	return true;
}

void Builder::vertex(glm::dvec3 const &Point, glm::dvec3 const &Normal, glm::vec2 const &Uv) const
{
	into->points.push_back(Point);
	into->normals.push_back(Normal);
	into->uvs.push_back(Uv);
}

void Builder::Triangle(glm::dvec3 const &A, glm::dvec3 const &B, glm::dvec3 const &C, glm::dvec3 const &Away) const
{
	if (glm::length(glm::cross(B - A, C - A)) < 1e-9)
	{
		return;
	}
	auto const facing{glm::dot(normalOf(A, B, C), Away) >= 0.0};
	std::array<glm::dvec3, 3> const corners{A, facing ? B : C, facing ? C : B};
	auto const normal{normalOf(corners[0], corners[1], corners[2])};
	for (auto const &corner : corners)
	{
		vertex(corner, normal, uvOf(corner, normal, tile));
	}
}

void Builder::Quad(glm::dvec3 const &A, glm::dvec3 const &B, glm::dvec3 const &C, glm::dvec3 const &D, glm::dvec3 const &Away) const
{
	Triangle(A, B, C, Away);
	Triangle(A, C, D, Away);
}

void Builder::Solid(std::array<glm::dvec3, 8> const &Corners) const
{
	glm::dvec3 middle{0.0};
	for (auto const &corner : Corners)
	{
		middle += corner * 0.125;
	}
	auto const face = [this, &Corners, &middle](int const A, int const B, int const C, int const D)
	{
		auto const centre{(Corners[A] + Corners[B] + Corners[C] + Corners[D]) * 0.25};
		Quad(Corners[A], Corners[B], Corners[C], Corners[D], centre - middle);
	};
	face(0, 1, 2, 3);
	face(4, 5, 6, 7);
	for (int i = 0; i < 4; ++i)
	{
		face(i, (i + 1) % 4, 4 + (i + 1) % 4, 4 + i);
	}
}

void Builder::Bar(glm::dvec3 const &From, glm::dvec3 const &To, double const Width, double const Height) const
{
	auto const axis{To - From};
	if (glm::length(axis) < 1e-6)
	{
		return;
	}
	auto const along{glm::normalize(axis)};
	// across: level, square to the bar; a bar standing upright has any level way across
	auto side{glm::cross(up, along)};
	side = glm::length(side) > 1e-6 ? glm::normalize(side) : glm::dvec3{1.0, 0.0, 0.0};
	auto const rise{glm::normalize(glm::cross(along, side))};
	auto const half{side * (0.5 * Width)};
	auto const high{rise * Height};
	Solid({From - half, From + half, To + half, To - half, From - half + high, From + half + high, To + half + high, To - half + high});
}

void Builder::Tube(std::vector<glm::dvec3> const &Axis, double const Radius, int const Segments, double const URepeat, bool const Caps) const
{
	// the axis without the pieces of no length
	std::vector<glm::dvec3> points;
	for (auto const &point : Axis)
	{
		if (points.empty() || glm::distance(points.back(), point) > 1e-6)
		{
			points.push_back(point);
		}
	}
	if (points.size() < 2 || Radius <= 0.0)
	{
		return;
	}
	auto const segments{std::max(3, Segments)};
	auto const count{points.size()};
	std::vector<glm::dvec3> ways;
	for (std::size_t k = 0; k + 1 < count; ++k)
	{
		ways.push_back(glm::normalize(points[k + 1] - points[k]));
	}
	// the rings at the points, the frame of the circle carried round each bend so the pieces don't twist
	auto across{glm::normalize(glm::cross(ways.front(), std::abs(ways.front().y) < 0.999 ? up : glm::dvec3{1.0, 0.0, 0.0}))};
	std::vector<std::vector<glm::dvec3>> rings;
	std::vector along{0.0};
	for (std::size_t k = 0; k < count; ++k)
	{
		auto const &way{ways[std::min(k, count - 2)]};
		auto const inner{k > 0 && k + 1 < count};
		auto const plane{inner ? glm::normalize(ways[k - 1] + ways[k]) : way};
		auto const &incoming{k > 0 ? ways[k - 1] : way};
		rings.push_back(tubeRing(points[k], incoming, across, plane, Radius, segments));
		if (k > 0)
		{
			along.push_back(along.back() + glm::distance(points[k - 1], points[k]));
		}
		if (inner)
		{
			across = glm::normalize(carried(across, ways[k - 1], ways[k]));
		}
	}
	for (std::size_t k = 0; k + 1 < count; ++k)
	{
		auto const vBase{static_cast<float>(along[k] / tile)};
		auto const vTop{static_cast<float>(along[k + 1] / tile)};
		for (int i = 0; i < segments; ++i)
		{
			auto const next{static_cast<std::size_t>((i + 1) % segments)};
			auto const index{static_cast<std::size_t>(i)};
			auto const &baseA{rings[k][index]};
			auto const &baseB{rings[k][next]};
			auto const &topA{rings[k + 1][index]};
			auto const &topB{rings[k + 1][next]};
			auto const normalBaseA{glm::normalize(baseA - points[k])};
			auto const normalBaseB{glm::normalize(baseB - points[k])};
			auto const normalTopA{glm::normalize(topA - points[k + 1])};
			auto const normalTopB{glm::normalize(topB - points[k + 1])};
			auto const uA{static_cast<float>(URepeat * i / segments)};
			auto const uB{static_cast<float>(URepeat * (i + 1) / segments)};
			// counter-clockwise seen from outside, as the side of a frustum
			vertex(baseA, normalBaseA, {uA, vBase});
			vertex(baseB, normalBaseB, {uB, vBase});
			vertex(topB, normalTopB, {uB, vTop});
			vertex(baseA, normalBaseA, {uA, vBase});
			vertex(topB, normalTopB, {uB, vTop});
			vertex(topA, normalTopA, {uA, vTop});
		}
	}
	if (false == Caps)
	{
		return;
	}
	for (int i = 0; i < segments; ++i)
	{
		auto const next{static_cast<std::size_t>((i + 1) % segments)};
		auto const index{static_cast<std::size_t>(i)};
		Triangle(points.front(), rings.front()[next], rings.front()[index], -ways.front());
		Triangle(points.back(), rings.back()[index], rings.back()[next], ways.back());
	}
}

void Builder::Frustum(FrustumShape const &Shape) const
{
	auto const segments{std::max(3, Shape.segments)};
	if (Shape.length < 1e-6)
	{
		return;
	}
	auto const axis{glm::normalize(Shape.axis)};
	auto across{glm::cross(axis, std::abs(axis.y) < 0.999 ? up : glm::dvec3{1.0, 0.0, 0.0})};
	across = glm::normalize(across);
	auto const other{glm::cross(axis, across)};
	auto const top{Shape.base + axis * Shape.length};
	// the slope of the side: the normals lean towards the top as much as the side narrows
	auto const lean{(Shape.baseRadius - Shape.topRadius) / Shape.length};
	auto const step{2.0 * std::numbers::pi / segments};
	auto const vTop{static_cast<float>(Shape.length / tile)};
	for (int i = 0; i < segments; ++i)
	{
		auto const angleA{step * i};
		auto const angleB{step * (i + 1)};
		auto const radialA{across * std::cos(angleA) + other * std::sin(angleA)};
		auto const radialB{across * std::cos(angleB) + other * std::sin(angleB)};
		auto const normalA{glm::normalize(radialA + axis * lean)};
		auto const normalB{glm::normalize(radialB + axis * lean)};
		auto const uA{static_cast<float>(Shape.uRepeat * i / segments)};
		auto const uB{static_cast<float>(Shape.uRepeat * (i + 1) / segments)};
		auto const baseA{Shape.base + radialA * Shape.baseRadius};
		auto const baseB{Shape.base + radialB * Shape.baseRadius};
		auto const topA{top + radialA * Shape.topRadius};
		auto const topB{top + radialB * Shape.topRadius};
		// counter-clockwise seen from outside
		vertex(baseA, normalA, {uA, 0.f});
		vertex(baseB, normalB, {uB, 0.f});
		vertex(topB, normalB, {uB, vTop});
		vertex(baseA, normalA, {uA, 0.f});
		vertex(topB, normalB, {uB, vTop});
		vertex(topA, normalA, {uA, vTop});
		if (Shape.caps)
		{
			Triangle(top, topA, topB, axis);
			Triangle(Shape.base, baseB, baseA, -axis);
		}
	}
}

} // namespace t3d
