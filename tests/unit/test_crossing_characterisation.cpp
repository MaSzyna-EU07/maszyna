#include "stdafx.h"

#include "doctest.h"

#include "editor/editorCrossing.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdlib>
#include <format>
#include <fstream>
#include <functional>
#include <map>
#include <sstream>
#include <string>
#include <vector>

// what the structures over a road (editor/editorCrossing.cpp) are made of: whether one is built, the holes in the terrain, the
// ground raised, the earth heaped and every part of the model, each as a few numbers, so that the code can be restructured without
// changing what it builds. test_crossing.cpp checks what has to hold for any of them.
// The numbers are in data/crossing_structures.txt, recorded with EU07_CROSSING_RECORD=<file> from the code of fb0d56b78, before
// the class which built them was split.

namespace
{

// an embankment of a track at Angle degrees to the road along x, its crown 7 m wide at Formation, the slopes 1:1.5, the
// ground and the road at 0
crossing::site embankment(double const Formation, double const Angle)
{
	crossing::site site;
	auto const a{glm::radians(Angle)};
	site.track = {std::cos(a), std::sin(a)};
	site.formation = Formation;
	site.ground = [site](glm::dvec2 const &P, double &Height) {
		glm::dvec2 const m{-site.track.y, site.track.x};
		auto const d{std::abs(glm::dot(P, m))};
		Height = std::max(0.0, site.formation - std::max(0.0, d - site.half_width) / site.slope);
		return true;
	};
	return site;
}

// a crossing of each kind, high and square over a level road, and askew and low over a road going down; then the ways apart: a long
// truss, no railing, no terrain known, and the two refusals
struct made_case
{
	std::string name;
	crossing::site site;
	crossing::options options;
};

// an embankment with a road going down a little under it, over ground which isn't level, its cutting through a hill
crossing::site hilly(double const Formation, double const Angle)
{
	auto site{embankment(Formation, Angle)};
	site.at = {120.0, 1.5, -40.0};
	site.road = glm::normalize(glm::dvec2{1.0, 0.2});
	auto const a{glm::radians(Angle) + std::atan2(0.2, 1.0)};
	site.track = {std::cos(a), std::sin(a)};
	site.formation = Formation + 1.5;
	site.grade = -0.02;
	site.ground = [site](glm::dvec2 const &P, double &Height) {
		glm::dvec2 const m{-site.track.y, site.track.x};
		auto const d{std::abs(glm::dot(P - glm::dvec2{site.at.x, site.at.z}, m))};
		Height = std::max(1.5 + 0.01 * (P.x - site.at.x), site.formation - std::max(0.0, d - site.half_width) / site.slope);
		return true;
	};
	site.natural = [](glm::dvec2 const &P, double &Height) {
		Height = 2.0 + 0.03 * std::abs(P.x - 120.0);
		return true;
	};
	return site;
}

std::vector<made_case> made_cases()
{
	std::vector<made_case> cases;
	std::vector<std::string> const names{"pipe", "box", "arch", "frame", "slab", "deck girders", "through girders", "truss"};
	for (std::size_t i = 0; i < names.size(); ++i)
	{
		auto const type{static_cast<crossing::kind>(i)};
		made_case one{names[i] + ", square, high", embankment(9.0, 90.0), {}};
		one.options.type = type;
		one.options.material = "beton";
		cases.push_back(one);
		made_case two{names[i] + ", askew, low, two spans, two tracks", hilly(6.0, 65.0), {}};
		two.options.type = type;
		two.options.spans = 2;
		two.options.width = 14.0;
		two.options.parapet = i % 2 == 0 ? 2 : 3;
		two.options.steel = "stal";
		two.site.axes = {-2.0, 2.0};
		two.site.half_width = 5.5;
		cases.push_back(two);
	}
	made_case wide{"truss, long, tracks apart", embankment(12.0, 80.0), {}};
	wide.options.type = crossing::kind::truss;
	wide.options.width = 40.0;
	wide.site.axes = {-6.0, 6.0};
	wide.site.half_width = 9.5;
	cases.push_back(wide);
	made_case plain{"deck girders, no railing", embankment(9.0, 100.0), {}};
	plain.options.type = crossing::kind::deck_girders;
	plain.options.parapet = 1;
	cases.push_back(plain);
	made_case bare{"frame, no terrain known", embankment(6.5, 90.0), {}};
	bare.options.type = crossing::kind::frame;
	bare.site.ground = {};
	cases.push_back(bare);
	made_case low{"box, too low", embankment(2.0, 90.0), {}};
	low.options.type = crossing::kind::box;
	cases.push_back(low);
	made_case along{"arch, along the track", embankment(9.0, 10.0), {}};
	along.options.type = crossing::kind::arch;
	cases.push_back(along);
	return cases;
}

// a list of points as a few numbers: how many, their middle, the corners of the box round them and, for triangles, the sum of their
// area vectors, which tells the area and the way they face
struct outlined
{
	std::string name;
	std::size_t count{0};
	glm::dvec3 middle{0.0};
	glm::dvec3 low{0.0};
	glm::dvec3 high{0.0};
	glm::dvec3 facing{0.0};
};

outlined outline_of(std::string const &Name, std::vector<glm::dvec3> const &Points)
{
	outlined result{Name, Points.size()};
	if (Points.empty())
		return result;
	result.low = result.high = Points.front();
	for (auto const &point : Points)
	{
		result.middle += point / static_cast<double>(Points.size());
		result.low = glm::min(result.low, point);
		result.high = glm::max(result.high, point);
	}
	return result;
}

std::vector<glm::dvec3> standing(std::vector<glm::dvec2> const &Points, double const Height)
{
	std::vector<glm::dvec3> result;
	for (auto const &point : Points)
		result.emplace_back(point.x, Height, point.y);
	return result;
}

// everything the structure tells: its numbers first, then the holes, the ground raised, the earth heaped and the parts, in their order
std::vector<outlined> outlines(crossing::result const &Made)
{
	std::vector<outlined> rows;
	rows.push_back({Made.built ? "built" : "refused", static_cast<std::size_t>(Made.refused), {Made.room, Made.short_by, Made.clearance}, {Made.length, Made.lowered ? 1.0 : 0.0, 0.0}, {}});
	for (auto const &hole : Made.holes)
		rows.push_back(outline_of("hole", standing(hole, 0.0)));
	for (auto const &area : Made.raise)
		rows.push_back(outline_of("raise", standing(area.outline, area.height)));
	for (auto const &skirt : Made.skirts)
	{
		rows.push_back(outline_of("skirt", skirt.points));
		rows.push_back(outline_of("skirt, outward", standing(skirt.outward, 0.0)));
	}
	for (auto const &part : Made.mesh.parts())
	{
		rows.push_back(outline_of(part.name + "|" + part.material + "|" + std::to_string(part.colour.r) + "," + std::to_string(part.colour.g) + "," + std::to_string(part.colour.b) + (part.smooth ? "|smooth" : ""), part.points));
		for (std::size_t i = 0; i + 2 < part.points.size(); i += 3)
			rows.back().facing += glm::cross(part.points[i + 1] - part.points[i], part.points[i + 2] - part.points[i]) * 0.5;
		std::vector<glm::dvec3> uvs;
		for (auto const &uv : part.uvs)
			uvs.emplace_back(uv.x, uv.y, 0.0);
		rows.push_back(outline_of("uv", uvs));
	}
	return rows;
}

std::string text_of(outlined const &Row)
{
	auto text{std::format("{};{}", Row.name, Row.count)};
	for (auto const &v : {Row.middle, Row.low, Row.high, Row.facing})
		for (int i = 0; i < 3; ++i)
			text += std::format(";{:.6f}", std::abs(v[i]) < 5e-7 ? 0.0 : v[i]);
	return text;
}

// both rows tell the same: the name and the count to the letter, the numbers to a tenth of a millimetre, as the compilers may differ
// in the last bits
bool alike(std::string const &Left, std::string const &Right)
{
	std::istringstream left{Left};
	std::istringstream right{Right};
	std::string a;
	std::string b;
	for (int field = 0;; ++field)
	{
		auto const more{static_cast<bool>(std::getline(left, a, ';'))};
		if (more != static_cast<bool>(std::getline(right, b, ';')))
			return false;
		if (false == more)
			return true;
		if (field < 2 ? a != b : std::abs(std::stod(a) - std::stod(b)) > 1e-4)
			return false;
	}
}

// what is expected: after a line "= <name>" the rows of that crossing, up to the next one
std::map<std::string, std::vector<std::string>, std::less<>> expected()
{
	std::map<std::string, std::vector<std::string>, std::less<>> cases;
	std::ifstream file{EU07_UNIT_TESTS_DATA "/crossing_structures.txt"};
	std::string name;
	std::string line;
	while (std::getline(file, line))
	{
		if (false == line.empty() && line.back() == '\r')
			line.pop_back();
		if (line.starts_with("= "))
			name = line.substr(2);
		else if (false == line.empty())
			cases[name].push_back(line);
	}
	return cases;
}

} // namespace

TEST_CASE("crossing characterisation: every kind of structure is built as it was")
{
	auto const then{expected()};
	auto const *record{std::getenv("EU07_CROSSING_RECORD")};
	for (auto const &one : made_cases())
	{
		CAPTURE(one.name);
		std::vector<std::string> now;
		for (auto const &row : outlines(crossing::build(one.site, one.options)))
			now.push_back(text_of(row));
		if (record != nullptr)
		{
			std::ofstream file{record, std::ios::app};
			file << "= " << one.name << "\n";
			for (auto const &row : now)
				file << row << "\n";
			continue;
		}
		auto const found{then.find(one.name)};
		REQUIRE(found != then.end());
		CHECK(now.size() == found->second.size());
		for (std::size_t i = 0; i < std::min(now.size(), found->second.size()); ++i)
		{
			CAPTURE(now[i]);
			CAPTURE(found->second[i]);
			CHECK(alike(now[i], found->second[i]));
		}
	}
}
