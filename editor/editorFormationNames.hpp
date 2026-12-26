/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <algorithm>
#include <cmath>
#include <format>
#include <functional>
#include <map>
#include <string>
#include <string_view>
#include <unordered_set>
#include <utility>
#include <vector>

#include <glm/glm.hpp>

#include "scene/heightmapterrain.h"
#include "utilities/transparenthash.h"

// the names the formations of the tracks have among the modifiers of the terrain: "nmt <track>", of a path of a switch
// "nmt <track> <path>", of a piece past a bridge with " #<piece>" after them. nothing here knows of the editor or the scene, so it's
// tested on its own (tests/unit/test_formation_names.cpp)
namespace formation_names
{

inline constexpr std::string_view prefix{"nmt "};

using name_set = std::unordered_set<std::string, transparent_string_hash, std::equal_to<>>;

// a track with no name goes by where it lies: two of the same name would be one formation
inline std::string lying(glm::dvec3 const &Start, glm::dvec3 const &End)
{
	return std::format("@{:.2f},{:.2f}>{:.2f},{:.2f}", Start.x, Start.z, End.x, End.z);
}

inline bool is_lying(std::string_view const Track)
{
	return Track.starts_with('@');
}

// whether the formation is one of the track: of all of it, of a path or of a piece of it
inline bool of(std::string_view const Formation, std::string_view const Track)
{
	if (Track.empty() || false == Formation.starts_with(prefix))
		return false;
	auto const own{Formation.substr(prefix.size())};
	return own.starts_with(Track) && (own.size() == Track.size() || own[Track.size()] == ' ');
}

// what becomes of the formations of tracks with no name which lie elsewhere now
struct carried
{
	std::map<std::string, std::string, std::less<>> renamed; // the formations, from the old name to the new one
	std::vector<std::string> gone; // those whose new name another formation has already
};

// Tracks: from the place a track lay at to the one it lies at, or to the name it was given
inline carried carry(std::vector<heightmap::modifier> const &Formations, std::map<std::string, std::string, std::less<>> const &Tracks)
{
	carried result;
	if (Tracks.empty())
		return result;
	name_set staying;
	std::vector<std::pair<std::string, std::string>> moving;
	for (auto const &formation : Formations)
	{
		std::string_view const name{formation.name};
		if (name.starts_with(prefix) && is_lying(name.substr(prefix.size())))
		{
			auto const rest{name.substr(prefix.size())};
			auto const track{rest.substr(0, rest.find(' '))};
			if (auto const found{Tracks.find(track)}; found != Tracks.end() && found->second != found->first)
			{
				moving.emplace_back(formation.name, std::string{prefix} + found->second + std::string{rest.substr(track.size())});
				continue;
			}
		}
		staying.insert(formation.name);
	}
	for (auto &[from, to] : moving)
	{
		if (staying.contains(to))
			result.gone.push_back(std::move(from));
		else
			result.renamed.try_emplace(std::move(from), std::move(to));
	}
	return result;
}

// whether the point (x, z) lies on the axis of the formation, within the Tolerance
inline bool lies_on(heightmap::modifier const &Formation, glm::dvec2 const &Point, double const Tolerance)
{
	for (std::size_t i = 1; i < Formation.points.size(); ++i)
	{
		auto const &start{Formation.points[i - 1].position};
		auto const run{Formation.points[i].position - start};
		auto const square{glm::dot(run, run)};
		auto const share{square > 0.0 ? std::clamp(glm::dot(Point - start, run) / square, 0.0, 1.0) : 0.0};
		if (glm::distance(Point, start + run * share) <= Tolerance)
			return true;
	}
	return false;
}

} // namespace formation_names
