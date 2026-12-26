/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "editor/editorRailSource.hpp"

#include <array>
#include <cctype>
#include <charconv>
#include <cmath>
#include <cstddef>
#include <format>
#include <map>
#include <numbers>
#include <string>
#include <utility>

#include <nlohmann/json.hpp>

#include "editor/editorGeoLines.hpp"

namespace rail_source
{

namespace
{

using json = nlohmann::json;

// what the map keeps of a track; the tracks are joined where these are the same
constexpr std::array<std::string_view, 3> kept{"numerLinii", "liczbaTorow", "rodzajTrakcji"};

// rad: two tracks that meet turning by more than this aren't one track, they're two legs of a switch
constexpr double mostTurn{30.0 * std::numbers::pi / 180.0};

// the tracks with the kept details alone, so a track isn't parted where only something else changes (a bridge, its state)
std::vector<geo_data::Feature> reduced(std::vector<geo_data::Feature> const &Tracks)
{
	std::vector<geo_data::Feature> made;
	made.reserve(Tracks.size());
	for (auto const &track : Tracks)
	{
		auto &one{made.emplace_back()};
		one.parts = track.parts;
		for (auto const name : kept)
			if (auto const value{geo_data::DetailOf(track, name)}; false == value.empty())
				one.details.emplace_back(name, value);
	}
	return made;
}

// the number of tracks the database gives a line, one where it gives none
int tracksOf(geo_data::Feature const &Line)
{
	auto const text{geo_data::DetailOf(Line, "liczbaTorow")};
	double count{1.0};
	if (std::from_chars(text.data(), text.data() + text.size(), count).ec != std::errc{} || false == std::isfinite(count))
		return 1;
	return count >= 2.0 ? 2 : 1;
}

// the number of the railway line of a track, "bdot" where the database gives none
std::string lineOf(geo_data::Feature const &Line)
{
	auto const line{geo_data::DetailOf(Line, "numerLinii")};
	return line.empty() ? std::string{"bdot"} : std::string{line};
}

// the LN of each line. The reader joins the lines of one LN end to end whichever way they meet, so each line written
// here has an LN of its own: the number of its railway line, with _1, _2... after it where several lines have it
std::vector<std::string> namesOf(std::vector<geo_data::Feature> const &Lines)
{
	std::map<std::string, int, std::less<>> counts;
	for (auto const &line : Lines)
		++counts[lineOf(line)];
	std::map<std::string, int, std::less<>> given;
	std::vector<std::string> names;
	names.reserve(Lines.size());
	for (auto const &line : Lines)
	{
		auto const name{lineOf(line)};
		names.push_back(counts[name] == 1 ? name : std::format("{}_{}", name, ++given[name]));
	}
	return names;
}

json featureOf(geo_data::Feature const &Line, std::size_t const Number, std::string_view const Name)
{
	// the database has no kilometres. The map is read in the order of them, so each line gets its number in millimetres:
	// nothing to be seen, and the lines are read in the order they're written in whatever sorts them
	auto const place{static_cast<double>(Number) * 1e-6};
	auto coordinates = json::array();
	for (auto const &point : Line.parts.front())
		coordinates.push_back(json::array({point.x, point.y}));
	json properties;
	properties["LN"] = std::string{Name};
	properties["km_s"] = place;
	properties["km_e"] = place;
	properties["NT"] = tracksOf(Line);
	properties["EL"] = geo_data::DetailOf(Line, "rodzajTrakcji") == "zelektryfikowana" ? 1 : 0;
	json feature;
	feature["type"] = "Feature";
	feature["properties"] = std::move(properties);
	feature["geometry"]["type"] = "LineString";
	feature["geometry"]["coordinates"] = std::move(coordinates);
	return feature;
}

} // namespace

std::string GeoJson(std::vector<geo_data::Feature> const &Tracks)
{
	json document;
	document["type"] = "FeatureCollection";
	document["crs"]["type"] = "name";
	document["crs"]["properties"]["name"] = "urn:ogc:def:crs:EPSG::2180";
	auto features = json::array();
	auto const lines{geo_data::JoinLines(reduced(Tracks), mostTurn)};
	auto const names{namesOf(lines)};
	for (std::size_t i = 0; i < lines.size(); ++i)
		features.push_back(featureOf(lines[i], i, names[i]));
	document["features"] = std::move(features);
	return document.dump();
}

std::string FileName(std::string_view const Kind, geo_data::Box const &Within)
{
	std::string kind;
	for (auto const letter : Kind)
		if (std::isalnum(static_cast<unsigned char>(letter)) != 0)
			kind += static_cast<char>(std::tolower(static_cast<unsigned char>(letter)));
	return std::format("bdot_{}_{}_{}_{}_{}.geojson", kind, std::llround(Within.low.x), std::llround(Within.low.y), std::llround(Within.high.x), std::llround(Within.high.y));
}

} // namespace rail_source
