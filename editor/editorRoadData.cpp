/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "editor/editorRoadData.hpp"

#include <algorithm>
#include <array>
#include <charconv>
#include <cmath>
#include <utility>

#include "editor/editorGeoLines.hpp"

namespace road_data
{

namespace
{

constexpr std::array<std::string_view, 3> unpaved{"grunt naturalny", "żwir", "tłuczeń"};

// m: the surface narrower than this takes one lane, two vehicles don't pass on it
constexpr double twoLanes{4.5};
// m, a width outside these isn't one of a roadway
constexpr double narrowest{1.5};
constexpr double widest{40.0};

// the classes with the width of the two lanes of each, m
constexpr std::array<std::pair<std::string_view, double>, 7> classWidths{{
    {"autostrada", 7.0},
    {"droga ekspresowa", 7.0},
    {"droga główna ruchu przyśpieszonego", 7.0},
    {"droga główna", 7.0},
    {"droga zbiorcza", 6.0},
    {"droga lokalna", 5.5},
    {"droga dojazdowa", 5.0},
}};

// the width the database gives the surface, 0 where it gives none of use
double widthOf(geo_data::Feature const &Roadway)
{
	auto const text{geo_data::DetailOf(Roadway, "szerokoscNawierzchni")};
	double width{0.0};
	if (std::from_chars(text.data(), text.data() + text.size(), width).ec != std::errc{} || false == std::isfinite(width))
		return 0.0;
	return width >= narrowest && width <= widest ? width : 0.0;
}

Road roadOf(geo_data::Feature const &Roadway)
{
	Road made;
	made.roadClass = Roadway.kind;
	made.number = geo_data::DetailOf(Roadway, "numerDrogi");
	made.material = geo_data::DetailOf(Roadway, "materialNawierzchni");
	made.paved = Paved(made.material);
	made.width = widthOf(Roadway);
	made.widthKnown = made.width > 0.0;
	if (false == made.widthKnown)
		made.width = UsualWidth(made.roadClass, made.paved);
	made.lanes = made.width < twoLanes ? 1 : 2;
	auto const level{geo_data::DetailOf(Roadway, "polozenie")};
	made.raised = level.starts_with("ponad");
	made.axis = Roadway.parts.front();
	return made;
}

} // namespace

bool Paved(std::string_view const Material)
{
	return std::ranges::find(unpaved, Material) == unpaved.end();
}

double UsualWidth(std::string_view const RoadClass, bool const IsPaved)
{
	if (false == IsPaved)
		return 3.0;
	auto const found{std::ranges::find(classWidths, RoadClass, &std::pair<std::string_view, double>::first)};
	return found == classWidths.end() ? 3.5 : found->second;
}

std::vector<Road> RoadsOf(std::vector<geo_data::Feature> const &Roadways)
{
	std::vector<Road> roads;
	for (auto const &roadway : geo_data::JoinLines(Roadways))
		if (false == roadway.kind.empty())
			roads.push_back(roadOf(roadway));
	return roads;
}

} // namespace road_data
