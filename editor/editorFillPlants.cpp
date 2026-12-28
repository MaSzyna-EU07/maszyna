/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "editor/editorFillPlants.hpp"

#include <algorithm>
#include <cmath>
#include <format>
#include <iterator>
#include <utility>

namespace fill_store
{

namespace
{

bool changed(Plant const &plant, glm::dvec3 const &planted, bool const scaled, Pose const &pose)
{
	auto const off = [&plant](float const value) { return std::abs(value - plant.scale) > 0.005f; };
	return glm::distance(pose.position, planted) > 0.05 || std::abs(std::remainder(pose.angles.y - plant.yaw, 360.0f)) > 0.5f || std::abs(pose.angles.x) + std::abs(pose.angles.z) > 0.5f ||
	       off(pose.scale.x) || (scaled && (off(pose.scale.y) || off(pose.scale.z)));
}

} // namespace

std::string WritePlants(std::string const &strip, std::vector<Plant> const &plants)
{
	auto text{std::format("{} {}", strip, plants.size())};
	for (auto const &plant : plants)
		text += std::format(" {} {} {:.6f} {:.6f} {:.3f} {:.4f} {}", plant.number, plant.model, plant.turn, plant.size, plant.yaw, plant.scale, plant.gone ? 1 : 0);
	return text;
}

PlantsRead ReadPlants(std::istringstream &line)
{
	PlantsRead read;
	std::size_t count{0};
	line >> read.strip >> count;
	Plant plant;
	while (read.plants.size() < count && line >> plant.number >> plant.model >> plant.turn >> plant.size >> plant.yaw >> plant.scale >> plant.gone)
		read.plants.push_back(plant);
	return read;
}

PlantsLeft ChangedByHand(std::vector<glm::dvec3> const &outline, std::vector<Plant> const &plants, bool const scaled, std::function<std::optional<Pose>(std::size_t Number)> const &standing)
{
	PlantsLeft left;
	for (std::size_t i = 0; i < std::min(outline.size(), plants.size()); ++i)
	{
		auto plant{plants[i]};
		auto const pose{standing(plant.number)};
		plant.gone = false == pose.has_value();
		if (false == plant.gone && false == changed(plant, outline[i], scaled, *pose))
			continue;
		left.outline.push_back(outline[i]);
		left.plants.push_back(plant);
	}
	return left;
}

void ChangeTemplates(std::vector<std::string> &templates, std::vector<Plant> &plants, std::vector<std::string> const &wanted)
{
	auto result{wanted};
	for (auto &plant : plants)
	{
		if (plant.gone || plant.model >= templates.size())
		{
			plant.model = 0;
			continue;
		}
		auto const &own{templates[plant.model]};
		auto const there{std::ranges::find(result, own)};
		plant.model = static_cast<std::size_t>(there - result.begin());
		if (there == result.end())
			result.push_back(own);
	}
	templates = std::move(result);
}

} // namespace fill_store
