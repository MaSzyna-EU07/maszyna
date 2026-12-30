/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

// the models of an area whose places are given one by one (the green strips): what is remembered of each, how it's written and which
// of them were changed by hand. Nothing here knows of the editor or the scene, so it's tested on its own
// (tests/unit/test_fill_plants.cpp)

#include "utilities/functionref.h"

#include <cstddef>
#include <optional>
#include <sstream>
#include <string>
#include <vector>

#include <glm/glm.hpp>

namespace fill_store
{

struct Plant
{
	std::size_t number{0}; // in the name of its model
	std::size_t model{0}; // which of the templates of the area it is
	// 0 to 1: its turn, its size between the least and the most scale of the area
	double turn{0.0};
	double size{0.0};
	// as it was planted, to tell the one moved, turned or scaled by hand; the place is the one of its point of the outline
	float yaw{0.0f};
	float scale{1.0f};
	bool gone{false}; // removed by hand: no model, only its place is remembered
	bool operator==(Plant const &) const = default;
};

// how a model stands
struct Pose
{
	glm::dvec3 position{0.0};
	glm::vec3 angles{0.0f};
	glm::vec3 scale{1.0f};
};

// what follows the keyword in the line of an area: the strip the plants are of (with no spaces), then the plants
std::string WritePlants(std::string const &strip, std::vector<Plant> const &plants);
struct PlantsRead
{
	std::string strip;
	std::vector<Plant> plants;
};
PlantsRead ReadPlants(std::istringstream &line);

// the plants changed or removed by hand, with their points of the outline
struct PlantsLeft
{
	std::vector<glm::dvec3> outline;
	std::vector<Plant> plants;
};
// standing: how the model of the number stands, none when it's gone. scaled: whether the area scales its models all three ways
PlantsLeft ChangedByHand(std::vector<glm::dvec3> const &outline, std::vector<Plant> const &plants, bool scaled, function_ref<std::optional<Pose>(std::size_t Number)> standing);

// gives the area the templates wanted, in their order; those the plants in it already are of stay after them
void ChangeTemplates(std::vector<std::string> &templates, std::vector<Plant> &plants, std::vector<std::string> const &wanted);

} // namespace fill_store
