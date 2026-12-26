/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <cstdint>
#include <string>
#include <string_view>
#include <vector>
#include <glm/glm.hpp>

#include "scene/scenelayers.h"

// areas filled with models in the editor, kept in the scenery files as "//$u" comment lines: the outline, the models and the
// settings of the fill and the seed of its random numbers, so the area can be picked up again, changed and filled anew. the
// models of an area are named after it, <id>_<number>, which is how they're found again in a scenery loaded later
namespace fill_store
{

// a model of an area whose places are given one by one (the green strips), not drawn when it's filled
struct plant
{
	std::size_t number{0}; // in the name of its model
	// 0 to 1: which of the templates it is, its turn, its size between the least and the most scale of the area
	double pick{0.0};
	double turn{0.0};
	double size{0.0};
	// as it was planted, to tell the one moved, turned or scaled by hand; the height is the one of its point of the outline
	float yaw{0.0f};
	float scale{1.0f};
	bool gone{false}; // removed by hand: no model, only its place is remembered
	bool operator==(plant const &) const = default;
};

struct area
{
	std::string id; // fill<number>, the prefix of the names of its models
	std::string label; // given by the user, shown in the list
	scene::layer_handle layer{null_handle};
	std::vector<glm::dvec3> outline; // world space, in the order it was clicked
	std::vector<std::size_t> rows; // rows of models the spacing apart rather than an area: the point of the outline each of them starts at
	int at_point{0}; // models at each point of the outline rather than in an area, the spacing apart; 0: an area or rows
	std::vector<plant> plants; // of an area of points: one for each point of the outline; empty: they're drawn from the seed
	std::vector<std::string> templates; // the node templates the models were drawn from
	int set_kind{0}; // the model set the templates came from (model_set_ref): 0 the list of the tool, 1 a user set, 2 a node bank group
	int set_id{-1};
	float density{200.0f}; // objects per hectare
	float spacing{2.0f}; // minimal distance between the objects, m
	float scale_min{1.0f};
	float scale_max{1.0f};
	bool random_rotation{true};
	float rotation{0.0f}; // yaw of all objects without the random rotation, degrees
	bool models_as_ground{true};
	float clearance{0.0f}; // m kept free from the axes of the tracks and the edges of the roads, 0: none
	std::uint32_t seed{0}; // of the random numbers of the fill: the same seed and settings make the same objects
	std::size_t objects{0}; // placed by the last fill
};

// whether the outline is one drawn round an area, not rows or points
inline bool Enclosed(area const &Area)
{
	return Area.rows.empty() && Area.at_point == 0;
}
// the points an outline has to have at least
inline std::size_t LeastPoints(area const &Area)
{
	if (Area.at_point > 0)
		return 1;
	return Area.rows.empty() ? 3 : 2;
}
// the rows of an area of rows, each of them a line
std::vector<std::vector<glm::dvec3>> RowsOf(area const &Area);

void reset();
void load();
std::vector<area> const &areas();
area const *find(std::string const &Id);
// an id no area has and no model is named after yet
std::string next_id();
// the area of the id is replaced, or added; it's kept in the file of its layer
void put(area Entry);
void forget(std::string const &Id);
// the name of the model of the area with the number
std::string model_name(std::string const &Id, std::size_t const Number);
// whether the model name is one of the models of the area
bool owns(std::string_view Id, std::string_view Name);

} // namespace fill_store
