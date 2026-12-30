/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <glm/glm.hpp>

namespace gfx
{

// gfx.grass.light: as many more blades of the grasses (not of the crops), so a meadow covers its ground
float constexpr grassLightDensity{3.f};

// kind of grass grown over the heightmap terrain (heightmap::grass_def), colours in linear rgb
struct grass_kind
{
	glm::vec3 base{0.f}; // at the root of the blades
	glm::vec3 tip{0.f};
	float height{0.3f}; // metres
	float variation{0.4f}; // share of the height the blades differ by, either way
	float width{0.012f}; // metres, at the root
	float density{60.f}; // blades per square metre where painted fully
	float bend{0.3f}; // share of the height the tips lean over by
	glm::vec3 dry{0.f}; // the tips dried out, in autumn and winter
	float seasonal{1.f}; // how much the kind follows the seasons, 0..1
	// the shape of a plant (heightmap::grass_archetype): 0 the blade of grass; the others are the crops, with a head of their own
	int archetype{0};
	glm::vec3 head{0.f}; // the ear, the panicle, the flowers, the cut end
	float head_length{0.f}; // metres
	float head_width{0.f}; // metres
	float head_droop{0.f}; // 0 upright .. 1 hanging down
	float awns{0.f}; // metres, of the awns over the ear
	float translucency{0.f}; // the light of the sun through the leaves, seen against it
	float sheen{0.f}; // the sheen of the wax and the awns at grazing angles
	float reach{0.f}; // metres the kind is drawn up to, gfx.grass.crops times; 0: as the grass (gfx.grass.fadedistance)
	// the sward of gfx.grass.natural, of the blades of grass alone: the flowering stems over it, their heads as those of the plants above
	float stems{0.f}; // per square metre where painted fully
	float stemHeight{0.f}; // metres, of an average stem with its head
	float dead{0.f}; // share of the blades which are dead, in the dry colour
	bool wintergreen{false}; // a field sown with something green all winter: gfx.grass.winter leaves its colour
};

} // namespace gfx
