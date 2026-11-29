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
#include <unordered_map>
#include <vector>

#include <glm/glm.hpp>

#include "rendering/geometrybank.h"
#include "utilities/Classes.h"

namespace scene
{
class shape_node;
}
class TAnimModel;
class TModel3d;

namespace gfx
{

// butterflies and flies (insects.vert, insects.frag) near the camera, drawn by both renderers over the grass of the heightmap
// terrain with its tiles, and at the places of the classic terrain painted with grass or water (insect_places): how many there
// are now. the butterflies fly on warm, bright days, in clusters of a few of the same kind, the flies also when it's cooler and at
// dusk, many of them over water; none in the winter, in the rain or the snow, nor at night
struct field_insects
{
	float butterflies{0.f}; // clusters of butterflies over a square metre of grass
	float swarms{0.f};      // swarms of flies over a square metre of grass
	float water{0.f};       // swarms of flies over a square metre of water
	float reach{0.f};       // metres from the camera they are drawn to; 0: none now

	// the insects of the time, the weather and the settings now
	static field_insects now();
	bool any() const
	{
		return (reach > 0.f) && ((butterflies > 0.f) || (swarms > 0.f) || (water > 0.f));
	}
	// the instances of a tile Side metres across, the tile Number (x, z) in the world (grass_field::tile_draw::part.z, w): the
	// butterflies (the first ones, BUTTERFLIES_PER_CLUSTER a cluster), and the flies (FLIES_PER_SWARM a swarm). a share of one is
	// rounded up or down at random for each tile, the same in every frame
	int butterflies_of(float Side, float NumberX, float NumberZ) const;
	int flies_of(float Side, float NumberX, float NumberZ) const;
};

// the instances of a cluster of butterflies (3 .. 6 of them fly) and of a swarm of flies, as insects.vert has them
int constexpr BUTTERFLIES_PER_CLUSTER{6};
int constexpr FLIES_PER_SWARM{8};

// a place of the classic terrain the insects fly about, as drawn (insects.vert)
struct insect_place
{
	glm::vec4 point;  // xyz: the point of the ground relative to the camera, w: its number (a whole number below 2^24)
	glm::vec4 ground; // xyz: the normal of the ground there, w: 1 water, 0 grass
	int butterflies;  // instances of the butterflies (the first ones)
	int flies;        // instances of the flies
};

// the places of the insects near the camera on the shapes of the classic terrain (and other scenery) whose material is grass or
// water by its name, the nearly level triangles of them: points picked on them once, the same every time, kept while they're
// near; and at the models of grass set in the scenery (grass_l61 and the like), each standing for a few square metres of it.
// each a place of a cluster of butterflies or a swarm of flies (or both) now, as many as the insects of the time, the nearest
// ones when there are too many
class insect_places
{
  public:
	// the places within the reach of the Insects of the Camera (in the world) now. Butterflies: whether they can be drawn
	std::vector<insect_place> const &gather(glm::dvec3 const &Camera, field_insects const &Insects, bool Butterflies);
	// seconds the insects fly by (as the grass sways by)
	static float time();

  private:
	struct point
	{
		glm::vec3 position; // relative to the origin of the shape
		std::uint32_t number;
		glm::vec3 normal;
		bool water;
	};
	struct shape_points
	{
		gfx::geometry_handle geometry;
		glm::dvec3 origin;
		glm::vec3 low{0.f}, high{0.f}; // the bounds of the points, relative to the origin
		std::vector<point> points;
		std::uint32_t used{0};
	};
	// the kind of a material by its name: -1 neither, 0 grass, 1 water
	int kind_of(material_handle Material);
	// the kind of a model by the name of its file: -1 neither, 0 grass (grass_l61, trawa...), 1 reeds by water (sitowie)
	int kind_of(TModel3d const *Model);
	shape_points const &points_of(scene::shape_node const &Shape, bool Water);

	std::unordered_map<material_handle, int> m_kinds;
	std::unordered_map<TModel3d const *, int> m_modelkinds;
	std::unordered_map<scene::shape_node const *, shape_points> m_shapes;
	std::vector<insect_place> m_places;
	std::uint32_t m_tick{0};
};

} // namespace gfx
