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
#include <string_view>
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

// the kind of a model of grass by the name of its file, or of the texture of the crossed planes of a clump of grass, lowered:
// -1 neither, 0 grass (grass_l61, trawa...), 1 reeds by water (sitowie)
int ModelKind(std::string_view name);

// butterflies and flies (insects.vert, insects.frag) near the camera, drawn by both renderers over the grass of the heightmap
// terrain with its tiles, and at the places of the classic terrain painted with grass or water (InsectPlaces): how many there
// are now. the butterflies fly on warm, bright days, in clusters of a few of the same kind, the flies also when it's cooler and at
// dusk, many of them over water; none in the winter, in the rain or the snow, nor at night
struct FieldInsects
{
	float butterflies{0.f}; // clusters of butterflies over a square metre of grass
	float swarms{0.f};      // swarms of flies over a square metre of grass
	float water{0.f};       // swarms of flies over a square metre of water
	float reach{0.f};       // metres from the camera they are drawn to; 0: none now

	// the insects of the time, the weather and the settings now
	static FieldInsects Now();
	bool Any() const
	{
		return (reach > 0.f) && ((butterflies > 0.f) || (swarms > 0.f) || (water > 0.f));
	}
	// the instances of a tile Side metres across, the tile Number (x, z) in the world (grass_field::tile_draw::part.z, w): the
	// butterflies (the first ones, butterfliesPerCluster a cluster), and the flies (fliesPerSwarm a swarm). a share of one is
	// rounded up or down at random for each tile, the same in every frame
	int ButterfliesOf(float side, float numberX, float numberZ) const;
	int FliesOf(float side, float numberX, float numberZ) const;
};

// the instances of a cluster of butterflies (3 .. 6 of them fly) and of a swarm of flies, as insects.vert has them
int constexpr butterfliesPerCluster{6};
int constexpr fliesPerSwarm{8};

// whether the atlas of the butterflies (textures/fx/butterflies, also the pictures of the moths) is there, looked up on the disk
// without a word in the log; without it only the flies are drawn
bool ButterflyAtlasThere();

// a place of the classic terrain the insects fly about, as drawn (insects.vert): in the local axes of the body at the camera, the
// axes of the world on the plane (gfx::LocalAxesView())
struct InsectPlace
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
// ones when there are too many. the places are looked for anew when the camera has moved a few metres, the insects of the time
// have changed or a while has passed; the points of the shapes coming near are picked a few shapes a frame
class InsectPlaces
{
  public:
	// the places within the reach of the insects of the camera (in the world) now. butterflies: whether they can be drawn
	std::vector<InsectPlace> const &Gather(glm::dvec3 const &camera, FieldInsects const &insects, bool butterflies);
	// forgets what it knows of the materials, the models and the shapes: the scenery is about to be replaced
	void Reset();
	// seconds the insects fly by (as the grass sways by): from 0 again every hour, the speeds of insects.vert are whole turns an hour
	static float Time();

  private:
	struct Point
	{
		glm::vec3 position; // relative to the origin of the shape
		std::uint32_t number;
		glm::vec3 normal;
		bool water;
		float pickButterflies; // 0 .. 1 of the point: a cluster of butterflies when below their share
		float pickFlies;       // and a swarm of flies
	};
	struct ShapePoints
	{
		gfx::geometry_handle geometry;
		glm::dvec3 origin;
		glm::vec3 low{0.f}; // the bounds of the points, relative to the origin
		glm::vec3 high{0.f};
		std::vector<Point> points;
		std::uint32_t used{0};
	};
	// a place found, in the world
	struct Found
	{
		glm::dvec3 position;
		float number;
		glm::vec4 ground;
		int butterflies;
		int flies;
	};
	// what the places are looked for with
	struct Search
	{
		glm::dvec3 camera;
		double nearby;      // the reach and a few metres more: the insects fly about their places
		double flyNearby;   // the same for the flies, seen near only
		float clusters;     // the share of the points with a cluster of butterflies
		float swarms;       // with a swarm of flies over grass
		float water;        // the swarms of flies of a point of water
	};
	// the kind of a material by its name: -1 neither, 0 grass, 1 water
	int kindOf(material_handle material);
	// the kind of a model by the name of its file: -1 neither, 0 grass (grass_l61, trawa...), 1 reeds by water (sitowie)
	int kindOf(TModel3d const *model);
	// the points of a shape, picked the first time it's met: nullptr when they aren't picked yet and the frame has no room for it
	ShapePoints const *pointsOf(scene::shape_node const &shape, bool water);
	void search(Search const &with);
	void searchShape(Search const &with, scene::shape_node const &shape);
	void searchModel(Search const &with, TAnimModel const *instance);
	void forgetFarShapes();

	std::unordered_map<material_handle, int> kinds;
	std::unordered_map<TModel3d const *, int> modelKinds;
	std::unordered_map<scene::shape_node const *, ShapePoints> shapes;
	std::vector<Found> found;
	std::vector<InsectPlace> places;
	std::uint32_t tick{0};
	std::uint32_t searchedAt{0};
	glm::dvec3 searchedFrom{0.0};
	FieldInsects searchedFor;
	bool searchedButterflies{false};
	bool searchDone{false}; // false: look again next frame (nothing found yet, or the points of a shape were left for later)
	std::size_t pointRoom{0};   // the points the shapes met in this frame can still get
};

} // namespace gfx
