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
#include <map>
#include <optional>
#include <utility>
#include <vector>
#include <glm/glm.hpp>

#include "rendering/renderer.h"
#include "model/vertex.h"

namespace scene
{

// the clumps of grass of the classic sceneries, crossed planes standing upright (grass.inc and the like), drawn with
// gfx.grass.classic as the blades of the grass of the heightmap terrain (gfx::grass_field) within the reach of the blades, and
// as the planes beyond it. a cell looks for them in its shapes when it makes their geometry (basic_cell::TakeGrassClumps()),
// when the vertices are still there whatever the scenery was loaded from, and moves the planes into shapes of their own drawn
// only from the reach of the blades on; the places of the clumps make chunks of the grass, as the heightmap terrain makes its own
class ClassicGrassClumps
{
  public:
	// a triangle of a plane of a clump: standing upright, as tall and as wide as a clump is. the planes of a clump go through its
	// middle, so the middle of the triangle seen from above is the place of the clump, and its lowest point the ground there
	struct Plane
	{
		glm::dvec3 foot{0.0};
		float height{0.f};
	};
	static std::optional<Plane> PlaneOf(world_vertex const *triangle);
	// whether the clumps are drawn as blades: the switch, with the grass drawn, and the scenery on the plane (not on a body)
	static bool Wanted();
	// metres from the camera the blades reach, and so where the planes start
	static double Reach();

	// a clump of the kind (gfx::ModelKind(): 0 grass, 1 reeds) at foot, unless there is one there already
	void Add(glm::dvec3 const &foot, int kind);
	// the number of the square of squareSize metres the planes of a clump at foot go into
	static std::int64_t Square(glm::dvec3 const &foot);
	// the kinds and the chunks of the clumps within reach of camera, added to those given (gfx_renderer::Terrain_Grass()): the
	// kinds of the clumps after the kinds given, the chunks pointing into this object till the next call
	void Publish(glm::dvec3 const &camera, double reach, std::vector<gfx::grass_kind> &kinds, std::vector<gfx::grass_chunk> &out);
	// the clumps of the scenery loaded go
	void Clear();
	std::size_t Count() const
	{
		return count;
	}

	static double constexpr chunkSize{64.0}; // metres along a side
	static int constexpr chunkCells{32}; // quads of the grid of the heights along a side
	static int constexpr chunkSamples{128}; // samples of the density along a side less one
	static float constexpr clumpRadius{1.5f}; // metres the grass of a clump spreads to
	static double constexpr squareSize{16.0}; // of the shapes the planes are moved into

  private:
	using Key = std::pair<std::int64_t, std::int64_t>;
	struct Clump
	{
		glm::dvec3 foot{0.0};
		int kind{0};
	};
	struct Chunk
	{
		std::vector<Clump> clumps;
		std::uint64_t version{0}; // of the clumps
		std::uint64_t built{0}; // the version the grids are made of
		std::vector<float> heights;
		std::vector<std::uint8_t> density;
		void build(glm::dvec2 const &corner);
	};
	std::map<Key, Chunk> chunks;
	std::map<Key, std::vector<glm::dvec3>> places; // the clumps by the square metre, to find one there already
	std::size_t count{0};
	std::uint64_t version{0};
	int firstKind{-1}; // where the kinds of the clumps went among the kinds of the last Publish()
};

extern ClassicGrassClumps GrassClumps;

} // namespace scene
