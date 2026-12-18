/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <array>
#include <cstdint>
#include <map>
#include <string>
#include <string_view>
#include <utility>
#include <vector>
#include <glm/glm.hpp>

#include "rendering/renderer.h"

namespace scene
{

// blades of grass on the ground of the classic sceneries (gfx.grass.ground), drawn as the grass of the heightmap terrain
// (gfx::grass_field). the ground is the nearly level scenery triangles whose material is grass by its name (KindOf()); the
// blades stand on the topmost of them, not under another surface lying just over it (a road, a yard) nor by a track or a road. the chunks around the camera are made of the scenery when they come within the reach of the
// blades, one a frame, and dropped when they're left behind
class ClassicGrassGround
{
  public:
	// a triangle of the scenery about a chunk, in the world: of the grass of the kind (KindOf()), or another surface (-1),
	// which keeps the grass under it away
	struct Triangle
	{
		std::array<glm::dvec3, 3> points{};
		int kind{-1};
	};
	// a stretch of a track or a road: its ends, at the height of its trajectory, and half the width the grass keeps away from
	struct Strip
	{
		glm::dvec3 from{0.0};
		glm::dvec3 to{0.0};
		double halfWidth{0.0};
	};
	// the grids of a chunk, as gfx::grass_chunk has them: the heights of the ground, (chunkCells + 1)^2, and the densities of
	// the kinds, (chunkSamples + 1)^2 a kind, planar
	struct Grids
	{
		std::vector<float> heights;
		std::vector<std::uint8_t> density;
		bool any{false}; // whether a blade stands anywhere
	};

	// the kind of the grass of the ground by the name of the material of its triangles, lowered: -1 none (not grass, the snow, a
	// platform, paving, a field of anything else), 0 green grass (grass_new, grassdarkgreen4, trawa_4), 1 dry grass (grassdead3,
	// grasbrown2), 2 the young cereal of the field of the game's textures which shows it (farm05; the others are bare or ploughed
	// soil, or rows of beet and maize, which the blades scattered at random wouldn't match)
	static int KindOf(std::string_view name);
	// the kind as the time of the year shown (Global.SeasonShown()) has it: the field shows its ploughed soil in the autumn (its
	// autumn: texture), and grows nothing then
	static int KindShown(std::string_view name, std::string_view season);
	// whether the ground grows blades: the switch, with the grass drawn, and the scenery on the plane (not on a body)
	static bool Wanted();
	// whether the ground of grass shows its snow now, and grows no blades
	static bool UnderSnow();
	// the grids of the chunk at corner (x, z) made of the triangles and the strips about it
	static Grids Build(glm::dvec2 const &corner, std::vector<Triangle> const &triangles, std::vector<Strip> const &strips);
	// the kinds and the chunks of the ground within reach of camera, added to those given (gfx_renderer::Terrain_Grass()): the
	// kinds of the ground after the kinds given, the chunks pointing into this object till the next call
	void Publish(glm::dvec3 const &camera, double reach, std::vector<gfx::grass_kind> &kinds, std::vector<gfx::grass_chunk> &out);
	// the chunks of the scenery loaded go
	void Clear();

	static double constexpr chunkSize{64.0}; // metres along a side
	static int constexpr chunkCells{64}; // quads of the grid of the heights along a side
	static int constexpr chunkSamples{128}; // samples of the density along a side less one
	static int constexpr kindCount{3};
	static int constexpr fieldKind{2};

  private:
	using Key = std::pair<std::int64_t, std::int64_t>;
	struct Chunk
	{
		Grids grids;
		std::uint64_t version{0};
		float low{0.f};
		float high{0.f};
		bool complete{false}; // made with all the sections about it drawn already
		std::uint64_t made{0}; // the frame it was made in
	};
	// the chunk at the key made of the scenery about it, looked for at the height given
	static Chunk make(Key const &key, double height);

	std::map<Key, Chunk> chunks;
	std::uint64_t version{0};
	std::uint64_t frame{0};
	int firstKind{-1}; // where the kinds of the ground went among the kinds of the last Publish()
	std::string season; // the time of the year shown the chunks were made for
};

extern ClassicGrassGround GrassGround;

} // namespace scene
