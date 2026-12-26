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
#include <vector>

#include <glm/glm.hpp>

namespace gfx
{

class sky_occlusion;

// what the renderers share of the drifts of the snow lying around the camera (environment/snowcover.h, Global.gfx_snow): the drifts
// are worked out on the gpu from the surface of the scenery the maps of the occlusion of the sky hold (snow_drift.comp, then
// snow_settle.comp) into the cells every pass reads (snow.glsl), and their surface is drawn over the ground (snow_surface.*). this
// says when and which rows of the maps are worked out, and which blocks of the grid of the surface a view sees; the renderer runs
// the kernels and the draws.
// what the drifts are made of changes slowly: they're worked out again only when the maps, the snow (its depth, the drifting and
// its wind) or the place of the camera changed, and then a strip of the maps a frame, all of them in STRIPS frames. the surface is
// drawn by blocks of the grid, the ones out of the view left out
class SnowDrifts
{
  public:
	// quads across a block of the grid of the surface (snow_surface.vert), the part of it left out together when out of the view
	static constexpr int BLOCK{16};

	// the rows of the maps to work out in a frame, with the texel of the camera in them (the kernels take it)
	struct Work
	{
		glm::ivec2 camera{0};
		int first{0};
		int rows{0}; // none: nothing to work out
	};

	// the snow is there to be drawn at all (gfx.snow, and some snow lying or stuck to the faces)
	static bool SnowingScenery();
	// blocks across the grid of the surface of Across vertices
	static int BlocksAcross(int const Across);

	// what to work out in this frame for the maps of Side texels (as the renderer has its cells made), as Maps are after their
	// update; the drifts are then in use. Side changed: all of them worked out again
	Work Plan(sky_occlusion const &Maps, glm::dvec3 const &Camera, int const Side);
	// no drifts: the cells aren't read, and they're worked out all over again when the snow comes back
	void Reset();
	// the cells hold the drifts
	bool Active() const
	{
		return active;
	}
	// whether the surface of the drifts is to be drawn in this frame
	bool Drawn() const;
	// vertices across the grid of the surface: it covers the filled part of the maps
	int Across() const
	{
		return across;
	}
	// the ranges of the vertices of the blocks of the grid the view of Viewprojection may see, the neighbouring ones in one range.
	// the grid is laid as snow_surface.vert lays it: a vertex a texel, the camera in the middle
	void VisibleBlocks(glm::mat4 const &Viewprojection, std::vector<int> &Firsts, std::vector<int> &Counts) const;
	// the line of the debug panel, without the gpu times
	std::string Info() const;

  private:
	// what the drifts are worked out of, besides the maps: the snow and the wind drifting it (the weather block of the frame)
	struct SnowKey
	{
		float depth{-1.f};
		float drift{0.f};
		glm::vec2 wind{0.f}; // where the drifting wind blows to, m/s
	};

	// whether the drifts are to be worked out again for the maps of Revision, the camera at the texel Camera and the snow Key
	bool changed(std::uint32_t const Revision, glm::ivec2 const &Camera, SnowKey const &Key) const;

	int side{0};
	bool active{false};
	int across{0};
	float texel{0.f}; // m of a texel of the maps
	// what the drifts in the cells were worked out of, and the strips of the maps still to be worked out for it (the next one first)
	bool valid{false};
	std::uint32_t revision{0};
	glm::ivec2 camera{0};
	SnowKey key;
	int strip{0};
	int stripsLeft{0};
};

} // namespace gfx
