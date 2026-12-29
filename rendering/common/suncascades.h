/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include "rendering/common/shadowfit.h"

#include <glm/glm.hpp>

#include <array>
#include <cstddef>
#include <optional>
#include <vector>

class opengl_camera;

namespace gfx
{

// the slice of the views a cascade of the sun shadows covers, put together of the viewports which are taken into the shadows
class CascadeSlice
{
  public:
	// the view of a viewport between the ends of the cascade, and from the camera to its far end with the metres past it its map is
	// read for (scene_ubs::cascade_end)
	void Add(opengl_camera &View, opengl_camera &Receivers);
	// the middle of the cameras of the views added
	glm::dvec3 Camera() const;

	// corners of the views, around their cameras in the axes of the world
	std::vector<glm::vec4> const &Points() const
	{
		return points;
	}
	// and of the views the map is read for
	std::vector<glm::vec4> const &Receivers() const
	{
		return receivers;
	}

  private:
	std::vector<glm::vec4> points;
	std::vector<glm::vec4> receivers;
	glm::dvec3 cameras{0.0};
	std::size_t count{0};
};

// the maps of the cascades of the sun shadows: the view a cascade is drawn from, worked out for the slice of the views it covers, and
// which of the maps drawn in earlier frames can stay
class SunCascades
{
  public:
	// the view a cascade is drawn from
	struct View
	{
		glm::dvec3 position{0.0};
		glm::dmat4 modelview{1.0};
		glm::mat4 projection{1.f};
		glm::mat4 frustum{1.f};
		std::vector<glm::vec4> sides; // the casters outside of them are left out (cFrustum::sides())
	};

	// sets up the cascade drawn next. Sun: the direction of its light; Depth: from one end of the slice to the other, m; Mapsize: of
	// the map, in texels. with area set (below) the map covers it, within the slice
	View SetUp(CascadeSlice const &Slice, glm::vec3 const &Sun, float Depth, float Mapsize);

	// the cascades of a frame begin: each keeps its map (state.kept) unless it's Drawn()
	void Begin(std::array<float, gl::MAX_CASCADES + 1> const &Splits);
	// whether the map of the cascade stays the one drawn in an earlier frame (gfx.shadow.cascade.interval), from the camera Drawncamera:
	// it holds what the cascade set up last covers. not for cascades fitted to the depth of the view, which changes with every frame
	bool Keeps(std::size_t Cascade, unsigned int Frame, opengl_camera const &Drawncamera) const;
	// the cascade set up last is drawn in the frame. Shadows: the map holds shadows (with none it isn't kept: the next frame with them
	// draws it)
	void Drawn(std::size_t Cascade, unsigned int Frame, bool Shadows);
	// nothing drawn so far is kept
	void Forget()
	{
		frames.fill(std::nullopt);
	}

	// the corners of the area the map of the cascade set up next is to cover (gfx.shadow.sdsm), null: the whole slice
	std::array<glm::vec3, 8> const *area{nullptr};
	// what the last shadow pass did, for the debug panel
	shadow_fit::fit_state state;

  private:
	// of the cascade set up last: the slice of the views (around camera in the axes of the world), the corners of the view up to its
	// far end, the sizes of the whole slice and of the map as drawn, and how far out of the outline of the corners its sides lie
	std::vector<glm::vec4> slice;
	std::vector<glm::vec4> receivers;
	glm::dvec3 camera{0.0};
	float slicesize{0.f};
	float drawnsize{0.f};
	float sidemargin{0.f};
	// the frames the maps were drawn in, none for a map which holds nothing to keep, and the cameras of the slices they were drawn for
	std::array<std::optional<unsigned int>, gl::MAX_CASCADES> frames;
	std::array<glm::dvec3, gl::MAX_CASCADES> cameras{};
};

} // namespace gfx
