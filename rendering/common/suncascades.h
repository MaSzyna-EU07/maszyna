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
class TDynamicObject;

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

// a part of a map in texels: its lower corner and its size, nothing with a size of 0
struct MapArea
{
	glm::ivec2 corner{0};
	glm::ivec2 size{0};

	bool Empty() const { return (size.x <= 0) || (size.y <= 0); }
	// the part holding both
	MapArea With(MapArea const &Other) const;
};
// the part of a map of Mapsize texels the shadow of a sphere may fall on, by the matrix of the light and the place of its middle from the camera of the light
MapArea SphereArea(glm::mat4 const &Light, glm::vec3 const &Place, float Radius, int Mapsize);

// the vehicles on the move, in the order of their addresses
std::vector<TDynamicObject *> MovingVehicles();

// those of the vehicles whose shadows fall on the map of a cascade, and the part of the map they take
struct CascadeVehicles
{
	std::vector<TDynamicObject *> vehicles;
	MapArea area;

	CascadeVehicles(std::vector<TDynamicObject *> const &Vehicles, opengl_camera const &Light, int Mapsize);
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
	// Moving: the vehicles on the move (MovingVehicles())
	void Begin(std::array<float, gl::MAX_CASCADES + 1> const &Splits, glm::dvec3 const &Camera, std::vector<TDynamicObject *> Moving);
	// whether the cascade is drawn in two parts, the scenery with the vehicles standing in it, kept from frame to frame, and the vehicles
	// on the move over it. not the nearest one
	static bool InParts(std::size_t Cascade);
	// how far the camera gets before the map of a cascade is drawn anew, going as it did in the last frame [m]
	float Reach() const;
	// whether the map of the cascade stays the one drawn in an earlier frame (gfx.shadow.cascade.interval), from the camera Drawncamera:
	// it holds what the cascade set up last covers. not for cascades fitted to the depth of the view, which changes with every frame
	bool Keeps(std::size_t Cascade, unsigned int Frame, opengl_camera const &Drawncamera) const;
	// the cascade set up last is drawn in the frame. Keep: its scenery may be kept for the next ones
	void Drawn(std::size_t Cascade, unsigned int Frame, bool Keep);
	// the vehicles left out of the kept scenery of the cascade, to be drawn over it: those which moved when it was drawn
	std::vector<TDynamicObject *> const &Apart(std::size_t Cascade) const
	{
		return apart[Cascade];
	}
	// the vehicles on the move which weren't when the kept scenery of the cascade was drawn: with one of them on its map it can't stay
	std::vector<TDynamicObject *> MovedOff(std::size_t Cascade) const;
	// the part of the map of the cascade to take from its kept scenery before the vehicles are drawn at Vehicles: where they are now and
	// where they were drawn last, or all of it once the scenery was drawn anew
	MapArea Refresh(std::size_t Cascade, MapArea const &Vehicles, int Mapsize);
	// nothing drawn so far is kept
	void Forget()
	{
		frames.fill(std::nullopt);
	}

	// the corners of the area the map of the cascade set up next is to cover (gfx.shadow.sdsm), null: the whole slice. they are kept by
	// the caller until the cascade is set up
	void Cover(std::array<glm::vec3, 8> const *Area)
	{
		area = Area;
	}
	// how much farther out than the view the cascade set up next takes its casters [m] (Reach())
	void TakeCastersWithin(float const Reach)
	{
		reach = Reach;
	}
	// what the last shadow pass did, for the debug panel
	shadow_fit::fit_state const &State() const
	{
		return state;
	}
	// the same, for the fit of the cascades to the depth of the view to put down what it did
	shadow_fit::fit_state &State()
	{
		return state;
	}

  private:
	std::array<glm::vec3, 8> const *area{nullptr}; // Cover()
	float reach{0.f}; // TakeCastersWithin()
	shadow_fit::fit_state state;
	// of the cascade set up last: the slice of the views (around camera in the axes of the world), the corners of the view up to its
	// far end, the sizes of the whole slice and of the map as drawn, and how far out of the outline of the corners its sides lie
	std::vector<glm::vec4> slice;
	std::vector<glm::vec4> receivers;
	glm::dvec3 camera{0.0};
	float slicesize{0.f};
	float drawnsize{0.f};
	float sidemargin{0.f};
	// the frames the maps were drawn in, none for a map which holds nothing to keep, and the parts the vehicles were drawn at last
	std::array<std::optional<unsigned int>, gl::MAX_CASCADES> frames;
	std::array<MapArea, gl::MAX_CASCADES> vehicleareas{};
	std::vector<TDynamicObject *> moving;
	std::array<std::vector<TDynamicObject *>, gl::MAX_CASCADES> apart;
	glm::dvec3 lastcamera{0.0};
	float travel{0.f}; // of the camera since the last frame, m
};

} // namespace gfx
