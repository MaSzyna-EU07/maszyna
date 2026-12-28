/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "rendering/common/suncascades.h"

#include "rendering/common/castersides.h"
#include "rendering/common/passprojection.h"
#include "rendering/openglcamera.h"
#include "utilities/globalgraphics.h"
#include "utilities/utilities.h"

#include <algorithm>
#include <iterator>
#include <utility>

namespace gfx
{

void CascadeSlice::Add(opengl_camera &View, opengl_camera &Receivers)
{
	auto const &viewpoints{View.frustum_points()};
	points.insert(points.end(), viewpoints.begin(), viewpoints.end());
	auto const &receiverpoints{Receivers.frustum_points()};
	receivers.insert(receivers.end(), receiverpoints.begin(), receiverpoints.end());
	cameras += View.position();
	++count;
}

glm::dvec3 CascadeSlice::Camera() const
{
	return cameras / static_cast<double>(std::max<std::size_t>(count, 1));
}

SunCascades::View SunCascades::SetUp(CascadeSlice Slice, glm::vec3 const &Sun, float const Depth, float const Mapsize)
{
	auto &points{Slice.points};
	auto const lightrotation{shadow_fit::light_rotation(Sun)};
	camera = Slice.Camera();
	// ...a cascade fitted to the depth of the view (gfx.shadow.sdsm) covers the area of the pixels it takes, within the slice of the
	// view...
	auto step{shadow_fit::fit_slice(points, area, lightrotation, slicesize)};
	// the slice the cascade is to hold, for the map of an earlier frame (shadow_fit::keep_cascade())
	slice = points;
	// ...modelview matrix: determine the centre of frustum chunk in world space...
	glm::vec3 low;
	glm::vec3 high;
	bounding_box(low, high, std::begin(points), std::end(points));
	auto const centre = (low + high) * 0.5f;
	// ...cap the vertical angle to keep shadows from getting too long...
	auto const lightvector{shadow_fit::light_vector(Sun)};
	// ...place the light source at the calculated centre and setup world space light view matrix...
	View view;
	view.position = camera + glm::dvec3{centre};
	view.modelview *= glm::lookAt(view.position, view.position + glm::dvec3{lightvector}, glm::dvec3{shadow_fit::light_up()});
	// ...projection matrix: calculate boundaries of the frustum chunk in light space...
	auto const lightviewmatrix = glm::translate(glm::mat4{glm::mat3{view.modelview}}, -centre);
	for (auto &point : points)
	{
		point = lightviewmatrix * point;
	}
	bounding_box(low, high, std::begin(points), std::end(points));
	// quantize the frustum points and add some padding, to reduce shadow shimmer on scale changes
	if (step <= 0.f)
	{
		step = std::min(Depth, 50.f);
	}
	low = step * glm::floor(low * (1.f / step));
	high = step * glm::ceil(high * (1.f / step));
	drawnsize = std::max(high.x - low.x, high.y - low.y);
	// ...use the dimensions to set up light projection boundaries...
	view.projection = OrthoProjection(low.x, high.x, low.y, high.y, low.z - 500.f, high.z + 500.f);
	view.frustum = OrthoFrustum(low.x, high.x, low.y, high.y, low.z - 500.f, high.z + 500.f);
	// ... and adjust the projection to sample complete shadow map texels:
	// get coordinates for a sample texel...
	auto texel = glm::vec2{view.projection * glm::mat4{view.modelview} * glm::vec4{0.f, 0.f, 0.f, 1.f}};
	// ...convert result from clip space to texture coordinates, and calculate adjustment...
	texel *= Mapsize * 0.5f;
	auto adjustment = glm::round(texel) - texel;
	// ...transform coordinate change back to homogenous light space...
	adjustment /= Mapsize * 0.5f;
	// ... and bake the adjustment into the projection matrix
	view.projection = glm::translate(glm::mat4{1.f}, glm::vec3{adjustment, 0.f}) * view.projection;
	// the casters whose shadows can't fall on that view are left out, with the map of an earlier frame kept only while they hold it
	receivers = std::move(Slice.receivers);
	sidemargin = CasterMargin(drawnsize, Mapsize);
	view.sides = CasterSides(receivers, camera, lightrotation, sidemargin + reach, cFrustum::max_sides);
	return view;
}

MapArea MapArea::With(MapArea const &Other) const
{
	if (Empty())
		return Other;
	if (Other.Empty())
		return *this;
	auto const low{glm::min(corner, Other.corner)};
	return {low, glm::max(corner + size, Other.corner + Other.size) - low};
}

MapArea SphereArea(glm::mat4 const &Light, glm::vec3 const &Place, float const Radius, int const Mapsize)
{
	auto const middle{glm::vec2{Light * glm::vec4{Place, 1.f}}};
	// the light is orthographic: a metre is as long all over the map
	auto const reach{Radius * glm::vec2{glm::length(glm::vec3{Light[0][0], Light[1][0], Light[2][0]}), glm::length(glm::vec3{Light[0][1], Light[1][1], Light[2][1]})}};
	auto const texels{0.5f * static_cast<float>(Mapsize)};
	// a texel more on each side for the edges of the triangles
	auto const low{glm::clamp(glm::ivec2{glm::floor((middle - reach + 1.f) * texels)} - 1, 0, Mapsize)};
	auto const high{glm::clamp(glm::ivec2{glm::ceil((middle + reach + 1.f) * texels)} + 1, 0, Mapsize)};
	return {low, high - low};
}

void SunCascades::Begin(std::array<float, gl::MAX_CASCADES + 1> const &Splits, glm::dvec3 const &Camera, std::vector<TDynamicObject *> Moving)
{
	moving = std::move(Moving);
	travel = static_cast<float>(glm::length(Camera - lastcamera));
	lastcamera = Camera;
	state.splits = Splits;
	state.kept.fill(true);
}

bool SunCascades::Keeps(std::size_t const Cascade, unsigned int const Frame, opengl_camera const &Drawncamera) const
{
	return shadow_fit::keep_cascade(Cascade, Frame, frames[Cascade], Drawncamera, slice, camera) && SidesHold(Drawncamera.frustum().sides(), receivers, camera, 0.5f * sidemargin);
}

bool SunCascades::InParts(std::size_t const Cascade)
{
	return (Cascade > 0) && (Global.gfx_shadow_cascade_interval > 1);
}

float SunCascades::Reach() const
{
	// a camera put somewhere else (a jump of tens of metres) isn't going anywhere
	auto constexpr fastest{10.f};
	return (travel < fastest ? 1.25f * travel * static_cast<float>(Global.gfx_shadow_cascade_interval) : 0.f);
}

MapArea SunCascades::Refresh(std::size_t const Cascade, MapArea const &Vehicles, int const Mapsize)
{
	auto const drawn{std::exchange(vehicleareas[Cascade], Vehicles)};
	return (state.kept[Cascade] ? drawn.With(Vehicles) : MapArea{glm::ivec2{0}, glm::ivec2{Mapsize}});
}

std::vector<TDynamicObject *> SunCascades::MovedOff(std::size_t const Cascade) const
{
	std::vector<TDynamicObject *> vehicles;
	std::ranges::set_difference(moving, apart[Cascade], std::back_inserter(vehicles));
	return vehicles;
}

void SunCascades::Drawn(std::size_t const Cascade, unsigned int const Frame, bool const Keep)
{
	state.kept[Cascade] = false;
	state.slice[Cascade] = slicesize;
	state.drawn[Cascade] = drawnsize;
	frames[Cascade] = (Keep ? std::optional<unsigned int>{Frame} : std::nullopt);
	apart[Cascade] = moving;
}

} // namespace gfx
