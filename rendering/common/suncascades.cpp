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
#include "utilities/utilities.h"

#include <algorithm>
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
	view.sides = CasterSides(receivers, camera, lightrotation, sidemargin, cFrustum::max_sides);
	return view;
}

void SunCascades::Begin(std::array<float, gl::MAX_CASCADES + 1> const &Splits)
{
	state.splits = Splits;
	state.kept.fill(false);
}

bool SunCascades::Keeps(std::size_t const Cascade, unsigned int const Frame, opengl_camera const &Drawncamera)
{
	if ((false == shadow_fit::keep_cascade(Cascade, Frame, frames[Cascade], Drawncamera, slice, camera, cameras[Cascade])) || (false == SidesHold(Drawncamera.frustum().sides(), receivers, camera, 0.5f * sidemargin)))
	{
		return false;
	}
	state.kept[Cascade] = true;
	return true;
}

void SunCascades::Drawn(std::size_t const Cascade, unsigned int const Frame, bool const Shadows)
{
	state.slice[Cascade] = slicesize;
	state.drawn[Cascade] = drawnsize;
	frames[Cascade] = (Shadows ? std::optional<unsigned int>{Frame} : std::nullopt);
	cameras[Cascade] = camera;
}

} // namespace gfx
