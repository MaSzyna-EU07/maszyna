/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "rendering/common/passcamera.h"

#include "rendering/common/passprojection.h"
#include "rendering/openglcamera.h"
#include "utilities/Globals.h"

#include <algorithm>
#include <array>

void gfx::PlaceColourCamera(opengl_camera &Camera, glm::dmat4 &View, bool const Ignoredebug, bool const Headset)
{
	TCamera const &source{((false == DebugCameraFlag) || Ignoredebug) ? Global.pCamera : Global.pDebugCamera};
	Camera.position() = source.Pos;
	source.SetMatrix(View);
	if (!Global.headtrack_conf.magic_window || Headset)
	{
		Camera.position() += Global.viewport_move * glm::mat3(View);
		View = glm::dmat4(glm::inverse(Global.viewport_rotate)) * View;
	}
}

gfx::ColourDepths gfx::ColourRange(float const Range, float const Fogrange, float const Near, float const Far)
{
	// optimization: don't bother drawing things completely blended with the background
	// but ensure at least 2 km range to account for signals and lights
	auto const range{std::max(2000.f, std::min(Range, Fogrange * 2))};
	auto const farplane{Far > 1.f ? Far : range * Far};
	auto const relative{Near > 0.f ? Near * farplane : 0.1f * Global.ZoomFactor};
	return {.range = range, .nearplane = (Near > 1.f ? Near : relative), .farplane = farplane};
}

void gfx::SetReflectionFace(opengl_camera &Camera, glm::dmat4 &View, glm::mat4 &Frustum, int const Face, glm::dvec3 const &Place, float const Far)
{
	static std::array<glm::dvec3, 6> const targets{{{1.0, 0.0, 0.0}, {-1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, -1.0, 0.0}, {0.0, 0.0, 1.0}, {0.0, 0.0, -1.0}}};
	static std::array<glm::dvec3, 6> const ups{{{0.0, -1.0, 0.0}, {0.0, -1.0, 0.0}, {0.0, 0.0, 1.0}, {0.0, 0.0, -1.0}, {0.0, -1.0, 0.0}, {0.0, -1.0, 0.0}}};
	auto const face{static_cast<std::size_t>(Face)};
	Camera.position() = Place;
	View *= glm::lookAt(Place, Place + targets[face], ups[face]);
	viewport_proj_config const screen{{-0.5f, -0.5f, -0.5f}, {0.5f, -0.5f, -0.5f}, {-0.5f, 0.5f, -0.5f}, {0.0f, 0.0f, 0.0f}};
	Camera.projection() = PerspectiveProjection(screen, 0.1f * Global.ZoomFactor, Far, Frustum);
}
