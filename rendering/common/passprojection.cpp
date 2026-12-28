/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "rendering/common/passprojection.h"

#include "rendering/openglcamera.h"
#include "utilities/Globals.h"

#include <algorithm>
#include <cmath>

namespace
{

// the depth 1..-1 of the usual projections turned to 1..0 (clip_control)
glm::mat4 const depthRange{1.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f, 0.0f, -0.5f, 0.0f, 0.0f, 0.0f, 0.5f, 1.0f};
// 1..-1 NDC xy coordinates to 1..0 (the z is 1..0 already)
glm::mat4 const textureRange{0.5f, 0.0f, 0.0f, 0.0f, 0.0f, 0.5f, 0.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f, 0.5f, 0.5f, 0.0f, 1.0f};

} // namespace

glm::mat4 gfx::PerspectiveProjection(viewport_proj_config const &Screen, float const Near, float const Far, glm::mat4 &Frustum)
{
	auto const screenright{glm::normalize(Screen.pb - Screen.pa)};
	auto const screenup{glm::normalize(Screen.pc - Screen.pa)};
	auto const screennormal{glm::normalize(glm::cross(screenright, screenup))};

	glm::mat4 rotation{1.f};
	rotation[0] = glm::vec4(screenright, 0.0f);
	rotation[1] = glm::vec4(screenup, 0.0f);
	rotation[2] = glm::vec4(screennormal, 0.0f);
	rotation = glm::transpose(rotation);

	auto const lowerleft{Screen.pa - Screen.pe};
	auto const lowerright{Screen.pb - Screen.pe};
	auto const upperleft{Screen.pc - Screen.pe};
	auto const distance{-glm::dot(lowerleft, screennormal)};
	auto const left{glm::dot(screenright, lowerleft) * Near / distance};
	auto const right{glm::dot(screenright, lowerright) * Near / distance};
	auto const bottom{glm::dot(screenup, lowerleft) * Near / distance};
	auto const top{glm::dot(screenup, upperleft) * Near / distance};

	auto projection{glm::frustum(left, right, bottom, top, Near, Far)};
	Frustum = glm::translate(projection * rotation, -Screen.pe);

	projection[2][2] = -1.0f;
	projection[3][2] = -2.0f * Near;
	projection = depthRange * projection;
	return glm::translate(projection * rotation, -Screen.pe);
}

glm::mat4 gfx::PerspectiveProjection(float const Fieldofview, float const Aspect, float const Near)
{
	auto const scale{1.0f / std::tan(Fieldofview / 2.0f)};
	return glm::mat4{scale / Aspect, 0.0f, 0.0f, 0.0f, 0.0f, scale, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, -1.0f, 0.0f, 0.0f, Near, 0.0f};
}

glm::mat4 gfx::OrthoProjection(float const Left, float const Right, float const Bottom, float const Top, float const Near, float const Far)
{
	return depthRange * glm::ortho(Left, Right, Bottom, Top, Near, Far);
}

glm::mat4 gfx::OrthoFrustum(float const Left, float const Right, float const Bottom, float const Top, float const Near, float const Far)
{
	return glm::ortho(Left, Right, Bottom, Top, Near, Far);
}

void gfx::EditorOrthoProjection(bool const Main, float const Far, glm::mat4 &Projection, glm::mat4 &Frustum)
{
	if (false == (EditorModeFlag && Global.EditorOrtho && Main))
	{
		return;
	}
	auto const height{Global.EditorOrthoExtent};
	auto const width{height * Global.window_size.x / std::max(1.f, static_cast<float>(Global.window_size.y))};
	Projection = OrthoProjection(-width, width, -height, height, -Far, Far);
	Frustum = OrthoFrustum(-width, width, -height, height, -Far, Far);
}

viewport_proj_config gfx::WindowScreen(glm::ivec2 const &Size, float const Fieldofview)
{
	auto const half{glm::vec2(glm::max(Size, glm::ivec2{1})) / 2.0f};
	auto const distance{half.y / glm::tan(Fieldofview / 2.0f)};
	return {glm::vec3(-half.x, -half.y, -distance), glm::vec3(half.x, -half.y, -distance), glm::vec3(-half.x, half.y, -distance), glm::vec3(0.0f, 0.0f, 0.0f)};
}

bool gfx::DepthGivesDistance(glm::mat4 const &Projection)
{
	return (Projection[2][3] != 0.f) && (Projection[2][2] == 0.f) && (Projection[3][2] > 0.f);
}

glm::mat4 gfx::ShadowMapMatrix(glm::mat4 const &Projection, glm::mat3 const &Rotation, glm::dvec3 const &Place, opengl_camera const &Camera)
{
	// NOTE: the translations are left out of the matrices of the cameras to remove the jitter of large (and unneeded, as only the
	// offset is) transformations back and forth
	auto const view{glm::mat3{Camera.modelview()}};
	return textureRange * Projection * glm::translate(glm::mat4{Rotation}, glm::vec3{Camera.position() - Place}) * glm::mat4{glm::inverse(view)};
}
