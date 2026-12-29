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
#include <cmath>
#include <numbers>
#include <optional>
#include <vector>

#include <glm/glm.hpp>

class TDynamicObject;
class TSubModel;

namespace gfx
{

// a part of the cab the player is to find: a soft glow shines outwards from its outline, over the finished image. only what is seen of
// it glows. asked for anew for each frame (gfx_renderer::Highlight()); with nothing asked for nothing is drawn nor kept
struct highlight
{
	// how far the glow reaches, in the heights of the image
	static float constexpr reach{1.f / 30.f};

	std::vector<TSubModel *> parts; // of the model of the cab, each with the ones under it
	TDynamicObject const *vehicle{nullptr}; // whose cab it is
	// the box around the parts, in the space of the model
	glm::vec3 least{0.f};
	glm::vec3 most{0.f};
	float strength{1.f};
};

// the strength of the glow at a time in seconds: it breathes slowly and never goes out
inline float highlight_pulse(double const Time)
{
	double constexpr period{1.8};
	return 0.8f + 0.2f * static_cast<float>(std::sin(Time * 2.0 * std::numbers::pi / period));
}

// the part of the image the glow of a box may reach: the lower left corner and the upper right one, from 0 to 1. none out of the view.
// Clip: from the space of the box to the clip space. Aspect: the width of the image to its height
inline std::optional<glm::vec4> highlight_area(glm::mat4 const &Clip, glm::vec3 const &Least, glm::vec3 const &Most, float const Aspect)
{
	float constexpr nearest{0.01f};
	glm::vec2 least{1.f};
	glm::vec2 most{0.f};
	auto infront{0};
	for (int corner{0}; corner < 8; ++corner)
	{
		auto const point{Clip * glm::vec4{(corner & 1) != 0 ? Most.x : Least.x, (corner & 2) != 0 ? Most.y : Least.y, (corner & 4) != 0 ? Most.z : Least.z, 1.f}};
		if (point.w < nearest)
			continue;
		++infront;
		auto const place{glm::vec2{point} / point.w * 0.5f + 0.5f};
		least = infront == 1 ? place : glm::min(least, place);
		most = infront == 1 ? place : glm::max(most, place);
	}
	if (infront == 0)
		return std::nullopt;
	if (infront < 8)
		return glm::vec4{0.f, 0.f, 1.f, 1.f}; // around the camera: it may be anywhere
	auto const margin{glm::vec2{highlight::reach / Aspect, highlight::reach} * 1.1f};
	least = glm::max(least - margin, glm::vec2{0.f});
	most = glm::min(most + margin, glm::vec2{1.f});
	if (least.x >= most.x || least.y >= most.y)
		return std::nullopt;
	return glm::vec4{least, most};
}

// what the shaders of the glow take (highlight.glsl of each renderer), for a mask of the given size in texels
inline std::array<glm::vec4, 2> highlight_params(glm::ivec2 const &Size, glm::vec4 const &Area, float const Strength)
{
	auto const size{glm::vec2{glm::max(Size, glm::ivec2{1})}};
	return {glm::vec4{1.f / size.x, 1.f / size.y, highlight::reach * size.y, Strength}, Area};
}

} // namespace gfx
