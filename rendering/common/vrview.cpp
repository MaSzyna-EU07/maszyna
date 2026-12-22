/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "rendering/common/vrview.h"

#include <algorithm>
#include <array>

namespace
{

// whether a triangle and the box from Low to High have more than their edges in common
bool overlap(std::span<glm::vec2 const, 3> const Triangle, glm::vec2 const &Low, glm::vec2 const &High)
{
	std::array const box{Low, glm::vec2{High.x, Low.y}, High, glm::vec2{Low.x, High.y}};
	// they're apart when they are along one of the axes of the box, or across one of the sides of the triangle
	auto const apart = [&Triangle, &box](glm::vec2 const &Axis) {
		auto const along = [&Axis](glm::vec2 const &Point) { return glm::dot(Point, Axis); };
		auto const [first, last]{std::ranges::minmax(Triangle, {}, along)};
		auto const [from, to]{std::ranges::minmax(box, {}, along)};
		return (along(last) <= along(from)) || (along(first) >= along(to));
	};
	if (apart({1.f, 0.f}) || apart({0.f, 1.f}))
	{
		return false;
	}
	for (std::size_t i = 0; i < Triangle.size(); ++i)
	{
		if (auto const side{Triangle[(i + 1) % Triangle.size()] - Triangle[i]}; apart({-side.y, side.x}))
		{
			return false;
		}
	}
	return true;
}

} // namespace

gfx::vr_pick_view gfx::VrPickView(glm::mat4 const &Transform, glm::dvec3 &Position, glm::dmat4 &View)
{
	Position += glm::vec3(Transform[3]) * glm::mat3(View);
	View = glm::dmat4(glm::inverse(glm::mat3(Transform))) * View;

	vr_pick_view pick;
	pick.znear = 0.01f;
	pick.zfar = 10.0f;
	float const fovy = glm::radians(3.0f);
	glm::vec2 const screen_h = glm::vec2(1000.0f, 1000.0f) / 2.0f;
	float const dist = screen_h.y / glm::tan(fovy / 2.0f);
	pick.projection.pa = glm::vec3(-screen_h.x, -screen_h.y, -dist);
	pick.projection.pb = glm::vec3(screen_h.x, -screen_h.y, -dist);
	pick.projection.pc = glm::vec3(-screen_h.x, screen_h.y, -dist);
	pick.projection.pe = glm::vec3(0.0f, 0.0f, 0.0f);
	return pick;
}

glm::vec4 gfx::VrWindowPart(glm::vec4 const &Fov, float const Aspect, std::span<glm::vec2 const> const Hidden)
{
	glm::vec2 const low{Fov.x, Fov.y};
	glm::vec2 const size{glm::vec2{Fov.z, Fov.w} - low};
	glm::vec2 const centre{-low / size};
	// half of the largest part there would be without the hidden area
	auto const height{std::min(std::min(-Fov.y, Fov.w), std::min(-Fov.x, Fov.z) / Aspect)};
	glm::vec2 const half{glm::vec2{height * Aspect, height} / size};
	auto const clear = [&centre, &half, &Hidden](float const Share) {
		for (std::size_t i = 0; i + 2 < Hidden.size(); i += 3)
		{
			if (overlap(Hidden.subspan(i).first<3>(), centre - half * Share, centre + half * Share))
			{
				return false;
			}
		}
		return true;
	};
	auto share{1.f};
	if (false == clear(share))
	{
		// a hidden area which leaves next to nothing isn't one to go by
		constexpr float least{0.3f};
		constexpr int halvings{12};
		auto from{least};
		for (auto i{0}; i < halvings; ++i)
		{
			auto const middle{(from + share) * 0.5f};
			(clear(middle) ? from : share) = middle;
		}
		share = from;
	}
	return {centre - half * share, centre + half * share};
}
