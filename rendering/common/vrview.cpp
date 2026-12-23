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

#include <glm/gtc/matrix_transform.hpp>

#include <algorithm>
#include <array>
#include <cmath>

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

bool within(std::span<glm::vec2 const, 3> const Triangle, glm::vec2 const &Point)
{
	auto const side = [&Triangle, &Point](std::size_t const Corner) {
		auto const along{Triangle[(Corner + 1) % Triangle.size()] - Triangle[Corner]};
		auto const to{Point - Triangle[Corner]};
		return along.x * to.y - along.y * to.x;
	};
	std::array const sides{side(0), side(1), side(2)};
	return std::ranges::all_of(sides, [](float const Side) { return Side > 0.f; }) || std::ranges::all_of(sides, [](float const Side) { return Side < 0.f; });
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

glm::mat4 gfx::ProjectionFromEye(glm::mat4 const &Projection)
{
	// the eye is where the lines through the picture meet: the first, the second and the fourth coordinate are 0 there
	auto const row = [&Projection](glm::length_t const Row) { return glm::vec3{Projection[0][Row], Projection[1][Row], Projection[2][Row]}; };
	auto const lines{glm::transpose(glm::mat3{row(0), row(1), row(3)})};
	glm::vec3 const beside{Projection[3][0], Projection[3][1], Projection[3][3]};
	// a view without perspective has no such place
	if ((beside == glm::vec3{0.f}) || (row(3) == glm::vec3{0.f}))
	{
		return Projection;
	}
	return glm::translate(Projection, glm::inverse(lines) * -beside);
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

void gfx::vr_window::Eye(glm::vec4 const &Fov, std::vector<glm::vec2> const &Hidden)
{
	fov = Fov;
	hidden = Hidden;
	aspect = 0.f;
}

// whether all of the edge of the view is in what the eye sees
bool gfx::vr_window::seen(glm::mat3 const &View) const
{
	constexpr int steps{4}; // of each side
	for (auto i{0}; i < 4 * steps; ++i)
	{
		auto const along{static_cast<float>(i % steps) / static_cast<float>(steps)};
		std::array const edge{glm::vec2{along, 0.f}, glm::vec2{1.f, along}, glm::vec2{1.f - along, 1.f}, glm::vec2{0.f, 1.f - along}};
		auto const place{View * glm::vec3{edge[static_cast<std::size_t>(i / steps)], 1.f}};
		glm::vec2 const point{place.x / place.z, place.y / place.z};
		if ((place.z <= 0.f) || (std::min(point.x, point.y) < 0.f) || (std::max(point.x, point.y) > 1.f))
		{
			return false;
		}
		for (std::size_t corner = 0; corner + 2 < hidden.size(); corner += 3)
		{
			if (within(std::span<glm::vec2 const>{hidden}.subspan(corner).first<3>(), point))
			{
				return false;
			}
		}
	}
	return true;
}

glm::mat3 gfx::vr_window::View(float const Aspect, glm::quat const &Orientation, float const Passed, float const Smoothing)
{
	glm::vec2 const low{fov.x, fov.y};
	glm::vec2 const size{glm::vec2{fov.z, fov.w} - low};
	if (Aspect != aspect)
	{
		aspect = Aspect;
		auto const part{VrWindowPart(fov, Aspect, hidden)};
		half = glm::vec2{part.z - part.x, part.w - part.y} * size * 0.5f;
	}
	constexpr float narrower{0.75f};
	auto const reach{Smoothing > 0.f ? half * narrower : half};
	// from the window to a direction of the view, z ahead, and from a direction of the eye to its picture
	glm::mat3 const window{glm::vec3{2.f * reach.x, 0.f, 0.f}, glm::vec3{0.f, 2.f * reach.y, 0.f}, glm::vec3{-reach, 1.f}};
	glm::mat3 const picture{glm::vec3{1.f / size.x, 0.f, 0.f}, glm::vec3{0.f, 1.f / size.y, 0.f}, glm::vec3{-low / size, 1.f}};
	// the axes of the headset look along -z
	glm::mat3 const ahead{glm::vec3{1.f, 0.f, 0.f}, glm::vec3{0.f, 1.f, 0.f}, glm::vec3{0.f, 0.f, -1.f}};
	auto const turned = [&](glm::quat const &View) { return picture * ahead * glm::mat3_cast(glm::inverse(Orientation) * View) * ahead * window; };
	if ((Smoothing <= 0.f) || (false == shown.has_value()))
	{
		shown = Orientation;
		return turned(Orientation);
	}
	auto const followed{glm::slerp(*shown, Orientation, 1.f - std::exp(-std::max(Passed, 0.f) / Smoothing))};
	shown = followed;
	if (false == seen(turned(followed)))
	{
		// the head is too far ahead: the view is pulled along, as little as needed
		auto lagging{0.f};
		auto caught{1.f};
		constexpr int halvings{8};
		for (auto i{0}; i < halvings; ++i)
		{
			auto const middle{(lagging + caught) * 0.5f};
			(seen(turned(glm::slerp(followed, Orientation, middle))) ? caught : lagging) = middle;
		}
		shown = glm::slerp(followed, Orientation, caught);
	}
	return turned(*shown);
}
