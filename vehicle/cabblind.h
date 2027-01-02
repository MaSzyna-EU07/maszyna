/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <glm/glm.hpp>

#include <algorithm>
#include <charconv>
#include <cmath>
#include <optional>
#include <span>
#include <string>
#include <string_view>

class TSubModel;

// the roller blinds of the cab (blind: in the .mmd): how far each is pulled down, from 0 rolled up to 1 all the way down. its model is
// neither moved nor scaled: what lies further along its axis than that part of its length isn't drawn (TSubModel::ClipAlong())
namespace cab_blinds
{

// blind: { <submodel> <axis> <length> manual } or blind: { <submodel> <axis> <length> cord <submodel of the cord> }
struct Definition
{
	std::string submodel;
	glm::vec3 axis{0.f}; // the way it's pulled down, in the space of the submodel, whose origin is at the roller
	float length{0.f}; // [m] from the roller to its end all the way down
	std::string cord; // the submodel which rolls it up; none for one pulled up by hand
};

// a way along an axis of a submodel: x, y or z with its sign, nothing for any other word
inline std::optional<glm::vec3> ParseAxis(std::string_view Word)
{
	auto const sign{Word.starts_with('-') ? -1.f : 1.f};
	if (Word.starts_with('-') || Word.starts_with('+'))
	{
		Word.remove_prefix(1);
	}
	if (Word == "x")
	{
		return glm::vec3{sign, 0.f, 0.f};
	}
	if (Word == "y")
	{
		return glm::vec3{0.f, sign, 0.f};
	}
	if (Word == "z")
	{
		return glm::vec3{0.f, 0.f, sign};
	}
	return std::nullopt;
}

// the definition from the words between its brackets, in lower case; nothing when they don't make one
inline std::optional<Definition> Parse(std::span<std::string const> const Words)
{
	if (Words.size() < 4)
	{
		return std::nullopt;
	}
	auto const withcord{Words[3] == "cord"};
	if ((false == withcord && Words[3] != "manual") || Words.size() != (withcord ? 5u : 4u))
	{
		return std::nullopt;
	}
	auto const axis{ParseAxis(Words[1])};
	auto length{0.f};
	auto const *end{Words[2].data() + Words[2].size()};
	auto const [rest, error]{std::from_chars(Words[2].data(), end, length)};
	if (false == axis.has_value() || error != std::errc{} || rest != end || false == std::isfinite(length) || length <= 0.f)
	{
		return std::nullopt;
	}
	return Definition{Words[0], *axis, length, withcord ? Words[4] : std::string{}};
}

// a blind of the cab loaded
struct Blind
{
	TSubModel *submodel{nullptr};
	TSubModel *cord{nullptr}; // none for one pulled up by hand
	glm::vec3 axis{0.f};
	float length{0.f}; // [m]
	bool rolling{false}; // the cord is held
	float shown{-1.f}; // the position the mesh was last cut at; negative before the first time
};

// how fast a blind rolls up with its cord held [m/s]
inline constexpr double roll_speed{0.3};

// the position after the cord of a blind Length metres long was held for Time seconds
inline float RolledUp(float const Position, float const Length, double const Time)
{
	return static_cast<float>(std::max(0.0, Position - roll_speed * Time / Length));
}

// the move of the cursor, in pixels with y down, which goes with a move by Way [m] of a thing at Place, both in the space of the camera
// (x to the right, y up, looking along -z). Fieldofview: up and down, in radians; Height: of the window in pixels
// with Way close to the line of sight the move would be next to none and the thing would jump, so it has a least length
inline glm::dvec2 OnScreen(glm::dvec3 const &Place, glm::dvec3 const &Way, double const Fieldofview, double const Height)
{
	constexpr double nearest{0.3}; // [m] closer than that, or behind the camera, it's taken as this far
	auto const depth{std::max(-Place.z, nearest)};
	auto const scale{0.5 * Height / std::tan(0.5 * Fieldofview)};
	glm::dvec2 const move{scale * (Way.x + Place.x * Way.z / depth) / depth, -scale * (Way.y + Place.y * Way.z / depth) / depth};
	auto const least{0.15 * Height};
	auto const length{glm::length(move)};
	if (length >= least)
	{
		return move;
	}
	return length > 1.0 ? move * (least / length) : glm::dvec2{0.0, least};
}

// a blind dragged with the mouse, from the press of the button to its release
class Drag
{
  public:
	// Travel: the move of the cursor which takes the blind from rolled up to all the way down. Downonly: one rolled up by its cord,
	// which the hand only pulls down
	Drag(glm::dvec2 const &Travel, float const Position, bool const Downonly) : travel{Travel}, position{Position}, downOnly{Downonly} {}

	// the cursor moved to the place. the first place is only where the drag starts from: as the cursor is hidden for the drag it can
	// be put elsewhere. returns: whether the blind moved
	bool Move(glm::dvec2 const &Cursor)
	{
		auto const before{last.value_or(Cursor)};
		last = Cursor;
		auto const way{glm::dot(Cursor - before, travel) / glm::dot(travel, travel)};
		auto const moved{static_cast<float>(std::clamp(position + (downOnly ? std::max(way, 0.0) : way), 0.0, 1.0))};
		if (moved == position)
		{
			return false;
		}
		position = moved;
		return true;
	}
	float Position() const { return position; }

  private:
	glm::dvec2 travel;
	float position;
	bool downOnly;
	std::optional<glm::dvec2> last; // where the cursor was
};

} // namespace cab_blinds
