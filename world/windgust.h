#pragma once

// the gusts of the wind over the land (gfx.wind.gusts): one field of them which the trees of TreeGenX (tree_sway.glsl) and the
// grass (grass_plant.glsl) both sway in, so a gust runs through a field and the crowns beside it at once. the field stands still in
// the air and the wind carries it (its place, Carried(), worked out once a frame by simulation::Environment), so the gusts go
// with the wind wherever it turns. it repeats every gustPeriod metres: each of its waves goes a whole number of times over
// gustPeriod, so a place in the world, less the whole gustPeriods of it, is all a shader needs, and the numbers stay small wherever
// the scenery is. wind_gust.glsl is the same sum on the gpu: a change here is a change there

#include <cmath>
#include <numbers>

#include <glm/glm.hpp>

namespace wind
{

inline constexpr double gustPeriod{256.0};

// how far the wind has carried the gusts, metres in x and z of the world, wrapped to gustPeriod. scroll: as far as it had;
// velocity: of the wind, m/s; seconds: since then
inline glm::dvec2 Carried(glm::dvec2 const &scroll, glm::vec3 const &velocity, double const seconds)
{
	auto const moved{scroll + glm::dvec2{velocity.x, velocity.z} * seconds};
	return moved - glm::floor(moved / gustPeriod) * gustPeriod;
}

// how much of a gust blows at place: 0 a lull .. 1 a gust. place: x and z of the world less the gusts carried (Carried()), m; any
// whole gustPeriods of it make no difference
inline float Gust(glm::vec2 const &place)
{
	constexpr auto turn{2.f * std::numbers::pi_v<float> / static_cast<float>(gustPeriod)};
	auto const wave{0.5f * std::sin(glm::dot(place, glm::vec2{3.f, 1.f} * turn))
	                + 0.3f * std::sin(glm::dot(place, glm::vec2{-2.f, 5.f} * turn) + 1.3f)
	                + 0.2f * std::sin(glm::dot(place, glm::vec2{7.f, -4.f} * turn) + 4.1f)};
	return glm::smoothstep(-0.3f, 0.7f, wave);
}

} // namespace wind
