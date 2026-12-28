/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "rendering/common/snowdrifts.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdlib>
#include <format>

#include "environment/weather.h"
#include "rendering/common/skyocclusion.h"
#include "simulation/simulationenvironment.h"
#include "utilities/globalgraphics.h"

namespace
{

// the drifts worked out again a strip of the maps a frame, all of them in so many frames
int const SNOW_STRIPS{4};
// texels the camera goes before the drifts around it are worked out again (they fade out towards the edge of the maps by it)
int const SNOW_MOVE_TEXELS{4};
// what the snow changes by before the drifts are worked out again: m of depth, the share drifted, m/s of the drifting wind
float const SNOW_DEPTH_STEP{0.002f};
float const SNOW_DRIFT_STEP{0.01f};
float const SNOW_WIND_STEP{0.25f};
// m up and down from the camera a block of the surface is taken to reach: the heights are on the gpu only
float const SNOW_HEIGHT_REACH{5000.f};

double wrap(double const Value, double const Size)
{
	auto const result{std::fmod(Value, Size)};
	return (result < 0.0) ? result + Size : result;
}

// the step from From to To in the toroidal maps of Side texels, the shorter way round
int toroidalStep(int const From, int const To, int const Side)
{
	auto const half{Side / 2};
	return (((To - From + half) % Side) + Side) % Side - half;
}

// the planes of the left, right, bottom and top of the view of Viewprojection (the clip space -w..w); a point is inside them where
// dot(xyz, plane.xyz) + plane.w >= 0. the near and the far planes are left out: the depth is reversed and the far one infinite
std::array<glm::vec4, 4> sidePlanes(glm::mat4 const &Viewprojection)
{
	auto const row = [&Viewprojection](int const Row) { return glm::vec4{Viewprojection[0][Row], Viewprojection[1][Row], Viewprojection[2][Row], Viewprojection[3][Row]}; };
	auto const w{row(3)};
	return {w + row(0), w - row(0), w + row(1), w - row(1)};
}

// a box Low..High is at least partly inside all of the Planes
bool boxSeen(std::array<glm::vec4, 4> const &Planes, glm::vec3 const &Low, glm::vec3 const &High)
{
	return std::ranges::all_of(Planes, [&Low, &High](glm::vec4 const &Plane) {
		glm::vec3 const farthest{Plane.x >= 0.f ? High.x : Low.x, Plane.y >= 0.f ? High.y : Low.y, Plane.z >= 0.f ? High.z : Low.z};
		return glm::dot(glm::vec3{Plane}, farthest) + Plane.w >= 0.f;
	});
}

} // namespace

namespace gfx
{

bool SnowDrifts::SnowingScenery()
{
	auto const &snow{simulation::Environment.weather().snow()};
	return (Global.gfx_snow > 0) && ((snow.depth() > 0.0005f) || (snow.plaster() > 0.01f));
}

int SnowDrifts::BlocksAcross(int const Across)
{
	return (Across - 1 + BLOCK - 1) / BLOCK;
}

bool SnowDrifts::changed(std::uint32_t const Revision, glm::ivec2 const &Camera, SnowKey const &Key) const
{
	if (Revision != revision)
		return true;
	if (auto const moved{std::max(std::abs(toroidalStep(camera.x, Camera.x, side)), std::abs(toroidalStep(camera.y, Camera.y, side)))}; moved >= SNOW_MOVE_TEXELS)
		return true;
	return (std::abs(Key.depth - key.depth) > SNOW_DEPTH_STEP) || (std::abs(Key.drift - key.drift) > SNOW_DRIFT_STEP) || (glm::length(Key.wind - key.wind) > SNOW_WIND_STEP);
}

void SnowDrifts::Reset()
{
	active = false;
	valid = false;
}

SnowDrifts::Work SnowDrifts::Plan(sky_occlusion const &Maps, glm::dvec3 const &Camera, int const Side)
{
	if (Side != side)
	{
		// new cells: worked out all over again
		side = Side;
		active = false;
		valid = false;
	}
	// the texel of the camera in the toroidal maps, as gfx::sky_occlusion::setup_scene() places it
	texel = Maps.map_texel();
	auto const texelsize{static_cast<double>(texel)};
	auto const size{static_cast<double>(Maps.map_size())};
	auto const place{Maps.to_map(Camera)};
	glm::ivec2 const here{static_cast<int>(std::floor(wrap(place.x, size) / texelsize)), static_cast<int>(std::floor(wrap(place.z, size) / texelsize))};
	auto const &snow{simulation::Environment.weather().snow()};
	SnowKey const now{snow.depth(), snow.drift(), snow.drift_wind()};
	auto const maps{Maps.revision()};
	Work work;
	work.camera = here;
	// the first drifts, and the ones of a place the camera jumped to, all at once
	if (auto const jumped{valid && (std::max(std::abs(toroidalStep(camera.x, here.x, side)), std::abs(toroidalStep(camera.y, here.y, side))) > side / 4)}; (false == valid) || jumped)
	{
		work.first = 0;
		work.rows = side;
		valid = true;
		stripsLeft = 0;
		revision = maps;
		camera = here;
		key = now;
	}
	else
	{
		// a change starts the strips over, from the one next in turn
		if (changed(maps, here, now))
		{
			stripsLeft = SNOW_STRIPS;
			revision = maps;
			camera = here;
			key = now;
		}
		if (stripsLeft > 0)
		{
			auto const rows{(side + SNOW_STRIPS - 1) / SNOW_STRIPS};
			work.first = strip * rows;
			work.rows = std::min(rows, side - work.first);
			strip = (strip + 1) % SNOW_STRIPS;
			--stripsLeft;
		}
	}
	active = true;
	// the grid of the surface covers the filled part of the maps
	across = std::min(side, static_cast<int>(2.f * Maps.map_reach() / texel) + 1);
	return work;
}

bool SnowDrifts::Drawn() const
{
	return active && (Global.gfx_snow >= 2) && (across > 1) && (simulation::Environment.weather().snow().depth() > 0.02f);
}

void SnowDrifts::VisibleBlocks(glm::mat4 const &Viewprojection, std::vector<int> &Firsts, std::vector<int> &Counts) const
{
	Firsts.clear();
	Counts.clear();
	auto const planes{sidePlanes(Viewprojection)};
	auto const blocks{BlocksAcross(across)};
	auto const vertices{BLOCK * BLOCK * 6};
	auto const half{across / 2};
	for (int by = 0; by < blocks; ++by)
	{
		for (int bx = 0; bx < blocks; ++bx)
		{
			// a vertex lies within half a texel of its place relative to the camera; a texel of margin
			glm::vec3 const low{static_cast<float>(bx * BLOCK - half - 1) * texel, -SNOW_HEIGHT_REACH, static_cast<float>(by * BLOCK - half - 1) * texel};
			if (glm::vec3 const high{static_cast<float>((bx + 1) * BLOCK - half + 1) * texel, SNOW_HEIGHT_REACH, static_cast<float>((by + 1) * BLOCK - half + 1) * texel}; false == boxSeen(planes, low, high))
				continue;
			auto const first{(by * blocks + bx) * vertices};
			if ((false == Counts.empty()) && (Firsts.back() + Counts.back() == first))
				Counts.back() += vertices;
			else
			{
				Firsts.emplace_back(first);
				Counts.emplace_back(vertices);
			}
		}
	}
}

std::string SnowDrifts::Info() const
{
	auto const &snow{simulation::Environment.weather().snow()};
	return std::format("snow: {:.2f} m, drifts {:.0f}%, loose {:.0f}%, wet {:.0f}%, blowing {:.0f}%, wire ice {:.1f} mm{}", snow.depth(), snow.drift() * 100.f, snow.fresh() * 100.f, snow.wetness() * 100.f,
	                   snow.blowing() * 100.f, snow.wire_ice() * 1000.f, active ? "" : " (no drifts)");
}

} // namespace gfx
