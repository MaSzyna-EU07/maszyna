/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <algorithm>
#include <cstddef>
#include <map>
#include <vector>

// the cap on the particles of the smoke simulated on the processor (gfx.smoke.gpu no, or no programs for the one of the graphics
// card, which has a cap of its own: rendering/common/gpuparticles.cpp) drawn in a view
namespace particle_cap
{

// the particles drawn in a view at most, all the sources together. the snow whirled up at gfx.snow.wake medium takes up to 32
// sources of 700 (snow_wake::DetailOf()), which leaves over 10000: 20 sources at the 500 a source has at most (smoke_source::
// initialize()), or 50 locomotives at the 200 the ST44's has. at 6 vertices of 36 bytes each it's 7 MiB, under a half of what the
// Vulkan renderer has for such data of a frame, past which it would draw no smoke at all
inline constexpr std::size_t MOST_PARTICLES{std::size_t{1} << 15};

// a source and how many of its particles are drawn
template <typename Source_>
struct share
{
	Source_ const *source{nullptr};
	std::size_t count{0};
};

// what is drawn of Sources, kept by the distance from the camera, within Limit particles together: all the particles of the nearest
// ones, as many as there's room left for of the one which reaches the limit, and nothing of the ones beyond it
template <typename Source_>
std::vector<share<Source_>> NearestFirst(std::multimap<float, Source_ const &> const &Sources, std::size_t const Limit)
{
	std::vector<share<Source_>> shares;
	auto left{Limit};
	for (auto const &[distance, source] : Sources)
	{
		if (left == 0)
			break;
		auto const count{std::min(source.sequence().size(), left)};
		if (count == 0)
			continue;
		shares.push_back({&source, count});
		left -= count;
	}
	return shares;
}

// the particles of all the shares together
template <typename Source_>
std::size_t Total(std::vector<share<Source_>> const &Shares)
{
	std::size_t total{0};
	for (auto const &item : Shares)
		total += item.count;
	return total;
}

} // namespace particle_cap
