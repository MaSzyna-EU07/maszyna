/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// what is let go of when the memory of the gpu runs short: how much, and which of the things that can be made again

#pragma once

#include <algorithm>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <vector>

namespace gfx
{

// a heap of the device memory, bytes
struct DeviceMemory
{
	std::uint64_t usage{0};
	std::uint64_t budget{0}; // what the driver lets the process have, 0: not known
};

// the shares of the budget, percent: from the first one on things are let go of, down to the second one. the gap between them keeps
// what is made next from having to push something out again at once
constexpr std::uint64_t pressureStart{88};
constexpr std::uint64_t pressureEnd{80};

// how many bytes to let go of. Missing: what couldn't be allocated since the last time, whatever the budget says
constexpr std::uint64_t BytesToRelease(DeviceMemory const &Memory, std::uint64_t const Missing)
{
	auto const part{Memory.budget / 100};
	if ((Memory.budget == 0) || (Memory.usage <= part * pressureStart))
	{
		return Missing;
	}
	return std::max(Missing, Memory.usage - part * pressureEnd);
}

// what is asked to go, time after time: while the memory stays short although things went (what fills it are others, as on a gpu with
// a small heap of its own), the next ones wait longer and longer, or everything not seen for a moment would go all the time
class PressureRelief
{
  public:
	using time_point = std::chrono::steady_clock::time_point;

	std::uint64_t Wanted(DeviceMemory const &Memory, std::uint64_t const Missing, time_point const Now)
	{
		auto const bytes{BytesToRelease(Memory, 0)};
		asked = false;
		if (bytes == 0)
		{
			pause = shortestPause;
			next = {};
			return Missing;
		}
		if (Now < next)
		{
			return Missing;
		}
		asked = true;
		return std::max(Missing, bytes);
	}
	// what went of what Wanted() asked for. where nothing could, all of it being in use, it's asked for again the next time
	void Released(std::uint64_t const Bytes, time_point const Now)
	{
		if ((false == asked) || (Bytes == 0))
		{
			return;
		}
		next = Now + pause;
		pause = std::min(pause * 2, longestPause);
	}

  private:
	static constexpr std::chrono::seconds shortestPause{5};
	static constexpr std::chrono::seconds longestPause{300};
	std::chrono::seconds pause{shortestPause};
	time_point next{};
	bool asked{false}; // for the memory running short, not only for what is missing
};

struct UnusedResource
{
	std::size_t index{0};
	std::uint64_t bytes{0};
	std::chrono::steady_clock::duration idle{0}; // since it was used last
};

// those of the resources unused for at least Idle which make up Bytes together, the longest unused first. all of them when they are less
inline std::vector<std::size_t> LongestUnused(std::vector<UnusedResource> Resources, std::uint64_t const Bytes, std::chrono::steady_clock::duration const Idle)
{
	std::erase_if(Resources, [Idle](UnusedResource const &Resource) { return Resource.idle < Idle; });
	std::ranges::stable_sort(Resources, std::ranges::greater{}, &UnusedResource::idle);
	std::vector<std::size_t> chosen;
	std::uint64_t total{0};
	for (auto const &resource : Resources)
	{
		if (total >= Bytes)
		{
			break;
		}
		chosen.push_back(resource.index);
		total += resource.bytes;
	}
	return chosen;
}

// whether a texture of the scenery or of a vehicle was left behind by the camera: for a minute neither within its reach (Needed) nor
// drawn (Drawn, blank for one never drawn). one never within reach (a blank Needed) isn't of the scenery, and the general sweep has it
inline bool LeftBehind(std::chrono::steady_clock::time_point const Needed, std::chrono::steady_clock::time_point const Drawn, std::chrono::steady_clock::time_point const Now)
{
	return Needed != std::chrono::steady_clock::time_point{} && Now - std::max(Needed, Drawn) >= std::chrono::minutes{1};
}

} // namespace gfx
