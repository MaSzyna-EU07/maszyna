/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

// diagnostics of the weather passes of the vulkan renderer: what the processor decided for the clouds, the fog volume and the sky
// of every frame, and whether the blocks bound for the passes lie in the part of the frame ring of the frame slot. all the counts
// are totals since the start, so the difference of two blocks of perf.txt tells what happened between them. goes to the text of
// the debug panel and with it to perf.txt (debug.perflog)

#include <atomic>
#include <cstdint>
#include <format>
#include <string>

namespace vk14
{

struct weather_diag
{
	// update_weather()
	std::uint64_t frames{0};
	std::uint64_t nofog{0}; // frames whose block had no fog at all (haze and ground fog 0)
	std::uint64_t horizongpu{0};
	std::uint64_t shadows{0};
	float haze{0.f};
	float groundfog{0.f};
	float sunshare{0.f};
	float height{0.f};
	float atmosphereweight{0.f};
	// render_weather_view()
	std::uint64_t views{0};
	std::uint64_t pyramidfresh{0}; // the depth pyramid was of the frame before
	std::uint64_t occlusion{0};
	std::uint64_t cloudpasses{0};
	std::uint64_t cloudcontinue{0};
	std::uint64_t cloudinterleaved{0};
	std::uint64_t fogpasses{0};
	std::uint64_t fogcontinue{0};
	std::uint64_t fogtemporal{0};
	std::uint64_t fogoccluded{0};
	std::uint64_t injectfailed{0};
	double fogmove{0.0}; // how far the camera of the fog volume moved since the frame before, the last and the most
	double fogmovemost{0.0};
	double cloudmove{0.0};
	double cloudmovemost{0.0};
	// the colour pass of the main view: the fog volume given to the shading
	std::uint64_t mainpasses{0};
	std::uint64_t volumeon{0};
	// render_sky_weather(), by the mode: none, the clouds of the view, the panorama
	std::uint64_t skymain{0};
	std::uint64_t skymode0{0};
	std::uint64_t skymode1{0};
	std::uint64_t skymode2{0};
	// the blocks bound with the pass sets, and those which lay outside the part of the frame ring of the slot (any thread)
	std::atomic<std::uint64_t> binds{0};
	std::atomic<std::uint64_t> computebinds{0};
	std::atomic<std::uint64_t> sceneoutside{0};
	std::atomic<std::uint64_t> lightoutside{0};
	std::atomic<std::uint64_t> clusteroutside{0};
	std::atomic<std::uint64_t> weatheroutside{0};
	std::atomic<std::uint64_t> computeoutside{0};

	// the blocks of a bind checked against the part of the ring of the slot: Base, Size bytes
	void check(std::uint64_t const Base, std::uint64_t const Size, std::uint32_t const Scene, std::uint32_t const Light, std::uint32_t const Cluster, std::uint32_t const Weather, bool const Compute)
	{
		auto const outside = [Base, Size](std::uint32_t const Offset) { return (Offset < Base) || (Offset >= Base + Size); };
		++binds;
		if (Compute)
		{
			++computebinds;
		}
		auto const sceneout{outside(Scene)};
		auto const lightout{outside(Light)};
		auto const clusterout{outside(Cluster)};
		auto const weatherout{outside(Weather)};
		sceneoutside += sceneout ? 1 : 0;
		lightoutside += lightout ? 1 : 0;
		clusteroutside += clusterout ? 1 : 0;
		weatheroutside += weatherout ? 1 : 0;
		if (Compute && (sceneout || lightout || clusterout || weatherout))
		{
			++computeoutside;
		}
	}

	std::string text() const
	{
		return std::format("diag weather: frames {}, no fog in the block {}, horizon on gpu {}, cloud shadows {}; haze {:.6f}, ground fog {:.6f}, sun share {:.3f}, height {:.1f}, atmosphere {:.2f}\n"
		                   "diag views: {}, pyramid of the frame before {}, occlusion {}; clouds {} (continue {}, interleaved {}), moved {:.2f} m (most {:.2f}); fog {} (continue {}, temporal {}, occluded {}, no block {}), moved {:.2f} m (most {:.2f})\n"
		                   "diag main pass: {}, fog volume given {}; sky {} (none {}, view {}, panorama {})\n"
		                   "diag binds: {} ({} compute); outside the slot: scene {}, light {}, cluster {}, weather {}, compute binds {}\n",
		                   frames, nofog, horizongpu, shadows, haze, groundfog, sunshare, height, atmosphereweight, views, pyramidfresh, occlusion, cloudpasses, cloudcontinue, cloudinterleaved, cloudmove, cloudmovemost, fogpasses,
		                   fogcontinue, fogtemporal, fogoccluded, injectfailed, fogmove, fogmovemost, mainpasses, volumeon, skymain, skymode0, skymode1, skymode2, binds.load(), computebinds.load(), sceneoutside.load(),
		                   lightoutside.load(), clusteroutside.load(), weatheroutside.load(), computeoutside.load());
	}
};

// the one of the renderer
inline weather_diag &weatherDiag()
{
	static weather_diag diag;
	return diag;
}

} // namespace vk14
