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

// the glare of a light point over time. the renderers draw it by what the occlusion queries of its point saw a frame or two
// before (the opengl renderer: the part of the point seen; the vulkan one: whether any of it was). taken as it comes, a flake
// of snow or a drop of rain going past a point a few pixels across takes the glare of a signal away for a frame or two, and
// the signal blinks like one out of order. with Global.gfx_lights_glare_fade the glare follows what was seen instead: quickly up
// once the point is seen, slowly down once it isn't. a light gone behind a building still loses its glare, only not at once
namespace gfx
{

// the seconds the glare takes from none to whole once its point is seen, and from whole to none once it isn't
constexpr float glare_rise{0.12f};
constexpr float glare_fall{0.6f};

// the part of the glare drawn (0..1) after Seconds more with the part Seen of its point seen: Shown, moved towards Seen and
// never past it. time that isn't a positive number moves nothing
inline float glare_fade(float const Shown, float const Seen, float const Seconds)
{
	auto const shown{std::clamp(Shown, 0.f, 1.f)};
	auto const seen{std::clamp(Seen, 0.f, 1.f)};
	if (false == (Seconds > 0.f))
	{
		return shown;
	}
	if (seen > shown)
	{
		return std::min(seen, shown + Seconds / glare_rise);
	}
	return std::max(seen, shown - Seconds / glare_fall);
}

} // namespace gfx
