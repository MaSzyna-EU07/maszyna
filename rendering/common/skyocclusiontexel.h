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

// what a texel of the maps of the occlusion of the sky holds, for the maps (skyocclusion.cpp) and for the thread which works them out
// (skyocclusionworker.cpp)

namespace gfx::sky_occlusion_texel
{

// the heights of a texel nothing covers: no top (lower than any scenery), no ceiling
inline constexpr float NONE_TOP{-1.0e4f};
inline constexpr float NONE_CEILING{1.0e4f};
// no track or road keeps the snow down there
inline constexpr float NONE_CAP{1.0e4f};
// no snow on a track known at a texel (gpu_upload_surface()): the snow kept below the cap as before
inline constexpr float NO_TRACK_SNOW{-1.f};
// beside a sunk track no train has cleared yet: the snow lies there as it comes (snow_drift.comp, snow_settle.comp)
inline constexpr float UNCLEARED_SIDE{100.f};
// beside one a train went through: a ragged edge and a low ridge of the snow pushed aside (snow_settle.comp)
inline constexpr float CLEARED_SIDE{-2.f};
inline bool has_top(float const Top)
{
	return Top > 0.5f * NONE_TOP;
}
inline bool has_ceiling(float const Ceiling)
{
	return Ceiling < 0.5f * NONE_CEILING;
}
// the height above the top over which the key light comes, relative to the top: lit always, never
inline constexpr float LIT_ABOVE_ALWAYS{-1000.f};
inline constexpr float LIT_ABOVE_NEVER{1000.f};
// the height under the ceiling below which the key light comes in, world space: lit always, never
inline constexpr float LIT_BELOW_ALWAYS{1.0e4f};
inline constexpr float LIT_NEVER_BELOW{-1.0e4f};
// the values of a texel nothing is known of or which holds nothing: the heights (no top, no ceiling, the key light under the ceiling
// always, the deep share under it at no height) and the occlusion (the whole sky, the key light always)
inline glm::vec4 const NEUTRAL_HEIGHTS{NONE_TOP, NONE_CEILING, LIT_BELOW_ALWAYS, NONE_TOP};
inline glm::vec4 const NEUTRAL_OCCLUSION{1.f, 1.f, 1.f, LIT_ABOVE_ALWAYS};

// how far below the ceiling the share of the sky near it is worked out, metres
inline constexpr float BELOW_CEILING{2.5f};
// the snow over the tracks lies as low as the rails this far from the axis, and rises from there along the slopes the ploughs leave
// this much further, metres
inline constexpr float CAP_RAIL_FLAT{1.3f};
inline constexpr float CAP_SLOPE_REACH{1.6f};
// with Global.gfx_skyvisibility_tunnels: the occlusion is kept whole within the first distance of a track with the tunnel flag and
// fades out by the second one, metres
inline constexpr float TUNNEL_MASK_FULL{20.f};
inline constexpr float TUNNEL_MASK_REACH{35.f};

inline int wrap(int const Value, int const Size)
{
	auto const result{Value % Size};
	return (result < 0 ? result + Size : result);
}

inline float smoothstep(float const Edge0, float const Edge1, float const Value)
{
	auto const t{std::clamp((Value - Edge0) / (Edge1 - Edge0), 0.f, 1.f)};
	return t * t * (3.f - 2.f * t);
}

} // namespace gfx::sky_occlusion_texel
