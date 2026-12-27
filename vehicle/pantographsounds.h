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

// where the sounds of the pantographs of a vehicle come from, and which of them are heard
namespace pantograph_sound
{

/// <summary>The offset of a sound emitter (left, up, ahead) for a pantograph placed at Place in the vehicle (TAnimPant::vPos: x ahead,
/// y up).</summary>
inline glm::vec3 offset(glm::dvec3 const &Place)
{
	return {0.f, static_cast<float>(Place.y), static_cast<float>(Place.x)};
}

/// <summary>Whether a pantograph makes sounds. One the model doesn't have (Shown) doesn't, unless the model has none of them
/// (AnyShown).</summary>
/// <remarks>The only pantograph of an end unit which counts for the rear is its second one: the first one is there for the count alone,
/// with no model.</remarks>
constexpr bool heard(bool const Shown, bool const AnyShown)
{
	return Shown || !AnyShown;
}

} // namespace pantograph_sound
