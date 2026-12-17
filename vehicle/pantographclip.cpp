/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "vehicle/pantographclip.h"

#include <algorithm>
#include <cmath>

namespace
{

// the strip within this of the wire touches it (the tolerance of TDynamicObject::updatePantographVoltage())
constexpr double contactTolerance{0.01};
// the strip within this of its rest is folded
constexpr double restTolerance{0.001};

} // namespace

PantographClip::PantographClip(std::size_t const Clip, double const MinHeight, double const MaxHeight)
    : clip{Clip}, minHeight{MinHeight}, maxHeight{MaxHeight}
{
}

double PantographClip::share(double const height) const
{
	return std::clamp((height - minHeight) / (maxHeight - minHeight), 0.0, 1.0);
}

float PantographClip::Share(double const Height, double const Wire, double const Rest)
{
	if (!std::isfinite(Height) || !std::isfinite(Wire) || !std::isfinite(Rest))
	{
		// the arms of a model without all of their submodels give no height
		touched = false;
		return 0.f;
	}
	if (Height <= Rest + restTolerance)
	{
		touched = false;
	}
	else if (Wire - Height < contactTolerance)
	{
		touched = true;
	}
	auto const span{Wire - Rest};
	if (touched || (span <= contactTolerance))
	{
		return static_cast<float>(share(Height));
	}
	// the way up from the rest to the wire, eased in and out, so the strip meets the wire where the clip has it
	auto const progress{std::clamp((Height - Rest) / span, 0.0, 1.0)};
	auto const eased{progress * progress * (3.0 - 2.0 * progress)};
	return static_cast<float>(std::lerp(share(Rest), share(Wire), eased));
}
