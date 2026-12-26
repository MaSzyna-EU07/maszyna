/*
This Source Code Form is subject to the terms of the Mozilla Public
License, v. 2.0. If a copy of the MPL was not distributed with this
file, You can obtain one at https://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <cmath>

namespace knorr_brake
{

// Match the lap position in PR #599. At exactly 0.5 TH1405 releases pressure.
inline constexpr double lapPosition{0.5005};

namespace detail
{
inline bool crossesLap(double current, double requested)
{
	return (current < lapPosition && requested >= lapPosition)
	    || (current > lapPosition && requested <= lapPosition);
}
} // namespace detail

class KeyDetent
{
public:
	double Move(double current, double requested, bool pressed)
	{
		// A fresh press can leave lap, even if its first step has zero duration.
		if (pressed || current != lapPosition)
		{
			held = false;
		}
		held = held || detail::crossesLap(current, requested);
		return held ? lapPosition : requested;
	}

private:
	bool held{false};
};

class MouseDetent
{
public:
	explicit MouseDetent(double initialPosition) : position{initialPosition}, lastRequest{initialPosition} {}

	double Move(double requested)
	{
		// A sideways move must not clear a stop caused by a fast drag across lap.
		if (requested == lastRequest)
		{
			return position;
		}
		lastRequest = requested;
		constexpr double detentHalfWidth{0.02};
		auto const atLap{std::abs(requested - lapPosition) <= detentHalfWidth || detail::crossesLap(position, requested)};
		position = atLap ? lapPosition : requested;
		return position;
	}

private:
	double position;
	double lastRequest;
};

} // namespace knorr_brake
