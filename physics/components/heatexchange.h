/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the heat exchangers of an engine's cooling by their effectiveness, and the heats of what flows through them: what the
// cooling of every diesel engine (dieselcooling.h) and the BR 285's own (br285/enginecooling.h) both count by

#pragma once

#include <algorithm>
#include <cmath>

namespace physics::heatexchange
{

inline constexpr double waterHeat{4190.0}; // [J/(kg K)]
inline constexpr double oilHeat{2000.0}; // [J/(kg K)]
inline constexpr double airHeat{1.15 * 1005.0}; // of a cubic metre [J/(m3 K)]

// the effectiveness of a cross flow exchanger, both fluids unmixed
inline double CrossFlow(double const ntu, double const ratio)
{
	if (ntu <= 0.0)
	{
		return 0.0;
	}
	return 1.0 - std::exp(std::pow(ntu, 0.22) / std::max(ratio, 1e-6) * (std::exp(-ratio * std::pow(ntu, 0.78)) - 1.0));
}

// the effectiveness of a counter flow exchanger
inline double CounterFlow(double const ntu, double const ratio)
{
	if (ratio >= 0.999)
	{
		return ntu / (1.0 + ntu);
	}
	auto const e{std::exp(-ntu * (1.0 - ratio))};
	return (1.0 - e) / (1.0 - ratio * e);
}

// the heat a radiator gives the air [W]: its conductance and the air through it as the shutters are, the water by its
// pump, from the water at the temperature
inline double RadiatorHeat(double const conductance, double const water, bool const open, double const airCapacity, double const waterCapacity, double const ambient)
{
	auto const airSide{airCapacity * (open ? 1.0 : 0.08)};
	auto const least{std::min(airSide, waterCapacity)};
	if (least <= 0.0 || conductance <= 0.0)
	{
		// no air through it (the fan stopped, NaturalFlow=0, the vehicle standing) or no radiator: it gives no heat
		return 0.0;
	}
	auto const most{std::max(airSide, waterCapacity)};
	return CrossFlow(conductance * (open ? 1.0 : 0.15) / least, least / most) * least * (water - ambient);
}

} // namespace physics::heatexchange
