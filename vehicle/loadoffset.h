#pragma once

#include "physics/vehicle.h"
#include "utilities/utilities.h"

#include <cmath>

// how far the model of the load is moved up or down [m]: by the offset of its kind for no load (LoadMinOffset), and less the more of
// it there is, to 0 for a full one. A kind without an offset stays where its model has it, whatever the vehicle carried before
inline float load_offset(physics::Vehicle const &Vehicle)
{
	auto const loaded{Vehicle.MaxLoad() == 0.f ? 0.f : safe_clamp(Vehicle.LoadAmount() / Vehicle.MaxLoad(), 0.f, 1.f)};
	return std::lerp(Vehicle.LoadType.offset_min, 0.f, loaded);
}
