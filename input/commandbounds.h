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
#include <cmath>
#include <cstdint>
#include <optional>

// the ranges the parameters of the commands are kept in. one which isn't a number is taken as the lower end of its range, or as nothing done
namespace command_bounds
{

// a whole number: nothing for one which isn't finite or is beyond any number the commands use
inline std::optional<int> Integer(double const Value)
{
	if (false == std::isfinite(Value) || std::abs(Value) > 1.0e9)
		return std::nullopt;
	return static_cast<int>(std::round(Value));
}

// the number of a train, 0 (none) for what can't be one
inline std::uint16_t Train(double const Value)
{
	return Value >= 1.0 && Value <= 65535.0 ? static_cast<std::uint16_t>(Value) : std::uint16_t{0};
}

inline double Within(double const Value, double const Low, double const High)
{
	return std::isnan(Value) ? Low : std::clamp(Value, Low, High);
}

// [m] how far the fog lets see
inline float Fog(double const Value)
{
	return static_cast<float>(Within(Value, 1.0, 1.0e6));
}

// the clouds, above 1 with rain or snow
inline float Overcast(double const Value)
{
	return static_cast<float>(Within(Value, 0.0, 2.0));
}

// [deg C] the air
inline float Temperature(double const Value)
{
	return static_cast<float>(Within(Value, -60.0, 60.0));
}

// [m] a consist moved along its track
inline double Move(double const Value)
{
	return std::isnan(Value) ? 0.0 : std::clamp(Value, -10000.0, 10000.0);
}

// [m/s] the speed added to a consist
inline double Boost(double const Value)
{
	return std::isnan(Value) ? 0.0 : std::clamp(Value, -100.0, 100.0);
}

// [s] the clock moved ahead, it doesn't go back
inline double TimeJump(double const Value)
{
	return Within(Value, 0.0, 24.0 * 60.0 * 60.0);
}

} // namespace command_bounds
