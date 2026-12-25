#pragma once

#include <numbers>

// the angles of the sun and the moon are reckoned in degrees
inline constexpr double radtodeg { 180.0 / std::numbers::pi }; // converts from radians to degrees
inline constexpr double degtorad { std::numbers::pi / 180.0 }; // converts from degrees to radians
