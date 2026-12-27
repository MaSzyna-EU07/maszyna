#pragma once

// number plate of a support (BN-69/9317-75, card 23-0092; user 2026-12-17): yellow background 120 x 200 mm, black
// digits of the typeface BN-67/9310-03, the kilometre of the line in the upper row, the consecutive number of the support in it in the lower one. Painted right on the face
// of the support on the side of the track: the solid of the background and of the digits in a plane given from outside

#include "world/catenary_network.h"
#include "world/catenary_suspension.h"

#include <vector>

namespace catenary {

inline constexpr double kNumberPlateWidth { 0.120 };
inline constexpr double kNumberPlateHeight { 0.200 };
inline constexpr double kNumberDigitHeight { 0.070 };   // at most; a row which doesn't fit has lower ones (both rows the same)
inline constexpr double kNumberDigitGap { 0.15 };       // distance of the digits in heights of a digit
inline constexpr double kNumberPlateMargin { 0.006 };   // from the edges of the plate to the digits, sideways
inline constexpr double kNumberDigitLift { 0.001 };     // digits before the background

// plane of the plate: its middle, right and up looking at it, and its normal (towards who looks); unit vectors
struct number_plate_frame {
    vec3 center;
    vec3 right;
    vec3 up;
    vec3 normal;
};

// triangles of the background (Plate) and of the digits (Digits) of a plate with the number Number; nothing when there is no number
void build_number_plate( pole_number const &Number, number_plate_frame const &Frame, std::vector<solid_vertex> &Plate, std::vector<solid_vertex> &Digits );

// height of the digits of a plate with the number Number: kNumberDigitHeight or less, so that the longer row fits in the width of the plate
double number_digit_height( pole_number const &Number );

} // namespace catenary
