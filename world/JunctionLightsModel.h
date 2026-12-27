/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <string>

// the model of the traffic lights of a junction (junction_furniture), made by the code: a galvanised post with a head of three lamps
// on its top. The lamps are the lights 0 (red), 1 (yellow) and 2 (green) of the instance
namespace junction_furniture {

// [m] the radius of the post
inline constexpr double postFront{0.057};
// [m] a sign on the post hangs on its holders this far in front of the axis of the post, clear of what holds the head
inline constexpr double signFront{0.075};
// [m] the light of a lamp reaches this far, with the brightness of the lamps left as it comes (gfx.lights.freespot.intensity 10)
inline constexpr double lampReach{20.0};

// the text of the model (.t3d). Arrow: the lamps have an arrow to the left, black on the red and the yellow one, green on a black one.
// facing +z, its origin on the ground at the middle of the post
std::string LightsModel(bool Arrow);

// where more than one lane leads in, a mast with an arm over the road carries a head over each lane and one on its pole

// [m] from the edge of the road to the axis of the mast
inline constexpr double besideMast{1.1};
// [m] the axis of the arm
inline constexpr double armHeight{6.05};
// [m] the bottoms of the heads over the lanes, and how far in front of the arm they hang
inline constexpr double laneHeadBottom{5.51};
inline constexpr double laneHeadFront{0.24};
// [m] the same of the head on the pole
inline constexpr double sideHeadBottom{3.0};
inline constexpr double sideHeadFront{0.26};
// [m] a sign on the pole hangs this far in front of its axis
inline constexpr double mastSignFront{0.135};

// [m] from the mast to the middle of the lane leading in, counted from the edge of the road, from 0
double LaneReach(int Lane, double LaneWidth);
// a head on its own, facing +z, its origin at the middle of its bottom. Board: with the black board behind it
std::string HeadModel(bool Board, bool Arrow);
// the mast without the heads, facing +z, its arm along -x, its origin on the ground at the middle of the pole
std::string MastModel(int Lanes, double LaneWidth);

} // namespace junction_furniture
