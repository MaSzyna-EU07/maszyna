/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <span>
#include <vector>

// which of the roads leaving a junction (junction_node, world/Road.h) is to the left, straight on or to the right
namespace junction_ways {

enum class Kind
{
	left,
	straight,
	right
};

// the kinds of the ways out for the traffic of one road. Turns: how far each of them turns [radians], to the left above 0, from the
// leftmost one. with three ways there's one of each kind, two never are of the same kind
std::vector<Kind> KindsOf(std::span<double const> Turns);

} // namespace junction_ways
