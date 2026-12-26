/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "world/roadturn.h"

#include "world/Segment.h"

namespace road_turn {

Way Through(std::span<std::shared_ptr<TSegment> const> const Segments, int const Route) {
	auto const index{static_cast<std::size_t>(std::abs(Route))};
	if (index == 0 || index > Segments.size()) {
		return {};
	}
	auto const &segment{Segments[index - 1]};
	// the crossroads of three roads have segments never made
	if (segment == nullptr || segment->GetLength() <= 0.0) {
		return {};
	}
	// the directions from the points of the curve, as its control vectors can be zero
	auto const first{segment->FastGetPoint(0.02) - segment->FastGetPoint(0.0)};
	auto const last{segment->FastGetPoint(1.0) - segment->FastGetPoint(0.98)};
	auto const lengths{glm::length(first) * glm::length(last)};
	if (lengths <= 0.0) {
		return {};
	}
	return {segment->GetLength(), std::acos(std::clamp(glm::dot(first, last) / lengths, -1.0, 1.0))};
}

} // namespace road_turn
