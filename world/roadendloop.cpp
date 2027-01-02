/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "world/roadendloop.h"

#include <algorithm>
#include <cmath>

namespace road_end_loop {

namespace {

// the loops tried are this much shorter one than another [m], the places looked at on each half of one
constexpr double step{1.0};
constexpr int places{24};

double distance(glm::dvec2 const &Point, Rail const &Piece) {
	auto const along{Piece.end - Piece.start};
	auto const length{glm::dot(along, along)};
	auto const at{length > 0.0 ? std::clamp(glm::dot(Point - Piece.start, along) / length, 0.0, 1.0) : 0.0};
	return glm::distance(Point, Piece.start + along * at);
}

// the place at the parameter T (0-1) of the half of the loop on the Side (1, -1) which goes that far: the curve TTrack::NullCreate() makes
glm::dvec2 place(glm::dvec2 const &End, glm::dvec2 const &Forward, double const Reach, double const Side, double const T) {
	auto const control{Forward * (0.5 * Reach)};
	auto const tip{End + control * 2.0};
	auto const aside{glm::dvec2{-control.y, control.x} * Side};
	auto const u{1.0 - T};
	return End * (u * u * u) + (End + control) * (3.0 * u * u * T) + (tip + aside) * (3.0 * u * T * T) + tip * (T * T * T);
}

bool clear(glm::dvec2 const &End, glm::dvec2 const &Forward, double const Reach, std::span<Rail const> const Rails) {
	for (auto const side : {1.0, -1.0}) {
		for (int i = 1; i <= places; ++i) {
			auto const point{place(End, Forward, Reach, side, static_cast<double>(i) / places)};
			if (std::ranges::any_of(Rails, [&point](Rail const &Piece) { return distance(point, Piece) < Clearance; })) {
				return false;
			}
		}
	}
	return true;
}

} // namespace

double Reach(glm::dvec2 const &End, glm::dvec2 const &Forward, std::span<Rail const> const Rails) {
	auto const shorter{static_cast<int>((Fullreach - Leastreach) / step)};
	for (int i = 0; i < shorter; ++i) {
		auto const reach{Fullreach - step * i};
		if (clear(End, Forward, reach, Rails)) {
			return reach;
		}
	}
	return Leastreach;
}

double Speed(double const Reach) {
	return std::clamp(Fullspeed * std::sqrt(Reach / Fullreach), Leastspeed, Fullspeed);
}

} // namespace road_end_loop
