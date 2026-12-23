/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "vehicle/crossingyield.h"

#include "vehicle/carfollowing.h"
#include "world/worldgeometry.h"

#include <algorithm>

namespace crossing_yield {

bool Closed(std::span<Train const> const Trains) {
	return std::ranges::any_of(Trains, [](Train const &train) {
		if (train.distance <= 0.0) {
			// on the crossing
			return true;
		}
		return train.closing > standing && train.distance / train.closing < warningTime;
	});
}

bool Stops(double const Own, double const Front) {
	if (Front < committed) {
		return false;
	}
	auto const speed{std::max(Own, 0.0) / 3.6};
	// the braking to stop before it is committed
	auto const room{Front - committed};
	return speed * speed / (2.0 * room) <= car_following::hardestBraking;
}

double StoppingGap(double const Front) {
	return Front - stopShort + car_following::standstillGap;
}

car_following::Advice Advise(double const Own, double const Front) {
	auto result{car_following::Follow(Own, 0.0, StoppingGap(Front))};
	if (Front - stopShort < creep) {
		result.velocity = 0.0;
	}
	return result;
}

Train TrainAt(glm::dvec3 const &Crossing, double const HalfRoad, glm::dvec3 const &Position, double const Length,
              glm::dvec3 const &Velocity) {
	// level at the rail vehicle: across the vertical there, which isn't the y of the world on a curved body
	auto const apart{world_geometry::level_vector(Position, Crossing - Position)};
	auto const distance{glm::length(apart)};
	Train result;
	result.distance = distance - 0.5 * Length - HalfRoad;
	result.closing = distance > 1e-3 ? glm::dot(Velocity, apart / distance) : 0.0;
	return result;
}

Edges EdgesOf(int const Direction, double const From, double const To) {
	auto const low{std::min(From, To)};
	auto const high{std::max(From, To)};
	return Direction > 0 ? Edges{low, high} : Edges{high, low};
}

double Ahead(glm::dvec3 const &End, glm::dvec3 const &Heading, glm::dvec3 const &Point) {
	if (world_geometry::current_body().curved()) {
		// the heading lies level at the end, so the height of the point doesn't go into it
		return glm::dot(Point - End, Heading);
	}
	return (Point.x - End.x) * Heading.x + (Point.z - End.z) * Heading.z;
}

} // namespace crossing_yield
