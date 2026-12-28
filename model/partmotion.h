/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <glm/glm.hpp>

#include <cmath>

// where a part of a model instance the events of the scenery animate is (TAnimContainer): its rotation and its shift, what each goes
// to and how fast. kept in the snapshots of the simulation
struct part_motion {
	int kinds{0}; // what's set on the submodel: +1 the rotation, +2 the shift
	glm::vec3 angles{0.f}; // degrees
	glm::vec3 angles_to{0.f};
	double turn_speed{0.0}; // degrees per second, 0 once it's there. a negative one keeps the whole turns
	glm::dvec3 shift{0.0}; // metres
	glm::dvec3 shift_to{0.0};
	double shift_speed{0.0}; // metres per second, 0 once it's there

	bool operator==(part_motion const &) const = default;
};

// an angle of a part turned towards the desired one for Time seconds, as the frames turn it (TAnimContainer::turnStep())
inline float TurnedOn(float const Angle, float const Desired, double const Speed, double const Time) {

	auto const step { std::abs( Speed ) * Time };
	if( Speed > 0.0 && std::abs( Desired ) > 360.f ) {
		// the frames drop the whole turns on the way, so it never gets there: a windmill
		return static_cast<float>( std::fmod( Angle + std::copysign( step, static_cast<double>( Desired ) ), 360.0 ) );
	}
	auto const left { static_cast<double>( Desired ) - Angle };
	return step >= std::abs( left ) ? Desired : static_cast<float>( Angle + std::copysign( step, left ) );
}

// where a part is after Time seconds of its motion. it still goes on, for the next step of a frame to end it
inline part_motion MovedOn(part_motion Motion, double const Time) {

	if( Motion.turn_speed != 0.0 ) {
		for( int axis = 0; axis < 3; ++axis ) {
			Motion.angles[ axis ] = TurnedOn( Motion.angles[ axis ], Motion.angles_to[ axis ], Motion.turn_speed, Time );
		}
	}
	if( Motion.shift_speed != 0.0 ) {
		auto const left { Motion.shift_to - Motion.shift };
		auto const distance { glm::length( left ) };
		auto const travel { Motion.shift_speed * Time };
		Motion.shift = ( distance == 0.0 || travel >= distance ) ? Motion.shift_to : Motion.shift + left * ( travel / distance );
	}
	return Motion;
}
