/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "simulation/fixedstep.h"

#include <algorithm>
#include <cmath>

#include <glm/gtc/quaternion.hpp>

namespace simulation::fixed_step {

plan plan_frames(double const Accumulator, double const Drawn, double const Timespeed) {
	plan result;
	auto const speed { std::max(Timespeed, 1.0) };
	auto const time { std::min(Accumulator + std::max(Drawn, 0.0), most_lag * speed) };
	// a hair under a whole frame counts as one, so that drawn frames of exactly 20 ms don't lose one to the rounding of their sum
	auto const frames { static_cast<int>(std::floor(time / frame + 1e-9)) };
	result.frames = std::min(frames, static_cast<int>(std::ceil(most_frames * speed)));
	result.leftover = std::max(time - result.frames * frame, 0.0);
	return result;
}

double drawn_leftover(double const Leftover, double const Since, double const Timespeed) {
	return Leftover + std::max(Since, 0.0) * std::max(Timespeed, 0.0);
}

double drawn_fraction(double const Leftover) {
	// the drawn time is one frame of the simulation before now, and now is Leftover after the end of the last one
	return std::clamp(Leftover / frame, 0.0, 1.0);
}

pose blend(pose const &Before, pose const &After, double const Fraction) {
	if ((Fraction >= 1.0) || (glm::length(After.position - Before.position) > most_blended))
		return After;
	auto const fraction { std::max(Fraction, 0.0) };
	pose result;
	result.position = glm::mix(Before.position, After.position, fraction);
	auto const axis = [fraction](glm::dvec3 const &From, glm::dvec3 const &To) {
		auto const mixed { glm::mix(From, To, fraction) };
		auto const length { glm::length(mixed) };
		return (length > 0.0 ? mixed / length : To);
	};
	result.up = axis(Before.up, After.up);
	result.front = axis(Before.front, After.front);
	result.left = axis(Before.left, After.left);
	auto const turn { glm::slerp(glm::quat_cast(glm::dmat3(Before.matrix)), glm::quat_cast(glm::dmat3(After.matrix)), fraction) };
	result.matrix = glm::dmat4(glm::mat3_cast(turn));
	return result;
}

glm::dvec3 carry(glm::dvec3 const &Point, pose const &From, pose const &To) {
	auto const local { glm::transpose(glm::dmat3(From.matrix)) * (Point - From.position) };
	return To.position + glm::dmat3(To.matrix) * local;
}

glm::dvec3 drawn_movement(glm::dvec3 const &Last, glm::dvec3 const &Drawn) {
	auto const movement { Drawn - Last };
	return (glm::length(movement) > most_blended ? glm::dvec3 { 0.0 } : movement);
}

} // namespace simulation::fixed_step
