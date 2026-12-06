/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "vehicle/roadcontact.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace roadcontact
{

namespace
{

// the classes of road vehicles by their mass [kg], up to: a small car, a mid-size one, a large car or a van; past the last one a
// lorry or a bus
constexpr double smallCar{1200.0};
constexpr double midCar{1800.0};
constexpr double largeCar{3500.0};
// [s] the shortest a hit takes
constexpr double shortestHit{0.01};

// the energy [J] a road face takes up to the Force [N]: w (A c + B c^2 / 2 + A^2 / 2B) of Campbell with the crush c at the force,
// and as much of the springing back of the face below A, which comes to F^2 / 2wB at any force
double energy_at(Face const &face, double const force)
{
	return force * force / (2.0 * face.width * face.stiffness.b);
}

// the crush [m] of a road face at the Force [N]
double crush_at(Face const &face, double const force)
{
	return std::max(0.0, (force / face.width - face.stiffness.a) / face.stiffness.b);
}

// a rail face giving at Yield: what a road face takes up to it, the rest the rail face takes at it
Crush road_against_rail(Face const &road, Face const &rail, double const energy)
{
	Crush result;
	auto const yield{rail.yield > 0.0 ? rail.yield : std::numeric_limits<double>::infinity()};
	if (energy_at(road, yield) >= energy)
	{
		result.force = std::sqrt(2.0 * energy * road.width * road.stiffness.b);
		result.first = crush_at(road, result.force);
		return result;
	}
	result.force = yield;
	result.first = crush_at(road, yield);
	result.second = (energy - energy_at(road, yield)) / yield;
	return result;
}

// the energy [J] of the motion of the body
double energy_of(derail_motion::contact_body const &body)
{
	auto const turning{body.guided ? 0.0 : body.gyration * body.yaw_rate * body.yaw_rate};
	return 0.5 * body.mass * (glm::dot(body.velocity, body.velocity) + turning);
}

glm::dvec3 left_of(glm::dvec3 const &guide)
{
	return glm::dvec3{guide.z, 0.0, -guide.x};
}

// the face of the body the contact is at: an end where the normal goes more along it than across
Side side_of(Body const &body, glm::dvec3 const &normal, glm::dvec3 const &point)
{
	if (std::abs(glm::dot(normal, body.print.axis)) < std::sqrt(0.5))
	{
		return Side::side;
	}
	glm::dvec3 const offset{point.x - body.print.centre.x, 0.0, point.z - body.print.centre.z};
	return glm::dot(offset, body.print.axis) >= 0.0 ? Side::front : Side::rear;
}

// [m] how wide the face is: an end across the body, a side along it
double width_of(Body const &body, Side const side)
{
	return 2.0 * (side == Side::side ? body.print.half_length : body.print.half_width);
}

Face face_of(Body const &body, Side const side, double const width)
{
	Face face;
	face.road = false == body.rail;
	face.width = std::max(width, 0.3);
	if (face.road)
	{
		face.stiffness = StiffnessOf(body.mass, side != Side::side);
		return face;
	}
	if (side == Side::front)
	{
		face.yield = body.frontYield;
	}
	else if (side == Side::rear)
	{
		face.yield = body.rearYield;
	}
	return face;
}

// the body as the impulse takes it: a rail vehicle and a car staying on its lane along their guides, a wreck free
derail_motion::contact_body contact_body_of(Body const &body, bool const free)
{
	derail_motion::contact_body result;
	result.mass = body.mass;
	result.base = body.print.centre;
	result.velocity = body.guide * body.speed;
	result.guided = false == free;
	result.guide = body.guide;
	result.gyration = std::max((4.0 * body.print.half_length * body.print.half_length + 4.0 * body.print.half_width * body.print.half_width) / 12.0, 0.5);
	return result;
}

Crush crush_in_series(Face const &first, Face const &second, double const energy)
{
	if (first.road && second.road)
	{
		// both by Campbell, the same force: the energies F^2 / 2wB of the two add up to it
		Crush result;
		result.force = std::sqrt(2.0 * energy / (1.0 / (first.width * first.stiffness.b) + 1.0 / (second.width * second.stiffness.b)));
		result.first = crush_at(first, result.force);
		result.second = crush_at(second, result.force);
		return result;
	}
	if (first.road)
	{
		return road_against_rail(first, second, energy);
	}
	if (second.road)
	{
		auto const turned{road_against_rail(second, first, energy)};
		return Crush{turned.second, turned.first, turned.force};
	}
	// two rail vehicles meet by their buffers, not here
	return Crush{};
}

void fill_share(Share &share, Body const &body, derail_motion::contact_body const &contactBody, glm::dvec3 const &impulse, glm::dvec3 const &point)
{
	auto const [velocity, yawrate]{derail_motion::impulse_change(contactBody, impulse, point)};
	share.velocity = velocity;
	share.yawRate = yawrate;
	glm::dvec3 const offset{point.x - body.print.centre.x, 0.0, point.z - body.print.centre.z};
	share.along = glm::dot(offset, body.print.axis);
}

} // namespace

Stiffness StiffnessOf(double const mass, bool const end)
{
	// the fronts of cars: the order of the generic coefficients the CRASH3 program derives from the barrier tests of NHTSA, A some
	// 50-70 kN/m and B some 500-900 kN/m2 rising with the class; their sides about a third as stiff. the values of the classes
	// here are of that order, not taken from one table, and a lorry's are an estimate
	if (mass < smallCar)
	{
		return end ? Stiffness{50.0e3, 500.0e3} : Stiffness{15.0e3, 250.0e3};
	}
	if (mass < midCar)
	{
		return end ? Stiffness{60.0e3, 700.0e3} : Stiffness{18.0e3, 300.0e3};
	}
	if (mass < largeCar)
	{
		return end ? Stiffness{70.0e3, 900.0e3} : Stiffness{20.0e3, 350.0e3};
	}
	return end ? Stiffness{150.0e3, 2000.0e3} : Stiffness{50.0e3, 800.0e3};
}

Crush CrushOf(Face const &first, Face const &second, double const energy)
{
	if (energy <= 0.0)
	{
		return Crush{};
	}
	return crush_in_series(first, second, energy);
}

Outcome Respond(derail_motion::contact const &contact, Body const &first, Body const &second)
{
	Outcome result;
	auto const &normal{contact.normal};
	auto const firstVelocity{first.guide * first.speed};
	auto const secondVelocity{second.guide * second.speed};
	result.closing = -glm::dot(secondVelocity - firstVelocity, normal);
	if (result.closing <= 0.0)
	{
		return result;
	}
	// a car hit by a train, or hit hard enough by a car, is a wreck: free of its lane
	auto const wrecks = [&result](Body const &body, Body const &other) { return false == body.rail && (other.rail || result.closing >= wreckSpeed); };
	result.first.wrecked = wrecks(first, second);
	result.second.wrecked = wrecks(second, first);
	auto const firstBody{contact_body_of(first, result.first.wrecked)};
	auto const secondBody{contact_body_of(second, result.second.wrecked)};
	result.impulse = derail_motion::contact_impulse(contact, firstBody, secondBody, restitution);
	fill_share(result.first, first, firstBody, -result.impulse, contact.point);
	fill_share(result.second, second, secondBody, result.impulse, contact.point);
	// the energy the hit took, of the velocities before and after
	auto after = [](derail_motion::contact_body body, Share const &share) {
		body.velocity += share.velocity;
		body.yaw_rate += share.yawRate;
		return body;
	};
	result.energy = std::max(0.0, energy_of(firstBody) + energy_of(secondBody) - energy_of(after(firstBody, result.first)) - energy_of(after(secondBody, result.second)));
	// the faces crushed by it
	result.first.side = side_of(first, normal, contact.point);
	result.second.side = side_of(second, -normal, contact.point);
	auto const width{std::min(width_of(first, result.first.side), width_of(second, result.second.side))};
	auto const crush{CrushOf(face_of(first, result.first.side, width), face_of(second, result.second.side, width), result.energy)};
	result.first.crush = crush.first;
	result.second.crush = crush.second;
	result.force = crush.force;
	// the mean force across the guide of each through the hit, of the impulse over its time: no shorter than a hundredth of a
	// second, of two faces which hardly crush
	result.duration = std::max(2.0 * (crush.first + crush.second) / result.closing, shortestHit);
	result.first.across = -glm::dot(result.impulse, left_of(first.guide)) / result.duration;
	result.second.across = glm::dot(result.impulse, left_of(second.guide)) / result.duration;
	return result;
}

} // namespace roadcontact
