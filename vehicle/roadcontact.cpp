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
double energyAt(Face const &face, double const force)
{
	return force * force / (2.0 * face.width * face.stiffness.b);
}

// the crush [m] of a road face at the Force [N]
double crushAt(Face const &face, double const force)
{
	return std::max(0.0, (force / face.width - face.stiffness.a) / face.stiffness.b);
}

// a rail face giving at Yield: what a road face takes up to it, the rest the rail face takes at it
Crush roadAgainstRail(Face const &road, Face const &rail, double const energy)
{
	Crush result;
	auto const yield{rail.yield > 0.0 ? rail.yield : std::numeric_limits<double>::infinity()};
	if (energyAt(road, yield) >= energy)
	{
		result.force = std::sqrt(2.0 * energy * road.width * road.stiffness.b);
		result.first = crushAt(road, result.force);
		return result;
	}
	result.force = yield;
	result.first = crushAt(road, yield);
	result.second = (energy - energyAt(road, yield)) / yield;
	return result;
}

// the energy [J] of the motion of the body
double energyOf(derail_motion::contact_body const &body)
{
	auto const turning{body.guided ? 0.0 : body.gyration * body.yaw_rate * body.yaw_rate};
	return 0.5 * body.mass * (glm::dot(body.velocity, body.velocity) + turning);
}

glm::dvec3 leftOf(glm::dvec3 const &guide)
{
	return glm::dvec3{guide.z, 0.0, -guide.x};
}

// the face of the body the contact is at: an end where the normal goes more along it than across
Side sideOf(Body const &body, glm::dvec3 const &normal, glm::dvec3 const &point)
{
	using enum Side;
	if (std::abs(glm::dot(normal, body.print.axis)) < std::sqrt(0.5))
	{
		return side;
	}
	glm::dvec3 const offset{point.x - body.print.centre.x, 0.0, point.z - body.print.centre.z};
	return glm::dot(offset, body.print.axis) >= 0.0 ? front : rear;
}

// [m] how wide the face is: an end across the body, a side along it
double widthOf(Body const &body, Side const side)
{
	return 2.0 * (side == Side::side ? body.print.half_length : body.print.half_width);
}

Face faceOf(Body const &body, Side const side, double const width)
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
derail_motion::contact_body contactBodyOf(Body const &body, bool const free)
{
	derail_motion::contact_body result;
	result.mass = body.mass;
	result.base = body.print.centre;
	result.velocity = body.loose ? body.velocity : body.guide * body.speed;
	result.yaw_rate = body.loose ? body.yawRate : 0.0;
	result.guided = false == free;
	result.guide = body.guide;
	result.gyration = std::max((4.0 * body.print.half_length * body.print.half_length + 4.0 * body.print.half_width * body.print.half_width) / 12.0, 0.5);
	return result;
}

Crush crushInSeries(Face const &first, Face const &second, double const energy)
{
	if (first.road && second.road)
	{
		// both by Campbell, the same force: the energies F^2 / 2wB of the two add up to it
		Crush result;
		result.force = std::sqrt(2.0 * energy / (1.0 / (first.width * first.stiffness.b) + 1.0 / (second.width * second.stiffness.b)));
		result.first = crushAt(first, result.force);
		result.second = crushAt(second, result.force);
		return result;
	}
	if (first.road)
	{
		return roadAgainstRail(first, second, energy);
	}
	if (second.road)
	{
		auto const turned{roadAgainstRail(second, first, energy)};
		return Crush{turned.second, turned.first, turned.force};
	}
	// two rail vehicles meet by their buffers, not here
	return Crush{};
}

void fillShare(Share &share, derail_motion::contact_body const &contactBody, glm::dvec3 const &impulse, glm::dvec3 const &point)
{
	auto const [velocity, yawrate]{derail_motion::impulse_change(contactBody, impulse, point)};
	share.velocity = velocity;
	share.yawRate = yawrate;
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
	return crushInSeries(first, second, energy);
}

Outcome Respond(derail_motion::contact const &contact, Body const &first, Body const &second)
{
	Outcome result;
	auto const &normal{contact.normal};
	// how fast each runs into the other at the point
	auto const firstIn{glm::dot(derail_motion::velocity_at(contactBodyOf(first, first.loose), contact.point), normal)};
	auto const secondIn{-glm::dot(derail_motion::velocity_at(contactBodyOf(second, second.loose), contact.point), normal)};
	result.closing = firstIn + secondIn;
	if (result.closing < closingFloor)
	{
		return result;
	}
	// a car on its lane in a hit hard enough, or one a rail vehicle runs into, is a wreck: free of its lane. on its lane it can't
	// give way to a train coming at it across the lane, which would stop on it as on a wall
	auto const wrecks = [&result](Body const &body, Body const &other, double const otherIn) {
		return false == body.rail && false == body.loose && (result.closing >= wreckSpeed || (other.rail && otherIn >= closingFloor));
	};
	result.first.wrecked = wrecks(first, second, secondIn);
	result.second.wrecked = wrecks(second, first, firstIn);
	auto const firstBody{contactBodyOf(first, first.loose || result.first.wrecked)};
	auto const secondBody{contactBodyOf(second, second.loose || result.second.wrecked)};
	result.impulse = derail_motion::contact_impulse(contact, firstBody, secondBody, restitution);
	fillShare(result.first, firstBody, -result.impulse, contact.point);
	fillShare(result.second, secondBody, result.impulse, contact.point);
	// the energy the hit took, of the velocities before and after
	auto after = [](derail_motion::contact_body body, Share const &share) {
		body.velocity += share.velocity;
		body.yaw_rate += share.yawRate;
		return body;
	};
	result.energy = std::max(0.0, energyOf(firstBody) + energyOf(secondBody) - energyOf(after(firstBody, result.first)) - energyOf(after(secondBody, result.second)));
	// the faces crushed by it
	result.first.side = sideOf(first, normal, contact.point);
	result.second.side = sideOf(second, -normal, contact.point);
	auto const width{std::min(widthOf(first, result.first.side), widthOf(second, result.second.side))};
	auto const crush{CrushOf(faceOf(first, result.first.side, width), faceOf(second, result.second.side, width), result.energy)};
	result.first.crush = crush.first;
	result.second.crush = crush.second;
	result.force = crush.force;
	// the mean force across the guide of each through the hit, of the impulse over its time: no shorter than a hundredth of a
	// second, of two faces which hardly crush
	result.duration = std::max(2.0 * (crush.first + crush.second) / result.closing, shortestHit);
	result.first.across = -glm::dot(result.impulse, leftOf(first.guide)) / result.duration;
	result.second.across = glm::dot(result.impulse, leftOf(second.guide)) / result.duration;
	return result;
}

} // namespace roadcontact
