/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "vehicle/flankcontact.h"

#include <algorithm>
#include <cmath>

namespace flank
{

namespace
{

glm::dvec3 levelUnit(glm::dvec3 const &Vector)
{
	glm::dvec3 const level{Vector.x, 0.0, Vector.z};
	auto const length{glm::length(level)};
	return length > 1e-9 ? level / length : glm::dvec3{0.0, 0.0, 1.0};
}

// to the left of the way along, level
glm::dvec3 leftOf(glm::dvec3 const &Guide)
{
	return glm::dvec3{Guide.z, 0.0, -Guide.x};
}

// the inverse of the mass a body on the rails moves with the way of the direction: along its rails only
double inverseMass(Body const &Vehicle, glm::dvec3 const &Direction)
{
	if (Vehicle.mass <= 0.0)
	{
		return 0.0;
	}
	auto const along{glm::dot(Direction, Vehicle.guide)};
	return along * along / Vehicle.mass;
}

// how far along the body from its middle the point is [m]
double alongOf(Body const &Vehicle, glm::dvec3 const &Point)
{
	glm::dvec3 const offset{Point.x - Vehicle.print.centre.x, 0.0, Point.z - Vehicle.print.centre.z};
	return glm::dot(offset, Vehicle.print.axis);
}

// the force [N] the face of the body the contact pushes in gives way at: its end crushes at once, its side at the side crush
// until the overlap goes past the side wall, then up to the crush of an end over as much again
double faceForce(Body const &Vehicle, glm::dvec3 const &Normal, double const Depth)
{
	if (std::abs(glm::dot(Normal, Vehicle.print.axis)) >= std::sqrt(0.5))
	{
		return endCrush;
	}
	if (Depth <= sideDepth)
	{
		return sideCrush;
	}
	return std::lerp(sideCrush, endCrush, std::min((Depth - sideDepth) / sideDepth, 1.0));
}

// the force along and across the rails of the body, and what it does to its wheels
Load loadOf(Body const &Vehicle, glm::dvec3 const &Force, glm::dvec3 const &Point)
{
	Load result;
	result.along = glm::dot(Force, Vehicle.guide);
	result.across = glm::dot(Force, leftOf(Vehicle.guide));
	auto const along{alongOf(Vehicle, Point)};
	result.corner = std::abs(along) >= Vehicle.print.half_length - cornerReach;
	result.ratio = ClimbRatio(Vehicle, result.across, along);
	return result;
}

} // namespace

bool EndsMeet(Placed const &First, Placed const &Second)
{
	auto const front{levelUnit(First.front)};
	auto const otherfront{levelUnit(Second.front)};
	glm::dvec3 const apart{Second.position.x - First.position.x, 0.0, Second.position.z - First.position.z};
	// the end of each that faces the other
	auto const end{front * (glm::dot(apart, front) >= 0.0 ? 0.5 * First.length : -0.5 * First.length)};
	auto const otherend{apart + otherfront * (glm::dot(apart, otherfront) <= 0.0 ? 0.5 * Second.length : -0.5 * Second.length)};
	auto const between{otherend - end};
	auto const inLine{std::abs(glm::dot(between, leftOf(front))) < bufferReach && std::abs(glm::dot(between, leftOf(otherfront))) < bufferReach};
	return inLine && std::abs(glm::dot(apart, front)) >= 0.5 * (First.length + Second.length) - endReach;
}

bool PassesBy(int const Path, int const OtherPath, Placed const &First, Placed const &Second)
{
	if (Path < 0 || OtherPath < 0 || Path == OtherPath)
	{
		return false;
	}
	return false == EndsMeet(First, Second);
}

double EndShare(double const Along, double const Pivots)
{
	if (Pivots <= 1e-3)
	{
		return 1.0;
	}
	return 0.5 + std::abs(Along) / Pivots;
}

double ClimbRatio(Body const &Vehicle, double const Across, double const Along)
{
	auto const axles{static_cast<double>(std::max(Vehicle.axles, 2))};
	auto const wheelload{Vehicle.wheelMass * derailment::gravity / (2.0 * axles)};
	if (wheelload <= 0.0)
	{
		return 0.0;
	}
	// the push of that end is taken by the axles under it, half of them, each by its flanging wheel
	auto const pivots{Vehicle.pivots > 0.0 ? Vehicle.pivots : Vehicle.print.half_length};
	auto const lateral{EndShare(Along, pivots) * std::abs(Across) / std::max(0.5 * axles, 1.0)};
	return lateral / wheelload;
}

double CrushForce(derail_motion::contact const &Contact, Body const &First, Body const &Second)
{
	auto const weaker{std::min(faceForce(First, Contact.normal, Contact.depth), faceForce(Second, Contact.normal, Contact.depth))};
	return weaker * std::min(std::max(Contact.depth, 0.0) / crushRamp, 1.0);
}

Response Respond(derail_motion::contact const &Contact, Body const &First, Body const &Second, double const Dt)
{
	Response result;
	auto const normal{levelUnit(Contact.normal)};
	auto const relative{Second.guide * Second.speed - First.guide * First.speed};
	auto const closing{-glm::dot(relative, normal)};
	if (closing <= 0.0 || Dt <= 0.0 || Contact.depth <= 0.0)
	{
		// parting, or sliding along each other only: a crushed side doesn't spring back
		result.first = loadOf(First, glm::dvec3{0.0}, Contact.point);
		result.second = loadOf(Second, glm::dvec3{0.0}, Contact.point);
		return result;
	}
	result.closing = closing;
	// no more than stops the closing within the step, the bodies don't bounce off each other
	auto const inverse{inverseMass(First, normal) + inverseMass(Second, normal)};
	auto force{CrushForce(Contact, First, Second)};
	if (inverse > 0.0)
	{
		force = std::min(force, closing / (inverse * Dt));
	}
	result.force = force;
	glm::dvec3 onSecond{normal * force};
	// the friction of the sides sliding along each other, no more than stops the sliding within the step
	auto const sliding{relative + normal * closing};
	if (auto const slide{glm::length(sliding)}; slide > 1e-6)
	{
		auto const way{sliding / slide};
		auto const slideinverse{inverseMass(First, way) + inverseMass(Second, way)};
		auto friction{derail_motion::contact_friction * force};
		if (slideinverse > 0.0)
		{
			friction = std::min(friction, slide / (slideinverse * Dt));
		}
		onSecond -= way * friction;
	}
	result.first = loadOf(First, -onSecond, Contact.point);
	result.second = loadOf(Second, onSecond, Contact.point);
	return result;
}

bool Climb::Update(Load const &Pushed, double const Travel)
{
	auto const climbs{Pushed.corner && Pushed.ratio >= derailment::climbing_limit};
	auto const climbed{m_window.update(climbs, Travel)};
	return climbed || Pushed.ratio >= 3.0 * derailment::climbing_limit;
}

} // namespace flank
