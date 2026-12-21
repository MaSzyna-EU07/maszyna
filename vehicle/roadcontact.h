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

#include "vehicle/derailmotion.h"

// the collisions of road vehicles (physics.collisions.road, with physics.collisions new): a train and a car at a level crossing,
// two cars at a junction (found by vehicle_table::updateRoadContacts() in the zones of vehicle/dynamic/roadzones.h), and a car
// running into the one ahead of it on its lane (physics::Vehicle::CollisionDetect()). the bodies meet as the footprints of
// derail_motion::collide() do.
//
// the hit: an impulse along the normal of the contact which stops the two closing in there and parts them with a small
// restitution, and the friction of the faces sliding along each other. a train keeps to its rails: it takes the impulse along
// them only, the rails take the rest. a car the train runs into, or a car in a hit closing in at wreckSpeed or more, is a wreck:
// free of its lane it takes the impulse with its turning, and goes on sliding on its tyres off the road
// (derail_motion::cause::road). a car meeting a car, or running into a train, slower only bumps: it stays on its lane. two closing
// in slower than closingFloor don't hit at all.
//
// what the hit takes of the energy of the motion crushes the faces in it. a car crushes by the linear model of Campbell (SAE
// 740565, the force per metre of the width of the face w (A + B c) at the crush c), a rail vehicle at the force its end gives at
// (the crush curve of physics/collision.h) and not at all along its side. the two faces in series carry the same force: the car
// takes the energy alone while its force stays under the one the end of the train gives at, past it the end of the train takes the
// rest at that force. so a car rarely crushes the end of a train, a lorry does. EN 15227 (scenario 3) checks a train against a
// deformable obstacle of 15 t at a level crossing at 110 km/h: tests/unit/test_road_contact.cpp sets the outcome beside it
namespace roadcontact
{

// [m/s] two road vehicles closing in slower only bump, faster they are wrecks: 15 km/h, about twice the speed of the barrier hit
// a car takes with no crush left (the b0 of Campbell, some 8 km/h). an assumption, not from a standard
inline constexpr double wreckSpeed{15.0 / 3.6};
// [m/s] two closing in slower than this don't hit: they touch, as a car waiting with its nose a few centimetres inside the
// outline of a train passing along it, whose closing speed is the rounding of the directions, some 1e-17 m/s either way
inline constexpr double closingFloor{0.1};
// the restitution of the hit: accident reconstruction takes about 0.1 for the closing speeds of crashes. Antonetti (SAE 980552)
// fitted it falling with the closing speed in bumper impacts; the value at crash speeds is the usual one of the literature and was
// not checked against that paper
inline constexpr double restitution{0.1};

// the linear crush of a face of a road vehicle (Campbell): A [N/m] the force per metre of width it takes with no crush left, B
// [N/m2] its rise per metre of crush
struct Stiffness
{
	double a{0.0};
	double b{0.0};
};
// the face of a road vehicle of the mass [kg] by the class of it: its front or rear (End), or its side
Stiffness StiffnessOf(double mass, bool end);

// a face in a hit: a road vehicle's crushes by its Stiffness over Width [m]; a rail vehicle's gives at Yield [N], with no yield
// (its side) it doesn't crush
struct Face
{
	bool road{true};
	Stiffness stiffness;
	double width{1.8};
	double yield{0.0};
};
// how the energy [J] crushes the two faces in series: the depth [m] each crushes by, and the force [N] they carry at the end
struct Crush
{
	double first{0.0};
	double second{0.0};
	double force{0.0};
};
Crush CrushOf(Face const &first, Face const &second, double energy);

// a vehicle in a hit
struct Body
{
	bool rail{false};
	double mass{0.0}; // [kg]
	derail_motion::footprint print;
	glm::dvec3 guide{0.0, 0.0, 1.0}; // along its track, level, the way its front faces
	double speed{0.0}; // along the guide [m/s]
	// a rail vehicle: the force [N] its end the hit is at gives at, by the crush curve of the end
	double frontYield{0.0};
	double rearYield{0.0};
	// a body off its lane or its rails already (a wreck, a derailed vehicle): free, moving at Velocity [m/s], level, and turning at
	// YawRate [rad/s], to the left positive; guide and speed don't count
	bool loose{false};
	glm::dvec3 velocity{0.0};
	double yawRate{0.0};
};

enum class Side
{
	front,
	rear,
	side
};

// what the hit does to one of the two
struct Share
{
	glm::dvec3 velocity{0.0}; // the change of the velocity [m/s], level; of a rail vehicle or a car on its lane along its guide
	double yawRate{0.0}; // [rad/s] the change of how fast a wreck turns, to the left positive
	Side side{Side::side}; // its face in the hit
	double crush{0.0}; // [m] of that face
	bool wrecked{false}; // a road vehicle thrown off its lane
	double across{0.0}; // [N] the mean force across its guide through the hit, to the left positive: what loads the wheels of a rail vehicle
};

struct Outcome
{
	double closing{0.0}; // [m/s] the speed the two closed in at, at the point and along the normal of the contact
	double energy{0.0}; // [J] of the motion the hit took
	double force{0.0}; // [N] the faces carried at the end of their crush
	double duration{0.0}; // [s] of the hit: the two crushing to a stop from the closing speed, at an even deceleration
	glm::dvec3 impulse{0.0}; // [N s] on the second, the first takes the opposite one
	Share first;
	Share second;
};
// the hit of the contact (its normal out of the first into the second); none when the two don't close in at its point at
// closingFloor or faster
Outcome Respond(derail_motion::contact const &contact, Body const &first, Body const &second);

} // namespace roadcontact
