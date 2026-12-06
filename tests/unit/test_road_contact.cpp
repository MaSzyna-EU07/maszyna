#include "stdafx.h"
#include "doctest.h"
#include "vehicle/roadcontact.h"
#include "vehicle/derailmotion.h"
#include "physics/collision.h"

#include <cmath>
#include <optional>

// the hits of road vehicles (physics.collisions.road): a train and a car at a level crossing, two cars at a junction or on one
// lane (vehicle/roadcontact.h)

namespace dm = derail_motion;
namespace rc = roadcontact;

namespace {

constexpr double kmh{1.0 / 3.6};
constexpr double g{9.81};

glm::dvec3 leftOf(glm::dvec3 const &front) {
	return glm::dvec3{front.z, 0.0, -front.x};
}

// a vehicle where it stands: Length over its buffers (a car: its own length, with the buffers the footprint takes off), Width
rc::Body body(bool const rail, double const mass, glm::dvec3 const &position, glm::dvec3 const &way, double const speed, double const length, double const width) {
	dm::pose pose;
	pose.position = position;
	pose.front = way;
	pose.left = leftOf(way);
	pose.up = glm::dvec3{0.0, 1.0, 0.0};
	rc::Body result;
	result.rail = rail;
	result.mass = mass;
	result.print = dm::footprint_of(pose, rail ? length : length + 2.0 * dm::buffer_length, width, rail ? 4.0 : 1.5);
	result.guide = way;
	result.speed = speed;
	return result;
}

// a locomotive pulling 100 t at the speed along +z, the front of its body (behind the buffers) at z = 0: the end gives at the
// peak of the crush curve of a locomotive (physics/collision.h), 4 MN
rc::Body train(double const speed, double const mass = 100e3) {
	auto result{body(true, mass, {0.0, 0.0, -8.0 + dm::buffer_length}, {0.0, 0.0, 1.0}, speed, 16.0, 3.0)};
	result.frontYield = 4.0e6;
	result.rearYield = 4.0e6;
	return result;
}

// a car crossing the rails along +x, its side against the front of the train
rc::Body car(double const mass = 1500.0, double const speed = 0.0, double const length = 4.5) {
	return body(false, mass, {0.0, 0.0, 0.9 - 0.05}, {1.0, 0.0, 0.0}, speed, length, 1.8);
}

std::optional<dm::contact> meet(rc::Body const &first, rc::Body const &second) {
	return dm::collide(first.print, second.print);
}

double momentum_along(rc::Body const &vehicle, rc::Share const &share, glm::dvec3 const &way) {
	return vehicle.mass * glm::dot(vehicle.guide * vehicle.speed + share.velocity, way);
}

} // namespace

TEST_CASE("the crush of two faces in series: a car takes it all under the yield of the end of a train, past it the end takes the rest") {
	rc::Face side;
	side.stiffness = rc::StiffnessOf(1500.0, false);
	side.width = 3.0;
	rc::Face end;
	end.road = false;
	end.yield = 4.0e6;
	// the energy F^2 / 2wB at the force of the crush of the car
	auto const soft{rc::CrushOf(side, end, 300e3)};
	CHECK(soft.second == 0.0);
	CHECK(soft.force == doctest::Approx(std::sqrt(2.0 * 300e3 * 3.0 * side.stiffness.b)));
	CHECK(soft.first == doctest::Approx((soft.force / 3.0 - side.stiffness.a) / side.stiffness.b));
	// a lorry, stiffer: its force reaches the yield of the end, which crushes at it
	rc::Face lorry;
	lorry.stiffness = rc::StiffnessOf(15e3, false);
	lorry.width = 3.0;
	auto const large{rc::CrushOf(end, lorry, 6.0e6)};
	CHECK(large.force == doctest::Approx(4.0e6));
	auto const lorryenergy{4.0e6 * 4.0e6 / (2.0 * 3.0 * lorry.stiffness.b)};
	CHECK(large.first == doctest::Approx((6.0e6 - lorryenergy) / 4.0e6));
	CHECK(large.second == doctest::Approx((4.0e6 / 3.0 - lorry.stiffness.a) / lorry.stiffness.b));
	// two cars: the same force in both, the softer face crushes more
	rc::Face front;
	front.stiffness = rc::StiffnessOf(1500.0, true);
	front.width = 1.8;
	auto const cars{rc::CrushOf(front, side, 100e3)};
	auto const energy{cars.force * cars.force / 2.0 * (1.0 / (front.width * front.stiffness.b) + 1.0 / (side.width * side.stiffness.b))};
	CHECK(energy == doctest::Approx(100e3));
	CHECK(cars.second > cars.first);
	CHECK(rc::CrushOf(front, side, 0.0).force == 0.0);
}

TEST_CASE("a train of 100 t at 80 km/h throws a car of 1.5 t off the crossing at about its own speed and loses under 1.5 km/h") {
	auto const locomotive{train(80.0 * kmh)};
	auto const struck{car()};
	auto const contact{meet(locomotive, struck)};
	REQUIRE(contact.has_value());
	auto const hit{rc::Respond(*contact, locomotive, struck)};
	CHECK(hit.closing == doctest::Approx(80.0 * kmh).epsilon(0.01));
	CHECK(hit.second.wrecked);
	CHECK_FALSE(hit.first.wrecked);
	CHECK(hit.first.side == rc::Side::front);
	CHECK(hit.second.side == rc::Side::side);
	// the car goes on ahead of the train, a little faster than it with the restitution of the hit
	auto const carspeed{glm::dot(hit.second.velocity, glm::dvec3{0.0, 0.0, 1.0})};
	auto const trainspeed{80.0 * kmh + glm::dot(hit.first.velocity, glm::dvec3{0.0, 0.0, 1.0})};
	CHECK(carspeed >= trainspeed);
	CHECK(carspeed <= trainspeed * 1.15);
	CHECK(80.0 * kmh - trainspeed < 1.5 * kmh);
	CHECK(80.0 * kmh - trainspeed > 0.0);
	// the momentum along the rails is kept
	auto const way{glm::dvec3{0.0, 0.0, 1.0}};
	CHECK(momentum_along(locomotive, hit.first, way) + momentum_along(struck, hit.second, way) == doctest::Approx(locomotive.mass * 80.0 * kmh).epsilon(1e-6));
	// the side of the car crushes deep; the force stays far under what the end of the locomotive gives at
	CHECK(hit.second.crush > 0.3);
	CHECK(hit.second.crush < 1.5);
	CHECK(hit.first.crush == 0.0);
	CHECK(hit.force < 4.0e6);
	// the energy the hit took is that of the motion of the car relative to the train, but what the restitution gives back
	auto const reduced{locomotive.mass * struck.mass / (locomotive.mass + struck.mass)};
	CHECK(hit.energy == doctest::Approx(0.5 * reduced * std::pow(80.0 * kmh, 2.0) * (1.0 - rc::restitution * rc::restitution)).epsilon(0.02));
}

TEST_CASE("a lorry of 15 t at 110 km/h, the obstacle of scenario 3 of EN 15227, crushes the end of the train, at a mean deceleration under 7.5 g") {
	// EN 15227 scenario 3: a 15 t deformable obstacle at a level crossing at 110 km/h, the survival space of the train decelerated
	// by 7.5 g at most on average. the obstacle here is a lorry standing across the rails
	auto const locomotive{train(110.0 * kmh, 80e3)};
	auto const lorry{body(false, 15e3, {0.0, 0.0, 1.25 - 0.05}, {1.0, 0.0, 0.0}, 0.0, 10.0, 2.5)};
	auto const contact{meet(locomotive, lorry)};
	REQUIRE(contact.has_value());
	auto const hit{rc::Respond(*contact, locomotive, lorry)};
	CHECK(hit.second.wrecked);
	// past the yield of the end: the end crushes, the lorry by what its side takes up to that force
	CHECK(hit.force == doctest::Approx(4.0e6));
	CHECK(hit.first.crush > collision::crush_mark);
	CHECK(hit.second.crush > 0.5);
	// the train slows down by the impulse, at the force of the crush over the time of it
	auto const deceleration{hit.force / locomotive.mass};
	CHECK(deceleration < 7.5 * g);
	auto const trainspeed{110.0 * kmh + glm::dot(hit.first.velocity, glm::dvec3{0.0, 0.0, 1.0})};
	CHECK(110.0 * kmh - trainspeed == doctest::Approx(lorry.mass * 110.0 * kmh * (1.0 + rc::restitution) / (locomotive.mass + lorry.mass)).epsilon(0.02));
}

TEST_CASE("two cars at 50 km/h, one into the side of the other: both wrecks, the struck one thrown along the way of the striker") {
	// the striker along +z, its front at the middle of the side of the other one, which goes along +x at 30 km/h
	auto const striker{body(false, 1500.0, {0.0, 0.0, -2.25 + 0.05}, {0.0, 0.0, 1.0}, 50.0 * kmh, 4.5, 1.8)};
	auto const struck{body(false, 1300.0, {0.0, 0.0, 0.9}, {1.0, 0.0, 0.0}, 30.0 * kmh, 4.2, 1.8)};
	auto const contact{meet(striker, struck)};
	REQUIRE(contact.has_value());
	auto const hit{rc::Respond(*contact, striker, struck)};
	CHECK(hit.first.wrecked);
	CHECK(hit.second.wrecked);
	CHECK(hit.first.side == rc::Side::front);
	CHECK(hit.second.side == rc::Side::side);
	// the momentum of the two is kept, free of their lanes
	auto const before{striker.mass * striker.guide * striker.speed + struck.mass * struck.guide * struck.speed};
	auto const after{striker.mass * (striker.guide * striker.speed + hit.first.velocity) + struck.mass * (struck.guide * struck.speed + hit.second.velocity)};
	CHECK(glm::length(after - before) < 1e-6 * glm::length(before));
	// the struck one is pushed along +z, the striker slowed down
	CHECK(hit.second.velocity.z > 5.0);
	CHECK(hit.first.velocity.z < -5.0);
	// the side is softer than the front
	CHECK(hit.second.crush > hit.first.crush);
}

TEST_CASE("two cars bumping slower than the wreck speed stay on their lanes, and two parting don't hit") {
	// on one lane along +z, the rear one 10 km/h faster
	auto const behind{body(false, 1500.0, {0.0, 0.0, -2.25 + 0.05}, {0.0, 0.0, 1.0}, 20.0 * kmh, 4.5, 1.8)};
	auto const ahead{body(false, 1500.0, {0.0, 0.0, 2.25}, {0.0, 0.0, 1.0}, 10.0 * kmh, 4.5, 1.8)};
	auto const contact{meet(behind, ahead)};
	REQUIRE(contact.has_value());
	auto const bump{rc::Respond(*contact, behind, ahead)};
	CHECK_FALSE(bump.first.wrecked);
	CHECK_FALSE(bump.second.wrecked);
	CHECK(bump.first.side == rc::Side::front);
	CHECK(bump.second.side == rc::Side::rear);
	CHECK(bump.second.velocity.z > 0.0);
	CHECK(bump.first.velocity.z < 0.0);
	// at 30 km/h more than the one ahead: both wrecks
	auto faster{behind};
	faster.speed = 40.0 * kmh;
	CHECK(rc::Respond(*contact, faster, ahead).second.wrecked);
	// standing in a queue, touching: no hit at all
	auto standing{behind};
	standing.speed = 0.0;
	auto waiting{ahead};
	waiting.speed = 0.0;
	auto const queue{rc::Respond(*contact, standing, waiting)};
	CHECK(queue.closing == 0.0);
	CHECK(glm::length(queue.impulse) == 0.0);
	CHECK_FALSE(queue.first.wrecked);
}

TEST_CASE("a car running into the side of a moving train loads the wheels of the train across, the train keeps its speed") {
	auto const passing{body(true, 50e3, {0.0, 0.0, 0.0}, {0.0, 0.0, 1.0}, 60.0 * kmh, 24.0, 2.9)};
	// the car along -x at 70 km/h, its front against the right side of the train
	auto const striking{body(false, 1500.0, {1.45 + 2.25 - 0.05, 0.0, 0.0}, {-1.0, 0.0, 0.0}, 70.0 * kmh, 4.5, 1.8)};
	auto const contact{meet(passing, striking)};
	REQUIRE(contact.has_value());
	auto const hit{rc::Respond(*contact, passing, striking)};
	CHECK(hit.second.wrecked);
	CHECK(hit.first.side == rc::Side::side);
	CHECK(hit.second.side == rc::Side::front);
	CHECK(hit.first.crush == 0.0);
	// the car hits its left side (+x) and pushes it to its right; along the rails only the friction of the side, little
	CHECK(hit.first.across < 0.0);
	CHECK(std::abs(glm::dot(hit.first.velocity, glm::dvec3{0.0, 0.0, 1.0})) < 1.0 * kmh);
	// the car bounces off the side with the restitution, and the friction of the side carries it along with the train
	CHECK(hit.second.velocity.x == doctest::Approx((1.0 + rc::restitution) * 70.0 * kmh).epsilon(0.01));
	CHECK(hit.second.velocity.z > 0.0);
}
