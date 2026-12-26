/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "vehicle/derailmotion.h"

#include "physics/derailment.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <random>
#include <type_traits>

namespace derail_motion {

namespace {

glm::dvec3 const world_up{0.0, 1.0, 0.0};

// the vector level, of unit length; the fallback for one standing up
glm::dvec3 level(glm::dvec3 const &Vector, glm::dvec3 const &Fallback = {0.0, 0.0, 1.0}) {
	glm::dvec3 const flat{Vector.x, 0.0, Vector.z};
	auto const length{glm::length(flat)};
	return length > 1e-9 ? flat / length : Fallback;
}

// to the left of a level heading, as TDynamicObject has it: up x front
glm::dvec3 left_of(glm::dvec3 const &Front) {
	return glm::dvec3{Front.z, 0.0, -Front.x};
}

// the vector turned about the axis by the angle, right-handed
glm::dvec3 turned(glm::dvec3 const &Vector, glm::dvec3 const &Axis, double const Angle) {
	auto const c{std::cos(Angle)};
	auto const s{std::sin(Angle)};
	return Vector * c + glm::cross(Axis, Vector) * s + Axis * (glm::dot(Axis, Vector) * (1.0 - c));
}

double sign_of(double const Value) {
	if (Value > 0.0) {
		return 1.0;
	}
	return Value < 0.0 ? -1.0 : 0.0;
}

// the height of the triangle over the point, if it is over it (in the plan)
std::optional<double> height_in(mesh_ground::triangle const &Triangle, double const X, double const Z) {
	auto const &a{Triangle[0]};
	auto const &b{Triangle[1]};
	auto const &c{Triangle[2]};
	auto const determinant{(b.z - c.z) * (a.x - c.x) + (c.x - b.x) * (a.z - c.z)};
	if (std::abs(determinant) < 1e-12) {
		// standing on its edge, a wall
		return std::nullopt;
	}
	auto const u{((b.z - c.z) * (X - c.x) + (c.x - b.x) * (Z - c.z)) / determinant};
	auto const v{((c.z - a.z) * (X - c.x) + (a.x - c.x) * (Z - c.z)) / determinant};
	auto const w{1.0 - u - v};
	if (constexpr double edge{-1e-9}; u < edge || v < edge || w < edge) {
		return std::nullopt;
	}
	return u * a.y + v * b.y + w * c.y;
}

} // namespace

namespace {

// the angle [rad] from the first level direction to the second, to the left positive
double angle_between(glm::dvec3 const &From, glm::dvec3 const &To) {
	return std::atan2(glm::dot(To, left_of(From)), glm::dot(To, From));
}

// the beams of two ends further apart across than this have gone past each other [m]
constexpr double beam_reach{2.0};
// nor do they meet pressed into each other deeper than this and the crush of both ends [m]
constexpr double beam_depth{1.5};
// the buffers of two ends this far apart along the line between them are apart, the coupling straight between [m]
constexpr double buffer_reach{0.1};
// across the heading of a road wreck sliding sideways off the road surface, its wheels furrowing the soil of a verge or a
// field: the soil trip, behind most of the rollovers of cars (NHTSA). chosen so that a car of the usual shape (the unit test
// "a road wreck tripped over off the road") trips over reaching the field sideways at some 25 km/h and not at walking
// speed, the order of the critical sliding velocity of the rollover metrics of NHTSA; an estimate, neither taken from a
// soil trip test nor checked against the NHTSA figures. a higher one trips it hardly sooner: the energy of the roll limits it
constexpr double soilTripFriction{2.5};

} // namespace

double sliding_friction(double const Tipping, bool const Guided) {
	if (Guided) {
		return guided_friction;
	}
	auto const share{std::clamp(std::abs(Tipping) / body::half_turn, 0.0, 1.0)};
	return std::lerp(derailment::off_rails_friction, derailment::overturned_friction, share);
}

namespace {

// it goes straight on as it was going, with no departure angle nor its scatter: off the end of the track, pushed off in a
// collision, or thrown by a road collision, whose hit gives it its way (body::kick())
bool straightOn(cause const Cause) {
	using enum cause;
	return Cause == end_of_track || Cause == collision || Cause == road;
}

} // namespace

double departure_angle(cause const Cause, double const Speed, double const Acceleration) {
	if (straightOn(Cause)) {
		return 0.0;
	}
	auto const sideways{std::sqrt(2.0 * std::abs(Acceleration) * climb_width)};
	return std::min(most_departure, std::atan2(sideways, std::max(std::abs(Speed), 1.0)));
}

scatter draw_scatter(std::uint32_t const Seed) {
	// the raw numbers of the engine are the same with every library, the distributions of <random> aren't
	std::mt19937 engine{Seed}; // NOSONAR: seeded on purpose, so that a derailment can be repeated; nothing secret is drawn
	auto const uniform = [&engine](double const Low, double const High) { return Low + (High - Low) * ((static_cast<double>(engine()) + 0.5) / 4294967296.0); };
	scatter result;
	result.departure = uniform(-0.01, 0.01);
	result.yaw = uniform(-0.02, 0.02);
	result.yaw_rate = uniform(-0.02, 0.02);
	result.friction_front = uniform(0.85, 1.15);
	result.friction_rear = uniform(0.85, 1.15);
	auto const bites{uniform(0.0, 1.0) < 2.0 / 3.0};
	auto const when{uniform(0.2, 1.5)};
	auto const howlong{uniform(0.3, 0.8)};
	auto const how{uniform(2.0, 4.0)};
	auto const side{uniform(0.0, 1.0) < 0.5 ? -1 : 1};
	if (bites) {
		result.dig_in = when;
		result.dig_in_time = howlong;
		result.dig_in_friction = how;
		result.dig_in_side = side;
	}
	return result;
}

std::uint32_t seed_of(std::uint32_t const Run, std::string_view const Name) {
	// FNV-1a of the name, mixed with the seed of the run
	std::uint32_t hash{2166136261u};
	for (auto const character : Name) {
		hash = (hash ^ static_cast<std::uint8_t>(character)) * 16777619u;
	}
	hash ^= Run + 0x9e3779b9u + (hash << 6) + (hash >> 2);
	return hash;
}

meeting meet(end_point const &First, end_point const &Second) {
	meeting result;
	auto const outward{level(First.outward)};
	auto const otherward{level(Second.outward, -outward)};
	result.point = First.point;
	result.push = level(outward - otherward, outward);
	result.bend = angle_between(outward, -otherward);
	glm::dvec3 const apart{Second.point.x - First.point.x, 0.0, Second.point.z - First.point.z};
	auto const along{glm::dot(apart, result.push)};
	auto const across{glm::dot(apart, left_of(result.push))};
	auto const distance{glm::length(apart)};
	// the coupling draws hook to hook, between the headstocks behind the buffers: along the bisector of the bend by the
	// depth of both, across as far as the ends are apart across. so ends side by side with their buffers almost touching
	// pull each other at a modest angle, not straight across (GH#579)
	auto const hooks{apart + (outward - otherward) * hook_depth};
	auto const hooksalong{glm::dot(hooks, result.push)};
	result.pull = hooksalong > 0.05 ? hooks / glm::length(hooks) : result.push;
	// the ends face each other (bent by less than a right angle) and meet within the depth of the buffers and the ends
	// crushed behind them
	auto const depth{beam_depth + std::max(First.crush, 0.0) + std::max(Second.crush, 0.0)};
	if (auto const facing{glm::dot(outward, otherward) < 0.0}; along <= 0.0 && facing && along > -depth && std::abs(across) < beam_reach) {
		// the buffers press into each other
		result.gap = along;
	}
	else if (along <= 0.0) {
		// the ends went past each other, or one body turned about: only the coupling holds them, stretched as far as the
		// beams are apart, and it draws them back the way that closes it: between the beams, not hook to hook, whose line
		// turns about over the hooks gone past each other
		result.gap = distance;
		result.pull = distance > 0.05 ? apart / distance : result.push;
	}
	else {
		// apart, the coupling between the middles of the beams; as they come together, the buffers in line
		result.gap = std::hypot(along, across) - std::abs(across) * std::max(0.0, 1.0 - along / buffer_reach);
	}
	// the buffers of the outer side of a body rolled against the other one lift or drop by its roll
	auto const apartinheight{std::abs(Second.point.y - First.point.y) + buffer_half_spacing * std::abs(std::sin(Second.roll - First.roll))};
	result.overlap = std::clamp(1.0 - apartinheight / buffer_head, 0.0, 1.0);
	return result;
}

end_force force_on(meeting const &Meeting, double const Compression) {
	end_force result;
	result.point = Meeting.point;
	if (Compression > 0.0) {
		// the inner buffer of the bend takes more of the push, all of it past the play of the buffers; as far as the
		// buffers meet in height, and as much of it as a buffer takes, the rest at the middle of the beam
		auto const holding{buffer_half_spacing * Meeting.overlap * std::min(1.0, buffer_limit / Compression)};
		result.point += left_of(Meeting.push) * (holding * std::clamp(Meeting.bend / buffer_lock, -1.0, 1.0));
		result.force = -Meeting.push * Compression;
	}
	else {
		result.force = Meeting.pull * (-Compression);
	}
	return result;
}

footprint footprint_of(pose const &Pose, double const Length, double const Width, double const Height) {
	footprint result;
	result.axis = level(Pose.front);
	auto const left{left_of(result.axis)};
	auto const flat{std::max(std::hypot(Pose.front.x, Pose.front.z), 0.1)};
	auto const crushedfront{std::max(Pose.crushed_front, 0.0)};
	auto const crushedrear{std::max(Pose.crushed_rear, 0.0)};
	result.half_length = std::max(0.5 * (Length - crushedfront - crushedrear) - buffer_length, 0.5) * flat;
	// the corners of its cross section, from the rails to the roof, as it is rolled
	auto low{std::numeric_limits<double>::max()};
	auto high{std::numeric_limits<double>::lowest()};
	auto mostleft{std::numeric_limits<double>::lowest()};
	auto mostright{std::numeric_limits<double>::max()};
	for (auto const across : {-0.5 * Width, 0.5 * Width}) {
		for (auto const up : {0.0, Height}) {
			auto const corner{Pose.position + Pose.left * across + Pose.up * up};
			auto const aside{glm::dot(corner - Pose.position, left)};
			mostleft = std::max(mostleft, aside);
			mostright = std::min(mostright, aside);
			low = std::min(low, corner.y);
			high = std::max(high, corner.y);
		}
	}
	result.half_width = 0.5 * (mostleft - mostright);
	// the crushed ends move the middle of what is left of the body away from the end crushed more
	result.centre = glm::dvec3{Pose.position.x, 0.0, Pose.position.z} + left * (0.5 * (mostleft + mostright)) + result.axis * (0.5 * (crushedrear - crushedfront) * flat);
	// pitched, the ends rise and drop by the slope over half its length
	auto const rise{std::abs(Pose.front.y) / flat * result.half_length};
	result.low = low - rise;
	result.high = high + rise;
	return result;
}

namespace {

// the corners of the footprint, in turn round it
std::array<glm::dvec3, 4> corners_of(footprint const &Print) {
	auto const along{Print.axis * Print.half_length};
	auto const across{left_of(Print.axis) * Print.half_width};
	return {Print.centre + along + across, Print.centre + along - across, Print.centre - along - across, Print.centre - along + across};
}

// whether the point is inside the footprint (in the plan)
bool inside(footprint const &Print, glm::dvec3 const &Point) {
	glm::dvec3 const offset{Point.x - Print.centre.x, 0.0, Point.z - Print.centre.z};
	return std::abs(glm::dot(offset, Print.axis)) <= Print.half_length && std::abs(glm::dot(offset, left_of(Print.axis))) <= Print.half_width;
}

double cross_up(glm::dvec3 const &Arm, glm::dvec3 const &Force) {
	// about the vertical, to the left positive
	return Arm.z * Force.x - Arm.x * Force.z;
}

// the inverse of the mass the body moves with at the point the way of the direction
double inverse_mass(contact_body const &Body, glm::dvec3 const &Point, glm::dvec3 const &Direction) {
	if (Body.mass <= 0.0) {
		return 0.0;
	}
	if (Body.guided) {
		auto const along{glm::dot(Direction, Body.guide)};
		return along * along / Body.mass;
	}
	glm::dvec3 const arm{Point.x - Body.base.x, 0.0, Point.z - Body.base.z};
	auto const turning{cross_up(arm, Direction)};
	return (1.0 + turning * turning / std::max(Body.gyration, 1e-3)) / Body.mass;
}

} // namespace

std::optional<contact> collide(footprint const &First, footprint const &Second) {
	if (std::min(First.high, Second.high) - std::max(First.low, Second.low) < height_overlap) {
		// one goes over the other
		return std::nullopt;
	}
	// the separating axes: the sides of both rectangles; the one they overlap least across is the way out
	auto const first{corners_of(First)};
	auto const second{corners_of(Second)};
	glm::dvec3 const apart{Second.centre.x - First.centre.x, 0.0, Second.centre.z - First.centre.z};
	contact result;
	result.depth = std::numeric_limits<double>::max();
	for (auto const &axis : {First.axis, left_of(First.axis), Second.axis, left_of(Second.axis)}) {
		auto spread = [&axis](std::array<glm::dvec3, 4> const &Corners) {
			auto low{std::numeric_limits<double>::max()};
			auto high{std::numeric_limits<double>::lowest()};
			for (auto const &corner : Corners) {
				auto const along{glm::dot(corner, axis)};
				low = std::min(low, along);
				high = std::max(high, along);
			}
			return std::pair{low, high};
		};
		auto const [low1, high1]{spread(first)};
		auto const [low2, high2]{spread(second)};
		auto const overlap{std::min(high1, high2) - std::max(low1, low2)};
		if (overlap <= 0.0) {
			return std::nullopt;
		}
		if (overlap < result.depth) {
			result.depth = overlap;
			result.normal = glm::dot(apart, axis) >= 0.0 ? axis : -axis;
		}
	}
	// the point: the middle of the corners of each inside the other, or of where the overlap is
	glm::dvec3 sum{0.0};
	auto count{0};
	for (auto const &corner : first) {
		if (inside(Second, corner)) {
			sum += corner;
			++count;
		}
	}
	for (auto const &corner : second) {
		if (inside(First, corner)) {
			sum += corner;
			++count;
		}
	}
	if (count > 0) {
		result.point = sum / static_cast<double>(count);
	}
	else {
		// crossed without a corner inside the other (two long sides across each other): between the middles
		result.point = 0.5 * (First.centre + Second.centre);
	}
	result.point.y = 0.0;
	return result;
}

glm::dvec3 velocity_at(contact_body const &Body, glm::dvec3 const &Point) {
	if (Body.guided) {
		return Body.velocity;
	}
	// turning about the vertical at the yaw rate: up x arm
	glm::dvec3 const arm{Point.x - Body.base.x, 0.0, Point.z - Body.base.z};
	return Body.velocity + Body.yaw_rate * glm::dvec3{arm.z, 0.0, -arm.x};
}

glm::dvec3 contact_impulse(contact const &Contact, contact_body const &First, contact_body const &Second) {
	return contact_impulse(Contact, First, Second, contact_restitution);
}

glm::dvec3 contact_impulse(contact const &Contact, contact_body const &First, contact_body const &Second, double const Restitution) {
	auto const &normal{Contact.normal};
	auto const relative{velocity_at(Second, Contact.point) - velocity_at(First, Contact.point)};
	auto const closing{glm::dot(relative, normal)};
	if (closing >= 0.0) {
		// parting already
		return glm::dvec3{0.0};
	}
	auto const inverse{inverse_mass(First, Contact.point, normal) + inverse_mass(Second, Contact.point, normal)};
	if (inverse <= 0.0) {
		return glm::dvec3{0.0};
	}
	auto const push{-(1.0 + Restitution) * closing / inverse};
	glm::dvec3 result{normal * push};
	// the friction of the sides sliding along each other, no more than stops the sliding
	auto const sliding{relative - normal * closing};
	if (auto const slide{glm::length(sliding)}; slide > 1e-6) {
		auto const along{sliding / slide};
		auto const alonginverse{inverse_mass(First, Contact.point, along) + inverse_mass(Second, Contact.point, along)};
		if (alonginverse > 0.0) {
			result -= along * std::min(contact_friction * push, slide / alonginverse);
		}
	}
	return result;
}

std::pair<glm::dvec3, double> impulse_change(contact_body const &Body, glm::dvec3 const &Impulse, glm::dvec3 const &Point) {
	if (Body.mass <= 0.0) {
		return {glm::dvec3{0.0}, 0.0};
	}
	if (Body.guided) {
		return {Body.guide * (glm::dot(Impulse, Body.guide) / Body.mass), 0.0};
	}
	glm::dvec3 const arm{Point.x - Body.base.x, 0.0, Point.z - Body.base.z};
	return {glm::dvec3{Impulse.x, 0.0, Impulse.z} / Body.mass, cross_up(arm, Impulse) / (Body.mass * std::max(Body.gyration, 1e-3))};
}

std::optional<double> stopping_distance(double const Speed, double const Friction, double const Grade) {
	auto const angle{std::atan(Grade)};
	auto const deceleration{gravity * (Friction * std::cos(angle) + std::sin(angle))};
	if (deceleration <= 0.0) {
		return std::nullopt;
	}
	return Speed * Speed / (2.0 * deceleration);
}

double pull_ratio(double const Force, double const Angle, double const Mass, int const Axles) {
	auto const axles{std::max(Axles, 2)};
	auto const load{Mass * gravity / (2.0 * axles)};
	if (load <= 0.0) {
		return 0.0;
	}
	auto const across{std::abs(Force * std::sin(Angle))};
	return across / (0.5 * axles) / load;
}

// ---- the ground

std::optional<double> flat_ground::height(double, double, double) const {
	return m_level;
}

mesh_ground::mesh_ground(std::vector<triangle> const &Triangles, glm::dvec2 const &Min, glm::dvec2 const &Max, double const Cell) : m_min{Min}, m_max{glm::max(Max, Min + glm::dvec2{1.0})}, m_cell{std::max(Cell, 1.0)} {
	auto const size{m_max - m_min};
	// a million cells at most
	m_cell = std::max(m_cell, std::sqrt(size.x * size.y / 1e6));
	m_columns = static_cast<std::size_t>(std::ceil(size.x / m_cell));
	m_rows = static_cast<std::size_t>(std::ceil(size.y / m_cell));
	m_cells.resize(m_columns * m_rows);
	auto const column = [this](double const X) { return static_cast<std::size_t>(std::clamp(std::floor((X - m_min.x) / m_cell), 0.0, static_cast<double>(m_columns - 1))); };
	auto const row = [this](double const Z) { return static_cast<std::size_t>(std::clamp(std::floor((Z - m_min.y) / m_cell), 0.0, static_cast<double>(m_rows - 1))); };
	for (auto const &triangle : Triangles) {
		auto const low{glm::min(glm::min(triangle[0], triangle[1]), triangle[2])};
		auto const high{glm::max(glm::max(triangle[0], triangle[1]), triangle[2])};
		if (high.x < m_min.x || low.x > m_max.x || high.z < m_min.y || low.z > m_max.y) {
			continue;
		}
		auto const index{m_triangles.size()};
		m_triangles.push_back(triangle);
		for (auto r = row(low.z); r <= row(high.z); ++r) {
			for (auto c = column(low.x); c <= column(high.x); ++c) {
				m_cells[r * m_columns + c].push_back(index);
			}
		}
	}
}

bool mesh_ground::covers(double const X, double const Z) const {
	return X >= m_min.x && X <= m_max.x && Z >= m_min.y && Z <= m_max.y;
}

bool mesh_ground::covers(glm::dvec2 const &Min, glm::dvec2 const &Max) const {
	return Min.x >= m_min.x && Min.y >= m_min.y && Max.x <= m_max.x && Max.y <= m_max.y;
}

mesh_ground mesh_ground::cropped(glm::dvec2 const &Min, glm::dvec2 const &Max) const {
	return mesh_ground{m_triangles, Min, Max, m_cell};
}

std::optional<std::size_t> mesh_ground::cell_of(double const X, double const Z) const {
	if (false == covers(X, Z) || m_cells.empty()) {
		return std::nullopt;
	}
	auto const column{std::min(static_cast<std::size_t>((X - m_min.x) / m_cell), m_columns - 1)};
	auto const row{std::min(static_cast<std::size_t>((Z - m_min.y) / m_cell), m_rows - 1)};
	return row * m_columns + column;
}

std::optional<double> mesh_ground::height(double const X, double const Z, double const Ceiling) const {
	auto const cell{cell_of(X, Z)};
	if (false == cell.has_value()) {
		return std::nullopt;
	}
	std::optional<double> highest;
	for (auto const index : m_cells[*cell]) {
		auto const found{height_in(m_triangles[index], X, Z)};
		if (found.has_value() && *found <= Ceiling && (false == highest.has_value() || *found > *highest)) {
			highest = found;
		}
	}
	return highest;
}

double formation::height(double const X, double const Z) const {
	auto const across{std::abs(glm::dot(glm::dvec3{X, 0.0, Z} - glm::dvec3{point.x, 0.0, point.z}, left_of(level(direction))))};
	auto const top{point.y - depth};
	if (across <= half_width) {
		return top;
	}
	return top - (across - half_width) / std::max(slope, 0.1);
}

bool formation::reaches(double const X, double const Z) const {
	auto const across{std::abs(glm::dot(glm::dvec3{X, 0.0, Z} - glm::dvec3{point.x, 0.0, point.z}, left_of(level(direction))))};
	return across <= half_width + std::max(toe, 0.0) * std::max(slope, 0.1);
}

bool formation::OnTop(double const X, double const Z) const {
	return std::abs(glm::dot(glm::dvec3{X, 0.0, Z} - glm::dvec3{point.x, 0.0, point.z}, left_of(level(direction)))) <= half_width;
}

bool site::Firm(double const X, double const Z) const {
	return m_terrain == nullptr || m_bed.OnTop(X, Z);
}

std::optional<double> site::height(double const X, double const Z, double const Ceiling) const {
	auto const bed{m_bed.height(X, Z)};
	std::optional<double> result;
	if (m_terrain == nullptr) {
		// no terrain: level with the top of the ballast
		result = m_bed.point.y - m_bed.depth;
	}
	else {
		result = m_terrain->height(X, Z, Ceiling);
		if (false == result.has_value() && false == m_bed.reaches(X, Z)) {
			// terrain, but none here, and past the toe of the bed: nothing says where the ground is. (where the terrain
			// has ground, the slope goes on under it, so a field deeper than the toe is found, not a floor at the toe)
			return std::nullopt;
		}
	}
	if (bed <= Ceiling && (false == result.has_value() || bed > *result)) {
		result = bed;
	}
	return result;
}

// ---- the vehicle

void body::begin(start const &Start, vehicle_shape const &Shape, ground const &Ground, scatter const &Scatter) {
	*this = body{};
	m_active = true;
	m_reason = Start.reason;
	m_shape = Shape;
	m_scatter = Scatter;
	// the body a box turning about its middle
	m_way.yawgyration = std::max((Shape.length * Shape.length + Shape.width * Shape.width) / 12.0, 1.0);

	m_lean.pivot = 0.5 * std::max(Shape.contact_spacing, 0.5);
	auto const centre{std::max(Shape.centre_of_gravity, 0.3)};
	m_lean.lever = centre + Shape.flexibility * std::max(0.0, centre - Shape.roll_centre);
	m_lean.angle = std::atan2(m_lean.pivot, m_lean.lever);
	m_lean.reach = std::hypot(m_lean.pivot, m_lean.lever);
	// the body a box rolling about its middle, carried over to the wheels it tips about
	m_lean.gyration = m_lean.reach * m_lean.reach + (Shape.width * Shape.width + Shape.height * Shape.height) / 12.0;

	m_position = Start.position;
	m_start.origin = Start.position;
	m_way.front = level(Start.front);
	m_start.line = level(Start.line, m_way.front);
	m_pace.forward = Start.speed;
	// out of the curve, the way it travels
	auto const direction{Start.speed < 0.0 ? -1.0 : 1.0};
	auto turn{Start.outward * direction * departure_angle(Start.reason, Start.speed, Start.acceleration)};
	if (false == straightOn(Start.reason)) {
		turn += Scatter.departure;
	}
	m_way.front = level(turned(m_way.front, world_up, turn), m_way.front);
	m_way.axis = level(turned(m_way.front, world_up, Scatter.yaw), m_way.front);

	if (Start.reason == cause::overturned) {
		m_guide.on = true;
		m_guide.outward = Start.outward != 0 ? Start.outward : 1;
		m_guide.acceleration = std::abs(Start.acceleration);
		m_guide.speed = std::max(std::abs(Start.speed), 0.1);
	}
	else {
		m_way.yawrate = Scatter.yaw_rate;
	}
	auto const foot{find_footing(Ground)};
	m_slope.pitch = foot.grade;
	m_slope.grade = foot.grade;
	m_slope.cross = foot.cross;
	place();
}

void body::step(double const Dt, double const Distance, double const Speed, ground const &Ground, std::array<end_force, 2> const &Ends) {
	if (false == m_active || Dt <= 0.0) {
		return;
	}
	// where the forces of the couplings act on the body, which turns under them through the step
	for (std::size_t end = 0; end < Ends.size(); ++end) {
		glm::dvec3 const arm{Ends[end].point.x - m_position.x, 0.0, Ends[end].point.z - m_position.z};
		m_ends[end].force = glm::dvec3{Ends[end].force.x, 0.0, Ends[end].force.z};
		m_ends[end].along = glm::dot(arm, m_way.axis);
		m_ends[end].across = glm::dot(arm, left_of_heading());
	}
	auto const steps{std::max(1, static_cast<int>(std::ceil(Dt / substep - 1e-9)))};
	auto const dt{Dt / steps};
	auto const startspeed{m_pace.forward};
	// the heading turned about within the step goes the other way along with the rest of the step
	auto direction{1.0};
	for (int index = 1; index <= steps; ++index) {
		auto const speed{std::lerp(startspeed, direction * Speed, static_cast<double>(index) / steps)};
		auto const reversals{m_way.reversals};
		advance(dt, direction * Distance / steps, speed, Ground);
		if (m_way.reversals != reversals) {
			direction = -direction;
		}
	}
	m_pace.forward = direction * Speed;
	place();
}

void body::advance(double const Dt, double const Distance, double const Speed, ground const &Ground) {
	m_position += m_way.front * Distance + left_of_heading() * (m_pace.lateral * Dt);
	m_pace.travelled += std::hypot(Distance, m_pace.lateral * Dt);
	m_time += Dt;
	auto const foot{find_footing(Ground)};
	m_slope.pitch = foot.grade;
	// along the way it goes: of the slope along the body and across it
	m_slope.grade = foot.grade * glm::dot(m_way.front, m_way.axis) + foot.cross * glm::dot(m_way.front, left_of_heading());
	m_slope.cross = foot.cross;
	firm = Ground.Firm(m_position.x, m_position.z);
	fall(Dt, foot.level, std::hypot(Distance, m_pace.lateral * Dt));
	slide(Dt, foot.cross);
	tip(Dt, foot.cross, Speed);
	turn(Dt, Speed);
	if (m_guide.on) {
		m_guide.time += Dt;
		if (m_tip.angle >= m_lean.angle || std::abs(Speed) < 0.5 || m_guide.time > guidance_time) {
			m_guide.on = false;
		}
	}
}

body::footing body::find_footing(ground const &Ground) const {
	auto const left{left_of_heading()};
	// a step up under the middle, and as much more under a support away from it as a slope of 2 in 1 rises: what is
	// higher is over the vehicle, not under it (a bridge, a roof), and the ground under the slope of a bank isn't the
	// ground the support stands on
	constexpr double steepest{2.0};
	auto const sample = [&Ground, this](glm::dvec3 const &Point) {
		auto const reach{std::hypot(Point.x - m_position.x, Point.z - m_position.z)};
		return Ground.height(Point.x, Point.z, m_position.y + step_up + steepest * reach).value_or(m_position.y);
	};
	auto const ahead{m_way.axis * (0.5 * std::max(m_shape.base, 1.0))};
	// upright it stands on its wheels; tipping over, it comes to rest on the side of its body, which reaches out
	// from the wheels it tips about as far as the body is high
	auto const lean{std::sin(m_tip.angle)};
	auto const middle{left * (m_tip.side * lean * 0.5 * m_shape.height)};
	auto const span{m_lean.pivot + lean * std::max(0.0, 0.5 * m_shape.height - m_lean.pivot)};
	auto const aside{left * span};
	auto const frontleft{sample(m_position + middle + ahead + aside)};
	auto const frontright{sample(m_position + middle + ahead - aside)};
	auto const rearleft{sample(m_position + middle - ahead + aside)};
	auto const rearright{sample(m_position + middle - ahead - aside)};
	footing result;
	result.level = std::max(0.25 * (frontleft + frontright + rearleft + rearright), sample(m_position));
	// a step under one support is no slope steeper than 2 in 1
	result.grade = std::clamp((frontleft + frontright - rearleft - rearright) / (2.0 * std::max(m_shape.base, 1.0)), -steepest, steepest);
	result.cross = std::clamp((frontleft + rearleft - frontright - rearright) / (4.0 * span), -steepest, steepest);
	return result;
}

void body::fall(double const Dt, double const Level, double const Travel) {
	// on the ground it follows it down a slope as steep as 1:1.5; off a steeper drop it falls
	if (constexpr double follows{1.0 / 1.5}; m_grounded && m_position.y - Level <= std::max(0.02, follows * Travel)) {
		m_position.y = Level;
		return;
	}
	m_pace.fall -= gravity * Dt;
	auto const height{m_position.y + m_pace.fall * Dt};
	m_grounded = (height <= Level);
	if (m_grounded) {
		m_position.y = Level;
		m_pace.fall = 0.0;
	}
	else {
		m_position.y = height;
	}
}

void body::slide(double const Dt, double const Cross) {
	if (false == m_grounded) {
		// in the air nothing holds it, nor pushes it
		return;
	}
	auto const angle{std::atan(Cross)};
	// down the slope, to the left positive; held by the friction of its weight on the slope
	m_pace.lateral -= gravity * std::sin(angle) * Dt;
	auto const held{sidewaysFriction() * gravity * std::cos(angle) * Dt};
	if (std::abs(m_pace.lateral) <= held) {
		m_pace.lateral = 0.0;
	}
	else {
		m_pace.lateral -= sign_of(m_pace.lateral) * held;
	}
}

double body::lateral_load(double const Cross, double const Speed) const {
	auto const angle{std::atan(Cross)};
	auto load{0.0};
	if (m_grounded) {
		if (m_pace.lateral != 0.0) {
			// sliding across, the friction under its wheels or its side trips it the way it slides
			load = sign_of(m_pace.lateral) * sidewaysFriction() * gravity * std::cos(angle);
		}
		else {
			// standing on the slope, the weight pulls it down the slope, the friction holds its feet
			load = -gravity * std::sin(angle);
		}
		// going askew, the friction across it trips it too
		load += m_trip;
	}
	if (m_guide.on) {
		auto const share{Speed / m_guide.speed};
		load += m_guide.outward * m_guide.acceleration * share * share;
	}
	return load;
}

void body::tip(double const Dt, double const Cross, double const Speed) {
	// a wreck of a road collision tips over the same way: on the road its tyres slide under what lifts the wheels of a car,
	// past it the soil trips it (soilTripFriction)
	if (lying()) {
		return;
	}
	auto const normal{gravity * std::cos(std::atan(Cross))};
	auto const load{lateral_load(Cross, Speed)};
	if (m_tip.side == 0) {
		// upright: it starts to tip once the load lifts the wheels of the other side
		if (std::abs(load) * std::cos(m_lean.angle) - normal * std::sin(m_lean.angle) <= 0.0) {
			return;
		}
		m_tip.side = load > 0.0 ? 1 : -1;
	}
	auto const angle{m_tip.angle - m_lean.angle};
	auto const acceleration{m_lean.reach / m_lean.gyration * (m_tip.side * load * std::cos(angle) + normal * std::sin(angle))};
	m_tip.rate += acceleration * Dt;
	m_tip.angle += m_tip.rate * Dt;
	if (m_tip.angle <= 0.0) {
		// back on its wheels
		m_tip.angle = 0.0;
		m_tip.rate = 0.0;
		m_tip.side = 0;
	}
	else if (m_tip.angle >= half_turn) {
		// on its side, where it stays
		m_tip.angle = half_turn;
		m_tip.rate = 0.0;
	}
}

glm::dvec3 body::left_of_heading() const {
	return left_of(m_way.axis);
}

double body::friction_along() const {
	if (m_reason == cause::road) {
		// on its tyres, rising to the friction of a body on its side as it tips over
		return std::lerp(tyreFriction, derailment::overturned_friction, std::clamp(m_tip.angle / half_turn, 0.0, 1.0));
	}
	return sliding_friction(m_tip.angle, m_guide.on);
}

double body::friction_across() const {
	if (m_reason == cause::road) {
		// across its tyres on the road, across its rims furrowing soft ground, and on its side the friction of the body
		return std::lerp(firm ? tyreFriction : soilTripFriction, derailment::overturned_friction, std::clamp(m_tip.angle / half_turn, 0.0, 1.0));
	}
	return m_guide.on ? guided_friction : std::max(lateral_friction, friction_along());
}

double body::sidewaysFriction() const {
	return m_reason == cause::road ? friction_across() : lateral_friction;
}

double body::friction_share(bool const Front) const {
	return Front ? m_scatter.friction_front : m_scatter.friction_rear;
}

int body::biting() const {
	if (m_scatter.dig_in < 0.0 || m_guide.on || false == m_grounded || m_time < m_scatter.dig_in || m_time >= m_scatter.dig_in + m_scatter.dig_in_time) {
		return 0;
	}
	// the end it goes towards
	auto const going{m_pace.forward < 0.0 ? -m_way.front : m_way.front};
	return glm::dot(going, m_way.axis) >= 0.0 ? 1 : -1;
}

double body::friction() const {
	auto const along{glm::dot(m_way.front, m_way.axis)};
	auto const across{1.0 - along * along};
	auto result{0.5 * (friction_share(true) + friction_share(false)) * (friction_along() * along * along + friction_across() * across)};
	if (biting() != 0) {
		// under half of its weight
		result += 0.5 * (m_scatter.dig_in_friction - 1.0) * friction_along();
	}
	return result;
}

glm::dvec3 body::velocity() const {
	return m_way.front * m_pace.forward + left_of_heading() * m_pace.lateral;
}

void body::kick(glm::dvec3 const &Velocity, double const YawRate) {
	if (false == m_active) {
		return;
	}
	auto const moving{m_way.front * m_pace.forward + glm::dvec3{Velocity.x, 0.0, Velocity.z}};
	if (auto const speed{glm::length(moving)}; speed > 1e-6) {
		m_way.front = moving / speed;
		m_pace.forward = speed;
		if (glm::dot(m_way.front, m_way.axis) < 0.0) {
			// it goes rear first
			m_way.front = -m_way.front;
			m_pace.forward = -m_pace.forward;
			++m_way.reversals;
		}
	}
	else {
		m_pace.forward = 0.0;
	}
	m_way.yawrate = std::clamp(m_way.yawrate + YawRate, -most_yaw_rate, most_yaw_rate);
}

void body::nudge(glm::dvec3 const &Offset) {
	if (false == m_active) {
		return;
	}
	m_position += glm::dvec3{Offset.x, 0.0, Offset.z};
	place();
}

void body::crushed(double const Front, double const Rear) {
	m_pose.crushed_front = std::max(Front, 0.0);
	m_pose.crushed_rear = std::max(Rear, 0.0);
}

double body::yaw() const {
	return angle_between(m_start.line, m_way.axis);
}

body::drag body::friction_under(double const Speed, double const Yawrate) const {
	drag result;
	if (false == m_grounded) {
		// nothing holds it in the air
		return result;
	}
	auto const left{left_of_heading()};
	auto const along{friction_along()};
	auto const across{friction_across()};
	// upright it stands on its bogies (the ends of its base), on its side it lies along all of its length
	auto const share{std::clamp(m_tip.angle / half_turn, 0.0, 1.0)};
	auto const base{std::max(m_shape.base, 1.0)};
	auto const span{std::max(m_shape.length, base)};
	auto const velocity{m_way.front * Speed};
	auto const point = [&](double const Along, double const Across, double const Weight) {
		// the friction under a point of the body: against the way it slides there, along the body and across it as each
		// holds; slower than the creep, as much as it slides
		auto const motion{velocity + left * (Yawrate * Along) - m_way.axis * (Yawrate * Across)};
		auto const speed{std::max(glm::length(motion), creep_speed)};
		auto const force{-(gravity * Weight) * (along * glm::dot(motion, m_way.axis) * m_way.axis + across * glm::dot(motion, left) * left) / speed};
		result.force += force;
		// about the vertical, to the left positive
		result.moment += Along * glm::dot(force, left) - Across * glm::dot(force, m_way.axis);
	};
	if (share < 1.0) {
		for (auto const end : {1.0, -1.0}) {
			point(end * 0.5 * base, 0.0, (1.0 - share) * 0.5 * friction_share(end > 0.0));
		}
	}
	if (share > 0.0) {
		for (int index = 0; index < friction_points; ++index) {
			auto const along_body{span * ((index + 0.5) / friction_points - 0.5)};
			point(along_body, 0.0, share * friction_share(along_body > 0.0) / friction_points);
		}
	}
	if (auto const end{biting()}; end != 0) {
		// the leading end bites into the ballast at one of its wheels, under half of its weight; on its side, at a corner
		// of its body
		point(end * 0.5 * std::lerp(base, 0.5 * span, share), m_scatter.dig_in_side * std::lerp(m_lean.pivot, 0.5 * m_shape.height, share), 0.5 * (m_scatter.dig_in_friction - 1.0));
	}
	// the way it slides across, the friction trips it
	result.trip = -glm::dot(result.force, left);
	return result;
}

void body::turn(double const Dt, double const Speed) {
	// the forces of the couplings, per the mass
	auto const left{left_of_heading()};
	auto moment{0.0};
	glm::dvec3 push{0.0};
	if (m_shape.mass > 0.0) {
		for (auto const &end : m_ends) {
			auto const arm{m_way.axis * end.along + left * end.across};
			moment += (arm.z * end.force.x - arm.x * end.force.z) / m_shape.mass;
			push += end.force / m_shape.mass;
		}
	}
	if (m_guide.on) {
		// on its outer wheels on the rail it goes along the rail
		m_way.yawrate = 0.0;
		m_trip = 0.0;
		return;
	}
	// the body: the couplings turn it, and the friction under it where it differs between the ends of a body going
	// askew; the friction holds it against turning, never turning it back the other way
	auto const driving{friction_under(Speed, 0.0).moment};
	auto rate{m_way.yawrate + (moment + driving) / m_way.yawgyration * Dt};
	auto const change{(friction_under(Speed, rate).moment - driving) / m_way.yawgyration * Dt};
	rate = ((rate + change) * rate <= 0.0 ? 0.0 : rate + change);
	if (std::abs(Speed) < creep_speed && m_pace.lateral == 0.0 && std::abs(rate) < 0.01 && m_grounded) {
		// at a standstill it doesn't turn as long as the friction under it holds against the couplings
		// on its bogies at half the base from the middle, lying along the length a quarter of it on average
		auto const share{std::clamp(m_tip.angle / half_turn, 0.0, 1.0)};
		auto const arm{std::lerp(0.5 * std::max(m_shape.base, 1.0), 0.25 * std::max(m_shape.length, m_shape.base), share)};
		if (std::abs(moment) <= gravity * friction_across() * arm) {
			rate = 0.0;
		}
	}
	m_way.yawrate = std::clamp(rate, -most_yaw_rate, most_yaw_rate);
	m_way.axis = level(turned(m_way.axis, world_up, m_way.yawrate * Dt), m_way.axis);

	// the way it travels: the friction of the body going askew turns it towards the body (no further), the couplings
	// pushing across it turn it their way; the faster it goes, the less
	auto const drag{friction_under(Speed, m_way.yawrate)};
	m_trip = drag.trip;
	if (m_grounded && std::abs(Speed) >= turning_speed) {
		auto const across{left_of(m_way.front)};
		auto const off{angle_between(m_way.front, glm::dot(m_way.front, m_way.axis) >= 0.0 ? m_way.axis : -m_way.axis)};
		auto byfriction{glm::dot(drag.force, across) * Dt / Speed};
		byfriction = (byfriction * off <= 0.0 ? 0.0 : sign_of(off) * std::min(std::abs(byfriction), std::abs(off)));
		auto const bypush{glm::dot(push, across) * Dt / Speed};
		auto const turning{std::clamp(byfriction + bypush, -most_yaw_rate * Dt, most_yaw_rate * Dt)};
		m_way.front = level(turned(m_way.front, world_up, turning), m_way.front);
	}
	if (glm::dot(m_way.front, m_way.axis) < 0.0) {
		// the body turned past a right angle off the way it goes: it goes rear first, the heading the other way
		m_way.front = -m_way.front;
		m_pace.forward = -m_pace.forward;
		++m_way.reversals;
	}
}

double body::roll() const {
	// the ground rising to the left leans it to the right
	return tipping() - std::atan(m_slope.cross);
}

double body::along() const {
	return glm::dot(m_position - m_start.origin, m_start.line);
}

double body::across() const {
	return glm::dot(m_position - m_start.origin, left_of(m_start.line));
}

bool body::at_rest() const {
	return m_active && m_grounded && std::abs(m_pace.forward) < 0.01 && m_pace.lateral == 0.0 && m_tip.rate == 0.0 && m_way.yawrate == 0.0 && false == m_guide.on;
}

void body::place() {
	// the plane of the ground under the supports
	auto const front{glm::normalize(m_way.axis + world_up * m_slope.pitch)};
	auto const flatleft{glm::normalize(left_of_heading() + world_up * m_slope.cross)};
	auto const up{glm::normalize(glm::cross(front, flatleft))};
	auto const left{glm::cross(up, front)};
	// tipped about the wheels of its side: turned about the front, the up going over to that side
	auto const angle{-m_tip.side * m_tip.angle};
	auto const pivot{m_position + left * (m_tip.side * m_lean.pivot)};
	auto origin{pivot + turned(m_position - pivot, front, angle)};
	auto const tippedleft{turned(left, front, angle)};
	auto const tippedup{turned(up, front, angle)};
	// the body doesn't go into the ground: the lowest of the edges of its box on it, from the rails to its roof
	auto lowest{std::numeric_limits<double>::max()};
	for (auto const across : {-0.5 * m_shape.width, 0.5 * m_shape.width}) {
		for (auto const height : {0.0, m_shape.height}) {
			lowest = std::min(lowest, glm::dot(origin + tippedleft * across + tippedup * height - m_position, up));
		}
	}
	if (lowest < 0.0) {
		origin -= up * lowest;
	}
	m_pose.position = origin;
	m_pose.front = front;
	m_pose.left = tippedleft;
	m_pose.up = tippedup;
}

template <typename Body_, typename Visit_> void body::members(Body_ &Body, Visit_ &&Visit) {
	Visit(Body.m_active);
	Visit(Body.m_reason);
	auto &shape{Body.m_shape};
	for (auto *value : {&shape.length, &shape.width, &shape.height, &shape.centre_of_gravity, &shape.contact_spacing, &shape.base, &shape.flexibility,
	                    &shape.roll_centre, &shape.mass}) {
		Visit(*value);
	}
	for (auto *value : {&Body.m_lean.pivot, &Body.m_lean.lever, &Body.m_lean.reach, &Body.m_lean.angle, &Body.m_lean.gyration}) {
		Visit(*value);
	}
	Visit(Body.m_position);
	Visit(Body.m_way.front);
	Visit(Body.m_way.axis);
	Visit(Body.m_way.yawrate);
	Visit(Body.m_way.yawgyration);
	auto &scatter{Body.m_scatter};
	for (auto *value : {&scatter.departure, &scatter.yaw, &scatter.yaw_rate, &scatter.friction_front, &scatter.friction_rear, &scatter.dig_in,
	                    &scatter.dig_in_time, &scatter.dig_in_friction}) {
		Visit(*value);
	}
	Visit(scatter.dig_in_side);
	Visit(Body.m_time);
	Visit(Body.m_way.reversals);
	Visit(Body.m_trip);
	for (auto &end : Body.m_ends) {
		Visit(end.force);
		Visit(end.along);
		Visit(end.across);
	}
	Visit(Body.m_start.origin);
	Visit(Body.m_start.line);
	Visit(Body.m_pace.fall);
	Visit(Body.m_grounded);
	for (auto *value : {&Body.m_pace.lateral, &Body.m_slope.grade, &Body.m_slope.pitch, &Body.m_slope.cross}) {
		Visit(*value);
	}
	Visit(Body.m_tip.side);
	Visit(Body.m_tip.angle);
	Visit(Body.m_tip.rate);
	Visit(Body.m_guide.on);
	Visit(Body.m_guide.acceleration);
	Visit(Body.m_guide.speed);
	Visit(Body.m_guide.outward);
	Visit(Body.m_guide.time);
	Visit(Body.m_pace.forward);
	Visit(Body.m_pace.travelled);
	Visit(Body.m_pose.position);
	Visit(Body.m_pose.front);
	Visit(Body.m_pose.left);
	Visit(Body.m_pose.up);
	// last: the list of an older build ends before it (state())
	Visit(Body.firm);
}

std::vector<double> body::state() const {
	std::vector<double> numbers;
	members(*this, [&numbers]<typename Value_>(Value_ const &Value) {
		using value_type = std::remove_cvref_t<decltype(Value)>;
		if constexpr (std::is_same_v<value_type, glm::dvec3>) {
			numbers.insert(numbers.end(), {Value.x, Value.y, Value.z});
		}
		else if constexpr (std::is_enum_v<value_type>) {
			numbers.emplace_back(static_cast<double>(static_cast<int>(Value)));
		}
		else {
			numbers.emplace_back(static_cast<double>(Value));
		}
	});
	return numbers;
}

namespace {

// a whole number within the range, or none
std::optional<int> whole(double const Number, int const Min, int const Max) {
	if (false == (Number >= Min && Number <= Max) || std::trunc(Number) != Number) {
		return std::nullopt;
	}
	return static_cast<int>(Number);
}

// a member of the body read from the list of the numbers (body::state()) at the index; false where the number can't be one
template <typename Value_> bool read_member(Value_ &Value, std::span<double const> const State, std::size_t const Index) {
	auto const number{State[Index]};
	if constexpr (std::is_same_v<Value_, glm::dvec3>) {
		Value = glm::dvec3{State[Index], State[Index + 1], State[Index + 2]};
	}
	else if constexpr (std::is_same_v<Value_, bool>) {
		Value = (number != 0.0);
	}
	else if constexpr (std::is_enum_v<Value_>) {
		auto const choice{whole(number, 0, static_cast<int>(cause::road))};
		if (false == choice.has_value()) {
			return false;
		}
		Value = static_cast<Value_>(*choice);
	}
	else if constexpr (std::is_integral_v<Value_>) {
		// the sides are -1, 0 or 1, the turns about of the heading a count
		auto const choice{whole(number, -1000000, 1000000)};
		if (false == choice.has_value()) {
			return false;
		}
		Value = *choice;
	}
	else {
		Value = number;
	}
	return true;
}

} // namespace

bool body::state(std::span<double const> const State) {
	auto restored{*this};
	std::size_t index{0};
	auto valid{true};
	members(restored, [&index, &State, &restored, &valid]<typename Value_>(Value_ &Value) {
		using value_type = std::remove_cvref_t<decltype(Value)>;
		constexpr std::size_t count{std::is_same_v<value_type, glm::dvec3> ? 3 : 1};
		if (index == State.size() && static_cast<void const *>(&Value) == &restored.firm) {
			// a list of a build before the road wrecks: the ground firm, as it was to every vehicle off the rails
			restored.firm = true;
			return;
		}
		if (false == valid || index + count > State.size()) {
			valid = false;
			return;
		}
		if (false == read_member(Value, State, index)) {
			valid = false;
		}
		index += count;
	});
	if (false == valid || index != State.size()) {
		return false;
	}
	*this = restored;
	return true;
}

} // namespace derail_motion
