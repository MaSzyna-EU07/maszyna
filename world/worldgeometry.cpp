/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "world/worldgeometry.h"

#include <cassert>
#include <cstddef>
#include <cmath>
#include <istream>
#include <ostream>

#include "scene/sn_utils.h"

namespace world_geometry {

namespace {

// WGS84: the semi-major axis and the flattening, as the standard defines them
constexpr double wgs84_a{6'378'137.0};
constexpr double wgs84_flattening{1.0 / 298.257223563};
constexpr double wgs84_b{wgs84_a * (1.0 - wgs84_flattening)};

constexpr double micrometres_in_metre{static_cast<double>(micrometres_per_metre)};

// enough for the latitude to settle to the last bit anywhere on the Earth; it settles in 3 to 4 steps
constexpr int geodetic_iterations{12};

body &current_body_storage() {
	static body storage{body::plane()};
	return storage;
}

} // namespace

std::int64_t micrometres(double const Metres) {
	return std::llround(Metres * micrometres_in_metre);
}

std::optional<std::int64_t> checked_micrometres(double const Metres) {
	// within ±9.2·10¹² m, so that the product and its rounding stay inside an int64
	if (constexpr double limit{9.2e12}; !std::isfinite(Metres) || std::abs(Metres) > limit)
		return std::nullopt;
	return micrometres(Metres);
}

double metres(std::int64_t const Micrometres) {
	// an int64 below 2^53 converts exactly, and the division rounds correctly: the nearest double to the decimal value
	return static_cast<double>(Micrometres) / micrometres_in_metre;
}

position from_metres(glm::dvec3 const &Metres) {
	return {micrometres(Metres.x), micrometres(Metres.y), micrometres(Metres.z)};
}

glm::dvec3 to_metres(position const &Position) {
	return {metres(Position.x), metres(Position.y), metres(Position.z)};
}

body body::earth() {
	return {body_kind::earth, wgs84_a, wgs84_b};
}

body body::plane() {
	return {body_kind::plane, 0.0, 0.0};
}

body body::fictional_planet() {
	return {body_kind::fictional_planet, wgs84_a, wgs84_b};
}

body body::fictional_planet(double const Radius) {
	assert(Radius > 0.0 && std::isfinite(Radius));
	return {body_kind::fictional_planet, Radius, Radius};
}

glm::dvec3 body::up(glm::dvec3 const &Point) const {
	if (!curved())
		return {0.0, 1.0, 0.0};
	auto const a2{a * a};
	auto const b2{b * b};
	glm::dvec3 const normal{Point.x / a2, Point.y / a2, Point.z / b2};
	auto const length{std::sqrt(normal.x * normal.x + normal.y * normal.y + normal.z * normal.z)};
	// at the middle of the body, or for a point that isn't a number, there is no vertical: the axis of the poles, not a NaN which would
	// spread into the camera and all that's drawn
	if (!(length > 0.0) || !std::isfinite(length))
		return {0.0, 0.0, 1.0};
	return normal / length;
}

glm::dvec3 body::surface_along(glm::dvec3 const &Direction) const {
	auto const scale{1.0 / std::sqrt((Direction.x * Direction.x + Direction.y * Direction.y) / (a * a) + Direction.z * Direction.z / (b * b))};
	return Direction * scale;
}

double body::eccentricity_squared() const {
	return 1.0 - (b * b) / (a * a);
}

void write(std::ostream &Output, body const &Body) {
	sn_utils::s_uint8(Output, static_cast<std::uint8_t>(Body.kind));
	sn_utils::ls_float64(Output, Body.a);
	sn_utils::ls_float64(Output, Body.b);
}

bool read(std::istream &Input, body &Body) {
	auto const kind{sn_utils::d_uint8(Input)};
	auto const a{sn_utils::ld_float64(Input)};
	auto const b{sn_utils::ld_float64(Input)};
	if (!Input)
		return false;
	if (kind == static_cast<std::uint8_t>(body_kind::plane)) {
		if (a != 0.0 || b != 0.0)
			return false;
	}
	else if (kind > static_cast<std::uint8_t>(body_kind::plane) || !(b > 0.0) || b > a || !std::isfinite(a)) {
		return false;
	}
	else if (kind == static_cast<std::uint8_t>(body_kind::earth) && (a != wgs84_a || b != wgs84_b)) {
		// the kind says WGS84, so other axes are a broken record
		return false;
	}
	Body = {static_cast<body_kind>(kind), a, b};
	return true;
}

body const &current_body() {
	return current_body_storage();
}

void set_current_body(body const &Body) {
	current_body_storage() = Body;
	view_gate::s_open.store(Body.curved());
}

double track_gradient(body const &Body, glm::dvec3 const &Front, glm::dvec3 const &Position) {
	if (!Body.curved())
		return -Front.y;
	return -glm::dot(Front, Body.up(Position));
}

double tightest_plan_radius(body const &Body, std::span<glm::dvec3 const> const Points) {
	if (Points.size() < 3)
		return 0.0;
	auto const curved{Body.curved()};
	auto const &origin{Points[Points.size() / 2]};
	auto const frame{local_frame(Body, origin)};
	auto const plan = [curved, &frame, &origin](glm::dvec3 const &Point) {
		if (!curved)
			return glm::dvec2{Point.x, Point.z};
		auto const local{frame * (Point - origin)};
		return glm::dvec2{local.x, local.z};
	};
	auto tightest{0.0};
	for (std::size_t index = 1; index + 1 < Points.size(); ++index) {
		auto const a{plan(Points[index - 1])};
		auto const b{plan(Points[index])};
		auto const c{plan(Points[index + 1])};
		auto const ab{b - a};
		auto const ac{c - a};
		auto const area2{std::abs(ab.x * ac.y - ab.y * ac.x)};
		if (area2 < 1e-9)
			continue;
		auto const radius{glm::length(ab) * glm::length(c - b) * glm::length(ac) / (2.0 * area2)};
		if (radius < 15000.0 && (tightest == 0.0 || radius < tightest))
			tightest = radius;
	}
	return tightest;
}

glm::dvec3 quarter_turn(body const &Body, glm::dvec3 const &Point, glm::dvec3 const &Vector, int const Way) {
	if (!Body.curved())
		return Way > 0 ? glm::dvec3{-Vector.z, Vector.y, Vector.x} : glm::dvec3{Vector.z, Vector.y, -Vector.x};
	// the share along the vertical stays, the level share turns: up x v is v turned as (z, y, -x) is on the plane
	auto const up{Body.up(Point)};
	auto const along{up * glm::dot(up, Vector)};
	return Way > 0 ? along + glm::cross(Vector, up) : along + glm::cross(up, Vector);
}

namespace {

// the view of the thread, nullptr without one
view const *&thread_view() {
	thread_local constinit view const *made{nullptr};
	return made;
}

} // namespace

view const *current_view() {
	return thread_view();
}

view_scope::view_scope(glm::dvec3 const &Origin) {
	auto const &body{current_body()};
	if (!body.curved() || thread_view() != nullptr)
		return;
	m_view = {Origin, local_frame(body, Origin)};
	thread_view() = &m_view;
	m_active = true;
}

view_scope::~view_scope() {
	if (m_active)
		thread_view() = nullptr;
}

glm::dvec3 viewed_point(glm::dvec3 const &Point) {
	auto const *seen{thread_view()};
	if (seen == nullptr)
		return Point;
	return seen->origin + seen->frame * (Point - seen->origin);
}

glm::dvec3 viewed_vector(glm::dvec3 const &Vector) {
	auto const *seen{thread_view()};
	if (seen == nullptr)
		return Vector;
	return seen->frame * Vector;
}

glm::dvec3 world_point(glm::dvec3 const &Point) {
	auto const *seen{thread_view()};
	if (seen == nullptr)
		return Point;
	return seen->origin + glm::transpose(seen->frame) * (Point - seen->origin);
}

glm::dvec3 world_vector(glm::dvec3 const &Vector) {
	auto const *seen{thread_view()};
	if (seen == nullptr)
		return Vector;
	return glm::transpose(seen->frame) * Vector;
}

namespace {

struct plan_state {
	glm::dvec3 anchor{0.0};
	glm::dmat3 frame{1.0};
	bool active{false};
};

plan_state &plan_storage() {
	static plan_state storage;
	return storage;
}

} // namespace

void set_plan_anchor(glm::dvec3 const &Anchor) {
	set_plan_anchor(Anchor, local_frame(current_body(), Anchor));
}

void set_plan_anchor(glm::dvec3 const &Anchor, glm::dmat3 const &Frame) {
	auto &plan{plan_storage()};
	plan.anchor = Anchor;
	plan.frame = Frame;
	plan.active = current_body().curved();
}

void clear_plan_anchor() {
	plan_storage().active = false;
}

glm::dvec3 plan_point(glm::dvec3 const &Point) {
	auto const &plan{plan_storage()};
	if (!plan.active)
		return Point;
	return plan.frame * (world_point(Point) - plan.anchor);
}

glm::dvec3 plan_vector(glm::dvec3 const &Vector) {
	auto const &plan{plan_storage()};
	if (!plan.active)
		return Vector;
	return plan.frame * world_vector(Vector);
}

glm::dvec3 plan_world_point(glm::dvec3 const &Plan) {
	auto const &plan{plan_storage()};
	if (!plan.active)
		return Plan;
	// the frame is orthonormal: its transpose turns back
	return plan.anchor + glm::transpose(plan.frame) * Plan;
}

glm::dvec3 plan_world_vector(glm::dvec3 const &Plan) {
	auto const &plan{plan_storage()};
	if (!plan.active)
		return Plan;
	return glm::transpose(plan.frame) * Plan;
}

double plan_dot(glm::dvec3 const &A, glm::dvec3 const &B) {
	auto const a{plan_vector(A)};
	auto const b{plan_vector(B)};
	return a.x * b.x + a.z * b.z;
}

glm::dvec3 plan_on_body(glm::dvec3 const &Plan) {
	if (!plan_storage().active)
		return Plan;
	auto const &body{current_body()};
	auto const ground{body.surface_along(plan_world_point(glm::dvec3{Plan.x, 0.0, Plan.z}))};
	return ground + Plan.y * body.up(ground);
}

double height_above_body(glm::dvec3 const &Point) {
	auto const &body{current_body()};
	if (!body.curved())
		return Point.y;
	auto const ground{body.surface_along(Point)};
	return glm::dot(Point - ground, body.up(ground));
}

glm::dmat3 PlanAxes(glm::dvec3 const &Point) {
	auto const &body{current_body()};
	if (!body.curved())
		return glm::dmat3{1.0};
	auto const up{body.up(Point)};
	auto const ahead{plan_world_vector(glm::dvec3{0.0, 0.0, 1.0})};
	auto const north{glm::normalize(ahead - up * glm::dot(ahead, up))};
	return glm::dmat3{glm::cross(up, north), up, north};
}

bool curved_here() {
	return thread_view() == nullptr && current_body().curved();
}

void raise(glm::dvec3 &Point, double const Height) {
	if (!curved_here()) {
		Point.y += Height;
		return;
	}
	Point += Height * current_body().up(Point);
}

glm::dvec3 lift(glm::dvec3 const &Point, double const Height) {
	if (!curved_here())
		return {0.0, Height, 0.0};
	return Height * current_body().up(Point);
}

glm::dvec3 level_vector(glm::dvec3 const &Point, glm::dvec3 const &Vector) {
	if (!curved_here())
		return {Vector.x, 0.0, Vector.z};
	auto const up{current_body().up(Point)};
	return Vector - glm::dot(Vector, up) * up;
}

glm::dmat3 local_frame(body const &Body, glm::dvec3 const &Point) {
	if (!Body.curved())
		return glm::dmat3{1.0};
	auto const up{Body.up(Point)};
	// the east is the pole's axis crossed with the vertical; it vanishes only at a pole
	glm::dvec3 east{-up.y, up.x, 0.0};
	if (auto const length{std::sqrt(east.x * east.x + east.y * east.y)}; length < 1e-12)
		east = {0.0, 1.0, 0.0};
	else
		east /= length;
	auto const north{glm::cross(up, east)};
	// glm keeps the columns, so the rows of the frame go in through the transpose
	return glm::transpose(glm::dmat3{-east, up, north});
}

glm::dvec3 to_local(glm::dvec3 const &Point, glm::dvec3 const &Vector) {
	auto const &body{current_body()};
	if (!body.curved())
		return Vector;
	return local_frame(body, Point) * Vector;
}

glm::dvec3 from_local(glm::dvec3 const &Point, glm::dvec3 const &Local) {
	auto const &body{current_body()};
	if (!body.curved())
		return Local;
	return glm::transpose(local_frame(body, Point)) * Local;
}

glm::dvec3 to_cartesian(body const &Body, geodetic const &Point) {
	if (!Body.curved())
		return {};
	auto const e2{Body.eccentricity_squared()};
	auto const sine{std::sin(Point.latitude)};
	auto const cosine{std::cos(Point.latitude)};
	auto const n{Body.a / std::sqrt(1.0 - e2 * sine * sine)};
	return {
		(n + Point.height) * cosine * std::cos(Point.longitude),
		(n + Point.height) * cosine * std::sin(Point.longitude),
		(n * (1.0 - e2) + Point.height) * sine};
}

geodetic to_geodetic(body const &Body, glm::dvec3 const &Point) {
	if (!Body.curved())
		return {};
	auto const e2{Body.eccentricity_squared()};
	auto const p{std::hypot(Point.x, Point.y)};
	geodetic result;
	result.longitude = std::atan2(Point.y, Point.x);
	auto latitude{std::atan2(Point.z, p * (1.0 - e2))};
	for (int step = 0; step < geodetic_iterations; ++step) {
		auto const sine{std::sin(latitude)};
		auto const n{Body.a / std::sqrt(1.0 - e2 * sine * sine)};
		latitude = std::atan2(Point.z + e2 * n * sine, p);
	}
	auto const sine{std::sin(latitude)};
	auto const n{Body.a / std::sqrt(1.0 - e2 * sine * sine)};
	result.latitude = latitude;
	// valid at the poles too, unlike p / cos(latitude) - n
	result.height = p * std::cos(latitude) + Point.z * sine - Body.a * Body.a / n;
	return result;
}

} // namespace world_geometry
