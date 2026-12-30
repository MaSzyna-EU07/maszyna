/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "world/RoadCrossing.h"

#include "model/vertex.h"
#include "utilities/stepped.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <map>
#include <span>
#include <string>

namespace road_crossing
{

namespace
{

glm::dvec2 plan(glm::dvec3 const &Point)
{
	return {Point.x, Point.z};
}

std::array<glm::dvec3, 4> bezier(segment_data const &Path)
{
	auto const &p0{Path.points[segment_data::point::start]};
	auto const &p3{Path.points[segment_data::point::end]};
	if (Path.points[segment_data::point::control1] == glm::dvec3{0.0} && Path.points[segment_data::point::control2] == glm::dvec3{0.0})
		return {p0, p0 + (p3 - p0) / 3.0, p3 - (p3 - p0) / 3.0, p3};
	return {p0, p0 + Path.points[segment_data::point::control1], p3 + Path.points[segment_data::point::control2], p3};
}

glm::dvec3 bezier_point(std::array<glm::dvec3, 4> const &P, double const T)
{
	auto const u{1.0 - T};
	return u * u * u * P[0] + 3.0 * u * u * T * P[1] + 3.0 * u * T * T * P[2] + T * T * T * P[3];
}

glm::dvec3 bezier_derivative(std::array<glm::dvec3, 4> const &P, double const T)
{
	auto const u{1.0 - T};
	return 3.0 * u * u * (P[1] - P[0]) + 6.0 * u * T * (P[2] - P[1]) + 3.0 * T * T * (P[3] - P[2]);
}

glm::dvec2 direction_at(std::array<glm::dvec3, 4> const &P, double const T)
{
	auto direction{plan(bezier_derivative(P, std::clamp(T, 1e-4, 1.0 - 1e-4)))};
	if (glm::length(direction) < 1e-9)
		direction = plan(P[3] - P[0]);
	return glm::length(direction) > 1e-9 ? glm::normalize(direction) : glm::dvec2{0.0, 1.0};
}

double plan_cross(glm::dvec2 const &A, glm::dvec2 const &B)
{
	return A.x * B.y - A.y * B.x;
}

double plan_area(std::vector<glm::dvec2> const &Outline)
{
	double result{0.0};
	for (std::size_t i = 0; i < Outline.size(); ++i)
		result += plan_cross(Outline[i], Outline[(i + 1) % Outline.size()]);
	return 0.5 * result;
}

// the part of the plan around the points added to it
struct box
{
	glm::dvec2 low{std::numeric_limits<double>::max()};
	glm::dvec2 high{-std::numeric_limits<double>::max()};

	void add(glm::dvec2 const &Point)
	{
		low = glm::min(low, Point);
		high = glm::max(high, Point);
	}
	bool apart(box const &Other) const
	{
		return low.x > Other.high.x || high.x < Other.low.x || low.y > Other.high.y || high.y < Other.low.y;
	}
};

// a flat part of a surface, convex
using polygon = std::vector<world_vertex>;

world_vertex mixed(world_vertex const &A, world_vertex const &B, double const Share)
{
	world_vertex result;
	result.position = glm::mix(A.position, B.position, Share);
	result.normal = glm::mix(A.normal, B.normal, static_cast<float>(Share));
	result.texture = glm::mix(A.texture, B.texture, static_cast<float>(Share));
	return result;
}

// the two parts of a polygon cut along a line of the plan
struct halves
{
	polygon left;
	polygon right;
};

// the polygon cut along the line from A to B, a corner on it going to the left
halves split_by_line(std::span<world_vertex const> const Polygon, glm::dvec2 const &A, glm::dvec2 const &B)
{
	// above 0 on the left of the line, which is inside a counterclockwise outline
	auto const side = [&](world_vertex const &P) { return (B.x - A.x) * (P.position.z - A.y) - (B.y - A.y) * (P.position.x - A.x); };
	halves result;
	for (std::size_t k = 0; k < Polygon.size(); ++k)
	{
		auto const &current{Polygon[k]};
		auto const &next{Polygon[(k + 1) % Polygon.size()]};
		auto const here{side(current)};
		auto const there{side(next)};
		(here >= 0.0 ? result.left : result.right).push_back(current);
		if ((here >= 0.0) != (there >= 0.0))
		{
			auto const crossing{mixed(current, next, here / (here - there))};
			result.left.push_back(crossing);
			result.right.push_back(crossing);
		}
	}
	return result;
}

// the triangle of the list beginning at First
std::span<world_vertex const> triangle_at(std::vector<world_vertex> const &Vertices, std::size_t const First)
{
	return std::span{Vertices}.subspan(First, 3);
}

// a polygon as triangles
void add_fan(std::vector<world_vertex> &Into, polygon const &Polygon)
{
	for (std::size_t k = 1; k + 1 < Polygon.size(); ++k)
		Into.insert(Into.end(), {Polygon[0], Polygon[k], Polygon[k + 1]});
}

// lying flat enough to be a part of a surface
bool lies_flat(world_vertex const &A, world_vertex const &B, world_vertex const &C)
{
	auto const normal{glm::cross(B.position - A.position, C.position - A.position)};
	return std::abs(normal.y) >= 0.5 * glm::length(normal);
}

// where the value goes through 0 between Low and High, halved Steps times or until it's within Within. Below: at Low it's 0 or less
template <typename Function_>
double passing(Function_ const &Value, double Low, double High, bool const Below, int const Steps, double const Within)
{
	for (int i = 0; i < Steps; ++i)
	{
		if (High - Low <= Within)
			break;
		if (auto const middle{0.5 * (Low + High)}; (Value(middle) <= 0.0) == Below)
			Low = middle;
		else
			High = middle;
	}
	return 0.5 * (Low + High);
}

bool has_track(std::vector<rail_track> const &Tracks, rail_track const &Track)
{
	return std::ranges::any_of(Tracks, [&](rail_track const &Other) { return Other.source == Track.source && Other.path == Track.path; });
}

// the outline of the surface of a road piece in the plan: its left edge forward, its right edge back, every quarter of a metre or so
std::vector<glm::dvec2> footprint(segment_data const &Axis, double const Halfwidth)
{
	auto const points{bezier(Axis)};
	double length{0.0};
	for (int i = 0; i < 16; ++i)
		length += glm::length(plan(bezier_point(points, (i + 1) / 16.0) - bezier_point(points, i / 16.0)));
	auto const count{std::clamp(static_cast<int>(std::ceil(length / 0.25)), 2, 400)};
	std::vector<glm::dvec2> left;
	std::vector<glm::dvec2> right;
	for (int i = 0; i <= count; ++i)
	{
		auto const t{static_cast<double>(i) / count};
		auto const centre{plan(bezier_point(points, t))};
		auto const along{direction_at(points, t)};
		// the left of the road, as surface_at() has it
		glm::dvec2 const side{along.y, -along.x};
		left.push_back(centre + side * Halfwidth);
		right.push_back(centre - side * Halfwidth);
	}
	std::vector<glm::dvec2> result{left};
	result.insert(result.end(), right.rbegin(), right.rend());
	return result;
}

// the part of the outline Subject on the inner side of the edge from A to B of a window. Turn: 1 for one counterclockwise, else -1
std::vector<glm::dvec2> clip_edge(std::vector<glm::dvec2> const &Subject, glm::dvec2 const &A, glm::dvec2 const &B, double const Turn)
{
	std::vector<glm::dvec2> result;
	auto const side = [&](glm::dvec2 const &P) { return Turn * plan_cross(B - A, P - A); };
	for (std::size_t j = 0; j < Subject.size(); ++j)
	{
		auto const &current{Subject[j]};
		auto const &previous{Subject[(j + Subject.size() - 1) % Subject.size()]};
		auto const here{side(current)};
		if (auto const there{side(previous)}; (here >= 0.0) != (there >= 0.0))
			result.push_back(previous + (current - previous) * (there / (there - here)));
		if (here >= 0.0)
			result.push_back(current);
	}
	return result;
}

// the part of the outline Subject within the convex outline Window (Sutherland-Hodgman)
std::vector<glm::dvec2> clip(std::vector<glm::dvec2> Subject, std::vector<glm::dvec2> const &Window)
{
	auto const turn{plan_area(Window) >= 0.0 ? 1.0 : -1.0};
	for (std::size_t i = 0; i < Window.size(); ++i)
	{
		if (Subject.empty())
			break;
		Subject = clip_edge(Subject, Window[i], Window[(i + 1) % Window.size()], turn);
	}
	return Subject;
}

// the height of the top of a panel at a point of the plan, from its triangles; false off it
bool top_at(panel const &Panel, glm::dvec2 const &Point, double &Height)
{
	auto found{false};
	for (auto const &t : Panel.faces)
	{
		auto const d{(t[1].z - t[2].z) * (t[0].x - t[2].x) + (t[2].x - t[1].x) * (t[0].z - t[2].z)};
		if (std::abs(d) < 1e-14)
			continue;
		auto const u{((t[1].z - t[2].z) * (Point.x - t[2].x) + (t[2].x - t[1].x) * (Point.y - t[2].z)) / d};
		auto const v{((t[2].z - t[0].z) * (Point.x - t[2].x) + (t[0].x - t[2].x) * (Point.y - t[2].z)) / d};
		if (u < -1e-9 || v < -1e-9 || 1.0 - u - v < -1e-9)
			continue;
		if (auto const y{u * t[0].y + v * t[1].y + (1.0 - u - v) * t[2].y}; false == found || y > Height)
			Height = y;
		found = true;
	}
	if (Panel.faces.empty() && Panel.outline.size() >= 3)
	{
		// no triangles: the top over the outline
		auto const turn{plan_area(Panel.outline) >= 0.0 ? 1.0 : -1.0};
		for (std::size_t i = 0; i < Panel.outline.size(); ++i)
			if (turn * plan_cross(Panel.outline[(i + 1) % Panel.outline.size()] - Panel.outline[i], Point - Panel.outline[i]) < 0.0)
				return false;
		Height = Panel.top;
		return true;
	}
	return found;
}

} // namespace

double flangeway_width(double const Radius)
{
	auto const radius{std::abs(Radius)};
	if (radius <= 0.0 || radius >= 350.0)
		return 0.067;
	if (radius >= 250.0)
		return 0.075;
	return 0.080;
}

double flangeway_gauge_depth(double const Gauge)
{
	return Gauge < 1.3 ? 0.010 : 0.014;
}

std::array<rail_gap, 2> rail_gaps(double const Gauge, double const Head, double const Flangeway)
{
	auto const half{0.5 * Gauge};
	rail_gap right;
	right.side = 1;
	right.flangeway_from = half - Flangeway;
	right.head_from = half;
	right.head_to = half + Head;
	rail_gap left;
	left.side = -1;
	left.flangeway_from = -half + Flangeway;
	left.head_from = -half;
	left.head_to = -half - Head;
	return {left, right};
}

double rail_track::cant() const
{
	return 1500.0 * std::sin(roll);
}

glm::dvec2 rail_track::axis_at(double const Along, glm::dvec2 &Right) const
{
	auto const base{right()};
	auto tangent{along + base * (curvature * Along)};
	tangent = glm::normalize(tangent);
	Right = {-tangent.y, tangent.x};
	return glm::dvec2{point.x, point.z} + along * Along + base * (0.5 * curvature * Along * Along);
}

rail_track track_at(TSegment const &Path, double const Distance)
{
	auto const length{Path.GetLength()};
	auto const s{std::clamp(Distance, 0.0, length)};
	rail_track result;
	result.distance = s;
	glm::dvec3 across;
	Path.plan_frame(s, result.point, across);
	auto const reach{std::min(0.5, 0.5 * length)};
	glm::dvec3 before;
	glm::dvec3 after;
	glm::dvec3 unused;
	Path.plan_frame(std::max(0.0, s - reach), before, unused);
	Path.plan_frame(std::min(length, s + reach), after, unused);
	if (auto const run{plan(after) - plan(before)}; glm::length(run) > 1e-9)
	{
		result.along = glm::normalize(run);
		result.grade = (after.y - before.y) / glm::length(run);
	}
	// the bend: how far the direction turns right over the distance
	if (length > 0.1)
	{
		glm::dvec3 unused2;
		auto const span{std::min(1.0, 0.25 * length)};
		auto const a{std::max(0.0, s - span)};
		auto const b{std::min(length, s + span)};
		glm::dvec3 p0;
		glm::dvec3 p1;
		glm::dvec3 p2;
		glm::dvec3 p3;
		Path.plan_frame(a, p0, unused2);
		Path.plan_frame(std::min(length, a + 0.05), p1, unused2);
		Path.plan_frame(std::max(0.0, b - 0.05), p2, unused2);
		Path.plan_frame(b, p3, unused2);
		auto const d0{plan(p1) - plan(p0)};
		auto const d1{plan(p3) - plan(p2)};
		if (glm::length(d0) > 1e-9 && glm::length(d1) > 1e-9 && b - a > 0.2)
		{
			auto const t0{glm::normalize(d0)};
			auto const t1{glm::normalize(d1)};
			glm::dvec2 const right0{-t0.y, t0.x};
			result.curvature = glm::dot(t1 - t0, right0) / (b - a - 0.05);
		}
	}
	result.roll = Path.GetRoll(s);
	result.length = length;
	// a cant ramp: the roll at one end of the path isn't the one at the other
	result.ramp = std::abs(Path.GetRoll(0.0) - Path.GetRoll(length)) > 1e-4;
	return result;
}

head_plane plane_of(rail_track const &Track)
{
	head_plane result;
	result.origin = Track.point;
	// along the track it rises by the grade; across it the rail profiles are turned by the roll about the axis, the right one going
	// down for a roll above 0
	result.gradient = Track.grade * Track.along - std::tan(Track.roll) * Track.right();
	return result;
}

glm::dvec3 head_top(rail_track const &Track, int const Side, double const Along, double const Out)
{
	auto const lateral{0.5 * Track.gauge + Out};
	glm::dvec2 right;
	auto const centre{Track.axis_at(Along, right)};
	auto const point{centre + right * (Side * lateral * std::cos(Track.roll))};
	auto const height{Track.point.y + Track.grade * Along - Side * lateral * std::sin(Track.roll)};
	return {point.x, height, point.y};
}

bool surface_at(segment_data const &Axis, double const Halfwidth, glm::dvec2 const &Point, double &Height)
{
	auto const points{bezier(Axis)};
	// the nearest point of the axis in the plan, then the offset across it
	auto t{0.0};
	auto distance{std::numeric_limits<double>::max()};
	int constexpr samples{64};
	for (int i = 0; i <= samples; ++i)
	{
		auto const u{static_cast<double>(i) / samples};
		auto const d{glm::length(plan(bezier_point(points, u)) - Point)};
		if (d < distance)
		{
			distance = d;
			t = u;
		}
	}
	for (int i = 0; i < 20; ++i)
	{
		auto const along{plan(bezier_derivative(points, t))};
		auto const span{glm::dot(along, along)};
		// the axis standing still there: no better place to go to
		auto const next{span < 1e-12 ? t : std::clamp(t + glm::dot(Point - plan(bezier_point(points, t)), along) / span, 0.0, 1.0)};
		if (std::abs(next - t) < 1e-12)
			break;
		t = next;
	}
	auto const axis{bezier_point(points, t)};
	auto const along{direction_at(points, t)};
	auto const offset{Point - plan(axis)};
	// past an end of the piece
	if (std::abs(glm::dot(offset, along)) > 1e-3)
		return false;
	// the left of the road, as the road lays its cross-section (road_axis::frame)
	glm::dvec2 const left{along.y, -along.x};
	auto const across{glm::dot(offset, left)};
	if (std::abs(across) > Halfwidth)
		return false;
	auto const roll{glm::radians(glm::mix(static_cast<double>(Axis.rolls[0]), static_cast<double>(Axis.rolls[1]), t))};
	Height = axis.y + across * std::tan(roll);
	return true;
}

void track_frame(rail_track const &Track, glm::dvec2 const &Point, double &Along, double &Across)
{
	auto along{glm::dot(Point - glm::dvec2{Track.point.x, Track.point.z}, Track.along)};
	glm::dvec2 right;
	for (int i = 0; i < 4; ++i)
	{
		auto const centre{Track.axis_at(along, right)};
		glm::dvec2 const tangent{right.y, -right.x};
		auto const step{glm::dot(Point - centre, tangent)};
		along += step;
		if (std::abs(step) < 1e-9)
			break;
	}
	auto const centre{Track.axis_at(along, right)};
	Along = along;
	Across = glm::dot(Point - centre, right);
}

double band(rail_track const &Track)
{
	return (0.5 * Track.gauge + Track.head) * std::cos(Track.roll);
}

bool facing(rail_track const &A, rail_track const &B, glm::dvec2 const &Road, double const Halfwidth, double *Gap)
{
	if (A.turnout || B.turnout || std::abs(glm::dot(A.along, B.along)) < std::cos(glm::radians(10.0)) || glm::length(Road) < 1e-9)
		return false;
	double along{0.0};
	double across{0.0};
	track_frame(A, glm::dvec2{B.point.x, B.point.z}, along, across);
	auto const gap{std::abs(across) - band(A) - band(B)};
	if (Gap != nullptr)
		*Gap = gap;
	if (gap < 0.05)
		return false;
	// along the road the fields sides of the heads are the gap over the sine of the angle apart; the line of the road square to it,
	// where its pieces meet, reaches the skew across its width further
	auto const sine{std::max(0.2, std::abs(glm::dot(glm::normalize(Road), A.right())))};
	auto const cosine{std::sqrt(std::max(0.0, 1.0 - sine * sine))};
	return gap / sine < facing_gap + 2.0 * Halfwidth * cosine / sine;
}

namespace
{

// the place of a point of a crossing by one of its tracks
struct place
{
	double along{0.0};
	double across{0.0};
	double beyond{0.0}; // how far past the field side of its heads
	double ahead{0.0}; // how far along the road from the point to its axis
};

place place_by(rail_track const &Track, glm::dvec2 const &Point, glm::dvec2 const &Road)
{
	place result;
	track_frame(Track, Point, result.along, result.across);
	result.beyond = std::abs(result.across) - band(Track);
	glm::dvec2 right;
	Track.axis_at(result.along, right);
	auto const across{glm::dot(Road, right)};
	result.ahead = std::abs(across) > 1e-6 ? -result.across / across : std::numeric_limits<double>::max();
	return result;
}

// the point of the field side of the heads of a track nearest to the place
glm::dvec2 field_side(rail_track const &Track, place const &Place)
{
	glm::dvec2 right;
	auto const centre{Track.axis_at(Place.along, right)};
	return centre + right * ((Place.across >= 0.0 ? 1.0 : -1.0) * band(Track));
}

} // namespace

bool crossing_surface::at(glm::dvec2 const &Point, double &Height) const
{
	if (tracks.empty())
		return false;
	std::vector<place> places(tracks.size());
	auto inside{tracks.size()};
	for (std::size_t i = 0; i < tracks.size(); ++i)
	{
		places[i] = place_by(tracks[i], Point, road);
		if (places[i].beyond <= 0.0 && (inside == tracks.size() || places[i].beyond < places[inside].beyond))
			inside = i;
	}
	// the plane of the heads at the point where the road crosses the track, as the editor lays the decks of the road into it
	auto const height = [&](std::size_t const I) { return plane_of(tracks[I]).at(Point); };
	// over a track: the plane of its heads
	if (inside < tracks.size())
	{
		Height = height(inside);
		return true;
	}
	// between two: the nearest each way along the road
	auto behind{tracks.size()};
	auto front{tracks.size()};
	for (std::size_t i = 0; i < tracks.size(); ++i)
	{
		if (places[i].ahead < 0.0 && (behind == tracks.size() || places[i].ahead > places[behind].ahead))
			behind = i;
		if (places[i].ahead > 0.0 && places[i].ahead < std::numeric_limits<double>::max() && (front == tracks.size() || places[i].ahead < places[front].ahead))
			front = i;
	}
	if (behind < tracks.size() && front < tracks.size() && facing(tracks[behind], tracks[front], road, halfwidth))
	{
		// straight across from the field side of the head of the one to the field side of the head of the other: from the arc of the
		// field side of the heads of each track (the line over which a point is over the track, above), at the plane of its heads there,
		// in proportion to how far past each the point is. So the surface goes on from the plane of the heads of each track without a
		// step, on a curve too: taken from straight lines along the tracks it stepped where their arcs leave them, by the break times the
		// millimetres between the two. Between two tracks lying apart a little out of parallel, on curves, it's twisted a hair from a
		// plane: the pieces of the road meeting on it meet at the same points along their ends (conform())
		auto const &a{tracks[behind]};
		auto const &b{tracks[front]};
		auto const u{std::max(0.0, places[behind].beyond)};
		auto const v{std::max(0.0, places[front].beyond)};
		auto const ha{plane_of(a).at(field_side(a, places[behind]))};
		auto const hb{plane_of(b).at(field_side(b, places[front]))};
		Height = ha + (hb - ha) * u / std::max(1e-9, u + v);
		return true;
	}
	// past the outer heads, or between two tracks not facing each other: the plane of the nearer one going on
	auto nearest{std::size_t{0}};
	for (std::size_t i = 1; i < tracks.size(); ++i)
		if (places[i].beyond < places[nearest].beyond)
			nearest = i;
	Height = height(nearest);
	return true;
}

double crossing_surface::slope(glm::dvec2 const &Point, glm::dvec2 const &Direction) const
{
	if (glm::length(Direction) < 1e-9)
		return 0.0;
	auto const step{0.02};
	double here{0.0};
	double there{0.0};
	if (false == at(Point, here) || false == at(Point + glm::normalize(Direction) * step, there))
		return 0.0;
	return (there - here) / step;
}

crossing_surface surface_of(std::vector<rail_track> const &Tracks, glm::dvec2 const &Road, double const Halfwidth)
{
	crossing_surface result;
	if (glm::length(Road) < 1e-9)
		return result;
	result.road = glm::normalize(Road);
	result.halfwidth = Halfwidth;
	for (auto const &track : Tracks)
	{
		if (track.turnout || std::abs(glm::dot(result.road, track.right())) < std::sin(glm::radians(15.0)))
			continue;
		if (false == has_track(result.tracks, track))
			result.tracks.push_back(track);
	}
	return result;
}

bool follows(segment_data const &Axis, crossing_surface const &Surface)
{
	if (Surface.empty())
		return false;
	auto const points{bezier(Axis)};
	auto const length{glm::length(plan(points[3] - points[0]))};
	auto const count{std::clamp(static_cast<int>(std::ceil(length / 0.25)), 4, 400)};
	for (int i = 0; i <= count; ++i)
	{
		auto const point{bezier_point(points, static_cast<double>(i) / count)};
		double height{0.0};
		if (false == Surface.at(plan(point), height) || std::abs(height - point.y) > cut_tolerance)
			return false;
	}
	return true;
}

bool height_on(segment_data const &Axis, double const Halfwidth, crossing_surface const *Surface, glm::dvec2 const &Point, double &Height)
{
	if (false == surface_at(Axis, Halfwidth, Point, Height))
		return false;
	if (double crossing{0.0}; Surface != nullptr && Surface->at(Point, crossing))
		Height = crossing;
	return true;
}

void warp(std::vector<world_vertex> &Vertices, segment_data const &Axis, double const Halfwidth, crossing_surface const &Surface)
{
	for (auto &vertex : Vertices)
	{
		auto const point{plan(vertex.position)};
		double ruled{0.0};
		double height{0.0};
		// the edges of the piece too, a hair past its reach by the rounding
		if (false == surface_at(Axis, Halfwidth + 1e-4, point, ruled) || false == Surface.at(point, height))
			continue;
		// of the surface: a corner the cut made on an edge of a twisted piece lies on the chord, off the surface of the piece by up to a
		// couple of centimetres; a kerb stands higher
		if (std::abs(vertex.position.y - ruled) <= 0.05)
			vertex.position.y = height;
		else
			vertex.position.y += height - ruled;
	}
}

namespace
{

// an end of a road piece: a line across the road through the end of its axis, square to it there
struct end_line
{
	glm::dvec2 point;
	glm::dvec2 tangent;
	glm::dvec2 left;
	std::vector<double> stations; // where its edges are split, along the left from the point
};

end_line line_at(glm::dvec3 const &Point, glm::dvec2 const &Tangent)
{
	end_line result;
	result.point = plan(Point);
	result.tangent = Tangent;
	result.left = {Tangent.y, -Tangent.x};
	return result;
}

// how far past the field side of the heads of a track on a side (1 its right) a place on the line lies, along the left of it
double beyond_heads(end_line const &Line, rail_track const &Track, int const Side, double const At)
{
	double along{0.0};
	double across{0.0};
	track_frame(Track, Line.point + Line.left * At, along, across);
	return across - Side * band(Track);
}

// where an end, taken on past the road, passes the field side of the heads of a track on a side within Range of the axis, the nearest
// to it; the surface bends there. false for nowhere
bool passes_within(end_line const &Line, rail_track const &Track, int const Side, double const Range, double &Station)
{
	auto const beyond = [&Line, &Track, Side](double const At) { return beyond_heads(Line, Track, Side, At); };
	auto found{false};
	auto previous{beyond(-Range)};
	for (auto const at : stepped(-Range + 0.25, Range + 1e-9, 0.25))
	{
		auto const current{beyond(at)};
		if ((previous <= 0.0) != (current <= 0.0))
		{
			if (auto const station{passing(beyond, at - 0.25, at, previous <= 0.0, 60, 1e-12)}; false == found || std::abs(station) < std::abs(Station))
				Station = station;
			found = true;
		}
		previous = current;
	}
	return found;
}

// across the road first (Reach), then as far as a track crossing the piece at a skew may pass its other end
bool passes(end_line const &Line, rail_track const &Track, int const Side, double const Reach, double &Station)
{
	return passes_within(Line, Track, Side, Reach, Station) || passes_within(Line, Track, Side, Reach + 30.0, Station);
}

// the triangles cut along the whole of the line from A to B
std::vector<world_vertex> split_along(std::vector<world_vertex> const &Vertices, glm::dvec2 const &A, glm::dvec2 const &B)
{
	std::vector<world_vertex> result;
	result.reserve(Vertices.size() + Vertices.size() / 4);
	for (std::size_t i = 0; i + 2 < Vertices.size(); i += 3)
	{
		auto const parts{split_by_line(triangle_at(Vertices, i), A, B)};
		add_fan(result, parts.left);
		add_fan(result, parts.right);
	}
	return result;
}

// the triangles cut where the surface bends at the field side of the heads of a track on a side, from where it passes the one end of the
// piece to where it passes the other, and the places it passes them at put among the stations of the ends within Reach of the axis
void split_at_heads(std::vector<world_vertex> &Vertices, std::array<end_line, 2> &Ends, rail_track const &Track, int const Side, double const Reach)
{
	double first{0.0};
	double last{0.0};
	if (false == passes(Ends[0], Track, Side, Reach, first) || false == passes(Ends[1], Track, Side, Reach, last))
		return;
	if (std::abs(first) <= Reach)
		Ends[0].stations.push_back(first);
	if (std::abs(last) <= Reach)
		Ends[1].stations.push_back(last);
	auto const a{Ends[0].point + Ends[0].left * first};
	auto const b{Ends[1].point + Ends[1].left * last};
	if (glm::length(b - a) >= 1e-6)
		Vertices = split_along(Vertices, a, b);
}

// the shares of the edge from A to B the stations of an end of the piece lie at, in order; none for an edge which isn't along the end
std::vector<double> shares_of(end_line const &Line, world_vertex const &A, world_vertex const &B)
{
	std::vector<double> result;
	auto const offa{plan(A.position) - Line.point};
	auto const offb{plan(B.position) - Line.point};
	if (std::abs(glm::dot(offa, Line.tangent)) > 1e-5 || std::abs(glm::dot(offb, Line.tangent)) > 1e-5)
		return result;
	auto const sa{glm::dot(offa, Line.left)};
	auto const sb{glm::dot(offb, Line.left)};
	if (std::abs(sb - sa) < 1e-6)
		return result;
	for (auto const station : Line.stations)
	{
		// not a sliver beside a corner
		if (auto const share{(station - sa) / (sb - sa)}; share * std::abs(sb - sa) > 1e-5 && (1.0 - share) * std::abs(sb - sa) > 1e-5)
			result.push_back(share);
	}
	std::ranges::sort(result);
	return result;
}

// a triangle with an edge along an end of the piece put into the list split at the stations of the end; false for one without
bool add_split(std::vector<world_vertex> &Into, std::span<world_vertex const> const Triangle, end_line const &Line)
{
	for (std::size_t e = 0; e < 3; ++e)
	{
		auto const &a{Triangle[e]};
		auto const &b{Triangle[(e + 1) % 3]};
		auto const &c{Triangle[(e + 2) % 3]};
		auto const shares{shares_of(Line, a, b)};
		if (shares.empty())
			continue;
		// a fan from the corner across the edge, wound as the triangle is
		auto previous{a};
		for (auto const share : shares)
		{
			auto const next{mixed(a, b, share)};
			Into.insert(Into.end(), {previous, next, c});
			previous = next;
		}
		Into.insert(Into.end(), {previous, b, c});
		return true;
	}
	return false;
}

} // namespace

void conform(std::vector<world_vertex> &Vertices, segment_data const &Axis, double const Halfwidth, crossing_surface const &Surface)
{
	if (Surface.empty() || Vertices.size() < 3)
		return;
	auto const points{bezier(Axis)};
	std::array ends{line_at(points[0], direction_at(points, 0.0)), line_at(points[3], direction_at(points, 1.0))};
	auto const reach{Halfwidth + 0.5};
	// the lines the surface bends along, the field sides of the heads, each from where it passes the one end of the piece to where it
	// passes the other (the arc of a track is a hair from that chord over the length of a piece): the triangles cut along the whole of each,
	// so an edge it crosses is split at the same point in the triangles either side of it
	for (auto const &track : Surface.tracks)
		for (auto const side : {-1, 1})
			split_at_heads(Vertices, ends, track, side, reach);
	// the joints: every joint_spacing from the axis, the same points for the piece on the other side, whichever way it goes
	for (auto &line : ends)
	{
		auto const count{static_cast<int>(std::ceil(reach / joint_spacing))};
		for (int k = -count; k <= count; ++k)
			line.stations.push_back(k * joint_spacing);
		std::ranges::sort(line.stations);
	}
	std::vector<world_vertex> result;
	result.reserve(Vertices.size());
	for (std::size_t i = 0; i + 2 < Vertices.size(); i += 3)
	{
		auto const triangle{triangle_at(Vertices, i)};
		// the surface only: lying flat enough, as cut_gaps() takes it
		if (false == lies_flat(triangle[0], triangle[1], triangle[2]) || (false == add_split(result, triangle, ends[0]) && false == add_split(result, triangle, ends[1])))
			result.insert(result.end(), triangle.begin(), triangle.end());
	}
	Vertices = std::move(result);
}

// a path laid out along the axis of a road set onto the surface of a level crossing at its ends: there the heights of the surface, its
// slopes going into the path and its slope across it for the rolls; the control vectors keep their length in the plan
void fit(segment_data &Path, crossing_surface const &Crossing)
{
	auto &start{Path.points[segment_data::point::start]};
	auto &end{Path.points[segment_data::point::end]};
	glm::dvec2 const a{start.x, start.z};
	glm::dvec2 const b{end.x, end.z};
	if (glm::length(b - a) < 1e-3)
		return;
	double first{0.0};
	double last{0.0};
	if (false == Crossing.at(a, first) || false == Crossing.at(b, last))
		return;
	auto const &control1{Path.points[segment_data::point::control1]};
	auto const &control2{Path.points[segment_data::point::control2]};
	// a straight path has none: a third of the chord
	auto const out{glm::length(glm::dvec2{control1.x, control1.z}) > 1e-6 ? glm::dvec2{control1.x, control1.z} : (b - a) / 3.0};
	auto const in{glm::length(glm::dvec2{control2.x, control2.z}) > 1e-6 ? glm::dvec2{control2.x, control2.z} : (a - b) / 3.0};
	// rising going into the path from its start; at its end the slope coming to it, from the end looking back into the path
	auto const rise{Crossing.slope(a, out)};
	auto const fall{Crossing.slope(b, in)};
	start.y = first;
	end.y = last;
	Path.points[segment_data::point::control1] = {out.x, rise * glm::length(out), out.y};
	Path.points[segment_data::point::control2] = {in.x, fall * glm::length(in), in.y};
	// the roll: the surface across the path, as the road has it (its left up for a roll above 0)
	auto const roll = [&](glm::dvec2 const &Point, glm::dvec2 const &Along) {
		auto const forward{glm::normalize(Along)};
		glm::dvec2 const left{forward.y, -forward.x};
		double here{0.0};
		double there{0.0};
		if (false == Crossing.at(Point - left * 0.02, here) || false == Crossing.at(Point + left * 0.02, there))
			return 0.f;
		return static_cast<float>(glm::degrees(std::atan((there - here) / 0.04)));
	};
	Path.rolls = {roll(a, out), roll(b, -in)};
}

void weld(std::vector<world_vertex> &Vertices)
{
	for (auto &vertex : Vertices)
		vertex.position = glm::round(vertex.position * 100000.0) / 100000.0;
}

double crossing_parameter(segment_data const &Axis, rail_track const &Track)
{
	auto const points{bezier(Axis)};
	auto const lateral = [&points, &Track](double const T) { return glm::dot(plan(bezier_point(points, T)) - plan(Track.point), Track.right()); };
	int constexpr samples{64};
	auto previous{lateral(0.0)};
	auto best{-1.0};
	auto bestdistance{std::numeric_limits<double>::max()};
	for (int i = 1; i <= samples; ++i)
	{
		auto const t{static_cast<double>(i) / samples};
		auto const current{lateral(t)};
		if ((previous <= 0.0) != (current <= 0.0))
		{
			auto const at{passing(lateral, t - 1.0 / samples, t, previous <= 0.0, 40, 1e-9)};
			if (auto const d{glm::length(plan(bezier_point(points, at)) - plan(Track.point))}; d < bestdistance)
			{
				bestdistance = d;
				best = at;
			}
		}
		previous = current;
	}
	// the straight taken for the track holds as far as the road reaches across it
	return bestdistance < 50.0 ? best : -1.0;
}

double groove_top_width(double const Flangeway)
{
	// the wall runs out by groove_run over the depth: measured 14 mm under the top, the groove is as wide as the flangeway
	return Flangeway + groove_run * flangeway_gauge_depth(1.435) / groove_depth;
}

namespace
{

// a stretch of a track or a rail, along the track from its point
struct stretch
{
	double from{0.0};
	double to{0.0};
};

// the two triangles A B C and A C D of the corners into the list, wound to face the side given. Tile: how far the texture goes in the plan
void add_quad(std::vector<world_vertex> &Into, std::array<glm::dvec3, 4> const &Corners, glm::dvec3 const &Facing, double const Tile)
{
	for (auto const &triangle : {std::array{Corners[0], Corners[1], Corners[2]}, std::array{Corners[0], Corners[2], Corners[3]}})
	{
		auto normal{glm::cross(triangle[1] - triangle[0], triangle[2] - triangle[0])};
		if (glm::length(normal) < 1e-12)
			continue;
		normal = glm::normalize(normal);
		auto const flip{glm::dot(normal, Facing) < 0.0};
		if (flip)
			normal = -normal;
		auto const vertex = [&](glm::dvec3 const &P) {
			world_vertex entry;
			entry.position = P;
			entry.normal = glm::vec3{normal};
			entry.texture = glm::vec2{static_cast<float>(P.x / Tile), static_cast<float>(P.z / Tile)};
			return entry;
		};
		Into.push_back(vertex(triangle[0]));
		Into.push_back(vertex(flip ? triangle[2] : triangle[1]));
		Into.push_back(vertex(flip ? triangle[1] : triangle[2]));
	}
}

// a rail the road is cut along, across it from its gauge face, outwards positive: the top edge of the groove, the foot of its wall, its
// bottom reaching a little under the head, the field side of the head
struct cut_rail
{
	rail_track const &track;
	int side{1};
	double edge{0.0};
	double foot{0.0};
	double under{groove_tuck};
	double field{0.0};
	double piece_length{0.0}; // along a bend the strips go in pieces short enough to stay on the rail within 0.1 mm

	glm::dvec3 corner(double const Along, double const Out, double const Drop) const
	{
		return head_top(track, side, Along, Out) - glm::dvec3{0.0, Drop, 0.0};
	}
	// the pieces the strips go in along a stretch of it
	std::vector<stretch> pieces(stretch const &Whole) const
	{
		auto const count{std::max(1, static_cast<int>(std::ceil((Whole.to - Whole.from) / piece_length - 1e-9)))};
		std::vector<stretch> result;
		result.reserve(count);
		for (int i = 0; i < count; ++i)
			result.emplace_back(Whole.from + (Whole.to - Whole.from) * i / count, Whole.from + (Whole.to - Whole.from) * (i + 1) / count);
		return result;
	}
};

// whether the surface of a road piece lies at the heads of a track as far as it reaches over them (Reach either way along the track)
bool lies_at_heads(segment_data const &Axis, double const Halfwidth, rail_track const &Track, double const Reach, crossing_surface const *Surface)
{
	// a piece laid over the crossing of the track (it follows the surface of the crossing, which has the track) lies at its heads: the
	// plane of the heads where the axis crosses the track is off the heads of a curve by a millimetre or two along it at a skew
	auto const laid{Surface != nullptr && has_track(Surface->tracks, Track)};
	// the surface over the heads, along each rail as far as the piece reaches over it: in their plane. Often enough for a short piece
	// to be looked at too, which a rail crosses over a few centimetres at a skew
	auto const points{bezier(Axis)};
	auto const chord{glm::length(plan(points[3] - points[0]))};
	auto const often{std::clamp(0.25 * chord, 0.005, 0.1)};
	auto over{false};
	for (auto const side : {-1, 1})
		for (auto const along : stepped(-Reach, Reach, often))
		{
			auto const head{head_top(Track, side, along, 0.5 * Track.head)};
			double height{0.0};
			if (false == height_on(Axis, Halfwidth, Surface, plan(head), height))
				continue;
			if (std::abs(head.y - height) > cut_tolerance)
				return laid;
			over = true;
		}
	return over;
}

// how far along the track the panels lying on it reach, beside its rails; to before from for none
stretch panels_along(rail_track const &Track, std::vector<panel> const &Panels)
{
	stretch result{std::numeric_limits<double>::max(), -std::numeric_limits<double>::max()};
	auto const add = [&](glm::dvec3 const &Corner) {
		auto const offset{plan(Corner) - glm::dvec2{Track.point.x, Track.point.z}};
		auto const along{glm::dot(offset, Track.along)};
		if (auto const across{std::abs(glm::dot(offset, Track.right()))}; std::abs(along) > 30.0 || across > 0.5 * Track.gauge + Track.head + 1.0)
			return;
		result.from = std::min(result.from, along);
		result.to = std::max(result.to, along);
	};
	for (auto const &entry : Panels)
		for (auto const &triangle : entry.faces)
			for (auto const &corner : triangle)
				add(corner);
	return result;
}

// the stretch of the rail the road lies over, Reach either way at most: where the top of the groove or the head is on its surface; to
// before from for none
stretch road_along(cut_rail const &Rail, segment_data const &Axis, double const Halfwidth, double const Reach)
{
	auto const on_road = [&](double const Along) {
		double height{0.0};
		return std::ranges::any_of(std::array{Rail.edge, 0.5 * (Rail.edge + Rail.under), Rail.field},
		                           [&](double const Out) { return surface_at(Axis, Halfwidth, plan(Rail.corner(Along, Out, 0.0)), height); });
	};
	stretch result{Reach, -Reach};
	for (auto const along : stepped(-Reach, Reach, 0.01))
		if (on_road(along))
		{
			result.from = std::min(result.from, along);
			result.to = std::max(result.to, along);
		}
	return result;
}

// the holes: the top of the groove and the head, the surface reaching half a millimetre under the field side of the head, so the chords
// along a bend leave no slit beside it
void add_holes(std::vector<std::vector<glm::dvec2>> &Into, cut_rail const &Rail, stretch const &Whole)
{
	for (auto const &[a, b] : Rail.pieces(Whole))
		Into.push_back({plan(Rail.corner(a, Rail.edge, 0.0)), plan(Rail.corner(b, Rail.edge, 0.0)), plan(Rail.corner(b, Rail.field - 0.0005, 0.0)), plan(Rail.corner(a, Rail.field - 0.0005, 0.0))});
}

// the groove: its wall going down from the edge of the surface, its bottom closed, its ends closed
void add_groove(std::vector<world_vertex> &Into, cut_rail const &Rail, stretch const &Whole, double const Tile)
{
	for (auto const &[a, b] : Rail.pieces(Whole))
	{
		glm::dvec2 right;
		Rail.track.axis_at(0.5 * (a + b), right);
		// the wall faces the rail and up, the bottom up
		glm::dvec3 const towards{right.x * Rail.side, 1.0, right.y * Rail.side};
		add_quad(Into, {Rail.corner(a, Rail.edge, 0.0), Rail.corner(b, Rail.edge, 0.0), Rail.corner(b, Rail.foot, groove_depth), Rail.corner(a, Rail.foot, groove_depth)}, towards, Tile);
		add_quad(Into, {Rail.corner(a, Rail.foot, groove_depth), Rail.corner(b, Rail.foot, groove_depth), Rail.corner(b, Rail.under, groove_depth), Rail.corner(a, Rail.under, groove_depth)},
		         glm::dvec3{0.0, 1.0, 0.0}, Tile);
	}
	for (auto const end : {Whole.from, Whole.to})
	{
		glm::dvec2 right;
		Rail.track.axis_at(end, right);
		glm::dvec2 const tangent{right.y, -right.x};
		auto const outwards{end == Whole.from ? -1.0 : 1.0};
		add_quad(Into, {Rail.corner(end, Rail.edge, 0.0), Rail.corner(end, Rail.foot, groove_depth), Rail.corner(end, Rail.under, groove_depth), Rail.corner(end, Rail.under, 0.0)},
		         glm::dvec3{tangent.x * outwards, 0.0, tangent.y * outwards}, Tile);
	}
}

// past the road: the strips beside the rail filled at the plane of the heads, inwards from the groove and outwards from the head, as far
// as a panel might leave open there; the panels cut them where they lie
void add_fills(std::vector<world_vertex> &Into, cut_rail const &Rail, stretch const &Past, double const Tile)
{
	if (Past.to - Past.from < 0.005)
		return;
	glm::dvec3 const up{0.0, 1.0, 0.0};
	for (auto const &[a, b] : Rail.pieces(Past))
	{
		add_quad(Into, {Rail.corner(a, Rail.edge - 0.4, 0.0), Rail.corner(b, Rail.edge - 0.4, 0.0), Rail.corner(b, Rail.edge, 0.0), Rail.corner(a, Rail.edge, 0.0)}, up, Tile);
		add_quad(Into, {Rail.corner(a, Rail.field, 0.0), Rail.corner(b, Rail.field, 0.0), Rail.corner(b, Rail.field + 0.4, 0.0), Rail.corner(a, Rail.field + 0.4, 0.0)}, up, Tile);
	}
}

// what the piece gets along the rails of a track it crosses. Reach: how far along the track it may lie over them; Panels: how far the
// panels lying on the track go
void cut_along(road_cut &Into, segment_data const &Axis, double const Halfwidth, rail_track const &Track, double const Reach, stretch const &Panels, double const Tile)
{
	auto const flangeway{flangeway_width(Track.radius)};
	auto const top{groove_top_width(flangeway)};
	auto const bend{std::abs(Track.curvature)};
	for (auto const &gap : rail_gaps(Track.gauge, Track.head, flangeway))
	{
		cut_rail const rail{.track = Track, .side = gap.side, .edge = -top, .foot = -(top - groove_run), .field = Track.head, .piece_length = bend > 1e-9 ? std::sqrt(0.0008 / bend) : 1e9};
		auto road{road_along(rail, Axis, Halfwidth, Reach)};
		if (road.to <= road.from)
			continue;
		// to the edge of the road, the last step of the scan past it
		road.from -= 0.01;
		road.to += 0.01;
		// and past the road as far as the panels lie along the rail
		auto whole{road};
		if (Panels.to > Panels.from)
			whole = {std::min(road.from, Panels.from - 0.02), std::max(road.to, Panels.to + 0.02)};
		add_holes(Into.holes, rail, whole);
		add_groove(Into.grooves, rail, whole, Tile);
		add_fills(Into.fills, rail, {whole.from, road.from}, Tile);
		add_fills(Into.fills, rail, {road.to, whole.to}, Tile);
	}
}

} // namespace

road_cut cut(segment_data const &Axis, double const Halfwidth, std::vector<rail_track> const &Tracks, float const Texturelength, std::vector<panel> const &Panels, crossing_surface const *Surface)
{
	road_cut result;
	auto const points{bezier(Axis)};
	auto const tile{Texturelength > 0.f ? static_cast<double>(Texturelength) : 4.0};
	for (std::size_t k = 0; k < Tracks.size(); ++k)
	{
		auto const &track{Tracks[k]};
		if (track.turnout)
			continue;
		// where the axis crosses the track; one crossing it past an end of the piece, the rails still under its side, taken along its chord
		auto const t{crossing_parameter(Axis, track)};
		auto const direction{t >= 0.0 ? direction_at(points, t) : plan(points[3] - points[0])};
		if (glm::length(direction) < 1e-9)
			continue;
		// a road running nearly along the track is no crossing
		auto const sine{std::abs(glm::dot(glm::normalize(direction), track.right()))};
		if (sine < std::sin(glm::radians(15.0)))
			continue;
		auto const reach{Halfwidth / sine + 1.0};
		if (false == lies_at_heads(Axis, Halfwidth, track, reach, Surface))
			continue;
		result.tracks.push_back(k);
		cut_along(result, Axis, Halfwidth, track, reach, panels_along(track, Panels), tile);
	}
	return result;
}

namespace
{

// a corner in the plan on a grid, to tell the shared ones
using grid_point = std::pair<long long, long long>;
// an edge between two of them, whichever way it goes
using grid_edge = std::pair<grid_point, grid_point>;

// Scale: how many lines of the grid to a metre
grid_edge edge_between(glm::dvec3 const &A, glm::dvec3 const &B, double const Scale)
{
	auto const key = [&](glm::dvec3 const &P) { return grid_point{std::llround(P.x * Scale), std::llround(P.z * Scale)}; };
	auto a{key(A)};
	auto b{key(B)};
	if (b < a)
		std::swap(a, b);
	return {a, b};
}

// a point of the plan on an edge of a panel
bool along_cover(std::vector<std::vector<glm::dvec2>> const &Covers, glm::dvec2 const &P)
{
	for (auto const &cover : Covers)
		for (std::size_t m = 0; m < cover.size(); ++m)
		{
			auto const &a{cover[m]};
			auto const ab{cover[(m + 1) % cover.size()] - a};
			auto const length2{glm::dot(ab, ab)};
			if (length2 < 1e-12)
				continue;
			if (auto const t{std::clamp(glm::dot(P - a, ab) / length2, 0.0, 1.0)}; glm::length(P - (a + ab * t)) < 0.0005)
				return true;
		}
	return false;
}

// an edge along a panel over any of its length: a corner of the panel on the edge, where the triangle beside wasn't cut at it (a T),
// leaves the edge along the panel only from that corner on
bool edge_along_cover(std::vector<std::vector<glm::dvec2>> const &Covers, glm::dvec2 const &A, glm::dvec2 const &B)
{
	for (int m = 0; m <= 8; ++m)
		if (along_cover(Covers, glm::mix(A, B, m / 8.0)))
			return true;
	return false;
}

// the skirt hanging from the edge from A to B of a triangle, C its other corner
void add_skirt(std::vector<world_vertex> &Into, world_vertex const &A, world_vertex const &B, world_vertex const &C, double const Depth)
{
	// facing away from the surface, towards the panel
	auto const edge{plan(B.position) - plan(A.position)};
	glm::dvec2 normal{-edge.y, edge.x};
	if (glm::dot(normal, plan(C.position) - plan(A.position)) > 0.0)
		normal = -normal;
	if (glm::length(normal) < 1e-12)
		return;
	normal = glm::normalize(normal);
	glm::dvec3 const facing{normal.x, 0.0, normal.y};
	// its foot under the road, away from the panel: a ray slipping down a crack between the edge of the road and the edge of the
	// panel, however thin, meets the side of the panel going one way and the skirt going the other
	auto const foot{-facing * (0.4 * Depth) - glm::dvec3{0.0, Depth, 0.0}};
	for (auto const &triangle : {std::array{A.position, B.position, B.position + foot}, std::array{A.position, B.position + foot, A.position + foot}})
	{
		auto const n{glm::cross(triangle[1] - triangle[0], triangle[2] - triangle[0])};
		auto const flip{glm::dot(n, facing) < 0.0};
		for (auto const m : {0, flip ? 2 : 1, flip ? 1 : 2})
			Into.emplace_back(triangle[m], glm::vec3{facing}, A.texture);
	}
}

} // namespace

std::vector<world_vertex> skirts(std::vector<world_vertex> const &Surface, std::vector<std::vector<glm::dvec2>> const &Covers, double const Depth)
{
	std::vector<world_vertex> result;
	if (Covers.empty())
		return result;
	// the edges of the surface used by one of its triangles alone
	double constexpr scale{20000.0};
	std::map<grid_edge, int> edges;
	for (std::size_t i = 0; i + 2 < Surface.size(); i += 3)
		for (int k = 0; k < 3; ++k)
			++edges[edge_between(Surface[i + k].position, Surface[i + (k + 1) % 3].position, scale)];
	for (std::size_t i = 0; i + 2 < Surface.size(); i += 3)
		for (int k = 0; k < 3; ++k)
		{
			auto const &a{Surface[i + k]};
			auto const &b{Surface[i + (k + 1) % 3]};
			if (edges[edge_between(a.position, b.position, scale)] == 1 && edge_along_cover(Covers, plan(a.position), plan(b.position)))
				add_skirt(result, a, b, Surface[i + (k + 2) % 3], Depth);
		}
	return result;
}

std::vector<std::array<glm::dvec3, 3>> rail_heads(rail_track const &Track, double const From, double const To)
{
	std::vector<std::array<glm::dvec3, 3>> result;
	auto const bend{std::abs(Track.curvature)};
	auto const step{bend > 1e-9 ? std::min(0.5, std::sqrt(0.008 / bend)) : 0.5};
	auto const count{std::max(1, static_cast<int>(std::ceil((To - From) / step)))};
	auto const quad = [&](glm::dvec3 const &A, glm::dvec3 const &B, glm::dvec3 const &C, glm::dvec3 const &D) {
		std::array const first{A, B, C};
		std::array const second{A, C, D};
		result.push_back(first);
		result.push_back(second);
	};
	glm::dvec3 const down{0.0, 0.05, 0.0};
	for (auto const side : {-1, 1})
		for (int i = 0; i < count; ++i)
		{
			auto const a{From + (To - From) * i / count};
			auto const b{From + (To - From) * (i + 1) / count};
			auto const ga{head_top(Track, side, a, 0.0)};
			auto const gb{head_top(Track, side, b, 0.0)};
			auto const fa{head_top(Track, side, a, Track.head)};
			auto const fb{head_top(Track, side, b, Track.head)};
			quad(ga, gb, fb, fa);
			quad(ga, gb, gb - down, ga - down);
			quad(fa, fb, fb - down, fa - down);
		}
	return result;
}

namespace
{

// where a triangle is over the point of the plan, its height there
bool height_in(std::array<glm::dvec3, 3> const &T, glm::dvec2 const &P, double &Height)
{
	auto const &a{T[0]};
	auto const &b{T[1]};
	auto const &c{T[2]};
	auto const d{(b.z - c.z) * (a.x - c.x) + (c.x - b.x) * (a.z - c.z)};
	if (std::abs(d) < 1e-14)
		return false;
	auto const u{((b.z - c.z) * (P.x - c.x) + (c.x - b.x) * (P.y - c.z)) / d};
	auto const v{((c.z - a.z) * (P.x - c.x) + (a.x - c.x) * (P.y - c.z)) / d};
	auto const w{1.0 - u - v};
	if (u < -1e-9 || v < -1e-9 || w < -1e-9)
		return false;
	Height = u * a.y + v * b.y + w * c.y;
	return true;
}

// the distance along the ray to the triangle, both of its faces; -1 for none
double ray_hit(glm::dvec3 const &Origin, glm::dvec3 const &Direction, std::array<glm::dvec3, 3> const &T)
{
	auto const e1{T[1] - T[0]};
	auto const e2{T[2] - T[0]};
	auto const p{glm::cross(Direction, e2)};
	auto const det{glm::dot(e1, p)};
	if (std::abs(det) < 1e-14)
		return -1.0;
	auto const inverse{1.0 / det};
	auto const s{Origin - T[0]};
	auto const u{glm::dot(s, p) * inverse};
	if (u < -1e-9 || u > 1.0 + 1e-9)
		return -1.0;
	auto const q{glm::cross(s, e1)};
	auto const v{glm::dot(Direction, q) * inverse};
	if (v < -1e-9 || u + v > 1.0 + 1e-9)
		return -1.0;
	return glm::dot(e2, q) * inverse;
}

// what a triangle of a crossing as built is a part of; any: of whatever it is
enum class part
{
	any,
	road,
	panel,
	rail
};

// a crossing as built looked over with rays for what shows through it (check())
class inspection
{
  public:
	inspection(built_crossing const &Built, glm::dvec2 const &Low, glm::dvec2 const &High, double const Step, std::size_t const Most);
	// straight down over the footprint of the road: something under each ray, and no road over a panel within its footprint
	void straight_down();
	// beside every edge of the surface of the road every centimetre, 3 mm off it: something under the ray, where it isn't the road
	void beside_edges();
	// at slants of 10 and 30 degrees along the roads and along the tracks, both ways, over the panels and the rails: each ray aimed just
	// under the surface meets something before it gets deeper than a groove
	void at_slants();
	// down the middle of each flangeway every centimetre, along the road and the panels beside it: the bottom of the groove at its depth,
	// nothing over it
	void down_flangeways();
	std::vector<defect> const &defects() const
	{
		return m_defects;
	}
	std::size_t cracks() const
	{
		return m_cracks;
	}

  private:
	struct entry
	{
		std::array<glm::dvec3, 3> triangle;
		part kind;
		bool flat; // facing up: the top of a panel, not its bottom showing in a joint between two of them
	};
	// a piece of the road, with the box around it to skip the far ones fast
	struct piece
	{
		segment_data const *axis;
		double halfwidth;
		box around;
	};
	static double constexpr cellsize{0.25};
	// how far before its target a ray at a slant starts
	static double constexpr back{2.0};

	void add_triangles(std::vector<std::array<glm::dvec3, 3>> const &Triangles, part const Kind);
	void add_to_cells(std::uint32_t const Index);
	void add_piece(segment_data const &Axis, double const Halfwidth);
	void add(glm::dvec3 const &Point, char const *Kind);
	int column(double const X) const
	{
		return std::clamp(static_cast<int>(std::floor((X - m_origin.x) / cellsize)), 0, m_columns - 1);
	}
	int row(double const Z) const
	{
		return std::clamp(static_cast<int>(std::floor((Z - m_origin.y) / cellsize)), 0, m_rows - 1);
	}
	// the highest of the triangles of a kind over the point; Kind receives what it is; Flat: of the ones lying flat alone
	bool highest(glm::dvec2 const &P, part const Of, double &Height, part *Kind = nullptr, bool const Flat = false) const;
	bool on_road(glm::dvec2 const &P) const;
	bool crack(glm::dvec2 const &P);
	bool within_panel(glm::dvec2 const &Point) const;
	void look_down(glm::dvec2 const &Point);
	void look_beside(glm::dvec2 const &Probe, double const Height);
	std::vector<glm::dvec2> directions() const;
	void look_slantwise(glm::dvec2 const &Point, std::vector<glm::dvec2> const &Directions);
	void slant(glm::dvec3 const &Target, glm::dvec2 const &Along, double const Elevation);
	bool meets(glm::dvec3 const &Target, glm::dvec3 const &Direction, double const Beyond) const;
	bool meets_in(std::size_t const Cell, glm::dvec3 const &Origin, glm::dvec3 const &Direction, double const Length, std::vector<std::uint32_t> &Seen) const;
	std::array<std::size_t, 9> cells_around(glm::dvec3 const &Point) const;
	void look_into_flangeway(rail_track const &Track, int const Side, double const Along, double const Middle);

	built_crossing const &m_built;
	glm::dvec2 m_low;
	glm::dvec2 m_high;
	double m_step;
	std::size_t m_most;
	std::vector<entry> m_all; // the triangles by what they are
	glm::dvec2 m_origin; // of the grid
	int m_columns;
	int m_rows;
	std::vector<std::vector<std::uint32_t>> m_cells; // the triangles in the cells of the grid over the plan
	std::vector<piece> m_pieces; // the footprint of the road
	std::vector<defect> m_defects;
	std::size_t m_cracks{0};
};

inspection::inspection(built_crossing const &Built, glm::dvec2 const &Low, glm::dvec2 const &High, double const Step, std::size_t const Most)
    : m_built{Built}, m_low{Low}, m_high{High}, m_step{Step}, m_most{Most}, m_origin{Low - glm::dvec2{5.0}},
      m_columns{static_cast<int>(std::ceil((High.x - Low.x + 10.0) / cellsize)) + 1}, m_rows{static_cast<int>(std::ceil((High.y - Low.y + 10.0) / cellsize)) + 1},
      m_cells(static_cast<std::size_t>(m_columns) * m_rows)
{
	using enum part;
	add_triangles(Built.road, road);
	add_triangles(Built.panels, panel);
	add_triangles(Built.rails, rail);
	for (std::uint32_t i = 0; i < m_all.size(); ++i)
		add_to_cells(i);
	for (auto const &[axis, halfwidth] : Built.footprint)
		add_piece(axis, halfwidth);
}

void inspection::add_triangles(std::vector<std::array<glm::dvec3, 3>> const &Triangles, part const Kind)
{
	for (auto const &triangle : Triangles)
	{
		auto const normal{glm::cross(triangle[1] - triangle[0], triangle[2] - triangle[0])};
		m_all.emplace_back(triangle, Kind, normal.y >= 0.7 * glm::length(normal));
	}
}

void inspection::add_to_cells(std::uint32_t const Index)
{
	box around;
	for (auto const &corner : m_all[Index].triangle)
		around.add(plan(corner));
	if (around.high.x < m_origin.x || around.high.y < m_origin.y || around.low.x > m_origin.x + m_columns * cellsize || around.low.y > m_origin.y + m_rows * cellsize)
		return;
	for (int r = row(around.low.y); r <= row(around.high.y); ++r)
		for (int c = column(around.low.x); c <= column(around.high.x); ++c)
			m_cells[static_cast<std::size_t>(r) * m_columns + c].push_back(Index);
}

void inspection::add_piece(segment_data const &Axis, double const Halfwidth)
{
	box around;
	for (auto const &point : bezier(Axis))
		around.add(plan(point));
	around.low -= glm::dvec2{Halfwidth + 0.1};
	around.high += glm::dvec2{Halfwidth + 0.1};
	// the road lays its cross-section turned by the roll: its edges come in by the cosine of it in the plan
	auto const roll{glm::radians(static_cast<double>(std::max(std::abs(Axis.rolls[0]), std::abs(Axis.rolls[1]))))};
	m_pieces.emplace_back(&Axis, Halfwidth * std::cos(roll), around);
}

void inspection::add(glm::dvec3 const &Point, char const *Kind)
{
	if (m_defects.size() < m_most)
		m_defects.emplace_back(Point, Kind);
}

bool inspection::highest(glm::dvec2 const &P, part const Of, double &Height, part *Kind, bool const Flat) const
{
	auto found{false};
	for (auto const index : m_cells[static_cast<std::size_t>(row(P.y)) * m_columns + column(P.x)])
	{
		auto const &item{m_all[index]};
		if ((Of != part::any && item.kind != Of) || (Flat && false == item.flat))
			continue;
		double height{0.0};
		if (false == height_in(item.triangle, P, height) || (found && height <= Height))
			continue;
		Height = height;
		found = true;
		if (Kind != nullptr)
			*Kind = item.kind;
	}
	return found;
}

bool inspection::on_road(glm::dvec2 const &P) const
{
	return std::ranges::any_of(m_pieces, [&](piece const &Piece) {
		auto const &[low, high]{Piece.around};
		if (P.x < low.x || P.y < low.y || P.x > high.x || P.y > high.y)
			return false;
		double height{0.0};
		return surface_at(*Piece.axis, Piece.halfwidth, P, height);
	});
}

// a ray straight down at a point meeting nothing through a crack, not a hole: the corners of the road are welded to a grid of 0.01 mm
// (road_node::create_shapes), and a corner the cuts along the rails and under the panels make on an edge of a triangle, which the
// triangle beside it doesn't have (a T), goes a few micrometres off that edge with it, a line between them that much wide which a ray
// right on it slips through. Something under the ray 0.02 mm aside both ways, across the line whichever way it goes (eight ways
// tried: one of them is within 11 degrees of square to it)
bool inspection::crack(glm::dvec2 const &P)
{
	double height{0.0};
	for (int k = 0; k < 8; ++k)
	{
		auto const angle{k * glm::pi<double>() / 8.0};
		glm::dvec2 const aside{std::cos(angle) * crack_width, std::sin(angle) * crack_width};
		if (highest(P + aside, part::any, height) && highest(P - aside, part::any, height))
		{
			++m_cracks;
			return true;
		}
	}
	return false;
}

void inspection::straight_down()
{
	for (auto const x : stepped(m_low.x, m_high.x + 1e-9, m_step))
		for (auto const z : stepped(m_low.y, m_high.y + 1e-9, m_step))
			look_down({x, z});
}

// a millimetre within the top of a panel, not on its edge, where the road cut along it meets it to the rounding
bool inspection::within_panel(glm::dvec2 const &Point) const
{
	return std::ranges::all_of(std::array{glm::dvec2{0.001, 0.0}, glm::dvec2{-0.001, 0.0}, glm::dvec2{0.0, 0.001}, glm::dvec2{0.0, -0.001}}, [&](glm::dvec2 const &Aside) {
		double unused{0.0};
		return highest(Point + Aside, part::panel, unused, nullptr, true);
	});
}

void inspection::look_down(glm::dvec2 const &Point)
{
	// within the road by 2 mm: a point on its outer edge, or past its end within the rounding, has nothing under it rightly
	if (std::ranges::any_of(std::array{glm::dvec2{0.0}, glm::dvec2{0.002, 0.0}, glm::dvec2{-0.002, 0.0}, glm::dvec2{0.0, 0.002}, glm::dvec2{0.0, -0.002}},
	                        [&](glm::dvec2 const &Aside) { return false == on_road(Point + Aside); }))
		return;
	if (double height{0.0}; false == highest(Point, part::any, height))
	{
		if (false == crack(Point))
			add({Point.x, 0.0, Point.y}, "hole");
		return;
	}
	// the top of a panel: its faces lying flat, not the sides of its ends going down under the joint; of the road the faces lying
	// flat as well, which would fight with it for the same pixels, not the steep wall of a groove going on under its edge
	double panel{0.0};
	double road{0.0};
	if (within_panel(Point) && highest(Point, part::panel, panel, nullptr, true) && highest(Point, part::road, road, nullptr, true) && road > panel - 0.001)
		add({Point.x, road, Point.y}, "over");
}

void inspection::beside_edges()
{
	double constexpr scale{2000.0};
	std::map<grid_edge, int> edges;
	for (auto const &triangle : m_built.road)
		for (int i = 0; i < 3; ++i)
			++edges[edge_between(triangle[i], triangle[(i + 1) % 3], scale)];
	for (auto const &triangle : m_built.road)
		for (int i = 0; i < 3; ++i)
		{
			auto const from{plan(triangle[i])};
			auto const to{plan(triangle[(i + 1) % 3])};
			auto const length{glm::length(to - from)};
			if (edges[edge_between(triangle[i], triangle[(i + 1) % 3], scale)] != 1 || length < 0.002)
				continue;
			auto const along{(to - from) / length};
			glm::dvec2 const normal{-along.y, along.x};
			for (auto const s : stepped(0.005, length, 0.01))
			{
				look_beside(from + along * s + normal * -0.003, triangle[i].y);
				look_beside(from + along * s + normal * 0.003, triangle[i].y);
			}
		}
}

void inspection::look_beside(glm::dvec2 const &Probe, double const Height)
{
	if (Probe.x < m_low.x || Probe.y < m_low.y || Probe.x > m_high.x || Probe.y > m_high.y || false == on_road(Probe))
		return;
	// a crack under 0.02 mm, as for the holes above: something under the ray 0.02 mm aside each way
	if (double height{0.0}; false == highest(Probe, part::road, height) && false == highest(Probe, part::any, height) && false == crack(Probe))
		add({Probe.x, Height, Probe.y}, "seam");
}

// along the roads and along the tracks, both ways, the ones differing by less than 5 degrees taken once
std::vector<glm::dvec2> inspection::directions() const
{
	std::vector<glm::dvec2> result;
	auto const add_both = [&](glm::dvec2 const &Direction) {
		for (auto const &d : {Direction, -Direction})
			if (std::ranges::none_of(result, [&](glm::dvec2 const &Other) { return glm::dot(Other, d) > std::cos(glm::radians(5.0)); }))
				result.push_back(d);
	};
	for (auto const &[axis, halfwidth] : m_built.footprint)
	{
		auto const p{bezier(axis)};
		if (auto const d{plan(p[3] - p[0])}; glm::length(d) > 1e-6)
			add_both(glm::normalize(d));
	}
	for (auto const &track : m_built.tracks)
		add_both(track.along);
	return result;
}

void inspection::at_slants()
{
	box around;
	for (auto const *list : {&m_built.panels, &m_built.rails})
		for (auto const &triangle : *list)
			for (auto const &corner : triangle)
				around.add(plan(corner));
	auto const low{glm::max(around.low - glm::dvec2{0.5}, m_low)};
	auto const high{glm::min(around.high + glm::dvec2{0.5}, m_high)};
	auto const distinct{directions()};
	auto const step{std::max(m_step, 0.05)};
	for (auto const x : stepped(low.x, high.x + 1e-9, step))
		for (auto const z : stepped(low.y, high.y + 1e-9, step))
			look_slantwise({x, z}, distinct);
}

void inspection::look_slantwise(glm::dvec2 const &Point, std::vector<glm::dvec2> const &Directions)
{
	double height{0.0};
	if (false == on_road(Point) || false == highest(Point, part::any, height))
		return;
	for (auto const elevation : {10.0, 30.0})
		for (auto const &d : Directions)
			// from over the road: a ray from past its edge sees under it, as the ground does there
			if (on_road(Point - d * 0.1))
				slant({Point.x, height - 0.002, Point.y}, d, glm::radians(elevation));
}

void inspection::slant(glm::dvec3 const &Target, glm::dvec2 const &Along, double const Elevation)
{
	glm::dvec3 const direction{Along.x * std::cos(Elevation), -std::sin(Elevation), Along.y * std::cos(Elevation)};
	auto const beyond{0.045 / std::sin(Elevation)};
	if (meets(Target, direction, beyond))
		return;
	// through a crack under 0.02 mm (see crack() above), not a slit: the ray moved 0.02 mm along the road or the track it goes
	// along, or aside, meets something; through a slit it doesn't, the slit wider than that. Moved so, the ray passes the
	// surface 0.02 mm away, at the same height: a step at a joint lets it through as well
	glm::dvec3 const along{Along.x, 0.0, Along.y};
	glm::dvec3 const aside{-Along.y, 0.0, Along.x};
	if (std::ranges::any_of(std::array{along, -along, aside, -aside}, [&](glm::dvec3 const &Shift) { return meets(Target + Shift * crack_width, direction, beyond); }))
		++m_cracks;
	else
		add(Target, "slit");
}

// whether a ray going to the target meets a triangle, no further than Beyond past it
bool inspection::meets(glm::dvec3 const &Target, glm::dvec3 const &Direction, double const Beyond) const
{
	auto const origin{Target - Direction * back};
	// the cells along the ray in the plan
	std::vector<std::uint32_t> seen;
	std::vector<std::size_t> visited;
	for (auto const s : stepped(0.0, back + Beyond + 0.1, 0.1))
		for (auto const cell : cells_around(origin + Direction * s))
		{
			if (std::ranges::find(visited, cell) != visited.end())
				continue;
			visited.push_back(cell);
			if (meets_in(cell, origin, Direction, back + Beyond, seen))
				return true;
		}
	return false;
}

// the cells around a point along a ray, so a ray cutting the corner of a cell meets what's in it too
std::array<std::size_t, 9> inspection::cells_around(glm::dvec3 const &Point) const
{
	std::array<std::size_t, 9> result{};
	std::size_t filled{0};
	for (int dr = -1; dr <= 1; ++dr)
		for (int dc = -1; dc <= 1; ++dc)
		{
			auto const r{std::clamp(row(Point.z) + dr, 0, m_rows - 1)};
			auto const c{std::clamp(column(Point.x) + dc, 0, m_columns - 1)};
			result[filled] = static_cast<std::size_t>(r) * m_columns + c;
			++filled;
		}
	return result;
}

// whether a ray meets a triangle of a cell within Length, the ones seen left out
bool inspection::meets_in(std::size_t const Cell, glm::dvec3 const &Origin, glm::dvec3 const &Direction, double const Length, std::vector<std::uint32_t> &Seen) const
{
	for (auto const index : m_cells[Cell])
	{
		if (std::ranges::find(Seen, index) != Seen.end())
			continue;
		Seen.push_back(index);
		if (auto const t{ray_hit(Origin, Direction, m_all[index].triangle)}; t >= 0.0 && t <= Length)
			return true;
	}
	return false;
}

void inspection::down_flangeways()
{
	for (auto const &track : m_built.tracks)
	{
		auto const top{groove_top_width(flangeway_width(track.radius))};
		auto const middle{0.5 * (-(top - groove_run) + groove_tuck)};
		for (auto const side : {-1, 1})
			for (auto const along : stepped(-20.0, 20.0, 0.01))
				look_into_flangeway(track, side, along, middle);
	}
}

void inspection::look_into_flangeway(rail_track const &Track, int const Side, double const Along, double const Middle)
{
	using enum part;
	auto const centre{head_top(Track, Side, Along, Middle)};
	double height{0.0};
	if (false == highest(plan(head_top(Track, Side, Along, -0.15)), panel, height) && false == highest(plan(head_top(Track, Side, Along, Track.head + 0.15)), panel, height) &&
	    false == on_road(plan(centre)))
		return;
	if (auto what{any}; false == highest(plan(centre), any, height, &what) || what != road || std::abs(height - (centre.y - groove_depth)) > 0.002)
		add({centre.x, centre.y, centre.z}, "flangeway");
}

} // namespace

std::vector<defect> check(built_crossing const &Built, glm::dvec2 const &Low, glm::dvec2 const &High, double const Step, std::size_t const Most, std::size_t *Cracks)
{
	inspection looks{Built, Low, High, Step, Most};
	looks.straight_down();
	looks.beside_edges();
	looks.at_slants();
	looks.down_flangeways();
	if (Cracks != nullptr)
		*Cracks = looks.cracks();
	return looks.defects();
}

std::vector<std::vector<glm::dvec2>> gaps(segment_data const &Axis, double const Halfwidth, std::vector<rail_track> const &Tracks, std::vector<std::size_t> *Cut)
{
	auto result{cut(Axis, Halfwidth, Tracks)};
	if (Cut != nullptr)
		*Cut = result.tracks;
	return std::move(result.holes);
}

std::vector<glm::dvec2> hull(std::vector<glm::dvec2> Points)
{
	std::ranges::sort(Points, [](glm::dvec2 const &A, glm::dvec2 const &B) { return A.x < B.x || (A.x == B.x && A.y < B.y); });
	auto const repeated{std::ranges::unique(Points, [](glm::dvec2 const &A, glm::dvec2 const &B) { return glm::length(A - B) < 1e-6; })};
	Points.erase(repeated.begin(), repeated.end());
	if (Points.size() < 3)
		return Points;
	std::vector<glm::dvec2> result(2 * Points.size());
	std::size_t k{0};
	for (auto const &point : Points)
	{
		while (k >= 2 && plan_cross(result[k - 1] - result[k - 2], point - result[k - 2]) <= 0.0)
			--k;
		result[k++] = point;
	}
	for (std::size_t i = Points.size() - 1, t = k + 1; i-- > 0;)
	{
		while (k >= t && plan_cross(result[k - 1] - result[k - 2], Points[i] - result[k - 2]) <= 0.0)
			--k;
		result[k++] = Points[i];
	}
	result.resize(k - 1);
	return result;
}

namespace
{

// whether the top of a panel lies at the surface of a road piece over their overlap: at it or up to 0.3 m over it, a slab, not something
// standing on the road
bool lies_on(panel const &Panel, std::vector<glm::dvec2> const &Overlap, segment_data const &Axis, double const Halfwidth, crossing_surface const *Surface)
{
	glm::dvec2 middle{0.0};
	for (auto const &corner : Overlap)
		middle += corner;
	middle /= static_cast<double>(Overlap.size());
	auto const covered = [&](glm::dvec2 const &Probe) {
		double road{0.0};
		double top{0.0};
		return height_on(Axis, Halfwidth, Surface, Probe, road) && top_at(Panel, Probe, top) && top >= road - 0.02 && top <= road + 0.3;
	};
	return covered(middle) || std::ranges::any_of(Overlap, [&](glm::dvec2 const &Corner) { return covered(Corner + (middle - Corner) * 0.2); });
}

} // namespace

std::vector<std::vector<glm::dvec2>> covers(segment_data const &Axis, double const Halfwidth, std::vector<panel> const &Panels, crossing_surface const *Surface)
{
	std::vector<std::vector<glm::dvec2>> result;
	auto const outline{footprint(Axis, Halfwidth)};
	box around;
	for (auto const &corner : outline)
		around.add(corner);
	for (auto const &entry : Panels)
	{
		if (entry.outline.size() < 3)
			continue;
		box panelbox;
		for (auto const &corner : entry.outline)
			panelbox.add(corner);
		if (panelbox.apart(around))
			continue;
		// the part of the panel over the piece, however small: the corner of a panel at a skew reaches over the short piece next to the
		// one the panel lies on mostly
		if (auto const overlap{clip(outline, entry.outline)}; overlap.size() < 3 || std::abs(plan_area(overlap)) < 1e-8 || false == lies_on(entry, overlap, Axis, Halfwidth, Surface))
			continue;
		if (entry.faces.empty())
			result.push_back(entry.outline);
		else
			for (auto const &face : entry.faces)
				result.push_back({plan(face[0]), plan(face[1]), plan(face[2])});
	}
	return result;
}

namespace
{

struct gap
{
	std::vector<glm::dvec2> outline; // counterclockwise
	box around;
};

std::vector<gap> gaps_of(std::vector<std::vector<glm::dvec2>> const &Outlines)
{
	std::vector<gap> result;
	for (auto const &outline : Outlines)
	{
		if (outline.size() < 3)
			continue;
		gap entry;
		entry.outline = outline;
		if (plan_area(outline) < 0.0)
			std::ranges::reverse(entry.outline);
		for (auto const &point : outline)
			entry.around.add(point);
		result.push_back(std::move(entry));
	}
	return result;
}

// a sliver the rounding leaves along an edge of the gap isn't a part of the surface
bool sliver(polygon const &Polygon)
{
	auto area{0.0};
	for (std::size_t m = 0; m < Polygon.size(); ++m)
	{
		auto const &p{Polygon[m].position};
		auto const &q{Polygon[(m + 1) % Polygon.size()].position};
		area += p.x * q.z - q.x * p.z;
	}
	return Polygon.size() < 3 || std::abs(area) <= 2e-7;
}

// a polygon cut along the lines of the gap, the parts outside it put into Kept, the part within it as triangles into Bridges
void cut_polygon(polygon Inside, gap const &Gap, std::vector<polygon> &Kept, std::vector<world_vertex> *Bridges)
{
	for (std::size_t e = 0; e < Gap.outline.size(); ++e)
	{
		if (Inside.size() < 3)
			break;
		auto parts{split_by_line(Inside, Gap.outline[e], Gap.outline[(e + 1) % Gap.outline.size()])};
		if (false == sliver(parts.right))
			Kept.push_back(std::move(parts.right));
		Inside = std::move(parts.left);
	}
	// what's left inside all the lines is the gap: the surface bridging it, for the heights
	if (Bridges != nullptr)
		add_fan(*Bridges, Inside);
}

// what's left of a triangle of the surface with the gaps cut out of it
std::vector<polygon> outside_gaps(std::span<world_vertex const> const Triangle, std::vector<gap> const &Gaps, std::vector<world_vertex> *Bridges)
{
	box around;
	for (auto const &corner : Triangle)
		around.add(plan(corner.position));
	std::vector<polygon> pieces;
	pieces.emplace_back(Triangle.begin(), Triangle.end());
	for (auto const &entry : Gaps)
	{
		if (entry.around.apart(around))
			continue;
		std::vector<polygon> kept;
		for (auto &piece : pieces)
			cut_polygon(std::move(piece), entry, kept, Bridges);
		pieces = std::move(kept);
	}
	return pieces;
}

} // namespace

void cut_gaps(std::vector<world_vertex> &Vertices, std::vector<std::vector<glm::dvec2>> const &Gaps, std::vector<world_vertex> *Bridges)
{
	auto const gaps{gaps_of(Gaps)};
	if (gaps.empty())
		return;
	std::vector<world_vertex> result;
	result.reserve(Vertices.size());
	for (std::size_t i = 0; i + 2 < Vertices.size(); i += 3)
	{
		auto const triangle{triangle_at(Vertices, i)};
		if (lies_flat(triangle[0], triangle[1], triangle[2]))
			for (auto const &piece : outside_gaps(triangle, gaps, Bridges))
				add_fan(result, piece);
		else
			result.insert(result.end(), triangle.begin(), triangle.end());
	}
	Vertices = std::move(result);
}

crossing_build build(std::vector<std::vector<world_vertex> *> const &Batches, segment_data const &Axis, double const Reach, std::vector<rail_track> const &Rails, float const Texturelength,
                     std::vector<panel> const &Panels, crossing_surface const *Surface)
{
	crossing_build result;
	auto crossing{cut(Axis, Reach, Rails, Texturelength, Panels, Surface)};
	result.tracks = crossing.tracks;
	result.holes = std::move(crossing.holes);
	// onto the surface of the crossing first, split where it bends and at the joints (conform()), so what's cut out of it after, along the
	// rails and under the panels, makes its corners on it: cut first and set onto it after, a corner made on an edge left whole in the
	// triangle beside went off that edge as far as the surface bends along it, a slit beside it
	if (Surface != nullptr)
		for (auto *batch : Batches)
		{
			conform(*batch, Axis, Reach, *Surface);
			warp(*batch, Axis, Reach, *Surface);
		}
	// what's cut out of the surface stays, apart, as the surface over the gaps for the heights
	if (false == result.holes.empty())
		for (auto *batch : Batches)
			cut_gaps(*batch, result.holes, &result.bridges);
	// the crossing panels lying on the road, over all of their footprint: the surface under them left out, the panel is the surface there.
	// A piece next to the rails which a panel reaches over too, not only the one over the rails
	result.covers = covers(Axis, Reach, Panels, Surface);
	if (false == result.covers.empty())
		for (auto *batch : Batches)
		{
			cut_gaps(*batch, result.covers);
			// hanging down from the edges along the panels, so nothing shows under the edge of the road
			auto const skirt{skirts(*batch, result.covers)};
			batch->insert(batch->end(), skirt.begin(), skirt.end());
		}
	// the grooves beside the heads: closed channels along the road and the panels, the panels making the flangeway with their sides over
	// them; the strips beside the rails past the road filled where no panel lies
	result.grooves = std::move(crossing.grooves);
	result.fills = std::move(crossing.fills);
	if (false == result.fills.empty())
	{
		std::vector<std::vector<glm::dvec2>> under;
		for (auto const &entry : Panels)
			for (auto const &face : entry.faces)
				under.push_back({plan(face[0]), plan(face[1]), plan(face[2])});
		if (false == under.empty())
			cut_gaps(result.fills, under);
	}
	return result;
}

} // namespace road_crossing
