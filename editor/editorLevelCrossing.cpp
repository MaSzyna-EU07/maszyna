/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "editor/editorLevelCrossing.hpp"

#include "world/Segment.h"
#include "utilities/stepped.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <iterator>
#include <map>
#include <numbers>
#include <optional>

namespace level_crossing
{

namespace
{

glm::dvec2 plan(glm::dvec3 const &Point)
{
	return {Point.x, Point.z};
}

double cross(glm::dvec2 const &A, glm::dvec2 const &B)
{
	return A.x * B.y - A.y * B.x;
}

// the left of a direction in the plan, as a road has it (road_axis::frame)
glm::dvec2 left_of(glm::dvec2 const &Along)
{
	return {Along.y, -Along.x};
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

bool straight(segment_data const &Path)
{
	return Path.points[segment_data::point::control1] == glm::dvec3{0.0} && Path.points[segment_data::point::control2] == glm::dvec3{0.0};
}

// a part of a path between two values of its curve parameter, the rolls taken along
segment_data subpath(segment_data const &Path, double const From, double const To)
{
	segment_data part{Path};
	part.pieces.clear();
	part.rolls = {static_cast<float>(Path.rolls[0] + (Path.rolls[1] - Path.rolls[0]) * From), static_cast<float>(Path.rolls[0] + (Path.rolls[1] - Path.rolls[0]) * To)};
	auto const points{bezier(Path)};
	if (straight(Path))
	{
		part.points[segment_data::point::start] = glm::mix(points[0], points[3], From);
		part.points[segment_data::point::end] = glm::mix(points[0], points[3], To);
		return part;
	}
	part.points[segment_data::point::start] = bezier_point(points, From);
	part.points[segment_data::point::end] = bezier_point(points, To);
	part.points[segment_data::point::control1] = bezier_derivative(points, From) * ((To - From) / 3.0);
	part.points[segment_data::point::control2] = bezier_derivative(points, To) * (-(To - From) / 3.0);
	return part;
}

int constexpr samples{64};

// the road as one line along its pieces: the distance along it to each point
class road_line
{
  public:
	explicit road_line(std::vector<road_piece> const &Pieces) : m_pieces{Pieces}
	{
		double total{0.0};
		for (auto const &piece : m_pieces)
		{
			auto const points{bezier(piece.axis)};
			std::vector stations(samples + 1, 0.0);
			auto previous{points[0]};
			for (int i = 1; i <= samples; ++i)
			{
				auto const current{bezier_point(points, static_cast<double>(i) / samples)};
				stations[i] = stations[i - 1] + glm::length(plan(current) - plan(previous));
				previous = current;
			}
			m_starts.push_back(total);
			total += stations.back();
			m_stations.push_back(std::move(stations));
			m_points.push_back(points);
		}
		m_length = total;
	}
	double length() const
	{
		return m_length;
	}
	std::size_t count() const
	{
		return m_pieces.size();
	}
	double start(std::size_t const Piece) const
	{
		return m_starts[Piece];
	}
	double end(std::size_t const Piece) const
	{
		return m_starts[Piece] + m_stations[Piece].back();
	}
	// the piece holding the distance; at a joint the one starting there
	std::size_t piece_at(double const Station) const
	{
		for (std::size_t i = m_pieces.size(); i-- > 0;)
			if (Station >= m_starts[i] - 1e-9)
				return i;
		return 0;
	}
	double parameter(std::size_t const Piece, double const Station) const
	{
		auto const &stations{m_stations[Piece]};
		auto const local{Station - m_starts[Piece]};
		if (local <= 0.0)
			return 0.0;
		if (local >= stations.back())
			return 1.0;
		auto const index{static_cast<int>(std::distance(stations.begin(), std::ranges::upper_bound(stations, local)))};
		auto const span{stations[index] - stations[index - 1]};
		return (index - 1 + (span > 0.0 ? (local - stations[index - 1]) / span : 0.0)) / samples;
	}
	double station(std::size_t const Piece, double const T) const
	{
		auto const &stations{m_stations[Piece]};
		auto const position{std::clamp(T, 0.0, 1.0) * samples};
		auto const index{std::min(samples - 1, static_cast<int>(position))};
		return m_starts[Piece] + glm::mix(stations[index], stations[index + 1], position - index);
	}
	glm::dvec3 point(double const Station) const
	{
		auto const piece{piece_at(Station)};
		return bezier_point(m_points[piece], parameter(piece, Station));
	}
	// the direction in the plan
	glm::dvec2 along(double const Station) const
	{
		auto const piece{piece_at(Station)};
		auto const t{std::clamp(parameter(piece, Station), 1e-4, 1.0 - 1e-4)};
		auto direction{plan(bezier_derivative(m_points[piece], t))};
		if (glm::length(direction) < 1e-9)
			direction = plan(m_points[piece][3] - m_points[piece][0]);
		return glm::length(direction) > 1e-9 ? glm::normalize(direction) : glm::dvec2{0.0, 1.0};
	}
	// the slope of the axis along the road, and its roll, degrees
	double grade(double const Station) const
	{
		auto const step{0.05};
		auto const a{std::max(0.0, Station - step)};
		auto const b{std::min(m_length, Station + step)};
		return b > a ? (point(b).y - point(a).y) / (b - a) : 0.0;
	}
	double roll(double const Station) const
	{
		auto const piece{piece_at(Station)};
		auto const t{parameter(piece, Station)};
		auto const &rolls{m_pieces[piece].axis.rolls};
		return rolls[0] + (rolls[1] - rolls[0]) * t;
	}
	double halfwidth(double const Station) const
	{
		return m_pieces[piece_at(Station)].halfwidth;
	}
	segment_data const &axis(std::size_t const Piece) const
	{
		return m_pieces[Piece].axis;
	}

  private:
	std::vector<road_piece> const &m_pieces;
	std::vector<std::vector<double>> m_stations;
	std::vector<std::array<glm::dvec3, 4>> m_points;
	std::vector<double> m_starts;
	double m_length{0.0};
};

// a cubic between two heights and their slopes, over a stretch of the road
struct hermite
{
	double from{0.0};
	double to{1.0};
	double h0{0.0};
	double m0{0.0};
	double h1{0.0};
	double m1{0.0};
	double height(double const Station) const
	{
		auto const l{to - from};
		if (l <= 0.0)
			return h0;
		auto const s{std::clamp((Station - from) / l, 0.0, 1.0)};
		auto const s2{s * s};
		auto const s3{s2 * s};
		return (2 * s3 - 3 * s2 + 1) * h0 + (s3 - 2 * s2 + s) * l * m0 + (-2 * s3 + 3 * s2) * h1 + (s3 - s2) * l * m1;
	}
	double slope(double const Station) const
	{
		auto const l{to - from};
		if (l <= 0.0)
			return m0;
		auto const s{std::clamp((Station - from) / l, 0.0, 1.0)};
		auto const s2{s * s};
		return ((6 * s2 - 6 * s) * h0 + (3 * s2 - 4 * s + 1) * l * m0 + (-6 * s2 + 6 * s) * h1 + (3 * s2 - 2 * s) * l * m1) / l;
	}
};

// a stretch of the road over tracks, in the plane of their heads
struct deck
{
	double from{0.0};
	double to{0.0};
	// an end facing the deck of the track next to it: where the axis passes the field side of the heads
	bool facing_from{false};
	bool facing_to{false};
	head_plane plane;
	std::vector<std::size_t> tracks;
	double mismatch{0.0};
};

// what the height of the road is made of along a stretch of it
struct section
{
	double from{0.0};
	double to{0.0};
	int deck{-1}; // the deck it lies on, -1: a cubic
	hermite curve;
};

double degrees(double const Radians)
{
	return Radians * 180.0 / std::numbers::pi;
}

bool encloses(std::vector<glm::dvec2> const &Polygon, glm::dvec2 const &Point)
{
	bool in{false};
	for (std::size_t i = 0, j = Polygon.size() - 1; i < Polygon.size(); j = i++)
	{
		auto const &a{Polygon[i]};
		auto const &b{Polygon[j]};
		if ((a.y > Point.y) != (b.y > Point.y) && Point.x < (b.x - a.x) * (Point.y - a.y) / (b.y - a.y) + a.x)
			in = !in;
	}
	return in;
}

// how far to the right of the axis of the track, taken straight, the axis of the road is
double lateral(road_line const &Line, rail_track const &Track, double const Station)
{
	return glm::dot(plan(Line.point(Station)) - plan(Track.point), Track.right());
}

// where the axis of the road crosses the axis of the track between two stations on either side of it, halved down to a millimetre
double crossingBetween(road_line const &Line, rail_track const &Track, double From, double To, double Before)
{
	for (int i = 0; i < 30; ++i)
	{
		if (To - From <= 1e-4)
			break;
		auto const middle{0.5 * (From + To)};
		if (auto const here{lateral(Line, Track, middle)}; (Before <= 0.0) == (here <= 0.0))
		{
			From = middle;
			Before = here;
		}
		else
			To = middle;
	}
	return 0.5 * (From + To);
}

// where the axis of the road crosses the axis of the track, taken straight there: the side of the track the road is on changes. The
// place nearest to the point of the track, -1 with none within 50 m of it
double crossingStation(road_line const &Line, rail_track const &Track)
{
	auto best{-1.0};
	auto bestdistance{std::numeric_limits<double>::max()};
	auto const step{0.25};
	auto previous{lateral(Line, Track, 0.0)};
	for (auto const station : stepped(step, Line.length() + 1e-9, step))
	{
		auto const here{std::min(station, Line.length())};
		auto const current{lateral(Line, Track, here)};
		if ((previous <= 0.0) != (current <= 0.0))
		{
			auto const at{crossingBetween(Line, Track, here - step, here, previous)};
			if (auto const distance{glm::length(plan(Line.point(at)) - plan(Track.point))}; distance < bestdistance)
			{
				bestdistance = distance;
				best = at;
			}
		}
		previous = current;
	}
	return bestdistance < 50.0 ? best : -1.0;
}

} // namespace

std::vector<rail_type> const &rail_types()
{
	static std::vector<rail_type> const types{
	    {"60E1", 0.072, "EN 13674-1; ArcelorMittal, Szyny transportowe (2023), the table of the flat bottom rails: C 72,00 mm", true},
	    {"49E1", 0.067, "EN 13674-1; ArcelorMittal, Szyny transportowe (2023), the table of the flat bottom rails: C 67,00 mm", true},
	    {"S42", 0.068, "unconfirmed: no sheet of the S42 rail found, the head of the older Polish rails taken", false},
	};
	return types;
}

rail_type const *rail_named(std::string_view const Name)
{
	for (auto const &type : rail_types())
		if (Name == type.name)
			return &type;
	return nullptr;
}

head_plane common_plane(std::vector<rail_track> const &Tracks, double &Mismatch)
{
	std::vector<glm::dvec3> heads;
	for (auto const &track : Tracks)
		for (auto const side : {-1, 1})
			for (auto const along : {-2.0, 0.0, 2.0})
				heads.push_back(head_top(track, side, along, 0.5 * track.head));
	head_plane result;
	Mismatch = 0.0;
	if (heads.empty())
		return result;
	glm::dvec3 mean{0.0};
	for (auto const &head : heads)
		mean += head;
	mean /= static_cast<double>(heads.size());
	// h - mean.y = a (x - mean.x) + b (z - mean.z), least squares
	double xx{0.0};
	double xz{0.0};
	double zz{0.0};
	double xh{0.0};
	double zh{0.0};
	for (auto const &head : heads)
	{
		auto const x{head.x - mean.x};
		auto const z{head.z - mean.z};
		auto const h{head.y - mean.y};
		xx += x * x;
		xz += x * z;
		zz += z * z;
		xh += x * h;
		zh += z * h;
	}
	auto const det{xx * zz - xz * xz};
	result.origin = mean;
	if (std::abs(det) > 1e-12)
		result.gradient = {(xh * zz - zh * xz) / det, (zh * xx - xh * xz) / det};
	for (auto const &head : heads)
		Mismatch = std::max(Mismatch, std::abs(result.at(plan(head)) - head.y));
	return result;
}

bool touches(std::vector<glm::dvec2> const &Polygon, glm::dvec2 const &A, glm::dvec2 const &B)
{
	if (Polygon.size() < 3)
		return false;
	// either end inside
	if (encloses(Polygon, A) || encloses(Polygon, B))
		return true;
	for (std::size_t i = 0, j = Polygon.size() - 1; i < Polygon.size(); j = i++)
	{
		auto const &c{Polygon[j]};
		auto const &d{Polygon[i]};
		auto const denominator{cross(B - A, d - c)};
		if (std::abs(denominator) < 1e-12)
			continue;
		auto const u{cross(c - A, d - c) / denominator};
		auto const v{cross(c - A, B - A) / denominator};
		if (u >= 0.0 && u <= 1.0 && v >= 0.0 && v <= 1.0)
			return true;
	}
	return false;
}

std::vector<double> crossing_stations(design_input const &Input)
{
	road_line const line{Input.pieces};
	std::vector<double> result;
	for (auto const &track : Input.tracks)
		result.push_back(crossingStation(line, track));
	return result;
}

double outer_slope(rail_track const &Own, int const Side, std::vector<rail_track> const &Tracks, glm::dvec2 const &Road, double const Halfwidth)
{
	auto const outwards{Own.right() * static_cast<double>(Side)};
	rail_track const *nearest{nullptr};
	auto best{std::numeric_limits<double>::max()};
	for (auto const &other : Tracks)
	{
		if (other.source == Own.source && other.path == Own.path)
			continue;
		auto const across{glm::dot(glm::dvec2{other.point.x - Own.point.x, other.point.z - Own.point.z}, outwards)};
		double gap{0.0};
		if (across <= 0.0 || false == facing(Own, other, Road, Halfwidth, &gap) || gap >= best)
			continue;
		best = gap;
		nearest = &other;
	}
	if (nearest == nullptr)
		return 0.0;
	// from the field side of the head of the own rail to the head of the rail of the other track facing it, straight
	auto const own{head_top(Own, Side, 0.0, Own.head)};
	auto const towards{glm::dot(glm::dvec2{Own.point.x - nearest->point.x, Own.point.z - nearest->point.z}, nearest->right()) > 0.0 ? 1 : -1};
	auto const along{glm::dot(glm::dvec2{own.x - nearest->point.x, own.z - nearest->point.z}, nearest->along)};
	auto const other{head_top(*nearest, towards, along, nearest->head)};
	auto const run{glm::length(glm::dvec2{other.x - own.x, other.z - own.z})};
	if (run < 1e-3)
		return 0.0;
	auto const line{(other.y - own.y) / run};
	// over the plane of the heads of the own track, going away from the rail
	return line - glm::dot(plane_of(Own).gradient, outwards);
}

double grade_break(rail_track const &A, rail_track const &B, glm::dvec2 const &Road)
{
	if (glm::length(Road) < 1e-9)
		return 0.0;
	// the road going from A to B
	auto road{glm::normalize(Road)};
	glm::dvec2 const a{A.point.x, A.point.z};
	glm::dvec2 const b{B.point.x, B.point.z};
	if (glm::dot(b - a, road) < 0.0)
		road = -road;
	// where its axis passes the field side of the head of each, the one facing the other
	auto const edge = [&](rail_track const &Track, glm::dvec2 const &Through, double const Direction) {
		auto const sine{std::max(0.05, std::abs(glm::dot(road, Track.right())))};
		return Through + road * (Direction * road_crossing::band(Track) / sine);
	};
	auto const ea{edge(A, a, 1.0)};
	auto const eb{edge(B, b, -1.0)};
	auto const run{glm::dot(eb - ea, road)};
	if (run < 1e-3)
		return 0.0;
	auto const grade{(plane_of(B).at(eb) - plane_of(A).at(ea)) / run};
	return std::max(std::abs(grade - glm::dot(plane_of(A).gradient, road)), std::abs(glm::dot(plane_of(B).gradient, road) - grade));
}

rail_track with_cant(rail_track Track, double const Share)
{
	// the roll about the axis, the sine of it the cant over 1500 mm
	Track.roll = std::asin(std::clamp(std::sin(Track.roll) * Share, -1.0, 1.0));
	return Track;
}

double break_share(rail_track const &A, rail_track const &B, glm::dvec2 const &Road)
{
	if (grade_break(A, B, Road) <= break_limit)
		return 1.0;
	if (grade_break(with_cant(A, 0.0), with_cant(B, 0.0), Road) > break_limit)
		return 0.0;
	auto low{0.0};
	auto high{1.0};
	for (int i = 0; i < 40; ++i)
	{
		auto const middle{0.5 * (low + high)};
		if (grade_break(with_cant(A, middle), with_cant(B, middle), Road) <= break_limit)
			low = middle;
		else
			high = middle;
	}
	return low;
}

bool one_plane(rail_track const &A, rail_track const &B, double &Raise, int &Moved)
{
	// alike: the same cant the same way, the same grade, side by side
	if (std::abs(glm::dot(A.along, B.along)) < std::cos(glm::radians(2.0)))
		return false;
	auto const same{glm::dot(A.along, B.along) > 0.0};
	auto const rollb{same ? B.roll : -B.roll};
	if (auto const gradeb{same ? B.grade : -B.grade}; std::abs(std::sin(A.roll) - std::sin(rollb)) * 1500.0 > 1.0 || std::abs(A.grade - gradeb) > 0.0005)
		return false;
	// the level of B in the plane of A, or of A in the one of B: the one which goes up
	auto const up{plane_of(A).at(glm::dvec2{B.point.x, B.point.z}) - B.point.y};
	Moved = up >= 0.0 ? 1 : 0;
	Raise = std::abs(up);
	return true;
}

double allowed_cant(double const Angle, double const Grade, bool const Narrow)
{
	auto const limit{Narrow ? narrow_cross_slope_limit : cross_slope_limit};
	auto const angle{glm::radians(std::clamp(Angle, 1.0, 90.0))};
	// the slope of the rails across the track, rise over run, the cant over 1500 mm between the rail axes along the slope
	auto const slope{std::max(0.0, limit - std::abs(Grade * std::cos(angle))) / std::sin(angle)};
	return std::floor(1500.0 * std::sin(std::atan(slope)) + 1e-6);
}

std::vector<kept_part> kept_parts(std::vector<designed_piece> const &Pieces)
{
	double constexpr same{1e-6};
	std::map<std::size_t, std::vector<std::pair<double, double>>> taken;
	for (auto const &piece : Pieces)
		taken[piece.source].emplace_back(piece.from, piece.to);
	std::vector<kept_part> result;
	for (auto &[source, parts] : taken)
	{
		std::ranges::sort(parts);
		auto reached{0.0};
		for (auto const &[from, to] : parts)
		{
			if (from > reached + same)
				result.emplace_back(source, reached, from);
			reached = std::max(reached, to);
		}
		if (reached < 1.0 - same)
			result.emplace_back(source, reached, 1.0);
	}
	return result;
}

namespace
{

// a stretch of the road laid anew: the decks within 60 m of each other, with the approaches on either side
struct DeckStretch
{
	double from{0.0};
	double to{0.0};
	std::vector<std::size_t> decks;
};

// a part of the road between two distances along it; none of it while the end lies before the start
struct RoadRange
{
	double from{std::numeric_limits<double>::max()};
	double to{-1.0};
	bool empty() const
	{
		return to < from;
	}
	void add(double const Station)
	{
		from = std::min(from, Station);
		to = std::max(to, Station);
	}
};

// two tracks side by side: nearly parallel, the field sides of their heads apart
bool sideBySide(rail_track const &A, rail_track const &B)
{
	if (std::abs(glm::dot(A.along, B.along)) < std::cos(glm::radians(10.0)))
		return false;
	double along{0.0};
	double across{0.0};
	road_crossing::track_frame(A, plan(B.point), along, across);
	return false == (std::abs(across) - road_crossing::band(A) - road_crossing::band(B) < 0.05);
}

// the middle of the corners of a panel
glm::dvec2 middleOf(panel const &Panel)
{
	glm::dvec2 middle{0.0};
	for (auto const &corner : Panel.outline)
		middle += corner;
	return middle / static_cast<double>(Panel.outline.size());
}

// false for something standing on the road higher than a slab, or lying under it
bool isSlabAt(panel const &Panel, double const Height)
{
	return false == (Panel.top > Height + 0.3 || Panel.top < Height - 0.02);
}

// the left edge of the road and the right one at a distance along it
std::pair<glm::dvec2, glm::dvec2> edgesAt(road_line const &Line, double const Station)
{
	auto const centre{plan(Line.point(Station))};
	auto const left{left_of(Line.along(Station)) * Line.halfwidth(Station)};
	return {centre + left, centre - left};
}

// the part of the road between two distances along it whose cross-section reaches the panel, by steps of 2 cm
void addUnder(RoadRange &Under, road_line const &Line, panel const &Panel, double const From, double const To)
{
	for (auto const station : stepped(From, To, 0.02))
	{
		if (auto const [left, right]{edgesAt(Line, station)}; touches(Panel.outline, right, left))
			Under.add(station);
	}
}

// the road on a deck: its height, its slope along it and its roll, degrees
double heightOn(road_line const &Line, deck const &Deck, double const Station)
{
	return Deck.plane.at(plan(Line.point(Station)));
}

double slopeOn(road_line const &Line, deck const &Deck, double const Station)
{
	return glm::dot(Deck.plane.gradient, Line.along(Station));
}

double rollOn(road_line const &Line, deck const &Deck, double const Station)
{
	return degrees(std::atan(glm::dot(Deck.plane.gradient, left_of(Line.along(Station)))));
}

// how far from the edge of the deck an approach keeps its grade, the rest of it leading into the road as it was
double heldLength(double const Length)
{
	return Length >= approach_length + 5.0 ? approach_length : std::max(ease + 0.5, Length * 2.0 / 3.0);
}

// zones reaching into each other made one
void mergeZones(std::vector<std::pair<double, double>> &Zones)
{
	std::ranges::sort(Zones);
	for (std::size_t i = 0; i + 1 < Zones.size();)
	{
		if (Zones[i + 1].first > Zones[i].second)
		{
			++i;
			continue;
		}
		Zones[i].second = std::max(Zones[i].second, Zones[i + 1].second);
		Zones.erase(Zones.begin() + static_cast<std::ptrdiff_t>(i) + 1);
	}
}

// an end of a zone onto a station near it, so no sliver is left beside it
double ontoStation(double End, std::vector<double> const &Stations)
{
	for (auto const station : Stations)
	{
		if (std::abs(station - End) < 0.25)
			End = station;
	}
	return End;
}

// the stretch between two stations split evenly, no part longer than given, both of its ends put in
void addEvenly(std::vector<double> &Stations, double const From, double const To, double const Longest)
{
	auto const span{To - From};
	auto const count{std::max(1, static_cast<int>(std::ceil(span / Longest - 1e-6)))};
	for (int j = 0; j <= count; ++j)
		Stations.push_back(From + span * j / count);
}

// the stations of a zone made anew: the breaks there kept, the stretches between them split evenly into pieces of half a metre at most
void splitZone(std::vector<double> &Stations, std::vector<double> const &Breaks, std::pair<double, double> const &Zone)
{
	auto const from{ontoStation(Zone.first, Stations)};
	auto const to{ontoStation(Zone.second, Stations)};
	auto const inside = [from, to](double const Station) { return Station > from + 1e-9 && Station < to - 1e-9; };
	std::vector fixed{from, to};
	std::ranges::copy_if(Breaks, std::back_inserter(fixed), inside);
	std::ranges::sort(fixed);
	std::erase_if(Stations, [&inside, &Breaks](double const Station) {
		return inside(Station) && std::ranges::none_of(Breaks, [Station](double const Break) { return std::abs(Break - Station) < 1e-9; });
	});
	for (std::size_t k = 0; k + 1 < fixed.size(); ++k)
		addEvenly(Stations, fixed[k], fixed[k + 1], 0.5);
}

// sorted, those nearer than given to the one before them left out
void sortApart(std::vector<double> &Stations, double const Apart)
{
	std::ranges::sort(Stations);
	auto const rest{std::ranges::unique(Stations, [Apart](double const A, double const B) { return B - A < Apart; })};
	Stations.erase(rest.begin(), rest.end());
}

// the road over the tracks worked out step by step (design()): the decks over the tracks, the stretches laid anew with their approaches,
// the pieces they're made of, and what's against the regulation
class CrossingDesign
{
  public:
	// at least one piece of the road is given
	explicit CrossingDesign(design_input const &Input) : m_input{Input}, m_line{Input.pieces}, m_total{m_line.length()}, m_crossings{crossing_stations(Input)}
	{
		m_result.crossed_tracks = Input.tracks;
	}
	design_result make();

  private:
	// the decks
	bool addDeck(std::size_t Index);
	bool findDecks();
	bool sharedPlane(deck const &A, deck const &B) const;
	void mergeDecks();
	double edgeStation(rail_track const &Track, double From, double Direction) const;
	void faceDecks();
	void coverPanel(deck &Deck, panel const &Panel) const;
	void settleDecks();
	double snapped(double Station, double Reach) const;
	// the stretches and the heights along them
	void findStretches();
	double gradePast(double End, int Outward) const;
	void addApproachPart(double Edge, int Outward, hermite const &Part);
	void addApproach(deck const &Deck, double Edge, double End, int Outward);
	void addBetween(deck const &Here, deck const &Next);
	void findSections();
	double heightIn(section const &Section, double Station) const;
	section const &sectionAt(double Station) const;
	double heightAt(double Station) const;
	double slopeAt(double Station) const;
	std::optional<double> rollIn(DeckStretch const &Stretch, double Station) const;
	double rollAt(double Station) const;
	bool isLyingOnRoad(panel const &Panel) const;
	// the pieces
	std::vector<double> findBreaks() const;
	void addZone(std::vector<std::pair<double, double>> &Zones, deck const &Deck, double Station) const;
	std::vector<double> findStations() const;
	void setHeights(segment_data &Axis, section const &Section, double From, double To) const;
	void layPiece(double From, double To);
	// the regulation
	void measureGrades();
	void measureBreaks();
	bool isRefused();
	void summarize();

	design_input const &m_input;
	road_line m_line;
	double m_total;
	std::vector<double> m_crossings; // where the road crosses each track, -1 where it doesn't
	std::vector<deck> m_decks;
	// the joints of the pieces of the road: an edge or an end near one goes to it, so a stretch laid again comes out as the pieces it's made
	// of already, and nothing is laid anew for a difference of a few millimetres
	std::vector<double> m_joints;
	std::vector<DeckStretch> m_stretches;
	std::vector<section> m_sections;
	std::vector<std::pair<double, double>> m_extents;
	bool m_cramped{false}; // an approach to the end of the road which can't be within the grade the approaches may have
	design_result m_result;
};

design_result CrossingDesign::make()
{
	if (false == findDecks())
		return m_result;
	mergeDecks();
	faceDecks();
	settleDecks();
	findStretches();
	findSections();
	// the crossing panels lying on the decks: the road isn't lowered under them, it leaves its surface out under a panel as it makes its
	// geometry (road_crossing::covers), so its lanes stay at the top of the panel. They're counted
	m_result.panels = static_cast<int>(std::ranges::count_if(m_input.panels, [this](panel const &Panel) { return isLyingOnRoad(Panel); }));
	auto const stations{findStations()};
	for (std::size_t i = 0; i + 1 < stations.size(); ++i)
		layPiece(stations[i], stations[i + 1]);
	measureGrades();
	measureBreaks();
	if (false == isRefused())
		summarize();
	return m_result;
}

// the deck over a track the road crosses: the stretch of the road whose cross-section reaches the rails and their gaps, with the
// sleepers. False where no crossing is made there at all, the reason told
bool CrossingDesign::addDeck(std::size_t const Index)
{
	auto const &track{m_input.tracks[Index]};
	auto const crossing{m_crossings[Index]};
	if (track.turnout)
	{
		m_result.reason = "a level crossing isn't made within the length of a turnout (Dz.U. 2025 poz. 1105, § 34): the road stays as it is";
		return false;
	}
	auto const angle{std::acos(std::clamp(std::abs(glm::dot(m_line.along(crossing), track.along)), 0.0, 1.0))};
	if (angle < glm::radians(15.0))
	{
		m_result.reason = "the road runs along the track rather than across it: the road stays as it is";
		return false;
	}
	m_result.angle = std::min(m_result.angle, degrees(angle));
	// no crossing on a cant ramp
	if (m_input.limits && track.ramp)
		m_result.on_ramp.push_back(Index);
	// the cant a crossing allows there: the road isn't laid over a track canted more
	if (auto const allowed{allowed_cant(degrees(angle), track.grade, m_input.narrow)}; m_input.limits && std::abs(track.cant()) > allowed + 0.5)
		m_result.over.emplace_back(Index, std::abs(track.cant()), allowed, degrees(angle));
	auto const reachout{0.5 * track.gauge + track.head + deck_margin};
	auto const covers = [this, &track, reachout](double const Station) {
		auto const [left, right]{edgesAt(m_line, Station)};
		auto const a{glm::dot(left - plan(track.point), track.right())};
		auto const b{glm::dot(right - plan(track.point), track.right())};
		return std::min(a, b) <= reachout && std::max(a, b) >= -reachout;
	};
	deck stretch;
	auto const step{0.02};
	stretch.from = crossing;
	stretch.to = crossing;
	while (stretch.from - step >= 0.0 && covers(stretch.from - step))
		stretch.from -= step;
	while (stretch.to + step <= m_total && covers(stretch.to + step))
		stretch.to += step;
	stretch.from = std::max(0.0, stretch.from - step);
	stretch.to = std::min(m_total, stretch.to + step);
	stretch.plane = plane_of(track);
	stretch.tracks = {Index};
	m_decks.push_back(stretch);
	return true;
}

// false where the road can't be laid over the tracks, the reason told
bool CrossingDesign::findDecks()
{
	for (std::size_t k = 0; k < m_input.tracks.size(); ++k)
	{
		if (m_crossings[k] >= 0.0 && false == addDeck(k))
			return false;
	}
	if (m_decks.empty())
		m_result.reason = "no rails cross the road";
	else if (false == m_result.on_ramp.empty())
		m_result.reason = "a level crossing isn't made on a cant ramp (Dz.U. 2025 poz. 1105, § 31 ust. 3): move the crossing off the ramp";
	else if (false == m_result.over.empty())
		m_result.reason = "the cant of a track is more than a level crossing allows";
	else
	{
		std::ranges::sort(m_decks, {}, &deck::from);
		return true;
	}
	return false;
}

// decks reaching into each other share a plane; not the ones of two tracks side by side, crossed at a skew
bool CrossingDesign::sharedPlane(deck const &A, deck const &B) const
{
	if (B.from > A.to + 0.5)
		return false;
	return std::ranges::any_of(A.tracks, [this, &B](std::size_t const Own) {
		return std::ranges::any_of(B.tracks, [this, Own](std::size_t const Other) { return false == sideBySide(m_input.tracks[Own], m_input.tracks[Other]); });
	});
}

// decks reaching into each other share a plane, the one fit the best to the heads of all their rails; not the ones of two tracks
// side by side, crossed at a skew, which keep a plane each, the road between them straight from the one to the other
void CrossingDesign::mergeDecks()
{
	for (std::size_t i = 0; i + 1 < m_decks.size();)
	{
		auto &here{m_decks[i]};
		auto const &next{m_decks[i + 1]};
		if (false == sharedPlane(here, next))
		{
			++i;
			continue;
		}
		here.to = std::max(here.to, next.to);
		here.tracks.insert(here.tracks.end(), next.tracks.begin(), next.tracks.end());
		m_decks.erase(m_decks.begin() + static_cast<std::ptrdiff_t>(i) + 1);
		std::vector<rail_track> tracks;
		for (auto const k : here.tracks)
			tracks.push_back(m_input.tracks[k]);
		here.plane = common_plane(tracks, here.mismatch);
		m_result.mismatch = std::max(m_result.mismatch, here.mismatch);
	}
}

// where the axis of the road, going the Direction from the axis of the track, passes the field side of the heads
double CrossingDesign::edgeStation(rail_track const &Track, double const From, double const Direction) const
{
	auto const beyond = [this, &Track](double const Station) {
		double along{0.0};
		double across{0.0};
		road_crossing::track_frame(Track, plan(m_line.point(Station)), along, across);
		return std::abs(across) > road_crossing::band(Track);
	};
	// the last station over the heads, the first past them
	auto over{From};
	auto past{From};
	while (std::abs(past - From) < 30.0 && past > 0.0 && past < m_total && false == beyond(past))
	{
		over = past;
		past = std::clamp(past + Direction * 0.01, 0.0, m_total);
	}
	for (int i = 0; i < 40; ++i)
	{
		auto const middle{0.5 * (over + past)};
		if (beyond(middle))
			past = middle;
		else
			over = middle;
	}
	return past;
}

// two tracks side by side, each in its own plane, facing each other across the road (facing()): between them the road goes straight
// from the field side of the head of the one to the head of the other, with no hump and no curve between the outer rails (Dz.U. 2025
// poz. 1105, § 30 ust. 3), and the outer panels lying between them are bent onto that line (outer_slope). Along the axis the decks end
// where it passes the field side of the heads; at a skew the pieces of the road, which meet along lines square to it, can't bend
// along the heads across its width, and the road lays its geometry and its lanes onto the surface of the crossing itself
// (road_crossing::crossing_surface)
void CrossingDesign::faceDecks()
{
	for (std::size_t i = 0; i + 1 < m_decks.size(); ++i)
	{
		auto &here{m_decks[i]};
		auto &next{m_decks[i + 1]};
		if (here.tracks.size() != 1 || next.tracks.size() != 1)
			continue;
		auto const ka{here.tracks.front()};
		auto const kb{next.tracks.front()};
		if (auto const middle{0.5 * (m_crossings[ka] + m_crossings[kb])};
		    false == facing(m_input.tracks[ka], m_input.tracks[kb], m_line.along(middle), m_line.halfwidth(middle)))
			continue;
		here.to = edgeStation(m_input.tracks[ka], m_crossings[ka], 1.0);
		here.facing_to = true;
		next.from = edgeStation(m_input.tracks[kb], m_crossings[kb], -1.0);
		next.facing_from = true;
	}
}

// a crossing panel lying on the track of a deck: the deck reaches over all of it, so the road lies in the plane of the heads, which is
// the plane of the top of the panel, under the whole of its footprint, its edges and its cut corners too, and meets its edge at its
// top. The road leaves its surface out under the panel (road_crossing::covers), so it doesn't show through it either
void CrossingDesign::coverPanel(deck &Deck, panel const &Panel) const
{
	// a slab at the heads, not something standing on the road nor lying under it
	if (Panel.outline.size() < 3 || false == isSlabAt(Panel, Deck.plane.at(middleOf(Panel))))
		return;
	RoadRange under;
	addUnder(under, m_line, Panel, std::max(0.0, Deck.from - 5.0), std::min(m_total, Deck.to + 5.0));
	// the panel of this track: it reaches into the deck
	if (under.empty() || under.from > Deck.to + 0.5 || under.to < Deck.from - 0.5)
		return;
	// not on the side facing the next track: the panels there are bent onto the line between the two
	if (false == Deck.facing_from)
		Deck.from = std::min(Deck.from, std::max(0.0, under.from - 0.04));
	if (false == Deck.facing_to)
		Deck.to = std::max(Deck.to, std::min(m_total, under.to + 0.04));
}

// the decks over the panels lying on them, their edges onto the joints near them
void CrossingDesign::settleDecks()
{
	for (auto &entry : m_decks)
	{
		for (auto const &panel : m_input.panels)
			coverPanel(entry, panel);
	}
	for (std::size_t i = 0; i < m_line.count(); ++i)
		m_joints.push_back(m_line.start(i));
	m_joints.push_back(m_total);
	// an end facing the next track stays at the head, where the line to the other track starts and the panels bent onto it begin
	for (auto &entry : m_decks)
	{
		if (false == entry.facing_from)
			entry.from = snapped(entry.from, 0.05);
		if (false == entry.facing_to)
			entry.to = snapped(entry.to, 0.05);
	}
}

// the joint nearest to the distance along the road within the reach, the distance itself without one
double CrossingDesign::snapped(double const Station, double const Reach) const
{
	auto result{Station};
	auto nearest{Reach};
	for (auto const joint : m_joints)
	{
		if (std::abs(joint - Station) >= nearest)
			continue;
		nearest = std::abs(joint - Station);
		result = joint;
	}
	return result;
}

// the stretches laid anew: the decks within 60 m of each other are one, with the approaches on either side
void CrossingDesign::findStretches()
{
	for (std::size_t i = 0; i < m_decks.size(); ++i)
	{
		if (m_stretches.empty() || m_decks[i].from - m_decks[m_stretches.back().decks.back()].to > 2.0 * reach)
			m_stretches.emplace_back();
		m_stretches.back().decks.push_back(i);
	}
	// an end of the stretch within a metre of a joint goes to the joint: the stretch laid again a little longer or shorter (panels
	// laid on it, a deck reaching further) would leave a sliver of a piece past it otherwise, shorter than two ends of pieces may be
	// apart and still be two joints (editor_road), which breaks the road in two
	for (auto &part : m_stretches)
	{
		part.from = snapped(std::max(0.0, m_decks[part.decks.front()].from - reach), 1.0);
		part.to = snapped(std::min(m_total, m_decks[part.decks.back()].to + reach), 1.0);
		m_extents.emplace_back(part.from, part.to);
	}
}

// the grade of the road as it goes on past the end of an approach, taken from that side: the stretch laid again doesn't change it
double CrossingDesign::gradePast(double const End, int const Outward) const
{
	if (auto const outer{std::clamp(End + 0.1 * Outward, 0.0, m_total)}; std::abs(outer - End) > 1e-6)
		return (m_line.point(outer).y - m_line.point(End).y) / std::abs(outer - End);
	return m_line.grade(End) * Outward;
}

// a part of an approach, given in the distance outward from the edge of the deck, turned into the stations of the road
void CrossingDesign::addApproachPart(double const Edge, int const Outward, hermite const &Part)
{
	section entry;
	if (Outward > 0)
	{
		entry.from = Edge + Part.from;
		entry.to = Edge + Part.to;
		entry.curve = {entry.from, entry.to, Part.h0, Part.m0, Part.h1, Part.m1};
	}
	else
	{
		entry.from = Edge - Part.to;
		entry.to = Edge - Part.from;
		entry.curve = {entry.from, entry.to, Part.h1, -Part.m1, Part.h0, -Part.m0};
	}
	m_sections.push_back(entry);
}

// an approach: from the edge of the deck out to where the road goes on as it was. Outward: 1 past the last deck, -1 before the first
void CrossingDesign::addApproach(deck const &Deck, double const Edge, double const End, int const Outward)
{
	auto const length{std::abs(End - Edge)};
	if (length < 0.05)
		return;
	auto const hb{heightOn(m_line, Deck, Edge)};
	auto const gb{slopeOn(m_line, Deck, Edge) * Outward}; // rise going outwards
	auto const he{m_line.point(End).y};
	auto const ge{gradePast(End, Outward)};
	// the road ends within the reach of the approach: the approach goes on to its end, there's nothing past it to lead into. One
	// which would have to be steeper than the approaches may be to get there can't be laid
	auto const ends{length < approach_length + 5.0 && (End <= 1e-6 || End >= m_total - 1e-6)};
	if (ends && std::abs(he - hb - 0.5 * std::min(ease, 0.5 * length) * gb) > approach_grade * (length - 0.5 * std::min(ease, 0.5 * length)) + 1e-6)
		m_cramped = true;
	if (length < 3.0 * ease)
	{
		addApproachPart(Edge, Outward, {0.0, length, hb, gb, he, ends ? (he - hb) / length : ge});
		return;
	}
	// the grade which takes the road from the edge of the deck to the height at the end of the approach, the ease from the
	// slope of the deck counted in; no steeper than the approaches may be
	auto const needed{(he - hb - 0.5 * ease * gb) / (length - 0.5 * ease)};
	auto const ga{std::clamp(needed, -approach_grade, approach_grade)};
	auto const held{ends ? length : heldLength(length)};
	auto const h1{hb + ease * 0.5 * (gb + ga)};
	auto const h2{h1 + (held - ease) * ga};
	addApproachPart(Edge, Outward, {0.0, ease, hb, gb, h1, ga});
	addApproachPart(Edge, Outward, {ease, held, h1, ga, h2, ga});
	if (held < length - 1e-6)
		addApproachPart(Edge, Outward, {held, length, h2, ga, he, ge});
}

// the road between two decks of a stretch
void CrossingDesign::addBetween(deck const &Here, deck const &Next)
{
	section between;
	between.from = Here.to;
	between.to = Next.from;
	if (between.to - between.from <= 1e-3)
		return;
	auto const h0{heightOn(m_line, Here, Here.to)};
	auto const h1{heightOn(m_line, Next, Next.from)};
	if (Here.facing_to)
	{
		// straight from the one to the other
		auto const grade{(h1 - h0) / std::max(1e-6, Next.from - Here.to)};
		between.curve = {Here.to, Next.from, h0, grade, h1, grade};
	}
	else
		between.curve = {Here.to, Next.from, h0, slopeOn(m_line, Here, Here.to), h1, slopeOn(m_line, Next, Next.from)};
	m_sections.push_back(between);
}

void CrossingDesign::findSections()
{
	for (auto const &part : m_stretches)
	{
		auto const &first{m_decks[part.decks.front()]};
		auto const &last{m_decks[part.decks.back()]};
		addApproach(first, first.from, part.from, -1);
		for (auto const index : part.decks)
		{
			auto const &here{m_decks[index]};
			section entry;
			entry.from = here.from;
			entry.to = here.to;
			entry.deck = static_cast<int>(index);
			m_sections.push_back(entry);
			if (index != part.decks.back())
				addBetween(here, m_decks[index + 1]);
		}
		addApproach(last, last.to, part.to, 1);
	}
	std::ranges::sort(m_sections, {}, &section::from);
}

double CrossingDesign::heightIn(section const &Section, double const Station) const
{
	return Section.deck >= 0 ? heightOn(m_line, m_decks[Section.deck], Station) : Section.curve.height(Station);
}

section const &CrossingDesign::sectionAt(double const Station) const
{
	auto const found{std::ranges::find_if(m_sections, [Station](section const &Entry) { return Station >= Entry.from - 1e-9 && Station <= Entry.to + 1e-9; })};
	return found != m_sections.end() ? *found : m_sections.front();
}

double CrossingDesign::heightAt(double const Station) const
{
	return heightIn(sectionAt(Station), Station);
}

double CrossingDesign::slopeAt(double const Station) const
{
	auto const &entry{sectionAt(Station)};
	return entry.deck >= 0 ? slopeOn(m_line, m_decks[entry.deck], Station) : entry.curve.slope(Station);
}

// the roll between the decks and on the approaches of a stretch, led evenly from one end to the other; none out of them
std::optional<double> CrossingDesign::rollIn(DeckStretch const &Stretch, double const Station) const
{
	if (Station < Stretch.from - 1e-9 || Station > Stretch.to + 1e-9)
		return std::nullopt;
	auto const led = [Station](double const From, double const To, double const Start, double const End) { return glm::mix(Start, End, (Station - From) / (To - From)); };
	auto const &first{m_decks[Stretch.decks.front()]};
	auto const &last{m_decks[Stretch.decks.back()]};
	if (Station <= first.from)
	{
		auto const roll{rollOn(m_line, first, first.from)};
		return first.from - Stretch.from > 0.0 ? led(Stretch.from, first.from, m_line.roll(Stretch.from), roll) : roll;
	}
	if (Station >= last.to)
	{
		auto const roll{rollOn(m_line, last, last.to)};
		return Stretch.to - last.to > 0.0 ? led(last.to, Stretch.to, roll, m_line.roll(Stretch.to)) : roll;
	}
	for (std::size_t i = 0; i + 1 < Stretch.decks.size(); ++i)
	{
		auto const &here{m_decks[Stretch.decks[i]]};
		auto const &next{m_decks[Stretch.decks[i + 1]]};
		if (Station < here.to || Station > next.from)
			continue;
		auto const roll{rollOn(m_line, here, here.to)};
		return next.from - here.to > 0.0 ? led(here.to, next.from, roll, rollOn(m_line, next, next.from)) : roll;
	}
	return std::nullopt;
}

// the roll: the one of the plane over a deck, between the decks and on the approaches led evenly from one end to the other
double CrossingDesign::rollAt(double const Station) const
{
	if (auto const &entry{sectionAt(Station)}; entry.deck >= 0)
		return rollOn(m_line, m_decks[entry.deck], Station);
	for (auto const &part : m_stretches)
	{
		if (auto const roll{rollIn(part, Station)}; roll.has_value())
			return *roll;
	}
	return m_line.roll(Station);
}

bool CrossingDesign::isLyingOnRoad(panel const &Panel) const
{
	if (Panel.outline.size() < 3)
		return false;
	RoadRange under;
	for (auto const &[from, to] : m_extents)
		addUnder(under, m_line, Panel, from, to);
	if (under.empty())
		return false;
	auto const middle{0.5 * (under.from + under.to)};
	section const *on{nullptr};
	for (auto const &entry : m_sections)
	{
		if (middle >= entry.from && middle <= entry.to)
			on = &entry;
	}
	// something standing on the road higher than a slab is no panel of it, nor is one under the road
	return isSlabAt(Panel, on == nullptr ? m_line.point(middle).y : heightIn(*on, middle));
}

// the breaks: the ends of the sections and the joints of the pieces of the road. One near a joint goes to the joint, so a stretch
// laid again comes out as the pieces it's made of already
std::vector<double> CrossingDesign::findBreaks() const
{
	std::vector<double> breaks;
	for (auto const &entry : m_sections)
	{
		breaks.push_back(entry.from);
		breaks.push_back(entry.to);
	}
	for (auto &station : breaks)
	{
		for (auto const joint : m_joints)
		{
			if (std::abs(station - joint) < 0.05)
				station = joint;
		}
	}
	// the joints there are kept: a piece laid lies within one of the pieces it's laid on
	for (auto const &[from, to] : m_extents)
	{
		for (auto const joint : m_joints)
		{
			if (joint > from && joint < to)
				breaks.push_back(joint);
		}
	}
	sortApart(breaks, 0.05);
	return breaks;
}

// the zone of a deck around its end facing the next track, where the lanes pass the heads one after another
void CrossingDesign::addZone(std::vector<std::pair<double, double>> &Zones, deck const &Deck, double const Station) const
{
	auto const &track{m_input.tracks[Deck.tracks.front()]};
	auto const sine{std::max(0.2, std::abs(glm::dot(m_line.along(Station), track.right())))};
	if (auto const skew{m_line.halfwidth(Station) * std::sqrt(std::max(0.0, 1.0 - sine * sine)) / sine}; skew >= 0.05)
		Zones.emplace_back(std::max(0.0, Station - skew), std::min(m_total, Station + skew));
}

// the ends of the pieces laid: the breaks, no piece longer than 10 m between them
std::vector<double> CrossingDesign::findStations() const
{
	auto const breaks{findBreaks()};
	std::vector<double> stations;
	for (std::size_t i = 0; i < breaks.size(); ++i)
	{
		stations.push_back(breaks[i]);
		if (i + 1 == breaks.size())
			break;
		auto const span{breaks[i + 1] - breaks[i]};
		auto const count{static_cast<int>(std::ceil(span / 10.0 - 1e-6))};
		for (int j = 1; j < count; ++j)
			stations.push_back(breaks[i] + span * j / count);
	}
	// at a skew the lanes pass the field side of the heads facing the next track one after another across the width of the road: the
	// pieces there half a metre long at most, the lanes set onto the surface of the crossing at their ends (road_node::fit_lanes), so
	// between them they keep to it within millimetres. The breaks there kept, the stretches between them split evenly, no piece a sliver
	std::vector<std::pair<double, double>> zones;
	for (auto const &entry : m_decks)
	{
		if (entry.facing_from)
			addZone(zones, entry, entry.from);
		if (entry.facing_to)
			addZone(zones, entry, entry.to);
	}
	mergeZones(zones);
	for (auto const &zone : zones)
		splitZone(stations, breaks, zone);
	sortApart(stations, 1e-6);
	return stations;
}

// the heights of a piece laid between two distances along the road, put into its axis
void CrossingDesign::setHeights(segment_data &Axis, section const &Section, double const From, double const To) const
{
	auto &points{Axis.points};
	auto const flat{straight(Axis)};
	auto const controls{bezier(Axis)};
	auto const length{To - From};
	auto const h0{heightAt(From)};
	auto const h1{heightAt(To)};
	double y1{0.0};
	double y2{0.0};
	if (Section.deck >= 0)
	{
		// in the plane: the control points in it too, which keeps the whole curve in it
		auto const &plane{m_decks[Section.deck].plane};
		y1 = plane.at(plan(controls[1]));
		y2 = plane.at(plan(controls[2]));
	}
	else
	{
		y1 = h0 + slopeAt(From + 1e-6) * length / 3.0;
		y2 = h1 - slopeAt(To - 1e-6) * length / 3.0;
	}
	points[segment_data::point::start].y = h0;
	points[segment_data::point::end].y = h1;
	if (auto const linear{std::abs(y1 - glm::mix(h0, h1, 1.0 / 3.0)) < 1e-5 && std::abs(y2 - glm::mix(h0, h1, 2.0 / 3.0)) < 1e-5}; flat && linear)
		return;
	auto const p0{points[segment_data::point::start]};
	auto const p3{points[segment_data::point::end]};
	auto const c1{flat ? glm::mix(p0, p3, 1.0 / 3.0) : controls[1]};
	auto const c2{flat ? glm::mix(p0, p3, 2.0 / 3.0) : controls[2]};
	points[segment_data::point::control1] = glm::dvec3{c1.x, y1, c1.z} - p0;
	points[segment_data::point::control2] = glm::dvec3{c2.x, y2, c2.z} - p3;
}

// a piece between two stations next to each other, nothing out of the stretches laid anew
void CrossingDesign::layPiece(double const From, double const To)
{
	auto const middle{0.5 * (From + To)};
	if (To - From < 1e-3 || std::ranges::none_of(m_extents, [middle](auto const &Extent) { return middle >= Extent.first - 1e-9 && middle <= Extent.second + 1e-9; }))
		return;
	auto const source{m_line.piece_at(middle)};
	designed_piece piece;
	piece.source = source;
	piece.from = std::abs(From - m_line.start(source)) < 1e-6 ? 0.0 : m_line.parameter(source, From);
	piece.to = std::abs(To - m_line.end(source)) < 1e-6 ? 1.0 : m_line.parameter(source, To);
	piece.axis = subpath(m_line.axis(source), piece.from, piece.to);
	auto const &entry{sectionAt(middle)};
	piece.deck = entry.deck >= 0;
	setHeights(piece.axis, entry, From, To);
	piece.axis.rolls = {static_cast<float>(rollAt(From + 1e-6)), static_cast<float>(rollAt(To - 1e-6))};
	m_result.pieces.push_back(piece);
}

// the grades of the approaches and of the road over the tracks
void CrossingDesign::measureGrades()
{
	auto const measure = [this](double const From, double const To) {
		for (auto const station : stepped(From, To, 0.1))
			m_result.steepest = std::max(m_result.steepest, std::abs(slopeAt(station)));
	};
	for (auto const &part : m_stretches)
	{
		auto const &first{m_decks[part.decks.front()]};
		auto const &last{m_decks[part.decks.back()]};
		measure(std::max(part.from, first.from - approach_length), first.from - ease);
		measure(last.to + ease, std::min(part.to, last.to + approach_length));
		for (auto const index : part.decks)
			m_result.cross_slope = std::max(m_result.cross_slope, std::abs(slopeOn(m_line, m_decks[index], 0.5 * (m_decks[index].from + m_decks[index].to))));
	}
	m_result.steep_approach = m_result.steepest > approach_grade + 1e-4;
}

// the breaks of the grade line at the heads of the tracks facing each other: from the plane of the one onto the line to the other
void CrossingDesign::measureBreaks()
{
	for (std::size_t i = 0; i + 1 < m_decks.size(); ++i)
	{
		auto const &here{m_decks[i]};
		auto const &next{m_decks[i + 1]};
		if (false == here.facing_to)
			continue;
		auto const run{next.from - here.to};
		auto const grade{run > 1e-6 ? (heightOn(m_line, next, next.from) - heightOn(m_line, here, here.to)) / run : 0.0};
		auto const value{std::max(std::abs(grade - slopeOn(m_line, here, here.to)), std::abs(slopeOn(m_line, next, next.from) - grade))};
		m_result.breaks.emplace_back(here.tracks.front(), next.tracks.front(), value);
		m_result.largest_break = std::max(m_result.largest_break, value);
	}
}

// true where the road as worked out can't be laid within the regulation, the reason told
bool CrossingDesign::isRefused()
{
	if (false == m_input.limits)
		return false;
	// the editor doesn't lay an approach steeper than the regulation allows: where the road around doesn't leave room for one within it
	// (it ends too near the rails, or too far off their height), the crossing is refused
	if (m_result.steep_approach || m_cramped)
	{
		m_result.reason = "the approach can't be kept within 3% over 20 m of the rails (Dz.U. 2025 poz. 1105, annex 5): the road ends too near the rails or too far off their height; lengthen it or bring it nearer the height of the rails";
		return true;
	}
	// over 5% the editor can't lay it: that takes the analysis of how the vehicles get over it (annex 5 pt 3)
	if (m_result.largest_break > break_limit + 1e-4)
	{
		m_result.reason = "the grade line of the road breaks at the heads of two tracks side by side by more than 5% (Dz.U. 2025 poz. 1105, annex 5 pt 3)";
		return true;
	}
	return false;
}

// what's told of the crossing laid
void CrossingDesign::summarize()
{
	m_result.steep_cross = m_result.cross_slope > (m_input.narrow ? narrow_cross_slope_limit : cross_slope_limit) + 1e-4;
	m_result.cant_low = std::numeric_limits<double>::max();
	for (std::size_t k = 0; k < m_input.tracks.size(); ++k)
	{
		if (m_crossings[k] < 0.0)
			continue;
		++m_result.tracks;
		m_result.cant = std::max(m_result.cant, std::abs(m_input.tracks[k].cant()));
		m_result.cant_low = std::min(m_result.cant_low, std::abs(m_input.tracks[k].cant()));
		m_result.crossed.push_back(k);
	}
	if (false == m_extents.empty())
	{
		m_result.from = m_extents.front().first;
		m_result.to = m_extents.back().second;
	}
	m_result.stretches = m_extents;
	m_result.starts = m_joints;
	m_result.valid = false == m_result.pieces.empty();
}

} // namespace

design_result design(design_input const &Input)
{
	if (Input.pieces.empty())
	{
		design_result result;
		result.crossed_tracks = Input.tracks;
		result.reason = "no road";
		return result;
	}
	return CrossingDesign{Input}.make();
}

bool surface_height(std::vector<designed_piece> const &Pieces, double const Halfwidth, glm::dvec2 const &Point, double &Height)
{
	auto best{std::numeric_limits<double>::max()};
	for (auto const &piece : Pieces)
	{
		auto const points{bezier(piece.axis)};
		// the nearest point of the axis in the plan, then the offset across it
		auto t{0.0};
		auto distance{std::numeric_limits<double>::max()};
		for (int i = 0; i <= 200; ++i)
		{
			auto const u{i / 200.0};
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
			if (span < 1e-12)
				break;
			t = std::clamp(t + glm::dot(Point - plan(bezier_point(points, t)), along) / span, 0.0, 1.0);
		}
		auto const axis{bezier_point(points, t)};
		auto const along{glm::normalize(plan(bezier_derivative(points, std::clamp(t, 1e-4, 1.0 - 1e-4))))};
		auto const offset{Point - plan(axis)};
		if (std::abs(glm::dot(offset, along)) > 1e-3 && t > 0.0 && t < 1.0)
			continue;
		if ((t <= 0.0 || t >= 1.0) && std::abs(glm::dot(offset, along)) > 1e-3)
			continue;
		auto const across{glm::dot(offset, left_of(along))};
		if (std::abs(across) > Halfwidth || std::abs(across) >= best)
			continue;
		best = std::abs(across);
		auto const roll{glm::radians(glm::mix(static_cast<double>(piece.axis.rolls[0]), static_cast<double>(piece.axis.rolls[1]), t))};
		Height = axis.y + across * std::tan(roll);
	}
	return best < std::numeric_limits<double>::max();
}

double axis_height(std::vector<designed_piece> const &Pieces, double const Station)
{
	double start{0.0};
	for (auto const &piece : Pieces)
	{
		auto const points{bezier(piece.axis)};
		std::vector stations(samples + 1, 0.0);
		for (int i = 1; i <= samples; ++i)
			stations[i] = stations[i - 1] + glm::length(plan(bezier_point(points, i / double(samples))) - plan(bezier_point(points, (i - 1) / double(samples))));
		if (Station <= start + stations.back() || &piece == &Pieces.back())
		{
			auto const local{std::clamp(Station - start, 0.0, stations.back())};
			auto const index{std::max<std::ptrdiff_t>(1, std::distance(stations.begin(), std::ranges::upper_bound(stations, local)))};
			auto const i{std::min<std::ptrdiff_t>(index, samples)};
			auto const span{stations[i] - stations[i - 1]};
			auto const t{(i - 1 + (span > 0.0 ? (local - stations[i - 1]) / span : 0.0)) / samples};
			return bezier_point(points, t).y;
		}
		start += stations.back();
	}
	return 0.0;
}

double axis_grade(std::vector<designed_piece> const &Pieces, double const Station)
{
	auto const step{0.02};
	return (axis_height(Pieces, Station + step) - axis_height(Pieces, Station - step)) / (2.0 * step);
}

} // namespace level_crossing
