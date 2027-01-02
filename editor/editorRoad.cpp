/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "editor/editorRoad.hpp"
#include "editor/editorFormat.hpp"
#include "editor/editorRingRoom.hpp"

#include "editor/editorTrack.hpp"
#include "world/Track.h"
#include "world/TrackRails.h"
#include "model/AnimModel.h"
#include "world/Sweep.h"
#include "model/Model3d.h"
#include "rendering/renderer.h"
#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/type_ptr.hpp>
#include "scene/scene.h"
#include "scene/scenelayers.h"
#include "simulation/simulation.h"
#include "utilities/utilities.h"
#include "utilities/translation.h"
#include "editor/editorRoadLimits.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <format>
#include <functional>
#include <iterator>
#include <utility>

namespace
{

double const kSamePoint{road_node::joint}; // ends of two pieces this close are taken for joined
double const kPieceLength{50.0}; // longest piece the planner makes
double const kPieceTurn{glm::radians(30.0)}; // largest turn of a single piece
// the shortest road, the tightest bend and the sharpest angle between roads go by what the road is made of: road_limits_for()
double const kCornerRoom{4.0}; // length of an arm of a junction past the point where its edge meets the edge of the next one, taken by the rounded corner
// length of the arm of a road made of something else than the junction, past the edge of the road it leaves: a dirt road
// meets an asphalt one right at its edge, with only a short apron of asphalt, and the other way round
double const kSurfaceChangeRoom{0.5};
double const kWidestCorner{glm::radians(120.0)}; // arms further apart than this don't have to make room for each other
double const kTransitionLength{30.0}; // length of the road taken by a change of its lanes

void add_unique(std::vector<road_node *> &Roads, road_node *Road)
{
	if (Road != nullptr && std::ranges::find(Roads, Road) == Roads.end())
		Roads.emplace_back(Road);
}

glm::dvec3 axis_end(road_node::state const &State, bool const Atend)
{
	return State.axis.points[Atend ? segment_data::point::end : segment_data::point::start];
}

// roads other than the specified one, with an end at specified point
std::vector<road_node *> roads_at(glm::dvec3 const &Point, road_node const *Exclude);

// the pieces joined at the point: the ones with an end right at it where there are such (a piece shorter than the distance two ends
// may be apart and still be one joint has its other end close by too), otherwise the ones with an end close to it
std::vector<road_node *> joined_at(glm::dvec3 const &Point, road_node const *Exclude)
{
	auto result{roads_at(Point, Exclude)};
	std::vector<road_node *> exact;
	for (auto *road : result)
		for (auto const atend : {false, true})
			if (glm::distance(axis_end(road->definition(), atend), Point) < 0.001)
			{
				exact.push_back(road);
				break;
			}
	return exact.empty() ? result : exact;
}

std::vector<road_node *> roads_at(glm::dvec3 const &Point, road_node const *Exclude)
{
	std::vector<road_node *> result;
	for (auto *road : simulation::Roads.sequence())
	{
		if (road == nullptr || road == Exclude || road->m_editorremoved)
			continue;
		for (auto const atend : {false, true})
		{
			if (glm::distance(axis_end(road->definition(), atend), Point) < kSamePoint)
			{
				result.emplace_back(road);
				break;
			}
		}
	}
	return result;
}

// junctions with an arm at specified point
std::vector<junction_node *> junctions_at(glm::dvec3 const &Point)
{
	std::vector<junction_node *> result;
	for (auto *junction : simulation::Junctions.sequence())
	{
		if (junction == nullptr || junction->m_editorremoved)
			continue;
		for (auto const &arm : junction->definition().arms)
		{
			if (glm::distance(arm.position, Point) < kSamePoint)
			{
				result.emplace_back(junction);
				break;
			}
		}
	}
	return result;
}

void add_unique(std::vector<junction_node *> &Junctions, junction_node *Junction)
{
	if (Junction != nullptr && std::ranges::find(Junctions, Junction) == Junctions.end())
		Junctions.emplace_back(Junction);
}

// part of a path between two values of its curve parameter
segment_data subpath(segment_data const &Path, double const From, double const To)
{
	segment_data part{Path};
	auto const &p0{Path.points[segment_data::point::start]};
	auto const &p3{Path.points[segment_data::point::end]};
	part.rolls = {static_cast<float>(Path.rolls[0] + (Path.rolls[1] - Path.rolls[0]) * From), static_cast<float>(Path.rolls[0] + (Path.rolls[1] - Path.rolls[0]) * To)};
	if (Path.points[segment_data::point::control1] == glm::dvec3{0.0} && Path.points[segment_data::point::control2] == glm::dvec3{0.0})
	{
		part.points[segment_data::point::start] = glm::mix(p0, p3, From);
		part.points[segment_data::point::end] = glm::mix(p0, p3, To);
		return part;
	}
	auto const p1{p0 + Path.points[segment_data::point::control1]};
	auto const p2{p3 + Path.points[segment_data::point::control2]};
	auto const point = [&](double const T) {
		auto const u{1.0 - T};
		return u * u * u * p0 + 3.0 * u * u * T * p1 + 3.0 * u * T * T * p2 + T * T * T * p3;
	};
	auto const derivative = [&](double const T) {
		auto const u{1.0 - T};
		return 3.0 * u * u * (p1 - p0) + 6.0 * u * T * (p2 - p1) + 3.0 * T * T * (p3 - p2);
	};
	// a part of a cubic curve is a cubic curve, with the tangents scaled to the part of the parameter range it takes
	part.points[segment_data::point::start] = point(From);
	part.points[segment_data::point::end] = point(To);
	part.points[segment_data::point::control1] = derivative(From) * ((To - From) / 3.0);
	part.points[segment_data::point::control2] = derivative(To) * (-(To - From) / 3.0);
	return part;
}

// true if there's a vehicle on any of the paths turning the traffic back at the loose ends of the road
bool turning(road_node const &Road)
{
	return std::ranges::any_of(Road.turns(), [](TTrack const *Turn) { return Turn != nullptr && false == Turn->Dynamics.empty(); });
}

// the same for any of the roads at the arms of the junction
bool turningAtArms(junction_node::state const &Junction)
{
	return std::ranges::any_of(Junction.arms, [](junction_node::arm_data const &Arm) {
		return std::ranges::any_of(roads_at(Arm.position, nullptr), [](road_node const *Road) { return turning(*Road); });
	});
}

std::vector<double> stations(road_node::state const &State);
double station_at(std::vector<double> const &Stations, double const T);

// the barriers of a part of a piece, between two values of the curve parameter of its axis
std::vector<road_barrier::entry> barriers_of_part(road_node::state const &State, double const From, double const To)
{
	if (State.barriers.empty())
		return {};
	auto const lengths{stations(State)};
	return road_barrier::part(State.barriers, lengths.back(), station_at(lengths, From), station_at(lengths, To));
}

// the bays for the buses of a part of a piece, the same way
std::vector<road_busbay::entry> busbays_of_part(road_node::state const &State, double const From, double const To)
{
	if (State.busbays.empty())
		return {};
	auto const lengths{stations(State)};
	return road_busbay::part(State.busbays, lengths.back(), station_at(lengths, From), station_at(lengths, To));
}

// and the bridges
std::vector<road_bridge::entry> bridges_of_part(road_node::state const &State, double const From, double const To)
{
	if (State.bridges.empty())
		return {};
	auto const lengths{stations(State)};
	return road_bridge::part(State.bridges, lengths.back(), station_at(lengths, From), station_at(lengths, To));
}

// definition of a part of a piece, between two values of the curve parameter of its axis
road_node::state part(road_node::state const &State, double const From, double const To)
{
	auto result{State};
	result.barriers = barriers_of_part(State, From, To);
	result.busbays = busbays_of_part(State, From, To);
	result.bridges = bridges_of_part(State, From, To);
	result.axis = subpath(State.axis, From, To);
	result.taper = {static_cast<float>(State.scale(From)), static_cast<float>(State.scale(To))};
	if (State.divided())
		result.median.width = {static_cast<float>(State.median_width(From)), static_cast<float>(State.median_width(To))};
	// an island is rounded at the ends of the piece, not where the piece is cut
	result.median.round = {From <= 0.0 ? State.median.round[0] : 0.f, To >= 1.0 ? State.median.round[1] : 0.f};
	// and it's at its ends a piece is short of lanes
	if (From > 0.0)
		result.missing[0] = {0, 0};
	if (To < 1.0)
		result.missing[1] = {0, 0};
	for (std::size_t side = 0; side < result.banks.size(); ++side)
	{
		auto const &bank{State.banks[side]};
		result.banks[side].width = {glm::mix(bank.width[0], bank.width[1], static_cast<float>(From)), glm::mix(bank.width[0], bank.width[1], static_cast<float>(To))};
		result.banks[side].drop = {glm::mix(bank.drop[0], bank.drop[1], static_cast<float>(From)), glm::mix(bank.drop[0], bank.drop[1], static_cast<float>(To))};
	}
	return result;
}

// points of an end of a road something can be joined to: the end of its axis, and where it keeps its two directions apart,
// the middle of each of its roadways
std::vector<glm::dvec3> end_points(road_node::state const &State, bool const Atend)
{
	std::vector result{axis_end(State, Atend)};
	auto const t{Atend ? 1.0 : 0.0};
	auto const gap{State.median_width(t)};
	if (gap <= 0.0)
		return result;
	auto const tangent{State.tangent(t)};
	glm::dvec3 left{tangent.z, 0.0, -tangent.x};
	if (glm::length(left) < 1e-9)
		return result;
	left = glm::normalize(left);
	auto const halfwidth{0.5 * State.width(Atend ? 1 : 0)};
	auto const divide{State.divide(Atend ? 1 : 0)};
	// lanes going against the axis are on its left
	result.emplace_back(result.front() + left * (0.5 * (halfwidth + divide) * State.scale(t) + 0.5 * gap));
	result.emplace_back(result.front() + left * (0.5 * (divide - halfwidth) * State.scale(t) - 0.5 * gap));
	return result;
}

// points of a path as a bezier curve, and a point of that curve. unlike the methods of a road definition
// these don't measure the whole axis for each call, which matters for what's done every frame
std::array<glm::dvec3, 4> curve_points(segment_data const &Path)
{
	auto const &p0{Path.points[segment_data::point::start]};
	auto const &p3{Path.points[segment_data::point::end]};
	if (Path.points[segment_data::point::control1] == glm::dvec3{0.0} && Path.points[segment_data::point::control2] == glm::dvec3{0.0})
		return {p0, p0 + (p3 - p0) / 3.0, p3 - (p3 - p0) / 3.0, p3};
	return {p0, p0 + Path.points[segment_data::point::control1], p3 + Path.points[segment_data::point::control2], p3};
}

glm::dvec3 curve_point(std::array<glm::dvec3, 4> const &Points, double const T)
{
	auto const u{1.0 - T};
	return u * u * u * Points[0] + 3.0 * u * u * T * Points[1] + 3.0 * u * T * T * Points[2] + T * T * T * Points[3];
}

int const kStations{64};

// distances along a path for evenly spaced values of its curve parameter
std::vector<double> stations(road_node::state const &State)
{
	std::vector result(kStations + 1, 0.0);
	auto const points{curve_points(State.axis)};
	auto previous{points[0]};
	for (int i = 1; i <= kStations; ++i)
	{
		auto const current{curve_point(points, static_cast<double>(i) / kStations)};
		result[i] = result[i - 1] + glm::distance(previous, current);
		previous = current;
	}
	return result;
}

// adds to a record what a piece or a junction is like, ahead of changing it. the first entry stays, as it's what taking the lot back has to end with
void remember(editor_road::record &Record, road_node *Road)
{
	if (std::ranges::none_of(Record.roads, [Road](std::pair<road_node *, road_node::state> const &Entry) { return Entry.first == Road; }))
		Record.roads.emplace_back(Road, Road->definition());
}

void remember(editor_road::record &Record, junction_node *Junction)
{
	if (std::ranges::none_of(Record.junctions, [Junction](std::pair<junction_node *, junction_node::state> const &Entry) { return Entry.first == Junction; }))
		Record.junctions.emplace_back(Junction, Junction->definition());
}

// distance along a path for specified value of its curve parameter, and the other way around
double station_at(std::vector<double> const &Stations, double const T)
{
	auto const position{std::clamp(T, 0.0, 1.0) * kStations};
	auto const index{std::min(kStations - 1, static_cast<int>(position))};
	return glm::mix(Stations[index], Stations[index + 1], position - index);
}

double parameter_at(std::vector<double> const &Stations, double const Station)
{
	if (Station <= 0.0)
		return 0.0;
	if (Station >= Stations.back())
		return 1.0;
	auto const index{static_cast<int>(std::distance(Stations.begin(), std::ranges::upper_bound(Stations, Station)))};
	auto const span{Stations[index] - Stations[index - 1]};
	return (index - 1 + (span > 0.0 ? (Station - Stations[index - 1]) / span : 0.0)) / kStations;
}

// direction seen from above
glm::dvec2 planar(glm::dvec3 const &Direction)
{
	glm::dvec2 const result{Direction.x, Direction.z};
	return glm::length(result) > 1e-9 ? glm::normalize(result) : glm::dvec2{0.0, 1.0};
}

// where a junction made in the middle of a road ends on one of its sides
struct road_cut
{
	road_node *road{nullptr};
	double t{0.0};
	bool keepstart{false}; // what stays of the piece: from its start up to the cut, or from the cut to its end
};

// value of the curve parameter Remaining further along a piece than From, which lies at the distance Here; From with nothing left to go
double cutParameter(std::vector<double> const &Stations, double const From, double const Here, double const Remaining, bool const Forward)
{
	if (Remaining <= 0.0)
		return From;
	return parameter_at(Stations, Forward ? Here + Remaining : Here - Remaining);
}

// the piece which carries on the road past the end of specified one, on the way from Road. returns: nullptr if a junction can't
// take the road that far, with the reason in Error
road_node *nextPiece(road_node const &Road, road_node const *Piece, glm::dvec3 const &End, std::vector<road_node *> const &Consumed, std::string &Error)
{
	if (false == junctions_at(End).empty())
	{
		Error = "Too close to a junction";
		return nullptr;
	}
	auto const next{roads_at(End, Piece)};
	if (next.size() != 1)
	{
		Error = (next.empty() ? "Too close to the end of the road" : "Too close to a place where roads meet");
		return nullptr;
	}
	if (next.front() == &Road || std::ranges::find(Consumed, next.front()) != Consumed.end())
	{
		Error = "The road is too short for a junction";
		return nullptr;
	}
	return next.front();
}

// follows a road from a point of a piece for specified distance, to find where a junction made at that point ends.
// Consumed: receives the pieces past the first one which lie within the distance whole
bool follow(road_node &Road, double const T, bool const Forward, double const Distance, road_cut &Cut, std::vector<road_node *> &Consumed, std::string &Error)
{
	auto *piece{&Road};
	auto from{T};
	auto forward{Forward};
	auto remaining{Distance};
	for (int guard = 0; guard < 64; ++guard)
	{
		auto const &state{piece->definition()};
		auto const lengths{stations(state)};
		auto const here{station_at(lengths, from)};
		auto const available{forward ? lengths.back() - here : here};
		// what's left of a piece of a roundabout carries on round, so it can be shorter than a road of its own
		if (auto const shortest{state.roundabout ? editor_ring::shortest_piece : road_limits_for(state.surfacetype).shortest_road}; remaining <= 0.0 || available >= remaining + shortest)
		{
			// the cut is put here; with nothing left to go the piece is kept whole
			Cut.road = piece;
			Cut.t = cutParameter(lengths, from, here, remaining, forward);
			Cut.keepstart = (false == forward);
			if (state.changing() && Cut.t > 0.001 && Cut.t < 0.999)
			{
				// partway along such a piece the road has no whole number of lanes to make an arm for
				Error = "Too close to a place where the road changes its lanes";
				return false;
			}
			return true;
		}
		// the junction takes this piece up to its end, as what would be left of it is too short to be a road
		remaining = std::max(0.0, remaining - available);
		if (piece != &Road)
			Consumed.emplace_back(piece);
		auto const end{axis_end(state, forward)};
		piece = nextPiece(Road, piece, end, Consumed, Error);
		if (piece == nullptr)
			return false;
		forward = (glm::distance(axis_end(piece->definition(), false), end) < kSamePoint);
		from = (forward ? 0.0 : 1.0);
	}
	Error = "The road is cut into too many pieces here";
	return false;
}

// arm of a junction for the part of a road left on one side of it. returns: false if the lanes there differ in width
bool cut_arm(road_cut const &Cut, junction_node::arm_data &Arm)
{
	auto const &state{Cut.road->definition()};
	Arm.position = state.point(Cut.t);
	// the way out of the junction is the way the kept part of the piece goes from the cut
	Arm.direction = planar(state.tangent(Cut.t)) * (Cut.keepstart ? -1.0 : 1.0);
	// lanes heading for the cut lead into the junction. a piece which gains or loses lanes is only cut at one of its ends
	auto const end{Cut.t > 0.5 ? 1 : 0};
	Arm.incoming = state.lanes_at(end, Cut.keepstart);
	Arm.outgoing = state.lanes_at(end, false == Cut.keepstart);
	Arm.median = static_cast<float>(state.median_width(Cut.t));
	return editor_road::lane_width(state, Cut.t, Arm.width);
}

// how far from the centre of a junction the edges of two of its roads meet, measured along the first one.
// First, Second: a half of the width of each of the two roads, Angle: between the ways they leave
double edge_reach(double const First, double const Second, double const Angle)
{
	return (Second + First * std::cos(Angle)) / std::sin(Angle);
}

// the circle the axis of a piece bends along at specified value of its curve parameter, seen from above. returns: false if it's straight there
bool ring_circle(road_node::state const &State, double const T, glm::dvec2 &Centre, double &Radius)
{
	auto const points{curve_points(State.axis)};
	auto const u{1.0 - T};
	auto const first{3.0 * u * u * (points[1] - points[0]) + 6.0 * u * T * (points[2] - points[1]) + 3.0 * T * T * (points[3] - points[2])};
	auto const second{6.0 * u * (points[2] - 2.0 * points[1] + points[0]) + 6.0 * T * (points[3] - 2.0 * points[2] + points[1])};
	glm::dvec2 const velocity{first.x, first.z};
	auto const speed{glm::length(velocity)};
	if (speed < 1e-9)
		return false;
	auto const curvature{(velocity.x * second.z - velocity.y * second.x) / (speed * speed * speed)};
	if (std::abs(curvature) < 1e-5)
		return false;
	auto const point{curve_point(points, T)};
	auto const tangent{velocity / speed};
	Centre = glm::dvec2{point.x, point.z} + glm::dvec2{-tangent.y, tangent.x} / curvature;
	Radius = 1.0 / std::abs(curvature);
	return true;
}

// what a junction is made of, as far as laying it out goes: what the road it was dressed from is, the road at an arm with the
// junction's own surface; where no road has that surface, dirt if all of its roads are, paved otherwise
road_surface_type junction_surface(junction_node::state const &Junction)
{
	for (auto const &arm : Junction.arms)
		for (auto const *road : roads_at(arm.position, nullptr))
			if (road->definition().surface == Junction.surface)
				return road->definition().surfacetype;
	auto dirt{false};
	for (auto const &arm : Junction.arms)
	{
		for (auto const *road : roads_at(arm.position, nullptr))
		{
			if (road->definition().surfacetype != road_surface_type::dirt)
				return road_surface_type::paved;
			dirt = true;
		}
	}
	return dirt ? road_surface_type::dirt : road_surface_type::paved;
}

// the look of a junction goes after the road it's made on
void dress(junction_node::state &Junction, road_node::state const &Road)
{
	Junction.surface = Road.surface;
	Junction.texturelength = Road.texturelength;
	Junction.textureangle = Road.textureangle;
	Junction.markings = Road.markings;
	// one kind of side goes around the whole junction; the right side of the road is the one facing the corner a road leaves by
	Junction.side = (Road.sides[1].type != road_node::side_type::none ? Road.sides[1] : Road.sides[0]);
	Junction.kerbheight = Road.kerbheight;
	Junction.kerbs = (Road.kerbs[0] || Road.kerbs[1]);
	Junction.kerbwidth = Road.kerbwidth;
	Junction.kerbmaterial = Road.kerbmaterial;
	Junction.bankmaterial = Road.bankmaterial;
	Junction.median = Road.median.type;
	Junction.medianmaterial = Road.median.material;
	Junction.slope = Road.slope;
	Junction.friction = Road.friction;
	Junction.sounddistance = Road.sounddistance;
	Junction.quality = Road.quality;
	Junction.environment = Road.environment;
}

void retire(std::vector<TTrack *> const &Tracks)
{
	for (auto *track : Tracks)
		if (track != nullptr)
			editor_track::retire(*track);
}

// value of the curve parameter for the point of a curve nearest to specified point, seen from above
double nearest_on(std::array<glm::dvec3, 4> const &Points, glm::dvec3 const &Point)
{
	auto const distance = [&](double const T) {
		auto const position{curve_point(Points, T)};
		return glm::distance(glm::dvec2{position.x, position.z}, glm::dvec2{Point.x, Point.z});
	};
	double best{0.0};
	for (int i = 1; i <= 64; ++i)
		if (distance(i / 64.0) < distance(best))
			best = i / 64.0;
	double step{1.0 / 64.0};
	for (int i = 0; i < 24; ++i)
	{
		step *= 0.5;
		if (best - step >= 0.0 && distance(best - step) < distance(best))
			best -= step;
		else if (best + step <= 1.0 && distance(best + step) < distance(best))
			best += step;
	}
	return best;
}

double planar_distance(glm::dvec3 const &Left, glm::dvec3 const &Right)
{
	return glm::distance(glm::dvec2{Left.x, Left.z}, glm::dvec2{Right.x, Right.z});
}

// true if two lines cross when seen from above. Along, Otheralong: receive how far along each of them the crossing is, 0 to 1
bool lines_cross(glm::dvec3 const &Start, glm::dvec3 const &End, glm::dvec3 const &Otherstart, glm::dvec3 const &Otherend, double &Along, double &Otheralong)
{
	glm::dvec2 const line{End.x - Start.x, End.z - Start.z};
	glm::dvec2 const other{Otherend.x - Otherstart.x, Otherend.z - Otherstart.z};
	auto const denominator{line.x * other.y - line.y * other.x};
	if (std::abs(denominator) < 1e-12)
		return false;
	glm::dvec2 const offset{Otherstart.x - Start.x, Otherstart.z - Start.z};
	Along = (offset.x * other.y - offset.y * other.x) / denominator;
	Otheralong = (offset.x * line.y - offset.y * line.x) / denominator;
	return Along >= 0.0 && Along <= 1.0 && Otheralong >= 0.0 && Otheralong <= 1.0;
}

// the same piece of a road laid out from its other end: what it looks like and where its lanes lead stays as it was
road_node::state flipped(road_node::state const &State)
{
	auto result{State};
	std::swap(result.axis.points[segment_data::point::start], result.axis.points[segment_data::point::end]);
	std::swap(result.axis.points[segment_data::point::control1], result.axis.points[segment_data::point::control2]);
	result.axis.rolls = {-State.axis.rolls[1], -State.axis.rolls[0]};
	std::swap(result.forward, result.backward);
	result.missing[0] = {State.missing[1][1], State.missing[1][0]};
	result.missing[1] = {State.missing[0][1], State.missing[0][0]};
	// the lanes are listed left to right for someone facing along the axis, who's now looking the other way
	std::ranges::reverse(result.lanes);
	std::ranges::reverse(result.changes);
	for (auto &change : result.changes)
		change = ((change & road_node::change_toright) != 0 ? road_node::change_toleft : 0) | ((change & road_node::change_toleft) != 0 ? road_node::change_toright : 0);
	std::swap(result.sides[0], result.sides[1]);
	std::swap(result.taper[0], result.taper[1]);
	std::swap(result.median.width[0], result.median.width[1]);
	std::swap(result.median.round[0], result.median.round[1]);
	std::swap(result.kerbs[0], result.kerbs[1]);
	std::swap(result.banks[0], result.banks[1]);
	for (auto &bank : result.banks)
	{
		std::swap(bank.width[0], bank.width[1]);
		std::swap(bank.drop[0], bank.drop[1]);
	}
	if (false == State.barriers.empty())
		result.barriers = road_barrier::flipped(State.barriers, State.length());
	if (false == State.busbays.empty())
		result.busbays = road_busbay::flipped(State.busbays, State.length());
	if (false == State.bridges.empty())
		result.bridges = road_bridge::flipped(State.bridges, State.length());
	return result;
}

// smallest radius of the bend made by a bezier curve, seen from above; 0 if the curve is practically straight
double tightest_radius(segment_data const &Path)
{
	auto const &p0{Path.points[segment_data::point::start]};
	auto const &p3{Path.points[segment_data::point::end]};
	auto const p1{p0 + Path.points[segment_data::point::control1]};
	auto const p2{p3 + Path.points[segment_data::point::control2]};
	double curvature{0.0};
	for (int i = 0; i <= 16; ++i)
	{
		auto const t{i / 16.0};
		auto const u{1.0 - t};
		auto const first{3.0 * u * u * (p1 - p0) + 6.0 * u * t * (p2 - p1) + 3.0 * t * t * (p3 - p2)};
		auto const second{6.0 * u * (p2 - 2.0 * p1 + p0) + 6.0 * t * (p3 - 2.0 * p2 + p1)};
		auto const speedsquared{first.x * first.x + first.z * first.z};
		if (speedsquared < 1e-9)
			continue;
		curvature = std::max(curvature, std::abs(second.x * first.z - second.z * first.x) / (speedsquared * std::sqrt(speedsquared)));
	}
	return curvature > 1e-5 ? 1.0 / curvature : 0.0;
}

}

bool editor_road::available(std::string *Reason)
{
	if (simulation::Region == nullptr)
	{
		if (Reason != nullptr)
			*Reason = "No scenery is loaded";
		return false;
	}
	return true;
}

bool editor_road::can_edit(road_node const &Road, std::string *Reason)
{
	std::string reason;
	if (false == available(&reason))
	{
		// reason was filled by the call
	}
	else if (Road.merged())
	{
		reason = "the scenery wasn't opened for editing (-edit), geometry of the roads it came with can't be taken apart";
	}
	else if (false == scene::Layers.editable(&Road, &reason))
	{
		// reason was filled by the call
	}
	else if (Road.occupied())
	{
		reason = "there are vehicles on it";
	}
	else if (std::ranges::any_of(neighbours(Road), [](road_node const *Neighbour) { return turning(*Neighbour); }))
	{
		// the paths made to turn the vehicles back at the loose ends of the neighbours go away too
		reason = "there are vehicles turning back next to it";
	}
	if (reason.empty())
	{
		// so do the ways through the junctions it leads to
		for (auto const atend : {false, true})
			if (std::ranges::any_of(junctions_at(axis_end(Road.definition(), atend)), [](junction_node const *Junction) { return Junction->occupied(); }))
				reason = "there are vehicles on the junction it leads to";
	}
	if (false == reason.empty() && Reason != nullptr)
		*Reason = reason;
	return reason.empty();
}

bool editor_road::can_edit(junction_node const &Junction, std::string *Reason)
{
	std::string reason;
	if (false == available(&reason))
	{
		// reason was filled by the call
	}
	else if (Junction.merged())
	{
		reason = "the scenery wasn't opened for editing (-edit), geometry of the junctions it came with can't be taken apart";
	}
	else if (false == scene::Layers.editable(&Junction, &reason))
	{
		// reason was filled by the call
	}
	else if (Junction.occupied())
	{
		reason = "there are vehicles on it";
	}
	else if (turningAtArms(Junction.definition()))
	{
		// the roads attached to it get their loose ends closed anew
		reason = "there are vehicles turning back on the roads it leads to";
	}
	if (false == reason.empty() && Reason != nullptr)
		*Reason = reason;
	return reason.empty();
}

bool editor_road::can_join(loose_end const &End, std::string *Reason)
{
	// what gets attached takes the place of the paths made for the end as it was
	std::string reason;
	if (End.road != nullptr && turning(*End.road))
		reason = "there are vehicles turning back on the road";
	if (End.junction != nullptr)
	{
		if (End.junction->occupied())
			reason = "there are vehicles on the junction";
		if (turningAtArms(End.junction->definition()))
			reason = "there are vehicles turning back on the roads the junction leads to";
	}
	if (false == reason.empty() && Reason != nullptr)
		*Reason = reason;
	return reason.empty();
}

namespace
{

// true if any of the points is at any of the other ones
bool pointsMeet(std::vector<glm::dvec3> const &Points, std::vector<glm::dvec3> const &Others)
{
	return std::ranges::any_of(Points, [&Others](glm::dvec3 const &Point) {
		return std::ranges::any_of(Others, [&Point](glm::dvec3 const &Other) { return glm::distance(Point, Other) < kSamePoint; });
	});
}

// true if the road can be joined at either of its ends to the points of an end of another one, with a roadway of at least one of them
bool roadwaysMeet(std::vector<glm::dvec3> const &Points, road_node const &Road)
{
	return std::ranges::any_of(std::array{false, true}, [&Points, &Road](bool const Atend) {
		auto const roadpoints{end_points(Road.definition(), Atend)};
		return (Points.size() != 1 || roadpoints.size() != 1) && pointsMeet(Points, roadpoints);
	});
}

} // namespace

std::vector<road_node *> editor_road::neighbours(road_node const &Road)
{
	std::vector<road_node *> result;
	if (Road.m_editorremoved)
		return result;
	for (auto const atend : {false, true})
	{
		for (auto *road : roads_at(axis_end(Road.definition(), atend), &Road))
			add_unique(result, road);
		// a road which keeps its directions apart can have a road joined to each of its roadways, and be one for the road joined
		auto const points{end_points(Road.definition(), atend)};
		for (auto *road : simulation::Roads.sequence())
		{
			if (road == nullptr || road == &Road || road->m_editorremoved)
				continue;
			if (roadwaysMeet(points, *road))
				add_unique(result, road);
		}
	}
	return result;
}

namespace
{

// true if an end of the axis of one piece is within specified distance from an end of the axis of the other
bool ends_within(road_node const &Left, road_node const &Right, double const Range)
{
	for (auto const leftend : {false, true})
		for (auto const rightend : {false, true})
			if (glm::distance(axis_end(Left.definition(), leftend), axis_end(Right.definition(), rightend)) < Range)
				return true;
	return false;
}

// adds the pieces whose barriers can come out different after a change of the listed ones. a barrier goes on from a piece
// to the next, and it's shaped by how far away it ends, so it isn't only the pieces right next to the changed ones
void add_barrier_dependents(std::vector<road_node *> &Dependents, std::vector<road_node *> const &Roads)
{
	auto const within{road_barrier::reach + 60.0};
	for (auto *other : simulation::Roads.sequence())
	{
		if (other == nullptr || other->m_editorremoved || other->definition().barriers.empty())
			continue;
		if (std::ranges::any_of(Roads, [other, within](road_node const *Road) { return ends_within(*Road, *other, within); }))
			add_unique(Dependents, other);
	}
}

// adds the pieces whose bridges can meet the ones of the listed pieces: where one goes on from a piece to the next there are no abutments
void add_bridge_dependents(std::vector<road_node *> &Dependents, std::vector<road_node *> const &Roads)
{
	for (auto *other : simulation::Roads.sequence())
	{
		if (other == nullptr || other->m_editorremoved || other->definition().bridges.empty())
			continue;
		if (std::ranges::any_of(Roads, [other](road_node const *Road) { return ends_within(*Road, *other, kSamePoint); }))
			add_unique(Dependents, other);
	}
}

// true if the road is one of the listed pieces or meets one of them
bool meets_listed(std::vector<road_node *> const &Roads, road_node const &Road)
{
	return std::ranges::any_of(Roads, [&Road](road_node const *Listed) { return Listed == &Road || ends_within(*Listed, Road, kSamePoint); });
}

// adds the pieces a bay for the buses lies along, if it belongs to one of the listed pieces or lies along one of them: where
// it's widened depends on how the pieces are joined, so the lot is found before a change and again after it
void add_busbay_dependents(std::vector<road_node *> &Dependents, std::vector<road_node *> const &Roads)
{
	for (auto *owner : simulation::Roads.sequence())
	{
		if (owner == nullptr || owner->m_editorremoved || owner->definition().busbays.empty())
			continue;
		auto const pieces{owner->bay_pieces()};
		// a listed piece which only meets the road of the bay counts as well: a bay doesn't go on past a place three pieces meet at
		if (false == meets_listed(Roads, *owner) && std::ranges::none_of(pieces, [&Roads](road_node const *Piece) { return meets_listed(Roads, *Piece); }))
			continue;
		add_unique(Dependents, owner);
		for (auto *road : simulation::Roads.sequence())
			if (std::ranges::find(pieces, road) != pieces.end())
				add_unique(Dependents, road);
	}
}

// makes geometry of the listed pieces anew, save for the ones which are being made anew anyway
void reshow(std::vector<road_node *> const &Dependents, std::vector<road_node *> const &Except)
{
	for (auto *road : Dependents)
	{
		if (road->m_editorremoved || std::ranges::find(Except, road) != Except.end())
			continue;
		road->hide();
		road->show();
	}
}

// a half of the lines joining the points of an axis; the axis is no longer than all of them
double halfOfLines(std::array<glm::dvec3, 4> const &Points)
{
	return 0.5 * (glm::distance(Points[0], Points[1]) + glm::distance(Points[1], Points[2]) + glm::distance(Points[2], Points[3]));
}

// true if the road is nowhere near the point: its axis is no longer than the lines joining its points, which is good enough to tell
bool nowhereNear(road_node const &Road, glm::dvec3 const &Point, double const Reach)
{
	auto const &state{Road.definition()};
	return glm::distance(Road.location(), Point) > halfOfLines(curve_points(state.axis)) + 0.5 * std::max(state.span(0.0), state.span(1.0)) + Reach + 10.0;
}

// true if the control points of the ends of a piece both lie along the straight between the ends
bool alongStraight(glm::dvec3 const &Control1, glm::dvec3 const &Control2, glm::dvec3 const &Straight)
{
	auto const along = [&Straight](glm::dvec3 const &Direction) { return glm::length(glm::cross(glm::normalize(Direction), glm::normalize(Straight))) < 1e-4; };
	return glm::length(Straight) > 0.01 && along(Control1) && along(-Control2) && glm::dot(Control1, Straight) > 0.0 && glm::dot(Control2, Straight) < 0.0;
}

} // namespace

bool editor_road::can_restyle(road_node const &Road, std::string *Reason)
{
	std::string reason;
	if (available(&reason) && Road.merged())
		reason = "the scenery wasn't opened for editing (-edit), geometry of the roads it came with can't be taken apart";
	if (reason.empty())
		scene::Layers.editable(&Road, &reason);
	if (false == reason.empty() && Reason != nullptr)
		*Reason = reason;
	return reason.empty();
}

bool editor_road::moves_bus_paths(road_node const &Road, road_node::state const &State)
{
	auto const paths = [](road_node::state const &Of) {
		auto ways{Of.bay_ways()};
		// the place of a bay on the list changes nothing in its paths
		for (auto &way : ways)
			way.bay = 0;
		return ways;
	};
	return paths(Road.definition()) != paths(State);
}

void editor_road::apply_look(std::vector<std::pair<road_node *, road_node::state>> const &Changes)
{
	// a change of the bays the buses drive into takes other paths, so the lanes are made anew with it
	if (std::ranges::any_of(Changes, [](std::pair<road_node *, road_node::state> const &Change) { return false == Change.first->m_editorremoved && moves_bus_paths(*Change.first, Change.second); }))
	{
		std::vector<std::pair<road_node *, road_node::state>> changes;
		for (auto const &[road, state] : Changes)
		{
			if (road->m_editorremoved)
				continue;
			changes.emplace_back(road, state).second.axis = road->definition().axis;
		}
		apply(changes);
		return;
	}
	std::vector<road_node *> roads;
	for (auto const &[road, look] : Changes)
		if (false == road->m_editorremoved)
			add_unique(roads, road);
	if (roads.empty())
		return;
	// the neighbours are gathered by where the pieces are, which the change doesn't touch
	std::vector<road_node *> dependents{roads};
	add_barrier_dependents(dependents, roads);
	add_busbay_dependents(dependents, roads);
	add_bridge_dependents(dependents, roads);
	for (auto const &[changeFirst, changeSecond] : Changes)
	{
		if (changeFirst->m_editorremoved)
			continue;
		// the lanes were made for the lanes the piece has, and these stay
		auto state{changeSecond};
		auto const &present{changeFirst->definition()};
		state.axis = present.axis;
		changeFirst->define(state);
		changeFirst->mark_dirty();
	}
	add_busbay_dependents(dependents, roads);
	reshow(dependents, {});
}

namespace
{

// the roads attached to the arms of the junction
void add_attached_roads(std::vector<road_node *> &Roads, junction_node const &Junction)
{
	for (auto const &arm : Junction.definition().arms)
		for (auto *road : roads_at(arm.position, nullptr))
			add_unique(Roads, road);
}

// the lanes of the changed roads made anew and joined with what they meet: Affected and Crossings, the roads and junctions whose
// paths for the joints were taken down
void join_changed(std::vector<road_node *> const &Roads, std::vector<junction_node *> const &Junctions, std::vector<road_node *> const &Affected, std::vector<junction_node *> const &Crossings)
{
	std::vector<TTrack *> lanes;
	for (auto *road : Roads)
	{
		if (road->m_editorremoved)
			continue;
		road->create_lanes();
		// over a level crossing onto its surface
		road->fit_lanes();
		road->show();
		lanes.insert(lanes.end(), road->tracks().begin(), road->tracks().end());
	}
	// joins the lanes with the lanes of the neighbours, by the ends they share
	editor_track::commit(lanes);
	// the pieces which gain or lose lanes lead the ones they have at one end to the ones they have at the other
	for (auto *road : Roads)
		if (false == road->m_editorremoved)
			road->create_links();
	for (auto *junction : Junctions)
		if (false == junction->m_editorremoved)
			junction->show();
	// the image of a junction follows the road of its main arm, so the junctions the changed roads meet are drawn anew as well
	for (auto *junction : Crossings)
	{
		if (junction->m_editorremoved || std::ranges::find(Junctions, junction) != Junctions.end())
			continue;
		junction->hide();
		junction->show();
	}
	// the junctions take the lanes which end at them, what's left loose after that is closed by the roads
	for (auto *junction : Crossings)
		if (false == junction->m_editorremoved)
			junction->create_links();
	for (auto *road : Affected)
		if (false == road->m_editorremoved)
			road->close_ends();
}

} // namespace

void editor_road::take_down_joints(std::vector<road_node *> const &Roads, std::vector<junction_node *> const &Junctions, std::vector<road_node *> &Affected, std::vector<junction_node *> &Crossings)
{
	std::vector<road_node *> roads{Affected};
	std::vector<junction_node *> junctions{Crossings};
	for (auto *road : Roads)
	{
		add_unique(roads, road);
		if (road->m_editorremoved)
			continue;
		for (auto *neighbour : neighbours(*road))
			add_unique(roads, neighbour);
		for (auto const atend : {false, true})
			for (auto *junction : junctions_at(axis_end(road->definition(), atend)))
				add_unique(junctions, junction);
	}
	for (auto *junction : Junctions)
		add_unique(junctions, junction);
	// a junction changes what the roads attached to it do at their ends
	for (auto const *junction : junctions)
		if (false == junction->m_editorremoved)
			add_attached_roads(roads, *junction);
	for (auto *road : roads)
	{
		if (std::ranges::find(Affected, road) == Affected.end())
		{
			retire(road->release_turns());
			Affected.emplace_back(road);
		}
	}
	for (auto *junction : junctions)
	{
		if (std::ranges::find(Crossings, junction) == Crossings.end())
		{
			retire(junction->release_links());
			Crossings.emplace_back(junction);
		}
	}
}

template <class Change_>
void editor_road::refresh(std::vector<road_node *> const &Roads, std::vector<junction_node *> const &Junctions, Change_ Change)
{
	// the pieces and junctions next to the changed ones keep their shape, but what they're joined with changes.
	// this takes down the paths made for the joints, so they can be made again once the change is done
	std::vector<road_node *> affected;
	std::vector<junction_node *> crossings;
	// level crossings and traffic points hold on to the lanes, which are about to be replaced
	simulation::Roadpoints.unbind();
	// pieces which keep their definitions, but whose barriers go on to the changed ones or end at them
	std::vector<road_node *> dependents;
	add_barrier_dependents(dependents, Roads);
	add_busbay_dependents(dependents, Roads);
	add_bridge_dependents(dependents, Roads);
	take_down_joints(Roads, Junctions, affected, crossings);
	for (auto *road : Roads)
	{
		road->hide();
		retire(road->release_lanes());
	}
	for (auto *junction : Junctions)
		junction->hide();

	Change();

	// the change could have moved things next to other ones
	take_down_joints(Roads, Junctions, affected, crossings);
	add_barrier_dependents(dependents, Roads);
	add_busbay_dependents(dependents, Roads);
	add_bridge_dependents(dependents, Roads);
	join_changed(Roads, Junctions, affected, crossings);
	// a barrier ends short of a junction, so the pieces a junction was attached to or taken from count as well
	for (auto *road : affected)
		if (false == road->definition().barriers.empty())
			add_unique(dependents, road);
	reshow(dependents, Roads);
	simulation::Roadpoints.bind();
}

std::vector<road_node *> editor_road::create(std::vector<road_node::state> const &States)
{
	static int counter{0};
	std::vector<road_node *> created;
	if (false == available())
		return created;
	for (auto const &state : States)
	{
		scene::node_data data;
		data.type = "road";
		data.range_max = -1.0;
		data.layer = scene::Layers.active(); // null_handle unless the scenery was opened for editing
		// the name is what the lanes are known by to the vehicles put on them, so each piece needs one of its own
		do
		{
			data.name = std::format("road_{}", ++counter);
		} while (simulation::Roads.find(data.name) != nullptr);
		auto *road{new road_node(data)};
		road->define(state);
		road->mark_dirty();
		simulation::Roads.insert(road);
		scene::Layers.count(road->layer(), scene::layer_item::track);
		created.emplace_back(road);
	}
	refresh(created, {}, []() { /* nothing to do */ });
	return created;
}

void editor_road::apply(std::vector<std::pair<road_node *, road_node::state>> const &Changes)
{
	std::vector<road_node *> roads;
	for (auto const &[road, state] : Changes)
		add_unique(roads, road);
	if (roads.empty())
		return;
	refresh(roads, {}, [&Changes]() {
		for (auto const &[changeFirst, changeSecond] : Changes)
		{
			changeFirst->define(changeSecond);
			changeFirst->mark_dirty();
		}
	});
}

void editor_road::remove(std::vector<road_node *> const &Roads)
{
	std::vector<road_node *> roads;
	for (auto *road : Roads)
		if (road != nullptr && false == road->m_editorremoved)
			add_unique(roads, road);
	if (roads.empty())
		return;
	refresh(roads, {}, [&roads]() {
		for (auto *road : roads)
		{
			road->m_editorremoved = true;
			scene::Layers.count(road->layer(), scene::layer_item::track, -1);
		}
	});
}

void editor_road::revive(std::vector<road_node *> const &Roads)
{
	std::vector<road_node *> roads;
	for (auto *road : Roads)
		if (road != nullptr && road->m_editorremoved)
			add_unique(roads, road);
	if (roads.empty())
		return;
	refresh(roads, {}, [&roads]() {
		for (auto *road : roads)
		{
			road->m_editorremoved = false;
			road->mark_dirty();
			scene::Layers.count(road->layer(), scene::layer_item::track);
		}
	});
}

void editor_road::apply(std::vector<std::pair<junction_node *, junction_node::state>> const &Changes)
{
	std::vector<junction_node *> junctions;
	for (auto const &[junction, state] : Changes)
		add_unique(junctions, junction);
	if (junctions.empty())
		return;
	refresh({}, junctions, [&Changes]() {
		for (auto const &[changeFirst, changeSecond] : Changes)
		{
			if (changeFirst == nullptr)
				continue;
			changeFirst->define(changeSecond);
			changeFirst->mark_dirty();
		}
	});
}

std::vector<junction_node *> editor_road::create(std::vector<junction_node::state> const &States)
{
	static int counter{0};
	std::vector<junction_node *> created;
	if (false == available())
		return created;
	for (auto const &state : States)
	{
		scene::node_data data;
		data.type = "junction";
		data.range_max = -1.0;
		data.layer = scene::Layers.active(); // null_handle unless the scenery was opened for editing
		do
		{
			data.name = std::format("junction_{}", ++counter);
		} while (simulation::Junctions.find(data.name) != nullptr);
		auto *junction{new junction_node(data)};
		junction->define(state);
		junction->mark_dirty();
		simulation::Junctions.insert(junction);
		scene::Layers.count(junction->layer(), scene::layer_item::track);
		created.emplace_back(junction);
	}
	refresh({}, created, []() { /* nothing to do */ });
	return created;
}

void editor_road::remove(std::vector<junction_node *> const &Junctions)
{
	std::vector<junction_node *> junctions;
	for (auto *junction : Junctions)
		if (junction != nullptr && false == junction->m_editorremoved)
			add_unique(junctions, junction);
	if (junctions.empty())
		return;
	refresh({}, junctions, [&junctions]() {
		for (auto *junction : junctions)
		{
			junction->m_editorremoved = true;
			scene::Layers.count(junction->layer(), scene::layer_item::track, -1);
		}
	});
}

void editor_road::revive(std::vector<junction_node *> const &Junctions)
{
	std::vector<junction_node *> junctions;
	for (auto *junction : Junctions)
		if (junction != nullptr && junction->m_editorremoved)
			add_unique(junctions, junction);
	if (junctions.empty())
		return;
	refresh({}, junctions, [&junctions]() {
		for (auto *junction : junctions)
		{
			junction->m_editorremoved = false;
			junction->mark_dirty();
			scene::Layers.count(junction->layer(), scene::layer_item::track);
		}
	});
}

bool editor_road::can_edit(roadpoint_node const &Point, std::string *Reason)
{
	std::string reason;
	auto editable{true};
	if (simulation::Region == nullptr)
	{
		reason = "No scenery is loaded";
		editable = false;
	}
	else
	{
		editable = scene::Layers.editable(&Point, &reason);
	}
	if (false == editable && Reason != nullptr)
		*Reason = reason;
	return editable;
}

std::vector<roadpoint_node *> editor_road::create(std::vector<roadpoint_node::state> const &States)
{
	static int counter{0};
	std::vector<roadpoint_node *> created;
	if (simulation::Region == nullptr)
		return created;
	for (auto const &state : States)
	{
		scene::node_data data;
		data.type = roadpoint_node::keyword(state.kind);
		data.range_max = -1.0;
		data.layer = scene::Layers.active(); // null_handle unless the scenery was opened for editing
		// the vehicles of a spawn point are named after it, so each point needs a name of its own
		do
		{
			data.name = std::format("{}_{}", data.type, ++counter);
		} while (simulation::Roadpoints.find(data.name) != nullptr);
		auto *point{new roadpoint_node(data)};
		point->define(state);
		point->mark_dirty();
		simulation::Roadpoints.insert(point);
		scene::Layers.count(point->layer(), scene::layer_item::track);
		point->bind();
		point->show();
		created.emplace_back(point);
	}
	return created;
}

void editor_road::apply(std::vector<std::pair<roadpoint_node *, roadpoint_node::state>> const &Changes)
{
	for (auto const &[changeFirst, changeSecond] : Changes)
	{
		auto *point{changeFirst};
		if (point == nullptr)
			continue;
		point->hide();
		point->unbind();
		point->define(changeSecond);
		point->mark_dirty();
		point->bind();
		point->show();
	}
}

void editor_road::remove(std::vector<roadpoint_node *> const &Points)
{
	for (auto *point : Points)
	{
		if (point == nullptr || point->m_editorremoved)
			continue;
		point->hide();
		// a crossing which goes lets the vehicles it was holding drive on
		point->unbind();
		point->m_editorremoved = true;
		scene::Layers.count(point->layer(), scene::layer_item::track, -1);
	}
}

void editor_road::revive(std::vector<roadpoint_node *> const &Points)
{
	for (auto *point : Points)
	{
		if (point == nullptr || false == point->m_editorremoved)
			continue;
		point->m_editorremoved = false;
		point->mark_dirty();
		scene::Layers.count(point->layer(), scene::layer_item::track);
		point->bind();
		point->show();
	}
}

roadpoint_node *editor_road::nearest_point(glm::dvec3 const &Point, double const Radius)
{
	roadpoint_node *result{nullptr};
	auto best{Radius};
	for (auto *point : simulation::Roadpoints.sequence())
	{
		if (point == nullptr || point->m_editorremoved)
			continue;
		auto const &position{point->definition().position};
		auto const distance{planar_distance(position, Point)};
		if (distance > best || std::abs(position.y - Point.y) > 3.0)
			continue;
		best = distance;
		result = point;
	}
	return result;
}

bool editor_road::nearest_lane(glm::dvec3 const &Point, double const Reach, glm::dvec3 &Position, glm::dvec3 &Direction)
{
	auto best{Reach};
	auto found{false};
	for (auto const *road : simulation::Roads.sequence())
	{
		if (road == nullptr || road->m_editorremoved)
			continue;
		if (nowhereNear(*road, Point, Reach))
			continue;
		std::vector<TTrack const *> lanes{road->tracks().begin(), road->tracks().end()};
		// where the buses turn off into a bay the lane goes on over a fork
		std::ranges::copy_if(road->links(), std::back_inserter(lanes), [](TTrack const *Link) { return Link != nullptr && Link->m_busroute != 0; });
		for (auto const *lane : lanes)
		{
			if (lane == nullptr || lane->m_paths.empty())
				continue;
			auto const points{curve_points(lane->m_paths.front())};
			auto const t{nearest_on(points, Point)};
			auto const position{curve_point(points, t)};
			auto const distance{planar_distance(position, Point)};
			// lanes passing over or under the point don't count
			if (distance > best || std::abs(position.y - Point.y) > 3.0)
				continue;
			best = distance;
			Position = position;
			// the lanes are laid out the way the traffic goes
			Direction = curve_point(points, std::min(1.0, t + 0.01)) - curve_point(points, std::max(0.0, t - 0.01));
			found = true;
		}
	}
	return found;
}

namespace
{

// widens the range of values of the curve parameter of an axis, First to Last, by the places a rail crosses it at within specified
// distance from a point. Line: the points the axis is taken for
void addCrossings(std::vector<glm::dvec3> const &Line, std::array<glm::dvec3, 4> const &Rail, glm::dvec3 const &Near, double const Reach, double &First, double &Last)
{
	auto const pieces{static_cast<int>(Line.size()) - 1}; // lines the axis is taken for
	int const railpieces{16}; // and the rail
	auto previous{Rail[0]};
	for (int j = 1; j <= railpieces; ++j)
	{
		auto const next{curve_point(Rail, static_cast<double>(j) / railpieces)};
		for (int i = 0; i < pieces; ++i)
		{
			double along{0.0};
			double railalong{0.0};
			if (false == lines_cross(Line[i], Line[i + 1], previous, next, along, railalong))
				continue;
			// rails passing over or under the road don't make a level crossing
			if (auto const point{glm::mix(Line[i], Line[i + 1], along)}; planar_distance(point, Near) > Reach || std::abs(glm::mix(previous.y, next.y, railalong) - point.y) > 3.0)
				continue;
			auto const t{(i + along) / pieces};
			First = std::min(First, t);
			Last = std::max(Last, t);
		}
		previous = next;
	}
}

} // namespace

bool editor_road::rails_across(road_node const &Road, glm::dvec3 const &Near, double const Reach, glm::dvec3 &Middle, double &Halfspan)
{
	int const pieces{32}; // lines the axis is taken for
	auto const axis{curve_points(Road.definition().axis)};
	std::vector<glm::dvec3> line;
	for (int i = 0; i <= pieces; ++i)
		line.emplace_back(curve_point(axis, static_cast<double>(i) / pieces));
	// values of the curve parameter of the axis the rails cross it at
	auto first{2.0};
	auto last{-1.0};
	for (auto const *track : simulation::Paths.sequence())
	{
		if (track == nullptr || track->m_editorremoved || (track->iCategoryFlag & 1) == 0)
			continue;
		for (auto const &path : track->m_paths)
		{
			auto const rail{curve_points(path)};
			// the path is no longer than the lines joining its points, which is good enough to tell it's nowhere near
			if (planar_distance(rail[0], Near) > glm::distance(rail[0], rail[1]) + glm::distance(rail[1], rail[2]) + glm::distance(rail[2], rail[3]) + Reach)
				continue;
			addCrossings(line, rail, Near, Reach, first, last);
		}
	}
	if (last < first)
		return false;
	Middle = curve_point(axis, 0.5 * (first + last));
	Halfspan = std::max(planar_distance(curve_point(axis, first), Middle), planar_distance(curve_point(axis, last), Middle));
	return true;
}

namespace
{

// true if the point the ends are at can be taken out of the road, with the reason why it can't in Error
bool canDissolve(std::vector<editor_road::piece_end> const &Ends, std::string &Error)
{
	if (Ends.empty())
	{
		Error = "there's no point of a road there";
		return false;
	}
	if (Ends.size() > 2 || (Ends.size() == 2 && Ends[0].road == Ends[1].road))
	{
		Error = "more than two ends of roads meet at the point";
		return false;
	}
	std::string reason;
	for (auto const &end : Ends)
	{
		if (false == editor_road::can_edit(*end.road, &reason))
		{
			Error = format(STR_C("\"%s\" can't be changed: %s"), end.road->name().c_str(), STR(reason).c_str());
			return false;
		}
	}
	return true;
}

// what's along the sides and in the middle of a piece made of two, up to its far end, which is the far end of the second of them
void joinSides(road_node::state &Merged, road_node::state const &Before, road_node::state const &After)
{
	// the road is as wide at its far ends as it was
	Merged.taper[1] = static_cast<float>(After.taper[1] * After.width() / Before.width());
	if (After.divided() || Before.divided())
	{
		if (false == Before.divided())
		{
			Merged.median = After.median;
			Merged.median.width[0] = 0.f;
		}
		Merged.median.width[1] = (After.divided() ? After.median.width[1] : 0.f);
	}
	Merged.median.round[1] = After.median.round[1];
	for (std::size_t side = 0; side < Merged.banks.size(); ++side)
	{
		if (Merged.banks[side].set && After.banks[side].set)
		{
			Merged.banks[side].width[1] = After.banks[side].width[1];
			Merged.banks[side].drop[1] = After.banks[side].drop[1];
		}
	}
}

} // namespace

bool editor_road::dissolve(glm::dvec3 const &Joint, record &Record, std::string &Error)
{
	if (false == junctions_at(Joint).empty())
	{
		Error = "the point is where a road meets a junction. Delete the junction or the road instead";
		return false;
	}
	auto const ends{ends_at(Joint)};
	if (false == canDissolve(ends, Error))
		return false;
	if (ends.size() == 1)
	{
		// the point a road ends at: the last piece goes
		remove(std::vector<road_node *>{ends.front().road});
		Record.roads_removed.emplace_back(ends.front().road);
		return true;
	}
	// the piece which leads to the point stays, and takes the place of the two
	auto kept{ends[0]};
	auto dropped{ends[1]};
	if (false == kept.atend && dropped.atend)
		std::swap(kept, dropped);
	auto before{kept.road->definition()};
	auto after{dropped.road->definition()};
	if (false == kept.atend)
		before = flipped(before);
	if (dropped.atend)
		after = flipped(after);
	if (before.changing() || after.changing())
	{
		Error = "the road changes its lanes next to the point. Give that piece the same lanes at both its ends first";
		return false;
	}
	if (before.forward != after.forward || before.backward != after.backward)
	{
		Error = "the road has other lanes on each side of the point. Give both sides the same lanes first";
		return false;
	}
	auto const lengthbefore{before.length()};
	auto const lengthafter{after.length()};
	auto const whole{lengthbefore + lengthafter};
	if (lengthbefore < 0.01 || lengthafter < 0.01 || before.width() <= 0.0)
	{
		Error = "the pieces at the point are too short";
		return false;
	}
	auto const start{curve_points(before.axis)};
	auto const end{curve_points(after.axis)};
	auto merged{before};
	merged.axis.points[segment_data::point::end] = end[3];
	merged.axis.rolls[1] = after.axis.rolls[1];
	// the far ends keep the way they go, with their control points moved out to make up for the ones which go with the point.
	// a piece cut in two has the control points at the cut as far from it as the parts of the piece each of the two took,
	// so going by these brings such a piece back to what it was
	auto const reachbefore{glm::distance(start[2], start[3])};
	auto const reachafter{glm::distance(end[0], end[1])};
	auto const share{std::clamp(reachbefore + reachafter > 1e-6 ? reachbefore / (reachbefore + reachafter) : lengthbefore / whole, 0.05, 0.95)};
	auto control1{(start[1] - start[0]) / share};
	auto control2{(end[2] - end[3]) / (1.0 - share)};
	if (alongStraight(control1, control2, end[3] - start[0]))
	{
		// two pieces of a straight make a straight
		control1 = glm::dvec3{0.0};
		control2 = glm::dvec3{0.0};
	}
	merged.axis.points[segment_data::point::control1] = control1;
	merged.axis.points[segment_data::point::control2] = control2;
	joinSides(merged, before, after);
	// the barriers of the two stand along the one
	if (false == before.barriers.empty() || false == after.barriers.empty())
		merged.barriers = road_barrier::joined(before.barriers, lengthbefore, after.barriers, merged.length());
	if (false == before.busbays.empty() || false == after.busbays.empty())
		merged.busbays = road_busbay::joined(before.busbays, lengthbefore, after.busbays, merged.length());
	if (false == before.bridges.empty() || false == after.bridges.empty())
		merged.bridges = road_bridge::joined(before.bridges, lengthbefore, after.bridges, std::max(0.0, merged.length() - lengthbefore));
	remember(Record, kept.road);
	remove(std::vector<road_node *>{dropped.road});
	Record.roads_removed.emplace_back(dropped.road);
	apply(std::vector<std::pair<road_node *, road_node::state>>{{kept.road, merged}});
	return true;
}

road_node *editor_road::split(road_node &Road, double const T)
{
	// partway along a piece which gains or loses lanes the road has no whole number of them
	if (T <= 0.001 || T >= 0.999 || Road.definition().changing())
		return nullptr;
	auto first{Road.definition()};
	auto second{first};
	auto const &path{Road.definition().axis};
	auto const p0{path.points[segment_data::point::start]};
	auto const p3{path.points[segment_data::point::end]};
	if (path.points[segment_data::point::control1] == glm::dvec3{0.0} && path.points[segment_data::point::control2] == glm::dvec3{0.0})
	{
		auto const middle{glm::mix(p0, p3, T)};
		first.axis.points[segment_data::point::end] = middle;
		second.axis.points[segment_data::point::start] = middle;
	}
	else
	{
		auto const p1{p0 + path.points[segment_data::point::control1]};
		auto const p2{p3 + path.points[segment_data::point::control2]};
		auto const p01{glm::mix(p0, p1, T)};
		auto const p12{glm::mix(p1, p2, T)};
		auto const p23{glm::mix(p2, p3, T)};
		auto const p012{glm::mix(p01, p12, T)};
		auto const p123{glm::mix(p12, p23, T)};
		auto const middle{glm::mix(p012, p123, T)};
		first.axis.points[segment_data::point::control1] = p01 - p0;
		first.axis.points[segment_data::point::control2] = p012 - middle;
		first.axis.points[segment_data::point::end] = middle;
		second.axis.points[segment_data::point::start] = middle;
		second.axis.points[segment_data::point::control1] = p123 - middle;
		second.axis.points[segment_data::point::control2] = p23 - p3;
	}
	auto const roll{static_cast<float>(path.rolls[0] + (path.rolls[1] - path.rolls[0]) * T)};
	first.axis.rolls[1] = roll;
	second.axis.rolls[0] = roll;
	// the width at the cut is what it was there
	auto const scale{static_cast<float>(Road.definition().scale(T))};
	first.taper[1] = scale;
	second.taper[0] = scale;
	// and so is what's between its directions, and what leads from it to the ground
	if (Road.definition().divided())
	{
		auto const gap{static_cast<float>(Road.definition().median_width(T))};
		first.median.width[1] = gap;
		second.median.width[0] = gap;
	}
	first.median.round[1] = 0.f;
	second.median.round[0] = 0.f;
	for (std::size_t side = 0; side < first.banks.size(); ++side)
	{
		auto const &bank{Road.definition().banks[side]};
		second.banks[side].width[0] = glm::mix(bank.width[0], bank.width[1], static_cast<float>(T));
		first.banks[side].width[1] = second.banks[side].width[0];
		second.banks[side].drop[0] = glm::mix(bank.drop[0], bank.drop[1], static_cast<float>(T));
		first.banks[side].drop[1] = second.banks[side].drop[0];
	}
	// each part keeps the barriers which stand along it
	first.barriers = barriers_of_part(Road.definition(), 0.0, T);
	second.barriers = barriers_of_part(Road.definition(), T, 1.0);
	// and the bays for the buses whose middles are at it
	first.busbays = busbays_of_part(Road.definition(), 0.0, T);
	second.busbays = busbays_of_part(Road.definition(), T, 1.0);
	first.bridges = bridges_of_part(Road.definition(), 0.0, T);
	second.bridges = bridges_of_part(Road.definition(), T, 1.0);
	apply(std::vector<std::pair<road_node *, road_node::state>>{{&Road, first}});
	auto const created{create(std::vector<road_node::state>{second})};
	return created.empty() ? nullptr : created.front();
}

std::vector<road_node *> editor_road::chain(road_node &Road)
{
	std::vector result{&Road};
	// a piece which gains or loses lanes is where a road of one layout ends and one of another begins
	if (Road.definition().changing())
		return result;
	std::size_t idx{0};
	while (idx < result.size())
	{
		for (auto const atend : {false, true})
		{
			// a road goes on only where exactly two pieces meet
			auto const next{joined_at(axis_end(result[idx]->definition(), atend), result[idx])};
			if (next.size() == 1 && false == next.front()->definition().changing())
				add_unique(result, next.front());
		}
		++idx;
	}
	return result;
}

double editor_road::nearest_parameter(road_node::state const &State, glm::dvec3 const &Point)
{
	return nearest_on(curve_points(State.axis), Point);
}

namespace
{

// how far the surface of a road goes past its lanes on the side of a point, along the bays for the buses. T: where by the axis the point is
double busbay_beside(road_node const &Road, glm::dvec3 const &Point, double const T)
{
	auto const bays{Road.bays()};
	if (bays.empty())
		return 0.0;
	auto const &state{Road.definition()};
	auto const tangent{state.tangent(T)};
	auto const offset{Point - state.point(T)};
	return road_busbay::push(bays, offset.x * tangent.z - offset.z * tangent.x > 0.0, station_at(stations(state), T));
}

// true if the point is on the road or on what's built beside it
bool on_road(road_node const &Road, glm::dvec3 const &Point)
{
	auto const &state{Road.definition()};
	auto const t{editor_road::nearest_parameter(state, Point)};
	auto const offset{Point - state.point(t)};
	auto const tangent{state.tangent(t)};
	auto const onleft{offset.x * tangent.z - offset.z * tangent.x > 0.0};
	// past an end of the piece the nearest point is that end, and the way to it goes along the road
	if (std::abs(offset.x * tangent.x + offset.z * tangent.z) > 0.5 * std::hypot(tangent.x, tangent.z))
		return false;
	// roads passing over or under the point don't count
	return std::abs(offset.y) < 3.0 && std::hypot(offset.x, offset.z) < 0.5 * state.span(t) + state.lining_width(onleft) + busbay_beside(Road, Point, t);
}

// the points of the outer edge of what's along a bay for the buses, on one of the pieces it reaches over
void add_bay_edge(std::vector<glm::dvec3> &Points, road_node::state const &State, road_busbay::span const &Span, double const Shelter)
{
	auto const length{State.length()};
	auto const from{std::max(0.0, Span.from)};
	auto const to{std::min(length, Span.to())};
	if (to <= from)
		return;
	auto const built{State.lining_width(Span.onleft)};
	auto const steps{static_cast<int>(std::ceil((to - from) / 2.0))};
	for (int idx = 0; idx <= steps; ++idx)
	{
		auto const station{from + (to - from) * idx / steps};
		auto const push{road_busbay::push({Span}, Span.onleft, station)};
		auto const beyond{push > Span.depth - 0.01 ? std::max(built, Shelter) : built};
		glm::dvec3 outwards;
		Points.emplace_back(State.beside(station, (Span.onleft ? 1.0 : -1.0) * (0.5 * State.span(station / length) + push + beyond), outwards));
	}
}

} // namespace

road_node const *editor_road::beside_busbay(road_node const &Road, road_busbay::entry const &Bay, double const Shelter)
{
	auto const places{Road.bay_spans(Bay)};
	std::vector<glm::dvec3> edge;
	for (auto const &[piece, span] : places)
		add_bay_edge(edge, piece->definition(), span, Shelter);
	glm::dvec3 outwards;
	auto const middle{Road.definition().beside(Bay.at, 0.0, outwards)};
	for (auto const *other : simulation::Roads.sequence())
	{
		if (other == nullptr || other->m_editorremoved)
			continue;
		// the axis is no longer than the lines joining its points: the pieces which are nowhere near are told by that
		if (glm::distance(other->location(), middle) > halfOfLines(curve_points(other->definition().axis)) + road_busbay::reach + 60.0)
			continue;
		// the road of the bay itself, and the pieces it goes on to past the bay
		if (std::ranges::any_of(places, [other](auto const &Place) { return Place.first == other || ends_within(*Place.first, *other, kSamePoint); }))
			continue;
		if (std::ranges::any_of(edge, [other](glm::dvec3 const &Point) { return on_road(*other, Point); }))
			return other;
	}
	return nullptr;
}

road_node const *editor_road::occupying(glm::dvec3 const &Point, road_node const &Except)
{
	for (auto const *road : simulation::Roads.sequence())
	{
		if (road == nullptr || road == &Except || road->m_editorremoved || nowhereNear(*road, Point, road_busbay::deepest + 10.0))
			continue;
		if (on_road(*road, Point))
			return road;
	}
	return nullptr;
}

double editor_road::station(road_node::state const &State, double const T)
{
	return station_at(stations(State), T);
}

road_node *editor_road::nearest(glm::dvec3 const &Point, double const Margin, double const Storey)
{
	road_node *result{nullptr};
	double best{std::numeric_limits<double>::max()};
	for (auto *road : simulation::Roads.sequence())
	{
		if (road == nullptr || road->m_editorremoved)
			continue;
		auto const &state{road->definition()};
		auto const reach{0.5 * std::max(state.span(0.0), state.span(1.0)) + std::max(state.sides[0].width, state.sides[1].width) + Margin};
		// the axis is no longer than the lines joining its points, which is good enough to tell the road is nowhere near
		auto const points{curve_points(state.axis)};
		if (auto const &middle{road->location()}; glm::distance(glm::dvec2{middle.x, middle.z}, glm::dvec2{Point.x, Point.z}) > halfOfLines(points) + reach + road_busbay::deepest + 10.0)
			continue;
		auto const parameter{nearest_parameter(state, Point)};
		auto const position{curve_point(points, parameter)};
		auto const distance{glm::distance(glm::dvec2{position.x, position.z}, glm::dvec2{Point.x, Point.z})};
		// roads passing over or under the point don't count
		if (distance > reach + road_busbay::deepest || std::abs(position.y - Point.y) > Storey)
			continue;
		if (distance > reach && distance > reach + busbay_beside(*road, Point, parameter))
			continue;
		if (distance < best)
		{
			best = distance;
			result = road;
		}
	}
	return result;
}

junction_node *editor_road::nearest_junction(glm::dvec3 const &Point, double const Storey)
{
	junction_node *result{nullptr};
	double best{std::numeric_limits<double>::max()};
	for (auto *junction : simulation::Junctions.sequence())
	{
		if (junction == nullptr || junction->m_editorremoved)
			continue;
		auto const &state{junction->definition()};
		// the junction takes the ground up to the ends of the roads it's made for
		double reach{0.0};
		for (auto const &arm : state.arms)
			reach = std::max(reach, glm::distance(glm::dvec2{arm.position.x, arm.position.z}, glm::dvec2{state.centre.x, state.centre.z}));
		auto const distance{glm::distance(glm::dvec2{state.centre.x, state.centre.z}, glm::dvec2{Point.x, Point.z})};
		if (distance > reach || std::abs(state.centre.y - Point.y) > Storey || distance > best)
			continue;
		best = distance;
		result = junction;
	}
	return result;
}

namespace
{

// the end of a road with nothing attached nearer to specified point than Best, if there's one; Best and Result are made to go by it
void findAxisEnd(road_node &Road, glm::dvec3 const &Point, double &Best, editor_road::loose_end &Result)
{
	auto const &state{Road.definition()};
	for (auto const atend : {false, true})
	{
		auto const position{axis_end(state, atend)};
		auto const distance{glm::distance(glm::dvec2{position.x, position.z}, glm::dvec2{Point.x, Point.z})};
		if (distance > Best || std::abs(position.y - Point.y) > 3.0 || false == roads_at(position, &Road).empty() || false == junctions_at(position).empty())
			continue;
		Best = distance;
		Result = editor_road::loose_end{};
		Result.road = &Road;
		Result.atend = atend;
		Result.position = position;
		Result.outwards = (atend ? state.tangent(1.0) : -state.tangent(0.0));
	}
}

// one of the two roadways a road ends with, of the lanes going against its axis (Half: 1) or along it (2)
editor_road::loose_end roadwayEnd(road_node &Road, bool const Atend, int const Half, glm::dvec3 const &Position, float const Lanewidth)
{
	auto const &state{Road.definition()};
	editor_road::loose_end result;
	result.road = &Road;
	result.atend = Atend;
	result.position = Position;
	result.outwards = (Atend ? state.tangent(1.0) : -state.tangent(0.0));
	// the first of the points is the roadway of the lanes going against the axis
	result.half = (Half == 1 ? -1 : 1);
	auto const lanes{state.lanes_at(Atend ? 1 : 0, Half != 1)};
	// lanes which leave the road there go along the axis of the road carrying them on, the ones which come to it go against that axis
	auto const leaving{(Half == 2) == Atend};
	result.forward = (leaving ? lanes : 0);
	result.backward = (leaving ? 0 : lanes);
	result.width = Lanewidth;
	return result;
}

// a road which keeps its two directions apart can be carried on as two roads, one for each of its roadways
void findRoadwayEnd(road_node &Road, glm::dvec3 const &Point, double &Best, editor_road::loose_end &Result)
{
	auto const &state{Road.definition()};
	for (auto const atend : {false, true})
	{
		auto const points{end_points(state, atend)};
		float lanewidth{0.f};
		if (points.size() < 3 || state.median_width(atend ? 1.0 : 0.0) < 0.5 || false == editor_road::lane_width(state, atend ? 1.0 : 0.0, lanewidth))
			continue;
		// the whole end has to be loose
		if (false == roads_at(points[0], &Road).empty() || false == junctions_at(points[0]).empty())
			continue;
		for (int half = 1; half <= 2; ++half)
		{
			auto const &position{points[half]};
			auto const distance{glm::distance(glm::dvec2{position.x, position.z}, glm::dvec2{Point.x, Point.z})};
			if (distance > Best || std::abs(position.y - Point.y) > 3.0 || false == roads_at(position, &Road).empty())
				continue;
			Best = distance;
			Result = roadwayEnd(Road, atend, half, position, lanewidth);
		}
	}
}

// the same for an arm of a junction
void findArmEnd(junction_node &Junction, glm::dvec3 const &Point, double &Best, editor_road::loose_end &Result)
{
	for (auto const &arm : Junction.definition().arms)
	{
		auto const distance{glm::distance(glm::dvec2{arm.position.x, arm.position.z}, glm::dvec2{Point.x, Point.z})};
		if (distance > Best || std::abs(arm.position.y - Point.y) > 3.0 || false == roads_at(arm.position, nullptr).empty())
			continue;
		Best = distance;
		Result = editor_road::loose_end{};
		Result.junction = &Junction;
		Result.position = arm.position;
		Result.outwards = glm::dvec3{arm.direction.x, 0.0, arm.direction.y};
		// a road leading away from the junction has the lanes going out of it as the ones going along its axis
		Result.forward = arm.outgoing;
		Result.backward = arm.incoming;
		Result.width = arm.width;
	}
}

} // namespace

editor_road::loose_end editor_road::find_end(glm::dvec3 const &Point, double const Radius, bool const Junctions)
{
	loose_end result;
	double best{Radius};
	for (auto *road : simulation::Roads.sequence())
	{
		if (road == nullptr || road->m_editorremoved)
			continue;
		findAxisEnd(*road, Point, best, result);
		findRoadwayEnd(*road, Point, best, result);
	}
	if (false == Junctions)
		return result;
	for (auto *junction : simulation::Junctions.sequence())
	{
		if (junction == nullptr || junction->m_editorremoved)
			continue;
		findArmEnd(*junction, Point, best, result);
	}
	return result;
}

namespace
{

// straight road, cut into pieces of reasonable length
std::vector<segment_data> straightPieces(glm::dvec3 const &Start, glm::dvec3 const &End)
{
	std::vector<segment_data> pieces;
	auto const count{std::max(1, static_cast<int>(std::ceil(glm::distance(Start, End) / kPieceLength)))};
	for (int i = 0; i < count; ++i)
	{
		segment_data piece;
		piece.points[segment_data::point::start] = glm::mix(Start, End, static_cast<double>(i) / count);
		piece.points[segment_data::point::end] = glm::mix(Start, End, static_cast<double>(i + 1) / count);
		pieces.emplace_back(piece);
	}
	return pieces;
}

// a road with both its ends tied, which leaves a single curve with the tangents set. returns: nothing if there's no reasonable
// road to make, with the reason in Error
std::vector<segment_data> tiedPieces(glm::dvec3 const &Start, glm::dvec2 const &Direction, glm::dvec3 const &Target, glm::dvec2 const &Enddirection, road_limits const &Limits,
                                      double const Tightest, std::string &Error)
{
	std::vector<segment_data> pieces;
	glm::dvec2 const chord{Target.x - Start.x, Target.z - Start.z};
	auto const span{glm::length(chord)};
	if (glm::dot(Direction, chord) < Limits.tied_lead * span || glm::dot(Enddirection, chord) < Limits.tied_lead * span)
	{
		Error = "The road would have to turn back to meet the end";
		return pieces;
	}
	auto const rise{(Target.y - Start.y) / 3.0};
	segment_data piece;
	piece.points[segment_data::point::start] = Start;
	piece.points[segment_data::point::end] = Target;
	piece.points[segment_data::point::control1] = glm::dvec3{Direction.x * span / 3.0, rise, Direction.y * span / 3.0};
	piece.points[segment_data::point::control2] = glm::dvec3{-Enddirection.x * span / 3.0, -rise, -Enddirection.y * span / 3.0};
	auto const radius{tightest_radius(piece)};
	if (radius == 0.0)
		return straightPieces(Start, Target);
	if (radius < Tightest)
	{
		Error = "The bend is too tight";
		return pieces;
	}
	piece.radius = static_cast<float>(radius);
	pieces.emplace_back(piece);
	return pieces;
}

} // namespace

std::vector<segment_data> editor_road::plan(glm::dvec3 const &Start, glm::dvec2 const *Direction, glm::dvec3 const &Target, glm::dvec2 const *Enddirection, bool const Straight,
                                            road_surface_type const Type, double const Halfwidth, std::string &Error, bool const Exact)
{
	std::vector<segment_data> pieces;
	glm::dvec2 const chord{Target.x - Start.x, Target.z - Start.z};
	auto const span{glm::length(chord)};
	auto const limits{road_limits_for(Type)};
	auto const tightest{editor_road_limits::tightest_bend(limits, Halfwidth)};
	if (span < limits.shortest_road)
	{
		Error = "Too short";
		return pieces;
	}
	if (Direction != nullptr && Enddirection != nullptr)
		return tiedPieces(Start, *Direction, Target, *Enddirection, limits, tightest, Error);
	if (Direction == nullptr && Enddirection != nullptr)
	{
		// only the far end is tied: the same road as the one leading back from there, turned around
		glm::dvec2 const back{-*Enddirection};
		auto reversed{plan(Target, &back, Start, nullptr, Straight, Type, Halfwidth, Error, Exact)};
		for (auto &piece : reversed)
		{
			std::swap(piece.points[segment_data::point::start], piece.points[segment_data::point::end]);
			std::swap(piece.points[segment_data::point::control1], piece.points[segment_data::point::control2]);
		}
		std::ranges::reverse(reversed);
		return reversed;
	}
	if (Direction == nullptr)
		return straightPieces(Start, Target);

	// the road leaves the start in set direction, and reaches the target with an arc
	auto const forward{*Direction};
	glm::dvec2 const left{forward.y, -forward.x};
	auto const along{glm::dot(chord, forward)};
	auto const side{glm::dot(chord, left)};
	// a road just off straight ahead is made straight, unless it's asked for as it is (Alt): then only one practically on the line
	if (Straight || std::abs(side) < (Exact ? 1e-4 : 0.02) * span)
	{
		if (along < limits.shortest_road)
		{
			Error = "The target is behind the start";
			return pieces;
		}
		return straightPieces(Start, glm::dvec3{Start.x + forward.x * along, Target.y, Start.z + forward.y * along});
	}
	auto const turn{2.0 * std::atan2(side, along)}; // positive to the left
	auto const radius{span * span / (2.0 * side)}; // likewise
	if (std::abs(turn) > limits.widest_turn)
	{
		Error = "The road would have to turn back to reach the target";
		return pieces;
	}
	if (std::abs(radius) < tightest)
	{
		Error = "The bend is too tight";
		return pieces;
	}
	glm::dvec2 const start{Start.x, Start.z};
	auto const centre{start + left * radius};
	auto const count{std::max(1, static_cast<int>(std::ceil(std::max(std::abs(turn) / kPieceTurn, std::abs(radius * turn) / kPieceLength))))};
	auto const handle{4.0 / 3.0 * std::tan(std::abs(turn) / count / 4.0) * std::abs(radius)};
	auto const rise{(Target.y - Start.y) / count};
	for (int i = 0; i < count; ++i)
	{
		auto const angle0{turn * i / count};
		auto const angle1{turn * (i + 1) / count};
		auto const point0{centre - left * (radius * std::cos(angle0)) + forward * (radius * std::sin(angle0))};
		auto const point1{centre - left * (radius * std::cos(angle1)) + forward * (radius * std::sin(angle1))};
		auto const tangent0{forward * std::cos(angle0) + left * std::sin(angle0)};
		auto const tangent1{forward * std::cos(angle1) + left * std::sin(angle1)};
		segment_data piece;
		piece.points[segment_data::point::start] = glm::dvec3{point0.x, Start.y + rise * i, point0.y};
		piece.points[segment_data::point::end] = glm::dvec3{point1.x, Start.y + rise * (i + 1), point1.y};
		piece.points[segment_data::point::control1] = glm::dvec3{tangent0.x * handle, rise / 3.0, tangent0.y * handle};
		piece.points[segment_data::point::control2] = glm::dvec3{-tangent1.x * handle, -rise / 3.0, -tangent1.y * handle};
		piece.radius = static_cast<float>(std::abs(radius));
		pieces.emplace_back(piece);
	}
	// the arc is worked out from the start, make sure it ends exactly at the target
	pieces.back().points[segment_data::point::end] = Target;
	return pieces;
}

double editor_road::planar_length(segment_data const &Path)
{
	auto const whole{subpath(Path, 0.0, 1.0)};
	auto const &p0{whole.points[segment_data::point::start]};
	auto const &p3{whole.points[segment_data::point::end]};
	if (whole.points[segment_data::point::control1] == glm::dvec3{0.0} && whole.points[segment_data::point::control2] == glm::dvec3{0.0})
		return glm::distance(glm::dvec2{p0.x, p0.z}, glm::dvec2{p3.x, p3.z});
	auto const p1{p0 + whole.points[segment_data::point::control1]};
	auto const p2{p3 + whole.points[segment_data::point::control2]};
	double length{0.0};
	glm::dvec2 previous{p0.x, p0.z};
	for (int i = 1; i <= 32; ++i)
	{
		auto const t{i / 32.0};
		auto const u{1.0 - t};
		auto const point{u * u * u * p0 + 3.0 * u * u * t * p1 + 3.0 * u * t * t * p2 + t * t * t * p3};
		glm::dvec2 const current{point.x, point.z};
		length += glm::distance(previous, current);
		previous = current;
	}
	return length;
}

double editor_road::end_grade(segment_data const &Path)
{
	if (auto const &control{Path.points[segment_data::point::control2]}; control != glm::dvec3{0.0})
	{
		auto const run{glm::length(glm::dvec2{control.x, control.z})};
		return run > 1e-6 ? -control.y / run : 0.0;
	}
	auto const length{planar_length(Path)};
	return length > 1e-6 ? (Path.points[segment_data::point::end].y - Path.points[segment_data::point::start].y) / length : 0.0;
}

std::vector<segment_data> editor_road::refine(std::vector<segment_data> const &Pieces, double const Length)
{
	std::vector<segment_data> result;
	for (auto const &piece : Pieces)
	{
		auto const count{std::max(1, static_cast<int>(std::ceil(planar_length(piece) / std::max(1.0, Length) - 0.01)))};
		for (int i = 0; i < count; ++i)
			result.emplace_back(count == 1 ? piece : subpath(piece, static_cast<double>(i) / count, static_cast<double>(i + 1) / count));
	}
	return result;
}

void editor_road::profile(std::vector<segment_data> &Pieces, std::vector<double> Heights, double const *Startgrade, double const *Endgrade)
{
	auto const count{Pieces.size()};
	if (count == 0 || Heights.size() != count + 1)
		return;
	std::vector<double> lengths(count);
	for (std::size_t i = 0; i < count; ++i)
		lengths[i] = std::max(0.01, planar_length(Pieces[i]));
	// the heights in between are evened out, so the road doesn't ride every dip. it's never lowered though,
	// as that would let the ground the heights were taken from come through the surface
	{
		auto const sampled{Heights};
		for (std::size_t i = 1; i < count; ++i)
			Heights[i] = std::max(sampled[i], 0.25 * sampled[i - 1] + 0.5 * sampled[i] + 0.25 * sampled[i + 1]);
	}
	std::vector<double> slopes(count);
	for (std::size_t i = 0; i < count; ++i)
		slopes[i] = (Heights[i + 1] - Heights[i]) / lengths[i];
	// slope at each joint is shared by the pieces on both its sides, which is what rounds the profile
	std::vector<double> grades(count + 1);
	grades.front() = (Startgrade != nullptr ? *Startgrade : slopes.front());
	grades.back() = (Endgrade != nullptr ? *Endgrade : slopes.back());
	for (std::size_t i = 1; i < count; ++i)
	{
		auto const before{slopes[i - 1]};
		auto const after{slopes[i]};
		if (before * after <= 0.0)
		{
			// a crest or a bottom
			grades[i] = 0.0;
			continue;
		}
		auto grade{(before * lengths[i] + after * lengths[i - 1]) / (lengths[i - 1] + lengths[i])};
		// kept from overshooting the heights the road is led through
		auto const limit{3.0 * std::min(std::abs(before), std::abs(after))};
		grades[i] = std::clamp(grade, -limit, limit);
	}
	for (std::size_t i = 0; i < count; ++i)
	{
		auto &piece{Pieces[i]};
		auto &start{piece.points[segment_data::point::start]};
		auto &end{piece.points[segment_data::point::end]};
		auto &control1{piece.points[segment_data::point::control1]};
		auto &control2{piece.points[segment_data::point::control2]};
		start.y = Heights[i];
		end.y = Heights[i + 1];
		if (control1 == glm::dvec3{0.0} && control2 == glm::dvec3{0.0})
		{
			if (std::abs(grades[i] - slopes[i]) < 1e-4 && std::abs(grades[i + 1] - slopes[i]) < 1e-4)
				continue; // even slope, the piece stays a plain straight
			// a straight needs its control points spelled out to bend up or down
			control1 = (end - start) / 3.0;
			control2 = (start - end) / 3.0;
		}
		control1.y = grades[i] * glm::length(glm::dvec2{control1.x, control1.z});
		control2.y = -grades[i + 1] * glm::length(glm::dvec2{control2.x, control2.z});
	}
}

bool editor_road::nearest_joint(glm::dvec3 const &Point, double const Radius, glm::dvec3 &Joint)
{
	auto best{Radius};
	bool found{false};
	for (auto const *road : simulation::Roads.sequence())
	{
		if (road == nullptr || road->m_editorremoved)
			continue;
		for (auto const atend : {false, true})
		{
			auto const position{axis_end(road->definition(), atend)};
			auto const distance{glm::distance(glm::dvec2{position.x, position.z}, glm::dvec2{Point.x, Point.z})};
			if (distance > best || std::abs(position.y - Point.y) > 3.0)
				continue;
			best = distance;
			Joint = position;
			found = true;
		}
	}
	return found;
}

void editor_road::each_joint(function_ref<void(glm::dvec3 const &)> const Visit)
{
	for (auto const *road : simulation::Roads.sequence())
	{
		if (road == nullptr || road->m_editorremoved)
			continue;
		Visit(axis_end(road->definition(), false));
		Visit(axis_end(road->definition(), true));
	}
}

std::vector<editor_road::piece_end> editor_road::ends_at(glm::dvec3 const &Point)
{
	std::vector<piece_end> result;
	for (auto *road : simulation::Roads.sequence())
	{
		if (road == nullptr || road->m_editorremoved)
			continue;
		for (auto const atend : {false, true})
			if (glm::distance(axis_end(road->definition(), atend), Point) < kSamePoint)
				result.push_back({road, atend});
	}
	return result;
}

std::vector<std::pair<junction_node *, std::size_t>> editor_road::arms_at(glm::dvec3 const &Point)
{
	std::vector<std::pair<junction_node *, std::size_t>> result;
	for (auto *junction : simulation::Junctions.sequence())
	{
		if (junction == nullptr || junction->m_editorremoved)
			continue;
		auto const &arms{junction->definition().arms};
		for (std::size_t arm = 0; arm < arms.size(); ++arm)
			if (glm::distance(arms[arm].position, Point) < kSamePoint)
				result.emplace_back(junction, arm);
	}
	return result;
}

namespace
{

// a road joining the end of a piece, its lanes and the width between its directions there
struct NextRoad
{
	road_node *road;
	road_node::state layout;
	bool atend;
	int end;
	int arriving; // lanes of it heading for the place they meet
	int leaving; // and the ones leading away from it
	float gap;
};

// where traffic lights are, of more lanes than one the inner one is for turning left, unless it was told what it's for
void giveLeftLane(junction_node::state &Junction, std::size_t const Index)
{
	auto &arm{Junction.arms[Index]};
	if (arm.incoming < 2 || false == Junction.has_left_exit(Index))
		return;
	if (arm.turns.empty())
		arm.turns.emplace_back(0);
	if (arm.turns.front() == 0)
		arm.turns.front() = junction_node::turn_left;
}

// fits what an end of a road piece joins to the lanes of the piece
class EndFitter
{
  public:
	EndFitter(road_node const &Road, bool const Atend, editor_road::record &Record, std::string &Notes)
	    : piece{Road}, record{Record}, notes{Notes}, layout{Road.definition()}, position{axis_end(layout, Atend)}, end{Atend ? 1 : 0}, arriving{layout.lanes_at(end, Atend)},
	      leaving{layout.lanes_at(end, false == Atend)}, evenlanes{editor_road::lane_width(layout, Atend ? 1.0 : 0.0, lanewidth)}, gap{static_cast<float>(layout.median_width(Atend ? 1.0 : 0.0))}
	{
	}

	void fit()
	{
		if (auto const junctions{editor_road::arms_at(position)}; false == junctions.empty())
		{
			// a junction is made for the lanes of the road at each arm
			for (auto const &[junction, index] : junctions)
				fitArm(*junction, index);
			return;
		}
		auto const neighbours{roads_at(position, &piece)};
		if (neighbours.size() != 1)
			return;
		auto const next{nextRoad(*neighbours.front())};
		if (next.arriving == leaving && next.leaving == arriving)
			fitWidth(next);
		else
			fitLanes(next);
	}

  private:
	void fitArm(junction_node &Junction, std::size_t const Index)
	{
		auto state{Junction.definition()};
		auto &arm{state.arms[Index]};
		if (arm.incoming == arriving && arm.outgoing == leaving && std::abs(arm.width - lanewidth) < 0.001f && std::abs(arm.median - gap) < 0.001f)
			return;
		if (false == evenlanes)
		{
			notes += format(STR_C("Lanes of \"%s\" differ in width, and a junction takes roads with lanes of the same width"), piece.name().c_str()) + ". ";
			return;
		}
		if (false == editor_road::can_edit(Junction, &reason))
		{
			notes += format(STR_C("\"%s\" wasn't fitted: %s"), Junction.name().c_str(), STR(reason).c_str()) + ". ";
			return;
		}
		auto const before{arm.incoming};
		arm.incoming = arriving;
		arm.outgoing = leaving;
		arm.width = lanewidth;
		arm.median = gap;
		if (state.control == junction_node::traffic_control::lights)
		{
			// the only lane left isn't kept for the left turn, and one of the lanes added may be
			if (arriving == 1 && before > 1 && false == arm.turns.empty() && arm.turns.front() == junction_node::turn_left)
				arm.turns.clear();
			else if (before < 2)
				giveLeftLane(state, Index);
		}
		remember(record, &Junction);
		editor_road::apply(std::vector<std::pair<junction_node *, junction_node::state>>{{&Junction, state}});
	}

	NextRoad nextRoad(road_node &Road) const
	{
		auto const &state{Road.definition()};
		auto const atend{glm::distance(axis_end(state, true), position) < kSamePoint};
		auto const there{atend ? 1 : 0};
		return {&Road, state, atend, there, state.lanes_at(there, atend), state.lanes_at(there, false == atend), static_cast<float>(state.median_width(atend ? 1.0 : 0.0))};
	}

	// the two directions of the road led as far apart at its end as the piece has them there; Divided: it keeps them apart already
	void takeMedian(road_node::state &State, int const End, bool const Divided) const
	{
		if (false == Divided)
		{
			State.median.type = layout.median.type;
			State.median.material = layout.median.material;
			State.median.width = {0.f, 0.f};
		}
		State.median.width[End] = gap;
	}

	// the same lanes: the neighbour is made as wide as the piece where they meet, and gets to that width along its length
	void fitWidth(NextRoad const &Next)
	{
		auto const width{layout.width(end) * layout.taper[end]};
		auto const nextwidth{Next.layout.width(Next.end)};
		if (std::abs(width - nextwidth * Next.layout.taper[Next.end]) < 0.001 && std::abs(gap - Next.gap) < 0.001f)
			return;
		if (false == editor_road::can_edit(*Next.road, &reason))
		{
			notes += format(STR_C("\"%s\" wasn't fitted: %s"), Next.road->name().c_str(), STR(reason).c_str()) + ". ";
			return;
		}
		auto state{Next.layout};
		state.taper[Next.end] = std::clamp(static_cast<float>(width / nextwidth), 0.25f, 4.f);
		// and it leads its two directions as far apart as the piece has them there
		if (std::abs(gap - Next.gap) >= 0.001f)
			takeMedian(state, Next.end, Next.layout.divided());
		remember(record, Next.road);
		editor_road::apply(std::vector<std::pair<road_node *, road_node::state>>{{Next.road, state}});
	}

	// other lanes: the neighbour is led from the lanes it has to the lanes of the piece. a long one gives up its end for that,
	// which is made a piece of its own; a short one, or one which changes its lanes already, does it along its whole length
	void fitLanes(NextRoad const &Next)
	{
		if (float nextlanewidth{0.f}; false == evenlanes || false == editor_road::lane_width(Next.layout, Next.atend ? 1.0 : 0.0, nextlanewidth))
		{
			notes += format(STR_C("Lanes of \"%s\" differ in width, and a road changes the number of its lanes only if they're all as wide"), (evenlanes ? Next.road->name() : piece.name()).c_str()) + ". ";
			return;
		}
		if (false == editor_road::can_edit(*Next.road, &reason))
		{
			notes += format(STR_C("The lanes next to \"%s\" weren't fitted: %s"), piece.name().c_str(), STR(reason).c_str()) + ". ";
			return;
		}
		if (auto *stretch{cutStretch(Next)}; stretch != nullptr)
			leadLanes(Next, *stretch);
	}

	// the part of the neighbour its lanes change along, none when it couldn't be cut
	road_node *cutStretch(NextRoad const &Next)
	{
		if (Next.layout.changing() || false == (Next.layout.length() > 1.5 * kTransitionLength))
			return Next.road;
		auto const lengths{stations(Next.layout)};
		auto *rest{editor_road::split(*Next.road, parameter_at(lengths, Next.atend ? lengths.back() - kTransitionLength : kTransitionLength))};
		if (rest == nullptr)
		{
			notes += format(STR_C("\"%s\" couldn't be cut for the lanes to change"), Next.road->name().c_str()) + ". ";
			return nullptr;
		}
		// the neighbour goes on record the way it was before the cut
		if (std::ranges::none_of(record.roads, [&Next](std::pair<road_node *, road_node::state> const &Entry) { return Entry.first == Next.road; }))
			record.roads.emplace_back(Next.road, Next.layout);
		record.roads_created.emplace_back(rest);
		// the part past the cut is the one at the end of the neighbour
		return Next.atend ? rest : Next.road;
	}

	void leadLanes(NextRoad const &Next, road_node &Stretch)
	{
		auto state{Stretch.definition()};
		// the end the stretch shares with the piece gets the lanes of the piece, the other one keeps what it has
		std::array<std::array<int, 2>, 2> counts{{{state.lanes_at(0, true), state.lanes_at(0, false)}, {state.lanes_at(1, true), state.lanes_at(1, false)}}};
		// the lanes of the piece leading away from where they meet are the ones of the stretch heading for it
		counts[Next.end][0] = (Next.atend ? leaving : arriving);
		counts[Next.end][1] = (Next.atend ? arriving : leaving);
		if (false == state.lanes.empty())
			state.lanewidth = state.lanes.front().width;
		state.lanes_between(counts[0][0], counts[0][1], counts[1][0], counts[1][1]);
		if (state.lanes_at(Next.end, true) != counts[Next.end][0] || state.lanes_at(Next.end, false) != counts[Next.end][1])
		{
			notes += format(STR_C("The lanes of \"%s\" can't be led on to the road next to it"), piece.name().c_str()) + ". ";
			return;
		}
		// and it's as wide there as the piece is, with its directions as far apart
		state.taper[Next.end] = std::clamp(lanewidth / state.lanes.front().width, 0.25f, 4.f);
		if (std::abs(gap - Next.gap) >= 0.001f)
			takeMedian(state, Next.end, state.divided());
		if (&Stretch == Next.road)
			remember(record, Next.road);
		editor_road::apply(std::vector<std::pair<road_node *, road_node::state>>{{&Stretch, state}});
	}

	road_node const &piece;
	editor_road::record &record;
	std::string &notes;
	road_node::state const &layout; // of the piece
	glm::dvec3 position; // of the end
	int end;
	int arriving; // lanes heading for this end of the piece
	int leaving; // and the ones leading away from it
	float lanewidth{0.f};
	bool evenlanes; // all as wide
	float gap; // between the two directions
	std::string reason;
};

} // namespace

void editor_road::settle(road_node const &Road, record &Record, std::string &Notes)
{
	for (auto const atend : {false, true})
	{
		if (Road.m_editorremoved)
			return;
		EndFitter{Road, atend, Record, Notes}.fit();
	}
}

bool editor_road::lane_width(road_node::state const &State, double const T, float &Width)
{
	if (State.lanes.empty())
		return false;
	for (auto const &lane : State.lanes)
		if (std::abs(lane.width - State.lanes.front().width) > 0.005f)
			return false;
	Width = static_cast<float>(State.lanes.front().width * State.scale(T));
	return true;
}

namespace
{

// how far a junction takes the road back along it and ahead of the centre. Halfwidths: of the road and of the one leaving it,
// Reach: how far it is on a straight road
std::array<double, 2> junctionReaches(road_node::state const &Layout, double const T, glm::dvec2 const &Centre, glm::dvec2 const &Direction, glm::dvec2 const &Along,
                                       std::array<double, 2> const &Halfwidths, double const Reach)
{
	std::array<double, 2> reaches{Reach, Reach};
	glm::dvec2 ringcentre{0.0};
	if (double ringradius{0.0}; Layout.roundabout && ring_circle(Layout, T, ringcentre, ringradius))
	{
		// the ring bends away from a road leaving it to the outside, so their edges meet sooner than on a straight road; and a road
		// leaving at a slant meets the edge of the ring sooner on the side it leans away from. the room of a straight road, measured
		// on the side the road leans towards, is the most a side takes
		for (int side = 0; side < 2; ++side)
		{
			auto const room{editor_ring::edge_room(ringcentre, ringradius, Centre, Direction, side == 0 ? -Along : Along, Halfwidths[0], Halfwidths[1])};
			if (room >= 0.0)
				reaches[side] = std::min(Reach, room + kCornerRoom);
		}
	}
	return reaches;
}

// what's left of the pieces a junction made on Road takes the room of, once it's cut on both sides of the centre
void keepRest(road_node &Road, std::array<road_cut, 2> const &Cuts, std::vector<road_node *> const &Consumed, editor_road::branch &Result)
{
	auto const &layout{Road.definition()};
	if (Cuts[0].road == &Road && Cuts[1].road == &Road)
	{
		Result.changes.emplace_back(&Road, part(layout, 0.0, Cuts[0].t));
		Result.added.emplace_back(part(layout, Cuts[1].t, 1.0));
	}
	else if (Cuts[0].road != &Road && Cuts[1].road != &Road)
	{
		Result.removed.emplace_back(&Road);
	}
	for (auto const &cut : Cuts)
	{
		if (cut.road == &Road && Cuts[0].road == Cuts[1].road)
			continue;
		// a cut at the very end the piece is kept from leaves it whole
		if (cut.keepstart ? cut.t < 0.999 : cut.t > 0.001)
			Result.changes.emplace_back(cut.road, cut.keepstart ? part(cut.road->definition(), 0.0, cut.t) : part(cut.road->definition(), cut.t, 1.0));
	}
	for (auto *piece : Consumed)
		Result.removed.emplace_back(piece);
}

// true if the roads a branch cuts short or takes out can be changed, with the reason why they can't in Error
bool canMakeRoom(editor_road::branch const &Branch, std::string &Error)
{
	std::string reason;
	for (auto const &[road, changed] : Branch.changes)
	{
		if (false == editor_road::can_edit(*road, &reason))
		{
			Error = format(STR_C("\"%s\" can't be changed: %s"), road->name().c_str(), STR(reason).c_str());
			return false;
		}
	}
	for (auto const *piece : Branch.removed)
	{
		if (false == editor_road::can_edit(*piece, &reason))
		{
			Error = format(STR_C("\"%s\" can't be changed: %s"), piece->name().c_str(), STR(reason).c_str());
			return false;
		}
	}

	return true;
}

} // namespace

bool editor_road::branch_from(road_node &Road, double const T, glm::dvec2 const &Direction, int const Incoming, int const Outgoing, float const Width, road_surface_type const Type, branch &Result,
                              std::string &Error)
{
	Result = branch{};
	auto const &layout{Road.definition()};
	auto const centre{layout.point(T)};
	auto const along{planar(layout.tangent(T))};
	auto const direction{glm::length(Direction) > 1e-9 ? glm::normalize(Direction) : glm::dvec2{0.0, 1.0}};
	// the sharper the angle the road leaves at, the further from the centre the edges of the roads part
	auto const angle{std::acos(std::clamp(std::abs(glm::dot(direction, along)), 0.0, 1.0))};
	if (angle < road_limits_for(Type).sharpest_branch)
	{
		Error = "The road would leave at too sharp an angle";
		return false;
	}
	if (layout.changing())
	{
		Error = format(STR_C("\"%s\" changes its lanes along the way, which leaves no place for a junction. Lead the road out of a piece next to it"), Road.name().c_str());
		return false;
	}
	float lanewidth{0.f};
	if (false == lane_width(layout, T, lanewidth))
	{
		Error = format(STR_C("Lanes of \"%s\" differ in width, and a junction takes roads with lanes of the same width"), Road.name().c_str());
		return false;
	}
	auto const halfwidth{0.5 * (layout.forward + layout.backward) * lanewidth + 0.5 * layout.median_width(T)};
	auto const branchhalfwidth{0.5 * (Incoming + Outgoing) * Width};
	auto const reach{edge_reach(halfwidth, branchhalfwidth, angle) + kCornerRoom};
	auto const branchreach{edge_reach(branchhalfwidth, halfwidth, angle) + (Type != layout.surfacetype ? kSurfaceChangeRoom : kCornerRoom)};
	auto const reaches{junctionReaches(layout, T, glm::dvec2{centre.x, centre.z}, direction, along, {halfwidth, branchhalfwidth}, reach)};

	// where the road is cut on both sides of the centre
	std::array<road_cut, 2> cuts;
	std::vector<road_node *> consumed;
	if (false == follow(Road, T, false, reaches[0], cuts[0], consumed, Error) || false == follow(Road, T, true, reaches[1], cuts[1], consumed, Error))
		return false;
	if (cuts[0].road == cuts[1].road && cuts[0].road != &Road)
	{
		Error = "The road is too short for a junction";
		return false;
	}
	keepRest(Road, cuts, consumed, Result);
	if (false == canMakeRoom(Result, Error))
		return false;

	// the junction: the road on both its sides, and the one leaving
	auto &junction{Result.layout};
	junction.centre = centre;
	for (auto const &cut : cuts)
	{
		junction_node::arm_data arm;
		if (false == cut_arm(cut, arm))
		{
			Error = format(STR_C("Lanes of \"%s\" differ in width, and a junction takes roads with lanes of the same width"), cut.road->name().c_str());
			return false;
		}
		junction.arms.emplace_back(arm);
	}
	junction_node::arm_data arm;
	arm.position = centre + glm::dvec3{direction.x, 0.0, direction.y} * branchreach;
	arm.direction = direction;
	arm.incoming = Incoming;
	arm.outgoing = Outgoing;
	arm.width = Width;
	junction.arms.emplace_back(arm);
	Result.arm = junction.arms.size() - 1;
	dress(junction, layout);
	if (layout.roundabout)
	{
		// the traffic going around goes ahead of the traffic joining it
		for (auto &entry : junction.arms)
			entry.priority = junction_node::right_of_way::priority;
		junction.arms.back().priority = junction_node::right_of_way::yield;
	}
	junction.normalize();
	return true;
}

void editor_road::regulate(junction_node::state &Junction, junction_node::traffic_control const Control)
{
	using enum junction_node::right_of_way;
	Junction.control = Control;
	auto &arms{Junction.arms};
	// who goes first stays as it was set: only the signs go
	if (Control == junction_node::traffic_control::none)
		return;
	if (std::ranges::all_of(arms, [](junction_node::arm_data const &Arm) { return Arm.priority == none; }))
	{
		std::vector<junction_signals::Arm> roads;
		for (auto const &arm : arms)
			roads.emplace_back(arm.direction, arm.incoming, arm.outgoing);
		auto const main{junction_signals::MainArms(roads)};
		for (std::size_t index = 0; index < arms.size(); ++index)
			arms[index].priority = (main[index] ? priority : yield);
	}
	if (Control == junction_node::traffic_control::lights)
	{
		for (std::size_t index = 0; index < arms.size(); ++index)
		{
			arms[index].stopline = arms[index].stopline || arms[index].incoming > 0;
			giveLeftLane(Junction, index);
		}
	}
}

bool editor_road::branch_from(junction_node &Junction, glm::dvec2 const &Direction, int const Incoming, int const Outgoing, float const Width, road_surface_type const Type, branch &Result,
                              std::string &Error)
{
	Result = branch{};
	auto const &layout{Junction.definition()};
	if (layout.arms.size() >= 4)
	{
		Error = "The junction has four roads already";
		return false;
	}
	if (std::string reason; false == can_edit(Junction, &reason))
	{
		Error = format(STR_C("\"%s\" can't be changed: %s"), Junction.name().c_str(), STR(reason).c_str());
		return false;
	}
	auto const direction{glm::length(Direction) > 1e-9 ? glm::normalize(Direction) : glm::dvec2{0.0, 1.0}};
	auto const halfwidth{0.5 * (Incoming + Outgoing) * Width};
	// the roads which are there stay where they are, so the new one has to fit between them
	auto const room{Type != junction_surface(layout) ? kSurfaceChangeRoom : kCornerRoom};
	auto reach{room};
	for (std::size_t idx = 0; idx < layout.arms.size(); ++idx)
	{
		auto const &other{layout.arms[idx]};
		auto const angle{std::acos(std::clamp(glm::dot(direction, other.direction), -1.0, 1.0))};
		if (angle < road_limits_for(Type).sharpest_branch)
		{
			Error = "The road would leave too close to another road of the junction";
			return false;
		}
		if (angle > kWidestCorner)
			continue;
		auto const otherhalfwidth{0.5 * layout.arm_width(idx)};
		if (auto const otherreach{glm::distance(glm::dvec2{other.position.x, other.position.z}, glm::dvec2{layout.centre.x, layout.centre.z})}; edge_reach(otherhalfwidth, halfwidth, angle) > otherreach - 0.5)
		{
			Error = "There's no room for the road between the roads the junction has; lead it out at a wider angle to them";
			return false;
		}
		reach = std::max(reach, edge_reach(halfwidth, otherhalfwidth, angle) + room);
	}
	Result.junction = &Junction;
	Result.layout = layout;
	junction_node::arm_data arm;
	arm.position = layout.centre + glm::dvec3{direction.x, 0.0, direction.y} * reach;
	arm.direction = direction;
	arm.incoming = Incoming;
	arm.outgoing = Outgoing;
	arm.width = Width;
	if (layout.control != junction_node::traffic_control::none)
	{
		// a road led into a junction with signs or lights is one of its side roads
		arm.priority = junction_node::right_of_way::yield;
		arm.stopline = (layout.control == junction_node::traffic_control::lights && Incoming > 0);
	}
	Result.layout.arms.emplace_back(arm);
	Result.arm = Result.layout.arms.size() - 1;
	Result.layout.normalize();
	if (layout.control == junction_node::traffic_control::lights)
	{
		// the new road, and the ones which only now have where to turn left
		for (std::size_t idx = 0; idx < Result.layout.arms.size(); ++idx)
		{
			if (idx == Result.arm || false == layout.has_left_exit(idx))
				giveLeftLane(Result.layout, idx);
		}
	}
	return true;
}

junction_node *editor_road::carry_out(branch const &Branch, record &Record)
{
	if (Branch.junction != nullptr)
	{
		remember(Record, Branch.junction);
		apply(std::vector<std::pair<junction_node *, junction_node::state>>{{Branch.junction, Branch.layout}});
		return Branch.junction;
	}
	// room is made first, so nothing gets joined with what's about to go
	remove(Branch.removed);
	Record.roads_removed.insert(Record.roads_removed.end(), Branch.removed.begin(), Branch.removed.end());
	for (auto const &[road, changed] : Branch.changes)
		remember(Record, road);
	apply(Branch.changes);
	auto const added{create(Branch.added)};
	Record.roads_created.insert(Record.roads_created.end(), added.begin(), added.end());
	auto const junctions{create(std::vector<junction_node::state>{Branch.layout})};
	if (junctions.empty())
		return nullptr;
	Record.junctions_created.emplace_back(junctions.front());
	return junctions.front();
}

namespace
{

// speed limit of the roads attached to a junction [km/h], and how far from the junction it reaches [m]: a car at this speed stops within that
constexpr float attachedSpeed{30.f};
constexpr double attachedStretch{40.0};
// a road isn't cut for the limit when less than this would be left of it [m]
constexpr double shortestRest{20.0};
// and what's missing of the stretch isn't made up for with the next piece when it's less than this [m]
constexpr double shortestStretch{10.0};

// lowers a speed limit, none if it isn't above 0, to the one of the roads at a junction. returns: true if it was changed
bool slowDown(float &Velocity)
{
	if (Velocity > 0.f && Velocity <= attachedSpeed)
		return false;
	Velocity = attachedSpeed;
	return true;
}

// the same for all the lanes of a road
bool slowDown(road_node::state &State)
{
	auto changed{slowDown(State.velocity)};
	for (auto &lane : State.lanes)
		changed = slowDown(lane.velocity) || changed;
	return changed;
}

// where roads got attached to a junction, by what an operation made
std::vector<glm::dvec3> newlyAttached(editor_road::record const &Record)
{
	std::vector<glm::dvec3> result;
	auto const add = [&result](glm::dvec3 const &Point) {
		if (std::ranges::none_of(result, [&Point](glm::dvec3 const &Other) { return glm::distance(Point, Other) < kSamePoint; }))
			result.emplace_back(Point);
	};
	for (auto const *junction : Record.junctions_created)
	{
		for (auto const &arm : junction->definition().arms)
			add(arm.position);
	}
	for (auto const *road : Record.roads_created)
	{
		for (auto const atend : {false, true})
		{
			if (auto const point{axis_end(road->definition(), atend)}; false == editor_road::arms_at(point).empty())
				add(point);
		}
	}
	return result;
}

// cuts the stretch of specified length at an end off a piece, unless the piece is too short for that or has other lanes at its end than at
// its start, which split() doesn't cut. returns: the piece with that end
road_node *cutStretch(editor_road::piece_end const &End, double const Stretch, editor_road::record &Record)
{
	auto const lengths{stations(End.road->definition())};
	if (lengths.back() < Stretch + shortestRest)
		return End.road;
	auto *rest{editor_road::split(*End.road, parameter_at(lengths, End.atend ? lengths.back() - Stretch : Stretch))};
	if (rest == nullptr)
		return End.road;
	Record.roads_created.emplace_back(rest);
	return End.atend ? rest : End.road;
}

// lowers the limit of the road at specified end, for so many metres of it, or for all of a piece which can't be cut. returns: the far end of
// the piece
glm::dvec3 slowPiece(editor_road::piece_end const &End, double const Stretch, editor_road::record &Record)
{
	auto const farEnd{axis_end(End.road->definition(), false == End.atend)};
	if (auto slowed{End.road->definition()}; false == slowDown(slowed) || false == editor_road::can_edit(*End.road, nullptr))
		return farEnd;
	if (std::ranges::find(Record.roads_created, End.road) == Record.roads_created.end())
		remember(Record, End.road);
	auto *stretch{cutStretch(End, Stretch, Record)};
	auto state{stretch->definition()};
	slowDown(state);
	editor_road::apply(std::vector<std::pair<road_node *, road_node::state>>{{stretch, state}});
	return farEnd;
}

} // namespace

void editor_road::slow_attached(record &Record)
{
	for (auto const &attached : newlyAttached(Record))
	{
		// a road is made of pieces, and the one at the junction may be shorter than the stretch
		auto ends{ends_at(attached)};
		for (auto left{attachedStretch}; left >= shortestStretch && ends.size() == 1;)
		{
			auto const *const piece{ends.front().road};
			auto const length{stations(piece->definition()).back()};
			auto const next{slowPiece(ends.front(), left, Record)};
			left -= length;
			ends = ends_at(next);
			std::erase_if(ends, [piece](piece_end const &End) { return End.road == piece; });
		}
	}
}

std::vector<road_node::state> editor_road::roundabout(glm::dvec3 const &Centre, double const Radius, road_node::state const &Layout, std::string_view const Island)
{
	std::vector<road_node::state> pieces;
	auto layout{Layout};
	// a single direction, going around with the middle on its left
	if (layout.forward < 1)
		layout.forward = std::max(1, layout.backward);
	layout.backward = 0;
	layout.missing = {};
	layout.lanes.clear();
	layout.changes.clear();
	layout.taper = {1.f, 1.f};
	layout.median.width = {0.f, 0.f};
	layout.roundabout = true;
	// barriers are put along a road which is there, they aren't a part of what the next roads get
	layout.barriers.clear();
	layout.busbays.clear();
	layout.bridges.clear();
	layout.normalize();
	auto const halfwidth{0.5 * layout.width()};
	if (Radius - halfwidth < 1.0)
		return pieces;
	if (false == Island.empty() && Island != "none")
	{
		// the island takes all that's inside the road
		layout.sides[0].type = road_node::side_type::sidewalk;
		layout.sides[0].width = static_cast<float>(Radius - halfwidth);
		layout.sides[0].material = Island;
	}
	else
	{
		layout.sides[0] = road_node::side_data{};
	}
	layout.banks[0] = road_node::bank_data{};
	// arcs short enough for a curve of this kind to pass for a circle
	int const count{Radius > 40.0 ? 8 : 4};
	auto const angle{2.0 * std::numbers::pi / count};
	auto const reach{4.0 / 3.0 * std::tan(0.25 * angle) * Radius};
	auto const point = [&](double const Angle) { return Centre + glm::dvec3{std::cos(Angle), 0.0, std::sin(Angle)} * Radius; };
	// the way the road goes at a point, with the angles going down
	auto const heading = [](double const Angle) { return glm::dvec3{std::sin(Angle), 0.0, -std::cos(Angle)}; };
	for (int index = 0; index < count; ++index)
	{
		auto const from{-angle * index};
		auto const to{-angle * (index + 1)};
		auto state{layout};
		state.axis = segment_data{};
		state.axis.points[segment_data::point::start] = point(from);
		state.axis.points[segment_data::point::control1] = heading(from) * reach;
		state.axis.points[segment_data::point::control2] = -heading(to) * reach;
		state.axis.points[segment_data::point::end] = point(to);
		state.axis.radius = static_cast<float>(Radius);
		pieces.emplace_back(state);
	}
	// the last piece ends exactly where the first one starts
	pieces.back().axis.points[segment_data::point::end] = pieces.front().axis.points[segment_data::point::start];
	return pieces;
}

namespace
{

// a piece of a road in the order of the road, laid along it or against it
struct chain_entry
{
	road_node *road{nullptr};
	bool reversed{false};
};

// the pieces making a road with the given one, in their order along it, up to the junctions, the forks and the loose ends
std::vector<chain_entry> ordered_chain(road_node &Road)
{
	std::vector<chain_entry> result{{&Road, false}};
	auto const known = [&](road_node const *Piece, std::vector<chain_entry> const &Found) {
		auto const same = [Piece](chain_entry const &Entry) { return Entry.road == Piece; };
		return std::ranges::any_of(result, same) || std::ranges::any_of(Found, same);
	};
	auto const walk = [&](bool const Forward) {
		std::vector<chain_entry> found;
		auto current{Forward ? result.back() : result.front()};
		for (int guard = 0; guard < 500; ++guard)
		{
			auto const point{axis_end(current.road->definition(), Forward != current.reversed)};
			auto const others{joined_at(point, current.road)};
			if (false == junctions_at(point).empty() || others.size() != 1 || known(others.front(), found))
				break;
			auto *next{others.front()};
			// the end of the next piece nearer the point is the one there, a short piece having both close
			auto const startthere{glm::distance(axis_end(next->definition(), false), point) <= glm::distance(axis_end(next->definition(), true), point)};
			chain_entry const entry{next, Forward ? false == startthere : startthere};
			found.push_back(entry);
			current = entry;
		}
		return found;
	};
	auto const ahead{walk(true)};
	auto behind{walk(false)};
	std::ranges::reverse(behind);
	behind.insert(behind.end(), result.begin(), result.end());
	behind.insert(behind.end(), ahead.begin(), ahead.end());
	return behind;
}

// from the axis to the outer edge of what's laid along the road
double outer_halfwidth(road_node::state const &State)
{
	auto const sides{std::max(State.sides[0].width, State.sides[1].width)};
	auto const kerbs{(State.kerbs[0] || State.kerbs[1]) ? State.kerbwidth : 0.f};
	return 0.5 * std::max(State.span(0.0), State.span(1.0)) + sides + kerbs;
}

// none of the paths of the track starts within its own length of the box of the road's axis, as rails_crossing() takes them: the road
// can't cross it, the paths of the scenery aren't gone through for it
bool far_from_road(TTrack const &Track, segment_data const &Axis)
{
	glm::dvec2 low{std::numeric_limits<double>::max()};
	glm::dvec2 high{-std::numeric_limits<double>::max()};
	// the curve within the box of its control points
	for (auto const &point : curve_points(Axis))
	{
		low = glm::min(low, glm::dvec2{point.x, point.z});
		high = glm::max(high, glm::dvec2{point.x, point.z});
	}
	for (int path = 0; path < track_rails::path_count(Track); ++path)
	{
		auto const &segment{track_rails::path_segment(Track, path)};
		auto const length{segment.GetLength()};
		if (length <= 0.0)
			continue;
		glm::dvec3 start;
		glm::dvec3 across;
		segment.plan_frame(0.0, start, across);
		if (start.x >= low.x - length && start.x <= high.x + length && start.z >= low.y - length && start.z <= high.y + length)
			return false;
	}
	return true;
}

// the line the pieces of a road run along, in short straight parts, and the box around it seen from above
struct road_line
{
	std::vector<std::pair<glm::dvec3, glm::dvec3>> parts;
	glm::dvec2 low{std::numeric_limits<double>::max()};
	glm::dvec2 high{-std::numeric_limits<double>::max()};

	bool far_from(glm::dvec3 const &Point, double const Margin) const
	{
		return Point.x < low.x - Margin || Point.x > high.x + Margin || Point.z < low.y - Margin || Point.z > high.y + Margin;
	}
};

road_line line_of(std::vector<level_crossing::road_piece> const &Pieces)
{
	road_line result;
	int const count{32};
	for (auto const &piece : Pieces)
	{
		auto const axis{curve_points(piece.axis)};
		glm::dvec3 previous;
		for (int i = 0; i <= count; ++i)
		{
			auto const point{curve_point(axis, static_cast<double>(i) / count)};
			result.low = glm::min(result.low, glm::dvec2{point.x, point.z});
			result.high = glm::max(result.high, glm::dvec2{point.x, point.z});
			if (i > 0)
				result.parts.emplace_back(previous, point);
			previous = point;
		}
	}
	return result;
}

// the place along the path near the given one, brought onto the road's axis where it crosses the path
double station_at_crossing(TSegment const &Segment, double Station, glm::dvec3 const &Crossing)
{
	auto const length{Segment.GetLength()};
	for (int k = 0; k < 6; ++k)
	{
		glm::dvec3 point;
		glm::dvec3 side;
		Segment.plan_frame(Station, point, side);
		glm::dvec2 const direction{side.z, -side.x};
		Station = std::clamp(Station + glm::dot(glm::dvec2{Crossing.x - point.x, Crossing.z - point.z}, direction), 0.0, length);
	}
	return Station;
}

// gathers the paths of the rail tracks the road crosses, each as it lies where it's crossed
class rail_finder
{
  public:
	explicit rail_finder(road_line const &Road) : m_road{Road} {}

	void search(TTrack const &Track, int const Path)
	{
		auto const &segment{track_rails::path_segment(Track, Path)};
		auto const length{segment.GetLength()};
		if (length <= 0.0)
			return;
		glm::dvec3 across;
		// tried at its start first: the points along a path far from the roads were worked out for nothing, for every path of the
		// scenery after every track edit
		glm::dvec3 start;
		segment.plan_frame(0.0, start, across);
		if (m_road.far_from(start, length))
			return;
		int const parts{24};
		std::vector<glm::dvec3> rail;
		for (int j = 0; j <= parts; ++j)
		{
			glm::dvec3 point;
			segment.plan_frame(length * j / parts, point, across);
			rail.push_back(point);
		}
		for (int j = 1; j <= parts; ++j)
			for (auto const &[from, to] : m_road.parts)
			{
				// along the road and along the path
				if (glm::dvec2 along{0.0}; lines_cross(from, to, rail[j - 1], rail[j], along.x, along.y))
					take(Track, Path, length * (j - 1 + along.y) / parts, glm::mix(from, to, along.x));
			}
	}

	std::vector<level_crossing::rail_track> const &found() const
	{
		return m_found;
	}

  private:
	// the path crossed near the place along it, at the point of the road
	void take(TTrack const &Track, int const Path, double const Near, glm::dvec3 const &Crossing)
	{
		auto const &segment{track_rails::path_segment(Track, Path)};
		auto const s{station_at_crossing(segment, Near, Crossing)};
		glm::dvec3 point;
		glm::dvec3 side;
		segment.plan_frame(s, point, side);
		// rails passing over or under the road don't make a level crossing
		if (std::abs(point.y - Crossing.y) > 3.0)
			return;
		if (std::ranges::any_of(m_taken, [&](auto const &Entry) { return Entry.first == &Track && std::abs(Entry.second - s) < 2.0; }))
			return;
		m_taken.emplace_back(&Track, s);
		auto rail{level_crossing::track_at(segment, s)};
		rail.name = Track.name();
		rail.source = &Track;
		rail.path = Path;
		rail.gauge = std::abs(Track.fTrackWidth);
		rail.head = Track.rail_dimensions().head;
		if (Path < static_cast<int>(Track.m_paths.size()))
			rail.radius = std::abs(Track.m_paths[Path].radius);
		rail.turnout = (Track.eType == tt_Switch || Track.eType == tt_Cross);
		m_found.push_back(rail);
	}

	road_line const &m_road;
	std::vector<std::pair<TTrack const *, double>> m_taken;
	std::vector<level_crossing::rail_track> m_found;
};

// the paths of the rail tracks the road crosses near the height of its axis, each as it lies where it's crossed
std::vector<level_crossing::rail_track> rails_crossing(std::vector<level_crossing::road_piece> const &Pieces)
{
	auto const road{line_of(Pieces)};
	rail_finder finder{road};
	for (auto const *track : simulation::Paths.sequence())
	{
		if (track == nullptr || track->m_editorremoved || (track->iCategoryFlag & 1) == 0)
			continue;
		for (int path = 0; path < track_rails::path_count(*track); ++path)
			finder.search(*track, path);
	}
	return finder.found();
}

// the same road with the same look, the axis included
bool same_state(road_node::state const &A, road_node::state const &B)
{
	auto const close = [](glm::dvec3 const &X, glm::dvec3 const &Y) { return glm::distance(X, Y) < 1e-4; };
	for (int i = 0; i < 4; ++i)
		if (false == close(A.axis.points[i], B.axis.points[i]))
			return false;
	if (std::abs(A.axis.rolls[0] - B.axis.rolls[0]) > 1e-3f || std::abs(A.axis.rolls[1] - B.axis.rolls[1]) > 1e-3f)
		return false;
	if (A.forward != B.forward || A.backward != B.backward || A.lanes.size() != B.lanes.size() || A.markings != B.markings || A.surface != B.surface || A.taper != B.taper || A.kerbs != B.kerbs || A.crossing != B.crossing ||
	    A.missing != B.missing || A.median.type != B.median.type || A.median.width != B.median.width || false == (A.banks[0] == B.banks[0]) || false == (A.banks[1] == B.banks[1]))
		return false;
	for (std::size_t i = 0; i < A.lanes.size(); ++i)
		if (A.lanes[i].width != B.lanes[i].width)
			return false;
	for (std::size_t side = 0; side < 2; ++side)
		if (A.sides[side].type != B.sides[side].type || A.sides[side].width != B.sides[side].width || A.sides[side].material != B.sides[side].material)
			return false;
	return true;
}

// a road with the rails it crosses: its pieces in their order, all laid along it, and what a level crossing is designed for
struct crossed_road
{
	std::vector<chain_entry> chain;
	std::vector<road_node::state> oriented;
	level_crossing::design_input input;
};

crossed_road crossed_by_rails(road_node &Road)
{
	crossed_road result{ordered_chain(Road), {}, {}};
	auto &input{result.input};
	for (auto const &entry : result.chain)
	{
		auto const &state{result.oriented.emplace_back(entry.reversed ? flipped(entry.road->definition()) : entry.road->definition())};
		input.pieces.emplace_back(state.axis, outer_halfwidth(state));
	}
	input.tracks = rails_crossing(input.pieces);
	if (input.tracks.empty())
		return result;
	// the crossing panels lying around the rails the road crosses
	glm::dvec2 low{std::numeric_limits<double>::max()};
	glm::dvec2 high{-std::numeric_limits<double>::max()};
	for (auto const &track : input.tracks)
	{
		input.narrow |= track.gauge < 1.3;
		low = glm::min(low, glm::dvec2{track.point.x, track.point.z} - glm::dvec2{40.0});
		high = glm::max(high, glm::dvec2{track.point.x, track.point.z} + glm::dvec2{40.0});
	}
	input.panels = editor_road::crossing_panels(low, high);
	return result;
}

// works out what a level crossing designed on a road changes of its pieces: nothing is touched before it's all known to be possible
class crossing_works
{
  public:
	crossing_works(crossed_road const &Road, level_crossing::design_result const &Design) : m_road{Road}, m_design{Design}, m_used(Road.chain.size(), false) {}

	// what's left of the pieces by the stretches together, two of which may lie on one piece: the first part of a piece stays its road's,
	// the others are roads of their own
	void keep_parts()
	{
		for (auto const &kept : level_crossing::kept_parts(m_design.pieces))
		{
			auto const rest{part(m_road.oriented[kept.source], kept.from, kept.to)};
			if (m_used[kept.source])
				m_created.push_back(rest);
			else
				change(m_road.chain[kept.source].road, rest);
			m_used[kept.source] = true;
		}
	}

	// what goes into the stretch: the pieces it reaches keep what's outside of it, the ones inside are laid again. false if one of them
	// can't be, with the reason in Refusal
	bool lay_stretch(double const From, double const To, std::string &Refusal)
	{
		std::vector<level_crossing::designed_piece const *> pieces;
		for (auto const &piece : m_design.pieces)
			if (auto const middle{middle_of(piece)}; middle >= From - 1e-6 && middle <= To + 1e-6)
				pieces.push_back(&piece);
		if (pieces.empty())
			return true;
		auto const first{pieces.front()->source};
		auto const last{pieces.back()->source};
		Refusal = refusal(first, last);
		if (false == Refusal.empty())
			return false;
		// the look of the road on either side, for the pieces laid again: the markings of the decks are left out, the rest goes as there
		auto const *before{look_before(*pieces.front())};
		auto const *after{look_after(*pieces.back())};
		auto const pool{free_roads(first, last)};
		std::size_t next{0};
		for (auto const *piece : pieces)
		{
			auto const early{middle_of(*piece) < 0.5 * (From + To)};
			auto const *nearer{early ? before : after};
			auto const *farther{early ? after : before};
			auto const state{laid(*piece, nearer != nullptr ? nearer : farther)};
			if (next < pool.size())
				change(pool[next++], state);
			else
				m_created.push_back(state);
		}
		m_removed.insert(m_removed.end(), pool.begin() + next, pool.end());
		return true;
	}

	bool empty() const
	{
		return m_changes.empty() && m_created.empty() && m_removed.empty();
	}
	std::vector<std::pair<road_node *, road_node::state>> const &changes() const
	{
		return m_changes;
	}
	std::vector<road_node::state> const &created() const
	{
		return m_created;
	}
	// the roads to be removed, given away
	std::vector<road_node *> take_removed()
	{
		return std::exchange(m_removed, {});
	}

  private:
	void change(road_node *Node, road_node::state const &State)
	{
		if (false == same_state(Node->definition(), State))
			m_changes.emplace_back(Node, State);
	}

	// the distance along the road to the middle of the piece
	double middle_of(level_crossing::designed_piece const &Piece) const
	{
		auto const &starts{m_design.starts};
		return starts[Piece.source] + 0.5 * (Piece.from + Piece.to) * (starts[Piece.source + 1] - starts[Piece.source]);
	}

	// why the pieces from the first to the last one can't be laid again, empty if they can
	std::string refusal(std::size_t const First, std::size_t const Last) const
	{
		for (auto index{First}; index <= Last; ++index)
		{
			if (std::string reason; false == editor_road::can_edit(*m_road.chain[index].road, &reason))
				return STR("the road can't be changed: ") + reason;
			if (m_road.oriented[index].changing())
				return "the road gains or loses lanes within 30 m of the rails: the road stays as it is";
		}
		return {};
	}

	// the road before the first piece of a stretch, nullptr if it starts there
	road_node::state const *look_before(level_crossing::designed_piece const &First) const
	{
		if (First.from > 1e-6)
			return &m_road.oriented[First.source];
		return First.source > 0 ? &m_road.oriented[First.source - 1] : nullptr;
	}

	// and the one after its last piece, nullptr if it ends there
	road_node::state const *look_after(level_crossing::designed_piece const &Last) const
	{
		if (Last.to < 1.0 - 1e-6)
			return &m_road.oriented[Last.source];
		return Last.source + 1 < m_road.oriented.size() ? &m_road.oriented[Last.source + 1] : nullptr;
	}

	// the roads from the first to the last one which nothing is left of, taken for the pieces laid again
	std::vector<road_node *> free_roads(std::size_t const First, std::size_t const Last)
	{
		std::vector<road_node *> result;
		for (auto index{First}; index <= Last; ++index)
		{
			if (m_used[index])
				continue;
			result.push_back(m_road.chain[index].road);
			m_used[index] = true;
		}
		return result;
	}

	// the piece as it's laid, with the markings of the Look
	road_node::state laid(level_crossing::designed_piece const &Piece, road_node::state const *Look) const
	{
		auto state{part(m_road.oriented[Piece.source], Piece.from, Piece.to)};
		state.axis = Piece.axis;
		state.crossing = true;
		if (Piece.deck)
			state.markings = road_node::marking_colour::none;
		else if (Look != nullptr)
			state.markings = Look->markings;
		return state;
	}

	crossed_road const &m_road;
	level_crossing::design_result const &m_design;
	std::vector<bool> m_used; // of the pieces of the road: taken for something already
	std::vector<std::pair<road_node *, road_node::state>> m_changes;
	std::vector<road_node::state> m_created;
	std::vector<road_node *> m_removed;
};

} // namespace

std::vector<level_crossing::rail_track> editor_road::rails_under(road_node &Road)
{
	std::vector<level_crossing::road_piece> pieces;
	for (auto const &entry : ordered_chain(Road))
		pieces.emplace_back(entry.road->definition().axis, outer_halfwidth(entry.road->definition()));
	return rails_crossing(pieces);
}

double editor_road::outer_width(road_node const &Road)
{
	return outer_halfwidth(Road.definition());
}

std::vector<road_node *> editor_road::roads_across(TTrack const &Track)
{
	std::vector<road_node *> result;
	if ((Track.iCategoryFlag & 1) == 0)
		return result;
	for (auto *road : simulation::Roads.sequence())
	{
		if (road == nullptr || road->m_editorremoved || far_from_road(Track, road->definition().axis))
			continue;
		std::vector<level_crossing::road_piece> pieces{{road->definition().axis, outer_halfwidth(road->definition())}};
		// the track itself: by its name, every road across an unnamed track (none, read as no name) was taken, or across another track
		// of the same name, and laid again with the edit of a track it doesn't cross
		if (std::ranges::any_of(rails_crossing(pieces), [&Track](level_crossing::rail_track const &Crossed) { return Crossed.source == &Track; }))
			result.push_back(road);
	}
	return result;
}

bool editor_road::crossing_possible(road_node &Road, std::string &Refusal)
{
	Refusal.clear();
	if (Road.m_editorremoved)
		return false;
	auto const crossed{crossed_by_rails(Road)};
	if (crossed.input.tracks.empty())
		return true;
	auto const result{level_crossing::design(crossed.input)};
	Refusal = result.reason;
	return result.valid;
}

bool editor_road::settle_crossing(road_node &Road, record &Record, level_crossing::design_result &Result, std::string &Refusal)
{
	Refusal.clear();
	Result = {};
	if (Road.m_editorremoved)
		return false;
	auto const crossed{crossed_by_rails(Road)};
	if (crossed.input.tracks.empty())
		return false;
	Result = level_crossing::design(crossed.input);
	if (false == Result.valid)
	{
		Refusal = Result.reason;
		return false;
	}
	crossing_works works{crossed, Result};
	works.keep_parts();
	for (auto const &[from, to] : Result.stretches)
		if (false == works.lay_stretch(from, to, Refusal))
			return false;
	if (works.empty())
		return false;
	auto const removed{works.take_removed()};
	Record.roads_removed.insert(Record.roads_removed.end(), removed.begin(), removed.end());
	remove(removed);
	for (auto const &[road, state] : works.changes())
		remember(Record, road);
	apply(works.changes());
	if (works.created().empty())
		return true;
	auto const layer{Road.layer()};
	for (auto *road : create(works.created()))
	{
		scene::Layers.move(road, layer);
		Record.roads_created.push_back(road);
	}
	return true;
}

bool editor_road::crossing_panel(TAnimModel &Model, level_crossing::panel &Panel)
{
	return ::crossing_panel(Model, Panel);
}

std::vector<level_crossing::panel> editor_road::crossing_panels(glm::dvec2 const &Low, glm::dvec2 const &High)
{
	return crossing_panels_near(Low, High);
}
