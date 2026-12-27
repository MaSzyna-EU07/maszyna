/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "world/RoadPoint.h"
#include "world/worldimport.h"
#include "world/levelgeometry.h"

#include "world/Track.h"
#include "world/Event.h"
#include "world/MemCell.h"
#include "world/RoadOrder.h"
#include "vehicle/DynObj.h"
#include "vehicle/Driver.h"
#include "vehicle/Train.h"
#include "model/Model3d.h"
#include "simulation/simulation.h"
#include "rendering/particles.h"
#include "rendering/renderer.h"
#include "scene/scene.h"
#include "utilities/Globals.h"
#include "utilities/Logs.h"
#include "utilities/parser.h"
#include "utilities/utilities.h"
#include "physics/vehicle.h"

#include <algorithm>
#include <array>
#include <format>
#include <iterator>
#include <optional>
#include <ranges>

namespace
{

constexpr double stopline_width{0.5};
constexpr double stopline_inset{0.15}; // gap between the ends of a stop line and the edges of its lane
constexpr double line_lift{0.02}; // the line is raised over the surface, so the two don't fight for depth
constexpr double scan_period{0.2}; // seconds between looks at the rails of a crossing
constexpr double hold_time{4.0}; // seconds a crossing stays closed after the last train was seen
constexpr double near_zone{30.0}; // a rail vehicle this close to the stop lines keeps the crossing closed whichever way it goes
constexpr double clear_zone{20.0}; // a vehicle isn't put on the road with another one this close
constexpr double retry_period{1.0}; // seconds to the next try, when a vehicle can't be put on the road
constexpr double front_room{2.5}; // half the length a vehicle is presumed to have before it's made
constexpr double queue_reach{250.0}; // how far back from a closed crossing the vehicles standing on the lanes are taken to wait for it
constexpr double stuck_time{15.0}; // seconds a vehicle of a spawn point can stand still before it's taken off the road
constexpr double stuck_speed{0.1}; // m/s, slower than this is standing still
constexpr double reverse_speed{0.5}; // m/s, a vehicle going backwards faster than this is taken off the road
constexpr double stripe_width{0.5}; // of a pedestrian crossing; the gaps are as wide

// a path as a curve: points along it, and distances along it
class path_curve
{

  public:
	explicit path_curve(segment_data const &Path)
	{
		auto const &start{Path.points[segment_data::point::start]};
		auto const &end{Path.points[segment_data::point::end]};
		auto const &control1{Path.points[segment_data::point::control1]};
		auto const &control2{Path.points[segment_data::point::control2]};
		m_points[0] = start;
		m_points[3] = end;
		if (control1 == glm::dvec3{0.0} && control2 == glm::dvec3{0.0})
		{
			m_points[1] = start + (end - start) / 3.0;
			m_points[2] = end - (end - start) / 3.0;
		}
		else
		{
			m_points[1] = start + control1;
			m_points[2] = end + control2;
		}
		m_stations[0] = 0.0;
		auto previous{m_points[0]};
		for (int idx = 1; idx <= samples; ++idx)
		{
			auto const current{point(static_cast<double>(idx) / samples)};
			m_stations[idx] = m_stations[idx - 1] + glm::distance(previous, current);
			previous = current;
		}
	}
	double length() const
	{
		return m_stations[samples];
	}
	glm::dvec3 point(double const T) const
	{
		auto const u{1.0 - T};
		return u * u * u * m_points[0] + 3.0 * u * u * T * m_points[1] + 3.0 * u * T * T * m_points[2] + T * T * T * m_points[3];
	}
	glm::dvec3 direction(double const T) const
	{
		auto const u{1.0 - T};
		auto const result{3.0 * u * u * (m_points[1] - m_points[0]) + 6.0 * u * T * (m_points[2] - m_points[1]) + 3.0 * T * T * (m_points[3] - m_points[2])};
		return glm::length2(result) > 1e-12 ? glm::normalize(result) : glm::dvec3{0.0, 0.0, 1.0};
	}
	// value of the curve parameter for specified distance from the start, and the other way around
	double parameter(double const Station) const
	{
		if (Station <= 0.0)
		{
			return 0.0;
		}
		if (Station >= length())
		{
			return 1.0;
		}
		auto const idx{std::distance(m_stations.begin(), std::ranges::upper_bound(m_stations, Station))};
		auto const span{m_stations[idx] - m_stations[idx - 1]};
		return (static_cast<double>(idx - 1) + (span > 0.0 ? (Station - m_stations[idx - 1]) / span : 0.0)) / samples;
	}
	double station(double const T) const
	{
		auto const position{std::clamp(T, 0.0, 1.0) * samples};
		auto const idx{std::min(samples - 1, static_cast<int>(position))};
		return glm::mix(m_stations[idx], m_stations[idx + 1], position - idx);
	}
	// value of the curve parameter for the point nearest to specified one, seen from above; Distance receives how far it is
	double nearest(glm::dvec3 const &Point, double &Distance) const
	{
		auto const target{world_geometry::plan_xz(Point)};
		auto const distance = [this, &target](double const T) { return glm::distance(world_geometry::plan_xz(point(T)), target); };
		double best{0.0};
		for (int idx = 1; idx <= samples; ++idx)
		{
			if (distance(static_cast<double>(idx) / samples) < distance(best))
			{
				best = static_cast<double>(idx) / samples;
			}
		}
		auto step{1.0 / samples};
		for (int pass = 0; pass < 16; ++pass)
		{
			step *= 0.5;
			if (best - step >= 0.0 && distance(best - step) < distance(best))
			{
				best -= step;
			}
			else if (best + step <= 1.0 && distance(best + step) < distance(best))
			{
				best += step;
			}
		}
		Distance = distance(best);
		return best;
	}

  private:
	static constexpr int samples{32};
	std::array<glm::dvec3, 4> m_points;
	std::array<double, samples + 1> m_stations{};
};

// how much higher the point is than the other one, along the vertical there: the difference of their y on the plane
double height_over(glm::dvec3 const &Point, glm::dvec3 const &Other)
{
	return world_geometry::rise_at(Other, Point - Other);
}

// true if the path can't have a point within specified distance from specified one; a cheap way to tell most of the scenery apart
bool out_of_reach(segment_data const &Path, glm::dvec3 const &Point, double const Reach)
{
	auto const &start{Path.points[segment_data::point::start]};
	auto const &end{Path.points[segment_data::point::end]};
	// the curve lies within its control points, which are no further from the start than this
	auto const span{glm::length(Path.points[segment_data::point::control1]) + glm::distance(start, end) + glm::length(Path.points[segment_data::point::control2])};
	return glm::distance(world_geometry::plan_xz(start), world_geometry::plan_xz(Point)) > span + Reach;
}

// true if the path comes within specified distance from specified point, about as high as it is
bool passes_by(segment_data const &Path, glm::dvec3 const &Point, double const Reach)
{
	if (out_of_reach(Path, Point, Reach))
	{
		return false;
	}
	path_curve const curve{Path};
	double distance{0.0};
	auto const t{curve.nearest(Point, distance)};
	return distance <= Reach && std::abs(height_over(curve.point(t), Point)) <= 3.0;
}

// an order for the drivers heading for a closed crossing
using stop_event = road_order;

// the road passing under specified point: the one whose axis is nearest. T: receives the value of the curve parameter of its axis there
road_node const *road_under(glm::dvec3 const &Point, double &T)
{
	road_node const *result{nullptr};
	auto best{std::numeric_limits<double>::max()};
	for (auto const *road : simulation::Roads.sequence())
	{
		if (road == nullptr || road->m_editorremoved || out_of_reach(road->definition().axis, Point, 50.0))
		{
			continue;
		}
		auto const &layout{road->definition()};
		path_curve const axis{layout.axis};
		double distance{0.0};
		auto const t{axis.nearest(Point, distance)};
		if (distance > 0.5 * layout.span(t) + 1.0 || std::abs(height_over(axis.point(t), Point)) > 3.0 || distance >= best)
		{
			continue;
		}
		best = distance;
		result = road;
		T = t;
	}
	return result;
}

// lane of a road with the point nearest to specified one, within specified distance from it. Station: receives the distance of that point from the start of the lane
TTrack *nearest_lane(glm::dvec3 const &Point, double const Reach, double &Station)
{
	TTrack *result{nullptr};
	auto best{Reach};
	for (auto const *road : simulation::Roads.sequence())
	{
		if (road == nullptr || road->m_editorremoved)
		{
			continue;
		}
		for (auto *lane : road->tracks())
		{
			if (lane == nullptr || lane->m_paths.empty() || out_of_reach(lane->m_paths.front(), Point, Reach))
			{
				continue;
			}
			path_curve const curve{lane->m_paths.front()};
			double distance{0.0};
			auto const t{curve.nearest(Point, distance)};
			if (distance >= best || std::abs(height_over(curve.point(t), Point)) > 3.0)
			{
				continue;
			}
			best = distance;
			result = lane;
			Station = curve.station(t);
		}
		// where the buses turn off into a bay the lane is a fork, which nothing can be put on: that's the end of the lane before it
		for (auto *fork : road->links())
		{
			if (fork == nullptr || fork->m_busroute == 0 || out_of_reach(fork->m_paths.front(), Point, Reach))
			{
				continue;
			}
			path_curve const curve{fork->m_paths.front()};
			double distance{0.0};
			if (auto const t{curve.nearest(Point, distance)}; distance < best && std::abs(height_over(curve.point(t), Point)) <= 3.0)
			{
				best = distance;
				result = fork->trPrev;
				Station = path_curve{result->m_paths.front()}.length();
			}
		}
	}
	return result;
}

double planar_distance(glm::dvec3 const &Left, glm::dvec3 const &Right)
{
	return glm::distance(world_geometry::plan_xz(Left), world_geometry::plan_xz(Right));
}

// a place on a lane
struct lane_place
{
	TTrack *lane;
	path_curve curve; // of the lane
	double station; // distance from its start
};

// the piece of the road the traffic of the lane comes from: the same lane of the road, not a way through a junction; nullptr if there's none
TTrack *lane_before(TTrack const &Lane)
{
	auto *previous{Lane.trPrev};
	if (auto const *owner{previous != nullptr ? dynamic_cast<road_node const *>(previous->m_road) : nullptr};
	    owner == nullptr || previous->m_paths.empty() || previous->trNext != &Lane || std::ranges::find(owner->tracks(), previous) == owner->tracks().end())
	{
		return nullptr;
	}
	return previous;
}

// the place specified distance back along the lane, and the pieces of the road before it, from specified one; or the start of the
// last of these pieces, if they're too short
lane_place back_along(lane_place Place, double const Distance)
{
	double remaining{Distance};
	for (int guard = 0; guard < 16; ++guard)
	{
		if (Place.station >= remaining)
		{
			Place.station -= remaining;
			return Place;
		}
		// it's on the piece before this one, if there's any
		auto *previous{lane_before(*Place.lane)};
		if (auto const *fork{Place.lane->trPrev}; previous == nullptr && fork != nullptr && fork->m_busroute != 0 && fork->trPrev != nullptr && false == fork->trPrev->m_paths.empty())
		{
			// the lane forks into a bay for the buses: the vehicles stop ahead of the fork, whichever way they go
			remaining = std::max(Place.station, remaining - fork->Length());
			previous = fork->trPrev;
		}
		if (previous == nullptr)
		{
			Place.station = 0.0;
			return Place;
		}
		remaining -= Place.station;
		Place.lane = previous;
		Place.curve = path_curve{previous->m_paths.front()};
		Place.station = Place.curve.length();
	}
	return Place;
}

// a track a train closes a crossing from, with the distance along the rails from the crossing to its end the way leads in by
struct rail_reach
{
	TTrack *track;
	double distance; // to the end of the track the way leads in by
	std::array<double, 2> ends; // for a track of the crossing: to each of its ends, Point1 and Point2; negative for a track led to
};

// distances along the track from the place nearest to specified point to each of its ends, if it passes within the Reach of the point
std::optional<std::array<double, 2>> ends_from(TTrack const &Track, glm::dvec3 const &Point, double const Reach)
{
	for (auto const &path : Track.m_paths)
	{
		if (out_of_reach(path, Point, Reach))
		{
			continue;
		}
		path_curve const curve{path};
		double distance{0.0};
		auto const t{curve.nearest(Point, distance)};
		if (distance <= Reach && std::abs(height_over(curve.point(t), Point)) <= 3.0)
		{
			// the crossing can be anywhere along the track, which can be much longer than the warning distance
			auto const station{curve.station(t)};
			return std::array<double, 2>{station, curve.length() - station};
		}
	}
	return std::nullopt;
}

// the rails passing within the Reach of specified point
std::vector<rail_reach> rails_across(glm::dvec3 const &Point, double const Reach)
{
	std::vector<rail_reach> reached;
	for (auto *track : simulation::Paths.sequence())
	{
		if (track == nullptr || track->m_editorremoved || (track->iCategoryFlag & 1) == 0)
		{
			continue;
		}
		if (auto const ends{ends_from(*track, Point, Reach)}; ends)
		{
			reached.emplace_back(track, 0.0, *ends);
		}
	}
	return reached;
}

// adds the rails joined with the track number Index of the ones Reached, which start within the Warning distance and aren't there yet
void reach_onwards(std::vector<rail_reach> &Reached, std::size_t const Index, double const Warning)
{
	auto const known = [&Reached](TTrack const *Track) { return std::ranges::any_of(Reached, [Track](rail_reach const &Entry) { return Entry.track == Track; }); };
	auto const *track{Reached[Index].track};
	auto const ends{Reached[Index].ends};
	auto const ofCrossing{ends[0] >= 0.0};
	double length{0.0};
	for (auto const &path : track->m_paths)
	{
		length = std::max(length, path_curve{path}.length());
	}
	// distance from the crossing to the tracks joined at Point1 and at Point2 of this one
	auto const travelled{Reached[Index].distance + length};
	std::array<double, 2> const onwards{ofCrossing ? ends[0] : travelled, ofCrossing ? ends[1] : travelled};
	std::vector<std::pair<TTrack *, int>> neighbours{{track->trPrev, 0}, {track->trNext, 1}};
	if (track->SwitchExtension != nullptr)
	{
		// both ways of a switch count, as the train can come by either
		neighbours.insert(neighbours.end(), {{track->SwitchExtension->pPrevs[0], 0}, {track->SwitchExtension->pPrevs[1], 0}, {track->SwitchExtension->pNexts[0], 1}, {track->SwitchExtension->pNexts[1], 1}});
	}
	for (auto const &[neighbour, end] : neighbours)
	{
		if (neighbour != nullptr && (neighbour->iCategoryFlag & 1) != 0 && onwards[end] <= Warning && false == known(neighbour))
		{
			Reached.push_back({neighbour, onwards[end], {-1.0, -1.0}});
		}
	}
}

} // namespace

// brings the content to a usable form
void roadpoint_node::state::normalize()
{
	clearance = std::clamp(clearance, 1.f, 100.f);
	warning = std::clamp(warning, 50.f, 5000.f);
	interval = std::clamp(interval, 1.f, 3600.f);
	variation = std::clamp(variation, 0.f, 1.f);
	velocity = std::clamp(velocity, 5.f, 200.f);
	count = std::clamp(count, 1, 64);
	radius = std::clamp(radius, 0.5f, 50.f);
	length = std::clamp(length, 1.f, 20.f);
}

roadpoint_node::roadpoint_node(scene::node_data const &Nodedata) : basic_node(Nodedata)
{
	using enum kind_type;
	if (Nodedata.type == "spawn")
	{
		m_state.kind = spawn;
	}
	else if (Nodedata.type == "despawn")
	{
		m_state.kind = despawn;
	}
	else if (Nodedata.type == "crosswalk")
	{
		m_state.kind = crosswalk;
	}
	else
	{
		m_state.kind = crossing;
	}
}

// scenery keyword for specified kind of point
std::string roadpoint_node::keyword(kind_type const Kind)
{
	using enum kind_type;
	if (Kind == spawn)
	{
		return "spawn";
	}
	if (Kind == despawn)
	{
		return "despawn";
	}
	return Kind == crosswalk ? "crosswalk" : "crossing";
}

bool roadpoint_node::is_keyword(std::string_view const Type)
{
	return Type == "crossing" || Type == "spawn" || Type == "despawn" || Type == "crosswalk";
}

namespace
{

using vehicle_list = std::vector<roadpoint_node::vehicle_data>;

std::vector<std::string> splitWords(std::string const &Text)
{
	std::vector<std::string> words;
	std::istringstream stream{Text};
	std::string word;
	while (stream >> word)
	{
		words.emplace_back(word);
	}
	return words;
}

void addVehicle(vehicle_list &Result, std::vector<std::string> const &Tokens, std::size_t const First, std::string const &Load, std::string_view const Loadtype)
{
	roadpoint_node::vehicle_data vehicle;
	vehicle.folder = Tokens[First];
	vehicle.skin = Tokens[First + 1];
	vehicle.type = Tokens[First + 2];
	replace_slashes(vehicle.folder);
	replace_slashes(vehicle.skin);
	replace_slashes(vehicle.type);
	vehicle.load = std::max(0, std::atoi(Load.c_str()));
	if (vehicle.load > 0)
	{
		vehicle.loadtype = Loadtype;
	}
	Result.emplace_back(vehicle);
}

// node <max> <min> <name> dynamic <folder> <skin> <type> <path> <offset> <driver> <velocity> <load> [<load type>] enddynamic
vehicle_list parseDynamicEntries(std::vector<std::string> const &Tokens)
{
	vehicle_list result;
	std::size_t idx{0};
	while (idx < Tokens.size())
	{
		if (Tokens[idx] != "dynamic" || idx + 3 >= Tokens.size())
		{
			++idx;
			continue;
		}
		auto last{idx + 4};
		while (last < Tokens.size() && Tokens[last] != "enddynamic")
		{
			++last;
		}
		// past the vehicle itself come the path, the offset, the driver and the velocity, then the load
		auto const load{idx + 8};
		addVehicle(result, Tokens, idx + 1, load < last ? Tokens[load] : std::string{}, load + 1 < last ? Tokens[load + 1] : std::string{});
		idx = last + 1;
	}
	return result;
}

vehicle_list parseVehicleLines(std::string const &Text)
{
	vehicle_list result;
	std::istringstream lines{Text};
	std::string line;
	while (std::getline(lines, line))
	{
		auto const parts{splitWords(line)};
		if (parts.size() >= 3)
		{
			addVehicle(result, parts, 0, parts.size() > 3 ? parts[3] : std::string{}, parts.size() > 4 ? parts[4] : std::string{});
		}
	}
	return result;
}

} // namespace

// reads vehicles out of a text
std::vector<roadpoint_node::vehicle_data> roadpoint_node::parse_vehicles(std::string const &Text)
{
	if (auto const tokens{splitWords(Text)}; std::ranges::find(tokens, "dynamic") != tokens.end())
	{
		return parseDynamicEntries(tokens);
	}
	return parseVehicleLines(Text);
}

// restores content of the node from provided input stream; reads up to and including the closing statement
void roadpoint_node::import_from(cParser &Input, glm::dvec3 const &Offset)
{
	auto const type{keyword(m_state.kind)};
	auto const label{type + " \"" + m_name + "\""};
	auto const kind{m_state.kind};
	m_state = state{};
	m_state.kind = kind;
	Input.getTokens(3);
	Input >> m_state.position.x >> m_state.position.y >> m_state.position.z;
	m_state.position = world_geometry::scenery_point( m_state.position + Offset );
	int copies{0}; // of each vehicle, the way the first sceneries with spawn points gave the size of the set
	auto counted{false};

	auto token{Input.getToken<std::string>()};
	while (false == token.empty() && token != "end" + type)
	{
		if (token == "node")
		{
			if (importVehicle(Input, type, label))
			{
				break;
			}
		}
		else if (false == importProperty(token, Input, copies, counted))
		{
			ErrorLog("Bad road point: unknown property: \"" + token + "\" defined for " + label);
		}
		token = Input.getToken<std::string>();
	}
	if (false == counted && copies > 0)
	{
		m_state.count = copies * static_cast<int>(std::max<std::size_t>(1, m_state.vehicles.size()));
	}
	m_state.normalize();
	location(m_state.position);
}

bool roadpoint_node::importProperty(std::string_view const Token, cParser &Input, int &Copies, bool &Counted)
{
	if (Token == "clearance")
	{
		Input.getTokens();
		Input >> m_state.clearance;
	}
	else if (Token == "warning")
	{
		Input.getTokens();
		Input >> m_state.warning;
	}
	else if (Token == "stoplines")
	{
		m_state.stoplines = (Input.getToken<std::string>() != "no");
	}
	else if (Token == "memcell")
	{
		m_state.memcell = Input.getToken<std::string>();
		if (m_state.memcell == "none")
		{
			m_state.memcell.clear();
		}
	}
	else if (Token == "interval")
	{
		Input.getTokens();
		Input >> m_state.interval;
	}
	else if (Token == "variation")
	{
		Input.getTokens();
		Input >> m_state.variation;
	}
	else if (Token == "velocity")
	{
		Input.getTokens();
		Input >> m_state.velocity;
	}
	else if (Token == "count")
	{
		Input.getTokens();
		Input >> m_state.count;
		Counted = true;
	}
	else if (Token == "copies")
	{
		Input.getTokens();
		Input >> Copies;
	}
	else if (Token == "length")
	{
		Input.getTokens();
		Input >> m_state.length;
	}
	else if (Token == "radius")
	{
		Input.getTokens();
		Input >> m_state.radius;
	}
	else
	{
		return false;
	}
	return true;
}

bool roadpoint_node::importVehicle(cParser &Input, std::string const &Type, std::string const &Label)
{
	// a vehicle, given the way vehicles are put in a scenery:
	// node <max> <min> <name> dynamic <folder> <skin> <type> <path> <offset> <driver> <velocity> <load> [<load type>] enddynamic
	std::string discard;
	std::string nodetype;
	Input.getTokens(4);
	Input >> discard >> discard >> discard >> nodetype;
	vehicle_data vehicle;
	if (nodetype == "dynamic")
	{
		vehicle.folder = Input.getToken<std::string>();
		vehicle.skin = Input.getToken<std::string>();
		vehicle.type = Input.getToken<std::string>();
		replace_slashes(vehicle.folder);
		replace_slashes(vehicle.skin);
		replace_slashes(vehicle.type);
	}
	else
	{
		ErrorLog("Bad road point: " + Label + " lists a \"" + nodetype + "\" where it takes vehicles only");
	}
	// where the vehicle is put and how it's driven is up to the point, what's left to take is its load
	std::vector<std::string> rest;
	auto part{Input.getToken<std::string>()};
	while (false == part.empty() && part != "enddynamic" && part != "end" + Type)
	{
		rest.emplace_back(part);
		part = Input.getToken<std::string>();
	}
	if (rest.size() > 4)
	{
		vehicle.load = std::atoi(rest[4].c_str());
	}
	if (rest.size() > 5 && vehicle.load > 0)
	{
		vehicle.loadtype = rest[5];
	}
	if (false == vehicle.type.empty())
	{
		m_state.vehicles.emplace_back(vehicle);
	}
	if (part != "enddynamic")
	{
		ErrorLog("Bad road point: a vehicle of " + Label + " isn't closed with \"enddynamic\"");
		if (part == "end" + Type)
		{
			return true;
		}
	}
	return false;
}

// replaces what the node knows about itself
void roadpoint_node::define(state const &State)
{
	auto const vehicles{m_state.vehicles};
	auto const count{m_state.count};
	m_state = State;
	m_state.normalize();
	if (m_prepared && (m_state.vehicles != vehicles || m_state.count != count))
	{
		// vehicles can't be unmade, there's too much holding on to them. the old ones are left alone:
		// those which wait stay where they are, those on the road drive on until something takes them away
		m_pool.clear();
		m_prepared = false;
	}
	location(m_state.position);
	m_area.radius = -1.f;
}

// ties the point to the lanes and the rails as they are at the moment
void roadpoint_node::bind()
{
	unbind();
	m_bound = true;
	noLane.Reset();
	if (m_editorremoved)
	{
		return;
	}
	switch (m_state.kind)
	{
	using enum kind_type;
	case crossing:
	{
		bind_memcell();
		bind_crossing();
		break;
	}
	case spawn:
	{
		bind_spawn();
		break;
	}
	case crosswalk:
	{
		bind_crosswalk();
		break;
	}
	case despawn:
	{
		bind_despawn();
		break;
	}
	}
}

// the vehicles are put on the lane the point is on
void roadpoint_node::bind_spawn()
{
	double station{0.0};
	auto *lane{nearest_lane(m_state.position, 3.0, station)};
	if (lane != nullptr)
	{
		m_lanes.emplace_back(lane);
		// at the very start of a lane which leads from nowhere the vehicle would hang over its end
		m_offset = (lane->trPrev == nullptr ? std::max(station, 2.0 * front_room) : station);
	}
}

// the stripes go across the road the point is on
void roadpoint_node::bind_crosswalk()
{
	double t{0.0};
	auto const *road{road_under(m_state.position, t)};
	if (road == nullptr)
	{
		return;
	}
	auto const &layout{road->definition()};
	path_curve const axis{layout.axis};
	m_onroad = true;
	m_along = axis.direction(t);
	m_halfwidth = 0.5 * layout.span(t);
	// the point itself may be off the axis, the stripes aren't
	auto const centre{axis.point(t)};
	m_state.position = centre;
}

// the vehicles are taken from every lane which passes close enough
void roadpoint_node::bind_despawn()
{
	auto const passes = [this](segment_data const &Path) { return passes_by(Path, m_state.position, m_state.radius); };
	for (auto const *road : simulation::Roads.sequence())
	{
		if (road == nullptr || road->m_editorremoved)
		{
			continue;
		}
		for (auto *lane : road->tracks())
		{
			if (lane != nullptr && false == lane->m_paths.empty() && passes(lane->m_paths.front()))
			{
				m_lanes.emplace_back(lane);
			}
		}
		// and from the paths which lead the lanes of a piece which gains or loses them from one of its ends to the other
		for (auto *link : road->links())
		{
			if (link != nullptr && std::ranges::any_of(link->m_paths, passes))
			{
				m_lanes.emplace_back(link);
			}
		}
	}
}

// name of the memory cell the crossing is told by
std::string roadpoint_node::memcell_name() const
{
	if (false == m_state.memcell.empty())
	{
		return m_state.memcell;
	}
	return m_name.empty() || m_name == "none" ? std::string{} : m_name + ":block";
}

// finds the memory cell the crossing is told by, or makes it
void roadpoint_node::bind_memcell()
{
	auto const name{memcell_name()};
	if (name.empty())
	{
		m_memcell = nullptr;
		return;
	}
	if (m_memcell != nullptr && m_memcell->name() == name)
	{
		return;
	}
	m_memcell = simulation::Memory.find(name);
	if (m_memcell == nullptr && m_memcellaway)
	{
		// the cell of the scenery comes back with its region (bind_added()): one made now would take its name
		return;
	}
	m_memcellaway = false;
	if (m_memcell == nullptr)
	{
		scene::node_data nodedata;
		nodedata.name = name;
		m_memcell = new TMemCell(nodedata);
		// NOTE: it's made anew each time the scenery is loaded, so it isn't saved with it
		m_memcell->is_exportable = false;
		m_memcell->location(m_state.position);
		simulation::Memory.insert(m_memcell);
	}
}

// finds the rails of a crossing, and the places the vehicles of each lane are to stop at
void roadpoint_node::bind_crossing()
{
	bind_stops();
	bind_orders();
	// rails: the tracks passing between the stop lines, and what leads to them within the warning distance
	auto reached{rails_across(m_state.position, m_state.clearance)};
	std::size_t idx{0};
	while (idx < reached.size())
	{
		reach_onwards(reached, idx, m_state.warning);
		++idx;
	}
	for (auto const &entry : reached)
	{
		m_rails.emplace_back(entry.track);
	}
	bind_queue();
	close(m_closed);
}

// finds the places the vehicles of each lane are to stop at
void roadpoint_node::bind_stops()
{
	// the road the crossing is on: the one whose axis passes nearest
	double where{0.0};
	auto const *crossed{road_under(m_state.position, where)};
	if (crossed == nullptr)
	{
		return;
	}
	auto const &layout{crossed->definition()};
	if (layout.changing())
	{
		// NOTE: on such a piece a lane is a string of paths, and may fork; the vehicles are stopped ahead of all that
		ErrorLog("Bad road point: crossing \"" + m_name + "\" lies on a piece of road which gains or loses lanes, the vehicles are stopped before that piece");
	}
	auto const add_stop = [this](TTrack *Lane, path_curve const &Curve, double const Station, float const Width) {
		auto const t{Curve.parameter(Station)};
		stop_data stop;
		stop.track = Lane;
		stop.position = Curve.point(t);
		stop.direction = Curve.direction(t);
		stop.width = Width;
		m_stops.emplace_back(stop);
	};
	for (std::size_t idx = 0; idx < layout.lanes.size(); ++idx)
	{
		// the path the traffic of the lane gets on the piece by; on a piece which keeps its lanes it's the lane itself,
		// or the part of it past the bays for the buses ahead of the crossing
		auto *lane{crossed->lane_track_before(idx, where)};
		if (lane == nullptr || lane->m_paths.empty())
		{
			continue;
		}
		// the lanes are laid out the way the traffic goes, so the place to stop at is back along the lane from the crossing
		double distance{0.0};
		path_curve const curve{lane->m_paths.front()};
		auto const place{back_along({lane, curve, curve.station(curve.nearest(m_state.position, distance))}, m_state.clearance)};
		auto const width{idx < layout.lanes.size() ? layout.lanes[idx].width : layout.lanewidth};
		add_stop(place.lane, place.curve, place.station, width);
		// the buses in a bay beside that place don't come by it
		auto const *owner{dynamic_cast<road_node const *>(place.lane->m_road)};
		auto const [stand, out]{owner != nullptr ? owner->bay_tracks(place.lane) : std::array<TTrack *, 2>{}};
		if (stand == nullptr || out == nullptr)
		{
			continue;
		}
		auto const across{place.curve.point(place.curve.parameter(place.station))};
		path_curve const outcurve{out->m_paths.front()};
		if (auto const station{outcurve.station(outcurve.nearest(across, distance))}; station > 0.1)
		{
			add_stop(out, outcurve, station, width);
		}
		else
		{
			path_curve const standcurve{stand->m_paths.front()};
			add_stop(stand, standcurve, standcurve.station(standcurve.nearest(across, distance)), width);
		}
	}
}

// makes the orders for the drivers, one for each stop, and puts them on the lanes
void roadpoint_node::bind_orders()
{
	// the ones made before are used again, as a driver may still hold on to one
	while (m_events.size() < m_stops.size())
	{
		auto *stopEvent{new stop_event()};
		stopEvent->m_name = std::format("{}:stop{}", m_name, m_events.size() + 1);
		m_events.emplace_back(stopEvent);
	}
	for (std::size_t idx = 0; idx < m_stops.size(); ++idx)
	{
		auto *stopEvent{static_cast<stop_event *>(m_events[idx])};
		stopEvent->m_location = m_stops[idx].position;
		// lanes are driven from their first point to the second, which is the way events of the second kind are for
		m_stops[idx].track->m_events2.emplace_back(stopEvent->m_name, stopEvent);
	}
}

// lanes the vehicles wait on while the crossing is closed: the ones with the stops, and what leads to them
void roadpoint_node::bind_queue()
{
	for (auto const &stop : m_stops)
	{
		auto *lane{stop.track};
		double reach{0.0};
		for (int guard = 0; guard < 64; ++guard)
		{
			if (lane == nullptr || false == (reach < queue_reach))
			{
				break;
			}
			if (std::ranges::find(m_queue, lane) == m_queue.end())
			{
				m_queue.emplace_back(lane);
			}
			if (false == lane->m_paths.empty())
			{
				reach += glm::distance(lane->m_paths.front().points[segment_data::point::start], lane->m_paths.front().points[segment_data::point::end]);
			}
			lane = lane->trPrev;
		}
	}
}

// lets go of the lanes and the rails
void roadpoint_node::unbind()
{
	if (false == m_bound)
	{
		return;
	}
	m_bound = false;
	for (std::size_t idx = 0; idx < m_stops.size() && idx < m_events.size(); ++idx)
	{
		auto &events{m_stops[idx].track->m_events2};
		auto const *ownEvent{m_events[idx]};
		std::erase_if(events, [ownEvent](std::pair<std::string, basic_event *> const &Entry) { return Entry.second == ownEvent; });
	}
	// a driver who has one of the orders in sight keeps it; it's not to hold anyone anymore
	for (auto *heldEvent : m_events)
	{
		static_cast<stop_event *>(heldEvent)->m_velocity = -1.0;
	}
	m_stops.clear();
	m_rails.clear();
	m_queue.clear();
	m_lanes.clear();
	m_seen.clear();
	m_onroad = false;
}

// lets go of what a region of the logic about to go away holds
bool roadpoint_node::let_go(std::unordered_set<TTrack const *> const &Tracks, std::unordered_set<TMemCell const *> const &Cells)
{
	auto const gone = [&Tracks](TTrack const *Track) { return Tracks.contains(Track); };
	auto const cell{m_memcell != nullptr && Cells.contains(m_memcell)};
	if (false == cell && std::ranges::none_of(m_rails, gone) && std::ranges::none_of(m_queue, gone) && std::ranges::none_of(m_lanes, gone)
	    && std::ranges::none_of(m_stops, [&gone](stop_data const &Stop) { return gone(Stop.track); }))
	{
		return false;
	}
	// the stop orders are taken off the lanes while those are still there
	unbind();
	if (cell)
	{
		m_memcell = nullptr;
		m_memcellaway = true;
	}
	return true;
}

// true if specified track can be among the rails of the level crossing: within the warning distance, as the rails are reached
// along them from the crossing
bool roadpoint_node::reached_by(TTrack const &Track) const
{
	if (m_state.kind != kind_type::crossing || m_editorremoved || (Track.iCategoryFlag & 1) == 0)
	{
		return false;
	}
	auto const reach{std::max<double>(m_state.warning, m_state.clearance)};
	return std::ranges::any_of(Track.m_paths, [this, reach](segment_data const &Path) { return false == out_of_reach(Path, m_state.position, reach); });
}

bool roadpoint_node::memcell_back() const
{
	return m_memcellaway && simulation::Memory.find(memcell_name()) != nullptr;
}

// makes the vehicles of a spawn point
void roadpoint_node::prepare()
{
	if (m_prepared || m_state.kind != kind_type::spawn || m_editorremoved)
	{
		return;
	}
	if (Global.test.skip_road_traffic())
	{
		// a test run without the assets has no road vehicles (test.roadtraffic)
		m_prepared = true;
		return;
	}
	if (false == m_bound)
	{
		bind();
	}
	if (m_lanes.empty())
	{
		// each step of the simulation comes here again, and the point looks for a lane only when it's tied anew
		if (noLane.Due())
		{
			ErrorLog("Bad road point: spawn \"" + m_name + "\" isn't on a lane of a road, there's nowhere to put its vehicles");
		}
		return;
	}
	m_prepared = true;
	// the first vehicle shows up after a part of the interval, so points with the same interval don't all start at once
	m_timer = LocalRandom(0.0, m_state.interval);
	// vehicles are known by their names, so a point without one makes something up for them
	static int nameless{0};
	auto const basename{m_name.empty() ? std::format("roadspawn{}", ++nameless) : m_name};
	// the listed vehicles are gone through as many times as it takes, from a random one on, so the set gets each kind in turn
	auto const kinds{m_state.vehicles.size()};
	auto const start{kinds > 0 ? std::min(kinds - 1, static_cast<std::size_t>(LocalRandom(0.0, static_cast<double>(kinds)))) : 0};
	for (int index = 0; index < m_state.count && kinds > 0; ++index)
	{
		make_vehicle(basename, m_state.vehicles[(start + static_cast<std::size_t>(index)) % kinds]);
	}
	if (m_pool.empty())
	{
		ErrorLog("Bad road point: spawn \"" + m_name + "\" has no vehicles to put on the road");
	}
}

// makes the next vehicle of a spawn point, named after the Basename
void roadpoint_node::make_vehicle(std::string const &Basename, vehicle_data const &Definition)
{
	// a vehicle like any other of the scenery, made where the point is and driven at the speed of the point...
	auto *vehicle{new TDynamicObject()};
	if (auto const length{vehicle->Init(std::format("{}:{}", Basename, ++m_made), Definition.folder, Definition.skin, Definition.type, m_lanes.front(), m_offset + front_room, "headdriver",
	                                m_state.velocity, "", static_cast<float>(Definition.load), Definition.loadtype, false, "")}; length == 0.0)
	{
		ErrorLog(std::format(R"(Bad road point: vehicle "{}/{}" of spawn "{}" couldn't be made)", Definition.folder, Definition.type, m_name));
		if (vehicle->MyTrack != nullptr)
		{
			vehicle->MyTrack->RemoveDynamicObject(vehicle);
		}
		delete vehicle;
		return;
	}
	if (vehicle->mdModel != nullptr)
	{
		for (auto const &[sourcename, offset] : vehicle->mdModel->smoke_sources())
		{
			simulation::Particles.insert(sourcename, vehicle, offset);
		}
	}
	if (false == simulation::Vehicles.insert(vehicle))
	{
		ErrorLog("Bad road point: vehicle name \"" + vehicle->name() + "\" made for spawn \"" + m_name + "\" is taken already");
	}
	pooled_vehicle entry;
	entry.vehicle = vehicle;
	entry.velocity = vehicle->physics->V();
	m_pool.emplace_back(entry);
	// ...which is taken off the road right away, the way the vehicles leaving the scenery are, to wait for its turn
	if (vehicle->MyTrack != nullptr)
	{
		vehicle->MyTrack->RemoveDynamicObject(vehicle);
		vehicle->MyTrack = nullptr;
	}
	// it isn't on the lane, so the isolated section of the lane doesn't count it until it's put on the road
	vehicle->Axle0.CountOut();
	vehicle->Axle1.CountOut();
	vehicle->bEnabled = false;
}

// true if specified vehicle stands in the line of vehicles held by the crossing
bool roadpoint_node::holds(TDynamicObject const &Vehicle) const
{
	return m_state.kind == kind_type::crossing && m_closed && false == m_editorremoved && std::ranges::find(m_queue, Vehicle.MyTrack) != m_queue.end();
}

// true if specified vehicle is one of those of the spawn point, which it puts on the road again after it was taken off. those a
// spawn point given another set of vehicles had (define()) aren't anymore: they're taken away for good once they reach their end
bool roadpoint_node::pools(TDynamicObject const &Vehicle) const
{
	return std::ranges::any_of(m_pool, [&Vehicle](pooled_vehicle const &Entry) { return Entry.vehicle == &Vehicle; });
}

std::size_t roadpoint_node::waiting() const
{
	return static_cast<std::size_t>(std::ranges::count_if(m_pool, [](pooled_vehicle const &Entry) { return false == Entry.vehicle->bEnabled && Entry.vehicle->MyTrack == nullptr; }));
}

// to be called with each step of the simulation
void roadpoint_node::update(double const Deltatime)
{
	if (m_editorremoved)
	{
		return;
	}
	if (false == m_bound)
	{
		bind();
	}
	switch (m_state.kind)
	{
	using enum kind_type;
	case crossing:
	{
		update_crossing(Deltatime);
		break;
	}
	case spawn:
	{
		update_spawn(Deltatime);
		break;
	}
	case despawn:
	{
		update_despawn();
		break;
	}
	case crosswalk:
	{
		// paint only
		break;
	}
	}
}

// closes the crossing while there's a rail vehicle coming, or standing right at it
// the rail vehicles near the crossing, looked at anew: one on its way here keeps the crossing closed for a while
void roadpoint_node::scanRails()
{
	std::map<TDynamicObject const *, double> seen;
	for (auto const *track : m_rails)
	{
		for (auto const *vehicle : track->Dynamics)
		{
			if (vehicle == nullptr)
			{
				continue;
			}
			auto const distance{planar_distance(vehicle->GetPosition(), m_state.position)};
			seen.emplace(vehicle, distance);
			auto const before{m_seen.find(vehicle)};
			// a vehicle getting closer is on its way here; one which stands still or goes away isn't, unless it's at the crossing itself.
			// a watched track can reach further than the warning distance, what's beyond it doesn't count yet
			if (distance < m_state.clearance + near_zone || (before != m_seen.end() && distance < before->second - 0.01 && distance <= m_state.warning))
			{
				m_hold = hold_time;
			}
		}
	}
	m_seen.swap(seen);
}

void roadpoint_node::update_crossing(double const Deltatime)
{
	m_scan -= Deltatime;
	m_hold -= Deltatime;
	if (m_scan <= 0.0)
	{
		m_scan = scan_period;
		scanRails();
	}
	// the scenery can close the entry, or keep it open, whatever the trains do
	auto const control{m_memcell != nullptr ? m_memcell->Value1() : 0.0};
	auto const closed{control > 0.0 || (control == 0.0 && m_hold > 0.0)};
	if (closed != m_closed)
	{
		WriteLog(std::format("Level crossing \"{}\" {}{}, stops: {}", m_name, closed ? "closed" : "opened",
		                     control != 0.0 && m_memcell != nullptr ? std::format(" by memory cell \"{}\"", m_memcell->name()) : std::string{" by the trains"}, m_stops.size()));
		close(closed);
	}
}

// tells the drivers whether they can go
void roadpoint_node::close(bool const Closed)
{
	m_closed = Closed;
	// only the vehicles heading for the crossing are stopped, at the stops ahead of it; the ones past them leave it
	for (std::size_t idx = 0; idx < m_stops.size() && idx < m_events.size(); ++idx)
	{
		static_cast<stop_event *>(m_events[idx])->m_velocity = (Closed ? 0.0 : -1.0);
	}
	if (m_memcell != nullptr && m_memcell->Value2() != (Closed ? 1.0 : 0.0))
	{
		m_memcell->UpdateValues("", 0.0, Closed ? 1.0 : 0.0, basic_event::flags::value2);
	}
}

// puts a waiting vehicle on the road when its time comes
void roadpoint_node::update_spawn(double const Deltatime)
{
	if (false == m_prepared)
	{
		// the point was made in the editor, or the scenery was loaded for editing
		prepare();
	}
	take_stuck(Deltatime);
	if (m_pool.empty() || m_lanes.empty())
	{
		return;
	}
	m_timer -= Deltatime;
	if (m_timer > 0.0)
	{
		return;
	}
	// not with something in the way
	auto const *entry{obstructed() ? nullptr : draw_waiting()};
	if (entry == nullptr)
	{
		m_timer = retry_period;
		return;
	}
	auto *vehicle{entry->vehicle};
	// it comes back the way it was made: whole, at speed, with the driver told to drive on
	vehicle->bEnabled = true;
	vehicle->physics->repair_damage();
	vehicle->physics->SetV(entry->velocity);
	vehicle->place_on_track(m_lanes.front(), m_offset + 0.5 * vehicle->physics->Dim.L, false);
	if (vehicle->Mechanik != nullptr)
	{
		// the same order a vehicle put in the scenery gets; it has the driver forget the road they knew
		vehicle->Mechanik->PutCommand("Timetable:", m_state.velocity, 0, nullptr);
	}
	m_timer = m_state.interval * (1.0 + m_state.variation * LocalRandom(-1.0, 1.0));
}

// vehicles of the point which got stuck are taken off the road, to wait for their next turn: the ones standing still
// for too long, unless it's a closed level crossing or a bus in its bay they wait at, and the ones which started to go backwards
void roadpoint_node::take_stuck(double const Deltatime)
{
	for (auto &entry : m_pool)
	{
		auto *vehicle{entry.vehicle};
		if (false == vehicle->bEnabled || vehicle->MyTrack == nullptr || (simulation::Train != nullptr && simulation::Train->Dynamic() == vehicle))
		{
			// not on the road, or taken over by the user
			entry.standing = 0.0;
			continue;
		}
		auto const speed{vehicle->physics->V()};
		// forward is the way it went when it was put on the road
		auto const backwards{speed * entry.velocity < 0.0 && std::abs(speed) > reverse_speed};
		if (std::abs(speed) > stuck_speed || simulation::Roadpoints.holds(*vehicle) || simulation::Roads.busstop_holds(*vehicle))
		{
			entry.standing = 0.0;
		}
		else
		{
			entry.standing += Deltatime;
		}
		if (backwards || entry.standing > stuck_time)
		{
			WriteLog("Road traffic: vehicle \"" + vehicle->name() + "\" taken off the road, " + (backwards ? "it was going backwards" : "it stood still for too long"));
			entry.standing = 0.0;
			vehicle->bEnabled = false;
			TDynamicObject::bDynamicRemove = true;
		}
	}
}

// true if there's a vehicle where the next one would be put on the road
bool roadpoint_node::obstructed() const
{
	auto const in_the_way = [this](TDynamicObject const *Other) { return Other != nullptr && planar_distance(Other->GetPosition(), m_state.position) < clear_zone; };
	auto const *lane{m_lanes.front()};
	return std::ranges::any_of(std::array<TTrack const *, 3>{lane, lane->trPrev, lane->trNext},
	                           [&in_the_way](TTrack const *Track) { return Track != nullptr && std::ranges::any_of(Track->Dynamics, in_the_way); });
}

// one of the vehicles which wait, picked at random; nullptr if none does
roadpoint_node::pooled_vehicle const *roadpoint_node::draw_waiting() const
{
	std::vector<pooled_vehicle const *> ready;
	for (auto const &entry : m_pool)
	{
		if (false == entry.vehicle->bEnabled && entry.vehicle->MyTrack == nullptr)
		{
			ready.emplace_back(&entry);
		}
	}
	if (ready.empty())
	{
		return nullptr;
	}
	return ready[std::min(ready.size() - 1, static_cast<std::size_t>(LocalRandom(0.0, static_cast<double>(ready.size()))))];
}

// takes away the road vehicles which got to the point
void roadpoint_node::update_despawn() const
{
	for (auto const *lane : m_lanes)
	{
		for (auto *vehicle : lane->Dynamics)
		{
			if (vehicle == nullptr || false == vehicle->bEnabled || vehicle->physics->CategoryFlag != 2)
			{
				continue;
			}
			if (simulation::Train != nullptr && simulation::Train->Dynamic() == vehicle)
			{
				// not the one the user sits in
				continue;
			}
			if (planar_distance(vehicle->GetPosition(), m_state.position) > m_state.radius + 0.5 * vehicle->physics->Dim.L)
			{
				continue;
			}
			// the way vehicles reaching the end of the scenery go: marked here, taken off the road once all vehicles made their move
			vehicle->bEnabled = false;
			TDynamicObject::bDynamicRemove = true;
		}
	}
}

// generates geometry of the stop lines
std::vector<scene::shape_node> roadpoint_node::create_shapes() const
{
	std::vector<scene::shape_node> shapes;
	std::vector<world_vertex> vertices;
	// the lines lie over the surface along the vertical at the point, which is the y of the world on the plane only
	auto const lift{world_geometry::up_at(m_state.position) * line_lift};
	glm::vec3 const upwards{world_geometry::up_at(m_state.position)};
	if (m_state.kind == kind_type::crosswalk && m_onroad)
	{
		// stripes laid along the road, side by side from one edge of it to the other
		auto across{world_geometry::level_left(m_state.position, m_along)};
		if (glm::length2(across) > 1e-12)
		{
			across = glm::normalize(across);
			auto const reach{m_halfwidth - stopline_inset};
			auto const stripes{std::max(1, static_cast<int>(std::floor((2.0 * reach + stripe_width) / (2.0 * stripe_width))))};
			// the stripes are spread evenly over the width, with one at each edge
			auto const first{-0.5 * (stripes * 2 - 1) * stripe_width};
			auto const back{-m_along * static_cast<double>(m_state.length)};
			for (int stripe = 0; stripe < stripes; ++stripe)
			{
				auto const offset{first + stripe * 2.0 * stripe_width};
				auto const right{m_state.position + across * offset + m_along * (0.5 * m_state.length) + lift};
				auto const left{right + across * stripe_width};
				vertices.push_back({right + back, upwards, {0.f, 0.f}});
				vertices.push_back({right, upwards, {1.f, 0.f}});
				vertices.push_back({left + back, upwards, {0.f, 1.f}});
				vertices.push_back({right, upwards, {1.f, 0.f}});
				vertices.push_back({left, upwards, {1.f, 1.f}});
				vertices.push_back({left + back, upwards, {0.f, 1.f}});
			}
		}
	}
	for (auto const &stop : m_stops)
	{
		if (m_state.kind != kind_type::crossing || false == m_state.stoplines)
		{
			break;
		}
		// a line across the lane, ending where the vehicles are to stop
		auto across{world_geometry::level_left(stop.position, stop.direction)};
		if (glm::length2(across) < 1e-12)
		{
			continue;
		}
		across = glm::normalize(across);
		auto back{world_geometry::level_vector(stop.position, -stop.direction)};
		back = glm::normalize(back) * stopline_width;
		auto const reach{std::max(0.25, 0.5 * stop.width - stopline_inset)};
		auto const right{stop.position - across * reach + lift};
		auto const left{stop.position + across * reach + lift};
		vertices.push_back({right + back, upwards, {0.f, 0.f}});
		vertices.push_back({right, upwards, {1.f, 0.f}});
		vertices.push_back({left + back, upwards, {0.f, 1.f}});
		vertices.push_back({right, upwards, {1.f, 0.f}});
		vertices.push_back({left, upwards, {1.f, 1.f}});
		vertices.push_back({left + back, upwards, {0.f, 1.f}});
	}
	if (false == vertices.empty())
	{
		lighting_data paint;
		paint.diffuse = glm::vec4{0.92f, 0.92f, 0.92f, 1.f};
		paint.ambient = paint.diffuse;
		scene::shape_node shape;
		shape.make_terrain(GfxRenderer->Fetch_Material("colored"), std::move(vertices), glm::dvec3{0.0});
		shape.lighting(paint);
		shapes.emplace_back(std::move(shape));
	}
	return shapes;
}

// puts geometry of the point in the scene as shapes of its own, which can be taken back
void roadpoint_node::show()
{
	if (m_shapes.shown() || m_editorremoved || simulation::Region == nullptr)
	{
		return;
	}
	m_shapes.show(create_shapes(), m_state.position);
}

void roadpoint_node::hide()
{
	m_shapes.hide();
}

// radius() subclass details, calculates node's bounding radius
float roadpoint_node::radius_() const
{
	if (m_state.kind == kind_type::crossing)
	{
		return m_state.clearance + 5.f;
	}
	return m_state.kind == kind_type::crosswalk ? static_cast<float>(m_halfwidth) + m_state.length : m_state.radius;
}

// serialize() subclass details, sends content of the subclass to provided stream
void roadpoint_node::serialize_(std::ostream &Output) const
{
	// TODO: implement
}

// deserialize() subclass details, restores content of the subclass from provided stream
void roadpoint_node::deserialize_(std::istream &Input)
{
	// TODO: implement
}

// export() subclass details, sends basic content of the class in legacy (text) format to provided stream
void roadpoint_node::export_as_text_(std::ostream &Output) const
{
	auto const type{keyword(m_state.kind)};
	Output << type << ' ';
	auto const precision{Output.precision(std::numeric_limits<double>::digits10)};
	Output << m_state.position.x << ' ' << m_state.position.y << ' ' << m_state.position.z << ' ';
	Output.precision(precision);
	switch (m_state.kind)
	{
	case kind_type::crossing:
	{
		Output << "clearance " << m_state.clearance << ' ' << "warning " << m_state.warning << ' ' << "stoplines " << (m_state.stoplines ? "yes" : "no") << ' ';
		if (false == m_state.memcell.empty())
		{
			Output << "memcell " << m_state.memcell << ' ';
		}
		break;
	}
	case kind_type::spawn:
	{
		Output << "interval " << m_state.interval << ' ' << "variation " << m_state.variation << ' ' << "velocity " << m_state.velocity << ' ' << "count " << m_state.count << ' ';
		for (auto const &vehicle : m_state.vehicles)
		{
			// the way vehicles are put in a scenery. the path and the offset are there to keep that form, the point doesn't use them
			Output << "node -1 0 none dynamic " << vehicle.folder << ' ' << vehicle.skin << ' ' << vehicle.type << " none 0 headdriver " << m_state.velocity << ' ' << vehicle.load << ' ';
			if (vehicle.load > 0 && false == vehicle.loadtype.empty())
			{
				Output << vehicle.loadtype << ' ';
			}
			Output << "enddynamic ";
		}
		break;
	}
	case kind_type::despawn:
	{
		Output << "radius " << m_state.radius << ' ';
		break;
	}
	case kind_type::crosswalk:
	{
		Output << "length " << m_state.length << ' ';
		break;
	}
	}
	Output << "end" << type << "\n";
}

// legacy style initialization, to be performed when the lanes of the roads are tied together
void roadpoint_table::InitRoadpoints() const
{
	for (auto *point : m_items)
	{
		if (point == nullptr)
		{
			continue;
		}
		point->bind();
		if (false == Global.editor_session)
		{
			// the vehicles are made now, so they don't hold the simulation up later. a scenery opened for editing
			// does without them until the simulation is run
			point->prepare();
		}
	}
}

// lets go of the lanes and the rails, ahead of a change of the roads
void roadpoint_table::unbind() const
{
	for (auto *point : m_items)
	{
		if (point != nullptr)
		{
			point->unbind();
		}
	}
}

// ties all points anew, after the roads were changed
void roadpoint_table::bind() const
{
	for (auto *point : m_items)
	{
		if (point == nullptr)
		{
			continue;
		}
		// the stop lines go where the lanes are now
		point->hide();
		point->bind();
		if (m_geometry)
		{
			point->show();
		}
	}
}

// puts geometry of the points in the scene
void roadpoint_table::create_geometry()
{
	m_geometry = true;
	for (auto *point : m_items)
	{
		if (point != nullptr)
		{
			point->show();
		}
	}
}

// lets go of what a region of the logic about to go away holds
void roadpoint_table::let_go(std::unordered_set<TTrack const *> const &Tracks, std::unordered_set<TMemCell const *> const &Cells) const
{
	for (auto *point : m_items)
	{
		if (point != nullptr)
		{
			point->let_go(Tracks, Cells);
		}
	}
}

// the points the regions of the logic loaded bring something for tie themselves anew
void roadpoint_table::bind_added(std::size_t const Firstpath) const
{
	auto const &paths{simulation::Paths.sequence()};
	auto const added{std::ranges::subrange(std::next(paths.begin(), static_cast<std::ptrdiff_t>(std::min(Firstpath, paths.size()))), paths.end())};
	for (auto *point : m_items)
	{
		if (point == nullptr)
		{
			continue;
		}
		if (point->memcell_back() || std::ranges::any_of(added, [point](TTrack const *Track) { return Track != nullptr && point->reached_by(*Track); }))
		{
			// the next update ties it
			point->unbind();
		}
	}
}

// true if specified vehicle stands in the line of vehicles held by a closed level crossing
bool roadpoint_table::holds(TDynamicObject const &Vehicle) const
{
	return std::ranges::any_of(m_items, [&Vehicle](roadpoint_node const *Point) { return Point != nullptr && Point->holds(Vehicle); });
}

// true if specified vehicle is one a spawn point puts on the road again after it was taken off
bool roadpoint_table::pools(TDynamicObject const &Vehicle) const
{
	return std::ranges::any_of(m_items, [&Vehicle](roadpoint_node const *Point) { return Point != nullptr && Point->pools(Vehicle); });
}

// to be called with each step of the simulation
void roadpoint_table::update(double const Deltatime) const
{
	for (auto *point : m_items)
	{
		if (point != nullptr)
		{
			point->update(Deltatime);
		}
	}
}

//---------------------------------------------------------------------------
