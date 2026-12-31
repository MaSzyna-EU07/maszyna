/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "world/Road.h"
#include "world/worldimport.h"
#include "world/levelgeometry.h"

#include "world/JunctionFurniture.h"
#include "world/JunctionWays.h"
#include "world/RoadOrder.h"
#include "world/RoadCrossing.h"
#include "world/CrossingPanels.h"
#include "world/Sweep.h"
#include "model/AnimModel.h"
#include "model/Model3d.h"
#include "world/TrackRails.h"
#include "world/RoadRough.h"
#include "model/AnimModel.h"
#include "world/Track.h"
#include "vehicle/DynObj.h"
#include "simulation/simulation.h"
#include "simulation/simulationtime.h"
#include "scene/scene.h"
#include "rendering/renderer.h"
#include "utilities/globalgraphics.h"
#include "utilities/Logs.h"
#include "utilities/parser.h"
#include <algorithm>
#include <array>
#include <format>
#include "utilities/utilities.h"
#include "physics/vehicle.h"

#include <cmath>
#include <functional>
#include <memory>
#include <span>
#include <string_view>
#include <type_traits>
#include <utility>
#include <variant>

namespace
{

// dimensions of the markings, in metres
// NOTE: these give a layout resembling an ordinary polish road, they weren't taken from the regulations
constexpr double line_width{0.12};
constexpr double line_spacing{0.12}; // gap between two lines painted side by side
constexpr double line_lift{0.02}; // the markings are raised over the surface, so the two don't fight for depth
constexpr double edge_inset{0.15}; // distance between the edge of the surface and the line running along it
constexpr double dash_period{12.0}; // a third of it is painted, the rest is the gap
constexpr double dash_step{2.0}; // longest straight piece of a painted line
// speed and reach of the paths made to turn the vehicles back at a loose end of the road
constexpr float turn_velocity{10.f};
constexpr double turn_reach{6.0};
// length of the paths left of the lanes at the ends of a piece which gains or loses lanes
constexpr double lane_lead{2.0};

// placement of a cross-section of the road
struct axis_frame
{
	glm::dvec3 position;
	glm::dvec3 tangent; // direction of the axis
	glm::dvec3 left; // direction across the road, tilted by the roll
	double roll{0.0};
};

// the axis of a road piece; a cubic bezier curve, the same thing the paths of the tracks are made of
class road_axis
{

  public:
	explicit road_axis(segment_data const &Path)
	{
		auto const &start{Path.points[segment_data::point::start]};
		auto const &end{Path.points[segment_data::point::end]};
		auto const &control1{Path.points[segment_data::point::control1]};
		auto const &control2{Path.points[segment_data::point::control2]};
		m_curved = (control1 != glm::dvec3{0.0}) || (control2 != glm::dvec3{0.0});
		m_points[0] = start;
		m_points[3] = end;
		if (m_curved)
		{
			m_points[1] = start + control1;
			m_points[2] = end + control2;
		}
		else
		{
			// a straight gets its control points in thirds of the length, the way the tracks do it
			m_points[1] = start + (end - start) / 3.0;
			m_points[2] = end - (end - start) / 3.0;
		}
		m_rolls = {glm::radians(static_cast<double>(Path.rolls[0])), glm::radians(static_cast<double>(Path.rolls[1]))};
		m_radius = std::abs(Path.radius);
		// distances along the curve for evenly spaced values of its parameter, to convert the former into the latter
		m_stations.resize(samples + 1);
		m_stations[0] = 0.0;
		auto previous{m_points[0]};
		for (int idx = 1; idx <= samples; ++idx)
		{
			auto const current{point(static_cast<double>(idx) / samples)};
			m_stations[idx] = m_stations[idx - 1] + glm::distance(previous, current);
			previous = current;
		}
	}
	bool curved() const
	{
		return m_curved;
	}
	double length() const
	{
		return m_stations.back();
	}
	// control vector of specified end of the curve, relative to that end
	glm::dvec3 control(int const End) const
	{
		return End == 0 ? m_points[1] - m_points[0] : m_points[2] - m_points[3];
	}
	glm::dvec3 point(double const T) const
	{
		auto const u{1.0 - T};
		return u * u * u * m_points[0] + 3.0 * u * u * T * m_points[1] + 3.0 * u * T * T * m_points[2] + T * T * T * m_points[3];
	}
	// curvature of the axis seen from above, positive when it bends to the left
	double curvature(double const T) const
	{
		// seen from above in the plan of the scenery: the world itself on the plane, where y is up
		auto const first{world_geometry::plan_vector(derivative(T))};
		auto const second{world_geometry::plan_vector(6.0 * (1.0 - T) * (m_points[2] - 2.0 * m_points[1] + m_points[0]) + 6.0 * T * (m_points[3] - 2.0 * m_points[2] + m_points[1]))};
		auto const speedsquared{first.x * first.x + first.z * first.z};
		if (speedsquared < 1e-9)
		{
			return 0.0;
		}
		return (second.x * first.z - second.z * first.x) / (speedsquared * std::sqrt(speedsquared));
	}
	// cross-section at specified value of the curve parameter
	axis_frame frame(double const T) const
	{
		axis_frame frame;
		frame.position = point(T);
		auto direction{derivative(T)};
		if (glm::length2(direction) < 1e-9)
		{
			// a control point placed right at the end of the curve
			direction = derivative(std::clamp(T, 0.01, 0.99));
		}
		if (glm::length2(direction) < 1e-9)
		{
			direction = m_points[3] - m_points[0];
		}
		if (glm::length2(direction) < 1e-9)
		{
			direction = glm::dvec3{0.0, 0.0, 1.0};
		}
		frame.tangent = glm::normalize(direction);
		// with the y axis up and the vehicle facing along z its left side is at positive x. level across the vertical at the point,
		// which is the y of the world on the plane only
		auto across{world_geometry::level_left(frame.position, frame.tangent)};
		across = (glm::length2(across) < 1e-9 ? world_geometry::level_vector(frame.position, glm::dvec3{1.0, 0.0, 0.0}) : glm::normalize(across));
		// positive roll lowers the right side of the road, same as it does for the tracks
		frame.roll = glm::mix(m_rolls[0], m_rolls[1], T);
		frame.left = across * std::cos(frame.roll) + world_geometry::up_at(frame.position) * std::sin(frame.roll);
		return frame;
	}
	// cross-section at specified distance from the start of the axis
	axis_frame at(double const Station) const
	{
		return frame(parameter(Station));
	}
	// control vector of specified end of a part of the curve, relative to that end
	glm::dvec3 control(int const End, double const From, double const To) const
	{
		if (From <= 0.0 && To >= 1.0)
		{
			return control(End);
		}
		// a part of a cubic curve is a cubic curve, with the tangents scaled to the part of the parameter range it takes
		return End == 0 ? derivative(From) * ((To - From) / 3.0) : derivative(To) * (-(To - From) / 3.0);
	}
	// value of the curve parameter at specified distance from the start of the axis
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
		// first of the sampled distances past the requested one; it's never the very first sample
		auto const idx{std::distance(m_stations.begin(), std::ranges::upper_bound(m_stations, Station))};
		auto const span{m_stations[idx] - m_stations[idx - 1]};
		auto const fraction{span > 0.0 ? (Station - m_stations[idx - 1]) / span : 0.0};
		return (static_cast<double>(idx - 1) + fraction) / samples;
	}
	// part of the length of the axis which lies before specified value of the curve parameter
	double fraction(double const T) const
	{
		if (T <= 0.0 || length() <= 0.0)
		{
			return 0.0;
		}
		if (T >= 1.0)
		{
			return 1.0;
		}
		auto const position{T * samples};
		auto const idx{std::min(samples - 1, static_cast<int>(position))};
		return glm::mix(m_stations[idx], m_stations[idx + 1], position - idx) / length();
	}
	// length of pieces the road is cut into along the axis; follows the rules the tracks use
	double step() const
	{
		if (false == m_curved)
		{
			return 10.0;
		}
		auto const fidelity{std::max(1.0, static_cast<double>(Global.SplineFidelity))};
		return std::clamp(m_radius != 0.0 ? m_radius * 0.02 / fidelity : length() * 0.1, 2.0 / fidelity, 10.0 / fidelity);
	}

  private:
	static constexpr int samples{64};

	glm::dvec3 derivative(double const T) const
	{
		auto const u{1.0 - T};
		return 3.0 * u * u * (m_points[1] - m_points[0]) + 6.0 * u * T * (m_points[2] - m_points[1]) + 3.0 * T * T * (m_points[3] - m_points[2]);
	}

	std::array<glm::dvec3, 4> m_points;
	std::array<double, 2> m_rolls{};
	double m_radius{0.0};
	bool m_curved{false};
	std::vector<double> m_stations;
};

// lines of a road a corner of a cross-section can be measured from. on a piece which gains or loses lanes the edges
// and the line the directions meet at move across the axis along the way, each on its own
enum class profile_anchor : int
{
	anchor_axis = 0,
	anchor_left = 1, // left edge of the lanes
	anchor_right = 2, // right edge of the lanes
	anchor_middle = 3 // the line the two directions meet at
};
using enum profile_anchor;

// corner of the cross-section of something laid along the road
struct profile_point
{
	double offset; // distance from the axis, positive to the left. this part of it follows the taper of the road
	double height; // above the surface
	float texture; // texture coordinate across the road
	double shift{0.0}; // further distance from the axis, which the taper leaves alone
	double spread{0.0}; // how much of the gap between the two directions of the road it's moved by: 0.5 for their left edge, -0.5 for the right one
	double grow{0.0}; // what the shift changes by along the axis, evenly
	double sink{0.0}; // what the height changes by along the axis, evenly
	profile_anchor anchor{anchor_axis}; // line of the road the corner is measured from
	double bay{0.0}; // side of the road the corner is led away on along the bays for the buses: 1 left, -1 right, 0: it isn't
	double baytile{0.0}; // if set the coordinate of the image grows by one for each that many metres the corner is led away by
	double tile{0.0}; // if set the image is laid across the road by where the corner is: its coordinate grows by one for each that many metres from the axis
};

// how far the taper of a road has got at specified part of its length. it starts and ends level, so the pieces of a road
// meet without a bend in their edges, and it's what a lane running from one width to another comes to on a straight
double taper_progress(double const Fraction)
{
	auto const t{std::clamp(Fraction, 0.0, 1.0)};
	return t * t * (3.0 - 2.0 * t);
}

// the corners of two sections following one another, and what the triangles between them take
struct loft_rows
{
	std::vector<glm::dvec3> const &previous;
	std::vector<glm::dvec3> const &current;
	std::vector<float> const &previoustexture;
	std::vector<float> const &currenttexture;
	float texturestart;
	float textureend;
};

// the band between the corners Idx and Idx + 1 of the two sections, split into Parts alike across, with the given normals
void loft_band(std::vector<world_vertex> &Output, loft_rows const &Rows, std::size_t const Idx, int const Parts, glm::vec3 const &Normalstart, glm::vec3 const &Normalend)
{
	// the corners themselves at the two ends of the band, so a band in one part is made of them alone
	auto const at = [Idx, Parts](auto const &Values, int const Part) {
		if (Part == 0)
		{
			return Values[Idx];
		}
		if (Part == Parts)
		{
			return Values[Idx + 1];
		}
		return Values[Idx] + (Values[Idx + 1] - Values[Idx]) * static_cast<std::remove_cvref_t<decltype(Values[Idx])>>(static_cast<double>(Part) / Parts);
	};
	for (int part = 0; part < Parts; ++part)
	{
		world_vertex const leftstart{at(Rows.previous, part), Normalstart, {at(Rows.previoustexture, part), Rows.texturestart}};
		world_vertex const rightstart{at(Rows.previous, part + 1), Normalstart, {at(Rows.previoustexture, part + 1), Rows.texturestart}};
		world_vertex const leftend{at(Rows.current, part), Normalend, {at(Rows.currenttexture, part), Rows.textureend}};
		world_vertex const rightend{at(Rows.current, part + 1), Normalend, {at(Rows.currenttexture, part + 1), Rows.textureend}};
		Output.push_back(leftstart);
		Output.push_back(rightstart);
		Output.push_back(leftend);

		Output.push_back(rightstart);
		Output.push_back(rightend);
		Output.push_back(leftend);
	}
}

// how much wider the road is at the part of its length than its lanes make it
double taper_scale(std::array<float, 2> const &taper, double const fraction)
{
	return taper[0] == taper[1] ? static_cast<double>(taper[0]) : glm::mix(static_cast<double>(taper[0]), static_cast<double>(taper[1]), taper_progress(fraction));
}

// each band is flat across the road, and follows its bends along it. side: the way across the band, from its right corner to its left one
glm::vec3 band_normal(axis_frame const &frame, glm::dvec3 const &side)
{
	auto const result{glm::cross(frame.tangent, side)};
	return glm::vec3{glm::length2(result) < 1e-12 ? world_geometry::up_at(frame.position) : glm::normalize(result)};
}

// how many parts each band has to be split into for its corners to be no farther apart than the given distance, at the wider of its ends
void split_bands(std::vector<glm::dvec3> const &start, std::vector<glm::dvec3> const &end, double const across, std::vector<int> &parts)
{
	for (std::size_t idx = 0; idx + 1 < parts.size(); ++idx)
	{
		auto const widest{std::max(glm::distance(start[idx], start[idx + 1]), glm::distance(end[idx], end[idx + 1]))};
		parts[idx] = std::max(1, static_cast<int>(std::ceil(widest / across - 0.001)));
	}
}

// the bands between two sections following one another
void loft_bands(std::vector<world_vertex> &output, loft_rows const &rows, std::vector<int> const &parts, axis_frame const &startframe, axis_frame const &endframe)
{
	for (std::size_t idx = 0; idx + 1 < parts.size(); ++idx)
	{
		auto const normalstart{band_normal(startframe, rows.previous[idx] - rows.previous[idx + 1])};
		auto const normalend{band_normal(endframe, rows.current[idx] - rows.current[idx + 1])};
		loft_band(output, rows, idx, parts[idx], normalstart, normalend);
	}
}

// distances from the start of the axis the sections of something laid along a part of it are at: Count parts alike, cut at the bends
// of the bays as well
std::vector<double> loft_stations(double const From, double const To, int const Count, std::vector<road_busbay::span> const &Bays)
{
	std::vector<double> stations;
	stations.reserve(static_cast<std::size_t>(Count) + 1);
	for (int section = 0; section <= Count; ++section)
	{
		stations.emplace_back(From + (To - From) * section / Count);
	}
	if (false == Bays.empty())
	{
		road_busbay::add_bends(stations, Bays, From, To);
	}
	return stations;
}

// what a profile is laid along: the axis, and the road it's done for, which says how the offsets of the profile change along the axis
struct loft_ground
{
	road_axis const &axis;
	road_node::state const &road;
	double texturelength;
	std::vector<road_busbay::span> const &bays; // the bays for the buses along the piece, for the corners which are led away along them
};

// the corners of the section of a profile at the station, with their coordinates of the image across the road
axis_frame loft_section(loft_ground const &Ground, std::vector<profile_point> const &Profile, double const Station, std::vector<glm::dvec3> &Corners, std::vector<float> &Textures)
{
	auto const &[axis, road, texturelength, bays]{Ground};
	auto const &median{road.median.width};
	auto const frame{axis.at(Station)};
	auto const fraction{axis.length() > 0.0 ? Station / axis.length() : 0.0};
	auto const scale{taper_scale(road.taper, fraction)};
	auto const gap{false == road.divided() ? 0.0 : glm::mix(static_cast<double>(median[0]), static_cast<double>(median[1]), taper_progress(fraction))};
	// where the lines the corners are measured from are at this section
	std::array lead{0.0, 0.0, 0.0, 0.0};
	if (std::ranges::any_of(Profile, [](profile_point const &Point) { return Point.anchor != anchor_axis; }))
	{
		auto const half{0.5 * road.breadth(fraction)};
		lead = {0.0, half, -half, road.middle(fraction)};
	}
	for (std::size_t idx = 0; idx < Profile.size(); ++idx)
	{
		auto const &point{Profile[idx]};
		auto const aside{point.bay == 0.0 ? 0.0 : point.bay * road_busbay::push(bays, point.bay > 0.0, Station)};
		auto const across{lead[static_cast<std::size_t>(point.anchor)] + (point.offset * scale + point.shift + point.spread * gap + point.grow * fraction) + aside};
		Corners[idx] = frame.position + frame.left * across + world_geometry::up_at(frame.position) * (point.height + point.sink * fraction);
		Textures[idx] = (point.tile > 0.0 ? static_cast<float>(point.texture + across / point.tile) : point.texture);
		if (point.baytile > 0.0)
		{
			Textures[idx] += static_cast<float>(aside / point.baytile);
		}
	}
	return frame;
}

// stretches provided profile along a part of the axis. the profile points go left to right, each two neighbours make a band of triangles.
// Across: if set, each band is split so no two points of a section are farther apart across it; the same along the whole part, so
// the bands of two sections meet point for point
void loft(std::vector<world_vertex> &Output, loft_ground const &Ground, std::vector<profile_point> const &Profile, double const From, double const To, double const Step, double const Across = 0.0)
{
	if (Profile.size() < 2 || To <= From || Step <= 0.0)
	{
		return;
	}
	auto const &bays{Ground.bays};
	auto const texturelength{Ground.texturelength};
	auto const count{std::max(1, static_cast<int>(std::ceil((To - From) / Step - 0.001)))};
	auto const pointcount{Profile.size()};
	std::vector<glm::dvec3> previous(pointcount);
	std::vector<glm::dvec3> current(pointcount);
	std::vector<float> previoustexture(pointcount);
	std::vector<float> currenttexture(pointcount);
	auto const stations{loft_stations(From, To, count, bays)};
	// how many parts each band is split into across: as many as its widest end needs
	std::vector parts(pointcount, 1);
	if (Across > 0.0)
	{
		loft_section(Ground, Profile, From, previous, previoustexture);
		loft_section(Ground, Profile, To, current, currenttexture);
		split_bands(previous, current, Across, parts);
		// along a bay the road can be the widest away from both ends
		for (std::size_t section = 0; false == bays.empty() && section < stations.size(); ++section)
		{
			std::vector partshere(pointcount, 1);
			loft_section(Ground, Profile, stations[section], current, currenttexture);
			split_bands(current, current, Across, partshere);
			std::ranges::transform(parts, partshere, parts.begin(), [](int const Left, int const Right) { return std::max(Left, Right); });
		}
	}
	axis_frame previousframe;
	double previousstation{From};

	for (std::size_t section = 0; section < stations.size(); ++section)
	{
		auto const station{stations[section]};
		auto const frame{loft_section(Ground, Profile, station, current, currenttexture)};
		if (section > 0)
		{
			loft_rows const rows{previous, current, previoustexture, currenttexture, static_cast<float>(previousstation / texturelength), static_cast<float>(station / texturelength)};
			loft_bands(Output, rows, parts, previousframe, frame);
		}
		previous.swap(current);
		previoustexture.swap(currenttexture);
		previousframe = frame;
		previousstation = station;
	}
}

// shape of a line running beside a part of the axis of a road, from one distance from the axis to another, positive being to the left.
// From, To: values of the curve parameter of the axis. the line is laid out the way the axis goes
segment_data offset_path(segment_data const &Axis, road_axis const &Centre, double const From, double const To, double const Fromoffset, double const Tooffset)
{
	auto const begin{Centre.frame(From)};
	auto const end{Centre.frame(To)};

	segment_data path;
	path.points[segment_data::point::start] = begin.position + begin.left * Fromoffset;
	path.points[segment_data::point::end] = end.position + end.left * Tooffset;
	if (Centre.curved() || Fromoffset != Tooffset)
	{
		// a line running beside a bend is shorter or longer than the bend itself, and so are its control vectors.
		// the control vectors go along the axis at both ends, which is what makes the lane meet the next piece without a bend
		path.points[segment_data::point::control1] = Centre.control(0, From, To) * std::max(0.05, 1.0 - Fromoffset * std::cos(begin.roll) * Centre.curvature(From));
		path.points[segment_data::point::control2] = Centre.control(1, From, To) * std::max(0.05, 1.0 - Tooffset * std::cos(end.roll) * Centre.curvature(To));
		// if the roll changes along the road its sides rise or fall relative to the axis
		auto const climb{(Tooffset * std::sin(end.roll) - Fromoffset * std::sin(begin.roll)) / 3.0};
		world_geometry::raise_at(path.points[segment_data::point::control1], begin.position, climb);
		world_geometry::raise_at(path.points[segment_data::point::control2], end.position, -climb);
	}
	path.rolls = {From <= 0.0 ? Axis.rolls[0] : glm::mix(Axis.rolls[0], Axis.rolls[1], static_cast<float>(From)),
	              To >= 1.0 ? Axis.rolls[1] : glm::mix(Axis.rolls[0], Axis.rolls[1], static_cast<float>(To))};
	if (Axis.radius != 0.f)
	{
		// the lanes on the inner side of the bend have it tighter
		auto const turn{Centre.curvature(0.5 * (From + To)) >= 0.0 ? 1.0 : -1.0};
		path.radius = static_cast<float>(std::max(1.0, std::abs(Axis.radius) - turn * 0.5 * (Fromoffset + Tooffset)));
	}
	return path;
}

// turns a line laid out along the axis of a road into the path of a lane. Against: the lane goes against the axis
segment_data lane_shape(segment_data Path, bool const Against)
{
	if (Against)
	{
		std::swap(Path.points[segment_data::point::start], Path.points[segment_data::point::end]);
		std::swap(Path.points[segment_data::point::control1], Path.points[segment_data::point::control2]);
		Path.rolls = {-Path.rolls[1], -Path.rolls[0]};
	}
	if (Global.bRollFix)
	{
		// with this setting on a rolled path gets raised when it's set up, by an amount fit for a railway track.
		// the surface of the road stays where it is, so the lane is lowered beforehand to make up for it
		auto &start{Path.points[segment_data::point::start]};
		auto &end{Path.points[segment_data::point::end]};
		world_geometry::raise(start, -(std::abs(std::sin(glm::radians(static_cast<double>(Path.rolls[0])))) * 0.75));
		world_geometry::raise(end, -(std::abs(std::sin(glm::radians(static_cast<double>(Path.rolls[1])))) * 0.75));
	}
	return Path;
}

// corner of a cross-section which changes along the road
struct section_corner
{
	double offset; // distance from the axis, positive to the left
	double height;
	float texture;
};

// stretches a profile whose corners move from one cross-section to the next along the axis.
// Shape: fills in the corners, left to right, for specified distance from the start of the axis; it has to give the same number of them each time
template <class Shape_>
void sweep(std::vector<world_vertex> &Output, road_axis const &Axis, std::vector<double> const &Stations, double const Texturelength, Shape_ Shape)
{
	auto const normal = [](axis_frame const &Frame, glm::dvec3 const &Across) {
		auto const result{glm::cross(Frame.tangent, Across)};
		return glm::vec3{glm::length2(result) < 1e-12 ? world_geometry::up_at(Frame.position) : glm::normalize(result)};
	};
	std::vector<section_corner> corners;
	std::vector<section_corner> previouscorners;
	std::vector<glm::dvec3> previous;
	std::vector<glm::dvec3> current;
	axis_frame previousframe;
	double previousstation{0.0};
	for (std::size_t section = 0; section < Stations.size(); ++section)
	{
		auto const station{Stations[section]};
		auto const frame{Axis.at(station)};
		corners.clear();
		Shape(station, corners);
		current.resize(corners.size());
		for (std::size_t idx = 0; idx < corners.size(); ++idx)
		{
			current[idx] = frame.position + frame.left * corners[idx].offset + world_geometry::up_at(frame.position) * corners[idx].height;
		}
		if (section > 0 && previous.size() == current.size())
		{
			auto const texturestart{static_cast<float>(previousstation / Texturelength)};
			auto const textureend{static_cast<float>(station / Texturelength)};
			for (std::size_t idx = 0; idx + 1 < current.size(); ++idx)
			{
				auto const normalstart{normal(previousframe, previous[idx] - previous[idx + 1])};
				auto const normalend{normal(frame, current[idx] - current[idx + 1])};
				world_vertex const leftstart{previous[idx], normalstart, {previouscorners[idx].texture, texturestart}};
				world_vertex const rightstart{previous[idx + 1], normalstart, {previouscorners[idx + 1].texture, texturestart}};
				world_vertex const leftend{current[idx], normalend, {corners[idx].texture, textureend}};
				world_vertex const rightend{current[idx + 1], normalend, {corners[idx + 1].texture, textureend}};
				Output.push_back(leftstart);
				Output.push_back(rightstart);
				Output.push_back(leftend);

				Output.push_back(rightstart);
				Output.push_back(rightend);
				Output.push_back(leftend);
			}
		}
		previous.swap(current);
		previouscorners = corners;
		previousframe = frame;
		previousstation = station;
	}
}

// closes the end of something raised over the surface with a flat face.
// Corners: outline of the face; Forward: the face looks the way the axis goes rather than back along it
void cap(std::vector<world_vertex> &Output, axis_frame const &Frame, std::vector<section_corner> const &Corners, bool const Forward, double const Tile)
{
	if (Corners.size() < 3)
	{
		return;
	}
	auto const facing{Forward ? Frame.tangent : -Frame.tangent};
	auto const up{world_geometry::up_at(Frame.position)};
	auto const point = [&Frame, &up](section_corner const &Corner) { return Frame.position + Frame.left * Corner.offset + up * Corner.height; };
	for (std::size_t idx = 1; idx + 1 < Corners.size(); ++idx)
	{
		std::array<std::size_t, 3> order{0, idx, idx + 1};
		if (glm::dot(glm::cross(point(Corners[idx]) - point(Corners[0]), point(Corners[idx + 1]) - point(Corners[0])), facing) < 0.0)
		{
			std::swap(order[1], order[2]);
		}
		for (auto const corner : order)
		{
			Output.push_back({point(Corners[corner]), glm::vec3{facing}, {static_cast<float>(Corners[corner].offset / Tile), static_cast<float>(Corners[corner].height / Tile)}});
		}
	}
}

// where a vertex lies seen from above, for what is laid flat over the world: x and z of the world as the floats they always were on
// the plane; on a curved body those of the plan of the scenery, as the world is too far from its zero there for floats and its y
// isn't up
glm::dvec2 ground_place(glm::dvec3 const &Position)
{
	if (false == world_geometry::current_body().curved())
	{
		glm::vec3 const position{Position};
		return {position.x, position.z};
	}
	return world_geometry::plan_xz(Position);
}

// the image of a surface laid flat over the world rather than along the road: Tile metres across the image, Length metres along
// it, turned by Angle degrees, for a surface with a grain (ruts, slabs) to go along the road or across it
void flatten_texture(std::vector<world_vertex> &Vertices, std::size_t const From, double const Tile, double const Length, double const Angle)
{
	if (From >= Vertices.size())
	{
		return;
	}
	auto const turn{glm::radians(Angle)};
	auto const cosine{std::cos(turn)};
	auto const sine{std::sin(turn)};
	auto const image = [Tile, Length, cosine, sine](glm::dvec3 const &Position) {
		auto const place{ground_place(Position)};
		auto const across{place.x * cosine + place.y * sine};
		auto const along{place.y * cosine - place.x * sine};
		return glm::dvec2{across / Tile, along / Length};
	};
	// the coordinates kept small by whole images taken off, the same ones for all the vertices: a whole image less doesn't change
	// the picture, so the pieces still meet without a seam, and no triangle has an edge of the coordinates wrapping round in it
	auto const whole{glm::floor(image(Vertices[From].position))};
	for (auto i = From; i < Vertices.size(); ++i)
	{
		auto const coordinates{image(Vertices[i].position) - whole};
		Vertices[i].texture = {static_cast<float>(coordinates.x), static_cast<float>(coordinates.y)};
	}
}

// a number of -1 to 1 for a square of the plan, the same whenever it's asked for
double square_noise(int const X, int const Z)
{
	auto hash{static_cast<std::uint32_t>(X) * 374761393u + static_cast<std::uint32_t>(Z) * 668265263u};
	hash = (hash ^ (hash >> 13)) * 1274126177u;
	hash ^= hash >> 16;
	return static_cast<double>(hash & 0xffffu) / 32767.5 - 1.0;
}

// smooth noise of -1 to 1 over the plan, about a wave for a unit of X and Z, with a finer one half as high on it
double ground_noise(double const X, double const Z)
{
	double sum{0.0};
	double height{1.0};
	double scale{1.0};
	for (int octave = 0; octave < 2; ++octave)
	{
		auto const x{X * scale};
		auto const z{Z * scale};
		auto const cellx{std::floor(x)};
		auto const cellz{std::floor(z)};
		auto const fx{x - cellx};
		auto const fz{z - cellz};
		auto const sx{fx * fx * (3.0 - 2.0 * fx)};
		auto const sz{fz * fz * (3.0 - 2.0 * fz)};
		auto const ix{static_cast<int>(cellx) + octave * 131};
		auto const iz{static_cast<int>(cellz) + octave * 71};
		auto const low{std::lerp(square_noise(ix, iz), square_noise(ix + 1, iz), sx)};
		auto const high{std::lerp(square_noise(ix, iz + 1), square_noise(ix + 1, iz + 1), sx)};
		sum += height * std::lerp(low, high, sz);
		height *= 0.5;
		scale *= 2.3;
	}
	return sum / 1.5;
}

// the length of a wave of an uneven road
double rough_wave(road_node::state const &Road)
{
	return std::max(0.5, static_cast<double>(Road.roughscale));
}

// the noise of an uneven road at a place, metres up or down
double rough_lift(road_node::state const &Road, glm::dvec3 const &Position)
{
	auto const wave{rough_wave(Road)};
	auto const place{ground_place(Position)};
	return Road.rough * ground_noise(place.x / wave, place.y / wave);
}

// a vertex of an uneven road moved up by the noise there, along the vertical: its y on the plane. Sign: 1 to add it, -1 to take it off
void rough_move(road_node::state const &Road, glm::dvec3 &Position, double const Sign)
{
	auto const lift{static_cast<double>(static_cast<float>(rough_lift(Road, Position)))};
	world_geometry::raise(Position, Sign * lift);
}

// the foot of a bank kept where the editor led it to the ground: the noise of an uneven road, added afterwards to all that's seen of
// it, is taken off there beforehand, so it fades out down the bank. Foot: which of the two corners of its profile the foot is
void keep_foot(std::vector<world_vertex> &Vertices, std::size_t const From, std::size_t const Foot, road_node::state const &Road)
{
	for (auto i = From; i < Vertices.size(); ++i)
	{
		// loft() puts down each band as the corners 0, 1, 0 and 1, 1, 0
		auto const corner{(i - From) % 6};
		auto const second{corner == 1 || corner == 3 || corner == 4};
		if (second == (Foot == 1))
		{
			rough_move(Road, Vertices[i].position, -1.0);
		}
	}
}

// the piece as the view of this thread sees it (world_geometry::view_scope): itself on the plane
road_node::state viewed(road_node::state const &Road)
{
	auto result{Road};
	result.axis.transform([](glm::dvec3 const &Point) { return world_geometry::view_point(Point); }, [](glm::dvec3 const &Vector) { return world_geometry::view_vector(Vector); });
	return result;
}

// triangles of the world as the view of this thread sees them, and back; as they are on the plane
void to_view(std::vector<world_vertex> &Vertices)
{
	if (world_geometry::current_view() == nullptr)
		return;
	for (auto &vertex : Vertices)
	{
		vertex.position = world_geometry::view_point(vertex.position);
		vertex.normal = glm::vec3{world_geometry::view_vector(glm::dvec3{vertex.normal})};
	}
}

void to_world(std::vector<world_vertex> &Vertices)
{
	if (world_geometry::current_view() == nullptr)
		return;
	for (auto &vertex : Vertices)
	{
		vertex.position = world_geometry::world_point(vertex.position);
		vertex.normal = glm::vec3{world_geometry::world_vector(glm::dvec3{vertex.normal})};
	}
}

std::vector<road_crossing::rail_track> rails_under(road_node::state const &Road, double const Halfwidth, std::vector<TTrack const *> &Sources);

// how far the geometry of a road piece reaches from its axis: the roadway, its sides, its kerbs
double crossing_reach(road_node::state const &Road)
{
	return 0.5 * std::max(Road.span(0.0), Road.span(1.0)) + std::max(Road.sides[0].width, Road.sides[1].width) + ((Road.kerbs[0] || Road.kerbs[1]) ? Road.kerbwidth : 0.f);
}

// the surface of the level crossing around a road piece (road_crossing::crossing_surface): the tracks it crosses and the ones either way
// along it as far as two tracks facing each other across the road may be apart, the piece between them crossing none
road_crossing::crossing_surface crossing_of(road_node::state const &Road, double const Halfwidth)
{
	auto const &start{Road.axis.points[segment_data::point::start]};
	auto const &end{Road.axis.points[segment_data::point::end]};
	glm::dvec3 direction{end.x - start.x, 0.0, end.z - start.z};
	if (glm::length(direction) < 1e-6)
		return {};
	direction = glm::normalize(direction);
	// the piece made longer either way, straight: the gap of facing tracks at the sharpest angle a crossing is made at, with its skew
	auto const extra{road_crossing::facing_gap / 0.2 + 2.0 * Halfwidth * 4.9 + 2.0};
	road_node::state longer{Road};
	longer.axis.points[segment_data::point::start] = start - direction * extra;
	longer.axis.points[segment_data::point::end] = end + direction * extra;
	longer.axis.points[segment_data::point::control1] = glm::dvec3{0.0};
	longer.axis.points[segment_data::point::control2] = glm::dvec3{0.0};
	std::vector<TTrack const *> sources;
	return road_crossing::surface_of(rails_under(longer, Halfwidth, sources), glm::dvec2{direction.x, direction.z}, Halfwidth);
}

// the rail tracks of a cell of the region whose reach meets the one of a piece of a road around Centre, each of them once
void add_rail_paths(scene::basic_cell const &Cell, glm::dvec3 const &Centre, double const Reach, std::vector<TTrack *> &Paths)
{
	if (glm::length(Cell.area().center - Centre) > Cell.area().radius + Reach)
		return;
	for (auto *path : Cell.m_directories.paths)
	{
		if (path == nullptr || path->m_editorremoved || (path->iCategoryFlag & 1) == 0)
			continue;
		if (glm::length(path->location() - Centre) > path->radius() + Reach + 1.0)
			continue;
		if (std::ranges::find(Paths, path) == Paths.end())
			Paths.push_back(path);
	}
}

// the lines of a road piece the tracks are looked for along: its axis, both its edges and both its ends
using piece_lines = std::array<std::vector<glm::dvec3>, 5>;

// a level vector of length 1 along the way in the plan; none for one which leads nowhere there
glm::dvec3 level_way(glm::dvec3 const &Way)
{
	return glm::length(Way) > 1e-9 ? glm::normalize(Way) : glm::dvec3{0.0};
}

// the axis and both edges: a track can pass under a piece without crossing its axis, the axis crossing it on a piece next to it;
// and both ends: a short piece at a skew has a track pass under it from the one end to the other, crossing neither its axis nor its
// edges. The edges and the ends a metre out: the rails of a track lie up to 0.8 m off its axis, which may pass by the corner of a
// piece with a rail under it
piece_lines lines_of_piece(road_axis const &Axis, double const Halfwidth)
{
	int const roadpieces{32};
	double constexpr band{1.0};
	piece_lines lines;
	for (int i = 0; i <= roadpieces; ++i)
	{
		auto const frame{Axis.frame(static_cast<double>(i) / roadpieces)};
		auto const side{level_way({frame.tangent.z, 0.0, -frame.tangent.x})};
		auto const left{side * (Halfwidth + band)};
		lines[0].push_back(frame.position);
		lines[1].push_back(frame.position + left);
		lines[2].push_back(frame.position - left);
		if (i != 0 && i != roadpieces)
			continue;
		auto const tangent{level_way({frame.tangent.x, 0.0, frame.tangent.z})};
		auto const end{frame.position + tangent * (i == 0 ? -band : band)};
		auto &line{lines[i == 0 ? 3 : 4]};
		for (int k = -4; k <= 4; ++k)
			line.push_back(end + left * (k / 4.0));
	}
	return lines;
}

// true if the stretches AB and CD cross in the plan. U, V: receive the part of the way along the one and the other they cross at
bool stretches_cross(std::array<glm::dvec3, 2> const &First, std::array<glm::dvec3, 2> const &Second, double &U, double &V)
{
	auto const &[a, b]{First};
	auto const &[c, d]{Second};
	glm::dvec2 const ab{b.x - a.x, b.z - a.z};
	glm::dvec2 const cd{d.x - c.x, d.z - c.z};
	auto const denominator{ab.x * cd.y - ab.y * cd.x};
	if (std::abs(denominator) < 1e-12)
		return false;
	glm::dvec2 const ac{c.x - a.x, c.z - a.z};
	U = (ac.x * cd.y - ac.y * cd.x) / denominator;
	V = (ac.x * ab.y - ac.y * ab.x) / denominator;
	return U >= 0.0 && U <= 1.0 && V >= 0.0 && V <= 1.0;
}

// the place on a path right beside a point, from a place near it: distances along the path
double beside_point(TSegment const &Path, double const Length, glm::dvec3 const &Point, double const Near)
{
	auto place{Near};
	for (int k = 0; k < 6; ++k)
	{
		glm::dvec3 point;
		glm::dvec3 side;
		Path.plan_frame(place, point, side);
		glm::dvec2 const forward{side.z, -side.x};
		place = std::clamp(place + glm::dot(glm::dvec2{Point.x - point.x, Point.z - point.z}, forward), 0.0, Length);
	}
	return place;
}

// the place where the axis of the road, taken straight past the ends of the piece, crosses the path: where the editor lays the road over
// the track (editor_road::rails_crossing), its plane of the heads there; the place found on an edge or an end of the piece only tells
// the track passes under it. Near: that place
double under_axis(TSegment const &Path, double const Length, std::vector<glm::dvec3> const &Axis, double const Near)
{
	glm::dvec2 const start{Axis.front().x, Axis.front().z};
	glm::dvec2 const end{Axis.back().x, Axis.back().z};
	if (false == (glm::length(end - start) > 1e-6))
		return Near;
	auto const way{glm::normalize(end - start)};
	auto place{Near};
	for (int k = 0; k < 8; ++k)
	{
		glm::dvec3 point;
		glm::dvec3 side;
		Path.plan_frame(place, point, side);
		glm::dvec2 const forward{side.z, -side.x};
		auto const off{way.x * (point.z - start.y) - way.y * (point.x - start.x)};
		auto const turn{way.x * forward.y - way.y * forward.x};
		if (std::abs(turn) < 1e-6)
			return place;
		auto const next{std::clamp(place - off / turn, 0.0, Length)};
		if (std::abs(next - place) < 1e-7)
			return place;
		place = next;
	}
	return place;
}

// a path of a track as it lies at a distance along it
road_crossing::rail_track rail_track_of(TTrack const &Track, int const Path, double const Distance)
{
	auto result{road_crossing::track_at(track_rails::path_segment(Track, Path), Distance)};
	result.name = Track.name();
	result.source = &Track;
	result.gauge = std::abs(Track.fTrackWidth);
	result.head = Track.rail_dimensions().head;
	if (Path < static_cast<int>(Track.m_paths.size()))
		result.radius = std::abs(Track.m_paths[Path].radius);
	result.turnout = (Track.eType == tt_Switch || Track.eType == tt_Cross);
	return result;
}

// the tracks under a road piece, gathered path by path
struct rail_search
{
	piece_lines lines;
	double halfwidth;
	std::vector<std::pair<TTrack const *, double>> taken; // the places the tracks were found at already
	std::vector<road_crossing::rail_track> found;
	std::vector<TTrack const *> sources;

	// a place where a path crosses a line of the piece. Near: about how far along the path it is
	void take(TTrack const &Track, int const Path, glm::dvec3 const &Crossing, double const Near)
	{
		auto const &segment{track_rails::path_segment(Track, Path)};
		auto const length{segment.GetLength()};
		// the place along the path, brought onto the axis of the road
		auto const place{beside_point(segment, length, Crossing, Near)};
		glm::dvec3 point;
		glm::dvec3 side;
		segment.plan_frame(place, point, side);
		// rails passing over or under the road make no level crossing
		if (std::abs(point.y - Crossing.y) > 3.0)
			return;
		if (std::ranges::any_of(taken, [this, &Track, place](auto const &Entry) { return Entry.first == &Track && std::abs(Entry.second - place) < 2.0 * halfwidth + 2.0; }))
			return;
		taken.emplace_back(&Track, place);
		found.push_back(rail_track_of(Track, Path, under_axis(segment, length, lines[0], place)));
		sources.push_back(&Track);
	}
	// a piece of a path against a line of the road piece. Rail: the ends of the piece, Piece: its number, from 1, Length: of the path
	void cross(TTrack const &Track, int const Path, std::array<glm::dvec3, 2> const &Rail, double const Length, int const Piece, std::vector<glm::dvec3> const &Line)
	{
		for (std::size_t i = 0; i + 1 < Line.size(); ++i)
		{
			double along{0.0};
			double railalong{0.0};
			if (false == stretches_cross({Line[i], Line[i + 1]}, Rail, along, railalong))
				continue;
			take(Track, Path, glm::mix(Line[i], Line[i + 1], along), Length * (Piece - 1 + railalong) / railpieces);
		}
	}
	void look(TTrack const &Track, int const Path)
	{
		auto const &segment{track_rails::path_segment(Track, Path)};
		auto const length{segment.GetLength()};
		if (length <= 0.0)
			return;
		std::vector<glm::dvec3> rail;
		glm::dvec3 across;
		for (int j = 0; j <= railpieces; ++j)
		{
			glm::dvec3 point;
			segment.plan_frame(length * j / railpieces, point, across);
			rail.push_back(point);
		}
		for (int j = 1; j <= railpieces; ++j)
			for (auto const &line : lines)
				cross(Track, Path, {rail[j - 1], rail[j]}, length, j, line);
	}

	static constexpr int railpieces{24}; // a path is cut into
};

// the rail tracks a road piece crosses near the height of its axis, each as it lies where it's crossed, and the tracks they were taken
// from (Sources). The tracks are looked for as the frogs look for the tracks around a track (world/RailCrossings.cpp): in the cells of
// the region around the piece, only those whose reach meets the piece's
std::vector<road_crossing::rail_track> rails_under(road_node::state const &Road, double const Halfwidth, std::vector<TTrack const *> &Sources)
{
	if (simulation::Region == nullptr)
		return {};
	road_axis const axis{Road.axis};
	// the region and the tracks tell their places in the world, their paths and the road in the view, where there's one
	auto const centre{world_geometry::world_point(axis.point(0.5))};
	auto const reach{0.5 * axis.length() + Halfwidth + 2.0};
	std::vector<TTrack *> candidates;
	std::vector<scene::basic_section *> sections;
	simulation::Region->sections(centre, static_cast<float>(reach + 50.0), sections);
	for (auto const *section : sections)
		for (auto const &cell : section->m_cells)
			add_rail_paths(cell, centre, reach, candidates);
	if (candidates.empty())
		return {};
	rail_search search{lines_of_piece(axis, Halfwidth), Halfwidth, {}, {}, {}};
	for (auto const *track : candidates)
		for (int path = 0; path < track_rails::path_count(*track); ++path)
			search.look(*track, path);
	Sources.insert(Sources.end(), search.sources.begin(), search.sources.end());
	return std::move(search.found);
}

// proportions of the image specified material is painted with
float texture_ratio(std::string const &Material)
{
	auto const material{GfxRenderer->Fetch_Material(Material)};
	if (material == null_handle)
	{
		return 1.f;
	}
	auto const texture{GfxRenderer->Material(material)->GetTexture(0)};
	if (texture == null_handle)
	{
		return 1.f;
	}
	auto const &image{GfxRenderer->Texture(texture)};
	return image.get_height() > 0 ? static_cast<float>(image.get_width()) / static_cast<float>(image.get_height()) : 1.f;
}

// the words of the scenery for the looks of a road and of a junction, both ways. a word which isn't known reads as none, for a
// median as painted
road_node::marking_colour marking_of(std::string_view const Word)
{
	using enum road_node::marking_colour;
	if (Word == "white")
	{
		return white;
	}
	return Word == "orange" ? orange : none;
}

char const *marking_word(road_node::marking_colour const Colour)
{
	using enum road_node::marking_colour;
	if (Colour == white)
	{
		return "white";
	}
	return Colour == orange ? "orange" : "none";
}

road_node::side_type side_of(std::string_view const Word)
{
	using enum road_node::side_type;
	if (Word == "shoulder")
	{
		return shoulder;
	}
	return Word == "sidewalk" ? sidewalk : none;
}

road_node::median_type median_of(std::string_view const Word)
{
	using enum road_node::median_type;
	if (Word == "gap")
	{
		return gap;
	}
	return Word == "island" ? island : painted;
}

char const *median_word(road_node::median_type const Type)
{
	using enum road_node::median_type;
	if (Type == gap)
	{
		return "gap";
	}
	return Type == island ? "island" : "painted";
}

// permission to change the lane: road_node::change_none, change_toright, change_toleft or change_both
char const *change_word(int const Change)
{
	switch (Change)
	{
	case road_node::change_both:
		return "both";
	case road_node::change_toright:
		return "ab";
	case road_node::change_toleft:
		return "ba";
	default:
		return "none";
	}
}

char const *kerbs_word(bool const Left, bool const Right)
{
	if (Left && Right)
	{
		return "both";
	}
	return Left ? "left" : "right";
}

junction_node::right_of_way right_of_way_of(std::string_view const Word)
{
	using enum junction_node::right_of_way;
	if (Word == "main")
	{
		return priority;
	}
	if (Word == "yield")
	{
		return yield;
	}
	return Word == "stop" ? stop : none;
}

// takes the values into the given limits
void clamp_all(std::array<float, 2> &values, float const least, float const most)
{
	for (auto &value : values)
	{
		value = std::clamp(value, least, most);
	}
}

// a material not given
void none_if_empty(std::string &material)
{
	if (material.empty())
	{
		material = "none";
	}
}

// the numbers of the lanes of each direction the ends of the piece don't have, within what the piece has
void normalize_lane_counts(road_node::state &state)
{
	for (int direction = 0; direction < 2; ++direction)
	{
		auto &count{direction == 0 ? state.forward : state.backward};
		for (auto &end : state.missing)
		{
			end[direction] = std::clamp(end[direction], 0, count);
		}
		// lanes the piece has at neither of its ends aren't there at all
		auto const both{std::min(state.missing[0][direction], state.missing[1][direction])};
		count -= both;
		state.missing[0][direction] -= both;
		state.missing[1][direction] -= both;
	}
}

} // namespace

// brings the content to a usable form: values within their limits, an entry for each lane and for each pair of neighbours
void road_node::state::normalize()
{
	forward = std::clamp(forward, 0, 8);
	backward = std::clamp(backward, 0, 8);
	normalize_lane_counts(*this);
	if (forward + backward == 0)
	{
		forward = 1;
	}
	for (auto &end : missing)
	{
		// there has to be a lane at each end
		if (forward - end[0] + backward - end[1] < 1)
		{
			(forward > 0 ? end[0] : end[1]) = (forward > 0 ? forward : backward) - 1;
		}
	}
	lanewidth = std::max(1.f, lanewidth);
	weight = std::clamp(weight, 0.f, 10000.f);
	clamp_all(median.width, 0.f, 100.f);
	none_if_empty(median.material);
	clamp_all(median.round, 0.f, 100.f);
	kerbwidth = std::clamp(kerbwidth, 0.05f, 2.f);
	none_if_empty(kerbmaterial);
	none_if_empty(bankmaterial);
	for (auto &bank : banks)
	{
		clamp_all(bank.width, 0.f, 100.f);
		clamp_all(bank.drop, -100.f, 100.f);
	}
	clamp_all(taper, 0.25f, 4.f);
	if (texturelength < 0.01f)
	{
		texturelength = 4.f;
	}
	none_if_empty(surface);
	// the paths of the lanes are loaded from text, so what goes into it has to be something they understand
	if (static std::array<std::string, 7> const environments{"flat", "mountains", "mountain", "canyon", "tunnel", "bridge", "bank"}; std::ranges::find(environments, environment) == environments.end())
	{
		environment = "flat";
	}
	auto const count{static_cast<std::size_t>(forward + backward)};
	if (lanes.size() != count)
	{
		lane_data fresh;
		fresh.width = lanewidth;
		fresh.velocity = velocity;
		lanes.assign(count, fresh);
	}
	for (auto &lane : lanes)
	{
		lane.width = std::max(1.f, lane.width);
	}
	if (changes.size() != count - 1)
	{
		changes.resize(count - 1);
		for (std::size_t boundary = 0; boundary < changes.size(); ++boundary)
		{
			changes[boundary] = default_change(boundary);
		}
	}
	for (auto &change : changes)
	{
		change = std::clamp(change, change_none, change_both);
	}
	if (false == barriers.empty())
	{
		road_barrier::normalize(barriers, length());
	}
	if (false == busbays.empty())
	{
		road_busbay::normalize(busbays, length());
	}
	if (false == bridges.empty())
	{
		road_bridge::normalize(bridges, length());
	}
}

// identifier of a lane: f1..fn go along the axis and b1..bn against it, both counted outwards from where the directions meet
std::string road_node::state::lane_id(std::size_t const Lane) const
{
	auto const against{static_cast<std::size_t>(backward)};
	return Lane < against ? std::format("b{}", against - Lane) : std::format("f{}", Lane - against + 1);
}

// number of a lane in the left to right order, -1 if there's no lane with such identifier
int road_node::state::lane_index(std::string const &Id) const
{
	if (Id.size() < 2 || Id.size() > 3 || (Id[0] != 'f' && Id[0] != 'b'))
	{
		return -1;
	}
	int number{0};
	for (std::size_t idx = 1; idx < Id.size(); ++idx)
	{
		if (Id[idx] < '0' || Id[idx] > '9')
		{
			return -1;
		}
		number = number * 10 + (Id[idx] - '0');
	}
	if (number < 1 || number > (Id[0] == 'f' ? forward : backward))
	{
		return -1;
	}
	return Id[0] == 'f' ? backward + number - 1 : backward - number;
}

// true if the piece has other lanes at its end than at its start
bool road_node::state::changing() const
{
	return missing[0][0] != 0 || missing[0][1] != 0 || missing[1][0] != 0 || missing[1][1] != 0;
}

// sets the lanes the piece has at the start and at the end of its axis
void road_node::state::lanes_between(int const Startforward, int const Startbackward, int const Endforward, int const Endbackward)
{
	auto const along{std::clamp(std::max(Startforward, Endforward), 0, 8)};
	if (auto const against{std::clamp(std::max(Startbackward, Endbackward), 0, 8)}; along != forward || against != backward)
	{
		// a different set of lanes starts with the common width and speed limit, and the default rules for changing lanes
		forward = along;
		backward = against;
		lanes.clear();
		changes.clear();
	}
	missing[0] = {forward - std::max(0, Startforward), backward - std::max(0, Startbackward)};
	missing[1] = {forward - std::max(0, Endforward), backward - std::max(0, Endbackward)};
	normalize();
}

// number of lanes at an end of the axis: of the ones going along it, or of the ones going against it
int road_node::state::lanes_at(int const End, bool const Along) const
{
	return Along ? forward - missing[End][0] : backward - missing[End][1];
}

// true if the piece has the lane at specified end of the axis
bool road_node::state::lane_at(std::size_t const Lane, int const End) const
{
	// the lanes of each direction are counted outwards from where the directions meet, and it's the outermost ones a piece is short of
	auto const against{static_cast<std::size_t>(backward)};
	return Lane < against ? Lane >= static_cast<std::size_t>(missing[End][1]) : Lane - against < static_cast<std::size_t>(forward - missing[End][0]);
}

// the same road with the lanes it has at specified end of the axis all the way
road_node::state road_node::state::section(int const End) const
{
	auto result{*this};
	result.lanes.clear();
	result.changes.clear();
	for (std::size_t lane = 0; lane < lanes.size(); ++lane)
	{
		if (false == lane_at(lane, End))
		{
			continue;
		}
		// the lanes a piece has at an end lie side by side, so the one before this one is its neighbour there as well
		if (false == result.lanes.empty() && lane - 1 < changes.size())
		{
			result.changes.emplace_back(changes[lane - 1]);
		}
		result.lanes.emplace_back(lanes[lane]);
	}
	result.forward = lanes_at(End, true);
	result.backward = lanes_at(End, false);
	result.missing = {};
	return result;
}

// permission to change the lane a pair of neighbouring lanes gets if the scenery doesn't say otherwise
int road_node::state::default_change(std::size_t const Boundary) const
{
	if (auto const opposite{backward > 0 && forward > 0 && Boundary + 1 == static_cast<std::size_t>(backward)}; false == opposite)
	{
		return change_both;
	}
	// overtaking across the oncoming lane is left for the simple two lane roads
	return (forward == 1 && backward == 1) ? change_both : change_none;
}

// distance of the middle of a lane from the axis, positive to the left when facing along the axis
double road_node::state::lane_offset(std::size_t const Lane) const
{
	auto offset{0.5 * width()};
	for (std::size_t idx = 0; idx < Lane && idx < lanes.size(); ++idx)
	{
		offset -= lanes[idx].width;
	}
	return Lane < lanes.size() ? offset - 0.5 * lanes[Lane].width : offset;
}

// the same at an end of the axis, where the road is centred on the axis with the lanes it has there
double road_node::state::lane_offset(std::size_t const Lane, int const End) const
{
	auto const against{static_cast<std::size_t>(backward)};
	auto lane{Lane};
	if (Lane < lanes.size() && false == lane_at(Lane, End))
	{
		// a lane the road is short of there comes out of the outermost lane its direction has at that end, or goes into it.
		// with no such lane it starts, or ends, at the line the directions meet at
		if (lanes_at(End, Lane >= against) < 1)
		{
			return divide(End);
		}
		lane = (Lane < against ? static_cast<std::size_t>(missing[End][1]) : against + static_cast<std::size_t>(lanes_at(End, true) - 1));
	}
	auto offset{0.5 * width(End)};
	for (std::size_t idx = 0; idx < lane && idx < lanes.size(); ++idx)
	{
		if (lane_at(idx, End))
		{
			offset -= lanes[idx].width;
		}
	}
	return lane < lanes.size() ? offset - 0.5 * lanes[lane].width : offset;
}

// distance of the middle of a lane from the axis at specified part of the length of the axis, with the taper and what's between the directions counted in
double road_node::state::lane_position(std::size_t const Lane, double const Fraction) const
{
	auto const side{Lane < static_cast<std::size_t>(backward) ? 0.5 : -0.5};
	auto const beginoffset{lane_offset(Lane, 0) * taper[0] + side * median_width(0.0)};
	auto const endoffset{lane_offset(Lane, 1) * taper[1] + side * median_width(1.0)};
	return glm::mix(beginoffset, endoffset, taper_progress(Fraction));
}

// combined width of the lanes, before the taper
double road_node::state::width() const
{
	double total{0.0};
	for (auto const &lane : lanes)
	{
		total += lane.width;
	}
	return total;
}

// the same for the lanes the piece has at an end of the axis
double road_node::state::width(int const End) const
{
	double total{0.0};
	for (std::size_t lane = 0; lane < lanes.size(); ++lane)
	{
		if (lane_at(lane, End))
		{
			total += lanes[lane].width;
		}
	}
	return total;
}

// combined width of the lanes at specified part of the length of the axis, with the taper counted in
double road_node::state::breadth(double const Fraction) const
{
	return glm::mix(width(0) * taper[0], width(1) * taper[1], taper_progress(Fraction));
}

// what the widths of the lanes are multiplied by at specified value of the curve parameter
double road_node::state::scale(double const T) const
{
	return glm::mix(static_cast<double>(taper[0]), static_cast<double>(taper[1]), taper_progress(T));
}

// true if the two directions of the road are kept apart anywhere along it
bool road_node::state::divided() const
{
	return forward > 0 && backward > 0 && (median.width[0] > 0.f || median.width[1] > 0.f);
}

// how far apart the two directions are at specified value of the curve parameter
double road_node::state::median_width(double const T) const
{
	return divided() ? glm::mix(static_cast<double>(median.width[0]), static_cast<double>(median.width[1]), taper_progress(T)) : 0.0;
}

// distance from the axis of the line the two directions meet at, on a road which doesn't keep them apart
double road_node::state::divide() const
{
	auto offset{0.5 * width()};
	for (std::size_t idx = 0; idx < static_cast<std::size_t>(backward) && idx < lanes.size(); ++idx)
	{
		offset -= lanes[idx].width;
	}
	return offset;
}

// the same for the lanes the piece has at an end of the axis
double road_node::state::divide(int const End) const
{
	auto offset{0.5 * width(End)};
	for (std::size_t idx = 0; idx < static_cast<std::size_t>(backward) && idx < lanes.size(); ++idx)
	{
		if (lane_at(idx, End))
		{
			offset -= lanes[idx].width;
		}
	}
	return offset;
}

// the same at specified part of the length of the axis, with the taper counted in
double road_node::state::middle(double const Fraction) const
{
	return glm::mix(divide(0) * taper[0], divide(1) * taper[1], taper_progress(Fraction));
}

// width of the whole roadway at specified value of the curve parameter
double road_node::state::span(double const T) const
{
	return (changing() ? breadth(T) : width() * scale(T)) + median_width(T);
}

// shape of the middle of a lane, laid out in the direction of travel
segment_data road_node::state::lane_path(std::size_t const Lane, road_crossing::crossing_surface const *Crossing) const
{
	road_axis const centre{axis};
	// on a road which gets wider or narrower the lane moves away from the axis or towards it along the way,
	// and so it does where the two directions are led apart, or where the road gains or loses lanes
	auto const side{Lane < static_cast<std::size_t>(backward) ? 0.5 : -0.5};
	auto const beginoffset{lane_offset(Lane, 0) * taper[0] + side * median_width(0.0)};
	auto const endoffset{lane_offset(Lane, 1) * taper[1] + side * median_width(1.0)};
	auto path{offset_path(axis, centre, 0.0, 1.0, beginoffset, endoffset)};
	if (Crossing != nullptr)
		road_crossing::fit(path, *Crossing);
	return lane_shape(path, Lane < static_cast<std::size_t>(backward));
}

// shape of the way from the middle of a lane to the middle of another over a part of the axis, laid out in the direction of travel
segment_data road_node::state::lane_path(std::size_t const Lane, std::size_t const Tolane, double const From, double const To) const
{
	road_axis const centre{axis};
	auto const against{Lane < static_cast<std::size_t>(backward)};
	// the traffic going against the axis gets to the part by its far end
	auto const fromoffset{lane_position(against ? Tolane : Lane, centre.fraction(From))};
	auto const tooffset{lane_position(against ? Lane : Tolane, centre.fraction(To))};
	return lane_shape(offset_path(axis, centre, From, To, fromoffset, tooffset), against);
}

std::vector<road_busbay::way> road_node::state::bay_ways() const
{
	return changing() || busbays.empty() ? std::vector<road_busbay::way>{} : road_busbay::ways(busbays, lanes.size(), backward, length());
}

segment_data road_node::state::bay_path(road_busbay::way const &Way, std::size_t const Leg) const
{
	road_axis const centre{axis};
	auto const from{centre.parameter(std::min(Way.stations[Leg], Way.stations[Leg + 1]))};
	auto const to{centre.parameter(std::max(Way.stations[Leg], Way.stations[Leg + 1]))};
	// the buses stand along the edge of the bay, with room for half of one and a bit
	constexpr double edge_room{1.5};
	auto const beside = [this, &Way](double const T) { return (Way.onleft ? 1.0 : -1.0) * (0.5 * span(T) + Way.depth - edge_room); };
	auto const lane = [this, &Way, &centre](double const T) { return lane_position(Way.lane, centre.fraction(T)); };
	// the lane is at one end of the way in and of the way out: the one the traffic starts from, or the one it gets to
	auto const lanefirst{Leg != 1 && (Leg == 0) == Way.along};
	auto const lanelast{Leg != 1 && (Leg == 0) != Way.along};
	return lane_shape(offset_path(axis, centre, from, to, lanefirst ? lane(from) : beside(from), lanelast ? lane(to) : beside(to)), false == Way.along);
}

// part of the axis over which a piece which gains or loses lanes leads the lanes it has at one end to the lanes it has at the other
std::array<double, 2> road_node::state::change_range() const
{
	road_axis const centre{axis};
	auto const lead{std::min(lane_lead, 0.2 * centre.length())};
	return {centre.parameter(lead), centre.parameter(centre.length() - lead)};
}

// length of the axis
double road_node::state::length() const
{
	return road_axis{axis}.length();
}

// position on the axis and direction of the axis, for specified value of the curve parameter
glm::dvec3 road_node::state::point(double const T) const
{
	return road_axis{axis}.point(T);
}

glm::dvec3 road_node::state::tangent(double const T) const
{
	return road_axis{axis}.frame(T).tangent;
}

glm::dvec3 road_node::state::beside(double const Station, double const Offset, glm::dvec3 &Outwards) const
{
	auto const frame{road_axis{axis}.at(Station)};
	Outwards = world_geometry::level_vector(frame.position, frame.left);
	return frame.position + frame.left * Offset;
}

road_node::road_node(scene::node_data const &Nodedata) : basic_node(Nodedata) {}

namespace
{

// property of a lane of a road, kept until the number of the lanes is known
struct LaneProperty
{
	std::string lane;
	std::string property;
	float value;
};

// permission to change between two lanes, kept the same way
struct ChangeProperty
{
	std::string first;
	std::string second;
	std::string mode;
};

// gives the road the lanes it has at the end of its axis, if these are other than the ones at its start
void applyRoadEndLanes(road_node::state &state, std::array<int, 2> const &endlanes, std::string const &label)
{
	if (endlanes[0] < 0 && endlanes[1] < 0)
	{
		return;
	}
	if (std::max(0, endlanes[0]) + std::max(0, endlanes[1]) <= 0)
	{
		ErrorLog("Bad road: " + label + " has no lanes at its end, a single one is used instead");
	}
	state.lanes_between(state.forward, state.backward, endlanes[0], endlanes[1]);
	// the traffic going along the axis gets on the piece at its start, the one going against it at its end
	std::array<int, 2> const gains {state.lanes_at(1, true) - state.lanes_at(0, true), state.lanes_at(0, false) - state.lanes_at(1, false)};
	std::array<int, 2> const leaving {state.lanes_at(1, true), state.lanes_at(0, false)};
	std::array<int, 2> const arriving {state.lanes_at(0, true), state.lanes_at(1, false)};
	for (int direction = 0; direction < 2; ++direction)
	{
		if (arriving[direction] > 0 && gains[direction] > 2)
		{
			ErrorLog("Bad road: " + label + " gains more than two lanes at once, the ones past the second can't be got on");
		}
		if (arriving[direction] > 0 && leaving[direction] == 0)
		{
			ErrorLog("Bad road: " + label + " has lanes which lead nowhere, as their direction ends within it");
		}
	}
}

void applyLaneProperties(road_node::state &state, std::vector<LaneProperty> const &laneproperties, std::string const &label)
{
	for (auto const &property : laneproperties)
	{
		auto const lane{state.lane_index(property.lane)};
		if (lane < 0)
		{
			ErrorLog("Bad road: " + label + " has no lane \"" + property.lane + "\"");
			continue;
		}
		if (property.property == "width")
		{
			state.lanes[lane].width = std::max(1.f, property.value);
		}
		else if (property.property == "velocity")
		{
			state.lanes[lane].velocity = property.value;
		}
		else
		{
			ErrorLog("Bad road: unknown lane property: \"" + property.property + "\" defined for " + label);
		}
	}
}

void applyLaneChanges(road_node::state &state, std::vector<ChangeProperty> const &changeproperties, std::string const &label)
{
	for (auto const &property : changeproperties)
	{
		auto const first{state.lane_index(property.first)};
		auto const second{state.lane_index(property.second)};
		if (first < 0 || second < 0 || std::abs(first - second) != 1)
		{
			ErrorLog("Bad road: lanes \"" + property.first + "\" and \"" + property.second + "\" aren't neighbours on " + label);
			continue;
		}
		// the permissions are stored for the pair taken left to right
		auto const firstonleft{first < second};
		auto &change{state.changes[std::min(first, second)]};
		if (property.mode == "both")
		{
			change = road_node::change_both;
		}
		else if (property.mode == "none")
		{
			change = road_node::change_none;
		}
		else if (property.mode == "ab")
		{
			change = (firstonleft ? road_node::change_toright : road_node::change_toleft);
		}
		else if (property.mode == "ba")
		{
			change = (firstonleft ? road_node::change_toleft : road_node::change_toright);
		}
		else
		{
			ErrorLog("Bad road: unknown lane change mode: \"" + property.mode + "\" defined for " + label);
		}
	}
}

} // namespace

// restores content of the node from provided input stream; reads up to and including the closing 'endroad'
namespace
{

// the values of an entry of a node by their places, of the kinds its property takes (node_entries::Property)
float singleAt(node_entries::Entry const &Entry, std::size_t const Place)
{
	return std::get<float>(Entry.values[Place]);
}
int wholeAt(node_entries::Entry const &Entry, std::size_t const Place)
{
	return std::get<int>(Entry.values[Place]);
}
std::string const &wordAt(node_entries::Entry const &Entry, std::size_t const Place)
{
	return std::get<std::string>(Entry.values[Place]);
}
// a word of a file, its slashes as the game has them
std::string fileAt(node_entries::Entry const &Entry, std::size_t const Place)
{
	auto file{wordAt(Entry, Place)};
	replace_slashes(file);
	return file;
}

// what the words of the properties of roads and junctions stand for; a word which is none of these is told of by the caller
road_node::side_type sideTypeOf(std::string_view const Word)
{
	using enum road_node::side_type;
	if (Word == "shoulder")
		return shoulder;
	return Word == "sidewalk" ? sidewalk : none;
}
road_node::marking_colour markingColourOf(std::string_view const Word)
{
	using enum road_node::marking_colour;
	if (Word == "white")
		return white;
	return Word == "orange" ? orange : none;
}
road_node::median_type medianTypeOf(std::string_view const Word)
{
	using enum road_node::median_type;
	if (Word == "gap")
		return gap;
	return Word == "island" ? island : painted;
}
junction_node::right_of_way rightOfWayOf(std::string_view const Word)
{
	using enum junction_node::right_of_way;
	if (Word == "main")
		return priority;
	if (Word == "yield")
		return yield;
	return Word == "stop" ? stop : none;
}

} // namespace

// properties of the lanes can precede the statement which sets how many of them there are, so they wait until everything is read
struct road_node::pending_data
{
	std::vector<LaneProperty> laneproperties;
	std::vector<ChangeProperty> changeproperties;
	// lanes at the end of the axis, if these are other than the ones at its start
	std::array<int, 2> endlanes{-1, -1};
};

bool road_node::import_lane_property(node_entries::Entry const &Entry, pending_data &Pending)
{
	if (auto const &token{Entry.property}; token == "lanes")
	{
		// lanes <along the axis> <against the axis>
		m_state.forward = wholeAt(Entry, 0);
		m_state.backward = wholeAt(Entry, 1);
	}
	else if (token == "lanesto")
	{
		// lanesto <along the axis> <against the axis>
		Pending.endlanes = {wholeAt(Entry, 0), wholeAt(Entry, 1)};
	}
	else if (token == "width")
	{
		m_state.lanewidth = singleAt(Entry, 0);
	}
	else if (token == "velocity")
	{
		m_state.velocity = singleAt(Entry, 0);
	}
	else if (token == "taper")
	{
		// taper <at the start> <at the end>
		m_state.taper = {singleAt(Entry, 0), singleAt(Entry, 1)};
	}
	else if (token == "lane")
	{
		// lane <lane> <width|velocity> <value>
		Pending.laneproperties.emplace_back(wordAt(Entry, 0), wordAt(Entry, 1), singleAt(Entry, 2));
	}
	else if (token == "change")
	{
		// change <lane> <neighbouring lane> <both|none|ab|ba>
		Pending.changeproperties.emplace_back(wordAt(Entry, 0), wordAt(Entry, 1), wordAt(Entry, 2));
	}
	else if (token == "weight")
	{
		m_state.weight = singleAt(Entry, 0);
	}
	else if (token == "roundabout")
	{
		m_state.roundabout = true;
	}
	else if (token == "crossing")
	{
		m_state.crossing = true;
	}
	else
	{
		return false;
	}
	return true;
}

namespace
{

// the sides of the road a word names: left, right, both; none for any other
std::array<bool, 2> sidesOf(std::string_view const Where)
{
	return {Where == "left" || Where == "both", Where == "right" || Where == "both"};
}

// a side of the road: side <left|right|both> <none|shoulder|sidewalk> <width> <material>
void read_side(road_node::state &State, node_entries::Entry const &Entry, std::string const &Label)
{
	auto const &where{wordAt(Entry, 0)};
	auto const &type{wordAt(Entry, 1)};
	road_node::side_data side;
	side.width = singleAt(Entry, 2);
	side.material = fileAt(Entry, 3);
	side.type = sideTypeOf(type);
	if (type != "shoulder" && type != "sidewalk" && type != "none")
	{
		ErrorLog("Bad road: unknown kind of side \"" + type + "\" defined for " + Label);
	}
	auto const sides{sidesOf(where)};
	for (std::size_t at = 0; at < sides.size(); ++at)
	{
		if (sides[at])
			State.sides[at] = side;
	}
	if (where != "left" && where != "right" && where != "both")
	{
		ErrorLog("Bad road: unknown side \"" + where + "\" defined for " + Label);
	}
}

// what keeps the directions of the road apart: median <gap|painted|island> <width at the start> <width at the end> <material>
void read_median(road_node::state &State, node_entries::Entry const &Entry, std::string const &Label)
{
	auto const &type{wordAt(Entry, 0)};
	State.median.type = medianTypeOf(type);
	if (type != "gap" && type != "island" && type != "painted")
	{
		ErrorLog("Bad road: unknown kind of median \"" + type + "\" defined for " + Label);
	}
	State.median.width = {singleAt(Entry, 1), singleAt(Entry, 2)};
	State.median.material = fileAt(Entry, 3);
}

// the kerbs of the road: kerbs <left|right|both> <width> <material>
void read_kerbs(road_node::state &State, node_entries::Entry const &Entry, std::string const &Label)
{
	auto const &where{wordAt(Entry, 0)};
	State.kerbs = sidesOf(where);
	if (where != "left" && where != "right" && where != "both")
	{
		ErrorLog("Bad road: unknown side \"" + where + "\" defined for the kerbs of " + Label);
	}
	State.kerbwidth = singleAt(Entry, 1);
	State.kerbmaterial = fileAt(Entry, 2);
}

// a bank of the road: bank <left|right|both> <width at the start> <drop at the start> <width at the end> <drop at the end>
void read_bank(road_node::state &State, node_entries::Entry const &Entry, std::string const &Label)
{
	auto const &where{wordAt(Entry, 0)};
	road_node::bank_data bank;
	bank.set = true;
	bank.width = {singleAt(Entry, 1), singleAt(Entry, 3)};
	bank.drop = {singleAt(Entry, 2), singleAt(Entry, 4)};
	auto const sides{sidesOf(where)};
	for (std::size_t at = 0; at < sides.size(); ++at)
	{
		if (sides[at])
			State.banks[at] = bank;
	}
	if (where != "left" && where != "right" && where != "both")
	{
		ErrorLog("Bad road: unknown side \"" + where + "\" defined for a bank of " + Label);
	}
}

// how uneven the road is: rough <metres up and down> <metres a wave>
void read_rough(road_node::state &State, node_entries::Entry const &Entry)
{
	State.rough = singleAt(Entry, 0);
	State.roughscale = singleAt(Entry, 1);
	// no more than the panel offers: the vehicles go by the axis, not by the waves
	State.rough = std::isfinite(State.rough) ? std::clamp(State.rough, 0.f, 0.25f) : 0.f;
	State.roughscale = std::isfinite(State.roughscale) ? State.roughscale : 0.5f;
	State.roughscale = std::max(0.5f, State.roughscale);
}

// barrier <side>:<kind>:<offset>:<from>:<to>:<start>:<length>:<end>:<length>:<material>
void read_barrier(road_node::state &State, std::string const &Text, std::string const &Label)
{
	if (road_barrier::entry barrier; road_barrier::parse(Text, barrier))
	{
		replace_slashes(barrier.material);
		State.barriers.emplace_back(barrier);
	}
	else
	{
		ErrorLog("Bad road: barrier \"" + Text + "\" defined for " + Label + " isn't one, it's left out");
	}
}

// busbay <side>:<at>:<start>:<length>:<end>:<depth>:<gap>:<shelter>[:nostop]
void read_busbay(road_node::state &State, std::string const &Text, std::string const &Label)
{
	if (road_busbay::entry bay; road_busbay::parse(Text, bay))
	{
		State.busbays.emplace_back(bay);
	}
	else
	{
		ErrorLog("Bad road: bus bay \"" + Text + "\" defined for " + Label + " isn't one, it's left out");
	}
}

// bridge <from>:<to>:<kind>:<spans>:<depth>:<start>:<middle>:<end>:<railing>:<material>
void read_bridge(road_node::state &State, std::string const &Text, std::string const &Label)
{
	if (road_bridge::entry bridge; road_bridge::parse(Text, bridge))
	{
		replace_slashes(bridge.material);
		State.bridges.emplace_back(bridge);
	}
	else
	{
		ErrorLog("Bad road: bridge \"" + Text + "\" defined for " + Label + " isn't one, it's left out");
	}
}

} // namespace

bool road_node::import_side_property(node_entries::Entry const &Entry, std::string const &Label)
{
	if (auto const &token{Entry.property}; token == "side")
	{
		read_side(m_state, Entry, Label);
	}
	else if (token == "kerb")
	{
		m_state.kerbheight = singleAt(Entry, 0);
	}
	else if (token == "slope")
	{
		// slope <width> <drop>
		m_state.slope = glm::vec2{singleAt(Entry, 0), singleAt(Entry, 1)};
	}
	else if (token == "markings")
	{
		auto const &colour{wordAt(Entry, 0)};
		m_state.markings = markingColourOf(colour);
		if (colour != "white" && colour != "orange" && colour != "none")
		{
			ErrorLog("Bad road: unknown colour of markings \"" + colour + "\" defined for " + Label);
		}
	}
	else if (token == "median")
	{
		read_median(m_state, Entry, Label);
	}
	else if (token == "medianround")
	{
		// medianround <at the start> <at the end>
		m_state.median.round = {singleAt(Entry, 0), singleAt(Entry, 1)};
	}
	else if (token == "kerbs")
	{
		read_kerbs(m_state, Entry, Label);
	}
	else if (token == "bank")
	{
		read_bank(m_state, Entry, Label);
	}
	else if (token == "bankmaterial")
	{
		m_state.bankmaterial = fileAt(Entry, 0);
	}
	else
	{
		return false;
	}
	return true;
}

bool road_node::import_surface_property(node_entries::Entry const &Entry, std::string const &Label)
{
	if (auto const &token{Entry.property}; token == "surface")
	{
		m_state.surface = fileAt(Entry, 0);
	}
	else if (token == "surfacetype")
	{
		if (auto const &type{wordAt(Entry, 0)}; false == road_surface::from_name(type, m_state.surfacetype))
		{
			ErrorLog("Bad road: unknown surface type \"" + type + "\" defined for " + Label + ", paved is used instead");
		}
	}
	else if (token == "texlength")
	{
		m_state.texturelength = singleAt(Entry, 0);
	}
	else if (token == "texangle")
	{
		// texangle <degrees>: the image of the surface laid flat over the world, turned by that much
		// an angle which isn't a number would make every coordinate of the image one: the image as before
		if (auto const angle{singleAt(Entry, 0)}; std::isfinite(angle))
			m_state.textureangle = angle;
	}
	else if (token == "friction")
	{
		m_state.friction = singleAt(Entry, 0);
	}
	else if (token == "environment")
	{
		m_state.environment = wordAt(Entry, 0);
	}
	else if (token == "rough")
	{
		read_rough(m_state, Entry);
	}
	else if (token == "barrier")
	{
		read_barrier(m_state, wordAt(Entry, 0), Label);
	}
	else if (token == "busbay")
	{
		read_busbay(m_state, wordAt(Entry, 0), Label);
	}
	else if (token == "bridge")
	{
		read_bridge(m_state, wordAt(Entry, 0), Label);
	}
	else
	{
		return false;
	}
	return true;
}

void road_node::import_from(track_reading::Path const &Axis, std::vector<node_entries::Entry> const &Entries, glm::dvec3 const &Offset)
{
	auto const label{m_name.empty() ? std::string{"unnamed road"} : "road \"" + m_name + "\""};

	m_state = state{};
	m_state.axis.place(Axis, Offset);

	pending_data pending;
	for (auto const &entry : Entries)
	{
		if (false == import_lane_property(entry, pending) && false == import_side_property(entry, label) && false == import_surface_property(entry, label))
		{
			ErrorLog("Bad road: unknown property: \"" + entry.property + "\" defined for " + label);
		}
	}
	auto const &[laneproperties, changeproperties, endlanes]{pending};

	if (m_state.forward + m_state.backward <= 0)
	{
		ErrorLog("Bad road: " + label + " has no lanes, a single one is used instead");
	}
	auto const environment{m_state.environment};
	applyRoadEndLanes(m_state, endlanes, label);
	m_state.normalize();
	note_busbays();
	if (environment != m_state.environment)
	{
		ErrorLog("Bad road: unknown environment \"" + environment + "\" defined for " + label);
	}
	applyLaneProperties(m_state, laneproperties, label);
	applyLaneChanges(m_state, changeproperties, label);

	location(m_state.point(0.5));
}

// replaces what the node knows about the road
void road_node::define(state const &State)
{
	m_state = State;
	m_state.normalize();
	note_busbays();
	location(m_state.point(0.5));
	m_area.radius = -1.f;
}

namespace
{

// the roads which have, or have had, a bay for the buses
std::vector<road_node *> &busbay_roads()
{
	// never destroyed: the roads of the scenery are deleted at the very end, and each of them takes itself off the list
	static auto *const roads{new std::vector<road_node *>};
	return *roads;
}

} // namespace

road_node::~road_node()
{
	std::erase(busbay_roads(), this);
}

void road_node::note_busbays()
{
	if (auto &roads{busbay_roads()}; false == m_state.busbays.empty() && std::ranges::find(roads, this) == roads.end())
	{
		roads.emplace_back(this);
	}
}

void road_node::rename_shelter(std::string_view const From, std::string_view const To)
{
	// a name which can't be a field of the entry can't be kept. the bay stays with the one it has then, so it gets its shelter
	// back once the change of the name is taken back
	if (To.empty() || To.find(':') != std::string_view::npos)
	{
		return;
	}
	for (auto &bay : m_state.busbays)
	{
		if (bay.shelter == From)
		{
			bay.shelter = To;
			mark_dirty();
		}
	}
}

namespace
{

// the short path of a lane at one end of a piece which gains or loses lanes; range: the part of the axis the lanes change over
segment_data lane_end_path(road_node::state const &state, std::size_t const lane, int const end, std::array<double, 2> const &range)
{
	return state.lane_path(lane, lane, end == 0 ? 0.0 : range[1], end == 0 ? range[0] : 1.0);
}

} // namespace

// creates paths of the lanes and hands them over to the simulation
void road_node::create_lanes()
{
	auto const count{m_state.lanes.size()};
	m_tracks.clear();
	m_baylanes.clear();
	auto const bayways{m_state.bay_ways()};
	for (auto &tracks : m_lanetracks)
	{
		tracks.assign(count, nullptr);
	}
	auto const range{m_state.change_range()};
	for (std::size_t lane = 0; lane < count; ++lane)
	{
		auto const along{lane >= static_cast<std::size_t>(m_state.backward)};
		auto const name{m_name.empty() ? std::string{} : m_name + ":" + m_state.lane_id(lane)};
		auto const &data{m_state.lanes[lane]};
		if (std::ranges::find(bayways, lane, &road_busbay::way::lane) != bayways.end())
		{
			create_bay_lane(lane, name);
			continue;
		}
		if (auto const direction{along ? 0 : 1}; m_state.missing[0][direction] == 0 && m_state.missing[1][direction] == 0)
		{
			// the direction keeps its lanes all the way, and so each of them is a single path
			auto *track{create_track(name, m_state.lane_path(lane), data.width, data.velocity)};
			m_lanetracks[0][lane] = track;
			m_lanetracks[1][lane] = track;
			m_tracks.emplace_back(track);
			continue;
		}
		// the direction gains or loses lanes along the way. a lane gets a short path at each end the piece has it at, which is what
		// the neighbours and the junctions join; what leads from the ones at one end to the ones at the other is made by create_links()
		for (int end = 0; end < 2; ++end)
		{
			if (false == m_state.lane_at(lane, end))
			{
				continue;
			}
			// the traffic going along the axis gets on the piece at its start
			auto const entry{(end == 0) == along};
			auto *track{create_track(name.empty() || entry ? name : name + ":out", lane_end_path(m_state, lane, end, range), data.width, data.velocity)};
			m_lanetracks[end][lane] = track;
			m_tracks.emplace_back(track);
		}
	}
}

// a lane the buses leave for the bays: a path up to each bay, one beside it and one on from it. the ways into the bays and past them
// are made by create_links()
void road_node::create_bay_lane(std::size_t const Lane, std::string const &Name)
{
	road_axis const centre{m_state.axis};
	auto const &data{m_state.lanes[Lane]};
	auto const length{centre.length()};
	auto const part = [this, Lane, &centre, &data](std::string const &Partname, double const From, double const To) {
		auto const path{m_state.lane_path(Lane, Lane, centre.parameter(std::min(From, To)), centre.parameter(std::max(From, To)))};
		return m_tracks.emplace_back(create_track(Partname, path, data.width, data.velocity));
	};
	auto const along{Lane >= static_cast<std::size_t>(m_state.backward)};
	auto at{along ? 0.0 : length};
	auto partname{Name};
	bay_lane *before{nullptr};
	auto ways{m_state.bay_ways()};
	std::erase_if(ways, [Lane](road_busbay::way const &Way) { return Way.lane != Lane; });
	auto const first{m_baylanes.size()};
	m_baylanes.reserve(first + ways.size());
	for (auto const &way : ways)
	{
		auto *track{part(partname, at, way.stations[0])};
		if (before == nullptr)
			m_lanetracks[along ? 0 : 1][Lane] = track;
		else
			before->tracks[2] = track;
		auto const name{Name.empty() ? std::string{} : std::format("{}:bay{}", Name, m_baylanes.size() - first + 1)};
		auto &lane{m_baylanes.emplace_back()};
		lane.way = way;
		lane.name = name;
		lane.tracks[0] = track;
		lane.tracks[1] = part(name.empty() ? name : name + ":beside", way.stations[1], way.stations[3]);
		partname = (name.empty() ? name : name + ":past");
		at = way.stations[3];
		before = &lane;
	}
	auto *last{part(partname, at, along ? length : 0.0)};
	before->tracks[2] = last;
	m_lanetracks[along ? 1 : 0][Lane] = last;
}

// the lane gets to know the path leading to its start, unless it has one there
static void lead_to(TTrack &Lane, TTrack *Path, int const Direction)
{
	if (Lane.trPrev == nullptr)
	{
		Lane.trPrev = Path;
		Lane.iPrevDirection = Direction;
	}
}

// the lanes a fork leads to get to know it, two or three of them
static void lead_to_fork(std::vector<TTrack *> const &Lanes, TTrack *Fork)
{
	std::array<int, 2> const ends2 {1, 2};
	std::array<int, 3> const ends3 {1, 3, 2};
	for (std::size_t idx = 0; idx < Lanes.size(); ++idx)
	{
		lead_to(*Lanes[idx], Fork, Lanes.size() == 3 ? ends3[idx] : ends2[idx]);
	}
}

// the lanes a lane of a direction leads to on the other end of a piece which gains or loses lanes, by their numbers from where the
// directions meet: Arriving and Leaving of them at the ends
static std::vector<int> lane_targets(int const Number, int const Arriving, int const Leaving)
{
	// a lane leads to itself; one the road loses leads to the outermost lane left, and the outermost lane of a road
	// which gains lanes leads to these as well. a path has up to three ways out, so that's two lanes gained at most
	std::vector targets{std::min(Number, Leaving)};
	auto extra{Arriving + 1};
	while (Number == Arriving && extra <= Leaving && targets.size() < 3)
	{
		targets.emplace_back(extra);
		++extra;
	}
	return targets;
}

// definition of the crossroads the ways of a lane fork at, two or three of them
static std::string fork_definition(road_node::state const &State, std::size_t const Lane, std::vector<segment_data> const &Ways)
{
	auto const &lane{State.lanes[Lane]};
	std::ostringstream text;
	text.precision(std::numeric_limits<double>::digits10);
	auto const write_point = [&text](glm::dvec3 const &Point) { text << Point.x << ' ' << Point.y << ' ' << Point.z << ' '; };
	// a fork is a crossroads, which is what the drivers know how to pick a way through. the ways leave the lane
	// the way it goes, and each joins its lane the way that one goes
	// NOTE: a crossroads isn't set up the way a rolled path is, so its points are given as they are and it's level across
	auto const raise = [](glm::dvec3 Point, float const Roll) {
		if (Global.bRollFix)
		{
			world_geometry::raise(Point, std::abs(std::sin(glm::radians(static_cast<double>(Roll)))) * 0.75);
		}
		return Point;
	};
	auto const start{raise(Ways[0].points[segment_data::point::start], Ways[0].rolls[0])};
	auto const startcontrol{Ways[0].points[segment_data::point::control1]};
	std::vector<glm::dvec3> ends;
	std::vector<glm::dvec3> endcontrols;
	for (auto const &way : Ways)
	{
		ends.emplace_back(raise(way.points[segment_data::point::end], way.rolls[1]));
		endcontrols.emplace_back(way.points[segment_data::point::control2]);
	}
	text << "cross " << glm::distance(start, ends[0]) << ' ' << lane.width << ' ' << State.friction << ' ' << State.sounddistance << ' ' << State.quality << " 0 " << State.environment
	     << " unvis ";
	// first path: from the lane to itself
	write_point(start);
	text << "0 ";
	write_point(startcontrol);
	write_point(endcontrols[0]);
	write_point(ends[0]);
	text << "0 0 ";
	if (Ways.size() == 2)
	{
		// second path of a crossroads of three roads starts where the first one does
		write_point(start);
		text << "0 ";
		write_point(startcontrol);
		write_point(endcontrols[1]);
		write_point(ends[1]);
		text << "0 0 ";
	}
	else
	{
		// second path of a crossroads of four roads runs between its third and fourth point
		write_point(ends[1]);
		text << "0 ";
		write_point(endcontrols[1]);
		write_point(endcontrols[2]);
		write_point(ends[2]);
		text << "0 0 ";
	}
	if (lane.velocity > 0.f)
	{
		text << "velocity " << lane.velocity << ' ';
	}
	text << "endtrack";
	return text.str();
}

// makes the crossroads the ways of a lane fork at, tied to the lane and to the ones the ways lead to
TTrack *road_node::create_fork(std::string const &Name, std::size_t const Lane, std::vector<segment_data> const &Ways, TTrack *Head, std::vector<TTrack *> const &Tails)
{
	auto *link{create_track(Name, fork_definition(m_state, Lane, Ways))};
	if (link->SwitchExtension != nullptr)
	{
		auto &extension{*link->SwitchExtension};
		// the points of the crossroads are stored as: first, second, fourth, third
		extension.pPrevs[0] = Head;
		extension.iPrevDirection[0] = 1;
		extension.pNexts[0] = Tails[0];
		extension.iNextDirection[0] = 0;
		extension.pPrevs[1] = (Tails.size() == 3 ? Tails[2] : Tails[1]);
		extension.iPrevDirection[1] = 0;
		extension.pNexts[1] = (Tails.size() == 3 ? Tails[1] : nullptr);
		extension.iNextDirection[1] = 0;
		link->Switch(0);
		Head->trNext = link;
		Head->iNextDirection = 0;
		// the drivers take each of the lanes as readily as any other
		link->m_routeweights = {100.f, 100.f, Tails.size() == 3 ? 100.f : 0.f};
		// the lanes get to know the path leading to them, for whatever goes backwards and for those who look who's coming
		lead_to_fork(Tails, link);
	}
	return link;
}

std::string road_node::crossing_report() const
{
	// for the self-test of the editor, on the plane
	auto const reach{crossing_reach(m_state)};
	std::vector<TTrack const *> sources;
	auto const rails{rails_under(m_state, reach, sources)};
	auto const crossing{crossing_of(m_state, reach)};
	auto const follows{road_crossing::follows(m_state.axis, crossing)};
	auto const cut{road_crossing::cut(m_state.axis, reach, rails, m_state.texturelength, {}, follows ? &crossing : nullptr)};
	std::ostringstream text;
	text << m_name << ": reach " << reach << ", under";
	for (auto const &rail : rails)
		text << ' ' << rail.name << '@' << rail.point.x << ',' << rail.point.y << ',' << rail.point.z;
	text << "; around";
	text.precision(9);
	for (auto const &rail : crossing.tracks)
		text << ' ' << rail.name << '@' << rail.point.x << ',' << rail.point.y << ',' << rail.point.z << " grade " << rail.grade << " roll " << rail.roll << " along " << rail.along.x << ','
		     << rail.along.y << " distance " << rail.distance;
	// how far its axis is off the surface of the crossing, at most
	auto worst{0.0};
	for (int i = 0; i <= 16; ++i)
	{
		auto const point{road_axis{m_state.axis}.point(i / 16.0)};
		double height{0.0};
		if (crossing.at(glm::dvec2{point.x, point.z}, height))
			worst = std::max(worst, std::abs(height - point.y));
	}
	text << "; follows " << follows << " (axis off by " << worst << ")" << "; cut";
	for (auto const index : cut.tracks)
		text << ' ' << rails[index].name;
	return text.str();
}

void road_node::fit_lanes()
{
	if (false == m_state.crossing)
		return;
	std::vector<TTrack *> fitted;
	{
		// on a curved body in the view at the piece, as its geometry is made (cut_crossing()); the paths go back into the world
		world_geometry::view_scope const view{road_axis{m_state.axis}.point(0.5)};
		auto const road{viewed(m_state)};
		auto const crossing{crossing_of(road, crossing_reach(road))};
		if (false == road_crossing::follows(road.axis, crossing))
			return;
		for (std::size_t lane = 0; lane < std::min({road.lanes.size(), m_lanetracks[0].size(), m_lanetracks[1].size()}); ++lane)
		{
			// a lane kept all the way, a single path
			auto *track{m_lanetracks[0][lane]};
			if (track == nullptr || track != m_lanetracks[1][lane] || track->m_paths.empty())
				continue;
			auto path{road.lane_path(lane, &crossing)};
			path.transform([](glm::dvec3 const &Point) { return world_geometry::world_point(Point); }, [](glm::dvec3 const &Vector) { return world_geometry::world_vector(Vector); });
			track->m_paths[0].points = path.points;
			track->m_paths[0].rolls = path.rolls;
			fitted.push_back(track);
		}
	}
	for (auto *track : fitted)
		track->init_segments(false);
}

// makes the paths which lead the lanes the piece has at one end to the lanes it has at the other, where these differ
void road_node::create_links()
{
	if (false == m_links.empty() || m_lanetracks[0].size() != m_state.lanes.size())
	{
		return;
	}
	m_busstops.reserve(m_baylanes.size());
	for (std::size_t index = 0; index < m_baylanes.size(); ++index)
	{
		create_bay_links(index);
	}
	if (false == m_state.changing())
	{
		return;
	}
	auto const range{m_state.change_range()};
	for (int direction = 0; direction < 2; ++direction)
	{
		if (m_state.missing[0][direction] != 0 || m_state.missing[1][direction] != 0)
		{
			create_links(direction, range);
		}
	}
}

// makes the paths of one direction: 0 for the lanes going along the axis, 1 for the ones against it. Range: where the lanes change
void road_node::create_links(int const Direction, std::array<double, 2> const &Range)
{
	auto const along{Direction == 0};
	// ends of the axis the traffic of the direction gets on the piece and leaves it by
	auto const entry{along ? 0 : 1};
	auto const exit{1 - entry};
	auto const arriving{m_state.lanes_at(entry, along)};
	auto const leaving{m_state.lanes_at(exit, along)};
	// place of a lane of the direction, counted from where the directions meet, in the left to right order
	auto const index = [&](int const Number) { return static_cast<std::size_t>(along ? m_state.backward + Number - 1 : m_state.backward - Number); };
	for (int number = 1; number <= arriving && leaving > 0; ++number)
	{
		auto const lane{index(number)};
		auto *head{m_lanetracks[entry][lane]};
		if (head == nullptr)
		{
			continue;
		}
		std::vector<TTrack *> tails;
		std::vector<segment_data> ways;
		for (auto const target : lane_targets(number, arriving, leaving))
		{
			if (auto *tail{m_lanetracks[exit][index(target)]}; tail != nullptr)
			{
				tails.emplace_back(tail);
				ways.emplace_back(m_state.lane_path(lane, index(target), Range[0], Range[1]));
			}
		}
		if (tails.empty())
		{
			continue;
		}
		m_ways.insert(m_ways.end(), ways.begin(), ways.end());
		auto const name{m_name.empty() ? std::string{} : m_name + ":" + m_state.lane_id(lane) + ":way"};
		auto const &data{m_state.lanes[lane]};
		if (tails.size() == 1)
		{
			auto *link{create_track(name, ways[0], data.width, data.velocity)};
			// tied by hand: lanes the road loses end where the one they lead to carries on, which is more than joining path ends can express
			head->ConnectNextPrev(link, 0);
			link->trNext = tails[0];
			link->iNextDirection = 0;
			lead_to(*tails[0], link, 1);
			m_links.emplace_back(link);
			continue;
		}
		m_links.emplace_back(create_fork(name, lane, ways, head, tails));
	}
}

// makes the paths of a bay: the fork the buses leave the lane at, the one they stop on and the one back to the lane
void road_node::create_bay_links(std::size_t const Index)
{
	constexpr float stand_velocity{20.f};
	constexpr float out_velocity{30.f};
	auto &lane{m_baylanes[Index]};
	auto const &way{lane.way};
	auto const [before, beside, after]{lane.tracks};
	auto const &data{m_state.lanes[way.lane]};
	auto const slowed = [&data](float const Velocity) { return data.velocity > 0.f ? std::min(data.velocity, Velocity) : Velocity; };
	auto const named = [&lane](std::string_view const Part) { return lane.name.empty() ? std::string{} : std::format("{}:{}", lane.name, Part); };
	std::vector<segment_data> bay;
	for (std::size_t leg = 0; leg < 3; ++leg)
	{
		bay.emplace_back(m_state.bay_path(way, leg));
	}
	auto *stand{create_track(named("stop"), bay[1], data.width, slowed(stand_velocity))};
	auto *out{create_track(named("out"), bay[2], data.width, slowed(out_velocity))};
	road_axis const centre{m_state.axis};
	auto const past{m_state.lane_path(way.lane, way.lane, centre.parameter(std::min(way.stations[0], way.stations[1])), centre.parameter(std::max(way.stations[0], way.stations[1])))};
	auto *fork{create_fork(named("fork"), way.lane, {past, bay[0]}, before, {beside, stand})};
	// the drivers go on along the lane, the ones of the buses turn into the bay
	fork->m_routeweights = {100.f, 0.f, 0.f};
	fork->m_busroute = 2;
	// tied by hand: where the way out joins the lane, the lane carries on already
	if (beside->trNext == nullptr)
	{
		beside->ConnectNextPrev(after, 0);
	}
	stand->ConnectNextPrev(out, 0);
	lane.bay = {stand, out};
	lane.fork = fork;
	out->trNext = after;
	out->iNextDirection = 0;
	m_links.insert(m_links.end(), {fork, stand, out});
	m_ways.insert(m_ways.end(), bay.begin(), bay.end());
	while (m_busorders.size() < 2 * (Index + 1))
	{
		auto *order{new road_order()};
		order->m_name = std::format("{}:busstop{}", m_name, m_busorders.size() + 1);
		m_busorders.emplace_back(order);
	}
	m_busstops.emplace_back(road_busstop::paths{before, fork, beside, stand, out, after}, way.onleft != way.along, m_busorders[2 * Index], m_busorders[2 * Index + 1]);
}

bool road_node::busstop_holds(TDynamicObject const &Vehicle) const
{
	return std::ranges::any_of(m_busstops, [&Vehicle](road_busstop::stop const &Stop) { return Stop.holds(Vehicle); });
}

void road_node::update_busbays(double const Deltatime)
{
	for (auto &stop : m_busstops)
	{
		stop.update(Deltatime);
	}
}

std::array<TTrack *, 2> road_node::bay_tracks(TTrack const *Beside) const
{
	auto const found{std::ranges::find_if(m_baylanes, [Beside](bay_lane const &Lane) { return Lane.tracks[1] == Beside; })};
	return found != m_baylanes.end() ? found->bay : std::array<TTrack *, 2>{};
}

std::vector<std::pair<std::size_t, segment_data>> road_node::lane_parts() const
{
	std::vector<std::pair<std::size_t, segment_data>> result;
	for (auto const &bay : m_baylanes)
	{
		// the first way of the fork is the one of the lane
		for (TTrack const *track : {bay.fork, bay.tracks[1], bay.tracks[2]})
		{
			if (track != nullptr && false == track->m_paths.empty())
				result.emplace_back(bay.way.lane, track->m_paths.front());
		}
	}
	return result;
}

bool road_node::state::goes_along(bool const Onleft) const
{
	return Onleft ? backward == 0 : forward > 0;
}

double road_node::state::lining_width(bool const Onleft) const
{
	auto const side{Onleft ? 0 : 1};
	return (kerbs[side] ? kerbwidth : 0.f) + (sides[side].type != side_type::none ? sides[side].width : 0.f);
}

TTrack *road_node::lane_track_before(std::size_t const Lane, double const T) const
{
	auto const along{Lane >= static_cast<std::size_t>(m_state.backward)};
	auto *result{lane_track(Lane, along ? 0 : 1)};
	road_axis const centre{m_state.axis};
	for (auto const &bay : m_baylanes)
	{
		if (bay.way.lane != Lane)
		{
			continue;
		}
		for (auto const &[track, station] : {std::pair{bay.tracks[1], bay.way.stations[1]}, std::pair{bay.tracks[2], bay.way.stations[3]}})
		{
			if (auto const start{centre.parameter(station)}; along ? start < T : start > T)
			{
				result = track;
			}
		}
	}
	return result;
}

// links lanes of opposite directions at an end of the road which leads nowhere, so the vehicles can turn back
void road_node::close_ends()
{
	// NOTE: without the link a vehicle reaching the end would be sent back on the lane it came by, against its direction
	if (m_lanetracks[0].size() != m_state.lanes.size())
	{
		return;
	}
	road_axis const axis{m_state.axis};
	for (int end = 0; end < 2; ++end)
	{
		// the lanes going along the axis leave the road at its end, the ones going against it leave at its start
		auto const outwards{end == 1 ? axis.frame(1.0).tangent : -axis.frame(0.0).tangent};
		for (int pair = 1; pair <= std::min(m_state.lanes_at(end, true), m_state.lanes_at(end, false)); ++pair)
		{
			auto const forward{static_cast<std::size_t>(m_state.backward + pair - 1)};
			auto const backward{static_cast<std::size_t>(m_state.backward - pair)};
			auto *exit{m_lanetracks[end][end == 1 ? forward : backward]};
			auto *entry{m_lanetracks[end][end == 1 ? backward : forward]};
			if (exit == nullptr || entry == nullptr || exit->trNext != nullptr || entry->trPrev != nullptr)
			{
				continue;
			}
			segment_data path;
			path.points[segment_data::point::start] = exit->CurrentSegment()->FastGetPoint_1();
			path.points[segment_data::point::end] = entry->CurrentSegment()->FastGetPoint_0();
			auto const span{glm::distance(path.points[segment_data::point::start], path.points[segment_data::point::end])};
			path.points[segment_data::point::control1] = outwards * std::max(turn_reach, 1.5 * span);
			path.points[segment_data::point::control2] = outwards * std::max(turn_reach, 1.5 * span);
			path.radius = static_cast<float>(std::max(2.0, 0.5 * span));
			auto const *kind{end == 1 ? "endturn" : "startturn"};
			auto *turn{create_track(m_name.empty() ? std::string{} : std::format("{}:{}{}", m_name, kind, pair), path, m_state.lanes[forward].width, turn_velocity)};
			exit->ConnectNextPrev(turn, 0);
			turn->ConnectNextPrev(entry, 0);
			m_turns.emplace_back(turn);
		}
	}
}

// gives up the paths of the lanes
std::vector<TTrack *> road_node::release_lanes()
{
	std::vector<TTrack *> released;
	released.swap(m_tracks);
	released.insert(released.end(), m_links.begin(), m_links.end());
	m_links.clear();
	m_ways.clear();
	for (auto const &stop : m_busstops)
	{
		stop.release();
	}
	m_busstops.clear();
	m_baylanes.clear();
	for (auto &tracks : m_lanetracks)
	{
		tracks.clear();
	}
	std::erase(released, nullptr);
	return released;
}

// gives up the paths made to close the loose ends
std::vector<TTrack *> road_node::release_turns()
{
	std::vector<TTrack *> released;
	released.swap(m_turns);
	return released;
}

// true if there's a vehicle on any path of the road
bool road_node::occupied() const
{
	for (auto const *tracks : {&m_tracks, &m_links, &m_turns})
	{
		for (auto const *track : *tracks)
		{
			if (track != nullptr && false == track->Dynamics.empty())
			{
				return true;
			}
		}
	}
	return false;
}

namespace
{

glm::dvec3 const &axis_tip(road_node const &Road, bool const Atend)
{
	return Road.definition().axis.points[Atend ? segment_data::point::end : segment_data::point::start];
}

// a piece of a road and which way round it's joined
struct joined_piece
{
	road_node const *road{nullptr};
	bool atend{false}; // by the end of its axis
};

// the piece a road goes on to from an end of another; none where the road ends, or where more than two pieces meet
joined_piece piece_past(road_node const &Road, bool const Atend)
{
	auto const &tip{axis_tip(Road, Atend)};
	joined_piece result;
	for (auto const *other : simulation::Roads.sequence())
	{
		if (other == nullptr || other == &Road || other->m_editorremoved)
		{
			continue;
		}
		for (auto const atend : {false, true})
		{
			if (glm::distance(axis_tip(*other, atend), tip) >= road_node::joint)
			{
				continue;
			}
			if (result.road != nullptr)
			{
				return {};
			}
			result = {other, atend};
		}
	}
	return result;
}

using bay_place = road_busbay::place<road_node>;

// the pieces a bay reaches over past the ends of its own. Excess: receives how much of it lies past the ends of the road
std::vector<bay_place> bay_places(road_node const &Road, road_busbay::entry const &Bay, std::array<double, 2> &Excess)
{
	auto const next = [](road_node const &At, bool const Atend) {
		auto const piece{piece_past(At, Atend)};
		return road_busbay::next_piece<road_node>{piece.road, piece.atend, piece.road != nullptr ? piece.road->definition().length() : 0.0};
	};
	auto const span{road_busbay::placed(Bay)};
	auto const length{Road.definition().length()};
	std::vector<bay_place> places;
	Excess = {-span.from, span.to() - length};
	road_busbay::follow(Road, length, false, Excess[0], places, next);
	road_busbay::follow(Road, length, true, Excess[1], places, next);
	return places;
}

// true if the pieces are close enough for a bay of one of them to reach over the other
bool within_bay_reach(road_node const &Road, road_node const &Other)
{
	for (auto const atend : {false, true})
	{
		for (auto const otheratend : {false, true})
		{
			if (glm::distance(axis_tip(Road, atend), axis_tip(Other, otheratend)) < road_busbay::reach + 1.0)
			{
				return true;
			}
		}
	}
	return false;
}

constexpr double barrier_setback{3.0}; // a barrier ends this far short of a junction

// a barrier of a piece as something to make the shape of, with nothing known of where it ends.
// the piece and its axis have to stay around for as long as what's returned is in use
road_barrier::layout barrier_layout(road_node::state const &Road, road_axis const &Axis, road_barrier::entry const &Entry)
{
	road_barrier::layout layout;
	layout.type = Entry.type;
	layout.onleft = (Entry.where == road_barrier::side::left);
	layout.offset = Entry.offset;
	layout.from = Entry.from;
	layout.to = road_barrier::end_of(Entry, Axis.length());
	layout.step = Axis.step();
	layout.ends[0].distant = true;
	layout.ends[1].distant = true;
	layout.at = [&Axis](double const Station) {
		auto const frame{Axis.at(Station)};
		return road_barrier::frame{frame.position, frame.tangent, frame.left};
	};
	layout.edge = [&Road, &Axis](double const Station) { return 0.5 * Road.span(Axis.length() > 0.0 ? Station / Axis.length() : 0.0); };
	return layout;
}

// true if the barrier gets to specified end of the axis of its piece
bool barrier_reaches(road_barrier::entry const &Entry, bool const Atend)
{
	return Atend ? Entry.to < 0.f : Entry.from <= 0.f;
}

// where the line the barrier stands on is at an end of the axis
glm::dvec3 barrier_tip(road_node::state const &Road, road_axis const &Axis, road_barrier::entry const &Entry, bool const Atend)
{
	return road_barrier::line_point(barrier_layout(Road, Axis, Entry), Atend ? Axis.length() : 0.0);
}

// a barrier at an end of a piece
struct barrier_link
{
	road_node const *road{nullptr};
	road_barrier::entry const *entry{nullptr};
	bool atend{false};
};

// the barrier of a piece which carries on a barrier whose line ends at specified point
barrier_link barrier_on(road_node const &Other, road_barrier::entry const &Entry, glm::dvec3 const &Tip)
{
	auto const &state{Other.definition()};
	auto const within{0.5 * std::max(state.span(0.0), state.span(1.0)) + 60.0};
	for (auto const atend : {false, true})
	{
		// most of the pieces are nowhere near, which their ends tell without measuring their axes
		if (glm::distance(state.axis.points[atend ? segment_data::point::end : segment_data::point::start], Tip) > within)
		{
			continue;
		}
		road_axis const axis{state.axis};
		for (auto const &candidate : state.barriers)
		{
			if (candidate.type == Entry.type && candidate.material == Entry.material && barrier_reaches(candidate, atend) &&
			    glm::distance(barrier_tip(state, axis, candidate, atend), Tip) < road_barrier::meeting)
			{
				return {&Other, &candidate, atend};
			}
		}
	}
	return {};
}

barrier_link barrier_next(barrier_link const &At, glm::dvec3 const &Tip)
{
	for (auto const *other : simulation::Roads.sequence())
	{
		if (other == nullptr || other == At.road || other->m_editorremoved || other->definition().barriers.empty())
		{
			continue;
		}
		if (auto const link{barrier_on(*other, *At.entry, Tip)}; link.road != nullptr)
		{
			return link;
		}
	}
	return {};
}

// what's found by following a barrier from an end of its piece
struct barrier_fate
{
	road_barrier::end_data end;
	road_node const *neighbour{nullptr}; // the piece the barrier goes on to from there
};

// follows the barrier from specified end of its piece, over the pieces it carries on along, to where it really ends
barrier_fate barrier_end(road_node const &Road, road_barrier::entry const &Entry, bool const Atend)
{
	barrier_fate fate;
	barrier_link at{&Road, &Entry, Atend};
	double beyond{0.0};
	// a barrier going around a roundabout has no end to find
	for (int guard = 0; guard < 64; ++guard)
	{
		if (false == (beyond <= road_barrier::reach))
		{
			break;
		}
		barrier_link next;
		if (barrier_reaches(*at.entry, at.atend))
		{
			road_axis const axis{at.road->definition().axis};
			next = barrier_next(at, barrier_tip(at.road->definition(), axis, *at.entry, at.atend));
		}
		if (next.road == nullptr)
		{
			// the barrier ends here, the way this piece says it does
			fate.end.beyond = beyond;
			fate.end.style = at.entry->endings[at.atend ? 1 : 0];
			fate.end.length = at.entry->lengths[at.atend ? 1 : 0];
			return fate;
		}
		if (fate.neighbour == nullptr)
		{
			fate.neighbour = next.road;
		}
		auto const from{static_cast<double>(next.entry->from)};
		auto const to{road_barrier::end_of(*next.entry, next.road->definition().length())};
		if (auto const open{road_busbay::first_clear(next.road->bays(), next.entry->where == road_barrier::side::left, {from, to}, next.atend)}; open < to - from)
		{
			// it's broken there along a bay for the buses
			fate.end.beyond = beyond + open;
			fate.end.style = road_barrier::ending::ramp;
			fate.end.length = next.entry->lengths[next.atend ? 0 : 1];
			return fate;
		}
		beyond += to - from;
		at = barrier_link{next.road, next.entry, false == next.atend};
	}
	fate.end.distant = true;
	return fate;
}

// true if a road ends at specified point for a junction to take over
bool junction_at(glm::dvec3 const &Point)
{
	for (auto const *junction : simulation::Junctions.sequence())
	{
		if (junction == nullptr || junction->m_editorremoved)
		{
			continue;
		}
		if (std::ranges::any_of(junction->definition().arms, [&Point](junction_node::arm_data const &Arm) { return glm::distance(Arm.position, Point) < 0.25; }))
		{
			return true;
		}
	}
	return false;
}

// true if the road gets to a junction at an end of a piece: a junction of its own, or a place more than two pieces meet at
bool joins_junction(road_node const &Road, bool const Atend)
{
	auto const &tip{axis_tip(Road, Atend)};
	if (junction_at(tip))
	{
		return true;
	}
	auto const meets = [&Road, &tip](road_node const *Other) {
		return Other != nullptr && Other != &Road && false == Other->m_editorremoved &&
		       (glm::distance(axis_tip(*Other, false), tip) < road_node::joint || glm::distance(axis_tip(*Other, true), tip) < road_node::joint);
	};
	return std::ranges::count_if(simulation::Roads.sequence(), meets) > 1;
}

// a barrier of a piece with its ends worked out from what's around the piece
road_barrier::layout barrier_shape(road_node const &Road, road_axis const &Axis, road_barrier::entry const &Entry)
{
	auto const &state{Road.definition()};
	auto layout{barrier_layout(state, Axis, Entry)};
	for (auto const atend : {false, true})
	{
		auto const end{atend ? 1 : 0};
		auto const fate{barrier_end(Road, Entry, atend)};
		layout.ends[end] = fate.end;
		if (fate.neighbour != nullptr)
		{
			// one of the two pieces puts the post they share: the first by name, and where the names don't tell (the same, or none)
			// the one kept first
			layout.posted[end] = (Road.name() != fate.neighbour->name() ? Road.name() < fate.neighbour->name() : std::less<>{}(&Road, fate.neighbour));
			continue;
		}
		if (false == barrier_reaches(Entry, atend) || false == junction_at(state.axis.points[atend ? segment_data::point::end : segment_data::point::start]))
		{
			continue;
		}
		// a barrier led away from the road would get into the corner of the junction
		layout.ends[end].style = road_barrier::ending::ramp;
		if (atend)
		{
			layout.to -= barrier_setback;
		}
		else
		{
			layout.from += barrier_setback;
		}
	}
	return layout;
}

// the parts of a barrier which stand: it's broken along the bays for the buses on its side, so the passengers and the buses can get
// through, and led down into the ground at each of them
std::vector<road_barrier::layout> barrier_parts(road_barrier::layout const &Whole, road_barrier::entry const &Entry, std::vector<road_busbay::span> const &Bays)
{
	std::vector<road_barrier::layout> parts;
	for (auto const &[from, to] : road_busbay::clear_parts(Bays, Whole.onleft, {Whole.from, Whole.to}))
	{
		auto part{Whole};
		part.from = from;
		part.to = to;
		if (from > Whole.from)
		{
			part.ends[0] = {false, 0.0, road_barrier::ending::ramp, Entry.lengths[0]};
			part.posted[0] = true;
		}
		if (to < Whole.to)
		{
			part.ends[1] = {false, 0.0, road_barrier::ending::ramp, Entry.lengths[1]};
			part.posted[1] = true;
		}
		parts.emplace_back(std::move(part));
	}
	return parts;
}

// how far from the edge of the lanes the barriers of a part of a side get, with their posts; 0 without any
double barrier_width(road_node::state const &Road, bool const Onleft, double const From, double const To)
{
	double constexpr posts{0.35};
	double result{0.0};
	auto const length{Road.length()};
	for (auto const &barrier : Road.barriers)
	{
		if (barrier.where == (Onleft ? road_barrier::side::left : road_barrier::side::right) && barrier.from < To && road_barrier::end_of(barrier, length) > From)
		{
			result = std::max(result, barrier.offset + posts);
		}
	}
	return result;
}

// true if a bridge which gets to an end of its piece goes on as a bridge of the next one. Next: receives that piece
bool bridge_goes_on(road_node const &Road, road_bridge::entry const &Entry, bool const Atend, road_node const *&Next)
{
	if (Atend ? Entry.to >= 0.f : Entry.from > 0.f)
	{
		return false;
	}
	auto const piece{piece_past(Road, Atend)};
	if (piece.road == nullptr)
	{
		return false;
	}
	Next = piece.road;
	return std::ranges::any_of(piece.road->definition().bridges, [&piece](road_bridge::entry const &Other) { return piece.atend ? Other.to < 0.f : Other.from <= 0.f; });
}

// a bridge of a piece as something to make the shape of
road_bridge::layout bridge_shape(road_node const &Road, road_axis const &Axis, road_bridge::entry const &Entry, std::vector<road_busbay::span> const &Bays)
{
	auto const &state{Road.definition()};
	road_bridge::layout layout;
	layout.look = Entry;
	layout.from = Entry.from;
	layout.to = road_bridge::end_of(Entry, Axis.length());
	layout.step = Axis.step();
	// an uneven road is lifted and lowered over its deck, which stays straight
	layout.sunk += state.rough;
	for (auto const atend : {false, true})
	{
		auto const end{atend ? 1 : 0};
		road_node const *next{nullptr};
		layout.closed[end] = (false == bridge_goes_on(Road, Entry, atend, next));
		// one of the two pieces puts the support they share, the way it goes with the posts of the barriers
		layout.shared[end] = false == layout.closed[end] && (Road.name() != next->name() ? Road.name() < next->name() : std::less<>{}(&Road, next));
	}
	std::array<double, 2> beside{};
	for (auto const onleft : {true, false})
	{
		auto const side{onleft ? 0 : 1};
		beside[side] = std::max(state.lining_width(onleft), barrier_width(state, onleft, layout.from, layout.to));
		layout.levels[side] = (state.kerbs[side] || state.sides[side].type == road_node::side_type::sidewalk ? state.kerbheight : 0.f);
	}
	layout.at = [&Axis](double const Station) {
		auto const frame{Axis.at(Station)};
		return road_barrier::frame{frame.position, frame.tangent, frame.left};
	};
	layout.edge = [&state, &Axis, &Bays, beside](double const Station, bool const Onleft) {
		return 0.5 * state.span(Axis.length() > 0.0 ? Station / Axis.length() : 0.0) + road_busbay::push(Bays, Onleft, Station) + beside[Onleft ? 0 : 1];
	};
	return layout;
}

lighting_data bridge_paint(glm::vec3 const &Colour)
{
	lighting_data paint;
	paint.diffuse = glm::vec4{Colour, 1.f};
	paint.ambient = paint.diffuse;
	return paint;
}

// galvanised steel
lighting_data barrier_paint()
{
	lighting_data paint;
	paint.diffuse = glm::vec4{0.62f, 0.64f, 0.66f, 1.f};
	paint.ambient = paint.diffuse;
	return paint;
}

} // namespace

std::vector<world_vertex> road_node::cut_crossing(std::vector<std::vector<world_vertex> *> const &Batches)
{
	m_gaps.clear();
	m_gaptracks.clear();
	m_bridges.clear();
	m_covers.clear();
	// the roads of the sceneries made before go on as they were
	if (false == m_state.crossing)
		return {};
	// on a curved body in the view at the piece, where the vertical is +y; what's made goes back into the world
	world_geometry::view_scope const view{road_axis{m_state.axis}.point(0.5)};
	auto const road{viewed(m_state)};
	auto const reach{crossing_reach(road)};
	std::vector<TTrack const *> sources;
	auto const rails{rails_under(road, reach, sources)};
	// the crossing the piece is a part of: a piece the editor laid over it takes its surface, at a skew too
	auto const crossing{crossing_of(road, reach)};
	if (rails.empty() && crossing.empty())
	{
		return {};
	}
	auto const follows{road_crossing::follows(road.axis, crossing)};
	// the crossing panels lying around: the road leaves its surface out under them, the grooves go on along them
	auto const &start{road.axis.points[segment_data::point::start]};
	auto const &end{road.axis.points[segment_data::point::end]};
	glm::dvec2 low{std::min(start.x, end.x), std::min(start.z, end.z)};
	glm::dvec2 high{std::max(start.x, end.x), std::max(start.z, end.z)};
	// the control vectors bow a curved piece out by a third of their length at most
	for (auto const &corner : {start + road.axis.points[segment_data::point::control1], end + road.axis.points[segment_data::point::control2]})
	{
		low = glm::min(low, glm::dvec2{corner.x, corner.z});
		high = glm::max(high, glm::dvec2{corner.x, corner.z});
	}
	// the panels reach along the tracks past the road
	auto const panels{crossing_panels_near(low - glm::dvec2{reach + 12.0}, high + glm::dvec2{reach + 12.0})};
	for (auto *batch : Batches)
	{
		to_view(*batch);
	}
	auto built{road_crossing::build(Batches, road.axis, reach, rails, road.texturelength, panels, follows ? &crossing : nullptr)};
	for (auto *batch : Batches)
	{
		to_world(*batch);
	}
	for (auto const index : built.tracks)
	{
		if (std::ranges::find(m_gaptracks, sources[index]) == m_gaptracks.end())
		{
			m_gaptracks.push_back(sources[index]);
		}
	}
	m_gaps = std::move(built.holes);
	m_bridges = std::move(built.bridges);
	m_covers = std::move(built.covers);
	auto added{std::move(built.grooves)};
	added.insert(added.end(), built.fills.begin(), built.fills.end());
	to_world(added);
	return added;
}

std::vector<road_busbay::span> road_node::bays(road_busbay::entry const *Without) const
{
	std::vector<road_busbay::span> result;
	for (auto const &bay : m_state.busbays)
	{
		if (&bay != Without)
		{
			result.emplace_back(road_busbay::placed(bay));
		}
	}
	for (auto const *other : busbay_roads())
	{
		if (other == this || other->m_editorremoved || false == within_bay_reach(*this, *other))
		{
			continue;
		}
		for (auto const &bay : other->definition().busbays)
		{
			if (&bay == Without)
			{
				continue;
			}
			std::array<double, 2> excess;
			auto const places{bay_places(*other, bay, excess)};
			if (auto const place{std::ranges::find(places, this, &bay_place::piece)}; place != places.end())
			{
				result.emplace_back(road_busbay::moved(road_busbay::placed(bay), place->shift, place->turned));
			}
		}
	}
	return result;
}

std::vector<std::pair<road_node const *, road_busbay::span>> road_node::bay_spans(road_busbay::entry const &Bay) const
{
	auto const span{road_busbay::placed(Bay)};
	std::vector<std::pair<road_node const *, road_busbay::span>> result{{this, span}};
	std::array<double, 2> excess;
	for (auto const &place : bay_places(*this, Bay, excess))
	{
		result.emplace_back(place.piece, road_busbay::moved(span, place.shift, place.turned));
	}
	return result;
}

bool road_node::bay_overlaps(road_busbay::entry const &Bay, road_busbay::entry const *Without) const
{
	return std::ranges::any_of(bay_spans(Bay), [Without](auto const &Place) { return road_busbay::overlaps(Place.first->bays(Without), Place.second); });
}

std::vector<road_node const *> road_node::bay_pieces() const
{
	std::vector<road_node const *> result;
	for (auto const &bay : m_state.busbays)
	{
		std::array<double, 2> excess;
		for (auto const &place : bay_places(*this, bay, excess))
		{
			result.emplace_back(place.piece);
		}
	}
	return result;
}

std::array<double, 2> road_node::bay_excess(road_busbay::entry const &Bay) const
{
	auto const span{road_busbay::placed(Bay)};
	auto const length{m_state.length()};
	std::array<double, 2> excess{-span.from, span.to() - length};
	for (auto const forward : {false, true})
	{
		// the road is followed a bit further than the bay goes, to find a junction right past it
		auto &left{excess[forward ? 1 : 0]};
		left += road_busbay::junction_clearance;
		auto atjunction{false};
		auto const next = [&atjunction](road_node const &At, bool const Atend) {
			auto const piece{piece_past(At, Atend)};
			atjunction = (piece.road == nullptr && joins_junction(At, Atend));
			return road_busbay::next_piece<road_node>{piece.road, piece.atend, piece.road != nullptr ? piece.road->definition().length() : 0.0};
		};
		std::vector<bay_place> places;
		road_busbay::follow(*this, length, forward, left, places, next);
		if (false == atjunction)
		{
			left -= road_busbay::junction_clearance;
		}
		left = std::max(0.0, left);
	}
	return excess;
}

double road_node::reach_beside(double const Station, bool const Onleft) const
{
	return reach_beside(Station, Onleft, bays());
}

double road_node::reach_beside(double const Station, bool const Onleft, std::vector<road_busbay::span> const &Bays) const
{
	auto const length{m_state.length()};
	auto const edge{0.5 * m_state.span(length > 0.0 ? Station / length : 0.0)};
	auto const push{road_busbay::push(Bays, Onleft, Station)};
	// a barrier is broken along a bay
	auto const barriers{push > 0.0 ? 0.0 : barrier_width(m_state, Onleft, Station - 0.01, Station + 0.01)};
	return edge + push + std::max(m_state.lining_width(Onleft), barriers);
}

namespace
{

// true if there's something to cover a thing with
bool usable_material(std::string_view const Material)
{
	return false == Material.empty() && Material != "none";
}

// a road piece as its geometry is laid out: its axis and its measures
struct piece_frame
{
	road_node::state const &road;
	road_axis const axis;
	double const length;
	double const step;
	double const roughstep;
	double const halfwidth;
	double const texturelength;
	double const kerbheight;
	// where the two directions are kept apart there's a roadway for each, moved away from the axis by half of what's between them
	bool const divided;
	double const divide;
	// on a piece which gains or loses lanes the edges and the line the directions meet at move across the axis along the way,
	// so what's laid along them is measured from them. elsewhere they keep their distance from the axis, and it's measured from the axis
	bool const changing;
	std::vector<road_busbay::span> const busbays;

	explicit piece_frame(road_node const &Node);
	// an uneven road is made finer, along and across, so its surface, its sides and its markings follow its waves alike
	double finer(double const Step) const
	{
		return roughstep > 0.0 ? std::min(Step, roughstep) : Step;
	}
	// metres of the road the image of the material takes across it
	double tile_of(std::string const &Material) const
	{
		return static_cast<double>(texture_ratio(Material)) * texturelength;
	}
	loft_ground ground() const
	{
		return {axis, road, texturelength, busbays};
	}
	double line_distance(profile_anchor const Line) const;
	double meeting(double const Station) const;
	double median_width(double const Station) const;
};

piece_frame::piece_frame(road_node const &Node)
    : road{Node.definition()}, axis{road.axis}, length{axis.length()}, step{axis.step()}, roughstep{RoadRoughStep(road.rough, rough_wave(road), road.markings != road_node::marking_colour::none)},
      halfwidth{0.5 * road.width()}, texturelength{road.texturelength}, kerbheight{road.kerbheight}, divided{road.divided()}, divide{road.divide()}, changing{road.changing()}, busbays{Node.bays()}
{
}

// distance of one of the lines of the road from the axis, on a road as wide as its lanes say
double piece_frame::line_distance(profile_anchor const Line) const
{
	switch (Line)
	{
	case anchor_left:
		return halfwidth;
	case anchor_right:
		return -halfwidth;
	case anchor_middle:
		return divide;
	default:
		return 0.0;
	}
}

// where the line the directions meet at is, for specified distance from the start of the axis
double piece_frame::meeting(double const Station) const
{
	return changing ? road.middle(Station / length) : divide * glm::mix(static_cast<double>(road.taper[0]), static_cast<double>(road.taper[1]), taper_progress(Station / length));
}

// how far apart the two directions are there
double piece_frame::median_width(double const Station) const
{
	return glm::mix(static_cast<double>(road.median.width[0]), static_cast<double>(road.median.width[1]), taper_progress(Station / length));
}

// where a line is painted: offset is where it runs on a road as wide as its lanes say, as a distance from one of the lines of the
// road, spread which of the roadways it goes with, where the road has two, from and to the part of the piece it's painted on
struct painted_line
{
	profile_anchor line;
	double offset;
	double spread;
	double from;
	double to;
};

// the markings of a road piece, painted one after another
class piece_markings
{

  public:
	// Lines: receives the triangles
	piece_markings(piece_frame const &Piece, std::vector<world_vertex> &Lines) : m_piece{Piece}, m_road{Piece.road}, m_lines{Lines} {}
	void paint_edges() const;
	void paint_lanes() const;
	void paint_median() const;

  private:
	void paint_stretch(painted_line const &Line, double const Shift, double const Step) const;
	void paint_solid(painted_line const &Line, double const Shift) const;
	void paint_dashed(painted_line const &Line, double const Shift) const;
	std::pair<double, double> lane_line_stretch(std::size_t const Boundary) const;
	void paint_boundary(std::size_t const Boundary, double const Offset) const;
	glm::dvec3 median_edge(double const Station, double const Side) const;

	piece_frame const &m_piece;
	road_node::state const &m_road;
	std::vector<world_vertex> &m_lines;
};

// a line painted along a part of the piece. Shift: how far from where the line runs it's kept whatever the width of the road
void piece_markings::paint_stretch(painted_line const &Line, double const Shift, double const Step) const
{
	std::vector<profile_point> const line{{Line.offset, line_lift, 0.f, Shift + 0.5 * line_width, Line.spread, 0.0, 0.0, Line.line},
	                                      {Line.offset, line_lift, 1.f, Shift - 0.5 * line_width, Line.spread, 0.0, 0.0, Line.line}};
	// the markings go on along the bays, they aren't led away there
	std::vector<road_busbay::span> const nobays;
	loft(m_lines, {m_piece.axis, m_road, m_piece.texturelength, nobays}, line, Line.from, Line.to, m_piece.finer(Step));
}

void piece_markings::paint_solid(painted_line const &Line, double const Shift) const
{
	paint_stretch(Line, Shift, std::min(m_piece.step, dash_step));
}

// the dashes are fitted so the gaps at both ends of the road are a half of the regular one, which makes them match the next piece
void piece_markings::paint_dashed(painted_line const &Line, double const Shift) const
{
	auto const count{std::max(1, static_cast<int>(std::lround(m_piece.length / dash_period)))};
	auto const period{m_piece.length / count};
	for (int dash = 0; dash < count; ++dash)
	{
		auto const from{(dash + 1.0 / 3.0) * period};
		if (from < Line.from || from + period / 3.0 > Line.to)
		{
			continue;
		}
		auto painted{Line};
		painted.from = from;
		painted.to = from + period / 3.0;
		paint_stretch(painted, Shift, dash_step);
	}
}

// part of the piece the line between two lanes is painted on. a lane the road gains or loses along the piece
// gets its line where there's room for a half of it
std::pair<double, double> piece_markings::lane_line_stretch(std::size_t const Boundary) const
{
	auto const against{static_cast<std::size_t>(m_road.backward)};
	if (false == m_piece.changing || Boundary + 1 == against)
	{
		return {0.0, m_piece.length};
	}
	// the one of the two which is further from where the directions meet
	auto const outer{Boundary + 1 < against ? Boundary : Boundary + 1};
	if (m_road.lane_at(outer, 0) && m_road.lane_at(outer, 1))
	{
		return {0.0, m_piece.length};
	}
	// what the direction needs to be as wide as for the line, on a road as wide as its lanes say
	auto needed{0.5 * m_road.lanes[outer].width};
	auto const [firstinner, pastinner]{outer < against ? std::pair{outer + 1, against} : std::pair{against, outer}};
	for (auto lane{firstinner}; lane < pastinner; ++lane)
	{
		needed += m_road.lanes[lane].width;
	}
	int const samples{64};
	auto const room = [this, outer, against, needed](int const Sample) {
		auto const fraction{static_cast<double>(Sample) / samples};
		auto const half{0.5 * m_road.breadth(fraction)};
		auto const middle{m_road.middle(fraction)};
		auto const scale{glm::mix(static_cast<double>(m_road.taper[0]), static_cast<double>(m_road.taper[1]), taper_progress(fraction))};
		return (outer < against ? half - middle : half + middle) >= needed * scale;
	};
	auto first{0};
	while (first <= samples && false == room(first))
	{
		++first;
	}
	auto last{samples};
	while (last >= first && false == room(last))
	{
		--last;
	}
	return {m_piece.length * first / samples, m_piece.length * last / samples};
}

// edges of the surface
void piece_markings::paint_edges() const
{
	auto const inset{edge_inset + 0.5 * line_width};
	if (false == (0.5 * std::min(m_road.width(0) * m_road.taper[0], m_road.width(1) * m_road.taper[1]) - inset > 0.5))
	{
		return;
	}
	for (auto const onleft : {true, false})
	{
		auto const direction{onleft ? 1.0 : -1.0};
		auto const line{onleft ? anchor_left : anchor_right};
		// the line along an edge is broken where a bay opens beside it
		for (auto const &[from, to] : road_busbay::line_parts(m_piece.busbays, onleft, m_piece.length))
		{
			paint_solid({m_piece.changing ? line : anchor_axis, m_piece.changing ? 0.0 : direction * m_piece.halfwidth, m_piece.divided ? direction * 0.5 : 0.0, from, to}, -direction * inset);
		}
	}
}

// the line between two neighbouring lanes. a lane can be left across a dashed line, or across a pair of lines if the dashed one is on
// its side. Offset: distance of the line from the axis, on a road as wide as its lanes say
void piece_markings::paint_boundary(std::size_t const Boundary, double const Offset) const
{
	auto const opposite{m_road.backward > 0 && Boundary + 1 == static_cast<std::size_t>(m_road.backward)};
	auto const pair{0.5 * (line_width + line_spacing)};
	auto const [from, to]{lane_line_stretch(Boundary)};
	if (m_piece.changing && to - from < 1.0)
	{
		return;
	}
	auto const roadway{Boundary + 1 < static_cast<std::size_t>(m_road.backward) ? 0.5 : -0.5}; // the one the line goes with
	// the lanes keep their widths, and so the lines between them keep their distance from where the directions meet
	painted_line line{m_piece.changing ? anchor_middle : anchor_axis, m_piece.changing ? Offset - m_piece.divide : Offset, m_piece.divided ? roadway : 0.0, from, to};
	if (opposite && m_piece.divided)
	{
		// each of the two roadways gets its edge line
		auto const inset{edge_inset + 0.5 * line_width};
		line.spread = 0.5;
		paint_solid(line, inset);
		line.spread = -0.5;
		paint_solid(line, -inset);
		return;
	}
	switch (m_road.changes[Boundary])
	{
	case road_node::change_both:
		paint_dashed(line, 0.0);
		break;
	case road_node::change_toright:
		paint_dashed(line, pair);
		paint_solid(line, -pair);
		break;
	case road_node::change_toleft:
		paint_solid(line, pair);
		paint_dashed(line, -pair);
		break;
	default:
		if (opposite)
		{
			// traffic going opposite ways is kept apart with a double line
			paint_solid(line, pair);
			paint_solid(line, -pair);
		}
		else
		{
			paint_solid(line, 0.0);
		}
		break;
	}
}

// lines between the lanes
void piece_markings::paint_lanes() const
{
	auto offset{m_piece.halfwidth};
	for (std::size_t boundary = 0; boundary < m_road.changes.size() && boundary < m_road.lanes.size(); ++boundary)
	{
		offset -= m_road.lanes[boundary].width;
		paint_boundary(boundary, offset);
	}
}

// point of the edge of one of the roadways, a bit into what's between them. Side: 1 for the left one, -1 for the right one
glm::dvec3 piece_markings::median_edge(double const Station, double const Side) const
{
	auto const inset{edge_inset + 0.5 * line_width};
	auto const station{std::clamp(Station, 0.0, m_piece.length)};
	auto const frame{m_piece.axis.at(station)};
	return frame.position + frame.left * (m_piece.meeting(station) + Side * std::max(0.0, 0.5 * m_piece.median_width(station) - 2.0 * inset)) + world_geometry::up_at(frame.position) * line_lift;
}

// what's between the roadways is closed to the traffic: slanted stripes are led from one edge line to the other
void piece_markings::paint_median() const
{
	double const period{3.0};
	double const stripe{0.5};
	glm::vec3 const upwards{world_geometry::up_at(m_piece.axis.at(0.0).position)};
	// the stripes are spread evenly over the piece, and none of them reaches past its ends
	auto const count{std::max(1, static_cast<int>(std::lround(m_piece.length / period)))};
	auto const spacing{m_piece.length / count};
	for (int index = 0; index < count; ++index)
	{
		auto const centre{(index + 0.5) * spacing};
		auto const gap{m_piece.median_width(centre)};
		if (gap < 1.0)
		{
			continue;
		}
		// a stripe gets as far along the road as it gets across it, as long as that leaves room for the next one
		auto const slant{std::clamp(gap, 0.0, std::max(0.0, spacing - stripe - 0.25))};
		auto const station{centre - 0.5 * (slant + stripe)};
		auto const leftstart{median_edge(station, 1.0)};
		auto const leftend{median_edge(station + stripe, 1.0)};
		auto const rightstart{median_edge(station + slant, -1.0)};
		auto const rightend{median_edge(station + slant + stripe, -1.0)};
		// on an uneven road in pieces as short as those of the surface, as only their corners are lifted with it
		RoadHatchStripe(m_lines, {world_vertex{leftstart, upwards, {0.f, 0.f}}, world_vertex{leftend, upwards, {0.f, 1.f}}},
		                {world_vertex{rightstart, upwards, {1.f, 0.f}}, world_vertex{rightend, upwards, {1.f, 1.f}}}, m_piece.roughstep);
	}
}

// the geometry of a road piece in the making: what's gathered by its parts, one after another
class piece_geometry
{

  public:
	explicit piece_geometry(road_node const &Node) : m_node{Node}, m_piece{Node}, m_road{Node.definition()} {}
	void lay_surface();
	// an island between the roadways, on a road which has one
	void lay_island();
	// what goes along the edge of the surface: a kerb, then a shoulder or a sidewalk, then a bank leading to the ground; each of them
	// optional. Side: 0 the left one, 1 the right one
	void lay_side(std::size_t const Side);
	// markings. these are painted with plain colour instead of an image
	void paint();
	// an uneven road: all that's seen of it rises and falls with the noise of the ground, the surface, its sides and its banks alike
	void lift();
	// the triangles of all that's been gathered, for the level crossing to be cut in them
	std::vector<std::vector<world_vertex> *> triangles();
	// more triangles in the look of the surface
	void add_to_surface(std::vector<world_vertex> const &Vertices);
	void build_bridges();
	void build_barriers();
	// what's been gathered, put in shapes
	std::vector<scene::shape_node> shapes();

  private:
	// triangles are gathered separately for each look, so the lot can be drawn with as few shapes as possible
	struct batch
	{
		std::string material;
		lighting_data lighting;
		std::vector<world_vertex> vertices;
	};
	// the island between the roadways: its ends can be rounded; it gets narrower there along a quarter of an ellipse
	struct island_data
	{
		std::array<double, 2> nose; // length of the rounded ends
		std::vector<double> stations;
	};
	// a side of the road, and how far what goes along it has got
	struct side_line
	{
		std::size_t side;
		double direction; // 1 to the left, -1 to the right
		bool sided; // there's a shoulder or a sidewalk
		bool kerbed;
		double reach{0.0}; // how far from the edge of the surface the next thing starts
		double level{0.0}; // and how high
	};
	using stretch_list = std::vector<std::pair<double, double>>;

	std::vector<world_vertex> &vertices(std::string_view const Material, lighting_data const &Lighting = {});
	profile_point surface_corner(profile_anchor const Line, double const Spread, double const Tile) const;
	double island_half(island_data const &Island, double const Station) const;
	island_data plan_island() const;
	void lay_island_kerbs(island_data const &Island);
	void lay_island_top(island_data const &Island, bool const Kerbed);
	void close_island(island_data const &Island, std::string const &Material);
	void lay_along(side_line const &Line, std::string const &Material, std::vector<profile_point> Profile, stretch_list const &Stretches);
	void lay_along(side_line const &Line, std::string const &Material, std::vector<profile_point> const &Profile);
	void close_side(side_line const &Line, std::string const &Material, double const From, double const To);
	void lay_kerb(side_line &Line);
	void lay_shoulder(side_line &Line);
	void lay_sidewalk(side_line &Line);
	void lay_bank(side_line const &Line);

	road_node const &m_node;
	piece_frame const m_piece;
	road_node::state const &m_road;
	std::vector<batch> m_batches;
};

std::vector<world_vertex> &piece_geometry::vertices(std::string_view const Material, lighting_data const &Lighting)
{
	for (auto &entry : m_batches)
	{
		if (entry.material == Material && entry.lighting == Lighting)
		{
			return entry.vertices;
		}
	}
	auto &added{m_batches.emplace_back()};
	added.material = Material;
	added.lighting = Lighting;
	return added.vertices;
}

// a corner of the surface. the image is centered on the axis, and repeated if the road is wider
profile_point piece_geometry::surface_corner(profile_anchor const Line, double const Spread, double const Tile) const
{
	// the edges of the surface are led away along the bays
	auto const outer{Line == anchor_right ? -1.0 : 1.0};
	auto const bay{Line == anchor_left || Line == anchor_right ? outer : 0.0};
	if (m_piece.changing)
	{
		return profile_point{0.0, 0.0, 0.5f, 0.0, Spread, 0.0, 0.0, Line, bay, 0.0, Tile};
	}
	auto const offset{m_piece.line_distance(Line)};
	auto const widest{static_cast<double>(std::max(m_road.median.width[0], m_road.median.width[1]))};
	return profile_point{offset, 0.0, static_cast<float>(0.5 + (offset + Spread * widest) / Tile), 0.0, Spread, 0.0, 0.0, anchor_axis, bay, Tile};
}

void piece_geometry::lay_surface()
{
	if (m_road.surface == "none")
	{
		return;
	}
	auto const tile{m_piece.tile_of(m_road.surface)};
	auto &surface{vertices(m_road.surface)};
	auto const first{surface.size()};
	auto const lay = [this, &surface, tile](profile_anchor const Left, double const Leftspread, profile_anchor const Right, double const Rightspread) {
		loft(surface, m_piece.ground(), {surface_corner(Left, Leftspread, tile), surface_corner(Right, Rightspread, tile)}, 0.0, m_piece.length, m_piece.finer(m_piece.step), m_piece.roughstep);
	};
	if (false == m_piece.divided)
	{
		lay(anchor_left, 0.0, anchor_right, 0.0);
	}
	else
	{
		lay(anchor_left, 0.5, anchor_middle, 0.5);
		if (m_road.median.type != road_node::median_type::gap)
		{
			// the surface carries on between the roadways; an island stands on it, so there's something under its rounded ends
			lay(anchor_middle, 0.5, anchor_middle, -0.5);
		}
		lay(anchor_middle, -0.5, anchor_right, -0.5);
	}
	if (m_road.textureangle.has_value())
	{
		flatten_texture(surface, first, tile, m_piece.texturelength, *m_road.textureangle);
	}
}

// half of the width of the island, for specified distance from the start of the axis
double piece_geometry::island_half(island_data const &Island, double const Station) const
{
	auto const &nose{Island.nose};
	auto const half{0.5 * m_piece.median_width(Station)};
	if (Station < nose[0])
	{
		auto const along{(nose[0] - Station) / nose[0]};
		return half * std::sqrt(std::max(0.0, 1.0 - along * along));
	}
	if (Station > m_piece.length - nose[1])
	{
		auto const along{(Station - (m_piece.length - nose[1])) / nose[1]};
		return half * std::sqrt(std::max(0.0, 1.0 - along * along));
	}
	return half;
}

piece_geometry::island_data piece_geometry::plan_island() const
{
	auto const &round{m_road.median.round};
	island_data island{{std::min(static_cast<double>(round[0]), 0.5 * m_piece.length), std::min(static_cast<double>(round[1]), 0.5 * m_piece.length)}, {}};
	auto const &nose{island.nose};
	int const nosesteps{8};
	double const quarter{0.5 * std::numbers::pi};
	for (int idx = 0; idx < nosesteps && nose[0] > 0.0; ++idx)
	{
		island.stations.emplace_back(nose[0] * (1.0 - std::cos(quarter * idx / nosesteps)));
	}
	auto const body{m_piece.length - nose[0] - nose[1]};
	auto const bodysteps{std::max(1, static_cast<int>(std::ceil(body / m_piece.step - 0.001)))};
	for (int idx = 0; idx <= bodysteps; ++idx)
	{
		island.stations.emplace_back(nose[0] + body * idx / bodysteps);
	}
	for (int idx = 1; idx <= nosesteps && nose[1] > 0.0; ++idx)
	{
		island.stations.emplace_back(m_piece.length - nose[1] * (1.0 - std::sin(quarter * idx / nosesteps)));
	}
	return island;
}

// a kerb facing each of the roadways
void piece_geometry::lay_island_kerbs(island_data const &Island)
{
	auto const tile{m_piece.tile_of(m_road.kerbmaterial)};
	auto const top{static_cast<float>(m_piece.kerbheight / tile)};
	auto const inner{static_cast<float>((m_piece.kerbheight + m_road.kerbwidth) / tile)};
	auto &kerbs{vertices(m_road.kerbmaterial)};
	sweep(kerbs, m_piece.axis, Island.stations, m_piece.texturelength, [this, &Island, top, inner](double const Station, std::vector<section_corner> &Corners) {
		auto const half{island_half(Island, Station)};
		auto const edge{m_piece.meeting(Station) + half};
		Corners = {{edge, 0.0, 0.f}, {edge, m_piece.kerbheight, top}, {edge - std::min(static_cast<double>(m_road.kerbwidth), half), m_piece.kerbheight, inner}};
	});
	sweep(kerbs, m_piece.axis, Island.stations, m_piece.texturelength, [this, &Island, top, inner](double const Station, std::vector<section_corner> &Corners) {
		auto const half{island_half(Island, Station)};
		auto const edge{m_piece.meeting(Station) - half};
		Corners = {{edge + std::min(static_cast<double>(m_road.kerbwidth), half), m_piece.kerbheight, inner}, {edge, m_piece.kerbheight, top}, {edge, 0.0, 0.f}};
	});
}

// what's between the kerbs
void piece_geometry::lay_island_top(island_data const &Island, bool const Kerbed)
{
	auto const tile{m_piece.tile_of(m_road.median.material)};
	sweep(vertices(m_road.median.material), m_piece.axis, Island.stations, m_piece.texturelength, [this, &Island, Kerbed, tile](double const Station, std::vector<section_corner> &Corners) {
		auto const centre{m_piece.meeting(Station)};
		auto const reach{island_half(Island, Station)};
		auto const inset{Kerbed ? std::min(static_cast<double>(m_road.kerbwidth), reach) : 0.0};
		Corners.clear();
		if (false == Kerbed)
		{
			// without kerbs of their own material the sides of the island are covered with what its top is
			Corners.emplace_back(centre + reach, 0.0, 0.f);
		}
		Corners.emplace_back(centre + reach - inset, m_piece.kerbheight, static_cast<float>(m_piece.kerbheight / tile));
		Corners.emplace_back(centre - reach + inset, m_piece.kerbheight, static_cast<float>((m_piece.kerbheight + 2.0 * reach) / tile));
		if (false == Kerbed)
		{
			Corners.emplace_back(centre - reach, 0.0, static_cast<float>((2.0 * m_piece.kerbheight + 2.0 * reach) / tile));
		}
	});
}

// an end which isn't rounded gets a face, so the island isn't hollow where the next piece has none
void piece_geometry::close_island(island_data const &Island, std::string const &Material)
{
	auto const tile{m_piece.tile_of(Material)};
	for (std::size_t end = 0; end < 2; ++end)
	{
		auto const station{end == 0 ? 0.0 : m_piece.length};
		auto const reach{island_half(Island, station)};
		if (Island.nose[end] > 0.0 || reach < 0.025)
		{
			continue;
		}
		auto const centre{m_piece.meeting(station)};
		std::vector<section_corner> const face{{centre + reach, 0.0, 0.f}, {centre + reach, m_piece.kerbheight, 0.f}, {centre - reach, m_piece.kerbheight, 0.f}, {centre - reach, 0.0, 0.f}};
		cap(vertices(Material), m_piece.axis.at(station), face, end == 1, tile);
	}
}

void piece_geometry::lay_island()
{
	if (false == m_piece.divided || m_road.median.type != road_node::median_type::island || false == (m_piece.length > 0.0))
	{
		return;
	}
	auto const kerbed{usable_material(m_road.kerbmaterial)};
	auto const covered{usable_material(m_road.median.material)};
	auto const island{plan_island()};
	if (kerbed)
	{
		lay_island_kerbs(island);
	}
	if (covered)
	{
		lay_island_top(island, kerbed);
	}
	if (kerbed || covered)
	{
		close_island(island, covered ? m_road.median.material : m_road.kerbmaterial);
	}
}

// a profile laid along the edge of the surface. it's given from that edge outwards, as distances from it
void piece_geometry::lay_along(side_line const &Line, std::string const &Material, std::vector<profile_point> Profile, stretch_list const &Stretches)
{
	auto const edge{Line.side == 0 ? anchor_left : anchor_right};
	for (auto &point : Profile)
	{
		point.offset = (m_piece.changing ? 0.0 : Line.direction * m_piece.halfwidth);
		point.anchor = (m_piece.changing ? edge : anchor_axis);
		point.spread = (m_piece.divided ? Line.direction * 0.5 : 0.0);
		point.shift *= Line.direction;
		point.grow *= Line.direction;
		point.bay = Line.direction;
	}
	if (Line.side == 0)
	{
		// the loft takes the corners left to right
		std::ranges::reverse(Profile);
	}
	for (auto const &[from, to] : Stretches)
	{
		loft(vertices(Material), m_piece.ground(), Profile, from, to, m_piece.finer(m_piece.step));
	}
}

void piece_geometry::lay_along(side_line const &Line, std::string const &Material, std::vector<profile_point> const &Profile)
{
	lay_along(Line, Material, Profile, {{0.0, m_piece.length}});
}

// faces closing what's raised over the surface at both ends of the piece, so it isn't hollow where the next piece has none.
// From, To: distances from the edge of the surface
void piece_geometry::close_side(side_line const &Line, std::string const &Material, double const From, double const To)
{
	auto const tile{m_piece.tile_of(Material)};
	for (int end = 0; end < 2; ++end)
	{
		auto const station{end == 0 ? 0.0 : m_piece.length};
		auto const rim{Line.direction * (0.5 * m_road.width(end) * m_road.taper[end] + (m_piece.divided ? 0.5 * m_road.median.width[end] : 0.0) + road_busbay::push(m_piece.busbays, Line.side == 0, station))};
		auto const inner{rim + Line.direction * From};
		auto const outer{rim + Line.direction * To};
		cap(vertices(Material), m_piece.axis.at(station), {{inner, 0.0, 0.f}, {inner, m_piece.kerbheight, 0.f}, {outer, m_piece.kerbheight, 0.f}, {outer, 0.0, 0.f}}, end == 1, tile);
	}
}

void piece_geometry::lay_kerb(side_line &Line)
{
	auto const tile{m_piece.tile_of(m_road.kerbmaterial)};
	double const width{m_road.kerbwidth};
	close_side(Line, m_road.kerbmaterial, 0.0, width);
	std::vector<profile_point> kerb{{0.0, 0.0, 0.f, 0.0}, {0.0, m_piece.kerbheight, static_cast<float>(m_piece.kerbheight / tile), 0.0}, {0.0, m_piece.kerbheight, static_cast<float>((m_piece.kerbheight + width) / tile), width}};
	if (false == Line.sided || m_road.sides[Line.side].type != road_node::side_type::sidewalk)
	{
		// with nothing raised behind it the kerb has a back
		kerb.emplace_back(0.0, 0.0, static_cast<float>((2.0 * m_piece.kerbheight + width) / tile), width);
	}
	lay_along(Line, m_road.kerbmaterial, kerb);
	Line.reach = width;
}

void piece_geometry::lay_shoulder(side_line &Line)
{
	auto const &data{m_road.sides[Line.side]};
	// the image is laid out like the one of the legacy roads: the edge of the surface on its right, the bank on its left half
	std::vector<profile_point> profile{{0.0, 0.0, 1.f, Line.reach}, {0.0, 0.0, 0.5f, Line.reach + data.width}};
	Line.reach += data.width;
	auto const &bank{m_road.banks[Line.side]};
	glm::dvec2 const start{bank.set ? bank.width[0] : m_road.slope.x, bank.set ? bank.drop[0] : m_road.slope.y};
	if (glm::dvec2 const end{bank.set ? bank.width[1] : m_road.slope.x, bank.set ? bank.drop[1] : m_road.slope.y}; start.x > 0.0 || end.x > 0.0)
	{
		// a bridge has no bank along it, the shoulder goes on without one; with no bridges there are no such stretches
		lay_along(Line, data.material, profile, road_bridge::stretches(m_road.bridges, m_piece.length, true));
		profile.emplace_back(0.0, -start.y, 0.f, Line.reach + start.x, 0.0, end.x - start.x, start.y - end.y);
		lay_along(Line, data.material, profile, road_bridge::stretches(m_road.bridges, m_piece.length, false));
	}
	else
	{
		lay_along(Line, data.material, profile);
	}
}

void piece_geometry::lay_sidewalk(side_line &Line)
{
	auto const &data{m_road.sides[Line.side]};
	// the image starts at the foot of the kerb, and is laid out in its own proportions
	auto const tile{m_piece.tile_of(data.material)};
	std::vector<profile_point> profile;
	if (false == Line.kerbed)
	{
		profile.emplace_back(0.0, 0.0, 0.f, 0.0);
	}
	profile.emplace_back(0.0, m_piece.kerbheight, static_cast<float>(m_piece.kerbheight / tile), Line.reach);
	profile.emplace_back(0.0, m_piece.kerbheight, static_cast<float>((m_piece.kerbheight + data.width) / tile), Line.reach + data.width);
	lay_along(Line, data.material, profile);
	close_side(Line, data.material, Line.reach, Line.reach + data.width);
	Line.reach += data.width;
	Line.level = m_piece.kerbheight;
}

// a bank next to something other than a shoulder is covered with a material of its own
void piece_geometry::lay_bank(side_line const &Line)
{
	auto const &bank{m_road.banks[Line.side]};
	if (Line.sided && m_road.sides[Line.side].type == road_node::side_type::shoulder)
	{
		return;
	}
	if (false == bank.set || false == usable_material(m_road.bankmaterial) || false == (bank.width[0] > 0.f || bank.width[1] > 0.f))
	{
		return;
	}
	auto const tile{m_piece.tile_of(m_road.bankmaterial)};
	profile_point foot{0.0, Line.level - bank.drop[0], static_cast<float>(std::max(bank.width[0], bank.width[1]) / tile), Line.reach + bank.width[0]};
	foot.grow = static_cast<double>(bank.width[1]) - bank.width[0];
	foot.sink = static_cast<double>(bank.drop[0]) - bank.drop[1];
	auto const first{vertices(m_road.bankmaterial).size()};
	lay_along(Line, m_road.bankmaterial, {{0.0, Line.level, 0.f, Line.reach}, foot}, road_bridge::stretches(m_road.bridges, m_piece.length, false));
	if (m_road.rough > 0.f)
	{
		// the profile is turned round on the left, so it goes left to right
		keep_foot(vertices(m_road.bankmaterial), first, Line.side == 0 ? 0 : 1, m_road);
	}
}

void piece_geometry::lay_side(std::size_t const Side)
{
	auto const &data{m_road.sides[Side]};
	auto const sided{data.type != road_node::side_type::none && data.width > 0.f && usable_material(data.material)};
	side_line line{Side, Side == 0 ? 1.0 : -1.0, sided, m_road.kerbs[Side] && usable_material(m_road.kerbmaterial)};
	if (line.kerbed)
	{
		lay_kerb(line);
	}
	if (sided && data.type == road_node::side_type::shoulder)
	{
		lay_shoulder(line);
	}
	else if (sided)
	{
		lay_sidewalk(line);
	}
	lay_bank(line);
}

void piece_geometry::paint()
{
	if (m_road.markings == road_node::marking_colour::none)
	{
		return;
	}
	lighting_data colour;
	colour.diffuse = (m_road.markings == road_node::marking_colour::white ? glm::vec4{0.92f, 0.92f, 0.92f, 1.f} : glm::vec4{0.95f, 0.5f, 0.08f, 1.f});
	colour.ambient = colour.diffuse;
	piece_markings const markings{m_piece, vertices("colored", colour)};
	markings.paint_edges();
	markings.paint_lanes();
	if (m_piece.divided && m_road.median.type == road_node::median_type::painted && m_piece.length > 0.0)
	{
		markings.paint_median();
	}
}

void piece_geometry::lift()
{
	if (false == (m_road.rough > 0.f))
	{
		return;
	}
	for (auto &entry : m_batches)
	{
		for (auto &vertex : entry.vertices)
		{
			rough_move(m_road, vertex.position, 1.0);
		}
	}
}

std::vector<std::vector<world_vertex> *> piece_geometry::triangles()
{
	std::vector<std::vector<world_vertex> *> result;
	for (auto &entry : m_batches)
	{
		result.push_back(&entry.vertices);
	}
	return result;
}

void piece_geometry::add_to_surface(std::vector<world_vertex> const &Vertices)
{
	auto &surface{vertices(m_road.surface)};
	surface.insert(surface.end(), Vertices.begin(), Vertices.end());
}

void piece_geometry::build_bridges()
{
	for (auto const &bridge : m_road.bridges)
	{
		road_bridge::mesh mesh;
		road_bridge::build(bridge_shape(m_node, m_piece.axis, bridge, m_piece.busbays), mesh);
		auto const plain{false == usable_material(bridge.material)};
		auto &concrete{vertices(plain ? std::string{"colored"} : bridge.material, plain ? bridge_paint({0.55f, 0.54f, 0.51f}) : lighting_data{})};
		concrete.insert(concrete.end(), mesh.concrete.begin(), mesh.concrete.end());
		auto &steel{vertices("colored", bridge_paint({0.25f, 0.3f, 0.32f}))};
		steel.insert(steel.end(), mesh.steel.begin(), mesh.steel.end());
	}
}

void piece_geometry::build_barriers()
{
	for (auto const &barrier : m_road.barriers)
	{
		// a barrier in the middle is kept, not drawn yet; the panel says so
		if (barrier.where == road_barrier::side::middle)
		{
			continue;
		}
		road_barrier::mesh mesh;
		for (auto const &part : barrier_parts(barrier_shape(m_node, m_piece.axis, barrier), barrier, m_piece.busbays))
		{
			road_barrier::build(part, mesh);
		}
		auto const plain{false == usable_material(barrier.material)};
		auto &target{vertices(plain ? std::string{"colored"} : barrier.material, plain ? barrier_paint() : lighting_data{})};
		target.insert(target.end(), mesh.rail.begin(), mesh.rail.end());
		target.insert(target.end(), mesh.posts.begin(), mesh.posts.end());
	}
}

std::vector<scene::shape_node> piece_geometry::shapes()
{
	std::vector<scene::shape_node> result;
	for (auto &entry : m_batches)
	{
		road_crossing::weld(entry.vertices);
		if (entry.vertices.empty())
		{
			continue;
		}
		scene::shape_node shape;
		shape.make_terrain(GfxRenderer->Fetch_Material(entry.material), std::move(entry.vertices), glm::dvec3{0.0});
		shape.lighting(entry.lighting);
		result.emplace_back(std::move(shape));
	}
	return result;
}

} // namespace

// generates geometry of the surface, the sides and the markings, of the bridges and of the barriers
std::vector<scene::shape_node> road_node::create_shapes()
{
	piece_geometry geometry{*this};
	geometry.lay_surface();
	geometry.lay_island();
	geometry.lay_side(0);
	geometry.lay_side(1);
	geometry.paint();
	geometry.lift();
	// a level crossing: the piece cut along the rails and under the panels
	if (auto const added{cut_crossing(geometry.triangles())}; m_state.surface != "none" && false == added.empty())
	{
		// the grooves and the strips beside the rails in the look of the surface
		geometry.add_to_surface(added);
	}
	// bridges under the road
	geometry.build_bridges();
	// safety barriers. these come last, so whatever is done to the road as a whole leaves them straight
	geometry.build_barriers();
	return geometry.shapes();
}

namespace
{

// banks holding geometry put in the scene by the owned shapes
std::unordered_set<std::uint32_t> &owned_banks()
{
	static std::unordered_set<std::uint32_t> banks;
	return banks;
}

double const junction_reach{0.25}; // an end of a road this close to an arm is attached to it
double const junction_fit{0.05}; // a lane has to end this close to where the junction expects it
int const corner_steps{6}; // pieces a rounded corner is made of
double const stopline_width{0.5};
double const stopline_inset{0.2}; // distance of a stop line from the end of its road
double const gate_period{0.2}; // seconds between looks at the traffic around a junction
double const gate_reach{120.0}; // how far back along the lanes leading to a junction the vehicles are looked for
double const light_reach{250.0}; // the same with traffic lights: a vehicle at 90 km/h needs that much to stop
double const gate_gap{6.0}; // a vehicle this many seconds from a junction starts to matter to the others, and is told about them
double const gate_zone{15.0}; // and so does one this close, however slow it goes
double const gate_commit{8.0}; // a vehicle let through this close to the junction is on its way, the others wait for it
double const line_reach{6.0}; // [m] a vehicle standing this close to the end of the lane stands at the line, first to go
double const sign_stop{1.0}; // seconds a vehicle stands at the stop sign before it drives on
double const gate_patience{6.0}; // seconds a vehicle let through can stand still before the others stop waiting for it
double const way_clearance{2.2}; // ways through a junction which pass this close to each other can't be taken at the same time

double const crosswalk_inset{1.0}; // distance of a pedestrian crossing from the end of its road, which leaves room for a stop line

// corner of the cross-section of what lines the edge of a junction
struct edge_point
{
	double offset; // distance from the edge of the surface
	double height;
	float texture;
	double grow{0.0}; // what the offset changes by along the edge, evenly
	double sink{0.0}; // what the height changes by along the edge, evenly
};

// something which lines the edge of a junction: a kerb, a shoulder with its bank, a sidewalk, a bank
struct edge_lining
{
	std::string material;
	std::vector<edge_point> profile;
};

// width and drop of the slope behind a shoulder at one of the ends of the edge: 0 for its start, 1 for its end
glm::dvec2 bank_edge(junction_node::state const &state, road_node::bank_data const &bank, std::size_t const end)
{
	return glm::dvec2{bank.set ? bank.width[end] : state.slope.x, bank.set ? bank.drop[end] : state.slope.y};
}

// what the edge of a junction is lined with, from the edge outwards. Bank: slope leading to the ground from that edge
std::vector<edge_lining> edge_linings(junction_node::state const &State, road_node::bank_data const &Bank)
{
	std::vector<edge_lining> linings;
	auto const usable = [](std::string_view const Material) { return false == Material.empty() && Material != "none"; };
	auto const &side{State.side};
	auto const sided{side.type != road_node::side_type::none && side.width > 0.f && usable(side.material)};
	auto const kerbed{State.kerbs && usable(State.kerbmaterial)};
	double const height{State.kerbheight};
	double reach{0.0}; // how far from the edge of the surface the next thing starts
	double level{0.0}; // and how high
	if (kerbed)
	{
		auto const tile{static_cast<double>(texture_ratio(State.kerbmaterial)) * State.texturelength};
		double const width{State.kerbwidth};
		edge_lining kerb;
		kerb.material = State.kerbmaterial;
		kerb.profile = {{0.0, 0.0, 0.f}, {0.0, height, static_cast<float>(height / tile)}, {width, height, static_cast<float>((height + width) / tile)}};
		if (false == sided || side.type != road_node::side_type::sidewalk)
		{
			// with nothing raised behind it the kerb has a back
			kerb.profile.emplace_back( width, 0.0, static_cast<float>((2.0 * height + width) / tile) );
		}
		linings.emplace_back(kerb);
		reach = width;
	}
	if (sided && side.type == road_node::side_type::shoulder)
	{
		edge_lining shoulder;
		shoulder.material = side.material;
		shoulder.profile = {{reach, 0.0, 1.f}, {reach + side.width, 0.0, 0.5f}};
		reach += side.width;
		auto const start{bank_edge(State, Bank, 0)};
		if (auto const end{bank_edge(State, Bank, 1)}; start.x > 0.0 || end.x > 0.0)
		{
			shoulder.profile.emplace_back( reach + start.x, -start.y, 0.f, end.x - start.x, start.y - end.y );
		}
		linings.emplace_back(shoulder);
	}
	else if (sided)
	{
		auto const tile{static_cast<double>(texture_ratio(side.material)) * State.texturelength};
		edge_lining sidewalk;
		sidewalk.material = side.material;
		if (false == kerbed)
		{
			sidewalk.profile.emplace_back( 0.0, 0.0, 0.f );
		}
		sidewalk.profile.emplace_back( reach, height, static_cast<float>(height / tile) );
		sidewalk.profile.emplace_back( reach + side.width, height, static_cast<float>((height + side.width) / tile) );
		linings.emplace_back(sidewalk);
		reach += side.width;
		level = height;
	}
	// a bank next to something other than a shoulder is covered with a material of its own
	if ((false == sided || side.type != road_node::side_type::shoulder) && Bank.set && usable(State.bankmaterial) && (Bank.width[0] > 0.f || Bank.width[1] > 0.f))
	{
		auto const tile{static_cast<double>(texture_ratio(State.bankmaterial)) * State.texturelength};
		edge_lining bank;
		bank.material = State.bankmaterial;
		bank.profile = {{reach, level, 0.f}, {reach + Bank.width[0], level - Bank.drop[0], static_cast<float>(std::max(Bank.width[0], Bank.width[1]) / tile)}};
		bank.profile.back().grow = static_cast<double>(Bank.width[1]) - Bank.width[0];
		bank.profile.back().sink = static_cast<double>(Bank.drop[0]) - Bank.drop[1];
		linings.emplace_back(bank);
	}
	return linings;
}

// direction on the ground, seen from above in the plan of the scenery, as a vector in space lying level at the point. the directions
// of the arms of a junction are read in the axes of the scenery, which on a curved body are those of the plan but for a turn of the
// second order in the distance from the zero of the scenery, a hundred-thousandth of a radian at 50 km
glm::dvec3 flat(glm::dvec2 const &Direction, glm::dvec3 const &At)
{
	return world_geometry::plan_level(At, Direction);
}

// the point moved along the vertical to be as high as the other one: given the y of the other one on the plane
void level_with(glm::dvec3 &Point, glm::dvec3 const &Other)
{
	if (false == world_geometry::current_body().curved())
	{
		Point.y = Other.y;
		return;
	}
	world_geometry::raise(Point, world_geometry::rise_at(Point, Other - Point));
}

// direction to the left of the provided one, on the ground
glm::dvec2 left_of(glm::dvec2 const &Direction)
{
	return glm::dvec2{Direction.y, -Direction.x};
}

// angle of the turn from one direction to another, positive to the left
double turn_angle(glm::dvec2 const &From, glm::dvec2 const &To)
{
	return std::atan2(glm::dot(To, left_of(From)), glm::dot(To, From));
}

// slope a lane has at one of its ends, in the direction of travel
double lane_grade(TTrack const &Lane, bool const Atend)
{
	if (Lane.m_paths.empty())
	{
		return 0.0;
	}
	auto const &path{Lane.m_paths.front()};
	auto const &control{path.points[Atend ? segment_data::point::control2 : segment_data::point::control1]};
	auto const outwards{Atend ? -control : control};
	auto const direction{control != glm::dvec3{0.0} ? outwards : path.points[segment_data::point::end] - path.points[segment_data::point::start]};
	// along the vertical at the end, which is the y of the world on the plane only
	auto const &at{path.points[Atend ? segment_data::point::end : segment_data::point::start]};
	auto const run{glm::length(world_geometry::level_vector(at, direction))};
	return run > 1e-6 ? world_geometry::rise_at(at, direction) / run : 0.0;
}

// what a driver calls the way of a fork which leads to specified lane: the number of the path of the crossroads it's on,
// negative if it's taken against the path. 0 if the fork doesn't lead to the lane
int fork_code(TTrack const &Fork, TTrack const *Lane)
{
	if (Fork.SwitchExtension == nullptr || Lane == nullptr)
	{
		return 0;
	}
	auto const &extension{*Fork.SwitchExtension};
	if (extension.pNexts[0] == Lane)
	{
		return 1;
	}
	if (extension.pNexts[1] != nullptr)
	{
		// three ways out
		if (extension.pNexts[1] == Lane)
		{
			return 5;
		}
		return extension.pPrevs[1] == Lane ? -4 : 0;
	}
	return extension.pPrevs[1] == Lane ? -2 : 0;
}

// how the image of the surface of a junction goes when no texangle lays it over the world: the way it goes on the road
// through the junction, carried on from where that road ends
struct surface_grain
{
	glm::dvec3 origin{0.0}; // a point of the axis of the road
	glm::dvec2 along{0.0, 1.0}; // the way the image goes along, seen from above
	double station{0.0}; // how far along the road the origin is
};

// the arm the image of a junction follows: of the two arms which come nearest to being one road going straight through,
// the pair with the right of way first; where no two arms are like that, the widest one
std::size_t grain_arm(junction_node::state const &State)
{
	auto const &arms{State.arms};
	std::size_t best{0};
	auto bestscore{0.0};
	for (std::size_t first = 0; first < arms.size(); ++first)
	{
		for (auto second = first + 1; second < arms.size(); ++second)
		{
			auto const straight{-glm::dot(arms[first].direction, arms[second].direction)};
			if (straight < 0.5)
			{
				continue; // the road would turn too much to be one going through
			}
			auto const bothmain{arms[first].priority == junction_node::right_of_way::priority && arms[second].priority == junction_node::right_of_way::priority};
			if (auto const score{straight + (bothmain ? 1.0 : 0.0)}; score > bestscore)
			{
				bestscore = score;
				best = first;
			}
		}
	}
	if (bestscore > 0.0)
	{
		return best;
	}
	for (std::size_t arm = 1; arm < arms.size(); ++arm)
	{
		if (State.arm_width(arm) > State.arm_width(best))
		{
			best = arm;
		}
	}
	return best;
}

// the image of a junction goes the way it goes on the road of its main arm, so the ruts and the slabs of that road carry on
// across the junction rather than turn there, and the road meets the junction without a step in the image
surface_grain junction_grain(junction_node::state const &State)
{
	surface_grain grain;
	if (State.arms.empty())
	{
		return grain;
	}
	auto const &arm{State.arms[grain_arm(State)]};
	grain.origin = arm.position;
	// with no road there the image goes into the junction from the arm
	grain.along = -arm.direction;
	for (auto const *road : simulation::Roads.sequence())
	{
		if (road == nullptr || road->m_editorremoved)
		{
			continue;
		}
		auto const &layout{road->definition()};
		// the image carries on from the road only where the road lays it the way the junction does: along itself, with the same
		// material and the same length of the image; otherwise it goes into the junction from the arm, as with no road
		if (auto const meets{glm::distance(layout.axis.points[segment_data::point::end], arm.position) <= junction_reach || glm::distance(layout.axis.points[segment_data::point::start], arm.position) <= junction_reach};
		    meets && (layout.textureangle.has_value() || layout.texturelength != State.texturelength || layout.surface != State.surface))
		{
			return grain;
		}
		if (glm::distance(layout.axis.points[segment_data::point::end], arm.position) <= junction_reach)
		{
			// the road comes into the junction, its stations grow on into it
			grain.station = layout.length();
			return grain;
		}
		if (glm::distance(layout.axis.points[segment_data::point::start], arm.position) <= junction_reach)
		{
			// the road leaves the junction, its stations grow away from it
			grain.along = arm.direction;
			return grain;
		}
	}
	return grain;
}

} // namespace

// puts provided shapes in the section of the scene holding specified point
void owned_shapes::show(std::vector<scene::shape_node> Shapes, glm::dvec3 const &Location)
{
	if (m_section != nullptr || Shapes.empty() || simulation::Region == nullptr || false == simulation::Region->point_inside(Location))
	{
		return;
	}
	auto &section{simulation::Region->section(Location)};
	// the rest of the section has to be built by now, or it'd count our shapes as waiting for it too
	section.create_geometry();
	if (m_bank.bank == 0 && m_bank.chunk == 0)
	{
		m_bank = GfxRenderer->Create_Bank();
		owned_banks().emplace(m_bank.bank);
	}
	for (auto &shape : Shapes)
	{
		// shapes held by a section are drawn relative to its centre
		shape.origin(section.m_area.center);
		auto const centre{shape.data().area.center};
		auto const radius{shape.radius()};
		shape.create_geometry(m_bank);
		m_geometry.emplace_back(shape.data().geometry);
		section.m_shapes.emplace_back(std::move(shape));
		// the section may need to reach further to keep the shape from being culled at its edges
		section.m_area.radius = std::max(section.m_area.radius, static_cast<float>(glm::length(section.m_area.center - centre) + radius));
	}
	m_section = &section;
}

// takes the shapes back
void owned_shapes::hide()
{
	if (m_section == nullptr)
	{
		return;
	}
	// our shapes are told from the others by their geometry
	auto &shapes{m_section->m_shapes};
	std::erase_if(shapes,
	                            [this](scene::shape_node const &Shape) {
		                            auto const handle{Shape.data().geometry};
		                            return std::ranges::any_of(m_geometry, [&handle](gfx::geometry_handle const &Own) { return Own.bank == handle.bank && Own.chunk == handle.chunk; });
	                            });
	// the renderer gives up only the buffers of a bank not drawn for a while, never its chunks: left there, they'd pile up in the bank,
	// and go to the gpu again with each show(). the chunks are emptied one by one first, as the renderer keeps their bounds by the handles
	for (auto const &geometry : m_geometry)
	{
		GfxRenderer->Erase(geometry);
	}
	GfxRenderer->ClearBank(m_bank);
	m_geometry.clear();
	m_section = nullptr;
}

// true if specified geometry was put in the scene by any object of this class
bool owned_shapes::owns(gfx::geometry_handle const &Geometry)
{
	return Geometry.bank != 0 && owned_banks().contains(Geometry.bank);
}

// puts geometry of the road in the scene as shapes of its own, which can be taken back
void road_node::show()
{
	if (m_merged || m_shapes.shown())
	{
		return;
	}
	m_shapes.show(create_shapes(), location());
}

// takes back geometry put in the scene by show()
void road_node::hide()
{
	m_shapes.hide();
}

// brings the content to a usable form
void junction_node::state::normalize()
{
	for (auto &arm : arms)
	{
		arm.incoming = std::clamp(arm.incoming, 0, 8);
		arm.outgoing = std::clamp(arm.outgoing, 0, 8);
		arm.width = std::max(1.f, arm.width);
		arm.median = (arm.incoming > 0 && arm.outgoing > 0 ? std::clamp(arm.median, 0.f, 100.f) : 0.f);
		arm.crosswalk = std::clamp(arm.crosswalk, 0.f, 20.f);
		for (int end = 0; end < 2; ++end)
		{
			arm.bank.width[end] = std::clamp(arm.bank.width[end], 0.f, 100.f);
			arm.bank.drop[end] = std::clamp(arm.bank.drop[end], -100.f, 100.f);
		}
		arm.direction = (glm::length(arm.direction) > 1e-6 ? glm::normalize(arm.direction) : glm::dvec2{0.0, 1.0});
		if (arm.turns.size() > static_cast<std::size_t>(arm.incoming))
		{
			arm.turns.resize(static_cast<std::size_t>(arm.incoming));
		}
		for (auto &turns : arm.turns)
		{
			turns &= (turn_left | turn_straight | turn_right);
		}
	}
	green = std::clamp(green, junction_signals::shortestGreen, junction_signals::longestGreen);
	side.width = std::max(0.f, side.width);
	kerbheight = std::max(0.f, kerbheight);
	kerbwidth = std::clamp(kerbwidth, 0.05f, 2.f);
	if (kerbmaterial.empty())
	{
		kerbmaterial = "none";
	}
	if (bankmaterial.empty())
	{
		bankmaterial = "none";
	}
	if (medianmaterial.empty())
	{
		medianmaterial = "none";
	}
	slope = glm::max(slope, glm::vec2{0.f});
	if (texturelength < 0.01f)
	{
		texturelength = 4.f;
	}
	if (surface.empty())
	{
		surface = "none";
	}
	static std::array<std::string, 7> const environments{"flat", "mountains", "mountain", "canyon", "tunnel", "bridge", "bank"};
	if (std::ranges::find(environments, environment) == environments.end())
	{
		environment = "flat";
	}
}

// width of the road at specified arm
double junction_node::state::arm_width(std::size_t const Arm) const
{
	return Arm < arms.size() ? static_cast<double>(arms[Arm].incoming + arms[Arm].outgoing) * arms[Arm].width + arms[Arm].median : 0.0;
}

// whether there are at least two ways out of the junction from the arm and one of them is to the left. goes by the lanes
// the arms are to have, attached to a road or not
bool junction_node::state::has_left_exit(std::size_t const Arm) const
{
	std::vector<double> turns;
	for (std::size_t other = 0; other < arms.size(); ++other)
	{
		if (other != Arm && arms[other].outgoing > 0)
		{
			turns.emplace_back(turn_angle(-arms[Arm].direction, arms[other].direction));
		}
	}
	std::ranges::sort(turns, std::ranges::greater{});
	return turns.size() > 1 && std::ranges::count(junction_ways::KindsOf(turns), junction_ways::Kind::left) > 0;
}

// whether the scenery has the lane, counted from the middle of the road, starting with 1, only for turning left
bool junction_node::state::left_only(std::size_t const Arm, int const Lane) const
{
	auto const &turns{arms[Arm].turns};
	return Lane >= 1 && static_cast<std::size_t>(Lane) <= turns.size() && turns[Lane - 1] == turn_left && has_left_exit(Arm);
}

// where a lane of an arm meets the junction; the lanes of each kind are counted from the middle of the road, starting with 1
glm::dvec3 junction_node::state::lane_point(std::size_t const Arm, bool const Incoming, int const Lane) const
{
	auto const &arm{arms[Arm]};
	// seen from the junction the traffic coming in is on the left side of the road, and the one going out on the right
	auto const divide{0.5 * arm_width(Arm) - static_cast<double>(arm.incoming) * arm.width};
	// what keeps the two directions apart lies past the lanes coming in
	auto const offset{Incoming ? divide + (Lane - 0.5) * arm.width : divide - arm.median - (Lane - 0.5) * arm.width};
	return arm.position + flat(left_of(arm.direction), arm.position) * offset;
}

// arms in the order they're met going around the junction
std::vector<std::size_t> junction_node::state::arm_order() const
{
	std::vector<std::size_t> order(arms.size());
	for (std::size_t idx = 0; idx < order.size(); ++idx)
	{
		order[idx] = idx;
	}
	// the order goes from the z axis towards the x axis, which makes triangles spanned from the centre face up
	std::ranges::sort(order, [this](std::size_t const Left, std::size_t const Right) { return std::atan2(arms[Left].direction.x, arms[Left].direction.y) < std::atan2(arms[Right].direction.x, arms[Right].direction.y); });
	return order;
}

// edge of the surface: ends of the arms joined with rounded corners, going around the junction
std::vector<glm::dvec3> junction_node::state::outline(std::vector<std::vector<glm::dvec3>> *Corners) const
{
	std::vector<glm::dvec3> points;
	auto const order{arm_order()};
	for (std::size_t idx = 0; idx < order.size(); ++idx)
	{
		auto const &arm{arms[order[idx]]};
		auto const &next{arms[order[(idx + 1) % order.size()]]};
		auto const halfwidth{0.5 * arm_width(order[idx])};
		auto const nexthalfwidth{0.5 * arm_width(order[(idx + 1) % order.size()])};
		// the end of the arm, then the corner leading to the next one
		auto const left{arm.position + flat(left_of(arm.direction), arm.position) * halfwidth};
		auto const nextright{next.position - flat(left_of(next.direction), next.position) * nexthalfwidth};
		points.emplace_back(arm.position - flat(left_of(arm.direction), arm.position) * halfwidth);
		points.emplace_back(left);
		// the corner is bent towards the point where the edges of both roads would meet, if there's a reasonable one
		auto bend{0.5 * (left + nextright)};
		if (auto const cross{arm.direction.x * next.direction.y - arm.direction.y * next.direction.x}; std::abs(cross) > 0.05)
		{
			// both edges carry on past the ends of their arms (against the directions of the arms, so with a minus), by t and by s, to the point where they meet
			auto const delta{world_geometry::plan_xz(nextright) - world_geometry::plan_xz(left)};
			auto const t{-(delta.x * next.direction.y - delta.y * next.direction.x) / cross};
			auto const s{-(delta.x * arm.direction.y - delta.y * arm.direction.x) / cross};
			if (t > 0.0 && s > 0.0 && t < 100.0 && s < 100.0)
			{
				bend = left - flat(arm.direction, left) * t;
				// as high as the middle of the two ends
				level_with(bend, 0.5 * (left + nextright));
			}
		}
		std::vector<glm::dvec3> corner{left};
		for (int step = 1; step < corner_steps; ++step)
		{
			auto const t{static_cast<double>(step) / corner_steps};
			auto const point{(1.0 - t) * (1.0 - t) * left + 2.0 * (1.0 - t) * t * bend + t * t * nextright};
			points.emplace_back(point);
			corner.emplace_back(point);
		}
		corner.emplace_back(nextright);
		if (Corners != nullptr)
		{
			Corners->emplace_back(std::move(corner));
		}
	}
	return points;
}

junction_node::junction_node(scene::node_data const &Nodedata) : basic_node(Nodedata) {}


// restores content of the node from provided input stream; reads up to and including the closing 'endjunction'
namespace
{

// a number of an entry of a node which the game reads as a double (singleAt() and the others are with the road above)
double realAt(node_entries::Entry const &Entry, std::size_t const Place)
{
	return std::get<double>(Entry.values[Place]);
}

} // namespace

// what's said about the arms of a junction may come ahead of them, so it waits until all is read
struct junction_node::pending_data
{
	std::vector<int> stoplines;
	std::vector<std::pair<int, std::string>> priorities;
	std::vector<std::pair<int, float>> medians;
	std::vector<std::pair<int, float>> crosswalks;
	std::vector<std::pair<int, road_node::bank_data>> banks;
	struct turn_property
	{
		int arm;
		int lane;
		std::string ways;
	};
	std::vector<turn_property> turns;
};

namespace
{

// the side of the corners: side <none|shoulder|sidewalk> <width> <material>
void read_side(junction_node::state &State, node_entries::Entry const &Entry, std::string const &Label)
{
	auto const &type{wordAt(Entry, 0)};
	State.side.width = singleAt(Entry, 1);
	State.side.material = fileAt(Entry, 2);
	State.side.type = sideTypeOf(type);
	if (type != "shoulder" && type != "sidewalk" && type != "none")
	{
		ErrorLog("Bad junction: unknown kind of side \"" + type + "\" defined for " + Label);
	}
}

// what keeps the directions of the roads apart: median <gap|painted|island> <material>
void read_median(junction_node::state &State, node_entries::Entry const &Entry, std::string const &Label)
{
	auto const &type{wordAt(Entry, 0)};
	State.median = medianTypeOf(type);
	if (type != "gap" && type != "island" && type != "painted")
	{
		ErrorLog("Bad junction: unknown kind of median \"" + type + "\" defined for " + Label);
	}
	State.medianmaterial = fileAt(Entry, 1);
}

// the arm the scenery means by its number, counted from 1; none where the junction has no such one, which is told in the log.
// Purpose: what the arm was needed for
junction_node::arm_data *arm_numbered(junction_node::state &State, int const Number, std::string const &Label, std::string_view const Purpose)
{
	if (Number < 1 || Number > static_cast<int>(State.arms.size()))
	{
		ErrorLog(std::format("Bad junction: {} has no arm {} to {}", Label, Number, Purpose));
		return nullptr;
	}
	return &State.arms[Number - 1];
}

// who goes first at an arm. Rule: none, main, yield or stop
void set_priority(junction_node::state &State, int const Number, std::string const &Rule, std::string const &Label)
{
	auto *arm{arm_numbered(State, Number, Label, "set the right of way for")};
	if (arm == nullptr)
	{
		return;
	}
	arm->priority = rightOfWayOf(Rule);
	if (Rule != "main" && Rule != "yield" && Rule != "stop" && Rule != "none")
	{
		ErrorLog("Bad junction: unknown right of way \"" + Rule + "\" defined for " + Label);
	}
}

// the ways the traffic of a lane leading in may take. Ways: letters out of l, s, r
void set_turns(junction_node::state &State, int const Arm, int const Lane, std::string_view const Ways, std::string const &Label)
{
	if (Arm < 1 || Arm > static_cast<int>(State.arms.size()) || Lane < 1 || Lane > State.arms[Arm - 1].incoming)
	{
		ErrorLog(std::format("Bad junction: {} has no lane {} leading in at arm {}", Label, Lane, Arm));
		return;
	}
	auto &lanes{State.arms[Arm - 1].turns};
	lanes.resize(std::max(lanes.size(), static_cast<std::size_t>(Lane)), 0);
	auto const has = [Ways](char const Way) { return Ways.find(Way) != std::string_view::npos; };
	lanes[Lane - 1] = (has('l') ? junction_node::turn_left : 0) | (has('s') ? junction_node::turn_straight : 0) | (has('r') ? junction_node::turn_right : 0);
}

} // namespace

// a property which tells of the arms, kept until all is read; false where the entry is none of these
bool junction_node::import_arm_property(node_entries::Entry const &Entry, pending_data &Pending) const
{
	if (auto const &token{Entry.property}; token == "stopline")
	{
		// stopline <number of an arm, counted from 1>
		Pending.stoplines.emplace_back(wholeAt(Entry, 0));
	}
	else if (token == "priority")
	{
		// priority <number of an arm, counted from 1> <none|main|yield|stop>
		Pending.priorities.emplace_back(wholeAt(Entry, 0), wordAt(Entry, 1));
	}
	else if (token == "crosswalk")
	{
		// crosswalk <number of an arm, counted from 1> <length>
		Pending.crosswalks.emplace_back(wholeAt(Entry, 0), singleAt(Entry, 1));
	}
	else if (token == "cornerbank")
	{
		// cornerbank <number of an arm> <width at that road> <drop at that road> <width at the next road> <drop at the next road>
		road_node::bank_data bank;
		bank.set = true;
		bank.width[0] = singleAt(Entry, 1);
		bank.drop[0] = singleAt(Entry, 2);
		bank.width[1] = singleAt(Entry, 3);
		bank.drop[1] = singleAt(Entry, 4);
		Pending.banks.emplace_back(wholeAt(Entry, 0), bank);
	}
	else if (token == "armmedian")
	{
		// armmedian <number of an arm, counted from 1> <width>
		Pending.medians.emplace_back(wholeAt(Entry, 0), singleAt(Entry, 1));
	}
	else if (token == "turns")
	{
		// turns <number of an arm> <lane leading in, counted from the middle of the road> <letters out of l, s, r>
		Pending.turns.emplace_back(wholeAt(Entry, 0), wholeAt(Entry, 1), wordAt(Entry, 2));
	}
	else
	{
		return false;
	}
	return true;
}

// a property of the surface and the corners; false where the entry is none of these
bool junction_node::import_surface_property(node_entries::Entry const &Entry, std::string const &Label)
{
	if (auto const &token{Entry.property}; token == "surface")
	{
		m_state.surface = fileAt(Entry, 0);
	}
	else if (token == "texlength")
	{
		m_state.texturelength = singleAt(Entry, 0);
	}
	else if (token == "texangle")
	{
		// texangle <degrees>: the image of the surface laid flat over the world, turned by that much
		// an angle which isn't a number would make every coordinate of the image one: the image as before
		if (auto const angle{singleAt(Entry, 0)}; std::isfinite(angle))
			m_state.textureangle = angle;
	}
	else if (token == "markings")
	{
		auto const &colour{wordAt(Entry, 0)};
		m_state.markings = markingColourOf(colour);
		if (colour != "white" && colour != "orange" && colour != "none")
		{
			ErrorLog("Bad junction: unknown colour of markings \"" + colour + "\" defined for " + Label);
		}
	}
	else if (token == "side")
	{
		read_side(m_state, Entry, Label);
	}
	else if (token == "kerb")
	{
		m_state.kerbheight = singleAt(Entry, 0);
	}
	else if (token == "slope")
	{
		// slope <width> <drop>
		m_state.slope = glm::vec2{singleAt(Entry, 0), singleAt(Entry, 1)};
	}
	else if (token == "kerbs")
	{
		// kerbs <width> <material>
		m_state.kerbs = true;
		m_state.kerbwidth = singleAt(Entry, 0);
		m_state.kerbmaterial = fileAt(Entry, 1);
	}
	else if (token == "bankmaterial")
	{
		m_state.bankmaterial = fileAt(Entry, 0);
	}
	else if (token == "median")
	{
		read_median(m_state, Entry, Label);
	}
	else if (token == "velocity")
	{
		m_state.velocity = singleAt(Entry, 0);
	}
	else if (token == "friction")
	{
		m_state.friction = singleAt(Entry, 0);
	}
	else if (token == "environment")
	{
		m_state.environment = wordAt(Entry, 0);
	}
	else if (token == "signs")
	{
		m_state.control = traffic_control::signs;
	}
	else if (token == "lights")
	{
		// lights, then how long the green light is on, in seconds
		m_state.control = traffic_control::lights;
		m_state.green = singleAt(Entry, 0);
	}
	else
	{
		return false;
	}
	return true;
}

void junction_node::import_from(glm::dvec3 const &Centre, std::vector<node_entries::Entry> const &Entries, glm::dvec3 const &Offset)
{
	auto const label{m_name.empty() ? std::string{"unnamed junction"} : "junction \"" + m_name + "\""};

	m_state = state{};
	m_state.centre = world_geometry::scenery_point( Centre + Offset );
	pending_data pending;
	for (auto const &entry : Entries)
	{
		if (entry.property == "arm")
		{
			// arm <position> <direction x z> <lanes in> <lanes out> <lane width>
			arm_data arm;
			arm.position = world_geometry::scenery_point( glm::dvec3{realAt(entry, 0), realAt(entry, 1), realAt(entry, 2)} + Offset );
			arm.direction = glm::dvec2{realAt(entry, 3), realAt(entry, 4)};
			arm.incoming = wholeAt(entry, 5);
			arm.outgoing = wholeAt(entry, 6);
			arm.width = singleAt(entry, 7);
			m_state.arms.emplace_back(arm);
		}
		else if (false == import_arm_property(entry, pending) && false == import_surface_property(entry, label))
		{
			ErrorLog("Bad junction: unknown property: \"" + entry.property + "\" defined for " + label);
		}
	}
	auto const &[stoplines, priorities, medians, crosswalks, banks, turns]{pending};
	for (auto const number : stoplines)
	{
		if (auto *arm{arm_numbered(m_state, number, label, "put a stop line at")}; arm != nullptr)
			arm->stopline = true;
	}
	for (auto const &[number, width] : medians)
	{
		if (auto *arm{arm_numbered(m_state, number, label, "set the median for")}; arm != nullptr)
			arm->median = width;
	}
	for (auto const &[number, length] : crosswalks)
	{
		if (auto *arm{arm_numbered(m_state, number, label, "paint a pedestrian crossing at")}; arm != nullptr)
			arm->crosswalk = length;
	}
	for (auto const &[number, bank] : banks)
	{
		if (auto *arm{arm_numbered(m_state, number, label, "set the bank for")}; arm != nullptr)
			arm->bank = bank;
	}
	for (auto const &[number, rule] : priorities)
	{
		set_priority(m_state, number, rule, label);
	}
	for (auto const &entry : turns)
	{
		set_turns(m_state, entry.arm, entry.lane, entry.ways, label);
	}
	if (m_state.arms.size() < 2 || m_state.arms.size() > 4)
	{
		ErrorLog(std::format("Bad junction: {} has {} arms, it takes 2 to 4", label, m_state.arms.size()));
		if (m_state.arms.size() > 4)
		{
			m_state.arms.resize(4);
		}
	}
	m_state.normalize();
	location(m_state.centre);
}

void junction_node::define(state const &State)
{
	m_state = State;
	m_state.normalize();
	location(m_state.centre);
	m_area.radius = -1.f;
}

// a junction of two roads is a stretch where a road changes its lanes, which a road can do by itself
bool junction_node::as_road(road_node::state &Road) const
{
	auto const &arms{m_state.arms};
	if (arms.size() != 2)
	{
		return false;
	}
	auto const &from{arms[0]};
	auto const &to{arms[1]};
	auto const span{glm::distance(from.position, to.position)};
	if (span < 0.1)
	{
		return false;
	}
	road_node::state road;
	// the axis is the way from the first road to the second, which leaves and joins them the way they go
	road.axis.points[segment_data::point::start] = from.position;
	road.axis.points[segment_data::point::control1] = glm::dvec3{0.0} - flat(from.direction, from.position) * (0.39 * span);
	road.axis.points[segment_data::point::control2] = glm::dvec3{0.0} - flat(to.direction, to.position) * (0.39 * span);
	road.axis.points[segment_data::point::end] = to.position;
	// at the first road the lanes leading into the junction go the way the axis does, at the second one it's the lanes leading out of it
	road.lanewidth = from.width;
	road.velocity = m_state.velocity;
	road.lanes_between(from.incoming, from.outgoing, to.outgoing, to.incoming);
	road.taper = {1.f, from.width > 0.f ? to.width / from.width : 1.f};
	road.median.type = m_state.median;
	road.median.material = m_state.medianmaterial;
	road.median.width = {from.median, to.median};
	road.surface = m_state.surface;
	road.texturelength = m_state.texturelength;
	road.textureangle = m_state.textureangle;
	road.markings = m_state.markings;
	road.sides = {m_state.side, m_state.side};
	road.kerbs = {m_state.kerbs, m_state.kerbs};
	road.kerbwidth = m_state.kerbwidth;
	road.kerbmaterial = m_state.kerbmaterial;
	road.kerbheight = m_state.kerbheight;
	road.slope = m_state.slope;
	// the bank of the corner which starts at the first road runs along the right edge. the one which starts at the second road
	// runs along the left edge, the other way
	road.banks[1] = from.bank;
	road.banks[0] = to.bank;
	std::swap(road.banks[0].width[0], road.banks[0].width[1]);
	std::swap(road.banks[0].drop[0], road.banks[0].drop[1]);
	road.bankmaterial = m_state.bankmaterial;
	road.friction = m_state.friction;
	road.sounddistance = m_state.sounddistance;
	road.quality = m_state.quality;
	road.environment = m_state.environment;
	road.normalize();
	Road = road;
	return true;
}

namespace
{

// lanes of the roads attached to an arm of a junction; a road is attached if one of its ends is where the arm is
struct ArmLanes
{
	std::vector<TTrack *> incoming;
	std::vector<TTrack *> outgoing;
	float weight{100.f}; // how willing the drivers are to leave by the road
};

using WayKind = junction_ways::Kind;

// a road to leave the junction by
struct ExitData
{
	std::size_t arm;
	double turn;
	WayKind kind;
	TTrack *track;
};

// shape of the ways out of a lane leading into a junction
struct WayShapes
{
	glm::dvec3 start;
	glm::dvec3 startcontrol;
	std::vector<glm::dvec3> ends;
	std::vector<glm::dvec3> endcontrols;
};

// path of a lane of a road at an end of its axis (0: the start, 1: the end); nullptr if the road doesn't have the lane there
TTrack *laneAtEnd(road_node const &road, std::string const &id, int const end)
{
	// the road may have other lanes at its other end; it's the ones it has here which count
	auto const index{road.definition().lane_index(id)};
	return index >= 0 ? road.lane_track(static_cast<std::size_t>(index), end) : nullptr;
}

// takes the lanes of a road whose end is where the arm of the junction is
void attachRoadEnd(ArmLanes &lanes, junction_node::state const &state, std::size_t const arm, road_node const &road, bool const atend)
{
	auto const &arms{state.arms};
	auto const &layout{road.definition()};
	if (glm::distance(layout.axis.points[atend ? segment_data::point::end : segment_data::point::start], arms[arm].position) > junction_reach)
	{
		return;
	}
	lanes.weight = layout.weight;
	auto const end{atend ? 1 : 0};
	// the lanes heading for this end of the road lead into the junction, the others lead out of it
	for (int lane = 1; lane <= arms[arm].incoming; ++lane)
	{
		auto *track{laneAtEnd(road, std::format("{}{}", atend ? "f" : "b", lane), end)};
		if (track != nullptr && glm::distance(glm::dvec3{track->CurrentSegment()->FastGetPoint_1()}, state.lane_point(arm, true, lane)) < junction_fit)
		{
			lanes.incoming[lane - 1] = track;
		}
	}
	for (int lane = 1; lane <= arms[arm].outgoing; ++lane)
	{
		auto *track{laneAtEnd(road, std::format("{}{}", atend ? "b" : "f", lane), end)};
		if (track != nullptr && glm::distance(glm::dvec3{track->CurrentSegment()->FastGetPoint_0()}, state.lane_point(arm, false, lane)) < junction_fit)
		{
			lanes.outgoing[lane - 1] = track;
		}
	}
}

// lanes of the roads attached to each arm of the junction
std::vector<ArmLanes> attachedLanes(junction_node::state const &state)
{
	auto const &arms{state.arms};
	std::vector<ArmLanes> lanes(arms.size());
	for (std::size_t arm = 0; arm < arms.size(); ++arm)
	{
		lanes[arm].incoming.assign(static_cast<std::size_t>(arms[arm].incoming), nullptr);
		lanes[arm].outgoing.assign(static_cast<std::size_t>(arms[arm].outgoing), nullptr);
		for (auto const *road : simulation::Roads.sequence())
		{
			if (road == nullptr || road->m_editorremoved)
			{
				continue;
			}
			attachRoadEnd(lanes[arm], state, arm, *road, false);
			attachRoadEnd(lanes[arm], state, arm, *road, true);
		}
	}
	return lanes;
}

// the flag of a way (junction_node::turn_left and the others) and the kind of a way which turns by so much, more than sideways or not
int flagOf(WayKind const kind)
{
	using enum junction_ways::Kind;
	switch (kind)
	{
	case left:
		return junction_node::turn_left;
	case right:
		return junction_node::turn_right;
	default:
		return junction_node::turn_straight;
	}
}

// the other arms with a road to leave by, from the leftmost to the rightmost
std::vector<ExitData> findExits(std::vector<junction_node::arm_data> const &arms, std::vector<ArmLanes> const &lanes, std::size_t const arm, glm::dvec2 const &heading)
{
	std::vector<ExitData> exits;
	for (std::size_t other = 0; other < arms.size(); ++other)
	{
		if (other == arm || std::ranges::all_of(lanes[other].outgoing, [](TTrack const *Track) { return Track == nullptr; }))
		{
			continue;
		}
		exits.emplace_back( other, turn_angle(heading, arms[other].direction), WayKind::straight, nullptr );
	}
	std::ranges::sort(exits, [](ExitData const &Left, ExitData const &Right) { return Left.turn > Right.turn; });
	std::vector<double> turns;
	for (auto const &exit : exits)
	{
		turns.emplace_back(exit.turn);
	}
	auto const kinds{junction_ways::KindsOf(turns)};
	for (std::size_t index = 0; index < exits.size(); ++index)
	{
		exits[index].kind = kinds[index];
	}
	return exits;
}

// the exits a lane leading into the junction can be left by. Turns: what the scenery says about it, 0 for nothing
std::vector<ExitData> pickWays(std::vector<ExitData> const &exits, int const turns, int const lane, int const lanecount)
{
	using enum WayKind;
	std::vector<ExitData> ways;
	for (auto const &exit : exits)
	{
		if (auto const usual{lanecount == 1 || exit.kind == straight || (exit.kind == left && lane == 1) || (exit.kind == right && lane == lanecount)}; turns != 0 ? (turns & flagOf(exit.kind)) != 0 : usual)
		{
			ways.emplace_back(exit);
		}
	}
	if (ways.empty())
	{
		ways = exits;
	}
	return ways;
}

// the lane of the same number on the road to leave by, or the nearest one there is
TTrack *nearestLane(std::span<TTrack *const> const candidates, int const lane)
{
	for (int shift = 0; shift < static_cast<int>(candidates.size()); ++shift)
	{
		for (auto const index : {lane - 1 - shift, lane - 1 + shift})
		{
			if (index >= 0 && index < static_cast<int>(candidates.size()) && candidates[index] != nullptr)
			{
				return candidates[index];
			}
		}
	}
	return candidates.back();
}

// where the only road to leave by has more lanes than the one coming in, the road gets wider: the lanes it gains
// are entered from the outermost lane. a path has up to three ways out, so that's two lanes gained at most
void addGainedLanes(std::vector<ExitData> &ways, std::vector<TTrack *> const &candidates, int const lanecount)
{
	auto extra{static_cast<std::size_t>(lanecount)};
	while (extra < candidates.size() && ways.size() < 3)
	{
		if (candidates[extra] != nullptr && candidates[extra] != ways.front().track)
		{
			auto way{ways.front()};
			way.track = candidates[extra];
			ways.emplace_back(way);
		}
		++extra;
	}
}

// the ways out of a lane leading into the junction, none if there's nowhere to go. Turns: what the scenery says about them, 0 for nothing
std::vector<ExitData> waysOut(std::vector<ExitData> const &exits, std::vector<ArmLanes> const &lanes, int const turns, int const lane, int const lanecount)
{
	auto ways{pickWays(exits, turns, lane, lanecount)};
	for (auto &exit : ways)
	{
		exit.track = nearestLane(lanes[exit.arm].outgoing, lane);
	}
	std::erase_if(ways, [](ExitData const &Exit) { return Exit.track == nullptr; });
	if (ways.empty())
	{
		return ways;
	}
	if (ways.size() == 3)
	{
		// the legacy crossroads has the way straight ahead at its second point, the left one at the third and the right one at the fourth
		std::swap(ways[0], ways[1]);
	}
	if (exits.size() == 1 && lane == lanecount)
	{
		addGainedLanes(ways, lanes[exits[0].arm].outgoing, lanecount);
	}
	return ways;
}

// shape of the ways: each leaves the lane coming in the way that lane goes, and joins the lane going out the way that one goes
WayShapes shapeWays(std::vector<junction_node::arm_data> const &arms, glm::dvec2 const &heading, TTrack const &entry, std::vector<ExitData> const &ways)
{
	WayShapes shapes;
	shapes.start = glm::dvec3{entry.CurrentSegment()->FastGetPoint_1()};
	auto const &start{shapes.start};
	double reach{0.0};
	for (auto const &exit : ways)
	{
		glm::dvec3 const end{exit.track->CurrentSegment()->FastGetPoint_0()};
		auto const span{glm::distance(start, end)};
		shapes.ends.emplace_back(end);
		// the slopes of the lanes are carried on, so a junction on a hill doesn't make a step
		shapes.endcontrols.emplace_back(-(flat(arms[exit.arm].direction, end) + world_geometry::up_at(end) * lane_grade(*exit.track, false)) * (0.39 * span));
		reach += 0.39 * span / static_cast<double>( ways.size() );
	}
	shapes.startcontrol = (flat(heading, start) + world_geometry::up_at(start) * lane_grade(entry, true)) * reach;
	return shapes;
}

// adds the ways out of the lane to the gate, and their shapes to the movements through the junction
void addWays(junction_node::gate_data &gate, std::vector<segment_data> &movements, std::vector<ExitData> const &ways, WayShapes const &shapes)
{
	// what a driver calls each way, once they picked it: the number of the path of the crossroads it's on, negative if it's taken against the path
	std::array<int, 2> const codes2 {1, -2};
	std::array<int, 3> const codes3 {1, 5, -4};
	for (std::size_t idx = 0; idx < ways.size(); ++idx)
	{
		segment_data movement;
		movement.points[segment_data::point::start] = shapes.start;
		movement.points[segment_data::point::control1] = shapes.startcontrol;
		movement.points[segment_data::point::control2] = shapes.endcontrols[idx];
		movement.points[segment_data::point::end] = shapes.ends[idx];
		movements.emplace_back(movement);
		junction_node::way_data route;
		route.exit = ways[idx].arm;
		route.kind = flagOf(ways[idx].kind);
		if (ways.size() == 3)
		{
			route.code = codes3[idx];
		}
		else if (ways.size() == 2)
		{
			route.code = codes2[idx];
		}
		route.track = ways[idx].track;
		route.path = movement;
		gate.ways.emplace_back(route);
	}
}

// the path leading on from a lane as the scenery would define it: a road, or crossroads for more ways out than one
std::string linkDefinition(junction_node::state const &state, float const width, WayShapes const &shapes)
{
	auto const &start{shapes.start};
	auto const &startcontrol{shapes.startcontrol};
	auto const &ends{shapes.ends};
	auto const &endcontrols{shapes.endcontrols};
	std::ostringstream text;
	text.precision(std::numeric_limits<double>::digits10);
	auto const write_point = [&text](glm::dvec3 const &Point) { text << Point.x << ' ' << Point.y << ' ' << Point.z << ' '; };
	text << (ends.size() == 1 ? "road " : "cross ") << glm::distance(start, ends[0]) << ' ' << width << ' ' << state.friction << ' ' << state.sounddistance << ' ' << state.quality << " 0 " << state.environment << " unvis ";
	// first path: from the lane coming in to the first way out
	write_point(start);
	text << "0 ";
	write_point(startcontrol);
	write_point(endcontrols[0]);
	write_point(ends[0]);
	text << "0 0 ";
	if (ends.size() == 2)
	{
		// second path of a crossroads of three roads starts where the first one does
		write_point(start);
		text << "0 ";
		write_point(startcontrol);
		write_point(endcontrols[1]);
		write_point(ends[1]);
		text << "0 0 ";
	}
	else if (ends.size() == 3)
	{
		// second path of a crossroads of four roads runs between its third and fourth point
		write_point(ends[1]);
		text << "0 ";
		write_point(endcontrols[1]);
		write_point(endcontrols[2]);
		write_point(ends[2]);
		text << "0 0 ";
	}
	if (state.velocity > 0.f)
	{
		text << "velocity " << state.velocity << ' ';
	}
	text << "endtrack";
	return text.str();
}

// ties a path with a single way out to the lanes
void joinLanes(TTrack &entry, TTrack *link, TTrack &exit)
{
	entry.ConnectNextPrev(link, 0);
	link->trNext = &exit;
	link->iNextDirection = 0;
	if (exit.trPrev == nullptr)
	{
		exit.trPrev = link;
		exit.iPrevDirection = 1;
	}
}

// ties a crossroads to the lanes, and sets the odds of its ways
void joinCrossroads(TTrack *entry, TTrack *link, std::vector<ExitData> const &ways, std::vector<ArmLanes> const &lanes)
{
	auto &extension{*link->SwitchExtension};
	// the points of the crossroads are stored as: first, second, fourth, third
	extension.pPrevs[0] = entry;
	extension.iPrevDirection[0] = 1;
	extension.pNexts[0] = ways[0].track;
	extension.iNextDirection[0] = 0;
	extension.pPrevs[1] = (ways.size() == 3 ? ways[2].track : ways[1].track);
	extension.iPrevDirection[1] = 0;
	extension.pNexts[1] = (ways.size() == 3 ? ways[1].track : nullptr);
	extension.iNextDirection[1] = 0;
	link->Switch(0);
	entry->trNext = link;
	entry->iNextDirection = 0;
	// odds of each way being picked go by how willing the drivers are to take the road it leads to.
	// the routes of a crossroads are numbered: left, right, straight ahead
	if (ways.size() == 3)
	{
		link->m_routeweights = {lanes[ways[1].arm].weight, lanes[ways[2].arm].weight, lanes[ways[0].arm].weight};
	}
	else
	{
		link->m_routeweights = {lanes[ways[0].arm].weight, lanes[ways[1].arm].weight, 0.f};
	}
	// the lanes going out get to know one of the paths leading to them, for whatever goes backwards
	std::array<int, 2> const ends2 {1, 2};
	std::array<int, 3> const ends3 {1, 3, 2};
	for (std::size_t idx = 0; idx < ways.size(); ++idx)
	{
		if (ways[idx].track->trPrev == nullptr)
		{
			ways[idx].track->trPrev = link;
			ways[idx].track->iPrevDirection = (ways.size() == 3 ? ends3[idx] : ends2[idx]);
		}
	}
}

} // namespace

// makes paths leading through the junction, between the lanes of the roads attached to it at the moment
void junction_node::create_links()
{
	m_movements.clear();
	auto const &arms{m_state.arms};
	auto const lanes{attachedLanes(m_state)};
	for (std::size_t arm = 0; arm < arms.size(); ++arm)
	{
		auto const heading{-arms[arm].direction};
		auto const exits{findExits(arms, lanes, arm, heading)};
		auto const lanecount{static_cast<int>(lanes[arm].incoming.size())};
		for (int lane = 1; lane <= lanecount; ++lane)
		{
			auto *entry{lanes[arm].incoming[lane - 1]};
			if (entry == nullptr)
			{
				continue;
			}
			// with more lanes than one the inner lane takes the left turns, the outer one the right turns, and all go straight;
			// unless the scenery says which ways the lane can be left by
			auto const turns{static_cast<std::size_t>(lane - 1) < arms[arm].turns.size() ? arms[arm].turns[lane - 1] : 0};
			auto const ways{waysOut(exits, lanes, turns, lane, lanecount)};
			if (ways.empty())
			{
				continue;
			}

			auto const shapes{shapeWays(arms, heading, *entry, ways)};
			gate_data gate;
			gate.arm = arm;
			gate.lane = lane;
			gate.entry = entry;
			gate.line = shapes.start;
			addWays(gate, m_movements, ways, shapes);
			auto *link{create_track(linkDefinition(m_state, arms[arm].width, shapes), m_links.size())};

			// the path is tied to the lanes by hand: the lanes going out are shared by the paths from all the other arms,
			// which is more than the automatic joining of path ends can express
			if (ways.size() == 1)
			{
				joinLanes(*entry, link, *ways[0].track);
			}
			else if (link->SwitchExtension != nullptr)
			{
				joinCrossroads(entry, link, ways, lanes);
			}
			m_links.emplace_back(link);
			gate.link = link;
			m_gates.emplace_back(std::move(gate));
		}
	}
	create_gates();
}

namespace
{

// the way a vehicle on the path before the lane has to have picked to be heading for the lane: 0 if there's no choice there, none if
// the path doesn't lead to the lane
std::optional<int> wish_onto(TTrack const *path, TTrack const *lane)
{
	if (path != nullptr && path->m_paths.size() > 1 && dynamic_cast<road_node const *>(path->m_road) != nullptr)
	{
		// a path on which a road forks into more lanes: of the vehicles on it the ones which picked the way leading here count
		auto const wish{fork_code(*path, lane)};
		return wish != 0 ? std::optional<int>{wish} : std::nullopt;
	}
	if (path == nullptr || path->trNext != lane || dynamic_cast<road_node const *>(path->m_road) == nullptr || path->m_paths.size() != 1)
	{
		return std::nullopt;
	}
	return 0;
}

// lanes a road loses join the one which is left: the vehicles on the paths leading them to the lane are coming this way too.
// previous: the path the lane goes on from, which isn't one of them
void add_joining_paths(junction_node::gate_data &gate, TTrack const *lane, TTrack const *previous)
{
	auto const *owner{dynamic_cast<road_node const *>(lane->m_road)};
	if (owner == nullptr)
	{
		return;
	}
	for (auto *link : owner->links())
	{
		if (link != previous && link->trNext == lane && link->m_paths.size() == 1)
		{
			gate.approach.emplace_back(link);
			gate.wishes.emplace_back(0);
		}
	}
}

// lanes the vehicles heading for the junction are on: the one leading in, and the same lane of the pieces before it
// Reach: how far back [m]
void follow_approach(junction_node::gate_data &gate, double const Reach)
{
	gate.approach.emplace_back(gate.entry);
	gate.wishes.emplace_back(0);
	auto reach{glm::distance(glm::dvec3{gate.entry->CurrentSegment()->FastGetPoint_0()}, glm::dvec3{gate.entry->CurrentSegment()->FastGetPoint_1()})};
	for (auto *lane{gate.entry}; reach < Reach && gate.approach.size() < 16;)
	{
		auto *previous{lane->trPrev};
		add_joining_paths(gate, lane, previous);
		auto const wish{wish_onto(previous, lane)};
		if (false == wish.has_value())
		{
			break;
		}
		gate.approach.emplace_back(previous);
		gate.wishes.emplace_back(*wish);
		reach += glm::distance(glm::dvec3{previous->CurrentSegment()->FastGetPoint_0()}, glm::dvec3{previous->CurrentSegment()->FastGetPoint_1()});
		lane = previous;
	}
}

// whether two ways through a junction pass so close to each other that they can't be taken at the same time
bool ways_meet(segment_data const &path, segment_data const &otherpath)
{
	auto const point = [](segment_data const &way, double const t) {
		auto const &p0{way.points[segment_data::point::start]};
		auto const &p3{way.points[segment_data::point::end]};
		auto const p1{p0 + way.points[segment_data::point::control1]};
		auto const p2{p3 + way.points[segment_data::point::control2]};
		auto const u{1.0 - t};
		auto const result{u * u * u * p0 + 3.0 * u * u * t * p1 + 3.0 * u * t * t * p2 + t * t * t * p3};
		return world_geometry::plan_xz(result);
	};
	int const samples{10};
	auto nearest{std::numeric_limits<double>::max()};
	for (int first = 0; first <= samples; ++first)
	{
		for (int second = 0; second <= samples; ++second)
		{
			nearest = std::min(nearest, glm::distance(point(path, static_cast<double>(first) / samples), point(otherpath, static_cast<double>(second) / samples)));
		}
	}
	return nearest < way_clearance;
}

// ways which get in the way of each other: the ones from other roads which cross those of the gate, or lead to the same lane
void find_conflicts(std::vector<junction_node::gate_data> const &gates, junction_node::gate_data &gate)
{
	// the ways of the gate of the given index which are in the way of one of this gate
	auto const add_conflicts = [&gates](junction_node::way_data &way, std::size_t const other) {
		for (std::size_t otherway = 0; otherway < gates[other].ways.size(); ++otherway)
		{
			if (ways_meet(way.path, gates[other].ways[otherway].path))
			{
				way.conflicts.emplace_back(other, otherway);
			}
		}
	};
	for (auto &way : gate.ways)
	{
		for (std::size_t other = 0; other < gates.size(); ++other)
		{
			if (gates[other].arm != gate.arm)
			{
				add_conflicts(way, other);
			}
		}
	}
}

// the arms as the traffic lights take them
std::vector<junction_signals::Arm> signalArms(junction_node::state const &State)
{
	std::vector<junction_signals::Arm> arms;
	arms.reserve(State.arms.size());
	for (auto const &arm : State.arms)
	{
		auto const index{arms.size()};
		auto left{0};
		for (int lane = 1; lane <= arm.incoming; ++lane)
		{
			left += (State.left_only(index, lane) ? 1 : 0);
		}
		arms.emplace_back(arm.direction, arm.incoming, arm.outgoing, left);
	}
	return arms;
}

} // namespace

// sets up what the traffic of each lane leading in is told, once the ways through are made
void junction_node::create_gates()
{
	if (m_state.arms.size() < 3)
	{
		// where a road only changes its lanes nobody gets in the way of anybody
		m_gates.clear();
		return;
	}
	if (m_state.control == traffic_control::lights)
	{
		m_program = junction_signals::MakeProgram(signalArms(m_state), m_state.green);
		m_lightarms = m_state.arms;
		for (auto &arm : m_lightarms)
		{
			arm.priority = right_of_way::none;
		}
	}
	m_aspects.clear();
	for (std::size_t index = 0; index < m_gates.size(); ++index)
	{
		auto &gate{m_gates[index]};
		gate.leftonly = m_state.left_only(gate.arm, gate.lane);
		follow_approach(gate, m_state.control == traffic_control::lights ? light_reach : gate_reach);
		// the order, found by the drivers a bit ahead of where the lane ends
		if (index >= m_orders.size())
		{
			m_orders.emplace_back(new road_order());
			m_orders.back()->m_name = std::format("{}:gate{}", m_name, m_orders.size());
		}
		gate.order = m_orders[index];
		gate.order->m_velocity = -1.0;
		gate.order->m_location = gate.line;
		gate.entry->m_events2.emplace_back(gate.order->m_name, gate.order);
		find_conflicts(m_gates, gate);
	}
	m_scan = 0.0;
	m_quiet = false;
}

// gives up the paths leading through the junction
std::vector<TTrack *> junction_node::release_links()
{
	// the lanes leading in are let go of. a driver who has one of the orders in sight keeps it; it's not to hold anyone anymore
	for (auto const &gate : m_gates)
	{
		if (gate.entry == nullptr || gate.order == nullptr)
		{
			continue;
		}
		auto &events{gate.entry->m_events2};
		auto const *order{static_cast<basic_event const *>(gate.order)};
		std::erase_if(events, [order](std::pair<std::string, basic_event *> const &Entry) { return Entry.second == order; });
	}
	for (auto *order : m_orders)
	{
		order->m_velocity = -1.0;
	}
	m_gates.clear();
	std::vector<TTrack *> released;
	released.swap(m_links);
	m_movements.clear();
	return released;
}

namespace
{

// ways a vehicle is going to take, or is on: the one its driver picked, or any of them if the driver didn't pick yet
unsigned waysOf(junction_node::gate_data const &gate, TDynamicObject const *vehicle)
{
	auto const all{(1u << gate.ways.size()) - 1u};
	if (gate.ways.size() < 2)
	{
		return all;
	}
	auto const code{vehicle->RouteWish(gate.link)};
	for (std::size_t way = 0; way < gate.ways.size(); ++way)
	{
		if (gate.ways[way].code == code)
		{
			return 1u << way;
		}
	}
	return all;
}

// true if the vehicle is on a fork, and picked another way than the one leading to the junction (Wish; 0 if there's no choice there)
bool headsElsewhere(TDynamicObject const *vehicle, TTrack const *lane, int const wish)
{
	if (wish == 0)
	{
		return false;
	}
	// on a fork: the ones which picked another lane aren't coming this way
	auto const picked{vehicle->RouteWish(lane)};
	return picked != 0 && picked != wish;
}

// the vehicle nearest to the junction on the lane leading in, and how far from the end of the lane it is
std::pair<TDynamicObject *, double> firstInLine(junction_node::gate_data const &gate)
{
	TDynamicObject *first{nullptr};
	auto nearest{std::numeric_limits<double>::max()};
	for (std::size_t idx = 0; idx < gate.approach.size(); ++idx)
	{
		auto const *lane{gate.approach[idx]};
		auto const wish{idx < gate.wishes.size() ? gate.wishes[idx] : 0};
		for (auto *vehicle : lane->Dynamics)
		{
			if (vehicle == nullptr || headsElsewhere(vehicle, lane, wish))
			{
				continue;
			}
			auto const position{vehicle->GetPosition()};
			auto const distance{glm::distance(world_geometry::plan_xz(position), world_geometry::plan_xz(gate.line))};
			if (distance < nearest)
			{
				nearest = distance;
				first = vehicle;
			}
		}
	}
	return {first, nearest};
}

// sees who's first in line on the lane leading in, and who's on the ways through. returns: false if there's nobody
bool watchGate(junction_node::gate_data &gate)
{
	auto const [first, nearest]{firstInLine(gate)};
	if (first != gate.first)
	{
		gate.first = first;
		gate.committed = false;
		gate.light.NewVehicle();
		gate.stopped = false;
		gate.waited = 0.0;
		gate.idle = 0.0;
	}
	gate.inside = 0;
	for (auto const *vehicle : gate.link->Dynamics)
	{
		if (vehicle != nullptr)
		{
			gate.inside |= waysOf(gate, vehicle);
		}
	}
	if (first != nullptr)
	{
		gate.arrival.distance = nearest;
		gate.arrival.speed = std::abs(first->physics->V());
		gate.arrival.halflength = 0.5 * first->physics->Dim.L;
		gate.arrival.taken = waysOf(gate, first);
		gate.arrival.active = gate.arrival.distance < std::max(gate_zone, gate.arrival.speed * gate_gap) + gate.arrival.halflength;
	}
	else
	{
		gate.arrival.taken = 0;
		gate.arrival.active = false;
		gate.blocked = false;
	}
	return first != nullptr || gate.inside != 0;
}

// how much right of way the traffic of the lane has
int rankOf(std::vector<junction_node::arm_data> const &arms, junction_node::gate_data const &gate)
{
	auto const priority{arms[gate.arm].priority};
	if (priority == junction_node::right_of_way::priority)
	{
		return 2;
	}
	return priority == junction_node::right_of_way::none ? 1 : 0;
}

// true if any of the ways marked for one lane gets in the way of any marked for another
bool clash(junction_node::gate_data const &gate, unsigned const ways, std::size_t const other, unsigned const otherways)
{
	for (std::size_t way = 0; way < gate.ways.size(); ++way)
	{
		if ((ways & (1u << way)) == 0)
		{
			continue;
		}
		for (auto const &[rival, rivalway] : gate.ways[way].conflicts)
		{
			if (rival == other && (otherways & (1u << rivalway)) != 0)
			{
				return true;
			}
		}
	}
	return false;
}

// true if the first vehicle of the lane can only turn left
bool turnsLeft(junction_node::gate_data const &gate)
{
	if (gate.arrival.taken == 0)
	{
		return false;
	}
	for (std::size_t way = 0; way < gate.ways.size(); ++way)
	{
		if ((gate.arrival.taken & (1u << way)) != 0 && gate.ways[way].kind != junction_node::turn_left)
		{
			return false;
		}
	}
	return true;
}

// true if the first vehicle of one lane goes ahead of the first vehicle of another
bool precedes(std::vector<junction_node::arm_data> const &arms, junction_node::gate_data const &rival, junction_node::gate_data const &gate)
{
	if (rankOf(arms, rival) != rankOf(arms, gate))
	{
		return rankOf(arms, rival) > rankOf(arms, gate);
	}
	// neither has the right of way over the other: the one coming from the right goes first,
	// and so does the one coming from the opposite side, if its way is turned across
	if (gate.phase >= 0 && gate.phase == rival.phase)
	{
		// the lights let them in together, so they face each other, however skew the junction is
		return turnsLeft(gate) && false == turnsLeft(rival);
	}
	auto const bearing{turn_angle(-arms[gate.arm].direction, arms[rival.arm].direction)};
	if (bearing < -glm::radians(20.0) && bearing > -glm::radians(160.0))
	{
		return true;
	}
	return std::abs(bearing) <= glm::radians(20.0) && turnsLeft(gate) && false == turnsLeft(rival);
}

// true if the first vehicle of the lane has to wait for the traffic of another one
bool heldBy(std::vector<junction_node::arm_data> const &arms, junction_node::gate_data const &gate, junction_node::gate_data const &rival, std::size_t const other)
{
	if (rival.arm == gate.arm)
	{
		return false;
	}
	// the ones driving through the junction, and the ones which were let in
	if (rival.inside != 0 && clash(gate, gate.arrival.taken, other, rival.inside))
	{
		return true;
	}
	// one which goes on after its green light is over may still be on its way when this one gets its own. two such ones go by the right of way
	if (rival.first != nullptr && rival.light.Passing() && rival.arrival.speed >= 0.5 && false == gate.light.Passing() && clash(gate, gate.arrival.taken, other, rival.arrival.taken))
	{
		return true;
	}
	if (rival.first == nullptr || false == rival.arrival.active || false == clash(gate, gate.arrival.taken, other, rival.arrival.taken))
	{
		return false;
	}
	if (rival.committed)
	{
		return true;
	}
	if (rival.light.Closed())
	{
		return false;
	}
	// the ones to give way to. one which stands waiting for somebody else isn't waited for:
	// it'll be told to wait for this one in turn, once this one is let in
	return precedes(arms, rival, gate) && false == (rival.blocked && rival.arrival.speed < 0.5);
}

// true if the first vehicle of the lane has still to make its stop at the stop sign. standing: [s] how long the stop is
bool heldBySign(junction_node::gate_data &gate, junction_node::right_of_way const priority, double const standing)
{
	if (priority != junction_node::right_of_way::stop || gate.stopped)
	{
		return false;
	}
	// the stop has to be made, whatever the traffic
	if (gate.arrival.speed < 0.3 && gate.arrival.distance < gate.arrival.halflength + line_reach && gate.waited >= standing)
	{
		gate.stopped = true;
		return false;
	}
	return true;
}

// where the programs of all the traffic lights are, by the clock of the scenario
double programTime()
{
	auto const &clock{simulation::Time.data()};
	return junction_signals::ProgramTime(clock.wHour * 3600.0 + clock.wMinute * 60.0 + simulation::Time.second());
}

// whether the traffic lights hold the first vehicle of the lane. Elapsed: seconds since the last look
void watchLight(junction_node::gate_data &gate, junction_signals::Aspect const aspect, double const elapsed)
{
	if (gate.first == nullptr)
	{
		// nobody to go on after the green light
		gate.light.Look(aspect, elapsed, std::numeric_limits<double>::max(), 0.0, false);
		return;
	}
	auto const distance{std::max(0.0, gate.arrival.distance - gate.arrival.halflength)};
	// on the line, held by the traffic of the other lanes and not by the lights: to turn left it had to let the others go
	auto const waited{gate.waited > 0.0 && gate.blocked && false == gate.light.Closed() && distance < line_reach};
	gate.light.Look(aspect, elapsed, distance, gate.arrival.speed, waited);
	if (gate.light.Closed())
	{
		gate.committed = false;
	}
}

// lets the first vehicle of the lane in, or counts how long it's been standing. Elapsed: seconds since the last look
void commitGate(junction_node::gate_data &gate, bool const blocked, double const elapsed)
{
	if (blocked)
	{
		gate.committed = false;
		if (gate.arrival.speed < 0.5)
		{
			gate.waited += elapsed;
		}
	}
	else if (gate.committed)
	{
		// a vehicle which was let in and doesn't go, for whatever reason, isn't waited for forever
		gate.idle = (gate.arrival.speed < 0.5 ? gate.idle + elapsed : 0.0);
		if (gate.idle > gate_patience)
		{
			gate.committed = false;
			gate.idle = 0.0;
		}
	}
	else if (gate.arrival.distance < gate.arrival.halflength + gate_commit)
	{
		gate.committed = true;
		gate.idle = 0.0;
	}
}

// the first vehicle of the lane is to wait, for the traffic of the other lanes or at the stop sign, for standing [s] there
bool isBlocked(std::vector<junction_node::arm_data> const &arms, std::vector<junction_node::gate_data> &gates, std::size_t const index, double const standing)
{
	auto &gate{gates[index]};
	auto blocked{gate.light.Closed()};
	for (std::size_t other = 0; other < gates.size(); ++other)
	{
		if (blocked)
		{
			break;
		}
		blocked = heldBy(arms, gate, gates[other], other);
	}
	if (heldBySign(gate, arms[gate.arm].priority, standing))
	{
		blocked = true;
	}
	return blocked;
}

// tells the drivers on the lane whether to stop. one going on after its green light is over goes on alone: the ones behind it are to stop
void giveOrder(junction_node::gate_data &gate, bool const blocked, bool const signs)
{
	using sign_kind = road_order::sign_kind;
	auto const shown{signs ? sign_kind::signs : sign_kind::none};
	auto const alone{false == blocked && gate.light.Passing()};
	gate.order->give(blocked || alone ? 0.0 : -1.0, gate.light.Closed() ? sign_kind::lights : shown, alone ? gate.first : nullptr);
}

// the lanes are gone through from the ones with the right of way, and among these from the one waiting the longest
std::vector<std::size_t> gateOrder(std::vector<junction_node::arm_data> const &arms, std::vector<junction_node::gate_data> const &gates)
{
	std::vector<std::size_t> order(gates.size());
	for (std::size_t index = 0; index < order.size(); ++index)
	{
		order[index] = index;
	}
	std::ranges::stable_sort(order, [&arms, &gates](std::size_t const Left, std::size_t const Right) {
		return rankOf(arms, gates[Left]) != rankOf(arms, gates[Right]) ? rankOf(arms, gates[Left]) > rankOf(arms, gates[Right]) : gates[Left].waited > gates[Right].waited;
	});
	return order;
}

} // namespace

// shows what the traffic lights have come to
void junction_node::update_lights()
{
	auto const night{junction_signals::AtNight(simulation::Time.data().wHour)};
	auto const time{programTime()};
	std::vector<arm_aspects> aspects;
	aspects.reserve(m_state.arms.size());
	for (std::size_t arm = 0; arm < m_state.arms.size(); ++arm)
	{
		aspects.push_back({.main = junction_signals::AspectOf(m_program, arm, time, night), .left = junction_signals::LeftAspectOf(m_program, arm, time, night)});
	}
	if (aspects == m_aspects)
	{
		return;
	}
	m_aspects = std::move(aspects);
	for (auto const &piece : m_furniture)
	{
		if (piece.lights)
		{
			junction_furniture::Light(*piece.instance, piece.left ? m_aspects[piece.arm].left : m_aspects[piece.arm].main);
		}
	}
}

namespace
{

// sees who's first in line on the lanes leading in, and who's on the ways through a junction without the lights. returns: false if
// there's nobody
bool watch_gates(std::vector<junction_node::gate_data> &Gates)
{
	auto traffic{false};
	for (auto &gate : Gates)
	{
		auto const watched{watchGate(gate)};
		gate.phase = -1;
		traffic = traffic || watched;
	}
	return traffic;
}

// the same for a junction with the lights, which hold also the ones too far to be looked at. Program: of the lights, none at night;
// Elapsed: seconds since the last look
bool watch_gates(std::vector<junction_node::gate_data> &Gates, std::vector<junction_node::arm_aspects> const &Aspects, junction_signals::Program const *Program, double const Elapsed)
{
	for (auto &gate : Gates)
	{
		watchGate(gate);
		gate.phase = -1;
		if (Program != nullptr)
		{
			gate.phase = (gate.leftonly ? Program->leftPhases : Program->phases)[gate.arm];
		}
		watchLight(gate, gate.leftonly ? Aspects[gate.arm].left : Aspects[gate.arm].main, Elapsed);
	}
	return false == Gates.empty();
}

// tells the drivers on the lanes leading in that nothing holds them
void open_gates(std::vector<junction_node::gate_data> const &Gates)
{
	for (auto const &gate : Gates)
	{
		gate.order->m_velocity = -1.0;
	}
}

} // namespace

// tells the vehicles heading for the junction whether they can drive on
void junction_node::update(double const Deltatime)
{
	auto const lights{m_state.control == traffic_control::lights};
	if (m_gates.empty() && false == lights)
	{
		return;
	}
	m_scan -= Deltatime;
	if (m_scan > 0.0)
	{
		return;
	}
	auto const elapsed{gate_period - m_scan};
	m_scan = gate_period;
	// at night the signs count
	auto const night{lights && junction_signals::AtNight(simulation::Time.data().wHour)};
	if (lights)
	{
		// the lamps are lit also where no road is attached yet
		update_lights();
	}

	// who's first in line on each lane leading in, and who's on the ways through
	auto const *program{night ? nullptr : &m_program};
	if (auto const traffic{lights ? watch_gates(m_gates, m_aspects, program, elapsed) : watch_gates(m_gates)}; false == traffic)
	{
		if (false == m_quiet)
		{
			open_gates(m_gates);
			m_quiet = true;
		}
		return;
	}
	m_quiet = false;

	auto const &arms{lights && false == night ? m_lightarms : m_state.arms};
	// a junction without the signs shown keeps the short halt it had before there were any
	auto const signs{m_state.control != traffic_control::none};
	auto const standing{signs ? sign_stop : 0.0};
	for (auto const index : gateOrder(arms, m_gates))
	{
		auto &gate{m_gates[index]};
		if (gate.first == nullptr || false == gate.arrival.active)
		{
			// nobody to tell anything, or too far to be bothered by the others. a fast one has to know of the red light from farther off
			gate.blocked = false;
			gate.committed = false;
			giveOrder(gate, gate.light.Closed(), signs);
			continue;
		}
		auto const blocked{isBlocked(arms, m_gates, index, standing)};
		commitGate(gate, blocked, elapsed);
		gate.blocked = blocked;
		giveOrder(gate, blocked, signs);
	}
}

junction_signals::LaneMemory junction_node::lane_memory(std::size_t const Gate) const
{
	auto const &gate{m_gates[Gate]};
	return {.velocity = gate.order->m_velocity,
	        .sign = static_cast<int>(gate.order->sign()),
	        .alone = gate.first != nullptr && gate.order->exempts(gate.first),
	        .blocked = gate.blocked,
	        .committed = gate.committed,
	        .stopped = gate.stopped,
	        .waited = gate.waited,
	        .idle = gate.idle,
	        .light = gate.light.Kept()};
}

void junction_node::restore_next_look(double const Left)
{
	m_scan = Left;
}

void junction_node::restore_lane(std::size_t const Gate, TDynamicObject *First, junction_signals::LaneMemory const &Memory)
{
	auto &gate{m_gates[Gate]};
	gate.first = First;
	gate.blocked = Memory.blocked;
	gate.committed = Memory.committed;
	gate.stopped = Memory.stopped;
	gate.waited = Memory.waited;
	gate.idle = Memory.idle;
	gate.light.Restore(Memory.light);
	gate.order->give(Memory.velocity, static_cast<road_order::sign_kind>(Memory.sign), Memory.alone ? First : nullptr);
}

// true if there's a vehicle on any path of the junction
bool junction_node::occupied() const
{
	return std::ranges::any_of(m_links, [](TTrack const *Track) { return Track != nullptr && false == Track->Dynamics.empty(); });
}

namespace
{

// edges of the two roadways of a stretch of road drawn in place of a junction of two roads, as distances from the way the stretch goes,
// positive to the left of it
struct StretchEdges
{
	double right;
	double forward; // edge of the roadway going along the way, on the side of the other one
	double backward; // edge of the roadway going against it, on the side of the other one
	double left;
	double lanewidth;
};

// the way from the first road to the second, and the edges at each of them
struct StretchCurve
{
	glm::dvec3 p0;
	glm::dvec3 p1;
	glm::dvec3 p2;
	glm::dvec3 p3;
	glm::dvec2 todirection; // of the second road
	StretchEdges start;
	StretchEdges end;
};

struct StretchSection
{
	glm::dvec3 position;
	glm::dvec3 left;
	glm::dvec3 tangent;
	double station;
	double fraction;
	StretchEdges offsets;
};

struct Stretch
{
	junction_node::state const &state;
	StretchCurve curve;
	std::vector<StretchSection> sections;
	bool apart; // the two directions are apart at either road
};

// triangles are gathered separately for each look
struct StretchBatch
{
	std::string material;
	lighting_data lighting;
	std::vector<world_vertex> vertices;
};

bool usableMaterial(std::string_view const material)
{
	return false == material.empty() && material != "none";
}

lighting_data markingPaint(road_node::marking_colour const colour)
{
	lighting_data paint;
	paint.diffuse = (colour == road_node::marking_colour::white ? glm::vec4{0.92f, 0.92f, 0.92f, 1.f} : glm::vec4{0.95f, 0.5f, 0.08f, 1.f});
	paint.ambient = paint.diffuse;
	return paint;
}

// two triangles between the left and the right edge of a band
void addQuad(std::vector<world_vertex> &output, world_vertex const &leftstart, world_vertex const &rightstart, world_vertex const &leftend, world_vertex const &rightend)
{
	output.push_back(leftstart);
	output.push_back(rightstart);
	output.push_back(leftend);
	output.push_back(rightstart);
	output.push_back(rightend);
	output.push_back(leftend);
}

// the same painted with a plain colour
void addPaintedQuad(std::vector<world_vertex> &output, glm::vec3 const &normal, glm::dvec3 const &leftstart, glm::dvec3 const &rightstart, glm::dvec3 const &leftend, glm::dvec3 const &rightend)
{
	addQuad(output, {leftstart, normal, {0.f, 0.f}}, {rightstart, normal, {1.f, 0.f}}, {leftend, normal, {0.f, 1.f}}, {rightend, normal, {1.f, 1.f}});
}

// cross-section of the stretch at specified value of the curve parameter
StretchSection sectionAt(StretchCurve const &curve, double const T)
{
	auto const &start{curve.start};
	auto const &end{curve.end};
	StretchSection result;
	auto const u{1.0 - T};
	result.position = u * u * u * curve.p0 + 3.0 * u * u * T * curve.p1 + 3.0 * u * T * T * curve.p2 + T * T * T * curve.p3;
	auto const direction{3.0 * u * u * (curve.p1 - curve.p0) + 6.0 * u * T * (curve.p2 - curve.p1) + 3.0 * T * T * (curve.p3 - curve.p2)};
	auto const heading{world_geometry::plan_xz_vector(direction)};
	result.tangent = (glm::length2(direction) > 1e-12 ? glm::normalize(direction) : flat(curve.todirection, result.position));
	result.left = flat(left_of(glm::length(heading) > 1e-9 ? glm::normalize(heading) : curve.todirection), result.position);
	// the edges get from where they are at one road to where they are at the other the way the edges of a road which changes its width do
	auto const blend{taper_progress(T)};
	result.offsets = {glm::mix(start.right, end.right, blend), glm::mix(start.forward, end.forward, blend), glm::mix(start.backward, end.backward, blend), glm::mix(start.left, end.left, blend),
	                  glm::mix(start.lanewidth, end.lanewidth, blend)};
	result.station = 0.0;
	result.fraction = T;
	return result;
}

std::vector<StretchSection> stretchSections(StretchCurve const &curve, double const span)
{
	auto const steps{std::clamp(static_cast<int>(span / 2.0), 8, 32)};
	std::vector<StretchSection> sections;
	for (int idx = 0; idx <= steps; ++idx)
	{
		sections.emplace_back(sectionAt(curve, static_cast<double>(idx) / steps));
		if (idx > 0)
		{
			sections[idx].station = sections[idx - 1].station + glm::distance(sections[idx - 1].position, sections[idx].position);
		}
	}
	return sections;
}

// triangles of the batch with specified look
std::vector<world_vertex> &batchFor(std::vector<StretchBatch> &batches, std::string_view const material, lighting_data const &lighting)
{
	for (auto &entry : batches)
	{
		if (entry.material == material && entry.lighting == lighting)
		{
			return entry.vertices;
		}
	}
	batches.emplace_back();
	batches.back().material = material;
	batches.back().lighting = lighting;
	return batches.back().vertices;
}

glm::dvec3 placeCorner(StretchSection const &section, section_corner const &corner)
{
	return section.position + section.left * corner.offset + world_geometry::up_at(section.position) * corner.height;
}

// a band of triangles between two lines running along the stretch, from a section to another.
// left, right: give the distance from the way, the height and the texture coordinate of each line at a section
template <class Left_, class Right_>
void addStrip(Stretch const &stretch, std::vector<world_vertex> &output, Left_ const &left, Right_ const &right, std::size_t const first, std::size_t const last)
{
	auto const &sections{stretch.sections};
	auto const texturelength{stretch.state.texturelength};
	for (auto idx{first}; idx < last && idx + 1 < sections.size(); ++idx)
	{
		auto const &here{sections[idx]};
		auto const &there{sections[idx + 1]};
		section_corner const left0{left(here)};
		section_corner const right0{right(here)};
		section_corner const left1{left(there)};
		section_corner const right1{right(there)};
		auto const leftstart{placeCorner(here, left0)};
		auto const rightstart{placeCorner(here, right0)};
		auto const leftend{placeCorner(there, left1)};
		auto const rightend{placeCorner(there, right1)};
		auto const facing{glm::cross(here.tangent, leftstart - rightstart)};
		glm::vec3 const normal{glm::length2(facing) < 1e-12 ? world_geometry::up_at(here.position) : glm::normalize(facing)};
		auto const texturestart{static_cast<float>(here.station / texturelength)};
		auto const textureend{static_cast<float>(there.station / texturelength)};
		addQuad(output, {leftstart, normal, {left0.texture, texturestart}}, {rightstart, normal, {right0.texture, texturestart}}, {leftend, normal, {left1.texture, textureend}}, {rightend, normal, {right1.texture, textureend}});
	}
}

// surface. the image is centered on the way, like it is on a road
void addStretchSurface(Stretch const &stretch, std::vector<StretchBatch> &batches)
{
	auto const &state{stretch.state};
	auto const whole{stretch.sections.size() - 1};
	auto const tile{static_cast<double>(texture_ratio(state.surface)) * state.texturelength};
	auto const along = [tile](double StretchEdges::*Edge) {
		return [tile, Edge](StretchSection const &Section) { return section_corner{Section.offsets.*Edge, 0.0, static_cast<float>(0.5 + Section.offsets.*Edge / tile)}; };
	};
	auto &surface{batchFor(batches, state.surface, lighting_data{})};
	auto const first{surface.size()};
	if (stretch.apart && state.median == road_node::median_type::gap)
	{
		// a roadway for each direction, with the ground showing between them
		addStrip(stretch, surface, along(&StretchEdges::forward), along(&StretchEdges::right), 0, whole);
		addStrip(stretch, surface, along(&StretchEdges::left), along(&StretchEdges::backward), 0, whole);
	}
	else
	{
		addStrip(stretch, surface, along(&StretchEdges::left), along(&StretchEdges::right), 0, whole);
	}
	if (state.textureangle.has_value())
	{
		flatten_texture(surface, first, tile, state.texturelength, *state.textureangle);
	}
}

// an island where the two directions part
void addStretchIsland(Stretch const &stretch, std::vector<StretchBatch> &batches)
{
	auto const &state{stretch.state};
	auto const whole{stretch.sections.size() - 1};
	auto const &from{state.arms[0]};
	auto const &to{state.arms[1]};
	double const height{state.kerbheight};
	auto const &material{usableMaterial(state.medianmaterial) ? state.medianmaterial : state.kerbmaterial};
	auto const tile{static_cast<double>(texture_ratio(material)) * state.texturelength};
	auto const widest{std::max(from.median, to.median)};
	auto &island{batchFor(batches, material, lighting_data{})};
	auto const corner = [](double StretchEdges::*Edge, double const Height, float const Texture) {
		return [Edge, Height, Texture](StretchSection const &Section) { return section_corner{Section.offsets.*Edge, Height, Texture}; };
	};
	auto const top{static_cast<float>(height / tile)};
	auto const across{static_cast<float>((height + widest) / tile)};
	addStrip(stretch, island, corner(&StretchEdges::backward, 0.0, 0.f), corner(&StretchEdges::backward, height, top), 0, whole);
	addStrip(stretch, island, corner(&StretchEdges::backward, height, top), corner(&StretchEdges::forward, height, across), 0, whole);
	addStrip(stretch, island, corner(&StretchEdges::forward, height, across), corner(&StretchEdges::forward, 0.0, static_cast<float>((2.0 * height + widest) / tile)), 0, whole);
}

// what lines the edges: the same the corners of a junction of more roads get. the right edge is the corner which starts
// at the first road, the left one is the corner which starts at the second road, so it's gone along backwards
void addStretchLining(Stretch const &stretch, std::vector<world_vertex> &output, edge_lining const &lining, int const side)
{
	auto const whole{stretch.sections.size() - 1};
	auto const sign{side == 0 ? -1.0 : 1.0};
	for (std::size_t band = 0; band + 1 < lining.profile.size(); ++band)
	{
		auto const corner = [side, sign](edge_point const &Point) {
			return [sign, Point, side](StretchSection const &Section) {
				auto const fraction{side == 0 ? Section.fraction : 1.0 - Section.fraction};
				auto const edge{side == 0 ? Section.offsets.right : Section.offsets.left};
				return section_corner{edge + sign * (Point.offset + Point.grow * fraction), Point.height + Point.sink * fraction, Point.texture};
			};
		};
		auto const inner{corner(lining.profile[band])};
		auto const outer{corner(lining.profile[band + 1])};
		if (side == 0)
		{
			addStrip(stretch, output, inner, outer, 0, whole);
		}
		else
		{
			addStrip(stretch, output, outer, inner, 0, whole);
		}
	}
}

// a line running at some distance from one of the edges
void paintLine(Stretch const &stretch, std::vector<world_vertex> &lines, double StretchEdges::*edge, double const shift, double const lanes, std::size_t const first, std::size_t const last)
{
	auto const side = [edge, shift, lanes](double const Half, float const Texture) {
		return [edge, shift, lanes, Half, Texture](StretchSection const &Section) {
			return section_corner{Section.offsets.*edge + shift + lanes * Section.offsets.lanewidth + Half, line_lift, Texture};
		};
	};
	addStrip(stretch, lines, side(0.5 * line_width, 0.f), side(-0.5 * line_width, 1.f), first, last);
}

// true if the roadway of a direction is wide enough at the section for the line on the far side of specified lane
bool hasRoom(StretchSection const &section, int const direction, int const lane)
{
	auto const &offsets{section.offsets};
	return (direction == 0 ? offsets.forward - offsets.right : offsets.left - offsets.backward) >= (lane + 0.5) * offsets.lanewidth;
}

// lines between the lanes of a direction, dashed. the lanes are counted from the middle of the road, so the ones
// both roads have run all the way; a line of a lane only one of them has starts where the roadway got wide enough for the lane
void paintLaneLines(Stretch const &stretch, std::vector<world_vertex> &lines, int const direction, int const lanes)
{
	auto const &sections{stretch.sections};
	auto const whole{sections.size() - 1};
	auto const edge{direction == 0 ? &StretchEdges::forward : &StretchEdges::backward};
	for (int lane = 1; lane < lanes; ++lane)
	{
		auto const shift{direction == 0 ? -lane : lane};
		for (std::size_t idx = 0; idx < whole; ++idx)
		{
			if (std::fmod(sections[idx].station, dash_period) >= dash_period / 3.0)
			{
				continue;
			}
			if (hasRoom(sections[idx], direction, lane) && hasRoom(sections[idx + 1], direction, lane))
			{
				paintLine(stretch, lines, edge, 0.0, shift, idx, idx + 1);
			}
		}
	}
}

// point of the edge of one of the roadways, a bit into what's between them
glm::dvec3 medianEdge(Stretch const &stretch, double const station, bool const left)
{
	auto const length{stretch.sections.back().station};
	auto const inset{edge_inset + 0.5 * line_width};
	auto const where{sectionAt(stretch.curve, std::clamp(station / length, 0.0, 1.0))};
	auto const gap{where.offsets.backward - where.offsets.forward};
	auto const margin{std::min(2.0 * inset, 0.5 * gap)};
	return where.position + where.left * (left ? where.offsets.backward - margin : where.offsets.forward + margin) + world_geometry::up_at(where.position) * line_lift;
}

// what's between the roadways is closed to the traffic: slanted stripes are led from one edge line to the other
void paintMedianStripes(Stretch const &stretch, std::vector<world_vertex> &lines)
{
	auto const length{stretch.sections.back().station};
	double const period{3.0};
	double const stripe{0.5};
	glm::vec3 const upwards{world_geometry::up_at(stretch.curve.p0)};
	auto const count{std::max(1, static_cast<int>(std::lround(length / period)))};
	auto const spacing{length / count};
	for (int index = 0; index < count; ++index)
	{
		auto const centre{(index + 0.5) * spacing};
		auto const middle{sectionAt(stretch.curve, std::clamp(centre / length, 0.0, 1.0))};
		auto const gap{middle.offsets.backward - middle.offsets.forward};
		if (gap < 1.0)
		{
			continue;
		}
		auto const slant{std::clamp(gap, 0.0, std::max(0.0, spacing - stripe - 0.25))};
		auto const station{centre - 0.5 * (slant + stripe)};
		auto const leftstart{medianEdge(stretch, station, true)};
		auto const leftend{medianEdge(stretch, station + stripe, true)};
		auto const rightstart{medianEdge(stretch, station + slant, false)};
		auto const rightend{medianEdge(stretch, station + slant + stripe, false)};
		addPaintedQuad(lines, upwards, leftstart, rightstart, leftend, rightend);
	}
}

void paintStretch(Stretch const &stretch, std::vector<StretchBatch> &batches)
{
	auto const &state{stretch.state};
	auto const &from{state.arms[0]};
	auto const &to{state.arms[1]};
	auto const whole{stretch.sections.size() - 1};
	auto &lines{batchFor(batches, "colored", markingPaint(state.markings))};
	auto const inset{edge_inset + 0.5 * line_width};
	paintLine(stretch, lines, &StretchEdges::right, inset, 0.0, 0, whole);
	paintLine(stretch, lines, &StretchEdges::left, -inset, 0.0, 0, whole);
	auto const forth{from.incoming > 0 || to.outgoing > 0};
	if (auto const back{from.outgoing > 0 || to.incoming > 0}; forth && back)
	{
		if (stretch.apart)
		{
			// each of the two roadways gets its edge line
			paintLine(stretch, lines, &StretchEdges::forward, -inset, 0.0, 0, whole);
			paintLine(stretch, lines, &StretchEdges::backward, inset, 0.0, 0, whole);
		}
		else
		{
			// traffic going opposite ways is kept apart with a double line
			auto const pair{0.5 * (line_width + line_spacing)};
			paintLine(stretch, lines, &StretchEdges::forward, pair, 0.0, 0, whole);
			paintLine(stretch, lines, &StretchEdges::forward, -pair, 0.0, 0, whole);
		}
	}
	paintLaneLines(stretch, lines, 0, std::max(from.incoming, to.outgoing));
	paintLaneLines(stretch, lines, 1, std::max(from.outgoing, to.incoming));
	if (stretch.apart && state.median == road_node::median_type::painted && stretch.sections.back().station > 0.0)
	{
		paintMedianStripes(stretch, lines);
	}
}

} // namespace

// geometry of a junction of two roads: a stretch of road, on which the lanes of one are led to the lanes of the other
std::vector<scene::shape_node> junction_node::create_transition_shapes() const
{
	std::vector<scene::shape_node> shapes;
	auto const &arms{m_state.arms};
	auto const &from{arms[0]};
	auto const &to{arms[1]};
	// the way from the first road to the second, which leaves and joins them the way they go
	auto const &p0{from.position};
	auto const &p3{to.position};
	auto const span{glm::distance(p0, p3)};
	if (span < 0.1)
	{
		return shapes;
	}
	auto const p1{p0 - flat(from.direction, p0) * (0.39 * span)};
	auto const p2{p3 - flat(to.direction, p3) * (0.39 * span)};
	// at the first road the lanes leading into the junction go the way the stretch does, at the second one it's the lanes leading out of it
	auto const width0{m_state.arm_width(0)};
	auto const width1{m_state.arm_width(1)};
	StretchEdges const start{-0.5 * width0, -0.5 * width0 + from.incoming * from.width, 0.5 * width0 - from.outgoing * from.width, 0.5 * width0, from.width};
	StretchEdges const end{-0.5 * width1, -0.5 * width1 + to.outgoing * to.width, 0.5 * width1 - to.incoming * to.width, 0.5 * width1, to.width};
	StretchCurve const curve{p0, p1, p2, p3, to.direction, start, end};
	Stretch const stretch{m_state, curve, stretchSections(curve, span), from.median > 0.f || to.median > 0.f};

	std::vector<StretchBatch> batches;
	if (m_state.surface != "none")
	{
		addStretchSurface(stretch, batches);
	}
	if (stretch.apart && m_state.median == road_node::median_type::island && (usableMaterial(m_state.medianmaterial) || (m_state.kerbs && usableMaterial(m_state.kerbmaterial))))
	{
		addStretchIsland(stretch, batches);
	}
	for (int side = 0; side < 2; ++side)
	{
		for (auto const &lining : edge_linings(m_state, arms[side].bank))
		{
			addStretchLining(stretch, batchFor(batches, lining.material, lighting_data{}), lining, side);
		}
	}
	if (m_state.markings != road_node::marking_colour::none)
	{
		paintStretch(stretch, batches);
	}

	for (auto &entry : batches)
	{
		if (entry.vertices.empty())
		{
			continue;
		}
		scene::shape_node shape;
		shape.make_terrain(GfxRenderer->Fetch_Material(entry.material), std::move(entry.vertices), glm::dvec3{0.0});
		shape.lighting(entry.lighting);
		shapes.emplace_back(std::move(shape));
	}
	return shapes;
}

namespace
{

// a fan of triangles spanned from the centre, with the image laid out flat over the ground the way it goes on the main road
void addJunctionSurface(std::vector<scene::shape_node> &shapes, junction_node::state const &state, std::vector<glm::dvec3> const &points)
{
	auto const &centre{state.centre};
	auto const tile{static_cast<double>(texture_ratio(state.surface)) * state.texturelength};
	auto const grain{junction_grain(state)};
	auto const across{left_of(grain.along)};
	auto const texturelength{static_cast<double>(state.texturelength)};
	// seen from above in the plan of the scenery: the world itself on the plane
	auto const origin{world_geometry::plan_xz(grain.origin)};
	auto const vertex = [&grain, &across, &origin, tile, texturelength](glm::dvec3 const &Point, glm::vec3 const &Normal) {
		auto const offset{world_geometry::plan_xz(Point) - origin};
		return world_vertex{Point, Normal, {static_cast<float>(0.5 + glm::dot(offset, across) / tile), static_cast<float>((grain.station + glm::dot(offset, grain.along)) / texturelength)}};
	};
	std::vector<world_vertex> vertices;
	for (std::size_t idx = 0; idx < points.size(); ++idx)
	{
		auto const &current{points[idx]};
		auto const &next{points[(idx + 1) % points.size()]};
		auto normal{glm::cross(current - centre, next - centre)};
		if (glm::length2(normal) < 1e-12)
		{
			continue;
		}
		glm::vec3 const facing{glm::normalize(normal)};
		vertices.emplace_back(vertex(centre, facing));
		vertices.emplace_back(vertex(current, facing));
		vertices.emplace_back(vertex(next, facing));
	}
	if (state.textureangle.has_value())
	{
		// laid over the world the way the roads joined to it are, so the image goes on across the junction without a seam
		flatten_texture(vertices, 0, tile, state.texturelength, *state.textureangle);
	}
	if (false == vertices.empty())
	{
		scene::shape_node shape;
		shape.make_terrain(GfxRenderer->Fetch_Material(state.surface), std::move(vertices), glm::dvec3{0.0});
		shapes.emplace_back(std::move(shape));
	}
}

// triangles of what lines the corners, gathered for each material, in the order the materials come up
using LinedTriangles = std::vector<std::pair<std::string, std::vector<world_vertex>>>;

std::vector<world_vertex> &trianglesFor(LinedTriangles &lined, std::string const &name)
{
	for (auto &[material, triangles] : lined)
	{
		if (material == name)
		{
			return triangles;
		}
	}
	lined.emplace_back(name, std::vector<world_vertex>{});
	return lined.back().second;
}

// the way out of the surface at each point of the corner. at its ends it's the way across the roads there,
// so what lines the corner meets what the roads have along their edges
std::vector<glm::dvec3> cornerOutwards(std::vector<glm::dvec3> const &corner, junction_node::arm_data const &arm, junction_node::arm_data const &next)
{
	std::vector<glm::dvec3> outwards(corner.size());
	outwards.front() = flat(left_of(arm.direction), corner.front());
	outwards.back() = -flat(left_of(next.direction), corner.back());
	for (std::size_t point = 1; point + 1 < corner.size(); ++point)
	{
		// going around the junction the surface is on the left, and the way out of it on the right
		auto const along{world_geometry::plan_xz(corner[point + 1]) - world_geometry::plan_xz(corner[point - 1])};
		outwards[point] = (glm::length(along) > 1e-9 ? -flat(left_of(glm::normalize(along)), corner[point]) : outwards[point - 1]);
	}
	return outwards;
}

double cornerLength(std::vector<glm::dvec3> const &corner)
{
	double total{0.0};
	for (std::size_t point = 0; point + 1 < corner.size(); ++point)
	{
		total += glm::distance(corner[point], corner[point + 1]);
	}
	return total;
}

// carries the profile of what lines a corner around it. total: length of the corner
void addCornerLining(std::vector<world_vertex> &vertices, std::vector<edge_point> const &profile, std::vector<glm::dvec3> const &corner, std::vector<glm::dvec3> const &outwards, double const total, float const texturelength)
{
	double station{0.0};
	for (std::size_t point = 0; point + 1 < corner.size(); ++point)
	{
		auto const length{glm::distance(corner[point], corner[point + 1])};
		auto const tangent{corner[point + 1] - corner[point]};
		auto const texturestart{static_cast<float>(station / texturelength)};
		auto const textureend{static_cast<float>((station + length) / texturelength)};
		auto const fractionstart{total > 0.0 ? station / total : 0.0};
		auto const fractionend{total > 0.0 ? (station + length) / total : 0.0};
		auto const upstart{world_geometry::up_at(corner[point])};
		auto const upend{world_geometry::up_at(corner[point + 1])};
		for (std::size_t band = 0; band + 1 < profile.size(); ++band)
		{
			auto const &inner{profile[band]};
			auto const &outer{profile[band + 1]};
			auto const leftstart{corner[point] + outwards[point] * (inner.offset + inner.grow * fractionstart) + upstart * (inner.height + inner.sink * fractionstart)};
			auto const rightstart{corner[point] + outwards[point] * (outer.offset + outer.grow * fractionstart) + upstart * (outer.height + outer.sink * fractionstart)};
			auto const leftend{corner[point + 1] + outwards[point + 1] * (inner.offset + inner.grow * fractionend) + upend * (inner.height + inner.sink * fractionend)};
			auto const rightend{corner[point + 1] + outwards[point + 1] * (outer.offset + outer.grow * fractionend) + upend * (outer.height + outer.sink * fractionend)};
			auto facing{glm::cross(tangent, leftstart - rightstart)};
			glm::vec3 const normal{glm::length2(facing) < 1e-12 ? upstart : glm::normalize(facing)};
			addQuad(vertices, {leftstart, normal, {inner.texture, texturestart}}, {rightstart, normal, {outer.texture, texturestart}}, {leftend, normal, {inner.texture, textureend}}, {rightend, normal, {outer.texture, textureend}});
		}
		station += length;
	}
}

// the corners are lined the way the edges of a road are, so the kerbs, the shoulders, the sidewalks and the banks of the roads carry on around the junction
void addJunctionLinings(std::vector<scene::shape_node> &shapes, junction_node::state const &state, std::vector<std::vector<glm::dvec3>> const &corners)
{
	auto const order{state.arm_order()};
	LinedTriangles lined;
	for (std::size_t idx = 0; idx < corners.size() && idx < order.size(); ++idx)
	{
		auto const &corner{corners[idx]};
		if (corner.size() < 2)
		{
			continue;
		}
		auto const &arm{state.arms[order[idx]]};
		auto const outwards{cornerOutwards(corner, arm, state.arms[order[(idx + 1) % order.size()]])};
		auto const total{cornerLength(corner)};
		// the bank of the corner is the one set for the road the corner starts at
		for (auto const &lining : edge_linings(state, arm.bank))
		{
			addCornerLining(trianglesFor(lined, lining.material), lining.profile, corner, outwards, total, state.texturelength);
		}
	}
	for (auto &[material, triangles] : lined)
	{
		if (triangles.empty())
		{
			continue;
		}
		scene::shape_node shape;
		shape.make_terrain(GfxRenderer->Fetch_Material(material), std::move(triangles), glm::dvec3{0.0});
		shapes.emplace_back(std::move(shape));
	}
}

// over the surface along the vertical at the centre, which is the y of the world on the plane only
struct MarkingLift
{
	glm::dvec3 lift;
	glm::vec3 upwards;
};

// a stop line: across the lanes leading into the junction, right where the road ends
void paintStopLine(std::vector<world_vertex> &vertices, junction_node::arm_data const &arm, double const armwidth, MarkingLift const &over)
{
	auto const &[lift, upwards]{over};
	auto const across{flat(left_of(arm.direction), arm.position)};
	auto const inwards{-flat(arm.direction, arm.position)};
	auto const halfwidth{0.5 * armwidth};
	auto const from{arm.position + across * (halfwidth - static_cast<double>(arm.incoming) * arm.width + 0.5 * line_width) + lift};
	auto const to{arm.position + across * (halfwidth - edge_inset - line_width) + lift};
	auto const leftstart{from + inwards * (stopline_inset + stopline_width)};
	auto const rightstart{from + inwards * stopline_inset};
	auto const leftend{to + inwards * (stopline_inset + stopline_width)};
	auto const rightend{to + inwards * stopline_inset};
	addPaintedQuad(vertices, upwards, leftstart, rightstart, leftend, rightend);
}

// a pedestrian crossing: stripes laid the way the road goes, side by side across it, past the place for a stop line
void paintCrosswalk(std::vector<world_vertex> &vertices, junction_node::arm_data const &arm, double const armwidth, MarkingLift const &over)
{
	auto const &[lift, upwards]{over};
	auto const across{flat(left_of(arm.direction), arm.position)};
	auto const inwards{-flat(arm.direction, arm.position)};
	auto const reach{0.5 * armwidth - edge_inset};
	auto const stripes{std::max(1, static_cast<int>(std::floor((2.0 * reach + stopline_width) / (2.0 * stopline_width))))};
	auto const first{-0.5 * (stripes * 2 - 1) * stopline_width};
	for (int stripe = 0; stripe < stripes; ++stripe)
	{
		auto const offset{first + stripe * 2.0 * stopline_width};
		auto const from{arm.position + across * offset + lift};
		auto const to{arm.position + across * (offset + stopline_width) + lift};
		auto const leftstart{from + inwards * (crosswalk_inset + arm.crosswalk)};
		auto const rightstart{from + inwards * crosswalk_inset};
		auto const leftend{to + inwards * (crosswalk_inset + arm.crosswalk)};
		auto const rightend{to + inwards * crosswalk_inset};
		addPaintedQuad(vertices, upwards, leftstart, rightstart, leftend, rightend);
	}
}

// the way from a point of the edge towards the centre
glm::dvec3 inwardsAt(glm::dvec3 const &point, glm::dvec3 const &centre)
{
	auto const direction{world_geometry::level_vector(point, centre - point)};
	return glm::length2(direction) > 1e-12 ? glm::normalize(direction) : glm::dvec3{0.0};
}

// an edge line carried around the corner
void paintCorner(std::vector<world_vertex> &vertices, std::vector<glm::dvec3> const &corner, glm::dvec3 const &centre, MarkingLift const &over)
{
	auto const &[lift, upwards]{over};
	for (std::size_t idx = 0; idx + 1 < corner.size(); ++idx)
	{
		// the line keeps its distance from the edge, on the side of the centre
		auto const outer0{corner[idx] + inwardsAt(corner[idx], centre) * edge_inset + lift};
		auto const inner0{corner[idx] + inwardsAt(corner[idx], centre) * (edge_inset + line_width) + lift};
		auto const outer1{corner[idx + 1] + inwardsAt(corner[idx + 1], centre) * edge_inset + lift};
		auto const inner1{corner[idx + 1] + inwardsAt(corner[idx + 1], centre) * (edge_inset + line_width) + lift};
		world_vertex const innerstart{inner0, upwards, {0.f, 0.f}};
		world_vertex const outerstart{outer0, upwards, {1.f, 0.f}};
		world_vertex const outerend{outer1, upwards, {1.f, 1.f}};
		world_vertex const innerend{inner1, upwards, {0.f, 1.f}};
		// the corners are listed going around the junction the way which makes these face up
		vertices.push_back(innerstart);
		vertices.push_back(outerstart);
		vertices.push_back(outerend);
		vertices.push_back(innerstart);
		vertices.push_back(outerend);
		vertices.push_back(innerend);
	}
}

void addJunctionMarkings(std::vector<scene::shape_node> &shapes, junction_node::state const &state, std::vector<std::vector<glm::dvec3>> const &corners)
{
	std::vector<world_vertex> vertices;
	auto const &centre{state.centre};
	MarkingLift const over{world_geometry::up_at(centre) * line_lift, glm::vec3{world_geometry::up_at(centre)}};
	auto const &arms{state.arms};
	for (std::size_t arm = 0; arm < arms.size(); ++arm)
	{
		if (false == arms[arm].stopline || arms[arm].incoming < 1)
		{
			continue;
		}
		paintStopLine(vertices, arms[arm], state.arm_width(arm), over);
	}
	for (std::size_t arm = 0; arm < arms.size(); ++arm)
	{
		if (arms[arm].crosswalk <= 0.f)
		{
			continue;
		}
		paintCrosswalk(vertices, arms[arm], state.arm_width(arm), over);
	}
	for (auto const &corner : corners)
	{
		paintCorner(vertices, corner, centre, over);
	}
	if (false == vertices.empty())
	{
		scene::shape_node shape;
		shape.make_terrain(GfxRenderer->Fetch_Material("colored"), std::move(vertices), glm::dvec3{0.0});
		shape.lighting(markingPaint(state.markings));
		shapes.emplace_back(std::move(shape));
	}
}

} // namespace

// generates geometry of the surface
std::vector<scene::shape_node> junction_node::create_shapes() const
{
	if (m_state.arms.size() == 2)
	{
		// where a road changes its lanes it's drawn as a stretch of that road
		return create_transition_shapes();
	}
	std::vector<scene::shape_node> shapes;
	std::vector<std::vector<glm::dvec3>> corners;
	auto const points{m_state.outline(&corners)};
	if (points.size() < 3)
	{
		return shapes;
	}
	if (m_state.surface != "none")
	{
		addJunctionSurface(shapes, m_state, points);
	}
	addJunctionLinings(shapes, m_state, corners);
	if (m_state.markings != road_node::marking_colour::none)
	{
		addJunctionMarkings(shapes, m_state, corners);
	}
	return shapes;
}

void junction_node::show()
{
	if (m_merged)
	{
		// the surface is a part of the scene for good, what stands beside the roads is taken down by hide() all the same
		show_furniture();
		return;
	}
	if (m_shapes.shown())
	{
		return;
	}
	m_shapes.show(create_shapes(), location());
	show_furniture();
}

void junction_node::hide()
{
	m_shapes.hide();
	junction_furniture::Hide(m_furniture);
}

void junction_node::show_furniture()
{
	junction_furniture::Hide(m_furniture);
	if (m_editorremoved)
	{
		return;
	}
	m_furniture = junction_furniture::Show(junction_furniture::PiecesOf(m_state));
	// the lamps before the first step of the simulation, and in the editor, where the time stands still
	auto const program{junction_signals::MakeProgram(signalArms(m_state), m_state.green)};
	auto const time{programTime()};
	auto const night{junction_signals::AtNight(simulation::Time.data().wHour)};
	for (auto const &piece : m_furniture)
	{
		if (piece.lights)
		{
			junction_furniture::Light(*piece.instance, piece.left ? junction_signals::LeftAspectOf(program, piece.arm, time, night) : junction_signals::AspectOf(program, piece.arm, time, night));
		}
	}
	m_aspects.clear();
}

bool junction_node::owns(scene::basic_node const *Node) const
{
	return Node != nullptr && std::ranges::any_of(m_furniture, [Node](furniture_data const &Piece) { return static_cast<scene::basic_node const *>(Piece.instance) == Node; });
}

// creates a path through the junction from provided definition and registers it with the simulation
TTrack *junction_node::create_track(std::string const &Definition, std::size_t const Index)
{
	cParser parser(Definition, cParser::buffer_TEXT);
	scene::node_data nodedata;
	nodedata.range_max = -1.0;
	nodedata.name = (m_name.empty() ? std::string{} : std::format("{}:way{}", m_name, Index + 1));
	nodedata.type = "track";
	auto made{std::make_unique<TTrack>(nodedata)};
	{
		// its points are in the world already, as those of the roads (road_node::create_track()): the placement of the scenery being
		// read (world.planet) isn't applied to them a second time
		world_geometry::PlacementPause const pause;
		made->Load(&parser, glm::dvec3{0.0});
	}
	auto *track{made.release()}; // the table owns it
	track->m_road = this;
	// NOTE: the table points the name at the newest path, which is what a junction made anew in the editor needs
	simulation::Paths.insert(track);
	simulation::Region->insert_and_register(track);
	return track;
}

float junction_node::radius_() const
{
	float radius{0.f};
	for (std::size_t arm = 0; arm < m_state.arms.size(); ++arm)
	{
		radius = std::max(radius, static_cast<float>(glm::distance(m_state.arms[arm].position, m_state.centre) + 0.5 * m_state.arm_width(arm)));
	}
	return radius;
}

namespace
{

// the ways the lane leading into the junction can be left by, when they're given
void write_turns(std::ostream &output, std::size_t const arm, std::size_t const lane, int const turns)
{
	if (turns != 0)
	{
		output << "turns " << arm << ' ' << lane << ' ';
		output << ((turns & junction_node::turn_left) != 0 ? "l" : "") << ((turns & junction_node::turn_straight) != 0 ? "s" : "") << ((turns & junction_node::turn_right) != 0 ? "r" : "") << ' ';
	}
}

// what the arm of the given number has of its own past its place and its lanes
void write_arm(std::ostream &output, std::size_t const arm, junction_node::arm_data const &data)
{
	if (data.stopline)
	{
		output << "stopline " << arm << ' ';
	}
	if (data.median > 0.f)
	{
		output << "armmedian " << arm << ' ' << data.median << ' ';
	}
	if (data.crosswalk > 0.f)
	{
		output << "crosswalk " << arm << ' ' << data.crosswalk << ' ';
	}
	if (auto const &bank{data.bank}; bank.set)
	{
		output << "cornerbank " << arm << ' ' << bank.width[0] << ' ' << bank.drop[0] << ' ' << bank.width[1] << ' ' << bank.drop[1] << ' ';
	}
	if (auto const priority{data.priority}; priority != junction_node::right_of_way::none)
	{
		auto const *otherword{priority == junction_node::right_of_way::yield ? "yield" : "stop"};
		output << "priority " << arm << ' ' << (priority == junction_node::right_of_way::priority ? "main" : otherword) << ' ';
	}
	for (std::size_t lane = 0; lane < data.turns.size(); ++lane)
	{
		write_turns(output, arm, lane + 1, data.turns[lane]);
	}
}

} // namespace

// export() subclass details, sends basic content of the class in legacy (text) format to provided stream
void junction_node::export_as_text_(std::ostream &Output) const
{
	Output << "junction ";
	auto const precision{Output.precision(std::numeric_limits<double>::digits10)};
	Output << m_state.centre.x << ' ' << m_state.centre.y << ' ' << m_state.centre.z << ' ';
	for (auto const &arm : m_state.arms)
	{
		Output << "arm " << arm.position.x << ' ' << arm.position.y << ' ' << arm.position.z << ' ' << arm.direction.x << ' ' << arm.direction.y << ' ' << arm.incoming << ' ' << arm.outgoing << ' ' << arm.width << ' ';
	}
	Output.precision(precision);
	Output << "surface " << m_state.surface << ' ' << "texlength " << m_state.texturelength << ' ' << "markings "
	       << marking_word(m_state.markings) << ' ';
	if (m_state.textureangle.has_value())
	{
		Output << "texangle " << *m_state.textureangle << ' ';
	}
	if (m_state.side.type != road_node::side_type::none)
	{
		Output << "side " << (m_state.side.type == road_node::side_type::shoulder ? "shoulder" : "sidewalk") << ' ' << m_state.side.width << ' ' << (m_state.side.material.empty() ? "none" : m_state.side.material) << ' ' << "kerb " << m_state.kerbheight << ' '
		       << "slope " << m_state.slope.x << ' ' << m_state.slope.y << ' ';
	}
	if (m_state.kerbs)
	{
		Output << "kerbs " << m_state.kerbwidth << ' ' << m_state.kerbmaterial << ' ';
		if (m_state.side.type == road_node::side_type::none)
		{
			Output << "kerb " << m_state.kerbheight << ' ';
		}
	}
	if (m_state.control == traffic_control::signs)
	{
		Output << "signs ";
	}
	else if (m_state.control == traffic_control::lights)
	{
		Output << "lights " << m_state.green << ' ';
	}
	for (std::size_t arm = 0; arm < m_state.arms.size(); ++arm)
	{
		write_arm(Output, arm + 1, m_state.arms[arm]);
	}
	if (m_state.bankmaterial != "none")
	{
		Output << "bankmaterial " << m_state.bankmaterial << ' ';
	}
	if (m_state.arms.size() == 2 && (m_state.arms[0].median > 0.f || m_state.arms[1].median > 0.f))
	{
		Output << "median " << median_word(m_state.median) << ' ';
		Output << m_state.medianmaterial << ' ';
	}
	Output << "velocity " << m_state.velocity << ' ' << "friction " << m_state.friction << ' ' << "environment " << m_state.environment << ' ';
	Output << "endjunction"
	       << "\n";
}

// creates a path for the vehicles and registers it with the simulation
TTrack *road_node::create_track(std::string const &Name, segment_data const &Path, float const Width, float const Velocity)
{
	auto const &start{Path.points[segment_data::point::start]};
	auto const &control1{Path.points[segment_data::point::control1]};
	auto const &control2{Path.points[segment_data::point::control2]};
	auto const &end{Path.points[segment_data::point::end]};
	// the path is put together the way the scenery defines an invisible road, to have it set up by the code which loads these
	std::ostringstream text;
	text.precision(std::numeric_limits<double>::digits10);
	text << "road " << glm::distance(start, end) << ' ' << Width << ' ' << m_state.friction << ' ' << m_state.sounddistance << ' ' << m_state.quality << " 0 " << m_state.environment << " unvis " << start.x << ' ' << start.y << ' ' << start.z << ' ' << Path.rolls[0] << ' '
	     << control1.x << ' ' << control1.y << ' ' << control1.z << ' ' << control2.x << ' ' << control2.y << ' ' << control2.z << ' ' << end.x << ' ' << end.y << ' ' << end.z << ' ' << Path.rolls[1] << ' ' << Path.radius << ' ';
	if (Velocity > 0.f)
	{
		text << "velocity " << Velocity << ' ';
	}
	text << "endtrack";

	return create_track(Name, text.str());
}

// creates a path for the vehicles from its definition and registers it with the simulation
TTrack *road_node::create_track(std::string_view const Name, std::string const &Definition)
{
	cParser parser(Definition, cParser::buffer_TEXT);
	scene::node_data nodedata;
	nodedata.range_max = -1.0;
	nodedata.name = Name;
	nodedata.type = "track";
	auto made{std::make_unique<TTrack>(nodedata)};
	{
		// the path is made of the points of the road, which are in the world already: the placement of the scenery being read
		// (world.planet) isn't applied to them a second time
		world_geometry::PlacementPause const pause;
		made->Load(&parser, glm::dvec3{0.0});
	}
	auto *track{made.release()}; // the table owns it
	track->m_road = this;
	// NOTE: the table points the name at the newest path, which is what a road made anew in the editor needs
	if (false == simulation::Paths.insert(track) && false == m_editorremoved && false == dirty())
	{
		ErrorLog("Bad scenario: duplicate track name \"" + track->name() + "\" generated for a road");
	}
	simulation::Region->insert_and_register(track);
	return track;
}

// radius() subclass details, calculates node's bounding radius
float road_node::radius_() const
{
	auto reach{static_cast<double>(m_state.slope.x)};
	for (auto const &bank : m_state.banks)
	{
		if (bank.set)
		{
			reach = std::max(reach, static_cast<double>(std::max(bank.width[0], bank.width[1])));
		}
	}
	for (auto const &barrier : m_state.barriers)
	{
		// a barrier can be led away from the road at its ends
		reach = std::max(reach, barrier.offset + 2.0 - m_state.kerbwidth - std::max(m_state.sides[0].width, m_state.sides[1].width));
	}
	auto aside{0.0};
	// the ones of the other pieces which reach over to this one too
	for (auto const &bay : bays())
	{
		aside = std::max(aside, bay.depth);
	}
	reach += aside;
	return static_cast<float>(0.5 * m_state.length() + 0.5 * std::max(m_state.span(0.0), m_state.span(1.0)) + m_state.kerbwidth + std::max(m_state.sides[0].width, m_state.sides[1].width) + reach);
}

namespace
{

constexpr std::array<char const *, 2> side_names{"left", "right"};

// what the lanes of the road have of their own, and the ways between them which aren't the usual ones
void write_lanes(std::ostream &output, road_node::state const &road)
{
	for (std::size_t lane = 0; lane < road.lanes.size(); ++lane)
	{
		if (road.lanes[lane].width != road.lanewidth)
		{
			output << "lane " << road.lane_id(lane) << " width " << road.lanes[lane].width << ' ';
		}
		if (road.lanes[lane].velocity != road.velocity)
		{
			output << "lane " << road.lane_id(lane) << " velocity " << road.lanes[lane].velocity << ' ';
		}
	}
	for (std::size_t boundary = 0; boundary < road.changes.size(); ++boundary)
	{
		if (road.changes[boundary] == road.default_change(boundary))
		{
			continue;
		}
		output << "change " << road.lane_id(boundary) << ' ' << road.lane_id(boundary + 1) << ' ' << change_word(road.changes[boundary]) << ' ';
	}
}

// the shoulders and the sidewalks of the road
void write_sides(std::ostream &output, road_node::state const &road)
{
	for (int side = 0; side < 2; ++side)
	{
		auto const &data{road.sides[side]};
		if (data.type == road_node::side_type::none)
		{
			continue;
		}
		output << "side " << side_names[side] << ' ' << (data.type == road_node::side_type::shoulder ? "shoulder" : "sidewalk") << ' ' << data.width << ' ' << (data.material.empty() ? "none" : data.material) << ' ';
	}
}

// the banks of the road
void write_banks(std::ostream &output, road_node::state const &road)
{
	for (int side = 0; side < 2; ++side)
	{
		auto const &bank{road.banks[side]};
		if (bank.set)
		{
			output << "bank " << side_names[side] << ' ' << bank.width[0] << ' ' << bank.drop[0] << ' ' << bank.width[1] << ' ' << bank.drop[1] << ' ';
		}
	}
}

} // namespace

// export() subclass details, sends basic content of the class in legacy (text) format to provided stream
void road_node::export_as_text_(std::ostream &Output) const
{
	auto const &road{m_state};
	Output << "road ";
	// axis
	auto const precision{Output.precision(std::numeric_limits<double>::digits10)};
	Output << road.axis.points[segment_data::point::start].x << ' ' << road.axis.points[segment_data::point::start].y << ' ' << road.axis.points[segment_data::point::start].z << ' ' << road.axis.rolls[0] << ' '
	       << road.axis.points[segment_data::point::control1].x << ' ' << road.axis.points[segment_data::point::control1].y << ' ' << road.axis.points[segment_data::point::control1].z << ' '
	       << road.axis.points[segment_data::point::control2].x << ' ' << road.axis.points[segment_data::point::control2].y << ' ' << road.axis.points[segment_data::point::control2].z << ' '
	       << road.axis.points[segment_data::point::end].x << ' ' << road.axis.points[segment_data::point::end].y << ' ' << road.axis.points[segment_data::point::end].z << ' ' << road.axis.rolls[1] << ' '
	       << road.axis.radius << ' ';
	Output.precision(precision);
	// lanes
	Output << "lanes " << road.lanes_at(0, true) << ' ' << road.lanes_at(0, false) << ' ';
	if (road.changing())
	{
		Output << "lanesto " << road.lanes_at(1, true) << ' ' << road.lanes_at(1, false) << ' ';
	}
	Output << "width " << road.lanewidth << ' ';
	if (road.taper[0] != 1.f || road.taper[1] != 1.f)
	{
		Output << "taper " << road.taper[0] << ' ' << road.taper[1] << ' ';
	}
	if (road.velocity > 0.f)
	{
		Output << "velocity " << road.velocity << ' ';
	}
	write_lanes(Output, road);
	// appearance
	Output << "surface " << road.surface << ' ' << "texlength " << road.texturelength << ' ';
	if (road.textureangle.has_value())
	{
		Output << "texangle " << *road.textureangle << ' ';
	}
	Output << road_surface::entry(road.surfacetype);
	write_sides(Output, road);
	Output << "kerb " << road.kerbheight << ' ' << "slope " << road.slope.x << ' ' << road.slope.y << ' ' << "markings " << marking_word(road.markings) << ' ';
	// properties passed on to the lanes
	Output << "friction " << road.friction << ' ' << "environment " << road.environment << ' ';
	if (road.weight != 100.f)
	{
		Output << "weight " << road.weight << ' ';
	}
	if (road.median.width[0] > 0.f || road.median.width[1] > 0.f)
	{
		Output << "median " << median_word(road.median.type) << ' ';
		Output << road.median.width[0] << ' ' << road.median.width[1] << ' ' << road.median.material << ' ';
		if (road.median.round[0] > 0.f || road.median.round[1] > 0.f)
		{
			Output << "medianround " << road.median.round[0] << ' ' << road.median.round[1] << ' ';
		}
	}
	if (road.kerbs[0] || road.kerbs[1])
	{
		Output << "kerbs " << kerbs_word(road.kerbs[0], road.kerbs[1]) << ' ' << road.kerbwidth << ' ' << road.kerbmaterial << ' ';
	}
	write_banks(Output, road);
	if (road.bankmaterial != "none")
	{
		Output << "bankmaterial " << road.bankmaterial << ' ';
	}
	if (road.roundabout)
	{
		Output << "roundabout ";
	}
	if (road.crossing)
	{
		Output << "crossing ";
	}
	if (road.rough > 0.f)
	{
		Output << "rough " << road.rough << ' ' << road.roughscale << ' ';
	}
	for (auto const &barrier : road.barriers)
	{
		Output << "barrier " << road_barrier::format(barrier) << ' ';
	}
	for (auto const &bay : road.busbays)
	{
		Output << "busbay " << road_busbay::format(bay) << ' ';
	}
	for (auto const &bridge : road.bridges)
	{
		Output << "bridge " << road_bridge::format(bridge) << ' ';
	}
	// footer
	Output << "endroad"
	       << "\n";
}

// legacy style initialization, to be performed when the tracks are already joined
void road_table::InitLanes() const
{
	// the pieces which gain or lose lanes lead the ones they have at one end to the ones they have at the other; the lanes of the pieces
	// laid over a level crossing go onto its surface, the tracks being there now
	for (auto *road : m_items)
	{
		if (road != nullptr)
		{
			road->fit_lanes();
			road->create_links();
		}
	}
}

// legacy style initialization, to be performed when the junctions are done
void road_table::InitRoads() const
{
	for (auto *road : m_items)
	{
		if (road != nullptr)
		{
			road->close_ends();
		}
	}
}

void road_table::update(double const Deltatime) const
{
	// the bays only: there's nothing to be done for the rest of the roads
	for (auto *road : busbay_roads())
	{
		if (false == road->m_editorremoved)
		{
			road->update_busbays(Deltatime);
		}
	}
}

bool road_table::busstop_holds(TDynamicObject const &Vehicle) const
{
	return std::ranges::any_of(busbay_roads(), [&Vehicle](road_node const *Road) { return false == Road->m_editorremoved && Road->busstop_holds(Vehicle); });
}

// generates geometry of the roads and puts it in the scene
void road_table::create_geometry(scene::scratch_data &Scratchpad) const
{
	if (simulation::Region == nullptr)
	{
		return;
	}
	for (auto *road : m_items)
	{
		if (road == nullptr)
		{
			continue;
		}
		if (Global.editor_session)
		{
			// scenery opened for editing: the road keeps its geometry apart, so it can be changed later.
			road->show();
			continue;
		}
		// otherwise the geometry joins the rest of the scenery, which lets it be drawn along with it at no extra cost
		for (auto const &shape : road->create_shapes())
		{
			// it's already where it belongs, so the placement set by the scenery isn't to be applied to it
			simulation::Region->insert(shape, Scratchpad, false);
		}
		road->merged(true);
	}
}

// legacy style initialization, to be performed when the tracks are joined, ahead of the roads
void junction_table::InitJunctions() const
{
	for (auto *junction : m_items)
	{
		if (junction != nullptr)
		{
			junction->create_links();
		}
	}
}

// to be called with each step of the simulation
void junction_table::update(double const Deltatime) const
{
	for (auto *junction : m_items)
	{
		if (junction != nullptr && false == junction->m_editorremoved)
		{
			junction->update(Deltatime);
		}
	}
}

// generates geometry of the junctions and puts it in the scene
void junction_table::create_geometry(scene::scratch_data &Scratchpad) const
{
	if (simulation::Region == nullptr)
	{
		return;
	}
	for (auto *junction : m_items)
	{
		if (junction == nullptr)
		{
			continue;
		}
		if (Global.editor_session)
		{
			junction->show();
			continue;
		}
		for (auto const &shape : junction->create_shapes())
		{
			simulation::Region->insert(shape, Scratchpad, false);
		}
		junction->merged(true);
		junction->show_furniture();
	}
}

junction_node *junction_table::of_model(scene::basic_node const *Node) const
{
	auto const found{std::ranges::find_if(m_items, [Node](junction_node const *Junction) { return Junction != nullptr && Junction->owns(Node); })};
	return found != m_items.end() ? *found : nullptr;
}

//---------------------------------------------------------------------------

namespace
{

// where a submodel lies: Matrix with the one of its own, if it has one
glm::dmat4 submodel_matrix(TSubModel const &Submodel, glm::dmat4 const &Matrix)
{
	if ((Submodel.iFlags & 0xC000) && Submodel.GetMatrix() != nullptr)
		return Matrix * glm::dmat4(glm::make_mat4(Submodel.GetMatrix()->readArray()));
	return Matrix;
}

// true if the submodel is made of triangles which are there to be looked at
bool has_triangles(TSubModel const &Submodel)
{
	return Submodel.eType == GL_TRIANGLES && Submodel.m_geometry.handle != null_handle;
}

// the corners of the triangles of a submodel, its siblings and its children, in the world: as the gauge check takes them
template <typename Visitor_> void model_corners(TSubModel *Submodel, glm::dmat4 const &Matrix, Visitor_ const &Visit)
{
	for (auto *submodel = Submodel; submodel != nullptr; submodel = submodel->NextGet())
	{
		if (submodel->iVisible == 0)
			continue;
		auto const matrix{submodel_matrix(*submodel, Matrix)};
		if (has_triangles(*submodel))
			for (auto const &vertex : GfxRenderer->Vertices(submodel->m_geometry.handle))
				Visit(glm::dvec3(matrix * glm::dvec4(glm::dvec3(vertex.position), 1.0)));
		model_corners(submodel->ChildGet(), matrix, Visit);
	}
}

// the triangles of a submodel alone, in the world
template <typename Visitor_> void submodel_triangles(TSubModel const &Submodel, glm::dmat4 const &Matrix, Visitor_ const &Visit)
{
	auto const &vertices{GfxRenderer->Vertices(Submodel.m_geometry.handle)};
	auto const &indices{GfxRenderer->Indices(Submodel.m_geometry.handle)};
	auto const at = [&vertices, &Matrix](std::size_t const Index) { return glm::dvec3(Matrix * glm::dvec4(glm::dvec3(vertices[Index].position), 1.0)); };
	if (indices.empty())
	{
		for (std::size_t i = 0; i + 2 < vertices.size(); i += 3)
			Visit(at(i), at(i + 1), at(i + 2));
		return;
	}
	for (std::size_t i = 0; i + 2 < indices.size(); i += 3)
		Visit(at(indices[i]), at(indices[i + 1]), at(indices[i + 2]));
}

// the triangles of a submodel, its siblings and its children, in the world
template <typename Visitor_> void model_triangles(TSubModel *Submodel, glm::dmat4 const &Matrix, Visitor_ const &Visit)
{
	for (auto *submodel = Submodel; submodel != nullptr; submodel = submodel->NextGet())
	{
		if (submodel->iVisible == 0)
			continue;
		auto const matrix{submodel_matrix(*submodel, Matrix)};
		if (has_triangles(*submodel))
			submodel_triangles(*submodel, matrix, Visit);
		model_triangles(submodel->ChildGet(), matrix, Visit);
	}
}

// a triangle of a panel lying flat may be a part of its top, whichever way the model winds it
void panel_face(glm::dvec3 const &A, glm::dvec3 const &B, glm::dvec3 const &C, road_crossing::panel &Panel)
{
	if (auto const normal{glm::cross(B - A, C - A)}; glm::length(normal) < 1e-9 || std::abs(normal.y) < 0.7 * glm::length(normal))
		return;
	std::array const face{A, B, C};
	Panel.faces.push_back(face);
}

// true if the triangle lies over the place, more than a centimetre above it
bool lies_over(std::array<glm::dvec3, 3> const &Face, glm::dvec3 const &Place)
{
	auto const &[a, b, c]{Face};
	auto const d{(b.z - c.z) * (a.x - c.x) + (c.x - b.x) * (a.z - c.z)};
	if (std::abs(d) < 1e-14)
		return false;
	auto const u{((b.z - c.z) * (Place.x - c.x) + (c.x - b.x) * (Place.z - c.z)) / d};
	auto const v{((c.z - a.z) * (Place.x - c.x) + (a.x - c.x) * (Place.z - c.z)) / d};
	if (u < -1e-9 || v < -1e-9 || 1.0 - u - v < -1e-9)
		return false;
	return u * a.y + v * b.y + (1.0 - u - v) * c.y > Place.y + 0.01;
}

// of the triangles lying flat the top: the ones with none of the others over them
void keep_top(road_crossing::panel &Panel)
{
	std::vector<std::array<glm::dvec3, 3>> top;
	for (auto const &face : Panel.faces)
	{
		if (auto const middle{(face[0] + face[1] + face[2]) / 3.0}; std::ranges::none_of(Panel.faces, [&middle](std::array<glm::dvec3, 3> const &Other) { return lies_over(Other, middle); }))
			top.push_back(face);
	}
	Panel.faces = std::move(top);
}

// a name of a model of the crossings (przejazdy/plyty_przejazd_wew_2_seg and the like), or of a panel made of its drawings; the slabs of
// yards and platforms (przemysl/plyty_jumbo_plac) aren't
bool panel_name(std::string Name)
{
	if (crossing_panels::spec spec; crossing_panels::parse(Name, spec))
		return true;
	std::ranges::transform(Name, Name.begin(), [](unsigned char C) { return static_cast<char>(std::tolower(C)); });
	return Name.find("przejazd") != std::string::npos;
}

// the corners of a slab seen from above, and how low and how high it reaches
struct slab_corners
{
	std::vector<glm::dvec2> points;
	double low{std::numeric_limits<double>::max()};
	double high{-std::numeric_limits<double>::max()};

	void add(glm::dvec3 const &Corner)
	{
		points.emplace_back(Corner.x, Corner.z);
		low = std::min(low, Corner.y);
		high = std::max(high, Corner.y);
	}
	// a slab lies flat: a hut by the crossing doesn't
	bool lies_flat() const
	{
		return false == (points.size() < 3 || high - low > 0.6);
	}
};

} // namespace

bool crossing_panel(TAnimModel &Model, road_crossing::panel &Panel)
{
	if (Model.Model() == nullptr || Model.Model()->GetSMRoot() == nullptr || false == Model.visible())
		return false;
	if (false == panel_name(Model.Model()->NameGet()))
		return false;
	// as it's drawn, its axes on a curved body in it too
	auto const matrix{glm::translate(glm::dmat4(1.0), Model.location()) * glm::dmat4(Model.rotation_scale())};
	slab_corners corners;
	model_corners(Model.Model()->GetSMRoot(), matrix, [&corners](glm::dvec3 const &Point) { corners.add(world_geometry::view_point(Point)); });
	if (false == corners.lies_flat())
		return false;
	Panel.outline = road_crossing::hull(std::move(corners.points));
	Panel.top = corners.high;
	Panel.faces.clear();
	model_triangles(Model.Model()->GetSMRoot(), matrix, [&Panel](glm::dvec3 const &A, glm::dvec3 const &B, glm::dvec3 const &C) {
		panel_face(world_geometry::view_point(A), world_geometry::view_point(B), world_geometry::view_point(C), Panel);
	});
	keep_top(Panel);
	return Panel.outline.size() >= 3;
}

std::vector<crossing_road> crossing_roads_near(glm::dvec3 const &Point, double const Reach)
{
	std::vector<crossing_road> result;
	for (auto const *road : simulation::Roads.sequence())
	{
		if (road == nullptr || road->m_editorremoved || false == road->definition().crossing)
			continue;
		auto const seen{viewed(road->definition())};
		auto const reach{crossing_reach(seen)};
		if (glm::length(road_axis{seen.axis}.point(0.5) - Point) <= Reach + 0.5 * seen.length() + reach)
			result.emplace_back(seen.axis, reach);
	}
	return result;
}

namespace
{

// a rectangle of the plan the panels are looked for in
struct panel_area
{
	glm::dvec2 low;
	glm::dvec2 high;

	// true if nothing within Reach of the place in the world lies in the rectangle; false for a reach which isn't known, below 0
	bool outside(glm::dvec3 const &Place, double const Reach) const
	{
		auto const location{world_geometry::view_point(Place)};
		return Reach >= 0.0 && (location.x + Reach < low.x || location.x - Reach > high.x || location.z + Reach < low.y || location.z - Reach > high.y);
	}
	// the same for an outline in the plan
	bool outside(std::vector<glm::dvec2> const &Outline) const
	{
		glm::dvec2 from{std::numeric_limits<double>::max()};
		glm::dvec2 to{-std::numeric_limits<double>::max()};
		for (auto const &corner : Outline)
		{
			from = glm::min(from, corner);
			to = glm::max(to, corner);
		}
		return to.x < low.x || from.x > high.x || to.y < low.y || from.y > high.y;
	}
};

// a panel bent along the tracks: its copies as they're laid. returns: false if these make no slab
bool swept_panel(sweep_node const &Sweep, road_crossing::panel &Panel)
{
	slab_corners corners;
	for (auto const &shape : Sweep.create_shapes())
	{
		auto vertices{shape.data().vertices};
		to_view(vertices);
		for (auto const &vertex : vertices)
			corners.add(vertex.position);
		for (std::size_t i = 0; i + 2 < vertices.size(); i += 3)
			panel_face(vertices[i].position, vertices[i + 1].position, vertices[i + 2].position, Panel);
	}
	if (false == corners.lies_flat())
		return false;
	keep_top(Panel);
	Panel.outline = road_crossing::hull(std::move(corners.points));
	Panel.top = corners.high;
	return Panel.outline.size() >= 3;
}

// the models of the panels in a cell of the region. Seen: the models looked at already
void add_model_panels(scene::basic_cell const &Cell, panel_area const &Area, std::vector<TAnimModel *> &Seen, std::vector<road_crossing::panel> &Panels)
{
	for (auto const *instances : {&Cell.m_instancesopaque, &Cell.m_instancetranslucent})
		for (auto *model : *instances)
		{
			if (model == nullptr || Area.outside(model->location(), static_cast<double>(model->radius()) + 1.0) || std::ranges::find(Seen, model) != Seen.end())
				continue;
			Seen.push_back(model);
			if (road_crossing::panel panel; crossing_panel(*model, panel))
				Panels.push_back(std::move(panel));
		}
}

} // namespace

std::vector<road_crossing::panel> crossing_panels_near(glm::dvec2 const &Low, glm::dvec2 const &High)
{
	std::vector<road_crossing::panel> result;
	panel_area const area{Low, High};
	// the panels bent along the tracks: their copies as they're laid
	for (auto const *sweep : simulation::Sweeps.sequence())
	{
		if (sweep == nullptr || sweep->m_editorremoved || false == panel_name(sweep->definition().model))
			continue;
		if (area.outside(sweep->location(), static_cast<double>(sweep->radius()) + 1.0))
			continue;
		if (road_crossing::panel panel; swept_panel(*sweep, panel) && false == area.outside(panel.outline))
			result.push_back(std::move(panel));
	}
	// the models of the panels: the ones in the cells of the region around
	if (simulation::Region == nullptr)
		return result;
	auto const middle{0.5 * (Low + High)};
	auto const radius{static_cast<float>(0.5 * glm::length(High - Low) + 10.0)};
	std::vector<scene::basic_section *> sections;
	auto const *view{world_geometry::current_view()};
	simulation::Region->sections(world_geometry::world_point({middle.x, view != nullptr ? view->origin.y : 0.0, middle.y}), radius, sections);
	std::vector<TAnimModel *> seen;
	for (auto const *section : sections)
		for (auto const &cell : section->m_cells)
			if (false == area.outside(cell.m_area.center, static_cast<double>(cell.m_area.radius)))
				add_model_panels(cell, area, seen, result);
	return result;
}
