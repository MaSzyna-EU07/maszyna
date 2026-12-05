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

#include "world/RoadOrder.h"
#include "world/RoadCrossing.h"
#include "world/CrossingPanels.h"
#include "world/Sweep.h"
#include "model/AnimModel.h"
#include "model/Model3d.h"
#include "world/TrackRails.h"
#include "world/Track.h"
#include "vehicle/DynObj.h"
#include "simulation/simulation.h"
#include "scene/scene.h"
#include "rendering/renderer.h"
#include "utilities/Globals.h"
#include "utilities/Logs.h"
#include "utilities/parser.h"
#include "utilities/utilities.h"
#include "physics/vehicle.h"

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

glm::dvec3 const up{0.0, 1.0, 0.0};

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
		auto const first{derivative(T)};
		auto const second{6.0 * (1.0 - T) * (m_points[2] - 2.0 * m_points[1] + m_points[0]) + 6.0 * T * (m_points[3] - 2.0 * m_points[2] + m_points[1])};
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
		// with the y axis up and the vehicle facing along z its left side is at positive x
		glm::dvec3 across{frame.tangent.z, 0.0, -frame.tangent.x};
		across = (glm::length2(across) < 1e-9 ? glm::dvec3{1.0, 0.0, 0.0} : glm::normalize(across));
		// positive roll lowers the right side of the road, same as it does for the tracks
		frame.roll = glm::mix(m_rolls[0], m_rolls[1], T);
		frame.left = across * std::cos(frame.roll) + up * std::sin(frame.roll);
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
		auto const idx{std::distance(m_stations.begin(), std::upper_bound(m_stations.begin(), m_stations.end(), Station))};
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
enum profile_anchor : int
{
	anchor_axis = 0,
	anchor_left = 1, // left edge of the lanes
	anchor_right = 2, // right edge of the lanes
	anchor_middle = 3 // the line the two directions meet at
};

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
	int anchor{anchor_axis}; // line of the road the corner is measured from, one of profile_anchor
	double tile{0.0}; // if set the image is laid across the road by where the corner is: its coordinate grows by one for each that many metres from the axis
};

// how far the taper of a road has got at specified part of its length. it starts and ends level, so the pieces of a road
// meet without a bend in their edges, and it's what a lane running from one width to another comes to on a straight
double taper_progress(double const Fraction)
{
	auto const t{std::clamp(Fraction, 0.0, 1.0)};
	return t * t * (3.0 - 2.0 * t);
}

// stretches provided profile along a part of the axis. the profile points go left to right, each two neighbours make a band of triangles.
// Road: the road it's done for, which says how the offsets of the profile change along the axis
void loft(std::vector<world_vertex> &Output, road_axis const &Axis, std::vector<profile_point> const &Profile, double const From, double const To, double const Step, double const Texturelength,
          road_node::state const &Road)
{
	auto const &Taper{Road.taper};
	auto const &median{Road.median.width};
	auto const divided{Road.divided()};
	if (Profile.size() < 2 || To <= From || Step <= 0.0)
	{
		return;
	}
	auto const count{std::max(1, static_cast<int>(std::ceil((To - From) / Step - 0.001)))};
	auto const pointcount{Profile.size()};
	// each band is flat across the road, and follows its bends along it
	auto const normal = [](glm::dvec3 const &Tangent, glm::dvec3 const &Across) {
		auto const result{glm::cross(Tangent, Across)};
		return glm::vec3{glm::length2(result) < 1e-12 ? up : glm::normalize(result)};
	};
	std::vector<glm::dvec3> previous(pointcount), current(pointcount);
	std::vector<float> previoustexture(pointcount), currenttexture(pointcount);
	auto const anchored{std::any_of(Profile.begin(), Profile.end(), [](profile_point const &Point) { return Point.anchor != anchor_axis; })};
	axis_frame previousframe;
	double previousstation{From};

	for (int section = 0; section <= count; ++section)
	{
		auto const station{From + (To - From) * section / count};
		auto const frame{Axis.at(station)};
		auto const fraction{Axis.length() > 0.0 ? station / Axis.length() : 0.0};
		auto const scale{Taper[0] == Taper[1] ? static_cast<double>(Taper[0]) : glm::mix(static_cast<double>(Taper[0]), static_cast<double>(Taper[1]), taper_progress(fraction))};
		auto const gap{false == divided ? 0.0 : glm::mix(static_cast<double>(median[0]), static_cast<double>(median[1]), taper_progress(fraction))};
		// where the lines the corners are measured from are at this section
		std::array<double, 4> lead{0.0, 0.0, 0.0, 0.0};
		if (anchored)
		{
			auto const half{0.5 * Road.breadth(fraction)};
			lead = {0.0, half, -half, Road.middle(fraction)};
		}
		for (std::size_t idx = 0; idx < pointcount; ++idx)
		{
			auto const &point{Profile[idx]};
			auto const across{lead[point.anchor] + (point.offset * scale + point.shift + point.spread * gap + point.grow * fraction)};
			current[idx] = frame.position + frame.left * across + up * (point.height + point.sink * fraction);
			currenttexture[idx] = (point.tile > 0.0 ? static_cast<float>(point.texture + across / point.tile) : point.texture);
		}
		if (section > 0)
		{
			auto const texturestart{static_cast<float>(previousstation / Texturelength)};
			auto const textureend{static_cast<float>(station / Texturelength)};
			for (std::size_t idx = 0; idx + 1 < pointcount; ++idx)
			{
				auto const normalstart{normal(previousframe.tangent, previous[idx] - previous[idx + 1])};
				auto const normalend{normal(frame.tangent, current[idx] - current[idx + 1])};
				world_vertex const leftstart{previous[idx], normalstart, {previoustexture[idx], texturestart}};
				world_vertex const rightstart{previous[idx + 1], normalstart, {previoustexture[idx + 1], texturestart}};
				world_vertex const leftend{current[idx], normalend, {currenttexture[idx], textureend}};
				world_vertex const rightend{current[idx + 1], normalend, {currenttexture[idx + 1], textureend}};
				Output.push_back(leftstart);
				Output.push_back(rightstart);
				Output.push_back(leftend);

				Output.push_back(rightstart);
				Output.push_back(rightend);
				Output.push_back(leftend);
			}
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
		path.points[segment_data::point::control1].y += climb;
		path.points[segment_data::point::control2].y -= climb;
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
		Path.points[segment_data::point::start].y -= std::abs(std::sin(glm::radians(static_cast<double>(Path.rolls[0])))) * 0.75;
		Path.points[segment_data::point::end].y -= std::abs(std::sin(glm::radians(static_cast<double>(Path.rolls[1])))) * 0.75;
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
	auto const normal = [](glm::dvec3 const &Tangent, glm::dvec3 const &Across) {
		auto const result{glm::cross(Tangent, Across)};
		return glm::vec3{glm::length2(result) < 1e-12 ? up : glm::normalize(result)};
	};
	std::vector<section_corner> corners, previouscorners;
	std::vector<glm::dvec3> previous, current;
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
			current[idx] = frame.position + frame.left * corners[idx].offset + up * corners[idx].height;
		}
		if (section > 0 && previous.size() == current.size())
		{
			auto const texturestart{static_cast<float>(previousstation / Texturelength)};
			auto const textureend{static_cast<float>(station / Texturelength)};
			for (std::size_t idx = 0; idx + 1 < current.size(); ++idx)
			{
				auto const normalstart{normal(previousframe.tangent, previous[idx] - previous[idx + 1])};
				auto const normalend{normal(frame.tangent, current[idx] - current[idx + 1])};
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
	auto const point = [&Frame](section_corner const &Corner) { return Frame.position + Frame.left * Corner.offset + up * Corner.height; };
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

// the rail tracks a road piece crosses near the height of its axis, each as it lies where it's crossed, and the tracks they were taken
// from (Sources). The tracks are looked for as the frogs look for the tracks around a track (world/RailCrossings.cpp): in the cells of
// the region around the piece, only those whose reach meets the piece's
std::vector<road_crossing::rail_track> rails_under(road_node::state const &Road, double const Halfwidth, std::vector<TTrack const *> &Sources)
{
	std::vector<road_crossing::rail_track> result;
	if (simulation::Region == nullptr)
		return result;
	road_axis const axis{Road.axis};
	auto const centre{axis.point(0.5)};
	auto const reach{0.5 * axis.length() + Halfwidth + 2.0};
	std::vector<TTrack *> candidates;
	std::vector<scene::basic_section *> sections;
	simulation::Region->sections(centre, static_cast<float>(reach + 50.0), sections);
	for (auto const *section : sections)
		for (auto const &cell : section->m_cells)
		{
			if (glm::length(cell.area().center - centre) > cell.area().radius + reach)
				continue;
			for (auto *path : cell.m_directories.paths)
			{
				if (path == nullptr || path->m_editorremoved || (path->iCategoryFlag & 1) == 0)
					continue;
				if (glm::length(path->location() - centre) > path->radius() + reach + 1.0)
					continue;
				if (std::find(candidates.begin(), candidates.end(), path) == candidates.end())
					candidates.push_back(path);
			}
		}
	if (candidates.empty())
		return result;
	int const roadpieces{32};
	int const railpieces{24};
	// the axis and both edges: a track can pass under a piece without crossing its axis, the axis crossing it on a piece next to it;
	// and both ends: a short piece at a skew has a track pass under it from the one end to the other, crossing neither its axis nor its
	// edges. The edges and the ends a metre out: the rails of a track lie up to 0.8 m off its axis, which may pass by the corner of a
	// piece with a rail under it
	double constexpr band{1.0};
	std::array<std::vector<glm::dvec3>, 5> lines;
	for (int i = 0; i <= roadpieces; ++i)
	{
		auto const frame{axis.frame(static_cast<double>(i) / roadpieces)};
		glm::dvec3 const across{frame.tangent.z, 0.0, -frame.tangent.x};
		auto const side{glm::length(across) > 1e-9 ? glm::normalize(across) : glm::dvec3{0.0}};
		auto const left{side * (Halfwidth + band)};
		lines[0].push_back(frame.position);
		lines[1].push_back(frame.position + left);
		lines[2].push_back(frame.position - left);
		if (i == 0 || i == roadpieces)
		{
			auto const tangent{glm::length(glm::dvec3{frame.tangent.x, 0.0, frame.tangent.z}) > 1e-9 ? glm::normalize(glm::dvec3{frame.tangent.x, 0.0, frame.tangent.z}) : glm::dvec3{0.0}};
			auto const end{frame.position + tangent * (i == 0 ? -band : band)};
			auto &line{lines[i == 0 ? 3 : 4]};
			for (int k = -4; k <= 4; ++k)
				line.push_back(end + left * (k / 4.0));
		}
	}
	auto const crosses = [](glm::dvec3 const &A, glm::dvec3 const &B, glm::dvec3 const &C, glm::dvec3 const &D, double &U, double &V) {
		glm::dvec2 const ab{B.x - A.x, B.z - A.z};
		glm::dvec2 const cd{D.x - C.x, D.z - C.z};
		auto const denominator{ab.x * cd.y - ab.y * cd.x};
		if (std::abs(denominator) < 1e-12)
			return false;
		glm::dvec2 const ac{C.x - A.x, C.z - A.z};
		U = (ac.x * cd.y - ac.y * cd.x) / denominator;
		V = (ac.x * ab.y - ac.y * ab.x) / denominator;
		return U >= 0.0 && U <= 1.0 && V >= 0.0 && V <= 1.0;
	};
	std::vector<std::pair<TTrack const *, double>> taken;
	for (auto const *track : candidates)
		for (int path = 0; path < track_rails::path_count(*track); ++path)
		{
			auto const &segment{track_rails::path_segment(*track, path)};
			auto const length{segment.GetLength()};
			if (length <= 0.0)
				continue;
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
				for (std::size_t i = 0; i + 1 < line.size(); ++i)
				{
					double along{0.0}, railalong{0.0};
					if (false == crosses(line[i], line[i + 1], rail[j - 1], rail[j], along, railalong))
						continue;
					auto const crossing{glm::mix(line[i], line[i + 1], along)};
					// the place along the path, brought onto the axis of the road
					auto s{length * (j - 1 + railalong) / railpieces};
					for (int k = 0; k < 6; ++k)
					{
						glm::dvec3 point, side;
						segment.plan_frame(s, point, side);
						glm::dvec2 const forward{side.z, -side.x};
						s = std::clamp(s + glm::dot(glm::dvec2{crossing.x - point.x, crossing.z - point.z}, forward), 0.0, length);
					}
					glm::dvec3 point, side;
					segment.plan_frame(s, point, side);
					// rails passing over or under the road make no level crossing
					if (std::abs(point.y - crossing.y) > 3.0)
						continue;
					if (std::any_of(taken.begin(), taken.end(), [&](auto const &Entry) { return Entry.first == track && std::abs(Entry.second - s) < 2.0 * Halfwidth + 2.0; }))
						continue;
					taken.emplace_back(track, s);
					// the place where the axis of the road, taken straight past the ends of the piece, crosses the path: where the editor lays the
					// road over the track (editor_road::rails_crossing), its plane of the heads there; the place found on an edge or an end of the
					// piece only tells the track passes under it
					{
						glm::dvec2 const a0{lines[0].front().x, lines[0].front().z};
						glm::dvec2 const a1{lines[0].back().x, lines[0].back().z};
						if (glm::length(a1 - a0) > 1e-6)
						{
							auto const way{glm::normalize(a1 - a0)};
							for (int k = 0; k < 8; ++k)
							{
								glm::dvec3 point, side;
								segment.plan_frame(s, point, side);
								glm::dvec2 const forward{side.z, -side.x};
								auto const off{way.x * (point.z - a0.y) - way.y * (point.x - a0.x)};
								auto const turn{way.x * forward.y - way.y * forward.x};
								if (std::abs(turn) < 1e-6)
									break;
								auto const next{std::clamp(s - off / turn, 0.0, length)};
								if (std::abs(next - s) < 1e-7)
									break;
								s = next;
							}
						}
					}
					auto entry{road_crossing::track_at(segment, s)};
					entry.name = track->name();
					entry.source = track;
					entry.gauge = std::abs(track->fTrackWidth);
					entry.head = track->rail_dimensions().head;
					if (path < static_cast<int>(track->m_paths.size()))
						entry.radius = std::abs(track->m_paths[path].radius);
					entry.turnout = (track->eType == tt_Switch || track->eType == tt_Cross);
					result.push_back(entry);
					Sources.push_back(track);
				}
		}
	return result;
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

} // namespace

// brings the content to a usable form: values within their limits, an entry for each lane and for each pair of neighbours
void road_node::state::normalize()
{
	forward = std::clamp(forward, 0, 8);
	backward = std::clamp(backward, 0, 8);
	for (int direction = 0; direction < 2; ++direction)
	{
		auto &count{direction == 0 ? forward : backward};
		for (auto &end : missing)
		{
			end[direction] = std::clamp(end[direction], 0, count);
		}
		// lanes the piece has at neither of its ends aren't there at all
		auto const both{std::min(missing[0][direction], missing[1][direction])};
		count -= both;
		missing[0][direction] -= both;
		missing[1][direction] -= both;
	}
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
	for (auto &width : median.width)
	{
		width = std::clamp(width, 0.f, 100.f);
	}
	if (median.material.empty())
	{
		median.material = "none";
	}
	for (auto &round : median.round)
	{
		round = std::clamp(round, 0.f, 100.f);
	}
	kerbwidth = std::clamp(kerbwidth, 0.05f, 2.f);
	if (kerbmaterial.empty())
	{
		kerbmaterial = "none";
	}
	if (bankmaterial.empty())
	{
		bankmaterial = "none";
	}
	for (auto &bank : banks)
	{
		for (auto &width : bank.width)
		{
			width = std::clamp(width, 0.f, 100.f);
		}
		for (auto &drop : bank.drop)
		{
			drop = std::clamp(drop, -100.f, 100.f);
		}
	}
	for (auto &end : taper)
	{
		end = std::clamp(end, 0.25f, 4.f);
	}
	if (texturelength < 0.01f)
	{
		texturelength = 4.f;
	}
	if (surface.empty())
	{
		surface = "none";
	}
	// the paths of the lanes are loaded from text, so what goes into it has to be something they understand
	static std::array<std::string, 7> const environments{"flat", "mountains", "mountain", "canyon", "tunnel", "bridge", "bank"};
	if (std::find(environments.begin(), environments.end(), environment) == environments.end())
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
		change = std::clamp(change, static_cast<int>(change_none), static_cast<int>(change_both));
	}
}

// identifier of a lane: f1..fn go along the axis and b1..bn against it, both counted outwards from where the directions meet
std::string road_node::state::lane_id(std::size_t const Lane) const
{
	auto const against{static_cast<std::size_t>(backward)};
	return Lane < against ? "b" + std::to_string(against - Lane) : "f" + std::to_string(Lane - against + 1);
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
	auto const against{std::clamp(std::max(Startbackward, Endbackward), 0, 8)};
	if (along != forward || against != backward)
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
	auto const opposite{backward > 0 && forward > 0 && Boundary + 1 == static_cast<std::size_t>(backward)};
	if (false == opposite)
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

road_node::road_node(scene::node_data const &Nodedata) : basic_node(Nodedata) {}

// restores content of the node from provided input stream; reads up to and including the closing 'endroad'
void road_node::import_from(cParser &Input, glm::dvec3 const &Offset)
{
	auto const label{m_name.empty() ? std::string{"unnamed road"} : "road \"" + m_name + "\""};

	m_state = state{};
	m_state.axis.deserialize(Input, Offset);

	// properties of the lanes can precede the statement which sets how many of them there are, so they wait until everything is read
	struct lane_property
	{
		std::string lane;
		std::string property;
		float value;
	};
	struct change_property
	{
		std::string first;
		std::string second;
		std::string mode;
	};
	std::vector<lane_property> laneproperties;
	std::vector<change_property> changeproperties;
	// lanes at the end of the axis, if these are other than the ones at its start
	std::array<int, 2> endlanes{-1, -1};

	auto token{Input.getToken<std::string>()};
	while (false == token.empty() && token != "endroad")
	{
		if (token == "lanes")
		{
			// lanes <along the axis> <against the axis>
			Input.getTokens(2);
			Input >> m_state.forward >> m_state.backward;
		}
		else if (token == "lanesto")
		{
			// lanesto <along the axis> <against the axis>
			Input.getTokens(2);
			Input >> endlanes[0] >> endlanes[1];
		}
		else if (token == "width")
		{
			Input.getTokens();
			Input >> m_state.lanewidth;
		}
		else if (token == "velocity")
		{
			Input.getTokens();
			Input >> m_state.velocity;
		}
		else if (token == "taper")
		{
			// taper <at the start> <at the end>
			Input.getTokens(2);
			Input >> m_state.taper[0] >> m_state.taper[1];
		}
		else if (token == "lane")
		{
			// lane <lane> <width|velocity> <value>
			lane_property property;
			property.lane = Input.getToken<std::string>();
			property.property = Input.getToken<std::string>();
			property.value = 0.f;
			Input.getTokens();
			Input >> property.value;
			laneproperties.emplace_back(property);
		}
		else if (token == "change")
		{
			// change <lane> <neighbouring lane> <both|none|ab|ba>
			change_property property;
			property.first = Input.getToken<std::string>();
			property.second = Input.getToken<std::string>();
			property.mode = Input.getToken<std::string>();
			changeproperties.emplace_back(property);
		}
		else if (token == "surface")
		{
			m_state.surface = Input.getToken<std::string>();
			replace_slashes(m_state.surface);
		}
		else if (token == "surfacetype")
		{
			auto const type{Input.getToken<std::string>()};
			if (false == road_surface::from_name(type, m_state.surfacetype))
			{
				ErrorLog("Bad road: unknown surface type \"" + type + "\" defined for " + label + ", paved is used instead");
			}
		}
		else if (token == "texlength")
		{
			Input.getTokens();
			Input >> m_state.texturelength;
		}
		else if (token == "side")
		{
			// side <left|right|both> <none|shoulder|sidewalk> <width> <material>
			auto const where{Input.getToken<std::string>()};
			auto const type{Input.getToken<std::string>()};
			side_data side;
			Input.getTokens();
			Input >> side.width;
			side.material = Input.getToken<std::string>();
			replace_slashes(side.material);
			side.type = (type == "shoulder" ? side_type::shoulder : type == "sidewalk" ? side_type::sidewalk : side_type::none);
			if (type != "shoulder" && type != "sidewalk" && type != "none")
			{
				ErrorLog("Bad road: unknown kind of side \"" + type + "\" defined for " + label);
			}
			if (where == "left" || where == "both")
			{
				m_state.sides[0] = side;
			}
			if (where == "right" || where == "both")
			{
				m_state.sides[1] = side;
			}
			if (where != "left" && where != "right" && where != "both")
			{
				ErrorLog("Bad road: unknown side \"" + where + "\" defined for " + label);
			}
		}
		else if (token == "kerb")
		{
			Input.getTokens();
			Input >> m_state.kerbheight;
		}
		else if (token == "slope")
		{
			// slope <width> <drop>
			Input.getTokens(2);
			Input >> m_state.slope.x >> m_state.slope.y;
		}
		else if (token == "markings")
		{
			auto const colour{Input.getToken<std::string>()};
			m_state.markings = (colour == "white" ? marking_colour::white : colour == "orange" ? marking_colour::orange : marking_colour::none);
			if (colour != "white" && colour != "orange" && colour != "none")
			{
				ErrorLog("Bad road: unknown colour of markings \"" + colour + "\" defined for " + label);
			}
		}
		else if (token == "friction")
		{
			Input.getTokens();
			Input >> m_state.friction;
		}
		else if (token == "environment")
		{
			m_state.environment = Input.getToken<std::string>();
		}
		else if (token == "weight")
		{
			Input.getTokens();
			Input >> m_state.weight;
		}
		else if (token == "median")
		{
			// median <gap|painted|island> <width at the start> <width at the end> <material>
			auto const type{Input.getToken<std::string>()};
			m_state.median.type = (type == "gap" ? median_type::gap : type == "island" ? median_type::island : median_type::painted);
			if (type != "gap" && type != "island" && type != "painted")
			{
				ErrorLog("Bad road: unknown kind of median \"" + type + "\" defined for " + label);
			}
			Input.getTokens(2);
			Input >> m_state.median.width[0] >> m_state.median.width[1];
			m_state.median.material = Input.getToken<std::string>();
			replace_slashes(m_state.median.material);
		}
		else if (token == "medianround")
		{
			// medianround <at the start> <at the end>
			Input.getTokens(2);
			Input >> m_state.median.round[0] >> m_state.median.round[1];
		}
		else if (token == "kerbs")
		{
			// kerbs <left|right|both> <width> <material>
			auto const where{Input.getToken<std::string>()};
			m_state.kerbs = {where == "left" || where == "both", where == "right" || where == "both"};
			if (where != "left" && where != "right" && where != "both")
			{
				ErrorLog("Bad road: unknown side \"" + where + "\" defined for the kerbs of " + label);
			}
			Input.getTokens();
			Input >> m_state.kerbwidth;
			m_state.kerbmaterial = Input.getToken<std::string>();
			replace_slashes(m_state.kerbmaterial);
		}
		else if (token == "bank")
		{
			// bank <left|right|both> <width at the start> <drop at the start> <width at the end> <drop at the end>
			auto const where{Input.getToken<std::string>()};
			bank_data bank;
			bank.set = true;
			Input.getTokens(4);
			Input >> bank.width[0] >> bank.drop[0] >> bank.width[1] >> bank.drop[1];
			if (where == "left" || where == "both")
			{
				m_state.banks[0] = bank;
			}
			if (where == "right" || where == "both")
			{
				m_state.banks[1] = bank;
			}
			if (where != "left" && where != "right" && where != "both")
			{
				ErrorLog("Bad road: unknown side \"" + where + "\" defined for a bank of " + label);
			}
		}
		else if (token == "bankmaterial")
		{
			m_state.bankmaterial = Input.getToken<std::string>();
			replace_slashes(m_state.bankmaterial);
		}
		else if (token == "roundabout")
		{
			m_state.roundabout = true;
		}
		else
		{
			ErrorLog("Bad road: unknown property: \"" + token + "\" defined for " + label);
		}
		token = Input.getToken<std::string>();
	}

	if (m_state.forward + m_state.backward <= 0)
	{
		ErrorLog("Bad road: " + label + " has no lanes, a single one is used instead");
	}
	auto const environment{m_state.environment};
	if (endlanes[0] >= 0 || endlanes[1] >= 0)
	{
		if (std::max(0, endlanes[0]) + std::max(0, endlanes[1]) <= 0)
		{
			ErrorLog("Bad road: " + label + " has no lanes at its end, a single one is used instead");
		}
		m_state.lanes_between(m_state.forward, m_state.backward, endlanes[0], endlanes[1]);
		// the traffic going along the axis gets on the piece at its start, the one going against it at its end
		int const gains[]{m_state.lanes_at(1, true) - m_state.lanes_at(0, true), m_state.lanes_at(0, false) - m_state.lanes_at(1, false)};
		int const leaving[]{m_state.lanes_at(1, true), m_state.lanes_at(0, false)};
		int const arriving[]{m_state.lanes_at(0, true), m_state.lanes_at(1, false)};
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
	m_state.normalize();
	if (environment != m_state.environment)
	{
		ErrorLog("Bad road: unknown environment \"" + environment + "\" defined for " + label);
	}

	for (auto const &property : laneproperties)
	{
		auto const lane{m_state.lane_index(property.lane)};
		if (lane < 0)
		{
			ErrorLog("Bad road: " + label + " has no lane \"" + property.lane + "\"");
			continue;
		}
		if (property.property == "width")
		{
			m_state.lanes[lane].width = std::max(1.f, property.value);
		}
		else if (property.property == "velocity")
		{
			m_state.lanes[lane].velocity = property.value;
		}
		else
		{
			ErrorLog("Bad road: unknown lane property: \"" + property.property + "\" defined for " + label);
		}
	}
	for (auto const &property : changeproperties)
	{
		auto const first{m_state.lane_index(property.first)};
		auto const second{m_state.lane_index(property.second)};
		if (first < 0 || second < 0 || std::abs(first - second) != 1)
		{
			ErrorLog("Bad road: lanes \"" + property.first + "\" and \"" + property.second + "\" aren't neighbours on " + label);
			continue;
		}
		// the permissions are stored for the pair taken left to right
		auto const firstonleft{first < second};
		auto &change{m_state.changes[std::min(first, second)]};
		if (property.mode == "both")
		{
			change = change_both;
		}
		else if (property.mode == "none")
		{
			change = change_none;
		}
		else if (property.mode == "ab")
		{
			change = (firstonleft ? change_toright : change_toleft);
		}
		else if (property.mode == "ba")
		{
			change = (firstonleft ? change_toleft : change_toright);
		}
		else
		{
			ErrorLog("Bad road: unknown lane change mode: \"" + property.mode + "\" defined for " + label);
		}
	}

	location(m_state.point(0.5));
}

// replaces what the node knows about the road
void road_node::define(state const &State)
{
	m_state = State;
	m_state.normalize();
	location(m_state.point(0.5));
	m_area.radius = -1.f;
}

// creates paths of the lanes and hands them over to the simulation
void road_node::create_lanes()
{
	auto const count{m_state.lanes.size()};
	m_tracks.clear();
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
		if (m_state.missing[0][along ? 0 : 1] == 0 && m_state.missing[1][along ? 0 : 1] == 0)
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
			auto *track{create_track(name.empty() || entry ? name : name + ":out", m_state.lane_path(lane, lane, end == 0 ? 0.0 : range[1], end == 0 ? range[0] : 1.0), data.width, data.velocity)};
			m_lanetracks[end][lane] = track;
			m_tracks.emplace_back(track);
		}
	}
}

std::string road_node::crossing_report() const
{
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
	auto const reach{crossing_reach(m_state)};
	auto const crossing{crossing_of(m_state, reach)};
	if (false == road_crossing::follows(m_state.axis, crossing))
		return;
	for (std::size_t lane = 0; lane < m_state.lanes.size(); ++lane)
	{
		// a lane kept all the way, a single path
		auto *track{m_lanetracks[0].size() > lane ? m_lanetracks[0][lane] : nullptr};
		if (track == nullptr || m_lanetracks[1].size() <= lane || track != m_lanetracks[1][lane] || track->m_paths.empty())
			continue;
		auto const path{m_state.lane_path(lane, &crossing)};
		auto &own{track->m_paths[0]};
		own.points = path.points;
		own.rolls = path.rolls;
		track->init_segments(false);
	}
}

// makes the paths which lead the lanes the piece has at one end to the lanes it has at the other, where these differ
void road_node::create_links()
{
	if (false == m_links.empty() || false == m_state.changing() || m_lanetracks[0].size() != m_state.lanes.size())
	{
		return;
	}
	auto const range{m_state.change_range()};
	std::ostringstream text;
	text.precision(std::numeric_limits<double>::digits10);
	auto const write_point = [&text](glm::dvec3 const &Point) { text << Point.x << ' ' << Point.y << ' ' << Point.z << ' '; };
	for (int direction = 0; direction < 2; ++direction)
	{
		if (m_state.missing[0][direction] == 0 && m_state.missing[1][direction] == 0)
		{
			continue;
		}
		auto const along{direction == 0};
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
			// a lane leads to itself; one the road loses leads to the outermost lane left, and the outermost lane of a road
			// which gains lanes leads to these as well. a path has up to three ways out, so that's two lanes gained at most
			std::vector<std::size_t> targets{index(std::min(number, leaving))};
			for (int extra = arriving + 1; number == arriving && extra <= leaving && targets.size() < 3; ++extra)
			{
				targets.emplace_back(index(extra));
			}
			std::vector<TTrack *> tails;
			std::vector<segment_data> ways;
			for (auto const target : targets)
			{
				if (m_lanetracks[exit][target] != nullptr)
				{
					tails.emplace_back(m_lanetracks[exit][target]);
					ways.emplace_back(m_state.lane_path(lane, target, range[0], range[1]));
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
				if (tails[0]->trPrev == nullptr)
				{
					tails[0]->trPrev = link;
					tails[0]->iPrevDirection = 1;
				}
				m_links.emplace_back(link);
				continue;
			}
			// a fork is a crossroads, which is what the drivers know how to pick a way through. the ways leave the lane
			// the way it goes, and each joins its lane the way that one goes
			// NOTE: a crossroads isn't set up the way a rolled path is, so its points are given as they are and it's level across
			auto const raise = [](glm::dvec3 Point, float const Roll) {
				if (Global.bRollFix)
				{
					Point.y += std::abs(std::sin(glm::radians(static_cast<double>(Roll)))) * 0.75;
				}
				return Point;
			};
			auto const start{raise(ways[0].points[segment_data::point::start], ways[0].rolls[0])};
			auto const startcontrol{ways[0].points[segment_data::point::control1]};
			std::vector<glm::dvec3> ends;
			std::vector<glm::dvec3> endcontrols;
			for (auto const &way : ways)
			{
				ends.emplace_back(raise(way.points[segment_data::point::end], way.rolls[1]));
				endcontrols.emplace_back(way.points[segment_data::point::control2]);
			}
			text.str("");
			text << "cross " << glm::distance(start, ends[0]) << ' ' << data.width << ' ' << m_state.friction << ' ' << m_state.sounddistance << ' ' << m_state.quality << " 0 " << m_state.environment
			     << " unvis ";
			// first path: from the lane to itself
			write_point(start);
			text << "0 ";
			write_point(startcontrol);
			write_point(endcontrols[0]);
			write_point(ends[0]);
			text << "0 0 ";
			if (ways.size() == 2)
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
			if (data.velocity > 0.f)
			{
				text << "velocity " << data.velocity << ' ';
			}
			text << "endtrack";
			auto *link{create_track(name, text.str())};
			if (link->SwitchExtension != nullptr)
			{
				auto &extension{*link->SwitchExtension};
				// the points of the crossroads are stored as: first, second, fourth, third
				extension.pPrevs[0] = head;
				extension.iPrevDirection[0] = 1;
				extension.pNexts[0] = tails[0];
				extension.iNextDirection[0] = 0;
				extension.pPrevs[1] = (tails.size() == 3 ? tails[2] : tails[1]);
				extension.iPrevDirection[1] = 0;
				extension.pNexts[1] = (tails.size() == 3 ? tails[1] : nullptr);
				extension.iNextDirection[1] = 0;
				link->Switch(0);
				head->trNext = link;
				head->iNextDirection = 0;
				// the drivers take each of the lanes as readily as any other
				link->m_routeweights = {100.f, 100.f, tails.size() == 3 ? 100.f : 0.f};
				// the lanes get to know the path leading to them, for whatever goes backwards and for those who look who's coming
				int const ends2[]{1, 2};
				int const ends3[]{1, 3, 2};
				for (std::size_t idx = 0; idx < tails.size(); ++idx)
				{
					if (tails[idx]->trPrev == nullptr)
					{
						tails[idx]->trPrev = link;
						tails[idx]->iPrevDirection = (tails.size() == 3 ? ends3[idx] : ends2[idx]);
					}
				}
			}
			m_links.emplace_back(link);
		}
	}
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
			auto *turn{create_track(m_name.empty() ? std::string{} : m_name + ":" + (end == 1 ? "endturn" : "startturn") + std::to_string(pair), path, m_state.lanes[forward].width, turn_velocity)};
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
	for (auto &tracks : m_lanetracks)
	{
		tracks.clear();
	}
	released.erase(std::remove(released.begin(), released.end(), nullptr), released.end());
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

// generates geometry of the surface, the sides and the markings
std::vector<scene::shape_node> road_node::create_shapes() const
{
	// triangles are gathered separately for each look, so the lot can be drawn with as few shapes as possible
	struct batch
	{
		std::string material;
		lighting_data lighting;
		std::vector<world_vertex> vertices;
	};
	std::vector<batch> batches;
	auto const vertices = [&batches](std::string const &Material, lighting_data const &Lighting) -> std::vector<world_vertex> & {
		for (auto &entry : batches)
		{
			if (entry.material == Material && entry.lighting == Lighting)
			{
				return entry.vertices;
			}
		}
		batches.emplace_back();
		batches.back().material = Material;
		batches.back().lighting = Lighting;
		return batches.back().vertices;
	};

	auto const &road{m_state};
	road_axis const axis{road.axis};
	auto const length{axis.length()};
	auto const step{axis.step()};
	auto const halfwidth{0.5 * road.width()};
	double const texturelength{road.texturelength};
	// where the two directions are kept apart there's a roadway for each, moved away from the axis by half of what's between them
	auto const divided{road.divided()};
	auto const divide{road.divide()};
	auto const widest{static_cast<double>(std::max(road.median.width[0], road.median.width[1]))};
	auto const height{static_cast<double>(road.kerbheight)};
	auto const usable = [](std::string const &Material) { return false == Material.empty() && Material != "none"; };
	// on a piece which gains or loses lanes the edges and the line the directions meet at move across the axis along the way,
	// so what's laid along them is measured from them. elsewhere they keep their distance from the axis, and it's measured from the axis
	auto const changing{road.changing()};
	// distance of one of these lines from the axis, on a road as wide as its lanes say
	auto const distance = [&](int const Line) { return Line == anchor_left ? halfwidth : Line == anchor_right ? -halfwidth : Line == anchor_middle ? divide : 0.0; };
	// where the line the directions meet at is, for specified distance from the start of the axis
	auto const meeting = [&](double const Station) {
		return changing ? road.middle(Station / length) : divide * glm::mix(static_cast<double>(road.taper[0]), static_cast<double>(road.taper[1]), taper_progress(Station / length));
	};

	// surface. the image is centered on the axis, and repeated if the road is wider
	if (road.surface != "none")
	{
		auto const tile{static_cast<double>(texture_ratio(road.surface)) * texturelength};
		auto const corner = [&](int const Line, double const Spread) {
			if (changing)
			{
				return profile_point{0.0, 0.0, 0.5f, 0.0, Spread, 0.0, 0.0, Line, tile};
			}
			auto const offset{distance(Line)};
			return profile_point{offset, 0.0, static_cast<float>(0.5 + (offset + Spread * widest) / tile), 0.0, Spread};
		};
		auto &surface{vertices(road.surface, lighting_data{})};
		if (false == divided)
		{
			loft(surface, axis, {corner(anchor_left, 0.0), corner(anchor_right, 0.0)}, 0.0, length, step, texturelength, road);
		}
		else
		{
			loft(surface, axis, {corner(anchor_left, 0.5), corner(anchor_middle, 0.5)}, 0.0, length, step, texturelength, road);
			if (road.median.type != median_type::gap)
			{
				// the surface carries on between the roadways; an island stands on it, so there's something under its rounded ends
				loft(surface, axis, {corner(anchor_middle, 0.5), corner(anchor_middle, -0.5)}, 0.0, length, step, texturelength, road);
			}
			loft(surface, axis, {corner(anchor_middle, -0.5), corner(anchor_right, -0.5)}, 0.0, length, step, texturelength, road);
		}
	}

	// an island between the roadways: a kerb facing each of them, and what's between the kerbs
	if (divided && road.median.type == median_type::island && length > 0.0)
	{
		auto const kerbed{usable(road.kerbmaterial)};
		auto const covered{usable(road.median.material)};
		// the ends of the island can be rounded; it gets narrower there along a quarter of an ellipse
		std::array<double, 2> const nose{std::min(static_cast<double>(road.median.round[0]), 0.5 * length), std::min(static_cast<double>(road.median.round[1]), 0.5 * length)};
		int const nosesteps{8};
		double const quarter{1.5707963267948966};
		std::vector<double> stations;
		for (int idx = 0; idx < nosesteps && nose[0] > 0.0; ++idx)
		{
			stations.emplace_back(nose[0] * (1.0 - std::cos(quarter * idx / nosesteps)));
		}
		auto const body{length - nose[0] - nose[1]};
		auto const bodysteps{std::max(1, static_cast<int>(std::ceil(body / step - 0.001)))};
		for (int idx = 0; idx <= bodysteps; ++idx)
		{
			stations.emplace_back(nose[0] + body * idx / bodysteps);
		}
		for (int idx = 1; idx <= nosesteps && nose[1] > 0.0; ++idx)
		{
			stations.emplace_back(length - nose[1] * (1.0 - std::sin(quarter * idx / nosesteps)));
		}
		// middle of the island and half of its width, for specified distance from the start of the axis
		auto const &middle{meeting};
		auto const half = [&](double const Station) {
			auto result{0.5 * glm::mix(static_cast<double>(road.median.width[0]), static_cast<double>(road.median.width[1]), taper_progress(Station / length))};
			if (Station < nose[0])
			{
				auto const along{(nose[0] - Station) / nose[0]};
				result *= std::sqrt(std::max(0.0, 1.0 - along * along));
			}
			else if (Station > length - nose[1])
			{
				auto const along{(Station - (length - nose[1])) / nose[1]};
				result *= std::sqrt(std::max(0.0, 1.0 - along * along));
			}
			return result;
		};
		if (kerbed)
		{
			auto const tile{static_cast<double>(texture_ratio(road.kerbmaterial)) * texturelength};
			auto const top{static_cast<float>(height / tile)};
			auto const inner{static_cast<float>((height + road.kerbwidth) / tile)};
			auto &kerbs{vertices(road.kerbmaterial, lighting_data{})};
			sweep(kerbs, axis, stations, texturelength, [&](double const Station, std::vector<section_corner> &Corners) {
				auto const edge{middle(Station) + half(Station)};
				Corners = {{edge, 0.0, 0.f}, {edge, height, top}, {edge - std::min(static_cast<double>(road.kerbwidth), half(Station)), height, inner}};
			});
			sweep(kerbs, axis, stations, texturelength, [&](double const Station, std::vector<section_corner> &Corners) {
				auto const edge{middle(Station) - half(Station)};
				Corners = {{edge + std::min(static_cast<double>(road.kerbwidth), half(Station)), height, inner}, {edge, height, top}, {edge, 0.0, 0.f}};
			});
		}
		if (covered)
		{
			auto const tile{static_cast<double>(texture_ratio(road.median.material)) * texturelength};
			sweep(vertices(road.median.material, lighting_data{}), axis, stations, texturelength, [&](double const Station, std::vector<section_corner> &Corners) {
				auto const centre{middle(Station)};
				auto const reach{half(Station)};
				auto const inset{kerbed ? std::min(static_cast<double>(road.kerbwidth), reach) : 0.0};
				Corners.clear();
				if (false == kerbed)
				{
					// without kerbs of their own material the sides of the island are covered with what its top is
					Corners.push_back({centre + reach, 0.0, 0.f});
				}
				Corners.push_back({centre + reach - inset, height, static_cast<float>(height / tile)});
				Corners.push_back({centre - reach + inset, height, static_cast<float>((height + 2.0 * reach) / tile)});
				if (false == kerbed)
				{
					Corners.push_back({centre - reach, 0.0, static_cast<float>((2.0 * height + 2.0 * reach) / tile)});
				}
			});
		}
		// an end which isn't rounded gets a face, so the island isn't hollow where the next piece has none
		if (kerbed || covered)
		{
			auto const &material{covered ? road.median.material : road.kerbmaterial};
			auto const tile{static_cast<double>(texture_ratio(material)) * texturelength};
			for (int end = 0; end < 2; ++end)
			{
				auto const station{end == 0 ? 0.0 : length};
				auto const reach{half(station)};
				if (nose[end] > 0.0 || reach < 0.025)
				{
					continue;
				}
				auto const centre{middle(station)};
				std::vector<section_corner> const face{{centre + reach, 0.0, 0.f}, {centre + reach, height, 0.f}, {centre - reach, height, 0.f}, {centre - reach, 0.0, 0.f}};
				cap(vertices(material, lighting_data{}), axis.at(station), face, end == 1, tile);
			}
		}
	}

	// sides: a kerb, then a shoulder or a sidewalk, then a bank leading to the ground; each of them optional
	for (int side = 0; side < 2; ++side)
	{
		auto const &data{road.sides[side]};
		auto const direction{side == 0 ? 1.0 : -1.0};
		auto const sided{data.type != side_type::none && data.width > 0.f && usable(data.material)};
		auto const kerbed{road.kerbs[side] && usable(road.kerbmaterial)};
		// the profiles are given from the edge of the surface outwards, as distances from that edge
		auto const emit = [&](std::string const &Material, std::vector<profile_point> Profile) {
			for (auto &point : Profile)
			{
				point.offset = (changing ? 0.0 : direction * halfwidth);
				point.anchor = (changing ? (side == 0 ? anchor_left : anchor_right) : anchor_axis);
				point.spread = (divided ? direction * 0.5 : 0.0);
				point.shift *= direction;
				point.grow *= direction;
			}
			if (side == 0)
			{
				// the loft takes the corners left to right
				std::reverse(Profile.begin(), Profile.end());
			}
			loft(vertices(Material, lighting_data{}), axis, Profile, 0.0, length, step, texturelength, road);
		};
		// faces closing what's raised over the surface at both ends of the piece, so it isn't hollow where the next piece has none.
		// From, To: distances from the edge of the surface
		auto const close = [&](std::string const &Material, double const From, double const To) {
			auto const tile{static_cast<double>(texture_ratio(Material)) * texturelength};
			for (int end = 0; end < 2; ++end)
			{
				auto const edge{direction * (0.5 * road.width(end) * road.taper[end] + (divided ? 0.5 * road.median.width[end] : 0.0))};
				cap(vertices(Material, lighting_data{}), axis.at(end == 0 ? 0.0 : length),
				    {{edge + direction * From, 0.0, 0.f}, {edge + direction * From, height, 0.f}, {edge + direction * To, height, 0.f}, {edge + direction * To, 0.0, 0.f}}, end == 1, tile);
			}
		};
		double reach{0.0}; // how far from the edge of the surface the next thing starts
		double level{0.0}; // and how high
		if (kerbed)
		{
			auto const tile{static_cast<double>(texture_ratio(road.kerbmaterial)) * texturelength};
			double const width{road.kerbwidth};
			close(road.kerbmaterial, 0.0, width);
			std::vector<profile_point> kerb{{0.0, 0.0, 0.f, 0.0}, {0.0, height, static_cast<float>(height / tile), 0.0}, {0.0, height, static_cast<float>((height + width) / tile), width}};
			if (false == sided || data.type != side_type::sidewalk)
			{
				// with nothing raised behind it the kerb has a back
				kerb.push_back({0.0, 0.0, static_cast<float>((2.0 * height + width) / tile), width});
			}
			emit(road.kerbmaterial, kerb);
			reach = width;
		}
		if (sided && data.type == side_type::shoulder)
		{
			// the image is laid out like the one of the legacy roads: the edge of the surface on its right, the bank on its left half
			std::vector<profile_point> profile{{0.0, 0.0, 1.f, reach}, {0.0, 0.0, 0.5f, reach + data.width}};
			reach += data.width;
			auto const &bank{road.banks[side]};
			glm::dvec2 const start{bank.set ? bank.width[0] : road.slope.x, bank.set ? bank.drop[0] : road.slope.y};
			glm::dvec2 const end{bank.set ? bank.width[1] : road.slope.x, bank.set ? bank.drop[1] : road.slope.y};
			if (start.x > 0.0 || end.x > 0.0)
			{
				profile.push_back({0.0, -start.y, 0.f, reach + start.x, 0.0, end.x - start.x, start.y - end.y});
			}
			emit(data.material, profile);
		}
		else if (sided)
		{
			// the image starts at the foot of the kerb, and is laid out in its own proportions
			auto const tile{static_cast<double>(texture_ratio(data.material)) * texturelength};
			std::vector<profile_point> profile;
			if (false == kerbed)
			{
				profile.push_back({0.0, 0.0, 0.f, 0.0});
			}
			profile.push_back({0.0, height, static_cast<float>(height / tile), reach});
			profile.push_back({0.0, height, static_cast<float>((height + data.width) / tile), reach + data.width});
			emit(data.material, profile);
			close(data.material, reach, reach + data.width);
			reach += data.width;
			level = height;
		}
		// a bank next to something other than a shoulder is covered with a material of its own
		auto const &bank{road.banks[side]};
		if ((false == sided || data.type != side_type::shoulder) && bank.set && usable(road.bankmaterial) && (bank.width[0] > 0.f || bank.width[1] > 0.f))
		{
			auto const tile{static_cast<double>(texture_ratio(road.bankmaterial)) * texturelength};
			profile_point foot{0.0, level - bank.drop[0], static_cast<float>(std::max(bank.width[0], bank.width[1]) / tile), reach + bank.width[0]};
			foot.grow = static_cast<double>(bank.width[1]) - bank.width[0];
			foot.sink = static_cast<double>(bank.drop[0]) - bank.drop[1];
			emit(road.bankmaterial, {{0.0, level, 0.f, reach}, foot});
		}
	}

	// markings. these are painted with plain colour instead of an image
	if (road.markings != marking_colour::none)
	{
		lighting_data paint;
		paint.diffuse = (road.markings == marking_colour::white ? glm::vec4{0.92f, 0.92f, 0.92f, 1.f} : glm::vec4{0.95f, 0.5f, 0.08f, 1.f});
		paint.ambient = paint.diffuse;
		auto &lines{vertices("colored", paint)};

		// Line, Offset: where the line runs on a road as wide as its lanes say, as a distance from one of the lines of the road,
		// Shift: how far from there it's kept whatever the width, Spread: which of the roadways it goes with, where the road has two,
		// From, To: part of the piece it's painted on
		auto const solid = [&](int const Line, double const Offset, double const Shift, double const Spread, double const From, double const To) {
			std::vector<profile_point> const line{{Offset, line_lift, 0.f, Shift + 0.5 * line_width, Spread, 0.0, 0.0, Line},
			                                      {Offset, line_lift, 1.f, Shift - 0.5 * line_width, Spread, 0.0, 0.0, Line}};
			loft(lines, axis, line, From, To, std::min(step, dash_step), texturelength, road);
		};
		// the dashes are fitted so the gaps at both ends of the road are a half of the regular one, which makes them match the next piece
		auto const dashed = [&](int const Line, double const Offset, double const Shift, double const Spread, double const From, double const To) {
			auto const count{std::max(1, static_cast<int>(std::lround(length / dash_period)))};
			auto const period{length / count};
			std::vector<profile_point> const line{{Offset, line_lift, 0.f, Shift + 0.5 * line_width, Spread, 0.0, 0.0, Line},
			                                      {Offset, line_lift, 1.f, Shift - 0.5 * line_width, Spread, 0.0, 0.0, Line}};
			for (int dash = 0; dash < count; ++dash)
			{
				auto const from{(dash + 1.0 / 3.0) * period};
				if (from < From || from + period / 3.0 > To)
				{
					continue;
				}
				loft(lines, axis, line, from, from + period / 3.0, dash_step, texturelength, road);
			}
		};
		// part of the piece the line between two lanes is painted on. a lane the road gains or loses along the piece
		// gets its line where there's room for a half of it
		auto const stretch = [&](std::size_t const Boundary) {
			auto const against{static_cast<std::size_t>(road.backward)};
			std::pair<double, double> result{0.0, length};
			if (false == changing || Boundary + 1 == against)
			{
				return result;
			}
			// the one of the two which is further from where the directions meet
			auto const outer{Boundary + 1 < against ? Boundary : Boundary + 1};
			if (road.lane_at(outer, 0) && road.lane_at(outer, 1))
			{
				return result;
			}
			// what the direction needs to be as wide as for the line, on a road as wide as its lanes say
			auto needed{0.5 * road.lanes[outer].width};
			for (auto lane{outer < against ? outer + 1 : against}; lane < (outer < against ? against : outer); ++lane)
			{
				needed += road.lanes[lane].width;
			}
			int const samples{64};
			auto const room = [&](int const Sample) {
				auto const fraction{static_cast<double>(Sample) / samples};
				auto const half{0.5 * road.breadth(fraction)};
				auto const middle{road.middle(fraction)};
				auto const scale{glm::mix(static_cast<double>(road.taper[0]), static_cast<double>(road.taper[1]), taper_progress(fraction))};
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
			result = {length * first / samples, length * last / samples};
			return result;
		};

		// edges of the surface
		auto const inset{edge_inset + 0.5 * line_width};
		if (0.5 * std::min(road.width(0) * road.taper[0], road.width(1) * road.taper[1]) - inset > 0.5)
		{
			solid(changing ? anchor_left : anchor_axis, changing ? 0.0 : halfwidth, -inset, divided ? 0.5 : 0.0, 0.0, length);
			solid(changing ? anchor_right : anchor_axis, changing ? 0.0 : -halfwidth, inset, divided ? -0.5 : 0.0, 0.0, length);
		}
		// lines between the lanes. a lane can be left across a dashed line, or across a pair of lines if the dashed one is on its side
		auto offset{halfwidth};
		for (std::size_t boundary = 0; boundary < road.changes.size() && boundary < road.lanes.size(); ++boundary)
		{
			offset -= road.lanes[boundary].width;
			auto const opposite{road.backward > 0 && boundary + 1 == static_cast<std::size_t>(road.backward)};
			auto const pair{0.5 * (line_width + line_spacing)};
			// the lanes keep their widths, and so the lines between them keep their distance from where the directions meet
			auto const from{changing ? anchor_middle : anchor_axis};
			auto const place{changing ? offset - divide : offset};
			auto const range{stretch(boundary)};
			if (changing && range.second - range.first < 1.0)
			{
				continue;
			}
			if (opposite && divided)
			{
				// each of the two roadways gets its edge line
				solid(from, place, inset, 0.5, range.first, range.second);
				solid(from, place, -inset, -0.5, range.first, range.second);
				continue;
			}
			auto const spread{false == divided ? 0.0 : boundary + 1 < static_cast<std::size_t>(road.backward) ? 0.5 : -0.5};
			switch (road.changes[boundary])
			{
			case change_both:
			{
				dashed(from, place, 0.0, spread, range.first, range.second);
				break;
			}
			case change_toright:
			{
				dashed(from, place, pair, spread, range.first, range.second);
				solid(from, place, -pair, spread, range.first, range.second);
				break;
			}
			case change_toleft:
			{
				solid(from, place, pair, spread, range.first, range.second);
				dashed(from, place, -pair, spread, range.first, range.second);
				break;
			}
			default:
			{
				if (opposite)
				{
					// traffic going opposite ways is kept apart with a double line
					solid(from, place, pair, spread, range.first, range.second);
					solid(from, place, -pair, spread, range.first, range.second);
				}
				else
				{
					solid(from, place, 0.0, spread, range.first, range.second);
				}
				break;
			}
			}
		}
		if (divided && road.median.type == median_type::painted && length > 0.0)
		{
			// what's between the roadways is closed to the traffic: slanted stripes are led from one edge line to the other
			double const period{3.0};
			double const stripe{0.5};
			glm::vec3 const upwards{0.f, 1.f, 0.f};
			auto const gap_at = [&](double const Station) { return glm::mix(static_cast<double>(road.median.width[0]), static_cast<double>(road.median.width[1]), taper_progress(Station / length)); };
			// point of the edge of one of the roadways, a bit into what's between them. Side: 1 for the left one, -1 for the right one
			auto const edge = [&](double const Station, double const Side) {
				auto const station{std::clamp(Station, 0.0, length)};
				auto const frame{axis.at(station)};
				return frame.position + frame.left * (meeting(station) + Side * std::max(0.0, 0.5 * gap_at(station) - 2.0 * inset)) + up * line_lift;
			};
			// the stripes are spread evenly over the piece, and none of them reaches past its ends
			auto const count{std::max(1, static_cast<int>(std::lround(length / period)))};
			auto const spacing{length / count};
			for (int index = 0; index < count; ++index)
			{
				auto const centre{(index + 0.5) * spacing};
				auto const gap{gap_at(centre)};
				if (gap < 1.0)
				{
					continue;
				}
				// a stripe gets as far along the road as it gets across it, as long as that leaves room for the next one
				auto const slant{std::clamp(gap, 0.0, std::max(0.0, spacing - stripe - 0.25))};
				auto const station{centre - 0.5 * (slant + stripe)};
				auto const leftstart{edge(station, 1.0)};
				auto const leftend{edge(station + stripe, 1.0)};
				auto const rightstart{edge(station + slant, -1.0)};
				auto const rightend{edge(station + slant + stripe, -1.0)};
				lines.push_back({leftstart, upwards, {0.f, 0.f}});
				lines.push_back({rightstart, upwards, {1.f, 0.f}});
				lines.push_back({leftend, upwards, {0.f, 1.f}});
				lines.push_back({rightstart, upwards, {1.f, 0.f}});
				lines.push_back({rightend, upwards, {1.f, 1.f}});
				lines.push_back({leftend, upwards, {0.f, 1.f}});
			}
		}
	}

	// the gaps along the rails of a level crossing, where the surface lies in the plane of the heads of a track the road crosses
	m_gaps.clear();
	m_gaptracks.clear();
	m_bridges.clear();
	m_covers.clear();
	{
		auto const reach{crossing_reach(road)};
		std::vector<TTrack const *> sources;
		auto const rails{rails_under(road, reach, sources)};
		// the crossing the piece is a part of: a piece the editor laid over it takes its surface, at a skew too
		auto const crossing{crossing_of(road, reach)};
		auto const follows{road_crossing::follows(road.axis, crossing)};
		// the crossing panels lying around: the road leaves its surface out under them, the grooves go on along them
		auto const &start{road.axis.points[segment_data::point::start]};
		auto const &end{road.axis.points[segment_data::point::end]};
		glm::dvec2 low{glm::min(glm::dvec2{start.x, start.z}, glm::dvec2{end.x, end.z})};
		glm::dvec2 high{glm::max(glm::dvec2{start.x, start.z}, glm::dvec2{end.x, end.z})};
		// the control vectors bow a curved piece out by a third of their length at most
		for (auto const &[corner, control] : {std::pair{start, road.axis.points[segment_data::point::control1]}, std::pair{end, road.axis.points[segment_data::point::control2]}})
		{
			low = glm::min(low, glm::dvec2{corner.x + control.x, corner.z + control.z});
			high = glm::max(high, glm::dvec2{corner.x + control.x, corner.z + control.z});
		}
		// the panels reach along the tracks past the road
		auto const panels{crossing_panels_near(low - glm::dvec2{reach + 12.0}, high + glm::dvec2{reach + 12.0})};
		std::vector<std::vector<world_vertex> *> all;
		for (auto &entry : batches)
			all.push_back(&entry.vertices);
		auto built{road_crossing::build(all, road.axis, reach, rails, road.texturelength, panels, follows ? &crossing : nullptr)};
		for (auto const index : built.tracks)
			if (std::find(m_gaptracks.begin(), m_gaptracks.end(), sources[index]) == m_gaptracks.end())
				m_gaptracks.push_back(sources[index]);
		m_gaps = std::move(built.holes);
		m_bridges = std::move(built.bridges);
		m_covers = std::move(built.covers);
		// the grooves and the strips beside the rails in the look of the surface
		if (road.surface != "none" && (false == built.grooves.empty() || false == built.fills.empty()))
		{
			auto &surface{vertices(road.surface, lighting_data{})};
			surface.insert(surface.end(), built.grooves.begin(), built.grooves.end());
			surface.insert(surface.end(), built.fills.begin(), built.fills.end());
		}
	}

	for (auto &entry : batches)
		road_crossing::weld(entry.vertices);
	std::vector<scene::shape_node> shapes;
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

// banks holding geometry put in the scene by the owned shapes
std::unordered_set<std::uint32_t> ownedbanks;

double const junction_reach{0.25}; // an end of a road this close to an arm is attached to it
double const junction_fit{0.05}; // a lane has to end this close to where the junction expects it
int const corner_steps{6}; // pieces a rounded corner is made of
double const stopline_width{0.5};
double const stopline_inset{0.2}; // distance of a stop line from the end of its road
double const gate_period{0.2}; // seconds between looks at the traffic around a junction
double const gate_reach{120.0}; // how far back along the lanes leading to a junction the vehicles are looked for
double const gate_gap{6.0}; // a vehicle this many seconds from a junction starts to matter to the others, and is told about them
double const gate_zone{15.0}; // and so does one this close, however slow it goes
double const gate_commit{8.0}; // a vehicle let through this close to the junction is on its way, the others wait for it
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

// what the edge of a junction is lined with, from the edge outwards. Bank: slope leading to the ground from that edge
std::vector<edge_lining> edge_linings(junction_node::state const &State, road_node::bank_data const &Bank)
{
	std::vector<edge_lining> linings;
	auto const usable = [](std::string const &Material) { return false == Material.empty() && Material != "none"; };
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
			kerb.profile.push_back({width, 0.0, static_cast<float>((2.0 * height + width) / tile)});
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
		glm::dvec2 const start{Bank.set ? Bank.width[0] : State.slope.x, Bank.set ? Bank.drop[0] : State.slope.y};
		glm::dvec2 const end{Bank.set ? Bank.width[1] : State.slope.x, Bank.set ? Bank.drop[1] : State.slope.y};
		if (start.x > 0.0 || end.x > 0.0)
		{
			shoulder.profile.push_back({reach + start.x, -start.y, 0.f, end.x - start.x, start.y - end.y});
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
			sidewalk.profile.push_back({0.0, 0.0, 0.f});
		}
		sidewalk.profile.push_back({reach, height, static_cast<float>(height / tile)});
		sidewalk.profile.push_back({reach + side.width, height, static_cast<float>((height + side.width) / tile)});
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

// direction on the ground as a vector in space
glm::dvec3 flat(glm::dvec2 const &Direction)
{
	return glm::dvec3{Direction.x, 0.0, Direction.y};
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
	auto const direction{control != glm::dvec3{0.0} ? (Atend ? -control : control) : path.points[segment_data::point::end] - path.points[segment_data::point::start]};
	auto const run{glm::length(glm::dvec2{direction.x, direction.z})};
	return run > 1e-6 ? direction.y / run : 0.0;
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
		return extension.pNexts[1] == Lane ? 5 : extension.pPrevs[1] == Lane ? -4 : 0;
	}
	return extension.pPrevs[1] == Lane ? -2 : 0;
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
		ownedbanks.emplace(m_bank.bank);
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
	// our shapes are told from the others by their geometry. the renderer reclaims the chunks once they're no longer drawn
	auto &shapes{m_section->m_shapes};
	shapes.erase(std::remove_if(shapes.begin(), shapes.end(),
	                            [this](scene::shape_node const &Shape) {
		                            auto const handle{Shape.data().geometry};
		                            return std::any_of(m_geometry.begin(), m_geometry.end(), [&handle](gfx::geometry_handle const &Own) { return Own.bank == handle.bank && Own.chunk == handle.chunk; });
	                            }),
	             shapes.end());
	m_geometry.clear();
	m_section = nullptr;
}

// true if specified geometry was put in the scene by any object of this class
bool owned_shapes::owns(gfx::geometry_handle const &Geometry)
{
	return Geometry.bank != 0 && ownedbanks.count(Geometry.bank) != 0;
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
	if (std::find(environments.begin(), environments.end(), environment) == environments.end())
	{
		environment = "flat";
	}
}

// width of the road at specified arm
double junction_node::state::arm_width(std::size_t const Arm) const
{
	return Arm < arms.size() ? static_cast<double>(arms[Arm].incoming + arms[Arm].outgoing) * arms[Arm].width + arms[Arm].median : 0.0;
}

// where a lane of an arm meets the junction; the lanes of each kind are counted from the middle of the road, starting with 1
glm::dvec3 junction_node::state::lane_point(std::size_t const Arm, bool const Incoming, int const Lane) const
{
	auto const &arm{arms[Arm]};
	// seen from the junction the traffic coming in is on the left side of the road, and the one going out on the right
	auto const divide{0.5 * arm_width(Arm) - static_cast<double>(arm.incoming) * arm.width};
	// what keeps the two directions apart lies past the lanes coming in
	auto const offset{Incoming ? divide + (Lane - 0.5) * arm.width : divide - arm.median - (Lane - 0.5) * arm.width};
	return arm.position + flat(left_of(arm.direction)) * offset;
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
	std::sort(order.begin(), order.end(), [this](std::size_t const Left, std::size_t const Right) { return std::atan2(arms[Left].direction.x, arms[Left].direction.y) < std::atan2(arms[Right].direction.x, arms[Right].direction.y); });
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
		auto const right{arm.position - flat(left_of(arm.direction)) * halfwidth};
		auto const left{arm.position + flat(left_of(arm.direction)) * halfwidth};
		auto const nextright{next.position - flat(left_of(next.direction)) * nexthalfwidth};
		points.emplace_back(right);
		points.emplace_back(left);
		// the corner is bent towards the point where the edges of both roads would meet, if there's a reasonable one
		auto control{0.5 * (left + nextright)};
		auto const cross{arm.direction.x * next.direction.y - arm.direction.y * next.direction.x};
		if (std::abs(cross) > 0.05)
		{
			// left - arm.direction * t == nextright - next.direction * s
			glm::dvec2 const delta{nextright.x - left.x, nextright.z - left.z};
			auto const t{-(delta.x * next.direction.y - delta.y * next.direction.x) / cross};
			auto const s{-(delta.x * arm.direction.y - delta.y * arm.direction.x) / cross};
			if (t > 0.0 && s > 0.0 && t < 100.0 && s < 100.0)
			{
				control = left - flat(arm.direction) * t;
				control.y = 0.5 * (left.y + nextright.y);
			}
		}
		std::vector<glm::dvec3> corner{left};
		for (int step = 1; step < corner_steps; ++step)
		{
			auto const t{static_cast<double>(step) / corner_steps};
			auto const point{(1.0 - t) * (1.0 - t) * left + 2.0 * (1.0 - t) * t * control + t * t * nextright};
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
void junction_node::import_from(cParser &Input, glm::dvec3 const &Offset)
{
	auto const label{m_name.empty() ? std::string{"unnamed junction"} : "junction \"" + m_name + "\""};

	m_state = state{};
	Input.getTokens(3);
	Input >> m_state.centre.x >> m_state.centre.y >> m_state.centre.z;
	m_state.centre += Offset;
	std::vector<int> stoplines;
	// what's said about the arms may come ahead of them, so it waits until all is read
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

	auto token{Input.getToken<std::string>()};
	while (false == token.empty() && token != "endjunction")
	{
		if (token == "arm")
		{
			// arm <position> <direction x z> <lanes in> <lanes out> <lane width>
			arm_data arm;
			Input.getTokens(3);
			Input >> arm.position.x >> arm.position.y >> arm.position.z;
			arm.position += Offset;
			Input.getTokens(2);
			Input >> arm.direction.x >> arm.direction.y;
			Input.getTokens(3);
			Input >> arm.incoming >> arm.outgoing >> arm.width;
			m_state.arms.emplace_back(arm);
		}
		else if (token == "surface")
		{
			m_state.surface = Input.getToken<std::string>();
			replace_slashes(m_state.surface);
		}
		else if (token == "texlength")
		{
			Input.getTokens();
			Input >> m_state.texturelength;
		}
		else if (token == "markings")
		{
			auto const colour{Input.getToken<std::string>()};
			m_state.markings = (colour == "white" ? road_node::marking_colour::white : colour == "orange" ? road_node::marking_colour::orange : road_node::marking_colour::none);
		}
		else if (token == "side")
		{
			// side <none|shoulder|sidewalk> <width> <material>
			auto const type{Input.getToken<std::string>()};
			Input.getTokens();
			Input >> m_state.side.width;
			m_state.side.material = Input.getToken<std::string>();
			replace_slashes(m_state.side.material);
			m_state.side.type = (type == "shoulder" ? road_node::side_type::shoulder : type == "sidewalk" ? road_node::side_type::sidewalk : road_node::side_type::none);
			if (type != "shoulder" && type != "sidewalk" && type != "none")
			{
				ErrorLog("Bad junction: unknown kind of side \"" + type + "\" defined for " + label);
			}
		}
		else if (token == "kerb")
		{
			Input.getTokens();
			Input >> m_state.kerbheight;
		}
		else if (token == "slope")
		{
			// slope <width> <drop>
			Input.getTokens(2);
			Input >> m_state.slope.x >> m_state.slope.y;
		}
		else if (token == "kerbs")
		{
			// kerbs <width> <material>
			m_state.kerbs = true;
			Input.getTokens();
			Input >> m_state.kerbwidth;
			m_state.kerbmaterial = Input.getToken<std::string>();
			replace_slashes(m_state.kerbmaterial);
		}
		else if (token == "stopline")
		{
			// stopline <number of an arm, counted from 1>; the arms it's for may come later, so the numbers wait
			int number{0};
			Input.getTokens();
			Input >> number;
			stoplines.emplace_back(number);
		}
		else if (token == "priority")
		{
			// priority <number of an arm, counted from 1> <none|main|yield|stop>
			int number{0};
			Input.getTokens();
			Input >> number;
			priorities.emplace_back(number, Input.getToken<std::string>());
		}
		else if (token == "crosswalk")
		{
			// crosswalk <number of an arm, counted from 1> <length>
			int number{0};
			float length{0.f};
			Input.getTokens(2);
			Input >> number >> length;
			crosswalks.emplace_back(number, length);
		}
		else if (token == "cornerbank")
		{
			// cornerbank <number of an arm> <width at that road> <drop at that road> <width at the next road> <drop at the next road>
			int number{0};
			road_node::bank_data bank;
			bank.set = true;
			Input.getTokens(5);
			Input >> number >> bank.width[0] >> bank.drop[0] >> bank.width[1] >> bank.drop[1];
			banks.emplace_back(number, bank);
		}
		else if (token == "bankmaterial")
		{
			m_state.bankmaterial = Input.getToken<std::string>();
			replace_slashes(m_state.bankmaterial);
		}
		else if (token == "median")
		{
			// median <gap|painted|island> <material>
			auto const type{Input.getToken<std::string>()};
			m_state.median = (type == "gap" ? road_node::median_type::gap : type == "island" ? road_node::median_type::island : road_node::median_type::painted);
			m_state.medianmaterial = Input.getToken<std::string>();
			replace_slashes(m_state.medianmaterial);
		}
		else if (token == "armmedian")
		{
			// armmedian <number of an arm, counted from 1> <width>
			int number{0};
			float width{0.f};
			Input.getTokens(2);
			Input >> number >> width;
			medians.emplace_back(number, width);
		}
		else if (token == "turns")
		{
			// turns <number of an arm> <lane leading in, counted from the middle of the road> <letters out of l, s, r>
			turn_property property;
			property.arm = 0;
			property.lane = 0;
			Input.getTokens(2);
			Input >> property.arm >> property.lane;
			property.ways = Input.getToken<std::string>();
			turns.emplace_back(property);
		}
		else if (token == "velocity")
		{
			Input.getTokens();
			Input >> m_state.velocity;
		}
		else if (token == "friction")
		{
			Input.getTokens();
			Input >> m_state.friction;
		}
		else if (token == "environment")
		{
			m_state.environment = Input.getToken<std::string>();
		}
		else
		{
			ErrorLog("Bad junction: unknown property: \"" + token + "\" defined for " + label);
		}
		token = Input.getToken<std::string>();
	}
	for (auto const number : stoplines)
	{
		if (number < 1 || number > static_cast<int>(m_state.arms.size()))
		{
			ErrorLog("Bad junction: " + label + " has no arm " + std::to_string(number) + " to put a stop line at");
			continue;
		}
		m_state.arms[number - 1].stopline = true;
	}
	for (auto const &entry : medians)
	{
		if (entry.first < 1 || entry.first > static_cast<int>(m_state.arms.size()))
		{
			ErrorLog("Bad junction: " + label + " has no arm " + std::to_string(entry.first) + " to set the median for");
			continue;
		}
		m_state.arms[entry.first - 1].median = entry.second;
	}
	for (auto const &entry : crosswalks)
	{
		if (entry.first < 1 || entry.first > static_cast<int>(m_state.arms.size()))
		{
			ErrorLog("Bad junction: " + label + " has no arm " + std::to_string(entry.first) + " to paint a pedestrian crossing at");
			continue;
		}
		m_state.arms[entry.first - 1].crosswalk = entry.second;
	}
	for (auto const &entry : banks)
	{
		if (entry.first < 1 || entry.first > static_cast<int>(m_state.arms.size()))
		{
			ErrorLog("Bad junction: " + label + " has no arm " + std::to_string(entry.first) + " to set the bank for");
			continue;
		}
		m_state.arms[entry.first - 1].bank = entry.second;
	}
	for (auto const &entry : priorities)
	{
		if (entry.first < 1 || entry.first > static_cast<int>(m_state.arms.size()))
		{
			ErrorLog("Bad junction: " + label + " has no arm " + std::to_string(entry.first) + " to set the right of way for");
			continue;
		}
		auto &priority{m_state.arms[entry.first - 1].priority};
		priority = (entry.second == "main" ? right_of_way::priority : entry.second == "yield" ? right_of_way::yield : entry.second == "stop" ? right_of_way::stop : right_of_way::none);
		if (entry.second != "main" && entry.second != "yield" && entry.second != "stop" && entry.second != "none")
		{
			ErrorLog("Bad junction: unknown right of way \"" + entry.second + "\" defined for " + label);
		}
	}
	for (auto const &entry : turns)
	{
		if (entry.arm < 1 || entry.arm > static_cast<int>(m_state.arms.size()) || entry.lane < 1 || entry.lane > m_state.arms[entry.arm - 1].incoming)
		{
			ErrorLog("Bad junction: " + label + " has no lane " + std::to_string(entry.lane) + " leading in at arm " + std::to_string(entry.arm));
			continue;
		}
		auto &lanes{m_state.arms[entry.arm - 1].turns};
		lanes.resize(std::max(lanes.size(), static_cast<std::size_t>(entry.lane)), 0);
		auto const has = [&entry](char const Way) { return entry.ways.find(Way) != std::string::npos; };
		lanes[entry.lane - 1] = (has('l') ? turn_left : 0) | (has('s') ? turn_straight : 0) | (has('r') ? turn_right : 0);
	}
	if (m_state.arms.size() < 2 || m_state.arms.size() > 4)
	{
		ErrorLog("Bad junction: " + label + " has " + std::to_string(m_state.arms.size()) + " arms, it takes 2 to 4");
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
	road.axis.points[segment_data::point::control1] = glm::dvec3{0.0} - flat(from.direction) * (0.39 * span);
	road.axis.points[segment_data::point::control2] = glm::dvec3{0.0} - flat(to.direction) * (0.39 * span);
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

// makes paths leading through the junction, between the lanes of the roads attached to it at the moment
void junction_node::create_links()
{
	m_movements.clear();
	auto const &arms{m_state.arms};
	// lanes of the roads attached to the arms; a road is attached if one of its ends is where the arm is
	struct arm_lanes
	{
		std::vector<TTrack *> incoming;
		std::vector<TTrack *> outgoing;
		float weight{100.f}; // how willing the drivers are to leave by the road
	};
	std::vector<arm_lanes> lanes(arms.size());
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
			auto const &layout{road->definition()};
			for (auto const atend : {false, true})
			{
				if (glm::distance(layout.axis.points[atend ? segment_data::point::end : segment_data::point::start], arms[arm].position) > junction_reach)
				{
					continue;
				}
				lanes[arm].weight = layout.weight;
				// the lanes heading for this end of the road lead into the junction, the others lead out of it
				for (int lane = 1; lane <= arms[arm].incoming; ++lane)
				{
					// the road may have other lanes at its other end; it's the ones it has here which count
					auto const index{layout.lane_index((atend ? "f" : "b") + std::to_string(lane))};
					auto *track{index >= 0 ? road->lane_track(static_cast<std::size_t>(index), atend ? 1 : 0) : nullptr};
					if (track != nullptr && glm::distance(glm::dvec3{track->CurrentSegment()->FastGetPoint_1()}, m_state.lane_point(arm, true, lane)) < junction_fit)
					{
						lanes[arm].incoming[lane - 1] = track;
					}
				}
				for (int lane = 1; lane <= arms[arm].outgoing; ++lane)
				{
					auto const index{layout.lane_index((atend ? "b" : "f") + std::to_string(lane))};
					auto *track{index >= 0 ? road->lane_track(static_cast<std::size_t>(index), atend ? 1 : 0) : nullptr};
					if (track != nullptr && glm::distance(glm::dvec3{track->CurrentSegment()->FastGetPoint_0()}, m_state.lane_point(arm, false, lane)) < junction_fit)
					{
						lanes[arm].outgoing[lane - 1] = track;
					}
				}
			}
		}
	}

	enum class way
	{
		left,
		straight,
		right
	};
	struct exit_data
	{
		std::size_t arm;
		double turn;
		way kind;
		TTrack *track;
	};
	std::ostringstream text;
	text.precision(std::numeric_limits<double>::digits10);
	auto const write_point = [&text](glm::dvec3 const &Point) { text << Point.x << ' ' << Point.y << ' ' << Point.z << ' '; };

	for (std::size_t arm = 0; arm < arms.size(); ++arm)
	{
		auto const heading{-arms[arm].direction};
		// the other arms with a road to leave by, from the leftmost to the rightmost
		std::vector<exit_data> exits;
		for (std::size_t other = 0; other < arms.size(); ++other)
		{
			if (other == arm || std::all_of(lanes[other].outgoing.begin(), lanes[other].outgoing.end(), [](TTrack const *Track) { return Track == nullptr; }))
			{
				continue;
			}
			exits.push_back({other, turn_angle(heading, arms[other].direction), way::straight, nullptr});
		}
		std::sort(exits.begin(), exits.end(), [](exit_data const &Left, exit_data const &Right) { return Left.turn > Right.turn; });
		if (exits.size() == 3)
		{
			exits[0].kind = way::left;
			exits[2].kind = way::right;
		}
		else
		{
			auto const sideways{glm::radians(50.0)};
			for (auto &exit : exits)
			{
				exit.kind = (exit.turn > sideways ? way::left : exit.turn < -sideways ? way::right : way::straight);
			}
			if (exits.size() == 2 && exits[0].kind == exits[1].kind)
			{
				// two ways of the same kind are told apart by which one is more to the left
				if (exits[0].kind == way::right)
				{
					exits[0].kind = way::straight;
				}
				else if (exits[0].kind == way::left)
				{
					exits[1].kind = way::straight;
				}
				else
				{
					exits[0].kind = way::left;
					exits[1].kind = way::right;
				}
			}
		}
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
			std::vector<exit_data> ways;
			for (auto const &exit : exits)
			{
				auto const allowed{turns != 0 ? (turns & (exit.kind == way::left ? turn_left : exit.kind == way::right ? turn_right : turn_straight)) != 0 :
				                                lanecount == 1 || exit.kind == way::straight || (exit.kind == way::left && lane == 1) || (exit.kind == way::right && lane == lanecount)};
				if (allowed)
				{
					ways.emplace_back(exit);
				}
			}
			if (ways.empty())
			{
				ways = exits;
			}
			for (auto &exit : ways)
			{
				// the lane of the same number on the road to leave by, or the nearest one there is
				auto const &candidates{lanes[exit.arm].outgoing};
				for (int shift = 0; shift < static_cast<int>(candidates.size()) && exit.track == nullptr; ++shift)
				{
					for (auto const index : {lane - 1 - shift, lane - 1 + shift})
					{
						if (index >= 0 && index < static_cast<int>(candidates.size()) && candidates[index] != nullptr)
						{
							exit.track = candidates[index];
							break;
						}
					}
				}
				if (exit.track == nullptr)
				{
					exit.track = candidates.back();
				}
			}
			ways.erase(std::remove_if(ways.begin(), ways.end(), [](exit_data const &Exit) { return Exit.track == nullptr; }), ways.end());
			if (ways.empty())
			{
				continue;
			}
			if (ways.size() == 3)
			{
				// the legacy crossroads has the way straight ahead at its second point, the left one at the third and the right one at the fourth
				std::swap(ways[0], ways[1]);
			}
			if (exits.size() == 1 && lane == lanecount)
			{
				// where the only road to leave by has more lanes than the one coming in, the road gets wider: the lanes it gains
				// are entered from the outermost lane. a path has up to three ways out, so that's two lanes gained at most
				auto const &candidates{lanes[exits[0].arm].outgoing};
				for (auto extra = static_cast<std::size_t>(lanecount); extra < candidates.size() && ways.size() < 3; ++extra)
				{
					if (candidates[extra] != nullptr && candidates[extra] != ways.front().track)
					{
						auto way{ways.front()};
						way.track = candidates[extra];
						ways.emplace_back(way);
					}
				}
			}

			// shape of the ways: each leaves the lane coming in the way that lane goes, and joins the lane going out the way that one goes
			glm::dvec3 const start{entry->CurrentSegment()->FastGetPoint_1()};
			std::vector<glm::dvec3> ends;
			std::vector<glm::dvec3> endcontrols;
			double reach{0.0};
			for (auto const &exit : ways)
			{
				glm::dvec3 const end{exit.track->CurrentSegment()->FastGetPoint_0()};
				auto const span{glm::distance(start, end)};
				ends.emplace_back(end);
				// the slopes of the lanes are carried on, so a junction on a hill doesn't make a step
				endcontrols.emplace_back(-(flat(arms[exit.arm].direction) + up * lane_grade(*exit.track, false)) * (0.39 * span));
				reach += 0.39 * span / ways.size();
			}
			auto const startcontrol{(flat(heading) + up * lane_grade(*entry, true)) * reach};
			gate_data gate;
			gate.arm = arm;
			gate.lane = lane;
			gate.entry = entry;
			gate.line = start;
			// what a driver calls each way, once they picked it: the number of the path of the crossroads it's on, negative if it's taken against the path
			int const codes2[]{1, -2};
			int const codes3[]{1, 5, -4};
			for (std::size_t idx = 0; idx < ways.size(); ++idx)
			{
				segment_data movement;
				movement.points[segment_data::point::start] = start;
				movement.points[segment_data::point::control1] = startcontrol;
				movement.points[segment_data::point::control2] = endcontrols[idx];
				movement.points[segment_data::point::end] = ends[idx];
				m_movements.emplace_back(movement);
				way_data route;
				route.exit = ways[idx].arm;
				route.kind = (ways[idx].kind == way::left ? turn_left : ways[idx].kind == way::right ? turn_right : turn_straight);
				route.code = (ways.size() == 3 ? codes3[idx] : ways.size() == 2 ? codes2[idx] : 0);
				route.track = ways[idx].track;
				route.path = movement;
				gate.ways.emplace_back(route);
			}

			text.str("");
			text << (ways.size() == 1 ? "road " : "cross ") << glm::distance(start, ends[0]) << ' ' << arms[arm].width << ' ' << m_state.friction << ' ' << m_state.sounddistance << ' ' << m_state.quality << " 0 " << m_state.environment << " unvis ";
			// first path: from the lane coming in to the first way out
			write_point(start);
			text << "0 ";
			write_point(startcontrol);
			write_point(endcontrols[0]);
			write_point(ends[0]);
			text << "0 0 ";
			if (ways.size() == 2)
			{
				// second path of a crossroads of three roads starts where the first one does
				write_point(start);
				text << "0 ";
				write_point(startcontrol);
				write_point(endcontrols[1]);
				write_point(ends[1]);
				text << "0 0 ";
			}
			else if (ways.size() == 3)
			{
				// second path of a crossroads of four roads runs between its third and fourth point
				write_point(ends[1]);
				text << "0 ";
				write_point(endcontrols[1]);
				write_point(endcontrols[2]);
				write_point(ends[2]);
				text << "0 0 ";
			}
			if (m_state.velocity > 0.f)
			{
				text << "velocity " << m_state.velocity << ' ';
			}
			text << "endtrack";
			auto *link{create_track(text.str(), m_links.size())};

			// the path is tied to the lanes by hand: the lanes going out are shared by the paths from all the other arms,
			// which is more than the automatic joining of path ends can express
			if (ways.size() == 1)
			{
				entry->ConnectNextPrev(link, 0);
				link->trNext = ways[0].track;
				link->iNextDirection = 0;
				if (ways[0].track->trPrev == nullptr)
				{
					ways[0].track->trPrev = link;
					ways[0].track->iPrevDirection = 1;
				}
			}
			else if (link->SwitchExtension != nullptr)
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
				int const ends2[]{1, 2};
				int const ends3[]{1, 3, 2};
				for (std::size_t idx = 0; idx < ways.size(); ++idx)
				{
					if (ways[idx].track->trPrev == nullptr)
					{
						ways[idx].track->trPrev = link;
						ways[idx].track->iPrevDirection = (ways.size() == 3 ? ends3[idx] : ends2[idx]);
					}
				}
			}
			m_links.emplace_back(link);
			gate.link = link;
			m_gates.emplace_back(std::move(gate));
		}
	}
	create_gates();
}

// sets up what the traffic of each lane leading in is told, once the ways through are made
void junction_node::create_gates()
{
	if (m_state.arms.size() < 3)
	{
		// where a road only changes its lanes nobody gets in the way of anybody
		m_gates.clear();
		return;
	}
	auto const point = [](segment_data const &Path, double const T) {
		auto const &p0{Path.points[segment_data::point::start]};
		auto const &p3{Path.points[segment_data::point::end]};
		auto const p1{p0 + Path.points[segment_data::point::control1]};
		auto const p2{p3 + Path.points[segment_data::point::control2]};
		auto const u{1.0 - T};
		auto const result{u * u * u * p0 + 3.0 * u * u * T * p1 + 3.0 * u * T * T * p2 + T * T * T * p3};
		return glm::dvec2{result.x, result.z};
	};
	int const samples{10};
	for (std::size_t index = 0; index < m_gates.size(); ++index)
	{
		auto &gate{m_gates[index]};
		// lanes the vehicles heading for the junction are on: the one leading in, and the same lane of the pieces before it
		gate.approach.emplace_back(gate.entry);
		gate.wishes.emplace_back(0);
		auto reach{glm::distance(glm::dvec3{gate.entry->CurrentSegment()->FastGetPoint_0()}, glm::dvec3{gate.entry->CurrentSegment()->FastGetPoint_1()})};
		for (auto *lane{gate.entry}; reach < gate_reach && gate.approach.size() < 16;)
		{
			auto *previous{lane->trPrev};
			// lanes a road loses join the one which is left: the vehicles on the paths leading them here are coming this way too
			if (auto const *owner{dynamic_cast<road_node const *>(lane->m_road)}; owner != nullptr)
			{
				for (auto *link : owner->links())
				{
					if (link != previous && link->trNext == lane && link->m_paths.size() == 1)
					{
						gate.approach.emplace_back(link);
						gate.wishes.emplace_back(0);
					}
				}
			}
			auto wish{0};
			if (previous != nullptr && previous->m_paths.size() > 1 && dynamic_cast<road_node const *>(previous->m_road) != nullptr)
			{
				// a path on which a road forks into more lanes: of the vehicles on it the ones which picked the way leading here count
				wish = fork_code(*previous, lane);
				if (wish == 0)
				{
					break;
				}
			}
			else if (previous == nullptr || previous->trNext != lane || dynamic_cast<road_node const *>(previous->m_road) == nullptr || previous->m_paths.size() != 1)
			{
				break;
			}
			gate.approach.emplace_back(previous);
			gate.wishes.emplace_back(wish);
			reach += glm::distance(glm::dvec3{previous->CurrentSegment()->FastGetPoint_0()}, glm::dvec3{previous->CurrentSegment()->FastGetPoint_1()});
			lane = previous;
		}
		// the order, found by the drivers a bit ahead of where the lane ends
		if (index >= m_orders.size())
		{
			m_orders.emplace_back(new road_order());
			m_orders.back()->m_name = m_name + ":gate" + std::to_string(m_orders.size());
		}
		gate.order = m_orders[index];
		gate.order->m_velocity = -1.0;
		gate.order->m_location = gate.line;
		gate.entry->m_events2.emplace_back(gate.order->m_name, gate.order);
		// ways which get in the way of each other: the ones from other roads which cross it, or lead to the same lane
		for (std::size_t way = 0; way < gate.ways.size(); ++way)
		{
			for (std::size_t other = 0; other < m_gates.size(); ++other)
			{
				if (m_gates[other].arm == gate.arm)
				{
					continue;
				}
				for (std::size_t otherway = 0; otherway < m_gates[other].ways.size(); ++otherway)
				{
					auto const &path{gate.ways[way].path};
					auto const &otherpath{m_gates[other].ways[otherway].path};
					auto nearest{std::numeric_limits<double>::max()};
					for (int first = 0; first <= samples; ++first)
					{
						for (int second = 0; second <= samples; ++second)
						{
							nearest = std::min(nearest, glm::distance(point(path, static_cast<double>(first) / samples), point(otherpath, static_cast<double>(second) / samples)));
						}
					}
					if (nearest < way_clearance)
					{
						gate.ways[way].conflicts.emplace_back(other, otherway);
					}
				}
			}
		}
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
		events.erase(std::remove_if(events.begin(), events.end(), [order](std::pair<std::string, basic_event *> const &Entry) { return Entry.second == order; }), events.end());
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

// tells the vehicles heading for the junction whether they can drive on
void junction_node::update(double const Deltatime)
{
	if (m_gates.empty())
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

	// ways a vehicle is going to take, or is on: the one its driver picked, or any of them if the driver didn't pick yet
	auto const ways_of = [](gate_data const &Gate, TDynamicObject *Vehicle) {
		auto const all{(1u << Gate.ways.size()) - 1u};
		if (Gate.ways.size() < 2)
		{
			return all;
		}
		auto const code{Vehicle->RouteWish(Gate.link)};
		for (std::size_t way = 0; way < Gate.ways.size(); ++way)
		{
			if (Gate.ways[way].code == code)
			{
				return 1u << way;
			}
		}
		return all;
	};
	// who's first in line on each lane leading in, and who's on the ways through
	auto traffic{false};
	for (auto &gate : m_gates)
	{
		TDynamicObject *first{nullptr};
		auto nearest{std::numeric_limits<double>::max()};
		for (std::size_t idx = 0; idx < gate.approach.size(); ++idx)
		{
			auto *lane{gate.approach[idx]};
			auto const wish{idx < gate.wishes.size() ? gate.wishes[idx] : 0};
			for (auto *vehicle : lane->Dynamics)
			{
				if (vehicle == nullptr)
				{
					continue;
				}
				if (wish != 0)
				{
					// on a fork: the ones which picked another lane aren't coming this way
					auto const picked{vehicle->RouteWish(lane)};
					if (picked != 0 && picked != wish)
					{
						continue;
					}
				}
				auto const position{vehicle->GetPosition()};
				auto const distance{glm::distance(glm::dvec2{position.x, position.z}, glm::dvec2{gate.line.x, gate.line.z})};
				if (distance < nearest)
				{
					nearest = distance;
					first = vehicle;
				}
			}
		}
		if (first != gate.first)
		{
			gate.first = first;
			gate.committed = false;
			gate.stopped = false;
			gate.waited = 0.0;
			gate.idle = 0.0;
		}
		gate.inside = 0;
		for (auto *vehicle : gate.link->Dynamics)
		{
			if (vehicle != nullptr)
			{
				gate.inside |= ways_of(gate, vehicle);
			}
		}
		if (first != nullptr)
		{
			gate.distance = nearest;
			gate.speed = std::abs(first->physics->V());
			gate.halflength = 0.5 * first->physics->Dim.L;
			gate.taken = ways_of(gate, first);
			gate.active = gate.distance < std::max(gate_zone, gate.speed * gate_gap) + gate.halflength;
		}
		else
		{
			gate.taken = 0;
			gate.active = false;
			gate.blocked = false;
		}
		traffic = traffic || first != nullptr || gate.inside != 0;
	}
	if (false == traffic)
	{
		if (false == m_quiet)
		{
			for (auto &gate : m_gates)
			{
				gate.order->m_velocity = -1.0;
			}
			m_quiet = true;
		}
		return;
	}
	m_quiet = false;

	auto const &arms{m_state.arms};
	auto const rank = [&arms](gate_data const &Gate) { return arms[Gate.arm].priority == right_of_way::priority ? 2 : arms[Gate.arm].priority == right_of_way::none ? 1 : 0; };
	// true if any of the ways marked for one lane gets in the way of any marked for another
	auto const clash = [this](std::size_t const Gate, unsigned const Ways, std::size_t const Other, unsigned const Otherways) {
		auto const &gate{m_gates[Gate]};
		for (std::size_t way = 0; way < gate.ways.size(); ++way)
		{
			if ((Ways & (1u << way)) == 0)
			{
				continue;
			}
			for (auto const &conflict : gate.ways[way].conflicts)
			{
				if (conflict.first == Other && (Otherways & (1u << conflict.second)) != 0)
				{
					return true;
				}
			}
		}
		return false;
	};
	auto const turns_left = [](gate_data const &Gate) {
		if (Gate.taken == 0)
		{
			return false;
		}
		for (std::size_t way = 0; way < Gate.ways.size(); ++way)
		{
			if ((Gate.taken & (1u << way)) != 0 && Gate.ways[way].kind != turn_left)
			{
				return false;
			}
		}
		return true;
	};
	// true if the first vehicle of one lane goes ahead of the first vehicle of another
	auto const precedes = [&](gate_data const &Rival, gate_data const &Gate) {
		if (rank(Rival) != rank(Gate))
		{
			return rank(Rival) > rank(Gate);
		}
		// neither has the right of way over the other: the one coming from the right goes first,
		// and so does the one coming from the opposite side, if its way is turned across
		auto const bearing{turn_angle(-arms[Gate.arm].direction, arms[Rival.arm].direction)};
		if (bearing < -glm::radians(20.0) && bearing > -glm::radians(160.0))
		{
			return true;
		}
		return std::abs(bearing) <= glm::radians(20.0) && turns_left(Gate) && false == turns_left(Rival);
	};
	// the lanes are gone through from the ones with the right of way, and among these from the one waiting the longest
	std::vector<std::size_t> order(m_gates.size());
	for (std::size_t index = 0; index < order.size(); ++index)
	{
		order[index] = index;
	}
	std::stable_sort(order.begin(), order.end(), [&](std::size_t const Left, std::size_t const Right) {
		return rank(m_gates[Left]) != rank(m_gates[Right]) ? rank(m_gates[Left]) > rank(m_gates[Right]) : m_gates[Left].waited > m_gates[Right].waited;
	});
	for (auto const index : order)
	{
		auto &gate{m_gates[index]};
		if (gate.first == nullptr || false == gate.active)
		{
			// nobody to tell anything, or too far to be bothered
			gate.blocked = false;
			gate.committed = false;
			gate.order->m_velocity = -1.0;
			continue;
		}
		auto blocked{false};
		for (std::size_t other = 0; other < m_gates.size() && false == blocked; ++other)
		{
			auto const &rival{m_gates[other]};
			if (rival.arm == gate.arm)
			{
				continue;
			}
			// the ones driving through the junction, and the ones which were let in
			if (rival.inside != 0 && clash(index, gate.taken, other, rival.inside))
			{
				blocked = true;
			}
			if (rival.first == nullptr || false == rival.active || false == clash(index, gate.taken, other, rival.taken))
			{
				continue;
			}
			if (rival.committed)
			{
				blocked = true;
			}
			// the ones to give way to. one which stands waiting for somebody else isn't waited for:
			// it'll be told to wait for this one in turn, once this one is let in
			else if (precedes(rival, gate) && false == (rival.blocked && rival.speed < 0.5))
			{
				blocked = true;
			}
		}
		if (arms[gate.arm].priority == right_of_way::stop && false == gate.stopped)
		{
			// the stop has to be made, whatever the traffic
			if (gate.speed < 0.3 && gate.distance < gate.halflength + 6.0)
			{
				gate.stopped = true;
			}
			else
			{
				blocked = true;
			}
		}
		if (blocked)
		{
			gate.committed = false;
			if (gate.speed < 0.5)
			{
				gate.waited += elapsed;
			}
		}
		else if (gate.committed)
		{
			// a vehicle which was let in and doesn't go, for whatever reason, isn't waited for forever
			gate.idle = (gate.speed < 0.5 ? gate.idle + elapsed : 0.0);
			if (gate.idle > gate_patience)
			{
				gate.committed = false;
				gate.idle = 0.0;
			}
		}
		else if (gate.distance < gate.halflength + gate_commit)
		{
			gate.committed = true;
			gate.idle = 0.0;
		}
		gate.blocked = blocked;
		gate.order->m_velocity = (blocked ? 0.0 : -1.0);
	}
}

// true if there's a vehicle on any path of the junction
bool junction_node::occupied() const
{
	return std::any_of(m_links.begin(), m_links.end(), [](TTrack const *Track) { return Track != nullptr && false == Track->Dynamics.empty(); });
}

// geometry of a junction of two roads: a stretch of road, on which the lanes of one are led to the lanes of the other
std::vector<scene::shape_node> junction_node::create_transition_shapes() const
{
	std::vector<scene::shape_node> shapes;
	auto const &arms{m_state.arms};
	auto const &from{arms[0]};
	auto const &to{arms[1]};
	// the way from the first road to the second, which leaves and joins them the way they go
	auto const p0{from.position};
	auto const p3{to.position};
	auto const span{glm::distance(p0, p3)};
	if (span < 0.1)
	{
		return shapes;
	}
	auto const p1{p0 - flat(from.direction) * (0.39 * span)};
	auto const p2{p3 - flat(to.direction) * (0.39 * span)};
	// edges of the two roadways as distances from that way, positive to the left of it. at the first road the lanes
	// leading into the junction go the way the stretch does, at the second one it's the lanes leading out of it
	struct edges
	{
		double right;
		double forward; // edge of the roadway going along the way, on the side of the other one
		double backward; // edge of the roadway going against it, on the side of the other one
		double left;
		double lanewidth;
	};
	auto const width0{m_state.arm_width(0)};
	auto const width1{m_state.arm_width(1)};
	edges const start{-0.5 * width0, -0.5 * width0 + from.incoming * from.width, 0.5 * width0 - from.outgoing * from.width, 0.5 * width0, from.width};
	edges const end{-0.5 * width1, -0.5 * width1 + to.outgoing * to.width, 0.5 * width1 - to.incoming * to.width, 0.5 * width1, to.width};
	struct section
	{
		glm::dvec3 position;
		glm::dvec3 left;
		glm::dvec3 tangent;
		double station;
		double fraction;
		edges offsets;
	};
	auto const at = [&](double const T) {
		section result;
		auto const u{1.0 - T};
		result.position = u * u * u * p0 + 3.0 * u * u * T * p1 + 3.0 * u * T * T * p2 + T * T * T * p3;
		auto const direction{3.0 * u * u * (p1 - p0) + 6.0 * u * T * (p2 - p1) + 3.0 * T * T * (p3 - p2)};
		glm::dvec2 const heading{direction.x, direction.z};
		result.tangent = (glm::length2(direction) > 1e-12 ? glm::normalize(direction) : flat(to.direction));
		result.left = flat(left_of(glm::length(heading) > 1e-9 ? glm::normalize(heading) : to.direction));
		// the edges get from where they are at one road to where they are at the other the way the edges of a road which changes its width do
		auto const blend{taper_progress(T)};
		result.offsets = {glm::mix(start.right, end.right, blend), glm::mix(start.forward, end.forward, blend), glm::mix(start.backward, end.backward, blend), glm::mix(start.left, end.left, blend),
		                  glm::mix(start.lanewidth, end.lanewidth, blend)};
		result.station = 0.0;
		result.fraction = T;
		return result;
	};
	auto const steps{std::clamp(static_cast<int>(span / 2.0), 8, 32)};
	std::vector<section> sections;
	for (int idx = 0; idx <= steps; ++idx)
	{
		sections.emplace_back(at(static_cast<double>(idx) / steps));
		if (idx > 0)
		{
			sections[idx].station = sections[idx - 1].station + glm::distance(sections[idx - 1].position, sections[idx].position);
		}
	}
	auto const length{sections.back().station};

	// triangles are gathered separately for each look
	struct batch
	{
		std::string material;
		lighting_data lighting;
		std::vector<world_vertex> vertices;
	};
	std::vector<batch> batches;
	auto const vertices = [&batches](std::string const &Material, lighting_data const &Lighting) -> std::vector<world_vertex> & {
		for (auto &entry : batches)
		{
			if (entry.material == Material && entry.lighting == Lighting)
			{
				return entry.vertices;
			}
		}
		batches.emplace_back();
		batches.back().material = Material;
		batches.back().lighting = Lighting;
		return batches.back().vertices;
	};
	auto const usable = [](std::string const &Material) { return false == Material.empty() && Material != "none"; };
	auto const place = [](section const &Section, section_corner const &Corner) { return Section.position + Section.left * Corner.offset + up * Corner.height; };
	// a band of triangles between two lines running along the stretch, from a section to another.
	// Left, Right: give the distance from the way, the height and the texture coordinate of each line at a section
	auto const strip = [&](std::vector<world_vertex> &Output, auto const &Left, auto const &Right, std::size_t const First, std::size_t const Last) {
		for (auto idx{First}; idx < Last && idx + 1 < sections.size(); ++idx)
		{
			auto const &here{sections[idx]};
			auto const &there{sections[idx + 1]};
			section_corner const left0{Left(here)};
			section_corner const right0{Right(here)};
			section_corner const left1{Left(there)};
			section_corner const right1{Right(there)};
			auto const leftstart{place(here, left0)};
			auto const rightstart{place(here, right0)};
			auto const leftend{place(there, left1)};
			auto const rightend{place(there, right1)};
			auto const facing{glm::cross(here.tangent, leftstart - rightstart)};
			glm::vec3 const normal{glm::length2(facing) < 1e-12 ? up : glm::normalize(facing)};
			auto const texturestart{static_cast<float>(here.station / m_state.texturelength)};
			auto const textureend{static_cast<float>(there.station / m_state.texturelength)};
			Output.push_back({leftstart, normal, {left0.texture, texturestart}});
			Output.push_back({rightstart, normal, {right0.texture, texturestart}});
			Output.push_back({leftend, normal, {left1.texture, textureend}});
			Output.push_back({rightstart, normal, {right0.texture, texturestart}});
			Output.push_back({rightend, normal, {right1.texture, textureend}});
			Output.push_back({leftend, normal, {left1.texture, textureend}});
		}
	};
	auto const whole{sections.size() - 1};
	// the two directions are apart at either road
	auto const apart{from.median > 0.f || to.median > 0.f};
	auto const forth{from.incoming > 0 || to.outgoing > 0};
	auto const back{from.outgoing > 0 || to.incoming > 0};
	double const height{m_state.kerbheight};

	// surface. the image is centered on the way, like it is on a road
	if (m_state.surface != "none")
	{
		auto const tile{static_cast<double>(texture_ratio(m_state.surface)) * m_state.texturelength};
		auto const along = [tile](double edges::*Edge) {
			return [tile, Edge](section const &Section) { return section_corner{Section.offsets.*Edge, 0.0, static_cast<float>(0.5 + Section.offsets.*Edge / tile)}; };
		};
		auto &surface{vertices(m_state.surface, lighting_data{})};
		if (apart && m_state.median == road_node::median_type::gap)
		{
			// a roadway for each direction, with the ground showing between them
			strip(surface, along(&edges::forward), along(&edges::right), 0, whole);
			strip(surface, along(&edges::left), along(&edges::backward), 0, whole);
		}
		else
		{
			strip(surface, along(&edges::left), along(&edges::right), 0, whole);
		}
	}
	// an island where the two directions part
	if (apart && m_state.median == road_node::median_type::island && (usable(m_state.medianmaterial) || (m_state.kerbs && usable(m_state.kerbmaterial))))
	{
		auto const &material{usable(m_state.medianmaterial) ? m_state.medianmaterial : m_state.kerbmaterial};
		auto const tile{static_cast<double>(texture_ratio(material)) * m_state.texturelength};
		auto const widest{std::max(from.median, to.median)};
		auto &island{vertices(material, lighting_data{})};
		auto const corner = [](double edges::*Edge, double const Height, float const Texture) {
			return [Edge, Height, Texture](section const &Section) { return section_corner{Section.offsets.*Edge, Height, Texture}; };
		};
		auto const top{static_cast<float>(height / tile)};
		auto const across{static_cast<float>((height + widest) / tile)};
		strip(island, corner(&edges::backward, 0.0, 0.f), corner(&edges::backward, height, top), 0, whole);
		strip(island, corner(&edges::backward, height, top), corner(&edges::forward, height, across), 0, whole);
		strip(island, corner(&edges::forward, height, across), corner(&edges::forward, 0.0, static_cast<float>((2.0 * height + widest) / tile)), 0, whole);
	}
	// what lines the edges: the same the corners of a junction of more roads get. the right edge is the corner which starts
	// at the first road, the left one is the corner which starts at the second road, so it's gone along backwards
	for (int side = 0; side < 2; ++side)
	{
		auto const sign{side == 0 ? -1.0 : 1.0};
		for (auto const &lining : edge_linings(m_state, arms[side].bank))
		{
			auto &output{vertices(lining.material, lighting_data{})};
			for (std::size_t band = 0; band + 1 < lining.profile.size(); ++band)
			{
				auto const corner = [side, sign](edge_point const &Point) {
					return [sign, &Point, side](section const &Section) {
						auto const fraction{side == 0 ? Section.fraction : 1.0 - Section.fraction};
						auto const edge{side == 0 ? Section.offsets.right : Section.offsets.left};
						return section_corner{edge + sign * (Point.offset + Point.grow * fraction), Point.height + Point.sink * fraction, Point.texture};
					};
				};
				auto const inner{corner(lining.profile[band])};
				auto const outer{corner(lining.profile[band + 1])};
				if (side == 0)
				{
					strip(output, inner, outer, 0, whole);
				}
				else
				{
					strip(output, outer, inner, 0, whole);
				}
			}
		}
	}

	// markings
	if (m_state.markings != road_node::marking_colour::none)
	{
		lighting_data paint;
		paint.diffuse = (m_state.markings == road_node::marking_colour::white ? glm::vec4{0.92f, 0.92f, 0.92f, 1.f} : glm::vec4{0.95f, 0.5f, 0.08f, 1.f});
		paint.ambient = paint.diffuse;
		auto &lines{vertices("colored", paint)};
		// a line running at some distance from one of the edges
		auto const line = [&](double edges::*Edge, double const Shift, double const Lanes, std::size_t const First, std::size_t const Last) {
			auto const side = [Edge, Shift, Lanes](double const Half, float const Texture) {
				return [Edge, Shift, Lanes, Half, Texture](section const &Section) {
					return section_corner{Section.offsets.*Edge + Shift + Lanes * Section.offsets.lanewidth + Half, line_lift, Texture};
				};
			};
			strip(lines, side(0.5 * line_width, 0.f), side(-0.5 * line_width, 1.f), First, Last);
		};
		auto const inset{edge_inset + 0.5 * line_width};
		line(&edges::right, inset, 0.0, 0, whole);
		line(&edges::left, -inset, 0.0, 0, whole);
		if (forth && back)
		{
			if (apart)
			{
				// each of the two roadways gets its edge line
				line(&edges::forward, -inset, 0.0, 0, whole);
				line(&edges::backward, inset, 0.0, 0, whole);
			}
			else
			{
				// traffic going opposite ways is kept apart with a double line
				auto const pair{0.5 * (line_width + line_spacing)};
				line(&edges::forward, pair, 0.0, 0, whole);
				line(&edges::forward, -pair, 0.0, 0, whole);
			}
		}
		// lines between the lanes of each direction, dashed. the lanes are counted from the middle of the road, so the ones
		// both roads have run all the way; a line of a lane only one of them has starts where the roadway got wide enough for the lane
		for (int direction = 0; direction < 2; ++direction)
		{
			auto const lanes{direction == 0 ? std::max(from.incoming, to.outgoing) : std::max(from.outgoing, to.incoming)};
			for (int lane = 1; lane < lanes; ++lane)
			{
				for (std::size_t idx = 0; idx < whole; ++idx)
				{
					if (std::fmod(sections[idx].station, dash_period) >= dash_period / 3.0)
					{
						continue;
					}
					auto const room = [&](section const &Section) {
						auto const &offsets{Section.offsets};
						return (direction == 0 ? offsets.forward - offsets.right : offsets.left - offsets.backward) >= (lane + 0.5) * offsets.lanewidth;
					};
					if (room(sections[idx]) && room(sections[idx + 1]))
					{
						line(direction == 0 ? &edges::forward : &edges::backward, 0.0, direction == 0 ? -lane : lane, idx, idx + 1);
					}
				}
			}
		}
		if (apart && m_state.median == road_node::median_type::painted && length > 0.0)
		{
			// what's between the roadways is closed to the traffic: slanted stripes are led from one edge line to the other
			double const period{3.0};
			double const stripe{0.5};
			glm::vec3 const upwards{0.f, 1.f, 0.f};
			// point of the edge of one of the roadways, a bit into what's between them
			auto const edge = [&](double const Station, bool const Left) {
				auto const where{at(std::clamp(Station / length, 0.0, 1.0))};
				auto const gap{where.offsets.backward - where.offsets.forward};
				auto const margin{std::min(2.0 * inset, 0.5 * gap)};
				return where.position + where.left * (Left ? where.offsets.backward - margin : where.offsets.forward + margin) + up * line_lift;
			};
			auto const count{std::max(1, static_cast<int>(std::lround(length / period)))};
			auto const spacing{length / count};
			for (int index = 0; index < count; ++index)
			{
				auto const centre{(index + 0.5) * spacing};
				auto const middle{at(std::clamp(centre / length, 0.0, 1.0))};
				auto const gap{middle.offsets.backward - middle.offsets.forward};
				if (gap < 1.0)
				{
					continue;
				}
				auto const slant{std::clamp(gap, 0.0, std::max(0.0, spacing - stripe - 0.25))};
				auto const station{centre - 0.5 * (slant + stripe)};
				auto const leftstart{edge(station, true)};
				auto const leftend{edge(station + stripe, true)};
				auto const rightstart{edge(station + slant, false)};
				auto const rightend{edge(station + slant + stripe, false)};
				lines.push_back({leftstart, upwards, {0.f, 0.f}});
				lines.push_back({rightstart, upwards, {1.f, 0.f}});
				lines.push_back({leftend, upwards, {0.f, 1.f}});
				lines.push_back({rightstart, upwards, {1.f, 0.f}});
				lines.push_back({rightend, upwards, {1.f, 1.f}});
				lines.push_back({leftend, upwards, {0.f, 1.f}});
			}
		}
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
	auto const &centre{m_state.centre};
	if (m_state.surface != "none")
	{
		// a fan of triangles spanned from the centre, with the image laid out flat over the ground
		auto const tile{static_cast<double>(texture_ratio(m_state.surface)) * m_state.texturelength};
		auto const vertex = [&](glm::dvec3 const &Point, glm::vec3 const &Normal) {
			return world_vertex{Point, Normal, {static_cast<float>(0.5 + (Point.x - centre.x) / tile), static_cast<float>(0.5 + (Point.z - centre.z) / m_state.texturelength)}};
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
		if (false == vertices.empty())
		{
			scene::shape_node shape;
			shape.make_terrain(GfxRenderer->Fetch_Material(m_state.surface), std::move(vertices), glm::dvec3{0.0});
			shapes.emplace_back(std::move(shape));
		}
	}
	// the corners are lined the way the edges of a road are, so the kerbs, the shoulders, the sidewalks and the banks of the roads carry on around the junction
	{
		auto const order{m_state.arm_order()};
		// triangles are gathered for each material, in the order the materials come up
		std::vector<std::pair<std::string, std::vector<world_vertex>>> lined;
		auto const batch = [&lined](std::string const &Material) -> std::vector<world_vertex> & {
			for (auto &entry : lined)
			{
				if (entry.first == Material)
				{
					return entry.second;
				}
			}
			lined.emplace_back(Material, std::vector<world_vertex>{});
			return lined.back().second;
		};
		for (std::size_t idx = 0; idx < corners.size() && idx < order.size(); ++idx)
		{
			auto const &corner{corners[idx]};
			if (corner.size() < 2)
			{
				continue;
			}
			// the way out of the surface at each point of the corner. at its ends it's the way across the roads there,
			// so what lines the corner meets what the roads have along their edges
			std::vector<glm::dvec3> outwards(corner.size());
			outwards.front() = flat(left_of(m_state.arms[order[idx]].direction));
			outwards.back() = -flat(left_of(m_state.arms[order[(idx + 1) % order.size()]].direction));
			for (std::size_t point = 1; point + 1 < corner.size(); ++point)
			{
				// going around the junction the surface is on the left, and the way out of it on the right
				glm::dvec2 const along{corner[point + 1].x - corner[point - 1].x, corner[point + 1].z - corner[point - 1].z};
				outwards[point] = (glm::length(along) > 1e-9 ? -flat(left_of(glm::normalize(along))) : outwards[point - 1]);
			}
			double total{0.0};
			for (std::size_t point = 0; point + 1 < corner.size(); ++point)
			{
				total += glm::distance(corner[point], corner[point + 1]);
			}
			// the bank of the corner is the one set for the road the corner starts at
			for (auto const &lining : edge_linings(m_state, m_state.arms[order[idx]].bank))
			{
				auto &vertices{batch(lining.material)};
				auto const &profile{lining.profile};
				double station{0.0};
				for (std::size_t point = 0; point + 1 < corner.size(); ++point)
				{
					auto const length{glm::distance(corner[point], corner[point + 1])};
					auto const tangent{corner[point + 1] - corner[point]};
					auto const texturestart{static_cast<float>(station / m_state.texturelength)};
					auto const textureend{static_cast<float>((station + length) / m_state.texturelength)};
					auto const fractionstart{total > 0.0 ? station / total : 0.0};
					auto const fractionend{total > 0.0 ? (station + length) / total : 0.0};
					for (std::size_t band = 0; band + 1 < profile.size(); ++band)
					{
						auto const &inner{profile[band]};
						auto const &outer{profile[band + 1]};
						auto const leftstart{corner[point] + outwards[point] * (inner.offset + inner.grow * fractionstart) + up * (inner.height + inner.sink * fractionstart)};
						auto const rightstart{corner[point] + outwards[point] * (outer.offset + outer.grow * fractionstart) + up * (outer.height + outer.sink * fractionstart)};
						auto const leftend{corner[point + 1] + outwards[point + 1] * (inner.offset + inner.grow * fractionend) + up * (inner.height + inner.sink * fractionend)};
						auto const rightend{corner[point + 1] + outwards[point + 1] * (outer.offset + outer.grow * fractionend) + up * (outer.height + outer.sink * fractionend)};
						auto facing{glm::cross(tangent, leftstart - rightstart)};
						glm::vec3 const normal{glm::length2(facing) < 1e-12 ? up : glm::normalize(facing)};
						vertices.push_back({leftstart, normal, {inner.texture, texturestart}});
						vertices.push_back({rightstart, normal, {outer.texture, texturestart}});
						vertices.push_back({leftend, normal, {inner.texture, textureend}});
						vertices.push_back({rightstart, normal, {outer.texture, texturestart}});
						vertices.push_back({rightend, normal, {outer.texture, textureend}});
						vertices.push_back({leftend, normal, {inner.texture, textureend}});
					}
					station += length;
				}
			}
		}
		for (auto &entry : lined)
		{
			if (entry.second.empty())
			{
				continue;
			}
			scene::shape_node shape;
			shape.make_terrain(GfxRenderer->Fetch_Material(entry.first), std::move(entry.second), glm::dvec3{0.0});
			shapes.emplace_back(std::move(shape));
		}
	}
	if (m_state.markings != road_node::marking_colour::none)
	{
		// edge lines carried around the corners
		std::vector<world_vertex> vertices;
		glm::dvec3 const lift{0.0, line_lift, 0.0};
		glm::vec3 const upwards{0.f, 1.f, 0.f};
		auto const &arms{m_state.arms};
		for (std::size_t arm = 0; arm < arms.size(); ++arm)
		{
			if (false == arms[arm].stopline || arms[arm].incoming < 1)
			{
				continue;
			}
			// a stop line: across the lanes leading into the junction, right where the road ends
			auto const across{flat(left_of(arms[arm].direction))};
			auto const inwards{-flat(arms[arm].direction)};
			auto const halfwidth{0.5 * m_state.arm_width(arm)};
			auto const from{arms[arm].position + across * (halfwidth - static_cast<double>(arms[arm].incoming) * arms[arm].width + 0.5 * line_width) + lift};
			auto const to{arms[arm].position + across * (halfwidth - edge_inset - line_width) + lift};
			auto const leftstart{from + inwards * (stopline_inset + stopline_width)};
			auto const rightstart{from + inwards * stopline_inset};
			auto const leftend{to + inwards * (stopline_inset + stopline_width)};
			auto const rightend{to + inwards * stopline_inset};
			vertices.push_back({leftstart, upwards, {0.f, 0.f}});
			vertices.push_back({rightstart, upwards, {1.f, 0.f}});
			vertices.push_back({leftend, upwards, {0.f, 1.f}});
			vertices.push_back({rightstart, upwards, {1.f, 0.f}});
			vertices.push_back({rightend, upwards, {1.f, 1.f}});
			vertices.push_back({leftend, upwards, {0.f, 1.f}});
		}
		for (std::size_t arm = 0; arm < arms.size(); ++arm)
		{
			if (arms[arm].crosswalk <= 0.f)
			{
				continue;
			}
			// a pedestrian crossing: stripes laid the way the road goes, side by side across it, past the place for a stop line
			auto const across{flat(left_of(arms[arm].direction))};
			auto const inwards{-flat(arms[arm].direction)};
			auto const reach{0.5 * m_state.arm_width(arm) - edge_inset};
			auto const stripes{std::max(1, static_cast<int>(std::floor((2.0 * reach + stopline_width) / (2.0 * stopline_width))))};
			auto const first{-0.5 * (stripes * 2 - 1) * stopline_width};
			for (int stripe = 0; stripe < stripes; ++stripe)
			{
				auto const offset{first + stripe * 2.0 * stopline_width};
				auto const from{arms[arm].position + across * offset + lift};
				auto const to{arms[arm].position + across * (offset + stopline_width) + lift};
				auto const leftstart{from + inwards * (crosswalk_inset + arms[arm].crosswalk)};
				auto const rightstart{from + inwards * crosswalk_inset};
				auto const leftend{to + inwards * (crosswalk_inset + arms[arm].crosswalk)};
				auto const rightend{to + inwards * crosswalk_inset};
				vertices.push_back({leftstart, upwards, {0.f, 0.f}});
				vertices.push_back({rightstart, upwards, {1.f, 0.f}});
				vertices.push_back({leftend, upwards, {0.f, 1.f}});
				vertices.push_back({rightstart, upwards, {1.f, 0.f}});
				vertices.push_back({rightend, upwards, {1.f, 1.f}});
				vertices.push_back({leftend, upwards, {0.f, 1.f}});
			}
		}
		if (arms.size() == 2 && arms[0].incoming > 0 && arms[0].outgoing > 0 && arms[1].incoming > 0 && arms[1].outgoing > 0)
		{
			// a junction of two roads is where a road changes its lanes. the double line keeping the directions apart is led through it
			auto const divide = [&](std::size_t const Arm) { return arms[Arm].position + flat(left_of(arms[Arm].direction)) * (0.5 * m_state.arm_width(Arm) - static_cast<double>(arms[Arm].incoming) * arms[Arm].width); };
			auto const p0{divide(0)};
			auto const p3{divide(1)};
			auto const reach{0.39 * glm::distance(p0, p3)};
			auto const p1{p0 - flat(arms[0].direction) * reach};
			auto const p2{p3 - flat(arms[1].direction) * reach};
			auto const pair{0.5 * (line_width + line_spacing)};
			int const steps{12};
			glm::dvec3 previous{p0};
			glm::dvec3 previousleft{flat(left_of(-arms[0].direction))};
			for (int step = 1; step <= steps; ++step)
			{
				auto const t{static_cast<double>(step) / steps};
				auto const u{1.0 - t};
				auto const current{u * u * u * p0 + 3.0 * u * u * t * p1 + 3.0 * u * t * t * p2 + t * t * t * p3};
				auto const direction{3.0 * u * u * (p1 - p0) + 6.0 * u * t * (p2 - p1) + 3.0 * t * t * (p3 - p2)};
				glm::dvec2 const heading{direction.x, direction.z};
				auto const left{glm::length(heading) > 1e-9 ? flat(left_of(glm::normalize(heading))) : previousleft};
				for (auto const side : {-1.0, 1.0})
				{
					auto const leftstart{previous + previousleft * (side * pair + 0.5 * line_width) + lift};
					auto const rightstart{previous + previousleft * (side * pair - 0.5 * line_width) + lift};
					auto const leftend{current + left * (side * pair + 0.5 * line_width) + lift};
					auto const rightend{current + left * (side * pair - 0.5 * line_width) + lift};
					vertices.push_back({leftstart, upwards, {0.f, 0.f}});
					vertices.push_back({rightstart, upwards, {1.f, 0.f}});
					vertices.push_back({leftend, upwards, {0.f, 1.f}});
					vertices.push_back({rightstart, upwards, {1.f, 0.f}});
					vertices.push_back({rightend, upwards, {1.f, 1.f}});
					vertices.push_back({leftend, upwards, {0.f, 1.f}});
				}
				previous = current;
				previousleft = left;
			}
		}
		for (auto const &corner : corners)
		{
			for (std::size_t idx = 0; idx + 1 < corner.size(); ++idx)
			{
				// the line keeps its distance from the edge, on the side of the centre
				auto const inwards = [&](glm::dvec3 const &Point) {
					auto direction{centre - Point};
					direction.y = 0.0;
					return glm::length2(direction) > 1e-12 ? glm::normalize(direction) : glm::dvec3{0.0};
				};
				auto const outer0{corner[idx] + inwards(corner[idx]) * edge_inset + lift};
				auto const inner0{corner[idx] + inwards(corner[idx]) * (edge_inset + line_width) + lift};
				auto const outer1{corner[idx + 1] + inwards(corner[idx + 1]) * edge_inset + lift};
				auto const inner1{corner[idx + 1] + inwards(corner[idx + 1]) * (edge_inset + line_width) + lift};
				// the corners are listed going around the junction the way which makes these face up
				vertices.push_back({inner0, upwards, {0.f, 0.f}});
				vertices.push_back({outer0, upwards, {1.f, 0.f}});
				vertices.push_back({outer1, upwards, {1.f, 1.f}});
				vertices.push_back({inner0, upwards, {0.f, 0.f}});
				vertices.push_back({outer1, upwards, {1.f, 1.f}});
				vertices.push_back({inner1, upwards, {0.f, 1.f}});
			}
		}
		if (false == vertices.empty())
		{
			lighting_data paint;
			paint.diffuse = (m_state.markings == road_node::marking_colour::white ? glm::vec4{0.92f, 0.92f, 0.92f, 1.f} : glm::vec4{0.95f, 0.5f, 0.08f, 1.f});
			paint.ambient = paint.diffuse;
			scene::shape_node shape;
			shape.make_terrain(GfxRenderer->Fetch_Material("colored"), std::move(vertices), glm::dvec3{0.0});
			shape.lighting(paint);
			shapes.emplace_back(std::move(shape));
		}
	}
	return shapes;
}

void junction_node::show()
{
	if (m_merged || m_shapes.shown())
	{
		return;
	}
	m_shapes.show(create_shapes(), location());
}

void junction_node::hide()
{
	m_shapes.hide();
}

// creates a path through the junction from provided definition and registers it with the simulation
TTrack *junction_node::create_track(std::string const &Definition, std::size_t const Index)
{
	cParser parser(Definition, cParser::buffer_TEXT);
	scene::node_data nodedata;
	nodedata.range_max = -1.0;
	nodedata.name = (m_name.empty() ? std::string{} : m_name + ":way" + std::to_string(Index + 1));
	nodedata.type = "track";
	auto *track{new TTrack(nodedata)};
	track->Load(&parser, glm::dvec3{0.0});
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

void junction_node::serialize_(std::ostream &Output) const
{
	// TODO: implement
}

void junction_node::deserialize_(std::istream &Input)
{
	// TODO: implement
}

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
	       << (m_state.markings == road_node::marking_colour::white ? "white" : m_state.markings == road_node::marking_colour::orange ? "orange" : "none") << ' ';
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
	for (std::size_t arm = 0; arm < m_state.arms.size(); ++arm)
	{
		if (m_state.arms[arm].stopline)
		{
			Output << "stopline " << arm + 1 << ' ';
		}
		if (m_state.arms[arm].median > 0.f)
		{
			Output << "armmedian " << arm + 1 << ' ' << m_state.arms[arm].median << ' ';
		}
		if (m_state.arms[arm].crosswalk > 0.f)
		{
			Output << "crosswalk " << arm + 1 << ' ' << m_state.arms[arm].crosswalk << ' ';
		}
		auto const &bank{m_state.arms[arm].bank};
		if (bank.set)
		{
			Output << "cornerbank " << arm + 1 << ' ' << bank.width[0] << ' ' << bank.drop[0] << ' ' << bank.width[1] << ' ' << bank.drop[1] << ' ';
		}
		auto const priority{m_state.arms[arm].priority};
		if (priority != right_of_way::none)
		{
			Output << "priority " << arm + 1 << ' ' << (priority == right_of_way::priority ? "main" : priority == right_of_way::yield ? "yield" : "stop") << ' ';
		}
		for (std::size_t lane = 0; lane < m_state.arms[arm].turns.size(); ++lane)
		{
			auto const turns{m_state.arms[arm].turns[lane]};
			if (turns != 0)
			{
				Output << "turns " << arm + 1 << ' ' << lane + 1 << ' ';
				Output << ((turns & turn_left) != 0 ? "l" : "") << ((turns & turn_straight) != 0 ? "s" : "") << ((turns & turn_right) != 0 ? "r" : "") << ' ';
			}
		}
	}
	if (m_state.bankmaterial != "none")
	{
		Output << "bankmaterial " << m_state.bankmaterial << ' ';
	}
	if (m_state.arms.size() == 2 && (m_state.arms[0].median > 0.f || m_state.arms[1].median > 0.f))
	{
		Output << "median " << (m_state.median == road_node::median_type::gap ? "gap" : m_state.median == road_node::median_type::island ? "island" : "painted") << ' ';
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
TTrack *road_node::create_track(std::string const &Name, std::string const &Definition)
{
	cParser parser(Definition, cParser::buffer_TEXT);
	scene::node_data nodedata;
	nodedata.range_max = -1.0;
	nodedata.name = Name;
	nodedata.type = "track";
	auto *track{new TTrack(nodedata)};
	track->Load(&parser, glm::dvec3{0.0});
	track->m_road = this;
	if (false == simulation::Paths.insert(track))
	{
		// NOTE: the table points the name at the newest path, which is what a road made anew in the editor needs
		if (false == m_editorremoved && false == dirty())
		{
			ErrorLog("Bad scenario: duplicate track name \"" + track->name() + "\" generated for a road");
		}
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
	return static_cast<float>(0.5 * m_state.length() + 0.5 * std::max(m_state.span(0.0), m_state.span(1.0)) + m_state.kerbwidth + std::max(m_state.sides[0].width, m_state.sides[1].width) + reach);
}

// serialize() subclass details, sends content of the subclass to provided stream
void road_node::serialize_(std::ostream &Output) const
{
	// TODO: implement
}

// deserialize() subclass details, restores content of the subclass from provided stream
void road_node::deserialize_(std::istream &Input)
{
	// TODO: implement
}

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
	for (std::size_t lane = 0; lane < road.lanes.size(); ++lane)
	{
		if (road.lanes[lane].width != road.lanewidth)
		{
			Output << "lane " << road.lane_id(lane) << " width " << road.lanes[lane].width << ' ';
		}
		if (road.lanes[lane].velocity != road.velocity)
		{
			Output << "lane " << road.lane_id(lane) << " velocity " << road.lanes[lane].velocity << ' ';
		}
	}
	for (std::size_t boundary = 0; boundary < road.changes.size(); ++boundary)
	{
		if (road.changes[boundary] == road.default_change(boundary))
		{
			continue;
		}
		Output << "change " << road.lane_id(boundary) << ' ' << road.lane_id(boundary + 1) << ' ' << (road.changes[boundary] == change_both ? "both" : road.changes[boundary] == change_toright ? "ab" : road.changes[boundary] == change_toleft ? "ba" : "none") << ' ';
	}
	// appearance
	Output << "surface " << road.surface << ' ' << "texlength " << road.texturelength << ' ';
	Output << road_surface::entry(road.surfacetype);
	char const *sidenames[]{"left", "right"};
	for (int side = 0; side < 2; ++side)
	{
		auto const &data{road.sides[side]};
		if (data.type == side_type::none)
		{
			continue;
		}
		Output << "side " << sidenames[side] << ' ' << (data.type == side_type::shoulder ? "shoulder" : "sidewalk") << ' ' << data.width << ' ' << (data.material.empty() ? "none" : data.material) << ' ';
	}
	Output << "kerb " << road.kerbheight << ' ' << "slope " << road.slope.x << ' ' << road.slope.y << ' ' << "markings " << (road.markings == marking_colour::white ? "white" : road.markings == marking_colour::orange ? "orange" : "none") << ' ';
	// properties passed on to the lanes
	Output << "friction " << road.friction << ' ' << "environment " << road.environment << ' ';
	if (road.weight != 100.f)
	{
		Output << "weight " << road.weight << ' ';
	}
	if (road.median.width[0] > 0.f || road.median.width[1] > 0.f)
	{
		Output << "median " << (road.median.type == median_type::gap ? "gap" : road.median.type == median_type::island ? "island" : "painted") << ' ';
		Output << road.median.width[0] << ' ' << road.median.width[1] << ' ' << road.median.material << ' ';
		if (road.median.round[0] > 0.f || road.median.round[1] > 0.f)
		{
			Output << "medianround " << road.median.round[0] << ' ' << road.median.round[1] << ' ';
		}
	}
	if (road.kerbs[0] || road.kerbs[1])
	{
		Output << "kerbs " << (road.kerbs[0] && road.kerbs[1] ? "both" : road.kerbs[0] ? "left" : "right") << ' ' << road.kerbwidth << ' ' << road.kerbmaterial << ' ';
	}
	for (int side = 0; side < 2; ++side)
	{
		auto const &bank{road.banks[side]};
		if (bank.set)
		{
			Output << "bank " << sidenames[side] << ' ' << bank.width[0] << ' ' << bank.drop[0] << ' ' << bank.width[1] << ' ' << bank.drop[1] << ' ';
		}
	}
	if (road.bankmaterial != "none")
	{
		Output << "bankmaterial " << road.bankmaterial << ' ';
	}
	if (road.roundabout)
	{
		Output << "roundabout ";
	}
	// footer
	Output << "endroad"
	       << "\n";
}

// legacy style initialization, to be performed when the tracks are already joined
void road_table::InitLanes()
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
void road_table::InitRoads()
{
	for (auto *road : m_items)
	{
		if (road != nullptr)
		{
			road->close_ends();
		}
	}
}

// generates geometry of the roads and puts it in the scene
void road_table::create_geometry(scene::scratch_data &Scratchpad)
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
		for (auto &shape : road->create_shapes())
		{
			// it's already where it belongs, so the placement set by the scenery isn't to be applied to it
			simulation::Region->insert(shape, Scratchpad, false);
		}
		road->merged(true);
	}
}

// legacy style initialization, to be performed when the tracks are joined, ahead of the roads
void junction_table::InitJunctions()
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
void junction_table::update(double const Deltatime)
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
void junction_table::create_geometry(scene::scratch_data &Scratchpad)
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
		for (auto &shape : junction->create_shapes())
		{
			simulation::Region->insert(shape, Scratchpad, false);
		}
		junction->merged(true);
	}
}

//---------------------------------------------------------------------------

namespace
{

// the corners of the triangles of a submodel, its siblings and its children, in the world: as the gauge check takes them
template <typename Visitor_> void model_corners(TSubModel *Submodel, glm::dmat4 const &Matrix, Visitor_ const &Visit)
{
	for (auto *submodel = Submodel; submodel != nullptr; submodel = submodel->NextGet())
	{
		if (submodel->iVisible == 0)
			continue;
		auto matrix{Matrix};
		if ((submodel->iFlags & 0xC000) && submodel->GetMatrix() != nullptr)
			matrix *= glm::dmat4(glm::make_mat4(submodel->GetMatrix()->readArray()));
		if (submodel->eType == GL_TRIANGLES && submodel->m_geometry.handle != null_handle)
			for (auto const &vertex : GfxRenderer->Vertices(submodel->m_geometry.handle))
				Visit(glm::dvec3(matrix * glm::dvec4(glm::dvec3(vertex.position), 1.0)));
		model_corners(submodel->ChildGet(), matrix, Visit);
	}
}

// the triangles of a submodel, its siblings and its children, in the world
template <typename Visitor_> void model_triangles(TSubModel *Submodel, glm::dmat4 const &Matrix, Visitor_ const &Visit)
{
	for (auto *submodel = Submodel; submodel != nullptr; submodel = submodel->NextGet())
	{
		if (submodel->iVisible == 0)
			continue;
		auto matrix{Matrix};
		if ((submodel->iFlags & 0xC000) && submodel->GetMatrix() != nullptr)
			matrix *= glm::dmat4(glm::make_mat4(submodel->GetMatrix()->readArray()));
		if (submodel->eType == GL_TRIANGLES && submodel->m_geometry.handle != null_handle)
		{
			auto const &vertices{GfxRenderer->Vertices(submodel->m_geometry.handle)};
			auto const &indices{GfxRenderer->Indices(submodel->m_geometry.handle)};
			auto const at = [&](std::size_t const Index) { return glm::dvec3(matrix * glm::dvec4(glm::dvec3(vertices[Index].position), 1.0)); };
			if (false == indices.empty())
			{
				for (std::size_t i = 0; i + 2 < indices.size(); i += 3)
					Visit(at(indices[i]), at(indices[i + 1]), at(indices[i + 2]));
			}
			else
				for (std::size_t i = 0; i + 2 < vertices.size(); i += 3)
					Visit(at(i), at(i + 1), at(i + 2));
		}
		model_triangles(submodel->ChildGet(), matrix, Visit);
	}
}

// a triangle of a panel lying flat may be a part of its top, whichever way the model winds it
void panel_face(glm::dvec3 const &A, glm::dvec3 const &B, glm::dvec3 const &C, road_crossing::panel &Panel)
{
	auto const normal{glm::cross(B - A, C - A)};
	auto const length{glm::length(normal)};
	if (length < 1e-9 || std::abs(normal.y) < 0.7 * length)
		return;
	Panel.faces.push_back({A, B, C});
}

// of the triangles lying flat the top: the ones with none of the others over them
void keep_top(road_crossing::panel &Panel)
{
	std::vector<std::array<glm::dvec3, 3>> top;
	for (auto const &face : Panel.faces)
	{
		auto const middle{(face[0] + face[1] + face[2]) / 3.0};
		auto const covered{std::any_of(Panel.faces.begin(), Panel.faces.end(), [&](std::array<glm::dvec3, 3> const &Other) {
			auto const &a{Other[0]};
			auto const &b{Other[1]};
			auto const &c{Other[2]};
			auto const d{(b.z - c.z) * (a.x - c.x) + (c.x - b.x) * (a.z - c.z)};
			if (std::abs(d) < 1e-14)
				return false;
			auto const u{((b.z - c.z) * (middle.x - c.x) + (c.x - b.x) * (middle.z - c.z)) / d};
			auto const v{((c.z - a.z) * (middle.x - c.x) + (a.x - c.x) * (middle.z - c.z)) / d};
			if (u < -1e-9 || v < -1e-9 || 1.0 - u - v < -1e-9)
				return false;
			return u * a.y + v * b.y + (1.0 - u - v) * c.y > middle.y + 0.01;
		})};
		if (false == covered)
			top.push_back(face);
	}
	Panel.faces = std::move(top);
}

// a name of a model of the crossings (przejazdy/) or of the slabs (plyty), or of a panel made of its drawings
bool panel_name(std::string Name)
{
	if (crossing_panels::spec spec; crossing_panels::parse(Name, spec))
		return true;
	std::transform(Name.begin(), Name.end(), Name.begin(), [](unsigned char C) { return static_cast<char>(std::tolower(C)); });
	return Name.find("przejazd") != std::string::npos || Name.find("plyt") != std::string::npos;
}

} // namespace

bool crossing_panel(TAnimModel &Model, road_crossing::panel &Panel)
{
	if (Model.Model() == nullptr || Model.Model()->GetSMRoot() == nullptr || false == Model.visible())
		return false;
	if (false == panel_name(Model.Model()->NameGet()))
		return false;
	auto const angles{Model.Angles()};
	auto matrix{glm::translate(glm::dmat4(1.0), Model.location())};
	matrix = glm::rotate(matrix, glm::radians(static_cast<double>(angles.y)), glm::dvec3(0.0, 1.0, 0.0));
	matrix = glm::rotate(matrix, glm::radians(static_cast<double>(angles.x)), glm::dvec3(1.0, 0.0, 0.0));
	matrix = glm::rotate(matrix, glm::radians(static_cast<double>(angles.z)), glm::dvec3(0.0, 0.0, 1.0));
	matrix = glm::scale(matrix, glm::dvec3(Model.Scale()));
	std::vector<glm::dvec2> points;
	double low{std::numeric_limits<double>::max()}, high{-std::numeric_limits<double>::max()};
	model_corners(Model.Model()->GetSMRoot(), matrix, [&](glm::dvec3 const &Corner) {
		points.emplace_back(Corner.x, Corner.z);
		low = std::min(low, Corner.y);
		high = std::max(high, Corner.y);
	});
	// a slab lies flat: a hut by the crossing doesn't
	if (points.size() < 3 || high - low > 0.6)
		return false;
	Panel.outline = road_crossing::hull(std::move(points));
	Panel.top = high;
	Panel.faces.clear();
	model_triangles(Model.Model()->GetSMRoot(), matrix, [&](glm::dvec3 const &A, glm::dvec3 const &B, glm::dvec3 const &C) { panel_face(A, B, C, Panel); });
	keep_top(Panel);
	return Panel.outline.size() >= 3;
}

std::vector<road_crossing::panel> crossing_panels_near(glm::dvec2 const &Low, glm::dvec2 const &High)
{
	std::vector<road_crossing::panel> result;
	auto const outside = [&](glm::dvec3 const &Location, double const Reach) {
		return Reach >= 0.0 && (Location.x + Reach < Low.x || Location.x - Reach > High.x || Location.z + Reach < Low.y || Location.z - Reach > High.y);
	};
	// the panels bent along the tracks: their copies as they're laid
	for (auto *sweep : simulation::Sweeps.sequence())
	{
		if (sweep == nullptr || sweep->m_editorremoved || false == panel_name(sweep->definition().model))
			continue;
		if (outside(sweep->location(), static_cast<double>(sweep->radius()) + 1.0))
			continue;
		std::vector<glm::dvec2> points;
		double low{std::numeric_limits<double>::max()}, high{-std::numeric_limits<double>::max()};
		road_crossing::panel panel;
		for (auto const &shape : sweep->create_shapes())
		{
			auto const &vertices{shape.data().vertices};
			for (auto const &vertex : vertices)
			{
				points.emplace_back(vertex.position.x, vertex.position.z);
				low = std::min(low, vertex.position.y);
				high = std::max(high, vertex.position.y);
			}
			for (std::size_t i = 0; i + 2 < vertices.size(); i += 3)
				panel_face(vertices[i].position, vertices[i + 1].position, vertices[i + 2].position, panel);
		}
		if (points.size() < 3 || high - low > 0.6)
			continue;
		keep_top(panel);
		panel.outline = road_crossing::hull(std::move(points));
		panel.top = high;
		if (panel.outline.size() < 3)
			continue;
		glm::dvec2 a{std::numeric_limits<double>::max()}, b{-std::numeric_limits<double>::max()};
		for (auto const &corner : panel.outline)
		{
			a = glm::min(a, corner);
			b = glm::max(b, corner);
		}
		if (b.x < Low.x || a.x > High.x || b.y < Low.y || a.y > High.y)
			continue;
		result.push_back(std::move(panel));
	}
	// the models of the panels: the ones in the cells of the region around
	if (simulation::Region != nullptr)
	{
		auto const middle{0.5 * (Low + High)};
		auto const radius{static_cast<float>(0.5 * glm::length(High - Low) + 10.0)};
		std::vector<scene::basic_section *> sections;
		simulation::Region->sections(glm::dvec3{middle.x, 0.0, middle.y}, radius, sections);
		std::vector<TAnimModel *> seen;
		for (auto *section : sections)
			for (auto &cell : section->m_cells)
			{
				auto const reach{static_cast<double>(cell.m_area.radius)};
				if (outside(cell.m_area.center, reach))
					continue;
				for (auto const *instances : {&cell.m_instancesopaque, &cell.m_instancetranslucent})
					for (auto *model : *instances)
					{
						if (model == nullptr || outside(model->location(), static_cast<double>(model->radius()) + 1.0) || std::find(seen.begin(), seen.end(), model) != seen.end())
							continue;
						seen.push_back(model);
						road_crossing::panel panel;
						if (crossing_panel(*model, panel))
							result.push_back(std::move(panel));
					}
			}
	}
	return result;
}
