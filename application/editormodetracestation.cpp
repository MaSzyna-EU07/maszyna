/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// Stations and heads of turnouts traced on the aerial photo (quirky-crafting-summit, Etap 5): laying from the photo, a click on a track
// starts the line with a turnout of the catalogue into it, fitted to the points clicked along its diverging track, and a click on a track
// ends it with one; from a click on a track to one on a track alongside, with nothing but the turnouts between, a crossover of the solver
// of the connections. A run of the points keeping one spacing from a track beside it is laid exactly alongside it. The turnouts go in by
// the code of the switch tool, the line between them as the lay tool lays one from a free end, all of it one step of the history

#include "stdafx.h"
#include "application/editormode.h"
#include "application/editoruilayer.h"
#include "application/editormodeshared.h"
#include "application/editorflow.h"
#include "editor/editorFormat.hpp"
#include "editor/editorGeometry.hpp"
#include "editor/norms/norms.hpp"
#include "editor/editorSwitchCurve.hpp"

#include "world/Track.h"
#include "scene/scene.h"
#include "simulation/simulation.h"
#include "utilities/Logs.h"
#include "utilities/translation.h"

#include "imgui/imgui.h"
#include <algorithm>
#include <cmath>
#include <functional>
#include <iterator>
#include <limits>
#include <string_view>
#include "application/editormodetrackshared.h"

using namespace track_mode;

namespace
{

double constexpr kStationReach{1.5}; // m from the axis of a track a click starts or ends a line with a turnout into it
double constexpr kStationEndAway{1.0}; // m from a free end: a click there goes on from the end (as kTraceSnap), no turnout
double constexpr kStationApart{80.0}; // m from the first click on the same straight a click is along the turnout, it ends nothing
double constexpr kNeighbourReach{12.0}; // m, a track a run of the points may keep alongside
double constexpr kAlongsideLeast{40.0}; // m, the shortest run alongside a track
double constexpr kCrossoverOff{0.3}; // m, a click between the two of a crossover is on it within this, or 3 sigmas
double constexpr kCrossoverReach{25.0}; // m from the start of the switch on the other track the click on it is

std::vector<glm::dvec2> sampled(segment_data const &Path, double const Step)
{
	std::vector<glm::dvec2> result;
	std::vector<segment_data> pieces{Path.pieces};
	if (pieces.empty())
		pieces.push_back(Path);
	for (auto const &piece : pieces)
	{
		bezier const curve{piece};
		auto const steps{std::clamp(static_cast<int>(std::ceil(curve.plan_length() / Step)), 1, 2000)};
		for (int i = result.empty() ? 0 : 1; i <= steps; ++i)
			result.push_back(plan_of(curve.point(static_cast<double>(i) / steps)));
	}
	return result;
}

// the axis of the run of plain tracks the track is in, up to the switches, in the plan
std::vector<glm::dvec2> run_axis(TTrack &Track)
{
	editor_track::chain run;
	std::string error;
	std::vector<glm::dvec2> result;
	if (false == editor_track::find_run(Track, 5000.0, run, error) || run.tracks.empty())
		return sampled(Track.m_paths.front(), 2.0);
	for (std::size_t i = 0; i < run.tracks.size(); ++i)
	{
		auto points{sampled(run.tracks[i]->m_paths.front(), 2.0)};
		if (false == run.forward[i])
			std::ranges::reverse(points);
		result.insert(result.end(), points.begin() + (result.empty() ? 0 : 1), points.end());
	}
	return result;
}

// a plain track of a railway, there and not taken away
bool plain_rails(TTrack const &Track)
{
	return Track.eType == tt_Normal && false == Track.m_editorremoved && false == Track.m_paths.empty() && (Track.iCategoryFlag & 15) == kRailCategory;
}

// those of the sections by the point
std::vector<TTrack *> plain_rails_by(glm::dvec3 const &Point)
{
	std::vector<TTrack *> result;
	for (auto const *section : simulation::Region->sections(Point, 40.f))
		for (auto const &cell : section->m_cells)
			std::ranges::copy_if(cell.m_paths, std::back_inserter(result), [](TTrack const *Track) { return plain_rails(*Track); });
	return result;
}

// the stretch of plain track a turnout has on the straight it goes into: from the switch before its middle to the one after it, or to
// the ends of the straight
struct free_stretch
{
	double middle{0.0};
	double low{0.0};
	double high{0.0};
	bool before{false}; // a switch at the lower end
	bool after{false};

	// a switch from A to B on the straight
	void taken(double const A, double const B)
	{
		if (B <= middle)
		{
			if (B >= low)
			{
				low = B;
				before = true;
			}
			return;
		}
		if (A >= middle)
		{
			if (A <= high)
			{
				high = A;
				after = true;
			}
			return;
		}
		low = middle;
		high = middle;
		before = true;
		after = true;
	}
	void taken(editor_track::straight const &Line, segment_data const &Path)
	{
		auto const a{Line.along(Path.points[segment_data::point::start])};
		auto const b{Line.along(Path.points[segment_data::point::end])};
		taken(std::min(a, b), std::max(a, b));
	}
	// the switches on the straight, and those next to its ends
	void taken_by_switches(editor_track::straight const &Line)
	{
		for (std::size_t i = 0; i < Line.tracks.size(); ++i)
			if (Line.tracks[i]->eType == tt_Switch)
				taken(Line, Line.tracks[i]->m_paths[Line.paths[i]]);
		for (auto const atend : {false, true})
			if (auto const *outside{editor_track::outside_neighbour(Line, atend)}; outside != nullptr && outside->eType == tt_Switch)
				(atend ? after : before) = true;
	}
};

// where the switch template is among those of the catalogue, -1 where it isn't
int place_of(int const Template, std::vector<int> const &Index)
{
	auto const found{std::ranges::find(Index, Template)};
	return found != Index.end() ? static_cast<int>(found - Index.begin()) : -1;
}

// m of straight the norms ask between turnouts (ST-T1-A6 11.3 pkt 7), Speed: km/h on the diverging track
double straight_between(project_setup::setup const &Setup, double const Speed)
{
	norms::query where;
	where.speed = Speed;
	where.kind = Setup.traffic;
	where.track = Setup.track;
	where.features = Setup.speed >= 160.0 ? norms::feature::fast_line : 0u;
	auto least{0.0};
	for (auto const &limits : {norms::limits(Setup.profile, norms::parameter::switch_straight, where), norms::hard_limits(norms::parameter::switch_straight, where)})
	{
		if (limits.warn.has_value())
			least = std::max(least, limits.warn->value);
		else if (limits.prefer.has_value())
			least = std::max(least, limits.prefer->value);
		if (limits.block.has_value())
			least = std::max(least, limits.block->value);
	}
	return least;
}

} // namespace

void editor_mode::station_templates()
{
	auto &tool{m_switch};
	if (tool.collected)
		return;
	tool.templates = editor_track::standard_switch_templates();
	tool.collected = true;
}

editor_mode::station_catalogue const &editor_mode::station_shapes(std::string const &Rail) const
{
	auto &catalogue{m_station_catalogue};
	auto const &templates{m_switch.templates};
	if (catalogue.rail == Rail && catalogue.templates == templates.size() && false == catalogue.index.empty())
		return catalogue;
	catalogue = {};
	catalogue.rail = Rail;
	catalogue.templates = templates.size();
	for (int i = 0; i < static_cast<int>(templates.size()); ++i)
	{
		auto const &entry{templates[i]};
		// the plain turnouts of the catalogue; one of a shape, the movable nose of a frog not seen on the photo
		if (entry.source != nullptr || entry.own || entry.double_slip || entry.twofold() || entry.type != "Rz" || entry.rail != Rail || entry.movable || entry.radius <= 0.0 || entry.length <= 0.0)
			continue;
		if (std::ranges::any_of(catalogue.index, [&templates, &entry](int const Other) {
			    auto const &other{templates[Other]};
			    return std::abs(other.radius - entry.radius) < 0.5 && std::abs(other.ratio - entry.ratio) < 0.01 && std::abs(other.length - entry.length) < 0.01;
		    }))
			continue;
		catalogue.index.push_back(i);
		catalogue.shapes.push_back(trace_station::shape_of(entry.local[1], entry.length, entry.frog_straight > 0.0 ? 0.0 : 1.0 / entry.radius));
	}
	return catalogue;
}

editor_mode::track_under editor_mode::station_track_at(glm::dvec3 const &Point) const
{
	track_under result;
	TTrack *found{nullptr};
	// a track at the height clicked wins over one above or below it (a bridge, a flyover): the tracks in reach in plan are compared
	// in bands of 3 m of height, and by the distance in plan within one. The height clicked is a guess where the terrain isn't there
	// yet, and the ground plus the bed is off on an embankment, so a track in reach only far above or below it is still taken
	double constexpr kHeightBand{3.0};
	std::pair best{std::numeric_limits<int>::max(), kStationReach}; // the band and the distance
	for (auto *track : plain_rails_by(Point))
	{
		auto const nearest{editor_track::point_at(*track, editor_track::nearest_parameter(*track, Point))};
		auto const distance{plan_distance(nearest, Point)};
		if (false == (distance < kStationReach))
			continue;
		if (std::pair const rank{static_cast<int>(std::min(std::abs(nearest.y - Point.y) / kHeightBand, 1000.0)), distance}; rank < best)
		{
			best = rank;
			found = track;
		}
	}
	if (found == nullptr)
		return result;
	// by a free end the line goes on from the end, or ends at it
	if (editor_track::find_free_end(nullptr, kRailCategory, Point, kStationEndAway, {}).track != nullptr)
		return result;
	result.track = found;
	result.straight = editor_track::is_straight(*found, m_straights.tolerance);
	if (result.straight)
		result.line = editor_track::find_straight(*found, m_straights.tolerance);
	return result;
}

bool editor_mode::station_end_at(glm::dvec3 const &Point) const
{
	auto const &tool{m_lay};
	if (false == lay_traced() || tool.points.empty())
		return false;
	auto const under{station_track_at(Point)};
	if (under.track == nullptr)
		return false;
	// a click along the turnout the line starts with: on the straight it starts off, near the first click
	if (tool.start.track == nullptr && plan_distance(Point, tool.points.front()) < kStationApart)
	{
		auto const first{station_track_at(tool.points.front())};
		if (first.track == under.track || std::ranges::find(first.line.tracks, under.track) != first.line.tracks.end())
			return false;
	}
	return true;
}

std::optional<editor_mode::traced_turnout> editor_mode::station_turnout(track_under const &Under, std::vector<glm::dvec3> const &Points, std::vector<double> const &Sigmas, bool const AtEnd, std::string &Refusal,
                                                                         traced_turnout const *Other) const
{
	if (false == Under.straight || Under.line.tracks.empty())
	{
		Refusal = STR("A turnout traced on the photo goes into a straight track. Into a curve, lay it with the turnout tool, then trace on from the end of its diverging track");
		return std::nullopt;
	}
	if (model_on() && model_track(Under.track) != nullptr)
	{
		Refusal = STR("On a line of the model the turnout is laid with the turnout tool: lay it there, then trace on from the end of its diverging track");
		return std::nullopt;
	}
	auto const setup{setup_now()};
	auto const told{editor_track::rail_of(Under.track)};
	auto const rail{told.empty() ? setup.rail : told};
	auto const &catalogue{station_shapes(rail)};
	if (catalogue.shapes.empty())
	{
		Refusal = format(STR_C("The catalogue has no turnouts of the rail %s to fit"), rail.c_str());
		return std::nullopt;
	}
	auto const &line{Under.line};
	trace_station::straight const main{plan_of(line.start), line.direction};
	std::vector<glm::dvec2> points;
	std::vector<double> sigmas;
	for (std::size_t k = 0; k < Points.size(); ++k)
	{
		auto const i{AtEnd ? Points.size() - 1 - k : k};
		points.push_back(plan_of(Points[i]));
		sigmas.push_back(i < Sigmas.size() ? Sigmas[i] : 0.1);
	}
	// where the points don't tell: the one the line starts with (the heads of a station alike), else the one chosen in the switch tool where
	// it's of these, else the usual one of a station
	int preferred{-1};
	if (Other != nullptr)
		preferred = place_of(Other->shape, catalogue.index);
	if (preferred < 0 && m_switch.armed >= 0)
		preferred = place_of(m_switch.armed, catalogue.index);
	if (preferred < 0)
		preferred = place_of(usual_switch(rail, 40.0), catalogue.index);
	auto fit{trace_station::fit_turnout(main, catalogue.shapes, points, sigmas, preferred)};
	if (false == fit.valid)
		return std::nullopt;
	traced_turnout result;
	result.track = Under.track;
	result.line = line;
	result.shape = catalogue.index[fit.shape];
	result.at_end = AtEnd;
	auto const &shape{m_switch.templates[result.shape]};
	// as the switch tool writes it on a switch laid on a straight
	result.speed = switch_curve::branch_speed(shape.radius, shape.ratio, 0.0, 0.0, shape.movable).speed;
	result.label = format("%s · %.0f km/h", switch_name_translated(shape.title()).c_str(), result.speed);
	if (shape.length > line.length - 0.02)
	{
		Refusal = format(STR_C("The straight is %.1f m long, too short for the %.1f m switch"), line.length, shape.length);
		return std::nullopt;
	}
	// the straight of plain track it's on, between the switches on the line (and the other turnout of the line traced), and the straight
	// the norms ask between turnouts (ST-T1-A6 11.3 pkt 7): moved there, if it's nearer
	auto const length{shape.length};
	auto const from{fit.direction > 0 ? fit.start : fit.start - length};
	free_stretch room{from + length * 0.5, 0.0, line.length};
	room.taken_by_switches(line);
	if (Other != nullptr && false == Other->paths.empty() && std::ranges::find(line.tracks, Other->track) != line.tracks.end())
		room.taken(line, Other->paths.front());
	result.least = straight_between(setup, result.speed);
	auto const place{trace_station::place_in_head(from, length, room.low, room.high, room.before, room.after, result.least)};
	if (false == place.fits)
	{
		Refusal = format(STR_C("No room for %s here: %.1f m of plain track between the turnouts, it needs %.1f m and %g m of straight to each of them"), result.label.c_str(), std::max(0.0, room.high - room.low), length,
		                 result.least);
		return std::nullopt;
	}
	if (std::abs(place.moved) > 1e-6)
	{
		fit = trace_station::turnout_at(main, catalogue.shapes, fit, fit.start + place.moved, points);
		result.moved = place.moved;
		result.note = format(STR_C("moved %.1f m (straight between turnouts at least %g m)"), std::abs(place.moved), result.least);
	}
	result.fit = fit;
	auto const direction{line.direction * static_cast<double>(fit.direction)};
	result.start = line.start + glm::dvec3{line.direction.x, line.grade, line.direction.y} * fit.start;
	result.paths = editor_track::place_switch(shape, result.start, direction, fit.side, line.grade * fit.direction);
	if (result.paths.size() < 2)
		return std::nullopt;
	result.end = result.paths[1].points[segment_data::point::end];
	result.hold.position = plan_of(result.end);
	result.hold.heading = fit.heading;
	result.hold.curvature = fit.curvature;
	result.hold.fixed = std::abs(fit.curvature) > 1e-9;
	// the line runs into the turnout it ends with
	if (AtEnd)
	{
		result.hold.heading = -fit.heading;
		result.hold.curvature = -fit.curvature;
	}
	return result;
}

// reads the points clicked as a station, see traced_station_of()
class editor_mode::station_reading
{
  public:
	station_reading(editor_mode const &Mode, std::vector<glm::dvec3> const &Points) : m_mode{Mode}, m_points{Points}, m_fromend{Mode.m_lay.start.track != nullptr}, m_first{m_fromend ? std::size_t{1} : std::size_t{0}}, m_last{Points.size()}
	{
		auto const &given{Mode.m_lay.sigmas};
		for (std::size_t i = 0; i < Points.size(); ++i)
			m_sigmas.push_back(i < given.size() && given[i] > 0.0 ? given[i] : Mode.click_sigma_at(Points[i]));
	}

	traced_station read()
	{
		if (false == read_start())
			return m_result;
		read_end();
		if (read_crossover())
			return m_result;
		if (false == m_refused.empty())
		{
			m_result.refusal = m_refused;
			return m_result;
		}
		for (auto i{m_first}; i < m_last; ++i)
		{
			m_result.points.push_back(m_points[i]);
			m_result.sigmas.push_back(m_sigmas[i]);
			m_result.clicked.push_back(m_points[i]);
			m_result.indices.push_back(i);
		}
		if (m_result.start.has_value() && m_result.end.has_value() && m_result.points.empty())
		{
			m_result.refusal = STR("Click points along the track between the turnouts");
			return m_result;
		}
		read_alongside();
		design_line();
		return m_result;
	}

  private:
	using neighbour = std::pair<std::string, std::vector<glm::dvec2>>; // the name of a track and its axis

	// the arc from a turnout onto the straight alongside
	struct joining
	{
		bool valid{false};
		alignment::vertex vertex;
		double tangent{0.0}; // m from the vertex to the end of the arc
	};

	// the line starting on a track: a turnout into it, once there's a point after the first one; false where it's refused
	bool read_start()
	{
		if (m_fromend)
			return true;
		auto const under{m_mode.station_track_at(m_points.front())};
		if (under.track == nullptr)
			return true;
		m_result.valid = true;
		if (m_points.size() >= 2)
			m_result.start = m_mode.station_turnout(under, m_points, m_sigmas, false, m_result.refusal, nullptr);
		else if (false == under.straight)
			m_mode.station_turnout(under, m_points, m_sigmas, false, m_result.refusal, nullptr);
		if (false == m_result.refusal.empty())
			return false;
		if (m_result.start.has_value())
			m_first = m_result.start->fit.used;
		return true;
	}

	// ending on a track: a turnout into that one; refused only where it's no crossover either
	void read_end()
	{
		if (m_points.size() < 2 || false == m_mode.station_end_at(m_points.back()))
			return;
		auto const under{m_mode.station_track_at(m_points.back())};
		if (under.track == nullptr)
			return;
		m_result.valid = true;
		m_ending = under;
		m_result.end = m_mode.station_turnout(under, m_points, m_sigmas, true, m_refused, m_result.start.has_value() ? &*m_result.start : nullptr);
		if (m_result.end.has_value())
			m_last = m_points.size() - std::min(m_points.size(), m_result.end->fit.used);
	}

	// from a track to one alongside it, nothing but the turnouts between: a crossover, the solver's
	bool read_crossover()
	{
		if (false == m_result.start.has_value() || false == m_ending.has_value() || false == m_ending->straight)
			return false;
		auto const &turnout{*m_result.start};
		auto const &a{turnout.line};
		auto const &b{m_ending->line};
		if (auto const apart{std::abs(cross(a.direction, plan_of(b.start - a.start)))};
		    false == (std::abs(cross(a.direction, b.direction)) <= std::sin(glm::radians(1.0)) && apart >= 2.5 && apart <= 15.0) || std::ranges::find(a.tracks, m_ending->track) != a.tracks.end())
			return false;
		auto &request{m_result.request};
		request.type = connection::kind::crossover;
		request.from = connection::of(a);
		request.to = {connection::of(b)};
		request.along = request.from.along(turnout.start);
		request.forward = glm::dot(a.direction * static_cast<double>(turnout.fit.direction), request.from.direction) >= 0.0 ? 1 : -1;
		request.first = m_mode.m_switch.templates[turnout.shape];
		request.second = request.first;
		request.target = request.to.front().along(m_points.back());
		auto const planned{connection::plan(request)};
		if (false == clicked_along(planned))
			return false;
		m_result.crossover = true;
		m_result.connection = planned;
		m_result.end.reset();
		return true;
	}

	// whether the points clicked are on the tracks of the crossover, and the last one by its other switch
	bool clicked_along(connection::result const &Planned) const
	{
		if (false == Planned.valid || Planned.switches.size() != 2)
			return false;
		std::vector<std::vector<glm::dvec2>> lines;
		for (auto const &placed : Planned.switches)
			for (auto const &path : placed.paths)
				lines.push_back(sampled(path, 1.0));
		for (auto const &insert : Planned.inserts)
			lines.push_back(sampled(insert, 1.0));
		for (std::size_t i = 1; i + 1 < m_points.size(); ++i)
		{
			auto off{std::numeric_limits<double>::max()};
			for (auto const &each : lines)
				off = std::min(off, trace_station::off_line(each, plan_of(m_points[i])));
			if (false == (off <= std::max(kCrossoverOff, 3.0 * m_sigmas[i])))
				return false;
		}
		auto const &other{Planned.switches[1]};
		auto const &to{m_result.request.to.front()};
		return false == other.paths.empty() && std::abs(to.along(m_points.back()) - to.along(other.paths.front().points[segment_data::point::start])) <= kCrossoverReach + m_result.request.second.length;
	}

	// the tracks a run of the points may keep alongside: of the turnouts, or the one beside the middle of the points
	std::vector<neighbour> neighbours() const
	{
		std::vector<neighbour> result;
		for (auto const *turnout : {&m_result.start, &m_result.end})
			if (turnout->has_value())
				result.emplace_back(name_of(*(*turnout)->track), std::vector<glm::dvec2>{plan_of((*turnout)->line.start), plan_of((*turnout)->line.end)});
		if (m_result.points.size() < 3)
			return result;
		auto const &middle{m_result.points[m_result.points.size() / 2]};
		TTrack *beside{nullptr};
		auto best{kNeighbourReach};
		for (auto *track : plain_rails_by(middle))
			if (auto const distance{plan_distance(editor_track::point_at(*track, editor_track::nearest_parameter(*track, middle)), middle)}; distance >= 1.0 && distance < best)
			{
				best = distance;
				beside = track;
			}
		if (beside != nullptr && std::ranges::none_of(result, [name = name_of(*beside)](neighbour const &Each) { return Each.first == name; }))
			result.emplace_back(name_of(*beside), run_axis(*beside));
		return result;
	}

	// a run alongside a track, the points of it moved onto the spacing
	void read_alongside()
	{
		for (auto const &point : m_result.points)
			m_plan.push_back(plan_of(point));
		trace_station::parallel_run best;
		for (auto const &[name, axis] : neighbours())
		{
			if (auto const run{trace_station::find_parallel(m_plan, m_result.sigmas, axis, kAlongsideLeast)}; run.found && (false == best.found || run.last - run.first > best.last - best.first))
			{
				best = run;
				m_result.alongside = traced_alongside{run.first, run.last, run.spacing, run.measured, name, axis, m_result.points[(run.first + run.last) / 2]};
			}
		}
		if (false == m_result.alongside.has_value())
			return;
		m_result.valid = true;
		auto const &alongside{*m_result.alongside};
		for (auto k{alongside.first}; k <= alongside.last; ++k)
		{
			auto const moved{trace_station::alongside(alongside.axis, m_plan[k], alongside.spacing)};
			m_result.points[k].x = moved.x;
			m_result.points[k].z = moved.y;
		}
	}

	// the straight the station track lies on, running the way it's clicked: where the track beside is straight, and the run goes from a
	// turnout or the first point to a turnout or the last one
	std::optional<trace_station::straight> line_alongside() const
	{
		auto const &along{*m_result.alongside};
		auto const &axis{along.axis};
		if (axis.size() < 2 || false == (glm::distance(axis.front(), axis.back()) > 1.0))
			return std::nullopt;
		for (std::size_t i = 1; i + 1 < axis.size(); ++i)
			if (false == (trace_station::off_line({axis.front(), axis.back()}, axis[i]) < 0.02))
				return std::nullopt;
		if (false == m_result.start.has_value() && (along.first != 0 || m_fromend))
			return std::nullopt;
		if (false == m_result.end.has_value() && along.last + 1 != m_result.points.size())
			return std::nullopt;
		auto const direction{glm::normalize(axis.back() - axis.front())};
		trace_station::straight line{axis.front() + glm::dvec2{-direction.y, direction.x} * along.spacing, direction};
		if (glm::dot(m_plan[along.last] - m_plan[along.first], line.direction) < 0.0)
			line.direction = -line.direction;
		return line;
	}

	// Heading: away from the turnout, Line: running away from it, Points: the ones between it and the run alongside, from it on
	joining join(traced_turnout const &Turnout, glm::dvec2 const &Heading, trace_station::straight const &Line, std::vector<glm::dvec2> const &Points, std::vector<double> const &Sigmas) const
	{
		auto const arc{trace_station::join_alongside(Turnout.hold.position, Heading, Line, Points, Sigmas, m_mode.m_switch.templates[Turnout.shape].radius)};
		joining result;
		result.valid = arc.valid;
		result.vertex.position = arc.vertex;
		result.vertex.radius = arc.radius;
		result.vertex.offset = glm::distance(plan_of(Turnout.end), arc.vertex);
		result.tangent = arc.radius * std::tan(0.5 * std::acos(std::clamp(glm::dot(glm::normalize(Heading), Line.direction), -1.0, 1.0)));
		return result;
	}

	// a station track alongside a straight track, from a turnout or into one: designed, not traced. From the end of the turnout it starts
	// with by the arc joining it onto the straight alongside, along it, by the arc into the turnout it ends with; the radii of the arcs
	// fitted to the points along them, as on the photo; with no turnout at an end, from the first point alongside or to the last one
	void design_line()
	{
		auto const &start{m_result.start};
		auto const &end{m_result.end};
		if (false == m_result.alongside.has_value() || (false == start.has_value() && false == end.has_value()))
			return;
		auto const found{line_alongside()};
		if (false == found.has_value())
			return;
		auto const &line{*found};
		auto const &along{*m_result.alongside};
		auto const on_line = [&line](glm::dvec3 const &Point) {
			auto const at{line.point(line.along(plan_of(Point)))};
			return glm::dvec3{at.x, Point.y, at.y};
		};
		alignment::design design;
		design.norms = m_mode.laying_norms();
		design.shape = m_mode.m_route.design.shape;
		design.speed = std::max(1.0, m_mode.design_speed(nullptr, nullptr));
		if (start.has_value() && end.has_value())
			design.speed = std::max(1.0, std::min(design.speed, std::max(start->speed, end->speed)));
		auto valid{true};
		// where the straight begins and ends along the line
		double from;
		double to;
		if (start.has_value())
		{
			auto const count{static_cast<std::ptrdiff_t>(along.first)};
			auto const arc{join(*start, start->hold.heading, line, {m_plan.begin(), m_plan.begin() + count}, {m_result.sigmas.begin(), m_result.sigmas.begin() + count})};
			valid = arc.valid;
			design.start = start->end;
			design.start_direction = start->hold.heading;
			design.vertices.push_back(arc.vertex);
			from = line.along(arc.vertex.position) + arc.tangent;
		}
		else
		{
			design.start = on_line(m_result.points[along.first]);
			design.start_direction = line.direction;
			from = line.along(plan_of(design.start));
		}
		if (end.has_value())
		{
			auto const count{static_cast<std::ptrdiff_t>(m_plan.size() - 1 - along.last)};
			auto const arc{join(*end, -end->hold.heading, {line.origin, -line.direction}, {m_plan.rbegin(), m_plan.rbegin() + count}, {m_result.sigmas.rbegin(), m_result.sigmas.rbegin() + count})};
			valid = valid && arc.valid;
			design.end = end->end;
			design.end_direction = end->hold.heading;
			design.vertices.push_back(arc.vertex);
			to = line.along(arc.vertex.position) - arc.tangent;
		}
		else
		{
			design.end = on_line(m_result.points[along.last]);
			design.end_direction = line.direction;
			to = line.along(plan_of(design.end));
		}
		// the arcs one after the other along the straight alongside
		if (valid && from < to - 1.0 && alignment::compute(design).valid)
			m_result.design = design;
	}

	editor_mode const &m_mode;
	std::vector<glm::dvec3> const &m_points;
	std::vector<double> m_sigmas; // of the points
	std::vector<glm::dvec2> m_plan; // the points of the result as clicked
	bool m_fromend; // the line goes on from a free end
	std::size_t m_first; // of the points past the turnout it starts with
	std::size_t m_last; // past the last one before the turnout it ends with
	std::optional<track_under> m_ending; // the track it ends on
	std::string m_refused; // why there's no turnout into it
	traced_station m_result;
};

editor_mode::traced_station const &editor_mode::traced_station_of(std::vector<glm::dvec3> const &Points) const
{
	auto const &tool{m_lay};
	std::vector<double> key;
	for (auto const &point : Points)
		key.insert(key.end(), {point.x, point.y, point.z});
	auto const setup{setup_now()};
	key.insert(key.end(), {static_cast<double>(m_track_edits), tool.start.track != nullptr ? 1.0 : 0.0, m_station_laying ? 1.0 : 0.0, lay_traced() ? 1.0 : 0.0, static_cast<double>(m_switch.armed),
	                       static_cast<double>(m_switch.templates.size()), setup.speed, static_cast<double>(std::hash<std::string>{}(setup.rail)), tool.sigma_given});
	for (std::size_t i = 0; i < Points.size() && i < tool.sigmas.size(); ++i)
		key.push_back(tool.sigmas[i]);
	if (m_station_memo.has_value() && m_station_memo->first == key)
		return m_station_memo->second;
	traced_station result;
	if (lay_traced() && false == m_station_laying && false == Points.empty() && false == m_switch.templates.empty())
		result = station_reading{*this, Points}.read();
	m_station_memo = std::make_pair(std::move(key), std::move(result));
	return m_station_memo->second;
}

// lays the station traced, see lay_station()
class editor_mode::station_laying
{
  public:
	station_laying(editor_mode &Mode, traced_station const &Station, editor_track::snap_target const &End)
	    : m_mode{Mode}, m_tool{Mode.m_lay}, m_station{Station}, m_end{End}, m_clicked{m_tool.points}, m_modes{m_tool.modes}, m_sigmas{m_tool.sigmas}, m_heights{m_tool.heights}, m_start{m_tool.start}, m_top{Mode.history_top()}
	{
	}

	void lay()
	{
		if (false == m_station.refusal.empty())
			keep(m_station.refusal);
		else if (m_station.crossover)
			lay_crossover();
		else if (auto const why{line_refused()}; why.has_value())
			keep(*why);
		else
			lay_line();
	}

  private:
	// the points the line between the turnouts is laid through
	struct line_points
	{
		std::vector<glm::dvec3> points;
		std::vector<click_heights::source> heights;
		std::vector<double> sigmas;
		void add(glm::dvec3 const &Point, click_heights::source const Height, double const Sigma)
		{
			points.push_back(Point);
			heights.push_back(Height);
			sigmas.push_back(Sigma);
		}
	};

	// not laid: why, the points kept to be put right, the click which ended the line on a track or at a free end taken back
	void keep(std::string_view const Why) const
	{
		m_tool.laid_now = false;
		m_tool.status = Why;
		if ((m_station.end.has_value() || m_end.track != nullptr) && false == m_tool.points.empty())
		{
			m_tool.points.pop_back();
			m_mode.lay_trim();
		}
		WriteLog("Editor: " + m_tool.status, logtype::generic);
	}

	// the turnouts laid back: the tracks as they were, the points clicked kept, nothing of them left for Ctrl+Y to lay without the line
	void back(std::string_view const Why) const
	{
		auto const redo{m_mode.g_redo.size()};
		for (auto was{m_mode.history_top()}; false == m_mode.m_history.empty() && was > m_top; was = m_mode.history_top())
		{
			m_mode.undo_last();
			// nothing taken back: not tried again for ever
			if (m_mode.history_top() == was)
				break;
		}
		while (m_mode.g_redo.size() > redo)
			m_mode.g_redo.pop_back();
		m_mode.straight_refresh();
		m_tool.points = m_clicked;
		m_tool.modes = m_modes;
		m_tool.sigmas = m_sigmas;
		m_tool.heights = m_heights;
		m_tool.start = m_start;
		keep(Why);
	}

	// the switches made by the steps of the history past the one of the serial
	std::vector<TTrack *> switches_since(std::uint64_t const Serial) const
	{
		std::vector<TTrack *> result;
		for (auto const &step : m_mode.m_history)
			if (step.serial > Serial)
				std::ranges::copy_if(step.created, std::back_inserter(result), [](TTrack const *Track) { return Track != nullptr && Track->eType == tt_Switch && false == Track->m_editorremoved; });
		return result;
	}

	void lay_crossover() const
	{
		if (false == m_mode.lay_planned_connection(m_station.request, m_station.connection, m_station.start->track))
		{
			keep(m_mode.m_switch.status);
			return;
		}
		m_tool.status = m_mode.m_switch.status + "\n" + format(STR_C("Crossover of %s, traced on the photo · Ctrl+Z undoes"), m_station.start->label.c_str());
		m_tool.laid_now = true;
		m_tool.laid = {};
		m_tool.laid.station = m_station;
		m_tool.laid.turnouts = switches_since(m_top);
		m_tool.laid.crossover = true;
		m_mode.first_step_done(first_step::trace);
		m_tool.points.clear();
		m_tool.modes.clear();
		m_tool.sigmas.clear();
		m_tool.heights.clear();
		m_tool.start = {};
		m_tool.continuing = false;
		m_tool.laid_step = m_mode.history_top();
		WriteLog("Editor: " + m_tool.status, logtype::generic);
	}

	// why the line between the turnouts, as shown, can't be laid: nothing is laid then
	std::optional<std::string> line_refused() const
	{
		double length;
		std::string error;
		lay_line_plan plan;
		if (auto const pieces{m_mode.lay_pieces(m_tool.points, m_tool.modes, m_end, length, error, &plan)}; false == pieces.empty() && false == (plan.traced.has_value() && plan.traced->refused))
			return std::nullopt;
		return error.empty() ? std::string{STR_C("Click points along the track between the turnouts")} : error;
	}

	// the switch of the turnout laid, none where it couldn't be
	TTrack *lay_turnout(traced_turnout const &Turnout)
	{
		// on the straight as it is now: the turnout laid before may have cut it
		auto const line{m_mode.straight_through(Turnout.start, Turnout.line.direction)};
		if (line.tracks.empty())
		{
			m_mode.m_switch.status = STR("The track the turnout goes into isn't a plain straight there any more");
			return nullptr;
		}
		auto const forward{glm::dot(line.direction, Turnout.line.direction * static_cast<double>(Turnout.fit.direction)) >= 0.0 ? 1 : -1};
		std::vector<std::pair<TTrack *, editor_track::state>> states;
		std::vector<TTrack *> created;
		std::vector<TTrack *> removed;
		auto const at{m_mode.history_top()};
		if (false == m_mode.place_switch_on_straight(line, m_mode.m_switch.templates[Turnout.shape], nullptr, line.along(Turnout.start), forward, Turnout.fit.side, false, states, created, removed, m_mode.switch_name_for_new()))
			return nullptr;
		auto const placed{created};
		m_mode.push_track_snapshot(std::move(states), std::move(created), std::move(removed));
		if (at > m_top && m_mode.history_top() > at)
			m_mode.m_history.back().joined = true;
		m_mode.straight_refresh();
		auto const found{std::ranges::find_if(placed, [](TTrack const *Track) { return Track != nullptr && Track->eType == tt_Switch; })};
		if (found == placed.end())
			return nullptr;
		if (m_mode.place_switch_drive(**found))
			m_mode.join_last_steps();
		m_mode.advance_switch_name();
		m_told.push_back(format(STR_C("Turnout %s: %s"), (*found)->name().c_str(), Turnout.label.c_str()) + (Turnout.note.empty() ? std::string{} : " · " + Turnout.note));
		return *found;
	}

	// the turnout laid, if there's one; At: the end of its diverging track, the line going on from it. False where it couldn't be laid, all
	// of the station taken back then
	bool lay_end(std::optional<traced_turnout> const &Turnout, editor_track::snap_target &At)
	{
		if (false == Turnout.has_value())
			return true;
		auto *laid{lay_turnout(*Turnout)};
		At = {};
		if (laid != nullptr && laid->m_paths.size() >= 2)
			At = editor_track::find_free_end(nullptr, kRailCategory, laid->m_paths[1].points[segment_data::point::end], 0.05, {});
		if (At.track == nullptr)
		{
			back(m_mode.m_switch.status.empty() ? std::string{STR_C("The turnout couldn't be laid")} : m_mode.m_switch.status);
			return false;
		}
		m_switches.push_back(laid);
		return true;
	}

	// from the end of the one to the end of the other, through the points between, as from a free end to a free end
	line_points points_between(editor_track::snap_target const &From, editor_track::snap_target const &Into) const
	{
		using enum click_heights::source;
		line_points result;
		if (From.track != nullptr)
			result.add(From.position, fixed, 0.05);
		else if (m_start.track != nullptr && false == m_clicked.empty())
			result.add(m_clicked.front(), m_heights.empty() ? fixed : m_heights.front(), m_sigmas.empty() ? 0.05 : m_sigmas.front());
		for (std::size_t k = 0; k < m_station.points.size(); ++k)
		{
			auto const index{m_station.indices[k]};
			result.add(m_station.points[k], index < m_heights.size() ? m_heights[index] : ground, m_station.sigmas[k]);
		}
		if (Into.track != nullptr && m_station.end.has_value())
			result.add(Into.position, fixed, 0.05);
		return result;
	}

	void lay_line()
	{
		editor_track::snap_target from;
		editor_track::snap_target into{m_end};
		if (false == lay_end(m_station.start, from) || false == lay_end(m_station.end, into))
			return;
		auto line{points_between(from, into)};
		m_tool.start = from.track != nullptr ? from : m_start;
		m_tool.modes.assign(line.points.size(), lay_mode::traced);
		m_tool.points = std::move(line.points);
		m_tool.sigmas = std::move(line.sigmas);
		m_tool.heights = std::move(line.heights);
		auto const line_top{m_mode.history_top()};
		m_mode.m_station_laying = true;
		m_mode.m_station_design = m_station.design;
		m_mode.lay_finish(into);
		m_mode.m_station_laying = false;
		m_mode.m_station_design.reset();
		if (m_mode.history_top() <= line_top)
		{
			back(m_tool.status.empty() ? std::string{STR_C("The track between the turnouts couldn't be laid")} : m_tool.status);
			return;
		}
		// the first step of the line joined to the turnouts laid before it
		if (auto const first{std::ranges::find_if(m_mode.m_history, [line_top](EditorSnapshot const &Step) { return Step.serial > line_top; })}; line_top > m_top && first != m_mode.m_history.end())
			first->joined = true;
		for (auto const &each : m_told)
			m_tool.status += "\n" + each;
		if (auto const &alongside{m_station.alongside}; alongside.has_value())
			m_tool.status += "\n" + format(STR_C("Alongside %s · %.2f m (measured %.2f m)"), alongside->neighbour.c_str(), std::abs(alongside->spacing), std::abs(alongside->measured));
		m_tool.laid.station = m_station;
		m_tool.laid.turnouts = m_switches;
		m_tool.laid_step = m_mode.history_top();
		if (false == m_switches.empty())
			m_mode.first_step_done(first_step::turnout);
		WriteLog("Editor: " + m_tool.status, logtype::generic);
	}

	editor_mode &m_mode;
	lay_tool &m_tool;
	traced_station const &m_station;
	editor_track::snap_target const &m_end;
	// the points as clicked
	std::vector<glm::dvec3> m_clicked;
	std::vector<lay_mode> m_modes;
	std::vector<double> m_sigmas;
	std::vector<click_heights::source> m_heights;
	editor_track::snap_target m_start;
	// the steps of the station by their serials: the size of the history stops growing at its cap, and a station laid in full looked
	// failed there
	std::uint64_t m_top;
	std::vector<TTrack *> m_switches; // of the turnouts laid
	std::vector<std::string> m_told; // about them
};

void editor_mode::lay_station(traced_station const &Station, editor_track::snap_target const &End)
{
	m_lay.status_time = ImGui::GetTime();
	station_laying{*this, Station, End}.lay();
}
