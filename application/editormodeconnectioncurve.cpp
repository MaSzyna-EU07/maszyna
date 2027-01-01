/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// a crossover between two tracks running side by side along a curve: planned as between straights in the frame of the curve
// (along it, across it) and laid onto the curve, the switches, the insert and the other track on the plane the cant tilts the
// inner track to. The outer track goes up to that plane over the crossover, with ramps on both sides

#include "stdafx.h"
#include "application/editormode.h"
#include "application/editoruilayer.h"
#include "application/editormodeshared.h"
#include "application/editormodetrackshared.h"
#include "editor/editorFormat.hpp"
#include "editor/editorGeometry.hpp"
#include "editor/editorSwitchStore.hpp"
#include "simulation/simulation.h"
#include "utilities/Logs.h"
#include "utilities/translation.h"
#include "world/Track.h"
#include "utilities/functionref.h"

#include <algorithm>

using geometry::bezier;
using geometry::plan_distance;
using geometry::plan_of;

namespace
{

// of the ramps the outer track goes up to the crossover and down from it by, a share of the change of grade which needs a
// vertical curve: the ramps break the grade line without one
double constexpr kRampShare{0.9};
double constexpr kOtherReach{10.0}; // m, from the release to the other track
double constexpr kStraightReach{track_mode::kCrossoverStraights};

// the first curved track the straight leads to past one end of the track, nearer than Nearest, which becomes its distance; none is
// null
TTrack *curve_past(TTrack const &Track, bool const Throughend, editor_track::straight_tolerance const &Tolerance, double &Nearest)
{
	TTrack const *previous{&Track};
	TTrack *current{Throughend ? Track.trNext : Track.trPrev};
	double distance{0.0};
	int count{0};
	while (current != nullptr && count < 1000 && distance < Nearest)
	{
		if (current->eType != tt_Normal || current->m_editorremoved || current->m_paths.empty())
			return nullptr;
		if (false == editor_track::is_straight(*current, Tolerance))
		{
			Nearest = distance;
			return current;
		}
		auto const &path{current->m_paths.front()};
		distance += plan_distance(path.points[segment_data::point::start], path.points[segment_data::point::end]);
		auto *next{current->trPrev == previous ? current->trNext : current->trPrev};
		previous = current;
		current = next;
		++count;
	}
	return nullptr;
}

// the first curved track a straight track leads to along its straight, either way, within the reach
TTrack *curve_ahead(TTrack const &Track, editor_track::straight_tolerance const &Tolerance, double const Reach)
{
	TTrack *found{nullptr};
	auto nearest{Reach};
	for (auto const throughend : {true, false})
		if (auto *curve{curve_past(Track, throughend, Tolerance, nearest)}; curve != nullptr)
			found = curve;
	return found;
}

// the lift of the outer track along its line: from First at the chainage From to Second at To in a straight line, down to none over
// the ramps beyond them
struct outer_lift
{
	double from;
	double to;
	double first;
	double second;
	double ramp;

	double at(double const Chainage) const
	{
		if (Chainage <= from - ramp || Chainage >= to + ramp)
			return 0.0;
		if (Chainage < from)
			return first * (Chainage - (from - ramp)) / ramp;
		if (Chainage > to)
			return second * ((to + ramp) - Chainage) / ramp;
		return to - from > 1e-6 ? first + (second - first) * (Chainage - from) / (to - from) : first;
	}
	double grade(double const Chainage) const
	{
		if (Chainage > from - ramp && Chainage < from)
			return first / ramp;
		if (Chainage > to && Chainage < to + ramp)
			return -second / ramp;
		if (Chainage >= from && Chainage <= to && to - from > 1e-6)
			return (second - first) / (to - from);
		return 0.0;
	}
	std::vector<double> breaks(double const Length) const
	{
		std::vector<double> found;
		for (auto const chainage : {from - ramp, from, to, to + ramp})
			if (chainage > 0.5 && chainage < Length - 0.5)
				found.push_back(chainage);
		return found;
	}
};

void cutAtPoint(glm::dvec3 const &point, std::vector<TTrack *> &Candidates, std::vector<std::pair<TTrack *, editor_track::state>> &States, std::vector<TTrack *> &Created)
{
	for (auto *candidate : std::vector<TTrack *>(Candidates))
	{
		if (candidate->m_editorremoved || candidate->eType != tt_Normal)
			continue;
		auto const t{editor_track::nearest_parameter(*candidate, point)};
		if (plan_distance(editor_track::point_at(*candidate, t), point) > 0.05)
			continue;
		if (t > 0.002 && t < 0.998)
		{
			if (std::ranges::find(Created, candidate) == Created.end() && std::ranges::none_of(States, [&](auto const &Entry) { return Entry.first == candidate; }))
				States.emplace_back(candidate, editor_track::capture(*candidate));
			if (auto *second{editor_track::split_path(*candidate, t)})
			{
				Created.push_back(second);
				Candidates.push_back(second);
			}
		}
		break;
	}
}

void dropStraightCorners(std::vector<profile::pvi> &points)
{
	for (std::size_t k = 1; k + 1 < points.size();)
	{
		auto const in{(points[k].elevation - points[k - 1].elevation) / std::max(1e-6, points[k].chainage - points[k - 1].chainage)};
		auto const out{(points[k + 1].elevation - points[k].elevation) / std::max(1e-6, points[k + 1].chainage - points[k].chainage)};
		if (std::abs(out - in) < 1e-7)
			points.erase(points.begin() + static_cast<std::ptrdiff_t>(k));
		else
			++k;
	}
}

template <typename Samples>
double chainageAlong(Samples const &samples, glm::dvec3 const &Point)
{
	double best{std::numeric_limits<double>::max()};
	double chainage{0.0};
	for (std::size_t i = 0; i + 1 < samples.size(); ++i)
	{
		auto const a{plan_of(samples[i].position)};
		auto const run{plan_of(samples[i + 1].position) - a};
		auto const t{std::clamp(glm::dot(plan_of(Point) - a, run) / std::max(1e-12, glm::dot(run, run)), 0.0, 1.0)};
		if (auto const distance{glm::length(plan_of(Point) - (a + run * t))}; distance < best)
		{
			best = distance;
			chainage = samples[i].chainage + (samples[i + 1].chainage - samples[i].chainage) * t;
		}
	}
	return chainage;
}

// true if both ends of the part are joined to a track other than the part, one that's still there
bool joinedAtBothEnds(TTrack *part)
{
	for (auto const which : {segment_data::point::start, segment_data::point::end})
	{
		auto const joined{editor_track::connected_points(*part, part->m_paths.front().points[which])};
		if (std::ranges::none_of(joined, [&](auto const &Entry) { return Entry.first != part && Entry.first != nullptr && false == Entry.first->m_editorremoved; }))
			return false;
	}
	return true;
}

TTrack *closestPath(glm::dvec3 const &Press, double const Reach)
{
	TTrack *closest{nullptr};
	auto nearest{Reach};
	for (auto *track : simulation::Paths.sequence())
	{
		if (track == nullptr || track->m_editorremoved || track->eType != tt_Normal || track->m_paths.empty())
			continue;
		if (auto const distance{plan_distance(editor_track::point_at(*track, editor_track::nearest_parameter(*track, Press)), Press)}; distance < nearest)
		{
			nearest = distance;
			closest = track;
		}
	}
	return closest;
}

} // namespace

// the plan of a connection between straights laid onto the curve: its x across the curve, minus to the left, its z the station
struct editor_mode::curve_mapping
{
	std::vector<curve_sample> const &frame;

	glm::dvec3 point(glm::dvec3 const &Local) const
	{
		auto const sample{sample_at(frame, Local.z)};
		glm::dvec2 const left{-sample.tangent.y, sample.tangent.x};
		auto const lateral{-Local.x};
		auto const planar{plan_of(sample.position) + left * lateral};
		return {planar.x, sample.position.y + Local.y - lateral * std::tan(glm::radians(static_cast<double>(sample.roll))), planar.y};
	}
	glm::dvec2 tangent(glm::dvec3 const &Local, glm::dvec2 const &Direction) const
	{
		auto const sample{sample_at(frame, Local.z)};
		glm::dvec2 const left{-sample.tangent.y, sample.tangent.x};
		return glm::normalize(sample.tangent * Direction.y - left * Direction.x);
	}
	float roll(glm::dvec3 const &Local) const { return sample_at(frame, Local.z).roll; }
	// the height of the tilted plane at the point of the plan
	double height(glm::dvec2 const &Planar) const
	{
		auto const sample{sample_at(frame, nearest_station(frame, {Planar.x, 0.0, Planar.y}))};
		auto const lateral{glm::dot(Planar - plan_of(sample.position), glm::dvec2{-sample.tangent.y, sample.tangent.x})};
		return sample.position.y - lateral * std::tan(glm::radians(static_cast<double>(sample.roll)));
	}

	segment_data path(segment_data const &Local) const
	{
		auto const &start{Local.points[segment_data::point::start]};
		auto const &end{Local.points[segment_data::point::end]};
		auto const &control1{Local.points[segment_data::point::control1]};
		auto const &control2{Local.points[segment_data::point::control2]};
		glm::dvec2 const chord{end.x - start.x, end.z - start.z};
		auto const localstart{glm::normalize(control1 != glm::dvec3{} ? plan_of(control1) : chord)};
		auto const localend{glm::normalize(control2 != glm::dvec3{} ? -plan_of(control2) : chord)};
		auto const p0{point(start)};
		auto const p3{point(end)};
		auto const t0{tangent(start, localstart)};
		auto const t3{tangent(end, localend)};
		auto const handle{plan_distance(p0, p3) / 3.0};
		segment_data result;
		result.points[segment_data::point::start] = p0;
		result.points[segment_data::point::end] = p3;
		result.points[segment_data::point::control1] = {t0.x * handle, (p3.y - p0.y) / 3.0, t0.y * handle};
		result.points[segment_data::point::control2] = {-t3.x * handle, -(p3.y - p0.y) / 3.0, -t3.y * handle};
		// the heights of the inner points on the tilted plane
		auto const h1{height(plan_of(bezier{result}.point(1.0 / 3.0)))};
		auto const h2{height(plan_of(bezier{result}.point(2.0 / 3.0)))};
		auto const y1{3.0 * h1 - 1.5 * h2 - 5.0 / 6.0 * p0.y + p3.y / 3.0};
		auto const y2{3.0 * h2 - 1.5 * h1 + p0.y / 3.0 - 5.0 / 6.0 * p3.y};
		result.points[segment_data::point::control1].y = y1 - p0.y;
		result.points[segment_data::point::control2].y = y2 - p3.y;
		// the cant of a path is told along it: a path running against the stations of the curve has it the other way round
		result.rolls = {roll(start) * (localstart.y >= 0.0 ? 1.f : -1.f), roll(end) * (localend.y >= 0.0 ? 1.f : -1.f)};
		result.radius = Local.radius;
		bezier const curve{result};
		auto const begin{plan_of(curve.first(0.0))};
		auto const finish{plan_of(curve.first(1.0))};
		if (auto const turn{glm::length(begin) > 1e-9 && glm::length(finish) > 1e-9 ? geometry::signed_angle(begin, finish) : 0.0}; std::abs(turn) > 1e-6)
			result.radius = static_cast<float>(curve.plan_length() / turn);
		else
			result.radius = 0.f;
		for (auto const &piece : Local.pieces)
			result.pieces.push_back(path(piece));
		return result;
	}
};

// the curve the track is a part of, as a frame of samples, and its tracks
bool editor_mode::curve_of(TTrack &Track, editor_track::straight_tolerance const &Tolerance, double const Gauge, std::vector<curve_sample> &Frame, std::vector<TTrack *> &Tracks, double const Beyond)
{
	auto *base{&Track};
	if (Beyond > 0.0 && Track.eType == tt_Normal && editor_track::is_straight(Track, Tolerance))
		base = curve_ahead(Track, Tolerance, Beyond);
	if (base == nullptr)
		return false;
	editor_track::curve curve;
	editor_track::chain chain;
	if (std::string error; false == editor_track::find_curve(*base, Tolerance, Gauge, curve) || false == editor_track::find_chain(curve.from, curve.to, chain, error, true))
		return false;
	for (auto const &part : editor_track::chain_parts(chain))
		if (std::ranges::find(part.tracks, base) != part.tracks.end())
		{
			chain = part;
			break;
		}
	if (Beyond > 0.0)
	{
		// the straights past both ends, as far as the reach, taken along the curve: the one before it from its far end
		auto const taken = [&](editor_track::straight_run const &Run) {
			std::size_t count{0};
			for (double reached{0.0}; count < Run.tracks.size() && reached < Beyond; ++count)
			{
				auto const &path{Run.tracks[count]->m_paths.front()};
				reached += plan_distance(path.points[segment_data::point::start], path.points[segment_data::point::end]);
			}
			return count;
		};
		auto const before{editor_track::straight_beyond(chain, false, Tolerance)};
		auto const after{editor_track::straight_beyond(chain, true, Tolerance)};
		editor_track::chain extended;
		for (auto i{taken(before)}; i-- > 0;)
		{
			extended.tracks.push_back(before.tracks[i]);
			extended.forward.push_back(false == before.outward[i]);
		}
		extended.tracks.insert(extended.tracks.end(), chain.tracks.begin(), chain.tracks.end());
		extended.forward.insert(extended.forward.end(), chain.forward.begin(), chain.forward.end());
		for (std::size_t i = 0, count = taken(after); i < count; ++i)
		{
			extended.tracks.push_back(after.tracks[i]);
			extended.forward.push_back(after.outward[i]);
		}
		chain = std::move(extended);
	}
	if (std::ranges::find(chain.tracks, &Track) == chain.tracks.end())
		return false;
	Frame = sample_chain(chain);
	Tracks = chain.tracks;
	return Frame.size() >= 2;
}

// the paths of the curve between the points cut off at both, right at the points, and taken out, the switch to go in their place
void editor_mode::cut_curve(std::vector<TTrack *> &Candidates, std::vector<curve_sample> const &Frame, glm::dvec3 const &First, glm::dvec3 const &Second, std::vector<std::pair<TTrack *, editor_track::state>> &States, std::vector<TTrack *> &Created, std::vector<TTrack *> &Removed)
{
	auto const one{nearest_station(Frame, First)};
	auto const two{nearest_station(Frame, Second)};
	auto const From{std::min(one, two)};
	auto const To{std::max(one, two)};
	for (auto const &point : {First, Second})
	{
		cutAtPoint(point, Candidates, States, Created);
	}
	for (auto *candidate : Candidates)
	{
		if (candidate->m_editorremoved)
			continue;
		auto const where{nearest_station(Frame, editor_track::point_at(*candidate, 0.5))};
		if (where > From + 0.01 && where < To - 0.01)
		{
			editor_track::retire(*candidate);
			// a piece split off in this step goes as if it had never been made: kept among the ones made and the ones taken out
			// too, an undo would retire it and then bring it back
			if (auto const made{std::ranges::find(Created, candidate)}; made != Created.end())
				Created.erase(made);
			else
				Removed.push_back(candidate);
		}
	}
}

namespace
{

// the grade line gone up with the track: the points of the design with the lift, and the corners of the ramps at the breaks, straight
// between them as the ramps are
std::vector<profile::pvi> raisedPoints(profile::line const &Before, std::vector<double> const &Breaks, outer_lift const &Raise)
{
	std::vector<profile::pvi> points;
	for (auto point : Before.points)
	{
		point.elevation += Raise.at(point.chainage);
		points.push_back(point);
	}
	for (auto const chainage : Breaks)
	{
		profile::pvi corner;
		corner.chainage = chainage;
		corner.elevation = profile::elevation(Before, chainage) + Raise.at(chainage);
		corner.automatic = false;
		points.push_back(corner);
	}
	std::ranges::sort(points, [](auto const &Left, auto const &Right) { return Left.chainage < Right.chainage; });
	std::vector<profile::pvi> line;
	for (auto const &point : points)
	{
		if (false == line.empty() && point.chainage - line.back().chainage < 0.5)
		{
			// the corner of a ramp before a point of the design at the same place
			if (false == point.automatic && point.radius == 0.0)
				line.back() = point;
			continue;
		}
		line.push_back(point);
	}
	return line;
}

// the end of a path nearest to the point, within 0.1 m of it, else the point itself
glm::dvec3 nearestEnd(std::vector<TTrack *> const &Candidates, glm::dvec3 const &Point)
{
	glm::dvec3 found{Point};
	auto nearest{0.1};
	for (auto *candidate : Candidates)
	{
		if (candidate->m_editorremoved || candidate->m_paths.empty())
			continue;
		for (auto const which : {segment_data::point::start, segment_data::point::end})
			if (auto const distance{glm::distance(candidate->m_paths.front().points[which], Point)}; distance < nearest)
			{
				nearest = distance;
				found = candidate->m_paths.front().points[which];
			}
	}
	return found;
}

// the ends of the main track of the switch put onto the points, its diverging track starting with it
void moveEnds(std::vector<segment_data> &Paths, glm::dvec3 const &Start, glm::dvec3 const &End)
{
	auto const begin{Paths.front().points[segment_data::point::start]};
	for (auto &path : Paths)
	{
		if (glm::distance(path.points[segment_data::point::start], begin) < 1e-6)
		{
			path.points[segment_data::point::start] = Start;
			if (false == path.pieces.empty())
				path.pieces.front().points[segment_data::point::start] = Start;
		}
	}
	Paths.front().points[segment_data::point::end] = End;
	if (false == Paths.front().pieces.empty())
		Paths.front().pieces.back().points[segment_data::point::end] = End;
}

} // namespace

// a crossover being laid between two tracks running side by side along a curve, step by step; a step which fails tells why and
// leaves the scenery as it was
class editor_mode::CurvedCrossover
{
  public:
	explicit CurvedCrossover(editor_mode &Editor) : m_editor(Editor), m_tool(Editor.m_switch) {}

	void lay();

  private:
	// shows why the crossover can't be laid; false, for the step to return
	bool fail(std::string const &Reason);
	// takes back what was changed so far
	void undoAll();
	// the curve pressed on with the straights past its ends
	void takePressed();
	// the other track: one beside this curve near the release, running along with it
	bool takeOther();
	// which of the two tracks is the inner one, how far they are apart and by how much the outer one goes up
	bool chooseInner();
	bool planCrossover();
	// how far the switches reach along the curve
	void measureExtent();
	TTrack *outertrack() const { return m_swapped ? m_pressed : m_other; }
	// the line of the plan it is
	int outerline() const { return m_swapped ? 0 : 1; }
	bool raiseOuter();
	void liftOuter(editor_track::route &Route, std::vector<editor_track::route_sample> const &Samples, double const From, double const To);
	void keepRaisedLine(editor_track::route const &Route, profile::line const &Before, std::vector<double> const &Breaks);
	bool followOuter();
	bool laySwitch(connection::placed const &Entry);
	// whether the main track of the switch lies along the frame
	bool liesAlong(segment_data const &Path, std::vector<curve_sample> const &Frame, bool const Onouter) const;
	void layInserts();
	void keepLift() const;
	void finish();

	// a curve with its straights
	struct Line
	{
		std::vector<curve_sample> frame;
		std::vector<TTrack *> tracks;
	};
	// what was done so far, to be taken back or put into the history
	struct Changes
	{
		std::vector<std::pair<TTrack *, editor_track::state>> states;
		std::vector<TTrack *> created;
		std::vector<TTrack *> removed;
		// the kept grade lines before the outer track went up, the design of which goes up with it
		std::optional<std::vector<stored_profile>> library;
	};

	editor_mode &m_editor;
	switch_tool &m_tool;
	Line m_pressedline;
	TTrack *m_pressed{nullptr};
	Line m_otherline;
	TTrack *m_other{nullptr};
	// the inner track is the frame: the plane of its cant carries the crossover, the outer track goes up onto it
	Line m_inner;
	curve_mapping const m_mapping{m_inner.frame};
	Line m_outer; // as it lies after it went up
	bool m_swapped{false}; // the other track is the inner one
	double m_offset{0.0};
	double m_lift{0.0};
	connection::request m_request;
	connection::result m_plan;
	double m_low{std::numeric_limits<double>::max()};
	double m_high{std::numeric_limits<double>::lowest()};
	outer_lift m_raise{0.0, 0.0, 0.0, 0.0, 0.0};
	std::pair<glm::dvec3, glm::dvec3> m_flat{glm::dvec3{0.0}, glm::dvec3{0.0}}; // the ends of the lift before the outer track went up
	std::vector<TTrack *> m_switches;
	Changes m_changes;
};

bool editor_mode::CurvedCrossover::fail(std::string const &Reason)
{
	m_tool.status = Reason;
	m_editor.ui()->set_status(Reason, true);
	m_editor.flash_switch_problem(Reason, {}, {{m_tool.point, ""}});
	return false;
}

void editor_mode::CurvedCrossover::undoAll()
{
	for (auto *track : m_changes.created)
		editor_track::retire(*track);
	for (auto entry{m_changes.states.rbegin()}; entry != m_changes.states.rend(); ++entry)
	{
		editor_track::apply(*entry->first, entry->second);
		editor_track::commit({entry->first});
	}
	for (auto *track : m_changes.removed)
	{
		editor_track::revive(*track);
		editor_track::commit({track});
	}
	if (m_changes.library.has_value())
		m_editor.profiles_restore(std::move(*m_changes.library));
	m_editor.straight_refresh();
}

void editor_mode::CurvedCrossover::lay()
{
	if (m_tool.connection != static_cast<int>(connection::kind::crossover))
	{
		fail(STR("Along a curve only a crossover can be laid"));
		return;
	}
	takePressed();
	if (false == takeOther() || false == chooseInner() || false == planCrossover())
		return;
	measureExtent();
	if (false == raiseOuter() || false == followOuter())
		return;
	// the inner curve again: the outer track may be split where the ramps end
	if (false == m_swapped)
		m_inner.tracks = m_pressedline.tracks;
	for (auto const &entry : m_plan.switches)
		if (false == laySwitch(entry))
			return;
	layInserts();
	if (m_switches.empty())
	{
		undoAll();
		fail(STR("The crossover couldn't be laid"));
		return;
	}
	finish();
}

void editor_mode::CurvedCrossover::takePressed()
{
	// from a transition the crossover goes on onto the straight
	m_pressedline.frame = m_tool.frame;
	m_pressedline.tracks = m_tool.frame_tracks;
	m_pressed = m_tool.frame_tracks.front();
	auto nearest{std::numeric_limits<double>::max()};
	for (auto *track : m_tool.frame_tracks)
		if (false == track->m_editorremoved)
			if (auto const distance{plan_distance(editor_track::point_at(*track, editor_track::nearest_parameter(*track, m_tool.point)), m_tool.point)}; distance < nearest)
			{
				nearest = distance;
				m_pressed = track;
			}
	std::vector<curve_sample> frame;
	std::vector<TTrack *> tracks;
	if (curve_of(*m_pressed, m_editor.m_straights.tolerance, m_editor.m_route.design.norms.gauge, frame, tracks, kStraightReach))
	{
		m_pressedline.frame = std::move(frame);
		m_pressedline.tracks = std::move(tracks);
	}
}

bool editor_mode::CurvedCrossover::takeOther()
{
	auto best{kOtherReach};
	for (auto *track : simulation::Paths.sequence())
	{
		if (track == nullptr || track->m_editorremoved || track->eType != tt_Normal || track->m_paths.empty() || std::ranges::find(m_pressedline.tracks, track) != m_pressedline.tracks.end())
			continue;
		auto const distance{plan_distance(editor_track::point_at(*track, editor_track::nearest_parameter(*track, m_tool.mouse)), m_tool.mouse)};
		if (distance < best)
		{
			best = distance;
			m_other = track;
		}
	}
	if (m_other == nullptr)
		return fail(STR("Drag onto the other track"));
	if (false == curve_of(*m_other, m_editor.m_straights.tolerance, m_editor.m_route.design.norms.gauge, m_otherline.frame, m_otherline.tracks, kStraightReach))
		return fail(STR("The other track isn't a curve running along this one"));
	return true;
}

bool editor_mode::CurvedCrossover::chooseInner()
{
	m_inner.frame = m_pressedline.frame;
	m_inner.tracks = m_pressedline.tracks;
	auto station{nearest_station(m_inner.frame, m_tool.point)};
	auto const at{sample_at(m_inner.frame, station)};
	auto const across{sample_at(m_otherline.frame, nearest_station(m_otherline.frame, at.position))};
	glm::dvec2 const left{-at.tangent.y, at.tangent.x};
	m_offset = glm::dot(plan_of(across.position) - plan_of(at.position), left);
	m_lift = at.position.y - m_offset * std::tan(glm::radians(static_cast<double>(at.roll))) - across.position.y;
	if (m_lift < -0.005)
	{
		// the plane falls towards the other track: that one is the inner one
		std::swap(m_inner.frame, m_otherline.frame);
		std::swap(m_inner.tracks, m_otherline.tracks);
		station = nearest_station(m_inner.frame, at.position);
		auto const inner{sample_at(m_inner.frame, station)};
		glm::dvec2 const innerleft{-inner.tangent.y, inner.tangent.x};
		m_offset = glm::dot(plan_of(at.position) - plan_of(inner.position), innerleft);
		m_lift = inner.position.y - m_offset * std::tan(glm::radians(static_cast<double>(inner.roll))) - at.position.y;
		m_swapped = true;
	}
	WriteLog(format("Editor: curved crossover - at station %.1f, inner roll %.3f deg, other roll %.3f deg, offset %.3f m, lift %.3f m%s", station, at.roll, across.roll, m_offset, m_lift, m_swapped ? ", the other track is the inner one" : ""), logtype::generic);
	if (std::abs(m_offset) < 3.0 || std::abs(m_offset) > 30.0)
		return fail(format(STR_C("The tracks are %.2f m apart, too close or too far for a crossover"), std::abs(m_offset)));
	return true;
}

bool editor_mode::CurvedCrossover::planCrossover()
{
	// planned as between two straights, in the frame of the inner curve
	auto const total{m_inner.frame.back().station};
	m_request.type = connection::kind::crossover;
	m_request.from.start = {0.0, 0.0, 0.0};
	m_request.from.direction = {0.0, 1.0};
	m_request.from.length = total;
	connection::line to;
	to.start = {-m_offset, 0.0, 0.0};
	to.direction = {0.0, 1.0};
	to.length = total;
	m_request.to.push_back(to);
	m_request.first = m_tool.templates[m_tool.armed];
	auto const second{m_tool.connection_second >= 0 && m_tool.connection_second < static_cast<int>(m_tool.templates.size()) ? m_tool.connection_second : m_tool.armed};
	m_request.second = m_tool.templates[second];
	m_request.radius = m_tool.connection_radius;
	auto const release{nearest_station(m_inner.frame, m_tool.mouse)};
	auto const press{nearest_station(m_inner.frame, m_tool.point)};
	m_request.forward = release >= press ? 1 : -1;
	// the plan starts on the track pressed on
	if (m_swapped)
	{
		m_request.from.start = {-m_offset, 0.0, 0.0};
		m_request.to.front().start = {0.0, 0.0, 0.0};
	}
	m_request.along = press;
	m_request.target = release;
	// the side of the travel along the starting track the other one lies on
	auto const across_plan{m_request.to.front().start.x - m_request.from.start.x};
	m_request.side = -m_request.forward * across_plan >= 0.0 ? 1 : -1;
	m_plan = connection::plan(m_request);
	if (false == m_plan.valid)
	{
		// the other side, if the side was taken the wrong way round
		m_request.side = -m_request.side;
		m_plan = connection::plan(m_request);
	}
	if (false == connection::settle(m_request, m_plan, m_tool.connection_shorter()))
		return fail(m_plan.error.empty() ? std::string{STR("The crossover doesn't fit on the curve")} : m_plan.error);
	return true;
}

void editor_mode::CurvedCrossover::measureExtent()
{
	for (auto const &entry : m_plan.switches)
		for (auto const &path : entry.paths)
			for (auto const end : {segment_data::point::start, segment_data::point::end})
			{
				m_low = std::min(m_low, path.points[end].z);
				m_high = std::max(m_high, path.points[end].z);
			}
	for (auto const &entry : m_plan.switches)
		WriteLog(format("Editor: curved crossover - planned switch on %d: %.3f %.3f -> %.3f %.3f; extent %.3f..%.3f", entry.line, entry.paths.front().points[segment_data::point::start].x, entry.paths.front().points[segment_data::point::start].z, entry.paths.front().points[segment_data::point::end].x, entry.paths.front().points[segment_data::point::end].z, m_low, m_high), logtype::generic);
}

// the outer track up onto the plane of the inner one over the crossover, with ramps on both sides
bool editor_mode::CurvedCrossover::raiseOuter()
{
	auto route{editor_track::run_route(*outertrack(), 3000.0)};
	auto const samples{editor_track::sample_route(route, 1.0)};
	if (samples.size() < 2)
		return fail(STR("The outer track can't be followed"));
	// the outer track lies at -offset in the frame of the inner one, whichever of them was pressed on
	auto const outerx{-m_offset};
	auto c1{chainageAlong(samples, m_mapping.point({outerx, 0.0, m_low}))};
	auto c2{chainageAlong(samples, m_mapping.point({outerx, 0.0, m_high}))};
	// the top of the ramps where the switch on the outer track ends: no short paths left between the two
	if (c1 > c2)
		std::swap(c1, c2);
	// the switch on the outer track lies on the plane of the inner one at both its ends: the grade lines of the two tracks needn't run
	// alike, so the lift goes along in a straight line through what the two ends need
	auto ca{c1};
	auto cb{c2};
	auto la{m_lift};
	auto lb{m_lift};
	for (auto const &entry : m_plan.switches)
		if (entry.line == outerline())
		{
			auto const path{m_mapping.path(entry.paths.front())};
			auto const &a{path.points[segment_data::point::start]};
			auto const &b{path.points[segment_data::point::end]};
			ca = chainageAlong(samples, a);
			cb = chainageAlong(samples, b);
			la = a.y - editor_track::sampled_elevation(samples, ca);
			lb = b.y - editor_track::sampled_elevation(samples, cb);
			break;
		}
	auto const rise{std::abs(cb - ca) > 1.0 ? (lb - la) / (cb - ca) : 0.0};
	m_raise = {c1, c2, la + rise * (c1 - ca), la + rise * (c2 - ca), 0.0};
	if (std::max(std::abs(m_raise.first), std::abs(m_raise.second)) > 0.002)
		liftOuter(route, samples, c1, c2);
	return true;
}

void editor_mode::CurvedCrossover::liftOuter(editor_track::route &Route, std::vector<editor_track::route_sample> const &Samples, double const From, double const To)
{
	m_raise.ramp = std::max(std::abs(m_raise.first), std::abs(m_raise.second)) / (std::max(0.5, kRampShare * m_editor.m_profile.line.norms.curve_threshold) / 1000.0);
	m_flat.first = editor_track::sampled_position(Samples, From);
	m_flat.second = editor_track::sampled_position(Samples, To);
	auto const breaks{m_raise.breaks(Route.length)};
	// the design of the outer track before, kept or read from the track, to go up with it
	auto *first{Route.spans.front().track};
	auto *last{Route.spans.back().track};
	m_editor.profile_library_load();
	m_changes.library = m_editor.m_profiles;
	m_editor.profile_take(Route, first, last);
	auto const before{m_editor.m_profile.line};
	std::vector<std::pair<TTrack *, editor_track::state>> raisestates;
	std::vector<TTrack *> raisecreated;
	editor_track::apply_profile(
	    Route, [&Samples, &raise = m_raise](double const Chainage) { return editor_track::sampled_elevation(Samples, Chainage) + raise.at(Chainage); },
	    [&Samples, &raise = m_raise](double const Chainage) { return editor_track::sampled_grade(Samples, Chainage) + raise.grade(Chainage); }, breaks, raisestates, raisecreated);
	m_changes.states.insert(m_changes.states.end(), raisestates.begin(), raisestates.end());
	m_changes.created.insert(m_changes.created.end(), raisecreated.begin(), raisecreated.end());
	if (false == Route.spans.empty())
		keepRaisedLine(Route, before, breaks);
	WriteLog(format("Editor: curved crossover - the outer track %s raised by %.3f .. %.3f m from %.1f to %.1f m of its line, ramps %.1f m", outertrack()->name().c_str(), m_raise.first, m_raise.second, From, To, m_raise.ramp), logtype::generic);
}

// the raised grade line kept as the design of the outer track, in place of the one it had
void editor_mode::CurvedCrossover::keepRaisedLine(editor_track::route const &Route, profile::line const &Before, std::vector<double> const &Breaks)
{
	m_editor.profile_take(Route, Route.spans.front().track, Route.spans.back().track);
	auto line{raisedPoints(Before, Breaks, m_raise)};
	if (line.size() < 2)
		return;
	m_editor.m_profile.line = Before;
	m_editor.m_profile.line.points = std::move(line);
	m_editor.m_profile.selected = -1;
	m_editor.profile_check();
	m_editor.profile_store();
}

// the outer curve again, as it lies now
bool editor_mode::CurvedCrossover::followOuter()
{
	auto const probe{m_mapping.point({-m_offset, 0.0, 0.5 * (m_low + m_high)})};
	if (auto *closest{closestPath(probe, 1.0)};
	    closest == nullptr || false == curve_of(*closest, m_editor.m_straights.tolerance, m_editor.m_route.design.norms.gauge, m_outer.frame, m_outer.tracks, kStraightReach))
	{
		undoAll();
		return fail(STR("The outer track can't be followed after it went up"));
	}
	return true;
}

bool editor_mode::CurvedCrossover::liesAlong(segment_data const &Path, std::vector<curve_sample> const &Frame, bool const Onouter) const
{
	for (auto const end : {segment_data::point::start, segment_data::point::end})
	{
		auto const &point{Path.points[end]};
		if (auto const off{plan_distance(sample_at(Frame, nearest_station(Frame, point)).position, point)}; off > 0.1)
		{
			WriteLog(format("Editor: curved crossover - the switch on %s misses it by %.3f m at %.3f %.3f, station %.1f of %.1f", Onouter ? "the outer track" : "the inner track", off, point.x, point.z, nearest_station(Frame, point), Frame.empty() ? 0.0 : Frame.back().station),
			         logtype::generic);
			return false;
		}
	}
	return true;
}

bool editor_mode::CurvedCrossover::laySwitch(connection::placed const &Entry)
{
	auto const &shape{Entry.second ? m_request.second : m_request.first};
	std::vector<segment_data> paths;
	for (auto const &local : Entry.paths)
		paths.push_back(m_mapping.path(local));
	auto const onouter{Entry.line == outerline()};
	auto const &frame{onouter ? m_outer.frame : m_inner.frame};
	auto &candidates{onouter ? m_outer.tracks : m_inner.tracks};
	// the other track runs along at the distance the crossover was planned for, else its switch would miss it
	if (false == liesAlong(paths.front(), frame, onouter))
	{
		undoAll();
		return fail(STR("The other track doesn't run along at the same distance there"));
	}
	cut_curve(candidates, frame, paths.front().points[segment_data::point::start], paths.front().points[segment_data::point::end], m_changes.states, m_changes.created, m_changes.removed);
	// the ends of the main track of the switch onto the ends of the paths cut off, which the curve put a little apart
	auto const start{nearestEnd(candidates, paths.front().points[segment_data::point::start])};
	auto const end{nearestEnd(candidates, paths.front().points[segment_data::point::end])};
	moveEnds(paths, start, end);
	auto const made{m_editor.create_switch_set(shape, paths, *m_pressed, m_editor.switch_name_for_new())};
	if (made.empty())
	{
		undoAll();
		return fail(m_tool.status.empty() ? std::string{STR("A switch of the crossover couldn't be made")} : m_tool.status);
	}
	m_changes.created.insert(m_changes.created.end(), made.begin(), made.end());
	for (auto *track : made)
		if (track->eType == tt_Switch)
			m_switches.push_back(track);
	m_editor.advance_switch_name();
	return true;
}

void editor_mode::CurvedCrossover::layInserts()
{
	std::vector<TTrack *> inserts;
	for (auto const &insert : m_plan.inserts)
		if (auto *track{editor_track::create_path(*m_pressed, m_mapping.path(insert))})
			inserts.push_back(track);
	editor_track::commit(inserts);
	m_editor.digitize_drawn(inserts);
	m_changes.created.insert(m_changes.created.end(), inserts.begin(), inserts.end());
}

// the lift kept with the crossover, so it can be taken back when the crossover moves or goes
void editor_mode::CurvedCrossover::keepLift() const
{
	for (auto entry : switch_store::connections(*m_switches.front()))
		if (entry.kind == "connection" && entry.name == m_switches.front()->name())
		{
			entry.lift = m_raise.first;
			entry.lift_end = m_raise.second;
			entry.lift_from = m_flat.first;
			entry.lift_to = m_flat.second;
			entry.ramp = m_raise.ramp;
			switch_store::put(entry, entry.layer);
		}
}

void editor_mode::CurvedCrossover::finish()
{
	m_editor.record_connection(m_request.type, m_switches, m_plan, m_request.first);
	if (m_raise.ramp > 0.0)
		keepLift();
	m_editor.push_track_snapshot(std::move(m_changes.states), std::move(m_changes.created), std::move(m_changes.removed));
	// the design of the outer track goes back down with it
	if (m_changes.library.has_value())
		m_editor.profiles_to_history(std::move(*m_changes.library));
	m_editor.straight_refresh();
	m_editor.first_step_done(first_step::turnout);
	m_editor.m_node = m_switches.front();
	m_editor.ui()->set_node(m_editor.m_node);
	std::string names;
	for (auto const *track : m_switches)
	{
		if (m_editor.place_switch_drive(*track))
			m_editor.join_last_steps();
		names += (names.empty() ? "" : ", ") + track->name();
	}
	m_tool.status = format(STR_C("Crossover laid along the curve, switches %s, the tracks %.2f m apart"), names.c_str(), std::abs(m_offset));
	if (m_raise.ramp > 0.0)
		m_tool.status += format(STR_C("\nThe outer track went up %.3f m onto the plane of the cant of the inner one, with ramps of %.1f per mille"), std::max(std::abs(m_raise.first), std::abs(m_raise.second)), std::max(0.5, kRampShare * m_editor.m_profile.line.norms.curve_threshold));
	m_tool.status += "\n" + m_editor.connection_readout(m_plan);
	m_editor.ui()->set_status(m_tool.status, false);
}

void editor_mode::insert_curved_connection()
{
	m_switch.placing = false;
	CurvedCrossover{*this}.lay();
}

// the crossover laid along a curve the switch is a part of: its record, its two switches and the insert between them
std::optional<editor_mode::curved_crossover> editor_mode::crossover_of(TTrack const &Switch) const
{
	if (Switch.eType != tt_Switch || Switch.m_editorremoved)
		return std::nullopt;
	for (auto const &entry : switch_store::connections(Switch))
	{
		if (entry.kind != "connection" || entry.type != connection::word(connection::kind::crossover) || entry.parts.size() != 2)
			continue;
		curved_crossover result;
		result.record = entry;
		result.first = simulation::Paths.find(entry.parts[0]);
		result.second = simulation::Paths.find(entry.parts[1]);
		if (result.first == nullptr || result.second == nullptr || result.first->m_editorremoved || result.second->m_editorremoved || result.first->m_paths.size() < 2 || result.second->m_paths.size() < 2)
			continue;
		auto const &end{result.first->m_paths[1].points[segment_data::point::end]};
		auto const &other{result.second->m_paths[1].points[segment_data::point::end]};
		for (auto const &[track, point] : editor_track::connected_points(*result.first, end))
		{
			if (track == nullptr || track->m_editorremoved || track->eType != tt_Normal || track->m_paths.size() != 1)
				continue;
			auto const &path{track->m_paths.front()};
			if (plan_distance(path.points[segment_data::point::start], other) < 0.05 || plan_distance(path.points[segment_data::point::end], other) < 0.05)
				result.insert = track;
		}
		if (result.insert != nullptr)
			return result;
	}
	return std::nullopt;
}

// the crossover taken out: the main tracks of its switches plain paths again, of the same shape, the insert gone, the outer track
// down by the lift it went up by. Gives the plain paths in place of the first and the second switch
bool editor_mode::take_out_crossover(curved_crossover const &Crossover, std::vector<std::pair<TTrack *, editor_track::state>> &States, std::vector<TTrack *> &Created, std::vector<TTrack *> &Removed, TTrack *&First, TTrack *&Second)
{
	TTrack const *style{nullptr};
	for (auto const &[track, point] : editor_track::connected_points(*Crossover.first, Crossover.first->m_paths.front().points[segment_data::point::start]))
		if (track != nullptr && track->eType == tt_Normal && false == track->m_editorremoved)
			style = track;
	if (style == nullptr)
		style = Crossover.insert;
	std::vector<TTrack *> plains;
	for (auto *track : {Crossover.first, Crossover.second})
	{
		auto *plain{editor_track::create_path(*style, track->m_paths.front())};
		if (plain == nullptr)
			return false;
		plains.push_back(plain);
		Created.push_back(plain);
	}
	for (auto *track : {Crossover.first, Crossover.second, Crossover.insert})
	{
		editor_track::retire(*track);
		Removed.push_back(track);
	}
	editor_track::commit(plains);
	switch_store::forget(Crossover.first->name());
	switch_store::forget(Crossover.second->name());
	First = plains[0];
	Second = plains[1];
	auto const &record{Crossover.record};
	if (false == record.lifted() || record.ramp <= 0.0)
		return true;
	// the outer track is the one the level stretch of the lift lies on
	TTrack *outer{nullptr};
	for (auto *plain : plains)
		if (plan_distance(editor_track::point_at(*plain, editor_track::nearest_parameter(*plain, record.lift_from)), record.lift_from) < 1.0 ||
		    plan_distance(editor_track::point_at(*plain, editor_track::nearest_parameter(*plain, record.lift_to)), record.lift_to) < 1.0)
			outer = plain;
	if (outer == nullptr)
		return true;
	auto route{editor_track::run_route(*outer, 3000.0)};
	auto const samples{editor_track::sample_route(route, 1.0)};
	if (samples.size() < 2)
		return true;
	auto const chainage_of = [&](glm::dvec3 const &Point) {
		return chainageAlong(samples, Point);
	};
	outer_lift lowered{chainage_of(record.lift_from), chainage_of(record.lift_to), record.lift, record.lift_end, record.ramp};
	if (lowered.from > lowered.to)
	{
		std::swap(lowered.from, lowered.to);
		std::swap(lowered.first, lowered.second);
	}
	auto const breaks{lowered.breaks(route.length)};
	profile_take(route, route.spans.front().track, route.spans.back().track);
	auto const before{m_profile.line};
	editor_track::apply_profile(
	    route, [&samples, &lowered](double const Chainage) { return editor_track::sampled_elevation(samples, Chainage) - lowered.at(Chainage); },
	    [&samples, &lowered](double const Chainage) { return editor_track::sampled_grade(samples, Chainage) - lowered.grade(Chainage); }, breaks, States, Created);
	// the design of the outer track down with it, the corners of the ramps left out where the line runs on straight through them
	profile_take(route, route.spans.front().track, route.spans.back().track);
	std::vector<profile::pvi> points;
	for (auto point : before.points)
	{
		point.elevation -= lowered.at(point.chainage);
		points.push_back(point);
	}
	dropStraightCorners(points);
	if (points.size() >= 2)
	{
		m_profile.line = before;
		m_profile.line.points = std::move(points);
		m_profile.selected = -1;
		profile_check();
		profile_store();
	}
	WriteLog(format("Editor: curved crossover - the outer track %s down by %.3f .. %.3f m again", outer->name().c_str(), record.lift, record.lift_end), logtype::generic);
	return true;
}

// the crossover along a curve moved along it by the distance, from its first switch towards the second: taken out and laid again,
// of the template Shape when it's given
bool editor_mode::slide_curved_connection(TTrack const &Switch, double const Distance, int const Shape)
{
	auto const crossover{crossover_of(Switch)};
	if (false == crossover.has_value())
		return false;
	auto &tool{m_switch};
	auto const shape{Shape >= 0 ? Shape : crossover_template(crossover->record)};
	if (shape < 0)
	{
		tool.status = STR_C("The template the crossover was laid of isn't among the templates");
		ui()->set_status(tool.status, true);
		return false;
	}
	std::vector<std::string> const names{crossover->first->name(), crossover->second->name()};
	auto const firststart{crossover->first->m_paths.front().points[segment_data::point::start]};
	auto const firstend{crossover->first->m_paths.front().points[segment_data::point::end]};
	auto const secondstart{crossover->second->m_paths.front().points[segment_data::point::start]};
	std::vector<std::pair<TTrack *, editor_track::state>> states;
	std::vector<TTrack *> created;
	std::vector<TTrack *> removed;
	TTrack *first{nullptr};
	TTrack *second{nullptr};
	// the design of the outer track comes down with the lift taken back, an undo puts both back
	profile_library_load();
	auto library{m_profiles};
	if (false == take_out_crossover(*crossover, states, created, removed, first, second))
		return false;
	// the new places of the press and of the release, along the two curves, or the two straights
	std::vector<curve_sample> firstframe;
	std::vector<curve_sample> secondframe;
	std::vector<TTrack *> firsttracks;
	std::vector<TTrack *> secondtracks;
	glm::dvec3 press;
	glm::dvec3 release;
	if (curve_of(*first, m_straights.tolerance, m_route.design.norms.gauge, firstframe, firsttracks, kStraightReach) && curve_of(*second, m_straights.tolerance, m_route.design.norms.gauge, secondframe, secondtracks, kStraightReach))
	{
		auto const towards{nearest_station(firstframe, firstend) >= nearest_station(firstframe, firststart) ? 1.0 : -1.0};
		press = sample_at(firstframe, nearest_station(firstframe, firststart) + towards * Distance).position;
		auto const ahead{nearest_station(secondframe, secondstart) >= nearest_station(secondframe, firststart) ? 1.0 : -1.0};
		release = sample_at(secondframe, nearest_station(secondframe, secondstart) + ahead * Distance).position;
	}
	else
	{
		auto direction{plan_of(firstend - firststart)};
		direction = glm::length(direction) > 1e-9 ? glm::normalize(direction) : glm::dvec2{0.0, 1.0};
		press = firststart + glm::dvec3{direction.x, 0.0, direction.y} * Distance;
		release = secondstart + glm::dvec3{direction.x, 0.0, direction.y} * Distance;
		firsttracks = {first};
	}
	switch_store::follow();
	push_track_snapshot(std::move(states), std::move(created), std::move(removed));
	records_to_history();
	if (crossover->record.lifted())
		profiles_to_history(std::move(library));
	// laid again
	if (false == lay_crossover(shape, press, release, 3.0, names))
	{
		auto const reason{tool.status};
		undo_last();
		tool.status = reason.empty() ? std::string{STR_C("The crossover doesn't fit there")} : reason;
		ui()->set_status(tool.status, true);
		return false;
	}
	join_last_steps();
	tool.status = (Shape >= 0 ? format(STR_C("Crossover laid again of %s"), template_name(tool.templates[shape]).c_str()) : format(STR_C("Crossover moved %.2f m"), Distance)) + "\n" + tool.status;
	ui()->set_status(tool.status, false);
	return true;
}

namespace
{

double constexpr kCrossoverFollow{25.0};
double constexpr kCrossoverLeave{50.0};

// how much the route went up at the point beside it, and how far the point is from it
double crossover_change_at(std::vector<editor_track::route_sample> const &After, std::vector<editor_track::route_sample> const &Before, glm::dvec3 const &Point, double &Distance, double &Chainage)
{
	Distance = std::numeric_limits<double>::max();
	Chainage = 0.0;
	for (std::size_t i = 0; i + 1 < After.size(); ++i)
	{
		auto const a{plan_of(After[i].position)};
		auto const run{plan_of(After[i + 1].position) - a};
		auto const t{std::clamp(glm::dot(plan_of(Point) - a, run) / std::max(1e-12, glm::dot(run, run)), 0.0, 1.0)};
		if (auto const distance{glm::length(plan_of(Point) - (a + run * t))}; distance < Distance)
		{
			Distance = distance;
			Chainage = After[i].chainage + (After[i + 1].chainage - After[i].chainage) * t;
		}
	}
	auto const weight{std::clamp((kCrossoverLeave - Distance) / (kCrossoverLeave - kCrossoverFollow), 0.0, 1.0)};
	return weight * (editor_track::sampled_elevation(After, Chainage) - editor_track::sampled_elevation(Before, Chainage));
}

// the change of each point of the other line and how far it is from the route; false when none of them moved
bool crossover_changes(std::vector<editor_track::route_sample> const &After, std::vector<editor_track::route_sample> const &Before, std::vector<editor_track::route_sample> const &Samples, std::vector<double> &Changes, std::vector<double> &Distances)
{
	Changes.assign(Samples.size(), 0.0);
	Distances.assign(Samples.size(), 0.0);
	bool any{false};
	for (std::size_t i = 0; i < Samples.size(); ++i)
	{
		double chainage;
		Changes[i] = crossover_change_at(After, Before, Samples[i].position, Distances[i], chainage);
		any = any || std::abs(Changes[i]) > 0.001;
	}
	return any;
}

// where the grade line of the route breaks, the other line breaks too; and where it starts and stops running beside the route
std::vector<double> crossover_breaks(std::vector<profile::pvi> const &Points, std::vector<editor_track::route_sample> const &After, std::vector<editor_track::route_sample> const &Samples, std::vector<double> const &Distances, double const Length)
{
	std::vector<double> breaks;
	for (auto const &point : Points)
	{
		auto const at{editor_track::sampled_position(After, point.chainage)};
		double best{std::numeric_limits<double>::max()};
		double chainage{0.0};
		for (auto const &sample : Samples)
			if (auto const distance{plan_distance(sample.position, at)}; distance < best)
			{
				best = distance;
				chainage = sample.chainage;
			}
		if (best < kCrossoverFollow && chainage > 0.5 && chainage < Length - 0.5)
			breaks.push_back(chainage);
	}
	// and where it starts and stops running beside the route
	for (std::size_t i = 1; i < Samples.size(); ++i)
		for (auto const bound : {kCrossoverFollow, kCrossoverLeave})
			if ((Distances[i - 1] < bound) != (Distances[i] < bound) && Samples[i].chainage > 0.5 && Samples[i].chainage < Length - 0.5)
				breaks.push_back(Samples[i].chainage);
	std::ranges::sort(breaks);
	breaks.erase(std::ranges::unique(breaks, [](double const A, double const B) { return std::abs(A - B) < 1.0; }).begin(), breaks.end());
	return breaks;
}

// the change of the other line at the chainage: between the changes of the two samples around it
double crossover_change_along(std::vector<editor_track::route_sample> const &Samples, std::vector<double> const &Changes, double const Chainage)
{
	auto const at{std::clamp(Chainage, Samples.front().chainage, Samples.back().chainage)};
	auto const next{std::ranges::lower_bound(Samples, at, std::less{}, [](auto const &Sample) { return Sample.chainage; })};
	if (next == Samples.begin())
		return Changes.front();
	if (next == Samples.end())
		return Changes.back();
	auto const i{static_cast<std::size_t>(std::distance(Samples.begin(), next))};
	auto const f{(at - Samples[i - 1].chainage) / std::max(1e-9, Samples[i].chainage - Samples[i - 1].chainage)};
	return Changes[i - 1] + (Changes[i] - Changes[i - 1]) * f;
}

// the track is one of the spans of the route
bool route_has_track(editor_track::route const &Route, TTrack const *const Track)
{
	return std::ranges::any_of(Route.spans, [&](auto const &Span) { return Span.track == Track; });
}

// the design of the other line changed by as much, with a point at each break
std::vector<profile::pvi> crossover_design(profile::line const &Designed, std::vector<double> const &Breaks, function_ref<double(double)> const Change)
{
	std::vector<profile::pvi> points;
	for (auto point : Designed.points)
	{
		point.elevation += Change(point.chainage);
		points.push_back(point);
	}
	for (auto const chainage : Breaks)
	{
		profile::pvi point;
		point.chainage = chainage;
		point.elevation = profile::elevation(Designed, chainage) + Change(chainage);
		points.push_back(point);
	}
	std::ranges::sort(points, [](auto const &Left, auto const &Right) { return Left.chainage < Right.chainage; });
	std::vector<profile::pvi> line;
	for (auto const &point : points)
		if (line.empty() || point.chainage - line.back().chainage >= 0.5)
			line.push_back(point);
	return line;
}

} // namespace

std::size_t editor_mode::follow_crossovers(std::vector<editor_track::route_sample> const &Before)
{
	auto &state{m_profile};
	auto const changedroute{state.route};
	auto *changedfrom{state.from};
	auto *changedto{state.to};
	auto const after{state.samples};
	auto const changedline{state.line};
	if (Before.size() < 2 || after.size() < 2)
		return 0;
	std::vector<TTrack const *> done;
	std::size_t followed{0};
	for (auto const &span : changedroute.spans)
	{
		if (span.track == nullptr || span.track->eType != tt_Switch)
			continue;
		auto const crossover{crossover_of(*span.track)};
		if (false == crossover.has_value())
			continue;
		auto *other{crossover->first == span.track ? crossover->second : crossover->first};
		// on the same grade line it goes with the route anyway, grade_line_follow sees to it; what a fit to the terrain leaves as it is stays
		if ((m_profile.whole_grade_line && false == m_profile.fitting && on_route_grade_line(*other)) || (m_profile.fitting && m_nmt_state.stayed.contains(other)))
			continue;
		if (route_has_track(changedroute, other) || std::ranges::find(done, other) != done.end())
			continue;
		done.push_back(other);
		auto route{editor_track::run_route(*other, 3000.0)};
		auto const samples{editor_track::sample_route(route, 1.0)};
		if (samples.size() < 2)
			continue;
		// the change of each point of the other line
		std::vector<double> changes;
		std::vector<double> distances;
		if (false == crossover_changes(after, Before, samples, changes, distances))
			continue;
		auto const change = [&samples, &changes](double const Chainage) { return crossover_change_along(samples, changes, Chainage); };
		auto const breaks{crossover_breaks(changedline.points, after, samples, distances, route.length)};
		profile_take(route, route.spans.front().track, route.spans.back().track);
		auto const designed{m_profile.line};
		std::vector<std::pair<TTrack *, editor_track::state>> states;
		std::vector<TTrack *> created;
		editor_track::apply_profile(
		    route, [&samples, &change](double const Chainage) { return editor_track::sampled_elevation(samples, Chainage) + change(Chainage); },
		    [&samples, &change](double const Chainage) { return editor_track::sampled_grade(samples, Chainage) + (change(Chainage + 0.5) - change(Chainage - 0.5)); }, breaks, states, created);
		profile_library_load();
		auto library{m_profiles};
		push_track_snapshot(std::move(states), std::move(created));
		m_history.back().profiles = true;
		m_history.back().profile_library = std::move(library);
		join_last_steps();
		// its design changed by as much
		profile_take(route, route.spans.front().track, route.spans.back().track);
		if (auto line{crossover_design(designed, breaks, change)}; line.size() >= 2)
		{
			m_profile.line = designed;
			m_profile.line.points = std::move(line);
			m_profile.selected = -1;
			profile_check();
			profile_store();
		}
		++followed;
		WriteLog(format("Editor: vertical profile - the track %s across the crossover %s followed the change", other->name().c_str(), crossover->first->name().c_str()), logtype::generic);
	}
	if (followed > 0)
	{
		// the route the user works on open again
		profile_take(changedroute, changedfrom, changedto);
	}
	return followed;
}

int editor_mode::crossover_template(switch_store::record const &Record)
{
	auto &tool{m_switch};
	show_track_tab(track_tab::turnout);
	arm_switch();
	if (auto const found{matching_template(Record, false)}; found >= 0)
		return found;
	// switches of no template of the catalogue, as the digitized ones of the old sceneries: the first one is the template
	if (Record.source != "measured" || Record.parts.empty())
		return -1;
	auto own{editor_track::template_of_switch(simulation::Paths.find(Record.parts.front()))};
	if (false == own.has_value())
		return -1;
	tool.templates.push_back(std::move(*own));
	return static_cast<int>(tool.templates.size()) - 1;
}

bool editor_mode::lay_crossover(int const Shape, glm::dvec3 const &Press, glm::dvec3 const &Release, double const Reach, std::vector<std::string> const &Names)
{
	auto &tool{m_switch};
	tool.keep_names = Names;
	struct forget_names
	{
		std::vector<std::string> &names;
		explicit forget_names(std::vector<std::string> &Names) : names(Names) {}
		forget_names(forget_names const &) = delete;
		forget_names &operator=(forget_names const &) = delete;
		~forget_names() { names.clear(); }
	};
	forget_names const forget{tool.keep_names};
	// the plain path the press falls on
	auto *closest{closestPath(Press, Reach)};
	if (closest == nullptr || Shape < 0)
		return false;
	show_track_tab(track_tab::turnout);
	arm_switch();
	tool.armed = Shape;
	tool.connection = static_cast<int>(connection::kind::crossover);
	tool.connection_second = -1;
	m_node = closest;
	ui()->set_node(m_node);
	// the press onto the path, where the line went sideways
	auto const press{editor_track::point_at(*closest, editor_track::nearest_parameter(*closest, Press))};
	m_cursor_override = press;
	auto const started{start_switch_placement()};
	m_cursor_override.reset();
	if (false == started)
		return false;
	tool.mouse = {Release.x, tool.point.y, Release.z};
	// the last step, not their number: a full history drops one for each it takes
	auto const step{history_state().first};
	if (tool.curved)
		insert_curved_connection();
	else
		insert_connection();
	if (history_state().first == step)
		return false;
	// both switches joined to their tracks at the start and at the end of the main track, else the line under them moved
	// and it's taken back
	auto const *track{m_node != nullptr ? dynamic_cast<TTrack *>(m_node) : nullptr};
	auto const crossover{track != nullptr ? crossover_of(*track) : std::nullopt};
	if (false == crossover.has_value())
		return true;
	for (auto *part : {crossover->first, crossover->second})
		if (false == joinedAtBothEnds(part))
		{
			undo_last();
			tool.status = STR_C("The crossover wouldn't join the tracks there");
			return false;
		}
	return true;
}
