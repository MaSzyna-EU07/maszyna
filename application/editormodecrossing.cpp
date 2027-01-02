/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the level crossings: a road changed, or a rail track it crosses, brings the road to the rails, see editor/editorLevelCrossing.hpp

#include "stdafx.h"
#include "application/editormode.h"
#include "application/editormoderoad.h"
#include "application/editormodeterrainmodel.h"
#include "application/editoruilayer.h"
#include "application/editormodeselftest.h"
#include "editor/editorFormat.hpp"
#include "editor/editorGeometry.hpp"
#include "editor/norms/norms.hpp"

#include "imgui/imgui.h"
#include "simulation/simulation.h"
#include "utilities/Logs.h"
#include "utilities/translation.h"
#include "world/Road.h"
#include "world/CrossingPanels.h"
#include "world/Track.h"
#include "model/AnimModel.h"
#include "world/Sweep.h"
#include "world/TrackRails.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <filesystem>
#include <format>
#include <fstream>
#include <map>
#include <memory>
#include <ranges>
#include <span>
#include <sstream>
#include <string_view>
#include <type_traits>
#include <utility>

namespace
{

template <class Type_> void add_once(std::vector<Type_ *> &Items, Type_ *Item)
{
	if (Item != nullptr && std::ranges::find(Items, Item) == Items.end())
		Items.push_back(Item);
}

// the height of the surface of the road at a point of the plan, with the roll counted in. false off the road
bool road_surface_height(glm::dvec3 const &Point, double &Height)
{
	auto const *road{editor_road::nearest(Point, 0.0)};
	if (road == nullptr)
		return false;
	auto const &state{road->definition()};
	auto const t{editor_road::nearest_parameter(state, Point)};
	auto const axis{state.point(t)};
	auto tangent{state.tangent(t)};
	glm::dvec2 along{tangent.x, tangent.z};
	if (glm::length(along) < 1e-9)
		return false;
	along = glm::normalize(along);
	glm::dvec2 const left{along.y, -along.x};
	auto const across{glm::dot(glm::dvec2{Point.x - axis.x, Point.z - axis.z}, left)};
	auto const roll{glm::radians(glm::mix(static_cast<double>(state.axis.rolls[0]), static_cast<double>(state.axis.rolls[1]), t))};
	Height = axis.y + across * std::tan(roll);
	return true;
}

void crossing_expectation(bool const Passed, std::string const &What, std::string const &Got, std::string const &Wanted)
{
	++editor_selftest::expectations();
	if (Passed)
	{
		WriteLog("SELFTEST PASS " + What);
		return;
	}
	++editor_selftest::failures();
	WriteLog("SELFTEST FAIL " + What + ": got " + Got + ", expected " + Wanted);
}

// the cant changes along the path of the track: a cant ramp
bool on_ramp(TTrack const &Track)
{
	return Track.eType == tt_Normal && false == Track.m_paths.empty() && std::abs(Track.m_paths.front().rolls[0] - Track.m_paths.front().rolls[1]) > 1e-3f;
}

// how far the cant ramp goes on from the end of the track, over the tracks joined there on which the cant changes as well
double ramp_beyond(TTrack const &Track, bool const Atend)
{
	double result{0.0};
	auto const *current{&Track};
	auto leaving{Atend};
	for (int guard = 0; guard < 200; ++guard)
	{
		auto const *next{leaving ? current->trNext : current->trPrev};
		auto const entered{leaving ? current->iNextDirection : current->iPrevDirection};
		if (next == nullptr || next == &Track || next->m_editorremoved || false == on_ramp(*next))
			break;
		result += next->Length();
		current = next;
		// entered by its start it's left by its end
		leaving = entered == 0;
	}
	return result;
}

// true if the road is cut along one of the tracks
bool cut_along(road_node const &Road, std::vector<TTrack *> const &Tracks)
{
	return std::ranges::any_of(Road.gap_tracks(), [&Tracks](TTrack const *Track) { return std::ranges::find(Tracks, Track) != Tracks.end(); });
}

// where the crossing panels were, and where the ones still there are
std::vector<glm::dvec3> places_of(std::vector<std::pair<glm::dvec3, TAnimModel const *>> const &Panels)
{
	std::vector<glm::dvec3> result;
	auto const &instances{simulation::Instances.sequence()};
	for (auto const &[place, model] : Panels)
	{
		result.push_back(place);
		if (std::ranges::find(instances, model) != instances.end())
			result.push_back(model->location());
	}
	return result;
}

// true if the road, looked at every eighth of it, passes near one of the places
bool passes_near(road_node const &Road, std::vector<glm::dvec3> const &Places)
{
	auto const &state{Road.definition()};
	for (int i = 0; i <= 8; ++i)
	{
		if (auto const point{state.point(i / 8.0)};
		    std::ranges::any_of(Places, [&point, &state](glm::dvec3 const &Place) { return glm::length(glm::dvec2{point.x - Place.x, point.z - Place.z}) < 0.5 * state.length() + 15.0; }))
			return true;
	}
	return false;
}

// true if the road is one of those the record has changed or made
bool laid_again(editor_road::record const &Record, road_node const *Road)
{
	return std::ranges::any_of(Record.roads | std::views::keys, [Road](road_node const *Changed) { return Changed == Road; }) ||
	       std::ranges::find(Record.roads_created, Road) != Record.roads_created.end();
}

// the track of the scenery the rail is of, nullptr if there's none
TTrack *track_of(level_crossing::rail_track const &Rail)
{
	auto const &tracks{simulation::Paths.sequence()};
	auto const found{std::ranges::find(tracks, Rail.source, [](TTrack const *Track) { return static_cast<void const *>(Track); })};
	return found != tracks.end() ? *found : nullptr;
}

// the radius of the curve the rail lies in, 0 on a straight
double curve_radius(level_crossing::rail_track const &Rail)
{
	if (Rail.radius > 0.0)
		return Rail.radius;
	return std::abs(Rail.curvature) > 1e-6 ? 1.0 / std::abs(Rail.curvature) : 0.0;
}

// the value of the first bound which is set, or the one given where neither is
double first_bound(std::optional<norms::bound> const &First, std::optional<norms::bound> const &Second, double const Default)
{
	if (First.has_value())
		return First->value;
	return Second.has_value() ? Second->value : Default;
}

// km/h in tens: what a curve of the radius takes with the cant, by the cant deficiency the norms allow at the velocity
double speed_with_cant(double const Radius, double const Cant, double const Velocity)
{
	norms::query where;
	where.radius = Radius;
	where.speed = Velocity;
	auto const limits{norms::limits(norms::profile_id::plk, norms::parameter::cant_deficiency, where)};
	return std::floor(norms::greatest_speed(Radius, Cant, first_bound(limits.warn, limits.block, 130.0)) / 10.0) * 10.0;
}

} // namespace

void editor_mode::crossings_changed(std::vector<TTrack *> const &Tracks)
{
	if (false == m_crossing.armed || m_crossing.busy)
		return;
	auto const empty{m_crossing.roads.empty() && m_crossing.tracks.empty()};
	for (auto *track : Tracks)
		if (track != nullptr && (track->iCategoryFlag & 1) != 0)
			add_once(m_crossing.tracks, track);
	if (empty && false == m_crossing.tracks.empty())
		m_crossing.serial = m_history.empty() ? 0 : m_history.back().serial;
}

void editor_mode::crossings_changed(editor_road::record const &Record)
{
	if (false == m_crossing.armed || m_crossing.busy)
		return;
	auto const empty{m_crossing.roads.empty() && m_crossing.tracks.empty()};
	for (auto *road : Record.roads | std::views::keys)
		add_once(m_crossing.roads, road);
	for (auto *road : Record.roads_created)
		add_once(m_crossing.roads, road);
	if (empty && false == m_crossing.roads.empty())
		m_crossing.serial = m_history.empty() ? 0 : m_history.back().serial;
}

void editor_mode::crossings_changed(TAnimModel &Model)
{
	if (false == m_crossing.armed || m_crossing.busy)
		return;
	if (level_crossing::panel panel; false == editor_road::crossing_panel(Model, panel))
		return;
	auto const empty{m_crossing.roads.empty() && m_crossing.tracks.empty() && m_crossing.panels.empty()};
	m_crossing.panels.emplace_back(Model.location(), &Model);
	if (empty)
		m_crossing.serial = m_history.empty() ? 0 : m_history.back().serial;
}

void editor_mode::crossings_reshow(std::vector<road_node *> const &Roads) const
{
	// a road cuts itself along the rails as it makes its geometry
	for (auto *road : Roads)
		if (road != nullptr && false == road->m_editorremoved)
		{
			road->hide();
			road->show();
		}
}

std::vector<road_node *> editor_mode::crossings_near(std::vector<TTrack *> const &Tracks) const
{
	std::vector<road_node *> result;
	for (auto const *track : Tracks)
		if (false == track->m_editorremoved)
			for (auto *road : editor_road::roads_across(*track))
				add_once(result, road);
	// the roads cut along a track which moved away or went
	for (auto *road : simulation::Roads.sequence())
		if (road != nullptr && false == road->m_editorremoved && cut_along(*road, Tracks))
			add_once(result, road);
	return result;
}

void editor_mode::crossings_after_history()
{
	// what the steps put back isn't a change for the crossings to follow, the steps put the roads back themselves; the roads across the
	// tracks put back are cut along the rails where they are now
	auto const tracks{std::move(m_crossing.tracks)};
	m_crossing.tracks.clear();
	m_crossing.roads.clear();
	m_crossing.panels.clear();
	auto roads{crossings_near(tracks)};
	// the roads at the crossings as well: they leave their surface out under the panels put back or taken away
	for (auto *road : simulation::Roads.sequence())
		if (road != nullptr && false == road->m_editorremoved && (false == road->gaps().empty() || false == road->covers().empty()))
			add_once(roads, road);
	crossings_reshow(roads);
}

namespace
{

// the track brought up by Raise at Point by its grade line: level over Flat either way of it, ramps beyond within the norms of the track
// (PLK ST-T1-A6 tab. 10.1, the grade; tab. 10.2, the vertical curves): a vertical curve, the ramp, a vertical curve, the grade the
// track has added to. The route along the track, the chainage of the point on it, the ramp and the curves; false with why it can't be
struct level_change
{
	editor_track::route route;
	std::vector<editor_track::route_sample> samples;
	double chainage{0.0};
	double raise{0.0};
	double flat{0.0};
	double ramp{0.0}; // m, each, its curves in
	double grade{0.0}; // of the ramp over the grade of the track
	double radius{0.0}; // of the vertical curves
	double curve() const
	{
		return radius * grade;
	}
	// the lift at a chainage, and its rise per metre
	double at(double const Chainage, double &Slope) const
	{
		auto const offset{std::abs(Chainage - chainage)};
		auto const sign{Chainage < chainage ? 1.0 : -1.0};
		Slope = 0.0;
		if (offset <= flat)
			return raise;
		auto const x{flat + ramp - offset}; // from the foot of the ramp up towards the crossing
		if (x <= 0.0)
			return 0.0;
		auto const t{curve()};
		if (x < t)
		{
			Slope = sign * x / radius;
			return x * x / (2.0 * radius);
		}
		if (x > ramp - t)
		{
			Slope = sign * (ramp - x) / radius;
			return raise - (ramp - x) * (ramp - x) / (2.0 * radius);
		}
		Slope = sign * grade;
		return t * t / (2.0 * radius) + grade * (x - t);
	}
	std::vector<double> breaks() const
	{
		std::vector<double> result;
		auto const t{curve()};
		for (auto const side : {-1.0, 1.0})
			for (auto const at : {flat, flat + t, flat + ramp - t, flat + ramp})
				result.push_back(chainage + side * at);
		std::ranges::sort(result);
		auto const close{std::ranges::unique(result, [](double A, double B) { return B - A < 0.05; })};
		result.erase(close.begin(), close.end());
		return result;
	}
};

bool plan_level(TTrack &Track, glm::dvec3 const &Point, double const Raise, double const Flat, level_change &Change, std::string &Reason)
{
	Change.route = editor_track::run_route(Track, 3000.0);
	Change.samples = editor_track::sample_route(Change.route, 1.0);
	if (Change.samples.size() < 2)
	{
		Reason = STR("the track is too short");
		return false;
	}
	auto best{std::numeric_limits<double>::max()};
	for (std::size_t i = 0; i + 1 < Change.samples.size(); ++i)
	{
		glm::dvec2 const a{Change.samples[i].position.x, Change.samples[i].position.z};
		glm::dvec2 const b{Change.samples[i + 1].position.x, Change.samples[i + 1].position.z};
		auto const run{b - a};
		auto const t{std::clamp(glm::dot(glm::dvec2{Point.x, Point.z} - a, run) / std::max(1e-12, glm::dot(run, run)), 0.0, 1.0)};
		if (auto const distance{glm::length(glm::dvec2{Point.x, Point.z} - (a + run * t))}; distance < best)
		{
			best = distance;
			Change.chainage = Change.samples[i].chainage + (Change.samples[i + 1].chainage - Change.samples[i].chainage) * t;
		}
	}
	Change.raise = Raise;
	Change.flat = Flat;
	// the norms of the track: the speed most of it is laid for, a main track of mixed traffic
	norms::query where;
	where.speed = editor_track::route_speed(Change.route, 100.0);
	auto const radii{norms::limits(norms::profile_id::plk, norms::parameter::vertical_radius, where)};
	auto const grades{norms::limits(norms::profile_id::plk, norms::parameter::grade, where)};
	Change.radius = first_bound(radii.warn, radii.prefer, 5000.0);
	auto const steepest{first_bound(grades.warn, grades.block, 10.0) / 1000.0};
	// the grade the track has where the ramps go, at most
	double existing{0.0};
	for (auto const &sample : Change.samples)
		if (std::abs(sample.chainage - Change.chainage) <= Flat + 150.0)
			existing = std::max(existing, std::abs(sample.grade));
	auto const room{steepest - existing};
	if (room <= 1e-4)
	{
		Reason = format(STR_C("the track is as steep as the norms allow already (%.1f per mille, PLK ST-T1-A6 tab. 10.1)"), steepest * 1000.0);
		return false;
	}
	// the shortest ramp: its grade the square root of the raise over the radius, no steeper than leaves the track within the norms
	Change.grade = std::min(std::sqrt(Raise / Change.radius), room);
	Change.ramp = Raise / Change.grade + Change.radius * Change.grade;
	auto const reach{Flat + Change.ramp};
	if (Change.chainage - reach < 0.5 || Change.chainage + reach > Change.route.length - 0.5)
	{
		Reason = format(STR_C("the track doesn't go on far enough for the ramps: %.0f m either way of the crossing are needed (%.0f m level, a ramp of %.0f m, vertical curves of R %.0f m)"), reach, Flat,
		                Change.ramp, Change.radius);
		return false;
	}
	for (auto const &span : Change.route.spans)
		if (span.to > Change.chainage - reach && span.from < Change.chainage + reach && span.track->eType != tt_Normal)
		{
			Reason = format(STR_C("switch %s lies where the level would change"), span.track->name().c_str());
			return false;
		}
	return true;
}

} // namespace

// one look at the crossings of the roads near what was changed: laid one after another, their outcome told
class editor_mode::crossing_look
{
  public:
	// Changed: the roads changed themselves
	crossing_look(editor_mode &Mode, std::vector<road_node *> const &Changed) : m_mode{Mode}, m_crossing{Mode.m_crossing}, m_changed{Changed} {}

	// the roads to look at: the ones changed, the ones across the tracks changed, and the ones near where the panels were and are
	void gather(std::vector<TTrack *> const &Tracks, std::vector<glm::dvec3> const &Places)
	{
		for (auto *road : m_changed)
			if (false == road->m_editorremoved)
				add_once(m_candidates, road);
		for (auto *road : m_mode.crossings_near(Tracks))
			add_once(m_candidates, road);
		for (auto *road : simulation::Roads.sequence())
			if (road != nullptr && false == road->m_editorremoved && passes_near(*road, Places))
				add_once(m_candidates, road);
	}

	bool empty() const
	{
		return m_candidates.empty();
	}

	// lays the crossings of the roads, as one step of the history
	void lay()
	{
		take_offered();
		std::ranges::stable_partition(m_candidates, [this](road_node const *Road) { return is_focus(Road); });
		m_crossing.busy = true;
		for (auto *road : m_candidates)
			if (false == road->m_editorremoved)
				lay_road(*road);
		if (false == m_record.empty())
		{
			m_mode.push_road_snapshot(m_record);
			// taken back with the change which made it
			m_mode.m_history.back().joined = true;
		}
		m_crossing.busy = false;
		// the roads across the tracks changed which weren't laid again: their gaps go where the rails are now, and they leave their surface
		// out under the panels as they lie now
		std::vector<road_node *> reshown;
		std::ranges::copy_if(m_candidates, std::back_inserter(reshown), [this](road_node const *Road) { return false == laid_again(m_record, Road); });
		m_mode.crossings_reshow(reshown);
	}

	void tell() const
	{
		if (m_text.empty())
			return;
		if (m_warning && false == m_refusal)
			m_mode.ui()->set_warning(m_text);
		else
			m_mode.ui()->set_status(m_text, m_refusal);
		m_crossing.last = m_text;
		WriteLog("Editor: " + m_text, logtype::generic);
	}

  private:
	// the roads the change was made on: the ones changed themselves, and the one whose refusal was on offer (its fix applied). Their
	// outcome is told first, and over the refusals of the other roads near, which may have stood refused before the change
	bool is_focus(road_node const *Road) const
	{
		return Road == m_offered || std::ranges::find(m_changed, Road) != m_changed.end();
	}

	void take_offered()
	{
		m_offered = m_crossing.fixed;
		m_crossing.fixed = nullptr;
		if (m_crossing.fix.has_value())
			m_offered = m_crossing.fix->road;
		else if (m_crossing.ramp.has_value())
			m_offered = m_crossing.ramp->road;
		else if (m_crossing.breaks.has_value())
			m_offered = m_crossing.breaks->road;
	}

	void lay_road(road_node &Road)
	{
		level_crossing::design_result result;
		std::string reason;
		auto const laid{editor_road::settle_crossing(Road, m_record, result, reason)};
		// a road refused is told, with its fix, whatever comes of the roads after it: the last one's outcome told, a road laid after it
		// took the refusal and its window away, and the road refused stayed as it was with nothing told. A road the change was made on
		// goes first and is told whatever the roads near it make of the change
		auto const focus{is_focus(&Road)};
		if (m_refusal || (m_focused && false == focus))
		{
			WriteLog(format("Editor: crossing of %s %s, the outcome of another road told", Road.name().c_str(), laid ? "laid" : "refused"));
			return;
		}
		m_focused = focus;
		if (laid)
			accept(Road, result);
		else if (false == result.on_ramp.empty() && result.on_ramp.front() < result.crossed_tracks.size())
			refuse_ramp(Road, result.crossed_tracks[result.on_ramp.front()]);
		else if (false == result.over.empty() && result.over.front().track < result.crossed_tracks.size())
			refuse_cant(Road, result.crossed_tracks[result.over.front().track], result.over.front());
		else if (false == result.breaks.empty() && result.largest_break > level_crossing::break_limit + 1e-4)
			refuse_break(Road, result);
		else if (false == reason.empty() && reason != "no rails cross the road")
		{
			WriteLog(format("Editor: crossing of %s refused, the steepest approach %.4f, %d tracks, from %.2f to %.2f of the road", Road.name().c_str(), result.steepest, result.tracks, result.from,
			                result.to));
			// a refusal of another kind: the windows of the ones before go
			refuse(STR(reason));
		}
	}

	void drop_refusals()
	{
		m_crossing.fix.reset();
		m_crossing.ramp.reset();
		m_crossing.breaks.reset();
	}

	void accept(road_node &Road, level_crossing::design_result const &Result)
	{
		m_text = m_mode.crossing_summary(Result);
		// a break of the grade line within the 5% of difficult conditions: allowed, told in the colour of a warning
		m_warning = Result.largest_break > 0.0005;
		drop_refusals();
		// the panels offered for a crossing which has none yet
		m_crossing.laid = Result.panels > 0 ? nullptr : &Road;
	}

	// the refusal told; the fix of its kind is put on offer after it
	void refuse(std::string Text)
	{
		m_text = std::move(Text);
		m_refusal = true;
		drop_refusals();
	}

	// refused for a cant ramp: told, with how far the ramp goes
	void refuse_ramp(road_node &Road, level_crossing::rail_track const &Rail)
	{
		crossing_state::ramp_refusal ramp;
		ramp.track = track_of(Rail);
		ramp.road = &Road;
		ramp.back = Rail.distance;
		ramp.ahead = Rail.length - Rail.distance;
		if (ramp.track != nullptr)
		{
			ramp.back += ramp_beyond(*ramp.track, false);
			ramp.ahead += ramp_beyond(*ramp.track, true);
		}
		refuse(format(STR_C("Level crossing refused: track %s is on a cant ramp here, no level crossing is made on one (Dz.U. 2025 poz. 1105, § 31 ust. 3)"), Rail.name.c_str()));
		m_crossing.ramp = ramp;
	}

	// refused for the cant: told, with the fix
	void refuse_cant(road_node &Road, level_crossing::rail_track const &Rail, level_crossing::design_result::cant_over const &Over)
	{
		crossing_state::cant_fix fix;
		fix.track = track_of(Rail);
		fix.road = &Road;
		fix.cant = Over.cant;
		fix.allowed = Over.allowed;
		fix.radius = curve_radius(Rail);
		if (fix.radius > 0.0)
			fix.speed = speed_with_cant(fix.radius, fix.allowed, fix.track != nullptr ? editor_track::velocity(*fix.track) : 0.0);
		refuse(format(STR_C("Level crossing refused: track %s has a cant of %.0f mm, a crossing at %.0f degrees allows at most %.0f mm (the road over the crossing at most 8%%, Dz.U. 2025 poz. 1105, § 31 ust. 4)"),
		              Rail.name.c_str(), Over.cant, Over.angle, Over.allowed));
		m_crossing.fix = fix;
	}

	// refused for the break of the grade line at the heads of two tracks side by side: told, with the two fixes
	void refuse_break(road_node &Road, level_crossing::design_result const &Result)
	{
		auto const &worst{*std::ranges::max_element(Result.breaks, {}, &level_crossing::design_result::grade_break::value)};
		auto const &a{Result.crossed_tracks[worst.first]};
		auto const &b{Result.crossed_tracks[worst.second]};
		crossing_state::break_refusal entry;
		entry.road = &Road;
		entry.first = track_of(a);
		entry.second = track_of(b);
		entry.value = worst.value;
		// the road goes from the one to the other: its axis crosses both
		glm::dvec2 const along{b.point.x - a.point.x, b.point.z - a.point.z};
		plan_one_plane(entry, a, b, along);
		plan_lower_cants(entry, a, b, along);
		refuse(format(STR_C("Level crossing refused: the grade line of the road breaks by %.1f%% at the heads of tracks %s and %s side by side, over the 5%% Dz.U. 2025 poz. 1105 annex 5 pt 3 allows"),
		              worst.value * 100.0, a.name.c_str(), b.name.c_str()));
		m_crossing.breaks = entry;
	}

	// the level of the one, or the other, in the plane of the heads of the other, or why it can't be
	static void plan_one_plane(crossing_state::break_refusal &Entry, level_crossing::rail_track const &A, level_crossing::rail_track const &B, glm::dvec2 const &Along)
	{
		double raise{0.0};
		int moved{0};
		if (false == level_crossing::one_plane(A, B, raise, moved))
		{
			Entry.unlevelled = STR("their cants or grades differ, their levels alone can't put their heads in one plane");
			return;
		}
		auto *track{moved == 1 ? Entry.second : Entry.first};
		auto const &rail{moved == 1 ? B : A};
		auto const sine{glm::length(Along) > 1e-9 ? std::max(0.2, std::abs(glm::dot(glm::normalize(Along), rail.right()))) : 1.0};
		auto const flat{editor_road::outer_width(*Entry.road) / sine + 5.0};
		level_change change;
		if (std::string why; track == nullptr || false == plan_level(*track, rail.point, raise, flat, change, why))
		{
			Entry.unlevelled = why;
			return;
		}
		Entry.moved = track;
		Entry.point = rail.point;
		Entry.raise = raise;
		Entry.flat = flat;
		Entry.ramp = change.ramp;
	}

	// the cants of both lowered alike
	static void plan_lower_cants(crossing_state::break_refusal &Entry, level_crossing::rail_track const &A, level_crossing::rail_track const &B, glm::dvec2 const &Along)
	{
		Entry.share = level_crossing::break_share(A, B, Along);
		Entry.cant = std::floor(Entry.share * std::max(std::abs(A.cant()), std::abs(B.cant())) + 1e-6);
		for (auto const *rail : {&A, &B})
		{
			auto const radius{curve_radius(*rail)};
			auto const *source{static_cast<TTrack const *>(rail->source)};
			if (radius <= 0.0 || source == nullptr)
				continue;
			auto const speed{speed_with_cant(radius, Entry.share * std::abs(rail->cant()), editor_track::velocity(*source))};
			Entry.speed = Entry.speed < 0.0 ? speed : std::min(Entry.speed, speed);
		}
	}

	editor_mode &m_mode;
	crossing_state &m_crossing;
	std::vector<road_node *> const &m_changed;
	std::vector<road_node *> m_candidates;
	road_node const *m_offered{nullptr};
	editor_road::record m_record;
	std::string m_text;
	bool m_refusal{false};
	bool m_focused{false}; // the outcome of a road the change was made on is told
	bool m_warning{false};
};

void editor_mode::crossings_update()
{
	if (false == m_crossing.armed)
	{
		if (false == simulation::is_ready)
			return;
		m_crossing.armed = true;
		m_crossing.serial = m_history.empty() ? 0 : m_history.back().serial;
		m_crossing.armedserial = m_crossing.serial;
		return;
	}
	if (m_crossing.roads.empty() && m_crossing.tracks.empty() && m_crossing.panels.empty())
		return;
	// a gesture under way: the change isn't done yet
	if (ImGui::GetIO().MouseDown[0] || m_gizmo_using)
		return;
	auto const roads{std::move(m_crossing.roads)};
	auto const tracks{std::move(m_crossing.tracks)};
	auto const panels{std::move(m_crossing.panels)};
	m_crossing.roads.clear();
	m_crossing.tracks.clear();
	m_crossing.panels.clear();
	// a change the user made, a step of the history after the scenery was opened
	if (m_history.empty() || m_history.back().serial < m_crossing.serial || m_history.back().serial <= m_crossing.armedserial)
		return;
	crossing_look look{*this, roads};
	look.gather(tracks, places_of(panels));
	if (look.empty())
		return;
	look.lay();
	look.tell();
}

namespace
{

// the window of a crossing, over the view near its top. true if what's in it is to be drawn; ImGui::End() goes after it either way
bool begin_crossing_window(bool &Open)
{
	auto const *viewport{ImGui::GetMainViewport()};
	ImGui::SetNextWindowPos(ImVec2(viewport->WorkPos.x + viewport->WorkSize.x * 0.5f, viewport->WorkPos.y + 120.0f), ImGuiCond_Appearing, ImVec2(0.5f, 0.0f));
	return ImGui::Begin(STR_C("Level crossing##crossingfix"), &Open, ImGuiWindowFlags_AlwaysAutoResize | ImGuiWindowFlags_NoCollapse);
}

} // namespace

// the windows of a crossing refused, or laid: one at a time
class editor_mode::crossing_window
{
  public:
	explicit crossing_window(editor_mode &Mode) : m_mode{Mode}, m_crossing{Mode.m_crossing} {}

	// a crossing refused for the break of the grade line at the heads of two tracks side by side, its two fixes
	void render_breaks()
	{
		// a copy: a fix applied takes the refusal away
		auto const entry{*m_crossing.breaks};
		if (gone(entry.road) || gone(entry.first) || gone(entry.second))
		{
			m_crossing.breaks.reset();
			return;
		}
		auto open{true};
		if (begin_crossing_window(open))
		{
			ImGui::PushTextWrapPos(ImGui::GetFontSize() * 34.0f);
			ImGui::TextUnformatted(format(STR_C("The grade line of the road breaks by %.1f%% at the heads of tracks %s and %s side by side, where it turns from the plane of the heads of the one onto the line to "
			                                    "the other; Dz.U. 2025 poz. 1105 annex 5 pt 3 allows 5%%, more only with an analysis of how the vehicles get over it. The road stays as it is."),
			                              entry.value * 100.0, entry.first->name().c_str(), entry.second->name().c_str())
			                           .c_str());
			render_level(entry);
			if (entry.share > 1e-3)
				render_lower(entry);
			ImGui::PopTextWrapPos();
		}
		ImGui::End();
		if (false == open)
			m_crossing.breaks.reset();
	}

	// a crossing laid: its panels offered
	void render_laid()
	{
		// another tool taken up: the offer goes with the crossing it was for
		if (m_crossing.laid->m_editorremoved || m_mode.route_active() || m_mode.m_lay.active)
		{
			m_crossing.laid = nullptr;
			return;
		}
		auto open{true};
		if (begin_crossing_window(open))
		{
			ImGui::RadioButton(STR_C("CBP: the concrete panels of PKP PLK, made of the drawings of Id-111"), &m_crossing.system, 0);
			ImGui::RadioButton(STR_C("The models of the game (przejazdy/plyty_przejazd_wew_2_seg, _zew_2_seg)"), &m_crossing.system, 1);
			if (ImGui::Button(STR_C("Lay the crossing panels (inner and outer, bent along the tracks)")))
			{
				auto const done{m_crossing.system == 0 ? m_mode.crossing_lay_panels(*m_crossing.laid, "cbp", {})
				                                       : m_mode.crossing_lay_panels(*m_crossing.laid, "przejazdy/plyty_przejazd_wew_2_seg", "przejazdy/plyty_przejazd_zew_2_seg")};
				m_mode.ui()->set_status(done, false);
				m_crossing.laid = nullptr;
			}
		}
		ImGui::End();
		if (false == open)
			m_crossing.laid = nullptr;
	}

	// a crossing refused for a cant ramp
	void render_ramp()
	{
		auto const &ramp{*m_crossing.ramp};
		if (gone(ramp.track) || gone(ramp.road))
		{
			m_crossing.ramp.reset();
			return;
		}
		auto open{true};
		if (begin_crossing_window(open))
		{
			ImGui::PushTextWrapPos(ImGui::GetFontSize() * 32.0f);
			ImGui::TextUnformatted(format(STR_C("Track %s changes its cant here, on a cant ramp; no level crossing is made on one (Dz.U. 2025 poz. 1105, § 31 ust. 3). The road stays as it is."),
			                              ramp.track->name().c_str())
			                           .c_str());
			ImGui::TextUnformatted(STR_C("Move the crossing off the cant ramp"));
			ImGui::TextDisabled("%s", format(STR_C("The ramp ends %.0f m back and %.0f m ahead along the track: the crossing is laid as the road gets past either end"), ramp.back, ramp.ahead).c_str());
			ImGui::PopTextWrapPos();
		}
		ImGui::End();
		if (false == open)
			m_crossing.ramp.reset();
	}

	// a crossing refused for the cant, its fix
	void render_cant()
	{
		auto const &fix{*m_crossing.fix};
		if (gone(fix.track) || gone(fix.road))
		{
			m_crossing.fix.reset();
			return;
		}
		auto open{true};
		if (begin_crossing_window(open))
		{
			ImGui::PushTextWrapPos(ImGui::GetFontSize() * 32.0f);
			ImGui::TextUnformatted(format(STR_C("Track %s has a cant of %.0f mm here; a level crossing allows at most %.0f mm (Dz.U. 2025 poz. 1105, § 31 ust. 4). The road stays as it is."),
			                              fix.track->name().c_str(), fix.cant, fix.allowed)
			                           .c_str());
			if (auto const label{fix.speed > 0.0 ? format(STR_C("Lower the cant of the track at the crossing to %.0f mm (%.0f km/h)"), fix.allowed, fix.speed)
			                                     : format(STR_C("Lower the cant of the track at the crossing to %.0f mm"), fix.allowed)};
			    ImGui::Button(label.c_str()))
				m_mode.ui()->set_status(m_mode.crossing_lower_cant(), false);
			ImGui::TextDisabled("%s", STR_C("Or move the road to where the cant of the track is lower: the crossing is laid as the road gets there"));
			ImGui::PopTextWrapPos();
		}
		ImGui::End();
		if (false == open)
			m_crossing.fix.reset();
	}

  private:
	static bool gone(auto const *Node)
	{
		return Node == nullptr || Node->m_editorremoved;
	}

	// the tracks levelled into one plane, or why they can't be
	void render_level(crossing_state::break_refusal const &Entry)
	{
		if (Entry.moved == nullptr)
		{
			ImGui::TextDisabled("%s", format(STR_C("The tracks can't be levelled into one plane: %s"), Entry.unlevelled.c_str()).c_str());
			return;
		}
		if (ImGui::Button(STR_C("Level the tracks into one plane")))
			m_mode.ui()->set_status(m_mode.crossing_level_tracks(), false);
		ImGui::TextDisabled("%s", format(STR_C("Track %s up by %.3f m by its grade line: level %.0f m either way of the crossing, ramps of %.0f m beyond; the road over both without a break (annex 5 pt 1)"),
		                                 Entry.moved->name().c_str(), Entry.raise, Entry.flat, Entry.ramp)
		                              .c_str());
	}

	// the cants of both tracks lowered
	void render_lower(crossing_state::break_refusal const &Entry)
	{
		if (auto const label{Entry.speed > 0.0 ? format(STR_C("Lower the cant at the crossing to %.0f mm (%.0f km/h)"), Entry.cant, Entry.speed)
		                                       : format(STR_C("Lower the cant at the crossing to %.0f mm"), Entry.cant)};
		    ImGui::Button(label.c_str()))
			m_mode.ui()->set_status(m_mode.crossing_lower_for_breaks(), false);
	}

	editor_mode &m_mode;
	crossing_state &m_crossing;
};

void editor_mode::render_crossing_fix()
{
	crossing_window window{*this};
	if (m_crossing.breaks.has_value())
		window.render_breaks();
	else if (false == m_crossing.fix.has_value() && false == m_crossing.ramp.has_value() && m_crossing.laid != nullptr)
		window.render_laid();
	else if (m_crossing.ramp.has_value())
		window.render_ramp();
	else if (m_crossing.fix.has_value())
		window.render_cant();
}

std::string editor_mode::crossing_lower_cant()
{
	if (false == m_crossing.fix.has_value())
		return {};
	auto const fix{*m_crossing.fix};
	m_crossing.fix.reset();
	m_crossing.fixed = fix.road;
	if (fix.track == nullptr || fix.track->m_editorremoved || fix.cant <= 0.0)
		return {};
	return crossing_scale_cants(std::array{fix.track}, fix.allowed / fix.cant, std::array{fix.speed}, fix.allowed);
}

namespace
{

bool canted(TTrack const &Track)
{
	return std::ranges::any_of(Track.m_paths, [](auto const &Path) { return std::abs(Path.rolls[0]) > 1e-4f || std::abs(Path.rolls[1]) > 1e-4f; });
}

// the curves some tracks lie in, with the speed each is to be limited to, -1 none
struct canted_curves
{
	std::vector<TTrack *> tracks;
	std::vector<double> speeds;

	bool holds(TTrack const *Track) const
	{
		return std::ranges::find(tracks, Track) != tracks.end();
	}
	void add(TTrack &Track, double const Speed)
	{
		tracks.push_back(&Track);
		speeds.push_back(Speed);
	}
	// the tracks joined to the one on that side as long as they're canted, the ramp at the end of the curve with them
	void add_beyond(TTrack const &Track, bool const Forward, double const Speed)
	{
		auto const *current{&Track};
		for (int guard = 0; guard < 500; ++guard)
		{
			auto *next{Forward ? current->trNext : current->trPrev};
			if (next == nullptr || next->m_editorremoved || next->eType != tt_Normal || false == canted(*next) || holds(next))
				break;
			add(*next, Speed);
			current = next;
		}
	}
};

// the roll, in degrees, which takes the share of the cant
float scaled_roll(float const Roll, double const Share)
{
	return static_cast<float>(glm::degrees(std::asin(std::sin(glm::radians(static_cast<double>(Roll))) * Share)));
}

} // namespace

std::string editor_mode::crossing_scale_cants(std::span<TTrack *const> const Tracks, double const Share, std::span<double const> const Speeds, double const Allowed)
{
	// the curve each track lies in: the tracks joined on either side as long as they're canted, the ramps at its ends with them
	canted_curves curves;
	for (std::size_t k = 0; k < Tracks.size(); ++k)
	{
		auto *first{Tracks[k]};
		if (first == nullptr || first->m_editorremoved || curves.holds(first))
			continue;
		auto const speed{k < Speeds.size() ? Speeds[k] : -1.0};
		curves.add(*first, speed);
		for (auto const forward : {false, true})
			curves.add_beyond(*first, forward, speed);
	}
	auto const &group{curves.tracks};
	if (group.empty())
		return {};
	if (std::string reason; false == tracks_editable(group, reason))
		return format(STR_C("The cant can't be lowered: %s"), STR(reason).c_str());
	std::vector<std::pair<TTrack *, editor_track::state>> states;
	for (auto *track : group)
		states.emplace_back(track, editor_track::capture(*track));
	// the cant scaled along the whole curve, its ramps included, so it goes on as smoothly as before
	auto slowest{-1.0};
	for (std::size_t i = 0; i < group.size(); ++i)
	{
		auto *track{group[i]};
		for (auto &path : track->m_paths)
			path.rolls = {scaled_roll(path.rolls[0], Share), scaled_roll(path.rolls[1], Share)};
		auto const speed{curves.speeds[i]};
		if (speed <= 0.0)
			continue;
		if (auto const current{editor_track::velocity(*track)}; current <= 0.0 || current > speed)
			editor_track::velocity(*track, speed);
		slowest = slowest < 0.0 ? speed : std::min(slowest, speed);
	}
	push_track_snapshot(std::move(states));
	editor_track::commit(group);
	auto const text{slowest > 0.0 ? format(STR_P("The cant of the curve lowered to %.0f mm over %d track, the speed limited to %.0f km/h; Ctrl+Z takes it back",
	                                             "The cant of the curve lowered to %.0f mm over %d tracks, the speed limited to %.0f km/h; Ctrl+Z takes it back", static_cast<long long>(group.size())),
	                                       Allowed, static_cast<int>(group.size()), slowest)
	                              : format(STR_P("The cant of the curve lowered to %.0f mm over %d track; Ctrl+Z takes it back", "The cant of the curve lowered to %.0f mm over %d tracks; Ctrl+Z takes it back",
	                                             static_cast<long long>(group.size())),
	                                       Allowed, static_cast<int>(group.size()))};
	WriteLog("Editor: " + text, logtype::generic);
	return text;
}

std::string editor_mode::crossing_lower_for_breaks()
{
	if (false == m_crossing.breaks.has_value())
		return {};
	auto const entry{*m_crossing.breaks};
	m_crossing.breaks.reset();
	m_crossing.fixed = entry.road;
	if (entry.share <= 1e-3 || entry.first == nullptr || entry.second == nullptr)
		return {};
	return crossing_scale_cants(std::array{entry.first, entry.second}, entry.share, std::array{entry.speed, entry.speed}, entry.cant);
}

std::string editor_mode::crossing_level_tracks()
{
	if (false == m_crossing.breaks.has_value())
		return {};
	auto const entry{*m_crossing.breaks};
	m_crossing.breaks.reset();
	m_crossing.fixed = entry.road;
	if (entry.moved == nullptr || entry.moved->m_editorremoved)
		return format(STR_C("The tracks can't be levelled into one plane: %s"), entry.unlevelled.c_str());
	level_change change;
	if (std::string why; false == plan_level(*entry.moved, entry.point, entry.raise, entry.flat, change, why))
		return format(STR_C("The tracks can't be levelled into one plane: %s"), why.c_str());
	std::vector<TTrack *> tracks;
	for (auto const &span : change.route.spans)
		tracks.push_back(span.track);
	if (std::string reason; false == tracks_editable(tracks, reason))
		return format(STR_C("The tracks can't be levelled into one plane: %s"), STR(reason).c_str());
	std::vector<std::pair<TTrack *, editor_track::state>> states;
	std::vector<TTrack *> created;
	auto const &samples{change.samples};
	editor_track::apply_profile(
	    change.route,
	    [&samples, &change](double const Chainage) {
		    double slope{0.0};
		    return editor_track::sampled_elevation(samples, Chainage) + change.at(Chainage, slope);
	    },
	    [&samples, &change](double const Chainage) {
		    double slope{0.0};
		    change.at(Chainage, slope);
		    return editor_track::sampled_grade(samples, Chainage) + slope;
	    },
	    change.breaks(), states, created);
	push_track_snapshot(std::move(states), std::move(created));
	auto const text{format(STR_C("Track %s brought up by %.3f m by its grade line, its heads in the plane of the heads of the track beside it: level %.0f m either way of the crossing, ramps of %.0f m at %.1f per mille with vertical curves of R %.0f m; Ctrl+Z takes it back"),
	                       entry.moved->name().c_str(), entry.raise, entry.flat, change.ramp, change.grade * 1000.0, change.radius)};
	WriteLog("Editor: " + text, logtype::generic);
	return text;
}

namespace
{

// the gauge the panels CBP are made for next to the one given, mm, 0 where there's none (Id-111 ch. 3)
int cbp_gauge(double const Gauge)
{
	if (Gauge >= 1.5)
		return 1520;
	return Gauge >= 1.4 ? 1435 : 0;
}

} // namespace

// the rows of crossing panels laid along the tracks a road crosses
class editor_mode::crossing_panel_rows
{
  public:
	crossing_panel_rows(editor_mode &Mode, road_node &Road, std::string const &Inner, std::string const &Outer)
	    : m_mode{Mode}, m_road{Road}, m_inner{Inner}, m_outer{Outer}, m_rails{editor_road::rails_under(Road)}, m_halfwidth{editor_road::outer_width(Road)}
	{
	}

	bool empty() const
	{
		return m_rails.empty();
	}

	bool cbp() const
	{
		return m_inner == "cbp";
	}

	void lay()
	{
		for (auto const &rail : m_rails)
			if (auto *track{track_of(rail)}; track != nullptr && false == rail.turnout && rail.path < static_cast<int>(track->m_paths.size()))
				lay_along(*track, rail);
	}

	// takes the rows away again, with why
	void take_away(std::string const &Reason)
	{
		for (auto *sweep : m_made)
		{
			sweep->hide();
			sweep->m_editorremoved = true;
		}
		m_made.clear();
		m_notes.push_back(Reason);
	}

	bool none_made() const
	{
		return m_made.empty();
	}

	// the rows laid, theirs who asks from now on
	std::vector<sweep_node *> take_made()
	{
		return std::exchange(m_made, {});
	}

	// what was found on the way, each after a semicolon
	std::string noted() const
	{
		std::string result;
		for (auto const &note : m_notes)
			result += "; " + note;
		return result;
	}

  private:
	// the road over a track: which way it goes there, zero if it isn't known, and how far along the track it reaches either way
	struct passage
	{
		glm::dvec2 road{0.0};
		double reach{0.0};
	};

	// a row of panels along a path: its model, from where to where and how far to the left of the axis it goes, and the part of it there
	struct row
	{
		std::string model;
		double from{0.0};
		double to{0.0};
		double lateral{0.0};
		int side{0};
	};

	// along the track as far as the road reaches over it at the angle it crosses
	passage passage_over(level_crossing::rail_track const &Rail) const
	{
		auto sine{1.0};
		passage result;
		if (auto const *piece{editor_road::nearest(Rail.point, 1.0)}; piece != nullptr)
		{
			if (auto const direction{geometry::plan_of(piece->definition().tangent(editor_road::nearest_parameter(piece->definition(), Rail.point)))}; glm::length(direction) > 1e-9)
			{
				sine = std::max(0.2, std::abs(glm::dot(glm::normalize(direction), Rail.right())));
				result.road = direction;
			}
		}
		result.reach = m_halfwidth / sine + 0.25;
		return result;
	}

	void lay_along(TTrack &Track, level_crossing::rail_track const &Rail)
	{
		auto const over{passage_over(Rail)};
		if (cbp())
		{
			lay_cbp(Track, Rail, over);
			return;
		}
		auto const length{track_rails::path_segment(Track, Rail.path).GetLength()};
		auto const from{std::max(0.0, Rail.distance - over.reach)};
		auto const to{std::min(length, Rail.distance + over.reach)};
		// the inner panel between the rails, its middle on the axis; the outer ones from the field side of each head outwards
		lay_row(Track, Rail.path, {m_inner, from, to, 0.0, 3});
		auto const outside{0.5 * Rail.gauge + Rail.head};
		lay_row(Track, Rail.path, {m_outer, from, to, outside, 1});
		lay_row(Track, Rail.path, {m_outer, from, to, -outside, 1});
	}

	// the panels CBP: the gauges they're made for, the curves they go on (Id-111 ch. 3)
	void lay_cbp(TTrack &Track, level_crossing::rail_track const &Rail, passage const &Over)
	{
		auto const gauge{cbp_gauge(Rail.gauge)};
		if (gauge == 0)
		{
			m_notes.push_back(format(STR_C("track %s: CBP is made for the gauges of 1435 and 1520 mm only"), Rail.name.c_str()));
			return;
		}
		if (auto const radius{curve_radius(Rail)}; radius > 0.0 && radius < crossing_panels::minimum_radius - 0.5)
		{
			m_notes.push_back(format(STR_C("track %s: no CBP on a curve of R %.0f m, it goes on straights and on curves of R 600 m and more (Id-111)"), Rail.name.c_str(), radius));
			return;
		}
		auto const height{crossing_panels::height_for(Track.rail_height())};
		// rows of 3 m panels as long as the road reaches over the track and more, centred on it: with room for the shift to the sleepers
		// and for the cut corners of the end panels, so the road ends on whole panels
		auto const count{std::clamp(static_cast<int>(std::ceil((2.0 * Over.reach + 2.0 * (0.5 * crossing_panels::sleeper_spacing + crossing_panels::corner_along)) / crossing_panels::length - 1e-6)), 2,
		                            crossing_panels::most)};
		auto const span{count * crossing_panels::length};
		// the joints over the sleepers: the sleepers half a spacing in from the start of the path, as the track lays them
		auto const spacing{Track.m_sleeper_enabled && Track.m_sleeper_frequency > 0.01f ? static_cast<double>(Track.m_sleeper_frequency) : crossing_panels::sleeper_spacing};
		if (std::abs(spacing - crossing_panels::sleeper_spacing) > 0.01)
			m_notes.push_back(format(STR_C("track %s: its sleepers are %.2f m apart, CBP lies on sleepers 0.60 m apart with the joints of the panels over them (Id-111): the joints are off the sleepers"),
			                         Rail.name.c_str(), spacing));
		auto from{Rail.distance - 0.5 * span};
		from = 0.5 * spacing + std::round((from - 0.5 * spacing) / spacing) * spacing;
		auto const to{from + span};
		lay_row(Track, Rail.path, {crossing_panels::name({crossing_panels::piece::inner_row, height, gauge, count}), from, to, 0.0, 3});
		auto const outside{0.5 * Rail.gauge + Rail.head + crossing_panels::outer_gap};
		// between two tracks the outer panels bent onto the line the road goes along from the one to the other
		for (auto const side : {1, -1})
		{
			crossing_panels::spec outer{crossing_panels::piece::outer_row, height, gauge, count};
			outer.slope = level_crossing::outer_slope(Rail, side, m_rails, Over.road, m_halfwidth);
			WriteLog(format("Editor: crossing panels %s along %s, %+d: %.4f", crossing_panels::name(outer).c_str(), Rail.name.c_str(), side, outer.slope));
			lay_row(Track, Rail.path, {crossing_panels::name(outer), from, to, side * outside, 1});
		}
	}

	void lay_row(TTrack &Track, int const Path, row const &Row)
	{
		sweep_node::state state;
		state.model = Row.model;
		state.bend = true;
		state.step = 0.0;
		state.from = Row.from;
		state.to = Row.to;
		state.lateral = Row.lateral;
		// the copies stand on the points of the track: the top of the panel goes up to the head as the paths of the track have it, and
		// the road over the crossing (0.18 m over the points; the profile of the rail may be lower, 0.172 m for 60E1, hanging from the head)
		state.height = gauge::rail_height;
		state.side_anchor = Row.side;
		// the top of the panel at the head of the rail. A panel CBP is made with its top at 0 at the head (an outer one bent rising or
		// falling from there), so its origin goes there; a model of the game by its highest point
		state.height_anchor = cbp() ? 0 : 2;
		state.tilt = true;
		state.pieces = {Track.m_paths[Path]};
		scene::node_data data;
		data.type = "sweep";
		data.range_max = -1.0;
		data.layer = m_road.layer();
		static int counter{0};
		do
		{
			++counter;
			data.name = std::format("crossing_panel_{}", counter);
		} while (simulation::Sweeps.find(data.name) != nullptr);
		auto *sweep{std::make_unique<sweep_node>(data).release()};
		sweep->define(state);
		sweep->mark_dirty();
		simulation::Sweeps.insert(sweep);
		scene::Layers.count(sweep->layer(), scene::layer_item::model);
		sweep->show();
		m_mode.sweeps_captured(Track);
		m_made.push_back(sweep);
	}

	editor_mode &m_mode;
	road_node &m_road;
	std::string const &m_inner; // the model of the inner panels, "cbp" for the panels CBP
	std::string const &m_outer;
	std::vector<level_crossing::rail_track> m_rails;
	double m_halfwidth{0.0}; // of the road
	std::vector<sweep_node *> m_made;
	std::vector<std::string> m_notes;
};

std::string editor_mode::crossing_lay_panels(road_node &Road, std::string const &Inner, std::string const &Outer)
{
	crossing_panel_rows rows{*this, Road, Inner, Outer};
	if (rows.empty())
		return STR("No rails cross the road");
	rows.lay();
	// the road has to be laid over the panels as they lie: where it can't be (its approaches past them too steep for a road this short),
	// they aren't laid
	if (std::string reason; false == rows.none_made() && false == editor_road::crossing_possible(Road, reason))
		rows.take_away(STR(reason));
	auto const made{rows.take_made()};
	auto const noted{rows.noted()};
	if (made.empty())
		return noted.empty() ? STR("No rails cross the road") : format(STR_C("No crossing panels laid%s"), noted.c_str());
	EditorSnapshot snap;
	snap.action = EditorSnapshot::Action::Other;
	snap.node_name = made.front()->name();
	snap.sweeps_toggled = made;
	trim_history();
	m_history.push_back(std::move(snap));
	g_redo.clear();
	// the road leaves its surface out under them: each piece of it
	editor_road::record record;
	for (auto *piece : editor_road::chain(Road))
		record.roads.emplace_back(piece, piece->definition());
	if (record.roads.empty())
		record.roads.emplace_back(&Road, Road.definition());
	crossings_changed(record);
	auto const text{(rows.cbp() ? format(STR_P("%zu row of the crossing panels CBP bent along the tracks: %s; Ctrl+Z takes them back",
	                                    "%zu rows of the crossing panels CBP bent along the tracks: %s; Ctrl+Z takes them back", static_cast<long long>(made.size())),
	                              made.size(), made.front()->definition().model.c_str())
	                       : format(STR_P("%zu crossing panel bent along the tracks: inner %s, outer %s; Ctrl+Z takes them back",
	                                      "%zu crossing panels bent along the tracks: inner %s, outer %s; Ctrl+Z takes them back", static_cast<long long>(made.size())),
	                                made.size(), Inner.c_str(), Outer.c_str())) +
	                noted};
	WriteLog("Editor: " + text, logtype::generic);
	return text;
}

std::string editor_mode::crossing_summary(level_crossing::design_result const &Result) const
{
	auto text{format(STR_P("Level crossing: the surface at the rail heads, %d track", "Level crossing: the surface at the rail heads, %d tracks", Result.tracks), Result.tracks)};
	if (Result.cant >= 0.5)
	{
		if (Result.cant - Result.cant_low >= 0.5)
			text += format(STR_C(", cant %.0f-%.0f mm"), Result.cant_low, Result.cant);
		else
			text += format(STR_C(", cant %.0f mm"), Result.cant);
	}
	if (Result.panels > 0)
		text += format(STR_P(", %d crossing panel on top", ", %d crossing panels on top", Result.panels), Result.panels);
	if (Result.steep_cross)
		text += " · " + format(STR_C("the road over the crossing at %.1f%%, over the %.0f%% of annex 5 Dz.U. 2025 poz. 1105"), Result.cross_slope * 100.0,
		                       (Result.tracks > 0 && false == Result.crossed_tracks.empty() && Result.crossed_tracks.front().gauge < 1.3 ? level_crossing::narrow_cross_slope_limit : level_crossing::cross_slope_limit) * 100.0);
	if (Result.steep_approach)
		text += " · " + format(STR_C("an approach of %.1f%% within 20 m of the rails, over the 3%% of annex 5 Dz.U. 2025 poz. 1105"), Result.steepest * 100.0);
	if (Result.angle < 60.0)
		text += " · " + format(STR_C("crossed at %.0f degrees: § 28 ust. 1 Dz.U. 2025 poz. 1105 allows 60-120 for a crossing of category D, 45-135 for the others"), Result.angle);
	if (Result.mismatch > 0.002)
		text += " · " + format(STR_C("the heads of tracks this close along the road are off the plane they share by up to %.0f mm"), Result.mismatch * 1000.0);
	if (Result.largest_break > 0.0005)
		text += " · " + format(STR_C("the grade line breaks by %.1f%% at the heads of the tracks side by side: allowed up to 5%% in difficult conditions only (Dz.U. 2025 poz. 1105, annex 5 pt 3); with their heads in one plane it wouldn't break (pt 1)"),
		                       Result.largest_break * 100.0);
	return text;
}

// roadlay <x0> <z0> <x1> <z1> <height> [lanes each way] [lane width]   a straight road laid as the road tool lays one, one step
// expect roadsurface <x> <z> <height> <tolerance>   the surface of the road at the point of the plan, the roll counted in
// expect railhead <track> <right|left> <distance> <tolerance>   the surface of the road over the head of the rail of the track where the road
//                                      crosses it, against the top of the head, at the middle of the head
// expect crossing <holds|lacks> <text>   what the last crossing laid told
// expect roadgaps <x> <z> <0|1>        the surface of the road at the point is cut away (a gap along a rail) or not
// expect roadpieces <count>            the pieces of the roads in the scenery
// expect roadlength <length> <tolerance>   the pieces of the roads in the scenery together, straight from end to end of each in the plan
// expect crossingrefused <0|1> [cant|ramp|break]   a crossing was refused for the cant of a track, its fix offered, for a cant ramp, or
//                                      for the break of the grade line at the heads of two tracks side by side, its two fixes offered
// expect roadcovered <x> <z> <0|1>     the surface of the road at the point is left out under a crossing panel or not
// expect cbprows <count> [model]       the rows of the panels CBP laid along the tracks, all of them or the ones of the model named
// crossingfix [level|lower]            the fix of the crossing refused for the cant applied, as its button applies it; level: the tracks
//                                      levelled into one plane, lower: their cants lowered, for a crossing refused for the break
// crossinglaypanels <x> <z> [cbp | <inner> <outer>]   the crossing panels laid on the crossing of the road at the point, bent along
//                                      the tracks: the panels CBP made of their drawings, or the models named
// crossingholes <x> <z> [file]         the crossing of the road at the point checked for what shows through it, as built: rays straight
//                                      down every 2 cm over the road 32 m around, beside each edge of its surface, at slants over the
//                                      panels and rails, down each flangeway (road_crossing::check); the triangles and what's found
//                                      written to the file, for the map of it
// expect crossingholes <count>         what the last check found
// crossingprobe                        logs the pieces of the roads, their heights, rolls and gaps
// crossingpanels                       logs the crossing panels of the scenery, their outlines and tops
// roadlanes <0|1>                      the lanes of the roads drawn over the view, or not
// nodebank <0|1>                       the window of the node bank open, or closed
// workarea <surroundings|tracks|roads|terrain>   the field of work chosen
editor_mode::selftest_result editor_mode::selftest_crossing(std::string const &command, std::istringstream &words)
{
	using enum editor_selftest_result;
	if (selftest_crossing_command(command, words))
		return handled;
	if (command != "expect")
		return unhandled;
	auto const start{words.tellg()};
	std::string what;
	words >> what;
	if (selftest_crossing_expected(what, words))
		return handled;
	words.clear();
	words.seekg(start);
	return unhandled;
}

namespace
{

// the place in the plan the next two words give, x and z
glm::dvec2 point_of(std::istringstream &Words)
{
	glm::dvec2 place{0.0};
	Words >> place.x >> place.y;
	return place;
}

// the lowest and the highest corner of the square around the outline
std::pair<glm::dvec2, glm::dvec2> extent_of(std::vector<glm::dvec2> const &Outline)
{
	glm::dvec2 low{1e9};
	glm::dvec2 high{-1e9};
	for (auto const &corner : Outline)
	{
		low = glm::min(low, corner);
		high = glm::max(high, corner);
	}
	return {low, high};
}

// the pieces of the roads which are in the scenery, the ones the editor took away left out
std::vector<road_node *> roads_laid()
{
	std::vector<road_node *> roads;
	for (auto *road : simulation::Roads.sequence())
		if (road != nullptr && false == road->m_editorremoved)
			roads.push_back(road);
	return roads;
}

// a crossing as it's built, 32 m around the place, and what road_crossing::check() finds in it
class crossing_check
{
  public:
	using triangle = std::array<glm::dvec3, 3>;

	crossing_check(glm::dvec2 const &Place, std::vector<level_crossing::rail_track> Tracks) : m_place{Place}, m_low{Place - 32.0}, m_high{Place + 32.0}
	{
		m_built.tracks = std::move(Tracks);
		take_roads();
		take_panels();
		take_rails();
		m_defects = road_crossing::check(m_built, m_low, m_high, 0.02, 100000, &m_cracks);
	}
	int defects() const
	{
		return static_cast<int>(m_defects.size());
	}

	void tell() const
	{
		std::map<std::string, int, std::less<>> kinds;
		for (auto const &entry : m_defects)
			++kinds[entry.kind];
		std::string summary;
		for (auto const &[kind, count] : kinds)
			summary += std::format(" {} {}", kind, count);
		WriteLog(format("SELFTEST crossingholes %.1f %.1f: %zu defects%s; %zu rays through cracks under %.2f mm; %zu triangles of the road, %zu of the panels, %zu of the rails, %zu tracks", m_place.x,
		                m_place.y, m_defects.size(), summary.c_str(), m_cracks, road_crossing::crack_width * 1000.0, m_built.road.size(), m_built.panels.size(), m_built.rails.size(), m_built.tracks.size()));
		for (auto const &entry : m_defects | std::views::take(40))
			WriteLog(format("SELFTEST crossingholes defect %s at %.3f %.3f %.3f", entry.kind.c_str(), entry.point.x, entry.point.y, entry.point.z));
	}
	// the triangles and what's found, for the map of the crossing
	void write(std::filesystem::path const &File) const
	{
		std::ofstream out{File};
		out.precision(12);
		out << "low," << m_low.x << ',' << m_low.y << ",high," << m_high.x << ',' << m_high.y << '\n';
		for (std::size_t i = 0; i < m_built.road.size(); ++i)
		{
			write(out, "road", m_built.road[i]);
			out << ',' << (i < m_pieces.size() ? m_pieces[i] : std::string{}) << '\n';
		}
		for (auto const &panel : m_built.panels)
		{
			write(out, "panel", panel);
			out << '\n';
		}
		for (auto const &rail : m_built.rails)
		{
			write(out, "rail", rail);
			out << '\n';
		}
		for (auto const &entry : m_defects)
			out << "D," << entry.kind << ',' << entry.point.x << ',' << entry.point.z << ',' << entry.point.y << '\n';
	}

  private:
	// the stretch between the points lies past the area checked
	bool far_off(glm::dvec3 const &A, glm::dvec3 const &B) const
	{
		return std::max(A.x, B.x) < m_low.x - 10.0 || std::min(A.x, B.x) > m_high.x + 10.0 || std::max(A.z, B.z) < m_low.y - 10.0 || std::min(A.z, B.z) > m_high.y + 10.0;
	}
	// the pieces of the roads around, their sides, their grooves and the strips beside the rails
	void take_roads()
	{
		for (auto *piece : roads_laid())
		{
			auto const &axis{piece->definition().axis};
			if (far_off(axis.points[segment_data::point::start], axis.points[segment_data::point::end]))
				continue;
			m_built.footprint.emplace_back(axis, editor_road::outer_width(*piece));
			take(piece->create_shapes(), m_built.road);
			// which piece each triangle of the road comes from, for the map
			m_pieces.resize(m_built.road.size(), piece->name());
		}
	}
	// the panels laid along the tracks
	void take_panels()
	{
		for (auto *sweep : simulation::Sweeps.sequence())
		{
			if (sweep == nullptr || sweep->m_editorremoved)
				continue;
			auto name{sweep->definition().model};
			std::ranges::transform(name, name.begin(), [](unsigned char const C) { return static_cast<char>(std::tolower(C)); });
			if (name.starts_with("@cbp/") || name.find("przejazd") != std::string::npos)
				take(sweep->create_shapes(), m_built.panels);
		}
	}
	// the heads of the rails
	void take_rails()
	{
		for (auto const &rail : m_built.tracks)
			for (auto const &head : road_crossing::rail_heads(rail, -25.0, 25.0))
				m_built.rails.push_back(head);
	}
	bool inside(triangle const &Triangle) const
	{
		return std::ranges::any_of(Triangle, [this](glm::dvec3 const &Corner) { return Corner.x >= m_low.x - 5.0 && Corner.x <= m_high.x + 5.0 && Corner.z >= m_low.y - 5.0 && Corner.z <= m_high.y + 5.0; });
	}
	// the triangles of the shapes near the place
	void take(std::vector<scene::shape_node> const &Shapes, std::vector<triangle> &Into) const
	{
		for (auto const &shape : Shapes)
		{
			auto const &vertices{shape.data().vertices};
			for (std::size_t i = 0; i + 2 < vertices.size(); i += 3)
				if (triangle const corners{vertices[i].position, vertices[i + 1].position, vertices[i + 2].position}; inside(corners))
					Into.push_back(corners);
		}
	}
	static void write(std::ostream &Out, char const *Kind, triangle const &Triangle)
	{
		Out << "T," << Kind;
		for (auto const &corner : Triangle)
			Out << ',' << corner.x << ',' << corner.z;
		for (auto const &corner : Triangle)
			Out << ',' << corner.y;
	}

	glm::dvec2 m_place;
	glm::dvec2 m_low;
	glm::dvec2 m_high;
	road_crossing::built_crossing m_built;
	std::vector<std::string> m_pieces;
	std::vector<road_crossing::defect> m_defects;
	std::size_t m_cracks{0};
};

} // namespace

// the commands of the self-tests of the crossings and what they may expect, a function each; the words after the name of the command
struct editor_mode::crossing_selftest
{
	template <typename mode_type> using entry = std::pair<std::string_view, void (*)(mode_type &, std::istringstream &)>;
	// one which works with the tools of the editor, and one which only reads them
	using work = entry<editor_mode>;
	using look = entry<editor_mode const>;

	// the one of the name done, false where there's none
	template <typename mode_type, std::size_t entry_count>
	static bool done(std::array<entry<mode_type>, entry_count> const &Entries, std::string_view const Name, std::type_identity_t<mode_type> &Mode, std::istringstream &Words)
	{
		auto const found{std::ranges::find(Entries, Name, &entry<mode_type>::first)};
		if (found == Entries.end())
			return false;
		found->second(Mode, Words);
		return true;
	}

	static void lay_road(editor_mode &Mode, std::istringstream &Words)
	{
		auto const from{point_of(Words)};
		auto const to{point_of(Words)};
		double height{0.0};
		int lanes{1};
		float width{3.5f};
		Words >> height;
		if (Words >> lanes)
			Words >> width;
		road_node::state state;
		state.forward = std::max(1, lanes);
		state.backward = state.forward;
		state.lanewidth = width;
		state.axis.points[segment_data::point::start] = {from.x, height, from.y};
		state.axis.points[segment_data::point::end] = {to.x, height, to.y};
		state.normalize();
		std::vector<road_node::state> states;
		for (auto const &piece : editor_road::refine({state.axis}, 50.0))
		{
			auto entry{state};
			entry.axis = piece;
			states.push_back(entry);
		}
		editor_road::record record;
		record.roads_created = editor_road::create(states);
		WriteLog(format("SELFTEST roadlay: %zu pieces from %.1f %.1f to %.1f %.1f at %.2f m", record.roads_created.size(), from.x, from.y, to.x, to.y, height));
		Mode.push_road_snapshot(std::move(record));
	}
	static void probe(editor_mode const &, std::istringstream &)
	{
		for (auto *road : simulation::Roads.sequence())
		{
			if (road == nullptr || road->m_editorremoved)
				continue;
			auto const &state{road->definition()};
			WriteLog(format("SELFTEST crossingprobe %s: %.3f %.3f %.3f -> %.3f %.3f %.3f, rolls %.3f %.3f, gaps %zu, covers %zu", road->name().c_str(), state.axis.points[0].x, state.axis.points[0].y,
			                state.axis.points[0].z, state.axis.points[3].x, state.axis.points[3].y, state.axis.points[3].z, state.axis.rolls[0], state.axis.rolls[1], road->gaps().size(),
			                road->covers().size()));
		}
	}
	static void lay_panels(editor_mode &Mode, std::istringstream &Words)
	{
		// the panels laid on the crossing of the road at the point, as its button lays them
		auto const place{point_of(Words)};
		std::string inner{"cbp"};
		std::string outer;
		if (std::string model; Words >> model)
		{
			inner = model;
			if (Words >> model)
				outer = model;
		}
		auto *road{editor_road::nearest({place.x, 0.0, place.y}, 0.0)};
		auto const done{road != nullptr ? Mode.crossing_lay_panels(*road, inner, outer) : std::string{"no road there"}};
		// as the button does: the offer of the panels taken
		Mode.m_crossing.laid = nullptr;
		WriteLog("SELFTEST crossinglaypanels: " + done);
	}
	static void report(editor_mode const &, std::istringstream &Words)
	{
		// crossingreport <x> <z>   what the piece of the road nearest the point makes of the crossing: the tracks under it and around it,
		// whether it follows the surface of the crossing, the tracks it cuts along
		if (auto const place{point_of(Words)}; auto *road{editor_road::nearest({place.x, 0.0, place.y}, 0.0)})
		{
			WriteLog("SELFTEST crossingreport " + road->crossing_report());
			// and the tracks as the editor laid the road over them
			for (auto const &rail : editor_road::rails_under(*road))
				WriteLog(format("SELFTEST crossingreport   laid over %s@%.9f,%.9f,%.9f grade %.9f roll %.9f along %.9f,%.9f distance %.6f", rail.name.c_str(), rail.point.x, rail.point.y, rail.point.z,
				                rail.grade, rail.roll, rail.along.x, rail.along.y, rail.distance));
			auto const &axis{road->definition().axis};
			WriteLog(format("SELFTEST crossingreport   axis %.6f,%.6f,%.6f -> %.6f,%.6f,%.6f rolls %.6f %.6f", axis.points[0].x, axis.points[0].y, axis.points[0].z, axis.points[3].x, axis.points[3].y,
			                axis.points[3].z, axis.rolls[0], axis.rolls[1]));
		}
	}
	static void tell_covers(editor_mode const &, std::istringstream &Words)
	{
		// crossingcovers <x> <z>   the panels around the piece of the road at the point and whether it leaves its surface out under each
		auto const place{point_of(Words)};
		auto const *road{editor_road::nearest({place.x, 0.0, place.y}, 0.0)};
		if (road == nullptr)
			return;
		auto const &axis{road->definition().axis};
		auto const reach{editor_road::outer_width(*road)};
		auto const &a{axis.points[segment_data::point::start]};
		auto const &b{axis.points[segment_data::point::end]};
		auto const panels{crossing_panels_near(glm::min(glm::dvec2{a.x, a.z}, glm::dvec2{b.x, b.z}) - glm::dvec2{reach + 12.0}, glm::max(glm::dvec2{a.x, a.z}, glm::dvec2{b.x, b.z}) + glm::dvec2{reach + 12.0})};
		for (auto const &panel : panels)
		{
			auto const [low, high]{extent_of(panel.outline)};
			glm::dvec2 middle{0.0};
			for (auto const &corner : panel.outline)
				middle += corner;
			middle /= static_cast<double>(std::max<std::size_t>(1, panel.outline.size()));
			double height{0.0};
			auto const on{road_crossing::surface_at(axis, reach, middle, height)};
			auto const covered{false == road_crossing::covers(axis, reach, {panel}).empty()};
			WriteLog(format("SELFTEST crossingcovers %s: panel x %.3f..%.3f z %.3f..%.3f top %.3f, %zu faces, the middle %s at %.3f, covered %d", road->name().c_str(), low.x, high.x, low.y, high.y,
			                panel.top, panel.faces.size(), on ? "on the piece" : "off it", height, covered ? 1 : 0));
		}
	}
	static void show_nodebank(editor_mode const &Mode, std::istringstream &Words)
	{
		// the window of the node bank open or closed, as its item of the menu of the windows does
		int open{1};
		Words >> open;
		Mode.ui()->nodebank().is_open = open != 0;
	}
	static void find_holes(editor_mode &Mode, std::istringstream &Words)
	{
		auto const place{point_of(Words)};
		std::string file;
		Words >> file;
		Mode.m_crossing.defects = -1;
		auto *road{editor_road::nearest({place.x, 0.0, place.y}, 0.0)};
		if (road == nullptr)
		{
			WriteLog("SELFTEST crossingholes: no road there");
			return;
		}
		crossing_check const found{place, editor_road::rails_under(*road)};
		Mode.m_crossing.defects = found.defects();
		found.tell();
		if (false == file.empty())
			found.write(file);
	}
	static void fix(editor_mode &Mode, std::istringstream &Words)
	{
		// the fix of a crossing refused for the cant, as its button applies it; level, lower: the fixes of one refused for the break of
		// the grade line at the heads of two tracks side by side
		std::string which;
		Words >> which;
		std::string done;
		if (which == "level")
			done = Mode.crossing_level_tracks();
		else if (which == "lower")
			done = Mode.crossing_lower_for_breaks();
		else
			done = Mode.crossing_lower_cant();
		WriteLog("SELFTEST crossingfix: " + (done.empty() ? std::string{"nothing to fix"} : done));
		if (false == done.empty())
			Mode.ui()->set_status(done, false);
	}
	static void choose_area(editor_mode &Mode, std::istringstream &Words)
	{
		// the field of work, as the row of the fields over the toolbar chooses it
		std::string name;
		Words >> name;
		using enum work_area;
		auto area{surroundings};
		if (name == "tracks")
			area = tracks;
		else if (name == "roads")
			area = roads;
		else if (name == "terrain")
			area = terrain;
		Mode.choose_work_area(area);
	}
	static void show_lanes(editor_mode &Mode, std::istringstream &Words)
	{
		// the lanes of the roads drawn over the view, or not (the button of the road tool)
		int shown{1};
		Words >> shown;
		if (Mode.roadTool->LanesShown() != (shown != 0))
			Mode.roadTool->ToggleLanes();
	}
	static void tell_panels(editor_mode const &, std::istringstream &)
	{
		// 100 km around: the region on the plane goes through every section of the square
		for (auto const &panel : editor_road::crossing_panels(glm::dvec2{-1e5}, glm::dvec2{1e5}))
		{
			auto const [low, high]{extent_of(panel.outline)};
			WriteLog(format("SELFTEST crossingpanel: %zu corners, x %.3f..%.3f, z %.3f..%.3f, top %.3f", panel.outline.size(), low.x, high.x, low.y, high.y, panel.top));
		}
	}
	static void expect_surface(editor_mode const &, std::istringstream &Words)
	{
		auto const place{point_of(Words)};
		double height{0.0};
		double tolerance{0.001};
		Words >> height >> tolerance;
		double got{0.0};
		auto const found{road_surface_height({place.x, 0.0, place.y}, got)};
		crossing_expectation(found && std::abs(got - height) <= tolerance, format("roadsurface %.2f %.2f", place.x, place.y), found ? format("%.4f", got) : std::string{"no road"}, format("%.4f +- %.4f", height, tolerance));
	}
	static void expect_railhead(editor_mode const &, std::istringstream &Words)
	{
		std::string name;
		std::string side;
		double distance{0.0};
		double tolerance{0.001};
		Words >> name >> side >> distance >> tolerance;
		auto const *track{simulation::Paths.find(name)};
		if (track == nullptr)
		{
			crossing_expectation(false, "railhead " + name, "no track", "a track");
			return;
		}
		auto rail{level_crossing::track_at(*track->CurrentSegment(), distance)};
		rail.gauge = std::abs(track->fTrackWidth);
		rail.head = track->rail_dimensions().head;
		auto const sign{side == "left" ? -1 : 1};
		auto const head{level_crossing::head_top(rail, sign, 0.0, 0.5 * rail.head)};
		double got{0.0};
		auto const found{road_surface_height(head, got)};
		// the surface goes through the heads
		auto const wanted{head.y};
		crossing_expectation(found && std::abs(got - wanted) <= tolerance, format("railhead %s %s %.1f", name.c_str(), side.c_str(), distance), found ? format("%.4f", got) : std::string{"no road"},
		                     format("%.4f +- %.4f", wanted, tolerance));
	}
	static void expect_outcome(editor_mode const &Mode, std::istringstream &Words)
	{
		std::string mode;
		std::string text;
		Words >> mode;
		std::getline(Words, text);
		text.erase(0, text.find_first_not_of(' '));
		auto const holds{Mode.m_crossing.last.find(text) != std::string::npos};
		crossing_expectation(holds != (mode == "lacks"), "crossing " + mode + " " + text, Mode.m_crossing.last, text);
	}
	static void expect_refusal(editor_mode const &Mode, std::istringstream &Words)
	{
		int wanted{0};
		std::string kind{"cant"};
		Words >> wanted >> kind;
		auto refused{Mode.m_crossing.fix.has_value()};
		if (kind == "ramp")
			refused = Mode.m_crossing.ramp.has_value();
		else if (kind == "break")
			refused = Mode.m_crossing.breaks.has_value();
		crossing_expectation(refused == (wanted != 0), "crossingrefused " + kind, refused ? "1" : "0", std::to_string(wanted));
	}
	static void expect_holes(editor_mode const &Mode, std::istringstream &Words)
	{
		int wanted{0};
		Words >> wanted;
		crossing_expectation(Mode.m_crossing.defects == wanted, "crossingholes", std::to_string(Mode.m_crossing.defects), std::to_string(wanted));
	}
	static void expect_cover(editor_mode const &, std::istringstream &Words)
	{
		auto const place{point_of(Words)};
		int wanted{0};
		Words >> wanted;
		auto inside{false};
		for (auto const *road : roads_laid())
			inside |= std::ranges::any_of(road->covers(), [&place](auto const &Cover) { return level_crossing::touches(Cover, place, place); });
		crossing_expectation(inside == (wanted != 0), format("roadcovered %.3f %.3f", place.x, place.y), inside ? "1" : "0", std::to_string(wanted));
	}
	static void expect_cbp_rows(editor_mode const &, std::istringstream &Words)
	{
		int wanted{0};
		std::string model;
		Words >> wanted >> model;
		int count{0};
		for (auto const *sweep : simulation::Sweeps.sequence())
			if (sweep != nullptr && false == sweep->m_editorremoved && sweep->definition().model.starts_with("@cbp/") && (model.empty() || sweep->definition().model == model))
				++count;
		crossing_expectation(count == wanted, "cbprows " + model, std::to_string(count), std::to_string(wanted));
	}
	static void expect_pieces(editor_mode const &, std::istringstream &Words)
	{
		int wanted{0};
		Words >> wanted;
		auto const count{static_cast<int>(roads_laid().size())};
		crossing_expectation(count == wanted, "roadpieces", std::to_string(count), std::to_string(wanted));
	}
	static void expect_length(editor_mode const &, std::istringstream &Words)
	{
		double wanted{0.0};
		double tolerance{0.0};
		Words >> wanted >> tolerance;
		double length{0.0};
		for (auto const *road : roads_laid())
		{
			auto const &points{road->definition().axis.points};
			length += geometry::plan_distance(points[segment_data::point::start], points[segment_data::point::end]);
		}
		crossing_expectation(std::abs(length - wanted) <= tolerance, "roadlength", format("%.2f", length), format("%.2f within %.2f", wanted, tolerance));
	}
	static void expect_gap(editor_mode const &, std::istringstream &Words)
	{
		auto const place{point_of(Words)};
		int wanted{0};
		Words >> wanted;
		auto const *road{editor_road::nearest({place.x, 0.0, place.y}, 0.0)};
		auto const inside{road != nullptr && std::ranges::any_of(road->gaps(), [&place](auto const &Gap) { return level_crossing::touches(Gap, place, place); })};
		crossing_expectation(inside == (wanted != 0), format("roadgaps %.3f %.3f", place.x, place.y), inside ? "1" : "0", std::to_string(wanted));
	}
};

// the command of the crossings done; false: none of them
bool editor_mode::selftest_crossing_command(std::string_view const Command, std::istringstream &Words)
{
	static constexpr std::array<crossing_selftest::work, 6> commands{{
		{"roadlay", &crossing_selftest::lay_road},
		{"crossinglaypanels", &crossing_selftest::lay_panels},
		{"crossingholes", &crossing_selftest::find_holes},
		{"crossingfix", &crossing_selftest::fix},
		{"workarea", &crossing_selftest::choose_area},
		{"roadlanes", &crossing_selftest::show_lanes},
	}};
	static constexpr std::array<crossing_selftest::look, 5> looks{{
		{"crossingprobe", &crossing_selftest::probe},
		{"crossingreport", &crossing_selftest::report},
		{"crossingcovers", &crossing_selftest::tell_covers},
		{"nodebank", &crossing_selftest::show_nodebank},
		{"crossingpanels", &crossing_selftest::tell_panels},
	}};
	return crossing_selftest::done(commands, Command, *this, Words) || crossing_selftest::done(looks, Command, *this, Words);
}

// the expectation of the crossings checked; false: none of them
bool editor_mode::selftest_crossing_expected(std::string_view const What, std::istringstream &Words) const
{
	static constexpr std::array<crossing_selftest::look, 10> expected{{
		{"roadsurface", &crossing_selftest::expect_surface},
		{"railhead", &crossing_selftest::expect_railhead},
		{"crossing", &crossing_selftest::expect_outcome},
		{"crossingrefused", &crossing_selftest::expect_refusal},
		{"crossingholes", &crossing_selftest::expect_holes},
		{"roadcovered", &crossing_selftest::expect_cover},
		{"cbprows", &crossing_selftest::expect_cbp_rows},
		{"roadpieces", &crossing_selftest::expect_pieces},
		{"roadlength", &crossing_selftest::expect_length},
		{"roadgaps", &crossing_selftest::expect_gap},
	}};
	return crossing_selftest::done(expected, What, *this, Words);
}
