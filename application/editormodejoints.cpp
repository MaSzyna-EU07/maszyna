/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "application/editormodejoints.h"
#include "editor/editorNmt.hpp"
#include "application/editormodeshared.h"
#include "application/editorprojection.h"
#include "application/uistyle.h"
#include "editor/editorFormat.hpp"
#include "editor/editorGeometry.hpp"
#include "editor/editorProfile.hpp"

#include "scene/scene.h"
#include "scene/scenelayers.h"
#include "simulation/simulation.h"
#include "utilities/Logs.h"
#include "world/Track.h"

#include "imgui/imgui.h"
#include "utilities/translation.h"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <map>
#include <set>
#include <tuple>
#include <array>

namespace
{

using geometry::grade_of;
using geometry::plan_of;

double const kLinked{0.02}; // m, ends this close are joined by the simulation
double const kOverlayRange{3000.0};
double const kGauge{1.5}; // m between the rails, for the cant
int const kRailCategory{1};
double const kModelStep{5.0}; // m between the places of the tracks compared with the terrain model
std::size_t const kModelRun{200}; // places of a path whose model is asked for at once
double const kModelPoll{0.25}; // s between the looks whether the model is in
double const kUnfitted{30.0}; // m; a scenery whose tracks lie this far from the model as a whole isn't fitted to it
// a track over the model by more than the depth goes on a bridge or a viaduct the model leaves out where the model falls away by
// the abutments, steeper than the banks, within the reach along the track both ways; as the grade lines fitted to the model
// tell them. By the abutments the track is over the model by less
double const kBridgeDepth{1.0}; // m
double const kAbutment{100.0}; // per mille
double const kBridgeReach{200.0}; // m

using kind = joints_tool::joint_issue::kind;

bool rail(TTrack const &Track)
{
	return (Track.iCategoryFlag & 15) == kRailCategory && false == Track.m_editorremoved && editor_track::is_supported(Track);
}

bool at_start(editor_track::point_ref const &Point)
{
	return Point.kind == editor_track::point_kind::start;
}

// direction of the path at its end, into the path
glm::dvec3 into(TTrack const &Track, editor_track::point_ref const &Point)
{
	auto const &path{Track.m_paths[Point.path]};
	bool const start{at_start(Point)};
	auto const &point{path.points[start ? segment_data::point::start : segment_data::point::end]};
	auto const &control{path.points[start ? segment_data::point::control1 : segment_data::point::control2]};
	auto const &opposite{path.points[start ? segment_data::point::end : segment_data::point::start]};
	glm::dvec3 const direction{control != glm::dvec3{} ? control : opposite - point};
	return glm::length(direction) > 1e-9 ? glm::normalize(direction) : glm::dvec3{0.0, 0.0, 1.0};
}

// roll of the path at its end, for the travel into the path, in degrees
double roll_into(TTrack const &Track, editor_track::point_ref const &Point)
{
	auto const &path{Track.m_paths[Point.path]};
	return at_start(Point) ? path.rolls[0] : -path.rolls[1];
}

double plan_angle(glm::dvec3 const &A, glm::dvec3 const &B)
{
	auto const a{plan_of(A)};
	auto const b{plan_of(B)};
	if (glm::length(a) < 1e-9 || glm::length(b) < 1e-9)
		return 0.0;
	return glm::degrees(std::acos(std::clamp(glm::dot(glm::normalize(a), glm::normalize(b)), -1.0, 1.0)));
}

std::tuple<TTrack const *, int, int> key_of(TTrack const *Track, editor_track::point_ref const &Point)
{
	return {Track, Point.path, static_cast<int>(Point.kind)};
}

char const *kind_name(kind const Kind)
{
	using enum joints_tool::joint_issue::kind;
	switch (Kind)
	{
	case gap: return "gap";
	case step: return "step";
	case kink: return "kink";
	case cant: return "cant jump";
	case grade: return "grade break";
	case model: return "off the terrain model";
	default: return "free end";
	}
}

std::string value_text(joints_tool::joint_issue const &Issue)
{
	using enum joints_tool::joint_issue::kind;
	switch (Issue.type)
	{
	case gap: return format("%.3f m", Issue.value);
	case step: return format("%.1f mm", Issue.value * 1000.0);
	case kink: return format("%.3f\xc2\xb0", Issue.value);
	case cant: return format("%.1f mm", Issue.value);
	case grade: return format("%.1f \xe2\x80\xb0", Issue.value);
	case model: return format("%+.2f m", Issue.value);
	default: return "-";
	}
}

ImU32 kind_colour(kind const Kind)
{
	using enum joints_tool::joint_issue::kind;
	switch (Kind)
	{
	case gap: return IM_COL32(255, 70, 60, 235);
	case step: return IM_COL32(255, 140, 50, 230);
	case kink: return IM_COL32(255, 190, 60, 225);
	case cant: return IM_COL32(200, 120, 255, 225);
	case grade: return IM_COL32(90, 200, 255, 220);
	case model: return IM_COL32(70, 200, 190, 235);
	default: return IM_COL32(200, 200, 200, 200);
	}
}

std::string label_of(TTrack const *Track)
{
	return Track == nullptr ? std::string{"-"} : ::name_of(*Track);
}

} // namespace

void joints_tool::joints_start()
{
	auto &state{m_joints};
	state.queue.clear();
	state.next = 0;
	state.issues.clear();
	state.selected = -1;
	state.status.clear();
	m_reported.clear();
	glm::dvec3 const camera{Global.pCamera.Pos};
	for (auto *track : simulation::Paths.sequence())
	{
		if (track == nullptr || false == rail(*track))
			continue;
		if (state.scope == 0 && glm::distance(track->location(), camera) > state.reach)
			continue;
		state.queue.push_back(track);
	}
	state.history = m_history.history_revision();
	state.places.clear();
	state.runs.clear();
	state.run_next = 0;
	state.model_waiting = false;
	state.model_asked = false;
	state.model_polled = 0.0;
	state.model_unplaced = false;
	if (false == state.model_check || state.queue.empty())
		return;
	m_ground.nmt_locate();
	if (false == m_ground.terrain_model().placed())
	{
		state.model_unplaced = true;
		return;
	}
	std::set<TTrack const *> const queued(state.queue.begin(), state.queue.end());
	for (auto const &place : m_ground.nmt_track_places(kModelStep))
		if (place.shapes && queued.contains(place.track))
		{
			if (state.places.empty() || state.places.back().track != place.track || state.places.back().path != place.path || state.places.size() - state.runs.back().first >= kModelRun)
				state.runs.emplace_back(state.places.size(), state.places.size());
			state.places.push_back(place);
			state.runs.back().second = state.places.size();
		}
	state.model_waiting = false == state.places.empty();
}

namespace
{

using routes_by_track = std::map<TTrack const *, std::pair<std::vector<editor_track::route_sample>, std::vector<profile::departure>>>;

// the plan the places of the run take, with the reach of the bridges around them
void run_box(std::vector<nmt_place> const &places, std::pair<std::size_t, std::size_t> const &Run, glm::dvec2 &Min, glm::dvec2 &Max)
{
	Min = glm::dvec2{std::numeric_limits<double>::max()};
	Max = glm::dvec2{std::numeric_limits<double>::lowest()};
	for (auto i = Run.first; i < Run.second; ++i)
	{
		glm::dvec2 const at{places[i].position.x, places[i].position.z};
		Min = glm::min(Min, at - kBridgeReach);
		Max = glm::max(Max, at + kBridgeReach);
	}
}

// a place on a bridge or a viaduct the model leaves out isn't off it: the route through its track sampled both ways, the
// stretches over the model as on a bridge found along it
bool on_bridge(editor_ground &terrain, nmt_place const &Place, double const shift, routes_by_track &routes)
{
	auto found{routes.find(Place.track)};
	if (found == routes.end())
	{
		auto route{editor_track::run_route(*Place.track, kBridgeReach)};
		auto samples{editor_track::sample_route(route, 1.0)};
		std::vector<double> chainages;
		std::vector<double> heights;
		std::vector<double> ground;
		for (auto const &sample : samples)
		{
			chainages.push_back(sample.chainage);
			heights.push_back(sample.position.y - route.spans[sample.span].track->rail_height());
			double height;
			ground.push_back(terrain.terrain_model().height(sample.position.x, sample.position.z, height) ? height + terrain.terrain_model_offset() + shift : std::numeric_limits<double>::quiet_NaN());
		}
		auto spans{profile::bridged(chainages, heights, ground, kBridgeDepth, kAbutment)};
		found = routes.try_emplace(Place.track, std::move(samples), std::move(spans)).first;
	}
	auto const &[samples, spans]{found->second};
	auto nearest{std::numeric_limits<double>::max()};
	double at{0.0};
	for (auto const &sample : samples)
		if (auto const distance{geometry::plan_distance(sample.position, Place.position)}; distance < nearest)
		{
			nearest = distance;
			at = sample.chainage;
		}
	return nearest <= 1.0 && std::ranges::any_of(spans, [&at](profile::departure const &Span) { return at >= Span.from - kModelStep && at <= Span.to + kModelStep; });
}

} // namespace

// all of it asked for once, then the runs looked over in turn as their squares come
bool joints_tool::joints_model_arrived()
{
	auto &state{m_joints};
	glm::dvec2 low;
	glm::dvec2 high;
	if (false == state.model_asked)
	{
		for (auto const &run : state.runs)
		{
			run_box(state.places, run, low, high);
			m_ground.terrain_model().request(low, high);
		}
		state.model_asked = true;
	}
	while (state.run_next < state.runs.size())
	{
		run_box(state.places, state.runs[state.run_next], low, high);
		if (false == m_ground.terrain_model().request(low, high))
			return false;
		++state.run_next;
	}
	return true;
}

// the heights of the places over the model. returns: how far the scenery as a whole lies from the model, when it isn't fitted to it
double joints_tool::joints_model_differences(std::vector<double> &differences) const
{
	auto const &state{m_joints};
	std::vector<double> known;
	for (std::size_t i = 0; i < state.places.size(); ++i)
		if (double height; m_ground.terrain_model().height(state.places[i].position.x, state.places[i].position.z, height))
		{
			differences[i] = state.places[i].crown - (height + m_ground.terrain_model_offset());
			known.push_back(differences[i]);
		}
	auto shift{0.0};
	if (false == m_ground.terrain_model_fitted() && false == known.empty())
	{
		std::ranges::nth_element(known, known.begin() + known.size() / 2);
		if (std::abs(known[known.size() / 2]) > kUnfitted)
			shift = known[known.size() / 2];
	}
	return shift;
}

bool joints_tool::joints_model()
{
	auto &state{m_joints};
	auto const now{ImGui::GetTime()};
	if (state.model_asked && now - state.model_polled < kModelPoll)
		return false;
	state.model_polled = now;
	if (false == joints_model_arrived())
		return false;
	std::vector differences(state.places.size(), std::numeric_limits<double>::quiet_NaN());
	auto const shift{joints_model_differences(differences)};
	routes_by_track routes;
	// the place of each path the farthest from the model
	std::map<std::pair<TTrack *, int>, std::size_t> worst;
	for (std::size_t i = 0; i < state.places.size(); ++i)
	{
		if (false == std::isfinite(differences[i]))
			continue;
		differences[i] -= shift;
		if (std::abs(differences[i]) <= state.model || (differences[i] > 0.0 && on_bridge(m_ground, state.places[i], shift, routes)))
			continue;
		auto const key{std::make_pair(state.places[i].track, state.places[i].path)};
		auto const found{worst.find(key)};
		if (found == worst.end())
			worst.try_emplace(key, i);
		else if (std::abs(differences[i]) > std::abs(differences[found->second]))
			found->second = i;
	}
	for (auto const &[path, index] : worst)
	{
		auto const &place{state.places[index]};
		joint_issue issue;
		issue.type = kind::model;
		issue.track = place.track;
		issue.point = {place.path, editor_track::point_kind::start};
		issue.position = place.position;
		issue.value = differences[index];
		state.issues.push_back(issue);
	}
	state.places.clear();
	state.runs.clear();
	state.model_waiting = false;
	return true;
}

namespace
{

using joint_pairs = std::set<std::pair<std::tuple<TTrack const *, int, int>, std::tuple<TTrack const *, int, int>>>;

// whether the pair of the ends is seen for the first time
bool once(joint_pairs &Seen, std::tuple<TTrack const *, int, int> const &A, std::tuple<TTrack const *, int, int> const &B)
{
	return Seen.insert(A < B ? std::make_pair(A, B) : std::make_pair(B, A)).second;
}

// the end of the other track closer to the end of the track than the nearest one so far
void take_nearer(TTrack &Track, editor_track::point_ref const &point, glm::dvec3 const &position, TTrack *other, double const gap, joints_tool::joint_issue &nearest)
{
	if (other == nullptr || other == &Track || false == rail(*other))
		return;
	for (int k = 0; k < static_cast<int>(other->m_paths.size()); ++k)
		for (auto const theirkind : {editor_track::point_kind::start, editor_track::point_kind::end})
		{
			editor_track::point_ref const theirs{k, theirkind};
			auto const distance{glm::distance(position, editor_track::point_position(*other, theirs))};
			if (distance > gap || distance >= nearest.value)
				continue;
			nearest.track = &Track;
			nearest.point = point;
			nearest.other = other;
			nearest.theirs = theirs;
			nearest.value = distance;
		}
}

void check_free_end(TTrack &Track, editor_track::point_ref const &point, glm::dvec3 const &position, double const gap, std::vector<joints_tool::joint_issue> &Issues, joint_pairs &Seen, bool const Open)
{
	joints_tool::joint_issue nearest;
	nearest.value = std::numeric_limits<double>::max();
	for (auto const *section : simulation::Region->sections(position, static_cast<float>(gap)))
		for (auto const &cell : section->m_cells)
			for (auto *other : cell.m_directories.paths)
				take_nearer(Track, point, position, other, gap, nearest);
	if (nearest.other != nullptr)
	{
		if (once(Seen, key_of(&Track, point), key_of(nearest.other, nearest.theirs)))
		{
			nearest.type = kind::gap;
			nearest.position = position;
			Issues.push_back(nearest);
		}
	}
	else if (Open)
	{
		joints_tool::joint_issue open;
		open.type = kind::open;
		open.track = &Track;
		open.point = point;
		open.position = position;
		Issues.push_back(open);
	}
}

} // namespace

void joints_tool::joint_check(TTrack &Track, editor_track::point_ref const &point, glm::dvec3 const &position, std::pair<TTrack *, editor_track::point_ref> const &connection, std::vector<joint_issue> &Issues, std::set<std::pair<end_key, end_key>> &Seen) const
{
	auto const &state{m_joints};
	auto *other{connection.first};
	auto const &theirs{connection.second};
	if (false == rail(*other) || false == once(Seen, key_of(&Track, point), key_of(other, theirs)))
		return;
	joint_issue issue;
	issue.track = &Track;
	issue.point = point;
	issue.other = other;
	issue.theirs = theirs;
	issue.position = position;
	auto const step{glm::distance(position, editor_track::point_position(*other, theirs))};
	auto const ours{into(Track, point)};
	auto const their{into(*other, theirs)};
	auto const angle{plan_angle(ours, -their)};
	auto const cant{kGauge * 1000.0 * std::abs(std::sin(glm::radians(roll_into(Track, point) + roll_into(*other, theirs))))};
	auto const grade{std::abs(grade_of(ours) + grade_of(their)) * 1000.0};
	auto const add = [&issue, &Issues](kind const Kind, double const Value) {
		issue.type = Kind;
		issue.value = Value;
		Issues.push_back(issue);
	};
	if (step > state.step)
		add(kind::step, step);
	if (angle > state.angle)
		add(kind::kink, angle);
	if (cant > state.cant)
		add(kind::cant, cant);
	if (grade > state.grade)
		add(kind::grade, grade);
}

void joints_tool::joints_check(TTrack &Track, std::vector<joint_issue> &Issues, std::set<std::pair<end_key, end_key>> &Seen, bool const Open) const
{
	auto const &state{m_joints};
	for (int i = 0; i < static_cast<int>(Track.m_paths.size()); ++i)
	{
		for (auto const kind_of_end : {editor_track::point_kind::start, editor_track::point_kind::end})
		{
			editor_track::point_ref const point{i, kind_of_end};
			auto const position{editor_track::point_position(Track, point)};
			auto const connections{editor_track::connected_points(Track, position)};
			if (connections.empty())
			{
				check_free_end(Track, point, position, state.gap, Issues, Seen, Open);
				continue;
			}
			for (auto const &connection : connections)
				joint_check(Track, point, position, connection, Issues, Seen);
		}
	}
}

void joints_tool::tracks_committed(std::vector<TTrack *> const &Tracks)
{
	for (auto *track : Tracks)
		if (track != nullptr)
			m_live.pending.insert(track);
}

namespace
{

// the tracks joined to the track at the position put to the ones checked
void add_joined_at(TTrack const &Track, glm::dvec3 const &Position, std::set<TTrack *> &Checked)
{
	for (auto const &[neighbour, neighbourEnd] : editor_track::connected_points(Track, Position))
		if (rail(*neighbour))
			Checked.insert(neighbour);
}

// the tracks joined at the ends of the paths of the track put to the ones checked
void add_joined_tracks(TTrack const &Track, std::set<TTrack *> &Checked)
{
	for (auto const &path : Track.m_paths)
		for (auto const index : {segment_data::point::start, segment_data::point::end})
			add_joined_at(Track, path.points[index], Checked);
}

} // namespace

void joints_tool::live_update()
{
	auto &live{m_live};
	auto const gone = [](TTrack const *Track) { return Track != nullptr && Track->m_editorremoved; };
	std::erase_if(live.issues, [&gone](joint_issue const &Issue) { return gone(Issue.track) || gone(Issue.other); });
	if (live.pending.empty() || ImGui::IsMouseDown(ImGuiMouseButton_Left) || ImGui::IsMouseDown(ImGuiMouseButton_Right))
		return;
	// the joints of a track changed are looked at again, from its side and from the side of the tracks it joins
	std::set<TTrack *> checked;
	for (auto *track : live.pending)
	{
		if (track->m_editorremoved || false == rail(*track))
			continue;
		checked.insert(track);
		add_joined_tracks(*track, checked);
	}
	live.pending.clear();
	std::erase_if(live.issues, [&checked](joint_issue const &Issue) { return checked.contains(Issue.track) || checked.contains(Issue.other); });
	std::set<std::pair<end_key, end_key>> seen;
	for (auto *track : checked)
		joints_check(*track, live.issues, seen, false);
}

void joints_tool::update()
{
	auto &state{m_joints};
	live_update();
	if (state.next >= state.queue.size() && false == state.model_waiting)
		return;
	auto const deadline{std::chrono::steady_clock::now() + std::chrono::milliseconds(15)};
	while (state.next < state.queue.size() && std::chrono::steady_clock::now() < deadline)
	{
		auto *track{state.queue[state.next++]};
		if (track->m_editorremoved)
			continue;
		joints_check(*track, state.issues, m_reported, state.free_ends);
	}
	if (state.next < state.queue.size())
		return;
	if (state.model_waiting && false == joints_model())
		return;
	std::ranges::stable_sort(state.issues, [](joint_issue const &A, joint_issue const &B) {
		if (A.type != B.type)
			return A.type < B.type;
		return std::abs(A.value) > std::abs(B.value);
	});
	std::array<int, 7> counts{};
	for (auto const &issue : state.issues)
		++counts[static_cast<int>(issue.type)];
	state.status = format(STR_C("%zu paths checked: %d gaps, %d steps, %d kinks, %d cant jumps, %d grade breaks"), state.queue.size(), counts[0], counts[1], counts[2], counts[3], counts[4]);
	if (state.model_check && state.model_unplaced)
		state.status += STR_C(", the terrain model left out: the scenery isn't placed on the map (External data in GeoTools)");
	else if (state.model_check)
		state.status += format(STR_C(", %d paths off the terrain model"), counts[5]);
	if (state.free_ends)
		state.status += format(STR_C(", %d free ends"), counts[6]);
	WriteLog("Editor: joints check - " + state.status, logtype::generic);
}

void joints_tool::joints_focus(int const Index)
{
	auto &state{m_joints};
	if (Index < 0 || Index >= static_cast<int>(state.issues.size()))
		return;
	state.selected = Index;
	auto const &issue{state.issues[Index]};
	if (auto const &paths{simulation::Paths.sequence()}; std::ranges::find(paths, issue.track) == paths.end() || issue.track->m_editorremoved)
		return;
	m_selection.set_current_node(issue.track);
	m_selection.clear_track_point();
	m_view.focus_track(*issue.track, issue.point.path, issue.position);
}

bool joints_tool::joint_fix(joint_issue &Issue, std::vector<std::pair<TTrack *, editor_track::state>> &States, std::vector<TTrack *> &Changed) const
{
	if (Issue.fixed || Issue.type == kind::open || Issue.type == kind::model || Issue.track == nullptr || Issue.other == nullptr || Issue.track->m_editorremoved || Issue.other->m_editorremoved)
		return false;
	auto const movable = [](TTrack const *Track) {
		std::string reason;
		return Track->eType == tt_Normal && editor_track::can_edit_geometry(*Track, reason) && scene::Layers.editable(Track);
	};
	TTrack *physics{nullptr};
	editor_track::point_ref moved;
	TTrack *fixed{nullptr};
	editor_track::point_ref held;
	if (movable(Issue.track))
	{
		physics = Issue.track;
		moved = Issue.point;
		fixed = Issue.other;
		held = Issue.theirs;
	}
	else if (movable(Issue.other) && (Issue.type != kind::gap || false == editor_track::is_connected(*Issue.other, Issue.theirs)))
	{
		physics = Issue.other;
		moved = Issue.theirs;
		fixed = Issue.track;
		held = Issue.point;
	}
	if (physics == nullptr)
		return false;
	if (std::ranges::none_of(States, [&](auto const &Entry) { return Entry.first == physics; }))
		States.emplace_back(physics, editor_track::capture(*physics));
	if (std::ranges::find(Changed, physics) == Changed.end())
		Changed.push_back(physics);
	editor_track::snap_target target;
	target.track = fixed;
	target.point = held;
	target.position = editor_track::point_position(*fixed, held);
	target.direction = into(*fixed, held);
	switch (Issue.type)
	{
	case kind::gap:
	case kind::kink:
	case kind::grade:
		editor_track::snap_point(*physics, moved, target, true);
		break;
	case kind::step:
		editor_track::snap_point(*physics, moved, target, false);
		break;
	case kind::cant:
	{
		auto &path{physics->m_paths[moved.path]};
		auto const roll{static_cast<float>(roll_into(*fixed, held))};
		if (at_start(moved))
			path.rolls[0] = -roll;
		else
			path.rolls[1] = roll;
		break;
	}
	default:
		break;
	}
	Issue.fixed = true;
	return true;
}

void joints_tool::joints_fix(std::vector<int> const &Indices)
{
	auto &state{m_joints};
	std::vector<std::pair<TTrack *, editor_track::state>> states;
	std::vector<TTrack *> changed;
	std::vector<joint_issue *> chosen;
	for (auto const index : Indices)
		if (index >= 0 && index < static_cast<int>(state.issues.size()))
			chosen.push_back(&state.issues[index]);
	std::size_t count{0};
	for (auto *issue : chosen)
		if (joint_fix(*issue, states, changed))
			++count;
	if (count == 0)
	{
		state.status = STR_C("Nothing could be fixed: the paths are switches or in the files which can't be changed");
		return;
	}
	m_history.push_track_snapshot(std::move(states));
	editor_track::commit(changed);
	for (auto *track : changed)
		track->mark_dirty();
	state.history = m_history.history_revision();
	state.status = format(STR_C("%zu joints fixed, Ctrl+Z takes them back"), count);
	WriteLog("Editor: joints check - " + state.status, logtype::generic);
}

void joints_tool::render_check()
{
	auto &state{m_joints};
	bool const running{state.next < state.queue.size() || state.model_waiting};
	if (running)
	{
		if (state.next < state.queue.size())
		{
			auto const progress{static_cast<float>(state.next) / static_cast<float>(state.queue.size())};
			ImGui::ProgressBar(progress, ImVec2(-70.0f, 0.0f), format(STR_C("Checking %zu / %zu"), state.next, state.queue.size()).c_str());
		}
		else
		{
			auto const progress{static_cast<float>(state.run_next) / static_cast<float>(std::max<std::size_t>(1, state.runs.size()))};
			ImGui::ProgressBar(progress, ImVec2(-70.0f, 0.0f), format(STR_C("Terrain model %zu / %zu"), state.run_next, state.runs.size()).c_str());
		}
		ImGui::SameLine();
		if (ImGui::SmallButton(STR_C("Cancel")))
		{
			state.queue.resize(state.next);
			state.model_waiting = false;
		}
		item_tooltip("Stops the check; the faults found so far stay listed");
	}
	else
	{
		ImGui::PushStyleColor(ImGuiCol_Button, ImGui::ColorConvertU32ToFloat4(family_colour(2, 0.55f)));
		ImGui::PushStyleColor(ImGuiCol_ButtonHovered, ImGui::ColorConvertU32ToFloat4(family_colour(2, 0.75f)));
		if (ImGui::Button(STR_C("Check"), ImVec2(-1.0f, tall_button_height())))
			joints_start();
		ImGui::PopStyleColor(2);
		item_tooltip("Finds the gaps between the ends of the tracks, the steps, the kinks and the jumps of the cant and of the grade");
	}
}

void joints_tool::render_thresholds()
{
	auto &state{m_joints};
	auto const thresholds{ImGui::TreeNode(STR_C("Thresholds"))};
	item_tooltip("How large a fault at a joint has to be to be listed, and what else the check looks for");
	if (thresholds)
	{
		if (begin_fields("##jointlimits", 0.55f))
		{
			auto const limit = [](char const *Label, char const *Id, double &Value, char const *Format) {
				field_row(Label);
				ImGui::InputDouble(Id, &Value, 0.0, 0.0, Format);
			};
			if (state.scope == 0)
			{
				limit("Around the camera (m)", "##jointreach", state.reach, "%.0f");
				item_tooltip("How far from the camera the tracks are checked, in m");
			}
			limit("Gap up to (m)", "##jointgap", state.gap, "%.2f");
			if (ImGui::IsItemHovered())
				ImGui::SetTooltip("%s", STR_C("A free end closer than this to the end of another path is a gap: the trains don't go across it.\nThe simulation joins the ends no more than 2 cm apart"));
			limit("Step (m)", "##jointstep", state.step, "%.3f");
			item_tooltip("The ends of two joined paths further apart than this are a step, in m");
			limit("Kink (deg)", "##jointkink", state.angle, "%.2f");
			item_tooltip("Two joined paths turned against each other in the plan by more than this are a kink, in degrees");
			limit("Cant jump (mm)", "##jointcant", state.cant, "%.1f");
			item_tooltip("Two joined paths whose cant differs at the joint by more than this are a cant jump, in mm");
			limit("Grade break (per mille)", "##jointgrade", state.grade, "%.1f");
			item_tooltip("Two joined paths whose grade differs at the joint by more than this are a grade break, in per mille");
			limit("Off the terrain model (m)", "##jointmodel", state.model, "%.2f");
			if (ImGui::IsItemHovered())
				ImGui::SetTooltip("%s", STR_C("The track lies higher or lower than the terrain model (NMT) says the ground is, by more than this.\nEach path is listed once, at its place the farthest off; bridges and tunnels are left out"));
			ImGui::EndTable();
		}
		toggle_chips("jointflags", {{STR_C("Free ends too"), &state.free_ends, "Lists also the ends of the tracks joined to nothing, with no other end near them"},
		                            {STR_C("Against the terrain model"), &state.model_check, "Compares the height of the tracks with the terrain model (NMT) as well, by the threshold set above"}});
		state.reach = std::clamp(state.reach, 50.0, 50000.0);
		state.gap = std::clamp(state.gap, 0.03, 20.0);
		state.step = std::max(0.001, state.step);
		state.angle = std::max(0.01, state.angle);
		state.cant = std::max(0.5, state.cant);
		state.grade = std::max(0.5, state.grade);
		state.model = std::max(0.05, state.model);
		ImGui::TextDisabled("%s", STR_C("Change the thresholds, then Check again"));
		ImGui::TreePop();
	}
}

// the kind listed, the indices of the faults of it, and the ones of them which can be fixed at one go
std::vector<int> joints_tool::render_filter()
{
	auto &state{m_joints};
	int filter{state.filter + 1};
	ImGui::SetNextItemWidth(150.0f);
	if (auto const filters{std::string{STR_C("All")} + '\0' + STR_C("gap") + '\0' + STR_C("step") + '\0' + STR_C("kink") + '\0' + STR_C("cant jump") + '\0' + STR_C("grade break") + '\0' + STR_C("off the terrain model") + '\0' +
	                       STR_C("free end") + '\0' + '\0'};
	    ImGui::Combo("##jointfilter", &filter, filters.c_str()))
		state.filter = filter - 1;
	item_tooltip("Lists only the faults of one kind");
	std::vector<int> listed;
	std::vector<int> fixable;
	for (int i = 0; i < static_cast<int>(state.issues.size()); ++i)
	{
		auto const &issue{state.issues[i]};
		if (state.filter >= 0 && static_cast<int>(issue.type) != state.filter)
			continue;
		listed.push_back(i);
		if (false == issue.fixed && issue.type != kind::open && issue.type != kind::model)
			fixable.push_back(i);
	}
	if (false == fixable.empty())
	{
		ImGui::SameLine();
		if (ImGui::Button(format(STR_C("Fix %zu listed"), fixable.size()).c_str()))
			joints_fix(fixable);
		if (ImGui::IsItemHovered())
			ImGui::SetTooltip("%s", STR_C("Gaps: the free end goes to the other end, along it. Steps: the end goes to the other one.\n"
			                              "Kinks and grade breaks: the end is turned in line with the other path. Cant: the cant of the other path.\n"
			                              "The plain path moves, a switch stays as it is. One Ctrl+Z takes it all back"));
	}
	return listed;
}

void joints_tool::render_results(std::vector<int> const &listed, float const details)
{
	auto const &state{m_joints};
	auto const namewidth{std::max(110.0f, ImGui::GetContentRegionAvail().x * 0.32f)};
	ImGui::BeginChild("jointresults", ImVec2(0.0f, -details), true);
	ImGui::Columns(4, "jointrows", false);
	ImGui::SetColumnWidth(0, 90.0f);
	ImGui::SetColumnWidth(1, 80.0f);
	ImGui::SetColumnWidth(2, namewidth);
	ImGuiListClipper clipper;
	clipper.Begin(static_cast<int>(listed.size()));
	while (clipper.Step())
		for (int row = clipper.DisplayStart; row < clipper.DisplayEnd; ++row)
		{
			auto const index{listed[row]};
			auto const &issue{state.issues[index]};
			auto const colour{ImGui::ColorConvertU32ToFloat4(kind_colour(issue.type))};
			ImGui::PushStyleColor(ImGuiCol_Text, issue.fixed ? ImVec4(0.5f, 0.8f, 0.5f, 1.0f) : colour);
			if (ImGui::Selectable(format("%s##joint%d", STR_C(kind_name(issue.type)), index).c_str(), state.selected == index, ImGuiSelectableFlags_SpanAllColumns))
				joints_focus(index);
			ImGui::PopStyleColor();
			item_tooltip("Selects the track and takes the camera to this fault; then the size of the fault, the track and the other track");
			ImGui::NextColumn();
			ImGui::TextUnformatted(issue.fixed ? STR_C("fixed") : value_text(issue).c_str());
			ImGui::NextColumn();
			ImGui::TextUnformatted(label_of(issue.track).c_str());
			ImGui::NextColumn();
			ImGui::TextUnformatted(label_of(issue.other).c_str());
			ImGui::NextColumn();
		}
	ImGui::Columns(1);
	ImGui::EndChild();
}

void joints_tool::render_chosen()
{
	auto const &state{m_joints};
	auto const &issue{state.issues[state.selected]};
	ImGui::Text("%s %s: %s / %s", STR_C(kind_name(issue.type)), value_text(issue).c_str(), label_of(issue.track).c_str(), label_of(issue.other).c_str());
	if (false == issue.fixed && issue.type != kind::open && issue.type != kind::model)
	{
		if (ImGui::Button(STR_C("Fix this one")))
			joints_fix({state.selected});
		item_tooltip("Fixes this fault: the plain path moves or turns to meet the other one; Ctrl+Z takes it back");
	}
}

void joints_tool::render_options()
{
	auto &state{m_joints};
	ImGui::PushTextWrapPos(0.0f);
	ImGui::TextDisabled("%s", STR_C("Looks for faults at the joints of the tracks"));
	ImGui::PopTextWrapPos();
	segmented("jointscope", state.scope,
	          {{0, STR_C("Around the camera"), "Checks the tracks within the distance set in the thresholds from the camera"},
	           {1, STR_C("Whole scenery"), "Checks every track of the scenery"}});
	render_check();
	render_thresholds();
	if (false == state.status.empty())
		ImGui::TextWrapped("%s", state.status.c_str());
	if (state.issues.empty())
		return;
	if (state.history != m_history.history_revision())
		ImGui::TextColored(ui_style::Ink(ImVec4(1.0f, 0.75f, 0.3f, 1.0f)), "%s", STR_C("The scenery changed since the check"));
	auto const listed{render_filter()};
	bool const chosen{state.selected >= 0 && state.selected < static_cast<int>(state.issues.size())};
	auto const details{chosen ? ImGui::GetFrameHeightWithSpacing() + ImGui::GetTextLineHeightWithSpacing() * 2.0f : 0.0f};
	render_results(listed, details);
	if (chosen)
		render_chosen();
}

void joints_tool::draw_overlay() const
{
	auto const &state{m_joints};
	screen_projection const projection;
	auto *drawlist{ImGui::GetBackgroundDrawList(ImGui::GetMainViewport())};
	glm::dvec3 const camera{Global.pCamera.Pos};
	if (false == state.open)
	{
		for (auto const &issue : m_live.issues)
		{
			ImVec2 screen;
			if ((false == Global.EditorOrtho && glm::distance(issue.position, camera) > kOverlayRange) || false == projection.project(issue.position, screen))
				continue;
			auto const colour{kind_colour(issue.type)};
			drawlist->AddCircle(screen, 9.0f, colour, 16, 2.0f);
			auto const text{std::string{STR_C(kind_name(issue.type))} + " " + value_text(issue)};
			drawlist->AddRectFilled(ImVec2(screen.x + 11.0f, screen.y - 9.0f), ImVec2(screen.x + 17.0f + ImGui::CalcTextSize(text.c_str()).x, screen.y + 9.0f), IM_COL32(0, 0, 0, 150), 3.0f);
			drawlist->AddText(ImVec2(screen.x + 14.0f, screen.y - 7.0f), colour, text.c_str());
		}
		return;
	}
	if (state.issues.empty())
		return;
	for (int i = 0; i < static_cast<int>(state.issues.size()); ++i)
	{
		auto const &issue{state.issues[i]};
		if (issue.fixed || (state.filter >= 0 && static_cast<int>(issue.type) != state.filter) || (false == Global.EditorOrtho && glm::distance(issue.position, camera) > kOverlayRange))
			continue;
		ImVec2 screen;
		if (false == projection.project(issue.position, screen))
			continue;
		auto const colour{i == state.selected ? IM_COL32(255, 255, 80, 255) : kind_colour(issue.type)};
		drawlist->AddCircle(screen, 11.0f, colour, 16, 2.5f);
		auto const text{std::string{STR_C(kind_name(issue.type))} + " " + value_text(issue)};
		drawlist->AddText(ImVec2(screen.x + 13.0f, screen.y - 7.0f), colour, text.c_str());
	}
}

// the whole scenery against the terrain model, as the check of the panel does it, waiting for the model
editor_selftest_result joints_tool::selftest_model(std::istringstream &Words)
{
	static bool started{false};
	if (false == started)
	{
		double threshold{0.5};
		Words >> threshold;
		m_joints.scope = 1;
		m_joints.model_check = true;
		m_joints.model = threshold;
		joints_start();
		started = true;
	}
	update();
	if (m_joints.next < m_joints.queue.size() || m_joints.model_waiting)
		return editor_selftest_result::again;
	started = false;
	std::size_t count{0};
	for (auto const &issue : m_joints.issues)
	{
		if (issue.type != joint_issue::kind::model)
			continue;
		if (count == 40)
			break;
		++count;
		WriteLog(format("SELFTEST jointsmodel: %+.2f m at %.1f %.1f, %s path %d", issue.value, issue.position.x, issue.position.z, issue.track != nullptr ? issue.track->name().c_str() : "-", issue.point.path));
	}
	WriteLog("SELFTEST jointsmodel: " + m_joints.status);
	return editor_selftest_result::handled;
}

editor_selftest_result joints_tool::selftest_live()
{
	live_update();
	std::string text;
	for (auto const &issue : m_live.issues)
	{
		text += format(" [%s %s at %.1f %.1f, %s / %s", kind_name(issue.type), value_text(issue).c_str(), issue.position.x, issue.position.z, issue.track != nullptr ? issue.track->name().c_str() : "-", issue.other != nullptr ? issue.other->name().c_str() : "-");
		// which way the other end lies, across or up
		if (issue.type == joint_issue::kind::gap && issue.other != nullptr)
		{
			auto const off{editor_track::point_position(*issue.other, issue.theirs) - issue.position};
			text += format(", off %+.3f %+.3f %+.3f", off.x, off.y, off.z);
		}
		text += "]";
	}
	WriteLog(format("SELFTEST jointslive: %zu pending, %zu marked", m_live.pending.size(), m_live.issues.size()) + text);
	return editor_selftest_result::handled;
}

editor_selftest_result joints_tool::selftest_joints(std::istringstream &Words)
{
	std::vector<glm::dvec3> points;
	for (glm::dvec3 point{0.0}; Words >> point.x >> point.z;)
		points.push_back(point);
	auto const scope{m_joints.scope};
	auto const model{m_joints.model_check};
	m_joints.scope = 1;
	m_joints.model_check = false;
	joints_start();
	while (m_joints.next < m_joints.queue.size())
		update();
	m_joints.scope = scope;
	m_joints.model_check = model;
	std::array const kinds{"gap", "step", "kink", "cant jump", "grade break", "off the terrain model", "free end"};
	int around{0};
	for (auto const &issue : m_joints.issues)
	{
		if (false == points.empty() && issue.type == joint_issue::kind::open)
			continue;
		if (false == points.empty() && std::ranges::none_of(points, [&issue](glm::dvec3 const &Point) { return geometry::plan_distance(Point, issue.position) < 5.0; }))
			continue;
		++around;
		auto const name = [](TTrack const *Track) {
			if (Track == nullptr)
				return std::string{"-"};
			return Track->name() + (Track->eType == tt_Switch ? "(switch)" : "");
		};
		auto const rise{issue.other != nullptr ? editor_track::point_position(*issue.other, issue.theirs).y - issue.position.y : 0.0};
		WriteLog(format("SELFTEST joints: %s %.3f at %.1f %.1f, %s / %s, rise %.3f", kinds[static_cast<int>(issue.type)], issue.value, issue.position.x, issue.position.z, name(issue.track).c_str(), name(issue.other).c_str(), rise));
	}
	WriteLog(format("SELFTEST joints: %d issues around the points, %zu in all", around, m_joints.issues.size()));
	return editor_selftest_result::handled;
}

editor_selftest_result joints_tool::selftest(std::string const &Command, std::istringstream &Words)
{
	if (Command == "jointsmodel")
		return selftest_model(Words);
	if (Command == "jointslive")
		return selftest_live();
	if (Command == "joints")
		return selftest_joints(Words);
	return editor_selftest_result::unhandled;
}
