/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the grade lines the tracks nearly parallel share: kept in the scenery, followed when the profile tool changes a route of them, a route
// taken off them and back, tracks clicked onto the line of the route and off it by hand

#include "stdafx.h"
#include "application/editormode.h"
#include "application/editorprojection.h"
#include "application/editormodeshared.h"
#include "editor/editorFormat.hpp"
#include "editor/editorGeometry.hpp"
#include "simulation/simulation.h"
#include "utilities/translation.h"
#include "world/Track.h"

#include "imgui/imgui.h"
#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <set>
#include <sstream>
#include <unordered_set>

namespace
{
std::string const kGradeLineMark{"//$w"};
} // namespace

// the ends of the path up or down by these, what's between them in proportion; After is given the path and each of its pieces then
void editor_mode::move_path_heights(segment_data &Path, double const First, double const Second, std::function<void(segment_data &)> const &After)
{
	auto const origin{Path.points[segment_data::point::start]};
	auto const chord{geometry::plan_of(Path.points[segment_data::point::end] - origin)};
	auto const square{std::max(1e-9, glm::dot(chord, chord))};
	auto const by = [&](glm::dvec3 const &Point) { return glm::mix(First, Second, std::clamp(glm::dot(geometry::plan_of(Point - origin), chord) / square, 0.0, 1.0)); };
	auto const lay = [&](segment_data &Part) {
		auto &points{Part.points};
		auto const start{points[segment_data::point::start]};
		auto const end{points[segment_data::point::end]};
		if (points[segment_data::point::control1] != glm::dvec3{} || points[segment_data::point::control2] != glm::dvec3{})
		{
			points[segment_data::point::control1].y += by(start + points[segment_data::point::control1]) - by(start);
			points[segment_data::point::control2].y += by(end + points[segment_data::point::control2]) - by(end);
		}
		points[segment_data::point::start].y += by(start);
		points[segment_data::point::end].y += by(end);
		if (After)
			After(Part);
	};
	for (auto &piece : Path.pieces)
		lay(piece);
	lay(Path);
}

// a track on a grade line is told by its name and where it starts in the plan: scenery files have names used twice, and the height of a
// track on the line changes with it
std::string editor_mode::grade_line_key(TTrack const &Track)
{
	return grade_line_key(Track.name(), Track);
}

std::string editor_mode::grade_line_key(std::string const &Name, TTrack const &Track)
{
	if (Track.m_paths.empty())
		return Name;
	auto const &start{Track.m_paths.front().points[segment_data::point::start]};
	return format("%s@%lld,%lld", Name.c_str(), static_cast<long long>(std::llround(start.x)), static_cast<long long>(std::llround(start.z)));
}

// the grade lines shared go to the scenery files as "//$w" comment lines, by those keys
void editor_mode::grade_lines_load()
{
	auto &state{m_nmt_state};
	if (state.grade_lines_loaded)
		return;
	state.grade_lines_loaded = true;
	for (auto const layer : scene::Layers.marked_layers(kGradeLineMark))
		for (auto const &text : scene::Layers.marked(layer, kGradeLineMark))
		{
			std::istringstream line{text};
			std::string keyword;
			std::string name;
			std::string hand;
			int number{0};
			line >> keyword >> name >> number;
			if (keyword == "gradeline" && false == line.fail())
			{
				state.grade_lines[name] = number;
				if (line >> hand && hand == "hand")
					state.grade_lines_hand.insert(name);
			}
		}
}

void editor_mode::grade_lines_store()
{
	if (scene::Layers.empty())
		return;
	std::map<scene::layer_handle, std::vector<std::string>> lines;
	for (auto const layer : scene::Layers.marked_layers(kGradeLineMark))
		lines[layer];
	for (auto const *track : simulation::Paths.sequence())
	{
		if (track == nullptr || track->m_editorremoved)
			continue;
		auto const key{grade_line_key(*track)};
		auto const found{m_nmt_state.grade_lines.find(key)};
		if (found == m_nmt_state.grade_lines.end() || found->second == nmt_state::grade_line_own || found->second == nmt_state::grade_line_steep)
			continue;
		auto const hand{found->second >= 0 && m_nmt_state.grade_lines_hand.contains(key)};
		auto layer{scene::Layers.resolve(track->layer())};
		if (false == scene::Layers.valid(layer) || false == scene::Layers.accepts(layer))
			layer = scene::Layers.active();
		auto &those{lines[layer]};
		if (those.empty())
			those.emplace_back("# the tracks sharing a grade line, each with the number of it; the simulation skips these lines");
		those.push_back(format("gradeline %s %d%s", key.c_str(), found->second, hand ? " hand" : ""));
	}
	for (auto &[layer, those] : lines)
		if (scene::Layers.valid(layer))
			scene::Layers.mark(layer, kGradeLineMark, std::move(those));
}

bool editor_mode::on_route_grade_line(TTrack const &Track)
{
	grade_lines_load();
	auto const &lines{m_nmt_state.grade_lines};
	auto const found{lines.find(grade_line_key(Track))};
	if (found == lines.end() || found->second < 0)
		return false;
	return std::ranges::any_of(m_profile.route.spans, [&](auto const &Span) {
		auto const own{lines.find(grade_line_key(*Span.track))};
		return own != lines.end() && own->second == found->second;
	});
}

namespace
{

double constexpr kBeside{200.0}; // m from the route, the width of a station; farther it has nothing to do with this one

bool lying_by(std::vector<editor_track::route_sample> const &samples, glm::dvec3 const &Point)
{
	return std::ranges::any_of(samples, [&Point](editor_track::route_sample const &Sample) { return glm::length(glm::dvec2{Sample.position.x - Point.x, Sample.position.z - Point.z}) < kBeside; });
}

} // namespace

// and whatever lies on common timbers with them, on a grade line or not: those stay on one surface
void editor_mode::grade_line_add_surfaces(std::unordered_set<TTrack const *> const &route)
{
	auto &state{m_profile};
	std::unordered_set<TTrack const *> taken{route};
	taken.insert(state.beside.begin(), state.beside.end());
	std::unordered_set<int> surfaces;
	for (auto const &place : m_nmt_state.surface_places)
		if (taken.contains(place.track))
			surfaces.insert(place.surface);
	for (auto const &place : m_nmt_state.surface_places)
		if (surfaces.contains(place.surface) && taken.insert(place.track).second && false == place.track->m_editorremoved)
			state.beside.push_back(const_cast<TTrack *>(place.track));
}

std::vector<TTrack *> const &editor_mode::grade_line_beside()
{
	auto &state{m_profile};
	std::tuple<TTrack const *, std::size_t, std::size_t, std::size_t> const of{state.route.spans.empty() ? nullptr : state.route.spans.front().track, state.route.spans.size(), static_cast<std::size_t>(m_track_edits), m_nmt_state.grade_lines_changes};
	if (of == state.beside_of)
		return state.beside;
	state.beside_of = of;
	state.beside.clear();
	grade_lines_load();
	std::unordered_set<int> numbers;
	std::unordered_set<TTrack const *> route;
	for (auto const &span : state.route.spans)
	{
		route.insert(span.track);
		if (auto const found{m_nmt_state.grade_lines.find(grade_line_key(*span.track))}; found != m_nmt_state.grade_lines.end() && found->second >= 0)
			numbers.insert(found->second);
	}
	if (numbers.empty() || state.samples.size() < 2)
		return state.beside;
	for (auto *track : simulation::Paths.sequence())
	{
		if (track == nullptr || track->m_editorremoved || route.contains(track) || track->m_paths.empty())
			continue;
		auto const found{m_nmt_state.grade_lines.find(grade_line_key(*track))};
		if (found != m_nmt_state.grade_lines.end() && numbers.contains(found->second) && (lying_by(state.samples, track->m_paths.front().points[segment_data::point::start]) || lying_by(state.samples, track->m_paths.front().points[segment_data::point::end])))
			state.beside.push_back(track);
	}
	grade_line_add_surfaces(route);
	return state.beside;
}

namespace
{

using plan_key = std::pair<int, int>; // of a point, by 5 cm

struct joined
{
	plan_key to;
	double length;
};
struct ramp
{
	double from; // the change where it begins
	double gone; // m from there
};

plan_key key_of(glm::dvec3 const &Point)
{
	return std::pair{static_cast<int>(std::round(Point.x * 20.0)), static_cast<int>(std::round(Point.z * 20.0))};
}

double constexpr kRampIn{60.0}; // m, 0.3 m in over it is 5 per mille

double height_of(ramp const &Ramp)
{
	return Ramp.from * std::max(0.0, 1.0 - Ramp.gone / kRampIn);
}

// what the route changed by abreast of the point, fading past its ends
double change_at(std::vector<editor_track::route_sample> const &Before, std::vector<editor_track::route_sample> const &after, glm::dvec3 const &Point)
{
	double constexpr kFollow{0.0}; // m
	double constexpr kLeave{50.0}; // m
	auto closest{std::numeric_limits<double>::max()};
	auto chainage{0.0};
	auto past{0.0};
	for (std::size_t i = 0; i + 1 < after.size(); ++i)
	{
		auto const a{geometry::plan_of(after[i].position)};
		auto const run{geometry::plan_of(after[i + 1].position) - a};
		auto const along{glm::dot(geometry::plan_of(Point) - a, run) / std::max(1e-12, glm::dot(run, run))};
		auto const t{std::clamp(along, 0.0, 1.0)};
		if (auto const distance{glm::length(geometry::plan_of(Point) - (a + run * t))}; distance < closest)
		{
			closest = distance;
			chainage = after[i].chainage + (after[i + 1].chainage - after[i].chainage) * t;
			// how far along the way of the route it lies past its first or its last point
			past = (i == 0 && along < 0.0) || (i + 2 == after.size() && along > 1.0) ? std::abs(along - t) * glm::length(run) : 0.0;
		}
	}
	return std::clamp((kLeave - past) / (kLeave - kFollow), 0.0, 1.0) * (editor_track::sampled_elevation(after, chainage) - editor_track::sampled_elevation(Before, chainage));
}

// the ends of the paths of the route, its tracks put into the set
std::set<plan_key> ends_of_route(editor_track::route const &Route, std::unordered_set<TTrack const *> &route)
{
	std::set<plan_key> route_ends;
	for (auto const &span : Route.spans)
	{
		route.insert(span.track);
		for (auto const &path : span.track->m_paths)
			for (auto const end : {segment_data::point::start, segment_data::point::end})
				route_ends.insert(key_of(path.points[end]));
	}
	return route_ends;
}

// the ends of a path beside the route with what they move by. returns: whether any of them moves
bool move_ends(segment_data const &path, std::vector<editor_track::route_sample> const &Before, std::vector<editor_track::route_sample> const &after, std::set<plan_key> const &route_ends, std::map<plan_key, double> &moves)
{
	auto any{false};
	for (auto const end : {segment_data::point::start, segment_data::point::end})
		if (auto const key{key_of(path.points[end])}; false == route_ends.contains(key) && false == moves.contains(key))
		{
			auto const move{change_at(Before, after, path.points[end])};
			moves[key] = move;
			any = any || std::abs(move) >= 0.001;
		}
	return any;
}

// from each end of the tracks on neither of them where they go on to, and how long they are
std::map<plan_key, std::vector<joined>> ways_beyond(std::unordered_set<TTrack const *> const &route, std::unordered_set<TTrack const *> const &members)
{
	std::map<plan_key, std::vector<joined>> ways;
	for (auto const *track : simulation::Paths.sequence())
		if (track != nullptr && false == track->m_editorremoved && false == route.contains(track) && false == members.contains(track))
			for (auto const &path : track->m_paths)
			{
				auto const a{key_of(path.points[segment_data::point::start])};
				auto const b{key_of(path.points[segment_data::point::end])};
				auto const length{glm::length(geometry::plan_of(path.points[segment_data::point::end] - path.points[segment_data::point::start]))};
				ways[a].push_back({b, length});
				ways[b].push_back({a, length});
			}
	return ways;
}

// the tracks going on from them off the grade line take the change in over a length, however short each of them is
void ramp_in(std::map<plan_key, std::vector<joined>> const &ways, std::set<plan_key> const &route_ends, std::map<plan_key, double> &moves)
{
	std::map<plan_key, ramp> ramps;
	std::vector<plan_key> waiting;
	for (auto const &[key, move] : moves)
	{
		ramps[key] = {move, 0.0};
		waiting.push_back(key);
	}
	while (false == waiting.empty())
	{
		auto const here{waiting.back()};
		waiting.pop_back();
		auto const ramp_here{ramps.at(here)};
		auto const found{ways.find(here)};
		if (found == ways.end())
			continue;
		for (auto const &way : found->second)
		{
			if (route_ends.contains(way.to) || moves.contains(way.to) || ramp_here.gone + way.length >= kRampIn)
				continue;
			ramp const further{ramp_here.from, ramp_here.gone + way.length};
			if (auto const known{ramps.find(way.to)}; known == ramps.end() || std::abs(height_of(further)) > std::abs(height_of(known->second)))
			{
				ramps[way.to] = further;
				waiting.push_back(way.to);
			}
		}
	}
	for (auto const &[key, ramped] : ramps)
		moves[key] = height_of(ramped);
}

} // namespace

// the tracks beside the route on the grade line it shares go up and down with it, by what it changed by abreast of them, however far
// across the station: a surface on common timbers stays one. Past the ends of the route the change fades from kFollow to kLeave beyond
// them; a track joined to them from off the grade line takes the change at that end only
std::size_t editor_mode::grade_line_follow(std::vector<editor_track::route_sample> const &Before)
{
	auto const &state{m_profile};
	auto const &after{state.samples};
	if (false == state.whole_grade_line || Before.size() < 2 || after.size() < 2)
		return 0;
	auto const beside{grade_line_beside()};
	if (beside.empty())
		return 0;
	// the ends of the route itself lie where they should already, those of the switches on it with them
	std::unordered_set<TTrack const *> route;
	auto const route_ends{ends_of_route(state.route, route)};
	std::map<plan_key, double> moves;
	auto any{false};
	for (auto const *track : beside)
		for (auto const &path : track->m_paths)
			any = move_ends(path, Before, after, route_ends, moves) || any;
	if (false == any)
		return 0;
	std::unordered_set<TTrack const *> const members(beside.begin(), beside.end());
	ramp_in(ways_beyond(route, members), route_ends, moves);
	auto const move_of = [&moves](glm::dvec3 const &Point) {
		auto const found{moves.find(key_of(Point))};
		return found != moves.end() ? found->second : 0.0;
	};
	editor_track::edit edit;
	std::vector<TTrack *> moved;
	for (auto *track : simulation::Paths.sequence())
	{
		if (track == nullptr || track->m_editorremoved || route.contains(track))
			continue;
		if (auto const touched{std::ranges::any_of(track->m_paths, [&moves](auto const &Path) { return moves.contains(key_of(Path.points[segment_data::point::start])) || moves.contains(key_of(Path.points[segment_data::point::end])); })}; false == touched)
			continue;
		edit.capture(*track);
		moved.push_back(track);
		for (auto &path : track->m_paths)
			move_path_heights(path, move_of(path.points[segment_data::point::start]), move_of(path.points[segment_data::point::end]));
	}
	if (moved.empty())
		return 0;
	editor_track::commit(moved);
	push_track_snapshot(std::move(edit.states), {});
	join_last_steps();
	fitted_set(moved, true);
	return moved.size();
}

void editor_mode::grade_line_take_off(bool const Off)
{
	auto &lines{m_nmt_state.grade_lines};
	std::size_t changed{0};
	grade_lines_load();
	for (auto const &span : m_profile.route.spans)
	{
		auto const found{lines.find(grade_line_key(*span.track))};
		if (found == lines.end())
			continue;
		if (auto &line{found->second}; Off && line >= 0)
		{
			line = nmt_state::grade_line_off_number - line;
			m_nmt_state.grade_lines_hand.erase(found->first);
		}
		else if (false == Off && line <= nmt_state::grade_line_off_number)
			line = nmt_state::grade_line_off_number - line;
		else if (false == Off && line == nmt_state::grade_line_off)
			line = nmt_state::grade_line_own;
		else
			continue;
		++changed;
	}
	++m_nmt_state.grade_lines_changes;
	grade_lines_store();
	m_profile.status = format(Off ? STR_P("%zu track taken off the common grade line, it goes on its own now", "%zu tracks taken off the common grade line, they go on their own now", changed) : STR_P("%zu track back on the common grade line", "%zu tracks back on the common grade line", changed), changed);
}

int editor_mode::route_grade_line()
{
	grade_lines_load();
	std::map<int, double> lengths;
	for (auto const &span : m_profile.route.spans)
		if (auto const found{m_nmt_state.grade_lines.find(grade_line_key(*span.track))}; found != m_nmt_state.grade_lines.end() && found->second >= 0)
			lengths[found->second] += span.track->Length();
	auto best{-1};
	auto longest{-1.0};
	for (auto const &[number, length] : lengths)
		if (length > longest)
		{
			best = number;
			longest = length;
		}
	return best;
}

std::vector<TTrack *> editor_mode::grade_line_run(TTrack &Track, bool const Alone)
{
	std::vector run{&Track};
	if (Alone || Track.eType != tt_Normal)
		return run;
	std::unordered_set<TTrack const *> seen{&Track};
	for (auto const forward : {true, false})
	{
		TTrack const *previous{&Track};
		auto *current{forward ? Track.trNext : Track.trPrev};
		while (current != nullptr && current->eType == tt_Normal && false == current->m_editorremoved && seen.insert(current).second)
		{
			run.push_back(current);
			auto *next{current->trPrev == previous ? current->trNext : current->trPrev};
			previous = current;
			current = next;
		}
	}
	return run;
}

int editor_mode::grade_line_of(TTrack const &Of) const
{
	auto const &lines{m_nmt_state.grade_lines};
	auto const found{lines.find(grade_line_key(Of))};
	return found != lines.end() ? found->second : nmt_state::grade_line_own;
}

// the tracks of the run on the line of the route taken off it. returns: how many
std::size_t editor_mode::grade_line_put_off(std::span<TTrack *const> const run, std::unordered_set<TTrack const *> const &route, int const number)
{
	auto &lines{m_nmt_state.grade_lines};
	auto &hand{m_nmt_state.grade_lines_hand};
	std::size_t changed{0};
	for (auto const *track : run)
		if (grade_line_of(*track) == number && false == route.contains(track))
		{
			auto const key{grade_line_key(*track)};
			lines[key] = nmt_state::grade_line_off_number - number;
			hand.erase(key);
			++changed;
		}
	return changed;
}

// a new one, by a number no other line has, nor one a track taken off keeps
int editor_mode::grade_line_make(std::unordered_set<TTrack const *> const &route)
{
	auto &lines{m_nmt_state.grade_lines};
	auto &hand{m_nmt_state.grade_lines_hand};
	int number{0};
	for (auto const &[key, line] : lines)
		if (line >= 0)
			number = std::max(number, line + 1);
		else if (line <= nmt_state::grade_line_off_number)
			number = std::max(number, nmt_state::grade_line_off_number - line + 1);
	for (auto const *track : route)
	{
		auto const key{grade_line_key(*track)};
		lines[key] = number;
		hand.insert(key);
	}
	return number;
}

std::size_t editor_mode::grade_line_put_on(std::span<TTrack *const> const run, std::unordered_set<TTrack const *> const &route, int const number)
{
	auto &lines{m_nmt_state.grade_lines};
	auto &hand{m_nmt_state.grade_lines_hand};
	std::size_t changed{0};
	for (auto const *track : run)
		if (false == route.contains(track))
		{
			auto const key{grade_line_key(*track)};
			lines[key] = number;
			hand.insert(key);
			++changed;
		}
	return changed;
}

// put on by hand, or taken off, the tracks stay so when the lines are worked out again: a map of fiction has no terrain model to tell
// them by
void editor_mode::grade_line_pick(TTrack &Track, bool const Alone)
{
	auto &state{m_profile};
	grade_lines_load();
	std::unordered_set<TTrack const *> route;
	for (auto const &span : state.route.spans)
		route.insert(span.track);
	if (route.contains(&Track))
	{
		state.status = STR("This is the route itself: the button above takes it off the common grade line");
		return;
	}
	auto number{route_grade_line()};
	auto const run{grade_line_run(Track, Alone)};
	if (number >= 0 && grade_line_of(Track) == number)
	{
		auto const changed{grade_line_put_off(run, route, number)};
		state.status = format(STR_P("%zu track taken off the common grade line of the route", "%zu tracks taken off the common grade line of the route", changed), changed);
	}
	else
	{
		auto const made{number < 0};
		if (made)
			number = grade_line_make(route);
		auto const changed{grade_line_put_on(run, route, number)};
		state.status = format(made ? STR_P("A common grade line made of the route and %zu track", "A common grade line made of the route and %zu tracks", changed)
		                           : STR_P("%zu track put on the common grade line of the route", "%zu tracks put on the common grade line of the route", changed),
		                      changed);
	}
	++m_nmt_state.grade_lines_changes;
	grade_lines_store();
}

void editor_mode::grade_line_split(TTrack const &Original, TTrack const &Created)
{
	grade_lines_load();
	auto &lines{m_nmt_state.grade_lines};
	auto const found{lines.find(grade_line_key(Original))};
	if (found == lines.end() || Created.m_paths.empty())
		return;
	auto const line{found->second};
	auto const hand{m_nmt_state.grade_lines_hand.contains(found->first)};
	auto const key{grade_line_key(Created)};
	lines[key] = line;
	if (hand)
		m_nmt_state.grade_lines_hand.insert(key);
	++m_nmt_state.grade_lines_changes;
	m_nmt_state.grade_lines_dirty = true;
}

void editor_mode::grade_line_captured(TTrack const &Track)
{
	if (scene::Layers.empty())
		return;
	grade_lines_load();
	auto const key{grade_line_key(Track)};
	m_nmt_state.grade_line_keys.try_emplace(&Track, key);
	if (false == Track.m_paths.empty() && m_nmt_state.grade_lines.contains(key))
		m_nmt_state.grade_line_replaced.emplace_back(key, Track.m_paths.front());
}

namespace
{

// whether the middle of a new track, going the way given there, lies on the path of one replaced
bool lies_on_path(segment_data const &path, glm::dvec3 const &middle, glm::dvec2 const &way)
{
	double constexpr kOn{0.3}; // m off the path it lay on
	geometry::bezier const theirs{path};
	if (auto const reach{theirs.plan_length()}; geometry::plan_distance(middle, theirs.point(0.5)) > 0.5 * reach + kOn)
		return false;
	int constexpr kSteps{64};
	for (int k = 0; k < kSteps; ++k)
	{
		auto const a{theirs.point(static_cast<double>(k) / kSteps)};
		auto const b{theirs.point(static_cast<double>(k + 1) / kSteps)};
		auto const run{geometry::plan_of(b - a)};
		auto const square{glm::dot(run, run)};
		if (square < 1e-12)
			continue;
		if (auto const t{std::clamp(glm::dot(geometry::plan_of(middle - a), run) / square, 0.0, 1.0)}; glm::length(geometry::plan_of(middle - a) - run * t) < kOn && std::abs(glm::dot(glm::normalize(run), glm::normalize(way))) > 0.98)
			return true;
	}
	return false;
}

} // namespace

// what a change of the tracks does to the grade lines of them
struct editor_mode::grade_line_carrier
{
	explicit grade_line_carrier(nmt_state &State) : state{State}, lines{State.grade_lines}, hand{State.grade_lines_hand} {}
	void carry(std::string const &From, std::string const &To);
	void take_known(std::vector<TTrack *> const &Tracks);
	std::string const *lying_on(TTrack const &Track) const;
	void take_replaced();
	std::map<int, bool> lines_at(TTrack const &Track, glm::dvec3 const &Point) const;
	bool take_between(TTrack *&track);

	nmt_state &state;
	std::map<std::string, int, std::less<>> &lines;
	std::set<std::string, std::less<>> &hand;
	bool changed{false};
	std::vector<TTrack *> fresh; // the tracks never changed before, null once they have their line
};

void editor_mode::grade_line_carrier::carry(std::string const &From, std::string const &To)
{
	auto const found{lines.find(From)};
	if (From == To || found == lines.end() || lines.contains(To))
		return;
	auto const line{found->second};
	auto const byhand{hand.contains(From)};
	lines[To] = line;
	if (byhand)
		hand.insert(To);
	changed = true;
}

void editor_mode::grade_line_carrier::take_known(std::vector<TTrack *> const &Tracks)
{
	for (auto *track : Tracks)
	{
		if (track == nullptr || track->m_editorremoved || track->m_paths.empty())
			continue;
		auto const key{grade_line_key(*track)};
		auto const known{state.grade_line_keys.find(track)};
		if (known == state.grade_line_keys.end())
		{
			if (false == lines.contains(key))
				fresh.push_back(track);
			continue;
		}
		carry(known->second, key);
		known->second = key;
	}
}

std::string const *editor_mode::grade_line_carrier::lying_on(TTrack const &Track) const
{
	geometry::bezier const mine{Track.m_paths.front()};
	auto const middle{mine.point(0.5)};
	auto const way{geometry::plan_of(mine.point(0.55) - mine.point(0.45))};
	if (glm::length(way) < 1e-9)
		return nullptr;
	for (auto const &[key, path] : state.grade_line_replaced)
		if (lies_on_path(path, middle, way))
			return &key;
	return nullptr;
}

void editor_mode::grade_line_carrier::take_replaced()
{
	for (auto *&track : fresh)
		if (auto const *was{lying_on(*track)}; was != nullptr && lines.contains(*was))
		{
			auto const line{lines.at(*was)};
			auto const byhand{hand.contains(*was)};
			auto const key{grade_line_key(*track)};
			lines[key] = line;
			if (byhand)
				hand.insert(key);
			state.grade_line_keys.try_emplace(track, key);
			track = nullptr;
			changed = true;
		}
}

std::map<int, bool> editor_mode::grade_line_carrier::lines_at(TTrack const &Track, glm::dvec3 const &Point) const
{
	std::map<int, bool> found;
	for (auto const &[other, end] : editor_track::connected_points(Track, Point))
		if (other != &Track && false == other->m_editorremoved)
			if (auto const entry{lines.find(grade_line_key(*other))}; entry != lines.end() && entry->second >= 0)
				found[entry->second] = found[entry->second] || hand.contains(entry->first);
	return found;
}

// a new track between two of a line. returns: true when it took the line
bool editor_mode::grade_line_carrier::take_between(TTrack *&track)
{
	if (track == nullptr)
		return false;
	auto const &path{track->m_paths.front()};
	auto const start{lines_at(*track, path.points[segment_data::point::start])};
	auto const end{lines_at(*track, path.points[segment_data::point::end])};
	auto number{-1};
	auto byhand{false};
	for (auto const &[line, lefthand] : start)
		if (auto const other{end.find(line)}; other != end.end())
		{
			// two lines at both ends tell nothing
			number = number < 0 ? line : -2;
			byhand = lefthand && other->second;
		}
	if (number < 0)
		return false;
	auto const key{grade_line_key(*track)};
	lines[key] = number;
	if (byhand)
		hand.insert(key);
	state.grade_line_keys.try_emplace(track, key);
	track = nullptr;
	changed = true;
	return true;
}

// what the track had under its key before goes on under the one it has now; the key it had stays too, for an undo bringing it back. A
// track never changed before is new: one lying where a track of a line lay before the change takes its line, so the pieces of it laid
// anew and a switch put into it; one between two tracks of a line at the ends of its first path lies on it, put on by hand if both of
// them are, so the link of a crossover between two switches of it
void editor_mode::grade_lines_committed(std::vector<TTrack *> const &Tracks)
{
	auto &state{m_nmt_state};
	if (false == state.grade_lines_loaded)
		return;
	grade_line_carrier carrier{state};
	carrier.take_known(Tracks);
	carrier.take_replaced();
	// the switches first, the link between two of them after
	for (int pass = 0; pass < 3; ++pass)
	{
		auto any{false};
		for (auto *&track : carrier.fresh)
			if (carrier.take_between(track))
				any = true;
		if (false == any)
			break;
	}
	if (carrier.changed)
	{
		++state.grade_lines_changes;
		state.grade_lines_dirty = true;
	}
}

void editor_mode::grade_line_renamed(TTrack const &Track, std::string const &Old)
{
	if (Old.empty() || scene::Layers.empty())
		return;
	grade_lines_load();
	auto &state{m_nmt_state};
	auto const from{grade_line_key(Old, Track)};
	auto const to{grade_line_key(Track)};
	if (auto const found{state.grade_lines.find(from)}; found != state.grade_lines.end() && false == state.grade_lines.contains(to))
	{
		auto const line{found->second};
		auto const byhand{state.grade_lines_hand.contains(from)};
		state.grade_lines[to] = line;
		if (byhand)
			state.grade_lines_hand.insert(to);
		++state.grade_lines_changes;
		state.grade_lines_dirty = true;
	}
	if (auto const known{state.grade_line_keys.find(&Track)}; known != state.grade_line_keys.end())
		known->second = to;
}

std::vector<TTrack const *> const &editor_mode::grade_line_members(int const Number)
{
	auto &state{m_profile};
	std::tuple<int, std::size_t, std::size_t> const of{Number, m_nmt_state.grade_lines_changes, static_cast<std::size_t>(m_track_edits)};
	if (of == state.members_of)
		return state.members;
	state.members_of = of;
	state.members.clear();
	if (Number < 0)
		return state.members;
	grade_lines_load();
	for (auto const *track : simulation::Paths.sequence())
		if (track != nullptr && false == track->m_editorremoved)
			if (auto const found{m_nmt_state.grade_lines.find(grade_line_key(*track))}; found != m_nmt_state.grade_lines.end() && found->second == Number)
				state.members.push_back(track);
	return state.members;
}

// while they're picked: the tracks of the grade line of the route wherever they are, the run under the mouse in the colour of what a
// click does with it
void editor_mode::draw_grade_line_pick()
{
	if (auto const &state{m_profile}; false == state.open || false == state.picking || state.route.spans.empty())
		return;
	screen_projection const projection;
	auto *drawlist{ImGui::GetBackgroundDrawList(ImGui::GetMainViewport())};
	auto const draw = [&](TTrack const &Track, ImU32 const Colour, float const Width) {
		for (auto const &path : Track.m_paths)
		{
			geometry::bezier const curve{path};
			auto const count{std::clamp(static_cast<int>(curve.plan_length() / 3.0), 2, 64)};
			auto previous{curve.point(0.0)};
			for (int k = 1; k <= count; ++k)
			{
				auto const next{curve.point(static_cast<double>(k) / count)};
				projection.line(drawlist, previous, next, Colour, Width);
				previous = next;
			}
		}
	};
	auto const number{route_grade_line()};
	for (auto const *track : grade_line_members(number))
		draw(*track, IM_COL32(70, 170, 255, 220), 3.0f);
	if (m_intent.what != track_intent::kind::grade_line_pick || m_intent.track == nullptr)
		return;
	auto const found{m_nmt_state.grade_lines.find(grade_line_key(*m_intent.track))};
	auto const leaving{number >= 0 && found != m_nmt_state.grade_lines.end() && found->second == number};
	for (auto const *track : grade_line_run(*m_intent.track, m_intent.index == 1))
		draw(*track, leaving ? IM_COL32(255, 90, 70, 235) : IM_COL32(90, 230, 110, 235), 5.0f);
}

void editor_mode::render_profile_grade_line()
{
	auto &state{m_profile};
	grade_lines_load();
	auto const &lines{m_nmt_state.grade_lines};
	std::size_t shared{0};
	std::size_t off{0};
	for (auto const &span : state.route.spans)
		if (auto const found{lines.find(grade_line_key(*span.track))}; found != lines.end())
		{
			shared += found->second >= 0 ? 1 : 0;
			off += found->second == nmt_state::grade_line_off || found->second <= nmt_state::grade_line_off_number ? 1 : 0;
		}
	auto const number{route_grade_line()};
	if (shared > 0)
		ImGui::TextUnformatted(format(STR_C("Common grade line %d, %zu tracks on it"), number + 1, grade_line_members(number).size()).c_str());
	else
		ImGui::TextDisabled("%s", STR_C("The route shares no grade line with other tracks"));
	if (state.picking)
	{
		ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.85f, 0.55f, 0.1f, 1.0f));
		if (ImGui::Button(STR_C("Click the tracks in the view, Esc: done"), ImVec2(-FLT_MIN, 0.0f)))
			state.picking = false;
		ImGui::PopStyleColor();
	}
	else if (ImGui::Button(shared > 0 ? STR_C("Put tracks on it or take them off...") : STR_C("Make a common grade line..."), ImVec2(-FLT_MIN, 0.0f)))
		state.picking = true;
	item_tooltip("Then click the tracks in the view: a click puts the stretch from switch to switch on the common grade line of the route, on a blue one takes it off; Shift+click the track only.\nWhat's set by hand stays when the lines are worked out again from the terrain model; there needn't be one");
	if (shared > 0)
	{
		auto const beside{grade_line_beside().size()};
		ImGui::Checkbox(STR_C("Move the whole common grade line"), &state.whole_grade_line);
		item_tooltip("Applied, the tracks and switches lying on one grade line with this route go up and down with it, the ones on common timbers staying on one surface.\nUnticked, only the route changes");
		ImGui::TextDisabled(STR_P("%zu track beside goes with the route (blue in the view)", "%zu tracks beside go with the route (blue in the view)", beside), beside);
		if (ImGui::SmallButton(STR_C("Take off the common grade line")))
			grade_line_take_off(true);
		item_tooltip("This route gets a grade line of its own: the tracks beside no longer go with it, and it doesn't go with them, also when the lines are worked out again");
	}
	if (off > 0)
	{
		if (ImGui::SmallButton(STR_C("Back on the common grade line")))
			grade_line_take_off(false);
		item_tooltip("The route lies on the common grade line again. Its height doesn't change by this; if it's off the tracks beside, fit it to them with the grade line or by working out the lines anew");
	}
}
