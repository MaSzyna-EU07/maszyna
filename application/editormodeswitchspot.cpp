/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// where a switch dragged onto the tracks goes when it can't lie right where it was dragged: the nearest place which takes it, the free end
// of the track lengthened for it, or a shorter switch of the same rail

#include "stdafx.h"
#include "application/editormode.h"
#include "application/editoruilayer.h"
#include "application/editormodeshared.h"
#include "editor/editorFormat.hpp"
#include "editor/editorGeometry.hpp"
#include "editor/editorSwitchPlace.hpp"

#include "scene/scene.h"
#include "simulation/simulation.h"
#include "world/Track.h"
#include "utilities/translation.h"

#include "imgui/imgui.h"
#include <algorithm>
#include <cmath>
#include <string>
#include <utility>
#include <vector>
#include "application/editormodetrackshared.h"

using namespace track_mode;

namespace
{

// the end of the straight: its track and the point of it there, and what's joined to it
struct StraightEnd
{
	TTrack *track{nullptr};
	editor_track::point_ref point;
	TTrack *beyond{nullptr};
	glm::dvec3 position{0.0};
};

// another track ending right there: one turning too sharply isn't joined to it, but lies in the way all the same
TTrack *trackAt(StraightEnd const &End)
{
	auto const there = [&End](segment_data const &Path) {
		constexpr double kThere{0.3};
		return glm::distance(Path.points[segment_data::point::start], End.position) < kThere || glm::distance(Path.points[segment_data::point::end], End.position) < kThere;
	};
	auto const beside = [&End, &there](TTrack const *Other) { return Other != End.track && false == Other->m_editorremoved && std::ranges::any_of(Other->m_paths, there); };
	for (auto const *section : simulation::Region->sections(End.position, 1.f))
		for (auto const &cell : section->m_cells)
			if (auto const found{std::ranges::find_if(cell.m_directories.paths, beside)}; found != cell.m_directories.paths.end())
				return *found;
	return nullptr;
}

StraightEnd endOf(editor_track::straight const &Line, bool const Far)
{
	auto const end{Line.start + glm::dvec3{Line.direction.x, Line.grade, Line.direction.y} * (Far ? Line.length : 0.0)};
	for (std::size_t i = 0; i < Line.tracks.size(); ++i)
	{
		auto *track{Line.tracks[i]};
		auto const &path{track->m_paths[Line.paths[i]]};
		for (auto const index : {segment_data::point::start, segment_data::point::end})
		{
			if (geometry::plan_distance(path.points[index], end) > 0.05)
				continue;
			auto const first{index == segment_data::point::start};
			StraightEnd found{track, {Line.paths[i], first ? editor_track::point_kind::start : editor_track::point_kind::end}, first ? track->CurrentPrev() : track->CurrentNext(), path.points[index]};
			if (found.beyond == nullptr)
				found.beyond = trackAt(found);
			return found;
		}
	}
	return {};
}

bool endsFree(StraightEnd const &End)
{
	return End.track != nullptr && End.beyond == nullptr && End.track->eType == tt_Normal && End.track->m_paths.size() == 1;
}

TTrack *firstKept(std::vector<TTrack *> const &Tracks)
{
	auto const found{std::ranges::find_if(Tracks, [](TTrack const *Track) { return Track != nullptr && false == Track->m_editorremoved; })};
	return found != Tracks.end() ? *found : nullptr;
}

} // namespace

std::vector<editor_track::switch_template> editor_mode::switch_tool::connection_shorter() const
{
	std::vector<editor_track::switch_template> result;
	for (auto const i : switch_place::shorter(templates, armed))
		result.push_back(templates[i]);
	return result;
}

bool editor_mode::straight_takes(editor_track::straight const &Line, double const Length, double const From) const
{
	auto const to{From + Length};
	for (std::size_t i = 0; i < Line.tracks.size(); ++i)
	{
		if (Line.tracks[i]->eType == tt_Normal)
			continue;
		auto const &path{Line.tracks[i]->m_paths[Line.paths[i]]};
		auto const [low, high]{std::minmax({Line.along(path.points[segment_data::point::start]), Line.along(path.points[segment_data::point::end])})};
		if (high > From + 1e-3 && low < to - 1e-3)
			return false;
	}
	auto const point = [&Line](double const Distance) { return Line.start + glm::dvec3{Line.direction.x, Line.grade, Line.direction.y} * Distance; };
	return straight_switch_refusal(Line, point(std::max(0.0, From)), point(std::min(Line.length, to)), true).empty();
}

switch_place::place editor_mode::straight_spot(int const Forward) const
{
	auto const &tool{m_switch};
	auto const &line{tool.line};
	auto const from_of = [&tool, Forward](int const Shape, double const Along) { return Forward > 0 ? Along : Along - tool.templates[Shape].length; };
	switch_place::request request{tool.templates, tool.armed, line.length, Forward, tool.along, endsFree(endOf(line, false)), endsFree(endOf(line, true))};
	request.wanted = [&tool, &line, Forward](int const Shape) {
		auto const length{tool.templates[Shape].length};
		return switch_from(line, length, tool.along, Forward, true) + (Forward > 0 ? 0.0 : length);
	};
	request.takes = [this, &tool, &line, &from_of](int const Shape, double const Along) { return straight_takes(line, tool.templates[Shape].length, from_of(Shape, Along)); };
	return switch_place::find(request);
}

switch_place::place editor_mode::curved_spot(int const Forward, int const Side) const
{
	auto const &tool{m_switch};
	auto const wanted{curved_switch_start(Forward)};
	switch_place::request request{tool.templates, tool.armed, tool.frame.back().station, Forward, wanted};
	request.wanted = [wanted](int const) { return wanted; };
	request.takes = [this, &tool, Forward, Side](int const Shape, double const Station) {
		auto const &shape{tool.templates[Shape]};
		auto const paths{curved_switch_paths(shape, tool.frame, Station, Forward, Side)};
		return paths.size() >= 2 && curved_switch_report(shape, paths, tool.frame, Station, Forward, &tool.frame_tracks).refusals.empty();
	};
	return switch_place::find(request);
}

switch_place::place editor_mode::dragged_spot() const
{
	auto const &tool{m_switch};
	if (tool.free || tool.connection >= 0 || tool.armed < 0 || tool.armed >= static_cast<int>(tool.templates.size()) || tool.templates[tool.armed].double_slip)
		return {};
	if (auto key{switch_memo_key()}; false == m_spot_memo.fresh(key))
	{
		switch_place::place spot;
		if (tool.curved && tool.frame.size() >= 2)
		{
			int forward;
			int side;
			curved_switch_pose(forward, side);
			spot = curved_spot(forward, side);
		}
		else if (false == tool.curved && false == tool.line.tracks.empty())
			spot = straight_spot(glm::dot(plan_of(tool.mouse - tool.point), tool.line.direction) >= 0.0 ? 1 : -1);
		m_spot_memo.keep(std::move(key), spot);
	}
	return m_spot_memo.result;
}

// what's other than asked for of the switch laid there
std::string editor_mode::spot_note(switch_place::place const &Spot) const
{
	using enum switch_place::outcome;
	auto const &templates{m_switch.templates};
	switch (Spot.how)
	{
	case moved:
		return format(STR_C("It doesn't fit right there: the switch goes %.1f m away, to the nearest place that takes it"), Spot.by);
	case lengthened:
		return format(STR_C("The track is lengthened by %.1f m to take the switch"), Spot.before + Spot.after);
	case shorter:
		return format(STR_C("%s doesn't fit there, a shorter switch does: %s"), templates[m_switch.armed].title().c_str(), templates[Spot.shape].title().c_str());
	default:
		return {};
	}
}

// the ends of the straight moved out along it, a step of the history of its own; false where the tracks can't be changed
bool editor_mode::lengthen_straight(double const Before, double const After)
{
	auto &line{m_switch.line};
	std::vector<std::pair<TTrack *, editor_track::state>> states;
	std::vector<TTrack *> changed;
	for (auto const atend : {false, true})
	{
		auto const by{atend ? After : -Before};
		if (std::abs(by) < 0.01)
			continue;
		auto const end{endOf(line, atend)};
		if (std::string reason; false == tracks_editable(std::array{end.track}, reason))
		{
			m_switch.status = switch_refused(reason);
			return false;
		}
		if (std::ranges::find(changed, end.track) == changed.end())
		{
			states.emplace_back(end.track, editor_track::capture(*end.track));
			changed.push_back(end.track);
		}
		editor_track::move_point(*end.track, end.point, end.position + glm::dvec3{line.direction.x, line.grade, line.direction.y} * by);
	}
	editor_track::commit(changed);
	push_track_snapshot(std::move(states));
	line = editor_track::find_straight(*changed.front(), m_straights.tolerance);
	return false == line.tracks.empty();
}

// the switch let go on the tracks laid where the spot tells; where nothing fits it's refused, the curve in the way offered to be changed
void editor_mode::lay_dragged_switch(switch_place::place const &Spot, int const Forward, int const Side)
{
	auto &tool{m_switch};
	if (tool.curved)
	{
		if (Spot.found())
			return insert_curved_switch(Spot.shape, Spot.along, Forward, Side);
		insert_curved_switch(tool.armed, curved_switch_start(Forward), Forward, Side);
		tool.beside = firstKept(tool.frame_tracks);
		return;
	}
	if (Spot.how == switch_place::outcome::lengthened)
		return insert_switch_lengthened(Spot, Forward, Side);
	if (Spot.found())
		return insert_switch(tool.line, Spot.shape, Spot.along, Forward, Side, Spot.how == switch_place::outcome::asked);
	insert_switch(tool.line, tool.armed, tool.along, Forward, Side);
	for (auto const atend : {true, false})
		if (auto const end{endOf(tool.line, atend)}; end.beyond != nullptr && end.beyond->eType == tt_Normal && false == editor_track::is_straight(*end.beyond, m_straights.tolerance))
			tool.beside = end.beyond;
}

// the track lengthened and the switch laid on it, one step of the history
void editor_mode::insert_switch_lengthened(switch_place::place const &Spot, int const Forward, int const Side)
{
	auto const &line{m_switch.line};
	auto const heading{line.direction * static_cast<double>(Forward)};
	auto const start{line.start + glm::dvec3{line.direction.x, line.grade, line.direction.y} * Spot.along};
	if (false == lengthen_straight(Spot.before, Spot.after))
		return;
	auto const step{history_state().first};
	insert_switch(line, Spot.shape, line.along(start), glm::dot(line.direction, heading) >= 0.0 ? 1 : -1, Side, false);
	if (history_state().first == step)
		undo_last();
	else
		join_last_steps();
}

void editor_mode::render_switch_way_out()
{
	auto &tool{m_switch};
	if (tool.beside == nullptr || tool.beside->m_editorremoved || tool.status != tool.refusal || tool.status.empty())
		return;
	if (ImGui::Button(STR_C("Change the curve there")))
	{
		m_node = tool.beside;
		ui()->set_node(m_node);
		tool.beside = nullptr;
		show_track_tab(track_tab::route);
	}
	item_tooltip("Opens the curve in the plan tool: a smaller radius or shorter transitions leave a longer straight beside it for the switch");
}
