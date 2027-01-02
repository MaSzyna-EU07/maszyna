/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http:
*/


#include "stdafx.h"
#include "application/editormode.h"
#include "application/editorflow.h"
#include "application/editoruilayer.h"
#include "application/editorprojection.h"
#include "application/editormodeshared.h"
#include "application/editorgestures.h"
#include "editor/editorFormat.hpp"
#include "editor/editorAlignmentStore.hpp"
#include "editor/editorSwitchStore.hpp"
#include "editor/editorGeometry.hpp"
#include "editor/editorIncludeInfo.hpp"

#include "rendering/renderer.h"
#include "world/Track.h"
#include "world/TrackFeatures.h"
#include "scene/scene.h"
#include "scene/scenelayers.h"
#include "simulation/simulation.h"
#include "utilities/Logs.h"
#include "utilities/translation.h"

#include "imgui/imgui.h"
#include "imgui/ImGuizmo.h"
#include <format>
#include <glm/gtc/type_ptr.hpp>
#include <glm/gtc/matrix_transform.hpp>
#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstring>
#include <functional>
#include <iterator>
#include <limits>
#include <utility>
#include <set>
#include <array>
#include "application/editormodetrackshared.h"

using namespace track_mode;

namespace
{

// the paths beyond an end of the line, each with the flag of starting where the one before ends
using BeyondRun = std::vector<std::pair<TTrack *, bool>>;

// whether the edge of the line at the end runs out of the joint without cant: its own roll at its start, of the other sign at its end
bool endsWithoutCant(editor_track::chain const &line, bool const atEnd)
{
	auto const *edge{atEnd ? line.tracks.back() : line.tracks.front()};
	auto const forward{atEnd ? line.forward.back() : line.forward.front()};
	auto const &edgerolls{edge->m_paths.front().rolls};
	auto const roll{atEnd != forward ? edgerolls[0] : -edgerolls[1]};
	return false == (std::abs(roll) > 1e-3f);
}

bool takenAlready(TTrack const *track, editor_track::chain const &line, BeyondRun const &run)
{
	return std::ranges::find(line.tracks, track) != line.tracks.end() || std::ranges::any_of(run, [track](auto const &entry) { return entry.first == track; });
}

// the first of the paths beyond not taken yet with an end at the joint, with the flag of starting there; nullptr when none
std::pair<TTrack *, bool> nextBeyond(std::vector<TTrack *> const &beyond, glm::dvec3 const &joint, editor_track::chain const &line, BeyondRun const &run)
{
	for (auto *track : beyond)
	{
		if (track == nullptr || track->m_editorremoved || track->m_paths.empty() || takenAlready(track, line, run))
			continue;
		auto const &path{track->m_paths.front()};
		if (plan_distance(path.points[segment_data::point::start], joint) < 0.01)
			return {track, true};
		if (plan_distance(path.points[segment_data::point::end], joint) < 0.01)
			return {track, false};
	}
	return {nullptr, false};
}

// the paths beyond followed out from the end of the line by where their ends lie
BeyondRun followBeyond(editor_track::chain const &line, bool const atEnd, std::vector<TTrack *> const &beyond)
{
	BeyondRun run;
	auto joint{atEnd ? line.end : line.start};
	auto next{nextBeyond(beyond, joint, line, run)};
	while (next.first != nullptr)
	{
		run.push_back(next);
		joint = next.first->m_paths.front().points[next.second ? segment_data::point::end : segment_data::point::start];
		next = nextBeyond(beyond, joint, line, run);
	}
	return run;
}

// the old cant ramp of the curve left on the straights beyond an end of the line laid again, where the line ends there without cant
// (alignment::ClearOldRamp). Beyond are the straights which were there before the line was laid, and the parts cut off them: the
// new paths aren't connected yet, so they're followed out from the end by where their ends lie. The paths changed are remembered in
// states before they change, except the parts created by this step: the undo retires those, and a state of theirs would put them back
// into the region. Returns how many changed
std::size_t clearOldRamp(editor_track::chain const &line, bool const atEnd, std::vector<TTrack *> const &beyond, std::vector<TTrack *> const &created, std::vector<std::pair<TTrack *, editor_track::state>> &states)
{
	if (line.tracks.empty() || line.forward.size() != line.tracks.size() || false == endsWithoutCant(line, atEnd))
		return 0;
	auto const run{followBeyond(line, atEnd, beyond)};
	std::vector<std::array<double, 2>> rolls;
	for (auto const &[track, outward] : run)
	{
		auto const &own{track->m_paths.front().rolls};
		std::array<double, 2> const away{outward ? std::array<double, 2>{own[0], own[1]} : std::array<double, 2>{-own[1], -own[0]}};
		rolls.push_back(away);
	}
	auto const changed{alignment::ClearOldRamp(rolls)};
	std::vector<TTrack *> cleared;
	for (std::size_t i = 0; i < changed; ++i)
	{
		auto *track{run[i].first};
		if (std::ranges::find(created, track) == created.end() && std::ranges::none_of(states, [track](auto const &entry) { return entry.first == track; }))
			states.emplace_back(track, editor_track::capture(*track));
		auto &own{track->m_paths.front().rolls};
		if (run[i].second)
			own = {static_cast<float>(rolls[i][0]), static_cast<float>(rolls[i][1])};
		else
			own = {static_cast<float>(-rolls[i][1]), static_cast<float>(-rolls[i][0])};
		cleared.push_back(track);
	}
	if (false == cleared.empty())
		editor_track::commit(cleared);
	return changed;
}

// points along the paths of the line, about spacing apart, each part of a path made of parts on its own
std::vector<glm::dvec3> linePoints(editor_track::chain const &line, double const spacing)
{
	std::vector<glm::dvec3> points;
	for (auto const *track : line.tracks)
	{
		auto const &path{track->m_paths.front()};
		auto const add = [&points, spacing](segment_data const &piece) {
			bezier const curve{piece};
			auto const steps{std::max(1, static_cast<int>(std::ceil(curve.plan_length() / spacing)))};
			for (int step = 0; step <= steps; ++step)
				points.push_back(curve.point(static_cast<double>(step) / steps));
		};
		if (path.pieces.empty())
			add(path);
		else
			std::ranges::for_each(path.pieces, add);
	}
	return points;
}

} // namespace

bool editor_mode::route_active() const
{
	return ui()->mode() == nodebank_panel::TRACK && m_track_tab == track_tab::route && false == m_route.chain.tracks.empty();
}

void editor_mode::route_recommend(alignment::vertex &Vertex) const
{
	auto sharpest{Vertex.radius};
	if (Vertex.compound)
		for (auto const &arc : Vertex.arcs)
			sharpest = std::min(sharpest, arc.radius);
	auto const recommended{alignment::recommend(m_route.design.speed, sharpest, laying_norms())};
	Vertex.cant = recommended.cant;
	// the cants of the arcs in proportion to their curvature, as the norms recommend them
	Vertex.first_cant = -1.0;
	for (auto &arc : Vertex.arcs)
		arc.cant = -1.0;
	Vertex.transition_in = recommended.transition;
	Vertex.transition_out = recommended.transition;
	alignment::recommend_between(Vertex, m_route.design.speed, laying_norms());
}

void editor_mode::route_bind_ends()
{
	auto const &chain{m_route.chain};
	auto &design{m_route.design};
	design.start = chain.start;
	design.end = chain.end;
	design.start_direction = glm::normalize(plan_of(chain.start_direction));
	design.end_direction = glm::normalize(plan_of(chain.end_direction));
	design.start_grade = grade_of(chain.start_direction);
	design.end_grade = grade_of(chain.end_direction);
	design.start_radius = chain.start_radius;
	design.end_radius = chain.end_radius;
	design.start_turn = chain.start_turn;
	design.end_turn = chain.end_turn;
	design.start_reserve = editor_track::run_reserve(editor_track::straight_beyond(chain, false, m_straights.tolerance));
	design.end_reserve = editor_track::run_reserve(editor_track::straight_beyond(chain, true, m_straights.tolerance));
}

void editor_mode::route_reset()
{
	auto &route{m_route};
	route.chain = {};
	route.error.clear();
	route.status.clear();
	route.vertex = -1;
	route.grip = -1;
	route.result = {};
	route.trace = {};
	route.clicks.clear();
	route.old_line.clear();
	route.click_states.clear();
	route.measured = -1;
	route.apart = 0.0;
	route.unlike = false;
	route.turn.reset();
	route.laid.reset();
	auto const *through{std::exchange(route.through, nullptr)};
	if (route.from == nullptr || route.to == nullptr)
		return;
	if (false == editor_track::find_chain(route.from, route.to, route.chain, route.error, true, through))
		return;
	route.through = route.chain.tracks[route.chain.tracks.size() / 2];
	if (false == route.chain.switches.empty())
		route.status = format(STR_C("The fragment runs through %zu switches along their main tracks. They move as a whole with the line, "
		                      "so they have to fall on its straights"),
		                      route.chain.switches.size());

	auto const &chain{route.chain};
	alignment::design design;
	design.norms = route.design.norms;
	design.shape = route.design.shape;
	design.transition_pieces = route.design.transition_pieces;
	design.speed = chain.velocity > 0.0 ? chain.velocity : setup_now().speed;
	route.design = design;
	route_bind_ends();
	design = route.design;

	glm::dvec2 intersection;
	if (false == alignment::collinear(design))
	{
		alignment::vertex vertex;
		vertex.radius = chain.radius > 0.0 ? std::max(10.0, std::round(chain.radius / 10.0) * 10.0) : 1000.0;
		route_recommend(vertex);
		if (alignment::tangent_intersection(design, intersection))
		{
			route.design.vertices.push_back(vertex);
		}
		else
		{
			auto const distance{plan_distance(design.start, design.end)};
			vertex.offset = distance / 3.0;
			route.design.vertices.push_back(vertex);
			route.design.vertices.push_back(vertex);
		}
	}
	route_update();
}

// the last design which could be laid taken again in place of one which can't
void editor_mode::route_back_to_laid()
{
	if (m_route.result.valid)
		return;
	auto &route{m_route};
	if (route.laid.restore(route.design))
		route.result = alignment::compute(route.design);
}

bool editor_mode::route_from_curve(TTrack &Track)
{
	editor_track::curve curve;
	if (false == editor_track::find_curve(Track, m_straights.tolerance, m_route.design.norms.gauge, curve))
	{
		m_route.chain = {};
		m_route.result = {};
		m_route.vertex = -1;
		m_route.grip = -1;
		m_route.error = STR_C("No curve here: LMB on a curve");
		return false;
	}
	m_route.from = curve.from;
	m_route.to = curve.to;
	m_route.through = &Track;
	route_reset();
	if (m_route.chain.tracks.empty())
		return false;
	auto &design{m_route.design};
	auto vertex{route_vertex_of(curve)};
	m_route.designed = curve.designed.has_value() ? 1 : 0;
	if (curve.reversals == 0)
	{
		design.vertices = {vertex};
		m_route.turn.take(design, curve.turn, m_route.chain.length);
		route_curved_ends();
	}
	else
	{
		auto const distance{plan_distance(design.start, design.end)};
		vertex.offset = distance / 3.0;
		vertex.compound = false;
		vertex.reverse_turn = false;
		design.vertices = {vertex, vertex};
		route_update();
	}
	m_route.status = format(STR_P("Curve of %zu path, turning %d deg", "Curve of %zu paths, turning %d deg", m_route.chain.tracks.size()), m_route.chain.tracks.size(), static_cast<int>(std::round(glm::degrees(curve.turn))));
	return true;
}

namespace
{

// the way the first curve of the design turns, or the last one, by the legs of the polygon
int turnOfEnd(alignment::design const &design, bool const Atend)
{
	auto const count{design.vertices.size()};
	if (count == 1)
		return cross(design.start_direction, design.end_direction) > 0.0 ? 1 : -1;
	glm::dvec2 const in{Atend ? design.vertices[count - 1].position - design.vertices[count - 2].position : design.start_direction};
	glm::dvec2 const out{Atend ? design.end_direction : design.vertices[1].position - design.vertices[0].position};
	return cross(in, out) > 0.0 ? 1 : -1;
}

} // namespace

// whether the curve at the end of the fragment goes on from the track adjoining there
bool editor_mode::route_goes_on(bool const Atend) const
{
	auto const &design{m_route.design};
	auto const radius{Atend ? design.end_radius : design.start_radius};
	if (radius <= 0.0 || radius >= 10000.0 || (Atend ? design.end_turn : design.start_turn) != turnOfEnd(design, Atend))
		return false;
	// within a tenth: the path of a switch bent into the curve approximates it at its ends, R 860 m at the start of one in R 800 m
	auto const *track{Atend ? m_route.chain.tracks.back() : m_route.chain.tracks.front()};
	auto const bend{editor_track::bend_at(*track, Atend ? m_route.chain.end : m_route.chain.start)};
	return bend.has_value() && std::abs(std::abs(bend->curvature) - 1.0 / radius) <= 0.1 / radius;
}

void editor_mode::route_curved_ends()
{
	auto &design{m_route.design};
	design.start_curved = false;
	design.end_curved = false;
	if (design.vertices.empty() || m_route.chain.tracks.empty())
	{
		route_update();
		return;
	}
	// a curve beginning right at an end of the fragment at the curvature of the track adjoining there, turning its way, goes on from it,
	// as a curve laid on from the diverging track of a switch does: laid so again, not from a straight there; so next to a switch laid
	// into the curve too. A track of R 10 km or more is a straight there, as the lay tool takes it. The way the first curve and the last
	// one turn by the legs of the polygon
	auto const count{design.vertices.size()};
	design.start_curved = route_goes_on(false);
	design.end_curved = (count > 1 || false == design.start_curved) && route_goes_on(true);
	route_update();
	// a curve read from its paths as going on from the curve adjoining it which the design can't lay along them so, as one whose arc
	// going on is too short to be read as an arc: read from a straight there, whichever of the two keeps closer to its paths
	if (design.start_curved || design.end_curved)
	{
		auto const departure = [this]() {
			TTrack *worst{nullptr};
			return m_route.result.valid ? alignment_store::deviation(m_route.result, m_route.chain.tracks, worst) : std::numeric_limits<double>::max();
		};
		auto const curved{departure()};
		if (curved > 0.25)
		{
			auto const kept{design};
			design.start_curved = false;
			design.end_curved = false;
			route_update();
			if (departure() >= curved)
			{
				design = kept;
				route_update();
			}
		}
	}
}

alignment::vertex editor_mode::route_vertex_of(editor_track::curve const &Curve) const
{
	if (Curve.designed.has_value())
		return *Curve.designed;
	alignment::vertex vertex;
	vertex.radius = Curve.radius > 0.0 ? std::max(1.0, Curve.radius) : 1000.0;
	vertex.transition_in = std::max(0.0, Curve.transition_in);
	vertex.transition_out = std::max(0.0, Curve.transition_out);
	vertex.cant = std::max(0.0, Curve.cant);
	vertex.reverse_turn = std::abs(Curve.turn) > glm::pi<double>();
	compound_from(Curve, vertex);
	return vertex;
}


// how far the design drawn departs from the paths it's read from: the farthest of the points along them from it. A design of another
// length than they have goes round somewhere they don't, which the points alone can't tell
double editor_mode::route_departure() const
{
	auto const &route{m_route};
	if (false == route.result.valid || route.result.elements.empty() || route.chain.tracks.empty())
		return std::numeric_limits<double>::max();
	std::vector<glm::dvec2> points;
	for (auto const &point : linePoints(route.chain, 2.0))
		points.push_back(plan_of(point));
	auto farthest{0.0};
	for (auto const &found : alignment::project(route.result, points))
		farthest = std::max(farthest, std::abs(found.offset));
	auto const longer{std::abs(route.result.length - route.chain.length)};
	return longer > std::max(0.5, 0.01 * route.chain.length) ? std::max(farthest, 0.5 * longer) : farthest;
}

// the plan tells the line as it lies: where the design read departs from the tracks its curves are fitted to them, and where none
// follows them the line has no curves to show
void editor_mode::route_match_tracks()
{
	auto &route{m_route};
	route.apart = route_departure();
	if (route.apart > kPlanFit && route.result.valid && false == route.turn.joined(route.design))
	{
		auto const read{route.design};
		auto const clicks{std::exchange(route.clicks, {})};
		route.old_line = linePoints(route.chain, 5.0);
		route.measured = -1;
		for (int curve = 0; curve < static_cast<int>(route.design.vertices.size()); ++curve)
			route_hold_clicks(curve);
		route_update();
		route.clicks = clicks;
		if (auto const apart{route_departure()}; apart < route.apart)
			route.apart = apart;
		else
		{
			route.design = read;
			route_update();
		}
	}
	route.unlike = route.apart > kPlanFit;
}

bool editor_mode::route_load(TTrack &Track)
{
	m_route.designed = 0;
	// a line of the model: its curves as the model has them, applied as its commands
	if (auto const *managed{model_track(&Track)})
		return route_from_model(managed->line);
	model_plan_drop();
	if (false == (m_route.single ? route_from_curve(Track) : route_from_line(Track)))
		return false;
	route_read_stored(Track);
	route_match_tracks();
	// the points clicked along the line when it was laid, wherever they're kept
	m_route.clicks = alignment_store::clicks_along(m_route.result, 3.0);
	// the paths as they are now, for the curves to keep to when nothing clicked is kept
	m_route.old_line.clear();
	if (m_route.clicks.empty())
		m_route.old_line = linePoints(m_route.chain, 5.0);
	m_route.measured = -1;
	return true;
}

// what the reading of the design kept in the scenery did, added to the status; count: the paths of the fragment
void editor_mode::route_tell_stored(bool const digitized, bool const loose, int const parts, int const skipped, std::size_t const count, std::string const &failure)
{
	if (auto &route{m_route}; digitized && route.designed == 0)
		route.status += STR_C("\nThe line is digitized now, a straight");
	else if (digitized)
		route.status += format(STR_C("\nThe line is digitized now, curves kept in the scenery: %d"), route.designed);
	else if (parts > 0)
		route.status += format(STR_C("\nThe line is digitized in parts: %d, paths left out: %d"), parts, skipped) + (failure.empty() ? std::string{} : " - " + failure);
	else if (skipped > 0 && loose && skipped < static_cast<int>(count))
		route.status += format(STR_C("\nPaths left out of the digitized line: %d"), skipped) + (failure.empty() ? std::string{} : " - " + failure);
	else if (false == failure.empty())
		route.status += STR_C("\nThe line can't be digitized: ") + failure;
	else if (route.designed > 0)
		route.status += format(STR_C("\nCurves read from the design kept in the scenery: %d"), route.designed);
	else if (false == route.design.vertices.empty())
		route.status += STR_C("\nCurves recognized from the paths, the scenery keeps no design for them");
}

// the design kept in the scenery for the fragment takes the place of the one read from the paths; its chainage is carried on
void editor_mode::route_read_stored(TTrack &Track)
{
	auto &route{m_route};
	route.departed = -1;
	route.departure = 0.0;
	route.origin = 0.0;
	if (route.chain.tracks.empty())
		return;
	auto const chain{route.chain};
	bool reversed;
	auto index{alignment_store::find(chain.start, chain.end, reversed)};
	route.departed = alignment_store::departed(chain.tracks, route.departure);
	auto const loose{std::ranges::any_of(chain.tracks, [](TTrack const *Track) { return false == alignment_store::on_track(*Track).has_value(); })};
	bool digitized{false};
	int parts{0};
	int skipped{0};
	std::string failure;
	if (index < 0 && route.departed < 0 && loose && false == route.single)
	{
		parts = digitize_parts(chain, &failure, skipped);
		if (parts == 1 && skipped == 0)
		{
			alignment_store::settle();
			index = alignment_store::find(chain.start, chain.end, reversed);
			digitized = true;
		}
		else if (parts > 0)
		{
			alignment_store::settle();
			route_from_line(Track);
			route.departed = alignment_store::departed(route.chain.tracks, route.departure);
		}
	}
	if (index >= 0 && false == reversed && false == route.single)
	{
		route_take_stored(index);
	}
	else if (auto const km{alignment_store::chainage_at(chain.start)}; km.has_value())
	{
		auto const ahead{chain.start + glm::dvec3{route.design.start_direction.x, 0.0, route.design.start_direction.y}};
		auto const further{alignment_store::chainage_at(ahead)};
		if (further.has_value() && *further > *km)
			route.origin = *km;
	}
	route_tell_stored(digitized, loose, parts, skipped, chain.tracks.size(), failure);
}

void editor_mode::route_take_stored(int const Index)
{
	auto &route{m_route};
	auto const &records{alignment_store::records()};
	if (Index < 0 || Index >= static_cast<int>(records.size()))
		return;
	auto const &stored{records[Index]};
	auto &design{route.design};
	design.vertices = stored.design.vertices;
	design.shape = stored.design.shape;
	design.speed = stored.design.speed;
	design.norms = stored.design.norms;
	design.transition_pieces = stored.design.transition_pieces;
	design.arc_piece_angle = stored.design.arc_piece_angle;
	// a curve laid going on from the curve of the track adjoining keeps going on from it, its radius the one which begins it there
	design.start_curved = stored.design.start_curved;
	design.end_curved = stored.design.end_curved;
	design.start_cant = stored.design.start_cant;
	design.end_cant = stored.design.end_cant;
	route.designed = static_cast<int>(design.vertices.size());
	route.origin = stored.origin;
	route.vertex = -1;
	route.grip = -1;
	route_update();
}

void editor_mode::render_route_stored()
{
	auto &route{m_route};
	auto km{route.origin / 1000.0};
	if (begin_fields("##routeorigin"))
	{
		field_row("Km of the start");
		if (ImGui::InputDouble("##routekm", &km, 0.0, 0.0, "%.3f"))
			route.origin = km * 1000.0;
		item_tooltip("Chainage of the start of the fragment, kept with the design in the scenery; the vertical profile of these paths counts from it");
		ImGui::EndTable();
	}
	auto const &records{alignment_store::records()};
	if (route.departed < 0 || route.departed >= static_cast<int>(records.size()) || false == scene::Layers.valid(records[route.departed].layer))
		return;
	auto const &layer{scene::Layers.layer(records[route.departed].layer).name};
	ImGui::PushTextWrapPos(0.0f);
	ImGui::TextColored(ui_style::Ink(ImVec4(1.0f, 0.7f, 0.2f, 1.0f)), STR_C("The design kept in %s for this fragment departs from its paths by up to %.2f m"), layer.c_str(), route.departure);
	ImGui::PopTextWrapPos();
	if (ImGui::SmallButton(STR_C("Take the kept design")))
	{
		route_take_stored(route.departed);
		route.status = STR_C("The kept design is loaded, applying it lays the paths by it again");
	}
	item_tooltip("Loads the design kept in the scenery in place of the one read from the paths; nothing changes until it's applied");
	ImGui::SameLine();
	if (ImGui::SmallButton(STR_C("Forget the kept design")))
	{
		alignment_store::forget(route.departed);
		alignment_store::settle();
		route.departed = -1;
		route.status = format(STR_C("The kept design will be removed from %s on save"), layer.c_str());
	}
	item_tooltip("The paths stay as they are, the scenery no longer keeps a design for them");
}

void editor_mode::route_store()
{
	auto &route{m_route};
	if (false == route.result.valid || route.chain.tracks.empty() || scene::Layers.empty())
		return;
	alignment_store::store(route.design, route.result, route.origin, alignment_store::layer_of(*route.chain.tracks.front()), "designed", 0.0, route.clicks);
	route.departed = -1;
	route.departure = 0.0;
}

bool editor_mode::digitize_drawn(std::vector<TTrack *> const &Created, bool const Alone)
{
	std::vector<TTrack *> drawn;
	for (auto *track : Created)
		if (track != nullptr && track->eType == tt_Normal && false == track->m_editorremoved && false == track->m_paths.empty())
			drawn.push_back(track);
	if (drawn.empty() || scene::Layers.empty())
		return false;
	editor_track::chain chain;
	std::string error;
	if (editor_track::find_run(*drawn.front(), kDrawnReach, chain, error) && digitize_chain(chain))
		return true;
	if (Alone && editor_track::find_chain(drawn.front(), drawn.back(), chain, error) && chain.tracks.size() == drawn.size() && digitize_chain(chain))
		return true;
	WriteLog("Editor: the drawn paths don't make a line of straights, arcs and transition curves, no design kept for them", logtype::generic);
	return false;
}

void editor_mode::digitize_all(int *Kept, int *Failed)
{
	std::set<TTrack const *> visited;
	int kept{0};
	int failed{0};
	std::string first;
	for (auto *track : simulation::Paths.sequence())
	{
		if (track == nullptr || track->m_editorremoved || track->eType != tt_Normal || track->m_paths.empty() || false == editor_track::is_supported(*track) || visited.contains(track))
			continue;
		if (alignment_store::on_track(*track).has_value())
			continue;
		editor_track::chain chain;
		if (std::string error; false == editor_track::find_run(*track, kDrawnReach, chain, error) || chain.tracks.empty())
		{
			visited.insert(track);
			continue;
		}
		visited.insert(chain.tracks.begin(), chain.tracks.end());
		std::string reason;
		kept += digitize_parts(chain, &reason, failed);
		if (first.empty())
			first = reason;
	}
	alignment_store::settle();
	if (Kept != nullptr)
		*Kept = kept;
	if (Failed != nullptr)
		*Failed = failed;
	auto text{format(STR_C("Lines digitized: %d, paths left out: %d"), kept, failed)};
	if (false == first.empty())
		text += STR_C(", the first: ") + first;
	WriteLog("Editor: " + text, logtype::generic);
	ui()->set_status(text, failed > 0);
	if (false == m_route.chain.tracks.empty())
		route_load(*m_route.chain.tracks[m_route.chain.tracks.size() / 2]);
}

int editor_mode::digitize_parts(editor_track::chain const &Chain, std::string *Reason, int &Skipped)
{
	auto const count{Chain.tracks.size()};
	if (count == 0 || std::ranges::all_of(Chain.tracks, [](TTrack const *Track) { return alignment_store::on_track(*Track).has_value(); }))
		return 0;
	TTrack *culprit{nullptr};
	std::string reason;
	if (digitize_chain(Chain, &reason, &culprit))
		return 1;
	if (count == 1)
	{
		++Skipped;
		reason = name_of(*Chain.tracks.front()) + ": " + reason;
		WriteLog("Editor: digitizing - " + reason, logtype::generic);
		if (Reason != nullptr && Reason->empty())
			*Reason = reason;
		return 0;
	}
	auto const found{static_cast<std::size_t>(std::ranges::find(Chain.tracks, culprit) - Chain.tracks.begin())};
	auto const split{found < count ? std::max<std::size_t>(1, found) : count / 2};
	int parts{0};
	for (auto const &[first, last] : {std::pair<std::size_t, std::size_t>{0, split - 1}, std::pair<std::size_t, std::size_t>{split, count - 1}})
	{
		editor_track::chain part;
		if (std::string error; editor_track::find_chain(Chain.tracks[first], Chain.tracks[last], part, error) && part.tracks.size() == last - first + 1)
			parts += digitize_parts(part, Reason, Skipped);
		else
			Skipped += static_cast<int>(last - first + 1);
	}
	return parts;
}

namespace
{

std::string nameOrNone(TTrack const *Track)
{
	return Track == nullptr || Track->name().empty() ? std::string{STR_C("(no name)")} : Track->name();
}

// the track of the chain with an end nearest to the point
TTrack *nearestTrack(editor_track::chain const &Chain, glm::dvec2 const &Point)
{
	TTrack *found{nullptr};
	double distance{std::numeric_limits<double>::max()};
	for (auto *track : Chain.tracks)
		for (auto const end : {segment_data::point::start, segment_data::point::end})
			if (auto const d{glm::distance(plan_of(track->m_paths.front().points[end]), Point)}; d < distance)
			{
				distance = d;
				found = track;
			}
	return found;
}

void tellUnfit(double const closest, TTrack *farthest, std::string *Reason, TTrack **Culprit)
{
	if (Culprit != nullptr)
		*Culprit = farthest;
	if (Reason != nullptr)
		*Reason = closest < std::numeric_limits<double>::max() ? format(STR_C("the curves read from the paths leave path %s by %.2f m"), nameOrNone(farthest).c_str(), closest) : std::string{STR_C("the paths don't make a line of straights, arcs and transition curves")};
}

// the chainage of the start of the line, carried on from the first of the designs kept along it. returns: false when one of them goes
// past the line
bool chainageCarried(alignment::result const &result, std::set<int> const &covered, double &origin)
{
	auto const &records{alignment_store::records()};
	for (auto const index : covered)
	{
		auto const &old{records[index]};
		auto const start{alignment_store::chainage_on(result, alignment_store::kept_start(old))};
		auto const end{alignment_store::chainage_on(result, alignment_store::kept_end(old))};
		if (false == start.has_value() || false == end.has_value())
			return false;
		if (index == *covered.begin() && *end > *start)
			origin = old.origin + old.from - *start;
	}
	return true;
}

} // namespace

// returns: false, with the reason, where the straights meet with no curve
bool editor_mode::digitize_vertices(editor_track::chain const &Chain, alignment::design &design, std::string *Reason, TTrack **Culprit) const
{
	auto const shape{design.shape};
	design.vertices.clear();
	for (auto const &entry : editor_track::recognize_line(Chain, m_straights.tolerance, design.norms.gauge, shape))
	{
		if (entry.kink)
		{
			if (Reason != nullptr)
				*Reason = format(STR_C("the straights meet with no curve at path %s"), nameOrNone(nearestTrack(Chain, entry.position)).c_str());
			if (Culprit != nullptr)
				*Culprit = nearestTrack(Chain, entry.position);
			return false;
		}
		auto vertex{route_vertex_of(entry.shape)};
		vertex.position = entry.position;
		design.vertices.push_back(vertex);
	}
	if (design.vertices.size() >= 2)
	{
		design.vertices.front().offset = std::max(0.0, glm::dot(design.vertices.front().position - plan_of(design.start), design.start_direction));
		design.vertices.back().offset = std::max(0.0, glm::dot(plan_of(design.end) - design.vertices.back().position, design.end_direction));
	}
	return true;
}

bool editor_mode::digitize_fit(editor_track::chain const &Chain, alignment::design &design, alignment::result &result, double &fit, std::string *Reason, TTrack **Culprit) const
{
	auto const preferred{m_route.design.shape};
	auto const other{preferred == alignment::transition_shape::clothoid ? alignment::transition_shape::cubic_parabola : alignment::transition_shape::clothoid};
	alignment::design best;
	alignment::result bestresult;
	double closest{std::numeric_limits<double>::max()};
	TTrack *farthest{nullptr};
	bool fits{false};
	for (auto const attempt : {0, 1, 2, 3})
	{
		auto const shape{attempt % 2 == 0 ? preferred : other};
		design.shape = shape;
		if (attempt == 2)
		{
			design.norms.arc_min = 0.0;
			design.norms.arc_min_factor = 0.0;
		}
		if (false == digitize_vertices(Chain, design, Reason, Culprit))
			return false;
		result = alignment::compute(design);
		if (alignment_store::follows(result, Chain.tracks))
		{
			fits = true;
			break;
		}
		TTrack *worst{nullptr};
		if (auto const away{alignment_store::deviation(result, Chain.tracks, worst)}; away < closest)
		{
			closest = away;
			farthest = worst;
			best = design;
			bestresult = result;
		}
	}
	if (false == fits && closest <= kDigitizeFit)
	{
		design = best;
		result = bestresult;
		fit = closest;
		fits = true;
	}
	if (false == fits)
	{
		tellUnfit(closest, farthest, Reason, Culprit);
		return false;
	}
	return true;
}

bool editor_mode::digitize_chain(editor_track::chain const &Chain, std::string *Reason, TTrack **Culprit) const
{
	if (Chain.tracks.empty() || scene::Layers.empty())
		return false;
	alignment::design design;
	design.norms = m_route.design.norms;
	design.transition_pieces = m_route.design.transition_pieces;
	design.arc_piece_angle = m_route.design.arc_piece_angle;
	design.speed = Chain.velocity > 0.0 ? Chain.velocity : 100.0;
	design.start = Chain.start;
	design.end = Chain.end;
	if (glm::length(plan_of(Chain.start_direction)) < 1e-9 || glm::length(plan_of(Chain.end_direction)) < 1e-9)
		return false;
	design.start_direction = glm::normalize(plan_of(Chain.start_direction));
	design.end_direction = glm::normalize(plan_of(Chain.end_direction));
	design.start_grade = grade_of(Chain.start_direction);
	design.end_grade = grade_of(Chain.end_direction);
	design.start_radius = Chain.start_radius;
	design.end_radius = Chain.end_radius;
	design.start_turn = Chain.start_turn;
	design.end_turn = Chain.end_turn;
	alignment::result result;
	double fit{0.0};
	if (false == digitize_fit(Chain, design, result, fit, Reason, Culprit))
		return false;
	auto const &records{alignment_store::records()};
	std::set<int> covered;
	for (auto const *track : Chain.tracks)
		if (auto const found{alignment_store::on_track(*track)})
			covered.insert(found->record);
	double origin{0.0};
	if (false == chainageCarried(result, covered, origin))
		return false;
	auto const layer{covered.empty() ? alignment_store::layer_of(*Chain.tracks.front()) : records[*covered.begin()].layer};
	for (auto index{covered.rbegin()}; index != covered.rend(); ++index)
		alignment_store::forget(*index);
	alignment_store::store(design, result, origin, layer, "drawn", fit);
	return true;
}

bool editor_mode::route_from_line(TTrack &Track)
{
	auto &route{m_route};
	editor_track::chain run;
	if (false == editor_track::find_run(Track, kLineReach, run, route.error))
		return false;
	route.from = run.tracks.front();
	route.to = run.tracks.back();
	route.through = &Track;
	route_reset();
	if (route.chain.tracks.empty())
		return false;
	auto &design{route.design};
	auto const found{editor_track::recognize_line(route.chain, m_straights.tolerance, design.norms.gauge, design.shape)};
	route.designed = 0;
	if (false == found.empty())
	{
		design.vertices.clear();
		for (auto const &entry : found)
		{
			alignment::vertex vertex;
			if (entry.kink)
			{
				vertex.radius = std::max(10.0, std::round(alignment::recommend(design.speed, 1000.0, design.norms).radius_min / 10.0) * 10.0);
				vertex.transition_in = 0.0;
				vertex.transition_out = 0.0;
				vertex.cant = 0.0;
			}
			else
				vertex = route_vertex_of(entry.shape);
			if (false == entry.kink && entry.shape.designed.has_value())
				++route.designed;
			vertex.position = entry.position;
			design.vertices.push_back(vertex);
		}
		if (design.vertices.size() >= 2)
		{
			design.vertices.front().offset = std::max(0.0, glm::dot(design.vertices.front().position - plan_of(design.start), design.start_direction));
			design.vertices.back().offset = std::max(0.0, glm::dot(plan_of(design.end) - design.vertices.back().position, design.end_direction));
		}
		auto const halved{found.size() == 1 && false == found.front().kink && route.turn.take(design, found.front().shape.turn, route.chain.length)};
		route_curved_ends();
		if (false == halved)
			route.turn.recognise(design, route.result);
	}
	route.status = format(STR_P("Line of %zu path, %.0f m, %zu vertices", "Line of %zu paths, %.0f m, %zu vertices", route.chain.tracks.size()), route.chain.tracks.size(), route.chain.length, design.vertices.size());
	return true;
}

void editor_mode::route_apply()
{
	m_route.error.clear();
	if (model_plan_apply())
		return;
	// old tracks made a line of the model, with the editing on the model
	std::string oldway;
	if (model_plan_convert(oldway))
		return;
	route_lay();
	if (false == oldway.empty())
		m_route.status += (m_route.status.empty() ? "" : "\n") + oldway;
	if (false == m_route.error.empty())
		refused(m_route.error);
}

struct editor_mode::route_again
{
	int shape;
	glm::dvec3 press;
	glm::dvec3 release;
	std::string name;
	std::vector<std::string> names; // of the switches at the press and at the release
};

// the line being laid again: the edges of the fragment, how far its curves take over the straights beyond them, and the paths as they
// were, for the undo
struct editor_mode::route_relay
{
	void undo() const;
	std::size_t clear_ramps(std::vector<TTrack *> &beyond);

	TTrack *from{nullptr};
	TTrack *to{nullptr};
	double startextension{0.0};
	double endextension{0.0};
	std::vector<std::pair<TTrack *, editor_track::state>> states;
	std::vector<TTrack *> created;
};

// takes back what was done before the paths were re-laid
void editor_mode::route_relay::undo() const
{
	for (auto *track : created)
		editor_track::retire(*track);
	for (auto entry = states.rbegin(); entry != states.rend(); ++entry)
	{
		editor_track::apply(*entry->first, entry->second);
		editor_track::commit({entry->first});
	}
}

// the cant ramp of the old curve on the straights beyond the line, now ending without cant there, would be a step at its ends: off
// the straights and the parts cut off them
std::size_t editor_mode::route_relay::clear_ramps(std::vector<TTrack *> &beyond)
{
	beyond.insert(beyond.end(), created.begin(), created.end());
	std::size_t cleared{0};
	std::string unread;
	if (editor_track::chain laid; editor_track::find_chain(from, to, laid, unread, true))
		for (auto const atend : {false, true})
			cleared += clearOldRamp(laid, atend, beyond, created, states);
	return cleared;
}

namespace
{

bool endsAt(TTrack const &track, glm::dvec3 const &Point)
{
	return std::ranges::any_of(std::array{segment_data::point::start, segment_data::point::end}, [&track, &Point](segment_data::point const Which) { return plan_distance(track.m_paths.front().points[Which], Point) < 0.01; });
}

TTrack *trackEndingAt(glm::dvec3 const &Point)
{
	for (auto *track : simulation::Paths.sequence())
		if (track != nullptr && false == track->m_editorremoved && track->eType == tt_Normal && false == track->m_paths.empty() && endsAt(*track, Point))
			return track;
	return nullptr;
}

// of a point the new line passes that far from
ImU32 departure_colour(double const Departure)
{
	if (Departure <= 0.1)
		return IM_COL32(90, 220, 110, 255);
	return Departure <= 0.3 ? IM_COL32(255, 200, 60, 255) : IM_COL32(255, 90, 70, 255);
}

} // namespace

// a line which ends on a switch of a crossover would be laid again only up to it, the crossover left on a kink
bool editor_mode::route_ends_on_crossover(TTrack const &track, glm::dvec3 const &end)
{
	auto &route{m_route};
	for (auto const &[other, point] : editor_track::connected_points(track, end))
		if (other != nullptr && other->eType == tt_Switch && crossover_of(*other).has_value())
		{
			route.error = format(STR_C("The line ends on the switch %s of a crossover: move the crossover off the curve or take it out, change both lines, then lay it again"), other->name().c_str());
			return true;
		}
	return false;
}

std::vector<editor_mode::route_again> editor_mode::route_crossovers(std::span<TTrack *const> const switches)
{
	std::vector<route_again> crossovers;
	std::vector<TTrack const *> seen;
	for (auto const *switchtrack : switches)
	{
		auto const crossover{crossover_of(*switchtrack)};
		if (false == crossover.has_value() || std::ranges::find(seen, crossover->first) != seen.end())
			continue;
		seen.push_back(crossover->first);
		// the press on this line, the release on the other one
		auto *here{crossover->first == switchtrack ? crossover->first : crossover->second};
		auto *there{here == crossover->first ? crossover->second : crossover->first};
		crossovers.emplace_back(route_again{crossover_template(crossover->record), here->m_paths.front().points[segment_data::point::start], there->m_paths.front().points[segment_data::point::start], crossover->first->name(), {here->name(), there->name()}});
	}
	return crossovers;
}

void editor_mode::route_take_out_crossovers(std::span<TTrack *const> const switches)
{
	std::vector<std::pair<TTrack *, editor_track::state>> states;
	std::vector<TTrack *> created;
	std::vector<TTrack *> removed;
	// the designs of the outer tracks come down with the lifts taken back, an undo puts them back
	profile_library_load();
	auto library{m_profiles};
	bool lifted{false};
	for (auto const *switchtrack : switches)
		if (auto const crossover{crossover_of(*switchtrack)})
		{
			TTrack *first{nullptr};
			TTrack *second{nullptr};
			lifted = lifted || crossover->record.lifted();
			take_out_crossover(*crossover, states, created, removed, first, second);
		}
	switch_store::follow();
	push_track_snapshot(std::move(states), std::move(created), std::move(removed));
	records_to_history();
	if (lifted)
		profiles_to_history(std::move(library));
}

// the line between the same points again: taking the lift back may have cut its paths
void editor_mode::route_refresh_chain()
{
	auto &route{m_route};
	auto *start{trackEndingAt(route.chain.start)};
	auto *finish{trackEndingAt(route.chain.end)};
	editor_track::chain refreshed;
	std::string error;
	if (start != nullptr && finish != nullptr && editor_track::find_chain(start, finish, refreshed, error, true))
	{
		route.from = start;
		route.to = finish;
		route.chain = refreshed;
	}
}

// the names of the crossovers laid again on the new line, and of the ones left out, which don't fit it
std::pair<std::string, std::string> editor_mode::route_put_crossovers_back(std::vector<route_again> const &crossovers)
{
	auto &route{m_route};
	std::string back;
	std::string left;
	for (auto const &crossover : crossovers)
	{
		// the new line moved sideways: the press onto it, the release onto the other line
		if (lay_crossover(crossover.shape, crossover.press, crossover.release, 30.0, crossover.names))
		{
			join_last_steps();
			back += (back.empty() ? "" : ", ") + crossover.name;
		}
		else
		{
			left += (left.empty() ? "" : ", ") + crossover.name;
			route.crossovers_out.emplace_back(crossover.shape, crossover.press, crossover.release, crossover.name, crossover.names);
		}
	}
	return {back, left};
}

// true when the line needs no laying after it: it was laid here with its crossovers taken out, or it can't be laid
bool editor_mode::route_lay_crossovers(editor_track::chain const &chain)
{
	auto &route{m_route};
	for (auto const &end : {chain.start, chain.end})
		for (auto const *track : chain.tracks)
			if (route_ends_on_crossover(*track, end))
				return true;
	std::vector<TTrack *> switches;
	for (auto const &passage : chain.switches)
		switches.push_back(passage.track);
	if (auto const crossovers{route_crossovers(switches)}; false == crossovers.empty())
	{
		auto const tab{m_track_tab};
		route_take_out_crossovers(switches);
		show_track_tab(tab);
		route_refresh_chain();
		route.relaying = true;
		// the last step, not their number: a full history drops one for each it takes
		auto const step{history_state().first};
		route_apply();
		route.relaying = false;
		if (history_state().first == step)
		{
			undo_last();
			return true;
		}
		join_last_steps();
		auto const [back, left]{route_put_crossovers_back(crossovers)};
		show_track_tab(tab);
		if (false == back.empty())
			route.status += "\n" + format(STR_C("Crossovers laid again on the new line: %s"), back.c_str());
		if (false == left.empty())
			route.status += "\n" + format(STR_C("Crossovers taken out which don't fit the new line, lay them again: %s"), left.c_str());
		return true;
	}
	return false;
}

void editor_mode::route_cut_failed(editor_track::chain const &before, editor_track::chain const &chain, route_relay const &step, bool const found, double const startoff, double const endoff, std::string const &error)
{
	auto &route{m_route};
	auto const *from{step.from};
	auto const *to{step.to};
	auto const startextension{step.startextension};
	auto const endextension{step.endextension};
	auto const startrun{editor_track::straight_beyond(before, false, m_straights.tolerance)};
	auto const endrun{editor_track::straight_beyond(before, true, m_straights.tolerance)};
	WriteLog(format("editor: cutting the straights failed: found %d, start %.2f m off (extension %.2f, run %zu paths %.2f m), end %.2f m off (extension %.2f, run %zu paths %.2f m), chain %zu paths, from %s, to %s, error '%s'", found ? 1 : 0, startoff,
	                startextension, startrun.tracks.size(), startrun.length, endoff, endextension, endrun.tracks.size(), endrun.length, chain.tracks.size(), from != nullptr ? from->name().c_str() : "-", to != nullptr ? to->name().c_str() : "-", error.c_str()));
	step.undo();
	route.error = error.empty() ? std::string{STR_C("The straight beside the curve can't be shortened there: make the radius smaller, or move the curve away from the end of that straight")} : error;
}

// the straights beyond the ends cut where the curves of the design take them over. returns: false, all of it taken back, when they can't be
bool editor_mode::route_cut_straights(editor_track::chain &chain, route_relay &step)
{
	auto &route{m_route};
	auto &[from, to, startextension, endextension, states, created]{step};
	if (startextension > 0.0 || endextension > 0.0)
	{
		auto const before{chain};
		if (startextension > 0.0)
			from = editor_track::take_straight(editor_track::straight_beyond(before, false, m_straights.tolerance), from, before.start, route.result.start, states, created);
		if (endextension > 0.0)
			to = editor_track::take_straight(editor_track::straight_beyond(before, true, m_straights.tolerance), to, before.end, route.result.end, states, created);
		std::string error;
		auto const found{editor_track::find_chain(from, to, chain, error, true, before.tracks[before.tracks.size() / 2])};
		auto const startoff{found && startextension > 0.0 ? plan_distance(chain.start, route.result.start) : 0.0};
		if (auto const endoff{found && endextension > 0.0 ? plan_distance(chain.end, route.result.end) : 0.0}; false == found || startoff > 5.0 || endoff > 5.0)
		{
			route_cut_failed(before, chain, step, found, startoff, endoff, error);
			return false;
		}
		if (false == tracks_editable(chain.tracks, route.error))
		{
			step.undo();
			return false;
		}
	}
	return true;
}

bool editor_mode::route_relay_paths(editor_track::chain const &chain, route_relay &step, std::vector<TTrack *> &relaid)
{
	auto const &route{m_route};
	auto &to{step.to};
	auto &states{step.states};
	auto const &created{step.created};
	// the parts cut off the straights by this step are left out: the undo retires them, a state of theirs would put them back
	for (auto *track : chain.tracks)
		if (std::ranges::find(created, track) == created.end() && std::ranges::none_of(states, [track](auto const &Entry) { return Entry.first == track; }))
			states.emplace_back(track, editor_track::capture(*track));
	if (chain.switches.empty())
	{
		std::vector<std::size_t> intervals;
		auto pieces{alignment::pieces_at(route.result, route.design, chain.tracks.size(), editor_track::chain_joints(chain), intervals)};
		if (pieces.empty())
		{
			step.undo();
			m_route.error = alignment::refusal(route.result.length);
			return false;
		}
		editor_track::keep_heights(chain, pieces);
		relaid = editor_track::relay(chain, pieces, &to, &intervals);
	}
	else if (false == route_relay_through_switches(chain, states, relaid, to))
	{
		step.undo();
		return false;
	}
	return true;
}

void editor_mode::route_take_ends(route_relay const &step)
{
	auto &route{m_route};
	route.from = step.from;
	route.to = step.to;
	editor_track::find_chain(route.from, route.to, route.chain, route.error, true, route.through);
	if (step.startextension > 0.0 || step.endextension > 0.0)
	{
		route_bind_ends();
		if (auto &vertices{route.design.vertices}; vertices.size() >= 2)
		{
			vertices.front().offset += step.startextension;
			vertices.back().offset += step.endextension;
		}
		route_update();
	}
}

void editor_mode::route_tell_laid(route_relay const &step, std::size_t const count, std::size_t const added, std::size_t const cleared)
{
	auto &route{m_route};
	auto const startextension{step.startextension};
	auto const endextension{step.endextension};
	route.status = added > 0 ? format(STR_P("Re-laid %zu path, added %zu", "Re-laid %zu paths, added %zu", count), count, added) : format(STR_P("Re-laid %zu path", "Re-laid %zu paths", count), count);
	if (startextension > 0.0 || endextension > 0.0)
		route.status += format(STR_C(", the curve took over %.2f / %.2f m of the adjoining straights"), startextension, endextension);
	if (cleared > 0)
		route.status += format(STR_P(", the old cant ramp cleared from the straights beyond: %zu path", ", the old cant ramp cleared from the straights beyond: %zu paths", cleared), cleared);
	route.status += infra_carried_note();
}

// the crossovers taken out before which fit the lines now
void editor_mode::route_retry_crossovers()
{
	if (auto &route{m_route}; false == route.relaying && false == route.crossovers_out.empty())
	{
		auto const tab{m_track_tab};
		std::string back;
		for (auto out{route.crossovers_out.begin()}; out != route.crossovers_out.end();)
			if (lay_crossover(out->shape, out->press, out->release, 30.0, out->names))
			{
				join_last_steps();
				back += (back.empty() ? "" : ", ") + out->name;
				out = route.crossovers_out.erase(out);
			}
			else
				++out;
		show_track_tab(tab);
		if (false == back.empty())
			route.status += "\n" + format(STR_C("Crossovers laid again on the new line: %s"), back.c_str());
	}
}

// the straights beside the fragment can't be cut: its curves made smaller, to fit between its own ends
void editor_mode::route_lay_within()
{
	auto &route{m_route};
	auto const kept{route.design};
	if (kept.start_reserve <= 0.0 && kept.end_reserve <= 0.0)
		return;
	auto const error{std::exchange(route.error, {})};
	route.design.start_reserve = 0.0;
	route.design.end_reserve = 0.0;
	route_update();
	if (route.result.valid)
		route_lay();
	if (false == route.result.valid || false == route.error.empty())
	{
		route.design = kept;
		route_update();
		route.error = error;
		return;
	}
	route.status += STR_C("\nThe curve is laid smaller: the straight beside it can't be shortened there");
}

void editor_mode::route_lay()
{
	auto &route{m_route};
	route.status.clear();
	m_infra_carried.clear();
	if (false == route.result.valid || route.chain.tracks.empty())
		return;
	editor_track::chain chain;
	if (false == editor_track::find_chain(route.from, route.to, chain, route.error, true, route.through))
		return;
	if (glm::distance(chain.start, route.chain.start) > 1e-3 || glm::distance(chain.end, route.chain.end) > 1e-3)
	{
		route.error = STR_C("The fragment changed since it was selected, select it again");
		return;
	}
	auto involved{chain.tracks};
	for (auto const &passage : chain.switches)
		involved.push_back(passage.track);
	if (false == tracks_editable(involved, route.error))
		return;
	// the crossovers of the line can't be moved as their switches are: they're taken out, the line laid again, and they go back
	// where they were, onto the new line
	if (false == route.relaying && route_lay_crossovers(chain))
		return;

	route_relay step;
	step.from = route.from;
	step.to = route.to;
	// the straights beyond the ends as they are before the line is laid, for the old cant ramp to be cleared off them afterwards
	std::vector<TTrack *> beyond;
	for (auto const atend : {false, true})
		std::ranges::copy(editor_track::straight_beyond(chain, atend, m_straights.tolerance).tracks, std::back_inserter(beyond));
	step.startextension = route.result.start_extension;
	step.endextension = route.result.end_extension;
	if (false == route_cut_straights(chain, step))
	{
		route_lay_within();
		return;
	}
	std::vector<TTrack *> relaid;
	if (false == route_relay_paths(chain, step, relaid))
		return;
	// the straights were cut along their own direction, the curve ends where the design says: the ends are brought together
	auto const added{relaid.size()};
	auto const cleared{step.clear_ramps(beyond)};
	step.created.insert(step.created.end(), relaid.begin(), relaid.end());
	push_track_snapshot(std::move(step.states), std::move(step.created));

	route_take_ends(step);
	route_store();
	records_to_history();
	route_tell_laid(step, chain.tracks.size(), added, cleared);
	route_retry_crossovers();
	WriteLog("Editor: route design - " + route.status, logtype::generic);
}

namespace
{

// a switch of the line, where it goes along the new one
struct SwitchPlacement
{
	TTrack *track;
	double from;
	double length; // chainage along the new line
	glm::dvec3 entry; // of the main track, where the chain comes in
	double angle;
};

// the new line cut at the switches and at the joints of the old paths
struct LineIntervals
{
	void addPart(std::vector<double> const &inner, std::size_t const part, std::size_t const first, std::size_t const last);

	std::vector<double> breaks;
	std::vector<std::size_t> counts;
	std::vector<std::pair<int, int>> owners; // of each interval: the part, -1 for none, and its path, -1 for any
};

// chainages of the switches along the old line, and its length; the switches keep their distance from the nearer end of the chain
std::vector<double> switchStarts(editor_track::chain const &Chain, double &oldlength)
{
	double before{0.0};
	std::vector<double> starts;
	std::size_t next{0};
	for (std::size_t i = 0; i <= Chain.tracks.size(); ++i)
	{
		for (; next < Chain.switches.size() && Chain.switches[next].before == i; ++next)
		{
			starts.push_back(before);
			before += bezier{Chain.switches[next].track->m_paths.front()}.plan_length();
		}
		if (i < Chain.tracks.size())
			before += bezier{Chain.tracks[i]->m_paths.front()}.plan_length();
	}
	oldlength = before;
	return starts;
}

// returns: false, with the reason, when a switch doesn't fall on the designed line
bool placeSwitches(editor_track::chain const &Chain, alignment::result const &result, std::vector<double> const &starts, double const oldlength, std::vector<SwitchPlacement> &placements, std::vector<double> &ends, std::string &error)
{
	auto const name = [](TTrack const *Track) { return name_of(*Track); };
	auto const plan = [](glm::dvec3 const &Vector) { return glm::normalize(plan_of(Vector)); };
	for (std::size_t k = 0; k < Chain.switches.size(); ++k)
	{
		auto const &passage{Chain.switches[k]};
		auto const &main{passage.track->m_paths.front()};
		auto const length{bezier{main}.plan_length()};
		auto const from{starts[k] + length * 0.5 < oldlength * 0.5 ? starts[k] : result.length - (oldlength - starts[k])};
		if (from < 0.0 || from + length > result.length || (false == ends.empty() && from < ends.back() - 0.01))
		{
			error = format(STR_C("The switch %s doesn't fit on the designed line"), name(passage.track).c_str());
			return false;
		}
		auto const entry{main.points[passage.forward ? segment_data::point::start : segment_data::point::end]};
		auto const exit{main.points[passage.forward ? segment_data::point::end : segment_data::point::start]};
		bezier const curve{main};
		auto const direction{passage.forward ? plan(curve.first(0.0)) : -plan(curve.first(1.0))};
		auto const first{alignment::evaluate(result, from)};
		auto const last{alignment::evaluate(result, from + length)};
		auto const angle{signed_angle(direction, plan(first.direction))};
		// where the other end of the main track goes, set against the line
		auto const moved{plan_of(first.position) + turned(plan_of(exit - entry), angle)};
		if (auto const departure{glm::distance(moved, plan_of(last.position))}; departure > 0.02)
		{
			error = format(STR_C("The switch %s would leave the designed line by %.2f m at its other end: it lies in a curve of the design. "
			                     "Move the vertices so that the switch falls on a straight"),
			                     name(passage.track).c_str(), departure);
			return false;
		}
		placements.emplace_back(passage.track, from, length, entry, angle);
		ends.push_back(from);
		ends.push_back(from + length);
	}
	return true;
}

void LineIntervals::addPart(std::vector<double> const &inner, std::size_t const part, std::size_t const first, std::size_t const last)
{
	if (last - first > 1 && inner.size() + 1 == last - first)
		for (std::size_t j = 0; j < last - first; ++j)
		{
			if (j > 0)
				breaks.push_back(inner[j - 1]);
			counts.push_back(1);
			owners.emplace_back(static_cast<int>(part), static_cast<int>(j));
		}
	else
	{
		counts.push_back(last - first);
		owners.emplace_back(static_cast<int>(part), -1);
	}
}

// the regular parts between the switches, cut at the joints of their paths set square onto the new line where they follow one
// another along it, else one interval each; the switches taking the ones between
LineIntervals cutLine(editor_track::chain const &Chain, alignment::result const &result, std::vector<editor_track::chain> const &parts, std::vector<double> const &ends, std::size_t &part)
{
	LineIntervals cut;
	auto &[breaks, counts, owners]{cut};
	for (std::size_t k = 0; k <= Chain.switches.size(); ++k)
	{
		auto const first{k == 0 ? std::size_t{0} : Chain.switches[k - 1].before};
		if (auto const last{k == Chain.switches.size() ? Chain.tracks.size() : Chain.switches[k].before}; last > first && part < parts.size())
		{
			auto const inner{alignment::breaks_at(result, editor_track::chain_joints(parts[part]), k == 0 ? 0.0 : ends[2 * k - 1], k == Chain.switches.size() ? result.length : ends[2 * k])};
			cut.addPart(inner, part, first, last);
			++part;
		}
		else
		{
			counts.push_back(last - first);
			owners.emplace_back(-1, -1);
		}
		if (k < Chain.switches.size())
		{
			breaks.push_back(ends[2 * k]);
			breaks.push_back(ends[2 * k + 1]);
			counts.push_back(1);
			owners.emplace_back(-1, -1);
		}
	}
	return cut;
}

// the pieces of each part of the line between the switches, paths: of each of them, its path, where its joints cut the line. returns:
// false when a part has less pieces than paths
bool groupPieces(std::vector<segment_data> const &pieces, std::vector<std::size_t> const &intervals, std::vector<std::pair<int, int>> const &owners, std::vector<editor_track::chain> const &parts, std::vector<std::vector<segment_data>> &groups, std::vector<std::vector<std::size_t>> &paths)
{
	for (std::size_t i = 0; i < pieces.size() && i < intervals.size(); ++i)
		if (intervals[i] < owners.size() && owners[intervals[i]].first >= 0)
		{
			auto const &[owner, path]{owners[intervals[i]]};
			groups[owner].push_back(pieces[i]);
			if (path >= 0)
				paths[owner].push_back(static_cast<std::size_t>(path));
		}
	for (std::size_t i = 0; i < parts.size(); ++i)
		if (groups[i].size() < parts[i].tracks.size())
			return false;
	return true;
}

void rememberState(TTrack *Track, std::vector<std::pair<TTrack *, editor_track::state>> &States)
{
	if (std::ranges::none_of(States, [&Track](auto const &Entry) { return Entry.first == Track; }))
		States.emplace_back(Track, editor_track::capture(*Track));
}

void moveSwitch(SwitchPlacement const &place, editor_track::chain const &Chain, alignment::result const &result, std::vector<std::pair<TTrack *, editor_track::state>> &States)
{
	auto joints{editor_track::joints(*place.track)};
	std::erase_if(joints, [&Chain](editor_track::joint const &Joint) { return std::ranges::find(Chain.tracks, Joint.other) != Chain.tracks.end(); });
	rememberState(place.track, States);
	std::vector changed{place.track};
	for (auto const &joint : joints)
	{
		rememberState(joint.other, States);
		if (std::ranges::find(changed, joint.other) == changed.end())
			changed.push_back(joint.other);
	}
	// the heights stay, the paths between the switches keep theirs too
	auto target{alignment::evaluate(result, place.from).position};
	target.y = place.entry.y;
	editor_track::place(*place.track, place.entry, target, place.angle);
	editor_track::follow(*place.track, joints);
	editor_track::commit(changed);
}

} // namespace

// the switches of the chain are moved as a whole onto the designed line, the regular paths between them re-laid
bool editor_mode::route_relay_through_switches(editor_track::chain const &Chain, std::vector<std::pair<TTrack *, editor_track::state>> &States, std::vector<TTrack *> &Created, TTrack *&Last)
{
	auto &route{m_route};
	auto const &result{route.result};
	double oldlength{0.0};
	auto const starts{switchStarts(Chain, oldlength)};
	std::vector<SwitchPlacement> placements;
	std::vector<double> ends; // of the switches along the new line
	if (false == placeSwitches(Chain, result, starts, oldlength, placements, ends, route.error))
		return false;
	auto const parts{editor_track::chain_parts(Chain)};
	std::size_t part{0};
	auto const cut{cutLine(Chain, result, parts, ends, part)};
	if (part != parts.size())
	{
		route.error = STR_C("The paths between the switches can't be read as a chain");
		return false;
	}
	std::vector<std::size_t> intervals;
	auto const pieces{alignment::pieces(result, route.design, 0, cut.breaks, cut.counts, &intervals)};
	if (pieces.empty())
	{
		route.error = alignment::refusal(result.length);
		return false;
	}
	std::vector<std::vector<segment_data>> groups(parts.size());
	std::vector<std::vector<std::size_t>> paths(parts.size()); // of each piece of a part, its path, where its joints cut the line
	if (false == groupPieces(pieces, intervals, cut.owners, parts, groups, paths))
	{
		route.error = STR_C("The designed line between the switches is too short for the paths there");
		return false;
	}

	// all checked, the changes go in
	for (auto const &place : placements)
		moveSwitch(place, Chain, result, States);
	for (std::size_t i = 0; i < parts.size(); ++i)
	{
		auto group{groups[i]};
		editor_track::keep_heights(parts[i], group);
		TTrack *last{nullptr};
		auto const added{editor_track::relay(parts[i], group, &last, paths[i].size() == group.size() ? &paths[i] : nullptr)};
		if (last != nullptr && parts[i].tracks.back() == Chain.tracks.back())
			Last = last;
		Created.insert(Created.end(), added.begin(), added.end());
	}
	return true;
}

glm::dvec3 editor_mode::route_vertex_position(int const Vertex) const
{
	auto const &design{m_route.design};
	auto const &result{m_route.result};
	auto const count{static_cast<int>(design.vertices.size())};
	glm::dvec2 const start{design.start.x, design.start.z};
	glm::dvec2 const end{design.end.x, design.end.z};
	glm::dvec2 position;
	if (Vertex < static_cast<int>(result.vertices.size()) && false == result.vertices.empty())
		position = result.vertices[Vertex];
	else if (count == 1)
	{
		if (false == alignment::tangent_intersection(design, position))
			position = (start + end) * 0.5;
	}
	else if (Vertex == 0)
		position = start + glm::normalize(design.start_direction) * design.vertices.front().offset;
	else if (Vertex == count - 1)
		position = end - glm::normalize(design.end_direction) * design.vertices.back().offset;
	else
		position = design.vertices[Vertex].position;

	auto const height{Vertex < static_cast<int>(result.vertex_elevations.size()) ? result.vertex_elevations[Vertex] : design.start.y + (design.end.y - design.start.y) * (Vertex + 1) / (count + 1.0)};
	return {position.x, height, position.y};
}

bool editor_mode::route_hit(int &Vertex, int &Grip) const
{
	if (false == route_active() || m_route.unlike)
		return false;
	screen_projection const projection;
	float best = kHandleRadius * kHandleRadius;
	int hit{-1};
	for (int i = 0; i < static_cast<int>(m_route.design.vertices.size()); ++i)
	{
		if (auto const distance{projection.mouse_distance2(route_vertex_position(i))}; distance < best)
		{
			best = distance;
			hit = i;
		}
	}
	int griphit{-1};
	for (int i = 0; i < static_cast<int>(m_route.result.vertex_chainages.size()) && m_route.result.length > 0.0; ++i)
	{
		if (auto const distance{projection.mouse_distance2(alignment::evaluate(m_route.result, m_route.result.vertex_chainages[i]).position)}; distance < best)
		{
			best = distance;
			griphit = i;
			hit = -1;
		}
	}
	Vertex = hit;
	Grip = griphit;
	return hit >= 0 || griphit >= 0;
}

void editor_mode::route_show_curve(double const From, double const To)
{
	auto const &result{m_route.result};
	if (result.elements.empty() || To <= From)
		return;
	glm::dvec3 low{std::numeric_limits<double>::max()};
	glm::dvec3 high{std::numeric_limits<double>::lowest()};
	for (int i = 0; i <= 32; ++i)
	{
		auto const point{alignment::evaluate(result, From + (To - From) * i / 32.0).position};
		low = glm::min(low, point);
		high = glm::max(high, point);
	}
	auto const along{plan_of(alignment::evaluate(result, (From + To) * 0.5).direction)};
	auto const flat{glm::length(along) > 1e-9 ? glm::normalize(along) : glm::dvec2{0.0, 1.0}};
	// from above, leaning a little along the line, the whole curve in sight
	auto const look{glm::normalize(glm::dvec3{flat.x * 0.45, -1.0, flat.y * 0.45})};
	auto const extent{std::max(high.x - low.x, high.z - low.z)};
	fly_to((low + high) * 0.5, look, std::clamp(extent * 1.2, 60.0, 3000.0));
}

// the element i, of the curve in focus as the ones in own are, added to found when it's of the part in focus
void editor_mode::route_take_focused(alignment::element const &element, std::vector<double> const &radii, std::vector<std::size_t> const &own, std::size_t const i, std::vector<std::size_t> &found) const
{
	using part = route_design::curve_focus::part;
	auto const &focus{m_route.focus};
	auto const same = [](double const A, double const B) { return std::abs(A - B) <= 1e-6 * std::max(std::abs(A), std::abs(B)) + 1e-12; };
	auto const [start, end] {alignment::end_curvatures(element)};
	auto const arc{static_cast<std::size_t>(focus.arc)};
	switch (focus.what)
	{
	case part::entry: if (i == own.front() && start == 0.0 && end > 0.0) found.push_back(i); break;
	case part::exit: if (i == own.back() && end == 0.0 && start > 0.0) found.push_back(i); break;
	case part::bend: if (arc < radii.size() && radii[arc] > 0.0 && same(start, 1.0 / radii[arc]) && same(end, start)) found.push_back(i); break;
	case part::between:
		if (arc >= 1 && arc < radii.size() && radii[arc] > 0.0 && radii[arc - 1] > 0.0 && same(start, 1.0 / radii[arc - 1]) && same(end, 1.0 / radii[arc]))
			found.push_back(i);
		break;
	default: break;
	}
}

std::vector<std::size_t> editor_mode::route_focused() const
{
	using part = route_design::curve_focus::part;
	auto const &focus{m_route.focus};
	auto const &result{m_route.result};
	std::vector<std::size_t> own;
	if (focus.vertex < 0)
		return own;
	for (std::size_t i = 0; i < result.elements.size(); ++i)
		if (result.elements[i].vertex == focus.vertex && result.elements[i].length > 1e-6)
			own.push_back(i);
	if (own.empty() || focus.what == part::whole)
		return own;
	// the arcs of a compound curve found by the curvature at the start and at the end of each element and their radii
	std::vector<double> radii;
	for (auto const &curve : result.curves)
		if (curve.vertex == focus.vertex)
			radii = curve.radii.size() > 1 ? curve.radii : std::vector<double>{curve.radius};
	std::vector<std::size_t> found;
	for (auto const i : own)
		route_take_focused(result.elements[i], radii, own, i, found);
	// a part of no length, the arc of two transition curves meeting say, shows the whole curve
	return found.empty() ? own : found;
}

std::vector<glm::dvec3> const &editor_mode::route_kept_points() const
{
	return m_route.clicks.empty() ? m_route.old_line : m_route.clicks;
}

void editor_mode::route_measure_clicks()
{
	auto &route{m_route};
	if (route.measured == route.revision)
		return;
	route.measured = route.revision;
	route.click_states.clear();
	auto const &result{route.result};
	auto const &kept{route_kept_points()};
	if (kept.empty() || false == result.valid)
		return;
	std::vector<glm::dvec2> plan;
	for (auto const &click : kept)
		plan.push_back(plan_of(click));
	auto const projections{alignment::project(result, plan)};
	auto const count{static_cast<int>(route.design.vertices.size())};
	for (std::size_t i = 0; i < plan.size() && i < projections.size(); ++i)
	{
		route_design::click_state state;
		state.offset = projections[i].offset;
		// the curve nearest along the line, as the points traced in the plan go to their curves
		for (int k = 0; k < count && k < static_cast<int>(result.vertex_chainages.size()); ++k)
			if (state.vertex < 0 || std::abs(result.vertex_chainages[k] - projections[i].chainage) < std::abs(result.vertex_chainages[state.vertex] - projections[i].chainage))
				state.vertex = k;
		for (int k = 0; k < count && false == state.corner; ++k)
			state.corner = plan_distance(kept[i], route_vertex_position(k)) < 0.05;
		route.click_states.push_back(state);
	}
}

std::vector<glm::dvec2> editor_mode::route_clicks_of(int const Vertex) const
{
	auto const &route{m_route};
	auto const &kept{route_kept_points()};
	std::vector<glm::dvec2> points;
	for (std::size_t i = 0; i < route.click_states.size() && i < kept.size(); ++i)
	{
		auto const &state{route.click_states[i]};
		// a point clicked far off the line belongs to none of its curves
		if (state.vertex == Vertex && false == state.corner && std::abs(state.offset) <= 3.0)
			points.push_back(plan_of(kept[i]));
	}
	return points;
}

bool editor_mode::route_hold_clicks(int const Vertex)
{
	auto &route{m_route};
	route_measure_clicks();
	auto const points{route_clicks_of(Vertex)};
	if (points.size() < 3 || Vertex < 0 || Vertex >= static_cast<int>(route.design.vertices.size()))
		return false;
	auto design{route.design};
	design.norms.checked = true;
	auto const fit{alignment::refit_radii(design, static_cast<std::size_t>(Vertex), points)};
	if (false == fit.valid)
		return false;
	route.design.vertices[Vertex] = fit.fitted;
	return true;
}

// the overlay of the route in the view: what it's drawn of and with
struct editor_mode::route_pen
{
	explicit route_pen(editor_mode const &Mode) : mode{Mode}, route{Mode.m_route}, design{Mode.m_route.design}, result{Mode.m_route.result} {}
	void draw_polygon(glm::dvec3 const &start, glm::dvec3 const &end) const;
	void draw_elements() const;
	void draw_hot() const;
	void draw_ramps() const;
	void draw_focused_elements(std::vector<std::size_t> const &focused) const;
	std::string focus_name(alignment::curve_report const *report, alignment::element const &first, alignment::element const &last) const;
	void draw_focus_name(std::string const &name, ImVec2 const &middle) const;
	void draw_focus() const;
	void draw_pointed() const;
	void draw_ends(glm::dvec3 const &start, glm::dvec3 const &end) const;
	void draw_grip(int const i, ImVec2 const &screen) const;
	void draw_vertices() const;
	void draw_kept_points() const;
	void draw_tracks() const;
	void draw_trace() const;

	editor_mode const &mode;
	route_design const &route;
	alignment::design const &design;
	alignment::result const &result;
	screen_projection const projection;
	ImDrawList *drawlist{ImGui::GetBackgroundDrawList(ImGui::GetMainViewport())};
};

void editor_mode::route_pen::draw_polygon(glm::dvec3 const &start, glm::dvec3 const &end) const
{
	std::vector<glm::dvec3> polygon{start};
	for (int i = 0; i < static_cast<int>(design.vertices.size()); ++i)
		polygon.push_back(mode.route_vertex_position(i));
	polygon.push_back(end);
	for (std::size_t i = 0; i + 1 < polygon.size(); ++i)
		projection.line(drawlist, polygon[i], polygon[i + 1], IM_COL32(255, 210, 60, 150), 1.5f);
}

void editor_mode::route_pen::draw_elements() const
{
	for (auto const &e : result.elements)
	{
		ImU32 color{IM_COL32(255, 140, 30, 255)};
		if (e.kind == alignment::element_kind::straight)
			color = IM_COL32(255, 255, 255, 230);
		else if (e.kind == alignment::element_kind::arc)
			color = overlay_color::grip;
		int const steps = std::clamp(static_cast<int>(e.length / 2.0), 1, 400);
		auto previous{alignment::evaluate(result, e.chainage).position};
		for (int j = 1; j <= steps; ++j)
		{
			auto const next{alignment::evaluate(result, e.chainage + e.length * j / steps).position};
			projection.line(drawlist, previous, next, color, 3.0f);
			previous = next;
		}
		ImVec2 screen;
		if (projection.project(alignment::evaluate(result, e.chainage).position, screen))
			drawlist->AddCircleFilled(screen, 3.5f, overlay_color::highlight);
	}
}

// what the mouse points at in the band of the curvature in the panel
void editor_mode::route_pen::draw_hot() const
{
	if (route.band.hot >= 0 && route.band.hot < static_cast<int>(result.elements.size()))
	{
		auto const &e{result.elements[route.band.hot]};
		int const steps = std::clamp(static_cast<int>(e.length / 2.0), 1, 400);
		auto previous{alignment::evaluate(result, e.chainage).position};
		for (int j = 1; j <= steps; ++j)
		{
			auto const next{alignment::evaluate(result, e.chainage + e.length * j / steps).position};
			projection.line(drawlist, previous, next, IM_COL32(255, 255, 255, 110), 8.0f);
			previous = next;
		}
	}
}

// the cant ramps: their ends across the track, the ones moved off the transitions brighter, with how the cant goes along them
void editor_mode::route_pen::draw_ramps() const
{
	for (auto const &ramp : result.ramps)
	{
		if (ramp.cant < 0.5)
			continue;
		auto const colour{ramp.own ? IM_COL32(255, 170, 40, 255) : IM_COL32(255, 170, 40, 120)};
		for (auto const end : {ramp.from, ramp.to})
		{
			auto const station{alignment::evaluate(result, end)};
			glm::dvec3 const across{-station.direction.z * 2.0, 0.0, station.direction.x * 2.0};
			projection.line(drawlist, station.position - across, station.position + across, colour, 3.0f);
		}
		ImVec2 screen;
		if (ramp.own && projection.project(alignment::evaluate(result, (ramp.from + ramp.to) * 0.5).position, screen))
			drawlist->AddText({screen.x + 8.0f, screen.y + 6.0f}, colour, format(STR_C("ramp %.0f m, %.0f mm"), ramp.to - ramp.from, ramp.cant).c_str());
	}
}

void editor_mode::route_pen::draw_focused_elements(std::vector<std::size_t> const &focused) const
{
	for (auto const index : focused)
	{
		auto const &e{result.elements[index]};
		int const steps = std::clamp(static_cast<int>(e.length / 2.0), 1, 400);
		auto previous{alignment::evaluate(result, e.chainage).position};
		for (int j = 1; j <= steps; ++j)
		{
			auto const next{alignment::evaluate(result, e.chainage + e.length * j / steps).position};
			projection.line(drawlist, previous, next, IM_COL32(60, 230, 255, 120), 11.0f);
			projection.line(drawlist, previous, next, IM_COL32(200, 250, 255, 255), 3.0f);
			previous = next;
		}
	}
}

std::string editor_mode::route_pen::focus_name(alignment::curve_report const *report, alignment::element const &first, alignment::element const &last) const
{
	using part = route_design::curve_focus::part;
	auto const &focus{route.focus};
	std::string name;
	if (report != nullptr)
	{
		auto const compound{report->radii.size() > 1};
		auto const arc{static_cast<std::size_t>(focus.arc)};
		switch (focus.what)
		{
		case part::entry: name = format(STR_C("W%d  transition in %.0f m"), focus.vertex + 1, first.length); break;
		case part::exit: name = format(STR_C("W%d  transition out %.0f m"), focus.vertex + 1, last.length); break;
		case part::between: name = format(STR_C("W%d  transition R%d-R%d %.0f m"), focus.vertex + 1, focus.arc, focus.arc + 1, first.length); break;
		case part::bend:
			if (compound && arc < report->radii.size())
				name = format(STR_C("W%d  R%d %.0f m  cant %.0f mm"), focus.vertex + 1, focus.arc + 1, report->radii[arc], arc < report->cants.size() ? report->cants[arc] : report->cant);
			else
				name = format(STR_C("W%d  R %.0f m  cant %.0f mm"), focus.vertex + 1, report->radius, report->cant);
			break;
		default: name = format("W%d  ", focus.vertex + 1) + curve_label(*report, design.norms); break;
		}
	}
	return name;
}

void editor_mode::route_pen::draw_focus_name(std::string const &name, ImVec2 const &middle) const
{
	auto const size{ImGui::GetFontSize() * 1.25f};
	auto const text{ImGui::GetFont()->CalcTextSizeA(size, FLT_MAX, 0.0f, name.c_str())};
	ImVec2 const corner{middle.x - text.x * 0.5f, middle.y - text.y - 22.0f};
	drawlist->AddRectFilled(ImVec2(corner.x - 6.0f, corner.y - 3.0f), ImVec2(corner.x + text.x + 6.0f, corner.y + text.y + 3.0f), IM_COL32(10, 20, 30, 210), 4.0f);
	drawlist->AddText(ImGui::GetFont(), size, corner, IM_COL32(200, 250, 255, 255), name.c_str());
	drawlist->AddLine(ImVec2(middle.x, corner.y + text.y + 3.0f), middle, IM_COL32(200, 250, 255, 200), 1.5f);
}

// the part of the curve whose fields are pointed at or edited in the panel, lit up and named
void editor_mode::route_pen::draw_focus() const
{
	if (auto const focused{mode.route_focused()}; false == focused.empty())
	{
		auto const &focus{route.focus};
		draw_focused_elements(focused);
		auto const &first{result.elements[focused.front()]};
		auto const &last{result.elements[focused.back()]};
		alignment::curve_report const *report{nullptr};
		for (auto const &curve : result.curves)
			if (curve.vertex == focus.vertex)
				report = &curve;
		auto const name{focus_name(report, first, last)};
		ImVec2 middle;
		if (false == name.empty() && projection.project(alignment::evaluate(result, (first.chainage + last.chainage + last.length) * 0.5).position, middle))
			draw_focus_name(name, middle);
	}
}

void editor_mode::route_pen::draw_pointed() const
{
	ImVec2 pointed;
	if (route.band.at >= 0.0 && projection.project(alignment::evaluate(result, std::min(route.band.at, result.length)).position, pointed))
	{
		drawlist->AddCircleFilled(pointed, 5.0f, overlay_color::highlight);
		drawlist->AddCircle(pointed, 10.0f, overlay_color::highlight, 20, 2.0f);
	}
}

void editor_mode::route_pen::draw_ends(glm::dvec3 const &start, glm::dvec3 const &end) const
{
	for (auto const atend : {false, true})
	{
		auto const &point{atend ? end : start};
		auto const direction{atend ? design.end_direction : design.start_direction};
		if (ImVec2 screen; projection.project(point, screen))
			drawlist->AddRectFilled(ImVec2(screen.x - 5.0f, screen.y - 5.0f), ImVec2(screen.x + 5.0f, screen.y + 5.0f), IM_COL32(70, 140, 255, 255));
		auto const arrow{glm::dvec3{direction.x, 0.0, direction.y} * (atend ? 15.0 : -15.0)};
		projection.line(drawlist, point, point + arrow, IM_COL32(70, 140, 255, 255), 2.0f);
	}
}

void editor_mode::route_pen::draw_grip(int const i, ImVec2 const &screen) const
{
	drawlist->AddCircleFilled(screen, 6.0f, overlay_color::grip, 4);
	if (i == route.grip)
		drawlist->AddCircle(screen, 11.0f, overlay_color::highlight, 16, 2.5f);
	auto const *report{i < static_cast<int>(result.curves.size()) ? &result.curves[i] : nullptr};
	auto radius{format("R %.0f", report != nullptr ? report->radius : design.vertices[i].radius)};
	if (report != nullptr && report->radii.size() >= 2)
	{
		radius = "R";
		for (std::size_t k = 0; k < report->radii.size(); ++k)
			radius += format(k == 0 ? " %.0f" : " / %.0f", report->radii[k]);
	}
	drawlist->AddText(ImVec2(screen.x + 9.0f, screen.y + 4.0f), overlay_color::grip, radius.c_str());
}

void editor_mode::route_pen::draw_vertices() const
{
	for (int i = 0; i < static_cast<int>(design.vertices.size()); ++i)
	{
		ImVec2 screen;
		if (false == projection.project(mode.route_vertex_position(i), screen))
			continue;
		drawlist->AddCircleFilled(screen, 6.0f, overlay_color::marked);
		if (i == route.vertex)
			drawlist->AddCircle(screen, 11.0f, overlay_color::highlight, 16, 2.5f);
		if (i < static_cast<int>(result.vertex_chainages.size()) && result.length > 0.0 && projection.project(alignment::evaluate(result, result.vertex_chainages[i]).position, screen))
			draw_grip(i, screen);
		drawlist->AddText(ImVec2(screen.x + 9.0f, screen.y - 18.0f), overlay_color::marked, format("W%d", i + 1).c_str());
	}
}

// the points clicked when the line was laid, or the old track, in the colours of their departure; how far each clicked one is, along
// the curve in focus
void editor_mode::route_pen::draw_kept_points() const
{
	auto const &kept{mode.route_kept_points()};
	auto const clicked{false == route.clicks.empty()};
	// a line moved off the old track on purpose: how far the rest of it is tells nothing
	if (false == clicked && std::ranges::any_of(route.click_states, [](route_design::click_state const &State) { return std::abs(State.offset) > 3.0; }))
		return;
	for (std::size_t i = 0; i < kept.size() && i < route.click_states.size(); ++i)
	{
		auto const &state{route.click_states[i]};
		ImVec2 screen;
		if (state.corner || std::abs(state.offset) > 3.0 || false == projection.project(kept[i], screen))
			continue;
		auto const departure{std::abs(state.offset)};
		auto const colour{departure_colour(departure)};
		drawlist->AddCircleFilled(screen, 4.5f, IM_COL32(0, 0, 0, 200), 12);
		drawlist->AddCircleFilled(screen, 3.0f, colour, 12);
		if (clicked && state.vertex == route.focus.vertex)
			drawlist->AddText(ImVec2(screen.x + 7.0f, screen.y - 7.0f), colour, format("%.0f cm", departure * 100.0).c_str());
	}
}

// the line as its tracks lie, where the design departs from it
void editor_mode::route_pen::draw_tracks() const
{
	auto const points{linePoints(route.chain, 5.0)};
	for (std::size_t i = 1; i < points.size(); ++i)
		projection.line(drawlist, points[i - 1], points[i], IM_COL32(90, 210, 255, 230), 2.0f);
}

void editor_mode::route_pen::draw_trace() const
{
	if (route.trace.points.empty())
		return;
	std::vector<glm::dvec2> plan;
	for (auto const &point : route.trace.points)
		plan.push_back(plan_of(point));
	auto const projections{alignment::project(result, plan)};
	auto const hit{mode.route_trace_hit()};
	for (std::size_t i = 0; i < route.trace.points.size(); ++i)
	{
		ImVec2 screen;
		if (false == projection.project(route.trace.points[i], screen))
			continue;
		auto const departure{i < projections.size() ? std::abs(projections[i].offset) : 0.0};
		auto const colour{departure_colour(departure)};
		drawlist->AddCircle(screen, 5.0f, IM_COL32(0, 0, 0, 200), 12, 3.5f);
		drawlist->AddCircle(screen, 5.0f, colour, 12, 2.0f);
		if (static_cast<int>(i) == hit)
			drawlist->AddCircle(screen, 10.0f, overlay_color::highlight, 16, 2.0f);
		if (i < projections.size())
			drawlist->AddText(ImVec2(screen.x + 8.0f, screen.y - 7.0f), colour, format("%.0f cm", departure * 100.0).c_str());
	}
}

void editor_mode::draw_route_overlay() const
{
	auto const &route{m_route};
	auto const &design{route.design};
	auto const &result{route.result};
	route_pen const pen{*this};
	auto const &start{result.valid ? result.start : design.start};
	auto const &end{result.valid ? result.end : design.end};

	if (route.apart > kPlanFit)
		pen.draw_tracks();
	if (route.unlike)
	{
		pen.draw_ends(route.chain.start, route.chain.end);
		return;
	}
	pen.draw_polygon(start, end);

	if (result.length > 0.0 && result.profile.size() >= 2)
	{
		pen.draw_elements();
		pen.draw_hot();
		pen.draw_ramps();
		pen.draw_focus();
		pen.draw_pointed();
	}

	pen.draw_ends(start, end);
	pen.draw_vertices();
	// a handle of a line of the model dragged: the line as the model lays it, its norms by the mouse
	draw_model_plan_preview();
	pen.draw_kept_points();
	pen.draw_trace();
}

void editor_mode::render_route_trace()
{
	auto &trace{m_route.trace};
	// the line is traced on the photo with the laying (From the photo), the plan has no button of its own for it
	if (false == trace.active)
		return;
	ImGui::SeparatorText(STR_C("Tracing the curve"));
	if (segmented("traceradii", trace.radii,
	              {{0, STR_C("Auto"), "As few radii as follow the points, up to three"}, {1, STR_C("1 R"), "One radius"}, {2, STR_C("2 R"), "A compound curve of two radii"}, {3, STR_C("3 R"), "A compound curve of three radii"}}))
		route_trace_fit();
	if (trace.points.empty())
	{
		ImGui::PushTextWrapPos(0.0f);
		ImGui::TextDisabled("%s", STR_C("Click points along the middle of the track on the photo, spread over the whole curve; a few on the straights at its ends help too"));
		ImGui::PopTextWrapPos();
	}
	else
	{
		metric_tiles({{format("%zu", trace.points.size()), STR_C("points"), ImGui::GetColorU32(ImGuiCol_Text)},
		              {format("%.0f cm", trace.rms * 100.0), STR_C("departure"), departure_colour(trace.rms)},
		              {format("%.0f cm", trace.worst * 100.0), STR_C("at most"), departure_colour(trace.worst)}});
	}
	if (main_button(STR_C("Apply   Enter"), ImVec2(-1.0f, 0.0f)))
		route_trace_end(true);
	item_tooltip("Ends the tracing and lays the paths by the curve fitted to the points");
	if (ImGui::Button(STR_C("Drop   Esc")))
		route_trace_end(false);
	item_tooltip("Ends the tracing and brings the curve back as it was before it");
	ImGui::SameLine();
	ImGui::BeginDisabled(trace.points.empty());
	if (ImGui::Button(STR_C("Take out the last point   Backspace")))
	{
		trace.points.pop_back();
		route_trace_fit();
	}
	item_tooltip("Takes back the last point clicked; the curve is fitted again to the rest");
	ImGui::EndDisabled();
}

void editor_mode::route_trace_start()
{
	auto &trace{m_route.trace};
	trace.active = true;
	trace.points.clear();
	trace.before = m_route.design;
	trace.rms = 0.0;
	trace.worst = 0.0;
}

// every point goes to the curve nearest to it along the line, the curves without points keep their shape
void editor_mode::route_trace_fit()
{
	auto &route{m_route};
	auto &trace{route.trace};
	auto design{route.design};
	trace.rms = 0.0;
	trace.worst = 0.0;
	if (trace.points.empty() || design.vertices.empty() || false == route.result.valid)
		return;
	std::vector<glm::dvec2> plan;
	for (auto const &point : trace.points)
		plan.push_back(plan_of(point));
	auto const projections{alignment::project(route.result, plan)};
	std::vector<std::vector<glm::dvec2>> owned(design.vertices.size());
	for (std::size_t i = 0; i < plan.size(); ++i)
	{
		std::size_t nearest{0};
		for (std::size_t k = 1; k < route.result.vertex_chainages.size() && k < owned.size(); ++k)
			if (std::abs(route.result.vertex_chainages[k] - projections[i].chainage) < std::abs(route.result.vertex_chainages[nearest] - projections[i].chainage))
				nearest = k;
		owned[nearest].push_back(plan[i]);
	}
	for (std::size_t k = 0; k < owned.size(); ++k)
	{
		if (owned[k].empty())
			continue;
		auto const fit{alignment::fit_trace(design, k, owned[k], trace.radii)};
		if (fit.valid)
			design.vertices[k] = fit.fitted;
	}
	route.design = design;
	route_update();
	double sum{0.0};
	for (auto const &projection : alignment::project(route.result, plan))
	{
		sum += projection.offset * projection.offset;
		trace.worst = std::max(trace.worst, std::abs(projection.offset));
	}
	trace.rms = std::sqrt(sum / static_cast<double>(plan.size()));
}

void editor_mode::route_trace_end(bool const Keep)
{
	auto &trace{m_route.trace};
	if (false == trace.active)
		return;
	auto const traced{false == trace.points.empty()};
	if (false == Keep)
	{
		m_route.design = trace.before;
		route_update();
	}
	trace = {};
	if (Keep && traced)
		route_apply();
}

// the photo under the cursor where the depth finds it, else the level of the design there
glm::dvec3 editor_mode::route_trace_cursor() const
{
	if (GfxRenderer->Mouse_Hit())
		return cursor_ground();
	auto const &result{m_route.result};
	auto point{cursor_level(alignment::elevation(result, result.length * 0.5))};
	if (auto const projections{alignment::project(result, {plan_of(point)})}; false == projections.empty())
		point = cursor_level(alignment::elevation(result, projections.front().chainage));
	return point;
}

int editor_mode::route_trace_hit() const
{
	screen_projection const projection;
	float best{kHandleRadius * kHandleRadius};
	int hit{-1};
	for (int i = 0; i < static_cast<int>(m_route.trace.points.size()); ++i)
		if (auto const distance{projection.mouse_distance2(m_route.trace.points[i])}; distance < best)
		{
			best = distance;
			hit = i;
		}
	return hit;
}

namespace
{

// the radius the curve of the vertex has with its middle the distance given from the vertex
void dragRadius(alignment::vertex &Vertex, int const Index, double const Distance, std::vector<alignment::curve_report> const &Curves)
{
	for (auto const &curve : Curves)
	{
		if (curve.vertex != Index || Vertex.reverse_turn)
			continue;
		if (auto const secant{1.0 / std::cos(curve.deflection * 0.5) - 1.0}; secant > 1e-6)
		{
			Vertex.radius = std::max(10.0, std::round(Distance / secant));
			// the speed a trace laid the curve slower for was of the radius it fitted
			Vertex.speed = 0.0;
		}
	}
}

} // namespace

void editor_mode::render_route_gizmo()
{
	auto &route{m_route};
	auto const count{static_cast<int>(route.design.vertices.size())};
	bool const grip{route.grip >= 0 && route.grip < count && route.grip < static_cast<int>(route.result.vertex_chainages.size())};
	if (false == grip && (route.vertex < 0 || route.vertex >= count))
	{
		m_route_dragging = false;
		return;
	}

	auto const position{grip ? alignment::evaluate(route.result, route.result.vertex_chainages[route.grip]).position : route_vertex_position(route.vertex)};
	glm::dvec3 moved{position};
	if (false == handle_drag_step(moved))
	{
		if (m_route_dragging)
		{
			m_route_dragging = false;
			route_apply();
		}
		return;
	}
	if (false == m_route_dragging)
		m_route_drag_from = route.design;
	m_route_dragging = true;
	if (grip)
	{
		dragRadius(route.design.vertices[route.grip], route.grip, plan_distance(moved, route_vertex_position(route.grip)), route.result.curves);
		route.turn.follow(route.design, route.grip);
		route_update();
		route_back_to_laid();
		model_plan_preview();
		return;
	}
	auto &vertex{route.design.vertices[route.vertex]};
	glm::dvec2 const point{moved.x, moved.z};
	if (route.turn.joined(route.design))
		route.turn.slide(route.design, m_route_drag_from, route.vertex == 1, point, false == route.result.curves.empty() && route.result.curves.front().curvature_out > 0.0);
	else if (count >= 2)
	{
		if (route.vertex == 0)
			vertex.offset = std::max(0.1, glm::dot(point - plan_of(route.design.start), glm::normalize(route.design.start_direction)));
		else if (route.vertex == count - 1)
			vertex.offset = std::max(0.1, glm::dot(plan_of(route.design.end) - point, glm::normalize(route.design.end_direction)));
		else
			vertex.position = point;
	}
	route_update();
	route_back_to_laid();
	model_plan_preview();
}

// a line no curve follows: bent by hand, say. What can be done with it is at hand
void editor_mode::render_route_unlike()
{
	auto &route{m_route};
	ImGui::PushTextWrapPos(0.0f);
	ImGui::TextUnformatted(STR_C("This track is bent freely, not in an arc: the plan has no curve of it to show"));
	ImGui::PopTextWrapPos();
	if (route.result.valid)
	{
		if (main_button(STR_C("Show the nearest arc"), ImVec2(-1.0f, 0.0f)))
		{
			route.unlike = false;
			route.status = format(STR_C("The arc lies up to %.2f m from the track, drawn in blue: applied, it moves the track there"), route.apart);
		}
		item_tooltip("The track stays as it is until the arc is applied");
	}
	if (ImGui::Button(STR_C("Bend it by its control vectors"), ImVec2(-1.0f, 0.0f)))
	{
		show_track_tab(track_tab::path);
		m_track_gizmo_on = true;
	}
	item_tooltip("The select tool with the gizmo: the ends of the track and the vectors it's bent by");
}

void editor_mode::render_route_ui()
{
	auto &route{m_route};
	if (false == route.error.empty())
		ImGui::TextColored(ui_style::Ink(ImVec4(1.0f, 0.35f, 0.3f, 1.0f)), "%s", route.error.c_str());
	if (route.chain.tracks.empty())
		return;

	ImGui::AlignTextToFramePadding();
	ImGui::TextDisabled("%.2f m", route.chain.length);
	auto const reset{STR_C("Reset design")};
	auto const reset_width{ImGui::CalcTextSize(reset).x + ImGui::GetStyle().FramePadding.x * 2.0f};
	ImGui::SameLine(std::max(ImGui::GetCursorPosX(), ImGui::GetWindowContentRegionMax().x - reset_width));
	if (ImGui::Button(reset))
	{
		auto *track{route.chain.tracks[route.chain.tracks.size() / 2]};
		route_load(*track);
		return;
	}
	item_tooltip("Reads the curves of the line from the scenery again, dropping the changes not applied");
	// a line of the model: what its last command came to, its split and join
	if (model_plan_line() != layout::line_id::none)
	{
		render_model_plan();
		if (route.chain.tracks.empty())
			return;
	}
	if (route.unlike)
	{
		render_route_unlike();
		render_route_stored();
		return;
	}
	auto changed{render_route_band()};
	render_route_trace();
	render_route_stored();
	changed |= render_route_vertices();
	auto const limits{ImGui::CollapsingHeader(STR_C("Design speed and limits"))};
	item_tooltip("The speed the curves are designed for, the shape of the transition curves and the limits of the norms");
	if (limits)
		changed |= render_route_parameters();
	if (changed)
		route_update();

	ImGui::Separator();
	render_route_result();
}

// the band of the curvature as it's drawn in this frame: where it lies in the panel, its scale, what of its vertex each element is, and
// what the mouse is over
struct editor_mode::route_band_view
{
	// what of its vertex each element is: an arc, the arcs of a compound curve counted from the first one, which are elements of an even
	// curvature as an arc is, or a transition, in from the straight, out to it, or between two arcs, which goes on from the arc before it
	struct role
	{
		int part{0};
		int arc{0};
	};

	explicit route_band_view(route_design &Route) : route{Route}, design{Route.design}, result{Route.result}, band{Route.band} {}
	void draw_frame();
	void measure();
	void assign_roles();
	void near_edge(alignment::element const &element);
	void find_under();
	void press() const;
	int dragged_turn() const;
	bool drag() const;
	bool wheel() const;
	void draw_elements(ImU32 const disabled) const;
	bool place(float const Left, float const Right);
	void draw_ends(ImU32 const disabled);
	void draw_radius(alignment::element const &element, float const from, float const to, float const middle) const;
	void draw_length(alignment::element const &element, float const from, float const to, float const middle);
	void draw_labels(ImU32 const disabled);
	void draw_pointed() const;
	void draw_dragged() const;
	void tooltip() const;
	static std::pair<double, double> ends(alignment::element const &Element);
	static ImU32 colour(alignment::element const &Element);
	static role transition_role(double const from, double const to, int const number);
	static double rounded_radius(double const Radius);
	float x_of(double const Chainage) const { return inner_left + static_cast<float>(Chainage) * metres; }
	float y_of(double const K) const { return axis - flip * static_cast<float>(K) * curvature; }
	double &value_of(int const Vertex, int const Part, int const Arc) const;

	route_design &route;
	alignment::design &design;
	alignment::result const &result;
	route_design::curvature_band &band;
	float font{0.0f};
	float pad{0.0f};
	float width{0.0f};
	float height{0.0f};
	ImVec2 top;
	ImVec2 bottom;
	bool hovered{false};
	bool active{false};
	ImDrawList *list{nullptr};
	float line{0.0f};
	float inner_left{0.0f};
	float inner_width{0.0f};
	float plot_top{0.0f};
	float plot_bottom{0.0f};
	bool both{false};
	float axis{0.0f};
	float flip{1.0f};
	bool dragging{false};
	float metres{1.0f};
	float curvature{0.0f};
	ImVec2 mouse;
	int count{0};
	std::vector<role> roles;
	std::vector<int> arcs; // of each vertex
	int under{-1};
	int part{0};
	int arc{0};
	std::vector<std::pair<float, float>> taken; // by the labels at the bottom
};

void editor_mode::route_band_view::draw_frame()
{
	font = ImGui::GetFontSize();
	pad = std::round(font * 0.5f);
	width = ImGui::GetContentRegionAvail().x;
	height = std::round(font * 6.0f);
	top = ImGui::GetCursorScreenPos();
	ImGui::InvisibleButton("##curvature", ImVec2(width, height));
	ImGui::SetItemKeyOwner(ImGuiKey_MouseWheelY);
	hovered = ImGui::IsItemHovered();
	active = ImGui::IsItemActive();
	list = ImGui::GetWindowDrawList();
	bottom = ImVec2{top.x + width, top.y + height};
	list->AddRectFilled(top, bottom, ImGui::GetColorU32(ImGuiCol_FrameBg), std::round(font * 0.35f));
}

std::pair<double, double> editor_mode::route_band_view::ends(alignment::element const &Element)
{
	auto const sign{static_cast<double>(Element.turn)};
	auto const [start, end]{alignment::end_curvatures(Element)};
	return {sign * start, sign * end};
}

ImU32 editor_mode::route_band_view::colour(alignment::element const &Element)
{
	if (Element.kind == alignment::element_kind::straight)
		return IM_COL32(255, 255, 255, 230);
	return Element.kind == alignment::element_kind::arc ? overlay_color::grip : IM_COL32(255, 140, 30, 255);
}

void editor_mode::route_band_view::measure()
{
	double peak{0.0};
	bool left{false};
	bool right{false};
	for (auto const &element : result.elements)
	{
		auto const [from, to]{ends(element)};
		peak = std::max({peak, std::abs(from), std::abs(to)});
		left |= from > 1e-9 || to > 1e-9;
		right |= from < -1e-9 || to < -1e-9;
	}
	line = ImGui::GetTextLineHeight();
	inner_left = top.x + pad;
	inner_width = width - 2.0f * pad;
	plot_top = top.y + pad * 0.5f + line;
	plot_bottom = bottom.y - pad * 0.5f - line;
	both = left && right;
	axis = both ? std::round((plot_top + plot_bottom) * 0.5f) : plot_bottom;
	// the curves to one side only grow upwards
	flip = (false == both && right) ? -1.0f : 1.0f;
	dragging = band.vertex >= 0;
	metres = dragging ? band.metres : inner_width / static_cast<float>(result.length);
	if (dragging)
		curvature = band.curvature;
	else
		curvature = peak > 0.0 ? (axis - plot_top) * 0.85f / static_cast<float>(peak) : 0.0f;
	mouse = ImGui::GetIO().MousePos;
	count = static_cast<int>(result.elements.size());
}

// a transition: in from the straight, out to it, or between two arcs
editor_mode::route_band_view::role editor_mode::route_band_view::transition_role(double const from, double const to, int const number)
{
	if (std::abs(from) <= 1e-9)
		return role{2, 0};
	return std::abs(to) <= 1e-9 ? role{3, 0} : role{4, number + 1};
}

void editor_mode::route_band_view::assign_roles()
{
	roles.resize(static_cast<std::size_t>(count));
	arcs.assign(design.vertices.size(), 0);
	int vertex{-1};
	int number{-1}; // of the arc
	double last{0.0};
	for (int i = 0; i < count; ++i)
	{
		auto const &element{result.elements[i]};
		if (element.vertex != vertex)
		{
			vertex = element.vertex;
			number = -1;
			last = 0.0;
		}
		if (element.vertex < 0 || element.vertex >= static_cast<int>(design.vertices.size()) || element.kind == alignment::element_kind::straight)
			continue;
		auto const [from, to]{ends(element)};
		if (element.kind == alignment::element_kind::arc || (std::abs(from - to) <= 1e-6 * std::abs(from) && std::abs(from) > 1e-9))
		{
			// the next arc where the curvature isn't the one of the arc before, an arc cut in parts staying one
			if (number < 0 || std::abs(std::abs(from) - last) > 1e-6 * std::abs(from))
				++number;
			last = std::abs(from);
			roles[i] = {1, number};
			arcs[element.vertex] = std::max(arcs[element.vertex], number + 1);
		}
		else
			roles[i] = transition_role(from, to, number);
	}
}

// near the ends of a plateau the transitions either side of it
void editor_mode::route_band_view::near_edge(alignment::element const &element)
{
	auto const from{x_of(element.chainage)};
	auto const to{x_of(element.chainage + element.length)};
	if (auto const edge{std::min(std::round(font * 0.5f), (to - from) * 0.25f)}; mouse.x < from + edge)
		part = arc == 0 ? 2 : 4;
	else if (mouse.x >= to - edge)
	{
		part = arc + 1 >= arcs[element.vertex] ? 3 : 4;
		arc += 1;
	}
}

// the element under the mouse and what of it a drag changes: near the ends of a plateau the transitions either side of it, also the
// ones of no length yet
void editor_mode::route_band_view::find_under()
{
	if (hovered && false == dragging)
	{
		for (int i = 0; i < count; ++i)
		{
			auto const &element{result.elements[i]};
			if (mouse.x < x_of(element.chainage) || mouse.x >= x_of(element.chainage + element.length))
				continue;
			under = i;
			part = roles[i].part;
			arc = roles[i].arc;
			if (part == 1)
				near_edge(element);
			break;
		}
	}
}

double &editor_mode::route_band_view::value_of(int const Vertex, int const Part, int const Arc) const
{
	auto &vertex{design.vertices[Vertex]};
	auto const later{Arc >= 1 && Arc <= static_cast<int>(vertex.arcs.size())};
	switch (Part)
	{
	case 1: return later ? vertex.arcs[Arc - 1].radius : vertex.radius;
	case 2: return vertex.transition_in;
	case 3: return vertex.transition_out;
	default: return later ? vertex.arcs[Arc - 1].transition : vertex.transition_in;
	}
}

double editor_mode::route_band_view::rounded_radius(double const Radius)
{
	auto const step{Radius < 1000.0 ? 1.0 : 10.0};
	return std::clamp(std::round(Radius / step) * step, 10.0, 100000.0);
}

void editor_mode::route_band_view::press() const
{
	if (part != 0 && ImGui::IsItemActivated())
	{
		band.vertex = result.elements[under].vertex;
		band.part = part;
		band.arc = arc;
		band.value = value_of(band.vertex, part, arc);
		band.press = mouse;
		band.metres = metres;
		band.curvature = curvature;
	}
}

int editor_mode::route_band_view::dragged_turn() const
{
	int turn{1};
	for (auto const &element : result.elements)
		if (element.vertex == band.vertex && element.turn != 0)
			turn = element.turn;
	return turn;
}

bool editor_mode::route_band_view::drag() const
{
	bool changed{false};
	if (band.vertex >= 0 && band.vertex < static_cast<int>(design.vertices.size()) && active)
	{
		auto &value{value_of(band.vertex, band.part, band.arc)};
		double wanted;
		if (band.part == 1)
		{
			int const turn{dragged_turn()};
			auto const start{y_of(turn / std::max(1.0, band.value)) + (mouse.y - band.press.y)};
			auto const k{(axis - start) * flip * turn / std::max(1e-6f, curvature)};
			wanted = rounded_radius(1.0 / std::max(1e-5, static_cast<double>(k)));
		}
		else
		{
			// the transition in grows to the left, from where it starts; the others to the right
			auto const shift{(mouse.x - band.press.x) / std::max(1e-6f, metres)};
			wanted = std::max(0.0, std::round(band.value + (band.part == 2 ? -shift : shift)));
		}
		if (wanted != value)
		{
			value = wanted;
			changed = true;
		}
		ImGui::SetMouseCursor(band.part == 1 ? ImGuiMouseCursor_ResizeNS : ImGuiMouseCursor_ResizeEW);
	}
	else if (dragging && false == active)
	{
		band.vertex = -1;
	}
	return changed;
}

bool editor_mode::route_band_view::wheel() const
{
	bool changed{false};
	if (part != 0)
	{
		ImGui::SetMouseCursor(part == 1 ? ImGuiMouseCursor_ResizeNS : ImGuiMouseCursor_ResizeEW);
		if (auto const wheel{ImGui::GetIO().MouseWheel}; wheel != 0.0f)
		{
			auto &value{value_of(result.elements[under].vertex, part, arc)};
			if (part == 1)
				value = rounded_radius(value * (wheel > 0.0f ? 0.95 : 1.0 / 0.95));
			else
				value = std::max(0.0, std::round(value / 5.0) * 5.0 + (wheel > 0.0f ? 5.0 : -5.0));
			changed = true;
		}
	}
	return changed;
}

void editor_mode::route_band_view::draw_elements(ImU32 const disabled) const
{
	list->AddLine(ImVec2(inner_left, axis), ImVec2(inner_left + inner_width, axis), ImGui::GetColorU32(ImGuiCol_TextDisabled, 0.5f));
	auto hot_vertex{-1};
	if (dragging)
		hot_vertex = band.vertex;
	else if (under >= 0)
		hot_vertex = result.elements[under].vertex;
	for (int i = 0; i < count; ++i)
	{
		auto const &element{result.elements[i]};
		auto const [from, to]{ends(element)};
		ImVec2 const a{x_of(element.chainage), y_of(from)};
		ImVec2 const b{x_of(element.chainage + element.length), y_of(to)};
		auto const lit{element.vertex >= 0 && element.vertex == hot_vertex};
		auto const tint{colour(element)};
		if (element.kind != alignment::element_kind::straight)
			list->AddQuadFilled(ImVec2(a.x, axis), a, b, ImVec2(b.x, axis), (tint & ~IM_COL32_A_MASK) | (lit ? IM_COL32(0, 0, 0, 90) : IM_COL32(0, 0, 0, 40)));
		list->AddLine(a, b, tint, lit ? 3.0f : 2.0f);
		if (i > 0)
			list->AddLine(ImVec2(a.x, axis - 3.0f), ImVec2(a.x, axis + 3.0f), disabled);
	}
}

bool editor_mode::route_band_view::place(float const Left, float const Right)
{
	for (auto const &[from, to] : taken)
		if (Left < to + 4.0f && Right > from - 4.0f)
			return false;
	taken.emplace_back(Left, Right);
	return true;
}

void editor_mode::route_band_view::draw_ends(ImU32 const disabled)
{
	auto const start_km{format("km %s", profile::format_chainage(route.origin).c_str())};
	auto const end_km{format("km %s", profile::format_chainage(route.origin + result.length).c_str())};
	auto const label_y{bottom.y - pad * 0.25f - line};
	auto const start_size{ImGui::CalcTextSize(start_km.c_str())};
	auto const end_size{ImGui::CalcTextSize(end_km.c_str())};
	place(inner_left, inner_left + start_size.x);
	list->AddText(ImVec2(inner_left, label_y), disabled, start_km.c_str());
	if (place(inner_left + inner_width - end_size.x, inner_left + inner_width))
		list->AddText(ImVec2(inner_left + inner_width - end_size.x, label_y), disabled, end_km.c_str());
}

void editor_mode::route_band_view::draw_radius(alignment::element const &element, float const from, float const to, float const middle) const
{
	auto const &vertex{design.vertices[std::clamp(element.vertex, 0, static_cast<int>(design.vertices.size()) - 1)]};
	auto text{format("R %.0f", element.radius)};
	if (vertex.cant > 0.0)
	{
		if (auto const longer{text + format(" \xc2\xb7 %.0f mm", vertex.cant)}; ImGui::CalcTextSize(longer.c_str()).x <= to - from)
			text = longer;
	}
	auto const size{ImGui::CalcTextSize(text.c_str())};
	auto const y{ends(element).first * flip >= 0.0 ? y_of(ends(element).first) - size.y - 1.0f : y_of(ends(element).first) + 1.0f};
	if (size.x <= std::max(to - from, size.x * 0.8f))
		list->AddText(ImVec2(std::round(middle - size.x * 0.5f), std::round(std::max(top.y + 1.0f, y))), colour(element), text.c_str());
}

void editor_mode::route_band_view::draw_length(alignment::element const &element, float const from, float const to, float const middle)
{
	auto const label_y{bottom.y - pad * 0.25f - line};
	auto const text{format("%.0f m", element.length)};
	auto const size{ImGui::CalcTextSize(text.c_str())};
	if (both)
	{
		auto const y{ends(element).first + ends(element).second > 0.0 ? axis + 2.0f : axis - size.y - 2.0f};
		if (size.x <= to - from + 8.0f)
			list->AddText(ImVec2(std::round(middle - size.x * 0.5f), std::round(y)), colour(element), text.c_str());
	}
	else if (place(middle - size.x * 0.5f, middle + size.x * 0.5f))
		list->AddText(ImVec2(std::round(middle - size.x * 0.5f), label_y), colour(element), text.c_str());
}

// the labels: the radius over its plateau, the transition lengths along the axis, the km of the ends at the bottom
void editor_mode::route_band_view::draw_labels(ImU32 const disabled)
{
	draw_ends(disabled);
	for (auto const &element : result.elements)
	{
		auto const from{x_of(element.chainage)};
		auto const to{x_of(element.chainage + element.length)};
		auto const middle{(from + to) * 0.5f};
		if (dragging && element.vertex == band.vertex)
			continue;
		if (element.kind == alignment::element_kind::arc || (element.kind == alignment::element_kind::spiral && element.curvature_start == element.curvature_end && element.radius > 0.0))
			draw_radius(element, from, to, middle);
		else if (element.kind == alignment::element_kind::transition_in || element.kind == alignment::element_kind::transition_out)
			draw_length(element, from, to, middle);
	}
}

// the point under the mouse, shown in the view too
void editor_mode::route_band_view::draw_pointed() const
{
	if (hovered || dragging)
	{
		auto const at{std::clamp(static_cast<double>((mouse.x - inner_left) / std::max(1e-6f, metres)), 0.0, result.length)};
		band.at = at;
		band.hot = dragging ? -1 : under;
		if (false == dragging)
			list->AddLine(ImVec2(mouse.x, plot_top), ImVec2(mouse.x, plot_bottom), IM_COL32(255, 255, 255, 60));
	}
}

void editor_mode::route_band_view::draw_dragged() const
{
	if (dragging && band.vertex >= 0 && band.vertex < static_cast<int>(design.vertices.size()))
	{
		auto const value{value_of(band.vertex, band.part, band.arc)};
		auto const text{band.part == 1 ? format("R %.0f m", value) : format("%.0f m", value)};
		auto const size{ImGui::CalcTextSize(text.c_str())};
		ImVec2 const at{std::clamp(mouse.x + pad, top.x, bottom.x - size.x - pad), std::clamp(mouse.y - size.y - pad, top.y, bottom.y - size.y)};
		list->AddRectFilled(ImVec2(at.x - 3.0f, at.y - 1.0f), ImVec2(at.x + size.x + 3.0f, at.y + size.y + 1.0f), IM_COL32(0, 0, 0, 170), 3.0f);
		list->AddText(at, IM_COL32(255, 255, 255, 255), text.c_str());
	}
}

void editor_mode::route_band_view::tooltip() const
{
	if (part != 0 && false == dragging && ImGui::IsItemHovered(ImGuiHoveredFlags_ForTooltip))
	{
		auto const index{result.elements[under].vertex};
		auto const &vertex{design.vertices[index]};
		auto const value{value_of(index, part, arc)};
		ImGui::BeginTooltip();
		if (part == 1 && arcs[index] > 1)
			ImGui::Text(STR_C("Curve %d, arc R%d: %.0f m"), index + 1, arc + 1, value);
		else if (part == 1)
			ImGui::Text(STR_C("Curve %d: R %.0f m, cant %.0f mm"), index + 1, value, vertex.cant);
		else if (part == 4)
			ImGui::Text(STR_C("Curve %d, transition between R%d and R%d: %.0f m"), index + 1, arc, arc + 1, value);
		else if (part == 2)
			ImGui::Text(STR_C("Transition into curve %d: %.0f m"), index + 1, value);
		else
			ImGui::Text(STR_C("Transition out of curve %d: %.0f m"), index + 1, value);
		gesture_rows({{"Drag", part == 1 ? "up or down: the radius" : "sideways: the length"}, {"Wheel", part == 1 ? "the radius by 5%" : "the length by 5 m"}});
		ImGui::EndTooltip();
	}
	else if (part == 0 && false == dragging)
		item_tooltip("The curvature along the line: an arc is a plateau at 1/R, a transition curve a ramp. Drag a plateau up or down for its radius, a ramp sideways for its length in m; the wheel changes them in steps");
}

// the curvature along the fragment, the way the designers draw it: straights on the axis, the transitions as ramps,
// the arcs as plateaus at 1/R, in the colours of the overlay in the view. dragging a plateau changes its radius,
// dragging a ramp sideways the length of the transition, the wheel does both in steps
bool editor_mode::render_route_band()
{
	auto &route{m_route};
	auto const &design{route.design};
	auto const &result{route.result};
	auto &band{route.band};
	band.hot = -1;
	band.at = -1.0;
	if (result.elements.empty() || result.length <= 1e-3 || design.vertices.empty())
	{
		band.vertex = -1;
		return false;
	}
	route_band_view view{route};
	view.draw_frame();
	view.measure();
	view.assign_roles();
	view.find_under();
	view.press();
	auto changed{view.drag()};
	changed |= view.wheel();

	ImGui::PushClipRect(view.top, view.bottom, true);
	auto const disabled{ImGui::GetColorU32(ImGuiCol_TextDisabled)};
	view.draw_elements(disabled);
	view.draw_labels(disabled);
	view.draw_pointed();
	view.draw_dragged();
	ImGui::PopClipRect();
	if (changed)
		first_step_done(first_step::plan_band);

	view.tooltip();
	return changed;
}

bool editor_mode::render_route_parameters()
{
	auto &design{m_route.design};
	bool changed{false};
	ImGui::TextDisabled("%s", STR_C("Design speed (km/h)"));
	ImGui::SetNextItemWidth(-FLT_MIN);
	changed |= ImGui::InputDouble("##designspeed", &design.speed, 10.0, 20.0, "%.0f");
	item_tooltip("Speed the cant, the transitions and the recommended radius are designed for");
	ImGui::BeginGroup();
	changed |= value_chips("designspeeds", design.speed, {60.0, 80.0, 100.0, 120.0, 160.0, 200.0}, "%.0f");
	ImGui::EndGroup();
	item_tooltip("Common design speeds in km/h, picked with a click");
	design.speed = std::max(1.0, design.speed);
	ImGui::TextDisabled("%s", STR_C("Transition curve"));
	if (auto shape{static_cast<int>(design.shape)}; segmented("transitionshape", shape,
	              {{static_cast<int>(alignment::transition_shape::cubic_parabola), STR_C("Cubic parabola"), "The usual one on the Polish lines"},
	               {static_cast<int>(alignment::transition_shape::clothoid), STR_C("Clothoid"), "Curvature growing linearly with the length"}}))
	{
		design.shape = static_cast<alignment::transition_shape>(shape);
		changed = true;
	}

	auto const open{ImGui::TreeNode(STR_C("Norms"))};
	item_tooltip("The limits the curves of this line are designed and checked against");
	if (open)
	{
		auto &norms{design.norms};
		if (begin_fields("##routelimits", 0.6f))
		{
			auto const limit = [&changed](char const *Label, char const *Id, double &Value, char const *Format, char const *Tooltip) {
				field_row(Label);
				changed |= ImGui::InputDouble(Id, &Value, 0.0, 0.0, Format);
				item_tooltip(Tooltip);
			};
			limit("Rail axes distance (mm)", "##gauge", norms.gauge, "%.0f", "Distance between the axes of the two rails in mm, which the cant is measured over; 1500 for the standard gauge");
			limit("Unbalanced acceleration (m/s2)", "##unbalanced", norms.unbalanced, "%.2f", "The largest sideways acceleration in m/s2 the cant leaves uncompensated at the design speed");
			limit("Maximum cant (mm)", "##cantmax", norms.cant_max, "%.0f", "The largest cant in mm a curve may get");
			limit("Cant change rate (mm/s)", "##cantrate", norms.cant_rate, "%.0f", "How fast in mm/s the cant may rise under a train running at the design speed along the ramp");
			limit("Cant ramp 1:(k*V), k", "##ramp", norms.ramp_factor, "%.1f", "The steepest cant ramp is 1:(k*V), V the design speed in km/h: a larger k makes the ramps longer");
			limit("Unbalanced acc. change rate (m/s3)", "##jerk", norms.jerk, "%.2f", "How fast in m/s3 the uncompensated acceleration may grow along the transition curve at the design speed");
			limit("Straight between curves (s of travel)", "##tangent", norms.tangent_min_time, "%.1f", "The shortest straight between two curves, in seconds of travel at the design speed; a shorter one is warned of. 0: not checked");
			ImGui::EndTable();
		}
		norms.gauge = std::max(100.0, norms.gauge);
		norms.cant_rate = std::max(1.0, norms.cant_rate);
		norms.jerk = std::max(0.01, norms.jerk);
		// the ramp factor divides, a negative limit is nothing a curve could keep to
		norms.ramp_factor = std::max(1.0, norms.ramp_factor);
		norms.unbalanced = std::max(0.0, norms.unbalanced);
		norms.cant_max = std::max(0.0, norms.cant_max);
		norms.tangent_min_time = std::max(0.0, norms.tangent_min_time);
		ImGui::TreePop();
	}
	return changed;
}

bool editor_mode::render_route_vertices()
{
	bool changed{false};
	auto const count{static_cast<int>(m_route.design.vertices.size())};
	m_route.focus = {};
	route_measure_clicks();
	if (false == m_route.clicks.empty())
	{
		ImGui::Checkbox(STR_C("Keep to the points clicked"), &m_route.hold);
		item_tooltip("The scenery keeps the points clicked when the line was laid: a curve whose transitions or cants are changed gets its radii fitted to them again, so it stays where it was seen on the photo");
		ImGui::SameLine();
		if (ImGui::SmallButton(STR_C("Fit all to them")))
		{
			for (int i = 0; i < count; ++i)
				changed |= route_hold_clicks(i);
		}
		item_tooltip("The radii of every curve fitted again to the points clicked along it, the transitions and the cants as they are");
	}
	else if (false == m_route.old_line.empty())
	{
		ImGui::Checkbox(STR_C("Keep to the old track"), &m_route.hold);
		item_tooltip("The paths as they were when the fragment was selected: a curve whose transitions or cants are changed gets its radii fitted to them again, so it moves the least from where the track was");
		ImGui::SameLine();
		if (ImGui::SmallButton(STR_C("Fit all to it")))
		{
			for (int i = 0; i < count; ++i)
				changed |= route_hold_clicks(i);
		}
		item_tooltip("The radii of every curve fitted again to the old track along it, the transitions and the cants as they are");
	}
	for (int i = 0; i < count; ++i)
	{
		ImGui::PushID(i);
		changed |= render_route_vertex(i);
		ImGui::PopID();
	}
	return changed;
}

// the fields of one curve in the panel, drawn in this frame
struct editor_mode::route_vertex_fields
{
	using part = route_design::curve_focus::part;

	explicit route_vertex_fields(editor_mode &Mode, int const Index) : mode{Mode}, route{Mode.m_route}, design{Mode.m_route.design}, vertex{Mode.m_route.design.vertices[Index]}, index{Index} {}
	void mark(part const What, int const Arc) const;
	void render_heading() const;
	void render_fit_button(std::size_t const clicked);
	void render_clicked();
	bool field(char const *Id, double &Value, float const Speed, char const *Format, ImU32 const Colour, char const *Tooltip, part const What);
	void render_adjoining();
	void render_sizes();
	void render_kinds();
	double percent(double const Share) const;
	bool arc_cant(int const Arc, double &Cant);
	bool render_arc(int const k);
	void render_compound();
	void render_recommended();
	void render_ramp(std::vector<alignment::result::cant_ramp> const &ramps, char const *Id, char const *Label, double &Offset, double &Length, std::size_t const Which, part const What);
	void render_ramps();
	void render_details();
	// the transitions follow the radii, which follow the points clicked: a few rounds settle them
	void reshape(auto const &Shape)
	{
		for (int pass = 0; pass < 3; ++pass)
		{
			Shape();
			if (false == route.hold || false == mode.route_hold_clicks(index))
				break;
		}
		changed = true;
	}

	editor_mode &mode;
	route_design &route;
	alignment::design &design;
	alignment::vertex &vertex;
	int const index;
	bool changed{false};
	// a transition or a cant changed, the edit done: the curve fitted to the points clicked again, its radii given by them
	bool settled{false};
	float half{0.0f}; // width of one of two fields in a row
	double total{0.0}; // of the shares of the arcs
	std::vector<double> cants; // of the arcs, as they were before the fields
};

// the field just drawn shows its part of the curve in the view while the mouse is over it or it's being edited
void editor_mode::route_vertex_fields::mark(part const What, int const Arc) const
{
	if (ImGui::IsItemActive())
		route.focus = {index, What, Arc, true};
	else if (false == route.focus.held && ImGui::IsItemHovered())
		route.focus = {index, What, Arc, false};
}

// named as the vertex is in the view, W1, W2..., with where it lies along the line
void editor_mode::route_vertex_fields::render_heading() const
{
	auto from{-1.0};
	auto to{-1.0};
	for (auto const &e : route.result.elements)
		if (e.vertex == index)
		{
			from = from < 0.0 ? e.chainage : from;
			to = e.chainage + e.length;
		}
	auto title{format(STR_C("Curve W%d"), index + 1)};
	if (from >= 0.0)
		title += format("   km %s - %s", profile::format_chainage(route.origin + from).c_str(), profile::format_chainage(route.origin + to).c_str());
	// the vertex picked in the view stands out
	auto const picked{route.vertex == index || route.grip == index};
	if (picked)
		ImGui::PushStyleColor(ImGuiCol_Text, ui_style::Ink(ImGui::ColorConvertU32ToFloat4(overlay_color::highlight)));
	ImGui::SeparatorText(title.c_str());
	if (picked)
		ImGui::PopStyleColor();
	mark(part::whole, 0);
	if (from >= 0.0)
	{
		if (ImGui::SmallButton(STR_C("Show in the view")))
			mode.route_show_curve(from, to);
		item_tooltip("The camera flies over the curve, which is lit up in the view while the mouse is over its fields");
		mark(part::whole, 0);
	}
}

void editor_mode::route_vertex_fields::render_fit_button(std::size_t const clicked)
{
	if (clicked >= 3)
	{
		ImGui::SameLine();
		if (ImGui::SmallButton(route.clicks.empty() ? STR_C("Fit to it") : STR_C("Fit to them")))
			changed |= mode.route_hold_clicks(index);
		if (route.clicks.empty())
			item_tooltip("The radii of the curve and their shares fitted again to the old track, the transitions and the cants as they are");
		else
			item_tooltip("The radii of the curve and their shares fitted again to the points clicked, the transitions and the cants as they are");
	}
}

// how far the curve is from the points clicked along it when it was laid
void editor_mode::route_vertex_fields::render_clicked()
{
	std::size_t clicked{0};
	double sum{0.0};
	double worst{0.0};
	for (auto const &state : route.click_states)
		if (state.vertex == index && false == state.corner && std::abs(state.offset) <= 3.0)
		{
			++clicked;
			sum += state.offset * state.offset;
			worst = std::max(worst, std::abs(state.offset));
		}
	if (clicked > 0)
	{
		ImGui::SameLine();
		ImVec4 colour{1.0f, 0.35f, 0.27f, 1.0f};
		if (worst <= 0.1)
			colour = ImVec4(0.35f, 0.86f, 0.43f, 1.0f);
		else if (worst <= 0.3)
			colour = ImVec4(1.0f, 0.78f, 0.24f, 1.0f);
		auto const average{std::sqrt(sum / static_cast<double>(clicked)) * 100.0};
		// with no points clicked kept, the points are the ones of the old track
		if (false == route.clicks.empty())
		{
			ImGui::TextColored(ui_style::Ink(colour), STR_C("points clicked %zu: %.0f cm on average, at most %.0f cm"), clicked, average, worst * 100.0);
			item_tooltip("The points clicked along the curve when it was laid, kept in the scenery, and how far the curve is from them now");
		}
		else
		{
			ImGui::TextColored(ui_style::Ink(colour), STR_C("off the old track: %.0f cm on average, at most %.0f cm"), average, worst * 100.0);
			item_tooltip("How far the curve is from the paths as they were when the fragment was selected");
		}
		mark(part::whole, 0);
		render_fit_button(clicked);
	}
}

bool editor_mode::route_vertex_fields::field(char const *Id, double &Value, float const Speed, char const *Format, ImU32 const Colour, char const *Tooltip, part const What)
{
	ImGui::SetNextItemWidth(half);
	auto const edited{ImGui::DragScalar(Id, ImGuiDataType_Double, &Value, Speed, nullptr, nullptr, Format)};
	// the radius is the user's own, the curve no longer fitted after it
	settled |= What != part::bend && ImGui::IsItemDeactivatedAfterEdit();
	mark(What, 0);
	auto const low{ImGui::GetItemRectMin()};
	auto const high{ImGui::GetItemRectMax()};
	ImGui::GetWindowDrawList()->AddRectFilled(low, ImVec2(low.x + 3.0f, high.y), Colour, 2.0f, ImDrawFlags_RoundCornersLeft);
	item_tooltip(Tooltip);
	return edited;
}

// the first curve, or the last one, may go on from the curve of the track adjoining at that end: it begins right there, its radius
// the one which begins it there, its entry, or exit, the transition between the two curves
void editor_mode::route_vertex_fields::render_adjoining()
{
	auto const count{static_cast<int>(design.vertices.size())};
	for (auto const atend : {false, true})
	{
		auto const radius{atend ? design.end_radius : design.start_radius};
		if ((atend ? index + 1 != count : index != 0) || radius <= 0.0 || radius >= 10000.0 || (atend && count == 1 && design.start_curved))
			continue;
		auto &curved{atend ? design.end_curved : design.start_curved};
		changed |= ImGui::Checkbox((format(atend ? STR_C("Goes into the curve of the track at the end (R %.0f m)") : STR_C("Goes on from the curve of the track at the start (R %.0f m)"), radius) + (atend ? "##curvedend" : "##curvedstart")).c_str(), &curved);
		item_tooltip("The curve begins right at the end of the fragment, at the curvature of the track adjoining there, where it turns the same way; its radius is the one "
		             "which begins it there, the transition at that end goes between the two curves");
	}
}

void editor_mode::route_vertex_fields::render_sizes()
{
	ImU32 const transition{IM_COL32(255, 140, 30, 255)};
	// a curve a trace laid slower than the line: told, and laid at the speed of the line once its radius is changed, made wider say
	if (vertex.speed > 0.0)
		ImGui::TextDisabled("%s", format(STR_C("Laid for %.0f km/h, slower than the line: a change of its radius lays it at the speed of the line"), vertex.speed).c_str());
	auto const inner{mode.m_route.turn.joined(mode.m_route.design) ? index : -1}; // the end of the curve where it goes on into its other half
	if (field("##radius", vertex.radius, 5.0f, vertex.compound ? STR_C("R1 %.0f m") : STR_C("R %.0f m"), overlay_color::grip, "Radius of the arc: drag sideways, or a double click to type it", part::bend))
	{
		changed = true;
		vertex.speed = 0.0;
	}
	ImGui::SameLine();
	changed |= field("##cant", vertex.cant, 1.0f, STR_C("cant %.0f mm"), IM_COL32(240, 170, 60, 255),
	                 vertex.compound ? "Height of the outer rail above the inner one on the sharpest arc; the arcs with no cant of their own get it in proportion to their curvature"
	                                 : "Height of the outer rail above the inner one",
	                 part::whole);
	if (inner != 1)
		changed |= field("##entry", vertex.transition_in, 1.0f, STR_C("entry %.0f m"), transition, "Length of the transition curve leading into the arc", part::entry);
	if (inner < 0)
		ImGui::SameLine();
	if (inner != 0)
		changed |= field("##exit", vertex.transition_out, 1.0f, STR_C("exit %.0f m"), transition, "Length of the transition curve leading out of the arc", part::exit);
}

void editor_mode::route_vertex_fields::render_kinds()
{
	if (ImGui::Checkbox(STR_C("Two transition curves, no arc"), &vertex.spirals))
	{
		changed = true;
		if (vertex.spirals)
			vertex.compound = false;
	}
	item_tooltip("The bend eased the way the lines are drawn: two transition curves meeting at the radius, with no arc between them and no cant; their lengths follow from the radius and the angle");
	if (false == vertex.spirals && ImGui::Checkbox(STR_C("Compound curve (several radii)"), &vertex.compound))
	{
		changed = true;
		// the radii change: the speed a trace laid the curve slower for was of the ones it fitted
		vertex.speed = 0.0;
		if (vertex.compound && vertex.arcs.empty())
			vertex.arcs.emplace_back(std::max(10.0, std::round(vertex.radius * 0.6 / 10.0) * 10.0), 0.0, 1.0);
	}
	if (false == vertex.spirals)
		item_tooltip("Curve made of arcs of different radii, each one its own path, joined with transitions");
}

double editor_mode::route_vertex_fields::percent(double const Share) const
{
	return total > 0.0 ? 100.0 * std::max(0.0, Share) / total : 0.0;
}

// the cant of one arc: the one in proportion to the curvature until it's given its own
bool editor_mode::route_vertex_fields::arc_cant(int const Arc, double &Cant)
{
	auto value{static_cast<std::size_t>(Arc) < cants.size() ? cants[Arc] : std::max(0.0, Cant)};
	auto edited{ImGui::DragScalar(format(STR_C("Cant of R%d (mm)"), Arc + 1).c_str(), ImGuiDataType_Double, &value, 1.0f, nullptr, nullptr, "%.0f")};
	settled |= ImGui::IsItemDeactivatedAfterEdit();
	mark(part::bend, Arc);
	if (edited)
		Cant = std::max(0.0, value);
	item_tooltip("The cant of this arc, ramped along the transition curves to the arcs either side of it; until it's set here, the cant of the curve in proportion to the curvature of the arc");
	ImGui::SameLine();
	if (Cant < 0.0)
		ImGui::TextDisabled("%s", STR_C("auto"));
	else if (ImGui::SmallButton(STR_C("auto")))
	{
		Cant = -1.0;
		edited = true;
		settled = true;
	}
	item_tooltip("The cant of the arc in proportion to its curvature again");
	return edited;
}

// one of the arcs after the first one. returns: true when it's to be taken out
bool editor_mode::route_vertex_fields::render_arc(int const k)
{
	auto &arc{vertex.arcs[k]};
	ImGui::PushID(k);
	ImGui::Separator();
	// any of the radii changed, as R1: the curve laid at the speed of the line again
	if (ImGui::DragScalar(format(STR_C("Radius R%d (m)"), k + 2).c_str(), ImGuiDataType_Double, &arc.radius, 5.0f, nullptr, nullptr, "%.0f"))
	{
		changed = true;
		vertex.speed = 0.0;
	}
	item_tooltip("Radius of this arc of the compound curve, in m");
	mark(part::bend, k + 1);
	ImGui::SameLine();
	auto const removed{ImGui::SmallButton("x")};
	item_tooltip("Takes this radius out of the curve");
	mark(part::bend, k + 1);
	changed |= ImGui::DragScalar(format(STR_C("Transition R%d-R%d (m)"), k + 1, k + 2).c_str(), ImGuiDataType_Double, &arc.transition, 1.0f, nullptr, nullptr, "%.0f");
	item_tooltip("Length in m of the transition curve between this arc and the one before it; 0: they meet directly");
	settled |= ImGui::IsItemDeactivatedAfterEdit();
	mark(part::between, k + 1);
	changed |= ImGui::DragScalar(format(STR_C("Share of R%d"), k + 2).c_str(), ImGuiDataType_Double, &arc.share, 0.01f, nullptr, nullptr, "%.2f");
	item_tooltip("The part of the angle of the curve this arc takes, against the shares of the other arcs; the percent beside it");
	mark(part::bend, k + 1);
	ImGui::SameLine();
	ImGui::TextDisabled("%.0f%%", percent(arc.share));
	changed |= arc_cant(k + 1, arc.cant);
	arc.radius = std::max(1.0, arc.radius);
	arc.transition = std::max(0.0, arc.transition);
	arc.share = std::max(0.0, arc.share);
	ImGui::PopID();
	return removed;
}

void editor_mode::route_vertex_fields::render_compound()
{
	total = std::max(0.0, vertex.share);
	for (auto const &arc : vertex.arcs)
		total += std::max(0.0, arc.share);
	cants = alignment::compound_cants(vertex);
	changed |= ImGui::DragScalar(format(STR_C("Share of R%d"), 1).c_str(), ImGuiDataType_Double, &vertex.share, 0.01f, nullptr, nullptr, "%.2f");
	item_tooltip("The part of the angle of the curve this arc takes, against the shares of the other arcs; the percent beside it");
	mark(part::bend, 0);
	ImGui::SameLine();
	ImGui::TextDisabled("%.0f%%", percent(vertex.share));
	changed |= arc_cant(0, vertex.first_cant);
	int removed{-1};
	for (int k = 0; k < static_cast<int>(vertex.arcs.size()); ++k)
		if (render_arc(k))
			removed = k;
	vertex.share = std::max(0.0, vertex.share);
	if (removed >= 0)
	{
		vertex.arcs.erase(vertex.arcs.begin() + removed);
		if (vertex.arcs.empty())
			vertex.compound = false;
		changed = true;
		vertex.speed = 0.0;
	}
	if (ImGui::SmallButton(STR_C("Add a radius")))
	{
		auto const last{vertex.arcs.empty() ? vertex.radius : vertex.arcs.back().radius};
		vertex.arcs.emplace_back(std::max(10.0, std::round(last * 0.8 / 10.0) * 10.0), 0.0, 1.0);
		changed = true;
		vertex.speed = 0.0;
	}
	item_tooltip("Another arc after the last one, the angle of the curve is shared out by the shares");
	ImGui::Separator();
}

void editor_mode::route_vertex_fields::render_recommended()
{
	if (ImGui::SmallButton(STR_C("Apply recommended for V")))
		reshape([this] { mode.route_recommend(vertex); });
	if (ImGui::IsItemHovered())
	{
		auto const recommended{alignment::recommend(design.speed, vertex.radius, design.norms)};
		ImGui::SetTooltip("%s\n%s", STR_C("Cant and transitions recommended for the design speed and the radius"),
		                  format(STR_C("For %.0f km/h: R min %.0f m, cant %.0f mm (equilibrium %.0f, min %.0f), transition %.0f m"), design.speed, recommended.radius_min, recommended.cant, recommended.cant_equilibrium, recommended.cant_min, recommended.transition).c_str());
	}
	if (false == vertex.spirals)
	{
		ImGui::SameLine();
		if (ImGui::SmallButton(STR_C("Transitions for these cants")))
			reshape([this] { alignment::norm_transitions(vertex, design.speed, design.norms); });
		item_tooltip("The transition curves as long as the norms ask for at these radii and cants, the cants staying: a cant lowered asks for longer ones");
		mark(part::whole, 0);
	}
}

void editor_mode::route_vertex_fields::render_ramp(std::vector<alignment::result::cant_ramp> const &ramps, char const *Id, char const *Label, double &Offset, double &Length, std::size_t const Which, part const What)
{
	ImGui::PushID(Id);
	auto along{Length < 0.0};
	if (ImGui::Checkbox(Label, &along))
	{
		// let go of the transition where it lay along it, to be moved from there
		if (along)
			Length = -1.0;
		else
			Length = Which < ramps.size() ? ramps[Which].to - ramps[Which].from : 0.0;
		Offset = 0.0;
		changed = true;
	}
	mark(What, 0);
	item_tooltip("The norms recommend the cant ramp along the transition curve; off it, it may lie on the straight before the curve or on the arc, a switch on the transition keeping the same cant all along");
	if (false == along)
	{
		ImGui::SetNextItemWidth(half);
		changed |= ImGui::DragScalar("##offset", ImGuiDataType_Double, &Offset, 0.5f, nullptr, nullptr, STR_C("into the curve %.1f m"));
		mark(What, 0);
		item_tooltip("How far, in m, the outer end of the ramp lies into the curve from its end; below 0 out along the straight next to it");
		ImGui::SameLine();
		ImGui::SetNextItemWidth(half);
		changed |= ImGui::DragScalar("##length", ImGuiDataType_Double, &Length, 0.5f, nullptr, nullptr, STR_C("length %.1f m"));
		mark(What, 0);
		item_tooltip("The length of the ramp, the cant rising evenly along it");
		Length = std::max(0.0, Length);
	}
	if (Which < ramps.size() && ramps[Which].to > ramps[Which].from)
		ImGui::TextDisabled(STR_C("km %s - %s, %.2f mm/m"), profile::format_chainage(route.origin + ramps[Which].from).c_str(), profile::format_chainage(route.origin + ramps[Which].to).c_str(),
		                    ramps[Which].cant / (ramps[Which].to - ramps[Which].from));
	ImGui::PopID();
}

// the cant ramps at the ends of the curve: along its transitions, or where they're put, off a switch laid on a transition say
void editor_mode::route_vertex_fields::render_ramps()
{
	auto const ramps_open{false == vertex.spirals && ImGui::TreeNode(STR_C("Cant ramps"))};
	if (false == vertex.spirals)
		item_tooltip("Where the cant rises at the ends of the curve: along its transition curves, or moved off them");
	if (ramps_open)
	{
		std::vector<alignment::result::cant_ramp> ramps;
		for (auto const &ramp : route.result.ramps)
			if (ramp.vertex == index)
				ramps.push_back(ramp);
		render_ramp(ramps, "in", STR_C("Ramp in along the transition curve"), vertex.ramp_in_offset, vertex.ramp_in_length, 0, part::entry);
		render_ramp(ramps, "out", STR_C("Ramp out along the transition curve"), vertex.ramp_out_offset, vertex.ramp_out_length, 1, part::exit);
		ImGui::TreePop();
	}
}

void editor_mode::route_vertex_fields::render_details()
{
	auto const details{ImGui::TreeNode(STR_C("Details"))};
	item_tooltip("The deflection, the tangents and the arc of the curve, what it gives at the design speed, and the turn the longer way");
	if (details)
	{
		for (auto const &curve : route.result.curves)
		{
			if (curve.vertex != index)
				continue;
			ImGui::Text(STR_C("Deflection %.4f deg, tangents %.2f / %.2f m, arc %.2f m"), glm::degrees(curve.deflection), curve.tangent_in, curve.tangent_out, curve.arc_length);
			ImGui::Text(STR_C("Unbalanced acc. %.3f m/s2, cant rate %.1f / %.1f mm/s, acc. rate %.3f / %.3f m/s3"), curve.unbalanced, curve.cant_rate_in, curve.cant_rate_out, curve.jerk_in, curve.jerk_out);
		}
		changed |= ImGui::Checkbox(STR_C("Turn the longer way (over 180 deg)"), &vertex.reverse_turn);
		item_tooltip("For the loops: the curve turns by more than a half circle");
		ImGui::TreePop();
	}
}

bool editor_mode::render_route_vertex(int const Index)
{
	auto &route{m_route};
	using part = route_design::curve_focus::part;
	auto &vertex{route.design.vertices[Index]};
	route_vertex_fields fields{*this, Index};
	ImGui::BeginGroup();
	fields.render_heading();
	fields.render_clicked();
	// two fields in a row, the name and the unit inside them, a bar in the colour of the element in the band and in the view
	fields.half = std::floor((ImGui::GetContentRegionAvail().x - ImGui::GetStyle().ItemSpacing.x) * 0.5f);
	fields.render_adjoining();
	fields.render_sizes();
	ImGui::PushItemWidth(110.0f);
	fields.render_kinds();
	if (vertex.compound)
		fields.render_compound();
	ImGui::PopItemWidth();
	vertex.radius = std::max(1.0, vertex.radius);
	vertex.transition_in = std::max(0.0, vertex.transition_in);
	vertex.transition_out = std::max(0.0, vertex.transition_out);
	vertex.cant = std::max(0.0, vertex.cant);
	fields.render_recommended();
	fields.render_ramps();
	fields.render_details();
	ImGui::EndGroup();
	if (route.focus.vertex != Index && false == route.focus.held && ImGui::IsItemHovered())
		route.focus = {Index, part::whole, 0, false};
	if (fields.settled && route.hold && false == route.turn.joined(route.design))
		fields.changed |= route_hold_clicks(Index);
	if (fields.changed)
		route.turn.follow(route.design, Index);
	return fields.changed;
}

void editor_mode::render_route_result()
{
	auto const &route{m_route};
	auto const &design{route.design};
	auto const &result{route.result};
	if (result.length > 0.0 && (result.start_extension > 0.0 || result.end_extension > 0.0))
		ImGui::Text(STR_C("Takes over %.2f m of the straight at the start, %.2f m at the end"), result.start_extension, result.end_extension);
	for (auto const &error : result.errors)
		ImGui::TextColored(ui_style::Ink(ImVec4(1.0f, 0.35f, 0.3f, 1.0f)), "%s", error.c_str());
	for (auto const &warning : result.warnings)
		ImGui::TextColored(ui_style::Ink(ImVec4(1.0f, 0.7f, 0.2f, 1.0f)), "%s", warning.c_str());

	ImGui::PushID("routeresult");
	auto const details{result.length > 0.0 && ImGui::TreeNode(STR_C("Details"))};
	if (result.length > 0.0)
		item_tooltip("The length of the design against the length of the paths now, and how many paths it needs");
	if (details)
	{
		auto const pieces{alignment::minimum_pieces(result, design)};
		ImGui::Text(STR_P("Length %.2f m (now %.2f m), %zu element", "Length %.2f m (now %.2f m), %zu elements", result.elements.size()), result.length, route.chain.length, result.elements.size());
		ImGui::TextDisabled(STR_C("Paths: %zu in the fragment, %zu needed%s"), route.chain.tracks.size(), pieces, pieces > route.chain.tracks.size() ? STR_C(" (copies of the neighbours will be added)") : "");
		ImGui::TreePop();
	}
	ImGui::PopID();
	auto const elements{ImGui::TreeNode(STR_C("Elements"))};
	item_tooltip("The straights, the transition curves and the arcs of the design one by one, with their km, length and radius in m");
	if (elements)
	{
		ImGui::TextDisabled(STR_C("Straight available beyond the ends: %.2f / %.2f m"), design.start_reserve, design.end_reserve);
		static std::array const kinds = {"straight", "transition", "arc", "transition", "transition between arcs"};
		for (auto const &e : result.elements)
			ImGui::Text("km %s  %-10s  L %8.2f m%s", profile::format_chainage(m_route.origin + e.chainage).c_str(), STR_C(kinds[static_cast<int>(e.kind)]), e.length, e.kind == alignment::element_kind::straight ? "" : (std::format("  R {} m", static_cast<int>(std::round(e.radius)))).c_str());
		ImGui::TreePop();
	}

	if (result.valid)
	{
		auto const apply{main_button(STR_C("Apply to the scenery"), ImVec2(-1.0f, 28.0f))};
		item_tooltip("Lays the paths of the line again by this design; Ctrl+Z takes it back");
		if (apply)
		{
			route_apply();
			first_step_done(first_step::plan_apply);
		}
	}
	else
	{
		if (false == route.laid.kept())
			ImGui::TextDisabled("%s", STR_C("Correct the errors to apply the design"));
		else if (ImGui::Button(STR_C("Back to the last one which fits")))
			route_back_to_laid();
	}
	if (route.laid.restored())
		editor_flow::message_line(STR_C("It goes no further: there's no room for the curve there"), editor_flow::kRefused);
	if (false == route.status.empty())
		ImGui::TextUnformatted(route.status.c_str());
}

editor_track::straight const &editor_mode::current_straight()
{
	if (auto *track{selected_track()}; track != m_straights.current_for)
	{
		m_straights.current_for = track;
		m_straights.handle = -1;
		m_straights.current = track != nullptr ? editor_track::find_straight(*track, m_straights.tolerance) : editor_track::straight{};
		find_neighbour_straights();
	}
	return m_straights.current;
}
