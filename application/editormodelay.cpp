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
#include "application/editormodeterrainmodel.h"
#include "editor/editorSettings.hpp"
#include "application/editoruilayer.h"
#include "application/editorcommandmenu.h"
#include "application/editorprojection.h"
#include "application/editormodeshared.h"
#include "application/editorgestures.h"
#include "application/editorflow.h"
#include "editor/editorFormat.hpp"
#include "editor/editorAlignmentStore.hpp"
#include "editor/editorSwitchStore.hpp"
#include "editor/editorGeometry.hpp"
#include "editor/editorGroundFollow.hpp"
#include "editor/editorIncludeInfo.hpp"

#include "utilities/Globals.h"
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
#include <glm/gtc/type_ptr.hpp>
#include <glm/gtc/matrix_transform.hpp>
#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstring>
#include <functional>
#include <iterator>
#include <limits>
#include <numbers>
#include <set>
#include <span>
#include <string_view>
#include <array>
#include <utility>
#include "application/editormodetrackshared.h"

using namespace track_mode;

namespace
{

// whether every point is of the mode tracing the photo; Modes_: of the points
template <typename Modes_> bool all_traced(Modes_ const &Modes)
{
	return std::ranges::all_of(Modes, [](auto const Mode) { return Mode == Modes_::value_type::traced; });
}

// the curve of the track of a free end the line goes on from or into: the one of a plain track always, the one of the diverging track
// of a switch where a curve is traced from it, Traced; the bends of straights begin there with a straight, the curvature jumping as at
// the start of the switch
// the way a line through the points heads at the last of them: along the circle through the last three, along the last two where they
// keep straight
glm::dvec2 heading_at_end(std::vector<glm::dvec2> const &Points)
{
	auto const count{Points.size()};
	auto const chord{Points[count - 1] - Points[count - 2]};
	if (count < 3)
		return chord;
	auto const &first{Points[count - 3]};
	auto const ab{Points[count - 2] - first};
	auto const ac{Points[count - 1] - first};
	auto const twice{2.0 * cross(ab, ac)};
	if (std::abs(twice) < 1e-6 * glm::length(ab) * glm::length(ac))
		return chord;
	auto const centre{first + glm::dvec2{ac.y * glm::dot(ab, ab) - ab.y * glm::dot(ac, ac), ab.x * glm::dot(ac, ac) - ac.x * glm::dot(ab, ab)} / twice};
	auto const radial{Points[count - 1] - centre};
	glm::dvec2 tangent{-radial.y, radial.x};
	return glm::dot(tangent, chord) < 0.0 ? -tangent : tangent;
}

// the heading a line begins with at a point with no heading of its own, along the points after it: along the circle through the first three
// points where the curve begins right there, along the first chord where the points show a straight first
glm::dvec2 heading_at_start(glm::dvec2 const &Start, std::vector<glm::dvec2> const &Points)
{
	auto const chord{Points.front() - Start};
	if (Points.size() < 2)
		return chord;
	auto const bend = [](glm::dvec2 const &A, glm::dvec2 const &B, glm::dvec2 const &C) {
		auto const lengths{glm::distance(A, B) * glm::distance(B, C) * glm::distance(A, C)};
		return lengths > 1e-9 ? 2.0 * cross(B - A, C - A) / lengths : 0.0;
	};
	// a chord much longer than the next one, or the points bending otherwise further on: a straight before the curve
	if (glm::length(chord) > 2.0 * glm::distance(Points[0], Points[1]))
		return chord;
	if (Points.size() > 2)
	{
		auto const first{bend(Start, Points[0], Points[1])};
		auto const next{bend(Points[0], Points[1], Points[2])};
		if (first * next <= 0.0 || std::abs(first - next) > 0.4 * std::abs(next))
			return chord;
	}
	return -heading_at_end({Points[1], Points[0], Start});
}

// a stretch fitted from its far end back, its points the other way round and the first one last, as the line runs: the arcs of its curve
// and their transitions in the other order, the offsets of the points but the first, the heading it leaves the first point with
alignment::trace_stretch turned_round(alignment::trace_stretch const &Fit)
{
	auto result{Fit};
	auto const &curve{Fit.vertices.front()};
	auto &turned{result.vertices.front()};
	turned.transition_in = curve.transition_out;
	turned.transition_out = curve.transition_in;
	if (curve.compound && false == curve.arcs.empty())
	{
		// the arcs from the far end: the first one of the vertex, then its arcs, each with the transition before it
		std::vector<alignment::compound_arc> arcs{{curve.radius, 0.0, curve.share, curve.first_cant}};
		arcs.insert(arcs.end(), curve.arcs.begin(), curve.arcs.end());
		std::ranges::reverse(arcs);
		// the transition between two arcs moves to the arc after it the other way round
		for (std::size_t i = arcs.size(); i-- > 1;)
			arcs[i].transition = arcs[i - 1].transition;
		turned.radius = arcs.front().radius;
		turned.share = arcs.front().share;
		turned.first_cant = arcs.front().cant;
		turned.arcs.assign(arcs.begin() + 1, arcs.end());
	}
	if (false == result.offsets.empty())
		result.offsets.pop_back();
	std::ranges::reverse(result.offsets);
	result.leaving = -Fit.leaving;
	return result;
}

// only a curve traced next to a free end goes on from its curve; the bends of straights begin with a straight there, out of the curve
// of a plain track by a transition, not as a compound curve of its radius and the one of the bend
bool goes_on_curved(editor_track::snap_target const &End, bool const Traced)
{
	return End.track != nullptr && Traced && (End.track->eType == tt_Normal || End.track->eType == tt_Switch);
}

// the curve of the track of a free end the line laid goes on from at its start, or into at its end: its radius, the side it turns to
// as the line runs and its cant leaning into the turn; nothing on a straight
void adjoining_curve(editor_track::snap_target const &End, bool const Atend, bool const Traced, double const Gauge, alignment::design &Design)
{
	if (false == goes_on_curved(End, Traced))
		return;
	auto const bend{editor_track::bend_at(*End.track, End.position)};
	if (false == bend.has_value() || std::abs(bend->curvature) < 1e-4)
		return;
	// the curvature as the track goes on beyond its end: the way the line runs at its start, against it at its end
	auto const curvature{Atend ? -bend->curvature : bend->curvature};
	auto const cant{Gauge * std::sin(glm::radians(bend->roll)) * (bend->curvature > 0.0 ? 1.0 : -1.0)};
	(Atend ? Design.end_radius : Design.start_radius) = 1.0 / std::abs(curvature);
	(Atend ? Design.end_turn : Design.start_turn) = curvature > 0.0 ? 1 : -1;
	(Atend ? Design.end_cant : Design.start_cant) = std::max(0.0, cant);
	(Atend ? Design.end_curved : Design.start_curved) = true;
	// the curve of a switch goes on at its radius, with no transition to another one in the switch's way
	(Atend ? Design.end_held : Design.start_held) = End.track->eType == tt_Switch;
}

} // namespace

// how long the steps of a preview of a line took, ms
struct editor_mode::lay_watch
{
	double oncursor{0.0};
	double snapping{0.0};
	double photoing{0.0};
	double bedding{0.0};
	double planning{0.0};
	std::chrono::steady_clock::time_point stamp{std::chrono::steady_clock::now()};

	double lap()
	{
		auto const now{std::chrono::steady_clock::now()};
		auto const time{std::chrono::duration<double, std::milli>(now - stamp).count()};
		stamp = now;
		return time;
	}
};

// another free end to join: the radius and the shape of the join chosen for the one before let go
void editor_mode::join_target(editor_track::snap_target const &Target)
{
	if (Target.track == m_join_track && Target.point == m_join_point)
		return;
	m_join_track = Target.track;
	m_join_point = Target.point;
	m_join_radius = 0.0;
	m_join_variant = 0;
}

void editor_mode::update_extend_tool(glm::vec2 const &cursor, bool const pointing)
{
	if (pointing)
		m_extend.mouse = cursor_terrain(m_extend.point.y);
	// nearly ahead of the end the track goes straight on
	if (m_track_layout == track_layout::arc)
	{
		constexpr double kAhead{0.02};
		auto const offset{plan_of(m_extend.mouse - m_extend.point)};
		if (auto const ahead{glm::dot(offset, m_extend.direction)}; ahead > 0.0 && std::abs(cross(m_extend.direction, offset)) < kAhead * ahead)
		{
			auto const on{plan_of(m_extend.point) + m_extend.direction * ahead};
			m_extend.mouse.x = on.x;
			m_extend.mouse.z = on.y;
		}
	}
	m_extend.snap = m_extend.track != nullptr ? snap_free_end(m_extend.mouse, cursor, m_extend.track, m_extend.track->iCategoryFlag & 15, {m_extend.track}) : editor_track::snap_target{};
	if (m_extend.snap.track == nullptr)
		m_extend.mouse.y = lay_heights_now() == editorSettings::lay_heights::level ? m_extend.point.y : bed_height(m_extend.mouse, plan_of(m_extend.mouse - m_extend.point), m_extend.track);
	join_target(m_extend.snap);
}

void editor_mode::update_switch_tool()
{
	m_switch.mouse = cursor_level(m_switch.point.y);
	recognise_connection();
	// a switch with no track takes the direction of its main track once the drag is long enough, dragged sideways after that it
	// takes the side; back by its start the direction is free again
	if (auto &tool{m_switch}; tool.free && tool.free_end.track == nullptr)
	{
		auto const offset{plan_of(tool.mouse - tool.point)};
		if (glm::length(offset) < kFreeSwitchRelease)
			tool.free_heading.reset();
		else if (false == tool.free_heading.has_value() && glm::length(offset) >= kFreeSwitchLock)
			tool.free_heading = glm::normalize(offset);
	}
}

namespace
{

// the place where one of the tracks ends in the plan, at the height it ends there at; the place as given where none does
glm::dvec3 ending_at(std::span<TTrack const *const> const Tracks, glm::dvec3 const &Place)
{
	for (auto const *track : Tracks)
	{
		if (track == nullptr || track->m_editorremoved)
			continue;
		for (auto const &path : track->m_paths)
		{
			if (auto const &start{path.points[segment_data::point::start]}; plan_distance(start, Place) < 0.05)
				return start;
			if (auto const &end{path.points[segment_data::point::end]}; plan_distance(end, Place) < 0.05)
				return end;
		}
	}
	return Place;
}

} // namespace

// the cursor of the laying: on the ground, turned by Alt, on a free end or on the height the track goes at
void editor_mode::update_lay_cursor(glm::dvec3 const &ground, glm::vec2 const &cursor, bool const pointing, lay_watch &watch)
{
	auto &lay{m_lay};
	// the track the line goes on from was deleted: there's no end to go on from
	if (lay.start.track != nullptr && lay.start.track->m_editorremoved)
		lay_cancel();
	// geometric ray, same as extend: Mouse_Position() is a delayed depth pick and lags the cursor
	double height{ground.y};
	if (false == lay.points.empty())
		height = lay.points.back().y;
	else if (lay.start.track != nullptr)
		height = lay.start.position.y;
	if (pointing)
		lay.mouse = typed_lay(cursor_terrain(height));
	watch.oncursor = watch.lap();
	if (pointing)
	{
		lay.skew.clear();
		// the straight turned in steps, chosen in the panel or with Alt
		if (lay_steps_angle() && m_typed.empty() && false == lay.points.empty())
			lay.mouse = lay_angle_snap(lay.mouse, lay.skew);
		lay.mouse_snap = m_typed.empty() ? snap_free_end(lay.mouse, cursor, nullptr, kRailCategory, {}) : editor_track::find_free_end(nullptr, kRailCategory, lay.mouse, kLaySnapRadius, {});
		// tracing the photo a free end is reached on the ground, within a metre: the end of the track beside isn't the one clicked at
		if (lay_traced() && lay.mouse_snap.track != nullptr && plan_distance(lay.mouse_snap.position, lay.mouse) > kTraceSnap)
			lay.mouse_snap = {};
	}
	watch.snapping = watch.lap();
	// tracing the photo the cursor goes onto the axis of the track seen on it, unless a free end is reached or it's to stay where it is
	if (pointing)
	{
		lay.photo.reset();
		lay.photo_miss = photo_snap::result::miss::none;
		lay.photo_free = lay_traced() && lay.photo_axes == ImGui::GetIO().KeyAlt;
		if (lay_traced() && lay.mouse_snap.track == nullptr && m_typed.empty() && false == lay.photo_free)
			lay_photo_snap();
	}
	lay_follow_done();
	watch.photoing = watch.lap();
	std::erase_if(lay.photo_runs, [&lay](lay_tool::photo_run const &Run) { return Run.first + Run.count > lay.points.size(); });
	if (lay.mouse_snap.track != nullptr)
		lay.mouse_height = click_heights::source::fixed;
	else if (pointing)
		lay.mouse = lay_bed(lay.mouse, &lay.mouse_height);
	watch.bedding = watch.lap();
	if (false == m_extend.active)
		join_target(lay.points.empty() ? editor_track::snap_target{} : lay.mouse_snap);
	lay_trim();
}

// the cursor the line is worked out for, and the line shown meanwhile, let go where they're no longer of the points clicked
void editor_mode::settle_lay_cursor()
{
	auto &lay{m_lay};
	// the line worked out last stays shown as long as the points clicked go on from its ones; one through a point taken back doesn't
	if (lay.shown.has_value() && (lay.shown->points.size() > lay.points.size() || false == std::equal(lay.shown->points.begin(), lay.shown->points.end(), lay.points.begin())))
		lay.shown.reset();
	// the line is worked out for the cursor where it was when its fits were asked for, till the thread has done them all, frame after
	// frame: then for where the cursor is by then. Another point clicked, or a track changed, the cursor is taken where it is
	if (auto const &settling{lay.settling};
	    false == lay.whole || (settling.has_value() && (settling->points != lay.points || settling->modes != lay.modes || settling->mode != lay.mode || settling->edits != m_track_edits)))
		lay.settling.reset();
	if (false == lay.settling.has_value())
		lay.settling = lay_tool::settling_cursor{lay.mouse, lay.mouse_snap, lay.points, lay.modes, lay.mode, m_track_edits};
}

// a slow preview tells in the log where the time went: the cursor on the ground, the snap, the height, the plan of the line
void editor_mode::log_slow_lay(std::vector<lay_mode> const &modes, bool const joined, lay_watch const &watch) const
{
	auto const &lay{m_lay};
	if (watch.oncursor + watch.snapping + watch.photoing + watch.bedding + watch.planning > 30.0)
	{
		std::string kinds;
		for (auto const mode : modes)
			kinds += mode == lay_mode::curve ? 'c' : 's';
		WriteLog(format("Editor: slow lay preview: cursor on the ground %.0f ms, snap %.0f ms, photo %.0f ms, height %.0f ms, plan %.0f ms; points %s, from a free end %d, to one %d, %zu pieces, L %.0f m%s", watch.oncursor, watch.snapping, watch.photoing, watch.bedding,
		                watch.planning, kinds.c_str(), lay.start.track != nullptr ? 1 : 0, joined ? 1 : 0, lay.preview.size(), lay.preview_length,
		                lay.preview_error.empty() ? "" : (", " + lay.preview_error).c_str()),
		         logtype::generic);
	}
}

// the line through the points clicked and the cursor, or the one worked out last while its fits are done
void editor_mode::update_lay_line(lay_watch &watch)
{
	auto &lay{m_lay};
	auto const &mouse{lay.settling->mouse};
	// the cursor is the next point, in the mode it would be clicked in
	auto points{lay.points};
	auto modes{lay.modes};
	auto end{lay.settling->snap};
	if (end.track != nullptr && glm::distance(end.position, points.front()) > 1.0)
	{
		points.push_back(end.position);
		modes.push_back(lay.mode);
	}
	else
	{
		end = {};
		// the line traced is the one of the points clicked: the cursor isn't one of them, a leg to it is drawn apart; but over a track, where
		// a click ends the line with a turnout into it
		if ((false == lay_traced() || station_end_at(mouse)) && plan_distance(mouse, points.back()) > 1.0)
		{
			points.push_back(mouse);
			modes.push_back(lay.mode);
		}
	}
	// the turnouts of the line traced, its crossover, its run alongside a track: drawn and told by the view
	lay.station = lay_traced() ? traced_station_of(points) : traced_station{};
	// the line traced is the one of the points clicked, and of the free end reached: worked out once for them, not at every frame
	std::vector<double> traced_key;
	if (lay_traced())
	{
		for (auto const &point : points)
			traced_key.insert(traced_key.end(), {point.x, point.y, point.z});
		traced_key.insert(traced_key.end(), {end.track != nullptr ? 1.0 : 0.0, static_cast<double>(m_track_edits), static_cast<double>(lay_heights_now()), lay.style.velocity});
		// the setup and the norms the curves are checked by: "It's a side track" lays again a curve refused on a main one
		if (lay.shown.has_value() && traced_key == lay.traced_key && trace_settings() == lay.traced_with)
		{
			auto const &shown{*lay.shown};
			lay.preview = shown.preview;
			lay.preview_error = shown.error;
			lay.preview_length = shown.length;
			lay.plan = shown.plan;
			m_eased_last = shown.eased;
			m_join_last = shown.join;
			return;
		}
	}
	m_fits_waiting = false;
	m_grades_waiting = false;
	m_follow_preview = true;
	lay.preview = lay_pieces(points, modes, end, lay.preview_length, lay.preview_error, &lay.plan);
	m_follow_preview = false;
	// shown with a stopgap grade line while the fitter works on it: worked out again the next frame, not kept for these points, so the
	// grade line fitted is taken once it's done rather than at the next click
	lay.traced_key = m_grades_waiting ? std::vector<double>{} : traced_key;
	if (false == traced_key.empty())
		lay.traced_with = trace_settings();
	if (false == m_fits_waiting || false == lay.whole)
	{
		lay.shown = lay_tool::worked_out{lay.preview, lay.preview_error, lay.preview_length, lay.plan, m_eased_last, m_join_last, lay.points};
		lay.settling.reset();
	}
	else if (lay.shown.has_value())
	{
		// all of what the line shown was worked out with: the readout tells of it too
		auto const &shown{*lay.shown};
		lay.preview = shown.preview;
		lay.preview_error = shown.error;
		lay.preview_length = shown.length;
		lay.plan = shown.plan;
		m_eased_last = shown.eased;
		m_join_last = shown.join;
	}
	watch.planning = watch.lap();
	log_slow_lay(modes, end.track != nullptr, watch);
}

void editor_mode::update_build_tools()
{
	glm::dvec3 const ground{cursor_ground()};
	auto const &io{ImGui::GetIO()};
	glm::vec2 const cursor{io.MousePos.x, io.MousePos.y};
	m_straights.detour_mouse = ground;
	// the pointer over a panel points at no ground: the line shown stays as it was, rather than gaining a leg to where the pointer
	// is under the panel. A drag begun in the view goes on over a panel, the panel doesn't take the mouse then
	bool const pointing{m_cursor_override.has_value() || (ImGui::IsMousePosValid() && false == io.WantCaptureMouse)};
	if (m_extend.active)
		update_extend_tool(cursor, pointing);
	if (m_switch.placing)
		update_switch_tool();
	auto &lay{m_lay};
	lay.preview.clear();
	lay.preview_error.clear();
	lay.preview_length = 0.0;
	if (false == lay.active)
		return;
	// the turnouts traced on the photo are fitted of the templates of the switch tool
	if (lay_traced())
		station_templates();
	lay_glide();
	lay_watch watch;
	update_lay_cursor(ground, cursor, pointing, watch);
	// the terrain came under the points clicked before it: they take its height, and the line shown with them; Enter waiting for it
	// lays the line once it's there
	lay_settle_heights();
	if (lay_waiting())
		lay_wait_end();
	lay.plan = {};
	if (lay.points.empty())
	{
		lay.station = {};
		lay.shown.reset();
		lay.settling.reset();
		return;
	}
	settle_lay_cursor();
	update_lay_line(watch);
}

bool editor_mode::free_end(TTrack &Track, int const Path, bool const Atend, extend_tool &Tool)
{
	editor_track::point_ref const point{Path, Atend ? editor_track::point_kind::end : editor_track::point_kind::start};
	if (Path < 0 || Path >= static_cast<int>(Track.m_paths.size()) || editor_track::is_connected(Track, point))
		return false;
	auto const &path{Track.m_paths[Path]};
	auto const &start{path.points[segment_data::point::start]};
	auto const &end{path.points[segment_data::point::end]};
	auto const &control1{path.points[segment_data::point::control1]};
	auto const &control2{path.points[segment_data::point::control2]};
	glm::dvec3 tangent;
	if (Atend)
		tangent = control2 != glm::dvec3{} ? -control2 : end - (start + control1);
	else
		tangent = -(control1 != glm::dvec3{} ? control1 : (end + control2) - start);
	glm::dvec2 const planar{tangent.x, tangent.z};
	if (glm::length(planar) < 1e-6)
		return false;
	Tool.path = Path;
	Tool.atend = Atend;
	Tool.track = &Track;
	Tool.point = editor_track::point_position(Track, point);
	Tool.direction = glm::normalize(planar);
	Tool.grade = tangent.y / glm::length(planar);
	Tool.mouse = Tool.point;
	return true;
}

bool editor_mode::chosen_free_end(extend_tool &Tool) const
{
	auto *track{selected_track()};
	if (track == nullptr || (track->eType != tt_Normal && track->eType != tt_Switch) || false == editor_track::is_supported(*track))
		return false;
	if (m_track_point.valid() && editor_track::is_end(m_track_point.kind) && free_end(*track, m_track_point.path, m_track_point.kind == editor_track::point_kind::end, Tool))
		return true;
	for (int i = 0; i < static_cast<int>(track->m_paths.size()); ++i)
		for (auto const atend : {true, false})
			if (free_end(*track, i, atend, Tool))
				return true;
	return false;
}

bool editor_mode::start_extend(editor_track::snap_target const &End)
{
	auto *track{End.track};
	if (track == nullptr || (track->eType != tt_Normal && track->eType != tt_Switch) || false == editor_track::is_supported(*track))
		return false;
	extend_tool tool;
	if (false == free_end(*track, End.point.path, End.point.kind == editor_track::point_kind::end, tool))
		return false;
	auto const &io{ImGui::GetIO()};
	m_extend = tool;
	m_extend.origin = End;
	m_extend.pressed = {io.MousePos.x, io.MousePos.y};
	m_extend.active = true;
	if (track->eType == tt_Switch && End.point.path == 1 && End.point.kind == editor_track::point_kind::end)
		m_extend.line = editor_track::find_straight(*track, m_straights.tolerance).tracks;
	return true;
}

bool editor_mode::extend_snap(editor_track::snap_target &Target) const
{
	auto const &tool{m_extend};
	if (false == tool.active || tool.track == nullptr)
		return false;
	Target = tool.snap;
	return Target.track != nullptr && glm::distance(Target.position, tool.point) > 0.5;
}

glm::dvec3 editor_mode::cursor_ground() const
{
	glm::dvec3 const ground{Global.pCamera.Pos + GfxRenderer->Mouse_Position()};
	if (GfxRenderer->Mouse_Hit())
		return ground;
	screen_projection const projection;
	if (glm::dvec3 level; projection.on_level(ImGui::GetIO().MousePos, 0.0, level))
		return level;
	return {ground.x, 0.0, ground.z};
}

glm::dvec3 editor_mode::cursor_level(double const Height) const
{
	if (m_cursor_override.has_value())
		return glm::dvec3{m_cursor_override->x, Height, m_cursor_override->z};
	glm::dvec3 const ground{cursor_ground()};
	screen_projection const projection;
	glm::dvec3 level;
	if (false == projection.on_level(ImGui::GetIO().MousePos, Height, level) || (false == Global.editor_tracks && glm::distance(level, glm::dvec3{Global.pCamera.Pos}) > static_cast<double>(kMaxPlacementDistance)))
		return ground;
	return level;
}

editor_track::snap_target editor_mode::snap_free_end(glm::dvec3 const &Near, glm::vec2 const &Screen, TTrack const *Self, int const Category, std::vector<TTrack const *> const &Exclude) const
{
	screen_projection const projection;
	auto const reach{Global.EditorOrtho ? std::max(kJointRange, static_cast<double>(Global.EditorOrthoExtent) * 2.0) : kJointRange};
	editor_track::snap_target result;
	auto best{kSnapPixels * kSnapPixels};
	for (auto const &candidate : editor_track::free_ends(Self, Category, glm::dvec3{Global.pCamera.Pos}, reach, Exclude))
	{
		ImVec2 screen;
		if (false == projection.project(candidate.position, screen))
			continue;
		auto const distance{(screen.x - Screen.x) * (screen.x - Screen.x) + (screen.y - Screen.y) * (screen.y - Screen.y)};
		if (distance < best)
		{
			best = distance;
			result = candidate;
		}
	}
	if (result.track == nullptr && m_track_snap_radius > 0.0f)
		result = editor_track::find_free_end(Self, Category, Near, m_track_snap_radius, Exclude);
	return result;
}

std::vector<glm::dvec3> const &editor_mode::free_end_points(glm::dvec3 const &Centre, double const Reach) const
{
	auto &cache{m_free_end_cache};
	if (cache.edits != m_track_edits || glm::distance(cache.centre, Centre) > cache.reach * 0.25 || Reach > cache.reach * 1.01 || Reach < cache.reach * 0.5)
	{
		cache.edits = m_track_edits;
		cache.centre = Centre;
		cache.reach = Reach * 1.25;
		cache.points.clear();
		for (auto const &end : editor_track::free_ends(nullptr, kRailCategory, Centre, cache.reach, {}))
			cache.points.push_back(end.position);
	}
	return cache.points;
}

// the cursor as a ring on the ground, of about the width of the track, to be laid over it on the photo
void editor_mode::draw_cursor_ring(glm::dvec3 const &Point) const
{
	screen_projection const projection;
	ImVec2 centre;
	if (ImGui::GetIO().WantCaptureMouse || false == projection.project(Point, centre))
		return;
	auto *drawlist{ImGui::GetBackgroundDrawList(ImGui::GetMainViewport())};
	double constexpr kCursorRadius{0.75}; // m
	int constexpr kCursorSteps{36};
	auto const on_ring = [&](int const Step) {
		auto const angle{2.0 * glm::pi<double>() * Step / kCursorSteps};
		return Point + glm::dvec3{std::cos(angle) * kCursorRadius, 0.0, std::sin(angle) * kCursorRadius};
	};
	for (int i = 0; i < kCursorSteps; ++i)
		projection.line(drawlist, on_ring(i), on_ring(i + 1), IM_COL32(255, 255, 255, 240), 1.5f);
	drawlist->AddCircleFilled(centre, 1.5f, IM_COL32(255, 255, 255, 240));
	ImGui::SetMouseCursor(ImGuiMouseCursor_None);
}

void editor_mode::draw_free_ends(TTrack const *Self, int const Category, std::span<TTrack const *const> const Exclude) const
{
	screen_projection const projection;
	auto *drawlist{ImGui::GetBackgroundDrawList(ImGui::GetMainViewport())};
	auto const &display{ImGui::GetIO().DisplaySize};
	auto const reach{Global.EditorOrtho ? std::max(kJointRange, static_cast<double>(Global.EditorOrthoExtent) * 2.0) : std::min(kJointRange, kDotsRange)};
	for (auto const &candidate : editor_track::free_ends(Self, Category, glm::dvec3{Global.pCamera.Pos}, reach, Exclude))
	{
		ImVec2 screen;
		if (projection.project(candidate.position, screen) && screen.x >= 0.0f && screen.y >= 0.0f && screen.x <= display.x && screen.y <= display.y)
			drawlist->AddCircle(screen, 7.0f, IM_COL32(255, 60, 255, 170), 12, 1.5f);
	}
}

bool editor_mode::switch_reach(glm::dvec3 const &Ground, glm::dvec3 &Point)
{
	auto const *selected{selected_track()};
	if (m_track_tab != track_tab::turnout || m_switch.armed < 0 || selected == nullptr || selected->eType != tt_Normal || selected->m_paths.empty())
		return false;
	if (auto const &line{current_straight()}; false == line.tracks.empty())
	{
		auto const along{std::clamp(line.along(Ground), 0.0, line.length)};
		Point = line.start + glm::dvec3{line.direction.x, line.grade, line.direction.y} * along;
	}
	else
	{
		Point = editor_track::point_at(*selected, editor_track::nearest_parameter(*selected, Ground));
	}
	return plan_distance(Point, Ground) <= kSwitchReach;
}

void editor_mode::handle_drag_start(glm::dvec3 const &Anchor)
{
	auto const &io{ImGui::GetIO()};
	m_handle_drag = {};
	m_handle_drag.active = true;
	m_handle_drag.from = {io.MousePos.x, io.MousePos.y};
	m_handle_drag.height = Anchor.y;
	m_handle_drag.position = Anchor;
	screen_projection const projection;
	if (glm::dvec3 level; projection.on_level(io.MousePos, Anchor.y, level))
		m_handle_drag.offset = {Anchor.x - level.x, 0.0, Anchor.z - level.z};
}

bool editor_mode::handle_drag_step(glm::dvec3 &Position, TTrack const *Ground)
{
	auto &drag{m_handle_drag};
	auto const &io{ImGui::GetIO()};
	if (false == drag.active)
		return false;
	if (false == io.MouseDown[0])
	{
		drag = {};
		return false;
	}
	if (glm::vec2 const mouse{io.MousePos.x, io.MousePos.y}; false == drag.moved && glm::length(mouse - drag.from) < kDragPixels)
		return false;
	drag.moved = true;
	screen_projection const projection;
	if (glm::dvec3 level; projection.on_level(io.MousePos, drag.height, level) && (Global.editor_tracks || glm::distance(level, glm::dvec3{Global.pCamera.Pos}) <= static_cast<double>(kMaxPlacementDistance)))
	{
		drag.position = level + drag.offset;
		if (Ground != nullptr && false == io.KeyShift)
			drag.position.y = bed_height(drag.position, {0.0, 0.0}, Ground);
		else
			drag.position.y = drag.height;
	}
	Position = drag.position;
	return true;
}

void editor_mode::point_drag_start(editor_track::point_ref const &Point)
{
	auto const *track{selected_track()};
	m_track_point = Point;
	m_point_drag = {};
	// the points of a track of a line of the model aren't dragged by hand: the line is edited in the route design
	if (track == nullptr || false == Point.valid() || Point.path >= static_cast<int>(track->m_paths.size()) || model_track(track) != nullptr)
		return;
	auto const &io{ImGui::GetIO()};
	m_point_drag.active = true;
	m_point_drag.from = {io.MousePos.x, io.MousePos.y};
	m_point_drag.height = editor_track::point_position(*track, Point).y;
}

// the drag has gone far enough to move the point: what it takes with it and the step of the history; false where the geometry can't be
// edited, the drag given up
bool editor_mode::point_drag_begin(TTrack *track)
{
	auto &drag{m_point_drag};
	if (std::string reason; false == editor_track::can_edit_geometry(*track, reason))
	{
		ui()->set_status(reason, true);
		drag = {};
		return false;
	}
	drag.moved = true;
	m_track_drag = {track};
	m_track_drag_points.clear();
	m_track_joints.clear();
	m_track_snap = {};
	if (editor_track::is_end(m_track_point.kind) && m_track_drag_connected)
	{
		for (auto const &connection : editor_track::connected_points(*track, editor_track::point_position(*track, m_track_point)))
		{
			if (std::string neighbourreason; false == editor_track::can_edit_geometry(*connection.first, neighbourreason))
				continue;
			m_track_drag_points.emplace_back(connection);
			if (std::ranges::find(m_track_drag, connection.first) == m_track_drag.end())
				m_track_drag.emplace_back(connection.first);
		}
	}
	std::vector<std::pair<TTrack *, editor_track::state>> states;
	for (auto *dragged : m_track_drag)
		states.emplace_back(dragged, editor_track::capture(*dragged));
	push_track_snapshot(std::move(states));
	drag.step = m_history.size();
	records_watch_begin();
	return true;
}

void editor_mode::point_drag_update()
{
	auto &drag{m_point_drag};
	if (false == drag.active)
		return;
	auto const &io{ImGui::GetIO()};
	if (false == io.MouseDown[0])
	{
		point_drag_finish();
		return;
	}
	auto *track{selected_track()};
	if (track == nullptr || false == m_track_point.valid() || m_track_point.path >= static_cast<int>(track->m_paths.size()))
	{
		drag = {};
		return;
	}
	glm::vec2 const mouse{io.MousePos.x, io.MousePos.y};
	if (false == drag.moved && (glm::length(mouse - drag.from) < kDragPixels || false == point_drag_begin(track)))
		return;
	screen_projection const projection;
	glm::dvec3 position;
	if (false == projection.on_level(io.MousePos, drag.height, position) || (false == Global.editor_tracks && glm::distance(position, glm::dvec3{Global.pCamera.Pos}) > static_cast<double>(kMaxPlacementDistance)))
		return;
	// an end goes onto the ground at the height of the ballast, as a point laid; with Shift it keeps its height
	if (editor_track::is_end(m_track_point.kind) && false == io.KeyShift)
	{
		auto const &path{track->m_paths[m_track_point.path]};
		auto const tangent{geometry::bezier{path}.first(m_track_point.kind == editor_track::point_kind::end ? 1.0 : 0.0)};
		position.y = bed_height(position, plan_of(tangent), track);
	}
	m_track_snap = {};
	if (editor_track::is_end(m_track_point.kind) && m_track_drag_points.empty())
	{
		std::vector<TTrack const *> const exclude(m_track_drag.begin(), m_track_drag.end());
		m_track_snap = snap_free_end(position, mouse, track, track->iCategoryFlag & 15, exclude);
		if (m_track_snap.track != nullptr)
			position = m_track_snap.position;
	}
	editor_track::move_point(*track, m_track_point, position);
	for (auto const &[moved, point] : m_track_drag_points)
		editor_track::move_point(*moved, point, position);
	m_track_dirty = true;
	commit_track_drag(false);
}

void editor_mode::point_drag_finish()
{
	auto const drag{m_point_drag};
	m_point_drag = {};
	if (false == drag.active || false == drag.moved)
		return;
	if (auto *track{selected_track()}; track != nullptr && m_track_snap.track != nullptr && m_track_point.valid())
	{
		editor_track::snap_point(*track, m_track_point, m_track_snap, m_track_align_tangent);
		m_track_dirty = true;
	}
	m_track_snap = {};
	commit_track_drag(true);
	records_watch_end();
	m_track_drag.clear();
	m_track_drag_points.clear();
	m_track_joints.clear();
}

std::optional<alignment::lay_result> editor_mode::eased_layout(TTrack const *From, glm::dvec3 const &Point, glm::dvec2 const &Direction, glm::dvec3 const &Target, double const Radius) const
{
	m_eased_last.reset();
	// from the end of a curved track the line goes on from its curvature: a curve from it, a straight after a transition out of it, never
	// with a jump of the curvature at the end; at the diverging track of a switch a curve from it, a straight right from its end, as the
	// switch goes on with a straight
	if (From == nullptr || (From->eType != tt_Normal && (From->eType != tt_Switch || m_track_layout == track_layout::straight)))
		return std::nullopt;
	auto const end{editor_track::bend_at(*From, Point)};
	if (false == end.has_value())
		return std::nullopt;
	alignment::lay_request request;
	request.start.position = Point;
	request.start.direction = Direction;
	request.start.roll = end->roll;
	request.curvature = end->curvature;
	request.target = Target;
	switch (m_track_layout)
	{
	case track_layout::straight: request.kind = alignment::lay_kind::straight; break;
	case track_layout::arc: request.kind = alignment::lay_kind::arc; break;
	case track_layout::straight_arc: request.kind = alignment::lay_kind::straight_arc; break;
	default: request.kind = alignment::lay_kind::arc_straight; break;
	}
	request.radius = Radius;
	request.speed = design_speed(From, nullptr);
	request.piece_length = m_lay.piece_length;
	request.norms = laying_norms();
	// the diverging track of a switch has no cant: the line out of its curve is laid for the speed the curve lets with the unbalanced
	// acceleration alone, as ease_out_of does
	if (From->eType == tt_Switch && std::abs(end->curvature) > 1e-9)
		request.speed = std::min(request.speed, std::sqrt(12.96 * request.norms.unbalanced / std::abs(end->curvature)));
	if (false == m_eased_cache.has_value() || m_eased_cache->first != request)
		m_eased_cache.emplace(request, alignment::lay_on(request));
	m_eased_last = m_eased_cache->second;
	return m_eased_last;
}

namespace
{

// the cant of a track joined goes on into the track laid, whatever shape that one has: its difference fades along the pieces from the
// joint, over as many of them as the cant takes at the ramp a transition curve has at the least, or over all of them where they're shorter
void lead_cant(std::vector<segment_data> &Pieces, double const Roll, alignment::limits const &Norms, double const Speed, bool const From_start)
{
	if (Pieces.empty())
		return;
	auto const here{From_start ? Pieces.front().rolls[0] : Pieces.back().rolls[1]};
	auto const difference{Roll - static_cast<double>(here)};
	if (std::abs(difference) < 1e-3)
		return;
	// the ramp the norms ask for at the speed, as a transition curve has it; over all the pieces where they're shorter
	auto const wanted{alignment::cant_ramp_length(Speed, Norms.gauge * std::abs(std::sin(glm::radians(difference))), Norms)};
	std::vector<double> lengths;
	auto reach{0.0};
	for (std::size_t i = 0; i < Pieces.size(); ++i)
	{
		lengths.push_back(geometry::bezier{Pieces[From_start ? i : Pieces.size() - 1 - i]}.plan_length());
		if (reach < wanted)
			reach += lengths.back();
	}
	auto along{0.0};
	std::size_t i{0};
	while (i < Pieces.size() && along < reach)
	{
		auto &piece{Pieces[From_start ? i : Pieces.size() - 1 - i]};
		auto const nearer{difference * (1.0 - along / reach)};
		along += lengths[i];
		auto const further{difference * (1.0 - std::min(along / reach, 1.0))};
		piece.rolls[From_start ? 0 : 1] += static_cast<float>(nearer);
		piece.rolls[From_start ? 1 : 0] += static_cast<float>(further);
		++i;
	}
}

} // namespace

// the curve of the end of the diverging track of a switch carried on with its radius, as far round as the cursor; false where the end
// isn't such a one
bool editor_mode::extend_along_branch(std::vector<segment_data> &result) const
{
	auto const &tool{m_extend};
	if (m_track_layout == track_layout::straight || tool.track == nullptr || tool.track->eType != tt_Switch || tool.track->m_paths.size() <= 1 || tool.path != 1 || false == tool.atend)
		return false;
	auto const &diverging{tool.track->m_paths[1]};
	bezier const curve{diverging};
	auto const begin{plan_of(curve.first(0.0))};
	auto const finish{plan_of(curve.first(1.0))};
	auto const turn{glm::length(begin) > 1e-9 && glm::length(finish) > 1e-9 ? geometry::signed_angle(begin, finish) : 0.0};
	if (auto const branch{editor_track::branch_radius(diverging)}; branch > 0.0)
	{
		int const side{turn > 0.0 ? 1 : -1};
		auto const &direction{tool.direction};
		auto const centre{plan_of(tool.point) + glm::dvec2{-direction.y, direction.x} * (side * branch)};
		auto angle{geometry::signed_angle(plan_of(tool.point) - centre, plan_of(tool.mouse) - centre) * side};
		// the cursor past the half circle: the curve goes on round to it, short of a loop
		constexpr double kFull{2.0 * std::numbers::pi};
		if (angle < glm::radians(geometry::kWidestArc) - kFull)
			angle += kFull;
		if (angle * branch < 0.5)
			return true;
		auto pieces{arc_pieces(tool.point, direction, tool.grade, branch, angle, side)};
		for (auto &piece : pieces)
			piece.rolls = {diverging.rolls[1], diverging.rolls[1]};
		follow_ground(pieces, tool.point.y, tool.grade, tool.mouse.y, std::numeric_limits<double>::quiet_NaN(), tool.track);
		result = std::move(pieces);
		return true;
	}
	return false;
}

std::vector<segment_data> editor_mode::extend_pieces() const
{
	m_eased_last.reset();
	std::vector<segment_data> result;
	auto const &tool{m_extend};
	if (editor_track::snap_target target; extend_snap(target))
	{
		editor_track::branch_link link;
		if (std::string reason; plan_branch_link(link, reason))
		{
			m_join_last = {};
			return link.pieces;
		}
		double length;
		std::string error;
		return join_pieces(tool.track, {tool.path, tool.atend ? editor_track::point_kind::end : editor_track::point_kind::start}, tool.point, tool.direction, target, length, error);
	}
	m_join_last = {};
	auto radius{m_lay.radius};
	if (auto const values{typed_values()}; false == values.empty() && (m_track_layout == track_layout::arc_straight || m_track_layout == track_layout::straight_arc) && std::abs(values[0]) >= 1.0)
		radius = std::abs(values[0]);
	if (extend_along_branch(result))
		return result;
	auto const eased{eased_layout(tool.track, tool.point, tool.direction, tool.mouse, radius)};
	auto pieces{eased.has_value() && false == eased->pieces.empty() ? eased->pieces : editor_track::layout_pieces(m_track_layout, tool.point, tool.direction, tool.grade, tool.mouse, radius)};
	follow_ground(pieces, tool.point.y, tool.grade, tool.mouse.y, std::numeric_limits<double>::quiet_NaN(), tool.track);
	if (tool.track != nullptr)
		lead_cant(pieces, -editor_track::joint_roll(*tool.track, {tool.path, tool.atend ? editor_track::point_kind::end : editor_track::point_kind::start}), laying_norms(), design_speed(tool.track, nullptr), true);
	return pieces;
}

std::vector<segment_data> editor_mode::extend_preview() const
{
	auto const &tool{m_extend};
	auto const &io{ImGui::GetIO()};
	if (std::vector<double> key{tool.mouse.x, tool.mouse.y, tool.mouse.z, tool.point.x, tool.point.z, io.MousePos.x, io.MousePos.y, tool.snap.position.x, tool.snap.position.z,
	                            static_cast<double>(reinterpret_cast<std::uintptr_t>(tool.track)), static_cast<double>(reinterpret_cast<std::uintptr_t>(tool.snap.track)), static_cast<double>(tool.path),
	                            static_cast<double>(tool.active) + 2.0 * static_cast<double>(tool.atend) + 4.0 * static_cast<double>(io.KeyShift) + 8.0 * static_cast<double>(io.KeyCtrl) + 16.0 * static_cast<double>(io.KeyAlt), m_join_radius, static_cast<double>(m_join_variant),
	                            static_cast<double>(m_track_layout), static_cast<double>(m_history.size())};
	    false == m_extend_memo.fresh(key))
	{
		m_follow_preview = true;
		m_extend_memo.keep(std::move(key), extend_pieces());
		m_follow_preview = false;
	}
	return m_extend_memo.result;
}

TTrack const *editor_mode::speed_track(TTrack const *From, TTrack const *To) const
{
	if (m_lay.own_speed && m_lay.style.velocity > 0.0)
		return nullptr;
	TTrack const *result{nullptr};
	for (auto const *track : {From, To})
		if (track != nullptr && editor_track::velocity(*track) > 0.0 && (result == nullptr || editor_track::velocity(*track) < editor_track::velocity(*result)))
			result = track;
	return result;
}

double editor_mode::design_speed(TTrack const *From, TTrack const *To) const
{
	if (auto const *track{speed_track(From, To)}; track != nullptr)
		return editor_track::velocity(*track);
	return m_lay.style.velocity > 0.0 ? m_lay.style.velocity : 100.0;
}

std::pair<TTrack const *, TTrack const *> editor_mode::laying_ends() const
{
	if (m_extend.active)
	{
		editor_track::snap_target target;
		return {m_extend.track, extend_snap(target) ? target.track : nullptr};
	}
	if (m_lay.active && false == m_lay.points.empty())
		return {m_lay.start.track, m_lay.points.size() == 1 ? m_lay.mouse_snap.track : nullptr};
	return {nullptr, nullptr};
}

std::string editor_mode::design_speed_of(TTrack const *From, TTrack const *To) const
{
	auto const speed{design_speed(From, To)};
	if (auto const *track{speed_track(From, To)}; track != nullptr)
		return format(STR_C("design speed %.0f km/h, that of the track %s"), speed, name_of(*track).c_str());
	return format(STR_C("design speed %.0f km/h, set for the laying"), speed);
}

namespace
{
// 1/m, positive to the left, as the piece runs
double piece_curvature(segment_data const &Piece, double const T)
{
	return bezier{Piece}.plan_curvature(T);
}

// the pieces of a path of a switch from an end of it back into the switch, each with its curvature at its ends as the line runs on beyond
// that end
void add_pieces_back(segment_data const &path, bool const atend, std::vector<std::array<double, 3>> &back)
{
	std::vector<segment_data> pieces{path.pieces.empty() ? std::vector<segment_data>{path} : path.pieces};
	if (atend)
		std::ranges::reverse(pieces);
	for (auto const &piece : pieces)
	{
		std::array const measured{bezier{piece}.plan_length(), atend ? piece_curvature(piece, 1.0) : -piece_curvature(piece, 0.0), atend ? piece_curvature(piece, 0.0) : -piece_curvature(piece, 1.0)};
		back.push_back(measured);
	}
}

// the path of the switch ending at the joint, its pieces from the joint back into the switch, each with its curvature at its ends as
// the line runs on beyond the joint
std::vector<std::array<double, 3>> pieces_back(TTrack const &switched, glm::dvec3 const &joint)
{
	std::vector<std::array<double, 3>> back;
	for (auto const &path : switched.m_paths)
		for (auto const atend : {false, true})
		{
			if (false == back.empty() || glm::distance(path.points[atend ? segment_data::point::end : segment_data::point::start], joint) > 0.05)
				continue;
			add_pieces_back(path, atend, back);
		}
	return back;
}
} // namespace

std::vector<std::string> editor_mode::switch_exit_warnings(TTrack const *From, glm::dvec3 const &Start, TTrack const *To, glm::dvec3 const &End, std::vector<segment_data> const &Pieces) const
{
	TTrack const *switched{nullptr};
	if (From != nullptr && From->eType == tt_Switch)
		switched = From;
	else if (To != nullptr && To->eType == tt_Switch)
		switched = To;
	if (switched == nullptr || Pieces.empty())
		return {};
	auto const &joint{switched == From ? Start : End};
	auto const back{pieces_back(*switched, joint)};
	// the curve the switch ends with, and the straight of a straight frog after it
	double straight{0.0};
	std::optional<double> curvature;
	for (auto const &[length, inner, outer] : back)
	{
		if (std::abs(inner) > 1e-4 || std::abs(outer) > 1e-4)
		{
			curvature = inner;
			break;
		}
		straight += length;
	}
	if (false == curvature.has_value())
		return {};
	// the pieces laid as the line runs on from the switch
	std::vector<std::array<double, 3>> line;
	if (switched == From)
		for (auto const &piece : Pieces)
		{
			std::array const measured{bezier{piece}.plan_length(), piece_curvature(piece, 0.0), piece_curvature(piece, 1.0)};
			line.push_back(measured);
		}
	else
		for (auto piece{Pieces.rbegin()}; piece != Pieces.rend(); ++piece)
		{
			std::array const measured{bezier{*piece}.plan_length(), -piece_curvature(*piece, 1.0), -piece_curvature(*piece, 0.0)};
			line.push_back(measured);
		}
	// no faster than the diverging track of the switch lets
	auto const speed{std::min(design_speed(From, To), editor_track::diverging_speed(1.0 / std::abs(*curvature)))};
	return switch_curve::check_exit(*curvature, straight, line, speed, laying_norms().gauge).warnings;
}

void editor_mode::give_own_speed(std::vector<TTrack *> const &Created) const
{
	if (false == m_lay.own_speed || m_lay.style.velocity <= 0.0)
		return;
	for (auto *track : Created)
		editor_track::velocity(*track, m_lay.style.velocity);
}

std::vector<segment_data> editor_mode::join_pieces(TTrack const *From, editor_track::point_ref const &Frompoint, glm::dvec3 const &Start, glm::dvec2 const &Direction, editor_track::snap_target const &End, double &Length,
                                                   std::string &Error) const
{
	alignment::join_request request;
	request.start.position = Start;
	request.start.direction = Direction;
	request.start.roll = From != nullptr ? -editor_track::joint_roll(*From, Frompoint) : 0.0;
	request.end.position = End.position;
	request.end.direction = plan_of(End.direction);
	request.end.roll = End.track != nullptr ? editor_track::joint_roll(*End.track, End.point) : 0.0;
	request.radius = m_join_radius;
	request.variant = m_join_variant;
	request.speed = design_speed(From, End.track);
	request.kink = m_joints.kink_angle() * 0.5;
	request.shape = m_route.design.shape;
	request.norms = laying_norms();
	auto result{alignment::join(request)};
	if (result.kind != alignment::join_kind::straight && result.kind != alignment::join_kind::arc && glm::length(request.end.direction) > 1e-9)
	{
		auto const grade{(End.position.y - Start.y) / std::max(1.0, plan_distance(Start, End.position))};
		auto const curved = [](TTrack const *Track) { return Track != nullptr && (Track->eType == tt_Normal || Track->eType == tt_Switch); };
		auto const in{curved(From) ? editor_track::ease_out_of(*From, Start, grade, request.speed, request.norms) : editor_track::easing{}};
		auto const out{curved(End.track) ? editor_track::ease_out_of(*End.track, End.position, -grade, request.speed, request.norms) : editor_track::easing{}};
		if (auto eased{eased_join(request, in, out)})
			result = std::move(*eased);
	}
	Length = result.length;
	std::vector<std::string> notes;
	for (auto const &warning : result.warnings)
		if (m_join_radius > 0.0 || std::ranges::find(result.radius_warnings, warning) == result.radius_warnings.end())
			notes.push_back(warning);
	if (result.kind == alignment::join_kind::bezier)
		notes.emplace(notes.begin(), STR_C("No curve fits between the ends, they are joined with a free curve"));
	Error = lines_of(notes);
	m_join_last = result;
	return result.pieces;
}

// a click on a free end, not dragged on: the laying starts there, or the end is picked
void editor_mode::extend_clicked()
{
	m_extend.active = false;
	if (m_lay.active && m_lay.points.empty() && m_extend.origin.track != nullptr)
	{
		m_lay.status.clear();
		m_lay.start = m_extend.origin;
		m_lay.points.push_back(m_extend.origin.position);
	}
	else if (false == m_lay.active && m_extend.origin.track != nullptr && m_extend.origin.track == selected_track())
		m_track_point = m_extend.origin.point;
}

namespace
{
// a track between the two switches of a crossover meets them at the heights they're at
void meet_switches(segment_data &piece, std::array<TTrack const *, 2> const &switches)
{
	for (auto const index : {segment_data::point::start, segment_data::point::end})
		for (auto const *track : switches)
			if (auto const &end{track->m_paths.back().points[segment_data::point::end]}; geometry::plan_distance(piece.points[index], end) < 0.05)
				piece.points[index].y = end.y;
}
} // namespace

// the crossover a switch dragged into another straight makes
void editor_mode::finish_crossover(crossover_plan const &plan)
{
	auto *origin{m_extend.track};
	m_extend.active = false;
	std::vector<std::pair<TTrack *, editor_track::state>> states;
	std::vector<TTrack *> created;
	std::vector<TTrack *> removed;
	if (false == place_switch_on_straight(plan.target, plan.shape, origin, plan.along, plan.direction, plan.side, false, states, created, removed, switch_name_for_new()))
		return;
	auto *placed{*std::ranges::find_if(created, [](TTrack const *Track) { return Track != nullptr && Track->eType == tt_Switch; })};
	std::vector<TTrack *> inserts;
	for (auto piece : plan.inserts)
	{
		if (glm::distance(piece.points[segment_data::point::start], piece.points[segment_data::point::end]) <= 0.01)
			continue;
		meet_switches(piece, {origin, placed});
		if (auto *insert{editor_track::create_path(*origin, piece)})
			inserts.push_back(insert);
	}
	editor_track::commit(inserts);
	created.insert(created.end(), inserts.begin(), inserts.end());
	// kept as a crossover, so it's taken out, slid and followed as one
	record_connection(connection::kind::crossover, {origin, placed}, plan.connection, editor_track::template_of_switch(origin).value_or(plan.shape));
	push_track_snapshot(std::move(states), std::move(created), std::move(removed));
	straight_refresh();
	if (place_switch_drive(*placed))
		join_last_steps();
	advance_switch_name();
}

void editor_mode::finish_extend()
{
	if (auto const &io{ImGui::GetIO()}; glm::length(glm::vec2{io.MousePos.x, io.MousePos.y} - m_extend.pressed) < kDragPixels)
	{
		extend_clicked();
		return;
	}
	std::string reason;
	if (editor_track::branch_link link; plan_branch_link(link, reason))
	{
		finish_branch_link(link);
		return;
	}
	if (false == reason.empty())
		ui()->set_status(reason, true);
	crossover_plan plan;
	editor_track::snap_target target;
	if (false == extend_snap(target) && plan_crossover(plan))
	{
		finish_crossover(plan);
		return;
	}
	auto const pieces{extend_pieces()};
	auto const *style{m_extend.track};
	m_extend.active = false;
	if (pieces.empty() || style == nullptr)
		return;
	// the track laid takes only its heights from the ground: the terrain is shaped under it by the buttons of the terrain model
	m_nmt_state.laying = true;
	std::vector<TTrack *> created;
	for (auto const &piece : pieces)
		created.push_back(editor_track::create_path(*style, piece));
	give_own_speed(created);
	editor_track::commit(created);
	// room for the steps of the fitting as well: a full history dropping the oldest ones meanwhile would move the place kept
	auto const from{history_room(12)};
	push_track_snapshot({}, created);
	first_step_done(first_step::laid);
	if (target.track != nullptr)
		first_step_done(first_step::join);
	if (auto const warnings{switch_exit_warnings(style, pieces.front().points[segment_data::point::start], target.track, target.position, pieces)}; false == warnings.empty())
		ui()->set_status(lines_of(warnings), true);
	m_node = created.back();
	ui()->set_node(m_node);
	nmt_fit_laid(from, created.back()->m_paths.front().points[segment_data::point::end]);
	m_nmt_state.laying = false;
	if (m_lay.active)
	{
		double length{0.0};
		for (auto const &piece : pieces)
			length += bezier{piece}.plan_length();
		lay_told(length, created.size());
	}
	straight_refresh();
}

void editor_mode::extend_add(int const Side)
{
	extend_tool tool;
	if (false == chosen_free_end(tool))
		return;
	auto const length{std::max(0.5, m_extend_length)};
	std::vector<segment_data> pieces;
	if (Side == 0)
	{
		segment_data path;
		path.points[segment_data::point::start] = tool.point;
		path.points[segment_data::point::end] = {tool.point.x + tool.direction.x * length, tool.point.y + tool.grade * length, tool.point.z + tool.direction.y * length};
		pieces.push_back(path);
	}
	else
	{
		auto const radius{std::max(10.0, m_extend_radius)};
		pieces = arc_pieces(tool.point, tool.direction, tool.grade, radius, std::min(length / radius, glm::radians(180.0)), Side);
	}
	std::vector<TTrack *> created;
	for (auto const &piece : pieces)
		created.push_back(editor_track::create_path(*tool.track, piece));
	editor_track::commit(created);
	push_track_snapshot({}, created);
	m_node = created.back();
	ui()->set_node(m_node);
	m_track_point = {};
	straight_refresh();
}

void editor_mode::render_extend_ui()
{
	if (extend_tool tool; false == chosen_free_end(tool))
		return;
	auto const open{ImGui::CollapsingHeader(STR_C("Continue from the free end"))};
	item_tooltip("Adds a piece of track, a straight or a curve, to the free end of the selected track, of the length and the radius set here");
	if (false == open)
		return;
	if (begin_fields("##extendfields", 0.3f))
	{
		field_row("Length (m)##extend");
		ImGui::DragScalar("##extendlength", ImGuiDataType_Double, &m_extend_length, 0.5f, nullptr, nullptr, "%.1f");
		item_tooltip("Length of the next piece, along the curve for the curves; a curve ends at a half circle at most");
		field_row("R (m)##extend");
		ImGui::DragScalar("##extendradius", ImGuiDataType_Double, &m_extend_radius, 5.0f, nullptr, nullptr, "%.0f");
		item_tooltip("Radius of the curves added");
		ImGui::EndTable();
	}
	m_extend_length = std::clamp(m_extend_length, 0.5, 5000.0);
	m_extend_radius = std::clamp(m_extend_radius, 10.0, 100000.0);
	auto const gap{std::round(ImGui::GetFontSize() * 0.3f)};
	auto const width{std::floor((ImGui::GetContentRegionAvail().x - 2.0f * gap) / 3.0f)};
	auto const at = [](ImVec2 const Low, ImVec2 const High, float const X, float const Y) { return ImVec2(Low.x + (High.x - Low.x) * X, Low.y + (High.y - Low.y) * Y); };
	auto const piece = [&](char const *Id, char const *Label, int const Bend) {
		return sketch_tile(Id, Label, false, width, [&at, &Bend](ImDrawList &List, ImVec2 Low, ImVec2 High, ImU32 Line, ImU32) {
			List.AddLine(at(Low, High, 0.0f, 0.5f), at(Low, High, 0.4f, 0.5f), Line, 2.0f);
			List.AddCircleFilled(at(Low, High, 0.4f, 0.5f), 2.5f, IM_COL32(230, 90, 70, 255));
			if (Bend == 0)
				List.AddLine(at(Low, High, 0.4f, 0.5f), at(Low, High, 1.0f, 0.5f), IM_COL32(255, 210, 60, 255), 2.0f);
			else
				List.AddBezierQuadratic(at(Low, High, 0.4f, 0.5f), at(Low, High, 0.75f, 0.5f), at(Low, High, 0.95f, Bend > 0 ? 0.08f : 0.92f), IM_COL32(255, 210, 60, 255), 2.0f);
		});
	};
	if (piece("##extendstraight", STR_C("Straight"), 0))
		extend_add(0);
	item_tooltip("Adds a straight at the free end; the new piece gets selected, so the next click goes on from it");
	ImGui::SameLine(0.0f, gap);
	if (piece("##extendleft", STR_C("Curve left"), 1))
		extend_add(1);
	item_tooltip("Adds a curve to the left at the free end, of the length and the radius above; the new piece gets selected");
	ImGui::SameLine(0.0f, gap);
	if (piece("##extendright", STR_C("Curve right"), -1))
		extend_add(-1);
	item_tooltip("Adds a curve to the right at the free end, of the length and the radius above; the new piece gets selected");
}

int editor_mode::wheel_step(double const Offset, bool const Gesture)
{
	auto const &io{ImGui::GetIO()};
	auto const now{ImGui::GetTime()};
	int const keys{(io.KeyCtrl ? 1 : 0) | (io.KeyShift ? 2 : 0) | (io.KeyAlt ? 4 : 0)};
	auto &wheel{m_wheel};
	if (now - wheel.time > 0.3 || keys != wheel.keys || (wheel.rest != 0.0 && (wheel.rest > 0.0) != (Offset > 0.0)))
	{
		wheel.rest = 0.0;
		wheel.spent = false;
	}
	wheel.time = now;
	wheel.keys = keys;
	wheel.rest += Offset;
	if ((Gesture && wheel.spent) || std::abs(wheel.rest) < 1.0 - 1e-6)
		return 0;
	int const step{wheel.rest > 0.0 ? 1 : -1};
	wheel.rest -= step;
	wheel.spent = true;
	return step;
}

// the wheel over a connection a switch dragged makes: its radius, its kind or whether both its ends move together
void editor_mode::connection_wheel(int const step)
{
	auto const &io{ImGui::GetIO()};
	auto &tool{m_switch};
	// the kind of a connection a switch dragged makes comes from where it's let go
	if (io.KeyShift)
	{
		if (false == tool.recognised)
			tool.connection = (tool.connection + step + connection::kind_count) % connection::kind_count;
	}
	else if (io.KeyCtrl)
	{
		static std::array const radii{0.0, 150.0, 190.0, 250.0, 300.0, 400.0, 500.0, 600.0, 800.0, 1000.0, 1200.0, 1500.0, 2000.0, 3000.0};
		int index{0};
		for (int i = 0; i < static_cast<int>(std::size(radii)); ++i)
			if (radii[i] <= tool.connection_radius + 1e-6)
				index = i;
		tool.connection_radius = radii[std::clamp(index + step, 0, static_cast<int>(std::size(radii)) - 1)];
	}
	else if (false == tool.recognised)
		tool.connection_together = false == tool.connection_together;
}

namespace
{
// the radii the wheel goes through as a track is laid, m
constexpr std::array kWheelRadii{100.0, 150.0, 190.0, 250.0, 300.0, 400.0, 500.0, 600.0, 800.0, 1000.0, 1200.0, 1500.0, 2000.0, 3000.0, 4000.0, 6000.0};

// the radius after the one there is, the way of the step
double next_wheel_radius(double const Current, int const step)
{
	if (step > 0)
	{
		for (auto const radius : kWheelRadii)
			if (radius > Current * 1.001)
				return radius;
		return std::end(kWheelRadii)[-1];
	}
	for (auto radius{std::rbegin(kWheelRadii)}; radius != std::rend(kWheelRadii); ++radius)
		if (*radius < Current * 0.999)
			return *radius;
	return kWheelRadii[0];
}
} // namespace

// the design speed of the laying a step on
void editor_mode::speed_wheel(int const step)
{
	static std::array const speeds{20.0, 30.0, 40.0, 50.0, 60.0, 70.0, 80.0, 90.0, 100.0, 120.0, 140.0, 160.0, 200.0, 250.0};
	auto const [from, to]{laying_ends()};
	auto const current{design_speed(from, to)};
	int index{0};
	for (int i = 0; i < static_cast<int>(std::size(speeds)); ++i)
		if (speeds[i] <= current + 1e-6)
			index = i;
	if (step < 0 && speeds[index] < current - 1e-6)
		++index;
	m_lay.style.velocity = speeds[std::clamp(index + step, 0, static_cast<int>(std::size(speeds)) - 1)];
	m_lay.own_speed = true;
}

// the radius of the curve laid, or of the join, a step on; past the largest one the join finds its radius itself again
void editor_mode::radius_wheel(int const step, bool const joined)
{
	if (false == joined)
		m_lay.radius = next_wheel_radius(m_lay.radius, step);
	else if (m_join_radius <= 0.0)
		m_join_radius = next_wheel_radius(m_join_last.radius > 0.0 ? m_join_last.radius : 500.0, step);
	else if (step > 0 && m_join_radius >= std::end(kWheelRadii)[-1])
		m_join_radius = 0.0;
	else
		m_join_radius = next_wheel_radius(m_join_radius, step);
}

bool editor_mode::track_wheel(double const Offset)
{
	auto const &io{ImGui::GetIO()};
	if (m_switch.placing && m_switch.connection >= 0 && Offset != 0.0 && (io.KeyCtrl || io.KeyShift || io.KeyAlt))
	{
		if (int const step{wheel_step(Offset, false == io.KeyCtrl)}; step != 0)
			connection_wheel(step);
		return true;
	}
	if ((false == io.KeyCtrl && false == io.KeyShift) || Offset == 0.0)
		return false;
	if (bool const laying{m_lay.active && false == m_lay.points.empty()}; false == m_extend.active && false == laying)
		return false;
	int const step{wheel_step(Offset, false == io.KeyCtrl)};
	if (step == 0)
		return true;
	editor_track::snap_target target;
	bool const joined{m_extend.active ? extend_snap(target) : m_lay.mouse_snap.track != nullptr && m_lay.start.track != nullptr};
	first_step_done(io.KeyCtrl ? first_step::wheel : first_step::shape);
	if (io.KeyCtrl && io.KeyShift)
		speed_wheel(step);
	else if (io.KeyCtrl)
		radius_wheel(step, joined);
	else if (joined)
		m_join_variant += step;
	return true;
}

// the track from the free end the laying started at, or from a point, straight to a free end
std::vector<segment_data> editor_mode::lay_to_free_end(std::vector<glm::dvec3> const &Points, editor_track::snap_target const &End, double &Length, std::string &Error) const
{
	auto const &tool{m_lay};
	auto const unknown{std::numeric_limits<double>::quiet_NaN()};
	// two free ends: the curve between them is the one the join finds
	if (tool.start.track != nullptr)
	{
		auto const leaving{-plan_of(tool.start.direction)};
		if (glm::length(leaving) < 1e-6)
		{
			Error = STR_C("Two points lie on one another");
			return {};
		}
		return join_pieces(tool.start.track, tool.start.point, Points[0], glm::normalize(leaving), End, Length, Error);
	}
	// from a point to a free end: the shape of the layout laid back from the end
	m_join_last = {};
	std::vector<segment_data> pieces;
	if (glm::length(plan_of(End.direction)) > 1e-6)
	{
		auto const eased{eased_layout(End.track, End.position, glm::normalize(-plan_of(End.direction)), Points[0], tool.radius)};
		auto const laid{eased.has_value() && false == eased->pieces.empty()};
		auto const back{laid ? eased->pieces : editor_track::layout_pieces(m_track_layout, End.position, glm::normalize(-plan_of(End.direction)), -grade_of(End.direction), Points[0], tool.radius)};
		for (auto piece{back.rbegin()}; piece != back.rend(); ++piece)
			pieces.push_back(reversed(*piece));
		Error = laid ? narrowed(m_track_layout, tool.radius, eased->radius) : narrowed(pieces, m_track_layout, tool.radius);
		follow_ground(pieces, Points[0].y, unknown, End.position.y, grade_of(End.direction), End.track);
	}
	for (auto const &piece : pieces)
		Length += bezier{piece}.plan_length();
	if (pieces.empty())
		Error = STR_C("The track can't be laid through these points");
	lead_cant(pieces, editor_track::joint_roll(*End.track, End.point), laying_norms(), design_speed(End.track, nullptr), false);
	return pieces;
}

namespace
{
// out of the curve of a plain track a line which doesn't go on with it begins by a transition; at the end of the diverging track of a
// switch it goes on with the curve of the switch or begins with a straight right there, as lay_line decided, never eased
editor_track::easing ease_at(editor_track::snap_target const &Joint, alignment::result const &shape, alignment::design const &design, double const grade, double const Chainage, double const Sign)
{
	if (Joint.track == nullptr || Joint.track->eType != tt_Normal)
		return editor_track::easing{};
	auto result{editor_track::ease_out_of(*Joint.track, Joint.position, grade * Sign, design.speed, design.norms)};
	if (auto const own{Sign * curvature_at(shape, Chainage)}; std::abs(own - result.curvature) <= 0.05 * std::abs(result.curvature))
		result.pieces.clear();
	return result;
}

// the design with its ends where the transitions out of the curves of the adjoining tracks end
alignment::design eased_ends(alignment::design const &design, alignment::result const &shape, editor_track::easing const &in, editor_track::easing const &out, editor_track::snap_target const &End)
{
	auto easeddesign{design};
	// an end moved out of the curve of the adjoining track is on a straight
	if (false == in.pieces.empty())
	{
		easeddesign.start = in.end;
		easeddesign.start_direction = in.direction;
		easeddesign.start_curved = false;
		easeddesign.start_radius = 0.0;
		easeddesign.start_turn = 0;
	}
	if (false == out.pieces.empty())
	{
		easeddesign.end = out.end;
		easeddesign.end_direction = -out.direction;
		easeddesign.end_curved = false;
		easeddesign.end_radius = 0.0;
		easeddesign.end_turn = 0;
	}
	// a straight with no bend, clicked on from the end the way it went: after the transition it runs on the way the transition leaves,
	// as far as the point clicked
	if (false == in.pieces.empty() && out.pieces.empty() && End.track == nullptr && easeddesign.vertices.empty())
	{
		auto const along{glm::normalize(in.direction)};
		auto const distance{glm::dot(plan_of(easeddesign.end - in.end), along)};
		easeddesign.end = {in.end.x + along.x * distance, easeddesign.end.y, in.end.z + along.y * distance};
		easeddesign.end_direction = along;
	}
	// the bends stay where they are, measured from the ends moved
	if (easeddesign.vertices.size() >= 2 && shape.vertices.size() == easeddesign.vertices.size())
	{
		easeddesign.vertices.front().offset = std::max(0.1, glm::dot(shape.vertices.front() - plan_of(easeddesign.start), glm::normalize(easeddesign.start_direction)));
		easeddesign.vertices.back().offset = std::max(0.1, glm::dot(plan_of(easeddesign.end) - shape.vertices.back(), glm::normalize(easeddesign.end_direction)));
		if (alignment::halves_of_turn(easeddesign))
			alignment::settle_turn(easeddesign);
	}
	return easeddesign;
}
} // namespace

// the paths a line is cut into
std::size_t editor_mode::lay_piece_count(alignment::result const &Shape, alignment::design const &Design) const
{
	return std::max(alignment::minimum_pieces(Shape, Design), static_cast<std::size_t>(std::ceil(Shape.length / std::max(5.0, m_lay.piece_length))));
}

// the line between the transitions out of the curves of the adjoining tracks, the plan then the one of that line; none where there's
// no room for them, nothing at all where the line is too long to be laid
std::optional<std::vector<segment_data>> editor_mode::lay_between_eases(lay_line_plan &plan, editor_track::snap_target const &End, editor_track::easing const &in, editor_track::easing const &out, double &Length, std::string &Error) const
{
	std::vector<segment_data> pieces;
	auto easeddesign{eased_ends(plan.design, plan.shape, in, out, End)};
	if (auto const easedshape{alignment::ease_corners(easeddesign, plan.corners, {}, bends_fit())}; easedshape.valid)
	{
		Length = editor_track::eased_length(in, easedshape.length, out);
		Error = lines_of(easedshape.warnings);
		auto const middle{alignment::pieces(easedshape, easeddesign, lay_piece_count(easedshape, easeddesign))};
		if (middle.empty())
		{
			Error = alignment::refusal(Length, m_lay.piece_length);
			return std::nullopt;
		}
		pieces = editor_track::eased_pieces(in, middle, out);
		plan.design = easeddesign;
		plan.shape = easedshape;
	}
	else
		Error = STR("The curvature changes abruptly where the track joins, there's no room for a transition curve") + (easedshape.errors.empty() ? std::string{} : ": " + easedshape.errors.front());
	return pieces;
}

// the heights: fitted to the ground, or from point to point through the points clicked; the cant led on from the tracks joined
void editor_mode::lay_line_heights(std::vector<segment_data> &pieces, std::vector<glm::dvec3> const &Points, editor_track::snap_target const &End, lay_line_plan const &plan) const
{
	auto const &tool{m_lay};
	auto const &design{plan.design};
	auto const unknown{std::numeric_limits<double>::quiet_NaN()};
	TTrack const *style{tool.copy_selected ? selected_track() : nullptr};
	if (tool.start.track != nullptr)
		style = tool.start.track;
	else if (End.track != nullptr)
		style = End.track;
	auto const grade0{tool.start.track != nullptr ? -grade_of(tool.start.direction) : unknown};
	auto const grade1{End.track != nullptr ? grade_of(End.direction) : unknown};
	if (lay_heights_now() == editorSettings::lay_heights::fitted)
		follow_ground(pieces, Points.front().y, grade0, Points.back().y, grade1, style);
	else
		ground_follow::follow_points(pieces, plan.knots, {Points.front().y, grade0, Points.back().y, grade1});
	if (tool.start.track != nullptr)
		lead_cant(pieces, -editor_track::joint_roll(*tool.start.track, tool.start.point), design.norms, design.speed, true);
	if (End.track != nullptr)
		lead_cant(pieces, editor_track::joint_roll(*End.track, End.point), design.norms, design.speed, false);
}

std::vector<segment_data> editor_mode::lay_pieces(std::vector<glm::dvec3> const &Points, std::vector<lay_mode> const &Modes, editor_track::snap_target const &End, double &Length, std::string &Error,
                                                  lay_line_plan *Plan) const
{
	auto const &tool{m_lay};
	Length = 0.0;
	m_eased_last.reset();
	if (Points.size() < 2)
		return {};
	// traced on the photo, a point and a free end make a line ending at the end; from one free end to another the join lays the curve
	if (Points.size() == 2 && End.track != nullptr && (tool.start.track != nullptr || false == all_traced(Modes)))
		return lay_to_free_end(Points, End, Length, Error);
	m_join_last = {};
	lay_line_plan plan;
	if (false == lay_line(Points, Modes, End, plan, Error))
		return {};
	auto const &design{plan.design};
	auto const &shape{plan.shape};
	Error = lines_of(shape.warnings);
	std::vector<segment_data> pieces;
	// the curvature of the track laid has to go on from the one of the plain track it joins, a jump gets a transition curve between them
	auto const grade{(Points.back().y - Points.front().y) / std::max(1.0, plan_distance(Points.front(), Points.back()))};
	auto const in{ease_at(tool.start, shape, design, grade, 0.0, 1.0)};
	auto const out{ease_at(End, shape, design, grade, shape.length, -1.0)};
	if ((false == in.pieces.empty() || false == out.pieces.empty()) && editor_track::eases_room(in, out, Points.front(), design.start_direction, Points.back(), design.end_direction))
	{
		auto eased{lay_between_eases(plan, End, in, out, Length, Error)};
		if (false == eased.has_value())
			return {};
		pieces = std::move(*eased);
	}
	if (pieces.empty())
	{
		Length = shape.length;
		pieces = alignment::pieces(shape, design, lay_piece_count(shape, design));
		if (pieces.empty())
		{
			Error = alignment::refusal(Length, m_lay.piece_length);
			return {};
		}
		// a line lay_line begins at the end of the transition out of the curve of the free end keeps the transition before it
		auto const after = [](editor_track::easing const &Easing, glm::dvec3 const &Joint, glm::dvec3 const &Own) { return false == Easing.pieces.empty() && plan_distance(Joint, Own) > 0.01; };
		auto const &before{after(in, Points.front(), design.start) ? in : editor_track::easing{}};
		auto const &beyond{after(out, Points.back(), design.end) ? out : editor_track::easing{}};
		Length = editor_track::eased_length(before, Length, beyond);
		pieces = editor_track::eased_pieces(before, pieces, beyond);
	}
	lay_line_heights(pieces, Points, End, plan);
	if (Plan != nullptr)
		*Plan = std::move(plan);
	return pieces;
}

bool editor_mode::traced_from(std::vector<glm::dvec3> const &Points, std::vector<lay_mode> const &Modes, bool const AtEnd)
{
	if (Points.size() < (AtEnd ? 3u : 2u))
		return false;
	auto const index{AtEnd ? Points.size() - 2 : std::size_t{1}};
	return index < Modes.size() && Modes[index] == lay_mode::curve;
}

namespace
{
// a point in the plan at a height
glm::dvec3 lifted(glm::dvec2 const &Point, double const Height)
{
	return glm::dvec3{Point.x, Height, Point.y};
}

// the straights meet where the two lines cross, ahead of both points
bool lines_meet(glm::dvec2 const &From, glm::dvec2 const &Along, glm::dvec2 const &To, glm::dvec2 const &Arriving, glm::dvec2 &Point)
{
	double t;
	if (double u; false == geometry::lines_cross(From, Along, To, Arriving, t, u) || t <= 0.0 || u <= 0.0)
		return false;
	Point = From + Along * t;
	return true;
}

// whether the free end is one of a switch
bool at_switch(editor_track::snap_target const &Joint)
{
	return Joint.track != nullptr && Joint.track->eType == tt_Switch;
}

// how far along the line laid its curves reach
double curves_reach(alignment::result const &Laid)
{
	double reach{0.0};
	for (auto const &element : Laid.elements)
		if (element.kind != alignment::element_kind::straight)
			reach = std::max(reach, element.chainage + element.length);
	return reach;
}

// the radius the last curve ends with
double end_radius(alignment::vertex const &Vertex)
{
	return std::max(10.0, Vertex.arcs.empty() ? Vertex.radius : Vertex.arcs.back().radius);
}

// whether the curves fitted leave a straight at the start of the line, a few metres long at least
bool starts_straight(alignment::design const &straight, alignment::trace_stretch const &Fit)
{
	constexpr double kStraightFirst{5.0};
	if (Fit.vertices.empty())
		return true;
	auto trial{straight};
	trial.vertices = Fit.vertices;
	trial.norms.checked = false;
	auto const laid{alignment::compute(trial)};
	return laid.valid && false == laid.elements.empty() && laid.elements.front().kind == alignment::element_kind::straight && laid.elements.front().length >= kStraightFirst;
}
} // namespace

// a line laid through the points clicked as it's worked out, from its start on: what lay_line works with
struct editor_mode::line_layout
{
	struct bend
	{
		glm::dvec3 position{0.0};
		alignment::vertex vertex;
		bool corner{true};
	};

	line_layout(editor_mode const &Editor, std::vector<glm::dvec3> const &Through, std::vector<lay_mode> const &Kinds, editor_track::snap_target const &Finish, lay_line_plan &Line, std::string &Problem);
	// false where the line can't be laid, Error telling why; from_straight: it may be with its ends on a straight, not on the curves there
	bool lay();
	lay_mode mode_of(std::size_t const Index) const;
	bool apart(glm::dvec2 const &Direction) const;
	glm::dvec3 onto(glm::dvec3 const &Point) const;
	void straight_bend(glm::dvec3 Point);
	bool follow_points();
	bool follow_start_curve();
	bool find_end();
	bool set_ends();
	bool lay_shape();
	void set_knots();

	editor_mode const &editor;
	std::vector<glm::dvec3> const &Points;
	std::vector<lay_mode> const &Modes;
	editor_track::snap_target const &End;
	lay_line_plan &Plan;
	std::string &Error;
	lay_tool const &tool;
	alignment::design &design;
	bool joined{false};
	// the points between the start and the end: a free end reached is the last point
	std::size_t inner{0};
	// the end of the transition out of the curve of the free end, the start of the line where a curve traced next to it is laid from a
	// straight there; the same at the end
	std::optional<std::pair<glm::dvec3, glm::dvec2>> easedstart;
	std::optional<std::pair<glm::dvec3, glm::dvec2>> easedend;
	// the straight the line goes on along: a point of it and, where it's fixed, its direction
	glm::dvec3 anchor{0.0};
	std::optional<glm::dvec2> along;
	std::optional<glm::dvec2> startdirection;
	std::vector<bend> bends;
	// the end of the line and the way it comes into it
	glm::dvec3 end{0.0};
	glm::dvec2 ending{0.0};
	bool from_straight{false};
};

// a stretch of the points clicked in the mode of the curve, from First up to Last, as a curve is fitted to it
struct editor_mode::line_curve
{
	using bend = line_layout::bend;

	line_curve(line_layout &Line, std::size_t const First, std::size_t const Last, bool const Reaching, bool const Fromend);
	// the curve fitted and its bends added to the line; false as line_layout::lay
	bool lay();
	bool enter();
	bool leave();
	void set_base();
	void leave_start_curve();
	void leave_end_curve();
	bool goes_on(glm::dvec2 const &Heading) const;
	editor_track::easing easing(editor_track::snap_target const &Joint) const;
	std::optional<alignment::trace_stretch> fit_to(glm::dvec2 const &Leaving, bool const Meanwhile, bool &Exact) const;
	void fit_going_on();
	void fit_into_end();
	void fit_curve();
	std::optional<double> short_of(alignment::trace_stretch const &Fit, glm::dvec2 const &Leaving) const;
	std::optional<alignment::trace_stretch> fitted_heading(glm::dvec2 const &Heading);
	glm::dvec2 closest_heading(alignment::trace_stretch &fit, glm::dvec2 const &chorded, double const step);
	bool runs_through_last(alignment::trace_stretch const &fit, glm::dvec2 const &heading, glm::dvec2 const &chord) const;
	std::optional<std::pair<alignment::trace_stretch, glm::dvec2>> clicked_straight();
	void reach_last_point();
	void turn_to_last_point(double const first, double const turn, double const ending);
	bool add_bends();

	line_layout &line;
	editor_mode const &editor{line.editor};
	std::vector<glm::dvec3> const &Points{line.Points};
	editor_track::snap_target const &End{line.End};
	std::string &Error{line.Error};
	lay_tool const &tool{line.tool};
	alignment::design &design{line.design};
	std::vector<bend> &bends{line.bends};
	glm::dvec3 const &anchor{line.anchor};
	std::optional<glm::dvec2> const &along{line.along};
	std::size_t last;
	bool reaching;
	// the stretch right from the free end the line starts at, and whether the curve of the end goes on into it: where it turns its way
	bool fromend;
	bool headed; // a point clicked after it in the mode of the straights
	lay_trace trace;
	std::vector<glm::dvec2> traced;
	// the straight the curve comes from: the one of the free end or of the curve before, else the one through the last two
	// points clicked before the curve, the last of them then no bend
	glm::dvec3 entry{0.0};
	glm::dvec2 entering{0.0};
	// how far back the curve may begin before the point it comes from: up to the bend or the start before it, half the way back
	// to a curve traced before, nothing before a free end
	double behind{0.0};
	// the first point clicked, with no heading of its own: the curve fitted may start out of it any way
	bool loose{false};
	glm::dvec3 exit{0.0};
	glm::dvec2 leaving{0.0};
	alignment::design base;
	std::vector<glm::dvec2> fitted_points;
	bool exact{true};
	std::optional<alignment::trace_stretch> fitted;
	std::optional<alignment::trace_stretch> going;
	std::optional<alignment::trace_stretch> into;
	// a fit of the straight clicked after the curve is still on the thread
	bool straight_waiting{false};
};

editor_mode::line_curve::line_curve(line_layout &Line, std::size_t const First, std::size_t const Last, bool const Reaching, bool const Fromend)
    : line{Line}, last{Last}, reaching{Reaching}, fromend{Fromend}, headed{false == Reaching && Last < Line.inner}
{
	for (auto k{First}; k < last; ++k)
	{
		trace.points.push_back(Points[k]);
		traced.push_back(plan_of(Points[k]));
	}
}

bool editor_mode::line_curve::goes_on(glm::dvec2 const &Heading) const
{
	return fromend && design.start_curved && cross(*along, Heading) * design.start_turn > 1e-9;
}

editor_track::easing editor_mode::line_curve::easing(editor_track::snap_target const &Joint) const
{
	return at_switch(Joint) ? editor_track::easing{} : editor_track::ease_out_of(*Joint.track, Joint.position, 0.0, design.speed, design.norms);
}

// the point and the way the curve comes from
bool editor_mode::line_curve::enter()
{
	entry = anchor;
	if (along.has_value())
	{
		entering = *along;
		if (false == bends.empty())
			behind = 0.5 * plan_distance(entry, bends.back().position);
	}
	else if (false == bends.empty() && bends.back().corner)
	{
		entry = bends.back().position;
		bends.pop_back();
		auto const before{bends.empty() ? Points.front() : bends.back().position};
		entering = plan_of(entry - before);
		behind = plan_distance(entry, before) * (bends.empty() || bends.back().corner ? 1.0 : 0.5);
	}
	else
	{
		loose = bends.empty();
		entering = loose ? heading_at_start(plan_of(anchor), traced) : traced.front() - plan_of(anchor);
	}
	if (false == line.apart(entering))
		return false;
	entering = glm::normalize(entering);
	return true;
}

// where the curve ends: at the free end the line finishes at, else at the last point clicked, heading as the circle through the last
// three points does there; a point clicked after it in the mode of the straights, the curve heads for it there, the straight
// to it as clicked
bool editor_mode::line_curve::leave()
{
	exit = trace.points.back();
	if (reaching)
	{
		exit = End.position;
		leaving = glm::normalize(plan_of(End.direction));
	}
	else if (headed)
	{
		leaving = plan_of(Points[last]) - plan_of(exit);
		if (false == line.apart(leaving))
			return false;
		leaving = glm::normalize(leaving);
	}
	else
	{
		std::vector chain{plan_of(entry)};
		chain.insert(chain.end(), traced.begin(), traced.end());
		leaving = heading_at_end(chain);
		if (false == line.apart(leaving))
			return false;
		leaving = glm::normalize(leaving);
	}
	return true;
}

// the design the curve is fitted by: between the point it comes from and the one it ends at, or its ends out of the curves there
void editor_mode::line_curve::set_base()
{
	base = design;
	base.start = entry;
	base.start_direction = entering;
	base.end = exit;
	base.end_direction = leaving;
	// the curve may begin before the point the straight was clicked at; it ends where the last point is
	base.start_reserve = behind;
	base.end_reserve = 0.0;
	// the curve of the free end it starts at goes on into it where it turns its way, as the one of the free end it finishes at;
	// otherwise it begins, or ends, from a straight there: right at a switch, out of the curve of a plain track by a transition
	fitted_points = traced;
	base.start_curved = goes_on(leaving);
	if (fromend && design.start_curved && false == base.start_curved)
		leave_start_curve();
	base.end_curved = reaching && design.end_curved && cross(entering, leaving) * design.end_turn > 1e-9;
	if (reaching && design.end_curved && false == base.end_curved)
		leave_end_curve();
}

void editor_mode::line_curve::leave_start_curve()
{
	design.start_curved = false;
	if (auto const in{easing(tool.start)}; false == in.pieces.empty())
	{
		base.start = in.end;
		base.start_direction = in.direction;
		line.easedstart = std::make_pair(in.end, in.direction);
		std::erase_if(fitted_points, [this, &in](glm::dvec2 const &Point) { return glm::distance(Point, plan_of(entry)) <= in.length; });
	}
}

void editor_mode::line_curve::leave_end_curve()
{
	design.end_curved = false;
	if (auto const out{easing(End)}; false == out.pieces.empty())
	{
		base.end = out.end;
		base.end_direction = -out.direction;
		line.easedend = std::make_pair(out.end, -out.direction);
		std::erase_if(fitted_points, [this, &out](glm::dvec2 const &Point) { return glm::distance(Point, plan_of(exit)) <= out.length; });
	}
}

// the curve fitted leaving that way
std::optional<alignment::trace_stretch> editor_mode::line_curve::fit_to(glm::dvec2 const &Leaving, bool const Meanwhile, bool &Exact) const
{
	auto trial{base};
	trial.end_direction = Leaving;
	return fitted_points.empty() ? std::optional<alignment::trace_stretch>{alignment::trace_stretch{}} : editor.traced_stretch(trial, fitted_points, tool.radii, tool.straights_between, Meanwhile, &Exact);
}

// a curve going on from the curve of the free end the line starts at: fitted as its curvature runs from that of the end to the
// last point, where it ends on the straight it comes out to; between the straights only where no such curve follows the points
void editor_mode::line_curve::fit_going_on()
{
	// about a half circle or more: the curve goes on from a straight, and leaves the last point the way it comes to it
	auto const wide{false == reaching && false == headed && alignment::turns_wide(base, fitted_points)};
	// one drawn from a point on the ground may begin a little before it, for its transition: the curve goes through the point then
	if (wide && loose)
	{
		constexpr double kBefore{100.0};
		design.start_reserve = kBefore;
		base.start_reserve = kBefore;
	}
	if (wide && base.start_curved)
	{
		base.start_curved = false;
		leave_start_curve();
	}
	if ((base.start_curved || wide) && false == reaching && false == headed && false == fitted_points.empty())
		if (auto const follows{editor.traced_stretch(base, fitted_points, tool.radii, tool.straights_between, true, &exact, true)}; follows.has_value() && follows->valid)
			going = follows;
	// from a switch the curve goes on at its radius; where that doesn't keep to the points, m, and they show a straight right at the
	// switch, as the switch goes on with one, the curve fitted from it beginning a few metres on at least, not a curve of another
	// radius right there, and keeping to them much closer, that one
	constexpr double kGoingClose{0.08};
	constexpr double kGoingWithin{0.3};
	if (going.has_value() && base.start_curved && base.start_held && (going->rms > kGoingClose || going->worst > kGoingWithin))
	{
		auto straight{base};
		straight.start_curved = false;
		if (auto const other{editor.traced_stretch(straight, fitted_points, tool.radii, tool.straights_between, true)}; other.has_value() && other->valid && other->rms < 0.75 * going->rms && starts_straight(straight, *other))
		{
			// the jump of the curvature there the switch has as it has one at its start: nothing to warn of
			going.reset();
			base.start_curved = false;
			design.start_curved = false;
			design.start_radius = 0.0;
			design.start_turn = 0;
		}
	}
}

// the same into the curve of the free end the line finishes at, from the first point clicked: fitted from that end back, the
// line starting from the first point on the straight the curve comes out of
void editor_mode::line_curve::fit_into_end()
{
	if (false == going.has_value() && reaching && base.end_curved && loose && false == fitted_points.empty())
	{
		auto back{base};
		back.start = base.end;
		back.start_direction = -leaving;
		back.start_curved = true;
		back.start_held = base.end_held;
		back.start_radius = base.end_radius;
		back.start_turn = -base.end_turn;
		back.start_cant = base.end_cant;
		back.end = entry;
		back.end_direction = -entering;
		back.end_curved = false;
		back.end_held = false;
		back.end_reserve = 0.0;
		back.start_reserve = back.end_reserve;
		std::vector<glm::dvec2> points{fitted_points.rbegin(), fitted_points.rend()};
		points.push_back(plan_of(entry));
		if (auto const fit{editor.traced_stretch(back, points, tool.radii, tool.straights_between, true, &exact, true)}; fit.has_value() && fit->valid && false == fit->vertices.empty())
			into = turned_round(*fit);
	}
}

void editor_mode::line_curve::fit_curve()
{
	fit_going_on();
	fit_into_end();
	if (going.has_value())
	{
		fitted = going;
		leaving = going->leaving;
		base.end_direction = leaving;
		// the arc of a switch going on ends abreast of the last point
		exit = lifted(going->ending, exit.y);
	}
	else if (into.has_value())
	{
		fitted = into;
		entering = into->leaving;
		base.start_direction = entering;
	}
	else
		fitted = fit_to(leaving, true, exact);
}

// how much of the line laid by the curves fitted is left after them, the straight they end with
std::optional<double> editor_mode::line_curve::short_of(alignment::trace_stretch const &Fit, glm::dvec2 const &Leaving) const
{
	if (false == Fit.valid)
		return std::nullopt;
	auto trial{base};
	trial.end_direction = Leaving;
	trial.vertices = Fit.vertices;
	trial.norms.checked = false;
	auto const laid{alignment::compute(trial)};
	if (false == laid.valid)
		return std::nullopt;
	return laid.length - curves_reach(laid);
}

std::optional<alignment::trace_stretch> editor_mode::line_curve::fitted_heading(glm::dvec2 const &Heading)
{
	bool again{true};
	auto const fit{fit_to(Heading, false, again)};
	if (false == fit.has_value())
		straight_waiting = true;
	if (false == fit.has_value() || false == fit->valid || fit->vertices.empty())
		return std::nullopt;
	return fit;
}

// the heading of two points clicked a little off is a little off too: turned a bit either way, and to where the closeness
// to all the points says the bottom is, the heading the curve keeps closest to them with. A few fits more, done on the
// thread from frame to frame while the cursor moves
glm::dvec2 editor_mode::line_curve::closest_heading(alignment::trace_stretch &fit, glm::dvec2 const &chorded, double const step)
{
	auto const rotated = [&chorded](double const Angle) { return geometry::turned(chorded, Angle); };
	// none for points clicked as closely as this: their heading is good as it is
	constexpr double kClose{0.05};
	auto const minus{fit.rms > kClose ? fitted_heading(rotated(-step)) : std::nullopt};
	auto const plus{fit.rms > kClose ? fitted_heading(rotated(step)) : std::nullopt};
	if (false == minus.has_value() || false == plus.has_value())
		return chorded;
	auto const centre{fit.rms};
	auto angle{0.0};
	if (minus->rms < fit.rms)
	{
		fit = *minus;
		angle = -step;
	}
	if (plus->rms < fit.rms)
	{
		fit = *plus;
		angle = step;
	}
	if (auto const bend{minus->rms - 2.0 * centre + plus->rms}; bend > 1e-12)
	{
		auto const bottom{std::clamp(0.5 * step * (minus->rms - plus->rms) / bend, -2.0 * step, 2.0 * step)};
		if (auto const there{fitted_heading(rotated(bottom))}; there.has_value() && there->rms < fit.rms)
		{
			fit = *there;
			angle = bottom;
		}
	}
	return rotated(angle);
}

// whether the straight after the curves fitted goes through the last two points, or through the last one, the points before it showing
// a line much flatter than the end of the curve
bool editor_mode::line_curve::runs_through_last(alignment::trace_stretch const &fit, glm::dvec2 const &heading, glm::dvec2 const &chord) const
{
	constexpr double kFlatter{4.0};
	auto const count{fitted_points.size()};
	auto trial{base};
	trial.end_direction = heading;
	trial.vertices = fit.vertices;
	trial.norms.checked = false;
	auto const laid{alignment::compute(trial)};
	if (false == laid.valid)
		return false;
	auto const reach{curves_reach(laid)};
	auto const projections{alignment::project(laid, {fitted_points[count - 2], fitted_points[count - 1]})};
	if (projections.size() < 2 || projections[1].chainage < reach)
		return false;
	if (projections[0].chainage < reach)
	{
		// the circle through the last three points
		auto const before{fitted_points[count - 2] - fitted_points[count - 3]};
		auto const turnCross{std::abs(cross(before, chord))};
		auto const circle{turnCross > 1e-12 ? glm::length(before) * glm::length(chord) * glm::length(before + chord) / (2.0 * turnCross) : std::numeric_limits<double>::max()};
		if (circle < kFlatter * end_radius(fit.vertices.back()))
			return false;
	}
	return true;
}

// the last two points clicked on the straight after the curve, as the mode asks for: the straight goes through them, the curve
// fitted with their heading ending before them; before the last one alone, where the last three points show a line much
// flatter than the end of the curve. Only points showing the curve going on draw it on to the last one
std::optional<std::pair<alignment::trace_stretch, glm::dvec2>> editor_mode::line_curve::clicked_straight()
{
	auto const count{fitted_points.size()};
	if (count < 4)
		return std::nullopt;
	auto const chord{fitted_points[count - 1] - fitted_points[count - 2]};
	if (glm::length(chord) < 1e-6)
		return std::nullopt;
	auto const chorded{glm::normalize(chord)};
	auto const step{std::clamp(0.5 / glm::length(chord), 0.002, 0.03)};
	auto fit{fitted_heading(chorded)};
	if (false == fit.has_value())
	{
		// the two turned either way asked for with it, the thread fitting them one after another, not a frame after
		if (straight_waiting && tool.whole)
		{
			fitted_heading(geometry::turned(chorded, -step));
			fitted_heading(geometry::turned(chorded, step));
		}
		return std::nullopt;
	}
	auto const heading{closest_heading(*fit, chorded, step)};
	if (false == runs_through_last(*fit, heading, chord))
		return std::nullopt;
	return std::make_pair(*fit, heading);
}

// the curve ends at the last point: where the one fitted ends short of it, the straight after it going on to the point, the line
// leaves the point turning more, by bisection where it turns too much for a curve to reach the point. A few fits more, done on
// the thread from frame to frame while the cursor moves
void editor_mode::line_curve::reach_last_point()
{
	auto const turn{cross(entering, leaving) >= 0.0 ? 1.0 : -1.0};
	auto const ending{end_radius(fitted->vertices.back())};
	auto const first{short_of(*fitted, leaving)};
	auto const straight{first.has_value() && *first > 0.5 ? clicked_straight() : std::nullopt};
	if (straight.has_value())
	{
		fitted = straight->first;
		leaving = straight->second;
		base.end_direction = leaving;
	}
	else if (straight_waiting && tool.whole)
	{
		// the line waits for the straight: no more turns asked for meanwhile, the thread fitting them before it
	}
	else if (first.has_value() && *first > 0.5)
		turn_to_last_point(*first, turn, ending);
}

// the way out of the curve turned on by as much as it takes to end at the last point, first m short of it
void editor_mode::line_curve::turn_to_last_point(double const first, double const turn, double const ending)
{
	auto const turned = [this, turn](double const Angle) { return geometry::turned(leaving, turn * Angle); };
	auto low{0.0};
	auto lowshort{first};
	std::optional<double> high;
	auto best{fitted};
	auto bestangle{0.0};
	// by 15 degrees at most: more is no longer the heading the points show
	constexpr double kMost{0.26};
	auto angle{std::min(kMost, lowshort / ending)};
	// the turn the line before was given first: the cursor has moved on a little since, it's near enough most often
	if (tool.whole && editor.m_turned_last > 0.0)
		angle = std::min(kMost, editor.m_turned_last);
	auto waited{false};
	auto done{false};
	int tries{0};
	while (false == done && tries < 8)
	{
		++tries;
		bool again{true};
		auto const trial{fit_to(turned(angle), false, again)};
		if (false == trial.has_value())
		{
			waited = true;
			break;
		}
		if (auto const left{short_of(*trial, turned(angle))}; left.has_value() && *left >= 0.0)
		{
			low = angle;
			lowshort = *left;
			best = trial;
			bestangle = angle;
			done = lowshort <= 0.5;
		}
		else
			high = angle;
		done = done || (false == high.has_value() && low >= kMost);
		if (false == done)
			angle = high.has_value() ? 0.5 * (low + *high) : std::min(kMost, low + lowshort / ending);
	}
	if (false == waited)
		editor.m_turned_last = bestangle;
	fitted = best;
	leaving = turned(bestangle);
	base.end_direction = leaving;
}

// the bends of the curves fitted put into the line, which goes on from where they end
bool editor_mode::line_curve::add_bends()
{
	if (false == fitted.has_value())
	{
		Error = STR_C("Fitting the curve to the points...");
		return false;
	}
	auto const &fit{*fitted};
	if (false == fit.valid)
	{
		Error = STR_C("No curve follows the points clicked along it");
		line.from_straight = true;
		return false;
	}
	for (auto const &vertex : fit.vertices)
		bends.emplace_back(lifted(vertex.position, entry.y), vertex, false);
	if (fit.vertices.empty())
	{
		// a straight: the two lines are one
		exit = lifted(plan_of(entry) + entering * glm::dot(plan_of(exit - entry), entering), exit.y);
		leaving = entering;
	}
	trace.offsets = fit.offsets;
	trace.rms = fit.rms;
	trace.worst = fit.worst;
	trace.curves = fit.vertices.size();
	line.Plan.traces.push_back(std::move(trace));
	line.anchor = exit;
	line.along = leaving;
	return true;
}

bool editor_mode::line_curve::lay()
{
	if (false == enter() || false == leave())
		return false;
	set_base();
	fit_curve();
	if (false == going.has_value() && false == reaching && false == headed && exact && fitted.has_value() && fitted->valid && false == fitted->vertices.empty())
		reach_last_point();
	return add_bends();
}

editor_mode::line_layout::line_layout(editor_mode const &Editor, std::vector<glm::dvec3> const &Through, std::vector<lay_mode> const &Kinds, editor_track::snap_target const &Finish, lay_line_plan &Line, std::string &Problem)
    : editor{Editor}, Points{Through}, Modes{Kinds}, End{Finish}, Plan{Line}, Error{Problem}, tool{Editor.m_lay}, design{Line.design}, joined{Finish.track != nullptr && glm::length(plan_of(Finish.direction)) > 1e-6},
      inner{Through.size() - (joined ? 1 : 0)}, anchor{Through.front()}
{
	if (tool.start.track != nullptr && glm::length(plan_of(tool.start.direction)) > 1e-6)
		along = glm::normalize(-plan_of(tool.start.direction));
	startdirection = along;
}

editor_mode::lay_mode editor_mode::line_layout::mode_of(std::size_t const Index) const
{
	return Index < Modes.size() ? Modes[Index] : lay_mode::straights;
}

bool editor_mode::line_layout::apart(glm::dvec2 const &Direction) const
{
	if (glm::length(Direction) > 1e-6)
		return true;
	Error = STR_C("Two points lie on one another");
	return false;
}

// a bend clicked after a straight of a fixed direction goes onto it, as far along it as it was clicked
glm::dvec3 editor_mode::line_layout::onto(glm::dvec3 const &Point) const
{
	auto const distance{std::max(1.0, glm::dot(plan_of(Point - anchor), *along))};
	Plan.guides.emplace_back(anchor, lifted(plan_of(anchor) + *along * (distance + std::max(30.0, 0.2 * distance)), anchor.y));
	return lifted(plan_of(anchor) + *along * distance, Point.y);
}

void editor_mode::line_layout::straight_bend(glm::dvec3 Point)
{
	if (along.has_value())
	{
		Point = onto(Point);
		along.reset();
	}
	bends.emplace_back(bend{Point, {}, true});
	anchor = Point;
}

// one point of a curve right after a free end on a curve: the curve of the end goes on as far as abreast of the point, seen from
// its centre, the line ending on it there; the curve fitted to the points once more of them are clicked
bool editor_mode::line_layout::follow_start_curve()
{
	auto const radius{design.start_radius};
	auto const side{design.start_turn > 0 ? 1.0 : -1.0};
	auto const from{plan_of(anchor)};
	glm::dvec2 const inward{-along->y * side, along->x * side};
	auto const centre{from + inward * radius};
	if (auto const outward{plan_of(Points[1]) - centre}; glm::length(outward) > 0.5)
	{
		// how far round the curve turns to there
		auto sweep{std::fmod(side * (std::atan2(outward.y, outward.x) - std::atan2(from.y - centre.y, from.x - centre.x)), 2.0 * glm::pi<double>())};
		if (sweep < 0.0)
			sweep += 2.0 * glm::pi<double>();
		if (sweep > 1e-3 && sweep < glm::radians(geometry::kWidestArc))
		{
			alignment::vertex curve;
			curve.radius = radius;
			curve.cant = design.start_cant;
			// about a half circle and more in two halves: one bend would lie far off, or behind
			auto const halves{alignment::is_wide(sweep) ? 2 : 1};
			auto const part{sweep / halves};
			auto at{from};
			for (int i = 0; i < halves; ++i)
			{
				bends.emplace_back(lifted(at + *along * (radius * std::tan(0.5 * part)), anchor.y), curve, false);
				at = centre + turned(at - centre, side * part);
				along = turned(*along, side * part);
			}
			anchor = lifted(centre + glm::normalize(outward) * radius, Points[1].y);
			return true;
		}
	}
	return false;
}

bool editor_mode::line_layout::follow_points()
{
	std::size_t i{1};
	while (i < inner)
	{
		auto last{i};
		while (last < inner && mode_of(last) == lay_mode::curve)
			++last;
		auto const reaching{last == inner && joined};
		// the stretch right from the free end the line starts at, and whether the curve of the end goes on into it: where it turns its way
		auto const fromend{bends.empty() && Plan.traces.empty() && along.has_value()};
		if (i == 1 && last == 2 && false == reaching && fromend && design.start_curved && design.start_radius > 0.0 && follow_start_curve())
		{
			i = last;
			continue;
		}
		// a bend of straights, or a point of a curve too alone to make one
		if (last == i || (last - i < 2 && false == reaching))
		{
			// a line from the end of the diverging track of a switch which doesn't go on with its curve begins with a straight right there
			if (fromend && at_switch(tool.start))
				design.start_curved = false;
			straight_bend(Points[i]);
			++i;
			continue;
		}
		line_curve curve{*this, i, last, reaching, fromend};
		i = last;
		if (false == curve.lay())
			return false;
	}
	return true;
}

// the end: the free end reached, the end of a curve traced, or the last point clicked
bool editor_mode::line_layout::find_end()
{
	if (joined)
	{
		end = End.position;
		ending = glm::normalize(plan_of(End.direction));
		if (along.has_value() && (false == bends.empty() || false == Plan.traces.empty()))
		{
			// from the straight out of a curve traced to the one of the free end: a bend where they meet
			glm::dvec2 corner;
			if (lines_meet(plan_of(anchor), *along, plan_of(end), -ending, corner))
				bends.emplace_back(bend{lifted(corner, anchor.y), {}, true});
		}
	}
	else if (along.has_value())
	{
		end = anchor;
		ending = *along;
	}
	else
	{
		if (bends.empty())
		{
			Error = STR_C("Click at least two points");
			return false;
		}
		end = bends.back().position;
		bends.pop_back();
		ending = plan_of(end) - plan_of(bends.empty() ? Points.front() : bends.back().position);
		if (false == apart(ending))
			return false;
		ending = glm::normalize(ending);
	}
	return true;
}

// the ends of the design, and the ways the line leaves the one and comes into the other
bool editor_mode::line_layout::set_ends()
{
	if (plan_distance(end, Points.front()) < 1.0)
	{
		Error = STR_C("Click at least two points");
		return false;
	}
	design.end = end;
	design.end_direction = ending;
	if (startdirection.has_value())
		design.start_direction = *startdirection;
	else
	{
		auto const first{plan_of(bends.empty() ? end : bends.front().position) - plan_of(Points.front())};
		if (false == apart(first))
			return false;
		design.start_direction = glm::normalize(first);
	}
	if (easedstart.has_value())
		std::tie(design.start, design.start_direction) = *easedstart;
	if (easedend.has_value())
	{
		std::tie(design.end, design.end_direction) = *easedend;
		end = design.end;
	}
	// the last bend goes onto the line of the free end, as far before it as it was clicked: one clicked past it would come into the end
	// the wrong way, the joint turned round
	if (joined && false == bends.empty() && bends.back().corner && glm::dot(plan_of(end - bends.back().position), design.end_direction) <= 0.0)
	{
		Error = STR_C("The last point clicked lies past the free end: the track can't come into it from there");
		return false;
	}
	return true;
}

bool editor_mode::line_layout::lay_shape()
{
	for (auto const &bend : bends)
	{
		auto vertex{bend.corner ? alignment::vertex{} : bend.vertex};
		vertex.position = plan_of(bend.position);
		design.vertices.push_back(vertex);
		Plan.corners.push_back(bend.corner ? 1 : 0);
	}
	if (design.vertices.size() >= 2)
	{
		design.vertices.front().offset = glm::dot(plan_of(bends.front().position - design.start), design.start_direction);
		design.vertices.back().offset = glm::dot(plan_of(end - bends.back().position), design.end_direction);
	}
	// a turn of a half circle or more with one bend clicked: two of them lay it as one curve
	if (alignment::straights_miss(design) && alignment::split_turn(design, true, glm::dot(plan_of(bends.front().position - design.start), design.start_direction)))
	{
		Plan.corners.assign(design.vertices.size(), 0);
		Plan.shape = alignment::compute(design);
	}
	else
		Plan.shape = alignment::ease_corners(design, Plan.corners, {}, editor.bends_fit());
	if (false == Plan.shape.valid)
	{
		Error = Plan.shape.errors.empty() ? std::string{STR_C("The track can't be laid through these points")} : Plan.shape.errors.front();
		from_straight = true;
		return false;
	}
	return true;
}

// the grade breaks at the bends which stayed bends; along a curve, traced or made of bends, it goes on even from end to end
void editor_mode::line_layout::set_knots()
{
	for (std::size_t k = 0; k < design.vertices.size() && k < Plan.corners.size(); ++k)
	{
		if (Plan.corners[k] != 1)
			continue;
		for (auto const &bend : bends)
			if (bend.corner && glm::distance(plan_of(bend.position), design.vertices[k].position) < 1e-3)
			{
				Plan.knots.push_back(bend.position);
				break;
			}
	}
}

bool editor_mode::line_layout::lay()
{
	if (false == follow_points() || false == find_end() || false == set_ends() || false == lay_shape())
		return false;
	set_knots();
	return true;
}

bool editor_mode::lay_line(std::vector<glm::dvec3> const &Points, std::vector<lay_mode> const &Modes, editor_track::snap_target const &End, lay_line_plan &Plan, std::string &Error, bool const Adjoining) const
{
	auto const &tool{m_lay};
	Plan = {};
	// the points traced on the photo: the straights and the curves they show
	if (false == Modes.empty() && all_traced(Modes))
		return traced_line(Points, End, Plan, Error);
	auto &design{Plan.design};
	design.norms = laying_norms();
	design.shape = m_route.design.shape;
	design.speed = design_speed(tool.start.track, End.track);
	design.start = Points.front();
	auto const joined{End.track != nullptr && glm::length(plan_of(End.direction)) > 1e-6};
	// from a free end on a curve, or to one, the curve laid next to it turning its way goes on from its curvature: it begins right at the
	// end, not on a straight, its transition going from that curvature. A line which doesn't turn its way begins from a straight there: out
	// of the curve of a plain track by the transition lay_pieces lays, right at the end of the diverging track of a switch, as the switch
	// goes on with a straight. The curve goes on only with a curve traced from it, the bends of straights begin with a straight
	if (Adjoining)
	{
		if (tool.start.track != nullptr && glm::length(plan_of(tool.start.direction)) > 1e-6)
			adjoining_curve(tool.start, false, traced_from(Points, Modes, false), design.norms.gauge, design);
		if (joined)
			adjoining_curve(End, true, traced_from(Points, Modes, true), design.norms.gauge, design);
	}
	auto const curved{design.start_curved || design.end_curved};
	line_layout line{*this, Points, Modes, End, Plan, Error};
	if (line.lay())
		return true;
	return line.from_straight && curved && lay_line(Points, Modes, End, Plan, Error, false);
}

namespace
{
// what a stretch traced is told from another one by: its ends, the settings and the points
std::vector<double> stretch_key(alignment::design const &Base, std::vector<glm::dvec2> const &Points, int const Radii, bool const Straights, bool const Going)
{
	// the curves of the adjoining tracks it goes on from or into, signed by their turn, and their cants
	auto const curvature = [](bool const Curved, double const Radius, int const Turn) { return Curved && Radius > 0.0 ? Turn / Radius : 0.0; };
	std::vector<double> key{Base.start.x, Base.start.z, Base.start_direction.x, Base.start_direction.y, Base.end.x, Base.end.z, Base.end_direction.x, Base.end_direction.y, Base.speed,
	                        static_cast<double>(Base.shape), static_cast<double>(Radii), Straights ? 1.0 : 0.0, Base.start_reserve, Base.end_reserve,
	                        curvature(Base.start_curved, Base.start_radius, Base.start_turn), Base.start_curved ? Base.start_cant : 0.0, curvature(Base.end_curved, Base.end_radius, Base.end_turn),
	                        Base.end_curved ? Base.end_cant : 0.0, (Going ? 1.0 : 0.0) + (Base.start_held ? 2.0 : 0.0) + (Base.end_held ? 4.0 : 0.0)};
	for (auto const &point : Points)
	{
		key.push_back(point.x);
		key.push_back(point.y);
	}
	return key;
}
} // namespace

// the fit done last on the thread, where it's of the same stretch but the point at the cursor: true with the fit in fit
bool editor_mode::stretch_fit_meanwhile(std::vector<double> const &key, alignment::trace_stretch &fit) const
{
	std::vector<double> last;
	auto const header{std::size_t{19}};
	if (false == m_stretch_fitter.latest(last, fit) || last.size() < header + 2 || key.size() < header + 2 || false == std::equal(key.begin(), key.begin() + 4, last.begin()) ||
	    false == std::equal(key.begin() + 8, key.begin() + header, last.begin() + 8))
		return false;
	auto const common{std::min(last.size(), key.size()) - 2};
	return std::equal(key.begin() + header, key.begin() + common, last.begin() + header);
}

std::string editor_mode::traced_label(trace::curve const &Curve)
{
	auto const radii{trace::radii_text(Curve)};
	if (Curve.refused)
		return format(STR_C("R %s · below the least radius"), radii.c_str());
	if (Curve.restricted)
		return format(STR_C("R %s · up to %.0f km/h"), radii.c_str(), Curve.speed);
	if (Curve.nearly_straight)
		return format(STR_C("nearly straight · curve R %s"), radii.c_str());
	if (Curve.compound())
		return format(STR_C("compound curve R %s"), radii.c_str());
	return format(STR_C("curve R %s"), radii.c_str());
}

ImU32 editor_mode::traced_colour(trace::curve const &Curve)
{
	if (Curve.refused)
		return overlay_color::invalid;
	return Curve.restricted ? overlay_color::warning : overlay_color::marked;
}

double editor_mode::least_radius(norms::track_kind const Track) const
{
	auto const setup{setup_now()};
	norms::query where;
	where.speed = setup.speed;
	where.radius = 1000.0;
	where.kind = setup.traffic;
	where.track = Track;
	double least{0.0};
	for (auto const &limits : {norms::limits(setup.profile, norms::parameter::radius, where), norms::hard_limits(norms::parameter::radius, where)})
		if (limits.block.has_value() && limits.block->confirmed)
			least = std::max(least, limits.block->value);
	return least;
}

trace::settings editor_mode::trace_settings() const
{
	trace::settings settings;
	settings.norms = laying_norms();
	settings.shape = m_route.design.shape;
	settings.speed = std::max(1.0, design_speed(m_lay.start.track, nullptr));
	settings.radius_least = least_radius(setup_now().track);
	return settings;
}

std::optional<trace::hold> editor_mode::trace_start() const
{
	auto const &start{m_lay.start};
	if (start.track == nullptr || glm::length(plan_of(start.direction)) < 1e-6)
		return std::nullopt;
	trace::hold hold;
	hold.position = plan_of(start.position);
	hold.heading = glm::normalize(-plan_of(start.direction));
	// the curve of the track goes on into the line: of a plain track, of the diverging track of a switch at its radius
	if (start.track->eType == tt_Normal || start.track->eType == tt_Switch)
		if (auto const bend{editor_track::bend_at(*start.track, start.position)}; bend.has_value() && std::abs(bend->curvature) >= 1e-4)
		{
			hold.curvature = bend->curvature;
			hold.cant = std::max(0.0, laying_norms().gauge * std::sin(glm::radians(bend->roll)) * (bend->curvature > 0.0 ? 1.0 : -1.0));
			hold.fixed = start.track->eType == tt_Switch;
		}
	return hold;
}

namespace
{

bool same_hold(std::optional<trace::hold> const &A, std::optional<trace::hold> const &B)
{
	if (A.has_value() != B.has_value())
		return false;
	return false == A.has_value() || (A->position == B->position && A->heading == B->heading && A->curvature == B->curvature && A->cant == B->cant && A->fixed == B->fixed);
}

} // namespace

trace::tracer const &editor_mode::tracer_of(std::vector<glm::dvec2> const &Points, std::vector<double> const &Sigmas, std::optional<trace::hold> const &Start, trace::settings const &Settings) const
{
	if (false == (m_tracer.options() == Settings) || false == same_hold(m_tracer.start(), Start))
	{
		m_tracer = trace::tracer{Settings, Start};
		m_tracer_ended.reset();
	}
	// back to the points in common, then on with the ones clicked since
	auto const &have{m_tracer.points()};
	std::size_t common{0};
	while (common < have.size() && common < Points.size() && have[common] == Points[common])
		++common;
	if (m_tracer.size() != common || Points.size() != common)
		m_tracer_ended.reset();
	while (m_tracer.size() > common)
		m_tracer.pop();
	for (auto i{m_tracer.size()}; i < Points.size(); ++i)
	{
		m_tracer.add(Points[i], i < Sigmas.size() ? Sigmas[i] : trace::click_sigma(0.1));
		auto const &now{m_tracer.now()};
		if (now.milliseconds > 30.0)
			WriteLog(format("Editor: the line traced took %.0f ms at point %zu, %zu evaluations%s", now.milliseconds, i + 1, now.evaluations, now.budget_spent ? ", the budget spent" : ""), logtype::generic);
	}
	return m_tracer;
}

// the line through the points clicked on the photo, see traced_line()
class editor_mode::line_tracing
{
  public:
	line_tracing(editor_mode const &Mode, std::vector<glm::dvec3> const &Points, editor_track::snap_target const &End, lay_line_plan &Plan)
	    : m_mode{Mode}, m_points{Points}, m_end{End}, m_plan{Plan}, m_joined{End.track != nullptr && glm::length(plan_of(End.direction)) > 1e-6}, m_station{Mode.traced_station_of(Points)}
	{
	}

	bool trace(std::string &Error)
	{
		if (m_station.valid && false == m_station.refusal.empty())
		{
			Error = m_station.refusal;
			return false;
		}
		// a crossover has no line of its own to trace: it's the solver's, drawn as it is
		if (m_station.valid && m_station.crossover)
		{
			Error.clear();
			return false;
		}
		gather();
		if (take_designed())
			return true;
		auto const line{line_traced()};
		if (false == line.valid)
		{
			Error = line.error == "points" ? STR_C("Click at least two points") : STR_C("No line follows the points clicked along it");
			return false;
		}
		// no candidate reaching the free end, the line open at the last point: laid so, the end was taken for joined and a gap left
		if (double constexpr kReached{0.05}; m_joined && plan_distance(line.design.end, m_end.position) > kReached)
		{
			Error = STR_C("No line follows the points clicked to the free end: click nearer to it, or lay the line to the last point");
			return false;
		}
		take(line);
		if (auto const curve{std::ranges::find_if(line.curves, &trace::curve::refused)}; line.refused && curve != line.curves.end())
			Error = format(STR_C("Not laid: R %.0f m is below the least radius of %.0f m the norms allow for this track at any speed"), curve->sharpest(), m_mode.trace_settings().radius_least);
		return true;
	}

  private:
	// the points traced: the ones clicked after the free end it goes on from, but the free end reached last; of a station the ones between
	// its turnouts, moved alongside the track they keep along
	void gather()
	{
		if (m_station.valid)
		{
			for (std::size_t k = 0; k < m_station.points.size(); ++k)
				if (k + 1 < m_station.points.size() || false == at_end(m_station.clicked[k]))
					add(m_station.points[k], m_station.sigmas[k], m_station.clicked[k]);
			return;
		}
		auto const &tool{m_mode.m_lay};
		for (std::size_t i = tool.start.track != nullptr ? 1 : 0; i < tool.points.size(); ++i)
			if (i + 1 < tool.points.size() || false == at_end(tool.points[i]))
				add(tool.points[i], i < tool.sigmas.size() && tool.sigmas[i] > 0.0 ? tool.sigmas[i] : trace::click_sigma(0.1), tool.points[i]);
	}
	void add(glm::dvec3 const &Point, double const Sigma, glm::dvec3 const &Clicked)
	{
		m_traced.push_back(plan_of(Point));
		m_sigmas.push_back(Sigma);
		m_clicked.push_back(Clicked);
	}
	// whether it's the free end the line ends at
	bool at_end(glm::dvec3 const &Point) const { return m_joined && plan_distance(Point, m_end.position) < 1e-6; }

	// a station track alongside a straight track designed: its arcs and its straight as they are, nothing traced; laid from the ends of the
	// turnouts as they went in
	std::optional<alignment::design> designed() const
	{
		if (m_station.valid && m_station.design.has_value())
			return m_station.design;
		if (false == m_mode.m_station_laying || false == m_mode.m_station_design.has_value())
			return std::nullopt;
		auto result{*m_mode.m_station_design};
		result.start = m_points.front();
		if (m_joined)
			result.end = m_end.position;
		return result;
	}
	bool take_designed()
	{
		auto const design{designed()};
		if (false == design.has_value())
			return false;
		m_plan.design = *design;
		m_plan.shape = alignment::compute(m_plan.design);
		if (false == m_plan.shape.valid)
		{
			m_plan = {};
			return false;
		}
		m_plan.corners.assign(m_plan.design.vertices.size(), 0);
		lay_trace trace;
		trace.points = m_clicked;
		for (auto const &each : alignment::project(m_plan.shape, m_traced))
			trace.offsets.push_back(each.offset);
		add_moves(trace.offsets);
		for (std::size_t k = 0; k < trace.offsets.size() && k < m_traced.size(); ++k)
		{
			trace.worst = std::max(trace.worst, trace.offsets[k]);
			trace.rms += trace.offsets[k] * trace.offsets[k];
		}
		trace.rms = trace.offsets.empty() ? 0.0 : std::sqrt(trace.rms / static_cast<double>(trace.offsets.size()));
		trace.curves = m_plan.shape.curves.size();
		m_plan.traces.push_back(std::move(trace));
		return true;
	}
	// a point moved alongside a track departs from the line by as much as it was moved too
	void add_moves(std::vector<double> &Offsets) const
	{
		for (std::size_t k = 0; k < Offsets.size() && k < m_traced.size(); ++k)
			Offsets[k] = std::abs(Offsets[k]) + glm::distance(plan_of(m_clicked[k]), m_traced[k]);
	}

	// a track between the diverging tracks of two turnouts, a station track between its heads, goes no faster than they let it
	double slowest_turnout() const
	{
		auto const branch = [](TTrack const *Track, editor_track::point_ref const &Point) {
			if (Track == nullptr || Track->eType != tt_Switch || Point.path != 1)
				return 0.0;
			return std::abs(editor_track::velocity(*Track));
		};
		auto const &start{m_mode.m_lay.start};
		auto const from{m_station.valid && m_station.start.has_value() ? m_station.start->speed : branch(start.track, start.point)};
		auto const into{m_station.valid && m_station.end.has_value() ? m_station.end->speed : branch(m_end.track, m_end.point)};
		return from > 0.0 && into > 0.0 ? std::max(from, into) : std::numeric_limits<double>::infinity();
	}
	std::optional<trace::hold> hold_at_end() const
	{
		if (m_station.valid && m_station.end.has_value())
			return m_station.end->hold;
		if (false == m_joined)
			return std::nullopt;
		trace::hold result;
		result.position = plan_of(m_end.position);
		result.heading = glm::normalize(plan_of(m_end.direction));
		return result;
	}
	trace::result line_traced() const
	{
		auto settings{m_mode.trace_settings()};
		if (auto const slowest{slowest_turnout()}; std::isfinite(slowest))
			settings.speed = std::max(1.0, std::min(settings.speed, slowest));
		auto const start{m_station.valid && m_station.start.has_value() ? std::optional<trace::hold>{m_station.start->hold} : m_mode.trace_start()};
		auto const &tracer{m_mode.tracer_of(m_traced, m_sigmas, start, settings)};
		auto const end{hold_at_end()};
		if (false == end.has_value())
			return tracer.now();
		auto &ended{m_mode.m_tracer_ended};
		if (glm::dvec3 const key{end->position.x, end->heading.x, end->position.y}; false == ended.has_value() || ended->first != key)
			ended = std::make_pair(key, tracer.ended(*end));
		return ended->second;
	}

	void take(trace::result const &Line)
	{
		m_plan.traced = Line;
		m_plan.design = Line.design;
		m_plan.design.start.y = m_station.valid && m_station.start.has_value() ? m_station.start->end.y : m_points.front().y;
		m_plan.design.end.y = m_station.valid && m_station.end.has_value() ? m_station.end->end.y : m_points.back().y;
		m_plan.shape = alignment::compute(m_plan.design);
		if (false == m_plan.shape.valid)
		{
			m_plan.design = Line.design;
			m_plan.shape = Line.laid;
		}
		m_plan.corners.assign(m_plan.design.vertices.size(), 0);
		lay_trace trace;
		trace.points = m_clicked;
		trace.offsets = Line.offsets;
		add_moves(trace.offsets);
		trace.rms = Line.rms;
		trace.worst = Line.worst;
		trace.curves = Line.curves.size();
		// the grade breaks at the points on the straights, a curve goes at one grade from end to end
		for (std::size_t i = 1; i + 1 < trace.points.size() && i < Line.on_straight.size(); ++i)
			if (Line.on_straight[i] != 0)
				m_plan.knots.push_back(trace.points[i]);
		m_plan.traces.push_back(std::move(trace));
	}

	editor_mode const &m_mode;
	std::vector<glm::dvec3> const &m_points;
	editor_track::snap_target const &m_end;
	lay_line_plan &m_plan;
	bool m_joined; // the line ends at a free end
	traced_station const &m_station; // the points make: the turnouts it starts and ends with, its run alongside a track
	// the points traced, and as they were clicked
	std::vector<glm::dvec2> m_traced;
	std::vector<double> m_sigmas;
	std::vector<glm::dvec3> m_clicked;
};

bool editor_mode::traced_line(std::vector<glm::dvec3> const &Points, editor_track::snap_target const &End, lay_line_plan &Plan, std::string &Error) const
{
	return line_tracing{*this, Points, End, Plan}.trace(Error);
}

double editor_mode::click_sigma_at(glm::dvec3 const &Point) const
{
	if (m_lay.sigma_given > 0.0)
		return m_lay.sigma_given;
	// the ground a pixel covers there, the shorter of the two ways across it: seen at a slant, along the view it's longer
	screen_projection const projection;
	ImVec2 at;
	ImVec2 east;
	ImVec2 south;
	if (false == projection.project(Point, at) || false == projection.project(Point + glm::dvec3{1.0, 0.0, 0.0}, east) || false == projection.project(Point + glm::dvec3{0.0, 0.0, 1.0}, south))
		return trace::click_sigma(0.25);
	auto const pixels{std::max(std::hypot(east.x - at.x, east.y - at.y), std::hypot(south.x - at.x, south.y - at.y))};
	return trace::click_sigma(pixels > 1e-6 ? 1.0 / pixels : 0.25);
}

void editor_mode::lay_photo_snap()
{
	auto &lay{m_lay};
	// over a track laid, a click goes into it as a turnout (stations): its photo isn't asked
	if (station_track_at(lay.mouse).track != nullptr)
		return;
	glm::dvec2 const cursor{lay.mouse.x, lay.mouse.z};
	// the way the line runs to the cursor, from the last point clicked a few metres away; none for the first point
	glm::dvec2 heading{0.0};
	if (false == lay.points.empty())
		if (auto const from{plan_of(lay.mouse - lay.points.back())}; glm::length(from) > 3.0)
			heading = glm::normalize(from);
	auto const answer = [&](lay_tool::photo_question const &Asked) {
		lay.photo = Asked.answer;
		lay.photo_miss = Asked.why;
		if (lay.photo.has_value())
		{
			lay.mouse.x = lay.photo->point.x;
			lay.mouse.z = lay.photo->point.y;
		}
	};
	// the cursor still: the answer of before
	if (auto const &asked{lay.photo_asked}; asked.has_value() && glm::distance(asked->cursor, cursor) < 0.005 && glm::length(asked->heading - heading) < 0.02)
	{
		answer(*asked);
		return;
	}
	auto const start{std::chrono::steady_clock::now()};
	lay_tool::photo_question asked;
	asked.cursor = cursor;
	asked.heading = heading;
	if (auto const photo{m_orthophoto.grey_patch(cursor, 10.0)}; photo.values.empty())
		asked.why = photo_snap::result::miss::no_photo;
	else
	{
		photo_snap::settings settings;
		settings.rails = photo_rails();
		if (glm::length(heading) > 0.5)
			settings.heading = heading;
		auto const found{photo_snap::find_axis(photo, cursor, settings)};
		asked.why = found.why;
		// an axis on a track laid already is that track's: the click there goes into it as it does without the photo (a turnout), the
		// snap doesn't take the cursor onto it from beside it, where the photo shows another track running off it, as in a head
		if (found.found && station_track_at({found.point.x, lay.mouse.y, found.point.y}).track == nullptr)
			asked.answer = lay_tool::photo_axis{found.point, found.direction, found.sigma, found.strength};
		else if (found.found)
			asked.why = photo_snap::result::miss::ambiguous;
	}
	asked.took = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
	lay.photo_asked = asked;
	answer(asked);
}

bool editor_mode::lay_follow()
{
	auto &tool{m_lay};
	auto const refuse = [&](std::string const &Text) {
		tool.status = Text;
		tool.status_time = ImGui::GetTime();
		WriteLog("Editor: Space, the track not followed on the photo: " + Text);
		return false;
	};
	if (false == tool.active || false == m_typed.empty())
		return false;
	// the run is points traced on the photo: the bends have none
	if (false == lay_traced())
		return refuse(STR("Space follows the track on the photo in the mode From the photo: Tab switches to it"));
	if (tool.points.empty())
		return refuse(STR("Space: click a point on the track first, then point the cursor along it"));
	auto const last{tool.points.back()};
	glm::dvec2 const from{last.x, last.z};
	// the way of the cursor from the last point; the cursor on it, the way the line came to it
	glm::dvec2 way{tool.mouse.x - last.x, tool.mouse.z - last.z};
	if (glm::length(way) < 1.0 && tool.points.size() > 1)
		way = from - glm::dvec2{tool.points[tool.points.size() - 2].x, tool.points[tool.points.size() - 2].z};
	if (glm::length(way) < 1e-6)
		return false;
	way = glm::normalize(way);
	auto const rails{photo_rails()};
	lay_follow_stop();
	auto walk{std::make_shared<lay_tool::photo_walk>()};
	walk->points = tool.points;
	walk->photo = m_orthophoto.reader(12);
	// the thread holds the state of the walk by itself: the tool may let it go before it's done
	walk->result = std::async(std::launch::async, [walk = walk.get(), photo = walk->photo, stop = laid_tracks_test(), from, way, rails]() -> std::optional<photo_follow::result> {
		auto const source = [photo](glm::dvec2 const &Centre, double const Half) { return photo->patch(Centre, Half, true); };
		// the last point on the axis of a track seen on the photo: the run starts there, the way the track runs nearer to the cursor
		photo_snap::settings snap;
		snap.rails = rails;
		snap.heading = way;
		snap.spread = 25.0;
		snap.reach = 1.0;
		auto const start{photo_snap::find_axis(source(from, 13.0), from, snap)};
		if (false == start.found)
			return std::nullopt;
		photo_follow::settings settings;
		settings.rails = rails;
		return photo_follow::follow(source, start.point, start.direction, settings, stop, [walk](double const Along) {
			walk->along = Along;
			return false == walk->stopped;
		});
	});
	tool.photo_going = std::move(walk);
	return true;
}

void editor_mode::lay_follow_stop()
{
	if (auto const &walk{m_lay.photo_going}; walk != nullptr)
	{
		walk->stop();
		walk->result.wait();
	}
	m_lay.photo_going = nullptr;
}

namespace
{

// the axes of tracks in pieces of 2 m, in squares of the plan
class axis_pieces
{
  public:
	void add(segment_data const &Path)
	{
		bezier const curve{Path};
		auto const steps{std::max(1, static_cast<int>(std::ceil(curve.plan_length() / 2.0)))};
		auto before{plan_of(curve.point(0.0))};
		for (int i = 1; i <= steps; ++i)
		{
			auto const next{plan_of(curve.point(static_cast<double>(i) / steps))};
			if (auto const run{next - before}; glm::length(run) > 1e-6)
			{
				auto &made{m_pieces[square_of(next)].emplace_back()};
				made.at = next;
				made.way = glm::normalize(run);
			}
			before = next;
		}
	}
	// whether the point is on one of them which runs the way, or against it
	bool along(glm::dvec2 const &Point, glm::dvec2 const &Way) const
	{
		auto const [column, row]{square_of(Point)};
		for (int x = column - 1; x <= column + 1; ++x)
			for (int y = row - 1; y <= row + 1; ++y)
				if (along({x, y}, Point, Way))
					return true;
		return false;
	}

  private:
	using square = std::pair<int, int>;
	struct piece
	{
		glm::dvec2 at{0.0};
		glm::dvec2 way{0.0, 1.0};
	};

	static square square_of(glm::dvec2 const &Point)
	{
		constexpr double side{4.0};
		return {static_cast<int>(std::floor(Point.x / side)), static_cast<int>(std::floor(Point.y / side))};
	}
	bool along(square const &Square, glm::dvec2 const &Point, glm::dvec2 const &Way) const
	{
		auto const found{m_pieces.find(Square)};
		return found != m_pieces.end() && std::ranges::any_of(found->second, [&Point, &Way](piece const &One) {
			       auto const off{Point - One.at};
			       return std::abs(glm::dot(off, One.way)) < 1.5 && std::abs(off.x * One.way.y - off.y * One.way.x) < 0.5 && std::abs(glm::dot(One.way, Way)) > 0.99;
		       });
	}

	std::map<square, std::vector<piece>> m_pieces;
};

} // namespace

std::function<bool(glm::dvec2 const &, glm::dvec2 const &)> editor_mode::laid_tracks_test() const
{
	auto pieces{std::make_shared<axis_pieces>()};
	for (auto const *track : simulation::Paths.sequence())
	{
		if (track == nullptr || track->m_editorremoved || (track->iCategoryFlag & 15) != ::track_mode::kRailCategory)
			continue;
		for (auto const &path : track->m_paths)
			pieces->add(path);
	}
	return [pieces](glm::dvec2 const &Point, glm::dvec2 const &Way) { return pieces->along(Point, Way); };
}

void editor_mode::lay_follow_done(bool const Wait)
{
	auto &tool{m_lay};
	if (tool.photo_going == nullptr)
		return;
	if (Wait)
		tool.photo_going->result.wait();
	// the points clicked changed since: the run goes on from none of them
	if (tool.photo_going->points != tool.points)
	{
		lay_follow_stop();
		return;
	}
	if (tool.photo_going->result.wait_for(std::chrono::seconds{0}) != std::future_status::ready)
		return;
	auto const walk{std::move(tool.photo_going)};
	tool.photo_going = nullptr;
	auto const found{walk->result.get()};
	auto const tell = [&tool](std::string const &Text) {
		tool.status = Text;
		tool.status_time = ImGui::GetTime();
		WriteLog("Editor: the track followed on the photo: " + Text);
	};
	if (false == found.has_value())
	{
		tell(STR("Space: the last point isn't on a track seen on the photo"));
		return;
	}
	auto const &run{*found};
	auto const height{tool.points.back().y};
	lay_tool::photo_run kept;
	kept.took = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - walk->began).count();
	kept.ending = run.ending;
	kept.length = run.length;
	for (std::size_t i = 0; i < run.found.size(); ++i)
	{
		kept.walked.push_back(run.found[i].position);
		if (i > 0 && run.found[i].guard_rails)
			kept.guard_rails += run.found[i].along - run.found[i - 1].along;
	}
	if (run.clicks.empty())
	{
		tell(photo_run_text(kept));
		return;
	}
	lay_trim();
	kept.first = tool.points.size();
	for (auto const &click : run.clicks)
	{
		auto source_of_height{click_heights::source::ground};
		auto const point{lay_bed({click.position.x, height, click.position.y}, &source_of_height)};
		tool.points.push_back(point);
		tool.modes.push_back(tool.mode);
		tool.sigmas.push_back(tool.sigma_given > 0.0 ? tool.sigma_given : std::max(0.03, click.sigma));
		tool.heights.push_back(source_of_height);
	}
	kept.count = run.clicks.size();
	tool.continuing = false;
	tool.photo_runs.push_back(std::move(kept));
	tell(photo_run_text(tool.photo_runs.back()));
	WriteLog(format("Editor: %zu points found of %d looked at, %zu clicks, %.0f ms", run.found.size(), run.looked, run.clicks.size(), tool.photo_runs.back().took));
}

std::string editor_mode::photo_run_text(lay_tool::photo_run const &Run)
{
	auto const bridges{Run.guard_rails > 0.0 ? format(STR_C(" · guard rails on %.0f m"), Run.guard_rails) : std::string{}};
	using enum photo_follow::end;
	switch (Run.ending)
	{
	case laid: return format(STR_C("from the photo %.0f m · reached a track laid"), Run.length) + bridges;
	case edge: return format(STR_C("from the photo %.0f m · end: the edge of the photo"), Run.length) + bridges;
	case closed: return format(STR_C("from the photo %.0f m · back on the track it followed"), Run.length) + bridges;
	case stopped: return format(STR_C("from the photo %.0f m · stopped"), Run.length) + bridges;
	default: return format(STR_C("from the photo %.0f m · end: no track seen"), Run.length) + bridges;
	}
}

double editor_mode::photo_rails() const
{
	auto const gauge{laying_norms().gauge};
	return gauge > 0.0 ? gauge / 1000.0 : 1.5;
}

double editor_mode::lay_click_sigma(glm::dvec3 const &Point) const
{
	auto const sigma{click_sigma_at(Point)};
	// the point the cursor was snapped to: the axis seen on the photo, known better than two pixels of the view
	if (auto const &photo{m_lay.photo}; m_lay.sigma_given <= 0.0 && photo.has_value() && glm::distance(photo->point, glm::dvec2{Point.x, Point.z}) < 0.01)
		return std::min(sigma, photo->sigma);
	return sigma;
}

void editor_mode::lay_glide()
{
	auto &tool{m_lay};
	if (false == tool.glide.has_value())
		return;
	// a quarter of a second, the camera easing towards where it goes
	auto const now{ImGui::GetTime()};
	auto const share{std::clamp((now - tool.glide_time) / 0.25, 0.0, 1.0)};
	auto const left{*tool.glide - glm::dvec2{Camera.Pos.x, Camera.Pos.z}};
	auto const step{share >= 1.0 ? left : left * std::min(1.0, 0.25 + 0.5 * share)};
	Camera.Pos.x += step.x;
	Camera.Pos.z += step.y;
	Global.pCamera = Camera;
	if (share >= 1.0 || glm::length(left) < 0.01)
		tool.glide.reset();
}

std::optional<alignment::trace_stretch> editor_mode::traced_stretch(alignment::design const &Base, std::vector<glm::dvec2> const &Points, int const Radii, bool const Straights, bool const Meanwhile,
                                                                   bool *Exact, bool const Going) const
{
	if (Exact != nullptr)
		*Exact = true;
	// the stretches traced before the one the cursor moves along are the same from frame to frame: their fits are kept
	auto const key{stretch_key(Base, Points, Radii, Straights, Going)};
	auto &cache{m_stretch_cache};
	for (auto entry{cache.begin()}; entry != cache.end(); ++entry)
		if (entry->first == key)
		{
			std::rotate(cache.begin(), entry, std::next(entry));
			return cache.front().second;
		}
	auto const keep = [&](alignment::trace_stretch const &Fit) {
		cache.emplace(cache.begin(), key, Fit);
		if (cache.size() > 16)
			cache.pop_back();
	};
	alignment::trace_stretch fit;
	if (false == m_follow_preview)
	{
		fit = Going ? alignment::fit_going_on(Base, Points) : alignment::fit_trace_stretch(Base, Points, Radii, Straights);
		keep(fit);
		return fit;
	}
	// shown while the cursor moves: fitted on the thread, the frames meanwhile drawn with the fit done last for the same points but
	// the one at the cursor, or with no curve yet
	if (m_stretch_fitter.done(key, fit))
	{
		keep(fit);
		return fit;
	}
	m_fits_waiting = true;
	m_stretch_fitter.ask({key, Base, Points, Radii, Straights, Going});
	if (Meanwhile && stretch_fit_meanwhile(key, fit))
	{
		if (Exact != nullptr)
			*Exact = false;
		return fit;
	}
	return {};
}

void editor_mode::lay_trim()
{
	auto &tool{m_lay};
	tool.modes.resize(tool.points.size(), lay_mode::straights);
	tool.sigmas.resize(tool.points.size(), 0.0);
	tool.heights.resize(tool.points.size(), click_heights::source::fixed);
}

// Tab: from the bends to a curve and back, the points clicked kept as they are; the track traced on the photo has the one shape
void editor_mode::lay_switch_mode()
{
	if (lay_traced())
		return;
	++m_lay.tabs;
	lay_choose_mode(m_lay.mode == lay_mode::straights ? lay_mode::curve : lay_mode::straights);
}

void editor_mode::lay_choose_mode(lay_mode const Mode)
{
	using enum lay_mode;
	auto &tool{m_lay};
	lay_trim();
	// to or from the photo the points clicked so far are read the other way too: one line, one shape
	if (tool.mode == traced || Mode == traced)
		std::ranges::fill(tool.modes, Mode);
	tool.mode = Mode;
	// a shape dragged out of a free end: an arc and a straight with the curves, an arc through the cursor with the bends
	m_track_layout = Mode == curve ? track_layout::arc_straight : track_layout::arc;
	if (Mode == straights)
		tool.hint = STR("Bends: each point clicked is a bend of the straights. Tab: a curve");
	else
		tool.hint = STR("Curve: click points along one curve, it ends at the last one. Tab: the bends");
	tool.hint_time = ImGui::GetTime();
}

// the shape the tool of the tab open lays: digitizing, the track traced on the photo; building, the bends of straights
void editor_mode::lay_take_tool()
{
	if (false == lay_tab() || lay_traced() == (m_track_tab == track_tab::trace))
		return;
	using enum lay_mode;
	m_lay.mode = m_track_tab == track_tab::trace ? traced : straights;
	m_track_layout = track_layout::arc;
}

void editor_mode::lay_click()
{
	auto &tool{m_lay};
	// the line waits for the terrain under its points to be laid: Esc or Enter first
	if (lay_waiting())
		return;
	tool.status.clear();
	tool.laid_now = false;
	lay_trim();
	auto const snap{tool.mouse_snap};
	if (snap.track != nullptr && false == tool.points.empty() && glm::distance(snap.position, tool.points.front()) > 1.0)
	{
		// reaching a free end finishes the track there, in line with the path it joins
		tool.points.push_back(snap.position);
		tool.modes.push_back(tool.mode);
		lay_finish_on_ground(snap);
		return;
	}
	if (tool.points.empty())
	{
		if (lay_traced())
			station_templates();
		tool.start = snap;
		tool.continuing = false;
		auto point{snap.track != nullptr ? snap.position : tool.mouse};
		if (auto const *axis{snap.track == nullptr && lay_steps_angle() ? skew_reference(point, point, kSkewSeat) : nullptr})
		{
			auto const &path{axis->m_paths.front()};
			auto const &from{path.points[segment_data::point::start]};
			auto const &to{path.points[segment_data::point::end]};
			auto const along{std::clamp(glm::dot(plan_of(point - from), plan_of(to - from)) / glm::dot(plan_of(to - from), plan_of(to - from)), 0.0, 1.0)};
			point = from + (to - from) * along;
		}
		lay_add_point(point, snap.track != nullptr ? click_heights::source::fixed : tool.mouse_height);
		// the photo is traced from above: the view turns to it at the first point
		if (lay_traced() && false == Global.EditorOrtho)
			toggle_ortho();
		return;
	}
	// the points only make the line shown: it's laid by Enter, or by a click on a free end, or traced on the photo by a click on a track,
	// which ends the line with a turnout into it
	auto const point{tool.mouse};
	if (plan_distance(point, tool.points.back()) < 1.0)
		return;
	if (lay_traced() && station_end_at(point))
	{
		station_templates();
		lay_add_point(point, tool.mouse_height);
		lay_finish_on_ground({});
		return;
	}
	m_typed.clear();
	lay_add_point(point, tool.mouse_height);
	if (lay_traced() && tool.points.size() >= 3)
		first_step_done(first_step::trace_points);
	if (lay_traced())
		lay_glide_to(point);
}

void editor_mode::lay_add_point(glm::dvec3 const &Point, click_heights::source const Height)
{
	auto &tool{m_lay};
	tool.points.push_back(Point);
	tool.modes.push_back(tool.mode);
	tool.sigmas.push_back(lay_click_sigma(Point));
	tool.heights.push_back(Height);
}

// a point clicked near the edge of the view: the view glides on to bring it nearer to the middle, by half of what it's off it
void editor_mode::lay_glide_to(glm::dvec3 const &Point)
{
	screen_projection const projection;
	ImVec2 screen;
	if (false == projection.project(Point, screen))
		return;
	auto const &size{ImGui::GetIO().DisplaySize};
	if (auto const inside = [](float const At, float const Size) {
		    float constexpr margin{0.15f};
		    return At >= Size * margin && At <= Size * (1.0f - margin);
	    };
	    size.x <= 0.0f || size.y <= 0.0f || (inside(screen.x, size.x) && inside(screen.y, size.y)))
		return;
	glm::dvec3 middle;
	if (false == projection.on_level(ImVec2(size.x * 0.5f, size.y * 0.5f), Point.y, middle))
		return;
	auto &tool{m_lay};
	tool.glide = glm::dvec2{Camera.Pos.x, Camera.Pos.z} + plan_of(Point - middle) * 0.5;
	tool.glide_time = ImGui::GetTime();
}

// the tracks laid between the free ends, with a jump of the curvature between two arcs told of
std::string editor_mode::laid_arcs_note(std::vector<TTrack *> const &created, editor_track::snap_target const &End) const
{
	auto const &tool{m_lay};
	std::vector<std::pair<TTrack *, bool>> run;
	if (tool.start.track != nullptr && tool.start.track->eType == tt_Normal)
		run.emplace_back(tool.start.track, tool.start.point.kind == editor_track::point_kind::end);
	for (auto *track : created)
		run.emplace_back(track, true);
	if (End.track != nullptr && End.track->eType == tt_Normal)
		run.emplace_back(End.track, End.point.kind == editor_track::point_kind::start);
	if (editor_track::curve curve; run.size() > created.size() && editor_track::analyse_curve(run, m_route.design.norms.gauge, curve) && curve.compound)
		for (std::size_t i = 1; i < curve.arcs.size(); ++i)
			if (curve.arcs[i].transition < 1.0)
				return "\n" + format(STR_C("Compound curve: R %.0f m meets R %.0f m with no transition curve between them"), curve.arcs[i - 1].radius, curve.arcs[i].radius);
	return {};
}

// what the status tells of the tracks laid: their curves, the changes of the curvature, what isn't as it should be
void editor_mode::lay_status_laid(std::vector<TTrack *> const &created, std::vector<segment_data> const &pieces, lay_line_plan const &plan, editor_track::snap_target const &End, double const length, std::string const &error, std::optional<alignment::lay_result> const &eased)
{
	auto &tool{m_lay};
	lay_told(length, created.size());
	if (false == error.empty())
		tool.status += "\n" + error;
	if (eased.has_value() && eased->compound)
		tool.status += "\n" + format(STR_C("Compound curve: R %.0f m goes on into R %.0f m through a transition curve of %.0f m"), eased->from_radius, eased->radius, eased->entry);
	// the curves next to the free ends going on from the curves of their tracks
	if (plan.shape.valid)
		for (auto const &curve : plan.shape.curves)
			if (auto const on{curve_goes_on(curve)}; false == on.empty())
				tool.status += "\n" + format(STR_C("Curve %d %s"), curve.vertex + 1, on.c_str());
	if (eased.has_value() && false == eased->note.empty())
		tool.status += "\n" + eased->note;
	for (auto const &warning : switch_exit_warnings(tool.start.track, tool.points.front(), End.track, End.position, pieces))
		tool.status += "\n" + warning;
	tool.status += laid_arcs_note(created, End);
}

// lays the line of the points clicked, see lay_finish()
class editor_mode::line_finishing
{
  public:
	line_finishing(editor_mode &Mode, editor_track::snap_target const &End) : m_mode{Mode}, m_tool{Mode.m_lay}, m_end{End} {}

	void lay()
	{
		if (lay_as_station())
			return;
		m_pieces = m_mode.lay_pieces(m_tool.points, m_tool.modes, m_end, m_length, m_error, &m_plan);
		auto const eased{m_mode.m_eased_last};
		m_tool.status_time = ImGui::GetTime();
		// a curve traced below the least radius of the track: nothing laid, the points kept to be put right
		if (m_pieces.empty() || (m_plan.traced.has_value() && m_plan.traced->refused))
		{
			refuse(m_error.empty() ? std::string{STR_C("Click at least two points")} : m_error);
			return;
		}
		if (lay_on_model())
			return;
		make_tracks();
		store();
		m_mode.lay_status_laid(m_created, m_pieces, m_plan, m_end, m_length, m_error, eased);
		tell();
		auto const end{m_created.back()->m_paths.front().points[segment_data::point::end]};
		if (m_mode.nmt_fit_laid(m_tool.history, end))
			m_tool.status += "\n" + STR("The grade line of the whole track laid in a row fitted to the terrain model, as the tracks go onto the terrain");
		m_mode.m_nmt_state.laying = false;
		m_mode.terrainModel->CheckBuried(m_mode.tracks_made_since(m_tool.history));
		WriteLog("Editor: " + m_tool.status, logtype::generic);
		auto const traced{false == m_tool.modes.empty() && m_tool.modes.back() == lay_mode::traced};
		auto const sigma{m_tool.sigmas.empty() ? 0.0 : m_tool.sigmas.back()};
		m_tool.points.clear();
		m_tool.modes.clear();
		m_tool.sigmas.clear();
		m_tool.heights.clear();
		m_tool.start = {};
		m_tool.laid_step = m_mode.history_top();
		m_mode.straight_refresh();
		if (traced && m_end.track == nullptr)
			go_on(end, sigma);
	}

  private:
	// traced on the photo from a track or into one: its turnouts laid first, the line between them after, or the crossover
	bool lay_as_station() const
	{
		if (false == m_mode.lay_traced() || m_mode.m_station_laying || m_tool.points.empty())
			return false;
		m_mode.station_templates();
		auto const station{m_mode.traced_station_of(m_tool.points)};
		if (false == station.valid || (false == station.start.has_value() && false == station.end.has_value() && false == station.crossover && station.refusal.empty()))
			return false;
		m_mode.lay_station(station, m_end);
		return true;
	}

	// nothing laid: why, the points kept to be put right, but the free end the line was to end at
	void refuse(std::string_view const Why) const
	{
		m_tool.laid_now = false;
		m_tool.status = Why;
		if (m_end.track != nullptr && false == m_tool.points.empty())
		{
			m_tool.points.pop_back();
			m_mode.lay_trim();
		}
	}

	// with the editing on the model, a line of the model: refused with the reasons, the points kept to be put right, or laid, its tracks
	// made by the model and marked as its. What it doesn't lay yet is laid the old way, told why
	bool lay_on_model()
	{
		std::vector<TTrack *> made;
		if (false == m_mode.model_lay(m_plan, m_end, made, m_oldway))
			return false;
		if (m_mode.model_refused() || made.empty())
		{
			refuse(m_mode.model_shown());
			WriteLog("Editor: " + m_tool.status, logtype::generic);
			return true;
		}
		m_mode.first_step_done(first_step::laid);
		if (m_end.track != nullptr)
			m_mode.first_step_done(first_step::join);
		m_mode.lay_told(m_length, made.size());
		m_tool.status += "\n" + m_mode.model_shown();
		for (auto const &notice : m_mode.model_notices())
			m_tool.status += "\n" + notice;
		m_mode.m_node = made.back();
		m_mode.ui()->set_node(m_mode.m_node);
		m_tool.laid = {made, m_length, {}};
		WriteLog("Editor: " + m_tool.status, logtype::generic);
		m_tool.points.clear();
		m_tool.modes.clear();
		m_tool.start = {};
		m_tool.laid_step = m_mode.history_top();
		m_mode.straight_refresh();
		return true;
	}

	void make_tracks()
	{
		m_style = m_tool.start.track != nullptr ? m_tool.start.track : m_end.track;
		if (m_style == nullptr && m_tool.copy_selected)
			m_style = m_mode.selected_track();
		// the track laid takes only its heights from the ground: the terrain is shaped under it by the buttons of the terrain model
		m_mode.m_nmt_state.laying = true;
		for (auto const &piece : m_pieces)
			m_created.push_back(m_style != nullptr ? editor_track::create_path(*m_style, piece) : editor_track::create_path(m_tool.style, piece));
		m_mode.give_own_speed(m_created);
		// the tracks of a curve traced slowed down, its transitions with it, get its speed
		if (m_plan.traced.has_value() && m_plan.shape.valid)
			for (std::size_t k = 0; k < m_plan.traced->curves.size(); ++k)
				if (auto const &curve{m_plan.traced->curves[k]}; curve.restricted)
					slow_down(static_cast<int>(k), curve.speed);
		editor_track::commit(m_created);
	}

	// the tracks along the curve of the vertex get the speed
	void slow_down(int const Vertex, double const Speed) const
	{
		// where the curve lies along the line laid with the heights
		auto from{m_plan.shape.length};
		auto to{0.0};
		for (auto const &e : m_plan.shape.elements)
			if (e.vertex == Vertex && e.kind != alignment::element_kind::straight && e.length > 1e-6)
			{
				from = std::min(from, e.chainage);
				to = std::max(to, e.chainage + e.length);
			}
		// the tracks by their middles
		for (auto *track : m_created)
			if (auto const along{alignment::project(m_plan.shape, {plan_of(bezier{track->m_paths.front()}.point(0.5))})}; false == along.empty() && along.front().chainage > from - 0.01 && along.front().chainage < to + 0.01)
				editor_track::velocity(*track, Speed);
	}

	void store() const
	{
		// the scenery keeps the design the tracks were laid by, as it is, for the plan to edit; read from the paths again it wouldn't be
		// the same, a compound curve with transitions between its arcs least of all. A track laid with no design of the line, between two
		// free ends or back from one, keeps none: the plan reads its curves when it's opened
		// with the points clicked, which the plan fits the curves to again when their transitions or cants change
		if (m_plan.shape.valid && false == m_created.empty() && false == scene::Layers.empty())
			alignment_store::store(m_plan.design, m_plan.shape, 0.0, alignment_store::layer_of(*m_created.front()), "drawn", 0.0, m_tool.points);
		// room for the steps of the fitting as well: a full history dropping the oldest ones meanwhile would move the place kept
		m_tool.history = m_mode.history_room(12);
		m_mode.push_track_snapshot({}, m_created);
		using enum first_step;
		m_mode.first_step_done(laid);
		if (m_plan.shape.valid && false == m_plan.shape.curves.empty())
			m_mode.first_step_done(bend);
		if (m_end.track != nullptr)
			m_mode.first_step_done(join);
	}

	// what was laid, told by the status and in the inspector as long as the last track stays selected
	void tell() const
	{
		if (scene::Layers.active() == null_handle && m_style == nullptr)
			m_tool.status += "\n" + STR("The scenery isn't opened for editing: new track won't be saved");
		if (false == m_oldway.empty())
			m_tool.status += "\n" + m_oldway;
		m_mode.m_node = m_created.back();
		m_mode.ui()->set_node(m_mode.m_node);
		m_tool.laid = {m_created, m_length, {}};
		if (m_plan.shape.valid)
			for (auto const &curve : m_plan.shape.curves)
				m_tool.laid.curves.emplace_back(format("%d. %s", curve.vertex + 1, label_of(curve).c_str()), alignment::meets_norms(curve, m_plan.design));
		m_tool.laid.traced = m_plan.traced;
		if (false == m_plan.traced.has_value())
			return;
		// a run alongside a track, laid exactly alongside it: told
		if (false == m_mode.m_station_laying)
			tell_alongside(m_mode.traced_station_of(m_tool.points));
		m_mode.first_step_done(first_step::trace);
		// the curves slowed down, told
		for (auto const &curve : m_plan.traced->curves)
			if (curve.restricted)
				m_tool.status += "\n" + format(STR_C("Curve R %s laid for %.0f km/h: sharper than the norms allow at %.0f km/h"), trace::radii_text(curve).c_str(), curve.speed, m_plan.design.speed);
	}
	void tell_alongside(traced_station const &Station) const
	{
		if (false == Station.valid || false == Station.alongside.has_value())
			return;
		m_tool.laid.station = Station;
		m_tool.status += "\n" + format(STR_C("Alongside %s · %.2f m (measured %.2f m)"), Station.alongside->neighbour.c_str(), std::abs(Station.alongside->spacing), std::abs(Station.alongside->measured));
	}
	std::string label_of(alignment::curve_report const &Curve) const
	{
		auto label{curve_label(Curve, m_mode.laying_norms())};
		auto const &traced{m_plan.traced};
		if (false == traced.has_value() || Curve.vertex < 0 || Curve.vertex >= static_cast<int>(traced->curves.size()) || false == traced->curves[Curve.vertex].restricted)
			return label;
		// a curve traced laid slowed down tells the speed it's laid for, not the one its arc alone would allow
		if (auto const allows{speed_of(curve_sharpest(Curve), m_mode.laying_norms())}; false == allows.empty() && label.ends_with(allows))
			label.erase(label.size() - allows.size());
		return label + format(STR_C("  (up to %.0f km/h)"), traced->curves[Curve.vertex].speed);
	}

	// traced on the photo, the line goes on from the end laid till Esc: the next click carries it on, no need to hit the end. The end
	// looked for at the height the tracks laid have there now: the grade line fitted to the terrain may have lifted or lowered it far
	void go_on(glm::dvec3 const &End, double const Sigma) const
	{
		auto const laid{ending_at(m_mode.tracks_made_since(m_tool.history), End)};
		editor_track::snap_target free;
		auto nearest{0.05};
		for (auto const &candidate : editor_track::free_ends(nullptr, kRailCategory, laid, 1.0, {}))
			if (auto const distance{plan_distance(candidate.position, laid)}; distance < nearest)
			{
				nearest = distance;
				free = candidate;
			}
		if (free.track == nullptr)
			return;
		m_tool.start = free;
		m_tool.points = {free.position};
		m_tool.modes = {lay_mode::traced};
		m_tool.sigmas = {Sigma};
		m_tool.heights = {click_heights::source::fixed};
		m_tool.continuing = true;
	}

	editor_mode &m_mode;
	lay_tool &m_tool;
	editor_track::snap_target const &m_end;
	std::vector<segment_data> m_pieces;
	lay_line_plan m_plan;
	double m_length{0.0};
	std::string m_error; // of the line, or what it's told of
	std::string m_oldway; // why it isn't a line of the model
	TTrack const *m_style{nullptr}; // the track the new ones are like
	std::vector<TTrack *> m_created;
};

void editor_mode::lay_finish(editor_track::snap_target const &End)
{
	lay_trim();
	line_finishing{*this, End}.lay();
}

void editor_mode::lay_told(double const Length, std::size_t const Tracks)
{
	auto &tool{m_lay};
	tool.status = format(STR_P("Laid %.0f m (%zu track) · Ctrl+Z undoes", "Laid %.0f m (%zu tracks) · Ctrl+Z undoes", static_cast<long long>(Tracks)), Length, Tracks);
	tool.status_time = ImGui::GetTime();
	tool.laid_now = true;
	tool.notes_open = false;
	tool.laid_step = history_top();
}

void editor_mode::lay_enter()
{
	auto &tool{m_lay};
	++tool.enters;
	// no points of a line: the tracks of the photo shown are what's to be laid
	if (tool.points.empty() && photo_tracks_enter())
		return;
	// Enter again while the line waits for the terrain under its points: laid at once, at the heights there are
	if (lay_waiting())
	{
		lay_wait_end(true);
		return;
	}
	if (false == m_typed.empty())
	{
		lay_click();
		return;
	}
	lay_trim();
	if (tool.points.empty())
		return;
	if (auto const end{tool.mouse_snap}; end.track != nullptr && glm::distance(end.position, tool.points.front()) > 1.0)
	{
		tool.points.push_back(end.position);
		tool.modes.push_back(tool.mode);
		lay_finish_on_ground(end);
		return;
	}
	if (tool.mouse_snap.track == nullptr && lay_traced() && plan_distance(tool.mouse, tool.points.back()) > 1.0 && station_end_at(tool.mouse))
	{
		station_templates();
		lay_add_point(tool.mouse, tool.mouse_height);
		lay_finish_on_ground({});
		return;
	}
	// a single point is no track: the end of the line laid last it goes on from is left by Enter, one clicked is told
	if (tool.points.size() < 2)
	{
		if (tool.continuing)
		{
			lay_cancel();
			return;
		}
		tool.status = STR_C("Click at least two points");
		tool.status_time = ImGui::GetTime();
		tool.laid_now = false;
		return;
	}
	// the laying ends with the track laid: the next click starts anew where it's made, a click on the free end left goes on from
	// it. Going on by itself, a click made elsewhere afterwards led a loop out of that end to it
	lay_finish_on_ground({});
}

void editor_mode::lay_finish_on_ground(editor_track::snap_target const &End)
{
	auto &tool{m_lay};
	lay_settle_heights();
	// the model is placed by the growing of the terrain, every half a second: the points clicked and Enter pressed sooner wait as well
	if (terrainModel->GrowsWhileLaying())
		nmt_locate();
	// a point clicked before the terrain under it came, the terrain still on its way: laid once it's there, not at the height guessed
	if (lay_terrain_coming())
	{
		tool.terrain_wait = ImGui::GetTime();
		tool.wait_end = End;
		tool.status.clear();
		WriteLog(format("Editor: the laying waits for the terrain under %zu point(s) clicked before it came", click_heights::guessed_count(tool.heights)), logtype::generic);
		return;
	}
	lay_finish(End);
}

void editor_mode::lay_wait_end(bool const Now)
{
	auto &tool{m_lay};
	if (false == lay_waiting())
		return;
	auto const waited{ImGui::GetTime() - tool.terrain_wait};
	if (false == Now && click_heights::wait_on(tool.heights, [this](std::size_t const Index) { return lay_terrain_coming_at(Index); }, waited))
		return;
	auto const end{tool.wait_end};
	tool.terrain_wait = -1.0;
	tool.wait_end = {};
	WriteLog(format("Editor: the laying waited %.1f s for the terrain under the points%s, %zu left at a guessed height", waited, Now ? ", Enter again" : "", click_heights::guessed_count(tool.heights)), logtype::generic);
	lay_finish(end);
}

void editor_mode::lay_settle_heights()
{
	auto &tool{m_lay};
	lay_trim();
	if (false == click_heights::guessed(tool.heights))
		return;
	TTrack const *style{tool.start.track};
	if (style == nullptr && tool.copy_selected)
		style = selected_track();
	auto const &points{tool.points};
	// read from above, as the cursor reads the ground: the terrain come may lie far over the height guessed
	auto const above{static_cast<double>(Global.pCamera.Pos.y)};
	auto const changed{click_heights::settle(tool.points, tool.heights, [this, style, above, &points](std::size_t const Index) {
		auto const &point{points[Index]};
		glm::dvec2 direction{0.0};
		if (Index > 0)
			direction = plan_of(point - points[Index - 1]);
		else if (Index + 1 < points.size())
			direction = plan_of(points[Index + 1] - point);
		return bed_heights({glm::dvec3{point.x, std::max(point.y, above), point.z}}, {direction}, style).front();
	})};
	if (changed > 0)
		WriteLog(format("Editor: the terrain came under %zu point(s) clicked before it, their heights taken from it", changed), logtype::generic);
}

bool editor_mode::lay_terrain_coming_at(std::size_t const Index) const
{
	auto const &tool{m_lay};
	if (Index >= tool.points.size() || false == terrainModel->GrowsWhileLaying() || false == terrainModel->Model().placed())
		return false;
	auto const &point{tool.points[Index]};
	auto const chunk{heightmap::chunk_at(point.x, point.z)};
	if (std::ranges::find(terrainModel->Pending(), chunk) != terrainModel->Pending().end())
		return true;
	// not asked for yet: the terrain grows around the cursor every half a second, within the area the terrain is downloaded for
	auto const at{plan_of(point)};
	return false == m_streamer.exists(chunk) && false == terrainModel->IsGivenUp(chunk) && in_download_area(at - glm::dvec2{1.0}, at + glm::dvec2{1.0});
}

editorSettings::lay_heights editor_mode::lay_heights_now() const
{
	// the points traced on the photo are sparse, the ground rising and falling between them; a track dragged out of a free end isn't
	// made of them, so it keeps the setting while the clicks are traced
	return click_heights::heights_for(EditorSettings.heights(), m_lay.mode == lay_mode::traced && false == m_extend.active, m_lay.heights_chosen);
}

bool editor_mode::lay_terrain_coming() const
{
	return click_heights::waiting(m_lay.heights, [this](std::size_t const Index) { return lay_terrain_coming_at(Index); });
}

void editor_mode::lay_cancel()
{
	auto &tool{m_lay};
	lay_follow_stop();
	tool.points.clear();
	tool.modes.clear();
	tool.sigmas.clear();
	tool.heights.clear();
	tool.terrain_wait = -1.0;
	tool.wait_end = {};
	tool.continuing = false;
	tool.start = {};
	tool.preview.clear();
	tool.plan = {};
	tool.status.clear();
	tool.laid_now = false;
	tool.settings_open = false;
}

std::size_t editor_mode::lay_pending() const
{
	// the end of the line laid last isn't a point clicked
	return m_lay.points.size() - (m_lay.continuing && false == m_lay.points.empty() ? 1 : 0);
}

void editor_mode::lay_escape()
{
	// a run along the photo going on is stopped where it is, what it found kept
	if (m_lay.photo_going != nullptr)
	{
		m_lay.photo_going->stop();
		return;
	}
	auto &tool{m_lay};
	if (tool.points.empty() && photo_tracks_escape())
		return;
	lay_trim();
	// the wait for the terrain under the points given up: nothing laid, the points stay, the free end reached left
	if (lay_waiting())
	{
		if (tool.wait_end.track != nullptr && false == tool.points.empty())
		{
			tool.points.pop_back();
			lay_trim();
		}
		tool.terrain_wait = -1.0;
		tool.wait_end = {};
		tool.status = STR_C("Not laid: the points stay, Enter lays them");
		tool.status_time = ImGui::GetTime();
		return;
	}
	// the points clicked are no track yet and nothing brings them back: a slip of Esc only warns, the second one drops them
	auto const pending{lay_pending()};
	if (tool.points.size() < 2 || (tool.continuing && tool.points.size() < 2) || ImGui::GetTime() - tool.escape_time < 3.0)
	{
		lay_cancel();
		tool.escape_time = -100.0;
		return;
	}
	tool.escape_time = ImGui::GetTime();
	tool.status = format(STR_P("Esc again drops the point not laid, Enter lays it", "Esc again drops the %zu points not laid, Enter lays them", static_cast<long long>(pending)), pending);
	tool.status_time = tool.escape_time;
}

void editor_mode::lay_after_history(bool const Undo)
{
	auto const &tool{m_lay};
	if (tool.points.empty())
		return;
	if (false == Undo)
	{
		lay_cancel();
		return;
	}
	// the free end the points go on from taken back
	if (tool.start.track != nullptr && tool.start.track->m_editorremoved)
		lay_cancel();
}

void editor_mode::lay_back()
{
	auto &tool{m_lay};
	lay_trim();
	tool.terrain_wait = -1.0;
	tool.wait_end = {};
	// a run along the photo goes back whole: the points it added
	if (auto &runs{tool.photo_runs}; false == runs.empty() && runs.back().first + runs.back().count == tool.points.size() && runs.back().first >= 1)
	{
		auto const keep{runs.back().first};
		tool.points.resize(keep);
		tool.modes.resize(keep);
		tool.sigmas.resize(keep);
		tool.heights.resize(keep);
		runs.pop_back();
		return;
	}
	// the points not laid yet, the last one first; the tracks laid go back with Ctrl+Z
	if (tool.points.size() > 1)
	{
		tool.points.pop_back();
		tool.modes.pop_back();
		tool.sigmas.pop_back();
		tool.heights.pop_back();
		return;
	}
	tool.points.clear();
	tool.modes.clear();
	tool.sigmas.clear();
	tool.heights.clear();
	tool.continuing = false;
	tool.start = {};
}

namespace
{

// the angle of a crossing (1:n, to either side of the axis and either way along it) put in place of Angle when it's nearer to the
// one asked for. returns: the n of the crossing taken, 0 for none
double nearest_skew(double const Relative, double &Angle)
{
	double ratio{0.0};
	// the ways along the axis, with the sides of it
	std::array<std::pair<double, double>, 4> const ways{{{0.0, -1.0}, {0.0, 1.0}, {glm::pi<double>(), -1.0}, {glm::pi<double>(), 1.0}}};
	for (auto const n : kSkewRatios)
		for (auto const &[base, side] : ways)
		{
			auto const candidate{base + side * std::atan(1.0 / n)};
			if (std::abs(std::remainder(Relative - candidate, 2.0 * glm::pi<double>())) < std::abs(std::remainder(Relative - Angle, 2.0 * glm::pi<double>())))
			{
				Angle = candidate;
				ratio = n;
			}
		}
	return ratio;
}

} // namespace

glm::dvec3 editor_mode::lay_angle_snap(glm::dvec3 const &Mouse, std::string &Label) const
{
	Label.clear();
	auto const &last{m_lay.points.back()};
	glm::dvec2 const offset{Mouse.x - last.x, Mouse.z - last.z};
	auto const length{glm::length(offset)};
	if (length < 1.0)
		return Mouse;
	auto const leaving{m_lay.start.track != nullptr ? -plan_of(m_lay.start.direction) : glm::dvec2{0.0}};
	glm::dvec2 reference{glm::length(leaving) > 1e-6 ? glm::normalize(leaving) : glm::dvec2{0.0, 1.0}};
	auto const step{glm::radians(15.0)};
	auto angle{std::round(signed_angle(reference, offset / length) / step) * step};
	if (auto const *axis{skew_reference(last, Mouse, kSkewReach)})
	{
		auto const &path{axis->m_paths.front()};
		reference = glm::normalize(plan_of(path.points[segment_data::point::end] - path.points[segment_data::point::start]));
		auto const relative{signed_angle(reference, offset / length)};
		angle = std::round(relative / step) * step;
		auto const ratio{nearest_skew(relative, angle)};
		auto const name{name_of(*axis)};
		auto const degrees{glm::degrees(std::abs(std::remainder(angle, glm::pi<double>())))};
		if (ratio > 0.0)
		{
			Label = format(STR_C("1:%g to %s"), ratio, name.c_str());
		}
		else if (degrees < 0.1)
		{
			Label = format(STR_C("parallel to %s"), name.c_str());
		}
		else
		{
			Label = format(STR_C("%.0f deg to %s"), degrees, name.c_str());
		}
	}
	auto const heading{turned(reference, angle) * length};
	return {last.x + heading.x, Mouse.y, last.z + heading.y};
}

namespace
{
// how far the axis of a straight track is from where a straight laid begins, no farther than Reach, or how far along the straight it
// crosses it; leg: the way of the straight laid, of the length; none for a track too short to have a direction
std::optional<double> skew_distance(TTrack const &Track, glm::dvec2 const &from, glm::dvec2 const &leg, double const length, double const Reach)
{
	auto const &path{Track.m_paths.front()};
	auto const a{plan_of(path.points[segment_data::point::start])};
	auto const axis{plan_of(path.points[segment_data::point::end]) - a};
	auto const span{glm::length(axis)};
	if (span < 1.0)
		return std::nullopt;
	auto const along{std::clamp(glm::dot(from - a, axis) / span, 0.0, span)};
	auto distance{glm::distance(from, a + axis / span * along)};
	if (distance > Reach)
		distance = std::numeric_limits<double>::max();
	if (auto const determinant{cross(leg, axis)}; length > 1.0 && std::abs(determinant) > 1e-9)
	{
		auto const t{cross(a - from, axis) / determinant};
		auto const u{cross(a - from, leg) / determinant};
		if (t >= 0.0 && t <= 1.0 && u >= 0.0 && u <= 1.0)
			distance = std::min(distance, t * length);
	}
	return distance;
}
} // namespace

TTrack const *editor_mode::skew_reference(glm::dvec3 const &From, glm::dvec3 const &To, double const Reach) const
{
	auto const from{plan_of(From)};
	auto const leg{plan_of(To) - from};
	auto const length{glm::length(leg)};
	TTrack const *nearest{nullptr};
	auto best{std::numeric_limits<double>::max()};
	auto const consider = [this, &nearest, &best, &from, &leg, length, Reach](TTrack const *track) {
		if (track == nullptr || track->eType != tt_Normal || track->m_editorremoved || (track->iCategoryFlag & 15) != kRailCategory || track->m_paths.size() != 1 ||
		    false == editor_track::is_straight(*track, m_straights.tolerance))
			return;
		if (auto const distance{skew_distance(*track, from, leg, length, Reach)}; distance.has_value() && *distance < best)
		{
			best = *distance;
			nearest = track;
		}
	};
	for (auto const *section : simulation::Region->sections((From + To) * 0.5, static_cast<float>(std::min(0.5 * length + Reach, 2000.0))))
		for (auto const &cell : section->m_cells)
			for (auto const *track : cell.m_directories.paths)
				consider(track);
	return nearest;
}

track_hover editor_mode::split_spot() const
{
	auto const *selected{selected_track()};
	if (selected == nullptr || ui()->mode() != nodebank_panel::TRACK || ImGui::GetIO().WantCaptureMouse)
		return {};
	return track_under_cursor(selected, 20.0f);
}

void editor_mode::route_drop()
{
	// the lay, extend and join tools take their norms from here: emptied with the line, they'd go back to the defaults unseen
	auto const norms{m_route.design.norms};
	m_route = {};
	m_route.design.norms = norms;
	m_route.design.speed = setup_now().speed;
}

alignment::limits editor_mode::laying_norms() const
{
	auto norms{m_route.design.norms};
	norms.checked = true;
	return norms;
}

alignment::transition_shape editor_mode::laying_shape() const
{
	return m_route.design.shape;
}

editor_track::path_style const &editor_mode::laying_style() const
{
	return m_lay.style;
}

void editor_mode::laying(bool const Under)
{
	m_nmt_state.laying = Under;
}

std::uint64_t editor_mode::history_top() const
{
	return m_history.empty() ? 0 : m_history.back().serial;
}

editor_mode::lay_state editor_mode::lay_panel_state() const
{
	using enum lay_state;
	if (m_extend.active)
		return extending;
	// the line laid just now goes on from its end: told as laid till another point is clicked
	if (m_lay.continuing && m_lay.points.size() == 1 && m_lay.laid_now && m_lay.laid_step == history_top())
		return laid;
	if (false == m_lay.points.empty())
		return clicking;
	if (m_lay.laid_now && m_lay.laid_step == history_top())
		return laid;
	return ready;
}

namespace
{

// the speed an arc lets the trains through at, in steps of 5 km/h as the labels tell it
double arc_speed(double const Radius, alignment::limits const &Norms)
{
	return Radius > 0.0 ? std::floor(alignment::speed_limit(Radius, Norms) / 5.0) * 5.0 : 0.0;
}

// the length of the pieces and the radius of the sharpest arc among them, the one of the layout eased in its place where there's one
std::pair<double, double> pieces_measure(std::vector<segment_data> const &Pieces, std::optional<alignment::lay_result> const &Eased)
{
	double length{0.0};
	double radius{0.0};
	for (auto const &piece : Pieces)
	{
		length += bezier{piece}.plan_length();
		if (auto const r{piece_plan_radius(piece)}; r >= 0.5 && (radius == 0.0 || r < radius))
			radius = r;
	}
	if (Eased.has_value() && false == Eased->pieces.empty())
		radius = Eased->radius;
	return {length, radius};
}

// the leg the cursor draws as a curve: its radius, the speed it lets the trains through at, the sign of a warning where that's below
// the norms
std::string curve_leg(std::string const &Radii, double const Speed, bool const Meets)
{
	auto text{Speed > 0.0 ? format(STR_C("curve R %s m · up to %.0f km/h"), Radii.c_str(), Speed) : format(STR_C("curve R %s m"), Radii.c_str())};
	if (false == Meets)
		text += editor_flow::kWarningMark;
	return text;
}

std::string first_line(std::string_view const Text)
{
	return std::string{Text.substr(0, Text.find('\n'))};
}

// the line of the text the cursor shows told to join the track, at the end of the first of them
void add_joined(std::vector<std::string> &Lines, std::string const &Joins)
{
	if (Lines.empty())
		Lines.push_back(Joins);
	else
		Lines.front() += " · " + Joins;
}

} // namespace

editor_mode::lay_quality editor_mode::lay_quality_now() const
{
	auto const &lay{m_lay};
	auto const norms{laying_norms()};
	lay_quality quality;
	auto const [from, to]{laying_ends()};
	quality.speed = design_speed(from, to);
	if (false == m_extend.active && lay.plan.shape.valid && false == lay.preview.empty())
	{
		quality.length = lay.preview_length;
		quality.speed = lay.plan.design.speed;
		for (auto const &curve : lay.plan.shape.curves)
		{
			// a curve traced slowed down is laid for its speed
			auto speed{arc_speed(curve_sharpest(curve), norms)};
			if (lay.plan.traced.has_value() && curve.vertex >= 0 && curve.vertex < static_cast<int>(lay.plan.traced->curves.size()) && lay.plan.traced->curves[curve.vertex].restricted)
				speed = std::min(speed, lay.plan.traced->curves[curve.vertex].speed);
			quality.slowest = quality.curves == 0 ? speed : std::min(quality.slowest, speed);
			++quality.curves;
			if (false == alignment::meets_norms(curve, lay.plan.design))
				++quality.below;
		}
	}
	else
	{
		auto const [length, radius]{pieces_measure(m_extend.active ? extend_preview() : lay.preview, m_eased_last)};
		quality.length = m_extend.active ? length : lay.preview_length;
		if (radius > 0.0)
		{
			quality.curves = 1;
			quality.slowest = arc_speed(radius, norms);
			quality.below = quality.slowest > 0.0 && quality.slowest < quality.speed ? 1 : 0;
		}
	}
	quality.valid = quality.length > 0.0;
	return quality;
}

std::string editor_mode::lay_settings_summary() const
{
	auto const &lay{m_lay};
	std::string text{STR_C("Bends")};
	if (lay.mode == lay_mode::traced)
		text = STR_C("From the photo");
	else if (lay.mode == lay_mode::curve)
		text = STR_C("Curve");
	auto const [from, to]{laying_ends()};
	text += format(" · %.0f km/h", design_speed(from, to));
	static std::array<char const *, 3> constexpr heights{"along the ground", "through the points", "level"};
	return text + " · " + STR_C(heights[static_cast<std::size_t>(std::clamp(static_cast<int>(lay_heights_now()), 0, 2))]);
}

std::vector<std::string> editor_mode::lay_leg() const
{
	auto const &lay{m_lay};
	auto const norms{laying_norms()};
	std::vector<std::string> lines;
	// traced on the photo: what the line ends with, and the point clicked last where the line couldn't follow it
	if (lay.plan.traced.has_value() && lay.plan.shape.valid)
	{
		auto const &traced{*lay.plan.traced};
		if (auto const &shape{lay.plan.shape}; false == shape.elements.empty() && shape.elements.back().kind == alignment::element_kind::straight && false == lay.points.empty())
			lines.push_back(format(STR_C("straight %.0f m"), shape.elements.back().length));
		else if (false == traced.curves.empty())
			lines.push_back(traced_label(traced.curves.back()));
		if (false == traced.misfit.empty() && traced.misfit.back() != 0)
			lines.emplace_back(STR_C("doesn't fit - Backspace takes it back"));
		return lines;
	}
	if (lay.plan.shape.valid)
	{
		// the straight the cursor is at the end of, and the curve of the last bend before it
		auto const &shape{lay.plan.shape};
		if (false == shape.elements.empty() && shape.elements.back().kind == alignment::element_kind::straight)
			lines.push_back(format(STR_C("straight %.0f m"), shape.elements.back().length));
		if (false == shape.curves.empty())
		{
			auto const &curve{shape.curves.back()};
			lines.push_back(curve_leg(curve_radii(curve), arc_speed(curve_sharpest(curve), norms), alignment::meets_norms(curve, lay.plan.design)));
		}
		return lines;
	}
	if (lay.preview.empty())
		return lines;
	if (auto const radius{pieces_measure(lay.preview, m_eased_last).second}; radius > 0.0)
	{
		auto const [from, to]{laying_ends()};
		auto const speed{arc_speed(radius, norms)};
		lines.push_back(curve_leg(format("%.0f", radius), speed, speed <= 0.0 || speed >= design_speed(from, to)));
	}
	else
		lines.push_back(format(STR_C("straight %.0f m"), lay.preview_length));
	return lines;
}

std::string editor_mode::extend_leg(double const Length, double const Radius, TTrack const *Joined, bool const Warned) const
{
	auto const speed{arc_speed(Radius, laying_norms())};
	auto text{Radius > 0.0 ? curve_leg(format("%.0f", Radius), speed, false == Warned && (speed <= 0.0 || speed >= design_speed(m_extend.track, Joined))) : format(STR_C("straight %.0f m"), Length)};
	if (Radius <= 0.0 && Warned)
		text += editor_flow::kWarningMark;
	if (Joined != nullptr)
		text += " · " + format(STR_C("joins %s"), name_of(*Joined).c_str());
	// the shape of a curve, of the layout chosen or of the join; a straight says it all
	if (Radius <= 0.0)
		return text;
	return text + "\n" + first_line(track_shaping(Joined != nullptr));
}

std::string editor_mode::lay_error() const
{
	auto const &lay{m_lay};
	// a line traced refused, a curve below the least radius of the track, is told as one which can't be laid
	if (lay.plan.traced.has_value() && lay.plan.traced->refused)
		return lay.preview_error;
	// a line of a design laid with the norms broken is told so by its curves, in orange, and by the badge of the panel
	if (lay.preview_error.empty() || (false == lay.preview.empty() && lay.plan.shape.valid))
		return {};
	return lay.preview_error;
}

std::string editor_mode::lay_readout() const
{
	auto const &lay{m_lay};
	auto const now{ImGui::GetTime()};
	std::vector<std::string> lines;
	if (lay.points.empty())
		lines.emplace_back(lay.mouse_snap.track != nullptr ? STR_C("goes on from this end of the track") : STR_C("start"));
	else
		lines = lay_leg();
	// where the leg ends: the free end it joins, the shape of the track joined to it
	if (false == lay.points.empty() && lay.mouse_snap.track != nullptr)
		add_joined(lines, format(STR_C("joins %s"), name_of(*lay.mouse_snap.track).c_str()));
	if (lay.points.size() == 1 && lay.mouse_snap.track != nullptr)
		lines.push_back(first_line(track_shaping(lay.start.track != nullptr)));
	if (auto const error{lay_error()}; false == error.empty())
		lines.push_back(first_line(error));
	if (lay.photo_going != nullptr)
		lines.push_back(format(STR_C("following the track on the photo: %.0f m · Esc stops"), lay.photo_going->along.load()));
	// the run along the photo made last, its points the last ones: how far it went and why it ended, by the cursor too
	if (false == lay.photo_runs.empty() && lay.photo_runs.back().first + lay.photo_runs.back().count == lay.points.size())
		lines.push_back(photo_run_text(lay.photo_runs.back()));
	// tracing the photo: the cursor on the axis of the track seen on it, as well as it's known, or where it is with Alt
	if (lay.photo.has_value())
		lines.push_back(format(STR_C("axis of the track on the photo ± %.0f cm"), std::max(1.0, std::round(lay.photo->sigma * 100.0))));
	else if (lay.photo_free)
		lines.push_back(lay.photo_axes ? STR("not snapped to the photo (Alt)") : STR("not snapped to the photo"));
	if (lay_steps_angle() && false == lay.points.empty())
	{
		auto const offset{plan_of(lay.mouse - lay.points.back())};
		auto const degrees{std::fmod(glm::degrees(std::atan2(offset.x, offset.y)) + 360.0, 360.0)};
		lines.push_back(lay.skew.empty() ? format(STR_C("azimuth %.0f deg"), degrees) : lay.skew);
	}
	// the warning of the first Esc leads, where it's read first; what was laid, and what Tab switched to, a while after
	if (now - lay.escape_time < 3.0)
		lines.insert(lines.begin(), first_line(lay.status));
	else if (false == lay.status.empty() && now - lay.status_time < 4.0)
		lines.push_back(first_line(lay.status));
	if (false == lay.hint.empty() && now - lay.hint_time < 4.0)
		lines.push_back(lay.hint);
	return lines_of(lines);
}

namespace
{

// how far a curve traced is from the points clicked along it: green within 10 cm, yellow within 30 cm, red farther
ImU32 departure_colour(double const Departure)
{
	if (Departure <= 0.1)
		return IM_COL32(90, 220, 110, 255);
	if (Departure <= 0.3)
		return IM_COL32(255, 200, 60, 255);
	return IM_COL32(255, 90, 70, 255);
}

} // namespace

// a texture of the new track: its picture, larger under the cursor, and the list to pick another one from
void editor_mode::render_lay_texture(int const Kind, char const *Label, std::string &Value, float const column)
{
	ImGui::PushID(Kind);
	ImGui::AlignTextToFramePadding();
	ImGui::TextUnformatted(Label);
	ImGui::SameLine(column);
	auto const side{ImGui::GetFrameHeight()};
	auto const corner{ImGui::GetCursorScreenPos()};
	if (auto const image{Value.empty() || Value == "none" ? 0 : track_texture_image(Kind, Value)}; image != 0)
	{
		ImGui::Image(static_cast<ImTextureID>(image), ImVec2(side, side), ImVec2(0, 1), ImVec2(1, 0));
		if (ImGui::IsItemHovered())
		{
			auto const big{std::round(ImGui::GetFontSize() * 14.0f)};
			ImGui::BeginTooltip();
			ImGui::Image(static_cast<ImTextureID>(image), ImVec2(big, big), ImVec2(0, 1), ImVec2(1, 0));
			ImGui::TextUnformatted(Value.c_str());
			ImGui::EndTooltip();
		}
	}
	else
	{
		ImGui::Dummy(ImVec2(side, side));
		ImGui::GetWindowDrawList()->AddRect(corner, ImVec2(corner.x + side, corner.y + side), ImGui::GetColorU32(ImGuiCol_Border));
	}
	ImGui::SameLine(0.0f, 4.0f);
	ImGui::SetNextItemWidth(-FLT_MIN);
	ImGui::SetNextWindowSizeConstraints(ImVec2(ImGui::GetFontSize() * 36.0f, 0.0f), ImVec2(FLT_MAX, FLT_MAX));
	auto const slash{Value.find_last_of('/')};
	std::string preview{Value};
	if (Value.empty() || Value == "none")
		preview = STR_C("No texture");
	else if (slash != std::string::npos)
		preview = Value.substr(slash + 1);
	if (ImGui::BeginCombo("##texture", preview.c_str(), ImGuiComboFlags_HeightLargest))
	{
		if (std::string chosen; track_texture_picker(Kind, Value, false, chosen))
		{
			Value = chosen;
			ImGui::CloseCurrentPopup();
		}
		ImGui::EndCombo();
	}
	item_tooltip(Kind == 0 ? "Texture of the rails.\nA material dragged from the texture browser can be dropped here" : "Texture of the trackbed (ballast) under the rails.\nA material dragged from the texture browser can be dropped here");
	if (std::string dropped; MaterialDrop(dropped))
		Value = dropped;
	ImGui::PopID();
}

// the look of the new track: textures chosen here, or the ones of the selected track
void editor_mode::render_lay_look()
{
	auto &tool{m_lay};
	ImGui::TextDisabled("%s", STR_C("Look of the new track"));
	if (int source{tool.copy_selected ? 1 : 0};
	    segmented("laylook", source,
	              {{0, STR_C("These textures"), "The rails and the trackbed chosen below.\nA track started or finished at a free end always takes them from the track it joins"},
	               {1, STR_C("Like the selected one"), "Takes the textures and the other parameters from the selected track.\nA track started or finished at a free end always takes them from the track it joins"}}))
		tool.copy_selected = source == 1;
	if (false == tool.copy_selected)
	{
		auto const column{std::round(ImGui::GetCursorPosX() + std::max(ImGui::CalcTextSize(STR_C("Rails")).x, ImGui::CalcTextSize(STR_C("Trackbed")).x) + ImGui::GetStyle().ItemSpacing.x)};
		render_lay_texture(0, STR_C("Rails"), tool.style.rail, column);
		render_lay_texture(1, STR_C("Trackbed"), tool.style.ballast, column);
	}
}

void editor_mode::render_lay_ui()
{
	auto &tool{m_lay};
	// the tracks of the photo looked for or shown: nothing else to do in the tool till they're laid or dropped
	if (m_photo_tracks != nullptr && tool.points.empty())
	{
		render_photo_tracks();
		return;
	}
	// digitizing without the photo there's nothing to click on: it's shown first
	if (m_track_tab == track_tab::trace && false == m_orthophoto.enabled() && tool.points.empty())
	{
		editor_flow::step_line(STR_C("The tracks are taken over from the aerial photo"), STR_C("For a track of your own use Lay track"));
		if (main_button(STR_C("Show the photo"), ImVec2(-1.0f, 0.0f)))
			choose_orthophoto(true);
		item_tooltip("The aerial photo of geoportal.gov.pl under the scenery, shown or hidden in this scenery");
		render_digitize_scenery();
		return;
	}
	auto const state{lay_panel_state()};
	render_lay_step(state);
	render_lay_snapping();
	terrainModel->RenderOfferLine();
	if (state == lay_state::clicking || state == lay_state::extending)
	{
		render_lay_quality();
		if (state == lay_state::clicking)
			render_lay_buttons();
		// the settings as the line of their summary while the points are clicked: it opens them
		auto const [from, to]{laying_ends()};
		if (auto const speed{from != nullptr || to != nullptr ? design_speed_of(from, to) : std::string{}};
		    editor_flow::summary_line("##laysettings", lay_settings_summary(), tool.settings_open, speed.c_str()))
			tool.settings_open = !tool.settings_open;
		if (tool.settings_open)
			render_lay_settings();
		render_lay_status(state);
		// the details under it all: opened, they don't push the buttons out of the panel
		if (tool.details_open)
			render_lay_details();
		return;
	}
	// the line laid just now, told in one line over the settings
	if (state == lay_state::laid)
		render_lay_status(state);
	tool.settings_open = false;
	tool.details_open = false;
	if (lay_traced())
		render_photo_tracks();
	render_lay_settings();
	if (state != lay_state::laid)
		render_lay_status(state);
	if (m_track_tab == track_tab::trace)
		render_digitize_scenery();
}

// what the cursor keeps to while the points are clicked, always in sight
void editor_mode::render_lay_snapping()
{
	auto &tool{m_lay};
	ImGui::TextDisabled("%s", STR_C("The cursor keeps to"));
	if (lay_traced())
	{
		if (int axes{tool.photo_axes ? 0 : 1}; segmented("laysnap", axes,
		                                                {{0, STR_C("The track on the photo"), "The point goes onto the middle of the track seen on the photo near the cursor; Alt held: where the cursor is"},
		                                                 {1, STR_C("Nothing"), "The point is where you click; Alt held: onto the track seen on the photo"}}))
			tool.photo_axes = axes == 0;
	}
	else if (int steps{tool.angle_steps ? 1 : 0}; segmented("laysnap", steps,
	                                                       {{0, STR_C("Nothing"), "The straights go any way you click; Alt held: in steps of 15 degrees"},
	                                                        {1, STR_C("Steps of 15 degrees"), "The straights go in steps of 15 degrees, or at the angle of a switch, 1:9 and the like, to a straight track; Alt held: any way"}}))
		tool.angle_steps = steps == 1;
}

// the tracks the scenery has already, read as straights, arcs and transition curves
void editor_mode::render_digitize_scenery()
{
	auto const open{ImGui::CollapsingHeader(STR_C("The tracks already in the scenery"))};
	item_tooltip("Keeps the plan of all the lines of the scenery as straights, arcs and transition curves, so the tools can edit them");
	if (false == open)
		return;
	ImGui::PushTextWrapPos(0.0f);
	ImGui::TextDisabled("%s", STR_C("Keeps the plan of the lines in the scenery as straights, arcs and transitions, so the tools can edit them; the paths stay as they are"));
	ImGui::PopTextWrapPos();
	if (ImGui::Button(STR_C("Digitize all the tracks")))
		digitize_all();
	item_tooltip("Every line of the scenery not digitized yet is kept in it with its straights, arcs and transition curves, the way the drawn tracks are kept; the paths stay as they are");
	ImGui::SameLine();
	if (ImGui::Button(STR_C("Digitize the scenery")))
		digitize_scenery(true);
	item_tooltip("All at once: the lines, the switches with their types out of the catalogue (or the size measured from their shape), the crossovers as connections of switches and the signals, signs, poles and catenary bound to the tracks. The paths and the objects stay as they are, the scenery keeps it on save");
}

void editor_mode::render_lay_step(lay_state const State) const
{
	auto const traced{m_lay.mode == lay_mode::traced};
	auto const *next{STR_C("Click the next bends")};
	if (traced)
		next = STR_C("Click along the middle of the track on the photo: every 100-300 m on straights, closer on curves. Enter lays");
	else if (m_lay.mode == lay_mode::curve)
		next = STR_C("Click points along the curve; it ends at the last one");
	if (lay_waiting())
	{
		editor_flow::step_line(STR_C("Waiting for the terrain under the points..."), STR_C("Esc cancels · Enter lays without waiting"));
		return;
	}
	switch (State)
	{
	case lay_state::extending: editor_flow::step_line(STR_C("Drag to lay from the end; let go to lay it")); break;
	case lay_state::clicking:
		editor_flow::step_line(next,
		                       m_lay.points.size() > 1 ? STR_C("Enter lays · Backspace takes back a point · Esc drops") : STR_C("Backspace takes back the point · Esc drops"));
		break;
	case lay_state::laid:
		if (m_lay.continuing)
		{
			editor_flow::step_line(STR_C("Click on along the track to go on with it; Esc ends the line"));
			break;
		}
		[[fallthrough]];
	default:
		if (traced)
			editor_flow::step_line(STR_C("Click along the middle of the track on the photo: every 100-300 m on straights, closer on curves. Enter lays"),
			                       STR_C("A click on a track starts the line with a turnout into it, the last one on a track ends it with one"));
		else
			editor_flow::step_line(STR_C("Click on the ground or at a free end of a track"));
		break;
	}
}

// the radii of a curve traced; how far the points clicked are from it is among the details of the line
void editor_mode::render_lay_radii()
{
	auto &tool{m_lay};
	segmented("layradii", tool.radii,
	          {{0, STR_C("Auto"), "As few radii as follow the points, up to three"}, {1, STR_C("1 R"), "One radius"}, {2, STR_C("2 R"), "A compound curve of two radii"}, {3, STR_C("3 R"), "A compound curve of three radii"}});
	ImGui::Checkbox(STR_C("Two curves with a straight between them, where the points show one"), &tool.straights_between);
	item_tooltip("The points along the curve may make two curves, turning the same way or not, with a straight between them, where these follow the points much closer than one curve");
}

void editor_mode::render_lay_settings()
{
	auto &tool{m_lay};
	// the shape, what it makes of the points under the question mark beside it
	if (false == lay_traced() && ImGui::BeginTable("##layshape", 2, ImGuiTableFlags_SizingStretchProp))
	{
		ImGui::TableSetupColumn("##choice", ImGuiTableColumnFlags_WidthStretch);
		ImGui::TableSetupColumn("##why", ImGuiTableColumnFlags_WidthFixed);
		ImGui::TableNextColumn();
		constexpr std::array shapes{lay_mode::straights, lay_mode::curve};
		if (int mode{static_cast<int>(std::ranges::find(shapes, tool.mode) - shapes.begin())};
		    segmented("laymode", mode,
		              {{0, STR_C("Bends"), "Each point clicked is a bend of the straights: the bend eased with two transition curves meeting, with no cant, of a large radius; where they don't fit, an arc with the transitions and the cant of the norms, as large as fits"},
		               {1, STR_C("Curve"), "Click points along the curve you want, a half circle or more too: the curve, compound or with a straight in it, is fitted to them and ends at the last one, heading as they do there. It comes from the straight before it, of the points clicked before or of the free end, and goes on with the curve of a free end, a switch too, where the points turn its way"}}) &&
		    shapes[static_cast<std::size_t>(mode)] != tool.mode)
			lay_choose_mode(shapes[static_cast<std::size_t>(mode)]);
		ImGui::TableNextColumn();
		if (ImGui::SmallButton("?##layshape"))
		{
			m_first_steps_open = true;
			m_tutorial_goto = "Radius of the curves at the bends";
		}
		if (ImGui::IsItemHovered())
		{
			ImGui::BeginTooltip();
			ImGui::PushTextWrapPos(std::round(ImGui::GetFontSize() * 30.0f));
			ImGui::TextUnformatted(STR_C("The largest radius that fits between your points is taken: two transition curves meeting, with no cant, from 6000 m down to 2000 m, and below that an arc with the transitions and the cant of the norms"));
			ImGui::TextDisabled("%s", STR_C("What it is: the lesson of the tutorial"));
			ImGui::PopTextWrapPos();
			ImGui::EndTooltip();
		}
		ImGui::EndTable();
	}
	if (tool.mode == lay_mode::curve)
		render_lay_radii();
	// the name on the left of the field, as in the inspector, the values to pick with a click under it
	if (begin_fields("##layspeed"))
	{
		field_row("Speed (km/h)");
		ImGui::DragScalar("##velocity", ImGuiDataType_Double, &tool.style.velocity, 1.0f, nullptr, nullptr, "%.0f");
		item_tooltip("Speed limit of the new paths, and the design speed of the transition curves and of the cant; the speed of the track joined comes first, and none higher than the radius allows");
		ImGui::EndTable();
	}
	ImGui::BeginGroup();
	value_chips("speeds", tool.style.velocity, {40.0, 60.0, 80.0, 100.0, 120.0, 160.0}, "%.0f");
	ImGui::EndGroup();
	item_tooltip("Common speeds in km/h: a click sets the speed of the new track");
	tool.style.velocity = std::clamp(tool.style.velocity, 0.0, 400.0);
	if (auto const [from, to]{laying_ends()}; from != nullptr || to != nullptr)
		ImGui::TextDisabled("%s", design_speed_of(from, to).c_str());
	ImGui::TextDisabled("%s", STR_C("Height of the track on the ground"));
	if (int heights{static_cast<int>(lay_heights_now())};
	    segmented("layheights", heights,
	              {{0, STR_C("Fitted"), "The grades fitted to the ground as Tracks onto the terrain fits them: vertical curves of the norms, the bumps of the ground gone past; the terrain is left as it is. On the terrain model the whole track laid in a row is fitted again at each click"},
	               {1, STR_C("Point to point"), "Each bend of the straights clicked at the height of the ground, an even grade between them: the grade changes only at the bends. A curve traced, or bends clicked close along a curve, goes at an even grade from one end of it to the other"},
	               {2, STR_C("Flat"), "The track goes on at the height it's laid from, whatever the ground; the first point on the ground"}}))
	{
		EditorSettings.heights(static_cast<editorSettings::lay_heights>(heights));
		EditorSettings.save();
		tool.heights_chosen = true;
	}
	render_lay_more();
}

void editor_mode::render_lay_quality()
{
	auto &tool{m_lay};
	auto const quality{lay_quality_now()};
	if (false == quality.valid)
		return;
	// the length, the curves and the slowest of them in a line, the norms as a badge; the curves one by one and what they break in the
	// details it opens
	auto line{quality.curves == 0 ? format(STR_C("Length %.0f m · straight"), quality.length)
	                              : format(STR_P("Length %.0f m · %zu curve", "Length %.0f m · %zu curves", static_cast<long long>(quality.curves)), quality.length, quality.curves)};
	if (quality.curves > 0 && quality.slowest > 0.0)
		line += format(STR_C(" · slowest %.0f km/h"), quality.slowest);
	ImGui::TextWrapped("%s", line.c_str());
	auto const badge{quality.below == 0 ? std::string{STR_C("meets the norms")}
	                                    : format(STR_P("%zu curve below the norms for %.0f km/h", "%zu curves below the norms for %.0f km/h", static_cast<long long>(quality.below)), quality.below, quality.speed)};
	editor_flow::quality_badge("##layquality", badge.c_str(), quality.below == 0, STR_C("details"), tool.details_open);
}

namespace
{

// the warnings about the curve of the vertex, a line each
std::string notes_on(std::vector<std::string> const &Warnings, int const Vertex)
{
	std::string result;
	auto const tag{format(STR_C("Vertex %zu"), static_cast<std::size_t>(Vertex + 1)) + ":"};
	for (auto const &note : Warnings)
		if (note.starts_with(tag))
			result += (result.empty() ? "" : "\n") + note;
	return result;
}

} // namespace

// the curves one by one, those below the norms in the colour of a warning: they're laid all the same; what each breaks, and what its
// label says, by the cursor over it
void editor_mode::render_lay_curves(lay_line_plan const &plan) const
{
	auto const &tool{m_lay};
	for (auto const &curve : plan.shape.curves)
	{
		auto const text{format("%d. %s", curve.vertex + 1, curve_label(curve, laying_norms()).c_str())};
		if (alignment::meets_norms(curve, plan.design))
			ImGui::TextUnformatted(text.c_str());
		else
			ImGui::TextColored(ui_style::Ink(editor_flow::kBelow), "%s", text.c_str());
		if (false == ImGui::IsItemHovered())
			continue;
		auto const notes{notes_on(plan.shape.warnings, curve.vertex)};
		ImGui::BeginTooltip();
		ImGui::PushTextWrapPos(std::round(ImGui::GetFontSize() * 32.0f));
		ImGui::TextUnformatted(notes.empty() ? STR_C("Meets the norms for the speed") : notes.c_str());
		ImGui::TextDisabled("%s", STR_C("R: radius, L: transition curve (m), h: cant (mm)"));
		ImGui::PopTextWrapPos();
		ImGui::EndTooltip();
	}
	// what the curves break, in the words of the norms, and what else the line shown was told
	for (auto const &note : plan.shape.warnings)
		ImGui::TextColored(ui_style::Ink(editor_flow::kBelow), "%s", note.c_str());
	if (false == tool.preview_error.empty() && tool.preview_error != lines_of(plan.shape.warnings))
		ImGui::TextColored(ui_style::Ink(editor_flow::kBelow), "%s", tool.preview_error.c_str());
	if (false == plan.shape.curves.empty())
	{
		if (auto const on{curve_goes_on(plan.shape.curves.front())}; false == on.empty())
			ImGui::TextDisabled("%s", on.c_str());
		if (auto const on{curve_goes_on(plan.shape.curves.back())}; plan.shape.curves.size() > 1 && false == on.empty())
			ImGui::TextDisabled("%s", on.c_str());
	}
	// how close a curve traced follows the points clicked along it
	if ((tool.mode == lay_mode::curve || tool.mode == lay_mode::traced) && false == plan.traces.empty() && false == plan.traces.back().offsets.empty())
	{
		auto const &trace{plan.traces.back()};
		metric_tiles({{format("%zu", trace.points.size()), STR_C("points"), ImGui::GetColorU32(ImGuiCol_Text)},
		              {format("%.0f cm", trace.rms * 100.0), STR_C("departure"), departure_colour(trace.rms)},
		              {format("%.0f cm", trace.worst * 100.0), STR_C("at most"), departure_colour(trace.worst)}});
	}
}

void editor_mode::render_lay_details()
{
	auto const &tool{m_lay};
	auto const &plan{tool.plan};
	auto const warning{editor_flow::kBelow};
	ImGui::Indent();
	ImGui::PushTextWrapPos(0.0f);
	if (false == m_extend.active && plan.shape.valid)
		render_lay_curves(plan);
	else if (auto const eased{eased_of(m_eased_last)}; false == eased.empty())
		ImGui::TextDisabled("%s", eased.c_str());
	// the speed it's designed for, the grades, what the norms say of it where it goes on from a switch
	auto const [from, to]{laying_ends()};
	ImGui::TextDisabled("%s", design_speed_of(from, to).c_str());
	auto const pieces{m_extend.active ? extend_preview() : tool.preview};
	if (auto const vertical{pieces.empty() ? std::string{} : vertical_of(pieces)}; false == vertical.empty())
		ImGui::TextDisabled("%s", vertical.c_str());
	std::vector<std::string> exits;
	if (m_extend.active)
	{
		editor_track::snap_target target;
		auto const snapped{extend_snap(target) && target.track != nullptr};
		exits = switch_exit_warnings(m_extend.track, m_extend.point, snapped ? target.track : nullptr, target.position, pieces);
	}
	else
		exits = switch_exit_warnings(tool.start.track, tool.points.empty() ? tool.mouse : tool.points.front(), tool.mouse_snap.track, tool.mouse_snap.position, pieces);
	for (auto const &exit : exits)
		ImGui::TextColored(ui_style::Ink(warning), "%s", exit.c_str());
	ImGui::PopTextWrapPos();
	ImGui::Unindent();
}

void editor_mode::render_lay_buttons()
{
	auto &tool{m_lay};
	// the points clicked are no track until they're laid: Enter lays them, a single point is none; a line traced refused none either
	ImGui::BeginDisabled(tool.points.size() < 2 || (tool.plan.traced.has_value() && tool.plan.traced->refused));
	auto const lay{main_button(STR_C("Lay  (Enter)"), ImVec2(0.0f, 0.0f))};
	ImGui::EndDisabled();
	item_tooltip("Lays the track through the points clicked, as in the preview");
	if (lay)
	{
		// the cursor is over the panel: no free end under it to join
		tool.mouse_snap = {};
		lay_enter();
	}
	ImGui::SameLine();
	if (ImGui::Button(STR_C("Drop the points")))
		lay_cancel();
	item_tooltip("Drops the points not laid yet; Esc twice does the same");
}

void editor_mode::render_lay_more()
{
	auto &tool{m_lay};
	if (false == ImGui::TreeNode(STR_C("More settings")))
		return;
	ImGui::Checkbox(STR_C("This speed also on from a track with a speed of its own"), &tool.own_speed);
	item_tooltip("Off: a track laid on from another one, or joined to it, is designed for the speed of that track and takes it.\nOn: it's designed for the speed above and the new tracks get it.\nWhile laying: Ctrl+Shift+wheel");
	ImGui::TextDisabled("%s", STR_C("Dragged from a free end, or laid from a point to one"));
	if (begin_fields("##layradius"))
	{
		field_row("Curve radius (m)");
		ImGui::DragScalar("##radius", ImGuiDataType_Double, &tool.radius, 5.0f, nullptr, nullptr, "%.0f");
		item_tooltip("Radius of the curve of a track dragged from a free end, or laid from a point to one, at least 10 m; from the end of the diverging track of a switch the curve keeps the radius of the switch. Drag to change, Ctrl+click to type the value. While dragging: Ctrl+wheel");
		ImGui::EndTable();
	}
	ImGui::BeginGroup();
	value_chips("radii", tool.radius, {190.0, 300.0, 500.0, 800.0, 1200.0, 2000.0}, "%.0f");
	ImGui::EndGroup();
	item_tooltip("Common radii in m: a click sets the radius of the curve");
	tool.radius = std::max(10.0, tool.radius);
	ImGui::Spacing();
	if (begin_fields("##laypiece"))
	{
		field_row("Longest path (m)");
		ImGui::DragScalar("##piece", ImGuiDataType_Double, &tool.piece_length, 1.0f, nullptr, nullptr, "%.0f");
		item_tooltip("A line laid longer than this is cut into paths no longer than this, from 5 to 1000 m");
		ImGui::EndTable();
	}
	tool.piece_length = std::clamp(tool.piece_length, 5.0, 1000.0);
	render_lay_look();
	// pieces added at the free end of the selected track, one by one
	if (auto const *track{selected_track()}; track != nullptr)
	{
		std::string reason;
		if (editor_track::can_edit_geometry(*track, reason))
			render_extend_ui();
	}
	ImGui::TreePop();
}

// a curve refused on a main track where a side track may be that sharp: one click makes it one
void editor_mode::render_lay_side_track()
{
	auto const &traced{m_lay.plan.traced};
	if (false == traced.has_value() || setup_now().track != norms::track_kind::main)
		return;
	auto sharpest{std::numeric_limits<double>::max()};
	for (auto const &curve : traced->curves)
		if (curve.refused)
			sharpest = std::min(sharpest, curve.sharpest());
	if (auto const side{least_radius(norms::track_kind::side)}; side >= least_radius(norms::track_kind::main) || sharpest < side)
		return;
	auto const chosen{ImGui::Button(STR_C("It's a side track"))};
	item_tooltip("Set in Norms on the top bar: a side track (a station track), whose least radius is smaller");
	if (false == chosen)
		return;
	auto setup{setup_now()};
	setup.track = norms::track_kind::side;
	setup_apply(setup, true);
}

void editor_mode::render_lay_status(lay_state const State)
{
	auto &tool{m_lay};
	ImVec4 constexpr told{1.0f, 0.7f, 0.2f, 1.0f};
	if (scene::Layers.active() == null_handle)
		ImGui::TextColored(ui_style::Ink(told), "%s", STR_C("The scenery isn't opened for editing: new track won't be saved"));
	auto const refused{tool.plan.traced.has_value() && tool.plan.traced->refused};
	if (auto const error{lay_error()}; tool.active && State == lay_state::clicking && false == error.empty())
		editor_flow::message_line(error, tool.preview.empty() || refused ? editor_flow::kRefused : told);
	if (refused && State == lay_state::clicking)
		render_lay_side_track();
	if (tool.status.empty())
		return;
	// the line laid, its notes under the link beside it; one laid before, taken back or gone on from since, isn't told any more
	if (State != lay_state::laid)
	{
		if (false == tool.laid_now)
			editor_flow::message_line(tool.status, told);
		return;
	}
	auto const end{tool.status.find('\n')};
	editor_flow::message_line(std::string_view{tool.status}.substr(0, end), editor_flow::kGood);
	if (end == std::string::npos)
		return;
	same_line_if_fits(ImGui::CalcTextSize(STR_C("notes")).x + ImGui::GetFontSize() * 1.2f);
	editor_flow::fold_link("##laynotes", STR_C("notes"), tool.notes_open);
	if (false == tool.notes_open)
		return;
	ImGui::Indent();
	ImGui::PushStyleColor(ImGuiCol_Text, ImGui::GetStyleColorVec4(ImGuiCol_TextDisabled));
	ImGui::TextWrapped("%s", tool.status.c_str() + end + 1);
	ImGui::PopStyleColor();
	ImGui::Unindent();
}

bool editor_mode::laid_shown() const
{
	auto const &tracks{m_lay.laid.tracks};
	return false == tracks.empty() && m_node == tracks.back() && m_track_set.empty() && std::ranges::none_of(tracks, [](TTrack const *Track) { return Track->m_editorremoved; });
}

void editor_mode::render_laid_summary()
{
	auto const &laid{m_lay.laid};
	auto const below{std::ranges::any_of(laid.curves, [](lay_tool::laid_curve const &Curve) { return false == Curve.meets; })};
	auto const warning{ImVec4(1.0f, 0.55f, 0.15f, 1.0f)};
	ImGui::TextUnformatted(STR_C("Track laid"));
	metric_tiles({{format("%zu", laid.tracks.size()), STR_C("tracks"), ImGui::GetColorU32(ImGuiCol_Text)},
	              {format("%.0f m", laid.length), STR_C("length"), ImGui::GetColorU32(ImGuiCol_Text)},
	              {format("%zu", laid.curves.size()), STR_C("curves"), below ? ImGui::GetColorU32(warning) : ImGui::GetColorU32(ImGuiCol_Text)}});
	if (false == laid.curves.empty())
	{
		ImGui::PushTextWrapPos(0.0f);
		ImGui::TextDisabled("%s", STR_C("R: radius, L: transition curve (m), h: cant (mm)"));
		for (auto const &curve : laid.curves)
		{
			if (curve.meets)
				ImGui::TextUnformatted(curve.label.c_str());
			else
				ImGui::TextColored(ui_style::Ink(warning), "%s", curve.label.c_str());
		}
		if (below)
			ImGui::TextColored(ui_style::Ink(warning), "%s", STR_C("Orange: below the norms for the speed, laid all the same"));
		ImGui::PopTextWrapPos();
	}
	// what comes next: a switch into the line and the scenery saved
	ImGui::SeparatorText(STR_C("Next"));
	if (m_track_tab != track_tab::turnout)
	{
		auto const next{ImGui::Button(ui::with_key(STR_C("A switch"), editor_commands::command::tracks_switch))};
		item_tooltip("The switch tool: press on a straight and drag along it and to the side");
		if (next)
			show_track_tab(track_tab::turnout);
		ImGui::SameLine();
	}
	ImGui::BeginDisabled(scene::Layers.empty());
	auto const saving{ImGui::Button(ui::with_key(STR_C("Save"), editor_commands::command::save))};
	ui::command_tooltip(editor_commands::command::save);
	if (saving)
		save();
	ImGui::EndDisabled();
	ImGui::Spacing();
	if (m_track_tab == track_tab::lay)
		gesture_rows({{"LMB on a free end", "lays the track on from it"}, {"Esc", "stop laying"}});
	else if (m_track_tab == track_tab::turnout)
		gesture_rows({{"Drag on a track", "along: the direction, sideways: the side"}, {"LMB on a track", "its properties show here"}});
	else
		gesture_rows({{"LMB on a track", "its properties show here"}});
}
