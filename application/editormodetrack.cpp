/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http:
*/


#include "stdafx.h"
#include "editor/editorEventName.hpp"
#include "application/editormode.h"
#include "application/editorhistorynodes.h"
#include "application/editormodeterrainmodel.h"
#include "application/editormoderoad.h"
#include "editor/editorSettings.hpp"
#include "application/editoruilayer.h"
#include "application/editorprojection.h"
#include "application/editormodeshared.h"
#include "application/editorgestures.h"
#include "application/editorflow.h"
#include "editor/editorFormat.hpp"
#include "editor/editorAlignmentStore.hpp"
#include "editor/editorSwitchStore.hpp"
#include "editor/editorGeometry.hpp"
#include "editor/editorIncludeInfo.hpp"

#include "utilities/Globals.h"
#include "utilities/Timer.h"
#include "rendering/renderer.h"
#include "world/Track.h"
#include "scene/scene.h"
#include "scene/scenelayers.h"
#include "simulation/simulation.h"
#include "world/Event.h"
#include "model/AnimModel.h"
#include "utilities/Logs.h"
#include "utilities/translation.h"
#include "world/TrackPoint.h"
#include "world/TrackSleepers.h"

#include "imgui/imgui.h"
#include "imgui/imgui_internal.h"
#include "imgui/ImGuizmo.h"
#include <glm/gtc/type_ptr.hpp>
#include <glm/gtc/matrix_transform.hpp>
#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <format>
#include <functional>
#include <iterator>
#include <memory>
#include <optional>
#include <set>
#include <span>
#include <string_view>
#include <array>

#include "application/editormodetrackshared.h"

using namespace track_mode;

namespace
{

// the name of a point of a track as the scenery file numbers it: the ends point 1 to 4, the control vectors 1 to 4, two of each
// to a path
std::string pointCode(editor_track::point_ref const &Point)
{
	auto const first{2 * Point.path + 1};
	switch (Point.kind)
	{
		using enum editor_track::point_kind;
	case start: return std::format("P{}", first);
	case end: return std::format("P{}", first + 1);
	case control1: return std::format("CV{}", first);
	default: return std::format("CV{}", first + 1);
	}
}

// the keys of several commands of the table as one text of a key hint, "Ctrl+Shift+Q W E": the modifiers they share with the first
// written once. The two below keep theirs for the whole run, as the table doesn't change, so the hints can hold them as C strings
std::string shared_keys(std::initializer_list<editor_commands::command> Commands)
{
	std::string result;
	std::string_view prefix;
	for (auto const command : Commands)
	{
		std::string_view const key{editor_commands::key_text(command)};
		if (result.empty())
		{
			result = key;
			if (auto const plus{key.rfind('+')}; plus != std::string_view::npos)
				prefix = key.substr(0, plus + 1);
			continue;
		}
		result += ' ';
		result += key.starts_with(prefix) && key.size() > prefix.size() ? key.substr(prefix.size()) : key;
	}
	return result;
}

char const *gizmo_keys()
{
	using enum editor_commands::command;
	static std::string const keys{shared_keys({gizmo_translate, gizmo_rotate, gizmo_scale})};
	return keys.c_str();
}

char const *track_tool_keys()
{
	using enum editor_commands::command;
	static std::string const keys{shared_keys({tracks_lay, tracks_switch, tracks_plan, tracks_parallel, tracks_turntable, tracks_signals, tracks_kilometrage, tracks_posts, tracks_profile, tracks_speed, tracks_joints})};
	return keys.c_str();
}

// the title of the section of the details of a switch that slides it along its track
void switch_position_title()
{
	ImGui::SeparatorText(STR_C("Position on the track"));
	item_tooltip("Slides the switch along the straight or the curve it lies in, in m");
}

} // namespace


TTrack *editor_mode::selected_track() const
{
	return dynamic_cast<TTrack *>(m_node);
}

bool editor_mode::track_editing() const
{
	return m_track_gizmo_using || m_dragging;
}

std::size_t editor_mode::history_revision() const
{
	auto const top{m_history.empty() ? std::uint64_t{0} : m_history.back().serial};
	return static_cast<std::size_t>(top * 1000003u) ^ (m_history.size() << 20) ^ g_redo.size();
}

glm::dvec3 editor_mode::camera_position() const
{
	return Camera.Pos;
}

glm::vec3 editor_mode::camera_angle() const
{
	return Camera.Angle;
}

void editor_mode::place_camera(glm::dvec3 const &Position, glm::vec3 const &Angle)
{
	m_focus_active = false;
	Camera.Pos = Position;
	Camera.Angle = Angle;
	Camera.Velocity = glm::dvec3{0.0};
	Global.pCamera = Camera;
}

track_hover const &editor_mode::hovered_track() const
{
	return m_hover;
}

std::vector<TTrack *> const &editor_mode::track_set() const
{
	return m_track_set;
}

editor_track_tab editor_mode::current_track_tab() const
{
	return m_track_tab;
}

void editor_mode::set_current_node(scene::basic_node *Node)
{
	m_node = Node;
	ui()->set_node(m_node);
}

alignment::limits const &editor_mode::route_norms() const
{
	return m_route.design.norms;
}

void editor_mode::clear_track_point()
{
	m_track_point = {};
}

void editor_mode::nmt_locate()
{
	terrainModel->Locate();
}

std::vector<nmt_place> editor_mode::nmt_track_places(double const Step) const
{
	return terrainModel->TrackPlaces(Step);
}

editor_nmt &editor_mode::terrain_model()
{
	return terrainModel->Model();
}

double editor_mode::terrain_model_offset() const
{
	return terrainModel->Offset();
}

bool editor_mode::terrain_model_fitted() const
{
	return terrainModel->IsFitted();
}

void editor_mode::select_track(scene::basic_node *Node)
{
	auto *track = dynamic_cast<TTrack *>(Node);
	if (track == nullptr)
	{
		m_track_point = {};
		return;
	}
	if (track != m_node)
	{
		m_track_point = {};
		m_track_mode_notice.clear();
	}
	// a track out of the set ends it, the set is the selection only together with its tracks
	if (false == in_track_set(track))
		m_track_set.clear();
	// selected by a click, the last track laid shows its sheet rather than what was laid with it
	m_lay.laid = {};
	m_node = track;
	ui()->set_node(m_node);
	if (ui()->mode() != nodebank_panel::TRACK)
		return;
	m_track_window_open = true;
	m_track_mode_notice.clear();
	if (track_plan_tab() && plan_tab_for(track) != m_track_tab)
	{
		show_track_tab(plan_tab_for(track));
		return;
	}
	// the mode stays as it is, the path is taken up by it if it can be
	switch (m_track_tab)
	{
	case track_tab::straights:
		if (track->eType == tt_Switch)
			m_track_mode_notice = format(STR_C("Switches aren't a part of a line: %s edits the switch, Esc goes back to Select"), editor_commands::key_text(editor_commands::command::tracks_switch));
		break;
	case track_tab::route:
		if (std::ranges::find(m_route.chain.tracks, track) != m_route.chain.tracks.end())
			break;
		if (track->eType != tt_Normal || false == editor_track::is_supported(*track))
			m_track_mode_notice = format(STR_C("Switches aren't a part of a line: %s edits the switch, Esc goes back to Select"), editor_commands::key_text(editor_commands::command::tracks_switch));
		else if (false == route_load(*track))
			m_track_mode_notice = m_route.error.empty() ? std::string{STR_C("The curve can't be read from this path, edit it as a single path")} : m_route.error;
		break;
	default:
		break;
	}
}

editor_track::point_ref editor_mode::track_handle_hit() const
{
	auto const *track = selected_track();
	// the tracks of a set are moved by its gizmo, not by the points of one of them
	if (track == nullptr || false == editor_track::is_supported(*track) || m_track_tab != track_tab::path || (m_track_set.size() >= 2 && in_track_set(track)))
		return {};

	screen_projection const projection;
	float best = kHandleRadius * kHandleRadius;
	editor_track::point_ref hit;
	for (int i = 0; i < static_cast<int>(track->m_paths.size()); ++i)
	{
		for (auto const kind : kPointKinds)
		{
			// the control vectors only with the gizmo out: hidden, a track is changed by its ends and won't bend by chance
			if (false == m_track_gizmo_on && false == editor_track::is_end(kind))
				continue;
			editor_track::point_ref const point{i, kind};
			float const distance = projection.mouse_distance2(editor_track::point_position(*track, point)) * (editor_track::is_end(kind) ? 0.5f : 1.0f);
			if (distance < best)
			{
				best = distance;
				hit = point;
			}
		}
	}
	return hit;
}

// a point of the track: an end as a dot told by whether it's connected, a control vector as a square; the one picked ringed
void editor_mode::draw_track_point(screen_projection const &projection, ImDrawList *drawlist, TTrack const *track, editor_track::point_ref const &point) const
{
	ImVec2 screen;
	if (false == projection.project(editor_track::point_position(*track, point), screen))
		return;
	bool const selected = (point == m_track_point);
	if (editor_track::is_end(point.kind))
	{
		ImU32 const color = editor_track::is_connected(*track, point) ? IM_COL32(60, 220, 60, 255) : IM_COL32(240, 60, 60, 255);
		drawlist->AddCircleFilled(screen, 6.0f, color);
	}
	else
	{
		drawlist->AddRectFilled(ImVec2(screen.x - 4.0f, screen.y - 4.0f), ImVec2(screen.x + 4.0f, screen.y + 4.0f), IM_COL32(230, 230, 230, 255));
	}
	if (selected)
		drawlist->AddCircle(screen, 10.0f, IM_COL32(255, 220, 40, 255), 16, 2.5f);
	// in the select tool the points are named as the scenery file has them
	if (m_track_tab == track_tab::path)
	{
		auto const code{pointCode(point)};
		// those of the second path of a switch above, its start being where the first one starts
		ImVec2 const at{screen.x + 9.0f, screen.y - 22.0f - 16.0f * static_cast<float>(point.path)};
		auto const size{ImGui::CalcTextSize(code.c_str())};
		drawlist->AddRectFilled(ImVec2(at.x - 2.0f, at.y - 1.0f), ImVec2(at.x + size.x + 2.0f, at.y + size.y + 1.0f), IM_COL32(0, 0, 0, 170), 3.0f);
		drawlist->AddText(at, IM_COL32(255, 255, 255, 255), code.c_str());
	}
}

void editor_mode::draw_track_overlay() const
{
	auto const *track = selected_track();
	if (track == nullptr)
		return;

	screen_projection const projection;
	ImDrawList *drawlist = ImGui::GetBackgroundDrawList(ImGui::GetMainViewport());
	bool const trackmode = ui()->mode() == nodebank_panel::TRACK;
	// a track of the set is drawn with the set, see draw_track_set()
	if (trackmode && m_track_set.size() >= 2 && in_track_set(track))
		return;

	ImU32 const coursecolor = IM_COL32(40, 220, 255, 220);
	int constexpr samples{32};
	for (auto const &path : track->m_paths)
	{
		auto previous = bezier{path}.point(0.0);
		for (int i = 1; i <= samples; ++i)
		{
			auto const next = bezier{path}.point(static_cast<double>(i) / samples);
			projection.line(drawlist, previous, next, coursecolor, 2.5f);
			previous = next;
		}
	}
	if (false == trackmode || m_route_tab || false == editor_track::is_supported(*track))
		return;

	// the control vectors are drawn, and dragged, only with the gizmo out
	ImU32 const vectorcolor = IM_COL32(200, 200, 200, 160);
	for (int i = 0; m_track_gizmo_on && i < static_cast<int>(track->m_paths.size()); ++i)
	{
		using enum editor_track::point_kind;
		projection.line(drawlist, editor_track::point_position(*track, {i, start}), editor_track::point_position(*track, {i, control1}), vectorcolor, 1.0f);
		projection.line(drawlist, editor_track::point_position(*track, {i, end}), editor_track::point_position(*track, {i, control2}), vectorcolor, 1.0f);
	}
	for (int i = 0; i < static_cast<int>(track->m_paths.size()); ++i)
	{
		for (auto const kind : kPointKinds)
		{
			if (false == m_track_gizmo_on && false == editor_track::is_end(kind))
				continue;
			draw_track_point(projection, drawlist, track, {i, kind});
		}
	}
	if (m_track_snap.track != nullptr)
	{
		if (ImVec2 screen; projection.project(m_track_snap.position, screen))
			drawlist->AddCircle(screen, 14.0f, IM_COL32(255, 60, 255, 255), 20, 3.0f);
		projection.line(drawlist, m_track_snap.position, m_track_snap.position + m_track_snap.direction * 5.0, IM_COL32(255, 60, 255, 200), 2.0f);
	}
}

void editor_mode::commit_track_drag(bool const Force)
{
	// on letting go the rest of what follows the dragged tracks is yet to come, even with all of the drag committed
	if ((false == m_track_dirty && false == (Force && m_track_drag_on_the_way)) || m_track_drag.empty())
		return;
	auto const now = std::chrono::steady_clock::now();
	if (false == Force && now - m_track_last_commit < std::chrono::milliseconds(100))
		return;
	editor_track::commit(m_track_drag, false == Force);
	m_track_drag_on_the_way = false == Force;
	m_track_dirty = false;
	m_track_last_commit = now;
}

void editor_mode::trim_history()
{
	if (m_history.size() >= m_history_room_from && m_history.size() < m_history_room_to)
		return;
	trim_history_to(static_cast<std::size_t>(std::max(1, m_max_history_size)) - 1);
}

void editor_mode::trim_history_to(std::size_t const Most)
{
	// a negative size is a history with no end
	if (m_max_history_size < 0)
		return;
	auto const gone{history_steps::oldest_over(m_history, Most)};
	if (gone == 0)
		return;
	m_history.erase(m_history.begin(), m_history.begin() + static_cast<std::ptrdiff_t>(gone));
	++m_history_changes;
}

void editor_mode::push_track_snapshot(std::vector<std::pair<TTrack *, editor_track::state>> States, std::vector<TTrack *> Created, std::vector<TTrack *> Removed)
{
	// a path made and taken out again within the step was never there for an undo or a redo: an undo retiring the paths made and
	// then reviving the ones taken out would bring it back
	for (auto made{Created.begin()}; made != Created.end();)
	{
		auto const gone{std::ranges::find(Removed, *made)};
		if (gone == Removed.end())
		{
			++made;
			continue;
		}
		Removed.erase(gone);
		std::erase_if(States, [made](auto const &Entry) { return Entry.first == *made; });
		made = Created.erase(made);
	}
	if (States.empty() && Created.empty() && Removed.empty())
		return;

	// what the tracks removed carried goes to the ones laid in their place, now or later, in the step which lays them
	std::vector<TTrack *> changed;
	for (auto const &[piece, state] : States)
		changed.push_back(piece);
	auto kept{Created};
	kept.insert(kept.end(), changed.begin(), changed.end());
	orphans_register(Removed, kept);
	orphans_take_over(Created, changed);
	trim_history();
	TTrack *track{nullptr};
	if (false == States.empty())
		track = States.front().first;
	else
		track = false == Created.empty() ? Created.front() : Removed.front();
	EditorSnapshot snap;
	snap.action = EditorSnapshot::Action::TrackEdit;
	snap.node_name = track->name();
	snap.node_ptr = track;
	snap.position = track->location();
	snap.uuid = track->uuid;
	snap.tracks = std::move(States);
	snap.created = std::move(Created);
	snap.removed = std::move(Removed);
	infra_attach(snap);
	snap.alignments = alignment_store::take_changes();
	snap.switch_records = switch_store::take_changes();
	snap.hand_joints = m_srk.take_joint_change();
	snap.directives.insert(snap.directives.end(), m_drive_buffer.begin(), m_drive_buffer.end());
	m_drive_buffer.clear();
	m_history.push_back(std::move(snap));
	g_redo.clear();
	++m_track_edits;
}

void editor_mode::push_kilometrage_snapshot()
{
	auto before{kilometrage::take_changes()};
	if (false == before.has_value())
		return;
	trim_history();
	EditorSnapshot snap;
	snap.action = EditorSnapshot::Action::Kilometrage;
	snap.kilometrage = std::move(before);
	m_history.push_back(std::move(snap));
	g_redo.clear();
}

void editor_mode::push_trackpoint_snapshot(TrackPointChanges Changes)
{
	if (Changes.empty())
		return;
	trim_history();
	EditorSnapshot snap;
	snap.action = EditorSnapshot::Action::TrackPoints;
	scene::basic_node const *node{nullptr};
	if (false == Changes.changed.empty())
		node = Changes.changed.front().first;
	else if (false == Changes.created.empty())
		node = Changes.created.front();
	else
		node = Changes.removed.front();
	snap.node_name = node->name();
	snap.position = node->location();
	snap.trackpoints = std::move(Changes);
	m_history.push_back(std::move(snap));
	g_redo.clear();
}

void editor_mode::restore_trackpoints(EditorSnapshot &Snapshot, bool const Undo)
{
	TrackPointChanges opposite;
	AtpTool::Restore(Snapshot.trackpoints, Undo, opposite);
	Snapshot.trackpoints = std::move(opposite);
	m_atp.AfterHistory();
}

void editor_mode::restore_kilometrage(EditorSnapshot &Snapshot) const
{
	if (false == Snapshot.kilometrage.has_value())
		return;
	auto current{kilometrage::current()};
	kilometrage::restore(std::move(*Snapshot.kilometrage));
	Snapshot.kilometrage = std::move(current);
}

bool editor_mode::tracks_editable(std::span<TTrack *const> const Tracks, std::string &Reason)
{
	for (auto const *track : Tracks)
	{
		if (std::string reason; track != nullptr && false == editor_track::can_edit_geometry(*track, reason))
		{
			Reason = name_of(*track) + ": " + reason;
			return false;
		}
	}
	Reason.clear();
	return true;
}

// the objects, the designs and the records the step kept given back; what they were goes to the step the other way
void editor_mode::restore_snapshot_records(EditorSnapshot const &Snapshot, EditorSnapshot &current)
{
	current.infra.clear();
	for (auto const &entry : Snapshot.infra)
		if (auto const *binding{infra_find(entry.saved)})
			current.infra.push_back(infra_state_of(*binding));
	if (Snapshot.profiles)
	{
		std::vector<scene::layer_handle> layers;
		for (auto const *library : {&std::as_const(m_profiles), &Snapshot.profile_library})
			for (auto const &entry : *library)
				layers.push_back(entry.layer);
		current.profile_library = std::move(m_profiles);
		m_profiles = Snapshot.profile_library;
		profile_library_mark(std::move(layers));
	}
	alignment_store::settle();
	switch_store::settle();
	if (Snapshot.alignments.has_value())
	{
		current.alignments = alignment_store::records();
		alignment_store::restore(*Snapshot.alignments);
	}
	if (Snapshot.switch_records.has_value())
	{
		current.switch_records = switch_store::records();
		switch_store::restore(*Snapshot.switch_records);
	}
	if (Snapshot.hand_joints.has_value())
		current.hand_joints = m_srk.restore_joints(*Snapshot.hand_joints);
}

namespace
{
// the tracks the step made and took away: undone, the made ones go and the ones taken away come back, joining the tracks restored
void restore_made_and_removed(std::vector<TTrack *> const &created, std::vector<TTrack *> const &removed, std::vector<TTrack *> &tracks, bool const Undo)
{
	if (Undo)
	{
		for (auto *track : created)
			editor_track::retire(*track);
		for (auto *track : removed)
		{
			editor_track::revive(*track);
			tracks.push_back(track);
		}
	}
	else
	{
		for (auto *track : removed)
			editor_track::retire(*track);
		for (auto *track : created)
			editor_track::revive(*track);
	}
}
} // namespace

// names passed round among the tracks: a track whose name another one gets back gives it up first. The drives the step
// put back have the names of their switches already
void editor_mode::restore_snapshot_names(EditorSnapshot const &Snapshot)
{
	std::vector<scene::instance_handle> restored;
	for (auto const &[instance, directive] : Snapshot.directives)
		restored.push_back(instance);
	for (auto const &[track, state] : Snapshot.tracks)
		if (state.name != track->name() && std::ranges::any_of(Snapshot.tracks, [&](auto const &Other) { return Other.first != track && Other.second.name == track->name(); }))
			editor_track::rename(*track, track->name() + "~", restored);
	for (auto const &[track, state] : Snapshot.tracks)
		if (state.name != track->name())
			editor_track::rename(*track, state.name, restored);
}

// the line the route was found on, with the tracks as they are now: found again, or let go
void editor_mode::restore_route_chain()
{
	std::string error;
	if (m_route.from->m_editorremoved || m_route.to->m_editorremoved || false == editor_track::find_chain(m_route.from, m_route.to, m_route.chain, error, true))
	{
		m_route.chain = {};
		m_route.result = {};
		m_route.vertex = -1;
		m_route.grip = -1;
	}
	else
	{
		route_bind_ends();
		route_update();
	}
}

void editor_mode::restore_track_snapshot(EditorSnapshot const &Snapshot, std::vector<EditorSnapshot> &Opposite, bool const Undo)
{
	if (Snapshot.tracks.empty() && Snapshot.created.empty() && Snapshot.removed.empty())
		return;

	++m_track_edits;
	std::vector<TTrack *> tracks;
	for (auto const &[track, state] : Snapshot.tracks)
		tracks.emplace_back(track);
	m_infra_suspended = true;
	EditorSnapshot current{Snapshot};
	current.tracks.clear();
	auto involved{tracks};
	if (Undo)
		involved.insert(involved.end(), Snapshot.created.begin(), Snapshot.created.end());
	for (auto *track : involved)
		current.tracks.emplace_back(track, editor_track::capture(*track));
	restore_snapshot_records(Snapshot, current);
	Opposite.push_back(std::move(current));

	restore_made_and_removed(Snapshot.created, Snapshot.removed, tracks, Undo);
	restore_snapshot_names(Snapshot);
	for (auto const &[track, state] : Snapshot.tracks)
		editor_track::apply(*track, state);
	editor_track::commit(tracks);
	for (auto const &entry : Snapshot.infra)
		infra_restore_state(entry);
	m_infra_buffer.clear();
	m_drive_buffer.clear();
	m_infra_suspended = false;
	if (false == m_route.chain.tracks.empty())
		restore_route_chain();

	lay_after_history(Undo);
	m_track_snap = {};
	m_track_dirty = false;
	m_track_point = {};
	m_node = tracks.empty() || tracks.front()->m_editorremoved ? nullptr : tracks.front();
	ui()->set_node(m_node);
	straight_refresh();
	profile_after_undo();
	if (Snapshot.profiles && false == m_profile.route.spans.empty())
		profile_restore();
}

std::array<editor_mode::track_mode, 19> const &editor_mode::track_modes()
{
	static std::array<track_mode, 19> const modes{{
	    {"Select", "Esc", track_tab::path, "LMB on a path selects it: its points, control vectors and parameters", editor_icons::icon::select, 0},
	    {"Lay track", editor_commands::key_text(editor_commands::command::tracks_lay), track_tab::lay, "Lays new track through the clicked points, on the ground or from a free end of a track", editor_icons::icon::lay_track, 0, editor_commands::command::tracks_lay},
	    {"Digitize", nullptr, track_tab::trace, "Existing tracks taken over from the aerial photo: click along the middle of a track seen on it, or have all the tracks of the view found. For a track of your own use Lay track", editor_icons::icon::orthophoto_settings, 0},
	    {"Plan", editor_commands::key_text(editor_commands::command::tracks_plan), track_tab::straights, "The plan of the line laid: LMB on a straight drags its ends or the middle, on a curve its vertex and radius", editor_icons::icon::curve, 0, editor_commands::command::tracks_plan},
	    {"Switch", editor_commands::key_text(editor_commands::command::tracks_switch), track_tab::turnout, "Puts switches into a straight or a curve: press on it and drag along the way the switch goes. Edits the geometry of the selected switch", editor_icons::icon::turnout, 0, editor_commands::command::tracks_switch},
	    {"Parallel", editor_commands::key_text(editor_commands::command::tracks_parallel), track_tab::parallel, "A second track beside a track: LMB on it, then the side and the spacing", editor_icons::icon::parallel, 0, editor_commands::command::tracks_parallel},
	    {"Turntable", editor_commands::key_text(editor_commands::command::tracks_turntable), track_tab::turntable, "Places a turntable, leads tracks out of it and fits the tracks around to it", editor_icons::icon::turntable, 1, editor_commands::command::tracks_turntable},
	    {"Signals", editor_commands::key_text(editor_commands::command::tracks_signals), track_tab::signals, "Signals placed by hand from the templates in the panel: LMB by a track places the one chosen, a signal dragged slides along its track, LMB on one selects it", editor_icons::icon::signal, 1, editor_commands::command::tracks_signals},
	    {"Station", editor_commands::key_text(editor_commands::command::tracks_station), track_tab::station, "A station of the scenery: LMB on a switch lays it out as a schematic. Its name and code, the numbers of its switches and tracks, its track circuits", editor_icons::icon::station, 1, editor_commands::command::tracks_station},
	    {"Station signals", editor_commands::key_text(editor_commands::command::tracks_station_signals), track_tab::station_signals, "The signals of a whole station placed at once, named after its code, and what its signalling lacks: LMB on a switch opens the station", editor_icons::icon::station_signals, 1, editor_commands::command::tracks_station_signals},
	    {"Line block", editor_commands::key_text(editor_commands::command::tracks_line_block), track_tab::line_block, "The block of the lines out of a station: its block signals, warning discs and block sections", editor_icons::icon::line_block, 1, editor_commands::command::tracks_line_block},
	    {"Kilometrage", editor_commands::key_text(editor_commands::command::tracks_kilometrage), track_tab::kilometrage, "The km of the railway lines: LMB on a track puts a point of the km there, a jump of the km too", editor_icons::icon::kilometrage, 1, editor_commands::command::tracks_kilometrage},
	    {"Train protection", nullptr, track_tab::atp, "The points of the train protection on the tracks (ATP): LMB on a track puts an SHP point there, LMB on a point selects it, dragged it goes to another place on the tracks; the SHP points can be put at the signals at once", editor_icons::icon::signal, 1},
	    {"Catenary", editor_commands::key_text(editor_commands::command::area_catenary), track_tab::catenary, "Poles with cantilevers by the track, the card chosen from the catalogue by the distance of the pole; the spans checked against the catalogue", editor_icons::icon::work_catenary, 1, editor_commands::command::area_catenary},
	    {"Posts", editor_commands::key_text(editor_commands::command::tracks_posts), track_tab::lineside, "Along the track: the hectometre posts every 100 m, the W17 fouling point markers, trainsets", editor_icons::icon::objects, 1, editor_commands::command::tracks_posts},
	    {"Profile", editor_commands::key_text(editor_commands::command::tracks_profile), track_tab::profile, "Vertical profile (grade line) along the line", editor_icons::icon::profile, 2, editor_commands::command::tracks_profile},
	    {"Speed", editor_commands::key_text(editor_commands::command::tracks_speed), track_tab::speed, "Speed limits of the paths against the speed their geometry allows", editor_icons::icon::speed, 2, editor_commands::command::tracks_speed},
	    {"Joints", editor_commands::key_text(editor_commands::command::tracks_joints), track_tab::joints, "Ends of the paths which almost meet, steps, kinks, jumps of the cant and of the grade at the joints", editor_icons::icon::joints, 2, editor_commands::command::tracks_joints},
	    {"Norms check", nullptr, track_tab::norms, "The geometry of the tracks against the norms of a profile (PLK, TSI, EN 13803, AB-EBV): what is beyond them, read only", editor_icons::icon::norms, 2, editor_commands::command::tracks_norms},
	    // the infrastructure tool (track_tab::infra) is left out: no button nor key
	}};
	return modes;
}

void editor_mode::show_track_tab(track_tab const Wanted)
{
	auto const Tab{Wanted == track_tab::straights || Wanted == track_tab::route ? plan_tab_for(selected_track()) : Wanted};
	m_track_window_open = true;
	m_models_open = false;
	m_geotools_open = false;
	roadTool->Show(false);
	// the tracks take the place of the power lines as the field of work
	if (m_power_open)
	{
		m_power_open = false;
		power_leave();
	}
	if (Tab == m_track_tab)
		return;
	m_track_mode_notice.clear();
	// what was going on in the mode left stays behind
	cancel_track_tools();
	m_straights.tool = 0;
	// the wait for the terrain under the points with them: left behind, it laid a stale end with no points when the tool was back
	lay_cancel();
	m_switch.armed = -1;
	m_signal.armed = false;
	m_track_tab = Tab;
	m_lay.active = lay_tab();
	lay_take_tool();
	auto *track{selected_track()};
	switch (Tab)
	{
		using enum editor_track_tab;
	case turnout:
		arm_switch();
		break;
	case straights:
		if (track != nullptr && track->eType == tt_Switch)
			m_track_mode_notice = STR_C("Switches aren't a part of a line: LMB on a plain path");
		break;
	case route:
		if (track != nullptr && std::ranges::find(m_route.chain.tracks, track) == m_route.chain.tracks.end())
		{
			if (track->eType != tt_Normal || false == editor_track::is_supported(*track))
				m_track_mode_notice = STR_C("Switches aren't a part of a line: LMB on a plain path");
			else if (false == route_load(*track))
				m_track_mode_notice = m_route.error.empty() ? std::string{STR_C("The curve can't be read from this path, edit it as a single path")} : m_route.error;
		}
		break;
	case profile:
		if (track != nullptr && m_profile.route.spans.empty())
			profile_open_run(*track);
		break;
	case turntable:
		scan_turntables(false);
		turntable_read(track);
		break;
	case signals:
		signal_refresh(true);
		break;
	case catenary:
		catenary_scan();
		break;
	default:
		break;
	}
}

void editor_mode::arm_switch()
{
	auto &tool{m_switch};
	if (false == tool.collected)
	{
		tool.templates = editor_track::standard_switch_templates();
		tool.collected = true;
	}
	tool.status.clear();
	tool.armed = tool.templates.empty() ? -1 : std::clamp(tool.last, 0, static_cast<int>(tool.templates.size()) - 1);
	if (tool.armed >= 0 && tool.templates[tool.armed].double_slip)
	{
		auto const ordinary{std::ranges::find_if(tool.templates, [](editor_track::switch_template const &Template) { return false == Template.double_slip; })};
		tool.armed = ordinary != tool.templates.end() ? static_cast<int>(ordinary - tool.templates.begin()) : -1;
	}
}

// the points clicked and not laid yet would go with the lay tool: the key of another mode only warns, as Esc does, pressed again within
// 3 s it goes; true: warned
bool editor_mode::lay_leave_warned(editor_commands::command const Command, char const *Key)
{
	auto &lay{m_lay};
	auto const pending{lay.active ? lay_pending() : 0};
	if (pending == 0 || lay.points.size() < 2)
		return false;
	auto const now{ImGui::GetTime()};
	// 0 is no key pressed yet
	auto const key{static_cast<int>(Command) + 1};
	if (lay.leave_key == key && now - lay.leave_time < 3.0)
	{
		lay.leave_key = 0;
		return false;
	}
	lay.leave_key = key;
	lay.leave_time = now;
	lay.escape_time = now;
	lay.status = format(STR_P("%s again drops the point not laid, Enter lays it", "%s again drops the %zu points not laid, Enter lays them", static_cast<long long>(pending)), Key, pending);
	lay.status_time = now;
	return true;
}

bool editor_mode::track_shortcut(editor_commands::command const Command)
{
	if (Command == editor_commands::command::tracks_tape)
	{
		m_tape = {false == m_tape.active, {}, m_tape.mouse};
		return true;
	}
	if (Command == editor_commands::command::tracks_throw_switch)
	{
		auto *track{selected_track()};
		if (track == nullptr || track->eType != tt_Switch)
			return false;
		throw_switch(*track);
		return true;
	}
	for (auto const &mode : track_modes())
	{
		using enum editor_track_tab;
		if (mode.command != Command || mode.tab == catenary)
			continue;
		// the key of the mode on leaves it
		auto const on{m_track_tab == mode.tab || (mode.tab == straights && track_plan_tab())};
		auto const leaving{m_track_window_open && on && false == (mode.tab == lineside && m_vehicle.tab().open)};
		if ((leaving ? path : mode.tab) != lay && lay_leave_warned(Command, mode.key))
			return true;
		show_track_tab(leaving ? path : mode.tab);
		// the posts open on the hectometre posts, as the button of Posts does, also from the trainset
		if (mode.tab == lineside && false == leaving)
			m_hekto.tab().expand = true;
		return true;
	}
	return false;
}

editor_mode::track_tab editor_mode::plan_tab_for(TTrack const *Track) const
{
	using enum editor_track_tab;
	if (Track == nullptr)
		return track_plan_tab() ? m_track_tab : straights;
	if (Track->eType == tt_Normal && editor_track::is_supported(*Track) && false == editor_track::is_straight(*Track, m_straights.tolerance))
		return route;
	return straights;
}

bool editor_mode::track_busy() const
{
	auto const &straights{m_straights};
	return (m_lay.active && false == m_lay.points.empty()) || m_turntable.placing || m_signal.placing || m_signal.moving || straights.dragging || m_extend.active || m_point_drag.active || m_handle_drag.active || m_switch.placing || m_track_point.valid() || m_route.vertex >= 0 || m_route.grip >= 0 || false == straights.detour.empty() || straights.tool != 0 || straights.handle >= 0;
}

std::string editor_mode::track_mode_name() const
{
	if (m_tape.active)
		return STR_C("Measure");
	if (false == m_track_window_open)
		return STR_C("Select");
	switch (m_track_tab)
	{
		using enum editor_track_tab;
	case lay: return STR_C("Lay track");
	case trace: return STR_C("Digitize");
	case turnout: return STR_C("Switch");
	case straights:
		if (false == m_straights.detour.empty() || m_straights.tool == 2)
			return STR_C("Plan, straight: S-curve");
		if (m_straights.tool == 1)
			return STR_C("Plan, straight: break");
		return STR_C("Plan, straight");
	case route: return STR_C("Plan, curve");
	case profile: return STR_C("Vertical profile");
	case speed: return STR_C("Speed check");
	case joints: return STR_C("Joints");
	case norms: return STR_C("Norms check");
	case lineside: return STR_C("Posts along the track");
	case infra: return STR_C("Infrastructure");
	case parallel: return STR_C("Parallel track");
	case signals: return STR_C("Signals");
	case station: return STR_C("Station");
	case station_signals: return STR_C("Station signals");
	case line_block: return STR_C("Line block");
	case kilometrage: return STR_C("Kilometrage");
	case atp: return STR_C("Train protection");
	case turntable: return STR_C("Turntable");
	case catenary: return catenary_mode_name();
	default: return STR_C("Select");
	}
}

// the tools which have windows of their own told whether they are the ones shown
void editor_mode::open_track_tools()
{
	m_profile.open = m_track_window_open && m_track_tab == track_tab::profile;
	m_speed.set_open(m_track_window_open && m_track_tab == track_tab::speed);
	m_infra.open = m_track_window_open && m_track_tab == track_tab::infra;
	m_joints.set_open(m_track_window_open && m_track_tab == track_tab::joints);
	m_norms.set_open(m_track_window_open && m_track_tab == track_tab::norms);
	auto part{srk_tool::part::station};
	if (m_track_tab == track_tab::station_signals)
		part = srk_tool::part::signals;
	else if (m_track_tab == track_tab::line_block)
		part = srk_tool::part::lines;
	m_srk.set_open(m_track_window_open && srk_tab(), part);
	m_km.set_open(m_track_window_open && m_track_tab == track_tab::kilometrage);
	m_atp.SetOpen(m_track_window_open && m_track_tab == track_tab::atp);
	if (false == m_track_window_open || m_track_tab != track_tab::lineside)
	{
		m_sweep.open = false;
		m_hekto.tab().open = false;
		m_fouling.tab().open = false;
		m_parallel.tab().open = false;
		m_vehicle.tab().open = false;
	}
}

namespace
{

// the title of the window a check of the track tab lists what it finds in
char const *track_analysis_title(editor_track_tab const Tab)
{
	using enum editor_track_tab;
	switch (Tab)
	{
	case speed: return STR_C("Speed check");
	case joints: return STR_C("Joints");
	case norms: return STR_C("Norms check");
	default: return STR_C("Infrastructure");
	}
}

} // namespace

// the window of a check: of the speed, of the joints, of the norms or of the infrastructure
void editor_mode::render_track_analysis()
{
	auto const &io{ImGui::GetIO()};
	auto const *title{track_analysis_title(m_track_tab)};
	if (editor_ui::islands())
	{
		// along the bottom of the 3d view, as the vertical profile and the station schematic: the view stays seen above it
		auto const low{editor_ui::view_min()};
		auto const high{editor_ui::view_max()};
		auto const height{std::clamp((high.y - low.y) * 0.4f, 220.0f, std::max(220.0f, high.y - low.y - 80.0f))};
		ImGui::SetNextWindowPos(ImVec2(low.x, high.y - height), ImGuiCond_Appearing);
		ImGui::SetNextWindowSize(ImVec2(std::max(480.0f, high.x - low.x), height), ImGuiCond_Appearing);
	}
	else
		ImGui::SetNextWindowSize(ImVec2(600.0f, std::min(320.0f, io.DisplaySize.y - 80.0f)), ImGuiCond_FirstUseEver);
	if (ImGui::Begin((std::string{title} + "###trackanalysis").c_str(), nullptr, ImGuiWindowFlags_NoCollapse))
	{
		using enum editor_track_tab;
		switch (m_track_tab)
		{
		case speed: m_speed.render_options(); break;
		case joints: m_joints.render_options(); break;
		case norms: m_norms.render_options(); break;
		default: render_infra_body(); break;
		}
	}
	ImGui::End();
}

// the hints and the captions of the view stand above the windows along its bottom, the checks and the station schematic too
void editor_mode::find_strip_top()
{
	for (auto const *name : {"###trackanalysis", "###srkstrip"})
	{
		auto const *window{ImGui::FindWindowByName(name)};
		if (window == nullptr || false == window->Active || window->DockIsActive)
			continue;
		auto const top{window->Pos.y};
		m_profile.strip_top = m_profile.strip_top < 0.0f ? top : std::min(m_profile.strip_top, top);
	}
}

void editor_mode::render_track_inspector()
{
	using enum editor_track_tab;
	open_track_tools();
	ui()->set_track(m_track_window_open);
	// what the panels tell of: the tracks selected together under their number, the gizmo where it has something to move
	auto const together{m_track_set.size() >= 2 && in_track_set(selected_track())};
	ui()->set_selection_title(together ? format(STR_P("%d track", "%d tracks", static_cast<long long>(m_track_set.size())), static_cast<int>(m_track_set.size())) : std::string{});
	ui()->set_gizmo_offered(selected_track() != nullptr && (m_track_tab == path || m_track_tab == turnout));
	ui()->set_track_title(m_track_tab == catenary ? STR("Catenary") : std::string{});
	if (false == m_track_window_open)
	{
		// a closed window takes its mode with it; the roads chosen in its place stay chosen (show_track_tab() lets them go)
		if (m_track_tab != path)
		{
			auto const shown{roadTool->IsOpen()};
			show_track_tab(path);
			roadTool->Show(shown);
		}
		m_track_window_open = false;
		return;
	}

	m_route_tab = m_track_tab != path;

	// the tools of the mode are drawn in the tool options window and the selected path in the inspector, see
	// render_track_tool_options() and render_track_selection(); the checks list what they find in a window of their own
	if (m_track_tab == speed || m_track_tab == joints || m_track_tab == norms || m_track_tab == infra)
		render_track_analysis();

	m_profile.strip_top = -1.0f;
	if (m_track_tab == profile && m_track_window_open)
		render_profile_strip();
	m_srk.render_windows();
	find_strip_top();
}

void editor_mode::render_track_tool_options()
{
	using enum editor_track_tab;
	auto const *track{selected_track()};
	// the tools themselves are in the toolbar
	if (m_track_tab != catenary)
	{
		// the catenary is a field of work of its own: no search of the paths there
		render_track_search();
		ImGui::Spacing();
		render_track_guide();
	}
	// the texts of the tools go on to the next line at the edge of the panel, none of them makes it scroll sideways
	ImGui::PushTextWrapPos(0.0f);
	switch (m_track_tab)
	{
	case lay:
	case trace:
		render_lay_ui();
		break;
	case parallel:
		m_parallel.render_options();
		break;
	case turnout:
		if (track != nullptr && track->eType == tt_Switch)
			render_turnout_ui();
		else
			render_switch_ui();
		break;
	case straights:
	{
		render_straight_ui();
		auto const open{ImGui::CollapsingHeader(STR_C("Straights in the scenery"))};
		item_tooltip("The straights of the whole scenery, found from chains of straight paths in one line, listed to pick one and edit it");
		if (open)
			render_straights_ui();
		break;
	}
	case route:
		render_route_ui();
		break;
	case profile: render_profile_body(); break;
	case speed:
	case joints:
	case norms:
	case infra:
		// the check and what it finds are in the window under the view
		break;
	case lineside: render_lineside_ui(); break;
	case signals:
		render_signal_selected();
		render_signal_ui();
		break;
	case station_signals:
		// a signal picked from the lists of the check: its card, to set what it lacks right there
		render_signal_selected();
		m_srk.render_options();
		break;
	case station:
	case line_block:
		m_srk.render_options();
		break;
	case kilometrage: m_km.render_options(); break;
	case atp: m_atp.render_options(); break;
	case catenary: render_catenary_ui(); break;
	case turntable: render_turntable_ui(); break;
	default:
		render_track_set_ui();
		render_track_spread_ui();
		render_track_filter_ui();
		break;
	}
	ImGui::PopTextWrapPos();
	// what a button of the station tools came to, by the mouse which clicked it: the panel keeps it at its foot, often scrolled away
	std::string told;
	if (bool refused{false}; m_srk.told(told, refused))
	{
		if (refused)
			ui()->set_status(told, true);
		else
			ui()->set_notice(told);
	}
}

void editor_mode::render_track_nothing_selected()
{
	ImGui::TextDisabled("%s", STR_C("Nothing selected"));
	if (m_track_tab != track_tab::path)
		return;
	ImGui::Spacing();
	ImGui::Spacing();
	auto const width{std::floor((ImGui::GetContentRegionAvail().x - ImGui::GetStyle().ItemSpacing.x) * 0.5f)};
	auto const lay{ImGui::Button(ui::with_key(STR_C("Lay a track"), editor_commands::command::tracks_lay), ImVec2(width, ImGui::GetFrameHeight() * 1.4f))};
	ui::command_tooltip(editor_commands::command::tracks_lay);
	if (lay)
		show_track_tab(track_tab::lay);
	ImGui::SameLine();
	if (ImGui::Button(STR_C("Tutorial"), ImVec2(width, ImGui::GetFrameHeight() * 1.4f)))
		m_first_steps_open = true;
}

void editor_mode::render_track_selection()
{
	track_field_settle();
	auto const tracks{selected_tracks()};
	if (tracks.empty())
	{
		render_track_nothing_selected();
		return;
	}
	// the line laid last, its last track selected by the laying rather than by a click: what was laid and what comes next, not the
	// sheet of that one track
	if (laid_shown())
	{
		render_laid_summary();
		return;
	}
	// the properties belong to the select tool and to the switch tool, the other tools show the track they work with
	auto const sheet{m_track_tab == track_tab::path || m_track_tab == track_tab::turnout};
	if (tracks.size() >= 2)
	{
		render_track_set_header(tracks);
		if (false == sheet)
			return;
		render_track_select_tools(tracks);
		render_track_geometry(tracks);
		render_track_terrain(tracks);
		render_track_properties(tracks);
		render_track_style(tracks);
		ImGui::Spacing();
		ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.55f, 0.18f, 0.15f, 1.0f));
		if (ImGui::Button(format(STR_P("Delete %d track", "Delete %d tracks", static_cast<long long>(tracks.size())), static_cast<int>(tracks.size())).c_str()))
			track_set_delete();
		ImGui::PopStyleColor();
		item_tooltip("Deletes the selected tracks (Del); Ctrl+Z brings them back");
		return;
	}
	auto const *track{tracks.front()};
	if (false == sheet)
	{
		if (false == editor_ui::islands())
			ImGui::TextUnformatted(name_of(*track).c_str());
		ImGui::TextDisabled("%s, %.2f m", STR_C(track_type_name(*track)), track->Length());
		if (auto const label{model_label(track)}; false == label.empty())
			ImGui::TextColored(ui_style::Ink(ImVec4(0.45f, 0.85f, 0.55f, 1.0f)), "%s", label.c_str());
		return;
	}
	render_path_ui();
}

namespace
{

// the place of what a gesture does: beside the gesture where it fits, under it where only a narrow column would be left
void beside_or_under(std::string const &Action, float const Right, float const Under)
{
	if (auto const left{Right - ImGui::GetItemRectMax().x - ImGui::GetStyle().ItemSpacing.x}; left >= std::min(ImGui::CalcTextSize(Action.c_str()).x, ImGui::GetFontSize() * 11.0f))
		ImGui::SameLine();
	else
		ImGui::SetCursorPosX(Under);
}

} // namespace

void editor_mode::render_track_guide()
{
	// a card of the tool in use: what it is for, and how the mouse and the keys drive it, drawn
	auto const &modes{track_modes()};
	auto tab{m_track_tab};
	if (false == m_track_window_open)
		tab = track_tab::path;
	else if (tab == track_tab::route)
		tab = track_tab::straights;
	// the tape measure goes over whichever tool is on, and is told of in its place
	auto const &tape_command{editor_commands::of(editor_commands::command::tracks_tape)};
	track_mode const tape{tape_command.label, editor_commands::key_text(editor_commands::command::tracks_tape), track_tab::path, tape_command.description, editor_icons::icon::tape_measure, 2, editor_commands::command::tracks_tape};
	track_mode const *found{m_tape.active ? &tape : nullptr};
	if (auto const listed{std::ranges::find_if(modes, [&tab](track_mode const &Mode) { return Mode.tab == tab; })}; found == nullptr && listed != modes.end())
		found = std::to_address(listed);
	auto const family{found != nullptr ? found->family : 0};
	auto const accent{family_colour(family)};
	auto const font{ImGui::GetFontSize()};
	auto const pad{std::round(font * 0.6f)};
	auto *list{ImGui::GetWindowDrawList()};
	auto const top{ImGui::GetCursorScreenPos()};
	auto const width{ImGui::GetContentRegionAvail().x};
	auto const right{top.x + width};
	list->ChannelsSplit(2);
	list->ChannelsSetCurrent(1);
	ImGui::BeginGroup();
	ImGui::Dummy(ImVec2(width, pad * 0.6f));
	ImGui::Indent(pad + 3.0f);
	auto const row{ImGui::GetCursorScreenPos()};
	auto const iconside{std::round(font * 1.7f)};
	if (found != nullptr)
		editor_icons::draw(list, found->picture, ImVec2(row.x + iconside * 0.5f, row.y + iconside * 0.5f), accent);
	ImGui::Dummy(ImVec2(iconside, iconside));
	ImGui::SameLine(0.0f, pad);
	ImGui::BeginGroup();
	ImGui::SetWindowFontScale(1.15f);
	ImGui::TextUnformatted(track_mode_name().c_str());
	ImGui::SetWindowFontScale(1.0f);
	ImGui::EndGroup();
	if (found != nullptr && found->key != nullptr)
	{
		auto const height{std::round(font * 1.35f)};
		auto const cap{std::max(std::round(ImGui::CalcTextSize(found->key).x + height * 0.6f), height)};
		gesture_key(*list, ImVec2(right - pad - cap, row.y + std::round((iconside - height) * 0.5f)), height, found->key);
	}
	ImGui::PushTextWrapPos(right - pad - ImGui::GetWindowPos().x);
	// what the tool is for where the gestures alone don't tell it; the button of the tool tells it always
	auto const hints{track_key_hints(false)};
	if (found != nullptr && hints.size() < 2)
	{
		ImGui::PushStyleColor(ImGuiCol_Text, ImGui::GetColorU32(ImGuiCol_Text, 0.78f));
		ImGui::TextWrapped("%s", STR_C(found->tooltip));
		ImGui::PopStyleColor();
	}
	// the gestures, each drawn: the mouse with the button lit, the keys as caps
	auto const gesture{std::round(font * 1.25f)};
	std::vector<std::vector<gesture_word>> drawn;
	float column{0.0f};
	for (auto const &hint : hints)
	{
		drawn.push_back(gesture_picture(hint.raw != nullptr ? hint.raw : hint.key));
		column = std::max(column, gesture_width(gesture, drawn.back()));
	}
	column = std::min(column, font * 6.0f);
	if (false == hints.empty())
		ImGui::Dummy(ImVec2(0.0f, pad * 0.3f));
	for (std::size_t i = 0; i < hints.size() && i < 7; ++i)
	{
		auto const at{ImGui::GetCursorScreenPos()};
		auto const line{ImGui::GetTextLineHeight()};
		auto const height{std::max(gesture, line)};
		gesture_draw(*list, ImVec2(at.x, at.y + std::round((height - gesture) * 0.5f)), gesture, drawn[i], ImGui::GetColorU32(ImGuiCol_Text));
		// a picture wider than the column (Ctrl + Shift + the wheel) moves its own text along
		ImGui::Dummy(ImVec2(std::max(column, gesture_width(gesture, drawn[i])), height));
		ImGui::SameLine(0.0f, pad);
		ImGui::SetCursorPosY(ImGui::GetCursorPosY() + std::round((height - line) * 0.5f));
		auto const text_left{ImGui::GetCursorPosX()};
		if (hints[i].raw == nullptr || false == gesture_keys_only(hints[i].raw))
		{
			ImGui::TextColored(ui_style::Ink(ImVec4(1.0f, 0.83f, 0.3f, 1.0f)), "%s", hints[i].key);
			beside_or_under(hints[i].action, right - pad, text_left);
		}
		ImGui::TextWrapped("%s", hints[i].action.c_str());
	}
	ImGui::PopTextWrapPos();
	ImGui::PushStyleColor(ImGuiCol_Text, ImGui::GetStyleColorVec4(ImGuiCol_TextDisabled));
	ImGui::TextUnformatted(format("%s: %s", editor_commands::key_text(editor_commands::command::help), STR_C("all the shortcuts")).c_str());
	ImGui::PopStyleColor();
	item_tooltip("Click: the window with all the keys and mouse actions of the editor");
	if (ImGui::IsItemHovered())
		ImGui::SetMouseCursor(ImGuiMouseCursor_Hand);
	if (ImGui::IsItemClicked())
		m_shortcuts_open = true;
	ImGui::Unindent(pad + 3.0f);
	ImGui::Dummy(ImVec2(width, pad * 0.5f));
	ImGui::EndGroup();
	auto const bottom{ImGui::GetItemRectMax().y};
	list->ChannelsSetCurrent(0);
	auto const rounding{std::round(font * 0.35f)};
	list->AddRectFilled(top, ImVec2(right, bottom), (accent & ~IM_COL32_A_MASK) | IM_COL32(0, 0, 0, 28), rounding);
	list->AddRect(top, ImVec2(right, bottom), (accent & ~IM_COL32_A_MASK) | IM_COL32(0, 0, 0, 70), rounding);
	list->AddRectFilled(top, ImVec2(top.x + 4.0f, bottom), accent, rounding, ImDrawFlags_RoundCornersLeft);
	list->ChannelsMerge();
	if (false == m_track_mode_notice.empty())
	{
		ImGui::Spacing();
		ImGui::PushTextWrapPos(ImGui::GetWindowContentRegionMax().x - 8.0f);
		ImGui::TextColored(ui_style::Ink(ImVec4(1.0f, 0.7f, 0.2f, 1.0f)), "%s", m_track_mode_notice.c_str());
		ImGui::PopTextWrapPos();
	}
	ImGui::Spacing();
}

void editor_mode::track_rename(TTrack &Track, std::string const &Name)
{
	auto const current{Track.name() == "none" ? std::string{} : Track.name()};
	auto *track{&Track};
	auto const rename = [this, track, Name, current]() {
		if (track->m_editorremoved)
			return;
		auto const before{editor_track::capture(*track)};
		editor_track::rename(*track, Name);
		push_track_snapshot({{track, before}});
		auto &edit{m_track_name};
		sync_track_name(*track, track->name() == "none" ? std::string{} : track->name());
		edit.status = format(STR_C("Renamed from %s"), current.empty() ? STR_C("(no name)") : current.c_str());
	};
	// with the editing on the model: a name the scenarios of the map use goes only when the user says so
	if (model_on() && false == current.empty() && Name != current)
	{
		model_check_users({current}, rename, true);
		return;
	}
	rename();
}

// the name of the track taken into the field, with what uses it
void editor_mode::sync_track_name(TTrack const &Track, std::string const &current)
{
	auto &edit{m_track_name};
	edit.track = &Track;
	edit.synced = current;
	*std::format_to_n(edit.text.data(), edit.text.size() - 1, "{}", current.c_str()).out = '\0';
	edit.uses = editor_track::uses_of_name(Track);
}

// the track renamed to what the field has, if it's a name it can take
void editor_mode::apply_track_name(TTrack &Track)
{
	std::string name{m_track_name.text.data()};
	if (std::string reason; false == editor_track::name_valid(Track, name, reason))
		return;
	track_rename(Track, name);
}

// the button giving the track the name typed, and what the change comes to
void editor_mode::render_rename_button(TTrack &Track, std::string const &current, std::string const &typed)
{
	auto const &edit{m_track_name};
	auto const warned{false == edit.uses.events.empty() || false == edit.uses.loose.empty()};
	if (ImGui::SmallButton(warned ? STR_C("Rename anyway") : STR_C("Rename")))
		apply_track_name(Track);
	std::vector<std::string> notes;
	if (typed != edit.text.data())
		notes.push_back(format(STR_C("Saved as %s: the scenery keeps the names in lower case"), typed.c_str()));
	if (edit.uses.cells > 0 || edit.uses.includes > 0)
		notes.push_back(format(STR_C("The new name goes to %d memory cell(s) and %d include(s), the drives of a switch among them"), edit.uses.cells, edit.uses.includes));
	if (warned)
		notes.emplace_back(STR_C("The events listed below work until the scenery is loaded again; then they need the new name in their files"));
	if (false == notes.empty() && ImGui::IsItemHovered())
		ImGui::SetTooltip("%s", lines_of(notes).c_str());
	else if (notes.empty())
		item_tooltip("Gives the path the name typed");
}

// why the track can't have the name typed, and the way to the one which has it
void editor_mode::render_name_refused(std::string const &reason, TTrack *owner)
{
	ImGui::TextColored(ui_style::Ink(ImVec4(1.f, 0.45f, 0.35f, 1.f)), "%s", STR_C(reason.c_str()));
	if (owner != nullptr)
	{
		ImGui::SameLine();
		auto const look{ImGui::SmallButton(STR_C("Look at it"))};
		item_tooltip("Takes the camera to the track which already has this name");
		if (look)
			focus_track(*owner, 0, owner->location());
	}
}

namespace
{
// the first four of the names, and how many more there are
std::string first_names(std::vector<std::string> const &Names)
{
	std::string result;
	for (std::size_t i = 0; i < Names.size() && i < 4; ++i)
		result += (i > 0 ? ", " : "") + Names[i];
	if (Names.size() > 4)
		result += format(" (+%d)", static_cast<int>(Names.size() - 4));
	return result;
}
} // namespace

void editor_mode::render_track_name(TTrack &Track)
{
	auto &edit{m_track_name};
	auto const current{Track.name() == "none" ? std::string{} : Track.name()};
	if (edit.track != &Track)
	{
		sync_track_name(Track, current);
		edit.status.clear();
	}
	else if (edit.synced != current && edit.synced == edit.text.data())
		sync_track_name(Track, current);

	if (std::string why; false == scene::Layers.editable(&Track, &why))
	{
		ImGui::Text(STR_C("Name: %s"), current.empty() ? STR_C("(no name)") : current.c_str());
		ImGui::SameLine();
		ImGui::TextDisabled(STR_C("(can't be changed: %s)"), why.c_str());
		return;
	}
	if (begin_fields("##tracknamefields", 0.3f))
	{
		field_row("Name##trackname");
		if (ImGui::InputTextWithHint("##trackname", STR_C("(no name)"), edit.text.data(), edit.text.size(), ImGuiInputTextFlags_EnterReturnsTrue | ImGuiInputTextFlags_CharsNoBlank))
			apply_track_name(Track);
		if (ImGui::IsItemHovered())
			ImGui::SetTooltip("%s", STR_C("Enter renames the path, Esc while typing takes the text back.\nThe events, memory cells and the map of the game find the path by its name"));
		ImGui::EndTable();
	}
	std::string typed{edit.text.data()};
	if (typed == edit.synced)
	{
		if (false == edit.status.empty())
		{
			ImGui::SameLine();
			ImGui::TextColored(ui_style::Ink(ImVec4(0.5f, 0.9f, 0.5f, 1.f)), "%s", edit.status.c_str());
		}
		return;
	}
	std::string reason;
	TTrack *owner{nullptr};
	auto const valid{editor_track::name_valid(Track, typed, reason, &owner)};
	ImGui::SameLine();
	if (valid)
		render_rename_button(Track, current, typed);
	ImGui::SameLine();
	auto const keep{ImGui::SmallButton(STR_C("Keep the old"))};
	item_tooltip("Drops the name typed and puts the present name of the path back in the field");
	if (keep)
	{
		*std::format_to_n(edit.text.data(), edit.text.size() - 1, "{}", edit.synced.c_str()).out = '\0';
		return;
	}
	if (false == valid)
	{
		render_name_refused(reason, owner);
		return;
	}
	if (false == edit.uses.events.empty())
		ImGui::TextColored(ui_style::Ink(ImVec4(1.f, 0.75f, 0.3f, 1.f)), STR_C("These events aim at the path by the old name and the editor doesn't write them: %s"), first_names(edit.uses.events).c_str());
	if (false == edit.uses.loose.empty())
		ImGui::TextColored(ui_style::Ink(ImVec4(1.f, 0.75f, 0.3f, 1.f)), STR_C("These events belong to the path by the old name: %s"), first_names(edit.uses.loose).c_str());
}

// the switch shown by the switch tool, or the first one of a double switch, along the axis from its start to the end of its main track
struct editor_mode::turnout_view
{
	TTrack *track{nullptr};
	std::optional<double_switch> set;
	glm::dvec3 origin{0.0};
	glm::dvec2 axis{0.0, 1.0};
	glm::dvec2 normal{-1.0, 0.0};
	double length{0.0};
	double offset{0.0}; // of the end of the diverging track across the axis
	double angle{0.0}; // between the tracks at that end
};

namespace
{
// the tracks of a switch along its axis and across it, and how far they reach
struct turnout_lines
{
	std::vector<std::vector<glm::dvec2>> lines;
	double far_along{0.0};
	double low_across{0.0};
	double high_across{0.0};
};

turnout_lines turnout_lines_of(std::span<TTrack *const> switches, glm::dvec3 const &origin, glm::dvec2 const &axis, glm::dvec2 const &normal)
{
	auto const local = [&origin, &axis, &normal](glm::dvec3 const &Point) {
		glm::dvec2 const relative{Point.x - origin.x, Point.z - origin.z};
		return glm::dvec2{glm::dot(relative, axis), glm::dot(relative, normal)};
	};
	turnout_lines shape;
	auto &[lines, far_along, low_across, high_across]{shape};
	for (auto const *each : switches)
		for (auto const &path : each->m_paths)
		{
			geometry::bezier const curve{path};
			std::vector<glm::dvec2> points;
			for (int i = 0; i <= 24; ++i)
			{
				auto const point{local(curve.point(i / 24.0))};
				far_along = std::max(far_along, point.x);
				low_across = std::min(low_across, point.y);
				high_across = std::max(high_across, point.y);
				points.push_back(point);
			}
			lines.push_back(std::move(points));
		}
	return shape;
}

// where a point of the switch is drawn, given along its axis and across it
struct turnout_scale
{
	float left;
	float base;
	float scale;
	ImVec2 screen(glm::dvec2 const &Point) const { return ImVec2(left + static_cast<float>(Point.x) * scale, base + static_cast<float>(Point.y) * scale); }
};

// the colour of the diverging tracks on the plan, read on the light panels too
ImU32 diverging_colour()
{
	return ImGui::GetColorU32(ui_style::Ink(ImVec4(1.0f, 0.82f, 0.24f, 1.0f)));
}

// the diverging tracks first, the main ones over them
void draw_turnout_lines(ImDrawList *list, std::vector<std::vector<glm::dvec2>> const &lines, turnout_scale const &place)
{
	for (auto const main : {false, true})
		for (auto const &line : lines)
		{
			if ((std::abs(line.back().y - line.front().y) < 0.05) != main)
				continue;
			std::vector<ImVec2> drawn;
			for (auto const &point : line)
				drawn.push_back(place.screen(point));
			list->AddPolyline(drawn.data(), static_cast<int>(drawn.size()), main ? ImGui::GetColorU32(ImGuiCol_Text) : diverging_colour(), 0, 2.0f);
		}
}

// the number of a switch in a circle, as on its row of the panel and in the view
void draw_switch_number(ImDrawList *list, ImVec2 const &centre, std::size_t const number, bool const lit)
{
	auto const text{std::to_string(number)};
	auto const size{ImGui::CalcTextSize(text.c_str())};
	list->AddCircleFilled(centre, std::round(ImGui::GetFontSize() * 0.62f), lit ? IM_COL32(255, 210, 60, 255) : IM_COL32(52, 98, 216, 255));
	list->AddText(ImVec2(std::round(centre.x - size.x * 0.5f), std::round(centre.y - size.y * 0.5f)), lit ? IM_COL32(20, 20, 20, 255) : IM_COL32(255, 255, 255, 255), text.c_str());
}

// a model of timbers by the name of its file alone, the way to it is in the tooltip; none chosen: what's laid then
std::string timber_label(std::string_view const Model)
{
	if (false == Model.empty())
		return std::string{Model.substr(Model.find_last_of('/') + 1)};
	if (Global.Sleepers3D.empty())
		return STR_C("none, only the ballast");
	return format(STR_C("default (%s)"), Global.Sleepers3D.substr(Global.Sleepers3D.find_last_of('/') + 1).c_str());
}

// the drives in a list open, the one standing marked: the one picked now, -1 none
int picked_drive(auto const &Drives, int const Standing)
{
	auto picked{-1};
	for (int i = 0; i < static_cast<int>(Drives.size()); ++i)
		if (ImGui::Selectable(Drives[i].name.c_str(), i == Standing))
			picked = i;
	return picked;
}

// the same list for a switch without a drive, in a field of its own
int picked_missing_drive(auto const &Drives)
{
	if (false == ImGui::BeginCombo("##missing", STR_C("none, choose...")))
		return -1;
	auto const picked{picked_drive(Drives, -1)};
	ImGui::EndCombo();
	return picked;
}

// the family of a drive found by a switch, -2 where none stands there
int family_of(auto const &Drive)
{
	return Drive.has_value() ? Drive->family : -2;
}
} // namespace

// the switch in plan at one scale: the main track white, the diverging one yellow, the angle at its end, the length under
void editor_mode::draw_turnout_plan(turnout_view const &view, std::string const &about)
{
	auto const &diverging{view.track->m_paths[1]};
	auto const offset{view.offset};
	auto const angle{view.angle};
	auto const font{ImGui::GetFontSize()};
	auto const width{ImGui::GetContentRegionAvail().x};
	auto const height{std::round(font * 4.2f)};
	auto const top{ImGui::GetCursorScreenPos()};
	ImGui::Dummy(ImVec2(width, height));
	if (false == about.empty() && ImGui::IsItemHovered())
		ImGui::SetTooltip("%s", about.c_str());
	auto *list{ImGui::GetWindowDrawList()};
	list->AddRectFilled(top, ImVec2(top.x + width, top.y + height), ImGui::GetColorU32(ImGuiCol_FrameBg), std::round(font * 0.35f));
	std::vector switches{view.track};
	if (view.set.has_value())
		switches.push_back(view.set->second);
	auto const shape{turnout_lines_of(switches, view.origin, view.axis, view.normal)};
	auto const far_along{shape.far_along};
	auto const low_across{shape.low_across};
	auto const high_across{shape.high_across};
	auto const pad{std::round(font * 0.7f)};
	auto const label{ImGui::GetTextLineHeight()};
	auto const room{height - 2.0f * pad - label};
	auto const scale{static_cast<float>(std::min((width - 2.0 * pad) / std::max(1.0, far_along), room / std::max(0.5, high_across - low_across)))};
	auto const base{top.y + pad + (room - static_cast<float>(high_across - low_across) * scale) * 0.5f - static_cast<float>(low_across) * scale};
	turnout_scale const place{top.x + pad, base, scale};
	draw_turnout_lines(list, shape.lines, place);
	// the point of the blades, and the angle at the end of the diverging track
	list->AddCircleFilled(place.screen(glm::dvec2{0.0, 0.0}), 3.0f, IM_COL32(230, 80, 230, 255));
	if (angle > 1e-6)
	{
		auto const text{format("1:%.1f", 1.0 / std::tan(angle))};
		auto const size{ImGui::CalcTextSize(text.c_str())};
		auto const at{place.screen(glm::dvec2{far_along, offset})};
		list->AddText(ImVec2(std::round(at.x - size.x - 2.0f), std::round(offset > 0.0 ? at.y - size.y - 1.0f : at.y + 1.0f)), diverging_colour(), text.c_str());
	}
	if (diverging.radius > 0.0f)
	{
		auto const text{format("R %.0f", static_cast<double>(diverging.radius))};
		auto const size{ImGui::CalcTextSize(text.c_str())};
		auto const at{place.screen(glm::dvec2{far_along * 0.45, offset * 0.25})};
		list->AddText(ImVec2(std::round(at.x - size.x * 0.5f), std::round(offset > 0.0 ? at.y + 3.0f : at.y - size.y - 3.0f)), diverging_colour(), text.c_str());
	}
	auto const text{format("%.2f m", far_along)};
	auto const size{ImGui::CalcTextSize(text.c_str())};
	auto const y{top.y + height - pad * 0.4f - label};
	list->AddLine(ImVec2(top.x + pad, y + label * 0.5f), ImVec2(top.x + width - pad, y + label * 0.5f), ImGui::GetColorU32(ImGuiCol_TextDisabled, 0.5f));
	list->AddRectFilled(ImVec2(top.x + (width - size.x) * 0.5f - 4.0f, y), ImVec2(top.x + (width + size.x) * 0.5f + 4.0f, y + label), ImGui::GetColorU32(ImGuiCol_FrameBg));
	list->AddText(ImVec2(std::round(top.x + (width - size.x) * 0.5f), y), ImGui::GetColorU32(ImGuiCol_TextDisabled), text.c_str());
}

// the drives to put in place of the one of the family
void editor_mode::render_drive_items(TTrack const &Switch, int const family)
{
	for (int i = 0; i < static_cast<int>(m_switch.drives.size()); ++i)
		if (ImGui::Selectable(m_switch.drives[i].name.c_str(), family == i) && i != family)
			replace_switch_drive(Switch, i, false);
}

// the drive standing by the switch: another one in its place, the side it's on
void editor_mode::render_standing_drive(TTrack const &Switch, switch_drive const &drive)
{
	auto const family{drive.family};
	auto const variant{drive.index};
	// a drive not described for the editor is shown by its file
	auto const described{family >= 0 && family < static_cast<int>(m_switch.drives.size())};
	auto const &file{drive.standing.file};
	auto const shown{described ? m_switch.drives[family].name : format("%s (%s)", file.substr(file.find_last_of('/') + 1).c_str(), STR_C("not described"))};
	if (begin_fields("##standingdrive", 0.3f))
	{
		field_row("Drive##standing");
		if (false == described)
			ImGui::TextUnformatted(shown.c_str());
		else if (ImGui::BeginCombo("##standing", shown.c_str()))
		{
			render_drive_items(Switch, family);
			ImGui::EndCombo();
		}
		if (described && ImGui::IsItemHovered())
			ImGui::SetTooltip("%s\n%s", STR_C("Puts another drive in place of the drive of this switch, on the same side"), format(STR_C("Drive: events %s+ and %s- switch it, also in the map"), Switch.name().c_str(), Switch.name().c_str()).c_str());
		ImGui::EndTable();
	}
	int side{((variant >> 1) == (variant & 1)) ? 0 : 1};
	if (false == described)
	{
		ImGui::PushTextWrapPos(0.0f);
		ImGui::TextDisabled("%s", STR_C("A drive not described for the editor, as the one of a double switch, which may also set the speed or carry the ballast of the switch: the editor keeps it as it is, it stays where it is when the switch is moved and goes when the last switch it throws is deleted"));
		ImGui::PopTextWrapPos();
	}
	else if (segmented("standingside", side, {{0, STR_C("diverging side"), "Puts the drive of the switch on the other side of the track: the same drive, its variant for the other side"},
	                                     {1, STR_C("other side"), "Puts the drive of the switch on the other side of the track: the same drive, its variant for the other side"}}))
		flip_switch_drive(Switch);
}

// the drive of the switch, or one to put by it
void editor_mode::render_turnout_drive(TTrack &Switch)
{
	ImGui::PushID(&Switch);
	if (false == EditorIncludes.scanned())
		ImGui::TextDisabled("%s", STR_C("Looking for the templates..."));
	else if (auto const drive{find_switch_drive(Switch, false)})
		render_standing_drive(Switch, *drive);
	else if ((simulation::Events.FindEvent(Switch.name() + "+") != nullptr && simulation::Events.FindEvent(Switch.name() + "-") != nullptr) || (m_track_name.track == &Switch && m_track_name.uses.includes > 0))
		ImGui::TextDisabled(STR_C("Drive: events %s+ and %s- switch it, also in the map"), Switch.name().c_str(), Switch.name().c_str());
	else
	{
		ImGui::TextColored(ui_style::Ink(ImVec4(1.0f, 0.7f, 0.2f, 1.0f)), "%s", STR_C("No drive: the switch can't be switched during the game"));
		// the same list as of a drive standing: what's picked is put by the switch at once
		scan_switch_drives(false);
		if (m_switch.drives.empty())
			ImGui::TextDisabled("%s", STR_C("No switch drive models"));
		else if (begin_fields("##missingdrive", 0.3f))
		{
			field_row("Drive##standing");
			auto const picked{picked_missing_drive(m_switch.drives)};
			item_tooltip("Puts the drive picked by the switch");
			if (picked >= 0)
				set_switch_drives({&Switch}, picked);
			ImGui::EndTable();
		}
	}
	ImGui::PopID();
}

void editor_mode::render_switch_equipment(TTrack &Track)
{
	auto const slip{slip_of(Track)};
	auto const set{double_of(Track)};
	std::vector<TTrack *> switches;
	std::vector<TTrack *> parts;
	if (slip.has_value())
	{
		switches = slip->switches;
		parts = slip->parts;
	}
	else if (set.has_value())
	{
		switches = {set->first, set->second};
		parts = {set->first, set->link, set->second};
	}
	else if (Track.eType == tt_Switch)
	{
		parts = {&Track};
		switches = parts;
	}
	else if (false == Track.m_crossings.empty())
	{
		// a crossing has no drive, only the timbers, of both its tracks
		parts = {&Track};
		for (auto *other : Track.m_crossings)
			if (other != nullptr && false == other->m_editorremoved)
				parts.push_back(other);
	}
	else
		return;
	auto const open{switches.empty() ? ImGui::CollapsingHeader(STR_C("Timbers##switchequipment"), ImGuiTreeNodeFlags_DefaultOpen) : ImGui::CollapsingHeader(STR_C("Drive and timbers##switchequipment"), ImGuiTreeNodeFlags_DefaultOpen)};
	item_tooltip("The drives which throw the switches, each by its switch, and the model of the timbers under them");
	if (false == open)
		return;
	ImGui::PushID("switchequipment");
	// the timbers of a set come before the list of its drives, which would push them out of sight
	if (switches.size() > 1)
	{
		render_equipment_timbers(parts);
		render_equipment_plan(parts, switches);
		render_equipment_drives(switches);
	}
	else
	{
		if (switches.size() == 1)
			render_turnout_drive(*switches.front());
		render_equipment_timbers(parts);
	}
	ImGui::PopID();
}

// the slip or the double switch in plan, drawn wider across than it is, with the numbers of its switches at their blades
void editor_mode::render_equipment_plan(std::vector<TTrack *> const &Parts, std::vector<TTrack *> const &Switches)
{
	auto const &first{Switches.front()->m_paths.front()};
	auto const origin{first.points[segment_data::point::start]};
	auto const chord{plan_of(first.points[segment_data::point::end] - origin)};
	if (glm::length(chord) < 1e-3)
		return;
	auto const axis{glm::normalize(chord)};
	glm::dvec2 const normal{-axis.y, axis.x};
	auto shape{turnout_lines_of(Parts, origin, axis, normal)};
	glm::dvec2 low{0.0};
	glm::dvec2 high{0.0};
	for (auto const &line : shape.lines)
		for (auto const &point : line)
		{
			low = glm::min(low, point);
			high = glm::max(high, point);
		}
	auto const font{ImGui::GetFontSize()};
	auto const width{ImGui::GetContentRegionAvail().x};
	auto const height{std::round(font * 6.0f)};
	auto const top{ImGui::GetCursorScreenPos()};
	auto const clicked{ImGui::InvisibleButton("##plan", ImVec2(width, height))};
	auto const over{ImGui::IsItemHovered()};
	auto *list{ImGui::GetWindowDrawList()};
	list->AddRectFilled(top, ImVec2(top.x + width, top.y + height), ImGui::GetColorU32(ImGuiCol_FrameBg), std::round(font * 0.35f));
	// the numbers beside the tracks have room at the edges
	auto const pad{std::round(font * 1.4f)};
	auto const scale{(width - 2.0 * pad) / std::max(1.0, high.x - low.x)};
	auto const stretch{std::clamp((height - 2.0 * pad) / (std::max(0.5, high.y - low.y) * scale), 1.0, 4.0)};
	auto const middle{0.5 * (low.y + high.y)};
	for (auto &line : shape.lines)
		for (auto &point : line)
			point.y = (point.y - middle) * stretch;
	turnout_scale const place{top.x + pad - static_cast<float>(low.x * scale), top.y + 0.5f * height, static_cast<float>(scale)};
	draw_turnout_lines(list, shape.lines, place);
	TTrack *picked{nullptr};
	for (std::size_t i = 0; i < Switches.size(); ++i)
	{
		auto const relative{plan_of(Switches[i]->m_paths.front().points[segment_data::point::start] - origin)};
		glm::dvec2 const blades{glm::dot(relative, axis), (glm::dot(relative, normal) - middle) * stretch};
		auto const at{place.screen(blades)};
		list->AddCircleFilled(at, 3.0f, IM_COL32(230, 80, 230, 255));
		auto const beside{std::round(font * (blades.y < 0.0 ? -0.95f : 0.95f))};
		ImVec2 const centre{at.x, at.y + beside};
		// a number is a button, as its row under the plan
		auto const mouse{ImGui::GetMousePos()};
		auto const pointed{over && std::hypot(mouse.x - centre.x, mouse.y - centre.y) < font * 0.9f};
		draw_switch_number(list, centre, i + 1, pointed || Switches[i] == selected_track());
		if (false == pointed)
			continue;
		point_at_switch(*Switches[i]);
		if (clicked)
			picked = Switches[i];
	}
	if (picked != nullptr && picked != selected_track())
		select_track(picked);
}

// the switch the mouse is over on the panel, lit up in the view
void editor_mode::point_at_switch(TTrack const &Switch)
{
	m_equipment_hovered = &Switch;
	m_equipment_frame = ImGui::GetFrameCount();
	ImGui::SetMouseCursor(ImGuiMouseCursor_Hand);
	ImGui::SetTooltip("%s\n%s", Switch.name().c_str(), STR_C("Lights the switch up in the view, a click selects it"));
}

// the drive of each switch of the set under its number and name; one for all of them first
void editor_mode::render_equipment_drives(std::vector<TTrack *> const &Switches)
{
	scan_switch_drives(false);
	if (auto const &families{m_switch.drives}; EditorIncludes.scanned() && false == families.empty() && begin_fields("##alldrives", 0.4f))
	{
		std::vector<int> standing;
		for (auto const *track : Switches)
			standing.push_back(family_of(find_switch_drive(*track, false)));
		auto const same{std::ranges::all_of(standing, [&standing](int const Family) { return Family == standing.front(); })};
		auto const known{same && standing.front() >= 0 && standing.front() < static_cast<int>(families.size())};
		auto label{std::string{STR_C("different")}};
		if (known)
			label = families[standing.front()].name;
		else if (same)
			label = STR_C("none, choose...");
		field_row("Drives of all##switchequipment");
		if (ImGui::BeginCombo("##alldrives", label.c_str()))
		{
			if (auto const picked{picked_drive(families, known ? standing.front() : -1)}; picked >= 0)
				set_switch_drives(Switches, picked);
			ImGui::EndCombo();
		}
		item_tooltip("Puts this drive by every switch of the set, in place of the ones standing there, in one step of the undo");
		ImGui::EndTable();
	}
	for (std::size_t i = 0; i < Switches.size(); ++i)
	{
		auto &track{*Switches[i]};
		auto const selected{&track == selected_track()};
		ImGui::PushID(&track);
		ImGui::Separator();
		auto const at{ImGui::GetCursorScreenPos()};
		auto const room{std::round(ImGui::GetFontSize() * 1.8f)};
		if (ImGui::Selectable("##switch", selected, 0, ImVec2(0.0f, ImGui::GetFrameHeight())) && false == selected)
			select_track(&track);
		if (ImGui::IsItemHovered())
			point_at_switch(track);
		auto *list{ImGui::GetWindowDrawList()};
		draw_switch_number(list, ImVec2(at.x + room * 0.5f, at.y + ImGui::GetFrameHeight() * 0.5f), i + 1, selected);
		list->AddText(ImVec2(at.x + room, at.y + ImGui::GetStyle().FramePadding.y), ImGui::GetColorU32(ImGuiCol_Text), track.name().c_str());
		ImGui::PopID();
		render_turnout_drive(track);
	}
	ImGui::Separator();
}

void editor_mode::set_switch_drives(std::vector<TTrack *> const &Switches, int const Family)
{
	// the choice for the next switch laid isn't changed by it
	auto const chosen{m_switch.drive};
	auto done{0};
	std::string refusals;
	for (auto const *track : Switches)
	{
		auto const standing{find_switch_drive(*track)};
		if (standing.has_value() && standing->family == Family)
			continue;
		m_switch.drive = Family;
		if (standing.has_value() ? replace_switch_drive(*track, Family, false) : place_switch_drive(*track))
		{
			if (done > 0)
				join_last_steps();
			++done;
		}
		else
			refusals += (refusals.empty() ? "" : "\n") + track->name() + ": " + m_switch.status;
	}
	m_switch.drive = chosen;
	m_switch.status = refusals.empty() ? format(STR_P("Drive set at %d switch", "Drive set at %d switches", static_cast<long long>(done)), done) : refused(refusals);
	ui()->set_status(m_switch.status, false == refusals.empty());
}

// the model of the timbers under the tracks of the set which cross or part, the same for all of them
void editor_mode::render_equipment_timbers(std::vector<TTrack *> const &Tracks)
{
	// all the parts of the set: the curves inside a slip cross no rails, but their ballast lies over its timbers too
	if (Tracks.empty() || false == begin_fields("##timbers", 0.4f))
		return;
	auto const &model{Tracks.front()->m_timber_model_name};
	auto const same{std::ranges::all_of(Tracks, [&model](TTrack const *Track) { return Track->m_timber_model_name == model; })};
	std::optional<std::string> picked;
	field_row("Timbers##switchequipmentfield");
	// nothing to choose from and nothing to take off: the list stays shut, the reason under it
	auto const models{std::ranges::any_of(track_sleepers::pack_models(), [](track_sleepers::pack_model const &Model) { return Model.timber; })};
	ImGui::BeginDisabled(false == models && same && model.empty());
	if (ImGui::BeginCombo("##timbers", same ? timber_label(model).c_str() : STR_C("different")))
	{
		if (ImGui::Selectable(timber_label({}).c_str(), same && model.empty()))
			picked = std::string{};
		for (auto const &choice : track_sleepers::pack_models())
			if (choice.timber && ImGui::Selectable(timber_label(choice.name).c_str(), same && model == choice.name))
				picked = choice.name;
		ImGui::EndCombo();
	}
	ImGui::EndDisabled();
	if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
		ImGui::SetTooltip("%s\n%s", STR_C("The model of the timbers under the whole switch, slip or crossing. The tracks behind it with sleeper models of their own go on with its timbers where their sleepers would meet"), model.c_str());
	ImGui::EndTable();
	if (false == models)
		ImGui::TextDisabled("%s", STR_C("No timber models in the game data"));
	if (picked.has_value() && (false == same || *picked != model))
		tracks_apply(Tracks, [&picked](TTrack &Track) {
			if (Track.m_timber_model_name == *picked)
				return false;
			Track.m_timber_model_name = *picked;
			Track.m_timber_skin_name.clear();
			return true;
		}, true, "Timber model");
}

// the movable nose of the frog of the switch
void editor_mode::render_turnout_frogs(TTrack *track)
{
	bool movable{track->SwitchExtension->m_movablenose};
	char const *const nosetip{"The nose of the frog moves with the blades over to the wing rail of the track set, leaving no gap; the frog has no check rails"};
	toggle_chips("switchfrogs", {{STR_C("Movable nose"), &movable, nosetip}});
	if (movable != track->SwitchExtension->m_movablenose)
	{
		auto const before{editor_track::capture(*track)};
		track->SwitchExtension->m_movablenose = movable;
		push_track_snapshot({{track, before}});
		editor_track::commit_parameters(*track);
	}
}

// the double switch mirrored in the axis of its first switch
void editor_mode::flip_double_turnout(turnout_view const &view)
{
	auto const &set{view.set};
	auto const &origin{view.origin};
	auto const &normal{view.normal};
	auto const mirror = [&normal](glm::dvec3 const &Vector) {
		auto const across{glm::dot(plan_of(Vector), normal)};
		return glm::dvec3{Vector.x - 2.0 * across * normal.x, Vector.y, Vector.z - 2.0 * across * normal.y};
	};
	auto paths{double_paths(*set)};
	for (auto &path : paths)
		path.transform([&origin, &mirror](glm::dvec3 const &Point) { return origin + mirror(Point - origin); }, mirror);
	std::string status;
	if (false == move_double_paths(*set, paths, status))
		ui()->set_status(status, true);
	else
	{
		if (auto entry{switch_store::named(*set->first)})
		{
			switch_store::place(*entry, *set->first);
			switch_store::classify(*entry, *set->first);
			switch_store::put(*entry, alignment_store::layer_of(*set->first));
		}
		switch_store::follow();
		records_to_history();
		straight_refresh();
		if (false == status.empty())
			ui()->set_status(status, true);
	}
}

namespace
{
// the own shape of the switch mirrored in its axis, to be laid in place of it
editor_track::switch_template mirrored_template(TTrack *track, glm::dvec3 const &origin, glm::dvec2 const &axis, glm::dvec2 const &normal, int const side)
{
	editor_track::switch_template own;
	own.source = track;
	for (int i = 0; i < 2; ++i)
	{
		auto &local{own.local[i]};
		local = track->m_paths[i];
		auto const tolocal = [&axis, &normal, side](glm::dvec3 const &Vector) { return glm::dvec3{glm::dot(plan_of(Vector), normal) * side, Vector.y, glm::dot(plan_of(Vector), axis)}; };
		local.transform([&tolocal, &origin](glm::dvec3 const &Point) { return tolocal(Point - origin); }, tolocal);
		if (side < 0)
		{
			local.rolls = {-local.rolls[0], -local.rolls[1]};
			for (auto &piece : local.pieces)
				piece.rolls = {-piece.rolls[0], -piece.rolls[1]};
		}
	}
	return own;
}
} // namespace

// the switch turned over: of its template where it's bent into a curve, else its own shape mirrored
void editor_mode::flip_turnout(turnout_view const &view)
{
	auto *track{view.track};
	auto const &main{track->m_paths[0]};
	auto const &origin{view.origin};
	auto const &axis{view.axis};
	auto const &normal{view.normal};
	auto &tool{m_switch};
	int const side{view.offset > 0.0 ? 1 : -1};
	std::string notes;
	bool done{false};
	if (geometry::has_controls(main))
	{
		// bent into a curve: bent into it again of its template, turned over
		if (auto const index{switch_template_index(*track)}; index >= 0)
			done = apply_switch_template(*track, tool.templates[index], true, notes);
		else
			notes = STR_C("A switch bent into a curve of no template of the catalogue isn't flipped: delete it and lay it again");
	}
	else
	{
		// its own shape, mirrored
		done = apply_switch_template(*track, mirrored_template(track, origin, axis, normal, side), true, notes);
	}
	if (false == notes.empty())
		ui()->set_status(notes, false == done);
}

void editor_mode::render_turnout_flip(turnout_view const &view)
{
	auto const *track{view.track};
	// a switch of a connection laid whole or of a slip turns over with it only
	auto const flips{template_change_blocked(*track).empty() && false == slip_of(*track).has_value() && false == crossover_of(*track).has_value()};
	if (flips && view.set.has_value() && ImGui::Button(STR_C("Flip the side")))
		flip_double_turnout(view);
	else if (flips && false == view.set.has_value() && ImGui::Button(STR_C("Flip the side")))
		flip_turnout(view);
	if (flips)
		item_tooltip("Mirrors the switch: the diverging track goes to the other side");
}

// one bent into a curve slides along it, the tracks next to it keeping a metre; its curve found only while the settings are open
void editor_mode::render_bent_turnout_slide(TTrack *track)
{
	auto &tool{m_switch};
	std::vector<curve_sample> bentframe;
	std::array<TTrack *, 2> bentsides{};
	double bentstation{0.0};
	if (bent_switch_frame(*track, bentframe, bentsides, bentstation))
	{
		auto const along{nearest_station(bentframe, track->m_paths.front().points[segment_data::point::end]) - bentstation};
		auto const back{std::max(0.0, bentstation)};
		auto const ahead{std::max(0.0, bentframe.back().station - bentstation - along)};
		switch_position_title();
		ImGui::PushItemWidth(100.0f);
		ImGui::InputDouble("##switchslide", &tool.slide_typed, 0.0, 0.0, "%.2f m");
		item_tooltip("How far to slide the switch, in m; + goes towards the frog, - back");
		ImGui::PopItemWidth();
		ImGui::SameLine();
		if (ImGui::Button(STR_C("Slide along the curve")))
			slide_switch(*track, std::clamp(tool.slide_typed, -back, ahead));
		if (ImGui::IsItemHovered())
			ImGui::SetTooltip("%s\n%s", STR_C("Moves the switch along the curve it's bent into by the distance typed, + towards the frog; the tracks of the curve on both sides get shorter or longer, one taken up whole goes and the switch joins what it joined, P4 of another switch say. Dragging the switch with the mouse does the same"),
			                  format(STR_C("Room on the curve: %.2f m back, %.2f m ahead"), back, ahead).c_str());
	}
}

void editor_mode::render_turnout_slide(turnout_view const &view)
{
	auto *track{view.track};
	auto const &set{view.set};
	auto &tool{m_switch};
	double low{0.0};
	double high{0.0};
	double reach{view.length};
	auto const slides{switch_slides(*track) && (set.has_value() ? (set->branched() || switch_slides(*set->second)) && double_room(*set, low, high, reach, m_switch.status) : switch_room(*track, low, high, m_switch.status))};
	ImGui::PushID("turnout");
	if (ImGui::TreeNode(STR_C("More settings")))
	{
		if (slides)
		{
			switch_position_title();
			ImGui::PushItemWidth(100.0f);
			ImGui::InputDouble("##switchslide", &tool.slide_typed, 0.0, 0.0, "%.2f m");
			item_tooltip("How far to slide the switch, in m; + goes towards the frog, - back");
			ImGui::PopItemWidth();
			ImGui::SameLine();
			if (ImGui::Button(STR_C("Slide along the straight")))
				slide_switch(*track, std::clamp(tool.slide_typed, low, high - reach));
			if (ImGui::IsItemHovered())
				ImGui::SetTooltip("%s\n%s", STR_C("Moves the switch along its straight by the distance typed, + towards the frog; the straight paths on both sides get shorter or longer. Dragging the switch with the mouse does the same"),
				                  format(STR_C("Room on the straight: %.2f m back, %.2f m ahead"), -low, high - reach).c_str());
		}
		else if (false == set.has_value())
			render_bent_turnout_slide(track);
		ImGui::TreePop();
	}
	ImGui::PopID();
}

void editor_mode::render_turnout_ui()
{
	auto *track{selected_track()};
	if (track == nullptr || track->eType != tt_Switch || track->m_paths.size() < 2)
		return;
	auto const set{double_of(*track)};
	if (set.has_value())
		track = set->first;
	auto const &main{track->m_paths[0]};
	auto const &diverging{track->m_paths[1]};
	auto const origin{main.points[segment_data::point::start]};
	auto const chord{plan_of(main.points[segment_data::point::end] - origin)};
	auto const &control2{diverging.points[segment_data::point::control2]};
	auto const control{glm::length(plan_of(control2)) > 1e-6 ? control2 : diverging.points[segment_data::point::start] - diverging.points[segment_data::point::end]};
	if (glm::length(chord) < 1e-3 || glm::length(plan_of(control)) < 1e-6)
	{
		ImGui::TextColored(ui_style::Ink(ImVec4(1.0f, 0.4f, 0.3f, 1.0f)), "%s", STR_C("The geometry of this switch is degenerate, it can't be edited here"));
		return;
	}
	glm::dvec2 const axis{glm::normalize(chord)};
	glm::dvec2 const normal{-axis.y, axis.x};
	auto const length{glm::dot(chord, axis)};
	glm::dvec2 const end{diverging.points[segment_data::point::end].x - origin.x, diverging.points[segment_data::point::end].z - origin.z};
	auto const offset{glm::dot(end, normal)};
	glm::dvec2 const tangent{glm::normalize(glm::dvec2{-control.x, -control.z})};
	auto const angle{std::atan2(std::abs(tangent.x * axis.y - tangent.y * axis.x), glm::dot(tangent, axis))};
	turnout_view const view{track, set, origin, axis, normal, length, offset, angle};
	std::string about;
	if (set.has_value())
	{
		auto const &second{set->second->m_paths.front()};
		about = format(STR_C("Double switch %s + %s: length %.3f m, the second switch starts %.3f m on"), set->first->name().c_str(), set->second->name().c_str(), glm::dot(plan_of(second.points[segment_data::point::end] - origin), axis), glm::dot(plan_of(second.points[segment_data::point::start] - origin), axis)) + "\n" +
		        format(STR_C("First switch: diverging %s, end offset %.3f m"), offset > 0.0 ? STR_C("right") : STR_C("left"), std::abs(offset));
	}
	else
		ImGui::Text(STR_C("Length %.3f m, diverging %s, end offset %.3f m"), length, offset > 0.0 ? STR_C("right") : STR_C("left"), std::abs(offset));
	draw_turnout_plan(view, about);
	render_switch_template(*track, false);
	// the name, the number, the rail and the kilometre of the switch, with what the scenery keeps of it
	if (ImGui::CollapsingHeader(STR_C("Details##switchdetails")))
	{
		render_track_name(*track);
		render_switch_record(*track);
		if (angle > 1e-6)
			ImGui::Text(STR_C("Angle 1:%.2f (%.4f deg), R in the entry %.0f m"), 1.0 / std::tan(angle), glm::degrees(angle), diverging.radius);
	}
	render_switch_equipment(*track);
	render_turnout_frogs(track);
	if (false == m_switch.status.empty())
		editor_flow::message_line(m_switch.status, m_switch.status == m_switch.refusal ? editor_flow::kRefused : ImGui::GetStyleColorVec4(ImGuiCol_Text));
	render_switch_way_out();

	ImGui::Separator();
	render_turnout_flip(view);
	render_turnout_slide(view);
	ImGui::Separator();
	ImGui::TextDisabled("%s", STR_C("The textures, the speed and the other properties of the switch are in the inspector"));
}

void editor_mode::path_events_changed(TTrack *track, editor_track::state const &before)
{
	push_track_snapshot({{track, before}});
	track->mark_dirty();
}

namespace
{

// why the event can't be given the name, none where it can
char const *rename_refusal(std::string const &Name, bool const Editable)
{
	if (false == valid_event_name(Name))
		return STR_C("An event name is one word: no spaces, ; , | or quotes, no // or /*, and not a number alone");
	if (false == Editable)
		return STR_C("The events can't change while vehicles stand on the path");
	return nullptr;
}

} // namespace

// an event of the list of the path; true when it was taken off
bool editor_mode::render_path_event(TTrack *track, int const list, std::size_t const i, bool const Bare, bool const editable_events, editor_track::state const &before)
{
	auto &events{editor_track::events(*track, list)};
	auto const &[eventName, event]{events[i]};
	// bound by the name of the path, not written in the file
	if (eventName.empty())
	{
		ImGui::TextDisabled(STR_C("%s  %s (by the name of the path)"), editor_track::event_keyword(list), event != nullptr ? STR_C("auto") : "?");
		return false;
	}
	ImGui::PushID(list * 1000 + static_cast<int>(i));
	auto const remove{ImGui::SmallButton("x")};
	item_tooltip("Takes this event off the path; not while vehicles stand on it");
	if (remove && editable_events)
	{
		events.erase(events.begin() + i);
		if (m_track_event_edit_list == list)
			m_track_event_edit_list = -1; // the rows below move up
		editor_track::bind_events(*track, m_track_events_missing);
		path_events_changed(track, before);
		ImGui::PopID();
		return true;
	}
	ImGui::SameLine();
	// an undo can put another event in the row being renamed
	if (m_track_event_edit_list == list && m_track_event_edit_index == i && eventName != m_track_event_edit_name)
		m_track_event_edit_list = -1;
	// the menu and the window show the same events: the field, and the keys, belong to the one which started the rename
	if (m_track_event_edit_list == list && m_track_event_edit_index == i && m_track_event_edit_bare == Bare)
	{
		// renamed in place: Enter keeps the new name, Esc leaves the old one
		ImGui::SetNextItemWidth(-1.0f);
		if (m_track_event_edit_focus)
		{
			ImGui::SetKeyboardFocusHere();
			m_track_event_edit_focus = false;
		}
		auto const entered{ImGui::InputText("##eventrename", m_track_event_edit.data(), m_track_event_edit.size(), ImGuiInputTextFlags_EnterReturnsTrue)};
		item_tooltip("The new name of the event; Enter keeps it, Esc leaves the old one");
		if (ImGui::IsKeyPressed(ImGuiKey_Escape))
			m_track_event_edit_list = -1;
		else if (entered)
		{
			m_track_event_edit_list = -1;
			// the loader reads the names of events in lower case
			auto const newName{ToLower(m_track_event_edit.data())};
			auto const changed{eventName != newName};
			if (auto const *refusal{changed ? rename_refusal(newName, editable_events) : nullptr}; refusal != nullptr)
				ui()->set_status(refusal, true);
			else if (changed)
			{
				events[i].first = newName;
				editor_track::bind_events(*track, m_track_events_missing);
				path_events_changed(track, before);
			}
		}
		ImGui::PopID();
		return false;
	}
	if (ImGui::SmallButton("E"))
	{
		if (false == editable_events)
			ui()->set_status(STR_C("The events can't change while vehicles stand on the path"), true);
		else if (eventName.size() >= m_track_event_edit.size())
			ui()->set_status(STR_C("The name is too long to be changed here"), true); // the field would cut it
		else
		{
			m_track_event_edit_list = list;
			m_track_event_edit_bare = Bare;
			m_track_event_edit_index = i;
			m_track_event_edit_name = eventName;
			m_track_event_edit_focus = true;
			*std::format_to_n(m_track_event_edit.data(), m_track_event_edit.size() - 1, "{}", eventName).out = '\0';
		}
	}
	item_tooltip("Changes the name of the event the path calls, not the event itself; not while vehicles stand on the path");
	ImGui::SameLine();
	if (event == nullptr)
		ImGui::TextColored(ui_style::Ink(ImVec4(1.0f, 0.5f, 0.3f, 1.0f)), STR_C("%s  %s (no such event)"), editor_track::event_keyword(list), eventName.c_str());
	else
		ImGui::Text("%s  %s", editor_track::event_keyword(list), eventName.c_str());
	ImGui::PopID();
	return false;
}

void editor_mode::render_path_events(TTrack &Track, bool const Bare)
{
	auto *track{&Track};
	if (m_track_events_for != track && false == ImGui::IsAnyItemActive())
	{
		m_track_events_for = track;
		m_track_event_edit_list = -1;
		m_track_event[0] = '\0';
		m_track_events_missing.clear();
	}
	auto const count{[&]() {
		std::size_t eventCount{0};
		for (int list = 0; list < 6; ++list)
			eventCount += editor_track::events(*track, list).size();
		return eventCount;
	}()};
	// Bare: inside the menu of the right click, which is the header already
	auto const open{Bare || ImGui::CollapsingHeader(format("%s (%zu)###trackevents", STR_C("Events"), count).c_str())};
	if (false == Bare)
		item_tooltip("The events the path sets off as the vehicles run on it, with their number");
	if (false == open)
		return;
	auto const before{editor_track::capture(*track)};
	ImGui::TextDisabled("%s", STR_C("What the track sets off as the vehicles run on it"));
	item_tooltip("event0: a vehicle with a crew stands on the path, event1: runs along it towards its start, event2: towards its end.\n"
	             "eventall0/1/2: the same for any vehicle");
	auto const editable_events{track->Dynamics.empty()};
	for (int list = 0; list < 6; ++list)
	{
		auto const &events{editor_track::events(*track, list)};
		for (std::size_t i = 0; i < events.size(); ++i)
			if (render_path_event(track, list, i, Bare, editable_events, before))
				break;
	}
	ImGui::PushItemWidth(100.0f);
	ImGui::Combo("##eventlist", &m_track_event_list, "event0\0event1\0event2\0eventall0\0eventall1\0eventall2\0");
	item_tooltip("The list the new event goes to: event0 a vehicle with a crew standing, event1 and event2 running towards the start or the end; eventall the same for any vehicle");
	ImGui::PopItemWidth();
	ImGui::SameLine();
	// the menu of the right click is as wide as its content, a field filling it would widen it every frame
	ImGui::PushItemWidth(Bare ? ImGui::GetFontSize() * 18.0f : -60.0f);
	auto const entered{ImGui::InputText("##eventname", m_track_event.data(), m_track_event.size(), ImGuiInputTextFlags_EnterReturnsTrue)};
	item_tooltip("Name of the event to add to the chosen list; Enter adds it");
	ImGui::PopItemWidth();
	ImGui::SameLine();
	auto const add{ImGui::Button(STR_C("Add"))};
	item_tooltip("Adds the event named beside to the chosen list. An event which doesn't exist is kept, and reported");
	if ((add || entered) && m_track_event[0] != '\0')
	{
		if (false == valid_event_name(m_track_event.data()))
		{
			ui()->set_status(STR_C("An event name is one word: no spaces, ; , | or quotes, no // or /*, and not a number alone"), true);
		}
		else if (false == editable_events)
		{
			ui()->set_status(STR_C("The events can't change while vehicles stand on the path"), true);
		}
		else
		{
			editor_track::events(*track, m_track_event_list).emplace_back(ToLower(m_track_event.data()), nullptr);
			editor_track::bind_events(*track, m_track_events_missing);
			path_events_changed(track, before);
			m_track_event[0] = '\0';
		}
	}
	if (false == m_track_events_missing.empty())
		ImGui::TextColored(ui_style::Ink(ImVec4(1.0f, 0.5f, 0.3f, 1.0f)), STR_C("No such events: %s"), m_track_events_missing.c_str());
}

// the track at a glance: tiles of its length, radius, grade, cant and speed, going on to the next row at the edge
void editor_mode::render_path_tiles(TTrack const *track) const
{
	auto const &path{track->m_paths.front()};
	geometry::bezier const curve{path};
	auto const length{curve.plan_length()};
	auto const first{curve.first(0.5)};
	auto const second{curve.second(0.5)};
	auto const speed{std::hypot(first.x, first.z)};
	auto const bend{speed > 1e-9 ? std::abs(first.x * second.z - first.z * second.x) / (speed * speed * speed) : 0.0};
	auto const straight{editor_track::is_straight(*track, m_straights.tolerance) || bend < 1e-5};
	auto const rise{path.points[segment_data::point::end].y - path.points[segment_data::point::start].y};
	auto const roll{std::max(std::abs(path.rolls[0]), std::abs(path.rolls[1]))};
	metric_tiles({{format("%.2f m", track->Length()), STR_C("length"), ImGui::GetColorU32(ImGuiCol_Text)},
	              {straight ? std::string{STR_C("straight")} : format("R %.0f m", 1.0 / bend), STR_C("plan"), straight ? ImGui::GetColorU32(ImGuiCol_Text) : overlay_color::grip},
	              {format("%+.1f mm/m", length > 1e-6 ? rise / length * 1000.0 : 0.0), STR_C("grade"), ImGui::GetColorU32(ImGuiCol_Text)},
	              {format("%.0f mm", 1500.0 * std::sin(glm::radians(static_cast<double>(roll)))), STR_C("cant"), IM_COL32(240, 170, 60, 255)},
	              {editor_track::velocity(*track) > 0.0 ? format("%.0f km/h", editor_track::velocity(*track)) : std::string{STR_C("no limit")}, STR_C("speed"), ImGui::GetColorU32(ImGuiCol_Text)}});
}

// the buttons of a switch by its name: to its tool, and thrown over
void editor_mode::render_path_switch_buttons(TTrack *track)
{
	if (track->eType == tt_Switch && m_track_tab == track_tab::path)
	{
		ImGui::SameLine();
		if (ImGui::SmallButton(ui::with_key(STR_C("Edit the switch"), editor_commands::command::tracks_switch)))
			show_track_tab(track_tab::turnout);
		item_tooltip("A switch: the turnout tool sets its geometry, side and drive");
	}
	if (track->eType == tt_Switch && track->SwitchExtension != nullptr)
	{
		ImGui::SameLine();
		if (ImGui::SmallButton(ui::with_key(STR_C("Throw"), editor_commands::command::tracks_throw_switch)))
			throw_switch(*track);
		item_tooltip(track->SwitchExtension->CurrentIndex ? "Set to the diverging track: throws it over to the main one. In the editor only, to see the blades and the route; the simulation starts with the switches set to the main track"
		                                                   : "Set to the main track: throws it over to the diverging one. In the editor only, to see the blades and the route; the simulation starts with the switches set to the main track");
	}
}

// the field of the geometry of the path just drawn: what the track was as its edit started, one step of the history as it ends
void editor_mode::finish_path_field(TTrack *track, editor_track::state const &before)
{
	if (ImGui::IsItemActivated())
		m_track_field_before = before;
	if (ImGui::IsItemDeactivatedAfterEdit())
	{
		push_track_snapshot({{track, m_track_field_before}});
		editor_track::commit({track});
	}
}

namespace
{
bool is_finite(glm::dvec3 const &Point)
{
	return std::isfinite(Point.x) && std::isfinite(Point.y) && std::isfinite(Point.z);
}
} // namespace

// the points of the path to pick
void editor_mode::render_path_points(TTrack const *track, int const i)
{
	for (auto const kind : kPointKinds)
	{
		editor_track::point_ref const point{i, kind};
		if (kind != editor_track::point_kind::start)
			ImGui::SameLine();
		std::string label = point_label(kind);
		if (editor_track::is_end(kind))
			label += editor_track::is_connected(*track, point) ? " (+)" : " (-)";
		if (ImGui::Selectable(label.c_str(), m_track_point == point, 0, ImVec2(90.0f, 0.0f)))
			m_track_point = (m_track_point == point ? editor_track::point_ref{} : point);
	}
	item_tooltip("(+) joined with another track, (-) a free end");
}

// the place of the end picked, or its control vector
void editor_mode::render_path_point_fields(TTrack *track, segment_data &path, editor_track::state const &before)
{
	auto const kind{m_track_point.kind};
	if (editor_track::is_end(kind))
	{
		if (auto position{path.points[kind == editor_track::point_kind::start ? segment_data::point::start : segment_data::point::end]}; ImGui::DragScalarN("x, y, z##point", ImGuiDataType_Double, glm::value_ptr(position), 3, 0.01f, nullptr, nullptr, "%.3f") && is_finite(position))
			editor_track::move_point(*track, m_track_point, position);
		item_tooltip("The place of the end, x, y (height) and z in m: drag to move it, Ctrl+click to type the value");
		finish_path_field(track, before);
	}
	else
	{
		auto &vector{path.points[kind == editor_track::point_kind::control1 ? segment_data::point::control1 : segment_data::point::control2]};
		if (auto typed{vector}; ImGui::DragScalarN(STR_C("vector##point"), ImGuiDataType_Double, glm::value_ptr(typed), 3, 0.01f, nullptr, nullptr, "%.3f") && is_finite(typed) && glm::length(typed) < 1e5)
			vector = typed;
		item_tooltip("Control vector, relative to its end, x, y and z in m; zero for a straight");
		finish_path_field(track, before);
	}
}

// the rows of the cant and of the radius of the path
void editor_mode::render_path_cant_fields(TTrack *track, segment_data &path, editor_track::state const &before)
{
	field_row("Cant (mm)");
	if (std::array<float, 2> cants{cant_of_roll(path.rolls[0]), cant_of_roll(path.rolls[1])}; ImGui::DragFloat2("##roll", cants.data(), 0.5f, -388.0f, 388.0f, "%.0f") && std::isfinite(cants[0]) && std::isfinite(cants[1]))
		path.rolls = {roll_of_cant(cants[0]), roll_of_cant(cants[1])};
	item_tooltip("Cant at the start and at the end: how much higher one rail is, + raises the left rail looking along the path");
	// the tracks joined take the cant at the joints
	if (ImGui::IsItemActivated())
		m_track_field_before = before;
	if (ImGui::IsItemDeactivatedAfterEdit())
		track_cant_commit(*track, m_track_field_before);
	field_row("Radius (m)");
	if (auto radius{path.radius}; ImGui::InputFloat("##radius", &radius, 0.0f, 0.0f, "%.1f") && std::isfinite(radius))
		path.radius = radius;
	item_tooltip("Radius stored with the path in the scenery; the shape itself comes from the control vectors");
	finish_path_field(track, before);
}

// one path of the track: its points, the numbers of the one picked, the cant and the radius
void editor_mode::render_path_shape(TTrack *track, int const i, bool const geometry, editor_track::state const &before)
{
	ImGui::PushID(i);
	if (track->m_paths.size() > 1)
		ImGui::TextDisabled(STR_C("Path %d"), i + 1);
	render_path_points(track, i);

	auto &path = track->m_paths[i];
	// the second path of a tributary is only kept to be written back, nothing is drawn nor run on it
	if (false == geometry || (track->m_tributary && i > 0))
	{
		auto const &start = path.points[segment_data::point::start];
		auto const &end = path.points[segment_data::point::end];
		ImGui::TextDisabled(STR_C("Start (%.2f, %.2f, %.2f)  End (%.2f, %.2f, %.2f)"), start.x, start.y, start.z, end.x, end.y, end.z);
		ImGui::PopID();
		return;
	}
	ImGui::PushItemWidth(-110.0f);
	if (m_track_point.valid() && m_track_point.path == i)
		render_path_point_fields(track, path, before);
	auto const cantradius{ImGui::TreeNode(STR_C("Cant and radius"))};
	item_tooltip("The cant at both ends of the path in mm and the radius it keeps in the scenery, in m");
	if (cantradius)
	{
		if (begin_fields("##cantradius", 0.3f))
		{
			render_path_cant_fields(track, path, before);
			ImGui::EndTable();
		}
		if (ImGui::Button(STR_C("Straighten"), ImVec2(-FLT_MIN, 0.0f)))
		{
			push_track_snapshot({{track, before}});
			path.points[segment_data::point::control1] = glm::dvec3{};
			path.points[segment_data::point::control2] = glm::dvec3{};
			path.radius = 0.0f;
			editor_track::commit({track});
		}
		item_tooltip("Removes the control vectors and the radius, the path becomes a straight between its ends");
		ImGui::TreePop();
	}
	ImGui::PopItemWidth();
	ImGui::PopID();
}

// how the ends dragged snap
void editor_mode::render_path_snapping(bool const geometry)
{
	auto const snapping{geometry && ImGui::TreeNode(STR_C("Snapping of the ends"))};
	if (geometry)
		item_tooltip("How close a dragged free end has to come to another one to join it, and what joining it does");
	if (snapping)
	{
		if (begin_fields("##snapfields", 0.45f))
		{
			field_row("Snap radius (m)");
			ImGui::DragFloat("##snapradius", &m_track_snap_radius, 0.05f, 0.0f, 50.0f, "%.2f");
			item_tooltip("How far, in m, a dragged free end, or the cursor laying a track or a switch, reaches for another free end to join on release. A free end close to the cursor on the screen is taken first, whatever this distance; 0: only those");
			ImGui::EndTable();
		}
		toggle_chips("snapflags", {{STR_C("Align with snapped path"), &m_track_align_tangent, "On joining, the end also takes over the direction of the other path, so the joint has no kink"},
		                           {STR_C("Drag connected ends"), &m_track_drag_connected, "Dragging a joined end, or moving and turning the whole path or switch,\nmoves the ends of the neighbouring paths with it"}});
		ImGui::TreePop();
	}
}

// the shape is given by dragging in the view, the numbers are for the exact values
void editor_mode::render_path_geometry(TTrack *track, bool const geometry)
{
	auto const before = editor_track::capture(*track);
	auto const shape{ImGui::CollapsingHeader(track->eType == tt_Switch ? STR_C("Geometry of the paths") : STR_C("Geometry"))};
	item_tooltip("The ends and the control vectors of each path, in m, typed or dragged; its cant and radius; how a dragged end snaps");
	if (shape)
	{
		for (int i = 0; i < static_cast<int>(track->m_paths.size()); ++i)
			render_path_shape(track, i, geometry, before);
		render_path_snapping(geometry);
	}
}

float editor_mode::cant_of_roll(float const Roll)
{
	return static_cast<float>(1500.0 * std::sin(glm::radians(static_cast<double>(Roll))));
}

float editor_mode::roll_of_cant(float const Cant)
{
	return static_cast<float>(glm::degrees(std::asin(std::clamp(static_cast<double>(Cant) / 1500.0, -1.0, 1.0))));
}

void editor_mode::track_cant_commit(TTrack &Track, editor_track::state const &Before)
{
	std::vector<std::pair<TTrack *, editor_track::state>> states{{&Track, Before}};
	std::vector changed{&Track};
	auto const joints{editor_track::joints(Track)};
	for (auto const &joint : joints)
		if (std::ranges::find(changed, joint.other) == changed.end())
		{
			states.emplace_back(joint.other, editor_track::capture(*joint.other));
			changed.push_back(joint.other);
		}
	editor_track::match_rolls(Track, joints);
	push_track_snapshot(std::move(states));
	editor_track::commit(changed);
}

void editor_mode::render_path_ui()
{
	auto *track = selected_track();
	if (track == nullptr)
	{
		ImGui::TextDisabled("%s", STR_C("No path selected"));
		return;
	}

	if (false == editor_track::is_supported(*track))
	{
		if (track->eType == tt_Table)
		{
			// the bridge of a turntable: its settings are those of its tool
			ImGui::TextWrapped("%s", STR_C("The bridge of a turntable: its tool changes it and leads the tracks out of it"));
			if (m_track_tab != track_tab::turntable && ImGui::Button(ui::with_key(STR_C("Edit the turntable"), editor_commands::command::tracks_turntable), ImVec2(-FLT_MIN, 0.0f)))
				show_track_tab(track_tab::turntable);
		}
		else
			ImGui::TextWrapped("%s", STR_C("Editing of this path type isn't supported"));
		return;
	}
	render_track_name(*track);
	ImGui::TextDisabled("%s, %.2f m", STR_C(track_type_name(*track)), track->Length());
	// a track the model made of its line: edited through the route design, the other tools change it by hand
	if (auto const label{model_label(track)}; false == label.empty())
	{
		ImGui::TextColored(ui_style::Ink(ImVec4(0.45f, 0.85f, 0.55f, 1.0f)), "%s", label.c_str());
		item_tooltip("Made by the model of the track geometry of its line: the route design edits the line, checked against the norms. Changed here, it's a change by hand, which the model asks about before it lays the line anew");
	}
	if (track->eType == tt_Normal && false == track->m_paths.empty())
		render_path_tiles(track);
	std::string reason;
	bool const geometry = editor_track::can_edit_geometry(*track, reason);
	if (false == geometry)
		ImGui::TextColored(ui_style::Ink(ImVec4(1.0f, 0.6f, 0.2f, 1.0f)), STR_C("Geometry locked: %s"), reason.c_str());
	render_path_switch_buttons(track);
	// the template of a switch, a slip or a crossing, another one picked in place
	if (geometry)
		render_switch_template(*track, true);
	render_switch_equipment(*track);
	std::vector const tracks{track};
	render_track_select_tools(tracks);
	render_track_geometry(tracks);
	render_track_terrain(tracks);
	render_track_properties(tracks);
	render_track_style(tracks);
	render_path_events(*track);
	if (m_track_tab == track_tab::path)
		render_path_geometry(track, geometry);
}



// the designs kept for the lines the tracks deleted lay along cut down to the tracks left, in the same step of the undo history: what
// the status tells of it
std::string editor_mode::designs_trimmed(std::vector<TTrack *> const &Removed) const
{
	auto const cut{alignment_store::trim(Removed)};
	return cut > 0 ? std::string{STR_P("The design kept for the line is cut down to the tracks left along it", "The designs kept for the lines are cut down to the tracks left along them", static_cast<long long>(cut))} : std::string{};
}

void editor_mode::throw_switch(TTrack &Switch)
{
	if (Switch.eType != tt_Switch || Switch.SwitchExtension == nullptr)
		return;
	// as the simulation throws it, the blades going over at the speed of the switch, moved on frame by frame by move_thrown_switches. To see
	// the blades and the route the paths make; the simulation starts with the switches set to the main track
	auto const state{1 - (Switch.SwitchExtension->CurrentIndex & 1)};
	Switch.Switch(state);
	if (std::ranges::find(m_thrown_switches, &Switch) == m_thrown_switches.end())
		m_thrown_switches.push_back(&Switch);
	ui()->set_status(format(state ? STR_C("Switch %s set to the diverging track, %s throws it back") : STR_C("Switch %s set to the main track, %s throws it over"), Switch.name().c_str(), editor_commands::key_text(editor_commands::command::tracks_throw_switch)), false);
}

void editor_mode::move_thrown_switches()
{
	auto const elapsed{static_cast<float>(Timer::GetDeltaRenderTime())};
	for (auto thrown{m_thrown_switches.begin()}; thrown != m_thrown_switches.end();)
	{
		auto *track{*thrown};
		if (track->m_editorremoved || track->eType != tt_Switch || track->SwitchExtension == nullptr)
		{
			thrown = m_thrown_switches.erase(thrown);
			continue;
		}
		auto &extension{*track->SwitchExtension};
		auto const left{extension.fDesiredOffset - extension.fOffset};
		auto const step{elapsed * std::max(extension.fOffsetSpeed, 0.01f)};
		auto const done{std::abs(left) <= step};
		extension.fOffset = done ? extension.fDesiredOffset : extension.fOffset + std::copysign(step, left);
		// the blades laid again where they are; the animation of the cell, if it has the switch, finds it over and lets it go
		track->RaAnimate();
		thrown = done ? m_thrown_switches.erase(thrown) : std::next(thrown);
	}
}

// a double switch goes whole, its main track left in its place unless Shift asks for all of it
void editor_mode::delete_double_switch(double_switch const &set)
{
	for (auto const *part : {set.first, set.link, set.second})
		if (false == part->Dynamics.empty())
		{
			ui()->set_status(STR_C("The track can't be deleted while vehicles stand on it"), true);
			return;
		}
	if (auto const known{switch_store::named(*set.first)})
		switch_store::forget(known->name);
	auto main{set.first->m_paths.front()};
	if (false == set.branched())
		main.points[segment_data::point::end] = set.second->m_paths.front().points[segment_data::point::end];
	auto const velocity{speed_check::path_velocity(*set.first, 0)};
	for (auto *part : {set.first, set.link, set.second})
		editor_track::retire(*part);
	std::vector<TTrack *> created;
	if (false == Global.shiftState)
	{
		auto *straight{editor_track::create_path(*set.first, main)};
		editor_track::velocity(*straight, velocity);
		editor_track::commit({straight});
		created.push_back(straight);
		ui()->set_status(STR_C("The double switch is replaced by its main track, Shift+Del removes all of it"), false);
	}
	if (auto const note{designs_trimmed({set.first, set.link, set.second})}; false == note.empty())
		ui()->set_status(note, false);
	push_track_snapshot({}, created, {set.first, set.link, set.second});
	drives_deleted(std::array{set.first, set.second});
	if (std::ranges::any_of(m_route.chain.tracks, [&](TTrack const *Each) { return Each == set.first || Each == set.link || Each == set.second; }))
		route_drop();
	m_node = nullptr;
	ui()->set_node(nullptr);
	m_track_point = {};
	straight_refresh();
}

// a slip goes whole, its two tracks left crossing in its place unless Shift asks for all of it
void editor_mode::delete_slip(slip_set const &slip)
{
	for (auto const *part : slip.parts)
		if (false == part->Dynamics.empty())
		{
			ui()->set_status(STR_C("The track can't be deleted while vehicles stand on it"), true);
			return;
		}
	auto const created{slip_taken_out(slip, false == Global.shiftState)};
	if (false == Global.shiftState)
	{
		// kept in the scenery as a crossing
		std::string base;
		int number{1};
		while (base.empty() || switch_store::has(base))
		{
			base = std::format("editor_skrz{}", number);
			++number;
		}
		record_slip(created, "crossing", "Skrz", 0.0, slip.record.ratio > 0.0 ? std::atan(1.0 / slip.record.ratio) : 0.0, base);
		ui()->set_status(STR_C("The slip is replaced by its two tracks crossing, Shift+Del removes all of it"), false);
	}
	if (auto const note{designs_trimmed(slip.parts)}; false == note.empty())
		ui()->set_status(note, false);
	push_track_snapshot({}, created, slip.parts);
	drives_deleted(slip.switches);
	if (std::ranges::any_of(m_route.chain.tracks, [&](TTrack const *Each) { return std::ranges::find(slip.parts, Each) != slip.parts.end(); }))
		route_drop();
	m_node = nullptr;
	ui()->set_node(nullptr);
	m_track_point = {};
	straight_refresh();
}

// a switch of a crossover takes the whole crossover out, as the connection tools do: its switches leave their main tracks, the insert goes
// and the outer track of a crossover on a curve comes down by the lift it went up by. Alone, the switch would leave the record of the
// connection behind, the outer track up, and the next switch given its name would take the connection over
void editor_mode::delete_crossover(curved_crossover const &crossover)
{
	for (auto const *part : {crossover.first, crossover.second, crossover.insert})
		if (false == part->Dynamics.empty())
		{
			ui()->set_status(STR_C("The track can't be deleted while vehicles stand on it"), true);
			return;
		}
	profile_library_load();
	auto library{m_profiles};
	std::vector<std::pair<TTrack *, editor_track::state>> states;
	std::vector<TTrack *> created;
	std::vector<TTrack *> removed;
	TTrack *first{nullptr};
	if (TTrack *second{nullptr}; false == take_out_crossover(crossover, states, created, removed, first, second))
	{
		ui()->set_status(STR_C("The crossover there can't be taken out"), true);
		return;
	}
	switch_store::follow();
	std::string status{STR_C("The crossover is taken out whole, its switches replaced by their main tracks")};
	if (auto const note{designs_trimmed(removed)}; false == note.empty())
		status += "\n" + note;
	auto const chained{std::ranges::any_of(removed, [this](TTrack const *Each) { return std::ranges::find(m_route.chain.tracks, Each) != m_route.chain.tracks.end(); })};
	push_track_snapshot(std::move(states), std::move(created), removed);
	drives_deleted(removed);
	records_to_history();
	if (crossover.record.lifted())
		profiles_to_history(std::move(library));
	if (chained)
		route_drop();
	ui()->set_status(status, false);
	m_node = nullptr;
	ui()->set_node(nullptr);
	m_track_point = {};
	straight_refresh();
}

void editor_mode::delete_selected_track()
{
	auto *track{selected_track()};
	if (track == nullptr)
		return;
	if (false == track->Dynamics.empty())
	{
		ui()->set_status(STR_C("The track can't be deleted while vehicles stand on it"), true);
		return;
	}
	// with the editing on the model: a managed track takes its line away, a track the scenarios name goes only when the user says so
	if (model_delete(track))
		return;
	if (auto const set{double_of(*track)})
	{
		delete_double_switch(*set);
		return;
	}
	if (auto const slip{slip_of(*track)})
	{
		delete_slip(*slip);
		return;
	}
	if (auto const crossover{crossover_of(*track)})
	{
		delete_crossover(*crossover);
		return;
	}
	// retired first, so the infrastructure it carried and moves elsewhere is in the same undo step. A switch bent out of the shape of
	// its record isn't found by the shape, so by its name
	if (auto const known{switch_store::of(*track)})
		switch_store::forget(known->name);
	else if (track->eType == tt_Switch)
		if (auto const named{switch_store::named(*track)})
			switch_store::forget(named->name);
	editor_track::retire(*track);
	// a switch leaves its main track behind, so the line isn't broken, unless Shift asks for all of it
	std::vector<TTrack *> created;
	if (track->eType == tt_Switch && false == track->m_paths.empty() && false == Global.shiftState)
	{
		auto *main{editor_track::create_path(*track, track->m_paths.front())};
		editor_track::velocity(*main, speed_check::path_velocity(*track, 0));
		editor_track::commit({main});
		created.push_back(main);
		ui()->set_status(STR_C("The switch is replaced by its main track, Shift+Del removes all of it"), false);
	}
	if (auto const note{designs_trimmed({track})}; false == note.empty())
		ui()->set_status(note, false);
	push_track_snapshot({}, created, {track});
	drives_deleted(std::array{track});
	// the model and the events of a turntable can't stay without its track
	if (track->eType == tt_Table)
		for (auto const instance : turntable_includes(*track))
		{
			scene::Layers.removed(instance, true);
			m_history.back().instances.push_back(instance);
		}
	if (std::ranges::find(m_route.chain.tracks, track) != m_route.chain.tracks.end())
		route_drop();
	m_node = nullptr;
	ui()->set_node(nullptr);
	m_track_point = {};
	straight_refresh();
}

// the track being laid: the three gestures of its state first, those the bar under the view shows, the others after them
void editor_mode::lay_key_hints(std::vector<key_hint> &hints) const
{
	bool const traced{m_lay.mode == lay_mode::traced};
	bool const curve{m_lay.mode == lay_mode::curve};
	// what the next Tab turns on (lay_switch_mode())
	auto const *tab{curve ? "the bends of straights" : "a single curve through the points"};
	auto const *next{"a bend of the straights, eased with a large curve"};
	if (traced)
		next = "a point along the middle of the track";
	else if (curve)
		next = "a point of the curve";
	// Alt: the other way than chosen in the panel. Over the photo the cursor goes onto the axis of the track seen on it, or stays where
	// it is; building, the straights go any way, or in steps
	auto const *alt{m_lay.angle_steps ? "any direction" : "the direction in steps of 15 degrees, or 1:9, 1:6.6... to a straight track"};
	if (traced)
		alt = m_lay.photo_axes ? "no snapping to the photo" : "onto the track seen on the photo";
	if (m_lay.points.empty())
		hints = {{"LMB", "start, on the ground or at a free end"}, {"Tab", tab}, {"Drag from a free end", "lays the shape to the cursor"}, {"Shift+click a straight", std::format("{} ({})", STR_C("a parallel track"), editor_commands::key_text(editor_commands::command::tracks_parallel))}, {"Alt", alt}, {"Esc", "stop laying"}};
	else if (traced && m_lay.continuing && m_lay.points.size() == 1)
		hints = {{"LMB", "goes on with the line laid"}, {"Esc", "ends the line"}, {"Tab", tab}, {"Alt", alt}};
	else if (m_lay.points.size() > 1)
	{
		// the points clicked are no track until Enter: it comes right after the click, where the bar at the bottom shows it
		hints = {{"LMB", next}, {"Enter", "lay the points clicked"}, {"Backspace", "take back the point"}, {"LMB on a free end", "join and lay"}, {"Tab", tab}, {"Alt", alt}};
		hints.emplace_back("Esc", "twice: drop the points not laid");
	}
	else
	{
		hints = {{"LMB", next}, {"LMB on a free end", "join and lay"}, {"Backspace", "take back the point"}};
		if (m_lay.mouse_snap.track != nullptr && m_lay.start.track != nullptr)
			hints.insert(hints.end(), {{"Ctrl+wheel", "radius"}, {"Shift+wheel", "another shape"}});
		else if (m_lay.mouse_snap.track != nullptr && m_lay.mode == lay_mode::curve)
			hints.emplace_back("Ctrl+wheel", "radius");
		hints.insert(hints.end(), {{"Ctrl+Shift+wheel", "speed"}, {"Tab", tab}, {"Alt", alt}, {"Enter", "stop laying"}, {"Esc", "stop laying"}});
	}
	// from a point clicked: the track followed on the photo
	if (traced && false == m_lay.points.empty())
		hints.emplace(hints.begin() + 1, "Space", "follows the track on the photo from the last point, the way of the cursor");
	if (traced)
		std::erase_if(hints, [](key_hint const &Hint) { return Hint.key == "Tab"; });
}

// the track dragged out of a free end
void editor_mode::extend_key_hints(std::vector<key_hint> &hints) const
{
	hints = {{"Drag", "lays the shape to the cursor, to a free end: joins it"}};
	if (editor_track::snap_target target; extend_snap(target))
		hints.insert(hints.end(), {{"Ctrl+wheel", "radius"}, {"Shift+wheel", "another shape"}});
	else if (m_track_layout != track_layout::straight)
		hints.emplace_back("Ctrl+wheel", "radius");
	hints.insert(hints.end(), {{"Release", "build"}, {"Esc", "cancel"}, {"Ctrl+Shift+wheel", "speed"}});
}

// the switch, the slip or the connection being placed
void editor_mode::switch_placing_key_hints(std::vector<key_hint> &hints) const
{
	if (m_switch.free)
		hints = m_switch.free_end.track != nullptr ? std::vector<key_hint>{{"Drag sideways", "side of the diverging track"},
		                                                                   {"Drag on past its end", "bends the main track toward the cursor"},
		                                                                   {"Tab", "the diverging track the other way or the same way"},
		                                                                   {"At a free end", "the main track leads into it, with Shift the diverging one"},
		                                                                   {"Esc", "cancel"}}
		                                           : std::vector<key_hint>{{"Drag along", "the direction of the main track, held from 4 m on"}, {"Drag sideways", "side of the diverging track"}, {"Back to the start", "the direction free again"}, {"Esc", "cancel"}};
	else if (m_switch.curved && current_switch_kind() == switch_kind::slip)
		hints = {{"Drag", "the crossing track ahead through the quarter of the cursor, the slip curve of a single slip on its side"}, {"Esc", "cancel"}};
	else if (m_switch.connection >= 0 && m_switch.recognised)
		hints = std::vector<key_hint>{{"Let go", connection_name(m_switch.connection)}, {"Ctrl+wheel", "R of the aligning curve"}, {"Esc", "cancel"}};
	else if (m_switch.connection >= 0 && false == m_switch.curved)
		hints = std::vector<key_hint>{{"Drag onto the other track", "the connection there"}, {"Shift+wheel", "another kind"}, {"Ctrl+wheel", "R of the aligning curve"}, {"Alt+wheel", "where a double crossover meets"}, {"Esc", "cancel"}};
	else
		hints = std::vector<key_hint>{{"Drag along", "direction of the switch"}, {"Drag sideways", "side of the diverging track"}, {"Drag onto the track beside", "a crossover there"}, {"Esc", "cancel"}};
}

// the switch tool with nothing being placed; true where the selected switch has the gizmo
bool editor_mode::turnout_key_hints(std::vector<key_hint> &hints) const
{
	if (auto const *selected{selected_track()}; selected == nullptr || selected->eType == tt_Switch)
	{
		switch (current_switch_kind())
		{
			using enum switch_kind;
		case connection: hints = {{"Press on a straight", "and drag onto the other track"}, {"Shift+wheel", "another kind"}, {"Ctrl+wheel", "R of the aligning curve"}}; break;
		case slip:
		case crossing:
			hints = {{"Press+drag at a crossing", "of two straights"}, {"Press+drag on a straight", "with nothing crossing it: the slip with its crossing track, which goes through the quarter of the cursor"}};
			if (current_switch_kind() == slip)
				hints.emplace_back("Press+drag on a curve", "the slip bent into it, in a side track only (11.4 pkt 4b)");
			break;
		default:
			hints = {{"Press+drag on a track", "a switch on it: along its direction, sideways its side"}, {"Drag onto the other track", "a crossover; over a crossover the other way a double or a scissors one, across tracks a ladder"}, {"Press+drag from a free end", "a switch going on from the end of a track"}, {"LMB on a track", "selects it"}};
			break;
		}
		if (selected != nullptr)
		{
			hints.emplace_back("Gizmo", "move the selected switch");
			hints.emplace_back("Del", "remove the switch, its main track stays");
			return true;
		}
	}
	else if (m_switch.armed < 0)
		hints = {{"List in the panel", "the type of the switch"}, {"LMB on a track", "another track"}};
	else if (current_switch_kind() == switch_kind::slip)
		hints = {{"Press+drag on a straight", "the slip with its crossing track, through the quarter of the cursor"}, {"Press+drag at a crossing", "of two straights at the skos of the slip"}, {"Press+drag on a curve", "the slip bent into it, in a side track only (11.4 pkt 4b)"}};
	else
		hints = {{"Press+drag on the track", "along: direction, sideways: side"}, {"List in the panel", "the type of the switch"}, {"Press+drag on another track", "a switch on it"}};
	return false;
}

void editor_mode::profile_key_hints(std::vector<key_hint> &hints) const
{
	if (m_profile.route.spans.empty())
		hints = {{"LMB on a track", "the grade line of its whole line"}, {"Shift+LMB on more tracks", "the route between the outermost ones"}, {"Shift+drag a box", "the route over the tracks in it"}};
	else if (m_profile.picking)
		hints = {{"LMB on a track", "the stretch from switch to switch onto the common grade line"}, {"LMB on a blue one", "off it"}, {"Shift+LMB", "the track only"}, {"Esc", "done"}};
	else
		hints = {{"Drag a point", "changes the grade"}, {"Double click", "adds a point"}, {"LMB on another track", "its whole line"}, {"Shift+LMB on more tracks", "the route between the outermost ones"}, {"Shift+drag a box", "the route over the tracks in it"}, {"Apply", "writes the heights into the tracks"}};
}

void editor_mode::signal_key_hints(std::vector<key_hint> &hints) const
{
	if (m_signal.moving)
		hints = {{"Drag along", "moves the signal along the track"}, {"Drag over the track", "to the other side"}, {"Release", "done"}, {"Esc", "cancel"}};
	else if (m_signal.placing)
		hints = {{"Drag along", "the trains it faces run that way"}, {"Release", "done"}, {"Esc", "cancel"}};
	else
	{
		if (signal_armed() != nullptr)
			hints = {{"LMB by a track", "places the signal on that side"}, {"Press+drag along", "the trains it faces run that way"}, {"Esc", "stops placing"}};
		else
			hints = {{"Pick in the panel", "a signal from the list, then LMB beside a track"}, {"Drag a signal", "moves it along the track"}, {"LMB on a signal", "selects it"}};
		if (m_signal.selected != 0 && m_signal.selected == m_instance)
			hints.emplace_back("Del", "removes the selected signal with its event");
	}
}

void editor_mode::turntable_key_hints(std::vector<key_hint> &hints) const
{
	if (m_turntable.placing)
		hints = {{"Drag", "turns the bridge"}, {"Release", "places the turntable"}, {"Esc", "cancel"}};
	else if (m_turntable.table != nullptr)
		hints = {{"LMB around the turntable", "a track out of it, as long as the cursor is far"}, {"LMB on a free end near it", "that track is led to the rim, straight or with a curve"}};
	else
		hints = {{"LMB", "places a new turntable"}, {"Drag", "from where the centre goes, turning the bridge"}, {"LMB on a free end", "the turntable lines up with it, at its end"}, {"Shift+LMB", "no lining up"}};
}

// the modes told of only while the window of the tracks is open; false: the mode has no hints of its own
bool editor_mode::window_key_hints(std::vector<key_hint> &hints) const
{
	using enum editor_track_tab;
	if (false == m_track_window_open)
		return false;
	if (m_track_tab == speed)
		hints = {{"LMB on a row", "show the path"}};
	else if (m_track_tab == lineside)
		hints = {{"LMB on a track", "the line the posts go along"}};
	else if (m_track_tab == parallel)
		hints = {{"LMB on a track", "the new track goes beside it"}, {"Click on a side in the panel", "the side of the new track"}};
	else if (m_track_tab == signals)
		signal_key_hints(hints);
	else if (m_track_tab == turntable)
		turntable_key_hints(hints);
	else if (m_track_tab == catenary)
		catenary_key_hints(hints);
	else if (m_track_tab == station && m_srk.editing_joints())
		hints = {{"LMB on a track", "a joint of the track circuits there"}, {"LMB on a joint", "takes it: then on a track moves it, on it again away"}};
	else if (srk_tab() && false == m_srk.drawing())
		hints = {{"LMB on a switch", "opens its station"}};
	else if (m_track_tab == line_block)
		hints = {{"LMB on a track of a line", "a block boundary there, or on one: away"}};
	else if (m_track_tab == kilometrage)
		hints = {{"LMB on a track", "a point of the km there"}, {"Mouse over a track", "its km by the cursor"}};
	else if (m_track_tab == atp)
		hints = {{"LMB on a track", "an SHP point there"}, {"LMB on a point", "selects it"}, {"Drag a point", "to another place on the tracks"}};
	else if (m_track_tab == joints)
		hints = {{"LMB on a row", "show the place"}, {"Fix", "joins the ends, aligns them"}};
	else if (m_track_tab == norms)
		hints = {{"LMB on a row", "show the place"}};
	else if (m_track_tab == infra)
		hints = {{"LMB", "select a path"}};
	else
		return false;
	return true;
}

void editor_mode::straight_key_hints(std::vector<key_hint> &hints) const
{
	if (m_straights.tool == 1)
		hints = {{"Press+drag on the straight", "breaks it there and turns the rest"}, {"Esc", "cancel"}};
	else if (m_straights.tool == 2)
		hints = {{"LMB on the straight", "point 1 of 4: leave the axis"}, {"Esc", "cancel"}};
	else if (m_straights.dragging && m_straights.handle == 2)
	{
		auto const offer{straight_parallel_offer(m_straights.drag_line, m_straights.preview_start - m_straights.drag_line.start)};
		if (offer.snaps)
			hints = {{"Release", format(STR_C("parallel at %.2f m"), offer.spacing)}, {"Esc", "cancel"}};
		else if (offer.nearby)
			hints = {{"Near another straight", format(STR_C("snap at %.2f m  (%.1f°)"), offer.spacing, offer.angle)}, {"Esc", "cancel"}};
		else
			hints = {{"Close to another straight", "snaps parallel at 4.00 / 4.50 / 4.75 m"}, {"Esc", "cancel"}};
	}
	else if (m_straights.current.tracks.empty())
		hints = {{"LMB on a straight", "its ends and the middle to drag"}, {"LMB on a curve", "its vertex and radius to drag"}};
	else
	{
		hints = {{"Drag an end", "the curves at it follow"}, {"Drag the middle", "shifts sideways, snaps parallel"}, {"Ctrl+drag", "breaks the straight"}, {"Shift+click x4", "shifts a piece around an obstacle"}, {"Alt+click", "adds another straight to move together"}};
	}
}

// the plan of the line, its straights or its curve; false in another mode
bool editor_mode::plan_key_hints(std::vector<key_hint> &hints) const
{
	using enum editor_track_tab;
	if (m_track_tab == straights)
		straight_key_hints(hints);
	else if (m_track_tab == route && m_route.chain.tracks.empty())
		hints = {{"LMB on a straight", "its ends and the middle to drag"}, {"LMB on a curve", "its vertex and radius to drag"}};
	else if (m_track_tab == route)
		hints = {{"Drag a vertex", "the curve follows"}, {"Drag the radius grip", "changes the radius"}, {"Drag in the curvature band", "R up and down, transitions sideways"}, {"Apply", "writes the design into the tracks"}, {"Esc", "release the vertex"}};
	else
		return false;
	return true;
}

// what the gizmo does with the point of the selected track
char const *editor_mode::point_gizmo_action(TTrack const *selected) const
{
	using enum gizmo_operation;
	if (false == editor_track::is_end(m_track_point.kind))
	{
		if (m_gizmo_op == rotate)
			return "turns the control vector sideways or up, cant at its end, the joined track keeps the tangent";
		return m_gizmo_op == scale ? "length of the control vector" : "moves the control point, the joined track keeps the tangent";
	}
	if (m_gizmo_op == rotate)
		return "rings about the point: direction, grade, cant; the joined tracks follow";
	if (m_gizmo_op == scale && selected != nullptr && track_gizmo_operation(*selected, true) == scale)
		return "lengthens the track at this end, the curve keeps its radius";
	return "moves the point along the axes";
}

// what's selected, in the select tool; true where it has the gizmo
bool editor_mode::selection_key_hints(std::vector<key_hint> &hints) const
{
	auto const *selected{selected_track()};
	if (selected == nullptr)
	{
		hints = {{"LMB on a track", "selects it"}, {"Drag on the ground", "selects the tracks in a box"}, {"Shift+LMB", "adds a track to the selection, drag: a box"}, {"RMB on a track", "what can be done with it"}, {editor_commands::key_text(editor_commands::command::tracks_lay), "lay a new track"}};
		return false;
	}
	if (m_track_tab == track_tab::path && m_track_set.size() >= 2 && in_track_set(selected))
	{
		hints = {{"Inspector", "the properties of all of them at once"}, {"Gizmo", "moves them together"}, {"Shift+LMB", "adds or takes out a track"}, {editor_commands::key_text(editor_commands::command::tracks_paste_properties), "sets what's ticked of the track taken"}, {"Esc", "deselects"}, {"Del", "deletes them"}};
		return true;
	}
	if (m_point_drag.moved)
	{
		hints = {{"Drag", "moves the point, level"}, {"Over a free end", "the end joins it"}, {"Release", "done"}, {"Esc", "cancel"}};
		return false;
	}
	if (m_track_point.valid())
	{
		char const *action{point_gizmo_action(selected)};
		hints = {{"Drag a point", "moves it, an end onto the ground (Shift: keeps its height), dropped on a free end joins it"}, {"Gizmo", action}, {gizmo_keys(), "gizmo: move, turn, lengthen"}, {"Esc", "releases the point"}};
		return true;
	}
	char const *action{"moves the whole track"};
	if (m_gizmo_op == gizmo_operation::rotate)
		action = "rings: direction, grade, cant; the joined tracks follow";
	else if (m_gizmo_op == gizmo_operation::scale && selected != nullptr && track_gizmo_operation(*selected, false) == gizmo_operation::scale)
		action = "lengthens the track at its free end, the curve keeps its radius";
	hints = {{"Drag a point", "moves it, an end dropped on a free end joins it"}, {"Gizmo", action}, {gizmo_keys(), "gizmo: move, turn, lengthen"}, {"Shift+LMB", "adds a track to the selection, drag: a box"}, {editor_commands::key_text(editor_commands::command::tracks_lay), "new track, also from a free end"}, {"Esc", "deselects"}, {"Del", "deletes the track"}};
	return true;
}

// the gizmo hidden has no handles to drag: its keys bring it out
void editor_mode::hidden_gizmo_key_hints(std::vector<key_hint> &hints)
{
	auto const named = [](char const *Key) { return [Key](key_hint const &Hint) { return std::string_view{Hint.key} == Key; }; };
	auto const handles{std::ranges::find_if(hints, named("Gizmo"))};
	if (auto const keys{std::ranges::find_if(hints, named(gizmo_keys()))}; keys != hints.end())
	{
		keys->action = "bring out the gizmo: move, turn, lengthen, bend by the control vectors";
		if (handles != hints.end())
			hints.erase(handles);
	}
	else if (handles != hints.end())
		*handles = {gizmo_keys(), "bring out the gizmo: move, turn, lengthen, bend by the control vectors"};
	// with it hidden only the ends of the track are there to drag, the control vectors come out with it
	if (auto const points{std::ranges::find_if(hints, named("Drag a point"))}; points != hints.end())
		*points = {"Drag an end", "a joint: the neighbours follow; a free end: a new track out of it, with Ctrl it moves"};
}

namespace
{

// what Ctrl held does to the gizmo dragged, empty where it does nothing
std::string gizmo_step_hint(bool const Turning, float const Snap)
{
	if (Turning)
		return EditorSettings.turn_step() > 0.0f ? format(STR_C("gizmo turns by %.1f degrees"), EditorSettings.turn_step()) : std::string{};
	return Snap > 0.0f ? format(STR_C("gizmo snaps by %.2f m"), Snap) : std::string{};
}

} // namespace

std::vector<editor_mode::key_hint> editor_mode::track_key_hints(bool const All) const
{
	std::vector<key_hint> hints;
	bool gizmo{false};
	// a shape dragged out of a free end tells its own
	bool const laying{m_lay.active && false == m_extend.active && false == m_tape.active};
	if (m_tape.active)
		hints = {{"LMB", m_tape.points.size() == 1 ? "the end of the measure" : "the start of the measure"}, {"Esc", "stop measuring"}};
	else if (laying)
		lay_key_hints(hints);
	else if (false == m_straights.detour.empty())
	{
		std::array const steps = {"leave the axis", "shifted", "start back", "back on the axis"};
		auto const step{std::min<std::size_t>(m_straights.detour.size(), 3)};
		hints = {{m_straights.tool == 2 ? "LMB" : "Shift+click", format(STR_C("point %zu of 4: %s"), step + 1, STR_C(steps[step]))}, {"Esc", "cancel"}};
	}
	else if (m_extend.active)
		extend_key_hints(hints);
	else if (m_switch.placing)
		switch_placing_key_hints(hints);
	else if (lay_tab())
		hints = {{"LMB", "start, on the ground or at a free end"}};
	else if (m_track_tab == track_tab::turnout)
		gizmo = turnout_key_hints(hints);
	else if (m_track_tab == track_tab::profile)
		profile_key_hints(hints);
	else if (false == window_key_hints(hints) && false == plan_key_hints(hints))
		gizmo = selection_key_hints(hints);
	if (gizmo && false == m_track_gizmo_on)
	{
		hidden_gizmo_key_hints(hints);
		gizmo = false;
	}
	// the length typed goes after the gestures of the lay tool the bar under the view keeps to: three, four tracing the photo (Alt)
	if (auto const *meaning{typed_meaning()}; meaning != nullptr)
		hints.emplace(hints.begin() + std::min<std::size_t>(laying ? 3 : 1, hints.size()), "0-9", meaning);
	if (All)
	{
		if (auto const step{gizmo ? gizmo_step_hint(m_gizmo_op == gizmo_operation::rotate, m_gizmo_snap) : std::string{}}; false == step.empty())
			hints.emplace_back("Ctrl", step);
		hints.emplace_back(editor_commands::key_text(editor_commands::command::tracks_split), "split the path under the cursor, a break of the grade at the height of the ground");
		hints.emplace_back(editor_commands::key_text(editor_commands::command::top_view), "top view");
		hints.emplace_back("Esc", "back to Select");
		hints.emplace_back("Hold the wheel", "pans the view");
		hints.emplace_back("Ctrl+Z", "undo");
		hints.emplace_back("Ctrl+Y", "redo");
		hints.emplace_back(track_tool_keys(), "tools: lay, switch, plan, parallel, turntable, signals, kilometrage, posts, profile, speed, joints");
	}
	return translated_hints(std::move(hints));
}

std::vector<editor_mode::key_hint> editor_mode::translated_hints(std::vector<key_hint> Hints)
{
	for (auto &hint : Hints)
	{
		hint.raw = hint.key;
		hint.key = STR_C(hint.key);
		hint.action = STR(hint.action);
	}
	return Hints;
}

namespace
{
// the azimuth of the way from one point to the other, in deg from the north
double azimuth_of(glm::dvec3 const &From, glm::dvec3 const &To)
{
	auto const degrees{glm::degrees(std::atan2(To.x - From.x, To.z - From.z))};
	return degrees < 0.0 ? degrees + 360.0 : degrees;
}
} // namespace

// the track dragged out of a free end: its length and radius, what it joins, the warnings
std::string editor_mode::extend_readout() const
{
	double length{0.0};
	double radius{0.0};
	auto const pieces{extend_preview()};
	for (auto const &piece : pieces)
	{
		length += bezier{piece}.plan_length();
		if (piece.radius != 0.0f && (radius == 0.0 || std::abs(piece.radius) < radius))
			radius = std::abs(piece.radius);
	}
	if (m_eased_last.has_value() && false == m_eased_last->pieces.empty())
		radius = m_eased_last->radius;
	editor_track::snap_target target;
	auto const snapped{extend_snap(target) && target.track != nullptr};
	editor_track::branch_link link;
	std::string reason;
	if (plan_branch_link(link, reason))
		return link_summary(target, link, editor_track::branch_radius(m_extend.track->m_paths[1]));
	if (snapped && pieces.empty())
		return format(STR_C("no track fits to the end of %s"), name_of(*target.track).c_str());
	auto const warnings{switch_exit_warnings(m_extend.track, m_extend.point, snapped ? target.track : nullptr, target.position, pieces)};
	if (m_lay.active)
		return extend_leg(length, radius, snapped ? target.track : nullptr, false == warnings.empty()) + (reason.empty() ? std::string{} : "\n" + reason);
	auto text{radius > 0.0 ? format("L %.2f m   R %.0f m", length, radius) + speed_of(radius, laying_norms()) : format("L %.2f m   %s", length, STR_C("straight"))};
	if (auto const eased{eased_of(m_eased_last)}; false == eased.empty())
		text += "\n" + eased;
	text += "\n" + design_speed_of(m_extend.track, snapped ? target.track : nullptr);
	if (auto const vertical{vertical_of(pieces)}; false == vertical.empty())
		text += "\n" + vertical;
	if (snapped)
		text += "\n" + format(STR_C("joins %s"), name_of(*target.track).c_str());
	for (auto const &warning : warnings)
		text += "\n" + warning;
	if (false == reason.empty())
		text += "\n" + reason;
	return text + "\n" + track_shaping(snapped);
}

// the turn or the shift the tool of the straights makes
std::string editor_mode::straight_tool_readout() const
{
	auto const &state{m_straights};
	auto const &line{state.tool_line};
	auto const offset{plan_of(state.tool_handle - state.tool_point)};
	if (state.tool == 1)
	{
		if (glm::length(offset) < 1e-3)
			return {};
		auto const turn{glm::degrees(signed_angle(line.direction, glm::normalize(offset)))};
		return format(STR_C("turn %+.3f deg   R %.0f m"), turn, straight_tool_radius(line));
	}
	glm::dvec2 const normal{-line.direction.y, line.direction.x};
	return format(STR_C("shift %+.3f m   over %.2f m"), glm::dot(offset, normal), glm::dot(offset, line.direction));
}

// the curve fitted to the straight dragged
std::string editor_mode::curve_fit_readout() const
{
	auto const &result{m_route.result};
	if (false == result.valid)
		return result.errors.empty() ? std::string{STR_C("no curve fits")} : result.errors.front();
	auto text{format(STR_C("curve L %.2f m"), result.length)};
	for (auto const &curve : result.curves)
		text += format(STR_C("   deflection %.3f deg"), glm::degrees(curve.deflection));
	return text;
}

// the straight dragged by its middle or by an end
std::string editor_mode::straight_drag_readout() const
{
	auto const &state{m_straights};
	auto const &grabbed{state.drag_line};
	if (state.handle == 2)
	{
		glm::dvec2 const normal{-grabbed.direction.y, grabbed.direction.x};
		auto const offset{state.preview_start - grabbed.start};
		auto text{format(STR_C("shift %+.3f m"), glm::dot(plan_of(offset), normal))};
		if (auto const offer{straight_parallel_offer(grabbed, offset)}; offer.snaps)
			text += "\n" + format(STR_C("parallel  %.2f m"), offer.spacing);
		else if (offer.nearby)
			text += "\n" + format(STR_C("close: %.2f m  %.1f°"), offer.spacing, offer.angle);
		return text;
	}
	return format(STR_C("L %.3f m (%+.3f)   azimuth %.4f deg"), plan_distance(state.preview_start, state.preview_end), plan_distance(state.preview_start, state.preview_end) - grabbed.length,
	              azimuth_of(state.preview_start, state.preview_end));
}

// the control vector changed with the gizmo
std::string editor_mode::control_gizmo_readout(TTrack const &Track) const
{
	using enum gizmo_operation;
	auto const &drag{m_track_gizmo_drag};
	auto const control{editor_track::point_position(Track, m_track_point) - editor_track::point_position(Track, editor_track::end_of(m_track_point))};
	auto text{format(STR_C("control %.2f m   azimuth %.2f deg"), glm::length(control), azimuth_of(glm::dvec3{0.0}, control))};
	if (drag.operation == rotate && drag.ring == 1)
		text += format(STR_C("   turned %+.2f deg"), glm::degrees(drag.angle));
	if (drag.operation == rotate && drag.ring == 0)
		text += format(STR_C("   grade %+.1f per mille"), 1000.0 * grade_of(control) * (glm::dot(level(control), drag.basis[2]) >= 0.0 ? 1.0 : -1.0));
	if (drag.operation == rotate && drag.ring == 2)
		text += "   " + format(STR_C("cant %.0f mm (%+.0f mm)"), 1500.0 * std::sin(glm::radians(drag.roll0 + drag.roll)), 1500.0 * (std::sin(glm::radians(drag.roll0 + drag.roll)) - std::sin(glm::radians(drag.roll0))));
	if (drag.fixed != glm::dvec3{})
		text += "\n" + STR("along the switch");
	return text;
}

// the track changed with the gizmo
std::string editor_mode::track_gizmo_readout(TTrack const &Track) const
{
	auto const &drag{m_track_gizmo_drag};
	if (drag.control)
		return control_gizmo_readout(Track);
	if (drag.operation == gizmo_operation::scale && drag.path >= 0)
	{
		auto text{format("L %.3f m (%+.3f)", drag.stretch, drag.stretch - drag.length)};
		if (drag.path < static_cast<int>(drag.paths.size()) && std::abs(drag.paths[drag.path].radius) > 0.5f)
			text += format("   R %.1f m", std::abs(drag.paths[drag.path].radius));
		return text;
	}
	if (drag.operation == gizmo_operation::rotate && drag.ring == 0)
		return format(STR_C("grade changed by %+.1f per mille"), 1000.0 * drag.grade);
	if (drag.operation == gizmo_operation::rotate && drag.ring == 2)
		return format(STR_C("cant %.0f mm (%+.0f mm)"), 1500.0 * std::sin(glm::radians(drag.roll0 + drag.roll)), 1500.0 * (std::sin(glm::radians(drag.roll0 + drag.roll)) - std::sin(glm::radians(drag.roll0))));
	if (drag.operation == gizmo_operation::rotate)
		return format(STR_C("turned %+.2f deg"), glm::degrees(drag.angle));
	if (m_track_point.valid() && m_track_point.path < static_cast<int>(Track.m_paths.size()))
	{
		auto const &path{Track.m_paths[m_track_point.path]};
		auto text{format("L %.3f m", bezier{path}.plan_length())};
		if (path.radius != 0.0f)
			text += format("   R %.1f m", std::abs(path.radius));
		if (m_track_snap.track != nullptr)
			text += "\n" + format(STR_C("joins %s"), name_of(*m_track_snap.track).c_str());
		return text;
	}
	return format(STR_C("moved %.3f m"), glm::distance(editor_track::pivot(Track), m_track_pivot));
}

// values of the change in progress, shown next to the cursor
std::string editor_mode::track_readout() const
{
	if (m_tape.active)
		return tape_readout();
	if (m_extend.active)
		return extend_readout();
	if (m_lay.active)
		return lay_readout();
	auto const &state{m_straights};
	if (state.tool_placed && state.tool_mouse)
		return straight_tool_readout();
	if (state.dragging && state.fitting)
		return curve_fit_readout();
	if (state.dragging)
		return straight_drag_readout();
	if (m_track_set_using && m_track_gizmo_drag.operation == gizmo_operation::rotate)
		return format(STR_C("turned %+.2f deg"), glm::degrees(m_track_gizmo_drag.angle));
	if (auto const *track{selected_track()}; m_track_gizmo_using && track != nullptr)
		return track_gizmo_readout(*track);
	return {};
}

std::string editor_mode::track_shaping(bool const Joined) const
{
	if (false == Joined)
	{
		using enum editor_track::layout;
		std::array const names{"Arc, then straight", "Straight, then arc", "Arc through the cursor", "Straight"};
		auto text{std::string{STR_C(names[static_cast<int>(m_track_layout)])}};
		if (m_track_layout == arc_straight || m_track_layout == straight_arc)
			text += format("   R %.0f m", m_lay.radius);
		// the shape follows the mode of laying, Tab switching it where the laying goes on
		if (m_track_layout == straight || m_track_layout == editor_track::layout::arc)
			return text + "\n" + STR("Tab while laying: an arc, then a straight") + STR(", Ctrl+Shift+wheel: speed");
		return text + "\n" + STR("Ctrl+wheel: radius, Tab while laying: an arc through the cursor") + STR(", Ctrl+Shift+wheel: speed");
	}
	auto const &join{m_join_last};
	std::array const kinds{"", "straight", "arc", "curve", "reverse curve", "free curve"};
	std::string text{STR_C(kinds[static_cast<int>(join.kind)])};
	if (join.radius > 0.0)
		text += format("   R %.0f m", join.radius) + (m_join_radius > 0.0 ? std::string{} : std::string{" "} + STR("(auto)"));
	if (join.cant > 0.0)
		text += format(STR_C("   cant %.0f mm"), join.cant);
	if (join.transition > 0.0)
		text += format(STR_C("   transitions %.0f m"), join.transition);
	if (join.speed > 0.0 && (join.cant > 0.0 || join.transition > 0.0))
		text += format("   V %.0f km/h", join.speed);
	if (join.variants > 1)
		text += format("   %d/%d", (m_join_variant % join.variants + join.variants) % join.variants + 1, join.variants);
	return text + "\n" + STR("Ctrl+wheel: radius, Shift+wheel: another shape") + STR(", Ctrl+Shift+wheel: speed");
}

void editor_mode::draw_empty_scenery_hint()
{
	if (m_terrain_open || (m_track_tab != track_tab::path && false == lay_tab()) || (m_lay.active && false == m_lay.points.empty()) || m_first_steps_open || ImGui::IsPopupOpen("", ImGuiPopupFlags_AnyPopupId | ImGuiPopupFlags_AnyPopupLevel))
		return;
	if (auto const &paths{simulation::Paths.sequence()}; std::ranges::any_of(paths, [](TTrack const *Track) { return Track != nullptr && false == Track->m_editorremoved; }))
		return;
	// a scenery of models alone, such as one put up to look at a model, isn't one to lay tracks in
	if (std::ranges::any_of(simulation::Instances.sequence(), [](TAnimModel const *Instance) { return Instance != nullptr; }))
		return;
	// the line of the empty scenery in the middle of the view says the same: it gives way to this one
	m_empty_hint_frame = ImGui::GetFrameCount();
	auto *list{ImGui::GetBackgroundDrawList(ImGui::GetMainViewport())};
	auto const low{editor_ui::view_min()};
	auto const high{editor_ui::view_max()};
	auto const font{ImGui::GetFontSize()};
	auto const pad{std::round(font * 1.0f)};
	auto const picture{std::round(ImGui::GetTextLineHeight() * 1.3f)};
	auto const title{STR_C("The scenery has no tracks yet")};
	std::vector<std::pair<char const *, char const *>> rows;
	if (m_track_tab == track_tab::path)
		rows.emplace_back(editor_commands::key_text(editor_commands::command::tracks_lay), "the lay tool");
	rows.emplace_back("LMB", "on the ground: the first point, then the bends of the line, the curves at them made by themselves");
	rows.emplace_back("Enter", "lays the track clicked");
	rows.emplace_back(editor_commands::key_text(editor_commands::command::help), "all the shortcuts, and the tutorial");
	auto const width{std::min(high.x - low.x - 2.0f * pad, std::round(font * 30.0f))};
	auto const column{std::round(picture * 7.0f)}; // room for Ctrl + Shift + L
	auto const wrap{width - 2.0f * pad - column};
	float height{pad + font * 2.4f + pad * 0.5f};
	for (auto const &[gesture, action] : rows)
		height += std::max(picture, ImGui::CalcTextSize(STR_C(action), nullptr, false, wrap).y) + pad * 0.45f;
	height += pad * 0.6f;
	ImVec2 const top{std::round((low.x + high.x - width) * 0.5f), std::round((low.y + high.y - height) * 0.5f)};
	ImVec2 const bottom{top.x + width, top.y + height};
	auto const accent{family_colour(0)};
	list->AddRectFilled(top, bottom, IM_COL32(16, 20, 26, 215), std::round(font * 0.6f));
	list->AddRect(top, bottom, (accent & ~IM_COL32_A_MASK) | IM_COL32(0, 0, 0, 160), std::round(font * 0.6f), 0, 1.5f);
	auto const icon{std::round(font * 2.4f)};
	editor_icons::draw(list, editor_icons::icon::lay_track, ImVec2(top.x + pad + icon * 0.5f, top.y + pad + icon * 0.5f), accent);
	auto const big{font * 1.25f};
	list->AddText(nullptr, big, ImVec2(top.x + pad + icon + pad * 0.6f, std::round(top.y + pad + (icon - big) * 0.5f)), ImGui::GetColorU32(ImGuiCol_Text), title);
	auto y{top.y + pad + icon + pad * 0.5f};
	for (auto const &[rowFirst, rowSecond] : rows)
	{
		auto const text{STR_C(rowSecond)};
		auto const size{ImGui::CalcTextSize(text, nullptr, false, wrap)};
		auto const line{std::max(picture, size.y)};
		gesture_draw(*list, ImVec2(top.x + pad, std::round(y + (line - picture) * 0.5f)), picture, gesture_picture(rowFirst), ImGui::GetColorU32(ImGuiCol_Text));
		list->AddText(nullptr, 0.0f, ImVec2(top.x + pad + column, std::round(y + (line - size.y) * 0.5f)), ImGui::GetColorU32(ImGuiCol_Text, 0.85f), text, nullptr, wrap);
		y += line + pad * 0.45f;
	}
}

namespace
{
// the room the drawn gesture of a hint takes before its text
float picture_width(std::vector<gesture_word> const &words, float const picture)
{
	return words.empty() ? 0.0f : gesture_width(picture, words) + 5.0f;
}
} // namespace

// the button of the tools whose mode is on
editor_mode::track_tab editor_mode::shown_track_tab() const
{
	using enum editor_track_tab;
	if (false == m_track_window_open)
		return path;
	return m_track_tab == route ? straights : m_track_tab;
}

// the values of the change in progress and the number typed, by the cursor
void editor_mode::draw_cursor_readout() const
{
	ImGuiIO const &io = ImGui::GetIO();
	auto readout{track_readout()};
	if (auto const *meaning{typed_meaning()}; meaning != nullptr && false == m_typed.empty())
		readout += (readout.empty() ? "" : "\n") + std::string{"= "} + m_typed + "_   " + STR(meaning);
	if (readout.empty() || ImGui::GetIO().WantCaptureMouse)
		return;
	// a line with the sign of a warning in it is drawn in the colour of one, the sign drawn at its end: the font has no glyph of it
	std::vector<std::pair<std::string, bool>> lines;
	std::size_t begin{0};
	while (begin <= readout.size())
	{
		auto const end{std::min(readout.find('\n', begin), readout.size())};
		auto line{readout.substr(begin, end - begin)};
		auto const mark_at{line.find(editor_flow::kWarningMark)};
		auto const warned{mark_at != std::string::npos};
		if (warned)
			line.erase(mark_at, editor_flow::kWarningMark.size());
		lines.emplace_back(std::move(line), warned);
		begin = end + 1;
	}
	auto const mark{std::round(ImGui::GetTextLineHeight() * 0.9f)};
	ImVec2 size{0.0f, 0.0f};
	for (auto const &[line, warned] : lines)
	{
		size.x = std::max(size.x, ImGui::CalcTextSize(line.c_str()).x + (warned ? mark * 1.6f : 0.0f));
		size.y += ImGui::GetTextLineHeight();
	}
	auto *foreground{ImGui::GetForegroundDrawList(ImGui::GetMainViewport())};
	// right below the cursor, or on its other side where the view ends: it doesn't cover the panels by the view
	auto const low{editor_ui::view_min()};
	auto const high{editor_ui::view_max()};
	ImVec2 at{io.MousePos.x + 20.0f, io.MousePos.y + 20.0f};
	if (at.x + size.x + 10.0f > high.x)
		at.x = io.MousePos.x - 20.0f - size.x;
	if (at.y + size.y + 10.0f > high.y)
		at.y = io.MousePos.y - 20.0f - size.y;
	at.x = std::max(at.x, low.x + 10.0f);
	at.y = std::max(at.y, low.y + 10.0f);
	foreground->AddRectFilled(ImVec2(at.x - 6.0f, at.y - 4.0f), ImVec2(at.x + size.x + 6.0f, at.y + size.y + 4.0f), IM_COL32(0, 0, 0, 190), 4.0f);
	foreground->AddRect(ImVec2(at.x - 6.0f, at.y - 4.0f), ImVec2(at.x + size.x + 6.0f, at.y + size.y + 4.0f), overlay_color::marked, 4.0f);
	for (auto const &[line, warned] : lines)
	{
		foreground->AddText(at, warned ? overlay_color::warning : IM_COL32(255, 255, 255, 255), line.c_str());
		if (warned)
			editor_flow::draw_warning(*foreground, ImVec2(at.x + ImGui::CalcTextSize(line.c_str()).x + mark * 0.9f, at.y + ImGui::GetTextLineHeight() * 0.5f), mark, overlay_color::warning);
		at.y += ImGui::GetTextLineHeight();
	}
}

void editor_mode::draw_track_hints() const
{
	ImGuiIO const &io = ImGui::GetIO();
	auto *drawlist{ImGui::GetBackgroundDrawList(ImGui::GetMainViewport())};
	float const margin{12.0f};
	float const gap{14.0f};
	float const pad{4.0f};
	auto const chip = [drawlist, pad](ImVec2 const At, char const *Text, ImU32 const Background, ImU32 const Foreground) {
		auto const size{ImGui::CalcTextSize(Text)};
		drawlist->AddRectFilled(ImVec2(At.x, At.y - 2.0f), ImVec2(At.x + size.x + 2.0f * pad, At.y + size.y + 2.0f), Background, 3.0f);
		drawlist->AddText(ImVec2(At.x + pad, At.y), Foreground, Text);
		return size.x + 2.0f * pad;
	};
	auto hints{track_key_hints(false)};
	auto const picture{std::round(ImGui::GetTextLineHeight() * 1.15f)};
	std::vector<std::vector<gesture_word>> pictures;
	for (auto const &hint : hints)
		pictures.push_back(gesture_picture(hint.raw != nullptr ? hint.raw : hint.key));
	auto const width_of = [&hints, &pictures, picture, pad](std::size_t const Index) {
		auto const chip_width{hints[Index].raw != nullptr && gesture_keys_only(hints[Index].raw) ? 0.0f : ImGui::CalcTextSize(hints[Index].key).x + 2.0f * pad + 5.0f};
		return picture_width(pictures[Index], picture) + chip_width + ImGui::CalcTextSize(hints[Index].action.c_str()).x;
	};

	auto const mode{track_mode_name()};
	auto const left{editor_ui::view_min().x + margin};
	auto const available{editor_ui::view_max().x - editor_ui::view_min().x - 2.0f * margin};
	float width{ImGui::CalcTextSize(mode.c_str()).x + 2.0f * pad};
	std::size_t shown{0};
	for (; shown < std::min<std::size_t>(hints.size(), 3); ++shown)
	{
		auto const next{width + gap + width_of(shown)};
		if (next > available)
			break;
		width = next;
	}
	auto const height{ImGui::GetTextLineHeight()};
	auto const bottom{m_profile.strip_top > editor_ui::view_min().y + 4.0f * height ? std::min(editor_ui::view_max().y, m_profile.strip_top) : editor_ui::view_max().y};
	auto const y{bottom - margin - height};
	ImVec2 const from{left - 6.0f, y - pad - 2.0f};
	ImVec2 const to{left + width + 6.0f, y + height + pad};
	auto const hovered{io.MousePos.x > from.x - 40.0f && io.MousePos.x < to.x + 40.0f && io.MousePos.y > from.y - 40.0f && io.MousePos.y < to.y + 40.0f};
	auto const fade = [hovered](ImU32 const Colour) { return hovered ? (Colour & ~IM_COL32_A_MASK) | (((Colour >> IM_COL32_A_SHIFT) & 0xFF) / 4 << IM_COL32_A_SHIFT) : Colour; };
	drawlist->AddRectFilled(from, to, fade(IM_COL32(0, 0, 0, 160)), 4.0f);
	editor_ui::bottom_taken(from.y);
	auto x{left};
	auto const &modes{track_modes()};
	auto const tab{shown_track_tab()};
	auto const found{std::ranges::find_if(modes, [tab](track_mode const &Mode) { return Mode.tab == tab; })};
	auto const family{(family_colour(found != modes.end() ? found->family : 0) & ~IM_COL32_A_MASK) | IM_COL32(0, 0, 0, 235)};
	x += chip(ImVec2(x, y), mode.c_str(), fade(family), fade(IM_COL32(255, 255, 255, 255)));
	for (std::size_t i = 0; i < shown; ++i)
	{
		x += gap;
		if (false == pictures[i].empty())
			x += gesture_draw(*drawlist, ImVec2(x, std::round(y + (height - picture) * 0.5f)), picture, pictures[i], fade(IM_COL32(255, 255, 255, 230))) + 5.0f;
		if (hints[i].raw == nullptr || false == gesture_keys_only(hints[i].raw))
			x += chip(ImVec2(x, y), hints[i].key, fade(IM_COL32(255, 210, 60, 220)), fade(IM_COL32(20, 20, 20, 255))) + 5.0f;
		drawlist->AddText(ImVec2(x, y), fade(IM_COL32(255, 255, 255, 230)), hints[i].action.c_str());
		x += ImGui::CalcTextSize(hints[i].action.c_str()).x;
	}

	draw_cursor_readout();
}

void editor_mode::draw_blade_tips() const
{
	segment_data main;
	double tip{0.0};
	if (m_switch.placing && m_switch.connection < 0)
	{
		auto const preview{switch_preview()};
		if (preview.size() < 2)
			return;
		main = preview[0];
		tip = editor_track::blade_tip_of(preview[1]);
	}
	else if (auto const *selected{selected_track()}; selected != nullptr && selected->eType == tt_Switch && selected->m_paths.size() >= 2 && false == selected->m_editorremoved)
	{
		main = selected->m_paths[0];
		tip = editor_track::blade_tip_of(*selected);
	}
	else
		return;
	// on the photo the tips of the blades are seen where the switch seems to begin, the joint before them isn't
	screen_projection const projection;
	auto *drawlist{ImGui::GetBackgroundDrawList(ImGui::GetMainViewport())};
	geometry::bezier const curve{main};
	auto const mark = [&](double const Distance, ImU32 const Colour, float const Width, char const *Label, int const Side) {
		auto const t{curve.parameter(Distance)};
		auto const at{curve.point(t)};
		auto direction{plan_of(curve.first(t))};
		if (glm::length(direction) < 1e-9)
			return;
		direction = glm::normalize(direction);
		glm::dvec3 const across{-direction.y * 1.6, 0.0, direction.x * 1.6};
		projection.line(drawlist, at - across, at + across, IM_COL32(0, 0, 0, 170), Width + 3.0f);
		projection.line(drawlist, at - across, at + across, Colour, Width);
		if (ImVec2 screen; projection.project(at + across * static_cast<double>(Side), screen))
		{
			auto const size{ImGui::CalcTextSize(Label)};
			ImVec2 const corner{Side > 0 ? screen.x + 6.0f : screen.x - 6.0f - size.x, screen.y - 0.5f * size.y};
			drawlist->AddRectFilled({corner.x - 3.0f, corner.y - 1.0f}, {corner.x + size.x + 3.0f, corner.y + size.y + 1.0f}, IM_COL32(0, 0, 0, 160), 3.0f);
			drawlist->AddText(corner, Colour, Label);
		}
	};
	mark(0.0, IM_COL32(220, 220, 220, 230), 2.0f, STR_C("joint before the blades"), -1);
	if (tip > 0.05)
		mark(tip, IM_COL32(255, 170, 40, 255), 3.0f, STR_C("tips of the blades"), 1);
}

void editor_mode::draw_switch_problem(switch_problem const &Problem) const
{
	screen_projection const projection;
	auto *drawlist{ImGui::GetBackgroundDrawList(ImGui::GetMainViewport())};
	// blinking twice a second, never out quite
	auto const pulse{static_cast<float>(0.5 + 0.5 * std::cos(ImGui::GetTime() * 4.0 * glm::pi<double>()))};
	auto const colour{(overlay_color::invalid & ~IM_COL32_A_MASK) | (static_cast<ImU32>(70.0f + 185.0f * pulse) << IM_COL32_A_SHIFT)};
	for (auto const &path : Problem.paths)
		for (auto const &piece : path.pieces.empty() ? std::vector<segment_data>{path} : path.pieces)
		{
			bezier const curve{piece};
			auto previous{curve.point(0.0)};
			for (int i = 1; i <= 24; ++i)
			{
				auto const next{curve.point(i / 24.0)};
				projection.line(drawlist, previous, next, IM_COL32(0, 0, 0, 150), 10.0f);
				projection.line(drawlist, previous, next, colour, 6.0f);
				previous = next;
			}
		}
	auto const ink{Problem.solved ? overlay_color::marked : overlay_color::invalid};
	auto const label = [drawlist, ink](ImVec2 const &At, std::string const &Text) {
		auto const size{ImGui::CalcTextSize(Text.c_str(), nullptr, false, 460.0f)};
		drawlist->AddRectFilled({At.x - 5.0f, At.y - 3.0f}, {At.x + size.x + 5.0f, At.y + size.y + 3.0f}, IM_COL32(0, 0, 0, 200), 3.0f);
		drawlist->AddText(ImGui::GetFont(), ImGui::GetFontSize(), At, ink, Text.c_str(), nullptr, 460.0f);
	};
	for (auto const &[point, text] : Problem.marks)
	{
		ImVec2 screen;
		if (false == projection.project(point, screen))
			continue;
		auto const radius{10.0f + 8.0f * pulse};
		drawlist->AddCircle(screen, radius, IM_COL32(0, 0, 0, 150), 24, 6.0f);
		drawlist->AddCircle(screen, radius, colour, 24, 3.0f);
		if (false == text.empty())
			label({screen.x + 26.0f, screen.y - 0.5f * ImGui::GetFontSize()}, text);
	}
	// why, by the cursor
	if (auto const &io{ImGui::GetIO()}; false == Problem.text.empty() && ImGui::IsMousePosValid())
		label({io.MousePos.x + 20.0f, io.MousePos.y + 26.0f}, Problem.text);
}

namespace
{
// m between the axes of the two rails: the gauge and the head of a rail
double constexpr kRailAxes{1.5};

// over a dark edge: the light colours of the tracks being built stay seen over the light base map of the top view too
void draw_path_line(screen_projection const &projection, ImDrawList *drawlist, segment_data const &Path, ImU32 const Color)
{
	for (auto const &[colour, width] : {std::pair{IM_COL32(0, 0, 0, 170), 6.0f}, std::pair{Color, 3.0f}})
		for (auto const &piece : Path.pieces.empty() ? std::vector<segment_data>{Path} : Path.pieces)
		{
			bezier const curve{piece};
			auto previous{curve.point(0.0)};
			for (int i = 1; i <= 24; ++i)
			{
				auto const next{curve.point(i / 24.0)};
				projection.line(drawlist, previous, next, colour, width);
				previous = next;
			}
		}
}

// a point of the rail on the Side of the axis of the path
glm::dvec3 rail_point(bezier const &curve, double const T, double const Side)
{
	auto const tangent{plan_of(curve.first(T))};
	if (glm::length(tangent) < 1e-9)
		return curve.point(T);
	auto const across{glm::normalize(glm::dvec2{-tangent.y, tangent.x}) * (Side * 0.5 * kRailAxes)};
	return curve.point(T) + glm::dvec3{across.x, 0.0, across.y};
}

// both rails of a piece of the path
void draw_piece_rails(screen_projection const &projection, ImDrawList *drawlist, bezier const &curve, ImU32 const colour, float const width)
{
	for (auto const side : {-1.0, 1.0})
	{
		auto previous{rail_point(curve, 0.0, side)};
		for (int i = 1; i <= 24; ++i)
		{
			auto const next{rail_point(curve, i / 24.0, side)};
			projection.line(drawlist, previous, next, colour, width);
			previous = next;
		}
	}
}

// the track being laid as its two rails, at the height of the path
void draw_path_rails(screen_projection const &projection, ImDrawList *drawlist, segment_data const &Path, ImU32 const Color)
{
	for (auto const &[colour, width] : {std::pair{IM_COL32(0, 0, 0, 170), 4.0f}, std::pair{Color, 2.0f}})
		for (auto const &piece : Path.pieces.empty() ? std::vector<segment_data>{Path} : Path.pieces)
			draw_piece_rails(projection, drawlist, bezier{piece}, colour, width);
}

// a circle on the ground as wide as the rails are apart, around the point; a few pixels across at least, seen from far
void draw_track_width(screen_projection const &projection, ImDrawList *drawlist, glm::dvec3 const &Point, ImU32 const Color)
{
	ImVec2 centre;
	if (false == projection.project(Point, centre))
		return;
	std::array<ImVec2, 24> outline;
	auto seen{true};
	std::size_t i{0};
	while (i < outline.size() && seen)
	{
		auto const angle{2.0 * glm::pi<double>() * static_cast<double>(i) / outline.size()};
		seen = projection.project(Point + glm::dvec3{std::cos(angle), 0.0, std::sin(angle)} * (0.5 * kRailAxes), outline[i]);
		++i;
	}
	auto const dot{false == seen || std::hypot(outline[0].x - centre.x, outline[0].y - centre.y) < 4.0f};
	for (auto const &[colour, width] : {std::pair{IM_COL32(0, 0, 0, 170), 4.0f}, std::pair{Color, 2.0f}})
	{
		if (dot)
			drawlist->AddCircle(centre, 4.0f, colour, 16, width);
		else
			drawlist->AddPolyline(outline.data(), static_cast<int>(outline.size()), colour, ImDrawFlags_Closed, width);
	}
}

// whether a dot of the overlay is drawn at the point: in the 3D view only near the camera, where they can be told apart, from above all
// of them; Screen receives where
bool dot_seen(screen_projection const &projection, glm::dvec3 const &Point, glm::dvec3 const &eye, ImVec2 &Screen)
{
	auto const &display{ImGui::GetIO().DisplaySize};
	auto const reached{Global.EditorOrtho || glm::distance(Point, eye) <= kDotsRange};
	return reached && projection.project(Point, Screen) && Screen.x >= 0.0f && Screen.y >= 0.0f && Screen.x <= display.x && Screen.y <= display.y;
}

// the joints at the ends of the paths of the track
void draw_joint_dots(screen_projection const &projection, ImDrawList *drawlist, TTrack const &track, glm::dvec3 const &eye)
{
	for (auto const &path : track.m_paths)
		for (auto const point : {segment_data::point::start, segment_data::point::end})
		{
			ImVec2 screen;
			if (dot_seen(projection, path.points[point], eye, screen))
				drawlist->AddCircleFilled(screen, 3.5f, kJointColor);
		}
}

// the switches and the inserts of the connection planned, and the tracks crossing in it
void draw_connection_plan(screen_projection const &projection, ImDrawList *drawlist, connection::result const &plan)
{
	for (auto const &entry : plan.switches)
		for (auto const &path : entry.paths)
			draw_path_line(projection, drawlist, path, overlay_color::marked);
	for (auto const &insert : plan.inserts)
		draw_path_line(projection, drawlist, insert, overlay_color::grip);
	if (plan.crossing)
		for (int i = 0; i < 4; i += 2)
		{
			segment_data path;
			path.points[segment_data::point::start] = plan.ends[i];
			path.points[segment_data::point::end] = plan.ends[i + 1];
			draw_path_line(projection, drawlist, path, overlay_color::grip);
		}
}

ImU32 connection_colour(bool const valid, connection::result const &plan)
{
	if (false == valid)
		return overlay_color::invalid;
	return plan.warning.empty() ? overlay_color::highlight : overlay_color::warning;
}

// the lines told of a switch bent, in a box beside the point
void draw_readout_box(screen_projection const &projection, ImDrawList *drawlist, glm::dvec3 const &Point, std::vector<std::pair<std::string, ImU32>> const &Lines)
{
	ImVec2 screen;
	if (false == projection.project(Point, screen))
		return;
	auto const wrap{460.0f};
	auto height{0.0f};
	auto width{0.0f};
	for (auto const &[text, colour] : Lines)
	{
		auto const size{ImGui::CalcTextSize(text.c_str(), nullptr, false, wrap)};
		height += size.y + 2.0f;
		width = std::max(width, size.x);
	}
	ImVec2 corner{screen.x + 24.0f, screen.y + 24.0f};
	drawlist->AddRectFilled({corner.x - 6.0f, corner.y - 4.0f}, {corner.x + width + 6.0f, corner.y + height + 4.0f}, IM_COL32(10, 20, 30, 215), 4.0f);
	for (auto const &[text, colour] : Lines)
	{
		drawlist->AddText(ImGui::GetFont(), ImGui::GetFontSize(), corner, colour, text.c_str(), nullptr, wrap);
		corner.y += ImGui::CalcTextSize(text.c_str(), nullptr, false, wrap).y + 2.0f;
	}
}

// a radius counted positive the way the line turns, the other way with a minus
std::string curvature_text(double const Curvature)
{
	return std::abs(Curvature) < 2e-5 ? std::string{STR_C("straight")} : format("%.0f m", 1.0 / Curvature);
}

// a text beside a point of the line laid
void draw_line_label(screen_projection const &projection, ImDrawList *drawlist, glm::dvec3 const &Point, std::string const &Text, ImU32 const Colour)
{
	ImVec2 screen;
	if (false == projection.project(Point, screen))
		return;
	auto const size{ImGui::CalcTextSize(Text.c_str())};
	drawlist->AddRectFilled(ImVec2(screen.x + 6.0f, screen.y - 8.0f), ImVec2(screen.x + 14.0f + size.x, screen.y + 8.0f), IM_COL32(0, 0, 0, 180), 3.0f);
	drawlist->AddText(ImVec2(screen.x + 10.0f, screen.y - 8.0f), Colour, Text.c_str());
}

// the straights the next bend slides along, dashed
void draw_lay_guides(screen_projection const &projection, ImDrawList *drawlist, std::vector<std::pair<glm::dvec3, glm::dvec3>> const &guides)
{
	for (auto const &[from, to] : guides)
	{
		auto const length{plan_distance(from, to)};
		auto const dashes{std::clamp(static_cast<int>(length / 4.0), 1, 400)};
		for (int k = 0; k < dashes; k += 2)
			projection.line(drawlist, glm::mix(from, to, static_cast<double>(k) / dashes), glm::mix(from, to, static_cast<double>(k + 1) / dashes), IM_COL32(255, 255, 255, 150), 1.5f);
	}
}

// the straight or the curve of the pieces from i on told in its middle, with the sharpest radius of a curve; gives the piece after it
std::size_t draw_lay_run(screen_projection const &projection, ImDrawList *drawlist, std::vector<segment_data> const &preview, std::size_t const i)
{
	auto const radius{piece_plan_radius(preview[i])};
	bool const curved{radius >= 0.5};
	std::size_t j{i + 1};
	double length{bezier{preview[i]}.plan_length()};
	double sharpest{radius};
	for (; j < preview.size(); ++j)
	{
		auto const next{piece_plan_radius(preview[j])};
		if ((next >= 0.5) != curved)
			break;
		length += bezier{preview[j]}.plan_length();
		if (curved && next < sharpest)
			sharpest = next;
	}
	double along{0.0};
	glm::dvec3 middle{bezier{preview[i]}.point(0.5)};
	for (std::size_t k = i; k < j; ++k)
	{
		auto const piece{bezier{preview[k]}.plan_length()};
		if (along + piece >= length * 0.5)
		{
			middle = bezier{preview[k]}.point(piece > 1e-6 ? std::clamp((length * 0.5 - along) / piece, 0.0, 1.0) : 0.5);
			break;
		}
		along += piece;
	}
	if (ImVec2 screen; projection.project(middle, screen))
	{
		auto const label{curved ? format("R %.0f", sharpest) : std::string{STR_C("straight")}};
		auto const size{ImGui::CalcTextSize(label.c_str())};
		drawlist->AddRectFilled(ImVec2(screen.x + 6.0f, screen.y - 8.0f), ImVec2(screen.x + 14.0f + size.x, screen.y + 8.0f), IM_COL32(0, 0, 0, 180), 3.0f);
		drawlist->AddText(ImVec2(screen.x + 10.0f, screen.y - 8.0f), curved ? overlay_color::marked : overlay_color::highlight, label.c_str());
	}
	return j;
}

// the colour of how far the line laid is from a point clicked along a curve
ImU32 departure_colour(double const off)
{
	if (off < 0.0)
		return overlay_color::grip;
	if (off <= 0.1)
		return IM_COL32(90, 220, 110, 255);
	return off <= 0.3 ? IM_COL32(255, 200, 60, 255) : IM_COL32(255, 90, 70, 255);
}
} // namespace

// a slip is selected whole: all its tracks with the one picked
void editor_mode::draw_slip_selected(screen_projection const &projection, ImDrawList *drawlist) const
{
	auto const *selected{selected_track()};
	if (selected == nullptr || m_switch.slide.active)
		return;
	if (auto const slip{slip_of(*selected)})
	{
		for (auto const *part : slip->parts)
			for (auto const &path : part->m_paths)
				draw_path_line(projection, drawlist, path, overlay_color::highlight);
		draw_switch_numbers(projection, drawlist, slip->switches);
	}
	else if (auto const set{double_of(*selected)})
		draw_switch_numbers(projection, drawlist, {set->first, set->second});
}

// the numbers of the switches of the set at their blades, as the panel lists them, the one under the mouse there lit up
void editor_mode::draw_switch_numbers(screen_projection const &projection, ImDrawList *drawlist, std::vector<TTrack *> const &Switches) const
{
	if (m_track_tab != track_tab::path && m_track_tab != track_tab::turnout)
		return;
	auto const *hovered{ImGui::GetFrameCount() - m_equipment_frame <= 1 ? m_equipment_hovered : nullptr};
	for (std::size_t i = 0; i < Switches.size(); ++i)
	{
		auto const *track{Switches[i]};
		if (hovered != nullptr && track == hovered)
			for (auto const &path : track->m_paths)
				draw_path_line(projection, drawlist, path, overlay_color::marked);
		// beside the start of its blades, where its drive goes
		auto const spot{editor_track::drive_spot_of(*track)};
		if (ImVec2 at; projection.project(spot.has_value() ? spot->location : track->m_paths.front().points[segment_data::point::start], at))
			draw_switch_number(drawlist, at, i + 1, track == hovered || track == selected_track());
	}
}

// where the path under the cursor would be split
void editor_mode::draw_split_spot(screen_projection const &projection, ImDrawList *drawlist) const
{
	// none while a point is dragged: there is nothing to split then
	if (m_track_tab == track_tab::path && false == m_lay.active && false == m_track_gizmo_using && false == m_point_drag.active && false == m_handle_drag.active)
		if (auto const spot{split_spot()}; spot.track != nullptr)
		{
			ImVec2 at;
			if (projection.project(spot.point, at))
			{
				drawlist->AddCircle(at, 6.0f, overlay_color::highlight, 12, 1.5f);
				drawlist->AddText({at.x + 9.0f, at.y - 18.0f}, overlay_color::highlight, std::format("{}: {}", editor_commands::key_text(editor_commands::command::tracks_split), STR_C("split here")).c_str());
			}
		}
}

void editor_mode::draw_track_joints(screen_projection const &projection, ImDrawList *drawlist, glm::dvec3 const &eye) const
{
	auto const &display{ImGui::GetIO().DisplaySize};
	// far out the joints of the pieces would cover the tracks, only the free ends are told
	if (auto const joints{false == Global.EditorOrtho || display.y <= 0.0f || 2.0 * static_cast<double>(Global.EditorOrthoExtent) / display.y <= 1.0}; m_track_tab == track_tab::catenary || false == joints)
		return;
	for (auto const *track : simulation::Paths.sequence())
	{
		if (track == nullptr || track->m_editorremoved || track->m_paths.empty())
			continue;
		draw_joint_dots(projection, drawlist, *track, eye);
	}
}

// the ends joined to nothing, where a train would run off
void editor_mode::draw_loose_ends(screen_projection const &projection, ImDrawList *drawlist, glm::dvec3 const &eye) const
{
	for (auto const &point : free_end_points(eye, Global.EditorOrtho ? std::max(kDotsRange, static_cast<double>(Global.EditorOrthoExtent) * 2.0) : kDotsRange))
	{
		ImVec2 screen;
		if (dot_seen(projection, point, eye, screen))
		{
			drawlist->AddCircleFilled(screen, 5.0f, kFreeEndColor);
			drawlist->AddCircle(screen, 5.0f, IM_COL32(0, 0, 0, 160), 12, 1.0f);
		}
	}
}

// the track dragged out of a free end: into another one, over to the track beside, or as far as the cursor
void editor_mode::draw_extend_overlay(screen_projection const &projection, ImDrawList *drawlist) const
{
	if (m_extend.track != nullptr)
		draw_free_ends(m_extend.track, m_extend.track->iCategoryFlag & 15, std::array<TTrack const *, 1>{m_extend.track});
	crossover_plan plan;
	editor_track::snap_target target;
	if (extend_snap(target))
	{
		if (ImVec2 screen; projection.project(target.position, screen))
			drawlist->AddCircle(screen, 14.0f, IM_COL32(255, 60, 255, 255), 20, 3.0f);
		for (auto const &piece : extend_preview())
			draw_path_line(projection, drawlist, piece, overlay_color::marked);
	}
	else if (plan_crossover(plan))
	{
		for (auto const &piece : plan.paths)
			draw_path_line(projection, drawlist, piece, overlay_color::marked);
		for (auto const &piece : plan.inserts)
			draw_path_line(projection, drawlist, piece, overlay_color::grip);
	}
	else
	{
		for (auto const &piece : extend_preview())
			draw_path_line(projection, drawlist, piece, overlay_color::marked);
	}
}

// what letting go there makes, by the cursor
void editor_mode::draw_connection_label(screen_projection const &projection, ImDrawList *drawlist, std::string const &Text, ImU32 const Colour) const
{
	ImVec2 screen;
	if (false == projection.project(m_switch.mouse, screen))
		return;
	auto const size{ImGui::CalcTextSize(Text.c_str())};
	drawlist->AddRectFilled(ImVec2(screen.x + 14.0f, screen.y + 10.0f), ImVec2(screen.x + 22.0f + size.x, screen.y + 14.0f + size.y), IM_COL32(0, 0, 0, 180), 3.0f);
	drawlist->AddText(ImVec2(screen.x + 18.0f, screen.y + 12.0f), Colour, Text.c_str());
}

// what's told of the connection dragged: what it makes, or why it doesn't fit
std::string editor_mode::connection_told(bool const valid, connection::result const &plan) const
{
	if (valid)
		return connection_readout(plan);
	return plan.error.empty() ? std::string{STR_C("Drag onto the other track")} : plan.error;
}

// the connection of the tracks the switch being placed makes
void editor_mode::draw_connection_placing(screen_projection const &projection, ImDrawList *drawlist) const
{
	connection::request request;
	connection::result plan;
	// over a crossover there already, the double or the scissors one made with it
	auto const valid{m_switch.partner != nullptr ? plan_partner_connection(request, plan) : plan_connection(request, plan)};
	if (valid)
		draw_connection_plan(projection, drawlist, plan);
	else
		for (auto const &piece : switch_preview())
			draw_path_line(projection, drawlist, piece, overlay_color::invalid);
	draw_connection_label(projection, drawlist, connection_told(valid, plan), connection_colour(valid, plan));
}

// where the slip goes for a click there, before the click
void editor_mode::draw_slip_offer(screen_projection const &projection, ImDrawList *drawlist) const
{
	auto const &line{m_straights.current};
	auto const cursor{cursor_on_straight(line)};
	auto const along{std::clamp(line.along(cursor), 0.0, line.length)};
	if (plan_distance(line.start + glm::dvec3{line.direction.x, line.grade, line.direction.y} * along, cursor) <= kSwitchReach)
	{
		slip_plan plan;
		auto const valid{plan_double_slip(line, cursor, m_switch.templates[m_switch.armed], plan)};
		std::string text{plan.problem};
		glm::dvec3 marker{cursor};
		ImU32 colour{overlay_color::invalid};
		// with nothing crossing here the slip is dragged out with its crossing track
		if (false == valid && plan.lone)
		{
			colour = overlay_color::highlight;
			text = STR_C("Press and drag: the slip with its crossing track, through the quarter of the cursor");
		}
		else if (valid && plan.replaces != nullptr)
		{
			marker = plan.replaces->location();
			colour = overlay_color::highlight;
			text = STR_C("Press and drag: this double slip is replaced by the one chosen");
		}
		else if (valid)
		{
			for (int i = 0; i < 4; i += 2)
			{
				segment_data path;
				path.points[segment_data::point::start] = plan.points[i];
				path.points[segment_data::point::end] = plan.points[i + 1];
				draw_path_line(projection, drawlist, path, overlay_color::marked);
			}
			marker = {plan.crossing.x, line.start.y + line.grade * plan.alongfirst, plan.crossing.y};
			colour = overlay_color::highlight;
			text = plan.note.empty() ? std::string{STR_C("Press and drag: it goes here")} : plan.note;
		}
		ImVec2 screen;
		if (projection.project(marker, screen))
		{
			drawlist->AddCircle(screen, 12.0f, colour, 20, 2.5f);
			drawlist->AddText({screen.x + 16.0f, screen.y - 8.0f}, colour, text.c_str());
		}
	}
}

// the track the switch laid on from a free end leads into the free end the cursor is at, or why it can't
void editor_mode::draw_free_bend_target(screen_projection const &projection, ImDrawList *drawlist, free_bend const &bend, std::vector<std::pair<std::string, ImU32>> &lines)
{
	if (bend.problem.empty())
		lines.emplace_back(link_summary(bend.target, bend.link, editor_track::branch_radius(bend.paths[bend.diverging ? 1 : 0])), IM_COL32(255, 60, 255, 255));
	else
		lines.emplace_back(bend.problem, overlay_color::invalid);
	ImVec2 screen;
	if (projection.project(bend.target.position, screen))
		drawlist->AddCircle(screen, 14.0f, bend.problem.empty() ? IM_COL32(255, 60, 255, 255) : overlay_color::invalid, 20, 3.0f);
}

// laid on from a free end: bent, the radius of the main track and the way of the diverging one, the track into the free end the
// cursor is at, the norms; from an end of a switch, the change of the curvature from it
void editor_mode::draw_free_switch_readout(screen_projection const &projection, ImDrawList *drawlist, std::vector<segment_data> const &preview) const
{
	// few lines: the radii, the track into the free end, the warnings; what the keys do the bar at the bottom tells
	std::vector<std::pair<std::string, ImU32>> lines;
	if (free_bend bend; free_switch_bend(bend))
	{
		if (bend.radius > 0.0)
			lines.emplace_back(format(bend.side == bend.turn ? STR_C("one-sided: main R %.0f m, diverging R %.0f m") : STR_C("two-sided: main R %.0f m, diverging R %.0f m"), bend.radius, editor_track::branch_radius(bend.paths[1])),
			                   IM_COL32(255, 170, 40, 255));
		if (bend.target.track != nullptr)
			draw_free_bend_target(projection, drawlist, bend, lines);
		// what it breaks first: it isn't laid so
		for (auto const &refusal : bend.report.refusals)
			lines.emplace_back(refusal, overlay_color::invalid);
		for (auto const &warning : bend.report.warnings)
			lines.emplace_back(warning, overlay_color::invalid);
	}
	for (auto const &warning : free_switch_exits(preview))
		lines.emplace_back(warning, overlay_color::invalid);
	if (false == lines.empty())
		draw_readout_box(projection, drawlist, m_switch.point, lines);
}

// into a curve: the ends of the cant ramps, what the start was drawn to, the radii at the ends of the switch and the norms
void editor_mode::draw_curved_switch_readout(screen_projection const &projection, ImDrawList *drawlist, std::vector<segment_data> const &preview) const
{
	auto const &tool{m_switch};
	auto const points{frame_points(tool.frame)};
	for (auto const end : switch_curve::ramp_ends(points))
	{
		auto const sample{sample_at(tool.frame, end)};
		glm::dvec3 const across{-sample.tangent.y * 2.5, 0.0, sample.tangent.x * 2.5};
		projection.line(drawlist, sample.position - across, sample.position + across, IM_COL32(255, 170, 40, 255), 3.0f);
		ImVec2 screen;
		if (projection.project(sample.position + across, screen))
			drawlist->AddText({screen.x + 4.0f, screen.y - 7.0f}, IM_COL32(255, 170, 40, 255), STR_C("ramp"));
	}
	int forward;
	int side;
	curved_switch_pose(forward, side);
	std::string snapped;
	std::vector<std::string> notes;
	std::vector<std::string> warnings;
	std::vector<std::pair<std::string, ImU32>> lines;
	double station;
	if (auto const &shape{tool.templates[tool.armed]}; shape.double_slip)
	{
		// a slip bent: the radii of its tracks and its slip curves, its middle where the station is
		curved_slip plan;
		plan_curved_slip(shape, forward, side, plan);
		snapped = plan.snapped;
		station = plan.middle;
		auto const report{curved_slip_report(plan, shape.type)};
		for (auto const &line : slip_report_lines(report))
			lines.emplace_back(line, IM_COL32(255, 255, 255, 235));
		notes = report.notes;
		// what it breaks first: it isn't laid so
		warnings = report.refusals;
		warnings.insert(warnings.end(), report.warnings.begin(), report.warnings.end());
	}
	else
	{
		station = curved_switch_start(forward, &snapped);
		auto const spot{dragged_spot()};
		if (spot.found())
			station = spot.along;
		auto const report{curved_switch_report(tool.templates[spot.found() ? spot.shape : tool.armed], preview, m_switch.frame, station, forward, &m_switch.frame_tracks)};
		if (report.curved)
		{
			lines.emplace_back(format(STR_C("main track R %s at the start, %s at the end"), curvature_text(report.main_start).c_str(), curvature_text(report.main_end).c_str()), IM_COL32(255, 255, 255, 235));
			lines.emplace_back(format(STR_C("diverging track R %s at the start, %s at the end"), curvature_text(report.branch_start).c_str(), curvature_text(report.branch_end).c_str()), IM_COL32(255, 255, 255, 235));
		}
		lines.emplace_back(format(STR_C("cant %.0f mm at the start, %.0f mm at the end"), report.cant_start, report.cant_end), IM_COL32(255, 255, 255, 235));
		notes = report.notes;
		warnings = report.refusals;
		warnings.insert(warnings.end(), report.warnings.begin(), report.warnings.end());
	}
	if (false == snapped.empty())
		lines.emplace(lines.begin(), snapped, IM_COL32(255, 170, 40, 255));
	for (auto const &note : notes)
		lines.emplace_back(note, IM_COL32(170, 200, 230, 235));
	for (auto const &warning : warnings)
		lines.emplace_back(warning, overlay_color::invalid);
	draw_readout_box(projection, drawlist, sample_at(tool.frame, station).position, lines);
}

// the free end the diverging track of the switch being placed leads into, or why it can't
void editor_mode::draw_switch_link(screen_projection const &projection, ImDrawList *drawlist) const
{
	switch_link plan;
	auto const linked{plan_switch_link(plan)};
	ImVec2 screen;
	if (plan.target.track != nullptr && projection.project(plan.target.position, screen))
	{
		drawlist->AddCircle(screen, 14.0f, linked ? IM_COL32(255, 60, 255, 255) : overlay_color::invalid, 20, 3.0f);
		if (false == linked && false == plan.reason.empty())
			drawlist->AddText({screen.x + 18.0f, screen.y - 8.0f}, overlay_color::invalid, plan.reason.c_str());
	}
}

// the switch being placed with what's told of it
void editor_mode::draw_switch_placing(screen_projection const &projection, ImDrawList *drawlist) const
{
	auto const preview{switch_preview()};
	for (auto const &piece : preview)
		draw_path_line(projection, drawlist, piece, overlay_color::marked);
	// moved back onto the straight or into the curve, or too long for it: what's in the way blinks
	if (auto const problem{switch_drag_problem()})
		draw_switch_problem(*problem);
	if (m_switch.free && preview.size() >= 2)
		draw_free_switch_readout(projection, drawlist, preview);
	if (m_switch.curved && m_switch.connection < 0 && preview.size() >= 2)
		draw_curved_switch_readout(projection, drawlist, preview);
	draw_switch_link(projection, drawlist);
}

// the curves of the line laid by the points: the bends eased, the curves traced, in the colour of a warning where they don't meet
// the norms; the length of the straights between them
void editor_mode::draw_lay_curve_labels(screen_projection const &projection, ImDrawList *drawlist) const
{
	auto const &plan{m_lay.plan};
	for (auto const &curve : plan.shape.curves)
	{
		if (curve.vertex < 0 || curve.vertex >= static_cast<int>(plan.shape.vertex_chainages.size()))
			continue;
		auto const at{alignment::evaluate(plan.shape, plan.shape.vertex_chainages[curve.vertex]).position};
		if (plan.traced.has_value() && curve.vertex < static_cast<int>(plan.traced->curves.size()))
		{
			auto const &traced{plan.traced->curves[curve.vertex]};
			draw_line_label(projection, drawlist, at, traced_label(traced), traced_colour(traced));
			continue;
		}
		draw_line_label(projection, drawlist, at, curve_short(curve, laying_norms()), alignment::meets_norms(curve, plan.design) ? overlay_color::marked : overlay_color::warning);
	}
	for (auto const &e : plan.shape.elements)
		if (e.kind == alignment::element_kind::straight && e.length >= 20.0)
			draw_line_label(projection, drawlist, alignment::evaluate(plan.shape, e.chainage + e.length * 0.5).position, format(STR_C("straight %.0f m"), e.length), overlay_color::highlight);
}

// how far the line laid is from the point clicked along a curve, -1 for any other
double editor_mode::lay_departure(glm::dvec3 const &Point) const
{
	for (auto const &trace : m_lay.plan.traces)
		for (std::size_t k = 0; k < trace.points.size() && k < trace.offsets.size(); ++k)
			if (glm::distance(trace.points[k], Point) < 1e-6)
				return std::abs(trace.offsets[k]);
	return -1.0;
}

// a point clicked along the middle of the track seen on the photo: in the colour of how far the line is from it, against how sure the click
// was; the point the line couldn't be fitted to, the line stayed as it was, with a ring
void editor_mode::draw_traced_point(ImDrawList *drawlist, std::size_t const Index, ImVec2 const &Screen) const
{
	auto const &lay{m_lay};
	auto const &traced{lay.plan.traced};
	auto colour{overlay_color::grip};
	if (auto const off{lay_departure(lay.points[Index])}; off >= 0.0)
	{
		auto const sigma{Index < lay.sigmas.size() && lay.sigmas[Index] > 0.0 ? lay.sigmas[Index] : 0.1};
		colour = IM_COL32(255, 90, 70, 255);
		if (off <= std::max(0.1, sigma))
			colour = IM_COL32(90, 220, 110, 255);
		else if (off <= std::max(0.3, 3.0 * sigma))
			colour = IM_COL32(255, 200, 60, 255);
	}
	if (auto const index{Index - (lay.start.track != nullptr ? 1 : 0)}; traced.has_value() && index < traced->misfit.size() && traced->misfit[index] != 0)
	{
		colour = IM_COL32(255, 200, 60, 255);
		drawlist->AddCircle(Screen, 8.5f, colour, 16, 2.0f);
	}
	drawlist->AddCircleFilled(Screen, 4.5f, colour);
	drawlist->AddCircle(Screen, 4.5f, IM_COL32(0, 0, 0, 170), 12, 1.5f);
}

// traced on the photo: the turnouts the line starts and ends with, as they'd go in, told what they are and how far the norms of the head
// moved them; the crossover between two tracks; the run alongside a track
void editor_mode::draw_lay_station(screen_projection const &projection, ImDrawList *drawlist) const
{
	auto const &station{m_lay.station};
	if (false == station.valid)
		return;
	auto constexpr rails{IM_COL32(120, 220, 255, 235)};
	auto constexpr text{IM_COL32(120, 220, 255, 255)};
	for (auto const *turnout : {&station.start, &station.end})
	{
		if (false == turnout->has_value())
			continue;
		for (auto const &path : (*turnout)->paths)
			draw_path_rails(projection, drawlist, path, rails);
		draw_line_label(projection, drawlist, (*turnout)->start, (*turnout)->label, text);
		if (false == (*turnout)->note.empty())
			draw_line_label(projection, drawlist, (*turnout)->end, (*turnout)->note, overlay_color::warning);
	}
	if (station.crossover)
	{
		for (auto const &placed : station.connection.switches)
			for (auto const &path : placed.paths)
				draw_path_rails(projection, drawlist, path, rails);
		for (auto const &insert : station.connection.inserts)
			draw_path_rails(projection, drawlist, insert, rails);
		if (station.start.has_value())
			draw_line_label(projection, drawlist, station.start->start, format(STR_C("crossover · %s"), station.start->label.c_str()), text);
	}
	if (station.alongside.has_value())
		draw_line_label(projection, drawlist, station.alongside->at, format(STR_C("alongside %s · %.2f m"), station.alongside->neighbour.c_str(), std::abs(station.alongside->spacing)), overlay_color::marked);
	if (false == station.refusal.empty() && false == m_lay.points.empty())
		draw_line_label(projection, drawlist, m_lay.points.back(), station.refusal, overlay_color::invalid);
}

// traced: the leg from the last point to the cursor, dashed, where the next click goes
void editor_mode::draw_traced_leg(screen_projection const &projection, ImDrawList *drawlist) const
{
	auto const &lay{m_lay};
	if (lay.mode != lay_mode::traced || lay.points.empty() || lay.mouse_snap.track != nullptr || plan_distance(lay.points.back(), lay.mouse) <= 1.0)
		return;
	auto const &from{lay.points.back()};
	auto const dashes{std::clamp(static_cast<int>(plan_distance(from, lay.mouse) / 3.0), 1, 400)};
	for (int k = 0; k < dashes; k += 2)
		projection.line(drawlist, glm::mix(from, lay.mouse, static_cast<double>(k) / dashes), glm::mix(from, lay.mouse, static_cast<double>(k + 1) / dashes), IM_COL32(255, 255, 255, 170), 1.5f);
	if (ImVec2 cursor; false == lay.photo.has_value() && projection.project(lay.mouse, cursor))
		drawlist->AddCircle(cursor, 6.0f, overlay_color::grip, 16, 2.0f);
}

// the runs along the photo: the axis walked in the cyan of the snap, what each tells at its end
void editor_mode::draw_photo_runs(screen_projection const &projection, ImDrawList *drawlist) const
{
	auto const &lay{m_lay};
	for (auto const &run : lay.photo_runs)
	{
		auto const height{run.first < lay.points.size() ? lay.points[run.first].y : lay.mouse.y};
		for (std::size_t i = 0; i + 1 < run.walked.size(); ++i)
			projection.line(drawlist, {run.walked[i].x, height, run.walked[i].y}, {run.walked[i + 1].x, height, run.walked[i + 1].y}, IM_COL32(60, 220, 255, 230), 3.0f);
		ImVec2 end;
		if (run.walked.empty() || false == projection.project({run.walked.back().x, height, run.walked.back().y}, end))
			continue;
		auto const text{photo_run_text(run)};
		auto const size{ImGui::CalcTextSize(text.c_str())};
		ImVec2 const at{end.x + 12.0f, end.y - 0.5f * size.y};
		drawlist->AddRectFilled({at.x - 4.0f, at.y - 2.0f}, {at.x + size.x + 4.0f, at.y + size.y + 2.0f}, IM_COL32(10, 30, 40, 220), 3.0f);
		drawlist->AddRect({at.x - 4.0f, at.y - 2.0f}, {at.x + size.x + 4.0f, at.y + size.y + 2.0f}, IM_COL32(60, 220, 255, 255), 3.0f);
		drawlist->AddText(at, IM_COL32(200, 245, 255, 255), text.c_str());
	}
}

// the cursor on the axis of the track seen on the photo: the axis a few metres either way, the rails beside it bold, unlike the rings of
// the free ends, and the point as a diamond
void editor_mode::draw_photo_axis(screen_projection const &projection, ImDrawList *drawlist) const
{
	auto const &lay{m_lay};
	auto const colour{IM_COL32(60, 220, 255, 255)};
	glm::dvec3 const at{lay.photo->point.x, lay.mouse.y, lay.photo->point.y};
	glm::dvec3 const way{lay.photo->direction.x, 0.0, lay.photo->direction.y};
	glm::dvec3 const side{way.z, 0.0, -way.x};
	projection.line(drawlist, at - way * 8.0, at + way * 8.0, IM_COL32(60, 220, 255, 160), 1.0f);
	for (auto const off : {-0.5 * photo_rails(), 0.5 * photo_rails()})
	{
		projection.line(drawlist, at + side * off - way * 4.0, at + side * off + way * 4.0, IM_COL32(0, 0, 0, 160), 4.0f);
		projection.line(drawlist, at + side * off - way * 4.0, at + side * off + way * 4.0, colour, 2.0f);
	}
	ImVec2 point;
	if (false == projection.project(at, point))
		return;
	auto constexpr r{7.0f};
	ImVec2 const top{point.x, point.y - r};
	ImVec2 const right{point.x + r, point.y};
	ImVec2 const bottom{point.x, point.y + r};
	ImVec2 const left{point.x - r, point.y};
	drawlist->AddQuadFilled(top, right, bottom, left, colour);
	drawlist->AddQuad(top, right, bottom, left, IM_COL32(0, 0, 0, 220), 1.5f);
}

// the points clicked and the straights from one to the next
void editor_mode::draw_lay_points(screen_projection const &projection, ImDrawList *drawlist) const
{
	auto const &lay{m_lay};
	for (auto const &[colour, width] : {std::pair{IM_COL32(0, 0, 0, 120), 3.0f}, std::pair{IM_COL32(255, 255, 255, 160), 1.0f}})
		for (std::size_t i = 0; i + 1 < lay.points.size() && lay.mode != lay_mode::traced; ++i)
			projection.line(drawlist, lay.points[i], lay.points[i + 1], colour, width);
	// the bends of straights as squares, the points along a curve as dots in the colour of how far the line laid is from them
	for (std::size_t i = 0; i < lay.points.size(); ++i)
	{
		ImVec2 screen;
		if (false == projection.project(lay.points[i], screen))
			continue;
		// the start of the line as wide as the track
		if (i == 0)
		{
			draw_track_width(projection, drawlist, lay.points[i], overlay_color::grip);
			continue;
		}
		if (i < lay.modes.size() && lay.modes[i] == lay_mode::traced)
		{
			draw_traced_point(drawlist, i, screen);
			continue;
		}
		if (i < lay.modes.size() && lay.modes[i] == lay_mode::curve)
		{
			auto const off{lay_departure(lay.points[i])};
			drawlist->AddCircleFilled(screen, 4.5f, departure_colour(off));
			drawlist->AddCircle(screen, 4.5f, IM_COL32(0, 0, 0, 170), 12, 1.5f);
			continue;
		}
		drawlist->AddRectFilled(ImVec2(screen.x - 4.5f, screen.y - 4.5f), ImVec2(screen.x + 4.5f, screen.y + 4.5f), overlay_color::grip);
		drawlist->AddRect(ImVec2(screen.x - 4.5f, screen.y - 4.5f), ImVec2(screen.x + 4.5f, screen.y + 4.5f), IM_COL32(0, 0, 0, 170), 0.0f, 0, 1.5f);
	}
}

// the track being laid
void editor_mode::draw_lay_overlay(screen_projection const &projection, ImDrawList *drawlist) const
{
	auto const &lay{m_lay};
	auto const &plan{lay.plan};
	auto const piece_colour = [&lay, &plan](segment_data const &Path) {
		if (false == lay.preview_error.empty() && plan.shape.warnings.empty())
			return overlay_color::warning;
		return piece_plan_radius(Path) < 0.5 ? IM_COL32(255, 255, 255, 230) : overlay_color::marked;
	};
	for (auto const &piece : lay.preview)
		draw_path_rails(projection, drawlist, piece, piece_colour(piece));
	draw_lay_station(projection, drawlist);
	draw_lay_guides(projection, drawlist, plan.guides);
	if (plan.shape.valid)
		draw_lay_curve_labels(projection, drawlist);
	std::size_t const n{plan.shape.valid ? 0 : lay.preview.size()};
	std::size_t i{0};
	while (i < n)
		i = draw_lay_run(projection, drawlist, lay.preview, i);
	draw_lay_points(projection, drawlist);
	draw_traced_leg(projection, drawlist);
	// the point the cursor would add along a curve
	if (ImVec2 cursor; lay.mode == lay_mode::curve && false == lay.points.empty() && lay.mouse_snap.track == nullptr && projection.project(lay.mouse, cursor))
		drawlist->AddCircle(cursor, 6.0f, departure_colour(lay_departure(lay.mouse)), 16, 2.0f);
	ImVec2 screen;
	if (lay.mouse_snap.track != nullptr && projection.project(lay.mouse_snap.position, screen))
		drawlist->AddCircle(screen, 14.0f, IM_COL32(255, 60, 255, 255), 20, 3.0f);
	if (lay.start.track != nullptr && projection.project(lay.start.position, screen))
		drawlist->AddCircle(screen, 10.0f, IM_COL32(255, 60, 255, 255), 20, 2.0f);
	draw_photo_runs(projection, drawlist);
	if (lay.photo.has_value() && lay.mouse_snap.track == nullptr)
	{
		draw_photo_axis(projection, drawlist);
		ImGui::SetMouseCursor(ImGuiMouseCursor_None);
	}
	else if (lay.points.empty() && lay.mouse_snap.track == nullptr)
		draw_cursor_ring(lay.mouse);
	if (false == m_extend.active)
		draw_free_ends(nullptr, kRailCategory, {});
}

// the piece of the straight shifted around an obstacle
void editor_mode::draw_detour_overlay(screen_projection const &projection, ImDrawList *drawlist) const
{
	auto const outline{detour_outline()};
	for (std::size_t i = 0; i + 1 < outline.size(); ++i)
		projection.line(drawlist, outline[i], outline[i + 1], overlay_color::marked, 3.0f);
	for (std::size_t i = 0; i < outline.size() && i < m_straights.detour.size(); ++i)
	{
		ImVec2 screen;
		if (projection.project(outline[i], screen))
			drawlist->AddCircleFilled(screen, 6.0f, overlay_color::invalid);
	}
}

void editor_mode::draw_build_overlay() const
{
	screen_projection const projection;
	ImDrawList *drawlist = ImGui::GetBackgroundDrawList(ImGui::GetMainViewport());
	draw_slip_selected(projection, drawlist);
	draw_split_spot(projection, drawlist);
	glm::dvec3 const eye{Global.pCamera.Pos};
	draw_track_joints(projection, drawlist, eye);
	draw_loose_ends(projection, drawlist, eye);
	if (m_extend.active)
		draw_extend_overlay(projection, drawlist);
	if (m_switch.placing && m_switch.connection >= 0 && m_switch.curved)
		// along a curve it's worked out as the switch is let go
		draw_connection_label(projection, drawlist, connection_name(m_switch.connection), overlay_color::highlight);
	if (m_switch.placing && m_switch.connection >= 0 && false == m_switch.curved)
		draw_connection_placing(projection, drawlist);
	else if (auto const *selected{selected_track()}; false == m_switch.placing && m_track_tab == track_tab::turnout && m_switch.connection < 0 && m_switch.armed >= 0 && m_switch.armed < static_cast<int>(m_switch.templates.size()) &&
	                                                 m_switch.templates[m_switch.armed].double_slip && selected != nullptr && selected == m_straights.current_for && false == m_straights.current.tracks.empty() &&
	                                                 false == ImGui::GetIO().WantCaptureMouse)
		draw_slip_offer(projection, drawlist);
	else if (m_switch.placing)
		draw_switch_placing(projection, drawlist);
	// a switch refused or laid elsewhere than dragged to: where and why, a while after it's let go
	if (false == m_switch.placing && ImGui::GetTime() < m_switch_flash_until)
	{
		// told by the cursor already: the place is shown alone, not the same words twice
		auto problem{m_switch_flash};
		if (ui()->refusal_shown() == problem.text)
			problem.text.clear();
		draw_switch_problem(problem);
	}
	if (m_lay.active)
		draw_lay_overlay(projection, drawlist);
	if (false == m_straights.detour.empty())
		draw_detour_overlay(projection, drawlist);
	if ((m_point_drag.moved || (m_track_gizmo_using && m_track_point.valid())) && editor_track::is_end(m_track_point.kind) && m_track_drag_points.empty())
		if (auto const *track{selected_track()}; track != nullptr)
			draw_free_ends(track, track->iCategoryFlag & 15, m_track_drag);
}
