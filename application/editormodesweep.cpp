/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "application/editormode.h"
#include "application/editoruilayer.h"
#include "application/editorprojection.h"
#include "application/editormodeshared.h"
#include "editor/editorFormat.hpp"
#include "editor/editorGeometry.hpp"
#include "editor/editorIncludeInfo.hpp"
#include "editor/editorSettings.hpp"

#include "rendering/renderer.h"
#include "scene/scenelayers.h"
#include "simulation/simulation.h"
#include "utilities/Globals.h"
#include "utilities/Logs.h"
#include "utilities/utilities.h"
#include "world/Sweep.h"
#include "model/AnimModel.h"
#include "world/Track.h"

#include "imgui/imgui.h"
#include "utilities/translation.h"
#include <glm/gtc/matrix_transform.hpp>
#include <algorithm>
#include <array>
#include <cstdint>
#include <format>
#include <optional>
#include <regex>
#include <cctype>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <set>
#include <sstream>
#include <string_view>
#include <system_error>

namespace
{

using geometry::bezier;
using geometry::plan_distance;
using geometry::plan_of;
using geometry::reversed;

double const kSweepRouteReach{2000.0}; // m each way through the switches
double const kSweepOutlineStep{1.0};
double const kSweepNear{4.0}; // m, a model along a curve this close to the selected path belongs to its line
double const kSweepGrab{25.0}; // m from the track, a press this close marks the stretch of the model
std::size_t const kSweepModelList{400};
double const kRailTop{0.18}; // m from the points of a track to the top of its rails

glm::dvec3 flat(glm::dvec3 Vector)
{
	Vector.y = 0.0;
	return glm::length(Vector) > 1e-9 ? glm::normalize(Vector) : glm::dvec3{0.0, 0.0, 1.0};
}

// the edges of the platforms in peronowe/ are named by the count of the edges and the height: 1k96w200m, 2k30w..., 1kraw200m55cm,
// old_1k76w..., old2_peron1k30w..., old_peron1k_prosty_h70...; the rest there are the benches, the lamps and such. their side facing the track is the edge
double platform_height(std::string File)
{
	std::ranges::transform(File, File.begin(), [](unsigned char const Character) { return static_cast<char>(std::tolower(Character)); });
	std::ranges::replace(File, '\\', '/');
	auto const slash{File.rfind('/')};
	if (slash == std::string::npos || File.substr(0, slash).find("peron") == std::string::npos)
		return 0.0;
	static std::regex const pattern{R"(^(?:old2?_)?(?:(?:peron)?\dk(\d\d)|\dkraw\d+m(\d\d)cm|peron.*_h(\d\d))(?:[^\d]|$))"};
	std::smatch match;
	if (auto const name{File.substr(slash + 1)}; false == std::regex_search(name, match, pattern))
		return 0.0;
	for (std::size_t i = 1; i < match.size(); ++i)
		if (match[i].matched)
			return std::stoi(match[i].str()) / 100.0;
	return 0.0;
}

bool platform_model(std::string const &File)
{
	return platform_height(File) > 0.0;
}

// the edge of the platform 1.725 m from the axis on the side it stands, set back further by the widening of the gauge
void platform_edge(sweep_node::state &State, std::string const &Model, double const Base)
{
	State.lateral = std::copysign(EditorSettings.platform_edge(), State.lateral == 0.0 ? 1.0 : State.lateral);
	State.side_anchor = 1;
	State.height_anchor = 3;
	if (auto const height{platform_height(Model)}; height > 0.0)
		State.height = Base + height;
	State.widen = true;
	State.platform = true;
}

bool platform_distance()
{
	std::array const distances{1.725, 1.675, 1.650};
	auto const current{EditorSettings.platform_edge()};
	int chosen{0};
	for (int i = 0; i < static_cast<int>(distances.size()); ++i)
		if (std::abs(current - distances[i]) < std::abs(current - distances[chosen]))
			chosen = i;
	ImGui::TextDisabled("%s", STR_C("The edge of the platform from the axis of the track"));
	if (false == segmented("platformdistance", chosen,
	                       {{0, "1.725 m", "1.725 m: lines of out-of-gauge loads, older platforms"},
	                        {1, "1.675 m", "1.675 m: nominal by the 0.55 and 0.76 m platforms"},
	                        {2, "1.650 m", "1.650 m: the least allowed in service"}}))
		return false;
	EditorSettings.platform_edge(distances[chosen]);
	EditorSettings.save();
	return true;
}

bool same_piece(segment_data const &A, segment_data const &B)
{
	for (int i = 0; i < 4; ++i)
		if (glm::distance(A.points[i], B.points[i]) > 1e-3)
			return false;
	return std::abs(A.rolls[0] - B.rolls[0]) < 1e-3f && std::abs(A.rolls[1] - B.rolls[1]) < 1e-3f;
}

bool same_pieces(std::vector<segment_data> const &A, std::vector<segment_data> const &B)
{
	if (A.size() != B.size())
		return false;
	for (std::size_t i = 0; i < A.size(); ++i)
		if (false == same_piece(A[i], B[i]))
			return false;
	return true;
}

// a piece of a model along a curve lying on a path of a track, along it or against it
struct PieceOnPath
{
	std::size_t piece{0};
	int path{0};
	bool reversed{false};
};

struct PieceOnTrack
{
	std::size_t piece{0};
	TTrack *track{nullptr};
	int path{0};
	bool reversed{false};
};

// the paths of the track the pieces lie on
std::vector<PieceOnPath> piecesOnTrack(std::vector<segment_data> const &Pieces, TTrack const &Track)
{
	std::vector<PieceOnPath> found;
	for (std::size_t i = 0; i < Pieces.size(); ++i)
		for (int path = 0; path < static_cast<int>(Track.m_paths.size()); ++path)
		{
			auto const along{same_piece(Pieces[i], Track.m_paths[path])};
			if (along || same_piece(Pieces[i], reversed(Track.m_paths[path])))
				found.push_back({i, path, false == along});
		}
	return found;
}

// the paths of all the tracks of the scenery the pieces lie on
std::vector<PieceOnTrack> piecesOnPaths(std::vector<segment_data> const &Pieces)
{
	std::vector<PieceOnTrack> found;
	for (auto *track : simulation::Paths.sequence())
	{
		if (track == nullptr || track->m_editorremoved)
			continue;
		for (auto const &lying : piecesOnTrack(Pieces, *track))
			found.emplace_back(lying.piece, track, lying.path, lying.reversed);
	}
	return found;
}

int nearestPath(TTrack const *track, glm::dvec3 const &Point)
{
	auto nearest{0};
	auto best{std::numeric_limits<double>::max()};
	for (int i = 0; i < static_cast<int>(track->m_paths.size()); ++i)
	{
		bezier const curve{track->m_paths[i]};
		for (int k = 0; k <= 32; ++k)
			if (auto const distance{plan_distance(curve.point(k / 32.0), Point)}; distance < best)
			{
				best = distance;
				nearest = i;
			}
	}
	return nearest;
}

} // namespace

void editor_mode::sweep_scan_models()
{
	auto &tool{m_sweep};
	EditorIncludes.start();
	auto changed{false};
	if (false == tool.scanned)
	{
		tool.scanned = true;
		changed = true;
		std::error_code error;
		for (std::filesystem::recursive_directory_iterator entry{"models", std::filesystem::directory_options::skip_permission_denied, error}, end; entry != end; entry.increment(error))
		{
			std::error_code status;
			if (false == entry->is_regular_file(status))
				continue;
			std::string extension;
			std::string name;
			try
			{
				extension = ToLower(entry->path().extension().string());
				if (extension != ".e3d" && extension != ".t3d")
					continue;
				name = std::filesystem::relative(entry->path(), "models", status).generic_string();
			}
			catch (std::system_error const &)
			{
				continue;
			}
			if (name.size() < extension.size())
				continue;
			name.erase(name.size() - extension.size());
			tool.models.push_back(name);
		}
	}
	// the templates come from the include bank, which looks through the scenery directory in the background
	if (EditorIncludes.scanned() && tool.revision != EditorIncludes.revision())
	{
		tool.revision = EditorIncludes.revision();
		std::erase_if(tool.models, [](std::string_view const Model) { return Model.ends_with(".inc"); });
		for (auto const &entry : EditorIncludes.entries())
			tool.models.push_back(entry.file);
		changed = true;
	}
	if (false == changed)
		return;
	std::ranges::sort(tool.models);
	tool.models.erase(std::ranges::unique(tool.models).begin(), tool.models.end());
}

void editor_mode::sweep_curve()
{
	auto &tool{m_sweep};
	auto *track{selected_track()};
	// the last step, not their number: a full history drops one for each it takes
	auto const step{static_cast<std::size_t>(history_state().first)};
	if (track == tool.curve_for && tool.curve_history == step)
		return;
	tool.curve_for = track;
	tool.curve_history = step;
	tool.curve.clear();
	tool.curve_pieces.clear();
	if (track != nullptr && false == track->m_paths.empty() && editor_track::is_supported(*track))
	{
		tool.curve.push_back(track->m_paths.front());
		tool.curve_pieces.push_back({track, 0, true});
	}
	sweep_outline();
}

void editor_mode::sweep_outline()
{
	auto &tool{m_sweep};
	tool.outline.clear();
	tool.stations.clear();
	tool.curve_length = 0.0;
	for (auto const &piece : tool.curve)
	{
		bezier const curve{piece};
		auto const count{std::clamp(static_cast<int>(curve.plan_length() / kSweepOutlineStep), 2, 2000)};
		for (int k = tool.outline.empty() ? 0 : 1; k <= count; ++k)
		{
			auto const point{curve.point(static_cast<double>(k) / count)};
			if (false == tool.outline.empty())
				tool.curve_length += plan_distance(tool.outline.back(), point);
			tool.outline.push_back(point);
			tool.stations.push_back(tool.curve_length);
		}
	}
}

bool editor_mode::sweep_extend(bool const Atend, glm::dvec3 const &Cursor)
{
	auto &tool{m_sweep};
	if (tool.curve_pieces.empty() || tool.curve_length > kSweepRouteReach)
		return false;
	auto const &edge{Atend ? tool.curve_pieces.back() : tool.curve_pieces.front()};
	auto const &edgepiece{Atend ? tool.curve.back() : tool.curve.front()};
	auto const point{Atend ? edgepiece.points[segment_data::point::end] : edgepiece.points[segment_data::point::start]};
	std::optional<sweep_tool::piece> best;
	segment_data bestpiece;
	auto bestdistance{std::numeric_limits<double>::max()};
	for (auto const &[other, end] : editor_track::connected_points(*edge.track, point))
	{
		if (other == nullptr || other->m_editorremoved || other->eType == tt_Table || false == editor_track::is_supported(*other) || end.path >= static_cast<int>(other->m_paths.size()))
			continue;
		if (std::ranges::any_of(tool.curve_pieces, [&](sweep_tool::piece const &Piece) { return Piece.track == other && Piece.path == end.path; }))
			continue;
		auto const startshere{end.kind == editor_track::point_kind::start};
		auto const forward{Atend ? startshere : false == startshere};
		auto const piece{forward ? other->m_paths[end.path] : reversed(other->m_paths[end.path])};
		bezier const curve{piece};
		auto distance{std::numeric_limits<double>::max()};
		for (int k = 0; k <= 32; ++k)
			distance = std::min(distance, plan_distance(curve.point(k / 32.0), Cursor));
		if (distance < bestdistance)
		{
			bestdistance = distance;
			best = sweep_tool::piece{other, end.path, forward};
			bestpiece = piece;
		}
	}
	if (false == best.has_value())
		return false;
	if (Atend)
	{
		tool.curve_pieces.push_back(*best);
		tool.curve.push_back(bestpiece);
		sweep_outline();
	}
	else
	{
		auto const before{tool.curve_length};
		tool.curve_pieces.insert(tool.curve_pieces.begin(), *best);
		tool.curve.insert(tool.curve.begin(), bestpiece);
		sweep_outline();
		tool.anchor += tool.curve_length - before;
	}
	return true;
}

double editor_mode::sweep_station(glm::dvec3 const &Point, double &Lateral) const
{
	auto const &tool{m_sweep};
	double best{std::numeric_limits<double>::max()};
	double station{0.0};
	Lateral = 0.0;
	auto const point{plan_of(Point)};
	for (std::size_t i = 1; i < tool.outline.size(); ++i)
	{
		auto const a{plan_of(tool.outline[i - 1])};
		auto const ab{plan_of(tool.outline[i]) - a};
		auto const length2{glm::dot(ab, ab)};
		if (length2 < 1e-12)
			continue;
		auto const t{std::clamp(glm::dot(point - a, ab) / length2, 0.0, 1.0)};
		auto const distance{glm::length(point - (a + ab * t))};
		if (distance < best)
		{
			best = distance;
			station = tool.stations[i - 1] + (tool.stations[i] - tool.stations[i - 1]) * t;
			Lateral = geometry::cross(glm::normalize(ab), point - a) >= 0.0 ? distance : -distance;
		}
	}
	return station;
}

void editor_mode::sweep_measure()
{
	auto &tool{m_sweep};
	std::string const model{tool.model.data()};
	if (model == tool.measured)
		return;
	tool.measured = model;
	if (tool.edited == nullptr || tool.edited->definition().model != model)
	{
		if (platform_model(model))
			platform_edge(tool.settings, model, 0.0);
		else
		{
			tool.settings.platform = false;
			tool.settings.widen = false;
		}
	}
	tool.model_length = 0.0;
	if (model.empty())
		return;
	scene::node_data data;
	sweep_node probe{data};
	auto state{sweep_definition()};
	state.pieces.clear();
	state.along_x = false;
	probe.define(state);
	auto const alongz{probe.model_length()};
	state.along_x = true;
	probe.define(state);
	auto const alongx{probe.model_length()};
	tool.settings.along_x = tool.axis == 2 || (tool.axis == 0 && alongx > alongz);
	tool.model_length = tool.settings.along_x ? alongx : alongz;
}

sweep_node::state editor_mode::sweep_definition() const
{
	auto const &tool{m_sweep};
	auto state{tool.settings};
	state.model = tool.model.data();
	state.skin = tool.skin[0] != '\0' ? tool.skin.data() : "none";
	state.pieces = tool.curve;
	state.height = tool.settings.height + kRailTop;
	if (tool.length_mode == 0 && tool.model_length > 0.0)
		state.to = state.from + tool.model_length;
	else if (tool.length_mode == 1)
		state.to = state.from + std::max(0.5, tool.length);
	state.parameters.clear();
	for (auto const &value : tool.parameters)
		state.parameters.emplace_back(value[0] != '\0' ? value.data() : "none");
	return state;
}

void editor_mode::sweep_create()
{
	auto &tool{m_sweep};
	sweep_curve();
	if (tool.curve.empty() || tool.model[0] == '\0')
		return;
	for (auto wanted{sweep_definition().to}; wanted > tool.curve_length && tool.outline.size() > 1;)
	{
		auto const end{tool.outline.back()};
		auto const ahead{end + flat(end - tool.outline[tool.outline.size() - 2]) * (wanted - tool.curve_length)};
		if (false == sweep_extend(true, ahead))
			break;
	}
	static int counter{0};
	scene::node_data data;
	data.type = "sweep";
	data.range_max = -1.0;
	data.layer = scene::Layers.active();
	do
	{
		data.name = std::format("sweep_{}", ++counter);
	} while (simulation::Sweeps.find(data.name) != nullptr);
	auto made{std::make_unique<sweep_node>(data)};
	made->define(sweep_definition());
	made->mark_dirty();
	auto *sweep{made.release()};
	simulation::Sweeps.insert(sweep);
	scene::Layers.count(sweep->layer(), scene::layer_item::model);
	sweep->show();
	// the pieces are the paths of the line, so the model follows them when they change
	for (auto const &piece : tool.curve_pieces)
		if (piece.track != nullptr && false == piece.track->m_editorremoved)
			sweeps_captured(*piece.track);
	EditorSnapshot snap;
	snap.action = EditorSnapshot::Action::Other;
	snap.node_name = sweep->name();
	snap.sweeps_toggled.push_back(sweep);
	trim_history();
	m_history.push_back(std::move(snap));
	g_redo.clear();
	tool.edited = sweep;
	m_bend.edited = sweep;
	tool.status = format(STR_C("%s laid along %.1f m, Ctrl+Z takes it back"), tool.model.data(), sweep->end() - sweep->start());
	if (scene::Layers.active() == null_handle)
		tool.status += "\n" + std::string{STR_C("The scenery isn't opened for editing, it won't be saved")};
	WriteLog("Editor: " + tool.status, logtype::generic);
}

void editor_mode::sweep_delete(sweep_node &Sweep)
{
	Sweep.m_editorremoved = true;
	Sweep.hide();
	Sweep.mark_dirty();
	EditorSnapshot snap;
	snap.action = EditorSnapshot::Action::Other;
	snap.node_name = Sweep.name();
	snap.sweeps_toggled.push_back(&Sweep);
	trim_history();
	m_history.push_back(std::move(snap));
	g_redo.clear();
	if (m_sweep.edited == &Sweep)
		m_sweep.edited = nullptr;
}

void editor_mode::restore_sweeps(EditorSnapshot &Snapshot)
{
	for (auto &[sweep, definition] : Snapshot.sweeps)
	{
		auto current{sweep->definition()};
		sweep->define(definition);
		sweep->mark_dirty();
		// a line lengthened or laid along another track: its pieces counted anew, so the links keep to them
		auto const repieced{false == same_pieces(current.pieces, definition.pieces)};
		definition = std::move(current);
		if (repieced)
			sweep_relink(*sweep);
	}
	for (auto *sweep : Snapshot.sweeps_toggled)
	{
		sweep->m_editorremoved = false == sweep->m_editorremoved;
		if (sweep->m_editorremoved)
			sweep->hide();
		else
			sweep->show();
		sweep->mark_dirty();
		if (m_sweep.edited == sweep && sweep->m_editorremoved)
			m_sweep.edited = nullptr;
	}
}

namespace
{

// whether one of the pieces of the line runs within kSweepNear of one of the points, looked at in eight steps along each piece
bool pieces_near(std::vector<segment_data> const &Pieces, std::vector<glm::dvec3> const &Points)
{
	for (auto const &piece : Pieces)
	{
		bezier const curve{piece};
		for (int k = 0; k <= 8; ++k)
		{
			auto const point{curve.point(k / 8.0)};
			if (std::ranges::any_of(Points, [&point](glm::dvec3 const &Other) { return plan_distance(point, Other) < kSweepNear; }))
				return true;
		}
	}
	return false;
}

} // namespace

std::vector<sweep_node *> editor_mode::sweeps_near(TTrack const &Track) const
{
	std::vector<sweep_node *> result;
	std::vector<glm::dvec3> points;
	for (auto const &path : Track.m_paths)
	{
		bezier const curve{path};
		for (int k = 0; k <= 8; ++k)
			points.push_back(curve.point(k / 8.0));
	}
	for (auto *sweep : simulation::Sweeps.sequence())
	{
		if (sweep == nullptr || sweep->m_editorremoved)
			continue;
		if (pieces_near(sweep->definition().pieces, points))
			result.push_back(sweep);
	}
	return result;
}

bool editor_mode::sweep_press()
{
	return sweep_press_at(Global.pCamera.Pos + GfxRenderer->Mouse_Position(), false);
}

bool editor_mode::sweep_press_at(glm::dvec3 const &Point, bool const Anywhere)
{
	auto &tool{m_sweep};
	sweep_curve();
	if (false == tool.open || tool.outline.size() < 2 || tool.model[0] == '\0')
		return false;
	sweep_measure();
	if (tool.model_length <= 0.0)
		return false;
	if (auto *track{selected_track()}; track != nullptr && track->eType == tt_Switch && track->m_paths.size() > 1 && tool.curve_pieces.size() == 1)
	{
		auto const nearest{nearestPath(track, Point)};
		tool.curve = {track->m_paths[nearest]};
		tool.curve_pieces = {{track, nearest, true}};
		sweep_outline();
	}
	double lateral;
	auto const station{sweep_station(Point, lateral)};
	// a press away from the track is left to the selection of the tracks
	if (false == Anywhere && std::abs(lateral) > kSweepGrab)
		return false;
	// the press tells the side, the distance from the track is the one set
	auto const distance{std::abs(tool.settings.lateral) > 1e-6 ? std::abs(tool.settings.lateral) : std::round(std::abs(lateral) / 0.05) * 0.05};
	tool.settings.lateral = lateral >= 0.0 ? distance : -distance;
	if (tool.settings.side_anchor == 0)
		tool.settings.side_anchor = 1;
	tool.anchor = std::round(station * 10.0) / 10.0;
	tool.settings.to = tool.anchor;
	tool.settings.from = tool.settings.to;
	tool.dragging = true;
	return true;
}

void editor_mode::sweep_drag_at(glm::dvec3 const &Point)
{
	auto &tool{m_sweep};
	if (false == tool.dragging)
		return;
	double lateral;
	for (int i = 0; i < 4; ++i)
	{
		auto const raw{sweep_station(Point, lateral)};
		if (raw >= tool.curve_length - 0.5 && sweep_extend(true, Point))
			continue;
		if (raw <= 0.5 && sweep_extend(false, Point))
			continue;
		break;
	}
	auto const station{std::round(sweep_station(Point, lateral) * 10.0) / 10.0};
	tool.settings.from = std::min(tool.anchor, station);
	tool.settings.to = std::max(tool.anchor, station);
}

void editor_mode::sweep_release()
{
	auto &tool{m_sweep};
	if (false == tool.dragging)
		return;
	tool.dragging = false;
	// a click lays one copy as long as the original from the place clicked, a drag the stretch dragged over
	if (tool.settings.to - tool.settings.from < 1.0)
	{
		tool.length_mode = 0;
		tool.settings.from = tool.anchor;
	}
	else
	{
		tool.length_mode = 1;
		tool.length = tool.settings.to - tool.settings.from;
	}
	if (tool.edited == nullptr)
	{
		sweep_create();
		return;
	}
	// the model being edited is laid again along the line, over the stretch marked
	auto state{sweep_definition()};
	EditorSnapshot snap;
	snap.action = EditorSnapshot::Action::Other;
	snap.node_name = tool.edited->name();
	snap.sweeps.emplace_back(tool.edited, tool.edited->definition());
	trim_history();
	m_history.push_back(std::move(snap));
	g_redo.clear();
	tool.edited->define(state);
	tool.edited->mark_dirty();
	if (auto const *track{selected_track()})
		sweeps_captured(*track);
	tool.status = format(STR_C("%s laid along %.1f m, Ctrl+Z takes it back"), tool.model.data(), tool.edited->end() - tool.edited->start());
}

void editor_mode::sweeps_captured(TTrack const &Track)
{
	for (auto *sweep : simulation::Sweeps.sequence())
	{
		if (sweep == nullptr || sweep->m_editorremoved)
			continue;
		for (auto const &lying : piecesOnTrack(sweep->definition().pieces, Track))
			if (std::ranges::none_of(m_sweep_links, [&](sweep_link const &Link) { return Link.sweep == sweep && Link.piece == lying.piece; }))
				m_sweep_links.emplace_back(sweep, lying.piece, const_cast<TTrack *>(&Track), lying.path, lying.reversed);
	}
}

void editor_mode::sweep_relink(sweep_node const &Sweep)
{
	m_sweep_links.erase(std::ranges::remove_if(m_sweep_links, [&](sweep_link const &Link) { return Link.sweep == &Sweep; }).begin(), m_sweep_links.end());
	if (Sweep.m_editorremoved)
		return;
	for (auto const &lying : piecesOnPaths(Sweep.definition().pieces))
		m_sweep_links.emplace_back(const_cast<sweep_node *>(&Sweep), lying.piece, lying.track, lying.path, lying.reversed);
}

void editor_mode::sweeps_committed(std::vector<TTrack *> const &Tracks)
{
	std::vector<sweep_node *> changed;
	std::vector<std::pair<sweep_node *, sweep_node::state>> states;
	for (auto const &link : m_sweep_links)
	{
		if (link.track == nullptr || link.track->m_editorremoved || link.sweep->m_editorremoved || std::ranges::find(Tracks, link.track) == Tracks.end() ||
		    link.path >= static_cast<int>(link.track->m_paths.size()))
			continue;
		auto entry{std::ranges::find_if(states, [&](auto const &State) { return State.first == link.sweep; })};
		if (entry == states.end())
		{
			states.emplace_back(link.sweep, link.sweep->definition());
			entry = std::prev(states.end());
		}
		if (link.piece >= entry->second.pieces.size())
			continue;
		auto const &path{link.track->m_paths[link.path]};
		entry->second.pieces[link.piece] = link.reversed ? reversed(path) : path;
	}
	for (auto const &[sweep, definition] : states)
	{
		if (definition == sweep->definition())
			continue;
		sweep->define(definition);
		sweep->mark_dirty();
	}
	for (auto const &[changedsweep, definition] : states)
	{
		auto *sweep{changedsweep};
		if (false == sweep->bridge())
			continue;
		sweep->mark_dirty();
		m_sweep_links.erase(std::ranges::remove_if(m_sweep_links, [&](sweep_link const &Link) { return Link.sweep == sweep; }).begin(), m_sweep_links.end());
		for (auto const &lying : piecesOnPaths(sweep->definition().pieces))
			m_sweep_links.emplace_back(sweep, lying.piece, lying.track, lying.path, lying.reversed);
	}
}

void editor_mode::sweeps_split(TTrack const &Original, TTrack &Created)
{
	if (Created.m_paths.empty())
		return;
	std::vector<sweep_link> added;
	for (auto &link : m_sweep_links)
	{
		if (link.track != &Original || link.path != 0)
			continue;
		auto state{link.sweep->definition()};
		if (link.piece >= state.pieces.size())
			continue;
		// the second part goes after the first one along the curve, or ahead of it on a curve laid against the path
		auto const at{link.piece + (link.reversed ? 0 : 1)};
		state.pieces.insert(state.pieces.begin() + at, link.reversed ? reversed(Created.m_paths.front()) : Created.m_paths.front());
		for (auto &other : m_sweep_links)
			if (other.sweep == link.sweep && other.piece >= at && &other != &link)
				++other.piece;
		if (link.reversed)
			++link.piece;
		added.emplace_back(link.sweep, at, &Created, 0, link.reversed);
		link.sweep->define(state);
	}
	m_sweep_links.insert(m_sweep_links.end(), added.begin(), added.end());
}

namespace
{

// what the names of the textures in the scenery have in the place of the parameter of a template. Word: the name in the template,
// Open and Close: the brackets of the parameter in it
std::set<std::string, std::less<>> texture_variants(std::string_view const Word, std::size_t const Open, std::size_t const Close)
{
	auto const prefix{ToLower(std::string{Word.substr(0, Open)})};
	std::string suffix{Word.substr(Close + 1)};
	suffix = suffix.substr(0, suffix.find(':'));
	auto const slash{prefix.rfind('/')};
	auto const folder{std::string{"textures/"} + prefix.substr(0, slash)};
	auto const start{prefix.substr(slash + 1)};
	std::set<std::string, std::less<>> variants;
	std::error_code innerError;
	for (std::filesystem::directory_iterator entry{folder, innerError}, end; entry != end; entry.increment(innerError))
	{
		std::string stem;
		try
		{
			stem = ToLower(entry->path().stem().string());
		}
		catch (std::system_error const &)
		{
			continue;
		}
		if (stem.size() > start.size() + suffix.size() && stem.compare(0, start.size(), start) == 0 && (suffix.empty() || stem.compare(stem.size() - suffix.size(), suffix.size(), ToLower(suffix)) == 0))
			variants.insert(stem.substr(start.size(), stem.size() - start.size() - suffix.size()));
	}
	return variants;
}

// what a parameter of a template is filled in with at first
std::string parameter_filling(bool const Placement, std::string const &Value, std::vector<std::string> const &Choices)
{
	if (Placement)
		return "0";
	if (false == Value.empty())
		return Value;
	return Choices.empty() ? std::string{"none"} : Choices.front();
}

std::string parameter_name(int const Id, include_parameter const &Parameter)
{
	if (false == Parameter.label.empty())
		return Parameter.label;
	return Parameter.role != "free" ? std::format("p{} ({})", Id, Parameter.role) : std::format("p{}", Id);
}

}

// the models which have the text looked for in their names
void editor_mode::render_sweep_models()
{
	auto &tool{m_sweep};
	std::string const text{ToLower(tool.search.data())};
	if (false == text.empty())
	{
		ImGui::BeginChild("##sweepmodels", ImVec2(0.0f, ImGui::GetTextLineHeightWithSpacing() * 7.0f + 6.0f), true);
		std::size_t listed{0};
		for (auto const &model : tool.models)
		{
			if (ToLower(model).find(text) == std::string::npos)
				continue;
			if (++listed > kSweepModelList)
				break;
			if (ImGui::Selectable(model.c_str(), model == tool.model.data()))
				*std::format_to_n(tool.model.data(), tool.model.size() - 1, "{}", model).out = '\0';
			item_tooltip("Click: this model is laid along the track");
		}
		ImGui::EndChild();
	}
}

// a parameter which makes a part of the name of a texture gets the variants of that texture to choose from
void editor_mode::sweep_template_variants(std::string const &Model, int const Count)
{
	auto &tool{m_sweep};
	std::ifstream file(Global.asCurrentSceneryPath + Model);
	std::stringstream content;
	content << file.rdbuf();
	std::string word;
	while (content >> word)
	{
		auto const open{word.find("(p")};
		auto const close{open != std::string::npos ? word.find(')', open) : std::string::npos};
		if (close == std::string::npos || word.find('/') == std::string::npos || word.find('/') > open)
			continue;
		auto const id{std::atoi(word.substr(open + 2, close - open - 2).c_str())};
		if (id < 1 || id > Count || false == tool.parameter_choices[id - 1].empty())
			continue;
		auto const variants{texture_variants(word, open, close)};
		tool.parameter_choices[id - 1].assign(variants.begin(), variants.end());
	}
}

// takes the parameters of the template which is going to be laid along the track
void editor_mode::sweep_template_load(std::string const &Model)
{
	auto &tool{m_sweep};
	tool.parameters_for = Model;
	include_info info;
	std::string error;
	editor_includes::load(Model, info, error);
	editor_includes::suggest(Model, info);
	auto const count{editor_includes::parameter_count(Model)};
	tool.parameters.assign(static_cast<std::size_t>(count), {});
	tool.parameter_labels.assign(static_cast<std::size_t>(count), {});
	tool.parameter_placement.assign(static_cast<std::size_t>(count), false);
	tool.parameter_choices.assign(static_cast<std::size_t>(count), {});
	sweep_template_variants(Model, count);
	for (int id = 1; id <= count; ++id)
	{
		auto const &parameter{info.parameter(id)};
		auto const placement{parameter.role.rfind("pos.", 0) == 0 || parameter.role.rfind("rot.", 0) == 0};
		auto const &choices{tool.parameter_choices[id - 1]};
		auto const value{parameter_filling(placement, parameter.value, choices)};
		*std::format_to_n(tool.parameters[id - 1].data(), static_cast<std::ptrdiff_t>(tool.parameters[id - 1].size()) - 1, "{}", value).out = '\0';
		tool.parameter_labels[id - 1] = parameter_name(id, parameter);
		tool.parameter_placement[id - 1] = placement;
	}
	tool.measured.clear();
}

void editor_mode::render_sweep_parameter(std::size_t const Index)
{
	auto &tool{m_sweep};
	ImGui::PushID(static_cast<int>(Index));
	auto const label{Index < tool.parameter_labels.size() ? tool.parameter_labels[Index] : std::format("p{}", Index + 1)};
	field_row(label.c_str(), false);
	auto const *choices{Index < tool.parameter_choices.size() && false == tool.parameter_choices[Index].empty() ? &tool.parameter_choices[Index] : nullptr};
	if (choices != nullptr && ImGui::BeginCombo("##parameter", tool.parameters[Index].data()))
	{
		for (auto const &choice : *choices)
			if (ImGui::Selectable(choice.c_str(), choice == tool.parameters[Index].data()))
			{
				*std::format_to_n(tool.parameters[Index].data(), static_cast<std::ptrdiff_t>(tool.parameters[Index].size()) - 1, "{}", choice).out = '\0';
				tool.measured.clear();
			}
		ImGui::EndCombo();
	}
	if (choices != nullptr)
		item_tooltip("The value of this parameter of the template, one of those the template lists for it");
	else
	{
		ImGui::InputText("##parameter", tool.parameters[Index].data(), tool.parameters[Index].size());
		item_tooltip("The value of this parameter of the template, put in its place in the include; leaving the field applies it");
		if (ImGui::IsItemDeactivatedAfterEdit())
			tool.measured.clear();
	}
	ImGui::PopID();
}

void editor_mode::render_sweep_parameters()
{
	auto const &tool{m_sweep};
	if (tool.parameters.empty() || false == ImGui::TreeNodeEx(STR_C("Parameters of the template"), ImGuiTreeNodeFlags_DefaultOpen))
		return;
	auto const table{begin_fields("##sweepparameters", 0.45f)};
	for (std::size_t i = 0; table && i < tool.parameters.size(); ++i)
		render_sweep_parameter(i);
	if (table)
		ImGui::EndTable();
	ImGui::PushTextWrapPos(0.0f);
	ImGui::TextDisabled("%s", STR_C("The location and the rotation are zeros, the template is laid out along the track"));
	ImGui::PopTextWrapPos();
	ImGui::TreePop();
}

// the heights a platform is set to with a click
void editor_mode::render_sweep_platform()
{
	auto const &tool{m_sweep};
	auto &settings{m_sweep.settings};
	if (false == platform_model(tool.model.data()) && false == settings.platform)
		return;
	ImGui::AlignTextToFramePadding();
	ImGui::TextDisabled("%s", STR_C("Platform height:"));
	ImGui::PushStyleVar(ImGuiStyleVar_FrameRounding, ImGui::GetFrameHeight() * 0.5f);
	for (auto const height : {0.55, 0.76, 0.96})
	{
		ImGui::SameLine();
		if (ImGui::Button(format("%.2f m##platform", height).c_str()))
		{
			platform_edge(settings, tool.model.data(), 0.0);
			settings.height = height;
			settings.face = true;
		}
		if (ImGui::IsItemHovered())
			ImGui::SetTooltip(STR_C("The edge of the platform %.3f m from the axis of the track, its top this high over the rail top"), EditorSettings.platform_edge());
	}
	ImGui::PopStyleVar();
	if (platform_distance() && settings.platform)
		settings.lateral = std::copysign(EditorSettings.platform_edge(), settings.lateral == 0.0 ? 1.0 : settings.lateral);
}

void editor_mode::render_sweep_lay()
{
	auto const &tool{m_sweep};
	auto const &settings{tool.settings};
	if (tool.curve.empty() || tool.model_length <= 0.0)
		return;
	ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.18f, 0.42f, 0.24f, 1.0f));
	ImGui::PushStyleColor(ImGuiCol_ButtonHovered, ImVec4(0.22f, 0.52f, 0.30f, 1.0f));
	if (ImGui::Button(STR_C("Lay it along the selected path"), ImVec2(-FLT_MIN, ImGui::GetFrameHeight() * 1.4f)))
		sweep_create();
	ImGui::PopStyleColor(2);
	if (ImGui::IsItemHovered())
		ImGui::SetTooltip(STR_C("%.2f m %s of the axis, %.2f m over the rail top"), std::abs(settings.lateral), settings.lateral >= 0.0 ? STR_C("on the right") : STR_C("on the left"), settings.height);
}

// the texture, the place of the model by the track and its axis
void editor_mode::render_sweep_place()
{
	auto &tool{m_sweep};
	auto &settings{tool.settings};
	if (false == begin_fields("##sweepplace", 0.4f))
		return;
	field_row("Texture (skin)");
	ImGui::InputText("##sweepskin", tool.skin.data(), tool.skin.size(), ImGuiInputTextFlags_EnterReturnsTrue);
	item_tooltip("The texture put on the model instead of its own; empty or none: its own texture. Enter or leaving the field applies it");
	auto const split = [] { return std::floor((ImGui::GetContentRegionAvail().x - ImGui::GetStyle().ItemSpacing.x) * 0.4f); };
	field_row("Sideways (m, + right)");
	ImGui::SetNextItemWidth(split());
	ImGui::InputDouble("##sweeplateral", &settings.lateral, 0.0, 0.0, "%.3f");
	item_tooltip("How far from the axis of the track the model stands, in metres: + to the right, - to the left");
	ImGui::SameLine();
	ImGui::SetNextItemWidth(-FLT_MIN);
	std::array sides{STR_C("model origin"), STR_C("side facing the track"), STR_C("far side"), STR_C("middle")};
	ImGui::Combo("##sweepsideanchor", &settings.side_anchor, sides.data(), static_cast<int>(sides.size()));
	item_tooltip("The point of the model the sideways distance is measured to");
	field_row("Up (m, from the rail top)");
	ImGui::SetNextItemWidth(split());
	ImGui::InputDouble("##sweepheight", &settings.height, 0.0, 0.0, "%.3f");
	item_tooltip("How high over the top of the rails the model stands, in metres");
	ImGui::SameLine();
	ImGui::SetNextItemWidth(-FLT_MIN);
	std::array heights{STR_C("model origin"), STR_C("bottom"), STR_C("top"), STR_C("top of the edge by the track")};
	ImGui::Combo("##sweepheightanchor", &settings.height_anchor, heights.data(), static_cast<int>(heights.size()));
	item_tooltip("The point of the model the height is measured to");
	if (settings.bend)
	{
		field_row("Copy length (m, 0: the model's)");
		ImGui::InputDouble("##sweepcopy", &settings.step, 0.0, 0.0, "%.2f");
		item_tooltip("Each bent copy takes about this many metres of the track, in m; 0: the length of the model. The copies fill the stretch whole, each squeezed or stretched a little");
		settings.step = std::max(0.0, settings.step);
	}
	field_row("Axis of the model along the track");
	if (segmented("sweepaxis", tool.axis,
	              {{0, "auto", "The longer of the axes x and z of the model runs along the track"},
	               {1, "z", "The z axis of the model runs along the track"},
	               {2, "x", "The x axis of the model runs along the track"}}))
		tool.measured.clear();
	ImGui::EndTable();
}

void editor_mode::render_sweep_flags()
{
	auto const &tool{m_sweep};
	auto &settings{m_sweep.settings};
	auto const platform{settings.platform};
	toggle_chips("sweepflags", {{STR_C("Edge to the track"), &settings.face, "The model is turned so its -x side faces the track, the way the platforms and the walls of the scenery are made"},
	                            {STR_C("Turned around"), &settings.flip, "The model turned end for end: its front faces the other way along the track"},
	                            {STR_C("Mirrored"), &settings.mirror, "The model mirrored across the track: its left and right sides swapped"},
	                            {STR_C("Leans with the cant"), &settings.tilt, "The model leans with the cant of the track in the curves; off, it stays upright"},
	                            {STR_C("Gauge widening in the curves"), &settings.widen,
	                             "The offset grows by the widening of the gauge below the platforms: 3.75/R in the curves of R >= 250 m,\n"
	                             "more in the sharper ones, and on the inner side of a canted curve by the cant times the height of the edge / 1.5;\n"
	                             "it begins 20 m (inner side) and 26 m (outer side) ahead of the curve, as in the gauge check"},
	                            {STR_C("Platform"), &settings.platform,
	                             "Puts the edge facing the track at the distance chosen from its axis, set back by the widening of the gauge in the curves.\n"
	                             "Stands on the plane of the rail heads carried on to its edge: lower on the inner side of a canted curve,\n"
	                             "higher on the outer one; on the inner side also set back by the cant times the height of the edge / 1.5"}});
	if (settings.platform && false == platform)
		platform_edge(settings, tool.model.data(), 0.0);
}

// how much of the track is taken
void editor_mode::render_sweep_stretch()
{
	auto &tool{m_sweep};
	auto &settings{tool.settings};
	ImGui::TextDisabled("%s", STR_C("Length"));
	segmented("sweeplength", tool.length_mode,
	          {{0, STR_C("as the original"), "One length of the model, from the point given in From"},
	           {1, STR_C("given"), "The length given below, in metres, from the point given in From"},
	           {2, STR_C("the whole stretch"), "From the point given in From to the one given in To, or to the end of the path"}});
	if (begin_fields("##sweepstretch", 0.4f))
	{
		field_row("From (m)");
		ImGui::InputDouble("##sweepfrom", &settings.from, 0.0, 0.0, "%.1f");
		item_tooltip("Where the model begins, in metres from the start of the selected path");
		if (tool.length_mode == 1)
		{
			field_row("Length (m)");
			ImGui::InputDouble("##sweeplength", &tool.length, 0.0, 0.0, "%.1f");
			item_tooltip("How many metres of the track the model takes");
		}
		else if (tool.length_mode == 2)
		{
			field_row("To (m, -1: the end)");
			ImGui::InputDouble("##sweepto", &settings.to, 0.0, 0.0, "%.1f");
			item_tooltip("Where the model ends, in metres from the start of the selected path; -1: at the end of the path");
		}
		ImGui::EndTable();
	}
	settings.from = std::max(0.0, settings.from);
}

void editor_mode::render_sweep_copies() const
{
	auto const &tool{m_sweep};
	auto const &settings{tool.settings};
	if (tool.model_length <= 0.0)
		return;
	auto const state{sweep_definition()};
	auto const end{state.to < 0.0 ? tool.curve_length : std::min(state.to, tool.curve_length)};
	auto const stretch{std::max(0.0, end - state.from)};
	auto const own{settings.step > 0.01 ? settings.step : tool.model_length};
	auto const copies{settings.bend ? std::max(1, static_cast<int>(std::round(stretch / own))) : static_cast<int>(std::floor(stretch / own + 1e-6)) + 1};
	if (settings.bend)
		ImGui::TextDisabled(STR_C("%.1f m: %d copies of %.2f m (the original %.2f m)"), stretch, copies, stretch / copies, tool.model_length);
	else
		ImGui::TextDisabled(STR_C("%.1f m: %d copies every %.2f m"), stretch, copies, own);
}

void editor_mode::render_sweep_ui()
{
	auto &tool{m_sweep};
	sweep_curve();
	sweep_scan_models();
	ImGui::PushTextWrapPos(0.0f);
	ImGui::TextDisabled("%s", STR_C("A model bent to follow the track, or repeated along it: platforms, walls, fences, barriers, lamps"));
	ImGui::PopTextWrapPos();

	ImGui::SetNextItemWidth(-1.0f);
	ImGui::InputTextWithHint("##sweepmodel", STR_C("model, e.g. peronowe/1k96w200m"), tool.model.data(), tool.model.size());
	item_tooltip("The model to lay along the track: its path in the models folder without the extension, or a scenery template (.inc)");
	ImGui::SetNextItemWidth(-1.0f);
	ImGui::InputTextWithHint("##sweepsearch", STR_C("search the models"), tool.search.data(), tool.search.size());
	item_tooltip("A part of the name of a model: the models which have it are listed below, a click on one takes it");
	render_sweep_models();
	// a template takes its parameters, the ones which place it are zeros: it's laid out in its own space
	std::string const model{tool.model.data()};
	if (bool const istemplate{model.size() > 4 && ToLower(model.substr(model.size() - 4)) == ".inc"}; istemplate && model != tool.parameters_for)
		sweep_template_load(model);
	else if (false == istemplate && false == tool.parameters.empty())
	{
		tool.parameters.clear();
		tool.parameters_for.clear();
	}
	render_sweep_parameters();
	sweep_measure();
	if (tool.model_length > 0.0)
		ImGui::TextDisabled(STR_C("The model is %.2f m long along the track"), tool.model_length);
	else if (tool.model[0] != '\0')
		ImGui::TextColored(ui_style::Ink(ImVec4(1.0f, 0.5f, 0.3f, 1.0f)), "%s", STR_C("The model has no triangles to lay, or it can't be loaded"));

	auto &settings{tool.settings};
	int mode{settings.bend ? 0 : 1};
	segmented("sweepmode", mode, {{0, STR_C("Bent along the track"), "One model stretched and bent along the curve of the track"}, {1, STR_C("Repeated"), "Copies of the model one after another, each one straight"}});
	settings.bend = mode == 0;
	if (false == settings.bend && begin_fields("##sweepstep", 0.45f))
	{
		field_row("every (m, 0: its length)");
		ImGui::InputDouble("##sweepevery", &settings.step, 0.1, 1.0, "%.2f");
		item_tooltip("The distance from one copy to the next along the track, in metres; 0 puts them end to end");
		settings.step = std::max(0.0, settings.step);
		ImGui::EndTable();
	}
	render_sweep_platform();
	render_sweep_lay();

	auto const more{ImGui::CollapsingHeader(STR_C("More settings"))};
	item_tooltip("The texture, the place of the model by the track, its axis, the turn and the stretch of the track it takes");
	if (more)
	{
		render_sweep_place();
		render_sweep_flags();
		render_sweep_stretch();
		render_sweep_copies();
	}
	if (false == tool.status.empty())
		ImGui::TextWrapped("%s", tool.status.c_str());
}

void editor_mode::draw_sweep_overlay() const
{
	auto const &tool{m_sweep};
	if (false == tool.open || tool.outline.size() < 2)
		return;
	screen_projection const projection;
	auto *drawlist{ImGui::GetBackgroundDrawList(ImGui::GetMainViewport())};
	auto const &settings{tool.settings};
	auto const from{std::max(0.0, settings.from)};
	auto const to{settings.to < 0.0 ? tool.curve_length : std::min(settings.to, tool.curve_length)};
	glm::dvec3 previous{0.0};
	bool started{false};
	for (std::size_t i = 1; i < tool.outline.size(); ++i)
	{
		if (tool.stations[i] < from || tool.stations[i - 1] > to)
			continue;
		auto const direction{plan_of(tool.outline[i] - tool.outline[i - 1])};
		if (glm::length(direction) < 1e-9)
			continue;
		auto const unit{glm::normalize(direction)};
		glm::dvec3 const left{-unit.y, 0.0, unit.x};
		auto const point{tool.outline[i] + left * settings.lateral + glm::dvec3{0.0, settings.height + kRailTop, 0.0}};
		if (started)
			projection.line(drawlist, previous, point, IM_COL32(255, 160, 40, 230), 3.0f);
		else
		{
			ImVec2 screen;
			if (projection.project(point, screen))
				drawlist->AddCircleFilled(screen, 5.0f, IM_COL32(255, 160, 40, 230));
		}
		previous = point;
		started = true;
	}
	ImVec2 screen;
	if (started && projection.project(previous, screen))
		drawlist->AddCircle(screen, 6.0f, IM_COL32(255, 160, 40, 230), 12, 2.0f);
}

namespace
{

double const kBendReach{60.0};
double const kBendMargin{1.0};

glm::dmat3 axes_matrix(sweep_node const &Sweep)
{
	return glm::dmat3(Sweep.axes({1.0, 0.0, 0.0}), Sweep.axes({0.0, 1.0, 0.0}), Sweep.axes({0.0, 0.0, 1.0}));
}

double along_anchor(sweep_node const &Sweep, int const Anchor, glm::dvec3 const &Low, glm::dvec3 const &High, glm::dvec3 const &Point)
{
	auto const &state{Sweep.definition()};
	switch (Anchor)
	{
	case 0: return Low.x;
	case 2: return 0.5 * (Low.x + High.x);
	case 3: return High.x;
	case 4: return Sweep.axes(state.scale * Point).x;
	default: return 0.0;
	}
}

// what is known of the search for the path joined on at the end of a piece, and what's been found so far
struct PathSearch
{
	glm::dvec3 end;
	glm::dvec3 heading;
	std::vector<segment_data> const &taken;
	glm::dvec3 const &target;
	std::optional<segment_data> best;
	double bestscore{std::numeric_limits<double>::max()};

	// how near the candidate comes to the target; none if it doesn't go on from the end, is on the line already or turns too sharply
	std::optional<double> score(segment_data const &Candidate) const
	{
		if (glm::distance(Candidate.points[segment_data::point::start], end) > 0.05)
			return std::nullopt;
		if (std::ranges::any_of(taken, [&](segment_data const &Piece) { return same_piece(Piece, Candidate) || same_piece(Piece, reversed(Candidate)); }))
			return std::nullopt;
		bezier const curve{Candidate};
		if (auto const turn{glm::dot(heading, flat(curve.first(0.0)))}; turn < 0.5)
			return std::nullopt;
		auto nearest{std::numeric_limits<double>::max()};
		for (int k = 0; k <= 32; ++k)
			nearest = std::min(nearest, plan_distance(curve.point(k / 32.0), target));
		return nearest;
	}

	void consider(TTrack const &Track)
	{
		for (auto const &path : Track.m_paths)
			for (auto const forward : {true, false})
			{
				auto const candidate{forward ? path : reversed(path)};
				if (auto const nearest{score(candidate)}; nearest.has_value() && *nearest < bestscore)
				{
					bestscore = *nearest;
					best = candidate;
				}
			}
	}
};

// of the paths joined on at the end of the piece and going on from it, which aren't on the line yet, the one nearest to the target
std::optional<segment_data> path_beyond(segment_data const &Edge, std::vector<segment_data> const &Taken, glm::dvec3 const &Target)
{
	PathSearch search{Edge.points[segment_data::point::end], flat(bezier{Edge}.first(1.0)), Taken, Target, {}, std::numeric_limits<double>::max()};
	for (auto const *track : simulation::Paths.sequence())
	{
		if (track == nullptr || track->m_editorremoved || track->eType == tt_Table || false == editor_track::is_supported(*track))
			continue;
		search.consider(*track);
	}
	return search.best;
}

// distance along the line of the copies to the point beside it, carried on straight beyond its ends
double distance_of(sweep_node const &Line, glm::dvec3 const &Point)
{
	double lateral;
	auto station{Line.project(Point, lateral)};
	if (auto const length{Line.length()}; station <= 1e-6 || station >= length - 1e-6)
	{
		auto const at{Line.frame_at(station)};
		auto const along{glm::dot(glm::dvec3{Point.x - at.position.x, 0.0, Point.z - at.position.z}, flat(at.forward))};
		if ((station <= 1e-6 && along < 0.0) || (station >= length - 1e-6 && along > 0.0))
			station += along;
	}
	return Line.distance_at(station);
}

// an end of the line, and the way out of it there
std::pair<glm::dvec3, glm::dvec3> edge_of(sweep_node::state const &State, bool const Atend)
{
	bezier const curve{Atend ? State.pieces.back() : State.pieces.front()};
	if (Atend)
		return {curve.point(1.0), flat(curve.first(1.0))};
	return {curve.point(0.0), -flat(curve.first(0.0))};
}

// whether the point lies beyond the end of the line
bool past_end(sweep_node::state const &State, glm::dvec3 const &Point, bool const Atend)
{
	auto const [at, out]{edge_of(State, Atend)};
	return glm::dot(glm::dvec3{Point.x - at.x, 0.0, Point.z - at.z}, out) > 0.01;
}

// the line lengthened at an end by the path joined there nearest to the target; how long that path is, 0 where there's none
double lengthen(sweep_node::state &State, bool const Atend, glm::dvec3 const &Target)
{
	if (State.pieces.empty())
		return 0.0;
	double length{0.0};
	for (auto const &piece : State.pieces)
		length += bezier{piece}.plan_length(8);
	if (length > 2.0 * kSweepRouteReach)
		return 0.0;
	auto const next{Atend ? path_beyond(State.pieces.back(), State.pieces, Target) : path_beyond(reversed(State.pieces.front()), State.pieces, Target)};
	if (false == next.has_value())
		return 0.0;
	if (Atend)
		State.pieces.push_back(*next);
	else
		State.pieces.insert(State.pieces.begin(), reversed(*next));
	return std::max(0.01, bezier{*next}.plan_length());
}

// the line lengthened through the tracks joined at an end until the point lies beside it
bool reach_to(sweep_node &Line, sweep_node::state &State, glm::dvec3 const &Point, bool const Atend)
{
	auto grown{false};
	for (int i = 0; i < 200; ++i)
	{
		if (false == past_end(State, Point, Atend) || lengthen(State, Atend, Point) <= 0.0)
			break;
		grown = true;
	}
	if (grown)
		Line.define(State);
	return grown;
}

// the copies set over [First, Last] m along the line of the state, as it is before the change; the line goes on through the tracks
// joined at its ends as far as they need, at a switch the way to the target, without one the straightest. The paths are gathered by
// their lengths and the line made anew once a round, not at each of them. Built: the line of the state made already, if there's one
void span_over(sweep_node::state &State, double const First, double const Last, glm::dvec3 const *Target = nullptr, sweep_node const *Built = nullptr)
{
	if (State.pieces.empty())
		return;
	scene::node_data data;
	sweep_node own{data};
	if (Built == nullptr)
		own.define(State);
	auto const *line{Built != nullptr ? Built : &own};
	auto const origin{State.pieces.front().points[segment_data::point::start]};
	auto const grow = [&](bool const Atend, double const Need) {
		if (Need <= 0.01)
			return false;
		auto const [at, out]{edge_of(State, Atend)};
		auto const target{Target != nullptr ? *Target : at + out * Need};
		double added{0.0};
		int lengthened{0};
		while (lengthened < 200 && added < Need + 0.01)
		{
			auto const length{lengthen(State, Atend, target)};
			if (length <= 0.0)
				break;
			added += length;
			++lengthened;
		}
		return added > 0.0;
	};
	for (int round = 0; round < 8; ++round)
	{
		auto const shift{distance_of(*line, origin)};
		auto const front{grow(false, line->distance_at(0.0) - (First + shift))};
		if (auto const back{grow(true, (Last + shift) - line->distance_at(line->length()))}; false == front && false == back)
			break;
		own.define(State);
		line = &own;
	}
	auto const shift{distance_of(*line, origin)};
	State.from = line->station_at(First + shift);
	State.to = line->station_at(Last + shift);
}

// the paths at the ends of the line the copies don't reach left out, so the line keeps to the model
void trim_line(sweep_node::state &State)
{
	if (State.pieces.size() < 2 || State.to < 0.0)
		return;
	scene::node_data data;
	sweep_node line{data};
	line.define(State);
	double lateral;
	std::size_t first{0};
	std::size_t last{State.pieces.size()};
	while (first + 1 < last && line.project(State.pieces[first].points[segment_data::point::end], lateral) < State.from - 1.0)
		++first;
	while (last - 1 > first && line.project(State.pieces[last - 1].points[segment_data::point::start], lateral) > State.to + 1.0)
		--last;
	if (first == 0 && last == State.pieces.size())
		return;
	auto const startpoint{line.frame_at(State.from).position};
	auto const length{line.distance_at(State.to) - line.distance_at(State.from)};
	State.pieces = std::vector<segment_data>(State.pieces.begin() + static_cast<std::ptrdiff_t>(first), State.pieces.begin() + static_cast<std::ptrdiff_t>(last));
	line.define(State);
	auto const from{distance_of(line, startpoint)};
	State.from = line.station_at(from);
	State.to = line.station_at(from + length);
}

int copies_of(sweep_node const &Sweep, double const Own)
{
	auto const &state{Sweep.definition()};
	auto const stretch{Sweep.distance_at(Sweep.end()) - Sweep.distance_at(Sweep.start())};
	auto const length{state.step > 0.01 ? state.step : Own};
	if (length < 1e-3)
		return 1;
	return state.bend ? std::max(1, static_cast<int>(std::round(stretch / length))) : static_cast<int>(std::floor(stretch / length + 1e-6)) + 1;
}

template <typename Bend>
bool bendSourceOfModel(TAnimModel *model, Bend &Source)
{
	if (model->from_template() || false == scene::Layers.editable(model))
		return false;
	std::string text;
	model->export_as_text(text);
	std::istringstream words(text);
	std::string token;
	double number;
	while (words >> token && token != "model")
		;
	words >> number >> number >> number >> number >> Source.file;
	words >> std::ws;
	if (words.peek() == '"')
	{
		words.get();
		std::getline(words, Source.skin, '"');
	}
	else
		words >> Source.skin;
	if (Source.file.empty() || Source.file == "none")
		return false;
	auto const angles{glm::dvec3(model->Angles())};
	Source.transform = glm::translate(glm::dmat4(1.0), model->location());
	Source.transform = glm::rotate(Source.transform, glm::radians(angles.y), glm::dvec3{0.0, 1.0, 0.0});
	Source.transform = glm::rotate(Source.transform, glm::radians(angles.x), glm::dvec3{1.0, 0.0, 0.0});
	Source.transform = glm::rotate(Source.transform, glm::radians(angles.z), glm::dvec3{0.0, 0.0, 1.0});
	Source.scale = glm::dvec3(model->Scale());
	Source.layer = model->layer();
	Source.model = model;
	return true;
}

} // namespace

bool editor_mode::bend_source_of_selection(bend_source &Source) const
{
	Source = bend_source{};
	if (auto *model = dynamic_cast<TAnimModel *>(m_node))
	{
		return bendSourceOfModel(model, Source);
	}
	if (m_instance == 0 || false == m_include.placement || false == m_include.issue.empty() || false == scene::Layers.removable(m_instance))
		return false;
	auto info{m_include.info};
	editor_includes::suggest(m_include.target, info);
	glm::dvec3 position{0.0};
	glm::dvec3 rotation{0.0};
	Source.parameters = m_include.values;
	for (std::size_t i = 0; i < Source.parameters.size(); ++i)
	{
		auto const &role{info.parameter(static_cast<int>(i) + 1).role};
		if (role.rfind("pos.", 0) != 0 && role.rfind("rot.", 0) != 0)
			continue;
		auto const value{std::atof(Source.parameters[i].c_str())};
		auto axis{2};
		if (role.back() == 'x')
			axis = 0;
		else if (role.back() == 'y')
			axis = 1;
		(role[0] == 'p' ? position : rotation)[axis] = value;
		Source.parameters[i] = "0";
	}
	auto const &included{scene::Layers.instance(m_instance)};
	Source.file = m_include.target;
	Source.transform = glm::translate(glm::dmat4(1.0), included.context.offset + position);
	Source.transform = glm::rotate(Source.transform, glm::radians(rotation.y), glm::dvec3{0.0, 1.0, 0.0});
	Source.transform = glm::rotate(Source.transform, glm::radians(rotation.x), glm::dvec3{1.0, 0.0, 0.0});
	Source.transform = glm::rotate(Source.transform, glm::radians(rotation.z), glm::dvec3{0.0, 0.0, 1.0});
	Source.layer = included.layer;
	Source.instance = m_instance;
	return true;
}

void editor_mode::bend_find_tracks(glm::dvec3 const &Point, void const *Key)
{
	auto &tool{m_bend};
	// a track deleted since is left out of the list, so the list is gathered anew
	if (Key == tool.tracks_for && glm::distance(Point, tool.tracks_at) < 1.0 &&
	    std::ranges::none_of(tool.tracks, [](std::pair<TTrack *, double> const &Entry) { return Entry.first->m_editorremoved; }))
		return;
	// the track picked stays picked when the list of the same model is gathered anew; another model starts at the nearest
	auto const *picked{Key == tool.tracks_for && tool.track >= 0 && tool.track < static_cast<int>(tool.tracks.size()) ? tool.tracks[tool.track].first : nullptr};
	tool.tracks_for = Key;
	tool.tracks_at = Point;
	tool.tracks.clear();
	tool.track = 0;
	for (auto *track : simulation::Paths.sequence())
	{
		if (track == nullptr || track->m_editorremoved || track->eType == tt_Table || track->m_paths.empty())
			continue;
		auto best{std::numeric_limits<double>::max()};
		for (auto const &path : track->m_paths)
		{
			if (plan_distance(path.points[segment_data::point::start], Point) > 2000.0 + kBendReach)
				continue;
			bezier const curve{path};
			auto const count{std::clamp(static_cast<int>(curve.plan_length() / 2.0), 8, 400)};
			for (int k = 0; k <= count; ++k)
				best = std::min(best, plan_distance(curve.point(static_cast<double>(k) / count), Point));
		}
		if (best <= kBendReach)
			tool.tracks.emplace_back(track, best);
	}
	std::ranges::sort(tool.tracks, [](auto const &A, auto const &B) { return A.second < B.second; });
	if (tool.tracks.size() > 12)
		tool.tracks.resize(12);
	for (int i = 0; i < static_cast<int>(tool.tracks.size()); ++i)
		if (tool.tracks[i].first == picked)
			tool.track = i;
}

namespace
{

// index of the path of the track nearest to the point
int closest_path(TTrack const &Track, glm::dvec3 const &Point)
{
	int path{0};
	auto best{std::numeric_limits<double>::max()};
	for (int i = 0; i < static_cast<int>(Track.m_paths.size()); ++i)
	{
		bezier const curve{Track.m_paths[i]};
		for (int k = 0; k <= 64; ++k)
			if (auto const distance{plan_distance(curve.point(k / 64.0), Point)}; distance < best)
			{
				best = distance;
				path = i;
			}
	}
	return path;
}

}

// the line a model is laid on where it stands: led on along the tracks joined to it as far as the model reaches
struct editor_mode::bend_line
{
	bend_line(bend_source const &Source, sweep_node::state &State, bend_tool const &Tool) : source{Source}, state{State}, tool{Tool} {}

	void define()
	{
		probe.define(state);
	}
	bool measure()
	{
		return probe.bounds(low, high, shift);
	}
	// where a point of the bent model is in the world, with the model as it stands now
	glm::dvec3 world(glm::dvec3 const &Local) const;
	// true if the point lies past the end of the line, or before its start
	bool beyond(glm::dvec3 const &Point, bool const Atend) const;
	// of the paths joined to the end of the line, or to its start, the one nearest to the target. Piece: how it goes in the line
	std::optional<sweep_tool::piece> joined(bool const Atend, glm::dvec3 const &Target, segment_data &Piece) const;
	// leads the line on towards the target. returns: false if there's nothing to lead it along
	bool extend(bool const Atend, glm::dvec3 const &Target);
	// leads the line on until it reaches both ends of the model as it stands
	void reach_model();
	// finds the place of the model on the line
	void place();
	glm::dvec3 ahead(bool const Atend) const;
	// leads the line on until the model laid on it fits
	void reach_bent();

	bend_source const &source;
	sweep_node::state &state;
	bend_tool const &tool;
	std::vector<sweep_tool::piece> records;
	sweep_node probe{scene::node_data{}};
	glm::dvec3 low{0.0};
	glm::dvec3 high{0.0};
	glm::dvec3 shift{0.0};
	glm::dmat3 inverse{1.0};
	glm::dvec3 anchor{0.0};
	double station{0.0};
};

glm::dvec3 editor_mode::bend_line::world(glm::dvec3 const &Local) const
{
	return glm::dvec3(source.transform * glm::dvec4(inverse * Local, 1.0));
}

bool editor_mode::bend_line::beyond(glm::dvec3 const &Point, bool const Atend) const
{
	auto const at{probe.frame_at(Atend ? probe.length() : 0.0)};
	auto const along{glm::dot(glm::dvec3{Point.x - at.position.x, 0.0, Point.z - at.position.z}, flat(at.forward))};
	return Atend ? along > -kBendMargin : along < kBendMargin;
}

std::optional<editor_mode::sweep_tool::piece> editor_mode::bend_line::joined(bool const Atend, glm::dvec3 const &Target, segment_data &Piece) const
{
	auto const &edge{Atend ? records.back() : records.front()};
	auto const &edgepiece{Atend ? state.pieces.back() : state.pieces.front()};
	auto const point{Atend ? edgepiece.points[segment_data::point::end] : edgepiece.points[segment_data::point::start]};
	std::optional<sweep_tool::piece> best;
	auto bestdistance{std::numeric_limits<double>::max()};
	for (auto const &[other, end] : editor_track::connected_points(*edge.track, point))
	{
		if (other == nullptr || other->m_editorremoved || other->eType == tt_Table || false == editor_track::is_supported(*other) || end.path >= static_cast<int>(other->m_paths.size()))
			continue;
		if (std::ranges::any_of(records, [&](sweep_tool::piece const &Record) { return Record.track == other && Record.path == end.path; }))
			continue;
		auto const startshere{end.kind == editor_track::point_kind::start};
		auto const forward{Atend ? startshere : false == startshere};
		auto const piece{forward ? other->m_paths[end.path] : reversed(other->m_paths[end.path])};
		bezier const curve{piece};
		auto distance{std::numeric_limits<double>::max()};
		for (int k = 0; k <= 32; ++k)
			distance = std::min(distance, plan_distance(curve.point(k / 32.0), Target));
		if (distance < bestdistance)
		{
			bestdistance = distance;
			best = sweep_tool::piece{other, end.path, forward};
			Piece = piece;
		}
	}
	return best;
}

bool editor_mode::bend_line::extend(bool const Atend, glm::dvec3 const &Target)
{
	segment_data bestpiece;
	auto const best{joined(Atend, Target, bestpiece)};
	if (false == best.has_value())
		return false;
	if (Atend)
	{
		records.push_back(*best);
		state.pieces.push_back(bestpiece);
	}
	else
	{
		records.insert(records.begin(), *best);
		state.pieces.insert(state.pieces.begin(), bestpiece);
	}
	define();
	return true;
}

void editor_mode::bend_line::reach_model()
{
	auto const ends{std::array<glm::dvec3, 2>{world({low.x, 0.0, 0.0}), world({high.x, 0.0, 0.0})}};
	for (int i = 0; i < 40 && probe.length() < kSweepRouteReach; ++i)
	{
		auto grown{false};
		for (auto const &point : ends)
		{
			if (beyond(point, false) && extend(false, point))
				grown = true;
			else if (beyond(point, true) && extend(true, point))
				grown = true;
		}
		if (false == grown)
			break;
	}
}

void editor_mode::bend_line::place()
{
	for (int pass = 0; pass < 3; ++pass)
	{
		define();
		measure();
		auto const a{along_anchor(probe, tool.along_anchor, low, high, state.point)};
		anchor = world({a, -shift.y, -shift.z});
		double side;
		station = probe.project(anchor, side);
		for (int k = 0; k < 2; ++k)
		{
			auto const at{probe.frame_at(station)};
			station += glm::dot(glm::dvec3{anchor.x - at.position.x, 0.0, anchor.z - at.position.z}, flat(at.forward));
		}
		auto const at{probe.frame_at(station)};
		side = glm::dot(glm::dvec3{anchor.x - at.position.x, 0.0, anchor.z - at.position.z}, flat(at.left));
		auto const flipped{(side >= 0.0) != (state.lateral >= 0.0)};
		state.lateral = side != 0.0 ? side : 1e-3;
		state.height = anchor.y - at.position.y - probe.rise(at);
		if (false == flipped)
			break;
	}
	define();
	measure();
	auto const a{along_anchor(probe, tool.along_anchor, low, high, state.point)};
	auto const first{probe.distance_at(station) - (a - low.x)};
	state.from = probe.station_at(first);
	state.to = probe.station_at(first + high.x - low.x);
}

glm::dvec3 editor_mode::bend_line::ahead(bool const Atend) const
{
	auto const at{probe.frame_at(Atend ? probe.length() : 0.0)};
	auto const reach{Atend ? state.to - probe.length() : state.from};
	return at.position + flat(at.forward) * reach;
}

void editor_mode::bend_line::reach_bent()
{
	for (int i = 0; i < 40 && probe.length() < kSweepRouteReach; ++i)
	{
		if ((state.to > probe.length() + 0.01 && extend(true, ahead(true))) || (state.from < -0.01 && extend(false, ahead(false))))
			place();
		else
			break;
	}
}

bool editor_mode::bend_definition(bend_source const &Source, TTrack &Track, sweep_node::state &State, std::vector<TTrack *> &Tracks)
{
	auto &tool{m_bend};
	State = sweep_node::state{};
	State.model = Source.file;
	State.skin = Source.skin.empty() ? "none" : Source.skin;
	State.parameters = Source.parameters;
	State.scale = Source.scale;
	State.face = false;
	State.widen = platform_model(Source.file);
	State.platform = State.widen;
	State.side_anchor = tool.side_anchor;
	State.height_anchor = tool.height_anchor;
	State.point = tool.point;
	auto const origin{glm::dvec3(Source.transform[3])};
	auto const path{closest_path(Track, origin)};
	bend_line line{Source, State, tool};
	line.records = {{&Track, path, true}};
	State.pieces = {Track.m_paths[path]};
	auto const &probe{line.probe};
	line.define();
	double lateral;
	auto const forward{flat(probe.frame_at(probe.project(origin, lateral)).forward)};
	glm::dmat3 const rotation{Source.transform};
	auto const ex{flat(rotation * glm::dvec3{1.0, 0.0, 0.0})};
	auto const ez{flat(rotation * glm::dvec3{0.0, 0.0, 1.0})};
	State.along_x = tool.axis == 2 || (tool.axis == 0 && std::abs(glm::dot(ex, forward)) > std::abs(glm::dot(ez, forward)));
	auto const direction{State.along_x ? ex : ez};
	State.flip = (glm::dot(direction, forward) < 0.0) != tool.turned;
	State.lateral = lateral != 0.0 ? lateral : 1e-3;
	line.define();
	if (false == line.measure())
	{
		tool.status = STR("The model has no triangles to bend, or it can't be loaded");
		return false;
	}
	if (State.platform && probe.edge_far())
	{
		State.flip = false == State.flip;
		line.define();
		line.measure();
	}
	line.inverse = glm::inverse(axes_matrix(probe));
	line.reach_model();
	line.place();
	// the straight model leaves the track where it curves on, short of the length it takes bent along it
	line.reach_bent();
	if (State.platform)
	{
		platform_edge(State, Source.file, kRailTop);
		line.define();
		line.anchor = bend_marker(probe);
	}
	if (State.to <= 0.0)
	{
		tool.status = STR("The model lies before the start of the track");
		return false;
	}
	tool.marker = line.anchor;
	tool.marker_valid = true;
	Tracks.clear();
	for (auto const &record : line.records)
		Tracks.push_back(record.track);
	auto const residual{glm::degrees(std::acos(std::clamp(std::abs(glm::dot(direction, forward)), 0.0, 1.0)))};
	tool.status = residual > 1.0 ? format(STR_C("The model stands %.1f° off the track, bent it'll follow the track"), residual) : std::string{};
	return true;
}

void editor_mode::bend_selection()
{
	auto &tool{m_bend};
	bend_source source;
	if (false == bend_source_of_selection(source) || tool.tracks.empty())
		return;
	auto *track{tool.tracks[std::clamp(tool.track, 0, static_cast<int>(tool.tracks.size()) - 1)].first};
	sweep_node::state state;
	std::vector<TTrack *> tracks;
	if (false == bend_definition(source, *track, state, tracks))
		return;
	static int counter{0};
	scene::node_data data;
	data.type = "sweep";
	data.range_max = -1.0;
	data.layer = scene::Layers.accepts(source.layer) ? source.layer : scene::Layers.active();
	do
	{
		data.name = std::format("sweep_{}", ++counter);
	} while (simulation::Sweeps.find(data.name) != nullptr);
	auto made{std::make_unique<sweep_node>(data)};
	made->define(state);
	made->mark_dirty();
	auto *sweep{made.release()};
	simulation::Sweeps.insert(sweep);
	scene::Layers.count(sweep->layer(), scene::layer_item::model);
	sweep->show();
	for (auto const *path : tracks)
		if (path != nullptr && false == path->m_editorremoved)
			sweeps_captured(*path);
	EditorSnapshot snap;
	snap.action = EditorSnapshot::Action::Bend;
	snap.sweeps_toggled.push_back(sweep);
	snap.layer = source.layer;
	if (source.model != nullptr)
	{
		auto *model{source.model};
		model->export_as_text(snap.serialized);
		snap.node_name = model->name();
		snap.position = model->location();
		snap.rotation = model->Angles();
		snap.scale = model->Scale();
		snap.uuid = model->uuid;
		m_node = nullptr;
		m_dragging = false;
		ui()->set_node(nullptr);
		erase_model(model);
	}
	else
	{
		snap.instance = source.instance;
		snap.node_name = source.file;
		scene::Layers.removed(source.instance, true);
		select_include(0);
	}
	trim_history();
	m_history.push_back(std::move(snap));
	g_redo.clear();
	tool.edited = sweep;
	tool.signature.clear();
	tool.status = format(STR_C("%s bent along %.1f m of the track, Ctrl+Z takes it back"), source.file.c_str(), sweep->distance_at(sweep->end()) - sweep->distance_at(sweep->start()));
	WriteLog("Editor: " + tool.status, logtype::generic);
}

void editor_mode::restore_bend(EditorSnapshot &Snapshot, bool const Undo)
{
	if (Snapshot.sweeps_toggled.empty())
		return;
	auto *sweep{Snapshot.sweeps_toggled.front()};
	sweep->m_editorremoved = Undo;
	if (Undo)
		sweep->hide();
	else
		sweep->show();
	sweep->mark_dirty();
	if (Snapshot.instance != 0)
	{
		if (scene::Layers.tracked(Snapshot.instance) && false == scene::Layers.instance(Snapshot.instance).dead)
			scene::Layers.removed(Snapshot.instance, false == Undo);
		select_include(0);
	}
	else if (Undo)
	{
		auto *created{simulation::State.create_model(Snapshot.serialized, Snapshot.node_name, Snapshot.position)};
		if (created != nullptr)
		{
			scene::Layers.move(created, Snapshot.layer);
			created->location(Snapshot.position);
			created->Angles(Snapshot.rotation);
			scene::basic_editor::scale(created, Snapshot.scale);
			created->uuid = Snapshot.uuid;
			add_to_hierarchy(created);
			Snapshot.node_ptr = created;
			m_node = created;
			ui()->set_node(m_node);
		}
	}
	else if (auto *model{dynamic_cast<TAnimModel *>(find_node_by_any(Snapshot.node_ptr, Snapshot.uuid.to_string(), Snapshot.node_name))})
	{
		erase_model(model);
		Snapshot.node_ptr = nullptr;
		m_node = nullptr;
		ui()->set_node(nullptr);
	}
	m_bend.edited = Undo ? nullptr : sweep;
	m_bend.signature.clear();
}

void editor_mode::bend_edit(sweep_node::state const &State)
{
	auto *sweep{m_bend.edited};
	if (sweep == nullptr || sweep->m_editorremoved)
		return;
	// the paths the copies no longer reach left out of the line
	auto state{State};
	trim_line(state);
	if (state == sweep->definition())
		return;
	EditorSnapshot snap;
	snap.action = EditorSnapshot::Action::Other;
	snap.node_name = sweep->name();
	snap.sweeps.emplace_back(sweep, sweep->definition());
	trim_history();
	m_history.push_back(std::move(snap));
	g_redo.clear();
	auto const repieced{false == same_pieces(state.pieces, sweep->definition().pieces)};
	// what the bending told is past once the model is changed
	m_bend.status.clear();
	sweep->define(state);
	sweep->mark_dirty();
	if (repieced)
		sweep_relink(*sweep);
}

double editor_mode::bend_fixed(sweep_node const &Sweep, glm::dvec3 const &Point) const
{
	auto const from{Sweep.distance_at(Sweep.start())};
	auto const stretch{Sweep.distance_at(Sweep.end()) - from};
	glm::dvec3 low;
	glm::dvec3 high;
	if (glm::dvec3 shift; false == Sweep.bounds(low, high, shift))
		return from;
	switch (m_bend.along_anchor)
	{
	case 0: return from;
	case 2: return from + 0.5 * stretch;
	case 3: return from + stretch;
	default: break;
	}
	auto const own{high.x - low.x};
	auto const scale{Sweep.definition().bend && own > 1e-3 ? stretch / copies_of(Sweep, own) / own : 1.0};
	return from + (along_anchor(Sweep, m_bend.along_anchor, low, high, Point) - low.x) * scale;
}

void editor_mode::bend_stretch(sweep_node const &Sweep, double const Fixed, double const Length, glm::dvec3 const &Point, sweep_node::state &State) const
{
	glm::dvec3 low;
	glm::dvec3 high;
	glm::dvec3 shift;
	auto first{Fixed};
	switch (m_bend.along_anchor)
	{
	case 0: break;
	case 2: first = Fixed - 0.5 * Length; break;
	case 3: first = Fixed - Length; break;
	default:
		if (Sweep.bounds(low, high, shift))
		{
			auto const own{high.x - low.x};
			auto const step{State.step > 0.01 ? State.step : own};
			auto const copies{State.bend && step > 1e-3 ? std::max(1, static_cast<int>(std::round(Length / step))) : 1};
			auto const scale{State.bend && own > 1e-3 ? Length / copies / own : 1.0};
			first = Fixed - (along_anchor(Sweep, m_bend.along_anchor, low, high, Point) - low.x) * scale;
		}
		break;
	}
	// beyond the ends of its line the model goes on along the tracks joined there
	span_over(State, first, first + Length);
}

void editor_mode::bend_retrack(sweep_node const &Sweep, TTrack const &Track, sweep_node::state &State) const
{
	State = Sweep.definition();
	if (Track.m_paths.empty() || Track.m_editorremoved)
		return;
	auto const startpoint{Sweep.frame_at(Sweep.start()).position};
	auto const endpoint{Sweep.frame_at(Sweep.end()).position};
	auto const length{Sweep.distance_at(Sweep.end()) - Sweep.distance_at(Sweep.start())};
	auto const marker{bend_marker(Sweep)};
	double side;
	auto const heading{flat(Sweep.frame_at(Sweep.project(marker, side)).forward)};
	// the path of the track nearest to the model, run the way the line of the model runs
	int path{0};
	double nearest{0.0};
	auto best{std::numeric_limits<double>::max()};
	for (int i = 0; i < static_cast<int>(Track.m_paths.size()); ++i)
	{
		bezier const curve{Track.m_paths[i]};
		for (int k = 0; k <= 64; ++k)
			if (auto const distance{plan_distance(curve.point(k / 64.0), marker)}; distance < best)
			{
				best = distance;
				path = i;
				nearest = k / 64.0;
			}
	}
	auto piece{Track.m_paths[path]};
	if (glm::dot(flat(bezier{piece}.first(nearest)), heading) < 0.0)
		piece = reversed(piece);
	State.pieces = {piece};
	State.from = 0.0;
	State.to = -1.0;
	scene::node_data data;
	sweep_node line{data};
	line.define(State);
	reach_to(line, State, startpoint, false);
	reach_to(line, State, endpoint, true);
	// the model stays where it stands: its offset and height taken anew from this track
	for (int pass = 0; pass < 2; ++pass)
	{
		double lateral;
		auto const at{line.frame_at(line.project(marker, lateral))};
		State.lateral = lateral - line.setback(at);
		if (std::abs(State.lateral) < 1e-3)
			State.lateral = std::copysign(1e-3, Sweep.definition().lateral);
		State.height = marker.y - at.position.y - line.rise(at);
		line.define(State);
	}
	if (State.platform)
	{
		// the edge of the platform faces the track it's laid by
		if (line.edge_far())
			State.flip = false == State.flip;
		platform_edge(State, State.model, kRailTop);
		line.define(State);
	}
	auto const first{distance_of(line, startpoint)};
	span_over(State, first, first + length);
}

void editor_mode::bend_reanchor(sweep_node::state &State, int const Side, int const Height, glm::dvec3 const &Point) const
{
	scene::node_data data;
	sweep_node probe{data};
	probe.define(State);
	glm::dvec3 low;
	glm::dvec3 high;
	glm::dvec3 before;
	if (false == probe.bounds(low, high, before))
		return;
	auto const stretch{probe.distance_at(probe.end()) - probe.distance_at(probe.start())};
	auto const fixed{probe.station_at(bend_fixed(probe, Point))};
	auto next{State};
	next.side_anchor = Side;
	next.height_anchor = Height;
	next.point = Point;
	probe.define(next);
	glm::dvec3 after;
	if (false == probe.bounds(low, high, after))
		return;
	next.lateral = State.lateral + before.y - after.y;
	next.height = State.height + before.z - after.z;
	probe.define(next);
	auto const whole{State.to < 0.0 && State.from == 0.0};
	bend_stretch(probe, probe.distance_at(fixed), stretch, Point, next);
	if (whole)
	{
		next.from = 0.0;
		next.to = -1.0;
	}
	State = next;
}

glm::dvec3 editor_mode::bend_marker(sweep_node const &Sweep) const
{
	glm::dvec3 low;
	glm::dvec3 high;
	if (glm::dvec3 shift; false == Sweep.bounds(low, high, shift))
		return glm::dvec3{0.0};
	auto const &state{Sweep.definition()};
	auto const at{Sweep.frame_at(Sweep.station_at(bend_fixed(Sweep, state.point)))};
	return at.position + at.left * (state.lateral + Sweep.setback(at)) + glm::dvec3{0.0, state.height + Sweep.rise(at), 0.0};
}

double editor_mode::bend_end_to(bool const Atend, glm::dvec3 const &Point, sweep_node::state &State) const
{
	auto const &tool{m_bend};
	State = tool.drag_state;
	if (State.pieces.empty() || tool.drag_line == nullptr)
		return 0.0;
	// the line lengthened toward the point, at a switch the way it's dragged to; the one made at the start of the drag while it doesn't grow
	scene::node_data data;
	sweep_node grown{data};
	auto const &line{reach_to(grown, State, Point, Atend) ? grown : *tool.drag_line};
	auto const shift{distance_of(line, tool.drag_state.pieces.front().points[segment_data::point::start])};
	auto first{tool.drag_first + shift};
	auto last{tool.drag_last + shift};
	auto const at{std::round(distance_of(line, Point) * 100.0) / 100.0};
	if (Atend)
		last = std::max(first + 0.5, at);
	else
		first = std::min(last - 0.5, at);
	State.from = line.station_at(first);
	State.to = line.station_at(last);
	return last - first;
}

void editor_mode::bend_drag_begin(int const Kind)
{
	auto &tool{m_bend};
	auto const *sweep{tool.edited};
	tool.dragging = Kind;
	tool.drag_state = sweep->definition();
	tool.drag_line = std::make_shared<sweep_node>(scene::node_data{});
	tool.drag_line->define(tool.drag_state);
	tool.drag_first = tool.drag_line->distance_at(sweep->start());
	tool.drag_last = tool.drag_line->distance_at(sweep->end());
	auto const ends{bend_ends(*sweep)};
	if (Kind == 4)
		tool.drag_anchor = ends[0];
	else if (Kind == 5)
		tool.drag_anchor = ends[1];
	else
		tool.drag_anchor = bend_marker(*sweep);
	tool.drag_station = distance_of(*tool.drag_line, tool.drag_anchor);
	tool.drag_label.clear();
}

std::string editor_mode::bend_selftest(std::string const &Command, std::istringstream &Words)
{
	auto &tool{m_bend};
	auto const *sweep{tool.edited};
	if (sweep == nullptr || sweep->m_editorremoved)
		return "nothing bent";
	auto state{sweep->definition()};
	if (Command == "bendretrack")
	{
		std::string name;
		Words >> name;
		auto const *track{simulation::Paths.find(name)};
		if (track == nullptr)
			return "no track " + name;
		bend_retrack(*sweep, *track, state);
	}
	else if (Command == "bendend")
	{
		// an end of the model dragged to a point, the way the handle is
		std::string end;
		glm::dvec3 point{0.0};
		Words >> end >> point.x >> point.z;
		auto const atend{end != "start"};
		bend_drag_begin(atend ? 5 : 4);
		point.y = tool.drag_anchor.y;
		bend_end_to(atend, point, state);
		tool.dragging = 0;
		tool.drag_line.reset();
	}
	else if (Command == "bendslide")
	{
		// the whole model dragged along by the cross, Ctrl held
		double shift{0.0};
		Words >> shift;
		bend_drag_begin(3);
		span_over(state, tool.drag_first + shift, tool.drag_last + shift, nullptr, tool.drag_line.get());
		tool.dragging = 0;
		tool.drag_line.reset();
	}
	else
		return "unknown " + Command;
	bend_edit(state);
	return format("%zu pieces, %.2f m long", sweep->definition().pieces.size(), sweep->distance_at(sweep->end()) - sweep->distance_at(sweep->start()));
}

std::array<glm::dvec3, 2> editor_mode::bend_ends(sweep_node const &Sweep) const
{
	auto const &state{Sweep.definition()};
	std::array<glm::dvec3, 2> ends;
	for (int i = 0; i < 2; ++i)
	{
		auto const at{Sweep.frame_at(i == 0 ? Sweep.start() : Sweep.end())};
		ends[i] = at.position + at.left * (state.lateral + Sweep.setback(at)) + glm::dvec3{0.0, state.height + Sweep.rise(at), 0.0};
	}
	return ends;
}

void editor_mode::bend_pick(glm::dvec3 const &Point)
{
	auto &tool{m_bend};
	tool.picking = false;
	if (auto const *sweep{tool.edited}; sweep != nullptr && false == sweep->m_editorremoved)
	{
		glm::dvec3 low;
		glm::dvec3 high;
		glm::dvec3 shift;
		if (false == sweep->bounds(low, high, shift))
			return;
		auto const &state{sweep->definition()};
		double lateral;
		auto const station{sweep->project(Point, lateral)};
		auto const at{sweep->frame_at(station)};
		auto const from{sweep->distance_at(sweep->start())};
		auto const stretch{sweep->distance_at(sweep->end()) - from};
		auto const own{high.x - low.x};
		auto const copies{copies_of(*sweep, own)};
		auto const copy{stretch / copies};
		auto const scale{state.bend && own > 1e-3 ? copy / own : 1.0};
		auto const along{std::fmod(std::max(0.0, sweep->distance_at(station) - from), copy)};
		glm::dvec3 const local{low.x + along / scale, lateral - state.lateral - sweep->setback(at) - shift.y,
		                       Point.y - at.position.y - state.height - sweep->rise(at) - shift.z};
		auto const raw{glm::inverse(axes_matrix(*sweep)) * local / state.scale};
		tool.point = raw;
		tool.along_anchor = 4;
		tool.side_anchor = 4;
		tool.height_anchor = 4;
		auto next{state};
		bend_reanchor(next, 4, 4, raw);
		bend_edit(next);
	}
	else
	{
		bend_source source;
		if (false == bend_source_of_selection(source))
			return;
		auto const local{glm::dvec3(glm::inverse(source.transform) * glm::dvec4(Point, 1.0))};
		tool.point = local / source.scale;
		tool.along_anchor = 4;
		tool.side_anchor = 4;
		tool.height_anchor = 4;
		tool.signature.clear();
	}
	tool.status = format(STR_C("Reference point %.2f %.2f %.2f in the model"), tool.point.x, tool.point.y, tool.point.z);
}

namespace
{

std::string track_label(std::pair<TTrack *, double> const &Entry)
{
	return format("%s  (%.1f m)", name_of(*Entry.first).c_str(), Entry.second);
}

// index of the track the line goes along, -1 if it's none of them
int track_of_line(std::vector<std::pair<TTrack *, double>> const &Tracks, sweep_node::state const &State)
{
	for (int i = 0; i < static_cast<int>(Tracks.size()); ++i)
		for (auto const &path : Tracks[i].first->m_paths)
			if (std::ranges::any_of(State.pieces, [&](segment_data const &Piece) { return same_piece(Piece, path) || same_piece(Piece, reversed(path)); }))
				return i;
	return -1;
}

// draws the distance of the copies. returns: true if it was changed
bool copy_every_field(sweep_node::state &State)
{
	bool changed{false};
	if (begin_fields("##bendstep", 0.5f))
	{
		field_row("Copy every (m, 0: its length)");
		changed |= ImGui::InputDouble("##bendevery", &State.step, 0.0, 0.0, "%.2f");
		item_tooltip(State.bend ? "Each bent copy takes about this many metres of the track, in m; 0: the length of the model. The copies fill the stretch whole, each squeezed or stretched a little"
		                        : "The distance from one copy to the next along the track, in metres; 0 puts them end to end");
		ImGui::EndTable();
	}
	State.step = std::max(0.0, State.step);
	return changed;
}

// the bent models to pick from, with the distance from the camera of those which aren't by the track
std::vector<std::pair<sweep_node *, double>> bent_models(TTrack const *Track, std::vector<sweep_node *> const &Nearby)
{
	std::vector<std::pair<sweep_node *, double>> listed;
	if (Track != nullptr)
		for (auto *sweep : Nearby)
			listed.emplace_back(sweep, 0.0);
	else
		for (auto *sweep : simulation::Sweeps.sequence())
		{
			if (sweep == nullptr || sweep->m_editorremoved)
				continue;
			auto const distance{glm::distance(sweep->location(), glm::dvec3{Global.pCamera.Pos})};
			if (distance < 0.5 * (sweep->end() - sweep->start()) + 300.0)
				listed.emplace_back(sweep, distance);
		}
	return listed;
}

}

// draws controls for the reference point of the model. returns: true if it was changed
bool editor_mode::render_bend_anchors()
{
	auto &tool{m_bend};
	bool changed{false};
	std::array alongs{STR_C("start"), STR_C("model origin"), STR_C("middle"), STR_C("end"), STR_C("picked point")};
	std::array sides{STR_C("model origin"), STR_C("side facing the track"), STR_C("far side"), STR_C("middle"), STR_C("picked point")};
	std::array heights{STR_C("model origin"), STR_C("bottom"), STR_C("top"), STR_C("top of the edge by the track"), STR_C("picked point")};
	ImGui::TextDisabled("%s", STR_C("Reference point"));
	if (begin_fields("##bendanchors", 0.35f))
	{
		field_row("Along the track");
		changed |= ImGui::Combo("##bendalong", &tool.along_anchor, alongs.data(), static_cast<int>(alongs.size()));
		if (ImGui::IsItemHovered())
			ImGui::SetTooltip("%s", STR_C("Reference point: the model bends about it, the line through it keeps its length, the offsets are its place"));
		field_row("Across");
		changed |= ImGui::Combo("##bendacross", &tool.side_anchor, sides.data(), static_cast<int>(sides.size()));
		item_tooltip("Which point of the model across the track is the reference point");
		field_row("Up");
		changed |= ImGui::Combo("##bendup", &tool.height_anchor, heights.data(), static_cast<int>(heights.size()));
		item_tooltip("Which point of the model in height is the reference point");
		if (tool.along_anchor == 4 || tool.side_anchor == 4 || tool.height_anchor == 4)
		{
			glm::vec3 point{tool.point};
			field_row("Point (x, y, z of the model)");
			if (ImGui::DragFloat3("##bendpoint", &point.x, 0.01f, 0.0f, 0.0f, "%.3f"))
			{
				tool.point = glm::dvec3(point);
				changed = true;
			}
			item_tooltip("The picked point in the model's own axes x, y, z, in metres");
		}
		ImGui::EndTable();
	}
	if (ImGui::Button(tool.picking ? STR_C("Click the point on the model...") : STR_C("Pick the point on the model"), ImVec2(-FLT_MIN, 0.0f)))
		tool.picking = false == tool.picking;
	if (ImGui::IsItemHovered())
		ImGui::SetTooltip("%s", STR_C("The next click in the view sets the reference point where it lands on the model"));
	return changed;
}

// draws the track the model is bent along, and the others by it to lay it along instead. returns: true if another one was picked
bool editor_mode::render_bend_track(sweep_node const &Sweep, sweep_node::state &State) const
{
	auto const &tool{m_bend};
	bool changed{false};
	auto const current{track_of_line(tool.tracks, State)};
	field_row("Track");
	if (ImGui::BeginCombo("##bendretrack", current >= 0 ? track_label(tool.tracks[current]).c_str() : "-"))
	{
		for (int i = 0; i < static_cast<int>(tool.tracks.size()); ++i)
		{
			// tracks of one name told apart
			ImGui::PushID(i);
			if (ImGui::Selectable(track_label(tool.tracks[i]).c_str(), i == current) && i != current)
			{
				bend_retrack(Sweep, *tool.tracks[i].first, State);
				changed = true;
			}
			ImGui::PopID();
		}
		ImGui::EndCombo();
	}
	item_tooltip("The model follows this track; another one picked, it stays where it stands and bends along that one");
	return changed;
}

// draws the length of the model and its place by the track. returns: true if something was changed
bool editor_mode::render_bend_place(sweep_node const &Sweep, sweep_node::state &State, double const Stretch) const
{
	if (false == begin_fields("##bendplace", 0.5f))
		return false;
	auto changed{render_bend_track(Sweep, State)};
	double length{Stretch};
	field_row("Length (m)");
	if (ImGui::InputDouble("##bendlength", &length, 0.5, 5.0, "%.2f") && length > 0.1)
	{
		bend_stretch(Sweep, bend_fixed(Sweep, State.point), length, State.point, State);
		changed = true;
	}
	item_tooltip("Longer than its track, the model goes on along the tracks joined to it");
	field_row("From the track axis (m, + right)");
	changed |= ImGui::InputDouble("##bendlateral", &State.lateral, 0.05, 0.5, "%.3f");
	item_tooltip("How far the reference point is from the axis of the track, in metres: + to the right, - to the left");
	double overhead{State.height - kRailTop};
	field_row("Over the rail head (m)");
	if (ImGui::InputDouble("##bendheight", &overhead, 0.01, 0.1, "%.3f"))
	{
		State.height = overhead + kRailTop;
		changed = true;
	}
	item_tooltip("How high the reference point is over the head of the rail, in metres");
	ImGui::EndTable();
	return changed;
}

// a platform: its edge kept at the distance chosen from the track, set back in the curves
bool editor_mode::render_bend_platform(sweep_node::state &State) const
{
	bool changed{false};
	if (auto platform{State.platform}; ImGui::Checkbox(STR_C("The edge of a platform by the track"), &platform))
	{
		if (platform)
		{
			bend_reanchor(State, 1, 3, State.point);
			platform_edge(State, State.model, kRailTop);
		}
		else
		{
			State.platform = false;
			State.widen = false;
		}
		changed = true;
	}
	item_tooltip("Puts the edge facing the track at the distance chosen from its axis, set back by the widening of the gauge in the curves.\n"
	             "Stands on the plane of the rail heads carried on to its edge: lower on the inner side of a canted curve,\n"
	             "higher on the outer one; on the inner side also set back by the cant times the height of the edge / 1.5");
	if (State.platform && platform_distance())
	{
		State.lateral = std::copysign(EditorSettings.platform_edge(), State.lateral);
		changed = true;
	}
	return changed;
}

bool editor_mode::render_bend_settings(sweep_node const &Sweep, sweep_node::state &State, double const Stretch)
{
	auto const &tool{m_bend};
	bool changed{false};
	if (begin_fields("##bendalong", 0.5f))
	{
		double along{Sweep.distance_at(bend_fixed(Sweep, State.point))};
		field_row("Along the track (m)");
		if (ImGui::InputDouble("##bendalongat", &along, 0.1, 1.0, "%.2f"))
		{
			bend_stretch(Sweep, along, Stretch, State.point, State);
			changed = true;
		}
		item_tooltip("Where the reference point stands along the track, in metres from the start of the line the model follows");
		ImGui::EndTable();
	}
	if (State.bend)
		changed |= copy_every_field(State);
	changed |= toggle_chips("bendflags", {{STR_C("Turned around"), &State.flip, "The model turned end for end: its front faces the other way along the track"},
	                                      {STR_C("Mirrored"), &State.mirror, "The model mirrored across the track: its left and right sides swapped"},
	                                      {STR_C("Leans with the cant"), &State.tilt, "The model leans with the cant of the track in the curves; off, it stays upright"}}) >= 0;
	if (false == State.platform)
		changed |= toggle_chips("bendwiden", {{STR_C("Gauge widening in the curves"), &State.widen,
		                                       "The offset grows by the widening of the gauge below the platforms: 3.75/R in the curves of R >= 250 m,\n"
		                                       "more in the sharper ones, and on the inner side of a canted curve by the cant times the height of the edge / 1.5;\n"
		                                       "it begins 20 m (inner side) and 26 m (outer side) ahead of the curve, as in the gauge check"}}) >= 0;
	auto const side{tool.side_anchor};
	auto const height{tool.height_anchor};
	if (auto const point{tool.point}; render_bend_anchors() && (side != tool.side_anchor || height != tool.height_anchor || point != tool.point))
	{
		bend_reanchor(State, tool.side_anchor, tool.height_anchor, tool.point);
		changed = true;
	}
	return changed;
}

// draws controls which end the change of the model, and the model itself
void editor_mode::render_bend_end(sweep_node &Sweep, float const Half)
{
	auto &tool{m_bend};
	ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.18f, 0.42f, 0.24f, 1.0f));
	ImGui::PushStyleColor(ImGuiCol_ButtonHovered, ImVec4(0.22f, 0.52f, 0.30f, 1.0f));
	auto const done{ImGui::Button(STR_C("Done"), ImVec2(Half, ImGui::GetFrameHeight() * 1.3f))};
	ImGui::PopStyleColor(2);
	item_tooltip("Ends the change of this model: it stays the way it is now");
	if (done)
		tool.edited = nullptr;
	ImGui::SameLine();
	ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.55f, 0.18f, 0.15f, 1.0f));
	auto const removed{ImGui::Button(STR_C("Delete"), ImVec2(-FLT_MIN, ImGui::GetFrameHeight() * 1.3f))};
	ImGui::PopStyleColor();
	item_tooltip("Deletes this bent model from the scenery; Ctrl+Z brings it back");
	if (removed)
	{
		sweep_delete(Sweep);
		tool.edited = nullptr;
	}
}

// draws controls for the bent model picked for a change
void editor_mode::render_bend_edited(sweep_node &Sweep)
{
	auto &tool{m_bend};
	auto state{Sweep.definition()};
	glm::dvec3 low;
	glm::dvec3 high;
	glm::dvec3 shift;
	auto const measured{Sweep.bounds(low, high, shift)};
	auto const own{measured ? high.x - low.x : 0.0};
	auto const from{Sweep.distance_at(Sweep.start())};
	auto const stretch{Sweep.distance_at(Sweep.end()) - from};
	ImGui::Text("%s  %s", Sweep.name().c_str(), state.model.c_str());
	if (own > 0.0)
		ImGui::TextDisabled(STR_C("%.2f m long, %d copies (the model is %.2f m)"), stretch, copies_of(Sweep, own), own);
	bool changed{false};
	tool.side_anchor = state.side_anchor;
	tool.height_anchor = state.height_anchor;
	tool.point = state.point;
	bend_find_tracks(bend_marker(Sweep), &Sweep);
	changed |= render_bend_place(Sweep, state, stretch);
	auto const half{std::floor((ImGui::GetContentRegionAvail().x - ImGui::GetStyle().ItemSpacing.x) * 0.5f)};
	int mode{state.bend ? 0 : 1};
	changed |= segmented("bendmode", mode, {{0, STR_C("Bent"), "One model stretched and bent along the curve of the track"}, {1, STR_C("Repeated"), "Copies of the model one after another, each one straight"}});
	state.bend = mode == 0;
	if (false == state.bend)
		changed |= copy_every_field(state);
	if (platform_model(state.model) || state.platform)
		changed |= render_bend_platform(state);
	ImGui::PushTextWrapPos(0.0f);
	ImGui::TextDisabled("%s", STR_C("In the view: drag the blue cross to move the model, the orange squares at its ends to make it longer or shorter; Shift: height, Ctrl: only along"));
	ImGui::PopTextWrapPos();
	ImGui::PushID("bendmore");
	auto const more{ImGui::TreeNode(STR_C("More settings"))};
	item_tooltip("The place along the track, the copies, the turn of the model, the widening of the gauge and the reference point");
	if (more)
	{
		changed |= render_bend_settings(Sweep, state, stretch);
		ImGui::TreePop();
	}
	ImGui::PopID();
	if (changed)
		bend_edit(state);
	render_bend_end(Sweep, half);
}

// draws the tracks the model selected can be bent along
void editor_mode::render_bend_source_track()
{
	auto &tool{m_bend};
	if (false == begin_fields("##bendsource", 0.35f))
		return;
	field_row("Track");
	if (ImGui::BeginCombo("##bendtrack", track_label(tool.tracks[tool.track]).c_str()))
	{
		for (int i = 0; i < static_cast<int>(tool.tracks.size()); ++i)
		{
			ImGui::PushID(i);
			if (ImGui::Selectable(track_label(tool.tracks[i]).c_str(), i == tool.track))
				tool.track = i;
			ImGui::PopID();
		}
		ImGui::EndCombo();
	}
	item_tooltip("The nearest track is picked; the blue cross shows where the model will stand. It can be changed after the bending too");
	ImGui::EndTable();
}

void editor_mode::render_bend_source_settings()
{
	auto &tool{m_bend};
	ImGui::PushID("bendmore");
	auto const more{ImGui::TreeNode(STR_C("More settings"))};
	item_tooltip("Which axis of the model runs along the track, its turn and the reference point");
	if (more)
	{
		if (begin_fields("##bendaxis", 0.35f))
		{
			field_row("Axis of the model along the track");
			segmented("bendaxis", tool.axis,
			          {{0, STR_C("the one nearest the track"), "Of the axes x and z of the model, the one nearer to the direction of the track runs along it"},
			           {1, "z", "The z axis of the model runs along the track"},
			           {2, "x", "The x axis of the model runs along the track"}});
			ImGui::EndTable();
		}
		toggle_chips("bendturned", {{STR_C("Turned around"), &tool.turned, "The model turned end for end: its front faces the other way along the track"}});
		render_bend_anchors();
		ImGui::TreePop();
	}
	ImGui::PopID();
}

// draws controls for the model selected in the scenery, which isn't bent yet, with the tracks by it found already
void editor_mode::render_bend_source(bend_source const &Source)
{
	auto &tool{m_bend};
	if (tool.tracks.empty())
	{
		ImGui::TextColored(ui_style::Ink(ImVec4(1.0f, 0.6f, 0.3f, 1.0f)), STR_C("No track within %.0f m of the model"), kBendReach);
		return;
	}
	tool.track = std::clamp(tool.track, 0, static_cast<int>(tool.tracks.size()) - 1);
	render_bend_source_track();
	if (platform_model(Source.file))
		platform_distance();
	auto const bend{ImGui::Button(ui::with_key(STR_C("Bend it along the track"), editor_commands::command::bend_along), ImVec2(-FLT_MIN, ImGui::GetFrameHeight() * 1.3f))};
	if (ImGui::IsItemHovered())
		ImGui::SetTooltip("%s", STR_C("The model stays where it stands and bends with the track; Ctrl+Z gives it back"));
	render_bend_source_settings();
	if (auto const signature{format("%p %d %d %d %d %d %d %.4f %.4f %.4f %.3f", tool.tracks_for, tool.track, tool.axis, tool.turned ? 1 : 0, tool.along_anchor, tool.side_anchor, tool.height_anchor, tool.point.x, tool.point.y, tool.point.z, EditorSettings.platform_edge())}; signature != tool.signature)
	{
		tool.signature = signature;
		tool.marker_valid = false;
		sweep_node::state state;
		std::vector<TTrack *> tracks;
		bend_definition(Source, *tool.tracks[tool.track].first, state, tracks);
	}
	if (bend)
		bend_selection();
}

// draws the bent models there are by the track, or by the camera with no track selected
void editor_mode::render_bend_nearby(TTrack const *Track)
{
	auto &tool{m_bend};
	auto const nearby{Track != nullptr ? sweeps_near(*Track) : std::vector<sweep_node *>{}};
	auto const listed{bent_models(Track, nearby)};
	if (listed.empty())
		return;
	ImGui::Separator();
	ImGui::TextDisabled("%s", Track != nullptr ? STR_C("Bent models by this track:") : STR_C("Bent models nearby:"));
	for (auto const &[innerSweep, distance] : listed)
	{
		ImGui::PushID(innerSweep);
		if (ImGui::Selectable(format("%s  %s, %.0f m", innerSweep->name().c_str(), innerSweep->definition().model.c_str(), innerSweep->end() - innerSweep->start()).c_str(), false))
		{
			tool.edited = innerSweep;
			tool.picking = false;
		}
		item_tooltip("Click: this bent model is taken up for a change");
		ImGui::PopID();
	}
}

void editor_mode::render_bend_new(TTrack const *Track)
{
	bool newmodel{false};
	if (Track != nullptr)
	{
		newmodel = ImGui::TreeNodeEx(STR_C("New model along the selected track"));
		item_tooltip("A model from the models folder bent along the selected track or repeated along it, without placing it first");
	}
	if (newmodel)
	{
		m_sweep.open = true;
		render_sweep_ui();
		ImGui::TreePop();
	}
	else
		m_sweep.open = false;
}

void editor_mode::render_bend()
{
	auto &tool{m_bend};
	if (tool.edited != nullptr && tool.edited->m_editorremoved)
		tool.edited = nullptr;
	ImGui::PushID("bend");
	if (auto *sweep{tool.edited})
		render_bend_edited(*sweep);
	else
	{
		if (bend_source source; bend_source_of_selection(source))
		{
			void const *key{source.model != nullptr ? static_cast<void const *>(source.model) : reinterpret_cast<void const *>(static_cast<std::uintptr_t>(source.instance))};
			bend_find_tracks(glm::dvec3(source.transform[3]), key);
			ImGui::Text("%s", source.file.c_str());
			render_bend_source(source);
		}
		else
		{
			tool.marker_valid = false;
			tool.picking = false;
			ImGui::TextDisabled("%s", STR_C("Select a model by a track, or click a bent one"));
		}
		auto const *track{selected_track()};
		render_bend_nearby(track);
		render_bend_new(track);
	}
	if (false == tool.status.empty())
		ImGui::TextWrapped("%s", tool.status.c_str());
	ImGui::PopID();
}

namespace
{

template <typename Tool>
void drawBendEnds(Tool const &tool, std::array<glm::dvec3, 2> const &ends, screen_projection const &projection, ImDrawList *drawlist)
{
	for (int i = 0; i < 2; ++i)
	{
		ImVec2 end;
		if (false == projection.project(ends[i], end))
			continue;
		auto const lit{tool.over_end == i + 1 || tool.dragging == i + 4};
		drawlist->AddRectFilled(ImVec2(end.x - 7.0f, end.y - 7.0f), ImVec2(end.x + 7.0f, end.y + 7.0f), lit ? IM_COL32(255, 190, 60, 230) : IM_COL32(255, 160, 40, 150));
		drawlist->AddRect(ImVec2(end.x - 7.0f, end.y - 7.0f), ImVec2(end.x + 7.0f, end.y + 7.0f), IM_COL32(255, 160, 40, 255), 0.0f, 0, 2.0f);
	}
}

template <typename Tool>
void drawBendLabel(Tool const &tool)
{
	auto const &io{ImGui::GetIO()};
	auto *foreground{ImGui::GetForegroundDrawList(ImGui::GetMainViewport())};
	auto const labelsize{ImGui::CalcTextSize(tool.label.c_str())};
	auto const detailsize{tool.details.empty() ? ImVec2(0.0f, 0.0f) : ImGui::CalcTextSize(tool.details.c_str())};
	ImVec2 const size{std::max(labelsize.x, detailsize.x), labelsize.y + (tool.details.empty() ? 0.0f : detailsize.y + 4.0f)};
	ImVec2 position{io.MousePos.x + 18.0f, io.MousePos.y + 18.0f};
	position.x = std::min(position.x, io.DisplaySize.x - size.x - 10.0f);
	position.y = std::min(position.y, io.DisplaySize.y - size.y - 10.0f);
	foreground->AddRectFilled(ImVec2(position.x - 6.0f, position.y - 4.0f), ImVec2(position.x + size.x + 6.0f, position.y + size.y + 4.0f), IM_COL32(0, 0, 0, 170), 4.0f);
	foreground->AddText(position, IM_COL32(40, 220, 255, 255), tool.label.c_str());
	if (false == tool.details.empty())
		foreground->AddText(ImVec2(position.x, position.y + labelsize.y + 4.0f), IM_COL32(255, 255, 255, 235), tool.details.c_str());
}

} // namespace

void editor_mode::draw_bend_overlay() const
{
	auto const &tool{m_bend};
	if (false == tool.label.empty())
	{
		drawBendLabel(tool);
	}
	if (auto const *model{dynamic_cast<TAnimModel const *>(m_node)}; model != nullptr && tool.edited == nullptr && false == tool.tracks.empty() && tool.tracks_for == static_cast<void const *>(model))
	{
		screen_projection const projection;
		ImVec2 at;
		if (projection.project(model->location(), at))
		{
			auto const text{format(STR_C("%s: bend along %s"), editor_commands::key_text(editor_commands::command::bend_along), name_of(*tool.tracks[std::clamp(tool.track, 0, static_cast<int>(tool.tracks.size()) - 1)].first).c_str())};
			auto *foreground{ImGui::GetForegroundDrawList(ImGui::GetMainViewport())};
			auto const size{ImGui::CalcTextSize(text.c_str())};
			foreground->AddRectFilled(ImVec2(at.x + 10.0f, at.y - size.y - 14.0f), ImVec2(at.x + size.x + 22.0f, at.y - 6.0f), IM_COL32(0, 0, 0, 150), 4.0f);
			foreground->AddText(ImVec2(at.x + 16.0f, at.y - size.y - 10.0f), IM_COL32(40, 220, 255, 255), text.c_str());
		}
	}
	screen_projection const projection;
	auto *drawlist{ImGui::GetBackgroundDrawList(ImGui::GetMainViewport())};
	// the ends of the model: dragged, it grows along the tracks joined there
	if (tool.edited != nullptr && false == tool.edited->m_editorremoved)
	{
		auto const ends{bend_ends(*tool.edited)};
		drawBendEnds(tool, ends, projection, drawlist);
	}
	glm::dvec3 marker;
	if (tool.edited != nullptr && false == tool.edited->m_editorremoved)
		marker = bend_marker(*tool.edited);
	else if (tool.marker_valid)
		marker = tool.marker;
	else
		return;
	ImVec2 screen;
	if (false == projection.project(marker, screen))
		return;
	if (tool.over_marker || (tool.dragging != 0 && tool.dragging < 4))
		drawlist->AddCircleFilled(screen, 9.0f, IM_COL32(40, 220, 255, 120), 16);
	drawlist->AddCircle(screen, 9.0f, IM_COL32(40, 220, 255, 255), 16, 2.5f);
	drawlist->AddLine(ImVec2(screen.x - 14.0f, screen.y), ImVec2(screen.x + 14.0f, screen.y), IM_COL32(40, 220, 255, 255), 2.0f);
	drawlist->AddLine(ImVec2(screen.x, screen.y - 14.0f), ImVec2(screen.x, screen.y + 14.0f), IM_COL32(40, 220, 255, 255), 2.0f);
}

bool editor_mode::bend_drag_start(int const Mods)
{
	auto const &tool{m_bend};
	auto const *sweep{tool.edited};
	if (sweep == nullptr || sweep->m_editorremoved || ImGui::GetIO().WantCaptureMouse)
		return false;
	auto const marker{bend_marker(*sweep)};
	screen_projection const projection;
	auto const &mouse{ImGui::GetIO().MousePos};
	auto const close_to = [&](glm::dvec3 const &Point, float const Reach) {
		ImVec2 screen;
		return projection.project(Point, screen) && (mouse.x - screen.x) * (mouse.x - screen.x) + (mouse.y - screen.y) * (mouse.y - screen.y) <= Reach * Reach;
	};
	auto const ends{bend_ends(*sweep)};
	if (close_to(marker, 18.0f))
	{
		int dragKind{1};
		if ((Mods & GLFW_MOD_SHIFT) != 0)
			dragKind = 2;
		else if ((Mods & GLFW_MOD_CONTROL) != 0)
			dragKind = 3;
		bend_drag_begin(dragKind);
	}
	else if (close_to(ends[1], 14.0f))
		bend_drag_begin(5);
	else if (close_to(ends[0], 14.0f))
		bend_drag_begin(4);
	else
		return false;
	return true;
}

namespace
{

double const kBendDragStep{0.01}; // m, a dragged model is moved and lifted by whole steps

double drag_snapped(double const Value)
{
	return std::round(Value / kBendDragStep) * kBendDragStep;
}

}

// finds the handle of the model which is under the cursor
void editor_mode::bend_hover_handles(sweep_node const &Sweep)
{
	auto &tool{m_bend};
	auto const &io{ImGui::GetIO()};
	screen_projection const projection;
	auto const close_to = [&](glm::dvec3 const &Point, float const Reach) {
		ImVec2 screen;
		return projection.project(Point, screen) && (io.MousePos.x - screen.x) * (io.MousePos.x - screen.x) + (io.MousePos.y - screen.y) * (io.MousePos.y - screen.y) < Reach * Reach;
	};
	tool.over_marker = close_to(bend_marker(Sweep), 14.0f);
	auto const ends{bend_ends(Sweep)};
	if (tool.over_marker)
		return;
	if (close_to(ends[1], 12.0f))
		tool.over_end = 2;
	else if (close_to(ends[0], 12.0f))
		tool.over_end = 1;
}

// finds what's under the cursor, with a hint for what a press does there
void editor_mode::bend_hover()
{
	auto &tool{m_bend};
	if (tool.picking)
	{
		tool.label = STR("Click: the reference point, where it lands on the model");
		return;
	}
	if (auto const *sweep{tool.edited}; sweep != nullptr && false == sweep->m_editorremoved)
		bend_hover_handles(*sweep);
	if (tool.over_marker)
	{
		tool.label = STR("Drag: along the track and aside");
		tool.details = STR("Shift: height   Ctrl: only along the track");
	}
	else if (tool.over_end != 0)
	{
		tool.label = STR("Drag: the end of the model, on along the tracks joined there");
		tool.details = STR("At a switch it takes the way you drag it to");
	}
	else if (ui()->mode() == nodebank_panel::MODIFY && m_input.mouse.button(GLFW_MOUSE_BUTTON_RIGHT) != GLFW_PRESS)
	{
		tool.hover = sweep_under(Global.pCamera.Pos + GfxRenderer->Mouse_Position());
		if (tool.hover != nullptr && tool.hover != tool.edited)
		{
			tool.label = STR("Click: edit the bent model");
			tool.details = format("%s  %s, %.1f m", tool.hover->name().c_str(), tool.hover->definition().model.c_str(), tool.hover->distance_at(tool.hover->end()) - tool.hover->distance_at(tool.hover->start()));
		}
	}
}

// the drag of the model is over: what it changed goes to the history
void editor_mode::bend_drag_finish(sweep_node &Sweep)
{
	auto &tool{m_bend};
	tool.dragging = 0;
	tool.drag_label.clear();
	tool.drag_line.reset();
	if (Sweep.definition() == tool.drag_state)
		return;
	// the paths the copies no longer reach left out of the line
	auto trimmed{Sweep.definition()};
	trim_line(trimmed);
	if (false == (trimmed == Sweep.definition()))
		Sweep.define(trimmed);
	EditorSnapshot snap;
	snap.action = EditorSnapshot::Action::Other;
	snap.node_name = Sweep.name();
	snap.sweeps.emplace_back(&Sweep, tool.drag_state);
	trim_history();
	m_history.push_back(std::move(snap));
	g_redo.clear();
	Sweep.mark_dirty();
	sweep_relink(Sweep);
	tool.status.clear();
}

// moves the dragged end of the model to the cursor. returns: false if the cursor points at no place for it
bool editor_mode::bend_drag_end(sweep_node::state &State)
{
	auto &tool{m_bend};
	screen_projection const projection;
	glm::dvec3 point;
	if (false == projection.on_level(ImGui::GetIO().MousePos, tool.drag_anchor.y, point))
		return false;
	tool.drag_label = format(STR_C("%.1f m long"), bend_end_to(tool.dragging == 5, point, State));
	return true;
}

// moves the model up or down after the cursor. returns: false if the cursor points at no height
bool editor_mode::bend_drag_lift(sweep_node::state &State)
{
	auto &tool{m_bend};
	screen_projection const projection;
	glm::dvec3 origin;
	glm::dvec3 direction;
	projection.ray(ImGui::GetIO().MousePos, origin, direction);
	glm::dvec3 normal{Global.pCamera.Pos.x - tool.drag_anchor.x, 0.0, Global.pCamera.Pos.z - tool.drag_anchor.z};
	if (glm::length(normal) < 1e-6)
		return false;
	normal = glm::normalize(normal);
	auto const facing{glm::dot(direction, normal)};
	if (std::abs(facing) < 1e-6)
		return false;
	auto const hit{origin + direction * (glm::dot(tool.drag_anchor - origin, normal) / facing)};
	State.height = kRailTop + drag_snapped(tool.drag_state.height - kRailTop + hit.y - tool.drag_anchor.y);
	tool.drag_label = format(STR_C("%.2f m over the rail head"), State.height - kRailTop);
	return true;
}

// moves the model along the track after the cursor, and aside from it unless it's held at its distance.
// returns: false if the cursor points at no place for it
bool editor_mode::bend_drag_along(sweep_node::state &State)
{
	auto &tool{m_bend};
	screen_projection const projection;
	glm::dvec3 point;
	if (false == projection.on_level(ImGui::GetIO().MousePos, tool.drag_anchor.y, point))
		return false;
	auto const shift{drag_snapped(distance_of(*tool.drag_line, point) - tool.drag_station)};
	// beyond the ends of its line it goes on along the tracks joined there
	span_over(State, tool.drag_first + shift, tool.drag_last + shift, nullptr, tool.drag_line.get());
	if (tool.dragging == 1)
	{
		// aside from the track the model is dragged along, in the line it's on now
		scene::node_data data;
		sweep_node line{data};
		line.define(State);
		double lateral;
		auto const at{line.frame_at(line.project(point, lateral))};
		State.lateral = drag_snapped(lateral - line.setback(at));
		if (std::abs(State.lateral) < kBendDragStep)
			State.lateral = std::copysign(kBendDragStep, tool.drag_state.lateral);
		tool.drag_label = format(STR_C("%.2f m from the track, %+.2f m along"), std::abs(State.lateral), shift);
	}
	else
		tool.drag_label = format(STR_C("%+.2f m along the track"), shift);
	return true;
}

void editor_mode::bend_drag_update()
{
	auto &tool{m_bend};
	tool.label.clear();
	tool.details.clear();
	tool.hover = nullptr;
	tool.over_marker = false;
	tool.over_end = 0;
	auto const &io{ImGui::GetIO()};
	if (auto *model{dynamic_cast<TAnimModel *>(m_node)}; model != nullptr && tool.edited == nullptr && false == model->from_template() && scene::Layers.editable(model))
		bend_find_tracks(model->location(), model);
	if (tool.dragging == 0 && false == io.WantCaptureMouse)
		bend_hover();
	if (tool.dragging == 0)
		return;
	if (false == tool.drag_label.empty())
		tool.label = tool.drag_label;
	auto *sweep{tool.edited};
	if (sweep == nullptr || sweep->m_editorremoved)
	{
		tool.dragging = 0;
		return;
	}
	if (false == ImGui::GetIO().MouseDown[0])
	{
		bend_drag_finish(*sweep);
		return;
	}
	if (tool.drag_line == nullptr)
	{
		tool.dragging = 0;
		return;
	}
	auto state{tool.drag_state};
	bool dragged{false};
	if (tool.dragging == 4 || tool.dragging == 5)
		dragged = bend_drag_end(state);
	else if (tool.dragging == 2)
		dragged = bend_drag_lift(state);
	else
		dragged = bend_drag_along(state);
	if (dragged && false == (state == sweep->definition()))
		sweep->define(state);
}

sweep_node *editor_mode::sweep_under(glm::dvec3 const &Point) const
{
	sweep_node *best{nullptr};
	auto bestdistance{std::numeric_limits<double>::max()};
	for (auto *sweep : simulation::Sweeps.sequence())
	{
		if (sweep == nullptr || sweep->m_editorremoved)
			continue;
		auto const &state{sweep->definition()};
		if (plan_distance(Point, sweep->location()) > 0.5 * sweep->length() + std::abs(state.lateral) + 30.0)
			continue;
		double lateral;
		auto const station{sweep->project(Point, lateral)};
		if (station < sweep->start() - 0.5 || station > sweep->end() + 0.5)
			continue;
		glm::dvec3 low;
		glm::dvec3 high;
		glm::dvec3 shift;
		if (false == sweep->bounds(low, high, shift))
			continue;
		auto const at{sweep->frame_at(station)};
		auto const across{lateral - state.lateral - sweep->setback(at) - shift.y};
		if (auto const up{Point.y - at.position.y - state.height - sweep->rise(at) - shift.z}; across < low.y - 0.3 || across > high.y + 0.3 || up < low.z - 0.3 || up > high.z + 0.3)
			continue;
		auto const distance{std::abs(across - 0.5 * (low.y + high.y))};
		if (distance < bestdistance)
		{
			bestdistance = distance;
			best = sweep;
		}
	}
	return best;
}

bool editor_mode::bend_click()
{
	auto &tool{m_bend};
	if (tool.hover == nullptr || tool.hover == tool.edited || tool.over_marker)
		return false;
	tool.edited = tool.hover;
	tool.picking = false;
	tool.signature.clear();
	m_node = nullptr;
	m_dragging = false;
	select_include(0);
	ui()->set_node(nullptr);
	ui()->expand_bend();
	return true;
}

bool editor_mode::bend_shortcut()
{
	auto const &tool{m_bend};
	bend_source source;
	if (false == bend_source_of_selection(source))
		return false;
	void const *key{source.model != nullptr ? static_cast<void const *>(source.model) : reinterpret_cast<void const *>(static_cast<std::uintptr_t>(source.instance))};
	bend_find_tracks(glm::dvec3(source.transform[3]), key);
	if (tool.tracks.empty())
	{
		ui()->set_status(format(STR_C("No track within %.0f m of the model"), kBendReach), true);
		return true;
	}
	bend_selection();
	ui()->expand_bend();
	return true;
}
