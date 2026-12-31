/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// All the tracks seen on the aerial photo in the part of the map in the view, laid at a click: found (editor/editorPhotoSearch), laid on a
// network beside (editor/editorPhotoLay), both on a thread of their own, shown over the map, and taken into the scenery as one step to undo.

#include "stdafx.h"
#include "application/editormode.h"
#include "application/editorflow.h"
#include "application/editormodemodel.h"
#include "application/editormodeshared.h"
#include "application/editormodetrackshared.h"
#include "application/editorprojection.h"
#include "application/editoruilayer.h"
#include "editor/editorFormat.hpp"
#include "editor/editorPhotoSearch.hpp"
#include "editor/editorSettings.hpp"

#include "utilities/Globals.h"
#include "utilities/Logs.h"
#include "utilities/translation.h"

#include "imgui/imgui.h"

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <functional>
#include <future>
#include <limits>
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <utility>
#include <vector>

namespace
{

constexpr double kWidest{6000.0}; // m, a longer or a wider view is too much at once
constexpr double kLargest{12.0e6}; // sq m
constexpr double kTile{256.0}; // m, of the photo
constexpr double kTilesMost{96.0}; // kept in the memory, 16 MB each: with fewer than the area takes they're read again and again
constexpr int kSearchThreads{4};
constexpr double kSampled{2.0}; // m between the points of the preview
constexpr double kThereAlready{0.3}; // the share of a track lying on the tracks of the scenery it's one of them from

// a line of the network laid, as it's shown over the map
struct shown_line
{
	std::vector<glm::dvec3> points;
	bool turnout{false};
};

std::vector<shown_line> shown_lines(layout::network const &Before, layout::network const &After)
{
	std::vector<shown_line> result;
	for (auto const &[id, line] : After.lines())
	{
		if (Before.find(id) != nullptr || false == line.solved.valid())
			continue;
		shown_line one;
		one.turnout = line.turnout != layout::turnout_id::none;
		auto const from{After.find(line.start)->position.y};
		auto const to{After.find(line.end)->position.y};
		auto const steps{std::max(1, static_cast<int>(std::ceil(line.solved.length / kSampled)))};
		for (int i = 0; i <= steps; ++i)
		{
			auto const part{static_cast<double>(i) / steps};
			auto const at{line.solved.position(part * line.solved.length)};
			one.points.emplace_back(at.x, std::lerp(from, to, part), at.y);
		}
		result.push_back(std::move(one));
	}
	return result;
}

// the tracks which lie in the scenery already are taken out of the ones found: how many. The turnouts where a new track leaves one of them,
// or one of them a new track, go to the ones left to be laid by hand
std::size_t leave_out_laid(photo_lay::found &Found, std::function<bool(glm::dvec2 const &, glm::dvec2 const &)> const &Laid, std::vector<photo_lay::left_out> &Left)
{
	std::size_t result{0};
	for (auto &track : Found.tracks)
	{
		auto const there{std::ranges::count_if(track.axis, [&Laid](photo_follow::point const &Point) { return Laid(Point.position, Point.direction); })};
		if (static_cast<double>(there) <= kThereAlready * static_cast<double>(track.axis.size()))
			continue;
		// a track of no points is none: the numbers of the others stay
		track.axis.clear();
		++result;
	}
	auto const there = [&Found](int const Track) { return Track >= 0 && Found.tracks[Track].axis.empty(); };
	std::erase_if(Found.turnouts, [&there, &Left](photo_auto::turnout const &Turnout) {
		if (there(Turnout.main) != there(Turnout.branch))
			Left.emplace_back(Turnout.main, Turnout.branch, Turnout.branch_start, Turnout.tip, "one of its tracks is in the scenery already");
		return there(Turnout.main) || there(Turnout.branch);
	});
	// a slip goes onto its main track: with that there already it's left as well, unless all of it is there
	std::erase_if(Found.slips, [&there, &Left](photo_auto::slip const &Slip) {
		auto const fresh = [&there](int const Track) { return Track >= 0 && false == there(Track); };
		if (there(Slip.main) && (fresh(Slip.before) || fresh(Slip.after)))
			Left.emplace_back(Slip.main, -1, true, Slip.middle, "one of its tracks is in the scenery already");
		return there(Slip.main);
	});
	return result;
}

// the plane of one grade along the way which lies nearest to the points of the ground
photo_lay::height plane_through(std::vector<glm::dvec3> const &Ground, glm::dvec2 const &Way)
{
	if (Ground.empty())
		return {};
	auto const along = [&Way](glm::dvec3 const &Point) { return Point.x * Way.x + Point.z * Way.y; };
	auto middle{0.0};
	auto height{0.0};
	for (auto const &point : Ground)
	{
		middle += along(point) / static_cast<double>(Ground.size());
		height += point.y / static_cast<double>(Ground.size());
	}
	auto rise{0.0};
	auto spread{0.0};
	for (auto const &point : Ground)
	{
		auto const on{along(point) - middle};
		rise += on * (point.y - height);
		spread += on * on;
	}
	auto const grade{spread > 0.0 ? rise / spread : 0.0};
	return [Way, middle, height, grade](glm::dvec2 const &Point) { return height + grade * (glm::dot(Point, Way) - middle); };
}

} // namespace

struct editor_mode::photo_tracks
{
	enum class phase
	{
		searching,
		laying,
		ready
	};
	// what the thread and the editor both hold
	struct work
	{
		std::atomic<double> done{0.0};
		std::atomic<bool> stopped{false};
		std::shared_ptr<editor_orthophoto::grey_reader> photo;
		photo_lay::progress progress()
		{
			return [this](double const Done) {
				done = Done;
				return false == stopped;
			};
		}
		void stop()
		{
			stopped = true;
			if (photo != nullptr)
				photo->stop();
		}
	};
	phase now{phase::searching};
	photo_search::area area;
	std::shared_ptr<work> under_way{std::make_shared<work>()};
	std::future<photo_lay::found> search;
	std::future<photo_lay::result> laying;
	photo_lay::found found;
	std::size_t there_already{0};
	std::vector<photo_lay::left_out> at_there; // the turnouts by the tracks there already
	photo_lay::height height;
	// the network the tracks were laid on: another one since, and they're laid anew before they're taken over
	layout::network base;
	photo_lay::result laid;
	std::vector<shown_line> lines;
	bool left_open{false};
	std::chrono::steady_clock::time_point began{std::chrono::steady_clock::now()};

	photo_tracks() = default;
	photo_tracks(photo_tracks const &) = delete;
	photo_tracks &operator=(photo_tracks const &) = delete;
	~photo_tracks()
	{
		under_way->stop();
		if (search.valid())
			search.wait();
		if (laying.valid())
			laying.wait();
	}
};

void editor_mode::photo_tracks_deleter::operator()(photo_tracks *Tracks) const
{
	delete Tracks; // NOSONAR: the deleter of the unique_ptr
}

std::string editor_mode::photo_tracks_refusal() const
{
	if (false == Global.EditorOrtho)
		return STR("Switch to the top view first: the tracks are looked for in the part of the map you see");
	if (false == m_orthophoto.enabled())
		return STR("Turn the aerial photo on first");
	if (false == model_taken())
		return EditorSettings.model_editing() ? STR("Open the scenery again: Editing on the model takes effect then, and these tracks are laid on it")
		                                      : STR("Turn on \"Editing on the model\" in the settings of the editor and open the scenery again: these tracks are laid on the model");
	if (false == model_on())
	{
		// a scenery in the text format say
		auto const error{model_error()};
		return error.empty() ? STR("The model of the tracks of this scenery couldn't be opened, and these tracks are laid on it") : error;
	}
	auto const size{glm::dvec2{editor_ui::view_max() - editor_ui::view_min()} * view_metres_per_pixel()};
	if (std::max(size.x, size.y) > kWidest || size.x * size.y > kLargest)
		return STR("Zoom in: at most 6 km of the map at once");
	return {};
}

void editor_mode::photo_tracks_start()
{
	// the map between the panels, not what's under them
	auto const from{editor_ui::view_min()};
	auto const to{editor_ui::view_max()};
	screen_projection const projection;
	glm::dvec2 low{std::numeric_limits<double>::max()};
	glm::dvec2 high{std::numeric_limits<double>::lowest()};
	for (auto const &corner : {ImVec2{from.x, from.y}, ImVec2{to.x, from.y}, ImVec2{from.x, to.y}, ImVec2{to.x, to.y}})
		if (glm::dvec3 point; projection.on_level(corner, 0.0, point))
		{
			low = glm::min(low, glm::dvec2{point.x, point.z});
			high = glm::max(high, glm::dvec2{point.x, point.z});
		}
	if (low.x < high.x && low.y < high.y)
		photo_tracks_start(low, high);
}

void editor_mode::photo_tracks_start(glm::dvec2 const &Low, glm::dvec2 const &High)
{
	if (false == model_on())
		return;
	m_photo_tracks.reset(new photo_tracks{}); // NOSONAR: a unique_ptr with a deleter of its own has no make function
	auto &tracks{*m_photo_tracks};
	tracks.area = {Low, High};
	// the tiles of the area and the ones its edge reaches into
	auto const size{(High - Low) / kTile + glm::dvec2{2.0}};
	tracks.under_way->photo = m_orthophoto.reader(static_cast<std::size_t>(std::clamp(std::ceil(size.x) * std::ceil(size.y), 4.0, kTilesMost)));
	photo_search::settings settings;
	settings.rails = photo_rails();
	settings.threads = kSearchThreads;
	settings.stopped = [work = tracks.under_way] { return work->stopped.load(); };
	WriteLog(format("Editor: the tracks of the photo looked for from %.0f %.0f to %.0f %.0f", Low.x, Low.y, High.x, High.y));
	tracks.search = std::async(std::launch::async, [work = tracks.under_way, area = tracks.area, settings] {
		auto const source = [photo = work->photo](glm::dvec2 const &Centre, double const Half) { return photo->patch(Centre, Half, true); };
		return photo_search::find(source, area, settings, work->progress());
	});
}

void editor_mode::photo_tracks_lay()
{
	auto &tracks{*m_photo_tracks};
	tracks.now = photo_tracks::phase::laying;
	tracks.base = model().session.network();
	tracks.lines.clear();
	tracks.under_way = std::make_shared<photo_tracks::work>();
	tracks.laying = std::async(std::launch::async, [work = tracks.under_way, network = tracks.base, found = tracks.found, height = tracks.height] { return photo_lay::lay(network, found, height, work->progress()); });
}

void editor_mode::photo_tracks_update(bool const Wait)
{
	if (m_photo_tracks == nullptr)
		return;
	auto &tracks{*m_photo_tracks};
	auto const done = [Wait](auto &Future) {
		if (false == Future.valid())
			return false;
		if (Wait)
			Future.wait();
		return Future.wait_for(std::chrono::seconds{0}) == std::future_status::ready;
	};
	if (tracks.now == photo_tracks::phase::searching && done(tracks.search))
	{
		tracks.found = tracks.search.get();
		WriteLog(format("Editor: %zu tracks and %zu turnouts seen on the photo, %.0f s", tracks.found.tracks.size(), tracks.found.turnouts.size(), std::chrono::duration<double>(std::chrono::steady_clock::now() - tracks.began).count()));
		tracks.there_already = leave_out_laid(tracks.found, laid_tracks_test(), tracks.at_there);
		photo_auto::track const *longest{nullptr};
		for (auto const &track : tracks.found.tracks)
			if (track.axis.size() > 1 && (longest == nullptr || track.length() > longest->length()))
				longest = &track;
		if (longest == nullptr)
		{
			m_lay.status = tracks.there_already > 0 ? STR("All the tracks seen on the photo here are in the scenery already") : STR("No track found on the photo in this part of the map");
			m_lay.status_time = ImGui::GetTime();
			m_photo_tracks.reset();
			return;
		}
		// one grade for all of them: the one the ground has along the longest track
		std::vector<glm::dvec3> ground;
		for (std::size_t i = 0; i < longest->axis.size(); i += 4)
			ground.push_back(lay_bed({longest->axis[i].position.x, 0.0, longest->axis[i].position.y}));
		tracks.height = plane_through(ground, glm::normalize(longest->axis.back().position - longest->axis.front().position));
		photo_tracks_lay();
	}
	if (tracks.now == photo_tracks::phase::laying && done(tracks.laying))
	{
		tracks.laid = tracks.laying.get();
		auto const slips{static_cast<std::size_t>(std::ranges::count(tracks.at_there, -1, &photo_lay::left_out::branch))};
		tracks.laid.told.slips += slips;
		tracks.laid.told.turnouts += tracks.at_there.size() - slips;
		tracks.laid.told.left.insert(tracks.laid.told.left.end(), tracks.at_there.begin(), tracks.at_there.end());
		tracks.lines = shown_lines(tracks.base, tracks.laid.network);
		tracks.now = photo_tracks::phase::ready;
		auto const &told{tracks.laid.told};
		WriteLog(format("Editor: the tracks of the photo: %zu of %zu laid, turnouts %zu of %zu, slips %zu of %zu, %zu there already, %.0f s", told.laid, told.tracks, told.turnouts_laid, told.turnouts, told.slips_laid, told.slips, tracks.there_already,
		                std::chrono::duration<double>(std::chrono::steady_clock::now() - tracks.began).count()));
		for (auto const &one : told.left)
			WriteLog(format("Editor: a turnout of the photo not laid at %.1f %.1f: %s", one.place.x, one.place.y, one.why.c_str()));
	}
}

bool editor_mode::photo_tracks_accept()
{
	if (m_photo_tracks == nullptr || m_photo_tracks->now != photo_tracks::phase::ready)
		return false;
	auto &session{model().session};
	std::set<layout::line_id> changed;
	std::set<layout::line_id> removed;
	project::differences(m_photo_tracks->base, session.network(), changed, removed);
	if (false == changed.empty() || false == removed.empty() || false == (m_photo_tracks->base.handed() == session.network().handed()))
	{
		// tracks edited meanwhile: laid once more, on the ones there are now
		photo_tracks_lay();
		return false;
	}
	auto const told{m_photo_tracks->laid.told};
	auto const before{session.network()};
	auto const applied{session.adopt("tracks of the photo", m_photo_tracks->laid.network)};
	m_photo_tracks.reset();
	if (false == applied.outcome.done)
		return false;
	model_context const context;
	auto const created{model_tracks_after(applied.token, before, applied.changed, applied.removed, context)};
	m_lay.status = format(STR_C("Laid from the photo: %zu tracks, %zu turnouts. Ctrl+Z takes them all back"), told.laid, told.turnouts_laid + told.slips_laid);
	m_lay.status_time = ImGui::GetTime();
	WriteLog(format("Editor: %zu tracks of the scenery made from the photo", created.size()));
	return true;
}

void editor_mode::photo_tracks_drop()
{
	m_photo_tracks.reset();
}

bool editor_mode::photo_tracks_enter()
{
	if (m_photo_tracks == nullptr)
		return false;
	photo_tracks_accept();
	return true;
}

bool editor_mode::photo_tracks_escape()
{
	if (m_photo_tracks == nullptr)
		return false;
	photo_tracks_drop();
	return true;
}

void editor_mode::draw_photo_tracks() const
{
	if (m_photo_tracks == nullptr)
		return;
	auto const &tracks{*m_photo_tracks};
	screen_projection const projection;
	auto *drawlist{ImGui::GetBackgroundDrawList(ImGui::GetMainViewport())};
	auto const &[low, high]{tracks.area};
	std::array<glm::dvec3, 5> const frame{{{low.x, 0.0, low.y}, {high.x, 0.0, low.y}, {high.x, 0.0, high.y}, {low.x, 0.0, high.y}, {low.x, 0.0, low.y}}};
	for (std::size_t i = 1; i < frame.size(); ++i)
		projection.line(drawlist, frame[i - 1], frame[i], IM_COL32(255, 255, 255, 150), 1.5f);
	for (auto const &line : tracks.lines)
		for (std::size_t i = 1; i < line.points.size(); ++i)
			projection.line(drawlist, line.points[i - 1], line.points[i], line.turnout ? IM_COL32(110, 230, 120, 255) : IM_COL32(80, 210, 255, 255), 2.5f);
	for (auto const &one : tracks.laid.told.left)
		if (ImVec2 at; tracks.now == photo_tracks::phase::ready && projection.project({one.place.x, 0.0, one.place.y}, at))
			drawlist->AddCircle(at, 9.0f, IM_COL32(255, 150, 60, 255), 16, 2.5f);
}

void editor_mode::render_photo_tracks()
{
	if (m_photo_tracks == nullptr)
	{
		auto const refusal{photo_tracks_refusal()};
		ImGui::BeginDisabled(false == refusal.empty());
		auto const start{ImGui::Button(STR_C("All tracks in the view"))};
		ImGui::EndDisabled();
		if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
			ImGui::SetTooltip("%s", refusal.empty() ? STR_C("Finds the tracks and the turnouts on the photo in the part of the map you see and shows them; nothing is laid until you say so. A station takes a minute or two") : refusal.c_str());
		if (start)
			photo_tracks_start();
		return;
	}
	auto &tracks{*m_photo_tracks};
	if (tracks.now != photo_tracks::phase::ready)
	{
		auto const searching{tracks.now == photo_tracks::phase::searching};
		editor_flow::step_line(searching ? STR_C("Looking for the tracks on the photo...") : STR_C("Laying the tracks found..."), STR_C("You can go on working · Esc stops"));
		ImGui::ProgressBar(static_cast<float>(tracks.under_way->done.load()), ImVec2(-1.0f, 0.0f));
		if (ImGui::Button(STR_C("Stop")))
			photo_tracks_drop();
		return;
	}
	auto const &told{tracks.laid.told};
	editor_flow::step_line(format(STR_C("Found: %zu tracks, %zu turnouts"), told.laid, told.turnouts_laid + told.slips_laid).c_str(), STR_C("Shown on the map · Enter lays them · Esc drops them"));
	if (tracks.there_already > 0)
		ImGui::TextDisabled("%s", format(STR_P("%zu track is in the scenery already", "%zu tracks are in the scenery already", static_cast<long long>(tracks.there_already)), tracks.there_already).c_str());
	if (false == told.left.empty())
	{
		ImGui::TextWrapped("%s", format(STR_P("%zu turnout has to be added by hand: circled on the map", "%zu turnouts have to be added by hand: circled on the map", static_cast<long long>(told.left.size())), told.left.size()).c_str());
	}
	if (main_button(STR_C("Lay them  (Enter)"), ImVec2(0.0f, 0.0f)))
	{
		photo_tracks_accept();
		return;
	}
	item_tooltip("Lays the tracks shown on the map; Ctrl+Z takes them all back at once");
	ImGui::SameLine();
	if (ImGui::Button(STR_C("Drop them")))
		photo_tracks_drop();
}
