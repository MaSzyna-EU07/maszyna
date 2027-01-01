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
#include "editor/editorPhotoSewing.hpp"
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

// the tracks found so far, not laid yet
std::vector<shown_line> shown_axes(photo_lay::found const &Found)
{
	std::vector<shown_line> result;
	for (auto const &track : Found.tracks)
	{
		shown_line one;
		for (auto const &point : track.axis)
			one.points.emplace_back(point.position.x, 0.0, point.position.y);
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
		if (auto const there{std::ranges::count_if(track.axis, [&Laid](photo_follow::point const &Point) { return Laid(Point.position, Point.direction); })};
		    static_cast<double>(there) <= kThereAlready * static_cast<double>(track.axis.size()))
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
	// a whole line, searched square by square
	struct whole_line
	{
		photo_line_search::grid squares;
		photo_line_search::sewing sewn{squares};
		photo_line_search::square now;
		std::vector<photo_line_search::square> next;
		double found{0.0}; // m of tracks
	};
	phase now{phase::searching};
	std::optional<whole_line> whole;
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

std::string editor_mode::photo_tracks_refusal(bool const Whole) const
{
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
	if (Whole)
		return {};
	if (auto const size{glm::dvec2{editor_ui::view_max() - editor_ui::view_min()} * view_metres_per_pixel()}; std::max(size.x, size.y) > kWidest || size.x * size.y > kLargest)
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

void editor_mode::photo_line_start()
{
	auto const middle{(editor_ui::view_min() + editor_ui::view_max()) * 0.5f};
	screen_projection const projection;
	if (glm::dvec3 point; projection.on_level({middle.x, middle.y}, 0.0, point))
		photo_line_start({point.x, point.z});
}

void editor_mode::photo_line_start(glm::dvec2 const &Point)
{
	if (false == model_on())
		return;
	m_photo_left.clear();
	m_photo_left_shown = 0;
	m_photo_tracks.reset(new photo_tracks{}); // NOSONAR: a unique_ptr with a deleter of its own has no make function
	auto &tracks{*m_photo_tracks};
	auto &whole{tracks.whole.emplace()};
	whole.next = {whole.squares.at(Point)};
	tracks.under_way->photo = m_orthophoto.reader(static_cast<std::size_t>(kTilesMost));
	WriteLog(format("Editor: the whole line of the photo looked for from %.0f %.0f", Point.x, Point.y));
	photo_line_next();
}

void editor_mode::photo_line_next()
{
	auto &tracks{*m_photo_tracks};
	auto &whole{*tracks.whole};
	// the nearest one to the last: the view of the line grows at one place
	auto const next{std::ranges::min_element(whole.next, {}, [&whole](photo_line_search::square const &Each) { return std::abs(Each.first - whole.now.first) + std::abs(Each.second - whole.now.second); })};
	whole.now = *next;
	tracks.area = whole.squares.searched(whole.now);
	tracks.under_way->done = 0.0;
	photo_search::settings settings;
	settings.rails = photo_rails();
	settings.threads = kSearchThreads;
	settings.seeds = whole.sewn.seeds(whole.now);
	settings.stopped = [work = tracks.under_way] { return work->stopped.load(); };
	tracks.search = std::async(std::launch::async, [work = tracks.under_way, area = tracks.area, settings] {
		auto const source = [photo = work->photo](glm::dvec2 const &Centre, double const Half) { return photo->patch(Centre, Half, true); };
		return photo_search::find(source, area, settings, work->progress());
	});
}

void editor_mode::photo_line_found(photo_lay::found Found)
{
	auto &tracks{*m_photo_tracks};
	auto &whole{*tracks.whole};
	std::vector<photo_lay::left_out> at_there;
	tracks.there_already += leave_out_laid(Found, laid_tracks_test(), at_there);
	photo_line_search::tell_once(tracks.at_there, at_there);
	whole.sewn.add(whole.now, Found);
	whole.next = whole.sewn.next();
	auto const sewn{whole.sewn.result()};
	tracks.lines = shown_axes(sewn);
	whole.found = 0.0;
	for (auto const &track : sewn.tracks)
		whole.found += track.length();
	WriteLog(format("Editor: the whole line: %zu squares, %.1f km of tracks, %zu turnouts, %zu squares to go on into", whole.sewn.done().size(), 0.001 * whole.found, sewn.turnouts.size(), whole.next.size()));
	if (whole.next.empty())
		photo_line_finish();
	else
		photo_line_next();
}

void editor_mode::photo_line_finish()
{
	auto &tracks{*m_photo_tracks};
	if (tracks.search.valid())
	{
		// the square under way is given up
		tracks.under_way->stop();
		tracks.search.wait();
		tracks.search = {};
	}
	tracks.found = tracks.whole->sewn.result();
	photo_tracks_found();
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
		if (tracks.whole.has_value())
		{
			photo_line_found(tracks.search.get());
			return;
		}
		tracks.found = tracks.search.get();
		WriteLog(format("Editor: %zu tracks and %zu turnouts seen on the photo, %.0f s", tracks.found.tracks.size(), tracks.found.turnouts.size(), std::chrono::duration<double>(std::chrono::steady_clock::now() - tracks.began).count()));
		tracks.there_already = leave_out_laid(tracks.found, laid_tracks_test(), tracks.at_there);
		photo_tracks_found();
	}
	if (m_photo_tracks == nullptr || tracks.now != photo_tracks::phase::laying || false == done(tracks.laying))
		return;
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
	if (tracks.whole.has_value())
		photo_tracks_accept();
}

void editor_mode::photo_tracks_found()
{
	auto &tracks{*m_photo_tracks};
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
	auto const across{longest->axis.back().position - longest->axis.front().position};
	// a ring ends where it began
	tracks.height = plane_through(ground, glm::length(across) > 1.0 ? glm::normalize(across) : glm::dvec2{0.0, 1.0});
	photo_tracks_lay();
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
	auto const whole{m_photo_tracks->whole.has_value()};
	auto const before{session.network()};
	auto const applied{session.adopt("tracks of the photo", m_photo_tracks->laid.network)};
	m_photo_tracks.reset();
	if (false == applied.outcome.done)
		return false;
	model_context const context;
	auto const created{model_tracks_after(applied.token, before, applied.changed, applied.removed, context)};
	m_lay.status = format(STR_C("Laid from the photo: %zu tracks, %zu turnouts. Ctrl+Z takes them all back"), told.laid, told.turnouts_laid + told.slips_laid);
	m_lay.status_time = ImGui::GetTime();
	if (whole)
		m_photo_left = told.left;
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
	// a whole line is laid as far as it was found: hours of it may be behind
	if (m_photo_tracks->whole.has_value() && m_photo_tracks->now == photo_tracks::phase::searching)
		photo_line_finish();
	else
		photo_tracks_drop();
	return true;
}

void editor_mode::draw_photo_tracks() const
{
	for (std::size_t i = 0; i < m_photo_left.size(); ++i)
		if (ImVec2 at; screen_projection{}.project({m_photo_left[i].place.x, 0.0, m_photo_left[i].place.y}, at))
			ImGui::GetBackgroundDrawList(ImGui::GetMainViewport())->AddCircle(at, i + 1 == m_photo_left_shown ? 14.0f : 9.0f, IM_COL32(255, 150, 60, 255), 16, 2.5f);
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
	if (m_photo_tracks == nullptr && false == Global.EditorOrtho)
	{
		if (main_button(STR_C("Look from above"), ImVec2(-1.0f, tall_button_height())))
			toggle_ortho();
		item_tooltip("The tracks can be found on the photo by themselves, in the part of the map you see from above");
		return;
	}
	if (m_photo_tracks == nullptr)
	{
		auto const refusal{photo_tracks_refusal()};
		ImGui::BeginDisabled(false == refusal.empty());
		auto const start{main_button(STR_C("All tracks in the view"), ImVec2(-1.0f, tall_button_height()))};
		ImGui::EndDisabled();
		if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
			ImGui::SetTooltip("%s", refusal.empty() ? STR_C("Finds the tracks and the turnouts on the photo in the part of the map you see and shows them; nothing is laid until you say so. A station takes a minute or two") : refusal.c_str());
		if (start)
			photo_tracks_start();
		else if (m_lay.settings_open)
			render_photo_line();
		else if (false == m_photo_left.empty())
			render_photo_left();
		return;
	}
	auto &tracks{*m_photo_tracks};
	if (tracks.whole.has_value() && tracks.now == photo_tracks::phase::searching)
	{
		auto const &whole{*tracks.whole};
		editor_flow::step_line(format(STR_C("The whole line: %.1f km of tracks found"), 0.001 * whole.found).c_str(), STR_C("You can go on working · Esc lays what was found so far"));
		ImGui::ProgressBar(static_cast<float>(tracks.under_way->done.load()), ImVec2(-1.0f, 0.0f));
		auto const finish{ImGui::Button(STR_C("Stop and lay these"))};
		item_tooltip("The tracks found so far are laid; Ctrl+Z takes them all back at once");
		ImGui::SameLine();
		if (ImGui::Button(STR_C("Drop them")))
			photo_tracks_drop();
		else if (finish)
			photo_line_finish();
		return;
	}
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

// the button for a whole line, and what was left of the last one
void editor_mode::render_photo_line()
{
	auto const refusal{photo_tracks_refusal(true)};
	ImGui::BeginDisabled(false == refusal.empty());
	auto const start{ImGui::Button(STR_C("The whole line"), ImVec2(-1.0f, 0.0f))};
	ImGui::EndDisabled();
	if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
		ImGui::SetTooltip("%s", refusal.empty() ? STR_C("From the tracks in the middle of the view on, both ways and along every branch, as far as the photo shows tracks or up to the ones laid already. Laid at once, with nothing to confirm; Ctrl+Z takes it all back.\nAbout half a minute a kilometre with the photos on the disk; the ones to be fetched take longer, a station a few minutes. You can go on working") : refusal.c_str());
	if (start)
		photo_line_start();
	else if (false == m_photo_left.empty())
		render_photo_left();
}

void editor_mode::render_photo_left()
{
	auto const count{m_photo_left.size()};
	ImGui::TextWrapped("%s", format(STR_P("%zu turnout has to be added by hand: circled on the map", "%zu turnouts have to be added by hand: circled on the map", static_cast<long long>(count)), count).c_str());
	auto const next{ImGui::Button(STR_C("Show the next one"))};
	ImGui::SameLine();
	if (ImGui::Button(STR_C("Close the list")))
	{
		m_photo_left.clear();
		m_photo_left_shown = 0;
		return;
	}
	if (next)
	{
		m_photo_left_shown = m_photo_left_shown % count + 1;
		auto const &place{m_photo_left[m_photo_left_shown - 1].place};
		fly_to(lay_bed({place.x, 0.0, place.y}), glm::normalize(glm::dvec3{0.0, -1.0, 0.01}), 120.0);
	}
	if (m_photo_left_shown > 0)
		ImGui::TextWrapped("%s", format("%zu / %zu: %s", m_photo_left_shown, count, model_tr(m_photo_left[m_photo_left_shown - 1].why).c_str()).c_str());
}
