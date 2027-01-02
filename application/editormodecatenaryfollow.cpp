/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "application/editormodecatenaryfollow.h"

#include "application/editormode.h"
#include "application/editormodecatenary.h"
#include "application/editormodeshared.h"
#include "application/editoruilayer.h"
#include "editor/editorGeometry.hpp"
#include "editor/editorSettings.hpp"
#include "imgui/imgui.h"
#include "simulation/simulation.h"
#include "utilities/Globals.h"
#include "utilities/Logs.h"
#include "world/Track.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <optional>
#include <string>
#include <utility>

namespace
{

double const kRailTop{0.18};      // m from the points of a track to the heads of its rails
double const kUnder{2.2};         // m in plan from the axis of a track: wires this near run over it (stagger, a curve, the wires of a switch)
double const kLowest{3.5};        // m over the rail: lower wires are over another track, that of a viaduct for one
double const kHighest{9.0};       // ... and higher ones
double const kMostRaised{8.0};    // m a track goes up or down at once: farther it's another one
double const kBeside{12.0};       // m in plan from the axis of a track to the pole of an anchoring
double const kAround{500.0};      // m: tracks farther from the ones changed have no part in it
double const kSameTrack{0.3};     // m: a track in the place of another
std::size_t const kWalked{16};    // tracks from the one under the last pole looked at for the pole of an anchoring

// a path of a track, with its box in plan
struct laid_path
{
	TTrack const *track;
	geometry::bezier curve;
	glm::dvec2 low;
	glm::dvec2 high;
	bool changed;

	laid_path(TTrack const *Track, segment_data const &Path, bool const Changed) : track{Track}, curve{Path}, low{std::numeric_limits<double>::max()}, high{std::numeric_limits<double>::lowest()}, changed{Changed}
	{
		for (auto const &point : {curve.p0, curve.p1, curve.p2, curve.p3})
		{
			low = glm::min(low, glm::dvec2{point.x, point.z});
			high = glm::max(high, glm::dvec2{point.x, point.z});
		}
	}

	bool within(glm::dvec3 const &Point, double const Reach) const
	{
		return Point.x > low.x - Reach && Point.x < high.x + Reach && Point.z > low.y - Reach && Point.z < high.y + Reach;
	}
};

struct foot
{
	double distance; // in plan
	double rail;
	bool past; // the point is past the end of the path
};

foot foot_on(laid_path const &Path, glm::dvec3 const &Point)
{
	auto const &curve{Path.curve};
	auto const off = [&curve, &Point](double const T) { return geometry::plan_distance(curve.point(T), Point); };
	auto const steps{64};
	auto nearest{0};
	auto best{off(0.0)};
	for (auto step = 1; step <= steps; ++step)
		if (auto const distance{off(static_cast<double>(step) / steps)}; distance < best)
		{
			best = distance;
			nearest = step;
		}
	auto low{std::max(0.0, (nearest - 1.0) / steps)};
	auto high{std::min(1.0, (nearest + 1.0) / steps)};
	for (auto step = 0; step < 40; ++step)
	{
		auto const a{low + (high - low) / 3.0};
		auto const b{high - (high - low) / 3.0};
		if (off(a) < off(b))
			high = b;
		else
			low = a;
	}
	auto const at{0.5 * (low + high)};
	auto const point{curve.point(at)};
	auto const along{curve.first(at)};
	auto const speed{std::max(std::hypot(along.x, along.z), 1e-9)};
	auto const beyond{std::abs((Point.x - point.x) * along.x + (Point.z - point.z) * along.z) / speed};
	return {geometry::plan_distance(point, Point), point.y + kRailTop, beyond > 0.5};
}

// the part of the scenery the tracks changed take up, in plan
struct extent
{
	glm::dvec2 low{std::numeric_limits<double>::max()};
	glm::dvec2 high{std::numeric_limits<double>::lowest()};

	void take(std::vector<segment_data> const &Paths)
	{
		for (auto const &path : Paths)
			for (auto const end : {segment_data::point::start, segment_data::point::end})
			{
				low = glm::min(low, glm::dvec2{path.points[end].x, path.points[end].z});
				high = glm::max(high, glm::dvec2{path.points[end].x, path.points[end].z});
			}
	}
	bool near_to(segment_data const &Path, double const Reach) const
	{
		auto const &from{Path.points[segment_data::point::start]};
		auto const &to{Path.points[segment_data::point::end]};
		return std::max(from.x, to.x) > low.x - Reach && std::min(from.x, to.x) < high.x + Reach && std::max(from.z, to.z) > low.y - Reach && std::min(from.z, to.z) < high.y + Reach;
	}
};

// the tracks at one moment
class rails_of_tracks : public catenary::rails
{
  public:
	void add(TTrack const *Track, std::vector<segment_data> const &Paths, bool const Changed)
	{
		for (auto const &path : Paths)
			m_paths.emplace_back(Track, path, Changed);
	}
	// a track which wasn't changed, where it's near the ones which were
	void add_around(TTrack const *Track, extent const &Changed)
	{
		for (auto const &path : Track->m_paths)
			if (Changed.near_to(path, kAround))
				m_paths.emplace_back(Track, path, false);
	}
	// the tracks after the change are told from the ones beside them by where the rail was before it
	void after(rails_of_tracks const &Before) { m_earlier = &Before; }

	std::optional<double> under(glm::dvec3 const &Wire) const override
	{
		auto const found{track_under(Wire)};
		return found.has_value() ? std::optional{found->rail} : std::nullopt;
	}

	std::optional<double> beside(glm::dvec3 const &Pole, glm::dvec3 const &Wire) const override
	{
		auto const base{track_under(Wire)};
		if (false == base.has_value())
			return std::nullopt;
		std::optional<double> rail;
		auto nearest{kBeside};
		auto const line{line_from(base->track)};
		for (auto const &path : m_paths)
		{
			if (false == path.within(Pole, nearest) || std::ranges::find(line, path.track) == line.end())
				continue;
			if (auto const at{foot_on(path, Pole)}; false == at.past && at.distance < nearest)
			{
				nearest = at.distance;
				rail = at.rail;
			}
		}
		return rail;
	}

	bool changed_near(glm::dvec3 const &Point) const
	{
		return std::ranges::any_of(m_paths, [&Point](laid_path const &Path) { return Path.changed && Path.within(Point, kBeside); });
	}

  private:
	struct track_at
	{
		TTrack const *track;
		double rail;
		double score;
	};

	std::optional<track_at> track_under(glm::dvec3 const &Wire) const
	{
		auto const earlier{m_earlier != nullptr ? m_earlier->track_under(Wire) : std::nullopt};
		std::optional<track_at> found;
		for (auto const &path : m_paths)
		{
			if (false == path.within(Wire, kUnder))
				continue;
			auto const at{foot_on(path, Wire)};
			auto const over{Wire.y - at.rail};
			if (at.distance > kUnder || (earlier.has_value() ? std::abs(at.rail - earlier->rail) > kMostRaised : over < kLowest || over > kHighest))
				continue;
			// of tracks in one place the one which was changed; after the change the track which was there before
			auto score{at.distance - (path.changed ? kSameTrack : 0.0)};
			if (earlier.has_value() && earlier->track == path.track)
				score -= kUnder + kSameTrack;
			if (false == found.has_value() || score < found->score)
				found = track_at{path.track, at.rail, score};
		}
		return found;
	}

	// the track and the ones joined to it, as they're joined now
	static std::vector<TTrack const *> line_from(TTrack const *Track)
	{
		std::vector line{Track};
		for (std::size_t next = 0; next < line.size() && line.size() < kWalked; ++next)
		{
			if (line[next]->m_editorremoved)
				continue;
			for (TTrack const *joined : {line[next]->CurrentPrev(), line[next]->CurrentNext()})
				if (joined != nullptr && std::ranges::find(line, joined) == line.end())
					line.push_back(joined);
		}
		return line;
	}

	std::vector<laid_path> m_paths;
	rails_of_tracks const *m_earlier{nullptr};
};

struct tracks_changed : catenary::rails_changed
{
	tracks_changed(rails_of_tracks const &Before, rails_of_tracks const &Now) : rails_changed{Before, Now}, earlier{Before}, later{Now} {}
	bool touches(glm::dvec3 const &Point) const override { return earlier.changed_near(Point) || later.changed_near(Point); }

	rails_of_tracks const &earlier;
	rails_of_tracks const &later;
};

} // namespace

void catenary_track_follower::track_captured(TTrack const &Track)
{
	m_time = ImGui::GetTime();
	if (m_made.contains(&Track))
		return;
	auto const found{m_before.find(&Track)};
	if (found == m_before.end() || found->second.uuid != Track.uuid)
		m_before.insert_or_assign(&Track, kept_track{Track.m_paths, Track.uuid});
}

void catenary_track_follower::tracks_committed(std::vector<TTrack *> const &Tracks)
{
	m_time = ImGui::GetTime();
	for (auto const *track : Tracks)
		if (track != nullptr && false == m_before.contains(track))
			m_made.insert(track);
}

void catenary_track_follower::forget()
{
	m_before.clear();
	m_made.clear();
	m_follower.forget();
}

catenary::follower::outcome catenary_track_follower::follow()
{
	rails_of_tracks before;
	rails_of_tracks now;
	now.after(before);
	extent changed;
	// by the tracks of the scenery: the ones kept may be deleted since, with a region let go of while driving (world.regions)
	std::set<TTrack const *> touched;
	for (auto const *track : simulation::Paths.sequence())
	{
		if (track == nullptr)
			continue;
		auto const kept{m_before.find(track)};
		auto const had{kept != m_before.end() && kept->second.uuid == track->uuid};
		if (false == had && false == m_made.contains(track))
			continue;
		touched.insert(track);
		if (had)
		{
			before.add(track, kept->second.paths, true);
			changed.take(kept->second.paths);
		}
		if (track->m_editorremoved)
			continue;
		now.add(track, track->m_paths, true);
		changed.take(track->m_paths);
	}
	for (auto const *track : simulation::Paths.sequence())
	{
		if (track == nullptr || track->m_editorremoved || touched.contains(track))
			continue;
		before.add_around(track, changed);
		now.add_around(track, changed);
	}
	m_before.clear();
	m_made.clear();
	return m_follower.follow(tracks_changed{before, now});
}

void editor_mode::catenary_follow_tracks()
{
	if (false == m_catenary_follow->waiting())
		return;
	if (false == EditorSettings.catenary_follows_tracks() || (catenary_scene_size() == 0 && catenary_anchor_size() == 0))
	{
		m_catenary_follow->forget();
		return;
	}
	// not while the tracks are still being changed: once, when it's over
	if (m_nmt_state.stage != nmt_state::automatic::idle || ImGui::GetTime() - m_catenary_follow->changed_time() < 0.3 || ImGui::IsMouseDown(ImGuiMouseButton_Left) || ImGui::IsMouseDown(ImGuiMouseButton_Right) || catenary_dragging())
		return;
	catenary_follow_now();
}

void editor_mode::catenary_follow_now()
{
	if (false == m_catenary_follow->waiting() || false == EditorSettings.catenary_follows_tracks())
		return;
	auto const [raises, uneven]{m_catenary_follow->follow()};
	if (raises.empty())
		return;
	catenary_scene_raise(raises);
	if (m_catenary_editor)
		m_catenary_editor->catenary_raised(raises);
	WriteLog(format("Editor: the catenary followed the tracks: %zu poles, gantries and anchorings raised or lowered", raises.size()), logtype::generic);
	m_catenary_uneven.clear();
	for (auto const &structure : uneven)
	{
		m_catenary_uneven.emplace_back(structure.name, structure.by, structure.at);
		WriteLog(format("Editor: the tracks under \"%s\" went apart by %.0f cm, it followed the one which rose the most", structure.name.c_str(), structure.by * 100.0), logtype::generic);
	}
	if (false == uneven.empty())
		ui()->set_status(format(STR_P("The tracks under %zu support went apart in height: the list is in the Catenary tab", "The tracks under %zu supports went apart in height: the list is in the Catenary tab", uneven.size()), uneven.size()), true);
}

void editor_mode::render_catenary_follow()
{
	auto follow{EditorSettings.catenary_follows_tracks()};
	if (toggle_chips("catenaryfollow", {{STR_C("The catenary follows the tracks edited"), &follow, "Poles, gantries, pull-offs and anchorings go up and down with the rails under them, once the change of the tracks is over; what stands over many tracks goes as a whole. Off: they stay where they are"}}) >= 0)
	{
		EditorSettings.catenary_follows_tracks(follow);
		EditorSettings.save();
	}
	if (m_catenary_uneven.empty())
		return;
	ImGui::PushTextWrapPos(0.0f);
	ImGui::TextUnformatted(STR_C("The tracks under these went apart in height. They followed the one which rose the most, the wires over the others are higher by:"));
	ImGui::PopTextWrapPos();
	for (std::size_t index = 0; index < m_catenary_uneven.size(); ++index)
	{
		auto const &[name, by, at]{m_catenary_uneven[index]};
		ImGui::PushID(static_cast<int>(index));
		if (ImGui::Selectable(format("%s: %.0f cm", name.c_str(), by * 100.0).c_str()))
		{
			auto way{at - glm::dvec3{Global.pCamera.Pos}};
			way.y = 0.0;
			way = glm::length(way) > 1.0 ? glm::normalize(way) : glm::dvec3{0.0, 0.0, 1.0};
			fly_to(at, glm::normalize(glm::dvec3{way.x, -0.45, way.z}), 30.0);
		}
		ImGui::PopID();
	}
	if (ImGui::SmallButton(STR_C("Clear the list")))
		m_catenary_uneven.clear();
}

namespace
{
void raise_by(std::array<double, 3> &Point, double const By)
{
	Point[1] += By;
}

// the state a change goes back to, over the rails as they are now
void raise_change(catenary_editor::catenary_change &Change, std::map<std::pair<catenary_raise::element, std::size_t>, double> const &Raised)
{
	using enum catenary_raise::element;
	auto kind{suspension};
	if (Change.gantry)
		kind = gantry;
	else if (Change.anchor)
		kind = anchor;
	else if (Change.chain || Change.earthing || Change.disconnector || Change.substation)
		return;
	auto const found{Raised.find({kind, Change.index})};
	if (found == Raised.end())
		return;
	auto const by{found->second};
	if (Change.gantry_before.has_value())
		for (auto &point : Change.gantry_before->points)
			raise_by(point, by);
	if (Change.anchor_before.has_value())
	{
		raise_by(Change.anchor_before->pole, by);
		Change.anchor_before->toward[1] += by;
	}
	if (Change.before.has_value())
	{
		for (auto *point : {&Change.before->at, &Change.before->attach, &Change.before->rope, &Change.before->pole})
			raise_by(*point, by);
		Change.before->spread[1] += by;
	}
}
} // namespace

void catenary_editor::catenary_raised(std::vector<catenary_raise> const &Raises)
{
	auto &tool{m_catenary};
	std::map<std::pair<catenary_raise::element, std::size_t>, double> raised;
	for (auto const &raise : Raises)
	{
		raised[{raise.kind, raise.index}] += raise.by;
		if (raise.kind == catenary_raise::element::suspension)
			tool.spots.erase(raise.index);
	}
	for (auto &change : tool.undo)
		raise_change(change, raised);
	for (auto &change : tool.redo)
		raise_change(change, raised);
	tool.probed = false;
}
