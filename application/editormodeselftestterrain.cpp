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
#include "application/editormodeterrainmodel.h"
#include "application/editormodeterraintools.h"
#include "editor/editorTrackBed.hpp"
#include "editor/editorSettings.hpp"
#include "editor/editorGeometry.hpp"
#include "application/application.h"
#include "application/editoruilayer.h"
#include "application/editorprojection.h"

#include "simulation/simulation.h"
#include "simulation/simulationtime.h"
#include "scene/scenelayers.h"
#include "utilities/Logs.h"
#include "world/Track.h"
#include "world/TrackRails.h"
#include "world/MemCell.h"
#include "world/Event.h"
#include "model/AnimModel.h"
#include "model/Model3d.h"
#include "rendering/renderer.h"
#include "world/Sweep.h"
#include "input/keyboardinput.h"
#include "launcher/textures_scanner.h"
#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/type_ptr.hpp>
#include <algorithm>
#include <array>
#include "editor/editorFormat.hpp"
#include "editor/editorAlignmentStore.hpp"
#include "editor/editorSwitchStore.hpp"
#include "scene/sceneterrain.h"
#include "editor/editorSpeed.hpp"

#include <bit>
#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <format>
#include <fstream>
#include <iomanip>
#include <map>
#include <set>
#include <span>
#include <sstream>
#include <string_view>
#include <utility>
#include "application/editormodeselftest.h"
#include "application/editormodepower.h"

namespace
{
// a piece known by its name and its outline: a piece cut again unchanged is the same one
std::string pieceKey(heightmap::surface_patch const &Patch)
{
	std::string key{Patch.name};
	for (auto const &point : Patch.outline)
		key += std::format("|{:.3f},{:.3f}", point.x, point.y);
	return key;
}

// a place of the tracks where the ground is off their formation
struct finding
{
	double off;
	glm::dvec3 at;
	std::string track;
};

// the places the furthest off, up to so many of them, told in the log
void log_findings(char const *where, std::vector<finding> &list, int const top)
{
	std::ranges::sort(list, [](finding const &A, finding const &B) { return std::abs(A.off) > std::abs(B.off); });
	for (std::size_t i = 0; i < std::min<std::size_t>(list.size(), static_cast<std::size_t>(top)); ++i)
		WriteLog(format("SELFTEST nmtcheck %s %+.2f m at %.1f %.1f %.1f %s", where, list[i].off, list[i].at.x, list[i].at.y, list[i].at.z, list[i].track.c_str()));
}

// how many plain tracks are short: under 1, 3 and 6 m
void log_short_tracks(std::string const &label)
{
	std::array<int, 3> counts{};
	int all{0};
	for (auto const *track : simulation::Paths.sequence())
	{
		if (track == nullptr || track->m_editorremoved || track->m_paths.empty() || track->eType != tt_Normal)
			continue;
		++all;
		auto const length{geometry::bezier{track->m_paths.front()}.plan_length()};
		for (auto const [i, limit] : {std::pair{0, 1.0}, std::pair{1, 3.0}, std::pair{2, 6.0}})
			if (length < limit)
				++counts[i];
	}
	WriteLog(format("SELFTEST shorttracks %s: %d plain tracks, under 1 m %d, under 3 m %d, under 6 m %d", label.c_str(), all, counts[0], counts[1], counts[2]));
}

// the line of a track running up to a turntable, read out from its rim
struct rim_line
{
	std::vector<editor_track::route_sample> const &samples;
	bool reversed{false};

	double chainage_at(double const Off) const { return reversed ? samples.back().chainage - Off : samples.front().chainage + Off; }
	double height_at(double const Off) const { return editor_track::sampled_elevation(samples, chainage_at(Off)); }

	// how far off the rim it keeps the height of the table within a centimetre
	double level_along(double const table, double const length) const
	{
		double level{0.0};
		for (int k = 0; k * 0.5 <= length; ++k)
			if (std::abs(height_at(k * 0.5) - table) <= 0.01)
				level = k * 0.5;
			else
				break;
		return level;
	}
};

// the name of a track put after the others, the first of them only
void add_name(std::string &names, TTrack const *track)
{
	if (names.size() < 200)
		names += " " + track->name();
}

// under 2.65 m apart the tracks lie on common timbers
double constexpr kTimbers{2.65};
double constexpr kStep{5.0};

// a place on a path of a track
struct track_place
{
	glm::dvec3 position;
	glm::dvec2 along;
	TTrack const *track;
};

// the cell of a point in the plan, as big as the timbers are long
std::pair<int, int> timber_cell(glm::dvec3 const &Point)
{
	return std::pair<int, int>{static_cast<int>(std::floor(Point.x / kTimbers)), static_cast<int>(std::floor(Point.z / kTimbers))};
}

// how far the top of the ballast of a track is off the terrain model
struct terrain_departure
{
	double worst{0.0};
	glm::dvec3 worst_at{0.0};
	double sum{0.0};
	int counted{0};

	void add(double const off, glm::dvec3 const &point)
	{
		++counted;
		sum += off;
		if (std::abs(off) > std::abs(worst))
		{
			worst = off;
			worst_at = point;
		}
	}
};

// the most the rails of two tracks on common timbers differ in height
struct pair_worst
{
	double difference{0.0};
	glm::dvec3 at{0.0};
	double apart{0.0};
};

// the errors of a grade line told in the log
void log_issues(std::vector<profile::issue> const &issues)
{
	for (auto const &issue : issues)
		if (issue.error)
			WriteLog(format("SELFTEST gradeline error at %.1f: %s", issue.chainage, issue.text.c_str()));
}

// a place on a path of a track beside the route
struct beside_spot
{
	glm::dvec3 position;
	glm::dvec2 along;
	TTrack const *track;
};

// the places of the track, one every metre
void add_spots(TTrack const *track, std::vector<beside_spot> &spots)
{
	for (auto const &path : track->m_paths)
	{
		geometry::bezier const curve{path};
		auto const count{std::max(1, static_cast<int>(geometry::plan_distance(path.points[segment_data::point::start], path.points[segment_data::point::end]) / 1.0))};
		for (int i = 0; i <= count; ++i)
		{
			auto const tangent{geometry::plan_of(curve.first(static_cast<double>(i) / count))};
			spots.emplace_back(curve.point(static_cast<double>(i) / count), glm::length(tangent) > 1e-9 ? glm::normalize(tangent) : glm::dvec2{1.0, 0.0}, track);
		}
	}
}

// the places of the tracks which aren't of the route
std::vector<beside_spot> spots_beside(std::unordered_set<TTrack const *> const &route)
{
	std::vector<beside_spot> spots;
	for (auto const *track : simulation::Paths.sequence())
		if (track != nullptr && false == track->m_editorremoved && false == route.contains(track))
			add_spots(track, spots);
	return spots;
}

// the nearest of the places nearly parallel to the route on each side of its point
void find_sides(glm::dvec3 const &position, glm::dvec2 const &along, std::vector<beside_spot> const &spots, std::array<beside_spot const *, 2> &sides, std::array<double, 2> &across)
{
	for (auto const &other : spots)
	{
		glm::dvec2 const offset{other.position.x - position.x, other.position.z - position.z};
		if (std::abs(glm::dot(offset, along)) > 0.6 || std::abs(glm::dot(along, other.along)) < 0.985)
			continue;
		auto const side{along.x * offset.y - along.y * offset.x};
		if (auto const k{side > 0.0 ? 0 : 1}; std::abs(side) < across[k])
		{
			across[k] = std::abs(side);
			sides[k] = &other;
		}
	}
}

// the route found between the tracks against the design, put after the others
void add_route_text(TTrack *track, TTrack const *other, auto const &entry, std::string &routes)
{
	editor_track::route route;
	if (std::string error; false == editor_track::find_route(track, other, route, error))
	{
		routes += format(" [%s > %s: none]", track->name().c_str(), other->name().c_str());
		return;
	}
	auto const samples{editor_track::sample_route(route, 1.0)};
	auto const middle{editor_track::sampled_position(samples, route.length * 0.5)};
	routes += format(" [%s > %s: %zu spans %.1f m, start %.2f, middle %.2f]", track->name().c_str(), other->name().c_str(), route.spans.size(), route.length, glm::length(glm::dvec2{samples.front().position.x - entry.start.x, samples.front().position.z - entry.start.z}), glm::length(glm::dvec2{middle.x - entry.middle.x, middle.z - entry.middle.z}));
}

// the routes from the track to the ends of the other one at the end of the design
void add_routes_to(TTrack *track, TTrack *other, auto const &entry, std::string &routes)
{
	for (auto const &end : other->m_paths)
		for (auto const last : {segment_data::point::start, segment_data::point::end})
			if (glm::length(glm::dvec2{end.points[last].x - entry.end.x, end.points[last].z - entry.end.z}) <= 0.1)
				add_route_text(track, other, entry, routes);
}

// the routes from the track to the end of the design on the other tracks
void add_routes_to_others(TTrack *track, auto const &entry, std::string &routes)
{
	for (auto *other : simulation::Paths.sequence())
		if (other != nullptr && other != track && false == other->m_editorremoved && editor_track::is_supported(*other))
			add_routes_to(track, other, entry, routes);
}

// the routes from the ends of the track at the start of the design
void add_routes_from(TTrack *track, auto const &entry, std::string &routes)
{
	for (auto const &path : track->m_paths)
		for (auto const index : {segment_data::point::start, segment_data::point::end})
			if (glm::length(glm::dvec2{path.points[index].x - entry.start.x, path.points[index].z - entry.start.z}) <= 0.1)
				add_routes_to_others(track, entry, routes);
}

// what the routes between the ends found are against the design
std::string routes_of(auto const &entry)
{
	std::string routes;
	for (auto *track : simulation::Paths.sequence())
		if (track != nullptr && false == track->m_editorremoved && editor_track::is_supported(*track))
			add_routes_from(track, entry, routes);
	return routes;
}

// the grass at the point: of each kind its density
std::string grass_text(heightmap::chunk_data const &data, double const x, double const z)
{
	std::string grid;
	auto const corner{data.corner()};
	auto const ix{std::clamp(static_cast<int>(std::lround((x - corner.x) / heightmap::chunk_size * data.grass)), 0, data.grass)};
	auto const iz{std::clamp(static_cast<int>(std::lround((z - corner.y) / heightmap::chunk_size * data.grass)), 0, data.grass)};
	auto const plane{static_cast<std::size_t>(data.grass + 1) * (data.grass + 1)};
	grid += ", grass";
	for (std::size_t slot = 0; slot < data.grass_count(); ++slot)
		grid += format(" %u:%d", data.grass_kinds[slot], data.grass_density[slot * plane + static_cast<std::size_t>(iz) * (data.grass + 1) + ix]);
	return grid;
}

// the weights of the layers at the paint sample nearest the point
std::string weights_text(heightmap::chunk_data const &data, double const x, double const z)
{
	std::string grid;
	auto const corner{data.corner()};
	auto const ix{static_cast<int>(std::lround((x - corner.x) / heightmap::chunk_size * data.paint))};
	auto const iz{static_cast<int>(std::lround((z - corner.y) / heightmap::chunk_size * data.paint))};
	grid += ", weights";
	for (std::size_t slot = 0; slot < data.layer_count(); ++slot)
		grid += format(" %d", data.weight(slot, std::clamp(ix, 0, data.paint), std::clamp(iz, 0, data.paint)));
	return grid;
}

// the grids of the chunk at the point
std::string grid_text(heightmap::chunk_data const &data, double const x, double const z)
{
	double base{0.0};
	double adjust{0.0};
	if (false == data.base.empty())
		base = data.height_in(data.base, x, z);
	if (false == data.adjust.empty())
		adjust = data.height_in(data.adjust, x, z);
	auto grid{format(", spacing %.1f, paint %d, base %s %.3f, touch-up %.3f", data.spacing(), data.paint, data.base.empty() ? "none" : "", base, adjust)};
	// the holes and the grass at the point
	grid += format(", holes %d%s, grass kinds %zu", data.holes, data.hole_at(x, z) ? " (cut here)" : "", data.grass_count());
	if (data.grass > 0)
		grid += grass_text(data, x, z);
	if (data.paint > 0)
		grid += weights_text(data, x, z);
	return grid;
}
} // namespace

// after the tracks went onto the terrain: the places of the tracks against the terrain model and against each other, to a file
struct editor_mode::selftest_fit_places
{
	editor_mode &editor;
	std::ofstream stream;
	std::map<std::pair<int, int>, std::vector<track_place>> places;
	std::vector<track_place> all;
	std::map<std::pair<std::string, std::string>, pair_worst> pairs;

	void add_path(TTrack const *track, segment_data const &path, terrain_departure &off_model)
	{
		geometry::bezier const curve{path};
		auto const places_on{std::max(1, static_cast<int>(geometry::chord_length(path) / kStep))};
		for (int i = 0; i <= places_on; ++i)
		{
			auto const share{static_cast<double>(i) / places_on};
			auto const point{curve.point(share)};
			auto const tangent{geometry::plan_of(curve.first(share))};
			track_place const here{point, glm::length(tangent) > 1e-9 ? glm::normalize(tangent) : glm::dvec2{1.0, 0.0}, track};
			all.push_back(here);
			places[timber_cell(point)].push_back(here);
			if (double height; editor.terrainModel->Model().height(point.x, point.z, height))
				off_model.add(point.y - (height + editor.terrainModel->Offset() + track->rail_height()), point);
		}
	}

	// the second path of a switch against the plane of the first
	void add_switch(TTrack const *track, int const line)
	{
		geometry::bezier const main{track->m_paths[0]};
		geometry::bezier const branch{track->m_paths[1]};
		auto const direction{main.first(0.0)};
		auto const grade{direction.y / std::max(1e-6, std::hypot(direction.x, direction.z))};
		auto const end{branch.point(1.0)};
		auto const start{branch.point(0.0)};
		// against the first path as far along it, in its plane or on the vertical curve it lies on; past its end against the grade it ends with
		auto const chord{geometry::plan_of(main.point(1.0) - main.point(0.0))};
		auto const along{glm::dot(geometry::plan_of(end - main.point(0.0)), chord) / std::max(1e-9, glm::dot(chord, chord))};
		auto const last{main.first(1.0)};
		auto const on_main{main.point(std::clamp(along, 0.0, 1.0)).y + std::max(0.0, along - 1.0) * glm::length(chord) * last.y / std::max(1e-6, std::hypot(last.x, last.z))};
		stream << "P " << track->name() << ' ' << line << ' ' << end.y - on_main << ' ' << grade * 1000.0 << ' ' << start.x << ' ' << start.z << '\n';
	}

	void add_track(TTrack const *track)
	{
		auto const found{editor.m_nmt_state.grade_lines.find(grade_line_key(*track))};
		auto const line{found != editor.m_nmt_state.grade_lines.end() ? found->second : nmt_state::grade_line_own};
		terrain_departure off_model;
		for (auto const &path : track->m_paths)
			add_path(track, path, off_model);
		if (off_model.counted > 0)
			stream << "T " << track->name() << ' ' << (track->eType == tt_Switch ? 's' : 'n') << ' ' << line << ' ' << off_model.worst << ' ' << off_model.sum / off_model.counted << ' ' << off_model.worst_at.x << ' ' << off_model.worst_at.z << ' ' << off_model.worst_at.y << ' ' << off_model.counted << '\n';
		if (track->eType == tt_Switch && track->m_paths.size() >= 2)
			add_switch(track, line);
	}

	void compare(track_place const &here, track_place const &other)
	{
		if (other.track == here.track || (here.track->eType != tt_Switch && other.track->eType != tt_Switch) || here.track->name() > other.track->name())
			return;
		glm::dvec2 const offset{other.position.x - here.position.x, other.position.z - here.position.z};
		if (glm::length(offset) >= kTimbers || std::abs(glm::dot(offset, here.along)) > 0.6 * kStep || std::abs(other.position.y - here.position.y) > 2.0)
			return;
		auto &worst{pairs[{here.track->name(), other.track->name()}]};
		if (auto const difference{std::abs(other.position.y - here.position.y)}; difference >= worst.difference)
			worst = {difference, here.position, glm::length(offset)};
	}

	void compare_cell(track_place const &here, std::vector<track_place> const &others)
	{
		for (auto const &other : others)
			compare(here, other);
	}

	// the place against the ones of its cell and the cells around it
	void compare_around(track_place const &here)
	{
		auto const [cell_x, cell_z]{timber_cell(here.position)};
		for (int dx = -1; dx <= 1; ++dx)
			for (int dz = -1; dz <= 1; ++dz)
				if (auto const found{places.find({cell_x + dx, cell_z + dz})}; found != places.end())
					compare_cell(here, found->second);
	}

	void log_pairs()
	{
		for (auto const &here : all)
			compare_around(here);
		for (auto const &[names, worst] : pairs)
			stream << "K " << names.first << ' ' << names.second << ' ' << worst.difference << ' ' << worst.apart << ' ' << worst.at.x << ' ' << worst.at.z << '\n';
	}

	void log_surface_places()
	{
		for (auto const &place : editor.m_nmt_state.surface_places)
			if (auto const *track{place.track}; false == track->m_editorremoved && place.path < static_cast<int>(track->m_paths.size()))
			{
				auto const point{geometry::bezier{track->m_paths[place.path]}.point(place.share)};
				stream << "Z " << place.surface << ' ' << point.x << ' ' << point.z << ' ' << point.y << ' ' << track->name() << '\n';
			}
	}
};

// the orthophoto and its area, the power lines
editor_mode::selftest_result editor_mode::selftest_terrain_orthophoto(std::string_view const command, std::istringstream &words)
{
	if (command == "orthophoto")
	{
		auto config{m_orthophoto.settings()};
		if (words.str().find(" off") != std::string::npos)
		{
			// as the user turns it off: the terrain model leaves it so
			choose_orthophoto(false);
			WriteLog("SELFTEST orthophoto off");
			return selftest_result::handled;
		}
		if (words.str().find(" forget") != std::string::npos)
		{
			// what the editor keeps of the photo of the scenery forgotten: its choice and its origin, as for a scenery never opened
			EditorSettings.orthophoto_forget(m_orthophoto_scenery);
			EditorSettings.save();
			WriteLog("SELFTEST orthophoto forget " + m_orthophoto_scenery);
			return selftest_result::handled;
		}
		int fit{1};
		int inscene{0};
		float height{0.0f};
		words >> config.north >> config.east >> config.radius >> fit >> inscene;
		config.drape = fit != 0;
		config.in_scene = inscene != 0;
		if (words >> height)
			config.height = height;
		m_orthophoto.settings(config);
		m_orthophoto.enabled(true);
		WriteLog(format("SELFTEST orthophoto at %.0f %.0f, radius %d, %s%s", config.north, config.east, config.radius, config.drape ? "fitted" : "flat", config.in_scene ? ", in the scene" : ""));
		return selftest_result::handled;
	}
	// the window adding a luminaire is drawn in the work area of the power lines
	if (command == "powerwizard")
		choose_work_area(work_area::power);
	if (command.starts_with("power") && power_tool().selftest(std::string{command}, words))
		return selftest_result::handled;
	if (command == "toolbar")
	{
		// the button of the toolbar of the key or the name given clicked
		std::string name;
		std::getline(words >> std::ws, name);
		auto const pressed{press_toolbar(name)};
		WriteLog(format("SELFTEST toolbar %s: %s, orthophoto %d", name.c_str(), pressed ? "pressed" : "no such button", m_orthophoto.enabled() ? 1 : 0));
		return selftest_result::handled;
	}
	if (command == "orthoarea")
	{
		// the download area through the points of the world (x, z), as drawn on the map; clear: none
		std::vector<glm::dvec2> polygon;
		if (words.str().find(" clear") == std::string::npos)
			for (glm::dvec2 point{0.0}; words >> point.x >> point.y;)
				polygon.push_back(m_orthophoto.to_puwg(point));
		m_orthophoto.area(polygon);
		WriteLog(format("SELFTEST orthoarea: %zu points, %d tiles", m_orthophoto.area().size(), m_orthophoto.stats().area_tiles));
		return selftest_result::handled;
	}
	return selftest_result::unhandled;
}

void editor_mode::selftest_ortho_setting(editor_orthophoto::config &config, std::string_view const key, double const value)
{
	if (key == "radius")
		config.radius = std::clamp(static_cast<int>(value), 0, editor_orthophoto::max_radius);
	else if (key == "opacity")
		config.opacity = std::clamp(static_cast<float>(value), 0.0f, 1.0f);
	else if (key == "lift")
		config.lift = static_cast<float>(value);
	else if (key == "height")
		config.height = static_cast<float>(value);
	else if (key == "year")
		config.year = static_cast<int>(value);
	else if (key == "hires")
		config.hires = value != 0.0;
	else if (key == "drape")
		config.drape = value != 0.0;
	else if (key == "scene")
		config.in_scene = value != 0.0;
	else if (key == "on")
		choose_orthophoto(value != 0.0);
}

// orthosettings <key> <value>...
editor_mode::selftest_result editor_mode::selftest_ortho_settings(std::istringstream &words)
{
	// as the panel of the orthophoto changes them, kept with the editor
	auto config{m_orthophoto.settings()};
	std::string key;
	double value{0.0};
	auto changed{false};
	while (words >> key >> value)
	{
		changed = true;
		selftest_ortho_setting(config, key, value);
	}
	if (changed)
	{
		m_orthophoto.settings(config);
		save_orthophoto_settings();
	}
	config = m_orthophoto.settings();
	WriteLog(format("SELFTEST orthosettings on %d radius %d opacity %.2f lift %.2f height %.2f year %d hires %d drape %d scene %d origin %.2f %.2f", m_orthophoto.enabled() ? 1 : 0, config.radius, config.opacity, config.lift,
	                config.height, config.year, config.hires ? 1 : 0, config.drape ? 1 : 0, config.in_scene ? 1 : 0, config.north, config.east));
	return selftest_result::handled;
}

void editor_mode::selftest_nmt_setting(std::string_view const key, double const value)
{
	if (key == "band")
		terrainModel->SetBand(std::clamp(value, 50.0, 3000.0));
	else if (key == "around")
		m_terrain_add_count = std::clamp(static_cast<int>(value), 1, 8);
	else if (key == "shape")
		terrainModel->SetShapesTracks(value != 0.0);
	else if (key == "common")
		m_nmt_state.common = value != 0.0;
	else if (key == "follow")
		terrainModel->SetFollowsTracks(value != 0.0);
	else if (key == "offset")
		terrainModel->SetOffset(value, terrainModel->IsFitted());
	else if (key == "fitted")
		terrainModel->SetOffset(terrainModel->Offset(), value != 0.0);
	else if (key == "grow")
		terrainModel->SetGrowsWhileLaying(value != 0.0); // for the run only, as area: the setting isn't touched, so the tester's own file stays as it was
	else if (key == "downloadphotos")
		EditorSettings.downloads().photos = value != 0.0;
	else if (key == "downloadterrain")
		EditorSettings.downloads().terrain = value != 0.0;
	else if (key == "area")
		terrainModel->SetAreaForRun(value != 0.0); // for the run only: the setting isn't touched, so no save keeps it
	else if (key == "hold")
		terrainModel->Hold(value != 0.0); // the terrain held back: the chunks waiting aren't made, the model isn't read for the ground
}

// nmtsettings <key> <value>...
editor_mode::selftest_result editor_mode::selftest_nmt_settings(std::istringstream &words)
{
	// as the terrain panel changes them, kept with the editor the next frame (keep_nmt_settings); the terrain while laying and
	// the area for the run only, the settings of the tester's own editor left as they are
	auto const &model{*terrainModel};
	std::string key;
	double value{0.0};
	while (words >> key >> value)
		selftest_nmt_setting(key, value);
	WriteLog(format("SELFTEST nmtsettings band %.0f around %d shape %d follow %d grow %d offset %+.2f fitted %d hold %d", model.Band(), m_terrain_add_count, model.ShapesTracks() ? 1 : 0, model.FollowsTracks() ? 1 : 0, model.GrowsWhileLaying() ? 1 : 0, model.Offset(),
	                model.IsFitted() ? 1 : 0, model.IsHeld() ? 1 : 0));
	return selftest_result::handled;
}

// externaldata remake all|plain|state: as the button and the question of it do; state logs what it would take
void editor_mode::selftest_terrain_remake(std::string_view const which)
{
	auto &remake{terrainModel->Remake()};
	terrainModel->BeginRemake();
	while (remake.next < remake.keys.size())
		terrainModel->LookForRemake();
	remake.all = which == "all";
	WriteLog(format("SELFTEST remake: %zu plain, %zu by hand; %s", remake.plain.size(), remake.by_hand.size(), terrainModel->OriginText().c_str()));
	if (which != "state")
		terrainModel->StartRemake();
	remake = {};
}

// the drawing of the area step by step, as the clicks on the map and its buttons do it; false: another step
bool editor_mode::selftest_area_step(std::string_view const step, std::istringstream &words)
{
	if (step == "draw" || step == "move")
	{
		area_start();
		if (step == "draw")
			m_area_drawing.points.clear();
	}
	else if (step == "corner")
	{
		glm::dvec2 point{0.0};
		words >> point.x >> point.y;
		m_area_drawing.points.push_back(point);
	}
	else if (step == "done" || step == "cancel")
		area_finish(step == "done");
	else
		return false;
	return true;
}

// externaldata <step>: the page opened, the area drawn, the terrain model of a year, the terrain made anew
editor_mode::selftest_result editor_mode::selftest_external_data(std::istringstream &words)
{
	std::string step;
	std::string argument;
	words >> step;
	if (step == "open")
		open_external_data();
	else if (step == "year")
	{
		words >> argument;
		terrainModel->ChooseYear(argument);
	}
	else if (step == "remake")
	{
		words >> argument;
		selftest_terrain_remake(argument);
	}
	else if (step == "years")
		for (auto const &survey : terrainModel->Years().surveys)
			WriteLog(format("SELFTEST externaldata year %s: %zu sheets, %.0f MB, error %.2f, %.0f%% of the area", survey.name().c_str(), survey.sheets.size(), survey.megabytes(), survey.error, survey.covered * 100.0));
	else
		selftest_area_step(step, words);
	auto const photos{photos_download()};
	auto const terrain{terrainModel->Download()};
	WriteLog(format("SELFTEST externaldata %s: open %d, drawing %d with %zu corners, area of %zu; photos condition %d, %d of %d, failed %d; terrain condition %d, %d of %d, failed %d", step.c_str(), external_data_open() ? 1 : 0,
	                m_area_drawing.active ? 1 : 0, m_area_drawing.points.size(), m_orthophoto.area().size(), static_cast<int>(photos.condition), photos.progress.stored, photos.progress.total, photos.progress.failed,
	                static_cast<int>(terrain.condition), terrain.progress.stored, terrain.progress.total, terrain.progress.failed));
	return selftest_result::handled;
}

// the settings of the orthophoto and of the terrain model, the WMS layers
editor_mode::selftest_result editor_mode::selftest_terrain_layers(std::string_view const command, std::istringstream &words)
{
	if (command == "externaldata")
		return selftest_external_data(words);
	if (command == "orthoareapause")
	{
		int paused{1};
		words >> paused;
		m_area_paused = paused != 0;
		m_orthophoto.area_paused(m_area_paused);
		terrainModel->Model().prefetch_paused(m_area_paused);
		WriteLog(format("SELFTEST orthoareapause %d", paused));
		return selftest_result::handled;
	}
	if (command == "orthohires")
	{
		int hires{1};
		words >> hires;
		auto config{m_orthophoto.settings()};
		config.hires = hires != 0;
		m_orthophoto.settings(config);
		WriteLog(format("SELFTEST orthohires %d", hires));
		return selftest_result::handled;
	}
	if (command == "orthosettings")
		return selftest_ortho_settings(words);
	if (command == "nmtsettings")
		return selftest_nmt_settings(words);
	if (command == "wmsdescribe")
	{
		// what a WMS tells of itself, as the layers window reads it before one is added
		std::string url;
		words >> url;
		auto const info{editor_orthophoto::describe(url)};
		WriteLog(format("SELFTEST wmsdescribe: \"%s\", %zu layers, EPSG:2180 %d%s", info.title.c_str(), info.layers.size(), info.puwg ? 1 : 0, info.error.empty() ? "" : (", error " + info.error).c_str()));
		WriteLog("SELFTEST wmsdescribe terms: " + info.terms);
		for (std::size_t i = 0; i < std::min<std::size_t>(info.layers.size(), 5); ++i)
			WriteLog("SELFTEST wmsdescribe layer " + info.layers[i].first + " \"" + info.layers[i].second + "\"");
		return selftest_result::handled;
	}
	if (command == "wms")
	{
		// a WMS layer of the user's on top of the others, as the layers window adds it: wms <address> <layers>
		editorSettings::wms_layer entry;
		words >> entry.url >> entry.layers;
		entry.title = entry.layers;
		EditorSettings.wms_layers().insert(EditorSettings.wms_layers().begin(), entry);
		WriteLog("SELFTEST wms " + entry.url + " " + entry.layers);
		return selftest_result::handled;
	}
	if (command == "wmsstats")
	{
		for (std::size_t i = 0; i < m_wms.size(); ++i)
		{
			auto const stats{m_wms[i]->stats()};
			WriteLog(format("SELFTEST wmsstats %zu %s: enabled %d, shown %d, loading %d, failed %d", i, m_wms[i]->settings().layers.c_str(), m_wms[i]->enabled() ? 1 : 0, stats.resident, stats.loading, stats.failed));
		}
		return selftest_result::handled;
	}
	return selftest_result::unhandled;
}

// the chunks still waiting for the model: their place and the squares of the model they wait for
void editor_mode::selftest_log_pending()
{
	WriteLog(format("SELFTEST nmtpending: %zu chunks, %zu made, model waiting %zu, fitting %d, stage %d, under %d, status %s", terrainModel->Pending().size(), terrainModel->MadeCount(), terrainModel->Model().waiting(), terrainModel->IsFitting() ? 1 : 0, static_cast<int>(m_nmt_state.stage), terrainModel->IsUnder() ? 1 : 0, terrainModel->Status().c_str()));
	for (auto const &key : terrainModel->Pending())
	{
		auto const low{heightmap::chunk_corner(key)};
		auto const high{low + glm::dvec2{heightmap::chunk_size}};
		double height{0.0};
		auto const known{terrainModel->Model().height(0.5 * (low.x + high.x), 0.5 * (low.y + high.y), height)};
		WriteLog(format("SELFTEST nmtpending chunk %d,%d at %.0f..%.0f %.0f..%.0f: exists %d, model in %d, height in the middle %d %.2f", key.first, key.second, low.x, high.x, low.y, high.y, m_streamer.exists(key) ? 1 : 0, terrainModel->Model().request(low - glm::dvec2{2.0}, high + glm::dvec2{2.0}) ? 1 : 0, known ? 1 : 0, height));
	}
}

// nmtcheck [step] [top]
editor_mode::selftest_result editor_mode::selftest_nmt_check(std::istringstream &words) const
{
	// the ground under the axis of the tracks against their formation (the foot of the ballast), every Step m: over the top of the
	// ballast it sticks out of the track, far below it the track floats; and the places with no terrain at all
	double step{10.0};
	int top{20};
	words >> step >> top;
	std::vector<finding> over;
	std::vector<finding> under;
	std::size_t places{0};
	std::size_t none{0};
	std::size_t bridges{0};
	std::vector<double> offs;
	for (auto const &place : terrainModel->TrackPlaces(step))
	{
		if (false == place.shapes)
		{
			++bridges;
			continue;
		}
		++places;
		double height{0.0};
		if (false == m_streamer.height_at(place.position.x, place.position.z, height))
		{
			++none;
			continue;
		}
		auto const off{height - place.formation};
		offs.push_back(off);
		auto const name{place.track->name().empty() ? std::string{"(noname)"} : place.track->name()};
		if (height > place.crown + 0.02)
			over.emplace_back(height - place.crown, place.position, name);
		else if (off < -0.3)
			under.emplace_back(off, place.position, name);
	}
	std::ranges::sort(offs);
	auto const quantile = [&offs](double const Q) { return offs.empty() ? 0.0 : offs[static_cast<std::size_t>(Q * static_cast<double>(offs.size() - 1))]; };
	WriteLog(format("SELFTEST nmtcheck: %zu places, %zu without terrain, %zu on bridges or in tunnels; ground less formation: 5%% %.2f, median %.2f, 95%% %.2f m; over the top of the ballast %zu, more than 0.3 m under the formation %zu; modifiers %zu",
	                places, none, bridges, quantile(0.05), quantile(0.5), quantile(0.95), over.size(), under.size(), m_streamer.manifest().modifiers.size()));
	log_findings("over the crown", over, top);
	log_findings("under the formation", under, top);
	return selftest_result::handled;
}

// the height of the terrain model at the place with the offset, none where the model isn't in
double editor_mode::selftest_model_height(double const x, double const z) const
{
	if (double height; terrainModel->Model().height(x, z, height))
		return height + terrainModel->Offset();
	return std::numeric_limits<double>::quiet_NaN();
}

// the model under the rails at the sample of the chainage, nothing where it isn't in
std::string editor_mode::selftest_model_text(std::vector<editor_track::route_sample> const &samples, double const chainage, double const rails) const
{
	for (auto const &sample : samples)
		if (std::abs(sample.chainage - chainage) < 0.51)
		{
			if (double model; terrainModel->Model().height(sample.position.x, sample.position.z, model))
				return format(" (model %.2f)", model + terrainModel->Offset() + rails);
			break;
		}
	return {};
}

// a track running up to a turntable, told in the log
void editor_mode::selftest_log_table_track(nmt_state::turntable const &table, TTrack *track, int const path, bool const atend) const
{
	auto const &points{table.table->m_paths.front().points};
	auto route{editor_track::run_route(*track, 80.0, path)};
	auto const samples{editor_track::sample_route(route, 1.0)};
	if (samples.size() < 2)
		return;
	auto const &rim{track->m_paths[path].points[atend ? segment_data::point::end : segment_data::point::start]};
	auto const reversed{geometry::plan_distance(samples.back().position, rim) < geometry::plan_distance(samples.front().position, rim)};
	auto const length{samples.back().chainage - samples.front().chainage};
	rim_line const line{samples, reversed};
	auto const rails{static_cast<double>(track->rail_height())};
	std::string text;
	for (auto const off : {0.0, 2.0, 5.0, 10.0, 15.0, 20.0, 30.0, 45.0, 60.0})
	{
		if (off > length)
			break;
		text += format(" %.0f m %.3f", off, line.height_at(off));
		text += selftest_model_text(samples, line.chainage_at(off), rails);
	}
	// level off the rim within a centimetre
	auto const level{line.level_along(points[segment_data::point::start].y, length)};
	WriteLog(format("SELFTEST turntable %s track %s: at the rim %.3f m, %+.2f per mille over its first 5 m, level within 1 cm of the table for %.1f m; out along it%s", table.table->name().c_str(), track->name().c_str(), rim.y,
	                1000.0 * (line.height_at(std::min(5.0, length)) - line.height_at(0.0)) / std::max(1e-6, std::min(5.0, length)), level, text.c_str()));
}

// each turntable: the height of its rails and of the model in its pit; of each track running up to it the heights out along
// its line from the rim, the model there under the rails beside them, and how far from the rim the line keeps level
void editor_mode::selftest_log_turntable(nmt_state::turntable const &table)
{
	auto const &points{table.table->m_paths.front().points};
	auto const pit{selftest_model_height(table.centre.x, table.centre.z)};
	std::string included;
	for (auto const &item : standing_templates([](std::string const &) { return true; }))
		if (false == item.values.empty() && ToLower(item.values.front()) == table.table->name())
			included += format(" %s at %.3f %.3f %.3f", item.file.c_str(), item.location.x, item.location.y, item.location.z);
	WriteLog(format("SELFTEST turntable %s: rails %.3f .. %.3f m, rim %.2f m, the model in the pit %.2f m, %zu tracks run up to it; its include%s", table.table->name().c_str(), points[segment_data::point::start].y,
	                points[segment_data::point::end].y, table.rim, pit, table.ends.size(), included.empty() ? " none" : included.c_str()));
	for (auto const &[track, path, atend] : table.ends)
		selftest_log_table_track(table, track, path, atend);
}

// the terrain model: its stats, its chunks and the tracks put onto it
editor_mode::selftest_result editor_mode::selftest_terrain_model(std::string_view const command, std::istringstream &words)
{
	if (command == "orthostats")
	{
		auto const stats{m_orthophoto.stats()};
		auto const terrain{terrainModel->Model().prefetched()};
		WriteLog(format("SELFTEST orthostats: shown %d, loading %d, failed %d; area %d of %d in the cache, %d failed%s; requests %d, uploads %d, stale %d; terrain area %d of %d, %d failed",
		                stats.resident, stats.loading, stats.failed, stats.area.stored, stats.area.total, stats.area.failed, stats.area_paused ? ", paused" : "", stats.requests, stats.uploads, stats.stale, terrain.stored,
		                terrain.total, terrain.failed));
		return selftest_result::handled;
	}
	if (command == "nmtfit")
	{
		// the heights of the terrain model fitted to the tracks, as the button of the terrain panel does
		terrainModel->Fit();
		WriteLog("SELFTEST nmtfit: " + terrainModel->Status());
		return selftest_result::handled;
	}
	if (command == "nmtmake")
	{
		// chunks from the terrain model along the tracks (with the band in metres) or around the camera
		std::string where;
		double band{0.0};
		words >> where >> band;
		if (band > 0.0)
			terrainModel->SetBand(band);
		terrainModel->Make(where == "around" ? terrainModel->KeysAround() : terrainModel->KeysAlongTracks());
		WriteLog("SELFTEST nmtmake " + where + ": " + terrainModel->Status());
		return selftest_result::handled;
	}
	if (command == "nmtunder")
	{
		// the terrain under the tracks, the tracks left as they are, as the button of the terrain panel does
		terrainModel->StartUnder();
		WriteLog("SELFTEST nmtunder: " + terrainModel->Status());
		return selftest_result::handled;
	}
	if (command == "nmtpending")
	{
		selftest_log_pending();
		return selftest_result::handled;
	}
	if (command == "nmtcheck")
		return selftest_nmt_check(words);
	if (command == "nmtoffset")
	{
		// the offset of the terrain model set, 0 as in an editor opened anew
		double offset{0.0};
		words >> offset;
		terrainModel->SetOffset(offset, terrainModel->IsFitted());
		WriteLog(format("SELFTEST nmtoffset %+.2f", terrainModel->Offset()));
		return selftest_result::handled;
	}
	if (command == "nmtauto")
	{
		// the tracks put onto the terrain model, as the button of the panel of the tracks does, all or the ones not fitted yet;
		// nmtwait waits for the end
		std::string which;
		words >> which;
		nmt_auto_start(which == "unfitted");
		WriteLog("SELFTEST nmtauto " + which + ": " + terrainModel->Status());
		return selftest_result::handled;
	}
	return selftest_result::unhandled;
}

// how the tracks lie: the short ones, the turntables, the grade lines fitted, the heights across them
editor_mode::selftest_result editor_mode::selftest_terrain_tracks(std::string_view const command, std::istringstream &words)
{
	if (command == "shorttracks")
	{
		// how many plain tracks are short, the ballast mapped on each from its start: under 1, 3 and 6 m
		std::string label;
		words >> label;
		log_short_tracks(label);
		return selftest_result::handled;
	}
	if (command == "shareexplain")
	{
		// the next sharing of the grade lines tells in the log of the runs of the tracks named
		m_nmt_state.explain = " ";
		for (std::string name; words >> name;)
			m_nmt_state.explain += name + " ";
		return selftest_result::handled;
	}
	if (command == "turntables")
	{
		for (auto const &table : nmt_turntables())
			selftest_log_turntable(table);
		return selftest_result::handled;
	}
	if (command == "fittedstate")
		return selftest_fitted_state(words);
	if (command == "nmtprobe")
		return selftest_nmt_probe(words);
	return selftest_result::unhandled;
}

// fittedstate [reload]
editor_mode::selftest_result editor_mode::selftest_fitted_state(std::istringstream &words)
{
	// the tracks whose grade line is fitted, as the panel of the tracks tells it; reload: the marks read again from the lines
	// they go to the files with
	std::string reload;
	words >> reload;
	if (reload == "reload")
	{
		m_fitted.clear();
		m_fitted_loaded = false;
	}
	std::size_t rails{0};
	std::size_t done{0};
	std::string names;
	for (auto const *track : simulation::Paths.sequence())
		if (track != nullptr && false == track->m_editorremoved && (track->iCategoryFlag & 1) != 0)
		{
			++rails;
			if (grade_fitted(*track))
			{
				++done;
				add_name(names, track);
			}
		}
	std::size_t written{0};
	for (auto const layer : scene::Layers.marked_layers("//$t"))
		written += scene::Layers.marked(layer, "//$t").size();
	WriteLog(format("SELFTEST fittedstate: %zu of %zu tracks fitted, %zu marks kept, %zu lines for the files;", done, rails, m_fitted.size(), written) + names);
	return selftest_result::handled;
}

// nmtprobe [track] [step]
editor_mode::selftest_result editor_mode::selftest_nmt_probe(std::istringstream &words) const
{
	// heights across the tracks: the rail top, the top of the ballast under the rails, the model, the ground under the axis
	// and beside the track
	std::string name;
	double step{250.0};
	words >> name >> step;
	auto const places{terrainModel->TrackPlaces(step)};
	for (std::size_t i = 0; i + 1 < places.size(); ++i)
	{
		auto const &place{places[i]};
		auto const &next{places[i + 1]};
		if (place.track != next.track || place.path != next.path || (false == name.empty() && place.track->name() != name))
			continue;
		glm::dvec2 along{next.position.x - place.position.x, next.position.z - place.position.z};
		if (glm::length(along) < 1e-6)
			continue;
		along = glm::normalize(along);
		glm::dvec2 const across{-along.y, along.x};
		std::vector<glm::dvec3> points;
		for (double const offset : {0.0, -2.0, 2.0, -3.5, 3.5, -6.0, 6.0})
			points.emplace_back(place.position.x + across.x * offset, place.position.y, place.position.z + across.y * offset);
		std::vector<char> found;
		auto const ground{ground_heights(points, true, &found)};
		auto const model{selftest_model_height(place.position.x, place.position.z)};
		std::string text{format("SELFTEST nmtprobe %s at %.0f %.0f: rail top %.2f, ballast top %.2f, foot %.2f, model %.2f; ground/model at axis, -2, 2, -3.5, 3.5, -6, 6 m:", place.track->name().c_str(), place.position.x, place.position.z, place.position.y, place.crown, place.formation, model)};
		for (std::size_t k = 0; k < points.size(); ++k)
		{
			auto const side{selftest_model_height(points[k].x, points[k].z)};
			text += (found[k] != 0 ? format(" %.2f", ground[k]) : std::string{" -"}) + format("/%.2f", side);
		}
		WriteLog(text);
	}
	return selftest_result::handled;
}

// the offer of the terrain, the terrain growing around the laying
editor_mode::selftest_result editor_mode::selftest_terrain_fit(std::string_view const command, std::istringstream &words)
{
	if (command == "nmtoffer")
	{
		// the offer of the terrain to a scenery begun from nothing: logged, and taken with the place given, if any
		double north{0.0};
		double east{0.0};
		words >> north >> east;
		WriteLog(format("SELFTEST nmtoffer: shown %d", terrainModel->IsOffering() ? 1 : 0));
		if (north > 0.0 && east > 0.0 && terrainModel->IsOffering())
		{
			terrainModel->PlaceScenery({east, north});
			terrainModel->AcceptOffer();
			WriteLog("SELFTEST nmtoffer taken: " + terrainModel->Status());
		}
		return selftest_result::handled;
	}
	if (command == "nmtplace")
	{
		// a place as typed into the terrain window: the PUWG 1992 and the degrees it's understood as
		std::string text;
		std::getline(words, text);
		glm::dvec2 point;
		if (false == editor_geo::parse_place(text, point))
		{
			WriteLog("SELFTEST nmtplace" + text + ": not understood");
			return selftest_result::handled;
		}
		auto const degrees{editor_geo::to_degrees(point)};
		WriteLog(format("SELFTEST nmtplace%s: X %.1f Y %.1f, %.6f N %.6f E", text.c_str(), point.y, point.x, degrees.x, degrees.y));
		return selftest_result::handled;
	}
	if (command == "nmtquestion")
	{
		// the question of the terrain of a new scenery: open, as the first L in an empty scenery opens it, or answered without
		// terrain, as its card does it; restore: the terrain made by itself as it was before the answer. The answer keeps to the
		// scenery open, so the settings of the tester aren't written
		std::string answer;
		words >> answer;
		auto const &model{EditorSettings.terrain_model()};
		// as the first L in a new scenery: the line of the offer in the panel of the laying, the terrain loaded in the background where
		// the scenery is placed, no question asked
		auto const kept{std::pair{EditorSettings.terrain_while_laying(), model.area}};
		if (answer == "open")
			terrainModel->StartOffer();
		else if (answer == "flat")
		{
			m_selftest.terrain_kept = std::pair{terrainModel->GrowsWhileLaying(), terrainModel->IsDeclined()};
			terrainModel->DeclineOffer();
		}
		else if (answer == "restore" && m_selftest.terrain_kept.has_value())
		{
			terrainModel->SetGrowsWhileLaying(m_selftest.terrain_kept->first);
			terrainModel->SetDeclined(m_selftest.terrain_kept->second);
		}
		// the settings as they were: the offer and its answer are for this scenery alone
		if (std::pair{EditorSettings.terrain_while_laying(), model.area} != kept)
		{
			editor_selftest::fail();
			WriteLog("SELFTEST FAIL nmtquestion " + answer + ": the settings of the terrain changed");
		}
		WriteLog(format("SELFTEST nmtquestion %s: prompt %d, loading %d, terrain while laying %d, around the camera %d", answer.c_str(), terrainModel->IsOffering() ? 1 : 0, terrainModel->IsOfferLoading() ? 1 : 0, terrainModel->GrowsWhileLaying() ? 1 : 0, terrainModel->IsAreaOn() ? 1 : 0));
		return selftest_result::handled;
	}
	if (command == "nmtgrow")
	{
		// the cursor of a track laid at the place, its first point placed there unless "chosen" says the tool is only chosen: the terrain
		// grows around it once the laying begins
		auto const active{m_lay.active};
		auto const points{m_lay.points};
		std::string chosen;
		words >> m_lay.mouse.x >> m_lay.mouse.z >> chosen;
		m_lay.active = true;
		if (chosen != "chosen" && m_lay.points.empty())
			m_lay.points.push_back(m_lay.mouse);
		else if (chosen == "chosen")
			m_lay.points.clear();
		terrainModel->GrowNow();
		m_lay.active = active;
		m_lay.points = points;
		WriteLog(format("SELFTEST nmtgrow: %zu chunks waiting, grown %d", terrainModel->Pending().size(), terrainModel->IsGrown() ? 1 : 0));
		return selftest_result::handled;
	}
	return selftest_result::unhandled;
}

// the greatest step of the ground along the edge two chunks meet at
void editor_mode::selftest_seam_step(glm::dvec2 const &corner, int const dx, int const dz, double &worst, glm::dvec2 &where) const
{
	for (int i = 0; i <= 32; ++i)
	{
		auto const along{heightmap::chunk_size * i / 32.0};
		glm::dvec2 const point{corner.x + (dx == 0 ? along : 0.0), corner.y + (dz == 0 ? along : 0.0)};
		glm::dvec2 const inside{dx * 0.01, dz * 0.01};
		if (double a, b; m_streamer.height_at(point.x - inside.x, point.y - inside.y, a) && m_streamer.height_at(point.x + inside.x, point.y + inside.y, b) && std::abs(a - b) > worst)
		{
			worst = std::abs(a - b);
			where = point;
		}
	}
}

// the steps of the ground where two chunks in memory meet
editor_mode::selftest_result editor_mode::selftest_terrain_seams() const
{
	std::vector<editor_terrain *> chunks;
	m_streamer.collect(chunks);
	std::set<heightmap::chunk_key> keys;
	for (auto const *chunk : chunks)
		keys.insert(chunk->key());
	std::size_t edges{0};
	double worst{0.0};
	glm::dvec2 where{0.0};
	for (auto const &[x, z] : keys)
		for (auto const [dx, dz] : {std::pair{1, 0}, std::pair{0, 1}})
		{
			if (false == keys.contains({x + dx, z + dz}))
				continue;
			++edges;
			selftest_seam_step(heightmap::chunk_corner({x + dx, z + dz}), dx, dz, worst, where);
		}
	WriteLog(format("SELFTEST terrainseams: %zu chunks, %zu edges, the greatest step %.3f m at %.1f %.1f", keys.size(), edges, worst, where.x, where.y));
	return selftest_result::handled;
}

// the models a cell holds, the ones of them not in the scene any more and the ones about to be destroyed
void editor_mode::selftest_count_held(std::span<TAnimModel *const> const sequence, std::set<TAnimModel const *> const &alive, std::size_t &held, std::size_t &gone, std::size_t &retired) const
{
	for (auto const *instance : sequence)
	{
		++held;
		if (false == alive.contains(instance))
			++gone;
		else if (std::ranges::any_of(m_retired, [instance](std::pair<TAnimModel *, int> const &Retired) { return Retired.first == instance; }))
			++retired;
	}
}

// models the cells hold which aren't in the scene any more, or are about to be destroyed
editor_mode::selftest_result editor_mode::selftest_danglers() const
{
	std::set<TAnimModel const *> const alive{simulation::Instances.sequence().begin(), simulation::Instances.sequence().end()};
	std::size_t held{0};
	std::size_t gone{0};
	std::size_t retired{0};
	for (auto const &[key, section] : simulation::Region->all_sections())
	{
		for (auto const &cell : section->m_cells)
			for (auto const *sequence : {&cell.m_instancesopaque, &cell.m_instancetranslucent})
				selftest_count_held(*sequence, alive, held, gone, retired);
	}
	WriteLog(format("SELFTEST danglers: %zu held, %zu gone, %zu retired, %zu waiting", held, gone, retired, m_retired.size()));
	return selftest_result::handled;
}

// the chunks in memory and the brushes
editor_mode::selftest_result editor_mode::selftest_terrain_chunks(std::string_view const command, std::istringstream &words)
{
	if (command == "terrainseams")
		return selftest_terrain_seams();
	if (command == "nmtwait")
	{
		// till the model is in and the chunks waiting for it are made
		if (terrainModel->IsFitting() || m_nmt_state.stage != nmt_state::automatic::idle || false == terrainModel->Pending().empty())
		{
			--m_selftest.next;
			return selftest_result::pause;
		}
		WriteLog("SELFTEST nmtwait: " + terrainModel->Status() + (terrainModel->Error().empty() ? std::string{} : " (" + terrainModel->Error() + ")"));
		return selftest_result::handled;
	}
	if (command == "danglers")
		return selftest_danglers();
	if (command == "terrainmode")
	{
		m_terrain_open = true;
		WriteLog("SELFTEST terrainmode");
		return selftest_result::handled;
	}
	if (command == "terrainsculpt" || command == "terrainpaint" || command == "terrainlevel")
	{
		double x{0.0};
		double z{0.0};
		double radius{10.0};
		double value{1.0};
		int mode{0};
		words >> x >> z >> radius >> value >> mode;
		bool changed{false};
		if (command == "terrainsculpt")
			changed = m_streamer.sculpt(x, z, radius, value);
		else if (command == "terrainlevel")
			changed = m_streamer.level(x, z, radius, value, 1.0, mode);
		else
			changed = m_streamer.paint(x, z, radius, 1.0, static_cast<std::uint16_t>(value));
		forget_ground();
		WriteLog(format("SELFTEST %s %.1f %.1f: %s", std::string{command}.c_str(), x, z, changed ? "changed" : "nothing changed"));
		return selftest_result::handled;
	}
	return selftest_result::unhandled;
}

// the track bed cut out of the terrain
editor_mode::selftest_result editor_mode::selftest_track_bed_cut()
{
	std::multiset<std::string, std::less<>> before;
	for (auto const &patch : m_streamer.patches())
		before.insert(pieceKey(patch));
	terrainTool->CutTrackBed();
	// each piece the cut made or changed, with the extent of its outline, to see how far out its slope was found; the pieces
	// of earlier cuts that it left as they were are not logged
	for (auto const &patch : m_streamer.patches())
	{
		if (false == track_bed::CutAlongTracks(patch.name) || patch.outline.empty())
			continue;
		if (auto const old{before.find(pieceKey(patch))}; old != before.end())
		{
			before.erase(old);
			continue;
		}
		auto low{patch.outline.front()};
		auto high{low};
		for (auto const &point : patch.outline)
		{
			low = glm::min(low, point);
			high = glm::max(high, point);
		}
		WriteLog(format("SELFTEST trackbedcut %s: x %.2f..%.2f z %.2f..%.2f", patch.name.c_str(), low.x, high.x, low.y, high.y));
	}
	return selftest_result::handled;
}

// the modifiers of the terrain, its cuts, the layers of its paint and its touch-ups
editor_mode::selftest_result editor_mode::selftest_terrain_modifiers(std::string_view const command, std::istringstream &words)
{
	if (command == "terrainmodifier")
	{
		heightmap::modifier modifier;
		heightmap::corridor_point a;
		heightmap::corridor_point b;
		double formation{0.0};
		double halfwidth{3.5};
		words >> modifier.name >> a.position.x >> a.position.y >> b.position.x >> b.position.y >> formation >> halfwidth;
		b.formation = formation;
		a.formation = b.formation;
		b.half_width = halfwidth;
		a.half_width = b.half_width;
		modifier.points = {a, b};
		m_streamer.modifier(std::move(modifier));
		forget_ground();
		WriteLog(format("SELFTEST terrainmodifier: %zu modifiers", m_streamer.modifiers().size()));
		return selftest_result::handled;
	}
	if (command == "trackbedcut")
		return selftest_track_bed_cut();
	if (command == "terrainfill")
	{
		int layer{0};
		float feather{0.f};
		float rotation{0.f};
		words >> layer >> feather >> rotation;
		std::vector<glm::dvec3> outline;
		double x;
		double z;
		while (words >> x >> z)
			outline.emplace_back(x, 0.0, z);
		terrainTool->SetFill(layer, feather, rotation, std::move(outline));
		terrainTool->FillArea();
		std::string palette;
		for (auto const &entry : m_streamer.manifest().layers)
			palette += format(" [%s %.1f m %.0f deg]", entry.material.c_str(), entry.size, entry.rotation);
		WriteLog("SELFTEST terrainfill: " + terrainTool->Status() + ", palette" + palette);
		return selftest_result::handled;
	}
	if (command == "terrainturn")
	{
		int layer{0};
		float degrees{0.f};
		words >> layer >> degrees;
		if (layer < 0 || std::cmp_greater_equal(layer, m_streamer.manifest().layers.size()))
		{
			WriteLog(format("SELFTEST terrainturn: no layer %d", layer));
			return selftest_result::handled;
		}
		m_streamer.layer_rotation(static_cast<std::uint16_t>(layer), degrees);
		WriteLog(format("SELFTEST terrainturn %d: %.1f deg", layer, m_streamer.manifest().layers.at(layer).rotation));
		return selftest_result::handled;
	}
	if (command == "terraintouchup")
	{
		int state{1};
		words >> state;
		m_streamer.touch_up(state != 0);
		WriteLog(format("SELFTEST terraintouchup %d", state));
		return selftest_result::handled;
	}
	if (command == "terrainrestore")
	{
		double x{0.0};
		double z{0.0};
		double radius{10.0};
		words >> x >> z >> radius;
		auto const changed{m_streamer.restore_stitching(x, z, radius, 1.0)};
		forget_ground();
		WriteLog(format("SELFTEST terrainrestore %.1f %.1f: %s, touch-ups left %zu", x, z, changed ? "changed" : "nothing changed", m_streamer.touched_up()));
		return selftest_result::handled;
	}
	if (command == "terrainbake")
	{
		std::string name;
		words >> name;
		auto const baked{m_streamer.bake_modifier(name)};
		forget_ground();
		WriteLog(format("SELFTEST terrainbake %s: %s, %zu modifiers left", name.c_str(), baked ? "baked" : "not found", m_streamer.modifiers().size()));
		return selftest_result::handled;
	}
	return selftest_result::unhandled;
}

// terrainwaterdefault <material>, terrainwater <index> <material> <size>
editor_mode::selftest_result editor_mode::selftest_terrain_water(std::string_view const command, std::istringstream &words)
{
	if (command == "terrainwaterdefault")
	{
		std::string material;
		words >> material;
		m_streamer.water_material(material);
	}
	else
	{
		std::size_t index{0};
		std::string material;
		float size{0.f};
		words >> index >> material >> size;
		auto water{m_streamer.water()};
		if (index < water.size())
		{
			water[index].material = material == "-" ? std::string{} : material;
			water[index].size = size;
			m_streamer.water(std::move(water));
		}
	}
	std::string list;
	for (auto const &body : m_streamer.water())
		list += format(" [%s: %s, %.1f m]", body.name.c_str(), body.material.empty() ? "default" : body.material.c_str(), body.size);
	WriteLog("SELFTEST " + std::string{command} + ": default " + m_streamer.manifest().water_material + list);
	return selftest_result::handled;
}

// the chunks selected, the water, the chunks added and the holes
editor_mode::selftest_result editor_mode::selftest_terrain_selected(std::string_view const command, std::istringstream &words)
{
	if (command == "terrainselect")
	{
		int cx{0};
		int cz{0};
		std::string add;
		words >> cx >> cz >> add;
		terrainTool->Select({cx, cz}, add == "add");
		WriteLog(format("SELFTEST terrainselect: %zu selected", terrainTool->SelectedCount()));
		return selftest_result::handled;
	}
	if (command == "terrainremove")
	{
		// the chunks selected taken out, as the button of the chunk panel and Del do
		terrainTool->RemoveSelected();
		WriteLog("SELFTEST terrainremove: " + terrainTool->Status());
		return selftest_result::handled;
	}
	if (command == "terrainresolution")
	{
		float spacing{1.f};
		int paint{1};
		words >> spacing >> paint;
		terrainTool->SetConversion(spacing, paint != 0);
		terrainTool->ConvertSelected();
		WriteLog("SELFTEST terrainresolution: " + terrainTool->Status());
		return selftest_result::handled;
	}
	if (command == "terrainwater" || command == "terrainwaterdefault")
		return selftest_terrain_water(command, words);
	if (command == "terrainadd")
	{
		int count{1};
		float spacing{m_terrain_spacing};
		words >> count >> spacing;
		m_terrain_spacing = heightmap::valid_spacing(spacing);
		terrainTool->AddChunksAround(std::clamp(count, 1, 8));
		WriteLog("SELFTEST terrainadd: " + terrainTool->Status());
		return selftest_result::handled;
	}
	if (command == "terraincut")
	{
		double x{0.0};
		double z{0.0};
		double radius{2.0};
		int cut{1};
		words >> x >> z >> radius >> cut;
		auto const changed{m_streamer.cut(x, z, radius, cut != 0)};
		forget_ground();
		WriteLog(format("SELFTEST terraincut %.1f %.1f: %s", x, z, changed ? "changed" : "nothing changed"));
		return selftest_result::handled;
	}
	return selftest_result::unhandled;
}

// the areas cut and sown, the kinds of the grass
editor_mode::selftest_result editor_mode::selftest_terrain_areas(std::string_view const command, std::istringstream &words)
{
	if (command == "terraincutarea" || command == "terraingrassarea")
	{
		int value{1};
		words >> value;
		std::vector<glm::dvec2> outline;
		double x;
		double z;
		while (words >> x >> z)
			outline.emplace_back(x, z);
		auto const changed{command == "terraincutarea" ? m_streamer.cut(outline, value != 0) : m_streamer.grass(outline, static_cast<std::uint16_t>(std::max(0, value)), value < 0)};
		forget_ground();
		WriteLog(format("SELFTEST %s: %s", std::string{command}.c_str(), changed ? "changed" : "nothing changed"));
		return selftest_result::handled;
	}
	if (command == "terraingrasskind")
	{
		std::string name;
		std::getline(words >> std::ws, name);
		for (auto const &preset : heightmap::grass_presets())
			if (preset.name == name)
				terrainTool->ChooseGrassKind(m_streamer.add_grass_kind(preset));
		WriteLog(format("SELFTEST terraingrasskind %s: %zu kinds", name.c_str(), m_streamer.grass_kinds().size()));
		return selftest_result::handled;
	}
	if (command == "terraingrass")
	{
		double x{0.0};
		double z{0.0};
		double radius{5.0};
		int kind{0};
		int erase{0};
		words >> x >> z >> radius >> kind >> erase;
		auto const changed{m_streamer.grass(x, z, radius, 1.0, static_cast<std::uint16_t>(kind), erase != 0)};
		WriteLog(format("SELFTEST terraingrass %.1f %.1f: %s", x, z, changed ? "changed" : "nothing changed"));
		return selftest_result::handled;
	}
	return selftest_result::unhandled;
}

// fitreport <file>
editor_mode::selftest_result editor_mode::selftest_fit_report(std::istringstream &words)
{
	// after the tracks went onto the terrain, to a file: of each track how far its top of the ballast is off the terrain model (T),
	// of each switch how far its second path is off the plane of the first (P), of each switch and track on timbers common with it,
	// under 2.65 m apart, the most their rails differ in height (K)
	std::string file;
	words >> file;
	selftest_fit_places report{*this, std::ofstream(file)};
	for (auto const *track : simulation::Paths.sequence())
	{
		if (track == nullptr || track->m_editorremoved || track->m_paths.empty() || (track->iCategoryFlag & 15) != 1 || track->eType == tt_Table)
			continue;
		report.add_track(track);
	}
	report.log_pairs();
	report.log_surface_places();
	WriteLog("SELFTEST fitreport: " + file);
	return selftest_result::handled;
}

// gradeline part <count> <name>
void editor_mode::selftest_grade_line_part(std::istringstream &words, double const value)
{
	auto const &state{m_profile};
	// the route cut to <value> tracks on each side of the track named
	std::string name;
	words >> name;
	auto const &spans{state.route.spans};
	auto const at{std::ranges::find_if(spans, [&name](auto const &Span) { return Span.track->name() == name; })};
	if (at != spans.end())
	{
		auto const index{std::distance(spans.begin(), at)};
		auto *first{spans[std::max<std::ptrdiff_t>(0, index - static_cast<std::ptrdiff_t>(value))].track};
		auto *last{spans[std::min<std::ptrdiff_t>(spans.size() - 1, index + static_cast<std::ptrdiff_t>(value))].track};
		profile_open(first, last);
	}
}

// gradeline bump <by> [chainage]
void editor_mode::selftest_grade_line_bump(std::istringstream &words, double const value)
{
	auto &state{m_profile};
	// a point more in the middle of the route, up by that much, and applied
	profile::pvi point;
	double at{state.route.length * 0.5};
	words >> at;
	point.chainage = at;
	point.elevation = profile::elevation(state.line, point.chainage) + value;
	auto &points{state.line.points};
	points.insert(std::ranges::lower_bound(points, point.chainage, {}, &profile::pvi::chainage), point);
	profile_edited();
	profile_apply(false);
	WriteLog("SELFTEST gradeline bump: " + state.status + " " + state.error);
	log_issues(state.issues);
}

// gradeline lift <by>
void editor_mode::selftest_grade_line_lift(double const value)
{
	auto &state{m_profile};
	for (auto &point : state.line.points)
		point.elevation += value;
	profile_check();
	profile_apply(false);
	WriteLog("SELFTEST gradeline lift: " + state.status + " " + state.error);
	log_issues(state.issues);
}

// gradeline move <name> <dx> <dz>
void editor_mode::selftest_grade_line_move(std::string const &word, std::istringstream &words)
{
	// move <name> <dx> <dz>: the track by that in the plan, its ends off the ones it met
	glm::dvec3 offset{0.0};
	words >> offset.x >> offset.z;
	if (auto *track{simulation::Paths.find(word)}; track != nullptr)
	{
		std::vector<std::pair<TTrack *, editor_track::state>> states{{track, editor_track::capture(*track)}};
		editor_track::translate(*track, offset);
		editor_track::commit({track});
		push_track_snapshot(std::move(states), {});
	}
}

// gradeline of <name|selected>, gradeline rename <name> <new>
void editor_mode::selftest_grade_line_of(std::string const &action, std::string const &word, std::istringstream &words)
{
	// of <name|selected>: the line of the track; rename <name> <new>: under the new name, its line going with it
	auto const &name{word};
	std::string renamed;
	words >> renamed;
	auto *track{name == "selected" ? selected_track() : simulation::Paths.find(name)};
	if (track != nullptr && action == "rename" && false == renamed.empty())
		editor_track::rename(*track, renamed);
	grade_lines_load();
	auto const found{track != nullptr ? m_nmt_state.grade_lines.find(grade_line_key(*track)) : m_nmt_state.grade_lines.end()};
	WriteLog(format("SELFTEST gradeline %s %s: %s, line %d%s", action.c_str(), name.c_str(), track != nullptr ? track->name().c_str() : "-", found != m_nmt_state.grade_lines.end() ? found->second : -100,
	                found != m_nmt_state.grade_lines.end() && m_nmt_state.grade_lines_hand.contains(found->first) ? " by hand" : ""));
}

// gradeline pick <x> <z> [1]
void editor_mode::selftest_grade_line_pick(std::istringstream &words, double const value)
{
	auto const &state{m_profile};
	// pick <x> <z> [1]: the track nearest to it clicked while picking, onto the grade line of the route or off it; 1: the track only
	double z{0.0};
	int alone{0};
	words >> z >> alone;
	glm::dvec3 const point{value, 0.0, z};
	TTrack *closest{nullptr};
	auto nearest{10.0};
	for (auto *track : simulation::Paths.sequence())
	{
		if (track == nullptr || track->m_editorremoved || track->m_paths.empty() || track->eType == tt_Table)
			continue;
		if (auto const distance{geometry::plan_distance(editor_track::point_at(*track, editor_track::nearest_parameter(*track, point)), point)}; distance < nearest)
		{
			nearest = distance;
			closest = track;
		}
	}
	if (closest != nullptr)
		grade_line_pick(*closest, alone != 0);
	auto const number{route_grade_line()};
	WriteLog(format("SELFTEST gradeline pick %s: %s; the route on line %d of %zu tracks", closest != nullptr ? closest->name().c_str() : "-", state.status.c_str(), number, grade_line_members(number).size()));
}

// the common grade line of the route open in the profile tool: lift <m>: its design up by that much and applied; hand: its tracks marked
// as edited by hand; off, on: the route
// taken off it and back; whole 0/1: whether the tracks beside go with it; state told in the log
editor_mode::selftest_result editor_mode::selftest_grade_line(std::istringstream &words)
{
	// the word after the action is its number, or the name of a track
	std::string action;
	std::string word;
	words >> action >> word;
	double const value{std::atof(word.c_str())};
	auto &state{m_profile};
	if (action == "part")
		selftest_grade_line_part(words, value);
	if (action == "bump")
		selftest_grade_line_bump(words, value);
	if (action == "lift")
		selftest_grade_line_lift(value);
	else if (action == "off" || action == "on")
		grade_line_take_off(action == "off");
	else if (action == "picking")
		state.picking = value != 0.0;
	else if (action == "move")
		selftest_grade_line_move(word, words);
	else if (action == "of" || action == "rename")
		selftest_grade_line_of(action, word, words);
	else if (action == "pick")
		selftest_grade_line_pick(words, value);
	else if (action == "whole")
		state.whole_grade_line = value != 0.0;
	else if (action == "hand")
	{
		// the tracks of the route marked as edited by hand, without an edit held up by what lies on them
		std::vector<TTrack *> tracks;
		for (auto const &span : state.route.spans)
			tracks.push_back(span.track);
		fitted_set(tracks, true);
	}
	grade_lines_load();
	auto const found{state.route.spans.empty() ? m_nmt_state.grade_lines.end() : m_nmt_state.grade_lines.find(grade_line_key(*state.route.spans.front().track))};
	WriteLog(format("SELFTEST gradeline %s: route %zu tracks, of line %d, %zu beside, whole %d, %zu tracks on lines, %zu by hand", action.c_str(), state.route.spans.size(), found != m_nmt_state.grade_lines.end() ? found->second : -100, grade_line_beside().size(), state.whole_grade_line ? 1 : 0, m_nmt_state.grade_lines.size(), m_nmt_state.grade_lines_hand.size()));
	return selftest_result::handled;
}

// how the grade line of the track was made: h by hand, f fitted, n neither
char editor_mode::selftest_grade_mark(TTrack const &Track)
{
	if (grade_hand(Track))
		return 'h';
	return grade_fitted(Track) ? 'f' : 'n';
}

// trackheights <file>
editor_mode::selftest_result editor_mode::selftest_track_heights(std::istringstream &words)
{
	std::string file;
	words >> file;
	std::ofstream stream{file};
	stream << std::fixed << std::setprecision(4);
	for (auto const *track : simulation::Paths.sequence())
		if (track != nullptr && false == track->m_editorremoved)
			for (auto const &path : track->m_paths)
				stream << track->name() << ' ' << selftest_grade_mark(*track) << ' ' << path.points[segment_data::point::start].y << ' ' << path.points[segment_data::point::end].y << '\n';
	WriteLog("SELFTEST trackheights: " + file);
	return selftest_result::handled;
}

// profiledump <file>
editor_mode::selftest_result editor_mode::selftest_profile_dump(std::istringstream &words)
{
	std::string file;
	words >> file;
	std::ofstream stream{file, std::ios::app};
	stream << std::fixed << std::setprecision(4);
	stream << "R " << m_profile.samples.size() << ' ' << m_profile.line.points.size() << ' ' << m_profile.departure << '\n';
	for (auto const &sample : m_profile.samples)
	{
		double model{std::numeric_limits<double>::quiet_NaN()};
		if (double height; terrainModel->Model().height(sample.position.x, sample.position.z, height))
			model = height + terrainModel->Offset() + (sample.span < m_profile.route.spans.size() && m_profile.route.spans[sample.span].track != nullptr ? m_profile.route.spans[sample.span].track->rail_height() : 0.0);
		stream << "S " << sample.chainage << ' ' << sample.position.y << ' ' << sample.grade << ' ' << (sample.span < m_profile.route.spans.size() && m_profile.route.spans[sample.span].track != nullptr ? m_profile.route.spans[sample.span].track->name() : std::string{"-"}) << ' ' << model << '\n';
	}
	for (auto const &point : m_profile.line.points)
		stream << "P " << point.chainage << ' ' << point.elevation << ' ' << point.radius << '\n';
	// what a fit of the line is told besides: the ends joined, the switches, the heights held, the norms
	auto const &context{m_profile.context};
	auto const &line{m_profile.line};
	stream << "C " << context.length << ' ' << context.start_joined << ' ' << context.start_elevation << ' ' << context.start_grade << ' ' << context.end_joined << ' ' << context.end_elevation << ' ' << context.end_grade << '\n';
	for (auto const &zone : context.switches)
		stream << "Z " << zone.from << ' ' << zone.to << '\n';
	for (auto const &zone : context.humps)
		stream << "H " << zone.from << ' ' << zone.to << '\n';
	for (auto const &[chainage, elevation] : context.fixed)
		stream << "F " << chainage << ' ' << elevation << '\n';
	stream << "L " << line.speed << ' ' << line.norms.grade_max << ' ' << line.norms.grade_switch_max << ' ' << line.norms.radius_factor << ' ' << line.norms.radius_min << ' ' << line.norms.curve_threshold << ' ' << line.norms.element_min << ' '
	       << line.norms.fixed_tolerance << ' ' << line.join_start << ' ' << line.join_end << '\n';
	WriteLog("SELFTEST profiledump: " + file);
	return selftest_result::handled;
}

// the grade line the track is on, -100 with none
int editor_mode::selftest_line_of(TTrack const &Track)
{
	auto const found{m_nmt_state.grade_lines.find(grade_line_key(Track))};
	return found != m_nmt_state.grade_lines.end() ? found->second : -100;
}

// besidedump <file>
editor_mode::selftest_result editor_mode::selftest_beside_dump(std::istringstream &words)
{
	std::string file;
	words >> file;
	std::ofstream stream{file, std::ios::app};
	stream << std::fixed << std::setprecision(3);
	grade_lines_load();
	std::unordered_set<TTrack const *> route;
	for (auto const &span : m_profile.route.spans)
	{
		route.insert(span.track);
		stream << "T " << span.track->name() << ' ' << selftest_line_of(*span.track) << ' ' << selftest_grade_mark(*span.track) << '\n';
	}
	auto const spots{spots_beside(route)};
	auto const &samples{m_profile.samples};
	for (std::size_t i = 0; i + 1 < samples.size(); i += 5)
	{
		auto const &here{samples[i]};
		auto const along{glm::normalize(geometry::plan_of(samples[i + 1].position - here.position))};
		std::array<beside_spot const *, 2> sides{nullptr, nullptr};
		std::array<double, 2> across{6.0, 6.0};
		find_sides(here.position, along, spots, sides, across);
		auto const *track{here.span < m_profile.route.spans.size() ? m_profile.route.spans[here.span].track : nullptr};
		stream << "B " << here.chainage << ' ' << here.position.y << ' ' << (track != nullptr ? track->name() : std::string{"-"}) << ' ' << (track != nullptr ? selftest_line_of(*track) : -100);
		for (int k = 0; k < 2; ++k)
			if (sides[k] != nullptr)
				stream << " | " << sides[k]->track->name() << ' ' << selftest_line_of(*sides[k]->track) << ' ' << across[k] << ' ' << sides[k]->position.y - here.position.y;
			else
				stream << " | -";
		stream << '\n';
	}
	WriteLog("SELFTEST besidedump: " + file);
	return selftest_result::handled;
}

// a design which leaves the track, kept: by how much it did when it was kept; the place where it's the furthest off
void editor_mode::selftest_log_departure(TTrack const *from, TTrack const *to, double const kept) const
{
	double worst{0.0};
	std::size_t at{0};
	for (std::size_t k = 0; k < m_profile.samples.size(); ++k)
		if (auto const off{std::abs(profile::elevation(m_profile.line, m_profile.samples[k].chainage) - m_profile.samples[k].position.y)}; off > worst)
		{
			worst = off;
			at = k;
		}
	std::string zone;
	if (false == m_profile.samples.empty())
		for (auto const &one : m_profile.context.switches)
			if (m_profile.samples[at].chainage >= one.from - 5.0 && m_profile.samples[at].chainage <= one.to + 5.0)
				zone += format(" [%.1f..%.1f %s]", one.from, one.to, one.name.c_str());
	if (false == m_profile.samples.empty())
		WriteLog(format("SELFTEST profileaudit off: %s .. %s, %.0f m, %.3f m off at %.1f on %s, kept departure %.3f;%s %s", from->name().c_str(), to->name().c_str(), m_profile.route.length, worst, m_profile.samples[at].chainage,
		                m_profile.route.spans[m_profile.samples[at].span].track->name().c_str(), kept, zone.c_str(), m_profile.status.c_str()));
}

// every design kept in the scenery opened as the profile opens it: how many have errors, how many were read from the track again
editor_mode::selftest_result editor_mode::selftest_profile_audit()
{
	profile_library_load();
	std::size_t gone{0};
	std::size_t failing{0};
	std::size_t retaken{0};
	auto const count{m_profiles.size()};
	for (std::size_t i = 0; i < count; ++i)
	{
		auto const entry{m_profiles[i]};
		TTrack *from{nullptr};
		TTrack *to{nullptr};
		if (false == profile_stored_route(entry, &from, &to).has_value())
		{
			if (++gone <= 5)
			{
				// what the route between the ends found is against the design
				auto const routes{routes_of(entry)};
				WriteLog(format("SELFTEST profileaudit: no route for the design of %.1f m from %.2f %.2f %.2f to %.2f %.2f %.2f;%s", entry.length, entry.start.x, entry.start.y, entry.start.z, entry.end.x, entry.end.y, entry.end.z, routes.c_str()));
			}
			continue;
		}
		profile_open_stored(i);
		// the design leaves the track by more than what it's read again from it for
		if (m_profile.departure > 0.02)
		{
			++retaken;
			selftest_log_departure(from, to, entry.departure);
		}
		std::string errors;
		for (auto const &issue : m_profile.issues)
			if (issue.error)
				errors += " | " + issue.text;
		if (false == errors.empty())
		{
			++failing;
			WriteLog(format("SELFTEST profileaudit: %s .. %s, %.0f m, departure %.3f m; %s%s", from->name().c_str(), to->name().c_str(), m_profile.route.length, m_profile.departure, m_profile.status.c_str(), errors.c_str()));
		}
	}
	WriteLog(format("SELFTEST profileaudit: %zu designs, %zu with errors, %zu off the track by over 2 cm, %zu with no route", count, failing, retaken, gone));
	return selftest_result::handled;
}

// gradelines <file>
editor_mode::selftest_result editor_mode::selftest_grade_lines(std::istringstream &words)
{
	// the shared grade lines to a file for the map of them: name, line, kind, points of the plan with the height
	std::string file;
	words >> file;
	std::ofstream stream(file);
	for (auto const *track : simulation::Paths.sequence())
	{
		if (track == nullptr || track->m_editorremoved || track->m_paths.empty() || (track->iCategoryFlag & 15) != 1)
			continue;
		auto const found{m_nmt_state.grade_lines.find(grade_line_key(*track))};
		auto const line{found != m_nmt_state.grade_lines.end() ? found->second : nmt_state::grade_line_own};
		for (auto const &path : track->m_paths)
		{
			geometry::bezier const curve{path};
			stream << track->name() << ' ' << line << ' ' << (track->eType == tt_Switch ? 's' : 'n');
			for (int i = 0; i <= 6; ++i)
			{
				auto const point{curve.point(i / 6.0)};
				stream << ' ' << point.x << ' ' << point.z << ' ' << point.y;
			}
			stream << '\n';
		}
	}
	WriteLog("SELFTEST gradelines: " + file);
	return selftest_result::handled;
}

// the tools of the terrain, the tracks and their grade lines told to files
editor_mode::selftest_result editor_mode::selftest_terrain_reports(std::string_view const command, std::istringstream &words)
{
	if (command == "terraintool")
	{
		std::string name;
		words >> name;
		// by the name of the tool, in the order of terrain_tool; none for a name it hasn't
		static std::array<std::string_view, 13> const names{"none", "chunks", "sculpt", "smooth", "level", "paint", "spacing", "water", "restore", "fill", "holes", "grass", "fields"};
		auto const found{std::ranges::find(names, name)};
		terrainTool->PutAway();
		if (found != names.end())
			terrainTool->Choose(static_cast<TerrainTool::ToolKind>(found - names.begin()));
		terrainTool->SetBrushRadius(3.0f);
		WriteLog("SELFTEST terraintool " + name);
		return selftest_result::handled;
	}
	if (command == "terraincursor")
	{
		glm::dvec3 world;
		auto const found{terrainTool->Cursor(world)};
		WriteLog(format("SELFTEST terraincursor: %s %.2f %.2f %.2f", found ? "ground" : "none", world.x, world.y, world.z));
		return selftest_result::handled;
	}
	if (command == "fitreport")
		return selftest_fit_report(words);
	if (command == "gradeline")
		return selftest_grade_line(words);
	// the heights of the ends of the paths of all the tracks to the file, for two states of the scenery to be compared, the stay of each
	if (command == "trackheights")
		return selftest_track_heights(words);
	// the route open in the profile tool, as it lies and as the grade line reads it: S chainage height grade track, P chainage height radius
	if (command == "profiledump")
		return selftest_profile_dump(words);
	// the tracks beside the route open in the profile tool, every 5 m: T track line, B chainage height track line across height of the nearest
	// nearly parallel track under 6 m on each side
	if (command == "besidedump")
		return selftest_beside_dump(words);
	if (command == "profileaudit")
		return selftest_profile_audit();
	if (command == "gradelines")
		return selftest_grade_lines(words);
	if (command == "nmtstate")
	{
		// how far the tracks going onto the terrain are
		WriteLog(format("SELFTEST nmtstate stage %d, lines %zu, refused %zu, left %zu, squares waiting %zu: %s", static_cast<int>(m_nmt_state.stage), m_nmt_state.lines, m_nmt_state.refused, m_nmt_state.left.size(), terrainModel->Model().waiting(), terrainModel->Status().c_str()));
		return selftest_result::handled;
	}
	return selftest_result::unhandled;
}

// terrainprobe <x> <z>
editor_mode::selftest_result editor_mode::selftest_terrain_probe(std::istringstream &words) const
{
	double x{0.0};
	double z{0.0};
	double height{0.0};
	words >> x >> z;
	auto const *chunk{m_streamer.terrain_at(x, z)};
	std::string materials;
	if (chunk != nullptr)
		for (std::size_t slot = 0; slot < std::max<std::size_t>(1, chunk->data().layer_count()); ++slot)
		{
			auto const layer{chunk->data().layers[slot]};
			auto const &palette{m_streamer.manifest().layers};
			materials += (layer < palette.size() ? palette[layer].material : std::string{"?"}) + " ";
		}
	auto const found{m_streamer.height_at(x, z, height)};
	std::string grid;
	if (chunk != nullptr)
		grid = grid_text(chunk->data(), x, z);
	WriteLog(format("SELFTEST terrainprobe %.1f %.1f: %s %.3f, %zu chunks, materials %s%s", x, z, found ? "height" : "no terrain", height, m_streamer.resident(), materials.c_str(), grid.c_str()));
	return selftest_result::handled;
}

// the ground of the scenery converted to the terrain, the files it's read from told in the log
editor_mode::selftest_result editor_mode::selftest_terrain_convert()
{
	load_ground_files();
	for (auto const &source : m_ground_conversion.files)
	{
		glm::dvec3 low{1e30};
		glm::dvec3 high{-1e30};
		for (auto index = source.first; index < source.first + source.count; ++index)
			for (auto const &vertex : m_ground_conversion.triangles[index])
			{
				low = glm::min(low, vertex);
				high = glm::max(high, vertex);
			}
		WriteLog("SELFTEST terrain file " + source.file + (source.text ? " (text): " : " (binary): ") + source.message +
		         format(", from %.1f %.1f %.1f to %.1f %.1f %.1f", low.x, low.y, low.z, high.x, high.y, high.z));
	}
	m_ground_conversion.status = convert_ground();
	WriteLog("SELFTEST terrainconvert: " + m_ground_conversion.status);
	return selftest_result::handled;
}

// the terrain pulled to the tracks, the ground in memory and at a point, the ground of the files converted
editor_mode::selftest_result editor_mode::selftest_terrain_ground(std::string_view const command, std::istringstream &words)
{
	if (command == "trackterrain")
	{
		// the terrain drawn to the named tracks, or their formations taken out of it, as the buttons of the panel of the tracks
		std::string action;
		words >> action;
		std::vector<TTrack *> tracks;
		for (std::string name; words >> name;)
			if (auto *track{simulation::Paths.find(name)})
				tracks.push_back(track);
		if (auto *selected{selected_track()}; tracks.empty() && selected != nullptr)
			tracks.push_back(selected);
		if (action == "pull")
			terrainModel->PullTerrain(tracks);
		else if (action == "restore")
			terrainModel->RestoreTerrain(tracks);
		else
			for (auto const &modifier : m_streamer.modifiers())
				WriteLog("SELFTEST trackterrain modifier " + modifier.name);
		WriteLog(format("SELFTEST trackterrain %s %zu tracks: %s, %zu modifiers", action.c_str(), tracks.size(), terrainModel->Status().c_str(), m_streamer.modifiers().size()));
		return selftest_result::handled;
	}
	if (command == "terrainhash")
	{
		// the heights of the chunks in memory hashed, to compare the ground two builds made
		std::vector<editor_terrain *> chunks;
		m_streamer.collect(chunks);
		std::ranges::sort(chunks, [](editor_terrain const *A, editor_terrain const *B) { return A->key() < B->key(); });
		std::uint64_t hash{1469598103934665603ULL};
		for (auto const *chunk : chunks)
			for (auto const height : chunk->heights())
			{
				auto const bits{std::bit_cast<std::uint32_t>(height)};
				hash = (hash ^ bits) * 1099511628211ULL;
			}
		WriteLog(format("SELFTEST terrainhash: %zu chunks, %016llx", chunks.size(), static_cast<unsigned long long>(hash)));
		return selftest_result::handled;
	}
	if (command == "terrainprobe")
		return selftest_terrain_probe(words);
	if (command == "terrainconvert")
		return selftest_terrain_convert();
	return selftest_result::unhandled;
}

editor_mode::selftest_result editor_mode::selftest_terrain(std::string_view const command, std::istringstream &words)
{
	for (auto const group : {&editor_mode::selftest_terrain_orthophoto, &editor_mode::selftest_terrain_layers, &editor_mode::selftest_terrain_model, &editor_mode::selftest_terrain_tracks, &editor_mode::selftest_terrain_fit, &editor_mode::selftest_terrain_chunks, &editor_mode::selftest_terrain_modifiers, &editor_mode::selftest_terrain_selected, &editor_mode::selftest_terrain_areas, &editor_mode::selftest_terrain_reports, &editor_mode::selftest_terrain_ground})
		if (auto const result{(this->*group)(command, words)}; result != selftest_result::unhandled)
			return result;
	return selftest_result::unhandled;
}
