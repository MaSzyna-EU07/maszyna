/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// F5 Terrain, Fields: the track bed, the embankments and the cuttings cut out along the formation modifiers of the terrain as
// painted surfaces of their own, in pieces named after the nearest track and its kilometres ("L132 t1 torowisko km 012.300-012.400",
// "... nasyp L km ...", "... przekop P km ..."), to be given textures of their own

#include "stdafx.h"
#include "application/editormode.h"
#include "application/editormodeshared.h"
#include "simulation/simulation.h"
#include "utilities/Logs.h"
#include "utilities/translation.h"
#include "world/Track.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <format>
#include <limits>
#include <regex>
#include <string>
#include <string_view>
#include <unordered_map>
#include <vector>

namespace
{

double constexpr kNameCell{200.0}; // m, the squares the tracks are looked up in to name a piece
double constexpr kAxisCell{50.0}; // m, the squares the axes of the modifiers are looked up in for the borders between them

std::int64_t cellKey(double const X, double const Z, double const Cell)
{
	return (static_cast<std::int64_t>(std::floor(X / Cell)) << 32) ^ (static_cast<std::int64_t>(std::floor(Z / Cell)) & 0xffffffff);
}

// the name of a line from the name of a track: L132_t1_00491 -> L132 t1, zw0001_lacz_00000 -> zw0001 lacz
std::string lineName(std::string Name)
{
	static std::regex const number{"_\\d+$"};
	static std::regex const track{"_(t\\d\\w?)$"};
	Name = std::regex_replace(Name, number, "");
	Name = std::regex_replace(Name, track, " $1");
	std::ranges::replace(Name, '_', ' ');
	return Name;
}

// the tracks of the scenery by squares, to name the pieces after the nearest
class trackNames
{
  public:
	trackNames()
	{
		for (auto *track : simulation::Paths.sequence())
		{
			if (track == nullptr || track->name().empty())
				continue;
			auto const at{track->location()};
			m_grid[cellKey(at.x, at.z, kNameCell)].emplace_back(glm::dvec2{at.x, at.z}, lineName(track->name()));
		}
	}

	std::string nearest(glm::dvec2 const &Point) const
	{
		double best{std::numeric_limits<double>::max()};
		std::string found;
		for (int dz = -1; dz <= 1; ++dz)
			for (int dx = -1; dx <= 1; ++dx)
				nearestIn(cellKey(Point.x + dx * kNameCell, Point.y + dz * kNameCell, 1.0 * kNameCell), Point, best, found);
		return found;
	}

  private:
	void nearestIn(std::int64_t const Key, glm::dvec2 const &Point, double &Best, std::string &Found) const
	{
		auto const lookup{m_grid.find(Key)};
		if (lookup == m_grid.end())
			return;
		for (auto const &[position, name] : lookup->second)
			if (auto const distance{glm::distance(position, Point)}; distance < Best)
			{
				Best = distance;
				Found = name;
			}
	}

	std::unordered_map<std::int64_t, std::vector<std::pair<glm::dvec2, std::string>>> m_grid;
};

// the axis of a modifier every Step metres: the points, the formation, the half width, the stations and the normals to the left
struct axis
{
	std::vector<glm::dvec2> points;
	std::vector<double> formation;
	std::vector<double> halfWidth;
	std::vector<double> station;
	std::vector<glm::dvec2> left;

	std::size_t size() const { return points.size(); }
	// the point Offset metres to the side (0 left, 1 right) of the K-th point
	glm::dvec2 aside(std::size_t const K, int const Side, double const Offset) const { return points[K] + left[K] * (Side == 0 ? Offset : -Offset); }
};

axis resampled(heightmap::modifier const &Modifier, double const Step)
{
	axis result;
	auto const &points{Modifier.points};
	std::vector<double> along{0.0};
	for (std::size_t i = 1; i < points.size(); ++i)
		along.push_back(along.back() + glm::distance(points[i].position, points[i - 1].position));
	auto const total{along.back()};
	auto const count{std::max<std::size_t>(1, static_cast<std::size_t>(std::ceil(total / Step)))};
	std::size_t segment{0};
	for (std::size_t n = 0; n <= count; ++n)
	{
		auto const s{total * static_cast<double>(n) / static_cast<double>(count)};
		while (segment + 2 < points.size() && along[segment + 1] < s)
			++segment;
		auto const span{std::max(1e-9, along[segment + 1] - along[segment])};
		auto const t{std::clamp((s - along[segment]) / span, 0.0, 1.0)};
		auto const &a{points[segment]};
		auto const &b{points[segment + 1]};
		result.points.push_back(glm::mix(a.position, b.position, t));
		result.formation.push_back(std::lerp(a.formation, b.formation, t));
		result.halfWidth.push_back(std::lerp(a.half_width, b.half_width, t));
		result.station.push_back(s);
	}
	auto const size{result.points.size()};
	for (std::size_t k = 0; k < size; ++k)
	{
		auto const &before{result.points[k > 0 ? k - 1 : k]};
		auto const &after{result.points[k + 1 < size ? k + 1 : k]};
		auto direction{after - before};
		auto const length{glm::length(direction)};
		direction = length > 1e-9 ? direction / length : glm::dvec2{1.0, 0.0};
		result.left.emplace_back(-direction.y, direction.x);
	}
	return result;
}

// the axes of the modifiers every metre, for the borders between tracks side by side
class axisGrid
{
  public:
	void add(axis const &Fine, std::size_t const Owner)
	{
		for (std::size_t k = 0; k < Fine.size(); ++k)
			m_cells[cellKey(Fine.points[k].x, Fine.points[k].y, kAxisCell)].push_back({Fine.points[k], Owner, Fine.station[k]});
	}

	// on each side of the K-th point of the axis of Owner, the offset from which another axis is nearer; infinite where there's none
	std::array<double, 2> limits(axis const &Line, std::size_t const K, std::size_t const Owner, double const Range) const
	{
		std::array<double, 2> limit{std::numeric_limits<double>::infinity(), std::numeric_limits<double>::infinity()};
		auto const &p{Line.points[K]};
		auto const cells{static_cast<int>(std::ceil(Range / kAxisCell))};
		for (int dz = -cells; dz <= cells; ++dz)
			for (int dx = -cells; dx <= cells; ++dx)
				limitsIn(cellKey(p.x + dx * kAxisCell, p.y + dz * kAxisCell, kAxisCell), {Line, K, Owner, Range}, limit);
		return limit;
	}

  private:
	struct point
	{
		glm::dvec2 position;
		std::size_t owner;
		double station;
	};
	struct query
	{
		axis const &line;
		std::size_t k;
		std::size_t owner;
		double range;
	};

	void limitsIn(std::int64_t const Key, query const &Query, std::array<double, 2> &Limit) const
	{
		auto const lookup{m_cells.find(Key)};
		if (lookup == m_cells.end())
			return;
		for (auto const &other : lookup->second)
		{
			// the axis itself, nearby along it, isn't a neighbour
			if (other.owner == Query.owner && std::abs(other.station - Query.line.station[Query.k]) <= 3.0 * Query.range)
				continue;
			auto const q{other.position - Query.line.points[Query.k]};
			if (glm::dot(q, q) > Query.range * Query.range)
				continue;
			// the point of the normal as far from both axes
			for (int side = 0; side < 2; ++side)
				if (auto const along{glm::dot(q, Query.line.left[Query.k] * (side == 0 ? 1.0 : -1.0))}; along > 1e-6)
					Limit[side] = std::min(Limit[side], glm::dot(q, q) / (2.0 * along));
		}
	}

	std::unordered_map<std::int64_t, std::vector<point>> m_cells;
};

// what the cut takes from the settings
struct bedOptions
{
	double length; // the longest piece along the axis
	double reach; // the farthest a slope goes from the edge of the track bed
	double tolerance; // how far off the slope of the modifier the ground may be, still the slope
	double leastSlope; // a narrower slope isn't a piece of its own
};

// one side of an axis: where the track bed ends, where its slope ends, and the kind of the slope (1 embankment, -1 cutting, 0 none)
struct sideProfile
{
	std::vector<double> edge;
	std::vector<double> outer;
	std::vector<int> kind;
};

// the slopes of one side found from the ground, then smoothed along the axis
class slopeFinder
{
  public:
	slopeFinder(terrain_streamer &Streamer, axis const &Line, heightmap::modifier const &Modifier, bedOptions const &Options)
	    : m_streamer{Streamer}, m_line{Line}, m_slope{std::max(0.1, Modifier.slope)}, m_rounding{Modifier.rounding}, m_options{Options}
	{
	}

	sideProfile find(int const Side, std::vector<double> const &Limit)
	{
		auto const count{m_line.size()};
		sideProfile profile;
		profile.edge.resize(count);
		profile.outer.resize(count);
		profile.kind.assign(count, 0);
		for (std::size_t k = 0; k < count; ++k)
		{
			profile.edge[k] = std::min(m_line.halfWidth[k], Limit[k]);
			profile.outer[k] = profile.edge[k];
			if (profile.edge[k] < m_line.halfWidth[k] - 1e-6)
				continue; // a track beside: no slope between them
			findAt(k, Side, Limit[k], profile);
		}
		fillGaps(profile, Limit);
		dropShort(profile);
		smoothEnds(profile, Limit);
		return profile;
	}

  private:
	bool height(glm::dvec2 const &At, double &Height) { return m_streamer.height_at(At.x, At.y, Height, true); }

	// the kind from the rise of the ground 1-3 m out of the edge, then along the ray as long as the ground keeps to the slope
	void findAt(std::size_t const K, int const Side, double const Limit, sideProfile &Profile)
	{
		auto const halfWidth{m_line.halfWidth[K]};
		auto const form{m_line.formation[K]};
		double rise{0.0};
		int found{0};
		for (int step = 0; step <= 4; ++step)
		{
			double ground{0.0};
			if (height(m_line.aside(K, Side, halfWidth + 1.0 + 0.5 * step), ground))
			{
				rise += ground - form;
				++found;
			}
		}
		if (found == 0 || std::abs(rise / found) < 0.1)
			return; // the ground at the level of the formation: no slope
		auto const fill{rise < 0.0};
		double end{0.0};
		auto const farthest{static_cast<int>(std::floor(std::min(m_options.reach, Limit - halfWidth) / 0.5))};
		for (int step = 1; step <= farthest; ++step)
		{
			auto const offset{0.5 * step};
			double ground{0.0};
			auto const expected{fill ? form - offset / m_slope : form + offset / m_slope};
			if (false == height(m_line.aside(K, Side, halfWidth + offset), ground) || std::abs(ground - expected) >= m_options.tolerance)
				break;
			end = offset;
		}
		end = std::min(end + 0.5 + m_rounding * 0.5, m_options.reach);
		if (end < m_options.leastSlope)
			return;
		Profile.outer[K] = std::min(halfWidth + end, Limit);
		Profile.kind[K] = fill ? 1 : -1;
	}

	// gaps of up to 3 samples between the same slope filled, their outer edge between the ones round them
	void fillGaps(sideProfile &Profile, std::vector<double> const &Limit) const
	{
		auto const count{m_line.size()};
		std::size_t k{0};
		while (k < count)
		{
			if (Profile.kind[k] != 0)
			{
				++k;
				continue;
			}
			auto j{k};
			while (j < count && Profile.kind[j] == 0)
				++j;
			if (gapBetween(Profile, k, j))
				for (auto n = k; n < j; ++n)
				{
					Profile.kind[n] = Profile.kind[k - 1];
					auto const t{static_cast<double>(n - (k - 1)) / static_cast<double>(j - (k - 1))};
					Profile.outer[n] = std::min(std::lerp(Profile.outer[k - 1], Profile.outer[j], t), Limit[n]);
				}
			k = j;
		}
	}

	bool gapBetween(sideProfile const &Profile, std::size_t const From, std::size_t const To) const
	{
		if (From == 0 || To >= m_line.size() || To - From > 3 || Profile.kind[From - 1] != Profile.kind[To])
			return false;
		for (auto n = From; n < To; ++n)
			if (Profile.edge[n] < m_line.halfWidth[n] - 1e-6)
				return false;
		return true;
	}

	// slopes shorter than 3 samples dropped
	void dropShort(sideProfile &Profile) const
	{
		auto const count{m_line.size()};
		std::size_t k{0};
		while (k < count)
		{
			if (Profile.kind[k] == 0)
			{
				++k;
				continue;
			}
			auto j{k};
			while (j < count && Profile.kind[j] == Profile.kind[k])
				++j;
			if (j - k < 3)
				for (auto n = k; n < j; ++n)
				{
					Profile.kind[n] = 0;
					Profile.outer[n] = Profile.edge[n];
				}
			k = j;
		}
	}

	// the end of the slope the median of 5 samples
	void smoothEnds(sideProfile &Profile, std::vector<double> const &Limit) const
	{
		auto const count{static_cast<std::ptrdiff_t>(m_line.size())};
		auto const raw{Profile.outer};
		for (std::ptrdiff_t k = 0; k < count; ++k)
		{
			if (Profile.kind[k] == 0)
				continue;
			std::array<double, 5> window{};
			for (std::ptrdiff_t d = -2; d <= 2; ++d)
				window[d + 2] = raw[std::clamp<std::ptrdiff_t>(k + d, 0, count - 1)];
			std::ranges::nth_element(window, window.begin() + 2);
			Profile.outer[k] = std::max(std::min(window[2], Limit[k]), m_line.halfWidth[k] + m_options.leastSlope);
		}
	}

	terrain_streamer &m_streamer;
	axis const &m_line;
	double m_slope;
	double m_rounding;
	bedOptions m_options;
};

struct piece
{
	std::string name;
	bool bed{false};
	std::vector<glm::dvec2> outline;
};

std::string kilometres(axis const &Line, std::size_t const A, std::size_t const B)
{
	return std::format("{:07.3f}-{:07.3f}", Line.station[A] / 1000.0, Line.station[B] / 1000.0);
}

// the track bed every Length metres
void bedPieces(axis const &Line, std::array<sideProfile, 2> const &Sides, std::string const &Base, double const Length, std::vector<piece> &Out)
{
	auto const count{Line.size()};
	auto const parts{std::max<std::size_t>(1, static_cast<std::size_t>(std::ceil(Line.station.back() / Length - 1e-9)))};
	std::vector<std::size_t> bounds{0};
	for (std::size_t p = 1; p < parts; ++p)
	{
		auto const at{std::ranges::lower_bound(Line.station, static_cast<double>(p) * Length)};
		bounds.push_back(static_cast<std::size_t>(std::distance(Line.station.begin(), std::min(at, Line.station.end() - 1))));
	}
	bounds.push_back(count - 1);
	std::ranges::sort(bounds);
	auto const repeated{std::ranges::unique(bounds)};
	bounds.erase(repeated.begin(), repeated.end());
	for (std::size_t b = 0; b + 1 < bounds.size(); ++b)
	{
		piece made;
		made.name = std::format("{} torowisko km {}", Base, kilometres(Line, bounds[b], bounds[b + 1]));
		made.bed = true;
		for (auto k = bounds[b]; k <= bounds[b + 1]; ++k)
			made.outline.push_back(Line.aside(k, 0, Sides[0].edge[k]));
		for (auto k = bounds[b + 1] + 1; k-- > bounds[b];)
			made.outline.push_back(Line.aside(k, 1, Sides[1].edge[k]));
		Out.push_back(std::move(made));
	}
}

// a run of samples of one slope on a side, split every Length metres, the pieces next to each other sharing a point
void slopeRun(axis const &Line, sideProfile const &Side, int const Index, std::pair<std::size_t, std::size_t> const Run, std::string const &Base, double const Length,
              std::vector<piece> &Out)
{
	auto const fill{Side.kind[Run.first] > 0};
	auto start{Run.first};
	while (start < Run.second)
	{
		auto end{start};
		while (end + 1 <= Run.second && Line.station[end + 1] - Line.station[start] <= Length + 1e-6)
			++end;
		end = std::max(end, start + 1);
		piece made;
		made.name = std::format("{} {} {} km {}", Base, fill ? "nasyp" : "przekop", Index == 0 ? "L" : "P", kilometres(Line, start, end));
		for (auto n = start; n <= end; ++n)
			made.outline.push_back(Line.aside(n, Index, Side.edge[n]));
		for (auto n = end + 1; n-- > start;)
			made.outline.push_back(Line.aside(n, Index, Side.outer[n]));
		Out.push_back(std::move(made));
		start = end;
	}
}

void slopePieces(axis const &Line, std::array<sideProfile, 2> const &Sides, std::string const &Base, double const Length, std::vector<piece> &Out)
{
	auto const count{Line.size()};
	for (int side = 0; side < 2; ++side)
	{
		auto const &profile{Sides[side]};
		std::size_t k{0};
		while (k < count)
		{
			if (profile.kind[k] == 0)
			{
				++k;
				continue;
			}
			auto j{k};
			while (j + 1 < count && profile.kind[j + 1] == profile.kind[k])
				++j;
			slopeRun(Line, profile, side, {k, j}, Base, Length, Out);
			k = j + 1;
		}
	}
}

bool cutAlongTracks(std::string_view const Name)
{
	if (Name.find(" km ") == std::string_view::npos)
		return false;
	return Name.find(" torowisko ") != std::string_view::npos || Name.find(" nasyp ") != std::string_view::npos || Name.find(" przekop ") != std::string_view::npos;
}

} // namespace

void editor_mode::render_track_bed_options()
{
	auto &settings{m_track_bed};
	ImGui::TextWrapped("%s", STR_C("Along the formation modifiers of the terrain (the ones the tracks shape it with) the track bed, the embankments and the cuttings "
	                               "are cut out as painted surfaces of their own, each up to the length below, to be given textures of their own. "
	                               "The material chosen in the palette goes on all of them"));
	ImGui::TextDisabled(STR_C("Formation modifiers: %zu"), m_streamer.modifiers().size());
	ImGui::SetNextItemWidth(120.0f);
	ImGui::DragFloat(STR_C("Longest piece (m)"), &settings.length, 1.0f, 10.0f, 500.0f, "%.0f");
	ImGui::SetNextItemWidth(120.0f);
	ImGui::DragFloat(STR_C("Farthest slope (m)"), &settings.reach, 1.0f, 5.0f, 200.0f, "%.0f");
	item_tooltip(STR_C("From the edge of the track bed; the slope ends sooner where it meets the ground"));
	ImGui::SetNextItemWidth(120.0f);
	ImGui::DragFloat(STR_C("Track bed into the slope (m)"), &settings.bed_feather, 0.05f, 0.0f, 10.0f, "%.2f");
	item_tooltip(STR_C("The transition from the material of the track bed into the one of the slope"));
	ImGui::SetNextItemWidth(120.0f);
	ImGui::DragFloat(STR_C("Slope into the ground (m)"), &settings.slope_feather, 0.05f, 0.0f, 20.0f, "%.2f");
	item_tooltip(STR_C("The transition from the material of the slope into the ground around"));
	grass_choice(STR_C("3D grass on the track bed##bed"), settings.bed_grass);
	grass_choice(STR_C("3D grass on the slopes##bed"), settings.slope_grass);
	ImGui::SetNextItemWidth(120.0f);
	ImGui::DragFloat(STR_C("Noise of the edge (m)##bed"), &settings.noise, 0.05f, 0.0f, 10.0f, "%.2f");
	ImGui::SetNextItemWidth(120.0f);
	ImGui::DragFloat(STR_C("Waves of the noise (m)##bed"), &settings.noise_scale, 0.1f, 0.5f, 50.0f, "%.1f");
	settings.noise = std::max(0.0f, settings.noise);
	settings.noise_scale = std::max(0.5f, settings.noise_scale);
	ImGui::SetNextItemWidth(120.0f);
	ImGui::DragFloat(STR_C("Slope tolerance (m)"), &settings.tolerance, 0.01f, 0.02f, 1.0f, "%.2f");
	item_tooltip(STR_C("How far the ground may lie off the slope of the modifier (1:1.5) and still count as the slope"));
	int scope{settings.everywhere ? 1 : 0};
	ImGui::RadioButton(STR_C("Around the camera##bed"), &scope, 0);
	ImGui::SameLine();
	ImGui::RadioButton(STR_C("The whole scenery##bed"), &scope, 1);
	settings.everywhere = scope == 1;
	if (false == settings.everywhere)
	{
		ImGui::SameLine();
		ImGui::SetNextItemWidth(90.0f);
		ImGui::DragFloat(STR_C("m##bed"), &settings.radius, 10.0f, 100.0f, 20000.0f, "%.0f");
	}
	ImGui::BeginDisabled(m_streamer.modifiers().empty() || m_streamer.manifest().layers.empty());
	if (main_button(STR_C("Cut the track bed and the slopes"), ImVec2(-FLT_MIN, tall_button_height())))
		cut_track_bed();
	ImGui::EndDisabled();
	item_tooltip(STR_C("The pieces cut before along the same modifiers are made anew. Ctrl+Z takes it back"));
}

std::vector<std::size_t> editor_mode::track_bed_modifiers() const
{
	auto const &settings{m_track_bed};
	glm::dvec2 const camera{Camera.Pos.x, Camera.Pos.z};
	auto const &modifiers{m_streamer.modifiers()};
	std::vector<std::size_t> chosen;
	for (std::size_t i = 0; i < modifiers.size(); ++i)
	{
		if (modifiers[i].points.size() < 2)
			continue;
		if (false == settings.everywhere)
		{
			auto const [low, high]{modifiers[i].bounds()};
			if (glm::distance(glm::clamp(camera, low, high), camera) > settings.radius)
				continue;
		}
		chosen.push_back(i);
	}
	return chosen;
}

void editor_mode::cut_track_bed()
{
	auto const &settings{m_track_bed};
	auto const &layers{m_streamer.manifest().layers};
	if (layers.empty())
		return;
	auto const &chosen{layers[std::clamp(m_terrain_layer, 0, static_cast<int>(layers.size()) - 1)]};
	glm::dvec2 const camera{Camera.Pos.x, Camera.Pos.z};
	bedOptions const options{std::max(10.0, static_cast<double>(settings.length)), std::max(1.0, static_cast<double>(settings.reach)),
	                         static_cast<double>(settings.tolerance), static_cast<double>(settings.least_slope)};
	auto const step{std::clamp(static_cast<double>(settings.step), 1.0, options.length / 2.0)};
	auto const &modifiers{m_streamer.modifiers()};
	auto const cutAlong{track_bed_modifiers()};
	if (cutAlong.empty())
	{
		m_terrain_status = STR_C("No formation modifier there");
		return;
	}

	// the axes of the modifiers near the chosen ones, so the border with a track just outside the circle is kept
	glm::dvec2 low{std::numeric_limits<double>::max()};
	glm::dvec2 high{-std::numeric_limits<double>::max()};
	for (auto const i : cutAlong)
	{
		auto const bounds{modifiers[i].bounds()};
		low = glm::min(low, bounds.first);
		high = glm::max(high, bounds.second);
	}
	axisGrid grid;
	for (std::size_t i = 0; i < modifiers.size(); ++i)
	{
		auto const bounds{modifiers[i].bounds()};
		if (modifiers[i].points.size() >= 2 && bounds.second.x >= low.x - options.reach && bounds.first.x <= high.x + options.reach &&
		    bounds.second.y >= low.y - options.reach && bounds.first.y <= high.y + options.reach)
			grid.add(resampled(modifiers[i], 1.0), i);
	}

	trackNames const names;
	std::vector<piece> pieces;
	std::vector<std::string> bases;
	for (auto const index : cutAlong)
	{
		auto const &modifier{modifiers[index]};
		auto const line{resampled(modifier, step)};
		auto const range{*std::ranges::max_element(line.halfWidth) + options.reach};
		std::array<std::vector<double>, 2> limit;
		for (std::size_t k = 0; k < line.size(); ++k)
		{
			auto const both{grid.limits(line, k, index, range)};
			limit[0].push_back(both[0]);
			limit[1].push_back(both[1]);
		}
		auto base{names.nearest(line.points[line.size() / 2])};
		if (base.empty())
			base = modifier.name;
		bases.push_back(base + " ");
		slopeFinder finder{m_streamer, line, modifier, options};
		std::array<sideProfile, 2> const sides{finder.find(0, limit[0]), finder.find(1, limit[1])};
		bedPieces(line, sides, base, options.length, pieces);
		slopePieces(line, sides, base, options.length, pieces);
	}

	// the pieces cut before along the same tracks go, the new ones take their place
	auto patches{m_streamer.patches()};
	std::ranges::sort(bases);
	auto const replaced = [&bases, &settings, &camera, &options](heightmap::surface_patch const &Patch) {
		if (false == Patch.paint || false == cutAlongTracks(Patch.name))
			return false;
		auto const at{std::ranges::upper_bound(bases, Patch.name)};
		if (at == bases.begin() || false == Patch.name.starts_with(*std::prev(at)))
			return false;
		if (settings.everywhere)
			return true;
		// only those within the circle: another stretch of the same line farther away stays
		glm::dvec2 patchLow;
		glm::dvec2 patchHigh;
		Patch.bounds(patchLow, patchHigh);
		return glm::distance(glm::clamp(camera, patchLow, patchHigh), camera) <= settings.radius + options.reach;
	};
	std::vector<heightmap::surface_patch> cleared;
	std::ranges::copy_if(patches, std::back_inserter(cleared), replaced);
	std::erase_if(patches, replaced);
	std::vector<std::size_t> madeNow;
	std::size_t bed{0};
	std::size_t slopes{0};
	for (auto &made : pieces)
	{
		if (made.outline.size() < 3)
			continue;
		heightmap::surface_patch patch;
		patch.name = std::move(made.name);
		patch.material = chosen.material;
		patch.size = chosen.size;
		patch.rotation = chosen.rotation;
		patch.follow = true;
		patch.paint = true;
		patch.spacing = 2.0;
		patch.feather = made.bed ? settings.bed_feather : settings.slope_feather;
		patch.grass = made.bed ? settings.bed_grass : settings.slope_grass;
		patch.noise = settings.noise;
		patch.noise_scale = settings.noise_scale;
		patch.outline = std::move(made.outline);
		++(made.bed ? bed : slopes);
		madeNow.push_back(patches.size());
		patches.push_back(std::move(patch));
	}
	terrain_history_step();
	repaint_patches(std::move(patches), madeNow, cleared);
	terrain_history_step();
	m_patch_selected = -1;
	auto const cutCount{cutAlong.size()};
	auto const clearedCount{cleared.size()};
	m_terrain_status = std::vformat(STR("Cut along {} formation modifiers: track bed {}, embankments and cuttings {} pieces ({} made before replaced). Ctrl+Z takes it back"),
	                                std::make_format_args(cutCount, bed, slopes, clearedCount));
	WriteLog("Editor: " + m_terrain_status);
}
