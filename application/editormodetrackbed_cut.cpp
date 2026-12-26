/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// F5 Terrain, Modifiers: the track bed, the embankments and the cuttings cut out along the formation modifiers of the terrain as
// painted surfaces of their own, in pieces named after the nearest track and the km of its line ("L132 t1 torowisko km 012.300-012.400",
// "... nasyp L km ...", "... przekop P km ..."), or the metres along the modifier where the line has no kilometrage
// ("... torowisko <modifier> m 0000-0100"), to be given textures of their own. L and P are the left and the right side looking
// the way the modifier was drawn, from its first point to its last. The geometry of it is editor/editorTrackBed.

#include "stdafx.h"
#include "application/editormode.h"
#include "application/editormodeshared.h"
#include "editor/editorKilometrage.hpp"
#include "editor/editorTrackBed.hpp"
#include "utilities/Logs.h"
#include "utilities/translation.h"
#include "world/Track.h"

#include <algorithm>
#include <array>
#include <cfloat>
#include <cmath>
#include <format>
#include <iterator>
#include <limits>
#include <optional>
#include <string>
#include <unordered_map>
#include <vector>

namespace
{

double constexpr nameReach{200.0}; // m, the farthest the track a piece is named after may be
double constexpr kmReach{30.0}; // m, the farthest the axis of a line may be for the km of a piece to be its own

// what the cut takes from the settings
struct BedOptions
{
	double length; // the longest piece along the axis
	double reach; // the farthest a slope goes from the edge of the track bed
	double tolerance; // how far off the slope of the modifier the ground may be, still the slope
	double leastSlope; // a narrower slope isn't a piece of its own
};

track_bed::Axis resampledModifier(heightmap::modifier const &modifier, double const step)
{
	std::vector<track_bed::AxisPoint> points;
	points.reserve(modifier.points.size());
	for (auto const &point : modifier.points)
		points.emplace_back(point.position, point.formation, point.half_width);
	return track_bed::Resampled(points, step);
}

glm::dvec3 spatial(track_bed::Axis const &line, std::size_t const k)
{
	return {line.points[k].x, line.formation[k], line.points[k].y};
}

// the km of the line the modifier runs along, where it has a kilometrage (editor/editorKilometrage)
void lineKm(track_bed::Axis &line)
{
	auto lineName{kilometrage::line_at(spatial(line, line.Size() / 2), kmReach)};
	if (lineName.empty())
		return;
	line.km = [name = std::move(lineName), points = line.points, formation = line.formation](std::size_t const k) {
		if (double km{0.0}; kilometrage::km_at(name, {points[k].x, formation[k], points[k].y}, km, kmReach))
			return km;
		return std::numeric_limits<double>::quiet_NaN();
	};
}

// what the pieces of a modifier are named after: the line of the track nearest to its middle, else the modifier itself
std::string baseName(track_bed::Axis const &line, heightmap::modifier const &modifier)
{
	if (auto const *track{kilometrage::track_near(spatial(line, line.Size() / 2), nameReach)}; track != nullptr && false == track->name().empty())
		return track_bed::LineName(track->name());
	return modifier.name;
}

// the slopes of one side found from the ground, then smoothed along the axis
class SlopeFinder
{
  public:
	SlopeFinder(terrain_streamer &streamer, track_bed::Axis const &line, heightmap::modifier const &modifier, BedOptions const &options)
	    : m_streamer{streamer}, m_line{line}, m_modifier{modifier}, m_shape{modifier}, m_options{options}
	{
	}

	track_bed::SideProfile Find(int const side, std::vector<double> const &limit)
	{
		auto const count{m_line.Size()};
		track_bed::SideProfile profile;
		profile.edge.resize(count);
		profile.outer.resize(count);
		profile.kind.assign(count, 0);
		for (std::size_t k = 0; k < count; ++k)
		{
			profile.edge[k] = std::min(m_line.halfWidth[k], limit[k]);
			profile.outer[k] = profile.edge[k];
			if (profile.edge[k] < m_line.halfWidth[k] - 1e-6)
				continue; // a track beside: no slope between them
			findAt(k, side, limit[k], profile);
		}
		track_bed::FillGaps(profile, m_line, limit);
		track_bed::DropShort(profile);
		track_bed::SmoothEnds(profile, m_line, limit, m_options.leastSlope);
		return profile;
	}

  private:
	bool height(glm::dvec2 const &at, double &result) { return m_streamer.height_at(at.x, at.y, result, true); }

	// the grid points the ground at a probe is read from, so the slope is judged as the grid shows it; the probe itself where the
	// modifier doesn't reach one of them (past its open end)
	std::vector<heightmap::SlopeCorner> cornersOf(glm::dvec2 const &at, double const offset) const
	{
		std::vector<heightmap::SlopeCorner> const itself{{offset, at, 1.0}};
		auto const *chunk{m_streamer.terrain_at(at.x, at.y)};
		if (chunk == nullptr)
			return itself;
		std::vector<heightmap::SlopeCorner> corners;
		for (auto const &point : chunk->data().TriangleAt(at.x, at.y))
		{
			auto const shaped{m_shape.evaluate(point.at.x, point.at.y, 0.0)};
			if (false == shaped.has_value())
				return itself;
			corners.emplace_back(shaped->outside, point.at, point.weight);
		}
		return corners;
	}

	// the kind from the rise of the ground 1-3 m out of the edge, then along the ray as long as the ground keeps to the slope
	void findAt(std::size_t const k, int const side, double const limit, track_bed::SideProfile &profile)
	{
		auto const halfWidth{m_line.halfWidth[k]};
		auto const form{m_line.formation[k]};
		double rise{0.0};
		int found{0};
		for (int step = 0; step <= 4; ++step)
		{
			double ground{0.0};
			if (height(m_line.Aside(k, side, halfWidth + 1.0 + 0.5 * step), ground))
			{
				rise += ground - form;
				++found;
			}
		}
		if (found == 0 || std::abs(rise / found) < 0.1)
			return; // the ground at the level of the formation: no slope
		auto const fill{rise < 0.0};
		auto const farthest{static_cast<int>(std::floor(std::min(m_options.reach, limit - halfWidth) / 0.5))};
		auto const probeAt = [this, k, side, halfWidth](double const Offset) -> std::optional<heightmap::SlopeProbe> {
			auto const at{m_line.Aside(k, side, halfWidth + Offset)};
			if (double ground{0.0}; height(at, ground))
				return heightmap::SlopeProbe{ground, cornersOf(at, Offset)};
			return std::nullopt;
		};
		auto end{heightmap::SlopeKeptAlong(m_modifier, form, fill, m_options.tolerance, farthest, 0.5, probeAt)};
		end = std::min(end + 0.5 + m_modifier.rounding * 0.5, m_options.reach);
		if (end < m_options.leastSlope)
			return;
		profile.outer[k] = std::min(halfWidth + end, limit);
		profile.kind[k] = fill ? 1 : -1;
	}

	terrain_streamer &m_streamer;
	track_bed::Axis const &m_line;
	heightmap::modifier const &m_modifier;
	heightmap::modifier_shape m_shape;
	BedOptions m_options;
};

// the axes of the modifiers near the chosen ones every metre, so the border with a track just outside the circle is kept, and an
// old piece is known by the modifier it lies along
track_bed::AxisGrid axesNear(std::vector<heightmap::modifier> const &modifiers, std::vector<std::size_t> const &chosen, double const reach)
{
	glm::dvec2 low{std::numeric_limits<double>::max()};
	glm::dvec2 high{-std::numeric_limits<double>::max()};
	for (auto const i : chosen)
	{
		auto const [boundsLow, boundsHigh]{modifiers[i].bounds()};
		low = glm::min(low, boundsLow);
		high = glm::max(high, boundsHigh);
	}
	track_bed::AxisGrid grid;
	for (std::size_t i = 0; i < modifiers.size(); ++i)
	{
		auto const [boundsLow, boundsHigh]{modifiers[i].bounds()};
		if (modifiers[i].points.size() >= 2 && boundsHigh.x >= low.x - reach && boundsLow.x <= high.x + reach && boundsHigh.y >= low.y - reach &&
		    boundsLow.y <= high.y + reach)
			grid.Add(resampledModifier(modifiers[i], 1.0), i);
	}
	return grid;
}

// the pieces along one modifier; returns how far from its axis they reach
double cutModifier(terrain_streamer &streamer, track_bed::AxisGrid const &grid, heightmap::modifier const &modifier, std::size_t const index, BedOptions const &options,
                   double const step, std::vector<track_bed::Piece> &out)
{
	auto line{resampledModifier(modifier, step)};
	line.label = modifier.name;
	lineKm(line);
	auto const reachOut{*std::ranges::max_element(line.halfWidth) + options.reach};
	std::array<std::vector<double>, 2> limit;
	for (std::size_t k = 0; k < line.Size(); ++k)
	{
		auto const both{grid.Limits(line, k, index, reachOut)};
		limit[0].push_back(both[0]);
		limit[1].push_back(both[1]);
	}
	auto const base{baseName(line, modifier)};
	SlopeFinder finder{streamer, line, modifier, options};
	std::array<track_bed::SideProfile, 2> const sides{finder.Find(0, limit[0]), finder.Find(1, limit[1])};
	track_bed::BedPieces(line, sides, base, options.length, out);
	track_bed::SlopePieces(line, sides, base, options.length, out);
	// the pieces are no farther out than the slopes, and their middle lies no farther than a step off the axis
	return reachOut + step;
}

// a piece cut before along one of the modifiers cut now: known by the modifier it lies along, not by the distance from the
// camera, so the old pieces that go are the ones made anew (the review of #720)
struct OldPieces
{
	track_bed::AxisGrid const &grid;
	std::unordered_map<std::size_t, double> const &reachOf; // of the modifiers cut now
	double farthest;

	bool Replaced(heightmap::surface_patch const &patch) const
	{
		if (false == patch.paint || false == track_bed::CutAlongTracks(patch.name))
			return false;
		auto const owner{grid.NearestOwner(track_bed::PieceMiddle(patch.outline), farthest)};
		if (false == owner.has_value())
			return false;
		auto const cut{reachOf.find(owner->first)};
		return cut != reachOf.end() && owner->second <= cut->second;
	}
};

// the line of the status, not ended by a translation with bad braces
std::string cutStatus(std::size_t const cutCount, std::size_t const bed, std::size_t const slopes, std::size_t const clearedCount)
{
	try
	{
		return std::vformat(STR("Cut along {} formation modifiers: track bed {}, embankments and cuttings {} pieces ({} made before replaced). Ctrl+Z takes it back"),
		                    std::make_format_args(cutCount, bed, slopes, clearedCount));
	}
	catch (std::format_error const &)
	{
		return std::format("Cut along {} formation modifiers: track bed {}, embankments and cuttings {} pieces ({} made before replaced). Ctrl+Z takes it back", cutCount, bed,
		                   slopes, clearedCount);
	}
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
	ImGui::DragFloat(STR_C("Track bed into the slope (m)"), &settings.bedFeather, 0.05f, 0.0f, 10.0f, "%.2f");
	item_tooltip(STR_C("The transition from the material of the track bed into the one of the slope"));
	ImGui::SetNextItemWidth(120.0f);
	ImGui::DragFloat(STR_C("Slope into the ground (m)"), &settings.slopeFeather, 0.05f, 0.0f, 20.0f, "%.2f");
	item_tooltip(STR_C("The transition from the material of the slope into the ground around"));
	grass_choice(STR_C("3D grass on the track bed##bed"), settings.bedGrass);
	grass_choice(STR_C("3D grass on the slopes##bed"), settings.slopeGrass);
	ImGui::SetNextItemWidth(120.0f);
	ImGui::DragFloat(STR_C("Noise of the edge (m)##bed"), &settings.noise, 0.05f, 0.0f, 10.0f, "%.2f");
	ImGui::SetNextItemWidth(120.0f);
	ImGui::DragFloat(STR_C("Waves of the noise (m)##bed"), &settings.noiseScale, 0.1f, 0.5f, 50.0f, "%.1f");
	settings.noise = std::max(0.0f, settings.noise);
	settings.noiseScale = std::max(0.5f, settings.noiseScale);
	ImGui::SetNextItemWidth(120.0f);
	ImGui::DragFloat(STR_C("Slope tolerance (m)"), &settings.tolerance, 0.01f, 0.02f, 1.0f, "%.2f");
	item_tooltip(STR_C("How far the ground may lie off the slope the modifier is designed with and still count as the slope"));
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
	item_tooltip(STR_C("The pieces cut before along the same modifiers are made anew, also the ones given a texture of their own since; a piece renamed stays. "
	                   "Ctrl+Z takes it back"));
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

std::pair<std::size_t, std::size_t> editor_mode::track_bed_patches(std::vector<track_bed::Piece> &pieces, std::vector<heightmap::surface_patch> &patches,
                                                                   std::vector<std::size_t> &made) const
{
	auto const &settings{m_track_bed};
	auto const &layers{m_streamer.manifest().layers};
	auto const &chosen{layers[std::clamp(m_terrain_layer, 0, static_cast<int>(layers.size()) - 1)]};
	std::size_t bed{0};
	std::size_t slopes{0};
	for (auto &piece : pieces)
	{
		if (piece.outline.size() < 3)
			continue;
		heightmap::surface_patch patch;
		patch.name = std::move(piece.name);
		patch.material = chosen.material;
		patch.size = chosen.size;
		patch.rotation = chosen.rotation;
		patch.follow = true;
		patch.paint = true;
		patch.spacing = 2.0;
		patch.feather = piece.bed ? settings.bedFeather : settings.slopeFeather;
		patch.grass = piece.bed ? settings.bedGrass : settings.slopeGrass;
		patch.noise = settings.noise;
		patch.noise_scale = settings.noiseScale;
		patch.outline = std::move(piece.outline);
		++(piece.bed ? bed : slopes);
		made.push_back(patches.size());
		patches.push_back(std::move(patch));
	}
	return {bed, slopes};
}

void editor_mode::cut_track_bed()
{
	auto const &settings{m_track_bed};
	if (m_streamer.manifest().layers.empty())
		return;
	BedOptions const options{std::max(10.0, static_cast<double>(settings.length)), std::max(1.0, static_cast<double>(settings.reach)),
	                         static_cast<double>(settings.tolerance), static_cast<double>(settings.leastSlope)};
	auto const step{std::clamp(static_cast<double>(settings.step), 1.0, options.length / 2.0)};
	auto const &modifiers{m_streamer.modifiers()};
	auto const cutAlong{track_bed_modifiers()};
	if (cutAlong.empty())
	{
		m_terrain_status = STR_C("No formation modifier there");
		return;
	}

	// the farthest from its axis a piece of a modifier cut now may reach (cutModifier()): Limits() looks for a neighbour that far
	// out, OldPieces a step farther, and the neighbour's own axis may be as far beyond, so the grid gathers twice that
	double farthest{0.0};
	for (auto const index : cutAlong)
		for (auto const &point : modifiers[index].points)
			farthest = std::max(farthest, point.half_width + options.reach + step);
	auto const grid{axesNear(modifiers, cutAlong, 2.0 * farthest)};
	std::vector<track_bed::Piece> pieces;
	std::unordered_map<std::size_t, double> reachOf;
	for (auto const index : cutAlong)
		reachOf.emplace(index, cutModifier(m_streamer, grid, modifiers[index], index, options, step, pieces));

	// the pieces cut before along the modifiers cut now go, the new ones take their place
	auto patches{m_streamer.patches()};
	OldPieces const old{grid, reachOf, farthest};
	auto const replaced = [&old](heightmap::surface_patch const &patch) { return old.Replaced(patch); };
	std::vector<heightmap::surface_patch> cleared;
	std::ranges::copy_if(patches, std::back_inserter(cleared), replaced);
	std::erase_if(patches, replaced);
	std::vector<std::size_t> madeNow;
	auto const [bed, slopes]{track_bed_patches(pieces, patches, madeNow)};
	terrain_history_step();
	repaint_patches(std::move(patches), madeNow, cleared);
	terrain_history_step();
	m_patch_selected = -1;
	m_terrain_status = cutStatus(cutAlong.size(), bed, slopes, cleared.size());
	WriteLog("Editor: " + m_terrain_status);
}
