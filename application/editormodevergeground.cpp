/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// GeoTools, Green strips: what the tool (application/editormodeverge.cpp) asks of the editor. The line by the camera and the track
// beds near it, the places left free, and the textures and the 3D grass of the zones laid on the terrain

#include "stdafx.h"
#include "application/editormode.h"
#include "application/editormodeshared.h"
#include "editor/editorGeometry.hpp"
#include "editor/editorKilometrage.hpp"
#include "editor/editorTrackPoints.hpp"
#include "utilities/translation.h"
#include "world/Track.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <format>
#include <iterator>
#include <memory>
#include <set>
#include <utility>

namespace
{

double constexpr axisStep{5.0}; // m between the points of the axes
double constexpr lineReach{200.0}; // m from the camera to a line at most
double constexpr walkMost{10000.0}; // m along the tracks each way from the camera, a line with no kilometrage
double constexpr roadMargin{0.5}; // m past the edge of a road

glm::dvec2 planOf(glm::dvec3 const &point)
{
	return {point.x, point.z};
}

std::vector<glm::dvec2> pointsAlong(TTrack const &track, std::size_t const path)
{
	geometry::bezier const curve{track.m_paths[path]};
	auto const steps{std::max(1, static_cast<int>(std::ceil(curve.plan_length() / axisStep)))};
	std::vector<glm::dvec2> points;
	for (int i = 0; i <= steps; ++i)
		points.push_back(planOf(curve.point(static_cast<double>(i) / steps)));
	return points;
}

// the way a line of points ends
glm::dvec2 endWay(std::vector<glm::dvec2> const &points)
{
	auto const way{points.back() - points[points.size() - 2]};
	auto const length{glm::length(way)};
	return length > 1e-9 ? way / length : glm::dvec2{0.0, 1.0};
}

// the path of the track which goes on straightest from the end of the points, turned to start there; empty for none
std::vector<glm::dvec2> pathOnward(TTrack const &track, std::vector<glm::dvec2> const &points)
{
	double constexpr joined{0.5}; // m between the ends of two tracks which meet
	auto const way{endWay(points)};
	std::vector<glm::dvec2> best;
	auto straightest{0.5};
	for (std::size_t path = 0; path < track.m_paths.size(); ++path)
	{
		auto next{pointsAlong(track, path)};
		if (glm::distance(next.back(), points.back()) < glm::distance(next.front(), points.back()))
			std::ranges::reverse(next);
		if (glm::distance(next.front(), points.back()) > joined)
			continue;
		auto const chord{next[1] - next[0]};
		auto const straight{glm::dot(chord, way) / std::max(1e-9, glm::length(chord))};
		if (straight <= straightest)
			continue;
		straightest = straight;
		best = std::move(next);
	}
	return best;
}

// the points carried on over the tracks joined to the last one, straight on through the switches
void walkOn(TTrack const *track, std::vector<glm::dvec2> &points)
{
	std::set<TTrack const *> passed{track};
	auto length{0.0};
	while (track != nullptr && length < walkMost)
	{
		TTrack const *onward{nullptr};
		std::vector<glm::dvec2> next;
		for (auto const *joined : {track->CurrentNext(), track->CurrentPrev()})
		{
			if (joined == nullptr || joined->m_editorremoved || passed.contains(joined))
				continue;
			if (auto path{pathOnward(*joined, points)}; false == path.empty())
			{
				onward = joined;
				next = std::move(path);
				break;
			}
		}
		if (onward != nullptr)
		{
			passed.insert(onward);
			for (std::size_t i = 1; i < next.size(); ++i)
				length += glm::distance(next[i - 1], next[i]);
			points.insert(points.end(), next.begin() + 1, next.end());
		}
		track = onward;
	}
}

track_bed::Axis measuredAxis(std::vector<glm::dvec2> const &points)
{
	std::vector<track_bed::AxisPoint> made;
	for (auto const &point : points)
		made.emplace_back(point, 0.0, 0.0);
	return track_bed::Resampled(made, axisStep);
}

std::optional<VergeTool::Line> lineWithKm(std::string const &name)
{
	auto const *found{name.empty() ? nullptr : kilometrage::axis_of(name)};
	if (found == nullptr || found->points.size() < 2)
		return std::nullopt;
	std::vector<glm::dvec2> points;
	std::ranges::transform(found->points, std::back_inserter(points), planOf);
	VergeTool::Line line{format(STR_C("Line %s"), name.c_str()), measuredAxis(points)};
	// kept as numbers: the axis found goes with the next change of the tracks
	std::vector<double> km;
	for (std::size_t k = 0; k < line.axis.Size(); ++k)
	{
		double gap{0.0};
		km.push_back(kilometrage::km_on(*found, kilometrage::chainage_of(*found, {line.axis.points[k].x, 0.0, line.axis.points[k].y}, gap)));
	}
	line.axis.km = [values = std::move(km)](std::size_t const k) { return values[k]; };
	return line;
}

std::optional<VergeTool::Line> lineAlongTracks(glm::dvec3 const &by)
{
	int path{0};
	auto const *track{kilometrage::track_near(by, lineReach, path)};
	if (track == nullptr || path < 0 || path >= static_cast<int>(track->m_paths.size()))
		return std::nullopt;
	auto points{pointsAlong(*track, static_cast<std::size_t>(path))};
	std::ranges::reverse(points);
	walkOn(track, points);
	std::ranges::reverse(points);
	walkOn(track, points);
	auto axis{measuredAxis(points)};
	if (axis.Size() < 2)
		return std::nullopt;
	return VergeTool::Line{format(STR_C("Along the track %s"), track->name().c_str()), std::move(axis)};
}

// whether a place of a bed is within reach of the line
class NearLine
{
  public:
	explicit NearLine(track_bed::Axis const &axis)
	{
		for (auto const &point : axis.points)
			for (int around = 0; around < 9; ++around)
				m_cells.insert({cellOf(point.x) + around % 3 - 1, cellOf(point.y) + around / 3 - 1});
	}
	bool Holds(glm::dvec2 const &place) const { return m_cells.contains({cellOf(place.x), cellOf(place.y)}); }

  private:
	static int cellOf(double const value) { return static_cast<int>(std::floor(value / 200.0)); } // the farthest a strip reaches across, and a bed beyond

	std::set<std::pair<int, int>> m_cells;
};

// the outline of a field or a water, told quickly for a place far from it
struct Outline
{
	std::vector<glm::dvec2> points;
	glm::dvec2 low{0.0};
	glm::dvec2 high{0.0};

	explicit Outline(std::vector<glm::dvec2> of) : points{std::move(of)}, low{points.front()}, high{points.front()}
	{
		for (auto const &point : points)
		{
			low = glm::min(low, point);
			high = glm::max(high, point);
		}
	}
	bool Holds(glm::dvec2 const &at) const { return at.x >= low.x && at.y >= low.y && at.x <= high.x && at.y <= high.y && geometry::point_in_polygon(points, at); }
};

struct Obstacles
{
	track_points roads;
	std::vector<Outline> outlines;

	bool operator()(glm::dvec2 const &place) const
	{
		return roads.distance(place.x, place.y, roadMargin) < roadMargin || std::ranges::any_of(outlines, [&place](Outline const &outline) { return outline.Holds(place); });
	}
};

using Key = heightmap::chunk_key;

// lays the zones of an order on the terrain, chunk by chunk
class VergeLayer
{
  public:
	VergeLayer(terrain_streamer &streamer, VergeTool::Order const &order, verge::Strip const &strip, VergeTool::Taken const &taken)
	    : m_streamer{streamer}, m_covers{order.covers}, m_strip{strip}, m_taken{taken}
	{
		for (auto const &cover : m_covers)
		{
			m_painted.push_back(false == cover.material.empty());
			m_layers.push_back(m_painted.back() ? layerOf(cover) : std::uint16_t{0});
			m_kinds.push_back(cover.grass == VergeCover::Grass::grown ? kindOf(cover.grassKind) : std::uint16_t{0});
		}
	}

	void Lay(Key const &key)
	{
		auto changed{false};
		for (std::size_t zone = 0; zone < m_covers.size(); ++zone)
			if (m_painted[zone])
				changed |= paint(key, zone);
		changed |= clearGrass(key);
		for (std::size_t zone = 0; zone < m_covers.size(); ++zone)
			if (m_covers[zone].grass == VergeCover::Grass::grown)
				changed |= grow(key, zone);
		if (changed)
			++m_changed;
	}

	std::size_t Changed() const { return m_changed; }
	std::set<Key> const &NoTexture() const { return m_noTexture; }
	std::set<Key> const &NoGrass() const { return m_noGrass; }

  private:
	std::uint16_t layerOf(VergeCover const &cover)
	{
		// the palette may have the texture turned or repeated its own way: that one is meant when it was picked by its name
		auto const &layers{m_streamer.manifest().layers};
		auto const there{std::ranges::find(layers, cover.material, &heightmap::layer_def::material)};
		if (there != layers.end() && cover.size <= 0.0f && cover.rotation == 0.0f)
			return static_cast<std::uint16_t>(there - layers.begin());
		return m_streamer.layer(cover.material, cover.size, cover.rotation);
	}
	std::uint16_t kindOf(std::string const &name)
	{
		auto const &kinds{m_streamer.grass_kinds()};
		if (auto const there{std::ranges::find(kinds, name, &heightmap::grass_def::name)}; there != kinds.end())
			return static_cast<std::uint16_t>(there - kinds.begin());
		auto const &presets{heightmap::grass_presets()};
		auto const preset{std::ranges::find(presets, name, &heightmap::grass_def::name)};
		return m_streamer.add_grass_kind(preset != presets.end() ? *preset : presets.front());
	}
	// whether the amount is over none anywhere in the chunk: one it isn't takes none of the few textures a chunk has room for
	template <typename Amount_> static bool reaches(Key const &key, Amount_ const &amount)
	{
		auto const low{heightmap::chunk_corner(key)};
		auto const side{static_cast<int>(heightmap::chunk_size) + 1};
		for (int place = 0; place < side * side; ++place)
			if (amount(low.x + place % side, low.y + place / side) > 0.0)
				return true;
		return false;
	}
	bool paint(Key const &key, std::size_t const zone)
	{
		auto const amount = [this, zone](double const x, double const z) {
			glm::dvec2 const at{x, z};
			auto const share{verge::PaintAmount(m_strip.Shares(at), m_painted, zone)};
			return share > 0.0 && false == m_taken(at) ? share : 0.0;
		};
		if (false == reaches(key, amount))
			return false;
		auto const &data{m_streamer.chunk(key, true)->data()};
		if (data.slot_of(m_layers[zone]) < 0 && data.layer_count() >= heightmap::max_chunk_layers)
		{
			m_noTexture.insert(key);
			return false;
		}
		return m_streamer.PaintChunk(key, m_layers[zone], amount);
	}
	// the grass there was gives way to the zones which have it their own way
	bool clearGrass(Key const &key)
	{
		return m_streamer.GrassChunk(key, 0, true, [this](double const x, double const z) {
			glm::dvec2 const at{x, z};
			auto const shares{m_strip.Shares(at)};
			auto cleared{0.0};
			for (std::size_t zone = 0; zone < shares.size(); ++zone)
				if (m_covers[zone].grass != VergeCover::Grass::left)
					cleared += shares[zone];
			return cleared > 0.0 && false == m_taken(at) ? cleared : 0.0;
		});
	}
	bool grow(Key const &key, std::size_t const zone)
	{
		auto const amount = [this, zone](double const x, double const z) {
			glm::dvec2 const at{x, z};
			auto const growth{m_strip.Growth(zone, at) * m_covers[zone].fullness};
			return growth > 0.0 && false == m_taken(at) ? growth : 0.0;
		};
		if (false == reaches(key, amount))
			return false;
		auto const &data{m_streamer.chunk(key, true)->data()};
		if (data.grass_slot_of(m_kinds[zone]) < 0 && data.grass_count() >= heightmap::max_chunk_grass)
		{
			m_noGrass.insert(key);
			return false;
		}
		return m_streamer.GrassChunk(key, m_kinds[zone], false, amount);
	}

	terrain_streamer &m_streamer;
	std::vector<VergeCover> const &m_covers;
	verge::Strip const &m_strip;
	VergeTool::Taken const &m_taken;
	std::vector<bool> m_painted;
	std::vector<std::uint16_t> m_layers;
	std::vector<std::uint16_t> m_kinds;
	std::size_t m_changed{0};
	std::set<Key> m_noTexture;
	std::set<Key> m_noGrass;
};

// the chunks a strip along the section may reach into
std::set<Key> chunksAlong(track_bed::Axis const &axis, verge::Section const &section)
{
	std::set<Key> keys;
	auto const margin{section.noise + axisStep};
	for (std::size_t k = 0; k < axis.Size(); ++k)
	{
		if (axis.station[k] < section.from - margin || axis.station[k] > section.to + margin)
			continue;
		auto const first{heightmap::chunk_at(axis.points[k].x - section.across, axis.points[k].y - section.across)};
		auto const last{heightmap::chunk_at(axis.points[k].x + section.across, axis.points[k].y + section.across)};
		for (auto z{first.second}; z <= last.second; ++z)
			for (auto x{first.first}; x <= last.first; ++x)
				keys.emplace(x, z);
	}
	return keys;
}

} // namespace

std::vector<track_bed::Axis> editor_mode::verge_beds(VergeTool::Line const &Line) const
{
	NearLine const nearby{Line.axis};
	std::vector<track_bed::Axis> beds;
	std::vector<track_bed::AxisPoint> run;
	auto const finish = [&beds, &run] {
		if (run.size() > 1)
			beds.push_back(track_bed::Resampled(run, axisStep));
		run.clear();
	};
	auto const places{nmt_track_places(axisStep)};
	// the strips start at the foot of the ballast, not past the shoulder the ground is shaped with
	auto const shoulder{nmt_shoulder()};
	nmt_place const *before{nullptr};
	for (auto const &place : places)
	{
		// each path starts with a place of its own: the next one of the same track is told by the gap
		auto const goesOn{before != nullptr && before->track == place.track && before->path == place.path};
		if (false == goesOn || false == place.shapes || false == nearby.Holds(planOf(place.position)))
			finish();
		if (place.shapes && nearby.Holds(planOf(place.position)))
			run.emplace_back(planOf(place.position), place.formation, place.half_width - shoulder);
		before = &place;
	}
	finish();
	return beds;
}

VergeTool::Taken editor_mode::verge_taken(VergeTool::Line const &Line) const
{
	auto obstacles{std::make_shared<Obstacles>()};
	obstacles->roads.gather(2, 1.0);
	NearLine const nearby{Line.axis};
	auto const take = [&obstacles, &nearby](std::vector<glm::dvec2> const &Points) {
		if (Points.size() < 3)
			return;
		// large ones may have no point of their outline near the line and still lie over it
		Outline outline{Points};
		if (glm::distance(outline.low, outline.high) > 400.0 || std::ranges::any_of(Points, [&nearby](glm::dvec2 const &Point) { return nearby.Holds(Point); }))
			obstacles->outlines.push_back(std::move(outline));
	};
	for (auto const &water : m_streamer.water())
		take(water.outline);
	// what's cut along the tracks lies under the strips; all the other surfaces were drawn by hand
	for (auto const &patch : m_streamer.patches())
		if (false == track_bed::CutAlongTracks(patch.name))
			take(patch.outline);
	return [obstacles = std::move(obstacles)](glm::dvec2 const &Place) { return (*obstacles)(Place); };
}

std::string editor_mode::verge_lay(VergeTool::Order const &Order)
{
	if (false == m_streamer.active())
		return STR("The scenery has no terrain to lay the strips on");
	std::vector<verge::Zone> zones;
	std::ranges::transform(Order.covers, std::back_inserter(zones), &VergeCover::shape);
	verge::Strip const strip{Order.line.axis, verge_beds(Order.line), Order.section, std::move(zones), 0};
	auto const taken{verge_taken(Order.line)};
	terrain_history_step();
	VergeLayer layer{m_streamer, Order, strip, taken};
	for (auto const &key : chunksAlong(Order.line.axis, Order.section))
		if (m_streamer.chunk(key, true) != nullptr)
			layer.Lay(key);
	terrain_history_step();
	if (layer.Changed() == 0 && layer.NoTexture().empty() && layer.NoGrass().empty())
		return STR("Nothing changed: no terrain along the section, or it's laid so already");
	auto status{format(STR_C("Laid on %zu chunks of the terrain. Ctrl+Z takes it back"), layer.Changed())};
	if (false == layer.NoTexture().empty())
		status += "\n" + format(STR_C("On %zu chunks there was no room for a texture: a chunk holds 8 of them"), layer.NoTexture().size());
	if (false == layer.NoGrass().empty())
		status += "\n" + format(STR_C("On %zu chunks there was no room for a kind of grass: a chunk holds 4 of them"), layer.NoGrass().size());
	return status;
}

std::string editor_mode::verge_describe(glm::dvec2 const &Plan)
{
	auto const *chunk{m_streamer.chunk(heightmap::chunk_at(Plan.x, Plan.y), true)};
	if (chunk == nullptr)
		return "no terrain";
	auto const &data{chunk->data()};
	auto const sampleAt = [&data, &Plan](int const Samples) {
		auto const at{glm::clamp(glm::round((Plan - data.corner()) / (heightmap::chunk_size / Samples)), 0.0, static_cast<double>(Samples))};
		return std::pair{static_cast<int>(at.x), static_cast<int>(at.y)};
	};
	std::string text{"textures"};
	auto const &layers{m_streamer.manifest().layers};
	for (std::size_t slot = 0; slot < data.layer_count(); ++slot)
	{
		auto const [x, z]{sampleAt(std::max(1, data.paint))};
		if (auto const weight{data.paint > 0 ? static_cast<int>(data.weight(slot, x, z)) : 255}; weight > 0 && data.layers[slot] < layers.size())
			text += std::format(" {}={}", layers[data.layers[slot]].material, weight);
	}
	text += " grass";
	if (data.grass <= 0)
		return text;
	auto const [x, z]{sampleAt(data.grass)};
	auto const side{static_cast<std::size_t>(data.grass) + 1};
	for (std::size_t slot = 0; slot < data.grass_count(); ++slot)
		if (int const density{data.grass_density[slot * side * side + static_cast<std::size_t>(z) * side + static_cast<std::size_t>(x)]}; density > 0)
			text += std::format(" {}={}", m_streamer.grass_kinds()[data.grass_kinds[slot]].name, density);
	return text;
}

VergeTool::Host editor_mode::verge_host()
{
	VergeTool::Host host;
	host.cameraPosition = [] { return Camera.Pos; };
	host.lineByCamera = [] {
		auto line{lineWithKm(kilometrage::line_at(Camera.Pos, lineReach))};
		return line.has_value() ? line : lineAlongTracks(Camera.Pos);
	};
	host.beds = [this](VergeTool::Line const &Line) { return verge_beds(Line); };
	host.taken = [this](VergeTool::Line const &Line) { return verge_taken(Line); };
	host.height = [this](glm::dvec2 const &Plan) -> std::optional<double> {
		if (double height{0.0}; m_streamer.height_at(Plan.x, Plan.y, height))
			return height;
		return std::nullopt;
	};
	host.materials = [this] {
		std::vector<std::string> names;
		for (auto const &layer : m_streamer.manifest().layers)
			if (std::ranges::find(names, layer.material) == names.end())
				names.push_back(layer.material);
		return names;
	};
	host.grassKinds = [this] {
		std::vector<std::string> names;
		std::ranges::transform(m_streamer.grass_kinds(), std::back_inserter(names), &heightmap::grass_def::name);
		for (auto const &preset : heightmap::grass_presets())
			if (std::ranges::find(names, preset.name) == names.end())
				names.push_back(preset.name);
		return names;
	};
	host.lay = [this](VergeTool::Order const &Order) { return verge_lay(Order); };
	host.describe = [this](glm::dvec2 const &Plan) { return verge_describe(Plan); };
	return host;
}
