/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// GeoTools, Green strips: what the tool (application/editormodeverge.cpp) asks of the editor. The line by the camera and the track
// beds near it, the places left free, and the textures and the 3D grass of the zones laid on the terrain. The models of the zones
// are in application/editormodevergeplants.cpp

#include "stdafx.h"
#include "application/editormode.h"
#include "application/editormodeshared.h"
#include "application/editormodeterrainmodel.h"
#include "application/editormodevergeline.h"
#include "application/editoruilayer.h"
#include "editor/editorGeometry.hpp"
#include "editor/editorIncludeInfo.hpp"
#include "editor/editorKilometrage.hpp"
#include "editor/editorTrackPoints.hpp"
#include "utilities/Logs.h"
#include "utilities/translation.h"
#include "world/Track.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <format>
#include <iterator>
#include <memory>
#include <optional>
#include <set>
#include <utility>

namespace
{

using namespace verge_line;

double constexpr lineReach{200.0}; // m from the camera to a line at most
double constexpr walkMost{10000.0}; // m along the tracks each way from the camera, a line with no kilometrage
double constexpr roadMargin{0.5}; // m past the edge of a road

std::optional<VergeTool::Line> lineWithKm(std::string const &name)
{
	auto const *found{name.empty() ? nullptr : kilometrage::axis_of(name)};
	if (found == nullptr || found->points.size() < 2)
		return std::nullopt;
	std::vector<glm::dvec2> points;
	std::ranges::transform(found->points, std::back_inserter(points), PlanOf);
	VergeTool::Line line{format(STR_C("Line %s"), name.c_str()), MeasuredAxis(points), {}};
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
	auto points{PointsAlong(*track, static_cast<std::size_t>(path))};
	std::ranges::reverse(points);
	WalkOn(track, points, walkMost);
	std::ranges::reverse(points);
	WalkOn(track, points, walkMost);
	auto axis{MeasuredAxis(points)};
	if (axis.Size() < 2)
		return std::nullopt;
	return VergeTool::Line{format(STR_C("Along the track %s"), track->name().c_str()), std::move(axis), {}};
}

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
		}
		for (auto &cover : m_covers)
		{
			auto const kind{cover.grass == VergeCover::Grass::grown ? kindOf(cover.grassKind) : std::uint16_t{0}};
			if (false == kind.has_value())
			{
				m_noKind.insert(cover.grassKind);
				cover.grass = VergeCover::Grass::left;
			}
			m_kinds.push_back(kind.value_or(0));
		}
	}

	// what the strip made of the chunk before is taken back first; returns what to remember of it now
	verge::ChunkMemory Lay(Key const &key, verge::ChunkMemory const &old, bool const keep, std::vector<verge::ChunkMemory const *> const &others)
	{
		auto const found{m_streamer.chunk(key, true)->shared()};
		auto const start{verge::TakeBack(*found, old, m_taken, keep, others)};
		m_keptPaint = start.paint;
		m_keptGrass = start.grass;
		if (start.full)
			m_noTexture.insert(key);
		if (start.grassFull)
			m_noGrass.insert(key);
		if (false == old.Empty())
			m_streamer.CoverChunk(key, start.data);
		layZones(key);
		auto const laid{m_streamer.chunk(key, true)->shared()};
		verge::Covered const covered{[this, &key](glm::dvec2 const &at) { return painted(key, at); }, [this, &key](glm::dvec2 const &at) { return grassed(key, at); }};
		auto memory{verge::Remembered(start, *laid, old, m_taken, covered)};
		if (false == (verge::PaintOf(*found) == verge::PaintOf(*laid)) || false == (verge::GrassOf(*found) == verge::GrassOf(*laid)))
			++m_changed;
		m_unknown += start.unknown ? 1 : 0;
		m_kept += std::max(start.paint.ByHand(), start.grass.ByHand());
		return memory;
	}

	// the same for each of the chunks: before is what was remembered of them, ofStrip the id of the strip in the book
	std::shared_ptr<verge::Memory> LayAll(std::set<Key> const &keys, verge::Memory const &before, bool const keep, VergeBook const &book, std::string const &ofStrip)
	{
		auto memory{std::make_shared<verge::Memory>()};
		for (auto const &key : keys)
		{
			auto const known{before.find(key)};
			if (m_streamer.chunk(key, true) == nullptr)
			{
				// what is known of a chunk which can't be loaded now isn't lost
				if (known != before.end())
					memory->insert(*known);
				continue;
			}
			if (auto now{Lay(key, known != before.end() ? known->second : verge::ChunkMemory{}, keep, book.OthersOn(ofStrip, key))}; false == now.Empty())
				memory->try_emplace(key, std::move(now));
		}
		return memory;
	}

	std::size_t Changed() const { return m_changed; }
	std::size_t Unknown() const { return m_unknown; } // chunks it isn't known of what they were before the strip
	std::size_t Left() const { return m_kept; } // samples changed by hand, about a square metre each
	std::set<Key> const &NoTexture() const { return m_noTexture; }
	std::set<Key> const &NoGrass() const { return m_noGrass; }
	std::set<std::string, std::less<>> const &NoKind() const { return m_noKind; } // the kinds of grass which aren't there

  private:
	// what the strip has at a sample of a chunk
	struct Place
	{
		std::vector<double> shares; // empty where nothing is laid
		bool known{false};
	};
	static int constexpr placesAlong{heightmap::default_paint_samples + 1};

	Place placeOf(glm::dvec2 const &at) const
	{
		auto shares{m_strip.Shares(at)};
		if (false == shares.empty() && m_taken(at))
			shares.clear();
		return {std::move(shares), true};
	}
	// asked many times for the same samples, by each zone for its texture and its grass: worked out once
	void withShares(Key const &key, glm::dvec2 const &at, function_ref<void(std::vector<double> const &)> const use)
	{
		auto const step{heightmap::chunk_size / heightmap::default_paint_samples};
		auto const local{(at - heightmap::chunk_corner(key)) / step};
		auto const sample{glm::round(local)};
		if (sample.x < 0.0 || sample.y < 0.0 || sample.x >= placesAlong || sample.y >= placesAlong || glm::distance(local, sample) > 1e-6)
		{
			use(placeOf(at).shares);
			return;
		}
		auto &place{m_places[static_cast<std::size_t>(sample.y) * placesAlong + static_cast<std::size_t>(sample.x)]};
		if (false == place.known)
			place = placeOf(at);
		use(place.shares);
	}

	// whether a zone lays its texture at the place, or has the grass there its own way
	bool painted(Key const &key, glm::dvec2 const &at)
	{
		auto any{false};
		withShares(key, at, [this, &any](std::vector<double> const &Shares) {
			for (std::size_t zone = 0; zone < m_covers.size() && false == any; ++zone)
				any = m_painted[zone] && verge::PaintAmount(Shares, m_painted, zone) > 0.0;
		});
		return any;
	}
	bool grassed(Key const &key, glm::dvec2 const &at)
	{
		auto any{false};
		withShares(key, at, [this, &any](std::vector<double> const &Shares) {
			for (std::size_t zone = 0; zone < Shares.size(); ++zone)
				any = any || (m_covers[zone].grass != VergeCover::Grass::left && Shares[zone] > 0.0);
		});
		return any;
	}

	void layZones(Key const &key)
	{
		m_places.assign(static_cast<std::size_t>(placesAlong) * placesAlong, {});
		for (std::size_t zone = 0; zone < m_covers.size(); ++zone)
			if (m_painted[zone])
				paint(key, zone);
		clearGrass(key);
		for (std::size_t zone = 0; zone < m_covers.size(); ++zone)
			if (m_covers[zone].grass == VergeCover::Grass::grown)
				grow(key, zone);
	}
	std::uint16_t layerOf(VergeCover const &cover)
	{
		// the palette may have the texture turned or repeated its own way: that one is meant
		auto const &layers{m_streamer.manifest().layers};
		if (auto const there{std::ranges::find(layers, cover.material, &heightmap::layer_def::material)}; there != layers.end())
			return static_cast<std::uint16_t>(there - layers.begin());
		return m_streamer.layer(cover.material);
	}
	// none for a kind neither the palette nor the presets have, as one of another scenery
	std::optional<std::uint16_t> kindOf(std::string const &name)
	{
		auto const &kinds{m_streamer.grass_kinds()};
		if (auto const there{std::ranges::find(kinds, name, &heightmap::grass_def::name)}; there != kinds.end())
			return static_cast<std::uint16_t>(there - kinds.begin());
		auto const &presets{heightmap::grass_presets()};
		auto const preset{std::ranges::find(presets, name, &heightmap::grass_def::name)};
		return preset != presets.end() ? std::optional{m_streamer.add_grass_kind(*preset)} : std::nullopt;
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
	void paint(Key const &key, std::size_t const zone)
	{
		auto const amount = [this, &key, zone](double const x, double const z) {
			auto share{0.0};
			withShares(key, {x, z}, [this, zone, &share](std::vector<double> const &Shares) { share = verge::PaintAmount(Shares, m_painted, zone); });
			return share > 0.0 && false == m_keptPaint.Holds(x, z) ? share : 0.0;
		};
		if (false == reaches(key, amount))
			return;
		if (auto const &data{m_streamer.chunk(key, true)->data()}; data.slot_of(m_layers[zone]) < 0 && data.layer_count() >= heightmap::max_chunk_layers)
		{
			m_noTexture.insert(key);
			return;
		}
		m_streamer.PaintChunk(key, m_layers[zone], amount);
	}
	// the grass there was gives way to the zones which have it their own way
	void clearGrass(Key const &key)
	{
		m_streamer.GrassChunk(key, 0, true, [this, &key](double const x, double const z) {
			auto cleared{0.0};
			withShares(key, {x, z}, [this, &cleared](std::vector<double> const &Shares) {
				for (std::size_t zone = 0; zone < Shares.size(); ++zone)
					cleared += m_covers[zone].grass != VergeCover::Grass::left ? Shares[zone] : 0.0;
			});
			return cleared > 0.0 && false == m_keptGrass.Holds(x, z) ? cleared : 0.0;
		});
	}
	void grow(Key const &key, std::size_t const zone)
	{
		auto const amount = [this, &key, zone](double const x, double const z) {
			auto growth{0.0};
			withShares(key, {x, z}, [this, zone, x, z, &growth](std::vector<double> const &Shares) { growth = m_strip.Growth(zone, {x, z}, Shares) * m_covers[zone].fullness; });
			return growth > 0.0 && false == m_keptGrass.Holds(x, z) ? growth : 0.0;
		};
		if (false == reaches(key, amount))
			return;
		if (auto const &data{m_streamer.chunk(key, true)->data()}; data.grass_slot_of(m_kinds[zone]) < 0 && data.grass_count() >= heightmap::max_chunk_grass)
		{
			m_noGrass.insert(key);
			return;
		}
		m_streamer.GrassChunk(key, m_kinds[zone], false, amount);
	}

	terrain_streamer &m_streamer;
	std::vector<VergeCover> m_covers; // but for the grass which isn't there
	verge::Strip const &m_strip;
	VergeTool::Taken const &m_taken;
	std::vector<bool> m_painted;
	std::vector<std::uint16_t> m_layers;
	std::vector<std::uint16_t> m_kinds;
	verge::Kept m_keptPaint; // of the chunk being laid
	verge::Kept m_keptGrass;
	std::size_t m_changed{0};
	std::size_t m_kept{0};
	std::size_t m_unknown{0};
	std::set<Key> m_noTexture;
	std::set<Key> m_noGrass;
	std::set<std::string, std::less<>> m_noKind;
	std::vector<Place> m_places; // of the chunk being laid
};

// the chunks a strip along the section may reach into
std::set<Key> chunksAlong(track_bed::Axis const &axis, verge::Section const &section)
{
	std::set<Key> keys;
	auto const margin{axisStep};
	for (std::size_t k = 0; k < axis.Size(); ++k)
	{
		if (axis.station[k] < section.from - margin || axis.station[k] > section.to + margin)
			continue;
		auto const [firstX, firstZ]{heightmap::chunk_at(axis.points[k].x - section.across, axis.points[k].y - section.across)};
		auto const [lastX, lastZ]{heightmap::chunk_at(axis.points[k].x + section.across, axis.points[k].y + section.across)};
		for (auto z{firstZ}; z <= lastZ; ++z)
			for (auto x{firstX}; x <= lastX; ++x)
				keys.emplace(x, z);
	}
	return keys;
}

void addRoom(std::string &status, std::size_t const noTexture, std::size_t const noGrass)
{
	if (noTexture > 0)
		status += "\n" + format(STR_C("On %zu chunks there was no room for a texture: a chunk holds 8 of them"), noTexture);
	if (noGrass > 0)
		status += "\n" + format(STR_C("On %zu chunks there was no room for a kind of grass: a chunk holds 4 of them"), noGrass);
}

std::string unknownOn(std::size_t const chunks)
{
	return format(STR_C("On %zu chunks it isn't known any more what the ground was before the strips: it's left as it is there"), chunks);
}

// what the chunks had no room for, or isn't there or known of them
void addWithout(std::string &status, VergeLayer const &layer)
{
	addRoom(status, layer.NoTexture().size(), layer.NoGrass().size());
	for (auto const &kind : layer.NoKind())
		status += "\n" + format(STR_C("There's no kind of grass %s here: the grass of its zone is left as it was"), kind.c_str());
	if (layer.Unknown() > 0)
		status += "\n" + unknownOn(layer.Unknown());
}

// the models in the areas of a strip
std::size_t modelsIn(std::vector<std::string> const &areas)
{
	std::size_t models{0};
	for (auto const &area : areas)
		if (auto const *of{fill_store::find(area)}; of != nullptr)
			models += of->objects;
	return models;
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
	auto const places{terrainModel->TrackPlaces(axisStep)};
	// the strips start at the foot of the ballast, not past the shoulder the ground is shaped with
	auto const shoulder{terrainModel->Shoulder()};
	nmt_place const *before{nullptr};
	for (auto const &place : places)
	{
		// each path starts with a place of its own: the next one of the same track is told by the gap
		if (auto const goesOn{before != nullptr && before->track == place.track && before->path == place.path}; false == goesOn || false == place.shapes || false == nearby.Holds(PlanOf(place.position)))
			finish();
		if (place.shapes && nearby.Holds(PlanOf(place.position)))
			run.emplace_back(PlanOf(place.position), place.formation, place.half_width - shoulder);
		before = &place;
	}
	finish();
	return beds;
}

VergeTool::Taken editor_mode::verge_taken(track_bed::Axis const &Along) const
{
	auto obstacles{std::make_shared<Obstacles>()};
	obstacles->roads.gather(2, 1.0);
	NearLine const nearby{Along};
	auto const take = [&obstacles, &nearby](std::vector<glm::dvec2> const &Points) {
		if (Points.size() < 3)
			return;
		// one may have no point of its outline near the line and still lie over it
		if (Outline outline{Points}; nearby.Meets(outline.low, outline.high))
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

std::shared_ptr<VergeBook const> editor_mode::verge_book()
{
	if (m_streamer.active() && m_vergeOf != m_streamer.directory())
	{
		m_vergeOf = m_streamer.directory();
		std::string trouble;
		m_vergeBook = std::make_shared<VergeBook const>(verge::LoadBook(FileOnDisk(m_vergeOf), verge::PaletteOf(m_streamer.manifest()), trouble));
		m_vergeSaved = m_vergeBook;
		m_vergePalette = verge::PaletteOf(m_streamer.manifest());
		m_vergeBroken = false == trouble.empty();
		if (m_vergeBroken)
			ErrorLog("Editor: green strips - " + m_vergeOf + trouble);
	}
	return m_vergeBook;
}

bool editor_mode::verge_save(std::string &Error)
{
	auto const book{verge_book()};
	// the files name the textures and the grass as the palette does, so they're written anew when only that was changed
	auto palette{verge::PaletteOf(m_streamer.manifest())};
	if (book == m_vergeSaved && (book->strips.empty() || palette == m_vergePalette))
		return true;
	if (auto const trouble{verge::SaveBook(FileOnDisk(m_vergeOf), *book, palette, m_vergeBroken)})
	{
		Error = *trouble;
		return false;
	}
	m_vergeSaved = book;
	m_vergePalette = std::move(palette);
	m_vergeBroken = false;
	return true;
}

void editor_mode::verge_ground_step(std::shared_ptr<VergeBook const> Before)
{
	auto const last{m_history.empty() ? 0 : m_history.back().serial};
	terrain_history_step();
	if (m_history.empty() || m_history.back().serial == last)
	{
		// the ground stayed as it was
		EditorSnapshot step;
		step.action = EditorSnapshot::Action::Terrain;
		step.node_name = STR("terrain");
		trim_history();
		m_history.push_back(std::move(step));
		g_redo.clear();
	}
	m_history.back().verge = std::move(Before);
}

VergeTool::Laid editor_mode::verge_lay(VergeTool::Order const &Order)
{
	if (false == m_streamer.active())
		return {{}, STR("The scenery has no terrain to lay the strips on")};
	if (terrainModel->IsBusy())
		return {{}, STR("The terrain is being loaded from the model: lay the strips once it's done")};
	auto const book{verge_book()};
	auto const *old{book->Find(Order.id)};
	auto const &axis{Order.line.axis};
	auto along{chunksAlong(axis, Order.section)};
	std::erase_if(along, [this](Key const &Chunk) { return m_streamer.chunk(Chunk, true) == nullptr; });
	if (along.empty() && old == nullptr)
		return {{}, STR("There's no terrain along the section")};
	terrain_history_step();
	VergeStrip laid{.id = old != nullptr ? old->id : book->NextId(), .label = old != nullptr ? old->label : Order.line.name};
	laid.sides = Order.section.sides;
	laid.across = Order.section.across;
	laid.covers = Order.covers;
	laid.room = Order.room;
	laid.seed = Order.seed;
	if (old != nullptr)
	{
		laid.plants = old->plants;
		laid.lost = old->memory != nullptr ? old->lost : along.size();
	}
	laid.at = Order.line.at;
	laid.from = verge::PointAt(axis, Order.section.from);
	laid.to = verge::PointAt(axis, Order.section.to);

	std::vector<verge::Zone> zones;
	std::ranges::transform(Order.covers, std::back_inserter(zones), &VergeCover::shape);
	verge::Strip const strip{axis, verge_beds(Order.line), Order.section, std::move(zones), laid.seed};
	auto const taken{verge_taken(Order.line.axis)};
	VergeLayer layer{m_streamer, Order, strip, taken};
	static verge::Memory const nothing;
	auto const &before{old != nullptr && old->memory != nullptr ? *old->memory : nothing};
	auto keys{along};
	std::ranges::transform(before, std::inserter(keys, keys.end()), &verge::Memory::value_type::first);
	auto memory{layer.LayAll(keys, before, Order.keep, *book, laid.id)};
	laid.memory = memory;
	laid.lost += layer.Unknown();

	verge_planting planting{.strip = laid.id, .covers = Order.covers, .label = laid.label, .keep = Order.keep};
	// the signals are read for it, which takes a while: only where something is planted
	if (std::ranges::any_of(Order.covers, &VergeCover::Plants))
	{
		auto const tooNear{verge_too_near(Order.line, Order.room)};
		auto const free = [&taken, &tooNear](verge::Plant const &Plant) { return false == taken(Plant.at) && false == tooNear(Plant.at); };
		for (auto const &key : along)
			std::ranges::copy_if(strip.Plants(heightmap::chunk_corner(key), heightmap::chunk_corner(key) + heightmap::chunk_size), std::back_inserter(planting.plants), free);
	}
	if (old == nullptr && layer.Changed() == 0 && planting.plants.empty())
	{
		terrain_history_step(); // the palette may have a new texture
		return {{}, STR("Nothing was laid: the zones have nothing to put there, or the ground is so already")};
	}
	verge_ground_step(book);
	auto const planted{verge_plant(planting, laid.plants)};

	auto const id{laid.id};
	auto const models{modelsIn(laid.plants)};
	auto after{*book};
	after.HandDown(id, before, *memory);
	after.Put(std::move(laid));
	m_vergeBook = std::make_shared<VergeBook const>(std::move(after));

	auto status{format(STR_C("Laid on %zu chunks of the terrain, with %zu models. Ctrl+Z takes it back"), layer.Changed(), models)};
	auto const add = [&status](std::string const &Line) { status += "\n" + Line; };
	if (old != nullptr && old->memory == nullptr)
		add(STR("What the ground was before these strips isn't known any more (verge.mem is missing or broken): what was changed by hand under them couldn't be told and was laid over"));
	if (layer.Left() + planted.left > 0)
		add(format(STR_C("Changed by hand and left so: about %zu m\xC2\xB2 of the ground, %zu models moved or removed"), layer.Left(), planted.left));
	if (planted.skipped > 0)
		add(format(STR_C("%zu models weren't planted: a strip has %zu at most"), planted.skipped, planted.most));
	addWithout(status, layer);
	if (std::ranges::any_of(Order.covers, [this](VergeCover const &Cover) { return Cover.shape.density > 0.0 && verge_templates(Cover.models).empty(); }))
		add(STR("A zone has no models to plant: pick a set of them"));
	return {id, status};
}

std::string editor_mode::verge_remove(std::string const &Id, bool const Keep)
{
	auto const known{verge_book()};
	auto const *strip{known->Find(Id)};
	if (strip == nullptr || terrainModel->IsBusy())
		return STR("The strips can't be removed now");
	terrain_history_step();
	static verge::Memory const nothing;
	auto const &memories{strip->memory != nullptr ? *strip->memory : nothing};
	track_bed::Axis along;
	std::ranges::transform(memories, std::back_inserter(along.points), [](auto const &Of) { return heightmap::chunk_corner(Of.first) + 0.5 * heightmap::chunk_size; });
	auto const taken{verge_taken(along)};
	std::size_t left{0};
	std::size_t noTexture{0};
	std::size_t noGrass{0};
	auto unknown{strip->lost};
	for (auto const &[key, memory] : memories)
	{
		auto const *chunk{m_streamer.chunk(key, true)};
		if (chunk == nullptr)
		{
			++unknown;
			continue;
		}
		auto back{verge::TakeBack(chunk->data(), memory, taken, Keep, known->OthersOn(Id, key))};
		left += std::max(back.paint.ByHand(), back.grass.ByHand());
		noTexture += back.full ? 1 : 0;
		noGrass += back.grassFull ? 1 : 0;
		unknown += back.unknown ? 1 : 0;
		m_streamer.CoverChunk(key, std::move(back.data));
	}
	verge_ground_step(known);
	auto areas{strip->plants};
	auto const models{verge_plant({.strip = Id, .keep = Keep}, areas).left};
	auto after{*known};
	after.HandDown(Id, memories, nothing);
	after.Remove(Id);
	m_vergeBook = std::make_shared<VergeBook const>(std::move(after));
	auto status{strip->memory != nullptr ? STR("The strips removed, the ground is as it was before them. Ctrl+Z brings them back") :
	                                       STR("The models of the strips removed. What the ground was before them isn't known any more, so it's left as it is. Ctrl+Z brings them back")};
	if (left + models > 0)
		status += "\n" + format(STR_C("Changed by hand and left so: about %zu m\xC2\xB2 of the ground, %zu models moved or removed"), left, models);
	addRoom(status, noTexture, noGrass);
	if (unknown > 0 && strip->memory != nullptr)
		status += "\n" + unknownOn(unknown);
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
	host.lineBy = [](glm::dvec3 const &By) {
		auto line{lineWithKm(kilometrage::line_at(By, lineReach))};
		if (false == line.has_value())
			line = lineAlongTracks(By);
		if (line.has_value())
			line->at = verge::PointAt(line->axis, verge::StationOf(line->axis, PlanOf(By)));
		return line;
	};
	host.beds = [this](VergeTool::Line const &Line) { return verge_beds(Line); };
	host.taken = [this](VergeTool::Line const &Line) { return verge_taken(Line.axis); };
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
	host.tooNear = [this](VergeTool::Line const &Line, VergeRoom const &Room) { return verge_too_near(Line, Room); };
	host.signalsRead = [] {
		EditorIncludes.start();
		return EditorIncludes.scanned();
	};
	host.chooseModels = [this](char const *Label, VergeCover::Models &Models) {
		auto set{verge_set(Models)};
		if (false == ui()->nodebank().set_combo(Label, set, STR_C("no set chosen")))
			return false;
		Models.source = static_cast<int>(set.kind);
		Models.set = set.id;
		auto const groups{ui()->nodebank().group_names()};
		auto const named{set.kind == model_set_ref::source::nodebank && set.id >= 0 && set.id < std::ssize(groups)};
		Models.group = named ? groups[static_cast<std::size_t>(set.id)] : std::string{};
		return true;
	};
	host.modelsOf = [this](VergeCover::Models const &Models) { return verge_templates(Models).size(); };
	host.textureThere = [this](std::string const &Material) {
		auto const named{std::ranges::any_of(m_streamer.manifest().layers, [&Material](heightmap::layer_def const &Layer) { return Layer.material == Material; })};
		return named || FileExists("textures/" + Material + ".mat") || FileExists("textures/" + Material + ".dds");
	};
	host.broken = [this] { return m_vergeBroken; };
	host.book = [this] { return verge_book(); };
	host.remove = [this](std::string const &Id, bool const Keep) { return verge_remove(Id, Keep); };
	host.check = [this](std::string const &Id) { return verge_check(Id); };
	host.lay = [this](VergeTool::Order const &Order) { return verge_lay(Order); };
	host.describe = [this](glm::dvec2 const &Plan) { return verge_describe(Plan); };
	return host;
}
