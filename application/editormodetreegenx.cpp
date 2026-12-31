/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// TreeGenX: the trees of the generator (world/trees) planted on the scenery. Where they stand comes from the trees of
// ZIELSKO's data (GUGiK, from airborne laser scanning, over 4 m) sifted as ZIELSKO sifts them, and from the brush where the data
// don't cover (the bushes, the low trees). Their species come from the forest data (editor/editorTreeGenX.cpp) and the mixes of
// species of the kinds of place; each tree is one of the variants of the pool of its species, height and form, scaled and turned
// (world/trees/treepool.h), so the scenery names only "treegenx/<variant>" as its model and the game makes the models

#include "stdafx.h"
#include "application/editormode.h"
#include "application/editormodeshared.h"
#include "application/editoruilayer.h"
#include "application/editorprojection.h"
#include "editor/editorFormat.hpp"
#include "editor/editorGeometry.hpp"
#include "editor/editorTrackPoints.hpp"
#include "environment/georeference.h"
#include "model/AnimModel.h"
#include "model/Model3d.h"
#include "model/TreeGenXModels.h"
#include "simulation/simulation.h"
#include "scene/scene.h"
#include "utilities/Logs.h"
#include "utilities/translation.h"
#include "editor/editorIncludeInfo.hpp"
#include "scene/scenelayers.h"
#include "world/trees/treeclassic.h"
#include "world/trees/treemath.h"
#include "world/trees/treepool.h"
#include "imgui/imgui.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <functional>
#include <limits>
#include <numbers>
#include <ranges>
#include <set>
#include <sstream>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <format>

namespace
{

// the trees planted (the data, the brush) are named, unlike the copies of the brush of models: Plant and Remove tell them apart by
// it from the classic trees turned into trees of TreeGenX, which are unnamed models of the same pool. Measured on an Apple M3 Max,
// 2026-12-18, the table of names alone (not a whole load): 6 ms more to fill for 100 000 named trees than for unnamed ones, 93 ms
// for 500 000. The larger cost is that a named tree stays out of the tiles of world.chunks (unnamed_plain_model(),
// simulation/scenerychunks.cpp): with that switch on, the planted trees are all made at the load rather than as the camera nears
constexpr std::string_view treegenx_prefix{"treegenx_"};
constexpr std::string_view zielsko_prefix_of_trees{"zielsko_"};

// the number of a tree of TreeGenX: after the last _ of its name
std::size_t number_of(std::string const &Name)
{
	auto const underscore{Name.find_last_of('_')};
	return underscore == std::string::npos ? 0 : static_cast<std::size_t>(std::strtoull(Name.c_str() + underscore + 1, nullptr, 10));
}

// the seed of a tree: the metre of the plan it stands on, the same however often it's planted
std::uint32_t seed_of(glm::dvec2 const &At)
{
	auto const x{static_cast<std::int64_t>(std::llround(At.x))};
	auto const z{static_cast<std::int64_t>(std::llround(At.y))};
	auto const folded{(static_cast<std::uint64_t>(static_cast<std::uint32_t>(x)) << 32) | static_cast<std::uint32_t>(z)};
	return static_cast<std::uint32_t>(folded ^ (folded >> 29) ^ 0x9e3779b9U);
}

// the distance in the plan to the nearest edge of the outline
double edgeDistance(std::vector<glm::dvec2> const &Outline, glm::dvec2 const &At)
{
	auto best{std::numeric_limits<double>::max()};
	for (std::size_t index = 0; index < Outline.size(); ++index)
	{
		auto const &a{Outline[index]};
		auto const &b{Outline[(index + 1) % Outline.size()]};
		auto const along{b - a};
		auto const length2{glm::dot(along, along)};
		auto const t{length2 > 0.0 ? std::clamp(glm::dot(At - a, along) / length2, 0.0, 1.0) : 0.0};
		best = std::min(best, glm::distance(At, a + along * t));
	}
	return best;
}

// the water bodies with the boxes of their outlines, worked out once for all the trees of a sieve rather than for each tree
class WaterBodies
{
  public:
	explicit WaterBodies(std::vector<heightmap::water_body> const &Water)
	{
		for (auto const &body : Water)
		{
			if (body.outline.size() < 3)
				continue;
			Body kept{&body.outline, body.outline.front(), body.outline.front()};
			for (auto const &point : body.outline)
			{
				kept.low = glm::min(kept.low, point);
				kept.high = glm::max(kept.high, point);
			}
			m_bodies.push_back(kept);
		}
	}
	// the distance in the plan to the edge of a water body, 0 within one; Reach+1 if none is that near
	double Distance(glm::dvec2 const &At, double const Reach) const
	{
		auto best{Reach + 1.0};
		for (auto const &body : m_bodies)
		{
			if (At.x < body.low.x - Reach || At.x > body.high.x + Reach || At.y < body.low.y - Reach || At.y > body.high.y + Reach)
				continue;
			if (geometry::point_in_polygon(*body.outline, At))
				return 0.0;
			best = std::min(best, edgeDistance(*body.outline, At));
		}
		return best;
	}

  private:
	struct Body
	{
		std::vector<glm::dvec2> const *outline;
		glm::dvec2 low;
		glm::dvec2 high;
	};
	std::vector<Body> m_bodies;
};

// the trees kept, in cells, to keep a spacing between them
class spacing_grid
{
  public:
	explicit spacing_grid(double const Cell) : m_cell{Cell} {}
	bool near_any(glm::dvec2 const &At, double const Distance) const
	{
		auto const column{static_cast<std::int64_t>(std::floor(At.x / m_cell))};
		auto const row{static_cast<std::int64_t>(std::floor(At.y / m_cell))};
		for (std::int64_t dx = -1; dx <= 1; ++dx)
			for (std::int64_t dz = -1; dz <= 1; ++dz)
				if (near_in(key(column + dx, row + dz), At, Distance))
					return true;
		return false;
	}
	void add(glm::dvec2 const &At)
	{
		m_cells[key(static_cast<std::int64_t>(std::floor(At.x / m_cell)), static_cast<std::int64_t>(std::floor(At.y / m_cell)))].push_back(At);
	}

  private:
	static std::uint64_t key(std::int64_t const Column, std::int64_t const Row)
	{
		return (static_cast<std::uint64_t>(static_cast<std::uint32_t>(Column)) << 32) | static_cast<std::uint32_t>(Row);
	}
	bool near_in(std::uint64_t const Key, glm::dvec2 const &At, double const Distance) const
	{
		auto const found{m_cells.find(Key)};
		return found != m_cells.end() && std::ranges::any_of(found->second, [&At, Distance](glm::dvec2 const &Other) { return glm::distance(Other, At) < Distance; });
	}

	double m_cell;
	std::unordered_map<std::uint64_t, std::vector<glm::dvec2>> m_cells;
};

// a colour of a species, for the dots of the preview
ImU32 colour_of(std::string const &Species)
{
	auto const hash{trees::hash_text(Species)};
	auto const red{static_cast<int>(60 + (hash & 0x7f))};
	auto const green{static_cast<int>(110 + ((hash >> 8) & 0x7f))};
	auto const blue{static_cast<int>(40 + ((hash >> 16) & 0x5f))};
	return IM_COL32(red, green, blue, 230);
}

// the names of the species the game knows, for the lists of the window
std::vector<std::string> const &species_ids()
{
	static std::vector<std::string> const ids{trees::builtin_species()};
	return ids;
}

std::string display_name(std::string const &Id)
{
	auto const found{trees::builtin_species(Id)};
	return found.has_value() ? found->name : Id;
}

char const *setting_title(std::size_t const Index)
{
	static std::array<char const *, trees::settings_count> const titles{
	    "Coniferous forest", "Broadleaved forest", "Mixed forest", "Wet forest (alder, riverside)", "Trees and bushes outside a forest", "By the water", "By the tracks", "By a road", "In the open"};
	return titles[Index];
}

// one point of the plan of a probe of the trees of ZIELSKO
void add_probe(std::vector<zielsko::probe> &Probes, double const East, double const North)
{
	zielsko::probe probe;
	probe.east = East;
	probe.north = North;
	probe.sheet = zielsko::sheet_of(East, North);
	Probes.push_back(std::move(probe));
}

} // namespace

std::string editor_mode::treegenx_folder() const
{
	return m_streamer.directory() + "treegenx/";
}

void editor_mode::treegenx_load()
{
	if (m_treegenx_loaded)
		return;
	m_treegenx_loaded = true;
	// the mixes of the scenery, else the ones the editor starts with
	if (std::ifstream file{treegenx_folder() + "mixes.txt", std::ios::binary}; file.good())
	{
		std::stringstream text;
		text << file.rdbuf();
		std::string error;
		if (auto read{trees::mixes::read(text.str(), error)}; read.has_value())
			m_treegenx_mixes = std::move(*read);
		else
			m_treegenx_status = format(STR_C("The mixes of the scenery can't be read (%s): the ones of the editor are used"), error.c_str());
	}
	m_treegenx_forest.load(treegenx_folder() + "forest.txt");
}

void editor_mode::treegenx_save_mixes()
{
	std::error_code error;
	std::filesystem::create_directories(treegenx_folder(), error);
	std::ofstream file{treegenx_folder() + "mixes.txt", std::ios::binary | std::ios::trunc};
	file << m_treegenx_mixes.write();
	m_treegenx_status = file.good() ? std::string{STR_C("The mixes are kept beside the terrain")} : std::string{STR_C("The mixes can't be written")};
}

glm::dvec2 editor_mode::treegenx_centre() const
{
	return m_treegenx_centre.value_or(glm::dvec2{Camera.Pos.x, Camera.Pos.z});
}

bool editor_mode::treegenx_in_scope(glm::dvec2 const &At) const
{
	auto const &settings{m_treegenx};
	if (settings.scope == 0)
		return glm::distance(At, treegenx_centre()) <= settings.radius;
	if (settings.scope == 2)
		return m_treegenx_outline.size() >= 3 && geometry::point_in_polygon(m_treegenx_outline, At);
	return true;
}

std::vector<glm::dvec2> editor_mode::treegenx_survey_points() const
{
	std::vector<glm::dvec2> points;
	auto const origin{georeference::scenery_origin()};
	if (false == origin.has_value())
		return points;
	// the trees which would be planted: their cells, and nothing else, are asked
	for (auto const &candidate : m_treegenx_preview)
		points.emplace_back(origin->y - candidate.at.x, origin->x + candidate.at.y);
	return points;
}

void editor_mode::treegenx_survey_take()
{
	if (false == m_treegenx_asked || m_treegenx_survey.running())
		return;
	m_treegenx_asked = false;
	m_treegenx_forest = m_treegenx_survey.result();
}

void editor_mode::treegenx_plant_area()
{
	if (m_treegenx.forest_data)
		treegenx_survey_start(true);
	else
		treegenx_plant();
}

void editor_mode::treegenx_survey_start(bool const PlantAfter)
{
	treegenx_survey_take();
	// the services take minutes, the camera may be elsewhere once they've answered
	m_treegenx_centre.reset();
	if (PlantAfter)
		m_treegenx_centre = treegenx_centre();
	// the trees of the area first: only their cells are asked. For Plant they're kept for the planting, which then needn't read the
	// files again
	m_treegenx_kept.reset();
	m_treegenx_preview = treegenx_candidates(PlantAfter ? &m_treegenx_kept : nullptr);
	auto points{treegenx_survey_points()};
	if (points.empty())
	{
		m_treegenx_kept.reset();
		m_treegenx_centre.reset();
		m_treegenx_status = STR_C("No tree of the data in the area: read the trees of the area first");
		return;
	}
	m_treegenx_plant_after = PlantAfter;
	m_treegenx_asked = true;
	treegenx_data::forest_map known{m_treegenx_forest.size() > 0 ? m_treegenx_forest : treegenx_data::forest_map{std::max(25.0, static_cast<double>(m_treegenx.survey_step))}};
	m_treegenx_survey.start(treegenx_folder() + "forest.txt", std::move(points), std::move(known));
	m_treegenx_status.clear();
}

trees::context editor_mode::treegenx_context(glm::dvec2 const &At, float const Height, float const Track, float const Road, float const Water) const
{
	trees::context place;
	place.height = Height;
	place.track = Track;
	place.road = Road;
	place.water = Water;
	if (auto const origin{georeference::scenery_origin()}; m_treegenx.forest_data && origin.has_value())
	{
		auto const east{origin->y - At.x};
		auto const north{origin->x + At.y};
		if (auto const record{m_treegenx_forest.at(east, north)}; record.has_value())
			place.forest = *record;
	}
	return place;
}

namespace
{

// the trees of the data the sieve keeps, all the counties read; a tree of a sheet across a border, given by both, once. The ones
// it doesn't keep are let go as they're read, not gathered first. A tree given twice goes to the sieve once, so its counts
// count it once, as when the duplicates were taken out before the sieve
template <typename Predicate>
std::vector<zielsko::tree> zielsko_trees(std::string const &Folder, Predicate const &Keep)
{
	std::vector<zielsko::tree> data;
	std::unordered_set<std::uint64_t> seen;
	std::error_code error;
	for (auto const &entry : std::filesystem::directory_iterator{Folder, error})
	{
		if (entry.path().extension() != ".drz")
			continue;
		zielsko::county_cache cache;
		if (false == zielsko::read_cache(entry.path().string(), cache))
			continue;
		for (auto const &tree : cache.trees)
			if (seen.insert(zielsko::metre_of(tree.east, tree.north)).second && Keep(tree))
				data.push_back(tree);
	}
	return data;
}

template <typename Entry>
void renderMixEntry(Entry &entry, std::size_t const index, std::vector<std::string> const &ids, std::optional<std::size_t> &erased)
{
	ImGui::PushID(static_cast<int>(index));
	ImGui::TableNextRow();
	ImGui::TableNextColumn();
	ImGui::SetNextItemWidth(-FLT_MIN);
	if (ImGui::BeginCombo("##species", display_name(entry.species).c_str()))
	{
		for (auto const &id : ids)
			if (ImGui::Selectable(display_name(id).c_str(), id == entry.species))
				entry.species = id;
		ImGui::EndCombo();
	}
	ImGui::TableNextColumn();
	ImGui::SetNextItemWidth(-FLT_MIN);
	ImGui::DragFloat("##weight", &entry.weight, 0.5f, 0.0f, 1000.0f, "%.0f");
	ImGui::TableNextColumn();
	ImGui::SetNextItemWidth(-FLT_MIN);
	ImGui::DragFloat("##lowest", &entry.lowest, 0.1f, 0.0f, entry.tallest, "%.1f");
	ImGui::TableNextColumn();
	ImGui::SetNextItemWidth(-FLT_MIN);
	ImGui::DragFloat("##tallest", &entry.tallest, 0.1f, entry.lowest, 100.0f, "%.1f");
	ImGui::TableNextColumn();
	if (ImGui::SmallButton("x"))
		erased = index;
	ImGui::PopID();
}

template <typename Entries>
void renderMixTable(Entries &entries, std::vector<std::string> const &ids, std::optional<std::size_t> &erased)
{
	if (ImGui::BeginTable("##treegenxentries", 5, ImGuiTableFlags_SizingStretchProp | ImGuiTableFlags_RowBg))
	{
		ImGui::TableSetupColumn(STR_C("Species"));
		ImGui::TableSetupColumn(STR_C("Weight"));
		ImGui::TableSetupColumn(STR_C("From (m)"));
		ImGui::TableSetupColumn(STR_C("To (m)"));
		ImGui::TableSetupColumn("");
		ImGui::TableHeadersRow();
		for (std::size_t index = 0; index < entries.size(); ++index)
		{
			renderMixEntry(entries[index], index, ids, erased);
		}
		ImGui::EndTable();
	}
}

// the points of the tracks as a number, the same whatever order they were gathered in
std::uint64_t tracksPrint(track_points const &Points)
{
	std::uint64_t print{0};
	for (auto const &bucket : Points.all() | std::views::values)
	{
		for (auto const &point : bucket)
			print += std::hash<double>{}(point.x) * 31U + std::hash<double>{}(point.z);
	}
	return print;
}

// whether the tree is dropped, counted in Count when it is
bool countedIf(bool const Dropped, std::size_t &Count)
{
	if (Dropped)
		++Count;
	return Dropped;
}

// a tree of a forest or of young growth is placed as of a forest, the others in the open
trees::form formOfCover(trees::cover const Kind)
{
	return Kind == trees::cover::forest || Kind == trees::cover::young ? trees::form::forest : trees::form::open;
}

// the candidates cut to the limit; how many were over it
template <typename Candidates>
std::size_t trimTo(Candidates &Result, std::size_t const Limit)
{
	if (Result.size() <= Limit)
		return 0;
	auto const over{Result.size() - Limit};
	Result.resize(Limit);
	return over;
}

// the trees to sieve: a copy of the ones kept from before, or the ones read afresh taken over
std::vector<zielsko::tree> takenTrees(bool const Reuse, std::vector<zielsko::tree> const &Kept, std::vector<zielsko::tree> &Fresh)
{
	if (Reuse)
		return Kept;
	return std::move(Fresh);
}

} // namespace

editor_mode::treegenx_sieve_key editor_mode::treegenx_key(double const East0, double const North0, std::uint64_t const Tracks) const
{
	auto const &settings{m_treegenx};
	treegenx_sieve_key key{.scope = settings.scope, .radius = settings.radius, .lowest = settings.lowest, .farthest = settings.farthest, .east0 = East0, .north0 = North0};
	key.tracks = Tracks;
	if (settings.scope == 0)
		key.centre = treegenx_centre();
	if (settings.scope == 2)
		key.outline = m_treegenx_outline;
	return key;
}

editor_mode::treegenx_read editor_mode::treegenx_read_trees(treegenx_sieve_key const &Key, std::function<double(glm::dvec2 const &)> const &Track) const
{
	treegenx_read read;
	read.key = Key;
	auto const farthest{static_cast<double>(Key.farthest)};
	// the trees too low, outside the area or too far from the tracks let go as they're read
	auto const keep = [this, &Key, &Track, farthest, &read](zielsko::tree const &Tree) {
		glm::dvec2 const at{Key.east0 - Tree.east, Tree.north - Key.north0};
		if (Tree.height < Key.lowest)
			++read.low;
		else if (false == treegenx_in_scope(at))
			++read.outside;
		else if (Track(at) > farthest)
			++read.tooFar;
		else
			return true;
		return false;
	};
	read.trees = zielsko_trees(zielsko_folder(), keep);
	return read;
}

std::vector<editor_mode::treegenx_candidate> editor_mode::treegenx_candidates(std::optional<treegenx_read> *const Kept)
{
	std::vector<treegenx_candidate> result;
	auto const origin{georeference::scenery_origin()};
	if (false == origin.has_value())
	{
		m_treegenx_sieve = STR_C("The scenery isn't laid on the map (no origin in PUWG 1992): set its origin first");
		return result;
	}
	treegenx_load();
	// the world x runs to the west and z to the north of the origin (north, east)
	auto const east0{origin->y};
	auto const north0{origin->x};
	auto const &settings{m_treegenx};
	track_points rails;
	track_points roads;
	rails.gather(1, 4.0);
	roads.gather(2, 4.0);
	auto const farthest{static_cast<double>(settings.farthest)};
	auto const road_reach{std::max(30.0, static_cast<double>(m_treegenx_mixes.reach.road))};
	// a tree far from every track or road is told apart at once, however far the reach
	rails.prepare(farthest);
	roads.prepare(road_reach);
	// the trees kept serve only the area, the sieve and the tracks they were read by: the camera moved, a setting changed or a track
	// was laid, moved or taken out, they're read anew
	auto const key{treegenx_key(east0, north0, tracksPrint(rails))};
	auto const reuse{Kept != nullptr && Kept->has_value() && (*Kept)->key == key};
	treegenx_read fresh;
	if (false == reuse)
	{
		fresh = treegenx_read_trees(key, [&rails, farthest](glm::dvec2 const &At) { return rails.distance(At.x, At.y, farthest); });
		if (Kept != nullptr)
			*Kept = fresh;
	}
	auto const &kept{reuse ? **Kept : fresh};
	auto const low{kept.low};
	auto const outside{kept.outside};
	auto const too_far{kept.tooFar};
	auto data{takenTrees(reuse, kept.trees, fresh.trees)};
	m_treegenx_sieve.clear();
	auto const read{data.size() + low + outside + too_far};
	if (read == 0)
		return result;
	// the taller first, for the spacing
	std::ranges::sort(data, [](zielsko::tree const &A, zielsko::tree const &B) { return A.height > B.height; });
	std::size_t too_near{0};
	std::size_t by_road{0};
	std::size_t wet{0};
	std::size_t crowded{0};
	spacing_grid spaced{std::max(1.0, static_cast<double>(settings.spacing))};
	WaterBodies const water{m_streamer.water()};
	auto const water_reach{std::max(0.0, static_cast<double>(m_treegenx_mixes.reach.water))};
	for (auto const &tree : data)
	{
		glm::dvec2 const at{east0 - tree.east, tree.north - north0};
		auto const track{rails.distance(at.x, at.y, farthest)};
		if (track < settings.nearest)
		{
			++too_near;
			continue;
		}
		auto const road{roads.empty() ? 1e9 : roads.distance(at.x, at.y, road_reach)};
		if (road < settings.road)
		{
			++by_road;
			continue;
		}
		auto const wet_by{water.Distance(at, water_reach)};
		if (wet_by <= 0.0)
		{
			++wet;
			continue;
		}
		if (settings.spacing > 0.0f && spaced.near_any(at, settings.spacing))
		{
			++crowded;
			continue;
		}
		if (settings.spacing > 0.0f)
			spaced.add(at);
		auto const place{treegenx_context(at, tree.height, static_cast<float>(track), static_cast<float>(road), static_cast<float>(wet_by))};
		auto species{trees::choose(place, m_treegenx_mixes, seed_of(at))};
		if (species.empty())
			continue;
		result.emplace_back(at, tree.height, static_cast<float>(track), std::move(species), formOfCover(place.forest.kind));
	}
	// the nearest to the tracks first, as far as the limit
	std::ranges::sort(result, {}, &treegenx_candidate::track);
	auto const over{trimTo(result, static_cast<std::size_t>(std::max(0, settings.limit)))};
	m_treegenx_sieve = format(STR_C("Of %zu trees of the data: %zu too low, %zu outside the area, %zu too far from the tracks, %zu too near them, %zu by a road, "
	                                "%zu in water, %zu too close to another, %zu over the limit; %zu left"),
	                          read, low, outside, too_far, too_near, by_road, wet, crowded, over, result.size());
	if (rails.empty())
		m_treegenx_sieve += STR_C(". No tracks found in the scenery: the distance to the tracks takes every tree out");
	WriteLog("TreeGenX: " + m_treegenx_sieve);
	return result;
}

void editor_mode::treegenx_count()
{
	m_treegenx_preview = treegenx_candidates();
	std::map<std::string, std::size_t, std::less<>> counts;
	for (auto const &candidate : m_treegenx_preview)
		++counts[candidate.species];
	m_treegenx_status = format(STR_C("%zu trees would be planted"), m_treegenx_preview.size());
	for (auto const &[species, count] : counts)
		m_treegenx_status += format(", %s %zu", display_name(species).c_str(), count);
	if (false == m_treegenx_sieve.empty())
		m_treegenx_status += "\n" + m_treegenx_sieve;
}

std::string editor_mode::treegenx_next_name() const
{
	std::size_t number{0};
	for (auto const *model : simulation::Instances.sequence())
		if (model != nullptr && model->name().starts_with(treegenx_prefix))
			number = std::max<std::size_t>(number, number_of(model->name()) + 1);
	return std::format("{}{}", treegenx_prefix, number);
}

TAnimModel *editor_mode::treegenx_put(glm::dvec2 const &At, float const Height, std::string const &Species, trees::form const Grown, std::string const &Name)
{
	double ground{0.0};
	if (false == m_streamer.height_at(At.x, At.y, ground, true))
		return nullptr;
	glm::dvec3 const location{At.x, ground, At.y};
	if (false == simulation::Region->point_inside(location))
		return nullptr;
	trees::pool_settings pool;
	pool.variants = std::max(1, m_treegenx.variants);
	pool.step = std::max(0.05f, m_treegenx.step);
	auto const placed{trees::place(Species, Height, Grown, seed_of(At), pool)};
	auto const source{format("node %.0f 0 none model 0 0 0 0 %s.t3d none endmodel", static_cast<double>(m_treegenx.range), placed.model.model().c_str())};
	auto *model{simulation::State.create_model(source, Name, location)};
	if (model == nullptr)
		return nullptr;
	m_editor.rotate(model, glm::vec3{0.0f, placed.yaw, 0.0f}, 1);
	model->Scale(placed.scale);
	add_to_hierarchy(model);
	return model;
}

std::size_t editor_mode::treegenx_remove(bool const Joined)
{
	// all of them one step of the history, however many: what it takes to put each back is kept in the step
	EditorSnapshot step;
	step.action = EditorSnapshot::Action::Array;
	step.copies_removed = true;
	step.joined = Joined;
	std::vector<TAnimModel *> found;
	for (auto *model : simulation::Instances.sequence())
		if (model != nullptr && model->name().starts_with(treegenx_prefix) && treegenx_in_scope(glm::dvec2{model->location().x, model->location().z}))
			found.push_back(model);
	for (auto *model : found)
	{
		if (m_node == model)
		{
			m_node = nullptr;
			ui()->set_node(nullptr);
		}
		EditorSnapshot::array_copy copy;
		copy.uuid = model->uuid;
		model->export_as_text(copy.serialized);
		copy.name = model->name();
		copy.position = model->location();
		copy.rotation = model->Angles();
		copy.scale = model->Scale();
		// each goes back to its own layer
		copy.layer = model->layer();
		step.layer = model->layer();
		step.copies.push_back(std::move(copy));
		erase_model(model);
	}
	if (false == found.empty())
	{
		trim_history();
		m_history.push_back(std::move(step));
		g_redo.clear();
	}
	return found.size();
}

void editor_mode::treegenx_convert_classic()
{
	// each include of tree.inc, treesmall.inc or treebig.inc within the area goes, and the model node the include reads with
	// treegenx.classic is planted at its place in the layer of the include, so a file shared by several scenarios keeps its trees: the
	// scenery saved has the trees of TreeGenX whatever the switch
	EditorSnapshot step;
	step.action = EditorSnapshot::Action::Array;
	step.joined = true; // with the removal of the includes, which goes into the history first
	std::vector<scene::instance_handle> converted;
	std::size_t skipped{0};
	for (scene::instance_handle instance = 1; instance <= scene::Layers.instance_count(); ++instance)
	{
		auto const &included{scene::Layers.instance(instance)};
		if (included.removed || included.dead)
			continue;
		std::string file;
		std::vector<std::string> values;
		if (false == editor_includes::parse_directive(scene::Layers.directive(instance), file, values))
			continue;
		auto const node{trees::classic_tree_node(file, values, trees::pool_settings{})};
		if (false == node.has_value())
			continue;
		// with a turn or a scale in effect the place of the tree isn't the one its parameters give (see place_include())
		if (included.context.rotation != glm::vec3{0.f} || included.context.scale != glm::vec3{1.f} || false == scene::Layers.removable(instance))
		{
			++skipped;
			continue;
		}
		auto const at{included.context.offset + glm::dvec3{std::strtod(values[1].c_str(), nullptr), std::strtod(values[2].c_str(), nullptr), std::strtod(values[3].c_str(), nullptr)}};
		if (false == treegenx_in_scope(glm::dvec2{at.x, at.z}))
			continue;
		auto const layer{included.layer};
		auto *model{simulation::State.create_model(*node, std::string{}, at)};
		if (model == nullptr)
		{
			++skipped;
			continue;
		}
		scene::Layers.move(model, layer);
		add_to_hierarchy(model);
		converted.push_back(instance);
		EditorSnapshot::array_copy copy;
		copy.model = model;
		copy.uuid = model->uuid;
		copy.layer = model->layer();
		step.layer = model->layer();
		step.copies.push_back(std::move(copy));
	}
	remove_templates(converted);
	if (false == step.copies.empty())
	{
		m_history.push_back(std::move(step));
		g_redo.clear();
	}
	m_treegenx_status = format(STR_C("Classic trees turned into trees of TreeGenX: %zu; Ctrl+Z takes it all back"), converted.size());
	if (skipped > 0)
		m_treegenx_status += format(STR_C(". Left as they are: %zu in a turned or scaled origin, or which can't be removed"), skipped);
	WriteLog("TreeGenX: " + m_treegenx_status);
}

void editor_mode::treegenx_plant(std::optional<treegenx_read> *const Kept)
{
	auto const candidates{treegenx_candidates(Kept)};
	m_treegenx_preview.clear();
	if (candidates.empty())
	{
		m_treegenx_status =
		    m_treegenx_sieve.empty() ? std::string{STR_C("Nothing read yet: read the trees of the area first")} : std::string{STR_C("No tree passes the sieve")} + ": " + m_treegenx_sieve;
		return;
	}
	// the trees of TreeGenX planted before within the area go first, in the same step of the history
	auto const removed{treegenx_remove(false)};
	EditorSnapshot step;
	step.action = EditorSnapshot::Action::Array;
	step.joined = removed > 0;
	auto number{number_of(treegenx_next_name())};
	std::size_t missed{0};
	for (auto const &candidate : candidates)
	{
		auto *model{treegenx_put(candidate.at, candidate.height, candidate.species, candidate.grown, std::format("{}{}", treegenx_prefix, number))};
		if (model == nullptr)
		{
			++missed;
			continue;
		}
		++number;
		EditorSnapshot::array_copy copy;
		copy.model = model;
		copy.uuid = model->uuid;
		step.layer = model->layer();
		step.copies.push_back(std::move(copy));
	}
	auto const planted{step.copies.size()};
	if (planted > 0 || removed > 0)
	{
		trim_history();
		m_history.push_back(std::move(step));
		g_redo.clear();
	}
	m_treegenx_status = format(STR_C("Planted %zu trees of TreeGenX (%zu planted before within the area taken away); Ctrl+Z takes it all back"), planted, removed);
	if (missed > 0)
		m_treegenx_status += format(STR_C(". Not planted: %zu with no terrain under them or outside the scenery"), missed);
	m_treegenx_status += STR_C(". The source of the places of the trees: GUGiK, 3D tree models, CC BY 4.0");
	WriteLog("TreeGenX: " + m_treegenx_status);
}

bool editor_mode::treegenx_takes_click() const
{
	return m_treegenx_open && (m_treegenx.brush.on || m_treegenx_outlining);
}

void editor_mode::treegenx_click(bool const Shift)
{
	glm::dvec3 world;
	if (false == cursor_on_ground(world))
		return;
	if (m_treegenx_outlining)
	{
		if (Shift)
		{
			if (false == m_treegenx_outline.empty())
				m_treegenx_outline.pop_back();
			return;
		}
		m_treegenx_outline.emplace_back(world.x, world.z);
		return;
	}
	treegenx_brush_dab(world);
}

void editor_mode::treegenx_brush_dab(glm::dvec3 const &At)
{
	treegenx_load();
	auto const &settings{m_treegenx};
	auto const radius{std::max(0.5, static_cast<double>(settings.brush.radius))};
	auto const area{std::numbers::pi * radius * radius};
	auto const count{std::clamp(static_cast<int>(area * settings.brush.density / 100.0 + 0.5), 1, 400)};
	++m_treegenx_dabs;
	trees::random draw{static_cast<std::uint64_t>(seed_of(glm::dvec2{At.x, At.z}) ^ (m_treegenx_dabs * 0x9e3779b9U)), 0x64616273ULL};
	// spread over the circle, no two nearer than 1.2 m
	std::vector<glm::dvec2> spots;
	int attempt{0};
	while (attempt < count * 20 && static_cast<int>(spots.size()) < count)
	{
		++attempt;
		auto const angle{draw.unit() * 2.0f * std::numbers::pi_v<float>};
		auto const distance{radius * std::sqrt(static_cast<double>(draw.unit()))};
		glm::dvec2 const spot{At.x + distance * static_cast<double>(trees::cosine(angle)), At.z + distance * static_cast<double>(trees::sine(angle))};
		if (std::ranges::any_of(spots, [&spot](glm::dvec2 const &Other) { return glm::distance(Other, spot) < 1.2; }))
			continue;
		spots.push_back(spot);
	}
	auto const &species_list{species_ids()};
	EditorSnapshot step;
	step.action = EditorSnapshot::Action::Array;
	auto number{number_of(treegenx_next_name())};
	for (auto const &spot : spots)
	{
		auto const height{draw.range(std::min(settings.brush.lowest, settings.brush.tallest), std::max(settings.brush.lowest, settings.brush.tallest) + 0.01f)};
		auto species{settings.brush.species >= 0 && settings.brush.species < static_cast<int>(species_list.size()) ?
		                 species_list[settings.brush.species] :
		                 trees::choose_from(static_cast<trees::setting>(std::clamp(settings.brush.mix, 0, static_cast<int>(trees::settings_count) - 1)), m_treegenx_mixes, height, seed_of(spot))};
		if (species.empty())
			continue;
		auto *model{treegenx_put(spot, height, species, trees::form::edge, std::format("{}{}", treegenx_prefix, number))};
		if (model == nullptr)
			continue;
		++number;
		EditorSnapshot::array_copy copy;
		copy.model = model;
		copy.uuid = model->uuid;
		step.layer = model->layer();
		step.copies.push_back(std::move(copy));
	}
	if (step.copies.empty())
	{
		ui()->set_status(STR_C("TreeGenX brush: no tree put (no species of the mix fits the heights, or no terrain there)"));
		return;
	}
	auto const put{step.copies.size()};
	trim_history();
	m_history.push_back(std::move(step));
	g_redo.clear();
	ui()->set_status(format(STR_C("TreeGenX brush: %zu trees put; Ctrl+Z takes them back"), put));
}

void editor_mode::draw_treegenx_overlay(ImDrawList *Drawlist)
{
	if (false == m_treegenx_open)
		return;
	screen_projection const projection;
	auto const ground_of{[this](glm::dvec2 const &At)
	                     {
		                     double ground{Camera.Pos.y};
		                     m_streamer.height_at(At.x, At.y, ground);
		                     return glm::dvec3{At.x, ground + 0.5, At.y};
	                     }};
	// the outline of TreeGenX
	ImVec2 previous{};
	auto has_previous{false};
	for (std::size_t index = 0; index <= m_treegenx_outline.size() && m_treegenx_outline.size() >= 2; ++index)
	{
		ImVec2 point;
		auto const visible{projection.project(ground_of(m_treegenx_outline[index % m_treegenx_outline.size()]), point)};
		if (visible && has_previous)
			Drawlist->AddLine(previous, point, IM_COL32(120, 230, 120, 230), 2.0f);
		previous = point;
		has_previous = visible;
	}
	// the trees which would be planted, a colour a species
	glm::dvec2 const camera{Camera.Pos.x, Camera.Pos.z};
	std::size_t drawn{0};
	for (auto const &candidate : m_treegenx_preview)
	{
		if (glm::distance(candidate.at, camera) > 1500.0)
			continue;
		ImVec2 dot;
		if (false == projection.project(ground_of(candidate.at), dot))
			continue;
		Drawlist->AddCircleFilled(dot, 2.5f + 3.0f * std::clamp(candidate.height / 30.0f, 0.0f, 1.0f), colour_of(candidate.species));
		if (++drawn > 20000)
			break;
	}
	// the circle of the brush on the ground
	if (m_treegenx.brush.on && false == ImGui::GetIO().WantCaptureMouse)
	{
		auto const centre{std::as_const(*this).cursor_ground()};
		constexpr int sides{40};
		ImVec2 first{};
		auto have_first{false};
		for (int side = 0; side <= sides; ++side)
		{
			auto const angle{2.0 * std::numbers::pi * side / sides};
			glm::dvec2 const at{centre.x + m_treegenx.brush.radius * std::cos(angle), centre.z + m_treegenx.brush.radius * std::sin(angle)};
			ImVec2 point;
			auto const visible{projection.project(ground_of(at), point)};
			if (visible && have_first)
				Drawlist->AddLine(first, point, IM_COL32(255, 210, 80, 220), 1.5f);
			first = point;
			have_first = visible;
		}
	}
}

void editor_mode::render_treegenx_menu()
{
	if (false == ImGui::BeginMenu("TreeGenX"))
		return;
	ImGui::MenuItem(STR_C("TreeGenX window"), nullptr, &m_treegenx_open);
	item_tooltip(STR_C("The trees of the generator on the scenery: the area, the sieve, the species, the forest data, the brush and the pool"));
	ImGui::Separator();
	auto const ready{m_streamer.active() && false == m_treegenx_survey.running() && false == m_zielsko_harvest.running()};
	if (ImGui::MenuItem(STR_C("Count and show"), nullptr, false, ready))
	{
		m_treegenx_open = true;
		treegenx_count();
	}
	if (ImGui::MenuItem(STR_C("Plant in the area"), nullptr, false, ready))
	{
		m_treegenx_open = true;
		treegenx_plant_area();
	}
	if (ImGui::MenuItem(STR_C("Remove the trees of TreeGenX in the area"), nullptr, false, ready))
	{
		auto const removed{treegenx_remove(false)};
		m_treegenx_status = format(STR_C("Taken away: %zu trees of TreeGenX; Ctrl+Z brings them back"), removed);
	}
	ImGui::Separator();
	if (ImGui::MenuItem(STR_C("Brush"), nullptr, &m_treegenx.brush.on) && m_treegenx.brush.on)
	{
		m_treegenx_open = true;
		m_treegenx_outlining = false;
	}
	if (ImGui::BeginMenu(STR_C("Area")))
	{
		if (ImGui::MenuItem(STR_C("Around the camera"), nullptr, m_treegenx.scope == 0))
			m_treegenx.scope = 0;
		if (ImGui::MenuItem(STR_C("Within the outline"), nullptr, m_treegenx.scope == 2))
			m_treegenx.scope = 2;
		if (ImGui::MenuItem(STR_C("The whole scenery"), nullptr, m_treegenx.scope == 1))
			m_treegenx.scope = 1;
		ImGui::EndMenu();
	}
	ImGui::EndMenu();
}

void editor_mode::render_treegenx_area()
{
	auto &settings{m_treegenx};
	ImGui::RadioButton(STR_C("Around the camera##treegenx"), &settings.scope, 0);
	ImGui::SameLine();
	ImGui::RadioButton(STR_C("Within the outline##treegenx"), &settings.scope, 2);
	ImGui::SameLine();
	ImGui::RadioButton(STR_C("The whole scenery##treegenx"), &settings.scope, 1);
	if (settings.scope == 0)
	{
		ImGui::SetNextItemWidth(120.0f);
		ImGui::DragFloat(STR_C("Radius (m)##treegenx"), &settings.radius, 10.0f, 50.0f, 20000.0f, "%.0f");
	}
	if (settings.scope != 2)
		return;
	if (ImGui::Checkbox(STR_C("Draw the outline##treegenx"), &m_treegenx_outlining) && m_treegenx_outlining)
		settings.brush.on = false;
	ImGui::SameLine();
	if (ImGui::SmallButton(STR_C("Clear##treegenxoutline")))
		m_treegenx_outline.clear();
	ImGui::TextDisabled(STR_C("LMB adds a point of the outline, Shift+LMB takes the last one back (%zu points)"), m_treegenx_outline.size());
}

void editor_mode::render_treegenx_sieve()
{
	auto &settings{m_treegenx};
	ImGui::TextWrapped("%s", STR_C("The trees of ZIELSKO's data (GUGiK, from airborne laser scanning, trees over 4 m): where each stands and how tall it is"));
	ImGui::SetNextItemWidth(120.0f);
	ImGui::DragFloat(STR_C("Nearest to a track (m)##treegenx"), &settings.nearest, 0.1f, 0.0f, 100.0f, "%.1f");
	item_tooltip(STR_C("From the axis of a rail track: the clearance, the poles and the cess stay free"));
	ImGui::SetNextItemWidth(120.0f);
	ImGui::DragFloat(STR_C("Farthest from a track (m)##treegenx"), &settings.farthest, 1.0f, 10.0f, 20000.0f, "%.0f");
	settings.farthest = std::max(settings.farthest, settings.nearest + 1.0f);
	ImGui::SetNextItemWidth(120.0f);
	ImGui::DragFloat(STR_C("Off the roads (m)##treegenx"), &settings.road, 0.1f, 0.0f, 30.0f, "%.1f");
	ImGui::SetNextItemWidth(120.0f);
	ImGui::DragFloat(STR_C("Lowest tree (m)##treegenx"), &settings.lowest, 0.1f, 1.0f, 40.0f, "%.1f");
	ImGui::SetNextItemWidth(120.0f);
	ImGui::DragFloat(STR_C("Spacing (m)##treegenx"), &settings.spacing, 0.1f, 0.0f, 30.0f, settings.spacing > 0.0f ? "%.1f" : STR_C("none"));
	item_tooltip(STR_C("A wood thinned out: no two trees nearer than this, the taller kept"));
	ImGui::SetNextItemWidth(120.0f);
	ImGui::DragInt(STR_C("At most##treegenx"), &settings.limit, 100.0f, 100, 2000000);
	item_tooltip(STR_C("The trees nearest to the tracks first"));
	ImGui::TextDisabled("%s", STR_C("The water bodies of the terrain stay free of trees"));
	auto const running{m_zielsko_harvest.running()};
	ImGui::BeginDisabled(running || false == georeference::scenery_origin().has_value());
	if (ImGui::Button(STR_C("Read the trees of the area##treegenx"), ImVec2(-FLT_MIN, 0.0f)))
		treegenx_read_area();
	ImGui::EndDisabled();
	item_tooltip(STR_C("The sheets of the map of the area not read yet are read in the background, as ZIELSKO reads them, and kept beside the terrain. "
	                   "The whole scenery: every county under the terrain read to the end"));
	if (running)
		ImGui::ProgressBar(static_cast<float>(m_zielsko_harvest.progress()), ImVec2(-FLT_MIN, 0.0f));
	// also once it's over: how it ended, and what didn't come
	if (auto const status{m_zielsko_harvest.status()}; false == status.empty())
		ImGui::TextWrapped("%s", status.c_str());
}

void editor_mode::render_treegenx_species()
{
	auto &mixes{m_treegenx_mixes};
	ImGui::TextWrapped("%s", STR_C("Each kind of place has its mix of species: a tree gets a species of the mix of its place, drawn by the weights, of those "
	                               "whose heights it fits. In a forest whose dominant species is known, that one as often as set"));
	ImGui::SetNextItemWidth(120.0f);
	ImGui::SliderFloat(STR_C("Dominant species of the stand##treegenx"), &mixes.dominant, 0.0f, 1.0f, "%.2f");
	ImGui::SetNextItemWidth(120.0f);
	ImGui::DragFloat(STR_C("By the water, up to (m)##treegenx"), &mixes.reach.water, 0.5f, 0.0f, 200.0f, "%.0f");
	ImGui::SetNextItemWidth(120.0f);
	ImGui::DragFloat(STR_C("By the tracks, up to (m)##treegenx"), &mixes.reach.track, 0.5f, 0.0f, 200.0f, "%.0f");
	ImGui::SetNextItemWidth(120.0f);
	ImGui::DragFloat(STR_C("By a road, up to (m)##treegenx"), &mixes.reach.road, 0.5f, 0.0f, 200.0f, "%.0f");
	auto &shown{m_treegenx.mix_shown};
	shown = std::clamp(shown, 0, static_cast<int>(trees::settings_count) - 1);
	ImGui::SetNextItemWidth(-FLT_MIN);
	if (ImGui::BeginCombo("##treegenxmix", STR_C(setting_title(static_cast<std::size_t>(shown)))))
	{
		for (std::size_t index = 0; index < trees::settings_count; ++index)
			if (ImGui::Selectable(STR_C(setting_title(index)), static_cast<int>(index) == shown))
				shown = static_cast<int>(index);
		ImGui::EndCombo();
	}
	auto &entries{mixes.entries[static_cast<std::size_t>(shown)]};
	auto const &ids{species_ids()};
	std::optional<std::size_t> erased;
	renderMixTable(entries, ids, erased);
	if (erased.has_value())
		entries.erase(entries.begin() + static_cast<std::ptrdiff_t>(*erased));
	if (ImGui::SmallButton(STR_C("Add a species##treegenx")))
		entries.emplace_back(ids.empty() ? std::string{} : ids.front(), 10.0f, 0.0f, 100.0f);
	ImGui::SameLine();
	if (ImGui::SmallButton(STR_C("Keep the mixes##treegenx")))
		treegenx_save_mixes();
	item_tooltip(STR_C("In treegenx/mixes.txt beside the terrain: the scenery's own mixes, read whenever it's edited"));
	ImGui::SameLine();
	if (ImGui::SmallButton(STR_C("The editor's mixes##treegenx")))
		mixes = trees::mixes::defaults();
}

void editor_mode::render_treegenx_forest()
{
	auto &settings{m_treegenx};
	ImGui::Checkbox(STR_C("Use the forest data##treegenx"), &settings.forest_data);
	item_tooltip(STR_C("BDOT10k: a forest, a thicket, coniferous or broadleaved; the Forest Data Bank: the dominant species and the habitat of the stand. "
	                   "Without them a tree gets its species by where it stands: by water, by the tracks, by a road, in the open"));
	ImGui::SetNextItemWidth(120.0f);
	ImGui::DragFloat(STR_C("Step of the grid (m)##treegenx"), &settings.survey_step, 5.0f, 25.0f, 500.0f, "%.0f");
	item_tooltip(STR_C("The services are asked once a cell of the grid, in the cells with trees to be planted only. A new step counts once the data kept are "
	                   "cleared"));
	std::size_t forest{0};
	std::size_t trees_outside{0};
	std::size_t none{0};
	m_treegenx_forest.counts(forest, trees_outside, none);
	ImGui::TextDisabled(STR_C("Kept: %zu cells (%zu forest, %zu trees and bushes, %zu nothing), every %.0f m"), m_treegenx_forest.size(), forest, trees_outside, none, m_treegenx_forest.step());
	auto const running{m_treegenx_survey.running()};
	if (running)
	{
		ImGui::ProgressBar(static_cast<float>(m_treegenx_survey.progress()), ImVec2(-FLT_MIN, 0.0f));
		if (ImGui::Button(STR_C("Stop asking##treegenx"), ImVec2(-FLT_MIN, 0.0f)))
		{
			m_treegenx_plant_after = false;
			m_treegenx_kept.reset();
			m_treegenx_centre.reset();
			m_treegenx_survey.stop();
			treegenx_survey_take();
		}
	}
	if (auto const status{m_treegenx_survey.status()}; false == status.empty())
		ImGui::TextWrapped("%s", status.c_str());
	ImGui::BeginDisabled(running);
	if (ImGui::Button(STR_C("Ask the forest data of the area##treegenx"), ImVec2(-FLT_MIN, 0.0f)))
		treegenx_survey_start(false);
	if (main_button(STR_C("Clear the forest data kept##treegenx"), ImVec2(-FLT_MIN, 0.0f)))
	{
		m_treegenx_forest = treegenx_data::forest_map{std::max(25.0, static_cast<double>(settings.survey_step))};
		std::error_code error;
		std::filesystem::remove(treegenx_folder() + "forest.txt", error);
	}
	ImGui::EndDisabled();
}

void editor_mode::render_treegenx_brush()
{
	auto &settings{m_treegenx};
	if (ImGui::Checkbox(STR_C("Plant with the brush##treegenx"), &settings.brush.on) && settings.brush.on)
		m_treegenx_outlining = false;
	item_tooltip(STR_C("A click of LMB in the view plants trees in the circle, one step of the history: for what the data don't cover, the bushes and the "
	                   "low trees"));
	ImGui::SetNextItemWidth(120.0f);
	ImGui::DragFloat(STR_C("Radius of the brush (m)##treegenx"), &settings.brush.radius, 0.2f, 0.5f, 100.0f, "%.1f");
	ImGui::SetNextItemWidth(120.0f);
	ImGui::DragFloat(STR_C("Trees in 100 m2##treegenx"), &settings.brush.density, 0.1f, 0.1f, 60.0f, "%.1f");
	ImGui::SetNextItemWidth(120.0f);
	ImGui::DragFloatRange2(STR_C("Height (m)##treegenx"), &settings.brush.lowest, &settings.brush.tallest, 0.1f, 0.5f, 45.0f, "%.1f", "%.1f");
	auto const &ids{species_ids()};
	ImGui::SetNextItemWidth(-FLT_MIN);
	auto const chosen{settings.brush.species >= 0 && settings.brush.species < static_cast<int>(ids.size()) ?
	                      display_name(ids[settings.brush.species]) :
	                      format(STR_C("The mix: %s"), STR_C(setting_title(static_cast<std::size_t>(std::clamp(settings.brush.mix, 0, static_cast<int>(trees::settings_count) - 1)))))};
	if (ImGui::BeginCombo("##treegenxbrush", chosen.c_str()))
	{
		for (std::size_t index = 0; index < trees::settings_count; ++index)
			if (ImGui::Selectable(format(STR_C("The mix: %s"), STR_C(setting_title(index))).c_str(), settings.brush.species < 0 && settings.brush.mix == static_cast<int>(index)))
			{
				settings.brush.species = -1;
				settings.brush.mix = static_cast<int>(index);
			}
		ImGui::Separator();
		for (std::size_t index = 0; index < ids.size(); ++index)
			if (ImGui::Selectable(display_name(ids[index]).c_str(), settings.brush.species == static_cast<int>(index)))
				settings.brush.species = static_cast<int>(index);
		ImGui::EndCombo();
	}
}

void editor_mode::render_treegenx_pool()
{
	auto &settings{m_treegenx};
	ImGui::TextWrapped("%s", STR_C("A tree is one of the variants of its species, its class of height and its form, scaled to its own height and width and "
	                               "turned. The models of the variants are made by the game the first time they're needed, for the time of the year of "
	                               "the scenery, and kept in models/treegenx"));
	ImGui::SetNextItemWidth(120.0f);
	ImGui::SliderInt(STR_C("Variants of each##treegenx"), &settings.variants, 1, 12);
	item_tooltip(STR_C("Of each species, class of height and form. More: more different trees, and more models to be made the first time"));
	ImGui::SetNextItemWidth(120.0f);
	ImGui::SliderFloat(STR_C("Step of the classes of height##treegenx"), &settings.step, 0.08f, 0.5f, "%.2f");
	item_tooltip(STR_C("Each class this much taller than the one before: smaller, fewer trees scaled much, and more models"));
	ImGui::SetNextItemWidth(120.0f);
	ImGui::DragFloat(STR_C("Drawn up to (m)##treegenx"), &settings.range, 10.0f, 200.0f, 10000.0f, "%.0f");
	ImGui::TextDisabled(STR_C("Leaves of a full tree carried: %.0f%% (eu07.ini: treegenx.share)"), static_cast<double>(treegenx::share()) * 100.0);
	auto const season{std::string{treegenx::season_name()}};
	ImGui::TextDisabled(STR_C("Made for the %s, as the scenery is loaded (eu07.ini: treegenx.season)"), STR_C(season.c_str()));
	item_tooltip(STR_C("auto: by the date the scenery starts at; or spring, summer, autumn, winter. The trees of a scenery loaded change only with the next "
	                   "loading"));
}

void editor_mode::render_treegenx_actions()
{
	auto const busy{m_treegenx_survey.running() || m_zielsko_harvest.running()};
	ImGui::BeginDisabled(busy);
	if (main_button(STR_C("Plant##treegenx"), ImVec2(-FLT_MIN, tall_button_height())))
	{
		treegenx_plant_area();
	}
	item_tooltip(STR_C("The forest data of the cells not asked yet are asked first, in the background; then the trees of TreeGenX planted before within "
	                   "the area go and the trees through the sieve are planted, one step of the history"));
	if (ImGui::Button(STR_C("Count and show##treegenx"), ImVec2(-FLT_MIN, 0.0f)))
		treegenx_count();
	if (main_button(STR_C("Remove the trees of TreeGenX in the area##treegenx"), ImVec2(-FLT_MIN, 0.0f)))
	{
		auto const removed{treegenx_remove(false)};
		m_treegenx_status = format(STR_C("Taken away: %zu trees of TreeGenX; Ctrl+Z brings them back"), removed);
	}
	if (ImGui::Button(STR_C("Classic trees into trees of TreeGenX##treegenx"), ImVec2(-FLT_MIN, 0.0f)))
		treegenx_convert_classic();
	item_tooltip(STR_C("The trees of tree.inc, treesmall.inc and treebig.inc within the area become the trees of TreeGenX that treegenx.classic shows in "
	                   "their place, saved as model nodes in the layer of each include, one step of the history. A release without TreeGenX doesn't read them"));
	ImGui::EndDisabled();
	if (false == m_treegenx_status.empty())
		ImGui::TextColored(ui_style::Ink(ImVec4(1.0f, 0.82f, 0.24f, 1.0f)), "%s", m_treegenx_status.c_str());
}

void editor_mode::treegenx_survey_finish()
{
	treegenx_survey_take();
	if (false == m_treegenx_plant_after || m_treegenx_survey.running())
		return;
	m_treegenx_plant_after = false;
	if (m_treegenx_survey.finished())
	{
		treegenx_load();
		treegenx_plant(&m_treegenx_kept);
		// with the window closed it's told of in the status line
		if (false == m_treegenx_open)
			ui()->set_status("TreeGenX: " + m_treegenx_status);
	}
	else if (false == m_treegenx_open)
	{
		// nothing planted: why is told in the window, or here with it closed
		ui()->set_status("TreeGenX: " + m_treegenx_survey.status());
	}
	m_treegenx_kept.reset();
	m_treegenx_centre.reset();
}

void editor_mode::render_treegenx_window()
{
	treegenx_survey_finish();
	if (false == m_treegenx_open)
	{
		m_treegenx_outlining = false;
		m_treegenx.brush.on = false;
		return;
	}
	treegenx_load();
	ImGui::SetNextWindowSize(ImVec2(460.0f * Global.ui_scale, 640.0f * Global.ui_scale), ImGuiCond_FirstUseEver);
	if (false == ImGui::Begin("TreeGenX###treegenx", &m_treegenx_open, ImGuiWindowFlags_NoCollapse))
	{
		ImGui::End();
		return;
	}
	if (false == m_streamer.active())
	{
		ImGui::TextWrapped("%s", STR_C("The scenery has no terrain yet. It's made in the Terrain field of work"));
		ImGui::End();
		return;
	}
	if (ImGui::BeginTabBar("##treegenxtabs"))
	{
		auto const tab{[](char const *Title, auto const &Body)
		               {
			               if (ImGui::BeginTabItem(Title))
			               {
				               Body();
				               ImGui::EndTabItem();
			               }
		               }};
		tab(STR_C("Area##treegenxtab"),
		    [this]()
		    {
			    render_treegenx_area();
			    ImGui::SeparatorText(STR_C("The sieve"));
			    render_treegenx_sieve();
		    });
		tab(STR_C("Species##treegenxtab"), [this]() { render_treegenx_species(); });
		tab(STR_C("Forest data##treegenxtab"), [this]() { render_treegenx_forest(); });
		tab(STR_C("Brush##treegenxtab"), [this]() { render_treegenx_brush(); });
		tab(STR_C("Pool##treegenxtab"), [this]() { render_treegenx_pool(); });
		ImGui::EndTabBar();
	}
	ImGui::Separator();
	render_treegenx_actions();
	ImGui::End();
}

namespace
{

double constexpr probeStep{400.0}; // m between the points ZIELSKO is asked of

using probeCell = std::pair<std::int64_t, std::int64_t>;

// the cells within Rings of the cell, as a circle of them
void cellsRound(probeCell const &Centre, std::int64_t const Rings, std::set<probeCell> &Cells)
{
	for (auto dx = -Rings; dx <= Rings; ++dx)
		for (auto dz = -Rings; dz <= Rings; ++dz)
			if (dx * dx + dz * dz <= (Rings + 1) * (Rings + 1))
				Cells.emplace(Centre.first + dx, Centre.second + dz);
}

// the cells of probeStep the tracks of the scenery pass within Reach of: the tracks every 100 m, along all their length rather
// than by one point each, and no cell over the box round them that holds no tree near a track
std::set<probeCell> cellsNearTracks(double const Reach)
{
	track_points tracks;
	tracks.gather(1, 100.0);
	std::set<probeCell> passed;
	for (auto const &[key, points] : tracks.all())
		for (auto const &point : points)
			passed.emplace(track_points::cell(point.x, probeStep), track_points::cell(point.z, probeStep));
	auto const rings{static_cast<std::int64_t>(std::ceil(Reach / probeStep))};
	std::set<probeCell> cells;
	for (auto const &centre : passed)
		cellsRound(centre, rings, cells);
	return cells;
}

} // namespace

void editor_mode::treegenx_read_area()
{
	auto const origin{georeference::scenery_origin()};
	if (false == origin.has_value())
		return;
	// a point every 400 m over the box of the area, as ZIELSKO asks
	glm::dvec2 low{Camera.Pos.x - m_treegenx.radius, Camera.Pos.z - m_treegenx.radius};
	glm::dvec2 high{Camera.Pos.x + m_treegenx.radius, Camera.Pos.z + m_treegenx.radius};
	if (m_treegenx.scope == 2 && m_treegenx_outline.size() >= 3)
	{
		low = m_treegenx_outline.front();
		high = low;
		for (auto const &point : m_treegenx_outline)
		{
			low = glm::min(low, point);
			high = glm::max(high, point);
		}
	}
	std::vector<zielsko::probe> probes;
	// the whole scenery: along its tracks, within the margin the trees are taken within; with no tracks, round the camera
	if (m_treegenx.scope == 1)
	{
		for (auto const &[x, z] : cellsNearTracks(static_cast<double>(m_treegenx.farthest)))
			add_probe(probes, origin->y - (static_cast<double>(x) + 0.5) * probeStep, origin->x + (static_cast<double>(z) + 0.5) * probeStep);
		if (false == probes.empty())
		{
			m_zielsko_harvest.start(zielsko_folder(), std::move(probes), true);
			return;
		}
	}
	// a probe every 400 m, one past the far edges
	auto const across{static_cast<int>(std::floor((high.x - low.x) / 400.0)) + 1};
	auto const along{static_cast<int>(std::floor((high.y - low.y) / 400.0)) + 1};
	for (int ix = 0; ix <= across; ++ix)
		for (int iz = 0; iz <= along; ++iz)
			add_probe(probes, origin->y - (low.x + 400.0 * ix), origin->x + (low.y + 400.0 * iz));
	m_zielsko_harvest.start(zielsko_folder(), std::move(probes), m_treegenx.scope == 1);
}

std::string editor_mode::zielsko_folder() const
{
	return m_streamer.directory() + "zielsko/";
}
