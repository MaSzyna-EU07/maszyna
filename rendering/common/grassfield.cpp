/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "rendering/common/grassfield.h"

#include "simulation/simulationenvironment.h"
#include "simulation/simulationtime.h"
#include "utilities/Globals.h"
#include "utilities/Timer.h"

#include <algorithm>
#include <array>
#include <ranges>
#include <glm/gtc/matrix_transform.hpp>

namespace gfx
{

namespace
{

int constexpr max_blades{65536}; // drawn in a tile of grass at most, as before the crops
int constexpr max_plants{262144}; // and in a tile a crop grows in (a tile of 15.6 m of a crop of 1000 stalks/m2)
float constexpr blade_reach{1.5f}; // metres the bounds of a tile reach above its ground, for the blades

// the share of the blades drawn at specified distance: fewer further away, for speed (from Thinning), and fewer and fewer from
// Fade to Reach, where the grass ends; the same as lod_share() of grass.vert
float lod_share(float const Distance, float const Thinning, float const Fade, float const Reach)
{
	auto const share{Distance <= Thinning ? 1.f : std::pow(Thinning / Distance, 1.5f)};
	auto const t{std::clamp((Distance - Fade) / std::max(Reach - Fade, 1e-3f), 0.f, 1.f)};
	return share * (1.f - t * t * (3.f - 2.f * t));
}

// the grass through the year, by the day of the year: x how dry it is, y how fresh (the green of spring), z how grown (share
// of the height). the turns follow the seasons of the textures (world_environment::compute_season(): winter till day 65,
// spring till 158, summer till 252, autumn till 341): dormant and dry in winter, greening up and growing through spring,
// fresh in May, drying out from August, the dry grass lying lower towards winter
glm::vec3 grass_season(int const Yearday)
{
	struct point
	{
		float day;
		glm::vec3 value;
	};
	static std::array<point, 11> const year{{{1.f, {0.80f, 0.f, 0.55f}},    {65.f, {0.80f, 0.f, 0.55f}},   {100.f, {0.45f, 0.3f, 0.70f}}, {135.f, {0.05f, 1.f, 0.90f}},
	                                         {170.f, {0.f, 0.4f, 1.f}},     {200.f, {0.10f, 0.f, 1.f}},    {240.f, {0.35f, 0.f, 1.f}},    {280.f, {0.50f, 0.f, 0.95f}},
	                                         {320.f, {0.65f, 0.f, 0.80f}},  {341.f, {0.80f, 0.f, 0.60f}},  {367.f, {0.80f, 0.f, 0.55f}}}};
	auto const day{std::clamp(static_cast<float>(Yearday), 1.f, 366.f)};
	for (std::size_t i = 1; i < std::size(year); ++i)
		if (day <= year[i].day)
		{
			auto const t{(day - year[i - 1].day) / (year[i].day - year[i - 1].day)};
			return glm::mix(year[i - 1].value, year[i].value, t * t * (3.f - 2.f * t));
		}
	return year[std::size(year) - 1].value;
}

// the distances of a kind (as frame_draw::lod: where it thins out, where it fades, where it ends) and how much wider its blades
// grow as fewer of them are drawn (the power of the share); the grass has those of the frame, a crop with a reach of its own
// thins out later and keeps the field covered
glm::vec4 kind_lod(gfx::grass_kind const &Kind, glm::vec4 const &Frame)
{
	auto const reach{Kind.reach * std::max(0.f, Global.gfx_grass_crops)};
	if (reach <= 0.f)
		return glm::vec4{Frame.x, Frame.y, Frame.z, 0.5f};
	auto const end{std::max(reach, 10.f)};
	return glm::vec4{std::max(3.f, end * 0.27f), end - std::max(15.f, end * 0.1f), end, 0.9f};
}

// a kind which is a crop: a plant, or a kind with a reach of its own. With gfx.grass.crops 0 the crops aren't drawn at all
bool is_crop(gfx::grass_kind const &Kind)
{
	return Kind.archetype != 0 || Kind.reach > 0.f;
}

bool drawn(gfx::grass_kind const &Kind)
{
	return Global.gfx_grass_crops > 0.f || false == is_crop(Kind);
}

// what of the kinds of a chunk is the same in every tile: the table of the kinds (chunk_draw) and the shares of their blades
struct chunk_kinds
{
	std::array<glm::vec4, 4> base{};
	std::array<glm::vec4, 4> tip{};
	std::array<glm::vec4, 4> shape{};
	std::array<glm::vec4, 4> dry{};
	std::array<glm::vec4, 4> head{};
	std::array<glm::vec4, 4> headshape{};
	std::array<glm::vec4, 4> light{};
	std::array<glm::vec4, 4> lods{};
	std::array<int, 4> archetype{};
	std::array<bool, 4> crop{};
	glm::vec4 share{0.f};
	float densest{0.f};
	float tallest{0.f};

	// the table of the kinds, as a chunk is drawn with it
	void into(grass_field::chunk_draw &Draw) const
	{
		Draw.base = base;
		Draw.tip = tip;
		Draw.shape = shape;
		Draw.share = share;
		Draw.dry = dry;
		Draw.head = head;
		Draw.headshape = headshape;
		Draw.light = light;
		Draw.lods = lods;
	}

	chunk_kinds(std::vector<gfx::grass_kind> const &Kinds, std::array<int, 4> const &Indices, glm::vec4 const &Frame)
	{
		for (auto const index : Indices)
			if (index >= 0 && index < static_cast<int>(Kinds.size()) && drawn(Kinds[index]))
				densest = std::max(densest, Kinds[index].density);
		if (densest <= 0.f)
			return;
		for (std::size_t i = 0; i < Indices.size(); ++i)
		{
			if (Indices[i] < 0 || Indices[i] >= static_cast<int>(Kinds.size()))
				continue;
			auto const &kind{Kinds[Indices[i]]};
			if (false == drawn(kind))
				continue;
			crop[i] = is_crop(kind);
			base[i] = glm::vec4{kind.base, 0.f};
			tip[i] = glm::vec4{kind.tip, 0.f};
			shape[i] = glm::vec4{kind.height, kind.variation, kind.width, kind.bend};
			dry[i] = glm::vec4{kind.dry, kind.seasonal};
			head[i] = glm::vec4{kind.head, static_cast<float>(kind.archetype)};
			headshape[i] = glm::vec4{kind.head_length, kind.head_width, kind.head_droop, kind.awns};
			light[i] = glm::vec4{kind.translucency, kind.sheen, 0.f, 0.f};
			lods[i] = kind_lod(kind, Frame);
			archetype[i] = kind.archetype;
			share[static_cast<glm::length_t>(i)] = kind.density / densest;
			// the awns and a hanging ear reach above the height too
			tallest = std::max(tallest, (kind.height + kind.awns) * 1.5f);
		}
	}
};

// how a tile at a distance is drawn: the share of the blades of the kinds which grow in it drawn there (the most of them), its
// segments and the vertices of its plants
struct tile_plan
{
	float share{0.f};
	int segments{1};
	int vertices{0};
	bool crop{false}; // a crop grows in it: more plants may be drawn in it than blades of grass

	tile_plan(chunk_kinds const &Kinds, std::array<float, 4> const &Most, float const Distance)
	{
		glm::vec4 farthest{0.f};
		for (std::size_t i = 0; i < Most.size(); ++i)
		{
			if (Most[i] <= 0.f || Kinds.share[static_cast<glm::length_t>(i)] <= 0.f)
				continue;
			auto const &lod{Kinds.lods[i]};
			if (Distance <= lod.z)
				share = std::max(share, lod_share(Distance, lod.x, lod.y, lod.z));
			if (lod.z > farthest.z)
				farthest = lod;
		}
		if (share <= 0.f)
			return;
		// fewer segments further away
		if (Distance < farthest.x * 1.5f)
			segments = 3;
		else if (Distance < farthest.y * 0.5f)
			segments = 2;
		for (std::size_t i = 0; i < Most.size(); ++i)
			if (Most[i] > 0.f && Kinds.share[static_cast<glm::length_t>(i)] > 0.f)
			{
				vertices = std::max(vertices, grass_field::plant_vertices(Kinds.archetype[i], segments));
				crop = crop || Kinds.crop[i];
			}
	}
};

// the lowest and the highest ground of the cells X0..X1, Z0..Z1 of a chunk, into Low and High
void groundRange(grass_chunk const &Source, int const X0, int const X1, int const Z0, int const Z1, float &Low, float &High)
{
	auto const side{Source.cells + 1};
	for (int z = Z0; z <= Z1; ++z)
		for (int x = X0; x <= X1; ++x)
		{
			auto const height{Source.heights[static_cast<std::size_t>(z) * side + x]};
			Low = std::min(Low, height);
			High = std::max(High, height);
		}
}

// the densest grass sample of the kind Kind of a chunk within the samples X0..X1, Z0..Z1
std::uint8_t densestSample(grass_chunk const &Source, std::size_t const Kind, int const X0, int const X1, int const Z0, int const Z1)
{
	auto const samples{Source.samples + 1};
	auto const plane{static_cast<std::size_t>(samples) * samples};
	std::uint8_t most{0};
	for (int z = Z0; z <= Z1; ++z)
		for (int x = X0; x <= X1; ++x)
			most = std::max(most, Source.density[Kind * plane + static_cast<std::size_t>(z) * samples + x]);
	return most;
}

} // namespace

int grass_field::plant_vertices(int const Archetype, int const Segments)
{
	auto const stalk{2 * (Segments + 1)};
	switch (Archetype)
	{
	case 1: // cereal: the stalk, the ear in Segments pairs and its tip
		return stalk + 2 * Segments + 1;
	case 2: // awned: and a pair at the top of the ear the awns go up from
		return stalk + 2 * Segments + 3;
	case 3: // panicle
	case 4: // rape: the stalk with its last vertex repeated and Segments + 2 cards, each its first and last corner repeated
		return stalk + 1 + 6 * (Segments + 2);
	case 5: // stubble
	case 6: // straw: the stalk as wide at its top as at its root
		return stalk;
	default: // the blade of grass, to its tip
		return 2 * Segments + 1;
	}
}

void grass_field::release(std::uint64_t const Id, chunk &Chunk)
{
	if (Chunk.uploaded)
		gpu_release(Id);
	Chunk.uploaded = false;
}

void grass_field::clear()
{
	for (auto &[chunkId, owned] : m_chunks)
		release(chunkId, owned);
	m_chunks.clear();
}

glm::mat4 grass_field::chunk_draw::modelview(glm::mat4 const &View) const
{
	auto const moved{glm::translate(View, glm::vec3{offset})};
	if (false == placed)
		return moved;
	return moved * turn;
}

glm::dvec3 grass_field::chunk::to_chunk(glm::dvec3 const &World) const
{
	if (false == placed)
		return World;
	return glm::dvec3{corner.x, 0.0, corner.y} + glm::transpose(frame) * (World - origin);
}

glm::dvec3 grass_field::chunk::to_world(glm::dvec3 const &Point) const
{
	if (false == placed)
		return Point;
	return origin + frame * (Point - glm::dvec3{corner.x, 0.0, corner.y});
}

void grass_field::upload(std::uint64_t const Id, chunk &Chunk, gfx::grass_chunk const &Source)
{
	release(Id, Chunk);
	Chunk.version = Source.version;
	Chunk.corner = Source.corner;
	Chunk.placed = Source.placed;
	Chunk.origin = Source.origin;
	Chunk.frame = Source.frame;
	Chunk.size = Source.size;
	Chunk.cells = Source.cells;
	Chunk.samples = Source.samples;
	Chunk.kinds = Source.kinds;
	gpu_upload(Id, Source);
	Chunk.uploaded = true;

	std::size_t kinds{0};
	while (kinds < Source.kinds.size() && Source.kinds[kinds] >= 0)
		++kinds;

	// the ground and the densest place of every kind of each tile, to skip the empty tiles and to draw as many blades as needed
	auto const spacing{static_cast<double>(Source.size) / Source.cells};
	auto const step{static_cast<double>(Source.size) / Source.samples};
	auto const tilesize{static_cast<double>(Source.size) / tiles};
	for (int tz = 0; tz < tiles; ++tz)
		for (int tx = 0; tx < tiles; ++tx)
		{
			auto &part{Chunk.parts[static_cast<std::size_t>(tz) * tiles + tx]};
			auto const cellRange = [](double const From, double const To, double const Step, int const Last) {
				return std::make_pair(std::clamp(static_cast<int>(std::floor(From / Step)), 0, Last), std::clamp(static_cast<int>(std::ceil(To / Step)), 0, Last));
			};
			auto const [gx0, gx1]{cellRange(tx * tilesize, (tx + 1) * tilesize, spacing, Source.cells)};
			auto const [gz0, gz1]{cellRange(tz * tilesize, (tz + 1) * tilesize, spacing, Source.cells)};
			part.low = std::numeric_limits<float>::max();
			part.high = -std::numeric_limits<float>::max();
			groundRange(Source, gx0, gx1, gz0, gz1, part.low, part.high);
			part.most.fill(0.f);
			auto const [sx0, sx1]{cellRange(tx * tilesize, (tx + 1) * tilesize, step, Source.samples)};
			auto const [sz0, sz1]{cellRange(tz * tilesize, (tz + 1) * tilesize, step, Source.samples)};
			for (std::size_t kind = 0; kind < kinds; ++kind)
				part.most[kind] = densestSample(Source, kind, sx0, sx1, sz0, sz1) / 255.f;
		}
}

void grass_field::update(std::vector<gfx::grass_kind> const &Kinds, std::vector<gfx::grass_chunk> const &Chunks)
{
	m_kinds = Kinds;
	for (auto &owned : m_chunks | std::views::values)
		owned.listed = false;
	if (false == Global.gfx_grass)
	{
		clear();
		return;
	}
	for (auto const &source : Chunks)
	{
		if (source.heights == nullptr || source.density == nullptr || source.cells <= 0 || source.samples <= 0)
			continue;
		auto &entry{m_chunks[source.id]};
		entry.listed = true;
		if (false == entry.uploaded || entry.version != source.version)
			upload(source.id, entry, source);
	}
	// what's no longer near goes
	for (auto it = m_chunks.begin(); it != m_chunks.end();)
	{
		if (it->second.listed)
		{
			++it;
			continue;
		}
		release(it->first, it->second);
		it = m_chunks.erase(it);
	}
}

bool grass_field::prepare(glm::dvec3 const &Camera, std::function<bool(scene::bounding_area const &)> const &Visible)
{
	if (false == Global.gfx_grass || m_chunks.empty() || m_kinds.empty())
		return false;

	m_chunkdraws.clear();
	m_tiledraws.clear();
	m_triangles = 0;
	// whole up to the distance, thinning out to the fading distance
	auto const fade{std::max(5.f, Global.gfx_grass_distance)};
	auto const reach{std::max(fade + 1.f, Global.gfx_grass_fadedistance)};
	auto const thinning{std::max(3.f, fade * 0.2f)};
	auto const multiplier{std::max(0.f, Global.gfx_grass_density)};

	m_frame.lod = glm::vec4{thinning, fade, reach, 0.f};
	auto const season{grass_season(simulation::Time.year_day())};
	m_frame.season = glm::vec4{season.x, season.y, season.z, 0.f};
	// the wind sways the blades along it, harder in the gusts
	auto const wind{glm::vec3{simulation::Environment.wind()}};
	auto const windspeed{glm::length(glm::vec2{wind.x, wind.z})};
	auto const winddirection{windspeed > 0.01f ? glm::vec2{wind.x, wind.z} / windspeed : glm::vec2{1.f, 0.f}};
	m_frame.wind = glm::vec4{winddirection.x, winddirection.y, std::clamp(windspeed / 15.f, 0.f, 1.f), static_cast<float>(std::fmod(Timer::GetTime(), 3600.0))};

	prepare_pass const pass{Camera, reach, multiplier};
	for (auto const &[id, owned] : m_chunks)
		prepare_chunk(id, owned, pass, Visible);
	// from the nearest: the blades in front are drawn first, and those they hide fail the depth test before they're shaded
	for (auto const &chunk : m_chunkdraws)
	{
		auto const first{m_tiledraws.begin() + static_cast<std::ptrdiff_t>(chunk.first)};
		std::ranges::sort(first, first + static_cast<std::ptrdiff_t>(chunk.count), {}, &tile_draw::distance);
	}
	std::ranges::sort(m_chunkdraws, {}, &chunk_draw::nearest);
	return true;
}

void grass_field::prepare_chunk(std::uint64_t const Id, chunk const &Chunk, prepare_pass const &Pass, std::function<bool(scene::bounding_area const &)> const &Visible)
{
	// the kinds of the chunk, the share of the blades of each against its densest, and the plants and the distances of each
	chunk_kinds const kinds(m_kinds, Chunk.kinds, m_frame.lod);
	if (kinds.densest <= 0.f)
		return;
	auto const tallest{kinds.tallest + blade_reach};
	auto farthest{Pass.reach};
	for (auto const &lod : kinds.lods)
		farthest = std::max(farthest, lod.z);
	// the distances and the draws in the axes of the chunk
	auto const camera{Chunk.to_chunk(Pass.camera)};

	auto const tilesize{Chunk.size / tiles};
	bool set{false};
	for (int tile = 0; tile < tiles * tiles; ++tile)
	{
		auto const tz{tile / tiles};
		auto const tx{tile % tiles};
		auto const &part{Chunk.parts[static_cast<std::size_t>(tz) * tiles + tx]};
		auto const fill{std::min(1.f, glm::dot(glm::vec4{part.most[0], part.most[1], part.most[2], part.most[3]}, kinds.share))};
		if (fill <= 0.f)
			continue;
		// distance to the box of the tile
		glm::dvec3 const low{Chunk.corner.x + static_cast<float>(tx) * tilesize, part.low, Chunk.corner.y + static_cast<float>(tz) * tilesize};
		glm::dvec3 const high{low.x + tilesize, part.high + tallest, low.z + tilesize};
		auto const nearest{glm::clamp(camera, low, high)};
		auto const distance{static_cast<float>(glm::length(nearest - camera))};
		if (distance > farthest)
			continue;
		// how much of the kinds growing in the tile is drawn at its distance, with how many segments and vertices
		tile_plan const plan(kinds, part.most, distance);
		if (plan.share <= 0.f)
			continue;
		if (false == Visible(scene::bounding_area{Chunk.to_world((low + high) * 0.5), static_cast<float>(glm::length(high - low) * 0.5)}))
			continue;
		auto const full{tilesize * tilesize * kinds.densest * Pass.multiplier * fill};
		auto const count{std::min(plan.crop ? max_plants : max_blades, static_cast<int>(std::ceil(full * plan.share)))};
		if (count <= 0)
			continue;
		if (false == set)
		{
			// the chunk is drawn relative to its corner, the heights as they are
			set = true;
			chunk_draw draw;
			draw.id = Id;
			draw.offset = Chunk.placed ? Chunk.origin - Pass.camera : glm::dvec3{Chunk.corner.x - camera.x, -camera.y, Chunk.corner.y - camera.z};
			draw.placed = Chunk.placed;
			draw.turn = glm::mat4{glm::mat3{Chunk.frame}};
			draw.chunk = glm::vec4{Chunk.size, static_cast<float>(Chunk.cells), static_cast<float>(Chunk.samples), 0.f};
			draw.camera = glm::vec4{static_cast<float>(camera.x - Chunk.corner.x), static_cast<float>(camera.y), static_cast<float>(camera.z - Chunk.corner.y), 0.f};
			kinds.into(draw);
			draw.first = m_tiledraws.size();
			draw.nearest = distance;
			m_chunkdraws.push_back(draw);
		}
		auto const segments{plan.segments};
		// the number of the tile in the world, the seed of its blades
		auto const seedx{static_cast<float>(std::floor(Chunk.corner.x / tilesize + 0.5) + tx)};
		auto const seedz{static_cast<float>(std::floor(Chunk.corner.y / tilesize + 0.5) + tz)};
		tile_draw draw;
		draw.tile = glm::vec4{static_cast<float>(tx) * tilesize, static_cast<float>(tz) * tilesize, tilesize, std::max(1.f, full)};
		draw.part = glm::vec4{fill, static_cast<float>(segments), seedx, seedz};
		draw.count = count;
		draw.segments = segments;
		draw.vertices = plan.vertices;
		draw.distance = distance;
		m_tiledraws.push_back(draw);
		++m_chunkdraws.back().count;
		m_chunkdraws.back().nearest = std::min(m_chunkdraws.back().nearest, distance);
		m_triangles += static_cast<std::size_t>(count) * static_cast<std::size_t>(std::max(0, plan.vertices - 2));
	}
}

} // namespace gfx
