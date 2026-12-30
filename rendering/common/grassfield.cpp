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

#include "rendering/common/fargrass.h"
#include "simulation/simulationenvironment.h"
#include "simulation/simulationtime.h"
#include "utilities/globalgraphics.h"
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

// the blades of a kind on a square metre where it's painted thickest: gfx.grass.light gives the grasses more of them, the crops not
float drawnDensity(gfx::grass_kind const &Kind)
{
	return (Global.gfx_grass_light && false == GrassKindIsCrop(Kind)) ? Kind.density * grassLightDensity : Kind.density;
}

// whether the kind is drawn as the sward of gfx.grass.natural: the grasses, not the crops
bool isSward(gfx::grass_kind const &Kind)
{
	return Global.grassNatural && false == GrassKindIsCrop(Kind);
}

// the blades of the sward of a kind on a square metre: they are thinner than those the kind is made for (grass_natural.glsl), and so
// more of them cover the ground
float swardBlades(gfx::grass_kind const &Kind)
{
	return 1100.f + 6.f * Kind.density;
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
	// gfx.grass.natural: the blades and the stems of the grasses on a square metre, which are drawn as the sward and not by the shares
	glm::vec4 blades{0.f};
	glm::vec4 stems{0.f};

	// the shares of the blades and of the stems of the kinds against the densest of them, in the table where the shader reads them
	void shareSward()
	{
		auto const most = [](glm::vec4 const &Values) { return std::max({Values.x, Values.y, Values.z, Values.w, 1e-3f}); };
		for (std::size_t i = 0; i < light.size(); ++i)
		{
			auto const slot{static_cast<glm::length_t>(i)};
			light[i].z = blades[slot] / most(blades);
			light[i].w = stems[slot] / most(stems);
		}
	}

	grass_field::chunk_draw table() const
	{
		grass_field::chunk_draw draw;
		into(draw);
		return draw;
	}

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

	chunk_kinds(std::vector<gfx::grass_kind> const &Kinds, std::array<int, 4> const &Indices, glm::vec4 const &Frame, float const Dormant)
	{
		for (auto const index : Indices)
			if (index >= 0 && index < static_cast<int>(Kinds.size()) && GrassKindDrawn(Kinds[index], Global.gfx_grass_crops) && false == isSward(Kinds[index]))
				densest = std::max(densest, drawnDensity(Kinds[index]));
		for (std::size_t i = 0; i < Indices.size(); ++i)
		{
			if (Indices[i] < 0 || Indices[i] >= static_cast<int>(Kinds.size()))
				continue;
			auto const &kind{Kinds[Indices[i]]};
			if (false == GrassKindDrawn(kind, Global.gfx_grass_crops))
				continue;
			crop[i] = GrassKindIsCrop(kind);
			base[i] = glm::vec4{kind.base, GrassKindDormancy(kind, Dormant)};
			tip[i] = glm::vec4{kind.tip, 0.f};
			shape[i] = glm::vec4{kind.height, kind.variation, kind.width, kind.bend};
			dry[i] = glm::vec4{kind.dry, kind.seasonal};
			head[i] = glm::vec4{kind.head, static_cast<float>(kind.archetype)};
			headshape[i] = glm::vec4{kind.head_length, kind.head_width, kind.head_droop, kind.awns};
			light[i] = glm::vec4{kind.translucency, kind.sheen, 0.f, 0.f};
			lods[i] = GrassKindLod(kind, Frame, Global.gfx_grass_crops);
			archetype[i] = kind.archetype;
			auto const slot{static_cast<glm::length_t>(i)};
			if (isSward(kind))
			{
				blades[slot] = swardBlades(kind);
				stems[slot] = kind.stems;
				tip[i].a = kind.dead;
				lods[i] = glm::vec4{grassNaturalWhole, Frame.y, Frame.z, kind.stemHeight};
				tallest = std::max(tallest, std::max(kind.height, kind.stemHeight) * 1.6f);
				continue;
			}
			share[slot] = densest > 0.f ? drawnDensity(kind) / densest : 0.f;
			// the awns and a hanging ear reach above the height too
			tallest = std::max(tallest, (kind.height + kind.awns) * 1.5f);
		}
		shareSward();
	}
};

// how many segments a plant of the sward has at a distance
int swardSegments(grass_field::Layer const Layer, float const Distance)
{
	if (Layer == grass_field::Layer::stems)
	{
		if (Distance < 10.f)
			return 3;
		return Distance < 28.f ? 2 : 1;
	}
	if (Distance < 6.f)
		return 6;
	if (Distance < 14.f)
		return 4;
	return Distance < 35.f ? 2 : 1;
}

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

// the blades drawn in a tile which would have Full of them up close: as many as its Plan asks for, up to the most of a tile
int bladeCount(tile_plan const &Plan, float const Full)
{
	// gfx.grass.light: more blades of the grasses (drawnDensity()), and as many more of them in a tile at most
	auto const lightDensity{(Global.gfx_grass_light && false == Plan.crop) ? grassLightDensity : 1.f};
	return std::min(Plan.crop ? max_plants : static_cast<int>(max_blades * lightDensity), static_cast<int>(std::ceil(Full * Plan.share)));
}

// the farthest any of the kinds of a chunk is drawn, Reach at least
float farthestKind(chunk_kinds const &Kinds, float const Reach)
{
	auto farthest{Reach};
	for (auto const &lod : Kinds.lods)
		farthest = std::max(farthest, lod.z);
	return farthest;
}

// grass_chunk of a chunk of Size metres along a side; w: the blades lit as blades (gfx.grass.light, grass_plant.glsl)
glm::vec4 chunkShape(float const Size, int const Cells, int const Samples)
{
	return glm::vec4{Size, static_cast<float>(Cells), static_cast<float>(Samples), (Global.gfx_grass_light || Global.grassNatural) ? 1.f : 0.f};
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

int grass_field::Spikelets(int const Segments)
{
	if (Segments >= 3)
		return 30;
	return Segments == 2 ? 10 : 2;
}

int grass_field::SwardVertices(Layer const Kind, int const Segments)
{
	// the stem with its last vertex repeated and its spikelets as cards, as the panicle; the blade to its tip
	return Kind == Layer::stems ? 2 * (Segments + 1) + 1 + 6 * Spikelets(Segments) : 2 * Segments + 1;
}

bool grass_field::addSward(SwardSquare const &Square, SwardLayer const &Sward, prepare_pass const &Pass, bool const Hosts)
{
	auto const fill{std::min(1.f, glm::dot(Square.most, Sward.share))};
	if (fill <= 0.f || Sward.densest <= 0.f)
		return false;
	// as many as are drawn at the nearest place of the square, as natural_plant() leaves them out
	auto const t{std::clamp((Square.distance - m_frame.lod.y) / std::max(m_frame.lod.z - m_frame.lod.y, 1e-3f), 0.f, 1.f)};
	auto const share{std::min(1.f, Sward.whole / std::max(Square.distance, 0.01f)) * (1.f - t * t * (3.f - 2.f * t))};
	auto const full{Square.side * Square.side * Sward.densest * Pass.multiplier * fill};
	auto const count{std::min(max_plants, static_cast<int>(std::ceil(full * share)))};
	if (count <= 0)
		return false;
	auto const segments{swardSegments(Sward.layer, Square.distance)};
	tile_draw draw;
	draw.tile = glm::vec4{Square.place.x, Square.place.y, Square.side, std::max(1.f, full)};
	draw.part = glm::vec4{fill, static_cast<float>(static_cast<int>(Sward.layer) * layerStep + segments), Square.place.z, Square.place.w};
	draw.count = count;
	draw.segments = segments;
	draw.vertices = SwardVertices(Sward.layer, segments);
	draw.distance = Square.distance;
	draw.hosts = Hosts;
	m_tiledraws.push_back(draw);
	m_triangles += static_cast<std::size_t>(count) * static_cast<std::size_t>(std::max(0, draw.vertices - 2));
	return true;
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

void grass_field::chunk_draw::kindsInto(chunk_draw &Draw) const
{
	Draw.base = base;
	Draw.tip = tip;
	Draw.shape = shape;
	Draw.dry = dry;
	Draw.head = head;
	Draw.headshape = headshape;
	Draw.light = light;
	Draw.lods = lods;
	Draw.share = share;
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
	m_frame.lod = GrassFrameLod(Global.gfx_grass_distance, Global.gfx_grass_fadedistance);
	auto const reach{m_frame.lod.z};
	auto const multiplier{std::max(0.f, Global.gfx_grass_density)};

	auto const season{GrassSeason(simulation::Time.year_day())};
	m_frame.season = glm::vec4{season.x, season.y, season.z, Global.gfx_grass_shade ? 1.f : 0.f};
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

grass_field::chunk_draw &grass_field::begin_chunk(std::uint64_t const Id, chunk const &Chunk, prepare_pass const &Pass, float const Nearest)
{
	auto const camera{Chunk.to_chunk(Pass.camera)};
	chunk_draw draw;
	draw.id = Id;
	draw.offset = Chunk.placed ? Chunk.origin - Pass.camera : glm::dvec3{Chunk.corner.x - camera.x, -camera.y, Chunk.corner.y - camera.z};
	draw.placed = Chunk.placed;
	draw.turn = glm::mat4{glm::mat3{Chunk.frame}};
	draw.chunk = chunkShape(Chunk.size, Chunk.cells, Chunk.samples);
	draw.camera = glm::vec4{static_cast<float>(camera.x - Chunk.corner.x), static_cast<float>(camera.y), static_cast<float>(camera.z - Chunk.corner.y), 0.f};
	draw.first = m_tiledraws.size();
	draw.nearest = Nearest;
	return m_chunkdraws.emplace_back(draw);
}

void grass_field::prepare_chunk(std::uint64_t const Id, chunk const &Chunk, prepare_pass const &Pass, function_ref<bool(scene::bounding_area const &)> const Visible)
{
	// the kinds of the chunk, the share of the blades of each against its densest, and the plants and the distances of each
	chunk_kinds const kinds(m_kinds, Chunk.kinds, m_frame.lod, Global.grassWinter ? GrassDormancy(glm::vec3{m_frame.season}) : 0.f);
	std::array<SwardLayer, 2> sward;
	sward[0].whole = grassNaturalWhole;
	sward[1].layer = Layer::stems;
	sward[1].whole = grassNaturalWhole * 1.5f;
	for (glm::length_t i = 0; i < 4; ++i)
	{
		sward[0].densest = std::max(sward[0].densest, kinds.blades[i]);
		sward[1].densest = std::max(sward[1].densest, kinds.stems[i]);
		sward[0].share[i] = kinds.light[static_cast<std::size_t>(i)].z;
		sward[1].share[i] = kinds.light[static_cast<std::size_t>(i)].w;
	}
	if (kinds.densest <= 0.f && sward[0].densest <= 0.f)
		return;
	auto const tallest{kinds.tallest + blade_reach};
	auto const farthest{farthestKind(kinds, Pass.reach)};
	// the distances and the draws in the axes of the chunk
	auto const camera{Chunk.to_chunk(Pass.camera)};

	auto const tilesize{Chunk.size / tiles};
	bool set{false};
	std::array<bool, tiles * tiles> planted{};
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
		auto const count{bladeCount(plan, full)};
		if (count <= 0)
			continue;
		if (false == set)
		{
			set = true;
			kinds.into(begin_chunk(Id, Chunk, Pass, distance));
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
		planted[static_cast<std::size_t>(tile)] = true;
		++m_chunkdraws.back().count;
		m_chunkdraws.back().nearest = std::min(m_chunkdraws.back().nearest, distance);
		m_triangles += static_cast<std::size_t>(count) * static_cast<std::size_t>(std::max(0, plan.vertices - 2));
	}
	if (sward[0].densest > 0.f)
		prepareSward(ChunkSeen{Id, Chunk, camera, tallest, set, planted}, kinds.table(), sward, Pass, Visible);
}

void grass_field::prepareSward(ChunkSeen const &Seen, chunk_draw const &Table, std::array<SwardLayer, 2> const &Sward, prepare_pass const &Pass, function_ref<bool(scene::bounding_area const &)> const Visible)
{
	auto const &chunk{Seen.source};
	auto constexpr parts{tiles * swardParts}; // along a side of the chunk
	auto const side{chunk.size / parts};
	auto drawn{Seen.drawn};
	for (int square = 0; square < parts * parts; ++square)
	{
		auto const row{square / parts};
		auto const column{square % parts};
		auto const tile{static_cast<std::size_t>(row / swardParts) * tiles + static_cast<std::size_t>(column / swardParts)};
		auto const &ground{chunk.parts[tile]};
		glm::vec4 const most{ground.most[0], ground.most[1], ground.most[2], ground.most[3]};
		if (glm::dot(most, Sward[0].share + Sward[1].share) <= 0.f)
			continue;
		glm::dvec3 const low{chunk.corner.x + static_cast<float>(column) * side, ground.low, chunk.corner.y + static_cast<float>(row) * side};
		glm::dvec3 const high{low.x + side, ground.high + Seen.tallest, low.z + side};
		auto const distance{static_cast<float>(glm::length(glm::clamp(Seen.camera, low, high) - Seen.camera))};
		if (distance > Pass.reach || false == Visible(scene::bounding_area{chunk.to_world((low + high) * 0.5), static_cast<float>(glm::length(high - low) * 0.5)}))
			continue;
		if (false == drawn)
		{
			drawn = true;
			Table.kindsInto(begin_chunk(Seen.id, chunk, Pass, distance));
		}
		// the number of the square in the world, the seed of its plants
		auto const seedx{static_cast<float>(std::floor(chunk.corner.x / side + 0.5) + column)};
		auto const seedz{static_cast<float>(std::floor(chunk.corner.y / side + 0.5) + row)};
		SwardSquare const place{most, {static_cast<float>(column) * side, static_cast<float>(row) * side, seedx, seedz}, side, distance};
		auto &draw{m_chunkdraws.back()};
		auto hosts{false == Seen.planted[tile]};
		for (auto const &layer : Sward)
		{
			if (false == addSward(place, layer, Pass, hosts))
				continue;
			hosts = false;
			++draw.count;
		}
		draw.nearest = std::min(draw.nearest, distance);
	}
}

} // namespace gfx
