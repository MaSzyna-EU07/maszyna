/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "rendering/common/skyocclusionworker.h"

#include <glm/gtc/packing.hpp>

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>

#include "rendering/common/skyocclusiontexel.h"

namespace gfx
{

using namespace sky_occlusion_texel;

namespace
{

// the snow over the tracks: below the top of the rails between them and just outside them, rising from there along the slopes
// the ploughs leave, m from the axis and m of rise for a metre further; over the roads: a packed layer over the whole width
float const CAP_RAIL_BELOW{0.03f};
float const CAP_RAIL_SLOPE{0.6f};
float const CAP_ROAD_ABOVE{0.03f};
float const CAP_ROAD_SLOPE{0.8f};
// how high above the top the share of the sky above it is worked out (a surface on the ground isn't held back by the slope it's on).
// under a ceiling one share is worked out near it (BELOW_CEILING); the other share under it is worked out a metre
// above the ground around (the ground under a viaduct sees the sky on the sides much more than a point right under the deck), at
// most this far below the ceiling
float const ABOVE_TOP{1.f};
float const DEEP_BELOW_CEILING_MAX{30.f};
float const DEEP_BELOW_CEILING_UNKNOWN{6.f};

// the share of the sky of an elevation band, from the tangents of its ends: the share of the solid angle of the hemisphere, not
// weighed by the cosine (the ambient light lights the surfaces facing every way, the low sky lights the walls and the sides of what
// stands under a roof)
float sky_share(float const Tangent)
{
	if (Tangent <= 0.f)
		return 0.f;
	if (Tangent >= 1.0e6f)
		return 1.f;
	return Tangent / std::sqrt(1.f + Tangent * Tangent);
}

// which tiles the slots of the maps of the thread hold
struct held_tiles
{
	std::vector<glm::ivec2> tiles;
	std::vector<bool> raster;
};

// the top and the ceiling over the texels of a tile and Margin of them around it
struct height_window
{
	height_window(int const Texels, int const Margin) : margin{Margin}, span{Texels + 2 * Margin}, top(static_cast<std::size_t>(span) * span), ceiling(top.size()) {}
	std::size_t at(int const X, int const Z) const
	{
		return static_cast<std::size_t>(Z + margin) * span + (X + margin);
	}

	int margin;
	int span;
	std::vector<float> top;
	std::vector<float> ceiling;
};

// the window filled from the maps of the tops and the ceilings, nothing where they don't hold their tiles
void fill_window(height_window &Window, sky_occlusion_layout const &Layout, glm::ivec2 const &Tile, held_tiles const &Held, std::vector<float> const &Tops, std::vector<float> const &Ceilings)
{
	auto const px{Layout.tile_texels};
	auto const side{Layout.side()};
	for (int z = -Window.margin; z < px + Window.margin; ++z)
	{
		for (int x = -Window.margin; x < px + Window.margin; ++x)
		{
			glm::ivec2 const world{Tile.x * px + x, Tile.y * px + z};
			glm::ivec2 const worldtile{static_cast<int>(std::floor(static_cast<float>(world.x) / static_cast<float>(px))), static_cast<int>(std::floor(static_cast<float>(world.y) / static_cast<float>(px)))};
			auto const slot{Layout.slot_of(worldtile)};
			auto const index{Window.at(x, z)};
			auto const held{Held.raster[slot] && (Held.tiles[slot] == worldtile)};
			auto const map{static_cast<std::size_t>(wrap(world.y, side)) * side + wrap(world.x, side)};
			Window.top[index] = held ? Tops[map] : NONE_TOP;
			Window.ceiling[index] = held ? Ceilings[map] : NONE_CEILING;
		}
	}
}

// the least and the largest of the 3 x 3 values around an index of a square Span across
float least_around(std::vector<float> const &Values, std::size_t const Index, int const Span)
{
	auto lowest{std::numeric_limits<float>::max()};
	for (auto row{Index - Span - 1}; row <= Index + Span - 1; row += Span)
		lowest = std::min(lowest, std::min(Values[row], std::min(Values[row + 1], Values[row + 2])));
	return lowest;
}

float largest_around(std::vector<float> const &Values, std::size_t const Index, int const Span)
{
	auto highest{-std::numeric_limits<float>::max()};
	for (auto row{Index - Span - 1}; row <= Index + Span - 1; row += Span)
		highest = std::max(highest, std::max(Values[row], std::max(Values[row + 1], Values[row + 2])));
	return highest;
}

// the distances of Steps samples up to Reach, the closer to the texel the denser
std::vector<float> sample_distances(int const Steps, float const First, float const Reach)
{
	std::vector<float> distances(Steps);
	for (int k = 0; k < Steps; ++k)
	{
		auto const share{static_cast<float>(k + 1) / static_cast<float>(Steps)};
		distances[k] = First + (Reach - First) * share * share;
	}
	return distances;
}

// the search of the sky and of the key light from the texels of a tile, over the heights around it
class light_search
{
  public:
	light_search(sky_occlusion_layout const &Layout, height_window const &Window, glm::vec3 const &Keylight, bool const Sun);
	// the heights and the occlusion of a texel with a top
	void texel(int const X, int const Z, glm::vec4 &Heights, glm::vec4 &Value) const;

  private:
	std::size_t sample(int const X, int const Z, glm::vec2 const &Direction, float const Distance) const
	{
		return m_window.at(X + static_cast<int>(std::lround(Direction.x * Distance / m_texel)), Z + static_cast<int>(std::lround(Direction.y * Distance / m_texel)));
	}
	float sky(int const X, int const Z, float const Origin, float *Ground) const;
	float lit_above(int const X, int const Z, float const Top) const;
	float lit_below(int const X, int const Z, float const Ceiling) const;

	height_window const &m_window;
	float m_texel;
	// the directions and the distances of the samples; the first one past the texel itself
	std::vector<glm::vec2> m_directions;
	std::vector<float> m_distances;
	std::vector<float> m_sundistances;
	// the key light: its direction across the ground, and the rise of a ray towards it per metre across
	bool m_sun;
	bool m_keyup;
	bool m_overhead;
	glm::vec2 m_keydirection;
	float m_rise;
};

light_search::light_search(sky_occlusion_layout const &Layout, height_window const &Window, glm::vec3 const &Keylight, bool const Sun)
    : m_window{Window}, m_texel{Layout.texel()}, m_directions(Layout.azimuths), m_sun{Sun}, m_keyup{Keylight.y > 0.01f}
{
	for (int a = 0; a < Layout.azimuths; ++a)
	{
		auto const angle{(static_cast<float>(a) + 0.5f) * glm::two_pi<float>() / static_cast<float>(Layout.azimuths)};
		m_directions[a] = glm::vec2{std::cos(angle), std::sin(angle)};
	}
	auto const first{std::max(2.f, 1.5f * m_texel)};
	m_distances = sample_distances(Layout.steps, first, Layout.reach);
	m_sundistances = sample_distances(Layout.sun_steps, first, Layout.sun_reach);
	auto const across{std::sqrt(Keylight.x * Keylight.x + Keylight.z * Keylight.z)};
	m_overhead = across < 1e-4f;
	m_keydirection = m_overhead ? glm::vec2{1.f, 0.f} : glm::vec2{Keylight.x, Keylight.z} / std::max(across, 1e-4f);
	m_rise = m_overhead ? 1e6f : Keylight.y / across;
}

// the share of the sky seen from the height Origin over a texel, the search around it. a ceiling above the origin lets the sky
// through below its underside, what has none blocks it from the horizon up to its top. Ground, when given, gets the lowest top
// without a ceiling met below the origin (the ground around what stands over the texel), or keeps its value when there's none
float light_search::sky(int const X, int const Z, float const Origin, float *Ground) const
{
	float sum{0.f};
	for (auto const &direction : m_directions)
	{
		float low{0.f};
		float high{1.0e7f};
		for (auto const distance : m_distances)
		{
			auto const index{sample(X, Z, direction, distance)};
			auto const t{m_window.top[index]};
			if (auto const c{m_window.ceiling[index]}; has_ceiling(c) && (c > Origin + 0.05f))
				high = std::min(high, (c - Origin) / distance);
			else if (t > Origin)
				low = std::max(low, (t - Origin) / distance);
			else if ((Ground != nullptr) && has_top(t) && (false == has_ceiling(c)))
				*Ground = std::min(*Ground, t);
			if ((low >= high) && (Ground == nullptr))
				break;
		}
		sum += std::max(0.f, sky_share(high) - sky_share(low));
	}
	return sum / static_cast<float>(m_directions.size());
}

// the height above the top of a texel over which the rays towards the key light pass over all
float light_search::lit_above(int const X, int const Z, float const Top) const
{
	if (false == m_sun)
		return LIT_ABOVE_ALWAYS;
	if (false == m_keyup)
		return LIT_ABOVE_NEVER;
	if (m_overhead)
		return LIT_ABOVE_ALWAYS;
	auto const origin{Top + ABOVE_TOP};
	auto shadow{NONE_TOP};
	for (auto const distance : m_sundistances)
	{
		auto const index{sample(X, Z, m_keydirection, distance)};
		auto const drop{distance * m_rise};
		// under a ceiling the ray passes
		if (has_ceiling(m_window.ceiling[index]) && (origin + drop < m_window.ceiling[index]))
			continue;
		shadow = std::max(shadow, m_window.top[index] - drop);
	}
	return has_top(shadow) ? std::clamp(shadow - Top, LIT_ABOVE_ALWAYS, LIT_ABOVE_NEVER) : LIT_ABOVE_ALWAYS;
}

// the height below which the rays towards the key light pass under the ceilings, out to the open
float light_search::lit_below(int const X, int const Z, float const Ceiling) const
{
	if (false == m_sun)
		return LIT_BELOW_ALWAYS;
	if (false == m_keyup)
		return LIT_NEVER_BELOW;
	auto const under{Ceiling - BELOW_CEILING};
	auto limit{Ceiling};
	for (auto const distance : m_sundistances)
	{
		auto const index{sample(X, Z, m_keydirection, distance)};
		auto const drop{distance * m_rise};
		if (m_window.top[index] <= under + drop)
			return has_top(limit) ? limit : LIT_NEVER_BELOW;
		if ((false == has_ceiling(m_window.ceiling[index])) || (false == (under + drop < m_window.ceiling[index])))
			return LIT_NEVER_BELOW; // into the solid
		limit = std::min(limit, m_window.ceiling[index] - drop);
	}
	// the rays which don't come out within the reach stay in the tunnel
	return LIT_NEVER_BELOW;
}

void light_search::texel(int const X, int const Z, glm::vec4 &Heights, glm::vec4 &Value) const
{
	auto const index{m_window.at(X, Z)};
	auto const t0{m_window.top[index]};
	auto const c0{m_window.ceiling[index]};
	Heights.x = t0;
	Value.x = sky(X, Z, t0 + ABOVE_TOP, nullptr);
	// under a top with no ceiling is the inside of what is solid (a hill, a wall seen edge on): no sky, no key light
	Value.y = 0.f;
	Value.z = 0.f;
	Heights.z = (m_sun ? LIT_NEVER_BELOW : LIT_BELOW_ALWAYS);
	Value.w = lit_above(X, Z, t0);
	if (false == has_ceiling(c0))
		return;
	// under the ceiling: the share near it, and the one a metre above the ground around (the deeper the space under the
	// ceiling, the more of the sky its bottom sees on the sides), which the shading blends by the height of the point
	Heights.y = c0;
	auto const under{c0 - BELOW_CEILING};
	auto ground{std::numeric_limits<float>::max()};
	Value.y = sky(X, Z, under, &ground);
	auto const deep{ground < c0 ? std::clamp(ground + 1.f, c0 - DEEP_BELOW_CEILING_MAX, under) : c0 - DEEP_BELOW_CEILING_UNKNOWN};
	Heights.w = deep;
	Value.z = (deep < under - 0.25f) ? sky(X, Z, deep, nullptr) : Value.y;
	Heights.z = lit_below(X, Z, c0);
}

// the values of a texel by its weight in the mask of the tunnels: in the open away from them, fading into it at the edge
void fade_out(float const Weight, glm::vec4 &Heights, glm::vec4 &Value)
{
	if (Weight <= 0.f)
	{
		Heights = NEUTRAL_HEIGHTS;
		Value = NEUTRAL_OCCLUSION;
	}
	else if (Weight < 1.f)
	{
		Value.x = 1.f - (1.f - Value.x) * Weight;
		Value.y = 1.f - (1.f - Value.y) * Weight;
		Value.z = 1.f - (1.f - Value.z) * Weight;
		if (Weight < 0.5f)
		{
			Heights.z = LIT_BELOW_ALWAYS;
			Value.w = LIT_ABOVE_ALWAYS;
		}
	}
}

} // namespace

sky_occlusion_layout sky_occlusion_layout::of(int const Level)
{
	sky_occlusion_layout result;
	switch (Level)
	{
	case 1:
		// 256 texels of 1 m, the occlusion of the sky searched 32 m around
		result.tile = 32.f;
		result.tile_texels = 32;
		result.azimuths = 8;
		result.steps = 8;
		result.reach = 32.f;
		result.sun_steps = 12;
		result.sun_reach = 64.f;
		break;
	case 3:
		// 1024 texels of 0.5 m
		result.tile = 64.f;
		result.tile_texels = 128;
		result.azimuths = 16;
		result.steps = 12;
		result.reach = 64.f;
		result.sun_steps = 24;
		result.sun_reach = 128.f;
		break;
	default:
		// 512 texels of 1 m
		result.tile = 64.f;
		result.tile_texels = 64;
		result.azimuths = 12;
		result.steps = 10;
		result.reach = 48.f;
		result.sun_steps = 16;
		result.sun_reach = 128.f;
		break;
	}
	result.tiles = 8;
	return result;
}

int sky_occlusion_layout::slot_of(glm::ivec2 const &Tile) const
{
	return wrap(Tile.y, tiles) * tiles + wrap(Tile.x, tiles);
}

void sky_occlusion_worker::texel_maps::reset(std::size_t const Texels, float const Mask)
{
	rawtop.assign(Texels, NONE_TOP);
	rawceiling.assign(Texels, NONE_CEILING);
	top.assign(Texels, NONE_TOP);
	ceiling.assign(Texels, NONE_CEILING);
	cap.assign(Texels, NONE_CAP);
	refs.assign(Texels, track_ref{});
	refdistance.assign(Texels, std::numeric_limits<float>::max());
	mask.assign(Texels, Mask);
}

void sky_occlusion_worker::texel_maps::empty(std::size_t const First, int const Count, float const Mask)
{
	std::fill_n(rawtop.begin() + First, Count, NONE_TOP);
	std::fill_n(rawceiling.begin() + First, Count, NONE_CEILING);
	std::fill_n(top.begin() + First, Count, NONE_TOP);
	std::fill_n(ceiling.begin() + First, Count, NONE_CEILING);
	std::fill_n(cap.begin() + First, Count, NONE_CAP);
	std::fill_n(mask.begin() + First, Count, Mask);
}

sky_occlusion_worker::~sky_occlusion_worker()
{
	end_thread();
}

void sky_occlusion_worker::start(sky_occlusion_layout const &Layout, options const &Options)
{
	m_layout = Layout;
	m_side = Layout.side();
	m_options = Options;
	auto const texels{static_cast<std::size_t>(m_side) * m_side};
	m_maps.reset(texels, m_options.tunnels ? 0.f : 1.f);
	auto const count{static_cast<std::size_t>(Layout.tiles) * Layout.tiles};
	m_tiles.assign(count, glm::ivec2{std::numeric_limits<int>::min()});
	m_generations.assign(count, 0);
	m_raster.assign(count, false);
	m_dirty.assign(count, false);
	m_jobs.clear();
	m_results.clear();
	m_quit = false;
	m_keylight = glm::vec3{0.f, 1.f, 0.f};
	m_thread = std::jthread{[this]() { work(); }};
}

void sky_occlusion_worker::stop()
{
	end_thread();
	m_maps = {};
	m_jobs.clear();
	m_results.clear();
}

void sky_occlusion_worker::end_thread()
{
	if (false == m_thread.joinable())
		return;
	{
		std::scoped_lock lock{m_mutex};
		m_quit = true;
	}
	m_wake.notify_all();
	m_thread.join();
}

int sky_occlusion_worker::queued() const
{
	std::scoped_lock const lock{m_mutex};
	return static_cast<int>(m_jobs.size());
}

int sky_occlusion_worker::give(orders Orders)
{
	int pending{0};
	{
		std::scoped_lock const lock{m_mutex};
		for (std::size_t index = 0; index < Orders.tiles.size(); ++index)
		{
			auto const &[tile, generation]{Orders.tiles[index]};
			if ((m_tiles[index] == tile) && (m_generations[index] == generation))
				continue;
			m_tiles[index] = tile;
			m_generations[index] = generation;
			// the thread clears what it kept of the tile which left, before anything else
			m_raster[index] = false;
			m_dirty[index] = true;
		}
		for (auto &job : Orders.jobs)
			m_jobs.emplace_back(std::move(job));
		m_camera = Orders.camera;
		if (Orders.relight)
		{
			m_keylight = Orders.keylight;
			for (std::size_t index = 0; index < m_dirty.size(); ++index)
			{
				if (m_raster[index])
					m_dirty[index] = true;
			}
		}
		pending = static_cast<int>(m_jobs.size());
	}
	m_wake.notify_one();
	return pending;
}

std::deque<sky_occlusion_worker::tile_result> sky_occlusion_worker::take_results()
{
	std::scoped_lock const lock{m_mutex};
	return std::exchange(m_results, {});
}

sky_occlusion_worker::statistics sky_occlusion_worker::worked() const
{
	std::scoped_lock const lock{m_mutex};
	return m_worked;
}

bool sky_occlusion_worker::slot_valid(glm::ivec2 const &Tile) const
{
	auto const index{m_layout.slot_of(Tile)};
	return m_raster[index] && (m_tiles[index] == Tile);
}

bool sky_occlusion_worker::work_waits() const
{
	return m_quit || (false == m_jobs.empty()) || (std::ranges::find(m_dirty, true) != m_dirty.end());
}

void sky_occlusion_worker::work()
{
	std::unique_lock lock{m_mutex};
	while (false == m_quit)
	{
		m_wake.wait(lock, [this]() { return work_waits(); });
		if (m_quit)
			break;
		empty_left_tiles();
		if (false == m_jobs.empty())
			lay_out_job(lock);
		else
			work_out_nearest(lock);
	}
}

// the tiles which left: what was kept of them goes
void sky_occlusion_worker::empty_left_tiles()
{
	for (std::size_t index = 0; index < m_dirty.size(); ++index)
	{
		if ((false == m_dirty[index]) || m_raster[index])
			continue;
		m_dirty[index] = false;
		auto const px{m_layout.tile_texels};
		auto const x0{static_cast<int>(index % m_layout.tiles) * px};
		auto const z0{static_cast<int>(index / m_layout.tiles) * px};
		for (int z = 0; z < px; ++z)
		{
			m_maps.empty(static_cast<std::size_t>(z0 + z) * m_side + x0, px, m_options.tunnels ? 0.f : 1.f);
		}
	}
}

// the scenery of a tile
void sky_occlusion_worker::lay_out_job(std::unique_lock<std::mutex> &Lock)
{
	auto job{std::move(m_jobs.front())};
	m_jobs.pop_front();
	if (job.generation != m_generations[job.slot])
		return;
	Lock.unlock();
	auto const start{std::chrono::steady_clock::now()};
	rasterize(job);
	Lock.lock();
	if (job.generation != m_generations[job.slot])
		return;
	m_raster[job.slot] = true;
	// the opening of the tile and of the ones around it, which reach into it, and their occlusion worked out anew
	auto const tile{m_tiles[job.slot]};
	std::vector<int> around;
	for (int dz = -1; dz <= 1; ++dz)
	{
		for (int dx = -1; dx <= 1; ++dx)
		{
			auto const neighbour{tile + glm::ivec2{dx, dz}};
			if (slot_valid(neighbour))
				around.push_back(m_layout.slot_of(neighbour));
		}
	}
	Lock.unlock();
	for (auto const index : around)
		filter(index);
	Lock.lock();
	for (auto const index : around)
	{
		if (m_raster[index])
			m_dirty[index] = true;
	}
	m_worked.milliseconds += std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
}

int sky_occlusion_worker::nearest_dirty() const
{
	auto best{-1};
	auto bestdistance{std::numeric_limits<int>::max()};
	for (std::size_t index = 0; index < m_dirty.size(); ++index)
	{
		if (false == m_dirty[index])
			continue;
		auto const offset{m_tiles[index] - m_camera};
		auto const distance{offset.x * offset.x + offset.y * offset.y};
		if (distance < bestdistance)
		{
			bestdistance = distance;
			best = static_cast<int>(index);
		}
	}
	return best;
}

// the occlusion of the dirty tile nearest to the camera
void sky_occlusion_worker::work_out_nearest(std::unique_lock<std::mutex> &Lock)
{
	auto const best{nearest_dirty()};
	if (best < 0)
		return;
	m_dirty[best] = false;
	tile_result result;
	result.slot = best;
	result.generation = m_generations[best];
	Lock.unlock();
	auto const start{std::chrono::steady_clock::now()};
	occlude(best, result);
	auto const elapsed{std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count()};
	Lock.lock();
	m_worked.milliseconds += elapsed;
	++m_worked.tiles;
	if (result.generation == m_generations[best])
		m_results.emplace_back(std::move(result));
}

// the triangles laid out over the texels of the tile from above: the highest of them and the lowest of those facing down
void sky_occlusion_worker::rasterize(raster_job const &Job)
{
	clear_raster(Job);
	for (auto const &entry : Job.triangles)
		rasterize_triangle(Job.slot, entry);
	stamp_tracks(Job);
}

// the mask of the tunnels: by the distance of the middle of a texel from the nearest point along a track with the flag
float sky_occlusion_worker::tunnel_weight(raster_job const &Job, glm::vec2 const &Middle) const
{
	if (false == m_options.tunnels)
		return 1.f;
	auto nearest{TUNNEL_MASK_REACH * TUNNEL_MASK_REACH};
	for (auto const &point : Job.tunnels)
		nearest = std::min(nearest, glm::dot(point - Middle, point - Middle));
	return 1.f - smoothstep(TUNNEL_MASK_FULL, TUNNEL_MASK_REACH, std::sqrt(nearest));
}

void sky_occlusion_worker::clear_raster(raster_job const &Job)
{
	auto const px{m_layout.tile_texels};
	auto const texel{m_layout.texel()};
	auto const x0{(Job.slot % m_layout.tiles) * px};
	auto const z0{(Job.slot / m_layout.tiles) * px};
	for (int z = 0; z < px; ++z)
	{
		auto const row{static_cast<std::size_t>(z0 + z) * m_side + x0};
		std::fill_n(m_maps.rawtop.begin() + row, px, NONE_TOP);
		std::fill_n(m_maps.rawceiling.begin() + row, px, NONE_CEILING);
		for (int x = 0; x < px; ++x)
			m_maps.mask[row + x] = tunnel_weight(Job, {(static_cast<float>(x) + 0.5f) * texel, (static_cast<float>(z) + 0.5f) * texel});
	}
}

void sky_occlusion_worker::rasterize_triangle(int const Slot, triangle const &Triangle)
{
	auto const px{m_layout.tile_texels};
	auto const texel{m_layout.texel()};
	auto const x0{(Slot % m_layout.tiles) * px};
	auto const z0{(Slot / m_layout.tiles) * px};
	// texel space, the centres of the texels at whole numbers
	glm::vec2 const a{Triangle.a.x / texel - 0.5f, Triangle.a.z / texel - 0.5f};
	glm::vec2 const b{Triangle.b.x / texel - 0.5f, Triangle.b.z / texel - 0.5f};
	glm::vec2 const c{Triangle.c.x / texel - 0.5f, Triangle.c.z / texel - 0.5f};
	auto const area{(b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x)};
	if (std::abs(area) < 1e-6f)
		return; // seen edge on
	auto const minx{std::max(0, static_cast<int>(std::ceil(std::min(a.x, std::min(b.x, c.x)))))};
	auto const maxx{std::min(px - 1, static_cast<int>(std::floor(std::max(a.x, std::max(b.x, c.x)))))};
	auto const minz{std::max(0, static_cast<int>(std::ceil(std::min(a.y, std::min(b.y, c.y)))))};
	auto const maxz{std::min(px - 1, static_cast<int>(std::floor(std::max(a.y, std::max(b.y, c.y)))))};
	auto const inverse{1.f / area};
	auto const tolerance{-1e-4f};
	for (int z = minz; z <= maxz; ++z)
	{
		auto const row{static_cast<std::size_t>(z0 + z) * m_side + x0};
		for (int x = minx; x <= maxx; ++x)
		{
			glm::vec2 const p{static_cast<float>(x), static_cast<float>(z)};
			auto const w0{((b.x - p.x) * (c.y - p.y) - (b.y - p.y) * (c.x - p.x)) * inverse};
			auto const w1{((c.x - p.x) * (a.y - p.y) - (c.y - p.y) * (a.x - p.x)) * inverse};
			auto const w2{1.f - w0 - w1};
			if ((w0 < tolerance) || (w1 < tolerance) || (w2 < tolerance))
				continue;
			auto const height{w0 * Triangle.a.y + w1 * Triangle.b.y + w2 * Triangle.c.y};
			auto &top{m_maps.rawtop[row + x]};
			top = std::max(top, height);
			if (Triangle.down)
			{
				auto &ceiling{m_maps.rawceiling[row + x]};
				ceiling = std::min(ceiling, height);
			}
		}
	}
}

void sky_occlusion_worker::stamp_track(int const Slot, glm::vec4 const &Point, track_ref const *Ref)
{
	auto const px{m_layout.tile_texels};
	auto const texel{m_layout.texel()};
	auto const x0{(Slot % m_layout.tiles) * px};
	auto const z0{(Slot / m_layout.tiles) * px};
	auto const road{Point.w < 0.f};
	auto const flat{std::abs(Point.w)};
	auto const reach{flat + CAP_SLOPE_REACH};
	auto const slope{road ? CAP_ROAD_SLOPE : CAP_RAIL_SLOPE};
	auto const level{road ? Point.z + CAP_ROAD_ABOVE : Point.z - CAP_RAIL_BELOW};
	auto const minx{std::max(0, static_cast<int>(std::floor((Point.x - reach) / texel)))};
	auto const maxx{std::min(px - 1, static_cast<int>(std::floor((Point.x + reach) / texel)))};
	auto const minz{std::max(0, static_cast<int>(std::floor((Point.y - reach) / texel)))};
	auto const maxz{std::min(px - 1, static_cast<int>(std::floor((Point.y + reach) / texel)))};
	for (int z = minz; z <= maxz; ++z)
	{
		auto const row{static_cast<std::size_t>(z0 + z) * m_side + x0};
		for (int x = minx; x <= maxx; ++x)
		{
			glm::vec2 const middle{(static_cast<float>(x) + 0.5f) * texel, (static_cast<float>(z) + 0.5f) * texel};
			auto const distance{glm::length(middle - glm::vec2{Point.x, Point.y})};
			if (distance > reach)
				continue;
			auto &cap{m_maps.cap[row + x]};
			cap = std::min(cap, level + std::max(0.f, distance - flat) * slope);
			// between the rails and just outside them: the place on the track whose snow lies there
			if ((Ref != nullptr) && (Ref->track != nullptr) && ((distance <= flat) || Ref->sunk) && (distance < m_maps.refdistance[row + x]))
			{
				m_maps.refdistance[row + x] = distance;
				m_maps.refs[row + x] = *Ref;
				m_maps.refs[row + x].aside = distance > flat;
			}
		}
	}
}

void sky_occlusion_worker::stamp_tracks(raster_job const &Job)
{
	auto const px{m_layout.tile_texels};
	auto const x0{(Job.slot % m_layout.tiles) * px};
	auto const z0{(Job.slot / m_layout.tiles) * px};
	for (int z = 0; z < px; ++z)
	{
		auto const row{static_cast<std::size_t>(z0 + z) * m_side + x0};
		std::fill_n(m_maps.cap.begin() + row, px, NONE_CAP);
		std::fill_n(m_maps.refs.begin() + row, px, track_ref{});
		std::fill_n(m_maps.refdistance.begin() + row, px, std::numeric_limits<float>::max());
	}
	for (std::size_t p = 0; p < Job.tracks.size(); ++p)
	{
		stamp_track(Job.slot, Job.tracks[p], p < Job.trackrefs.size() ? &Job.trackrefs[p] : nullptr);
	}
}

// the opening of the top and of the ceiling of a tile: what is narrower than three texels (poles, masts, fences, beams) goes, the
// rest keeps its shape. the texels of the tiles around it are read where they hold their tiles, nothing elsewhere
void sky_occlusion_worker::filter(int const Slot)
{
	glm::ivec2 tile;
	held_tiles held;
	{
		std::scoped_lock const lock{m_mutex};
		tile = m_tiles[Slot];
		held = {m_tiles, m_raster};
	}
	auto const px{m_layout.tile_texels};
	height_window raw{px, 2};
	fill_window(raw, m_layout, tile, held, m_maps.rawtop, m_maps.rawceiling);
	// erosion then dilation of the top (the least of the largest), dilation then erosion of the ceiling
	height_window narrowed{px, 2};
	for (int z = -1; z < px + 1; ++z)
	{
		for (int x = -1; x < px + 1; ++x)
		{
			auto const index{raw.at(x, z)};
			narrowed.top[index] = least_around(raw.top, index, raw.span);
			narrowed.ceiling[index] = largest_around(raw.ceiling, index, raw.span);
		}
	}
	auto const x0{(Slot % m_layout.tiles) * px};
	auto const z0{(Slot / m_layout.tiles) * px};
	for (int z = 0; z < px; ++z)
	{
		for (int x = 0; x < px; ++x)
		{
			auto const index{narrowed.at(x, z)};
			auto const highest{largest_around(narrowed.top, index, narrowed.span)};
			auto const lowest{least_around(narrowed.ceiling, index, narrowed.span)};
			auto const map{static_cast<std::size_t>(z0 + z) * m_side + (x0 + x)};
			// the opening keeps what it keeps of the raster as it was (never higher), the ceiling under the top
			auto const opened{std::min(highest, m_maps.rawtop[map])};
			m_maps.top[map] = opened;
			m_maps.ceiling[map] = (has_top(opened) && has_ceiling(lowest)) ? std::min(std::max(lowest, m_maps.rawceiling[map]), opened) : NONE_CEILING;
		}
	}
}

// the occlusion of the texels of a tile, from the opened heights around it
void sky_occlusion_worker::occlude(int const Slot, tile_result &Result)
{
	glm::ivec2 tile;
	held_tiles held;
	glm::vec3 keylight;
	{
		std::scoped_lock const lock{m_mutex};
		tile = m_tiles[Slot];
		held = {m_tiles, m_raster};
		keylight = m_keylight;
	}
	auto const px{m_layout.tile_texels};
	// the heights around the tile, nothing where the tiles aren't known
	height_window window{px, static_cast<int>(std::ceil(std::max(m_layout.reach, m_layout.sun_reach) / m_layout.texel())) + 1};
	fill_window(window, m_layout, tile, held, m_maps.top, m_maps.ceiling);
	light_search const search{m_layout, window, keylight, m_options.sun};

	Result.heights.resize(static_cast<std::size_t>(px) * px * 4);
	Result.occlusion.resize(static_cast<std::size_t>(px) * px * 4);
	if (m_options.snowsurface)
	{
		Result.surface.resize(static_cast<std::size_t>(px) * px * 4);
		Result.trackrefs.resize(static_cast<std::size_t>(px) * px);
	}
	for (int z = 0; z < px; ++z)
	{
		for (int x = 0; x < px; ++x)
		{
			auto const t0{window.top[window.at(x, z)]};
			auto const source{static_cast<std::size_t>(wrap(tile.y * px + z, m_side)) * m_side + wrap(tile.x * px + x, m_side)};
			auto heights{NEUTRAL_HEIGHTS};
			auto value{NEUTRAL_OCCLUSION};
			// away from the tunnels (Global.gfx_skyvisibility_tunnels) the texel is in the open, fading into it at the edge of the mask
			auto const weight{m_maps.mask[source]};
			if (has_top(t0) && (weight > 0.f))
			{
				search.texel(x, z, heights, value);
				Result.occludes = true;
			}
			fade_out(weight, heights, value);
			auto const target{static_cast<std::size_t>(z) * px + x};
			for (int c = 0; c < 4; ++c)
			{
				Result.heights[target * 4 + c] = heights[c];
				Result.occlusion[target * 4 + c] = glm::packHalf1x16(value[c]);
			}
			if (m_options.snowsurface)
			{
				// the surface for the snow everywhere, the mask of the tunnels left out
				Result.surface[target * 4 + 0] = t0;
				Result.surface[target * 4 + 1] = window.ceiling[window.at(x, z)];
				Result.surface[target * 4 + 2] = m_maps.cap[source];
				Result.surface[target * 4 + 3] = NO_TRACK_SNOW;
				Result.trackrefs[target] = m_maps.refs[source];
			}
		}
	}
}

} // namespace gfx
