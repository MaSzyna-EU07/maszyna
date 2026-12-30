/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "rendering/common/skyocclusion.h"

#include <glm/gtc/packing.hpp>
#include <glm/gtc/type_ptr.hpp>

#include <bit>
#include <format>
#include <utility>

#include "model/AnimModel.h"
#include "model/Model3d.h"
#include "rendering/common/skyocclusiontexel.h"
#include "rendering/renderer.h"
#include "scene/scene.h"
#include "utilities/functionref.h"
#include "utilities/globalgraphics.h"
#include "utilities/Logs.h"
#include "utilities/utilities.h"
#include "utilities/Timer.h"
#include "vehicle/DynObj.h"
#include "world/Track.h"
#include "world/worldgeometry.h"
#include "world/trees/treepool.h"

namespace gfx
{

using namespace sky_occlusion_texel;

namespace
{

// m around a tile the tracks and the roads are looked for (gather_tracks()): the widest road cleared and its slopes
double const TRACK_REACH{static_cast<double>(CAP_SLOPE_REACH) + 8.0};
// the time a frame gives the gather of a tile coming into the square (sky_occlusion::gather_slice()), and the triangles of a shape
// gathered between two looks at the clock
constexpr std::chrono::microseconds GATHER_SLICE{1000};
// of a tile the shading shows with nothing in it yet
constexpr std::chrono::microseconds GATHER_SLICE_AWAITED{4000};
// the tiles come in cleared in a frame, beside those the shading shows
constexpr int STALE_CLEARED{2};
constexpr std::size_t GATHER_CHECK_EVERY{2048};
// m between the points along the tracks laid into the caps
double const CAP_STEP{0.5};
// a fragment this far below the top of its texel is under it, fully this much further. as in light_common.glsl, sky_occlusion()
float const COVER_START{0.75f};
float const COVER_SPAN{1.f};
// half the height over which the key light comes in at the edge of a shadow, metres. as in light_common.glsl
float const SUN_SOFTNESS{0.6f};
// a key light moving more than this (the cosine of the angle) has the occlusion of the key light worked out anew
double const KEYLIGHT_MOVED{0.99999}; // ~0.26 degree
// the tracks with the tunnel flag are followed in steps of at most the third of the distance the occlusion fades out over, metres
double const TUNNEL_MASK_STEP{2.0};
// on a curved body the anchor of the map space moves to the camera when the camera goes this far from it, metres. the maps are seen
// from above along the vertical of the body at the anchor, which differs from the one at the camera by 1.6 mrad at most then
double const ANCHOR_REACH{10000.0};

sky_occlusion *g_current{nullptr};

double wrap(double const Value, double const Size)
{
	return Value - std::floor(Value / Size) * Size;
}

std::uint64_t hash_mix(std::uint64_t Hash, std::uint64_t const Value)
{
	Hash ^= Value + 0x9e3779b97f4a7c15ULL + (Hash << 6) + (Hash >> 2);
	return Hash;
}

std::uint64_t hash_mix_double(std::uint64_t Hash, double const Value)
{
	return hash_mix(Hash, std::bit_cast<std::uint64_t>(Value));
}

// the occlusion of a point at Height, over a texel of the given heights (the top, the ceiling, the limit of the key light under the
// ceiling, the height of the deep share under it) and occlusion values (the share above the top, under the ceiling near it and deep,
// the limit of the key light above the top): the share of the sky and of the key light. the same as sky_occlusion.glsl
glm::vec2 texel_occlusion(glm::vec4 const &Heights, glm::vec4 const &Occlusion, float const Height)
{
	auto const top{Heights.x};
	auto const ceiling{Heights.y};
	// under the scenery only where a ceiling is over the point; under the top with nothing over it it's taken as at the top
	auto const roofed{has_ceiling(ceiling) ? std::clamp(ceiling - Height + 1.f, 0.f, 1.f) : 0.f};
	auto const cover{std::clamp((top - Height - COVER_START) / COVER_SPAN, 0.f, 1.f) * roofed};
	auto under{0.f};
	if (has_ceiling(ceiling))
	{
		auto const nearheight{ceiling - BELOW_CEILING};
		auto const t{std::clamp((Height - Heights.w) / std::max(nearheight - Heights.w, 1e-3f), 0.f, 1.f)};
		under = Occlusion.z + (Occlusion.y - Occlusion.z) * t;
	}
	auto const sky{Occlusion.x + (under - Occlusion.x) * cover};
	auto const suntop{smoothstep(-SUN_SOFTNESS, SUN_SOFTNESS, std::max(Height, top - COVER_START) - (top + Occlusion.w))};
	auto const sununder{smoothstep(-SUN_SOFTNESS, SUN_SOFTNESS, Heights.z - Height)};
	return {sky, suntop + (sununder - suntop) * cover};
}

// the geometry of a section made (and its binary terrain loaded) as the walk of the scene makes it when the section is drawn first,
// so what is gathered and signed is the scenery as it's drawn; the shapes which stream (world.streaming) are made at once if they
// aren't yet. the radii of the shapes are worked out before, from their vertices, which go to the geometry bank (a radius asked for
// after that would be 0)
void ready_section(scene::basic_section *Section)
{
	if (false == Section->m_geometrycreated)
	{
		for (auto &shape : Section->m_shapes)
			shape.radius();
		for (auto &cell : Section->m_cells)
		{
			for (auto &shape : cell.m_shapesopaque)
				shape.radius();
		}
	}
	Section->create_geometry();
	Section->MakeShapesNow();
}

// the reach of a shape for the tests against a tile: none known (0, the radius worked out too late) means the shape is tested
// triangle by triangle
double shape_reach(scene::shape_node &Shape)
{
	auto const radius{static_cast<double>(Shape.radius())};
	return (radius > 0.0 ? radius : std::numeric_limits<double>::max());
}

// a point of the world in the map of the sky occlusion, or the other way round (sky_occlusion::to_map(), from_map()): the identity
// on the plane, the local axes at the camera on a curved body
using map_conversion = function_ref<glm::dvec3(glm::dvec3 const &)>;

// the tracks of the cell not in Paths yet added to it
void add_paths(scene::basic_cell const &Cell, std::vector<TTrack const *> &Paths)
{
	for (auto const *path : Cell.m_paths)
	{
		if ((path != nullptr) && (path->CurrentSegment() != nullptr) && (std::ranges::find(Paths, path) == Paths.end()))
			Paths.push_back(path);
	}
}

// the tracks of the cells over a square of Tilesize at Corner and Reach around it, each once; Corner in the map
std::vector<TTrack const *> paths_near(scene::basic_region *Region, glm::dvec2 const &Corner, double const Tilesize, double const Reach, map_conversion const ToMap, map_conversion const FromMap)
{
	glm::dvec2 const low{Corner - glm::dvec2{Reach}};
	glm::dvec2 const high{Corner + glm::dvec2{Tilesize + Reach}};
	glm::dvec3 const center{Corner.x + 0.5 * Tilesize, 0.0, Corner.y + 0.5 * Tilesize};
	std::vector<TTrack const *> paths;
	auto const &found{Region->sections(FromMap(center), static_cast<float>(Tilesize * 0.75 + Reach))};
	std::vector<scene::basic_section *> const sections{found.begin(), found.end()};
	for (auto const *section : sections)
	{
		for (auto const &cell : section->m_cells)
		{
			auto const &area{cell.area()};
			auto const centre{ToMap(area.center)};
			if (auto const radius{static_cast<double>(area.radius)}; (centre.x + radius < low.x) || (centre.x - radius > high.x) || (centre.z + radius < low.y) || (centre.z - radius > high.y))
				continue;
			add_paths(cell, paths);
		}
	}
	return paths;
}

// the part of the signature of a tile made of the tracks and the roads the snow on them is worked out of (gather_tracks()): each
// with its ends and its length, so one the editor removes, lays or moves changes it, and the tile is gathered again without the
// track it no longer has
std::uint64_t tracks_signature(scene::basic_region *Region, glm::dvec2 const &Corner, double const Tilesize, map_conversion const ToMap, map_conversion const FromMap)
{
	std::uint64_t hash{0x7a5cu};
	for (auto const *path : paths_near(Region, Corner, Tilesize, TRACK_REACH, ToMap, FromMap))
	{
		if ((path->iCategoryFlag & 3) == 0)
			continue;
		hash = hash_mix(hash, static_cast<std::uint64_t>(reinterpret_cast<std::uintptr_t>(path)));
		for (auto const &point : path->endpoints())
		{
			hash = hash_mix_double(hash, point.x);
			hash = hash_mix_double(hash, point.y);
			hash = hash_mix_double(hash, point.z);
		}
		hash = hash_mix_double(hash, path->CurrentSegment()->GetLength());
	}
	return hash;
}

// the points every Step m along a path within the square of Tilesize at Corner and Reach around it, in the map, x and z relative to
// the corner
void along_path(TTrack const &Path, double const Step, glm::dvec2 const &Corner, double const Tilesize, double const Reach, map_conversion const ToMap, function_ref<void(glm::dvec3 const &, double)> const Point)
{
	glm::dvec2 const low{Corner - glm::dvec2{Reach}};
	glm::dvec2 const high{Corner + glm::dvec2{Tilesize + Reach}};
	auto const &segment{*Path.CurrentSegment()};
	auto const steps{std::max(1, static_cast<int>(std::ceil(segment.GetLength() / Step)))};
	for (int step = 0; step <= steps; ++step)
	{
		auto const point{ToMap(segment.FastGetPoint(static_cast<double>(step) / steps))};
		if ((point.x < low.x) || (point.x > high.x) || (point.z < low.y) || (point.z > high.y))
			continue;
		Point(glm::dvec3{point.x - Corner.x, point.y, point.z - Corner.y}, segment.GetLength() * static_cast<double>(step) / steps);
	}
}

// whether the submodel is of the level of detail drawn at the distance (the nearest for most models), as it stands without its animations
bool drawn_at(TSubModel const &Submodel, float const SquareDistance)
{
	return (0 != Submodel.iVisible) && (false == (Submodel.fSquareMinDist > SquareDistance)) && (false == ((SquareDistance > 0.f) && (Submodel.fSquareMaxDist <= SquareDistance)));
}

// the sub-models under the given one which are geometry of the model. the children of a text display are its whole
// character set, not the characters it shows, and are left out
TSubModel *geometry_children(TSubModel const *Submodel)
{
	return (Submodel->eType == TP_TEXT ? nullptr : Submodel->Child);
}

} // namespace

sky_occlusion::~sky_occlusion()
{
	// the backend lets go of its textures itself, it's gone already
	if (g_current == this)
		g_current = nullptr;
}

sky_occlusion const *sky_occlusion::current()
{
	return (g_current != nullptr && g_current->active() ? g_current : nullptr);
}

void sky_occlusion::start(int const Level)
{
	// a gather under way was for the maps of before
	m_cursor = gather_cursor{};
	m_layout = layout_of(Level);
	m_snowsurface = ((Global.gfx_snow > 0) && draws_snow());
	auto const side{m_layout.side()};
	if (false == gpu_allocate(side))
	{
		ErrorLog("sky occlusion: the maps can't be made, no occlusion of the sky");
		gpu_release();
		Global.gfx_skyvisibility = 0;
		m_level = 0;
		m_side = 0;
		return;
	}
	m_side = side;
	m_level = Level;
	m_sun = Global.gfx_skyvisibility_sun;
	m_tunnels = Global.gfx_skyvisibility_tunnels;
	auto const count{static_cast<std::size_t>(m_layout.tiles * m_layout.tiles)};
	m_slots.assign(count, slot{});
	auto const texels{static_cast<std::size_t>(side) * side};
	m_heights.assign(texels, NEUTRAL_HEIGHTS);
	m_occlusion.assign(texels, NEUTRAL_OCCLUSION);
	auto const tiletexels{static_cast<std::size_t>(m_layout.tile_texels) * m_layout.tile_texels};
	m_neutralheights.assign(tiletexels, NEUTRAL_HEIGHTS);
	m_neutralocclusion.resize(tiletexels * 4);
	for (std::size_t i = 0; i < tiletexels; ++i)
	{
		for (int c = 0; c < 4; ++c)
			m_neutralocclusion[i * 4 + c] = glm::packHalf1x16(NEUTRAL_OCCLUSION[c]);
	}
	m_neutralsurface.resize(tiletexels * 4);
	for (std::size_t i = 0; i < tiletexels; ++i)
	{
		m_neutralsurface[i * 4 + 0] = NONE_TOP;
		m_neutralsurface[i * 4 + 1] = NONE_CEILING;
		m_neutralsurface[i * 4 + 2] = NONE_CAP;
		m_neutralsurface[i * 4 + 3] = NO_TRACK_SNOW;
	}
	for (int index = 0; index < static_cast<int>(count); ++index)
	{
		auto const x{(index % m_layout.tiles) * m_layout.tile_texels};
		auto const y{(index / m_layout.tiles) * m_layout.tile_texels};
		gpu_upload(x, y, m_layout.tile_texels, glm::value_ptr(m_neutralheights.front()), m_neutralocclusion.data());
		gpu_upload_surface(x, y, m_layout.tile_texels, m_neutralsurface.data());
	}
	m_surfaces.assign(count * tiletexels * 4, 0.f);
	for (std::size_t slot = 0; slot < count; ++slot)
		std::ranges::copy(m_neutralsurface, m_surfaces.begin() + slot * tiletexels * 4);
	m_trackrefs.assign(count * tiletexels, track_ref{});
	m_tracktexels.assign(count, {});
	m_keylight = glm::vec3{0.f, 1.f, 0.f};
	m_checkslot = 0;
	m_worker.start(m_layout, {.sun = m_sun, .tunnels = m_tunnels, .snowsurface = m_snowsurface});
	g_current = this;
	WriteLog(std::format("sky occlusion: {}x{} texels of {} m, tiles of {} m", side, side, to_string(m_layout.texel(), 2), to_string(m_layout.tile, 0)));
}

void sky_occlusion::stop()
{
	m_worker.stop();
	if (m_side > 0)
		gpu_release();
	m_side = 0;
	m_level = 0;
	m_slots.clear();
	m_heights.clear();
	m_occlusion.clear();
	if (g_current == this)
		g_current = nullptr;
}

void sky_occlusion::clear()
{
	// the cells go with the scenery
	m_cellsignatures.clear();
	// once, until a scenery is there again
	if ((m_side <= 0) || (m_region == nullptr))
		return;
	auto const level{m_level};
	stop();
	start(level);
	m_region = nullptr;
}

bool sky_occlusion::anchor_moved(glm::dvec3 const &Camera) const
{
	auto const curved{world_geometry::current_body().curved()};
	if (curved != m_curved)
		return true;
	return curved && (glm::length(Camera - m_anchor) > ANCHOR_REACH);
}

void sky_occlusion::set_anchor(glm::dvec3 const &Camera)
{
	auto const &body{world_geometry::current_body()};
	m_curved = body.curved();
	m_anchor = (m_curved ? Camera : glm::dvec3{0.0});
	m_frame = (m_curved ? world_geometry::local_frame(body, Camera) : glm::dmat3{1.0});
}

glm::dvec3 sky_occlusion::to_map(glm::dvec3 const &World) const
{
	if (false == m_curved)
		return World;
	return m_frame * (World - m_anchor);
}

glm::dvec3 sky_occlusion::to_map_direction(glm::dvec3 const &World) const
{
	if (false == m_curved)
		return World;
	return m_frame * World;
}

glm::dvec3 sky_occlusion::from_map(glm::dvec3 const &Map) const
{
	if (false == m_curved)
		return Map;
	return glm::transpose(m_frame) * Map + m_anchor;
}

glm::dmat4 sky_occlusion::map_transform() const
{
	if (false == m_curved)
		return glm::dmat4{1.0};
	glm::dmat4 transform{m_frame};
	transform[3] = glm::dvec4{-(m_frame * m_anchor), 1.0};
	return transform;
}

void sky_occlusion::neutral(int const Slot)
{
	m_slots[Slot].occludes = false;
	m_slots[Slot].stale = false;
	auto const px{m_layout.tile_texels};
	auto const x0{(Slot % m_layout.tiles) * px};
	auto const z0{(Slot / m_layout.tiles) * px};
	for (int z = 0; z < px; ++z)
	{
		auto const row{static_cast<std::size_t>(z0 + z) * m_side + x0};
		std::fill_n(m_heights.begin() + row, px, NEUTRAL_HEIGHTS);
		std::fill_n(m_occlusion.begin() + row, px, NEUTRAL_OCCLUSION);
	}
	gpu_upload(x0, z0, px, glm::value_ptr(m_neutralheights.front()), m_neutralocclusion.data());
	gpu_upload_surface(x0, z0, px, m_neutralsurface.data());
	if (auto const tiletexels{static_cast<std::size_t>(px) * px}; m_surfaces.size() >= (static_cast<std::size_t>(Slot) + 1) * tiletexels * 4)
	{
		std::ranges::copy(m_neutralsurface, m_surfaces.begin() + static_cast<std::size_t>(Slot) * tiletexels * 4);
		std::fill_n(m_trackrefs.begin() + static_cast<std::size_t>(Slot) * tiletexels, tiletexels, track_ref{});
		m_tracktexels[Slot].clear();
	}
	++m_uploaded;
}

void sky_occlusion::apply(tile_result &Result)
{
	auto &target{m_slots[Result.slot]};
	if (target.generation != Result.generation)
		return;
	if (target.stale)
		neutral(Result.slot);
	target.state = slot_state::ready;
	target.occludes = Result.occludes;
	auto const px{m_layout.tile_texels};
	auto const x0{(Result.slot % m_layout.tiles) * px};
	auto const z0{(Result.slot / m_layout.tiles) * px};
	for (int z = 0; z < px; ++z)
	{
		auto const row{static_cast<std::size_t>(z0 + z) * m_side + x0};
		for (int x = 0; x < px; ++x)
		{
			auto const source{static_cast<std::size_t>(z) * px + x};
			m_heights[row + x] = glm::vec4{Result.heights[source * 4 + 0], Result.heights[source * 4 + 1], Result.heights[source * 4 + 2], Result.heights[source * 4 + 3]};
			m_occlusion[row + x] = glm::vec4{glm::unpackHalf1x16(Result.occlusion[source * 4 + 0]), glm::unpackHalf1x16(Result.occlusion[source * 4 + 1]),
			                                 glm::unpackHalf1x16(Result.occlusion[source * 4 + 2]), glm::unpackHalf1x16(Result.occlusion[source * 4 + 3])};
		}
	}
	gpu_upload(x0, z0, px, Result.heights.data(), Result.occlusion.data());
	if (false == Result.surface.empty())
		apply_surface(Result, x0, z0);
	++m_uploaded;
}

void sky_occlusion::apply_surface(tile_result &Result, int const X, int const Z)
{
	auto const px{m_layout.tile_texels};
	auto const tiletexels{static_cast<std::size_t>(px) * px};
	// the thread doesn't know the snow on the tracks: without it here the tracks would be cleared until the next pass of
	// update_track_snow(), up to a second, each time the tile is worked out again
	auto const snowtexels{(track_snow_shown() && (Result.trackrefs.size() == tiletexels)) ? tiletexels : std::size_t{0}};
	for (std::size_t texel = 0; texel < snowtexels; ++texel)
	{
		if (auto const &ref{Result.trackrefs[texel]}; (ref.track != nullptr) && (false == ref.track->m_editorremoved))
			Result.surface[texel * 4 + 3] = static_cast<float>(ref.track->snow_drawn(ref.distance));
	}
	gpu_upload_surface(X, Z, px, Result.surface.data());
	// kept for the snow on the tracks written into it as it changes
	std::ranges::copy(Result.surface, m_surfaces.begin() + static_cast<std::size_t>(Result.slot) * tiletexels * 4);
	if (Result.trackrefs.size() != tiletexels)
		return;
	std::ranges::copy(Result.trackrefs, m_trackrefs.begin() + static_cast<std::size_t>(Result.slot) * tiletexels);
	auto &texels{m_tracktexels[Result.slot]};
	texels.clear();
	for (std::uint32_t texel = 0; texel < tiletexels; ++texel)
	{
		if (Result.trackrefs[texel].track != nullptr)
			texels.push_back(texel);
	}
}

// whether the snow is drawn over the tracks as deep as it lies on them. the editor moves and removes the tracks; there it's kept
// down as before
bool sky_occlusion::track_snow_shown() const
{
	return m_snowsurface && Global.physics_snow && (false == EditorModeFlag);
}

namespace
{

// s between two readings of the snow on the tracks while the vehicles clear it: a texel of a metre at 72 km/h
double constexpr TRACK_SNOW_DRIVEN{0.05};

} // namespace

void sky_occlusion::update_track_snow()
{
	if ((false == track_snow_shown()) || m_surfaces.empty())
		return;
	// all of the tracks as the snow comes, every second; those the wheels clear at once
	auto const now{Timer::GetTime()};
	auto const drives{TTrack::snow_drives()};
	auto const all{now - m_tracksnowtime >= 1.0};
	if ((false == all) && ((drives == m_tracksnowdrives) || (now - m_tracksnowdriven < TRACK_SNOW_DRIVEN)))
		return;
	auto const since{std::exchange(m_tracksnowdrives, drives)};
	m_tracksnowdriven = now;
	if (all)
		m_tracksnowtime = now;
	auto const px{m_layout.tile_texels};
	auto const tiletexels{static_cast<std::size_t>(px) * px};
	for (std::size_t slot = 0; slot < m_slots.size(); ++slot)
	{
		if (m_slots[slot].state != slot_state::ready)
			continue;
		auto changed{false};
		auto *surface{m_surfaces.data() + slot * tiletexels * 4};
		auto *refs{m_trackrefs.data() + slot * tiletexels};
		for (std::size_t const texel : m_tracktexels[slot])
		{
			auto &ref{refs[texel]};
			if ((ref.track == nullptr) || ((false == all) && (false == ref.track->snow_driven_since(since))))
				continue;
			// a track the editor removed (it keeps the object, out of the scene): the snow kept down as before over it, until the
			// changed signature of the tile has it gathered again without the track
			if (ref.track->m_editorremoved)
			{
				ref = track_ref{};
				surface[texel * 4 + 3] = NO_TRACK_SNOW;
				changed = true;
				continue;
			}
			// the snow lying on the track there, as the trains go through it (5 mm steps)
			auto const snow{static_cast<float>(ref.track->snow_drawn(ref.distance))};
			if (std::abs(snow - surface[texel * 4 + 3]) < 0.005f)
				continue;
			surface[texel * 4 + 3] = snow;
			changed = true;
		}
		if (changed)
		{
			auto const index{static_cast<int>(slot)};
			gpu_upload_surface((index % m_layout.tiles) * px, (index / m_layout.tiles) * px, px, surface);
			++m_uploaded;
		}
	}
}

bool sky_occlusion::settings_changed(int const Level) const
{
	if (Level != m_level)
		return true;
	return (m_side > 0) && ((m_sun != Global.gfx_skyvisibility_sun) || (m_tunnels != Global.gfx_skyvisibility_tunnels) || (m_snowsurface != ((Global.gfx_snow > 0) && draws_snow())));
}

bool sky_occlusion::prepare(scene::basic_region const *Region, glm::dvec3 const &Camera)
{
	if (auto const level{std::clamp(Global.gfx_skyvisibility, 0, 3)}; settings_changed(level))
	{
		stop();
		if (level > 0)
			start(level);
	}
	if ((m_side <= 0) || (Region == nullptr))
		return false;
	if ((Region != m_region) || anchor_moved(Camera))
	{
		// the same scenery and the camera hasn't jumped: the square isn't held up for, the frame isn't either
		m_reanchored = (Region == m_region) && (glm::length(to_map(Camera) - m_camera) < static_cast<double>(m_layout.tile) * m_layout.tiles / 2);
		clear();
		m_region = Region;
		set_anchor(Camera);
	}
	return m_side > 0;
}

void sky_occlusion::take_results()
{
	auto results{m_worker.take_results()};
	for (auto &result : results)
	{
		apply(result);
	}
}

int sky_occlusion::move_square()
{
	auto const tiles{m_layout.tiles};
	// the tiles of the square around the camera: the slot of each holds the one of the tiles of the square it falls on
	glm::ivec2 const first{m_cameratile.x - tiles / 2, m_cameratile.y - tiles / 2};
	int reassigned{0};
	for (int index = 0; index < tiles * tiles; ++index)
	{
		glm::ivec2 const wanted{first.x + wrap((index % tiles) - first.x, tiles), first.y + wrap((index / tiles) - first.y, tiles)};
		auto &target{m_slots[index]};
		if (target.tile == wanted)
			continue;
		target.tile = wanted;
		++target.generation;
		target.state = slot_state::empty;
		target.regather = false;
		target.signature = 0;
		target.occludes = false;
		target.stale = true;
		++reassigned;
	}
	return reassigned;
}

// the maps of the tiles which left the square cleared for the ones come in: at once where the shading shows them, the others a few in
// a frame. a row of them comes in where the maps are faded out already, and clearing the whole of it held the frame up by some 20 ms
void sky_occlusion::clear_stale()
{
	auto rest{STALE_CLEARED};
	for (int index = 0; index < static_cast<int>(m_slots.size()); ++index)
	{
		auto const &candidate{m_slots[index]};
		if (false == candidate.stale)
			continue;
		if (tile_shaded(candidate.tile))
			neutral(index);
		else if (rest > 0)
		{
			neutral(index);
			--rest;
		}
	}
}

bool sky_occlusion::follow_keylight(glm::vec3 const &Keylight)
{
	glm::vec3 const maplight{to_map_direction(glm::dvec3{Keylight})};
	auto keylight{glm::length(maplight) > 0.f ? glm::normalize(maplight) : glm::vec3{0.f, 1.f, 0.f}};
	auto const keylightmoved{glm::dot(glm::dvec3{keylight}, glm::dvec3{m_keylight}) < KEYLIGHT_MOVED};
	if (keylightmoved)
		m_keylight = keylight;
	return keylightmoved;
}

std::vector<std::pair<int, int>> sky_occlusion::wanted_slots(int &Empty) const
{
	std::vector<std::pair<int, int>> wanted;
	Empty = 0;
	for (int index = 0; index < m_layout.tiles * m_layout.tiles; ++index)
	{
		auto const &candidate{m_slots[index]};
		if (candidate.state == slot_state::empty)
			++Empty;
		if ((candidate.state == slot_state::empty) || candidate.regather)
		{
			auto const offset{candidate.tile - m_cameratile};
			wanted.emplace_back(offset.x * offset.x + offset.y * offset.y, index);
		}
	}
	std::ranges::sort(wanted);
	return wanted;
}

// the tiles which came in or whose scenery changed, the nearest first, one in a frame so the frame isn't held up; all at once when
// most of the square came in with the frame (the start, a jump of the camera), so the thread lays them all out before it works out
// the occlusion (which reads the tiles around) and does it once for each. a camera flying faster than the gathers keep up with leaves
// the square mostly empty too, and so do the maps laid out anew about a camera flying on past the reach of their anchor on a curved
// body, but gathering it all at once there holds up a frame every second or so, or every 10 km
void sky_occlusion::gather_wanted(scene::basic_region *Region, std::vector<raster_job> &Jobs, bool const Jumped)
{
	auto const count{m_layout.tiles * m_layout.tiles};
	auto empty{0};
	auto const wanted{wanted_slots(empty)};
	auto const queued{m_worker.queued()};
	auto const bulk{Jumped && (empty > count / 2)};
	if ((false == bulk) && (false == EditorModeFlag))
	{
		gather_slice(Region, wanted, queued, Jobs);
		return;
	}
	// all of them at once, or the one of the frame whole: the editor moves and removes what the gathers read
	m_cursor.active = false;
	auto const budget{bulk ? count : 1};
	for (auto const &[distance, slotindex] : wanted)
	{
		if ((static_cast<int>(Jobs.size()) >= budget) || ((false == bulk) && (queued + static_cast<int>(Jobs.size()) >= 8)))
			break;
		auto const gatherstart{std::chrono::steady_clock::now()};
		begin_gather(Region, slotindex);
		step_gather(std::chrono::steady_clock::time_point::max());
		m_cursor.milliseconds = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - gatherstart).count();
		end_gather(Region, Jobs);
	}
}

// the scenery of a tile worked out already, checked for changes a little at a time (the editor, the streamed terrain, the
// models shown and hidden by the events)
void sky_occlusion::check_signatures(scene::basic_region *Region)
{
	if (m_slots.empty())
		return;
	for (int check = 0; check < 2; ++check)
	{
		m_checkslot = (m_checkslot + 1) % m_slots.size();
		auto &target{m_slots[m_checkslot]};
		if ((target.state == slot_state::ready) && (false == target.regather) && (signature(Region, target.tile) != target.signature))
			target.regather = true;
	}
}

void sky_occlusion::give_work(std::vector<raster_job> Jobs, bool const Reassigned, bool const Keylightmoved)
{
	sky_occlusion_worker::orders orders{.jobs = std::move(Jobs), .camera = m_cameratile, .keylight = m_keylight, .relight = Keylightmoved};
	if (Reassigned)
	{
		orders.tiles.reserve(m_slots.size());
		for (auto const &entry : m_slots)
			orders.tiles.push_back({entry.tile, entry.generation});
	}
	m_pending = m_worker.give(std::move(orders));
}

void sky_occlusion::update(scene::basic_region *Region, glm::dvec3 const &Camera, glm::vec3 const &Keylight)
{
	if (false == prepare(Region, Camera))
		return;
	take_results();
	update_track_snow();

	auto const tilesize{static_cast<double>(m_layout.tile)};
	m_camera = to_map(Camera);
	m_cameratile = glm::ivec2{static_cast<int>(std::floor(m_camera.x / tilesize)), static_cast<int>(std::floor(m_camera.z / tilesize))};
	auto const moved{move_square()};
	clear_stale();
	auto const reassigned{moved > 0};
	auto const keylightmoved{follow_keylight(Keylight)};
	auto const reanchored{std::exchange(m_reanchored, false)};
	std::vector<raster_job> jobs;
	gather_wanted(Region, jobs, (moved > m_layout.tiles * m_layout.tiles / 2) && (false == reanchored));
	if (jobs.empty())
		check_signatures(Region);
	give_work(std::move(jobs), reassigned, keylightmoved);
}

void sky_occlusion::setup_scene(gl::scene_ubs &Scene, glm::dvec3 const &Camera) const
{
	if (m_side <= 0)
	{
		clear_scene(Scene);
		return;
	}
	auto const size{static_cast<double>(m_layout.tile) * m_layout.tiles};
	auto const camera{to_map(Camera)};
	// w: 1 with the maps, 2 when the fog reads them too
	Scene.sky_occlusion_origin = glm::vec4{static_cast<float>(wrap(camera.x, size)), static_cast<float>(wrap(camera.z, size)), static_cast<float>(camera.y), Global.gfx_skyvisibility_fog ? 2.f : 1.f};
	// the square reaches at least this far from the camera it follows on every side
	auto const reach{m_layout.tile * static_cast<float>(m_layout.tiles / 2 - 1)};
	Scene.sky_occlusion_params = glm::vec4{static_cast<float>(size), static_cast<float>(m_side), reach * 0.8f, reach * 0.2f};
	// the camera of the pass may be another one (an extra view): what is away from the camera the maps follow fades out
	// z: whether anything in the maps holds the light back. away from the tunnels nothing does, and the shaders don't read them
	auto const occludes{std::ranges::any_of(m_slots, &slot::occludes)};
	Scene.sky_occlusion_center = glm::vec4{static_cast<float>(m_camera.x - camera.x), static_cast<float>(m_camera.z - camera.z), occludes ? 1.f : 0.f, 0.f};
	Scene.sky_occlusion_frame = glm::mat4{glm::mat3{m_frame}};
}

void sky_occlusion::clear_scene(gl::scene_ubs &Scene)
{
	Scene.sky_occlusion_origin = glm::vec4{0.f};
	Scene.sky_occlusion_params = glm::vec4{0.f};
	Scene.sky_occlusion_center = glm::vec4{0.f};
	Scene.sky_occlusion_frame = glm::mat4{1.f};
}

glm::vec2 sky_occlusion::sample(glm::dvec3 const &Position) const
{
	if (m_side <= 0)
		return {1.f, 1.f};
	auto const place{to_map(Position)};
	// faded out towards the edges of the square, as the shading does
	auto const reach{m_layout.tile * static_cast<float>(m_layout.tiles / 2 - 1)};
	auto const distance{static_cast<float>(std::max(std::abs(place.x - m_camera.x), std::abs(place.z - m_camera.z)))};
	auto const fade{std::clamp((distance - reach * 0.8f) / (reach * 0.2f), 0.f, 1.f)};
	if (fade >= 1.f)
		return {1.f, 1.f};
	auto const texel{static_cast<double>(m_layout.texel())};
	auto const u{place.x / texel - 0.5};
	auto const v{place.z / texel - 0.5};
	auto const i0{static_cast<std::int64_t>(std::floor(u))};
	auto const j0{static_cast<std::int64_t>(std::floor(v))};
	auto const fu{static_cast<float>(u - static_cast<double>(i0))};
	auto const fv{static_cast<float>(v - static_cast<double>(j0))};
	auto const height{static_cast<float>(place.y)};
	glm::vec2 result{0.f};
	for (int j = 0; j < 2; ++j)
	{
		for (int i = 0; i < 2; ++i)
		{
			auto const x{static_cast<int>(((i0 + i) % m_side + m_side) % m_side)};
			auto const z{static_cast<int>(((j0 + j) % m_side + m_side) % m_side)};
			auto const index{static_cast<std::size_t>(z) * m_side + x};
			auto const weight{(i == 0 ? 1.f - fu : fu) * (j == 0 ? 1.f - fv : fv)};
			result += texel_occlusion(m_heights[index], m_occlusion[index], height) * weight;
		}
	}
	return glm::mix(result, glm::vec2{1.f}, fade);
}

// what the scenery over a tile is made of, without its triangles: the geometry of the shapes, the instances with their places and
// whether they're shown. sections and cells are the ones gather() goes through
std::uint64_t sky_occlusion::signature(scene::basic_region *Region, glm::ivec2 const &Tile)
{
	auto const tilesize{static_cast<double>(m_layout.tile)};
	glm::dvec2 const corner{Tile.x * tilesize, Tile.y * tilesize};
	gather_bounds bounds;
	bounds.corner = corner;
	bounds.opposite = corner + glm::dvec2{tilesize};
	glm::dvec3 const center{corner.x + 0.5 * tilesize, 0.0, corner.y + 0.5 * tilesize};
	std::uint64_t hash{0x5ca1ab1e};
	auto const &found{Region->sections(from_map(center), static_cast<float>(tilesize * 0.75))};
	std::vector<scene::basic_section *> const sections{found.begin(), found.end()};
	for (auto *section : sections)
	{
		ready_section(section);
		hash = hash_mix(hash, static_cast<std::uint64_t>(section->m_shapes.size()));
		hash = shapes_signature(hash, section->m_shapes, bounds);
		for (auto &cell : section->m_cells)
		{
			if (tile_overlaps(cell.area(), static_cast<double>(cell.area().radius), bounds))
				hash = contents_signature(hash, cell, bounds);
		}
	}
	// the tracks the snow on them is kept for
	if (m_snowsurface)
	{
		auto const tomap{[this](glm::dvec3 const &World) { return to_map(World); }};
		auto const frommap{[this](glm::dvec3 const &Map) { return from_map(Map); }};
		hash = hash_mix(hash, tracks_signature(Region, corner, tilesize, tomap, frommap));
	}
	return hash;
}

std::uint64_t sky_occlusion::shapes_signature(std::uint64_t Hash, std::vector<scene::shape_node> &Shapes, gather_bounds const &Bounds) const
{
	for (auto &shape : Shapes)
	{
		auto const &data{shape.data()};
		if (tile_overlaps(data.area, shape_reach(shape), Bounds))
			Hash = hash_mix(Hash, static_cast<std::uint64_t>(data.geometry) ^ static_cast<std::uint64_t>(data.visible ? 1 : 0));
	}
	return Hash;
}

std::uint64_t sky_occlusion::contents_signature(std::uint64_t Hash, scene::basic_cell &Cell, gather_bounds const &Bounds)
{
	Hash = hash_mix(Hash, static_cast<std::uint64_t>(Cell.m_shapesopaque.size()));
	Hash = hash_mix(Hash, static_cast<std::uint64_t>(std::ranges::count_if(Cell.m_instancesopaque, [](TAnimModel const *Instance) { return false == Instance->m_animal; })));
	if (m_tunnels)
	{
		for (auto const *path : Cell.m_paths)
		{
			if ((path != nullptr) && (path->eEnvironment == e_tunnel))
				Hash = hash_mix(Hash, static_cast<std::uint64_t>(reinterpret_cast<std::uintptr_t>(path)));
		}
	}
	Hash = shapes_signature(Hash, Cell.m_shapesopaque, Bounds);
	return hash_mix(Hash, instances_signature(Cell));
}

std::uint64_t sky_occlusion::instances_signature(scene::basic_cell const &Cell)
{
	auto const make = [&Cell]() {
		std::uint64_t hash{0x1a57a2ce};
		for (auto const *instance : Cell.m_instancesopaque)
		{
			if (instance->m_animal)
			{
				// it moves about and comes and goes: the sky stays as the scenery leaves it
				continue;
			}
			hash = hash_mix(hash, static_cast<std::uint64_t>(reinterpret_cast<std::uintptr_t>(instance)) ^ static_cast<std::uint64_t>(instance->visible() ? 1 : 0));
			auto const &location{instance->location()};
			hash = hash_mix_double(hash, location.x);
			hash = hash_mix_double(hash, location.y);
			hash = hash_mix_double(hash, location.z);
			hash = hash_mix_double(hash, static_cast<double>(instance->vAngle.y));
		}
		return hash;
	};
	// the editor moves the instances and hides them with their layers without the version changing: read anew each time there, and
	// kept for when it's left
	auto &kept{m_cellsignatures[&Cell]};
	if (EditorModeFlag || (kept.version != scene::node_state_version) || (kept.count != Cell.m_instancesopaque.size()))
	{
		kept.hash = make();
		kept.version = scene::node_state_version;
		kept.count = Cell.m_instancesopaque.size();
	}
	return kept.hash;
}

// the slot holds a tile with nothing gathered yet, which the shading shows
bool sky_occlusion::tile_awaited(int const Slot) const
{
	return (m_slots[Slot].state == slot_state::empty) && tile_shaded(m_slots[Slot].tile);
}

// the tile of the gather under way is still the one of its slot, and what it reads hasn't changed since it began
bool sky_occlusion::gather_valid(scene::basic_region const *Region) const
{
	auto const &cursor{m_cursor};
	return cursor.active && (Region == m_region) && (cursor.version == scene::node_state_version) && (m_slots[cursor.job.slot].generation == cursor.job.generation) &&
	       (m_slots[cursor.job.slot].tile == cursor.tile);
}

// the tiles are gathered a slice of time in a frame: the frame isn't held up by the whole of a tile. the ones coming into the square are
// where the shading fades the maps out, and a tile gathered again keeps its old result until the new one comes; once the camera comes
// near enough for the shading to show a tile with nothing yet (the nearest wanted tile or the one under way), the slices are longer.
// the tile gathered whole then held the frame up by up to 20 ms for the camera of a train
void sky_occlusion::gather_slice(scene::basic_region *Region, std::vector<std::pair<int, int>> const &Wanted, int const Queued, std::vector<raster_job> &Jobs)
{
	if (false == gather_valid(Region))
		m_cursor.active = false;
	if ((false == m_cursor.active) && ((Wanted.empty()) || (Queued >= 8)))
		return;
	auto const slicestart{std::chrono::steady_clock::now()};
	if (false == m_cursor.active)
		begin_gather(Region, Wanted.front().second);
	auto const urgent{tile_awaited(m_cursor.job.slot) || ((false == Wanted.empty()) && tile_awaited(Wanted.front().second))};
	auto const deadline{slicestart + (urgent ? GATHER_SLICE_AWAITED : GATHER_SLICE)};
	auto const state{step_gather(deadline)};
	m_cursor.milliseconds += std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - slicestart).count();
	if (state == gather_state::changed)
		m_cursor.active = false;
	else if (state == gather_state::done)
		end_gather(Region, Jobs);
}

// a part of the tile is shown by the shading at more than a quarter of its strength: nearer the camera than where it fades the maps
// out to that
// (setup_scene(), sample(), the fade by the largest of the distances along the axes)
bool sky_occlusion::tile_shaded(glm::ivec2 const &Tile) const
{
	auto const tilesize{static_cast<double>(m_layout.tile)};
	auto const reach{static_cast<double>(m_layout.tile) * static_cast<double>(m_layout.tiles / 2 - 1)};
	auto const away = [](double const Low, double const High, double const Camera) { return std::max({Low - Camera, 0.0, Camera - High}); };
	auto const x{away(Tile.x * tilesize, (Tile.x + 1) * tilesize, m_camera.x)};
	auto const z{away(Tile.y * tilesize, (Tile.y + 1) * tilesize, m_camera.z)};
	return std::max(x, z) < reach * 0.95;
}

// the gather of the cursor done: the tunnels and the tracks of its tile, and the job for the thread
void sky_occlusion::end_gather(scene::basic_region *Region, std::vector<raster_job> &Jobs)
{
	auto &cursor{m_cursor};
	auto &target{m_slots[cursor.job.slot]};
	auto const start{std::chrono::steady_clock::now()};
	if (m_tunnels)
		gather_tunnels(Region, target.tile, cursor.job.tunnels);
	if (m_snowsurface)
		gather_tracks(Region, target.tile, cursor.job.tracks, cursor.job.trackrefs);
	m_gathertime += cursor.milliseconds + std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
	m_triangles = static_cast<std::uint32_t>(cursor.job.triangles.size());
	if (target.regather)
		++m_regathered;
	++m_gathered;
	if (target.state == slot_state::empty)
		target.state = slot_state::queued;
	target.regather = false;
	Jobs.emplace_back(std::move(cursor.job));
	cursor.active = false;
}

bool sky_occlusion::tile_overlaps(scene::bounding_area const &Area, double const Radius, gather_bounds const &Bounds) const
{
	auto const centre{to_map(Area.center)};
	return (centre.x + Radius >= Bounds.corner.x) && (centre.x - Radius <= Bounds.opposite.x) && (centre.z + Radius >= Bounds.corner.y) && (centre.z - Radius <= Bounds.opposite.y);
}

void sky_occlusion::gather_triangle(gather_bounds const &Bounds, glm::dvec3 const &A, glm::dvec3 const &B, glm::dvec3 const &C, glm::vec3 const &Normal, std::vector<triangle> &Triangles) const
{
	auto const &corner{Bounds.corner};
	auto const &opposite{Bounds.opposite};
	// in the map space
	auto const a{to_map(A)};
	auto const b{to_map(B)};
	auto const c{to_map(C)};
	glm::vec3 const faceNormal{to_map_direction(glm::dvec3{Normal})};
	// the bounds of the triangle against the tile
	auto const minx{std::min(a.x, std::min(b.x, c.x))};
	auto const maxx{std::max(a.x, std::max(b.x, c.x))};
	auto const minz{std::min(a.z, std::min(b.z, c.z))};
	if (auto const maxz{std::max(a.z, std::max(b.z, c.z))}; (maxx < corner.x) || (minx > opposite.x) || (maxz < corner.y) || (minz > opposite.y))
		return;
	// whether it faces down: the side of the normals of its vertices (the side it's seen from), its winding taken where they
	// don't tell
	auto const geometric{glm::cross(glm::vec3{b - a}, glm::vec3{c - a})};
	auto down{false};
	if (std::abs(faceNormal.y) > 0.1f)
		down = (faceNormal.y < 0.f);
	else
		down = (geometric.y < 0.f);
	Triangles.emplace_back(glm::vec3{static_cast<float>(a.x - corner.x), static_cast<float>(a.y), static_cast<float>(a.z - corner.y)},
	                       glm::vec3{static_cast<float>(b.x - corner.x), static_cast<float>(b.y), static_cast<float>(b.z - corner.y)},
	                       glm::vec3{static_cast<float>(c.x - corner.x), static_cast<float>(c.y), static_cast<float>(c.z - corner.y)}, down);
}

bool sky_occlusion::gather_shape(scene::shape_node &Shape, gather_bounds const &Bounds, std::size_t &Next, std::vector<triangle> &Triangles) const
{
	auto const &data{Shape.data()};
	if ((false == data.visible) || data.translucent)
		return true;
	if (false == tile_overlaps(data.area, shape_reach(Shape), Bounds))
		return true;
	// the time is checked once in a while: a shape of the terrain of a section is a large part of the work of a tile
	auto const outoftime = [&Bounds](std::size_t const Index) { return ((Index / 3) % GATHER_CHECK_EVERY == GATHER_CHECK_EVERY - 1) && (std::chrono::steady_clock::now() > Bounds.deadline); };
	if (data.geometry == gfx::geometry_handle{0, 0})
	{
		// not made into geometry yet: the source of it, in world space
		for (; Next + 2 < data.vertices.size(); Next += 3)
		{
			if (outoftime(Next))
				return false;
			gather_triangle(Bounds, data.vertices[Next].position, data.vertices[Next + 1].position, data.vertices[Next + 2].position,
			                data.vertices[Next].normal + data.vertices[Next + 1].normal + data.vertices[Next + 2].normal, Triangles);
		}
		return true;
	}
	auto const &vertices{GfxRenderer->Vertices(data.geometry)};
	auto const &indices{GfxRenderer->Indices(data.geometry)};
	if ((GfxRenderer->Primitive(data.geometry) != GL_TRIANGLES) && (GfxRenderer->Primitive(data.geometry) != -1))
		return true;
	auto const count{indices.empty() ? vertices.size() : indices.size()};
	for (; Next + 2 < count; Next += 3)
	{
		if (outoftime(Next))
			return false;
		auto const &a{vertices[indices.empty() ? Next : indices[Next]]};
		auto const &b{vertices[indices.empty() ? Next + 1 : indices[Next + 1]]};
		auto const &c{vertices[indices.empty() ? Next + 2 : indices[Next + 2]]};
		gather_triangle(Bounds, data.origin + glm::dvec3{a.position}, data.origin + glm::dvec3{b.position}, data.origin + glm::dvec3{c.position}, a.normal + b.normal + c.normal, Triangles);
	}
	return true;
}

bool sky_occlusion::gather_shapes(std::vector<scene::shape_node> &Shapes, gather_cursor &Cursor, gather_bounds const &Bounds) const
{
	for (; Cursor.entry < Shapes.size(); ++Cursor.entry)
	{
		if (false == gather_shape(Shapes[Cursor.entry], Bounds, Cursor.triangle, Cursor.job.triangles))
			return false;
		Cursor.triangle = 0;
	}
	Cursor.entry = 0;
	return true;
}

void sky_occlusion::gather_instance(TAnimModel *Instance, gather_bounds const &Bounds, std::vector<triangle> &Triangles)
{
	if ((Instance == nullptr) || Instance->m_animal || (false == Instance->visible()) || (Instance->pModel == nullptr))
		return;
	if (false == tile_overlaps(Instance->m_area, static_cast<double>(Instance->radius()), Bounds))
		return;
	// placed as the walk of the scene places it: translated, turned about y, x, z, scaled
	auto transform{glm::translate(map_transform(), Instance->location())};
	if (Instance->has_basis())
		transform = transform * glm::dmat4{Instance->basis()};
	auto const &angle{Instance->vAngle};
	if (angle.y != 0.f)
		transform = glm::rotate(transform, glm::radians(static_cast<double>(angle.y)), glm::dvec3{0.0, 1.0, 0.0});
	if (angle.x != 0.f)
		transform = glm::rotate(transform, glm::radians(static_cast<double>(angle.x)), glm::dvec3{1.0, 0.0, 0.0});
	if (angle.z != 0.f)
		transform = glm::rotate(transform, glm::radians(static_cast<double>(angle.z)), glm::dvec3{0.0, 0.0, 1.0});
	transform = glm::scale(transform, glm::dvec3{Instance->Scale()});
	auto alpha{static_cast<std::uint32_t>(Instance->Material() != nullptr ? Instance->Material()->textures_alpha : 0x30300030)};
	alpha ^= 0x0F0F000F;
	gather_model(Instance->pModel, alpha, transform, Bounds.corner, Bounds.opposite, Triangles);
}

bool sky_occlusion::gather_cells(scene::basic_section &Section, gather_cursor &Cursor, gather_bounds const &Bounds)
{
	for (; Cursor.cell < Section.m_cells.size(); ++Cursor.cell)
	{
		auto &cell{Section.m_cells[Cursor.cell]};
		if (false == tile_overlaps(cell.area(), static_cast<double>(cell.area().radius), Bounds))
			continue;
		if ((false == Cursor.instances) && (false == gather_shapes(cell.m_shapesopaque, Cursor, Bounds)))
			return false;
		Cursor.instances = true;
		for (; Cursor.entry < cell.m_instancesopaque.size(); ++Cursor.entry)
		{
			if (std::chrono::steady_clock::now() > Bounds.deadline)
				return false;
			gather_instance(cell.m_instancesopaque[Cursor.entry], Bounds, Cursor.job.triangles);
		}
		Cursor.entry = 0;
		Cursor.instances = false;
	}
	return true;
}

std::size_t sky_occlusion::section_contents(scene::basic_section const &Section)
{
	auto count{Section.m_shapes.size()};
	for (auto const &cell : Section.m_cells)
		count += cell.m_shapesopaque.size() + cell.m_instancesopaque.size();
	return count;
}

void sky_occlusion::begin_gather(scene::basic_region *Region, int const Slot)
{
	auto &target{m_slots[Slot]};
	auto &cursor{m_cursor};
	cursor = gather_cursor{};
	cursor.active = true;
	cursor.tile = target.tile;
	cursor.version = scene::node_state_version;
	cursor.job.slot = Slot;
	cursor.job.generation = target.generation;
	auto const tilesize{static_cast<double>(m_layout.tile)};
	glm::dvec3 const center{(target.tile.x + 0.5) * tilesize, 0.0, (target.tile.y + 0.5) * tilesize};
	auto const &sections{Region->sections(from_map(center), static_cast<float>(tilesize * 0.75))};
	cursor.sections.assign(sections.begin(), sections.end());
	target.signature = signature(Region, target.tile);
}

sky_occlusion::gather_state sky_occlusion::step_gather(std::chrono::steady_clock::time_point const Deadline)
{
	using enum gather_state;
	auto &cursor{m_cursor};
	auto const tilesize{static_cast<double>(m_layout.tile)};
	gather_bounds bounds;
	bounds.corner = glm::dvec2{cursor.tile.x * tilesize, cursor.tile.y * tilesize};
	bounds.opposite = bounds.corner + glm::dvec2{tilesize};
	bounds.deadline = Deadline;
	for (; cursor.section < cursor.sections.size(); ++cursor.section)
	{
		auto *section{cursor.sections[cursor.section]};
		ready_section(section);
		// what the section holds is counted when it's begun: the streaming of the geometry lets go of the shapes of a section and makes
		// them again, which a gather spread over frames goes on through only when they came back the same
		if (auto const contents{section_contents(*section)}; (false == cursor.cells) && (cursor.entry == 0) && (cursor.triangle == 0))
			cursor.contents = contents;
		else if (contents != cursor.contents)
			return changed;
		if ((false == cursor.cells) && (false == gather_shapes(section->m_shapes, cursor, bounds)))
			return paused;
		cursor.cells = true;
		if (false == gather_cells(*section, cursor, bounds))
			return paused;
		cursor.cells = false;
		cursor.cell = 0;
	}
	return done;
}

void sky_occlusion::gather_tunnels(scene::basic_region *Region, glm::ivec2 const &Tile, std::vector<glm::vec2> &Points) const
{
	auto const tilesize{static_cast<double>(m_layout.tile)};
	auto const reach{static_cast<double>(TUNNEL_MASK_REACH)};
	glm::dvec2 const corner{Tile.x * tilesize, Tile.y * tilesize};
	auto const tomap{[this](glm::dvec3 const &World) { return to_map(World); }};
	auto const frommap{[this](glm::dvec3 const &Map) { return from_map(Map); }};
	for (auto const *path : paths_near(Region, corner, tilesize, reach, tomap, frommap))
	{
		if (path->eEnvironment != e_tunnel)
			continue;
		along_path(*path, TUNNEL_MASK_STEP, corner, tilesize, reach, tomap, [&Points](glm::dvec3 const &Point, double) { Points.emplace_back(static_cast<float>(Point.x), static_cast<float>(Point.z)); });
	}
}

void sky_occlusion::gather_tracks(scene::basic_region *Region, glm::ivec2 const &Tile, std::vector<glm::vec4> &Points, std::vector<track_ref> &Refs) const
{
	auto const tilesize{static_cast<double>(m_layout.tile)};
	auto const reach{TRACK_REACH};
	glm::dvec2 const corner{Tile.x * tilesize, Tile.y * tilesize};
	auto const tomap{[this](glm::dvec3 const &World) { return to_map(World); }};
	auto const frommap{[this](glm::dvec3 const &Map) { return from_map(Map); }};
	for (auto const *path : paths_near(Region, corner, tilesize, reach, tomap, frommap))
	{
		if ((path->iCategoryFlag & 3) == 0)
			continue;
		// a road: its whole width, given negative; a track: between the rails and a little outside them
		auto const road{(path->iCategoryFlag & 1) == 0};
		auto const flat{road ? -0.5f * std::max(path->fTrackWidth, path->fTrackWidth2) : CAP_RAIL_FLAT};
		auto const *track{road ? nullptr : path};
		along_path(*path, CAP_STEP, corner, tilesize, reach, tomap, [&Points, &Refs, flat, track](glm::dvec3 const &Point, double const Distance) {
			Points.emplace_back(static_cast<float>(Point.x), static_cast<float>(Point.z), static_cast<float>(Point.y), flat);
			Refs.push_back({track, static_cast<float>(Distance)});
		});
	}
}

void sky_occlusion::gather_model(TModel3d *Model, std::uint32_t const Alpha, glm::dmat4 const &Transform, glm::dvec2 const &Corner, glm::dvec2 const &Far, std::vector<triangle> &Triangles)
{
	if ((Model == nullptr) || (Model->Root == nullptr))
		return;
	if (0 == (Alpha & Model->iFlags & 0x1F1F001F))
		return;
	// a tree of TreeGenX shades the sky as the crown of one of its far levels of detail: its nearest level has tens of thousands of
	// triangles of leaves, which would make a tile of a wood millions of triangles to gather on the main thread
	auto const distance{Model->sways() ? trees::level_distance(trees::occlusion_level) : 0.f};
	gather_submodel(Model->Root, Alpha, Transform, Corner, Far, Triangles, distance * distance);
}

void sky_occlusion::gather_part(TSubModel const &Part, glm::dmat4 const &Transform, glm::dvec2 const &Corner, glm::dvec2 const &Far, std::vector<triangle> &Triangles)
{
	auto const &vertices{GfxRenderer->Vertices(Part.m_geometry.handle)};
	auto const &indices{GfxRenderer->Indices(Part.m_geometry.handle)};
	auto const count{indices.empty() ? vertices.size() : indices.size()};
	auto const vertex = [&vertices, &indices](std::size_t const Index) -> gfx::basic_vertex const & { return vertices[indices.empty() ? Index : indices[Index]]; };
	glm::dmat3 const normalmatrix{glm::transpose(glm::inverse(glm::dmat3{Transform}))};
	for (std::size_t i = 0; i + 2 < count; i += 3)
	{
		auto const &a{vertex(i)};
		auto const &b{vertex(i + 1)};
		auto const &c{vertex(i + 2)};
		glm::dvec3 const pa{Transform * glm::dvec4{glm::dvec3{a.position}, 1.0}};
		glm::dvec3 const pb{Transform * glm::dvec4{glm::dvec3{b.position}, 1.0}};
		glm::dvec3 const pc{Transform * glm::dvec4{glm::dvec3{c.position}, 1.0}};
		auto const minx{std::min(pa.x, std::min(pb.x, pc.x))};
		auto const maxx{std::max(pa.x, std::max(pb.x, pc.x))};
		auto const minz{std::min(pa.z, std::min(pb.z, pc.z))};
		if (auto const maxz{std::max(pa.z, std::max(pb.z, pc.z))}; (maxx < Corner.x) || (minx > Far.x) || (maxz < Corner.y) || (minz > Far.y))
			continue;
		glm::vec3 const faceNormal{normalmatrix * glm::dvec3{a.normal + b.normal + c.normal}};
		auto const geometric{glm::cross(glm::vec3{pb - pa}, glm::vec3{pc - pa})};
		auto const down{std::abs(faceNormal.y) > 0.1f ? (faceNormal.y < 0.f) : (geometric.y < 0.f)};
		Triangles.emplace_back(glm::vec3{static_cast<float>(pa.x - Corner.x), static_cast<float>(pa.y), static_cast<float>(pa.z - Corner.y)},
		                       glm::vec3{static_cast<float>(pb.x - Corner.x), static_cast<float>(pb.y), static_cast<float>(pb.z - Corner.y)},
		                       glm::vec3{static_cast<float>(pc.x - Corner.x), static_cast<float>(pc.y), static_cast<float>(pc.z - Corner.y)}, down);
	}
}

void sky_occlusion::gather_submodel(TSubModel *Submodel, std::uint32_t const Alpha, glm::dmat4 const &Transform, glm::dvec2 const &Corner, glm::dvec2 const &Far, std::vector<triangle> &Triangles, float const SquareDistance)
{
	for (auto *part{Submodel}; part != nullptr; part = part->Next)
	{
		if (false == drawn_at(*part, SquareDistance))
			continue;
		auto transform{Transform};
		if ((part->iFlags & 0xC000) && (part->fMatrix != nullptr))
			transform = transform * glm::dmat4{glm::make_mat4(part->fMatrix->readArray())};
		if ((part->eType == GL_TRIANGLES) && (Alpha & part->iFlags & 0x1F) && (part->m_geometry.handle != gfx::geometry_handle{0, 0}) && (part->fVisible > 0.f))
			gather_part(*part, transform, Corner, Far, Triangles);
		if (part->Child != nullptr)
			gather_submodel(geometry_children(part), Alpha, transform, Corner, Far, Triangles, SquareDistance);
	}
}

std::string sky_occlusion::info() const
{
	if (m_side <= 0)
		return "sky occlusion: off";
	int ready{0};
	for (auto const &entry : m_slots)
	{
		if (entry.state == slot_state::ready)
			++ready;
	}
	auto const [workertime, done]{m_worker.worked()};
	return std::format("sky occlusion: {}x{} of {} m, tiles {}/{} ready, {} queued; gathered {} ({} again, last {} triangles), {} ms each on the main thread; {} worked out in the background, {} ms each; {} uploads",
	                   m_side, m_side, to_string(m_layout.texel(), 2), ready, m_slots.size(), m_pending, m_gathered, m_regathered, m_triangles, to_string(m_gathertime / std::max<std::uint32_t>(m_gathered, 1), 2), done,
	                   to_string(workertime / std::max<std::uint32_t>(done, 1), 1), m_uploaded);
}

void sky_occlusion::draw_debug_ui()
{
	std::array<char const *, 4> const levels{"off (no occlusion)", "low (256 m, 1 m texels)", "medium (512 m, 1 m texels)", "high (512 m, 0.5 m texels)"};
	ImGui::Combo("occlusion of the sky by the scenery (gfx.skyvisibility)", &Global.gfx_skyvisibility, levels.data(), static_cast<int>(levels.size()));
	ImGui::Checkbox("the sun held back too (gfx.skyvisibility.sun)", &Global.gfx_skyvisibility_sun);
	ImGui::Checkbox("in the volumetric fog (gfx.skyvisibility.fog)", &Global.gfx_skyvisibility_fog);
	ImGui::Checkbox("only around the tracks with the tunnel flag (gfx.skyvisibility.tunnels)", &Global.gfx_skyvisibility_tunnels);
	ImGui::Checkbox("environment flags of the tracks darken as before (gfx.tunnelflags)", &Global.gfx_tunnelflags);
	if (m_side <= 0)
		return;
	ImGui::TextWrapped("%s", info().c_str());
	if (ImGui::Button("work the tiles out again"))
		clear();
	auto const light{sample(Global.pCamera.Pos)};
	ImGui::Text("at the camera: sky %.2f, key light %.2f", light.x, light.y);
	// a view of the square: the share of the sky, the key light or the top relative to the camera
	std::array<char const *, 5> const modes{"no view", "sky above the top", "sky under the ceilings", "key light on the top", "height of the top"};
	ImGui::Combo("view", &m_previewmode, modes.data(), static_cast<int>(modes.size()));
	if ((m_previewmode <= 0) || (GfxRenderer == nullptr) || (GfxRenderer->GetImguiRenderer() == nullptr))
		return;
	// the square as the camera sees it from above, the camera in the middle, north (+z) up
	auto const size{std::min(m_side, 256)};
	auto const step{static_cast<double>(m_layout.tile) * m_layout.tiles / size};
	m_previewrgba.resize(static_cast<std::size_t>(size) * size * 4);
	auto const camera{to_map(Global.pCamera.Pos)};
	auto const texel{static_cast<double>(m_layout.texel())};
	for (int row = 0; row < size; ++row)
	{
		for (int column = 0; column < size; ++column)
		{
			auto const wx{camera.x + (column - size / 2) * step};
			auto const wz{camera.z + (size / 2 - row) * step};
			auto const x{wrap(static_cast<int>(std::floor(wx / texel)), m_side)};
			auto const z{wrap(static_cast<int>(std::floor(wz / texel)), m_side)};
			auto const index{static_cast<std::size_t>(z) * m_side + x};
			auto const &heights{m_heights[index]};
			auto const top{heights.x};
			auto const &occlusion{m_occlusion[index]};
			float value{0.f};
			switch (m_previewmode)
			{
			case 1:
				value = occlusion.x;
				break;
			case 2:
				// near the ground under them
				value = occlusion.z;
				break;
			case 3:
				value = texel_occlusion(heights, occlusion, top + 0.1f).y;
				break;
			default:
				value = has_top(top) ? std::clamp(0.5f + static_cast<float>(top - camera.y) / 40.f, 0.f, 1.f) : 0.f;
				break;
			}
			auto const level{static_cast<std::uint8_t>(std::clamp(value, 0.f, 1.f) * 255.f)};
			auto *pixel{&m_previewrgba[(static_cast<std::size_t>(row) * size + column) * 4]};
			pixel[0] = level;
			pixel[1] = level;
			pixel[2] = (has_top(top) || (m_previewmode != 4)) ? level : static_cast<std::uint8_t>(96);
			pixel[3] = 255;
			if ((row == size / 2) && (column == size / 2))
			{
				pixel[0] = 255;
				pixel[1] = 0;
				pixel[2] = 0;
			}
		}
	}
	imgui_renderer::image_options options;
	options.srgb = false;
	options.nearest = true;
	m_previewimage = GfxRenderer->GetImguiRenderer()->Update_Image(m_previewimage, m_previewrgba.data(), size, size, options);
	if (m_previewimage != 0)
		ImGui::Image(static_cast<ImTextureID>(m_previewimage), ImVec2{static_cast<float>(size), static_cast<float>(size)});
}

float vehicle_shade(TDynamicObject const *Vehicle)
{
	if ((Vehicle == nullptr) || (false == Global.gfx_tunnelflags))
		return 0.f;
	return Vehicle->fShade;
}

float vehicle_light_level(TDynamicObject const *Vehicle)
{
	if (Vehicle == nullptr)
		return 1.f;
	if (Global.gfx_tunnelflags)
		return (Vehicle->fShade > 0.f ? Vehicle->fShade : 1.f);
	auto const *occlusion{sky_occlusion::current()};
	if (occlusion == nullptr)
		return 1.f;
	// at the height of the windows
	auto const vehiclePlace{Vehicle->GetPosition()};
	auto const light{occlusion->sample(vehiclePlace + 1.5 * world_geometry::current_body().up(vehiclePlace))};
	return std::clamp(0.35f * light.x + 0.65f * light.y, 0.f, 1.f);
}

} // namespace gfx
