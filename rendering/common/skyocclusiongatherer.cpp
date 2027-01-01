/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "rendering/common/skyocclusiongatherer.h"

#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/type_ptr.hpp>

#include <algorithm>
#include <bit>
#include <cmath>
#include <limits>
#include <utility>

#include "model/AnimModel.h"
#include "model/Model3d.h"
#include "rendering/common/skyocclusiontexel.h"
#include "rendering/renderer.h"
#include "scene/scene.h"
#include "utilities/functionref.h"
#include "utilities/utilities.h"
#include "world/Track.h"
#include "world/trees/treepool.h"

namespace gfx
{

using namespace sky_occlusion_texel;

namespace
{

// m around a tile the tracks and the roads are looked for (gather_tracks()): the widest road cleared and its slopes
double const TRACK_REACH{static_cast<double>(CAP_SLOPE_REACH) + 8.0};
// the triangles of a shape gathered between two looks at the clock
constexpr std::size_t GATHER_CHECK_EVERY{2048};
// m between the points along the tracks laid into the caps
double const CAP_STEP{0.5};
// the tracks with the tunnel flag are followed in steps of at most the third of the distance the occlusion fades out over, metres
double const TUNNEL_MASK_STEP{2.0};

std::uint64_t hash_mix(std::uint64_t Hash, std::uint64_t const Value)
{
	Hash ^= Value + 0x9e3779b97f4a7c15ULL + (Hash << 6) + (Hash >> 2);
	return Hash;
}

std::uint64_t hash_mix_double(std::uint64_t Hash, double const Value)
{
	return hash_mix(Hash, std::bit_cast<std::uint64_t>(Value));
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

// a point of the world in the map of the sky occlusion, or the other way round (sky_occlusion_space): the identity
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

void sky_occlusion_gatherer::start(sky_occlusion_layout const &Layout, options const &Options)
{
	// a gather under way was for the maps of before
	m_cursor = gather_cursor{};
	m_layout = Layout;
	m_options = Options;
}

void sky_occlusion_gatherer::place(sky_occlusion_space const &Space)
{
	m_space = Space;
}

void sky_occlusion_gatherer::forget_cells()
{
	m_cellsignatures.clear();
}

bool sky_occlusion_gatherer::current() const
{
	return m_cursor.active && (m_cursor.version == scene::node_state_version);
}

void sky_occlusion_gatherer::begin(scene::basic_region *Region, glm::ivec2 const &Tile, int const Slot, std::uint32_t const Generation)
{
	auto &cursor{m_cursor};
	cursor = gather_cursor{};
	cursor.active = true;
	cursor.tile = Tile;
	cursor.version = scene::node_state_version;
	cursor.job.slot = Slot;
	cursor.job.generation = Generation;
	auto const tilesize{static_cast<double>(m_layout.tile)};
	glm::dvec3 const center{(Tile.x + 0.5) * tilesize, 0.0, (Tile.y + 0.5) * tilesize};
	auto const &sections{Region->sections(m_space.from_map(center), static_cast<float>(tilesize * 0.75))};
	cursor.sections.assign(sections.begin(), sections.end());
}

sky_occlusion_gatherer::state sky_occlusion_gatherer::step(std::chrono::steady_clock::time_point const Deadline)
{
	using enum state;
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

sky_occlusion_gatherer::raster_job sky_occlusion_gatherer::finish(scene::basic_region *Region)
{
	auto &cursor{m_cursor};
	if (m_options.tunnels)
		gather_tunnels(Region, cursor.tile, cursor.job.tunnels);
	if (m_options.snowsurface)
		gather_tracks(Region, cursor.tile, cursor.job.tracks, cursor.job.trackrefs);
	cursor.active = false;
	return std::move(cursor.job);
}

void sky_occlusion_gatherer::cancel()
{
	m_cursor.active = false;
}

// what the scenery over a tile is made of, without its triangles: the geometry of the shapes, the instances with their places and
// whether they're shown. sections and cells are the ones gather() goes through
std::uint64_t sky_occlusion_gatherer::signature(scene::basic_region *Region, glm::ivec2 const &Tile)
{
	auto const tilesize{static_cast<double>(m_layout.tile)};
	glm::dvec2 const corner{Tile.x * tilesize, Tile.y * tilesize};
	gather_bounds bounds;
	bounds.corner = corner;
	bounds.opposite = corner + glm::dvec2{tilesize};
	glm::dvec3 const center{corner.x + 0.5 * tilesize, 0.0, corner.y + 0.5 * tilesize};
	std::uint64_t hash{0x5ca1ab1e};
	auto const &found{Region->sections(m_space.from_map(center), static_cast<float>(tilesize * 0.75))};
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
	if (m_options.snowsurface)
	{
		auto const tomap{[this](glm::dvec3 const &World) { return m_space.to_map(World); }};
		auto const frommap{[this](glm::dvec3 const &Map) { return m_space.from_map(Map); }};
		hash = hash_mix(hash, tracks_signature(Region, corner, tilesize, tomap, frommap));
	}
	return hash;
}

std::uint64_t sky_occlusion_gatherer::shapes_signature(std::uint64_t Hash, std::vector<scene::shape_node> &Shapes, gather_bounds const &Bounds) const
{
	for (auto &shape : Shapes)
	{
		auto const &data{shape.data()};
		if (tile_overlaps(data.area, shape_reach(shape), Bounds))
			Hash = hash_mix(Hash, static_cast<std::uint64_t>(data.geometry) ^ static_cast<std::uint64_t>(data.visible ? 1 : 0));
	}
	return Hash;
}

std::uint64_t sky_occlusion_gatherer::contents_signature(std::uint64_t Hash, scene::basic_cell &Cell, gather_bounds const &Bounds)
{
	Hash = hash_mix(Hash, static_cast<std::uint64_t>(Cell.m_shapesopaque.size()));
	Hash = hash_mix(Hash, static_cast<std::uint64_t>(std::ranges::count_if(Cell.m_instancesopaque, [](TAnimModel const *Instance) { return false == Instance->m_animal; })));
	if (m_options.tunnels)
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

std::uint64_t sky_occlusion_gatherer::instances_signature(scene::basic_cell const &Cell)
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

bool sky_occlusion_gatherer::tile_overlaps(scene::bounding_area const &Area, double const Radius, gather_bounds const &Bounds) const
{
	auto const centre{m_space.to_map(Area.center)};
	return (centre.x + Radius >= Bounds.corner.x) && (centre.x - Radius <= Bounds.opposite.x) && (centre.z + Radius >= Bounds.corner.y) && (centre.z - Radius <= Bounds.opposite.y);
}

void sky_occlusion_gatherer::gather_triangle(gather_bounds const &Bounds, glm::dvec3 const &A, glm::dvec3 const &B, glm::dvec3 const &C, glm::vec3 const &Normal, std::vector<triangle> &Triangles) const
{
	auto const &corner{Bounds.corner};
	auto const &opposite{Bounds.opposite};
	// in the map space
	auto const a{m_space.to_map(A)};
	auto const b{m_space.to_map(B)};
	auto const c{m_space.to_map(C)};
	glm::vec3 const faceNormal{m_space.to_map_direction(glm::dvec3{Normal})};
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

bool sky_occlusion_gatherer::gather_shape(scene::shape_node &Shape, gather_bounds const &Bounds, std::size_t &Next, std::vector<triangle> &Triangles) const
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

bool sky_occlusion_gatherer::gather_shapes(std::vector<scene::shape_node> &Shapes, gather_cursor &Cursor, gather_bounds const &Bounds) const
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

void sky_occlusion_gatherer::gather_instance(TAnimModel *Instance, gather_bounds const &Bounds, std::vector<triangle> &Triangles)
{
	if ((Instance == nullptr) || Instance->m_animal || (false == Instance->visible()) || (Instance->pModel == nullptr))
		return;
	if (false == tile_overlaps(Instance->m_area, static_cast<double>(Instance->radius()), Bounds))
		return;
	// placed as the walk of the scene places it: translated, turned about y, x, z, scaled
	auto transform{glm::translate(m_space.transform(), Instance->location())};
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

bool sky_occlusion_gatherer::gather_cells(scene::basic_section &Section, gather_cursor &Cursor, gather_bounds const &Bounds)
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

std::size_t sky_occlusion_gatherer::section_contents(scene::basic_section const &Section)
{
	auto count{Section.m_shapes.size()};
	for (auto const &cell : Section.m_cells)
		count += cell.m_shapesopaque.size() + cell.m_instancesopaque.size();
	return count;
}

void sky_occlusion_gatherer::gather_tunnels(scene::basic_region *Region, glm::ivec2 const &Tile, std::vector<glm::vec2> &Points) const
{
	auto const tilesize{static_cast<double>(m_layout.tile)};
	auto const reach{static_cast<double>(TUNNEL_MASK_REACH)};
	glm::dvec2 const corner{Tile.x * tilesize, Tile.y * tilesize};
	auto const tomap{[this](glm::dvec3 const &World) { return m_space.to_map(World); }};
	auto const frommap{[this](glm::dvec3 const &Map) { return m_space.from_map(Map); }};
	for (auto const *path : paths_near(Region, corner, tilesize, reach, tomap, frommap))
	{
		if (path->eEnvironment != e_tunnel)
			continue;
		along_path(*path, TUNNEL_MASK_STEP, corner, tilesize, reach, tomap, [&Points](glm::dvec3 const &Point, double) { Points.emplace_back(static_cast<float>(Point.x), static_cast<float>(Point.z)); });
	}
}

void sky_occlusion_gatherer::gather_tracks(scene::basic_region *Region, glm::ivec2 const &Tile, std::vector<glm::vec4> &Points, std::vector<track_ref> &Refs) const
{
	auto const tilesize{static_cast<double>(m_layout.tile)};
	auto const reach{TRACK_REACH};
	glm::dvec2 const corner{Tile.x * tilesize, Tile.y * tilesize};
	auto const tomap{[this](glm::dvec3 const &World) { return m_space.to_map(World); }};
	auto const frommap{[this](glm::dvec3 const &Map) { return m_space.from_map(Map); }};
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
			Refs.push_back({track, static_cast<float>(Distance), (track != nullptr) && track->is_sunken()});
		});
	}
}

void sky_occlusion_gatherer::gather_model(TModel3d *Model, std::uint32_t const Alpha, glm::dmat4 const &Transform, glm::dvec2 const &Corner, glm::dvec2 const &Far, std::vector<triangle> &Triangles)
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

void sky_occlusion_gatherer::gather_part(TSubModel const &Part, glm::dmat4 const &Transform, glm::dvec2 const &Corner, glm::dvec2 const &Far, std::vector<triangle> &Triangles)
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

void sky_occlusion_gatherer::gather_submodel(TSubModel *Submodel, std::uint32_t const Alpha, glm::dmat4 const &Transform, glm::dvec2 const &Corner, glm::dvec2 const &Far, std::vector<triangle> &Triangles, float const SquareDistance)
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

} // namespace gfx
