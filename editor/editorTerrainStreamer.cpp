/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "utilities/stringhash.h"
#include "editor/editorTerrainStreamer.hpp"

#include "model/vertex.h"
#include "rendering/renderer.h"
#include "rendering/common/fargrass.h"
#include "scene/scene.h"
#include "scene/grassclumps.h"
#include "scene/grassground.h"
#include "simulation/simulation.h"
#include "utilities/globalgraphics.h"
#include "utilities/Logs.h"
#include "utilities/utilities.h"
#include "world/worldgeometry.h"

#include <array>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <format>
#include <functional>

terrain_streamer EditorTerrain;

namespace
{

int constexpr worker_count{2};
std::size_t constexpr max_loading{12}; // chunks asked from the workers at a time
std::size_t constexpr max_meshing{12}; // meshes asked from the workers at a time
double constexpr upload_budget{0.004}; // seconds of a frame for taking over finished work
// of a frame for the tracks, the traction and the lines of the sections the chunks came to (at least a cell of 250 m a frame)
std::chrono::milliseconds constexpr cells_budget{1};
int constexpr materials_per_frame{6};
double constexpr look_ahead{8.0}; // seconds; chunks are loaded around where the camera will be by then
double constexpr look_ahead_limit{2000.0}; // metres
double constexpr pixel_distance{1920.0}; // m; a pixel of the top view is as big as one of the 3D view this far away: the cells
                                         // of the grid some 16 pixels across at the usual detail, the relief a little coarser than the imagery over it
int constexpr top_radius{200}; // chunks the top view of the tracks loads around its centre at most
double constexpr settled_walk{1.0}; // seconds; the chunks around the camera are looked over this often when nothing is coming
double constexpr region_half{scene::EU07_REGIONSIDESECTIONCOUNT * scene::EU07_SECTIONSIZE * 0.5 - heightmap::chunk_size};
double constexpr kPi{std::numbers::pi};

double steady_seconds()
{
	return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

std::uint64_t geometry_key(gfx::geometry_handle const &Geometry)
{
	return (static_cast<std::uint64_t>(Geometry.bank) << 32) | Geometry.chunk;
}

// the vertices of a mesh made around the middle of its piece, turned by Frame into the world and moved by Offset, from the middle
// placed to what they're drawn relative to
void turn_vertices(gfx::vertex_array &Vertices, glm::dvec3 const &Offset, glm::dmat3 const &Frame)
{
	for (auto &vertex : Vertices)
	{
		vertex.position = glm::vec3(Offset + Frame * glm::dvec3{vertex.position});
		vertex.normal = glm::vec3(Frame * glm::dvec3{vertex.normal});
		vertex.tangent = glm::vec4{glm::vec3(Frame * glm::dvec3{vertex.tangent}), vertex.tangent.w};
	}
}

bool in_region(glm::dvec2 const &Point)
{
	return std::abs(Point.x) < region_half && std::abs(Point.y) < region_half;
}

glm::dvec3 chunk_centre(heightmap::chunk_key const &Key)
{
	auto const low{heightmap::chunk_corner(Key)};
	return {low.x + heightmap::chunk_size * 0.5, 0.0, low.y + heightmap::chunk_size * 0.5};
}

// index range of the grid points (spacing Step from Origin, Count points) within [Low, High]
std::pair<int, int> index_range(double const Origin, double const Step, int const Count, double const Low, double const High)
{
	auto const first{std::max(0, static_cast<int>(std::ceil((Low - Origin) / Step - 1e-9)))};
	auto const last{std::min(Count - 1, static_cast<int>(std::floor((High - Origin) / Step + 1e-9)))};
	return {first, last};
}

// the samples of the grass of a chunk a brush reaches: Xs by Zs of the grid from Low, Step apart, Samples + 1 along a side
struct grass_window
{
	glm::dvec2 low{0.0};
	double step{0.0};
	int samples{0};
	std::pair<int, int> xs{0, -1};
	std::pair<int, int> zs{0, -1};
};

// true if Amount gives some grass to any of the samples of the window
template <typename Amount_>
bool grass_reaches(grass_window const &Window, Amount_ const &Amount)
{
	for (int iz = Window.zs.first; iz <= Window.zs.second; ++iz)
		for (int ix = Window.xs.first; ix <= Window.xs.second; ++ix)
			if (Amount(Window.low.x + ix * Window.step, Window.low.y + iz * Window.step) > 0.0)
				return true;
	return false;
}

// a slot of the grass of a chunk for the kind Kind, its densities zero: -1 when the chunk has no room for another kind
int take_grass_slot(heightmap::chunk_data &Data, std::uint16_t const Kind, std::size_t const Plane)
{
	Data.compact_grass();
	Data.ensure_grass();
	auto const count{Data.grass_count()};
	if (count >= heightmap::max_chunk_grass)
	{
		WriteLog(std::format("Editor: chunk {},{} has {} kinds of grass already, no room for another", Data.key.first, Data.key.second, count), logtype::generic);
		return -1;
	}
	auto const slot{static_cast<int>(count)};
	Data.grass_kinds[slot] = Kind;
	Data.grass_density.resize(Data.grass_density.size() + Plane, 0);
	return slot;
}

// every kind of the grass of the sample thinned by Amount: true when a density changed
bool erase_grass_sample(heightmap::chunk_data &Data, std::size_t const Count, std::size_t const Plane, std::size_t const Sample, double const Amount)
{
	bool changed{false};
	for (std::size_t other = 0; other < Count; ++other)
	{
		auto &density{Data.grass_density[other * Plane + Sample]};
		auto const target{static_cast<std::uint8_t>(std::lround(density * (1.0 - Amount)))};
		changed |= (target != density);
		density = target;
	}
	return changed;
}

// the kind of the slot Slot grown thicker by Amount at the sample, the other kinds giving way so the densities add up to the full
// at most: true when it grew
bool grow_grass_sample(heightmap::chunk_data &Data, std::size_t const Count, std::size_t const Plane, std::size_t const Sample, int const Slot, double const Amount)
{
	auto &own{Data.grass_density[Slot * Plane + Sample]};
	auto const target{static_cast<int>(std::lround(own + (255 - own) * Amount))};
	if (target == own)
		return false;
	own = static_cast<std::uint8_t>(target);
	int others{0};
	for (std::size_t other = 0; other < Count; ++other)
		if (static_cast<int>(other) != Slot)
			others += Data.grass_density[other * Plane + Sample];
	if (auto const room{255 - target}; others > room)
		for (std::size_t other = 0; other < Count; ++other)
			if (static_cast<int>(other) != Slot)
			{
				auto &density{Data.grass_density[other * Plane + Sample]};
				density = static_cast<std::uint8_t>(density * room / others);
			}
	return true;
}

// the grass of the window painted with Amount: the kind of the slot Slot grown, or with Erase every kind thinned out. true
// when anything changed
template <typename Amount_>
bool paint_grass(heightmap::chunk_data &Data, grass_window const &Window, int const Slot, bool const Erase, Amount_ const &Amount)
{
	auto const count{Data.grass_count()};
	auto const plane{static_cast<std::size_t>(Window.samples + 1) * (Window.samples + 1)};
	bool grown{false};
	for (int iz = Window.zs.first; iz <= Window.zs.second; ++iz)
		for (int ix = Window.xs.first; ix <= Window.xs.second; ++ix)
		{
			auto const amount{std::clamp(Amount(Window.low.x + ix * Window.step, Window.low.y + iz * Window.step), 0.0, 1.0)};
			if (amount <= 0.0)
				continue;
			auto const sample{static_cast<std::size_t>(iz) * (Window.samples + 1) + ix};
			auto const changed{Erase ? erase_grass_sample(Data, count, plane, sample, amount) : grow_grass_sample(Data, count, plane, sample, Slot, amount)};
			if (changed)
				grown = true;
		}
	return grown;
}

double falloff(double const Distance, double const Radius)
{
	// smooth cosine falloff: full strength at the centre, zero at the rim
	return 0.5 * (std::cos(kPi * Distance / Radius) + 1.0);
}

void erase_shape(std::vector<scene::shape_node> &Shapes, gfx::geometry_handle const &Geometry)
{
	auto const found{std::ranges::find_if(Shapes, [&Geometry](scene::shape_node const &Shape) {
		auto const &geometry{Shape.data().geometry};
		return geometry.bank == Geometry.bank && geometry.chunk == Geometry.chunk;
	})};
	if (found != Shapes.end())
		Shapes.erase(found);
}

// the material of a patch: its own, else the first of the palette, else grass
std::string patchMaterial(heightmap::surface_patch const &Patch, heightmap::manifest const &Manifest)
{
	if (false == Patch.material.empty())
		return Patch.material;
	if (Manifest.layers.empty())
		return std::string{"grass"};
	return Manifest.layers.front().material;
}

// metres the texture of a patch repeats at: its own, else the size given by the material, else 8 m
double patchRepeat(float const Size, IMaterial const *Material)
{
	if (Size > 0.f)
		return static_cast<double>(Size);
	if (Material != nullptr && Material->GetSize().x > 0.f)
		return static_cast<double>(Material->GetSize().x);
	return 8.0;
}

// the strength a fill paints a point with: inside the outline, led through the blend of Feather across it, the edge shifted by
// the noise
double fillStrength(std::vector<glm::dvec2> const &Outline, double const Feather, double const Noise, double const NoiseScale, double const Strength, double const Px, double const Pz)
{
	// the blend runs across the outline, half of it inside
	auto const margin{Feather * 0.5};
	glm::dvec2 const point{Px, Pz};
	bool inside{false};
	auto nearest{std::numeric_limits<double>::max()};
	for (std::size_t i = 0, j = Outline.size() - 1; i < Outline.size(); j = i++)
	{
		auto const &a{Outline[i]};
		auto const &b{Outline[j]};
		if ((a.y > Pz) != (b.y > Pz) && Px < (b.x - a.x) * (Pz - a.y) / (b.y - a.y) + a.x)
			inside = !inside;
		if (Feather > 0.0 || Noise > 0.0)
		{
			auto const run{b - a};
			auto const length{glm::dot(run, run)};
			auto const t{length > 1e-12 ? std::clamp(glm::dot(point - a, run) / length, 0.0, 1.0) : 0.0};
			nearest = std::min(nearest, glm::length(point - (a + run * t)));
		}
	}
	if (Feather <= 0.0 && Noise <= 0.0)
		return inside ? Strength : 0.0;
	// signed distance from the outline, inside positive, the edge shifted by the noise, led smoothly through the blend
	auto distance{inside ? nearest : -nearest};
	if (Noise > 0.0)
		distance += Noise * heightmap::natural_noise(Px, Pz, NoiseScale, 0);
	if (Feather <= 0.0)
		return distance > 0.0 ? Strength : 0.0;
	auto const t{std::clamp((distance + margin) / Feather, 0.0, 1.0)};
	return Strength * t * t * (3.0 - 2.0 * t);
}

// whether a hole sample stays as it is: a marked cut leaves the holes there are, a marked close closes those of its own mark only,
// and the holes cut by hand leave the holes of the fields (FieldHole) both ways
bool holeKept(bool const Marked, bool const Cut, std::uint8_t const Sample, std::uint8_t const Mark, std::uint8_t const FieldHole)
{
	if (false == Marked)
		return Sample == FieldHole;
	return Cut ? Sample != 0 : Sample != Mark;
}


// the height of the ground at X, Z of the first of the neighbouring chunks which holds the point; false when none does
bool neighbour_height(std::array<heightmap::chunk_ptr, 4> const &Neighbours, double const X, double const Z, double &Height)
{
	for (auto const &neighbour : Neighbours)
		if (neighbour != nullptr && neighbour->contains(X, Z))
		{
			Height = neighbour->height_at(X, Z);
			return true;
		}
	return false;
}

// the touch-up of a sample within the radius of the brush faded by the amount, as the falloff gives it there; what's below
// the step of the stored heights is gone. false when it's out of the reach or there's none
bool fade_touchup(float &Value, double const Distance, double const Radius, double const Amount)
{
	if (Distance > Radius || Value == 0.f)
		return false;
	Value *= static_cast<float>(1.0 - std::min(1.0, Amount * falloff(Distance, Radius)));
	if (std::abs(Value) < heightmap::height_step * 0.5)
		Value = 0.f;
	return true;
}

// the chunk is farther than Reach chunks from both centres of the walk
bool outside_walk(heightmap::chunk_key const &Key, int const Reach, heightmap::chunk_key const &Here, heightmap::chunk_key const &There)
{
	auto const within = [&](heightmap::chunk_key const &Centre) {
		auto const dx{Key.first - Centre.first};
		auto const dz{Key.second - Centre.second};
		return dx * dx + dz * dz <= Reach * Reach;
	};
	return false == within(Here) && false == within(There);
}

// the shape of the geometry Geometry among Shapes, put in place of Shape; false when there's none
bool replace_shape(std::vector<scene::shape_node> &Shapes, gfx::geometry_handle const &Geometry, scene::shape_node const &Shape)
{
	for (auto &existing : Shapes)
	{
		auto const &geometry{existing.data().geometry};
		if (geometry.bank == Geometry.bank && geometry.chunk == Geometry.chunk)
		{
			existing = Shape;
			return true;
		}
	}
	return false;
}

} // namespace

terrain_streamer::~terrain_streamer()
{
	stop_workers();
}

std::string terrain_streamer::pack_path(heightmap::pack_key const &Key) const
{
	// read and written as it's named on the disk
	return FileOnDisk(m_directory + heightmap::pack_file_name(Key));
}

glm::dvec3 terrain_streamer::piece_place::point(glm::dvec3 const &Scenery) const
{
	if (false == turned)
		return Scenery;
	return world + frame * (Scenery - centre);
}

glm::vec3 terrain_streamer::piece_place::direction(glm::vec3 const &Direction) const
{
	if (false == turned)
		return Direction;
	return glm::vec3(frame * glm::dvec3{Direction});
}

std::pair<glm::dvec3, glm::dvec3> terrain_streamer::piece_place::box(glm::dvec3 const &Low, glm::dvec3 const &High) const
{
	if (false == turned)
		return {Low, High};
	glm::dvec3 low{std::numeric_limits<double>::max()};
	glm::dvec3 high{-std::numeric_limits<double>::max()};
	for (int corner = 0; corner < 8; ++corner)
	{
		glm::dvec3 const scenery{(corner & 1) != 0 ? High.x : Low.x, (corner & 2) != 0 ? High.y : Low.y, (corner & 4) != 0 ? High.z : Low.z};
		auto const placed{point(scenery)};
		low = glm::min(low, placed);
		high = glm::max(high, placed);
	}
	return {low, high};
}

terrain_streamer::piece_place terrain_streamer::piece_at(glm::dvec3 const &Centre) const
{
	piece_place piece;
	piece.centre = Centre;
	piece.world = Centre;
	if (m_placement)
	{
		piece.world = m_placement->place(Centre);
		piece.frame = m_placement->frame(Centre);
		piece.turned = true;
	}
	return piece;
}

glm::dvec3 terrain_streamer::scenery_camera(glm::dvec3 const &Eye) const
{
	if (false == m_placement.has_value())
		return Eye;
	return m_placement->locate(Eye);
}

bool terrain_streamer::open(std::string const &Name)
{
	close();
	// a scenery put onto a body: its terrain goes where the scenery went
	if (auto const *placement{world_geometry::current_scenery_placement()}; placement != nullptr)
		m_placement = *placement;
	m_name = Name;
	// the folder as it's named on the disk, the editor writes the files of the terrain into it
	m_directory = FileOnDiskToWrite("terrain/" + Name) + "/";
	m_manifest = heightmap::manifest();
	m_manifestchanged = false;
	auto const manifestpath{FileOnDisk(m_directory + "terrain.yaml")};
	if (std::error_code ec; std::filesystem::exists(manifestpath, ec))
	{
		if (std::string error; false == heightmap::load_manifest(manifestpath, m_manifest, &error))
		{
			m_manifesterror = error.empty() ? "unknown error" : error;
			ErrorLog("Bad file: heightmap terrain description \"" + manifestpath + "\": " + error, logtype::file);
		}
	}
	else if (false == std::filesystem::exists(m_directory, ec))
		WriteLog("Heightmap terrain \"" + m_directory + "\" has no files yet", logtype::generic);
	m_active = true;
	m_waterchanged = true;
	start_workers();
	WriteLog("Heightmap terrain: " + m_directory, logtype::generic);
	return true;
}

void terrain_streamer::close()
{
	stop_workers();
	if (simulation::Region != nullptr)
	{
		for (auto const &[key, chunk] : m_chunks)
			undraw(*chunk);
		clear_water(true);
	}
	clear_water(false);
	m_chunks.clear();
	m_packs.clear();
	m_loading.clear();
	m_removed.clear();
	m_settled = false;
	m_palette.clear();
	m_recording = 0;
	m_change = change();
	m_active = false;
	m_name.clear();
	m_directory.clear();
	m_manifesterror.clear();
	m_placement.reset();
	if (GfxRenderer)
		GfxRenderer->Terrain_Grass({}, {});
}

void terrain_streamer::reset()
{
	// the sections the shapes were put in are gone with the old region, they aren't to be touched
	stop_workers();
	for (auto const &[key, chunk] : m_chunks)
	{
		chunk->m_section = nullptr;
		if (chunk->m_material != null_handle && GfxRenderer)
			GfxRenderer->Terrain_Release(chunk->m_material);
	}
	for (auto &slot : m_slots)
		slot.used = false;
	m_chunks.clear();
	m_packs.clear();
	m_loading.clear();
	m_removed.clear();
	m_settled = false;
	m_palette.clear();
	clear_water(false);
	m_recording = 0;
	m_change = change();
	m_active = false;
	m_name.clear();
	m_directory.clear();
	m_manifesterror.clear();
	m_placement.reset();
	m_hascamera = false;
	if (GfxRenderer)
		GfxRenderer->Terrain_Grass({}, {});
}

// workers

void terrain_streamer::start_workers()
{
	if (false == m_workers.empty())
		return;
	m_stop = false;
	for (int i = 0; i < worker_count; ++i)
		m_workers.emplace_back(&terrain_streamer::worker, this);
}

void terrain_streamer::stop_workers()
{
	{
		std::scoped_lock lock{m_mutex};
		m_stop = true;
		m_jobs.clear();
	}
	m_wakeup.notify_all();
	for (auto &worker : m_workers)
		if (worker.joinable())
			worker.join();
	m_workers.clear();
	std::scoped_lock lock{m_mutex};
	m_results.clear();
	m_busy = 0;
	m_stop = false;
	for (auto const &[key, chunk] : m_chunks)
		chunk->m_building = false;
}

void terrain_streamer::submit(job Job)
{
	{
		std::scoped_lock lock{m_mutex};
		m_jobs.push_back(std::move(Job));
	}
	m_wakeup.notify_one();
}

void terrain_streamer::worker()
{
	while (true)
	{
		job task;
		{
			std::unique_lock lock{m_mutex};
			m_wakeup.wait(lock, [this]() { return m_stop || false == m_jobs.empty(); });
			if (m_stop)
				return;
			// the nearest work first
			auto const next{std::ranges::min_element(m_jobs, [](job const &A, job const &B) { return A.priority < B.priority; })};
			task = std::move(*next);
			m_jobs.erase(next);
			++m_busy;
		}
		result done;
		done.type = task.type;
		done.pack = task.pack;
		done.chunk = task.chunk;
		done.generation = task.generation;
		done.stride = task.stride;
		done.version = task.version;
		switch (task.type)
		{
		case job::kind::load_pack:
			readPack(task, done);
			break;
		case job::kind::load_chunk:
		{
			std::scoped_lock lock{m_filemutex};
			done.data = task.file->read(task.chunk, &done.error);
			break;
		}
		case job::kind::mesh:
		{
			done.cells = task.data->cells;
			auto const &neighbours{task.neighbours};
			heightmap::build_mesh(*task.data, task.stride, task.origin, [&neighbours](double const X, double const Z, double &Height) { return neighbour_height(neighbours, X, Z, Height); }, done.mesh);
			if (task.place.turned)
				turn_vertices(done.mesh.vertices, task.place.world - task.drawn, task.place.frame);
			break;
		}
		}
		std::scoped_lock lock{m_mutex};
		m_results.push_back(std::move(done));
		--m_busy;
	}
}

void terrain_streamer::readPack(job const &Task, result &Done)
{
	auto const path{pack_path(Task.pack)};
	std::error_code ec;
	if (std::filesystem::exists(path, ec))
	{
		auto file{std::make_shared<heightmap::pack_file>()};
		std::scoped_lock lock{m_filemutex};
		if (file->open(path, &Done.error))
			Done.file = file;
	}
}

void terrain_streamer::process(result &Result)
{
	switch (Result.type)
	{
	case job::kind::load_pack:
	{
		auto &pack{m_packs[Result.pack]};
		if (Result.generation != pack.generation)
			break; // the file was written meanwhile, and is known already
		if (Result.file != nullptr)
		{
			pack.file = std::move(Result.file);
			pack.status = pack_state::state::ready;
		}
		else
		{
			if (false == Result.error.empty())
				ErrorLog("Bad file: " + Result.error, logtype::file);
			pack.status = pack_state::state::missing;
		}
		break;
	}
	case job::kind::load_chunk:
	{
		m_loading.erase(Result.chunk);
		if (auto const pack{m_packs.find(heightmap::pack_of(Result.chunk))}; pack == m_packs.end() || pack->second.generation != Result.generation)
			break; // read from a file which was written anew since
		if (Result.data == nullptr)
		{
			ErrorLog("Bad file: " + Result.error, logtype::file);
			break;
		}
		if (m_chunks.contains(Result.chunk) || m_removed.contains(Result.chunk))
			break;
		auto chunk{std::make_unique<editor_terrain>(std::move(Result.data))};
		auto const [low, high]{std::ranges::minmax_element(chunk->heights())};
		auto const corner{chunk->data().corner()};
		chunk->m_low = {corner.x, *low, corner.y};
		chunk->m_high = {corner.x + heightmap::chunk_size, *high, corner.y + heightmap::chunk_size};
		m_chunks.emplace(Result.chunk, std::move(chunk));
		touch_neighbours(Result.chunk);
		break;
	}
	case job::kind::mesh:
	{
		auto const lookup{m_chunks.find(Result.chunk)};
		if (lookup == m_chunks.end())
			break;
		auto &chunk{*lookup->second};
		chunk.m_building = false;
		if (Result.version < chunk.m_builtversion || Result.cells != chunk.cells())
			break;
		upload(chunk, Result.mesh, Result.stride);
		chunk.m_builtversion = Result.version;
		break;
	}
	}
}

// drawing

material_handle terrain_streamer::palette_material(std::uint16_t const Layer)
{
	auto const index{Layer < m_manifest.layers.size() ? Layer : std::uint16_t{0}};
	if (auto const lookup{m_palette.find(index)}; lookup != m_palette.end())
		return lookup->second;
	auto const material{m_manifest.layers.empty() ? null_handle : GfxRenderer->Fetch_Material(m_manifest.layers[index].material)};
	m_palette.emplace(index, material);
	return material;
}

void terrain_streamer::update_material(editor_terrain &Chunk)
{
	auto const &data{Chunk.data()};
	std::vector<gfx::terrain_layer> layers;
	auto const count{std::max<std::size_t>(1, data.layer_count())};
	for (std::size_t slot = 0; slot < count; ++slot)
	{
		auto const layer{data.layers[slot] == heightmap::no_layer ? std::uint16_t{0} : data.layers[slot]};
		auto const size{layer < m_manifest.layers.size() ? m_manifest.layers[layer].size : 0.f};
		auto const rotation{layer < m_manifest.layers.size() ? m_manifest.layers[layer].rotation : 0.f};
		layers.push_back({palette_material(layer), size, rotation});
	}
	auto const corner{data.corner()};
	auto const packcorner{heightmap::pack_corner(heightmap::pack_of(data.key))};
	glm::vec3 const placement{static_cast<float>(corner.x - packcorner.x), static_cast<float>(corner.y - packcorner.y), static_cast<float>(heightmap::chunk_size)};
	auto const painted{data.paint > 0 && count > 1};
	auto const holes{data.has_holes()};
	auto const material{GfxRenderer->Terrain_Material(Chunk.m_material, layers, painted ? data.paint : 0, painted ? data.weights.data() : nullptr, placement, holes ? data.holes : 0,
	                                                  holes ? data.hole_mask.data() : nullptr)};
	if (Chunk.m_material != null_handle && Chunk.m_material != material)
		GfxRenderer->Terrain_Release(Chunk.m_material);
	Chunk.m_material = material;
	Chunk.m_paintedversion = Chunk.m_paintversion;
	updateFarGrass(Chunk);
}

void terrain_streamer::updateFarGrass(editor_terrain &Chunk) const
{
	Chunk.m_grassedversion = Chunk.far_grass_version();
	auto const &data{Chunk.data()};
	auto const count{data.grass_count()};
	if (Chunk.m_material == null_handle)
		return;
	// without the far grass the material keeps no copy of the paint (forgetFarGrass() when it's turned on)
	if (false == m_fargrass || count == 0 || m_manifest.grass.empty() || data.grass_density.size() != static_cast<std::size_t>(data.grass + 1) * (data.grass + 1) * count)
	{
		// the grass taken away
		GfxRenderer->Terrain_Material_Grass(Chunk.m_material, gfx::far_grass_paint{});
		return;
	}
	std::vector<gfx::grass_kind> palette;
	for (auto const &kind : m_manifest.grass)
		palette.push_back(heightmap::GrassKind(kind));
	std::array<int, 4> kinds{-1, -1, -1, -1};
	for (std::size_t slot = 0; slot < std::min<std::size_t>(count, kinds.size()); ++slot)
		kinds[slot] = data.grass_kinds[slot];
	GfxRenderer->Terrain_Material_Grass(Chunk.m_material, gfx::FarGrassPaint(data.grass, data.grass_density.data(), kinds, palette));
}

void terrain_streamer::upload(editor_terrain &Chunk, heightmap::mesh &Mesh, int const Stride)
{
	if (simulation::Region == nullptr || Mesh.vertices.empty())
		return;
	auto const triangles{Mesh.indices.size() / 3};
	if (false == upload_slot(Chunk, Mesh, Stride))
		return;
	auto const &slot{m_slots[Chunk.m_slot]};

	if (Chunk.m_material == null_handle || Chunk.m_paintedversion != Chunk.m_paintversion)
		update_material(Chunk);
	else if (Chunk.m_grassedversion != Chunk.far_grass_version())
		updateFarGrass(Chunk);

	// the shape gets just two bounding vertices: they give it its area, and leave no triangles behind for code which
	// reads the source vertices of the section shapes; the terrain answers questions about the ground itself
	auto const centre{chunk_centre(Chunk.key())};
	auto const piece{piece_at(centre)};
	auto &section{simulation::Region->section(piece.point(centre))};
	// the section makes the geometry of its own shapes once, before it's drawn; done first, it leaves ours alone. out of the editor
	// its cells, a station's switches among them, are made a slice a frame (update()), or by the walk which reaches it first
	if (EditorModeFlag)
		section.create_geometry();
	else
		section.MakeShapeGeometry();
	auto const &low{Mesh.low};
	auto const &high{Mesh.high};
	auto const [lowest, highest]{piece.box(low, high)};
	std::vector<world_vertex> bounds(2);
	bounds[0].position = lowest;
	bounds[1].position = highest;
	scene::shape_node shape;
	shape.make_terrain(Chunk.m_material, std::move(bounds), section.m_area.center);
	shape.geometry(slot.geometry);

	if (Chunk.m_section == nullptr || false == replace_shape(Chunk.m_section->m_shapes, Chunk.m_geometry, shape))
		section.m_shapes.emplace_back(shape);
	// the section reaches far enough for the chunk not to be culled at its edges
	section.m_area.radius = std::max(section.m_area.radius, static_cast<float>(glm::length(section.m_area.center - piece.point(Mesh.centre)) + Mesh.radius));
	Chunk.m_section = &section;
	Chunk.m_geometry = slot.geometry;
	Chunk.m_triangles = triangles;
	Chunk.m_stride = Stride;
	Chunk.m_low = low;
	Chunk.m_high = high;
}

bool terrain_streamer::upload_slot(editor_terrain &Chunk, heightmap::mesh &Mesh, int const Stride)
{
	auto const cells{Chunk.cells()};
	gfx::userdata_array nouserdata;

	// the mesh goes to a geometry slot made for its grid; a slot of the same kind is refilled in place. the indices of a chunk
	// with holes are its own, its slot gets them anew with the vertices
	// a slot of the same grid has the same vertices; one without holes keeps its indices, they have to be as many
	auto fits = [&](geometry_slot const &Slot) {
		return Slot.cells == cells && Slot.stride == Stride && Slot.cut == Mesh.cut && GfxRenderer->Vertices(Slot.geometry).size() == Mesh.vertices.size() &&
		       (Slot.cut || GfxRenderer->Indices(Slot.geometry).size() == Mesh.indices.size());
	};
	if (m_nocut && Mesh.cut)
	{
		// the backend can't change the indices of a chunk: the mesh goes whole, the material cuts the holes if it can
		heightmap::build_indices(cells, Stride, Mesh.indices);
		Mesh.cut = false;
	}
	auto const refill = [&](geometry_slot const &Slot) {
		if (Slot.cut)
			return GfxRenderer->Replace_Indexed(Mesh.indices, Mesh.vertices, nouserdata, Slot.geometry);
		return GfxRenderer->Replace(Mesh.vertices, nouserdata, Slot.geometry, GL_TRIANGLES);
	};
	auto const refilled = [&](int const Slot) {
		if (refill(m_slots[Slot]) || false == m_slots[Slot].cut)
			return true;
		// the slot keeps the indices of the chunk it was made for, it's never used again
		m_nocut = true;
		m_slots[Slot].cells = -1;
		Chunk.m_slot = -1;
		return false;
	};
	if (Chunk.m_slot < 0 || false == fits(m_slots[Chunk.m_slot]))
	{
		if (Chunk.m_slot >= 0)
			m_slots[Chunk.m_slot].used = false;
		Chunk.m_slot = -1;
		for (std::size_t i = 0; i < m_slots.size(); ++i)
			if (false == m_slots[i].used && fits(m_slots[i]))
			{
				Chunk.m_slot = static_cast<int>(i);
				break;
			}
		if (Chunk.m_slot < 0)
			return new_slot(Chunk, Mesh, Stride);
		m_slots[Chunk.m_slot].used = true;
		if (false == refilled(Chunk.m_slot))
		{
			upload(Chunk, Mesh, Stride);
			return false;
		}
	}
	else if (false == refilled(Chunk.m_slot))
	{
		upload(Chunk, Mesh, Stride);
		return false;
	}
	return true;
}

bool terrain_streamer::new_slot(editor_terrain &Chunk, heightmap::mesh &Mesh, int const Stride)
{
	gfx::userdata_array nouserdata;
	geometry_slot slot;
	slot.bank = GfxRenderer->Create_Bank();
	slot.cells = Chunk.cells();
	slot.stride = Stride;
	slot.cut = Mesh.cut;
	slot.geometry = GfxRenderer->Insert(Mesh.indices, Mesh.vertices, nouserdata, slot.bank, GL_TRIANGLES);
	if (slot.geometry.chunk == 0)
	{
		// the shape can't keep the geometry it had, it's given back already
		undraw(Chunk);
		return false;
	}
	slot.used = true;
	Chunk.m_slot = static_cast<int>(m_slots.size());
	m_slotofgeometry[geometry_key(slot.geometry)] = Chunk.m_slot;
	m_slots.push_back(slot);
	return true;
}

void terrain_streamer::undraw(editor_terrain &Chunk)
{
	if (Chunk.m_section != nullptr && simulation::Region != nullptr)
		erase_shape(Chunk.m_section->m_shapes, Chunk.m_geometry);
	if (Chunk.m_slot >= 0)
		m_slots[Chunk.m_slot].used = false;
	if (Chunk.m_material != null_handle && GfxRenderer)
		GfxRenderer->Terrain_Release(Chunk.m_material);
	Chunk.m_slot = -1;
	Chunk.m_material = null_handle;
	Chunk.m_section = nullptr;
	Chunk.m_geometry = gfx::geometry_handle{0, 0};
	Chunk.m_triangles = 0;
	Chunk.m_stride = 0;
	Chunk.m_builtversion = 0;
	Chunk.m_paintedversion = 0;
}

heightmap::chunk_ptr terrain_streamer::neighbour(chunk_key const &Key) const
{
	auto const lookup{m_chunks.find(Key)};
	return lookup != m_chunks.end() ? lookup->second->shared() : nullptr;
}

void terrain_streamer::touch_neighbours(chunk_key const &Key)
{
	for (auto const &[offsetFirst, offsetSecond] : {chunk_key{-1, 0}, chunk_key{1, 0}, chunk_key{0, -1}, chunk_key{0, 1}})
	{
		auto const lookup{m_chunks.find({Key.first + offsetFirst, Key.second + offsetSecond})};
		if (lookup != m_chunks.end())
			lookup->second->m_neighbours = true;
	}
}

int terrain_streamer::wanted_stride(editor_terrain const &Chunk, glm::dvec3 const &Camera) const
{
	// distance from the camera to the box of the chunk
	glm::dvec3 const offset{std::max({Chunk.m_low.x - Camera.x, 0.0, Camera.x - Chunk.m_high.x}), std::max({Chunk.m_low.y - Camera.y, 0.0, Camera.y - Chunk.m_high.y}),
	                        std::max({Chunk.m_low.z - Camera.z, 0.0, Camera.z - Chunk.m_high.z})};
	auto const distance{m_pixel > 0.0 ? m_pixel * pixel_distance : glm::length(offset)};
	auto const spacing{Chunk.data().spacing()};
	auto const limit{heightmap::max_stride(Chunk.cells())};
	auto const stride_for = [&](double const Distance) {
		auto const edge{Distance / m_detail};
		int stride{1};
		while (stride * 2 <= limit && stride * 2 * spacing <= edge)
			stride *= 2;
		return stride;
	};
	// a margin around the distances the stride changes at, so a camera standing at one doesn't flip it to and fro
	if (Chunk.m_stride > 0)
	{
		auto const finer{stride_for(distance * 0.85)};
		auto const coarser{stride_for(distance * 1.15)};
		if (Chunk.m_stride >= finer && Chunk.m_stride <= coarser)
			return Chunk.m_stride;
	}
	return stride_for(distance);
}

void terrain_streamer::request_mesh(editor_terrain &Chunk, int const Stride, double const Priority)
{
	auto const centre{chunk_centre(Chunk.key())};
	job task;
	task.type = job::kind::mesh;
	task.chunk = Chunk.key();
	task.data = Chunk.shared();
	auto const [keyX, keyZ]{Chunk.key()};
	task.neighbours = {neighbour({keyX - 1, keyZ}), neighbour({keyX + 1, keyZ}), neighbour({keyX, keyZ - 1}), neighbour({keyX, keyZ + 1})};
	task.stride = Stride;
	task.place = piece_at(centre);
	task.drawn = simulation::Region->section(task.place.point(centre)).m_area.center;
	// a turned mesh is made around the centre of the chunk, in the axes of the scenery
	task.origin = task.place.turned ? centre : task.drawn;
	task.version = Chunk.m_shapeversion;
	task.priority = Priority;
	Chunk.m_building = true;
	Chunk.m_neighbours = false;
	submit(std::move(task));
}

void terrain_streamer::update(glm::dvec3 const &Eye)
{
	if (false == m_active || simulation::Region == nullptr)
		return;
	// the chunks are kept and walked in the axes of the scenery
	auto const Camera{scenery_camera(Eye)};

	// where the camera is heading
	auto const now{steady_seconds()};
	follow_camera(Camera, now);
	auto ahead{m_velocity * look_ahead};
	if (glm::length(ahead) > look_ahead_limit)
		ahead *= look_ahead_limit / glm::length(ahead);
	auto const target{Camera + ahead};

	// the pieces cut out near the camera: made anew as it moves on, and for the ones waiting for their ground, now and then
	if (false == m_waterchanged && patches_due(Camera, now))
		m_waterchanged = true;
	if (m_waterchanged)
	{
		m_patchtried = now;
		m_patchloaded = false;
		build_water();
	}

	// finished work, within a few milliseconds
	take_results(now);
	if (false == EditorModeFlag)
		simulation::Region->MakeCellsAhead(Eye, cells_budget);

	// the top view of the tracks wants the terrain as far as the corners of the screen, as fine as its pixels need, though no
	// farther than the scenery reaches in the game: zoomed out, the tracks alone are drawn farther
	auto const top{Global.EditorOrtho && Global.editor_tracks};
	auto const aspect{Global.window_size.x / std::max(1.0, static_cast<double>(Global.window_size.y))};
	auto const scenery{static_cast<double>(Global.BaseDrawRange) * std::max(1.0, static_cast<double>(Global.fDistanceFactor))};
	auto const reach{top ? std::min(Global.EditorOrthoExtent * std::sqrt(1.0 + aspect * aspect), scenery) : 0.0};
	m_pixel = top ? 2.0 * Global.EditorOrthoExtent / std::max(1, Global.window_size.y) : 0.0;

	// chunks wanted around the camera and around where it's heading; the top view only as far as the screen reaches, not the
	// range of the 3D view: zoomed in it would keep making anew the meshes of chunks far off the screen at each step of the zoom
	auto const range{(top ? std::max(m_radius * heightmap::chunk_size, reach) : std::max({m_radius * heightmap::chunk_size, scenery, reach})) + heightmap::chunk_size * 0.5};
	auto const radius{std::min(top ? top_radius : 64, static_cast<int>(std::ceil(range / heightmap::chunk_size)))};
	if (m_ringradius < radius)
		make_ring(radius);
	auto const here{heightmap::chunk_at(Camera.x, Camera.z)};
	auto const there{heightmap::chunk_at(target.x, target.z)};
	std::vector<chunk_key> centres{here};
	if (there != here)
		centres.push_back(there);
	// a walk which asked for nothing isn't made again until something comes or the camera moves to another chunk
	if (m_settled && (here != m_walkhere || there != m_walkthere || radius != m_walkradius || now - m_walktime > settled_walk))
		m_settled = false;
	if (false == m_settled)
	{
		m_walkhere = here;
		m_walkthere = there;
		m_walkradius = radius;
		m_walktime = now;
		m_settled = m_loading.empty();
	}
	else
		centres.clear();
	walk_chunks(centres, radius);
	drop_chunks(here, there, radius);
	remesh(here, there, radius, Camera);

	publish_grass(Camera);
}

void terrain_streamer::follow_camera(glm::dvec3 const &Camera, double const Now)
{
	if (m_hascamera)
	{
		auto const elapsed{Now - m_cameratime};
		if (elapsed > 1e-3)
		{
			auto velocity{(Camera - m_camera) / elapsed};
			if (glm::length(velocity) > 300.0)
				velocity = glm::dvec3{0.0}; // a jump, not a movement
			m_velocity = glm::mix(m_velocity, velocity, std::min(1.0, elapsed * 2.0));
		}
	}
	m_camera = Camera;
	m_cameratime = Now;
	m_hascamera = true;
}

void terrain_streamer::take_results(double const Now)
{
	while (steady_seconds() - Now < upload_budget)
	{
		result done;
		{
			std::scoped_lock lock{m_mutex};
			if (m_results.empty())
				break;
			done = std::move(m_results.front());
			m_results.pop_front();
		}
		process(done);
		m_patchloaded = true;
		m_settled = false;
	}
}

void terrain_streamer::make_ring(int const Radius)
{
	m_ring.clear();
	for (int dz = -Radius; dz <= Radius; ++dz)
		for (int dx = -Radius; dx <= Radius; ++dx)
			if (dx * dx + dz * dz <= (Radius + 1) * (Radius + 1))
				m_ring.emplace_back(dx, dz);
	std::ranges::sort(m_ring, [](chunk_key const &A, chunk_key const &B) { return A.first * A.first + A.second * A.second < B.first * B.first + B.second * B.second; });
	m_ringradius = Radius;
}

void terrain_streamer::walk_chunks(std::vector<chunk_key> const &Centres, int const Radius)
{
	auto const walked{(Radius + 1) * (Radius + 1)};
	for (auto const &[centreX, centreZ] : Centres)
	{
		for (auto const &[offsetX, offsetZ] : m_ring)
		{
			if (offsetX * offsetX + offsetZ * offsetZ > walked)
				break;
			if (m_loading.size() >= max_loading)
			{
				// nor is there room for the chunks around the other centres
				m_settled = false;
				return;
			}
			auto const distance{std::sqrt(static_cast<double>(offsetX * offsetX + offsetZ * offsetZ))};
			ask_chunk({centreX + offsetX, centreZ + offsetZ}, distance);
		}
	}
}

void terrain_streamer::ask_chunk(chunk_key const &Key, double const Distance)
{
	auto const &key{Key};
	if (m_chunks.contains(key) || m_loading.contains(key) || m_removed.contains(key))
		return;
	auto const packkey{heightmap::pack_of(key)};
	auto &pack{m_packs[packkey]};
	if (pack.status == pack_state::state::unknown)
	{
		pack.status = pack_state::state::loading;
		job task;
		task.type = job::kind::load_pack;
		task.pack = packkey;
		task.generation = pack.generation;
		task.priority = Distance;
		submit(std::move(task));
		m_settled = false;
		return;
	}
	if (pack.status == pack_state::state::loading)
		m_settled = false;
	if (pack.status != pack_state::state::ready || false == pack.file->has(key))
		return;
	job task;
	task.type = job::kind::load_chunk;
	task.chunk = key;
	task.pack = packkey;
	task.file = pack.file;
	task.generation = pack.generation;
	task.priority = Distance;
	m_loading.insert(key);
	submit(std::move(task));
	m_settled = false;
}

void terrain_streamer::drop_chunks(chunk_key const &Here, chunk_key const &There, int const Radius)
{
	// chunks gone out of range are dropped, except edited ones, which wait in memory to be saved
	for (auto it = m_chunks.begin(); it != m_chunks.end();)
	{
		auto &chunk{*it->second};
		if (outside_walk(it->first, Radius + 2, Here, There))
		{
			if (chunk.m_section != nullptr || chunk.m_slot >= 0)
				undraw(chunk);
			if (false == chunk.modified() && false == chunk.m_building)
			{
				it = m_chunks.erase(it);
				continue;
			}
		}
		++it;
	}
}

std::size_t terrain_streamer::meshing_jobs()
{
	std::scoped_lock lock{m_mutex};
	std::size_t meshing{0};
	meshing = m_busy;
	for (auto const &queued : m_jobs)
		if (queued.type == job::kind::mesh)
			++meshing;
	return meshing;
}

void terrain_streamer::refresh_material(editor_terrain &Chunk, int &Materials)
{
	auto &chunk{Chunk};
	// paint changes go to the material straight away
	if (chunk.m_section != nullptr && chunk.m_paintedversion != chunk.m_paintversion && Materials < materials_per_frame)
	{
		update_material(chunk);
		upload_shape_material(chunk);
		++Materials;
	}
	else if (chunk.m_section != nullptr && chunk.m_grassedversion != chunk.far_grass_version() && Materials < materials_per_frame)
	{
		// within the same limit: a new palette, or the far grass turned on, gives the far grass of every chunk anew
		updateFarGrass(chunk);
		++Materials;
	}
}

void terrain_streamer::remesh(chunk_key const &Here, chunk_key const &There, int const Radius, glm::dvec3 const &Camera)
{
	// meshes of the grid each chunk's distance asks for, the nearest first
	std::size_t meshing{meshing_jobs()};
	std::vector<std::pair<double, editor_terrain *>> wanted;
	int materials{0};
	if (auto const fargrass{Global.gfx_grass && (Global.gfx_grass_far || Global.grassNatural)}; fargrass != m_fargrass)
	{
		m_fargrass = fargrass;
		forgetFarGrass();
	}
	for (auto const &[key, owned] : m_chunks)
	{
		auto &chunk{*owned};
		if (outside_walk(key, Radius + 1, Here, There))
			continue;
		if (false == in_region(glm::dvec2{chunk_centre(key).x, chunk_centre(key).z}))
			continue;
		refresh_material(chunk, materials);
		if (chunk.m_building)
			continue;
		auto const stride{wanted_stride(chunk, Camera)};
		if (chunk.m_stride != stride || chunk.m_builtversion != chunk.m_shapeversion || chunk.m_neighbours)
		{
			auto const centre{chunk_centre(key)};
			wanted.emplace_back(glm::length(glm::dvec2{centre.x - Camera.x, centre.z - Camera.z}), &chunk);
		}
	}
	std::ranges::sort(wanted, [](auto const &A, auto const &B) { return A.first < B.first; });
	for (auto const &[distance, chunk] : wanted)
	{
		if (meshing >= max_meshing)
			break;
		request_mesh(*chunk, wanted_stride(*chunk, Camera), distance / heightmap::chunk_size);
		++meshing;
	}
}

void terrain_streamer::publish_grass(glm::dvec3 const &Camera) const
{
	if (GfxRenderer == nullptr)
		return;
	std::vector<gfx::grass_kind> kinds;
	std::vector<gfx::grass_chunk> chunks;
	if (Global.gfx_grass && false == m_manifest.grass.empty())
	{
		for (auto const &kind : m_manifest.grass)
		{
			kinds.push_back(heightmap::GrassKind(kind));
		}
		// the crops can reach further than the grass
		auto farthest{std::max(Global.gfx_grass_distance, Global.gfx_grass_fadedistance)};
		for (auto const &kind : kinds)
			farthest = std::max(farthest, kind.reach * Global.gfx_grass_crops);
		auto const reach{static_cast<double>(farthest) + 2.0};
		for (auto const &[chunkKey, owned] : m_chunks)
		{
			auto const &chunk{*owned};
			auto const &data{chunk.data()};
			if (auto const count{data.grass_count()}; count == 0 || data.grass_density.size() != static_cast<std::size_t>(data.grass + 1) * (data.grass + 1) * count || false == data.valid())
				continue;
			// distance from the camera to the area of the chunk
			auto const low{data.corner()};
			if (glm::dvec2 const nearest{std::clamp(Camera.x, low.x, low.x + heightmap::chunk_size), std::clamp(Camera.z, low.y, low.y + heightmap::chunk_size)}; glm::length(nearest - glm::dvec2{Camera.x, Camera.z}) > reach)
				continue;
			chunks.push_back(chunk_grass(chunkKey, chunk));
		}
	}
	// and the clumps of grass of the classic scenery around (gfx.grass.classic)
	if (scene::ClassicGrassClumps::Wanted())
		scene::GrassClumps().Publish(Camera, scene::ClassicGrassClumps::Reach(), kinds, chunks);
	// and the grass of its ground (gfx.grass.ground)
	if (scene::ClassicGrassGround::Wanted())
		scene::GrassGround().Publish(Camera, scene::ClassicGrassClumps::Reach(), kinds, chunks);
	GfxRenderer->Terrain_Grass(kinds, chunks);
}

gfx::grass_chunk terrain_streamer::chunk_grass(chunk_key const &Key, editor_terrain const &Chunk) const
{
	auto const &data{Chunk.data()};
	auto const count{data.grass_count()};
	auto const low{data.corner()};
	gfx::grass_chunk grass;
	grass.id = Chunk.serial();
	grass.version = Chunk.grass_version();
	grass.corner = low;
	grass.size = static_cast<float>(heightmap::chunk_size);
	grass.low = static_cast<float>(Chunk.m_low.y);
	grass.high = static_cast<float>(Chunk.m_high.y);
	grass.cells = data.cells;
	grass.heights = data.heights.data();
	grass.samples = data.grass;
	grass.density = data.grass_density.data();
	for (std::size_t slot = 0; slot < count; ++slot)
		grass.kinds[slot] = data.grass_kinds[slot];
	if (data.has_holes())
	{
		grass.holes = data.holes;
		grass.hole_mask = data.hole_mask.data();
	}
	if (m_placement)
	{
		// turned as the mesh of the chunk is
		auto const piece{piece_at(chunk_centre(Key))};
		grass.placed = true;
		grass.origin = piece.point(glm::dvec3{low.x, 0.0, low.y});
		grass.frame = piece.frame;
	}
	return grass;
}

void terrain_streamer::upload_shape_material(editor_terrain &Chunk) const
{
	if (Chunk.m_section == nullptr)
		return;
	for (auto &existing : Chunk.m_section->m_shapes)
	{
		auto const &geometry{existing.data().geometry};
		if (geometry.bank == Chunk.m_geometry.bank && geometry.chunk == Chunk.m_geometry.chunk)
		{
			// the shape is made anew with the new material, the rest of it stays
			std::vector<world_vertex> bounds(2);
			bounds[0].position = Chunk.m_low;
			bounds[1].position = Chunk.m_high;
			scene::shape_node shape;
			shape.make_terrain(Chunk.m_material, std::move(bounds), existing.data().origin);
			shape.geometry(Chunk.m_geometry);
			existing = shape;
			return;
		}
	}
}

// queries

std::string terrain_streamer::stats() const
{
	std::size_t drawn{0};
	std::size_t triangles{0};
	std::map<int, std::size_t> strides;
	for (auto const &[key, owned] : m_chunks)
	{
		auto const &chunk{*owned};
		if (chunk.m_section == nullptr)
			continue;
		++drawn;
		triangles += chunk.m_triangles;
		++strides[chunk.m_stride];
	}
	auto text{std::format("terrain: {} chunks, {} in the scene, {} triangles; strides", m_chunks.size(), drawn, triangles)};
	for (auto const &[stride, count] : strides)
		text += std::format(" {}:{}", stride, count);
	return text;
}

void terrain_streamer::collect(std::vector<editor_terrain *> &Out) const
{
	for (auto const &[key, chunk] : m_chunks)
		Out.push_back(chunk.get());
}

bool terrain_streamer::waits_for_ground(heightmap::surface_patch const &Patch) const
{
	glm::dvec2 low;
	glm::dvec2 high;
	Patch.bounds(low, high);
	auto const [firstX, firstZ]{heightmap::chunk_at(low.x, low.y)};
	auto const [lastX, lastZ]{heightmap::chunk_at(high.x, high.y)};
	for (auto z{std::min(firstZ, lastZ)}; z <= std::max(firstZ, lastZ); ++z)
		for (auto x{std::min(firstX, lastX)}; x <= std::max(firstX, lastX); ++x)
		{
			using enum pack_state::state;
			chunk_key const key{x, z};
			if (m_chunks.contains(key) || m_removed.contains(key))
				continue;
			// still coming while its pack isn't read yet (just after opening the scenery none is); not coming only when
			// the pack is missing, or read and without that chunk
			auto const pack{m_packs.find(heightmap::pack_of(key))};
			if (pack == m_packs.end() || pack->second.status == pack_state::state::unknown || pack->second.status == pack_state::state::loading)
				return true;
			if (pack->second.status == pack_state::state::ready && pack->second.file->has(key))
				return true;
		}
	return false;
}

editor_terrain *terrain_streamer::terrain_at(double X, double Z) const
{
	if (auto const lookup{m_chunks.find(heightmap::chunk_at(X, Z))}; lookup != m_chunks.end() && lookup->second->contains(X, Z))
		return lookup->second.get();
	return nullptr;
}

bool terrain_streamer::raycast(glm::dvec3 const &Origin, glm::dvec3 const &Direction, double const Reach, glm::dvec3 &Hit) const
{
	if (glm::length(Direction) < 1e-9)
		return false;
	auto const direction{glm::normalize(Direction)};
	// 1 above the ground, -1 under it, 0 where there's no terrain
	auto const side = [&](double const T) {
		auto const point{Origin + direction * T};
		double height;
		if (false == height_at(point.x, point.z, height))
			return 0;
		return point.y > height ? 1 : -1;
	};
	auto const above = [&](double const T) { return side(T) >= 0; };
	auto last{side(0.0)};
	if (last < 0)
		return false; // starts under the ground
	double previous{0.0};
	double t{0.0};
	while (t < Reach)
	{
		// finer near the camera, where the brush is aimed most
		t = std::min(Reach, t + std::max(0.25, t * 0.004));
		if (auto const now{side(t)}; now >= 0)
		{
			previous = t;
			last = now;
			continue;
		}
		// under the ground coming from where there's no terrain: the side of a chunk seen through a gap, not the ground
		// seen on the screen; the depth read back says where that is
		if (last == 0)
			return false;
		auto low{previous};
		auto high{t};
		for (int i = 0; i < 24; ++i)
		{
			auto const middle{(low + high) * 0.5};
			if (above(middle))
				low = middle;
			else
				high = middle;
		}
		Hit = Origin + direction * high;
		return true;
	}
	return false;
}

bool terrain_streamer::height_at(double X, double Z, double &Height) const
{
	auto const *chunk{terrain_at(X, Z)};
	if (chunk == nullptr)
		return false;
	Height = chunk->height_at(X, Z);
	return true;
}

bool terrain_streamer::height_at(double const X, double const Z, double &Height, bool const Load)
{
	if (height_at(X, Z, Height))
		return true;
	if (false == Load || false == m_active)
		return false;
	glm::dvec2 const point{X, Z};
	auto const chunks{chunks_in(point, point, true)};
	if (chunks.empty())
		return false;
	Height = chunks.front()->height_at(X, Z);
	return true;
}

bool terrain_streamer::ground_at(double const X, double const Z, double &Height)
{
	if (double seen{0.0}; false == height_at(X, Z, seen, true))
		return false;
	auto const *chunk{terrain_at(X, Z)};
	if (chunk == nullptr)
		return false;
	Height = chunk->data().ground_at(X, Z);
	return true;
}

void terrain_streamer::gather_triangles(glm::dvec2 const &Min, glm::dvec2 const &Max, std::vector<std::array<glm::dvec3, 3>> &Out) const
{
	gather_cells(Min, Max, false, Out);
}

void terrain_streamer::gather_plan_triangles(glm::dvec2 const &Min, glm::dvec2 const &Max, std::vector<std::array<glm::dvec3, 3>> &Out) const
{
	if (false == m_placement.has_value())
	{
		gather_cells(Min, Max, false, Out);
		return;
	}
	auto const [low, high]{sceneryRectangle(Min, Max)};
	gather_cells(low, high, true, Out);
}

void terrain_streamer::LoadPlanChunks(glm::dvec2 const &Min, glm::dvec2 const &Max)
{
	auto const [low, high]{m_placement.has_value() ? sceneryRectangle(Min, Max) : std::pair{Min, Max}};
	auto const [firstX, firstZ]{heightmap::chunk_at(low.x, low.y)};
	auto const [lastX, lastZ]{heightmap::chunk_at(high.x, high.y)};
	for (int cz = firstZ; cz <= lastZ; ++cz)
		for (int cx = firstX; cx <= lastX; ++cx)
			chunk({cx, cz}, true);
}

std::pair<glm::dvec2, glm::dvec2> terrain_streamer::sceneryRectangle(glm::dvec2 const &Min, glm::dvec2 const &Max) const
{
	// the rectangle of the scenery around the corners of the one of the plan, put on the body and located in the scenery, with a
	// metre for the bend of its sides between them
	glm::dvec2 low{std::numeric_limits<double>::max()};
	glm::dvec2 high{-std::numeric_limits<double>::max()};
	for (int corner = 0; corner < 4; ++corner)
	{
		glm::dvec3 const plan{(corner & 1) != 0 ? Max.x : Min.x, 0.0, (corner & 2) != 0 ? Max.y : Min.y};
		auto const scenery{m_placement->locate(world_geometry::plan_on_body(plan))};
		low = glm::min(low, glm::dvec2{scenery.x, scenery.z});
		high = glm::max(high, glm::dvec2{scenery.x, scenery.z});
	}
	return {low - 1.0, high + 1.0};
}

void terrain_streamer::gather_cells(glm::dvec2 const &Min, glm::dvec2 const &Max, bool const Plan, std::vector<std::array<glm::dvec3, 3>> &Out) const
{
	auto const [firstX, firstZ]{heightmap::chunk_at(Min.x, Min.y)};
	auto const [lastX, lastZ]{heightmap::chunk_at(Max.x, Max.y)};
	for (int cz = firstZ; cz <= lastZ; ++cz)
		for (int cx = firstX; cx <= lastX; ++cx)
		{
			auto const lookup{m_chunks.find({cx, cz})};
			if (lookup == m_chunks.end())
				continue;
			gather_chunk_cells({cx, cz}, *lookup->second, {Min, Max}, Plan, Out);
		}
}

void terrain_streamer::gather_chunk_cells(chunk_key const &Key, editor_terrain const &Chunk, std::pair<glm::dvec2, glm::dvec2> const &Area, bool const Plan, std::vector<std::array<glm::dvec3, 3>> &Out) const
{
	auto const &[Min, Max]{Area};
	auto const &data{Chunk.data()};
	auto const low{data.corner()};
	auto const step{data.spacing()};
	// the cells overlapping the rectangle
	auto const [firstX, lastX]{index_range(low.x, step, data.cells, Min.x - step, Max.x)};
	auto const [firstZ, lastZ]{index_range(low.y, step, data.cells, Min.y - step, Max.y)};
	auto const piece{piece_at(chunk_centre(Key))};
	auto const point = [&data, &low, step, Plan, &piece](int const Ix, int const Iz) {
		glm::dvec3 const scenery{low.x + Ix * step, data.height(Ix, Iz), low.y + Iz * step};
		return Plan ? world_geometry::plan_point(piece.point(scenery)) : scenery;
	};
	for (int iz = firstZ; iz <= lastZ && iz < data.cells; ++iz)
		for (int ix = firstX; ix <= lastX && ix < data.cells; ++ix)
		{
			// the cells cut out entirely aren't ground
			if (data.cut_cells(ix, iz, ix + 1, iz + 1))
				continue;
			auto const v00{point(ix, iz)};
			auto const v10{point(ix + 1, iz)};
			auto const v01{point(ix, iz + 1)};
			auto const v11{point(ix + 1, iz + 1)};
			std::array const upper{v00, v01, v10};
			std::array const lower{v11, v10, v01};
			Out.push_back(upper);
			Out.push_back(lower);
		}
}

bool terrain_streamer::owns(gfx::geometry_handle const &Geometry) const
{
	if (Geometry.bank == 0 && Geometry.chunk == 0)
		return false;
	if (m_slotofgeometry.contains(geometry_key(Geometry)))
		return true;
	return std::ranges::any_of(m_watershapes, [&Geometry](water_shape const &Water) { return Water.geometry.bank == Geometry.bank && Water.geometry.chunk == Geometry.chunk; });
}

bool terrain_streamer::in_walk(chunk_key const &Key) const
{
	// the circle update() walks around the camera and around where it's heading
	auto const within = [this, &Key](chunk_key const &Centre) {
		auto const dx{Key.first - Centre.first};
		auto const dz{Key.second - Centre.second};
		return std::abs(dx) <= m_walkradius && std::abs(dz) <= m_walkradius && dx * dx + dz * dz <= (m_walkradius + 1) * (m_walkradius + 1);
	};
	return within(m_walkhere) || within(m_walkthere);
}

bool terrain_streamer::chunk_coming(chunk_key const &Key) const
{
	using enum pack_state::state;
	if (m_chunks.contains(Key) || m_removed.contains(Key))
		return false;
	if (m_loading.contains(Key))
		return true;
	// a chunk the walk doesn't reach at this distance isn't loaded, so it isn't waited for: it's taken in when the camera comes near
	if (false == in_walk(Key))
		return false;
	// still to come while its pack isn't read yet, or it's in its pack; not there where the pack is read without it
	auto const pack{m_packs.find(heightmap::pack_of(Key))};
	if (pack == m_packs.end() || pack->second.status == unknown || pack->second.status == loading)
		return true;
	return pack->second.status == ready && pack->second.file->has(Key);
}

bool terrain_streamer::ground_coming(glm::dvec2 const &Low, glm::dvec2 const &High) const
{
	auto const [firstX, firstZ]{heightmap::chunk_at(Low.x, Low.y)};
	auto const [lastX, lastZ]{heightmap::chunk_at(High.x, High.y)};
	for (auto z{std::min(firstZ, lastZ)}; z <= std::max(firstZ, lastZ); ++z)
		for (auto x{std::min(firstX, lastX)}; x <= std::max(firstX, lastX); ++x)
			if (chunk_coming(chunk_key{x, z}))
				return true;
	return false;
}

bool terrain_streamer::exists(chunk_key const &Key) const
{
	if (m_chunks.contains(Key))
		return true;
	if (m_removed.contains(Key))
		return false;
	auto const pack{m_packs.find(heightmap::pack_of(Key))};
	return pack != m_packs.end() && pack->second.status == pack_state::state::ready && pack->second.file->has(Key);
}

std::vector<std::pair<terrain_streamer::chunk_key, int>> terrain_streamer::stored_chunks()
{
	std::vector<std::pair<chunk_key, int>> result;
	if (false == m_active)
		return result;
	std::error_code ec;
	std::filesystem::directory_iterator const end;
	for (std::filesystem::directory_iterator item{m_directory, ec}; false == static_cast<bool>(ec) && item != end; item.increment(ec))
	{
		if (item->path().extension() != ".tch")
			continue;
		auto const filename{item->path().filename().string()};
		heightmap::pack_file file;
		std::string error;
		std::scoped_lock lock{m_filemutex};
		if (false == file.open(m_directory + filename, &error))
		{
			ErrorLog("Bad file: " + error, logtype::file);
			continue;
		}
		// the terrain reads a pack only from the file named after it
		if (filename != heightmap::pack_file_name(file.key()))
			continue;
		auto const cells{file.chunk_cells()};
		result.insert(result.end(), cells.begin(), cells.end());
	}
	std::ranges::sort(result);
	return result;
}

editor_terrain *terrain_streamer::chunk(chunk_key const &Key, bool const Load)
{
	if (false == m_active)
		return nullptr;
	if (Load)
		return load_now(Key);
	auto const lookup{m_chunks.find(Key)};
	return lookup != m_chunks.end() ? lookup->second.get() : nullptr;
}

// editing

editor_terrain *terrain_streamer::load_now(chunk_key const &Key)
{
	if (auto const lookup{m_chunks.find(Key)}; lookup != m_chunks.end())
		return lookup->second.get();
	if (m_removed.contains(Key))
		return nullptr;
	auto const packkey{heightmap::pack_of(Key)};
	auto &pack{m_packs[packkey]};
	if (pack.status != pack_state::state::ready && pack.status != pack_state::state::missing)
	{
		// the index is read here and now; a worker reading it meanwhile is ignored by the generation
		++pack.generation;
		pack.status = pack_state::state::missing;
		auto const path{pack_path(packkey)};
		std::error_code ec;
		if (std::filesystem::exists(path, ec))
		{
			auto file{std::make_shared<heightmap::pack_file>()};
			std::string error;
			std::scoped_lock lock{m_filemutex};
			if (file->open(path, &error))
			{
				pack.file = file;
				pack.status = pack_state::state::ready;
			}
			else
				ErrorLog("Bad file: " + error, logtype::file);
		}
	}
	if (pack.status != pack_state::state::ready || false == pack.file->has(Key))
		return nullptr;
	std::shared_ptr<heightmap::chunk_data> data;
	std::string error;
	{
		std::scoped_lock lock{m_filemutex};
		data = pack.file->read(Key, &error);
	}
	if (data == nullptr)
	{
		ErrorLog("Bad file: " + error, logtype::file);
		return nullptr;
	}
	auto chunk{std::make_unique<editor_terrain>(std::move(data))};
	auto const [low, high]{std::ranges::minmax_element(chunk->heights())};
	auto const corner{chunk->data().corner()};
	chunk->m_low = {corner.x, *low, corner.y};
	chunk->m_high = {corner.x + heightmap::chunk_size, *high, corner.y + heightmap::chunk_size};
	auto *result{chunk.get()};
	m_chunks.emplace(Key, std::move(chunk));
	m_loading.erase(Key);
	touch_neighbours(Key);
	return result;
}

std::vector<editor_terrain *> terrain_streamer::chunks_in(glm::dvec2 const &Min, glm::dvec2 const &Max, bool const Load)
{
	std::vector<editor_terrain *> result;
	auto const [firstX, firstZ]{heightmap::chunk_at(Min.x, Min.y)};
	auto const [lastX, lastZ]{heightmap::chunk_at(Max.x, Max.y)};
	for (int cz = firstZ; cz <= lastZ; ++cz)
		for (int cx = firstX; cx <= lastX; ++cx)
		{
			auto const lookup{m_chunks.find({cx, cz})};
			if (lookup != m_chunks.end())
				result.push_back(lookup->second.get());
			else if (auto *chunk{Load ? load_now({cx, cz}) : nullptr})
				result.push_back(chunk);
		}
	return result;
}

bool terrain_streamer::add_chunk(int Cx, int Cz, float Spacing, float Height, std::uint16_t const Layer)
{
	return add_chunk(Cx, Cz, Spacing, [Height](double, double) { return Height; }, Layer);
}

bool terrain_streamer::add_chunk(int Cx, int Cz, float Spacing, function_ref<float(double X, double Z)> const Height, std::uint16_t const Layer)
{
	chunk_key const key{Cx, Cz};
	if (false == m_active || load_now(key) != nullptr || m_chunks.contains(key))
		return false;
	if (false == in_region(glm::dvec2{chunk_centre(key).x, chunk_centre(key).z}))
		return false;
	auto data{heightmap::chunk_data::make_flat(key, Spacing, 0.f)};
	data->layers[0] = Layer < m_manifest.layers.size() ? Layer : std::uint16_t{0};
	auto const low{data->corner()};
	auto const step{data->spacing()};
	for (int iz = 0; iz <= data->cells; ++iz)
		for (int ix = 0; ix <= data->cells; ++ix)
			data->heights[static_cast<std::size_t>(iz) * data->side() + ix] = Height(low.x + ix * step, low.y + iz * step);
	return add_chunk(std::move(data));
}

bool terrain_streamer::add_chunk(std::shared_ptr<heightmap::chunk_data> Data)
{
	if (Data == nullptr || false == Data->valid())
		return false;
	auto const key{Data->key};
	if (false == m_active || load_now(key) != nullptr || m_chunks.contains(key))
		return false;
	if (false == in_region(glm::dvec2{chunk_centre(key).x, chunk_centre(key).z}))
		return false;
	for (auto &layer : Data->layers)
		if (layer != heightmap::no_layer && layer >= m_manifest.layers.size())
			layer = 0;
	auto data{std::move(Data)};
	auto const low{data->corner()};
	remember(key, nullptr);
	auto chunk{std::make_unique<editor_terrain>(std::move(data))};
	chunk->m_modified = true;
	auto const [lowest, highest]{std::ranges::minmax_element(chunk->heights())};
	chunk->m_low = {low.x, *lowest, low.y};
	chunk->m_high = {low.x + heightmap::chunk_size, *highest, low.y + heightmap::chunk_size};
	auto &added{*chunk};
	m_chunks.emplace(key, std::move(chunk));
	m_removed.erase(key);
	m_loading.erase(key);
	apply_modifiers(added, low, low + glm::dvec2{heightmap::chunk_size});
	touch_neighbours(key);
	return true;
}

void terrain_streamer::remove_chunk(int Cx, int Cz)
{
	chunk_key const key{Cx, Cz};
	if (recording())
	{
		// the data is needed to bring the chunk back
		if (auto const *chunk{load_now(key)})
			remember(*chunk);
	}
	if (auto const lookup{m_chunks.find(key)}; lookup != m_chunks.end())
	{
		undraw(*lookup->second);
		m_chunks.erase(lookup);
	}
	m_removed.insert(key);
	m_loading.erase(key);
	touch_neighbours(key);
}

bool terrain_streamer::spacing(int Cx, int Cz, float Spacing, int Paint)
{
	auto *chunk{load_now({Cx, Cz})};
	if (chunk == nullptr)
		return false;
	auto const &current{chunk->data()};
	auto const repaint{Paint > 0 && current.paint > 0 && Paint != current.paint};
	if (heightmap::cells_for(Spacing) == current.cells && false == repaint)
		return false;
	remember(*chunk);
	chunk->replace(current.resampled(Spacing, Paint), true, repaint);
	auto const low{chunk->data().corner()};
	apply_modifiers(*chunk, low, low + glm::dvec2{heightmap::chunk_size});
	touch_neighbours(chunk->key());
	return true;
}

void terrain_streamer::origin(chunk_key const &Key, std::string_view const Origin)
{
	if (auto const found{m_chunks.find(Key)}; found != m_chunks.end())
	{
		auto &data{found->second->edit(false, false)};
		data.origin = Origin;
		data.by_hand = false;
	}
}

void terrain_streamer::note_origin(heightmap::chunk_data &Data, glm::dvec2 const &Min, glm::dvec2 const &Max) const
{
	if (m_origin.empty())
	{
		Data.by_hand = true;
		return;
	}
	// a chunk beside only has the edge it shares changed, and is of what it was
	auto const low{Data.corner()};
	auto const high{low + glm::dvec2{heightmap::chunk_size}};
	if (low.x < Min.x || low.y < Min.y || high.x > Max.x || high.y > Max.y)
		return;
	Data.origin = m_origin;
	Data.by_hand = false;
}

bool terrain_streamer::reshape(glm::dvec2 const &Min, glm::dvec2 const &Max, function_ref<bool(double X, double Z, float &Height)> const Shaper)
{
	bool changed{false};
	for (auto *chunk : chunks_in(Min, Max, true))
	{
		auto const &current{chunk->data()};
		auto const shaped{(current.base.empty() || false == m_touchup) ? reshape_ground(*chunk, Min, Max, Shaper) : reshape_seen(*chunk, Min, Max, Shaper)};
		if (shaped)
			changed = true;
	}
	return changed;
}

bool terrain_streamer::reshape_ground(editor_terrain &Chunk, glm::dvec2 const &Min, glm::dvec2 const &Max, function_ref<bool(double X, double Z, float &Height)> const Shaper)
{
	auto const &current{Chunk.data()};
	auto const low{current.corner()};
	auto const step{current.spacing()};
	auto const [firstX, lastX]{index_range(low.x, step, current.side(), Min.x, Max.x)};
	auto const [firstZ, lastZ]{index_range(low.y, step, current.side(), Min.y, Max.y)};
	if (firstX > lastX || firstZ > lastZ)
		return false;
	// a copy is shaped, and taken only if anything changed
	auto heights{current.base.empty() ? current.heights : current.base};
	bool shaped{false};
	for (int iz = firstZ; iz <= lastZ; ++iz)
		for (int ix = firstX; ix <= lastX; ++ix)
			shaped |= Shaper(low.x + ix * step, low.y + iz * step, heights[static_cast<std::size_t>(iz) * current.side() + ix]);
	if (false == shaped)
		return false;
	remember(Chunk);
	auto &data{Chunk.edit(true, false)};
	(data.base.empty() ? data.heights : data.base) = std::move(heights);
	note_origin(data, Min, Max);
	if (false == data.base.empty())
		apply_modifiers(Chunk, Min, Max);
	return true;
}

bool terrain_streamer::reshape_seen(editor_terrain &Chunk, glm::dvec2 const &Min, glm::dvec2 const &Max, function_ref<bool(double X, double Z, float &Height)> const Shaper)
{
	auto const &current{Chunk.data()};
	auto const low{current.corner()};
	auto const step{current.spacing()};
	auto const [firstX, lastX]{index_range(low.x, step, current.side(), Min.x, Max.x)};
	auto const [firstZ, lastZ]{index_range(low.y, step, current.side(), Min.y, Max.y)};
	if (firstX > lastX || firstZ > lastZ)
		return false;
	// the terrain as it's seen is shaped. where a modifier shapes the ground (or a touch-up is there already) the change
	// is a touch-up over it, elsewhere it's the ground under the modifiers, which may then reach further
	auto heights{current.heights};
	auto base{current.base};
	auto adjust{current.adjust.empty() ? std::vector<float>(heights.size(), 0.f) : current.adjust};
	bool shaped{false};
	bool touched{false};
	for (int iz = firstZ; iz <= lastZ; ++iz)
		for (int ix = firstX; ix <= lastX; ++ix)
		{
			auto const index{static_cast<std::size_t>(iz) * current.side() + ix};
			auto height{heights[index]};
			if (false == Shaper(low.x + ix * step, low.y + iz * step, height))
				continue;
			shaped = true;
			auto const change{height - heights[index]};
			if (auto const shapedbymodifier{std::abs(heights[index] - adjust[index] - base[index]) > 0.0005f}; shapedbymodifier || adjust[index] != 0.f)
			{
				adjust[index] += change;
				touched = true;
			}
			else
				base[index] += change;
			heights[index] = height;
		}
	if (false == shaped)
		return false;
	remember(Chunk);
	auto &data{Chunk.edit(true, false)};
	data.base = std::move(base);
	note_origin(data, Min, Max);
	if (touched)
		data.adjust = std::move(adjust);
	data.heights = std::move(heights);
	apply_modifiers(Chunk, Min, Max);
	return true;
}

bool terrain_streamer::restore_stitching(double X, double Z, double Radius, double Amount)
{
	if (Radius <= 0.0 || Amount <= 0.0)
		return false;
	glm::dvec2 const low{X - Radius, Z - Radius};
	glm::dvec2 const high{X + Radius, Z + Radius};
	bool changed{false};
	for (auto *chunk : chunks_in(low, high, false))
	{
		auto const &current{chunk->data()};
		if (current.adjust.empty())
			continue;
		auto const corner{current.corner()};
		auto const step{current.spacing()};
		auto const [firstX, lastX]{index_range(corner.x, step, current.side(), low.x, high.x)};
		auto const [firstZ, lastZ]{index_range(corner.y, step, current.side(), low.y, high.y)};
		auto adjust{current.adjust};
		bool restored{false};
		for (int iz = firstZ; iz <= lastZ; ++iz)
			for (int ix = firstX; ix <= lastX; ++ix)
			{
				auto const vx{corner.x + ix * step};
				auto const vz{corner.y + iz * step};
				auto const distance{std::sqrt((vx - X) * (vx - X) + (vz - Z) * (vz - Z))};
				restored |= fade_touchup(adjust[static_cast<std::size_t>(iz) * current.side() + ix], distance, Radius, Amount);
			}
		if (false == restored)
			continue;
		remember(*chunk);
		auto &data{chunk->edit(true, false)};
		if (std::ranges::all_of(adjust, [](float const Value) { return Value == 0.f; }))
			data.adjust.clear();
		else
			data.adjust = std::move(adjust);
		apply_modifiers(*chunk, low, high);
		changed = true;
	}
	return changed;
}

std::size_t terrain_streamer::touched_up() const
{
	std::size_t count{0};
	for (auto const &[key, chunk] : m_chunks)
	{
		auto const &adjust{chunk->data().adjust};
		count += static_cast<std::size_t>(std::ranges::count_if(adjust, [](float const Value) { return Value != 0.f; }));
	}
	return count;
}

bool terrain_streamer::sculpt(double X, double Z, double Radius, double Strength)
{
	if (Radius <= 0.0)
		return false;
	return reshape(glm::dvec2{X - Radius, Z - Radius}, glm::dvec2{X + Radius, Z + Radius}, [X, Z, Radius, Strength](double const Vx, double const Vz, float &Height) {
		auto const distance{std::sqrt((Vx - X) * (Vx - X) + (Vz - Z) * (Vz - Z))};
		if (distance > Radius)
			return false;
		Height += static_cast<float>(Strength * falloff(distance, Radius));
		return true;
	});
}

bool terrain_streamer::smooth(double X, double Z, double Radius, double Amount)
{
	if (Radius <= 0.0 || Amount <= 0.0)
		return false;
	glm::dvec2 const low{X - Radius, Z - Radius};
	glm::dvec2 const high{X + Radius, Z + Radius};
	// every chunk the brush touches is smoothed from the same ground, so the edges they share stay together
	std::vector<std::pair<editor_terrain const *, std::vector<float>>> before;
	for (auto *chunk : chunks_in(low - glm::dvec2{6.0}, high + glm::dvec2{6.0}, false))
		before.emplace_back(chunk, (chunk->data().base.empty() || m_touchup) ? chunk->heights() : chunk->data().base);
	auto const ground = [&](double const Gx, double const Gz, double const Fallback) {
		for (auto const &[entryFirst, entrySecond] : before)
			if (entryFirst->contains(Gx, Gz))
				return entryFirst->height_in(entrySecond, Gx, Gz);
		return Fallback;
	};
	auto const finest{std::accumulate(before.begin(), before.end(), heightmap::chunk_size, [](double Value, auto const &Entry) { return std::min(Value, Entry.first->data().spacing()); })};
	return reshape(low, high, [X, Z, Radius, Amount, finest, &ground](double const Vx, double const Vz, float &Height) {
		auto const distance{std::sqrt((Vx - X) * (Vx - X) + (Vz - Z) * (Vz - Z))};
		if (distance > Radius)
			return false;
		auto const own{static_cast<double>(Height)};
		auto const step{finest};
		// the neighbours a cell away, read from the ground as it was before the stroke, whichever chunk holds them
		auto const average{(ground(Vx - step, Vz, own) + ground(Vx + step, Vz, own) + ground(Vx, Vz - step, own) + ground(Vx, Vz + step, own) + own * 4.0) / 8.0};
		auto const smoothed{own + (average - own) * std::min(1.0, Amount * falloff(distance, Radius))};
		if (std::abs(smoothed - own) < 1e-5)
			return false;
		Height = static_cast<float>(smoothed);
		return true;
	});
}

bool terrain_streamer::level(double X, double Z, double Radius, double Target, double Amount, int const Mode)
{
	if (Radius <= 0.0 || Amount <= 0.0)
		return false;
	return reshape(glm::dvec2{X - Radius, Z - Radius}, glm::dvec2{X + Radius, Z + Radius}, [X, Z, Radius, Target, Amount, Mode](double const Vx, double const Vz, float &Height) {
		auto const distance{std::sqrt((Vx - X) * (Vx - X) + (Vz - Z) * (Vz - Z))};
		if (distance > Radius)
			return false;
		auto const own{static_cast<double>(Height)};
		if ((Mode == 1 && own >= Target) || (Mode == 2 && own <= Target))
			return false;
		// the middle of the brush gets there, the rim follows less; what's within the step of the stored heights is there already
		auto const levelled{own + (Target - own) * std::min(1.0, Amount * falloff(distance, Radius))};
		auto const result{std::abs(Target - levelled) < heightmap::height_step ? Target : levelled};
		if (std::abs(result - own) < 1e-5)
			return false;
		Height = static_cast<float>(result);
		return true;
	});
}

bool terrain_streamer::paint(double X, double Z, double Radius, double Strength, std::uint16_t Layer)
{
	if (Radius <= 0.0 || Strength <= 0.0)
		return false;
	return paint_area(glm::dvec2{X - Radius, Z - Radius}, glm::dvec2{X + Radius, Z + Radius}, Layer, false, [X, Z, Radius, Strength](double const Px, double const Pz) {
		auto const distance{std::sqrt((Px - X) * (Px - X) + (Pz - Z) * (Pz - Z))};
		return distance > Radius ? 0.0 : Strength * falloff(distance, Radius);
	});
}


bool terrain_streamer::fill(std::vector<glm::dvec2> const &Outline, double Feather, std::uint16_t Layer, double Strength)
{
	return fill(Outline, Feather, Layer, Strength, 0.0, 4.0);
}

bool terrain_streamer::fill(std::vector<glm::dvec2> const &Outline, double Feather, std::uint16_t Layer, double Strength, double Noise, double NoiseScale)
{
	if (Outline.size() < 3 || Strength <= 0.0)
		return false;
	Feather = std::max(0.0, Feather);
	Noise = std::max(0.0, Noise);
	glm::dvec2 low{std::numeric_limits<double>::max()};
	glm::dvec2 high{-std::numeric_limits<double>::max()};
	for (auto const &point : Outline)
	{
		low = glm::min(low, point);
		high = glm::max(high, point);
	}
	// the blend runs across the outline, half of it inside
	auto const margin{Feather * 0.5};
	auto const reach{margin + Noise};
	return paint_area(low - glm::dvec2{reach}, high + glm::dvec2{reach}, Layer, true, [&Outline, Feather, Noise, NoiseScale, Strength](double const Px, double const Pz) {
		return fillStrength(Outline, Feather, Noise, NoiseScale, Strength, Px, Pz);
	});
}

namespace
{

// the slot of the material Layer in the paint of the chunk, made for it when there's none; -1 when there's no room for another
int paint_slot(heightmap::chunk_data &Data, std::uint16_t const Layer, int const Samples)
{
	auto slot{Data.slot_of(Layer)};
	if (slot >= 0)
		return slot;
	Data.compact_layers();
	Data.ensure_paint(Samples);
	auto const count{Data.layer_count()};
	if (count >= heightmap::max_chunk_layers)
	{
		WriteLog(std::format("Editor: chunk {},{} has {} materials already, no room for another", Data.key.first, Data.key.second, count),
		         logtype::generic);
		return -1;
	}
	slot = static_cast<int>(count);
	Data.layers[slot] = Layer;
	Data.weights.resize(Data.weights.size() + static_cast<std::size_t>(Samples + 1) * (Samples + 1), 0);
	return slot;
}

// the weight of the slot at the sample taken Amount of the way to 255, the other layers giving way; false when it's there already
bool paint_sample(heightmap::chunk_data &Data, int const Slot, std::size_t const Plane, std::size_t const Sample, double const Amount)
{
	auto const count{Data.layer_count()};
	auto &own{Data.weights[Slot * Plane + Sample]};
	auto const target{static_cast<int>(std::lround(own + (255 - own) * Amount))};
	if (target == own)
		return false;
	// the other layers give way in proportion to what they have, the weights still adding up to 255
	auto const others{255 - static_cast<int>(own)};
	auto const left{255 - target};
	int given{0};
	for (std::size_t other = 0; other < count; ++other)
	{
		if (static_cast<int>(other) == Slot)
			continue;
		auto &weight{Data.weights[other * Plane + Sample]};
		auto const scaled{others > 0 ? static_cast<int>(weight) * left / others : 0};
		weight = static_cast<std::uint8_t>(scaled);
		given += scaled;
	}
	own = static_cast<std::uint8_t>(255 - given);
	return true;
}

} // namespace

bool terrain_streamer::paint_area(glm::dvec2 const &Min, glm::dvec2 const &Max, std::uint16_t const Layer, bool const Load, function_ref<double(double X, double Z)> const Amount)
{
	bool changed{false};
	for (auto *chunk : chunks_in(Min, Max, Load))
		if (paint_chunk(*chunk, Min, Max, Layer, Amount))
			changed = true;
	return changed;
}

bool terrain_streamer::paint_chunk(editor_terrain &Chunk, glm::dvec2 const &Min, glm::dvec2 const &Max, std::uint16_t const Layer, function_ref<double(double X, double Z)> const Amount)
{
	auto const &current{Chunk.data()};
	auto const samples{current.paint > 0 ? current.paint : heightmap::default_paint_samples};
	auto const step{heightmap::chunk_size / samples};
	auto const low{current.corner()};
	auto const [firstX, lastX]{index_range(low.x, step, samples + 1, Min.x, Max.x)};
	auto const [firstZ, lastZ]{index_range(low.y, step, samples + 1, Min.y, Max.y)};
	if (firstX > lastX || firstZ > lastZ)
		return false;
	if (current.paint <= 0 && current.layers[0] == Layer)
		return false; // the chunk is all of this material already
	auto data{std::make_shared<heightmap::chunk_data>(current)};
	data->ensure_paint(samples);
	auto const slot{paint_slot(*data, Layer, samples)};
	if (slot < 0)
		return false;
	auto const plane{static_cast<std::size_t>(samples + 1) * (samples + 1)};
	bool painted{false};
	for (int iz = firstZ; iz <= lastZ; ++iz)
		for (int ix = firstX; ix <= lastX; ++ix)
		{
			auto const amount{std::clamp(Amount(low.x + ix * step, low.y + iz * step), 0.0, 1.0)};
			if (amount <= 0.0)
				continue;
			auto const sample{static_cast<std::size_t>(iz) * (samples + 1) + ix};
			if (paint_sample(*data, slot, plane, sample, amount))
				painted = true;
		}
	if (false == painted)
		return false;
	data->compact_layers();
	remember(Chunk);
	Chunk.replace(std::move(data), false, true);
	return true;
}

namespace
{
// true if the point lies within the outline (x, z)
bool inside_outline(std::vector<glm::dvec2> const &Outline, double const X, double const Z)
{
	bool inside{false};
	for (std::size_t i = 0, j = Outline.size() - 1; i < Outline.size(); j = i++)
	{
		auto const &a{Outline[i]};
		auto const &b{Outline[j]};
		if ((a.y > Z) != (b.y > Z) && X < (b.x - a.x) * (Z - a.y) / (b.y - a.y) + a.x)
			inside = !inside;
	}
	return inside;
}

std::pair<glm::dvec2, glm::dvec2> outline_bounds(std::vector<glm::dvec2> const &Outline)
{
	glm::dvec2 low{std::numeric_limits<double>::max()};
	glm::dvec2 high{-std::numeric_limits<double>::max()};
	for (auto const &point : Outline)
	{
		low = glm::min(low, point);
		high = glm::max(high, point);
	}
	return {low, high};
}
} // namespace

bool terrain_streamer::cut(double X, double Z, double Radius, bool Cut)
{
	if (Radius <= 0.0)
		return false;
	return cut_area(glm::dvec2{X - Radius, Z - Radius}, glm::dvec2{X + Radius, Z + Radius}, Cut, false,
	                [X, Z, Radius](double const Px, double const Pz) { return (Px - X) * (Px - X) + (Pz - Z) * (Pz - Z) <= Radius * Radius; });
}

bool terrain_streamer::cut(std::vector<glm::dvec2> const &Outline, bool Cut)
{
	if (Outline.size() < 3)
		return false;
	auto const [low, high]{outline_bounds(Outline)};
	return cut_area(low, high, Cut, true, [&Outline](double const Px, double const Pz) { return inside_outline(Outline, Px, Pz); });
}

bool terrain_streamer::cut_field(std::vector<glm::dvec2> const &Outline, bool const Cut)
{
	if (Outline.size() < 3)
		return false;
	auto const [low, high]{outline_bounds(Outline)};
	auto const inside = [&Outline](double const Px, double const Pz) { return inside_outline(Outline, Px, Pz); };
	if (cut_area(low, high, Cut, true, inside, kFieldHole) || Cut)
		return true;
	return cut_area(low, high, false, true, inside); // cut before the holes of the fields were marked: all of it
}

bool terrain_streamer::cut_area(glm::dvec2 const &Min, glm::dvec2 const &Max, bool const Cut, bool const Load, function_ref<bool(double X, double Z)> const Inside,
                                std::uint8_t const Mark)
{
	bool changed{false};
	for (auto *chunk : chunks_in(Min, Max, Load))
		if (cutChunk(*chunk, Min, Max, Cut, Inside, Mark))
			changed = true;
	return changed;
}

bool terrain_streamer::cutChunk(editor_terrain &Chunk, glm::dvec2 const &Min, glm::dvec2 const &Max, bool const Cut, function_ref<bool(double X, double Z)> const Inside,
                                std::uint8_t const Mark)
{
	auto const &current{Chunk.data()};
	if (false == Cut && false == current.has_holes())
		return false; // nothing to close
	auto data{std::make_shared<heightmap::chunk_data>(current)};
	data->ensure_holes();
	auto const step{heightmap::chunk_size / data->holes};
	auto const low{data->corner()};
	auto const [xFirst, xLast]{index_range(low.x, step, data->holes + 1, Min.x, Max.x)};
	auto const [zFirst, zLast]{index_range(low.y, step, data->holes + 1, Min.y, Max.y)};
	std::uint8_t const value{Cut ? Mark : std::uint8_t{0}};
	auto const marked{Mark != 255};
	bool touched{false};
	for (int iz = zFirst; iz <= zLast; ++iz)
		for (int ix = xFirst; ix <= xLast; ++ix)
		{
			auto &sample{data->hole_mask[static_cast<std::size_t>(iz) * (data->holes + 1) + ix]};
			// a marked cut leaves the holes there are as they are, a marked close closes its own only; the holes cut by hand (the
			// Holes tool, the Fill section) leave the holes of the fields as they are both ways: a field is closed only by giving
			// it back, and its mesh never stands over closed ground
			if (auto const kept{holeKept(marked, Cut, sample, Mark, kFieldHole)}; sample == value || kept || false == Inside(low.x + ix * step, low.y + iz * step))
				continue;
			sample = value;
			touched = true;
		}
	if (false == touched)
		return false;
	data->compact_holes();
	remember(Chunk);
	// the mesh leaves the cells cut out entirely, the material cuts the rest
	Chunk.replace(std::move(data), true, true);
	return true;
}

bool terrain_streamer::grass(double X, double Z, double Radius, double Strength, std::uint16_t Kind, bool Erase)
{
	if (Radius <= 0.0 || Strength <= 0.0)
		return false;
	return grass_area(glm::dvec2{X - Radius, Z - Radius}, glm::dvec2{X + Radius, Z + Radius}, Kind, Erase, false, [X, Z, Radius, Strength](double const Px, double const Pz) {
		auto const distance{std::sqrt((Px - X) * (Px - X) + (Pz - Z) * (Pz - Z))};
		return distance > Radius ? 0.0 : Strength * falloff(distance, Radius);
	});
}

bool terrain_streamer::grass(std::vector<glm::dvec2> const &Outline, std::uint16_t Kind, bool Erase)
{
	if (Outline.size() < 3)
		return false;
	auto const [low, high]{outline_bounds(Outline)};
	return grass_area(low, high, Kind, Erase, true, [&Outline](double const Px, double const Pz) { return inside_outline(Outline, Px, Pz) ? 1.0 : 0.0; });
}

bool terrain_streamer::grass_area(glm::dvec2 const &Min, glm::dvec2 const &Max, std::uint16_t const Kind, bool const Erase, bool const Load, function_ref<double(double X, double Z)> const Amount)
{
	if (false == Erase && Kind >= m_manifest.grass.size())
		return false;
	bool changed{false};
	for (auto *chunk : chunks_in(Min, Max, Load))
		if (grassChunk(*chunk, Min, Max, Kind, Erase, Amount))
			changed = true;
	return changed;
}

bool terrain_streamer::grassChunk(editor_terrain &Chunk, glm::dvec2 const &Min, glm::dvec2 const &Max, std::uint16_t const Kind, bool const Erase, function_ref<double(double X, double Z)> const Amount)
{
	auto const &current{Chunk.data()};
	if (Erase && current.grass_count() == 0)
		return false; // nothing to take away
	auto data{std::make_shared<heightmap::chunk_data>(current)};
	data->ensure_grass();
	auto const samples{data->grass};
	auto const plane{static_cast<std::size_t>(samples + 1) * (samples + 1)};
	grass_window window;
	window.step = heightmap::chunk_size / samples;
	window.low = data->corner();
	window.samples = samples;
	window.xs = index_range(window.low.x, window.step, samples + 1, Min.x, Max.x);
	window.zs = index_range(window.low.y, window.step, samples + 1, Min.y, Max.y);
	int slot{-1};
	if (false == Erase)
	{
		slot = data->grass_slot_of(Kind);
		// a chunk the grass doesn't reach, only its rectangle, takes no slot and isn't told to have no room for one
		if (slot < 0 && false == grass_reaches(window, Amount))
			return false;
		if (slot < 0)
			slot = take_grass_slot(*data, Kind, plane);
		if (slot < 0)
			return false;
	}
	if (false == paint_grass(*data, window, slot, Erase, Amount))
		return false;
	data->compact_grass();
	remember(Chunk);
	Chunk.replace(std::move(data), false, false, true);
	return true;
}

bool terrain_streamer::PaintChunk(chunk_key const &Key, std::uint16_t const Layer, function_ref<double(double X, double Z)> const Amount)
{
	auto *painted{chunk(Key, true)};
	auto const low{heightmap::chunk_corner(Key)};
	return painted != nullptr && paint_chunk(*painted, low, low + heightmap::chunk_size, Layer, Amount);
}

void terrain_streamer::CoverChunk(chunk_key const &Key, heightmap::chunk_ptr Data)
{
	auto *covered{chunk(Key, true)};
	if (covered == nullptr)
		return;
	remember(*covered);
	covered->replace(std::move(Data), false, true, true);
}

bool terrain_streamer::GrassChunk(chunk_key const &Key, std::uint16_t const Kind, bool const Erase, function_ref<double(double X, double Z)> const Amount)
{
	auto *grown{chunk(Key, true)};
	auto const low{heightmap::chunk_corner(Key)};
	return grown != nullptr && (Erase || Kind < m_manifest.grass.size()) && grassChunk(*grown, low, low + heightmap::chunk_size, Kind, Erase, Amount);
}

std::uint16_t terrain_streamer::add_grass_kind(heightmap::grass_def Kind)
{
	remember_manifest();
	m_manifest.grass.push_back(std::move(Kind));
	m_manifestchanged = true;
	return static_cast<std::uint16_t>(m_manifest.grass.size() - 1);
}

void terrain_streamer::grass_kind(std::uint16_t const Index, heightmap::grass_def Kind)
{
	if (Index >= m_manifest.grass.size())
		return;
	remember_manifest();
	m_manifest.grass[Index] = std::move(Kind);
	m_manifestchanged = true;
	forgetFarGrass();
}

void terrain_streamer::forgetFarGrass() const
{
	for (auto const &[key, chunk] : m_chunks)
		chunk->m_grassedversion = 0;
}

std::uint16_t terrain_streamer::layer(std::string const &Material, float const Size, float const Rotation)
{
	for (std::size_t i = 0; i < m_manifest.layers.size(); ++i)
		if (m_manifest.layers[i].material == Material && (Size <= 0.f || m_manifest.layers[i].size == Size) && m_manifest.layers[i].rotation == Rotation)
			return static_cast<std::uint16_t>(i);
	remember_manifest();
	m_manifest.layers.emplace_back(Material, std::max(0.f, Size), Rotation);
	m_manifestchanged = true;
	return static_cast<std::uint16_t>(m_manifest.layers.size() - 1);
}

void terrain_streamer::layer_size(std::uint16_t const Layer, float const Size)
{
	if (Layer >= m_manifest.layers.size() || m_manifest.layers[Layer].size == Size)
		return;
	remember_manifest();
	m_manifest.layers[Layer].size = std::max(0.f, Size);
	m_manifestchanged = true;
	// the materials of the chunks using it are made again
	for (auto const &[key, chunk] : m_chunks)
		if (chunk->data().slot_of(Layer) >= 0)
			chunk->m_paintedversion = 0;
}

void terrain_streamer::layer_rotation(std::uint16_t const Layer, float Rotation)
{
	Rotation = static_cast<float>(std::remainder(static_cast<double>(Rotation), 360.0));
	if (Layer >= m_manifest.layers.size() || m_manifest.layers[Layer].rotation == Rotation)
		return;
	remember_manifest();
	m_manifest.layers[Layer].rotation = Rotation;
	m_manifestchanged = true;
	for (auto const &[key, chunk] : m_chunks)
		if (chunk->data().slot_of(Layer) >= 0 || (Layer == 0 && chunk->data().layer_count() == 0))
			chunk->m_paintedversion = 0;
}

void terrain_streamer::layer_material(std::uint16_t const Layer, std::string_view const Material)
{
	if (Layer >= m_manifest.layers.size() || Material.empty() || m_manifest.layers[Layer].material == Material)
		return;
	remember_manifest();
	m_manifest.layers[Layer].material = Material;
	m_manifestchanged = true;
	m_palette.erase(Layer);
	for (auto const &[key, chunk] : m_chunks)
		if (chunk->data().slot_of(Layer) >= 0 || (Layer == 0 && chunk->data().layer_count() == 0))
			chunk->m_paintedversion = 0;
}

void terrain_streamer::compress(bool const State)
{
	if (m_manifest.compress == State)
		return;
	m_manifest.compress = State;
	m_manifestchanged = true;
}

void terrain_streamer::default_spacing(float const Spacing)
{
	auto const spacing{heightmap::valid_spacing(Spacing)};
	if (m_manifest.spacing == spacing)
		return;
	m_manifest.spacing = spacing;
	m_manifestchanged = true;
}

void terrain_streamer::water(std::vector<heightmap::water_body> Water)
{
	remember_manifest();
	m_manifest.water = std::move(Water);
	m_manifestchanged = true;
	m_waterchanged = true;
}

void terrain_streamer::water_material(std::string_view const Material)
{
	if (Material.empty() || Material == m_manifest.water_material)
		return;
	remember_manifest();
	m_manifest.water_material = Material;
	m_manifestchanged = true;
	m_waterchanged = true;
}

std::vector<std::pair<glm::dvec2, glm::dvec2>> terrain_streamer::modifier_bounds() const
{
	std::vector<std::pair<glm::dvec2, glm::dvec2>> result;
	result.reserve(m_manifest.modifiers.size());
	for (auto const &modifier : m_manifest.modifiers)
		result.push_back(modifier.bounds());
	return result;
}

void terrain_streamer::apply_modifiers(editor_terrain &Chunk, glm::dvec2 const &Min, glm::dvec2 const &Max)
{
	apply_modifiers(Chunk, Min, Max, modifier_bounds());
}

namespace
{

// the effects of the modifiers on a point of the ground: the same for any order of the modifiers. within the formation of
// a track its formation, of the nearest one where two overlap; elsewhere the slopes, the highest fill and the lowest cut
struct modifier_effects
{
	std::optional<heightmap::modifier_shape::effect> bed;
	std::optional<heightmap::modifier_shape::effect> fill;
	std::optional<heightmap::modifier_shape::effect> cut;

	void take(heightmap::modifier_shape::effect const &Effect, double const Ground)
	{
		if (Effect.outside <= 0.0)
		{
			if (false == bed.has_value() || Effect.distance < bed->distance)
				bed = Effect;
		}
		else if (Effect.height > Ground)
		{
			if (false == fill.has_value() || Effect.height > fill->height)
				fill = Effect;
		}
		else if (Effect.height < Ground && (false == cut.has_value() || Effect.height < cut->height))
			cut = Effect;
	}
	// the height they give the ground, the nearer of the fill and the cut where both reach
	double height(double const Ground) const
	{
		auto result{Ground};
		if (bed.has_value())
			result = bed->height;
		else if (fill.has_value() && cut.has_value())
			result = fill->outside <= cut->outside ? fill->height : cut->height;
		else if (fill.has_value())
			result = fill->height;
		else if (cut.has_value())
			result = cut->height;
		return result;
	}
};

// the height the modifiers give the ground at the point
double modified_height(std::vector<heightmap::modifier_shape> const &Shapes, double const X, double const Z, double const Ground)
{
	modifier_effects effects;
	for (auto const &shape : Shapes)
	{
		auto const effect{shape.evaluate(X, Z, Ground)};
		if (false == effect.has_value())
			continue;
		effects.take(*effect, Ground);
	}
	return effects.height(Ground);
}

} // namespace

std::optional<std::vector<heightmap::modifier_shape>> terrain_streamer::modifiers_reaching(glm::dvec2 const &Low, glm::dvec2 const &High, glm::dvec2 const &Min, glm::dvec2 const &Max, std::vector<std::pair<glm::dvec2, glm::dvec2>> const &Bounds) const
{
	auto const &low{Low};
	auto const &high{High};
	std::vector<heightmap::modifier_shape> shapes;
	bool reachesany{false};
	for (std::size_t i = 0; i < m_manifest.modifiers.size(); ++i)
	{
		// the shape of a modifier far away isn't worth making
		auto const &[from, to]{Bounds[i]};
		if (to.x < low.x || from.x > high.x || to.y < low.y || from.y > high.y)
			continue;
		heightmap::modifier_shape shape{m_manifest.modifiers[i]};
		if (false == shape.reaches(low, high))
			continue;
		reachesany = true;
		if (shape.reaches(Min, Max))
			shapes.push_back(std::move(shape));
	}
	if (false == reachesany)
		return std::nullopt;
	return shapes;
}

void terrain_streamer::drop_modifiers(editor_terrain &Chunk)
{
	// no modifier reaches the chunk (any more): its own heights are what's left, with the touch-ups made over the modifiers
	if (Chunk.data().base.empty())
		return;
	remember(Chunk);
	auto &data{Chunk.edit(true, false)};
	data.heights = std::move(data.base);
	if (data.adjust.size() == data.heights.size())
		for (std::size_t index = 0; index < data.heights.size(); ++index)
			data.heights[index] += data.adjust[index];
	data.base.clear();
	data.adjust.clear();
}

void terrain_streamer::apply_modifiers(editor_terrain &Chunk, glm::dvec2 const &Min, glm::dvec2 const &Max, std::vector<std::pair<glm::dvec2, glm::dvec2>> const &Bounds)
{
	auto const &current{Chunk.data()};
	auto const low{current.corner()};
	auto const high{low + glm::dvec2{heightmap::chunk_size}};
	auto const reaching{modifiers_reaching(low, high, Min, Max, Bounds)};
	if (false == reaching.has_value())
	{
		drop_modifiers(Chunk);
		return;
	}
	auto const &shapes{*reaching};
	remember(Chunk);
	auto &data{Chunk.edit(true, false)};
	if (data.base.empty())
	{
		data.base = data.heights;
		data.adjust.clear();
	}
	auto const touchups{data.adjust.size() == data.heights.size()};
	auto const step{data.spacing()};
	auto const [firstX, lastX]{index_range(low.x, step, data.side(), std::max(Min.x, low.x), std::min(Max.x, high.x))};
	auto const [firstZ, lastZ]{index_range(low.y, step, data.side(), std::max(Min.y, low.y), std::min(Max.y, high.y))};
	for (int iz = firstZ; iz <= lastZ; ++iz)
		for (int ix = firstX; ix <= lastX; ++ix)
		{
			auto const index{static_cast<std::size_t>(iz) * data.side() + ix};
			auto const ground{static_cast<double>(data.base[index])};
			auto const height{modified_height(shapes, low.x + ix * step, low.y + iz * step, ground)};
			data.heights[index] = static_cast<float>(touchups ? height + data.adjust[index] : height);
		}
}

void terrain_streamer::apply_modifiers(glm::dvec2 const &Min, glm::dvec2 const &Max)
{
	auto const bounds{modifier_bounds()};
	for (auto *chunk : chunks_in(Min, Max, true))
		apply_modifiers(*chunk, Min, Max, bounds);
}

void terrain_streamer::modifiers(std::vector<heightmap::modifier> Modifiers)
{
	if (Modifiers.empty())
		return;
	remember_manifest();
	std::vector<std::pair<glm::dvec2, glm::dvec2>> areas;
	for (auto &modifier : Modifiers)
	{
		auto bounds{modifier.bounds()};
		if (auto const existing{std::ranges::find_if(m_manifest.modifiers, [&](heightmap::modifier const &Item) { return Item.name == modifier.name; })}; existing != m_manifest.modifiers.end())
		{
			auto const [oldLow, oldHigh]{existing->bounds()};
			bounds.first = glm::min(bounds.first, oldLow);
			bounds.second = glm::max(bounds.second, oldHigh);
			*existing = std::move(modifier);
		}
		else
			m_manifest.modifiers.push_back(std::move(modifier));
		areas.push_back(bounds);
	}
	m_manifestchanged = true;
	// every chunk reached, once, whole
	std::vector<editor_terrain *> chunks;
	for (auto const &[from, to] : areas)
		for (auto *chunk : chunks_in(from, to, true))
			chunks.push_back(chunk);
	std::ranges::sort(chunks);
	chunks.erase(std::ranges::unique(chunks).begin(), chunks.end());
	auto const bounds{modifier_bounds()};
	for (auto *chunk : chunks)
	{
		auto const low{chunk->data().corner()};
		apply_modifiers(*chunk, low, low + glm::dvec2{heightmap::chunk_size}, bounds);
	}
}

void terrain_streamer::modifier(heightmap::modifier Modifier)
{
	remember_manifest();
	auto [low, high]{Modifier.bounds()};
	if (auto const existing{std::ranges::find_if(m_manifest.modifiers, [&](heightmap::modifier const &Item) { return Item.name == Modifier.name; })}; existing != m_manifest.modifiers.end())
	{
		// the ground it changed before is led anew as well
		auto const [oldLow, oldHigh]{existing->bounds()};
		low = glm::min(low, oldLow);
		high = glm::max(high, oldHigh);
		*existing = std::move(Modifier);
	}
	else
		m_manifest.modifiers.push_back(std::move(Modifier));
	m_manifestchanged = true;
	apply_modifiers(low, high);
}

std::size_t terrain_streamer::drop_modifiers(std::string const &Prefix)
{
	auto &list{m_manifest.modifiers};
	auto const matches = [&Prefix](heightmap::modifier const &Item) { return Item.name.rfind(Prefix, 0) == 0; };
	auto const count{static_cast<std::size_t>(std::ranges::count_if(list, matches))};
	if (count == 0)
		return 0;
	remember_manifest();
	std::erase_if(list, matches);
	m_manifestchanged = true;
	return count;
}

bool terrain_streamer::remove_modifier(std::string const &Name)
{
	auto const existing{std::ranges::find_if(m_manifest.modifiers, [&](heightmap::modifier const &Item) { return Item.name == Name; })};
	if (existing == m_manifest.modifiers.end())
		return false;
	remember_manifest();
	auto const [low, high]{existing->bounds()};
	m_manifest.modifiers.erase(existing);
	m_manifestchanged = true;
	apply_modifiers(low, high);
	return true;
}

void terrain_streamer::rename_modifiers(std::map<std::string, std::string, std::less<>> const &Names)
{
	if (Names.empty())
		return;
	remember_manifest();
	for (auto &item : m_manifest.modifiers)
		if (auto const found{Names.find(item.name)}; found != Names.end())
			item.name = found->second;
	m_manifestchanged = true;
}

std::size_t terrain_streamer::remove_modifiers(std::vector<std::string> const &Names)
{
	std::unordered_set<std::string, string_hash, std::equal_to<>> const names(Names.begin(), Names.end());
	auto &list{m_manifest.modifiers};
	auto const matches = [&names](heightmap::modifier const &Item) { return names.contains(Item.name); };
	std::vector<std::pair<glm::dvec2, glm::dvec2>> areas;
	for (auto const &item : list)
		if (matches(item))
			areas.push_back(item.bounds());
	if (areas.empty())
		return 0;
	remember_manifest();
	std::erase_if(list, matches);
	m_manifestchanged = true;
	// one by one, the thousands of a terrain made for another version of the scenery took minutes of the terrain led anew each time
	std::unordered_map<editor_terrain *, std::pair<glm::dvec2, glm::dvec2>> reached;
	for (auto const &[from, to] : areas)
		for (auto *chunk : chunks_in(from, to, true))
		{
			auto const [found, fresh]{reached.try_emplace(chunk, from, to)};
			if (false == fresh)
			{
				found->second.first = glm::min(found->second.first, from);
				found->second.second = glm::max(found->second.second, to);
			}
		}
	auto const bounds{modifier_bounds()};
	for (auto const &[chunk, area] : reached)
		apply_modifiers(*chunk, area.first, area.second, bounds);
	return areas.size();
}

bool terrain_streamer::bake_modifier(std::string const &Name)
{
	auto const existing{std::ranges::find_if(m_manifest.modifiers, [&](heightmap::modifier const &Item) { return Item.name == Name; })};
	if (existing == m_manifest.modifiers.end())
		return false;
	remember_manifest();
	auto const &baked{*existing};
	auto const [areaLow, areaHigh]{baked.bounds()};
	heightmap::modifier_shape const shape{baked};
	// the ground under the modifiers takes the shape this one gives it; the other modifiers and the touch-ups go on top
	for (auto *chunk : chunks_in(areaLow, areaHigh, true))
	{
		auto const &current{chunk->data()};
		if (current.base.empty())
			continue;
		auto const low{current.corner()};
		auto const step{current.spacing()};
		auto const [firstX, lastX]{index_range(low.x, step, current.side(), areaLow.x, areaHigh.x)};
		auto const [firstZ, lastZ]{index_range(low.y, step, current.side(), areaLow.y, areaHigh.y)};
		auto base{current.base};
		bool shaped{false};
		for (int iz = firstZ; iz <= lastZ; ++iz)
			for (int ix = firstX; ix <= lastX; ++ix)
				shaped |= shape.apply(low.x + ix * step, low.y + iz * step, base[static_cast<std::size_t>(iz) * current.side() + ix]);
		if (false == shaped)
			continue;
		remember(*chunk);
		auto &data{chunk->edit(true, false)};
		data.base = std::move(base);
		data.by_hand = true;
	}
	m_manifest.modifiers.erase(std::ranges::find_if(m_manifest.modifiers, [&](heightmap::modifier const &Item) { return Item.name == Name; }));
	m_manifestchanged = true;
	apply_modifiers(areaLow, areaHigh);
	return true;
}

bool terrain_streamer::modified() const
{
	if (m_manifestchanged || false == m_removed.empty())
		return true;
	return std::ranges::any_of(m_chunks, [](auto const &Entry) { return Entry.second->modified(); });
}

// undo

void terrain_streamer::begin_change()
{
	if (m_recording++ == 0)
		m_change = change();
}

terrain_streamer::change terrain_streamer::end_change()
{
	if (m_recording == 0)
		return change();
	if (--m_recording > 0)
		return change(); // the outer change goes on
	change result{std::move(m_change)};
	m_change = change();
	return result;
}

void terrain_streamer::remember(chunk_key const &Key, heightmap::chunk_ptr const &Data)
{
	if (m_recording > 0)
		m_change.chunks.try_emplace(Key, Data); // only the first state counts
}

void terrain_streamer::remember_manifest()
{
	if (m_recording == 0 || m_change.manifest)
		return;
	m_change.manifest = true;
	m_change.layers = m_manifest.layers;
	m_change.water = m_manifest.water;
	m_change.patches = m_manifest.patches;
	m_change.water_material = m_manifest.water_material;
	m_change.modifiers = m_manifest.modifiers;
	m_change.grass = m_manifest.grass;
}

terrain_streamer::change terrain_streamer::restore(change const &Change)
{
	change opposite;
	if (false == m_active)
		return opposite;
	for (auto const &[key, data] : Change.chunks)
	{
		auto *current{load_now(key)};
		opposite.chunks.try_emplace(key, current != nullptr ? current->shared() : nullptr);
		if (data == nullptr)
		{
			if (current != nullptr)
			{
				undraw(*current);
				m_chunks.erase(key);
				m_removed.insert(key);
				touch_neighbours(key);
			}
			continue;
		}
		if (current != nullptr)
		{
			current->replace(data, true, true, true);
		}
		else
		{
			auto chunk{std::make_unique<editor_terrain>(data)};
			chunk->m_modified = true;
			auto const [low, high]{std::ranges::minmax_element(chunk->heights())};
			auto const corner{data->corner()};
			chunk->m_low = {corner.x, *low, corner.y};
			chunk->m_high = {corner.x + heightmap::chunk_size, *high, corner.y + heightmap::chunk_size};
			m_chunks.emplace(key, std::move(chunk));
			m_removed.erase(key);
			m_loading.erase(key);
		}
		touch_neighbours(key);
	}
	if (Change.manifest)
	{
		opposite.manifest = true;
		opposite.layers = m_manifest.layers;
		opposite.water = m_manifest.water;
		opposite.patches = m_manifest.patches;
		opposite.water_material = m_manifest.water_material;
		opposite.modifiers = m_manifest.modifiers;
		opposite.grass = m_manifest.grass;
		auto const samelayers{std::ranges::equal(Change.layers, m_manifest.layers,
		                                 [](heightmap::layer_def const &A, heightmap::layer_def const &B) { return A.material == B.material && A.size == B.size && A.rotation == B.rotation; })};
		m_manifest.layers = Change.layers;
		m_manifest.modifiers = Change.modifiers;
		m_manifest.water = Change.water;
		m_manifest.patches = Change.patches;
		m_manifest.grass = Change.grass;
		forgetFarGrass();
		if (false == Change.water_material.empty())
			m_manifest.water_material = Change.water_material;
		m_manifestchanged = true;
		m_waterchanged = true;
		if (false == samelayers)
		{
			// the materials of the chunks are made anew from the palette as it was
			m_palette.clear();
			for (auto const &[key, chunk] : m_chunks)
				chunk->m_paintedversion = 0;
		}
	}
	return opposite;
}

bool terrain_streamer::save_refused() const
{
	if (m_manifesterror.empty())
		return false;
	// moved away by the user, nothing is lost with the terrain written anew
	std::error_code ec;
	return std::filesystem::exists(FileOnDisk(m_directory + "terrain.yaml"), ec) || (false == m_manifest.patches_file.empty() && std::filesystem::exists(FileOnDisk(m_directory + m_manifest.patches_file), ec));
}

bool terrain_streamer::save(std::string *Error)
{
	if (false == m_active)
		return true;
	auto const fail = [&](std::string const &Message) {
		if (Error != nullptr)
			*Error = Message;
		ErrorLog("Heightmap terrain: " + Message);
		return false;
	};
	std::error_code ec;
	// written over as it's named on the disk, not joined by a second one next to it
	if (auto const manifestpath{FileOnDisk(m_directory + "terrain.yaml")}; m_manifestchanged || modified() || false == std::filesystem::exists(manifestpath, ec))
	{
		if (save_refused())
			return fail("the description \"" + manifestpath + "\" couldn't be read when the scenery was loaded (" + m_manifesterror + "), so it isn't written over");
		// the description moved away may have named patches.txt, which is still here: the new one doesn't take its place
		auto const kept{false == m_manifesterror.empty() && m_manifest.patches_file.empty() && std::filesystem::exists(FileOnDisk(m_directory + "patches.txt"), ec)};
		if (kept)
			m_manifest.patches_file = heightmap::UnusedPatchesFile(m_directory);
		if (std::string error; false == heightmap::save_manifest(manifestpath, m_manifest, &error))
		{
			// what's written of it so far isn't taken for a file of the terrain at the next save
			if (kept)
				m_manifest.patches_file.clear();
			return fail(error);
		}
		m_manifestchanged = false;
		m_manifesterror.clear();
	}

	// the packs holding changed chunks are written whole
	std::set<heightmap::pack_key> packs;
	for (auto const &[key, chunk] : m_chunks)
		if (chunk->modified())
			packs.insert(heightmap::pack_of(key));
	for (auto const &key : m_removed)
		packs.insert(heightmap::pack_of(key));

	for (auto const &packkey : packs)
		if (auto const error{save_pack(packkey)})
			return fail(*error);
	WriteLog(std::format("Heightmap terrain saved: {} ({} pack files written)", m_directory, packs.size()), logtype::generic);
	return true;
}

std::optional<std::string> terrain_streamer::save_pack(heightmap::pack_key const &PackKey)
{
	auto const &packkey{PackKey};
	std::error_code ec;
	auto const path{pack_path(packkey)};
	std::vector<heightmap::chunk_ptr> chunks;
	std::set<chunk_key> taken;
	// open until the pack is written, as the file of the chunks kept
	std::shared_ptr<heightmap::pack_file> file;
	if (auto error{kept_chunks(path, file, chunks, taken)})
		return error;
	for (auto const &[key, chunk] : m_chunks)
		if (heightmap::pack_of(key) == packkey && false == taken.contains(key))
			chunks.push_back(chunk->shared());
	{
		std::scoped_lock lock{m_filemutex};
		if (chunks.empty())
			std::filesystem::remove(path, ec);
		else
		{
			std::string error;
			if (false == heightmap::write_pack(path, packkey, chunks, m_manifest.compress, &error))
				return error;
		}
	}
	reopen_pack(packkey, path, false == chunks.empty());
	for (auto it = m_removed.begin(); it != m_removed.end();)
		it = (heightmap::pack_of(*it) == packkey ? m_removed.erase(it) : std::next(it));
	for (auto const &[key, chunk] : m_chunks)
		if (heightmap::pack_of(key) == packkey)
			chunk->clear_modified();
	return std::nullopt;
}

std::optional<std::string> terrain_streamer::kept_chunks(std::string const &Path, std::shared_ptr<heightmap::pack_file> &File, std::vector<heightmap::chunk_ptr> &Chunks, std::set<chunk_key> &Taken)
{
	// what's in the file now, unless it's in memory or removed
	if (std::error_code ec; false == std::filesystem::exists(Path, ec))
		return std::nullopt;
	File = std::make_shared<heightmap::pack_file>();
	auto &file{*File};
	std::string error;
	std::scoped_lock lock{m_filemutex};
	if (false == file.open(Path, &error))
		return error;
	for (auto const &key : file.chunks())
	{
		if (m_removed.contains(key) || m_chunks.contains(key))
			continue;
		auto data{file.read(key, &error)};
		if (data == nullptr)
			return error;
		Chunks.push_back(std::move(data));
		Taken.insert(key);
	}
	return std::nullopt;
}

void terrain_streamer::reopen_pack(heightmap::pack_key const &PackKey, std::string const &Path, bool const Written)
{
	// the file is known anew; what the workers read from the old one is ignored
	auto &pack{m_packs[PackKey]};
	++pack.generation;
	pack.file.reset();
	pack.status = pack_state::state::missing;
	if (false == Written)
		return;
	auto reopened{std::make_shared<heightmap::pack_file>()};
	std::string error;
	std::scoped_lock lock{m_filemutex};
	if (reopened->open(Path, &error))
	{
		pack.file = reopened;
		pack.status = pack_state::state::ready;
	}
}

// water and the pieces of the ground cut out

namespace
{

// the grid a piece cut out of the terrain is laid on: its own, or for a piece following the terrain, one of its spacing laid from 0
// (as the grids of the chunks are) over the box of the outline
struct patch_grid
{
	glm::dvec2 origin{0.0};
	double step{1.0};
	int columns{0};
	int rows{0};
};

patch_grid grid_of(heightmap::surface_patch const &Patch)
{
	patch_grid grid;
	if (false == Patch.follow)
	{
		grid.origin = Patch.origin;
		grid.step = Patch.spacing;
		grid.columns = Patch.columns;
		grid.rows = Patch.rows;
		return grid;
	}
	glm::dvec2 low;
	glm::dvec2 high;
	Patch.bounds(low, high);
	grid.step = std::max(0.25, Patch.spacing);
	grid.origin = glm::floor(low / grid.step) * grid.step;
	grid.columns = static_cast<int>(std::ceil((high.x - grid.origin.x) / grid.step)) + 1;
	grid.rows = static_cast<int>(std::ceil((high.y - grid.origin.y) / grid.step)) + 1;
	return grid;
}

// the normal of the surface at the point, from the slope of its heights half the Spacing away (at least 0.25 m); straight up
// where a height isn't known
template <typename Surface_>
glm::vec3 surface_normal(Surface_ const &Surface, double const Spacing, double const X, double const Z)
{
	auto const d{std::max(0.25, Spacing * 0.5)};
	double hx0{0.0};
	double hx1{0.0};
	double hz0{0.0};
	double hz1{0.0};
	if (false == (Surface(X - d, Z, hx0) && Surface(X + d, Z, hx1) && Surface(X, Z - d, hz0) && Surface(X, Z + d, hz1)))
		return glm::vec3{0.f, 1.f, 0.f};
	return glm::vec3(glm::normalize(glm::dvec3{-(hx1 - hx0) / (2.0 * d), 1.0, -(hz1 - hz0) / (2.0 * d)}));
}

// the cells of the grid the outline runs through, and the ones around them
std::vector<char> outline_cells(std::vector<glm::dvec2> const &Outline, patch_grid const &Grid)
{
	auto const &outline{Outline};
	auto const step{Grid.step};
	auto const cellsx{Grid.columns - 1};
	auto const cellsz{Grid.rows - 1};
	std::vector<char> edge(static_cast<std::size_t>(cellsx) * cellsz, 0);
	auto const mark = [&](glm::dvec2 const &Point) {
		auto const cx{static_cast<int>(std::floor((Point.x - Grid.origin.x) / step))};
		auto const cz{static_cast<int>(std::floor((Point.y - Grid.origin.y) / step))};
		for (int dz = -1; dz <= 1; ++dz)
			for (int dx = -1; dx <= 1; ++dx)
				if (cx + dx >= 0 && cx + dx < cellsx && cz + dz >= 0 && cz + dz < cellsz)
					edge[static_cast<std::size_t>(cz + dz) * cellsx + cx + dx] = 1;
	};
	for (std::size_t i = 0; i < outline.size(); ++i)
	{
		auto const &a{outline[i]};
		auto const &b{outline[(i + 1) % outline.size()]};
		auto const samples{std::max(1, static_cast<int>(std::ceil(glm::distance(a, b) / (step * 0.25))))};
		for (int k = 0; k <= samples; ++k)
			mark(glm::mix(a, b, static_cast<double>(k) / samples));
	}
	return edge;
}

// a polygon in the plan, as triangles facing up added to Result; a triangle with a corner over no ground is left out, and
// Missing set, the rest is made
template <typename Height_>
void emit_polygon(std::vector<glm::dvec2> const &Polygon, Height_ const &Height, bool &Missing, std::vector<glm::dvec3> &Result)
{
	if (Polygon.size() < 3)
		return;
	auto const indices{heightmap::triangulate(Polygon)};
	// the polygon is turned counterclockwise in the plan, the triangles go the other way round to face up
	for (std::size_t i = 0; i + 2 < indices.size(); i += 3)
	{
		std::array<glm::dvec3, 3> corners;
		bool grounded{true};
		int k{0};
		for (auto const index : {indices[i + 2], indices[i + 1], indices[i]})
		{
			double height{0.0};
			auto const &point{Polygon[index]};
			if (false == Height(point.x, point.y, height))
			{
				grounded = false;
				Missing = true;
			}
			corners[k++] = glm::dvec3{point.x, height, point.y};
		}
		if (grounded)
			Result.insert(Result.end(), std::begin(corners), std::end(corners));
	}
}

// the polygon clipped to the side P - Q of a triangle, the part on its left kept
std::vector<glm::dvec2> clip_to_side(std::vector<glm::dvec2> const &Polygon, glm::dvec2 const &P, glm::dvec2 const &Q)
{
	auto const &polygon{Polygon};
	auto const &p{P};
	auto const &q{Q};
	auto const keep = [&](glm::dvec2 const &Point) { return (q.x - p.x) * (Point.y - p.y) - (q.y - p.y) * (Point.x - p.x) >= 0.0; };
	std::vector<glm::dvec2> out;
	for (std::size_t i = 0; i < polygon.size(); ++i)
	{
		auto const &a{polygon[i]};
		auto const &b{polygon[(i + 1) % polygon.size()]};
		auto const ina{keep(a)};
		auto const inb{keep(b)};
		if (ina)
			out.push_back(a);
		if (ina != inb)
		{
			auto const da{(q.x - p.x) * (a.y - p.y) - (q.y - p.y) * (a.x - p.x)};
			auto const db{(q.x - p.x) * (b.y - p.y) - (q.y - p.y) * (b.x - p.x)};
			out.push_back(a + (b - a) * (da / (da - db)));
		}
	}
	return out;
}

// Sutherland-Hodgman: the outline clipped to a triangle of a cell (A, B, C counterclockwise), the points closer than a
// millimetre merged, the clipping leaves them along the sides of the triangle
std::vector<glm::dvec2> clip_to_triangle(std::vector<glm::dvec2> const &Outline, glm::dvec2 const &A, glm::dvec2 const &B, glm::dvec2 const &C)
{
	std::vector<glm::dvec2> polygon{Outline};
	std::array const corners{A, B, C};
	for (int side = 0; side < 3; ++side)
	{
		if (polygon.size() < 3)
			break;
		polygon = clip_to_side(polygon, corners[side], corners[(side + 1) % 3]);
	}
	std::vector<glm::dvec2> clean;
	for (auto const &point : polygon)
		if (clean.empty() || glm::distance(clean.back(), point) > 1e-3)
			clean.push_back(point);
	while (clean.size() > 1 && glm::distance(clean.front(), clean.back()) <= 1e-3)
		clean.pop_back();
	return clean;
}

// the triangles of a piece cut out of the terrain, in world space, facing up: the cells of its grid wholly inside the outline in two
// triangles each, cut along the diagonal the chunks are (from x0, z1 to x1, z0), the ones the outline runs through clipped to it
// triangle by triangle, so a piece following the terrain lies in the planes of its triangles. Height gives the heights; false where
// one isn't known yet (a chunk not loaded), then the piece is left for later and Missing set
template <typename Height_>
std::vector<glm::dvec3> patch_triangles(heightmap::surface_patch const &Patch, Height_ const &Height, bool &Missing)
{
	std::vector<glm::dvec3> result;
	Missing = false;
	auto const &outline{Patch.outline};
	auto const grid{grid_of(Patch)};
	if (outline.size() < 3 || grid.columns < 2 || grid.rows < 2)
		return result;
	auto const step{grid.step};
	auto const cellsx{grid.columns - 1};
	auto const cellsz{grid.rows - 1};
	// the cells the outline runs through
	auto const edge{outline_cells(outline, grid)};
	auto const emit = [&](std::vector<glm::dvec2> const &Polygon) { emit_polygon(Polygon, Height, Missing, result); };
	for (int cz = 0; cz < cellsz; ++cz)
		for (int cx = 0; cx < cellsx; ++cx)
		{
			auto const x0{grid.origin.x + cx * step};
			auto const z0{grid.origin.y + cz * step};
			auto const x1{x0 + step};
			auto const z1{z0 + step};
			glm::dvec2 const a{x0, z0};
			glm::dvec2 const b{x1, z0};
			glm::dvec2 const c{x1, z1};
			glm::dvec2 const d{x0, z1};
			if (edge[static_cast<std::size_t>(cz) * cellsx + cx])
			{
				// the two triangles of the cell, counterclockwise, either side of the diagonal from (x0, z1) to (x1, z0)
				emit(clip_to_triangle(outline, a, b, d));
				emit(clip_to_triangle(outline, b, c, d));
				continue;
			}
			if (false == inside_outline(outline, x0 + 0.5 * step, z0 + 0.5 * step))
				continue;
			emit({a, b, d});
			emit({b, c, d});
		}
	return result;
}

} // namespace

// water

void terrain_streamer::clear_water(bool const Touch)
{
	if (Touch && simulation::Region != nullptr)
		for (auto const &water : m_watershapes)
		{
			if (water.cell != nullptr)
				erase_shape(water.cell->m_shapestranslucent, water.geometry);
			else if (water.section != nullptr)
				erase_shape(water.section->m_shapes, water.geometry);
		}
	// the geometry stays with the renderer, to be filled anew
	for (auto const &water : m_watershapes)
		m_waterfree.push_back(water.geometry);
	m_watershapes.clear();
}

gfx::geometry_handle terrain_streamer::water_geometry(gfx::vertex_array Vertices)
{
	// the geometry of water made before is filled anew, so editing the water doesn't pile up geometry
	gfx::userdata_array nouserdata;
	gfx::geometry_handle geometry{0, 0};
	if (false == m_waterfree.empty())
	{
		geometry = m_waterfree.back();
		m_waterfree.pop_back();
		GfxRenderer->Replace(Vertices, nouserdata, geometry, GL_TRIANGLES);
		return geometry;
	}
	if (m_waterbank.bank == 0 && m_waterbank.chunk == 0)
		m_waterbank = GfxRenderer->Create_Bank();
	return GfxRenderer->Insert(Vertices, nouserdata, m_waterbank, GL_TRIANGLES);
}

double terrain_streamer::reach_of_patches()
{
	// as far as the chunks are drawn, their holes with them: never a hole without the surface over it
	return std::max(patch_reach, static_cast<double>(Global.BaseDrawRange) * std::max(1.0, static_cast<double>(Global.fDistanceFactor)) + heightmap::chunk_size);
}

std::vector<std::size_t> terrain_streamer::patches_in_reach(glm::dvec2 const &Centre) const
{
	std::vector<std::size_t> within;
	auto const reach{reach_of_patches()};
	for (std::size_t index = 0; index < m_manifest.patches.size(); ++index)
	{
		auto const &patch{m_manifest.patches[index]};
		if (patch.paint)
			continue; // laid into the paint of the chunks, no mesh of its own
		glm::dvec2 boxlow;
		glm::dvec2 boxhigh;
		patch.bounds(boxlow, boxhigh);
		if (m_hascamera && glm::distance(glm::clamp(Centre, boxlow, boxhigh), Centre) > reach)
			continue;
		within.push_back(index);
	}
	return within;
}

bool terrain_streamer::patches_due(glm::dvec3 const &Camera, double const Now)
{
	if (m_manifest.patches.empty())
		return false;
	if (m_patchpending && m_patchloaded && Now - m_patchtried > 1.0)
		return true;
	glm::dvec2 const centre{Camera.x, Camera.z};
	if (glm::distance(centre, m_patchcentre) <= patch_move)
		return false;
	// the painted fields (tens of thousands of them cut along the tracks) have no mesh, and the water doesn't move: made again only
	// when the separate pieces within the reach change
	if (patches_in_reach(centre) != m_patchesbuilt)
		return true;
	m_patchcentre = centre;
	return false;
}

void terrain_streamer::build_water()
{
	m_waterchanged = false;
	clear_water(true);
	if (simulation::Region == nullptr)
		return;
	for (auto const &body : m_manifest.water)
		build_water_body(body);
	// the pieces of the ground cut out, with the geometry of the water: made anew together, in the same bank. Only the ones near
	// the camera (pieces cut along the tracks of a whole network go in tens of thousands), again as it moves on; a piece over
	// ground not loaded yet waits for it
	m_patchcentre = glm::dvec2{m_camera.x, m_camera.z};
	m_patchpending = false;
	m_patchesbuilt = patches_in_reach(m_patchcentre);
	for (auto const index : m_patchesbuilt)
		build_patch(m_manifest.patches[index]);
}

void terrain_streamer::build_water_body(heightmap::water_body const &Body)
{
	if (Body.outline.size() < 3)
		return;
	auto const indices{heightmap::water_triangles(Body)};
	if (indices.empty())
		return;
	glm::dvec2 centroid{0.0};
	for (auto const &point : Body.outline)
		centroid += point;
	centroid /= static_cast<double>(Body.outline.size());
	if (false == in_region(centroid))
		return;
	auto const material{GfxRenderer->Fetch_Material(Body.material.empty() ? m_manifest.water_material : Body.material)};
	auto const *materialdata{GfxRenderer->Material(material)};
	double repeat{8.0};
	if (Body.size > 0.f)
		repeat = static_cast<double>(Body.size);
	else if (materialdata != nullptr && materialdata->GetSize().x > 0.f)
		repeat = static_cast<double>(materialdata->GetSize().x);
	// asked for before the geometry of the section is made: the tracks in it may bring new materials, which can move this one
	auto const translucent{materialdata != nullptr && materialdata->is_translucent()};
	glm::dvec3 const centre{centroid.x, Body.level, centroid.y};
	auto const piece{piece_at(centre)};
	auto const placed{piece.point(centre)};
	auto &section{simulation::Region->section(placed)};
	// the section makes the geometry of its own shapes once, before it's drawn; done first, it leaves ours alone
	section.create_geometry();
	// translucent water goes with the translucent geometry of the cell around its middle, drawn relative to the cell
	auto &cell{section.cell(placed)};
	auto const origin{translucent ? cell.m_area.center : section.m_area.center};
	gfx::vertex_array vertices;
	vertices.reserve(indices.size());
	double reach{0.0};
	auto highest{Body.level};
	// the outline is turned counterclockwise in the plan, the triangles go the other way round to face up
	for (std::size_t i = 0; i + 2 < indices.size(); i += 3)
		for (auto const index : {indices[i + 2], indices[i + 1], indices[i]})
		{
			auto const &point{Body.outline[index]};
			gfx::basic_vertex vertex;
			vertex.position = glm::vec3(piece.point(glm::dvec3{point.x, Body.level_at(index), point.y}) - origin);
			vertex.normal = piece.direction(glm::vec3{0.f, 1.f, 0.f});
			vertex.texture = {static_cast<float>((point.x - centroid.x) / repeat), static_cast<float>((centroid.y - point.y) / repeat)};
			vertex.tangent = glm::vec4{piece.direction(glm::vec3{1.f, 0.f, 0.f}), 1.f};
			vertices.push_back(vertex);
			reach = std::max(reach, glm::length(point - centroid));
			highest = std::max(highest, Body.level_at(index));
		}
	water_shape entry;
	entry.geometry = water_geometry(std::move(vertices));
	if (entry.geometry.chunk == 0)
		return;
	// two bounding vertices give the shape its area, the triangles are in the geometry
	auto const [low, high]{piece.box(glm::dvec3{centroid.x - reach, Body.level, centroid.y - reach}, glm::dvec3{centroid.x + reach, highest, centroid.y + reach})};
	std::vector<world_vertex> bounds(2);
	bounds[0].position = low;
	bounds[1].position = high;
	scene::shape_node shape;
	shape.make_terrain(material, std::move(bounds), origin);
	shape.geometry(entry.geometry);
	if (translucent)
	{
		cell.m_shapestranslucent.emplace_back(std::move(shape));
		cell.m_area.radius = std::max(cell.m_area.radius, static_cast<float>(glm::length(cell.m_area.center - placed) + reach));
		cell.m_active = true;
		entry.cell = &cell;
	}
	else
	{
		section.m_shapes.emplace_back(std::move(shape));
	}
	section.m_area.radius = std::max(section.m_area.radius, static_cast<float>(glm::length(section.m_area.center - placed) + reach));
	entry.section = &section;
	m_watershapes.push_back(entry);
}

bool terrain_streamer::patch_height(heightmap::surface_patch const &Patch, double const X, double const Z, double &Height) const
{
	auto const &patch{Patch};
	if (false == patch.follow)
	{
		if (patch.height(X, Z, Height))
			return true;
		// past the grid: the nearest of its edge
		return patch.height(std::clamp(X, patch.origin.x, patch.origin.x + (patch.columns - 1) * patch.spacing),
		                    std::clamp(Z, patch.origin.y, patch.origin.y + (patch.rows - 1) * patch.spacing), Height);
	}
	if (false == height_at(X, Z, Height))
		return false;
	Height += patch.lift;
	return true;
}

void terrain_streamer::build_patch(heightmap::surface_patch const &Patch)
{
	auto const surface = [&Patch, this](double const X, double const Z, double &Height) { return patch_height(Patch, X, Z, Height); };
	bool missing{false};
	auto const triangles{patch_triangles(Patch, surface, missing)};
	// made of what has the ground loaded; waited for only where the ground is still to come, not where the terrain has none
	if (missing && Patch.follow && waits_for_ground(Patch))
		m_patchpending = true;
	if (triangles.empty())
		return;
	glm::dvec2 low{std::numeric_limits<double>::max()};
	glm::dvec2 high{-std::numeric_limits<double>::max()};
	double bottom{std::numeric_limits<double>::max()};
	double top{-std::numeric_limits<double>::max()};
	for (auto const &point : triangles)
	{
		low = glm::min(low, glm::dvec2{point.x, point.z});
		high = glm::max(high, glm::dvec2{point.x, point.z});
		bottom = std::min(bottom, point.y);
		top = std::max(top, point.y);
	}
	auto const middle{(low + high) * 0.5};
	if (false == in_region(middle))
		return;
	auto const name{patchMaterial(Patch, m_manifest)};
	auto const material{GfxRenderer->Fetch_Material(name)};
	auto const *materialdata{GfxRenderer->Material(material)};
	auto const repeat{patchRepeat(Patch.size, materialdata)};
	glm::dvec3 const centre{middle.x, 0.5 * (bottom + top), middle.y};
	auto const piece{piece_at(centre)};
	auto const placed{piece.point(centre)};
	auto &section{simulation::Region->section(placed)};
	section.create_geometry();
	auto const origin{section.m_area.center};
	auto const angle{glm::radians(static_cast<double>(Patch.rotation))};
	glm::dvec2 const along{std::cos(angle), std::sin(angle)};
	glm::dvec2 const across{-along.y, along.x};
	gfx::vertex_array vertices;
	vertices.reserve(triangles.size());
	for (auto const &point : triangles)
	{
		glm::dvec2 const local{point.x - Patch.origin.x, point.z - Patch.origin.y};
		gfx::basic_vertex vertex;
		vertex.position = glm::vec3(piece.point(point) - origin);
		vertex.normal = piece.direction(surface_normal(surface, Patch.spacing, point.x, point.z));
		vertex.texture = {static_cast<float>(glm::dot(local, along) / repeat), static_cast<float>(-glm::dot(local, across) / repeat)};
		vertex.tangent = glm::vec4{piece.direction(glm::vec3{static_cast<float>(along.x), 0.f, static_cast<float>(along.y)}), 1.f};
		vertices.push_back(vertex);
	}
	water_shape entry;
	entry.geometry = water_geometry(std::move(vertices));
	if (entry.geometry.chunk == 0)
		return;
	auto const reach{glm::length(high - low) * 0.5};
	auto const [lowest, highest]{piece.box(glm::dvec3{low.x, bottom, low.y}, glm::dvec3{high.x, top, high.y})};
	std::vector<world_vertex> bounds(2);
	bounds[0].position = lowest;
	bounds[1].position = highest;
	scene::shape_node shape;
	shape.make_terrain(material, std::move(bounds), origin);
	shape.geometry(entry.geometry);
	section.m_shapes.emplace_back(std::move(shape));
	section.m_area.radius = std::max(section.m_area.radius, static_cast<float>(glm::length(section.m_area.center - placed) + reach));
	entry.section = &section;
	m_watershapes.push_back(entry);
}

void terrain_streamer::patches(std::vector<heightmap::surface_patch> Patches)
{
	remember_manifest();
	m_manifest.patches = std::move(Patches);
	m_manifestchanged = true;
	m_waterchanged = true;
}
