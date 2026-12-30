/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <unordered_map>
#include <vector>

#include "rendering/common/skyocclusionspace.h"
#include "rendering/common/skyocclusionworker.h"

class TModel3d;
class TSubModel;
class TAnimModel;

namespace scene
{
class basic_region;
class basic_cell;
class basic_section;
class shape_node;
struct bounding_area;
} // namespace scene

namespace gfx
{

// the gather of the scenery over a tile of the maps of the occlusion of the sky (sky_occlusion, which says what of it is taken and
// chooses the tiles), on the main thread: the triangles, the tunnels and the tracks the thread of the maps (sky_occlusion_worker)
// works the tile out from, and a signature of what it's made of. a gather may go on over several frames; one is under way at a time
class sky_occlusion_gatherer
{
  public:
	using raster_job = sky_occlusion_worker::raster_job;
	struct options
	{
		bool tunnels{true}; // the points along the tracks with the tunnel flag are gathered
		bool snowsurface{false}; // the points along the tracks and the roads are, for the snow
	};
	enum class state
	{
		done,
		paused, // the deadline came first
		changed // a section changed what it holds while the gather paused: it's begun again
	};

	// the maps made anew: the tiles of Layout, a gather under way is let go of
	void start(sky_occlusion_layout const &Layout, options const &Options);
	// where the maps are in the world from now on
	void place(sky_occlusion_space const &Space);
	// the cells go with the scenery
	void forget_cells();

	// a gather begun of a tile, for a slot of the maps and its generation
	void begin(scene::basic_region *Region, glm::ivec2 const &Tile, int const Slot, std::uint32_t const Generation);
	// goes on with it until the deadline
	state step(std::chrono::steady_clock::time_point const Deadline);
	// the gather done: the tunnels and the tracks of its tile, and the job for the thread
	raster_job finish(scene::basic_region *Region);
	void cancel();
	// whether one is under way, and with nothing shown or hidden since it began
	bool active() const
	{
		return m_cursor.active;
	}
	bool current() const;
	// what it was begun with
	glm::ivec2 const &tile() const
	{
		return m_cursor.tile;
	}
	int slot() const
	{
		return m_cursor.job.slot;
	}
	std::uint32_t generation() const
	{
		return m_cursor.job.generation;
	}

	// what the scenery over a tile is made of, cheap to work out: a change of it means the tile is gathered again
	std::uint64_t signature(scene::basic_region *Region, glm::ivec2 const &Tile);

  private:
	using track_ref = sky_occlusion_worker::track_ref;
	using triangle = sky_occlusion_worker::triangle;
	// the gather of the triangles of the scenery over a tile, which may go on over several frames: the sections, and where in them it
	// got to, by the indices (the streaming of the geometry may make the shapes of a section anew in between)
	struct gather_cursor
	{
		bool active{false};
		glm::ivec2 tile{0};
		unsigned int version{0}; // scene::node_state_version when it began
		std::vector<scene::basic_section *> sections;
		std::size_t section{0};
		std::size_t contents{0}; // what the section under way held when it was begun (section_contents())
		bool cells{false}; // the shapes of the section done, the cells under way
		std::size_t cell{0};
		bool instances{false}; // the shapes of the cell done, its instances under way
		std::size_t entry{0}; // the shape or the instance
		std::size_t triangle{0}; // the first index of the shape not gathered yet
		raster_job job;
	};
	// the tile of a gather, and the time it's to stop at
	struct gather_bounds
	{
		glm::dvec2 corner{0.0};
		glm::dvec2 opposite{0.0};
		std::chrono::steady_clock::time_point deadline{std::chrono::steady_clock::time_point::max()};
	};

	static std::size_t section_contents(scene::basic_section const &Section);
	bool gather_cells(scene::basic_section &Section, gather_cursor &Cursor, gather_bounds const &Bounds);
	bool gather_shapes(std::vector<scene::shape_node> &Shapes, gather_cursor &Cursor, gather_bounds const &Bounds) const;
	// false: the deadline came first, Next is the index of the shape to go on from
	bool gather_shape(scene::shape_node &Shape, gather_bounds const &Bounds, std::size_t &Next, std::vector<triangle> &Triangles) const;
	void gather_instance(TAnimModel *Instance, gather_bounds const &Bounds, std::vector<triangle> &Triangles);
	void gather_triangle(gather_bounds const &Bounds, glm::dvec3 const &A, glm::dvec3 const &B, glm::dvec3 const &C, glm::vec3 const &Normal, std::vector<triangle> &Triangles) const;
	bool tile_overlaps(scene::bounding_area const &Area, double const Radius, gather_bounds const &Bounds) const;
	void gather_model(TModel3d *Model, std::uint32_t const Alpha, glm::dmat4 const &Transform, glm::dvec2 const &Corner, glm::dvec2 const &Far, std::vector<triangle> &Triangles);
	// the triangles of one submodel over the tile, without its children
	static void gather_part(TSubModel const &Part, glm::dmat4 const &Transform, glm::dvec2 const &Corner, glm::dvec2 const &Far, std::vector<triangle> &Triangles);
	// SquareDistance: the level of detail taken is the one drawn this far away (squared metres), 0 the nearest
	void gather_submodel(TSubModel *Submodel, std::uint32_t const Alpha, glm::dmat4 const &Transform, glm::dvec2 const &Corner, glm::dvec2 const &Far, std::vector<triangle> &Triangles, float SquareDistance = 0.f);
	// the points along the tracks with the tunnel flag within the reach of the mask of the tunnels of a tile (gfx_skyvisibility_tunnels)
	void gather_tunnels(scene::basic_region *Region, glm::ivec2 const &Tile, std::vector<glm::vec2> &Points) const;
	// the points along the tracks and the roads over a tile and around it, which keep the snow down (raster_job::tracks)
	void gather_tracks(scene::basic_region *Region, glm::ivec2 const &Tile, std::vector<glm::vec4> &Points, std::vector<track_ref> &Refs) const;
	// the signature with the shapes over the tile, and with what a cell holds, mixed in
	std::uint64_t shapes_signature(std::uint64_t Hash, std::vector<scene::shape_node> &Shapes, gather_bounds const &Bounds) const;
	std::uint64_t contents_signature(std::uint64_t Hash, scene::basic_cell &Cell, gather_bounds const &Bounds);
	// the part of the signature made of the opaque instances of a cell: their places and whether they're shown
	std::uint64_t instances_signature(scene::basic_cell const &Cell);

	sky_occlusion_layout m_layout;
	options m_options;
	sky_occlusion_space m_space;
	gather_cursor m_cursor;
	// the part of the signatures made of the instances of a cell, worked out for a scene::node_state_version and a count of its
	// instances. outside the editor an instance is shown or hidden only with the version changing, and isn't moved; reading every
	// instance of the cells around for each check took a large part of the frame in the forests
	struct cell_signature
	{
		unsigned int version{0};
		std::size_t count{0};
		std::uint64_t hash{0};
	};
	std::unordered_map<scene::basic_cell const *, cell_signature> m_cellsignatures;
};

} // namespace gfx
