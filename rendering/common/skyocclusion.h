/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <array>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <limits>
#include <mutex>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>

#include "gl/ubo.h"

class TDynamicObject;
class TTrack;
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

// the occlusion of the sky and of the sun by the scenery around the camera (Global.gfx_skyvisibility),
// the part shared by the renderers; the backend (opengl46_sky_occlusion, vk14::sky_occlusion_maps) keeps
// two textures the shading reads and copies to them what this part works out, through the gpu_* methods.
// tunnels, the ground under bridges and roofs, cuttings and the foot of slopes are dark because the geometry around holds back the
// sky and the sun, not because of the environment flags of the tracks (tunnel, canyon), which the renderers leave alone now
// (Global.gfx_tunnelflags brings them back). the maps cover a square around the camera, in tiles of the world; a tile is worked out
// once when it comes into the square and kept while it stays there (the scenery doesn't change, the editor and the streamed terrain
// are noticed by a signature of what the tile holds):
// - the main thread gathers the triangles of the static opaque scenery over a tile: the shapes (the terrain, the heightmap
//   terrain, the roads and the platforms) and the opaque submodels of the models at their nearest level of detail; not the
//   vehicles, the tracks, the traction, the lines, nor what is see-through (the trees);
// - a thread of its own lays them out seen from above: the height of the highest surface over each texel (the top) and of the
//   lowest one facing down (the ceiling: the vault of a tunnel, the deck of a bridge seen from below, a roof); things narrower than
//   a few texels (poles, masts, fences) are taken out of both by an opening (an erosion and a dilation);
// - and works out for each texel, from the heights around it: the share of the sky a surface facing up sees (the irradiance
//   weighed by the cosine) above the top, and under the ceiling, where there's one, a little below it (light comes in under the
//   vault along the tunnel from the portal); and the heights between which the key light (the sun, the moon at night) is let
//   through: above the top it lights what is higher than a height worked out by marching towards it, under the ceiling what is
//   lower than one;
// - the shading (light_common.glsl, sky_occlusion()) reads the height of the top (GL: SKY_OCCLUSION_HEIGHT_TEX, R32F) and the four
//   values above (SKY_OCCLUSION_TEX, RGBA16F) where the fragment is, decides from its height whether it's under the top, and holds
//   back the ambient light, the reflection of the sky and the key light by them. the lamps, the headlights and the light of the cab
//   are direct light and are left as they are;
// - the light around a vehicle (the headlights fade by day, the light of its interior, the cab lamp) is taken from the same maps
//   on the cpu (vehicle_light_level()), with no delay.
// the maps are toroidal: the texel of a world position is its world texel index modulo the size of the map, so a tile which comes
// into the square takes the place of the one which left it on the other side and nothing is moved.
// on a curved body (docs/world-format-eu07.md, step 4) "seen from above" means along the vertical of the body: the maps are laid out
// in the map space, the local axes of the body (west, up, north) at an anchor near the camera, and a position of the world is turned
// into it before anything else. when the camera goes far from the anchor, the anchor moves to it and the square is worked out anew,
// as after a jump of the camera. on the plane the map space is the world space
class sky_occlusion
{
  public:
	sky_occlusion() = default;
	virtual ~sky_occlusion();
	sky_occlusion(const sky_occlusion &) = delete;
	sky_occlusion &operator=(const sky_occlusion &) = delete;

	// the layout of a level (Global.gfx_skyvisibility 1..3)
	struct layout
	{
		float tile{64.f}; // side of a tile, metres
		int tile_texels{64}; // texels across a tile
		int tiles{8}; // tiles across the map
		int azimuths{12}; // directions the sky is searched in from a texel
		int steps{10}; // samples along each direction
		float reach{48.f}; // how far, metres
		int sun_steps{16}; // samples towards the key light
		float sun_reach{128.f}; // how far, metres
		float texel() const
		{
			return tile / static_cast<float>(tile_texels);
		}
		int side() const
		{
			return tile_texels * tiles;
		}
	};
	static layout layout_of(int const Level);

	// the frame: the square follows the camera (world space), tiles come in and go out, what the thread worked out goes to the
	// textures. Keylight: the direction towards the key light (the sun, the moon at night), world space; it is followed when it
	// moved enough. called by the renderer once a frame, before the passes which read the maps, with the region of the scenery.
	// below, the tiles, the triangles and the heights are in the map space
	void update(scene::basic_region *Region, glm::dvec3 const &Camera, glm::vec3 const &Keylight);
	// the fields of the block of the scene the shading reads the maps with, for a pass seen from Camera (world space); zero when
	// there are no maps
	void setup_scene(gl::scene_ubs &Scene, glm::dvec3 const &Camera) const;
	static void clear_scene(gl::scene_ubs &Scene);
	// the share of the sky (x) and of the key light (y) a point of the world gets, 0..1, as the shading works them out; 1 where
	// there are no maps
	glm::vec2 sample(glm::dvec3 const &Position) const;
	// whether the maps are there
	bool active() const
	{
		return m_side > 0;
	}
	// m of a texel of the maps, and how far the square reaches from the camera it follows on every side at least
	float map_texel() const
	{
		return m_layout.texel();
	}
	float map_reach() const
	{
		return m_layout.tile * static_cast<float>(m_layout.tiles / 2 - 1);
	}
	// m across the maps
	float map_size() const
	{
		return m_layout.tile * static_cast<float>(m_layout.tiles);
	}
	// a point of the world in the map space, which the maps and the snow of the maps are laid out in: the point itself on the plane;
	// on a curved body the local axes of the body at an anchor near the camera, the frame of which turns the world into them
	glm::dvec3 to_map(glm::dvec3 const &World) const;
	glm::dmat3 const &map_frame() const
	{
		return m_frame;
	}
	// grows with every upload to the maps (a tile worked out or emptied, the snow on the tracks): what is worked out of them is
	// worked out again only when it changed
	std::uint32_t revision() const
	{
		return m_uploaded;
	}
	// the maps of the renderer in use, nullptr when there are none
	static sky_occlusion const *current();
	// a scenery is being loaded or let go: the tiles and the signatures go
	void clear();
	// line for the statistics of the debug panel
	std::string info() const;
	// controls, counters and a view of the maps for the debug window
	void draw_debug_ui();

  protected:
	// the textures of Side x Side texels: the heights (four 32 bit floats per texel: the top, the ceiling, the height below which the
	// key light comes in under the ceiling, the height the deep share of the sky under the ceiling is worked out at) and the occlusion
	// (four 16 bit floats: the share of the sky above the top, under the ceiling near it and deep, the height above the top over which
	// the key light comes); false when they can't be made
	virtual bool gpu_allocate(int const Side) = 0;
	virtual void gpu_release() = 0;
	// copies a square of Size x Size texels at X, Y of the textures: Heights four floats per texel, Occlusion four halves per texel,
	// rows along x, one after another along z
	virtual void gpu_upload(int const X, int const Y, int const Size, float const *Heights, std::uint16_t const *Occlusion) = 0;
	// the surface of the scenery for the snow (Global.gfx_snow), as gpu_upload() lays it out, four floats per texel: the top and the
	// ceiling everywhere, not only around the tunnels, the height the snow is kept below over the tracks and the roads (the trains
	// and the ploughs clear it; NONE_CAP elsewhere) and zero. a backend which draws no snow leaves it
	virtual void gpu_upload_surface(int const X, int const Y, int const Size, float const *Surface)
	{
		static_cast<void>(X);
		static_cast<void>(Y);
		static_cast<void>(Size);
		static_cast<void>(Surface);
	}
	// whether the backend draws the lying snow (gfx.snow): only then is the surface for it worked out, a backend without it doesn't
	// have the cpu gather the tracks and build the surfaces for nothing
	virtual bool draws_snow() const
	{
		return false;
	}
	// whether the surface for the snow is worked out
	bool snow_surface() const
	{
		return m_snowsurface;
	}
	// texels across the maps, 0 without them
	int map_side() const
	{
		return m_side;
	}

  private:
	// the triangle of the gathered scenery, x and z relative to the corner of its tile, y in the world; Down: it faces down
	struct triangle
	{
		glm::vec3 a;
		glm::vec3 b;
		glm::vec3 c;
		bool down;
	};
	// a place on a track (TTrack::snow_drawn())
	struct track_ref
	{
		TTrack const *track{nullptr};
		float distance{0.f};
	};
	// what the thread is asked to do
	struct raster_job
	{
		int slot{0};
		std::uint32_t generation{0};
		std::vector<triangle> triangles;
		// points along the tracks with the tunnel flag over the tile and around it, x and z relative to the corner of the tile
		std::vector<glm::vec2> tunnels;
		// points along the tracks and the roads over the tile and around it, for the snow: x and z relative to the corner of the tile,
		// the height of the top of the rails or of the road, and half the width cleared of the snow (negative for a road)
		std::vector<glm::vec4> tracks;
		// for each of the points the track it lies on and its distance from the start of the track (nullptr for a road)
		std::vector<track_ref> trackrefs;
	};
	// what it gives back: the heights (four per texel) and the occlusion of the texels of a tile
	struct tile_result
	{
		int slot{0};
		std::uint32_t generation{0};
		std::vector<float> heights;
		std::vector<std::uint16_t> occlusion;
		std::vector<float> surface; // four per texel, gpu_upload_surface()
		std::vector<track_ref> trackrefs; // a texel between the rails: its track and the place on it, for the snow on it
		double milliseconds{0.0};
		bool occludes{false}; // a texel holds something back: not all of them are neutral
	};
	enum class slot_state
	{
		empty, // nothing asked yet: neutral values
		queued, // the triangles went to the thread
		ready // the thread gave its result
	};
	struct slot
	{
		glm::ivec2 tile{std::numeric_limits<int>::min()}; // world tile index
		std::uint32_t generation{0};
		slot_state state{slot_state::empty};
		std::uint64_t signature{0};
		bool regather{false}; // the scenery of the tile changed: gathered again, the old result kept until the new one comes
		bool occludes{false}; // tile_result::occludes of what the maps hold
		bool stale{false}; // the maps still hold the tile the slot had before (clear_stale())
	};

	void start(int const Level);
	void stop();
	// the parts of update(), in their order: the maps as the settings ask for them, laid out about the camera for the region (false: no
	// maps); what the thread worked out; the tiles of the square around the camera (how many went to another slot); the key light
	// (whether it moved enough); the scenery of the tiles gathered; the state of the thread
	bool settings_changed(int const Level) const;
	bool prepare(scene::basic_region const *Region, glm::dvec3 const &Camera);
	void take_results();
	int move_square();
	void clear_stale();
	bool follow_keylight(glm::vec3 const &Keylight);
	void gather_wanted(scene::basic_region *Region, std::vector<raster_job> &Jobs, bool const Jumped);
	void check_signatures(scene::basic_region *Region);
	void give_work(std::vector<raster_job> &Jobs, bool const Reassigned, bool const Keylightmoved);
	// the slots to gather, the nearest first with the squares of their distances in tiles, and the number of the empty ones
	std::vector<std::pair<int, int>> wanted_slots(int &Empty) const;
	// the map space: whether the maps are to be laid out about a new anchor (the body changed, or the camera went far from the
	// anchor on a curved body), the anchor set at the camera, a point and a direction of the world in the map space
	bool anchor_moved(glm::dvec3 const &Camera) const;
	void set_anchor(glm::dvec3 const &Camera);
	glm::dvec3 to_map_direction(glm::dvec3 const &World) const;
	glm::dvec3 from_map(glm::dvec3 const &Map) const;
	// the world space to the map space, for the places of the models
	glm::dmat4 map_transform() const;
	// the slot of a world tile
	int slot_of(glm::ivec2 const &Tile) const;
	// the gather of the triangles of the scenery over a tile, which may go on over several frames (gather_slice()): the sections,
	// and where in them it got to, by the indices (the streaming of the geometry may make the shapes of a section anew in between)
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
		double milliseconds{0.0};
	};
	// the tile of a gather, and the time it's to stop at
	struct gather_bounds
	{
		glm::dvec2 corner{0.0};
		glm::dvec2 opposite{0.0};
		std::chrono::steady_clock::time_point deadline{std::chrono::steady_clock::time_point::max()};
	};
	enum class gather_state
	{
		done,
		paused, // the deadline came first
		changed // a section changed what it holds while the gather paused: it's begun again
	};
	gather_cursor m_cursor;
	void begin_gather(scene::basic_region *Region, int const Slot);
	gather_state step_gather(std::chrono::steady_clock::time_point const Deadline);
	void end_gather(scene::basic_region *Region, std::vector<raster_job> &Jobs);
	void gather_slice(scene::basic_region *Region, std::vector<std::pair<int, int>> const &Wanted, int const Queued, std::vector<raster_job> &Jobs);
	bool gather_valid(scene::basic_region const *Region) const;
	bool tile_shaded(glm::ivec2 const &Tile) const;
	bool tile_awaited(int const Slot) const;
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
	// the heights the snow is kept below by the tracks and the roads of a job, into m_cap
	void stamp_tracks(raster_job const &Job);
	// one point of them: Point as in raster_job::tracks, Ref the place on the track whose snow lies there, null for none
	void stamp_track(int const Slot, glm::vec4 const &Point, track_ref const *Ref);
	// what the scenery over a tile is made of, cheap to work out: a change of it means the tile is gathered again
	std::uint64_t signature(scene::basic_region *Region, glm::ivec2 const &Tile);
	// the signature with the shapes over the tile, and with what a cell holds, mixed in
	std::uint64_t shapes_signature(std::uint64_t Hash, std::vector<scene::shape_node> &Shapes, gather_bounds const &Bounds) const;
	std::uint64_t contents_signature(std::uint64_t Hash, scene::basic_cell &Cell, gather_bounds const &Bounds);
	// the part of the signature made of the opaque instances of a cell: their places and whether they're shown
	std::uint64_t instances_signature(scene::basic_cell const &Cell);
	// the values of a tile nothing is known of yet, in the textures and in the copy of the cpu
	void neutral(int const Slot);
	void apply(tile_result &Result);

	// the thread
	void work();
	// the parts of work(), called with the lock held, which they let go of while they work: the maps of the tiles which left emptied,
	// the scenery of the next job laid out, the occlusion of the dirty tile nearest to the camera (nearest_dirty(), -1: none)
	bool work_waits() const;
	void empty_left_tiles();
	void lay_out_job(std::unique_lock<std::mutex> &Lock);
	void work_out_nearest(std::unique_lock<std::mutex> &Lock);
	int nearest_dirty() const;
	void rasterize(raster_job const &Job);
	// the maps of the tile of a job emptied and the mask of the tunnels over it, then a triangle over the texels of the tile
	void clear_raster(raster_job const &Job);
	void rasterize_triangle(int const Slot, triangle const &Triangle);
	float tunnel_weight(raster_job const &Job, glm::vec2 const &Middle) const;
	void filter(int const Slot);
	void occlude(int const Slot, tile_result &Result);
	bool worker_slot_valid(glm::ivec2 const &Tile) const;

	layout m_layout;
	int m_side{0}; // map_side()
	int m_level{0};
	bool m_sun{true};
	// the occlusion only around the tracks with the tunnel flag, as at the start (Global.gfx_skyvisibility_tunnels)
	bool m_tunnels{true};
	// the surface for the snow is worked out (Global.gfx_snow)
	bool m_snowsurface{false};
	std::vector<slot> m_slots;
	glm::ivec2 m_cameratile{0};
	glm::dvec3 m_camera{0.0}; // map space
	// the map space: on a curved body the local axes of the body at the anchor (rows west, up, north) about the anchor
	bool m_curved{false};
	glm::dvec3 m_anchor{0.0};
	glm::dmat3 m_frame{1.0};
	// the maps were laid out anew about the camera flying on past the reach of the anchor: gathered a slice at a time, as in flight
	bool m_reanchored{false};
	glm::vec3 m_keylight{0.f, 1.f, 0.f}; // the direction the thread was given last
	// the copy of the maps the cpu samples (sample()): the heights, and the occlusion as floats
	std::vector<glm::vec4> m_heights;
	std::vector<glm::vec4> m_occlusion;
	// neutral tiles, uploaded when a tile comes into the square
	std::vector<glm::vec4> m_neutralheights;
	std::vector<std::uint16_t> m_neutralocclusion;
	std::vector<float> m_neutralsurface;
	// the surface for the snow of every slot as uploaded, and the places on the tracks under its texels: the snow lying on the
	// tracks is written into the fourth float of the texels between the rails (-1: none, the snow kept down as before) as it
	// comes, every second, and as the trains clear it, at once (update_track_snow())
	std::vector<float> m_surfaces;
	std::vector<track_ref> m_trackrefs;
	std::vector<std::vector<std::uint32_t>> m_tracktexels; // of every slot those with a place on a track
	double m_tracksnowtime{0.0}; // of the last reading of all of them
	double m_tracksnowdriven{0.0}; // of the last reading, be it of the tracks cleared alone
	std::uint32_t m_tracksnowdrives{0}; // TTrack::snow_drives() then
	void update_track_snow();
	bool track_snow_shown() const;
	std::size_t m_checkslot{0}; // the slot whose signature is checked next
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
	scene::basic_region const *m_region{nullptr};

	// shared with the thread, under m_mutex
	mutable std::mutex m_mutex;
	std::condition_variable m_wake;
	bool m_quit{false};
	std::deque<raster_job> m_jobs;
	std::deque<tile_result> m_results;
	std::vector<glm::ivec2> m_workertiles; // the world tile of each slot, as the thread knows it
	std::vector<std::uint32_t> m_workergenerations;
	std::vector<bool> m_workerraster; // the slot holds the rasterized scenery of its tile
	std::vector<bool> m_workerdirty; // the occlusion of the slot is to be worked out again
	glm::ivec2 m_workercamera{0};
	glm::vec3 m_workerkeylight{0.f, 1.f, 0.f};
	bool m_workersun{true};
	std::jthread m_thread;
	// the maps of the thread: the top and the ceiling as rasterized, and opened
	std::vector<float> m_rawtop;
	std::vector<float> m_rawceiling;
	std::vector<float> m_top;
	std::vector<float> m_ceiling;
	// the height the snow is kept below by the tracks and the roads (NONE_CAP: nothing)
	std::vector<float> m_cap;
	// the track under a texel between the rails, the nearest point of it, and how far that point is (for the nearest)
	std::vector<track_ref> m_workerrefs;
	std::vector<float> m_workerrefdistance;
	// how much of the occlusion a texel keeps, 0..1, by its distance from the tracks with the tunnel flag (1 everywhere without
	// m_tunnels)
	std::vector<float> m_mask;

	// statistics
	std::uint32_t m_gathered{0};
	std::uint32_t m_triangles{0};
	std::uint32_t m_regathered{0};
	std::uint32_t m_uploaded{0};
	double m_gathertime{0.0};
	double m_workertime{0.0}; // under m_mutex
	std::uint32_t m_workertiles_done{0}; // under m_mutex
	int m_pending{0};
	std::uint64_t m_previewimage{0};
	int m_previewmode{0};
	std::vector<std::uint8_t> m_previewrgba;
};

// the strength the shading of a vehicle gives the sun and the ambient light (walk_sunlight()), from the environment flags of the
// tracks under it: only with Global.gfx_tunnelflags; 0 otherwise (the light isn't changed)
float vehicle_shade(TDynamicObject const *Vehicle);
// the light around a vehicle, 0 (none: the depth of a tunnel) .. 1 (the open sky), which fades its headlights by day and the
// lights of its interior: with Global.gfx_tunnelflags from the environment flags of the tracks under it (TDynamicObject::fShade),
// otherwise from the maps of the occlusion around the camera (1 without them, or away from the camera)
float vehicle_light_level(TDynamicObject const *Vehicle);

} // namespace gfx
