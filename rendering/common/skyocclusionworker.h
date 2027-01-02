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
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <mutex>
#include <thread>
#include <vector>

class TTrack;

namespace gfx
{

// the layout of a level (Global.gfx_skyvisibility 1..3)
struct sky_occlusion_layout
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
	// the slot of the maps a world tile falls on
	int slot_of(glm::ivec2 const &Tile) const;
	static sky_occlusion_layout of(int const Level);
};

// the thread which works the maps of the occlusion of the sky out (sky_occlusion, which says what they hold and what for): it takes
// the scenery of the tiles, lays it out seen from above and gives back the heights and the occlusion of their texels. it knows
// neither the scene nor the renderer; the main thread gathers the triangles for it and takes its results to the textures
class sky_occlusion_worker
{
  public:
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
		// of a sunk track, whose slopes beside it have a place too (Aside): nothing keeps the snow down there till a train clears it
		bool sunk{false};
		bool aside{false};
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
		std::vector<float> surface; // four per texel, sky_occlusion::gpu_upload_surface()
		std::vector<track_ref> trackrefs; // a texel between the rails: its track and the place on it, for the snow on it
		double milliseconds{0.0};
		bool occludes{false}; // a texel holds something back: not all of them are neutral
	};
	// a tile a slot of the maps holds, of the generation the results are to be of
	struct held_tile
	{
		glm::ivec2 tile{0};
		std::uint32_t generation{0};
	};
	// what the main thread gives in a frame
	struct orders
	{
		std::vector<held_tile> tiles; // of every slot when some of them hold other tiles than before, otherwise none
		std::vector<raster_job> jobs;
		glm::ivec2 camera{0}; // the tile the camera is over: the nearest to it are worked out first
		glm::vec3 keylight{0.f, 1.f, 0.f};
		bool relight{false}; // the key light moved enough for the tiles to be worked out again
	};
	struct options
	{
		bool sun{true}; // the key light is held back too
		bool tunnels{true}; // the occlusion only around the tracks with the tunnel flag
		bool snowsurface{false}; // the surface for the snow is worked out
	};
	struct statistics
	{
		double milliseconds{0.0};
		std::uint32_t tiles{0};
	};

	sky_occlusion_worker() = default;
	~sky_occlusion_worker();
	sky_occlusion_worker(const sky_occlusion_worker &) = delete;
	sky_occlusion_worker &operator=(const sky_occlusion_worker &) = delete;

	// the maps emptied and the thread begun, which isn't running yet
	void start(sky_occlusion_layout const &Layout, options const &Options);
	void stop();
	// the jobs not begun yet
	int queued() const;
	// the jobs not begun yet, with those given
	int give(orders Orders);
	std::deque<tile_result> take_results();
	statistics worked() const;

  private:
	// what the thread keeps of every texel of the maps, for itself
	struct texel_maps
	{
		// Texels of them with nothing over them, Mask in the mask
		void reset(std::size_t const Texels, float const Mask);
		// the same for Count of them from First on
		void empty(std::size_t const First, int const Count, float const Mask);

		// the top and the ceiling as rasterized, and opened
		std::vector<float> rawtop;
		std::vector<float> rawceiling;
		std::vector<float> top;
		std::vector<float> ceiling;
		// the height the snow is kept below by the tracks and the roads (NONE_CAP: nothing)
		std::vector<float> cap;
		// the track under a texel between the rails, the nearest point of it, and how far that point is (for the nearest)
		std::vector<track_ref> refs;
		std::vector<float> refdistance;
		// how much of the occlusion a texel keeps, 0..1, by its distance from the tracks with the tunnel flag (1 everywhere without
		// options::tunnels)
		std::vector<float> mask;
	};

	void end_thread();
	void work();
	// the parts of work(), called with the lock held, which they let go of while they work: the maps of the tiles which left emptied,
	// the scenery of the next job laid out, the occlusion of the dirty tile nearest to the camera (nearest_dirty(), -1: none)
	bool work_waits() const;
	void empty_left_tiles();
	void lay_out_job(std::unique_lock<std::mutex> &Lock);
	void work_out_nearest(std::unique_lock<std::mutex> &Lock);
	int nearest_dirty() const;
	bool slot_valid(glm::ivec2 const &Tile) const;
	void rasterize(raster_job const &Job);
	// the maps of the tile of a job emptied and the mask of the tunnels over it, then a triangle over the texels of the tile
	void clear_raster(raster_job const &Job);
	void rasterize_triangle(int const Slot, triangle const &Triangle);
	float tunnel_weight(raster_job const &Job, glm::vec2 const &Middle) const;
	// the heights the snow is kept below by the tracks and the roads of a job, into texel_maps::cap
	void stamp_tracks(raster_job const &Job);
	// one point of them: Point as in raster_job::tracks, Ref the place on the track whose snow lies there, null for none
	void stamp_track(int const Slot, glm::vec4 const &Point, track_ref const *Ref);
	void filter(int const Slot);
	void occlude(int const Slot, tile_result &Result);

	// set before the thread begins
	sky_occlusion_layout m_layout;
	int m_side{0}; // texels across the maps
	options m_options;

	// shared with the main thread, under m_mutex
	mutable std::mutex m_mutex;
	std::condition_variable m_wake;
	bool m_quit{false};
	std::deque<raster_job> m_jobs;
	std::deque<tile_result> m_results;
	std::vector<glm::ivec2> m_tiles; // the world tile of each slot
	std::vector<std::uint32_t> m_generations;
	std::vector<bool> m_raster; // the slot holds the rasterized scenery of its tile
	std::vector<bool> m_dirty; // the occlusion of the slot is to be worked out again
	glm::ivec2 m_camera{0};
	glm::vec3 m_keylight{0.f, 1.f, 0.f};
	statistics m_worked;

	texel_maps m_maps; // of the thread alone

	std::jthread m_thread;
};

} // namespace gfx
