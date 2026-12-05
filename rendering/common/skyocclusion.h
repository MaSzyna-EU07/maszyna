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

namespace scene
{
class basic_region;
class basic_cell;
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
// into the square takes the place of the one which left it on the other side and nothing is moved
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
	// moved enough. called by the renderer once a frame, before the passes which read the maps, with the region of the scenery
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

	int m_side{0};

  private:
	// the triangle of the gathered scenery, x and z relative to the corner of its tile, y in the world; Down: it faces down
	struct triangle
	{
		glm::vec3 a;
		glm::vec3 b;
		glm::vec3 c;
		bool down;
	};
	// a place on a track (TTrack::snow_at())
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
	};

	void start(int const Level);
	void stop();
	// the slot of a world tile
	int slot_of(glm::ivec2 const &Tile) const;
	// the triangles of the scenery over a tile
	void gather(scene::basic_region *Region, glm::ivec2 const &Tile, std::vector<triangle> &Triangles);
	void gather_model(TModel3d *Model, std::uint32_t const Alpha, glm::dmat4 const &Transform, glm::dvec2 const &Corner, glm::dvec2 const &Far, std::vector<triangle> &Triangles);
	void gather_submodel(TSubModel *Submodel, std::uint32_t const Alpha, glm::dmat4 const &Transform, glm::dvec2 const &Corner, glm::dvec2 const &Far, std::vector<triangle> &Triangles);
	// the points along the tracks with the tunnel flag within the reach of the mask of the tunnels of a tile (gfx_skyvisibility_tunnels)
	void gather_tunnels(scene::basic_region *Region, glm::ivec2 const &Tile, std::vector<glm::vec2> &Points) const;
	// the points along the tracks and the roads over a tile and around it, which keep the snow down (raster_job::tracks)
	void gather_tracks(scene::basic_region *Region, glm::ivec2 const &Tile, std::vector<glm::vec4> &Points, std::vector<track_ref> &Refs);
	// the heights the snow is kept below by the tracks and the roads of a job, into m_cap
	void stamp_tracks(raster_job const &Job);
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
