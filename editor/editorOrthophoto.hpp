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
#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <functional>
#include <future>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <set>
#include <string>
#include <thread>
#include <utility>
#include <vector>
#include <glm/glm.hpp>

#include "editor/editorDownload.hpp"
#include "editor/editorHttp.hpp"
#include "interfaces/ITexture.h"    // texture_handle
#include "utilities/Classes.h"      // material_handle
#include "rendering/geometrybank.h" // gfx::geometry_handle
#include "editor/editorPhotoSnap.hpp"   // photo_snap::raster

namespace editor_http
{
class client;
}

namespace scene
{
class basic_region;
class basic_section;
class basic_cell;
} // namespace scene

// Editor aid: aerial orthophoto tiles from geoportal.gov.pl (GUGiK WMS), shown around the camera either
// on a horizontal plane or fitted onto the terrain.
//
// Tiles are aligned to an absolute 256 m grid in PUWG 1992 (EPSG:2180), so the disk cache is shared
// between sceneries. The scenery is placed on that grid through the PUWG coordinates of its (0,0,0)
// point; MaSzyna's +Z points north and +X points west, hence easting = E0 - x, northing = N0 + z.
//
// Downloading, cache I/O and image decoding run on worker threads; the main thread only uploads
// finished images (a bounded amount per frame) and emits the geometry. By default the layer goes into
// the ImGui background draw list, like the other editor viewport overlays: translucent and drawn over
// everything. Optionally it is put into the scene instead (shapes in the region sections, like the editor
// terrain, or translucent shapes in the cells when it isn't fully opaque), so tracks, models and terrain in
// front of it cover it.
class editor_orthophoto
{
  public:
	struct config
	{
		double north{0.0};      // PUWG 1992 X (northing) of the scenery origin
		double east{0.0};       // PUWG 1992 Y (easting) of the scenery origin
		bool aligned{false};    // the origin aligned by hand in the editor: //$o says so, and //$g of the scenery file doesn't override it
		int radius{2};          // tiles loaded around the camera tile (Chebyshev distance)
		float height{0.0f};     // world Y of the layer (with drape: only where no ground was found)
		float opacity{0.6f};    // 0..1
		int year{0};            // 0 = newest available imagery, otherwise newest imagery taken up to the end of that year
		bool hires{false};      // 4096 px tiles from the high-resolution product next to the camera, where it exists
		bool drape{true};       // fit the imagery onto the ground geometry instead of a flat plane
		float lift{0.05f};      // with drape: distance above the ground (in the scene it has to clear the ground to be seen)
		bool in_scene{false};   // render as opaque scene geometry, covered by whatever is in front of it
		std::string layer;      // empty: the orthophoto of geoportal.gov.pl; otherwise a map layer of editor_foreign (maps, quick imagery)
		// a WMS of the user's in place of the orthophoto of geoportal.gov.pl: its address and the layers asked of it in EPSG:2180, PNG
		// clear where it draws nothing. Its tiles are kept in memory only and asked for only around the camera, none ahead
		std::string service;
		std::string layers;
	};

	using world_triangle = std::array<glm::dvec3, 3>;
	// supplies the ground triangles overlapping an XZ rectangle (Min/Max are x,z); used to drape the imagery.
	// Heightmap: the heightmap terrain as triangles too; without it the terrain is asked through the height query alone
	using ground_query = std::function<void(glm::dvec2 const &Min, glm::dvec2 const &Max, bool Heightmap, std::vector<world_triangle> &Out)>;
	// height of the heightmap terrain at a point, false where there's none
	using height_query = std::function<bool(double X, double Z, double &Height)>;

	struct statistics
	{
		int resident{0}; // tiles with imagery on screen
		int loading{0};  // tiles waiting for or being processed by a worker
		int failed{0};   // tiles whose last attempt failed
		// the download area: how far its download ahead got, in every product the settings ask for, and its tiles
		editor_download::progress area;
		int area_tiles{0}; // whether it's downloaded ahead or not
		bool area_paused{false};
		int requests{0}; // asked of the services since the start, the disk cache left out
		int uploads{0};  // images of tiles sent to the graphics card
		int stale{0};    // images which came when the tile no longer wanted them, dropped
	};

	static constexpr double tile_size{256.0}; // metres per tile side
	static constexpr int max_radius{10};
	static constexpr int oldest_year{1995}; // first year offered by the archival service

	editor_orthophoto() = default;
	~editor_orthophoto();
	editor_orthophoto(editor_orthophoto const &) = delete;
	editor_orthophoto &operator=(editor_orthophoto const &) = delete;

	// the tiles over a rectangle of the world (x, z; what the camera sees), within the reach around the camera, asked for before anything
	// else, the ones which failed tried again at once. returns: how many were put at the front of the queue
	std::size_t hurry(glm::dvec2 const &Min, glm::dvec2 const &Max, glm::dvec3 const &Camera);
	bool enabled() const { return m_enabled; }
	// disabling drops the queue and returns the gpu memory of the resident tiles
	void enabled(bool State);
	config const &settings() const { return m_config; }
	// side of a tile in metres: tile_size, or a multiple of it for the map layers with larger tiles
	double tile_side() const { return m_tile; }
	// the line of the scenery (//$o): whether the imagery is on and, with Origin, where the scenery lies; the rest of the settings
	// are the user's
	static std::string mark(config const &Config, bool Enabled, bool Origin);
	static bool read_mark(std::string const &Text, config &Config, bool &Enabled);
	// changes of year / resolution invalidate resident tiles, the rest applies immediately
	void settings(config const &Config);
	void ground_source(ground_query Query) { m_ground = std::move(Query); }
	void height_source(height_query Query) { m_height = std::move(Query); }
	// the heights the ground will have where there's none yet, as of the terrain model on its way: a tile laid out before its
	// ground comes lies there, or level with the tiles beside, rather than at the height of the layer far below or above. A tile
	// doesn't wait for its ground: with nothing to go by it lies flat at the height of the ground last found, and goes onto the
	// ground once it comes
	void guess_source(height_query Query) { m_guess = std::move(Query); }
	// the 4K photos asked for around the camera by themselves, the view zoomed in (see photo_rules::hires_wanted), besides the setting
	// for them; the download area is put into the cache in the products of the setting alone
	void zoom_hires(bool const Hires) { m_zoom_hires = Hires; }
	bool zoom_hires() const { return m_zoom_hires; }
	// the tiles around the camera, and the ones of the area, which failed and wait to be tried again: their rectangles (x, z)
	std::vector<std::pair<glm::dvec2, glm::dvec2>> failed() const;
	// why the last download that failed did, in plain words (an English message, see photo_rules::failure_reason); empty: none failed
	std::string last_failure() const;
	// the area the imagery is downloaded in, a polygon of PUWG 1992 (easting, northing): its tiles go to the disk cache in the
	// background, the products the settings ask for, whether the layer is shown or not, and no tile outside it is asked for around
	// the camera. Empty: no area, the tiles around the camera as before
	void area(std::vector<glm::dvec2> Polygon);
	std::vector<glm::dvec2> const &area() const { return m_area; }
	// the download in the background held, or going on
	void area_paused(bool const Paused);
	// whether the area is downloaded ahead at all; the tiles around the camera are, whenever the layer is shown
	void area_download(bool const On);
	// the squares (x, z) in the world of the tiles of the area the service didn't give
	using area_square = std::pair<glm::dvec2, glm::dvec2>;
	std::vector<area_square> area_failed() const;
	// world (x, z) and PUWG 1992 (easting, northing), by the origin of the scenery
	glm::dvec2 to_puwg(glm::dvec2 const &World) const { return {m_config.east - World.x, m_config.north + World.y}; }
	glm::dvec2 to_world(glm::dvec2 const &Puwg) const { return {m_config.east - Puwg.x, Puwg.y - m_config.north}; }
	// the area kept in the scenery, as the lines after its mark
	static std::vector<std::string> area_lines(std::vector<glm::dvec2> const &Polygon);
	static std::vector<glm::dvec2> read_area(std::vector<std::string> const &Lines);
	// samples the ground again (after it was edited); tiles are refitted progressively
	void refit();
	// the tiles lying at guessed heights sampled again where the ground has come under them
	void ground_arrived();
	// the tiles with the ground sampled under them, and of these the ones at guessed heights
	std::pair<std::size_t, std::size_t> grounded() const;
	// the rectangles (x, z) of the tiles of the imagery asked for and not shown yet
	std::vector<std::pair<glm::dvec2, glm::dvec2>> waiting() const;
	// takes the scene geometry out of the region (e.g. when the editor is left); it's re-created on the next update
	void detach_scene();
	// true for geometry created by the layer, so ground queries can skip it
	static bool owns(gfx::geometry_handle const &Geometry);
	// the photo read for the tracks seen on it (editor/editorPhotoSnap), grey, apart from the tiles shown and whatever they're shown at:
	// the 4K image of a tile where the service has one, else the standard one, from the disk cache or downloaded. For any thread
	class grey_reader
	{
	  public:
		// Tiles: the images kept in the memory at most, 16 MB each
		grey_reader(config const &Config, std::size_t Tiles);
		~grey_reader();
		grey_reader(grey_reader const &) = delete;
		grey_reader &operator=(grey_reader const &) = delete;
		// the photo around a point of the world (x, z), Half m every way, in the pixels of the image where the point is. Empty where there's
		// none; Wait: read or downloaded first, else asked for in the background and empty till it comes
		photo_snap::raster patch(glm::dvec2 const &Centre, double Half, bool Wait);
		// what is read or downloaded for a patch waited for is given up: the reader answers with no photo from then on
		void stop() { m_stop = true; }
		// a photo of the self-test in place of the tiles
		void fixed(std::optional<photo_snap::raster> Photo) { m_fixed = std::move(Photo); }
		bool reads(config const &Config) const;

	  private:
		using key = std::pair<int, int>;
		struct picture
		{
			int size{0}; // pixels a side, 0: no photo there
			std::vector<std::uint8_t> grey;
			std::uint64_t used{0};
		};
		std::shared_ptr<picture const> get(key const &Key, bool Wait);
		std::shared_ptr<picture> read(key const &Key) const;
		void keep(key const &Key, std::shared_ptr<picture> const &Picture);
		config m_config;
		std::size_t m_most;
		std::optional<photo_snap::raster> m_fixed;
		std::mutex m_mutex;
		std::map<key, std::shared_ptr<picture>> m_pictures;
		std::set<key> m_asked;
		// the images read now for a patch waited for: the other threads which need one wait for it rather than read it again
		std::map<key, std::shared_future<std::shared_ptr<picture const>>> m_reading;
		std::uint64_t m_use{0};
		std::atomic<bool> m_stop{false};
		std::vector<std::future<void>> m_loading;
	};
	// the reader of the photo as it's set now, for the cursor; and one of its own for a search over a long way
	photo_snap::raster grey_patch(glm::dvec2 const &Centre, double Half);
	std::shared_ptr<grey_reader> reader(std::size_t Tiles) const;
	// a photo of the world in place of the tiles, for the self-test
	void grey_override(std::optional<photo_snap::raster> Photo) { m_grey_override = std::move(Photo); }

	// main thread, once per frame: schedules tiles around the camera and uploads finished ones
	void update(glm::dvec3 const &Camera);
	// main thread, inside an ImGui frame: emits the overlay into the background draw list.
	// ViewProjection must map camera-relative world positions (world - CameraPos) to clip space.
	void draw(glm::mat4 const &ViewProjection, glm::dvec3 const &CameraPos, float ScreenWidth, float ScreenHeight) const;
	// forgets pending (not yet started) downloads, e.g. when the editor is left
	void cancel_pending();
	// drops resident tiles and deletes the on-disk cache; enabled tiles are fetched again
	void clear_cache();
	// clears failure state so failed tiles are attempted again
	void retry_failed();

	statistics stats() const;
	// false when the build has no http client; cached tiles are still shown
	static bool can_download();
	// what a WMS tells of itself in its capabilities: its title, its fees and access constraints, its layers with a name and whether it
	// draws in EPSG:2180, the one the tiles are laid out in. Blocking, for a thread of its own
	struct service_info
	{
		std::string title;
		std::string terms;
		std::vector<std::pair<std::string, std::string>> layers; // name, title
		bool puwg{false};
		std::string error;
	};
	// Stop: true to give the reading up
	static service_info describe(std::string const &Service, std::function<bool()> const &Stop = {});
	static std::string cache_directory();

  private:
	using tile_key = std::pair<int, int>; // (easting index, northing index) on the PUWG tile grid

	struct source
	{
		int year{0};
		bool hires{false};
		std::string layer;
		double tile{tile_size};
		std::string service;
		std::string layers;

		bool operator==(source const &) const = default;
	};

	struct job
	{
		tile_key key;
		int level{0};        // requested texture size in pixels
		std::uint8_t alpha{255}; // baked into the texture, for translucency in the scene
		source src;
		std::uint32_t generation{0};
		bool fine{false}; // the 4K image of the tile is wanted as well, now or for the download area: what's shown first is made of it
	};

	struct result
	{
		tile_key key;
		int level{0};
		std::uint8_t alpha{255};
		std::uint32_t generation{0};
		bool ok{false};
		bool empty{false}; // no imagery for this place/year: nothing to draw
		int width{0};
		int height{0};
		std::vector<std::uint8_t> pixels; // RGBA8, first row = north edge
	};

	struct texture_slot
	{
		int index{-1}; // names the texture and its material
		texture_handle texture{null_handle};
		material_handle material{null_handle}; // created on first use by the scene geometry
	};

	struct tile
	{
		texture_slot slot;
		int level{0};     // size of the imagery currently held (0 = nothing yet)
		int requested{0}; // level of the job scheduled for this tile (0 = none)
		std::uint8_t alpha{255};           // alpha of the imagery currently held
		std::uint8_t requested_alpha{255}; // alpha of the scheduled job
		bool empty{false};
		int failures{0};
		double retry_at{0.0}; // steady clock seconds
		// ground fit
		bool grounded{false};             // ground was sampled
		std::vector<float> heights;       // (ground_grid+1)^2 world Y, rows north->south, columns west->east; empty if no ground
		float height_min{0.0f};
		float height_max{0.0f};
		std::vector<glm::dvec3> surface;  // upward facing ground triangles clipped to the tile (3 vertices each)
		bool guessed{false};              // no ground under it when sampled: the heights guessed, from the terrain model or the tiles beside
		std::optional<float> flat;        // nothing at all to go by when sampled: flat at the height of the ground found last
		// the points of the grid of the heights the ground didn't answer when sampled (rows north->south, as heights): filled from
		// the points beside or guessed, and sampled again once the ground comes under one of them
		std::vector<std::uint16_t> unanswered;
		// scene geometry
		scene::basic_section *section{nullptr}; // section holding the shape (nullptr = not in the scene)
		scene::basic_cell *cell{nullptr};       // set instead of the section's shape list when the shape is translucent
		gfx::geometry_handle geometry{0, 0};
		std::size_t capacity{0};                // vertex count of the geometry chunk
		bool scene_dirty{true};                 // the shape needs to be rebuilt
	};

	static int level_for(int Distance, int HiresReach);
	// how many tiles away from the camera the 4K photos reach: 1 with the setting for them, the 3 x 3 tiles around it; 0 by the zoom
	// alone, the tile under the camera, about 85 MB of the memory of the graphics card rather than 0.75 GB; -1 none
	int hires_reach() const;
	// the level a tile is asked for at first: a tile showing nothing yet takes the standard image before the 4K one
	static int first_level(tile const &Tile, int Level);
	// the tile is outside the download area set, which then has no imagery asked for it
	bool outside_area(tile_key const &Key) const;
	// a tile of the view hurried: put at the front of the queue unless it's shown as it should be. true: counted among the hurried
	bool hurry_tile(tile_key const &Key, int Distance);
	tile_key camera_tile(glm::dvec3 const &Camera) const;
	glm::dvec2 tile_corner(tile_key const &Key) const; // world (x,z) of the north-west corner
	void take_results(double const Now);
	// of the tile from the one of the camera (Chebyshev)
	int camera_distance(tile_key const &Key) const;
	void settle_alpha(double const Now);
	void evict_tiles();
	void request_tile(tile_key const &Key, double const Now);
	std::map<tile_key, tile>::iterator nearest_ungrounded();
	void schedule(tile_key const &Key, tile &Tile, int Level, std::uint8_t Alpha);
	// the 4K image of the tile is to be downloaded anyway
	bool wants_fine(tile_key const &Key) const;
	std::uint8_t texture_alpha() const; // alpha the textures should carry with the current settings
	std::size_t apply(result &Result, double Now); // returns bytes uploaded
	void release_tile(tile &Tile);
	texture_slot acquire_slot();
	void sample_ground(tile_key const &Key, tile &Tile);
	std::vector<std::uint16_t> unanswered_points(std::vector<float> const &Heights, glm::dvec2 const &Corner, bool Surface) const;
	void borrow_heights(tile_key const &Key, glm::dvec2 const &Corner, std::vector<float> &Heights) const;
	// the ground has come under a point of the tile which had none when it was sampled
	bool ground_came(tile_key const &Key, tile const &Tile) const;
	// the height of the ground sampled under a tile beside Own at the point, the tiles with guessed heights left out
	bool sampled_height(tile_key const &Own, double const X, double const Z, float &Height) const;
	void build_shape(tile_key const &Key, tile &Tile);
	bool store_geometry(gfx::vertex_array &Vertices, tile &Tile);
	void remove_shape(tile &Tile) const;
	void release_geometry(tile &Tile);
	void update_scene();
	void start_workers();
	void worker();
	std::deque<job>::iterator nearest_job();
	bool area_ready() const;
	bool next_job(job &Current, editor_download::ticket &Area, source &AreaSource);
	// tiles of the area put into the disk cache
	void fetch_area(editor_http::client &Client, editor_download::ticket const &Ticket, source const &Source);
	// a tile read and handed over to the main thread
	void load(editor_http::client &Client, job const &Current, std::function<bool()> const &Stopping);
	// the tiles of the area queued for the download in the background again
	void restart_prefetch();

	config m_config;
	double m_tile{tile_size};
	bool m_enabled{false};
	std::map<tile_key, tile> m_tiles; // main thread only
	tile_key m_camera_tile{0, 0};
	std::vector<texture_slot> m_free_slots; // pool of textures, reused between tiles
	ground_query m_ground;
	height_query m_height;
	height_query m_guess;
	bool m_zoom_hires{false};
	// the height of the ground found last under a tile: a tile with no ground under it yet lies there
	std::optional<float> m_known_height;
	scene::basic_region *m_region{nullptr};                  // region the scene geometry was put into
	std::multimap<std::size_t, gfx::geometry_handle> m_free_chunks; // geometry chunks by capacity, reused between tiles
	// the scene opacity is baked into the textures, which means reading the tiles again; applied once the value settles
	std::uint8_t m_alpha{255};         // in effect
	std::uint8_t m_alpha_pending{255}; // latest requested
	double m_alpha_changed{0.0};       // when the requested value last changed

	std::optional<photo_snap::raster> m_grey_override;
	std::shared_ptr<grey_reader> m_grey;

	std::vector<glm::dvec2> m_area;  // PUWG, empty: no area
	std::set<tile_key> m_area_tiles; // the tiles it touches
	bool m_area_download{true};
	int m_uploads{0};
	int m_stale{0};

	// shared with the workers, guarded by m_mutex
	mutable std::mutex m_mutex;
	std::condition_variable m_wakeup;
	std::deque<job> m_queue;
	std::deque<result> m_done;
	tile_key m_focus{0, 0}; // workers pick the queued tile closest to it
	std::set<tile_key> m_running; // tiles a worker is on: another job of one waits till that one is done
	std::size_t m_running_hires{0}; // of them, the ones of a 4K image
	// the download of the area in the background: the tiles nearest to the camera first, taken when no tile around the camera waits
	editor_download::queue m_prefetch;
	tile_key m_area_focus{0, 0};
	int m_prefetch_workers{0}; // the workers on them now
	std::string m_last_error; // the last failure of a tile around the camera, as the service or the connection told it
	bool m_prefetch_paused{false};
	source m_prefetch_source;
	std::set<tile_key> m_urgent; // asked for by hurry(): workers take these first; guarded by m_mutex

	std::atomic<bool> m_stop{false};
	std::atomic<std::uint32_t> m_generation{1};
	std::vector<std::jthread> m_workers;
};
