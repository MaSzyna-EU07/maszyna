/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <atomic>
#include <cstdint>
#include <future>
#include <memory>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include <glm/glm.hpp>

#include "editor/editorHttp.hpp"

struct ImDrawList;
struct ImVec2;

// the place of a scenery in Poland: PUWG 1992 (EPSG:2180), the metres of the Polish maps, as (east, north)
namespace editor_geo
{

glm::dvec2 to_puwg(double const Latitude, double const Longitude);
// latitude, longitude
glm::dvec2 to_degrees(glm::dvec2 const &Point);
// two numbers as a map gives them: degrees (latitude, longitude, as the online maps copy them) or the X and Y of PUWG 1992
// (north, then east, as geoportal.gov.pl shows them); false when they're neither, or the place isn't in Poland
bool parse_place(std::string const &Text, glm::dvec2 &Point);
bool in_poland(glm::dvec2 const &Point);

} // namespace editor_geo

// the map of Poland to pick a place on: the base map of OpenStreetMap from geoportal.gov.pl, or zoomed in the aerial photos of
// geoportal.gov.pl, the wheel zooms it, a drag moves it, a click picks the place
class editor_map
{
  public:
	editor_map() = default;
	~editor_map();
	editor_map(editor_map const &) = delete;
	editor_map &operator=(editor_map const &) = delete;

	// at the cursor, Size big; true when a place was clicked
	bool render(glm::vec2 const &Size);
	// the credit of the map drawn: of the foreign layer (editor/foreign_sources.txt), empty for the map of geoportal.gov.pl
	static std::string credit();
	void pick(glm::dvec2 const &Point);
	// the map goes there, at most Scale m a pixel
	void show(glm::dvec2 const &Point, double const Scale = 4.0);
	// the map moves and zooms in or out to show the rectangle whole, with a margin around it
	void fit(glm::dvec2 const &Low, glm::dvec2 const &High);
	bool picked() const { return m_picked; }
	glm::dvec2 const &point() const { return m_point; }
	// where the last click was; with picking off a click leaves the place picked as it is, the caller takes the point
	glm::dvec2 const &clicked() const { return m_clicked; }
	void picking(bool const Picking) { m_picking = Picking; }
	// m a pixel, the zoom of the map
	double scale() const { return m_scale; }
	// an area drawn over the map, of PUWG points: closed, it's filled; open, its points are shown, being drawn
	void outline(std::vector<glm::dvec2> Points, bool const Closed)
	{
		m_outline = std::move(Points);
		m_outline_closed = Closed;
	}
	// the points of an open outline can be dragged, and taken out with Shift and a click; without it a drag moves the map from them too
	void corners(bool const Moving) { m_corners = Moving; }
	struct corner_change
	{
		std::size_t index{0};
		glm::dvec2 to{0.0};
		bool removed{false};
	};
	// what the last render did to a point: the outline is the caller's, to be given changed
	std::optional<corner_change> const &changed() const { return m_corner_change; }
	// a line written at the bottom of the map, a word of what a click does there; empty: none
	void hint(std::string Text) { m_hint = std::move(Text); }
	// the aerial photos of geoportal.gov.pl (the orthophoto the editor lays under the scenery, the same service) in place of the map
	// where it's zoomed in enough to tell them apart; further out the map. Switched in the corner of the map
	bool photos() const { return m_photos; }
	// the image shown is of the photos, not of the map: whose it is, is told under it
	bool photos_shown() const { return m_texture != 0 && m_image_photo; }
	void photos(bool const Photos);
	// the tracks of the railway drawn over the map and the photos (map_tracks), from the topographic database of GUGiK: the map has them
	// as a thin grey line. Switched in the corner of the map
	bool tracks() const { return m_tracks.shown; }
	void tracks(bool const Tracks);
	// m a pixel up to which the photos are shown, further out the map
	static constexpr double photo_scale{40.0};

  private:
	struct image
	{
		glm::dvec2 low{0.0};
		glm::dvec2 high{0.0};
		int width{0};
		int height{0};
		std::vector<std::uint8_t> pixels;
		std::string error;
		bool photo{false}; // of the aerial photos, not of the map
	};

	// the map as it lies on the screen in the frame drawn
	struct MapView
	{
		glm::vec2 mouse{0.f};
		glm::vec2 middle{0.f};
		bool hovered{false};
	};
	glm::dvec2 worldAt(glm::vec2 const &Screen, glm::vec2 const &Middle) const;
	ImVec2 screenAt(glm::dvec2 const &World, glm::vec2 const &Middle) const;
	void navigate(MapView const &View, bool const Active);
	// the point of the outline under the cursor
	std::optional<std::size_t> cornerAt(MapView const &View) const;
	void drawOutline(ImDrawList &Drawlist, MapView const &View) const;
	std::string statusLine(MapView const &View) const;

	void request(glm::vec2 const &Size);
	// the tracks are asked for apart from the map: their service is slow at times, the map doesn't wait for it
	void requestTracks(glm::vec2 const &Size);
	void uploadTracks();
	void releaseTracks();
	void drawTracks(ImDrawList &Drawlist, MapView const &View) const;
	// the request in a thread of its own; only when none is running
	void start(std::packaged_task<image()> Task);
	void upload();
	void release();

	glm::dvec2 m_centre{515000.0, 460000.0};
	double m_scale{1000.0}; // m a pixel
	bool m_fitted{false};
	double m_changed{0.0};
	bool m_dirty{true};
	glm::vec2 m_pressed{0.f};
	bool m_dragging{false};
	std::future<image> m_request;
	std::atomic<bool> m_closing{false}; // the download of the map is given up: the map goes
	// of the worker, one after another: made by the first one, its connection kept for the next
	std::unique_ptr<editor_http::client> m_client;
	std::jthread m_worker; // runs the request; declared after what the request uses, so it is joined first
	struct TrackLayer
	{
		bool shown{true};
		bool dirty{true}; // to be asked for, at the place of the map
		glm::dvec3 place{0.0}; // the centre and the zoom they were last wanted at
		bool tooFar{false}; // the map is zoomed out too far for them
		std::string error;
		std::atomic<bool> givenUp{false}; // the map moved on: what is asked for isn't wanted any more
		std::future<image> request;
		std::unique_ptr<editor_http::client> client;
		std::jthread worker; // declared after what the request uses, so it is joined first
		std::uint64_t texture{0};
		glm::dvec2 low{0.0};
		glm::dvec2 high{0.0};
	};
	TrackLayer m_tracks;
	std::uint64_t m_texture{0};
	glm::dvec2 m_image_low{0.0};
	glm::dvec2 m_image_high{0.0};
	std::string m_error;
	bool m_picked{false};
	glm::dvec2 m_point{0.0};
	bool m_picking{true};
	glm::dvec2 m_clicked{0.0};
	glm::vec2 m_size{0.f}; // of the last render
	std::vector<glm::dvec2> m_outline;
	bool m_outline_closed{false};
	bool m_corners{false};
	bool m_shift{false};
	std::optional<std::size_t> m_grabbed; // the point of the outline under the button pressed
	std::optional<corner_change> m_corner_change;
	std::string m_hint;
	bool m_photos{true};
	bool m_image_photo{false}; // the image shown is of the photos, told under it
};
