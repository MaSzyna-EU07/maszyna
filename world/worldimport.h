/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <numbers>
#include <optional>
#include <string>

#include <glm/glm.hpp>

#include "world/worldgeometry.h"

// putting a flat scenery onto a curved body (docs/world-format-eu07.md, section 4, step 6 of section 13): an explicit import, not the
// default path; an old .scn read directly stays on the plane body. the azimuthal equidistant projection around the zero of the scenery:
// the distance and the direction from the zero are kept exactly, the lengths across shrink on the sphere by sin(rho / R) / (rho / R),
// by about (rho / R)^2 / 6, under 2 cm per kilometre for a scenery of 127 km across. heights and the vertical stay: the plane bends
// over the body
namespace world_geometry {

// where a flat scenery goes on a curved body: the point of its zero (latitude and longitude in radians, height above the body in
// metres) and the azimuth of its z axis, its north, in radians clockwise from the north of the body
struct placement {
	double latitude{0.0};
	double longitude{0.0};
	double azimuth{0.0};
	double height{0.0};
};

// the point of the body for a point of the flat scenery, in the axes of .scn (x to the west, y up, z to the north), by the azimuthal
// equidistant projection around the placement: the point at the distance of the local one from the zero, along the geodesic of the
// body that leaves the zero in its direction (Vincenty's direct formula; on a sphere the great circle), the height along the vertical
position place_on_body(body const &Body, placement const &Placement, glm::dvec3 const &Local);

// the axes of .scn at a point of the flat scenery, put on the body: the columns are the world directions of x (west), y (up) and z (north)
// there. y is the vertical of the body at the placed point and z the direction the projection takes the north of the scenery to,
// across the vertical; the frame is orthonormal and right-handed. a direction of the scenery at the point goes onto the body as
// frame * direction
glm::dmat3 placement_frame(body const &Body, placement const &Placement, glm::dvec3 const &Local);

// a block of a flat scenery kept in the axes of the scenery (a section of the cache of the shapes), put onto the body whole: turned by
// the frame of the placement at its middle and moved to where the placement puts that middle, so its vertices are moved as one rather
// than each by the projection. a point of the block at the distance d from its middle stays in the tangent plane there, d^2 / 2R above
// the bent plane the projection puts it on, R the radius of the body: under 2 cm at 500 m and 4 cm at 707 m (the corner of a section of
// 1 km) on the Earth's size. the middle itself lands exactly
struct block_frame {
	glm::dvec3 centre{0.0}; // the middle of the block, in the axes of the scenery
	glm::dvec3 placed{0.0}; // the middle put onto the body
	glm::dmat3 frame{1.0};  // the axes of the scenery there (scenery_placement::frame())

	// a point of the block put onto the body
	glm::dvec3 point(glm::dvec3 const &Local) const {
		return placed + frame * (Local - centre);
	}
	// a direction of the block put onto the body
	glm::dvec3 vector(glm::dvec3 const &Local) const {
		return frame * Local;
	}
	// a point of the world back in the axes of the block: the inverse of point()
	glm::dvec3 local(glm::dvec3 const &World) const {
		return centre + glm::transpose(frame) * (World - placed);
	}
};

// a flat scenery put onto a body as it is read (world.planet): every point the loader places goes through place(), every direction
// and orientation through frame() at its point. Shift: where the zero of the scenery lies in the axes of .scn around the zero of the
// placement, for a scenery of a grid projected as a whole around its anchor (eu07_424_grid_point()); none otherwise
struct scenery_placement {
	body Body{body::plane()};
	placement Placement{};
	glm::dvec3 shift{0.0};

	glm::dvec3 place(glm::dvec3 const &Local) const;
	glm::dmat3 frame(glm::dvec3 const &Local) const;
	// the point of the scenery placed at a point of the world: the inverse of place(), to the micrometre of its positions
	glm::dvec3 locate(glm::dvec3 const &World) const;
	// the frame a block of the scenery whose middle is the point goes onto the body with
	block_frame block(glm::dvec3 const &Centre) const;
};
// the placement of the scenery being read, nullptr when it stays on the plane as it always did
scenery_placement const *current_scenery_placement();
// sets the placement of the scenery being read, which is the placement of the session too (session_scenery_placement())
void set_scenery_placement(scenery_placement const &Placement);
// the scenery is read: what is made from then on is made from what was placed. the placement of the session stays
void clear_scenery_placement();
// the placement the scenery of the session was put onto the body with, kept once it is read: what is made later of what it read (the
// regions of the logic loaded as the simulation runs, the tiles of the surroundings, the blocks of the cache of the shapes) goes where
// the rest went. nullptr when the scenery stays on the plane
scenery_placement const *session_scenery_placement();
// a scenery of the plane is to be read: no placement, neither of the scenery being read nor of the session
void forget_scenery_placement();
// the placement of the session set as that of the scenery being read for the life of the scope, for the part of the scenery read once
// the rest is (a region of the logic loaded as the simulation runs); does nothing when there is none, or one is set already
class scenery_placement_scope {
public:
	scenery_placement_scope();
	~scenery_placement_scope();
	scenery_placement_scope(scenery_placement_scope const &) = delete;
	scenery_placement_scope &operator=(scenery_placement_scope const &) = delete;

private:
	bool m_active{false};
};
// a point of the scenery being read as it goes into the world: put on the body while a placement is set, as it was otherwise
glm::dvec3 scenery_point(glm::dvec3 const &Local);
// the placement of the scenery being read put aside for as long as the object lives, and set again after it: for what is made of
// points in the world already, such as the paths of the lanes a road makes of its placed axis
class PlacementPause {
  public:
	PlacementPause();
	~PlacementPause();
	PlacementPause(PlacementPause const &) = delete;
	PlacementPause &operator=(PlacementPause const &) = delete;

  private:
	std::optional<scenery_placement> paused;
};
// the reverse of a pause: a placement kept from the load set again for as long as the object lives, where none is set already, and
// taken away after it. for what is made of the points of a scenery read onto a body after its load, such as the spans and the parts
// the catenary of its files makes as the temperature or the wind moves them; nothing with no placement given
class PlacementResume {
  public:
	explicit PlacementResume(std::optional<scenery_placement> const &Placement);
	~PlacementResume();
	PlacementResume(PlacementResume const &) = delete;
	PlacementResume &operator=(PlacementResume const &) = delete;

  private:
	bool resumed{false};
};

// where a scenery without a georeference goes on the fictional planet: its zero at the centre of Poland, with the north of the scenery
// the north of the planet, so the sun and the moon are those of the plane (cSun and cMoon are set to 19 E, 52 N there)
inline constexpr double defaultAnchorLatitude{52.0 * std::numbers::pi / 180.0};
inline constexpr double defaultAnchorLongitude{19.0 * std::numbers::pi / 180.0};
placement DefaultAnchor();

// the grid EU07-424 of the fictional sceneries (the //$g EU07-424 <east> <north> lines, kilometres) on the shared fictional planet:
// the whole grid is one projection around its anchor, the default anchor (DefaultAnchor()), where the grid point of 500 km east and
// 500 km north lies, with the north of the grid the north of the planet. so the sceneries of the grid join each other exactly
inline constexpr double eu07_424_anchor_east{500.0};
inline constexpr double eu07_424_anchor_north{500.0};
placement eu07_424_anchor();
// a point of a scenery whose zero lies at the grid point given in kilometres, in the axes of .scn around the anchor of the grid
glm::dvec3 eu07_424_grid_point(double EastKm, double NorthKm, glm::dvec3 const &Local);

// a transverse Mercator projection of an ellipsoid, with the latitude of its origin at the equator (a, f: the semi-major axis in
// metres and the flattening; the central meridian in radians; the scale on it; the false easting and northing in metres)
struct TransverseMercator {
	double a{0.0};
	double f{0.0};
	double centralMeridian{0.0};
	double scale{1.0};
	double falseEasting{0.0};
	double falseNorthing{0.0};
};
// PUWG 1992 (EPSG:2180): the GRS80 ellipsoid, the central meridian 19 E, the scale 0.9993, the false easting 500 km and the false
// northing -5300 km
inline constexpr TransverseMercator puwg1992_projection{6'378'137.0, 1.0 / 298.257'222'101, 19.0 * std::numbers::pi / 180.0, 0.9993, 500'000.0, -5'300'000.0};
// a point of the grid of a projection on the ellipsoid: the latitude and the longitude in radians, and the convergence of the meridians
// there, the azimuth of the north of the grid in radians clockwise from the true north: positive east of the central meridian in the
// northern hemisphere
struct GridPlace {
	double latitude{0.0};
	double longitude{0.0};
	double convergence{0.0};
};
// the place of a point of the grid, east and north in metres, by the series of Krueger to the fourth power of the third flattening
// (Karney 2011): to a fraction of a millimetre over the whole of Poland
GridPlace GridToGeodetic(TransverseMercator const &Projection, double East, double North);
// the point of the grid of a place, latitude and longitude in radians: east (x) and north (y) in metres
glm::dvec2 GeodeticToGrid(TransverseMercator const &Projection, double Latitude, double Longitude);

// what the //$g line of the main .scn of a scenery gives for its place on the fictional planet: the system and the point of its zero,
// metres for PUWG 1992, kilometres for EU07-424; none for no line, or for a system the game doesn't know
enum class SceneryGrid {
	none,
	puwg1992,
	eu07424,
};
struct SceneryGeoreference {
	SceneryGrid grid{SceneryGrid::none};
	double east{0.0};
	double north{0.0};
};
// the placement of a scenery on the body by its georeference. PUWG 1992: the zero at its place, the north of the scenery along the
// north of the grid there, the lengths those of the file (not scaled by the scale of the projection); EU07-424: the shared projection
// of the grid; none: the default anchor
scenery_placement PlacementOf(body const &Body, SceneryGeoreference const &Georeference);
// the text of the placement for the keys of the caches made of the scenery on the body: the body, the default anchor and the
// georeference, to the last bit, so that a cache made with another anchor or another //$g line isn't read
std::string PlacementKey(body const &Body, SceneryGeoreference const &Georeference);

} // namespace world_geometry
