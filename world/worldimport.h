/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <optional>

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

// a flat scenery put onto a body as it is read (world.planet): every point the loader places goes through place(), every direction
// and orientation through frame() at its point
struct scenery_placement {
	body Body{body::plane()};
	placement Placement{};

	glm::dvec3 place(glm::dvec3 const &Local) const;
	glm::dmat3 frame(glm::dvec3 const &Local) const;
	// the point of the scenery placed at a point of the world: the inverse of place(), to the micrometre of its positions
	glm::dvec3 locate(glm::dvec3 const &World) const;
};
// the placement of the scenery being read, nullptr when it stays on the plane as it always did
scenery_placement const *current_scenery_placement();
void set_scenery_placement(scenery_placement const &Placement);
void clear_scenery_placement();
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

// the grid EU07-424 of the fictional sceneries (the //$g EU07-424 <east> <north> lines, kilometres) on the shared fictional planet:
// the whole grid is one projection around its anchor, the point of latitude 0 and longitude 0, where the grid point of 500 km east
// and 500 km north lies, with the north of the grid the north of the planet. so the sceneries of the grid join each other exactly
inline constexpr double eu07_424_anchor_east{500.0};
inline constexpr double eu07_424_anchor_north{500.0};
placement eu07_424_anchor();
// a point of a scenery whose zero lies at the grid point given in kilometres, in the axes of .scn around the anchor of the grid
glm::dvec3 eu07_424_grid_point(double EastKm, double NorthKm, glm::dvec3 const &Local);

} // namespace world_geometry
