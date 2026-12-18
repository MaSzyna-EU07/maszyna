/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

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
// and orientation through frame() at its point
struct scenery_placement {
	body Body{body::plane()};
	placement Placement{};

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

// the grid EU07-424 of the fictional sceneries (the //$g EU07-424 <east> <north> lines, kilometres) on the shared fictional planet:
// the whole grid is one projection around its anchor, the point of latitude 0 and longitude 0, where the grid point of 500 km east
// and 500 km north lies, with the north of the grid the north of the planet. so the sceneries of the grid join each other exactly
inline constexpr double eu07_424_anchor_east{500.0};
inline constexpr double eu07_424_anchor_north{500.0};
placement eu07_424_anchor();
// a point of a scenery whose zero lies at the grid point given in kilometres, in the axes of .scn around the anchor of the grid
glm::dvec3 eu07_424_grid_point(double EastKm, double NorthKm, glm::dvec3 const &Local);

} // namespace world_geometry
