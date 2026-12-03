/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <compare>
#include <cstdint>
#include <iosfwd>
#include <optional>

#include <glm/glm.hpp>

// the geometry of the world of the new world format (docs/world-format-eu07.md, section 3): a space, not a map. an absolute
// position is an int64 in micrometres in a Cartesian system fixed to the body; for the Earth that is ECEF (zero in the centre of
// the WGS84 ellipsoid, Z through the pole, X through the prime meridian). differences of positions are exact in integers, and the
// simulation needs no trigonometry: only addition, multiplication, division and the square root. the trigonometric functions here
// (geodetic coordinates) are for importing geographic data and for the sky, never for the simulation
namespace world_geometry {

// micrometres in a metre: the unit is decimal, so 1 mm and 0.1 mm are exact
inline constexpr std::int64_t micrometres_per_metre{1'000'000};

// an absolute position, in micrometres
struct position {
	std::int64_t x{0};
	std::int64_t y{0};
	std::int64_t z{0};

	friend constexpr bool operator==(position const &, position const &) = default;
	friend constexpr position operator+(position const &Left, position const &Right) {
		return {Left.x + Right.x, Left.y + Right.y, Left.z + Right.z};
	}
	friend constexpr position operator-(position const &Left, position const &Right) {
		return {Left.x - Right.x, Left.y - Right.y, Left.z - Right.z};
	}
};

// the position rounded to the nearest micrometre, halves away from zero, as std::llround does on every compiler
position from_metres(glm::dvec3 const &Metres);
// the position in metres, each coordinate correctly rounded to the nearest double
glm::dvec3 to_metres(position const &Position);
// a value of metres as micrometres and back, as above. micrometres() of NaN, of an infinity or of more than about 9.2·10¹² m has no
// meaningful result: a value read from a file goes through checked_micrometres()
std::int64_t micrometres(double Metres);
double metres(std::int64_t Micrometres);
// a value of metres as micrometres when it is finite and fits in an int64; none otherwise, for the importers to report with the file
// and the line
std::optional<std::int64_t> checked_micrometres(double Metres);

// the kinds of body a world is set on (section 4)
enum class body_kind : std::uint8_t {
	// the Earth: the WGS84 ellipsoid
	earth = 0,
	// the shared world of fictional sceneries: the WGS84 ellipsoid, or a sphere of a given radius
	fictional_planet = 1,
	// old .scn compiled 1:1: no curvature, the vertical (0, 1, 0) everywhere, the behaviour of today
	plane = 2,
};

// the body of a world: its kind and its semi-axes in metres, the equatorial a and the polar b (zero for the plane)
struct body {
	body_kind kind{body_kind::plane};
	double a{0.0};
	double b{0.0};

	friend constexpr bool operator==(body const &, body const &) = default;

	static body earth();
	static body plane();
	// a fictional planet on the WGS84 ellipsoid, the default
	static body fictional_planet();
	// a fictional planet as a sphere of the radius, in metres; the radius is positive and finite
	static body fictional_planet(double Radius);

	bool curved() const { return kind != body_kind::plane; }
	// the vertical at the point, in metres in the body's system: the normal of the ellipsoid, (x/a², y/a², z/b²) normalised, with no
	// trigonometry; (0, 1, 0) on the plane. at the very centre of a curved body, where no direction is up, the polar axis (0, 0, 1).
	// the square root is rounded exactly by IEEE, so the result is the same on MSVC and GCC.
	// off the surface it is the normal of the ellipsoid scaled through the point, which turns from the geodetic vertical by about
	// 5e-7 rad per kilometre of height on the Earth: 0.0005 per mille of gradient at 1 km up
	glm::dvec3 up(glm::dvec3 const &Point) const;
	// the point of the surface on the ray from the centre of the body through the direction (not normalised): the ellipsoid
	// scaled along the ray; meaningless on the plane
	glm::dvec3 surface_along(glm::dvec3 const &Direction) const;
	// the square of the first eccentricity, e² = 1 - b²/a²
	double eccentricity_squared() const;
};

// the body written as a record of 17 bytes, little-endian: the kind, then a and b; a record of an unknown kind, with axes out of
// order, or of the Earth with other axes than WGS84's doesn't read
void write(std::ostream &Output, body const &Body);
bool read(std::istream &Input, body &Body);

// the body the world being simulated is set on: the plane, unless a world on a curved body is loaded (docs/world-format-eu07.md, step 5).
// set only while a scenery loads, before the physics runs: every vehicle reads it in each step, so it doesn't change during a simulation
body const &current_body();
void set_current_body(body const &Body);

// the gradient of a track under a vehicle: minus the share of the unit vector along the vehicle that goes up, the vertical taken at
// the vehicle. on the plane exactly -Front.y, as the physics has always had it; on a curved body against the local vertical, which
// turns by 0.157 mrad per kilometre, so not one vertical per segment (docs/world-format-eu07.md, section 6)
double track_gradient(body const &Body, glm::dvec3 const &Front, glm::dvec3 const &Position);

// a point of the current body raised by a height along its vertical at the point: its y alone on the plane, as always
void raise(glm::dvec3 &Point, double Height);
// the vector that raises a point of the current body by a height: (0, Height, 0) on the plane
glm::dvec3 lift(glm::dvec3 const &Point, double Height);

// the local frame of the body at a point, as the axes of .scn have it: the rows are the west, the vertical and the north at the
// point, in the body's system, so the frame times a vector of the body gives it in the local axes (x to the west, y up, z to the
// north). the renderer turns the world with it at the camera, so that its up is +y there (docs/world-format-eu07.md, step 4).
// exactly the identity on the plane. at a pole, where the north isn't defined, the west is taken along -y of the body
glm::dmat3 local_frame(body const &Body, glm::dvec3 const &Point);

// geodetic coordinates on an ellipsoid: latitude and longitude in radians, the height above the ellipsoid in metres. for import and
// for the sky only
struct geodetic {
	double latitude{0.0};
	double longitude{0.0};
	double height{0.0};
};

// metres in the body's system; both need a curved body, and give zero on the plane
glm::dvec3 to_cartesian(body const &Body, geodetic const &Point);
// iterated to convergence, below a micrometre of height anywhere outside the very centre of the body
geodetic to_geodetic(body const &Body, glm::dvec3 const &Point);

} // namespace world_geometry
