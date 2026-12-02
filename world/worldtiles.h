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
#include <compare>
#include <cstddef>
#include <cstdint>
#include <iosfwd>

#include <glm/glm.hpp>
#include <glm/gtc/quaternion.hpp>

#include "world/worldgeometry.h"

// the tiles of the new world format (docs/world-format-eu07.md, section 3): a cube grid of the sphere. the 6 faces of a cube are
// projected onto the body, each split by a quadtree. the layout of the faces, the quadratic transform between the face and the cube
// and the Hilbert order follow the documented scheme of S2, so the ids are those S2 gives its cells: neighbouring tiles lie close
// together in the order, across the edges of the faces too. level 13 gives tiles of about 1.2 km on the Earth. the grid is defined
// on the directions from the centre of the body, so it is the same on any ellipsoid; the plane body has no cube and isn't tiled here
namespace world_geometry {

inline constexpr int face_count{6};
inline constexpr int max_tile_level{30};
// the level of the tiles of the surroundings, about 1.2 km (section 14)
inline constexpr int surroundings_tile_level{13};
// the level of the regions of the logic, about 9.8 km (sections 5 and 14)
inline constexpr int logic_region_level{10};

// a tile: 3 bits of the face, 2 bits per level of the position along the Hilbert curve of the face, then a marker bit, as S2's
// cell id. zero is no tile
class tile_id {
public:
	constexpr tile_id() = default;
	// a tile from its raw id; no tile when the id isn't a valid one
	static tile_id from_raw(std::uint64_t Raw);
	// the tile of the face at the level whose quadtree coordinates are I and J, each below 2^Level; no tile out of range
	static tile_id from_face_ij(int Face, int Level, std::uint32_t I, std::uint32_t J);

	constexpr std::uint64_t raw() const { return m_id; }
	bool valid() const;
	int face() const;
	int level() const;

	struct face_ij {
		int face{0};
		std::uint32_t i{0};
		std::uint32_t j{0};
	};
	// the face and the coordinates at the tile's own level
	face_ij to_face_ij() const;

	tile_id parent() const;
	tile_id parent(int Level) const;
	std::array<tile_id, 4> children() const;
	// the four tiles of the same level that share an edge with this one, across the edges of the faces too: below, right, above
	// and left in the coordinates of this tile's face
	std::array<tile_id, 4> edge_neighbours() const;
	// the next tile of the same level along the Hilbert order, from the last tile of the last face back to the first of the first
	tile_id next_wrapped() const;

	friend constexpr auto operator<=>(tile_id const &, tile_id const &) = default;

private:
	constexpr explicit tile_id(std::uint64_t const Raw) : m_id{Raw} {}
	std::uint64_t lowest_bit() const { return m_id & (~m_id + 1); }

	std::uint64_t m_id{0};
};

// the tile of the level that holds the direction from the centre of the body (of any non-zero length)
tile_id tile_at(glm::dvec3 const &Direction, int Level);
// the direction from the centre of the body to the middle of the tile, of unit length
glm::dvec3 centre_direction(tile_id Tile);
// the direction to the corner of the tile, of unit length: 0 at the lowest coordinates of the face, then counter-clockwise
glm::dvec3 corner_direction(tile_id Tile, int Corner);

// the local frame of a tile, written in the data so that the game never computes it: the anchor, in micrometres, and the rotation
// from the tile's axes to the body's. the axes are those of .scn: x to the west, y up, z to the north
struct tile_frame {
	tile_id tile;
	position anchor;
	glm::dquat orientation{1.0, 0.0, 0.0, 0.0};

	friend bool operator==(tile_frame const &, tile_frame const &) = default;
};

// the frame of a tile of a curved body, made when a world is compiled or imported: the anchor on the ellipsoid's normal through the
// point of the surface in the middle of the tile, raised by the height (the mean height of the tile's terrain, so that the int32
// micrometres of the tile cover mountains too), and the axes of the vertical there and of the north. at a pole, where the north
// has no direction, z points away from the meridian of 180 degrees
tile_frame make_frame(body const &Body, tile_id Tile, double Height = 0.0);

// a position in metres in the tile's frame; the difference is taken in integers, exactly, before it turns into double
glm::dvec3 to_local(tile_frame const &Frame, position const &Position);
// a point of the tile's frame, in metres, as a position, rounded to the micrometre
position to_position(tile_frame const &Frame, glm::dvec3 const &Local);

// the frame written as a record of 64 bytes, little-endian: the tile, the anchor, then the quaternion as w, x, y, z. a record with
// no valid tile or a quaternion that isn't of unit length doesn't read
inline constexpr std::size_t tile_frame_record_size{64};
void write(std::ostream &Output, tile_frame const &Frame);
bool read(std::istream &Input, tile_frame &Frame);

} // namespace world_geometry
