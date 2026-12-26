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

#include <cmath>

// the squares of the grid of the sections of the plane which the walks of the renderer go through and which the ring of the streaming
// shapes holds (world.streaming, docs/world-streaming.md)
namespace scene {

// a square of the grid of the sections of the plane: the first and the last of its columns and rows
struct GridSquare {
    int columnFirst { 0 };
    int columnLast { 0 };
    int rowFirst { 0 };
    int rowLast { 0 };
    // whether Other lies within it
    constexpr bool Holds( GridSquare const &Other ) const {
        return ( columnFirst <= Other.columnFirst ) && ( Other.columnLast <= columnLast ) && ( rowFirst <= Other.rowFirst ) && ( Other.rowLast <= rowLast ); }
};

// the square the walks of a view from Camera go through (queue_grid_sections() of the renderer): the section of the camera and as many
// sections on every side as Range reaches into. SectionSize: the side of a section; SideCount: the sections along a side of the region
inline GridSquare WalkSquare( glm::vec3 const &Camera, float const Range, int const SectionSize, int const SideCount ) {
    auto const column { static_cast<int>( std::floor( Camera.x / SectionSize + static_cast<float>( SideCount ) / 2.f ) ) };
    auto const row { static_cast<int>( std::floor( Camera.z / SectionSize + static_cast<float>( SideCount ) / 2.f ) ) };
    auto const count { 2 * static_cast<int>( std::ceil( Range / SectionSize ) ) };
    auto const columnFirst { column - count / 2 };
    auto const rowFirst { row - count / 2 };
    return { columnFirst, columnFirst + count, rowFirst, rowFirst + count };
}

// the ring of the streaming shapes around Point, the camera of the main view: the square its walks go through within Range and a section
// further on every side, so the position taken in single precision by the walks doesn't put one of its sections outside
inline GridSquare RingSquare( glm::dvec3 const &Point, float const Range, int const SectionSize, int const SideCount ) {
    auto const reach { static_cast<int>( std::ceil( Range / SectionSize ) ) + 1 };
    auto const column { static_cast<int>( std::floor( Point.x / SectionSize + static_cast<double>( SideCount ) / 2.0 ) ) };
    auto const row { static_cast<int>( std::floor( Point.z / SectionSize + static_cast<double>( SideCount ) / 2.0 ) ) };
    return { column - reach, column + reach, row - reach, row + reach };
}

} // namespace scene
