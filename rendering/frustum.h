/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include "utilities/Float3d.h"

#include <array>
#include <span>

inline std::vector<glm::vec4> const ndcfrustumshapepoints //
    {
        {-1, -1, -1, 1}, //
        { 1, -1, -1, 1}, //
        { 1,  1, -1, 1}, //
        {-1,  1, -1, 1}, // z-near

        {-1, -1, 1, 1}, //
        { 1, -1, 1, 1}, //
        { 1,  1, 1, 1}, //
        {-1,  1, 1, 1}, // z-far
    };

// generic frustum class. used to determine if objects are inside current view area

class cFrustum {

public:
// constructors:
    cFrustum() = default;
// methods:
	// update the frustum to match current view orientation
    void
        calculate();
	void
        calculate(glm::mat4 const &Projection, glm::mat4 const &Modelview);
	// the planes in double: a modelview of the world far from its zero (world.planet, 6400 km) keeps them to the millimetre
	void
        calculate(glm::dmat4 const &Projection, glm::dmat4 const &Modelview);
	// returns true if specified point is inside of the frustum
    inline
    bool
        point_inside( glm::vec3 const &Point ) const { return point_inside( Point.x, Point.y, Point.z ); }
    inline
    bool
        point_inside( float3 const &Point ) const { return point_inside( Point.x, Point.y, Point.z ); }
    bool
        point_inside( float const X, float const Y, float const Z ) const;
	// tests if the sphere is in frustum, returns the distance between origin and sphere centre
    float
        sphere_inside( glm::dvec3 const &Center, float const Radius ) const;
    inline
    float
        sphere_inside( glm::vec3 const &Center, float const Radius ) const { return sphere_inside( Center.x, Center.y, Center.z, Radius ); }
    inline
    float
        sphere_inside( float3 const &Center, float const Radius ) const { return sphere_inside( Center.x, Center.y, Center.z, Radius ); }
    float
        sphere_inside( float const X, float const Y, float const Z, float const Radius ) const;
	// returns true if specified cube is inside of the frustum. Size = half of the length
    inline
    bool
        cube_inside( glm::vec3 const &Center, float const Size ) const { return cube_inside( Center.x, Center.y, Center.z, Size ); }
    inline
    bool
        cube_inside( float3 const &Center, float const Size ) const { return cube_inside( Center.x, Center.y, Center.z, Size ); }
    bool
        cube_inside( float const X, float const Y, float const Z, float const Size ) const;
    // A, B, C and D of the planes, in world coordinates. in double: a world position of the planet (6400 km) in float is off by
    // half a metre, and D of the far plane, worked out from such numbers, by kilometres
    inline
    auto const &
        planes() const { return m_frustum; }
    // planes along the light of a cascade of the sun shadows, which leave out the casters whose shadows can't fall on the part of
    // the view the cascade serves (in world coordinates, facing in). sphere_inside() tests them too; calculate() clears them
    void
        set_sides( std::span<glm::vec4 const> Sides );
    std::span<glm::vec4 const>
        sides() const { return { m_sides.data(), m_sidecount }; }
    static constexpr std::size_t max_sides { 8 };

private:
// types:
    // planes of the frustum
    enum side { side_RIGHT = 0, side_LEFT = 1, side_BOTTOM = 2, side_TOP = 3, side_BACK = 4, side_FRONT = 5 };
    // parameters of the frustum plane: A, B, C define plane normal, D defines distance from origin
    enum plane { plane_A = 0, plane_B = 1, plane_C = 2, plane_D = 3 };

// methods:
	void
        normalize_plane( cFrustum::side const Side );	// normalizes a plane (A side) from the frustum

// members:
	std::array<std::array<double, 4>, 6> m_frustum {}; // holds the A B C and D values (normal & distance) for each side of the frustum.
    std::array<glm::vec4, max_sides> m_sides {};
    std::size_t m_sidecount { 0 };
};
