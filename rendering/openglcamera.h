/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include "rendering/frustum.h"
#include "scene/scene.h"

#include <algorithm>
#include <iterator>

// simple camera object. paired with 'virtual camera' in the scene
class opengl_camera {

public:
// constructors
    opengl_camera() = default;
// methods:
    inline
    void
        update_frustum() { update_frustum( m_projection, m_modelview ); }
    inline
    void
        update_frustum(glm::mat4 const &frustumtest_proj) {
            update_frustum(frustumtest_proj, m_modelview); }
    inline
    void
        update_frustum( glm::mat4 const &Projection, glm::mat4 const &Modelview ) {
            update_frustum( Projection, glm::dmat4{ Modelview } ); }
    // with the modelview the float one of the camera was made of: the planes of the frustum are worked out of it in double, so
    // they hold to the millimetre far from the zero of the world (world.planet, 6400 km), where the float one is off by metres
    void
        update_frustum( glm::mat4 const &Projection, glm::dmat4 const &Modelview );
    // the camera of the shadow pass of a lamp: at the lamp, in world axes, the box of its reach for the frustum
    void
        SetLampView( glm::dvec3 const &Position, float const Reach );
    // the camera of the shadow pass of a headlight: at its projector, turned with it; the frustum ends at the reach of the shadows
    void
        SetProjectorView( glm::dvec3 const &Projector, glm::mat3 const &Rotation, glm::mat4 const &Projection, glm::mat4 const &CullingProjection );
    // the planes along the light a cascade of the sun shadows leaves its casters out with (cFrustum::sides()), set after
    // update_frustum(), which clears them
    void
        set_frustum_sides( std::span<glm::vec4 const> const Sides ) { m_frustum.set_sides( Sides ); }
    bool
        visible( scene::bounding_area const &Area ) const;
    bool
        visible( TDynamicObject const *Dynamic ) const;
    inline
    glm::dvec3 const &
        position() const { return m_position; }
    inline
    glm::dvec3 &
        position() { return m_position; }
    inline
    glm::mat4 const &
        projection() const { return m_projection; }
    inline
    glm::mat4 &
        projection() { return m_projection; }
    inline
    glm::mat4 const &
        modelview() const { return m_modelview; }
    inline
    glm::mat4 &
        modelview() { return m_modelview; }
    inline
    std::vector<glm::vec4> &
        frustum_points() { return m_frustumpoints; }
    inline
    cFrustum const &
        frustum() const { return m_frustum; }
    // transforms provided set of clip space points to world space
    template <std::input_iterator Iterator_>
    void
        transform_to_world( Iterator_ First, Iterator_ Last ) const {
            std::ranges::for_each(
                First, Last,
                [this]( glm::vec4 &point ) {
                    // transform each point using the cached matrix...
                    point = this->m_inversetransformation * point;
                    // ...and scale by transformed w
                    point = glm::vec4{ glm::vec3{ point } / point.w, 1.f }; } ); }

private:
// members:
    cFrustum m_frustum;
    std::vector<glm::vec4> m_frustumpoints; // visualization helper; corners of defined frustum, in world space
    glm::dvec3 m_position;
    glm::mat4 m_projection;
    glm::mat4 m_modelview;
    glm::mat4 m_inversetransformation; // cached transformation to world space
};

//---------------------------------------------------------------------------
