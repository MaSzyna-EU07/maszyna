/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "rendering/openglcamera.h"

#include "vehicle/DynObj.h"

void
opengl_camera::update_frustum( glm::mat4 const &Projection, glm::dmat4 const &Modelview ) {

    m_frustum.calculate( glm::dmat4{ Projection }, Modelview );
    // cache inverse transformation matrix
    // NOTE: transformation is done only to camera-centric space
    m_inversetransformation = glm::inverse( Projection * glm::mat4{ glm::mat3{ glm::mat4{ Modelview } } } );
    // calculate frustum corners
    m_frustumpoints = ndcfrustumshapepoints;
    transform_to_world(
        std::begin( m_frustumpoints ),
        std::end( m_frustumpoints ) );
}

void
opengl_camera::SetLampView( glm::dvec3 const &Position, float const Reach ) {

    m_position = Position;
    glm::dmat4 const view { glm::translate( glm::dmat4{ 1.0 }, -Position ) };
    m_modelview = glm::mat4{ view };
    m_projection = glm::ortho( -Reach, Reach, -Reach, Reach, -Reach, Reach );
    update_frustum( m_projection, view );
}

void
opengl_camera::SetProjectorView( glm::dvec3 const &Projector, glm::mat3 const &Rotation, glm::mat4 const &Projection, glm::mat4 const &CullingProjection ) {

    m_position = Projector;
    glm::dmat4 const view { glm::dmat4{ glm::dmat3{ Rotation } } * glm::translate( glm::dmat4{ 1.0 }, -Projector ) };
    m_modelview = glm::mat4{ view };
    m_projection = Projection;
    update_frustum( CullingProjection, view );
}

// returns true if specified object is within camera frustum, false otherwise
bool
opengl_camera::visible( scene::bounding_area const &Area ) const {

    return ( m_frustum.sphere_inside( Area.center, Area.radius ) > 0.f );
}

bool
opengl_camera::visible( TDynamicObject const *Dynamic ) const {

    // sphere test is faster than AABB, so we'll use it here
    // we're giving vehicles some extra padding, to allow for things like shared bogeys extending past the main body
    return ( m_frustum.sphere_inside( Dynamic->GetPosition(), static_cast<float>(Dynamic->radius() * 1.25) ) > 0.0f );
}

//---------------------------------------------------------------------------
