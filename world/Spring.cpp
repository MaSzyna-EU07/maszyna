/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "world/Spring.h"

void TSpring::Init(double nKs, double nKd) {
    Ks = nKs;
    Kd = nKd;
    ks = static_cast<float>(Ks);
    kd = static_cast<float>(Kd);
}

glm::dvec3 TSpring::ComputateForces(glm::dvec3 const &pPosition1, glm::dvec3 const &pPosition2) const {
	glm::vec3 springForce;
    auto deltaP = pPosition1 - pPosition2;
    if( auto dist = glm::length(deltaP); dist > restLen ) {

        auto Hterm = ( dist - restLen ) * Ks; // Ks * (dist - rest)

        // the original took the velocity difference here, only the positions are passed in
        auto deltaV = pPosition1 - pPosition2;

        // damping term
        auto Dterm = glm::dot(deltaV, deltaP) * Kd / dist;

        springForce = deltaP / dist * -(Hterm + Dterm);
    }

    return springForce;
}

//---------------------------------------------------------------------------
