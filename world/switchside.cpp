/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "world/switchside.h"

#include "world/worldgeometry.h"

#include <cmath>
#include <numbers>

namespace switch_side {

bool TurnsRight( glm::dvec3 const &Start, glm::dvec3 const &Straight, glm::dvec3 const &Diverging ) {

    auto straight { Straight };
    auto diverging { Diverging };
    if( world_geometry::curved_here() ) {
        auto const frame { world_geometry::local_frame( world_geometry::current_body(), Start ) };
        straight = frame * straight;
        diverging = frame * diverging;
    }
    auto turn { std::atan2( diverging.x, diverging.z ) - std::atan2( straight.x, straight.z ) };
    while( turn > std::numbers::pi ) {
        turn -= 2 * std::numbers::pi;
    }
    while( turn < -std::numbers::pi ) {
        turn += 2 * std::numbers::pi;
    }
    return turn < 0; // lustrzany układ OXY...
}

} // namespace switch_side
