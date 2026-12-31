/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/
#pragma once

#include "world/catenary_cantilever.h"

#include <array>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

// supports and drive of a disconnector on a mast (cards 23-0541/0542, 83-0661...0677): the bracket 4750 under the disconnector, the guide
// 4770 of its rod, the box of the drive on two supports 4790 / 4780. What holds them follows the mast: hook bolts for its channel section,
// clamps on its flanges by its thickness, or rods round it with an angle at the back

namespace catenary {

// a part: X away from the axis of the mast, Y along the face it stands on, Z over the rail head
struct disconnector_piece {
    std::string part;
    std::string skin;                   // without the word of the wear; empty - of the fittings
    std::array<double, 3> at { 0.0, 0.0, 0.0 };
    bool lever { false };               // +X of the model along the face, raised by angle; otherwise away from the mast
    double angle { 0.0 };               // [degrees]
};

struct disconnector_set {
    std::vector<disconnector_piece> pieces;
    double seat { 0.0 };                // the middle of the base of the disconnector from the axis of the mast
    std::array<double, 3> rod { 0.0, 0.0, 0.0 };    // where the rod goes into the drive
};

struct disconnector_site {
    cantilever_pole const &pole;
    bool parallel { false };            // along the track, on the face behind the mast; otherwise on its side
    bool motor { false };
    double height { 0.0 };              // of the base of the disconnector over the rail head
    double drive_height { 0.0 };        // of the place where the rod goes into the drive
    std::string_view drive {};          // box chosen in the entry; empty - the usual one
    double shown { 0.0 };               // 0 - closed ... 1 - the full turn
};

// nullopt - the catalogue or the mast has no supports for a disconnector
std::optional<disconnector_set> assemble_disconnector( cantilever_catalog const &Catalog, disconnector_site const &Site );

} // namespace catenary
