/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <vector>

#include "world/SunkenTrackBed.h"

class TTrack;

// the stretches of a track under the roads laid over a level crossing (the word crossing of a road) and under the crossing panels: the
// ground of a sunk track stays down there, out of the grooves of the road and from under the panels
std::vector<track_bed::ClearZone> RoadsOver( TTrack const &Track );
