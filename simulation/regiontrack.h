/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <string>
#include <unordered_set>

class TIsolated;
class TTrack;

// what a track of a region of the logic keeps the region from being let go of for (regionrelease.h). apart from the rest of it, for the
// tests
namespace simulation::region_release {

// what the track has on it or belongs to: a vehicle, a movement, a road, a buckle made during the game, an isolated section shared with the tracks outside the region
// (Sharedsections). empty when nothing keeps it
std::string refusal_of_inside_track(TTrack const *Track, std::unordered_set<TIsolated const *> const &Sharedsections);

} // namespace simulation::region_release
