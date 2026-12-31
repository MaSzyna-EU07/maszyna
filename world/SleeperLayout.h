/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <cstdint>
#include <map>
#include <memory>
#include <span>
#include <utility>
#include <vector>

#include <glm/glm.hpp>

#include "world/TrackSleepers.h"

// the beams of a cluster of tracks laid out together
namespace track_sleepers {

// the beams of a cluster of tracks laid together, by the track each is laid with
struct cluster_beams {
    std::uint64_t epoch { 0 };
    std::map<TTrack const *, std::vector<beam>> beams;
};

// the tracks whose timbers are laid together with those of the track: all those reached from it through paths whose plain
// sleepers would meet, in the order of their names
std::vector<TTrack const *> cluster_of( TTrack const &Track );
// the beams of the tracks of a cluster, laid out together for the layout of the given epoch
std::shared_ptr<cluster_beams> lay_out( std::span<TTrack const * const> const Tracks, std::uint64_t const Epoch );
// what's left of the stretches of a path outside of the taken ones, the pieces longer than the least length
std::vector<glm::dvec2> without( std::vector<glm::dvec2> const &Stretches, std::vector<glm::dvec2> const &Taken, double const Least );
// how far the paths of the switch stand off one plane where they share the timbers of its panel, and where along the diverging
// path; the switch itself is out of shape for its timbers where it's more than the tolerance
std::pair<double, double> panel_off_plane( TTrack const &Track );
// the track with a model of timbers of its own nearest to where the sleepers of the plain track meet those of another track, as the switch
// the two go apart behind; null where they meet none, or that track is further than panel_run
TTrack const *panel_by( TTrack const &Track );

} // namespace track_sleepers
