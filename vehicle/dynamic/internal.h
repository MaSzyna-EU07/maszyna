/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/
/*
    MaSzyna EU07 locomotive simulator
    Copyright (C) 2001-2004  Marcin Wozniak, Maciej Czapkiewicz and others

*/

// the constants and helpers the files of the vehicles of the scenery share: only they include this header

#pragma once

#include "vehicle/DynObj.h"
#include "physics/vehicle.h"
#include "vehicle/lightsprogrammer.h"
#include "simulation/simulation.h"
#include "simulation/blackboxrecorder.h"
#include "rendering/lightarray.h"
#include "vehicle/Camera.h"
#include "vehicle/Train.h"
#include "vehicle/odometer.h"
#include "vehicle/pulleemode.h"
#include "vehicle/Driver.h"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <format>
#include <random>
#include <iterator>
#include <numbers>
#include <optional>
#include <string_view>
#include <unordered_set>
#include <utility>
#include <vector>
#include "utilities/Globals.h"
#include "utilities/Timer.h"
#include "utilities/workerpool.h"
#include "vehicle/dynamic/parallelchecks.h"
#include "utilities/Logs.h"
#include "utilities/glmHelpers.h"
#include "Console/Console.h"
#include "world/Traction.h"
#include "audio/sound.h"
#include "model/MdlMngr.h"
#include "model/Model3d.h"
#include "vehicle/doorwings.h"
#include "rendering/renderer.h"
#include "editor/editorTerrainStreamer.hpp"
#include "application/uitranscripts.h"
#include "input/messaging.h"
#include "application/application.h"

// Ra: taki zapis funkcjonuje lepiej, ale może nie jest optymalny
#define vWorldFront glm::vec3(0, 0, 1)
#define vWorldUp glm::vec3(0, 1, 0)
#define vWorldLeft glm::cross(vWorldUp, vWorldFront)

// the full turn [rad]
constexpr double two_pi { 2.0 * std::numbers::pi };

TSubModel *
GetSubmodelFromName( TModel3d const * const Model, std::string const &Name );


// the time spent off the track in a frame which makes it worth a warning [s]. the warnings go to log.txt, not to
// errors.txt: the time the computer takes differs from run to run, two runs of the same test give the same errors.txt
constexpr double off_track_slow { 0.02 };


using off_track_clock = std::chrono::steady_clock;

// what the split parts of TDynamicObject share, kept out of the global namespace
namespace vehicle_dynamic {

double seconds_since( off_track_clock::time_point const Start );
// physics.derailment new, either vehicle of the pair off the track: the distance between their ends where they are, and
// the shares the moves of both vehicles along their own axes have in it (physics::Vehicle::coupler_gap_change()): along
// the direction they are apart in, which for ends gone past each other is the other way than along the track
void measure_off_track( neighbour_data &Neighbour, TDynamicObject const &Self, VehicleEnd End );

// the two axles run on one way: the same track, and on a switch the same way of it
bool same_way( TTrackFollower const &One, TTrackFollower const &Other );

// the threads the checks of that many vehicles of the table are worth (vehicle/dynamic/parallelchecks.h): one without
// physics.parallelchecks
std::size_t CheckThreads( std::size_t vehicles );

// the track a search along the tracks goes on to past the end of the given one, none where there is no track; the direction of
// the search (> 0: towards point 2 of the track) turns over where the next track is joined the other way round
TTrack const *NextTrack( TTrack const *track, int &direction );

// physics.collisions.road, the contacts of a vehicle off the track with another one (vehicle_table::update_off_track_contacts()):
// whether the other one meets it by the rules of the road collisions (vehicle/roadcontact.h), a road vehicle on its lane with the
// road collisions acting (physics.collisions new, physics.collisions.road, crashdamage)
bool RoadWreckMeets( TDynamicObject const &other );
// such a road vehicle on its lane in the plan, as long as it is: it has no buffers
derail_motion::footprint RoadPrintOf( TDynamicObject const &car );

} // namespace vehicle_dynamic

