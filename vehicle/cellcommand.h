/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

// the command of a memory cell by the track, which the driver carries out once the train stands
// (TController::tableUpdateCellCommand)
namespace cell_command {

// the nearest vehicle ahead on the route
struct obstacle {
    double distance { 10000.0 }; // from the head of the train [m]
    bool has_driver { false }; // it has a driver, or is in the train of one
};

// whether the command of a cell Distance [m] ahead of the head of the train is for the driver of this train, and not of
// a vehicle nearer to the cell. a driver who pushes vehicles not coupled to the engine, or helps to push a train
// (Pushing: Loose_shunt, Bank) has them ahead of the engine all the time: those without a driver take no commands, so
// they don't keep one from this driver (GE#643). any other driver leaves the command, whoever the vehicle ahead is of
inline bool is_for_driver( double const Distance, obstacle const &Ahead, bool const Pushing ) {
    return Distance < Ahead.distance
        || ( Pushing && false == Ahead.has_driver );
}

} // namespace cell_command
