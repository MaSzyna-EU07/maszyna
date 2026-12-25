/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

// an independent brake valve worked by time (TH1405, LocBrakeHandle=Knorr in the .fiz): the position of its handle sets
// how fast the cylinder fills, not the pressure in it. above the middle it fills, the faster the further; at the middle
// and below it lets the cylinder down (TH1405::GetPF()), so it keeps a pressure only just above the middle, where it
// hardly fills. the AI driver asks for a pressure, as it does of a valve that sets the pressure, and works the handle like
// a driver towards it (TController::SetTimeControllers)
namespace time_brake_valve {

inline constexpr double releasePosition{0.0};
// just above the middle: the cylinder fills 0.001 as fast as at fillPosition, which keeps its pressure. on a long
// stand it creeps up a little above the pressure asked for, which only brakes more
inline constexpr double lapPosition{0.5005};
inline constexpr double fillPosition{1.0};
// [bar] the difference from the pressure asked for that the handle leaves in lap
inline constexpr double pressureTolerance{0.05};

// the position of the handle towards askedPressure [bar] with pressure [bar] from the valve and cylinderPressure [bar] in
// the cylinder: fill below it, lap at it or above it, release with no braking asked for, or while the cylinder itself has
// more than a whole step [bar] of the AI's too much. with the valve alone above it, it keeps what there is: the release
// first takes the valve down to what the cylinder has, and it would have to fill again
double HandlePosition(double askedPressure, double pressure, double cylinderPressure, double step);

// the position of the handle when the AI hands over, asking for askedPressure [bar], with pressure [bar] from the valve:
// lap while it holds a pressure the AI asked for, so that the vehicle stays braked, release with none or none asked for
double HandOverPosition(double askedPressure, double pressure);

// the position the AI asks for when it takes over, from handlePosition and pressure [bar] of the valve and the
// maximum cylinder pressure [bar]: the pressure there is while the handle is above the middle, none at or below it
double TakeOverPosition(double handlePosition, double pressure, double maxPressure);

} // namespace time_brake_valve
