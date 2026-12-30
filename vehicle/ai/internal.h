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

// the constants and helpers the files of the AI driver share: only they include this header

#pragma once

#include "vehicle/Driver.h"
#include "physics/vehicle.h"
#include "utilities/translation.h"
#include "utilities/Logs.h"
#include "utilities/physicslog.h"
#include "vehicle/Train.h"
#include "vehicle/brakereleaser.h"
#include "vehicle/brakesetting.h"
#include "vehicle/brakingcurve.h"
#include "vehicle/fieldshunting.h"
#include "vehicle/handover.h"
#include "vehicle/signalpassing.h"
#include "vehicle/timetableservice.h"
#include "world/mtable.h"
#include "world/stationnames.h"
#include "vehicle/DynObj.h"
#include "world/Event.h"
#include "world/MemCell.h"
#include "world/RoadOrder.h"
#include "simulation/simulation.h"
#include "simulation/blackboxrecorder.h"
#include "simulation/simulationtime.h"
#include "simulation/simulationtest.h"
#include "world/Track.h"
#include "world/station.h"
#include "input/keyboardinput.h"
#include <algorithm>
#include <format>
#include <ranges>

#define LOGVELOCITY 0
#define LOGORDERS 1
#define LOGSTOPS 1
#define LOGBACKSCAN 0
#define LOGPRESS 0


/*

The module which controls the vehicles (trains, cars).
It works both as the AI and when a human drives. In the latter case it only
tells with texts what it would do in the former one. It covers the driver
as well as the conductor (giving the signal to depart).

The content of ai_driver.pas was moved here and rewritten in C++, along with
some of the functions on consists from DynObj.cpp.

Theory is when we know everything but nothing works.
Practice is when everything works but nobody knows why.
Here we combine theory with practice: nothing works and nobody knows why...

*/

// done:
// 0. receiving commands with two parameters
// 1. accelerating to the given speed, or braking if it is exceeded
// 2. braking to the given speed over the given distance (with a steady deceleration)
// 3. getting out of emergencies: overload relay, wheel slip
// 4. preparing the vehicle for the road, change of the direction of travel
// 5. two modes of driving - shunting and train
// 6. two sets of temper: calm and aggressive
// 7. change to the calm set if there are many wheel slips or trips of the overload relay
// 8. gentle start (longer reaction time on the first 2 positions of the controller)
// 9. avoiding running on the starting resistors
// 10. logging of the physics
// 11. resetting the vigilance system and SHP
// 12. procedures which help to "look" at distant signals
// 13. improved procedures of control
// 14. reporting of long waits at the signal S1
// 15. control of EN57
// 16. change of direction, moving to the other vehicle in multiple unit control
// 17. opening and closing of doors
// 18. uncoupling with the brakes applied, and coupling
// 19. for Humandriver: speedometer tape - written to a file!
// 20. choice of the position of the driver's brake valve by the required deceleration


// to do:
// 1. conductor
// 2. smarter avoiding of heating of the starting resistors and the motor
// 3. avoiding jerks, breaking of the train etc.
// 4. handling of other failures
// 5. reporting of problems and faults which can't be solved
// 7. self-learning braking algorithm

// constants
const double EasyReactionTime = 0.5; // [s] moments of awareness in normal running

const double PrepareTime = 2.0; // [s] moments of awareness while starting up

// what the split parts of TController share, kept out of the global namespace
namespace vehicle_ai {

double brake_response_horizon( physics::Vehicle const *Vehicle, TBrakeSystem const Brakesystem, double const Acceleration, double const Brakea0 );

double
uphill_stopping_distance( double const Velocity, double const Gravity );

} // namespace vehicle_ai

