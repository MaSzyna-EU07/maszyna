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

// what the phones and tablets are told about the train of the player, as json. read from the game on the main thread;
// TimetableServer gets the finished texts
namespace timetable_snapshot
{

// the labels of the page, the train, its stations and the drawing of the card, when the timetable has one
std::string Timetable();
// the clock of the simulation and the station the train makes for or stands at
std::string State();

} // namespace timetable_snapshot
