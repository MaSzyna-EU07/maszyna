/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include "world/timetablecard.h"

#include <string>

namespace timetable
{

// the card as json of one line, for the page of the phone view: its pages with what is drawn on them, and the rows of the
// stations
std::string CardJson(Card const &card);

} // namespace timetable
