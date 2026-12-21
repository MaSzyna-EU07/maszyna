/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include "world/timetablereader.h"

#include <string>

// the timetables the SKSRJ generator (https://github.com/Hirek193/sksrj) exports: <train>.json next to the scenery, with
// the stations as the text timetables have them, and the card drawn. the format is described in docs/sksrj-timetable.md
namespace Mtable {

// conversion errors of read_timetable_json, besides timetable_too_long
int const timetable_foreign{-11}; // a json file of something else
int const timetable_malformed{-12}; // not json, a newer version of the format, or no stations in it

// reads the timetable from the text of the file into Data. returns the conversion error, 0 when read
int read_timetable_json(std::string const &Text, timetable_data &Data);

} // namespace Mtable
