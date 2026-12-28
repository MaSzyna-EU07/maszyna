/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <array>
#include <istream>
#include <memory>
#include <string>
#include <string_view>

#include "world/timetablecard.h"
#include "world/timetableflags.h"

// the reader of the timetable files (<train>.txt next to the scenery), without the parts of the engine the timetable
// of a running train needs (sounds, scenario time), so it can be tested on its own
namespace Mtable {

static int const MaxTTableSize = 100; // można by to robić dynamicznie

// one station of a timetable, as the file gives it
struct TMTableEntry {
	float km{0.f}; // kilometre of the line
	float vmax{-1.f}; // timetable speed before the stop
	// name of the station ('_' in place of a space), without Polish letters: the form the station is matched, looked up and handed over by
	// (the W4 stop points, the announcement files, the scenery events, the scripts)
	std::string StationName{"nowhere"};
	// the name as the timetable spells it, in windows-1250 with its letters: for showing (timetable::station_caption())
	std::string StationLabel{"nowhere"};
	std::string StationWare; // kind and equipment of the station, separated with commas, without the service flags
	int TrackNo{1}; // number of the tracks of the line
	int Ah{-1};
	float Am{-1.f}; // hour and minute of the arrival, -1 without a stop
	int Dh{-1};
	float Dm{-1.f}; // hour and minute of the departure
	float tm{0.f}; // time of the ride to this station in minutes (from the column)
	bool is_maintenance{false};
	int radio_channel{-1};
	// the service flags which hold from this station on: the header's, changed by this and the earlier stations.
	// entry 0 holds the header's
	timetable::service_flags flags;
};

// what a timetable file holds
struct timetable_data {
	std::string TrainName; // the name the file is looked up by, then the one the file gives
	std::string TrainCategory;
	std::string TrainLabel;
	// the first and the last station, in the two forms a station name has (see TMTableEntry)
	std::string Relation1;
	std::string Relation2;
	std::string RelationLabel1;
	std::string RelationLabel2;
	double BrakeRatio{0.0};
	std::string LocSeries;
	double LocLoad{0.0};
	timetable::service_flags Flags; // of the whole train, the row "Flagi" of the header
	int StationCount{0}; // stations 1..StationCount, entry 0 is the technical one
	std::array<TMTableEntry, MaxTTableSize + 1> TimeTable;
	std::shared_ptr<timetable::Card const> card; // the drawing of the timetable, of one read from a json file
};

// conversion errors of read_timetable, besides the ones it always had (-4: no station row where expected, -5: no
// first station of the relation)
int const timetable_truncated{-9}; // the file ends before the bottom line of the table (the reader used to hang)
int const timetable_too_long{-10}; // more stations than MaxTTableSize (the reader used to write past the table)
int const timetable_no_stations{-13}; // a text without any station (read_timetable_text); -11 and -12 are those of timetablejson.h

// reads the timetable from Input into Data. returns the conversion error, 0 when read
int read_timetable(std::istream &Input, timetable_data &Data);

// reads the timetable from the text, in the format of the files. one without a station, such as an empty text, is an error here:
// a file like that gives the train no timetable, but who gives a text means one. returns the conversion error, 0 when read
int read_timetable_text(std::string_view text, timetable_data &data);

// sets the radio channel of a station, of the channels its station ware lists. Activechannel is the one used before it
void read_radio_channel(TMTableEntry &Record, int &Activechannel);

} // namespace Mtable
