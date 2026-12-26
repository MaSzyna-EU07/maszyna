/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "world/timetablereader.h"

#include <charconv>
#include <sstream>
#include <string_view>
#include <system_error>

#include "utilities/Logs.h"
#include "utilities/utilities.h"
#include "world/stationnames.h"

namespace Mtable {

namespace {

char const *const hrsd = ".";

// the radio channel an entry of the station ware gives: R and the number of the channel, 1 to 10, whatever follows the
// number (the words of the ware are read glued together, "R2 H" is "R2H"). -1 for an entry which isn't a channel: an
// empty one, R alone, R0, a negative number, one too large for an int
int radioChannelOf(std::string_view const entry) {
	if (false == entry.starts_with('R')) {
		return -1;
	}
	auto channel{0};
	auto const result{std::from_chars(entry.data() + 1, entry.data() + entry.size(), channel)};
	return (result.ec == std::errc{} && channel >= 1 && channel <= 10) ? channel : -1;
}

// the rest of the row "Flagi" of the header after its label: flag entries up to the closing bracket. returns true when
// a row with no closing bracket ran into the line under the box
bool read_header_flags(std::istream &fin, timetable_data &Data) {
	std::string s;
	do {
		fin >> s;
	} while (!(s == "|" || fin.fail()));
	while (fin >> s) {
		if (s.starts_with('[')) {
			// the next row, or the line under the box
			ErrorLog("Bad timetable: row \"Flagi\" of " + Data.TrainName + " without the closing bracket");
			return contains(s, "_______|");
		}
		auto const closing{s.ends_with(']')};
		for (auto const &entry : Split(closing ? std::string_view{s}.substr(0, s.size() - 1) : std::string_view{s}, ',')) {
			if (false == entry.empty() && false == timetable::read_flag(entry, Data.Flags)) {
				ErrorLog("Bad timetable: unknown flag \"" + entry + R"(" in row "Flagi" of )" + Data.TrainName);
			}
		}
		if (closing) {
			break;
		}
	}
	return false;
}

// what read_timetable keeps as it goes through the file, and the parts of the file it reads one after another
class TimetableReader {
  public:
	TimetableReader(std::istream &input, timetable_data &timetable) : fin{input}, data{timetable} {}

	int Read() {
		std::string lines;
		while (fin.good() && !(conversionError != 0 || endTable)) {
			std::getline(fin, lines); /*reads a line*/
			if (contains(lines, "___________________")) /*upper horizontal line*/
			{
				skipTrainNumberLabel();
			}
			else if (lines == "") {
				break;
			}
			fin >> s; /*name of the train*/
			data.TrainName = s; // the name from the TXT file (without the path of the file)
			readTrainRows();
			readHeader();
			readStations();
		} /*while eof*/
		return conversionError;
	}

  private:
	// reads words until one is Word or the file ends, at least one. (while (fin >> s) { if (s == Word) break; } is the
	// same loop: either stops at the first word which is Word or can't be read)
	void readUntil(std::string_view const word) {
		do {
			fin >> s;
		} while (!(s == word || fin.fail()));
	}

	// reads words until one has Part in it or the file ends, at least one
	void readUntilContains(std::string_view const part) {
		do {
			fin >> s;
		} while (!(contains(s, part) || fin.fail()));
	}

	// goes on reading until the word read last has Part in it or the file ends: none when it already has
	void advanceTo(std::string_view const part) {
		while (false == contains(s, part) && false == fin.fail())
			fin >> s;
	}

	// writes the maximum speed to the earlier sections
	void updateVelocity(double const velocity) {
		int i = data.StationCount;
		while (i >= 0 && data.TimeTable[i].vmax == -1) {
			data.TimeTable[i].vmax = static_cast<float>(velocity); // speed of the approach to the stop i
			--i; // and to the one before it if needed
		}
	}

	// the label of the first row of the header, after the top line of the box
	void skipTrainNumberLabel() {
		fin >> s;
		if (s == "[") /*left vertical line*/
		{
			fin >> s;
			if (s == "Rodzaj") /*"Rodzaj i numer pociagu"*/
				readUntil("|"); /*middle vertical line*/
		}
	}

	// a row of the first box of the header by the word read from it. returns true at the line under the box
	bool readTrainRow() {
		if (contains(s, "_______|")) {
			return true;
		}
		if (s == "Kategoria") {
			readUntil("|");
			fin >> data.TrainCategory;
			return false;
		}
		if (s == "Nazwa") {
			readUntil("|");
			fin >> data.TrainLabel;
			return false;
		}
		if (s == "Flagi") {
			// service flags of the whole train (eu07/maszyna#95)
			return read_header_flags(fin, data);
		}
		return false;
	}

	// the rows of the first box of the header under the name of the train
	void readTrainRows() {
		while (fin >> s) {
			if (readTrainRow()) {
				break;
			}
		}
	}

	/*czytaj naglowek*/
	void readHeader() {
		readUntil("["); /*first line with the relation*/
		while (fin >> s) {
			if (s != "|")
				break;
		}
		if (s != "|") {
			// the name is kept as written, for showing; the ascii form is what the rest of the simulator goes by
			data.RelationLabel1 = s;
			data.Relation1 = timetable::station_ascii(s);
		}
		else
			conversionError = -5;
		readUntil("Relacja"); /*second line with the relation*/
		readUntil("|");
		if (fin >> data.RelationLabel2) {
			data.Relation2 = timetable::station_ascii(data.RelationLabel2);
		}
		readUntil("Wymagany");
		while (fin >> s) {
			if (s == "|" || s == "\n")
				break;
		}
		fin >> s;
		s = s.substr(0, s.find("%"));
		data.BrakeRatio = atof(s.c_str());
		readUntil("Seria");
		readUntil("|");
		fin >> data.LocSeries;
		fin >> data.LocLoad;
		readUntilContains("[______________");
	}

	// the column of the line speed in a row of a station: the speed, the mark of its change, or nothing
	void readLineSpeed() {
		if (contains(s, "|_____|")) /*zmiana predkosci szlakowej*/
			updateVelocity(vActual);
		else {
			fin >> s;
			if (false == contains(s, "|"))
				vActual = atof(s.c_str());
		}
		advanceTo("|");
	}

	// the first row of a station: its place, its name and the arrival
	void readArrivalRow(TMTableEntry &record, TMTableEntry const &previous) {
		readUntil("[");
		if (s == "[")
			fin >> s;
		else
			conversionError = -4;
		if (false == contains(s, "|")) {
			record.km = static_cast<float>(atof(s.c_str()));
			fin >> s;
		}
		readLineSpeed();
		// the name is kept as written, for showing; the W4 stop points, the announcement files, the scenery
		// events and the scripts go by its ascii form, as they always did
		if (fin >> record.StationLabel) {
			record.StationName = timetable::station_ascii(record.StationLabel);
		}
		do {
			fin >> s;
		} while (!(s == "1" || s == "2" || fin.fail()));
		record.TrackNo = atoi(s.c_str());
		fin >> s;
		if (s != "|") {
			if (contains(s, hrsd)) {
				record.Ah = atoi(s.substr(0, s.find(hrsd)).c_str()); // hour of the arrival
				record.Am = static_cast<float>(atof(s.substr(s.find(hrsd) + 1, s.length()).c_str())); // minute of the arrival
			}
			else {
				record.Ah = previous.Ah; // hour of the previous entry
				record.Am = static_cast<float>(atof(s.c_str())); // because only the minutes are given
			}
		}
		do {
			fin >> s;
		} while (!(s != "|" || fin.fail()));
		if (s != "]")
			record.tm = static_cast<float>(atof(s.c_str()));
	}

	// the station ware in the second row of a station, up to the number of the tracks, and what it holds
	void readStationWare(TMTableEntry &record, TMTableEntry const &previous) {
		// stationware. added fix for empty entry
		fin >> s;
		while (false == (s == "1" || s == "2" || fin.fail())) {
			record.StationWare += s;
			fin >> s;
		}
		// service flags (eu07/maszyna#95): the ones of the station before, changed by the ones given here
		record.flags = previous.flags;
		record.StationWare = timetable::extract_flags(record.StationWare, record.flags);
		// pt in the station ware: a maintenance (technical) stop, no passenger exchange there
		record.is_maintenance = contains(record.StationWare, "pt");
		read_radio_channel(record, activeRadioChannel);
	}

	// the second row of a station: its station ware and the departure
	void readDepartureRow(TMTableEntry &record, TMTableEntry const &previous) {
		readUntil("[");
		fin >> s;
		if (false == contains(s, "|")) {
			/*s may be a place where the line speed changes here*/
			fin >> s;
		}
		readLineSpeed();
		readStationWare(record, previous);
		record.TrackNo = atoi(s.c_str());
		fin >> s;
		if (s != "|") {
			if (contains(s, hrsd)) {
				record.Dh = atoi(s.substr(0, s.find(hrsd)).c_str()); // hour of the departure
				record.Dm = static_cast<float>(atof(s.substr(s.find(hrsd) + 1, s.length()).c_str())); // minute of the departure
			}
			else {
				record.Dh = previous.Dh; // hour of the previous entry
				record.Dm = static_cast<float>(atof(s.c_str())); // because only the minutes are given
			}
		}
		else {
			record.Dh = record.Ah; // departure at the time of the arrival (for the last one too)
			record.Dm = record.Am; // because they are used to compute the delay after the arrival
		}
		do {
			fin >> s;
		} while (!(s != "|" || fin.fail()));
		if (s != "]")
			record.tm = static_cast<float>(atof(s.c_str()));
	}

	// the line under a station: the one between two stations, or the bottom of the table
	void readSeparatorRow() {
		readUntilContains("[");
		if (false == contains(s, "_|_"))
			fin >> s;
		if (false == contains(s, "|")) {
			/*s may be a place where the line speed changes here*/
			fin >> s;
		}
		readLineSpeed();
		advanceTo("]");
		if (contains(s, "_|_"))
			endTable = true;
	}

	// whether there's nothing but white space left to read
	bool nothingLeft() {
		return (fin >> std::ws).peek() == std::istream::traits_type::eof();
	}

	// the stations of the table, down to its bottom line
	void readStations() {
		// the header's flags hold from the start, entry 0 keeps them for the stations to inherit
		data.TimeTable[0].flags = data.Flags;
		activeRadioChannel = -1;
		while (!fin.fail() && !endTable) {
			// both bounds, so TimeTable[StationCount] and TimeTable[StationCount - 1] below stay in the table
			if (data.StationCount < 0 || data.StationCount >= MaxTTableSize) {
				// a full table with more to read is too long; one with the end of the file where its bottom line
				// should be is cut short (below)
				if (false == nothingLeft()) {
					conversionError = timetable_too_long;
				}
				break;
			}
			++data.StationCount;
			auto &record{data.TimeTable[data.StationCount]};
			auto const &previous{data.TimeTable[data.StationCount - 1]};
			readArrivalRow(record, previous);
			readDepartureRow(record, previous);
			readSeparatorRow();
		} /*timetableline*/
		if (false == endTable && conversionError == 0) {
			// the old reader went on reading past the end of the file here, forever
			conversionError = timetable_truncated;
		}
	}

	std::istream &fin;
	timetable_data &data;
	std::string s; // the word read last
	bool endTable{false};
	double vActual{-1};
	int conversionError{0};
	int activeRadioChannel{-1};
};

} // namespace

void read_radio_channel(TMTableEntry &Record, int &Activechannel) {
	for (auto const &entry : Split(Record.StationWare, ',')) {
		auto const radiochannel{radioChannelOf(entry)};
		if (radiochannel != -1 && (Record.radio_channel == -1 || radiochannel != Activechannel)) {
			// if the station has more than one radiochannel listed,
			// it generally means we should switch to the one we weren't using so far
			// TODO: reverse this behaviour (keep the channel used so far) once W28 signs are included in the system
			Record.radio_channel = radiochannel;
		}
	}
	if (Record.radio_channel != -1) {
		Activechannel = Record.radio_channel;
	}
}

// the reader as TTrainParameters::LoadTTfile had it, but for: the row "Flagi" of the header and the flags of the
// station ware; the loops end with the end of the file, where they used to spin forever (on a truncated file, or one
// with a number where the reader expects it which isn't one). a file the old reader read gets read the same
int read_timetable(std::istream &fin, timetable_data &Data) {
	// the table is read from its start, whatever Data held before
	Data.StationCount = 0;
	Data.TimeTable.fill(TMTableEntry{});
	return TimetableReader{fin, Data}.Read();
}

int read_timetable_text(std::string_view const text, timetable_data &data) {
	std::istringstream input{std::string{text}};
	auto const conversionError{read_timetable(input, data)};
	return conversionError == 0 && data.StationCount == 0 ? timetable_no_stations : conversionError;
}

} // namespace Mtable
