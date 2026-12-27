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
#include <memory>
#include <string>
#include <string_view>

#include "utilities/Classes.h"
#include "audio/sound.h"
#include "world/timetablereader.h"

namespace Mtable
{

// Ra: pozycja zerowa rozkładu chyba nie ma sensu
// Ra: numeracja przystanków jest 1..StationCount

// a station of the timetable as the file gives it (TMTableEntry, world/timetablereader.h), with its name announcement
struct TMTableLine : TMTableEntry
{
    sound_source name_sound{ sound_placement::engine };
};

using TMTable = std::array<TMTableLine, MaxTTableSize + 1>;

class TTrainParameters
{
  public:
    std::string TrainName;
	std::string TrainCategory;
    std::string TrainLabel;
    double TTVmax;
    std::string Relation1;
    std::string Relation2; // nazwy stacji danego odcinka
    // the two as the timetable spells them, with their letters (see TMTableEntry::StationLabel)
    std::string RelationLabel1;
    std::string RelationLabel2;
    double BrakeRatio;
    std::string LocSeries; // seria (typ) pojazdu
    double LocLoad;
    TMTable TimeTable; // TimeTable[0].flags holds the service flags of the whole train
    int StationCount; // ilość przystanków (0-techniczny)
    int StationIndex; // numer najbliższego (aktualnego) przystanku
    int StationStart; // numer pierwszej stacji pokazywanej na podglądzie rozkładu
    std::string NextStationName;
    double LastStationLatency;
    std::shared_ptr<timetable::Card const> card; // the drawing of the timetable, if its file has one
    int Direction; /*kierunek jazdy w/g kilometrazu*/
    // the text the timetable was read from by LoadTTtext(), for a snapshot to read it again; empty for a timetable
    // of a file, which is read again from its file
    std::string sourceText;
    // the name LoadTTfile() read the timetable by, with its folder, for a snapshot to read it again: the file may give the
    // train another one. empty for a timetable given as text, or none
    std::string sourceFile;
    int sourceShift{ 0 }; // the shift of the times it was read with [min]
    double CheckTrainLatency() const;
    /*todo: str hh:mm to int i z powrotem*/
    std::string ShowRelation() const;
    // the relation and the name of given station for the player: utf-8, with the letters the timetable has
    std::string relation_caption() const;
    // the time of the ride to the stop in the row, from 2 up, in minutes
    double RideMinutes(int Row) const;
    std::string station_caption( std::string const &Name ) const;
    std::string NextStop() const;
    // wpis rozkladu Offset pozycji za StationIndex (Offset>=1); poza zakresem 1..StationCount
    // zwraca techniczny wpis zerowy (TimeTable[0], StationName=="nowhere", Ah==-1)
    TMTableLine const &TimeTableEntryAhead( int Offset ) const;
    sound_source next_stop_sound() const;
    sound_source last_stop_sound() const;
    bool IsStop() const;
    bool IsMaintenance() const;
    bool IsTimeToGo(double hh, double mm) const;
    // returns: difference between specified time and scheduled departure from current stop, in seconds
    double seconds_until_departure( double const Hour, double const Minute ) const;
    bool UpdateMTable(double hh, double mm, std::string_view NewName);
    bool UpdateMTable( scenario_time const &Time, std::string const &NewName );
    bool RewindTimeTable( std::string const &actualStationName );
    explicit TTrainParameters( std::string const &NewTrainName = "none" );
    void NewName(std::string_view NewTrainName);
    void UpdateVelocity(int StationCount, double vActual);
    bool LoadTTfile(std::string const &scnpath, int iPlus, double vmax);
    // reads the timetable from the text, as LoadTTfile() reads it from its file, its times shifted by so many minutes, and
    // keeps both (sourceText, sourceShift). returns: the conversion error, 0 when read
    int LoadTTtext(std::string_view text, int shift);
    bool DirectionChange() const;
    void StationIndexInc();
    void serialize( dictionary_source *Output ) const;
    // returns: radio channel associated with current station, or -1
    int radio_channel() const;
    // returns: sound file associated with current station, or -1
    sound_source current_stop_sound() const;
    // service flags (eu07/maszyna#95) which hold at the stop the train makes for or stands at
    timetable::service_flags const &stop_flags() const;
    // service flags which hold on the way, since the stop the train left last
    timetable::service_flags const &run_flags() const;
private:
    void load_sounds();
    // what follows the reading of a timetable, from a file or a text. returns: true when conversionError is 0
    bool finishLoading(int conversionError, int shift);
};

class TMTableTime

{
  public:
    int hh = 0;
    int mm = 0;
    double mr = 0.0;
    TMTableTime(int InitH, int InitM ) :
        hh( InitH ),
        mm( InitM )
	{}

	TMTableTime() = default;
};

}
