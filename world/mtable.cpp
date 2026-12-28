/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "world/mtable.h"
#include "world/timetablejson.h"
#include "world/timetablestart.h"
#include "utilities/globalsession.h"
#include "simulation/scenarioshift.h"
#include "simulation/simulationtime.h"
#include "utilities/dictionary.h"
#include "utilities/Logs.h"
#include "utilities/utilities.h"
#include "world/stationnames.h"

#include <format>
#include <fstream>
#include <iterator>

using namespace Mtable;

double TTrainParameters::CheckTrainLatency() const
{
    if (LastStationLatency > 1.0 || LastStationLatency < 0)
        return LastStationLatency; /*spoznienie + lub do przodu - z tolerancja 1 min*/
    else
        return 0;
}

std::string TTrainParameters::NextStop() const
{ // pobranie nazwy następnego miejsca zatrzymania
    if (StationIndex <= StationCount)
        return NextStationName; // nazwa następnego przystanku;
    else
        return "[End of route]"; //że niby koniec
}

sound_source
TTrainParameters::next_stop_sound() const {
    if( StationIndex > StationCount ) {
        return sound_source { sound_placement::engine };
    }
    for( auto stationidx { StationIndex }; stationidx < StationCount + 1; ++stationidx ) {
        auto &station{ TimeTable[ stationidx ] };
        if( station.Ah == -1 ) {
            continue;
        }
        // specified arrival time means it's a scheduled stop
        return station.name_sound;
    }
    // shouldn't normally get here, unless the timetable is malformed
    return sound_source { sound_placement::engine };
}

sound_source
TTrainParameters::last_stop_sound() const {

    return TimeTable[ StationCount ].name_sound;
}

bool TTrainParameters::IsStop() const
{ // zapytanie, czy zatrzymywać na następnym punkcie rozkładu
    if (StationIndex <= StationCount)
        return TimeTable[StationIndex].Ah >= 0; //-1 to brak postoju
    else
        return true; // na ostatnim się zatrzymać zawsze
}

TMTableLine const &TTrainParameters::TimeTableEntryAhead( int Offset ) const
{ // wpis rozkladu Offset pozycji za aktualnym (bez pomijania przelotow);
  // poza zakresem 1..StationCount zwraca techniczny wpis zerowy
    int const idx { StationIndex + Offset };
    if( ( idx < 1 ) || ( idx > StationCount ) )
        return TimeTable[0];
    return TimeTable[idx];
}


bool TTrainParameters::IsMaintenance() const {
    if( StationIndex <= StationCount )
        return TimeTable[ StationIndex ].is_maintenance;
    else
        return false;
}

int TTrainParameters::radio_channel() const {
    if( StationIndex <= StationCount )
        return TimeTable[ StationIndex ].radio_channel;
    else
        return -1;
}

// returns: sound file associated with current station, or -1
sound_source TTrainParameters::current_stop_sound() const {
    if( StationIndex <= StationCount )
        return TimeTable[ StationIndex ].name_sound;
    else
        return sound_source { sound_placement::engine };
}

timetable::service_flags const &TTrainParameters::stop_flags() const {

    return TimeTable[ timetable::stop_flags_entry( StationIndex, StationCount ) ].flags;
}

timetable::service_flags const &TTrainParameters::run_flags() const {

    return TimeTable[ timetable::run_flags_entry( StationIndex, StationCount ) ].flags;
}

bool TTrainParameters::UpdateMTable( scenario_time const &Time, std::string const &NewName ) {

    return UpdateMTable( Time.data().wHour, Time.data().wMinute + Time.data().wSecond * 0.0167, NewName );
}

bool TTrainParameters::UpdateMTable(double hh, double mm, std::string_view NewName)
/*odfajkowanie dojechania do stacji (NewName) i przeliczenie opóźnienia*/
{
    bool OK;
    OK = false;
    if (StationIndex <= StationCount // Ra: "<=", bo ostatni przystanek jest traktowany wyjątkowo
        && NewName == NextStationName) // jeśli dojechane do następnego
    { // Ra: wywołanie może być powtarzane, jak stoi na W4
        // at the last station there is no next one to tell the direction by: it stays as it was
        if (auto const next{timetable::next_station_entry(StationIndex, StationCount)}; next.has_value())
            Direction = TimeTable[*next].km - TimeTable[StationIndex].km < 0 ? -1 : 1; // prowizorka bo moze byc zmiana kilometrazu
        // ustalenie, czy opóźniony (porównanie z czasem odjazdu)
        LastStationLatency =
            CompareTime(hh, mm, TimeTable[StationIndex].Dh, TimeTable[StationIndex].Dm);
        // inc(StationIndex); //przejście do następnej pozycji StationIndex<=StationCount
        // Ra: "<", bo dodaje 1 przy przejściu do następnej stacji
        if (StationIndex < StationCount) {
            // jeśli nie ostatnia stacja
            NextStationName = TimeTable[StationIndex + 1].StationName; // zapamiętanie nazwy
            // Ra: nowa prędkość rozkładowa na kolejnym odcinku
            TTVmax = TimeTable[StationIndex + 1].vmax;
        }
        else {
            // gdy ostatnia stacja, nie ma następnej stacji
            NextStationName = "";
        }
        OK = true;
    }
    return OK; /*czy jest nastepna stacja*/
}

bool Mtable::TTrainParameters::RewindTimeTable(std::string const &actualStationName) {

    // the text of a W4 or a plain name, spelled the way its file has it: with or without the polish letters, in any case
    auto const isstoppoint { actualStationName.starts_with( timetable::stop_point_prefix ) };
    for( auto i = 1; i <= StationCount; ++i ) {
        // przechodzimy po całej tabelce i sprawdzamy nazwy stacji (bez pierwszej)
        auto const &stationname { TimeTable[i].StationName };
        if( isstoppoint ?
                timetable::stop_point_is_for( actualStationName, stationname ) :
                timetable::same_station( actualStationName, stationname ) ) {
            // nazwa stacji zgodna więc ustawiamy na poprzednią, żeby w następnym kroku poprawnie obsłużyć
            StationIndex = i;
            NextStationName = TimeTable[ i ].StationName;
            TTVmax = TimeTable[ i ].vmax;
            return true; // znaleźliśmy więc kończymy
        }
    }
    // failed to find a match
    return false;
}

void TTrainParameters::StationIndexInc()
{ // przejście do następnej pozycji StationIndex<=StationCount
    ++StationIndex;
}

bool TTrainParameters::IsTimeToGo(double hh, double mm) const
// sprawdzenie, czy można już odjechać z aktualnego zatrzymania
// StationIndex to numer następnego po dodarciu do aktualnego
{
    if (StationIndex < 1)
        return true; // przed pierwszą jechać
    else if (StationIndex < StationCount)
    { // oprócz ostatniego przystanku
        if (TimeTable[StationIndex].Ah < 0) // odjazd z poprzedniego
            return true; // czas przyjazdu nie był podany - przelot
        else
            return CompareTime(hh, mm, TimeTable[StationIndex].Dh, TimeTable[StationIndex].Dm) <= 0;
    }
    else // gdy rozkład się skończył
        return false; // dalej nie jechać
}

// returns: difference between specified time and scheduled departure from current stop, in seconds
double TTrainParameters::seconds_until_departure( double const Hour, double const Minute ) const {

    if( TimeTable[StationStart].Ah < 0 ) { // passthrough
        return 0;
    }
    return 60.0 * CompareTime(Hour, Minute, TimeTable[StationStart].Dh, TimeTable[StationStart].Dm);
}

double TTrainParameters::RideMinutes(int const Row) const
{
    auto const &line{TimeTable[Row]};
    auto const &previous{TimeTable[Row - 1]};
    if (line.Ah >= 0)
        return CompareTime(previous.Dh, previous.Dm, line.Ah, line.Am);
    return std::max(0.0, CompareTime(previous.Dh, previous.Dm, line.Dh, line.Dm) - 0.5);
}

std::string TTrainParameters::ShowRelation() const
/*zwraca informację o relacji*/
{
    // if (Relation1=TimeTable[1].StationName) and (Relation2=TimeTable[StationCount].StationName)
    if (Relation1 != "" && Relation2 != "")
        return Relation1 + " - " + Relation2;
    else
        return "";
}

std::string TTrainParameters::relation_caption() const
{
    if (Relation1 != "" && Relation2 != "")
        return timetable::station_caption( RelationLabel1 ) + " - " + timetable::station_caption( RelationLabel2 );
    else
        return "";
}

std::string TTrainParameters::station_caption( std::string const &Name ) const
{
    // the station the train makes for first, then the rest of the table
    if( StationIndex >= 0 && StationIndex <= StationCount && TimeTable[ StationIndex ].StationName == Name ) {
        return timetable::station_caption( TimeTable[ StationIndex ].StationLabel );
    }
    for( auto i = 1; i <= StationCount; ++i ) {
        if( TimeTable[ i ].StationName == Name ) {
            return timetable::station_caption( TimeTable[ i ].StationLabel );
        }
    }
    // not a station of the timetable
    return timetable::station_caption( Name );
}

TTrainParameters::TTrainParameters(std::string const &NewTrainName)
/*wstępne ustawienie parametrów rozkładu jazdy*/
{
    NewName(NewTrainName);
}

void TTrainParameters::NewName(std::string_view NewTrainName)
/*wstępne ustawienie parametrów rozkładu jazdy*/
{
    TrainName = NewTrainName;
    StationCount = 0;
    StationIndex = 0;
    StationStart = 0;
    NextStationName = "nowhere";
    LastStationLatency = 0;
    Direction = 1;
    Relation1 = "";
    Relation2 = "";
    RelationLabel1 = "";
    RelationLabel2 = "";
    sourceText.clear();
    sourceFile.clear();
    sourceShift = 0;
    for (auto &tableline : TimeTable)
    {
        tableline = TMTableLine();
    }
    TTVmax = 100; /*wykasowac*/
    BrakeRatio = 0;
    LocSeries = "";
    LocLoad = 0;
    card.reset();
}

void TTrainParameters::UpdateVelocity(int /*Stationcount*/, double vActual)
// zapisywanie prędkości maksymalnej do wcześniejszych odcinków
// wywoływane z numerem ostatniego przetworzonego przystanku
{
    int i = StationCount;
    while (i >= 0 && TimeTable[i].vmax == -1)
    {
        TimeTable[i].vmax = static_cast<float>(vActual); // prędkość dojazdu do przystanku i
        --i; // ewentualnie do poprzedniego też
    }
}

namespace {

// what a timetable file holds, taken over by the timetable of the train
void takeTimetable(TTrainParameters &train, timetable_data const &data)
{
    train.TrainName = data.TrainName;
    train.TrainCategory = data.TrainCategory;
    train.TrainLabel = data.TrainLabel;
    train.Relation1 = data.Relation1;
    train.Relation2 = data.Relation2;
    train.RelationLabel1 = data.RelationLabel1;
    train.RelationLabel2 = data.RelationLabel2;
    train.BrakeRatio = data.BrakeRatio;
    train.LocSeries = data.LocSeries;
    train.LocLoad = data.LocLoad;
    train.StationCount = data.StationCount;
    for( auto i = 0; i <= MaxTTableSize; ++i ) {
        static_cast<TMTableEntry &>( train.TimeTable[ i ] ) = data.TimeTable[ i ];
    }
    train.card = data.card;
}

// the timetable of the train read from the file the SKSRJ generator exports, <train>.json next to the scenery. returns
// false when there is none, or none which can be read: the text timetable is read then
bool loadTimetableJson(TTrainParameters &train, std::string const &scnpath)
{
    auto filename{scnpath + train.TrainName + ".json"};
    replace_slashes(filename);
    if (false == FileExists(filename))
    {
        // the name of the train comes in lowercase, the file can be named in another case
        filename = FileCased(filename);
        if (filename.empty())
            return false;
    }
    std::ifstream file{filename, std::ios::binary};
    std::string const text{std::istreambuf_iterator<char>{file}, {}};
    timetable_data data;
    data.TrainName = train.TrainName;
    auto const error{read_timetable_json(text, data)};
    if (error == timetable_foreign)
        return false;
    if (error != 0)
    {
        ErrorLog(std::format("Bad timetable: cannot read {}, error {}", filename, error));
        return false;
    }
    takeTimetable(train, data);
    return true;
}

// the timetable of the train read from its file next to the scenery, or the speed which a number in place of the name
// of the timetable gives. returns the conversion error, 0 when there is none
int loadTimetable(TTrainParameters &train, std::string const &scnpath, double vmax)
{
    // the name comes from the data: one leading out of the folder of the simulator isn't looked for
    if (false == DataPathAllowed(scnpath, train.TrainName))
        return -8;

    if (loadTimetableJson(train, scnpath))
        return 0;

    std::string s;
    std::ifstream fin;

    int conversionerror = 0;
    s = scnpath + train.TrainName + ".txt";
	replace_slashes(s);
    // Ra 2014-09: ustalić zasady wyznaczenia pierwotnego pliku przy przesuniętych rozkładach
    // (kolejny pociąg dostaje numer +2)
    fin.open(s.c_str()); // otwieranie pliku
    if (false == fin.is_open())
    {
        // the name of the train comes in lowercase, the file can be named in another case
        if (auto const cased{FileCased(s)}; false == cased.empty())
        {
            fin.clear();
            fin.open(cased);
        }
    }
	replace_slashes(s);

    if (!fin.is_open())
    { // jeśli nie ma pliku
        vmax = atoi(train.TrainName.c_str()); // nie ma pliku ale jest liczba
        if (vmax > 10 && vmax < 200)
        {
            train.TTVmax = vmax; // Ra 2014-07: zamiast rozkładu można podać Vmax
            train.UpdateVelocity(train.StationCount, vmax); // ograniczenie do prędkości startowej
            conversionerror = 0;
        }
        else
            conversionerror = -8; /*Ra: ten błąd jest niepotrzebny*/
    }
    else
    { /*analiza rozkładu jazdy*/
        timetable_data data;
        data.TrainName = train.TrainName;
        conversionerror = read_timetable( fin, data );
        fin.close();
        takeTimetable( train, data );
    }
    return conversionerror;
}

} // namespace

bool TTrainParameters::LoadTTfile(std::string const &scnpath, int iPlus, double vmax)
// wczytanie pliku-tabeli z rozkładem przesuniętym o (fPlus); (vMax) nie ma znaczenia
{
    int conversionerror = 0;
    sourceFile = TrainName; // the file may give the train another name
    sourceShift = iPlus;
    if (TrainName == "")
    { // jeśli pusty rozkład
        // UpdateVelocity(StationCount,vMax); //ograniczenie do prędkości startowej
    }
    else
    {
        conversionerror = loadTimetable( *this, scnpath, vmax );
    }
    sourceText.clear();
    return finishLoading( conversionerror, iPlus );
}

int TTrainParameters::LoadTTtext(std::string_view const text, int const shift)
{
    timetable_data data;
    data.TrainName = TrainName;
    auto const conversionError{read_timetable_text(text, data)};
    takeTimetable(*this, data);
    sourceText = text;
    sourceFile.clear();
    sourceShift = shift;
    finishLoading(conversionError, shift);
    return conversionError;
}

bool TTrainParameters::finishLoading(int const conversionError, int const shift)
{
    // jeśli nazwa pierwszego zgodna z relacją (bez względu na wielkość liter)
    if (conversionError == 0 && timetable::starts_at( TimeTable[1].StationName, Relation1 ) && TimeTable[1].Ah < 0) // a nie podany czas przyjazdu
    { // to mamy zatrzymanie na pierwszym, a nie przelot
        TimeTable[1].Ah = TimeTable[1].Dh;
        TimeTable[1].Am = TimeTable[1].Dm;
    }
    //
    load_sounds();
    // potentially offset table times
    if( auto const timeoffset { scenario_shift::Minutes( Global.ScenarioTimeOffset ) + shift }; timeoffset != 0 ) // jeżeli jest przesunięcie rozkładu
    {
        if( card ) {
            card = timetable::MovedInTime( *card, timeoffset );
        }
        long i_end = StationCount + 1;
        float adjustedtime; // do zwiększania czasu
        for (auto i = 1; i < i_end; ++i) // bez with, bo ciężko się przenosi na C++
        {
            if (TimeTable[i].Ah >= 0)
            {
                adjustedtime = clamp_circular<float>( static_cast<float>(TimeTable[i].Ah * 60) + TimeTable[i].Am + static_cast<float>(timeoffset), 24 * 60 ); // nowe minuty
                TimeTable[i].Am = int(60 * adjustedtime) % 3600 / 60.f;
                TimeTable[i].Ah = int(adjustedtime / 60) % 24;
            }
            if (TimeTable[i].Dh >= 0)
            {
                adjustedtime = clamp_circular<float>( static_cast<float>(TimeTable[i].Dh * 60) + TimeTable[i].Dm + static_cast<float>(timeoffset), 24 * 60 ); // nowe minuty
                TimeTable[i].Dm = int(60 * adjustedtime) % 3600 / 60.f;
                TimeTable[i].Dh = int(adjustedtime / 60) % 24;
            }
        }
    }
    return conversionError == 0;
}

void
TTrainParameters::load_sounds() {

    for( auto stationidx = 1; stationidx < StationCount + 1; ++stationidx ) {
        auto &station { TimeTable[ stationidx ] };
        if( station.Ah == -1 ) {
            continue;
        }
        // specified arrival time means it's a scheduled stop
        auto const stationname { (
            station.StationName.ends_with("_po") ?
                station.StationName.substr( 0, station.StationName.size() - 3 ) :
                station.StationName ) };

        auto const [filepath, fileextension]{
            DataFileExists(
                { Global.asCurrentSceneryPath + stationname, std::string{ paths::sounds } + "sip/" + stationname },
                { ".ogg", ".flac", ".wav" } ) };
        if( filepath.empty() ) {
            continue;
        }
        //  wczytanie dźwięku odjazdu w wersji radiowej (słychać tylko w kabinie)
        station.name_sound =
            sound_source{ sound_placement::engine, EU07_SOUND_CABANNOUNCEMENTCUTOFFRANGE }
                .deserialize( filepath + fileextension, sound_type::single );
    }
}

bool TTrainParameters::DirectionChange() const
// sprawdzenie, czy po zatrzymaniu wykonać kolejne komendy
{
    // dla ostatniej stacji nie
    if (StationIndex > 0 && StationIndex < StationCount && contains( TimeTable[StationIndex].StationWare, '@'))
        return true;
    return false;
}

void TTrainParameters::serialize( dictionary_source *Output ) const {

    Output->insert( "trainnumber", TrainName );
	Output->insert( "traincategory", TrainCategory );
	Output->insert( "trainname", TrainLabel );
    Output->insert( "train_brakingmassratio", BrakeRatio );
    Output->insert( "train_enginetype", LocSeries );
    Output->insert( "train_engineload", LocLoad );

    Output->insert( "train_stationfrom", Relation1 );
    Output->insert( "train_stationto", Relation2 );
    Output->insert( "train_stationindex", StationIndex );
    Output->insert( "train_stationcount", StationCount );
    Output->insert( "train_stationstart", StationStart );
    if( StationCount > 0 ) {
        // timetable stations data, if there's any
        for( auto stationidx = 1; stationidx <= StationCount; ++stationidx ) {
            auto const stationlabel { std::format( "train_station{}_", stationidx ) };
            auto const &timetableline { TimeTable[ stationidx ] };
            Output->insert( stationlabel + "name", Bezogonkow( timetableline.StationName ) );
            Output->insert( stationlabel + "fclt", Bezogonkow( timetableline.StationWare ) );
            Output->insert( stationlabel + "lctn", timetableline.km );
            Output->insert( stationlabel + "vmax", timetableline.vmax );
            Output->insert( stationlabel + "ah", timetableline.Ah );
            Output->insert( stationlabel + "am", timetableline.Am );
            Output->insert( stationlabel + "dh", timetableline.Dh );
            Output->insert( stationlabel + "dm", timetableline.Dm );
            Output->insert( stationlabel + "tracks", timetableline.TrackNo );
        }
    }
}
