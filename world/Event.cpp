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
    Copyright (C) 2001-2004  Marcin Wozniak and others

*/

#include "stdafx.h"
#include "world/Event.h"
#include "world/worldimport.h"

#include "simulation/simulation.h"
#include "simulation/keptmodels.h"
#include "simulation/simulationtime.h"
#include "simulation/simulationsounds.h"
#include "input/messaging.h"
#include "utilities/Globals.h"
#include "world/MemCell.h"
#include "world/Track.h"
#include "world/Traction.h"
#include "world/TractionPower.h"
#include "world/catenary_scene.h"
#include "audio/sound.h"
#include "model/AnimModel.h"
#include "vehicle/DynObj.h"
#include "vehicle/Driver.h"
#include "vehicle/crewchange.h"
#include "rendering/renderer.h"
#include "utilities/Timer.h"
#include "utilities/Logs.h"
#include "utilities/utilities.h"
#include "utilities/lazyrandom.h"
#include "widgets/map_objects.h"
#include "physics/vehicle.h"

#include <algorithm>
#include <format>
#include <iterator>
#include <unordered_set>

void
basic_event::event_conditions::bind( basic_event::node_sequence *Nodes ) {

    memcompare_cells = Nodes;
}

void
basic_event::event_conditions::init( std::string_view const Eventname ) {

    tracks.clear();

    if( ( flags & ( flags::track_busy | flags::track_free ) ) == 0 ) {
        return;
    }
    auto const *testname { ( flags & flags::track_free ) != 0 ? "trackfree" : "trackoccupied" };
    if( memcompare_cells->empty() ) {
        // the test goes over the targets of the event, so with none it has nothing to test and passes
        ErrorLog( std::format( "Bad event: \"{}\" has no track to test with {}, so this test passes every time", Eventname, testname ) );
    }
    for( auto &target : *memcompare_cells ) {
        tracks.emplace_back( simulation::Paths.find( std::get<std::string>( target ) ) );
        if( tracks.back() == nullptr ) {
            // legacy compatibility behaviour, instead of disabling the event we disable the memory cell comparison test
//            m_ignored = true; // deaktywacja
            ErrorLog( std::format( R"(Bad event: "{}" can't test "{}" with {}, it isn't a track (an isolated section isn't one either), so this test passes every time)", Eventname, std::get<std::string>( target ), testname ) );
            flags &= ~( flags::track_busy | flags::track_free ); // zerowanie flag
        }
    }
}

void
basic_event::event_conditions::collect_tracks( references &References ) const {

    for( auto const *track : tracks ) {
        if( track != nullptr ) {
            References.nodes.push_back( static_cast<scene::basic_node const *>( track ) );
            References.names.push_back( track->name() );
        }
    }
}

namespace {

// how the comparisons of a memory cell go together, for the log
char const *combiner_of( comparison_pass const Pass ) {

    using enum comparison_pass;
    switch( Pass ) {
        case all: return " && ";
        case any: return " || ";
        case none: return " !! ";
        default: return " ?? ";
    }
}

// draws whether an event of the given chance happens
bool passes_chance( float const chance ) {

    auto const randomroll { static_cast<float>( Random() ) };
    WriteLog(
        std::format( "Test: Random integer - [{:f}] / [{:f}] - {}",
            randomroll, chance, randomroll > chance ? "Pass" : "Fail" ) );
    return false == ( randomroll > chance );
}

// whether there's a vehicle on each of the tracks
bool tracks_busy( std::vector<TTrack *> const &tracks ) {

    auto trackbusyresult { true };
    std::string trackbusylog { "Test: Track busy - " };
    for( auto const *track : tracks ) {
        if( true == track->IsEmpty() ) {
            trackbusylog += "[" + track->name() + "]";
            trackbusyresult = false;
            break;
        }
        else {
            auto const &vehicles { track->Dynamics };
            if( trackbusylog.back() == ']' ) {
                trackbusylog += ", ";
            }
            trackbusylog += "[" + vehicles.front()->asName + "] @ [" + track->name() + "]";
        }
    }

    WriteLog(
        trackbusylog
        + " - "
        + ( trackbusyresult ? "Pass" : "Fail" ) );
    return trackbusyresult;
}

// whether there's no vehicle on any of the tracks
bool tracks_free( std::vector<TTrack *> const &tracks ) {

    auto trackfreeresult { true };
    std::string trackfreelog{ "Test: Track free - " };
    for( auto const *track : tracks ) {
        if( false == track->IsEmpty() ) {
            auto const &vehicles { track->Dynamics };
            trackfreelog += "[" + vehicles.front()->asName + "] @ [" + track->name() + "] - ";
            trackfreeresult = false;
            break;
        }
    }

    WriteLog(
        trackfreelog
        + ( trackfreeresult ? "Pass" : "Fail" ) );
    return trackfreeresult;
}

// the entry of the log on a comparison of the cell with the conditions (basic_event::event_conditions) and its result
template <typename Conditions>
std::string comparison_log( Conditions const &conditions, TMemCell const &cell, bool const result ) {

    auto const *combiner { combiner_of( conditions.memcompare_pass ) };

    std::string comparisonlog = "Test: MemCompare - " + cell.name() + " - ";

    comparisonlog +=
        ( TestFlag( conditions.flags, basic_event::flags::text ) ?
            "[" + cell.Text() + "] " + to_string( conditions.memcompare_text_operator ) + " [" + conditions.memcompare_text + "]" :
            "[*]" )
        + combiner;

    comparisonlog +=
        ( TestFlag( conditions.flags, basic_event::flags::value1 ) ?
            "[" + to_string( cell.Value1(), 2 ) + "] " + to_string( conditions.memcompare_value1_operator ) + " [" + to_string( conditions.memcompare_value1, 2 ) + "]" :
            "[*]" )
        + combiner;

    comparisonlog +=
        ( TestFlag( conditions.flags, basic_event::flags::value2 ) ?
            "[" + to_string( cell.Value2(), 2 ) + "] " + to_string( conditions.memcompare_value2_operator ) + " [" + to_string( conditions.memcompare_value2, 2 ) + "]" :
            "[*]" )
        + " - ";

    comparisonlog += result ? "Pass" : "Fail";

    return comparisonlog;
}

} // namespace

bool
basic_event::event_conditions::test() const {

    if( flags == 0 ) {
        return true; // bezwarunkowo
    }
    // if there's conditions, check them
    if( flags & flags::probability
     && false == passes_chance( chance ) ) {
        return false;
    }
    if( flags & flags::track_busy
     && false == tracks_busy( tracks ) ) {
        return false;
    }
    if( flags & flags::track_free
     && false == tracks_free( tracks ) ) {
        return false;
    }
    if( flags & ( flags::text | flags::value1 | flags::value2 ) ) {
        // porównanie wartości
        for( auto &cellwrapper : *memcompare_cells ) {
            auto const *cell { static_cast<TMemCell *>( std::get<scene::basic_node *>( cellwrapper ) ) };
            if( cell == nullptr ) {
                continue; // though this is technically error, we treat it as a success to maintain backward compatibility
            }
            auto const comparisonresult =
                cell->Compare(
                    memcompare_text, memcompare_value1, memcompare_value2,
                    flags,
                    memcompare_text_operator, memcompare_value1_operator, memcompare_value2_operator,
                    memcompare_pass );

            WriteLog( comparison_log( *this, *cell, comparisonresult ) );

            if( false == comparisonresult ) {
                return false;
            }
        }
    }
    // if we made it here it means we passed all checks
    return true;
}

basic_event::~basic_event() {

    m_sibling = nullptr; // nie usuwać podczepionych tutaj
}

void
basic_event::deserialize( cParser &Input, scene::scratch_data &Scratchpad ) {

    std::string token;
    Head head;

    Input.getTokens();
    Input >> head.delay;

    Input.getTokens();
    Input >> token;
    cParser targetparser { token };
    std::string target;
    while( false == ( target = targetparser.getToken<std::string>( true, "|," ) ).empty() ) {
        head.targets.emplace_back( std::move( target ) );
    }
    LoadHead( head );

    deserialize_( Input, Scratchpad );
    // subclass method is expected to leave next token past its own data preloaded on its exit
    std::vector<Option> options;
    while( false == (token = Input.peek()).empty()
        && token != "endevent" ) {

        if( token == "randomdelay" || token == "departuredelay" ) {
            Option option { token == "departuredelay" };
            Input.getTokens();
            Input >> option.value;
            options.emplace_back( option );
        }
        Input.getTokens();
    }
    LoadOptions( options );
}

void
basic_event::LoadHead( Head const &Read ) {

    m_delay = Read.delay;
    setTargets( Read.targets );

    if( m_name.starts_with("none_") ) {
        m_ignored = true; // Ra: takie są ignorowane
    }
}

void
basic_event::LoadOptions( std::span<Option const> const Read ) {

    for( auto const &option : Read ) {
        if( option.departure ) { // timetable-based delay
            m_delaydeparture = option.value;
        }
        else { // losowe opóźnienie
            m_delayrandom = option.value; // Ra 2014-03-11
        }
    }
}

void
basic_event::collect_names( std::vector<std::string> &Names ) const {

    for( auto const &target : m_targets ) {
        Names.push_back( std::get<std::string>( target ) );
    }
}

void
basic_event::setTargets( std::vector<std::string> const &Names ) {

    for( auto const &target : Names ) {
        // actual bindings to targets of proper type are created during scenario initialization
        if( target != "none" ) {
            m_targets.emplace_back( target, nullptr );
        }
    }
}

void
basic_event::run() {

    ++s_runs;
    WriteLog( "EVENT LAUNCHED" + ( m_activator ? " by " + m_activator->asName : "" ) + ": " + m_name );
    run_();
}

// sends basic content of the class in legacy (text) format to provided stream
void
basic_event::export_as_text( std::ostream &Output ) const {
    // header
    Output << "event ";
    // name
    Output << m_name << ' ';
    // type
    Output << type() << ' ';
    // delay
    Output << m_delay << ' ';
    // target node(s)
    if( m_targets.empty() ) {
        Output << "none";
    }
    else {
        auto targetidx { 0 };
        for( auto &target : m_targets ) {
            auto const *targetnode { std::get<scene::basic_node *>( target ) };
            Output
                << ( targetnode != nullptr ? targetnode->name() : std::get<std::string>( target ) )
                << ( ++targetidx < m_targets.size() ? '|' : ' ' );
        }
    }
    // type-specific attributes
    export_as_text_( Output );

    if( m_delayrandom != 0.0 ) {
        Output
            << "randomdelay "
            << m_delayrandom << ' ';
    }
    if( false == std::isnan( m_delayrandom ) ) {
        Output
            << "departuredelay "
            << m_delaydeparture << ' ';
    }
    // footer
    Output
        << "endevent"
        << "\n";
}

void
basic_event::LeadRepeatedName( bool const Lead ) {

    leadsName = Lead;
}

// returns: true if the event should be executed immediately
bool
basic_event::is_instant() const {

    return false;
}

// sends content of associated data cell to specified vehicle controller
void
basic_event::send_command( TController &Controller ) {

    return;
}

// returns: true if associated data cell contains a command for vehicle controller
bool
basic_event::is_command() const {

    return false;
};

std::string
basic_event::input_text() const {
    // odczytanie komendy z eventu
    return "";
};

TCommandType
basic_event::input_command() const {
    // odczytanie komendy z eventu
    return TCommandType::cm_Unknown;
};

double
basic_event::input_value( int Index ) const {
    // odczytanie komendy z eventu
    return 0.0;
};

glm::dvec3
basic_event::input_location() const {
    // pobranie współrzędnych eventu
    return glm::dvec3( 0, 0, 0 );
};

TMemCell const *
basic_event::input_cell() const {

    return nullptr;
}



TMemCell const *
input_event::input_data::data_cell() const {

    return static_cast<TMemCell const *>( std::get<scene::basic_node *>( data_source ) );
}
TMemCell *
input_event::input_data::data_cell() {

    return static_cast<TMemCell *>( std::get<scene::basic_node *>( data_source ) );
}



// prepares event for use
void
updatevalues_event::init() {
    // sumowanie wartości // zmiana wartości
    init_targets( simulation::Memory, "memory cell" );
    // conditional data
    m_conditions.bind( &m_targets );
    m_conditions.init( m_name );
}

// event type string
std::string
updatevalues_event::type() const {

    return (m_input.flags & flags::mode_add) == 0 ? "updatevalues" : "addvalues";
}

// deserialize() subclass details
void
updatevalues_event::deserialize_( cParser &Input, scene::scratch_data &Scratchpad ) {

    Values read;
    Input.getTokens( 1, false ); // case sensitive
    std::string text;
    Input >> text;
    if( text != "*" ) { //"*" - nie brac command pod uwage
        read.text = std::move( text );
    }
    Input.getTokens();
    if( Input.peek() != "*" ) { //"*" - nie brac val1 pod uwage
        Input >> read.value1.emplace();
    }
    Input.getTokens();
    if( Input.peek() != "*" ) { //"*" - nie brac val2 pod uwage
        Input >> read.value2.emplace();
    }
    Input.getTokens();
    // optional blocks
    std::string token;
    while( false == (token = Input.peek()).empty()
        && false == is_keyword(token) ) {

        if( token == "condition" ) {
            std::ranges::move( event_conditions::Read( Input ), std::back_inserter( read.conditions ) );
            // NOTE: condition deserialization leaves preloaded next token
        }
        else {
            // a word mistyped or one too many; without moving past it the load would never end
            ErrorLog( std::format( R"(Bad event: "{}" has an unknown word "{}", it's skipped)", m_name, token ) );
            Input.getTokens();
        }
    }
    Load( read );
}

void
updatevalues_event::Load( Values const &Read ) {

    m_input.data_text = Read.text.value_or( "*" );
    if( Read.text ) { //"*" - nie brac command pod uwage
        m_input.flags |= flags::text;
    }
    if( Read.value1 ) { //"*" - nie brac val1 pod uwage
        m_input.data_value_1 = *Read.value1;
        m_input.flags |= flags::value1;
    }
    if( Read.value2 ) { //"*" - nie brac val2 pod uwage
        m_input.data_value_2 = *Read.value2;
        m_input.flags |= flags::value2;
    }
    m_conditions.Load( Read.conditions, m_name );
}

// run() subclass details
// TODO: update and copy values run_ methods are largely identical, refactor to a single helper
void
updatevalues_event::run_() {

    if( false == m_conditions.test() ) { return; }

    WriteLog( "Type: " + std::string( m_input.flags & flags::mode_add ? "AddValues" : "UpdateValues" ) + " & Track command - ["
        + ( m_input.flags & flags::text ? m_input.data_text : "X" ) + "] ["
        + ( m_input.flags & flags::value1 ? to_string( m_input.data_value_1, 2 ) : "X" ) + "] ["
        + ( m_input.flags & flags::value2 ? to_string( m_input.data_value_2, 2 ) : "X" ) + "]" );
    for( auto &target : m_targets ) {
        auto *targetcell { static_cast<TMemCell *>( std::get<scene::basic_node *>( target ) ) };
        if( targetcell == nullptr ) { continue; }
        targetcell->UpdateValues(
            m_input.data_text,
            m_input.data_value_1,
            m_input.data_value_2,
            m_input.flags );
        WriteLog( " Memcell: " + targetcell->name() + " - " + targetcell->Values() );
        if( targetcell->Track == nullptr ) { continue; }
        // McZapkie-100302 - updatevalues oprocz zmiany wartosci robi putcommand dla wszystkich 'dynamic' na danym torze
        for( auto vehicle : targetcell->Track->Dynamics ) {
            if( vehicle->Mechanik ) {
                WriteLog( " Vehicle: [" + vehicle->name() + "]" );
                targetcell->PutCommand(
                    vehicle->Mechanik,
                    &targetcell->location() );
            }
        }
    }

	map::Objects.poi_dirty = true; // it could potentially change map icons
}

// export_as_text() subclass details
void
updatevalues_event::export_as_text_( std::ostream &Output ) const {

    Output
        << ( ( m_input.flags & flags::text )   == 0 ? "*" : m_input.data_text ) << ' '
        << ( ( m_input.flags & flags::value1 ) == 0 ? "*" : std::to_string( m_input.data_value_1 ) ) << ' '
        << ( ( m_input.flags & flags::value2 ) == 0 ? "*" : std::to_string( m_input.data_value_2 ) ) << ' ';

    m_conditions.export_as_text( Output );
}

// returns: true if the event should be executed immediately
bool
updatevalues_event::is_instant() const {

    return (m_input.flags & flags::mode_add) != 0 && m_delay == 0.0;
}



// prepares event for use
void
getvalues_event::init() {

    init_targets( simulation::Memory, "memory cell" );
    // custom target initialization code
    for( auto &target : m_targets ) {
        auto const *targetcell { static_cast<TMemCell const *>( std::get<scene::basic_node *>( target ) ) };
        if( targetcell == nullptr ) { continue; }
        if( targetcell->IsVelocity() ) {
            // jeśli odczyt komórki a komórka zawiera komendę SetVelocity albo ShuntVelocity
            // to event nie będzie dodawany do kolejki
            m_passive = true;
        }
    }
    if( m_targets.empty() ) {
        m_ignored = true;
        return;
    }
    // NOTE: GetValues retrieves data only from first specified memory cell
    // TBD, TODO: allow retrieval from more than one cell?
    m_input.data_source = m_targets.front();
}

// event type string
std::string
getvalues_event::type() const {

    return "getvalues";
}

// deserialize() subclass details
void
getvalues_event::deserialize_( cParser &Input, scene::scratch_data &Scratchpad ) {
    // nothing to do here, just preload next token
    Input.getTokens();
}

// run() subclass details
void
getvalues_event::run_() {

    auto const *cell { m_input.data_cell() };

    WriteLog( "Type: GetValues - "
        + cell->name() + " - ["
        + cell->Text() + "] ["
        + to_string( cell->Value1(), 2 ) + "] ["
        + to_string( cell->Value2(), 2 ) + "]" );

    if( m_activator == nullptr ) { return; }

    cell->PutCommand(
        m_activator->Mechanik,
        &cell->location() );

    // potwierdzenie wykonania dla serwera (odczyt semafora już tak nie działa)
    if( Global.iMultiplayer ) {
        multiplayer::WyslijEvent( m_name, m_activator->name() );
    }
}

// export_as_text() subclass details
void
getvalues_event::export_as_text_( std::ostream &Output ) const {
    // nothing to do here
}

// sends content of associated data cell to specified vehicle controller
void
getvalues_event::send_command( TController &Controller ) {

    Controller.PutCommand( input_text(), input_value( 1 ), input_value( 2 ), nullptr );
    m_input.data_cell()->StopCommandSent(); // komenda z komórki została wysłana
}
// returns: true if associated data cell contains a command for vehicle controller
bool
getvalues_event::is_command() const {
    // info o komendzie z komórki
    return m_input.data_cell()->StopCommand();
}

// input data access
std::string
getvalues_event::input_text() const {

    return m_input.data_cell()->Text();
}

TCommandType
getvalues_event::input_command() const {

    return m_input.data_cell()->Command();
}

double
getvalues_event::input_value( int Index ) const {

    Index &= 1; // tylko 1 albo 2 jest prawidłowy
    return Index == 1 ? m_input.data_cell()->Value1() : m_input.data_cell()->Value2();
}

glm::dvec3
getvalues_event::input_location() const {

    return m_input.data_cell()->location(); // współrzędne podłączonej komórki pamięci
}

TMemCell const *
getvalues_event::input_cell() const {

    return m_input.data_cell();
}



// prepares event for use
void
putvalues_event::init() {
    // nothing to do here
}

// event type string
std::string
putvalues_event::type() const {

    return "putvalues";
}

// deserialize() subclass details
void
putvalues_event::deserialize_( cParser &Input, scene::scratch_data &Scratchpad ) {

    Values read;
    Input.getTokens( 3 );
    // location, previously held in param 3, 4, 5
    Input
        >> read.location.x
        >> read.location.y
        >> read.location.z;
    Input.getTokens( 1, false ); // komendy 'case sensitive'
    Input >> read.command;
    // update data, previously stored in params 0, 1, 2
    Input.getTokens();
    if( Input.peek() != "none" ) {
        Input >> read.value1.emplace();
    }
    Input.getTokens();
    if( Input.peek() != "none" ) {
        Input >> read.value2.emplace();
    }
    // preload next token
    Input.getTokens();
    Load( read, Scratchpad, Input.Name() );
}

void
putvalues_event::Load( Values const &Read, scene::scratch_data &Scratchpad, std::string_view const File ) {

    m_input.location = Read.location;
    if( scene::gives_origin_again( m_input.location, Scratchpad ) ) {
        // a mistake of several includes in use (pkp/w28.inc, those of level crossings). the event is far from where it belongs,
        // and stays where it has always been. the log tells of the file once the scenery is loaded
        ++Scratchpad.origins_given_again[ std::string { File } ];
        m_input.location += Scratchpad.location.offset.top();
    }
    else {
        // the turn, the scale and the origin of the include, as for the nodes
        m_input.location = scene::origin_transform( m_input.location, Scratchpad );
    }
    // world.planet: onto the body
    m_input.location = world_geometry::scenery_point( m_input.location );

    auto token { Read.command };
    // command type, previously held in param 6
    if( token.starts_with("PassengerStopPoint:") ) {
        if( contains( token, '#' ) ) {
            token.erase( token.find( '#' ) ); // obcięcie unikatowości
        }
        // NOTE: the name stays as the scenery spells it, with its polish letters; whoever matches it with the name
        // a timetable has goes by timetable::stop_point_is_for(), which takes any spelling of the station
        m_input.command_type = TCommandType::cm_PassengerStopPoint;
        // nie do kolejki (dla SetVelocity też, ale jak jest do toru dowiązany)
        m_passive = true;
    }
    else if( token == "SetVelocity" ) {
        m_input.command_type = TCommandType::cm_SetVelocity;
        m_passive = true;
    }
    else if( token == "RoadVelocity" ) {
        m_input.command_type = TCommandType::cm_RoadVelocity;
        m_passive = true;
    }
    else if( token == "SectionVelocity" ) {
        m_input.command_type = TCommandType::cm_SectionVelocity;
        m_passive = true;
    }
    else if( token == "PointVelocity" ) {
        m_input.command_type = TCommandType::cm_PointVelocity;
        m_passive = true;
    }
    else if( token == "ShuntVelocity" ) {
        m_input.command_type = TCommandType::cm_ShuntVelocity;
        m_passive = true;
    }
    else if( token == "OutsideStation" ) {
        m_input.command_type = TCommandType::cm_OutsideStation;
        m_passive = true; // ma być skanowny, aby AI nie przekraczało W5
    }
    else if( token == "CabSignal" ) {
        m_input.command_type = TCommandType::cm_SecuritySystemMagnet;
        m_passive = true;
    }
    else if( token == "SignalAreaEnd" ) {
        // scanned, so the train sees where the interlocking area of the signal it passed ends
        m_input.command_type = TCommandType::cm_SignalAreaEnd;
        m_passive = true;
    }
    else {
        m_input.command_type = TCommandType::cm_Unknown;
    }
    // update data, previously stored in params 0, 1, 2
    m_input.data_text = token;
    if( Read.value1 ) {
        m_input.data_value_1 = *Read.value1;
    }
    if( Read.value2 ) {
        m_input.data_value_2 = *Read.value2;
    }
}

// run() subclass details
void
putvalues_event::run_() {

    WriteLog(
        "Type: PutValues - ["
        + m_input.data_text + "] ["
        + to_string( m_input.data_value_1, 2 ) + "] ["
        + to_string( m_input.data_value_2, 2 ) + "]" );

    if( crew::is_command( m_input.data_text ) ) {
        // a driver for the vehicle named in the command, or none (eu07/maszyna#510). not a command for a driver or
        // a vehicle to take, and it works with nothing setting the event off too (a key, an event launcher)
        crew::change( crew::parse( m_input.data_text, m_input.data_value_1, m_input.data_value_2 ), m_activator );
        return;
    }
    if( m_activator == nullptr ) { return; }
    // zamiana, bo fizyka ma inaczej niż sceneria
    // NOTE: y & z swap, negative x
    TLocation const loc {
        -m_input.location.x,
         m_input.location.z,
         m_input.location.y };

    if( m_activator->Mechanik ) {
        // przekazanie rozkazu do AI
        WriteLog( " Vehicle: [" + m_activator->Mechanik->Vehicle()->name() + "]" );
        m_activator->Mechanik->PutCommand(
            m_input.data_text,
            m_input.data_value_1,
            m_input.data_value_2,
            loc );
    }
    else if( m_activator->ctOwner
          && is_command_for_owner(m_input) ) {
        // send the command to consist owner,
        // we're acting on presumption there's hardly ever need to issue command to unmanned vehicle
        // and the intended recipient moved between vehicles after the event was queued
        WriteLog( " Vehicle: [" + m_activator->ctOwner->Vehicle()->name() + "]" );
        m_activator->ctOwner->PutCommand(
            m_input.data_text,
            m_input.data_value_1,
            m_input.data_value_2,
            loc );
    }
    else {
        // przekazanie do pojazdu
        WriteLog( " Vehicle: [" + m_activator->name() +"]" );
        m_activator->physics->PutCommand(
            m_input.data_text,
            m_input.data_value_1,
            m_input.data_value_2,
            loc );
    }
}

// export_as_text() subclass details
void
putvalues_event::export_as_text_( std::ostream &Output ) const {

    Output
        // location
        << m_input.location.x << ' '
        << m_input.location.y << ' '
        << m_input.location.z << ' '
        // command
        << m_input.data_text << ' '
        << m_input.data_value_1 << ' '
        << m_input.data_value_2 << ' ';
}

//determines whether provided input should be passed to consist owner
bool
putvalues_event::is_command_for_owner( input_data const &Input ) const {

    if (Input.data_text.starts_with("Load=") || Input.data_text.starts_with("UnLoad=")) {
		return false;
	}
    // TBD, TODO: add other exceptions

    return true;
}

// input data access
std::string
putvalues_event::input_text() const {

    return m_input.data_text;
}

TCommandType
putvalues_event::input_command() const {

    return m_input.command_type; // komenda zakodowana binarnie
}

double
putvalues_event::input_value( int Index ) const {

    Index &= 1; // tylko 1 albo 2 jest prawidłowy
    return Index == 1 ? m_input.data_value_1 : m_input.data_value_2;
}

glm::dvec3
putvalues_event::input_location() const {

    return m_input.location;
}



// prepares event for use
void
copyvalues_event::init() {
    // skopiowanie komórki do innej
    init_targets( simulation::Memory, "memory cell" );
    // source cell
    std::get<scene::basic_node *>( m_input.data_source ) = simulation::Memory.find( std::get<std::string>( m_input.data_source ) );
    if( std::get<scene::basic_node *>( m_input.data_source ) == nullptr ) {
        m_ignored = true; // deaktywacja
        ErrorLog( "Bad event: \"" + m_name + "\" (type: " + type() + ") can't find memory cell \"" + std::get<std::string>( m_input.data_source ) + "\"" );
    }
}

// event type string
std::string
copyvalues_event::type() const {

    return "copyvalues";
}

void
copyvalues_event::collect_names( std::vector<std::string> &Names ) const {

    basic_event::collect_names( Names );
    if( auto const &source { std::get<std::string>( m_input.data_source ) }; false == source.empty() ) {
        Names.push_back( source );
    }
}

// deserialize() subclass details
void
copyvalues_event::deserialize_( cParser &Input, scene::scratch_data &Scratchpad ) {

    Values read;
    std::string token;
    int paramidx { 0 };

    while( true == Input.getTokens()
        && false == (token = Input.peek()).empty()
        && false == is_keyword(token) ) {

        Input >> token;
        switch( ++paramidx ) {
            case 1: { // nazwa drugiej komórki (źródłowej) // previously stored in param 9
                read.source = token;
                break;
            }
            case 2: { // maska wartości
                read.mask = stol_def( token, flags::text | flags::value1 | flags::value2 );
                break;
            }
            default: {
                break;
            }
        }
    }
    Load( read );
}

void
copyvalues_event::Load( Values const &Read ) {

    if( Read.source ) {
        std::get<std::string>( m_input.data_source ) = *Read.source;
    }
    m_input.flags = Read.mask.value_or( flags::text | flags::value1 | flags::value2 ); // normalnie trzy
}

// run() subclass details
// TODO: update and copy values run_ methods are largely identical, refactor to a single helper
void
copyvalues_event::run_() {
    // skopiowanie wartości z innej komórki
    auto const *datasource { static_cast<TMemCell *>( std::get<scene::basic_node *>( m_input.data_source ) ) };
    m_input.data_text = datasource->Text();
    m_input.data_value_1 = datasource->Value1();
    m_input.data_value_2 = datasource->Value2();

    WriteLog( "Type: CopyValues - ["
        + ( m_input.flags & flags::text ? m_input.data_text : "X" ) + "] ["
        + ( m_input.flags & flags::value1 ? to_string( m_input.data_value_1, 2 ) : "X" ) + "] ["
        + ( m_input.flags & flags::value2 ? to_string( m_input.data_value_2, 2 ) : "X" ) + "]" );
    for( auto &target : m_targets ) {
        auto *targetcell { static_cast<TMemCell *>( std::get<scene::basic_node *>( target ) ) };
        if( targetcell == nullptr ) { continue; }
        targetcell->UpdateValues(
            m_input.data_text,
            m_input.data_value_1,
            m_input.data_value_2,
            m_input.flags );
        WriteLog( " Memcell: " + targetcell->name() + " - " + targetcell->Values() );
        if( targetcell->Track == nullptr ) { continue; }
        // McZapkie-100302 - updatevalues oprocz zmiany wartosci robi putcommand dla wszystkich 'dynamic' na danym torze
        auto const &location { targetcell->location() };
        for( auto vehicle : targetcell->Track->Dynamics ) {
            if( vehicle->Mechanik ) {
                WriteLog( " Vehicle: [" + vehicle->name() + "]" );
                targetcell->PutCommand(
                    vehicle->Mechanik,
                    &location );
            }
        }
    }
}

// export_as_text() subclass details
void
copyvalues_event::export_as_text_( std::ostream &Output ) const {

    auto const *datasource { static_cast<TMemCell *>( std::get<scene::basic_node *>( m_input.data_source ) ) };
    Output
        << ( datasource != nullptr ?
                datasource->name() :
                std::get<std::string>( m_input.data_source ) )
        << ' ' << ( m_input.flags & ( flags::text | flags::value1 | flags::value2 ) ) << ' ';
}



// prepares event for use
void
whois_event::init() {

    init_targets( simulation::Memory, "memory cell" );
}

// event type string
std::string
whois_event::type() const {

    return "whois";
}

// deserialize() subclass details
void
whois_event::deserialize_( cParser &Input, scene::scratch_data &Scratchpad ) {

    Values read;
    std::string token;

    while( true == Input.getTokens()
        && false == (token = Input.peek()).empty()
        && false == is_keyword(token) ) {

        Input >> token;
        if( false == read.mask.has_value() ) { // maska wartości
            read.mask = stol_def( token, flags::text | flags::value1 | flags::value2 );
        }
    }
    Load( read );
}

void
whois_event::Load( Values const &Read ) {

    m_input.flags = Read.mask.value_or( flags::text | flags::value1 | flags::value2 ); // normalnie trzy
}

namespace {

// the driver who knows of the consist of the vehicle: the one in charge in it, or the one the vehicle belongs to
TController * reporting_driver( TDynamicObject const &vehicle ) {

    return (
        vehicle.Mechanik != nullptr && vehicle.Mechanik->primary() ?
            vehicle.Mechanik :
            vehicle.ctOwner );
}

// the parts of the cell the parameter of whois has written
int cell_parts( unsigned int const parameter ) {

    using enum basic_event::flags;
    return static_cast<int>( parameter & ( text | value1 | value2 ) );
}

// +48
void report_station_after_next( TMemCell &cell, TDynamicObject const &vehicle, unsigned int const parameter ) {

    // the timetable entry one past the next stop, and whether the train stops there
    auto const *owner { reporting_driver( vehicle ) };
    auto const *entry { (
        owner != nullptr ?
            &owner->TrainTimetable().TimeTableEntryAhead( 1 ) :
            nullptr ) };
    auto const aheadname { ( entry != nullptr ? entry->StationName : "none" ) };
    auto const aheadstop { ( entry != nullptr && entry->Ah >= 0 ? 1 : 0 ) };

    cell.UpdateValues(
        aheadname, // station after the next one
        0, // unused
        aheadstop, // stop there or passthrough
        cell_parts( parameter ) );

    WriteLog(
        std::format( "Type: WhoIs ({}) - [station after next: {}], [X], [stop there: {}]",
            parameter, aheadname, aheadstop != 0 ? "yes" : "no" ) );
}

// +40, next station name
void report_next_station( TMemCell &cell, TDynamicObject const &vehicle, unsigned int const parameter ) {

    auto const *owner { reporting_driver( vehicle ) };
    auto const nextstop { (
        owner != nullptr ?
            owner->TrainTimetable().NextStop() :
            "none" ) };
    auto const isstop { (
        owner != nullptr && owner->IsStop() ?
            1 :
            0 ) }; // 1, gdy ma tu zatrzymanie

    cell.UpdateValues(
        nextstop, // next station name
        0, // unused
        isstop, // stop at next station or passthrough
        cell_parts( parameter ) );

    WriteLog(
        std::format( "Type: WhoIs ({}) - [next station: {}], [X], [stop at next station: {}]",
            parameter, nextstop, isstop != 0 ? "yes" : "no" ) );
}

// +32, vehicle name
void report_vehicle_name( TMemCell &cell, TDynamicObject const &vehicle, unsigned int const parameter ) {

    cell.UpdateValues(
        vehicle.asName, // vehicle name
        0, // unused
        0, // unused
        cell_parts( parameter ) );

    WriteLog(
        std::format( "Type: WhoIs ({}) - [name: {}], [X], [X]",
            parameter, vehicle.asName ) );
}

// +24, jeśli typ pojazdu
void report_vehicle_type( TMemCell &cell, TDynamicObject const &vehicle, unsigned int const parameter ) {

    // TODO: define and recognize individual request types
    auto const *owner { reporting_driver( vehicle ) };
    auto const consistbrakelevel { (
        owner != nullptr ?
            owner->BrakesReleaseLevel() :
            -1.0 ) };
    auto const collisiondistance { (
        owner != nullptr ?
            owner->TrackObstacle() :
            -1.0 ) };

    cell.UpdateValues(
        vehicle.physics->TypeName, // typ pojazdu
        consistbrakelevel,
        collisiondistance,
        cell_parts( parameter ) );

    WriteLog(
        std::format( "Type: WhoIs ({}) - [type: {}], [consist brake level: {}], [obstacle distance: {} m]",
            parameter, vehicle.physics->TypeName, to_string( consistbrakelevel, 2 ), to_string( collisiondistance, 2 ) ) );
}

// +16, jeśli parametry ładunku
void report_vehicle_load( TMemCell &cell, TDynamicObject const &vehicle, unsigned int const parameter ) {

    cell.UpdateValues(
        vehicle.physics->LoadType.name, // nazwa ładunku
        vehicle.physics->LoadAmount(), // aktualna ilość
        vehicle.physics->MaxLoad(), // maksymalna ilość
        cell_parts( parameter ) );

    WriteLog(
        std::format( "Type: WhoIs ({}) - [load type: {}], [current load: {}], [max load: {}]",
            parameter, vehicle.physics->LoadType.name, to_string( vehicle.physics->LoadAmount(), 2 ), to_string( vehicle.physics->MaxLoad(), 2 ) ) );
}

// +8, jeśli miejsce docelowe pojazdu
void report_destination( TMemCell &cell, TDynamicObject const &vehicle, unsigned int const parameter ) {

    cell.UpdateValues(
        vehicle.asDestination, // adres docelowy
        vehicle.DirectionGet(), // kierunek pojazdu względem czoła składu (1=zgodny,-1=przeciwny)
        vehicle.physics->Power, // moc pojazdu silnikowego: 0 dla wagonu
        cell_parts( parameter ) );

    WriteLog(
        std::format( "Type: WhoIs ({}) - [destination: {}], [direction: {}], [engine power: {}]",
            parameter, vehicle.asDestination, vehicle.DirectionGet(), to_string( vehicle.physics->Power, 2 ) ) );
}

// +0
void report_train( TMemCell &cell, TDynamicObject const &vehicle, unsigned int const parameter ) {

    // same owner selection as in the other reports above: fall back to
    // the consist's controlling vehicle if the activator itself isn't one (e.g. a wagon
    // triggered the event ahead of its locomotive) - +0 used to require the activator's
    // own Mechanik and silently produce nothing for a wagon-triggered whois
    auto const *owner { reporting_driver( vehicle ) };
    if( owner != nullptr ) {
        cell.UpdateValues(
            owner->TrainName(),
            owner->StationCount() - owner->StationIndex(), // ile przystanków do końca
            owner->IsStop() ?
                1 :
                0, // 1, gdy ma tu zatrzymanie
            cell_parts( parameter ) );
        WriteLog(
            std::format( "Type: WhoIs ({}) - [train: {}], [stations left: {}], [stop at next station: {}]",
                parameter, owner->TrainName(), owner->StationCount() - owner->StationIndex(), owner->IsStop() ? "yes" : "no" ) );
    }
}

// writes what whois with the parameter asks of the vehicle into the cell
void report_vehicle( TMemCell &cell, TDynamicObject const &vehicle, unsigned int const parameter, whois::question const question ) {

    using enum whois::question;
    switch( question ) {
        case station_after_next: { report_station_after_next( cell, vehicle, parameter ); break; }
        case next_station: { report_next_station( cell, vehicle, parameter ); break; }
        case vehicle_name: { report_vehicle_name( cell, vehicle, parameter ); break; }
        case vehicle_type: { report_vehicle_type( cell, vehicle, parameter ); break; }
        case vehicle_load: { report_vehicle_load( cell, vehicle, parameter ); break; }
        case destination: { report_destination( cell, vehicle, parameter ); break; }
        default: { report_train( cell, vehicle, parameter ); break; }
    }
}

} // namespace

// run() subclass details
void
whois_event::run_() {

    if( m_activator == nullptr ) {
        // no triggering vehicle to report on - most likely whois was launched from a
        // scenery event chain rather than a track/isolation crossing
        WriteLog(std::format("Type: WhoIs ({}) - no activator, event ignored", m_input.flags));
        return;
    }

    // the question asked of the vehicle (world/whoismode.h), +56 asks what +40 asks
    auto const question { whois::question_of( m_input.flags ) };

    for( auto &target : m_targets ) {
        auto *targetcell { static_cast<TMemCell *>( std::get<scene::basic_node *>( target ) ) };
        if( targetcell == nullptr ) { continue; }
        // event effect code
        // +48: station after the next one, unused, stop there or passthrough
        // +40: next station name, unused, stop at next station (duplicate of +0 2nd numeric value)
        // +32: vehicle name
        // +24: vehicle type, consist brake level, obstacle distance
        // +16: load type, load amount, max load amount
        // +8: destination, direction, engine power
        // +0: train name, station count, stop on next station
        report_vehicle( *targetcell, *m_activator, m_input.flags, question );
    }
}

// export_as_text() subclass details
void
whois_event::export_as_text_( std::ostream &Output ) const {

    Output << ( m_input.flags & ( flags::text | flags::value1 | flags::value2 ) ) << ' ';
}



// prepares event for use
void
logvalues_event::init() {

    init_targets( simulation::Memory, "memory cell" );
}

// event type string
std::string
logvalues_event::type() const {

    return "logvalues";
}

// deserialize() subclass details
void
logvalues_event::deserialize_( cParser &Input, scene::scratch_data &Scratchpad ) {
    // nothing to do here, just preload next token
    Input.getTokens();
}

// run() subclass details
void
logvalues_event::run_() {
    // zapisanie zawartości komórki pamięci do logu
    if( m_targets.empty() ) {
        // lista wszystkich
        simulation::Memory.log_all();
    }
    else {
        // jeśli była podana nazwa komórki
        for( auto &target : m_targets ) {
            auto const *targetcell { static_cast<TMemCell const *>( std::get<scene::basic_node *>( target ) ) };
            if( targetcell == nullptr ) { continue; }
            targetcell->LogValues();
        }
    }
}

// export_as_text() subclass details
void
logvalues_event::export_as_text_( std::ostream &Output ) const {
    // the event has nothing of its own to write
}



// prepares event for use
void
multi_event::init() {

    // the lead of a repeated name has its comparison off (LeadRepeatedName()), and the cells it compares named as for any other
    auto const conditiontchecksmemcell { ( ( m_conditions.flags | leadComparison ) & ( flags::text | flags::value1 | flags::value2 ) ) != 0 };
    // not all multi-events have memory cell checks, for the ones which don't we can keep quiet about it
    init_targets( simulation::Memory, "memory cell", conditiontchecksmemcell );
    if( m_ignored ) {
        // legacy compatibility behaviour, instead of disabling the event we disable the memory cell comparison test
        if( conditiontchecksmemcell
         && std::ranges::any_of( m_targets, []( basic_node const &Target ) { return std::get<scene::basic_node *>( Target ) == nullptr; } ) ) {
            // init_targets() named the missing cell; say what it does to the event, as it isn't what the scenery asks for
            // the track and probability tests still apply, only the comparison is off
            auto const otherconditions { ( m_conditions.flags & ( flags::track_busy | flags::track_free | flags::probability ) ) != 0 };
            ErrorLog( std::format(
                "Bad event: \"{}\" compares a memory cell which doesn't exist, so its memcompare test is off{}",
                m_name,
                otherconditions ? std::string() : " and it always runs the events before its else" ) );
        }
        m_conditions.flags &= ~( flags::text | flags::value1 | flags::value2 );
        leadComparison = 0;
        m_ignored = false;
    }
    // conditional data
    m_conditions.bind( &m_targets );
    m_conditions.init( m_name );
    // child events bindings
    for( auto &childevent : m_children ) {
        std::get<basic_event *>( childevent ) = simulation::Events.FindEvent( std::get<std::string>( childevent ) );
        if( std::get<basic_event *>( childevent ) == nullptr
         && false == simulation::Events.is_deferred( std::get<std::string>( childevent ) ) ) {
            ErrorLog( "Bad event: \"" + m_name + "\" (type: " + type() + ") can't find event \"" + std::get<std::string>( childevent ) + "\"" );
        }
    }
}

void
multi_event::rebind_children() {

    for( auto &childevent : m_children ) {
        if( std::get<basic_event *>( childevent ) == nullptr ) {
            std::get<basic_event *>( childevent ) = simulation::Events.FindEvent( std::get<std::string>( childevent ) );
        }
    }
}

std::vector<basic_event *> multi_event::children() const {
    std::vector<basic_event *> result;
    for (auto const &childevent : m_children) {
        if (std::get<basic_event *>(childevent) != nullptr) {
            result.push_back(std::get<basic_event *>(childevent));
        }
    }
    return result;
}

std::vector<std::pair<basic_event *, bool>> multi_event::branches() const {
    std::vector<std::pair<basic_event *, bool>> result;
    for (auto const &childevent : m_children) {
        if (std::get<basic_event *>(childevent) != nullptr) {
            // the flag is set for the ones before "else"
            result.emplace_back(std::get<basic_event *>(childevent), false == std::get<bool>(childevent));
        }
    }
    return result;
}

std::vector<scene::basic_node *> basic_event::target_nodes() const {
    std::vector<scene::basic_node *> result;
    for (auto const &target : m_targets) {
        if (std::get<scene::basic_node *>(target) != nullptr) {
            result.push_back(std::get<scene::basic_node *>(target));
        }
    }
    return result;
}

void
basic_event::collect_references( references &References ) const {

    for( auto const *node : target_nodes() ) {
        References.nodes.push_back( node );
        References.names.push_back( node->name() );
    }
}

void
input_event::collect_references( references &References ) const {

    basic_event::collect_references( References );
    if( auto const *source { std::get<scene::basic_node *>( m_input.data_source ) }; source != nullptr ) {
        References.nodes.push_back( source );
        References.names.push_back( source->name() );
    }
}

void
updatevalues_event::collect_references( references &References ) const {

    input_event::collect_references( References );
    m_conditions.collect_tracks( References );
}

void
multi_event::collect_references( references &References ) const {

    basic_event::collect_references( References );
    m_conditions.collect_tracks( References );
    for( auto const &child : m_children ) {
        if( auto const *event { std::get<basic_event *>( child ) }; event != nullptr ) {
            References.events.push_back( event );
        }
    }
}

void
sound_event::collect_references( references &References ) const {

    basic_event::collect_references( References );
    for( auto const &target : m_sounds ) {
        if( auto const *sound { std::get<sound_source *>( target ) }; sound != nullptr ) {
            References.nodes.push_back( sound );
            References.names.push_back( sound->name() );
        }
    }
}

void
texture_event::collect_references( references &References ) const {

    basic_event::collect_references( References );
    if( auto const *source { std::get<scene::basic_node *>( m_input.data_source ) }; source != nullptr ) {
        References.nodes.push_back( source );
        References.names.push_back( source->name() );
    }
}

void
multi_event::collect_names( std::vector<std::string> &Names ) const {

    basic_event::collect_names( Names );
    for( auto const &child : m_children ) {
        Names.push_back( std::get<std::string>( child ) );
    }
}

std::vector<std::string> multi_event::dump_children_names() const {
    std::vector<std::string> result;
    for (auto const &childevent : m_children) {
        result.push_back(std::get<std::string>(childevent));
    }
    return result;
}

// event type string
std::string
multi_event::type() const {

    return "multiple";
}

// deserialize() subclass details
void
multi_event::deserialize_( cParser &Input, scene::scratch_data &Scratchpad ) {

    Values read;
    std::string token;
    while( true == Input.getTokens()
        && false == (token = Input.peek()).empty()
        && false == is_keyword(token) ) {

        if( token == "condition" ) {
            read.conditions = event_conditions::Read( Input );
            // NOTE: condition block comes last so we can bail out afterwards
            break;
        }
        else if( token == "else" ) {
            // zmiana flagi dla słowa "else"
            read.otherwise = !read.otherwise;
        }
        else {
            // potentially valid event name
            read.children.emplace_back( token, read.otherwise );
        }
    }
    Load( read );
}

void
multi_event::Load( Values const &Read ) {

    for( auto const &child : Read.children ) {
        if( child.name.starts_with("none_") ) {
            // eventy rozpoczynające się od "none_" są ignorowane
            WriteLog( "Multi-event \"" + m_name + "\" ignored link to event \"" + child.name + "\"" );
        }
        else {
            m_children.emplace_back( child.name, nullptr, child.otherwise == false );
        }
    }
    m_conditions.has_else = Read.otherwise;
    m_conditions.Load( Read.conditions, m_name );
}

void
multi_event::LeadRepeatedName( bool const Lead ) {

    if( Lead == LeadsRepeatedName() ) {
        return;
    }
    basic_event::LeadRepeatedName( Lead );
    auto constexpr comparison { static_cast<unsigned int>( flags::text | flags::value1 | flags::value2 ) };
    if( Lead ) {
        leadComparison = m_conditions.flags & comparison;
        m_conditions.flags &= ~comparison;
    }
    else {
        m_conditions.flags |= std::exchange( leadComparison, 0u );
    }
}

// run() subclass details
void
multi_event::run_() {

    auto const conditiontest { m_conditions.test() };
    if( conditiontest
     || m_conditions.has_else ) {
           // warunek spelniony albo było użyte else
        WriteLog( "Type: Multi-event" );
        for( auto &childwrapper : m_children ) {
            auto *childevent { std::get<basic_event*>( childwrapper ) };
            if( std::get<bool>( childwrapper ) != conditiontest ) { continue; }
            if( childevent == nullptr ) {
                // an event of a region of the logic not loaded yet runs when it is
                simulation::Events.launch_deferred( std::get<std::string>( childwrapper ), m_activator );
                continue;
            }

            if( childevent != this ) {
                // normalnie dodać
                simulation::Events.AddToQuery( childevent, m_activator );
            }
            else {
                // jeśli ma być rekurencja to musi mieć sensowny okres powtarzania
                if( m_delay >= 5.0 ) {
                    simulation::Events.AddToQuery( this, m_activator );
                }
            }
        }
        if( Global.iMultiplayer
         && false == m_conditions.has_else ) {
            // dajemy znać do serwera o wykonaniu, jednoznaczne tylko, gdy nie było else
            if( m_activator ) {
                multiplayer::WyslijEvent( m_name, m_activator->name() );
            }
            else {
                multiplayer::WyslijEvent( m_name, "" );
            }
        }
    }
}

// export_as_text() subclass details
void
multi_event::export_as_text_( std::ostream &Output ) const {

    for( auto const &childevent : m_children ) {
        if( true == std::get<bool>( childevent ) ) {
            auto const *childeventdata { std::get<basic_event *>( childevent ) };
            Output
                << ( childeventdata != nullptr ?
                    childeventdata->m_name :
                    std::get<std::string>( childevent ) )
                << ' ';
        }
    }
    // optional 'else' block
    if( true == m_conditions.has_else ) {
        Output << "else ";
        for( auto const &childevent : m_children ) {
            if( false == std::get<bool>( childevent ) ) {
                auto const *childeventdata{ std::get<basic_event *>( childevent ) };
                Output
                    << ( childeventdata != nullptr ?
                        childeventdata->m_name :
                        std::get<std::string>( childevent ) )
                    << ' ';
            }
        }
    }

    m_conditions.export_as_text( Output );
}



// prepares event for use
void
sound_event::init() {
    // odtworzenie dźwięku
    for( auto &target : m_sounds ) {
        std::get<sound_source *>( target ) = simulation::Sounds.find( std::get<std::string>( target ) );
        if( std::get<sound_source *>( target ) == nullptr ) {
            m_ignored = true; // deaktywacja
            ErrorLog( "Bad event: \"" + m_name + "\" (type: " + type() + ") can't find static sound \"" + std::get<std::string>( target ) + "\"" );
        }
    }
}

// event type string
std::string
sound_event::type() const {

    return "sound";
}

// deserialize() subclass details
void
sound_event::deserialize_( cParser &Input, scene::scratch_data &Scratchpad ) {

    Values read;
    Input.getTokens();
    // playback mode, previously held in param 0 // 0: wylaczyc, 1: wlaczyc; -1: wlaczyc zapetlone
    Input >> read.mode;
    Input.getTokens();
    if( false == is_keyword( Input.peek() ) ) {
        // optional parameter, radio channel to receive/broadcast the sound, previously held in param 1
        Input >> read.channel.emplace();
        Input.getTokens(); // preload next token
    }
    Load( read );
}

void
sound_event::Load( Values const &Read ) {

    m_soundmode = Read.mode;
    if( Read.channel ) {
        m_soundradiochannel = *Read.channel;
    }
}

void
sound_event::collect_names( std::vector<std::string> &Names ) const {

    basic_event::collect_names( Names );
    for( auto const &sound : m_sounds ) {
        Names.push_back( std::get<std::string>( sound ) );
    }
}

// run() subclass details
void
sound_event::run_() {

    auto const *soundmodename { "stop" };
    if( m_soundmode == 1 ) {
        soundmodename = "play";
    }
    else if( m_soundmode == -1 ) {
        soundmodename = "loop";
    }
    auto const channel { m_soundradiochannel > 0 ? std::format( " [channel {}]", m_soundradiochannel ) : std::string {} };
    WriteLog( std::format( "Type: Sound - [{}]{}", soundmodename, channel ) );
    for( auto &target : m_sounds ) {
        auto *targetsound = std::get<sound_source *>( target );
        if( targetsound == nullptr ) { continue; }
        // event effect code
        switch( m_soundmode ) {
            // trzy możliwe przypadki:
            case 0: {
                targetsound->stop();
                break;
            }
            case 1: {
                if( m_soundradiochannel > 0 ) {
                    simulation::radio_message(
                        targetsound,
                        m_soundradiochannel );
                }
                else {
                    targetsound->play( sound_flags::exclusive | sound_flags::event );
                }
                break;
            }
            case -1: {
                targetsound->play( sound_flags::exclusive | sound_flags::looping | sound_flags::event );
                break;
            }
            default: {
                break;
            }
        }
    }
}

// export_as_text() subclass details
void
sound_event::export_as_text_( std::ostream &Output ) const {

    // playback mode
    Output << m_soundmode << ' ';
    // optional radio channel
    if( m_soundradiochannel > 0 ) {
        Output << m_soundradiochannel << ' ';
    }
}

void
sound_event::setTargets( std::vector<std::string> const &Names ) {
    // sound objects don't inherit from scene node, so we can't use the same container
    // TODO: fix this, having sounds as scene nodes (or a node wrapper for one) might have benefits elsewhere
    for( auto const &target : Names ) {
        // actual bindings to targets of proper type are created during scenario initialization
        if( target != "none" ) {
            m_sounds.emplace_back( target, nullptr );
        }
    }
}



TMemCell const *
texture_event::input_data::data_cell() const {

    return static_cast<TMemCell const *>( std::get<scene::basic_node *>( data_source ) );
}
TMemCell *
texture_event::input_data::data_cell() {

    return static_cast<TMemCell *>( std::get<scene::basic_node *>( data_source ) );
}



void
basic_event::init_model_targets() {

    for( auto &target : m_targets ) {
        auto const &name { std::get<std::string>( target ) };
        auto &node { std::get<scene::basic_node *>( target ) };
        if( simulation::kept_models::Expected( name ) ) {
            node = nullptr;
            continue;
        }
        node = simulation::Instances.find( name );
        if( node == nullptr ) {
            m_ignored = true; // deaktywacja
            ErrorLog( "Bad event: \"" + m_name + "\" (type: " + type() + ") can't find model instance \"" + name + "\"" );
        }
    }
}

TAnimModel *
basic_event::model_target( basic_node const &Target ) {

    if( auto const &name { std::get<std::string>( Target ) }; simulation::kept_models::Expected( name ) ) {
        return simulation::Instances.find( name );
    }
    return static_cast<TAnimModel *>( std::get<scene::basic_node *>( Target ) );
}

// prepares event for use
void
texture_event::init() {
    // target models
    init_model_targets();
    // optional input data memory cell
    TMemCell *inputcell { nullptr };
    if( auto const &inputcellname { std::get<std::string>( m_input.data_source ) }; inputcellname != "none" ) {
        inputcell = simulation::Memory.find( inputcellname );
        if( inputcell == nullptr ) {
            ErrorLog( "Bad event: \"" + m_name + "\" (type: " + type() + ") can't find memory cell \"" + inputcellname + "\"" );
        }
    }
    std::get<scene::basic_node *>( m_input.data_source ) = inputcell;
}

// event type string
std::string
texture_event::type() const {

    return "texture";
}

// deserialize() subclass details
void
texture_event::deserialize_( cParser &Input, scene::scratch_data &Scratchpad ) {

    Values read;
    Input.getTokens( 3 );
    Input
        >> read.skinIndex
        >> read.skin
        >> read.cell;
    Input.getTokens(); // preload next token
    Load( read );
}

void
texture_event::Load( Values const &Read ) {

    m_skinindex = Read.skinIndex;
    m_skin = Read.skin;
    std::get<std::string>( m_input.data_source ) = Read.cell;
    // validate input
    if( m_skinindex < 0 ) {
        // intercept potential error, index specified using .t3d format convention
        m_skinindex *= -1;
    }
    m_skinindex = std::clamp( m_skinindex, 1, 4 ); // TODO: define-based upper bound in case of future extension
}

void
texture_event::collect_names( std::vector<std::string> &Names ) const {

    basic_event::collect_names( Names );
    if( auto const &source { std::get<std::string>( m_input.data_source ) }; false == source.empty() ) {
        Names.push_back( source );
    }
}

// run() subclass details
void
texture_event::run_() {

    material_handle material { null_handle };

    if( m_input.data_cell() == nullptr ) {
        // straightforward variant without parameters, we can pass expression directly
        material = GfxRenderer->Fetch_Material( m_skin );
    }
    else {
        // variant with memory cell: pass the cell content as parameters and generate filename
        cParser expression(
            m_skin, cParser::buffer_TEXT,
            "", true,
            {   m_input.data_cell()->Text(),
                to_string( m_input.data_cell()->Value1(), 0 ), // memory cell values are passed as ints
                to_string( m_input.data_cell()->Value2(), 0 ) } );
        material = GfxRenderer->Fetch_Material( expression.getToken<std::string>( false, "\n\r" ) );
    }
    // assign received material to target models
    for( auto const &target : m_targets ) {
        auto *targetmodel { model_target( target ) };
        if( targetmodel != nullptr ) {
            // event effect code
            targetmodel->SkinSet( m_skinindex, material );
        }
        else if( auto const &name { std::get<std::string>( target ) }; simulation::kept_models::Expected( name ) ) {
            // a model the streaming makes later gets it then
            simulation::kept_models::For( name ).Skin( m_skinindex, material );
        }
    }
}

// export_as_text() subclass details
void
texture_event::export_as_text_( std::ostream &Output ) const {

    // playback mode
    Output
        << m_skinindex << ' '
        << m_skin << ' '
        << std::get<std::string>( m_input.data_source ) << ' ';
}



// prepares event for use
void
animation_event::init() {
    // animacja modelu
    init_model_targets();
    // custom target initialization code
    if( ( m_animationtype == clip_animation ) || ( m_animationtype == channel_animation ) ) {
        // clips and channels go by the model, not by its submodels
        return;
    }
    if( m_animationtype == 4 ) {
        // vmd animations target whole model
        return;
    }
    // locate and set up animated submodels
    m_animationcontainers.clear();
    for( auto &target : m_targets ) {
        auto *targetmodel { static_cast<TAnimModel *>( std::get<scene::basic_node *>( target ) ) };
        // a model the streaming makes later is animated as the event runs (run_streamed())
        if( targetmodel == nullptr ) { continue; }
		auto targetcontainer{ targetmodel->GetContainer( m_animationsubmodel ) };
		if( !targetcontainer ) {
            m_ignored = true;
            ErrorLog( "Bad event: \"" + m_name + "\" (type: " + type() + ") can't find submodel " + m_animationsubmodel + " in model instance \"" + targetmodel->name() + "\"" );
            break;
        }
        targetcontainer->WillBeAnimated(); // oflagowanie animacji
        if( targetcontainer->Event() == nullptr ) {
            // nie szukać, gdy znaleziony
            targetcontainer->EventAssign( simulation::Events.FindEvent( targetmodel->name() + '.' + m_animationsubmodel + ":done" ) );
        }
        m_animationcontainers.emplace_back( targetcontainer );
    }
}

// event type string
std::string
animation_event::type() const {

    return "animation";
}

// deserialize() subclass details
void
animation_event::deserialize_( cParser &Input, scene::scratch_data &Scratchpad ) {

    Values read;
    Input.getTokens();
    Input >> read.kind;
    if( read.kind == "rotate" // obrót względem osi
     || read.kind == "translate" // przesuw o wektor
     || read.kind == "digital" // licznik cyfrowy
     || read.kind.ends_with(".vmd") ) { // animacja z pliku VMD
        Input.getTokens();
        // animation submodel, previously held in param 9
        Input >> read.submodel;
        Input.getTokens( 4 );
        // animation params, previously held in param 1, 2, 3, 4
        Input
            >> read.parameters[ 0 ]
            >> read.parameters[ 1 ]
            >> read.parameters[ 2 ]
            >> read.parameters[ 3 ];
    }
    else if( read.kind == "clip" || read.kind == "channel" ) {
        // an animation clip or a channel of the model (EU07M): its name, as written (the parser would lowercase it), and its pace
        // or value
        Input.getTokens( 1, false );
        Input >> read.submodel;
        Input.getTokens( 1 );
        if( is_keyword( Input.peek() ) ) {
            // no value: the keyword read is the next token of the event, not a number of it
            read.first = false;
            Load( read );
            return;
        }
        Input >> read.parameters[ 0 ];
    }
    // preload next token
    Input.getTokens();
    Load( read );
}

void
animation_event::Load( Values const &Read ) {

    if( Read.kind == "clip" ) {
        // a pace of 0 stops the clips playing
        m_animationsubmodel = Read.submodel;
        m_animationtype = clip_animation;
        if( false == Read.first ) {
            // no pace: the clip plays at its own
            m_animationparams[ 0 ] = 1.0;
            ErrorLog( "Bad event: \"" + m_name + "\" (type: " + type() + ") gives no pace for clip \"" + m_animationsubmodel + "\", it plays at its own" );
            return;
        }
        m_animationparams[ 0 ] = Read.parameters[ 0 ];
        return;
    }
    if( Read.kind == "channel" ) {
        m_animationsubmodel = Read.submodel;
        m_animationtype = channel_animation;
        if( false == Read.first ) {
            // no value: the channel is set to 0
            m_animationparams[ 0 ] = 0.0;
            ErrorLog( std::format( R"(Bad event: "{}" (type: {}) gives no value for channel "{}", it's set to 0)", m_name, type(), m_animationsubmodel ) );
            return;
        }
        m_animationparams[ 0 ] = Read.parameters[ 0 ];
        return;
    }
    // animation type, previously held in param 0
    if( Read.kind == "rotate" ) { // obrót względem osi
        m_animationtype = 1;
    }
    else if( Read.kind == "translate" ) { // przesuw o wektor
        m_animationtype = 2;
    }
    else if( Read.kind == "digital" ) { // licznik cyfrowy
        m_animationtype = 8;
    }
    else if( Read.kind.ends_with(".vmd") ) { // na razie tu, może będzie inaczej
        loadFile( Read.kind );
        m_animationtype = 4;
    }
    else {
        return;
    }
    // animation submodel, previously held in param 9
    m_animationsubmodel = Read.submodel;
    if( m_animationtype == 8 ) {
        ErrorLog( std::format( R"(Bad event: "{}" (type: {}) uses the digital animation, which isn't supported: submodel "{}" won't move)", m_name, type(), m_animationsubmodel ) );
    }
    // animation params, previously held in param 1, 2, 3, 4
    m_animationparams = Read.parameters;
}

// the animation of a .vmd file, in the folder of the models
void
animation_event::loadFile( std::string const &File ) {

    m_animationfilename = File;
    // the name comes from the data: a path leading out of the folder of the simulator isn't opened, and reads as empty
    std::ifstream file;
    if( true == DataPathAllowed( paths::models + m_animationfilename ) ) {
        file.open( FileOnDisk( paths::models + m_animationfilename ), std::ios::binary | std::ios::ate );
    }
    file.unsetf( std::ios::skipws );
    auto size = file.tellg();   // ios::ate already positioned us at the end of the file
    file.seekg( 0, std::ios::beg ); // rewind the caret afterwards
    // animation data and its size, previously held in params 8 and 7
    if( size > 0 ) {
        m_animationfiledata.resize( static_cast<std::size_t>( size ) );
        file.read( m_animationfiledata.data(), size ); // wczytanie pliku
    }
    else {
        ErrorLog( std::format( R"(Bad event: "{}" (type: {}) can't read the animation file "{}")", m_name, type(), m_animationfilename ) );
    }
}

// run() subclass details
void
animation_event::run_() {

    WriteLog( "Type: Animation" );
    if( ( m_animationtype == clip_animation ) || ( m_animationtype == channel_animation ) ) {
        run_clips();
        return;
    }
	// animation modes target specific submodels
	m_animationcontainers.remove_if([this](std::weak_ptr<TAnimContainer> ptr)
	{
		auto targetcontainer = ptr.lock();
		if (!targetcontainer)
			return true;

		switch( m_animationtype ) {
		    case 1: { // rotate
			    targetcontainer->SetRotateAnim(
				    glm::make_vec3( m_animationparams.data() ),
				    m_animationparams[ 3 ] );
				break;
		    }
		    case 2: { // translate
			    targetcontainer->SetTranslateAnim(
				    glm::make_vec3( m_animationparams.data() ),
				    m_animationparams[ 3 ] );
				break;
		    }
			// the digital mode (8) isn't supported, the log told so when the event was read
		    default: {
			    break;
		    }
		}
		return false;
	});
    run_streamed();
}

// the rotation and the shift of the part of each model the streaming makes later or lets go of: of one made now as of the others,
// of one not made kept for it (simulation::kept_models)
void
animation_event::run_streamed() const {

    if( m_animationtype != 1 && m_animationtype != 2 ) { return; }
    for( auto const &target : m_targets ) {
        auto const &name { std::get<std::string>( target ) };
        if( false == simulation::kept_models::Expected( name ) ) { continue; }
        auto const values { glm::make_vec3( m_animationparams.data() ) };
        auto *model { simulation::Instances.find( name ) };
        if( model == nullptr ) {
            auto &kept { simulation::kept_models::For( name ) };
            if( m_animationtype == 1 ) { kept.Rotate( m_animationsubmodel, values ); }
            else { kept.Translate( m_animationsubmodel, values ); }
            continue;
        }
        auto const container { model->GetContainer( m_animationsubmodel ) };
        if( container == nullptr ) { continue; }
        container->WillBeAnimated();
        if( container->Event() == nullptr ) {
            container->EventAssign( simulation::Events.FindEvent( model->name() + '.' + m_animationsubmodel + ":done" ) );
        }
        if( m_animationtype == 1 ) { container->SetRotateAnim( values, m_animationparams[ 3 ] ); }
        else { container->SetTranslateAnim( values, m_animationparams[ 3 ] ); }
    }
}

void
animation_event::run_clips() const {

    for( auto const &target : m_targets ) {
        auto *model { model_target( target ) };
        if( model == nullptr ) { continue; }
        if( m_animationtype == channel_animation ) {
            if( false == model->set_channel( m_animationsubmodel, static_cast<float>( m_animationparams[ 0 ] ) ) ) {
                ErrorLog( "Bad event: \"" + m_name + "\" (type: " + type() + ") can't find channel " + m_animationsubmodel + " in model instance \"" + model->name() + "\"" );
            }
            continue;
        }
        if( m_animationparams[ 0 ] <= 0.0 ) {
            model->stop_clips();
        }
        else if( false == model->play_clip( m_animationsubmodel, static_cast<float>( m_animationparams[ 0 ] ) ) ) {
            ErrorLog( "Bad event: \"" + m_name + "\" (type: " + type() + ") can't find clip " + m_animationsubmodel + " in model instance \"" + model->name() + "\"" );
        }
    }
}

void
animation_event::finish() const {

    for (auto const &container : m_animationcontainers) {
        if (auto const target = container.lock()) {
            target->Finish();
        }
    }
}

// export_as_text() subclass details
void
animation_event::export_as_text_( std::ostream &Output ) const {

    if( ( m_animationtype == clip_animation ) || ( m_animationtype == channel_animation ) ) {
        Output << ( m_animationtype == clip_animation ? "clip " : "channel " ) << m_animationsubmodel << ' ' << m_animationparams[ 0 ] << ' ';
        return;
    }
    // animation type
    std::string animationtypename { "none" };
    if( m_animationtype == 1 ) {
        animationtypename = "rotate";
    }
    else if( m_animationtype == 2 ) {
        animationtypename = "translate";
    }
    else if( m_animationtype == 4 ) {
        animationtypename = m_animationfilename;
    }
    else if( m_animationtype == 8 ) {
        animationtypename = "digital";
    }
    Output << animationtypename << ' ';
    // submodel
    Output << m_animationsubmodel << ' ';
    // animation parameters
    Output
        << m_animationparams[ 0 ] << ' '
        << m_animationparams[ 1 ] << ' '
        << m_animationparams[ 2 ] << ' '
        << m_animationparams[ 3 ] << ' ';
}



// prepares event for use
void
lights_event::init() {
    // zmiana świeteł modelu
    init_model_targets();
}

// event type string
std::string
lights_event::type() const {

    return "lights";
}

// deserialize() subclass details
void
lights_event::deserialize_( cParser &Input, scene::scratch_data &Scratchpad ) {

    Values read;
    std::string token;
    while( true == Input.getTokens()
        && false == (token = Input.peek()).empty()
        && false == is_keyword(token) ) {

        Input >> read.states.emplace_back();
    }
    Load( read );
}

void
lights_event::Load( Values const &Read ) {

    // TBD, TODO: remove light count limit?
    auto const lightcountlimit { 8 };
    m_lights.resize( lightcountlimit );
    int lightidx { 0 };

    for( auto const state : Read.states ) {
        if( lightidx < lightcountlimit ) {
            m_lights[ lightidx++ ] = state;
        }
        else {
            ErrorLog(std::format("Bad event: \"{}\" (type: {}) with more than {} parameters", m_name, type(), lightcountlimit));
        }
    }
    while( lightidx < lightcountlimit ) {
        // HACK: mark unspecified lights with magic value
        m_lights[ lightidx++ ] = std::numeric_limits<float>::quiet_NaN();
    }
}

// run() subclass details
void
lights_event::run_() {

    for( auto const &target : m_targets ) {
        auto *targetmodel { model_target( target ) };
        auto const &name { std::get<std::string>( target ) };
        if( targetmodel == nullptr && false == simulation::kept_models::Expected( name ) ) { continue; }
        // event effect code
        for( auto lightidx = 0; lightidx < iMaxNumLights; ++lightidx ) {
            if( std::isnan( m_lights[ lightidx ] ) ) {
                // processed all supplied values, bail out
                break;
            }
            if( m_lights[ lightidx ] == -1.f ) {
                // -1 zostawia bez zmiany
                continue;
            }
            if( targetmodel != nullptr ) {
                targetmodel->LightSet(
                    lightidx,
                    m_lights[ lightidx ] );
            }
            else {
                // a model the streaming makes later gets it then
                simulation::kept_models::For( name ).Light( static_cast<std::size_t>( lightidx ), m_lights[ lightidx ] );
            }
        }
    }
}

// export_as_text() subclass details
void
lights_event::export_as_text_( std::ostream &Output ) const {

    auto lightidx{ 0 };
    while( lightidx < iMaxNumLights
        && false == std::isnan(m_lights[lightidx]) ) {
        Output << m_lights[ lightidx ] << ' ';
        ++lightidx;
    }
}



// prepares event for use
void
switch_event::init() {
    // przełożenie zwrotnicy albo zmiana stanu obrotnicy
    init_targets( simulation::Paths, "track" );
    // custom target initialization code
    for( auto &target : m_targets ) {
        auto *targettrack = static_cast<TTrack *>( std::get<scene::basic_node *>( target ) );
        if( targettrack == nullptr ) { continue; }
        // dowiązanie toru
        if( targettrack->iAction == 0 ) {
            // jeśli nie jest zwrotnicą ani obrotnicą to będzie się zmieniał stan uszkodzenia
            targettrack->iAction |= 0x100;
        }
        if( m_switchstate == 0
            && m_switchmovedelay >= 0.0 ) {
            // jeśli przełącza do stanu 0 & jeśli jest zdefiniowany dodatkowy ruch iglic
            // przesłanie parametrów
            targettrack->Switch(
                m_switchstate,
                m_switchmoverate,
                m_switchmovedelay );
        }
    }
}

// event type string
std::string
switch_event::type() const {

    return "switch";
}

// deserialize() subclass details
void
switch_event::deserialize_( cParser &Input, scene::scratch_data &Scratchpad ) {

    Values read;
    Input.getTokens();
    // switch state, previously held in param 0
    Input >> read.state;
    Input.getTokens();
    if( false == is_keyword( Input.peek() ) ) {
        // prędkość liniowa ruchu iglic
        // previously held in param 1
        Input >> read.rate.emplace();
        Input.getTokens();
    }
    if( false == is_keyword( Input.peek() ) ) {
        // dodatkowy ruch drugiej iglicy (zamknięcie nastawnicze)
        // previously held in param 2
        Input >> read.delay.emplace();
        Input.getTokens();
    }
    Load( read );
}

void
switch_event::Load( Values const &Read ) {

    m_switchstate = Read.state;
    if( Read.rate ) {
        m_switchmoverate = *Read.rate;
    }
    if( Read.delay ) {
        m_switchmovedelay = *Read.delay;
    }
}

// run() subclass details
void
switch_event::run_() {

    for( auto &target : m_targets ) {
        auto *targettrack { static_cast<TTrack *>( std::get<scene::basic_node *>( target ) ) };
        if( targettrack == nullptr ) { continue; }
        // a switch run through stays as the wheels left it, out of use until checked (physics.derailment new with
        // physics.derailment.runthrough yes)
        if( targettrack->eType == tt_Switch
         && targettrack->throw_refused( m_switchstate ) ) {
            continue;
        }
        // event effect code
        targettrack->Switch(
            m_switchstate,
            m_switchmoverate,
            m_switchmovedelay );
    }
    if( Global.iMultiplayer ) {
        // dajemy znać do serwera o przełożeniu
        multiplayer::WyslijEvent( m_name, "" ); // wysłanie nazwy eventu przełączajacego
    }
    // Ra: bardziej by się przydała nazwa toru, ale nie ma do niej stąd dostępu
}

// export_as_text() subclass details
void
switch_event::export_as_text_( std::ostream &Output ) const {

    Output << m_switchstate << ' ';
    if( m_switchmoverate < 0.f
     || m_switchmovedelay < 0.f ) {
        Output << m_switchmoverate << ' ';
    }
    if( m_switchmovedelay < 0.f ) {
        Output << m_switchmovedelay << ' ';
    }
}



// prepares event for use
void
track_event::init() {
    // ustawienie prędkości na torze
    init_targets( simulation::Paths, "track" );
    // custom target initialization code
    for( auto &target : m_targets ) {
        auto *targettrack = static_cast<TTrack *>( std::get<scene::basic_node *>( target ) );
        if( targettrack == nullptr ) { continue; }
        // flaga zmiany prędkości toru jest istotna dla skanowania
        targettrack->iAction |= 0x200;
    }
}

// event type string
std::string
track_event::type() const {

    return "trackvel";
}

// deserialize() subclass details
void
track_event::deserialize_( cParser &Input, scene::scratch_data &Scratchpad ) {

    Values read;
    Input.getTokens();
    Input >> read.velocity;
    // preload next token
    Input.getTokens();
    Load( read );
}

void
track_event::Load( Values const &Read ) {

    m_velocity = Read.velocity;
}

// run() subclass details
void
track_event::run_() {

    WriteLog( "Type: TrackVel - [" + to_string( m_velocity, 2 ) + "]" );
    for( auto &target : m_targets ) {
        auto *targettrack = static_cast<TTrack *>( std::get<scene::basic_node *>( target ) );
        if( targettrack == nullptr ) { continue; }
        // event effect code
        targettrack->VelocitySet( m_velocity );
        if( DebugModeFlag ) {
            WriteLog( "actual track velocity for " + targettrack->name() + " [" + to_string( targettrack->VelocityGet(), 2 ) + "]" );
        }
    }
}

// export_as_text() subclass details
void
track_event::export_as_text_( std::ostream &Output ) const {

    Output << m_velocity << ' ';
}



// prepares event for use
void
disconnector_event::init() {
    // odłączniki to nie węzły scenerii: szukane po nazwie przy wykonaniu
}

// event type string
std::string
disconnector_event::type() const {

    return "disconnector";
}

// deserialize() subclass details
void
disconnector_event::deserialize_( cParser &Input, scene::scratch_data &Scratchpad ) {
    Values read;
    Input.getTokens();
    Input >> read.state;
    // preload next token
    Input.getTokens();
    Load( read );
}

void
disconnector_event::Load( Values const &Read ) {
    auto const &state { Read.state };
    if( state == "open" ) {
        m_state = 1;
    }
    else if( state == "earthed" ) {
        m_state = 2;
    }
    else {
        m_state = 0;
    }
    if( state != "open" && state != "earthed" && state != "closed" ) {
        ErrorLog( "Bad event: \"" + m_name + "\" (type: disconnector) has state \"" + state + "\", should be closed, open or earthed" );
    }
}

// run() subclass details
void
disconnector_event::run_() {
    WriteLog( std::string( "Type: Disconnector [" ) + catenary::disconnector_state_name( m_state ) + "]" );
    for( auto const &target : m_targets ) {
        if( false == catenary_disconnector_switch( std::get<std::string>( target ), m_state ) ) {
            ErrorLog( "Bad event: \"" + m_name + "\" (type: disconnector) can't find disconnector \"" + std::get<std::string>( target ) + "\"" );
        }
    }
}

// export_as_text() subclass details
void
disconnector_event::export_as_text_( std::ostream &Output ) const {

    Output << catenary::disconnector_state_name( m_state ) << ' ';
}



// prepares event for use
void
buckle_event::init() {

    init_targets( simulation::Paths, "track" );
}

// event type string
std::string
buckle_event::type() const {

    return "trackbuckle";
}

// deserialize() subclass details
void
buckle_event::deserialize_( cParser &Input, scene::scratch_data &Scratchpad ) {

    Values read;
    Input.getTokens();
    Input >> read.amplitude;
    Input.getTokens();
    // the length, the centre and the side, each optional
    if( false == is_keyword( Input.peek() ) ) {
        Input >> read.length.emplace();
        Input.getTokens();
    }
    if( false == is_keyword( Input.peek() ) ) {
        Input >> read.centre.emplace();
        Input.getTokens();
    }
    if( false == is_keyword( Input.peek() ) ) {
        Input >> read.side.emplace();
        Input.getTokens();
    }
    Load( read );
}

void
buckle_event::Load( Values const &Read ) {

    m_buckle.amplitude = std::clamp( Read.amplitude, 0.f, static_cast<float>( 1000.0 * track_buckle::most_amplitude ) );
    if( Read.length ) {
        m_buckle.length = *Read.length;
        if( m_buckle.length > 0.f ) {
            m_buckle.length = std::clamp( m_buckle.length, static_cast<float>( track_buckle::least_length ), static_cast<float>( track_buckle::most_length ) );
        }
    }
    if( Read.centre ) {
        m_buckle.centre = *Read.centre;
    }
    if( Read.side ) {
        if( *Read.side > 0.f ) {
            m_buckle.side = 1;
        }
        else if( *Read.side < 0.f ) {
            m_buckle.side = -1;
        }
        else {
            m_buckle.side = 0;
        }
    }
}

// run() subclass details
void
buckle_event::run_() {

    WriteLog( "Type: TrackBuckle - [" + to_string( m_buckle.amplitude, 0 ) + " mm]" );
    for( auto &target : m_targets ) {
        auto *targettrack = static_cast<TTrack *>( std::get<scene::basic_node *>( target ) );
        if( targettrack == nullptr ) { continue; }
        targettrack->buckle_now( m_buckle, "event " + m_name );
    }
}

// export_as_text() subclass details
void
buckle_event::export_as_text_( std::ostream &Output ) const {

    Output << m_buckle.amplitude << ' ' << m_buckle.length << ' ' << m_buckle.centre << ' ' << m_buckle.side << ' ';
}



// prepares event for use
void
voltage_event::init() {
    // zmiana napięcia w zasilaczu (TractionPowerSource)
    init_targets( simulation::Powergrid, "power source" );
}

// event type string
std::string
voltage_event::type() const {

    return "voltage";
}

// deserialize() subclass details
void
voltage_event::deserialize_( cParser &Input, scene::scratch_data &Scratchpad ) {
    // zmiana napięcia w zasilaczu (TractionPowerSource)
    Values read;
    Input.getTokens();
    Input >> read.voltage;
    // preload next token
    Input.getTokens();
    Load( read );
}

void
voltage_event::Load( Values const &Read ) {

    m_voltage = Read.voltage;
}

// run() subclass details
void
voltage_event::run_() {
    // zmiana napięcia w zasilaczu (TractionPowerSource)
    WriteLog( "Type: Voltage [" + to_string( m_voltage, 2 ) + "]" );
    for( auto &target : m_targets ) {
        auto *targetpowersource = static_cast<TTractionPowerSource *>( std::get<scene::basic_node *>( target ) );
        if( targetpowersource == nullptr ) { continue; }
        // na razie takie chamskie ustawienie napięcia zasilania
        targetpowersource->VoltageSet( m_voltage );
    }
}

// export_as_text() subclass details
void
voltage_event::export_as_text_( std::ostream &Output ) const {

    Output << m_voltage << ' ';
}



// prepares event for use
void
visible_event::init() {
    // ukrycie albo przywrócenie obiektu
    for( auto &target : m_targets ) {
        auto &targetnode{ std::get<scene::basic_node *>( target ) };
        auto const &targetname{ std::get<std::string>( target ) };
        if( simulation::kept_models::Expected( targetname ) ) {
            // a model the streaming makes later is looked up as the event runs
            targetnode = nullptr;
            continue;
        }
        // najpierw model
        targetnode = simulation::Instances.find( targetname );
        if( targetnode == nullptr ) {
            // albo tory?
            targetnode = simulation::Paths.find( targetname );
        }
        if( targetnode == nullptr ) {
            // może druty?
            targetnode = simulation::Traction.find( targetname );
        }
        if( targetnode == nullptr ) {
            m_ignored = true; // deaktywacja
            ErrorLog( "Bad event: \"" + m_name + "\" (type: " + type() + ") can't find item \"" + std::get<std::string>( target ) + "\"" );
        }
    }
}

// event type string
std::string
visible_event::type() const {

    return "visible";
}

// deserialize() subclass details
void
visible_event::deserialize_( cParser &Input, scene::scratch_data &Scratchpad ) {
    // zmiana wyświetlania obiektu
    Values read;
    Input.getTokens();
    Input >> read.visible;
    // preload next token
    Input.getTokens();
    Load( read );
}

void
visible_event::Load( Values const &Read ) {

    m_visible = Read.visible;
}

// run() subclass details
void
visible_event::run_() {

    for( auto const &target : m_targets ) {
        auto const &name { std::get<std::string>( target ) };
        if( simulation::kept_models::Expected( name ) ) {
            // a model the streaming makes later or lets go of
            if( auto *model { simulation::Instances.find( name ) }; model != nullptr ) { model->visible( m_visible ); }
            else { simulation::kept_models::For( name ).visible = m_visible; }
            continue;
        }
        auto *targetnode = std::get<scene::basic_node *>( target );
        if( targetnode == nullptr ) { continue; }
        // event effect code
        targetnode->visible( m_visible );
        targetnode->m_shownbyevent = m_visible;
    }
}

// export_as_text() subclass details
void
visible_event::export_as_text_( std::ostream &Output ) const {

    Output << ( m_visible ? 1 : 0 ) << ' ';
}



// prepares event for use
void
friction_event::init() {
    // nothing to do here
}

// event type string
std::string
friction_event::type() const {

    return "friction";
}

// deserialize() subclass details
void
friction_event::deserialize_( cParser &Input, scene::scratch_data &Scratchpad ) {
    // zmiana przyczepnosci na scenerii
    Values read;
    Input.getTokens();
    Input >> read.friction;
    // preload next token
    Input.getTokens();
    Load( read );
}

void
friction_event::Load( Values const &Read ) {

    m_friction = Read.friction;
}

// run() subclass details
void
friction_event::run_() {
    // zmiana tarcia na scenerii
    WriteLog( "Type: Friction" );
    Global.fFriction = m_friction;
}

// export_as_text() subclass details
void
friction_event::export_as_text_( std::ostream &Output ) const {

    Output << m_friction << ' ';
}

#ifdef WITH_LUA
lua_event::lua_event(lua_State *L, const int ref) {
	lua_state = L;
	lua_func = ref;
}

lua_event::~lua_event() {
	lua::unref(lua_state, lua_func);
}

// prepares event for use
void lua_event::init() {
	// nothing to do here
}

// event type string
std::string lua_event::type() const {
	return "lua";
}

// deserialize() subclass details
void lua_event::deserialize_( cParser &Input, scene::scratch_data &Scratchpad ) {
	// preload next token
	Input.getTokens();
}

// run() subclass details
void lua_event::run_() {
	try {
		if (lua_func != LUA_NOREF)
			lua::dispatch_event(lua_state, lua_func, this, m_activator);
	} catch (...) {
		ErrorLog("lua: Runtime error: " + simulation::Lua.get_error());
	}
}

// export_as_text() subclass details
void lua_event::export_as_text_( std::ostream &Output ) const {
	// nothing to do here
}

bool lua_event::is_instant() const {
	return m_delay == 0.0 && m_delayrandom == 0.0;
}
#endif

// prepares event for use
void
message_event::init() {
    // nothing to do here
}

// event type string
std::string
message_event::type() const {

    return "message";
}

// deserialize() subclass details
void
message_event::deserialize_( cParser &Input, scene::scratch_data &Scratchpad ) {
    // wyświetlenie komunikatu
    Values read;
    std::string token;
    while( true == Input.getTokens()
        && false == (token = Input.peek()).empty()
        && false == is_keyword(token) ) {
        read.words.emplace_back( token );
    }
    Load( read );
}

void
message_event::Load( Values const &Read ) {

    for( auto const &word : Read.words ) {
        m_message += ( m_message.empty() ? "" : " " ) + word;
    }
}

// run() subclass details
void
message_event::run_() {
    // TODO: show it to the player
    WriteLog( "Type: Message - [" + m_message + "], in the log only, as showing it on the screen isn't supported" );
}

// export_as_text() subclass details
void
message_event::export_as_text_( std::ostream &Output ) const {

    Output << '\"' << m_message << '\"' << ' ';
}

//---------------------------------------------------------------------------

basic_event *
make_event( cParser &Input, scene::scratch_data & /*Scratchpad*/ ) {

    // getToken() already lowercases ASCII letters via the parser's toLowerChar(),
    // which deliberately leaves bytes >= 0x80 untouched. The extra ToLower() here
    // ran std::tolower() over every byte, so under a non-"C" global locale it
    // remapped cp1250 uppercase accented letters (e.g. 0xAF -> 0xBF) - producing a
    // registered name that no lookup site (Track::AssignEvents, child-event and
    // launcher resolution) could match, since those normalize with the parser only.
    auto const name = Input.getToken<std::string>();
    auto const type = Input.getToken<std::string>();
    return MakeEvent( type, name );
}

basic_event *
MakeEvent( std::string_view const type, std::string const &name ) {

    basic_event *event { nullptr };

         if( type == "addvalues" )    { event = new updatevalues_event(); }
    else if( type == "updatevalues" ) { event = new updatevalues_event(); }
    else if( type == "copyvalues" )   { event = new copyvalues_event(); }
    else if( type == "getvalues" )    { event = new getvalues_event(); }
    else if( type == "putvalues" )    { event = new putvalues_event(); }
    else if( type == "whois" )        { event = new whois_event(); }
    else if( type == "logvalues" )    { event = new logvalues_event(); }
    else if( type == "multiple" )     { event = new multi_event(); }
    else if( type == "switch" )       { event = new switch_event(); }
    else if( type == "trackvel" )     { event = new track_event(); }
    else if( type == "trackbuckle" )  { event = new buckle_event(); }
    else if( type == "disconnector" ) { event = new disconnector_event(); }
    else if( type == "sound" )        { event = new sound_event(); }
    else if( type == "texture" )      { event = new texture_event(); }
    else if( type == "animation" )    { event = new animation_event(); }
    else if( type == "lights" )       { event = new lights_event(); }
    else if( type == "voltage" )      { event = new voltage_event(); }
    else if( type == "visible" )      { event = new visible_event(); }
    else if( type == "friction" )     { event = new friction_event(); }
    else if( type == "message" )      { event = new message_event(); }

    if( event == nullptr ) {
        ErrorLog( std::format( R"(Bad event: unrecognized type "{}" specified for event "{}".)", type, name ) );
        return event;
    }

    event->m_name = name;
    if( type == "addvalues" ) {
        static_cast<updatevalues_event*>( event )->m_input.flags = basic_event::flags::mode_add;
    }
    return event;
}

//---------------------------------------------------------------------------

event_manager::~event_manager() {

    for( auto *event : m_events ) {
        delete event;
    }
}

// adds specified event launcher to the list of global launchers
void
event_manager::queue( TEventLauncher *Launcher ) {

    m_launcherqueue.emplace_back( Launcher );
}

// inserts in the event query events assigned to event launchers capable of receiving specified radio message sent from specified location
void
event_manager::queue_receivers( radio_message const Message, glm::dvec3 const &Location ) {

    for( auto *launcher : m_radiodrivenlaunchers.sequence() ) {
        if( launcher->key() == static_cast<int>( Message )
         && ( launcher->dRadius < 0
           || glm::length2(launcher->location() - Location) < launcher->dRadius )
         && true == launcher->check_conditions() ) {
            // NOTE: only execution of event1 is supported for radio messages
            // TBD, TODO: consider ability/way to execute event2
            if( launcher->Event1 == nullptr && true == launch_deferred( launcher->asEvent1Name, nullptr ) ) {
                // the event is in a region of the logic not loaded yet, and runs when it loads
                continue;
            }
            simulation::Events.AddToQuery( launcher->Event1, nullptr );
        }
    }
}

// legacy method, updates event queues
void
event_manager::update() {

    auto const owndraws { Global.own_draws() };
    if( owndraws ) {
        ++m_drawframe;
        m_drawruns.clear();
    }
    // process currently queued events
    CheckQuery();
    // test list of global events for possible new additions to the queue
    lazy_random_engine engine;
    auto *const mainengine { thread_lazy_random_engine() };
    for( auto *launcher : m_launcherqueue ) {
        if( owndraws ) {
            // a test run without the assets: the launcher draws from an engine of its own, see m_drawframe
            engine.engine.reset();
            engine.seed[ 0 ] = own_draw_seed( m_drawframe, 4 );
            engine.seed[ 1 ] = own_draw_key( launcher->name() );
            set_thread_lazy_random_engine( &engine );
        }
        if( launcher->Event1 == nullptr ) {
            // nothing to launch, unless the event is in a region of the logic not loaded yet
            update_deferred_launcher( *launcher );
            continue;
        }
		if (launcher->check_conditions() && launcher->Event1) {
			// NOTE: we're presuming global events aren't going to use event2

			if (launcher->check_activation()) {
				WriteLog( "Eventlauncher: " + launcher->name() );
				AddToQuery( launcher->Event1, nullptr );
			}

			if (launcher->check_activation_key()) {
				WriteLog( "Eventlauncher: " + launcher->name() );
				m_relay.post(user_command::queueevent, 0.0, 0.0, GLFW_PRESS, 0, glm::vec3(0.0f), &launcher->Event1->name());
			}
		}
    }
    set_thread_lazy_random_engine( mainengine );
}

void
event_manager::update_deferred_launcher( TEventLauncher &Launcher ) {

    if( false == is_deferred( Launcher.asEvent1Name ) || false == Launcher.check_conditions() ) {
        return;
    }
    if( Launcher.check_activation() ) {
        WriteLog( "Eventlauncher: " + Launcher.name() );
        launch_deferred( Launcher.asEvent1Name, nullptr );
    }
    if( Launcher.check_activation_key() ) {
        WriteLog( "Eventlauncher: " + Launcher.name() );
        // the command keeps the launch when it comes, as the event isn't there (simulation::state_manager::process_commands())
        m_relay.post( user_command::queueevent, 0.0, 0.0, GLFW_PRESS, 0, glm::vec3( 0.0f ), &Launcher.asEvent1Name );
    }
}

// adds provided event to the collection. returns: true on success
// TBD, TODO: return handle instead of pointer
bool
event_manager::insert( basic_event *Event ) {
    // the order of the event: its statement in the file while statements load out of order, after every event before otherwise (D4)
    Event->statementOrder = table_statement_order().value_or( lastOrder + 1 );
    lastOrder = std::max( lastOrder, Event->statementOrder );
    // najpierw sprawdzamy, czy nie ma, a potem dopisujemy
    auto lookup = m_eventmap.find( Event->m_name );
    auto comesfirst { false };
    if( lookup != m_eventmap.end() ) {
        // duplicate of already existing event
        if( keeps_first_only( Event->m_name ) ) {
            // utylizacja duplikatu, nie podlega logowaniu
            return false;
        }

        // NOTE: somewhat convoluted way to deal with 'replacing' events without leaving dangling pointers
        // can be cleaned up if pointers to events were replaced with handles
        if( false == Global.bJoinEvents && false == m_quietstart ) {
            // a region of the logic loading again told it when it loaded first
            ErrorLog( "Bad scenario: duplicate event name \"" + Event->m_name + "\"" );
        }
        comesfirst = repeatedNames.Link( *m_events[ lookup->second ], *Event, Global.bJoinEvents );
    }

    m_events.emplace_back( Event );
    m_eventbirths.resize( m_events.size(), 0 );
    ++m_lastbirth;
    m_eventbirths.back() = m_lastbirth;
    if( comesfirst ) {
        lookup->second = m_events.size() - 1;
    }
    if( lookup == m_eventmap.end() ) {
        // if it's first event with such name, it's potential candidate for the execution queue
        m_eventmap.try_emplace( Event->m_name, m_events.size() - 1 );
        if( Event->Ignored() != true
         && false == m_quietstart
         && contains(Event->m_name, "onstart") ) {
            // event uruchamiany automatycznie po starcie
            AddToQuery( Event, nullptr );
        }
        // the first of a repeated name leads it also while the events after it aren't loaded, as a whole load ignores it. given after
        // the start queue, as a whole load queues it there before the next event of the name comes in
        Event->LeadRepeatedName( repeatedNames.LeadsAlone( *Event, Global.bJoinEvents ) );
    }

    return true;
}

basic_event * event_manager::FindEventById(uint32_t id)
{
	if (id < m_events.size())
		return m_events[id];
	else
		return nullptr;
}

uint32_t event_manager::GetEventId(const basic_event *ev) {
	return GetEventId(ev->m_name);
}

uint32_t event_manager::GetEventId(const std::string &Name)
{
	if (Name.empty())
		return -1;

	auto const lookup = m_eventmap.find(Name);
	return lookup != m_eventmap.end() ? static_cast<int>( lookup->second ) : -1;
}

// legacy method, returns pointer to specified event, or null
basic_event *
event_manager::FindEvent( std::string const &Name )
{
	return FindEventById(GetEventId(Name));
}

// legacy method, inserts specified event in the event query
bool
event_manager::AddToQuery( basic_event *Event, TDynamicObject const *Owner, double delay ) {

    if( m_suspended )          { return false; } // a saved state is being put back, see suspend()
    if( Event->m_passive )     { return false; } // jeśli może być dodany do kolejki (nie używany w skanowaniu)
    if( Event->m_inqueue > 0 ) { // jeśli nie dodany jeszcze do kolejki
        // a call of another train is lost, the event runs once, for whoever queued it first.
        // logged once per stay in the queue, as a standing vehicle repeats its event0 call every frame,
        // and not for the other vehicles of the same train, which repeat its eventall0 call
        if( Owner != Event->m_activator
         && false == Event->m_lostcalllogged
         && false == ( Owner != nullptr && Owner->is_connected( Event->m_activator ) ) ) {
            Event->m_lostcalllogged = true;
            WriteLog( std::format(
                "EVENT ALREADY IN QUEUE, NOT ADDED{}: {}{}",
                Owner ? " by " + Owner->asName : std::string(),
                Event->m_name,
                Event->m_activator ? " (queued by " + Event->m_activator->asName + ")" : std::string() ) );
        }
        return false;
    }

    // kolejka eventów jest posortowana względem (fStartTime)
    Event->m_activator = Owner;
    if( Event->is_instant() ) {
        // eventy AddValues trzeba wykonywać natychmiastowo, inaczej kolejka może zgubić jakieś dodawanie
        if( false == Event->Ignored() ) {
            Event->run();
        }
        // jeśli jest kolejny o takiej samej nazwie, to idzie do kolejki (and if there's no joint event it'll be set to null and processing will end here)
        do {
            Event = Event->m_sibling;
            // NOTE: we could've received a new event from joint event above, so we need to check conditions just in case and discard the bad events
            // TODO: refactor this arrangement, it's hardly optimal
        } while( Event != nullptr
              && ( Event->m_passive
                || Event->m_inqueue > 0 ) );
    }
    if( Event != nullptr
     && false == Event->Ignored() ) {
        // standardowe dodanie do kolejki
        Event->m_activator = Owner; // a joint event reached above still holds the vehicle of its previous run
        Event->m_lostcalllogged = false;
        ++Event->m_inqueue; // zabezpieczenie przed podwójnym dodaniem do kolejki
        WriteLog( "EVENT ADDED TO QUEUE" + ( Owner ? " by " + Owner->asName : "" ) + ": " + Event->m_name );
        Event->m_launchtime = delay + std::abs( Event->m_delay ) + Timer::GetTime(); // czas od uruchomienia scenerii
        if( Event->m_delayrandom > 0.0 ) {
            // doliczenie losowego czasu opóźnienia
            Event->m_launchtime += Event->m_delayrandom * Random();
        }
        if( Owner != nullptr
         && false == std::isnan(Event->m_delaydeparture) ) {
            auto const *timetableowner { (
                Owner->Mechanik != nullptr && Owner->Mechanik->primary() ?
                    Owner->Mechanik :
                    Owner->ctOwner ) };
            if( timetableowner != nullptr ) {
                auto const &timetable { timetableowner->TrainTimetable() };
                auto const &time { simulation::Time.data() };
                Event->m_launchtime +=
                    timetable.seconds_until_departure( time.wHour, time.wMinute + time.wSecond * 0.0167 )
                    + Event->m_delaydeparture;
            }
        }
        // NOTE: sanity check, as departure-based delay math can potentially produce negative overall delay
        Event->m_launchtime = std::max( Event->m_launchtime, 0.0 );
        if( QueryRootEvent != nullptr ) {
            basic_event *target { QueryRootEvent };
            basic_event *previous { nullptr };
            while( Event->m_launchtime >= target->m_launchtime
                && target->m_next != nullptr ) {
                previous = target;
                target = target->m_next;
            }
            // the new event will be either before or after the one we located
            if( Event->m_launchtime >= target->m_launchtime ) {
                assert( target->m_next == nullptr );
                target->m_next = Event;
                // if we have resurrected event land at the end of list, the link from previous run could potentially "add" unwanted events to the queue
                Event->m_next = nullptr;
            }
            else {
                if( previous != nullptr ) {
                    previous->m_next = Event;
                    Event->m_next = target;
                }
                else {
                    // special case, we're inserting our event at the very start
                    Event->m_next = QueryRootEvent;
                    QueryRootEvent = Event;
                }
            }
        }
        else {
            QueryRootEvent = Event;
            QueryRootEvent->m_next = nullptr;
        }
    }

    return true;
}

// takes every event out of the queue
void
event_manager::clear_queue() {

    while( QueryRootEvent != nullptr ) {
        auto *queued { QueryRootEvent };
        QueryRootEvent = queued->m_next;
        queued->m_next = nullptr;
        queued->m_inqueue = 0;
    }
}

// puts the event in the queue to run at the given time, with none of its delays added
bool
event_manager::restore_queued( basic_event *Event, TDynamicObject const *Activator, double const Launchtime ) {

    if( Event == nullptr || Event->m_inqueue > 0 ) { return false; }

    Event->m_activator = Activator;
    Event->m_launchtime = Launchtime;
    Event->m_inqueue = 1;
    // behind the events which run no later than it does, the way AddToQuery() keeps the queue
    auto **link { &QueryRootEvent };
    while( *link != nullptr && ( *link )->m_launchtime <= Launchtime ) {
        link = &( *link )->m_next;
    }
    Event->m_next = *link;
    *link = Event;
    return true;
}

// legacy method, executes queued events
bool
event_manager::CheckQuery() {

    while( QueryRootEvent != nullptr
        && QueryRootEvent->m_launchtime < Timer::GetTime() )
    { // eventy są posortowana wg czasu wykonania
        m_workevent = QueryRootEvent; // wyjęcie eventu z kolejki
        if (QueryRootEvent->m_sibling) // jeśli jest kolejny o takiej samej nazwie
        { // to teraz on będzie następny do wykonania
            QueryRootEvent = QueryRootEvent->m_sibling; // następny będzie ten doczepiony
            QueryRootEvent->m_next = m_workevent->m_next; // pamiętając o następnym z kolejki
            QueryRootEvent->m_launchtime = m_workevent->m_launchtime; // czas musi być ten sam, bo nie jest aktualizowany
            QueryRootEvent->m_activator = m_workevent->m_activator; // pojazd aktywujący
            QueryRootEvent->m_inqueue = 1;
            QueryRootEvent->m_lostcalllogged = false;
            // w sumie można by go dodać normalnie do kolejki, ale trzeba te połączone posortować wg czasu wykonania
        }
        else // a jak nazwa jest unikalna, to kolejka idzie dalej
            QueryRootEvent = QueryRootEvent->m_next; // NULL w skrajnym przypadku
        if( false == m_workevent->Ignored() && false == m_workevent->m_passive ) {
            // w zasadzie te wyłączone są skanowane i nie powinny się nigdy w kolejce znaleźć
            --m_workevent->m_inqueue; // teraz moze być ponownie dodany do kolejki
            if( Global.own_draws() ) {
                // a test run without the assets: the run draws from an engine of its own, see m_drawframe
                lazy_random_engine engine;
                engine.seed[ 0 ] = own_draw_seed( m_drawframe, 3 );
                engine.seed[ 1 ] = own_draw_key( m_workevent->m_name ) + 0x9e3779b9u * m_drawruns[ m_workevent ]++;
                auto *const mainengine { thread_lazy_random_engine() };
                set_thread_lazy_random_engine( &engine );
                m_workevent->run();
                set_thread_lazy_random_engine( mainengine );
            }
            else {
                m_workevent->run();
            }
        } // if (tmpEvent->bEnabled)
    } // while
    return true;
}

// legacy method, initializes events after deserialization from scenario file
void
event_manager::InitEvents() {
    InitEvents( 0 );
}

void
event_manager::InitEvents( std::size_t const First, std::unordered_set<basic_event const *> const &Reloaded ) {
    //łączenie eventów z pozostałymi obiektami
    for( auto index { First }; index < m_events.size(); ++index ) {
        auto *event { m_events[ index ] };
        event->init();
        if( event->m_delay < 0 && false == Reloaded.contains( event ) ) { AddToQuery( event, nullptr ); }
    }
}

// legacy method, initializes event launchers after deserialization from scenario file
bool
event_manager::launch_deferred( std::string const &Name, TDynamicObject const *Owner ) {

    auto const lookup { m_deferred.find( Name ) };
    if( lookup == m_deferred.end() ) {
        return false;
    }
    m_deferredlaunches[ lookup->second ].emplace_back( Name, Owner != nullptr ? Owner->name() : std::string {} );
    return true;
}

void
event_manager::rebind_deferred() {

    for( auto *event : m_events ) {
        if( auto *multi { dynamic_cast<multi_event *>( event ) }; multi != nullptr ) {
            multi->rebind_children();
        }
    }
    auto const rebind = [ this ]( basic_event *&Event, std::string const &Name ) {
        if( Event == nullptr && Name != "none" ) {
            Event = FindEvent( Name );
        } };
    for( auto *launcher : launchers() ) {
        if( launcher->IsGlobal() || launcher->IsRadioActivated() ) {
            rebind( launcher->Event1, launcher->asEvent1Name );
            rebind( launcher->Event2, launcher->asEvent2Name );
        }
    }
}

void
event_manager::release_deferred( std::span<std::uint64_t const> const Regions ) {

    if( auto const released { std::erase_if( m_deferred, [ Regions ]( auto const &Item ) { return std::ranges::find( Regions, Item.second ) != Regions.end(); } ) }; released > 0 ) {
        rebind_deferred();
    }
    for( auto const region : Regions ) {
        auto const lookup { m_deferredlaunches.find( region ) };
        if( lookup == m_deferredlaunches.end() ) {
            continue;
        }
        auto const launches { std::move( lookup->second ) };
        m_deferredlaunches.erase( lookup );
        for( auto const &[ name, owner ] : launches ) {
            if( auto *event { FindEvent( name ) }; event != nullptr ) {
                AddToQuery( event, owner.empty() ? nullptr : simulation::Vehicles.find( owner ) );
            }
        }
    }
}

void
event_manager::defer_region( std::vector<std::string> const &Names, std::uint64_t const Region ) {

    for( auto const &name : Names ) {
        m_deferred.try_emplace( name, Region );
    }
}

std::vector<basic_event *>
event_manager::take_out( std::function<bool( basic_event const * )> const &Taken ) {

    std::vector<basic_event *> out;
    auto constexpr gone { static_cast<std::size_t>( -1 ) };
    std::vector places( m_events.size(), gone );
    event_sequence events;
    std::vector<std::uint64_t> births;
    for( std::size_t index = 0; index < m_events.size(); ++index ) {
        auto *event { m_events[ index ] };
        if( event != nullptr && Taken( event ) ) {
            out.push_back( event );
            continue;
        }
        places[ index ] = events.size();
        events.push_back( event );
        births.push_back( index < m_eventbirths.size() ? m_eventbirths[ index ] : 0 );
    }
    if( out.empty() ) {
        return out;
    }
    m_events = std::move( events );
    m_eventbirths = std::move( births );
    std::unordered_set<basic_event const *> const taken { out.begin(), out.end() };
    // the events of a name left stay in their order
    repeated_names<basic_event>::Relink( m_events, taken );
    // a name leads to the first event of the name, the later ones are appended to it (insert())
    std::unordered_set<std::string, transparent_string_hash, std::equal_to<>> orphaned;
    for( auto entry { m_eventmap.begin() }; entry != m_eventmap.end(); ) {
        if( auto const place { places[ entry->second ] }; place != gone ) {
            entry->second = place;
            ++entry;
        }
        else {
            orphaned.insert( entry->first );
            entry = m_eventmap.erase( entry );
        }
    }
    // one pass over the events left for all the names: the first of each in the order of the statements takes it, and doesn't lead
    for( std::size_t index = 0; false == orphaned.empty() && index < m_events.size(); ++index ) {
        auto const *event { m_events[ index ] };
        if( event == nullptr || false == orphaned.contains( event->m_name ) ) {
            continue;
        }
        if( auto const [ entry, added ] { m_eventmap.try_emplace( event->m_name, index ) };
            false == added && event->StatementOrder() < m_events[ entry->second ]->StatementOrder() ) {
            entry->second = index;
        }
    }
    std::erase_if( m_drawruns, [ &taken ]( auto const &Item ) { return taken.contains( Item.first ); } );
    auto const unbind = [ &taken ]( basic_event *&Event ) {
        if( taken.contains( Event ) ) {
            Event = nullptr;
        } };
    for( auto *launcher : launchers() ) {
        if( launcher != nullptr ) {
            unbind( launcher->Event1 );
            unbind( launcher->Event2 );
        }
    }
    return out;
}

std::vector<TEventLauncher *>
event_manager::take_out_launchers( std::function<bool( TEventLauncher const * )> const &Taken ) {

    auto out { m_inputdrivenlaunchers.take_out( Taken ) };
    auto radio { m_radiodrivenlaunchers.take_out( Taken ) };
    out.insert( out.end(), radio.begin(), radio.end() );
    std::unordered_set<TEventLauncher const *> const taken { out.begin(), out.end() };
    std::erase_if( m_launcherqueue, [ &taken ]( TEventLauncher const *Launcher ) { return taken.contains( Launcher ); } );
    return out;
}

std::vector<std::uint64_t>
event_manager::births_of( std::span<basic_event * const> Events ) const {

    return table_births::of( m_events, m_eventbirths, Events );
}

std::vector<std::uint64_t>
event_manager::births_of( std::span<TEventLauncher * const> Launchers ) const {

    // each launcher is in one of the two tables, the other one gives it none
    auto births { m_inputdrivenlaunchers.births_of( Launchers ) };
    auto const radio { m_radiodrivenlaunchers.births_of( Launchers ) };
    for( std::size_t index = 0; index < births.size(); ++index ) {
        births[ index ] = std::max( births[ index ], radio[ index ] );
    }
    return births;
}

void
event_manager::settle( std::span<basic_event * const> Events, std::span<std::uint64_t const> Births ) {

    auto const order { table_births::settle( m_events, m_eventbirths, m_lastbirth, Events, Births ) };
    if( order.empty() ) {
        return;
    }
    table_births::reorder( m_events, order );
    table_births::reorder( m_eventbirths, order );
    auto const moved { table_births::moves( order ) };
    for( auto &[ name, place ] : m_eventmap ) {
        place = moved[ place ];
    }
}

std::vector<std::size_t>
event_manager::launcher_places() const {

    std::vector<std::size_t> places;
    auto const &input { m_inputdrivenlaunchers.sequence() };
    for( std::size_t index = 0; index < input.size(); ++index ) {
        places.push_back( static_cast<std::size_t>( m_inputdrivenlaunchers.birth( index ) ) - 1 );
    }
    auto const first { static_cast<std::size_t>( m_inputdrivenlaunchers.last_birth() ) };
    auto const &radio { m_radiodrivenlaunchers.sequence() };
    for( std::size_t index = 0; index < radio.size(); ++index ) {
        places.push_back( first + static_cast<std::size_t>( m_radiodrivenlaunchers.birth( index ) ) - 1 );
    }
    return places;
}

void
event_manager::settle( std::span<TEventLauncher * const> Launchers, std::span<std::uint64_t const> Births ) {

    m_inputdrivenlaunchers.settle( Launchers, Births );
    m_radiodrivenlaunchers.settle( Launchers, Births );
}

void
event_manager::InitLaunchers() {

    InitLaunchers( { 0, 0 } );
}

namespace {

// finds the memory cell the conditions of the launcher go by
void bind_memory_cell( TEventLauncher &launcher ) {

    if( launcher.iCheckMask == 0 ) { return; }

    if( launcher.asMemCellName != "none" ) {
        // jeśli jest powiązana komórka pamięci
        launcher.MemCell = simulation::Memory.find( launcher.asMemCellName );
        if( launcher.MemCell == nullptr ) {
            ErrorLog( "Bad scenario: event launcher \"" + launcher.name() + "\" can't find memcell \"" + launcher.asMemCellName + "\"" );
        }
    }
    else {
        launcher.MemCell = nullptr;
    }
}

// finds the event of the given name of the launcher, one of its two
void bind_launcher_event( event_manager const &events, TEventLauncher const &launcher, std::string const &eventname, basic_event *&event ) {

    if( eventname == "none" ) { return; }

    event = simulation::Events.FindEvent( eventname );
    if( event == nullptr && false == events.is_deferred( eventname ) ) {
        ErrorLog( "Bad scenario: event launcher \"" + launcher.name() + "\" can't find event \"" + eventname + "\"" );
    }
}

} // namespace

void
event_manager::InitLaunchers( std::pair<std::size_t, std::size_t> const First ) {

    std::vector<std::pair<basic_table<TEventLauncher> *, std::size_t>> launchertables {
        { &m_inputdrivenlaunchers, First.first },
        { &m_radiodrivenlaunchers, First.second }
    };

    for( auto const &[ launchertable, first ] : launchertables ) {
        auto const &launchers { launchertable->sequence() };
        for( auto index { first }; index < launchers.size(); ++index ) {
            auto *launcher { launchers[ index ] };

            bind_memory_cell( *launcher );
            // an event in a region of the logic not loaded yet is bound when the region loads (release_deferred())
            bind_launcher_event( *this, *launcher, launcher->asEvent1Name, launcher->Event1 );
            bind_launcher_event( *this, *launcher, launcher->asEvent2Name, launcher->Event2 );
        }
    }
}

// sends basic content of the class in legacy (text) format to provided stream
void
event_manager::export_as_text( std::ostream &Output ) const {

    Output << "// events\n";
    for( auto const *event : m_events ) {
        if( event->group() == null_handle && event->m_exportable ) {
            event->export_as_text( Output );
        }
    }
    Output << "// event launchers, basic\n";
    for( auto const *launcher : m_inputdrivenlaunchers.sequence() ) {
        if( launcher->group() == null_handle ) {
            launcher->export_as_text( Output );
        }
    }
    Output << "// event launchers, radio driven\n";
    for( auto const *launcher : m_radiodrivenlaunchers.sequence() ) {
        if( launcher->group() == null_handle ) {
            launcher->export_as_text( Output );
        }
    }
}
