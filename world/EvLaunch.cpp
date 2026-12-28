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
#include "world/EvLaunch.h"
#include "scene/exactplaces.h"
#include "world/launcherwords.h"
#include <format>

#include "utilities/globalsession.h"
#include "utilities/Logs.h"
#include "world/Event.h"
#include "world/MemCell.h"
#include "utilities/Timer.h"
#include "utilities/parser.h"
#include "Console/Console.h"
#include "simulation/scenarioshift.h"
#include "simulation/simulationtime.h"

//---------------------------------------------------------------------------

// encodes expected key in a short, where low byte represents the actual key,
// and the high byte holds modifiers: 0x1 = shift, 0x2 = ctrl, 0x4 = alt
int vk_to_glfw_key( int const Keycode ) {
	char modifier = 0;
	char key = 0;

	if (Keycode < 'A') {
		key = static_cast<char>(Keycode);
	} else if (Keycode <= 'Z') {
		key = static_cast<char>(Keycode);
		modifier = GLFW_MOD_SHIFT;
	} else if (Keycode < 'a') {
		key = static_cast<char>(Keycode);
	} else if (Keycode <= 'z') {
		key = static_cast<char>(Keycode - 32);
	} else {
		ErrorLog(std::format("unknown key: {}", Keycode));
	}

	return (int)modifier << 8 | key;
}

namespace {

// the key the launcher is activated with, or the radio message (below 0), as its definition names it
int activation_key( std::string const &Token ) {

    if( Token.size() == 1 ) {
        // single char, assigned activation key
        return vk_to_glfw_key( Token[ 0 ] );
    }
    // this launcher may be activated by radio message
    std::map<std::string, int, std::less<>> const messages {
        { "radio_call1", static_cast<int>( radio_message::call1 ) },
        { "radio_call3", static_cast<int>( radio_message::call3 ) }
    };
    auto const lookup = messages.find( Token );
    return lookup != messages.end() ? lookup->second :
                                      // a jak więcej, to jakby numer klawisza jest
                                      vk_to_glfw_key( stol_def( Token, 0 ) );
}

// the key as activation_key() reads it back. the scenery is read in lower case, so a letter stands for the key without shift and all
// but letters and digits go as numbers, of two digits at least: a lone one is the key of the digit
std::string activation_key_token( int const Key ) {

    if( Key == 0 ) { return "none"; }
    if( Key == static_cast<int>( radio_message::call1 ) ) { return "radio_call1"; }
    if( Key == static_cast<int>( radio_message::call3 ) ) { return "radio_call3"; }
    if( Key < 0 ) { return std::to_string( Key ); }

    auto const key { Key & 0xff };
    if( key >= '0' && key <= '9' ) {
        return std::string( 1, static_cast<char>( key ) );
    }
    if( key >= 'A' && key <= 'Z' && ( ( Key >> 8 ) & GLFW_MOD_SHIFT ) == 0 ) {
        return std::string( 1, static_cast<char>( key + 32 ) );
    }
    return std::format( "{:02}", key );
}

// the hour of the launcher as set_activation_time() reads it back
std::string activation_time_token( int Hour, int Minute ) {

    // NOTE: activation hour might be affected by user-requested time offset
    if( auto const timeoffset{ scenario_shift::Minutes( Global.ScenarioTimeOffset ) }; timeoffset != 0 ) {
        auto const adjustedtime{ clamp_circular( Hour * 60 + Minute - timeoffset, 24 * 60 ) };
        Hour = adjustedtime / 60 % 24;
        Minute = adjustedtime % 60;
    }
    if( Hour == 0 && Minute == 0 ) {
        // 0 means no hour at all; the fraction makes it one and is dropped
        return "0.5";
    }
    return std::format( "{:02}{:02}", Hour, Minute );
}

} // namespace

bool TEventLauncher::Load(cParser *parser)
{ // wczytanie wyzwalacza zdarzeń
    Load( launcher_words::Read( *parser ) );
    return true;
}

void TEventLauncher::Load( launcher_words::Definition const &definition )
{
    dRadius = definition.radius; // promień działania
    if (dRadius > 0.0)
        dRadius *= dRadius; // do kwadratu, pod warunkiem, że nie jest ujemne
    if (definition.key != "none") { // klawisz sterujący
        iKey = activation_key( definition.key );
    }
    DeltaTime = definition.time;
    asEvent1Name = definition.event1; // pierwszy event
    asEvent2Name = definition.event2; // drugi event, none where there isn't one
    if (definition.condition)
    { // obsługa wyzwalania warunkowego
        load_condition( definition );
    }
    if (definition.trainTriggered)
    {
        train_triggered = true;
    }

    set_activation_time();
}

// the memory cell, the text and the values the launcher checks before it's set off
void TEventLauncher::load_condition( launcher_words::Definition const &Definition ) {

    asMemCellName = Definition.cell;
    szText = Definition.text;
    if (szText != "*") //*=nie brać command pod uwagę
        iCheckMask |= basic_event::flags::text;
    fVal1 = load_condition_value( Definition.value1, basic_event::flags::value1 );
    fVal2 = load_condition_value( Definition.value2, basic_event::flags::value2 );
}

// a value of the condition, marked by its flag as one to check
double TEventLauncher::load_condition_value( std::string const &Word, int const Flag ) {

    if (Word == "*") //*=nie brać wartości pod uwagę
        return 0;
    iCheckMask |= Flag;
    return atof(Word.c_str());
}

// makes the interval or the hour of the time read from the definition
void TEventLauncher::set_activation_time() {

    if( DeltaTime < 0 )
        DeltaTime = -DeltaTime; // dla ujemnego zmieniamy na dodatni
    else if( DeltaTime > 0 ) { // wartość dodatnia oznacza wyzwalanie o określonej godzinie
        iMinute = int( DeltaTime ) % 100; // minuty są najmłodszymi cyframi dziesietnymi
        iHour = int( DeltaTime - iMinute ) / 100; // godzina to setki
        DeltaTime = 0; // bez powtórzeń
        // potentially shift the provided time by requested offset
        if( auto const timeoffset{ scenario_shift::Minutes( Global.ScenarioTimeOffset ) }; timeoffset != 0 ) {
            auto const adjustedtime{ clamp_circular( iHour * 60 + iMinute + timeoffset, 24 * 60 ) };
            iHour = adjustedtime / 60 % 24;
            iMinute = adjustedtime % 60;
        }

        WriteLog(
            std::format( "EventLauncher at {}:{:02} ({}{})", iHour, iMinute, asEvent1Name,
                asEvent2Name != "none" ? " / " + asEvent2Name : std::string {} ) ); // wyświetlenie czasu
    }
}

bool TEventLauncher::check_activation_key() const {
	if (iKey <= 0)
		return false;

	char key = iKey & 0xff;

	bool result = Console::Pressed(key);

	auto const modifier = iKey >> 8;
	if (modifier & GLFW_MOD_SHIFT)
		result &= Global.shiftState;
	if (modifier & GLFW_MOD_CONTROL)
		result &= Global.ctrlState;

	return result;
}

bool TEventLauncher::check_activation() {

    auto bCond { false };

	if (DeltaTime == 10000.0) {
		if (UpdatedTime == 0.0)
			bCond = true;
		UpdatedTime = 1.0;
	}
	else if( DeltaTime > 0 ) {
        if( UpdatedTime > DeltaTime ) {
            UpdatedTime = 0; // naliczanie od nowa
            bCond = true;
        }
        else {
            // aktualizacja naliczania czasu
            UpdatedTime += Timer::GetDeltaTime();
        }
    }
    else {
        // jeśli nie cykliczny, to sprawdzić czas
        if( simulation::Time.data().wHour == iHour ) {
            // zgodność czasu uruchomienia
            if (simulation::Time.data().wMinute == iMinute && UpdatedTime < 10) {
                UpdatedTime = 20; // czas do kolejnego wyzwolenia?
                bCond = true;
            }
        }
        else {
            UpdatedTime = 1;
        }
    }

    return bCond;
}

bool TEventLauncher::check_conditions() const {

    auto bCond { true };

    if( iCheckMask != 0
     && MemCell != nullptr ) {
        // sprawdzanie warunku na komórce pamięci
        bCond = MemCell->Compare( szText, fVal1, fVal2, iCheckMask );
    }

    return bCond; // sprawdzanie dRadius w Ground.cpp
}

// sprawdzenie, czy jest globalnym wyzwalaczem czasu
bool TEventLauncher::IsGlobal() const {

    return DeltaTime == 0 && iHour >= 0 && iMinute >= 0 && dRadius < 0.0; // bez ograniczenia zasięgu
}

bool TEventLauncher::IsRadioActivated() const {

    return iKey < 0;
}

// radius() subclass details, calculates node's bounding radius
float
TEventLauncher::radius_() const {

    return static_cast<float>(std::sqrt( dRadius ));
}

// serialize() subclass details, sends content of the subclass to provided stream
void
TEventLauncher::serialize_( std::ostream &Output ) const {

    // TODO: implement
}
// deserialize() subclass details, restores content of the subclass from provided stream
void
TEventLauncher::deserialize_( std::istream &Input ) {

    // TODO: implement
}

// export() subclass details, sends basic content of the class in legacy (text) format to provided stream
void
TEventLauncher::export_as_text_( std::ostream &Output ) const {
    // header
    Output << "eventlauncher ";
    // location
    {
        scene::exact_places const exact { Output };
        Output << location().x << ' ' << location().y << ' ' << location().z << ' ';
    }
    // activation radius
    Output
        << ( dRadius > 0 ? std::sqrt( dRadius ) : dRadius ) << ' ';
    // activation key
    Output << activation_key_token( iKey ) << ' ';
    // activation interval or hour
	if( DeltaTime != 0.0 ) {
        // cyclical launcher
        Output << -DeltaTime << ' ';
    }
    else {
        // single activation at specified time
        if( iHour < 0
         && iMinute < 0 ) {
            Output << DeltaTime << ' ';
        }
        else {
            Output << activation_time_token( iHour, iMinute ) << ' ';
        }
    }
    // associated event(s)
    Output << ( asEvent1Name.empty() ? "none" : asEvent1Name ) << ' ';
    Output << ( asEvent2Name.empty() ? "none" : asEvent2Name ) << ' ';
    if( false == asMemCellName.empty() ) {
        // conditional event
        Output
            << "condition "
            << asMemCellName << ' '
            << szText << ' '
            << ( ( iCheckMask & basic_event::flags::value1 ) != 0 ? std::to_string( fVal1 ) : "*" ) << ' '
            << ( ( iCheckMask & basic_event::flags::value2 ) != 0 ? std::to_string( fVal2 ) : "*" ) << ' ';
    }
    if( train_triggered ) {
        Output << "traintriggered ";
    }
    // footer
    Output
        << "end"
        << "\n";
}

//---------------------------------------------------------------------------
