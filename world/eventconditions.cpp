/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the text of the event conditions: read from the scenery and written back by the editor. kept apart from
// Event.cpp so the unit tests can check that what is written reads back the same

#include "stdafx.h"
#include "world/Event.h"
#include "utilities/Logs.h"

#include <format>

bool
basic_event::is_keyword( std::string const &Token ) {
    // TODO: convert to array lookup if keyword list gets longer
    return Token == "endevent"
        || Token == "randomdelay"
        || Token == "departuredelay";
}

namespace {

// the text and the two values of a memcompare, each "*" where it isn't compared.
// a template, because the type of the conditions is a protected one of basic_event
template <class Conditions_>
void
readMemCompare( Conditions_ &conditions, cParser &input ) {
    input.getTokens( 1, false ); // case sensitive
    if( input.peek() != "*" ) //"*" - nie brac command pod uwage
    { // zapamiętanie łańcucha do porównania
        input >> conditions.memcompare_text;
        conditions.flags |= basic_event::flags::text;
    }
    input.getTokens();
    if( input.peek() != "*" ) //"*" - nie brac val1 pod uwage
    {
        input >> conditions.memcompare_value1;
        conditions.flags |= basic_event::flags::value1;
    }
    input.getTokens();
    if( input.peek() != "*" ) //"*" - nie brac val2 pod uwage
    {
        input >> conditions.memcompare_value2;
        conditions.flags |= basic_event::flags::value2;
    }
}

// the same of a memcompareex, each with its operator, after the way the three are put together
template <class Conditions_>
void
readMemCompareEx( Conditions_ &conditions, cParser &input ) {
    conditions.memcompare_pass = comparison_pass_from_string( input.getToken<std::string>() );
    input.getTokens();
    if( input.peek() != "*" ) //"*" - nie brac pod uwage
    { // two tokens, operator followed by comparison value
        std::string operatorstring;
        input >> operatorstring;
        conditions.memcompare_text_operator = comparison_operator_from_string( operatorstring );
        input.getTokens( 1, false ); // case sensitive
        input >> conditions.memcompare_text;
        conditions.flags |= basic_event::flags::text;
    }
    input.getTokens();
    if( input.peek() != "*" ) //"*" - nie brac pod uwage
    { // two tokens, operator followed by comparison value
        std::string operatorstring;
        input >> operatorstring;
        conditions.memcompare_value1_operator = comparison_operator_from_string( operatorstring );
        input.getTokens();
        input >> conditions.memcompare_value1;
        conditions.flags |= basic_event::flags::value1;
    }
    input.getTokens();
    if( input.peek() != "*" ) //"*" - nie brac pod uwage
    { // two tokens, operator followed by comparison value
        std::string operatorstring;
        input >> operatorstring;
        conditions.memcompare_value2_operator = comparison_operator_from_string( operatorstring );
        input.getTokens();
        input >> conditions.memcompare_value2;
        conditions.flags |= basic_event::flags::value2;
    }
}

} // namespace

void
basic_event::event_conditions::deserialize( cParser &Input, std::string_view const Eventname ) {
    // przetwarzanie warunków, wspólne dla Multiple i UpdateValues

    std::string token;
    while( true == Input.getTokens()
        && false == (token = Input.peek()).empty()
        && false == basic_event::is_keyword(token) ) {

        if( token == "trackoccupied" ) {
            flags |= flags::track_busy;
        }
        else if( token == "trackfree" ) {
            flags |= flags::track_free;
        }
        else if( token == "propability" || token == "probability") { //remove propability in few years after changing old scenery scripts 01.2021
            flags |= flags::probability;
            Input.getTokens();
            Input >> probability;
        }
        else if( token == "memcompare" ) {
            readMemCompare( *this, Input );
        }
        else if( token == "memcompareex" ) {
            readMemCompareEx( *this, Input );
        }
        else {
            // e.g. a name written after trackfree: the track test takes the targets of the event, never a name of its own
            ErrorLog( std::format( R"(Bad event: "{}" has an unknown word "{}" in its condition, it's skipped)", Eventname, token ) );
        }
    }
}

// sends basic content of the class in legacy (text) format to provided stream
void
basic_event::event_conditions::export_as_text( std::ostream &Output ) const {

    if( flags != 0 ) {
        Output << "condition ";
        if( ( flags & flags::track_busy ) != 0 ) {
            Output << "trackoccupied ";
        }
        if( ( flags & flags::track_free ) != 0 ) {
            Output << "trackfree ";
        }
        if( ( flags & flags::probability ) != 0 ) {
            Output
                << "probability "
                << probability << ' ';
        }
        if( ( flags & ( flags::text | flags::value1 | flags::value2 ) ) != 0 ) {
            // NOTE: export doesn't preserve original memcompare condition, these are all upgraded to memcompareex format for simplicity
            // memcompareex <pass> then for the text and both values either * or the operator followed by the compared value,
            // the order deserialize() reads them in. a legacy memcompare is the same as memcompareex all with all operators ==
            Output
                << "memcompareex "
                << to_string( memcompare_pass ) << ' '
                << ( ( flags & flags::text )   == 0 ? "*" : to_string( memcompare_text_operator )   + ' ' + memcompare_text ) << ' '
                << ( ( flags & flags::value1 ) == 0 ? "*" : std::format( "{} {:f}", to_string( memcompare_value1_operator ), memcompare_value1 ) ) << ' '
                << ( ( flags & flags::value2 ) == 0 ? "*" : std::format( "{} {:f}", to_string( memcompare_value2_operator ), memcompare_value2 ) ) << ' ';
        }
    }
}
