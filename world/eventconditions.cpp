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
#include "utilities/parser.h"

#include <format>
#include <span>
#include <vector>

bool
basic_event::is_keyword( std::string_view Token ) {
    // TODO: convert to array lookup if keyword list gets longer
    return Token == "endevent"
        || Token == "randomdelay"
        || Token == "departuredelay";
}

namespace {

using test_kind = basic_event::ConditionTest::Kind;

// the text and the two values of a memcompare, each "*" where it isn't compared
void
readMemCompare( basic_event::ConditionTest &test, cParser &input ) {
    input.getTokens( 1, false ); // case sensitive
    if( input.peek() != "*" ) //"*" - nie brac command pod uwage
    { // zapamiętanie łańcucha do porównania
        input >> test.text.emplace();
    }
    input.getTokens();
    if( input.peek() != "*" ) //"*" - nie brac val1 pod uwage
    {
        input >> test.value1.emplace();
    }
    input.getTokens();
    if( input.peek() != "*" ) //"*" - nie brac val2 pod uwage
    {
        input >> test.value2.emplace();
    }
}

// the same of a memcompareex, each with its operator, after the way the three are put together
void
readMemCompareEx( basic_event::ConditionTest &test, cParser &input ) {
    test.pass = input.getToken<std::string>();
    input.getTokens();
    if( input.peek() != "*" ) //"*" - nie brac pod uwage
    { // two tokens, operator followed by comparison value
        input >> test.textOperator;
        input.getTokens( 1, false ); // case sensitive
        input >> test.text.emplace();
    }
    input.getTokens();
    if( input.peek() != "*" ) //"*" - nie brac pod uwage
    { // two tokens, operator followed by comparison value
        input >> test.value1Operator;
        input.getTokens();
        input >> test.value1.emplace();
    }
    input.getTokens();
    if( input.peek() != "*" ) //"*" - nie brac pod uwage
    { // two tokens, operator followed by comparison value
        input >> test.value2Operator;
        input.getTokens();
        input >> test.value2.emplace();
    }
}

} // namespace

std::vector<basic_event::ConditionTest>
basic_event::event_conditions::Read( cParser &Input ) {
    // przetwarzanie warunków, wspólne dla Multiple i UpdateValues

    std::vector<ConditionTest> tests;
    std::string token;
    while( true == Input.getTokens()
        && false == (token = Input.peek()).empty()
        && false == basic_event::is_keyword(token) ) {

        auto &test { tests.emplace_back() };
        if( token == "trackoccupied" ) {
            test.kind = test_kind::trackOccupied;
        }
        else if( token == "trackfree" ) {
            test.kind = test_kind::trackFree;
        }
        else if( token == "propability" || token == "probability") { //remove propability in few years after changing old scenery scripts 01.2021
            test.kind = test_kind::probability;
            Input.getTokens();
            Input >> test.probability;
        }
        else if( token == "memcompare" ) {
            test.kind = test_kind::memCompare;
            readMemCompare( test, Input );
        }
        else if( token == "memcompareex" ) {
            test.kind = test_kind::memCompareEx;
            readMemCompareEx( test, Input );
        }
        else {
            test.word = token;
        }
    }
    return tests;
}

void
basic_event::event_conditions::Load( std::span<ConditionTest const> const Tests, std::string_view const Eventname ) {

    for( auto const &test : Tests ) {
        switch( test.kind ) {
            case test_kind::trackOccupied: {
                flags |= flags::track_busy;
                break;
            }
            case test_kind::trackFree: {
                flags |= flags::track_free;
                break;
            }
            case test_kind::probability: {
                flags |= flags::probability;
                chance = test.probability;
                break;
            }
            case test_kind::memCompare:
            case test_kind::memCompareEx: {
                loadMemCompare( test );
                break;
            }
            default: {
                // e.g. a name written after trackfree: the track test takes the targets of the event, never a name of its own
                ErrorLog( std::format( R"(Bad event: "{}" has an unknown word "{}" in its condition, it's skipped)", Eventname, test.word ) );
                break;
            }
        }
    }
}

// the values a memcompare or a memcompareex compares, with the operators and the pass of a memcompareex
void
basic_event::event_conditions::loadMemCompare( ConditionTest const &Test ) {

    auto const extended { Test.kind == test_kind::memCompareEx };
    if( extended ) {
        memcompare_pass = comparison_pass_from_string( Test.pass );
    }
    if( Test.text ) {
        if( extended ) {
            memcompare_text_operator = comparison_operator_from_string( Test.textOperator );
        }
        memcompare_text = *Test.text;
        flags |= flags::text;
    }
    if( Test.value1 ) {
        if( extended ) {
            memcompare_value1_operator = comparison_operator_from_string( Test.value1Operator );
        }
        memcompare_value1 = *Test.value1;
        flags |= flags::value1;
    }
    if( Test.value2 ) {
        if( extended ) {
            memcompare_value2_operator = comparison_operator_from_string( Test.value2Operator );
        }
        memcompare_value2 = *Test.value2;
        flags |= flags::value2;
    }
}

void
basic_event::event_conditions::deserialize( cParser &Input, std::string_view const Eventname ) {

    Load( Read( Input ), Eventname );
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
                << chance << ' ';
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
