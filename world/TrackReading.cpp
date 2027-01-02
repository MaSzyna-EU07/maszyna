/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "world/TrackReading.h"

#include "utilities/parser.h"
#include "utilities/utilities.h"

namespace track_reading {

namespace {

// the value of an attribute, read as the loop of TTrack::Load() read it
void readValues( cParser &Input, Attribute &Output ) {

    auto const &keyword { Output.keyword };
    if( keyword == "event0" || keyword == "event1" || keyword == "event2" || keyword == "eventall0" || keyword == "eventall1" || keyword == "eventall2"
     || keyword == "isolated" || keyword == "fouling1" || keyword == "fouling2" ) {
        Input.getTokens();
        Input >> Output.word;
    }
    else if( keyword == "velocity" || keyword == "angle1" || keyword == "angle2" ) {
        Input.getTokens();
        Input >> Output.number;
    }
    else if( keyword == "velocitystraight" ) {
        Output.single = Input.getToken<float>();
    }
    else if( keyword == "overhead" || keyword == "vradius" ) {
        Input.getTokens();
        Input >> Output.single;
    }
    else if( keyword == "trackbed" || keyword == "railprofile" || keyword == "friction" ) {
        Output.word = Input.getToken<std::string>();
    }
    else if( keyword == "blades" ) {
        Output.number = Input.getToken<double>();
        Output.number2 = Input.getToken<double>();
    }
    else if( keyword == "timbermodel" ) {
        Output.word = Input.getToken<std::string>( false );
        Output.skin = Input.getToken<std::string>( false );
    }
    else if( keyword == "blendrails" || keyword == "blendballast" || keyword == "blend" ) {
        Output.whole = Input.getToken<int>();
        Output.number2 = Input.getToken<double>();
    }
    else if( keyword == "uneven" || keyword == "buckle" || keyword == "cwr" || keyword == "bufferstop1" || keyword == "bufferstop2" || keyword == "sunken" ) {
        // the semicolons stay in the word
        Output.word = Input.getToken<std::string>( false, "\n\r\t " );
    }
    else if( keyword == "sleepermodel" ) {
        Input.getTokens( 1, false );
        Input >> Output.sleeper[ 0 ];
        Output.word = Input.getToken<std::string>( false );
        Output.skin = Input.getToken<std::string>( false );
        Input.getTokens( 3, false );
        Input >> Output.sleeper[ 1 ] >> Output.sleeper[ 2 ] >> Output.sleeper[ 3 ];
        Input.getTokens( 1, false );
        Input >> Output.sleeper[ 4 ];
    }
    else if( keyword == "pieces1" || keyword == "pieces2" ) {
        auto const count { Input.getToken<int>() };
        for( int piece = 0; piece < count; ++piece ) {
            ReadPath( Input, Output.pieces.emplace_back() );
        }
    }
    // frogs, movablenose and the unknown words take no value
}

} // namespace

std::size_t PathCount( std::string_view const Kind ) {

    return ( Kind == "switch" || Kind == "cross" || Kind == "tributary" ) ? 2 : 1;
}

void ReadPath( cParser &Input, Path &Output ) {

    Output.start = LoadPoint( Input );
    Input.getTokens();
    Input >> Output.roll1;
    Output.control1 = LoadPoint( Input );
    Output.control2 = LoadPoint( Input );
    Output.end = LoadPoint( Input );
    Input.getTokens( 2 );
    Input
        >> Output.roll2
        >> Output.radius;
}

bool Read( cParser &Input, Statement &Output ) {

    Input.getTokens();
    Input >> Output.kind;
    Output.file = Input.Name();
    Output.line = static_cast<int>( Input.Line() );
    Input.getTokens( 4 );
    Input
        >> Output.length
        >> Output.width
        >> Output.friction
        >> Output.soundDistance;
    Input.getTokens( 2 );
    Input
        >> Output.quality
        >> Output.damage;
    Input.getTokens();
    Input >> Output.environment;
    std::string token;
    Input.getTokens();
    Input >> token;
    Output.visible = token.compare( "vis" ) == 0;
    if( Output.visible ) {
        Input.getTokens();
        Input >> Output.material1;
        Input.getTokens();
        Input >> Output.textureLength;
        Input.getTokens();
        Input >> Output.material2;
        Input.getTokens( 3 );
        Input
            >> Output.textureHeight
            >> Output.textureWidth
            >> Output.textureSlope;
    }
    for( std::size_t path = 0; path < PathCount( Output.kind ); ++path ) {
        ReadPath( Input, Output.paths.emplace_back() );
    }
    // the attributes up to endtrack; a statement cut short ends with its words, where the loop of the loader would go on reading
    while( Input.getTokens() ) {
        Input >> token;
        if( token == "endtrack" ) {
            return true;
        }
        auto &attribute { Output.attributes.emplace_back() };
        attribute.keyword = token;
        readValues( Input, attribute );
    }
    return false;
}

} // namespace track_reading
