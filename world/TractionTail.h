/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// Dopiski wpisu "node ... traction" po "vis"/"unvis", do "endtraction": czytane przy wczytaniu przęsła i zapisywane
// z powrotem przy zapisie z edytora, żeby zapis nie gubił niczego, co wczytanie przeczytało

#pragma once

#include "world/worldimport.h"
#include <array>
#include <ostream>
#include <string>

#include "utilities/parser.h"
#include "utilities/utilities.h"

struct traction_tail {
    std::string parallel; // "parallel <przęsło>": bieżnia wspólna
    std::string type; // "type <symbol>": typ sieci, wielkość liter zachowana
    std::array<double, 2> tension { 0.0, 0.0 }; // "tension <lina nośna> <przewody jezdne>" w daN; 0 = jak w typie
    std::array<glm::dvec3, 2> rope2 {}; // "rope2 start|end x y z": końce drugiej liny nośnej, w układzie scenerii
    std::array<bool, 2> rope2set { false, false };
    std::array<double, 2> spread { 0.0, 0.0 }; // "spread start|end <m>": rozstaw przewodów jezdnych w uchwytach (ramiona 6207/6208); 0 = jak w typie
    std::array<double, 2> pull { 0.0, 0.0 }; // "pull <od> <całość>": przęsło między odciągami sieci, część rozpiętości
    bool pulled { false };
    // "gap contact|messenger <od> <do>": izolator sekcyjny, odcinek przewodów jezdnych [0] / liny nośnej [1] w planie od pierwszego końca
    std::array<std::array<double, 2>, 2> gap {};
    std::array<bool, 2> gapped { false, false };
    std::array<bool, 2> no_y { false, false }; // "noy start|end": słup bez Y na końcu przęsła
};

// czyta dopiski do "endtraction" włącznie; Origin: przesunięcie punktów (origin scenerii)
inline void
read_traction_tail( cParser &Parser, glm::dvec3 const &Origin, traction_tail &Tail ) {
    auto token { Parser.getToken<std::string>() };
    while( false == token.empty() && token != "endtraction" ) {
        if( token == "parallel" ) {
            Parser.getTokens();
            Parser >> Tail.parallel;
        }
        else if( token == "type" ) {
            Tail.type = Parser.getToken<std::string>( false );
        }
        else if( token == "rope2" ) {
            auto const which { Parser.getToken<std::string>() };
            auto const point { world_geometry::scenery_point( LoadPoint( Parser ) + Origin ) };
            auto const end { which == "end" ? 1 : 0 };
            Tail.rope2[ end ] = point;
            Tail.rope2set[ end ] = true;
        }
        else if( token == "tension" ) {
            Parser.getTokens( 2 );
            Parser >> Tail.tension[ 0 ] >> Tail.tension[ 1 ];
        }
        else if( token == "spread" ) {
            auto const which { Parser.getToken<std::string>() };
            Parser.getTokens();
            Parser >> Tail.spread[ which == "end" ? 1 : 0 ];
        }
        else if( token == "pull" ) {
            Parser.getTokens( 2 );
            Parser >> Tail.pull[ 0 ] >> Tail.pull[ 1 ];
            Tail.pulled = true;
        }
        else if( token == "noy" ) {
            // "noy" without start|end (hand edited) leaves the next token to the loop rather than eating it (the review of #789:
            // "noy endtraction" ran on into the next node)
            auto const which { Parser.getToken<std::string>() };
            if( which == "start" || which == "end" ) {
                Tail.no_y[ which == "end" ? 1 : 0 ] = true;
            }
            else {
                token = which;
                continue;
            }
        }
        else if( token == "gap" ) {
            auto const which { Parser.getToken<std::string>() == "messenger" ? 1 : 0 };
            Parser.getTokens( 2 );
            Parser >> Tail.gap[ which ][ 0 ] >> Tail.gap[ which ][ 1 ];
            Tail.gapped[ which ] = true;
        }
        token = Parser.getToken<std::string>();
    }
}

// zapisuje dopiski w postaci, którą czyta read_traction_tail(), bez "endtraction"; każdy zakończony spacją
inline void
write_traction_tail( std::ostream &Output, traction_tail const &Tail ) {
    if( false == Tail.parallel.empty() ) {
        Output << "parallel " << Tail.parallel << ' ';
    }
    if( false == Tail.type.empty() ) {
        Output << "type " << Tail.type << ' ';
    }
    if( Tail.tension[ 0 ] != 0.0 || Tail.tension[ 1 ] != 0.0 ) {
        Output << "tension " << Tail.tension[ 0 ] << ' ' << Tail.tension[ 1 ] << ' ';
    }
    for( int end = 0; end < 2; ++end ) {
        if( false == Tail.rope2set[ end ] ) { continue; }
        auto const &point { Tail.rope2[ end ] };
        Output << "rope2 " << ( end == 0 ? "start" : "end" ) << ' ' << point.x << ' ' << point.y << ' ' << point.z << ' ';
    }
    for( int end = 0; end < 2; ++end ) {
        if( Tail.spread[ end ] != 0.0 ) { Output << "spread " << ( end == 0 ? "start" : "end" ) << ' ' << Tail.spread[ end ] << ' '; }
    }
    if( Tail.pulled ) {
        Output << "pull " << Tail.pull[ 0 ] << ' ' << Tail.pull[ 1 ] << ' ';
    }
    for( int end = 0; end < 2; ++end ) {
        if( Tail.no_y[ end ] ) { Output << "noy " << ( end == 0 ? "start" : "end" ) << ' '; }
    }
    for( int which = 0; which < 2; ++which ) {
        if( Tail.gapped[ which ] ) { Output << "gap " << ( which == 0 ? "contact" : "messenger" ) << ' ' << Tail.gap[ which ][ 0 ] << ' ' << Tail.gap[ which ][ 1 ] << ' '; }
    }
}
