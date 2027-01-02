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

    // "anchored start|end": the end of the span at an anchoring; a long one has a few droppers by its other end. Only the chains of the
    // catenary give it to the spans they make, no file has it
    std::array<bool, 2> anchored { false, false };

    bool operator==( traction_tail const & ) const = default;
};

namespace traction_tail_detail {

// the end of the second messenger of the point written, in the origin of the scenery: in the axes of the scenery, put onto the body
inline glm::dvec3
Rope2Point( glm::dvec3 const &Written, glm::dvec3 const &Origin ) {
    return world_geometry::scenery_point( Written + Origin );
}

inline void
readRope2( cParser &Parser, glm::dvec3 const &Origin, traction_tail &Tail ) {
    auto const which { Parser.getToken<std::string>() };
    auto const point { Rope2Point( LoadPoint( Parser ), Origin ) };
    auto const end { which == "end" ? 1 : 0 };
    Tail.rope2[ end ] = point;
    Tail.rope2set[ end ] = true;
}

inline void
readSpread( cParser &Parser, traction_tail &Tail ) {
    auto const which { Parser.getToken<std::string>() };
    Parser.getTokens();
    Parser >> Tail.spread[ which == "end" ? 1 : 0 ];
}

// returns: true if the token after "noy" was not start|end and was left in Token for the loop to handle
inline bool
readNoY( cParser &Parser, traction_tail &Tail, std::string &Token ) {
    // "noy" without start|end (hand edited) leaves the next token to the loop rather than eating it (the review of #789:
    // "noy endtraction" ran on into the next node)
    auto const which { Parser.getToken<std::string>() };
    if( which == "start" || which == "end" ) {
        Tail.no_y[ which == "end" ? 1 : 0 ] = true;
        return false;
    }
    Token = which;
    return true;
}

inline void
readGap( cParser &Parser, traction_tail &Tail ) {
    auto const which { Parser.getToken<std::string>() == "messenger" ? 1 : 0 };
    Parser.getTokens( 2 );
    Parser >> Tail.gap[ which ][ 0 ] >> Tail.gap[ which ][ 1 ];
    Tail.gapped[ which ] = true;
}

// handles one keyword; returns: true if Token was replaced and has to be handled again
inline bool
readEntry( cParser &Parser, glm::dvec3 const &Origin, traction_tail &Tail, std::string &Token ) {
    if( Token == "parallel" ) {
        Parser.getTokens();
        Parser >> Tail.parallel;
    }
    else if( Token == "type" ) {
        Tail.type = Parser.getToken<std::string>( false );
    }
    else if( Token == "rope2" ) {
        readRope2( Parser, Origin, Tail );
    }
    else if( Token == "tension" ) {
        Parser.getTokens( 2 );
        Parser >> Tail.tension[ 0 ] >> Tail.tension[ 1 ];
    }
    else if( Token == "spread" ) {
        readSpread( Parser, Tail );
    }
    else if( Token == "pull" ) {
        Parser.getTokens( 2 );
        Parser >> Tail.pull[ 0 ] >> Tail.pull[ 1 ];
        Tail.pulled = true;
    }
    else if( Token == "noy" ) {
        return readNoY( Parser, Tail, Token );
    }
    else if( Token == "gap" ) {
        readGap( Parser, Tail );
    }
    else if( Token == "anchored" ) {
        Tail.anchored[ Parser.getToken<std::string>() == "end" ? 1 : 0 ] = true;
    }
    return false;
}

inline void
writeEnds( std::ostream &Output, traction_tail const &Tail ) {
    for( int end = 0; end < 2; ++end ) {
        if( false == Tail.rope2set[ end ] ) { continue; }
        auto const &point { Tail.rope2[ end ] };
        Output << "rope2 " << ( end == 0 ? "start" : "end" ) << ' ' << point.x << ' ' << point.y << ' ' << point.z << ' ';
    }
    for( int end = 0; end < 2; ++end ) {
        if( Tail.spread[ end ] != 0.0 ) { Output << "spread " << ( end == 0 ? "start" : "end" ) << ' ' << Tail.spread[ end ] << ' '; }
    }
}

} // namespace traction_tail_detail

// czyta dopiski do "endtraction" włącznie; Origin: przesunięcie punktów (origin scenerii). false where the words end before endtraction
inline bool
read_traction_tail( cParser &Parser, glm::dvec3 const &Origin, traction_tail &Tail ) {
    auto token { Parser.getToken<std::string>() };
    while( false == token.empty() && token != "endtraction" ) {
        if( traction_tail_detail::readEntry( Parser, Origin, Tail, token ) ) {
            continue;
        }
        token = Parser.getToken<std::string>();
    }
    return false == token.empty();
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
    traction_tail_detail::writeEnds( Output, Tail );
    if( Tail.pulled ) {
        Output << "pull " << Tail.pull[ 0 ] << ' ' << Tail.pull[ 1 ] << ' ';
    }
    for( int end = 0; end < 2; ++end ) {
        if( Tail.no_y[ end ] ) { Output << "noy " << ( end == 0 ? "start" : "end" ) << ' '; }
    }
    for( int end = 0; end < 2; ++end ) {
        if( Tail.anchored[ end ] ) { Output << "anchored " << ( end == 0 ? "start" : "end" ) << ' '; }
    }
    for( int which = 0; which < 2; ++which ) {
        if( Tail.gapped[ which ] ) { Output << "gap " << ( which == 0 ? "contact" : "messenger" ) << ' ' << Tail.gap[ which ][ 0 ] << ' ' << Tail.gap[ which ][ 1 ] << ' '; }
    }
}
