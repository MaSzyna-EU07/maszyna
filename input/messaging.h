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
#include <span>
#include <string>
#include "utilities/winheaders.h"

class TDynamicObject;

namespace multiplayer {

struct DaneRozkaz { // struktura komunikacji z EU07.EXE
    int iSygn; // sygnatura 'EU07'
    int iComm; // rozkaz/status (kod ramki)
    union {
        std::array<float, 62> fPar;
        std::array<int, 62> iPar;
        std::array<char, 248> cString; // upakowane stringi
    };
};

struct DaneRozkaz2 {              // struktura komunikacji z EU07.EXE
    int iSygn; // sygnatura 'EU07'
    int iComm; // rozkaz/status (kod ramki)
    union {
        std::array<float, 496> fPar;
        std::array<int, 496> iPar;
        std::array<char, 1984> cString; // upakowane stringi
    };
};

void Navigate( std::string const &ClassName, UINT Msg, WPARAM wParam, LPARAM lParam );

// Message: the bytes of a DaneRozkaz as they came, possibly fewer than the whole of it
void OnCommandGet( std::span<char const> Message );

void WyslijEvent( const std::string &e, const std::string &d );
void WyslijString( const std::string &t, int n );
void WyslijWolny( const std::string &t );
void WyslijNamiary( TDynamicObject const *Vehicle );
void WyslijParam( int nr, int fl );
void WyslijUszkodzenia( const std::string &t, char fl );
void WyslijObsadzone(); // -> skladanie wielu pojazdow    

} // multiplayer

//---------------------------------------------------------------------------
