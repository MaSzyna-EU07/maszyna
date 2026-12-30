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
#include <string_view>
#include "utilities/winheaders.h"

class TDynamicObject;

namespace multiplayer {

struct MessageFrame { // structure for the communication with EU07.EXE
    int iSignature; // signature 'EU07'
    int iComm; // order/status (code of the frame)
    union {
        std::array<float, 62> fPar;
        std::array<int, 62> iPar;
        std::array<char, 248> cString; // packed strings
    };
};

struct LongMessageFrame {              // structure for the communication with EU07.EXE
    int iSignature; // signature 'EU07'
    int iComm; // order/status (code of the frame)
    union {
        std::array<float, 496> fPar;
        std::array<int, 496> iPar;
        std::array<char, 1984> cString; // packed strings
    };
};

void Navigate( std::string const &ClassName, UINT Msg, WPARAM wParam, LPARAM lParam );

// Message: the bytes of a MessageFrame as they came, possibly fewer than the whole of it
void OnCommandGet( std::span<char const> Message );

void WyslijEvent( std::string_view e, std::string_view d );
void WyslijString( std::string_view t, int n );
void WyslijWolny( std::string_view t );
void WyslijNamiary( TDynamicObject const *Vehicle );
void WyslijParam( int nr, int fl );
void WyslijUszkodzenia( std::string_view t, char fl );
void WyslijObsadzone(); // data of many vehicles put together

} // multiplayer

//---------------------------------------------------------------------------
