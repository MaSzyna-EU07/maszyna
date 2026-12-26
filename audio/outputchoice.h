/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <optional>
#include <string>
#include <string_view>
#include <vector>

// the output devices the player can choose from, apart from OpenAL and from the menu which shows them
namespace audio {

// returns: given device name read as code page 1250 text and turned into utf-8, or nothing if data_text_to_utf8() takes
// it for utf-8 already (plain ascii included): such a name is meant as utf-8, and read as 1250 it would only be garbled.
// a 1250 name which happens to be valid utf-8 too (two capital letters with marks in a row) still gets the 1250 reading
std::optional<std::string> win1250_reading( std::string const &Name );

// returns: name of an output device without the prefix OpenAL Soft may put before the names of the devices it lists on
// Windows. it opens a device named either way, so the name in eu07.ini can come with it or without
std::string_view bare_output_name( std::string_view const Name );

// returns: the name under which the library lists the device, or nothing if it isn't listed. the name is matched as
// written and read as code page 1250 text (the starter writes eu07.ini in it), with or without the prefix of the library
std::optional<std::string> listed_output( std::vector<std::string> const &Devices, std::string const &Name );

struct output_choice {
    std::string name; // as the library knows the device
    bool selected { false }; // set in eu07.ini or chosen by the player
    bool connected { true };
};

// the devices to choose from, in the order of the library, each once. Preferred: the device set, empty for the default one
// of the system. one which is set but isn't there now comes last, so the player sees what the game waits for
std::vector<output_choice> output_choices( std::vector<std::string> const &Devices, std::string const &Preferred );

} // audio
