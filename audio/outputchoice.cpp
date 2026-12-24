/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "audio/outputchoice.h"

#include <algorithm>

#include "utilities/utilities.h"

namespace audio {

std::optional<std::string> win1250_reading( std::string const &Name ) {

    if( auto utf8 { data_text_to_utf8( Name ) }; utf8 != Name ) { return utf8; }
    return std::nullopt;
}

std::string_view bare_output_name( std::string_view const Name ) {

    constexpr std::string_view prefix { "OpenAL Soft on " };
    return Name.starts_with( prefix ) ? Name.substr( prefix.size() ) : Name;
}

std::optional<std::string> listed_output( std::vector<std::string> const &Devices, std::string const &Name ) {

    if( Name.empty() ) { return std::nullopt; }
    auto const listed = [&Devices]( std::string_view const Wanted ) -> std::optional<std::string> {
        auto const match { std::ranges::find_if( Devices, [Wanted]( std::string_view const Device ) {
            return bare_output_name( Device ) == bare_output_name( Wanted ); } ) };
        if( match == std::end( Devices ) ) { return std::nullopt; }
        return *match;
    };
    if( auto name { listed( Name ) } ) { return name; }
    if( auto const utf8name { win1250_reading( Name ) } ) { return listed( *utf8name ); }
    return std::nullopt;
}

std::vector<output_choice> output_choices( std::vector<std::string> const &Devices, std::string const &Preferred ) {

    auto const selected { listed_output( Devices, Preferred ) };
    std::vector<output_choice> choices;
    for( auto const &device : Devices ) {
        if( std::ranges::find( choices, device, &output_choice::name ) == std::end( choices ) ) {
            choices.push_back( { device, device == selected, true } );
        }
    }
    if( false == Preferred.empty() && false == selected.has_value() ) {
        choices.push_back( { win1250_reading( Preferred ).value_or( Preferred ), true, false } );
    }
    return choices;
}

} // audio
