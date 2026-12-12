/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include "utilities/Logs.h"
#include "utilities/parser.h"

#include <cerrno>
#include <climits>
#include <cstdlib>
#include <format>
#include <optional>
#include <string>
#include <string_view>
#include <type_traits>

// numbers written in the data files (.mmd, .mat, .scn, text models) read the way std::stoi, std::stof and std::stod
// read them: blanks and a sign in front are taken, what follows the number is left out ("12abc" is 12, "0.5f" is 0.5),
// so every text they read is read the same. a text with no number at its start, or a number out of the range of the
// type, gives nothing instead of throwing std::invalid_argument / std::out_of_range: a typo in a data file is logged
// and the reader goes on with a default, instead of the exception ending the simulator (the Windows entry point only
// catches std::runtime_error)
namespace data_number {

// the number at the start of Text, as std::stoi( Text, nullptr, Base ) reads it
inline std::optional<int> to_int( std::string const &Text, int const Base = 10 ) {
    auto const *const first { Text.c_str() };
    char *last { nullptr };
    auto const olderror { errno };
    errno = 0;
    auto const value { std::strtol( first, &last, Base ) };
    auto const failed { last == first || errno == ERANGE || value < INT_MIN || value > INT_MAX };
    errno = olderror;
    if( failed ) { return std::nullopt; }
    return static_cast<int>( value );
}

// the number at the start of Text, as std::stof( Text ) reads it
inline std::optional<float> to_float( std::string const &Text ) {
    auto const *const first { Text.c_str() };
    char *last { nullptr };
    auto const olderror { errno };
    errno = 0;
    auto const value { std::strtof( first, &last ) };
    auto const failed { last == first || errno == ERANGE };
    errno = olderror;
    if( failed ) { return std::nullopt; }
    return value;
}

// the number at the start of Text, as std::stod( Text ) reads it
inline std::optional<double> to_double( std::string const &Text ) {
    auto const *const first { Text.c_str() };
    char *last { nullptr };
    auto const olderror { errno };
    errno = 0;
    auto const value { std::strtod( first, &last ) };
    auto const failed { last == first || errno == ERANGE };
    errno = olderror;
    if( failed ) { return std::nullopt; }
    return value;
}

template<typename Type_>
std::optional<Type_> to( std::string const &Text ) {
    if constexpr( std::is_same_v<Type_, int> ) { return to_int( Text ); }
    else if constexpr( std::is_same_v<Type_, float> ) { return to_float( Text ); }
    else {
        static_assert( std::is_same_v<Type_, double>, "data_number reads int, float and double" );
        return to_double( Text );
    }
}

// the number of a numbered key, such as soundN: and pitchN: of the sounds or the cab controls: the run of digits and
// minus signs from the first of them on, read as std::stoi reads it ("sound12:" is 12, "sound-5:" is -5)
struct key_number {
    bool numbered { false }; // the key has digits or a minus sign at all; a key without them isn't a numbered one
    std::optional<int> value; // the number, nothing for a numbered key whose number can't be read ("sound-:")
};

inline key_number numbered_key( std::string_view const Key ) {
    auto const start { Key.find_first_of( "-1234567890" ) };
    if( start == std::string_view::npos ) { return {}; }
    auto const end { Key.find_first_not_of( "-1234567890", start ) };
    return { true, to_int( std::string { Key.substr( start, end == std::string_view::npos ? std::string_view::npos : end - start ) } ) };
}

// where the most recent token of Input was read, for the error log. the parser counts the line it is at after the
// token: for a token which ends its line that is the next line
inline std::string where( cParser const &Input ) {
    return std::format( R"(file "{}" (line {}))", Input.Name(), Input.Line() );
}

// Text read as a number of the type for the What of a data file; one which can't be read is logged as an error which
// names it, its text and the Where (see where()), and Default stands in for it
template<typename Type_>
Type_ read_or( std::string const &Text, Type_ const Default, std::string_view const What, std::string_view const Where, logtype const Type ) {
    if( auto const value { to<Type_>( Text ) }; value.has_value() ) {
        return *value;
    }
    ErrorLog( std::format( R"(Bad data: {} "{}" in {} isn't a number, {} used instead)", What, Text, Where, Default ), Type );
    return Default;
}

// the same, with the place of the most recent token of Input (its own name: a std::string would make a cParser as well)
template<typename Type_>
Type_ read_from( std::string const &Text, Type_ const Default, std::string_view const What, cParser const &Input, logtype const Type ) {
    return read_or<Type_>( Text, Default, What, std::string_view { where( Input ) }, Type );
}

} // namespace data_number
