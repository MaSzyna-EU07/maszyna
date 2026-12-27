/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include "utilities/datanumber.h"

#include <cstddef>
#include <optional>
#include <string>

namespace material_keys {

// the slot a numbered key of a material fills, of the given number of slots: "1:" (of texture1: or param1:) is the slot 0.
// nothing for a key without a number, or with the number of a slot there isn't
inline std::optional<std::size_t> slot_of( std::string const &Key, std::size_t const Slots ) {

    auto const number { data_number::to_int( Key ) };
    if( false == number.has_value() || *number < 1 || static_cast<std::size_t>( *number ) > Slots ) { return std::nullopt; }
    return static_cast<std::size_t>( *number ) - 1;
}

} // namespace material_keys
