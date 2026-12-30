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
#include <string_view>

// the kinds of the destination signs of vehicles: an electronic one goes blank without power, a printed one shows what it was
// set to until it's set anew, also when it's lit from behind
namespace destination_sign {

// the kind a destinationsigntype: of the .mmd gives: true for an electronic sign, false for a printed one, nothing for any
// other word
constexpr std::optional<bool> electronic_from(std::string_view const Word) {
	if (Word == "electronic") {
		return true;
	}
	if (Word == "printed") {
		return false;
	}
	return std::nullopt;
}

// whether the sign shows its destination. an electronic one needs the power (Powered) and a train it belongs to (Owned): it's
// off for the carriages without an engine, potentially left on a siding
constexpr bool shows_destination(bool const Electronic, bool const Powered, bool const Owned) {
	return (false == Electronic) || (Powered && Owned);
}

} // namespace destination_sign
