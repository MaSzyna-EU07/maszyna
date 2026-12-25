/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <string_view>

// what keeps the phone view private on the network: the key is shown with the QR code, after the '#' of the address, which
// a browser never sends. TweetNaCl does the work (ref/tweetnacl)
namespace phone_crypto
{

// that many bytes from the system
std::string Random(std::size_t bytes);
std::string Hex(std::string_view bytes);
// nothing for what isn't pairs of the digits 0-9 a-f, small or capital
std::string FromHex(std::string_view text);
std::string Base64(std::string_view bytes);

// 32 bytes
std::size_t constexpr keyBytes{32};

// the nonce (24 bytes) followed by the box of crypto_secretbox. a number is used once with a key
std::string Seal(std::string_view plain, std::string_view key, std::uint64_t number);
// what was sealed; nothing when the key is another one or the bytes were changed
std::optional<std::string> Open(std::string_view sealed, std::string_view key);

} // namespace phone_crypto
