/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the rules of the logins and the passwords of a server, and how the passwords are kept

#pragma once

#include <cstddef>
#include <optional>
#include <string>
#include <string_view>

namespace network::mp_server
{

constexpr std::size_t playerPasswordLength{8};
constexpr std::size_t adminPasswordLength{12};
constexpr std::size_t longestPassword{256};

// an administrator's or a player's mistake, by the code the panel has a text for; empty: none
using Mistake = std::string_view;

// without the blanks around, and the letters with their marks small: two logins which are the same this way are one
std::string LoginKey(std::string_view login);
// the same for logins which only look alike: without the marks of the letters and the separators, and with 1/l/i and 0/o as one
std::string LoginLook(std::string_view login);
// Latin letters, digits, and spaces and . _ - between them
Mistake CheckLogin(std::string_view login);
// and none a player could pass for the server or the staff with
Mistake CheckPlayerLogin(std::string_view login);
Mistake CheckPassword(std::string_view password, std::string_view login, std::size_t shortest);
// empty is fine: an account needs none
Mistake CheckEmail(std::string_view email);

// "scrypt:n:r:p:salt:key", the salt and the key as hexadecimal digits. takes a while, on purpose
std::string HashPassword(std::string_view password);
// against a text of HashPassword(), or the "salt:key" of the server which was a program of its own
bool VerifyPassword(std::string_view password, std::string_view hash);
bool IsPasswordHash(std::string_view hash);
// whether the hash is quicker to guess against than those HashPassword() makes now: it's to be made anew when the password is at hand
bool IsWeakHash(std::string_view hash);
// as long as VerifyPassword() takes: the answer to a login which isn't there comes no sooner
void VerifyNothing(std::string_view password);

} // namespace network::mp_server
