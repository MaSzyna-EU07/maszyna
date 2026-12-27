/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// scrypt (RFC 7914), which the passwords of the accounts are kept with: slow and hungry for memory on purpose, so that a stolen file
// of the accounts doesn't give the passwords away

#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string>
#include <string_view>

namespace network::mp_server
{

using Digest = std::array<std::uint8_t, 32>;

Digest Sha256(std::string_view text);
Digest HmacSha256(std::string_view key, std::string_view text);
std::string Pbkdf2(std::string_view password, std::string_view salt, std::uint32_t rounds, std::size_t bytes);

// the cost of a hash. its memory is 128 * n * r bytes, its time goes with n * r * p
struct ScryptCost
{
	std::uint32_t n{16384}; // a power of two
	std::uint32_t r{8};
	std::uint32_t p{5};

	bool operator==(ScryptCost const &) const = default;
};

std::string Scrypt(std::string_view password, std::string_view salt, ScryptCost const &cost, std::size_t bytes);

// takes as long whatever is different in the texts
bool SameSecret(std::string_view first, std::string_view second);

} // namespace network::mp_server
