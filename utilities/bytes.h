/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <cstddef>
#include <span>

// the first Size bytes of what Data points to, for the calls of the graphics libraries which copy memory: the size is in bytes and
// may end within an object (a block of lights sent without the lights not used). nothing for a null pointer
template <typename Type_> std::span<std::byte const> bytes_of(Type_ const *const Data, std::size_t const Size)
{
	return Data != nullptr ? std::span{static_cast<std::byte const *>(static_cast<void const *>(Data)), Size} : std::span<std::byte const>{};
}

// the same to be written to
template <typename Type_> std::span<std::byte> writable_bytes_of(Type_ *const Data, std::size_t const Size)
{
	return Data != nullptr ? std::span{static_cast<std::byte *>(static_cast<void *>(Data)), Size} : std::span<std::byte>{};
}
