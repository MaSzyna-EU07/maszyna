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
#include <cstdint>
#include <span>
#include <string>

namespace audio
{

// the bytes of a wav file of 16 bit mono samples
inline std::string WaveBytes(std::span<std::int16_t const> const samples, std::uint32_t const rate)
{
	std::uint32_t constexpr sampleBytes{2};
	auto const length{static_cast<std::uint32_t>(samples.size()) * sampleBytes};
	std::string bytes;
	bytes.reserve(44 + static_cast<std::size_t>(length));
	// the format has the low byte first, whatever the machine has
	auto const put = [&bytes](std::uint32_t const value, int const count) {
		for (auto byte{0}; byte < count; ++byte)
			bytes += static_cast<char>((value >> (8 * byte)) & 0xFF);
	};
	bytes += "RIFF";
	put(36 + length, 4);
	bytes += "WAVEfmt ";
	put(16, 4);
	put(1, 2); // PCM
	put(1, 2); // mono
	put(rate, 4);
	put(rate * sampleBytes, 4);
	put(sampleBytes, 2);
	put(8 * sampleBytes, 2);
	bytes += "data";
	put(length, 4);
	for (auto const sample : samples)
		put(static_cast<std::uint16_t>(sample), sampleBytes);
	return bytes;
}

} // namespace audio
