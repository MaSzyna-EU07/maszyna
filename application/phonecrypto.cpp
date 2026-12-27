/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "application/phonecrypto.h"

#include <algorithm>
#include <array>
#include <charconv>
#include <cstddef>
#include <random>
#include <stdexcept>
#include <vector>

extern "C"
{
#include "ref/tweetnacl/tweetnacl.h"

// TweetNaCl asks the program for its randomness. std::random_device reads the generator of the system
void randombytes(unsigned char *out, unsigned long long count)
{
	std::random_device source;
	std::uniform_int_distribution byte{0, 255};
	for (unsigned long long i = 0; i < count; ++i)
		out[i] = static_cast<unsigned char>(byte(source));
}
}

namespace
{

std::size_t constexpr nonceBytes{crypto_secretbox_NONCEBYTES};
// the padding the C interface of crypto_secretbox works with
std::size_t constexpr zeros{crypto_secretbox_ZEROBYTES};
std::size_t constexpr boxZeros{crypto_secretbox_BOXZEROBYTES};

unsigned char const *bytesOf(std::string_view const text)
{
	return reinterpret_cast<unsigned char const *>(text.data()); // NOSONAR: the C interface takes bytes
}

} // namespace

namespace phone_crypto
{

std::string Random(std::size_t const bytes)
{
	std::string result(bytes, '\0');
	randombytes(reinterpret_cast<unsigned char *>(result.data()), bytes); // NOSONAR: the C interface takes bytes
	return result;
}

std::string Hex(std::string_view const bytes)
{
	std::string_view constexpr digits{"0123456789abcdef"};
	std::string result;
	for (auto const c : bytes)
	{
		auto const byte{static_cast<std::byte>(c)};
		result += digits[std::to_integer<std::size_t>(byte >> 4)];
		result += digits[std::to_integer<std::size_t>(byte & std::byte{15})];
	}
	return result;
}

std::string FromHex(std::string_view const text)
{
	if (text.size() % 2 != 0)
		return {};
	std::string result;
	for (std::size_t i = 0; i < text.size(); i += 2)
	{
		unsigned char byte{0};
		if (auto const *const end{text.data() + i + 2}; std::from_chars(text.data() + i, end, byte, 16).ptr != end)
			return {};
		result += static_cast<char>(byte);
	}
	return result;
}

std::string Base64(std::string_view const bytes)
{
	std::string_view constexpr digits{"ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/"};
	std::string result;
	result.reserve((bytes.size() + 2) / 3 * 4);
	for (std::size_t i = 0; i < bytes.size(); i += 3)
	{
		auto const have{std::min<std::size_t>(3, bytes.size() - i)};
		std::uint32_t group{0};
		for (std::size_t n = 0; n < 3; ++n)
			group = (group << 8) | (n < have ? static_cast<unsigned char>(bytes[i + n]) : 0u);
		for (std::size_t n = 0; n < 4; ++n)
			result += n <= have ? digits[(group >> (18 - 6 * n)) & 63] : '=';
	}
	return result;
}

std::string Seal(std::string_view const plain, std::string_view const key, std::uint64_t const number)
{
	if (key.size() != keyBytes)
		throw std::invalid_argument{"a key of the wrong length"};
	std::array<unsigned char, nonceBytes> nonce{};
	for (std::size_t i = 0; i < sizeof(number); ++i)
		nonce[i] = static_cast<unsigned char>(number >> (8 * i));
	std::vector<unsigned char> message(zeros + plain.size(), 0);
	std::ranges::copy(plain, message.begin() + zeros);
	std::vector<unsigned char> box(message.size(), 0);
	crypto_secretbox(box.data(), message.data(), message.size(), nonce.data(), bytesOf(key));
	std::string result(nonce.begin(), nonce.end());
	result.append(box.begin() + boxZeros, box.end());
	return result;
}

std::optional<std::string> Open(std::string_view const sealed, std::string_view const key)
{
	if (key.size() != keyBytes || sealed.size() < nonceBytes + (zeros - boxZeros))
		return std::nullopt;
	auto const body{sealed.substr(nonceBytes)};
	std::vector<unsigned char> box(boxZeros + body.size(), 0);
	std::ranges::copy(body, box.begin() + boxZeros);
	std::vector<unsigned char> message(box.size(), 0);
	if (crypto_secretbox_open(message.data(), box.data(), box.size(), bytesOf(sealed), bytesOf(key)) != 0)
		return std::nullopt;
	return std::string(message.begin() + zeros, message.end());
}

} // namespace phone_crypto
