/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "network/server/scrypt.h"

#include <algorithm>
#include <bit>
#include <functional>
#include <vector>

namespace network::mp_server
{

namespace
{

constexpr std::array<std::uint32_t, 64> roundConstants{
    0x428a2f98, 0x71374491, 0xb5c0fbcf, 0xe9b5dba5, 0x3956c25b, 0x59f111f1, 0x923f82a4, 0xab1c5ed5, 0xd807aa98, 0x12835b01, 0x243185be, 0x550c7dc3, 0x72be5d74,
    0x80deb1fe, 0x9bdc06a7, 0xc19bf174, 0xe49b69c1, 0xefbe4786, 0x0fc19dc6, 0x240ca1cc, 0x2de92c6f, 0x4a7484aa, 0x5cb0a9dc, 0x76f988da, 0x983e5152, 0xa831c66d,
    0xb00327c8, 0xbf597fc7, 0xc6e00bf3, 0xd5a79147, 0x06ca6351, 0x14292967, 0x27b70a85, 0x2e1b2138, 0x4d2c6dfc, 0x53380d13, 0x650a7354, 0x766a0abb, 0x81c2c92e,
    0x92722c85, 0xa2bfe8a1, 0xa81a664b, 0xc24b8b70, 0xc76c51a3, 0xd192e819, 0xd6990624, 0xf40e3585, 0x106aa070, 0x19a4c116, 0x1e376c08, 0x2748774c, 0x34b0bcb5,
    0x391c0cb3, 0x4ed8aa4a, 0x5b9cca4f, 0x682e6ff3, 0x748f82ee, 0x78a5636f, 0x84c87814, 0x8cc70208, 0x90befffa, 0xa4506ceb, 0xbef9a3f7, 0xc67178f2};

constexpr std::size_t blockBytes{64};

class Sha256State
{
  public:
	void Add(std::string_view text)
	{
		total += text.size();
		while (false == text.empty())
		{
			auto const taken{std::min(text.size(), blockBytes - filled)};
			std::ranges::copy(text.substr(0, taken), block.begin() + static_cast<std::ptrdiff_t>(filled));
			filled += taken;
			text.remove_prefix(taken);
			if (filled == blockBytes)
			{
				compress();
				filled = 0;
			}
		}
	}

	Digest Finish()
	{
		std::uint64_t const bits{total * 8};
		std::string padding(1, '\x80');
		padding.append((blockBytes + 56 - (total + 1) % blockBytes) % blockBytes, '\0');
		for (int shift = 56; shift >= 0; shift -= 8)
		{
			padding.push_back(static_cast<char>((bits >> shift) & 0xFF));
		}
		Add(padding);
		Digest digest{};
		for (std::size_t i = 0; i < digest.size(); ++i)
		{
			digest[i] = static_cast<std::uint8_t>(state[i / 4] >> (24 - 8 * (i % 4)));
		}
		return digest;
	}

  private:
	void compress()
	{
		std::array<std::uint32_t, 64> words{};
		for (std::size_t i = 0; i < 16; ++i)
		{
			for (std::size_t k = 0; k < 4; ++k)
			{
				words[i] = (words[i] << 8) | static_cast<std::uint8_t>(block[4 * i + k]);
			}
		}
		for (std::size_t i = 16; i < words.size(); ++i)
		{
			auto const s0{std::rotr(words[i - 15], 7) ^ std::rotr(words[i - 15], 18) ^ (words[i - 15] >> 3)};
			auto const s1{std::rotr(words[i - 2], 17) ^ std::rotr(words[i - 2], 19) ^ (words[i - 2] >> 10)};
			words[i] = words[i - 16] + s0 + words[i - 7] + s1;
		}
		auto v{state};
		for (std::size_t i = 0; i < words.size(); ++i)
		{
			auto const s1{std::rotr(v[4], 6) ^ std::rotr(v[4], 11) ^ std::rotr(v[4], 25)};
			auto const t1{v[7] + s1 + ((v[4] & v[5]) ^ (~v[4] & v[6])) + roundConstants[i] + words[i]};
			auto const s0{std::rotr(v[0], 2) ^ std::rotr(v[0], 13) ^ std::rotr(v[0], 22)};
			auto const t2{s0 + ((v[0] & v[1]) ^ (v[0] & v[2]) ^ (v[1] & v[2]))};
			v = {t1 + t2, v[0], v[1], v[2], v[3] + t1, v[4], v[5], v[6]};
		}
		for (std::size_t i = 0; i < state.size(); ++i)
		{
			state[i] += v[i];
		}
	}

	std::array<std::uint32_t, 8> state{0x6a09e667, 0xbb67ae85, 0x3c6ef372, 0xa54ff53a, 0x510e527f, 0x9b05688c, 0x1f83d9ab, 0x5be0cd19};
	std::array<char, blockBytes> block{};
	std::size_t filled{0};
	std::uint64_t total{0};
};

std::string text(Digest const &digest)
{
	return {digest.begin(), digest.end()};
}

using Salsa = std::array<std::uint32_t, 16>;

void quarter(Salsa &x, std::size_t const a, std::size_t const b, std::size_t const c, std::size_t const d)
{
	x[b] ^= std::rotl(x[a] + x[d], 7);
	x[c] ^= std::rotl(x[b] + x[a], 9);
	x[d] ^= std::rotl(x[c] + x[b], 13);
	x[a] ^= std::rotl(x[d] + x[c], 18);
}

void salsa8(Salsa &block)
{
	auto x{block};
	for (int i = 0; i < 4; ++i)
	{
		quarter(x, 0, 4, 8, 12);
		quarter(x, 5, 9, 13, 1);
		quarter(x, 10, 14, 2, 6);
		quarter(x, 15, 3, 7, 11);
		quarter(x, 0, 1, 2, 3);
		quarter(x, 5, 6, 7, 4);
		quarter(x, 10, 11, 8, 9);
		quarter(x, 15, 12, 13, 14);
	}
	for (std::size_t i = 0; i < block.size(); ++i)
	{
		block[i] += x[i];
	}
}

// scryptBlockMix: words is 2 * r blocks of 16 words, scratch as many
void mixBlocks(std::span<std::uint32_t> const words, std::span<std::uint32_t> const scratch)
{
	std::size_t const blocks{words.size() / 16};
	Salsa x{};
	std::ranges::copy(words.last(16), x.begin());
	for (std::size_t i = 0; i < blocks; ++i)
	{
		for (std::size_t k = 0; k < 16; ++k)
		{
			x[k] ^= words[16 * i + k];
		}
		salsa8(x);
		std::ranges::copy(x, scratch.begin() + static_cast<std::ptrdiff_t>(16 * (i / 2 + (i % 2) * (blocks / 2))));
	}
	std::ranges::copy(scratch, words.begin());
}

// scryptROMix over one part of 128 * r bytes; memory is n of them
void mixPart(std::span<std::uint32_t> const part, std::uint32_t const n, std::vector<std::uint32_t> &memory)
{
	std::vector<std::uint32_t> scratch(part.size());
	for (std::size_t i = 0; i < n; ++i)
	{
		std::ranges::copy(part, memory.begin() + static_cast<std::ptrdiff_t>(i * part.size()));
		mixBlocks(part, scratch);
	}
	for (std::size_t i = 0; i < n; ++i)
	{
		std::size_t const from{(part[part.size() - 16] & (n - 1)) * part.size()};
		for (std::size_t k = 0; k < part.size(); ++k)
		{
			part[k] ^= memory[from + k];
		}
		mixBlocks(part, scratch);
	}
}

} // namespace

Digest Sha256(std::string_view const text)
{
	Sha256State state;
	state.Add(text);
	return state.Finish();
}

Digest HmacSha256(std::string_view const key, std::string_view const message)
{
	std::string block{key.size() > blockBytes ? text(Sha256(key)) : std::string{key}};
	block.resize(blockBytes, '\0');
	std::string inner{block};
	std::string outer{block};
	std::ranges::transform(block, inner.begin(), [](char const c) { return static_cast<char>(c ^ 0x36); });
	std::ranges::transform(block, outer.begin(), [](char const c) { return static_cast<char>(c ^ 0x5c); });
	return Sha256(outer + text(Sha256(inner.append(message))));
}

std::string Pbkdf2(std::string_view const password, std::string_view const salt, std::uint32_t const rounds, std::size_t const bytes)
{
	std::string out;
	for (std::uint32_t index = 1; out.size() < bytes; ++index)
	{
		std::string first{salt};
		for (int shift = 24; shift >= 0; shift -= 8)
		{
			first.push_back(static_cast<char>((index >> shift) & 0xFF));
		}
		auto last{HmacSha256(password, first)};
		auto sum{last};
		for (std::uint32_t round = 1; round < rounds; ++round)
		{
			last = HmacSha256(password, text(last));
			std::ranges::transform(sum, last, sum.begin(), std::bit_xor{});
		}
		out += text(sum);
	}
	out.resize(bytes);
	return out;
}

std::string Scrypt(std::string_view const password, std::string_view const salt, ScryptCost const &cost, std::size_t const bytes)
{
	std::size_t const partWords{std::size_t{32} * cost.r};
	std::string mixed{Pbkdf2(password, salt, 1, partWords * 4 * cost.p)};
	std::vector<std::uint32_t> words(partWords * cost.p);
	for (std::size_t i = 0; i < mixed.size(); ++i)
	{
		words[i / 4] |= static_cast<std::uint32_t>(static_cast<std::uint8_t>(mixed[i])) << (8 * (i % 4));
	}
	std::vector<std::uint32_t> memory(partWords * cost.n);
	for (std::size_t i = 0; i < cost.p; ++i)
	{
		mixPart(std::span{words}.subspan(i * partWords, partWords), cost.n, memory);
	}
	for (std::size_t i = 0; i < mixed.size(); ++i)
	{
		mixed[i] = static_cast<char>((words[i / 4] >> (8 * (i % 4))) & 0xFF);
	}
	return Pbkdf2(password, mixed, 1, bytes);
}

bool SameSecret(std::string_view const first, std::string_view const second)
{
	if (first.size() != second.size())
	{
		return false;
	}
	unsigned int different{0};
	for (std::size_t i = 0; i < first.size(); ++i)
	{
		different |= static_cast<unsigned int>(static_cast<unsigned char>(first[i]) ^ static_cast<unsigned char>(second[i]));
	}
	return different == 0;
}

} // namespace network::mp_server
