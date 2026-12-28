/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "world/NodeEntries.h"

#include "utilities/parser.h"

#include <algorithm>
#include <array>
#include <memory>
#include <utility>

namespace node_entries {

namespace {

template <typename Number> Value readNumber(cParser &input) {
	Number number{};
	input.getTokens();
	input >> number;
	return number;
}

Value readValue(cParser &input, char const kind) {
	switch (kind) {
	case single:
		return readNumber<float>(input);
	case real:
		return readNumber<double>(input);
	case whole:
		return readNumber<int>(input);
	default:
		return input.getToken<std::string>();
	}
}

} // namespace

std::vector<Entry> Read(cParser &Input, std::span<Property const> const Properties, std::string_view const End) {
	std::vector<Entry> entries;
	auto token{Input.getToken<std::string>()};
	while (false == token.empty() && token != End) {
		Entry entry{token, {}};
		if (auto const *const property{Find(Properties, token)}; property != nullptr) {
			for (auto const kind : property->kinds)
				entry.values.push_back(readValue(Input, kind));
		}
		entries.push_back(std::move(entry));
		token = Input.getToken<std::string>();
	}
	return entries;
}

Property const *Find(std::span<Property const> const Properties, std::string_view const Word) {
	auto const found{std::ranges::find(Properties, Word, &Property::word)};
	return found == Properties.end() ? nullptr : std::to_address(found);
}

char KindOf(Pools const &Pools, std::size_t const Member) {
	auto member{Member - 1};
	for (auto const &[kind, count] : std::array{std::pair{real, Pools.reals}, std::pair{single, Pools.singles}, std::pair{whole, Pools.wholes}}) {
		if (member < count)
			return kind;
		member -= count;
	}
	return word;
}

std::string Takes(Pools const &Pools, std::string_view const Kinds) {
	// the next member of each kind, in the order of the kinds
	constexpr std::array kinds{real, single, whole, word};
	std::array<std::size_t, 4> next{1, 1 + Pools.reals, 1 + Pools.reals + Pools.singles, 1 + Pools.reals + Pools.singles + Pools.wholes};
	constexpr std::string_view digits{"0123456789abcdef"};
	std::string takes;
	for (auto const kind : Kinds) {
		auto const index{static_cast<std::size_t>(std::ranges::find(kinds, kind) - kinds.begin())};
		takes.push_back(digits[next[index]++]);
	}
	return takes;
}

} // namespace node_entries
