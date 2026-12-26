/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// hash containers keyed with std::string which can be looked up with any string type (std::string_view, a literal) without
// making a temporary std::string. the hash is that of std::string, so the order of the elements is the one of the plain containers

#pragma once

#include <cstddef>
#include <functional>
#include <string>
#include <string_view>
#include <unordered_map>
#include <unordered_set>

namespace gfx
{

struct string_hash
{
	using is_transparent = void;
	std::size_t operator()(std::string_view const Text) const noexcept
	{
		return std::hash<std::string_view>{}(Text);
	}
};

template <typename Type> using string_map = std::unordered_map<std::string, Type, string_hash, std::equal_to<>>;
using string_set = std::unordered_set<std::string, string_hash, std::equal_to<>>;

} // namespace gfx
