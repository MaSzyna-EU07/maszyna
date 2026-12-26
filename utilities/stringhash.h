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
#include <functional>
#include <string_view>

// transparent hasher for the unordered containers with std::string keys, used with std::equal_to<>: a lookup takes any string type
// (a std::string_view, a literal) without making a temporary std::string
struct string_hash
{
	using is_transparent = void;
	std::size_t operator()(std::string_view const Text) const noexcept
	{
		return std::hash<std::string_view>{}(Text);
	}
};
