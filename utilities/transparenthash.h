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

// transparent hasher for the unordered containers with a std::string key (use it with std::equal_to<>): the keys can be looked up
// with any string type without a temporary std::string. it hashes as std::hash<std::string> does, so the order of iteration is the same
struct transparent_string_hash {
	using is_transparent = void;
	std::size_t operator()(std::string_view const Text) const noexcept { return std::hash<std::string_view>{}(Text); }
};
