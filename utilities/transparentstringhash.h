#pragma once

#include <functional>
#include <string>
#include <string_view>

// the hash of the unordered containers keyed by std::string that are searched with a std::string_view or a literal, without
// making a std::string of it first (to be used with std::equal_to<>); it gives the values std::hash<std::string> does
struct transparent_string_hash {
	using is_transparent = void;
	std::size_t operator()(std::string_view const Text) const noexcept {
		return std::hash<std::string_view>{}(Text);
	}
};
