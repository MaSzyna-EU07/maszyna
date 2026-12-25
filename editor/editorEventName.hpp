#pragma once

#include <algorithm>
#include <cctype>
#include <string_view>

// a name the reader of the scenery takes as one word: no white space, no separator of words or of event lists, no quote and no
// start of a comment; and not a number alone. The sceneries use many other signs, such as # > < [ ] = @ }
inline bool valid_event_name(std::string_view const Name)
{
	auto const splits = [](char const Sign) { return std::isspace(static_cast<unsigned char>(Sign)) != 0 || std::string_view{";,|\""}.find(Sign) != std::string_view::npos; };
	auto const digit = [](char const Sign) { return std::isdigit(static_cast<unsigned char>(Sign)) != 0; };
	return false == Name.empty() && std::ranges::none_of(Name, splits) && Name.find("//") == std::string_view::npos && Name.find("/*") == std::string_view::npos &&
	       false == std::ranges::all_of(Name, digit);
}
