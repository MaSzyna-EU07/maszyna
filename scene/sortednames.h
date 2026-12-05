/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <algorithm>
#include <cstddef>
#include <string_view>
#include <utility>
#include <vector>

namespace scene {

// the names of the entries of a list, each with its place in the list, sorted by the names: the ones starting with a given name
// are a range of it, found without going through the whole list
using sorted_names = std::vector<std::pair<std::string_view, std::size_t>>;

// the places of the entries of a sorted list whose names start with Prefix, in the order of the list they come from
inline std::vector<std::size_t> places_starting_with(sorted_names const &Sorted, std::string_view const Prefix)
{
	std::vector<std::size_t> found;
	for (auto it{std::lower_bound(Sorted.begin(), Sorted.end(), std::pair<std::string_view, std::size_t>{Prefix, 0})};
	     it != Sorted.end() && it->first.starts_with(Prefix); ++it)
		found.push_back(it->second);
	std::sort(found.begin(), found.end());
	return found;
}

} // namespace scene
